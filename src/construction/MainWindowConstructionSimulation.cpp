#include <QCoreApplication>
#include "MainWindow.h"
#include "construction/ConstructionPlanEditor.h"
#include "construction/ConstructionSimulationDialog.h"
#include "construction/ConstructionSimulationStorage.h"

#include <QFileInfo>
#include <QMessageBox>

QString MainWindow::constructionBaselineName() const {
    return QStringLiteral("%1 · %2")
        .arg(currentProjectPath_.isEmpty() ? QStringLiteral("未命名工程")
                                          : QFileInfo(currentProjectPath_).fileName(),
             currentAnalysisBaselineSourceText());
}

void MainWindow::openConstructionSimulationTool() {
    const auto* baseline = analysisBaselineModel();
    if (!baseline && constructionSimulationState_.isEmpty()) {
        QMessageBox::information(this, QCoreApplication::translate("CGCS", "施工过程模拟"),
                                 QCoreApplication::translate("CGCS", "请先建立模型，再以当前基准模型创建施工过程。"));
        return;
    }
    const QString name = constructionBaselineName();
    auto* dialog = qobject_cast<ConstructionSimulationDialog*>(constructionSimulationDialog_.data());
    if (!dialog) {
        dialog = new ConstructionSimulationDialog(baseline ? *baseline : guiModel_, name,
                                                  constructionSimulationState_, this);
        constructionSimulationDialog_ = dialog;
        dialog->setAttribute(Qt::WA_DeleteOnClose);
        // 独立 APP 窗口自带设置、视图和结果，与主窗口同时存在（非模态），
        // 主窗口 AI 可以读写施工方案。两边的计算互斥：APP 计算时主窗口拒绝求解，
        // 主窗口求解时 APP 拒绝开始计算；切换工程时关闭 APP。
        dialog->setWindowModality(Qt::NonModal);
        dialog->setRunBlocker([this]() -> QString {
            if (solveInProgress_ || sectionOptimizationRunning_) {
                return QStringLiteral("主窗口正在求解，请等待其结束后再开始施工模拟。");
            }
            if (structuralOptimizationRunning()) {
                return QStringLiteral("工程结构优化正在计算，请等待其结束后再开始施工模拟。");
            }
            return QString();
        });
        dialog->setBaselineProvider([this](gt::model::GuiModel* model, QString* label) {
            const auto* current = analysisBaselineModel();
            if (current == nullptr) {
                return false;
            }
            *model = *current;
            *label = constructionBaselineName();
            return true;
        });
        connect(dialog, &ConstructionSimulationDialog::stateChanged, this,
                [this](const QJsonObject& state) {
            if (constructionSimulationState_ == state) return;
            constructionSimulationState_ = state;
            projectDirty_ = true;
            invalidateAiToolCache(QStringLiteral("construction_app_changed"));
            updateProjectFileLabel();
        });
        connect(dialog, &ConstructionSimulationDialog::runningChanged, this, [this](bool running) {
            setStatusOverrideText(running ? QCoreApplication::translate("CGCS", "施工过程正在计算；期间主窗口暂不运行求解。")
                                          : QCoreApplication::translate("CGCS", "施工过程计算已结束。"));
            updateTopSolverControls();
        });
    } else if (baseline) {
        dialog->setCurrentBaseline(*baseline, name);
    }
    if (viewport_) dialog->setDisplayAppearance(*viewport_);
    dialog->show();
    dialog->raise();
    dialog->activateWindow();
}

bool MainWindow::constructionSimulationRunning() const {
    const auto* dialog = qobject_cast<ConstructionSimulationDialog*>(constructionSimulationDialog_.data());
    return dialog && dialog->isRunning();
}

bool MainWindow::refuseSolveWhileConstructionRunning() {
    if (constructionSimulationRunning()) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "施工过程正在计算，请等待其结束或在施工窗口停止计算后再运行求解。"));
        return true;
    }
    if (structuralOptimizationRunning()) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "工程结构优化正在计算，请等待其结束或在优化窗口停止计算后再运行求解。"));
        return true;
    }
    return false;
}

bool MainWindow::closeConstructionSimulationForProjectChange(QString* errorMessage) {
    for (const auto& job : backgroundSolveJobs_) {
        if (!job.running || job.jobKind != QStringLiteral("analysis_globalstability")) continue;
        const QString message = QStringLiteral("整体稳定分析正在计算，请在其 APP 窗口停止计算或等待完成后再切换工程。");
        if (errorMessage) *errorMessage = message;
        setStatusOverrideText(message);
        return false;
    }
    if (constructionSimulationRunning()) {
        const QString message = QStringLiteral("施工过程正在计算，请先在施工 APP 中停止计算，再切换工程。");
        if (errorMessage) *errorMessage = message;
        setStatusOverrideText(message);
        return false;
    }
    disposeConstructionSimulation();
    return true;
}

void MainWindow::disposeConstructionSimulation() {
    if (!constructionSimulationDialog_) return;
    auto* dialog = constructionSimulationDialog_.data();
    disconnect(dialog, nullptr, this, nullptr);
    constructionSimulationDialog_.clear();
    delete dialog;
}

bool MainWindow::constructionPlanContext(ConstructionPlanContext* context, QString* errorMessage) {
    const auto refuse = [errorMessage](const QString& message) {
        if (errorMessage) *errorMessage = message;
        return false;
    };
    if (auto* dialog = qobject_cast<ConstructionSimulationDialog*>(constructionSimulationDialog_.data())) {
        context->appOpen = true;
        context->running = dialog->isRunning();
        context->baseline = dialog->baselineModel();
        context->baselineName = dialog->baselineLabel();
        context->settings = dialog->planSettings();
        context->frameCount = dialog->resultFrameCount();
        return true;
    }
    context->appOpen = false;
    context->running = false;
    if (!constructionSimulationState_.isEmpty()) {
        gt::construction::ConstructionSimulationState stored;
        QString error;
        if (!gt::construction::ConstructionSimulationStorage::decode(constructionSimulationState_, stored, &error)) {
            return refuse(QCoreApplication::translate("CGCS", "工程里保存的施工存档无法读取（%1）；请先打开施工窗口重建基准。").arg(error));
        }
        if (stored.hasBaseline) {
            context->baseline = std::move(stored.baseline);
            context->baselineName = stored.baselineName;
            context->settings = stored.settings.isEmpty()
                                    ? gt::construction::ConstructionPlanEditor::defaultSettings(context->baseline)
                                    : stored.settings;
            context->frameCount = static_cast<int>(stored.result.frames.size());
            return true;
        }
    }
    // 还没建过施工方案：与打开 APP 一样，以当前分析基准模型建立。
    const auto* baseline = analysisBaselineModel();
    if (baseline == nullptr) {
        return refuse(QStringLiteral("当前没有模型，无法建立施工方案。"));
    }
    context->baseline = *baseline;
    context->baselineName = constructionBaselineName();
    context->settings = gt::construction::ConstructionPlanEditor::defaultSettings(context->baseline);
    context->frameCount = 0;
    return true;
}

bool MainWindow::storeConstructionPlan(const ConstructionPlanContext& context,
                                       const QJsonObject& settings,
                                       int focusStage,
                                       QString* errorMessage) {
    if (auto* dialog = qobject_cast<ConstructionSimulationDialog*>(constructionSimulationDialog_.data())) {
        // 窗口会发布 stateChanged，constructionSimulationState_ 随之更新。
        return dialog->applyPlanSettings(settings, focusStage, errorMessage);
    }
    gt::construction::ConstructionSimulationState state;
    state.hasBaseline = true;
    state.baseline = context.baseline;
    state.baselineName = context.baselineName;
    state.settings = settings;
    state.ui = {{QStringLiteral("selectedStage"), focusStage}, {QStringLiteral("workspaceMode"), 0}};
    constructionSimulationState_ = gt::construction::ConstructionSimulationStorage::encode(state);
    projectDirty_ = true;
    invalidateAiToolCache(QStringLiteral("construction_app_changed"));
    updateProjectFileLabel();
    return true;
}
