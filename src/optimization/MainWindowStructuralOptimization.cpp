// MainWindow 的工程结构优化模块：与施工过程模拟一样是独立 APP 窗口，自带基准、
// 设置、结果和视图；只有“应用到模型”才写入工程模型。存档随工程保存。
#include <QCoreApplication>
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "io/ProjectFileService.h"
#include "optimization/StructuralOptimizationWindow.h"

#include <QEventLoop>
#include <QFileInfo>
#include <QMessageBox>

#include <algorithm>
#include <cmath>

namespace {

using Service = gt::analysis::StructuralOptimizationService;

const QString kApplyCancelled = QStringLiteral("已取消应用。");

// What changed in `current` since `baseline` among the subnodes and elements
// the optimization writes; empty when nothing did.
QString optimizationInputMismatch(const gt::model::GuiModel& baseline,
                                  const gt::model::GuiModel& current,
                                  const Service::Options& options) {
    auto subnodeChanged = [&](int subnodeId) {
        const gt::model::Subnode* before = baseline.findSubnode(subnodeId);
        const gt::model::Subnode* now = current.findSubnode(subnodeId);
        if (before == nullptr || now == nullptr) {
            return QCoreApplication::translate("CGCS", "节点 %1 已删除").arg(subnodeId);
        }
        if ((before->preciseLocalCoord - now->preciseLocalCoord).norm()
            > 1.0e-9 * std::max(1.0, before->preciseLocalCoord.norm())) {
            return QCoreApplication::translate("CGCS", "节点 %1 的坐标已修改").arg(subnodeId);
        }
        return QString();
    };
    for (const Service::ShapeVariable& variable : options.shapeVariables) {
        for (const Service::VariableTerm& term : variable.terms) {
            if (term.nodeId <= 0) {
                const QString change = subnodeChanged(term.subnodeId);
                if (!change.isEmpty()) {
                    return change;
                }
                continue;
            }
            // A rigid body moves as a whole: every subnode it had must be where it was.
            const gt::model::GeneralizedNode* before = baseline.findGeneralizedNode(term.nodeId);
            const gt::model::GeneralizedNode* now = current.findGeneralizedNode(term.nodeId);
            if (before == nullptr || now == nullptr) {
                return QCoreApplication::translate("CGCS", "刚体 %1 已删除").arg(term.nodeId);
            }
            if (now->subnodes.size() != before->subnodes.size()) {
                return QCoreApplication::translate("CGCS", "刚体 %1 的子节点已修改").arg(term.nodeId);
            }
            for (const gt::model::Subnode& subnode : before->subnodes) {
                if (!subnodeChanged(subnode.id).isEmpty()) {
                    return QCoreApplication::translate("CGCS", "刚体 %1 已移动或修改").arg(term.nodeId);
                }
            }
        }
    }
    for (const Service::PrestressGroup& group : options.prestressGroups) {
        for (int id : group.lineElementIds) {
            const gt::model::Element* before = baseline.findElement(id);
            const gt::model::Element* now = current.findElement(id);
            if (before == nullptr || now == nullptr || !gt::model::isLineElement(*now)) {
                return QCoreApplication::translate("CGCS", "线单元 %1 已删除").arg(id);
            }
            if (std::abs(before->restLength - now->restLength) > 1.0e-12 * std::max(1.0, std::abs(before->restLength))
                || std::abs(before->stiffness - now->stiffness) > 1.0e-12 * std::max(1.0, std::abs(before->stiffness))) {
                return QCoreApplication::translate("CGCS", "线单元 %1 的原长或刚度已修改").arg(id);
            }
        }
    }
    return {};
}

QString structuralBaselineName(const QString& projectPath) {
    return projectPath.isEmpty() ? QStringLiteral("未命名工程 · 建模模型")
                                 : QCoreApplication::translate("CGCS", "%1 · 建模模型").arg(QFileInfo(projectPath).fileName());
}

} // namespace

void MainWindow::openStructuralOptimizationTool() {
    if (guiModel_.generalizedNodes().empty() && structuralOptimizationState_.isEmpty()) {
        QMessageBox::information(this, QCoreApplication::translate("CGCS", "工程结构优化"), QCoreApplication::translate("CGCS", "请先建立模型，再进行工程结构优化。"));
        return;
    }
    showStructuralOptimizationWindow();
}

StructuralOptimizationWindow* MainWindow::showStructuralOptimizationWindow() {
    auto* window = qobject_cast<StructuralOptimizationWindow*>(structuralOptimizationWindow_.data());
    if (window == nullptr) {
        window = new StructuralOptimizationWindow(guiModel_,
                                                  structuralBaselineName(currentProjectPath_),
                                                  structuralOptimizationState_,
                                                  this);
        structuralOptimizationWindow_ = window;
        window->setAttribute(Qt::WA_DeleteOnClose);
        // 与施工 APP 一样和主窗口同时存在；两边计算互斥。
        window->setWindowModality(Qt::NonModal);
        window->setRunBlocker([this]() -> QString {
            if (solveInProgress_ || sectionOptimizationRunning_) {
                return QStringLiteral("主窗口正在求解，请等待其结束后再开始优化。");
            }
            if (constructionSimulationRunning()) {
                return QStringLiteral("施工过程正在计算，请等待其结束后再开始优化。");
            }
            return QString();
        });
        window->setBaselineProvider([this](gt::model::GuiModel* model, QString* label) {
            if (guiModel_.generalizedNodes().empty()) {
                return false;
            }
            *model = guiModel_;
            *label = structuralBaselineName(currentProjectPath_);
            return true;
        });
        window->setSolverSettingsProvider([this](gt::analysis::FormFindingOptions* formFinding,
                                                 gt::model::SolutionGuess* guess) {
            *formFinding = optimizationSolverOptions();
            if (const gt::model::GuiModel* designModel = designedModel()) {
                if (!designModel->solutionGuess().values.empty()) {
                    *guess = designModel->solutionGuess();
                }
            }
        });
        window->setApplyHandler([this](const gt::model::GuiModel& baseline,
                                       const gt::model::GuiModel& optimized,
                                       const Service::Options& options,
                                       QString* message) {
            const bool ok = applyStructuralOptimization(baseline, optimized, options, message);
            // The user said no; the window has nothing to report.
            if (!ok && message != nullptr && *message == kApplyCancelled) {
                message->clear();
            }
            return ok;
        });
        connect(window, &StructuralOptimizationWindow::stateChanged, this, [this](const QJsonObject& state) {
            if (structuralOptimizationState_ == state) {
                return;
            }
            structuralOptimizationState_ = state;
            projectDirty_ = true;
            invalidateAiToolCache(QStringLiteral("structural_optimization_changed"));
            updateProjectFileLabel();
        });
        connect(window, &StructuralOptimizationWindow::runningChanged, this, [this](bool running) {
            setStatusOverrideText(running ? QCoreApplication::translate("CGCS", "工程结构优化正在计算；期间主窗口暂不运行求解。")
                                          : QCoreApplication::translate("CGCS", "工程结构优化计算已结束。"));
            updateTopSolverControls();
        });
    }
    if (viewport_ != nullptr) {
        window->setDisplayAppearance(*viewport_);
    }
    window->show();
    window->raise();
    window->activateWindow();
    return window;
}

bool MainWindow::runStructuralOptimizationInWindow(const Service::Options& options,
                                                   Service::Result* result,
                                                   bool* stopped,
                                                   QString* error) {
    if (guiModel_.generalizedNodes().empty()) {
        *error = QStringLiteral("当前没有模型。");
        return false;
    }
    QPointer<StructuralOptimizationWindow> window = showStructuralOptimizationWindow();
    if (!window->startRun(guiModel_, structuralBaselineName(currentProjectPath_), options, error)) {
        return false;
    }
    // The run goes on in the window's worker while the window stays usable; the tool waits for its end.
    bool finished = false;
    QEventLoop loop;
    connect(window, &StructuralOptimizationWindow::runFinished, &loop,
            [&](const Service::Result& runResult, bool runStopped) {
                *result = runResult;
                *stopped = runStopped;
                finished = true;
                loop.quit();
            });
    connect(window, &QObject::destroyed, &loop, &QEventLoop::quit);
    loop.exec();
    if (!finished) {
        *result = {};
        result->message = QStringLiteral("工程结构优化窗口已关闭，计算未完成。");
        *stopped = true;
    }
    return true;
}

bool MainWindow::applyStructuralOptimizationInWindow(QString* message) {
    auto* window = qobject_cast<StructuralOptimizationWindow*>(structuralOptimizationWindow_.data());
    if (window == nullptr || !window->isVisible()) {
        *message = QStringLiteral("工程结构优化窗口已关闭，未应用到模型。");
        return false;
    }
    if (window->applyResult(message)) {
        return true;
    }
    if (message->isEmpty()) {
        *message = kApplyCancelled;
    }
    return false;
}

bool MainWindow::structuralOptimizationRunning() const {
    const auto* window = qobject_cast<StructuralOptimizationWindow*>(structuralOptimizationWindow_.data());
    return window != nullptr && window->isRunning();
}

QJsonObject MainWindow::currentStructuralOptimizationState() const {
    if (const auto* window = qobject_cast<StructuralOptimizationWindow*>(structuralOptimizationWindow_.data())) {
        return window->state();
    }
    return structuralOptimizationState_;
}

bool MainWindow::closeStructuralOptimizationForProjectChange(QString* errorMessage) {
    if (structuralOptimizationRunning()) {
        const QString message = QStringLiteral("工程结构优化正在计算，请先在优化窗口停止计算，再切换工程。");
        if (errorMessage != nullptr) {
            *errorMessage = message;
        }
        setStatusOverrideText(message);
        return false;
    }
    disposeStructuralOptimization();
    return true;
}

void MainWindow::disposeStructuralOptimization() {
    if (!structuralOptimizationWindow_) {
        return;
    }
    auto* window = structuralOptimizationWindow_.data();
    disconnect(window, nullptr, this, nullptr);
    structuralOptimizationWindow_.clear();
    delete window;
}

bool MainWindow::applyStructuralOptimization(const gt::model::GuiModel& baseline,
                                             const gt::model::GuiModel& optimized,
                                             const Service::Options& options,
                                             QString* message) {
    const auto refuse = [message](const QString& text) {
        if (message != nullptr) {
            *message = text;
        }
        return false;
    };
    if (solveInProgress_ || sectionOptimizationRunning_ || constructionSimulationRunning()) {
        return refuse(QStringLiteral("主窗口正在求解，请等待其结束后再应用。"));
    }
    const QString mismatch = optimizationInputMismatch(baseline, guiModel_, options);
    if (!mismatch.isEmpty()) {
        return refuse(QCoreApplication::translate("CGCS", "当前模型中%1，与优化基准不同。请以当前模型重建基准后重新优化。").arg(mismatch));
    }
    if (gt::io::ProjectFileService::modelObject(baseline) != gt::io::ProjectFileService::modelObject(guiModel_)
        && QMessageBox::question(this,
                                 QCoreApplication::translate("CGCS", "工程结构优化"),
                                 QCoreApplication::translate("CGCS", "当前模型在建立优化基准后有其他修改，优化结果是在原基准上得到的。仍要应用吗？"),
                                 QMessageBox::Yes | QMessageBox::No,
                                 QMessageBox::No)
               != QMessageBox::Yes) {
        return refuse(kApplyCancelled);
    }
    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("工程结构优化"))) {
        return refuse(kApplyCancelled);
    }
    // Only the variables' subnodes (with their type1 elements' rest lengths and
    // beams' reference ends) and the groups' initial strains change.
    gt::model::GuiModel updated = guiModel_;
    QString error;
    if (!Service::applyOptimizedModel(optimized, options, &updated, &error)) {
        discardLatestModellingUndoSnapshot();
        return refuse(QCoreApplication::translate("CGCS", "写回失败：%1").arg(error));
    }
    guiModel_ = std::move(updated);
    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState();
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    // The before/after results are shown in the optimization window; no analysis tasks are made here.
    setStatusOverrideText(QCoreApplication::translate("CGCS", "工程结构优化：已应用到模型。"));
    if (message != nullptr) {
        *message = QStringLiteral("已应用到模型。");
    }
    return true;
}
