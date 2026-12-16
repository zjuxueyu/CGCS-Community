#include "MainWindow.h"

#include <algorithm>

#include <QApplication>
#include <QCoreApplication>
#include <QDesktopServices>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QMessageBox>
#include <QProgressDialog>
#include <QUrl>

#include "construction/ConstructionSimulationStorage.h"
#include "dialogs/CalculationReportDialog.h"
#include "export/CalculationReportGenerator.h"

namespace {

// RAII 保护视口状态：计算书批量出图后完整恢复用户原有的视口风格、选项、相机与绑定模型。
struct ViewportReportGuard {
    SceneViewportWidget* viewport = nullptr;
    SceneViewportWidget::DisplayStyle prevStyle;
    SceneViewportWidget::DisplayOptions prevOptions;
    SceneViewportWidget::CameraState prevCamera;

    explicit ViewportReportGuard(SceneViewportWidget* vp) : viewport(vp) {
        if (viewport != nullptr) {
            prevStyle = viewport->displayStyle();
            prevOptions = viewport->displayOptions();
            prevCamera = viewport->cameraState();
        }
    }

    ~ViewportReportGuard() {
        if (viewport != nullptr) {
            viewport->setElementScalarStyle(SceneViewportWidget::ElementScalarStyle{});
            viewport->setNodalScalarStyle(SceneViewportWidget::NodalScalarStyle{});
            viewport->setDisplayStyle(prevStyle);
            viewport->setDisplayOptions(prevOptions);
            viewport->setCameraState(prevCamera);
            viewport->update();
        }
    }
};

} // namespace

bool MainWindow::exportCalculationReportWithConfig(const QString& outputPath,
                                                   const gt::exporting::CalculationReportConfig& config,
                                                   bool showProgressDialog,
                                                   QString* errorMessage) {
    const gt::model::GuiModel* activeModel =
        (hasDesignedModel_ && !designedModel_.generalizedNodes().empty()) ? &designedModel_ : &guiModel_;
    if (activeModel == nullptr || activeModel->generalizedNodes().empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("当前工程中尚无结构模型，无法生成计算书。");
        }
        return false;
    }

    const QFileInfo outInfo(outputPath);
    if (!outInfo.absolutePath().isEmpty()) {
        QDir().mkpath(outInfo.absolutePath());
    }

    std::unique_ptr<QProgressDialog> progress;
    if (showProgressDialog) {
        progress = std::make_unique<QProgressDialog>(QStringLiteral("正在生成 Word 结构计算书..."),
                                                     QStringLiteral("取消"),
                                                     0,
                                                     100,
                                                     this);
        progress->setWindowTitle(QStringLiteral("导出 Word 计算书"));
        progress->setWindowModality(Qt::WindowModal);
        progress->setMinimumDuration(0);
        progress->setValue(0);
        QCoreApplication::processEvents();
    }

    gt::exporting::CalculationReportInput input;
    input.model = activeModel;
    input.parameterDesign = &parameterDesignState_;
    input.shapeDesign = &shapeDesignState_;
    input.topologyDesign = &topologyDesignState_;
    input.analysisTasks = &analysisTaskState_;
    input.constructionSimulationState = constructionSimulationState_;
    input.projectFilePath = currentProjectPath_;

    bool ok = false;
    {
        ViewportReportGuard guard(viewport_);
        const SceneViewportWidget::DisplayStyle baseStyle = guard.prevStyle;
        const SceneViewportWidget::DisplayOptions baseOptions = guard.prevOptions;

        gt::exporting::ViewportCaptureCallback capture3D;
        if (viewport_ != nullptr && config.include3DFigures) {
            capture3D = [this, baseStyle, baseOptions](const gt::exporting::ViewportCaptureRequest& req) -> QImage {
                if (viewport_ == nullptr || req.model == nullptr) {
                    return {};
                }
                SceneViewportWidget::DisplayStyle style = baseStyle;
                if (req.whiteBackground) {
                    style.backgroundMode = SceneViewportWidget::BackgroundMode::SolidColor;
                    style.backgroundColor = QColor(255, 255, 255);
                }
                // 基于软件界面当前线宽做一次性的高清出图补偿（不累乘、不放大节点），避免插入 Word 后线条偏细。
                const double reportLineScale =
                    1.65 * std::clamp(static_cast<double>(req.height) / 900.0, 0.85, 2.0);
                style.cableWidth = std::clamp(baseStyle.cableWidth * reportLineScale, 0.5, 16.0);
                style.rodWidth = std::clamp(baseStyle.rodWidth * reportLineScale, 0.5, 20.0);
                style.beamWidth = std::clamp(baseStyle.beamWidth * reportLineScale, 0.5, 20.0);
                SceneViewportWidget::DisplayOptions opts = baseOptions;
                opts.showConstraints = req.showConstraints;
                opts.showLoads = req.showLoads;
                opts.showReference = req.showReference && req.referenceModel != nullptr;
                opts.showActualSections = req.showActualSections;
                opts.showBrandOverlay = false;
                opts.showIds = false;
                opts.showOnlySelection = false;

                viewport_->setGuiModel(req.model);
                viewport_->setReferenceModel(req.referenceModel);
                viewport_->setDisplayStyle(style);
                viewport_->setDisplayOptions(opts);
                viewport_->setElementScalarStyle(req.elementScalar);
                viewport_->setNodalScalarStyle(req.nodalScalar);
                viewport_->setViewPreset(req.viewPreset);
                viewport_->fitView();
                viewport_->update();
                viewport_->repaint();
                QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);

                return viewport_->renderToImage(QSize(req.width, req.height));
            };
        }

        gt::exporting::ReportProgressCallback progressCb;
        if (progress) {
            QProgressDialog* dlg = progress.get();
            progressCb = [dlg](int pct, const QString& text) -> bool {
                dlg->setValue(pct);
                dlg->setLabelText(text);
                QCoreApplication::processEvents();
                return !dlg->wasCanceled();
            };
        }

        ok = gt::exporting::CalculationReportGenerator::generate(
            outputPath,
            input,
            config,
            capture3D,
            progressCb,
            errorMessage);
    }

    refreshSceneModelBindings();
    if (progress) {
        progress->close();
    }

    if (ok) {
        setStatusOverrideText(QStringLiteral("已导出 Word 计算书：%1").arg(QFileInfo(outputPath).fileName()));
    }
    return ok;
}

void MainWindow::handleExportCalculationReport() {
    const gt::model::GuiModel* activeModel =
        (hasDesignedModel_ && !designedModel_.generalizedNodes().empty()) ? &designedModel_ : &guiModel_;
    if (activeModel == nullptr || activeModel->generalizedNodes().empty()) {
        QMessageBox::information(this,
                                 QStringLiteral("导出 Word 计算书"),
                                 QStringLiteral("当前工程中尚无结构模型，请先建立或打开模型后再导出计算书。"));
        return;
    }

    // 统计各可选模块已有结果数量
    gt::dialogs::CalculationReportDialog::AvailabilitySummary avail;
    auto countDesignTasks = [&](const gt::design::ParameterDesignState& st) {
        for (const auto& t : st.tasks) {
            if (t.hasFormFindingResult || t.hasForceFindingResult) {
                ++avail.designTaskCount;
            }
        }
    };
    countDesignTasks(parameterDesignState_);
    countDesignTasks(shapeDesignState_);
    countDesignTasks(topologyDesignState_);

    for (const auto& task : analysisTaskState_.tasks) {
        if (!task.hasResult) continue;
        const QString type = task.typeKey.trimmed().toLower();
        if (type == QStringLiteral("static")) ++avail.staticTaskCount;
        else if (type == QStringLiteral("modal")) ++avail.modalTaskCount;
        else if (type == QStringLiteral("globalstability")) ++avail.stabilityTaskCount;
        else if (type == QStringLiteral("dynamic")) ++avail.dynamicTaskCount;
    }

    if (!constructionSimulationState_.isEmpty()) {
        gt::construction::ConstructionSimulationState csState;
        if (gt::construction::ConstructionSimulationStorage::decode(constructionSimulationState_, csState)) {
            for (const auto& f : csState.result.frames) {
                if (f.substepIndex + 1 == f.substepCount) {
                    ++avail.constructionStageCount;
                }
            }
        }
    }

    const QString defaultName = currentProjectPath_.trimmed().isEmpty()
                                    ? QStringLiteral("大型空间结构工程")
                                    : QFileInfo(currentProjectPath_).completeBaseName();

    gt::dialogs::CalculationReportDialog dialog(defaultName, avail, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    const gt::exporting::CalculationReportConfig config = dialog.buildConfig();

    const QString baseDir = currentProjectPath_.trimmed().isEmpty()
                                ? QDir::homePath()
                                : QFileInfo(currentProjectPath_).absolutePath();
    const QString suggestedPath =
        QDir(baseDir).filePath(QStringLiteral("%1_结构计算书.docx").arg(config.projectName));

    QString outputPath = QFileDialog::getSaveFileName(this,
                                                      QStringLiteral("保存 Word 结构计算书"),
                                                      suggestedPath,
                                                      QStringLiteral("Word 文档 (*.docx)"));
    if (outputPath.trimmed().isEmpty()) {
        return;
    }
    if (!outputPath.endsWith(QStringLiteral(".docx"), Qt::CaseInsensitive)) {
        outputPath += QStringLiteral(".docx");
    }

    QString errorMessage;
    const bool ok = exportCalculationReportWithConfig(outputPath, config, true, &errorMessage);
    if (!ok) {
        if (!errorMessage.contains(QStringLiteral("取消"))) {
            QMessageBox::warning(this,
                                 QStringLiteral("导出 Word 计算书"),
                                 errorMessage.isEmpty() ? QStringLiteral("Word 计算书生成失败。") : errorMessage);
        }
        return;
    }

    const auto reply = QMessageBox::question(
        this,
        QStringLiteral("Word 计算书已生成"),
        QStringLiteral("结构计算书已成功导出至：\n%1\n\n是否立即打开查看？").arg(QDir::toNativeSeparators(outputPath)),
        QMessageBox::Yes | QMessageBox::No,
        QMessageBox::Yes);
    if (reply == QMessageBox::Yes) {
        QDesktopServices::openUrl(QUrl::fromLocalFile(outputPath));
    }
}
