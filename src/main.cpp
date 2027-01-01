#include "ui/UiLanguage.h"
#include <QTranslator>
#include <QSettings>
#include <QMessageBox>
#include <QApplication>
#include <QShortcut>
#include <QAction>
#include "CommunityStart.h"
#include "model/MembraneMesher.h"
#include "model/LineElementLength.h"
#ifdef GT_HAS_MKL_PARDISO
#include <Eigen/PardisoSupport>
#endif

#include "util/ExceptionText.h"
#include <QDateTime>
#include <QDoubleSpinBox>
#include <QDialog>
#include <QPushButton>
#include <QSpinBox>
#include <QTableWidget>
#include <QTimer>
#include <QDir>
#include <QFileInfo>
#include <QFile>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QJsonValue>
#include <QIcon>
#include <QPainter>
#include <QPalette>
#include <QPixmap>
#include <QRegularExpression>
#include <QStyle>
#include <QStyleFactory>
#include <QString>
#include <QStringList>
#include <QSurfaceFormat>
#include <QSplashScreen>
#include <QTemporaryDir>
#include <QTextStream>

#include <Eigen/SVD>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <array>
#include <optional>
#include <random>
#include <set>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "AppVersion.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/FormFindingService.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/BeamDistributedLoad.h"
#include "analysis/LevenbergMarquardtSolver.h"
#include "analysis/ModalAnalysisService.h"
#include "analysis/SectionOptimizationService.h"
#include "analysis/SensitivityAnalysisService.h"
#include "analysis/StaticFrictionAnalysisService.h"
#include "dialogs/JointDriveDialog.h"
#include "dialogs/SteppedDriveAdapter.h"
#include "dialogs/DynamicAnalysisTaskDialog.h"
#include "export/CalculationReportGenerator.h"
#include "io/CadGeometryImportService.h"
#include "model/DesignBaselineService.h"
#include "model/FormFindingResultApplier.h"
#include "io/AnsysApdlExportService.h"
#include "io/AnsysApdlFileService.h"
#include "io/MidasMgtFileService.h"
#include "io/ProjectFileService.h"
#include "analysis/CableJumpProject.h"
#include "templates/MotorQuadruped.h"
#include "io/TxtModelFileService.h"
#include <cstdio>

#include "MainWindow.h"
#include "design/ParameterDesignWorkflow.h"
#include "model/MembraneCuttingPatternService.h"
#include "model/MembraneMeshArrangement.h"
#include "ui/ChineseLocalization.h"
#include "ui/UiScale.h"

namespace {

// --selftest-design-workflow：设计工作流任务序自测。
// 复现并守护两个已修 bug：①任务被删除后 ensure 补建落在向量末尾导致树内顺序
// 交换（找形排到稳定之后）；②乱序状态下"运行稳定性"按向量下标清下游、误清平衡
// 结果导致误报"请先完成平衡求解"（现按 workflowStepRank 判下游）。
int runDesignWorkflowSelfTest() {
    using namespace gt::design;
    int failures = 0;
    const auto check = [&failures](bool ok, const char* name) {
        std::fprintf(stdout, "  [%s] %s\n", ok ? "ok" : "FAIL", name);
        if (!ok) {
            ++failures;
        }
    };
    const auto stepKeys = [](const ParameterDesignState& state) {
        QStringList keys;
        for (const ParameterDesignTask& task : state.tasks) {
            keys << task.stepKey;
        }
        return keys.join(QStringLiteral(","));
    };
    const auto removeStep = [](ParameterDesignState& state, const QString& stepKey) {
        const int idx = findStepIndex(state, stepKey);
        if (idx >= 0) {
            state.tasks.remove(idx);
        }
    };

    std::fprintf(stdout, "[test] canonical creation\n");
    ParameterDesignState parameter;
    ensureParameterWorkflow(parameter);
    check(stepKeys(parameter) == QStringLiteral("initiallagrange,equilibrium,stability"),
          "parameter workflow created in canonical order");
    ParameterDesignState topology;
    ensureTopologyWorkflow(topology);
    check(stepKeys(topology) == QStringLiteral("topology,selfstress,forceopt,equilibrium,stability"),
          "topology workflow created in canonical order");
    ParameterDesignState shape;
    ensureShapeWorkflow(shape);
    check(stepKeys(shape) == QStringLiteral("selfstress,forceopt,equilibrium,stability"),
          "shape workflow created in canonical order");

    std::fprintf(stdout, "[test] re-created step returns to canonical slot after deletion\n");
    removeStep(parameter, QStringLiteral("equilibrium"));
    ensureParameterWorkflow(parameter);
    check(stepKeys(parameter) == QStringLiteral("initiallagrange,equilibrium,stability"),
          "parameter equilibrium re-created before stability");
    removeStep(topology, QStringLiteral("forceopt"));
    removeStep(topology, QStringLiteral("selfstress"));
    ensureTopologyWorkflow(topology);
    check(stepKeys(topology) == QStringLiteral("topology,selfstress,forceopt,equilibrium,stability"),
          "topology middle steps re-created in canonical slots");

    std::fprintf(stdout, "[test] legacy out-of-order state self-heals\n");
    ParameterDesignState legacy;
    legacy.tasks.push_back(makeParameterTask(1, QStringLiteral("initiallagrange"),
                                             QStringLiteral("initiallagrange"), QStringLiteral("Estimate initial guess")));
    legacy.tasks.push_back(makeParameterTask(3, QStringLiteral("stabilityanalysis"),
                                             QStringLiteral("stability"), QStringLiteral("Stability")));
    legacy.tasks.push_back(makeParameterTask(4, QStringLiteral("formfinding"),
                                             QStringLiteral("equilibrium"), QStringLiteral("Equilibrium")));
    legacy.tasks[2].hasFormFindingResult = true;   // 平衡已算完
    legacy.tasks[2].runtimeStatus = QStringLiteral("completed");
    ensureParameterWorkflow(legacy);
    check(stepKeys(legacy) == QStringLiteral("initiallagrange,equilibrium,stability"),
          "swapped legacy order healed to canonical");
    const int equilibriumIdx = findStepIndex(legacy, QStringLiteral("equilibrium"));
    check(equilibriumIdx >= 0 && legacy.tasks[equilibriumIdx].hasFormFindingResult
              && legacy.tasks[equilibriumIdx].id == 4,
          "sort keeps task identity and completed equilibrium result");

    std::fprintf(stdout, "[test] downstream ranking for run-step cleanup\n");
    check(workflowStepRank(QStringLiteral("parameter"), QStringLiteral("stability"))
              > workflowStepRank(QStringLiteral("parameter"), QStringLiteral("equilibrium")),
          "stability ranks after equilibrium (running stability must not clear it)");
    check(workflowStepRank(QStringLiteral("topology"), QStringLiteral("equilibrium"))
              > workflowStepRank(QStringLiteral("topology"), QStringLiteral("forceopt")),
          "equilibrium ranks after forceopt in topology workflow");
    check(workflowStepRank(QStringLiteral("parameter"), QStringLiteral("unknownstep"))
              > workflowStepRank(QStringLiteral("parameter"), QStringLiteral("stability")),
          "unknown steps rank after known steps");

    std::fprintf(stdout, failures == 0 ? "=== PASSED (0 failure(s)) ===\n"
                                       : "=== FAILED (%d failure(s)) ===\n", failures);
    return failures == 0 ? 0 : 1;
}

QPixmap createStartupSplashPixmap() {
    constexpr int splashWidth = 720;
    constexpr int splashHeight = 420;

    QPixmap splashPixmap(splashWidth, splashHeight);
    splashPixmap.fill(Qt::transparent);

    QPainter painter(&splashPixmap);
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::SmoothPixmapTransform, true);

    const QRectF backgroundRect(0.0, 0.0, splashWidth, splashHeight);
    QLinearGradient backgroundGradient(backgroundRect.topLeft(), backgroundRect.bottomLeft());
    backgroundGradient.setColorAt(0.0, QColor(26, 31, 37));
    backgroundGradient.setColorAt(0.78, QColor(18, 22, 27));
    backgroundGradient.setColorAt(1.0, QColor(15, 19, 24));
    painter.fillRect(backgroundRect, backgroundGradient);

    QRadialGradient vignette(QPointF(splashWidth * 0.48, splashHeight * 0.35), splashWidth * 0.62);
    vignette.setColorAt(0.0, QColor(88, 128, 190, 42));
    vignette.setColorAt(0.62, QColor(60, 80, 110, 12));
    vignette.setColorAt(1.0, QColor(0, 0, 0, 70));
    painter.fillRect(backgroundRect, vignette);

    const QPixmap logoPixmap(QStringLiteral(":/symbols/logo_cropped.png"));
    if (!logoPixmap.isNull()) {
        const int logoSize = 292;
        const QPixmap scaledLogo = logoPixmap.scaled(logoSize,
                                                     logoSize,
                                                     Qt::KeepAspectRatio,
                                                     Qt::SmoothTransformation);
        const QPoint logoTopLeft((splashWidth - scaledLogo.width()) / 2,
                                 34);
        painter.drawPixmap(logoTopLeft, scaledLogo);
    }

    QFont titleFont(QStringLiteral("Segoe UI"));
    titleFont.setPixelSize(42);
    titleFont.setWeight(QFont::DemiBold);
    titleFont.setLetterSpacing(QFont::AbsoluteSpacing, 5.0);
    painter.setFont(titleFont);
    painter.setPen(QColor(105, 156, 245));
    painter.drawText(QRectF(0, 305, splashWidth, 56),
                     Qt::AlignHCenter | Qt::AlignVCenter,
                     QStringLiteral("CGCS"));

    QFont subtitleFont(QStringLiteral("Segoe UI"));
    subtitleFont.setPixelSize(16);
    subtitleFont.setWeight(QFont::Medium);
    subtitleFont.setLetterSpacing(QFont::AbsoluteSpacing, 0.9);
    painter.setFont(subtitleFont);
    painter.setPen(QColor(138, 151, 164));
    painter.drawText(QRectF(0, 358, splashWidth, 30),
                     Qt::AlignHCenter | Qt::AlignVCenter,
                     QStringLiteral("constrained general cable structures"));

    QFont creditFont(QStringLiteral("Microsoft YaHei UI"));
    creditFont.setPixelSize(12);
    creditFont.setWeight(QFont::Normal);
    painter.setFont(creditFont);
    painter.setPen(QColor(107, 120, 133));
    painter.drawText(QRectF(0, 392, splashWidth, 20),
                     Qt::AlignHCenter | Qt::AlignVCenter,
                     QStringLiteral("北京工业大学空间结构研究团队开发"));

    return splashPixmap;
}

const gt::model::GuiModel* diagnosticAnalysisBaseline(const gt::io::ProjectWorkspace& workspace) {
    if (!workspace.hasDesignedModel || workspace.designedModel.generalizedNodes().empty()) {
        return nullptr;
    }
    if (workspace.designedModelStageKey.trimmed().toLower() == QStringLiteral("modelling_baseline")) {
        return &workspace.designedModel;
    }
    const QString workflowKey = workspace.designedModelWorkflowKey.trimmed().toLower();
    if (workflowKey == QStringLiteral("topology")
        && gt::design::hasCompletedEquilibrium(workspace.topologyDesignState)) {
        return &workspace.designedModel;
    }
    if (workflowKey == QStringLiteral("shape")
        && gt::design::hasCompletedEquilibrium(workspace.shapeDesignState)) {
        return &workspace.designedModel;
    }
    if (workflowKey == QStringLiteral("parameter")
        && gt::design::hasCompletedEquilibrium(workspace.parameterDesignState)) {
        return &workspace.designedModel;
    }
    return &workspace.designedModel;
}

const gt::analysis::AnalysisTask* firstStaticTask(const gt::analysis::AnalysisTaskState& state) {
    for (const gt::analysis::AnalysisTask& task : state.tasks) {
        if (task.typeKey.trimmed().toLower() == QStringLiteral("static")) {
            return &task;
        }
    }
    return nullptr;
}

const gt::analysis::AnalysisTask* firstDrivenTask(const gt::analysis::AnalysisTaskState& state) {
    for (const gt::analysis::AnalysisTask& task : state.tasks) {
        if (task.typeKey.trimmed().toLower() == QStringLiteral("drivensimulation")) {
            return &task;
        }
    }
    return nullptr;
}

const gt::analysis::AnalysisTask* drivenTaskById(const gt::analysis::AnalysisTaskState& state,
                                                 int taskId) {
    if (taskId <= 0) {
        return nullptr;
    }
    for (const gt::analysis::AnalysisTask& task : state.tasks) {
        if (task.id == taskId
            && task.typeKey.trimmed().toLower() == QStringLiteral("drivensimulation")) {
            return &task;
        }
    }
    return nullptr;
}

const gt::design::ParameterDesignTask* firstFormFindingTask(
    const gt::design::ParameterDesignState& state) {
    for (const gt::design::ParameterDesignTask& task : state.tasks) {
        if (task.typeKey.trimmed().toLower() == QStringLiteral("formfinding")
            && task.stepKey.trimmed().toLower() == QStringLiteral("equilibrium")) {
            return &task;
        }
    }
    return nullptr;
}

const gt::design::ParameterDesignTask* firstStabilityTask(
    const gt::design::ParameterDesignState& state) {
    for (const gt::design::ParameterDesignTask& task : state.tasks) {
        if (task.typeKey.trimmed().toLower() == QStringLiteral("stabilityanalysis")) {
            return &task;
        }
    }
    return nullptr;
}

struct DiagnosticStabilityBase {
    QString source = QStringLiteral("unknown");
    gt::model::GuiModel model;
    gt::analysis::FormFindingResult result;
};

bool resolveDiagnosticStabilityBase(const gt::io::ProjectWorkspace& workspace,
                                    const QString& workflow,
                                    const gt::design::ParameterDesignState& state,
                                    DiagnosticStabilityBase* baseOut,
                                    QString* errorMessage) {
    if (baseOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Invalid stability diagnostic output buffer.");
        }
        return false;
    }

    const gt::design::ParameterDesignTask* equilibriumTask = firstFormFindingTask(state);
    if (equilibriumTask != nullptr && equilibriumTask->hasFormFindingResult) {
        if (state.hasDesignModel && !state.designModel.generalizedNodes().empty()) {
            baseOut->model = state.designModel;
        } else if (workspace.hasDesignedModel
                   && workspace.designedModelWorkflowKey.trimmed().toLower() == workflow
                   && !workspace.designedModel.generalizedNodes().empty()) {
            baseOut->model = workspace.designedModel;
        } else {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("No designed model for stability analysis.");
            }
            return false;
        }
        baseOut->result = equilibriumTask->formFindingResult;
        baseOut->source = QStringLiteral("design_equilibrium");
        return true;
    }

    const gt::analysis::AnalysisTask* staticTask = firstStaticTask(workspace.analysisTaskState);
    if (staticTask == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("No completed equilibrium or static result for stability analysis.");
        }
        return false;
    }

    if (!staticTask->hasResult
        || gt::analysis::normalizedTaskStatus(staticTask->runtimeStatus) != QStringLiteral("completed")) {
        const gt::model::GuiModel* baselineModel = diagnosticAnalysisBaseline(workspace);
        if (baselineModel == nullptr) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("No analysis-ready model for temporary static base solve.");
            }
            return false;
        }

        gt::analysis::FormFindingOptions options = staticTask->options;
        options.considerLoads = staticTask->options.considerLoads
                                && !staticTask->options.activeLoadGroupIds.empty();
        options.considerGroundContact =
            staticTask->options.considerGroundContact && baselineModel->groundContactOptions().enabled;
        options.iterationCallback = {};
        options.stageCallback = {};

        gt::analysis::FormFindingResult staticResult =
            gt::analysis::FormFindingService::run(*baselineModel, options);
        if (staticResult.exitFlag <= 0 || staticResult.solution.size() <= 0) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Temporary static base solve failed for stability analysis.");
            }
            return false;
        }

        QString previewError;
        if (!gt::analysis::buildPreviewModelFromResultFrame(*baselineModel,
                                                            staticResult,
                                                            &baseOut->model,
                                                            &previewError)) {
            if (errorMessage != nullptr) {
                *errorMessage = previewError.isEmpty()
                                    ? QStringLiteral("Failed to build temporary static result model.")
                                    : previewError;
            }
            return false;
        }
        baseOut->result = std::move(staticResult);
        baseOut->source = QStringLiteral("temporary_static_analysis");
        return true;
    }

    const gt::analysis::FormFindingResult* staticResult = &staticTask->result;
    if (staticTask->staticResult.finalStep.formFindingResult.solution.size() > 0) {
        staticResult = &staticTask->staticResult.finalStep.formFindingResult;
    }
    if (staticResult->solution.size() <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Completed static task has no solution vector.");
        }
        return false;
    }

    if (!staticTask->resultModel.generalizedNodes().empty()) {
        baseOut->model = staticTask->resultModel;
    } else if (!staticTask->staticResult.finalStep.previewModel.generalizedNodes().empty()) {
        baseOut->model = staticTask->staticResult.finalStep.previewModel;
    } else if (!staticTask->staticResult.referenceModel.generalizedNodes().empty()) {
        QString previewError;
        if (gt::analysis::buildPreviewModelFromResultFrame(staticTask->staticResult.referenceModel,
                                                           *staticResult,
                                                           &baseOut->model,
                                                           &previewError)) {
            // Built from the compact saved result.
        } else {
            baseOut->model = staticTask->staticResult.referenceModel;
        }
    } else if (!workspace.modellingModel.generalizedNodes().empty()) {
        QString previewError;
        if (gt::analysis::buildPreviewModelFromResultFrame(workspace.modellingModel,
                                                           *staticResult,
                                                           &baseOut->model,
                                                           &previewError)) {
            // Built from the compact saved result.
        } else {
            baseOut->model = workspace.modellingModel;
        }
    }

    if (baseOut->model.generalizedNodes().empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Completed static task has no usable result model.");
        }
        return false;
    }

    baseOut->result = *staticResult;
    baseOut->source = QStringLiteral("static_analysis");
    return true;
}

const gt::design::ParameterDesignState* diagnosticDesignStateForWorkflow(
    const gt::io::ProjectWorkspace& workspace,
    const QString& workflowKey) {
    const QString normalized = workflowKey.trimmed().toLower();
    if (normalized == QStringLiteral("topology")) {
        return &workspace.topologyDesignState;
    }
    if (normalized == QStringLiteral("shape")) {
        return &workspace.shapeDesignState;
    }
    return &workspace.parameterDesignState;
}

QString diagnosticResolvedWorkflow(const gt::io::ProjectWorkspace& workspace,
                                   const QString& requestedWorkflow) {
    const QString ownerWorkflow = workspace.designedModelWorkflowKey.trimmed().toLower();
    if (ownerWorkflow == QStringLiteral("topology")
        || ownerWorkflow == QStringLiteral("shape")
        || ownerWorkflow == QStringLiteral("parameter")) {
        return ownerWorkflow;
    }
    const QString requested = requestedWorkflow.trimmed().toLower();
    if (requested == QStringLiteral("topology") || requested == QStringLiteral("shape")) {
        return requested;
    }
    return QStringLiteral("parameter");
}

QString defaultDesignDiagnosticLogPath(const QString& workflowKey) {
    QDir dir(QCoreApplication::applicationDirPath());
    dir.mkpath(QStringLiteral("logs"));
    return dir.filePath(QStringLiteral("diagnose_design_%1_%2.csv")
                            .arg(workflowKey,
                                 QDateTime::currentDateTime().toString(
                                     QStringLiteral("yyyyMMdd_hhmmss"))));
}


bool resolveDiagnosticDrivenBase(const gt::io::ProjectWorkspace& workspace,
                                 const gt::analysis::DrivenSimulationOptions& options,
                                 gt::analysis::FormFindingResult* resultOut,
                                 gt::model::GuiModel* modelOut,
                                 QString* errorMessage) {
    if (resultOut == nullptr || modelOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Invalid diagnostic output buffers.");
        }
        return false;
    }
    const gt::model::GuiModel* baselineModel = diagnosticAnalysisBaseline(workspace);
    if (baselineModel == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("No analysis-ready designed model in project.");
        }
        return false;
    }

    const QString workflow = diagnosticResolvedWorkflow(workspace, options.baseTaskSourceKey);
    const gt::design::ParameterDesignState* state =
        diagnosticDesignStateForWorkflow(workspace, workflow);
    if (state == nullptr || !gt::design::hasCompletedEquilibrium(*state)) {
        *resultOut = gt::analysis::FormFindingResult();
        *modelOut = *baselineModel;
        modelOut->setGroundContactOptions(workspace.modellingModel.groundContactOptions(), false);
        return true;
    }

    const auto taskIt = std::find_if(state->tasks.begin(),
                                     state->tasks.end(),
                                     [&options](const gt::design::ParameterDesignTask& task) {
                                         return task.id == options.baseTaskId
                                                && task.typeKey == QStringLiteral("formfinding")
                                                && gt::design::normalizedTaskStatus(task.runtimeStatus)
                                                       == QStringLiteral("completed")
                                                && task.hasFormFindingResult;
                                     });
    if (taskIt == state->tasks.end()) {
        *resultOut = gt::analysis::FormFindingResult();
        *modelOut = *baselineModel;
        modelOut->setGroundContactOptions(workspace.modellingModel.groundContactOptions(), false);
        return true;
    }

    *resultOut = taskIt->formFindingResult;
    *modelOut = *baselineModel;
    modelOut->setGroundContactOptions(workspace.modellingModel.groundContactOptions(), false);
    return true;
}

bool resolveDiagnosticStaticBase(const gt::io::ProjectWorkspace& workspace,
                                 gt::analysis::FormFindingResult* resultOut,
                                 gt::model::GuiModel* modelOut,
                                 QString* errorMessage) {
    if (resultOut == nullptr || modelOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Invalid diagnostic output buffers.");
        }
        return false;
    }

    const gt::model::GuiModel* baselineModel = diagnosticAnalysisBaseline(workspace);
    if (baselineModel == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("No analysis-ready designed model in project.");
        }
        return false;
    }

    const QString workflow = diagnosticResolvedWorkflow(workspace, QString());
    const gt::design::ParameterDesignState* state =
        diagnosticDesignStateForWorkflow(workspace, workflow);
    if (state == nullptr || !gt::design::hasCompletedEquilibrium(*state)) {
        *resultOut = gt::analysis::FormFindingResult();
        *modelOut = *baselineModel;
        modelOut->setGroundContactOptions(workspace.modellingModel.groundContactOptions(), false);
        return true;
    }

    const gt::design::ParameterDesignTask* task = firstFormFindingTask(*state);
    if (task == nullptr
        || gt::design::normalizedTaskStatus(task->runtimeStatus) != QStringLiteral("completed")
        || !task->hasFormFindingResult) {
        *resultOut = gt::analysis::FormFindingResult();
        *modelOut = *baselineModel;
        modelOut->setGroundContactOptions(workspace.modellingModel.groundContactOptions(), false);
        return true;
    }

    *resultOut = task->formFindingResult;
    *modelOut = *baselineModel;
    modelOut->setGroundContactOptions(workspace.modellingModel.groundContactOptions(), false);
    return true;
}

gt::math::Vector rebaseDiagnosticFormFindingState(
    const gt::analysis::FormFindingResult& formResult,
    const gt::analysis::SolverTables& currentTables) {
    const gt::analysis::CasadiEquilibriumSystem system =
        gt::analysis::CasadiEquilibriumSystemBuilder::build(currentTables);

    gt::math::Vector qPart = system.initialGuess.head(system.dofNumber);
    gt::math::Vector lambdaPart = gt::math::Vector::Zero(system.constraintNumber);

    if (formResult.dofNumber > 0 && formResult.solution.size() >= formResult.dofNumber) {
        if (formResult.dofNumber == system.dofNumber) {
            qPart = formResult.solution.head(formResult.dofNumber);
        }
        const gt::math::Vector oldLambda =
            formResult.solution.tail(formResult.solution.size() - formResult.dofNumber);
        const int copyCount = std::min<int>(oldLambda.size(), system.constraintNumber);
        if (copyCount > 0) {
            lambdaPart.head(copyCount) = oldLambda.head(copyCount);
        }
    }

    gt::math::Vector rebased = gt::math::Vector::Zero(system.unknownNumber);
    if (qPart.size() > 0) {
        rebased.head(system.dofNumber) = qPart;
    }
    if (lambdaPart.size() > 0) {
        rebased.tail(system.constraintNumber) = lambdaPart;
    }
    return rebased;
}

bool applyDiagnosticStaticLoadStepping(gt::model::GuiModel& model,
                                       double scaleFactor,
                                       const std::vector<int>& activeLoadGroupIds,
                                       int steppedLoadGroupId) {
    const auto loads = model.loads();
    for (const auto& load : loads) {
        if (std::find(activeLoadGroupIds.begin(), activeLoadGroupIds.end(), load.groupId)
            == activeLoadGroupIds.end()) {
            continue;
        }
        const double groupScale =
            steppedLoadGroupId > 0 && load.groupId == steppedLoadGroupId ? scaleFactor : 1.0;
        const QVector3D force(static_cast<float>(load.preciseForce(0) * groupScale),
                              static_cast<float>(load.preciseForce(1) * groupScale),
                              static_cast<float>(load.preciseForce(2) * groupScale));
        if (!model.updateLoad(load.id, load.targetSubnodeId, load.groupId, force)) {
            return false;
        }
    }
    return true;
}

bool solveDiagnosticStaticBase(const gt::io::ProjectWorkspace& workspace,
                               gt::analysis::FormFindingResult* resultOut,
                               gt::model::GuiModel* modelOut,
                               QString* sourceOut,
                               QString* errorMessage) {
    if (resultOut == nullptr || modelOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Invalid static base output buffers.");
        }
        return false;
    }

    const gt::model::GuiModel* baselineModelPtr = diagnosticAnalysisBaseline(workspace);
    if (baselineModelPtr == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("No analysis-ready designed model in project.");
        }
        return false;
    }
    gt::model::GuiModel baselineModel = *baselineModelPtr;

    gt::analysis::AnalysisTask fallbackStaticTask =
        gt::analysis::makeStaticTask(gt::analysis::nextTaskId(workspace.analysisTaskState),
                                     QStringLiteral("Diagnostic Static"));
    const gt::analysis::AnalysisTask* savedStaticTask = firstStaticTask(workspace.analysisTaskState);
    const gt::analysis::AnalysisTask& sourceTask =
        savedStaticTask != nullptr ? *savedStaticTask : fallbackStaticTask;

    gt::analysis::FormFindingResult initialBaseResult;
    gt::model::GuiModel staticBaseModel;
    QString staticBaseError;
    if (!resolveDiagnosticStaticBase(workspace,
                                     &initialBaseResult,
                                     &staticBaseModel,
                                     &staticBaseError)) {
        if (errorMessage != nullptr) {
            *errorMessage = staticBaseError;
        }
        return false;
    }

    gt::analysis::FormFindingOptions options = sourceTask.options;
    options.considerLoads = sourceTask.options.considerLoads
                             && !sourceTask.options.activeLoadGroupIds.empty();
    options.considerGroundContact =
        sourceTask.options.considerGroundContact && baselineModel.groundContactOptions().enabled;
    options.iterationCallback = {};
    options.stageCallback = {};

    const bool requestedLoadStepping =
        sourceTask.staticResult.loadSteppingEnabled || sourceTask.staticResult.stepCount > 1;
    const int stepCount = requestedLoadStepping
                              ? std::max(2, sourceTask.staticResult.stepCount)
                              : 1;
    const int steppedLoadGroupId = sourceTask.staticResult.steppedLoadGroupId;
    const bool steppedGroupActive =
        requestedLoadStepping
        && steppedLoadGroupId > 0
        && std::find(sourceTask.options.activeLoadGroupIds.begin(),
                     sourceTask.options.activeLoadGroupIds.end(),
                     steppedLoadGroupId) != sourceTask.options.activeLoadGroupIds.end();
    const bool runLoadStepping = requestedLoadStepping && steppedGroupActive;

    gt::analysis::FormFindingResult finalResult;
    gt::math::Vector previousSolution;
    const int totalSteps = runLoadStepping ? stepCount : 1;
    for (int stepIndex = 0; stepIndex < totalSteps; ++stepIndex) {
        const double loadFactor =
            runLoadStepping
                ? static_cast<double>(stepIndex + 1) / static_cast<double>(totalSteps)
                : 1.0;
        gt::model::GuiModel stepModel = baselineModel;
        if (runLoadStepping
            && !applyDiagnosticStaticLoadStepping(stepModel,
                                                  loadFactor,
                                                  sourceTask.options.activeLoadGroupIds,
                                                  steppedLoadGroupId)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to apply load stepping.");
            }
            return false;
        }

        gt::analysis::FormFindingOptions stepOptions = options;
        if (previousSolution.size() > 0) {
            stepOptions.initialGuess = previousSolution;
        } else {
            const gt::analysis::SolverTables previewTables =
                gt::analysis::FormFindingModelBuilder::build(stepModel, stepOptions);
            const gt::math::Vector rebasedInitialState =
                rebaseDiagnosticFormFindingState(initialBaseResult, previewTables);
            if (rebasedInitialState.size() > 0) {
                stepOptions.initialGuess = rebasedInitialState;
            }
        }

        finalResult = gt::analysis::FormFindingService::run(stepModel, stepOptions);
        if (finalResult.exitFlag <= 0 || finalResult.solution.size() <= 0) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Static base solve failed.");
            }
            return false;
        }
        previousSolution = finalResult.solution;
    }

    gt::model::GuiModel resultModel;
    QString previewError;
    if (!gt::analysis::buildPreviewModelFromResultFrame(baselineModel,
                                                        finalResult,
                                                        &resultModel,
                                                        &previewError)) {
        resultModel = baselineModel;
    }

    *resultOut = std::move(finalResult);
    *modelOut = std::move(resultModel);
    if (sourceOut != nullptr) {
        *sourceOut = runLoadStepping
                         ? QStringLiteral("solved_static_analysis_load_stepping")
                         : QStringLiteral("solved_static_analysis");
    }
    return true;
}

bool solveDiagnosticStaticModel(const gt::model::GuiModel& baselineModel,
                                const gt::analysis::AnalysisTask& sourceTask,
                                const gt::analysis::FormFindingResult& initialBaseResult,
                                gt::analysis::FormFindingResult* resultOut,
                                QString* errorMessage) {
    if (resultOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Invalid static model output buffer.");
        }
        return false;
    }

    gt::analysis::FormFindingOptions options = sourceTask.options;
    options.considerLoads = sourceTask.options.considerLoads
                             && !sourceTask.options.activeLoadGroupIds.empty();
    options.considerGroundContact =
        sourceTask.options.considerGroundContact && baselineModel.groundContactOptions().enabled;
    options.iterationCallback = {};
    options.stageCallback = {};

    const bool requestedLoadStepping =
        sourceTask.staticResult.loadSteppingEnabled || sourceTask.staticResult.stepCount > 1;
    const int stepCount = requestedLoadStepping
                              ? std::max(2, sourceTask.staticResult.stepCount)
                              : 1;
    const int steppedLoadGroupId = sourceTask.staticResult.steppedLoadGroupId;
    const bool steppedGroupActive =
        requestedLoadStepping
        && steppedLoadGroupId > 0
        && std::find(sourceTask.options.activeLoadGroupIds.begin(),
                     sourceTask.options.activeLoadGroupIds.end(),
                     steppedLoadGroupId) != sourceTask.options.activeLoadGroupIds.end();
    const bool runLoadStepping = requestedLoadStepping && steppedGroupActive;

    gt::analysis::FormFindingResult finalResult;
    gt::math::Vector previousSolution;
    const int totalSteps = runLoadStepping ? stepCount : 1;
    for (int stepIndex = 0; stepIndex < totalSteps; ++stepIndex) {
        const double loadFactor =
            runLoadStepping
                ? static_cast<double>(stepIndex + 1) / static_cast<double>(totalSteps)
                : 1.0;
        gt::model::GuiModel stepModel = baselineModel;
        if (runLoadStepping
            && !applyDiagnosticStaticLoadStepping(stepModel,
                                                  loadFactor,
                                                  sourceTask.options.activeLoadGroupIds,
                                                  steppedLoadGroupId)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to apply diagnostic load stepping.");
            }
            return false;
        }

        gt::analysis::FormFindingOptions stepOptions = options;
        if (previousSolution.size() > 0) {
            stepOptions.initialGuess = previousSolution;
        } else {
            const gt::analysis::SolverTables previewTables =
                gt::analysis::FormFindingModelBuilder::build(stepModel, stepOptions);
            const gt::math::Vector rebasedInitialState =
                rebaseDiagnosticFormFindingState(initialBaseResult, previewTables);
            if (rebasedInitialState.size() > 0) {
                stepOptions.initialGuess = rebasedInitialState;
            }
        }

        finalResult = gt::analysis::FormFindingService::run(stepModel, stepOptions);
        if (finalResult.exitFlag <= 0 || finalResult.solution.size() <= 0) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Diagnostic static solve failed.");
            }
            return false;
        }
        previousSolution = finalResult.solution;
    }

    *resultOut = std::move(finalResult);
    return true;
}

QString defaultDiagnosticLogPath() {
    QDir dir(QCoreApplication::applicationDirPath());
    dir.mkpath(QStringLiteral("logs"));
    return dir.filePath(QStringLiteral("diagnose_robot_static_lmx_%1.csv")
                            .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_hhmmss"))));
}

QString defaultDrivenDiagnosticLogPath() {
    QDir dir(QCoreApplication::applicationDirPath());
    dir.mkpath(QStringLiteral("logs"));
    return dir.filePath(QStringLiteral("diagnose_driven_%1.csv")
                            .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_hhmmss"))));
}

QString csvQuote(QString value) {
    value.replace(QStringLiteral("\""), QStringLiteral("\"\""));
    return QStringLiteral("\"%1\"").arg(value);
}

QString diagnosticJacobianPath(const QString& logPath) {
    QFileInfo info(logPath);
    const QString baseName = info.completeBaseName();
    const QString suffix = info.suffix().isEmpty() ? QStringLiteral("txt") : QStringLiteral("txt");
    return info.dir().filePath(QStringLiteral("%1_jacobian.%2").arg(baseName, suffix));
}

QString diagnosticWeakDirectionPath(const QString& logPath) {
    QFileInfo info(logPath);
    return info.dir().filePath(QStringLiteral("%1_lmx_weak_direction.csv").arg(info.completeBaseName()));
}

QString diagnosticBeamFormulationOverride(const QStringList& args) {
    const int optionIndex = args.indexOf(QStringLiteral("--beam-formulation"));
    if (optionIndex < 0 || optionIndex + 1 >= args.size()) {
        return QString();
    }
    const QString formulation = args.at(optionIndex + 1).trimmed().toLower();
    if (formulation == QStringLiteral("legacy_stiffness_matrix") || formulation == gt::model::diagnosticEulerBeam) {
        return gt::model::diagnosticEulerBeam;
    }
    if (formulation == QStringLiteral("corotational_straight") || formulation == gt::model::timoshenkoBeam) {
        return gt::model::timoshenkoBeam;
    }
    return QString();
}

QStringList diagnosticPositionalArgs(const QStringList& args) {
    QStringList positional;
    positional.reserve(args.size());
    for (int idx = 0; idx < args.size(); ++idx) {
        if (args.at(idx) == QStringLiteral("--beam-formulation")) {
            ++idx;
            continue;
        }
        positional.push_back(args.at(idx));
    }
    return positional;
}

int diagnoseModelPerformance(const QStringList& args) {
    if (args.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-model-performance <model.txt|model.cgcs> [algorithm] [maxIterations]\n";
        return 64;
    }

    const QString modelPath = args.at(2);
    const QString algorithm =
        args.size() >= 4 ? gt::analysis::normalizedFormFindingAlgorithm(args.at(3))
                         : QStringLiteral("improved_lm");
    int maxIterations = 1;
    if (args.size() >= 5) {
        bool ok = false;
        const int parsed = args.at(4).toInt(&ok);
        if (ok && parsed > 0) {
            maxIterations = parsed;
        }
    }

    QTextStream out(stdout);
    QElapsedTimer totalTimer;
    totalTimer.start();
    QElapsedTimer stageTimer;

    gt::model::GuiModel model;
    QString errorMessage;

    stageTimer.start();
    if (modelPath.endsWith(QStringLiteral(".mgt"), Qt::CaseInsensitive)) {
        if (!gt::io::MidasMgtFileService::loadGuiModel(modelPath, model, &errorMessage)) {
            QTextStream(stderr) << "Failed to load mgt model: " << errorMessage << "\n";
            return 2;
        }
    } else if (gt::io::AnsysApdlFileService::isApdlFile(modelPath)) {
        if (!gt::io::AnsysApdlFileService::loadGuiModel(modelPath, model, &errorMessage)) {
            QTextStream(stderr) << "Failed to load ANSYS APDL model: " << errorMessage << "\n";
            return 2;
        }
    } else if (modelPath.endsWith(QStringLiteral(".txt"), Qt::CaseInsensitive)) {
        if (!gt::io::TxtModelFileService::loadGuiModel(modelPath, model, &errorMessage)) {
            QTextStream(stderr) << "Failed to load txt model: " << errorMessage << "\n";
            return 2;
        }
    } else {
        if (!gt::io::ProjectFileService::loadGuiModel(modelPath, model, &errorMessage)) {
            QTextStream(stderr) << "Failed to load cgcs model: " << errorMessage << "\n";
            return 2;
        }
    }
    const qint64 loadMs = stageTimer.elapsed();

    gt::analysis::FormFindingOptions options;
    options.solverAlgorithm = algorithm;
    options.considerLoads = true;
    options.considerSelfWeight = false;
    options.considerGroundContact = model.groundContactOptions().enabled;
    options.maxIterations = maxIterations;

    stageTimer.restart();
    const gt::analysis::SolverTables tables =
        gt::analysis::FormFindingModelBuilder::build(model, options);
    const qint64 tablesMs = stageTimer.elapsed();

    stageTimer.restart();
    const gt::analysis::CasadiEquilibriumSystem system =
        gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
    const qint64 systemBuildMs = stageTimer.elapsed();

    stageTimer.restart();
    const gt::math::Vector residual = system.residualFunction(system.initialGuess);
    const qint64 residualMs = stageTimer.elapsed();
    const double residualRms = gt::analysis::residualRmsNorm(residual);

    stageTimer.restart();
    const gt::math::SparseMatrix sparseJacobian =
        system.sparseJacobianFunction(system.initialGuess);
    const qint64 sparseJacobianMs = stageTimer.elapsed();

    stageTimer.restart();
    const gt::math::Matrix denseJacobian =
        system.jacobianFunction(system.initialGuess);
    const qint64 denseJacobianMs = stageTimer.elapsed();

    stageTimer.restart();
    const gt::analysis::FormFindingResult solveResult =
        gt::analysis::FormFindingService::run(model, options);
    const qint64 solveMs = stageTimer.elapsed();

    out << "model," << modelPath << "\n";
    out << "algorithm," << algorithm << "\n";
    out << "maxIterations," << maxIterations << "\n";
    out << "nodes," << model.generalizedNodes().size() << "\n";
    out << "lineElements," << model.elements().size() << "\n";
    out << "beamElements," << model.beamElements().size() << "\n";
    out << "loads," << model.loads().size() << "\n";
    out << "constraints," << model.constraints().size() << "\n";
    out << "solverNodes," << tables.nodeTable.rows() << "\n";
    out << "dofNumber," << system.dofNumber << "\n";
    out << "constraintNumber," << system.constraintNumber << "\n";
    out << "unknownNumber," << system.unknownNumber << "\n";
    out << "derivativeBackend," << system.derivativeBackend << "\n";
    out << "derivativeBackendReason," << system.derivativeBackendReason << "\n";
    out << "residualSize," << residual.size() << "\n";
    out << "sparseJacobianRows," << sparseJacobian.rows() << "\n";
    out << "sparseJacobianCols," << sparseJacobian.cols() << "\n";
    out << "sparseJacobianNonZeros," << sparseJacobian.nonZeros() << "\n";
    out << "denseJacobianRows," << denseJacobian.rows() << "\n";
    out << "denseJacobianCols," << denseJacobian.cols() << "\n";
    out << "initialResidualRms," << residualRms << "\n";
    out << "solveExitFlag," << solveResult.exitFlag << "\n";
    out << "solveIterations," << solveResult.output.iterations << "\n";
    out << "solveResidualRms," << gt::analysis::residualRmsNorm(solveResult.residual) << "\n";
    out << "linearSolveMethod," << solveResult.output.linearSolveMethod << "\n";
    out << "timeLoadMs," << loadMs << "\n";
    out << "timeTablesMs," << tablesMs << "\n";
    out << "timeCasadiSystemBuildMs," << systemBuildMs << "\n";
    out << "timeInitialResidualMs," << residualMs << "\n";
    out << "timeInitialSparseJacobianMs," << sparseJacobianMs << "\n";
    out << "timeInitialDenseJacobianMs," << denseJacobianMs << "\n";
    out << "timeSolveMs," << solveMs << "\n";
    out << "solveResidualEvalTimeMs," << solveResult.output.residualEvalTimeMs << "\n";
    out << "solveJacobianEvalTimeMs," << solveResult.output.jacobianEvalTimeMs << "\n";
    out << "solveNormalEquationTimeMs," << solveResult.output.normalEquationTimeMs << "\n";
    out << "solveLinearSolveTimeMs," << solveResult.output.linearSolveTimeMs << "\n";
    out << "totalMs," << totalTimer.elapsed() << "\n";
    out.flush();
    return 0;
}

int diagnoseCadImport(const QStringList& args) {
    if (args.size() < 3) {
        QTextStream(stderr) << "Usage: cgcs --diagnose-cad-import <model.igs|model.iges>\n";
        return 64;
    }

    gt::model::GuiModel model;
    QString message;
    QElapsedTimer timer;
    timer.start();
    const bool ok = gt::io::CadGeometryImportService::loadGuiModel(args.at(2), model, &message);

    QTextStream out(stdout);
    out << "ok," << (ok ? 1 : 0) << "\n";
    out << "elapsedMs," << timer.elapsed() << "\n";
    out << "nodes," << model.generalizedNodes().size() << "\n";
    out << "lineElements," << model.elements().size() << "\n";
    out << "beamElements," << model.beamElements().size() << "\n";
    out << "message,\""
        << message.replace('"', QStringLiteral("\"\"")).replace('\n', QStringLiteral(" | "))
        << "\"\n";
    out.flush();
    return ok ? 0 : 1;
}

void applyDiagnosticBeamFormulationOverride(gt::model::GuiModel* model, const QString& formulation) {
    if (model == nullptr || formulation.trimmed().isEmpty()) {
        return;
    }
    std::vector<gt::model::BeamElement> beamElements = model->beamElements();
    bool changed = false;
    for (gt::model::BeamElement& beamElement : beamElements) {
        if (beamElement.formulation != formulation) {
            beamElement.formulation = formulation;
            changed = true;
        }
    }
    if (!changed) {
        return;
    }

    const gt::model::SolutionGuess solutionGuess = model->solutionGuess();
    model->replaceData(model->generalizedNodes(),
                       model->elements(),
                       model->loadGroups(),
                       model->loads(),
                       model->lineLoads(),
                       model->surfaceLoads(),
                       model->constraints(),
                       model->superElements(),
                       model->nodeGroups(),
                       model->elementGroups(),
                       beamElements,
                       model->temperatureLoads());
    if (!solutionGuess.values.empty()) {
        model->setSolutionGuess(solutionGuess);
    }
}

QString summarizeBeamFormulations(const gt::model::GuiModel& model) {
    const auto& beams = model.beamElements();
    const auto eulerCount = std::count_if(beams.begin(), beams.end(), [](const auto& beam) {
        return beam.formulation == gt::model::diagnosticEulerBeam;
    });
    return QStringLiteral("timoshenko=%1 diagnosticEuler=%2 total=%3")
        .arg(beams.size() - eulerCount).arg(eulerCount).arg(beams.size());
}

double maxSolvedDisplacementMagnitude(const gt::model::GuiModel& model,
                                      const gt::analysis::FormFindingResult& result) {
    double maxValue = 0.0;
    for (const auto& node : model.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            const auto solvedIt = result.solvedSubnodeCoords.find(subnode.id);
            if (solvedIt == result.solvedSubnodeCoords.end()) {
                continue;
            }
            const double displacement = (solvedIt->second - subnode.preciseLocalCoord).norm();
            maxValue = std::max(maxValue, displacement);
        }
    }
    return maxValue;
}

QString diagnosticSidecarCsvPath(const QString& logPath, const QString& suffix) {
    QFileInfo info(logPath);
    const QString baseName = info.completeBaseName().isEmpty()
        ? QStringLiteral("diagnostic")
        : info.completeBaseName();
    const QString fileName = baseName + suffix + QStringLiteral(".csv");
    return info.dir().filePath(fileName);
}

bool exportSolvedSubnodeCsv(const QString& path,
                            const gt::model::GuiModel& model,
                            const gt::analysis::FormFindingResult& result,
                            QString* errorMessage) {
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }

    QTextStream out(&file);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(17);
    out << "subnodeId,nodeId,nodeName,subnodeName,x0,y0,z0,x,y,z,dx,dy,dz,dispMag\n";
    for (const auto& node : model.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            const auto solvedIt = result.solvedSubnodeCoords.find(subnode.id);
            if (solvedIt == result.solvedSubnodeCoords.end()) {
                continue;
            }
            const gt::math::Vector3 delta = solvedIt->second - subnode.preciseLocalCoord;
            out << subnode.id << ","
                << node.id << ","
                << csvQuote(node.name) << ","
                << csvQuote(subnode.name) << ","
                << subnode.preciseLocalCoord.x() << ","
                << subnode.preciseLocalCoord.y() << ","
                << subnode.preciseLocalCoord.z() << ","
                << solvedIt->second.x() << ","
                << solvedIt->second.y() << ","
                << solvedIt->second.z() << ","
                << delta.x() << ","
                << delta.y() << ","
                << delta.z() << ","
                << delta.norm() << "\n";
        }
    }
    return true;
}

bool exportBeamForceCsv(const QString& path,
                        const gt::analysis::FormFindingResult& result,
                        QString* errorMessage) {
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }

    QTextStream out(&file);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(17);
    out << "row,beamElementId,startSolverNodeId,endSolverNodeId,axialForce\n";
    const int rowCount = static_cast<int>(result.tables.beamElementRecords.size());
    for (int row = 0; row < rowCount; ++row) {
        const auto& record = result.tables.beamElementRecords[static_cast<std::size_t>(row)];
        const double axialForce = row < static_cast<int>(result.beamElementForces.size())
            ? result.beamElementForces[static_cast<std::size_t>(row)]
            : 0.0;
        out << (row + 1) << ","
            << record.id << ","
            << record.startSolverNodeId << ","
            << record.endSolverNodeId << ","
            << axialForce << "\n";
    }
    return true;
}

bool exportLineForceCsv(const QString& path,
                        const gt::model::GuiModel& model,
                        const gt::analysis::FormFindingResult& result,
                        QString* errorMessage) {
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }

    std::unordered_map<int, double> forceByElementId;
    const std::size_t pairCount =
        std::min(result.tables.modelElementIds.size(), result.elementForces.size());
    forceByElementId.reserve(pairCount);
    for (std::size_t idx = 0; idx < pairCount; ++idx) {
        forceByElementId[result.tables.modelElementIds[idx]] = result.elementForces[idx];
    }

    QTextStream out(&file);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(17);
    out << "elementId,name,role,analysisType,segmentIndex,startSubnodeId,endSubnodeId,force,source\n";
    for (const auto& element : model.elements()) {
        if (!gt::model::isLineElement(element)) {
            continue;
        }
        const auto segmentIt = result.elementSegmentForces.find(element.id);
        if (segmentIt != result.elementSegmentForces.end()
            && element.subnodeIds.size() >= 2
            && segmentIt->second.size() == element.subnodeIds.size() - 1) {
            for (std::size_t segIdx = 0; segIdx < segmentIt->second.size(); ++segIdx) {
                out << element.id << ","
                    << csvQuote(element.name) << ","
                    << csvQuote(element.role) << ","
                    << element.analysisType << ","
                    << static_cast<int>(segIdx + 1) << ","
                    << element.subnodeIds[segIdx] << ","
                    << element.subnodeIds[segIdx + 1] << ","
                    << segmentIt->second[segIdx] << ","
                    << "segment\n";
            }
            continue;
        }

        const auto forceIt = forceByElementId.find(element.id);
        out << element.id << ","
            << csvQuote(element.name) << ","
            << csvQuote(element.role) << ","
            << element.analysisType << ","
            << 0 << ","
            << (element.subnodeIds.empty() ? 0 : element.subnodeIds.front()) << ","
            << (element.subnodeIds.size() >= 2 ? element.subnodeIds.back() : 0) << ","
            << (forceIt != forceByElementId.end() ? forceIt->second : 0.0) << ","
            << "element\n";
    }
    return true;
}

QString summarizeBeamForces(const gt::analysis::FormFindingResult& result) {
    if (result.beamElementForces.empty()) {
        return QStringLiteral("none");
    }
    double minForce = std::numeric_limits<double>::infinity();
    double maxForce = -std::numeric_limits<double>::infinity();
    double maxAbsForce = 0.0;
    for (double force : result.beamElementForces) {
        minForce = std::min(minForce, force);
        maxForce = std::max(maxForce, force);
        maxAbsForce = std::max(maxAbsForce, std::abs(force));
    }
    return QStringLiteral("count=%1 min=%2 max=%3 maxAbs=%4 first=%5")
        .arg(result.beamElementForces.size())
        .arg(minForce, 0, 'e', 6)
        .arg(maxForce, 0, 'e', 6)
        .arg(maxAbsForce, 0, 'e', 6)
        .arg(result.beamElementForces.front(), 0, 'e', 6);
}

gt::math::Vector buildLoadOnlyResidual(const gt::analysis::CasadiEquilibriumSystem& loadedSystem,
                                       const gt::analysis::CasadiEquilibriumSystem& noLoadSystem,
                                       const gt::math::Vector& x) {
    gt::math::Vector noLoadX = noLoadSystem.initialGuess;
    if (noLoadX.size() == noLoadSystem.unknownNumber) {
        const int copyCount = std::min<int>(x.size(), noLoadX.size());
        noLoadX.head(copyCount) = x.head(copyCount);
    }
    const gt::math::Vector loadedResidual = loadedSystem.residualFunction(x);
    const gt::math::Vector noLoadResidual = noLoadSystem.residualFunction(noLoadX);
    gt::math::Vector loadOnlyResidual = gt::math::Vector::Zero(loadedResidual.size());
    const int copyCount = std::min<int>(loadedResidual.size(), noLoadResidual.size());
    loadOnlyResidual.head(copyCount) = loadedResidual.head(copyCount) - noLoadResidual.head(copyCount);
    return loadOnlyResidual;
}

double cosineBetween(const gt::math::Vector& a, const gt::math::Vector& b) {
    const double denominator = a.norm() * b.norm();
    return denominator > 0.0 ? a.dot(b) / denominator : 0.0;
}

struct EquationBlockStats {
    QString name;
    int count = 0;
    double residualNorm = 0.0;
    double residualRms = 0.0;
    double residualMaxAbs = 0.0;
    double jacobianRowNormMin = 0.0;
    double jacobianRowNormMedian = 0.0;
    double jacobianRowNormMax = 0.0;
};

double medianOfSorted(std::vector<double> values) {
    if (values.empty()) {
        return 0.0;
    }
    std::sort(values.begin(), values.end());
    const std::size_t middle = values.size() / 2;
    if (values.size() % 2 == 0) {
        return 0.5 * (values[middle - 1] + values[middle]);
    }
    return values[middle];
}

EquationBlockStats collectEquationBlockStats(const QString& name,
                                             const std::vector<int>& rows,
                                             const gt::math::Vector& residual,
                                             const gt::math::Matrix& jacobian) {
    EquationBlockStats stats;
    stats.name = name;
    stats.count = static_cast<int>(rows.size());
    if (rows.empty()) {
        return stats;
    }

    double residualNormSq = 0.0;
    std::vector<double> rowNorms;
    rowNorms.reserve(rows.size());
    for (int row : rows) {
        if (row < 0 || row >= residual.size() || row >= jacobian.rows()) {
            continue;
        }
        const double residualValue = residual(row);
        residualNormSq += residualValue * residualValue;
        stats.residualMaxAbs = std::max(stats.residualMaxAbs, std::abs(residualValue));
        rowNorms.push_back(jacobian.row(row).norm());
    }

    stats.residualNorm = std::sqrt(std::max(0.0, residualNormSq));
    stats.residualRms = stats.count > 0
                            ? stats.residualNorm / std::sqrt(static_cast<double>(stats.count))
                            : 0.0;
    if (!rowNorms.empty()) {
        const auto [minIt, maxIt] = std::minmax_element(rowNorms.begin(), rowNorms.end());
        stats.jacobianRowNormMin = *minIt;
        stats.jacobianRowNormMax = *maxIt;
        stats.jacobianRowNormMedian = medianOfSorted(std::move(rowNorms));
    }
    return stats;
}

std::vector<EquationBlockStats> equationBlockStats(const gt::analysis::SolverTables& tables,
                                                   const gt::analysis::CasadiEquilibriumSystem& system,
                                                   const gt::math::Vector& residual,
                                                   const gt::math::Matrix& jacobian) {
    std::vector<int> translationalRows;
    std::vector<int> rotationalRows;
    std::vector<int> otherDofRows;
    std::vector<int> constraintRows;
    translationalRows.reserve(static_cast<std::size_t>(system.dofNumber));
    rotationalRows.reserve(static_cast<std::size_t>(system.dofNumber));
    otherDofRows.reserve(static_cast<std::size_t>(system.dofNumber));
    constraintRows.reserve(static_cast<std::size_t>(std::max(0, system.constraintNumber)));

    std::vector<char> classified(static_cast<std::size_t>(std::max(0, system.dofNumber)), 0);
    auto addRow = [&](int row, std::vector<int>* target) {
        if (target == nullptr || row < 0 || row >= system.dofNumber) {
            return;
        }
        target->push_back(row);
        classified[static_cast<std::size_t>(row)] = 1;
    };

    for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0) {
            continue;
        }

        if (record.solverType == 3 || record.solverType == 6) {
            addRow(record.baseIndex + 0, &translationalRows);
            addRow(record.baseIndex + 1, &translationalRows);
            addRow(record.baseIndex + 2, &translationalRows);
            addRow(record.baseIndex + 3, &rotationalRows);
            addRow(record.baseIndex + 4, &rotationalRows);
            addRow(record.baseIndex + 5, &rotationalRows);
        } else if (record.solverType == 2) {
            addRow(record.baseIndex + 0, &translationalRows);
            addRow(record.baseIndex + 1, &translationalRows);
            addRow(record.baseIndex + 2, &translationalRows);
            addRow(record.baseIndex + 3, &rotationalRows);
            addRow(record.baseIndex + 4, &rotationalRows);
        } else if (record.solverType == 4) {
            addRow(record.baseIndex + 0, &translationalRows);
            addRow(record.baseIndex + 1, &translationalRows);
            addRow(record.baseIndex + 2, &translationalRows);
        }
    }

    for (int row = 0; row < system.dofNumber; ++row) {
        if (!classified[static_cast<std::size_t>(row)]) {
            otherDofRows.push_back(row);
        }
    }
    for (int row = system.dofNumber;
         row < system.dofNumber + system.constraintNumber
         && row < residual.size()
         && row < jacobian.rows();
         ++row) {
        constraintRows.push_back(row);
    }

    std::vector<EquationBlockStats> stats;
    stats.push_back(collectEquationBlockStats(QStringLiteral("translation_equilibrium"),
                                              translationalRows,
                                              residual,
                                              jacobian));
    stats.push_back(collectEquationBlockStats(QStringLiteral("rotation_equilibrium"),
                                              rotationalRows,
                                              residual,
                                              jacobian));
    if (!otherDofRows.empty()) {
        stats.push_back(collectEquationBlockStats(QStringLiteral("other_dof_equilibrium"),
                                                  otherDofRows,
                                                  residual,
                                                  jacobian));
    }
    stats.push_back(collectEquationBlockStats(QStringLiteral("constraints"),
                                              constraintRows,
                                              residual,
                                              jacobian));
    return stats;
}

void writeJacobianDiagnostics(const QString& path,
                              const gt::model::GuiModel& model,
                              const gt::analysis::FormFindingOptions& options,
                              const gt::analysis::FormFindingResult& result) {
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        return;
    }
    QTextStream out(&file);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(17);

    const gt::analysis::SolverTables tables = gt::analysis::FormFindingModelBuilder::build(model, options);
    const gt::analysis::CasadiEquilibriumSystem system =
        gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
    const gt::math::Vector x =
        result.solution.size() == system.unknownNumber ? result.solution : system.initialGuess;
    const gt::math::Vector residual = system.residualFunction(x);
    const gt::math::Matrix jacobian = system.jacobianFunction(x);
    const gt::math::Vector gradient = jacobian.transpose() * residual;
    const double residualNorm = residual.norm();
    const double residualRms = gt::analysis::residualRmsNorm(residual);
    const double gradientNorm = gradient.norm();
    const double projectedGradientRatio =
        residualNorm > 0.0 ? gradientNorm / residualNorm : 0.0;

    Eigen::BDCSVD<gt::math::Matrix> svd(jacobian, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const auto singularValues = svd.singularValues();
    const double sigmaMax = singularValues.size() > 0 ? singularValues(0) : 0.0;
    const double rankTolerance =
        sigmaMax * std::max(jacobian.rows(), jacobian.cols()) * std::numeric_limits<double>::epsilon() * 100.0;
    int numericalRank = 0;
    double sigmaMinNonzero = 0.0;
    for (int idx = 0; idx < singularValues.size(); ++idx) {
        if (singularValues(idx) > rankTolerance) {
            ++numericalRank;
            sigmaMinNonzero = singularValues(idx);
        }
    }
    const double conditionNumber =
        sigmaMinNonzero > 0.0 ? sigmaMax / sigmaMinNonzero : std::numeric_limits<double>::infinity();

    double residualInRangeNorm = 0.0;
    double residualNullNorm = residualNorm;
    if (singularValues.size() > 0 && svd.matrixU().cols() == singularValues.size()) {
        const gt::math::Vector uTr = svd.matrixU().transpose() * residual;
        double rangeSq = 0.0;
        for (int idx = 0; idx < singularValues.size(); ++idx) {
            if (singularValues(idx) > rankTolerance) {
                rangeSq += uTr(idx) * uTr(idx);
            }
        }
        residualInRangeNorm = std::sqrt(std::max(0.0, rangeSq));
        residualNullNorm = std::sqrt(std::max(0.0, residualNorm * residualNorm - rangeSq));
    }
    const double nullResidualRatio =
        residualNorm > 0.0 ? residualNullNorm / residualNorm : 0.0;

    out << "algorithm=" << options.solverAlgorithm << "\n";
    out << "exitFlag=" << result.exitFlag << "\n";
    out << "iterations=" << result.output.iterations << "\n";
    out << "dofNumber=" << result.dofNumber << "\n";
    out << "constraintNumber=" << result.constraintNumber << "\n";
    out << "unknownNumber=" << result.unknownNumber << "\n";
    out << "residualNorm=" << residualNorm << "\n";
    out << "residualRms=" << residualRms << "\n";
    out << "gradientNorm=||JTr||=" << gradientNorm << "\n";
    out << "gradientNormOverResidualNorm=" << projectedGradientRatio << "\n";
    out << "jacobianRows=" << jacobian.rows() << "\n";
    out << "jacobianCols=" << jacobian.cols() << "\n";
    out << "numericalRank=" << numericalRank << "\n";
    out << "rankTolerance=" << rankTolerance << "\n";
    out << "sigmaMax=" << sigmaMax << "\n";
    out << "sigmaMinNonzero=" << sigmaMinNonzero << "\n";
    out << "conditionNumber=" << conditionNumber << "\n";
    out << "residualInJacobianRangeNorm=" << residualInRangeNorm << "\n";
    out << "residualOrthogonalToJacobianRangeNorm=" << residualNullNorm << "\n";
    out << "orthogonalResidualRatio=" << nullResidualRatio << "\n";
    out << "singularValuesHead=";
    const int singularValueCount = static_cast<int>(singularValues.size());
    for (int idx = 0; idx < std::min(10, singularValueCount); ++idx) {
        if (idx > 0) {
            out << ",";
        }
        out << singularValues(idx);
    }
    out << "\n";
    out << "singularValuesTail=";
    const int tailStart = std::max(0, singularValueCount - 10);
    for (int idx = tailStart; idx < singularValueCount; ++idx) {
        if (idx > tailStart) {
            out << ",";
        }
        out << singularValues(idx);
    }
    out << "\n";

    out << "equationBlockStats=name,count,residualNorm,residualRms,residualMaxAbs,"
           "jacobianRowNormMin,jacobianRowNormMedian,jacobianRowNormMax\n";
    for (const EquationBlockStats& stats : equationBlockStats(tables, system, residual, jacobian)) {
        out << stats.name << ","
            << stats.count << ","
            << stats.residualNorm << ","
            << stats.residualRms << ","
            << stats.residualMaxAbs << ","
            << stats.jacobianRowNormMin << ","
            << stats.jacobianRowNormMedian << ","
            << stats.jacobianRowNormMax << "\n";
    }

    if (svd.matrixU().cols() == singularValueCount
        && svd.matrixV().cols() == singularValueCount) {
        out << "nearNullModes=index,sigma,residualProjection,qNorm,txNorm,tyNorm,tzNorm,rotNorm,otherNorm\n";
        const int nearNullStart = numericalRank < singularValueCount
                                      ? numericalRank
                                      : std::max(0, singularValueCount - std::min(3, singularValueCount));
        for (int svIndex = nearNullStart; svIndex < singularValueCount; ++svIndex) {
            const gt::math::Vector v = svd.matrixV().col(svIndex);
            double txSq = 0.0;
            double tySq = 0.0;
            double tzSq = 0.0;
            double rotSq = 0.0;
            double classifiedSq = 0.0;

            for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
                if (record.baseIndex < 0) {
                    continue;
                }
                auto addTrans = [&](int offset, double* accumulator) {
                    const int index = record.baseIndex + offset;
                    if (index >= 0 && index < system.dofNumber && index < v.size()) {
                        const double value = v(index);
                        *accumulator += value * value;
                        classifiedSq += value * value;
                    }
                };
                auto addRot = [&](int offset) {
                    const int index = record.baseIndex + offset;
                    if (index >= 0 && index < system.dofNumber && index < v.size()) {
                        const double value = v(index);
                        rotSq += value * value;
                        classifiedSq += value * value;
                    }
                };

                if (record.solverType == 3) {
                    addTrans(0, &txSq);
                    addTrans(1, &tySq);
                    addTrans(2, &tzSq);
                    addRot(3);
                    addRot(4);
                    addRot(5);
                } else if (record.solverType == 2) {
                    addTrans(0, &txSq);
                    addTrans(1, &tySq);
                    addTrans(2, &tzSq);
                    addRot(3);
                    addRot(4);
                } else if (record.solverType == 4) {
                    addTrans(0, &txSq);
                    addTrans(1, &tySq);
                    addTrans(2, &tzSq);
                }
            }

            const double qNorm = v.head(system.dofNumber).norm();
            const double residualProjection = svd.matrixU().col(svIndex).dot(residual);
            const double otherSq = std::max(0.0, qNorm * qNorm - classifiedSq);
            out << svIndex << ","
                << singularValues(svIndex) << ","
                << residualProjection << ","
                << qNorm << ","
                << std::sqrt(txSq) << ","
                << std::sqrt(tySq) << ","
                << std::sqrt(tzSq) << ","
                << std::sqrt(rotSq) << ","
                << std::sqrt(otherSq) << "\n";
        }
    }
}

int diagnoseStatic(const QStringList& args,
                   const QString& forcedAlgorithm,
                   int projectArgIndex,
                   int logArgIndex) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr) << "Usage: cgcs --diagnose-static <project.cgcs> <algorithm> [log.csv] [maxIterations]\n";
        return 64;
    }

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(positionalArgs.at(projectArgIndex), workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }

    const gt::model::GuiModel* baselineModelPtr = diagnosticAnalysisBaseline(workspace);
    if (baselineModelPtr == nullptr) {
        QTextStream(stderr) << "No analysis-ready designed model in project.\n";
        return 3;
    }
    gt::model::GuiModel baselineModel = *baselineModelPtr;
    const QString beamFormulationOverride = diagnosticBeamFormulationOverride(args);
    applyDiagnosticBeamFormulationOverride(&baselineModel, beamFormulationOverride);

    gt::analysis::AnalysisTask fallbackStaticTask =
        gt::analysis::makeStaticTask(gt::analysis::nextTaskId(workspace.analysisTaskState),
                                     QStringLiteral("Diagnostic Static"));
    const gt::analysis::AnalysisTask* savedStaticTask = firstStaticTask(workspace.analysisTaskState);
    const gt::analysis::AnalysisTask& sourceTask =
        savedStaticTask != nullptr ? *savedStaticTask : fallbackStaticTask;

    gt::analysis::FormFindingOptions baseOptions = sourceTask.options;
    baseOptions.solverAlgorithm = forcedAlgorithm;
    baseOptions.considerLoads = sourceTask.options.considerLoads
                                 && !sourceTask.options.activeLoadGroupIds.empty();
    baseOptions.considerGroundContact = baselineModel.groundContactOptions().enabled;
    baseOptions.iterationCallback = {};
    const int iterationArgIndex = logArgIndex + 1;
    if (positionalArgs.size() > iterationArgIndex) {
        bool ok = false;
        const int maxIterations = positionalArgs.at(iterationArgIndex).toInt(&ok);
        if (ok && maxIterations > 0) {
            baseOptions.maxIterations = maxIterations;
        }
    }

    const QString logPath =
        positionalArgs.size() > logArgIndex ? positionalArgs.at(logArgIndex) : defaultDiagnosticLogPath();
    QFile logFile(logPath);
    if (!logFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        QTextStream(stderr) << "Failed to open log: " << logFile.errorString() << "\n";
        return 4;
    }
    QTextStream log(&logFile);
    log.setRealNumberNotation(QTextStream::ScientificNotation);
    log.setRealNumberPrecision(17);
    log << "phase,step,totalSteps,loadFactor,iteration,residualRms,lambda,a,stepNorm,accepted\n";

    const QString weakDirectionPath = diagnosticWeakDirectionPath(logPath);
    QFile weakDirectionFile(weakDirectionPath);
    const bool writeWeakDirection =
        forcedAlgorithm == QStringLiteral("lm_x")
        && weakDirectionFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text);
    QTextStream weakDirectionLog(&weakDirectionFile);
    if (writeWeakDirection) {
        weakDirectionLog.setRealNumberNotation(QTextStream::ScientificNotation);
        weakDirectionLog.setRealNumberPrecision(17);
        weakDirectionLog << "step,iteration,lambda,a,alpha,residualRms,trialResidualRms,"
                         << "stepNorm,loadDirectionDot,loadDirectionCos,physicalLoadWork,"
                         << "physicalLoadCos,loadedNodeCount\n";
    }

    QTextStream out(stdout);
    out << "Project: " << positionalArgs.at(projectArgIndex) << "\n";
    out << "Log: " << logPath << "\n";
    out << "Baseline nodes/elements/loads/constraints: "
        << baselineModel.generalizedNodes().size() << "/"
        << baselineModel.elements().size() << "/"
        << baselineModel.loads().size() << "/"
        << baselineModel.constraints().size() << "\n";
    out << "Beam formulations: " << summarizeBeamFormulations(baselineModel);
    if (!beamFormulationOverride.isEmpty()) {
        out << " | override=" << beamFormulationOverride;
    }
    out << "\n";
    const auto& ground = baselineModel.groundContactOptions();
    const auto& modellingGround = workspace.modellingModel.groundContactOptions();
    out << "Modelling ground enabled/stiffness/z/activation/smooth: "
        << (modellingGround.enabled ? "yes" : "no") << "/"
        << modellingGround.stiffness << "/"
        << modellingGround.groundZ << "/"
        << modellingGround.activationDistance << "/"
        << modellingGround.smoothWidth << "\n";
    out << "Ground enabled/stiffness/z/activation/smooth: "
        << (ground.enabled ? "yes" : "no") << "/"
        << ground.stiffness << "/"
        << ground.groundZ << "/"
        << ground.activationDistance << "/"
        << ground.smoothWidth << "\n";
    out << "Static task: " << sourceTask.name
        << " | saved algorithm " << sourceTask.options.solverAlgorithm
        << " | forced algorithm " << forcedAlgorithm
        << " | tol " << baseOptions.residualTolerance
        << " | maxIter " << baseOptions.maxIterations << "\n";

    const bool requestedLoadStepping =
        sourceTask.staticResult.loadSteppingEnabled || sourceTask.staticResult.stepCount > 1;
    const int stepCount = requestedLoadStepping
                              ? std::max(2, sourceTask.staticResult.stepCount)
                              : 1;
    const int steppedLoadGroupId = sourceTask.staticResult.steppedLoadGroupId;
    const bool steppedGroupActive =
        requestedLoadStepping
        && steppedLoadGroupId > 0
        && std::find(sourceTask.options.activeLoadGroupIds.begin(),
                     sourceTask.options.activeLoadGroupIds.end(),
                     steppedLoadGroupId) != sourceTask.options.activeLoadGroupIds.end();
    const bool runLoadStepping = requestedLoadStepping && steppedGroupActive;

    out << "Load stepping: " << (runLoadStepping ? "yes" : "no")
        << " | stepCount " << (runLoadStepping ? stepCount : 1)
        << " | steppedGroup " << steppedLoadGroupId << "\n";
    out.flush();

    gt::analysis::FormFindingResult staticBaseResult;
    gt::model::GuiModel staticBaseModel;
    QString staticBaseError;
    if (!resolveDiagnosticStaticBase(workspace,
                                     &staticBaseResult,
                                     &staticBaseModel,
                                     &staticBaseError)) {
        QTextStream(stderr) << "Failed to resolve static base result: " << staticBaseError << "\n";
        return 6;
    }

    gt::analysis::FormFindingResult finalResult;
    gt::math::Vector previousSolution;
    const int totalSteps = runLoadStepping ? stepCount : 1;
    for (int stepIndex = 0; stepIndex < totalSteps; ++stepIndex) {
        const double loadFactor =
            runLoadStepping
                ? static_cast<double>(stepIndex + 1) / static_cast<double>(totalSteps)
                : 1.0;
        gt::model::GuiModel stepModel = baselineModel;
        if (runLoadStepping
            && !applyDiagnosticStaticLoadStepping(stepModel,
                                                  loadFactor,
                                                  sourceTask.options.activeLoadGroupIds,
                                                  steppedLoadGroupId)) {
            QTextStream(stderr) << "Failed to apply load stepping.\n";
            return 5;
        }

        gt::analysis::FormFindingOptions stepOptions = baseOptions;
        const gt::analysis::SolverTables loadedTablesPreview =
            gt::analysis::FormFindingModelBuilder::build(stepModel, stepOptions);
        if (previousSolution.size() > 0) {
            stepOptions.initialGuess = previousSolution;
        } else {
            const gt::math::Vector rebasedInitialState =
                rebaseDiagnosticFormFindingState(staticBaseResult, loadedTablesPreview);
            if (rebasedInitialState.size() > 0) {
                stepOptions.initialGuess = rebasedInitialState;
            }
        }
        gt::analysis::FormFindingOptions noLoadOptions = stepOptions;
        noLoadOptions.considerLoads = false;
        noLoadOptions.considerSelfWeight = false;
        noLoadOptions.activeLoadGroupIds.clear();
        const gt::analysis::SolverTables loadedTables =
            gt::analysis::FormFindingModelBuilder::build(stepModel, stepOptions);
        const gt::analysis::SolverTables noLoadTables =
            gt::analysis::FormFindingModelBuilder::build(stepModel, noLoadOptions);
        const gt::analysis::CasadiEquilibriumSystem loadedSystem =
            gt::analysis::CasadiEquilibriumSystemBuilder::build(loadedTables);
        const gt::analysis::CasadiEquilibriumSystem noLoadSystem =
            gt::analysis::CasadiEquilibriumSystemBuilder::build(noLoadTables);
        stepOptions.iterationCallback =
            [&log, stepIndex, totalSteps, loadFactor](const gt::analysis::FormFindingIteration& iteration) {
                log << "static,"
                    << (stepIndex + 1) << ","
                    << totalSteps << ","
                    << loadFactor << ","
                    << iteration.iteration << ","
                    << iteration.residualNorm << ","
                    << iteration.lambda << ","
                    << iteration.lmxGradientShift << ","
                    << iteration.stepNorm << ","
                    << (iteration.accepted ? 1 : 0) << "\n";
                return false;
            };
        if (writeWeakDirection) {
            stepOptions.lmxWeakTrialCallback =
                [&weakDirectionLog,
                 stepIndex,
                 &loadedSystem,
                 &noLoadSystem,
                 &loadedTables](const gt::analysis::LmXWeakTrialDiagnostic& diagnostic) {
                    if (diagnostic.x.size() != loadedSystem.unknownNumber
                        || diagnostic.delta.size() != loadedSystem.unknownNumber) {
                        return;
                    }

                    const gt::math::Vector loadOnlyResidual =
                        buildLoadOnlyResidual(loadedSystem, noLoadSystem, diagnostic.x);
                    const int dofCount = std::min<int>(loadedSystem.dofNumber,
                                                       std::min<int>(diagnostic.delta.size(),
                                                                     loadOnlyResidual.size()));
                    const gt::math::Vector deltaQ = diagnostic.delta.head(dofCount);
                    const gt::math::Vector externalDirection = -loadOnlyResidual.head(dofCount);
                    const double loadDirectionDot = deltaQ.dot(externalDirection);
                    const double loadDirectionCos = cosineBetween(deltaQ, externalDirection);

                    double physicalLoadWork = 0.0;
                    double displacementNormSq = 0.0;
                    double forceNormSq = 0.0;
                    int loadedNodeCount = 0;
                    const gt::math::Matrix coords0 =
                        loadedSystem.coordinateFunction(diagnostic.x.head(loadedSystem.dofNumber));
                    const gt::math::Vector trialQ =
                        diagnostic.x.head(loadedSystem.dofNumber) + deltaQ;
                    const gt::math::Matrix coords1 = loadedSystem.coordinateFunction(trialQ);
                    for (int row = 0; row < loadedTables.loadTable.rows(); ++row) {
                        const int solverNodeId =
                            static_cast<int>(std::llround(loadedTables.loadTable(row, 0))) - 1;
                        if (solverNodeId < 0
                            || solverNodeId >= coords0.rows()
                            || solverNodeId >= coords1.rows()) {
                            continue;
                        }
                        const gt::math::Vector3 displacement = coords1.row(solverNodeId).transpose()
                                                               - coords0.row(solverNodeId).transpose();
                        const gt::math::Vector3 force(loadedTables.loadTable(row, 1),
                                                      loadedTables.loadTable(row, 2),
                                                      loadedTables.loadTable(row, 3));
                        physicalLoadWork += displacement.dot(force);
                        displacementNormSq += displacement.squaredNorm();
                        forceNormSq += force.squaredNorm();
                        ++loadedNodeCount;
                    }
                    const double physicalLoadCos =
                        displacementNormSq > 0.0 && forceNormSq > 0.0
                            ? physicalLoadWork / std::sqrt(displacementNormSq * forceNormSq)
                            : 0.0;

                    weakDirectionLog << (stepIndex + 1) << ","
                                     << diagnostic.iteration << ","
                                     << diagnostic.lambda << ","
                                     << diagnostic.gradientShift << ","
                                     << diagnostic.alpha << ","
                                     << diagnostic.residualNorm << ","
                                     << diagnostic.trialResidualNorm << ","
                                     << diagnostic.stepNorm << ","
                                     << loadDirectionDot << ","
                                     << loadDirectionCos << ","
                                     << physicalLoadWork << ","
                                     << physicalLoadCos << ","
                                     << loadedNodeCount << "\n";
                };
        }

        out << "Running step " << (stepIndex + 1) << "/" << totalSteps
            << " loadFactor=" << loadFactor << "...\n";
        out.flush();
        finalResult = gt::analysis::FormFindingService::run(stepModel, stepOptions);
        const double residualRms = gt::analysis::residualRmsNorm(finalResult.residual);
        out << "Step " << (stepIndex + 1)
            << " exitFlag=" << finalResult.exitFlag
            << " residualRms=" << residualRms
            << " iterations=" << finalResult.output.iterations
            << " initialGuess=" << finalResult.initialGuessSource
            << " dof/constraints/unknowns="
            << finalResult.dofNumber << "/"
            << finalResult.constraintNumber << "/"
            << finalResult.unknownNumber << "\n";
        out.flush();

        if (finalResult.exitFlag <= 0) {
            break;
        }
        previousSolution = finalResult.solution;
    }

    log.flush();
    logFile.close();
    if (writeWeakDirection) {
        weakDirectionLog.flush();
        weakDirectionFile.close();
    }
    const QString jacobianPath = diagnosticJacobianPath(logPath);
    writeJacobianDiagnostics(jacobianPath, baselineModel, baseOptions, finalResult);
    const QString nodesCsvPath =
        diagnosticSidecarCsvPath(logPath, QStringLiteral("_nodes"));
    const QString beamsCsvPath =
        diagnosticSidecarCsvPath(logPath, QStringLiteral("_beams"));
    QString exportError;
    if (exportSolvedSubnodeCsv(nodesCsvPath, baselineModel, finalResult, &exportError)) {
        out << "Solved subnodes: " << nodesCsvPath << "\n";
    } else {
        out << "Solved subnode export failed: " << exportError << "\n";
    }
    exportError.clear();
    if (exportBeamForceCsv(beamsCsvPath, finalResult, &exportError)) {
        out << "Beam force rows: " << beamsCsvPath << "\n";
    } else {
        out << "Beam force export failed: " << exportError << "\n";
    }
    out << "Done. Final exitFlag=" << finalResult.exitFlag
        << " residualRms=" << gt::analysis::residualRmsNorm(finalResult.residual)
        << " maxDisp=" << maxSolvedDisplacementMagnitude(baselineModel, finalResult)
        << " beamForces=" << summarizeBeamForces(finalResult)
        << " log=" << logPath
        << " jacobian=" << jacobianPath;
    if (writeWeakDirection) {
        out << " weakDirection=" << weakDirectionPath;
    }
    out << "\n";
    return finalResult.exitFlag > 0 ? 0 : 10;
}

int diagnoseStaticRuntime(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-static-runtime <project.cgcs> [algorithm] [maxIterations] [residualTolerance]\n";
        return 64;
    }

    const QString projectPath = positionalArgs.at(2);
    const QString algorithm =
        positionalArgs.size() >= 4
            ? gt::analysis::normalizedFormFindingAlgorithm(positionalArgs.at(3))
            : QStringLiteral("improved_lm");
    int maxIterations = 10000;
    if (positionalArgs.size() >= 5) {
        bool ok = false;
        const int parsed = positionalArgs.at(4).toInt(&ok);
        if (ok && parsed > 0) {
            maxIterations = parsed;
        }
    }
    double overrideResidualTolerance = -1.0;
    if (positionalArgs.size() >= 6) {
        bool tolOk = false;
        const double parsedTol = positionalArgs.at(5).toDouble(&tolOk);
        if (tolOk && parsedTol > 0.0) {
            overrideResidualTolerance = parsedTol;
        }
    }
    const bool disableStepping = args.contains(QStringLiteral("--no-stepping"));
    int taskIndexOverride = -1;
    for (const QString& a : args) {
        if (a.startsWith(QStringLiteral("--task-index="))) {
            bool ok = false;
            const int v = a.mid(static_cast<int>(QStringLiteral("--task-index=").size())).toInt(&ok);
            if (ok && v >= 0) {
                taskIndexOverride = v;
            }
        }
    }

    QElapsedTimer totalTimer;
    QElapsedTimer timer;
    totalTimer.start();
    timer.start();

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    const qint64 loadProjectMs = timer.elapsed();

    timer.restart();
    const gt::model::GuiModel* baselineModelPtr = diagnosticAnalysisBaseline(workspace);
    if (baselineModelPtr == nullptr) {
        QTextStream(stderr) << "No analysis-ready designed model in project.\n";
        return 3;
    }
    gt::model::GuiModel baselineModel = *baselineModelPtr;

    gt::analysis::AnalysisTask fallbackStaticTask =
        gt::analysis::makeStaticTask(gt::analysis::nextTaskId(workspace.analysisTaskState),
                                     QStringLiteral("Diagnostic Static"));
    const gt::analysis::AnalysisTask* savedStaticTask = firstStaticTask(workspace.analysisTaskState);
    if (taskIndexOverride >= 0
        && taskIndexOverride < static_cast<int>(workspace.analysisTaskState.tasks.size())) {
        savedStaticTask = &workspace.analysisTaskState.tasks[taskIndexOverride];
        QTextStream(stderr) << "Using task-index " << taskIndexOverride << ": "
                            << savedStaticTask->name << "\n";
    }
    const gt::analysis::AnalysisTask& sourceTask =
        savedStaticTask != nullptr ? *savedStaticTask : fallbackStaticTask;

    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel staticBaseModel;
    QString staticBaseError;
    if (!resolveDiagnosticStaticBase(workspace, &baseResult, &staticBaseModel, &staticBaseError)) {
        QTextStream(stderr) << "Failed to resolve static base result: " << staticBaseError << "\n";
        return 4;
    }

    gt::analysis::FormFindingOptions options = sourceTask.options;
    options.solverAlgorithm = algorithm;
    options.maxIterations = maxIterations;
    options.considerLoads = sourceTask.options.considerLoads
                             && !sourceTask.options.activeLoadGroupIds.empty();
    options.considerGroundContact =
        sourceTask.options.considerGroundContact && baselineModel.groundContactOptions().enabled;
    options.iterationCallback = {};
    if (overrideResidualTolerance > 0.0) {
        options.residualTolerance = overrideResidualTolerance;
        options.autoResidualTolerance = false;
    }

    const bool requestedLoadStepping =
        sourceTask.staticResult.loadSteppingEnabled || sourceTask.staticResult.stepCount > 1;
    const int stepCount = requestedLoadStepping
                              ? std::max(2, sourceTask.staticResult.stepCount)
                              : 1;
    const int steppedLoadGroupId = sourceTask.staticResult.steppedLoadGroupId;
    const bool steppedGroupActive =
        requestedLoadStepping
        && steppedLoadGroupId > 0
        && std::find(sourceTask.options.activeLoadGroupIds.begin(),
                     sourceTask.options.activeLoadGroupIds.end(),
                     steppedLoadGroupId) != sourceTask.options.activeLoadGroupIds.end();
    const bool runLoadStepping = requestedLoadStepping && steppedGroupActive && !disableStepping;

    gt::analysis::FormFindingResult finalResult;
    gt::math::Vector previousSolution;
    const int totalSteps = runLoadStepping ? stepCount : 1;
    std::vector<double> stageBuildTablesMs;
    std::vector<double> stageBuildSystemMs;
    std::vector<double> stageSolveMs;
    int totalIterations = 0;
    const qint64 prepareMs = timer.elapsed();

    timer.restart();
    for (int stepIndex = 0; stepIndex < totalSteps; ++stepIndex) {
        const double loadFactor =
            runLoadStepping
                ? static_cast<double>(stepIndex + 1) / static_cast<double>(totalSteps)
                : 1.0;
        gt::model::GuiModel stepModel = baselineModel;
        if (runLoadStepping
            && !applyDiagnosticStaticLoadStepping(stepModel,
                                                  loadFactor,
                                                  sourceTask.options.activeLoadGroupIds,
                                                  steppedLoadGroupId)) {
            QTextStream(stderr) << "Failed to apply load stepping.\n";
            return 5;
        }

        gt::analysis::FormFindingOptions stepOptions = options;
        if (previousSolution.size() > 0) {
            stepOptions.initialGuess = previousSolution;
        } else {
            const gt::analysis::SolverTables previewTables =
                gt::analysis::FormFindingModelBuilder::build(stepModel, stepOptions);
            const gt::math::Vector rebasedInitialState =
                rebaseDiagnosticFormFindingState(baseResult, previewTables);
            if (rebasedInitialState.size() > 0) {
                stepOptions.initialGuess = rebasedInitialState;
            }
        }
        stepOptions.stageCallback =
            [&stageBuildTablesMs, &stageBuildSystemMs, &stageSolveMs](const QString& stage, double elapsedMs) {
                if (stage == QStringLiteral("build_tables")) {
                    stageBuildTablesMs.push_back(elapsedMs);
                } else if (stage == QStringLiteral("build_casadi_system")) {
                    stageBuildSystemMs.push_back(elapsedMs);
                } else if (stage == QStringLiteral("solve")) {
                    stageSolveMs.push_back(elapsedMs);
                }
            };

        finalResult = gt::analysis::FormFindingService::run(stepModel, stepOptions);
        totalIterations += finalResult.output.iterations;
        if (finalResult.exitFlag <= 0) {
            break;
        }
        previousSolution = finalResult.solution;
    }
    const qint64 clickToConvergedMs = timer.elapsed();

    auto sumVector = [](const std::vector<double>& values) {
        return std::accumulate(values.begin(), values.end(), 0.0);
    };

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(12);
    out << "project," << projectPath << "\n";
    out << "algorithm," << algorithm << "\n";
    out << "nodes," << baselineModel.generalizedNodes().size() << "\n";
    out << "lineElements," << baselineModel.elements().size() << "\n";
    out << "beamElements," << baselineModel.beamElements().size() << "\n";
    out << "loads," << baselineModel.loads().size() << "\n";
    out << "constraints," << baselineModel.constraints().size() << "\n";
    out << "loadStepping," << (runLoadStepping ? 1 : 0) << "\n";
    out << "steps," << totalSteps << "\n";
    out << "exitFlag," << finalResult.exitFlag << "\n";
    out << "iterations," << totalIterations << "\n";
    out << "residualRms," << gt::analysis::residualRmsNorm(finalResult.residual) << "\n";
    out << "maxDisp," << maxSolvedDisplacementMagnitude(baselineModel, finalResult) << "\n";
    out << "derivativeBackend," << finalResult.derivativeBackend << "\n";
    out << "loadProjectMs," << loadProjectMs << "\n";
    out << "prepareBeforeClickMs," << prepareMs << "\n";
    out << "clickToConvergedMs," << clickToConvergedMs << "\n";
    out << "stageBuildTablesMs," << sumVector(stageBuildTablesMs) << "\n";
    out << "stageBuildCasadiSystemMs," << sumVector(stageBuildSystemMs) << "\n";
    out << "stageSolveMs," << sumVector(stageSolveMs) << "\n";
    out << "residualEvalTimeMs," << finalResult.output.residualEvalTimeMs << "\n";
    out << "jacobianEvalTimeMs," << finalResult.output.jacobianEvalTimeMs << "\n";
    out << "normalEquationTimeMs," << finalResult.output.normalEquationTimeMs << "\n";
    out << "linearSolveTimeMs," << finalResult.output.linearSolveTimeMs << "\n";
    out << "totalProcessMs," << totalTimer.elapsed() << "\n";
    return finalResult.exitFlag > 0 ? 0 : 10;
}

int diagnoseStaticFriction(const QStringList& args) {
    if (args.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-static-friction <project.cgcs> [algorithm] [maxIterations] [mu]\n";
        return 64;
    }

    const QString projectPath = args.at(2);
    const QString algorithm =
        args.size() >= 4
            ? gt::analysis::normalizedFormFindingAlgorithm(args.at(3))
            : QStringLiteral("improved_lm");
    int maxIterations = 10000;
    if (args.size() >= 5) {
        bool ok = false;
        const int parsed = args.at(4).toInt(&ok);
        if (ok && parsed > 0) {
            maxIterations = parsed;
        }
    }

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    QElapsedTimer totalTimer;
    totalTimer.start();
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }

    const gt::analysis::AnalysisTask* savedStaticTask = firstStaticTask(workspace.analysisTaskState);
    if (savedStaticTask == nullptr) {
        QTextStream(stderr) << "No saved static analysis task in project.\n";
        return 3;
    }

    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel staticBaseModel;
    QString staticBaseError;
    if (!resolveDiagnosticStaticBase(workspace, &baseResult, &staticBaseModel, &staticBaseError)) {
        QTextStream(stderr) << "Failed to resolve static base result: " << staticBaseError << "\n";
        return 4;
    }

    gt::analysis::AnalysisTask task = *savedStaticTask;
    task.staticResult.frictionMode = QStringLiteral("enabled");
    if (args.size() >= 6) {
        bool ok = false;
        const double parsedMu = args.at(5).toDouble(&ok);
        if (ok && parsedMu >= 0.0) {
            task.staticResult.globalFrictionMu = parsedMu;
        }
    }
    if (!(task.staticResult.globalFrictionMu > 0.0)) {
        task.staticResult.globalFrictionMu = 0.2;
    }

    gt::analysis::FormFindingOptions options = task.options;
    options.solverAlgorithm = algorithm;
    options.maxIterations = maxIterations;
    options.considerLoads = task.options.considerLoads
                             && !task.options.activeLoadGroupIds.empty();
    options.considerGroundContact =
        task.options.considerGroundContact && staticBaseModel.groundContactOptions().enabled;
    options.iterationCallback = {};

    const bool requestedLoadStepping =
        task.staticResult.loadSteppingEnabled || task.staticResult.stepCount > 1;
    int stepCount = requestedLoadStepping ? std::max(2, task.staticResult.stepCount) : 1;
    int steppedLoadGroupId = task.staticResult.steppedLoadGroupId;
    const bool steppedGroupActive =
        requestedLoadStepping
        && steppedLoadGroupId > 0
        && std::find(task.options.activeLoadGroupIds.begin(),
                     task.options.activeLoadGroupIds.end(),
                     steppedLoadGroupId) != task.options.activeLoadGroupIds.end();
    if (requestedLoadStepping && !steppedGroupActive) {
        stepCount = 1;
        steppedLoadGroupId = 0;
    }

    gt::analysis::StaticFrictionAnalysisService::Options frictionOptions;
    frictionOptions.formFindingOptions = options;
    frictionOptions.baseResult = baseResult;
    frictionOptions.baselineModel = staticBaseModel;
    frictionOptions.loadSteppingEnabled = stepCount > 1;
    frictionOptions.stepCount = stepCount;
    frictionOptions.steppedLoadGroupId = steppedLoadGroupId;
    frictionOptions.globalFrictionMu = task.staticResult.globalFrictionMu;
    frictionOptions.autoSubsteppingEnabled = task.staticResult.autoFrictionSubsteppingEnabled;

    QElapsedTimer solveTimer;
    solveTimer.start();
    const gt::analysis::StaticFrictionAnalysisService::Result result =
        gt::analysis::StaticFrictionAnalysisService::run(task, frictionOptions);
    const qint64 solveMs = solveTimer.elapsed();

    const auto& staticResult = result.staticResult;
    std::size_t contactRows = 0;
    int slipForward = 0;
    int slipBackward = 0;
    int stick = 0;
    double maxUtilization = 0.0;
    double maxAbsLogRatio = 0.0;
    for (const auto& step : staticResult.frictionSteps) {
        contactRows += step.contacts.size();
        for (const auto& contact : step.contacts) {
            if (contact.state == QStringLiteral("slip_forward")) {
                ++slipForward;
            } else if (contact.state == QStringLiteral("slip_backward")) {
                ++slipBackward;
            } else {
                ++stick;
            }
            maxUtilization = std::max(maxUtilization, contact.utilization);
            maxAbsLogRatio = std::max(maxAbsLogRatio, std::abs(contact.logForceRatio));
        }
    }

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(12);
    out << "project," << projectPath << "\n";
    out << "algorithm," << algorithm << "\n";
    out << "mu," << frictionOptions.globalFrictionMu << "\n";
    out << "ok," << (result.ok ? 1 : 0) << "\n";
    out << "stoppedByUser," << (result.stoppedByUser ? 1 : 0) << "\n";
    out << "error," << result.errorMessage << "\n";
    out << "nodes," << staticBaseModel.generalizedNodes().size() << "\n";
    out << "lineElements," << staticBaseModel.elements().size() << "\n";
    out << "beamElements," << staticBaseModel.beamElements().size() << "\n";
    out << "loads," << staticBaseModel.loads().size() << "\n";
    out << "constraints," << staticBaseModel.constraints().size() << "\n";
    out << "loadStepping," << (frictionOptions.loadSteppingEnabled ? 1 : 0) << "\n";
    out << "requestedSteps," << frictionOptions.stepCount << "\n";
    out << "acceptedSteps," << staticResult.steps.size() << "\n";
    out << "frictionSubsteps," << staticResult.frictionSteps.size() << "\n";
    out << "contactRows," << contactRows << "\n";
    out << "stickCount," << stick << "\n";
    out << "slipForwardCount," << slipForward << "\n";
    out << "slipBackwardCount," << slipBackward << "\n";
    out << "maxUtilization," << maxUtilization << "\n";
    out << "maxAbsLogForceRatio," << maxAbsLogRatio << "\n";
    out << "exitFlag," << result.finalResult.exitFlag << "\n";
    out << "iterations," << result.finalResult.output.iterations << "\n";
    out << "residualRms," << gt::analysis::residualRmsNorm(result.finalResult.residual) << "\n";
    out << "maxDisp," << maxSolvedDisplacementMagnitude(staticBaseModel, result.finalResult) << "\n";
    out << "derivativeBackend," << result.finalResult.derivativeBackend << "\n";
    out << "solveMs," << solveMs << "\n";
    out << "totalProcessMs," << totalTimer.elapsed() << "\n";
    if (!staticResult.frictionSteps.empty()) {
        const auto& lastStep = staticResult.frictionSteps.back();
        out << "lastStepParent," << lastStep.parentStepIndex << "\n";
        out << "lastStepSubstep," << lastStep.acceptedSubstepIndex << "\n";
        out << "lastStepStart," << lastStep.stepStartFactor << "\n";
        out << "lastStepEnd," << lastStep.stepEndFactor << "\n";
        out << "lastStepAutoSubdivided," << (lastStep.autoSubdivided ? 1 : 0) << "\n";
        out << "lastContactsHeader,elementId,subnodeId,contactIndex,wrapAngle,state,leftForce,rightForce,logForceRatio,utilization\n";
        const int printCount = std::min<int>(10, static_cast<int>(lastStep.contacts.size()));
        for (int idx = 0; idx < printCount; ++idx) {
            const auto& contact = lastStep.contacts[static_cast<std::size_t>(idx)];
            out << "lastContact,"
                << contact.elementId << ","
                << contact.subnodeId << ","
                << contact.contactIndex << ","
                << contact.wrapAngle << ","
                << contact.state << ","
                << contact.leftForce << ","
                << contact.rightForce << ","
                << contact.logForceRatio << ","
                << contact.utilization << "\n";
        }
    }

    return result.ok ? 0 : 10;
}

int diagnoseDriven(const QStringList& args, bool forceFriction = false, bool forceNoFriction = false) {
    if (args.size() < 3) {
        QTextStream(stderr) << "Usage: cgcs --diagnose-driven <project.cgcs> [log.csv] [maxIterations] [minLambda] [--task-id=N]\n"
                            << "       cgcs --diagnose-driven-friction <project.cgcs> [log.csv] [maxIterations] [minLambda] [mu] [--task-id=N]\n"
                            << "       cgcs --diagnose-driven-no-friction <project.cgcs> [log.csv] [maxIterations] [minLambda] [--task-id=N]\n";
        return 64;
    }

    const QString projectPath = args.at(2);
    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }

    int requestedTaskId = 0;
    for (const QString& arg : args) {
        if (arg.startsWith(QStringLiteral("--task-id="))) {
            bool ok = false;
            const int parsedTaskId = arg.mid(QStringLiteral("--task-id=").size()).toInt(&ok);
            if (ok && parsedTaskId > 0) {
                requestedTaskId = parsedTaskId;
            }
        }
    }

    const gt::analysis::AnalysisTask* savedDrivenTask =
        requestedTaskId > 0
            ? drivenTaskById(workspace.analysisTaskState, requestedTaskId)
            : firstDrivenTask(workspace.analysisTaskState);
    if (savedDrivenTask == nullptr) {
        QTextStream(stderr) << (requestedTaskId > 0
                                    ? QStringLiteral("No saved driven simulation task with id %1 in project.\n")
                                          .arg(requestedTaskId)
                                    : QStringLiteral("No saved driven simulation task in project.\n"));
        return 3;
    }

    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baseModel;
    if (!resolveDiagnosticDrivenBase(workspace,
                                     savedDrivenTask->drivenOptions,
                                     &baseResult,
                                     &baseModel,
                                     &errorMessage)) {
        QTextStream(stderr) << "Failed to resolve driven base task: " << errorMessage << "\n";
        return 4;
    }

    gt::analysis::DrivenSimulationOptions options = savedDrivenTask->drivenOptions;
    options.considerGroundContact =
        savedDrivenTask->drivenOptions.considerGroundContact
        && baseModel.groundContactOptions().enabled;
    if (args.size() >= 5) {
        bool ok = false;
        const int maxIterations = args.at(4).toInt(&ok);
        if (ok && maxIterations > 0) {
            options.maxIterations = maxIterations;
        }
    }
    if (args.size() >= 6) {
        bool ok = false;
        const double minLambda = args.at(5).toDouble(&ok);
        if (ok && minLambda > 0.0) {
            options.minLambda = minLambda;
        }
    }
    if (forceFriction) {
        options.frictionMode = QStringLiteral("enabled");
        double mu = options.globalFrictionMu > 0.0 ? options.globalFrictionMu : 0.15;
        if (args.size() >= 7) {
            bool ok = false;
            const double parsedMu = args.at(6).toDouble(&ok);
            if (ok && parsedMu >= 0.0) {
                mu = parsedMu;
            }
        }
        options.globalFrictionMu = mu;
    } else if (forceNoFriction) {
        options.frictionMode = QStringLiteral("disabled");
        options.globalFrictionMu = 0.0;
    }

    const QString logPath = args.size() >= 4 ? args.at(3) : defaultDrivenDiagnosticLogPath();
    QFile logFile(logPath);
    if (!logFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        QTextStream(stderr) << "Failed to open log: " << logFile.errorString() << "\n";
        return 5;
    }

    QTextStream log(&logFile);
    log.setRealNumberNotation(QTextStream::ScientificNotation);
    log.setRealNumberPrecision(17);
    log << "event,step,totalSteps,iteration,targetLength,targetDelta,residualRms,lambda,a,"
           "stepNorm,accepted,elapsedMs,linearMethod,lltCount,ldltCount,svdCount,"
           "residualEvalMs,jacobianEvalMs,normalEquationMs,linearSolveMs,message\n";
    log.flush();

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(10);
    out << "Project: " << projectPath << "\n";
    out << "Log: " << logPath << "\n";
    out << "Driven task: id=" << savedDrivenTask->id
        << " name=" << savedDrivenTask->name
        << " algorithm=" << options.solverAlgorithm
        << " steps=" << options.stepCount
        << " maxIter=" << options.maxIterations
        << " tol=" << options.residualTolerance
        << " minLambda=" << options.minLambda
        << " ground=" << (options.considerGroundContact ? "yes" : "no")
        << " friction=" << options.frictionMode
        << " mu=" << options.globalFrictionMu
        << "\n";
    out << "Target elements:";
    const std::vector<int> targetIds =
        !options.targetElementIds.empty()
            ? options.targetElementIds
            : (options.targetElementId > 0 ? std::vector<int>{options.targetElementId}
                                           : std::vector<int>{});
    for (int elementId : targetIds) {
        out << " " << elementId;
    }
    out << "\n";
    out.flush();

    QElapsedTimer timer;
    timer.start();
    qint64 currentStepStartMs = 0;
    std::vector<qint64> stepStartMs;
    std::vector<qint64> stepEndMs;
    std::vector<int> stepIterationCounts;

    options.statusCallback =
        [&log, &out, &timer, &currentStepStartMs, &stepStartMs, &stepEndMs](
            const gt::analysis::DrivenSimulationStatus& status) {
            const qint64 elapsedMs = timer.elapsed();
            if (status.currentStep > 0) {
                if (status.stage == QStringLiteral("driven_step")) {
                    currentStepStartMs = elapsedMs;
                    if (static_cast<int>(stepStartMs.size()) < status.currentStep) {
                        stepStartMs.resize(static_cast<std::size_t>(status.currentStep), -1);
                    }
                    stepStartMs[static_cast<std::size_t>(status.currentStep - 1)] = elapsedMs;
                } else if (status.stage == QStringLiteral("driven_step_completed")) {
                    if (static_cast<int>(stepEndMs.size()) < status.currentStep) {
                        stepEndMs.resize(static_cast<std::size_t>(status.currentStep), -1);
                    }
                    stepEndMs[static_cast<std::size_t>(status.currentStep - 1)] = elapsedMs;
                }
            }
            log << csvQuote(status.stage) << ","
                << status.currentStep << ","
                << status.totalSteps << ","
                << "" << ","
                << status.targetLength << ","
                << status.targetDelta << ","
                << status.residualNorm << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << elapsedMs << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << csvQuote(status.message) << "\n";
            log.flush();
            out << "[" << elapsedMs << " ms] "
                << status.stage
                << " step=" << status.currentStep << "/" << status.totalSteps
                << " residual=" << status.residualNorm
                << " " << status.message << "\n";
            out.flush();
            return false;
        };

    options.iterationCallback =
        [&log, &timer, &currentStepStartMs, &stepIterationCounts](
            const gt::analysis::DrivenSimulationStatus& status,
            const gt::analysis::FormFindingIteration& iteration) {
            if (status.currentStep > 0
                && static_cast<int>(stepIterationCounts.size()) < status.currentStep) {
                stepIterationCounts.resize(static_cast<std::size_t>(status.currentStep), 0);
            }
            if (status.currentStep > 0) {
                stepIterationCounts[static_cast<std::size_t>(status.currentStep - 1)] =
                    std::max(stepIterationCounts[static_cast<std::size_t>(status.currentStep - 1)],
                             iteration.iteration);
            }
            const qint64 elapsedMs = timer.elapsed();
            const qint64 localElapsedMs =
                currentStepStartMs > 0 ? elapsedMs - currentStepStartMs : elapsedMs;
            log << "iteration,"
                << status.currentStep << ","
                << status.totalSteps << ","
                << iteration.iteration << ","
                << status.targetLength << ","
                << status.targetDelta << ","
                << iteration.residualNorm << ","
                << iteration.lambda << ","
                << iteration.lmxGradientShift << ","
                << iteration.stepNorm << ","
                << (iteration.accepted ? 1 : 0) << ","
                << localElapsedMs << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << "" << ","
                << csvQuote(status.message) << "\n";
            log.flush();
            return false;
        };
    options.stepResultCallback =
        [&log, &out, &stepStartMs, &stepEndMs, &stepIterationCounts, &timer, &options](
            const gt::analysis::DrivenSimulationStepResult& step) {
            qint64 elapsedMs = -1;
            const std::size_t index = static_cast<std::size_t>(std::max(0, step.index - 1));
            if (index < stepStartMs.size()
                && index < stepEndMs.size()
                && stepStartMs[index] >= 0
                && stepEndMs[index] >= stepStartMs[index]) {
                elapsedMs = stepEndMs[index] - stepStartMs[index];
            } else if (index < stepStartMs.size() && stepStartMs[index] >= 0) {
                elapsedMs = timer.elapsed() - stepStartMs[index];
            }
            const int iterationCount =
                index < stepIterationCounts.size()
                    ? stepIterationCounts[index]
                    : step.formFindingResult.output.iterations;
            const gt::analysis::LevenbergMarquardtOutput& output =
                step.formFindingResult.output;
            log << "step_result,"
                << step.index << ","
                << options.stepCount << ","
                << iterationCount << ","
                << step.targetLength << ","
                << step.targetDelta << ","
                << step.residualNorm << ","
                << output.lambda << ","
                << "" << ","
                << "" << ","
                << (step.success ? 1 : 0) << ","
                << elapsedMs << ","
                << csvQuote(output.linearSolveMethod) << ","
                << output.linearSolveLltCount << ","
                << output.linearSolveLdltCount << ","
                << output.linearSolveSvdCount << ","
                << output.residualEvalTimeMs << ","
                << output.jacobianEvalTimeMs << ","
                << output.normalEquationTimeMs << ","
                << output.linearSolveTimeMs << ","
                << csvQuote(step.message) << "\n";
            log.flush();
            out << "Step result " << step.index
                << " success=" << (step.success ? 1 : 0)
                << " exitFlag=" << step.exitFlag
                << " residual=" << step.residualNorm
                << " iter=" << iterationCount
                << " elapsedMs=" << elapsedMs
                << " linear=" << output.linearSolveMethod
                << " llt/ldlt/svd="
                << output.linearSolveLltCount << "/"
                << output.linearSolveLdltCount << "/"
                << output.linearSolveSvdCount
                << " times(res/jac/norm/lin)="
                << output.residualEvalTimeMs << "/"
                << output.jacobianEvalTimeMs << "/"
                << output.normalEquationTimeMs << "/"
                << output.linearSolveTimeMs << "\n";
            out.flush();
        };

    gt::analysis::DrivenSimulationResult drivenResult;
    try {
        drivenResult = gt::analysis::DrivenSimulationService::run(baseModel, baseResult, options);
    } catch (const std::exception& ex) {
        const qint64 elapsedMs = timer.elapsed();
        log << "exception,0,0,,,,,,,,," << elapsedMs << ",,,,,"
            << ",,,,"
            << csvQuote(gt::util::decodeExceptionText(ex.what())) << "\n";
        log.flush();
        QTextStream(stderr) << "Driven diagnostic failed: " << gt::util::decodeExceptionText(ex.what()) << "\n";
        return 6;
    } catch (...) {
        const qint64 elapsedMs = timer.elapsed();
        log << "exception,0,0,,,,,,,,," << elapsedMs << ",,,,,,,,,\"Unknown exception\"\n";
        log.flush();
        QTextStream(stderr) << "Driven diagnostic failed: unknown exception\n";
        return 6;
    }

    out << "\nStep summary:\n";
    out << "step,success,exitFlag,residualRms,iterations,elapsedMs,targetDelta\n";
    for (std::size_t idx = 0; idx < drivenResult.steps.size(); ++idx) {
        const gt::analysis::DrivenSimulationStepResult& step = drivenResult.steps[idx];
        qint64 elapsedMs = -1;
        if (idx < stepStartMs.size()
            && idx < stepEndMs.size()
            && stepStartMs[idx] >= 0
            && stepEndMs[idx] >= stepStartMs[idx]) {
            elapsedMs = stepEndMs[idx] - stepStartMs[idx];
        }
        const int iterationCount =
            idx < stepIterationCounts.size()
                ? stepIterationCounts[idx]
                : step.formFindingResult.output.iterations;
        out << step.index << ","
            << (step.success ? 1 : 0) << ","
            << step.exitFlag << ","
            << step.residualNorm << ","
            << iterationCount << ","
            << elapsedMs << ","
            << step.targetDelta << "\n";
        log << "step_summary,"
            << step.index << ","
            << drivenResult.stepCount << ","
            << iterationCount << ","
            << step.targetLength << ","
            << step.targetDelta << ","
            << step.residualNorm << ","
            << step.formFindingResult.output.lambda << ","
            << "" << ","
            << "" << ","
            << (step.success ? 1 : 0) << ","
            << elapsedMs << ","
            << csvQuote(step.formFindingResult.output.linearSolveMethod) << ","
            << step.formFindingResult.output.linearSolveLltCount << ","
            << step.formFindingResult.output.linearSolveLdltCount << ","
            << step.formFindingResult.output.linearSolveSvdCount << ","
            << step.formFindingResult.output.residualEvalTimeMs << ","
            << step.formFindingResult.output.jacobianEvalTimeMs << ","
            << step.formFindingResult.output.normalEquationTimeMs << ","
            << step.formFindingResult.output.linearSolveTimeMs << ","
            << csvQuote(step.message) << "\n";
    }
    out << "Completed steps: " << drivenResult.completedStepCount
        << "/" << drivenResult.stepCount
        << " stopped=" << (drivenResult.stoppedByUser ? "yes" : "no")
        << "\n";
    out.flush();

    log << "summary,"
        << drivenResult.completedStepCount << ","
        << drivenResult.stepCount << ",,,,,,,,,"
        << timer.elapsed() << ",,,,,,,,,"
        << csvQuote(QStringLiteral("completed")) << "\n";
    log.flush();

    if (!drivenResult.steps.empty()) {
        const gt::analysis::DrivenSimulationStepResult& finalStep = drivenResult.steps.back();
        QString exportError;
        const QString nodesCsvPath = diagnosticSidecarCsvPath(logPath, QStringLiteral("_final_nodes"));
        if (exportSolvedSubnodeCsv(nodesCsvPath,
                                   baseModel,
                                   finalStep.formFindingResult,
                                   &exportError)) {
            out << "Final nodes: " << nodesCsvPath << "\n";
        } else {
            QTextStream(stderr) << "Failed to export final driven nodes: "
                                << exportError << "\n";
        }

        const QString lineForcesCsvPath =
            diagnosticSidecarCsvPath(logPath, QStringLiteral("_final_line_forces"));
        if (exportLineForceCsv(lineForcesCsvPath,
                               baseModel,
                               finalStep.formFindingResult,
                               &exportError)) {
            out << "Final line forces: " << lineForcesCsvPath << "\n";
        } else {
            QTextStream(stderr) << "Failed to export final driven line forces: "
                                << exportError << "\n";
        }

        const QString beamForcesCsvPath =
            diagnosticSidecarCsvPath(logPath, QStringLiteral("_final_beam_forces"));
        if (exportBeamForceCsv(beamForcesCsvPath,
                               finalStep.formFindingResult,
                               &exportError)) {
            out << "Final beam forces: " << beamForcesCsvPath << "\n";
        } else {
            QTextStream(stderr) << "Failed to export final driven beam forces: "
                                << exportError << "\n";
        }
        out.flush();
    }

    if (gt::analysis::normalizedStaticFrictionMode(options.frictionMode) == QStringLiteral("enabled")) {
        QFileInfo logInfo(logPath);
        const QString detailPath =
            logInfo.dir().filePath(logInfo.completeBaseName() + QStringLiteral("_friction_detail.csv"));
        QFile detailFile(detailPath);
        if (detailFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
            QTextStream detail(&detailFile);
            detail.setRealNumberNotation(QTextStream::ScientificNotation);
            detail.setRealNumberPrecision(17);
            detail << "step,targetLength,targetDelta,elementId,subnodeId,contactIndex,"
                      "leftSegmentElementId,rightSegmentElementId,state,previousState,stateChanged,"
                      "slip,wrapAngle,leftLength,rightLength,leftRestLength,rightRestLength,"
                      "leftForce,rightForce,logForceRatio,capstanLimit,utilization,"
                      "capstanLogResidual,capstanForceResidual,dissipatedEnergy_J\n";
            for (const auto& step : drivenResult.steps) {
                for (const auto& contact : step.frictionContacts) {
                    detail << step.index << ","
                           << step.targetLength << ","
                           << step.targetDelta << ","
                           << contact.elementId << ","
                           << contact.subnodeId << ","
                           << contact.contactIndex << ","
                           << contact.leftSegmentElementId << ","
                           << contact.rightSegmentElementId << ","
                           << csvQuote(contact.state) << ","
                           << csvQuote(contact.previousState) << ","
                           << (contact.stateChanged ? 1 : 0) << ","
                           << contact.slip << ","
                           << contact.wrapAngle << ","
                           << contact.leftLength << ","
                           << contact.rightLength << ","
                           << contact.leftRestLength << ","
                           << contact.rightRestLength << ","
                           << contact.leftForce << ","
                           << contact.rightForce << ","
                           << contact.logForceRatio << ","
                           << contact.capstanLimit << ","
                           << contact.utilization << ","
                           << contact.capstanLogResidual << ","
                           << contact.capstanForceResidual << "," << contact.dissipatedEnergy << "\n";
                }
            }
            detail.flush();
            out << "Friction detail: " << detailPath << "\n";
            out.flush();
        } else {
            QTextStream(stderr) << "Failed to open driven friction detail log: "
                                << detailFile.errorString() << "\n";
        }
    }
    return 0;
}

int diagnoseDesignFormFinding(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-design-formfinding <project.cgcs> [workflow] [log.csv] [maxIterations]\n";
        return 64;
    }

    const QString projectPath = positionalArgs.at(2);
    const QString requestedWorkflow =
        positionalArgs.size() >= 4 ? positionalArgs.at(3) : QStringLiteral("parameter");
    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }

    const QString workflow = diagnosticResolvedWorkflow(workspace, requestedWorkflow);
    const gt::design::ParameterDesignState* state =
        diagnosticDesignStateForWorkflow(workspace, workflow);
    if (state == nullptr) {
        QTextStream(stderr) << "Unknown workflow.\n";
        return 3;
    }

    const gt::design::ParameterDesignTask* task = firstFormFindingTask(*state);
    if (task == nullptr) {
        QTextStream(stderr) << "No equilibrium form-finding task in selected workflow.\n";
        return 4;
    }

    gt::model::GuiModel workingModel;
    gt::analysis::FormFindingOptions options = task->formFindingOptions;
    if (workflow == QStringLiteral("parameter")) {
        workingModel = workspace.modellingModel;
        options.considerLoads = !options.activeLoadGroupIds.empty();
        options.considerSelfWeight = false;
    } else if (state->hasDesignModel && !state->designModel.generalizedNodes().empty()) {
        workingModel = state->designModel;
    } else if (workspace.hasDesignedModel
               && workspace.designedModelWorkflowKey.trimmed().toLower() == workflow
               && !workspace.designedModel.generalizedNodes().empty()) {
        workingModel = workspace.designedModel;
    } else {
        QTextStream(stderr)
            << "No design model is available for the selected workflow baseline.\n";
        return 5;
    }
    const QString beamFormulationOverride = diagnosticBeamFormulationOverride(args);
    applyDiagnosticBeamFormulationOverride(&workingModel, beamFormulationOverride);

    const int logArgIndex = 4;
    const QString logPath =
        positionalArgs.size() > logArgIndex ? positionalArgs.at(logArgIndex) : defaultDesignDiagnosticLogPath(workflow);
    if (positionalArgs.size() > logArgIndex + 1) {
        bool ok = false;
        const int maxIterations = positionalArgs.at(logArgIndex + 1).toInt(&ok);
        if (ok && maxIterations > 0) {
            options.maxIterations = maxIterations;
        }
    }

    QFile logFile(logPath);
    if (!logFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        QTextStream(stderr) << "Failed to open log: " << logFile.errorString() << "\n";
        return 6;
    }
    QTextStream log(&logFile);
    log.setRealNumberNotation(QTextStream::ScientificNotation);
    log.setRealNumberPrecision(17);
    log << "phase,workflow,iteration,residualRms,lambda,a,stepNorm,accepted\n";

    options.iterationCallback =
        [&log, &workflow](const gt::analysis::FormFindingIteration& iteration) {
            log << "design,"
                << workflow << ","
                << iteration.iteration << ","
                << iteration.residualNorm << ","
                << iteration.lambda << ","
                << iteration.lmxGradientShift << ","
                << iteration.stepNorm << ","
                << (iteration.accepted ? 1 : 0) << "\n";
            return false;
        };

    QTextStream out(stdout);
    out << "Project: " << projectPath << "\n";
    out << "Workflow: " << workflow << "\n";
    out << "Task: " << task->name
        << " | algorithm " << options.solverAlgorithm
        << " | tol " << options.residualTolerance
        << " | maxIter " << options.maxIterations << "\n";
    out << "Model nodes/elements/loads/constraints: "
        << workingModel.generalizedNodes().size() << "/"
        << workingModel.elements().size() << "/"
        << workingModel.loads().size() << "/"
        << workingModel.constraints().size() << "\n";
    out << "Beam formulations: " << summarizeBeamFormulations(workingModel);
    if (!beamFormulationOverride.isEmpty()) {
        out << " | override=" << beamFormulationOverride;
    }
    out << "\n";
    out.flush();

    gt::analysis::FormFindingResult result;
    try {
        result = gt::analysis::FormFindingService::run(workingModel, options);
    } catch (const std::exception& ex) {
        QTextStream(stderr) << "Design diagnostic failed: " << gt::util::decodeExceptionText(ex.what()) << "\n";
        return 7;
    } catch (...) {
        QTextStream(stderr) << "Design diagnostic failed: unknown exception\n";
        return 7;
    }

    const double residualNorm = gt::analysis::residualRmsNorm(result.residual);
    out << "Solve result: exitFlag=" << result.exitFlag
        << " residualRms=" << residualNorm
        << " iterations=" << result.output.iterations
        << " initialGuess=" << result.initialGuessSource
        << " maxDisp=" << maxSolvedDisplacementMagnitude(workingModel, result)
        << " beamForces=" << summarizeBeamForces(result) << "\n";

    const QString nodesCsvPath =
        diagnosticSidecarCsvPath(logPath, QStringLiteral("_nodes"));
    const QString beamsCsvPath =
        diagnosticSidecarCsvPath(logPath, QStringLiteral("_beams"));
    QString exportError;
    if (exportSolvedSubnodeCsv(nodesCsvPath, workingModel, result, &exportError)) {
        out << "Solved subnodes: " << nodesCsvPath << "\n";
    } else {
        out << "Solved subnode export failed: " << exportError << "\n";
    }
    exportError.clear();
    if (exportBeamForceCsv(beamsCsvPath, result, &exportError)) {
        out << "Beam force rows: " << beamsCsvPath << "\n";
    } else {
        out << "Beam force export failed: " << exportError << "\n";
    }

    if (result.exitFlag > 0) {
        QString applyError;
        if (!gt::model::FormFindingResultApplier::apply(workingModel, result, &applyError)) {
            out << "Apply result failed: " << applyError << "\n";
            return 8;
        }
        gt::model::DesignBaselineSummary baselineSummary;
        QString baselineError;
        if (!gt::model::DesignBaselineService::applyType1Baseline(workingModel,
                                                                  &baselineSummary,
                                                                  &baselineError)) {
            out << "Baseline update failed: " << baselineError << "\n";
            return 9;
        }
        out << "Baseline updated: " << baselineSummary.updatedCount << "\n";
    }

    log.flush();
    logFile.close();
    out << "Done. log=" << logPath << "\n";
    return result.exitFlag > 0 ? 0 : 10;
}

int diagnoseProjectInternalMembraneInitialSystem(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-project-internal-membrane <project.cgcs> [workflow]\n";
        return 64;
    }

    const QString projectPath = positionalArgs.at(2);
    const QString requestedWorkflow =
        positionalArgs.size() >= 4 ? positionalArgs.at(3) : QStringLiteral("parameter");

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }

    const QString workflow = diagnosticResolvedWorkflow(workspace, requestedWorkflow);
    const gt::design::ParameterDesignState* state =
        diagnosticDesignStateForWorkflow(workspace, workflow);
    if (state == nullptr) {
        QTextStream(stderr) << "Unknown workflow.\n";
        return 3;
    }

    gt::analysis::FormFindingOptions options;
    if (const gt::design::ParameterDesignTask* task = firstFormFindingTask(*state)) {
        options = task->formFindingOptions;
    }
    if (workflow == QStringLiteral("parameter")) {
        options.considerLoads = !options.activeLoadGroupIds.empty();
        options.considerSelfWeight = false;
    }

    const gt::model::GuiModel& model = workspace.modellingModel;
    gt::analysis::SolverTables tables;
    gt::analysis::CasadiEquilibriumSystem system;
    gt::math::Vector residual;
    gt::math::SparseMatrix jacobian;
    try {
        tables = gt::analysis::FormFindingModelBuilder::build(model, options);
        system = gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
        residual = system.residualFunction(system.initialGuess);
        jacobian = system.sparseJacobianFunction
                       ? system.sparseJacobianFunction(system.initialGuess)
                       : system.jacobianFunction(system.initialGuess).sparseView();
    } catch (const std::exception& ex) {
        QTextStream(stderr) << "Internal membrane diagnostic failed: "
                            << gt::util::decodeExceptionText(ex.what()) << "\n";
        return 4;
    } catch (...) {
        QTextStream(stderr) << "Internal membrane diagnostic failed: unknown exception\n";
        return 4;
    }

    std::set<int> membraneSubnodes;
    std::map<std::pair<int, int>, int> membraneEdgeUseCount;
    std::set<int> connectedToNonMembrane;
    int membraneElementCount = 0;
    int lineElementCount = 0;
    for (const gt::model::Element& element : model.elements()) {
        if (gt::model::isMembraneElement(element) && element.subnodeIds.size() == 3) {
            ++membraneElementCount;
            for (int subnodeId : element.subnodeIds) {
                membraneSubnodes.insert(subnodeId);
            }
            const std::array<std::pair<int, int>, 3> edges = {
                std::pair<int, int>{element.subnodeIds[0], element.subnodeIds[1]},
                std::pair<int, int>{element.subnodeIds[1], element.subnodeIds[2]},
                std::pair<int, int>{element.subnodeIds[2], element.subnodeIds[0]}
            };
            for (auto edge : edges) {
                if (edge.second < edge.first) {
                    std::swap(edge.first, edge.second);
                }
                ++membraneEdgeUseCount[edge];
            }
            continue;
        }
        if (gt::model::isLineElement(element)) {
            ++lineElementCount;
        }
        for (int subnodeId : element.subnodeIds) {
            connectedToNonMembrane.insert(subnodeId);
        }
    }
    for (const gt::model::BeamElement& beam : model.beamElements()) {
        if (!beam.enabled) {
            continue;
        }
        connectedToNonMembrane.insert(beam.startSubnodeId);
        connectedToNonMembrane.insert(beam.endSubnodeId);
    }

    std::set<int> boundarySubnodes;
    for (const auto& entry : membraneEdgeUseCount) {
        if (entry.second == 1) {
            boundarySubnodes.insert(entry.first.first);
            boundarySubnodes.insert(entry.first.second);
        }
    }

    std::set<int> fixedSubnodes;
    for (const gt::model::Constraint& constraint : model.constraints()) {
        if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
            || constraint.subnodeIds.empty()) {
            continue;
        }
        if (constraint.fixedTranslations[0]
            && constraint.fixedTranslations[1]
            && constraint.fixedTranslations[2]) {
            fixedSubnodes.insert(constraint.subnodeIds.front());
        }
    }

    struct NodeDiagnostic {
        int subnodeId = 0;
        QString name;
        gt::math::Vector3 coord = gt::math::Vector3::Zero();
        int baseIndex = -1;
        gt::math::Vector3 residual = gt::math::Vector3::Zero();
    };

    auto subnodeName = [&model](int subnodeId) {
        for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
            for (const gt::model::Subnode& subnode : node.subnodes) {
                if (subnode.id == subnodeId) {
                    return node.name;
                }
            }
        }
        return QStringLiteral("subnode %1").arg(subnodeId);
    };

    auto subnodeCoord = [&model](int subnodeId) -> gt::math::Vector3 {
        if (const gt::model::Subnode* subnode = model.findSubnode(subnodeId)) {
            return gt::math::Vector3(subnode->preciseLocalCoord);
        }
        return gt::math::Vector3(0.0, 0.0, 0.0);
    };

    std::vector<NodeDiagnostic> internalNodes;
    std::vector<NodeDiagnostic> boundaryFreeNodes;
    std::vector<NodeDiagnostic> connectedMembraneNodes;
    for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
        if (record.solverType != 4 || record.baseIndex < 0 || record.activeSubnodeIds.empty()) {
            continue;
        }
        const int subnodeId = record.activeSubnodeIds.front();
        if (!membraneSubnodes.contains(subnodeId)) {
            continue;
        }
        NodeDiagnostic node;
        node.subnodeId = subnodeId;
        node.name = subnodeName(subnodeId);
        node.coord = subnodeCoord(subnodeId);
        node.baseIndex = record.baseIndex;
        if (record.baseIndex + 2 < residual.size()) {
            node.residual =
                gt::math::Vector3(residual(record.baseIndex + 0),
                                  residual(record.baseIndex + 1),
                                  residual(record.baseIndex + 2));
        }
        const bool fixed = fixedSubnodes.contains(subnodeId);
        const bool boundary = boundarySubnodes.contains(subnodeId);
        const bool nonMembrane = connectedToNonMembrane.contains(subnodeId);
        if (!fixed && !boundary && !nonMembrane) {
            internalNodes.push_back(node);
        } else if (!fixed && boundary) {
            boundaryFreeNodes.push_back(node);
        } else if (!fixed && nonMembrane) {
            connectedMembraneNodes.push_back(node);
        }
    }

    auto residualStats = [](const std::vector<NodeDiagnostic>& nodes) {
        double normSquared = 0.0;
        double maxAbs = 0.0;
        int dofs = 0;
        for (const NodeDiagnostic& node : nodes) {
            for (int dof = 0; dof < 3; ++dof) {
                const double value = node.residual(dof);
                normSquared += value * value;
                maxAbs = std::max(maxAbs, std::abs(value));
                ++dofs;
            }
        }
        const double norm = std::sqrt(normSquared);
        const double rms = dofs > 0 ? norm / std::sqrt(static_cast<double>(dofs)) : 0.0;
        return std::tuple<double, double, double, int>(norm, rms, maxAbs, dofs);
    };

    auto dofSetForNodes = [](const std::vector<NodeDiagnostic>& nodes) {
        std::set<int> dofs;
        for (const NodeDiagnostic& node : nodes) {
            for (int dof = 0; dof < 3; ++dof) {
                dofs.insert(node.baseIndex + dof);
            }
        }
        return dofs;
    };
    const std::set<int> internalDofs = dofSetForNodes(internalNodes);
    const std::set<int> boundaryDofs = dofSetForNodes(boundaryFreeNodes);
    const std::set<int> connectedDofs = dofSetForNodes(connectedMembraneNodes);
    std::map<int, NodeDiagnostic> nodeByBaseIndex;
    for (const NodeDiagnostic& node : internalNodes) {
        nodeByBaseIndex[node.baseIndex] = node;
    }
    for (const NodeDiagnostic& node : boundaryFreeNodes) {
        nodeByBaseIndex[node.baseIndex] = node;
    }
    for (const NodeDiagnostic& node : connectedMembraneNodes) {
        nodeByBaseIndex[node.baseIndex] = node;
    }
    auto nodeForDof = [&nodeByBaseIndex](int dof) -> NodeDiagnostic {
        const int base = dof - (dof % 3);
        const auto it = nodeByBaseIndex.find(base);
        return it != nodeByBaseIndex.end() ? it->second : NodeDiagnostic{};
    };

    auto sparseBlockStats = [&jacobian](const std::set<int>& rowDofs,
                                        const std::set<int>& colDofs) {
        double frobSquared = 0.0;
        double maxAbs = 0.0;
        int nonZeroCount = 0;
        for (int outer = 0; outer < jacobian.outerSize(); ++outer) {
            for (gt::math::SparseMatrix::InnerIterator it(jacobian, outer); it; ++it) {
                const int row = static_cast<int>(it.row());
                const int col = static_cast<int>(it.col());
                if (!rowDofs.contains(row) || !colDofs.contains(col)) {
                    continue;
                }
                const double value = it.value();
                frobSquared += value * value;
                maxAbs = std::max(maxAbs, std::abs(value));
                ++nonZeroCount;
            }
        }
        return std::tuple<double, double, int>(std::sqrt(frobSquared), maxAbs, nonZeroCount);
    };

    struct Entry {
        double absValue = 0.0;
        double value = 0.0;
        int row = 0;
        int col = 0;
    };
    std::vector<Entry> internalEntries;
    for (int outer = 0; outer < jacobian.outerSize(); ++outer) {
        for (gt::math::SparseMatrix::InnerIterator it(jacobian, outer); it; ++it) {
            const int row = static_cast<int>(it.row());
            const int col = static_cast<int>(it.col());
            if (!internalDofs.contains(row)) {
                continue;
            }
            const double value = it.value();
            internalEntries.push_back({std::abs(value), value, row, col});
        }
    }
    std::sort(internalEntries.begin(), internalEntries.end(), [](const Entry& a, const Entry& b) {
        return a.absValue > b.absValue;
    });

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(17);
    out << "source,program_sparse_casadi_equilibrium_system\n";
    out << "project," << projectPath << "\n";
    out << "workflow," << workflow << "\n";
    out << "derivativeBackend," << system.derivativeBackend
        << ",reason," << system.derivativeBackendReason << "\n";
    out << "counts,dof," << system.dofNumber
        << ",constraints," << system.constraintNumber
        << ",unknowns," << system.unknownNumber
        << ",membraneElements," << membraneElementCount
        << ",lineElements," << lineElementCount
        << ",beamElements," << model.beamElements().size()
        << ",membraneRows," << tables.membraneTable.rows()
        << ",membraneAreaSmoothing," << tables.membraneAreaSmoothing
        << ",jacobianRows," << jacobian.rows()
        << ",jacobianCols," << jacobian.cols()
        << ",jacobianNonZeros," << jacobian.nonZeros() << "\n";
    out << "nodeCounts,internal," << internalNodes.size()
        << ",boundaryFree," << boundaryFreeNodes.size()
        << ",connectedMembrane," << connectedMembraneNodes.size()
        << ",fixed," << fixedSubnodes.size() << "\n";
    out << "initialResidual,totalNorm," << residual.norm()
        << ",totalRms," << gt::analysis::residualRmsNorm(residual) << "\n";

    const auto [intNorm, intRms, intMaxAbs, intDofs] = residualStats(internalNodes);
    const auto [bndNorm, bndRms, bndMaxAbs, bndDofs] = residualStats(boundaryFreeNodes);
    const auto [connNorm, connRms, connMaxAbs, connDofs] = residualStats(connectedMembraneNodes);
    out << "residualStats,internal,dofs," << intDofs
        << ",norm," << intNorm
        << ",rms," << intRms
        << ",maxAbs," << intMaxAbs << "\n";
    out << "residualStats,boundaryFree,dofs," << bndDofs
        << ",norm," << bndNorm
        << ",rms," << bndRms
        << ",maxAbs," << bndMaxAbs << "\n";
    out << "residualStats,connectedMembrane,dofs," << connDofs
        << ",norm," << connNorm
        << ",rms," << connRms
        << ",maxAbs," << connMaxAbs << "\n";

    auto printTopResiduals = [&out](const QString& group, std::vector<NodeDiagnostic> nodes) {
        std::sort(nodes.begin(), nodes.end(), [](const NodeDiagnostic& a, const NodeDiagnostic& b) {
            return a.residual.norm() > b.residual.norm();
        });
        const int count = std::min<int>(20, nodes.size());
        for (int idx = 0; idx < count; ++idx) {
            const NodeDiagnostic& node = nodes[static_cast<std::size_t>(idx)];
            out << "node," << group
                << ",rank," << idx + 1
                << ",subnodeId," << node.subnodeId
                << ",baseIndex," << node.baseIndex
                << ",name," << node.name
                << ",x," << node.coord(0)
                << ",y," << node.coord(1)
                << ",z," << node.coord(2)
                << ",rx," << node.residual(0)
                << ",ry," << node.residual(1)
                << ",rz," << node.residual(2)
                << ",rnorm," << node.residual.norm() << "\n";
        }
    };
    printTopResiduals(QStringLiteral("internal"), internalNodes);
    printTopResiduals(QStringLiteral("boundaryFree"), boundaryFreeNodes);
    printTopResiduals(QStringLiteral("connectedMembrane"), connectedMembraneNodes);

    const auto [jiiFrob, jiiMax, jiiNnz] = sparseBlockStats(internalDofs, internalDofs);
    const auto [jibFrob, jibMax, jibNnz] = sparseBlockStats(internalDofs, boundaryDofs);
    const auto [jicFrob, jicMax, jicNnz] = sparseBlockStats(internalDofs, connectedDofs);
    const auto [jbiFrob, jbiMax, jbiNnz] = sparseBlockStats(boundaryDofs, internalDofs);
    const auto [jbbFrob, jbbMax, jbbNnz] = sparseBlockStats(boundaryDofs, boundaryDofs);
    auto componentDofs = [](const std::vector<NodeDiagnostic>& nodes, int component) {
        std::set<int> dofs;
        for (const NodeDiagnostic& node : nodes) {
            dofs.insert(node.baseIndex + component);
        }
        return dofs;
    };
    const std::array<std::set<int>, 3> internalComponentDofs = {
        componentDofs(internalNodes, 0),
        componentDofs(internalNodes, 1),
        componentDofs(internalNodes, 2)
    };
    const std::array<std::set<int>, 3> boundaryComponentDofs = {
        componentDofs(boundaryFreeNodes, 0),
        componentDofs(boundaryFreeNodes, 1),
        componentDofs(boundaryFreeNodes, 2)
    };
    out << "jacobianBlock,internalRows_internalCols,rows," << internalDofs.size()
        << ",cols," << internalDofs.size()
        << ",nnz," << jiiNnz
        << ",frob," << jiiFrob
        << ",maxAbs," << jiiMax << "\n";
    out << "jacobianBlock,internalRows_boundaryFreeCols,rows," << internalDofs.size()
        << ",cols," << boundaryDofs.size()
        << ",nnz," << jibNnz
        << ",frob," << jibFrob
        << ",maxAbs," << jibMax << "\n";
    out << "jacobianBlock,internalRows_connectedMembraneCols,rows," << internalDofs.size()
        << ",cols," << connectedDofs.size()
        << ",nnz," << jicNnz
        << ",frob," << jicFrob
        << ",maxAbs," << jicMax << "\n";
    out << "jacobianBlock,boundaryFreeRows_internalCols,rows," << boundaryDofs.size()
        << ",cols," << internalDofs.size()
        << ",nnz," << jbiNnz
        << ",frob," << jbiFrob
        << ",maxAbs," << jbiMax << "\n";
    out << "jacobianBlock,boundaryFreeRows_boundaryFreeCols,rows," << boundaryDofs.size()
        << ",cols," << boundaryDofs.size()
        << ",nnz," << jbbNnz
        << ",frob," << jbbFrob
        << ",maxAbs," << jbbMax << "\n";
    const QString dofNames = QStringLiteral("xyz");
    for (int rowComponent = 0; rowComponent < 3; ++rowComponent) {
        for (int colComponent = 0; colComponent < 3; ++colComponent) {
            const auto [frob, maxAbs, nnz] =
                sparseBlockStats(internalComponentDofs[static_cast<std::size_t>(rowComponent)],
                                 internalComponentDofs[static_cast<std::size_t>(colComponent)]);
            out << "jacobianComponentBlock,internal_internal"
                << ",rowDof," << dofNames.mid(rowComponent, 1)
                << ",colDof," << dofNames.mid(colComponent, 1)
                << ",rows," << internalComponentDofs[static_cast<std::size_t>(rowComponent)].size()
                << ",cols," << internalComponentDofs[static_cast<std::size_t>(colComponent)].size()
                << ",nnz," << nnz
                << ",frob," << frob
                << ",maxAbs," << maxAbs << "\n";
        }
    }
    for (int rowComponent = 0; rowComponent < 3; ++rowComponent) {
        for (int colComponent = 0; colComponent < 3; ++colComponent) {
            const auto [frob, maxAbs, nnz] =
                sparseBlockStats(internalComponentDofs[static_cast<std::size_t>(rowComponent)],
                                 boundaryComponentDofs[static_cast<std::size_t>(colComponent)]);
            out << "jacobianComponentBlock,internal_boundary"
                << ",rowDof," << dofNames.mid(rowComponent, 1)
                << ",colDof," << dofNames.mid(colComponent, 1)
                << ",rows," << internalComponentDofs[static_cast<std::size_t>(rowComponent)].size()
                << ",cols," << boundaryComponentDofs[static_cast<std::size_t>(colComponent)].size()
                << ",nnz," << nnz
                << ",frob," << frob
                << ",maxAbs," << maxAbs << "\n";
        }
    }

    std::vector<int> internalDofList(internalDofs.begin(), internalDofs.end());
    std::unordered_map<int, int> internalLocalIndexByDof;
    internalLocalIndexByDof.reserve(internalDofList.size());
    for (int idx = 0; idx < static_cast<int>(internalDofList.size()); ++idx) {
        internalLocalIndexByDof[internalDofList[static_cast<std::size_t>(idx)]] = idx;
    }
    gt::math::Matrix internalBlock =
        gt::math::Matrix::Zero(static_cast<int>(internalDofList.size()),
                               static_cast<int>(internalDofList.size()));
    for (int outer = 0; outer < jacobian.outerSize(); ++outer) {
        for (gt::math::SparseMatrix::InnerIterator it(jacobian, outer); it; ++it) {
            const auto rowIt = internalLocalIndexByDof.find(static_cast<int>(it.row()));
            if (rowIt == internalLocalIndexByDof.end()) {
                continue;
            }
            const auto colIt = internalLocalIndexByDof.find(static_cast<int>(it.col()));
            if (colIt == internalLocalIndexByDof.end()) {
                continue;
            }
            internalBlock(rowIt->second, colIt->second) = it.value();
        }
    }
    if (internalBlock.rows() > 0) {
        const gt::math::Matrix symmetricInternalBlock = 0.5 * (internalBlock + internalBlock.transpose());
        Eigen::SelfAdjointEigenSolver<gt::math::Matrix> eigenSolver(symmetricInternalBlock);
        if (eigenSolver.info() == Eigen::Success) {
            const gt::math::Vector eigenvalues = eigenSolver.eigenvalues();
            int negativeCount = 0;
            int nearZero1e8Count = 0;
            int nearZero1e6Count = 0;
            for (int idx = 0; idx < eigenvalues.size(); ++idx) {
                const double value = eigenvalues(idx);
                if (value < -1.0e-8) {
                    ++negativeCount;
                }
                if (std::abs(value) < 1.0e-8) {
                    ++nearZero1e8Count;
                }
                if (std::abs(value) < 1.0e-6) {
                    ++nearZero1e6Count;
                }
            }
            const int eigenvalueCount = static_cast<int>(eigenvalues.size());
            const int p01Index = std::clamp(
                static_cast<int>(std::floor(0.01 * static_cast<double>(eigenvalueCount - 1))),
                0,
                eigenvalueCount - 1);
            const int p99Index = std::clamp(
                static_cast<int>(std::floor(0.99 * static_cast<double>(eigenvalueCount - 1))),
                0,
                eigenvalueCount - 1);
            out << "jacobianEigen,internalSym"
                << ",count," << eigenvalues.size()
                << ",min," << eigenvalues(0)
                << ",p01," << eigenvalues(p01Index)
                << ",median," << eigenvalues(eigenvalues.size() / 2)
                << ",p99," << eigenvalues(p99Index)
                << ",max," << eigenvalues(eigenvalues.size() - 1)
                << ",negativeLt1e-8," << negativeCount
                << ",absLt1e-8," << nearZero1e8Count
                << ",absLt1e-6," << nearZero1e6Count << "\n";
        }
        Eigen::JacobiSVD<gt::math::Matrix> svd(internalBlock);
        const gt::math::Vector singularValues = svd.singularValues();
        if (singularValues.size() > 0) {
            int tinyCount = 0;
            for (int idx = 0; idx < singularValues.size(); ++idx) {
                if (singularValues(idx) < 1.0e-8) {
                    ++tinyCount;
                }
            }
            out << "jacobianSvd,internal"
                << ",count," << singularValues.size()
                << ",max," << singularValues(0)
                << ",median," << singularValues(singularValues.size() / 2)
                << ",min," << singularValues(singularValues.size() - 1)
                << ",condition,"
                << (singularValues(singularValues.size() - 1) > 0.0
                        ? singularValues(0) / singularValues(singularValues.size() - 1)
                        : std::numeric_limits<double>::infinity())
                << ",lt1e-8," << tinyCount << "\n";
        }
    }

    gt::math::SparseMatrix unitSystem = jacobian.transpose() * jacobian;
    unitSystem.makeCompressed();
    constexpr double diagnosticUnitLambda = 1.0e-10;
    for (int idx = 0; idx < std::min(unitSystem.rows(), unitSystem.cols()); ++idx) {
        unitSystem.coeffRef(idx, idx) += diagnosticUnitLambda;
    }
    unitSystem.makeCompressed();
    const gt::math::Vector unitRhs = jacobian.transpose() * residual;
    auto printVectorGroupStats = [&out](const QString& name,
                                        const gt::math::Vector& values,
                                        const std::set<int>& dofs) {
        double normSquared = 0.0;
        double maxAbs = 0.0;
        int count = 0;
        for (int dof : dofs) {
            if (dof < 0 || dof >= values.size()) {
                continue;
            }
            const double value = values(dof);
            normSquared += value * value;
            maxAbs = std::max(maxAbs, std::abs(value));
            ++count;
        }
        out << "normalRhsStats," << name
            << ",dofs," << count
            << ",norm," << std::sqrt(normSquared)
            << ",rms," << (count > 0 ? std::sqrt(normSquared) / std::sqrt(static_cast<double>(count)) : 0.0)
            << ",maxAbs," << maxAbs << "\n";
    };
    auto printTopVectorNodes = [&out](const QString& name,
                                      const gt::math::Vector& values,
                                      std::vector<NodeDiagnostic> nodes) {
        struct VectorNode {
            double magnitude = 0.0;
            NodeDiagnostic node;
            gt::math::Vector3 value = gt::math::Vector3::Zero();
        };
        std::vector<VectorNode> vectorNodes;
        vectorNodes.reserve(nodes.size());
        for (const NodeDiagnostic& node : nodes) {
            if (node.baseIndex < 0 || node.baseIndex + 2 >= values.size()) {
                continue;
            }
            const gt::math::Vector3 value(values(node.baseIndex + 0),
                                          values(node.baseIndex + 1),
                                          values(node.baseIndex + 2));
            vectorNodes.push_back({value.norm(), node, value});
        }
        std::sort(vectorNodes.begin(), vectorNodes.end(), [](const VectorNode& a, const VectorNode& b) {
            return a.magnitude > b.magnitude;
        });
        const int count = std::min<int>(20, vectorNodes.size());
        for (int idx = 0; idx < count; ++idx) {
            const VectorNode& entry = vectorNodes[static_cast<std::size_t>(idx)];
            out << "normalRhsNode," << name
                << ",rank," << idx + 1
                << ",subnodeId," << entry.node.subnodeId
                << ",baseIndex," << entry.node.baseIndex
                << ",name," << entry.node.name
                << ",gx," << entry.value(0)
                << ",gy," << entry.value(1)
                << ",gz," << entry.value(2)
                << ",gnorm," << entry.magnitude << "\n";
        }
    };
    printVectorGroupStats(QStringLiteral("internal"), unitRhs, internalDofs);
    printVectorGroupStats(QStringLiteral("boundaryFree"), unitRhs, boundaryDofs);
    printVectorGroupStats(QStringLiteral("connectedMembrane"), unitRhs, connectedDofs);
    printTopVectorNodes(QStringLiteral("internal"), unitRhs, internalNodes);
    printTopVectorNodes(QStringLiteral("boundaryFree"), unitRhs, boundaryFreeNodes);
    Eigen::SimplicialLDLT<gt::math::SparseMatrix> unitLdlt;
    unitLdlt.compute(unitSystem);
    if (unitLdlt.info() == Eigen::Success) {
        const gt::math::Vector unitDelta = -unitLdlt.solve(unitRhs);
        if (unitLdlt.info() == Eigen::Success && unitDelta.allFinite()) {
            auto printTopDelta = [&out, &unitDelta](const QString& group,
                                                    std::vector<NodeDiagnostic> nodes) {
                struct DeltaNode {
                    double magnitude = 0.0;
                    NodeDiagnostic node;
                    gt::math::Vector3 delta = gt::math::Vector3::Zero();
                };
                std::vector<DeltaNode> deltas;
                deltas.reserve(nodes.size());
                for (const NodeDiagnostic& node : nodes) {
                    if (node.baseIndex < 0 || node.baseIndex + 2 >= unitDelta.size()) {
                        continue;
                    }
                    const gt::math::Vector3 delta(unitDelta(node.baseIndex + 0),
                                                  unitDelta(node.baseIndex + 1),
                                                  unitDelta(node.baseIndex + 2));
                    deltas.push_back({delta.norm(), node, delta});
                }
                std::sort(deltas.begin(), deltas.end(), [](const DeltaNode& a, const DeltaNode& b) {
                    return a.magnitude > b.magnitude;
                });
                const int count = std::min<int>(20, deltas.size());
                for (int idx = 0; idx < count; ++idx) {
                    const DeltaNode& entry = deltas[static_cast<std::size_t>(idx)];
                    out << "unitDampingStepNode," << group
                        << ",rank," << idx + 1
                        << ",subnodeId," << entry.node.subnodeId
                        << ",baseIndex," << entry.node.baseIndex
                        << ",name," << entry.node.name
                        << ",x," << entry.node.coord(0)
                        << ",y," << entry.node.coord(1)
                        << ",z," << entry.node.coord(2)
                        << ",dx," << entry.delta(0)
                        << ",dy," << entry.delta(1)
                        << ",dz," << entry.delta(2)
                        << ",disp," << entry.magnitude << "\n";
                }
            };
            out << "unitDampingStep,lambda," << diagnosticUnitLambda
                << ",deltaNorm," << unitDelta.norm()
                << ",linearResidualNorm," << (unitSystem * unitDelta + unitRhs).norm() << "\n";
            printTopDelta(QStringLiteral("internal"), internalNodes);
            printTopDelta(QStringLiteral("boundaryFree"), boundaryFreeNodes);
        }
    }

    const int printCount = std::min<int>(50, internalEntries.size());
    for (int idx = 0; idx < printCount; ++idx) {
        const Entry& entry = internalEntries[static_cast<std::size_t>(idx)];
        out << "jacobianEntry,internalRows_allCols"
            << ",rank," << idx + 1
            << ",row," << entry.row
            << ",rowDof," << dofNames.mid(entry.row % 3, 1)
            << ",col," << entry.col
            << ",colDof," << dofNames.mid(entry.col % 3, 1)
            << ",value," << entry.value << "\n";
    }

    return 0;
}

int diagnoseStability(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-stability <project.cgcs> [workflow] [dense|lobpcg|spectra]\n";
        return 64;
    }

    const QString projectPath = positionalArgs.at(2);
    const QString requestedWorkflow =
        positionalArgs.size() >= 4 ? positionalArgs.at(3) : QStringLiteral("parameter");
    const QString requestedEigenSolver =
        positionalArgs.size() >= 5 ? positionalArgs.at(4).trimmed().toLower() : QString();

    QElapsedTimer totalTimer;
    totalTimer.start();
    QElapsedTimer timer;

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    timer.start();
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    const qint64 loadProjectMs = timer.elapsed();

    const QString workflow = diagnosticResolvedWorkflow(workspace, requestedWorkflow);
    const gt::design::ParameterDesignState* state =
        diagnosticDesignStateForWorkflow(workspace, workflow);
    if (state == nullptr) {
        QTextStream(stderr) << "Unknown workflow.\n";
        return 3;
    }

    DiagnosticStabilityBase stabilityBase;
    if (!resolveDiagnosticStabilityBase(workspace,
                                        workflow,
                                        *state,
                                        &stabilityBase,
                                        &errorMessage)) {
        QTextStream(stderr) << errorMessage << "\n";
        return 4;
    }
    gt::model::GuiModel stabilityModel = stabilityBase.model;

    gt::analysis::StabilityAnalysisOptions options;
    if (const auto* stabilityTask = firstStabilityTask(*state)) {
        options = stabilityTask->stabilityOptions;
    }
    options.eigenvalueCount = 10;
    if (requestedEigenSolver == QStringLiteral("dense")
        || requestedEigenSolver == QStringLiteral("lobpcg")
        || requestedEigenSolver == QStringLiteral("spectra")) {
        options.eigenSolver = requestedEigenSolver;
    }
    options.fallbackToDenseEigenSolver = false;
    QVector<QPair<QString, qint64>> stabilityStageTicks;
    QElapsedTimer stabilityStageTimer;
    options.progressCallback = [&stabilityStageTicks, &stabilityStageTimer](
                                   const gt::analysis::StabilityAnalysisProgress& progress) {
        if (!stabilityStageTimer.isValid()) {
            stabilityStageTimer.start();
        }
        stabilityStageTicks.push_back(qMakePair(progress.stageKey, stabilityStageTimer.elapsed()));
        return false;
    };
    timer.restart();
    const gt::analysis::SolverTables stabilityTables =
        gt::analysis::FormFindingModelBuilder::build(stabilityModel,
                                                     gt::analysis::FormFindingOptions());
    const qint64 tableBuildMs = timer.elapsed();

    timer.restart();
    const gt::math::Vector stateVector =
        rebaseDiagnosticFormFindingState(stabilityBase.result, stabilityTables);
    const qint64 rebaseMs = timer.elapsed();

    timer.restart();
    const gt::analysis::StabilityAnalysisResult result =
        gt::analysis::StabilityAnalysisService::analyze(stabilityTables,
                                                       stateVector,
                                                       options);
    const qint64 analyzeMs = timer.elapsed();

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(17);
    out << "project," << projectPath << "\n";
    out << "workflow," << workflow << "\n";
    out << "baseSource," << stabilityBase.source << "\n";
    out << "modelNodes," << stabilityModel.generalizedNodes().size()
        << ",modelElements," << stabilityModel.elements().size()
        << ",modelLoads," << stabilityModel.loads().size()
        << ",modelConstraints," << stabilityModel.constraints().size() << "\n";
    out << "nodeRows," << stabilityTables.nodeTable.rows()
        << ",elementRows," << stabilityTables.elementTable.rows()
        << ",constraintRows," << stabilityTables.constraintTable.rows() << "\n";
    out << "dof," << result.dofNumber
        << ",constraints," << result.constraintNumber
        << ",unknowns," << result.unknownNumber
        << ",storedProjectedRows," << result.projectedEnergyMatrix.rows() << "\n";
    out << "loadProjectMs," << loadProjectMs << "\n";
    out << "tableBuildMs," << tableBuildMs << "\n";
    out << "rebaseMs," << rebaseMs << "\n";
    out << "analyzeMs," << analyzeMs << "\n";
    out << "totalMs," << totalTimer.elapsed() << "\n";
    out << "minEigenvalue," << result.minStabilityEigenvalue << "\n";
    out << "nullity," << result.nullity << "\n";
    out << "classification," << result.classification << "\n";
    out << "eigenSolverRequested," << options.eigenSolver << "\n";
    out << "eigenSolverUsed," << result.eigenSolverUsed << "\n";
    out << "hasCompleteEigenSpectrum," << (result.hasCompleteEigenSpectrum ? 1 : 0) << "\n";
    out << "eigenSolveConverged," << (result.eigenSolveConverged ? 1 : 0) << "\n";
    out << "eigenIterations," << result.eigenIterations << "\n";
    out << "convergedEigenvalueCount," << result.convergedEigenvalueCount << "\n";
    out << "eigenvalues";
    for (int idx = 0; idx < result.stabilityEigenvalues.size(); ++idx) {
        out << "," << result.stabilityEigenvalues(idx);
    }
    out << "\n";
    out << "eigenResidualNorms";
    for (int idx = 0; idx < result.eigenResidualNorms.size(); ++idx) {
        out << "," << result.eigenResidualNorms(idx);
    }
    out << "\n";
    out << "stageDurations";
    for (int idx = 1; idx < stabilityStageTicks.size(); ++idx) {
        const qint64 duration = stabilityStageTicks.at(idx).second
                                - stabilityStageTicks.at(idx - 1).second;
        out << "," << stabilityStageTicks.at(idx - 1).first << ":" << duration;
    }
    if (!stabilityStageTicks.isEmpty()) {
        const qint64 finalDuration = analyzeMs - stabilityStageTicks.back().second;
        out << "," << stabilityStageTicks.back().first << ":" << finalDuration;
    }
    out << "\n";
    return 0;
}

const gt::analysis::AnalysisTask* firstModalTask(const gt::analysis::AnalysisTaskState& state) {
    for (const gt::analysis::AnalysisTask& task : state.tasks) {
        if (task.typeKey.trimmed().toLower() == QStringLiteral("modal")) {
            return &task;
        }
    }
    return nullptr;
}

void writeMatrixStats(QTextStream& out,
                      const QString& prefix,
                      const gt::math::Matrix& matrix) {
    out << prefix << "Rows," << matrix.rows()
        << "," << prefix << "Cols," << matrix.cols() << "\n";
    if (matrix.size() <= 0) {
        return;
    }
    const gt::math::Matrix sym = 0.5 * (matrix + matrix.transpose());
    const Eigen::SelfAdjointEigenSolver<gt::math::Matrix> eig(sym, Eigen::EigenvaluesOnly);
    out << prefix << "FrobeniusNorm," << matrix.norm() << "\n";
    out << prefix << "Trace," << matrix.trace() << "\n";
    out << prefix << "DiagonalMin," << matrix.diagonal().minCoeff()
        << "," << prefix << "DiagonalMax," << matrix.diagonal().maxCoeff() << "\n";
    if (eig.info() == Eigen::Success && eig.eigenvalues().size() > 0) {
        const gt::math::Vector values = eig.eigenvalues();
        out << prefix << "EigenMin," << values(0)
            << "," << prefix << "EigenMax," << values(values.size() - 1) << "\n";
        double positiveMin = std::numeric_limits<double>::infinity();
        for (int idx = 0; idx < values.size(); ++idx) {
            if (values(idx) > 1.0e-12) {
                positiveMin = std::min(positiveMin, values(idx));
            }
        }
        if (std::isfinite(positiveMin) && positiveMin > 0.0) {
            out << prefix << "PositiveConditionEstimate,"
                << values(values.size() - 1) / positiveMin << "\n";
        }
    }
}

// Saved modal frames omit the chamber records. Recover them from the same
// reference mesh and load selection used to obtain the saved equilibrium.
gt::analysis::SolverTables savedModalTables(const gt::io::ProjectWorkspace& workspace,
                                           const gt::analysis::AnalysisTask& task) {
    const auto* baseline = diagnosticAnalysisBaseline(workspace);
    if (baseline && !baseline->inflationLoads().empty() && !task.options.activeLoadGroupIds.empty()) {
        auto options = task.options;
        options.considerLoads = true;
        auto tables = gt::analysis::FormFindingModelBuilder::build(*baseline, options);
        if (!tables.inflationLoadRecords.empty()) return tables;
    }
    return gt::analysis::FormFindingModelBuilder::build(task.resultModel);
}

int diagnoseModal(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-modal <project.cgcs> [auto|sparse|dense] [modeCount]\n";
        return 64;
    }

    const QString projectPath = positionalArgs.at(2);
    QElapsedTimer totalTimer;
    totalTimer.start();
    QElapsedTimer timer;

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    timer.start();
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    const qint64 loadProjectMs = timer.elapsed();

    // 优先用模态任务保存的平衡态；没有时（如只建了静力任务的大模型）临时求一次静力平衡作基准。
    const gt::analysis::AnalysisTask* modalTask = firstModalTask(workspace.analysisTaskState);
    gt::model::GuiModel baseModel;
    gt::analysis::FormFindingResult baseResult;
    gt::analysis::ModalAnalysisOptions options;
    qint64 baseSolveMs = 0;
    const bool saved = modalTask != nullptr && modalTask->hasResult && modalTask->result.solution.size() > 0
                       && !modalTask->resultModel.generalizedNodes().empty();
    if (saved) {
        baseModel = modalTask->resultModel;
        baseResult = modalTask->result;
        options = modalTask->modalOptions;
    } else {
        const gt::model::GuiModel* baselineModel = diagnosticAnalysisBaseline(workspace);
        if (baselineModel == nullptr) {
            QTextStream(stderr) << "No modal task result and no analysis-ready model.\n";
            return 4;
        }
        const gt::analysis::AnalysisTask* staticTask = firstStaticTask(workspace.analysisTaskState);
        gt::analysis::FormFindingOptions staticOptions =
            modalTask ? modalTask->options :
            (staticTask ? staticTask->options : gt::analysis::defaultStaticOptions());
        staticOptions.considerLoads = (modalTask || staticOptions.considerLoads)
                                      && !staticOptions.activeLoadGroupIds.empty();
        staticOptions.considerGroundContact = false;
        staticOptions.iterationCallback = {};
        staticOptions.stageCallback = {};
        QTextStream(stderr) << "baseSolve,start,nodes," << baselineModel->generalizedNodes().size()
                            << ",elements," << baselineModel->elements().size() << Qt::endl;
        timer.restart();
        baseResult = gt::analysis::FormFindingService::run(*baselineModel, staticOptions);
        baseSolveMs = timer.elapsed();
        QTextStream(stderr) << "baseSolve,done,ms," << baseSolveMs << ",exitFlag," << baseResult.exitFlag
                            << Qt::endl;
        QString previewError;
        if (baseResult.exitFlag <= 0 || baseResult.solution.size() <= 0
            || !gt::analysis::buildPreviewModelFromResultFrame(*baselineModel, baseResult, &baseModel, &previewError)) {
            QTextStream(stderr) << "Temporary static base solve failed: " << previewError << "\n";
            return 4;
        }
        if (modalTask != nullptr) {
            options = modalTask->modalOptions;
        }
    }

    timer.restart();
    const auto modalTables = saved ? savedModalTables(workspace, *modalTask)
        : !baseResult.tables.inflationLoadRecords.empty() ? std::move(baseResult.tables)
        : gt::analysis::FormFindingModelBuilder::build(baseModel);
    const qint64 tableBuildMs = timer.elapsed();

    timer.restart();
    const gt::math::Vector rebasedState = modalTables.inflationLoadRecords.empty()
        ? rebaseDiagnosticFormFindingState(baseResult, modalTables) : baseResult.solution;
    const qint64 rebaseMs = timer.elapsed();

    // 可选参数：[eigenSolver auto|sparse|dense] [modeCount]，便于对比稀疏与稠密求解。
    if (positionalArgs.size() >= 4) {
        options.eigenSolver = positionalArgs.at(3).trimmed().toLower();
    }
    if (positionalArgs.size() >= 5 && positionalArgs.at(4).toInt() > 0) {
        options.modeCount = positionalArgs.at(4).toInt();
    }
    QVector<QPair<QString, qint64>> modalStageTicks;
    QElapsedTimer modalStageTimer;
    options.progressCallback = [&modalStageTicks, &modalStageTimer](
                                   const gt::analysis::ModalAnalysisProgress& progress) {
        if (!modalStageTimer.isValid()) {
            modalStageTimer.start();
        }
        if (modalStageTicks.isEmpty() || modalStageTicks.back().first != progress.stageKey) {
            modalStageTicks.push_back(qMakePair(progress.stageKey, modalStageTimer.elapsed()));
            QTextStream(stderr) << "stage," << progress.stageKey << "," << modalStageTimer.elapsed() << Qt::endl;
        }
        static QString lastMessage;
        // 稀疏求解的子阶段（分解 / Lanczos / Sturm 校核 …）在“，分解”之前，变化时才打印。
        const QString messageHead = progress.message.section(QStringLiteral("，分解"), 0, 0);
        if (messageHead != lastMessage) {
            lastMessage = messageHead;
            QTextStream(stderr) << "progress," << modalStageTimer.elapsed() << "," << progress.message << Qt::endl;
        }
        return false;
    };
    timer.restart();
    gt::analysis::ModalAnalysisResult result;
    try {
        result = gt::analysis::ModalAnalysisService::analyze(modalTables, rebasedState, options);
    } catch (const std::exception& ex) {
        QTextStream(stderr) << "Modal analysis failed: " << gt::util::decodeExceptionText(ex.what()) << "\n";
        return 5;
    }
    const qint64 analyzeMs = timer.elapsed();

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(17);
    out << "project," << projectPath << "\n";
    if (modalTask != nullptr) {
        out << "taskId," << modalTask->id << ",taskName," << modalTask->name << "\n";
    }
    out << "baseSolveMs," << baseSolveMs << "\n";
    out << "modelNodes," << baseModel.generalizedNodes().size()
        << ",modelBeamElements," << baseModel.beamElements().size()
        << ",modelElements," << baseModel.elements().size()
        << ",modelConstraints," << baseModel.constraints().size() << "\n";
    out << "dof," << result.dofNumber
        << ",constraints," << result.constraintNumber
        << ",unknowns," << result.unknownNumber
        << ",projectedDof," << result.projectedDofNumber << "\n";
    out << "eigenSolverRequested," << options.eigenSolver
        << ",eigenSolverUsed," << result.eigenSolverUsed
        << ",converged," << (result.converged ? 1 : 0)
        << ",shift," << result.eigenShift
        << ",factorizations," << result.eigenFactorizations
        << ",iterations," << result.eigenIterations
        << ",sturmCount," << result.eigenSturmCount << "\n";
    out << "KpNonZeros," << result.projectedStiffnessMatrix.nonZeros()
        << ",MpNonZeros," << result.projectedMassMatrix.nonZeros() << "\n";
    out << "chambers," << modalTables.inflationLoadRecords.size()
        << ",KpLowRankColumns," << result.projectedStiffnessColumns.cols() << "\n";
    out << "loadProjectMs," << loadProjectMs << "\n";
    out << "tableBuildMs," << tableBuildMs << "\n";
    out << "rebaseMs," << rebaseMs << "\n";
    out << "analyzeMs," << analyzeMs << "\n";
    out << "stageDurations";
    for (int idx = 0; idx < modalStageTicks.size(); ++idx) {
        const qint64 end = idx + 1 < modalStageTicks.size() ? modalStageTicks.at(idx + 1).second : analyzeMs;
        out << "," << modalStageTicks.at(idx).first << ":" << (end - modalStageTicks.at(idx).second);
    }
    out << "\n";
    out << "totalMs," << totalTimer.elapsed() << "\n";
    // 稠密统计（含全谱特征值）只对小规模问题做，避免数万自由度时内存爆炸。
    constexpr int kDenseStatsDofLimit = 3000;
    if (result.projectedDofNumber <= kDenseStatsDofLimit) {
        writeMatrixStats(out, QStringLiteral("Kp"), result.denseProjectedStiffness());
        writeMatrixStats(out, QStringLiteral("Mp"), gt::math::Matrix(result.projectedMassMatrix));
    }
    const int count = std::min(20, result.modeCount);
    for (int idx = 0; idx < count; ++idx) {
        out << "mode," << (idx + 1)
            << ",omega2," << result.omegaSquared(idx)
            << ",frequencyHz," << result.frequencyHz(idx)
            << ",residual," << result.modalResidualNorms(idx) << "\n";
    }
    for (const QString& warning : result.warnings) {
        out << "warning," << warning << "\n";
    }
    return 0;
}

// 非线性动力时程自检：以一阶非刚体振型作初始位移做无阻尼自由振动，量测周期与模态对比。
// 用法：cgcs --diagnose-dynamic <project.cgcs> [modeIndex=1] [stepsPerPeriod=50] [periods=3]
int diagnoseDynamic(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-dynamic <project.cgcs> [modeIndex] [stepsPerPeriod] [periods]\n";
        return 64;
    }

    const QString projectPath = positionalArgs.at(2);
    int requestedMode = positionalArgs.size() >= 4 ? std::max(1, positionalArgs.at(3).toInt()) : 1;
    const int stepsPerPeriod =
        positionalArgs.size() >= 5 ? std::max(8, positionalArgs.at(4).toInt()) : 50;
    const int periods = positionalArgs.size() >= 6 ? std::max(1, positionalArgs.at(5).toInt()) : 3;

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }

    const gt::analysis::AnalysisTask* modalTask = firstModalTask(workspace.analysisTaskState);
    if (modalTask == nullptr || !modalTask->hasResult || modalTask->result.solution.size() <= 0
        || modalTask->resultModel.generalizedNodes().empty()) {
        QTextStream(stderr) << "No modal task with saved equilibrium result/model in project.\n";
        return 3;
    }

    const auto tables = savedModalTables(workspace, *modalTask);
    const gt::math::Vector equilibriumState = tables.inflationLoadRecords.empty()
        ? rebaseDiagnosticFormFindingState(modalTask->result, tables) : modalTask->result.solution;

    // 模态分析获得参考频率与振型。
    gt::analysis::ModalAnalysisOptions modalOptions = modalTask->modalOptions;
    modalOptions.progressCallback = {};
    modalOptions.modeCount = std::max(modalOptions.modeCount, requestedMode + 5);
    const gt::analysis::ModalAnalysisResult modal =
        gt::analysis::ModalAnalysisService::analyze(tables, equilibriumState, modalOptions);
    if (modal.modeVectors.cols() <= 0 || modal.frequencyHz.size() <= 0) {
        QTextStream(stderr) << "Modal analysis produced no usable modes.\n";
        return 4;
    }

    // 选取第一个频率显著非零的模态（跳过近零/刚体模态）。
    int modeIdx = -1;
    int nonRigidCount = 0;
    for (int idx = 0; idx < modal.frequencyHz.size(); ++idx) {
        if (modal.frequencyHz(idx) > 1.0e-4) {
            ++nonRigidCount;
            if (nonRigidCount == requestedMode) {
                modeIdx = idx;
                break;
            }
        }
    }
    if (modeIdx < 0 || modeIdx >= modal.modeVectors.cols()) {
        QTextStream(stderr) << "Requested non-rigid mode not available.\n";
        return 5;
    }

    const double f1 = modal.frequencyHz(modeIdx);
    const double T1 = 1.0 / f1;
    const int dofNumber = modal.dofNumber;
    gt::math::Vector mode1 = modal.modeVectors.col(modeIdx);
    if (mode1.size() != dofNumber) {
        QTextStream(stderr) << "Mode vector DOF mismatch.\n";
        return 6;
    }

    // 初始位移 = epsilon * 归一化振型（小幅，便于与线性化模态频率对比）。
    const double modeInf = mode1.cwiseAbs().maxCoeff();
    if (!(modeInf > 0.0)) {
        QTextStream(stderr) << "Degenerate mode vector.\n";
        return 7;
    }
    double modelScale = 1.0;
    if (tables.nodeTable.rows() > 0 && tables.nodeTable.cols() >= 4) {
        const gt::math::Vector xs = tables.nodeTable.col(1);
        const gt::math::Vector ys = tables.nodeTable.col(2);
        const gt::math::Vector zs = tables.nodeTable.col(3);
        const double dx = xs.maxCoeff() - xs.minCoeff();
        const double dy = ys.maxCoeff() - ys.minCoeff();
        const double dz = zs.maxCoeff() - zs.minCoeff();
        modelScale = std::max(1.0e-6, std::sqrt(dx * dx + dy * dy + dz * dz));
    }
    const double epsilon = 1.0e-3 * modelScale;
    gt::analysis::DynamicAnalysisOptions options;
    options.integrator = gt::analysis::DynamicIntegrator::Newmark;
    options.newmarkGamma = 0.5;
    options.newmarkBeta = 0.25;
    options.massModel = modal.massModelUsed;
    options.timeStep = T1 / static_cast<double>(stepsPerPeriod);
    options.totalTime = T1 * static_cast<double>(periods);
    options.rayleighAlphaM = 0.0;
    options.rayleighBetaK = 0.0;
    options.maxNewtonIterations = 30;
    options.autoResidualTolerance = true;
    options.outputEveryNSteps = 1;
    options.initialCondition.rawDisplacement = (epsilon / modeInf) * mode1;

    QElapsedTimer timer;
    timer.start();
    const gt::analysis::DynamicAnalysisResult dyn =
        gt::analysis::DynamicAnalysisService::analyze(tables, equilibriumState, options);
    const qint64 dynamicMs = timer.elapsed();

    // 量测周期：在“振型投影” p(t)=mode1·(q(t)-q0) 的局部极大值间隔求平均。
    const gt::math::Vector q0 = equilibriumState.head(dofNumber);
    std::vector<double> times;
    std::vector<double> proj;
    times.reserve(dyn.steps.size());
    proj.reserve(dyn.steps.size());
    int maxNewton = 0;
    long long sumNewton = 0;
    int newtonSamples = 0;
    double maxResidual = 0.0;
    for (const gt::analysis::DynamicStepState& state : dyn.steps) {
        if (state.displacement.size() != dofNumber) {
            continue;
        }
        times.push_back(state.time);
        proj.push_back(mode1.dot(state.displacement - q0));
        maxNewton = std::max(maxNewton, state.newtonIterations);
        if (state.index > 0) {
            sumNewton += state.newtonIterations;
            ++newtonSamples;
            if (std::isfinite(state.residualNorm)) {
                maxResidual = std::max(maxResidual, state.residualNorm);
            }
        }
    }

    std::vector<double> peakTimes;
    for (std::size_t i = 1; i + 1 < proj.size(); ++i) {
        if (proj[i] > proj[i - 1] && proj[i] >= proj[i + 1] && proj[i] > 0.0) {
            // 抛物线插值精化极值时刻。
            const double y0 = proj[i - 1];
            const double y1 = proj[i];
            const double y2 = proj[i + 1];
            const double denom = (y0 - 2.0 * y1 + y2);
            double tPeak = times[i];
            if (std::abs(denom) > 1.0e-30) {
                const double shift = 0.5 * (y0 - y2) / denom;
                tPeak = times[i] + shift * (times[i] - times[i - 1]);
            }
            peakTimes.push_back(tPeak);
        }
    }
    double measuredPeriod = std::numeric_limits<double>::quiet_NaN();
    if (peakTimes.size() >= 2) {
        double sum = 0.0;
        for (std::size_t i = 1; i < peakTimes.size(); ++i) {
            sum += peakTimes[i] - peakTimes[i - 1];
        }
        measuredPeriod = sum / static_cast<double>(peakTimes.size() - 1);
    }
    const double periodError = std::isfinite(measuredPeriod) ? (measuredPeriod - T1) / T1 : NAN;

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(10);
    out << "project," << projectPath << "\n";
    out << "dof," << dyn.dofNumber << ",constraints," << dyn.constraintNumber
        << ",unknowns," << dyn.unknownNumber << "\n";
    out << "massModel," << dyn.massModelUsed << ",integrator," << dyn.integratorUsed << "\n";
    out << "modeIndex," << (modeIdx + 1) << ",modalFreqHz," << f1 << ",modalPeriodSec," << T1 << "\n";
    out << "timeStep," << options.timeStep << ",totalTime," << options.totalTime
        << ",totalSteps," << dyn.totalSteps << ",completedSteps," << dyn.completedSteps << "\n";
    out << "measuredPeriodSec," << measuredPeriod << ",periodRelError," << periodError
        << ",detectedPeaks," << static_cast<int>(peakTimes.size()) << "\n";
    out << "maxNewtonIters," << maxNewton << ",avgNewtonIters,"
        << (newtonSamples > 0 ? static_cast<double>(sumNewton) / newtonSamples : 0.0)
        << ",maxStepResidual," << maxResidual << "\n";
    out << "dynamicMs," << dynamicMs << ",completed," << (dyn.completed ? 1 : 0) << "\n";
    for (const QString& warning : dyn.warnings) {
        out << "warning," << warning << "\n";
    }
    // 通过判据：周期相对误差 < 2%。
    const bool pass = std::isfinite(periodError) && std::abs(periodError) < 0.02;
    out << "RESULT," << (pass ? "PASS" : "FAIL") << "\n";
    return pass ? 0 : 1;
}

// Verify the 100 Hz default output policy and the dialog's new-task-only dt linkage.
int diagnoseDynamicOutputDefault() {
    QTextStream out(stdout);
    struct OutputCase {
        double timeStep;
        int expectedStride;
    };
    const std::array<OutputCase, 6> cases{{
        {2.0e-2, 1},
        {1.0e-2, 1},
        {2.0e-3, 5},
        {1.0e-3, 10},
        {5.0e-4, 20},
        {1.0e-9, 10000000}
    }};

    bool pass = true;
    for (const OutputCase& item : cases) {
        const int stride = gt::analysis::defaultDynamicOutputEveryNSteps(item.timeStep);
        const double outputRate = 1.0 / (item.timeStep * static_cast<double>(stride));
        const bool ok = stride == item.expectedStride
                        && outputRate
                               <= gt::analysis::kDefaultDynamicMaxOutputFramesPerSecond
                                      * (1.0 + 1.0e-12);
        out << "formula,dt," << item.timeStep << ",stride," << stride
            << ",rate," << outputRate << "," << (ok ? "OK" : "FAIL") << "\n";
        pass = pass && ok;
    }

    const gt::analysis::DynamicAnalysisOptions defaults =
        gt::analysis::defaultDynamicAnalysisOptions();
    const bool factoryOk = defaults.outputEveryNSteps
                           == gt::analysis::defaultDynamicOutputEveryNSteps(defaults.timeStep);
    out << "factory,dt," << defaults.timeStep << ",stride," << defaults.outputEveryNSteps
        << "," << (factoryOk ? "OK" : "FAIL") << "\n";
    pass = pass && factoryOk;

    DynamicAnalysisTaskDialog dialog;
    gt::analysis::AnalysisTask newTask = gt::analysis::makeDynamicTask(1);
    dialog.setTask(newTask, true);
    QDoubleSpinBox* timeStepSpin =
        dialog.findChild<QDoubleSpinBox*>(QStringLiteral("dynamicTimeStepSpin"));
    bool newTaskLinkOk = timeStepSpin != nullptr;
    if (timeStepSpin != nullptr) {
        timeStepSpin->setValue(5.0e-4);
        newTaskLinkOk = dialog.resultTask().dynamicOptions.outputEveryNSteps == 20;
    }
    out << "new_task_dt_link," << (newTaskLinkOk ? "OK" : "FAIL") << "\n";
    pass = pass && newTaskLinkOk;

    gt::analysis::AnalysisTask existingTask = gt::analysis::makeDynamicTask(2);
    existingTask.dynamicOptions.timeStep = 1.0e-3;
    existingTask.dynamicOptions.outputEveryNSteps = 7;
    dialog.setTask(existingTask, false);
    timeStepSpin = dialog.findChild<QDoubleSpinBox*>(QStringLiteral("dynamicTimeStepSpin"));
    bool existingTaskPreserved = timeStepSpin != nullptr;
    if (timeStepSpin != nullptr) {
        timeStepSpin->setValue(2.0e-4);
        existingTaskPreserved = dialog.resultTask().dynamicOptions.outputEveryNSteps == 7;
    }
    out << "existing_task_preserved," << (existingTaskPreserved ? "OK" : "FAIL") << "\n";
    pass = pass && existingTaskPreserved;

    // 冲击弹窗必须同时保留荷载脉冲和速度冲击；两者是独立输入，不得互相清空。
    gt::analysis::AnalysisTask impactTask = gt::analysis::makeDynamicTask(3);
    impactTask.dynamicOptions.analysisType = QStringLiteral("impact");
    gt::analysis::DynamicLoadCase impactLoad;
    impactLoad.sourceLoadGroupIds = {7};
    impactLoad.timeFunction = gt::analysis::DynamicLoadTimeFunction::HalfSinePulse;
    impactLoad.duration = 0.05;
    impactTask.dynamicOptions.loadCases = {impactLoad};
    // 模拟曾由合并版写入冲击任务的断索字段；重新编辑后必须清除，避免两类任务串数据。
    impactTask.dynamicOptions.cableRuptures = {{41, 0.15}};
    impactTask.dynamicOptions.autoRuptureByStress = true;
    impactTask.dynamicOptions.ruptureStressThreshold = 1.2e9;
    dialog.setLoadGroupOptions({{7, QStringLiteral("诊断冲击荷载")}});
    dialog.setAvailableCableElements({{41, QStringLiteral("索单元 41")}});
    dialog.setVelocityImpactTargets({{11, QStringLiteral("节点 11")}});
    dialog.setTask(impactTask, false);
    dialog.addPickedVelocityNode(11);
    QTableWidget* velocityTable =
        dialog.findChild<QTableWidget*>(QStringLiteral("velocityImpactTable"));
    const std::array<double, 3> expectedVelocity{0.25, -0.5, 1.5};
    bool velocityEditorOk = velocityTable != nullptr && velocityTable->rowCount() == 1;
    bool compactVelocityEditorOk =
        velocityTable != nullptr
        && velocityTable->horizontalScrollBarPolicy() == Qt::ScrollBarAlwaysOff;
    if (velocityEditorOk) {
        for (int component = 0; component < 3; ++component) {
            auto* spin = qobject_cast<QDoubleSpinBox*>(
                velocityTable->cellWidget(0, component + 1));
            velocityEditorOk = velocityEditorOk && spin != nullptr;
            if (spin != nullptr) {
                compactVelocityEditorOk = compactVelocityEditorOk
                                          && spin->decimals() <= 4
                                          && spin->maximumWidth() <= 72;
                spin->setValue(expectedVelocity[static_cast<std::size_t>(component)]);
            }
        }
        auto* timeSpin =
            qobject_cast<QDoubleSpinBox*>(velocityTable->cellWidget(0, 4));
        velocityEditorOk = velocityEditorOk && timeSpin != nullptr;
        if (timeSpin != nullptr) {
            timeSpin->setValue(0.2);
        }
    }
    const gt::analysis::AnalysisTask combinedImpactTask = dialog.resultTask();
    double recoveredVelocityError = std::numeric_limits<double>::infinity();
    if (combinedImpactTask.dynamicOptions.velocityImpacts.size() == 1) {
        const auto& impact = combinedImpactTask.dynamicOptions.velocityImpacts.front();
        recoveredVelocityError = 0.0;
        for (int component = 0; component < 3; ++component) {
            recoveredVelocityError =
                std::max(recoveredVelocityError,
                         std::abs(impact.speed
                                      * impact.direction[static_cast<std::size_t>(component)]
                                  - expectedVelocity[static_cast<std::size_t>(component)]));
        }
    }
    const bool impactOverlayOk =
        velocityEditorOk && combinedImpactTask.dynamicOptions.loadCases.size() == 1
        && combinedImpactTask.dynamicOptions.loadCases.front().sourceLoadGroupIds
               == std::vector<int>{7}
        && combinedImpactTask.dynamicOptions.velocityImpacts.size() == 1
        && combinedImpactTask.dynamicOptions.velocityImpacts.front().targetKind
               == gt::analysis::DynamicVelocityTargetKind::Node
        && combinedImpactTask.dynamicOptions.velocityImpacts.front().targetId == 11
        && recoveredVelocityError < 1.0e-12
        && std::abs(combinedImpactTask.dynamicOptions.velocityImpacts.front().applicationTime
                    - 0.2)
               < 1.0e-12;
    const bool impactRuptureIsolationOk =
        combinedImpactTask.dynamicOptions.cableRuptures.empty()
        && !combinedImpactTask.dynamicOptions.autoRuptureByStress
        && combinedImpactTask.dynamicOptions.ruptureStressThreshold == 0.0;
    out << "impact_load_velocity_overlay," << (impactOverlayOk ? "OK" : "FAIL") << "\n";
    out << "compact_velocity_editor," << (compactVelocityEditorOk ? "OK" : "FAIL") << "\n";
    out << "impact_excludes_rupture," << (impactRuptureIsolationOk ? "OK" : "FAIL") << "\n";
    pass = pass && impactOverlayOk && compactVelocityEditorOk && impactRuptureIsolationOk;

    gt::analysis::AnalysisTask ruptureTask = gt::analysis::makeDynamicTask(4);
    ruptureTask.dynamicOptions.analysisType = QStringLiteral("cable_rupture");
    ruptureTask.dynamicOptions.cableRuptures = {{41, 0.15}};
    ruptureTask.dynamicOptions.autoRuptureByStress = true;
    ruptureTask.dynamicOptions.ruptureStressThreshold = 1.2e9;
    dialog.setTask(ruptureTask, false);
    const gt::analysis::AnalysisTask rebuiltRuptureTask = dialog.resultTask();
    const bool standaloneRuptureOk =
        rebuiltRuptureTask.dynamicOptions.analysisType == QStringLiteral("cable_rupture")
        && rebuiltRuptureTask.dynamicOptions.cableRuptures.size() == 1
        && rebuiltRuptureTask.dynamicOptions.cableRuptures.front().elementId == 41
        && std::abs(rebuiltRuptureTask.dynamicOptions.cableRuptures.front().ruptureTime - 0.15)
               < 1.0e-12
        && rebuiltRuptureTask.dynamicOptions.autoRuptureByStress
        && std::abs(rebuiltRuptureTask.dynamicOptions.ruptureStressThreshold - 1.2e9) < 1.0e-3;
    out << "standalone_rupture_preserved," << (standaloneRuptureOk ? "OK" : "FAIL") << "\n";
    pass = pass && standaloneRuptureOk;

    QTemporaryDir roundTripDir;
    gt::io::ProjectWorkspace savedWorkspace;
    gt::analysis::AnalysisTask persistedImpactTask = combinedImpactTask;
    persistedImpactTask.dynamicOptions.velocityImpacts.front().targetKind =
        gt::analysis::DynamicVelocityTargetKind::Node;
    persistedImpactTask.dynamicOptions.velocityImpacts.front().targetId = 22;
    persistedImpactTask.dynamicOptions.velocityImpacts.front().applicationTime = 0.25;
    persistedImpactTask.dynamicOptions.resolvedVelocityImpulses = {
        {31, {7.0, 8.0, 9.0}, 0.25}};
    persistedImpactTask.dynamicOptions.initialCondition.nodalVelocities =
        {{31.0, 1.0, 2.0, 3.0}};
    persistedImpactTask.dynamicOptions.initialCondition.nodalDisplacements =
        {{31.0, 0.1, 0.2, 0.3}};
    persistedImpactTask.dynamicOptions.initialCondition.rawVelocity =
        gt::math::Vector::LinSpaced(3, 4.0, 6.0);
    persistedImpactTask.dynamicOptions.initialCondition.rawDisplacement =
        gt::math::Vector::LinSpaced(3, 0.4, 0.6);
    savedWorkspace.analysisTaskState.tasks = {persistedImpactTask};
    gt::io::ProjectWorkspace loadedWorkspace;
    QString persistenceError;
    const QString roundTripPath = roundTripDir.filePath(QStringLiteral("velocity-impact.cgcs"));
    const bool saved = roundTripDir.isValid()
                       && gt::io::ProjectFileService::saveProjectWorkspace(
                           roundTripPath, savedWorkspace, &persistenceError);
    const bool loaded = saved
                        && gt::io::ProjectFileService::loadProjectWorkspace(
                            roundTripPath, loadedWorkspace, &persistenceError);
    bool persistenceOk = loaded && loadedWorkspace.analysisTaskState.tasks.size() == 1;
    if (persistenceOk) {
        const auto& loadedOptions =
            loadedWorkspace.analysisTaskState.tasks.front().dynamicOptions;
        persistenceOk = loadedOptions.velocityImpacts.size() == 1
                        && loadedOptions.velocityImpacts.front().targetKind
                               == gt::analysis::DynamicVelocityTargetKind::Node
                        && loadedOptions.velocityImpacts.front().targetId == 22
                        && std::abs(loadedOptions.velocityImpacts.front().applicationTime - 0.25)
                               < 1.0e-12
                        && loadedOptions.resolvedVelocityImpulses.empty()
                        && loadedOptions.initialCondition.nodalVelocities
                               == std::vector<std::array<double, 4>>{{31.0, 1.0, 2.0, 3.0}}
                        && loadedOptions.initialCondition.nodalDisplacements
                               == std::vector<std::array<double, 4>>{{31.0, 0.1, 0.2, 0.3}}
                        && loadedOptions.initialCondition.rawVelocity.size() == 3
                         && loadedOptions.initialCondition.rawDisplacement.size() == 3
                         && std::abs(loadedOptions.initialCondition.rawVelocity(2) - 6.0)
                                < 1.0e-12
                         && std::abs(loadedOptions.initialCondition.rawDisplacement(0) - 0.4)
                                < 1.0e-12
                         && loadedOptions.cableRuptures.empty()
                         && !loadedOptions.autoRuptureByStress
                         && loadedOptions.ruptureStressThreshold == 0.0;
    }
    out << "impact_project_roundtrip," << (persistenceOk ? "OK" : "FAIL");
    if (!persistenceError.isEmpty()) {
        out << "," << persistenceError;
    }
    out << "\n";
    pass = pass && persistenceOk;

    // 求解器时序：t=0 事件并入初始速度；非网格时刻事件在第一个到达其时刻的
    // 收敛帧施加，绝不能提前到上一帧。无力单质点随后应保持匀速运动。
    const auto makeImpulseTables = [](double massValue) {
        gt::analysis::SolverTables tables;
        tables.nodeTable = gt::math::Matrix::Zero(1, 4);
        gt::analysis::BodyRecord body;
        body.nodeId = 1;
        body.solverType = 4;
        body.baseIndex = 0;
        body.ownedSubnodeIds = {1};
        body.activeSubnodeIds = {1};
        body.solverNodeIds = {1};
        body.initialOwnedCoords = {gt::math::Vector3::Zero()};
        body.initialActiveCoords = {gt::math::Vector3::Zero()};
        body.mass = massValue;
        tables.bodyRecords.push_back(body);
        tables.subnodeIdToSolverId[1] = 1;
        tables.solverNodeToSubnodeId = {1};
        tables.referencedSubnodeIds = {1};
        tables.loadTable = gt::math::Matrix::Zero(0, 4);
        return tables;
    };

    bool scheduledImpulseOk = false;
    try {
        const gt::analysis::SolverTables tables = makeImpulseTables(2.0);
        gt::analysis::DynamicAnalysisOptions impulseOptions;
        impulseOptions.analysisType = QStringLiteral("impact");
        impulseOptions.totalTime = 0.04;
        impulseOptions.timeStep = 0.01;
        impulseOptions.massModel = QStringLiteral("lumped");
        impulseOptions.outputEveryNSteps = 1;
        impulseOptions.resolvedVelocityImpulses = {
            {1, {0.0, 1.0, 0.0}, 0.0},
            {1, {2.0, 0.0, 0.0}, 0.015}};
        const gt::analysis::DynamicAnalysisResult impulseResult =
            gt::analysis::DynamicAnalysisService::analyze(
                tables, gt::math::Vector::Zero(3), impulseOptions);
        const auto stepAt = [&](double targetTime)
            -> const gt::analysis::DynamicStepState* {
            for (const gt::analysis::DynamicStepState& step : impulseResult.steps) {
                if (std::abs(step.time - targetTime) <= 1.0e-12) {
                    return &step;
                }
            }
            return nullptr;
        };
        const gt::analysis::DynamicStepState* initial = stepAt(0.0);
        const gt::analysis::DynamicStepState* before = stepAt(0.01);
        const gt::analysis::DynamicStepState* event = stepAt(0.02);
        const gt::analysis::DynamicStepState* final = stepAt(0.04);
        scheduledImpulseOk = impulseResult.completed && initial != nullptr && before != nullptr
                             && event != nullptr && final != nullptr
                             && std::abs(initial->velocity(1) - 1.0) < 1.0e-10
                             && std::abs(before->velocity(0)) < 1.0e-10
                             && std::abs(before->velocity(1) - 1.0) < 1.0e-10
                             && std::abs(event->velocity(0) - 2.0) < 1.0e-10
                             && std::abs(event->velocity(1) - 1.0) < 1.0e-10
                             && std::abs(event->displacement(0)) < 1.0e-10
                             && std::abs(final->displacement(0) - 0.04) < 1.0e-8
                             && std::abs(final->displacement(1) - 0.04) < 1.0e-8;
        if (!scheduledImpulseOk) {
            for (const QString& warning : impulseResult.warnings) {
                out << "scheduled_impulse_warning," << warning << "\n";
            }
        }
    } catch (const std::exception& ex) {
        out << "scheduled_impulse_exception," << ex.what() << "\n";
    }
    out << "scheduled_velocity_impulse," << (scheduledImpulseOk ? "OK" : "FAIL") << "\n";
    pass = pass && scheduledImpulseOk;

    bool constrainedImpulseAllowed = false;
    try {
        gt::analysis::SolverTables tables = makeImpulseTables(2.0);
        tables.constraintTable = gt::math::Matrix::Zero(1, 5);
        tables.constraintTable(0, 0) = 1.0;
        tables.constraintTable(0, 1) = 1.0;
        tables.constraintTable(0, 2) = 1.0;
        tables.constraintTable(0, 3) = 1.0;
        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = 0.01;
        options.timeStep = 0.01;
        options.massModel = QStringLiteral("lumped");
        options.resolvedVelocityImpulses = {{1, {1.0, 0.0, 0.0}, 0.0}};
        const gt::analysis::DynamicAnalysisResult constrainedResult =
            gt::analysis::DynamicAnalysisService::analyze(
                tables, gt::math::Vector::Zero(4), options);
        constrainedImpulseAllowed = !constrainedResult.steps.empty()
                                    && constrainedResult.steps.front().velocity.size() >= 1
                                    && std::abs(constrainedResult.steps.front().velocity(0) - 1.0)
                                           < 1.0e-10;
    } catch (const std::exception&) {
        constrainedImpulseAllowed = false;
    }
    out << "constrained_velocity_impulse_allowed,"
        << (constrainedImpulseAllowed ? "OK" : "FAIL") << "\n";
    pass = pass && constrainedImpulseAllowed;

    bool zeroMassImpulseRejected = false;
    try {
        const gt::analysis::SolverTables tables = makeImpulseTables(0.0);
        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = 0.01;
        options.timeStep = 0.01;
        options.massModel = QStringLiteral("lumped");
        options.resolvedVelocityImpulses = {{1, {1.0, 0.0, 0.0}, 0.0}};
        (void)gt::analysis::DynamicAnalysisService::analyze(
            tables, gt::math::Vector::Zero(3), options);
    } catch (const std::exception& ex) {
        zeroMassImpulseRejected =
            QString::fromUtf8(ex.what()).contains(QStringLiteral("没有有效质量"));
    }
    out << "zero_mass_velocity_impulse_rejected,"
        << (zeroMassImpulseRejected ? "OK" : "FAIL") << "\n";
    pass = pass && zeroMassImpulseRejected;

    out << "RESULT," << (pass ? "PASS" : "FAIL") << "\n";
    return pass ? 0 : 1;
}

// 动力地面摩擦自检：单质点在水平地面上的三个解析解对比（程序化建表，无需工程文件）。
// ① 滑块减速：v0x=1 m/s → 减速度 μg、滑距 v²/(2μg)；
// ② 静摩擦保持：水平力 P=0.5μmg → 位移仅为正则化蠕滑量级（不发生宏观滑动）；
// ③ 超静摩擦滑动：P=1.5μmg → 加速度 (P−μmg)/m。
// 用法：cgcs --diagnose-contact-friction [mu=0.3] [dt=1e-3]
int diagnoseContactElementBatchSelection() {
    gt::model::Element line;
    line.id = 1;
    line.name = QStringLiteral("line");
    line.family = QStringLiteral("line");
    line.role = QStringLiteral("Cable");
    line.stiffness = 100.0;

    gt::model::Element membrane;
    membrane.id = 2;
    membrane.name = QStringLiteral("membrane");
    membrane.family = QStringLiteral("membrane");
    membrane.role = QStringLiteral("Membrane");
    membrane.stiffness = 200.0;

    gt::model::Element contact;
    contact.id = 3;
    contact.name = QStringLiteral("contact");
    contact.family = QStringLiteral("contact");
    contact.role = QStringLiteral("Contact");
    contact.stiffness = 300.0;
    contact.contactDistance = 0.05;
    contact.contactActivationDistance = 0.02;
    contact.contactSmoothWidth = 0.001;
    contact.contactDampingRatio = 0.1;

    gt::model::GuiModel model;
    model.replaceData({}, {line, membrane, contact}, {}, {}, {}, {}, {});

    QTextStream out(stdout);
    bool pass = true;
    const gt::model::ElementFamilyIdPartition partition =
        gt::model::partitionElementIdsByFamily(model, {1, 2, 3, 999});
    const bool partitionOk = partition.lineElementIds == std::vector<int>{1}
                             && partition.membraneElementIds == std::vector<int>{2}
                             && partition.contactElementIds == std::vector<int>{3}
                             && partition.missingElementIds == std::vector<int>{999};
    out << "element_family_partition," << (partitionOk ? "OK" : "FAIL") << "\n";
    pass = pass && partitionOk;

    gt::model::LineElementBatchUpdate lineUpdate;
    lineUpdate.overwriteStiffness = true;
    lineUpdate.stiffness = 450.0;
    int failedCount = 0;
    const int updatedLines = model.updateLineElementsBatch({1, 3}, lineUpdate, &failedCount);
    const gt::model::Element* contactAfterLineBatch = model.findElement(3);
    const bool lineGuardOk = updatedLines == 1 && failedCount == 1
                             && contactAfterLineBatch != nullptr
                             && gt::model::isContactElement(*contactAfterLineBatch)
                             && std::abs(contactAfterLineBatch->stiffness - 300.0) < 1.0e-12;
    out << "line_batch_rejects_contact," << (lineGuardOk ? "OK" : "FAIL") << "\n";
    pass = pass && lineGuardOk;

    gt::model::ContactElementBatchUpdate contactUpdate;
    contactUpdate.overwriteMode = true;
    contactUpdate.overwriteStiffness = true;
    contactUpdate.overwriteDampingRatio = true;
    contactUpdate.contactMode = QStringLiteral("adhesion");
    contactUpdate.stiffness = 800.0;
    contactUpdate.contactDampingRatio = 0.35;
    failedCount = 0;
    const int updatedContacts =
        model.updateContactElementsBatch({3, 1}, contactUpdate, &failedCount);
    const gt::model::Element* updatedContact = model.findElement(3);
    const bool contactBatchOk = updatedContacts == 1 && failedCount == 1
                                && updatedContact != nullptr
                                && gt::model::isContactElement(*updatedContact)
                                && updatedContact->contactMode == QStringLiteral("adhesion")
                                && std::abs(updatedContact->stiffness - 800.0) < 1.0e-12
                                && std::abs(updatedContact->contactDampingRatio - 0.35) < 1.0e-12;
    out << "contact_batch_updates_contacts_only,"
        << (contactBatchOk ? "OK" : "FAIL") << "\n";
    pass = pass && contactBatchOk;

    const bool lineEditApisRejectContact =
        !model.updateElement(3, 1, QStringLiteral("Cable"), 900.0, 1.0, 0.0, 0.0)
        && !model.updateElementMaterial(3, 2.06e11, 1.0e-4, 7850.0)
        && !model.updateElementFriction(3, true, {});
    const gt::model::Element* contactAfterLineEdits = model.findElement(3);
    const bool contactStillIntact = lineEditApisRejectContact
                                    && contactAfterLineEdits != nullptr
                                    && gt::model::isContactElement(*contactAfterLineEdits)
                                    && std::abs(contactAfterLineEdits->stiffness - 800.0) < 1.0e-12;
    out << "all_line_edit_apis_reject_contact,"
        << (contactStillIntact ? "OK" : "FAIL") << "\n";
    pass = pass && contactStillIntact;

    out << "RESULT," << (pass ? "PASS" : "FAIL") << "\n";
    return pass ? 0 : 1;
}

int diagnoseContactFriction(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    const double mu = positionalArgs.size() >= 3 && positionalArgs.at(2).toDouble() > 0.0
                          ? positionalArgs.at(2).toDouble()
                          : 0.3;
    const double dt = positionalArgs.size() >= 4 && positionalArgs.at(3).toDouble() > 0.0
                          ? positionalArgs.at(3).toDouble()
                          : 1.0e-3;

    const double massValue = 10.0;
    const double gravity = 9.81;
    const double contactStiffness = 1.0e6;
    const double smoothWidth = 1.0e-6;
    const double weight = massValue * gravity;
    const double restPenetration = weight / contactStiffness;
    const double regVelocity = 1.0e-4;

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(10);
    out << "mu," << mu << ",dt," << dt << ",mass," << massValue << ",contactK,"
        << contactStiffness << ",regVelocity," << regVelocity << "\n";

    // 程序化建表：一个 3-dof 单节点(solverType 4)质点，静置于地面（初始压入=重量/接触刚度），
    // 自重进 loadTable、接触进 groundContactTable，无任何单元。
    const auto makeTables = [&]() {
        gt::analysis::SolverTables tables;
        tables.nodeTable = gt::math::Matrix::Zero(1, 4);
        tables.nodeTable(0, 2) = -restPenetration;
        gt::analysis::BodyRecord record;
        record.nodeId = 1;
        record.solverType = 4;
        record.baseIndex = 0;
        record.ownedSubnodeIds = {1};
        record.activeSubnodeIds = {1};
        record.solverNodeIds = {1};
        record.initialOwnedCoords = {gt::math::Vector3(0.0, 0.0, -restPenetration)};
        record.initialActiveCoords = {gt::math::Vector3(0.0, 0.0, -restPenetration)};
        record.mass = massValue;
        tables.bodyRecords.push_back(record);
        tables.subnodeIdToSolverId[1] = 1;
        tables.solverNodeToSubnodeId = {1};
        tables.referencedSubnodeIds = {1};
        tables.loadTable = gt::math::Matrix::Zero(1, 4);
        tables.loadTable(0, 0) = 1.0;
        tables.loadTable(0, 3) = -weight;
        tables.groundContactTable = gt::math::Matrix::Zero(1, 6);
        tables.groundContactTable(0, 0) = 1.0;
        tables.groundContactTable(0, 2) = 0.0;
        tables.groundContactTable(0, 3) = contactStiffness;
        tables.groundContactTable(0, 4) = 0.0;
        tables.groundContactTable(0, 5) = smoothWidth;
        return tables;
    };

    const auto runCase = [&](double initialVx, double horizontalForce, double totalTime,
                             gt::analysis::DynamicAnalysisResult* resultOut) -> bool {
        const gt::analysis::SolverTables tables = makeTables();
        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = totalTime;
        options.timeStep = dt;
        options.massModel = QStringLiteral("lumped");
        options.dampingRatio = 0.0;
        options.frictionMu = mu;
        options.frictionRegularizationVelocity = regVelocity;
        options.outputEveryNSteps = 1;
        options.storeDeformedNodeTables = false;
        if (initialVx != 0.0) {
            gt::math::Vector rawVelocity = gt::math::Vector::Zero(3);
            rawVelocity(0) = initialVx;
            options.initialCondition.rawVelocity = rawVelocity;
        }
        if (horizontalForce != 0.0) {
            gt::analysis::DynamicLoadCase loadCase;
            loadCase.name = QStringLiteral("push");
            loadCase.timeFunction = gt::analysis::DynamicLoadTimeFunction::Constant;
            loadCase.amplitude = 1.0;
            loadCase.nodalForces.push_back(
                std::array<double, 4>{1.0, horizontalForce, 0.0, 0.0});
            options.loadCases.push_back(loadCase);
        }
        gt::math::Vector state = gt::math::Vector::Zero(3);
        state(2) = -restPenetration;
        *resultOut = gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
        for (const QString& warning : resultOut->warnings) {
            out << "warning," << warning << "\n";
        }
        return resultOut->completed && !resultOut->steps.empty();
    };

    bool pass = true;

    // ① 滑块减速：解析滑距 v²/(2μg)，末速 ≈ 0。
    {
        gt::analysis::DynamicAnalysisResult result;
        const double v0 = 1.0;
        if (!runCase(v0, 0.0, 0.6, &result)) {
            out << "case1,run_failed\n";
            pass = false;
        } else {
            const double x0 = result.steps.front().displacement(0);
            const double xEnd = result.steps.back().displacement(0);
            const double vEnd = result.steps.back().velocity(0);
            const double slideDistance = xEnd - x0;
            const double analytic = v0 * v0 / (2.0 * mu * gravity);
            const double relError = std::abs(slideDistance - analytic) / analytic;
            const bool ok = relError < 0.03 && std::abs(vEnd) < 0.02;
            out << "case1_slide,dist," << slideDistance << ",analytic," << analytic
                << ",relError," << relError << ",vEnd," << vEnd << ","
                << (ok ? "OK" : "FAIL") << "\n";
            pass = pass && ok;
        }
    }

    // ② 静摩擦保持：P=0.5μmg，位移应仅为蠕滑量级（v_creep·T），远小于宏观滑动。
    {
        gt::analysis::DynamicAnalysisResult result;
        const double push = 0.5 * mu * weight;
        const double totalTime = 2.0;
        if (!runCase(0.0, push, totalTime, &result)) {
            out << "case2,run_failed\n";
            pass = false;
        } else {
            const double x0 = result.steps.front().displacement(0);
            const double xEnd = result.steps.back().displacement(0);
            const double drift = xEnd - x0;
            const double ratio = 0.5;
            const double creepVelocity =
                regVelocity * ratio / std::sqrt(1.0 - ratio * ratio);
            const double creepBound = 5.0 * creepVelocity * totalTime + 1.0e-6;
            const bool ok = drift > 0.0 && drift < creepBound;
            out << "case2_stick,drift," << drift << ",creepBound," << creepBound << ","
                << (ok ? "OK" : "FAIL") << "\n";
            pass = pass && ok;
        }
    }

    // ③ 超静摩擦滑动：P=1.5μmg → a=(P−μmg)/m，末速 ≈ a·T。
    {
        gt::analysis::DynamicAnalysisResult result;
        const double push = 1.5 * mu * weight;
        const double totalTime = 1.0;
        if (!runCase(0.0, push, totalTime, &result)) {
            out << "case3,run_failed\n";
            pass = false;
        } else {
            const double vEnd = result.steps.back().velocity(0);
            const double analyticAccel = (push - mu * weight) / massValue;
            const double relError =
                std::abs(vEnd - analyticAccel * totalTime) / (analyticAccel * totalTime);
            const bool ok = relError < 0.03;
            out << "case3_slip,vEnd," << vEnd << ",analyticV," << analyticAccel * totalTime
                << ",relError," << relError << "," << (ok ? "OK" : "FAIL") << "\n";
            pass = pass && ok;
        }
    }

    out << "RESULT," << (pass ? "PASS" : "FAIL") << "\n";
    return pass ? 0 : 1;
}

// 点对点球面接触单元自检：程序化建表，两个解析解对比（无需工程文件）。
// ① 重力压合：质点 A 静置地面，质点 B 悬在 A 上方由接触对承托，
//    平衡间距 = d_c − m_B·g/k_c（光滑宽度 w ≪ 穿透量时成立），从偏移初值阻尼衰减收敛；
// ② 穿透弹开：无重力下两自由质点初始间距 < d_c，应沿连线弹开到间距 ≥ d_c，
//    横向位移保持为零（力方向 = 连心线）、对称质量下质心不漂移。
// 用法：cgcs --diagnose-support-drive
// 位移加载自检：把支座的指定平动自由度沿给定方向逐步推进，校验
// ①每一步驱动支座确实落在 基准坐标 + 方向*位移 上（这是该功能的核心契约）；
// ②模型里未固定的自由度也能被临时固定住；
// ③覆盖已固定自由度时不会因约束重复导致 KKT 秩亏（能正常收敛）；
// ④响应曲线随位移单调变化。
int diagnoseSupportDrive(const QStringList& args) {
    Q_UNUSED(args);
    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(6);

    bool pass = true;
    const double axialRigidity = 1.0e6;   // EA
    const double spanLength = 2.0;        // 初始跨度（几何长度）
    // 索原长略小于跨度，基准态带预张力。真实模型都是找形后的有预应力状态；
    // 零预应力起步会让雅可比行缩放在退化构型上标定，属于人造病态工况。
    const double cableRestLength = 1.99;
    // 支座自由度是靠拉格朗日约束满足的，精度受求解残差限制；把容差收紧再校验运动学，
    // 否则量到的只是 LM 的停机容差，而不是这个功能本身对不对。
    const double kinematicTolerance = 1.0e-9;
    const double forceRelativeTolerance = 1.0e-6;

    // 场景：左支座 — 自由中节点 — 右支座，两段索串联，右支座沿 +X 被拉伸。
    // 中间留自由节点，模型才有真正待解自由度（全约束模型是人造病态工况）。
    // 右支座分两种：固定 X/Y/Z 与只固定 X，覆盖“覆盖已固定自由度”和“临时固定自由度”两条路径。
    const auto buildCase = [&](bool fixYZ, gt::analysis::DrivenSupportDriveRange* rangeOut) {
        gt::model::GuiModel model;
        const auto addPoint = [&model](const QString& name, const QVector3D& coord) {
            const int nodeId = model.addSingleNode(name, coord);
            const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
            return node != nullptr && !node->subnodes.empty() ? node->subnodes.front().id : 0;
        };
        const int left = addPoint(QStringLiteral("left"), QVector3D(0.0f, 0.0f, 0.0f));
        const int mid = addPoint(QStringLiteral("mid"),
                                 QVector3D(static_cast<float>(0.5 * spanLength), 0.0f, 0.0f));
        const int right = addPoint(QStringLiteral("right"),
                                   QVector3D(static_cast<float>(spanLength), 0.0f, 0.0f));
        QString buildError;
        model.addElement(QStringLiteral("cable-left"),
                         left,
                         mid,
                         1,
                         QStringLiteral("Cable"),
                         axialRigidity,
                         0.5 * cableRestLength,
                         0.0,
                         0.0,
                         &buildError);
        model.addElement(QStringLiteral("cable-right"),
                         mid,
                         right,
                         1,
                         QStringLiteral("Cable"),
                         axialRigidity,
                         0.5 * cableRestLength,
                         0.0,
                         0.0,
                         &buildError);
        model.addSupportConstraint(QStringLiteral("fixed-left"),
                                   left,
                                   {true, true, true},
                                   QVector3D(0.0f, 0.0f, 0.0f));
        const int drivenSupportId =
            model.addSupportConstraint(QStringLiteral("driven-right"),
                                       right,
                                       {true, fixYZ, fixYZ},
                                       QVector3D(static_cast<float>(spanLength), 0.0f, 0.0f));
        if (rangeOut != nullptr) {
            rangeOut->constraintId = drivenSupportId;
            rangeOut->displacement = gt::math::Vector3(0.02, 0.0, 0.0);
            rangeOut->startStep = 1;
            rangeOut->endStep = 5;
        }
        return std::make_pair(model, right);
    };

    for (int caseIndex = 0; caseIndex < 2; ++caseIndex) {
        const bool fixYZ = caseIndex == 0;
        gt::analysis::DrivenSupportDriveRange range;
        auto built = buildCase(fixYZ, &range);
        gt::model::GuiModel model = built.first;
        const int drivenSubnodeId = built.second;

        gt::analysis::DrivenSimulationOptions options;
        options.driverMode = QStringLiteral("support");
        options.drivenSupportRanges = {range};
        options.stepCount = 5;
        options.useCasadi = true;
        options.maxIterations = 2000;
        options.autoResidualTolerance = false;
        options.residualTolerance = 1.0e-10;
        options.stepTolerance = 1.0e-12;

        // 抓所有步（含因 exitFlag<=0 被 result.steps 丢掉的），用来诊断丢步原因。
        std::vector<std::tuple<int, int, double, QString>> observedSteps;
        options.stepResultCallback =
            [&observedSteps](const gt::analysis::DrivenSimulationStepResult& step) {
                const double l2 = step.formFindingResult.residual.size() > 0
                                      ? step.formFindingResult.residual.norm()
                                      : 0.0;
                observedSteps.emplace_back(step.index,
                                           step.exitFlag,
                                           l2,
                                           QStringLiteral("iters=%1 alg=%2 unknowns=%3 linf=%4")
                                               .arg(step.formFindingResult.output.iterations)
                                               .arg(step.formFindingResult.output.algorithm)
                                               .arg(step.formFindingResult.residual.size())
                                               .arg(step.formFindingResult.residual.size() > 0
                                                        ? step.formFindingResult.residual.cwiseAbs().maxCoeff()
                                                        : 0.0));
            };

        gt::analysis::DrivenSimulationResult result;
        try {
            result = gt::analysis::DrivenSimulationService::run(model,
                                                                gt::analysis::FormFindingResult(),
                                                                options);
        } catch (const std::exception& ex) {
            out << "case" << caseIndex << " EXCEPTION " << gt::util::decodeExceptionText(ex.what()) << "\n";
            pass = false;
            continue;
        }

        out << "case" << caseIndex << " (" << (fixYZ ? "support fixes X/Y/Z" : "support fixes X only")
            << ") steps=" << result.steps.size() << " xLabel=" << result.responseXAxisLabel << "\n";
        for (const auto& observed : observedSteps) {
            out << "  [all] step" << std::get<0>(observed)
                << " exitFlag=" << std::get<1>(observed)
                << " residual=" << std::get<2>(observed)
                << " msg=" << std::get<3>(observed) << "\n";
        }
        // 位移加载不得新增约束：只固定 X 的支座被驱动时 Y/Z 必须仍然自由。
        // 左支座固定 X/Y/Z 贡献 3 条；右支座 case0 贡献 3 条、case1 只贡献 1 条。
        const int expectedConstraintCount = fixYZ ? 6 : 4;
        if (!result.steps.empty()) {
            const int actualConstraintCount = result.steps.front().formFindingResult.constraintNumber;
            out << "  constraints=" << actualConstraintCount
                << " expected=" << expectedConstraintCount << "\n";
            if (actualConstraintCount != expectedConstraintCount) {
                out << "    FAIL support drive changed the restraint pattern (unfixed dofs must stay free)\n";
                pass = false;
            }
        }
        if (result.steps.empty()) {
            out << "  FAIL no steps produced\n";
            pass = false;
            continue;
        }
        // result.steps 只收录 exitFlag>0 的步，丢步会让响应曲线缺一段却不报错，显式查出来。
        if (static_cast<int>(result.steps.size()) != options.stepCount) {
            out << "  FAIL expected " << options.stepCount << " steps but got "
                << result.steps.size() << " (a step was dropped for exitFlag<=0)\n";
            pass = false;
        }

        double previousForce = 0.0;
        bool monotonic = true;
        for (std::size_t idx = 0; idx < result.steps.size(); ++idx) {
            const gt::analysis::DrivenSimulationStepResult& step = result.steps[idx];
            const double expectedX = spanLength + step.targetDelta;
            const auto coordIt = step.formFindingResult.solvedSubnodeCoords.find(drivenSubnodeId);
            if (coordIt == step.formFindingResult.solvedSubnodeCoords.end()) {
                out << "  step" << step.index << " FAIL driven subnode missing from solution\n";
                pass = false;
                continue;
            }
            const gt::math::Vector3& coord = coordIt->second;
            const double kinematicError = std::abs(coord.x() - expectedX);
            const double force = step.formFindingResult.elementForces.empty()
                                     ? std::numeric_limits<double>::quiet_NaN()
                                     : step.formFindingResult.elementForces.front();
            out << "  step" << step.index
                << " u=" << step.targetDelta
                << " x=" << coord.x()
                << " expected=" << expectedX
                << " kinErr=" << kinematicError
                << " N=" << force
                << " success=" << (step.success ? 1 : 0)
                << " residual=" << step.residualNorm << "\n";
            if (!(kinematicError <= kinematicTolerance)) {
                out << "    FAIL driven dof did not reach the prescribed coordinate\n";
                pass = false;
            }
            if (!step.success) {
                out << "    FAIL step did not converge (check for duplicate support constraints)\n";
                pass = false;
            }
            // 解析解：两段等长索串联，对称下各段几何长 (跨度+位移)/2、原长 L0/2，
            // 应变相同，故 N = EA * ((跨度+位移) - L0) / L0，与单段同式。
            const double expectedForce =
                axialRigidity * (spanLength + step.targetDelta - cableRestLength) / cableRestLength;
            if (std::isfinite(force) && expectedForce > 1.0) {
                const double forceError = std::abs(force - expectedForce) / expectedForce;
                if (forceError > forceRelativeTolerance) {
                    out << "    FAIL cable force " << force << " != analytic " << expectedForce
                        << " (relErr " << forceError << ")\n";
                    pass = false;
                }
            }
            if (idx > 0 && std::isfinite(force) && force < previousForce - 1.0e-6) {
                monotonic = false;
            }
            previousForce = force;
        }
        if (!monotonic) {
            out << "  FAIL cable force is not monotonic under increasing stretch\n";
            pass = false;
        }
    }

    // 零位移用例：位移允许为 0，语义是“把选中的自由度按基准坐标钉住不动”。
    // 这里驱动一个模型里只固定了 X 的支座，勾上 X/Y/Z 而位移为 0，
    // 结果应当是三个自由度都停在基准坐标、且能正常求解（不能被当无效项丢掉）。
    {
        gt::analysis::DrivenSupportDriveRange holdRange;
        auto built = buildCase(false, &holdRange);
        gt::model::GuiModel model = built.first;
        const int drivenSubnodeId = built.second;
        holdRange.displacement = gt::math::Vector3::Zero();

        gt::analysis::DrivenSimulationOptions options;
        options.driverMode = QStringLiteral("support");
        options.drivenSupportRanges = {holdRange};
        options.stepCount = 3;
        options.useCasadi = true;
        options.maxIterations = 2000;
        options.autoResidualTolerance = false;
        options.residualTolerance = 1.0e-10;
        options.stepTolerance = 1.0e-12;

        gt::analysis::DrivenSimulationResult holdResult;
        try {
            holdResult = gt::analysis::DrivenSimulationService::run(model,
                                                                    gt::analysis::FormFindingResult(),
                                                                    options);
        } catch (const std::exception& ex) {
            out << "zero-displacement case EXCEPTION " << gt::util::decodeExceptionText(ex.what()) << "\n";
            pass = false;
        }
        out << "zero-displacement hold case steps=" << holdResult.steps.size() << "\n";
        if (holdResult.steps.empty()) {
            out << "  FAIL zero displacement range was dropped as invalid\n";
            pass = false;
        }
        for (const gt::analysis::DrivenSimulationStepResult& step : holdResult.steps) {
            const auto coordIt = step.formFindingResult.solvedSubnodeCoords.find(drivenSubnodeId);
            if (coordIt == step.formFindingResult.solvedSubnodeCoords.end()) {
                out << "  FAIL driven subnode missing from solution\n";
                pass = false;
                continue;
            }
            const gt::math::Vector3& coord = coordIt->second;
            const double drift = std::abs(coord.x() - spanLength)
                                 + std::abs(coord.y()) + std::abs(coord.z());
            out << "  step" << step.index << " drift=" << drift
                << " success=" << (step.success ? 1 : 0) << "\n";
            if (!(drift <= kinematicTolerance)) {
                out << "    FAIL support did not hold its base position\n";
                pass = false;
            }
        }
    }

    // 未约束方向填的位移必须被忽略：滚轴支座只约束 Z，X 方向填 0.01 应当无效，
    // Z 方向的 0.01 才生效，且支座沿 Z 恰好走 0.01（不会被 X 分量摊薄成 0.707×0.01）。
    {
        gt::model::GuiModel model;
        const auto addPoint = [&model](const QString& name, const QVector3D& coord) {
            const int nodeId = model.addSingleNode(name, coord);
            const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
            return node != nullptr && !node->subnodes.empty() ? node->subnodes.front().id : 0;
        };
        const int left = addPoint(QStringLiteral("dir-left"), QVector3D(0.0f, 0.0f, 0.0f));
        const int mid = addPoint(QStringLiteral("dir-mid"), QVector3D(1.0f, 0.0f, 0.0f));
        const int right = addPoint(QStringLiteral("dir-right"), QVector3D(2.0f, 0.0f, 0.0f));
        QString buildError;
        model.addElement(QStringLiteral("dir-cable-left"), left, mid, 1, QStringLiteral("Cable"),
                         axialRigidity, 0.5 * cableRestLength, 0.0, 0.0, &buildError);
        model.addElement(QStringLiteral("dir-cable-right"), mid, right, 1, QStringLiteral("Cable"),
                         axialRigidity, 0.5 * cableRestLength, 0.0, 0.0, &buildError);
        model.addSupportConstraint(QStringLiteral("dir-fixed"), left,
                                   {true, true, true}, QVector3D(0.0f, 0.0f, 0.0f));
        // 只约束 Z：X/Y 自由
        const int rollerId =
            model.addSupportConstraint(QStringLiteral("dir-roller"), right,
                                       {false, false, true}, QVector3D(2.0f, 0.0f, 0.0f));

        gt::analysis::DrivenSupportDriveRange range;
        range.constraintId = rollerId;
        // X 方向支座没约束，这个 0.01 应该被忽略；Z 才是真正生效的。
        range.displacement = gt::math::Vector3(0.01, 0.0, 0.01);
        range.startStep = 1;
        range.endStep = 3;

        gt::analysis::DrivenSimulationOptions options;
        options.driverMode = QStringLiteral("support");
        options.drivenSupportRanges = {range};
        options.stepCount = 3;
        options.useCasadi = true;
        options.maxIterations = 2000;
        options.autoResidualTolerance = false;
        options.residualTolerance = 1.0e-10;
        options.stepTolerance = 1.0e-12;

        gt::analysis::DrivenSimulationResult dirResult;
        try {
            dirResult = gt::analysis::DrivenSimulationService::run(model,
                                                                   gt::analysis::FormFindingResult(),
                                                                   options);
        } catch (const std::exception& ex) {
            out << "direction-masking case EXCEPTION " << gt::util::decodeExceptionText(ex.what()) << "\n";
            pass = false;
        }
        out << "unrestrained-axis case (roller fixes Z only, displacement (0.01,0,0.01)) steps="
            << dirResult.steps.size() << "\n";
        for (const gt::analysis::DrivenSimulationStepResult& step : dirResult.steps) {
            const auto coordIt = step.formFindingResult.solvedSubnodeCoords.find(right);
            if (coordIt == step.formFindingResult.solvedSubnodeCoords.end()) {
                out << "  FAIL roller subnode missing from solution\n";
                pass = false;
                continue;
            }
            const double expectedZ = step.targetDelta; // base z = 0, unit direction z = 1
            const double zError = std::abs(coordIt->second.z() - expectedZ);
            out << "  step" << step.index << " u=" << step.targetDelta
                << " z=" << coordIt->second.z() << " expectedZ=" << expectedZ
                << " zErr=" << zError
                << " x=" << coordIt->second.x() << " (free)\n";
            if (!(zError <= kinematicTolerance)) {
                out << "    FAIL displacement scalar does not equal the distance travelled along Z\n";
                pass = false;
            }
        }
        // 约束条数：左支座 3 条 + 滚轴支座 1 条（只有 Z），驱动不得新增
        if (!dirResult.steps.empty()) {
            const int constraintCount = dirResult.steps.front().formFindingResult.constraintNumber;
            out << "  constraints=" << constraintCount << " expected=4\n";
            if (constraintCount != 4) {
                out << "    FAIL roller support gained constraints from the drive\n";
                pass = false;
            }
        }
    }

    // 对照组：同一根索改用线驱动（改原长）。用来判断“第一加载步 exitFlag<=0 被丢掉”
    // 是位移加载特有的问题，还是 LM 在这类全约束小模型上的通用行为。
    {
        gt::analysis::DrivenSupportDriveRange unusedRange;
        auto built = buildCase(true, &unusedRange);
        gt::model::GuiModel model = built.first;
        const int cableId = model.elements().empty() ? 0 : model.elements().front().id;
        gt::analysis::DrivenSimulationOptions options;
        options.driverMode = QStringLiteral("line");
        gt::analysis::DrivenElementDriveRange lineRange;
        lineRange.elementId = cableId;
        lineRange.startDelta = 0.0;
        lineRange.endDelta = -0.02;
        lineRange.startStep = 1;
        lineRange.endStep = 5;
        options.drivenElementRanges = {lineRange};
        options.targetElementIds = {cableId};
        options.stepCount = 5;
        options.useCasadi = true;
        options.maxIterations = 2000;
        options.autoResidualTolerance = false;
        options.residualTolerance = 1.0e-10;
        options.stepTolerance = 1.0e-12;

        std::vector<std::pair<int, int>> observed;
        options.stepResultCallback =
            [&observed](const gt::analysis::DrivenSimulationStepResult& step) {
                observed.emplace_back(step.index, step.exitFlag);
            };
        gt::analysis::DrivenSimulationResult lineResult;
        try {
            lineResult = gt::analysis::DrivenSimulationService::run(model,
                                                                    gt::analysis::FormFindingResult(),
                                                                    options);
        } catch (const std::exception& ex) {
            out << "control(line) EXCEPTION " << gt::util::decodeExceptionText(ex.what()) << "\n";
        }
        out << "control(line drive, same model) steps=" << lineResult.steps.size() << " exitFlags=";
        for (const auto& entry : observed) {
            out << " step" << entry.first << ":" << entry.second;
        }
        out << "\n";
    }

    out << (pass ? "\nSupport displacement drive diagnostic PASS\n"
                 : "\nSupport displacement drive diagnostic FAIL\n");
    return pass ? 0 : 1;
}

// 用法：cgcs --diagnose-support-drive-ui
// 用统一驱动编辑器检查旧支座任务往返和新增支座曲线。
int diagnoseSupportDriveUi(const QStringList& args) {
    Q_UNUSED(args);
    QTextStream out(stdout);
    bool pass = true;
    const auto check = [&out, &pass](bool ok, const QString& name, const QString& detail = QString()) {
        out << (ok ? "  [PASS] " : "  [FAIL] ") << name;
        if (!detail.isEmpty()) {
            out << " -- " << detail;
        }
        out << "\n";
        if (!ok) {
            pass = false;
        }
    };

    // 一个带支座的最小模型
    gt::model::GuiModel model;
    const auto addPoint = [&model](const QString& name, const QVector3D& coord) {
        const int nodeId = model.addSingleNode(name, coord);
        const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
        return node != nullptr && !node->subnodes.empty() ? node->subnodes.front().id : 0;
    };
    const int left = addPoint(QStringLiteral("left"), QVector3D(0.0f, 0.0f, 0.0f));
    const int right = addPoint(QStringLiteral("right"), QVector3D(2.0f, 0.0f, 0.0f));
    QString buildError;
    model.addElement(QStringLiteral("cable"), left, right, 1, QStringLiteral("Cable"),
                     1.0e6, 1.99, 0.0, 0.0, &buildError);
    model.addSupportConstraint(QStringLiteral("fixed-left"), left,
                               {true, true, true}, QVector3D(0.0f, 0.0f, 0.0f));
    // 支座约束 X 与 Z、Y 自由：位移加载只能驱动 X/Z，Y 不可勾选。
    const int drivenSupportId =
        model.addSupportConstraint(QStringLiteral("driven-right"), right,
                                   {true, false, true}, QVector3D(2.0f, 0.0f, 0.0f));

    // 通过真实模态窗口走一遍“选择支座 → 激活曲线 → 确定”。
    // 用排队点击让选择窗口也能收到下一次轮询，遇到告警时直接报告错误。
    const auto edit = [&](gt::analysis::AnalysisTask& task, bool pick) {
        const int steps = pick ? 5 : 6;
        bool openedPicker = false;
        bool picked = !pick;
        bool inspected = false;
        bool failed = false;
        QElapsedTimer elapsed;
        elapsed.start();
        QTimer poll;
        QObject::connect(&poll, &QTimer::timeout, [&] {
            auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
            if (!dialog) return;
            const auto fail = [&](const QString& why) {
                check(false, why, dialog->objectName());
                failed = true;
                dialog->reject();
            };
            if (failed) { dialog->reject(); return; }
            if (auto* warning = qobject_cast<QMessageBox*>(dialog)) {
                fail(warning->text());
                return;
            }
            if (elapsed.hasExpired(10000)) {
                fail(QStringLiteral("support editor timed out"));
                return;
            }
            if (dialog->objectName() == "driveSelectionDialog") {
                auto* list = dialog->findChild<QTableWidget*>("selectSupports");
                auto* apply = dialog->findChild<QPushButton*>("applyDriveSelection");
                QTableWidgetItem* x = nullptr;
                std::set<QString> directions;
                for (int i = 0; list && i < list->rowCount(); ++i) {
                    auto* item = list->item(i, 0);
                    if (!item || item->data(Qt::UserRole).toInt() != drivenSupportId) continue;
                    const QString axis = item->data(Qt::UserRole + 1).toString();
                    directions.insert(axis);
                    if (axis == "X") x = item;
                }
                if (!x || !apply || directions != std::set<QString>{"X", "Z"}) {
                    fail(QStringLiteral("picker must offer only restrained axes X and Z"));
                    return;
                }
                x->setCheckState(Qt::Checked);
                picked = true;
                apply->click();
                return;
            }
            if (dialog->objectName() != "jointDriveDialog") {
                fail(QStringLiteral("unexpected drive editor"));
                return;
            }
            if (!picked) {
                if (openedPicker) return;
                auto* add = dialog->findChild<QPushButton*>("addSupportDrive");
                if (!add || !add->isEnabled()) {
                    fail(QStringLiteral("missing support picker"));
                    return;
                }
                openedPicker = true;
                QTimer::singleShot(0, add, &QPushButton::click);
                return;
            }
            if (inspected) return;
            auto* axes = dialog->findChild<QTableWidget*>("jointAxes");
            auto* points = dialog->findChild<QTableWidget*>("jointPoints");
            auto* count = dialog->findChild<QSpinBox*>("driveStepCount");
            auto* accept = dialog->findChild<QPushButton*>("driveAccept");
            if (!axes || !points || !count || !count->isVisible() || count->value() != steps
                || !accept || !accept->isEnabled()) {
                fail(QStringLiteral("active support and static step controls"));
                return;
            }
            std::vector<double> targets;
            for (int i = 0; i < axes->rowCount(); ++i) {
                if (axes->isRowHidden(i)) continue;
                const auto* item = axes->item(i, 0);
                axes->setCurrentCell(i, 0);
                if (!item || item->data(Qt::UserRole).toInt() != drivenSupportId
                    || item->data(Qt::UserRole + 1).toString() != "support"
                    || points->rowCount() != 2 || points->columnCount() != 2
                    || !points->item(0, 0) || !points->item(1, 0) || !points->item(1, 1)
                    || points->item(0, 0)->text().toDouble() != 1.
                    || points->item(1, 0)->text().toDouble() != steps) {
                    fail(QStringLiteral("support curve or step interval"));
                    return;
                }
                targets.push_back(points->item(1, 1)->text().toDouble());
            }
            std::sort(targets.begin(), targets.end());
            check(targets == (pick ? std::vector<double>{0.} : std::vector<double>{10., 50.}),
                  QStringLiteral("only active support curves appear in mm"));
            inspected = true;
            QTimer::singleShot(0, accept, &QPushButton::click);
        });
        poll.start(25);
        const bool accepted = gt::ui::editDynamicTask(nullptr, model, task,
            [](gt::analysis::AnalysisTask&) { return false; }, pick);
        check(accepted && inspected && !failed, QStringLiteral("unified drive editor accepted"), task.name);
        return accepted && inspected && !failed;
    };

    auto task = gt::analysis::makeDrivenSimulationTask(1, QStringLiteral("support-drive-ui"));
    auto& options = task.drivenOptions;
    options.driverMode = "support";
    options.stepCount = 6;
    options.frictionMode = "enabled";
    options.globalFrictionMu = 0.25;
    // 旧档可能在未约束的 Y 方向留有位移。原始数据保留，求解时只激活 X、Z。
    const gt::math::Vector3 displacement(0.01, 0.03, 0.05);
    options.drivenSupportRanges = {{drivenSupportId, displacement, 1, 6}};
    if (edit(task, false)) {
        check(task.typeKey == "drivensimulation" && options.driverMode == "support"
              && options.drivenSupportRanges.size() == 1, QStringLiteral("support mode and range preserved"));
        if (options.drivenSupportRanges.size() == 1) {
            const auto& back = options.drivenSupportRanges.front();
            check(back.constraintId == drivenSupportId && back.startStep == 1 && back.endStep == 6
                  && (back.displacement - displacement).norm() < 1.e-9,
                  QStringLiteral("support ID, original displacement and interval preserved"));
        }
        check(options.frictionMode == "enabled" && std::abs(options.globalFrictionMu - 0.25) < 1.e-9,
              QStringLiteral("support drive keeps continuous cable friction"));
        const auto error = gt::ui::importSteppedDrive(model, task);
        const auto commands = task.dynamicOptions.robotDynamics.value("supportDrives").toArray();
        std::set<QString> axes;
        for (const auto& command : commands) axes.insert(command.toObject().value("axis").toString());
        check(error.isEmpty() && commands.size() == 2 && axes == std::set<QString>{"X", "Z"},
              QStringLiteral("free Y axis has no displacement command"), error);
    }

    auto fresh = gt::analysis::makeDynamicTask(2, QStringLiteral("support-drive-fresh"));
    auto& d = fresh.dynamicOptions;
    d.analysisType = "driven";
    d.startFromCurrentState = true;
    d.timeStep = d.totalTime / 5.;
    d.robotDynamics["quasiStatic"] = true;
    d.robotDynamics["driveStepCount"] = 5;
    if (edit(fresh, true)) {
        const auto error = gt::ui::exportSteppedDrive(model, fresh);
        const auto& ranges = fresh.drivenOptions.drivenSupportRanges;
        check(error.isEmpty() && fresh.drivenOptions.driverMode == "support" && ranges.size() == 1
              && ranges.front().constraintId == drivenSupportId && ranges.front().displacement.isZero()
              && ranges.front().startStep == 1 && ranges.front().endStep == 5,
              QStringLiteral("freshly selected support retains its zero-displacement curve"), error);
    }

    out << (pass ? "\nSupport drive UI round-trip PASS\n" : "\nSupport drive UI round-trip FAIL\n");
    return pass ? 0 : 1;
}

// 用法：cgcs --diagnose-support-drive-friction
// 位移加载 + 连续索摩擦自检（程序化建模，有闭式解）。
// 连续索 A—B—C 绕过固定滑轮支座 B，包角 π/2；右端支座 C 沿 BC 方向被拉出，
// BC 方向不变故包角恒为 π/2，AB 段两端固定故几何长度不变：
// ①粘着：两段原长不变，T_AB 保持初始预张力，T_BC 随拉伸增大；
// ②ln(T_BC/T_AB) 超过 μθ 后向前滑移：T_BC = e^{μθ}·T_AB，且总原长守恒（对 r_AB 二分求根）。
// 另校验：驱动支座落在目标坐标；μ=0 的摩擦路径与无摩擦位移加载的索力一致；
// 位移加载的摩擦开关不会在参数规范化时被清掉。
int diagnoseSupportDriveFriction(const QStringList& args) {
    Q_UNUSED(args);
    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(6);

    bool pass = true;
    const double axialRigidity = 1.0e6;
    const double segmentLength = std::sqrt(2.0);
    // 总原长略短于几何长度，基准态带预张力（两段初始原长按几何长度等分）。
    const double totalRestLength = 0.995 * 2.0 * segmentLength;
    const double wrapAngle = 0.5 * std::acos(-1.0);
    const double mu = 0.3;
    const double endDisplacement = 0.02;
    const int stepCount = 11;
    const double kinematicTolerance = 1.0e-9;
    const double forceRelativeTolerance = 1.0e-6;
    const gt::math::Vector3 pullDirection = gt::math::Vector3(1.0, 0.0, -1.0).normalized();

    struct BuiltCase {
        gt::model::GuiModel model;
        int cableId = 0;
        int drivenSubnodeId = 0;
        gt::analysis::DrivenSupportDriveRange range;
    };
    const auto buildCase = [&]() {
        BuiltCase built;
        gt::model::GuiModel& model = built.model;
        const auto addPoint = [&model](const QString& name, const QVector3D& coord) {
            const int nodeId = model.addSingleNode(name, coord);
            const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
            return node != nullptr && !node->subnodes.empty() ? node->subnodes.front().id : 0;
        };
        const int anchor = addPoint(QStringLiteral("anchor"), QVector3D(0.0f, 0.0f, 0.0f));
        const int pulley = addPoint(QStringLiteral("pulley"), QVector3D(1.0f, 0.0f, 1.0f));
        const int pulled = addPoint(QStringLiteral("pulled"), QVector3D(2.0f, 0.0f, 0.0f));
        QString buildError;
        built.cableId = model.addElement(QStringLiteral("continuous-cable"),
                                         std::vector<int>{anchor, pulley, pulled},
                                         1,
                                         QStringLiteral("Cable"),
                                         axialRigidity,
                                         totalRestLength,
                                         0.0,
                                         0.0,
                                         &buildError);
        model.addSupportConstraint(QStringLiteral("anchor-support"), anchor,
                                   {true, true, true}, QVector3D(0.0f, 0.0f, 0.0f));
        model.addSupportConstraint(QStringLiteral("pulley-support"), pulley,
                                   {true, true, true}, QVector3D(1.0f, 0.0f, 1.0f));
        built.range.constraintId =
            model.addSupportConstraint(QStringLiteral("pulled-support"), pulled,
                                       {true, true, true}, QVector3D(2.0f, 0.0f, 0.0f));
        built.range.displacement = pullDirection * endDisplacement;
        built.range.startStep = 1;
        built.range.endStep = stepCount;
        built.drivenSubnodeId = pulled;
        if (built.cableId <= 0) {
            out << "FAIL could not build the continuous cable: " << buildError << "\n";
            pass = false;
        }
        return built;
    };

    const auto makeOptions = [&](const BuiltCase& built, bool friction, double frictionMu) {
        gt::analysis::DrivenSimulationOptions options;
        options.driverMode = QStringLiteral("support");
        options.drivenSupportRanges = {built.range};
        options.stepCount = stepCount;
        options.useCasadi = true;
        options.maxIterations = 2000;
        options.autoResidualTolerance = false;
        options.residualTolerance = 1.0e-10;
        options.stepTolerance = 1.0e-12;
        options.frictionMode = friction ? QStringLiteral("enabled") : QStringLiteral("disabled");
        options.globalFrictionMu = frictionMu;
        return options;
    };

    const auto runCase = [&out, &pass](const QString& label,
                                       const gt::model::GuiModel& model,
                                       const gt::analysis::DrivenSimulationOptions& options) {
        gt::analysis::DrivenSimulationResult result;
        try {
            result = gt::analysis::DrivenSimulationService::run(model, gt::analysis::FormFindingResult(), options);
        } catch (const std::exception& ex) {
            out << label << " EXCEPTION " << gt::util::decodeExceptionText(ex.what()) << "\n";
            pass = false;
            return result;
        }
        out << label << " steps=" << result.steps.size() << "/" << options.stepCount
            << " frictionMode=" << result.options.frictionMode << "\n";
        if (static_cast<int>(result.steps.size()) != options.stepCount) {
            out << "  FAIL a step was dropped (exitFlag<=0)\n";
            pass = false;
        }
        return result;
    };

    // 闭式解：给定拉出量 d，返回 (T_AB, T_BC, r_AB, r_BC, 是否滑移)。
    const auto analytic = [&](double d, double frictionMu) {
        const double l1 = segmentLength;
        const double l2 = segmentLength + d;
        const double limit = frictionMu * wrapAngle;
        const double stickRest = 0.5 * totalRestLength;
        const double stickT1 = axialRigidity * (l1 / stickRest - 1.0);
        const double stickT2 = axialRigidity * (l2 / stickRest - 1.0);
        if (std::log(stickT2 / stickT1) <= limit) {
            return std::make_tuple(stickT1, stickT2, stickRest, stickRest, false);
        }
        const double k = std::exp(limit);
        // f(r1) = T_BC/EA - k·T_AB/EA，对 r1 单调增。
        const auto f = [&](double r1) {
            return (l2 / (totalRestLength - r1) - 1.0) - k * (l1 / r1 - 1.0);
        };
        double lo = 0.25 * totalRestLength;
        double hi = 0.75 * totalRestLength;
        for (int iter = 0; iter < 200; ++iter) {
            const double mid = 0.5 * (lo + hi);
            (f(mid) > 0.0 ? hi : lo) = mid;
        }
        const double r1 = 0.5 * (lo + hi);
        const double r2 = totalRestLength - r1;
        return std::make_tuple(axialRigidity * (l1 / r1 - 1.0), axialRigidity * (l2 / r2 - 1.0), r1, r2, true);
    };

    const auto relErr = [](double value, double expected) {
        return std::abs(value - expected) / std::max(1.0, std::abs(expected));
    };

    // ① μ=0.3：粘着 -> 向前滑移，逐步对照闭式解。
    {
        const BuiltCase built = buildCase();
        const gt::analysis::DrivenSimulationResult result =
            runCase(QStringLiteral("mu=0.3 friction"), built.model, makeOptions(built, true, mu));
        if (result.options.frictionMode != QStringLiteral("enabled")) {
            out << "  FAIL support drive friction was disabled by option normalization\n";
            pass = false;
        }
        bool sawStick = false;
        bool sawSlip = false;
        for (const gt::analysis::DrivenSimulationStepResult& step : result.steps) {
            const double d = step.targetDelta;
            const auto coordIt = step.formFindingResult.solvedSubnodeCoords.find(built.drivenSubnodeId);
            const gt::math::Vector3 expectedCoord = gt::math::Vector3(2.0, 0.0, 0.0) + pullDirection * d;
            const double kinErr = coordIt == step.formFindingResult.solvedSubnodeCoords.end()
                                      ? std::numeric_limits<double>::infinity()
                                      : (coordIt->second - expectedCoord).norm();
            if (step.frictionContacts.size() != 1) {
                out << "  step" << step.index << " FAIL expected 1 friction contact, got "
                    << step.frictionContacts.size() << "\n";
                pass = false;
                continue;
            }
            const gt::analysis::DrivenFrictionContactStepResult& contact = step.frictionContacts.front();
            const auto [t1, t2, r1, r2, slipping] = analytic(d, mu);
            const QString expectedState = slipping ? QStringLiteral("slip_forward") : QStringLiteral("stick");
            out << "  step" << step.index << " d=" << d << " kinErr=" << kinErr
                << " state=" << contact.state << " (expect " << expectedState << ")"
                << " T_AB=" << contact.leftForce << "/" << t1
                << " T_BC=" << contact.rightForce << "/" << t2
                << " theta=" << contact.wrapAngle
                << " util=" << contact.utilization << "\n";
            if (!(kinErr <= kinematicTolerance)) {
                out << "    FAIL driven support did not reach base + direction * d\n";
                pass = false;
            }
            if (contact.state != expectedState) {
                out << "    FAIL contact state\n";
                pass = false;
            }
            sawStick = sawStick || !slipping;
            sawSlip = sawSlip || slipping;
            if (relErr(contact.leftForce, t1) > forceRelativeTolerance
                || relErr(contact.rightForce, t2) > forceRelativeTolerance) {
                out << "    FAIL segment forces differ from the closed-form solution\n";
                pass = false;
            }
            if (relErr(contact.leftRestLength, r1) > forceRelativeTolerance
                || relErr(contact.rightRestLength, r2) > forceRelativeTolerance) {
                out << "    FAIL segment rest lengths " << contact.leftRestLength << ", "
                    << contact.rightRestLength << " != " << r1 << ", " << r2 << "\n";
                pass = false;
            }
            const double restSum = contact.leftRestLength + contact.rightRestLength;
            if (std::abs(restSum - totalRestLength) > 1.0e-9) {
                out << "    FAIL total rest length not conserved (" << restSum << ")\n";
                pass = false;
            }
            if (std::abs(contact.wrapAngle - wrapAngle) > 1.0e-6) {
                out << "    FAIL wrap angle drifted from pi/2\n";
                pass = false;
            }
            if (slipping && std::abs(contact.logForceRatio - mu * wrapAngle) > 1.0e-6) {
                out << "    FAIL slipping contact violates the capstan limit ln(T2/T1) = mu*theta\n";
                pass = false;
            }
        }
        if (!sawStick || !sawSlip) {
            out << "  FAIL load path should cover both stick and slip (stick=" << sawStick
                << " slip=" << sawSlip << ")\n";
            pass = false;
        }
    }

    // ② μ=0：摩擦路径应与无摩擦位移加载给出同一索力 T = EA·((l1+l2)/R − 1)。
    {
        const BuiltCase built = buildCase();
        const gt::analysis::DrivenSimulationResult frictionless =
            runCase(QStringLiteral("mu=0 friction path"), built.model, makeOptions(built, true, 0.0));
        const gt::analysis::DrivenSimulationResult plain =
            runCase(QStringLiteral("friction disabled"), built.model, makeOptions(built, false, 0.0));
        const std::size_t count = std::min(frictionless.steps.size(), plain.steps.size());
        for (std::size_t idx = 0; idx < count; ++idx) {
            const gt::analysis::DrivenSimulationStepResult& fStep = frictionless.steps[idx];
            const gt::analysis::DrivenSimulationStepResult& pStep = plain.steps[idx];
            const double d = fStep.targetDelta;
            const double expected =
                axialRigidity * ((2.0 * segmentLength + d) / totalRestLength - 1.0);
            const double plainForce =
                pStep.formFindingResult.elementForces.empty()
                    ? std::numeric_limits<double>::quiet_NaN()
                    : pStep.formFindingResult.elementForces.front();
            const double leftForce =
                fStep.frictionContacts.empty() ? std::numeric_limits<double>::quiet_NaN()
                                               : fStep.frictionContacts.front().leftForce;
            const double rightForce =
                fStep.frictionContacts.empty() ? std::numeric_limits<double>::quiet_NaN()
                                               : fStep.frictionContacts.front().rightForce;
            out << "  step" << fStep.index << " d=" << d << " T(plain)=" << plainForce
                << " T_AB/T_BC(mu=0)=" << leftForce << "/" << rightForce
                << " analytic=" << expected << "\n";
            if (!(relErr(plainForce, expected) <= forceRelativeTolerance)
                || !(relErr(leftForce, expected) <= forceRelativeTolerance)
                || !(relErr(rightForce, expected) <= forceRelativeTolerance)) {
                out << "    FAIL mu=0 friction path disagrees with the frictionless support drive\n";
                pass = false;
            }
        }
    }

    out << (pass ? "\nSupport drive friction diagnostic PASS\n"
                 : "\nSupport drive friction diagnostic FAIL\n");
    return pass ? 0 : 1;
}

// 用法：cgcs --diagnose-point-contact [dt=1e-3]
int diagnosePointContact(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    const double dt = positionalArgs.size() >= 3 && positionalArgs.at(2).toDouble() > 0.0
                          ? positionalArgs.at(2).toDouble()
                          : 1.0e-3;

    const double gravity = 9.81;
    const double contactStiffness = 1.0e5;
    const double contactDistance = 0.5;
    const double smoothWidth = 1.0e-6;

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(10);
    out << "dt," << dt << ",contactK," << contactStiffness << ",contactDistance,"
        << contactDistance << ",smoothWidth," << smoothWidth << "\n";

    const auto makeTwoPointTables = [&](const gt::math::Vector3& coordA,
                                        const gt::math::Vector3& coordB,
                                        double massA,
                                        double massB) {
        gt::analysis::SolverTables tables;
        tables.nodeTable = gt::math::Matrix::Zero(2, 4);
        for (int axis = 0; axis < 3; ++axis) {
            tables.nodeTable(0, axis) = coordA(axis);
            tables.nodeTable(1, axis) = coordB(axis);
        }
        const std::array<gt::math::Vector3, 2> coords = {coordA, coordB};
        const std::array<double, 2> masses = {massA, massB};
        for (int node = 0; node < 2; ++node) {
            gt::analysis::BodyRecord record;
            record.nodeId = node + 1;
            record.solverType = 4;
            record.baseIndex = node * 3;
            record.ownedSubnodeIds = {node + 1};
            record.activeSubnodeIds = {node + 1};
            record.solverNodeIds = {node + 1};
            record.initialOwnedCoords = {coords[static_cast<std::size_t>(node)]};
            record.initialActiveCoords = {coords[static_cast<std::size_t>(node)]};
            record.mass = masses[static_cast<std::size_t>(node)];
            tables.bodyRecords.push_back(record);
            tables.subnodeIdToSolverId[node + 1] = node + 1;
        }
        tables.solverNodeToSubnodeId = {1, 2};
        tables.referencedSubnodeIds = {1, 2};
        tables.contactPairTable = gt::math::Matrix::Zero(1, 7);
        tables.contactPairTable(0, 0) = 1.0;
        tables.contactPairTable(0, 1) = 2.0;
        tables.contactPairTable(0, 2) = 1.0;
        tables.contactPairTable(0, 3) = contactDistance;
        tables.contactPairTable(0, 4) = contactStiffness;
        tables.contactPairTable(0, 5) = 0.0;
        tables.contactPairTable(0, 6) = smoothWidth;
        return tables;
    };

    bool pass = true;

    // ① 重力压合：A（大质量）压地面，B 由接触对承托在 A 上方。
    {
        const double massA = 1000.0;
        const double massB = 10.0;
        const double weightA = massA * gravity;
        const double weightB = massB * gravity;
        const double groundStiffness = 1.0e6;
        const double groundPenetration = (weightA + weightB) / groundStiffness;
        const double contactPenetration = weightB / contactStiffness;
        const double zA = -groundPenetration;
        const double zEquilibriumB = zA + contactDistance - contactPenetration;
        // 初值给 20% 穿透量的抬升偏差，靠阻尼衰减收敛到解析平衡。
        const double zInitialB = zEquilibriumB + 0.2 * contactPenetration;

        gt::analysis::SolverTables tables = makeTwoPointTables(gt::math::Vector3(0.0, 0.0, zA),
                                                               gt::math::Vector3(0.0, 0.0, zInitialB),
                                                               massA,
                                                               massB);
        tables.loadTable = gt::math::Matrix::Zero(2, 4);
        tables.loadTable(0, 0) = 1.0;
        tables.loadTable(0, 3) = -weightA;
        tables.loadTable(1, 0) = 2.0;
        tables.loadTable(1, 3) = -weightB;
        tables.groundContactTable = gt::math::Matrix::Zero(1, 6);
        tables.groundContactTable(0, 0) = 1.0;
        tables.groundContactTable(0, 2) = 0.0;
        tables.groundContactTable(0, 3) = groundStiffness;
        tables.groundContactTable(0, 4) = 0.0;
        tables.groundContactTable(0, 5) = 1.0e-6;

        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = 3.0;
        options.timeStep = dt;
        options.massModel = QStringLiteral("lumped");
        options.dampingRatio = 0.7;
        options.outputEveryNSteps = 1;
        options.storeDeformedNodeTables = false;

        gt::math::Vector state = gt::math::Vector::Zero(6);
        state(2) = zA;
        state(5) = zInitialB;
        gt::analysis::DynamicAnalysisResult result =
            gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
        for (const QString& warning : result.warnings) {
            out << "warning," << warning << "\n";
        }
        if (!result.completed || result.steps.empty()) {
            out << "case1,run_failed\n";
            pass = false;
        } else {
            const auto& lastStep = result.steps.back();
            const double gapEnd = lastStep.displacement(5) - lastStep.displacement(2);
            const double analyticGap = contactDistance - contactPenetration;
            const double relError =
                std::abs(gapEnd - analyticGap) / std::max(contactPenetration, 1.0e-12);
            const double vEnd = std::abs(lastStep.velocity(5));
            const bool ok = relError < 0.03 && vEnd < 1.0e-3;
            out << "case1_gravity_rest,gap," << gapEnd << ",analytic," << analyticGap
                << ",penetrationRelError," << relError << ",vEndB," << vEnd << ","
                << (ok ? "OK" : "FAIL") << "\n";
            pass = pass && ok;
        }
    }

    // ② 穿透弹开：无重力，初始间距 0.49 < d_c=0.5，应沿 x 轴对称弹开。
    {
        const double massValue = 10.0;
        const double initialDistance = 0.49;
        gt::analysis::SolverTables tables =
            makeTwoPointTables(gt::math::Vector3(0.0, 0.0, 0.0),
                               gt::math::Vector3(initialDistance, 0.0, 0.0),
                               massValue,
                               massValue);

        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = 0.5;
        options.timeStep = dt;
        options.massModel = QStringLiteral("lumped");
        options.dampingRatio = 0.0;
        options.outputEveryNSteps = 1;
        options.storeDeformedNodeTables = false;

        gt::math::Vector state = gt::math::Vector::Zero(6);
        state(3) = initialDistance;
        gt::analysis::DynamicAnalysisResult result =
            gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
        for (const QString& warning : result.warnings) {
            out << "warning," << warning << "\n";
        }
        if (!result.completed || result.steps.empty()) {
            out << "case2,run_failed\n";
            pass = false;
        } else {
            const auto& lastStep = result.steps.back();
            const double xA = lastStep.displacement(0);
            const double xB = lastStep.displacement(3);
            const double distanceEnd = xB - xA;
            const double effectiveMass = 0.5 * massValue;
            const double contactOmega = std::sqrt(contactStiffness / effectiveMass);
            const double releaseTime = 0.5 * M_PI / contactOmega;
            const double releaseRelativeSpeed =
                (contactDistance - initialDistance) * contactOmega;
            const double analyticDistance =
                contactDistance
                + releaseRelativeSpeed * std::max(0.0, options.totalTime - releaseTime);
            const double distanceRelError =
                std::abs(distanceEnd - analyticDistance) / analyticDistance;
            double maxLateral = 0.0;
            for (const int dof : {1, 2, 4, 5}) {
                maxLateral = std::max(maxLateral, std::abs(lastStep.displacement(dof)));
            }
            const double centroidDrift =
                std::abs(0.5 * (xA + xB) - 0.5 * initialDistance);
            const bool separated = distanceEnd >= contactDistance - 1.0e-4;
            const bool timeStepControlOk =
                !(result.recommendedContactTimeStep > 0.0
                  && options.timeStep > result.recommendedContactTimeStep)
                || (result.contactSubsteps > 1
                    && result.timeStepUsed
                           <= result.recommendedContactTimeStep * (1.0 + 1.0e-12));
            const bool ok = separated && distanceRelError < 0.02
                            && maxLateral < 1.0e-9 && centroidDrift < 1.0e-6
                            && timeStepControlOk;
            out << "case2_repulsion,distEnd," << distanceEnd << ",contactDistance,"
                << contactDistance << ",analyticDist," << analyticDistance
                << ",distanceRelError," << distanceRelError << ",maxLateral," << maxLateral
                << ",centroidDrift," << centroidDrift << ",contactSubsteps,"
                << result.contactSubsteps << ",dtUsed," << result.timeStepUsed
                << ",dtRecommended," << result.recommendedContactTimeStep << ","
                << (ok ? "OK" : "FAIL") << "\n";
            pass = pass && ok;
        }
    }

    // ③ 吸附+排斥组合：同一对节点上短程排斥（k1, d_c1）+ 大范围吸附（k2, d_c2），
    //    线性区平衡在 k1·(d_c1−d) = k2·(d_c2−d) 处：d* = (k1·d_c1 − k2·d_c2)/(k1 − k2)。
    {
        const double massValue = 10.0;
        const double repulsionStiffness = 1.0e5;
        const double repulsionDistance = 0.3;
        const double adhesionStiffness = 2.0e4;
        const double adhesionDistance = 0.5;
        const double analyticEquilibrium =
            (repulsionStiffness * repulsionDistance - adhesionStiffness * adhesionDistance)
            / (repulsionStiffness - adhesionStiffness);
        const double initialDistance = 0.28;

        gt::analysis::SolverTables tables =
            makeTwoPointTables(gt::math::Vector3(0.0, 0.0, 0.0),
                               gt::math::Vector3(initialDistance, 0.0, 0.0),
                               massValue,
                               massValue);
        tables.contactPairTable = gt::math::Matrix::Zero(2, 8);
        for (int row = 0; row < 2; ++row) {
            tables.contactPairTable(row, 0) = 1.0;
            tables.contactPairTable(row, 1) = 2.0;
            tables.contactPairTable(row, 2) = static_cast<double>(row + 1);
            tables.contactPairTable(row, 5) = 0.0;
            tables.contactPairTable(row, 6) = smoothWidth;
        }
        tables.contactPairTable(0, 3) = repulsionDistance;
        tables.contactPairTable(0, 4) = repulsionStiffness;
        tables.contactPairTable(0, 7) = 1.0;
        tables.contactPairTable(1, 3) = adhesionDistance;
        tables.contactPairTable(1, 4) = adhesionStiffness;
        tables.contactPairTable(1, 7) = -1.0;

        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = 3.0;
        options.timeStep = dt;
        options.massModel = QStringLiteral("lumped");
        options.dampingRatio = 0.7;
        options.outputEveryNSteps = 1;
        options.storeDeformedNodeTables = false;

        gt::math::Vector state = gt::math::Vector::Zero(6);
        state(3) = initialDistance;
        gt::analysis::DynamicAnalysisResult result =
            gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
        for (const QString& warning : result.warnings) {
            out << "warning," << warning << "\n";
        }
        if (!result.completed || result.steps.empty()) {
            out << "case3,run_failed\n";
            pass = false;
        } else {
            const auto& lastStep = result.steps.back();
            const double distanceEnd = lastStep.displacement(3) - lastStep.displacement(0);
            const double relError =
                std::abs(distanceEnd - analyticEquilibrium) / analyticEquilibrium;
            const double vEnd = std::abs(lastStep.velocity(3));
            const bool ok = relError < 0.02 && vEnd < 1.0e-3;
            out << "case3_adhesion_equilibrium,distEnd," << distanceEnd << ",analytic,"
                << analyticEquilibrium << ",relError," << relError << ",vEnd," << vEnd << ","
                << (ok ? "OK" : "FAIL") << "\n";
            pass = pass && ok;
        }
    }

    // ④ 法向接触阻尼：两质点以相对速度 1 m/s 正碰。总法向力按 N=max(0,kδ+cδdot)
    //    提前脱离时 e=exp[-ζ(π-2asinζ)/sqrt(1-ζ²)]。第 9 列为接触阻尼比；
    //    未实现阻尼时本例 e≈1，应失败。
    {
        const double massValue = 10.0;
        const double contactDampingRatio = 0.2;
        gt::analysis::SolverTables tables =
            makeTwoPointTables(gt::math::Vector3(0.0, 0.0, 0.0),
                               gt::math::Vector3(contactDistance, 0.0, 0.0),
                               massValue,
                               massValue);
        gt::math::Matrix contactTable = gt::math::Matrix::Zero(1, 9);
        contactTable.block(0, 0, 1, tables.contactPairTable.cols()) = tables.contactPairTable;
        contactTable(0, 7) = 1.0;
        contactTable(0, 8) = contactDampingRatio;
        tables.contactPairTable = contactTable;

        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = 0.2;
        options.timeStep = dt;
        options.massModel = QStringLiteral("lumped");
        options.dampingRatio = 0.0;
        options.outputEveryNSteps = 1;
        options.storeDeformedNodeTables = false;
        options.initialCondition.rawVelocity = gt::math::Vector::Zero(6);
        options.initialCondition.rawVelocity(0) = 0.5;
        options.initialCondition.rawVelocity(3) = -0.5;

        gt::math::Vector state = gt::math::Vector::Zero(6);
        state(3) = contactDistance;
        const gt::analysis::DynamicAnalysisResult result =
            gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
        for (const QString& warning : result.warnings) {
            out << "warning," << warning << "\n";
        }
        if (!result.completed || result.steps.empty()) {
            out << "case4,run_failed\n";
            pass = false;
        } else {
            const auto& lastStep = result.steps.back();
            const double restitution = lastStep.velocity(3) - lastStep.velocity(0);
            const double analyticRestitution =
                std::exp(-contactDampingRatio
                         * (M_PI - 2.0 * std::asin(contactDampingRatio))
                         / std::sqrt(1.0 - contactDampingRatio * contactDampingRatio));
            const double restitutionError = std::abs(restitution - analyticRestitution);
            const bool ok = restitution > 0.0 && restitutionError < 0.02;
            out << "case4_contact_damping,restitution," << restitution << ",analytic,"
                << analyticRestitution << ",absError," << restitutionError << ","
                << (ok ? "OK" : "FAIL") << "\n";
            pass = pass && ok;
        }
    }

    // ⑤ 地面法向阻尼：同一 ζ 的单质点正碰无限质量地面，验证 groundContactTable 第 7 列。
    {
        const double massValue = 10.0;
        const double contactDampingRatio = 0.2;
        gt::analysis::SolverTables tables;
        tables.nodeTable = gt::math::Matrix::Zero(1, 4);
        gt::analysis::BodyRecord record;
        record.nodeId = 1;
        record.solverType = 4;
        record.baseIndex = 0;
        record.ownedSubnodeIds = {1};
        record.activeSubnodeIds = {1};
        record.solverNodeIds = {1};
        record.initialOwnedCoords = {gt::math::Vector3(0.0, 0.0, 0.0)};
        record.initialActiveCoords = record.initialOwnedCoords;
        record.mass = massValue;
        tables.bodyRecords.push_back(record);
        tables.subnodeIdToSolverId[1] = 1;
        tables.solverNodeToSubnodeId = {1};
        tables.referencedSubnodeIds = {1};
        tables.groundContactTable = gt::math::Matrix::Zero(1, 7);
        tables.groundContactTable(0, 0) = 1.0;
        tables.groundContactTable(0, 2) = 0.0;
        tables.groundContactTable(0, 3) = contactStiffness;
        tables.groundContactTable(0, 4) = 0.0;
        tables.groundContactTable(0, 5) = smoothWidth;
        tables.groundContactTable(0, 6) = contactDampingRatio;

        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = 0.2;
        options.timeStep = dt;
        options.massModel = QStringLiteral("lumped");
        options.dampingRatio = 0.0;
        options.outputEveryNSteps = 1;
        options.initialCondition.rawVelocity = gt::math::Vector::Zero(3);
        options.initialCondition.rawVelocity(2) = -1.0;

        const gt::math::Vector state = gt::math::Vector::Zero(3);
        const gt::analysis::DynamicAnalysisResult result =
            gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
        for (const QString& warning : result.warnings) {
            out << "warning," << warning << "\n";
        }
        if (!result.completed || result.steps.empty()) {
            out << "case5,run_failed\n";
            pass = false;
        } else {
            const double restitution = result.steps.back().velocity(2);
            const double analyticRestitution =
                std::exp(-contactDampingRatio
                         * (M_PI - 2.0 * std::asin(contactDampingRatio))
                         / std::sqrt(1.0 - contactDampingRatio * contactDampingRatio));
            const double restitutionError = std::abs(restitution - analyticRestitution);
            const bool ok = restitution > 0.0 && restitutionError < 0.02;
            out << "case5_ground_contact_damping,restitution," << restitution << ",analytic,"
                << analyticRestitution << ",absError," << restitutionError << ","
                << (ok ? "OK" : "FAIL") << "\n";
            pass = pass && ok;
        }
    }

    // ⑥ 约束投影有效质量：点 A 三向固定，点 B 撞击 A。此时 m_eff=m_B，不能再用
    // 两个自由质点的约化质量 m/2；否则 c 会低 sqrt(2) 倍、恢复系数明显偏高。
    {
        const double massValue = 10.0;
        const double contactDampingRatio = 0.2;
        gt::analysis::SolverTables tables =
            makeTwoPointTables(gt::math::Vector3(0.0, 0.0, 0.0),
                               gt::math::Vector3(contactDistance, 0.0, 0.0),
                               massValue,
                               massValue);
        gt::math::Matrix contactTable = gt::math::Matrix::Zero(1, 9);
        contactTable.block(0, 0, 1, tables.contactPairTable.cols()) = tables.contactPairTable;
        contactTable(0, 7) = 1.0;
        contactTable(0, 8) = contactDampingRatio;
        tables.contactPairTable = contactTable;
        tables.constraintTable = gt::math::Matrix::Zero(3, 5);
        for (int axis = 0; axis < 3; ++axis) {
            tables.constraintTable(axis, 0) = static_cast<double>(axis + 1);
            tables.constraintTable(axis, 1) = 1.0;
            tables.constraintTable(axis, 2) = 1.0;
            tables.constraintTable(axis, 3) = static_cast<double>(axis + 1);
            tables.constraintTable(axis, 4) = 0.0;
        }

        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = 0.2;
        options.timeStep = dt;
        options.massModel = QStringLiteral("lumped");
        options.dampingRatio = 0.0;
        options.outputEveryNSteps = 1;
        options.storeDeformedNodeTables = false;
        options.initialCondition.rawVelocity = gt::math::Vector::Zero(6);
        options.initialCondition.rawVelocity(3) = -1.0;

        gt::math::Vector state = gt::math::Vector::Zero(9);
        state(3) = contactDistance;
        const gt::analysis::DynamicAnalysisResult result =
            gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
        for (const QString& warning : result.warnings) {
            out << "warning," << warning << "\n";
        }
        if (!result.completed || result.steps.empty()) {
            out << "case6,run_failed\n";
            pass = false;
        } else {
            const auto& lastStep = result.steps.back();
            const double restitution = lastStep.velocity(3);
            const double fixedEndSpeed = lastStep.velocity.head(3).cwiseAbs().maxCoeff();
            const double analyticRestitution =
                std::exp(-contactDampingRatio
                         * (M_PI - 2.0 * std::asin(contactDampingRatio))
                         / std::sqrt(1.0 - contactDampingRatio * contactDampingRatio));
            const double restitutionError = std::abs(restitution - analyticRestitution);
            const bool ok = restitution > 0.0 && restitutionError < 0.02
                            && fixedEndSpeed < 1.0e-9;
            out << "case6_constrained_contact_damping,restitution," << restitution
                << ",analytic," << analyticRestitution << ",absError," << restitutionError
                << ",fixedEndSpeed," << fixedEndSpeed << "," << (ok ? "OK" : "FAIL")
                << "\n";
            pass = pass && ok;
        }
    }

    // ⑦ 耦合阻尼时间尺度：两个同法向阻尼接触并联时，即使各自 ζ<1，组合后的
    // c_parallel/m_eff 也可能成为最快尺度；自动步长必须包含该衰减率而非只看刚度。
    {
        const double massValue = 10.0;
        const double contactDampingRatio = 0.8;
        gt::analysis::SolverTables tables =
            makeTwoPointTables(gt::math::Vector3(0.0, 0.0, 0.0),
                               gt::math::Vector3(contactDistance, 0.0, 0.0),
                               massValue,
                               massValue);
        tables.contactPairTable = gt::math::Matrix::Zero(2, 9);
        for (int row = 0; row < 2; ++row) {
            tables.contactPairTable(row, 0) = 1.0;
            tables.contactPairTable(row, 1) = 2.0;
            tables.contactPairTable(row, 2) = static_cast<double>(row + 1);
            tables.contactPairTable(row, 3) = contactDistance;
            tables.contactPairTable(row, 4) = contactStiffness;
            tables.contactPairTable(row, 5) = 0.0;
            tables.contactPairTable(row, 6) = smoothWidth;
            tables.contactPairTable(row, 7) = 1.0;
            tables.contactPairTable(row, 8) = contactDampingRatio;
        }

        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = std::max(0.05, dt);
        options.timeStep = dt;
        options.massModel = QStringLiteral("lumped");
        options.dampingRatio = 0.0;
        options.outputEveryNSteps = 1;
        options.storeDeformedNodeTables = false;
        options.initialCondition.rawVelocity = gt::math::Vector::Zero(6);
        options.initialCondition.rawVelocity(0) = 0.5;
        options.initialCondition.rawVelocity(3) = -0.5;

        gt::math::Vector state = gt::math::Vector::Zero(6);
        state(3) = contactDistance;
        const gt::analysis::DynamicAnalysisResult result =
            gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
        for (const QString& warning : result.warnings) {
            out << "warning," << warning << "\n";
        }
        const double effectiveMass = 0.5 * massValue;
        const double dampingPerContact =
            2.0 * contactDampingRatio * std::sqrt(contactStiffness * effectiveMass);
        const double coupledDampingRate = 2.0 * dampingPerContact / effectiveMass;
        const double coupledStiffnessOmega =
            std::sqrt(2.0 * contactStiffness / effectiveMass);
        const double limitingRate = std::max(coupledDampingRate, coupledStiffnessOmega);
        const double expectedRecommendedDt = (2.0 * M_PI / limitingRate) / 40.0;
        const double recommendedDtError =
            std::abs(result.recommendedContactTimeStep - expectedRecommendedDt)
            / expectedRecommendedDt;
        const bool ok = result.completed && recommendedDtError < 0.02
                        && result.timeStepUsed
                               <= result.recommendedContactTimeStep * (1.0 + 1.0e-12);
        out << "case7_coupled_contact_damping_timestep,dtRecommended,"
            << result.recommendedContactTimeStep << ",analytic," << expectedRecommendedDt
            << ",relError," << recommendedDtError << ",contactSubsteps,"
            << result.contactSubsteps << ",dtUsed," << result.timeStepUsed << ","
            << (ok ? "OK" : "FAIL") << "\n";
        pass = pass && ok;
    }

    out << "RESULT," << (pass ? "PASS" : "FAIL") << "\n";
    return pass ? 0 : 1;
}

// 动力连续索摩擦自检：摩擦滑轮（Atwood）两个解析解对比（程序化建表，无需工程文件）。
// 连续索 A-B-C 过"滑轮"节点 B（大质量近似固定），包角 θ=π，两端挂质量 m1/m2：
// ① 粘滞：m2/m1 < e^{μθ} → 张力比在欧拉带锥内，两端静挂不动（蠕滑级位移）；
// ② 滑动：m2/m1 > e^{μθ} → 张力比贴锥面，加速度 a = g(m2 − k·m1)/(m2 + k·m1)，k=e^{μθ}。
// 用法：cgcs --diagnose-cable-friction-dynamic [dt=1e-3]
int diagnoseCableFrictionDynamic(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    const double dt = positionalArgs.size() >= 3 && positionalArgs.at(2).toDouble() > 0.0
                          ? positionalArgs.at(2).toDouble()
                          : 1.0e-3;

    const double gravity = 9.81;
    const double axialRigidity = 1.0e6;
    const double mu = 0.3;
    const double wrapAngle = 3.14159265358979323846;
    const double capstanScale = std::exp(mu * wrapAngle);
    const double pulleyMass = 1.0e7;

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(10);
    out << "dt," << dt << ",EA," << axialRigidity << ",mu," << mu << ",wrapAngle," << wrapAngle
        << ",capstan," << capstanScale << "\n";

    // 节点：1=B 滑轮(0,0,0)、2=A(0,0,-1)、3=C(0.02,0,-1.5)。段1=A-B、段2=B-C。
    // 参考原长按初始悬挂张力 T=mg 预伸长回代，起步即近平衡。
    const auto makeTables = [&](double massA, double massC,
                                gt::analysis::DynamicAnalysisOptions* optionsOut) {
        gt::analysis::SolverTables tables;
        const std::array<gt::math::Vector3, 3> coords = {gt::math::Vector3(0.0, 0.0, 0.0),
                                                         gt::math::Vector3(0.0, 0.0, -1.0),
                                                         gt::math::Vector3(0.02, 0.0, -1.5)};
        const std::array<double, 3> masses = {pulleyMass, massA, massC};
        tables.nodeTable = gt::math::Matrix::Zero(3, 4);
        for (int node = 0; node < 3; ++node) {
            for (int axis = 0; axis < 3; ++axis) {
                tables.nodeTable(node, axis) = coords[static_cast<std::size_t>(node)](axis);
            }
            gt::analysis::BodyRecord record;
            record.nodeId = node + 1;
            record.solverType = 4;
            record.baseIndex = node * 3;
            record.ownedSubnodeIds = {node + 1};
            record.activeSubnodeIds = {node + 1};
            record.solverNodeIds = {node + 1};
            record.initialOwnedCoords = {coords[static_cast<std::size_t>(node)]};
            record.initialActiveCoords = {coords[static_cast<std::size_t>(node)]};
            record.mass = masses[static_cast<std::size_t>(node)];
            tables.bodyRecords.push_back(record);
            tables.subnodeIdToSolverId[node + 1] = node + 1;
        }
        tables.solverNodeToSubnodeId = {1, 2, 3};
        tables.referencedSubnodeIds = {1, 2, 3};

        const double lengthAB = 1.0;
        const double lengthBC = std::sqrt(0.02 * 0.02 + 1.5 * 1.5);
        const double restAB = lengthAB / (1.0 + massA * gravity / axialRigidity);
        const double restBC = lengthBC / (1.0 + massC * gravity / axialRigidity);
        tables.elementTable = gt::math::Matrix::Zero(2, 8);
        // 段行 [0, type=1, EA, 0, L0, nodeCount=2, nodeA, nodeB]
        tables.elementTable(0, 1) = 1.0;
        tables.elementTable(0, 2) = axialRigidity;
        tables.elementTable(0, 4) = restAB;
        tables.elementTable(0, 5) = 2.0;
        tables.elementTable(0, 6) = 2.0; // A
        tables.elementTable(0, 7) = 1.0; // B
        tables.elementTable(1, 1) = 1.0;
        tables.elementTable(1, 2) = axialRigidity;
        tables.elementTable(1, 4) = restBC;
        tables.elementTable(1, 5) = 2.0;
        tables.elementTable(1, 6) = 1.0; // B
        tables.elementTable(1, 7) = 3.0; // C
        tables.modelElementIds = {101, 102};
        tables.lineElementIds = {101, 102};

        tables.loadTable = gt::math::Matrix::Zero(2, 4);
        tables.loadTable(0, 0) = 2.0;
        tables.loadTable(0, 3) = -massA * gravity;
        tables.loadTable(1, 0) = 3.0;
        tables.loadTable(1, 3) = -massC * gravity;

        gt::analysis::FrictionalCableDefinition cable;
        cable.originalElementId = 100;
        cable.segmentElementIds = {101, 102};
        cable.subnodeIds = {2, 1, 3};
        cable.referenceRestLengths = {restAB, restBC};
        cable.axialRigidity = axialRigidity;
        cable.mu = mu;
        gt::analysis::FrictionalCableContactDefinition contact;
        contact.state = 1;
        contact.slip = 0.0;
        contact.wrapAngle = wrapAngle;
        cable.contacts.push_back(contact);

        optionsOut->considerCableFriction = true;
        optionsOut->frictionalCables = {cable};
        return tables;
    };

    bool pass = true;

    // ① 粘滞：m2/m1 = 1.5 < e^{μπ} ≈ 2.566，锥内静挂不动。
    {
        const double massA = 10.0;
        const double massC = 15.0;
        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = 1.0;
        options.timeStep = dt;
        options.massModel = QStringLiteral("lumped");
        options.rayleighAlphaM = 50.0;
        options.rayleighBetaK = 1.0e-4;
        options.outputEveryNSteps = 1;
        options.storeDeformedNodeTables = false;
        const gt::analysis::SolverTables tables = makeTables(massA, massC, &options);

        gt::math::Vector state = gt::math::Vector::Zero(9);
        state(2) = 0.0;
        state(5) = -1.0;
        state(8) = -1.5;
        gt::analysis::DynamicAnalysisResult result =
            gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
        for (const QString& warning : result.warnings) {
            out << "warning," << warning << "\n";
        }
        if (!result.completed || result.steps.empty()) {
            out << "case1,run_failed\n";
            pass = false;
        } else {
            const auto& lastStep = result.steps.back();
            const double dropA = std::abs(lastStep.displacement(5) - (-1.0));
            const double dropC = std::abs(lastStep.displacement(8) - (-1.5));
            const double vEnd = std::max(std::abs(lastStep.velocity(5)),
                                         std::abs(lastStep.velocity(8)));
            const bool ok = dropA < 2.0e-3 && dropC < 2.0e-3 && vEnd < 2.0e-3;
            out << "case1_stick,dropA," << dropA << ",dropC," << dropC << ",vEnd," << vEnd
                << "," << (ok ? "OK" : "FAIL") << "\n";
            pass = pass && ok;
        }
    }

    // ② 滑动：m2/m1 = 6 > e^{μπ}，贴锥面滑动，a = g(m2 − k·m1)/(m2 + k·m1)。
    {
        const double massA = 10.0;
        const double massC = 60.0;
        const double totalTime = 0.5;
        const double analyticAccel =
            gravity * (massC - capstanScale * massA) / (massC + capstanScale * massA);
        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("impact");
        options.totalTime = totalTime;
        options.timeStep = dt;
        options.massModel = QStringLiteral("lumped");
        options.dampingRatio = 0.0;
        options.outputEveryNSteps = 1;
        options.storeDeformedNodeTables = false;
        const gt::analysis::SolverTables tables = makeTables(massA, massC, &options);

        gt::math::Vector state = gt::math::Vector::Zero(9);
        state(5) = -1.0;
        state(8) = -1.5;
        gt::analysis::DynamicAnalysisResult result =
            gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
        for (const QString& warning : result.warnings) {
            out << "warning," << warning << "\n";
        }
        if (!result.completed || result.steps.empty()) {
            out << "case2,run_failed\n";
            pass = false;
        } else {
            const auto& lastStep = result.steps.back();
            const double vDownC = -lastStep.velocity(8);
            const double vUpA = lastStep.velocity(5);
            const double analyticSpeed = analyticAccel * totalTime;
            const double errC = std::abs(vDownC - analyticSpeed) / analyticSpeed;
            const double errA = std::abs(vUpA - analyticSpeed) / analyticSpeed;
            std::unordered_map<int, double> effectiveRestByElementId;
            for (std::size_t idx = 0;
                 idx < result.frictionSegmentElementIds.size()
                 && idx < lastStep.frictionSegmentRestLengths.size();
                 ++idx) {
                effectiveRestByElementId[result.frictionSegmentElementIds[idx]] =
                    lastStep.frictionSegmentRestLengths[idx];
            }
            const bool restLayoutOk = effectiveRestByElementId.size() == 2
                                      && effectiveRestByElementId.count(101) > 0
                                      && effectiveRestByElementId.count(102) > 0
                                      && effectiveRestByElementId[101] > 0.0
                                      && effectiveRestByElementId[102] > 0.0;
            const double baseRestSum = tables.elementTable(0, 4) + tables.elementTable(1, 4);
            const double effectiveRestSum = restLayoutOk
                                                ? effectiveRestByElementId[101]
                                                      + effectiveRestByElementId[102]
                                                : 0.0;
            const double restSumError = std::abs(effectiveRestSum - baseRestSum);
            const double maxRestChange = restLayoutOk
                                             ? std::max(std::abs(effectiveRestByElementId[101]
                                                                 - tables.elementTable(0, 4)),
                                                        std::abs(effectiveRestByElementId[102]
                                                                 - tables.elementTable(1, 4)))
                                             : 0.0;
            std::unordered_map<int, double> initialRestByElementId;
            const auto& initialStep = result.steps.front();
            for (std::size_t idx = 0;
                 idx < result.frictionSegmentElementIds.size()
                 && idx < initialStep.frictionSegmentRestLengths.size();
                 ++idx) {
                initialRestByElementId[result.frictionSegmentElementIds[idx]] =
                    initialStep.frictionSegmentRestLengths[idx];
            }
            // A 6:1 preload lies outside the initial friction cone. At t=0
            // the massless guide must already transfer material. Independently
            // check both span strains, the capstan equality and the stock.
            const double ab0 = initialRestByElementId[101], bc0 = initialRestByElementId[102];
            const double tAB = axialRigidity * ((state.segment<3>(3) - state.head<3>()).norm() / ab0 - 1.);
            const double tBC = axialRigidity * ((state.segment<3>(6) - state.head<3>()).norm() / bc0 - 1.);
            const bool initialRestOk = initialStep.frictionContacts.size() == 1
                && ab0 > 0. && bc0 > 0. && tAB > 0.
                && std::abs(ab0 + bc0 - baseRestSum) < 1.e-12
                && std::abs(tBC / tAB - capstanScale) < 1.e-8
                && std::abs(initialStep.frictionContacts.front().slip
                            - (tables.elementTable(0, 4) - ab0)) < 1.e-12;
            const bool frameStateOk = restLayoutOk && initialRestOk && restSumError <= 1.0e-10
                                      && maxRestChange > 1.0e-3;
            gt::analysis::SolverTables frameTables = tables;
            std::vector<int> frictionFrameRows;
            QString frameError;
            const bool frameMapOk =
                gt::analysis::DynamicAnalysisService::buildFrictionFrameRowMap(
                    result, tables, &frictionFrameRows, &frameError);
            const bool frameApplyOk =
                frameMapOk
                && gt::analysis::DynamicAnalysisService::applyFrictionFrameRestLengths(
                    frictionFrameRows, lastStep, &frameTables, &frameError);
            double frameForceRelativeError = std::numeric_limits<double>::infinity();
            double staleForceDifference = 0.0;
            bool frameForceValuesOk = false;
            if (frameApplyOk) {
                const gt::analysis::CasadiEquilibriumSystem frameSystem =
                    gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
                const gt::analysis::FormFindingResult frame =
                    gt::analysis::buildResultFrame(frameTables,
                                                   frameSystem.coordinateFunction,
                                                   lastStep.displacement,
                                                   result.dofNumber);
                const gt::math::Vector3 pointB = lastStep.displacement.segment<3>(0);
                const gt::math::Vector3 pointA = lastStep.displacement.segment<3>(3);
                const gt::math::Vector3 pointC = lastStep.displacement.segment<3>(6);
                const std::array<double, 2> currentLengths = {
                    (pointA - pointB).norm(), (pointB - pointC).norm()};
                double maxForceError = 0.0;
                double maxForceScale = 1.0;
                frameForceValuesOk = frame.elementForces.size() == 2;
                for (int elementIndex = 0; elementIndex < 2; ++elementIndex) {
                    const double effectiveRestLength =
                        frameTables.elementTable(elementIndex, 4);
                    const double expectedForce = axialRigidity / effectiveRestLength
                                                 * (currentLengths[elementIndex]
                                                    - effectiveRestLength);
                    const double frameForce = frame.elementForces.size() >
                                                      static_cast<std::size_t>(elementIndex)
                                                  ? frame.elementForces[elementIndex]
                                                  : std::numeric_limits<double>::quiet_NaN();
                    if (!std::isfinite(frameForce) || !std::isfinite(expectedForce)) {
                        frameForceValuesOk = false;
                        break;
                    }
                    const double staleRestLength = tables.elementTable(elementIndex, 4);
                    const double staleForce = axialRigidity / staleRestLength
                                              * (currentLengths[elementIndex]
                                                 - staleRestLength);
                    maxForceError = std::max(maxForceError,
                                             std::abs(frameForce - expectedForce));
                    maxForceScale = std::max(maxForceScale, std::abs(expectedForce));
                    staleForceDifference = std::max(staleForceDifference,
                                                    std::abs(staleForce - expectedForce));
                }
                frameForceRelativeError = maxForceError / maxForceScale;
            }
            const bool frameForceOk = frameApplyOk && frameForceValuesOk
                                      && frameForceRelativeError <= 1.0e-10
                                      && staleForceDifference > 1.0e3;
            const bool ok = errC < 0.05 && errA < 0.05 && frameStateOk && frameForceOk;
            out << "case2_slip,vDownC," << vDownC << ",vUpA," << vUpA << ",analyticV,"
                << analyticSpeed << ",relErrC," << errC << ",relErrA," << errA
                << ",frameRestCount," << lastStep.frictionSegmentRestLengths.size()
                << ",restSumError," << restSumError << ",maxRestChange," << maxRestChange
                << ",frameForceRelError," << frameForceRelativeError
                << ",staleForceDifference," << staleForceDifference << ","
                << (ok ? "OK" : "FAIL") << "\n";
            if (!frameError.isEmpty()) {
                out << "case2_frame_error," << frameError << "\n";
            }
            pass = pass && ok;
        }
    }

    // ③ 无摩擦连续索静力平衡态 -> 动力摩擦分段：按平衡态段长比例烘焙总原长，
    // 保证拆段前后的统一轴力不跳变。
    {
        gt::model::GuiModel sourceModel;
        const auto addPoint = [&sourceModel](const QString& name, const QVector3D& coord) {
            const int nodeId = sourceModel.addSingleNode(name, coord);
            const gt::model::GeneralizedNode* node = sourceModel.findGeneralizedNode(nodeId);
            return node != nullptr && !node->subnodes.empty() ? node->subnodes.front().id : 0;
        };
        const int a = addPoint(QStringLiteral("A"), QVector3D(0.0f, 0.0f, 0.0f));
        const int b = addPoint(QStringLiteral("B"), QVector3D(1.0f, 0.0f, 0.0f));
        const int c = addPoint(QStringLiteral("C"), QVector3D(2.0f, 0.0f, 0.0f));
        QString buildError;
        const int cableId = sourceModel.addElement(QStringLiteral("rebase-cable"),
                                                   std::vector<int>{a, b, c},
                                                   1,
                                                   QStringLiteral("Cable"),
                                                   axialRigidity,
                                                   2.0,
                                                   0.0,
                                                   1.0e-3,
                                                   &buildError);
        const auto selfWeightForcesBySubnode = [](const gt::model::GuiModel& model) {
            std::set<int> groupIds;
            for (const auto& group : model.loadGroups()) {
                if (group.autoGenerated
                    || group.name.trimmed().compare(QStringLiteral("self-weight"),
                                                    Qt::CaseInsensitive)
                           == 0) {
                    groupIds.insert(group.id);
                }
            }
            std::map<int, gt::math::Vector3> forces;
            for (const auto& load : model.loads()) {
                if (groupIds.count(load.groupId) > 0) {
                    auto [it, inserted] =
                        forces.try_emplace(load.targetSubnodeId, gt::math::Vector3::Zero());
                    (void)inserted;
                    it->second += load.preciseForce;
                }
            }
            return forces;
        };
        bool sourceMoved = cableId > 0;
        if (sourceMoved) {
            const gt::model::Subnode* moving = sourceModel.findSubnode(a);
            sourceMoved = moving != nullptr
                          && sourceModel.updateSubnode(a,
                                                       moving->name,
                                                       QVector3D(-0.1f, 0.0f, 0.0f),
                                                       moving->active);
        }
        const auto sourceSelfWeight = selfWeightForcesBySubnode(sourceModel);
        gt::model::GuiModel segmentedModel;
        std::vector<gt::analysis::FrictionalCableDefinition> cables;
        QString prepareError;
        const bool prepared = sourceMoved
                        && gt::analysis::StaticFrictionAnalysisService::prepareDynamicFrictionModel(
                            sourceModel, mu, &segmentedModel, &cables, &prepareError);
        int bakedSegments = 0;
        QString bakeError;
        const bool baked = prepared
                           && gt::analysis::StaticFrictionAnalysisService::
                               bakeDynamicFrictionRestLengthsAtEquilibrium(&segmentedModel,
                                                                           &cables,
                                                                           nullptr,
                                                                           &bakedSegments,
                                                                           &bakeError);
        double totalRest = 0.0;
        double minForce = std::numeric_limits<double>::infinity();
        double maxForce = -std::numeric_limits<double>::infinity();
        double expectedForce = 0.0;
        if (baked && cables.size() == 1) {
            const auto& cable = cables.front();
            double totalCurrent = 0.0;
            for (std::size_t idx = 0; idx < cable.referenceRestLengths.size(); ++idx) {
                const double currentLength = segmentedModel.sequenceLengthPrecise(
                    std::vector<int>{cable.subnodeIds[idx], cable.subnodeIds[idx + 1]});
                const double restLength = cable.referenceRestLengths[idx];
                const double force = axialRigidity / restLength * (currentLength - restLength);
                totalCurrent += currentLength;
                totalRest += restLength;
                minForce = std::min(minForce, force);
                maxForce = std::max(maxForce, force);
            }
            expectedForce = axialRigidity / totalRest * (totalCurrent - totalRest);
        }
        const double forceSpread = maxForce - minForce;
        const auto bakedSelfWeight = selfWeightForcesBySubnode(segmentedModel);
        double selfWeightError = sourceSelfWeight.size() == bakedSelfWeight.size()
                                     ? 0.0
                                     : std::numeric_limits<double>::infinity();
        if (std::isfinite(selfWeightError)) {
            for (const auto& [subnodeId, sourceForce] : sourceSelfWeight) {
                const auto bakedIt = bakedSelfWeight.find(subnodeId);
                if (bakedIt == bakedSelfWeight.end()) {
                    selfWeightError = std::numeric_limits<double>::infinity();
                    break;
                }
                selfWeightError = std::max(selfWeightError,
                                           (bakedIt->second - sourceForce).norm());
            }
        }
        const bool zeroSlip = baked && cables.size() == 1
                              && std::all_of(cables.front().contacts.begin(),
                                             cables.front().contacts.end(),
                                             [](const auto& contact) {
                                                 return contact.slip == 0.0;
                                             });
        const bool ok = baked && bakedSegments == 2 && std::abs(totalRest - 2.0) <= 1.0e-12
                        && forceSpread <= 1.0e-8 * std::max(1.0, std::abs(expectedForce))
                        && std::abs(0.5 * (minForce + maxForce) - expectedForce)
                               <= 1.0e-8 * std::max(1.0, std::abs(expectedForce))
                        && selfWeightError <= 1.0e-12
                        && zeroSlip;
        out << "case3_equilibrium_restlength_bake,totalRest," << totalRest
            << ",expectedForce," << expectedForce << ",forceSpread," << forceSpread
            << ",selfWeightError," << selfWeightError << ",segments," << bakedSegments
            << "," << (ok ? "OK" : "FAIL") << "\n";
        if (!ok && !buildError.isEmpty()) out << "case3_error," << buildError << "\n";
        if (!ok && !prepareError.isEmpty()) out << "case3_error," << prepareError << "\n";
        if (!ok && !bakeError.isEmpty()) out << "case3_error," << bakeError << "\n";
        pass = pass && ok;
    }

    // ④ 摩擦静力 slip 烘焙：L0_i = L0_i(ref) + s_{i-1} - s_i，随后从零 slip 起步。
    {
        gt::model::GuiModel sourceModel;
        std::vector<int> subnodeIds;
        for (int idx = 0; idx < 4; ++idx) {
            const int nodeId = sourceModel.addSingleNode(
                QStringLiteral("S%1").arg(idx + 1), QVector3D(static_cast<float>(idx), 0.0f, 0.0f));
            const gt::model::GeneralizedNode* node = sourceModel.findGeneralizedNode(nodeId);
            subnodeIds.push_back(node != nullptr && !node->subnodes.empty()
                                     ? node->subnodes.front().id
                                     : 0);
        }
        QString buildError;
        const int cableId = sourceModel.addElement(QStringLiteral("slip-bake-cable"),
                                                   subnodeIds,
                                                   1,
                                                   QStringLiteral("Cable"),
                                                   axialRigidity,
                                                   3.0,
                                                   0.0,
                                                   0.0,
                                                   &buildError);
        gt::model::GuiModel segmentedModel;
        std::vector<gt::analysis::FrictionalCableDefinition> cables;
        QString prepareError;
        const bool prepared = cableId > 0
                              && gt::analysis::StaticFrictionAnalysisService::prepareDynamicFrictionModel(
                                  sourceModel, mu, &segmentedModel, &cables, &prepareError);
        gt::analysis::AnalysisTask::StaticFrictionStepResult frictionState;
        for (int contactIdx = 0; contactIdx < 2; ++contactIdx) {
            gt::analysis::AnalysisTask::StaticFrictionContactResult contact;
            contact.elementId = cableId;
            contact.contactIndex = contactIdx + 1;
            contact.slip = contactIdx == 0 ? 0.1 : -0.05;
            frictionState.contacts.push_back(contact);
        }
        int bakedSegments = 0;
        QString bakeError;
        const bool baked = prepared
                           && gt::analysis::StaticFrictionAnalysisService::
                               bakeDynamicFrictionRestLengthsAtEquilibrium(&segmentedModel,
                                                                           &cables,
                                                                           &frictionState,
                                                                           &bakedSegments,
                                                                           &bakeError,
                                                                           &sourceModel);
        const std::array<double, 3> expected{0.9, 1.15, 0.95};
        double maxError = std::numeric_limits<double>::infinity();
        bool zeroSlip = false;
        if (baked && cables.size() == 1 && cables.front().referenceRestLengths.size() == expected.size()) {
            maxError = 0.0;
            for (std::size_t idx = 0; idx < expected.size(); ++idx) {
                maxError = std::max(maxError,
                                    std::abs(cables.front().referenceRestLengths[idx] - expected[idx]));
            }
            zeroSlip = std::all_of(cables.front().contacts.begin(),
                                   cables.front().contacts.end(),
                                   [](const auto& contact) { return contact.slip == 0.0; });
        }
        const bool ok = baked && bakedSegments == 3 && maxError <= 1.0e-12 && zeroSlip;
        out << "case4_static_slip_bake,maxError," << maxError << ",segments," << bakedSegments
            << "," << (ok ? "OK" : "FAIL") << "\n";
        if (!ok && !buildError.isEmpty()) out << "case4_error," << buildError << "\n";
        if (!ok && !prepareError.isEmpty()) out << "case4_error," << prepareError << "\n";
        if (!ok && !bakeError.isEmpty()) out << "case4_error," << bakeError << "\n";
        pass = pass && ok;
    }

    // ⑤ 在可滑移连续索的第 1 段收索。两段间的滑移只转移原长，
    // 总原长增量必须等于驱动量。输出跨步时耗能仍应逐帧单调。
    {
        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("driven");
        options.totalTime = 40 * dt;
        options.timeStep = dt;
        options.outputEveryNSteps = 4;
        options.massModel = QStringLiteral("lumped");
        const auto tables = makeTables(10.0, 60.0, &options);
        gt::analysis::DrivenCableSchedule drive;
        drive.elementId = 101;
        drive.duration = options.totalTime;
        drive.deltaLength = -1.0e-3;
        options.cableDrives.push_back(drive);
        auto state = gt::math::Vector::Zero(9).eval();
        state(5) = -1.0;
        state(8) = -1.5;
        bool ok = false;
        double maxLengthError = 0., work = 0., slip = 0.;
        try {
            const auto result = gt::analysis::DynamicAnalysisService::analyze(tables, state, options);
            const double initial = tables.elementTable(0,4) + tables.elementTable(1,4);
            ok = result.completed && result.steps.size() > 2;
            for (const auto& step : result.steps) {
                if (step.frictionContacts.size() != 1 || step.frictionSegmentRestLengths.size() != 2) {
                    ok = false;
                    break;
                }
                const auto& c = step.frictionContacts.front();
                const auto& lengths = step.frictionSegmentRestLengths;
                const double expected = initial + gt::analysis::drivenCableDeltaAt(drive, step.time);
                const double error = std::abs(lengths[0] + lengths[1] - expected);
                maxLengthError = std::max(maxLengthError, error);
                ok = ok && error <= 1.e-10 && lengths[0] > 0. && lengths[1] > 0.
                     && c.dissipatedEnergy >= work - 1.e-12 && c.leftForce > 0. && c.rightForce > 0.;
                work = c.dissipatedEnergy;
                slip = std::max(slip, std::abs(c.slip));
            }
            ok = ok && work > 0. && slip > 1.e-8;
        } catch (const std::exception& ex) {
            out << "case5_error," << QString::fromUtf8(ex.what()) << "\n";
            ok = false;
        }
        out << "case5_drive_friction_overlap,maxLengthError," << maxLengthError
            << ",work_J," << work << ",maxSlip_m," << slip << "," << (ok ? "OK" : "FAIL") << "\n";
        pass = pass && ok;
    }

    // ⑥ 连续索建模分段：新插入点是固定分段点，但原内部过索点必须继续作为
    // 三节点连续子索的内部点，从而保留该点两侧索段之间的滑移自由度。
    {
        gt::model::GuiModel model;
        const auto addPoint = [&model](const QString& name, const QVector3D& coord) {
            const int nodeId = model.addSingleNode(name, coord);
            const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
            return node != nullptr && !node->subnodes.empty() ? node->subnodes.front().id : 0;
        };
        const int a = addPoint(QStringLiteral("divide-A"), QVector3D(0.0f, 0.0f, 0.0f));
        const int b = addPoint(QStringLiteral("divide-B"), QVector3D(1.0f, 0.0f, 0.0f));
        const int c = addPoint(QStringLiteral("divide-C"), QVector3D(2.0f, 1.0f, 0.0f));
        QString buildError;
        const double originalRestLength = 2.2;
        const int originalId = model.addElement(QStringLiteral("divide-continuous"),
                                                std::vector<int>{a, b, c},
                                                1,
                                                QStringLiteral("Cable"),
                                                axialRigidity,
                                                originalRestLength,
                                                0.0,
                                                0.0,
                                                &buildError);
        const double originalWrapAngle = 0.75;
        const bool frictionUpdateOk =
            model.updateElementFriction(originalId, true, {originalWrapAngle});
        const std::vector<int> dividedIds = model.divideCableElement(originalId, 2);
        int continuousChildCount = 0;
        int preservedSlidingNodeCount = 0;
        bool frictionMetadataOk = true;
        double dividedRestLength = 0.0;
        for (int elementId : dividedIds) {
            const gt::model::Element* element = model.findElement(elementId);
            if (element == nullptr) {
                continue;
            }
            dividedRestLength += element->restLength;
            if (element->subnodeIds.size() == 3) {
                ++continuousChildCount;
                if (element->subnodeIds[1] == b) {
                    ++preservedSlidingNodeCount;
                }
                frictionMetadataOk = frictionMetadataOk && element->frictionEnabled
                                     && element->frictionWrapAngles.size() == 1
                                     && std::abs(element->frictionWrapAngles.front()
                                                 - originalWrapAngle)
                                            <= 1.0e-12;
            } else {
                frictionMetadataOk = frictionMetadataOk && !element->frictionEnabled
                                     && element->frictionWrapAngles.empty();
            }
        }
        gt::model::GuiModel frictionModel;
        std::vector<gt::analysis::FrictionalCableDefinition> frictionCables;
        QString frictionError;
        const bool frictionPrepared =
            gt::analysis::StaticFrictionAnalysisService::prepareDynamicFrictionModel(
                model, mu, &frictionModel, &frictionCables, &frictionError);
        const bool frictionLayoutOk = frictionPrepared && frictionCables.size() == 1
                                      && frictionCables.front().subnodeIds.size() == 3
                                      && frictionCables.front().subnodeIds[1] == b
                                      && frictionCables.front().segmentElementIds.size() == 2
                                      && frictionCables.front().contacts.size() == 1;
        const bool ok = originalId > 0 && frictionUpdateOk
                        && model.findElement(originalId) == nullptr
                        && dividedIds.size() == 3 && continuousChildCount == 1
                        && preservedSlidingNodeCount == 1
                        && std::abs(dividedRestLength - originalRestLength) <= 1.0e-12
                        && frictionMetadataOk && frictionLayoutOk;
        out << "case6_divide_preserves_sliding_node,children," << dividedIds.size()
            << ",continuousChildren," << continuousChildCount
            << ",slidingNodes," << preservedSlidingNodeCount
            << ",restError," << std::abs(dividedRestLength - originalRestLength)
            << ",frictionMetadata," << (frictionMetadataOk ? "OK" : "FAIL")
            << ",frictionCables," << frictionCables.size() << ","
            << (ok ? "OK" : "FAIL") << "\n";
        if (!ok && !buildError.isEmpty()) out << "case6_error," << buildError << "\n";
        if (!ok && !frictionError.isEmpty()) out << "case6_error," << frictionError << "\n";
        pass = pass && ok;
    }

    // ⑦ 一般化分段布局：多个原滑动点和每跨三分时均保留；普通两节点索仍拆成
    // 预期数量的独立两节点子索。
    {
        const auto addPoint = [](gt::model::GuiModel& model,
                                 const QString& name,
                                 const QVector3D& coord) {
            const int nodeId = model.addSingleNode(name, coord);
            const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
            return node != nullptr && !node->subnodes.empty() ? node->subnodes.front().id : 0;
        };

        gt::model::GuiModel continuousModel;
        const int a = addPoint(continuousModel, QStringLiteral("general-A"), QVector3D(0, 0, 0));
        const int b = addPoint(continuousModel, QStringLiteral("general-B"), QVector3D(1, 0, 0));
        const int c = addPoint(continuousModel, QStringLiteral("general-C"), QVector3D(2, 1, 0));
        const int d = addPoint(continuousModel, QStringLiteral("general-D"), QVector3D(3, 1, 0));
        QString continuousError;
        const double continuousRestLength = 3.5;
        const int continuousId = continuousModel.addElement(QStringLiteral("general-continuous"),
                                                            {a, b, c, d},
                                                            1,
                                                            QStringLiteral("Cable"),
                                                            axialRigidity,
                                                            continuousRestLength,
                                                            0.0,
                                                            0.0,
                                                            &continuousError);
        const bool frictionUpdateOk =
            continuousModel.updateElementFriction(continuousId, true, {0.25, 0.5});
        gt::model::ItemGroup sourceGroup;
        sourceGroup.id = 1;
        sourceGroup.name = QStringLiteral("divide-source-group");
        sourceGroup.objectType = QStringLiteral("element");
        sourceGroup.memberIds = {continuousId};
        continuousModel.setElementGroups({sourceGroup});
        const std::vector<int> continuousChildren =
            continuousModel.divideCableElement(continuousId, 3);
        int slidingChildCount = 0;
        bool slidingIdsOk = true;
        bool wrapAnglesOk = true;
        double continuousRestSum = 0.0;
        for (int childId : continuousChildren) {
            const gt::model::Element* child = continuousModel.findElement(childId);
            if (child == nullptr) {
                slidingIdsOk = false;
                continue;
            }
            continuousRestSum += child->restLength;
            if (child->subnodeIds.size() == 3) {
                ++slidingChildCount;
                const int slidingId = child->subnodeIds[1];
                slidingIdsOk = slidingIdsOk && (slidingId == b || slidingId == c);
                const double expectedAngle = slidingId == b ? 0.25 : 0.5;
                wrapAnglesOk = wrapAnglesOk && child->frictionEnabled
                               && child->frictionWrapAngles.size() == 1
                               && std::abs(child->frictionWrapAngles.front() - expectedAngle)
                                      <= 1.0e-12;
            } else {
                slidingIdsOk = slidingIdsOk && child->subnodeIds.size() == 2;
                wrapAnglesOk = wrapAnglesOk && !child->frictionEnabled
                               && child->frictionWrapAngles.empty();
            }
        }
        const gt::model::ItemGroup* remappedGroup = continuousModel.findElementGroup(1);
        bool groupRemapOk = remappedGroup != nullptr
                            && remappedGroup->memberIds.size() == continuousChildren.size()
                            && std::find(remappedGroup->memberIds.begin(),
                                         remappedGroup->memberIds.end(),
                                         continuousId)
                                   == remappedGroup->memberIds.end();
        if (remappedGroup != nullptr) {
            for (int childId : continuousChildren) {
                groupRemapOk = groupRemapOk
                               && std::find(remappedGroup->memberIds.begin(),
                                            remappedGroup->memberIds.end(),
                                            childId)
                                      != remappedGroup->memberIds.end();
            }
        }

        gt::model::GuiModel ordinaryModel;
        const int p = addPoint(ordinaryModel, QStringLiteral("ordinary-P"), QVector3D(0, 0, 0));
        const int q = addPoint(ordinaryModel, QStringLiteral("ordinary-Q"), QVector3D(2, 0, 0));
        QString ordinaryError;
        const double ordinaryRestLength = 2.4;
        const int ordinaryId = ordinaryModel.addElement(QStringLiteral("ordinary-cable"),
                                                        {p, q},
                                                        1,
                                                        QStringLiteral("Cable"),
                                                        axialRigidity,
                                                        ordinaryRestLength,
                                                        0.0,
                                                        0.0,
                                                        &ordinaryError);
        const std::vector<int> ordinaryChildren = ordinaryModel.divideCableElement(ordinaryId, 3);
        bool ordinaryLayoutOk = ordinaryChildren.size() == 3;
        double ordinaryRestSum = 0.0;
        for (int childId : ordinaryChildren) {
            const gt::model::Element* child = ordinaryModel.findElement(childId);
            ordinaryLayoutOk = ordinaryLayoutOk && child != nullptr
                               && child->subnodeIds.size() == 2;
            if (child != nullptr) {
                ordinaryRestSum += child->restLength;
            }
        }

        const bool ok = continuousId > 0 && ordinaryId > 0 && frictionUpdateOk
                        && continuousChildren.size() == 7 && slidingChildCount == 2
                        && slidingIdsOk && wrapAnglesOk && groupRemapOk
                        && std::abs(continuousRestSum - continuousRestLength) <= 1.0e-12
                        && ordinaryLayoutOk
                        && std::abs(ordinaryRestSum - ordinaryRestLength) <= 1.0e-12;
        out << "case7_divide_general_layout,continuousChildren,"
            << continuousChildren.size() << ",slidingChildren," << slidingChildCount
            << ",groupRemap," << (groupRemapOk ? "OK" : "FAIL")
            << ",continuousRestError,"
            << std::abs(continuousRestSum - continuousRestLength)
            << ",ordinaryChildren," << ordinaryChildren.size() << ",ordinaryRestError,"
            << std::abs(ordinaryRestSum - ordinaryRestLength) << ","
            << (ok ? "OK" : "FAIL") << "\n";
        if (!ok && !continuousError.isEmpty()) out << "case7_error," << continuousError << "\n";
        if (!ok && !ordinaryError.isEmpty()) out << "case7_error," << ordinaryError << "\n";
        pass = pass && ok;
    }

    out << "RESULT," << (pass ? "PASS" : "FAIL") << "\n";
    return pass ? 0 : 1;
}

// 导出动力时程（初速度自由振动）供 OpenSees 对比：从找形平衡态出发，给质量最大的
// 自由节点一个竖向初速度，集总质量 + Newmark 平均加速度。输出监测点位移时程、集总
// 节点质量、元数据，供 opensees_dynamic_compare.py 复现同一时程。
// 用法：cgcs --diagnose-dynamic-export <project.cgcs> <outdir> [dt=1e-3] [nsteps=400] [vscale=1.0]
int diagnoseDynamicExport(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 4) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-dynamic-export <project.cgcs> <outdir> [dt] [nsteps] [vscale]\n";
        return 64;
    }
    const QString projectPath = positionalArgs.at(2);
    const QString outDir = positionalArgs.at(3);
    const double dt = positionalArgs.size() >= 5 ? std::max(1.0e-9, positionalArgs.at(4).toDouble()) : 1.0e-3;
    const int nsteps = positionalArgs.size() >= 6 ? std::max(1, positionalArgs.at(5).toInt()) : 400;
    const double vscale = positionalArgs.size() >= 7 ? positionalArgs.at(6).toDouble() : 1.0;

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baseModel;
    QString baseError;
    if (!resolveDiagnosticStaticBase(workspace, &baseResult, &baseModel, &baseError)) {
        QTextStream(stderr) << "Failed to resolve static base: " << baseError << "\n";
        return 3;
    }

    // 在带载平衡态附近做自由振动：两边都在存储几何上加同样的装配节点载、静力解到同一平衡
    // （该平衡 OpenSees 静力对比已验证到 ~1e-9），再切瞬态加初速度扰动，避免大幅非线性。
    // 求解设置照搬 --diagnose-static-runtime（用任务自带 activeLoadGroupIds + 平衡基初值，约 8 迭代收敛）。
    const gt::analysis::AnalysisTask* staticTask = firstStaticTask(workspace.analysisTaskState);
    gt::analysis::FormFindingOptions ffOptions =
        staticTask != nullptr ? staticTask->options : gt::analysis::defaultStaticOptions();
    ffOptions.solverAlgorithm = QStringLiteral("improved_lm");
    ffOptions.maxIterations = 500;
    ffOptions.considerLoads =
        staticTask != nullptr && staticTask->options.considerLoads
        && !staticTask->options.activeLoadGroupIds.empty();
    ffOptions.iterationCallback = {};
    ffOptions.stageCallback = {};
    {
        const gt::analysis::SolverTables previewTables =
            gt::analysis::FormFindingModelBuilder::build(baseModel, ffOptions);
        const gt::math::Vector rebasedInitial =
            rebaseDiagnosticFormFindingState(baseResult, previewTables);
        if (rebasedInitial.size() > 0) {
            ffOptions.initialGuess = rebasedInitial;
        }
    }
    const gt::analysis::FormFindingResult fr =
        gt::analysis::FormFindingService::run(baseModel, ffOptions);
    if (fr.exitFlag <= 0) {
        QTextStream(stderr) << "Loaded equilibrium solve did not converge (exitFlag="
                            << fr.exitFlag << ").\n";
    }
    const gt::analysis::SolverTables& tables = fr.tables;
    const gt::math::Vector eqState = fr.solution;

    // 集总质量对角。
    gt::analysis::ModalMassOptions massOptions;
    massOptions.massModel = QStringLiteral("lumped");
    const gt::analysis::ModalMassSystem massSystem =
        gt::analysis::ModalMassMatrixBuilder::build(tables, massOptions);
    const int dofNumber = massSystem.dofNumber;
    const gt::math::Vector q0 = eqState.head(dofNumber);
    gt::math::Vector massDiag;
    if (massSystem.sparseMassMatrixFunction) {
        massDiag = massSystem.sparseMassMatrixFunction(q0).diagonal();
    } else if (massSystem.massMatrixFunction) {
        massDiag = massSystem.massMatrixFunction(q0).diagonal();
    } else {
        QTextStream(stderr) << "No mass matrix function.\n";
        return 4;
    }

    // 固定（支座）子节点集合。
    std::set<int> fixedSubnodes;
    for (const gt::model::Constraint& constraint : baseModel.constraints()) {
        if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
            || constraint.subnodeIds.empty()) {
            continue;
        }
        if (constraint.fixedTranslations[0] && constraint.fixedTranslations[1]
            && constraint.fixedTranslations[2]) {
            for (int sid : constraint.subnodeIds) {
                fixedSubnodes.insert(sid);
            }
        }
    }

    // 子节点 → 平动 dof 基址（按 BodyRecord.baseIndex；6-dof 梁节点与 3-dof 节点排布不同，
    // 不能假设 3*(solverId-1)）。
    std::unordered_map<int, int> subnodeToBase;
    for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0 || record.baseIndex + 2 >= massDiag.size()) {
            continue;
        }
        for (int ownedId : record.ownedSubnodeIds) {
            if (ownedId > 0) {
                subnodeToBase[ownedId] = record.baseIndex;
            }
        }
    }

    // 监测点：竖向集总质量最大的自由节点。
    int monitorSubnodeId = -1;
    int monitorBase = -1;
    double bestMass = -1.0;
    for (const auto& entry : subnodeToBase) {
        const int subnodeId = entry.first;
        const int baseIdx = entry.second;
        if (fixedSubnodes.count(subnodeId) > 0) {
            continue;
        }
        if (massDiag(baseIdx + 2) > bestMass) {
            bestMass = massDiag(baseIdx + 2);
            monitorSubnodeId = subnodeId;
            monitorBase = baseIdx;
        }
    }
    if (monitorBase < 0) {
        QTextStream(stderr) << "No free node to monitor.\n";
        return 5;
    }

    gt::analysis::DynamicAnalysisOptions options;
    options.integrator = gt::analysis::DynamicIntegrator::Newmark;
    options.newmarkGamma = 0.5;
    options.newmarkBeta = 0.25;
    options.massModel = QStringLiteral("lumped");
    options.timeStep = dt;
    options.totalTime = dt * static_cast<double>(nsteps);
    options.maxNewtonIterations = 30;
    options.autoResidualTolerance = true;
    options.outputEveryNSteps = 1;
    options.initialCondition.nodalVelocities.push_back(
        {static_cast<double>(monitorSubnodeId), 0.0, 0.0, vscale});

    const gt::analysis::DynamicAnalysisResult dyn =
        gt::analysis::DynamicAnalysisService::analyze(tables, eqState, options);

    QDir().mkpath(outDir);
    const int base = monitorBase;

    // 监测点位移时程（相对平衡态）。
    {
        QFile file(outDir + QStringLiteral("/cgcs_dyn_history.csv"));
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            QTextStream(stderr) << "Cannot write history file.\n";
            return 6;
        }
        QTextStream out(&file);
        out.setRealNumberNotation(QTextStream::ScientificNotation);
        out.setRealNumberPrecision(12);
        out << "step,time,ux,uy,uz\n";
        for (const gt::analysis::DynamicStepState& s : dyn.steps) {
            if (s.displacement.size() < base + 3) {
                continue;
            }
            out << s.index << "," << s.time << ","
                << (s.displacement(base + 0) - q0(base + 0)) << ","
                << (s.displacement(base + 1) - q0(base + 1)) << ","
                << (s.displacement(base + 2) - q0(base + 2)) << "\n";
        }
    }

    // 集总节点质量（平动 3 分量）。
    {
        QFile file(outDir + QStringLiteral("/cgcs_dyn_mass.csv"));
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            return 6;
        }
        QTextStream out(&file);
        out.setRealNumberNotation(QTextStream::ScientificNotation);
        out.setRealNumberPrecision(12);
        out << "subnodeId,mx,my,mz,mrx,mry,mrz\n";
        for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
            const int b = record.baseIndex;
            if (b < 0 || b + 2 >= massDiag.size()) {
                continue;
            }
            const bool sixDof = (record.solverType == 3 || record.solverType == 6)
                                && b + 5 < massDiag.size();
            const double mrx = sixDof ? massDiag(b + 3) : 0.0;
            const double mry = sixDof ? massDiag(b + 4) : 0.0;
            const double mrz = sixDof ? massDiag(b + 5) : 0.0;
            for (int ownedId : record.ownedSubnodeIds) {
                if (ownedId > 0) {
                    out << ownedId << "," << massDiag(b + 0) << "," << massDiag(b + 1) << ","
                        << massDiag(b + 2) << "," << mrx << "," << mry << "," << mrz << "\n";
                }
            }
        }
    }

    // CGCS 装配的节点载向量（loadTable + momentLoadTable），供 OpenSees 施加同样的等效节点载、
    // 静力预压到同一平衡态（消除荷载建模歧义）。
    {
        QFile file(outDir + QStringLiteral("/cgcs_dyn_loads.csv"));
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            return 6;
        }
        QTextStream out(&file);
        out.setRealNumberNotation(QTextStream::ScientificNotation);
        out.setRealNumberPrecision(12);
        out << "subnodeId,fx,fy,fz,mx,my,mz\n";
        std::unordered_map<int, std::array<double, 6>> nodal;
        const auto solverToSubnode = [&](int solverId) -> int {
            const int idx = solverId - 1;
            if (idx >= 0 && idx < static_cast<int>(tables.solverNodeToSubnodeId.size())) {
                return tables.solverNodeToSubnodeId[static_cast<std::size_t>(idx)];
            }
            return -1;
        };
        for (int row = 0; row < tables.loadTable.rows(); ++row) {
            if (tables.loadTable.cols() < 4) {
                break;
            }
            const int solverId = static_cast<int>(std::llround(tables.loadTable(row, 0)));
            const int subnodeId = solverToSubnode(solverId);
            if (subnodeId < 0) {
                continue;
            }
            auto& v = nodal[subnodeId];
            v[0] += tables.loadTable(row, 1);
            v[1] += tables.loadTable(row, 2);
            v[2] += tables.loadTable(row, 3);
        }
        for (int row = 0; row < tables.momentLoadTable.rows(); ++row) {
            if (tables.momentLoadTable.cols() < 4) {
                break;
            }
            const int solverId = static_cast<int>(std::llround(tables.momentLoadTable(row, 0)));
            const int subnodeId = solverToSubnode(solverId);
            if (subnodeId < 0) {
                continue;
            }
            auto& v = nodal[subnodeId];
            v[3] += tables.momentLoadTable(row, 1);
            v[4] += tables.momentLoadTable(row, 2);
            v[5] += tables.momentLoadTable(row, 3);
        }
        for (const auto& entry : nodal) {
            const auto& v = entry.second;
            out << entry.first << "," << v[0] << "," << v[1] << "," << v[2] << "," << v[3] << ","
                << v[4] << "," << v[5] << "\n";
        }
    }

    // 元数据。
    {
        QFile file(outDir + QStringLiteral("/cgcs_dyn_meta.txt"));
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            return 6;
        }
        QTextStream out(&file);
        out.setRealNumberNotation(QTextStream::ScientificNotation);
        out.setRealNumberPrecision(12);
        out << "project," << projectPath << "\n";
        out << "dt," << dt << "\n";
        out << "nsteps," << nsteps << "\n";
        out << "gamma," << options.newmarkGamma << "\n";
        out << "beta," << options.newmarkBeta << "\n";
        out << "massModel,lumped\n";
        out << "monitorSubnodeId," << monitorSubnodeId << "\n";
        out << "vx0,0\n";
        out << "vy0,0\n";
        out << "vz0," << vscale << "\n";
        out << "dofNumber," << dyn.dofNumber << "\n";
        out << "constraintNumber," << dyn.constraintNumber << "\n";
        out << "completedSteps," << dyn.completedSteps << "\n";
    }

    QTextStream sout(stdout);
    sout << "exported," << outDir << "\n";
    sout << "monitorSubnodeId," << monitorSubnodeId << ",monitorMassZ," << bestMass << "\n";
    sout << "dof," << dyn.dofNumber << ",constraints," << dyn.constraintNumber
         << ",steps," << dyn.completedSteps << "\n";
    for (const QString& warning : dyn.warnings) {
        sout << "warning," << warning << "\n";
    }
    return 0;
}

// 解析地震波文件 → 加速度时程 (时间s, a_g m/s²)。支持：
//  - 内置/通用 2 列 "time accel"（# 注释跳过，单位 m/s²）；
//  - PEER AT2（含 NPTS=/DT= 头，数据单位 g，自动 ×9.80665 并按 i*dt 生成时间）。
bool parseGroundMotionFile(const QString& path,
                           std::vector<std::array<double, 2>>* accelTable,
                           double* dtOut,
                           QString* errorOut) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (errorOut) *errorOut = QStringLiteral("无法打开地震波文件: %1").arg(path);
        return false;
    }
    const QString content = QString::fromUtf8(file.readAll());
    const QRegularExpression headerRe(
        QStringLiteral("NPTS\\s*=\\s*([0-9]+).*?DT\\s*=\\s*([0-9.eE+-]+)"),
        QRegularExpression::DotMatchesEverythingOption | QRegularExpression::CaseInsensitiveOption);
    const QRegularExpressionMatch headerMatch = headerRe.match(content);
    accelTable->clear();

    if (headerMatch.hasMatch()) {
        // PEER AT2：单位 g。
        const int npts = headerMatch.captured(1).toInt();
        const double dt = headerMatch.captured(2).toDouble();
        const QString after = content.mid(headerMatch.capturedEnd());
        const QRegularExpression numRe(QStringLiteral("[-+]?\\d*\\.\\d+(?:[eE][-+]?\\d+)?"));
        QRegularExpressionMatchIterator it = numRe.globalMatch(after);
        int idx = 0;
        constexpr double kG = 9.80665;
        while (it.hasNext() && idx < npts) {
            const double a = it.next().captured(0).toDouble() * kG;
            accelTable->push_back({idx * dt, a});
            ++idx;
        }
        if (dtOut) *dtOut = dt;
    } else {
        // 2 列 time accel（m/s²）。
        const QStringList lines = content.split(QLatin1Char('\n'));
        for (const QString& raw : lines) {
            const QString line = raw.trimmed();
            if (line.isEmpty() || line.startsWith(QLatin1Char('#'))) {
                continue;
            }
            const QStringList parts = line.split(QRegularExpression(QStringLiteral("[\\s,]+")),
                                                 Qt::SkipEmptyParts);
            if (parts.size() >= 2) {
                bool okT = false, okA = false;
                const double t = parts[0].toDouble(&okT);
                const double a = parts[1].toDouble(&okA);
                if (okT && okA) {
                    accelTable->push_back({t, a});
                }
            }
        }
        if (dtOut) {
            *dtOut = accelTable->size() >= 2 ? ((*accelTable)[1][0] - (*accelTable)[0][0]) : 0.0;
        }
    }
    if (accelTable->size() < 2) {
        if (errorOut) *errorOut = QStringLiteral("地震波文件解析到的点数不足: %1").arg(path);
        return false;
    }
    return true;
}

// 断索动力分析自检：解带载平衡 → 选一根（带自由端、受力）索单元 → 在绝对时刻切断 →
// 对比"无断索基线"与"断索"两次时程的监测点峰值响应，确认切断诚实地激起动力响应且不发散。
// 用法：cgcs --diagnose-cable-rupture <project.cgcs> [elementId=auto] [ruptureTime=auto]
//            [dt=5e-4] [totalTime=0.4]
int diagnoseCableRupture(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-cable-rupture <project.cgcs> [elementId] [ruptureTime] [dt] [totalTime]\n";
        return 64;
    }
    const QString projectPath = positionalArgs.at(2);
    const int requestedElementId = positionalArgs.size() >= 4 ? positionalArgs.at(3).toInt() : -1;
    const double dt = positionalArgs.size() >= 6 && positionalArgs.at(5).toDouble() > 0.0
                          ? positionalArgs.at(5).toDouble()
                          : 5.0e-4;
    const double totalTime = positionalArgs.size() >= 7 && positionalArgs.at(6).toDouble() > 0.0
                                 ? positionalArgs.at(6).toDouble()
                                 : 0.4;
    const double ruptureTime = positionalArgs.size() >= 5 && positionalArgs.at(4).toDouble() > 0.0
                                   ? positionalArgs.at(4).toDouble()
                                   : 0.2 * totalTime;
    const double dampingRatio =
        positionalArgs.size() >= 8 ? std::max(0.0, positionalArgs.at(7).toDouble()) : 0.0;
    const bool withSelfWeight = positionalArgs.size() >= 9 && positionalArgs.at(8).toInt() != 0;

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baseModel;
    QString baseError;
    if (!resolveDiagnosticStaticBase(workspace, &baseResult, &baseModel, &baseError)) {
        QTextStream(stderr) << "Failed to resolve static base: " << baseError << "\n";
        return 3;
    }

    const gt::analysis::AnalysisTask* staticTask = firstStaticTask(workspace.analysisTaskState);
    gt::analysis::FormFindingOptions ffOptions =
        staticTask != nullptr ? staticTask->options : gt::analysis::defaultStaticOptions();
    ffOptions.solverAlgorithm = QStringLiteral("improved_lm");
    ffOptions.maxIterations = 500;
    ffOptions.considerLoads = staticTask != nullptr && staticTask->options.considerLoads
                              && !staticTask->options.activeLoadGroupIds.empty();
    if (withSelfWeight) {
        ffOptions.considerSelfWeight = true; // 自重组由 considerSelfWeight 单独门控（PointLoad 随模型加载已在）
    }
    ffOptions.iterationCallback = {};
    ffOptions.stageCallback = {};
    {
        const gt::analysis::SolverTables previewTables =
            gt::analysis::FormFindingModelBuilder::build(baseModel, ffOptions);
        const gt::math::Vector rebasedInitial =
            rebaseDiagnosticFormFindingState(baseResult, previewTables);
        if (rebasedInitial.size() > 0) {
            ffOptions.initialGuess = rebasedInitial;
        }
    }
    const gt::analysis::FormFindingResult fr =
        gt::analysis::FormFindingService::run(baseModel, ffOptions);
    if (fr.exitFlag <= 0) {
        QTextStream(stderr) << "Loaded equilibrium solve did not converge (exitFlag=" << fr.exitFlag
                            << ").\n";
    }
    const gt::analysis::SolverTables& tables = fr.tables;
    const gt::math::Vector eqState = fr.solution;

    // elementTable 行布局：刚体/超单元行在前、线单元行在后；lineElementIds[i] 对应线单元区第 i 行。
    const int lineRowOffset =
        std::max(0, static_cast<int>(tables.elementTable.rows())
                        - static_cast<int>(tables.lineElementIds.size()));

    // —— 线单元全量转储：按 analysisType 分布 + 列出 type≠0/1（能量循环不处理）的单元 ——
    {
        QTextStream dump(stdout);
        std::map<int, int> typeCount;
        std::vector<int> nonElasticIds; // analysisType ∉ {0,1} 的 GUI 单元 id
        for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
            const int row = lineRowOffset + static_cast<int>(i);
            const int at = static_cast<int>(std::llround(tables.elementTable(row, 1)));
            ++typeCount[at];
            if (at != 0 && at != 1) {
                nonElasticIds.push_back(tables.lineElementIds[i]);
            }
        }
        dump << "dump_lineElementCount," << tables.lineElementIds.size()
             << ",loadTableRows," << tables.loadTable.rows()
             << ",withSelfWeight," << (withSelfWeight ? 1 : 0) << "\n";
        for (const auto& kv : typeCount) {
            dump << "dump_analysisType," << kv.first << ",count," << kv.second << "\n";
        }
        QString ids;
        for (std::size_t k = 0; k < nonElasticIds.size() && k < 40; ++k) {
            ids += QString::number(nonElasticIds[k]) + QStringLiteral(" ");
        }
        dump << "dump_nonElasticElementIds," << ids << "\n";
        dump << "dump_bodyRecordCount," << tables.bodyRecords.size() << "\n";
        std::map<int, int> solverTypeCount;
        for (const gt::analysis::BodyRecord& br : tables.bodyRecords) {
            ++solverTypeCount[br.solverType];
        }
        for (const auto& kv : solverTypeCount) {
            dump << "dump_bodySolverType," << kv.first << ",count," << kv.second << "\n";
        }
    }

    // 固定（全约束支座）子节点集合。
    std::set<int> fixedSubnodes;
    for (const gt::model::Constraint& constraint : baseModel.constraints()) {
        if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
            || constraint.subnodeIds.empty()) {
            continue;
        }
        if (constraint.fixedTranslations[0] && constraint.fixedTranslations[1]
            && constraint.fixedTranslations[2]) {
            for (int sid : constraint.subnodeIds) {
                fixedSubnodes.insert(sid);
            }
        }
    }
    // 子节点 → 平动 dof 基址。
    std::unordered_map<int, int> subnodeToBase;
    for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0) {
            continue;
        }
        for (int ownedId : record.ownedSubnodeIds) {
            if (ownedId > 0) {
                subnodeToBase[ownedId] = record.baseIndex;
            }
        }
    }

    // 选定要切断的索单元与监测自由端节点。
    auto endSubnodesOfRow = [&](int row, int* freeEndSubnode) -> bool {
        if (row < 0 || row >= tables.elementTable.rows() || tables.elementTable.cols() < 6) {
            return false;
        }
        const int nodeCount =
            std::max(0, static_cast<int>(std::llround(tables.elementTable(row, 5))));
        bool anyFree = false;
        for (int idx = 0; idx < nodeCount && 6 + idx < tables.elementTable.cols(); ++idx) {
            const int solverId =
                static_cast<int>(std::llround(tables.elementTable(row, 6 + idx)));
            if (solverId >= 1 && solverId <= static_cast<int>(tables.solverNodeToSubnodeId.size())) {
                const int subId = tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverId - 1)];
                if (fixedSubnodes.count(subId) == 0 && subnodeToBase.count(subId) > 0) {
                    anyFree = true;
                    if (freeEndSubnode != nullptr && *freeEndSubnode < 0) {
                        *freeEndSubnode = subId;
                    }
                }
            }
        }
        return anyFree;
    };

    int chosenElementId = -1;
    int monitorSubnode = -1;
    if (requestedElementId > 0) {
        for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
            if (tables.lineElementIds[i] == requestedElementId) {
                chosenElementId = requestedElementId;
                int freeEnd = -1;
                endSubnodesOfRow(lineRowOffset + static_cast<int>(i), &freeEnd);
                monitorSubnode = freeEnd;
                break;
            }
        }
        if (chosenElementId < 0) {
            QTextStream(stderr) << "Requested elementId " << requestedElementId
                                << " is not a line element in the model.\n";
            return 4;
        }
    } else {
        // 自动：选第一根 type1 弹性索（EA>0）且至少一端自由的单元。
        for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
            const int row = lineRowOffset + static_cast<int>(i);
            const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
            const double ea = tables.elementTable(row, 2);
            int freeEnd = -1;
            if ((elemType == 1 && ea > 0.0) || elemType == 0) {
                if (endSubnodesOfRow(row, &freeEnd) && freeEnd > 0) {
                    chosenElementId = tables.lineElementIds[i];
                    monitorSubnode = freeEnd;
                    break;
                }
            }
        }
        if (chosenElementId < 0) {
            QTextStream(stderr) << "No tensioned cable with a free end node found to rupture.\n";
            return 5;
        }
    }

    // —— 断索可观测性诊断：端节点约束状态 + 直接计算"自由 dof 上释放的力" ——
    int chosenRow = -1;
    for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
        if (tables.lineElementIds[i] == chosenElementId) {
            chosenRow = lineRowOffset + static_cast<int>(i);
            break;
        }
    }
    {
        QTextStream dbg(stdout);
        dbg.setRealNumberNotation(QTextStream::ScientificNotation);
        dbg.setRealNumberPrecision(6);
        if (chosenRow >= 0) {
            const int elemType = static_cast<int>(std::llround(tables.elementTable(chosenRow, 1)));
            const double ea = tables.elementTable(chosenRow, 2);
            const double force = tables.elementTable(chosenRow, 3);
            const double restLen = tables.elementTable(chosenRow, 4);
            const int nodeCount =
                std::max(0, static_cast<int>(std::llround(tables.elementTable(chosenRow, 5))));
            dbg << "diag_element_row," << chosenRow << ",elemType," << elemType << ",EA," << ea
                << ",force," << force << ",restLen," << restLen << ",nodeCount," << nodeCount << "\n";
            for (int idx = 0; idx < nodeCount && 6 + idx < tables.elementTable.cols(); ++idx) {
                const int solverId =
                    static_cast<int>(std::llround(tables.elementTable(chosenRow, 6 + idx)));
                int subId = -1;
                if (solverId >= 1 && solverId <= static_cast<int>(tables.solverNodeToSubnodeId.size())) {
                    subId = tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverId - 1)];
                }
                dbg << "diag_end_node," << idx << ",solverId," << solverId << ",subnodeId," << subId
                    << ",fullyFixed," << (fixedSubnodes.count(subId) > 0 ? 1 : 0) << ",hasFreeDof,"
                    << (subnodeToBase.count(subId) > 0 ? 1 : 0) << "\n";
            }
        }
        // 直接计算释放力：r_cut(eq) - r_intact(eq) 在 dof 块上（与服务里 applyRupture 同口径）。
        const gt::analysis::CasadiEquilibriumSystem intactSys =
            gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
        gt::analysis::SolverTables cutTables = tables;
        if (chosenRow >= 0 && cutTables.elementTable.cols() > 3) {
            cutTables.elementTable(chosenRow, 2) = 0.0;
            cutTables.elementTable(chosenRow, 3) = 0.0;
        }
        const gt::analysis::CasadiEquilibriumSystem cutSys =
            gt::analysis::CasadiEquilibriumSystemBuilder::build(cutTables);
        const int dofN = intactSys.dofNumber;
        if (intactSys.residualFunction && cutSys.residualFunction && eqState.size() >= dofN) {
            const gt::math::Vector rI = intactSys.residualFunction(eqState).head(dofN);
            const gt::math::Vector rC = cutSys.residualFunction(eqState).head(dofN);
            const gt::math::Vector dR = rC - rI;
            dbg << "diag_released_force_norm," << dR.norm() << ",intact_resid_norm," << rI.norm()
                << ",max_dof_change," << (dR.size() > 0 ? dR.cwiseAbs().maxCoeff() : 0.0) << "\n";
        }
        // 切线刚度(=总能量 Hessian，含材料刚度 + 预应力几何刚度)断索前后的变化，确认
        // 被断索的几何刚度也被完全移除：ΔK 的 dof 块范数应≈被断索的整段刚度贡献。
        if (intactSys.sparseJacobianFunction && cutSys.sparseJacobianFunction
            && eqState.size() >= dofN) {
            const gt::math::SparseMatrix kI =
                intactSys.sparseJacobianFunction(eqState).block(0, 0, dofN, dofN);
            const gt::math::SparseMatrix kC =
                cutSys.sparseJacobianFunction(eqState).block(0, 0, dofN, dofN);
            const gt::math::SparseMatrix dK = kC - kI;
            dbg << "diag_tangentStiffnessChangeNorm," << dK.norm() << ",intact_K_norm," << kI.norm()
                << "\n";
        }
    }

    // 公共动力设置（HHT-α 数值阻尼压制断索阶跃激起的高频噪声）。
    auto makeOptions = [&](bool withRupture) {
        gt::analysis::DynamicAnalysisOptions options;
        options.analysisType = QStringLiteral("cable_rupture");
        options.integrator = gt::analysis::DynamicIntegrator::HHTAlpha;
        options.hhtAlpha = -0.05;
        options.massModel = QStringLiteral("lumped");
        options.timeStep = dt;
        options.totalTime = totalTime;
        options.maxNewtonIterations = 30;
        options.autoResidualTolerance = true;
        options.outputEveryNSteps = 1;
        options.dampingRatio = dampingRatio;
        if (withRupture) {
            gt::analysis::CableRuptureEvent ev;
            ev.elementId = chosenElementId;
            ev.ruptureTime = ruptureTime;
            options.cableRuptures.push_back(ev);
        }
        return options;
    };

    QElapsedTimer timer;
    timer.start();
    const gt::analysis::DynamicAnalysisResult baseline =
        gt::analysis::DynamicAnalysisService::analyze(tables, eqState, makeOptions(false));
    const gt::analysis::DynamicAnalysisResult ruptured =
        gt::analysis::DynamicAnalysisService::analyze(tables, eqState, makeOptions(true));
    const qint64 elapsedMs = timer.elapsed();

    const int base = subnodeToBase.count(monitorSubnode) ? subnodeToBase[monitorSubnode] : -1;
    auto peakDisp = [&](const gt::analysis::DynamicAnalysisResult& r) {
        double peak = 0.0;
        if (base < 0) {
            return peak;
        }
        const gt::math::Vector q0 = r.equilibriumState.head(r.dofNumber);
        for (const gt::analysis::DynamicStepState& s : r.steps) {
            if (s.displacement.size() < base + 3 || q0.size() < base + 3) {
                continue;
            }
            const double dx = s.displacement(base + 0) - q0(base + 0);
            const double dy = s.displacement(base + 1) - q0(base + 1);
            const double dz = s.displacement(base + 2) - q0(base + 2);
            peak = std::max(peak, std::sqrt(dx * dx + dy * dy + dz * dz));
        }
        return peak;
    };
    const double baselinePeak = peakDisp(baseline);
    const double rupturePeak = peakDisp(ruptured);

    // 全结构最大位移（不局限于监测点），排除监测点选错的可能。
    auto globalPeakDisp = [&](const gt::analysis::DynamicAnalysisResult& r) {
        double peak = 0.0;
        const gt::math::Vector q0 = r.equilibriumState.head(r.dofNumber);
        for (const gt::analysis::DynamicStepState& s : r.steps) {
            if (s.displacement.size() < r.dofNumber || q0.size() < r.dofNumber) {
                continue;
            }
            peak = std::max(peak, (s.displacement.head(r.dofNumber) - q0).cwiseAbs().maxCoeff());
        }
        return peak;
    };
    const double ruptureGlobalPeak = globalPeakDisp(ruptured);
    const double baselineGlobalPeak = globalPeakDisp(baseline);

    // 断索时刻自检：切断在本步开始时施加，本步在缩减系统下从 tPrev 积分到 tNext，故实际
    // 生效时刻是 tPrev——应等于设定时刻就近取整到时间网格。判据分两条：
    //   1) 登记的生效时刻与期望值差不超过半步；
    //   2) 生效时刻及之前的帧仍保持静力平衡（位移≈基线噪声）。
    // 第 2 条是"断索早一个时间步"这类时序错位的直接回归闸门。
    const double expectedCutTime = std::max(0.0, std::round(ruptureTime / dt) * dt);
    double preCutPeak = 0.0;
    {
        const gt::math::Vector q0 = ruptured.equilibriumState.head(ruptured.dofNumber);
        for (const gt::analysis::DynamicStepState& s : ruptured.steps) {
            if (s.time > expectedCutTime + 1.0e-9 || s.displacement.size() < ruptured.dofNumber
                || q0.size() < ruptured.dofNumber) {
                continue;
            }
            preCutPeak = std::max(
                preCutPeak,
                (s.displacement.head(ruptured.dofNumber) - q0).cwiseAbs().maxCoeff());
        }
    }
    const double recordedCutTime = ruptured.triggeredRuptures.empty()
                                       ? -1.0
                                       : ruptured.triggeredRuptures.front().ruptureTime;
    const bool cutTimeOk = !ruptured.triggeredRuptures.empty()
                           && std::abs(recordedCutTime - expectedCutTime) <= 0.5 * dt + 1.0e-12;
    // 断索前不应有任何响应：容差取无断索基线的噪声水平（同一积分器/容差下同量级）。
    const double preCutTolerance = std::max(1.0e-10, 5.0 * baselineGlobalPeak);
    const bool preCutQuietOk = preCutPeak <= preCutTolerance;

    // 内力包络诊断：逐步算每根线单元内力，取全程 |force| 最大，打印前 6 名（id/最大力/是否被断/
    // 出现步），定位"巨大内力"到底在被断的那段还是断索后下落的剩余段。
    {
        const gt::analysis::CasadiEquilibriumSystem coordSys =
            gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
        std::unordered_map<int, int> elemIdxById;
        for (std::size_t i = 0; i < tables.modelElementIds.size(); ++i) {
            elemIdxById[tables.modelElementIds[i]] = static_cast<int>(i);
        }
        std::vector<double> maxF(tables.lineElementIds.size(), 0.0);
        std::vector<int> maxStep(tables.lineElementIds.size(), -1);
        if (coordSys.coordinateFunction) {
            int si = 0;
            for (const gt::analysis::DynamicStepState& s : ruptured.steps) {
                if (s.displacement.size() >= ruptured.dofNumber) {
                    const gt::analysis::FormFindingResult fr = gt::analysis::buildResultFrame(
                        tables, coordSys.coordinateFunction, s.displacement, ruptured.dofNumber);
                    for (std::size_t li = 0; li < tables.lineElementIds.size(); ++li) {
                        const auto it = elemIdxById.find(tables.lineElementIds[li]);
                        if (it != elemIdxById.end()
                            && it->second < static_cast<int>(fr.elementForces.size())) {
                            const double v = std::abs(fr.elementForces[static_cast<std::size_t>(it->second)]);
                            if (v > maxF[li]) {
                                maxF[li] = v;
                                maxStep[li] = si;
                            }
                        }
                    }
                }
                ++si;
            }
        }
        std::vector<std::size_t> order(maxF.size());
        for (std::size_t i = 0; i < order.size(); ++i) {
            order[i] = i;
        }
        std::sort(order.begin(), order.end(),
                  [&](std::size_t a, std::size_t b) { return maxF[a] > maxF[b]; });
        QTextStream fdbg(stdout);
        fdbg.setRealNumberNotation(QTextStream::ScientificNotation);
        fdbg.setRealNumberPrecision(4);
        for (std::size_t k = 0; k < order.size() && k < 6; ++k) {
            const std::size_t li = order[k];
            fdbg << "envF_top," << (k + 1) << ",lineElementId," << tables.lineElementIds[li]
                 << ",maxAbsForce," << maxF[li] << ",isCut,"
                 << (tables.lineElementIds[li] == chosenElementId ? 1 : 0) << ",atStep," << maxStep[li]
                 << "\n";
        }
    }

    // 自动应力断索自检：从初始静力态读各索拉应力，取峰值的一半作阈值跑自动模式，
    // 断索应至少触发一根、且时程跑完。验证"从静力态识别断索 + 时程持续识别"的路径。
    bool autoPass = true;
    QString autoInfo;
    {
        const gt::analysis::CasadiEquilibriumSystem autoSys =
            gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
        const int lineRowOffset = std::max(
            0, static_cast<int>(tables.elementTable.rows())
                   - static_cast<int>(tables.lineElementIds.size()));
        double peakStress = 0.0;
        if (autoSys.coordinateFunction && eqState.size() >= autoSys.dofNumber) {
            const gt::math::Matrix coords = autoSys.coordinateFunction(eqState.head(autoSys.dofNumber));
            for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
                const int row = lineRowOffset + static_cast<int>(i);
                if (row >= tables.elementTable.rows()) {
                    continue;
                }
                const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
                const double ea = tables.elementTable(row, 2);
                const double l0 = tables.elementTable(row, 4);
                const double area = i < tables.lineElementAreas.size() ? tables.lineElementAreas[i] : 0.0;
                if (elemType != 1 || !(ea > 0.0) || !(l0 > 0.0) || !(area > 0.0)) {
                    continue;
                }
                const int nodeCount = static_cast<int>(std::llround(tables.elementTable(row, 5)));
                double length = 0.0;
                bool ok = true;
                for (int k = 0; k + 1 < nodeCount; ++k) {
                    const int a = static_cast<int>(std::llround(tables.elementTable(row, 6 + k))) - 1;
                    const int b = static_cast<int>(std::llround(tables.elementTable(row, 6 + k + 1))) - 1;
                    if (a < 0 || b < 0 || a >= coords.rows() || b >= coords.rows()) {
                        ok = false;
                        break;
                    }
                    length += (coords.row(a) - coords.row(b)).norm();
                }
                if (!ok) {
                    continue;
                }
                const double axialForce = ea / l0 * (length - l0);
                if (axialForce > 0.0) {
                    peakStress = std::max(peakStress, axialForce / area);
                }
            }
        }
        if (peakStress > 0.0) {
            gt::analysis::DynamicAnalysisOptions autoOptions = makeOptions(false);
            autoOptions.autoRuptureByStress = true;
            autoOptions.ruptureStressThreshold = 0.5 * peakStress;
            const gt::analysis::DynamicAnalysisResult autoRes =
                gt::analysis::DynamicAnalysisService::analyze(tables, eqState, autoOptions);
            autoPass = autoRes.completed && !autoRes.triggeredRuptures.empty();
            autoInfo = QStringLiteral("peakStress=%1,threshold=%2,triggered=%3,completed=%4")
                           .arg(peakStress)
                           .arg(autoOptions.ruptureStressThreshold)
                           .arg(autoRes.triggeredRuptures.size())
                           .arg(autoRes.completed ? 1 : 0);
        } else {
            autoInfo = QStringLiteral("peakStress=0(no tensioned cable with area) - auto check skipped");
        }
    }

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(10);
    out << "project," << projectPath << "\n";
    out << "autoRuptureSelfCheck," << autoInfo << "\n";
    out << "ruptureElementId," << chosenElementId << ",monitorSubnode," << monitorSubnode << "\n";
    out << "dof," << ruptured.dofNumber << ",constraints," << ruptured.constraintNumber
        << ",unknowns," << ruptured.unknownNumber << "\n";
    out << "timeStep," << dt << ",totalTime," << totalTime << ",ruptureTime," << ruptureTime
        << ",totalSteps," << ruptured.totalSteps << "\n";
    out << "baselineCompleted," << (baseline.completed ? 1 : 0) << ",baselinePeakDisp,"
        << baselinePeak << "\n";
    out << "ruptureCompleted," << (ruptured.completed ? 1 : 0) << ",rupturePeakDisp," << rupturePeak
        << ",ruptureGlobalPeakDisp," << ruptureGlobalPeak
        << ",completedSteps," << ruptured.completedSteps << "\n";
    out << "ruptureTiming,expectedCutTime," << expectedCutTime << ",recordedCutTime,"
        << recordedCutTime << ",cutTimeOk," << (cutTimeOk ? 1 : 0) << ",preCutPeakDisp,"
        << preCutPeak << ",preCutTolerance," << preCutTolerance << ",preCutQuietOk,"
        << (preCutQuietOk ? 1 : 0) << "\n";
    out << "elapsedMs," << elapsedMs << "\n";
    for (const QString& warning : ruptured.warnings) {
        out << "warning," << warning << "\n";
    }
    // 通过判据：断索时程跑完整个时长，且监测点峰值响应显著超过无断索基线（确认切断激起了
    // 真实动力响应，而非数值噪声或被当作平衡）。
    const bool pass = ruptured.completed && rupturePeak > 1.0e-9
                      && rupturePeak > 5.0 * baselinePeak && autoPass && cutTimeOk
                      && preCutQuietOk;
    out << "RESULT," << (pass ? "PASS" : "FAIL") << "\n";
    return pass ? 0 : 1;
}

// 驱动动力分析自检：解带载平衡 → 选一根 type1 弹性索（EA>0、至少一端自由）→ 慢斜坡
// 收缩/放松其原长（斜坡后留稳定段，阻尼比帮助衰减）→ 用"同终态原长的静力解"验证动力
// 终态：二者接近说明驱动路径把原长变化诚实地送进了残差/雅可比（物理正确性），且时程
// 稳定跑完（数值稳定性）。
// 用法：cgcs --diagnose-driven-dynamic <project.cgcs> [elementId=auto] [deltaRatio=-0.02]
//            [dt=1e-3] [totalTime=1.0] [zeta=0.05]
int diagnoseDrivenDynamic(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-driven-dynamic <project.cgcs> [elementId] [deltaRatio] [dt] [totalTime] [zeta]\n";
        return 64;
    }
    const QString projectPath = positionalArgs.at(2);
    const int requestedElementId = positionalArgs.size() >= 4 ? positionalArgs.at(3).toInt() : -1;
    const double deltaRatio = positionalArgs.size() >= 5 && positionalArgs.at(4).toDouble() != 0.0
                                  ? positionalArgs.at(4).toDouble()
                                  : -0.02;
    const double dt = positionalArgs.size() >= 6 && positionalArgs.at(5).toDouble() > 0.0
                          ? positionalArgs.at(5).toDouble()
                          : 1.0e-3;
    const double totalTime = positionalArgs.size() >= 7 && positionalArgs.at(6).toDouble() > 0.0
                                 ? positionalArgs.at(6).toDouble()
                                 : 1.0;
    const double zeta = positionalArgs.size() >= 8 ? std::max(0.0, positionalArgs.at(7).toDouble())
                                                   : 0.05;

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baseModel;
    QString baseError;
    if (!resolveDiagnosticStaticBase(workspace, &baseResult, &baseModel, &baseError)) {
        QTextStream(stderr) << "Failed to resolve static base: " << baseError << "\n";
        return 3;
    }

    const gt::analysis::AnalysisTask* staticTask = firstStaticTask(workspace.analysisTaskState);
    gt::analysis::FormFindingOptions ffOptions =
        staticTask != nullptr ? staticTask->options : gt::analysis::defaultStaticOptions();
    ffOptions.solverAlgorithm = QStringLiteral("improved_lm");
    ffOptions.maxIterations = 500;
    ffOptions.considerLoads = staticTask != nullptr && staticTask->options.considerLoads
                              && !staticTask->options.activeLoadGroupIds.empty();
    ffOptions.iterationCallback = {};
    ffOptions.stageCallback = {};
    {
        const gt::analysis::SolverTables previewTables =
            gt::analysis::FormFindingModelBuilder::build(baseModel, ffOptions);
        const gt::math::Vector rebasedInitial =
            rebaseDiagnosticFormFindingState(baseResult, previewTables);
        if (rebasedInitial.size() > 0) {
            ffOptions.initialGuess = rebasedInitial;
        }
    }
    const gt::analysis::FormFindingResult fr =
        gt::analysis::FormFindingService::run(baseModel, ffOptions);
    if (fr.exitFlag <= 0) {
        QTextStream(stderr) << "Loaded equilibrium solve did not converge (exitFlag=" << fr.exitFlag
                            << ").\n";
    }
    const gt::analysis::SolverTables& tables = fr.tables;
    const gt::math::Vector eqState = fr.solution;

    const int lineRowOffset =
        std::max(0, static_cast<int>(tables.elementTable.rows())
                        - static_cast<int>(tables.lineElementIds.size()));

    // 固定支座子节点 + 子节点→dof 基址（与断索诊断同口径）。
    std::set<int> fixedSubnodes;
    for (const gt::model::Constraint& constraint : baseModel.constraints()) {
        if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
            || constraint.subnodeIds.empty()) {
            continue;
        }
        if (constraint.fixedTranslations[0] && constraint.fixedTranslations[1]
            && constraint.fixedTranslations[2]) {
            for (int sid : constraint.subnodeIds) {
                fixedSubnodes.insert(sid);
            }
        }
    }
    std::unordered_map<int, int> subnodeToBase;
    for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0) {
            continue;
        }
        for (int ownedId : record.ownedSubnodeIds) {
            if (ownedId > 0) {
                subnodeToBase[ownedId] = record.baseIndex;
            }
        }
    }
    auto freeEndOfRow = [&](int row) -> int {
        if (row < 0 || row >= tables.elementTable.rows() || tables.elementTable.cols() < 6) {
            return -1;
        }
        const int nodeCount =
            std::max(0, static_cast<int>(std::llround(tables.elementTable(row, 5))));
        for (int idx = 0; idx < nodeCount && 6 + idx < tables.elementTable.cols(); ++idx) {
            const int solverId =
                static_cast<int>(std::llround(tables.elementTable(row, 6 + idx)));
            if (solverId >= 1 && solverId <= static_cast<int>(tables.solverNodeToSubnodeId.size())) {
                const int subId =
                    tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverId - 1)];
                if (fixedSubnodes.count(subId) == 0 && subnodeToBase.count(subId) > 0) {
                    return subId;
                }
            }
        }
        return -1;
    };

    // 选驱动索：type1 弹性索（EA>0、原长>0）且至少一端自由。
    int chosenElementId = -1;
    int chosenRow = -1;
    int monitorSubnode = -1;
    for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
        const int row = lineRowOffset + static_cast<int>(i);
        if (requestedElementId > 0 && tables.lineElementIds[i] != requestedElementId) {
            continue;
        }
        const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
        const double ea = tables.elementTable(row, 2);
        const double restLen = tables.elementTable(row, 4);
        const int freeEnd = freeEndOfRow(row);
        if (elemType == 1 && ea > 0.0 && restLen > 0.0 && freeEnd > 0) {
            chosenElementId = tables.lineElementIds[i];
            chosenRow = row;
            monitorSubnode = freeEnd;
            break;
        }
        if (requestedElementId > 0) {
            QTextStream(stderr) << "Requested elementId " << requestedElementId
                                << " is not a drivable elastic cable with a free end.\n";
            return 4;
        }
    }
    if (chosenElementId < 0) {
        QTextStream(stderr) << "No drivable elastic cable (type1, EA>0, free end) found.\n";
        return 5;
    }

    const double baseRestLength = tables.elementTable(chosenRow, 4);
    const double deltaLength = deltaRatio * baseRestLength;
    const double rampDuration = 0.6 * totalTime; // 斜坡后留 40% 时长带阻尼稳定

    gt::analysis::DynamicAnalysisOptions options;
    options.analysisType = QStringLiteral("driven");
    options.integrator = gt::analysis::DynamicIntegrator::HHTAlpha;
    options.hhtAlpha = -0.05;
    options.massModel = QStringLiteral("lumped");
    options.timeStep = dt;
    options.totalTime = totalTime;
    options.maxNewtonIterations = 30;
    options.autoResidualTolerance = true;
    options.outputEveryNSteps = 1;
    options.dampingRatio = zeta;
    {
        gt::analysis::DrivenCableSchedule schedule;
        schedule.elementId = chosenElementId;
        schedule.startTime = 0.0;
        schedule.duration = rampDuration;
        schedule.deltaLength = deltaLength;
        options.cableDrives.push_back(schedule);
    }

    QElapsedTimer timer;
    timer.start();
    const gt::analysis::DynamicAnalysisResult dyn =
        gt::analysis::DynamicAnalysisService::analyze(tables, eqState, options);
    const qint64 dynamicMs = timer.elapsed();

    // 静力验证：同终态原长直接静力求解（初值 = 动力终态），比较位移场。
    gt::analysis::SolverTables drivenTables = tables;
    drivenTables.elementTable(chosenRow, 4) = baseRestLength + deltaLength;
    const gt::analysis::CasadiEquilibriumSystem drivenSys =
        gt::analysis::CasadiEquilibriumSystemBuilder::build(drivenTables);
    gt::math::Vector staticGuess = eqState;
    if (!dyn.steps.empty()
        && dyn.steps.back().displacement.size() == dyn.dofNumber
        && staticGuess.size() >= dyn.dofNumber) {
        staticGuess.head(dyn.dofNumber) = dyn.steps.back().displacement;
    }
    gt::analysis::FormFindingOptions lmOptions;
    lmOptions.solverAlgorithm = QStringLiteral("improved_lm");
    lmOptions.maxIterations = 500;
    lmOptions.residualTolerance =
        gt::analysis::FormFindingService::adaptiveResidualToleranceForTables(drivenTables);
    lmOptions.autoResidualTolerance = false;
    lmOptions.dofCountHint = drivenSys.dofNumber;
    const gt::analysis::LevenbergMarquardtResult staticRes =
        gt::analysis::LevenbergMarquardtSolver::solve(drivenSys.residualFunction,
                                                      drivenSys.jacobianFunction,
                                                      staticGuess,
                                                      lmOptions,
                                                      drivenSys.sparseJacobianFunction);

    const int dofN = dyn.dofNumber;
    const gt::math::Vector q0 = eqState.head(dofN);
    const gt::math::Vector qDyn = !dyn.steps.empty()
                                          && dyn.steps.back().displacement.size() == dofN
                                      ? dyn.steps.back().displacement
                                      : q0;
    const gt::math::Vector qStatic = staticRes.x.size() >= dofN ? staticRes.x.head(dofN) : q0;
    const double staticMove = (qStatic - q0).cwiseAbs().maxCoeff();
    const double dynFinalError = (qDyn - qStatic).cwiseAbs().maxCoeff();
    const double relError = staticMove > 1.0e-12 ? dynFinalError / staticMove : 0.0;

    const int base = subnodeToBase.count(monitorSubnode) ? subnodeToBase[monitorSubnode] : -1;
    double monitorDynFinal = 0.0;
    double monitorStatic = 0.0;
    if (base >= 0 && base + 2 < dofN) {
        monitorDynFinal = (qDyn.segment(base, 3) - q0.segment(base, 3)).norm();
        monitorStatic = (qStatic.segment(base, 3) - q0.segment(base, 3)).norm();
    }

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(10);
    out << "project," << projectPath << "\n";
    out << "driveElementId," << chosenElementId << ",monitorSubnode," << monitorSubnode
        << ",baseRestLength," << baseRestLength << ",deltaLength," << deltaLength << "\n";
    out << "dof," << dyn.dofNumber << ",constraints," << dyn.constraintNumber << ",unknowns,"
        << dyn.unknownNumber << "\n";
    out << "timeStep," << dt << ",totalTime," << totalTime << ",rampDuration," << rampDuration
        << ",zeta," << zeta << ",totalSteps," << dyn.totalSteps << "\n";
    out << "dynamicCompleted," << (dyn.completed ? 1 : 0) << ",completedSteps,"
        << dyn.completedSteps << ",dynamicMs," << dynamicMs << "\n";
    out << "staticExitFlag," << staticRes.exitFlag << ",staticMoveMax," << staticMove
        << ",dynFinalErrorMax," << dynFinalError << ",relError," << relError << "\n";
    out << "monitorDynFinal," << monitorDynFinal << ",monitorStatic," << monitorStatic << "\n";
    for (const QString& warning : dyn.warnings) {
        out << "warning," << warning << "\n";
    }
    // 通过判据：时程稳定跑完；驱动确实产生了位移（静力参照解也动了）；动力终态（斜坡后
    // 带阻尼稳定段末尾）与同原长静力解的最大 dof 偏差 < 5% —— 证明驱动进入了残差/雅可比
    // 且量值正确。
    const bool pass = dyn.completed && staticRes.exitFlag > 0 && staticMove > 1.0e-9
                      && relError < 0.05;
    out << "RESULT," << (pass ? "PASS" : "FAIL") << "\n";
    return pass ? 0 : 1;
}

// 地震时程导出（一致激励）：解带载平衡 → 施加地面加速度 a_g(t) → 导出监测点响应、集总质量、
// 节点载、加速度记录、元数据，供 opensees_seismic_compare.py 用 UniformExcitation 复现对比。
// 用法：cgcs --diagnose-seismic <project.cgcs> <outdir> <waveFile> [dir=0] [scale=1] [nsteps=0=full]
int diagnoseSeismicExport(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 5) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-seismic <project.cgcs> <outdir> <waveFile> [dir] [scale] [nsteps]\n";
        return 64;
    }
    const QString projectPath = positionalArgs.at(2);
    const QString outDir = positionalArgs.at(3);
    const QString waveFile = positionalArgs.at(4);
    const int dir = positionalArgs.size() >= 6 ? std::clamp(positionalArgs.at(5).toInt(), 0, 2) : 0;
    const double scale = positionalArgs.size() >= 7 ? positionalArgs.at(6).toDouble() : 1.0;
    const int nstepsArg = positionalArgs.size() >= 8 ? positionalArgs.at(7).toInt() : 0;
    // 可选分析步长（积分子步）。地震记录步长常达 0.02s，对刚性结构过粗会数值发散；
    // 给定更细的分析步长时插值地震记录。默认 = 记录步长。
    const double analysisDtArg = positionalArgs.size() >= 9 ? positionalArgs.at(8).toDouble() : 0.0;

    std::vector<std::array<double, 2>> accelTable;
    double recordDt = 0.0;
    QString parseError;
    if (!parseGroundMotionFile(waveFile, &accelTable, &recordDt, &parseError)) {
        QTextStream(stderr) << parseError << "\n";
        return 2;
    }
    if (!(recordDt > 0.0)) {
        QTextStream(stderr) << "Ground motion dt could not be determined.\n";
        return 2;
    }

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 3;
    }
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baseModel;
    QString baseError;
    if (!resolveDiagnosticStaticBase(workspace, &baseResult, &baseModel, &baseError)) {
        QTextStream(stderr) << "Failed to resolve static base: " << baseError << "\n";
        return 3;
    }

    const gt::analysis::AnalysisTask* staticTask = firstStaticTask(workspace.analysisTaskState);
    gt::analysis::FormFindingOptions ffOptions =
        staticTask != nullptr ? staticTask->options : gt::analysis::defaultStaticOptions();
    ffOptions.solverAlgorithm = QStringLiteral("improved_lm");
    ffOptions.maxIterations = 500;
    ffOptions.considerLoads =
        staticTask != nullptr && staticTask->options.considerLoads
        && !staticTask->options.activeLoadGroupIds.empty();
    ffOptions.iterationCallback = {};
    ffOptions.stageCallback = {};
    {
        const gt::analysis::SolverTables previewTables =
            gt::analysis::FormFindingModelBuilder::build(baseModel, ffOptions);
        const gt::math::Vector rebasedInitial =
            rebaseDiagnosticFormFindingState(baseResult, previewTables);
        if (rebasedInitial.size() > 0) {
            ffOptions.initialGuess = rebasedInitial;
        }
    }
    const gt::analysis::FormFindingResult fr =
        gt::analysis::FormFindingService::run(baseModel, ffOptions);
    if (fr.exitFlag <= 0) {
        QTextStream(stderr) << "Loaded equilibrium solve did not converge (exitFlag="
                            << fr.exitFlag << ").\n";
    }
    const gt::analysis::SolverTables& tables = fr.tables;
    const gt::math::Vector eqState = fr.solution;

    // 集总质量对角。
    gt::analysis::ModalMassOptions massOptions;
    massOptions.massModel = QStringLiteral("lumped");
    const gt::analysis::ModalMassSystem massSystem =
        gt::analysis::ModalMassMatrixBuilder::build(tables, massOptions);
    const int dofNumber = massSystem.dofNumber;
    const gt::math::Vector q0 = eqState.head(dofNumber);
    gt::math::Vector massDiag;
    if (massSystem.sparseMassMatrixFunction) {
        massDiag = massSystem.sparseMassMatrixFunction(q0).diagonal();
    } else if (massSystem.massMatrixFunction) {
        massDiag = massSystem.massMatrixFunction(q0).diagonal();
    } else {
        QTextStream(stderr) << "No mass matrix function.\n";
        return 4;
    }

    // 子节点 → 平动 dof 基址。
    std::unordered_map<int, int> subnodeToBase;
    for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0 || record.baseIndex + 2 >= massDiag.size()) {
            continue;
        }
        for (int ownedId : record.ownedSubnodeIds) {
            if (ownedId > 0) {
                subnodeToBase[ownedId] = record.baseIndex;
            }
        }
    }

    std::set<int> fixedSubnodes;
    for (const gt::model::Constraint& constraint : baseModel.constraints()) {
        if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
            || constraint.subnodeIds.empty()) {
            continue;
        }
        if (constraint.fixedTranslations[0] && constraint.fixedTranslations[1]
            && constraint.fixedTranslations[2]) {
            for (int sid : constraint.subnodeIds) {
                fixedSubnodes.insert(sid);
            }
        }
    }

    // 监测点：激励方向集总质量最大的自由节点。
    int monitorSubnodeId = -1;
    int monitorBase = -1;
    double bestMass = -1.0;
    for (const auto& entry : subnodeToBase) {
        if (fixedSubnodes.count(entry.first) > 0) {
            continue;
        }
        if (massDiag(entry.second + dir) > bestMass) {
            bestMass = massDiag(entry.second + dir);
            monitorSubnodeId = entry.first;
            monitorBase = entry.second;
        }
    }
    if (monitorBase < 0) {
        QTextStream(stderr) << "No free node to monitor.\n";
        return 5;
    }

    const double dt = analysisDtArg > 0.0 ? analysisDtArg : recordDt;
    const double recordDuration = accelTable.back()[0] - accelTable.front()[0];
    const int nsteps = nstepsArg > 0
                           ? nstepsArg
                           : std::max(1, static_cast<int>(std::llround(recordDuration / dt)));

    gt::analysis::DynamicAnalysisOptions options;
    options.integrator = gt::analysis::DynamicIntegrator::Newmark;
    // 地震分析默认带数值阻尼的 Newmark（γ=0.6, β=0.3025），压制刚性轻节点高频模态的
    // 数值发散；该 γ/β 在 cgcs 与 OpenSees 中定义一致，便于精确对比。
    options.newmarkGamma = 0.6;
    options.newmarkBeta = 0.3025;
    options.massModel = QStringLiteral("lumped");
    options.timeStep = dt;
    options.totalTime = dt * static_cast<double>(nsteps);
    options.maxNewtonIterations = 30;
    options.autoResidualTolerance = true;
    options.outputEveryNSteps = 1;
    gt::analysis::DynamicGroundMotion gm;
    gm.name = QFileInfo(waveFile).fileName();
    gm.direction = dir;
    gm.scale = scale;
    gm.accelTable = accelTable;
    options.groundMotions.push_back(gm);

    const gt::analysis::DynamicAnalysisResult dyn =
        gt::analysis::DynamicAnalysisService::analyze(tables, eqState, options);

    QDir().mkpath(outDir);
    const int base = monitorBase;
    const char* compName[3] = {"ux", "uy", "uz"};

    // 监测点响应时程（相对平衡态，激励方向分量）。
    {
        QFile file(outDir + QStringLiteral("/cgcs_seismic_history.csv"));
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            return 6;
        }
        QTextStream out(&file);
        out.setRealNumberNotation(QTextStream::ScientificNotation);
        out.setRealNumberPrecision(12);
        out << "step,time,ux,uy,uz\n";
        for (const gt::analysis::DynamicStepState& s : dyn.steps) {
            if (s.displacement.size() < base + 3) {
                continue;
            }
            out << s.index << "," << s.time << ","
                << (s.displacement(base + 0) - q0(base + 0)) << ","
                << (s.displacement(base + 1) - q0(base + 1)) << ","
                << (s.displacement(base + 2) - q0(base + 2)) << "\n";
        }
    }

    // 集总质量（含转动惯量）。
    {
        QFile file(outDir + QStringLiteral("/cgcs_dyn_mass.csv"));
        if (file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            QTextStream out(&file);
            out.setRealNumberNotation(QTextStream::ScientificNotation);
            out.setRealNumberPrecision(12);
            out << "subnodeId,mx,my,mz,mrx,mry,mrz\n";
            for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
                const int b = record.baseIndex;
                if (b < 0 || b + 2 >= massDiag.size()) {
                    continue;
                }
                const bool sixDof = (record.solverType == 3 || record.solverType == 6)
                                    && b + 5 < massDiag.size();
                const double mrx = sixDof ? massDiag(b + 3) : 0.0;
                const double mry = sixDof ? massDiag(b + 4) : 0.0;
                const double mrz = sixDof ? massDiag(b + 5) : 0.0;
                for (int ownedId : record.ownedSubnodeIds) {
                    if (ownedId > 0) {
                        out << ownedId << "," << massDiag(b + 0) << "," << massDiag(b + 1) << ","
                            << massDiag(b + 2) << "," << mrx << "," << mry << "," << mrz << "\n";
                    }
                }
            }
        }
    }

    // 装配节点载（静力预压用）。
    {
        QFile file(outDir + QStringLiteral("/cgcs_dyn_loads.csv"));
        if (file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            QTextStream out(&file);
            out.setRealNumberNotation(QTextStream::ScientificNotation);
            out.setRealNumberPrecision(12);
            out << "subnodeId,fx,fy,fz,mx,my,mz\n";
            std::unordered_map<int, std::array<double, 6>> nodal;
            const auto solverToSubnode = [&](int solverId) -> int {
                const int idx = solverId - 1;
                if (idx >= 0 && idx < static_cast<int>(tables.solverNodeToSubnodeId.size())) {
                    return tables.solverNodeToSubnodeId[static_cast<std::size_t>(idx)];
                }
                return -1;
            };
            for (int row = 0; row < tables.loadTable.rows() && tables.loadTable.cols() >= 4; ++row) {
                const int sub = solverToSubnode(static_cast<int>(std::llround(tables.loadTable(row, 0))));
                if (sub < 0) continue;
                auto& v = nodal[sub];
                v[0] += tables.loadTable(row, 1);
                v[1] += tables.loadTable(row, 2);
                v[2] += tables.loadTable(row, 3);
            }
            for (int row = 0; row < tables.momentLoadTable.rows() && tables.momentLoadTable.cols() >= 4; ++row) {
                const int sub = solverToSubnode(static_cast<int>(std::llround(tables.momentLoadTable(row, 0))));
                if (sub < 0) continue;
                auto& v = nodal[sub];
                v[3] += tables.momentLoadTable(row, 1);
                v[4] += tables.momentLoadTable(row, 2);
                v[5] += tables.momentLoadTable(row, 3);
            }
            for (const auto& entry : nodal) {
                const auto& v = entry.second;
                out << entry.first << "," << v[0] << "," << v[1] << "," << v[2] << "," << v[3] << ","
                    << v[4] << "," << v[5] << "\n";
            }
        }
    }

    // 地面加速度记录（OpenSees UniformExcitation 用同一记录）。
    {
        QFile file(outDir + QStringLiteral("/cgcs_seismic_accel.csv"));
        if (file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            QTextStream out(&file);
            out.setRealNumberNotation(QTextStream::ScientificNotation);
            out.setRealNumberPrecision(12);
            out << "time,accel\n";
            for (const auto& p : accelTable) {
                out << p[0] << "," << (scale * p[1]) << "\n";
            }
        }
    }

    // 元数据。
    {
        QFile file(outDir + QStringLiteral("/cgcs_seismic_meta.txt"));
        if (file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            QTextStream out(&file);
            out.setRealNumberNotation(QTextStream::ScientificNotation);
            out.setRealNumberPrecision(12);
            out << "project," << projectPath << "\n";
            out << "wave," << QFileInfo(waveFile).fileName() << "\n";
            out << "direction," << dir << "\n";
            out << "scale," << scale << "\n";
            out << "dt," << dt << "\n";
            out << "recordDt," << recordDt << "\n";
            out << "nsteps," << nsteps << "\n";
            out << "gamma," << options.newmarkGamma << "\n";
            out << "beta," << options.newmarkBeta << "\n";
            out << "monitorSubnodeId," << monitorSubnodeId << "\n";
            out << "monitorComponent," << compName[dir] << "\n";
            out << "dofNumber," << dyn.dofNumber << "\n";
            out << "completedSteps," << dyn.completedSteps << "\n";
        }
    }

    QTextStream sout(stdout);
    sout << "exported," << outDir << "\n";
    sout << "wave," << QFileInfo(waveFile).fileName() << ",dir," << dir << ",scale," << scale
         << ",dt," << dt << ",nsteps," << nsteps << "\n";
    sout << "monitorSubnodeId," << monitorSubnodeId << ",component," << compName[dir]
         << ",monitorMass," << bestMass << "\n";
    sout << "dof," << dyn.dofNumber << ",steps," << dyn.completedSteps << "\n";
    int warnCount = 0;
    for (const QString& warning : dyn.warnings) {
        if (warnCount++ < 5) {
            sout << "warning," << warning << "\n";
        }
    }
    return 0;
}

int diagnoseSensitivity(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-sensitivity <project.cgcs>\n";
        return 64;
    }

    const QString projectPath = positionalArgs.at(2);
    QElapsedTimer totalTimer;
    totalTimer.start();
    QElapsedTimer timer;

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    timer.start();
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    const qint64 loadProjectMs = timer.elapsed();

    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baseModel;
    QString baseSource;
    QString baseError;
    if (!solveDiagnosticStaticBase(workspace, &baseResult, &baseModel, &baseSource, &baseError)) {
        QTextStream(stderr) << "Failed to solve static base result: " << baseError << "\n";
        return 3;
    }

    std::vector<gt::analysis::SensitivityParameter> parameters;
    std::vector<gt::analysis::SensitivityResponse> responses;

    if (!baseResult.tables.lineElementIds.empty()) {
        const int lineId = baseResult.tables.lineElementIds.front();
        parameters.push_back({QStringLiteral("lineEA"), lineId, QString(), std::numeric_limits<double>::quiet_NaN()});
        parameters.push_back({QStringLiteral("lineInitialStrain"), lineId, QString(), std::numeric_limits<double>::quiet_NaN()});
        responses.push_back({QStringLiteral("internalForce"), lineId, QString()});
    }
    if (!baseResult.tables.beamElementRecords.empty()) {
        const int beamId = baseResult.tables.beamElementRecords.front().id;
        parameters.push_back({QStringLiteral("beamEA"), beamId, QString(), std::numeric_limits<double>::quiet_NaN()});
        parameters.push_back({QStringLiteral("beamEIy"), beamId, QString(), std::numeric_limits<double>::quiet_NaN()});
        parameters.push_back({QStringLiteral("beamEIz"), beamId, QString(), std::numeric_limits<double>::quiet_NaN()});
        parameters.push_back({QStringLiteral("beamGJ"), beamId, QString(), std::numeric_limits<double>::quiet_NaN()});
        responses.push_back({QStringLiteral("beamInternalForce"), beamId, QString()});
    }
    if (!baseResult.tables.solverNodeToSubnodeId.empty()) {
        const int subnodeId = baseResult.tables.solverNodeToSubnodeId.front();
        parameters.push_back({QStringLiteral("subnodeCoordinate"), subnodeId, QStringLiteral("z"), std::numeric_limits<double>::quiet_NaN()});
        responses.push_back({QStringLiteral("subnodeDisplacement"), subnodeId, QStringLiteral("z")});
    }
    for (int row = 0; row < baseResult.tables.constraintTable.rows(); ++row) {
        const int type = static_cast<int>(std::llround(baseResult.tables.constraintTable(row, 1)));
        if (type != 1) {
            continue;
        }
        const int solverNodeId = static_cast<int>(std::llround(baseResult.tables.constraintTable(row, 2)));
        if (solverNodeId <= 0
            || solverNodeId > static_cast<int>(baseResult.tables.solverNodeToSubnodeId.size())) {
            continue;
        }
        const int subnodeId = baseResult.tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverNodeId - 1)];
        parameters.push_back({QStringLiteral("supportSubnodeCoordinate"), subnodeId, QStringLiteral("z"), std::numeric_limits<double>::quiet_NaN()});
        break;
    }

    if (parameters.empty() || responses.empty()) {
        QTextStream(stderr) << "No suitable sample sensitivity parameters/responses in project.\n";
        return 4;
    }

    timer.restart();
    const gt::analysis::SensitivityResult result =
        gt::analysis::SensitivityAnalysisService::analyze(baseResult, parameters, responses);
    const qint64 analyzeMs = timer.elapsed();

    gt::math::Vector canonicalResidual;
    if (baseResult.solution.size() == baseResult.unknownNumber && baseResult.unknownNumber > 0) {
        const gt::analysis::CasadiEquilibriumSystem canonicalSystem =
            gt::analysis::CasadiEquilibriumSystemBuilder::build(baseResult.tables);
        if (canonicalSystem.residualFunction) {
            canonicalResidual = canonicalSystem.residualFunction(baseResult.solution);
        }
    }

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(17);
    out << "project," << projectPath << "\n";
    out << "baseSource," << baseSource << "\n";
    out << "modelNodes," << baseModel.generalizedNodes().size()
        << ",modelBeamElements," << baseModel.beamElements().size()
        << ",modelElements," << baseModel.elements().size()
        << ",modelConstraints," << baseModel.constraints().size() << "\n";
    out << "dof," << result.dofNumber
        << ",constraints," << result.constraintNumber
        << ",unknowns," << result.unknownNumber << "\n";
    out << "parameterCount," << parameters.size()
        << ",responseCount," << responses.size()
        << ",success," << (result.success ? 1 : 0) << "\n";
    out << "loadProjectMs," << loadProjectMs << "\n";
    out << "analyzeMs," << analyzeMs << "\n";
    out << "totalMs," << totalTimer.elapsed() << "\n";
    out << "staticExitFlag," << baseResult.exitFlag
        << ",staticIterations," << baseResult.output.iterations
        << ",staticResidualNorm," << (baseResult.residual.size() > 0 ? baseResult.residual.norm() : 0.0)
        << "\n";
    out << "canonicalResidualNorm,"
        << (canonicalResidual.size() > 0 ? canonicalResidual.norm() : 0.0)
        << ",canonicalVsSensitivityResidualDiffNorm,"
        << (canonicalResidual.size() == result.baseResidual.size()
                ? (canonicalResidual - result.baseResidual).norm()
                : 0.0)
        << "\n";
    if (canonicalResidual.size() == result.baseResidual.size()
        && canonicalResidual.size() == baseResult.unknownNumber) {
        const gt::math::Vector residualDiff = canonicalResidual - result.baseResidual;
        double transNorm = 0.0;
        double rotNorm = 0.0;
        double otherNorm = 0.0;
        for (const gt::analysis::BodyRecord& record : baseResult.tables.bodyRecords) {
            if (record.baseIndex < 0) {
                continue;
            }
            const int transCount = std::min(3, baseResult.dofNumber - record.baseIndex);
            if (transCount > 0) {
                transNorm += residualDiff.segment(record.baseIndex, transCount).squaredNorm();
            }
            if (record.solverType == 6 && record.baseIndex + 3 < baseResult.dofNumber) {
                const int rotCount = std::min(3, baseResult.dofNumber - record.baseIndex - 3);
                if (rotCount > 0) {
                    rotNorm += residualDiff.segment(record.baseIndex + 3, rotCount).squaredNorm();
                }
            } else {
                const int consumed = std::max(0, std::min(3, baseResult.dofNumber - record.baseIndex));
                const int remaining = std::max(0, std::min(baseResult.dofNumber, record.baseIndex + 6)
                                                   - record.baseIndex - consumed);
                if (remaining > 0) {
                    otherNorm += residualDiff.segment(record.baseIndex + consumed, remaining).squaredNorm();
                }
            }
        }
        const double lambdaNorm =
            baseResult.constraintNumber > 0
                    && baseResult.dofNumber + baseResult.constraintNumber <= residualDiff.size()
                ? residualDiff.segment(baseResult.dofNumber, baseResult.constraintNumber).norm()
                : 0.0;
        out << "residualDiffTranslationNorm," << std::sqrt(transNorm)
            << ",residualDiffRotationNorm," << std::sqrt(rotNorm)
            << ",residualDiffOtherDofNorm," << std::sqrt(otherNorm)
            << ",residualDiffConstraintNorm," << lambdaNorm
            << "\n";
    }
    out << "baseResidualNorm," << result.baseResidualNorm << "\n";
    out << "jacobianConditionEstimate," << result.jacobianConditionEstimate << "\n";
    for (int idx = 0; idx < static_cast<int>(parameters.size()); ++idx) {
        out << "parameter," << idx
            << ",kind," << parameters[static_cast<std::size_t>(idx)].kind
            << ",targetId," << parameters[static_cast<std::size_t>(idx)].targetId
            << ",component," << parameters[static_cast<std::size_t>(idx)].component;
        if (idx < result.parameterValues.size()) {
            out << ",baseValue," << result.parameterValues(idx);
        }
        out << "\n";
    }
    for (int idx = 0; idx < static_cast<int>(responses.size()); ++idx) {
        out << "response," << idx
            << ",kind," << responses[static_cast<std::size_t>(idx)].kind
            << ",targetId," << responses[static_cast<std::size_t>(idx)].targetId
            << ",component," << responses[static_cast<std::size_t>(idx)].component;
        if (idx < result.baseResponses.size()) {
            out << ",baseValue," << result.baseResponses(idx);
        }
        out << "\n";
    }
    for (int row = 0; row < result.responseSensitivity.rows(); ++row) {
        for (int col = 0; col < result.responseSensitivity.cols(); ++col) {
            out << "sensitivity,row," << row
                << ",col," << col
                << ",value," << result.responseSensitivity(row, col) << "\n";
        }
    }
    for (const QString& warning : result.warnings) {
        out << "warning," << warning << "\n";
    }
    return result.success ? 0 : 5;
}

std::vector<gt::analysis::SensitivityParameter> makeDiagnosticSensitivityParameters(
    const gt::analysis::FormFindingResult& baseResult,
    int sampleCount = 1) {
    std::vector<gt::analysis::SensitivityParameter> parameters;
    // sampleCount members of each kind, spread evenly over the model's elements.
    auto spreadIndices = [sampleCount](int size) {
        std::vector<int> indices;
        const int count = std::min(size, std::max(1, sampleCount));
        for (int idx = 0; idx < count; ++idx) {
            const int index = static_cast<int>((static_cast<long long>(idx) * size) / count);
            if (indices.empty() || indices.back() != index) {
                indices.push_back(index);
            }
        }
        return indices;
    };
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    for (int index : spreadIndices(static_cast<int>(baseResult.tables.lineElementIds.size()))) {
        const int lineId = baseResult.tables.lineElementIds[static_cast<std::size_t>(index)];
        parameters.push_back({QStringLiteral("lineEA"), lineId, QString(), kNaN});
        const int row = static_cast<int>(
            std::find(baseResult.tables.modelElementIds.begin(), baseResult.tables.modelElementIds.end(), lineId)
            - baseResult.tables.modelElementIds.begin());
        if (row < baseResult.tables.elementTable.rows()
            && std::llround(baseResult.tables.elementTable(row, 1)) == 1) {
            parameters.push_back({QStringLiteral("lineInitialStrain"), lineId, QString(), kNaN});
        }
    }
    for (int index : spreadIndices(static_cast<int>(baseResult.tables.beamElementRecords.size()))) {
        const int beamId = baseResult.tables.beamElementRecords[static_cast<std::size_t>(index)].id;
        parameters.push_back({QStringLiteral("beamEA"), beamId, QString(), kNaN});
        parameters.push_back({QStringLiteral("beamEIy"), beamId, QString(), kNaN});
        parameters.push_back({QStringLiteral("beamEIz"), beamId, QString(), kNaN});
        parameters.push_back({QStringLiteral("beamGJ"), beamId, QString(), kNaN});
    }
    auto isSupportSolverNode = [&baseResult](int solverNodeId) {
        for (int row = 0; row < baseResult.tables.constraintTable.rows(); ++row) {
            const int type = static_cast<int>(std::llround(baseResult.tables.constraintTable(row, 1)));
            if (type != 1) {
                continue;
            }
            const int constrainedSolverNodeId =
                static_cast<int>(std::llround(baseResult.tables.constraintTable(row, 2)));
            if (constrainedSolverNodeId == solverNodeId) {
                return true;
            }
        }
        return false;
    };
    auto firstNonSupportSubnodeId = [&baseResult, &isSupportSolverNode]() {
        for (int idx = 0; idx < static_cast<int>(baseResult.tables.solverNodeToSubnodeId.size()); ++idx) {
            const int solverNodeId = idx + 1;
            if (!isSupportSolverNode(solverNodeId)) {
                return baseResult.tables.solverNodeToSubnodeId[static_cast<std::size_t>(idx)];
            }
        }
        return baseResult.tables.solverNodeToSubnodeId.empty()
                   ? 0
                   : baseResult.tables.solverNodeToSubnodeId.front();
    };

    if (sampleCount <= 1 && !baseResult.tables.solverNodeToSubnodeId.empty()) {
        const int subnodeId = firstNonSupportSubnodeId();
        parameters.push_back({QStringLiteral("subnodeCoordinate"), subnodeId, QStringLiteral("z"), std::numeric_limits<double>::quiet_NaN()});
    } else if (!baseResult.tables.solverNodeToSubnodeId.empty()) {
        std::vector<int> freeSubnodeIds;
        for (int idx = 0; idx < static_cast<int>(baseResult.tables.solverNodeToSubnodeId.size()); ++idx) {
            const int subnodeId = baseResult.tables.solverNodeToSubnodeId[static_cast<std::size_t>(idx)];
            if (subnodeId > 0 && !isSupportSolverNode(idx + 1)
                && std::find(freeSubnodeIds.begin(), freeSubnodeIds.end(), subnodeId) == freeSubnodeIds.end()) {
                freeSubnodeIds.push_back(subnodeId);
            }
        }
        int sampled = 0;
        for (int index : spreadIndices(static_cast<int>(freeSubnodeIds.size()))) {
            const QString component = (sampled++ % 2 == 0) ? QStringLiteral("z") : QStringLiteral("x");
            parameters.push_back({QStringLiteral("subnodeCoordinate"),
                                  freeSubnodeIds[static_cast<std::size_t>(index)],
                                  component,
                                  kNaN});
        }
    }
    for (int row = 0; row < baseResult.tables.constraintTable.rows(); ++row) {
        const int type = static_cast<int>(std::llround(baseResult.tables.constraintTable(row, 1)));
        if (type != 1) {
            continue;
        }
        const int solverNodeId = static_cast<int>(std::llround(baseResult.tables.constraintTable(row, 2)));
        if (solverNodeId <= 0
            || solverNodeId > static_cast<int>(baseResult.tables.solverNodeToSubnodeId.size())) {
            continue;
        }
        const int subnodeId = baseResult.tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverNodeId - 1)];
        parameters.push_back({QStringLiteral("supportSubnodeCoordinate"), subnodeId, QStringLiteral("z"), std::numeric_limits<double>::quiet_NaN()});
        break;
    }
    return parameters;
}

std::vector<gt::analysis::SensitivityResponse> makeDiagnosticSensitivityResponses(
    const gt::analysis::FormFindingResult& baseResult) {
    std::vector<gt::analysis::SensitivityResponse> responses;
    if (!baseResult.tables.lineElementIds.empty()) {
        responses.push_back({QStringLiteral("internalForce"),
                             baseResult.tables.lineElementIds.front(),
                             QString()});
    }
    if (!baseResult.tables.beamElementRecords.empty()) {
        responses.push_back({QStringLiteral("beamInternalForce"),
                             baseResult.tables.beamElementRecords.front().id,
                             QString()});
    }
    if (!baseResult.tables.solverNodeToSubnodeId.empty()) {
        auto isSupportSolverNode = [&baseResult](int solverNodeId) {
            for (int row = 0; row < baseResult.tables.constraintTable.rows(); ++row) {
                const int type = static_cast<int>(std::llround(baseResult.tables.constraintTable(row, 1)));
                if (type != 1) {
                    continue;
                }
                const int constrainedSolverNodeId =
                    static_cast<int>(std::llround(baseResult.tables.constraintTable(row, 2)));
                if (constrainedSolverNodeId == solverNodeId) {
                    return true;
                }
            }
            return false;
        };
        int responseSubnodeId = baseResult.tables.solverNodeToSubnodeId.front();
        for (int idx = 0; idx < static_cast<int>(baseResult.tables.solverNodeToSubnodeId.size()); ++idx) {
            if (!isSupportSolverNode(idx + 1)) {
                responseSubnodeId = baseResult.tables.solverNodeToSubnodeId[static_cast<std::size_t>(idx)];
                break;
            }
        }
        responses.push_back({QStringLiteral("subnodeDisplacement"),
                             responseSubnodeId,
                             QStringLiteral("z")});
    }
    return responses;
}

std::vector<gt::analysis::SensitivityResponse> makeDiagnosticAllForceResponses(
    const gt::analysis::FormFindingResult& baseResult) {
    std::vector<gt::analysis::SensitivityResponse> responses;
    responses.reserve(baseResult.tables.lineElementIds.size()
                      + baseResult.tables.beamElementRecords.size());
    for (int elementId : baseResult.tables.lineElementIds) {
        responses.push_back({QStringLiteral("internalForce"), elementId, QString()});
    }
    for (const gt::analysis::BeamElementRecord& beam : baseResult.tables.beamElementRecords) {
        responses.push_back({QStringLiteral("beamInternalForce"), beam.id, QString()});
    }
    return responses;
}

std::vector<gt::analysis::SensitivityResponse> makeDiagnosticAllDisplacementResponses(
    const gt::analysis::FormFindingResult& baseResult) {
    std::vector<gt::analysis::SensitivityResponse> responses;
    responses.reserve(baseResult.tables.solverNodeToSubnodeId.size() * 3);
    std::set<int> seenSubnodeIds;
    for (int subnodeId : baseResult.tables.solverNodeToSubnodeId) {
        if (subnodeId <= 0 || !seenSubnodeIds.insert(subnodeId).second) {
            continue;
        }
        responses.push_back({QStringLiteral("subnodeDisplacement"), subnodeId, QStringLiteral("x")});
        responses.push_back({QStringLiteral("subnodeDisplacement"), subnodeId, QStringLiteral("y")});
        responses.push_back({QStringLiteral("subnodeDisplacement"), subnodeId, QStringLiteral("z")});
    }
    return responses;
}

std::vector<gt::analysis::SensitivityParameter> makeDiagnosticTopBeamEaParameters(
    const gt::model::GuiModel& model,
    const gt::analysis::FormFindingResult& baseResult,
    int sampleCount) {
    struct Candidate {
        int beamId = 0;
        double forceMagnitude = 0.0;
    };

    std::vector<Candidate> candidates;
    const int count = std::min(static_cast<int>(baseResult.tables.beamElementRecords.size()),
                               static_cast<int>(baseResult.beamElementForces.size()));
    candidates.reserve(std::max(0, count));
    for (int idx = 0; idx < count; ++idx) {
        const gt::analysis::BeamElementRecord& record =
            baseResult.tables.beamElementRecords[static_cast<std::size_t>(idx)];
        const gt::model::BeamElement* beam = model.findBeamElement(record.id);
        if (beam == nullptr
            || !beam->enabled
            || !(beam->area > 0.0)
            || !(beam->elasticModulus > 0.0)
            || !std::isfinite(beam->area)
            || !std::isfinite(beam->elasticModulus)) {
            continue;
        }
        candidates.push_back({record.id, std::abs(baseResult.beamElementForces[static_cast<std::size_t>(idx)])});
    }
    std::sort(candidates.begin(), candidates.end(), [](const Candidate& lhs, const Candidate& rhs) {
        if (lhs.forceMagnitude == rhs.forceMagnitude) {
            return lhs.beamId < rhs.beamId;
        }
        return lhs.forceMagnitude > rhs.forceMagnitude;
    });

    if (candidates.empty()) {
        return {};
    }
    sampleCount = std::clamp(sampleCount, 1, static_cast<int>(candidates.size()));
    std::vector<gt::analysis::SensitivityParameter> parameters;
    parameters.reserve(static_cast<std::size_t>(sampleCount));
    for (int idx = 0; idx < sampleCount; ++idx) {
        parameters.push_back({QStringLiteral("beamEA"),
                              candidates[static_cast<std::size_t>(idx)].beamId,
                              QString(),
                              std::numeric_limits<double>::quiet_NaN()});
    }
    return parameters;
}

std::vector<gt::analysis::SensitivityParameter> makeDiagnosticAllBeamEaParameters(
    const gt::model::GuiModel& model,
    const gt::analysis::FormFindingResult& baseResult) {
    std::vector<gt::analysis::SensitivityParameter> parameters;
    parameters.reserve(baseResult.tables.beamElementRecords.size());
    for (const gt::analysis::BeamElementRecord& beamRecord : baseResult.tables.beamElementRecords) {
        const gt::model::BeamElement* beam = model.findBeamElement(beamRecord.id);
        if (beam == nullptr
            || !beam->enabled
            || !(beam->area > 0.0)
            || !(beam->elasticModulus > 0.0)
            || !std::isfinite(beam->area)
            || !std::isfinite(beam->elasticModulus)) {
            continue;
        }
        parameters.push_back({QStringLiteral("beamEA"),
                              beamRecord.id,
                              QString(),
                              std::numeric_limits<double>::quiet_NaN()});
    }
    return parameters;
}

std::vector<gt::analysis::SensitivityResponse> makeDiagnosticAllBeamForceResponses(
    const gt::analysis::FormFindingResult& baseResult) {
    std::vector<gt::analysis::SensitivityResponse> responses;
    responses.reserve(baseResult.tables.beamElementRecords.size());
    for (const gt::analysis::BeamElementRecord& beam : baseResult.tables.beamElementRecords) {
        responses.push_back({QStringLiteral("beamInternalForce"), beam.id, QString()});
    }
    return responses;
}

std::vector<gt::analysis::SensitivityParameter> makeDiagnosticSectionAreaParameters(
    const gt::model::GuiModel& model,
    const gt::analysis::FormFindingResult& baseResult) {
    std::vector<gt::analysis::SensitivityParameter> parameters;
    parameters.reserve(baseResult.tables.lineElementIds.size()
                       + baseResult.tables.beamElementRecords.size());
    for (int elementId : baseResult.tables.lineElementIds) {
        const gt::model::Element* element = model.findElement(elementId);
        if (element == nullptr || !gt::model::isLineElement(*element)) {
            continue;
        }
        if (!(element->area > 0.0)
            || !(element->elasticModulus > 0.0)
            || !std::isfinite(element->area)
            || !std::isfinite(element->elasticModulus)) {
            continue;
        }
        parameters.push_back({QStringLiteral("lineEA"), elementId, QString(), std::numeric_limits<double>::quiet_NaN()});
        if (element->analysisType == 1) {
            parameters.push_back({QStringLiteral("lineInitialStrain"), elementId, QString(), std::numeric_limits<double>::quiet_NaN()});
        }
    }
    for (const gt::analysis::BeamElementRecord& beamRecord : baseResult.tables.beamElementRecords) {
        const gt::model::BeamElement* beam = model.findBeamElement(beamRecord.id);
        if (beam == nullptr || !beam->enabled) {
            continue;
        }
        if (!(beam->area > 0.0)
            || !(beam->elasticModulus > 0.0)
            || !std::isfinite(beam->area)
            || !std::isfinite(beam->elasticModulus)) {
            continue;
        }
        parameters.push_back({QStringLiteral("beamEA"), beamRecord.id, QString(), std::numeric_limits<double>::quiet_NaN()});
    }
    return parameters;
}

struct DiagnosticSectionQuantities {
    int beamCount = 0;
    int lineCount = 0;
    double beamVolumeM3 = 0.0;
    double lineVolumeM3 = 0.0;
    double beamMassKg = 0.0;
    double lineMassKg = 0.0;

    double totalVolumeM3() const { return beamVolumeM3 + lineVolumeM3; }
    double totalMassKg() const { return beamMassKg + lineMassKg; }
};

double diagnosticBeamLength(const gt::model::GuiModel& model, const gt::model::BeamElement& beam) {
    double length = 0.0;
    if (beam.startSubnodeId > 0 && beam.endSubnodeId > 0) {
        length = model.sequenceLengthPrecise({beam.startSubnodeId, beam.endSubnodeId});
    }
    if (!(length > 0.0) || !std::isfinite(length)) {
        length = (beam.referenceEnd - beam.referenceStart).norm();
    }
    return std::isfinite(length) && length > 0.0 ? length : 0.0;
}

DiagnosticSectionQuantities diagnosticSectionQuantities(const gt::model::GuiModel& model) {
    DiagnosticSectionQuantities quantities;
    for (const gt::model::BeamElement& beam : model.beamElements()) {
        if (!beam.enabled || !(beam.area > 0.0) || !std::isfinite(beam.area)) {
            continue;
        }
        const double length = diagnosticBeamLength(model, beam);
        if (!(length > 0.0)) {
            continue;
        }
        ++quantities.beamCount;
        const double volume = beam.area * length;
        quantities.beamVolumeM3 += volume;
        if (beam.density > 0.0 && std::isfinite(beam.density)) {
            quantities.beamMassKg += volume * beam.density;
        }
    }
    for (const gt::model::Element& element : model.elements()) {
        if (!gt::model::isLineElement(element) || !(element.area > 0.0) || !std::isfinite(element.area)) {
            continue;
        }
        const double length = model.lineElementLengthPrecise(element);
        if (!(length > 0.0) || !std::isfinite(length)) {
            continue;
        }
        ++quantities.lineCount;
        const double volume = element.area * length;
        quantities.lineVolumeM3 += volume;
        if (element.density > 0.0 && std::isfinite(element.density)) {
            quantities.lineMassKg += volume * element.density;
        }
    }
    return quantities;
}

std::vector<gt::analysis::SectionOptimizationService::LoadCase::LoadFactor>
diagnosticReferencedLoadFactors(const gt::model::GuiModel& model) {
    std::set<int> referencedGroupIds;
    const auto addGroup = [&referencedGroupIds](int groupId) {
        if (groupId > 0) {
            referencedGroupIds.insert(groupId);
        }
    };
    for (const gt::model::PointLoad& load : model.loads()) {
        addGroup(load.groupId);
    }
    for (const gt::model::LineLoad& load : model.lineLoads()) {
        addGroup(load.groupId);
    }
    for (const gt::model::SurfaceLoad& load : model.surfaceLoads()) {
        addGroup(load.groupId);
    }
    for (const gt::model::TemperatureLoad& load : model.temperatureLoads()) {
        addGroup(load.groupId);
    }
    for (const gt::model::InflationLoad& load : model.inflationLoads()) {
        addGroup(load.groupId);
    }

    std::vector<gt::analysis::SectionOptimizationService::LoadCase::LoadFactor> factors;
    factors.reserve(referencedGroupIds.size());
    for (const gt::model::LoadGroup& group : model.loadGroups()) {
        if (referencedGroupIds.contains(group.id)) {
            factors.push_back({group.id, 1.0});
        }
    }
    for (int groupId : referencedGroupIds) {
        const bool alreadyAdded = std::any_of(factors.begin(),
                                              factors.end(),
                                              [groupId](const auto& factor) {
                                                  return factor.loadGroupId == groupId;
                                              });
        if (!alreadyAdded) {
            factors.push_back({groupId, 1.0});
        }
    }
    return factors;
}

QString diagnosticFormatLoadFactors(
    const std::vector<gt::analysis::SectionOptimizationService::LoadCase::LoadFactor>& factors) {
    QStringList parts;
    parts.reserve(static_cast<int>(factors.size()));
    for (const auto& factor : factors) {
        parts.push_back(QStringLiteral("%1:%2").arg(factor.loadGroupId).arg(factor.factor, 0, 'g', 6));
    }
    return parts.join(QStringLiteral("|"));
}

int diagnoseSectionOptimization(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-section-optimize <project.cgcs> [maxIterations] [lp|lp_dense|guard|guard_dense|noguard] [none|gb50017] [steelGrade]\n";
        return 64;
    }
    const QString projectPath = positionalArgs.at(2);
    const int maxIterations =
        positionalArgs.size() >= 4 ? std::clamp(positionalArgs.at(3).toInt(), 1, 20) : 20;
    const QString guardMode =
        positionalArgs.size() >= 5 ? positionalArgs.at(4).trimmed().toLower() : QString();
    const bool useSensitivity =
        guardMode != QStringLiteral("noguard")
        && guardMode != QStringLiteral("false")
        && guardMode != QStringLiteral("0");
    const bool useSensitivityLp =
        guardMode.isEmpty()
        || guardMode == QStringLiteral("lp")
        || guardMode == QStringLiteral("lp_dense");
    const bool useDenseSensitivity =
        positionalArgs.size() >= 5
        && (positionalArgs.at(4).trimmed().toLower() == QStringLiteral("guard_dense")
            || positionalArgs.at(4).trimmed().toLower() == QStringLiteral("lp_dense"));
    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    const gt::model::GuiModel* model = diagnosticAnalysisBaseline(workspace);
    if (model == nullptr) {
        QTextStream(stderr) << "No analysis-ready designed model in project.\n";
        return 3;
    }
    const gt::analysis::AnalysisTask fallbackTask =
        gt::analysis::makeStaticTask(gt::analysis::nextTaskId(workspace.analysisTaskState),
                                     QStringLiteral("Diagnostic Static"));
    const gt::analysis::AnalysisTask* savedTask = firstStaticTask(workspace.analysisTaskState);
    const gt::analysis::AnalysisTask& sourceTask =
        savedTask != nullptr ? *savedTask : fallbackTask;

    gt::analysis::SectionOptimizationService::Options options;
    options.maxIterations = maxIterations;
    options.applyFinalSections = false;
    options.solverOptions = sourceTask.options;
    if (positionalArgs.size() >= 6) {
        options.designCode = positionalArgs.at(5).trimmed().toLower();
    }
    if (positionalArgs.size() >= 7) {
        options.steelGrade = positionalArgs.at(6).trimmed().toUpper();
    }
    gt::analysis::SectionOptimizationService::LoadCase loadCase;
    loadCase.name = sourceTask.name.trimmed().isEmpty()
                        ? QStringLiteral("Diagnostic Static")
                        : sourceTask.name.trimmed();
    for (int groupId : sourceTask.options.activeLoadGroupIds) {
        loadCase.loadFactors.push_back({groupId, 1.0});
    }
    if (loadCase.loadFactors.empty()) {
        loadCase.name = QStringLiteral("Diagnostic All Referenced Loads");
        loadCase.loadFactors = diagnosticReferencedLoadFactors(*model);
    }
    options.loadCases.push_back(std::move(loadCase));

    QElapsedTimer timer;
    timer.start();
    gt::model::GuiModel optimizedModel;
    const auto result =
        gt::analysis::SectionOptimizationService::run(*model, options, &optimizedModel);
    const DiagnosticSectionQuantities initialQuantities = diagnosticSectionQuantities(*model);
    const DiagnosticSectionQuantities finalQuantities = diagnosticSectionQuantities(optimizedModel);

    int cumulativeChanged = 0;
    int cumulativeIncreased = 0;
    int cumulativeDecreased = 0;
    double finalMaxUtilization = 0.0;
    double finalMeanUtilization = 0.0;
    QString finalMaxKind;
    int finalMaxId = 0;
    int finalAboveHigh = 0;
    int finalInBand = 0;
    int finalBelowLow = 0;
    const double high = std::clamp(options.targetUtilization, 0.2, 1.5);
    const double low =
        std::clamp(high - std::clamp(options.decreaseTargetUtilizationOffset, 0.0, 0.6), 0.2, high);

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(10);
    out << "project," << projectPath
        << ",taskName," << sourceTask.name
        << ",maxIterations," << maxIterations
        << ",loadCaseName," << options.loadCases.front().name
        << ",loadFactors," << diagnosticFormatLoadFactors(options.loadCases.front().loadFactors)
        << "\n";
    for (const auto& iteration : result.iterations) {
        int changed = 0;
        int increased = 0;
        int decreased = 0;
        int aboveHigh = 0;
        int inBand = 0;
        int belowLow = 0;
        double sum = 0.0;
        double maxUtilization = 0.0;
        QString maxKind;
        int maxId = 0;
        for (const auto& action : iteration.actions) {
            if (action.changed) {
                ++changed;
                if (action.sectionAreaChange > 0) {
                    ++increased;
                } else if (action.sectionAreaChange < 0) {
                    ++decreased;
                }
            }
            const double utilization = std::isfinite(action.utilization) ? action.utilization : 0.0;
            sum += utilization;
            if (utilization > maxUtilization) {
                maxUtilization = utilization;
                maxKind = action.targetKind;
                maxId = action.targetId;
            }
            if (utilization > high) {
                ++aboveHigh;
            } else if (utilization < low) {
                ++belowLow;
            } else {
                ++inBand;
            }
        }
        cumulativeChanged += changed;
        cumulativeIncreased += increased;
        cumulativeDecreased += decreased;
        const double mean =
            iteration.actions.empty() ? 0.0 : sum / static_cast<double>(iteration.actions.size());
        finalMaxUtilization = maxUtilization;
        finalMeanUtilization = mean;
        finalMaxKind = maxKind;
        finalMaxId = maxId;
        finalAboveHigh = aboveHigh;
        finalInBand = inBand;
        finalBelowLow = belowLow;

        out << "iteration," << iteration.index
            << ",changed," << changed
            << ",increased," << increased
            << ",decreased," << decreased
            << ",maxUtilization," << maxUtilization
            << ",maxKind," << maxKind
            << ",maxId," << maxId
            << ",aboveHigh," << aboveHigh
            << ",inBand," << inBand
            << ",belowLow," << belowLow
            << ",meanUtilization," << mean
            << ",message," << iteration.message << "\n";
    }
    out << "final"
        << ",ok," << (result.ok ? 1 : 0)
        << ",oscillationDetected," << (result.oscillationDetected ? 1 : 0)
        << ",stopReason," << result.stopReason
        << ",cumulativeChanged," << cumulativeChanged
        << ",cumulativeIncreased," << cumulativeIncreased
        << ",cumulativeDecreased," << cumulativeDecreased
        << ",maxUtilization," << finalMaxUtilization
        << ",maxKind," << finalMaxKind
        << ",maxId," << finalMaxId
        << ",meanUtilization," << finalMeanUtilization
        << ",aboveHigh," << finalAboveHigh
        << ",inBand," << finalInBand
        << ",belowLow," << finalBelowLow
        << ",initialMassKg," << initialQuantities.totalMassKg()
        << ",finalMassKg," << finalQuantities.totalMassKg()
        << ",massChangeKg," << finalQuantities.totalMassKg() - initialQuantities.totalMassKg()
        << ",initialVolumeM3," << initialQuantities.totalVolumeM3()
        << ",finalVolumeM3," << finalQuantities.totalVolumeM3()
        << ",volumeChangeM3," << finalQuantities.totalVolumeM3() - initialQuantities.totalVolumeM3()
        << ",finalBeamMassKg," << finalQuantities.beamMassKg
        << ",finalLineMassKg," << finalQuantities.lineMassKg
        << ",finalBeamVolumeM3," << finalQuantities.beamVolumeM3
        << ",finalLineVolumeM3," << finalQuantities.lineVolumeM3
        << ",quantityBeamCount," << finalQuantities.beamCount
        << ",quantityLineCount," << finalQuantities.lineCount
        << ",elapsedMs," << timer.elapsed()
        << ",message," << result.message << "\n";
    out << "design"
        << ",code," << options.designCode
        << ",satisfied," << (result.designSatisfied ? 1 : 0)
        << ",verifiedByFreshAnalysis," << (result.finalVerificationAnalyzed ? 1 : 0)
        << ",members," << static_cast<int>(result.designChecks.size())
        << ",failed," << result.failedMemberCount
        << ",capacityExceeded," << result.capacityExceededCount
        << ",slackCables," << result.slackCableCount
        << ",maxUtilization," << result.maxDesignUtilization << "\n";
    for (const auto& check : result.designChecks) {
        if (check.passed) {
            continue;
        }
        out << "designFail,"
            << check.targetKind << "," << check.targetId
            << ",type," << check.memberType
            << ",section," << check.sectionName
            << ",governing," << check.governing
            << ",case," << check.governingLoadCase
            << ",utilization," << check.utilization
            << ",slack," << (check.slack ? 1 : 0)
            << ",capacityExceeded," << (check.capacityExceeded ? 1 : 0) << "\n";
    }
    return result.ok ? 0 : 7;
}

int diagnoseSectionSensitivitySparsity(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-section-sensitivity-sparsity <project.cgcs> [sampleCount|all]\n";
        return 64;
    }

    const QString projectPath = positionalArgs.at(2);
    const QString sampleText =
        positionalArgs.size() >= 4 ? positionalArgs.at(3).trimmed().toLower() : QStringLiteral("300");
    const bool useAllParameters =
        sampleText == QStringLiteral("all") || sampleText == QStringLiteral("full");
    int sampleCount = 300;
    if (!useAllParameters) {
        bool ok = false;
        sampleCount = sampleText.toInt(&ok);
        if (!ok) {
            sampleCount = 300;
        }
        sampleCount = std::clamp(sampleCount, 1, 10000);
    }

    QElapsedTimer totalTimer;
    totalTimer.start();
    QElapsedTimer timer;

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    timer.start();
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    const qint64 loadProjectMs = timer.elapsed();

    const gt::model::GuiModel* baselineModelPtr = diagnosticAnalysisBaseline(workspace);
    if (baselineModelPtr == nullptr) {
        QTextStream(stderr) << "No analysis-ready designed model in project.\n";
        return 3;
    }
    const gt::analysis::AnalysisTask fallbackStaticTask =
        gt::analysis::makeStaticTask(gt::analysis::nextTaskId(workspace.analysisTaskState),
                                     QStringLiteral("Diagnostic Static"));
    const gt::analysis::AnalysisTask* savedStaticTask = firstStaticTask(workspace.analysisTaskState);
    gt::analysis::AnalysisTask sourceTask =
        savedStaticTask != nullptr ? *savedStaticTask : fallbackStaticTask;
    if (sourceTask.options.activeLoadGroupIds.empty()) {
        const auto loadFactors = diagnosticReferencedLoadFactors(*baselineModelPtr);
        sourceTask.options.activeLoadGroupIds.clear();
        sourceTask.options.activeLoadGroupIds.reserve(loadFactors.size());
        for (const auto& factor : loadFactors) {
            sourceTask.options.activeLoadGroupIds.push_back(factor.loadGroupId);
        }
        sourceTask.options.considerLoads = !sourceTask.options.activeLoadGroupIds.empty();
        if (sourceTask.options.considerLoads) {
            sourceTask.name = QStringLiteral("Diagnostic All Referenced Loads");
        }
    }

    gt::analysis::FormFindingResult initialBaseResult;
    gt::model::GuiModel unusedStaticBaseModel;
    QString baseError;
    if (!resolveDiagnosticStaticBase(workspace,
                                     &initialBaseResult,
                                     &unusedStaticBaseModel,
                                     &baseError)) {
        QTextStream(stderr) << "Failed to resolve initial static base: " << baseError << "\n";
        return 4;
    }

    gt::analysis::FormFindingResult baseResult;
    timer.restart();
    if (!solveDiagnosticStaticModel(*baselineModelPtr,
                                    sourceTask,
                                    initialBaseResult,
                                    &baseResult,
                                    &baseError)) {
        QTextStream(stderr) << "Failed to solve static base result: " << baseError << "\n";
        return 5;
    }
    const qint64 baseSolveMs = timer.elapsed();
    const QString baseSource =
        sourceTask.name.trimmed().isEmpty() ? QStringLiteral("Diagnostic Static") : sourceTask.name.trimmed();

    const std::vector<gt::analysis::SensitivityParameter> parameters =
        useAllParameters
            ? makeDiagnosticAllBeamEaParameters(*baselineModelPtr, baseResult)
            : makeDiagnosticTopBeamEaParameters(*baselineModelPtr, baseResult, sampleCount);
    const std::vector<gt::analysis::SensitivityResponse> responses =
        makeDiagnosticAllBeamForceResponses(baseResult);
    if (parameters.empty() || responses.empty()) {
        QTextStream(stderr) << "No beam EA parameters or beam force responses in project.\n";
        return 4;
    }

    std::vector<double> parameterElasticModuli(parameters.size(), 1.0);
    for (std::size_t col = 0; col < parameters.size(); ++col) {
        const gt::analysis::SensitivityParameter& parameter = parameters[col];
        const gt::model::BeamElement* beam = baselineModelPtr->findBeamElement(parameter.targetId);
        if (beam != nullptr && beam->elasticModulus > 0.0 && std::isfinite(beam->elasticModulus)) {
            parameterElasticModuli[col] = beam->elasticModulus;
        }
    }

    gt::analysis::SensitivityOptions sensitivityOptions;
    sensitivityOptions.useSparseSolve = true;
    sensitivityOptions.sparseSolveResidualTolerance = 1.0e-8;
    timer.restart();
    const gt::analysis::SensitivityResult sensitivity =
        gt::analysis::SensitivityAnalysisService::analyze(baseResult,
                                                          parameters,
                                                          responses,
                                                          sensitivityOptions);
    const qint64 sensitivityMs = timer.elapsed();

    const gt::math::Matrix& matrix = sensitivity.responseSensitivity;
    const int rows = static_cast<int>(matrix.rows());
    const int cols = static_cast<int>(matrix.cols());
    const qint64 entryCount = static_cast<qint64>(rows) * static_cast<qint64>(cols);
    const std::vector<double> rawThresholds{
        0.0, 1.0e-18, 1.0e-16, 1.0e-14, 1.0e-12, 1.0e-10, 1.0e-8,
        3.0e-8, 1.0e-7, 3.0e-7, 1.0e-6, 3.0e-6, 1.0e-5, 3.0e-5,
        1.0e-4, 3.0e-4, 1.0e-3};
    const std::vector<double> lpThresholds{
        0.0, 1.0e-8, 1.0e-6, 1.0e-4, 1.0e-2, 1.0, 10.0, 100.0,
        1.0e3, 1.0e4, 1.0e5, 1.0e6, 1.0e7, 3.0e7, 1.0e8};
    const std::vector<double> relativeThresholds{
        1.0e-12, 1.0e-10, 1.0e-8, 1.0e-6, 1.0e-4, 3.0e-4,
        1.0e-3, 3.0e-3, 1.0e-2, 3.0e-2, 1.0e-1, 2.0e-1, 5.0e-1};
    const std::vector<double> rowRelativeThresholds{
        1.0e-4, 3.0e-4, 1.0e-3, 3.0e-3, 1.0e-2, 3.0e-2, 1.0e-1};
    const std::vector<double> quantileLevels{
        0.0, 0.25, 0.5, 0.75, 0.90, 0.95, 0.99, 0.999, 1.0};
    std::vector<qint64> rawCounts(rawThresholds.size(), 0);
    std::vector<qint64> lpCounts(lpThresholds.size(), 0);
    std::vector<qint64> rawRelativeCounts(relativeThresholds.size(), 0);
    std::vector<qint64> lpRelativeCounts(relativeThresholds.size(), 0);
    std::vector<qint64> lpRowRelativeCounts(rowRelativeThresholds.size(), 0);
    std::vector<qint64> lpRowRelativeMinCounts(rowRelativeThresholds.size(), std::numeric_limits<qint64>::max());
    std::vector<qint64> lpRowRelativeMaxCounts(rowRelativeThresholds.size(), 0);
    std::vector<double> rawAbsValues;
    std::vector<double> lpAbsValues;
    if (entryCount > 0) {
        rawAbsValues.reserve(static_cast<std::size_t>(entryCount));
        lpAbsValues.reserve(static_cast<std::size_t>(entryCount));
    }
    qint64 finiteCount = 0;
    qint64 exactZeroCount = 0;
    qint64 nonFiniteCount = 0;
    double rawMaxAbs = 0.0;
    double rawSumAbs = 0.0;
    double lpMaxAbs = 0.0;
    double lpSumAbs = 0.0;

    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            const double value = matrix(row, col);
            if (!std::isfinite(value)) {
                ++nonFiniteCount;
                continue;
            }
            const double rawAbs = std::abs(value);
            const double lpAbs =
                rawAbs * parameterElasticModuli[static_cast<std::size_t>(col)];
            rawAbsValues.push_back(rawAbs);
            lpAbsValues.push_back(lpAbs);
            ++finiteCount;
            if (rawAbs == 0.0) {
                ++exactZeroCount;
            }
            rawMaxAbs = std::max(rawMaxAbs, rawAbs);
            rawSumAbs += rawAbs;
            lpMaxAbs = std::max(lpMaxAbs, lpAbs);
            lpSumAbs += lpAbs;
            for (std::size_t idx = 0; idx < rawThresholds.size(); ++idx) {
                if (rawAbs > rawThresholds[idx]) {
                    ++rawCounts[idx];
                }
            }
            for (std::size_t idx = 0; idx < lpThresholds.size(); ++idx) {
                if (lpAbs > lpThresholds[idx]) {
                    ++lpCounts[idx];
                }
            }
        }
    }

    if (rawMaxAbs > 0.0 || lpMaxAbs > 0.0) {
        for (int row = 0; row < rows; ++row) {
            for (int col = 0; col < cols; ++col) {
                const double value = matrix(row, col);
                if (!std::isfinite(value)) {
                    continue;
                }
                const double rawAbs = std::abs(value);
                const double lpAbs =
                    rawAbs * parameterElasticModuli[static_cast<std::size_t>(col)];
                for (std::size_t idx = 0; idx < relativeThresholds.size(); ++idx) {
                    if (rawMaxAbs > 0.0 && rawAbs > rawMaxAbs * relativeThresholds[idx]) {
                        ++rawRelativeCounts[idx];
                    }
                    if (lpMaxAbs > 0.0 && lpAbs > lpMaxAbs * relativeThresholds[idx]) {
                        ++lpRelativeCounts[idx];
                    }
                }
            }
        }
    }

    if (cols > 0) {
        for (int row = 0; row < rows; ++row) {
            double rowMax = 0.0;
            for (int col = 0; col < cols; ++col) {
                const double value = matrix(row, col);
                if (!std::isfinite(value)) {
                    continue;
                }
                const double lpAbs =
                    std::abs(value) * parameterElasticModuli[static_cast<std::size_t>(col)];
                rowMax = std::max(rowMax, lpAbs);
            }
            for (std::size_t thresholdIndex = 0; thresholdIndex < rowRelativeThresholds.size(); ++thresholdIndex) {
                qint64 rowCount = 0;
                const double threshold = rowMax * rowRelativeThresholds[thresholdIndex];
                if (rowMax > 0.0 && std::isfinite(threshold)) {
                    for (int col = 0; col < cols; ++col) {
                        const double value = matrix(row, col);
                        if (!std::isfinite(value)) {
                            continue;
                        }
                        const double lpAbs =
                            std::abs(value) * parameterElasticModuli[static_cast<std::size_t>(col)];
                        if (lpAbs >= threshold) {
                            ++rowCount;
                        }
                    }
                }
                lpRowRelativeCounts[thresholdIndex] += rowCount;
                lpRowRelativeMinCounts[thresholdIndex] =
                    std::min(lpRowRelativeMinCounts[thresholdIndex], rowCount);
                lpRowRelativeMaxCounts[thresholdIndex] =
                    std::max(lpRowRelativeMaxCounts[thresholdIndex], rowCount);
            }
        }
    }

    auto ratio = [](qint64 count, qint64 total) -> double {
        return total > 0 ? static_cast<double>(count) / static_cast<double>(total) : 0.0;
    };
    std::sort(rawAbsValues.begin(), rawAbsValues.end());
    std::sort(lpAbsValues.begin(), lpAbsValues.end());
    auto quantileValue = [](const std::vector<double>& values, double probability) -> double {
        if (values.empty()) {
            return 0.0;
        }
        const double clamped = std::clamp(probability, 0.0, 1.0);
        const double position = clamped * static_cast<double>(values.size() - 1);
        const std::size_t lower = static_cast<std::size_t>(std::floor(position));
        const std::size_t upper = static_cast<std::size_t>(std::ceil(position));
        if (lower == upper) {
            return values[lower];
        }
        const double fraction = position - static_cast<double>(lower);
        return values[lower] * (1.0 - fraction) + values[upper] * fraction;
    };

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(10);
    out << "project," << projectPath << "\n";
    out << "baseSource," << baseSource << "\n";
    out << "mode," << (useAllParameters ? "all" : "sample")
        << ",requestedSampleCount," << (useAllParameters ? 0 : sampleCount) << "\n";
    out << "loadProjectMs," << loadProjectMs << "\n";
    out << "baseSolveMs," << baseSolveMs << "\n";
    out << "sensitivityMs," << sensitivityMs << "\n";
    out << "totalMs," << totalTimer.elapsed() << "\n";
    out << "staticExitFlag," << baseResult.exitFlag
        << ",staticIterations," << baseResult.output.iterations
        << ",staticResidualNorm," << (baseResult.residual.size() > 0 ? baseResult.residual.norm() : 0.0)
        << "\n";
    out << "success," << (sensitivity.success ? 1 : 0)
        << ",linearSolveMethod," << sensitivity.linearSolveMethod
        << ",jacobianConditionEstimate," << sensitivity.jacobianConditionEstimate
        << ",parametricBuildMs," << sensitivity.parametricBuildTimeMs
        << ",linearSolveMs," << sensitivity.linearSolveTimeMs
        << ",derivativeEvalMs," << sensitivity.derivativeEvalTimeMs
        << "\n";
    out << "beamResponseCount," << responses.size()
        << ",beamParameterCount," << parameters.size()
        << ",matrixRows," << rows
        << ",matrixCols," << cols
        << ",entryCount," << entryCount
        << "\n";
    out << "finiteCount," << finiteCount
        << ",nonFiniteCount," << nonFiniteCount
        << ",exactZeroCount," << exactZeroCount
        << ",exactZeroRatio," << ratio(exactZeroCount, finiteCount)
        << "\n";
    out << "rawMaxAbs," << rawMaxAbs
        << ",rawMeanAbs," << (finiteCount > 0 ? rawSumAbs / static_cast<double>(finiteCount) : 0.0)
        << "\n";
    out << "lpCoeffMaxAbs," << lpMaxAbs
        << ",lpCoeffMeanAbs," << (finiteCount > 0 ? lpSumAbs / static_cast<double>(finiteCount) : 0.0)
        << "\n";
    for (double probability : quantileLevels) {
        out << "rawAbsQuantile," << probability
            << ",value," << quantileValue(rawAbsValues, probability)
            << "\n";
    }
    for (double probability : quantileLevels) {
        out << "lpCoeffAbsQuantile," << probability
            << ",value," << quantileValue(lpAbsValues, probability)
            << "\n";
    }
    for (std::size_t idx = 0; idx < rawThresholds.size(); ++idx) {
        out << "rawThreshold," << rawThresholds[idx]
            << ",nonzeroCount," << rawCounts[idx]
            << ",nonzeroRatio," << ratio(rawCounts[idx], finiteCount)
            << "\n";
    }
    for (std::size_t idx = 0; idx < lpThresholds.size(); ++idx) {
        out << "lpCoeffThreshold," << lpThresholds[idx]
            << ",nonzeroCount," << lpCounts[idx]
            << ",nonzeroRatio," << ratio(lpCounts[idx], finiteCount)
            << "\n";
    }
    for (std::size_t idx = 0; idx < relativeThresholds.size(); ++idx) {
        out << "rawRelativeThreshold," << relativeThresholds[idx]
            << ",nonzeroCount," << rawRelativeCounts[idx]
            << ",nonzeroRatio," << ratio(rawRelativeCounts[idx], finiteCount)
            << "\n";
    }
    for (std::size_t idx = 0; idx < relativeThresholds.size(); ++idx) {
        out << "lpCoeffRelativeThreshold," << relativeThresholds[idx]
            << ",nonzeroCount," << lpRelativeCounts[idx]
            << ",nonzeroRatio," << ratio(lpRelativeCounts[idx], finiteCount)
            << "\n";
    }
    for (std::size_t idx = 0; idx < rowRelativeThresholds.size(); ++idx) {
        const qint64 minCount =
            lpRowRelativeMinCounts[idx] == std::numeric_limits<qint64>::max()
                ? 0
                : lpRowRelativeMinCounts[idx];
        out << "lpCoeffRowRelativeThreshold," << rowRelativeThresholds[idx]
            << ",nonzeroCount," << lpRowRelativeCounts[idx]
            << ",nonzeroRatio," << ratio(lpRowRelativeCounts[idx], finiteCount)
            << ",meanRowCount," << (rows > 0 ? static_cast<double>(lpRowRelativeCounts[idx]) / static_cast<double>(rows) : 0.0)
            << ",minRowCount," << minCount
            << ",maxRowCount," << lpRowRelativeMaxCounts[idx]
            << "\n";
    }
    for (const QString& warning : sensitivity.warnings) {
        out << "warning," << warning << "\n";
    }

    return sensitivity.success ? 0 : 5;
}

std::vector<int> diagnosticNodeSequenceFromElementRow(const gt::math::Matrix& elementTable, int row) {
    std::vector<int> sequence;
    if (row < 0 || row >= elementTable.rows() || elementTable.cols() < 6) {
        return sequence;
    }
    const int nodeCount = std::max(0, static_cast<int>(std::llround(elementTable(row, 5))));
    sequence.reserve(static_cast<std::size_t>(nodeCount));
    for (int idx = 0; idx < nodeCount && 6 + idx < elementTable.cols(); ++idx) {
        const int solverNodeId = static_cast<int>(std::llround(elementTable(row, 6 + idx)));
        if (solverNodeId > 0) {
            sequence.push_back(solverNodeId);
        }
    }
    return sequence;
}

gt::math::Vector diagnosticCoerceState(const gt::analysis::FormFindingResult& result, int unknownNumber) {
    gt::math::Vector state = gt::math::Vector::Zero(unknownNumber);
    const int count = std::min<int>(result.solution.size(), unknownNumber);
    if (count > 0) {
        state.head(count) = result.solution.head(count);
    }
    return state;
}

QString diagnosticDofLabel(const gt::analysis::SolverTables& tables, int dofIndex) {
    for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0) {
            continue;
        }
        int count = 0;
        QStringList names;
        if (record.solverType == 3 || record.solverType == 6) {
            count = 6;
            names = {QStringLiteral("x"), QStringLiteral("y"), QStringLiteral("z"),
                     QStringLiteral("rx"), QStringLiteral("ry"), QStringLiteral("rz")};
        } else if (record.solverType == 2) {
            count = 5;
            names = {QStringLiteral("x"), QStringLiteral("y"), QStringLiteral("z"),
                     QStringLiteral("phi"), QStringLiteral("theta")};
        } else if (record.solverType == 4) {
            count = 3;
            names = {QStringLiteral("x"), QStringLiteral("y"), QStringLiteral("z")};
        }
        if (count <= 0 || dofIndex < record.baseIndex || dofIndex >= record.baseIndex + count) {
            continue;
        }
        const QString component = names.value(dofIndex - record.baseIndex, QStringLiteral("dof"));
        const QString subnodes = [&record]() {
            QStringList ids;
            for (int id : record.activeSubnodeIds) {
                ids.push_back(QString::number(id));
            }
            return ids.join(QLatin1Char('|'));
        }();
        return QStringLiteral("bodyNode=%1,kind=%2,type=%3,component=%4,subnodes=%5")
            .arg(record.nodeId)
            .arg(record.kind)
            .arg(record.solverType)
            .arg(component)
            .arg(subnodes);
    }
    return QStringLiteral("unknownDof=%1").arg(dofIndex);
}

int diagnoseConditioning(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr) << "Usage: cgcs --diagnose-conditioning <project.cgcs> [--no-loads]\n";
        return 64;
    }

    const QString projectPath = positionalArgs.at(2);
    const bool noExternalLoads = args.contains(QStringLiteral("--no-loads"));

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    const gt::model::GuiModel* baselineModelPtr = diagnosticAnalysisBaseline(workspace);
    if (baselineModelPtr == nullptr) {
        QTextStream(stderr) << "No analysis-ready designed model in project.\n";
        return 3;
    }

    const gt::analysis::AnalysisTask fallbackStaticTask =
        gt::analysis::makeStaticTask(gt::analysis::nextTaskId(workspace.analysisTaskState),
                                     QStringLiteral("Diagnostic Static"));
    const gt::analysis::AnalysisTask* savedStaticTask = firstStaticTask(workspace.analysisTaskState);
    gt::analysis::AnalysisTask sourceTask =
        savedStaticTask != nullptr ? *savedStaticTask : fallbackStaticTask;
    if (sourceTask.options.activeLoadGroupIds.empty()) {
        const auto loadFactors = diagnosticReferencedLoadFactors(*baselineModelPtr);
        sourceTask.options.activeLoadGroupIds.clear();
        sourceTask.options.activeLoadGroupIds.reserve(loadFactors.size());
        for (const auto& factor : loadFactors) {
            sourceTask.options.activeLoadGroupIds.push_back(factor.loadGroupId);
        }
        sourceTask.options.considerLoads = !sourceTask.options.activeLoadGroupIds.empty();
    }
    if (noExternalLoads) {
        sourceTask.name = QStringLiteral("Diagnostic No Loads");
        sourceTask.options.considerLoads = false;
        sourceTask.options.considerSelfWeight = false;
        sourceTask.options.activeLoadGroupIds.clear();
        sourceTask.options.loadGroupFactors.clear();
        sourceTask.staticResult.loadSteppingEnabled = false;
        sourceTask.staticResult.stepCount = 1;
        sourceTask.staticResult.steppedLoadGroupIds.clear();
        sourceTask.staticResult.steppedLoadGroupId = 0;
    }

    gt::analysis::FormFindingResult initialBaseResult;
    gt::model::GuiModel unusedStaticBaseModel;
    QString baseError;
    if (!resolveDiagnosticStaticBase(workspace,
                                     &initialBaseResult,
                                     &unusedStaticBaseModel,
                                     &baseError)) {
        QTextStream(stderr) << "Failed to resolve initial static base: " << baseError << "\n";
        return 4;
    }

    gt::analysis::FormFindingResult baseResult;
    if (!solveDiagnosticStaticModel(*baselineModelPtr,
                                    sourceTask,
                                    initialBaseResult,
                                    &baseResult,
                                    &baseError)) {
        QTextStream(stderr) << "Failed to solve static base result: " << baseError << "\n";
        return 5;
    }

    const gt::analysis::CasadiEquilibriumSystem system =
        gt::analysis::CasadiEquilibriumSystemBuilder::build(baseResult.tables);
    const gt::math::Vector x = diagnosticCoerceState(baseResult, system.unknownNumber);
    if (!system.jacobianFunction || !system.coordinateFunction || system.dofNumber <= 0) {
        QTextStream(stderr) << "Equilibrium system does not expose Jacobian/coordinate functions.\n";
        return 6;
    }

    const gt::math::Matrix jx = system.jacobianFunction(x);
    if (jx.rows() != system.unknownNumber || jx.cols() != system.unknownNumber) {
        QTextStream(stderr) << "Invalid Jacobian dimensions.\n";
        return 7;
    }

    Eigen::JacobiSVD<gt::math::Matrix> svd(jx, Eigen::ComputeFullV);
    const gt::math::Vector singularValues = svd.singularValues();
    const gt::math::Matrix v = svd.matrixV();
    const double maxSingular = singularValues.size() > 0 ? singularValues(0) : 0.0;
    const double minSingular =
        singularValues.size() > 0 ? singularValues(singularValues.size() - 1) : 0.0;
    const double condition =
        minSingular > 0.0 ? maxSingular / minSingular : std::numeric_limits<double>::infinity();

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(12);
    out << "project," << projectPath << "\n";
    out << "noExternalLoads," << (noExternalLoads ? 1 : 0)
        << ",activeLoadGroups," << sourceTask.options.activeLoadGroupIds.size()
        << ",staticExitFlag," << baseResult.exitFlag
        << ",staticIterations," << baseResult.output.iterations
        << ",staticResidualNorm," << (baseResult.residual.size() > 0 ? baseResult.residual.norm() : 0.0)
        << "\n";
    out << "system,dof," << system.dofNumber
        << ",constraints," << system.constraintNumber
        << ",unknowns," << system.unknownNumber
        << ",bodyRecords," << baseResult.tables.bodyRecords.size()
        << ",lineElements," << baseResult.tables.lineElementIds.size()
        << ",beamElements," << baseResult.tables.beamElementRecords.size()
        << "\n";
    int lambdaCursor = 0;
    for (int row = 0; row < baseResult.tables.constraintTable.rows(); ++row) {
        const int type = static_cast<int>(std::llround(baseResult.tables.constraintTable(row, 1)));
        int rowCount = 0;
        if (type == 1) {
            rowCount = 1;
        } else if (type == 2) {
            rowCount = 6;
        } else if (type == 3) {
            rowCount = 3;
        } else if (type == 4) {
            rowCount = 5;
        } else if (type == 5) {
            rowCount = 7;
        } else if (type == 6 || type == 7) {
            rowCount = 1;
        }
        const int solverNodeId =
            baseResult.tables.constraintTable.cols() > 2
                ? static_cast<int>(std::llround(baseResult.tables.constraintTable(row, 2)))
                : 0;
        const int subnodeId =
            solverNodeId > 0
                    && solverNodeId <= static_cast<int>(baseResult.tables.solverNodeToSubnodeId.size())
                ? baseResult.tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverNodeId - 1)]
                : 0;
        out << "constraint,row," << row
            << ",lambdaStart," << lambdaCursor
            << ",lambdaCount," << rowCount
            << ",type," << type
            << ",solverNode," << solverNodeId
            << ",subnode," << subnodeId;
        for (int col = 3; col < baseResult.tables.constraintTable.cols(); ++col) {
            out << ",c" << col << "," << baseResult.tables.constraintTable(row, col);
        }
        out << "\n";
        lambdaCursor += rowCount;
    }
    out << "singular,max," << maxSingular
        << ",min," << minSingular
        << ",condition," << condition << "\n";
    if (system.dofNumber > 0 && system.dofNumber <= jx.rows() && system.dofNumber <= jx.cols()) {
        const gt::math::Matrix qqBlock = jx.topLeftCorner(system.dofNumber, system.dofNumber);
        Eigen::JacobiSVD<gt::math::Matrix> qqSvd(qqBlock, Eigen::ComputeThinU | Eigen::ComputeThinV);
        const gt::math::Vector qqSingularValues = qqSvd.singularValues();
        const double qqMax = qqSingularValues.size() > 0 ? qqSingularValues(0) : 0.0;
        const double qqMin =
            qqSingularValues.size() > 0 ? qqSingularValues(qqSingularValues.size() - 1) : 0.0;
        out << "qqSingular,max," << qqMax
            << ",min," << qqMin
            << ",condition," << (qqMin > 0.0 ? qqMax / qqMin : std::numeric_limits<double>::infinity())
            << "\n";
    }
    const int singularCount = static_cast<int>(singularValues.size());
    const int modeCount = std::min(8, singularCount);
    for (int offset = 0; offset < modeCount; ++offset) {
        const int mode = singularCount - 1 - offset;
        out << "smallSingular,rankFromSmall," << offset
            << ",index," << mode
            << ",value," << singularValues(mode)
            << ",relative," << (maxSingular > 0.0 ? singularValues(mode) / maxSingular : 0.0)
            << "\n";
    }

    const gt::math::Vector qBase = x.head(system.dofNumber);
    const gt::math::Matrix baseCoords = system.coordinateFunction(qBase);
    const double h = 1.0e-6;
    for (int offset = 0; offset < std::min(4, singularCount); ++offset) {
        const int mode = singularCount - 1 - offset;
        const gt::math::Vector stateMode = v.col(mode);
        const gt::math::Vector qMode = stateMode.head(system.dofNumber);
        const double qNorm = qMode.norm();
        const double lambdaNorm =
            system.constraintNumber > 0
                ? stateMode.segment(system.dofNumber, system.constraintNumber).norm()
                : 0.0;
        out << "mode,rankFromSmall," << offset
            << ",singular," << singularValues(mode)
            << ",relative," << (maxSingular > 0.0 ? singularValues(mode) / maxSingular : 0.0)
            << ",qNorm," << qNorm
            << ",lambdaNorm," << lambdaNorm
            << "\n";

        std::vector<std::pair<double, int>> dofMagnitudes;
        dofMagnitudes.reserve(static_cast<std::size_t>(system.unknownNumber));
        for (int idx = 0; idx < system.unknownNumber; ++idx) {
            dofMagnitudes.push_back({std::abs(stateMode(idx)), idx});
        }
        std::sort(dofMagnitudes.begin(), dofMagnitudes.end(), std::greater<>());
        for (int idx = 0; idx < std::min<int>(10, dofMagnitudes.size()); ++idx) {
            const int dofIndex = dofMagnitudes[static_cast<std::size_t>(idx)].second;
            const QString label =
                dofIndex < system.dofNumber
                    ? diagnosticDofLabel(baseResult.tables, dofIndex)
                    : QStringLiteral("lambda=%1").arg(dofIndex - system.dofNumber);
            out << "modeDof,rankFromSmall," << offset
                << ",order," << idx
                << ",index," << dofIndex
                << ",value," << stateMode(dofIndex)
                << "," << label << "\n";
        }

        gt::math::Matrix coordDelta = gt::math::Matrix::Zero(baseCoords.rows(), 3);
        if (qNorm > 0.0 && baseCoords.rows() > 0) {
            const gt::math::Matrix plusCoords = system.coordinateFunction(qBase + h * qMode);
            const gt::math::Matrix minusCoords = system.coordinateFunction(qBase - h * qMode);
            if (plusCoords.rows() == baseCoords.rows()
                && minusCoords.rows() == baseCoords.rows()
                && plusCoords.cols() == 3
                && minusCoords.cols() == 3) {
                coordDelta = (plusCoords - minusCoords) / (2.0 * h);
            }
        }

        std::vector<std::pair<double, int>> nodeMagnitudes;
        nodeMagnitudes.reserve(static_cast<std::size_t>(coordDelta.rows()));
        for (int row = 0; row < coordDelta.rows(); ++row) {
            nodeMagnitudes.push_back({coordDelta.row(row).norm(), row + 1});
        }
        std::sort(nodeMagnitudes.begin(), nodeMagnitudes.end(), std::greater<>());
        for (int idx = 0; idx < std::min<int>(12, nodeMagnitudes.size()); ++idx) {
            const int solverNodeId = nodeMagnitudes[static_cast<std::size_t>(idx)].second;
            const int subnodeId =
                solverNodeId > 0
                        && solverNodeId <= static_cast<int>(baseResult.tables.solverNodeToSubnodeId.size())
                    ? baseResult.tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverNodeId - 1)]
                    : 0;
            out << "modeNode,rankFromSmall," << offset
                << ",order," << idx
                << ",solverNode," << solverNodeId
                << ",subnode," << subnodeId
                << ",deltaNorm," << nodeMagnitudes[static_cast<std::size_t>(idx)].first
                << ",dx," << coordDelta(solverNodeId - 1, 0)
                << ",dy," << coordDelta(solverNodeId - 1, 1)
                << ",dz," << coordDelta(solverNodeId - 1, 2)
                << "\n";
        }

        std::vector<std::tuple<double, int, int, QString>> axialRates;
        const int lineStartRow =
            baseResult.tables.elementTable.rows()
            - static_cast<int>(baseResult.tables.lineElementIds.size());
        for (int lineIndex = 0; lineIndex < static_cast<int>(baseResult.tables.lineElementIds.size()); ++lineIndex) {
            const int row = lineStartRow + lineIndex;
            const std::vector<int> sequence =
                diagnosticNodeSequenceFromElementRow(baseResult.tables.elementTable, row);
            if (sequence.size() != 2) {
                continue;
            }
            const int a = sequence[0] - 1;
            const int b = sequence[1] - 1;
            if (a < 0 || b < 0 || a >= baseCoords.rows() || b >= baseCoords.rows()) {
                continue;
            }
            const gt::math::Vector3 chord = (baseCoords.row(b) - baseCoords.row(a)).transpose();
            const double length = chord.norm();
            if (!(length > 1.0e-12)) {
                continue;
            }
            const gt::math::Vector3 unit = chord / length;
            const gt::math::Vector3 da = coordDelta.row(a).transpose();
            const gt::math::Vector3 db = coordDelta.row(b).transpose();
            const double axialRate = (db - da).dot(unit);
            const int elementId = baseResult.tables.lineElementIds[static_cast<std::size_t>(lineIndex)];
            axialRates.push_back({std::abs(axialRate), elementId, row, QStringLiteral("line")});
        }
        for (int beamIndex = 0; beamIndex < static_cast<int>(baseResult.tables.beamElementRecords.size()); ++beamIndex) {
            const gt::analysis::BeamElementRecord& beam =
                baseResult.tables.beamElementRecords[static_cast<std::size_t>(beamIndex)];
            const int a = beam.startSolverNodeId - 1;
            const int b = beam.endSolverNodeId - 1;
            if (a < 0 || b < 0 || a >= baseCoords.rows() || b >= baseCoords.rows()) {
                continue;
            }
            const gt::math::Vector3 chord = (baseCoords.row(b) - baseCoords.row(a)).transpose();
            const double length = chord.norm();
            if (!(length > 1.0e-12)) {
                continue;
            }
            const gt::math::Vector3 unit = chord / length;
            const gt::math::Vector3 da = coordDelta.row(a).transpose();
            const gt::math::Vector3 db = coordDelta.row(b).transpose();
            const double axialRate = (db - da).dot(unit);
            axialRates.push_back({std::abs(axialRate), beam.id, beamIndex, QStringLiteral("beam")});
        }
        std::sort(axialRates.begin(), axialRates.end(), std::greater<>());
        for (int idx = 0; idx < std::min<int>(12, axialRates.size()); ++idx) {
            const auto& item = axialRates[static_cast<std::size_t>(idx)];
            out << "modeAxialRate,rankFromSmall," << offset
                << ",order," << idx
                << ",kind," << std::get<3>(item)
                << ",id," << std::get<1>(item)
                << ",rowOrIndex," << std::get<2>(item)
                << ",absRate," << std::get<0>(item)
                << "\n";
        }
    }

    return 0;
}

int modelLineForceIndex(const gt::analysis::FormFindingResult& result, int elementId) {
    for (int idx = 0; idx < static_cast<int>(result.tables.modelElementIds.size()); ++idx) {
        if (result.tables.modelElementIds[static_cast<std::size_t>(idx)] == elementId) {
            return idx;
        }
    }
    return -1;
}

int modelBeamForceIndex(const gt::analysis::FormFindingResult& result, int beamId) {
    for (int idx = 0; idx < static_cast<int>(result.tables.beamElementRecords.size()); ++idx) {
        if (result.tables.beamElementRecords[static_cast<std::size_t>(idx)].id == beamId) {
            return idx;
        }
    }
    return -1;
}

int componentIndexForDiagnostic(const QString& component) {
    const QString value = component.trimmed().toLower();
    if (value == QStringLiteral("x") || value == QStringLiteral("dx") || value == QStringLiteral("ux")) {
        return 0;
    }
    if (value == QStringLiteral("y") || value == QStringLiteral("dy") || value == QStringLiteral("uy")) {
        return 1;
    }
    if (value == QStringLiteral("z") || value == QStringLiteral("dz") || value == QStringLiteral("uz")) {
        return 2;
    }
    return -1;
}

bool evaluateDiagnosticSensitivityResponses(
    const gt::analysis::FormFindingResult& result,
    const std::vector<gt::analysis::SensitivityResponse>& responses,
    gt::math::Vector* valuesOut,
    QString* errorMessage) {
    if (valuesOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Invalid response output buffer.");
        }
        return false;
    }

    gt::math::Vector values = gt::math::Vector::Zero(static_cast<int>(responses.size()));
    for (int idx = 0; idx < static_cast<int>(responses.size()); ++idx) {
        const gt::analysis::SensitivityResponse& response = responses[static_cast<std::size_t>(idx)];
        const QString kind = response.kind.trimmed().toLower();
        if (kind == QStringLiteral("internalforce")
            || kind == QStringLiteral("lineinternalforce")
            || kind == QStringLiteral("line_internal_force")) {
            const int forceIndex = modelLineForceIndex(result, response.targetId);
            if (forceIndex < 0 || forceIndex >= static_cast<int>(result.elementForces.size())) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("Line force response %1 is unavailable.")
                                        .arg(response.targetId);
                }
                return false;
            }
            values(idx) = result.elementForces[static_cast<std::size_t>(forceIndex)];
        } else if (kind == QStringLiteral("beaminternalforce")
                   || kind == QStringLiteral("beam_internal_force")) {
            const int forceIndex = modelBeamForceIndex(result, response.targetId);
            if (forceIndex < 0 || forceIndex >= static_cast<int>(result.beamElementForces.size())) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("Beam force response %1 is unavailable.")
                                        .arg(response.targetId);
                }
                return false;
            }
            values(idx) = result.beamElementForces[static_cast<std::size_t>(forceIndex)];
        } else if (kind == QStringLiteral("subnodedisplacement")
                   || kind == QStringLiteral("subnode_displacement")) {
            const auto coordIt = result.solvedSubnodeCoords.find(response.targetId);
            const auto solverIt = result.tables.subnodeIdToSolverId.find(response.targetId);
            const int component = componentIndexForDiagnostic(response.component);
            if (coordIt == result.solvedSubnodeCoords.end()
                || solverIt == result.tables.subnodeIdToSolverId.end()
                || solverIt->second <= 0
                || solverIt->second > result.tables.nodeTable.rows()
                || component < 0) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("Subnode displacement response %1/%2 is unavailable.")
                                        .arg(response.targetId)
                                        .arg(response.component);
                }
                return false;
            }
            const double reference = result.tables.nodeTable(solverIt->second - 1, 1 + component);
            values(idx) = coordIt->second(component) - reference;
        } else {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Unsupported diagnostic response '%1'.")
                                    .arg(response.kind);
            }
            return false;
        }
    }

    *valuesOut = std::move(values);
    return true;
}

bool updateDiagnosticLineParameter(gt::model::GuiModel& model,
                                   const gt::model::Element& element,
                                   const QString& kind,
                                   double value,
                                   QString* errorMessage) {
    if (kind == QStringLiteral("lineea")) {
        const double area = element.elasticModulus > 0.0 ? value / element.elasticModulus : 0.0;
        if (!(area > 0.0) || !std::isfinite(area)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Invalid perturbed line EA for element %1.")
                                    .arg(element.id);
            }
            return false;
        }
        return model.updateElementMaterial(element.id,
                                           element.elasticModulus,
                                           area,
                                           element.density);
    }

    if (kind == QStringLiteral("lineinitialstrain")) {
        if (element.analysisType != 1) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("lineInitialStrain finite difference only supports type1 line element %1.")
                                    .arg(element.id);
            }
            return false;
        }
        const double currentLength = model.lineElementLengthPrecise(element);
        const double restLength = gt::model::restLengthFromInitialStrain(currentLength, value);
        if (!(restLength > 0.0) || !std::isfinite(restLength)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Invalid perturbed initial strain for line element %1.")
                                    .arg(element.id);
            }
            return false;
        }
        return model.updateElement(element.id,
                                   element.analysisType,
                                   element.role,
                                   element.stiffness,
                                   restLength,
                                   element.forceValue,
                                   element.rhoOverE);
    }

    return false;
}

bool updateDiagnosticBeamParameter(gt::model::GuiModel& model,
                                   const gt::model::BeamElement& beam,
                                   const QString& kind,
                                   double value,
                                   QString* errorMessage) {
    gt::model::BeamElementBatchUpdate update;
    if (beam.formulation == gt::model::timoshenkoBeam) {
        update.overwriteSection = true;
        update.sectionLibraryKind = beam.sectionLibraryKind;
        update.sectionName = beam.sectionName;
        update.sectionParameters = beam.sectionParameters;
    }
    if (kind == QStringLiteral("beamea")) {
        const double area = beam.elasticModulus > 0.0 ? value / beam.elasticModulus : 0.0;
        if (!(area > 0.0) || !std::isfinite(area)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Invalid perturbed beam EA for beam %1.").arg(beam.id);
            }
            return false;
        }
        update.overwriteArea = true;
        update.area = area;
        if (beam.density > 0.0 && beam.area > 0.0 && std::isfinite(beam.density) && std::isfinite(beam.area)) {
            update.overwriteDensity = true;
            update.density = beam.density * beam.area / area;
        }
    } else if (kind == QStringLiteral("beameiy")) {
        const double inertia = beam.elasticModulus > 0.0 ? value / beam.elasticModulus : 0.0;
        if (!(inertia > 0.0) || !std::isfinite(inertia)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Invalid perturbed beam EIy for beam %1.").arg(beam.id);
            }
            return false;
        }
        update.overwriteInertiaY = true;
        update.inertiaY = inertia;
    } else if (kind == QStringLiteral("beameiz")) {
        const double inertia = beam.elasticModulus > 0.0 ? value / beam.elasticModulus : 0.0;
        if (!(inertia > 0.0) || !std::isfinite(inertia)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Invalid perturbed beam EIz for beam %1.").arg(beam.id);
            }
            return false;
        }
        update.overwriteInertiaZ = true;
        update.inertiaZ = inertia;
    } else if (kind == QStringLiteral("beamgj")) {
        const double shearModulus = beam.elasticModulus / (2.0 * (1.0 + beam.poissonRatio));
        const double torsion = shearModulus > 0.0 ? value / shearModulus : 0.0;
        if (!(torsion > 0.0) || !std::isfinite(torsion)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Invalid perturbed beam GJ for beam %1.").arg(beam.id);
            }
            return false;
        }
        update.overwriteTorsionConstant = true;
        update.torsionConstant = torsion;
    } else {
        return false;
    }

    int failedCount = 0;
    const int updated = model.updateBeamElementsBatch({beam.id}, update, &failedCount);
    if (updated != 1 || failedCount != 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to update perturbed beam parameter for beam %1.")
                                .arg(beam.id);
        }
        return false;
    }
    return true;
}

gt::math::Vector3 diagnosticSubnodeCoordFromNodes(
    const std::vector<gt::model::GeneralizedNode>& nodes,
    int subnodeId,
    bool* ok = nullptr) {
    for (const gt::model::GeneralizedNode& node : nodes) {
        for (const gt::model::Subnode& subnode : node.subnodes) {
            if (subnode.id == subnodeId) {
                if (ok != nullptr) {
                    *ok = true;
                }
                return subnode.preciseLocalCoord;
            }
        }
    }
    if (ok != nullptr) {
        *ok = false;
    }
    return gt::math::Vector3::Zero();
}

double diagnosticSequenceLengthFromNodes(
    const std::vector<gt::model::GeneralizedNode>& nodes,
    const std::vector<int>& subnodeIds) {
    if (subnodeIds.size() < 2) {
        return 0.0;
    }
    double length = 0.0;
    for (std::size_t idx = 0; idx + 1 < subnodeIds.size(); ++idx) {
        bool hasA = false;
        bool hasB = false;
        const gt::math::Vector3 a = diagnosticSubnodeCoordFromNodes(nodes, subnodeIds[idx], &hasA);
        const gt::math::Vector3 b = diagnosticSubnodeCoordFromNodes(nodes, subnodeIds[idx + 1], &hasB);
        if (!hasA || !hasB) {
            return 0.0;
        }
        length += (b - a).norm();
    }
    return length;
}

bool updateDiagnosticCoordinateParameter(gt::model::GuiModel& model,
                                         int subnodeId,
                                         int component,
                                         double value,
                                         QString* errorMessage) {
    if (subnodeId <= 0 || component < 0 || component >= 3 || !std::isfinite(value)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Invalid coordinate perturbation target/value.");
        }
        return false;
    }

    std::vector<gt::model::GeneralizedNode> nodes = model.generalizedNodes();
    std::vector<gt::model::Element> elements = model.elements();
    std::vector<gt::model::BeamElement> beams = model.beamElements();

    std::unordered_map<int, double> initialStrainByLineId;
    initialStrainByLineId.reserve(elements.size());
    for (const gt::model::Element& element : elements) {
        if (!gt::model::isLineElement(element)
            || element.analysisType != 1
            || !(element.restLength > 1.0e-12)
            || !std::isfinite(element.restLength)) {
            continue;
        }
        const double currentLength = model.lineElementLengthPrecise(element);
        if (currentLength > 0.0 && std::isfinite(currentLength)) {
            initialStrainByLineId[element.id] = currentLength / element.restLength - 1.0;
        }
    }

    bool found = false;
    gt::math::Vector3 delta = gt::math::Vector3::Zero();
    for (gt::model::GeneralizedNode& node : nodes) {
        for (gt::model::Subnode& subnode : node.subnodes) {
            if (subnode.id != subnodeId) {
                continue;
            }
            const double oldValue = subnode.preciseLocalCoord(component);
            delta(component) = value - oldValue;
            subnode.preciseLocalCoord(component) = value;
            subnode.localCoord.setX(static_cast<float>(subnode.preciseLocalCoord(0)));
            subnode.localCoord.setY(static_cast<float>(subnode.preciseLocalCoord(1)));
            subnode.localCoord.setZ(static_cast<float>(subnode.preciseLocalCoord(2)));
            found = true;
            break;
        }
        if (found) {
            break;
        }
    }
    if (!found) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Subnode %1 was not found for coordinate finite difference.")
                                .arg(subnodeId);
        }
        return false;
    }

    for (gt::model::Element& element : elements) {
        if (!gt::model::isLineElement(element) || element.analysisType != 1) {
            continue;
        }
        const auto strainIt = initialStrainByLineId.find(element.id);
        if (strainIt == initialStrainByLineId.end()) {
            continue;
        }
        const double strainScale = 1.0 + strainIt->second;
        const auto pulley = gt::model::linePulleySettings(model, element);
        double currentLength = 0.;
        try {
            currentLength = pulley.isEmpty() ? diagnosticSequenceLengthFromNodes(nodes, element.subnodeIds)
                : gt::model::routedCableLength(element, pulley, [&](int id) {
                      return diagnosticSubnodeCoordFromNodes(nodes, id);
                  });
        } catch (const std::invalid_argument& ex) {
            if (errorMessage) *errorMessage = QString::fromUtf8(ex.what());
            return false;
        }
        if (strainScale > 1.0e-12 && currentLength > 0.0 && std::isfinite(currentLength)) {
            element.restLength = currentLength / strainScale;
        }
    }

    std::vector<gt::model::Constraint> constraints(model.constraints().begin(), model.constraints().end());
    if (!delta.isZero(0.0)) {
        for (gt::model::BeamElement& beam : beams) {
            if (beam.startSubnodeId == subnodeId) {
                beam.referenceStart += delta;
            }
            if (beam.endSubnodeId == subnodeId) {
                beam.referenceEnd += delta;
            }
        }
        // A support's target is an absolute coordinate; the sensitivity parameter
        // supportSubnodeCoordinate moves the node and its support together.
        for (gt::model::Constraint& constraint : constraints) {
            if (constraint.type.trimmed().compare(QStringLiteral("support"), Qt::CaseInsensitive) == 0
                && std::find(constraint.subnodeIds.begin(), constraint.subnodeIds.end(), subnodeId)
                       != constraint.subnodeIds.end()) {
                constraint.precisePrescribedTranslation += delta;
                constraint.prescribedTranslation = QVector3D(static_cast<float>(constraint.precisePrescribedTranslation(0)),
                                                             static_cast<float>(constraint.precisePrescribedTranslation(1)),
                                                             static_cast<float>(constraint.precisePrescribedTranslation(2)));
            }
        }
    }

    model.replaceData(std::move(nodes),
                      std::move(elements),
                      std::vector<gt::model::LoadGroup>(model.loadGroups().begin(), model.loadGroups().end()),
                      std::vector<gt::model::PointLoad>(model.loads().begin(), model.loads().end()),
                      std::vector<gt::model::LineLoad>(model.lineLoads().begin(), model.lineLoads().end()),
                      std::vector<gt::model::SurfaceLoad>(model.surfaceLoads().begin(), model.surfaceLoads().end()),
                      std::move(constraints),
                      std::vector<gt::model::SuperElement>(model.superElements().begin(), model.superElements().end()),
                      std::vector<gt::model::ItemGroup>(model.nodeGroups().begin(), model.nodeGroups().end()),
                      std::vector<gt::model::ItemGroup>(model.elementGroups().begin(), model.elementGroups().end()),
                      std::move(beams),
                      std::vector<gt::model::TemperatureLoad>(model.temperatureLoads().begin(), model.temperatureLoads().end()),
                      std::vector<gt::model::InflationLoad>(model.inflationLoads().begin(), model.inflationLoads().end()));
    return true;
}

bool applyDiagnosticParameterValue(gt::model::GuiModel& model,
                                   const gt::analysis::SensitivityParameter& parameter,
                                   double value,
                                   QString* errorMessage) {
    const QString kind = parameter.kind.trimmed().toLower();
    if (kind == QStringLiteral("lineea") || kind == QStringLiteral("lineinitialstrain")) {
        const gt::model::Element* element = model.findElement(parameter.targetId);
        if (element == nullptr || !gt::model::isLineElement(*element)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Line element %1 was not found for finite difference.")
                                    .arg(parameter.targetId);
            }
            return false;
        }
        const gt::model::Element copy = *element;
        return updateDiagnosticLineParameter(model, copy, kind, value, errorMessage);
    }

    if (kind == QStringLiteral("beamea")
        || kind == QStringLiteral("beameiy")
        || kind == QStringLiteral("beameiz")
        || kind == QStringLiteral("beamgj")) {
        const gt::model::BeamElement* beam = model.findBeamElement(parameter.targetId);
        if (beam == nullptr) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Beam element %1 was not found for finite difference.")
                                    .arg(parameter.targetId);
            }
            return false;
        }
        const gt::model::BeamElement copy = *beam;
        return updateDiagnosticBeamParameter(model, copy, kind, value, errorMessage);
    }

    if (kind == QStringLiteral("subnodecoordinate")
        || kind == QStringLiteral("subnode_coordinate")
        || kind == QStringLiteral("supportsubnodecoordinate")
        || kind == QStringLiteral("support_subnode_coordinate")) {
        return updateDiagnosticCoordinateParameter(model,
                                                   parameter.targetId,
                                                   componentIndexForDiagnostic(parameter.component),
                                                   value,
                                                   errorMessage);
    }

    if (errorMessage != nullptr) {
        *errorMessage = QStringLiteral("Finite difference perturbation for '%1' is skipped; coordinate parameters need synchronized reference-geometry updates.")
                            .arg(parameter.kind);
    }
    return false;
}

double diagnosticFiniteDifferenceStep(const gt::analysis::SensitivityParameter& parameter,
                                      double baseValue,
                                      double relativeStep) {
    const QString kind = parameter.kind.trimmed().toLower();
    const double rel = relativeStep > 0.0 && std::isfinite(relativeStep) ? relativeStep : 1.0e-5;
    if (kind == QStringLiteral("lineinitialstrain")) {
        return std::max(1.0e-7, rel * std::max(1.0, std::abs(baseValue)));
    }
    return rel * std::max(1.0, std::abs(baseValue));
}

int diagnoseSensitivityFiniteDifference(const QStringList& args) {
    const QStringList positionalArgs = diagnosticPositionalArgs(args);
    if (positionalArgs.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --diagnose-sensitivity-fd <project.cgcs> [relativeStep]\n";
        return 64;
    }

    const QString projectPath = positionalArgs.at(2);
    const double relativeStep =
        positionalArgs.size() >= 4 ? positionalArgs.at(3).toDouble() : 1.0e-5;
    const bool allForceResponses = args.contains(QStringLiteral("--all-force-responses"));
    const bool allDisplacementResponses = args.contains(QStringLiteral("--all-displacement-responses"));
    const bool allResponses = args.contains(QStringLiteral("--all-responses"));
    const bool freezeSelfWeight = args.contains(QStringLiteral("--freeze-self-weight"));
    const bool useSparseSensitivity = args.contains(QStringLiteral("--sparse-sensitivity"));
    int parameterSampleCount = 1;
    const bool skipColumnFiniteDifference = args.contains(QStringLiteral("--skip-column-fd"));
    const bool noExternalLoads = args.contains(QStringLiteral("--no-loads"));
    double sensitivityRankTolerance = 1.0e-10;
    double forcedStaticResidualTolerance = std::numeric_limits<double>::quiet_NaN();
    double combinedRelativeChange = std::numeric_limits<double>::quiet_NaN();
    double combinedRandomRelativeChangeMin = std::numeric_limits<double>::quiet_NaN();
    double combinedRandomRelativeChangeMax = std::numeric_limits<double>::quiet_NaN();
    unsigned int combinedRandomSeed = 20260606u;
    QString combinedRandomSignMode = QStringLiteral("signed");
    QStringList requestedParameterKinds;
    int beamEaSampleCount = 0;
    for (const QString& arg : args) {
        if (!arg.startsWith(QStringLiteral("--beam-ea-samples="))) {
            if (arg.startsWith(QStringLiteral("--rank-tolerance="))) {
                bool ok = false;
                const double parsed = arg.mid(QStringLiteral("--rank-tolerance=").size()).toDouble(&ok);
                if (ok && parsed >= 0.0 && std::isfinite(parsed)) {
                    sensitivityRankTolerance = parsed;
                }
            } else if (arg.startsWith(QStringLiteral("--static-residual-tolerance="))) {
                bool ok = false;
                const double parsed = arg.mid(QStringLiteral("--static-residual-tolerance=").size()).toDouble(&ok);
                if (ok && parsed > 0.0 && std::isfinite(parsed)) {
                    forcedStaticResidualTolerance = parsed;
                }
            } else if (arg.startsWith(QStringLiteral("--combined-relative-change="))) {
                bool ok = false;
                const double parsed = arg.mid(QStringLiteral("--combined-relative-change=").size()).toDouble(&ok);
                if (ok && parsed > 0.0 && parsed < 1.0 && std::isfinite(parsed)) {
                    combinedRelativeChange = parsed;
                }
            } else if (arg.startsWith(QStringLiteral("--combined-random-relative-change="))) {
                QString rangeText = arg.mid(QStringLiteral("--combined-random-relative-change=").size()).trimmed();
                rangeText.replace(QLatin1Char(':'), QLatin1Char(','));
                const QStringList parts = rangeText.split(QLatin1Char(','), Qt::SkipEmptyParts);
                if (parts.size() >= 2) {
                    bool minOk = false;
                    bool maxOk = false;
                    const double parsedMin = parts[0].trimmed().toDouble(&minOk);
                    const double parsedMax = parts[1].trimmed().toDouble(&maxOk);
                    if (minOk && maxOk
                        && parsedMin > 0.0
                        && parsedMax >= parsedMin
                        && parsedMax < 1.0
                        && std::isfinite(parsedMin)
                        && std::isfinite(parsedMax)) {
                        combinedRandomRelativeChangeMin = parsedMin;
                        combinedRandomRelativeChangeMax = parsedMax;
                    }
                }
            } else if (arg.startsWith(QStringLiteral("--combined-random-seed="))) {
                bool ok = false;
                const uint parsed = arg.mid(QStringLiteral("--combined-random-seed=").size()).toUInt(&ok);
                if (ok) {
                    combinedRandomSeed = parsed;
                }
            } else if (arg.startsWith(QStringLiteral("--combined-random-sign="))) {
                const QString parsed = arg.mid(QStringLiteral("--combined-random-sign=").size()).trimmed().toLower();
                if (parsed == QStringLiteral("signed")
                    || parsed == QStringLiteral("positive")
                    || parsed == QStringLiteral("negative")) {
                    combinedRandomSignMode = parsed;
                }
            } else if (arg.startsWith(QStringLiteral("--samples="))) {
                bool ok = false;
                const int parsed = arg.mid(QStringLiteral("--samples=").size()).toInt(&ok);
                if (ok) {
                    parameterSampleCount = std::clamp(parsed, 1, 100);
                }
            } else if (arg.startsWith(QStringLiteral("--parameter-kinds="))) {
                requestedParameterKinds =
                    arg.mid(QStringLiteral("--parameter-kinds=").size())
                        .split(QLatin1Char(','), Qt::SkipEmptyParts);
                for (QString& kind : requestedParameterKinds) {
                    kind = kind.trimmed().toLower();
                }
            }
            continue;
        }
        bool ok = false;
        const int parsed = arg.mid(QStringLiteral("--beam-ea-samples=").size()).toInt(&ok);
        if (ok) {
            beamEaSampleCount = std::clamp(parsed, 0, 1000);
        }
    }

    QElapsedTimer totalTimer;
    totalTimer.start();
    QElapsedTimer timer;

    gt::io::ProjectWorkspace workspace;
    QString errorMessage;
    timer.start();
    if (!gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &errorMessage)) {
        QTextStream(stderr) << "Failed to load project: " << errorMessage << "\n";
        return 2;
    }
    const qint64 loadProjectMs = timer.elapsed();

    const gt::model::GuiModel* baselineModelPtr = diagnosticAnalysisBaseline(workspace);
    if (baselineModelPtr == nullptr) {
        QTextStream(stderr) << "No analysis-ready designed model in project.\n";
        return 3;
    }
    // Self-weight loads are regenerated from element areas and lengths whenever a
    // perturbation changes them, while the sensitivity treats loads as fixed. Freezing
    // copies the base self-weight loads into an ordinary group that takes the
    // self-weight group's place in the task. The self-weight group stays in the model,
    // so regeneration never adds a new group that a stale task group id could match.
    gt::model::GuiModel frozenBaseline;
    std::unordered_map<int, int> frozenSelfWeightGroupIds;
    if (freezeSelfWeight) {
        frozenBaseline = *baselineModelPtr;
        std::vector<gt::model::LoadGroup> groups = frozenBaseline.loadGroups();
        std::vector<gt::model::PointLoad> loads = frozenBaseline.loads();
        int nextGroupId = 1;
        for (const gt::model::LoadGroup& group : groups) {
            nextGroupId = std::max(nextGroupId, group.id + 1);
        }
        int nextPointLoadId = 1;
        for (const gt::model::PointLoad& load : loads) {
            nextPointLoadId = std::max(nextPointLoadId, load.id + 1);
        }
        const std::size_t originalGroupCount = groups.size();
        for (std::size_t idx = 0; idx < originalGroupCount; ++idx) {
            const gt::model::LoadGroup group = groups[idx];
            if (group.autoGenerated
                || group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0) {
                gt::model::LoadGroup frozenGroup;
                frozenGroup.id = nextGroupId++;
                frozenGroup.name = QStringLiteral("self-weight (frozen)");
                groups.push_back(frozenGroup);
                frozenSelfWeightGroupIds.emplace(group.id, frozenGroup.id);
            }
        }
        const std::size_t originalLoadCount = loads.size();
        for (std::size_t idx = 0; idx < originalLoadCount; ++idx) {
            const auto it = frozenSelfWeightGroupIds.find(loads[idx].groupId);
            if (it == frozenSelfWeightGroupIds.end()) {
                continue;
            }
            gt::model::PointLoad copy = loads[idx];
            copy.id = nextPointLoadId++;
            copy.groupId = it->second;
            loads.push_back(copy);
        }
        if (!frozenSelfWeightGroupIds.empty()) {
            std::vector<gt::model::LineLoad> lineLoads = frozenBaseline.lineLoads();
            const auto weight = frozenSelfWeightGroupIds.find(frozenBaseline.selfWeightGroupId());
            if (weight != frozenSelfWeightGroupIds.end()) {
                int nextLineId = 1;
                for (const auto& line : lineLoads) nextLineId = std::max(nextLineId, line.id + 1);
                std::unordered_map<int, double> beamForces;
                for (const auto& beam : frozenBaseline.beamElements()) {
                    const auto intensity = gt::analysis::beamWeightPerLength(beam);
                    const double length = (beam.referenceEnd - beam.referenceStart).norm();
                    if (intensity.z() == 0.0 || !(length > 0.0)) continue;
                    gt::model::LineLoad line;
                    line.id = nextLineId++;
                    line.name = QStringLiteral("Frozen weight %1").arg(beam.id);
                    line.groupId = weight->second;
                    line.targetKind = gt::model::LineLoadTargetKind::BeamElement;
                    line.targetElementId = beam.id;
                    line.referenceLength = length;
                    line.preciseLoad = intensity;
                    line.load = QVector3D(0.0f, 0.0f, static_cast<float>(intensity.z()));
                    lineLoads.push_back(line);
                    beamForces[beam.startSubnodeId] += 0.5 * intensity.z() * length;
                    beamForces[beam.endSubnodeId] += 0.5 * intensity.z() * length;
                }
                for (std::size_t idx = originalLoadCount; idx < loads.size(); ++idx) {
                    auto& point = loads[idx];
                    if (point.groupId != weight->second) continue;
                    point.preciseForce.z() -= beamForces[point.targetSubnodeId];
                    point.force.setZ(static_cast<float>(point.preciseForce.z()));
                }
            }
            const std::vector<gt::model::SurfaceLoad> surfaceLoads = frozenBaseline.surfaceLoads();
            const std::vector<gt::model::TemperatureLoad> temperatureLoads = frozenBaseline.temperatureLoads();
            const std::vector<gt::model::InflationLoad> inflationLoads = frozenBaseline.inflationLoads();
            frozenBaseline.replaceLoadData(groups, loads, lineLoads, surfaceLoads, false, temperatureLoads, inflationLoads);
            baselineModelPtr = &frozenBaseline;
        }
    }
    const gt::analysis::AnalysisTask fallbackStaticTask =
        gt::analysis::makeStaticTask(gt::analysis::nextTaskId(workspace.analysisTaskState),
                                     QStringLiteral("Diagnostic Static"));
    const gt::analysis::AnalysisTask* savedStaticTask = firstStaticTask(workspace.analysisTaskState);
    gt::analysis::AnalysisTask sourceTask =
        savedStaticTask != nullptr ? *savedStaticTask : fallbackStaticTask;
    if (sourceTask.options.activeLoadGroupIds.empty()) {
        const auto loadFactors = diagnosticReferencedLoadFactors(*baselineModelPtr);
        sourceTask.options.activeLoadGroupIds.clear();
        sourceTask.options.activeLoadGroupIds.reserve(loadFactors.size());
        for (const auto& factor : loadFactors) {
            sourceTask.options.activeLoadGroupIds.push_back(factor.loadGroupId);
        }
        sourceTask.options.considerLoads = !sourceTask.options.activeLoadGroupIds.empty();
        if (sourceTask.options.considerLoads) {
            sourceTask.name = QStringLiteral("Diagnostic All Referenced Loads");
        }
    }
    if (!frozenSelfWeightGroupIds.empty()) {
        std::vector<int>& activeIds = sourceTask.options.activeLoadGroupIds;
        std::vector<int> remappedIds;
        auto addActive = [&remappedIds](int groupId) {
            if (std::find(remappedIds.begin(), remappedIds.end(), groupId) == remappedIds.end()) {
                remappedIds.push_back(groupId);
            }
        };
        for (int groupId : activeIds) {
            const auto it = frozenSelfWeightGroupIds.find(groupId);
            addActive(it == frozenSelfWeightGroupIds.end() ? groupId : it->second);
        }
        if (sourceTask.options.considerSelfWeight) {
            for (const auto& [selfWeightId, frozenId] : frozenSelfWeightGroupIds) {
                (void)selfWeightId;
                addActive(frozenId);
            }
        }
        activeIds = std::move(remappedIds);
        for (auto& factor : sourceTask.options.loadGroupFactors) {
            const auto it = frozenSelfWeightGroupIds.find(factor.loadGroupId);
            if (it != frozenSelfWeightGroupIds.end()) {
                factor.loadGroupId = it->second;
            }
        }
        sourceTask.options.considerSelfWeight = false;
        sourceTask.options.considerLoads = !activeIds.empty();
    }
    if (noExternalLoads) {
        sourceTask.name = QStringLiteral("Diagnostic No Loads");
        sourceTask.options.considerLoads = false;
        sourceTask.options.considerSelfWeight = false;
        sourceTask.options.activeLoadGroupIds.clear();
        sourceTask.options.loadGroupFactors.clear();
        sourceTask.staticResult.loadSteppingEnabled = false;
        sourceTask.staticResult.stepCount = 1;
        sourceTask.staticResult.steppedLoadGroupIds.clear();
        sourceTask.staticResult.steppedLoadGroupId = 0;
    }
    if (forcedStaticResidualTolerance > 0.0 && std::isfinite(forcedStaticResidualTolerance)) {
        sourceTask.options.autoResidualTolerance = false;
        sourceTask.options.residualTolerance = forcedStaticResidualTolerance;
        sourceTask.options.maxIterations = std::max(sourceTask.options.maxIterations, 50000);
    }

    gt::analysis::FormFindingResult initialBaseResult;
    gt::model::GuiModel unusedStaticBaseModel;
    QString staticBaseError;
    if (!resolveDiagnosticStaticBase(workspace,
                                     &initialBaseResult,
                                     &unusedStaticBaseModel,
                                     &staticBaseError)) {
        QTextStream(stderr) << "Failed to resolve initial static base: " << staticBaseError << "\n";
        return 4;
    }

    gt::analysis::FormFindingResult baseResult;
    timer.restart();
    if (!solveDiagnosticStaticModel(*baselineModelPtr,
                                    sourceTask,
                                    initialBaseResult,
                                    &baseResult,
                                    &staticBaseError)) {
        QTextStream(stderr) << "Failed to solve static base result: " << staticBaseError << "\n";
        return 5;
    }
    const qint64 baseSolveMs = timer.elapsed();

    std::vector<gt::analysis::SensitivityParameter> parameters =
        beamEaSampleCount > 0
            ? makeDiagnosticTopBeamEaParameters(*baselineModelPtr, baseResult, beamEaSampleCount)
            : makeDiagnosticSensitivityParameters(baseResult, parameterSampleCount);
    if (!requestedParameterKinds.empty()) {
        std::erase_if(parameters, [&requestedParameterKinds](const gt::analysis::SensitivityParameter& parameter) {
            const QString kind = parameter.kind.trimmed().toLower();
            return !requestedParameterKinds.contains(kind);
        });
    }
    std::vector<gt::analysis::SensitivityResponse> allResponseList;
    if (allResponses) {
        allResponseList = makeDiagnosticAllForceResponses(baseResult);
        const auto displacements = makeDiagnosticAllDisplacementResponses(baseResult);
        allResponseList.insert(allResponseList.end(), displacements.begin(), displacements.end());
    }
    const std::vector<gt::analysis::SensitivityResponse> responses =
        allResponses
            ? allResponseList
            : allDisplacementResponses
            ? makeDiagnosticAllDisplacementResponses(baseResult)
            : allForceResponses
            ? makeDiagnosticAllForceResponses(baseResult)
            : makeDiagnosticSensitivityResponses(baseResult);
    if (parameters.empty() || responses.empty()) {
        QTextStream(stderr) << "No suitable sample sensitivity parameters/responses in project.\n";
        return 6;
    }

    timer.restart();
    gt::analysis::SensitivityOptions sensitivityOptions;
    sensitivityOptions.useSparseSolve = useSparseSensitivity;
    sensitivityOptions.rankTolerance = sensitivityRankTolerance;
    const gt::analysis::SensitivityResult adResult =
        gt::analysis::SensitivityAnalysisService::analyze(baseResult, parameters, responses, sensitivityOptions);
    const qint64 adAnalyzeMs = timer.elapsed();

    QTextStream out(stdout);
    out.setRealNumberNotation(QTextStream::ScientificNotation);
    out.setRealNumberPrecision(17);
    out << "project," << projectPath << "\n";
    out << "loadProjectMs," << loadProjectMs << "\n";
    out << "baseSolveMs," << baseSolveMs << "\n";
    out << "adAnalyzeMs," << adAnalyzeMs << "\n";
    out << "totalMs," << totalTimer.elapsed() << "\n";
    out << "staticExitFlag," << baseResult.exitFlag
        << ",staticIterations," << baseResult.output.iterations
        << ",staticResidualNorm," << (baseResult.residual.size() > 0 ? baseResult.residual.norm() : 0.0)
        << "\n";
    out << "adSuccess," << (adResult.success ? 1 : 0)
        << ",parameterCount," << parameters.size()
        << ",responseCount," << responses.size()
        << ",allForceResponses," << (allForceResponses ? 1 : 0)
        << ",allDisplacementResponses," << (allDisplacementResponses ? 1 : 0)
        << ",useSparseSensitivity," << (useSparseSensitivity ? 1 : 0)
        << ",skipColumnFiniteDifference," << (skipColumnFiniteDifference ? 1 : 0)
        << ",noExternalLoads," << (noExternalLoads ? 1 : 0)
        << ",combinedRelativeChange," << combinedRelativeChange
        << ",beamEaSampleCount," << beamEaSampleCount
        << ",parameterKindFilter," << requestedParameterKinds.join(QLatin1Char('|'))
        << ",activeLoadGroups," << sourceTask.options.activeLoadGroupIds.size()
        << ",jacobianConditionEstimate," << adResult.jacobianConditionEstimate
        << ",linearSolveMethod," << adResult.linearSolveMethod
        << ",rankTolerance," << sensitivityRankTolerance
        << "\n";
    out << "activeLoadGroupIds";
    for (int groupId : sourceTask.options.activeLoadGroupIds) {
        out << "," << groupId;
    }
    out << ",considerSelfWeight," << (sourceTask.options.considerSelfWeight ? 1 : 0) << "\n";
    out << "loadGroups";
    for (const gt::model::LoadGroup& group : baselineModelPtr->loadGroups()) {
        out << "," << group.id << ":" << group.name << (group.autoGenerated ? "(auto)" : "");
    }
    out << "\n";
    for (const QString& warning : adResult.warnings) {
        out << "warning," << warning << "\n";
    }

    int comparedCount = 0;
    int combinedComparedCount = 0;
    double maxAbsError = 0.0;
    double maxRelError = 0.0;
    for (int col = 0; !skipColumnFiniteDifference && col < static_cast<int>(parameters.size()); ++col) {
        const gt::analysis::SensitivityParameter& parameter = parameters[static_cast<std::size_t>(col)];
        if (col >= adResult.parameterValues.size()
            || col >= adResult.responseSensitivity.cols()) {
            out << "fd_skip,col," << col
                << ",kind," << parameter.kind
                << ",targetId," << parameter.targetId
                << ",reason,ad_column_unavailable\n";
            continue;
        }

        const double baseValue = adResult.parameterValues(col);
        const double step = diagnosticFiniteDifferenceStep(parameter, baseValue, relativeStep);
        if (!(step > 0.0) || !std::isfinite(step)) {
            out << "fd_skip,col," << col
                << ",kind," << parameter.kind
                << ",targetId," << parameter.targetId
                << ",reason,invalid_step\n";
            continue;
        }

        gt::model::GuiModel plusModel = *baselineModelPtr;
        gt::model::GuiModel minusModel = *baselineModelPtr;
        QString perturbError;
        if (!applyDiagnosticParameterValue(plusModel, parameter, baseValue + step, &perturbError)
            || !applyDiagnosticParameterValue(minusModel, parameter, baseValue - step, &perturbError)) {
            out << "fd_skip,col," << col
                << ",kind," << parameter.kind
                << ",targetId," << parameter.targetId
                << ",component," << parameter.component
                << ",baseValue," << baseValue
                << ",step," << step
                << ",reason," << perturbError << "\n";
            continue;
        }

        gt::analysis::FormFindingResult plusResult;
        gt::analysis::FormFindingResult minusResult;
        QString solveError;
        QElapsedTimer solveTimer;
        solveTimer.start();
        if (!solveDiagnosticStaticModel(plusModel, sourceTask, baseResult, &plusResult, &solveError)) {
            out << "fd_skip,col," << col
                << ",kind," << parameter.kind
                << ",targetId," << parameter.targetId
                << ",baseValue," << baseValue
                << ",step," << step
                << ",reason,plus_solve_failed:" << solveError << "\n";
            continue;
        }
        const qint64 plusSolveMs = solveTimer.elapsed();
        solveTimer.restart();
        if (!solveDiagnosticStaticModel(minusModel, sourceTask, baseResult, &minusResult, &solveError)) {
            out << "fd_skip,col," << col
                << ",kind," << parameter.kind
                << ",targetId," << parameter.targetId
                << ",baseValue," << baseValue
                << ",step," << step
                << ",reason,minus_solve_failed:" << solveError << "\n";
            continue;
        }
        const qint64 minusSolveMs = solveTimer.elapsed();

        gt::math::Vector plusResponses;
        gt::math::Vector minusResponses;
        QString responseError;
        if (!evaluateDiagnosticSensitivityResponses(plusResult, responses, &plusResponses, &responseError)
            || !evaluateDiagnosticSensitivityResponses(minusResult, responses, &minusResponses, &responseError)) {
            out << "fd_skip,col," << col
                << ",kind," << parameter.kind
                << ",targetId," << parameter.targetId
                << ",baseValue," << baseValue
                << ",step," << step
                << ",reason,response_failed:" << responseError << "\n";
            continue;
        }

        const gt::math::Vector fdColumn = (plusResponses - minusResponses) / (2.0 * step);
        out << "fd_parameter,col," << col
            << ",kind," << parameter.kind
            << ",targetId," << parameter.targetId
            << ",component," << parameter.component
            << ",baseValue," << baseValue
            << ",step," << step
            << ",plusSolveMs," << plusSolveMs
            << ",minusSolveMs," << minusSolveMs
            << ",plusResidual," << (plusResult.residual.size() > 0 ? plusResult.residual.norm() : 0.0)
            << ",minusResidual," << (minusResult.residual.size() > 0 ? minusResult.residual.norm() : 0.0)
            << "\n";

        int forceComparedCount = 0;
        int forceRelBelow1e3 = 0;
        int forceRelBelow1e2 = 0;
        int forceRelBelow1e1 = 0;
        double forceMaxAbsError = 0.0;
        double forceMaxRelError = 0.0;
        double forceMeanRelError = 0.0;
        double forceMaxAdAbs = 0.0;
        double forceMaxFdAbs = 0.0;
        int forceLargeMismatchCount = 0;
        for (int row = 0; row < static_cast<int>(responses.size()); ++row) {
            const double ad = adResult.responseSensitivity(row, col);
            const double fd = fdColumn(row);
            const double absError = std::abs(ad - fd);
            const double relError = absError / std::max({1.0, std::abs(ad), std::abs(fd)});
            maxAbsError = std::max(maxAbsError, absError);
            maxRelError = std::max(maxRelError, relError);
            ++comparedCount;
            const gt::analysis::SensitivityResponse& response = responses[static_cast<std::size_t>(row)];
            double explicitResponseTerm = 0.0;
            if (parameter.kind.trimmed().compare(QStringLiteral("beamEA"), Qt::CaseInsensitive) == 0
                && response.kind.trimmed().compare(QStringLiteral("beamInternalForce"), Qt::CaseInsensitive) == 0
                && parameter.targetId == response.targetId
                && baseValue != 0.0
                && row < adResult.baseResponses.size()) {
                explicitResponseTerm = adResult.baseResponses(row) / baseValue;
            }
            const double stateSensitivity =
                row < adResult.responseStateSensitivity.rows()
                    && col < adResult.responseStateSensitivity.cols()
                    ? adResult.responseStateSensitivity(row, col)
                    : 0.0;
            const double explicitSensitivity =
                row < adResult.responseExplicitSensitivity.rows()
                    && col < adResult.responseExplicitSensitivity.cols()
                    ? adResult.responseExplicitSensitivity(row, col)
                    : 0.0;
            out << "fd_compare,row," << row
                << ",responseKind," << response.kind
                << ",responseTargetId," << response.targetId
                << ",responseComponent," << response.component
                << ",col," << col
                << ",parameterKind," << parameter.kind
                << ",parameterTargetId," << parameter.targetId
                << ",ad," << ad
                << ",fd," << fd
                << ",absError," << absError
                << ",relError," << relError
                << ",stateSensitivity," << stateSensitivity
                << ",explicitSensitivity," << explicitSensitivity
                << ",explicitResponseTerm," << explicitResponseTerm
                << "\n";
            const QString responseKind = response.kind.trimmed().toLower();
            if (responseKind == QStringLiteral("internalforce")
                || responseKind == QStringLiteral("lineinternalforce")
                || responseKind == QStringLiteral("line_internal_force")
                || responseKind == QStringLiteral("beaminternalforce")
                || responseKind == QStringLiteral("beam_internal_force")) {
                ++forceComparedCount;
                forceMaxAbsError = std::max(forceMaxAbsError, absError);
                forceMaxRelError = std::max(forceMaxRelError, relError);
                forceMeanRelError += relError;
                forceMaxAdAbs = std::max(forceMaxAdAbs, std::abs(ad));
                forceMaxFdAbs = std::max(forceMaxFdAbs, std::abs(fd));
                if (relError <= 1.0e-3) {
                    ++forceRelBelow1e3;
                }
                if (relError <= 1.0e-2) {
                    ++forceRelBelow1e2;
                }
                if (relError <= 1.0e-1) {
                    ++forceRelBelow1e1;
                }
                if (relError > 1.0e-1) {
                    ++forceLargeMismatchCount;
                }
            }
        }
        if (forceComparedCount > 0) {
            forceMeanRelError /= static_cast<double>(forceComparedCount);
            out << "fd_force_summary,col," << col
                << ",parameterKind," << parameter.kind
                << ",parameterTargetId," << parameter.targetId
                << ",compared," << forceComparedCount
                << ",relBelow1e-3," << forceRelBelow1e3
                << ",relBelow1e-2," << forceRelBelow1e2
                << ",relBelow1e-1," << forceRelBelow1e1
                << ",largeMismatch," << forceLargeMismatchCount
                << ",meanRelError," << forceMeanRelError
                << ",maxRelError," << forceMaxRelError
                << ",maxAbsError," << forceMaxAbsError
                << ",maxAbsAd," << forceMaxAdAbs
                << ",maxAbsFd," << forceMaxFdAbs
                << "\n";
        }
    }

    const bool hasUniformCombinedChange = combinedRelativeChange > 0.0 && std::isfinite(combinedRelativeChange);
    const bool hasRandomCombinedChange =
        combinedRandomRelativeChangeMin > 0.0
        && combinedRandomRelativeChangeMax >= combinedRandomRelativeChangeMin
        && std::isfinite(combinedRandomRelativeChangeMin)
        && std::isfinite(combinedRandomRelativeChangeMax);

    if (hasUniformCombinedChange || hasRandomCombinedChange) {
        auto runCombinedCase = [&](double sign,
                                   const QString& label,
                                   const std::vector<double>* relativeDeltas = nullptr) {
            gt::model::GuiModel perturbedModel = *baselineModelPtr;
            gt::math::Vector deltaP = gt::math::Vector::Zero(static_cast<int>(parameters.size()));
            QString perturbError;
            bool ok = true;
            for (int col = 0; col < static_cast<int>(parameters.size()); ++col) {
                if (col >= adResult.parameterValues.size()) {
                    perturbError = QStringLiteral("ad_parameter_unavailable");
                    ok = false;
                    break;
                }
                const double baseValue = adResult.parameterValues(col);
                const double relativeDelta =
                    relativeDeltas != nullptr && col < static_cast<int>(relativeDeltas->size())
                        ? (*relativeDeltas)[static_cast<std::size_t>(col)]
                        : sign * combinedRelativeChange;
                const double delta = relativeDelta * baseValue;
                deltaP(col) = delta;
                if (!applyDiagnosticParameterValue(perturbedModel,
                                                   parameters[static_cast<std::size_t>(col)],
                                                   baseValue + delta,
                                                   &perturbError)) {
                    ok = false;
                    break;
                }
            }
            if (!ok) {
                out << "combined_skip,case," << label
                    << ",relativeChange," << combinedRelativeChange
                    << ",randomMin," << combinedRandomRelativeChangeMin
                    << ",randomMax," << combinedRandomRelativeChangeMax
                    << ",reason," << perturbError << "\n";
                return;
            }

            gt::analysis::FormFindingResult perturbedResult;
            QString solveError;
            QElapsedTimer combinedTimer;
            combinedTimer.start();
            if (!solveDiagnosticStaticModel(perturbedModel,
                                            sourceTask,
                                            baseResult,
                                            &perturbedResult,
                                            &solveError)) {
                out << "combined_skip,case," << label
                    << ",relativeChange," << combinedRelativeChange
                    << ",reason,solve_failed:" << solveError << "\n";
                return;
            }
            const qint64 solveMs = combinedTimer.elapsed();

            gt::math::Vector actualResponses;
            QString responseError;
            if (!evaluateDiagnosticSensitivityResponses(perturbedResult,
                                                        responses,
                                                        &actualResponses,
                                                        &responseError)) {
                out << "combined_skip,case," << label
                    << ",relativeChange," << combinedRelativeChange
                    << ",reason,response_failed:" << responseError << "\n";
                return;
            }

            const gt::math::Vector predictedDelta = adResult.responseSensitivity * deltaP;
            const gt::math::Vector predictedResponses = adResult.baseResponses + predictedDelta;
            const gt::math::Vector actualDelta = actualResponses - adResult.baseResponses;

            out << "combined_case,case," << label
                << ",relativeChange," << combinedRelativeChange
                << ",randomMin," << combinedRandomRelativeChangeMin
                << ",randomMax," << combinedRandomRelativeChangeMax
                << ",randomSeed," << combinedRandomSeed
                << ",randomSign," << combinedRandomSignMode
                << ",parameterCount," << parameters.size()
                << ",solveMs," << solveMs
                << ",residual," << (perturbedResult.residual.size() > 0 ? perturbedResult.residual.norm() : 0.0)
                << "\n";

            int forceComparedCount = 0;
            int forceDeltaComparedCount = 0;
            int forceDeltaRelBelow1e2 = 0;
            int forceDeltaRelBelow5e2 = 0;
            int forceDeltaRelBelow1e1 = 0;
            double forceMeanDeltaRelError = 0.0;
            double forceMaxDeltaRelError = 0.0;
            double forceMeanResponseRelError = 0.0;
            double forceMaxResponseRelError = 0.0;
            double forceMaxAbsError = 0.0;
            for (int row = 0; row < static_cast<int>(responses.size()); ++row) {
                const gt::analysis::SensitivityResponse& response = responses[static_cast<std::size_t>(row)];
                const double predicted = row < predictedResponses.size() ? predictedResponses(row) : 0.0;
                const double actual = row < actualResponses.size() ? actualResponses(row) : 0.0;
                const double predDelta = row < predictedDelta.size() ? predictedDelta(row) : 0.0;
                const double actDelta = row < actualDelta.size() ? actualDelta(row) : 0.0;
                const double absError = std::abs(predicted - actual);
                const double responseRelError =
                    absError / std::max({1.0, std::abs(predicted), std::abs(actual)});
                const double deltaScale = std::max(std::abs(predDelta), std::abs(actDelta));
                const bool meaningfulDelta = deltaScale > 1.0e-9;
                const double deltaRelError =
                    meaningfulDelta ? std::abs(predDelta - actDelta) / deltaScale : 0.0;

                out << "combined_compare,case," << label
                    << ",row," << row
                    << ",responseKind," << response.kind
                    << ",responseTargetId," << response.targetId
                    << ",responseComponent," << response.component
                    << ",predicted," << predicted
                    << ",actual," << actual
                    << ",predictedDelta," << predDelta
                    << ",actualDelta," << actDelta
                    << ",absError," << absError
                    << ",responseRelError," << responseRelError
                    << ",deltaRelError," << deltaRelError
                    << "\n";

                const QString responseKind = response.kind.trimmed().toLower();
                if (responseKind == QStringLiteral("internalforce")
                    || responseKind == QStringLiteral("lineinternalforce")
                    || responseKind == QStringLiteral("line_internal_force")
                    || responseKind == QStringLiteral("beaminternalforce")
                    || responseKind == QStringLiteral("beam_internal_force")) {
                    ++forceComparedCount;
                    ++combinedComparedCount;
                    forceMeanResponseRelError += responseRelError;
                    forceMaxResponseRelError = std::max(forceMaxResponseRelError, responseRelError);
                    forceMaxAbsError = std::max(forceMaxAbsError, absError);
                    if (meaningfulDelta) {
                        ++forceDeltaComparedCount;
                        forceMeanDeltaRelError += deltaRelError;
                        forceMaxDeltaRelError = std::max(forceMaxDeltaRelError, deltaRelError);
                        if (deltaRelError <= 1.0e-2) {
                            ++forceDeltaRelBelow1e2;
                        }
                        if (deltaRelError <= 5.0e-2) {
                            ++forceDeltaRelBelow5e2;
                        }
                        if (deltaRelError <= 1.0e-1) {
                            ++forceDeltaRelBelow1e1;
                        }
                    }
                }
            }
            if (forceComparedCount > 0) {
                forceMeanResponseRelError /= static_cast<double>(forceComparedCount);
            }
            if (forceDeltaComparedCount > 0) {
                forceMeanDeltaRelError /= static_cast<double>(forceDeltaComparedCount);
            }
            out << "combined_force_summary,case," << label
                << ",compared," << forceComparedCount
                << ",deltaCompared," << forceDeltaComparedCount
                << ",deltaRelBelow1e-2," << forceDeltaRelBelow1e2
                << ",deltaRelBelow5e-2," << forceDeltaRelBelow5e2
                << ",deltaRelBelow1e-1," << forceDeltaRelBelow1e1
                << ",meanDeltaRelError," << forceMeanDeltaRelError
                << ",maxDeltaRelError," << forceMaxDeltaRelError
                << ",meanResponseRelError," << forceMeanResponseRelError
                << ",maxResponseRelError," << forceMaxResponseRelError
                << ",maxAbsError," << forceMaxAbsError
                << "\n";
        };

        if (hasUniformCombinedChange) {
            runCombinedCase(1.0, QStringLiteral("plus"));
            runCombinedCase(-1.0, QStringLiteral("minus"));
        }
        if (hasRandomCombinedChange) {
            std::mt19937 rng(combinedRandomSeed);
            std::uniform_real_distribution<double> magnitudeDistribution(combinedRandomRelativeChangeMin,
                                                                          combinedRandomRelativeChangeMax);
            std::bernoulli_distribution signDistribution(0.5);
            std::vector<double> relativeDeltas;
            relativeDeltas.reserve(parameters.size());
            for (std::size_t idx = 0; idx < parameters.size(); ++idx) {
                const double magnitude = magnitudeDistribution(rng);
                double randomSign = signDistribution(rng) ? 1.0 : -1.0;
                if (combinedRandomSignMode == QStringLiteral("positive")) {
                    randomSign = 1.0;
                } else if (combinedRandomSignMode == QStringLiteral("negative")) {
                    randomSign = -1.0;
                }
                relativeDeltas.push_back(randomSign * magnitude);
            }
            runCombinedCase(1.0, QStringLiteral("random"), &relativeDeltas);
        }
    }

    out << "fd_summary,compared," << comparedCount
        << ",maxAbsError," << maxAbsError
        << ",maxRelError," << maxRelError << "\n";
    return adResult.success && (comparedCount > 0 || combinedComparedCount > 0) ? 0 : 7;
}

int compareBeamFormulations(const QStringList& args) {
    if (args.size() < 3) {
        QTextStream(stderr)
            << "Usage: cgcs --compare-beam-formulations <project.cgcs> [workflow] [algorithm] [maxIterations]\n";
        return 64;
    }

    const QString projectPath = args.at(2);
    const QString workflow = args.size() >= 4 ? args.at(3) : QStringLiteral("parameter");
    const QString algorithm =
        args.size() >= 5 ? gt::analysis::normalizedFormFindingAlgorithm(args.at(4))
                         : QStringLiteral("improved_lm");
    const QString maxIterationsArg = args.size() >= 6 ? args.at(5) : QString();

    const QString appPath = QCoreApplication::applicationFilePath();
    QTextStream out(stdout);
    out << "Compare project: " << projectPath << "\n";
    out << "Workflow: " << workflow << " | Static algorithm: " << algorithm << "\n";
    out.flush();

    const QStringList formulations = {gt::model::diagnosticEulerBeam, gt::model::timoshenkoBeam};
    int combinedExitCode = 0;
    for (const QString& formulation : formulations) {
        out << "\n=== Beam formulation: " << formulation << " ===\n";
        out.flush();

        QStringList designArgs = {appPath,
                                  QStringLiteral("--diagnose-design-formfinding"),
                                  projectPath,
                                  workflow,
                                  QStringLiteral("--beam-formulation"),
                                  formulation};
        if (!maxIterationsArg.isEmpty()) {
            designArgs.append(maxIterationsArg);
        }
        const int designExit = diagnoseDesignFormFinding(designArgs);
        out << "Design compare exit code: " << designExit << "\n";
        out.flush();
        if (designExit != 0 && combinedExitCode == 0) {
            combinedExitCode = designExit;
        }

        QStringList staticArgs = {appPath,
                                  QStringLiteral("--diagnose-static"),
                                  projectPath,
                                  algorithm,
                                  QStringLiteral("--beam-formulation"),
                                  formulation};
        if (!maxIterationsArg.isEmpty()) {
            staticArgs.append(maxIterationsArg);
        }
        const int staticExit = diagnoseStatic(staticArgs, algorithm, 2, 4);
        out << "Static compare exit code: " << staticExit << "\n";
        out.flush();
        if (staticExit != 0 && combinedExitCode == 0) {
            combinedExitCode = staticExit;
        }
    }

    return combinedExitCode;
}

int convertLegacyTxtToCgcs(const QStringList& args) {
    if (args.size() != 4) {
        QTextStream(stderr)
            << "Usage: cgcs --convert-legacy-txt-to-cgcs <input.txt|input.mgt|input.mac|input.inp|input.cdb> <output.cgcs>\n";
        return 64;
    }

    const QString inputPath = args.at(2);
    const QString outputPath = args.at(3);

    gt::model::GuiModel model;
    QString errorMessage;
    if (inputPath.endsWith(QStringLiteral(".mgt"), Qt::CaseInsensitive)) {
        if (!gt::io::MidasMgtFileService::loadGuiModel(inputPath, model, &errorMessage)) {
            QTextStream(stderr) << "Failed to load mgt model: " << errorMessage << "\n";
            return 2;
        }
    } else if (gt::io::AnsysApdlFileService::isApdlFile(inputPath)) {
        if (!gt::io::AnsysApdlFileService::loadGuiModel(inputPath, model, &errorMessage)) {
            QTextStream(stderr) << "Failed to load ANSYS APDL model: " << errorMessage << "\n";
            return 2;
        }
        QTextStream(stdout) << errorMessage << "\n";
    } else {
        if (!gt::io::TxtModelFileService::loadGuiModel(inputPath, model, &errorMessage)) {
            QTextStream(stderr) << "Failed to load legacy txt model: " << errorMessage << "\n";
            return 2;
        }
    }
    if (!gt::io::ProjectFileService::saveGuiModel(outputPath, model, &errorMessage)) {
        QTextStream(stderr) << "Failed to save cgcs model: " << errorMessage << "\n";
        return 3;
    }

    QTextStream(stdout) << "Converted model to cgcs: " << outputPath << "\n";
    return 0;
}

int exportAnsysApdl(const QStringList& args) {
    if (args.size() != 4) {
        QTextStream(stderr) << "Usage: cgcs --export-ansys-apdl <input.cgcs|input.txt|input.mgt|input.mac> <output.txt>\n";
        return 64;
    }
    const QString inputPath = args.at(2);
    gt::model::GuiModel model;
    QString errorMessage;
    bool loaded = false;
    if (inputPath.endsWith(QStringLiteral(".mgt"), Qt::CaseInsensitive)) {
        loaded = gt::io::MidasMgtFileService::loadGuiModel(inputPath, model, &errorMessage);
    } else if (gt::io::AnsysApdlFileService::isApdlFile(inputPath)) {
        loaded = gt::io::AnsysApdlFileService::loadGuiModel(inputPath, model, &errorMessage);
    } else if (inputPath.endsWith(QStringLiteral(".txt"), Qt::CaseInsensitive)) {
        loaded = gt::io::TxtModelFileService::loadGuiModel(inputPath, model, &errorMessage);
    } else {
        loaded = gt::io::ProjectFileService::loadGuiModel(inputPath, model, &errorMessage);
    }
    if (!loaded) {
        QTextStream(stderr) << "Failed to load model: " << errorMessage << "\n";
        return 2;
    }
    QString exportLog;
    if (!gt::io::AnsysApdlExportService::saveGuiModel(args.at(3), model, &exportLog)) {
        QTextStream(stderr) << "Failed to export ANSYS APDL: " << exportLog << "\n";
        return 3;
    }
    QTextStream(stdout) << exportLog << "\n";
    return 0;
}

int dumpCgcsJson(const QStringList& args) {
    if (args.size() != 4) {
        QTextStream(stderr)
            << "Usage: cgcs --dump-cgcs-json <input.cgcs> <output.json>\n";
        return 64;
    }

    const QString inputPath = args.at(2);
    const QString outputPath = args.at(3);

    QFile inFile(inputPath);
    if (!inFile.open(QIODevice::ReadOnly)) {
        QTextStream(stderr) << "Failed to open input cgcs: " << inFile.errorString() << "\n";
        return 2;
    }
    QByteArray data = inFile.readAll();
    inFile.close();

    const QByteArray magic = QByteArrayLiteral("CGCSQZ1\n");
    if (data.startsWith(magic)) {
        data = qUncompress(data.mid(magic.size()));
        if (data.isEmpty()) {
            QTextStream(stderr) << "Failed to decompress cgcs payload.\n";
            return 3;
        }
    }

    QJsonParseError parseError;
    const QJsonDocument document = QJsonDocument::fromJson(data, &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject()) {
        QTextStream(stderr) << "Failed to parse cgcs json: " << parseError.errorString() << "\n";
        return 4;
    }

    QFile outFile(outputPath);
    if (!outFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        QTextStream(stderr) << "Failed to open output json: " << outFile.errorString() << "\n";
        return 5;
    }
    outFile.write(document.toJson(QJsonDocument::Indented));
    outFile.close();
    QTextStream(stdout) << "Dumped cgcs json: " << outputPath << "\n";
    return 0;
}


} // namespace

namespace gt::model { int runMembranePatchBuilderSelfTest(); }

int main(int argc, char* argv[]) {
    QCoreApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);

    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    format.setStencilBufferSize(8);
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);

    QApplication app(argc, argv);
    QApplication::setApplicationName("CGCS");
    QApplication::setApplicationVersion(QString::fromLatin1(gt::app::kVersion));
    QApplication::setOrganizationName("CGCS");
    app.setWindowIcon(QIcon(QStringLiteral(":/symbols/logo_cropped.png")));
    // 深色主题：Fusion 风格才会完整尊重调色板（windowsvista 原生风格会忽略），
    // QSS 覆盖不到的原生部件（复选框、下拉箭头、微调按钮等）由暗色 QPalette 接管。
    if (QStyle* fusionStyle = QStyleFactory::create(QStringLiteral("Fusion"))) {
        QApplication::setStyle(fusionStyle);
    }
    {
        QPalette darkPalette;
        darkPalette.setColor(QPalette::Window, QColor(0x1e, 0x24, 0x2b));
        darkPalette.setColor(QPalette::WindowText, QColor(0xd5, 0xdd, 0xe5));
        darkPalette.setColor(QPalette::Base, QColor(0x1c, 0x21, 0x27));
        darkPalette.setColor(QPalette::AlternateBase, QColor(0x20, 0x26, 0x2d));
        darkPalette.setColor(QPalette::Text, QColor(0xc9, 0xd3, 0xdc));
        darkPalette.setColor(QPalette::PlaceholderText, QColor(0x5c, 0x68, 0x73));
        darkPalette.setColor(QPalette::Button, QColor(0x26, 0x2d, 0x35));
        darkPalette.setColor(QPalette::ButtonText, QColor(0xd5, 0xdd, 0xe5));
        darkPalette.setColor(QPalette::BrightText, QColor(0xff, 0xff, 0xff));
        darkPalette.setColor(QPalette::Highlight, QColor(0x2f, 0x6f, 0xed));
        darkPalette.setColor(QPalette::HighlightedText, QColor(0xff, 0xff, 0xff));
        darkPalette.setColor(QPalette::ToolTipBase, QColor(0x26, 0x2d, 0x35));
        darkPalette.setColor(QPalette::ToolTipText, QColor(0xdd, 0xe5, 0xec));
        darkPalette.setColor(QPalette::Link, QColor(0x4b, 0x83, 0xf0));
        darkPalette.setColor(QPalette::Light, QColor(0x3a, 0x45, 0x50));
        darkPalette.setColor(QPalette::Midlight, QColor(0x2c, 0x33, 0x3b));
        darkPalette.setColor(QPalette::Mid, QColor(0x26, 0x2d, 0x35));
        darkPalette.setColor(QPalette::Dark, QColor(0x12, 0x16, 0x1b));
        darkPalette.setColor(QPalette::Shadow, QColor(0x0b, 0x0e, 0x12));
        darkPalette.setColor(QPalette::Disabled, QPalette::Text, QColor(0x5c, 0x68, 0x73));
        darkPalette.setColor(QPalette::Disabled, QPalette::WindowText, QColor(0x5c, 0x68, 0x73));
        darkPalette.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(0x5c, 0x68, 0x73));
        darkPalette.setColor(QPalette::Disabled, QPalette::Highlight, QColor(0x24, 0x30, 0x43));
        darkPalette.setColor(QPalette::Disabled, QPalette::HighlightedText, QColor(0x8a, 0x97, 0xa4));
        QApplication::setPalette(darkPalette);
    }
    gt::ui::UiScale::instance().initialize(app.primaryScreen());
    gt::ui::UiScale::instance().applyApplicationFont();
    app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());
    QStringList args = app.arguments();
    QString language = QSettings().value(QStringLiteral("ui/language"), QStringLiteral("zh")).toString();
    for (int i = 1; i < args.size();) {
        if (args[i] == QStringLiteral("--lang=en") || args[i] == QStringLiteral("--lang=zh")) {
            language = args.takeAt(i).mid(7);
        } else {
            ++i;
        }
    }
    QTranslator english;
    if (language == QStringLiteral("en")) {
        if (!english.load(QStringLiteral(":/i18n/cgcs_en.qm")) || !app.installTranslator(&english)) {
            QMessageBox::critical(nullptr, QStringLiteral("CGCS"), QStringLiteral("Could not load the English language pack."));
            return 1;
        }
        gt::ui::englishUi = true;
    }
    gt::ui::installChineseLocalization(app);
    if (args.size() == 2 && args.at(1) == QStringLiteral("--verify-backends")) {
        QTextStream log(stdout);
#ifdef GT_HAS_MKL_PARDISO
        using Matrix = Eigen::SparseMatrix<double, Eigen::ColMajor, long long>;
        Matrix a(2, 2);
        a.insert(0,0)=4; a.insert(1,0)=1; a.insert(0,1)=1; a.insert(1,1)=3;
        a.makeCompressed();
        Eigen::PardisoLLT<Matrix, Eigen::Upper> solver;
        solver.compute(a);
        if (solver.info()!=Eigen::Success) return 21;
        Eigen::VectorXd rhs(2);
        rhs << 6, 7;
        const Eigen::VectorXd x=solver.solve(rhs);
        if (solver.info()!=Eigen::Success || !x.allFinite() || (a*x-rhs).norm()>1.e-10) return 22;
        log << "OK oneMKL PARDISO  x=" << x(0) << "," << x(1) << Qt::endl;
#else
        log << "PARDISO not enabled" << Qt::endl;
        return 23;
#endif
        auto mesher = gt::model::createDefaultMembraneMesher();
        gt::model::MembraneMesherInput input;
        input.boundary={{0,0},{0,2},{1,2},{1,1},{2,1},{2,0},{0,0}};
        input.interiorHints={{0.4,0.4},{1.5,0.5}};
        input.targetSpacing=0.45;
        input.parametricSurfaceExpressions={"u","v","0"};
        gt::model::MembraneMesherOutput result;
        QString error;
        if (!mesher || !mesher->build(input,&result,&error) || result.mesherName!="gmsh" ||
            result.boundaryPointVertexIndices.size()!=6 || result.boundaryEdges.size()!=6) {
            log << "Gmsh verification failed: " << result.mesherName << " " << error << Qt::endl;
            return 24;
        }
        double area=0;
        for (const auto& t:result.triangles) {
            const auto &p=result.vertices.at(t[0]), &q=result.vertices.at(t[1]), &r=result.vertices.at(t[2]);
            area+=0.5*std::abs((q.x-p.x)*(r.y-p.y)-(r.x-p.x)*(q.y-p.y));
        }
        if (std::abs(area-3.0)>1.e-9) return 25;
        log << "OK Gmsh  area=" << area << " triangles=" << result.triangles.size()
            << " boundary=6 embedded=2" << Qt::endl;
        return 0;
    }
    if (args.size() >= 2 && args.at(1) == QStringLiteral("--cable-jump")) {
        return gt::analysis::runCableJumpProject(args);
    }
    if (args.size() >= 2 && (args.at(1) == "--solve-drive" || args.at(1) == "--motor-optimize"))
        return gt::analysis::runMotorProject(args);
    if (args.size() == 3 && (args.at(1) == "--native-quadruped" || args.at(1) == "--native-motor-quadruped")) {
        QString error;
        if (QFileInfo::exists(args.at(2))) {
            QTextStream(stderr) << "Output already exists" << Qt::endl;
            return 2;
        }
        try {
            const auto project = args.at(1) == "--native-quadruped"
                ? gt::templates::makeIdealQuadruped() : gt::templates::makeMotorQuadruped();
            if (gt::io::ProjectFileService::saveProjectWorkspace(args.at(2), project, &error)) return 0;
        } catch (const std::exception& e) {
            error = QString::fromUtf8(e.what());
        }
        QTextStream(stderr) << error << Qt::endl;
        return 2;
    }
    if (args.size() == 2 && args.at(1) == QStringLiteral("--verify-examples")) {
        for (const auto &name : cgcs::community::exampleFiles()) {
            gt::io::ProjectWorkspace project;
            QString error;
            if (!gt::io::ProjectFileService::loadProjectWorkspace(
                    cgcs::community::examplePath(name), project, &error)) {
                QTextStream(stderr) << name << ": " << error << Qt::endl;
                return 2;
            }
            QTextStream(stdout) << "OK " << name << Qt::endl;
        }
        return 0;
    }
    if (args.size() == 4 && args.at(1) == QStringLiteral("--repack-cgcs")) {
        gt::io::ProjectWorkspace workspace;
        QString errorMessage;
        if (!gt::io::ProjectFileService::loadProjectWorkspace(args.at(2), workspace, &errorMessage)) {
            return 2;
        }
        if (!gt::io::ProjectFileService::saveProjectWorkspace(args.at(3), workspace, &errorMessage)) {
            return 3;
        }
        return 0;
    }
    if (args.size() >= 2 && args.at(1) == QStringLiteral("--selftest-membrane-reuse")) {
        return gt::model::runMembranePatchBuilderSelfTest();
    }
    if (args.size() >= 2 && args.at(1) == QStringLiteral("--selftest-mesh-arrangement")) {
        return gt::model::runMeshArrangementSelfTest();
    }
    if (args.size() >= 2 && args.at(1) == QStringLiteral("--selftest-design-workflow")) {
        return runDesignWorkflowSelfTest();
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-static-lmx")) {
        return diagnoseStatic(args, QStringLiteral("lm_x"), 2, 3);
    }
    if (args.size() >= 4 && args.at(1) == QStringLiteral("--diagnose-static")) {
        const QString algorithm = gt::analysis::normalizedFormFindingAlgorithm(args.at(3));
        return diagnoseStatic(args, algorithm, 2, 4);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-static-runtime")) {
        return diagnoseStaticRuntime(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-static-friction")) {
        return diagnoseStaticFriction(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-driven")) {
        return diagnoseDriven(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-driven-friction")) {
        return diagnoseDriven(args, true);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-driven-no-friction")) {
        return diagnoseDriven(args, false, true);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-design-formfinding")) {
        return diagnoseDesignFormFinding(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-project-internal-membrane")) {
        return diagnoseProjectInternalMembraneInitialSystem(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-stability")) {
        return diagnoseStability(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-modal")) {
        return diagnoseModal(args);
    }
    if (args.size() >= 4 && args.at(1) == QStringLiteral("--diagnose-dynamic-export")) {
        return diagnoseDynamicExport(args);
    }
    if (args.size() >= 5 && args.at(1) == QStringLiteral("--diagnose-seismic")) {
        return diagnoseSeismicExport(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-dynamic")) {
        return diagnoseDynamic(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-driven-dynamic")) {
        return diagnoseDrivenDynamic(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-cable-rupture")) {
        return diagnoseCableRupture(args);
    }
    if (args.size() >= 2
        && args.at(1) == QStringLiteral("--diagnose-dynamic-output-default")) {
        return diagnoseDynamicOutputDefault();
    }
    if (args.size() >= 2
        && args.at(1) == QStringLiteral("--diagnose-contact-element-batch-selection")) {
        return diagnoseContactElementBatchSelection();
    }
    if (args.size() >= 2 && args.at(1) == QStringLiteral("--diagnose-contact-friction")) {
        return diagnoseContactFriction(args);
    }
    if (args.size() >= 2 && args.at(1) == QStringLiteral("--diagnose-point-contact")) {
        return diagnosePointContact(args);
    }
    if (args.size() >= 2 && args.at(1) == QStringLiteral("--diagnose-support-drive")) {
        return diagnoseSupportDrive(args);
    }
    if (args.size() >= 2 && args.at(1) == QStringLiteral("--diagnose-support-drive-ui")) {
        return diagnoseSupportDriveUi(args);
    }
    if (args.size() >= 2 && args.at(1) == QStringLiteral("--diagnose-support-drive-friction")) {
        return diagnoseSupportDriveFriction(args);
    }
    if (args.size() >= 2 && args.at(1) == QStringLiteral("--diagnose-cable-friction-dynamic")) {
        return diagnoseCableFrictionDynamic(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-sensitivity")) {
        return diagnoseSensitivity(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-sensitivity-fd")) {
        return diagnoseSensitivityFiniteDifference(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-section-optimize")) {
        return diagnoseSectionOptimization(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-section-sensitivity-sparsity")) {
        return diagnoseSectionSensitivitySparsity(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-conditioning")) {
        return diagnoseConditioning(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-model-performance")) {
        return diagnoseModelPerformance(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--diagnose-cad-import")) {
        return diagnoseCadImport(args);
    }
    if (args.size() >= 3 && args.at(1) == QStringLiteral("--compare-beam-formulations")) {
        return compareBeamFormulations(args);
    }
    if (args.size() == 4 && args.at(1) == QStringLiteral("--convert-legacy-txt-to-cgcs")) {
        return convertLegacyTxtToCgcs(args);
    }
    if (args.size() == 4 && args.at(1) == QStringLiteral("--dump-cgcs-json")) {
        return dumpCgcsJson(args);
    }
    if (args.size() == 4 && args.at(1) == QStringLiteral("--export-ansys-apdl")) {
        return exportAnsysApdl(args);
    }
    if (args.size() == 4 && args.at(1) == QStringLiteral("--export-report")) {
        MainWindow window;
        window.resize(1440, 900);
        window.show();
        app.processEvents();
        QString err;
        if (!window.loadProjectFromPath(args.at(2), &err)) {
            QTextStream(stderr) << "loadProjectFromPath failed: " << err << "\n";
            return 2;
        }
        app.processEvents();
        gt::exporting::CalculationReportConfig cfg;
        cfg.projectName = QFileInfo(args.at(2)).completeBaseName();
        cfg.includeDynamicAnalysis = true;
        cfg.includeConstructionSimulation = true;
        if (!window.exportCalculationReportWithConfig(args.at(3), cfg, false, &err)) {
            QTextStream(stderr) << "exportCalculationReportWithConfig failed: " << err << "\n";
            return 3;
        }
        QTextStream(stdout) << "Exported report: " << args.at(3) << "\n";
        return 0;
    }

    const QString command = args.value(1);
    if (command.startsWith("--") && command != "--welcome" && command != "--robots") {
        QTextStream(stderr) << "Unknown command or missing arguments: " << command << Qt::endl;
        return 2;
    }
    QSplashScreen splash(createStartupSplashPixmap());
    splash.show();
    app.processEvents();

    MainWindow window;
    window.showMaximized();
    splash.finish(&window);
    auto *updateAction = new QShortcut(QKeySequence(QStringLiteral("Ctrl+Alt+U")), &window);
    QObject::connect(updateAction, &QShortcut::activated, &window, [&window] { cgcs::updates::checkNow(&window); });
    auto *welcomeAction = new QShortcut(QKeySequence(Qt::Key_F1), &window);
    QObject::connect(welcomeAction,&QShortcut::activated,&window,[&window](){
        const auto path = cgcs::community::welcome(&window,true);
        if (!path.isEmpty()) QProcess::startDetached(QCoreApplication::applicationFilePath(), QStringList{gt::ui::isEnglish() ? QStringLiteral("--lang=en") : QStringLiteral("--lang=zh"), path});
    });
    if (args.value(1) == QStringLiteral("--robots")) {
        QString error;
        if (!window.loadDriveExample(args.value(2, QStringLiteral("quadruped")), &error)) {
            QMessageBox::critical(&window, QStringLiteral("CGCS"), error);
            return 2;
        }
    } else if (args.size() == 1 || args.at(1) == QStringLiteral("--welcome")) {
        const auto path = cgcs::community::welcome(&window,args.size() > 1);
        if (!path.isEmpty()) window.openModelFileInBackground(path);
    } else if (args.size() >= 2) {
        const QString projectPath = args.at(1);
        if (QFileInfo(projectPath).isFile()) {
            // Big files take a while: read in the background with the window already up.
            window.openModelFileInBackground(projectPath);
        }
    }
    cgcs::updates::scheduleCheck(&window);
    return app.exec();
}
