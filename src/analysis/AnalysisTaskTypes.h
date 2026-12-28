#pragma once

#include <limits>
#include <QString>
#include <QVector>

#include "analysis/DrivenSimulationTypes.h"
#include "analysis/DynamicAnalysisTypes.h"
#include "analysis/FormFindingTypes.h"
#include "analysis/GlobalStabilityAnalysisService.h"
#include "analysis/ModalAnalysisService.h"
#include "model/GuiModel.h"

namespace gt::analysis {

struct AnalysisTask {
    int id = 0;
    QString typeKey = QStringLiteral("static");
    QString name = QStringLiteral("Static");
    FormFindingOptions options;
    DrivenSimulationOptions drivenOptions;
    ModalAnalysisOptions modalOptions;
    // 整体稳定系数（typeKey "globalstability"）：options 为设计荷载工况。
    GlobalStabilityOptions globalStabilityOptions;
    GlobalStabilityResult globalStabilityResult;
    QString runtimeStatus = QStringLiteral("pending");
    QString runtimeMessage;
    bool hasResult = false;
    FormFindingResult result;
    DrivenSimulationResult drivenResult;
    ModalAnalysisResult modalResult;
    DynamicAnalysisOptions dynamicOptions;
    DynamicAnalysisResult dynamicResult;
    struct StaticStepResult {
        int index = 0;
        double loadFactor = 0.0;
        bool success = false;
        QString message;
        double residualNorm = 0.0;
        int exitFlag = 0;
        FormFindingResult formFindingResult;
        gt::model::GuiModel previewModel;
    };
    struct StaticFrictionContactResult {
        int elementId = 0;
        int subnodeId = 0;
        int contactIndex = 0;
        // 动力摩擦把连续索拆成两节点索段；保存接触点两侧索段 id，供重开工程后
        // 仍能从分段模型恢复滑动箭头方向。静力连续索结果可保持为 0。
        int leftSegmentElementId = 0;
        int rightSegmentElementId = 0;
        double wrapAngle = 0.0;
        QString state = QStringLiteral("stick");
        double slip = 0.0;
        double leftForce = 0.0;
        double rightForce = 0.0;
        double logForceRatio = 0.0;
        double utilization = 0.0;
        // Cumulative at this guide. Older projects did not store friction work.
        double dissipatedEnergy = std::numeric_limits<double>::quiet_NaN();
    };
    struct StaticFrictionStepResult {
        int parentStepIndex = 0;
        int acceptedSubstepIndex = 0;
        bool autoSubdivided = false;
        double stepStartFactor = 0.0;
        double stepEndFactor = 0.0;
        std::vector<StaticFrictionContactResult> contacts;
    };
    struct StaticResult {
        bool loadSteppingEnabled = false;
        int stepCount = 0;
        int completedStepCount = 0;
        int steppedLoadGroupId = 0;
        std::vector<int> steppedLoadGroupIds;
        QString frictionMode = QStringLiteral("disabled");
        double globalFrictionMu = 0.0;
        bool autoFrictionSubsteppingEnabled = false;
        bool inheritFrictionStateAcrossLoadSteps = true;
        std::vector<double> loadFactors;
        std::vector<StaticStepResult> steps;
        std::vector<StaticFrictionStepResult> frictionSteps;
        FormFindingResult baseResult;
        StaticStepResult finalStep;
        QString responseXAxisLabel = QStringLiteral("Load factor");
        std::vector<double> responseXAxisValues;
        DrivenResponseCurveConfig responseCurveConfig;
        gt::model::GuiModel referenceModel;
    } staticResult;
    gt::model::GuiModel resultModel;
};

struct AnalysisTaskState {
    QVector<AnalysisTask> tasks;
};

inline QString normalizedTaskStatus(const QString& status) {
    const QString value = status.trimmed().toLower();
    if (value == QStringLiteral("running")
        || value == QStringLiteral("completed")
        || value == QStringLiteral("failed")) {
        return value;
    }
    return QStringLiteral("pending");
}

inline QString displayStatusText(const QString& status) {
    const QString value = normalizedTaskStatus(status);
    if (value == QStringLiteral("running")) {
        return QStringLiteral("Running");
    }
    if (value == QStringLiteral("completed")) {
        return QStringLiteral("Completed");
    }
    if (value == QStringLiteral("failed")) {
        return QStringLiteral("Failed");
    }
    return QStringLiteral("Pending");
}

inline QString normalizedStaticFrictionMode(const QString& mode) {
    const QString value = mode.trimmed().toLower();
    if (value == QStringLiteral("enabled")
        || value == QStringLiteral("friction")
        || value == QStringLiteral("with_friction")) {
        return QStringLiteral("enabled");
    }
    return QStringLiteral("disabled");
}

inline FormFindingOptions defaultStaticOptions() {
    FormFindingOptions options;
    options.solverAlgorithm = QStringLiteral("improved_lm");
    options.autoResidualTolerance = true;
    options.residualTolerance = 1.0e-6;
    options.stepTolerance = 1.0e-8;
    options.maxIterations = 10000;
    options.considerLoads = true;
    options.considerSelfWeight = false;
    options.maxIterations = 10000;
    return options;
}

inline DrivenSimulationOptions defaultDrivenSimulationOptions() {
    DrivenSimulationOptions options;
    options.driverMode = QStringLiteral("line");
    options.airDriveMode = QStringLiteral("volume_delta");
    options.baseTaskSourceKey = QStringLiteral("parameter");
    options.baseTaskId = 0;
    options.baseTaskName.clear();
    options.targetElementId = 0;
    options.targetElementIds.clear();
    options.drivenElementRanges.clear();
    options.drivenInflationRanges.clear();
    options.activeLoadGroupIds.clear();
    options.startLength = 0.0;
    options.endLength = 0.0;
    options.stepCount = 5;
    options.solverAlgorithm = QStringLiteral("improved_lm");
    options.autoResidualTolerance = true;
    options.residualTolerance = 1.0e-6;
    options.stepTolerance = 1.0e-7;
    options.maxIterations = 10000;
    options.initialLambda = 1.0e-3;
    options.lambdaFactor = 10.0;
    options.maxLambda = 1.0e9;
    options.minLambda = defaultLmMinLambda();
    options.finiteDifferenceStep = 1.0e-8;
    options.useCasadi = true;
    options.considerSelfWeight = false;
    options.considerGroundContact = false;
    options.frictionMode = QStringLiteral("disabled");
    options.globalFrictionMu = 0.0;
    return options;
}

inline DrivenResponseCurveConfig defaultDrivenResponseCurveConfig() {
    DrivenResponseCurveConfig config;
    config.responseType = QStringLiteral("element_force");
    config.targetId = 0;
    config.component = QStringLiteral("force");
    return config;
}

inline int nextTaskId(const AnalysisTaskState& state) {
    int maxId = 0;
    for (const AnalysisTask& task : state.tasks) {
        maxId = std::max(maxId, task.id);
    }
    return maxId + 1;
}

inline AnalysisTask makeStaticTask(int id, const QString& name = QStringLiteral("Static")) {
    AnalysisTask task;
    task.id = id;
    task.typeKey = QStringLiteral("static");
    task.name = name;
    task.options = defaultStaticOptions();
    task.drivenOptions = defaultDrivenSimulationOptions();
    task.drivenResult.responseCurveConfig = defaultDrivenResponseCurveConfig();
    task.staticResult.responseCurveConfig.responseType = QStringLiteral("node_displacement");
    task.staticResult.responseCurveConfig.component = QStringLiteral("umag");
    task.runtimeStatus = QStringLiteral("pending");
    task.runtimeMessage.clear();
    task.hasResult = false;
    return task;
}

inline AnalysisTask makeDrivenSimulationTask(
    int id,
    const QString& name = QStringLiteral("Driving")) {
    AnalysisTask task;
    task.id = id;
    task.typeKey = QStringLiteral("drivensimulation");
    task.name = name;
    task.options = defaultStaticOptions();
    task.drivenOptions = defaultDrivenSimulationOptions();
    task.drivenResult.responseCurveConfig = defaultDrivenResponseCurveConfig();
    task.runtimeStatus = QStringLiteral("pending");
    task.runtimeMessage.clear();
    task.hasResult = false;
    return task;
}

inline AnalysisTask makeModalTask(int id, const QString& name = QStringLiteral("模态分析")) {
    AnalysisTask task;
    task.id = id;
    task.typeKey = QStringLiteral("modal");
    task.name = name;
    task.options = defaultStaticOptions();
    task.options.considerLoads = false;
    task.options.considerSelfWeight = false;
    task.drivenOptions = defaultDrivenSimulationOptions();
    task.modalOptions = ModalAnalysisOptions();
    task.runtimeStatus = QStringLiteral("pending");
    task.runtimeMessage.clear();
    task.hasResult = false;
    return task;
}

inline AnalysisTask makeGlobalStabilityTask(int id,
                                            const QString& name = QStringLiteral("整体稳定系数")) {
    AnalysisTask task;
    task.id = id;
    task.typeKey = QStringLiteral("globalstability");
    task.name = name;
    task.options = defaultStaticOptions();
    task.options.considerLoads = true;
    task.options.considerSelfWeight = false;
    task.drivenOptions = defaultDrivenSimulationOptions();
    task.globalStabilityOptions = GlobalStabilityOptions();
    task.runtimeStatus = QStringLiteral("pending");
    task.runtimeMessage.clear();
    task.hasResult = false;
    return task;
}

inline DynamicAnalysisOptions defaultDynamicAnalysisOptions() {
    DynamicAnalysisOptions options;
    options.analysisType = QStringLiteral("seismic");
    options.integrator = DynamicIntegrator::Newmark;
    // 地震默认带数值阻尼 Newmark（压制刚性结构高频数值发散）。
    options.newmarkGamma = 0.6;
    options.newmarkBeta = 0.3025;
    options.massModel = QStringLiteral("lumped");
    options.totalTime = 10.0;
    options.timeStep = 0.002; // 分析子步；地震记录步长常 0.02s，对刚性结构过粗会发散
    options.rayleighAlphaM = 0.0;
    options.rayleighBetaK = 0.0;
    options.dampingRatio = 0.01; // 默认 1% 阻尼比
    options.dampingModel = QString(); // 空=自动（断索用刚度阻尼，其余用瑞雷）
    options.maxNewtonIterations = 30;
    options.autoResidualTolerance = true;
    options.considerStaticLoads = true;
    options.outputEveryNSteps = defaultDynamicOutputEveryNSteps(options.timeStep);
    return options;
}

inline AnalysisTask makeDynamicTask(int id, const QString& name = QStringLiteral("动力时程")) {
    AnalysisTask task;
    task.id = id;
    task.typeKey = QStringLiteral("dynamic");
    task.name = name;
    task.options = defaultStaticOptions();
    task.drivenOptions = defaultDrivenSimulationOptions();
    task.dynamicOptions = defaultDynamicAnalysisOptions();
    task.runtimeStatus = QStringLiteral("pending");
    task.runtimeMessage.clear();
    task.hasResult = false;
    return task;
}

// 动力时程任务的后处理（动画/响应曲线/逐帧预览）复用静力载体 staticResult，故在静力
// 后处理分支处一并放行 "dynamic"。
inline bool taskUsesStaticPostProcessing(const QString& typeKey) {
    const QString value = typeKey.trimmed().toLower();
    return value == QStringLiteral("static") || value == QStringLiteral("dynamic");
}

inline QString aggregateWorkflowStatus(const AnalysisTaskState& state) {
    bool anyRunning = false;
    bool anyFailed = false;
    bool anyCompleted = false;
    for (const AnalysisTask& task : state.tasks) {
        const QString status = normalizedTaskStatus(task.runtimeStatus);
        anyRunning = anyRunning || status == QStringLiteral("running");
        anyFailed = anyFailed || status == QStringLiteral("failed");
        anyCompleted = anyCompleted || status == QStringLiteral("completed");
    }
    if (anyRunning) {
        return QStringLiteral("running");
    }
    if (anyFailed) {
        return QStringLiteral("failed");
    }
    if (anyCompleted) {
        return QStringLiteral("completed");
    }
    return QStringLiteral("pending");
}

inline int findTaskIndex(const AnalysisTaskState& state, int taskId) {
    for (int idx = 0; idx < state.tasks.size(); ++idx) {
        if (state.tasks[idx].id == taskId) {
            return idx;
        }
    }
    return -1;
}

inline void resetRuntime(AnalysisTaskState& state) {
    for (AnalysisTask& task : state.tasks) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage.clear();
        task.hasResult = false;
        task.result = FormFindingResult();
        task.drivenResult = DrivenSimulationResult();
        task.drivenResult.responseCurveConfig = defaultDrivenResponseCurveConfig();
        task.dynamicResult = DynamicAnalysisResult();
        task.globalStabilityResult = GlobalStabilityResult();
        task.staticResult = AnalysisTask::StaticResult();
        task.staticResult.responseCurveConfig.responseType = QStringLiteral("node_displacement");
        task.staticResult.responseCurveConfig.component = QStringLiteral("umag");
        task.resultModel.clear();
    }
}

} // namespace gt::analysis
