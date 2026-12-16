#pragma once

#include <algorithm>
#include <QVector>

#include "analysis/ForceFindingTypes.h"
#include "analysis/FormFindingTypes.h"
#include "analysis/SelfStressOptimizationService.h"
#include "analysis/StabilityAnalysisService.h"
#include "analysis/TopologyFindingTypes.h"
#include "model/GuiModel.h"

namespace gt::design {

struct ParameterDesignTask {
    int id = 0;
    QString typeKey = QStringLiteral("formfinding");
    QString stepKey = QStringLiteral("equilibrium");
    QString name;
    gt::analysis::FormFindingOptions formFindingOptions;
    gt::analysis::ForceFindingOptions forceFindingOptions;
    gt::analysis::SelfStressOptimizationOptions selfStressOptimizationOptions;
    gt::analysis::StabilityAnalysisOptions stabilityOptions;
    gt::analysis::TopologyFindingOptions topologyFindingOptions;
    bool convertType0AfterSolve = true;
    bool useCasadi = true;
    QString runtimeStatus = QStringLiteral("pending");
    QString runtimeMessage;
    bool hasInitialLagrangeResult = false;
    gt::math::Vector initialLagrangeState;
    gt::math::Vector initialLagrangeMultipliers;
    int initialLagrangeConstraintRank = 0;
    int initialLagrangeConstraintCount = 0;
    double initialLagrangeRelativeResidual = 0.0;
    double initialLagrangeNorm = 0.0;
    bool hasFormFindingResult = false;
    gt::analysis::FormFindingResult formFindingResult;
    bool hasForceFindingResult = false;
    gt::analysis::ForceFindingResult forceFindingResult;
    bool hasSelfStressOptimizationResult = false;
    gt::analysis::SelfStressOptimizationResult selfStressOptimizationResult;
    bool hasStabilityResult = false;
    gt::analysis::StabilityAnalysisResult stabilityResult;
    bool hasTopologyFindingResult = false;
    gt::analysis::TopologyFindingResult topologyFindingResult;
};

struct ParameterDesignState {
    QVector<ParameterDesignTask> tasks;
    gt::model::GuiModel designModel;
    bool hasDesignModel = false;
};

inline QString normalizedTaskStatus(const QString& status) {
    const QString value = status.trimmed().toLower();
    if (value == QStringLiteral("running")
        || value == QStringLiteral("completed")
        || value == QStringLiteral("failed")
        || value == QStringLiteral("skipped")) {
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
    if (value == QStringLiteral("skipped")) {
        return QStringLiteral("Skipped");
    }
    return QStringLiteral("Pending");
}

inline gt::analysis::FormFindingOptions defaultFormFindingOptions() {
    gt::analysis::FormFindingOptions options;
    options.solverAlgorithm = QStringLiteral("improved_lm");
    options.autoResidualTolerance = true;
    options.residualTolerance = 1.0e-6;
    options.stepTolerance = 1.0e-8;
    options.maxIterations = 10000;
    options.considerLoads = false;
    options.considerSelfWeight = false;
    options.estimateInitialLagrangeMultipliers = false;
    return options;
}

inline gt::analysis::ForceFindingOptions defaultForceFindingOptions() {
    gt::analysis::ForceFindingOptions options;
    options.precisionDigits = 8;
    options.singularTolerance = 1.0e-6;
    options.modeNormalization = QStringLiteral("max_abs");
    return options;
}

inline gt::analysis::SelfStressOptimizationOptions defaultSelfStressOptimizationOptions() {
    gt::analysis::SelfStressOptimizationOptions options;
    options.targetElementForce = 100.0;
    options.constraintForceWeight = 0.0;
    options.regularizationWeight = 1.0e-8;
    options.positiveForceBiasWeight = 1.0;
    options.updateInitialLengths = true;
    options.updateType0ForceValues = true;
    options.updateDisplayRoleFromForceSign = false;
    options.writeSolutionGuess = true;
    return options;
}

inline gt::analysis::StabilityAnalysisOptions defaultStabilityAnalysisOptions() {
    gt::analysis::StabilityAnalysisOptions options;
    options.stabilityDifferenceStep = 1.0e-7;
    options.eigenvalueTolerance = 1.0e-6;
    options.eigenvalueCount = 10;
    options.eigenSolver = QStringLiteral("spectra");
    options.maxEigenIterations = 200;
    options.eigenResidualTolerance = 1.0e-8;
    options.useEigenJacobiPreconditioner = true;
    options.fallbackToDenseEigenSolver = true;
    options.forceZeroLagrangeMultipliers = false;
    return options;
}

inline gt::analysis::TopologyFindingOptions defaultTopologyFindingTaskOptions() {
    return gt::analysis::defaultTopologyFindingOptions();
}

inline ParameterDesignTask makeParameterTask(int id,
                                             const QString& typeKey,
                                             const QString& stepKey,
                                             const QString& name) {
    ParameterDesignTask task;
    task.id = id;
    task.typeKey = typeKey.trimmed().toLower();
    task.stepKey = stepKey.trimmed().toLower();
    task.name = name;
    task.formFindingOptions = defaultFormFindingOptions();
    task.forceFindingOptions = defaultForceFindingOptions();
    task.selfStressOptimizationOptions = defaultSelfStressOptimizationOptions();
    task.stabilityOptions = defaultStabilityAnalysisOptions();
    task.topologyFindingOptions = defaultTopologyFindingTaskOptions();
    task.convertType0AfterSolve = true;
    task.useCasadi = true;
    task.runtimeStatus = QStringLiteral("pending");
    task.runtimeMessage.clear();
    task.hasInitialLagrangeResult = false;
    task.initialLagrangeState = gt::math::Vector::Zero(0);
    task.initialLagrangeMultipliers = gt::math::Vector::Zero(0);
    task.initialLagrangeConstraintRank = 0;
    task.initialLagrangeConstraintCount = 0;
    task.initialLagrangeRelativeResidual = 0.0;
    task.initialLagrangeNorm = 0.0;
    task.hasFormFindingResult = false;
    task.hasForceFindingResult = false;
    task.hasSelfStressOptimizationResult = false;
    task.hasStabilityResult = false;
    task.hasTopologyFindingResult = false;
    return task;
}

// 各工作流的规范步骤顺序。任务树显示、缺步补建、以及"运行某步会清除下游结果"
// 的下游判定都以此为准——不能依赖 tasks 向量的当前次序（任务被删除后 ensure 只能
// push_back 补建，向量次序会乱）。
inline const QVector<QString>& workflowStepOrder(const QString& workflowKey) {
    static const QVector<QString> parameterOrder{
        QStringLiteral("initiallagrange"), QStringLiteral("equilibrium"), QStringLiteral("stability")};
    static const QVector<QString> shapeOrder{
        QStringLiteral("selfstress"), QStringLiteral("forceopt"),
        QStringLiteral("equilibrium"), QStringLiteral("stability")};
    static const QVector<QString> topologyOrder{
        QStringLiteral("topology"), QStringLiteral("selfstress"), QStringLiteral("forceopt"),
        QStringLiteral("equilibrium"), QStringLiteral("stability")};
    const QString normalized = workflowKey.trimmed().toLower();
    if (normalized == QStringLiteral("topology")) {
        return topologyOrder;
    }
    if (normalized == QStringLiteral("shape")) {
        return shapeOrder;
    }
    return parameterOrder;
}

// 步骤在规范顺序中的名次；未知步骤排在已知步骤之后（保持相对稳定）。
inline int workflowStepRank(const QString& workflowKey, const QString& stepKey) {
    const QVector<QString>& order = workflowStepOrder(workflowKey);
    const int idx = order.indexOf(stepKey.trimmed().toLower());
    return idx < 0 ? order.size() : idx;
}

// 把任务向量按规范步骤顺序稳定排序。ensure*Workflow 收尾时调用：任务被删除后
// 补建的步骤会落在末尾、已保存的乱序工程也在此自愈。
inline void sortTasksByWorkflowOrder(ParameterDesignState& state, const QString& workflowKey) {
    std::stable_sort(state.tasks.begin(),
                     state.tasks.end(),
                     [&workflowKey](const ParameterDesignTask& a, const ParameterDesignTask& b) {
                         return workflowStepRank(workflowKey, a.stepKey)
                                < workflowStepRank(workflowKey, b.stepKey);
                     });
}

inline void ensureParameterWorkflow(ParameterDesignState& state) {
    bool hasEquilibrium = false;
    bool hasStability = false;
    bool hasInitialLagrange = false;
    int maxId = 0;
    for (const ParameterDesignTask& task : state.tasks) {
        maxId = std::max(maxId, task.id);
        if (task.stepKey == QStringLiteral("initiallagrange")) {
            hasInitialLagrange = true;
        } else if (task.stepKey == QStringLiteral("equilibrium")) {
            hasEquilibrium = true;
        } else if (task.stepKey == QStringLiteral("stability")) {
            hasStability = true;
        }
    }

    if (!hasInitialLagrange) {
        state.tasks.push_front(makeParameterTask(++maxId,
                                                 QStringLiteral("initiallagrange"),
                                                 QStringLiteral("initiallagrange"),
                                                 QStringLiteral("Estimate initial guess")));
    }
    if (!hasEquilibrium) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("formfinding"),
                                                QStringLiteral("equilibrium"),
                                                QStringLiteral("Equilibrium")));
    }
    if (!hasStability) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("stabilityanalysis"),
                                                QStringLiteral("stability"),
                                                QStringLiteral("Stability")));
    }
    sortTasksByWorkflowOrder(state, QStringLiteral("parameter"));
}

inline void ensureShapeWorkflow(ParameterDesignState& state) {
    bool hasSelfStress = false;
    bool hasForceOpt = false;
    bool hasEquilibrium = false;
    bool hasStability = false;
    int maxId = 0;
    for (const ParameterDesignTask& task : state.tasks) {
        maxId = std::max(maxId, task.id);
        if (task.stepKey == QStringLiteral("selfstress")) {
            hasSelfStress = true;
        } else if (task.stepKey == QStringLiteral("forceopt")) {
            hasForceOpt = true;
        } else if (task.stepKey == QStringLiteral("equilibrium")) {
            hasEquilibrium = true;
        } else if (task.stepKey == QStringLiteral("stability")) {
            hasStability = true;
        }
    }

    if (!hasSelfStress) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("forcefinding"),
                                                QStringLiteral("selfstress"),
                                                QStringLiteral("Self-stress")));
    }
    if (!hasForceOpt) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("applyprestress"),
                                                QStringLiteral("forceopt"),
                                                QStringLiteral("Force opt")));
    }
    if (!hasEquilibrium) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("formfinding"),
                                                QStringLiteral("equilibrium"),
                                                QStringLiteral("Equilibrium")));
    }
    if (!hasStability) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("stabilityanalysis"),
                                                QStringLiteral("stability"),
                                                QStringLiteral("Stability")));
    }
    sortTasksByWorkflowOrder(state, QStringLiteral("shape"));
}

inline void ensureTopologyWorkflow(ParameterDesignState& state) {
    bool hasTopology = false;
    bool hasSelfStress = false;
    bool hasForceOpt = false;
    bool hasEquilibrium = false;
    bool hasStability = false;
    int maxId = 0;
    for (const ParameterDesignTask& task : state.tasks) {
        maxId = std::max(maxId, task.id);
        if (task.stepKey == QStringLiteral("topology")) {
            hasTopology = true;
        } else if (task.stepKey == QStringLiteral("selfstress")) {
            hasSelfStress = true;
        } else if (task.stepKey == QStringLiteral("forceopt")) {
            hasForceOpt = true;
        } else if (task.stepKey == QStringLiteral("equilibrium")) {
            hasEquilibrium = true;
        } else if (task.stepKey == QStringLiteral("stability")) {
            hasStability = true;
        }
    }

    if (!hasTopology) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("topologyfinding"),
                                                QStringLiteral("topology"),
                                                QStringLiteral("Topology")));
    }
    if (!hasSelfStress) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("forcefinding"),
                                                QStringLiteral("selfstress"),
                                                QStringLiteral("Self-stress")));
    }
    if (!hasForceOpt) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("applyprestress"),
                                                QStringLiteral("forceopt"),
                                                QStringLiteral("Force opt")));
    }
    if (!hasEquilibrium) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("formfinding"),
                                                QStringLiteral("equilibrium"),
                                                QStringLiteral("Equilibrium")));
    }
    if (!hasStability) {
        state.tasks.push_back(makeParameterTask(++maxId,
                                                QStringLiteral("stabilityanalysis"),
                                                QStringLiteral("stability"),
                                                QStringLiteral("Stability")));
    }
    sortTasksByWorkflowOrder(state, QStringLiteral("topology"));
}

inline int findTaskIndex(const ParameterDesignState& state, int taskId) {
    for (int idx = 0; idx < state.tasks.size(); ++idx) {
        if (state.tasks[idx].id == taskId) {
            return idx;
        }
    }
    return -1;
}

inline int findStepIndex(const ParameterDesignState& state, const QString& stepKey) {
    const QString normalized = stepKey.trimmed().toLower();
    for (int idx = 0; idx < state.tasks.size(); ++idx) {
        if (state.tasks[idx].stepKey == normalized) {
            return idx;
        }
    }
    return -1;
}

inline bool hasCompletedEquilibrium(const ParameterDesignState& state) {
    const int taskIdx = findStepIndex(state, QStringLiteral("equilibrium"));
    return taskIdx >= 0
           && normalizedTaskStatus(state.tasks[taskIdx].runtimeStatus) == QStringLiteral("completed");
}

inline bool hasCompletedTopology(const ParameterDesignState& state) {
    const int taskIdx = findStepIndex(state, QStringLiteral("topology"));
    return taskIdx >= 0
           && normalizedTaskStatus(state.tasks[taskIdx].runtimeStatus) == QStringLiteral("completed");
}

inline QString aggregateWorkflowStatus(const ParameterDesignState& state) {
    bool anyRunning = false;
    bool anyFailed = false;
    bool anyCompleted = false;
    for (const ParameterDesignTask& task : state.tasks) {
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

inline void resetRuntime(ParameterDesignState& state, bool clearDesignModel) {
    for (ParameterDesignTask& task : state.tasks) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage.clear();
        task.hasInitialLagrangeResult = false;
        task.initialLagrangeState = gt::math::Vector::Zero(0);
        task.initialLagrangeMultipliers = gt::math::Vector::Zero(0);
        task.initialLagrangeConstraintRank = 0;
        task.initialLagrangeConstraintCount = 0;
        task.initialLagrangeRelativeResidual = 0.0;
        task.initialLagrangeNorm = 0.0;
        task.hasFormFindingResult = false;
        task.formFindingResult = gt::analysis::FormFindingResult();
        task.hasForceFindingResult = false;
        task.forceFindingResult = gt::analysis::ForceFindingResult();
        task.hasSelfStressOptimizationResult = false;
        task.selfStressOptimizationResult = gt::analysis::SelfStressOptimizationResult();
        task.hasStabilityResult = false;
        task.stabilityResult = gt::analysis::StabilityAnalysisResult();
        task.hasTopologyFindingResult = false;
        task.topologyFindingResult = gt::analysis::TopologyFindingResult();
    }
    if (clearDesignModel) {
        state.designModel.clear();
        state.hasDesignModel = false;
    }
}

} // namespace gt::design
