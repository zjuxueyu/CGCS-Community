#pragma once

#include <QString>
#include <QJsonObject>

#include <array>
#include <functional>
#include <limits>
#include <vector>

#include "analysis/FormFindingTypes.h"
#include "model/GuiModel.h"

namespace gt::analysis {

struct DrivenSimulationStatus {
    QString stage;
    QString message;
    int currentStep = 0;
    int totalSteps = 0;
    double targetLength = 0.0;
    double targetDelta = 0.0;
    double residualNorm = std::numeric_limits<double>::quiet_NaN();
};

struct DrivenResponseCurveConfig {
    QString responseType = QStringLiteral("element_force");
    int targetId = 0;
    QString component = QStringLiteral("force");
};

struct DrivenElementDriveRange {
    int elementId = 0;
    int segmentIndex = 0;
    double startDelta = 0.0;
    double endDelta = 0.0;
    int startStep = 1;
    int endStep = 0;
};

struct DrivenInflationDriveRange {
    int loadId = 0;
    int chamberId = 0;
    std::vector<int> targetMembraneElementIds;
    gt::model::InflationClosureMode closureMode = gt::model::InflationClosureMode::ClosedSurface;
    double externalPressure = 101325.0;
    double gasTemperature = 293.15;
    double volumeRegularization = 0.0;
    bool reverseDirection = false;
    double startVolumeDelta = 0.0;
    double endVolumeDelta = 0.0;
    double startGaugePressure = 0.0;
    double endGaugePressure = 0.0;
    int startStep = 1;
    int endStep = 0;
};

struct DrivenJointDriveRange {
    int constraintId = 0;
    QString jointType;
    QString coordinate;
    double startValue = 0.0;
    double endValue = 0.0;
    int startStep = 1;
    int endStep = 0;
};

// 位移加载：直接给支座三个方向的目标位移，从基准位置线性推进到该值。
// displacement(d) 是第 d 个平动方向的**目标位移**（不是方向向量，也没有额外的位移标量）；
// 第 k 步的目标绝对坐标 = 基准坐标(d) + displacement(d) * 推进系数(k)，
// 推进系数在 [startStep, endStep] 内从 0 线性升到 1。
// **只有支座本身约束住的方向才有效**：未约束的方向保持自由（只约束 Z 的滑动支座
// 竖向加载时 X/Y 仍可自由滑动），该方向填的值会被忽略。
struct DrivenSupportDriveRange {
    int constraintId = 0;
    gt::math::Vector3 displacement = gt::math::Vector3::Zero();
    int startStep = 1;
    int endStep = 0;
};

struct DrivenSimulationStepResult;

struct DrivenFrictionContactStepResult {
    int elementId = 0;
    int subnodeId = 0;
    int contactIndex = 0;
    int leftSegmentElementId = 0;
    int rightSegmentElementId = 0;
    QString state = QStringLiteral("stick");
    QString previousState = QStringLiteral("stick");
    bool stateChanged = false;
    double slip = 0.0;
    double dissipatedEnergy = 0.0; // cumulative sliding work at this guide, J
    double wrapAngle = 0.0;
    double leftLength = 0.0;
    double rightLength = 0.0;
    double leftRestLength = 0.0;
    double rightRestLength = 0.0;
    double leftForce = 0.0;
    double rightForce = 0.0;
    double logForceRatio = 0.0;
    double capstanLimit = 0.0;
    double utilization = 0.0;
    double capstanLogResidual = std::numeric_limits<double>::quiet_NaN();
    double capstanForceResidual = std::numeric_limits<double>::quiet_NaN();
};

inline QString normalizedDrivenResponseType(const QString& value) {
    const QString normalized = value.trimmed().toLower();
    if (normalized == QStringLiteral("node_displacement")
        || normalized == QStringLiteral("element_force")) {
        return normalized;
    }
    return QStringLiteral("element_force");
}

inline QString normalizedDrivenResponseComponent(const QString& value,
                                                const QString& responseType) {
    const QString normalizedType = normalizedDrivenResponseType(responseType);
    const QString normalized = value.trimmed().toLower();
    if (normalizedType == QStringLiteral("node_displacement")) {
        if (normalized == QStringLiteral("ux")
            || normalized == QStringLiteral("uy")
            || normalized == QStringLiteral("uz")
            || normalized == QStringLiteral("umag")) {
            return normalized;
        }
        return QStringLiteral("umag");
    }
    return QStringLiteral("force");
}

inline bool isValidDrivenResponseCurveConfig(const DrivenResponseCurveConfig& config) {
    return config.targetId > 0;
}

struct DrivenSimulationOptions {
    // Optional planar contacts and finite sheaves on ordinary support drives.
    QJsonObject contactOptions;
    // Optional single-pass time mapping for the native dynamics integrator.
    QJsonObject dynamicDrive;
    bool returnToStart = false;
    QString driverMode = QStringLiteral("line");
    QString airDriveMode = QStringLiteral("volume_delta");
    QString baseTaskSourceKey = QStringLiteral("parameter");
    int baseTaskId = 0;
    QString baseTaskName;
    int targetElementId = 0;
    std::vector<int> targetElementIds;
    std::vector<DrivenElementDriveRange> drivenElementRanges;
    std::vector<DrivenInflationDriveRange> drivenInflationRanges;
    std::vector<DrivenJointDriveRange> drivenJointRanges;
    std::vector<DrivenSupportDriveRange> drivenSupportRanges;
    std::vector<int> activeLoadGroupIds;
    double startLength = 0.0;
    double endLength = 0.0;
    int stepCount = 5;
    QString solverAlgorithm = QStringLiteral("improved_lm");
    bool autoResidualTolerance = true;
    double residualTolerance = 1.0e-6;
    double stepTolerance = 1.0e-7;
    int maxIterations = 10000;
    double initialLambda = 1.0e-3;
    double lambdaFactor = 10.0;
    double maxLambda = 1.0e9;
    double minLambda = defaultLmMinLambda();
    double finiteDifferenceStep = 1.0e-8;
    std::vector<double> membraneHomotopyFactors;
    bool useCasadi = true;
    bool considerSelfWeight = false;
    bool considerGroundContact = false;
    QString frictionMode = QStringLiteral("disabled");
    double globalFrictionMu = 0.0;
    std::function<bool(const DrivenSimulationStatus&)> statusCallback;
    std::function<bool(const DrivenSimulationStatus&, const FormFindingIteration&)> iterationCallback;
    std::function<void(const DrivenSimulationStepResult&)> stepResultCallback;
};

struct DrivenSimulationStepResult {
    int index = 0;
    double time = -1.; // seconds, negative on a quasi-static path
    double kineticEnergy = 0.; // J
    double targetLength = 0.0;
    double targetDelta = 0.0;
    std::vector<double> targetLengths;
    std::vector<double> targetDeltas;
    std::vector<int> targetInflationLoadIds;
    bool success = false;
    QString message;
    double residualNorm = std::numeric_limits<double>::quiet_NaN();
    int exitFlag = 0;
    FormFindingResult formFindingResult;
    gt::model::GuiModel previewModel;
    std::vector<DrivenFrictionContactStepResult> frictionContacts;
};

struct DrivenSimulationResult {
    QString driverMode = QStringLiteral("line");
    QString airDriveMode = QStringLiteral("volume_delta");
    QString baseTaskSourceKey = QStringLiteral("parameter");
    int baseTaskId = 0;
    QString baseTaskName;
    int targetElementId = 0;
    int targetElementRow = -1;
    std::vector<int> targetElementIds;
    std::vector<int> targetElementRows;
    std::vector<DrivenElementDriveRange> drivenElementRanges;
    std::vector<DrivenInflationDriveRange> drivenInflationRanges;
    std::vector<DrivenJointDriveRange> drivenJointRanges;
    std::vector<DrivenSupportDriveRange> drivenSupportRanges;
    std::vector<int> targetInflationLoadIds;
    std::vector<double> lengthValues;
    std::vector<double> targetLengthValues;
    std::vector<double> deltaValues;
    std::vector<double> stepResiduals;
    std::vector<DrivenSimulationStepResult> steps;
    int completedStepCount = 0;
    int stepCount = 0;
    bool stoppedByUser = false;
    DrivenSimulationOptions options;
    DrivenResponseCurveConfig responseCurveConfig;
    gt::model::GuiModel baseModel;
    QString responseXAxisLabel = QStringLiteral("驱动步骤");
};

} // namespace gt::analysis
