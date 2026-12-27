#include "model/AxialSpring.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/DrivenTimeHistory.h"
#include "analysis/DrivenContact.h"
#include "analysis/ModelContactOptions.h"
#include "model/FaceSelection.h"
#include "analysis/PressureFrameForces.h"

#include <QStringList>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>

#include "analysis/AnalysisTaskTypes.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FrictionalCasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/FormFindingService.h"
#include "analysis/LevenbergMarquardtSolver.h"
#include "model/FormFindingResultApplier.h"
#include "model/GuiModel.h"

namespace {

using gt::analysis::DrivenSimulationOptions;
using gt::analysis::DrivenSimulationResult;
using gt::analysis::DrivenSimulationStatus;
using gt::analysis::DrivenSimulationStepResult;
using gt::analysis::DrivenFrictionContactStepResult;
using gt::analysis::DrivenElementDriveRange;
using gt::analysis::DrivenInflationDriveRange;
using gt::analysis::DrivenJointDriveRange;
using gt::analysis::DrivenSupportDriveRange;
using gt::analysis::FormFindingOptions;
using gt::analysis::FormFindingResult;
using gt::analysis::SolverTables;
using gt::math::Vector;

constexpr double kDrivenFrictionRatioTolerance = 1.0e-8;

QString normalizedDriverMode(const QString& value) {
    const QString mode = value.trimmed().toLower();
    if (mode == QStringLiteral("air")
        || mode == QStringLiteral("inflation")
        || mode == QStringLiteral("gas")
        || mode == QStringLiteral("air_drive")) {
        return QStringLiteral("air");
    }
    if (mode == QStringLiteral("joint")
        || mode == QStringLiteral("joint_drive")
        || mode == QStringLiteral("kinematic")) {
        return QStringLiteral("joint");
    }
    if (mode == QStringLiteral("support")
        || mode == QStringLiteral("support_drive")
        || mode == QStringLiteral("displacement")
        || mode == QStringLiteral("displacement_load")) {
        return QStringLiteral("support");
    }
    return QStringLiteral("line");
}

QString normalizedAirDriveMode(const QString& value) {
    const QString mode = value.trimmed().toLower();
    if (mode == QStringLiteral("pressure")
        || mode == QStringLiteral("constant_pressure")
        || mode == QStringLiteral("gauge_pressure")) {
        return QStringLiteral("pressure");
    }
    return QStringLiteral("volume_delta");
}

double beamAxialRestLength(const gt::analysis::BeamElementRecord& beamElement) {
    const double thermalScale = 1.0 + beamElement.thermalStrain;
    if (!(beamElement.referenceLength > 1.0e-12) || !std::isfinite(thermalScale) || thermalScale <= 1.0e-12) {
        return 0.0;
    }
    return beamElement.referenceLength * thermalScale;
}

enum class DrivenFrictionContactState {
    Stick = 0,
    SlipForward = 1,
    SlipBackward = -1
};

QString drivenFrictionContactStateToString(DrivenFrictionContactState state) {
    switch (state) {
    case DrivenFrictionContactState::SlipForward:
        return QStringLiteral("slip_forward");
    case DrivenFrictionContactState::SlipBackward:
        return QStringLiteral("slip_backward");
    case DrivenFrictionContactState::Stick:
    default:
        return QStringLiteral("stick");
    }
}

// A sliding real joint has zero local capstan friction even when the task
// enables friction elsewhere on the same continuous cable. Legacy nodes keep
// the task coefficient. Keep geometric wrap angles for output; only the
// solver's capstan angle is scaled (mu * theta is the governing product).
double realJointFrictionScale(const gt::model::GuiModel& model, int subnodeId) {
    const auto* owner = model.findGeneralizedNode(model.ownerNodeIdForSubnode(subnodeId));
    return owner && owner->realJoint.value(QStringLiteral("options")).toObject()
                       .value(QStringLiteral("cableConnection")).toString() == QStringLiteral("sliding")
               ? 0.0 : 1.0;
}

struct DrivenFrictionCableRuntime {
    int originalElementId = 0;
    QString originalName;
    std::vector<int> subnodeIds;
    std::vector<int> segmentElementIds;
    std::vector<double> wrapAngles;
    std::vector<double> frictionScales;
    std::vector<double> referenceRestLengths;
    double totalRestLength = 0.0;
    double axialRigidity = 0.0;
    double density = 0.0;
    double elasticModulus = 0.0;
    double area = 0.0;
};

struct DrivenFrictionState {
    std::vector<std::vector<double>> referenceRestLengths;
    std::vector<std::vector<double>> segmentRestLengths;
    std::vector<std::vector<DrivenFrictionContactState>> contactStates;
    std::vector<std::vector<double>> contactSlips;
    std::vector<std::vector<double>> currentWrapAngles;
    Vector lastSolution;
};

struct DrivenFrictionSolveResult {
    bool ok = false;
    bool stoppedByUser = false;
    bool recoverableFailure = false;
    QString errorMessage;
    FormFindingResult previewResult;
    gt::model::GuiModel previewModel;
    DrivenFrictionState convergedState;
    std::vector<std::vector<double>> segmentForces;
    std::vector<std::vector<double>> segmentLengths;
    std::vector<std::pair<int, int>> changedContacts;
    std::vector<double> changedContactRatios;
    std::vector<DrivenFrictionContactStepResult> contactResults;
};

QString normalizedSourceKey(const QString& value) {
    const QString normalized = value.trimmed().toLower();
    if (normalized == QStringLiteral("shape")) {
        return QStringLiteral("shape");
    }
    return QStringLiteral("parameter");
}

DrivenSimulationOptions normalizedOptions(const DrivenSimulationOptions& input) {
    DrivenSimulationOptions options = input;
    options.driverMode = normalizedDriverMode(input.driverMode);
    options.airDriveMode = normalizedAirDriveMode(input.airDriveMode);
    options.baseTaskSourceKey = normalizedSourceKey(input.baseTaskSourceKey);

    const bool frictionRequested =
        gt::analysis::normalizedStaticFrictionMode(input.frictionMode) == QStringLiteral("enabled");
    if (options.driverMode == QStringLiteral("line")) {
        std::vector<int> normalizedTargetIds;
        normalizedTargetIds.reserve(options.targetElementIds.size() + 1);
        auto appendTargetId = [&normalizedTargetIds](int elementId) {
            if (elementId <= 0
                || std::find(normalizedTargetIds.begin(), normalizedTargetIds.end(), elementId) != normalizedTargetIds.end()) {
                return;
            }
            normalizedTargetIds.push_back(elementId);
        };
        for (int elementId : options.targetElementIds) {
            appendTargetId(elementId);
        }
        appendTargetId(options.targetElementId);

        std::vector<DrivenElementDriveRange> normalizedRanges;
        normalizedRanges.reserve(options.drivenElementRanges.size());
        auto appendRange = [&normalizedRanges, frictionRequested](DrivenElementDriveRange range) {
            range.segmentIndex = frictionRequested ? std::max(0, range.segmentIndex) : 0;
            if (range.elementId <= 0
                || std::find_if(normalizedRanges.begin(),
                                normalizedRanges.end(),
                                [&range](const DrivenElementDriveRange& existing) {
                                    return existing.elementId == range.elementId
                                           && existing.segmentIndex == range.segmentIndex;
                                }) != normalizedRanges.end()) {
                return;
            }
            normalizedRanges.push_back(range);
        };
        for (DrivenElementDriveRange range : options.drivenElementRanges) {
            appendRange(range);
        }
        if (normalizedRanges.empty()
            && !(options.startLength > 0.0 && options.endLength > 0.0)) {
            for (int elementId : normalizedTargetIds) {
                DrivenElementDriveRange range;
                range.elementId = elementId;
                appendRange(range);
            }
        }
        options.drivenElementRanges = std::move(normalizedRanges);
        options.targetElementIds.clear();
        if (!options.drivenElementRanges.empty()) {
            options.targetElementIds.reserve(options.drivenElementRanges.size());
            for (const DrivenElementDriveRange& range : options.drivenElementRanges) {
                if (std::find(options.targetElementIds.begin(),
                              options.targetElementIds.end(),
                              range.elementId) == options.targetElementIds.end()) {
                    options.targetElementIds.push_back(range.elementId);
                }
            }
        } else {
            options.targetElementIds = std::move(normalizedTargetIds);
        }
        options.targetElementId = options.targetElementIds.empty() ? 0 : options.targetElementIds.front();
        options.drivenInflationRanges.clear();
        options.drivenJointRanges.clear();
        options.drivenSupportRanges.clear();
    } else if (options.driverMode == QStringLiteral("joint")) {
        std::vector<DrivenJointDriveRange> normalizedJointRanges;
        normalizedJointRanges.reserve(options.drivenJointRanges.size());
        for (DrivenJointDriveRange range : options.drivenJointRanges) {
            range.jointType = range.jointType.trimmed().toLower();
            range.coordinate = range.coordinate.trimmed().toLower();
            if (range.coordinate == QStringLiteral("slide")) {
                range.coordinate = QStringLiteral("translation");
            }
            if (std::abs(range.startValue) <= 1.0e-12 && std::abs(range.endValue) <= 1.0e-12) {
                continue;
            }
            if (range.constraintId <= 0
                || !((range.jointType == QStringLiteral("revolute") && range.coordinate == QStringLiteral("angle"))
                     || (range.jointType == QStringLiteral("prismatic") && range.coordinate == QStringLiteral("translation")))
                || std::find_if(normalizedJointRanges.begin(),
                                normalizedJointRanges.end(),
                                [&range](const DrivenJointDriveRange& existing) {
                                    return existing.constraintId == range.constraintId
                                           && existing.coordinate == range.coordinate;
                                }) != normalizedJointRanges.end()) {
                continue;
            }
            normalizedJointRanges.push_back(range);
        }
        options.drivenJointRanges = std::move(normalizedJointRanges);
        options.targetElementId = 0;
        options.targetElementIds.clear();
        options.drivenElementRanges.clear();
        options.drivenInflationRanges.clear();
        options.drivenSupportRanges.clear();
        options.frictionMode = QStringLiteral("disabled");
        options.globalFrictionMu = 0.0;
    } else if (options.driverMode == QStringLiteral("support")) {
        std::vector<DrivenSupportDriveRange> normalizedSupportRanges;
        normalizedSupportRanges.reserve(options.drivenSupportRanges.size());
        for (DrivenSupportDriveRange range : options.drivenSupportRanges) {
            if (range.constraintId <= 0) {
                continue;
            }
            // 位移可以是 0（保持在基准位置不动），只排除 NaN/Inf。
            // 哪些方向真正生效由 run() 按支座的 fixedTranslations 决定。
            if (!range.displacement.allFinite()) {
                range.displacement = gt::math::Vector3::Zero();
            }
            // 同一支座只保留一条驱动：两条驱动会对同一自由度发行两个目标坐标。
            if (std::find_if(normalizedSupportRanges.begin(),
                             normalizedSupportRanges.end(),
                             [&range](const DrivenSupportDriveRange& existing) {
                                 return existing.constraintId == range.constraintId;
                             }) != normalizedSupportRanges.end()) {
                continue;
            }
            normalizedSupportRanges.push_back(range);
        }
        options.drivenSupportRanges = std::move(normalizedSupportRanges);
        options.targetElementId = 0;
        options.targetElementIds.clear();
        options.drivenElementRanges.clear();
        options.drivenInflationRanges.clear();
        options.drivenJointRanges.clear();
        // 位移加载可以考虑连续索摩擦：摩擦求解与支座驱动约束共用同一张分段模型表。
    } else {
        std::vector<DrivenInflationDriveRange> normalizedInflationRanges;
        normalizedInflationRanges.reserve(options.drivenInflationRanges.size());
        for (DrivenInflationDriveRange range : options.drivenInflationRanges) {
            if (range.chamberId <= 0) {
                range.chamberId = range.loadId;
            }
            if (range.chamberId <= 0
                || std::find_if(normalizedInflationRanges.begin(),
                                normalizedInflationRanges.end(),
                                [&range](const DrivenInflationDriveRange& existing) {
                                    return existing.chamberId == range.chamberId;
                                }) != normalizedInflationRanges.end()) {
                continue;
            }
            normalizedInflationRanges.push_back(range);
        }
        options.drivenInflationRanges = std::move(normalizedInflationRanges);
        options.targetElementId = 0;
        options.targetElementIds.clear();
        options.drivenElementRanges.clear();
        options.drivenJointRanges.clear();
        options.drivenSupportRanges.clear();
        options.frictionMode = QStringLiteral("disabled");
        options.globalFrictionMu = 0.0;
    }
    options.solverAlgorithm = gt::analysis::normalizedFormFindingAlgorithm(input.solverAlgorithm);
    options.stepCount = std::max(2, input.stepCount);
    options.maxIterations = std::max(1, input.maxIterations);
    options.autoResidualTolerance = input.autoResidualTolerance;
    options.residualTolerance = input.residualTolerance > 0.0 ? input.residualTolerance : 1.0e-6;
    options.stepTolerance = input.stepTolerance > 0.0 ? input.stepTolerance : options.residualTolerance;
    options.initialLambda = input.initialLambda > 0.0 ? input.initialLambda : 1.0e-3;
    options.lambdaFactor = input.lambdaFactor > 1.0 ? input.lambdaFactor : 10.0;
    options.maxLambda = input.maxLambda > options.initialLambda ? input.maxLambda : 1.0e9;
    options.minLambda = gt::analysis::normalizedLmMinLambda(input.minLambda);
    options.finiteDifferenceStep = input.finiteDifferenceStep > 0.0 ? input.finiteDifferenceStep : 1.0e-8;
    options.frictionMode =
        options.driverMode == QStringLiteral("air") || options.driverMode == QStringLiteral("joint")
            ? QStringLiteral("disabled")
            : gt::analysis::normalizedStaticFrictionMode(input.frictionMode);
    options.globalFrictionMu =
        options.frictionMode == QStringLiteral("enabled") ? std::max(0.0, input.globalFrictionMu) : 0.0;
    std::sort(options.activeLoadGroupIds.begin(), options.activeLoadGroupIds.end());
    options.activeLoadGroupIds.erase(std::remove_if(options.activeLoadGroupIds.begin(),
                                                    options.activeLoadGroupIds.end(),
                                                    [](int groupId) { return groupId <= 0; }),
                                     options.activeLoadGroupIds.end());
    options.activeLoadGroupIds.erase(std::unique(options.activeLoadGroupIds.begin(),
                                                 options.activeLoadGroupIds.end()),
                                     options.activeLoadGroupIds.end());
    return options;
}

bool emitStatus(const DrivenSimulationOptions& options,
                const QString& stage,
                const QString& message,
                int currentStep = 0,
                int totalSteps = 0,
                double targetLength = 0.0,
                double targetDelta = 0.0,
                double residualNorm = std::numeric_limits<double>::quiet_NaN()) {
    if (!options.statusCallback) {
        return false;
    }
    DrivenSimulationStatus payload;
    payload.stage = stage;
    payload.message = message;
    payload.currentStep = currentStep;
    payload.totalSteps = totalSteps;
    payload.targetLength = targetLength;
    payload.targetDelta = targetDelta;
    payload.residualNorm = residualNorm;
    return options.statusCallback(payload);
}

int resolveDrivenElementRow(const SolverTables& tables, int targetElementId) {
    const auto it = std::find(tables.lineElementIds.begin(), tables.lineElementIds.end(), targetElementId);
    if (it == tables.lineElementIds.end()) {
        throw std::runtime_error("Driven element does not exist in the selected form-finding task.");
    }
    const int bodyRowCount = tables.elementTable.rows() - static_cast<int>(tables.lineElementIds.size());
    const int lineIndex = static_cast<int>(std::distance(tables.lineElementIds.begin(), it));
    const int row = bodyRowCount + lineIndex;
    if (row < 0 || row >= tables.elementTable.rows()) {
        throw std::runtime_error(
            QStringLiteral("Driven element row is out of range. target=%1 row=%2 totalRows=%3 lineCount=%4 bodyRows=%5 lineIndex=%6")
                .arg(targetElementId)
                .arg(row)
                .arg(tables.elementTable.rows())
                .arg(static_cast<int>(tables.lineElementIds.size()))
                .arg(bodyRowCount)
                .arg(lineIndex)
                .toLocal8Bit()
                .constData());
    }
    return row;
}

std::vector<int> resolveDrivenElementRows(const SolverTables& tables,
                                          const std::vector<int>& targetElementIds) {
    std::vector<int> rows;
    rows.reserve(targetElementIds.size());
    for (int elementId : targetElementIds) {
        rows.push_back(resolveDrivenElementRow(tables, elementId));
    }
    return rows;
}

void applyDrivenSegmentTargetLengthsToFrictionState(
    const std::vector<DrivenElementDriveRange>& ranges,
    const std::vector<double>& targetLengths,
    const std::vector<DrivenFrictionCableRuntime>& cables,
    DrivenFrictionState* state) {
    if (state == nullptr || ranges.empty() || targetLengths.empty()) {
        return;
    }
    for (std::size_t rangeIdx = 0; rangeIdx < ranges.size(); ++rangeIdx) {
        const DrivenElementDriveRange& range = ranges[rangeIdx];
        if (range.segmentIndex <= 0 || rangeIdx >= targetLengths.size()) {
            continue;
        }
        auto cableIt = std::find_if(cables.begin(),
                                    cables.end(),
                                    [&range](const DrivenFrictionCableRuntime& cable) {
                                        return cable.originalElementId == range.elementId;
                                    });
        if (cableIt == cables.end()) {
            continue;
        }
        const std::size_t cableIdx =
            static_cast<std::size_t>(std::distance(cables.begin(), cableIt));
        const std::size_t segmentIdx = static_cast<std::size_t>(range.segmentIndex - 1);
        if (state->referenceRestLengths.empty()) {
            state->referenceRestLengths = state->segmentRestLengths;
        }
        if (cableIdx >= state->referenceRestLengths.size()
            || segmentIdx >= state->referenceRestLengths[cableIdx].size()) {
            continue;
        }
        // 目标值替换的是参考原长；段的当前原长里还含着已累计的滑移转移，只按参考原长的
        // 变化量平移，不能直接覆盖成目标值。
        double& referenceLength = state->referenceRestLengths[cableIdx][segmentIdx];
        const double referenceChange = targetLengths[rangeIdx] - referenceLength;
        referenceLength = targetLengths[rangeIdx];
        if (cableIdx < state->segmentRestLengths.size()
            && segmentIdx < state->segmentRestLengths[cableIdx].size()) {
            state->segmentRestLengths[cableIdx][segmentIdx] += referenceChange;
        }
    }
}

std::vector<double> buildLengthSequence(double startLength, double endLength, int stepCount) {
    if (!std::isfinite(startLength) || !std::isfinite(endLength)) {
        throw std::runtime_error("Driven simulation requires finite start and end lengths.");
    }
    if (!(startLength > 0.0) || !(endLength > 0.0)) {
        throw std::runtime_error("Driven simulation lengths must be positive.");
    }
    if (stepCount < 2) {
        throw std::runtime_error("Driven simulation step count must be at least 2.");
    }

    std::vector<double> values;
    values.reserve(static_cast<std::size_t>(stepCount));
    if (stepCount == 1) {
        values.push_back(startLength);
        return values;
    }

    for (int idx = 0; idx < stepCount; ++idx) {
        const double alpha = static_cast<double>(idx) / static_cast<double>(stepCount - 1);
        values.push_back(startLength + (endLength - startLength) * alpha);
    }
    return values;
}

std::vector<double> buildDeltaSequence(double startDelta, double endDelta, int stepCount) {
    if (!std::isfinite(startDelta) || !std::isfinite(endDelta)) {
        throw std::runtime_error("Driven simulation requires finite start and end relative length changes.");
    }
    if (stepCount < 2) {
        throw std::runtime_error("Driven simulation step count must be at least 2.");
    }

    std::vector<double> values;
    values.reserve(static_cast<std::size_t>(stepCount));
    for (int idx = 0; idx < stepCount; ++idx) {
        const double alpha = static_cast<double>(idx) / static_cast<double>(stepCount - 1);
        values.push_back(startDelta + (endDelta - startDelta) * alpha);
    }
    return values;
}

std::vector<double> buildDeltaSequence(double startDelta,
                                       double endDelta,
                                       int stepCount,
                                       int startStep,
                                       int endStep) {
    if (!std::isfinite(startDelta) || !std::isfinite(endDelta)) {
        throw std::runtime_error("Driven simulation requires finite start and end relative length changes.");
    }
    if (stepCount < 2) {
        throw std::runtime_error("Driven simulation step count must be at least 2.");
    }

    const int firstStep = std::clamp(startStep <= 0 ? 1 : startStep, 1, stepCount);
    const int lastStep = std::clamp(endStep <= 0 ? stepCount : endStep, firstStep, stepCount);

    std::vector<double> values;
    values.reserve(static_cast<std::size_t>(stepCount));
    for (int idx = 0; idx < stepCount; ++idx) {
        const int currentStep = idx + 1;
        double value = startDelta;
        if (lastStep <= firstStep) {
            value = currentStep < firstStep ? startDelta : endDelta;
        } else if (currentStep <= firstStep) {
            value = startDelta;
        } else if (currentStep >= lastStep) {
            value = endDelta;
        } else {
            const double alpha =
                static_cast<double>(currentStep - firstStep) / static_cast<double>(lastStep - firstStep);
            value = startDelta + (endDelta - startDelta) * alpha;
        }
        values.push_back(value);
    }
    return values;
}

std::vector<int> targetInflationLoadIds(const std::vector<DrivenInflationDriveRange>& ranges) {
    std::vector<int> ids;
    ids.reserve(ranges.size());
    for (const DrivenInflationDriveRange& range : ranges) {
        const int id = range.chamberId > 0 ? range.chamberId : range.loadId;
        if (id > 0
            && std::find(ids.begin(), ids.end(), id) == ids.end()) {
            ids.push_back(id);
        }
    }
    return ids;
}

gt::model::InflationLoad transientInflationLoadForDrivenRange(const DrivenInflationDriveRange& range,
                                                              bool pressureDriven,
                                                              double stepTargetValue,
                                                              int sequenceIndex) {
    gt::model::InflationLoad load;
    load.id = range.chamberId > 0 ? range.chamberId : 1000000 + sequenceIndex;
    load.name = QStringLiteral("空气驱动气室 %1").arg(load.id);
    load.groupId = 0;
    load.targetMembraneElementIds = range.targetMembraneElementIds;
    load.pressureMode = pressureDriven
                            ? gt::model::InflationPressureMode::ConstantPressure
                            : gt::model::InflationPressureMode::SealedGas;
    load.initialGaugePressure = pressureDriven ? stepTargetValue : range.startGaugePressure;
    load.externalPressure = range.externalPressure;
    load.referenceVolume = pressureDriven ? 0.0 : stepTargetValue;
    load.gasTemperature = range.gasTemperature;
    load.volumeRegularization = range.volumeRegularization;
    load.closureMode = range.closureMode;
    load.reverseDirection = range.reverseDirection;
    return load;
}

double baseRestLengthForElement(const gt::model::GuiModel& model, int elementId) {
    const gt::model::Element* element = model.findElement(elementId);
    if (element == nullptr) {
        throw std::runtime_error("Driven element does not exist in the current design model.");
    }
    const double restLength = element->restLength > 0.0
                                  ? element->restLength
                                  : model.lineElementLengthPrecise(*element);
    if (!std::isfinite(restLength) || !(restLength > 0.0)) {
        throw std::runtime_error("Driven element requires a positive reference length.");
    }
    return restLength;
}

double baseRestLengthForDrivenRange(const gt::model::GuiModel& model,
                                    const DrivenElementDriveRange& range) {
    const gt::model::Element* element = model.findElement(range.elementId);
    if (element == nullptr) {
        throw std::runtime_error("Driven element does not exist in the current design model.");
    }
    if (range.segmentIndex > 0
        && range.segmentIndex < static_cast<int>(element->subnodeIds.size())) {
        const std::vector<int> segmentSubnodes{
            element->subnodeIds[static_cast<std::size_t>(range.segmentIndex - 1)],
            element->subnodeIds[static_cast<std::size_t>(range.segmentIndex)]
        };
        const double totalLength = model.sequenceLengthPrecise(element->subnodeIds);
        const double segmentLength = model.sequenceLengthPrecise(segmentSubnodes);
        const double totalRestLength =
            element->restLength > 0.0 ? element->restLength : totalLength;
        const double restLength =
            totalLength > 0.0 ? totalRestLength * segmentLength / totalLength : segmentLength;
        if (!std::isfinite(restLength) || !(restLength > 0.0)) {
            throw std::runtime_error("Driven cable segment requires a positive reference length.");
        }
        return restLength;
    }
    return baseRestLengthForElement(model, range.elementId);
}

FormFindingOptions buildStepOptions(const DrivenSimulationOptions& options,
                                    const Vector& initialGuess) {
    FormFindingOptions stepOptions;
    stepOptions.solverAlgorithm = options.solverAlgorithm;
    stepOptions.considerLoads = !options.activeLoadGroupIds.empty();
    stepOptions.considerSelfWeight = options.considerSelfWeight;
    stepOptions.considerGroundContact = options.considerGroundContact;
    stepOptions.activeLoadGroupIds = options.activeLoadGroupIds;
    stepOptions.maxIterations = options.maxIterations;
    stepOptions.autoResidualTolerance = options.autoResidualTolerance;
    stepOptions.residualTolerance = options.residualTolerance;
    stepOptions.stepTolerance = options.stepTolerance;
    stepOptions.initialLambda = options.initialLambda;
    stepOptions.lambdaFactor = options.lambdaFactor;
    stepOptions.maxLambda = options.maxLambda;
    stepOptions.minLambda = options.minLambda;
    stepOptions.finiteDifferenceStep = options.finiteDifferenceStep;
    stepOptions.membraneHomotopyFactors = options.membraneHomotopyFactors;
    stepOptions.initialGuess = initialGuess;
    return stepOptions;
}

Vector rebaseStateToTables(const FormFindingResult& formResult,
                           const SolverTables& currentTables) {
    const gt::analysis::CasadiEquilibriumSystem system =
        gt::analysis::CasadiEquilibriumSystemBuilder::build(currentTables);

    Vector qPart = system.initialGuess.head(system.dofNumber);
    Vector lambdaPart = Vector::Zero(system.constraintNumber);

    if (formResult.dofNumber > 0 && formResult.solution.size() >= formResult.dofNumber) {
        const Vector oldLambda = formResult.solution.tail(formResult.solution.size() - formResult.dofNumber);
        const int copyCount = std::min<int>(oldLambda.size(), system.constraintNumber);
        if (copyCount > 0) {
            lambdaPart.head(copyCount) = oldLambda.head(copyCount);
        }
    }

    Vector rebased = Vector::Zero(system.unknownNumber);
    if (qPart.size() > 0) {
        rebased.head(system.dofNumber) = qPart;
    }
    if (lambdaPart.size() > 0) {
        rebased.tail(system.constraintNumber) = lambdaPart;
    }
    return rebased;
}

QString formatStepMessage(int stepIndex, int totalSteps, double targetDelta) {
    return QStringLiteral("Driven simulation | Step %1/%2 | delta L %3")
        .arg(stepIndex)
        .arg(totalSteps)
        .arg(targetDelta, 0, 'g', 8);
}

QString formatAirStepMessage(int stepIndex, int totalSteps, double targetDelta) {
    return QStringLiteral("Air driven simulation | Step %1/%2 | ΔV %3")
        .arg(stepIndex)
        .arg(totalSteps)
        .arg(targetDelta, 0, 'g', 8);
}

QString formatAirPressureStepMessage(int stepIndex, int totalSteps, double targetPressurePa) {
    return QStringLiteral("Air pressure driven simulation | Step %1/%2 | Δp %3 kPa")
        .arg(stepIndex)
        .arg(totalSteps)
        .arg(targetPressurePa / 1000.0, 0, 'g', 8);
}

QString formatJointStepMessage(int stepIndex, int totalSteps, double targetValue) {
    return QStringLiteral("Joint driven simulation | Step %1/%2 | target %3")
        .arg(stepIndex)
        .arg(totalSteps)
        .arg(targetValue, 0, 'g', 8);
}

QString formatSupportStepMessage(int stepIndex, int totalSteps, double displacement) {
    return QStringLiteral("Support displacement driven simulation | Step %1/%2 | u %3")
        .arg(stepIndex)
        .arg(totalSteps)
        .arg(displacement, 0, 'g', 8);
}

bool tryElementForceById(const FormFindingResult& result, int elementId, double* valueOut) {
    if (valueOut == nullptr || elementId <= 0) {
        return false;
    }
    if (result.tables.modelElementIds.empty()
        || result.tables.modelElementIds.size() != result.elementForces.size()) {
        return false;
    }
    for (std::size_t idx = 0; idx < result.tables.modelElementIds.size(); ++idx) {
        if (result.tables.modelElementIds[idx] == elementId) {
            *valueOut = result.elementForces[idx];
            return true;
        }
    }
    return false;
}

bool isDrivenContinuousType1Cable(const gt::model::Element& element) {
    return gt::model::isLineElement(element)
           && element.analysisType == 1
           && gt::model::isCableRole(element.role)
           && element.subnodeIds.size() >= 3;
}

double clampUnit(double value) {
    return std::clamp(value, -1.0, 1.0);
}

double fallbackWrapAngle(const std::vector<double>& fallbackAngles,
                         std::size_t contactIdx) {
    if (contactIdx < fallbackAngles.size()
        && std::isfinite(fallbackAngles[contactIdx])) {
        return std::max(0.0, fallbackAngles[contactIdx]);
    }
    return 0.0;
}

double wrapAngleFromTriple(const gt::math::Vector3& previous,
                           const gt::math::Vector3& current,
                           const gt::math::Vector3& next,
                           double fallback) {
    const gt::math::Vector3 inDirection = current - previous;
    const gt::math::Vector3 outDirection = next - current;
    const double inNorm = inDirection.norm();
    const double outNorm = outDirection.norm();
    if (inNorm <= 1.0e-12 || outNorm <= 1.0e-12) {
        return std::max(0.0, fallback);
    }
    return std::acos(clampUnit(inDirection.dot(outDirection) / (inNorm * outNorm)));
}

std::vector<double> wrapAnglesFromModel(const gt::model::GuiModel& model,
                                        const std::vector<int>& subnodeIds,
                                        const std::vector<double>& fallbackAngles = {}) {
    std::vector<double> angles;
    if (subnodeIds.size() < 3) {
        return angles;
    }
    angles.reserve(subnodeIds.size() - 2);
    for (std::size_t idx = 1; idx + 1 < subnodeIds.size(); ++idx) {
        const gt::model::Subnode* previous = model.findSubnode(subnodeIds[idx - 1]);
        const gt::model::Subnode* current = model.findSubnode(subnodeIds[idx]);
        const gt::model::Subnode* next = model.findSubnode(subnodeIds[idx + 1]);
        const double fallback = fallbackWrapAngle(fallbackAngles, idx - 1);
        if (previous == nullptr || current == nullptr || next == nullptr) {
            angles.push_back(fallback);
            continue;
        }
        angles.push_back(wrapAngleFromTriple(previous->preciseLocalCoord,
                                             current->preciseLocalCoord,
                                             next->preciseLocalCoord,
                                             fallback));
    }
    return angles;
}

std::vector<double> wrapAnglesFromSolvedCoords(
    const std::vector<int>& subnodeIds,
    const std::unordered_map<int, gt::math::Vector3>& coords,
    const std::vector<double>& fallbackAngles) {
    std::vector<double> angles;
    if (subnodeIds.size() < 3) {
        return angles;
    }
    angles.reserve(subnodeIds.size() - 2);
    for (std::size_t idx = 1; idx + 1 < subnodeIds.size(); ++idx) {
        const auto previousIt = coords.find(subnodeIds[idx - 1]);
        const auto currentIt = coords.find(subnodeIds[idx]);
        const auto nextIt = coords.find(subnodeIds[idx + 1]);
        const double fallback = fallbackWrapAngle(fallbackAngles, idx - 1);
        if (previousIt == coords.end() || currentIt == coords.end() || nextIt == coords.end()) {
            angles.push_back(fallback);
            continue;
        }
        angles.push_back(wrapAngleFromTriple(previousIt->second,
                                             currentIt->second,
                                             nextIt->second,
                                             fallback));
    }
    return angles;
}

double sequenceLengthFromSolvedCoords(const std::unordered_map<int, gt::math::Vector3>& coords,
                                      const std::vector<int>& subnodeIds) {
    if (subnodeIds.size() < 2) {
        return 0.0;
    }
    double length = 0.0;
    for (std::size_t idx = 1; idx < subnodeIds.size(); ++idx) {
        const auto aIt = coords.find(subnodeIds[idx - 1]);
        const auto bIt = coords.find(subnodeIds[idx]);
        if (aIt == coords.end() || bIt == coords.end()) {
            continue;
        }
        length += (bIt->second - aIt->second).norm();
    }
    return length;
}

gt::math::Matrix3 rotationMatrix(double ax, double ay, double az) {
    const double cx = std::cos(ax);
    const double sx = std::sin(ax);
    const double cy = std::cos(ay);
    const double sy = std::sin(ay);
    const double cz = std::cos(az);
    const double sz = std::sin(az);

    gt::math::Matrix3 A1;
    A1 << 1.0, 0.0, 0.0,
          0.0, cx, -sx,
          0.0, sx, cx;
    gt::math::Matrix3 A2;
    A2 << cy, 0.0, sy,
          0.0, 1.0, 0.0,
          -sy, 0.0, cy;
    gt::math::Matrix3 A3;
    A3 << cz, -sz, 0.0,
          sz, cz, 0.0,
          0.0, 0.0, 1.0;
    return A1 * A2 * A3;
}

gt::math::Vector3 meanPointLocal(const std::vector<gt::math::Vector3>& coords) {
    if (coords.empty()) {
        return gt::math::Vector3::Zero();
    }
    gt::math::Vector3 mean = gt::math::Vector3::Zero();
    for (const auto& coord : coords) {
        mean += coord;
    }
    return mean / static_cast<double>(coords.size());
}

gt::math::Vector3 axisUnit(const std::vector<gt::math::Vector3>& coords) {
    if (coords.size() < 2) {
        return gt::math::Vector3(1.0, 0.0, 0.0);
    }
    const gt::math::Vector3 axis = coords.back() - coords.front();
    if (axis.squaredNorm() <= 1.0e-12) {
        return gt::math::Vector3(1.0, 0.0, 0.0);
    }
    return axis.normalized();
}

std::unordered_map<int, gt::math::Vector3> reconstructSolvedSubnodeCoordsLocal(
    const SolverTables& tables,
    const Vector& q,
    const gt::math::Matrix& activeCoords) {
    std::unordered_map<int, gt::math::Vector3> coords;
    for (int row = 0;
         row < activeCoords.rows() && row < static_cast<int>(tables.solverNodeToSubnodeId.size());
         ++row) {
        coords[tables.solverNodeToSubnodeId[static_cast<std::size_t>(row)]] =
            gt::math::Vector3(activeCoords(row, 0), activeCoords(row, 1), activeCoords(row, 2));
    }

    for (const gt::analysis::BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0 || record.ownedSubnodeIds.empty()) {
            continue;
        }
        if (record.solverType == 3) {
            const gt::math::Vector3 center = meanPointLocal(record.initialActiveCoords);
            const gt::math::Vector3 translation(q(record.baseIndex + 0),
                                                q(record.baseIndex + 1),
                                                q(record.baseIndex + 2));
            const gt::math::Matrix3 rotation = rotationMatrix(q(record.baseIndex + 3),
                                                              q(record.baseIndex + 4),
                                                              q(record.baseIndex + 5));
            for (std::size_t idx = 0; idx < record.ownedSubnodeIds.size(); ++idx) {
                const gt::math::Vector3 local = record.initialOwnedCoords[idx] - center;
                coords[record.ownedSubnodeIds[idx]] = translation + rotation * local;
            }
        } else if (record.solverType == 2) {
            const gt::math::Vector3 center = meanPointLocal(record.initialActiveCoords);
            const gt::math::Vector3 axis = axisUnit(record.initialActiveCoords);
            const gt::math::Vector3 translation(q(record.baseIndex + 0),
                                                q(record.baseIndex + 1),
                                                q(record.baseIndex + 2));
            const gt::math::Vector3 direction(std::sin(q(record.baseIndex + 4)),
                                              -std::cos(q(record.baseIndex + 4)) * std::sin(q(record.baseIndex + 3)),
                                              std::cos(q(record.baseIndex + 4)) * std::cos(q(record.baseIndex + 3)));
            for (std::size_t idx = 0; idx < record.ownedSubnodeIds.size(); ++idx) {
                const double scalarCoord = (record.initialOwnedCoords[idx] - center).dot(axis);
                coords[record.ownedSubnodeIds[idx]] = translation + scalarCoord * direction;
            }
        } else if (record.solverType == 4 || record.solverType == 6) {
            // Solved as its one solved point: the other subnodes keep their offsets from it.
            const gt::math::Vector3 point(q(record.baseIndex + 0),
                                          q(record.baseIndex + 1),
                                          q(record.baseIndex + 2));
            const gt::math::Vector3 anchor = meanPointLocal(record.initialActiveCoords);
            for (std::size_t idx = 0; idx < record.ownedSubnodeIds.size(); ++idx) {
                coords[record.ownedSubnodeIds[idx]] =
                    idx < record.initialOwnedCoords.size() ? point + (record.initialOwnedCoords[idx] - anchor) : point;
            }
        }
    }
    return coords;
}

std::vector<int> getNodeSequenceLocal(const gt::math::Matrix& elementTable, int row) {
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

std::vector<double> computeElementForcesLocal(
    const SolverTables& tables,
    const std::unordered_map<int, gt::math::Vector3>& solvedSubnodeCoords) {
    std::vector<double> forces(tables.modelElementIds.size(), 0.0);
    std::unordered_map<int, int> elementIndexById;
    elementIndexById.reserve(tables.modelElementIds.size());
    for (int idx = 0; idx < static_cast<int>(tables.modelElementIds.size()); ++idx) {
        elementIndexById[tables.modelElementIds[static_cast<std::size_t>(idx)]] = idx;
    }

    const int lineStartRow =
        tables.elementTable.rows() - static_cast<int>(tables.lineElementIds.size());
    for (int lineIdx = 0; lineIdx < static_cast<int>(tables.lineElementIds.size()); ++lineIdx) {
        const int row = lineStartRow + lineIdx;
        if (row < 0 || row >= tables.elementTable.rows()) {
            continue;
        }
        const int elementId = tables.lineElementIds[static_cast<std::size_t>(lineIdx)];
        const auto indexIt = elementIndexById.find(elementId);
        if (indexIt == elementIndexById.end()) {
            continue;
        }
        const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
        const std::vector<int> solverSequence = getNodeSequenceLocal(tables.elementTable, row);
        std::vector<int> subnodeSequence;
        subnodeSequence.reserve(solverSequence.size());
        for (int solverNodeId : solverSequence) {
            if (solverNodeId > 0
                && solverNodeId <= static_cast<int>(tables.solverNodeToSubnodeId.size())) {
                subnodeSequence.push_back(
                    tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverNodeId - 1)]);
            }
        }
        if (subnodeSequence.size() < 2) {
            continue;
        }
        const double axialRigidity = tables.elementTable(row, 2);
        const double forceValue = tables.elementTable(row, 3);
        const double restLength = tables.elementTable(row, 4);
        const double currentLength = sequenceLengthFromSolvedCoords(solvedSubnodeCoords, subnodeSequence);
        double force = 0.0;
        if(auto it=tables.axialSprings.constFind(lineIdx);it!=tables.axialSprings.cend()) {
            auto s=it.value();s["freeLength"]=restLength;
            force=gt::model::springForce(s,currentLength);
        } else if (elemType == 0) {
            force = forceValue;
        } else if (elemType == 1 && restLength > 0.0) {
            force = axialRigidity / restLength * (currentLength - restLength);
        }
        forces[static_cast<std::size_t>(indexIt->second)] = force;
    }
    return forces;
}

std::vector<double> computeBeamElementForcesLocal(
    const SolverTables& tables,
    const std::unordered_map<int, gt::math::Vector3>& solvedSubnodeCoords) {
    std::vector<double> forces;
    forces.reserve(tables.beamElementRecords.size());
    for (const auto& beamElement : tables.beamElementRecords) {
        const int startSubnodeId =
            beamElement.startSolverNodeId > 0
                && beamElement.startSolverNodeId <= static_cast<int>(tables.solverNodeToSubnodeId.size())
                ? tables.solverNodeToSubnodeId[static_cast<std::size_t>(beamElement.startSolverNodeId - 1)]
                : 0;
        const int endSubnodeId =
            beamElement.endSolverNodeId > 0
                && beamElement.endSolverNodeId <= static_cast<int>(tables.solverNodeToSubnodeId.size())
                ? tables.solverNodeToSubnodeId[static_cast<std::size_t>(beamElement.endSolverNodeId - 1)]
                : 0;
        const auto startIt = solvedSubnodeCoords.find(startSubnodeId);
        const auto endIt = solvedSubnodeCoords.find(endSubnodeId);
        if (startIt == solvedSubnodeCoords.end() || endIt == solvedSubnodeCoords.end()) {
            forces.push_back(0.0);
            continue;
        }
        const double referenceLength = beamAxialRestLength(beamElement);
        const double currentLength = (endIt->second - startIt->second).norm();
        if (!(referenceLength > 1.0e-12)
            || !(beamElement.axialRigidity > 0.0)
            || !std::isfinite(currentLength)) {
            forces.push_back(0.0);
            continue;
        }
        forces.push_back(beamElement.axialRigidity / referenceLength * (currentLength - referenceLength));
    }
    return forces;
}

bool buildSegmentedFrictionModel(const gt::model::GuiModel& baselineModel,
                                 gt::model::GuiModel* segmentedModel,
                                 std::vector<DrivenFrictionCableRuntime>* cablesOut,
                                 QString* errorMessage) {
    if (segmentedModel == nullptr || cablesOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Invalid driven friction model output.");
        }
        return false;
    }

    *segmentedModel = baselineModel;
    cablesOut->clear();

    std::vector<int> originalIdsToRemove;
    for (const auto& element : baselineModel.elements()) {
        if (!isDrivenContinuousType1Cable(element)) {
            continue;
        }

        DrivenFrictionCableRuntime cable;
        cable.originalElementId = element.id;
        cable.originalName = element.name;
        cable.subnodeIds = element.subnodeIds;
        for (std::size_t i = 1; i + 1 < element.subnodeIds.size(); ++i)
            cable.frictionScales.push_back(realJointFrictionScale(baselineModel, element.subnodeIds[i]));
        cable.wrapAngles = wrapAnglesFromModel(baselineModel, element.subnodeIds);
        cable.totalRestLength =
            element.restLength > 0.0 ? element.restLength : baselineModel.sequenceLengthPrecise(element.subnodeIds);
        cable.axialRigidity = element.stiffness;
        cable.density = element.density;
        cable.elasticModulus = element.elasticModulus;
        cable.area = element.area;

        std::vector<double> initialSegmentLengths;
        initialSegmentLengths.reserve(element.subnodeIds.size() - 1);
        for (std::size_t idx = 1; idx < element.subnodeIds.size(); ++idx) {
            initialSegmentLengths.push_back(
                baselineModel.sequenceLengthPrecise(
                    std::vector<int>{element.subnodeIds[idx - 1], element.subnodeIds[idx]}));
        }
        const double totalInitialLength =
            std::accumulate(initialSegmentLengths.begin(), initialSegmentLengths.end(), 0.0);

        for (std::size_t idx = 1; idx < element.subnodeIds.size(); ++idx) {
            const double segmentLength = initialSegmentLengths[idx - 1];
            const double restLength =
                totalInitialLength > 0.0
                    ? cable.totalRestLength * segmentLength / totalInitialLength
                    : segmentLength;
            const int segmentId =
                segmentedModel->addElement(QStringLiteral("%1_seg_%2")
                                               .arg(element.name.isEmpty() ? QString::number(element.id) : element.name)
                                               .arg(static_cast<int>(idx)),
                                           std::vector<int>{element.subnodeIds[idx - 1], element.subnodeIds[idx]},
                                           1,
                                           QStringLiteral("Cable"),
                                           element.stiffness,
                                           restLength,
                                           0.0,
                                           element.rhoOverE);
            if (segmentId <= 0) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("Failed to create driven segmented friction cable.");
                }
                return false;
            }
            segmentedModel->updateElementMaterial(segmentId,
                                                  element.elasticModulus,
                                                  element.area,
                                                  element.density);
            cable.segmentElementIds.push_back(segmentId);
            cable.referenceRestLengths.push_back(restLength);
        }

        originalIdsToRemove.push_back(element.id);
        cablesOut->push_back(std::move(cable));
    }

    for (int elementId : originalIdsToRemove) {
        segmentedModel->removeElement(elementId);
    }

    return true;
}

DrivenFrictionState makeInitialDrivenFrictionState(
    const gt::model::GuiModel& baselineModel,
    const std::vector<DrivenFrictionCableRuntime>& cables) {
    DrivenFrictionState state;
    state.referenceRestLengths.reserve(cables.size());
    state.segmentRestLengths.reserve(cables.size());
    state.contactStates.reserve(cables.size());
    for (const auto& cable : cables) {
        std::vector<double> lengths;
        lengths.reserve(cable.segmentElementIds.size());
        const double totalInitialLength = baselineModel.sequenceLengthPrecise(cable.subnodeIds);
        for (std::size_t idx = 1; idx < cable.subnodeIds.size(); ++idx) {
            const double segmentLength =
                baselineModel.sequenceLengthPrecise(
                    std::vector<int>{cable.subnodeIds[idx - 1], cable.subnodeIds[idx]});
            const double restLength =
                totalInitialLength > 0.0
                    ? cable.totalRestLength * segmentLength / totalInitialLength
                    : segmentLength;
            lengths.push_back(restLength);
        }
        state.referenceRestLengths.push_back(lengths);
        state.segmentRestLengths.push_back(std::move(lengths));
        state.contactStates.push_back(
            std::vector<DrivenFrictionContactState>(cable.wrapAngles.size(), DrivenFrictionContactState::Stick));
        state.contactSlips.push_back(std::vector<double>(cable.wrapAngles.size(), 0.0));
        state.currentWrapAngles.push_back(cable.wrapAngles);
    }
    return state;
}

gt::analysis::FrictionalCasadiEquilibriumOptions makeDrivenFrictionalBuilderOptions(
    const std::vector<DrivenFrictionCableRuntime>& cables,
    const DrivenFrictionState& state,
    double globalMu) {
    gt::analysis::FrictionalCasadiEquilibriumOptions builderOptions;
    builderOptions.cables.reserve(cables.size());
    for (std::size_t cableIdx = 0; cableIdx < cables.size(); ++cableIdx) {
        const auto& cable = cables[cableIdx];
        gt::analysis::FrictionalCableDefinition definition;
        definition.originalElementId = cable.originalElementId;
        definition.segmentElementIds = cable.segmentElementIds;
        definition.subnodeIds = cable.subnodeIds;
        // Driven simulation may prescribe one segment's current reference length
        // at each step. Use the step state here so that the target length enters
        // the augmented friction equations instead of being reset to the cable's
        // original segmentation lengths.
        if (cableIdx < state.referenceRestLengths.size()
            && state.referenceRestLengths[cableIdx].size() == cable.segmentElementIds.size()) {
            definition.referenceRestLengths = state.referenceRestLengths[cableIdx];
        } else if (!cable.referenceRestLengths.empty()) {
            definition.referenceRestLengths = cable.referenceRestLengths;
        } else if (cableIdx < state.segmentRestLengths.size()) {
            definition.referenceRestLengths = state.segmentRestLengths[cableIdx];
        }
        definition.axialRigidity = cable.axialRigidity;
        definition.mu = std::max(0.0, globalMu);
        const auto& states = state.contactStates[cableIdx];
        const auto& slips =
            cableIdx < state.contactSlips.size()
                ? state.contactSlips[cableIdx]
                : std::vector<double>{};
        const auto& wrapAngles =
            cableIdx < state.currentWrapAngles.size()
                ? state.currentWrapAngles[cableIdx]
                : cable.wrapAngles;
        definition.contacts.reserve(states.size());
        for (std::size_t contactIdx = 0; contactIdx < states.size(); ++contactIdx) {
            gt::analysis::FrictionalCableContactDefinition contact;
            contact.state = static_cast<int>(states[contactIdx]);
            contact.slip = contactIdx < slips.size() ? slips[contactIdx] : 0.0;
            contact.wrapAngle = fallbackWrapAngle(wrapAngles, contactIdx) * cable.frictionScales[contactIdx];
            definition.contacts.push_back(contact);
        }
        builderOptions.cables.push_back(std::move(definition));
    }
    return builderOptions;
}

bool applyRestLengthsToModel(gt::model::GuiModel* model,
                             const std::vector<DrivenFrictionCableRuntime>& cables,
                             const std::vector<std::vector<double>>& restLengths) {
    if (model == nullptr || restLengths.size() != cables.size()) {
        return false;
    }
    for (std::size_t cableIdx = 0; cableIdx < cables.size(); ++cableIdx) {
        const auto& cable = cables[cableIdx];
        if (restLengths[cableIdx].size() != cable.segmentElementIds.size()) {
            return false;
        }
        for (std::size_t segIdx = 0; segIdx < cable.segmentElementIds.size(); ++segIdx) {
            const gt::model::Element* segment = model->findElement(cable.segmentElementIds[segIdx]);
            if (segment == nullptr) {
                return false;
            }
            if (!model->updateElement(segment->id,
                                      segment->analysisType,
                                      segment->role,
                                      segment->stiffness,
                                      restLengths[cableIdx][segIdx],
                                      segment->forceValue,
                                      segment->rhoOverE)) {
                return false;
            }
        }
    }
    return true;
}

std::vector<std::vector<double>> collectSegmentLengths(
    const FormFindingResult& segmentedResult,
    const std::vector<DrivenFrictionCableRuntime>& cables) {
    std::vector<std::vector<double>> allLengths;
    allLengths.reserve(cables.size());
    for (const auto& cable : cables) {
        std::vector<double> cableLengths;
        cableLengths.reserve(cable.segmentElementIds.size());
        for (std::size_t segIdx = 0; segIdx < cable.segmentElementIds.size(); ++segIdx) {
            cableLengths.push_back(
                sequenceLengthFromSolvedCoords(segmentedResult.solvedSubnodeCoords,
                                               std::vector<int>{cable.subnodeIds[segIdx], cable.subnodeIds[segIdx + 1]}));
        }
        allLengths.push_back(std::move(cableLengths));
    }
    return allLengths;
}

void updateSegmentForcesFromRestLengths(const std::vector<DrivenFrictionCableRuntime>& cables,
                                        const std::vector<std::vector<double>>& segmentLengths,
                                        const std::vector<std::vector<double>>& restLengths,
                                        std::vector<std::vector<double>>* segmentForcesOut) {
    if (segmentForcesOut == nullptr) {
        return;
    }
    segmentForcesOut->clear();
    segmentForcesOut->reserve(cables.size());
    for (std::size_t cableIdx = 0; cableIdx < cables.size(); ++cableIdx) {
        std::vector<double> forces;
        const auto& cable = cables[cableIdx];
        forces.reserve(cable.segmentElementIds.size());
        for (std::size_t segIdx = 0; segIdx < cable.segmentElementIds.size(); ++segIdx) {
            const double restLength =
                cableIdx < restLengths.size() && segIdx < restLengths[cableIdx].size()
                    ? restLengths[cableIdx][segIdx]
                    : 0.0;
            const double currentLength =
                cableIdx < segmentLengths.size() && segIdx < segmentLengths[cableIdx].size()
                    ? segmentLengths[cableIdx][segIdx]
                    : 0.0;
            forces.push_back(restLength > 0.0
                                 ? cable.axialRigidity / restLength * (currentLength - restLength)
                                 : 0.0);
        }
        segmentForcesOut->push_back(std::move(forces));
    }
}

FormFindingResult makeOriginalPreviewResultFromSegmentedResult(
    const FormFindingResult& segmentedResult,
    const gt::model::GuiModel& originalModel,
    const std::vector<DrivenFrictionCableRuntime>& cables,
    const std::vector<std::vector<double>>& segmentForces) {
    FormFindingResult previewResult = segmentedResult;
    previewResult.tables.modelElementIds.clear();
    previewResult.elementForces.clear();
    previewResult.elementSegmentForces.clear();

    std::unordered_map<int, double> segmentedForcesByElementId;
    const std::size_t pairCount =
        std::min(segmentedResult.tables.modelElementIds.size(), segmentedResult.elementForces.size());
    segmentedForcesByElementId.reserve(pairCount);
    for (std::size_t idx = 0; idx < pairCount; ++idx) {
        segmentedForcesByElementId[segmentedResult.tables.modelElementIds[idx]] =
            segmentedResult.elementForces[idx];
    }

    for (const auto& element : originalModel.elements()) {
        previewResult.tables.modelElementIds.push_back(element.id);
        if (!isDrivenContinuousType1Cable(element)) {
            const auto forceIt = segmentedForcesByElementId.find(element.id);
            previewResult.elementForces.push_back(
                forceIt != segmentedForcesByElementId.end() ? forceIt->second : 0.0);
            continue;
        }
        const auto cableIt =
            std::find_if(cables.begin(), cables.end(), [&element](const DrivenFrictionCableRuntime& cable) {
                return cable.originalElementId == element.id;
            });
        if (cableIt == cables.end() || cableIt->segmentElementIds.empty()) {
            previewResult.elementForces.push_back(0.0);
            continue;
        }
        const std::size_t cableIdx = static_cast<std::size_t>(std::distance(cables.begin(), cableIt));
        if (cableIdx >= segmentForces.size()) {
            previewResult.elementForces.push_back(0.0);
            continue;
        }
        previewResult.elementSegmentForces[element.id] = segmentForces[cableIdx];
        double sumForce = 0.0;
        int count = 0;
        for (double force : segmentForces[cableIdx]) {
            sumForce += force;
            ++count;
        }
        previewResult.elementForces.push_back(count > 0 ? sumForce / static_cast<double>(count) : 0.0);
    }

    return previewResult;
}

double medianOfPositiveValues(std::vector<double>* values) {
    if (values == nullptr || values->empty()) {
        return 0.0;
    }
    const std::size_t middle = values->size() / 2;
    std::nth_element(values->begin(),
                     values->begin() + static_cast<std::ptrdiff_t>(middle),
                     values->end());
    double median = (*values)[middle];
    if (values->size() % 2 == 0 && middle > 0) {
        std::nth_element(values->begin(),
                         values->begin() + static_cast<std::ptrdiff_t>(middle - 1),
                         values->begin() + static_cast<std::ptrdiff_t>(middle));
        median = 0.5 * (median + (*values)[middle - 1]);
    }
    return median;
}

double frictionConstraintResidualScale(const gt::analysis::CasadiEquilibriumSystem& system,
                                       const Vector& initialGuess,
                                       int ordinaryConstraintCount) {
    const int dofCount = system.dofNumber;
    const int constraintCount = std::max(0, std::min(ordinaryConstraintCount, system.constraintNumber));
    if (dofCount <= 0
        || constraintCount <= 0
        || initialGuess.size() != system.unknownNumber
        || !system.sparseJacobianFunction) {
        return 1.0;
    }

    const gt::math::SparseMatrix jacobian = system.sparseJacobianFunction(initialGuess);
    if (jacobian.rows() != system.unknownNumber || jacobian.cols() != system.unknownNumber) {
        return 1.0;
    }

    std::vector<double> rowSquaredNorms(static_cast<std::size_t>(system.unknownNumber), 0.0);
    for (int outer = 0; outer < jacobian.outerSize(); ++outer) {
        for (gt::math::SparseMatrix::InnerIterator it(jacobian, outer); it; ++it) {
            const int row = static_cast<int>(it.row());
            if (row >= 0 && row < system.unknownNumber) {
                rowSquaredNorms[static_cast<std::size_t>(row)] += it.value() * it.value();
            }
        }
    }

    std::vector<double> structuralRowNorms;
    structuralRowNorms.reserve(static_cast<std::size_t>(dofCount));
    std::vector<double> constraintRowNorms;
    constraintRowNorms.reserve(static_cast<std::size_t>(constraintCount));
    for (int row = 0; row < dofCount; ++row) {
        const double norm = std::sqrt(rowSquaredNorms[static_cast<std::size_t>(row)]);
        if (std::isfinite(norm) && norm > 0.0) {
            structuralRowNorms.push_back(norm);
        }
    }
    for (int row = dofCount; row < dofCount + constraintCount; ++row) {
        const double norm = std::sqrt(rowSquaredNorms[static_cast<std::size_t>(row)]);
        if (std::isfinite(norm) && norm > 0.0) {
            constraintRowNorms.push_back(norm);
        }
    }

    const double structuralMedian = medianOfPositiveValues(&structuralRowNorms);
    const double constraintMedian = medianOfPositiveValues(&constraintRowNorms);
    if (!(structuralMedian > 0.0) || !(constraintMedian > 0.0)) {
        return 1.0;
    }
    return std::clamp(structuralMedian / constraintMedian, 1.0, 1.0e12);
}

void applyDrivenFrictionContactChanges(DrivenFrictionState* state,
                                       const std::vector<std::pair<int, int>>& contacts,
                                       const std::vector<double>& ratios) {
    if (state == nullptr) {
        return;
    }
    for (std::size_t changeIdx = 0; changeIdx < contacts.size(); ++changeIdx) {
        const auto [cableIdxRaw, contactIdxRaw] = contacts[changeIdx];
        if (cableIdxRaw < 0 || contactIdxRaw < 0) {
            continue;
        }
        const std::size_t cableIdx = static_cast<std::size_t>(cableIdxRaw);
        const std::size_t contactIdx = static_cast<std::size_t>(contactIdxRaw);
        if (cableIdx >= state->contactStates.size()
            || contactIdx >= state->contactStates[cableIdx].size()) {
            continue;
        }
        const double ratioValue = changeIdx < ratios.size() ? ratios[changeIdx] : 0.0;
        state->contactStates[cableIdx][contactIdx] =
            ratioValue > 0.0 ? DrivenFrictionContactState::SlipForward
                              : DrivenFrictionContactState::SlipBackward;
    }
}

std::vector<std::vector<double>> wrapAnglesForCablesFromSolvedCoords(
    const std::vector<DrivenFrictionCableRuntime>& cables,
    const std::unordered_map<int, gt::math::Vector3>& coords,
    const DrivenFrictionState& fallbackState) {
    std::vector<std::vector<double>> angles;
    angles.reserve(cables.size());
    for (std::size_t cableIdx = 0; cableIdx < cables.size(); ++cableIdx) {
        const auto& fallback =
            cableIdx < fallbackState.currentWrapAngles.size()
                ? fallbackState.currentWrapAngles[cableIdx]
                : cables[cableIdx].wrapAngles;
        angles.push_back(wrapAnglesFromSolvedCoords(cables[cableIdx].subnodeIds, coords, fallback));
    }
    return angles;
}

DrivenFrictionSolveResult solveDrivenFrictionStep(
    const DrivenSimulationOptions& options,
    const gt::model::GuiModel& originalStepModel,
    const gt::model::GuiModel& segmentedStepModel,
    const std::vector<DrivenFrictionCableRuntime>& cables,
    const DrivenFrictionState& startState,
    const std::vector<gt::analysis::TransientSupportDriveConstraint>& supportDriveConstraints,
    const QString& stepMessage,
    int stepIndex,
    int totalSteps,
    double targetLength,
    double targetDelta) {
    DrivenFrictionSolveResult solve;
    DrivenFrictionState state = startState;

    const gt::analysis::FrictionalCasadiEquilibriumOptions frictionalOptions =
        makeDrivenFrictionalBuilderOptions(cables, state, options.globalFrictionMu);
    const int slipUnknownCount =
        gt::analysis::FrictionalCasadiEquilibriumSystemBuilder::slipUnknownCount(frictionalOptions);

    gt::analysis::FormFindingOptions tableOptions;
    tableOptions.considerLoads = !options.activeLoadGroupIds.empty();
    tableOptions.considerSelfWeight = options.considerSelfWeight;
    tableOptions.considerGroundContact = options.considerGroundContact;
    tableOptions.activeLoadGroupIds = options.activeLoadGroupIds;
    // 分段模型只替换了连续索单元，支座约束与子节点 ID 原样保留，
    // 所以位移加载的 (constraintId, dof) 目标坐标可以直接作用在分段表上。
    tableOptions.transientSupportDriveConstraints = supportDriveConstraints;
    const SolverTables tables = gt::analysis::FormFindingModelBuilder::build(segmentedStepModel, tableOptions);
    const gt::analysis::CasadiEquilibriumSystem system =
        gt::analysis::FrictionalCasadiEquilibriumSystemBuilder::build(tables, frictionalOptions);

    FormFindingOptions solveOptions =
        gt::analysis::FormFindingService::withAdaptiveResidualTolerance(buildStepOptions(options, Vector()),
                                                                        tables);
    solveOptions.dofCountHint = system.dofNumber;
    const int ordinaryConstraintCount = std::max(0, system.constraintNumber - slipUnknownCount);
    solveOptions.iterationCallback =
        [&options, &stepMessage, stepIndex, totalSteps, targetLength, targetDelta](
            const gt::analysis::FormFindingIteration& iteration) {
            if (!options.iterationCallback) {
                return false;
            }
            DrivenSimulationStatus status;
            status.stage = QStringLiteral("driven_friction_iteration");
            status.message = stepMessage;
            status.currentStep = stepIndex;
            status.totalSteps = totalSteps;
            status.targetLength = targetLength;
            status.targetDelta = targetDelta;
            status.residualNorm = iteration.residualNorm;
            return options.iterationCallback(status, iteration);
        };

    Vector initialGuess = system.initialGuess;
    if (state.lastSolution.size() == system.unknownNumber) {
        initialGuess = state.lastSolution;
    } else if (state.lastSolution.size() > 0
               && state.lastSolution.size() <= system.unknownNumber
               && state.lastSolution.size() >= system.dofNumber) {
        initialGuess.head(state.lastSolution.size()) = state.lastSolution;
    }

    const double constraintScale =
        frictionConstraintResidualScale(system, initialGuess, ordinaryConstraintCount);
    const auto scaledResidualFunction =
        [residualFunction = system.residualFunction,
         dofCount = system.dofNumber,
         constraintCount = ordinaryConstraintCount,
         constraintScale](const Vector& x) {
            Vector residual = residualFunction(x);
            if (constraintScale != 1.0
                && constraintCount > 0
                && dofCount >= 0
                && dofCount + constraintCount <= residual.size()) {
                residual.segment(dofCount, constraintCount) *= constraintScale;
            }
            return residual;
        };
    const auto scaledJacobianFunction =
        [jacobianFunction = system.jacobianFunction,
         dofCount = system.dofNumber,
         constraintCount = ordinaryConstraintCount,
         constraintScale](const Vector& x) {
            gt::math::Matrix jacobian = jacobianFunction(x);
            if (constraintScale != 1.0
                && constraintCount > 0
                && dofCount >= 0
                && dofCount + constraintCount <= jacobian.rows()) {
                jacobian.block(dofCount, 0, constraintCount, jacobian.cols()) *= constraintScale;
            }
            return jacobian;
        };
    const auto scaledSparseJacobianFunction =
        [sparseJacobianFunction = system.sparseJacobianFunction,
         dofCount = system.dofNumber,
         constraintCount = ordinaryConstraintCount,
         constraintScale](const Vector& x) {
            gt::math::SparseMatrix jacobian = sparseJacobianFunction(x);
            if (constraintScale == 1.0
                || constraintCount <= 0
                || dofCount < 0
                || dofCount + constraintCount > jacobian.rows()) {
                return jacobian;
            }
            for (int outer = 0; outer < jacobian.outerSize(); ++outer) {
                for (gt::math::SparseMatrix::InnerIterator it(jacobian, outer); it; ++it) {
                    const int row = static_cast<int>(it.row());
                    if (row >= dofCount && row < dofCount + constraintCount) {
                        it.valueRef() *= constraintScale;
                    }
                }
            }
            jacobian.makeCompressed();
            return jacobian;
        };

    const gt::analysis::LevenbergMarquardtResult lmResult =
        gt::analysis::LevenbergMarquardtSolver::solve(scaledResidualFunction,
                                                      scaledJacobianFunction,
                                                      initialGuess,
                                                      solveOptions,
                                                      scaledSparseJacobianFunction);

    FormFindingResult segmentedResult;
    segmentedResult.tables = tables;
    segmentedResult.solution = lmResult.x;
    segmentedResult.residual = system.residualFunction(lmResult.x);
    if (lmResult.residual.size() > 0) {
        segmentedResult.convergenceResidualNorm = gt::analysis::residualRmsNorm(lmResult.residual);
    }
    segmentedResult.exitFlag = lmResult.exitFlag;
    segmentedResult.output = lmResult.output;
    segmentedResult.dofNumber = system.dofNumber;
    segmentedResult.constraintNumber = system.constraintNumber;
    segmentedResult.unknownNumber = system.unknownNumber;
    segmentedResult.derivativeBackend = system.derivativeBackend;
    segmentedResult.initialGuessSource = state.lastSolution.size() == system.unknownNumber
                                             ? QStringLiteral("driven_friction_previous_solution")
                                             : QStringLiteral("driven_friction_augmented_default");
    auto buildPreviewFromAttempt = [&]() {
        solve.previewResult = segmentedResult;
        solve.previewModel = originalStepModel;
        if (lmResult.x.size() < system.dofNumber) {
            return;
        }

        const Vector qAttempt = lmResult.x.head(system.dofNumber);
        const gt::math::Matrix activeCoords = system.coordinateFunction(qAttempt);
        if (activeCoords.cols() != 3) {
            return;
        }

        FormFindingResult attemptResult = segmentedResult;
        gt::model::GuiModel attemptedSegmentedModel = segmentedStepModel;
        if (applyRestLengthsToModel(&attemptedSegmentedModel, cables, state.segmentRestLengths)) {
            gt::analysis::FormFindingOptions rebuiltTableOptions = tableOptions;
            attemptResult.tables = gt::analysis::FormFindingModelBuilder::build(attemptedSegmentedModel,
                                                                                rebuiltTableOptions);
        }
        attemptResult.solvedNodeTable = attemptResult.tables.nodeTable;
        if (activeCoords.rows() == attemptResult.solvedNodeTable.rows()) {
            attemptResult.solvedNodeTable.block(0, 1, activeCoords.rows(), 3) = activeCoords;
        }
        attemptResult.solvedSubnodeCoords =
            reconstructSolvedSubnodeCoordsLocal(attemptResult.tables, qAttempt, activeCoords);
        attemptResult.elementForces =
            computeElementForcesLocal(attemptResult.tables, attemptResult.solvedSubnodeCoords);
        attemptResult.beamElementForces =
            computeBeamElementForcesLocal(attemptResult.tables, attemptResult.solvedSubnodeCoords);
        attemptResult.beamEndMoments = gt::analysis::computeBeamEndMoments(attemptResult);

        const std::vector<std::vector<double>> segmentLengths =
            collectSegmentLengths(attemptResult, cables);
        std::vector<std::vector<double>> segmentForces;
        updateSegmentForcesFromRestLengths(cables,
                                           segmentLengths,
                                           state.segmentRestLengths,
                                           &segmentForces);
        solve.previewResult =
            makeOriginalPreviewResultFromSegmentedResult(attemptResult,
                                                         originalStepModel,
                                                         cables,
                                                         segmentForces);
        QString previewError;
        if (!gt::analysis::buildPreviewModelFromResultFrame(originalStepModel,
                                                            solve.previewResult,
                                                            &solve.previewModel,
                                                            &previewError)) {
            solve.previewModel = originalStepModel;
        }
    };
    buildPreviewFromAttempt();
    if (lmResult.exitFlag <= 0) {
        solve.stoppedByUser = lmResult.exitFlag == -2;
        solve.recoverableFailure = true;
        solve.errorMessage = QStringLiteral("Driven friction augmented equilibrium did not converge.");
        return solve;
    }

    const Vector qSolution = lmResult.x.head(system.dofNumber);
    const Vector slipSolution =
        slipUnknownCount > 0 && lmResult.x.size() >= slipUnknownCount
            ? lmResult.x.tail(slipUnknownCount)
            : Vector();
    const gt::math::Matrix activeCoords = system.coordinateFunction(qSolution);
    segmentedResult.solvedNodeTable = tables.nodeTable;
    if (activeCoords.rows() == segmentedResult.solvedNodeTable.rows()
        && activeCoords.cols() == 3) {
        segmentedResult.solvedNodeTable.block(0, 1, activeCoords.rows(), 3) = activeCoords;
    }
    segmentedResult.solvedSubnodeCoords =
        reconstructSolvedSubnodeCoordsLocal(tables, qSolution, activeCoords);

    state.lastSolution = lmResult.x;
    state.contactSlips =
        gt::analysis::FrictionalCasadiEquilibriumSystemBuilder::extractContactSlips(frictionalOptions, slipSolution);
    state.segmentRestLengths =
        gt::analysis::FrictionalCasadiEquilibriumSystemBuilder::evaluateSegmentRestLengths(frictionalOptions, slipSolution);
    // 驱动段的参考原长可以 ≤0（缺的材料从相邻段滑进来），但滑移之后每一段的实际原长必须为正，
    // 否则这一步驱动量超过了索能从两侧补进来的长度。
    for (std::size_t cableIdx = 0; cableIdx < state.segmentRestLengths.size(); ++cableIdx) {
        for (std::size_t segIdx = 0; segIdx < state.segmentRestLengths[cableIdx].size(); ++segIdx) {
            const double restLength = state.segmentRestLengths[cableIdx][segIdx];
            if (!std::isfinite(restLength) || !(restLength > 0.0)) {
                solve.recoverableFailure = true;
                solve.errorMessage =
                    QStringLiteral("驱动后索单元 %1 第 %2 段原长为 %3（不为正），请减小驱动步长或 ΔL。")
                        .arg(cableIdx < cables.size() ? cables[cableIdx].originalElementId : 0)
                        .arg(static_cast<int>(segIdx) + 1)
                        .arg(restLength, 0, 'g', 6);
                return solve;
            }
        }
    }

    gt::model::GuiModel solvedSegmentedModel = segmentedStepModel;
    if (!applyRestLengthsToModel(&solvedSegmentedModel, cables, state.segmentRestLengths)) {
        solve.errorMessage = QStringLiteral("Failed to apply driven friction segment rest lengths.");
        return solve;
    }

    gt::analysis::FormFindingOptions rebuiltTableOptions = tableOptions;
    segmentedResult.tables = gt::analysis::FormFindingModelBuilder::build(solvedSegmentedModel, rebuiltTableOptions);
    segmentedResult.solvedNodeTable = segmentedResult.tables.nodeTable;
    if (activeCoords.rows() == segmentedResult.solvedNodeTable.rows()
        && activeCoords.cols() == 3) {
        segmentedResult.solvedNodeTable.block(0, 1, activeCoords.rows(), 3) = activeCoords;
    }
    segmentedResult.solvedSubnodeCoords =
        reconstructSolvedSubnodeCoordsLocal(segmentedResult.tables, qSolution, activeCoords);
    segmentedResult.elementForces =
        computeElementForcesLocal(segmentedResult.tables, segmentedResult.solvedSubnodeCoords);
    segmentedResult.beamElementForces =
        computeBeamElementForcesLocal(segmentedResult.tables, segmentedResult.solvedSubnodeCoords);
    segmentedResult.beamEndMoments = gt::analysis::computeBeamEndMoments(segmentedResult);

    solve.segmentLengths = collectSegmentLengths(segmentedResult, cables);
    updateSegmentForcesFromRestLengths(cables,
                                       solve.segmentLengths,
                                       state.segmentRestLengths,
                                       &solve.segmentForces);
    std::unordered_map<int, double> segmentForceMap;
    for (std::size_t cableIdx = 0; cableIdx < cables.size(); ++cableIdx) {
        for (std::size_t segIdx = 0; segIdx < cables[cableIdx].segmentElementIds.size(); ++segIdx) {
            segmentForceMap[cables[cableIdx].segmentElementIds[segIdx]] =
                cableIdx < solve.segmentForces.size() && segIdx < solve.segmentForces[cableIdx].size()
                    ? solve.segmentForces[cableIdx][segIdx]
                    : 0.0;
        }
    }
    for (std::size_t idx = 0; idx < segmentedResult.tables.modelElementIds.size(); ++idx) {
        const int elementId = segmentedResult.tables.modelElementIds[idx];
        const auto forceIt = segmentForceMap.find(elementId);
        if (forceIt != segmentForceMap.end()) {
            segmentedResult.elementForces[idx] = forceIt->second;
        }
    }

    state.currentWrapAngles =
        wrapAnglesForCablesFromSolvedCoords(cables,
                                            segmentedResult.solvedSubnodeCoords,
                                            state);
    solve.convergedState = state;
    solve.previewResult =
        makeOriginalPreviewResultFromSegmentedResult(segmentedResult,
                                                     originalStepModel,
                                                     cables,
                                                     solve.segmentForces);
    if (!gt::analysis::buildPreviewModelFromResultFrame(originalStepModel,
                                                        solve.previewResult,
                                                        &solve.previewModel,
                                                        &solve.errorMessage)) {
        return solve;
    }

    for (std::size_t cableIdx = 0; cableIdx < cables.size(); ++cableIdx) {
        const auto& cable = cables[cableIdx];
        const auto& states = state.contactStates[cableIdx];
        const auto& wrapAngles =
            cableIdx < state.currentWrapAngles.size()
                ? state.currentWrapAngles[cableIdx]
                : cable.wrapAngles;
        const auto& forces = solve.segmentForces[cableIdx];
        for (std::size_t contactIdx = 0; contactIdx < states.size(); ++contactIdx) {
            const double leftForce = std::max(1.0e-12, std::abs(forces[contactIdx]));
            const double rightForce = std::max(1.0e-12, std::abs(forces[contactIdx + 1]));
            const double ratioValue = std::log(rightForce / leftForce);
            const double theta = fallbackWrapAngle(wrapAngles, contactIdx);
            const double limit = std::max(0.0, options.globalFrictionMu) * cable.frictionScales[contactIdx] * theta;
            const double stateSign =
                states[contactIdx] == DrivenFrictionContactState::SlipForward ? 1.0
                : states[contactIdx] == DrivenFrictionContactState::SlipBackward ? -1.0
                                                                                  : 0.0;
            DrivenFrictionContactStepResult contactResult;
            contactResult.elementId = cable.originalElementId;
            contactResult.subnodeId =
                contactIdx + 1 < cable.subnodeIds.size()
                    ? cable.subnodeIds[contactIdx + 1]
                    : 0;
            contactResult.contactIndex = static_cast<int>(contactIdx + 1);
            contactResult.leftSegmentElementId =
                contactIdx < cable.segmentElementIds.size()
                    ? cable.segmentElementIds[contactIdx]
                    : 0;
            contactResult.rightSegmentElementId =
                contactIdx + 1 < cable.segmentElementIds.size()
                    ? cable.segmentElementIds[contactIdx + 1]
                    : 0;
            contactResult.state = drivenFrictionContactStateToString(states[contactIdx]);
            contactResult.previousState = contactResult.state;
            contactResult.slip =
                cableIdx < state.contactSlips.size() && contactIdx < state.contactSlips[cableIdx].size()
                    ? state.contactSlips[cableIdx][contactIdx]
                    : 0.0;
            contactResult.wrapAngle = theta;
            contactResult.leftLength =
                cableIdx < solve.segmentLengths.size() && contactIdx < solve.segmentLengths[cableIdx].size()
                    ? solve.segmentLengths[cableIdx][contactIdx]
                    : 0.0;
            contactResult.rightLength =
                cableIdx < solve.segmentLengths.size() && contactIdx + 1 < solve.segmentLengths[cableIdx].size()
                    ? solve.segmentLengths[cableIdx][contactIdx + 1]
                    : 0.0;
            contactResult.leftRestLength =
                cableIdx < state.segmentRestLengths.size() && contactIdx < state.segmentRestLengths[cableIdx].size()
                    ? state.segmentRestLengths[cableIdx][contactIdx]
                    : 0.0;
            contactResult.rightRestLength =
                cableIdx < state.segmentRestLengths.size() && contactIdx + 1 < state.segmentRestLengths[cableIdx].size()
                    ? state.segmentRestLengths[cableIdx][contactIdx + 1]
                    : 0.0;
            contactResult.leftForce = leftForce;
            contactResult.rightForce = rightForce;
            contactResult.logForceRatio = ratioValue;
            contactResult.capstanLimit = limit;
            contactResult.utilization = limit > 0.0 ? std::abs(ratioValue) / limit : 0.0;
            contactResult.capstanLogResidual =
                stateSign != 0.0 ? ratioValue - stateSign * limit : std::numeric_limits<double>::quiet_NaN();
            contactResult.capstanForceResidual =
                stateSign != 0.0 ? rightForce - std::exp(stateSign * limit) * leftForce
                                  : std::numeric_limits<double>::quiet_NaN();
            if (states[contactIdx] != DrivenFrictionContactState::Stick) {
                solve.contactResults.push_back(std::move(contactResult));
                continue;
            }
            DrivenFrictionContactState newState = DrivenFrictionContactState::Stick;
            if (ratioValue > limit + kDrivenFrictionRatioTolerance) {
                newState = DrivenFrictionContactState::SlipForward;
            } else if (ratioValue < -limit - kDrivenFrictionRatioTolerance) {
                newState = DrivenFrictionContactState::SlipBackward;
            }
            if (newState != states[contactIdx]) {
                solve.changedContacts.emplace_back(static_cast<int>(cableIdx),
                                                  static_cast<int>(contactIdx));
                solve.changedContactRatios.push_back(ratioValue);
                contactResult.stateChanged = true;
                contactResult.state = drivenFrictionContactStateToString(newState);
            }
            solve.contactResults.push_back(std::move(contactResult));
        }
    }

    solve.ok = true;
    return solve;
}

} // namespace

namespace gt::analysis {

DrivenSimulationResult DrivenSimulationService::run(const gt::model::GuiModel& baseModel,
                                                    const FormFindingResult& baseResult,
                                                    const DrivenSimulationOptions& rawOptions) {
    DrivenSimulationOptions options = normalizedOptions(rawOptions);
    const bool airDriven = options.driverMode == QStringLiteral("air");
    const bool jointDriven = options.driverMode == QStringLiteral("joint");
    const bool supportDriven = options.driverMode == QStringLiteral("support");
    const bool lineDriven = !airDriven && !jointDriven && !supportDriven;
    const bool airPressureDriven = airDriven && options.airDriveMode == QStringLiteral("pressure");
    if (lineDriven && options.targetElementIds.empty()) {
        throw std::runtime_error("Driven simulation requires at least one valid driven element id.");
    }
    // 考虑摩擦时连续索拆成索段求解，ΔL 必须落在选定的索段上；整根驱动没有作用段，
    // 要求改选具体段。其它单元不分段，段号按整根处理。
    if (lineDriven && options.frictionMode == QStringLiteral("enabled")) {
        QStringList wholeCableLabels;
        auto noteWholeCable = [&baseModel, &wholeCableLabels](int elementId) {
            const gt::model::Element* element = baseModel.findElement(elementId);
            const QString label = QStringLiteral("E%1").arg(elementId);
            if (element != nullptr && isDrivenContinuousType1Cable(*element) && !wholeCableLabels.contains(label)) {
                wholeCableLabels.push_back(label);
            }
        };
        std::vector<DrivenElementDriveRange> resolvedRanges;
        resolvedRanges.reserve(options.drivenElementRanges.size());
        for (DrivenElementDriveRange range : options.drivenElementRanges) {
            const gt::model::Element* element = baseModel.findElement(range.elementId);
            if (element && gt::model::isAxialSpring(*element))
                throw std::invalid_argument("弹簧为被动单元，请通过支座或关节驱动弹簧端点。");
            if (element != nullptr && isDrivenContinuousType1Cable(*element)) {
                if (range.segmentIndex <= 0) {
                    noteWholeCable(range.elementId);
                } else if (range.segmentIndex >= static_cast<int>(element->subnodeIds.size())) {
                    throw std::runtime_error(QStringLiteral("驱动索段 E%1-S%2 不存在（该索共 %3 段）。")
                                                 .arg(range.elementId)
                                                 .arg(range.segmentIndex)
                                                 .arg(static_cast<int>(element->subnodeIds.size()) - 1)
                                                 .toUtf8()
                                                 .constData());
                }
            } else {
                range.segmentIndex = 0;
            }
            if (std::find_if(resolvedRanges.begin(),
                             resolvedRanges.end(),
                             [&range](const DrivenElementDriveRange& existing) {
                                 return existing.elementId == range.elementId
                                        && existing.segmentIndex == range.segmentIndex;
                             }) == resolvedRanges.end()) {
                resolvedRanges.push_back(range);
            }
        }
        if (resolvedRanges.empty()) {
            // 旧式绝对长度驱动没有 range，只有整根单元。
            for (int elementId : options.targetElementIds) {
                noteWholeCable(elementId);
            }
        }
        if (!wholeCableLabels.isEmpty()) {
            throw std::runtime_error(
                QStringLiteral("考虑摩擦时连续索要驱动具体的索段，请把 %1 改选为具体段。")
                    .arg(wholeCableLabels.join(QStringLiteral("、")))
                    .toUtf8()
                    .constData());
        }
        options.drivenElementRanges = std::move(resolvedRanges);
    }
    if (jointDriven && options.drivenJointRanges.empty()) {
        throw std::runtime_error("Joint driven simulation requires at least one revolute or prismatic joint.");
    }
    if (supportDriven && options.drivenSupportRanges.empty()) {
        throw std::runtime_error("Support displacement driven simulation requires at least one support drive range.");
    }
    if (airDriven && options.drivenInflationRanges.empty()) {
        throw std::runtime_error(airPressureDriven
                                     ? "Air pressure driven simulation requires at least one gas chamber."
                                     : "Air volume driven simulation requires at least one gas chamber.");
    }

    if (airDriven) {
        for (DrivenInflationDriveRange& range : options.drivenInflationRanges) {
            if (range.chamberId <= 0) {
                range.chamberId = range.loadId;
            }
            if (range.targetMembraneElementIds.empty() && range.loadId > 0) {
                if (const gt::model::InflationLoad* legacyLoad = baseModel.findInflationLoad(range.loadId)) {
                    range.targetMembraneElementIds = legacyLoad->targetMembraneElementIds;
                    range.closureMode = legacyLoad->closureMode;
                    range.externalPressure = legacyLoad->externalPressure;
                    range.gasTemperature = legacyLoad->gasTemperature;
                    range.volumeRegularization = legacyLoad->volumeRegularization;
                    range.reverseDirection = legacyLoad->reverseDirection;
                    if (range.startVolumeDelta == 0.0 && range.endVolumeDelta == 0.0) {
                        double currentVolume = 0.0;
                        if (baseModel.inflationCavityVolume(range.targetMembraneElementIds,
                                                            range.closureMode,
                                                            &currentVolume,
                                                            nullptr)) {
                            range.startVolumeDelta = legacyLoad->referenceVolume - currentVolume;
                            range.endVolumeDelta = range.startVolumeDelta;
                        }
                    }
                    if (range.startGaugePressure == 0.0 && range.endGaugePressure == 0.0) {
                        range.startGaugePressure = legacyLoad->initialGaugePressure;
                        range.endGaugePressure = legacyLoad->initialGaugePressure;
                    }
                }
            }
            std::sort(range.targetMembraneElementIds.begin(), range.targetMembraneElementIds.end());
            range.targetMembraneElementIds.erase(std::unique(range.targetMembraneElementIds.begin(),
                                                             range.targetMembraneElementIds.end()),
                                                 range.targetMembraneElementIds.end());
            if (range.targetMembraneElementIds.empty()) {
                throw std::runtime_error("Air driven simulation references a gas chamber without membrane elements.");
            }
        }
    }

    if (emitStatus(options,
                   QStringLiteral("preparing"),
                   airDriven
                       ? QStringLiteral("Preparing air driven simulation...")
                       : (jointDriven
                              ? QStringLiteral("Preparing joint driven simulation...")
                              : (supportDriven
                                     ? QStringLiteral("Preparing support displacement driven simulation...")
                                     : QStringLiteral("Preparing driven simulation..."))))) {
        throw std::runtime_error("Driven simulation stopped by user.");
    }

    // Load-only sites are part of a rigid body's solver reference frame.
    // Use the same site set for the initial state and the driven solve, even
    // when introducing a point load does not change the number of DOFs.
    auto baseSettings = buildStepOptions(options, {});
    options.contactOptions = resolvedModelContactOptions(baseModel, options.contactOptions);
    const bool autoContact = options.contactOptions.take("rigidBodyContact").toBool()
                          && options.dynamicDrive.value("enabled").toBool();
    baseSettings.includeRigidContact = autoContact;
    if (!options.contactOptions.isEmpty()) {
        validateDrivenContactOptions(options.contactOptions);
        const auto problem=model::checkFaceReferences(baseModel,options.contactOptions);
        if(!problem.isEmpty()) throw std::invalid_argument(problem.toStdString());
        if (options.frictionMode=="enabled" && (!options.contactOptions.value("surfaceContacts").toArray().empty()
            || !options.contactOptions.value("pulleys").toArray().empty()))
            throw std::invalid_argument("请关闭分段滑索摩擦，在各接触对中设置接触摩擦。");
        baseSettings.contactOptions=options.contactOptions;
        baseSettings.resolvedContactOptions=true;
    }
    SolverTables baseTables = FormFindingModelBuilder::build(baseModel,baseSettings);
    if (lineDriven && (baseTables.elementTable.rows() <= 0 || baseTables.lineElementIds.empty())) {
        throw std::runtime_error("Driven simulation base model is missing line-element mapping data.");
    }

    const std::vector<int> targetElementRows =
        lineDriven ? resolveDrivenElementRows(baseTables, options.targetElementIds) : std::vector<int>();

    std::vector<double> baseRestLengths;
    if (lineDriven) {
        baseRestLengths.reserve(options.drivenElementRanges.size());
        for (const DrivenElementDriveRange& range : options.drivenElementRanges) {
            baseRestLengths.push_back(baseRestLengthForDrivenRange(baseModel, range));
        }
    }

    // 位移加载的基准坐标：目标坐标 = 基准坐标 + 方向 * 位移，位移 0 必须等于“不动”。
    // 模型已固定的自由度以支座自身的 precisePrescribedTranslation 为准（那正是它被钉住的位置）；
    // 未固定的自由度取基准平衡解出来的坐标，没有基准平衡时退回模型几何。
    std::vector<gt::math::Vector3> supportBaseCoords;
    // 与 supportBaseCoords 平行：各支座位移向量的单位方向与带符号总量。
    // 响应曲线横轴用带符号位移总量，单轴驱动时它就等于该轴的有符号位移
    // （下压 50mm 显示 -0.05，比取模更符合工程直觉）。
    std::vector<gt::math::Vector3> supportUnitDirections;
    std::vector<double> supportSignedMagnitudes;
    if (supportDriven) {
        supportBaseCoords.reserve(options.drivenSupportRanges.size());
        for (DrivenSupportDriveRange& range : options.drivenSupportRanges) {
            const gt::model::Constraint* constraint = baseModel.findConstraint(range.constraintId);
            if (constraint == nullptr || constraint->subnodeIds.empty()) {
                throw std::runtime_error("Support displacement driven simulation references a missing support constraint.");
            }
            if (constraint->type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0) {
                throw std::runtime_error("Support displacement driven simulation can only drive support constraints.");
            }
            const int subnodeId = constraint->subnodeIds.front();
            gt::math::Vector3 baseCoord = gt::math::Vector3::Zero();
            const auto solvedIt = baseResult.solvedSubnodeCoords.find(subnodeId);
            if (solvedIt != baseResult.solvedSubnodeCoords.end()) {
                baseCoord = solvedIt->second;
            } else if (const gt::model::Subnode* subnode = baseModel.findSubnode(subnodeId)) {
                baseCoord = subnode->preciseLocalCoord;
            } else {
                throw std::runtime_error("Support displacement driven simulation references a missing subnode.");
            }
            // 位移加载只移动支座已经约束住的方向；未约束方向保持自由，填了也忽略。
            // 建表处会再挡一道，这里清零是为了让目标坐标不为一个不会发行的自由度白算。
            bool restrainsAnyTranslation = false;
            for (int dof = 0; dof < 3; ++dof) {
                if (constraint->fixedTranslations[static_cast<std::size_t>(dof)]) {
                    baseCoord(dof) = constraint->precisePrescribedTranslation(dof);
                    restrainsAnyTranslation = true;
                } else {
                    range.displacement(dof) = 0.0;
                }
            }
            if (!restrainsAnyTranslation) {
                throw std::runtime_error("Support displacement drive targets a support that restrains no translation.");
            }
            const double magnitude = range.displacement.norm();
            int dominantDof = 0;
            for (int dof = 1; dof < 3; ++dof) {
                if (std::abs(range.displacement(dof)) > std::abs(range.displacement(dominantDof))) {
                    dominantDof = dof;
                }
            }
            const double signedMagnitude =
                magnitude <= 1.0e-12 ? 0.0
                                     : (range.displacement(dominantDof) < 0.0 ? -magnitude : magnitude);
            supportUnitDirections.push_back(
                std::abs(signedMagnitude) > 1.0e-12
                    ? gt::math::Vector3(range.displacement / signedMagnitude)
                    : gt::math::Vector3(gt::math::Vector3::Zero()));
            supportSignedMagnitudes.push_back(signedMagnitude);
            supportBaseCoords.push_back(baseCoord);
        }
    }

    std::vector<std::vector<double>> deltaSequences;
    std::vector<std::vector<double>> targetLengthSequences;
    const std::size_t driverRangeCount =
        airDriven ? options.drivenInflationRanges.size()
                  : (jointDriven ? options.drivenJointRanges.size()
                                 : (supportDriven ? options.drivenSupportRanges.size()
                                                  : options.drivenElementRanges.size()));
    deltaSequences.reserve(driverRangeCount);
    targetLengthSequences.reserve(driverRangeCount);
    bool usingLegacyAbsoluteRange = lineDriven
                                    && options.drivenElementRanges.empty()
                                    && options.targetElementId > 0
                                    && options.startLength > 0.0
                                    && options.endLength > 0.0;
    if (airDriven) {
        for (const DrivenInflationDriveRange& range : options.drivenInflationRanges) {
            if (airPressureDriven) {
                std::vector<double> pressureSequence =
                    buildDeltaSequence(range.startGaugePressure,
                                       range.endGaugePressure,
                                       options.stepCount,
                                       range.startStep,
                                       range.endStep);
                for (double pressure : pressureSequence) {
                    if (!std::isfinite(pressure)) {
                        throw std::runtime_error("Air pressure driven simulation requires finite pressure values.");
                    }
                }
                deltaSequences.push_back(pressureSequence);
                targetLengthSequences.push_back(std::move(pressureSequence));
            } else {
                double currentVolume = 0.0;
                QString volumeError;
                if (!baseModel.inflationCavityVolume(range.targetMembraneElementIds,
                                                     range.closureMode,
                                                     &currentVolume,
                                                     &volumeError)) {
                    throw std::runtime_error(volumeError.toLocal8Bit().constData());
                }
                std::vector<double> deltaSequence =
                    buildDeltaSequence(range.startVolumeDelta,
                                       range.endVolumeDelta,
                                       options.stepCount,
                                       range.startStep,
                                       range.endStep);
                std::vector<double> referenceVolumeSequence;
                referenceVolumeSequence.reserve(deltaSequence.size());
                for (double delta : deltaSequence) {
                    const double referenceVolume = currentVolume + delta;
                    if (!std::isfinite(referenceVolume) || !(referenceVolume > 1.0e-12)) {
                        throw std::runtime_error("Air driven simulation produced a non-positive gas reference volume. Check volume delta values.");
                    }
                    referenceVolumeSequence.push_back(referenceVolume);
                }
                deltaSequences.push_back(std::move(deltaSequence));
                targetLengthSequences.push_back(std::move(referenceVolumeSequence));
            }
        }
    } else if (supportDriven) {
        for (std::size_t idx = 0; idx < options.drivenSupportRanges.size(); ++idx) {
            const DrivenSupportDriveRange& range = options.drivenSupportRanges[idx];
            const double signedMagnitude =
                idx < supportSignedMagnitudes.size() ? supportSignedMagnitudes[idx] : 0.0;
            // 从基准位置（0）线性推进到目标位移，推进区间由 startStep/endStep 控制。
            std::vector<double> displacementSequence = buildDeltaSequence(0.0,
                                                                          signedMagnitude,
                                                                          options.stepCount,
                                                                          range.startStep,
                                                                          range.endStep);
            for (double displacement : displacementSequence) {
                if (!std::isfinite(displacement)) {
                    throw std::runtime_error("Support displacement driven simulation requires finite displacement values.");
                }
            }
            if (options.returnToStart) {
                // Both limits of the reversal may be required for sliding friction.
                const auto forward=displacementSequence;
                displacementSequence.insert(displacementSequence.end(),forward.rbegin(),forward.rend());
            }
            targetLengthSequences.push_back(displacementSequence);
            deltaSequences.push_back(std::move(displacementSequence));
        }
    } else if (jointDriven) {
        for (const DrivenJointDriveRange& range : options.drivenJointRanges) {
            std::vector<double> valueSequence =
                buildDeltaSequence(range.startValue,
                                   range.endValue,
                                   options.stepCount,
                                   range.startStep,
                                   range.endStep);
            targetLengthSequences.push_back(valueSequence);
            deltaSequences.push_back(std::move(valueSequence));
        }
    } else if (usingLegacyAbsoluteRange) {
        const double baseRestLength = baseRestLengths.empty() ? 0.0 : baseRestLengths.front();
        std::vector<double> absoluteSequence =
            buildLengthSequence(options.startLength, options.endLength, options.stepCount);
        std::vector<double> deltaSequence;
        deltaSequence.reserve(absoluteSequence.size());
        for (double value : absoluteSequence) {
            deltaSequence.push_back(value - baseRestLength);
        }
        deltaSequences.push_back(std::move(deltaSequence));
        targetLengthSequences.push_back(std::move(absoluteSequence));
    } else {
        for (std::size_t idx = 0; idx < options.drivenElementRanges.size(); ++idx) {
            const DrivenElementDriveRange& range = options.drivenElementRanges[idx];
            std::vector<double> deltaSequence =
                buildDeltaSequence(range.startDelta,
                                   range.endDelta,
                                   options.stepCount,
                                   range.startStep,
                                   range.endStep);
            std::vector<double> targetLengthSequence;
            targetLengthSequence.reserve(deltaSequence.size());
            const double baseRestLength =
                idx < baseRestLengths.size() ? baseRestLengths[idx] : baseRestLengthForDrivenRange(baseModel, range);
            // 摩擦模式下的索段驱动：目标值是该段的参考原长（未计滑移），段的实际原长 =
            // 参考原长 + 两侧接触点的累计滑移。材料每一步都会从相邻段滑进/滑出，所以
            // |ΔL| 可以超过这一段的初始原长，参考原长本身允许 ≤0；实际原长是否为正由
            // 每步求解后检查。整根单元驱动时目标值就是单元原长，必须为正。
            const bool slidingSegmentDrive = range.segmentIndex > 0;
            for (double delta : deltaSequence) {
                const double targetLength = baseRestLength + delta;
                if (!std::isfinite(targetLength) || (!slidingSegmentDrive && !(targetLength > 0.0))) {
                    throw std::runtime_error("Driven simulation produced a non-positive target length. Check relative length changes.");
                }
                targetLengthSequence.push_back(targetLength);
            }
            deltaSequences.push_back(std::move(deltaSequence));
            targetLengthSequences.push_back(std::move(targetLengthSequence));
        }
    }
    if (targetLengthSequences.empty()) {
        throw std::runtime_error(airDriven
                                     ? "Air driven simulation requires at least one inflation drive range."
                                     : (jointDriven
                                            ? "Joint driven simulation requires at least one joint drive range."
                                            : (supportDriven
                                                   ? "Support displacement driven simulation requires at least one support drive range."
                                                   : "Driven simulation requires at least one driven element range.")));
    }
    const std::vector<double>& primaryLengthValues = targetLengthSequences.front();
    const std::vector<double>& primaryDeltaValues = deltaSequences.front();

    DrivenSimulationResult result;
    result.driverMode = options.driverMode;
    result.airDriveMode = options.airDriveMode;
    result.baseTaskSourceKey = options.baseTaskSourceKey;
    result.baseTaskId = options.baseTaskId;
    result.baseTaskName = options.baseTaskName;
    result.targetElementId = options.targetElementId;
    result.targetElementRow = targetElementRows.empty() ? -1 : targetElementRows.front();
    result.targetElementIds = options.targetElementIds;
    result.targetElementRows = targetElementRows;
    result.drivenElementRanges = options.drivenElementRanges;
    result.drivenInflationRanges = options.drivenInflationRanges;
    result.drivenJointRanges = options.drivenJointRanges;
    result.drivenSupportRanges = options.drivenSupportRanges;
    result.targetInflationLoadIds = targetInflationLoadIds(options.drivenInflationRanges);
    result.lengthValues = primaryLengthValues;
    result.targetLengthValues = primaryLengthValues;
    result.deltaValues = primaryDeltaValues;
    if (airPressureDriven) {
        for (double& value : result.deltaValues) {
            value /= 1000.0;
        }
    }
    result.stepResiduals.assign(primaryLengthValues.size(), std::numeric_limits<double>::quiet_NaN());
    result.stepCount = static_cast<int>(primaryLengthValues.size());
    result.options = options;
    result.options.statusCallback = {};
    result.options.iterationCallback = {};
    result.options.stepResultCallback = {};
    result.baseModel = baseModel;
    result.responseXAxisLabel =
        airDriven
            ? (airPressureDriven ? QStringLiteral("Δp (kPa)") : QStringLiteral("ΔV"))
            : (jointDriven ? QStringLiteral("关节目标")
                           : (supportDriven ? QStringLiteral("支座位移") : QStringLiteral("dL")));

    const bool timed=options.dynamicDrive.value("enabled").toBool(false);
    if(timed && gt::analysis::normalizedStaticFrictionMode(options.frictionMode)=="enabled")
        throw std::invalid_argument("动力驱动暂不支持分段滑索摩擦，请关闭索段摩擦。");
    Vector currentGuess = rebaseStateToTables(baseResult, baseTables);
    const bool frictionEnabled = (lineDriven || supportDriven) &&
        gt::analysis::normalizedStaticFrictionMode(options.frictionMode) == QStringLiteral("enabled");
    if (frictionEnabled && !(options.globalFrictionMu >= 0.0)) {
        throw std::runtime_error("Driven friction mode requires a non-negative global friction coefficient.");
    }
    DrivenFrictionState drivenFrictionState;
    result.steps.reserve(primaryLengthValues.size());

    for (int stepIndex = 0; stepIndex < static_cast<int>(primaryLengthValues.size()); ++stepIndex) {
        std::vector<double> stepTargetLengths;
        std::vector<double> stepTargetDeltas;
        const std::size_t drivenRangeCount =
            airDriven ? options.drivenInflationRanges.size()
                      : (jointDriven ? options.drivenJointRanges.size()
                                     : (supportDriven ? options.drivenSupportRanges.size()
                                                      : options.drivenElementRanges.size()));
        stepTargetLengths.reserve(drivenRangeCount);
        stepTargetDeltas.reserve(drivenRangeCount);
        for (std::size_t idx = 0; idx < drivenRangeCount; ++idx) {
            const std::vector<double>& lengthSequence =
                idx < targetLengthSequences.size() ? targetLengthSequences[idx] : primaryLengthValues;
            const std::vector<double>& deltaSequence =
                idx < deltaSequences.size() ? deltaSequences[idx] : primaryDeltaValues;
            stepTargetLengths.push_back(lengthSequence[static_cast<std::size_t>(stepIndex)]);
            stepTargetDeltas.push_back(deltaSequence[static_cast<std::size_t>(stepIndex)]);
        }
        const double targetLength = stepTargetLengths.empty() ? 0.0 : stepTargetLengths.front();
        const double targetDelta = stepTargetDeltas.empty() ? 0.0 : stepTargetDeltas.front();
        if (emitStatus(options,
                       airDriven ? QStringLiteral("air_driven_step") : QStringLiteral("driven_step"),
                       airDriven
                           ? (airPressureDriven
                                  ? formatAirPressureStepMessage(stepIndex + 1, result.stepCount, targetLength)
                                  : formatAirStepMessage(stepIndex + 1, result.stepCount, targetDelta))
                           : (jointDriven
                                  ? formatJointStepMessage(stepIndex + 1, result.stepCount, targetDelta)
                                  : (supportDriven
                                         ? formatSupportStepMessage(stepIndex + 1, result.stepCount, targetDelta)
                                         : formatStepMessage(stepIndex + 1, result.stepCount, targetDelta))),
                       stepIndex + 1,
                       result.stepCount,
                       targetLength,
                       targetDelta)) {
            throw std::runtime_error("Driven simulation stopped by user.");
        }

        gt::model::GuiModel workingModel = baseModel;
        gt::model::GuiModel stepPreviewModel;
        std::vector<gt::model::InflationLoad> stepTransientInflationLoads;
        if (airDriven) {
            stepTransientInflationLoads.reserve(options.drivenInflationRanges.size());
            for (std::size_t targetIndex = 0; targetIndex < options.drivenInflationRanges.size(); ++targetIndex) {
                const DrivenInflationDriveRange& range = options.drivenInflationRanges[targetIndex];
                if (targetIndex >= stepTargetLengths.size()) {
                    continue;
                }
                stepTransientInflationLoads.push_back(
                    transientInflationLoadForDrivenRange(range,
                                                         airPressureDriven,
                                                         stepTargetLengths[targetIndex],
                                                         static_cast<int>(targetIndex)));
            }
            stepPreviewModel = workingModel;
            std::vector<int> previewInflationLoadIds;
            previewInflationLoadIds.reserve(stepPreviewModel.inflationLoads().size());
            for (const gt::model::InflationLoad& load : stepPreviewModel.inflationLoads()) {
                previewInflationLoadIds.push_back(load.id);
            }
            for (int loadId : previewInflationLoadIds) {
                stepPreviewModel.removeInflationLoad(loadId);
            }
            const int previewGroupId =
                stepTransientInflationLoads.empty()
                    ? 0
                    : stepPreviewModel.addLoadGroup(QStringLiteral("__air_drive_preview__"), false);
            for (const gt::model::InflationLoad& transientLoad : stepTransientInflationLoads) {
                QString addError;
                const int previewLoadId =
                    stepPreviewModel.addInflationLoad(transientLoad.name,
                                                      transientLoad.targetMembraneElementIds,
                                                      previewGroupId,
                                                      transientLoad.pressureMode,
                                                      transientLoad.initialGaugePressure,
                                                      transientLoad.externalPressure,
                                                      transientLoad.referenceVolume,
                                                      transientLoad.gasTemperature,
                                                      transientLoad.volumeRegularization,
                                                      transientLoad.closureMode,
                                                      transientLoad.reverseDirection,
                                                      &addError);
                (void)previewLoadId;
            }
        } else if (lineDriven) {
            for (std::size_t targetIndex = 0; targetIndex < options.drivenElementRanges.size(); ++targetIndex) {
                const DrivenElementDriveRange& range = options.drivenElementRanges[targetIndex];
                if (range.segmentIndex > 0 && frictionEnabled) {
                    continue;
                }
                const int targetElementId = range.elementId;
                const double elementTargetLength = stepTargetLengths[targetIndex];
                const gt::model::Element* drivenElement = workingModel.findElement(targetElementId);
                if (drivenElement == nullptr) {
                    throw std::runtime_error("Driven element does not exist in the current design model.");
                }
                if (!workingModel.updateElement(drivenElement->id,
                                                drivenElement->analysisType,
                                                drivenElement->role,
                                                drivenElement->stiffness,
                                                elementTargetLength,
                                                drivenElement->forceValue,
                                                drivenElement->rhoOverE)) {
                    throw std::runtime_error("Failed to update a driven element rest length.");
                }
            }
        }

        // 位移加载的本步目标坐标：摩擦与无摩擦两条求解路径共用。
        std::vector<gt::analysis::TransientSupportDriveConstraint> stepSupportDriveConstraints;
        if (supportDriven) {
            stepSupportDriveConstraints.reserve(3 * options.drivenSupportRanges.size());
            for (std::size_t targetIndex = 0; targetIndex < options.drivenSupportRanges.size(); ++targetIndex) {
                if (targetIndex >= stepTargetLengths.size()
                    || targetIndex >= supportBaseCoords.size()
                    || targetIndex >= supportUnitDirections.size()) {
                    continue;
                }
                const DrivenSupportDriveRange& range = options.drivenSupportRanges[targetIndex];
                const gt::math::Vector3& baseCoord = supportBaseCoords[targetIndex];
                const gt::math::Vector3& unitDirection = supportUnitDirections[targetIndex];
                const double displacement = stepTargetLengths[targetIndex];
                for (int dof = 0; dof < 3; ++dof) {
                    gt::analysis::TransientSupportDriveConstraint constraint;
                    constraint.constraintId = range.constraintId;
                    constraint.dof = dof;
                    constraint.targetCoordinate = baseCoord(dof) + unitDirection(dof) * displacement;
                    stepSupportDriveConstraints.push_back(constraint);
                }
            }
        }

        FormFindingResult stepResult;
        DrivenFrictionSolveResult frictionSolve;
        if (frictionEnabled) {
            const QString frictionStepMessage =
                supportDriven ? formatSupportStepMessage(stepIndex + 1, result.stepCount, targetDelta)
                              : formatStepMessage(stepIndex + 1, result.stepCount, targetDelta);
            gt::model::GuiModel segmentedWorkingModel;
            std::vector<DrivenFrictionCableRuntime> frictionCables;
            QString frictionError;
            if (!buildSegmentedFrictionModel(workingModel,
                                             &segmentedWorkingModel,
                                             &frictionCables,
                                             &frictionError)) {
                throw std::runtime_error(frictionError.toLocal8Bit().constData());
            }
            if (frictionCables.empty()) {
                throw std::runtime_error("Driven friction mode requires at least one continuous elastic cable.");
            }
            if (drivenFrictionState.contactStates.empty()) {
                drivenFrictionState = makeInitialDrivenFrictionState(workingModel, frictionCables);
            }
            applyDrivenSegmentTargetLengthsToFrictionState(options.drivenElementRanges,
                                                           stepTargetLengths,
                                                           frictionCables,
                                                           &drivenFrictionState);

            frictionSolve =
                solveDrivenFrictionStep(options,
                                        workingModel,
                                        segmentedWorkingModel,
                                        frictionCables,
                                        drivenFrictionState,
                                        stepSupportDriveConstraints,
                                        frictionStepMessage,
                                        stepIndex + 1,
                                        result.stepCount,
                                        targetLength,
                                        targetDelta);
            constexpr int kMaxDrivenFrictionStateUpdates = 32;
            int frictionStateUpdateCount = 0;
            while (frictionSolve.ok && !frictionSolve.changedContacts.empty()) {
                if (++frictionStateUpdateCount > kMaxDrivenFrictionStateUpdates) {
                    frictionSolve.ok = false;
                    frictionSolve.recoverableFailure = true;
                    frictionSolve.errorMessage =
                        QStringLiteral("驱动摩擦状态批量切换未能稳定，请减小驱动步长。");
                    break;
                }
                DrivenFrictionState switchedState = frictionSolve.convergedState;
                applyDrivenFrictionContactChanges(&switchedState,
                                                  frictionSolve.changedContacts,
                                                  frictionSolve.changedContactRatios);
                frictionSolve =
                    solveDrivenFrictionStep(options,
                                            workingModel,
                                            segmentedWorkingModel,
                                            frictionCables,
                                            switchedState,
                                            stepSupportDriveConstraints,
                                            frictionStepMessage,
                                            stepIndex + 1,
                                            result.stepCount,
                                            targetLength,
                                            targetDelta);
            }
            if (!frictionSolve.ok) {
                stepResult = frictionSolve.previewResult;
                stepPreviewModel = frictionSolve.previewModel;
                if (frictionSolve.stoppedByUser) {
                    stepResult.exitFlag = -2;
                } else if (frictionSolve.recoverableFailure) {
                    stepResult.exitFlag = std::min(stepResult.exitFlag, 0);
                } else if (!frictionSolve.errorMessage.isEmpty()) {
                    throw std::runtime_error(frictionSolve.errorMessage.toLocal8Bit().constData());
                }
            } else {
                drivenFrictionState = frictionSolve.convergedState;
                stepResult = frictionSolve.previewResult;
                stepPreviewModel = frictionSolve.previewModel;
            }
        } else {
            FormFindingOptions tableOptions;
            tableOptions.includeRigidContact=autoContact;
            tableOptions.contactOptions=options.contactOptions;
            tableOptions.resolvedContactOptions=true;
            if (timed) {
                // A revolute link can have only its two axial sites in the
                // constraint table. Keep its other active sites in the mass
                // distribution, or its axial moment of inertia would vanish.
                for (const auto& body:baseTables.bodyRecords) {
                    if (body.solverType==0 || body.ownedSubnodeIds.size()<2) continue;
                    const auto* node=baseModel.findGeneralizedNode(body.nodeId);
                    if (node) for (const auto& point:node->subnodes)
                        if(point.active) tableOptions.additionalReferencedSubnodeIds.push_back(point.id);
                }
            }
            tableOptions.considerGroundContact = options.considerGroundContact;
            tableOptions.considerLoads = !options.activeLoadGroupIds.empty();
            tableOptions.activeLoadGroupIds = options.activeLoadGroupIds;
            tableOptions.transientInflationLoads = stepTransientInflationLoads;
            if (jointDriven) {
                tableOptions.transientJointDriveConstraints.reserve(options.drivenJointRanges.size());
                for (std::size_t targetIndex = 0; targetIndex < options.drivenJointRanges.size(); ++targetIndex) {
                    if (targetIndex >= stepTargetLengths.size()) {
                        continue;
                    }
                    const DrivenJointDriveRange& range = options.drivenJointRanges[targetIndex];
                    gt::analysis::TransientJointDriveConstraint constraint;
                    constraint.constraintId = range.constraintId;
                    constraint.jointType = range.jointType;
                    constraint.coordinate = range.coordinate;
                    constraint.targetValue = stepTargetLengths[targetIndex];
                    tableOptions.transientJointDriveConstraints.push_back(constraint);
                }
            }
            tableOptions.transientSupportDriveConstraints = stepSupportDriveConstraints;
            int substeps=1;
            if (supportDriven && !options.contactOptions.isEmpty()) {
                QJsonArray pairs;
                for (const auto& raw:options.contactOptions.value("surfaceContacts").toArray()) {
                    auto p=raw.toObject();
                    const int slave=p["slaveBody"].toInt(), master=p["masterBody"].toInt();
                    gt::math::Vector3 motion=gt::math::Vector3::Zero();
                    for (size_t i=0;i<options.drivenSupportRanges.size();++i) {
                        const auto* support=baseModel.findConstraint(options.drivenSupportRanges[i].constraintId);
                        const int id=baseModel.ownerNodeIdForSubnode(support->subnodeIds.front());
                        if (id!=master && id!=slave) continue;
                        const auto& u=targetLengthSequences.at(i);
                        const bool outgoing=stepIndex==0 || (options.returnToStart && stepIndex==options.stepCount);
                        const double delta=outgoing ? u.at(stepIndex+1)-u.at(stepIndex) :
                                                       u.at(stepIndex)-u.at(stepIndex-1);
                        motion+=(id==slave?delta:-delta)*supportUnitDirections.at(i);
                    }
                    const double span=p.value("surfacePair").toObject()["slave"].toObject()["radius"].toDouble();
                    if (stepIndex>0 && span>0.) {
                        // Keep Newton trials on the same working face even when the
                        // requested output increment exceeds the surface radius.
                        const double count=std::ceil(motion.norm()/(.2*span));
                        if(count>1024) throw std::invalid_argument("支座位移步长过大，请增加单程步数。");
                        substeps=std::max(substeps,int(count));
                    }
                    if(!timed) p["_increment"]=QJsonArray{motion.x(),motion.y(),motion.z()};
                    pairs.append(p);
                }
                tableOptions.contactOptions["surfaceContacts"]=pairs;
            }
            Vector stepGuess = currentGuess;
            // Prescribed support values change only the constraint RHS. All
            // bodies, DOFs and multipliers are already present in baseTables.
            if (!supportDriven || timed) {
                const SolverTables stepTables = FormFindingModelBuilder::build(workingModel, tableOptions);
                if (stepTables.elementTable.rows() != baseTables.elementTable.rows()
                    || stepTables.nodeTable.rows() != baseTables.nodeTable.rows()
                    || stepGuess.size() <= 0) {
                    stepGuess = rebaseStateToTables(baseResult, stepTables);
                } else {
                    const auto system=CasadiEquilibriumSystemBuilder::build(stepTables);
                    if (stepGuess.size() != system.unknownNumber)
                        stepGuess = rebaseStateToTables(baseResult, stepTables);
                }
            }

            FormFindingOptions stepOptions = buildStepOptions(options, stepGuess);
            stepOptions.transientInflationLoads = stepTransientInflationLoads;
            stepOptions.transientJointDriveConstraints = tableOptions.transientJointDriveConstraints;
            stepOptions.transientSupportDriveConstraints = tableOptions.transientSupportDriveConstraints;
            stepOptions.contactOptions=tableOptions.contactOptions;
            stepOptions.resolvedContactOptions=true;
            stepOptions.includeRigidContact=autoContact;
            stepOptions.additionalReferencedSubnodeIds=tableOptions.additionalReferencedSubnodeIds;
            stepOptions.iterationCallback =
                [&options, stepIndex, &result, targetLength, targetDelta, airPressureDriven, jointDriven, supportDriven](const FormFindingIteration& iteration) {
                    if (!options.iterationCallback) {
                        return false;
                    }
                    DrivenSimulationStatus status;
                    status.stage = options.driverMode == QStringLiteral("air")
                                       ? QStringLiteral("air_driven_iteration")
                                       : (jointDriven
                                              ? QStringLiteral("joint_driven_iteration")
                                              : (supportDriven
                                                     ? QStringLiteral("support_driven_iteration")
                                                     : QStringLiteral("driven_iteration")));
                    status.message =
                        options.driverMode == QStringLiteral("air")
                            ? (airPressureDriven
                                   ? formatAirPressureStepMessage(stepIndex + 1, result.stepCount, targetLength)
                                   : formatAirStepMessage(stepIndex + 1, result.stepCount, targetDelta))
                            : (jointDriven
                                   ? formatJointStepMessage(stepIndex + 1, result.stepCount, targetDelta)
                                   : (supportDriven
                                          ? formatSupportStepMessage(stepIndex + 1, result.stepCount, targetDelta)
                                          : formatStepMessage(stepIndex + 1, result.stepCount, targetDelta)));
                    status.currentStep = stepIndex + 1;
                    status.totalSteps = result.stepCount;
                    status.targetLength = targetLength;
                    status.targetDelta = targetDelta;
                    status.residualNorm = iteration.residualNorm;
                    return options.iterationCallback(status, iteration);
                };

            // Driven steps share one topology with the base equilibrium and frames.
            stepOptions.remeshMembranesBetweenHomotopyStages = false;
            for(int sub=1;sub<=substeps;++sub) {
                if(substeps>1) {
                    for(size_t i=0;i<options.drivenSupportRanges.size();++i) {
                        const auto& sequence=targetLengthSequences.at(i);
                        const auto target=std::lerp(sequence.at(stepIndex-1),sequence.at(stepIndex),
                                                    double(sub)/substeps);
                        const gt::math::Vector3 coord=supportBaseCoords.at(i)+target*supportUnitDirections.at(i);
                        for(int d=0;d<3;++d)
                            stepOptions.transientSupportDriveConstraints.at(3*i+d).targetCoordinate=coord[d];
                    }
                }
                if (!stepOptions.contactOptions.value("surfaceContacts").toArray().isEmpty()
                    && stepOptions.initialGuess.size()>0)
                    setDrivenContactReference(stepOptions.contactOptions,baseTables,stepOptions.initialGuess);
                stepResult=FormFindingService::run(workingModel,stepOptions);
                // Reuse only accepted multiplier history, never a failed trial.
                if(stepResult.exitFlag>0 && !stepResult.tables.surfaceContacts.empty())
                    baseTables.surfaceContacts=stepResult.tables.surfaceContacts;
                if(stepResult.exitFlag<=0 || sub==substeps) break;
                stepOptions.initialGuess=stepResult.solution;
            }
        }
        if(timed) {
            // The initial equilibrium supplies both preload and compatible
            // multipliers. Subsequent states are advanced only by Newmark.
            return runDrivenTimeHistory(std::move(result),options,stepResult,targetLengthSequences,
                                        deltaSequences,supportUnitDirections);
        }
        const double residualNorm = convergenceResidualRmsNorm(stepResult);

        DrivenSimulationStepResult step;
        step.index = stepIndex + 1;
        step.targetLength = targetLength;
        step.targetDelta = airPressureDriven ? targetDelta / 1000.0 : targetDelta;
        step.targetLengths = stepTargetLengths;
        step.targetDeltas = stepTargetDeltas;
        if (airPressureDriven) {
            for (double& value : step.targetDeltas) {
                value /= 1000.0;
            }
        }
        if (airDriven) {
            step.targetInflationLoadIds = result.targetInflationLoadIds;
        }
        step.success = stepResult.exitFlag > 0;
        step.residualNorm = residualNorm;
        step.exitFlag = stepResult.exitFlag;
        step.formFindingResult = gt::analysis::makeRuntimeResultFrame(stepResult);
        // Transient chambers and the complete triangulation are not retained
        // in compact frames. Keep their applied nodal forces with the step.
        if (step.success && !stepResult.tables.inflationLoadRecords.empty())
            appendPressureFrameForces(stepResult,step.formFindingResult.frameForces);
        step.previewModel = std::move(stepPreviewModel);
        if (frictionEnabled) {
            step.frictionContacts = std::move(frictionSolve.contactResults);
        }
        step.message = QStringLiteral("RMS residual %1").arg(residualNorm, 0, 'e', 3);

        const bool stepConverged = stepResult.exitFlag > 0;
        if (stepConverged) {
            if (!frictionEnabled) {
                currentGuess = stepResult.solution;
            }
            ++result.completedStepCount;
        } else if (stepResult.exitFlag == -2) {
            result.stoppedByUser = true;
            step.success = false;
            step.message =
                QStringLiteral("Stopped: last state saved | RMS residual %1").arg(residualNorm, 0, 'e', 3);
        } else {
            step.success = false;
            step.message =
                QStringLiteral("Skipped: no convergence | RMS residual %1").arg(residualNorm, 0, 'e', 3);
            if (frictionEnabled && frictionSolve.recoverableFailure && !frictionSolve.errorMessage.isEmpty()) {
                step.message += QStringLiteral(" | ") + frictionSolve.errorMessage;
            }
        }

        result.stepResiduals[static_cast<std::size_t>(stepIndex)] = residualNorm;
        if (options.stepResultCallback) {
            options.stepResultCallback(step);
        }
        if (stepConverged) {
            result.steps.push_back(std::move(step));
        }

        if (result.stoppedByUser) {
            break;
        }

        if (emitStatus(options,
                       QStringLiteral("driven_step_completed"),
                       stepResult.exitFlag > 0
                           ? QStringLiteral("Driven simulation step %1/%2 completed.")
                                 .arg(stepIndex + 1)
                                 .arg(result.stepCount)
                           : QStringLiteral("Driven simulation step %1/%2 skipped.")
                                 .arg(stepIndex + 1)
                                 .arg(result.stepCount),
                       stepIndex + 1,
                       result.stepCount,
                       targetLength,
                       targetDelta,
                        residualNorm)) {
            throw std::runtime_error("Driven simulation stopped by user.");
        }
    }

    emitStatus(options,
               QStringLiteral("completed"),
               result.completedStepCount >= result.stepCount
                   ? QStringLiteral("Driven simulation completed.")
                   : QStringLiteral("Driven simulation partially converged."),
               result.completedStepCount,
               result.stepCount,
               result.targetLengthValues.empty() ? 0.0 : result.targetLengthValues.back(),
               result.deltaValues.empty() ? 0.0 : result.deltaValues.back(),
               result.stepResiduals.empty() ? std::numeric_limits<double>::quiet_NaN()
                                            : result.stepResiduals.back());
    return result;
}

bool isDrivenFrictionSegmentCable(const gt::model::Element& element) {
    return isDrivenContinuousType1Cable(element);
}

std::vector<std::pair<int, double>> drivenElementRestLengthsAtStep(const gt::model::GuiModel& baseModel,
                                                                   const DrivenSimulationResult& result,
                                                                   const DrivenSimulationStepResult& step) {
    std::vector<std::pair<int, double>> lengths;
    if (result.drivenElementRanges.empty()) {
        // 旧式绝对长度驱动：一个单元一条目标原长。
        for (std::size_t idx = 0; idx < result.targetElementIds.size() && idx < step.targetLengths.size(); ++idx) {
            lengths.emplace_back(result.targetElementIds[idx], step.targetLengths[idx]);
        }
        return lengths;
    }
    auto entryFor = [&lengths, &baseModel](int elementId) -> double* {
        for (auto& entry : lengths) {
            if (entry.first == elementId) {
                return &entry.second;
            }
        }
        const gt::model::Element* element = baseModel.findElement(elementId);
        if (element == nullptr) {
            return nullptr;
        }
        lengths.emplace_back(elementId,
                             element->restLength > 0.0 ? element->restLength
                                                       : baseModel.lineElementLengthPrecise(*element));
        return &lengths.back().second;
    };
    // 整根驱动的目标值就是整根原长；索段驱动只改那一段，滑移只在段间转移材料，
    // 所以整根原长再加上各段的 ΔL。
    for (std::size_t idx = 0; idx < result.drivenElementRanges.size(); ++idx) {
        const DrivenElementDriveRange& range = result.drivenElementRanges[idx];
        if (range.segmentIndex <= 0 && idx < step.targetLengths.size()) {
            if (double* length = entryFor(range.elementId)) {
                *length = step.targetLengths[idx];
            }
        }
    }
    for (std::size_t idx = 0; idx < result.drivenElementRanges.size(); ++idx) {
        const DrivenElementDriveRange& range = result.drivenElementRanges[idx];
        if (range.segmentIndex > 0 && idx < step.targetDeltas.size()) {
            if (double* length = entryFor(range.elementId)) {
                *length += step.targetDeltas[idx];
            }
        }
    }
    return lengths;
}

} // namespace gt::analysis
