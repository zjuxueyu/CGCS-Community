#include "analysis/SlidingCableLaw.h"
#include "analysis/CableStockError.h"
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
#include "analysis/SealedGasSystem.h"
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
using gt::analysis::DrivenElementDriveRange;
using gt::analysis::DrivenInflationDriveRange;
using gt::analysis::DrivenJointDriveRange;
using gt::analysis::DrivenSupportDriveRange;
using gt::analysis::FormFindingOptions;
using gt::analysis::FormFindingResult;
using gt::analysis::SolverTables;
using gt::math::Vector;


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
    std::shared_ptr<gt::analysis::SealedGas> gas;
    const auto system = gt::analysis::buildSplitSystem(currentTables, gas);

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

bool isDrivenContinuousType1Cable(const gt::model::Element& element) {
    return gt::model::isLineElement(element)
           && element.analysisType == 1
           && gt::model::isCableRole(element.role)
           && element.subnodeIds.size() >= 3;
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
    // The whole-cable command feeds material at the first guide.
    if (lineDriven && options.frictionMode == QStringLiteral("enabled")) {
        std::vector<DrivenElementDriveRange> resolvedRanges;
        resolvedRanges.reserve(options.drivenElementRanges.size());
        for (DrivenElementDriveRange range : options.drivenElementRanges) {
            const gt::model::Element* element = baseModel.findElement(range.elementId);
            if (element && gt::model::isAxialSpring(*element))
                throw std::invalid_argument("弹簧为被动单元，请通过支座或关节驱动弹簧端点。");
            if (element != nullptr && isDrivenContinuousType1Cable(*element)) {
                if (range.segmentIndex <= 0) {
                    range.segmentIndex = 1;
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
        if(resolvedRanges.empty() && options.targetElementId>0 && options.startLength>0. && options.endLength>0.){
            const auto* element=baseModel.findElement(options.targetElementId);
            if(element && isDrivenContinuousType1Cable(*element)){
                const double original=element->restLength>0.?element->restLength:baseModel.lineElementLengthPrecise(*element);
                resolvedRanges.push_back({element->id,1,options.startLength-original,options.endLength-original,1,options.stepCount});
            }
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
        baseSettings.contactOptions=options.contactOptions;
        baseSettings.resolvedContactOptions=true;
    }
    SolverTables baseTables = FormFindingModelBuilder::build(baseModel,baseSettings);
    if (options.dynamicDrive.value("enabled").toBool()) {
        // A revolute link can have only its two axial sites in the
        // constraint table. Keep its other active sites in the mass
        // distribution, or its axial moment of inertia would vanish.
        for (const auto& body:baseTables.bodyRecords) {
            if (body.solverType==0 || body.ownedSubnodeIds.size()<2) continue;
            const auto* node=baseModel.findGeneralizedNode(body.nodeId);
            if (node) for (const auto& point:node->subnodes)
                if(point.active) baseSettings.additionalReferencedSubnodeIds.push_back(point.id);
        }
        if (!baseSettings.additionalReferencedSubnodeIds.empty())
            baseTables = FormFindingModelBuilder::build(baseModel,baseSettings);
    }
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
    Vector currentGuess = rebaseStateToTables(baseResult, baseTables);
    const bool frictionEnabled = (lineDriven || supportDriven) &&
        gt::analysis::normalizedStaticFrictionMode(options.frictionMode) == QStringLiteral("enabled");
    if (frictionEnabled && !(options.globalFrictionMu >= 0.0)) {
        throw std::runtime_error("Driven friction mode requires a non-negative global friction coefficient.");
    }
    std::shared_ptr<SlidingCableLaw> sliding;
    if(frictionEnabled){
        sliding=std::make_shared<SlidingCableLaw>(baseTables,&baseModel,options.globalFrictionMu);
        if(sliding->empty())throw std::invalid_argument("当前模型没有可滑移的连续索。");
    }
    result.steps.reserve(primaryLengthValues.size());
    // Only scalar gas targets change along this history. This cache is local
    // to the unchanged base model and is never shared with another task.
    const bool volumeHistory = airDriven && !airPressureDriven && !timed;
    SealedGasDriveCache gasCache;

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
        QString materialFailure;
        {
            if(sliding && lineDriven){
                for(size_t i=0;i<options.drivenElementRanges.size();++i){
                    const auto& range=options.drivenElementRanges[i];
                    if(sliding->contains(range.elementId))
                        sliding->prescribe(range.elementId,range.segmentIndex,stepTargetDeltas.at(i));
                }
            }
            FormFindingOptions tableOptions;
            tableOptions.includeRigidContact=autoContact;
            tableOptions.contactOptions=options.contactOptions;
            tableOptions.resolvedContactOptions=true;
            if (timed) tableOptions.additionalReferencedSubnodeIds=baseSettings.additionalReferencedSubnodeIds;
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
            if ((!supportDriven || timed) && !(volumeHistory && gasCache.gas)) {
                const SolverTables stepTables = FormFindingModelBuilder::build(workingModel, tableOptions);
                if (stepTables.elementTable.rows() != baseTables.elementTable.rows()
                    || stepTables.nodeTable.rows() != baseTables.nodeTable.rows()
                    || stepGuess.size() <= 0) {
                    stepGuess = rebaseStateToTables(baseResult, stepTables);
                } else {
                    std::shared_ptr<SealedGas> gas;
                    const auto system = buildSplitSystem(stepTables, gas);
                    if (stepGuess.size() != system.unknownNumber)
                        stepGuess = rebaseStateToTables(baseResult, stepTables);
                }
            }

            FormFindingOptions stepOptions = buildStepOptions(options, stepGuess);
            stepOptions.slidingLaw=sliding;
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
                try {
                    stepResult = volumeHistory
                        ? solveInflationStep(workingModel, stepOptions, gasCache)
                        : FormFindingService::run(workingModel, stepOptions);
                } catch (const CableStockError& error) {
                    if (timed || !sliding || !lineDriven) throw;
                    materialFailure = QString::fromUtf8(error.what());
                    stepResult.exitFlag = 0;
                    break;
                }
                if(sliding && stepResult.exitFlag>0){
                    sliding->commit(stepResult.solution);
                    sliding->applyForces(stepResult);
                }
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
                                        deltaSequences,supportUnitDirections,sliding);
        }
        const double residualNorm = materialFailure.isEmpty()
            ? convergenceResidualRmsNorm(stepResult) : std::numeric_limits<double>::infinity();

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
        if (materialFailure.isEmpty())
            step.formFindingResult = gt::analysis::makeRuntimeResultFrame(stepResult);
        // Transient chambers and the complete triangulation are not retained
        // in compact frames. Keep their applied nodal forces with the step.
        if (step.success && !stepResult.tables.inflationLoadRecords.empty())
            appendPressureFrameForces(stepResult,step.formFindingResult.frameForces);
        step.previewModel = std::move(stepPreviewModel);
        if (sliding && step.success) step.frictionContacts=sliding->records();
        step.message = QStringLiteral("RMS residual %1").arg(residualNorm, 0, 'e', 3);

        const bool stepConverged = stepResult.exitFlag > 0;
        if (stepConverged) {
            currentGuess = stepResult.solution;
            ++result.completedStepCount;
        } else if (stepResult.exitFlag == -2) {
            result.stoppedByUser = true;
            step.success = false;
            step.message =
                QStringLiteral("Stopped: last state saved | RMS residual %1").arg(residualNorm, 0, 'e', 3);
        } else {
            step.success = false;
            step.message = materialFailure.isEmpty()
                ? QStringLiteral("Skipped: no convergence | RMS residual %1").arg(residualNorm, 0, 'e', 3)
                : QStringLiteral("Skipped: %1").arg(materialFailure);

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
