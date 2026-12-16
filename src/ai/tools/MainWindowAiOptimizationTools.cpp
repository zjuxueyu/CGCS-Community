#include "MainWindow.h"

#include "util/ExceptionText.h"

#include "ai/tools/AiToolSharedHelpers.h"

#include "ai/AiToolHelpers.h"
#include "analysis/SectionOptimizationService.h"
#include "dialogs/SectionOptimizationMonitorDialog.h"
#include "model/FormFindingResultApplier.h"
#include "model/MembraneDirectionFieldService.h"
#include "model/RealJointBuilder.h"
#include "model/SectionLibraryService.h"
#include "optimization/StructuralOptimizationStorage.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QPointer>
#include <QRegularExpression>
#include <QSet>

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace {

QJsonObject circularTubeSectionParameters(const QJsonObject& section) {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
    double outerDiameter = section.value(QStringLiteral("outerDiameter_m")).toDouble(0.0);
    if (!(outerDiameter > 0.0)) {
        outerDiameter = section.value(QStringLiteral("outerDiameterMm")).toDouble(0.0) * 1.0e-3;
    }
    double thickness = section.value(QStringLiteral("thickness_m")).toDouble(0.0);
    if (!(thickness > 0.0)) {
        thickness = section.value(QStringLiteral("thicknessMm")).toDouble(0.0) * 1.0e-3;
    }
    double innerDiameter = section.value(QStringLiteral("innerDiameter_m")).toDouble(-1.0);
    if (!(innerDiameter >= 0.0)) {
        innerDiameter = std::max(0.0, outerDiameter - 2.0 * thickness);
    }
    parameters.insert(QStringLiteral("outerDiameter"), std::max(0.0, outerDiameter));
    parameters.insert(QStringLiteral("innerDiameter"), std::clamp(innerDiameter, 0.0, std::max(0.0, outerDiameter)));
    return parameters;
}

QJsonObject circularSolidSectionParametersFromArea(double area) {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
    const double diameter = area > 0.0 && std::isfinite(area)
                                ? std::sqrt(4.0 * area / 3.14159265358979323846)
                                : 0.0;
    parameters.insert(QStringLiteral("outerDiameter"), diameter);
    parameters.insert(QStringLiteral("innerDiameter"), 0.0);
    return parameters;
}

gt::math::Matrix diagonalMatrix(int size, double diagonalValue) {
    if (size <= 0) {
        return gt::math::Matrix();
    }
    gt::math::Matrix matrix = gt::math::Matrix::Zero(size, size);
    for (int i = 0; i < size; ++i) {
        matrix(i, i) = diagonalValue;
    }
    return matrix;
}

} // namespace

void MainWindow::registerAiOptimizationTools() {
    auto toIntVector = [](const QJsonArray& array) {
        return gt::ai::tools::intVectorFromJsonArray(array);
    };
    auto toIdJsonArray = [](const std::vector<int>& values) {
        return gt::ai::tools::intContainerToJson(values);
    };
    auto applySolverOptionsFromJson = [](auto& options, const QJsonObject& object) {
        gt::ai::tools::applySolverOptionsFromJson(options, object);
    };
    auto finishStructuralMutation = [this]() {
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
    };

    auto initialStrainPreservingLineAxialRigidity =
        [this](const gt::model::Element& element, double newElasticModulus, double newArea) -> std::optional<double> {
            if (element.analysisType != 1
                || !std::isfinite(newElasticModulus)
                || !std::isfinite(newArea)
                || newElasticModulus <= 0.0
                || newArea <= 0.0) {
                return std::nullopt;
            }
            const double currentLength = guiModel_.sequenceLengthPrecise(element.subnodeIds);
            const double currentInitialStrain =
                gt::model::initialStrainFromRestLength(currentLength, element.restLength);
            if (!std::isfinite(currentInitialStrain)) {
                return std::nullopt;
            }
            const double oldElasticModulus =
                (std::isfinite(element.elasticModulus) && element.elasticModulus > 0.0)
                    ? element.elasticModulus
                    : 0.0;
            const double oldArea =
                (std::isfinite(element.area) && element.area > 0.0)
                    ? element.area
                    : 0.0;
            const double oldAxialRigidity =
                (oldElasticModulus > 0.0 && oldArea > 0.0)
                    ? oldElasticModulus * oldArea
                    : ((std::isfinite(element.stiffness) && element.stiffness > 0.0)
                           ? element.stiffness
                           : 0.0);
            const double newAxialRigidity = newElasticModulus * newArea;
            if (!std::isfinite(oldAxialRigidity)
                || !std::isfinite(newAxialRigidity)
                || oldAxialRigidity <= 0.0
                || newAxialRigidity <= 0.0) {
                return std::nullopt;
            }
            const double preservedValue = oldAxialRigidity * currentInitialStrain;
            const double newInitialStrain = preservedValue / newAxialRigidity;
            if (!std::isfinite(newInitialStrain) || newInitialStrain <= -1.0) {
                return std::nullopt;
            }
            return newInitialStrain;
        };
    auto loadCasesFromJson = [](const QJsonObject& parameters) {
        auto applyLoadFactors =
            [](gt::analysis::SectionOptimizationService::LoadCase* loadCase,
               const QJsonObject& object) {
                if (loadCase == nullptr) {
                    return;
                }
                const QJsonArray factorArray = object.value(QStringLiteral("loadFactors")).toArray();
                QSet<int> ids;
                for (const QJsonValue& factorValue : factorArray) {
                    const QJsonObject factorObject = factorValue.toObject();
                    const int loadGroupId = factorObject.value(QStringLiteral("loadGroupId")).toInt(0);
                    const double factor = factorObject.value(QStringLiteral("factor")).toDouble(1.0);
                    if (loadGroupId <= 0 || ids.contains(loadGroupId)) {
                        continue;
                    }
                    ids.insert(loadGroupId);
                    loadCase->loadFactors.push_back({loadGroupId, factor});
                }
            };
        std::vector<gt::analysis::SectionOptimizationService::LoadCase> loadCases;
        const QJsonArray array = parameters.value(QStringLiteral("loadCases")).toArray();
        loadCases.reserve(static_cast<std::size_t>(array.size()));
        for (const QJsonValue& value : array) {
            const QJsonObject object = value.toObject();
            gt::analysis::SectionOptimizationService::LoadCase loadCase;
            loadCase.name = object.value(QStringLiteral("name")).toString();
            applyLoadFactors(&loadCase, object);
            if (!loadCase.loadFactors.empty()) {
                loadCases.push_back(std::move(loadCase));
            }
        }
        return loadCases;
    };
    // Structural optimization takes load combinations in the
    // section.optimize_full_stress format, loadCases [{name, loadFactors:
    // [{loadGroupId, factor}]}]; any other form is refused with a message.
    auto combinationLoadCasesFromJson = [this]<typename LoadCase>(const QString& toolName,
                                                                  const QJsonObject& parameters,
                                                                  std::vector<LoadCase>* loadCases) -> QString {
        for (const QString& key : {QStringLiteral("activeLoadGroupIds"),
                                   QStringLiteral("loadFactors"),
                                   QStringLiteral("loadFactor"),
                                   QStringLiteral("factor"),
                                   QStringLiteral("loadCaseName")}) {
            if (parameters.contains(key)) {
                return QStringLiteral("%1 的工况必须使用 loadCases [{name,loadFactors:[{loadGroupId,factor}]}]，不接受顶层 %2。")
                    .arg(toolName, key);
            }
        }
        QSet<int> existingGroupIds;
        for (const gt::model::LoadGroup& group : guiModel_.loadGroups()) {
            existingGroupIds.insert(group.id);
        }
        const QJsonArray array = parameters.value(QStringLiteral("loadCases")).toArray();
        for (int caseIndex = 0; caseIndex < array.size(); ++caseIndex) {
            const QJsonObject object = array.at(caseIndex).toObject();
            if (object.contains(QStringLiteral("activeLoadGroupIds"))
                || object.contains(QStringLiteral("factor"))
                || object.contains(QStringLiteral("loadFactor"))) {
                return QStringLiteral("loadCases[%1] 必须使用 loadFactors [{loadGroupId,factor}]，不要使用 activeLoadGroupIds/factor/loadFactor。")
                    .arg(caseIndex);
            }
            LoadCase loadCase;
            loadCase.name = object.value(QStringLiteral("name")).toString(QStringLiteral("工况 %1").arg(caseIndex + 1));
            QSet<int> usedGroupIds;
            for (const QJsonValue& factorValue : object.value(QStringLiteral("loadFactors")).toArray()) {
                const QJsonObject factorObject = factorValue.toObject();
                const int loadGroupId = factorObject.value(QStringLiteral("loadGroupId")).toInt(0);
                const double factor = factorObject.value(QStringLiteral("factor")).toDouble(1.0);
                if (!existingGroupIds.contains(loadGroupId)) {
                    return QStringLiteral("loadCases[%1] 引用了不存在的荷载组 %2。").arg(caseIndex).arg(loadGroupId);
                }
                if (usedGroupIds.contains(loadGroupId) || !std::isfinite(factor)) {
                    return QStringLiteral("loadCases[%1] 中荷载组 %2 重复或系数无效。").arg(caseIndex).arg(loadGroupId);
                }
                usedGroupIds.insert(loadGroupId);
                loadCase.loadFactors.push_back({loadGroupId, factor});
            }
            if (loadCase.loadFactors.empty()) {
                return QStringLiteral("loadCases[%1] 的 loadFactors 不能为空。").arg(caseIndex);
            }
            loadCases->push_back(std::move(loadCase));
        }
        return QString();
    };
    auto combinationLoadCasesToJson = []<typename LoadCase>(const std::vector<LoadCase>& loadCases) {
        QJsonArray array;
        for (const LoadCase& loadCase : loadCases) {
            QJsonArray factors;
            for (const auto& loadFactor : loadCase.loadFactors) {
                factors.push_back(QJsonObject{{QStringLiteral("loadGroupId"), loadFactor.loadGroupId},
                                              {QStringLiteral("factor"), loadFactor.factor}});
            }
            array.push_back(QJsonObject{{QStringLiteral("name"), loadCase.name},
                                        {QStringLiteral("loadFactors"), factors}});
        }
        return array;
    };
    // The structural optimizer's three objectives; the removed stress-ratio
    // and axial-force objectives are refused rather than silently ignored.
    auto optimizationObjectiveError = [](const QString& toolName, const QJsonObject& parameters) {
        static const QStringList objectiveKeys = {QStringLiteral("displacementNorm"),
                                                  QStringLiteral("maxDisplacement"),
                                                  QStringLiteral("forceUniformity")};
        static const QStringList removedKeys = {QStringLiteral("lineAllowableStress"),
                                                QStringLiteral("beamAllowableStress"),
                                                QStringLiteral("maxStressRatio")};
        QStringList unknown;
        const QJsonObject objectives = parameters.value(QStringLiteral("objectives")).toObject();
        for (const QString& key : objectives.keys()) {
            if (!objectiveKeys.contains(key)) {
                unknown.push_back(key);
            }
        }
        for (const QString& key : removedKeys) {
            if (parameters.contains(key)) {
                unknown.push_back(key);
            }
        }
        if (unknown.isEmpty()) {
            return QString();
        }
        return QStringLiteral("%1 不支持 %2。优化目标只有 displacementNorm（整体变形）、maxDisplacement（最大位移）和 forceUniformity（索力均匀性）。")
            .arg(toolName, unknown.join(QStringLiteral(", ")));
    };
    auto ensureEquilibriumDesignedModelForSectionOptimization = [this]() -> bool {
        if (designedModel() != nullptr
            && !isDesignedModelModellingBaseline()
            && hasAnalysisReadyDesignedModel()) {
            return true;
        }

        ensureParameterWorkflow();
        const int equilibriumIdx = gt::design::findStepIndex(parameterDesignState_, QStringLiteral("equilibrium"));
        if (equilibriumIdx >= 0
            && parameterDesignState_.tasks[equilibriumIdx].hasFormFindingResult
            && gt::design::normalizedTaskStatus(parameterDesignState_.tasks[equilibriumIdx].runtimeStatus)
                   == QStringLiteral("completed")
            && hasDesignedModelForWorkflow(QStringLiteral("parameter"))
            && designedModel() != nullptr
            && !isDesignedModelModellingBaseline()) {
            return true;
        }
        gt::design::ParameterDesignTask* equilibriumTask = nullptr;
        if (equilibriumIdx >= 0) {
            equilibriumTask = &parameterDesignState_.tasks[equilibriumIdx];
        }
        if (equilibriumTask == nullptr) {
            return false;
        }
        return executeParameterFormFindingTask(*equilibriumTask);
    };
    auto applyOptimizedSectionsToModellingModel =
        [this, initialStrainPreservingLineAxialRigidity](
            const gt::model::GuiModel& optimizedModel,
            const gt::analysis::SectionOptimizationService::Result& result) {
            int updatedBeamCount = 0;
            int updatedLineCount = 0;
            QSet<int> changedBeamIds;
            QSet<int> changedLineIds;
            QHash<int, QString> beamSectionNames;
            QHash<int, QString> lineSectionNames;
            QHash<int, QJsonObject> beamSectionParameters;
            QHash<int, QJsonObject> lineSectionParameters;
            const auto collectAssignment = [&beamSectionNames, &lineSectionNames](
                                               const gt::analysis::SectionOptimizationService::ApplyAction& action) {
                if (action.targetId <= 0 || action.sectionName.trimmed().isEmpty()) {
                    return;
                }
                if (action.targetKind == QStringLiteral("beam")) {
                    beamSectionNames.insert(action.targetId, action.sectionName.trimmed());
                } else if (action.targetKind == QStringLiteral("line")) {
                    lineSectionNames.insert(action.targetId, action.sectionName.trimmed());
                }
            };
            const auto collectSectionParameters = [&beamSectionParameters, &lineSectionParameters](
                                                      const gt::analysis::SectionOptimizationService::ApplyAction& action) {
                if (action.targetId <= 0 || action.section.isEmpty()) {
                    return;
                }
                if (action.targetKind == QStringLiteral("beam")) {
                    beamSectionParameters.insert(action.targetId, circularTubeSectionParameters(action.section));
                } else if (action.targetKind == QStringLiteral("line")) {
                    const bool cableSection = action.section.contains(QStringLiteral("breakingForce_N"))
                                              || action.section.contains(QStringLiteral("equivalentDiameter_m"));
                    lineSectionParameters.insert(action.targetId,
                                                 cableSection
                                                     ? circularSolidSectionParametersFromArea(
                                                           action.section.value(QStringLiteral("area_m2")).toDouble())
                                                     : circularTubeSectionParameters(action.section));
                }
            };
            if (!result.finalActions.empty()) {
                for (const gt::analysis::SectionOptimizationService::ApplyAction& action : result.finalActions) {
                    collectAssignment(action);
                    collectSectionParameters(action);
                }
            } else if (!result.iterations.empty()) {
                for (const gt::analysis::SectionOptimizationService::ApplyAction& action : result.iterations.back().actions) {
                    collectAssignment(action);
                    collectSectionParameters(action);
                }
            }
            for (const gt::analysis::SectionOptimizationService::Iteration& iteration : result.iterations) {
                for (const gt::analysis::SectionOptimizationService::ApplyAction& action : iteration.actions) {
                    if (!action.changed || action.targetId <= 0) {
                        continue;
                    }
                    if (action.targetKind == QStringLiteral("beam")) {
                        changedBeamIds.insert(action.targetId);
                    } else if (action.targetKind == QStringLiteral("line")) {
                        changedLineIds.insert(action.targetId);
                    }
                }
            }

            for (int beamId : changedBeamIds) {
                const gt::model::BeamElement* optimizedBeam = optimizedModel.findBeamElement(beamId);
                if (optimizedBeam == nullptr || guiModel_.findBeamElement(beamId) == nullptr) {
                    continue;
                }
                gt::model::BeamElementBatchUpdate update;
                update.overwriteElasticModulus = true;
                update.elasticModulus = optimizedBeam->elasticModulus;
                update.overwriteArea = true;
                update.area = optimizedBeam->area;
                update.overwriteInertiaY = true;
                update.inertiaY = optimizedBeam->inertiaY;
                update.overwriteInertiaZ = true;
                update.inertiaZ = optimizedBeam->inertiaZ;
                update.overwriteTorsionConstant = true;
                update.torsionConstant = optimizedBeam->torsionConstant;
                update.overwriteDensity = true;
                update.density = optimizedBeam->density;
                update.overwriteSection = beamSectionNames.contains(beamId);
                update.sectionLibraryKind = QStringLiteral("circular");
                update.sectionName = beamSectionNames.value(beamId, optimizedBeam->sectionName);
                update.sectionParameters = beamSectionParameters.value(beamId, optimizedBeam->sectionParameters);
                int failed = 0;
                const int updated = guiModel_.updateBeamElementsBatch({beamId}, update, &failed);
                updatedBeamCount += updated;
                if (updated > 0 && beamSectionNames.contains(beamId)) {
                    guiModel_.setBeamElementSection(beamId,
                                                    QStringLiteral("circular"),
                                                    beamSectionNames.value(beamId, optimizedBeam->sectionName),
                                                    beamSectionParameters.value(beamId, optimizedBeam->sectionParameters));
                }
            }
            for (auto it = beamSectionNames.constBegin(); it != beamSectionNames.constEnd(); ++it) {
                if (!changedBeamIds.contains(it.key())) {
                    const gt::model::BeamElement* optimizedBeam = optimizedModel.findBeamElement(it.key());
                    guiModel_.setBeamElementSection(it.key(),
                                                    QStringLiteral("circular"),
                                                    it.value(),
                                                    beamSectionParameters.value(
                                                        it.key(),
                                                        optimizedBeam != nullptr
                                                            ? optimizedBeam->sectionParameters
                                                            : QJsonObject()));
                }
            }

            for (int elementId : changedLineIds) {
                const gt::model::Element* optimizedElement = optimizedModel.findElement(elementId);
                const gt::model::Element* modellingElement = guiModel_.findElement(elementId);
                if (optimizedElement == nullptr || !gt::model::isLineElement(*optimizedElement)
                    || modellingElement == nullptr) {
                    continue;
                }
                gt::model::LineElementBatchUpdate update;
                update.overwriteElasticModulus = true;
                update.elasticModulus = optimizedElement->elasticModulus;
                update.overwriteArea = true;
                update.area = optimizedElement->area;
                update.overwriteDensity = true;
                update.density = optimizedElement->density;
                update.overwriteSection = lineSectionNames.contains(elementId);
                update.sectionLibraryKind = QStringLiteral("circular");
                update.sectionName = lineSectionNames.value(elementId, optimizedElement->sectionName);
                update.sectionParameters = lineSectionParameters.value(elementId, optimizedElement->sectionParameters);
                if (modellingElement->analysisType == 1) {
                    const std::optional<double> newInitialStrain =
                        initialStrainPreservingLineAxialRigidity(*modellingElement,
                                                                 update.elasticModulus,
                                                                 update.area);
                    if (!newInitialStrain.has_value()) {
                        continue;
                    }
                    update.overwriteInitialStrain = true;
                    update.initialStrain = *newInitialStrain;
                }
                int failed = 0;
                const int updated = guiModel_.updateLineElementsBatch({elementId}, update, &failed);
                updatedLineCount += updated;
                if (updated > 0 && lineSectionNames.contains(elementId)) {
                    guiModel_.setLineElementSection(elementId,
                                                    QStringLiteral("circular"),
                                                    lineSectionNames.value(elementId, optimizedElement->sectionName),
                                                    lineSectionParameters.value(elementId, optimizedElement->sectionParameters));
                }
            }
            for (auto it = lineSectionNames.constBegin(); it != lineSectionNames.constEnd(); ++it) {
                if (!changedLineIds.contains(it.key())) {
                    const gt::model::Element* optimizedElement = optimizedModel.findElement(it.key());
                    guiModel_.setLineElementSection(it.key(),
                                                    QStringLiteral("circular"),
                                                    it.value(),
                                                    lineSectionParameters.value(
                                                        it.key(),
                                                        optimizedElement != nullptr
                                                            ? optimizedElement->sectionParameters
                                                            : QJsonObject()));
                }
            }

            return QPair<int, int>(updatedBeamCount, updatedLineCount);
        };
    auto sectionOptimizationSummaryToJson =
        [](const gt::analysis::SectionOptimizationService::Result& result) {
            QJsonObject summary;
            summary.insert(QStringLiteral("ok"), result.ok);
            summary.insert(QStringLiteral("message"), result.message);
            summary.insert(QStringLiteral("stopReason"), result.stopReason);
            summary.insert(QStringLiteral("oscillationDetected"), result.oscillationDetected);
            summary.insert(QStringLiteral("oscillationDetectedAtIteration"), result.oscillationDetectedAtIteration);
            summary.insert(QStringLiteral("oscillationRepeatedIteration"), result.oscillationRepeatedIteration);
            summary.insert(QStringLiteral("oscillationDetectionWindow"), result.oscillationDetectionWindow);
            summary.insert(QStringLiteral("alternateIncreaseDecreaseUpdates"),
                           result.alternateIncreaseDecreaseUpdates);
            summary.insert(QStringLiteral("increaseTargetUtilization"), result.increaseTargetUtilization);
            summary.insert(QStringLiteral("decreaseTargetUtilization"), result.decreaseTargetUtilization);
            summary.insert(QStringLiteral("iterationCount"), static_cast<int>(result.iterations.size()));

            const std::vector<gt::analysis::SectionOptimizationService::ApplyAction>* actions = nullptr;
            if (!result.finalActions.empty()) {
                actions = &result.finalActions;
            } else if (!result.iterations.empty()) {
                actions = &result.iterations.back().actions;
            }

            QJsonArray changedActions;
            QJsonObject sectionCounts;
            int totalCount = 0;
            int finalChangedCount = 0;
            int finalBeamChangedCount = 0;
            int finalLineChangedCount = 0;
            int finalIncreasedSectionCount = 0;
            int finalDecreasedSectionCount = 0;
            int changedCount = 0;
            int beamCount = 0;
            int lineCount = 0;
            int increasedSectionCount = 0;
            int decreasedSectionCount = 0;
            double maxUtilization = 0.0;
            double utilizationSum = 0.0;
            int utilizationCount = 0;
            int omittedChangedActionCount = 0;
            int everChangedBeamCount = 0;
            int everChangedLineCount = 0;
            std::set<QPair<QString, int>> everChangedTargets;
            constexpr int kMaxChangedActionsInSummary = 200;
            if (actions != nullptr) {
                totalCount = static_cast<int>(actions->size());
                for (const gt::analysis::SectionOptimizationService::ApplyAction& action : *actions) {
                    const bool isBeam = action.targetKind == QStringLiteral("beam");
                    const bool isLine = action.targetKind == QStringLiteral("line");
                    if (isBeam) {
                        ++beamCount;
                    } else if (isLine) {
                        ++lineCount;
                    }
                    if (action.changed) {
                        ++finalChangedCount;
                        if (isBeam) {
                            ++finalBeamChangedCount;
                        } else if (isLine) {
                            ++finalLineChangedCount;
                        }
                        if (action.sectionAreaChange > 0) {
                            ++finalIncreasedSectionCount;
                        } else if (action.sectionAreaChange < 0) {
                            ++finalDecreasedSectionCount;
                        }
                    }
                    if (!action.sectionName.trimmed().isEmpty()) {
                        const QString key = QStringLiteral("%1:%2")
                                                .arg(action.targetKind, action.sectionName.trimmed());
                        sectionCounts.insert(key, sectionCounts.value(key).toInt(0) + 1);
                    }
                    if (std::isfinite(action.utilization)) {
                        maxUtilization = std::max(maxUtilization, action.utilization);
                        utilizationSum += action.utilization;
                        ++utilizationCount;
                    }
                }
            }
            for (const gt::analysis::SectionOptimizationService::Iteration& iteration : result.iterations) {
                for (const gt::analysis::SectionOptimizationService::ApplyAction& action : iteration.actions) {
                    if (!action.changed) {
                        continue;
                    }
                    const bool isBeam = action.targetKind == QStringLiteral("beam");
                    const bool isLine = action.targetKind == QStringLiteral("line");
                    ++changedCount;
                    if (action.sectionAreaChange > 0) {
                        ++increasedSectionCount;
                    } else if (action.sectionAreaChange < 0) {
                        ++decreasedSectionCount;
                    }
                    const QPair<QString, int> targetKey(action.targetKind, action.targetId);
                    const bool firstChangeForTarget = everChangedTargets.insert(targetKey).second;
                    if (firstChangeForTarget) {
                        if (isBeam) {
                            ++everChangedBeamCount;
                        } else if (isLine) {
                            ++everChangedLineCount;
                        }
                    }
                    if (changedActions.size() < kMaxChangedActionsInSummary) {
                        QJsonObject item;
                        item.insert(QStringLiteral("iteration"), iteration.index);
                        item.insert(QStringLiteral("targetKind"), action.targetKind);
                        item.insert(QStringLiteral("targetId"), action.targetId);
                        item.insert(QStringLiteral("sectionName"), action.sectionName);
                        item.insert(QStringLiteral("utilization"), action.utilization);
                        item.insert(QStringLiteral("demandForce"), action.demandForce);
                        item.insert(QStringLiteral("demandMoment"), action.demandMoment);
                        item.insert(QStringLiteral("sectionAreaChange"), action.sectionAreaChange);
                        changedActions.push_back(item);
                    } else {
                        ++omittedChangedActionCount;
                    }
                }
            }

            summary.insert(QStringLiteral("totalTargets"), totalCount);
            summary.insert(QStringLiteral("changedTargets"), changedCount);
            summary.insert(QStringLiteral("unchangedTargets"), std::max(0, totalCount - static_cast<int>(everChangedTargets.size())));
            summary.insert(QStringLiteral("beamTargets"), beamCount);
            summary.insert(QStringLiteral("lineTargets"), lineCount);
            summary.insert(QStringLiteral("changedBeams"), everChangedBeamCount);
            summary.insert(QStringLiteral("changedLineElements"), everChangedLineCount);
            summary.insert(QStringLiteral("increasedSections"), increasedSectionCount);
            summary.insert(QStringLiteral("decreasedSections"), decreasedSectionCount);
            summary.insert(QStringLiteral("everChangedTargets"), static_cast<int>(everChangedTargets.size()));
            summary.insert(QStringLiteral("everChangedBeams"), everChangedBeamCount);
            summary.insert(QStringLiteral("everChangedLineElements"), everChangedLineCount);
            summary.insert(QStringLiteral("totalChangeActions"), changedCount);
            summary.insert(QStringLiteral("finalIterationChangedTargets"), finalChangedCount);
            summary.insert(QStringLiteral("finalIterationUnchangedTargets"), totalCount - finalChangedCount);
            summary.insert(QStringLiteral("finalIterationChangedBeams"), finalBeamChangedCount);
            summary.insert(QStringLiteral("finalIterationChangedLineElements"), finalLineChangedCount);
            summary.insert(QStringLiteral("finalIterationIncreasedSections"), finalIncreasedSectionCount);
            summary.insert(QStringLiteral("finalIterationDecreasedSections"), finalDecreasedSectionCount);
            summary.insert(QStringLiteral("maxUtilization"), maxUtilization);
            summary.insert(QStringLiteral("meanUtilization"),
                           utilizationCount > 0 ? utilizationSum / static_cast<double>(utilizationCount) : 0.0);
            summary.insert(QStringLiteral("sectionCounts"), sectionCounts);
            summary.insert(QStringLiteral("changedActions"), changedActions);
            summary.insert(QStringLiteral("omittedChangedActions"), omittedChangedActionCount);
            return summary;
        };


    aiToolRegistry_.registerTool(
        {QStringLiteral("structure.optimize"),
         QStringLiteral("工程结构优化：在建模模型上联合优化节点形状变量（shapeVariables）与 type1 线单元预应力分组（prestressGroups），目标支持 displacementNorm/maxDisplacement/forceUniformity，结果存入工程结构优化窗口（applyBest=true 写回模型）。详细规则见 structural_optimization 指南。"),
         gt::ai::toolSchema(R"JSON({"properties":{"shapeVariables":{"type":"array","items":{"type":"object","required":["terms"],"properties":{"name":{"type":"string"},"lowerBound":{"type":"number","description":"m, <= 0"},"upperBound":{"type":"number","description":"m, >= 0"},"terms":{"type":"array","items":{"type":"object","required":["direction"],"properties":{"subnodeId":{"type":"integer","description":"a single node's subnode"},"nodeId":{"type":"integer","description":"a rigid body, translated as a whole; give subnodeId or nodeId"},"direction":{"type":"array","items":{"type":"number"},"description":"[x,y,z]"},"coefficient":{"type":"number"}}}}}}},"prestressGroups":{"type":"array","items":{"type":"object","required":["lineElementIds"],"properties":{"name":{"type":"string"},"lineElementIds":{"type":"array","items":{"type":"integer"}},"initialPrestress":{"type":"number","description":"N"},"lowerBound":{"type":"number","description":"N"},"upperBound":{"type":"number","description":"N"}}}},"lineElementIds":{"type":"array","items":{"type":"integer"},"description":"type1 elements, one prestress group each, when prestressGroups is omitted"},"loadCases":{"type":"array","items":{"type":"object","required":["loadFactors"],"properties":{"name":{"type":"string"},"loadFactors":{"type":"array","items":{"type":"object","required":["loadGroupId","factor"],"properties":{"loadGroupId":{"type":"integer"},"factor":{"type":"number"}}}}}}},"objectives":{"type":"object","properties":{"displacementNorm":{"type":["object","number","boolean"],"properties":{"weight":{"type":"number"},"limit":{"type":"number","description":"m"}}},"maxDisplacement":{"type":["object","number","boolean"],"properties":{"weight":{"type":"number"},"limit":{"type":"number","description":"m"}}},"forceUniformity":{"type":["object","number","boolean"],"properties":{"weight":{"type":"number"},"limit":{"type":"number","description":"变异系数，0.05 = 5%"}}}}},"lineElementIdsForUniformity":{"type":"array","items":{"type":"integer"}},"keepCableTension":{"type":"boolean"},"maxIterations":{"type":"integer"},"convergenceTolerance":{"type":"number","description":"目标相对下降量收敛容差"},"applyBest":{"type":"boolean"}},"type":"object"})JSON")},
        [this,
         toIntVector,
         combinationLoadCasesFromJson,
         combinationLoadCasesToJson,
         optimizationObjectiveError,
         applySolverOptionsFromJson](const QJsonObject& parameters) {
            using Service = gt::analysis::StructuralOptimizationService;
            using gt::optimization::StructuralOptimizationStorage;
            auto makeFailureResult = [](const QString& message, QJsonObject data = {}) {
                const QString normalizedMessage = message.trimmed().isEmpty()
                                                      ? QStringLiteral("Structural optimization failed without a detailed message.")
                                                      : message.trimmed();
                data.insert(QStringLiteral("failureMessage"), normalizedMessage);
                return gt::ai::ToolResult{false, normalizedMessage, data};
            };
            if (refuseSolveWhileConstructionRunning()) {
                return makeFailureResult(QStringLiteral("施工过程或工程结构优化正在计算，请等待其结束。"));
            }
            const QString objectiveError = optimizationObjectiveError(QStringLiteral("structure.optimize"), parameters);
            if (!objectiveError.isEmpty()) {
                return makeFailureResult(objectiveError);
            }
            std::vector<Service::LoadCase> loadCases;
            const QString loadCaseError =
                combinationLoadCasesFromJson(QStringLiteral("structure.optimize"), parameters, &loadCases);
            if (!loadCaseError.isEmpty()) {
                return makeFailureResult(loadCaseError);
            }

            Service::Options options = StructuralOptimizationStorage::optionsFromJson(parameters);
            options.name = QStringLiteral("工程结构优化");
            options.loadCases = std::move(loadCases);
            if (options.prestressGroups.empty()) {
                for (int id : toIntVector(parameters.value(QStringLiteral("lineElementIds")).toArray())) {
                    Service::PrestressGroup group;
                    group.name = QStringLiteral("单元%1").arg(id);
                    group.lineElementIds = {id};
                    options.prestressGroups.push_back(std::move(group));
                }
            }
            // Checked before the window replaces its baseline and result.
            if (options.shapeVariables.empty() && options.prestressGroups.empty()) {
                return makeFailureResult(
                    QStringLiteral("没有优化变量：需要 shapeVariables、prestressGroups 或 lineElementIds 至少一项。"));
            }
            if (parameters.value(QStringLiteral("objectives")).toObject().isEmpty()) {
                options.displacementNorm = {1.0, 0.0, false};
            }
            const auto active = [](const Service::ObjectiveConfig& config) { return config.weight > 0.0 || config.hasLimit; };
            const bool needsLoadCases =
                active(options.displacementNorm) || active(options.maxDisplacement) || options.keepCableTension;
            if (needsLoadCases && options.loadCases.empty()) {
                for (const gt::model::LoadGroup& group : guiModel_.loadGroups()) {
                    options.loadCases.push_back({group.name, {{group.id, 1.0}}});
                }
                if (options.loadCases.empty()) {
                    return makeFailureResult(QStringLiteral("没有可用工况。位移目标和 keepCableTension 需要 loadCases。"));
                }
            }
            options.maxIterations = std::clamp(parameters.value(QStringLiteral("maxIterations")).toInt(20), 1, 100);
            options.convergenceTolerance =
                parameters.value(QStringLiteral("convergenceTolerance")).toDouble(options.convergenceTolerance);
            options.applyBest = parameters.value(QStringLiteral("applyBest")).toBool(false);
            if (!parameters.contains(QStringLiteral("keepCableTension"))) {
                options.keepCableTension = parameters.value(QStringLiteral("keepLineTension")).toBool(false);
            }
            options.useSparseSensitivitySolve =
                parameters.value(QStringLiteral("useSparseSensitivitySolve")).toBool(true);
            options.formFindingOptions = optimizationSolverOptions();
            QJsonObject solverParameters = parameters;
            solverParameters.remove(QStringLiteral("maxIterations"));
            applySolverOptionsFromJson(options.formFindingOptions, solverParameters);
            options.staticOptions = options.formFindingOptions;
            options.formFindingOptions.considerLoads = false;
            options.staticOptions.considerLoads = true;
            const QJsonObject formFindingObject = parameters.value(QStringLiteral("formFinding")).toObject();
            if (!formFindingObject.isEmpty()) {
                applySolverOptionsFromJson(options.formFindingOptions, formFindingObject);
            }
            const QJsonObject staticObject = parameters.value(QStringLiteral("staticAnalysis")).toObject();
            if (!staticObject.isEmpty()) {
                applySolverOptionsFromJson(options.staticOptions, staticObject);
            }
            if (const gt::model::GuiModel* designModel = designedModel()) {
                if (!designModel->solutionGuess().values.empty()) {
                    options.initialSolutionGuess = designModel->solutionGuess();
                }
            }

            // Shown and stored exactly like a run started from the window's 运行 button.
            Service::Result result;
            bool stopped = false;
            QString startError;
            if (!runStructuralOptimizationInWindow(options, &result, &stopped, &startError)) {
                return makeFailureResult(startError);
            }

            QJsonObject data = result.toJson();
            data.insert(QStringLiteral("applied"), false);
            data.insert(QStringLiteral("loadCases"), combinationLoadCasesToJson(options.loadCases));
            if (stopped) {
                data.insert(QStringLiteral("stopReason"), QStringLiteral("user_cancelled"));
                data.insert(QStringLiteral("cancelled"), true);
                data.insert(QStringLiteral("errorCode"), QStringLiteral("user_cancelled"));
                data.insert(QStringLiteral("retryable"), false);
            }
            if (!result.ok) {
                return makeFailureResult(result.message, data);
            }
            if (options.applyBest) {
                QString message;
                if (!applyStructuralOptimizationInWindow(&message)) {
                    return makeFailureResult(message, data);
                }
                data.insert(QStringLiteral("applied"), true);
            }
            return gt::ai::ToolResult{true, result.message, data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("section.optimize_full_stress"),
         QStringLiteral("满应力截面选配：按静力工况包络迭代运行分析并选配梁/线单元截面写回建模模型（不调预应力，不用设计态）。须传 loadCases（含自重时把 self-weight 组 ID 写进 loadFactors）；支持 designCode=gb50017 规范校核与 enforceSymmetricSections 对称选配。详细规则见 full_stress_optimization 指南。"),
         gt::ai::toolSchema(R"JSON({"required":["loadCases"],"properties":{"targetScope":{"type":"string","enum":["all","beam","line","explicit"]},"beamElementIds":{"type":"array","items":{"type":"integer"},"description":"仅 targetScope=explicit"},"lineElementIds":{"type":"array","items":{"type":"integer"},"description":"仅 targetScope=explicit"},"loadCases":{"type":"array","items":{"type":"object","required":["loadFactors"],"properties":{"name":{"type":"string"},"loadFactors":{"type":"array","items":{"type":"object","required":["loadGroupId","factor"],"properties":{"loadGroupId":{"type":"integer"},"factor":{"type":"number"}}}}}}},"targetUtilization":{"type":"number"},"decreaseTargetUtilizationOffset":{"type":"number"},"conservatism":{"type":"number"},"maxIterations":{"type":"integer"},"detectSectionOscillation":{"type":"boolean"},"oscillationDetectionWindow":{"type":"integer"},"enforceSymmetricSections":{"type":"boolean"},"symmetryTolerance":{"type":"number"},"solverMaxIterations":{"type":"integer"},"solverAlgorithm":{"type":"string","enum":["improved_lm","damped_newton","lm_unit_damping","lm_membrane","lm","lm_x","lm_qr","broyden"]},"beamAllowableStress":{"type":"number","description":"Pa"},"lineAllowableStress":{"type":"number","description":"Pa"},"cableSafetyFactor":{"type":"number"},"includeBeamBending":{"type":"boolean"},"designCode":{"type":"string","enum":["none","gb50017"]},"effectiveLengthFactor":{"type":"number","description":"仅 designCode=gb50017"},"stabilityCurve":{"type":"string","enum":["a","b","c","d"]},"beamEffectiveLengthFactor":{"type":"number","description":"梁的计算长度系数 μ，<=0 沿用 effectiveLengthFactor；单层网壳面外取 1.6"},"steelGrade":{"type":"string","enum":["","Q235","Q355","Q390","Q420","Q460"],"description":"指定后 f、fy 按 GB 50017 表 4.4.1 随壁厚取值，覆盖允许应力"},"compressionSlendernessLimit":{"type":"number","description":"受压容许长细比，网架 180、单层网壳/桁架 150，0 不校核"},"tensionSlendernessLimit":{"type":"number","description":"受拉容许长细比，网架 300、单层网壳 250，0 不校核"},"checkLocalBuckling":{"type":"boolean","description":"校核圆管径厚比 D/t ≤ 100εk²，默认 true"},"applyFinalSections":{"type":"boolean"},"beamLibraryKeyword":{"type":"string"},"lineLibraryKind":{"type":"string","enum":["auto","cable","tube"]},"lineLibraryKeyword":{"type":"string"},"tubeFilters":{"type":"object"},"cableFilters":{"type":"object"}},"type":"object"})JSON")},
        [this,
         toIntVector,
         toIdJsonArray,
         loadCasesFromJson,
         applySolverOptionsFromJson,
         applyOptimizedSectionsToModellingModel,
         sectionOptimizationSummaryToJson,
         finishStructuralMutation](const QJsonObject& parameters) {
            auto makeFailureResult = [](const QString& message, const QJsonObject& targetSummary, QJsonObject data = {}) {
                QJsonObject mergedData = std::move(data);
                mergedData.insert(QStringLiteral("targetSummary"), targetSummary);
                const QString normalizedMessage = message.trimmed().isEmpty()
                                              ? QStringLiteral("No valid point loads were created.")
                                                      : message.trimmed();
                mergedData.insert(QStringLiteral("failureMessage"), normalizedMessage);
                return gt::ai::ToolResult{false, normalizedMessage, mergedData};
            };

            try {
                gt::analysis::SectionOptimizationService::Options options;
                options.beamElementIds = toIntVector(parameters.value(QStringLiteral("beamElementIds")).toArray());
                options.lineElementIds = toIntVector(parameters.value(QStringLiteral("lineElementIds")).toArray());
                QString targetScope =
                    parameters.value(QStringLiteral("targetScope")).toString(QStringLiteral("explicit")).trimmed().toLower();
                if (targetScope.isEmpty()) {
                    targetScope = QStringLiteral("explicit");
                }
                const QSet<QString> validTargetScopes{
                    QStringLiteral("all"),
                    QStringLiteral("beam"),
                    QStringLiteral("line"),
                    QStringLiteral("explicit")
                };
                if (!validTargetScopes.contains(targetScope)) {
                    QJsonObject targetSummary;
                    targetSummary.insert(QStringLiteral("targetScope"), targetScope);
                    return makeFailureResult(QStringLiteral("targetScope must be one of: all, beam, line, explicit."),
                                             targetSummary);
                }
                if (targetScope != QStringLiteral("explicit")) {
                    options.beamElementIds.clear();
                    options.lineElementIds.clear();
                }
                auto validateSectionLoadCases = [](const QJsonObject& object) {
                    if (object.contains(QStringLiteral("activeLoadGroupIds"))
                        || object.contains(QStringLiteral("loadFactors"))
                        || object.contains(QStringLiteral("loadFactor"))
                        || object.contains(QStringLiteral("factor"))) {
                        return QStringLiteral("section.optimize_full_stress 的工况必须使用 loadCases [{name,loadFactors:[{loadGroupId,factor}]}]。不接受顶层 activeLoadGroupIds/loadFactors/factor/loadFactor。");
                    }
                    const QJsonArray loadCases = object.value(QStringLiteral("loadCases")).toArray();
                    if (object.contains(QStringLiteral("loadCases")) && loadCases.isEmpty()) {
                        return QStringLiteral("loadCases must be a non-empty array when provided.");
                    }
                    for (int caseIndex = 0; caseIndex < loadCases.size(); ++caseIndex) {
                        const QJsonObject loadCase = loadCases.at(caseIndex).toObject();
                        if (loadCase.contains(QStringLiteral("activeLoadGroupIds"))
                            || loadCase.contains(QStringLiteral("loadFactor"))
                            || loadCase.contains(QStringLiteral("factor"))) {
                            return QStringLiteral("loadCases[%1] 必须使用 loadFactors [{loadGroupId,factor}]，不要使用 activeLoadGroupIds/factor/loadFactor。")
                                .arg(caseIndex);
                        }
                        const QJsonArray loadFactors = loadCase.value(QStringLiteral("loadFactors")).toArray();
                        if (loadFactors.isEmpty()) {
                            return QStringLiteral("loadCases[%1].loadFactors must be a non-empty array.")
                                .arg(caseIndex);
                        }
                        for (int factorIndex = 0; factorIndex < loadFactors.size(); ++factorIndex) {
                            const QJsonObject loadFactor = loadFactors.at(factorIndex).toObject();
                            if (loadFactor.contains(QStringLiteral("groupId"))) {
                                return QStringLiteral("loadCases[%1].loadFactors[%2] 必须使用 loadGroupId，不要使用 groupId。")
                                    .arg(caseIndex)
                                    .arg(factorIndex);
                            }
                            if (loadFactor.value(QStringLiteral("loadGroupId")).toInt(0) <= 0) {
                                return QStringLiteral("loadCases[%1].loadFactors[%2].loadGroupId 必须是正的荷载组 id。")
                                    .arg(caseIndex)
                                    .arg(factorIndex);
                            }
                        }
                    }
                    return QString();
                };
                const QString loadCaseError = validateSectionLoadCases(parameters);
                if (!loadCaseError.isEmpty()) {
                    QJsonObject targetSummary;
                    targetSummary.insert(QStringLiteral("targetScope"), targetScope);
                    return makeFailureResult(loadCaseError, targetSummary);
                }
                options.loadCases = loadCasesFromJson(parameters);
                options.conservatism = parameters.value(QStringLiteral("conservatism")).toDouble(1.0);
                options.targetUtilization = parameters.value(QStringLiteral("targetUtilization")).toDouble(0.85);
                options.decreaseTargetUtilizationOffset =
                    parameters.value(QStringLiteral("decreaseTargetUtilizationOffset")).toDouble(0.1);
                options.maxIterations = parameters.value(QStringLiteral("maxIterations")).toInt(20);
                options.detectSectionOscillation =
                    parameters.value(QStringLiteral("detectSectionOscillation")).toBool(true);
                options.oscillationDetectionWindow =
                    parameters.value(QStringLiteral("oscillationDetectionWindow")).toInt(6);
                options.alternateIncreaseDecreaseUpdates = false;
                options.designCode =
                    parameters.value(QStringLiteral("designCode")).toString(QStringLiteral("none"));
                options.effectiveLengthFactor =
                    parameters.value(QStringLiteral("effectiveLengthFactor")).toDouble(1.0);
                options.stabilityCurve =
                    parameters.value(QStringLiteral("stabilityCurve")).toString(QStringLiteral("b"));
                options.beamEffectiveLengthFactor =
                    parameters.value(QStringLiteral("beamEffectiveLengthFactor")).toDouble(0.0);
                options.steelGrade = parameters.value(QStringLiteral("steelGrade")).toString().trimmed();
                options.compressionSlendernessLimit =
                    parameters.value(QStringLiteral("compressionSlendernessLimit")).toDouble(180.0);
                options.tensionSlendernessLimit =
                    parameters.value(QStringLiteral("tensionSlendernessLimit")).toDouble(300.0);
                options.checkLocalBuckling =
                    parameters.value(QStringLiteral("checkLocalBuckling")).toBool(true);
                options.enforceSymmetricSections =
                    parameters.value(QStringLiteral("enforceSymmetricSections")).toBool(false);
                options.symmetryTolerance =
                    parameters.value(QStringLiteral("symmetryTolerance")).toDouble(0.0);
                options.beamAllowableStress =
                    parameters.value(QStringLiteral("beamAllowableStress")).toDouble(160.0e6);
                options.lineAllowableStress =
                    parameters.value(QStringLiteral("lineAllowableStress")).toDouble(160.0e6);
                options.cableSafetyFactor =
                    parameters.value(QStringLiteral("cableSafetyFactor")).toDouble(2.0);
                options.includeBeamBending =
                    parameters.value(QStringLiteral("includeBeamBending")).toBool(true);
                const bool hasBeamTargets = !options.beamElementIds.empty();
                const bool hasLineTargets = !options.lineElementIds.empty();
                if (targetScope == QStringLiteral("all")) {
                    options.optimizeBeams = true;
                    options.optimizeLineElements = true;
                } else if (targetScope == QStringLiteral("beam")) {
                    options.optimizeBeams = true;
                    options.optimizeLineElements = false;
                } else if (targetScope == QStringLiteral("line")) {
                    options.optimizeBeams = false;
                    options.optimizeLineElements = true;
                } else {
                    options.optimizeBeams = parameters.contains(QStringLiteral("optimizeBeams"))
                                                       ? parameters.value(QStringLiteral("optimizeBeams")).toBool(true)
                                                : (hasBeamTargets || (!hasBeamTargets && !hasLineTargets));
                    options.optimizeLineElements = parameters.contains(QStringLiteral("optimizeLineElements"))
                                                       ? parameters.value(QStringLiteral("optimizeLineElements")).toBool(true)
                                                       : (hasLineTargets || (!hasBeamTargets && !hasLineTargets));
                }
                options.applyFinalSections =
                    parameters.value(QStringLiteral("applyFinalSections")).toBool(true);
                options.beamLibraryKeyword =
                    parameters.value(QStringLiteral("beamLibraryKeyword")).toString(QStringLiteral("space_frame"));
                options.lineLibraryKind =
                    parameters.value(QStringLiteral("lineLibraryKind")).toString(QStringLiteral("auto"));
                options.lineLibraryKeyword =
                    parameters.value(QStringLiteral("lineLibraryKeyword")).toString(QStringLiteral("cable"));
                options.tubeFilters = parameters.value(QStringLiteral("tubeFilters")).toObject();
                options.cableFilters = parameters.value(QStringLiteral("cableFilters")).toObject();
                options.solverOptions = gt::analysis::defaultStaticOptions();
                QJsonObject solverParameters = parameters;
                solverParameters.remove(QStringLiteral("maxIterations"));
                applySolverOptionsFromJson(options.solverOptions, solverParameters);
                options.solverOptions.considerLoads = true;
                QJsonObject targetSummary;
                targetSummary.insert(QStringLiteral("targetScope"), targetScope);
                targetSummary.insert(QStringLiteral("requestedBeamElementIds"), toIdJsonArray(options.beamElementIds));
                targetSummary.insert(QStringLiteral("requestedLineElementIds"), toIdJsonArray(options.lineElementIds));
                targetSummary.insert(QStringLiteral("hasExplicitBeamTargets"), hasBeamTargets);
                targetSummary.insert(QStringLiteral("hasExplicitLineTargets"), hasLineTargets);
                targetSummary.insert(QStringLiteral("optimizeBeams"), options.optimizeBeams);
                targetSummary.insert(QStringLiteral("optimizeLineElements"), options.optimizeLineElements);
                targetSummary.insert(QStringLiteral("loadCaseCount"), static_cast<int>(options.loadCases.size()));
                targetSummary.insert(QStringLiteral("sectionMaxIterations"), options.maxIterations);
                targetSummary.insert(QStringLiteral("targetUtilization"), options.targetUtilization);
                targetSummary.insert(QStringLiteral("decreaseTargetUtilizationOffset"),
                                     options.decreaseTargetUtilizationOffset);
                targetSummary.insert(QStringLiteral("detectSectionOscillation"), options.detectSectionOscillation);
                targetSummary.insert(QStringLiteral("oscillationDetectionWindow"), options.oscillationDetectionWindow);
                targetSummary.insert(QStringLiteral("alternateIncreaseDecreaseUpdates"),
                                     options.alternateIncreaseDecreaseUpdates);
                targetSummary.insert(QStringLiteral("enforceSymmetricSections"), options.enforceSymmetricSections);
                targetSummary.insert(QStringLiteral("symmetryTolerance"), options.symmetryTolerance);
                targetSummary.insert(QStringLiteral("staticSolverMaxIterations"), options.solverOptions.maxIterations);
                targetSummary.insert(QStringLiteral("staticSolverAlgorithm"), options.solverOptions.solverAlgorithm);
                targetSummary.insert(QStringLiteral("staticAutoResidualTolerance"), options.solverOptions.autoResidualTolerance);
                targetSummary.insert(QStringLiteral("staticResidualTolerance"), options.solverOptions.residualTolerance);

                static const QStringList forbiddenKeys = {
                    QStringLiteral("scaleFactors"),
                    QStringLiteral("keepLineTension"),
                    QStringLiteral("applyBest"),
                    QStringLiteral("objectives"),
                    QStringLiteral("maxDisplacement"),
                    QStringLiteral("maxStressRatio"),
                    QStringLiteral("meanStressRatio"),
                    QStringLiteral("lineStressRatio"),
                    QStringLiteral("beamStressRatio"),
                    QStringLiteral("cableForceSpread"),
                    QStringLiteral("forceValue"),
                    QStringLiteral("initialStrain"),
                    QStringLiteral("restLength"),
                    QStringLiteral("alternateIncreaseDecreaseUpdates")
                };
                for (const QString& key : forbiddenKeys) {
                    if (parameters.contains(key)) {
                        return makeFailureResult(QStringLiteral("section.optimize_full_stress 不接受 %1。调整 initialStrain 请使用 structure.optimize。")
                                                     .arg(key),
                                                 targetSummary);
                    }
                }

                if (options.loadCases.empty()) {
                    for (const gt::model::LoadGroup& group : guiModel_.loadGroups()) {
                        gt::analysis::SectionOptimizationService::LoadCase loadCase;
                        loadCase.name = group.name;
                        loadCase.loadFactors.push_back({group.id, 1.0});
                        options.loadCases.push_back(std::move(loadCase));
                    }
                }
                if (options.loadCases.empty()) {
                    return makeFailureResult(QStringLiteral("没有可用工况。请提供 loadCases，并在其中使用 loadFactors [{loadGroupId,factor}]。"),
                                             targetSummary);
                }

                if (guiModel_.generalizedNodes().empty()) {
                    return makeFailureResult(QStringLiteral("Current model is empty."), targetSummary);
                }

                QPointer<SectionOptimizationMonitorDialog> monitor =
                    new SectionOptimizationMonitorDialog(this);
                monitor->setAttribute(Qt::WA_DeleteOnClose, true);
                monitor->resetMonitor();
                monitor->setTaskRunning(true);
                monitor->show();
                monitor->raise();
                monitor->activateWindow();
                QElapsedTimer monitorThrottle;
                monitorThrottle.start();
                options.monitorCallback =
                    [monitor, &monitorThrottle](const gt::analysis::SectionOptimizationService::MonitorSnapshot& snapshot) mutable {
                        if (monitor.isNull()) {
                            return;
                        }
                        const bool urgentPhase = snapshot.phase == QStringLiteral("failed")
                                                 || snapshot.phase == QStringLiteral("finished")
                                                 || snapshot.phase == QStringLiteral("iteration_complete")
                                                 || !snapshot.massPoints.empty();
                        if (!urgentPhase && monitorThrottle.isValid() && monitorThrottle.elapsed() < 80) {
                            return;
                        }
                        monitor->applySnapshot(snapshot);
                        QCoreApplication::processEvents();
                        monitorThrottle.restart();
                    };
                options.stopRequestedCallback = [monitor]() {
                    QCoreApplication::processEvents();
                    return !monitor.isNull() && monitor->stopRequested();
                };

                targetSummary.insert(QStringLiteral("modellingBeamElementCount"),
                                     static_cast<int>(guiModel_.beamElements().size()));
                targetSummary.insert(QStringLiteral("modellingLineElementCount"),
                                     static_cast<int>(guiModel_.elements().size()));
                targetSummary.insert(QStringLiteral("baselineModelKind"), QStringLiteral("modellingModel"));

                gt::model::GuiModel optimizedModel;
                gt::analysis::SectionOptimizationService::Result result =
                    gt::analysis::SectionOptimizationService::run(guiModel_, options, &optimizedModel);
                if (!monitor.isNull()) {
                    monitor->setFinished(result.ok, result.message);
                    if (result.ok) {
                        monitor->setDesignReport(result);
                    }
                }
                QJsonObject data = result.toJson();
                data.insert(QStringLiteral("targetSummary"), targetSummary);
                data.insert(QStringLiteral("optimizationSummary"), sectionOptimizationSummaryToJson(result));
                if (!monitor.isNull() && monitor->stopRequested()) {
                    data.insert(QStringLiteral("stopReason"), QStringLiteral("user_cancelled"));
                    data.insert(QStringLiteral("cancelled"), true);
                data.insert(QStringLiteral("errorCode"), QStringLiteral("user_cancelled"));
                data.insert(QStringLiteral("retryable"), false);
                }
                if (!result.ok) {
                    return makeFailureResult(result.message, targetSummary, data);
                }

                if (options.applyFinalSections) {
                    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                                  QStringLiteral("AI Full Stress Section Optimization"),
                                                  true)) {
                        data.insert(QStringLiteral("errorCode"), QStringLiteral("user_cancelled"));
                        data.insert(QStringLiteral("retryable"), false);
                        return makeFailureResult(QStringLiteral("操作已取消。"), targetSummary, data);
                    }
                    const QPair<int, int> updatedCounts =
                        applyOptimizedSectionsToModellingModel(optimizedModel, result);
                    clearViewportSelection();
                    finishStructuralMutation();
                    data.insert(QStringLiteral("applied"), true);
                    data.insert(QStringLiteral("appliedTo"), QStringLiteral("modellingModel"));
                    data.insert(QStringLiteral("updatedBeamElements"), updatedCounts.first);
                    data.insert(QStringLiteral("updatedLineElements"), updatedCounts.second);
                } else {
                    data.insert(QStringLiteral("applied"), false);
                }
                refreshSceneModelBindings();
                return gt::ai::ToolResult{true, result.message, data};
            } catch (const std::exception& ex) {
                QJsonObject targetSummary;
                targetSummary.insert(QStringLiteral("exceptionType"), QStringLiteral("std::exception"));
                targetSummary.insert(QStringLiteral("exceptionMessage"), gt::util::decodeExceptionText(ex.what()));
                return makeFailureResult(QStringLiteral("Section optimization threw an exception: %1")
                                             .arg(gt::util::decodeExceptionText(ex.what())),
                                         targetSummary);
            } catch (...) {
                QJsonObject targetSummary;
                targetSummary.insert(QStringLiteral("exceptionType"), QStringLiteral("unknown"));
                return makeFailureResult(QStringLiteral("Section optimization threw an unknown exception."),
                                         targetSummary);
            }
        });


}
