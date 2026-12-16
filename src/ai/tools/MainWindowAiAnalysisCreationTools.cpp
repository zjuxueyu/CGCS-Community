#include "MainWindow.h"

#include "ai/tools/AiToolSharedHelpers.h"

#include "ai/AiToolHelpers.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/SectionOptimizationService.h"
#include "dialogs/SectionOptimizationMonitorDialog.h"
#include "model/FormFindingResultApplier.h"
#include "model/MembraneDirectionFieldService.h"
#include "model/RealJointBuilder.h"
#include "model/SectionLibraryService.h"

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

void MainWindow::registerAiAnalysisCreationTools() {
    auto toJsonArray = [](const auto& values) {
        return gt::ai::tools::intContainerToJson(values);
    };
    auto toIntVector = [](const QJsonArray& array) {
        return gt::ai::tools::intVectorFromJsonArray(array);
    };
    auto loadGroupCandidatesJson = [this]() {
        return gt::ai::tools::loadGroupCandidatesJson(guiModel_);
    };
    auto applySolverOptionsFromJson = [](auto& options, const QJsonObject& object) {
        gt::ai::tools::applySolverOptionsFromJson(options, object);
    };
    auto solverOptionsToJson = [](const auto& options) {
        return gt::ai::tools::solverOptionsToJson(options);
    };

    aiToolRegistry_.registerTool(
        {QStringLiteral("analysis.create_static_task"),
         QStringLiteral("创建静力分析任务。用于静力分析、荷载响应、位移/内力/应力结果；不要用于找形，也不要替代 design.run_workflow。荷载字段：activeLoadGroupIds 和 steppedLoadGroupIds 使用明确荷载组 id；可选 loadFactors [{loadGroupId,factor}] 表示荷载组合系数，温度荷载也按荷载组参与组合。"),
         gt::ai::toolSchema(R"JSON({"properties":{"name":{"type":"string"},"activeLoadGroupIds":{"type":"array","items":{"type":"integer"}},"loadFactors":{"type":"array","items":{"type":"object","required":["loadGroupId","factor"],"properties":{"loadGroupId":{"type":"integer"},"factor":{"type":"number"}}}},"considerLoads":{"type":"boolean"},"considerSelfWeight":{"type":"boolean"},"considerGroundContact":{"type":"boolean"},"loadSteppingEnabled":{"type":"boolean"},"stepCount":{"type":"integer"},"steppedLoadGroupIds":{"type":"array","items":{"type":"integer"}},"frictionMode":{"type":"string","enum":["disabled","enabled"]},"globalFrictionMu":{"type":"number"},"solverAlgorithm":{"type":"string","enum":["improved_lm","damped_newton","lm_unit_damping","lm_membrane","lm","lm_x","lm_qr","broyden"],"description":"默认 improved_lm；梁与长索混合模型用 damped_newton 或 lm_unit_damping；含 type0 索用 lm_membrane"},"autoResidualTolerance":{"type":"boolean"},"residualTolerance":{"type":"number"},"stepTolerance":{"type":"number"},"maxIterations":{"type":"integer"}},"type":"object"})JSON")},
        [this, toJsonArray, toIntVector, loadGroupCandidatesJson, applySolverOptionsFromJson, solverOptionsToJson](const QJsonObject& parameters) {
            const int id = gt::analysis::nextTaskId(analysisTaskState_);
            gt::analysis::AnalysisTask task = gt::analysis::makeStaticTask(
                id,
                parameters.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                                ? QStringLiteral("AI 静力分析 %1").arg(id)
                    : parameters.value(QStringLiteral("name")).toString().trimmed());
            applySolverOptionsFromJson(task.options, parameters);
            task.options.activeLoadGroupIds = toIntVector(parameters.value(QStringLiteral("activeLoadGroupIds")).toArray());
            for (const QJsonValue& value : parameters.value(QStringLiteral("loadFactors")).toArray()) {
                const QJsonObject object = value.toObject();
                gt::analysis::FormFindingOptions::LoadGroupFactor factor;
                factor.loadGroupId = object.value(QStringLiteral("loadGroupId")).toInt();
                factor.factor = object.value(QStringLiteral("factor")).toDouble(1.0);
                if (factor.loadGroupId > 0) {
                    task.options.loadGroupFactors.push_back(factor);
                    if (std::find(task.options.activeLoadGroupIds.begin(),
                                  task.options.activeLoadGroupIds.end(),
                                  factor.loadGroupId) == task.options.activeLoadGroupIds.end()) {
                        task.options.activeLoadGroupIds.push_back(factor.loadGroupId);
                    }
                }
            }
            task.options.considerLoads = parameters.contains(QStringLiteral("considerLoads"))
                                             ? parameters.value(QStringLiteral("considerLoads")).toBool(false)
                                             : !task.options.activeLoadGroupIds.empty();
            task.options.considerSelfWeight = parameters.value(QStringLiteral("considerSelfWeight")).toBool(false);
            if (task.options.considerLoads && task.options.activeLoadGroupIds.empty()) {
                QJsonObject data;
                data.insert(QStringLiteral("availableLoadGroups"), loadGroupCandidatesJson());
                data.insert(QStringLiteral("usage"),
                            QStringLiteral("Specify activeLoadGroupIds explicitly according to the requested load case. Query load.query_groups first when needed."));
                return gt::ai::ToolResult{false,
                                          QStringLiteral("Static analysis requested loads, but no load group was selected."),
                                          data};
            }
            task.options.considerGroundContact = parameters.value(QStringLiteral("considerGroundContact")).toBool(guiModel_.groundContactOptions().enabled);
            task.options.considerLoads = task.options.considerLoads && !task.options.activeLoadGroupIds.empty();
            task.staticResult.loadSteppingEnabled = parameters.value(QStringLiteral("loadSteppingEnabled")).toBool(false);
            task.staticResult.stepCount = parameters.value(QStringLiteral("stepCount")).toInt(task.staticResult.loadSteppingEnabled ? 5 : 1);
            task.staticResult.steppedLoadGroupIds =
                toIntVector(parameters.value(QStringLiteral("steppedLoadGroupIds")).toArray());
            if (task.staticResult.loadSteppingEnabled
                && task.staticResult.steppedLoadGroupIds.empty()
                && task.options.considerLoads) {
                task.staticResult.steppedLoadGroupIds = task.options.activeLoadGroupIds;
            }
            task.staticResult.steppedLoadGroupId = task.staticResult.steppedLoadGroupIds.empty() ? 0 : task.staticResult.steppedLoadGroupIds.front();
            task.staticResult.frictionMode = gt::analysis::normalizedStaticFrictionMode(parameters.value(QStringLiteral("frictionMode")).toString(QStringLiteral("disabled")));
            task.staticResult.globalFrictionMu = std::max(0.0, parameters.value(QStringLiteral("globalFrictionMu")).toDouble(0.0));
            analysisTaskState_.tasks.push_back(task);
            refreshTaskTreeView();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("taskId"), id);
            data.insert(QStringLiteral("name"), task.name);
            data.insert(QStringLiteral("considerLoads"), task.options.considerLoads);
            data.insert(QStringLiteral("activeLoadGroupIds"), toJsonArray(task.options.activeLoadGroupIds));
            QJsonArray loadFactors;
            for (const gt::analysis::FormFindingOptions::LoadGroupFactor& factor : task.options.loadGroupFactors) {
                QJsonObject item;
                item.insert(QStringLiteral("loadGroupId"), factor.loadGroupId);
                item.insert(QStringLiteral("factor"), factor.factor);
                loadFactors.push_back(item);
            }
            data.insert(QStringLiteral("loadFactors"), loadFactors);
            data.insert(QStringLiteral("loadSteppingEnabled"), task.staticResult.loadSteppingEnabled);
            data.insert(QStringLiteral("steppedLoadGroupIds"), toJsonArray(task.staticResult.steppedLoadGroupIds));
            data.insert(QStringLiteral("solverOptions"), solverOptionsToJson(task.options));
            return gt::ai::ToolResult{true, QStringLiteral("Static task created."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("analysis.create_driven_task"), QStringLiteral("Create driven simulation task. Use driverMode:'line' with drivenElementRanges, or driverMode:'air' with drivenInflationRanges. Air supports airDriveMode:'volume_delta'|'pressure', gas chamber seed membrane expansion, stepCount, solver options, frictionMode and ground contact."), gt::ai::toolSchema(R"JSON({"properties":{"name":{"type":"string"},"driverMode":{"type":"string","enum":["line","air"]},"airDriveMode":{"type":"string","enum":["volume_delta","pressure"]},"stepCount":{"type":"integer"},"drivenElementRanges":{"type":"array","description":"driverMode=line 时必填","items":{"type":"object","required":["elementId"],"properties":{"elementId":{"type":"integer"},"segmentIndex":{"type":"integer","description":"frictionMode=enabled 时连续索（type1、≥3 子节点）必填 1..段数，ΔL 只作用在这一段；其它情况忽略，整根驱动"},"startDelta":{"type":"number","description":"相对基准原长的变化量，m"},"endDelta":{"type":"number"},"startStep":{"type":"integer"},"endStep":{"type":"integer"}}}},"drivenInflationRanges":{"type":"array","description":"driverMode=air 时必填","items":{"type":"object","properties":{"loadId":{"type":"integer"},"chamberId":{"type":"integer"},"targetGasChamberSeedElementId":{"type":"integer"},"targetGasChamberSeedElementIds":{"type":"array","items":{"type":"integer"}},"targetMembraneElementId":{"type":"integer"},"targetMembraneElementIds":{"type":"array","items":{"type":"integer"}},"startVolumeDelta":{"type":"number"},"endVolumeDelta":{"type":"number"},"startGaugePressure":{"type":"number"},"endGaugePressure":{"type":"number"},"pressureUnit":{"type":"string","enum":["Pa","kPa"]},"externalPressure":{"type":"number"},"gasTemperature":{"type":"number"},"volumeRegularization":{"type":"number"},"closureMode":{"type":"string","enum":["closed_surface","auto_planar_cap"]},"reverseDirection":{"type":"boolean"},"startStep":{"type":"integer"},"endStep":{"type":"integer"}}}},"activeLoadGroupIds":{"type":"array","items":{"type":"integer"}},"considerGroundContact":{"type":"boolean"},"frictionMode":{"type":"string","enum":["disabled","enabled"]},"globalFrictionMu":{"type":"number"},"solverAlgorithm":{"type":"string","enum":["improved_lm","damped_newton","lm_unit_damping","lm_membrane","lm","lm_x","lm_qr","broyden"],"description":"默认 improved_lm；梁与长索混合模型用 damped_newton 或 lm_unit_damping；含 type0 索用 lm_membrane"},"autoResidualTolerance":{"type":"boolean"},"residualTolerance":{"type":"number"},"stepTolerance":{"type":"number"},"maxIterations":{"type":"integer"}},"type":"object"})JSON")},
        [this, toIntVector, toJsonArray, applySolverOptionsFromJson, solverOptionsToJson](const QJsonObject& parameters) {
            const int stepCount = std::max(2, parameters.value(QStringLiteral("stepCount")).toInt(5));
            const QString driverMode =
                parameters.value(QStringLiteral("driverMode")).toString(QStringLiteral("line")).trimmed().toLower()
                        == QStringLiteral("air")
                    ? QStringLiteral("air")
                    : QStringLiteral("line");
            const QString airDriveMode =
                parameters.value(QStringLiteral("airDriveMode")).toString(QStringLiteral("volume_delta")).trimmed().toLower()
                        == QStringLiteral("pressure")
                    ? QStringLiteral("pressure")
                    : QStringLiteral("volume_delta");
            const QString frictionMode =
                gt::analysis::normalizedStaticFrictionMode(parameters.value(QStringLiteral("frictionMode")).toString(QStringLiteral("disabled")));
            const bool frictionEnabled = frictionMode == QStringLiteral("enabled");
            if (driverMode == QStringLiteral("air")) {
                const QJsonArray rangeArray = parameters.value(QStringLiteral("drivenInflationRanges")).toArray();
                if (rangeArray.empty()) {
                    QJsonObject exampleRange;
                    exampleRange.insert(QStringLiteral("targetGasChamberSeedElementId"), 101);
                    exampleRange.insert(QStringLiteral("startVolumeDelta"), 0.0);
                    exampleRange.insert(QStringLiteral("endVolumeDelta"), 0.01);
                    exampleRange.insert(QStringLiteral("startStep"), 1);
                    exampleRange.insert(QStringLiteral("endStep"), stepCount);
                    QJsonObject data;
                    data.insert(QStringLiteral("requiredSchema"),
                                QStringLiteral("Use drivenInflationRanges for air driving. Provide a gas chamber seed membrane or targetMembraneElementIds."));
                    data.insert(QStringLiteral("example"), QJsonArray{exampleRange});
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("drivenInflationRanges must be a non-empty array for air driving."),
                                              data};
                }

                auto pressureScale = [](const QJsonObject& object) {
                    const QString unit = object.value(QStringLiteral("pressureUnit")).toString(QStringLiteral("Pa")).trimmed().toLower();
                    return unit == QStringLiteral("kpa") || unit == QStringLiteral("kn/m2") ? 1000.0 : 1.0;
                };
                auto parseClosureMode = [](const QJsonObject& object) {
                    const QString text =
                        object.value(QStringLiteral("closureMode")).toString(QStringLiteral("closed_surface")).trimmed().toLower();
                    return text == QStringLiteral("auto_planar_cap") || text == QStringLiteral("autoplanarcap")
                               ? gt::model::InflationClosureMode::AutoPlanarCap
                               : gt::model::InflationClosureMode::ClosedSurface;
                };
                auto closureModeText = [](gt::model::InflationClosureMode mode) {
                    return mode == gt::model::InflationClosureMode::AutoPlanarCap
                               ? QStringLiteral("auto_planar_cap")
                               : QStringLiteral("closed_surface");
                };

                std::vector<gt::analysis::DrivenInflationDriveRange> inflationRanges;
                inflationRanges.reserve(static_cast<std::size_t>(rangeArray.size()));
                QJsonArray drivenRangesJson;
                for (int row = 0; row < rangeArray.size(); ++row) {
                    const QJsonValue value = rangeArray.at(row);
                    if (!value.isObject()) {
                        return gt::ai::ToolResult{false,
                                                  QStringLiteral("Each drivenInflationRanges item must be an object."),
                                                  {}};
                    }
                    const QJsonObject object = value.toObject();
                    gt::analysis::DrivenInflationDriveRange range;
                    range.loadId = object.value(QStringLiteral("loadId")).toInt(0);
                    range.chamberId = object.value(QStringLiteral("chamberId")).toInt(row + 1);
                    range.targetMembraneElementIds =
                        toIntVector(object.value(QStringLiteral("targetMembraneElementIds")).toArray());
                    std::vector<int> seedIds =
                        toIntVector(object.value(QStringLiteral("targetGasChamberSeedElementIds")).toArray());
                    const int seedId = object.value(QStringLiteral("targetGasChamberSeedElementId")).toInt(
                        object.value(QStringLiteral("gasChamberSeedMembraneElementId")).toInt(0));
                    if (seedId > 0) {
                        seedIds.push_back(seedId);
                    }
                    const int singleMembraneId = object.value(QStringLiteral("targetMembraneElementId")).toInt(0);
                    if (singleMembraneId > 0) {
                        if (range.targetMembraneElementIds.empty()) {
                            seedIds.push_back(singleMembraneId);
                        } else {
                            range.targetMembraneElementIds.push_back(singleMembraneId);
                        }
                    }
                    if (!seedIds.empty()) {
                        range.targetMembraneElementIds = gt::ai::connectedType1MembraneRegion(guiModel_, seedIds);
                    }
                    range.closureMode = parseClosureMode(object);
                    range.externalPressure = object.value(QStringLiteral("externalPressure")).toDouble(101325.0);
                    range.gasTemperature = object.value(QStringLiteral("gasTemperature")).toDouble(293.15);
                    range.volumeRegularization = object.value(QStringLiteral("volumeRegularization")).toDouble(0.0);
                    range.reverseDirection = object.value(QStringLiteral("reverseDirection")).toBool(false);
                    if (range.targetMembraneElementIds.empty() && range.loadId > 0) {
                        const gt::model::InflationLoad* load = guiModel_.findInflationLoad(range.loadId);
                        if (load != nullptr) {
                            range.targetMembraneElementIds = load->targetMembraneElementIds;
                            range.closureMode = load->closureMode;
                            range.externalPressure = load->externalPressure;
                            range.gasTemperature = load->gasTemperature;
                            range.volumeRegularization = load->volumeRegularization;
                            range.reverseDirection = load->reverseDirection;
                        }
                    }
                    if (range.targetMembraneElementIds.empty()) {
                        QJsonObject data;
                        data.insert(QStringLiteral("row"), row);
                        return gt::ai::ToolResult{false,
                                                  QStringLiteral("Air driven range requires a gas chamber seed membrane element id or targetMembraneElementIds."),
                                                  data};
                    }
                    std::sort(range.targetMembraneElementIds.begin(), range.targetMembraneElementIds.end());
                    range.targetMembraneElementIds.erase(
                        std::unique(range.targetMembraneElementIds.begin(), range.targetMembraneElementIds.end()),
                        range.targetMembraneElementIds.end());

                    double currentVolume = 0.0;
                    QString volumeError;
                    if (!guiModel_.inflationCavityVolume(range.targetMembraneElementIds,
                                                         range.closureMode,
                                                         &currentVolume,
                                                         &volumeError)) {
                        QJsonObject data;
                        data.insert(QStringLiteral("row"), row);
                        data.insert(QStringLiteral("chamberId"), range.chamberId);
                        data.insert(QStringLiteral("error"), volumeError);
                        return gt::ai::ToolResult{false,
                                                  QStringLiteral("Air driven gas chamber volume cannot be calculated."),
                                                  data};
                    }

                    const double scale = pressureScale(object);
                    range.startVolumeDelta = object.value(QStringLiteral("startVolumeDelta")).toDouble(0.0);
                    range.endVolumeDelta = object.value(QStringLiteral("endVolumeDelta")).toDouble(0.0);
                    range.startGaugePressure =
                        object.value(QStringLiteral("startGaugePressure")).toDouble(0.0) * scale;
                    range.endGaugePressure =
                        object.value(QStringLiteral("endGaugePressure")).toDouble(0.0) * scale;
                    range.startStep = object.contains(QStringLiteral("startStep"))
                                          ? object.value(QStringLiteral("startStep")).toInt(1)
                                          : 1;
                    range.endStep = object.contains(QStringLiteral("endStep"))
                                        ? object.value(QStringLiteral("endStep")).toInt(stepCount)
                                        : stepCount;
                    if (range.startStep < 1 || range.endStep < range.startStep || range.endStep > stepCount) {
                        QJsonObject data;
                        data.insert(QStringLiteral("row"), row);
                        data.insert(QStringLiteral("stepCount"), stepCount);
                        data.insert(QStringLiteral("startStep"), range.startStep);
                        data.insert(QStringLiteral("endStep"), range.endStep);
                        return gt::ai::ToolResult{false,
                                                  QStringLiteral("Air driven startStep/endStep must satisfy 1 <= startStep <= endStep <= stepCount."),
                                                  data};
                    }
                    if (airDriveMode == QStringLiteral("pressure")
                        && (!std::isfinite(range.startGaugePressure) || !std::isfinite(range.endGaugePressure))) {
                        return gt::ai::ToolResult{false,
                                                  QStringLiteral("Pressure driving requires finite startGaugePressure and endGaugePressure."),
                                                  {}};
                    }
                    if (airDriveMode != QStringLiteral("pressure")
                        && (!std::isfinite(range.startVolumeDelta) || !std::isfinite(range.endVolumeDelta))) {
                        return gt::ai::ToolResult{false,
                                                  QStringLiteral("Volume driving requires finite startVolumeDelta and endVolumeDelta."),
                                                  {}};
                    }

                    QJsonObject item;
                    item.insert(QStringLiteral("chamberId"), range.chamberId);
                    item.insert(QStringLiteral("loadId"), range.loadId);
                    item.insert(QStringLiteral("targetMembraneElementCount"),
                                static_cast<int>(range.targetMembraneElementIds.size()));
                    item.insert(QStringLiteral("closureMode"), closureModeText(range.closureMode));
                    item.insert(QStringLiteral("currentVolume"), currentVolume);
                    item.insert(QStringLiteral("startVolumeDelta"), range.startVolumeDelta);
                    item.insert(QStringLiteral("endVolumeDelta"), range.endVolumeDelta);
                    item.insert(QStringLiteral("startGaugePressure"), range.startGaugePressure);
                    item.insert(QStringLiteral("endGaugePressure"), range.endGaugePressure);
                    item.insert(QStringLiteral("startStep"), range.startStep);
                    item.insert(QStringLiteral("endStep"), range.endStep);
                    drivenRangesJson.push_back(item);
                    inflationRanges.push_back(std::move(range));
                }

                const int id = gt::analysis::nextTaskId(analysisTaskState_);
                gt::analysis::AnalysisTask task = gt::analysis::makeDrivenSimulationTask(
                    id,
                    parameters.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                        ? QStringLiteral("AI 驱动模拟 %1").arg(id)
                        : parameters.value(QStringLiteral("name")).toString().trimmed());
                task.drivenOptions.driverMode = QStringLiteral("air");
                task.drivenOptions.airDriveMode = airDriveMode;
                task.drivenOptions.activeLoadGroupIds = toIntVector(parameters.value(QStringLiteral("activeLoadGroupIds")).toArray());
                applySolverOptionsFromJson(task.drivenOptions, parameters);
                task.drivenOptions.stepCount = stepCount;
                task.drivenOptions.considerGroundContact = parameters.value(QStringLiteral("considerGroundContact")).toBool(false);
                task.drivenOptions.frictionMode = frictionMode;
                task.drivenOptions.globalFrictionMu = std::max(0.0, parameters.value(QStringLiteral("globalFrictionMu")).toDouble(0.0));
                task.drivenOptions.drivenInflationRanges = std::move(inflationRanges);

                analysisTaskState_.tasks.push_back(task);
                refreshTaskTreeView();
                markProjectDirty();
                QJsonObject data;
                data.insert(QStringLiteral("taskId"), id);
                data.insert(QStringLiteral("name"), task.name);
                data.insert(QStringLiteral("driverMode"), task.drivenOptions.driverMode);
                data.insert(QStringLiteral("airDriveMode"), task.drivenOptions.airDriveMode);
                data.insert(QStringLiteral("stepCount"), task.drivenOptions.stepCount);
                data.insert(QStringLiteral("drivenInflationRanges"), drivenRangesJson);
                data.insert(QStringLiteral("solverOptions"), solverOptionsToJson(task.drivenOptions));
                return gt::ai::ToolResult{true, QStringLiteral("Driven task created."), data};
            }
            const QJsonArray rangeArray = parameters.value(QStringLiteral("drivenElementRanges")).toArray();
            if (rangeArray.empty()) {
                QJsonObject exampleRange;
                exampleRange.insert(QStringLiteral("elementId"), 101);
                exampleRange.insert(QStringLiteral("startDelta"), 0.0);
                exampleRange.insert(QStringLiteral("endDelta"), -0.1);
                exampleRange.insert(QStringLiteral("startStep"), 1);
                exampleRange.insert(QStringLiteral("endStep"), stepCount);
                QJsonObject data;
                data.insert(QStringLiteral("requiredSchema"),
                            QStringLiteral("Use drivenElementRanges; do not use targetElementIds/startDelta/endDelta as top-level driven inputs."));
                data.insert(QStringLiteral("example"), QJsonArray{exampleRange});
                return gt::ai::ToolResult{false,
                                          QStringLiteral("drivenElementRanges must be a non-empty array."),
                                          data};
            }

            std::vector<gt::analysis::DrivenElementDriveRange> ranges;
            std::vector<int> targetIds;
            QSet<QString> seenRangeKeys;
            ranges.reserve(static_cast<std::size_t>(rangeArray.size()));
            targetIds.reserve(static_cast<std::size_t>(rangeArray.size()));
            for (int row = 0; row < rangeArray.size(); ++row) {
                const QJsonValue value = rangeArray.at(row);
                if (!value.isObject()) {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Each drivenElementRanges item must be an object."),
                                              {}};
                }
                const QJsonObject object = value.toObject();
                gt::analysis::DrivenElementDriveRange range;
                range.elementId = object.value(QStringLiteral("elementId")).toInt(0);
                range.segmentIndex = frictionEnabled
                                         ? std::max(0, object.value(QStringLiteral("segmentIndex")).toInt(0))
                                         : 0;
                range.startDelta = object.value(QStringLiteral("startDelta")).toDouble(0.0);
                range.endDelta = object.value(QStringLiteral("endDelta")).toDouble(0.0);
                range.startStep = object.contains(QStringLiteral("startStep"))
                                      ? object.value(QStringLiteral("startStep")).toInt(1)
                                      : 1;
                range.endStep = object.contains(QStringLiteral("endStep"))
                                    ? object.value(QStringLiteral("endStep")).toInt(stepCount)
                                    : stepCount;

                if (range.elementId <= 0) {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Each drivenElementRanges item requires a positive elementId."),
                                              {}};
                }
                const gt::model::Element* drivenElement = guiModel_.findElement(range.elementId);
                if (drivenElement == nullptr) {
                    QJsonObject data;
                    data.insert(QStringLiteral("elementId"), range.elementId);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Driven element does not exist in the current model."),
                                              data};
                }
                // 考虑摩擦时连续索拆成索段求解，ΔL 必须落在一段上；其它单元整根驱动。
                if (frictionEnabled && gt::analysis::isDrivenFrictionSegmentCable(*drivenElement)) {
                    const int segmentCount = static_cast<int>(drivenElement->subnodeIds.size()) - 1;
                    if (range.segmentIndex < 1 || range.segmentIndex > segmentCount) {
                        QJsonObject data;
                        data.insert(QStringLiteral("elementId"), range.elementId);
                        data.insert(QStringLiteral("segmentIndex"), range.segmentIndex);
                        data.insert(QStringLiteral("segmentCount"), segmentCount);
                        return gt::ai::ToolResult{
                            false,
                            QStringLiteral("With friction enabled this element is a continuous cable: drive one of its "
                                           "segments by giving segmentIndex 1..segmentCount, not the whole cable."),
                            data};
                    }
                } else {
                    range.segmentIndex = 0;
                }
                if (!std::isfinite(range.startDelta) || !std::isfinite(range.endDelta)) {
                    QJsonObject data;
                    data.insert(QStringLiteral("elementId"), range.elementId);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Driven startDelta and endDelta must be finite numbers."),
                                              data};
                }
                if (range.startStep < 1 || range.endStep < range.startStep || range.endStep > stepCount) {
                    QJsonObject data;
                    data.insert(QStringLiteral("elementId"), range.elementId);
                    data.insert(QStringLiteral("stepCount"), stepCount);
                    data.insert(QStringLiteral("startStep"), range.startStep);
                    data.insert(QStringLiteral("endStep"), range.endStep);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Driven startStep/endStep must satisfy 1 <= startStep <= endStep <= stepCount."),
                                              data};
                }
                const QString rangeKey = QStringLiteral("%1:%2").arg(range.elementId).arg(range.segmentIndex);
                if (seenRangeKeys.contains(rangeKey)) {
                    QJsonObject data;
                    data.insert(QStringLiteral("elementId"), range.elementId);
                    data.insert(QStringLiteral("segmentIndex"), range.segmentIndex);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Duplicate drivenElementRanges item for the same elementId and segmentIndex."),
                                              data};
                }
                seenRangeKeys.insert(rangeKey);
                ranges.push_back(range);
                if (std::find(targetIds.begin(), targetIds.end(), range.elementId) == targetIds.end()) {
                    targetIds.push_back(range.elementId);
                }
            }

            const int id = gt::analysis::nextTaskId(analysisTaskState_);
            gt::analysis::AnalysisTask task = gt::analysis::makeDrivenSimulationTask(
                id,
                parameters.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                                ? QStringLiteral("AI 模态分析 %1").arg(id)
                    : parameters.value(QStringLiteral("name")).toString().trimmed());
            task.drivenOptions.targetElementIds = targetIds;
            task.drivenOptions.targetElementId = targetIds.front();
            task.drivenOptions.activeLoadGroupIds = toIntVector(parameters.value(QStringLiteral("activeLoadGroupIds")).toArray());
            applySolverOptionsFromJson(task.drivenOptions, parameters);
            task.drivenOptions.stepCount = stepCount;
            task.drivenOptions.considerGroundContact = parameters.value(QStringLiteral("considerGroundContact")).toBool(false);
            task.drivenOptions.frictionMode = frictionMode;
            task.drivenOptions.globalFrictionMu = std::max(0.0, parameters.value(QStringLiteral("globalFrictionMu")).toDouble(0.0));
            task.drivenOptions.drivenElementRanges = std::move(ranges);

            QJsonArray drivenRangesJson;
            for (const gt::analysis::DrivenElementDriveRange& range : task.drivenOptions.drivenElementRanges) {
                QJsonObject object;
                object.insert(QStringLiteral("elementId"), range.elementId);
                object.insert(QStringLiteral("segmentIndex"), range.segmentIndex);
                object.insert(QStringLiteral("startDelta"), range.startDelta);
                object.insert(QStringLiteral("endDelta"), range.endDelta);
                object.insert(QStringLiteral("startStep"), range.startStep);
                object.insert(QStringLiteral("endStep"), range.endStep);
                drivenRangesJson.push_back(object);
            }
            analysisTaskState_.tasks.push_back(task);
            refreshTaskTreeView();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("taskId"), id);
            data.insert(QStringLiteral("name"), task.name);
            data.insert(QStringLiteral("stepCount"), task.drivenOptions.stepCount);
            data.insert(QStringLiteral("targetElementIds"), toJsonArray(task.drivenOptions.targetElementIds));
            data.insert(QStringLiteral("drivenElementRanges"), drivenRangesJson);
            data.insert(QStringLiteral("solverOptions"), solverOptionsToJson(task.drivenOptions));
            return gt::ai::ToolResult{true, QStringLiteral("Driven task created."), data};
        });




}
