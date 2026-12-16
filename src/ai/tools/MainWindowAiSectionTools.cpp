#include "MainWindow.h"

#include "model/GuiModel.h"
#include "model/SectionLibraryService.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace {

int intFromJsonValue(const QJsonValue& value) {
    if (value.isDouble()) {
        return value.toInt();
    }
    if (value.isString()) {
        bool ok = false;
        const int id = value.toString().trimmed().toInt(&ok);
        return ok ? id : 0;
    }
    return 0;
}

std::vector<int> intVectorFromJsonArray(const QJsonArray& array) {
    std::vector<int> values;
    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& value : array) {
        const int id = intFromJsonValue(value);
        if (id > 0 && std::find(values.begin(), values.end(), id) == values.end()) {
            values.push_back(id);
        }
    }
    return values;
}

QJsonArray idJsonArray(const std::vector<int>& values) {
    QJsonArray array;
    for (int value : values) {
        array.push_back(value);
    }
    return array;
}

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

QString validateLineElementMutationInput(const gt::model::GuiModel& model,
                                         const std::vector<int>& ids,
                                         const QJsonObject& parameters,
                                         const QString& operationName) {
    if (parameters.contains(QStringLiteral("restLength"))) {
        return QStringLiteral("AI 线单元%1不接受 restLength。type1 线单元请使用 initialStrain。")
            .arg(operationName);
    }
    const bool hasForceValue = parameters.contains(QStringLiteral("forceValue"));
    const bool hasInitialStrain = parameters.contains(QStringLiteral("initialStrain"));
    if (hasForceValue && hasInitialStrain) {
        return QStringLiteral("不要同时传 initialStrain 和 forceValue。type1 使用 initialStrain，type0 使用 forceValue。");
    }
    if (!hasForceValue && !hasInitialStrain) {
        return QString();
    }

    const bool switchesType = parameters.contains(QStringLiteral("analysisType"));
    const int targetType = parameters.value(QStringLiteral("analysisType")).toInt(1) == 0 ? 0 : 1;
    if (switchesType) {
        if (targetType == 1 && hasForceValue) {
            return QStringLiteral("线单元切换为 type1 时不接受 forceValue，请使用 initialStrain。");
        }
        if (targetType == 0 && hasInitialStrain) {
            return QStringLiteral("线单元切换为 type0 时不接受 initialStrain，请使用 forceValue。");
        }
        return QString();
    }

    bool hasType0 = false;
    bool hasType1 = false;
    for (int id : ids) {
        const gt::model::Element* element = model.findElement(id);
        if (element == nullptr || gt::model::isMembraneElement(*element)) {
            continue;
        }
        if (element->analysisType == 0) {
            hasType0 = true;
        } else {
            hasType1 = true;
        }
    }
    if (hasForceValue && hasType1) {
        return QStringLiteral("type1 线单元不接受 forceValue。请使用 initialStrain，或显式把 analysisType 切换为 0。");
    }
    if (hasInitialStrain && hasType0) {
        return QStringLiteral("type0 线单元不接受 initialStrain。请使用 forceValue，或显式把 analysisType 切换为 1。");
    }
    if ((hasForceValue || hasInitialStrain) && hasType0 && hasType1) {
        return QStringLiteral("线单元内力/应变更新必须按 analysisType 分组，或在同一次调用中显式设置 analysisType。");
    }
    return QString();
}

std::optional<double> initialStrainPreservingLineAxialRigidity(const gt::model::GuiModel& model,
                                                               const gt::model::Element& element,
                                                               double newElasticModulus,
                                                               double newArea) {
    if (element.analysisType != 1
        || !std::isfinite(newElasticModulus)
        || !std::isfinite(newArea)
        || newElasticModulus <= 0.0
        || newArea <= 0.0) {
        return std::nullopt;
    }
    const double currentLength = model.sequenceLengthPrecise(element.subnodeIds);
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
    if (!(oldAxialRigidity > 0.0)) {
        return std::nullopt;
    }
    return currentInitialStrain * oldAxialRigidity / (newElasticModulus * newArea);
}

} // namespace

void MainWindow::registerAiSectionTools() {
    auto finishStructuralMutation = [this]() {
        ++modellingModelVersion_;
        clearViewportSelection();
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        resetAnalysisTaskState(true);
        refreshModelTreeView();
        refreshTaskTreeView();
        updateDesignTreeUi();
        refreshSceneModelBindings();
        markProjectDirty();
    };

    aiToolRegistry_.registerTool(
        {QStringLiteral("section.query_tube_library"),
         QStringLiteral("查询 CGCS 圆钢管截面库。参数: keyword, minOuterDiameter, maxOuterDiameter, minThickness, maxThickness, limit。直径和壁厚过滤条件单位为 mm。"),
         gt::ai::toolSchema(R"JSON({"properties":{"keyword":{"type":"string"},"minOuterDiameter":{"type":"number","description":"mm"},"maxOuterDiameter":{"type":"number","description":"mm"},"minThickness":{"type":"number","description":"mm"},"maxThickness":{"type":"number","description":"mm"},"limit":{"type":"integer"}},"type":"object"})JSON")},
        [](const QJsonObject& parameters) {
            QString warning;
            QJsonObject data = gt::sections::queryCircularTubeLibrary(parameters, &warning);
            if (!warning.trimmed().isEmpty()) {
                data.insert(QStringLiteral("warning"), warning);
            }
            return gt::ai::ToolResult{true, QStringLiteral("圆钢管截面库已返回。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("section.select_tube"),
         QStringLiteral("从 CGCS 截面库中选择圆钢管截面。参数: memberRole, memberLength, axialForce, bendingMoment, allowableStress, safetyFactor, minArea, minSectionModulus, maxSlenderness, 直径/壁厚过滤条件, limit。"),
         gt::ai::toolSchema(R"JSON({"properties":{"memberRole":{"type":"string"},"memberLength":{"type":"number","description":"m"},"axialForce":{"type":"number","description":"N"},"bendingMoment":{"type":"number","description":"N·m"},"allowableStress":{"type":"number","description":"Pa"},"safetyFactor":{"type":"number"},"minArea":{"type":"number"},"minSectionModulus":{"type":"number"},"maxSlenderness":{"type":"number"},"keyword":{"type":"string"},"minOuterDiameter":{"type":"number","description":"mm"},"maxOuterDiameter":{"type":"number","description":"mm"},"minThickness":{"type":"number","description":"mm"},"maxThickness":{"type":"number","description":"mm"},"limit":{"type":"integer"}},"type":"object"})JSON")},
        [](const QJsonObject& parameters) {
            QString warning;
            QJsonObject data = gt::sections::selectCircularTubeSection(parameters, &warning);
            if (!warning.trimmed().isEmpty()) {
                data.insert(QStringLiteral("warning"), warning);
            }
            const bool ok = !data.value(QStringLiteral("selectedSection")).toObject().isEmpty();
            return gt::ai::ToolResult{ok,
                                      ok ? QStringLiteral("圆钢管截面已选择。")
                                         : QStringLiteral("没有选中圆钢管截面。"),
                                      data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("section.query_cable_library"),
         QStringLiteral("查询 CGCS 结构索截面库。参数: keyword, minDiameter, maxDiameter, minArea, maxArea, limit。直径和面积过滤条件单位为 mm 和 mm2。"),
         gt::ai::toolSchema(R"JSON({"properties":{"keyword":{"type":"string"},"minDiameter":{"type":"number","description":"mm"},"maxDiameter":{"type":"number","description":"mm"},"minArea":{"type":"number","description":"mm2"},"maxArea":{"type":"number","description":"mm2"},"limit":{"type":"integer"}},"type":"object"})JSON")},
        [](const QJsonObject& parameters) {
            QString warning;
            QJsonObject data = gt::sections::queryCableLibrary(parameters, &warning);
            if (!warning.trimmed().isEmpty()) {
                data.insert(QStringLiteral("warning"), warning);
            }
            return gt::ai::ToolResult{true, QStringLiteral("结构索截面库已返回。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("section.select_cable"),
         QStringLiteral("从 CGCS 截面库中选择结构索截面。参数: memberRole, axialForce, allowableStress, safetyFactor, minArea, minBreakingForce, minDiameter, maxDiameter, limit。"),
         gt::ai::toolSchema(R"JSON({"properties":{"memberRole":{"type":"string"},"axialForce":{"type":"number","description":"N"},"allowableStress":{"type":"number","description":"Pa"},"safetyFactor":{"type":"number"},"minArea":{"type":"number"},"minBreakingForce":{"type":"number"},"minDiameter":{"type":"number"},"maxDiameter":{"type":"number"},"keyword":{"type":"string"},"limit":{"type":"integer"}},"type":"object"})JSON")},
        [](const QJsonObject& parameters) {
            QString warning;
            QJsonObject data = gt::sections::selectCableSection(parameters, &warning);
            if (!warning.trimmed().isEmpty()) {
                data.insert(QStringLiteral("warning"), warning);
            }
            const bool ok = !data.value(QStringLiteral("selectedSection")).toObject().isEmpty();
            return gt::ai::ToolResult{ok,
                                      ok ? QStringLiteral("结构索截面已选择。")
                                         : QStringLiteral("没有选中结构索截面。"),
                                      data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("section.apply_tube_to_beams"),
         QStringLiteral("把圆钢管截面应用到梁单元。固定 schema: beamElementIds 数组和 sectionName。"),
         gt::ai::toolSchema(R"JSON({"required":["beamElementIds","sectionName"],"properties":{"beamElementIds":{"type":"array","items":{"type":"integer"}},"sectionName":{"type":"string"},"E":{"type":"number"},"density":{"type":"number"},"poissonRatio":{"type":"number"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const std::vector<int> ids = intVectorFromJsonArray(parameters.value(QStringLiteral("beamElementIds")).toArray());
            const QString sectionName = parameters.value(QStringLiteral("sectionName")).toString().trimmed();
            if (ids.empty() || sectionName.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("必须提供 beamElementIds 和 sectionName。"), {}};
            }
            QJsonObject section;
            QString error;
            if (!gt::sections::findCircularTubeSection(sectionName, &section, &error)) {
                return gt::ai::ToolResult{false, error, {}};
            }
            gt::model::BeamElementBatchUpdate update;
            update.overwriteElasticModulus = true;
            update.elasticModulus = parameters.value(QStringLiteral("E")).toDouble(2.06e11);
            update.overwriteArea = true;
            update.area = section.value(QStringLiteral("area_m2")).toDouble();
            update.overwriteInertiaY = true;
            update.inertiaY = section.value(QStringLiteral("Iy_m4")).toDouble();
            update.overwriteInertiaZ = true;
            update.inertiaZ = section.value(QStringLiteral("Iz_m4")).toDouble();
            update.overwriteTorsionConstant = true;
            update.torsionConstant = section.value(QStringLiteral("J_m4")).toDouble();
            update.overwriteDensity = true;
            update.density = parameters.value(QStringLiteral("density")).toDouble(7850.0);
            update.overwritePoissonRatio = parameters.contains(QStringLiteral("poissonRatio"));
            update.poissonRatio = parameters.value(QStringLiteral("poissonRatio")).toDouble(0.3);
            update.overwriteSection = true;
            update.sectionLibraryKind = QStringLiteral("circular");
            update.sectionName = sectionName;
            update.sectionParameters = circularTubeSectionParameters(section);
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 应用钢管截面到梁"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            int failed = 0;
            const int updated = guiModel_.updateBeamElementsBatch(ids, update, &failed);
            if (updated <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("没有更新任何梁单元。"), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("sectionName"), sectionName);
            data.insert(QStringLiteral("section"), section);
            data.insert(QStringLiteral("updated"), updated);
            data.insert(QStringLiteral("failed"), failed);
            return gt::ai::ToolResult{true, QStringLiteral("钢管截面已应用到梁单元。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("section.apply_tube_to_line_elements"),
         QStringLiteral("把圆钢管轴向截面应用到线单元。按类型使用 schema: type1 只使用 initialStrain；type0 只使用 forceValue；不接受 restLength。"),
         gt::ai::toolSchema(R"JSON({"required":["lineElementIds","sectionName"],"properties":{"lineElementIds":{"type":"array","items":{"type":"integer"}},"sectionName":{"type":"string"},"role":{"type":"string","enum":["Cable","Strut"]},"E":{"type":"number"},"density":{"type":"number"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const std::vector<int> ids = intVectorFromJsonArray(parameters.value(QStringLiteral("lineElementIds")).toArray());
            const QString sectionName = parameters.value(QStringLiteral("sectionName")).toString().trimmed();
            if (ids.empty() || sectionName.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("必须提供 lineElementIds 和 sectionName。"), {}};
            }
            const QString validationError = validateLineElementMutationInput(guiModel_, ids, parameters, QStringLiteral("截面应用"));
            if (!validationError.isEmpty()) {
                return gt::ai::ToolResult{false, validationError, {}};
            }
            QJsonObject section;
            QString error;
            if (!gt::sections::findCircularTubeSection(sectionName, &section, &error)) {
                return gt::ai::ToolResult{false, error, {}};
            }
            gt::model::LineElementBatchUpdate update;
            update.overwriteElasticModulus = true;
            update.elasticModulus = parameters.value(QStringLiteral("E")).toDouble(2.06e11);
            update.overwriteArea = true;
            update.area = section.value(QStringLiteral("area_m2")).toDouble();
            update.overwriteDensity = true;
            update.density = parameters.value(QStringLiteral("density")).toDouble(7850.0);
            update.overwriteSection = true;
            update.sectionLibraryKind = QStringLiteral("circular");
            update.sectionName = sectionName;
            update.sectionParameters = circularTubeSectionParameters(section);
            update.overwriteRole = parameters.contains(QStringLiteral("role"));
            update.role = gt::model::normalizedLineElementRole(
                parameters.value(QStringLiteral("role")).toString(QStringLiteral("Strut")));
            update.overwriteAnalysisType = parameters.contains(QStringLiteral("analysisType"));
            update.analysisType = parameters.value(QStringLiteral("analysisType")).toInt(1) == 0 ? 0 : 1;
            update.overwriteInitialStrain = parameters.contains(QStringLiteral("initialStrain"));
            update.initialStrain = parameters.value(QStringLiteral("initialStrain")).toDouble();
            update.overwriteForceValue = parameters.contains(QStringLiteral("forceValue"));
            update.forceValue = parameters.value(QStringLiteral("forceValue")).toDouble();
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 应用钢管截面到线单元"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            int failed = 0;
            std::vector<int> updatedElementIds;
            const int updated = guiModel_.updateLineElementsBatch(ids, update, &failed, &updatedElementIds);
            if (updated <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("没有更新任何线单元。"), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("sectionName"), sectionName);
            data.insert(QStringLiteral("section"), section);
            data.insert(QStringLiteral("updated"), updated);
            data.insert(QStringLiteral("failed"), failed);
            data.insert(QStringLiteral("updatedElementIds"), idJsonArray(updatedElementIds));
            return gt::ai::ToolResult{true, QStringLiteral("钢管截面已应用到线单元。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("section.apply_cable_to_line_elements"),
         QStringLiteral("把结构索截面应用到建模模型线单元。固定 schema: lineElementIds 数组、sectionName、可选 role。工具会保持 type0 的 forceValue，并自动更新 type1 的 initialStrain，使 E*A*initialStrain 保持不变。不要传 analysisType、forceValue、initialStrain 或 restLength。"),
         gt::ai::toolSchema(R"JSON({"required":["lineElementIds","sectionName"],"properties":{"lineElementIds":{"type":"array","items":{"type":"integer"}},"sectionName":{"type":"string"},"role":{"type":"string","enum":["Cable","Strut"]}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const std::vector<int> ids = intVectorFromJsonArray(parameters.value(QStringLiteral("lineElementIds")).toArray());
            const QString sectionName = parameters.value(QStringLiteral("sectionName")).toString().trimmed();
            if (ids.empty() || sectionName.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("必须提供 lineElementIds 和 sectionName。"), {}};
            }
            for (const QString& forbiddenKey : {QStringLiteral("restLength"),
                                                QStringLiteral("analysisType"),
                                                QStringLiteral("initialStrain"),
                                                QStringLiteral("forceValue")}) {
                if (parameters.contains(forbiddenKey)) {
                    return gt::ai::ToolResult{
                        false,
                        QStringLiteral("索截面替换不接受 %1。该工具会保持已有 type0 forceValue，并自动更新 type1 initialStrain。")
                            .arg(forbiddenKey),
                        {}};
                }
            }
            QJsonObject section;
            QString error;
            if (!gt::sections::findCableSection(sectionName, &section, &error)) {
                return gt::ai::ToolResult{false, error, {}};
            }
            const double newElasticModulus = section.value(QStringLiteral("elasticModulus_Pa")).toDouble(1.95e11);
            const double newArea = section.value(QStringLiteral("area_m2")).toDouble();
            if (!std::isfinite(newElasticModulus) || newElasticModulus <= 0.0
                || !std::isfinite(newArea) || newArea <= 0.0) {
                return gt::ai::ToolResult{false, QStringLiteral("选中的索截面 E 或面积无效。"), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 应用索截面到线单元"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            int failed = 0;
            int updated = 0;
            std::vector<int> updatedElementIds;
            QJsonArray preservedControls;
            for (int id : ids) {
                const gt::model::Element* existing = guiModel_.findElement(id);
                if (existing == nullptr || !gt::model::isLineElement(*existing)) {
                    ++failed;
                    continue;
                }
                gt::model::LineElementBatchUpdate update;
                update.overwriteElasticModulus = true;
                update.elasticModulus = newElasticModulus;
                update.overwriteArea = true;
                update.area = newArea;
                update.overwriteDensity = true;
                update.density = section.value(QStringLiteral("density_kg_per_m3")).toDouble(7850.0);
                update.overwriteSection = true;
                update.sectionLibraryKind = QStringLiteral("circular");
                update.sectionName = sectionName;
                update.sectionParameters = circularSolidSectionParametersFromArea(newArea);
                update.overwriteRole = parameters.contains(QStringLiteral("role"));
                update.role = gt::model::normalizedLineElementRole(
                    parameters.value(QStringLiteral("role")).toString(QStringLiteral("Cable")));
                QJsonObject preservedItem;
                preservedItem.insert(QStringLiteral("id"), id);
                preservedItem.insert(QStringLiteral("analysisType"), existing->analysisType == 0 ? 0 : 1);
                if (existing->analysisType == 1) {
                    const std::optional<double> newInitialStrain =
                        initialStrainPreservingLineAxialRigidity(guiModel_, *existing, newElasticModulus, newArea);
                    if (!newInitialStrain.has_value()) {
                        ++failed;
                        continue;
                    }
                    update.overwriteInitialStrain = true;
                    update.initialStrain = *newInitialStrain;
                    preservedItem.insert(QStringLiteral("preservedQuantity"), QStringLiteral("EA_initialStrain"));
                    preservedItem.insert(QStringLiteral("initialStrain"), update.initialStrain);
                } else {
                    preservedItem.insert(QStringLiteral("preservedQuantity"), QStringLiteral("forceValue"));
                    preservedItem.insert(QStringLiteral("forceValue"), existing->forceValue);
                }
                int itemFailed = 0;
                std::vector<int> itemUpdatedIds;
                const int itemUpdated = guiModel_.updateLineElementsBatch({id}, update, &itemFailed, &itemUpdatedIds);
                if (itemUpdated <= 0) {
                    failed += std::max(1, itemFailed);
                    continue;
                }
                updated += itemUpdated;
                updatedElementIds.insert(updatedElementIds.end(), itemUpdatedIds.begin(), itemUpdatedIds.end());
                preservedControls.push_back(preservedItem);
            }
            if (updated <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("没有更新任何线单元。"), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("sectionName"), sectionName);
            data.insert(QStringLiteral("section"), section);
            data.insert(QStringLiteral("updated"), updated);
            data.insert(QStringLiteral("failed"), failed);
            data.insert(QStringLiteral("updatedElementIds"), idJsonArray(updatedElementIds));
            data.insert(QStringLiteral("preservedControls"), preservedControls);
            return gt::ai::ToolResult{true, QStringLiteral("结构索截面已应用到线单元。"), data};
        });
}
