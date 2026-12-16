#include "MainWindow.h"

#include "templates/CableDomeTemplateService.h"
#include "templates/CableNetTemplateService.h"
#include "templates/CableTrussTemplateService.h"
#include "templates/RingTrussTemplateService.h"
#include "templates/CurveGridFrameTemplateService.h"
#include "templates/InflatableCapsuleTemplateService.h"
#include "templates/SpaceFrameTemplateService.h"
#include "templates/SphericalShellTemplateService.h"
#include "templates/StringTrussTemplateService.h"
#include "templates/TransmissionTowerTemplateService.h"
#include "model/SectionLibraryService.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>

#include <algorithm>
#include <cmath>
#include <exception>
#include <initializer_list>
#include <limits>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

double jsonNumber(const QJsonObject& object,
                  const QString& primaryKey,
                  double fallback,
                  std::initializer_list<QString> aliases = {}) {
    auto readValue = [fallback](const QJsonValue& value) {
        if (value.isDouble()) {
            return value.toDouble(fallback);
        }
        if (value.isString()) {
            bool ok = false;
            const double parsed = value.toString().trimmed().toDouble(&ok);
            if (ok) {
                return parsed;
            }
        }
        return fallback;
    };
    if (object.contains(primaryKey)) {
        return readValue(object.value(primaryKey));
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return readValue(object.value(alias));
        }
    }
    return fallback;
}

double positiveJsonNumber(const QJsonObject& object,
                          const QString& primaryKey,
                          std::initializer_list<QString> aliases = {}) {
    const double value = jsonNumber(object, primaryKey, 0.0, aliases);
    return std::isfinite(value) && value > 0.0 ? value : 0.0;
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

std::vector<int> beamIdsFromJson(const QJsonObject& data) {
    std::vector<int> ids;
    const QJsonArray array = data.value(QStringLiteral("createdBeamElementIds")).toArray();
    ids.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& value : array) {
        const int id = value.toInt(0);
        if (id > 0 && std::find(ids.begin(), ids.end(), id) == ids.end()) {
            ids.push_back(id);
        }
    }
    return ids;
}

double totalBeamLength(const gt::model::GuiModel& model, const std::vector<int>& beamIds) {
    double length = 0.0;
    for (int id : beamIds) {
        const gt::model::BeamElement* beam = model.findBeamElement(id);
        if (beam == nullptr) {
            continue;
        }
        const double itemLength = (beam->referenceEnd - beam->referenceStart).norm();
        if (std::isfinite(itemLength) && itemLength > 0.0) {
            length += itemLength;
        }
    }
    return length;
}

double templatePlanArea(const QJsonObject& parameters, const QJsonObject& resultData) {
    const double explicitArea = positiveJsonNumber(parameters,
                                                  QStringLiteral("targetSteelReferenceArea"),
                                                  {QStringLiteral("referenceArea"),
                                                   QStringLiteral("planArea"),
                                                   QStringLiteral("projectedArea")});
    if (explicitArea > 0.0) {
        return explicitArea;
    }
    const double curveLength = jsonNumber(resultData,
                                          QStringLiteral("totalCurveLength"),
                                          jsonNumber(parameters, QStringLiteral("totalCurveLength"), 0.0, {QStringLiteral("curveLength")}));
    const double curveWidth = jsonNumber(resultData,
                                         QStringLiteral("width"),
                                         jsonNumber(parameters, QStringLiteral("width"), 0.0, {QStringLiteral("spanY")}));
    if (std::isfinite(curveLength) && std::isfinite(curveWidth) && curveLength > 0.0 && curveWidth > 0.0) {
        return curveLength * curveWidth;
    }
    const double spanX = jsonNumber(resultData,
                                    QStringLiteral("spanX"),
                                    jsonNumber(parameters,
                                               QStringLiteral("spanX"),
                                               jsonNumber(parameters, QStringLiteral("size"), 0.0, {QStringLiteral("span")}),
                                               {QStringLiteral("length")}));
    const double spanY = jsonNumber(resultData,
                                    QStringLiteral("spanY"),
                                    jsonNumber(parameters,
                                               QStringLiteral("spanY"),
                                               jsonNumber(parameters, QStringLiteral("size"), 0.0, {QStringLiteral("span")}),
                                               {QStringLiteral("width")}));
    if (std::isfinite(spanX) && std::isfinite(spanY) && spanX > 0.0 && spanY > 0.0) {
        return spanX * spanY;
    }
    const double span = jsonNumber(resultData,
                                   QStringLiteral("span"),
                                   jsonNumber(parameters, QStringLiteral("span"), 0.0, {QStringLiteral("size")}));
    if (resultData.value(QStringLiteral("template")).toString() == QStringLiteral("spherical_lattice_shell")
        && std::isfinite(span)
        && span > 0.0) {
        return kPi * span * span * 0.25;
    }
    return std::isfinite(span) && span > 0.0 ? span * span : 0.0;
}

double templateRepresentativeSpan(const QJsonObject& parameters, const QJsonObject& resultData) {
    const double explicitSpan = positiveJsonNumber(parameters,
                                                  QStringLiteral("targetSteelReferenceSpan"),
                                                  {QStringLiteral("referenceSpan"),
                                                   QStringLiteral("designSpan")});
    if (explicitSpan > 0.0) {
        return explicitSpan;
    }
    const double span = jsonNumber(resultData,
                                   QStringLiteral("span"),
                                   jsonNumber(parameters, QStringLiteral("span"), 0.0, {QStringLiteral("size")}));
    if (std::isfinite(span) && span > 0.0) {
        return span;
    }
    const double spanX = jsonNumber(resultData,
                                    QStringLiteral("spanX"),
                                    jsonNumber(parameters,
                                               QStringLiteral("spanX"),
                                               jsonNumber(parameters, QStringLiteral("size"), 0.0, {QStringLiteral("span")}),
                                               {QStringLiteral("length")}));
    const double spanY = jsonNumber(resultData,
                                    QStringLiteral("spanY"),
                                    jsonNumber(parameters,
                                               QStringLiteral("spanY"),
                                               jsonNumber(parameters, QStringLiteral("size"), 0.0, {QStringLiteral("span")}),
                                               {QStringLiteral("width")}));
    if (std::isfinite(spanX) && std::isfinite(spanY) && spanX > 0.0 && spanY > 0.0) {
        return std::max(spanX, spanY);
    }
    if (std::isfinite(spanX) && spanX > 0.0) {
        return spanX;
    }
    if (std::isfinite(spanY) && spanY > 0.0) {
        return spanY;
    }
    const double curveLength = jsonNumber(resultData,
                                          QStringLiteral("totalCurveLength"),
                                          jsonNumber(parameters, QStringLiteral("totalCurveLength"), 0.0, {QStringLiteral("curveLength")}));
    const double curveWidth = jsonNumber(resultData,
                                         QStringLiteral("width"),
                                         jsonNumber(parameters, QStringLiteral("width"), 0.0, {QStringLiteral("spanY")}));
    return std::max(curveLength, curveWidth);
}

double targetSteelMassKg(const QJsonObject& parameters, const QJsonObject& resultData) {
    double massKg = positiveJsonNumber(parameters,
                                      QStringLiteral("targetSteelMassKg"),
                                      {QStringLiteral("targetSteelWeightKg"),
                                       QStringLiteral("targetMassKg"),
                                       QStringLiteral("steelMassKg")});
    if (massKg > 0.0) {
        return massKg;
    }
    const double massTon = positiveJsonNumber(parameters,
                                             QStringLiteral("targetSteelMassT"),
                                             {QStringLiteral("targetSteelTonnage"),
                                              QStringLiteral("targetSteelWeightT"),
                                              QStringLiteral("targetMassT"),
                                              QStringLiteral("steelTonnage")});
    if (massTon > 0.0) {
        return massTon * 1000.0;
    }
    const double usageKgPerM2 = positiveJsonNumber(parameters,
                                                   QStringLiteral("targetSteelUsageKgPerM2"),
                                                   {QStringLiteral("targetSteelKgPerM2"),
                                                    QStringLiteral("steelUsageKgPerM2"),
                                                    QStringLiteral("steelKgPerM2")});
    if (usageKgPerM2 > 0.0) {
        const double area = templatePlanArea(parameters, resultData);
        if (area > 0.0) {
            return usageKgPerM2 * area;
        }
    }
    const double span = templateRepresentativeSpan(parameters, resultData);
    const double area = templatePlanArea(parameters, resultData);
    if (span > 0.0 && area > 0.0) {
        return span * area;
    }
    return 0.0;
}

QJsonObject chooseCircularTubeByMassPerLength(double targetMassPerLength) {
    QJsonObject output;
    if (!(targetMassPerLength > 0.0) || !std::isfinite(targetMassPerLength)) {
        return output;
    }
    QString errorMessage;
    QJsonObject query;
    query.insert(QStringLiteral("keyword"), QStringLiteral("space_frame"));
    query.insert(QStringLiteral("limit"), 200);
    const QJsonObject library = gt::sections::queryCircularTubeLibrary(query, &errorMessage);
    const QJsonArray items = library.value(QStringLiteral("items")).toArray();
    if (items.isEmpty()) {
        return output;
    }
    double bestAbsError = std::numeric_limits<double>::infinity();
    double bestMass = 0.0;
    QJsonObject best;
    for (const QJsonValue& value : items) {
        const QJsonObject item = value.toObject();
        const double mass = item.value(QStringLiteral("massPerLength_kg_per_m")).toDouble(0.0);
        if (!(mass > 0.0) || !std::isfinite(mass)) {
            continue;
        }
        const double absError = std::abs(mass - targetMassPerLength);
        if (absError < bestAbsError) {
            bestAbsError = absError;
            bestMass = mass;
            best = item;
        }
    }
    if (best.isEmpty()) {
        return output;
    }
    output.insert(QStringLiteral("selectedSection"), best);
    output.insert(QStringLiteral("selectedMassPerLengthKgPerM"), bestMass);
    output.insert(QStringLiteral("targetMassPerLengthKgPerM"), targetMassPerLength);
    output.insert(QStringLiteral("massPerLengthErrorKgPerM"), bestMass - targetMassPerLength);
    output.insert(QStringLiteral("massPerLengthRelativeError"),
                  targetMassPerLength > 0.0 ? (bestMass - targetMassPerLength) / targetMassPerLength : 0.0);
    return output;
}

bool applyCircularTubeToBeams(gt::model::GuiModel& model,
                              const std::vector<int>& beamIds,
                              const QJsonObject& section,
                              int* updatedCountOut) {
    if (updatedCountOut != nullptr) {
        *updatedCountOut = 0;
    }
    if (beamIds.empty() || section.isEmpty()) {
        return false;
    }
    gt::model::BeamElementBatchUpdate update;
    update.overwriteArea = true;
    update.overwriteInertiaY = true;
    update.overwriteInertiaZ = true;
    update.overwriteTorsionConstant = true;
    update.overwriteDensity = true;
    update.overwriteSection = true;
    update.area = section.value(QStringLiteral("area_m2")).toDouble(0.0);
    update.inertiaY = section.value(QStringLiteral("Iy_m4")).toDouble(0.0);
    update.inertiaZ = section.value(QStringLiteral("Iz_m4")).toDouble(0.0);
    update.torsionConstant = section.value(QStringLiteral("J_m4")).toDouble(0.0);
    update.density = 7850.0;
    update.sectionLibraryKind = QStringLiteral("circular_tube");
    update.sectionName = section.value(QStringLiteral("name")).toString().trimmed();
    update.sectionParameters = circularTubeSectionParameters(section);
    int failed = 0;
    const int updated = model.updateBeamElementsBatch(beamIds, update, &failed);
    if (updatedCountOut != nullptr) {
        *updatedCountOut = updated;
    }
    return updated > 0 && failed == 0;
}

void maybeApplyTargetSteelSection(gt::model::GuiModel& model,
                                  const QJsonObject& parameters,
                                  gt::ai::ToolResult* toolResult) {
    if (toolResult == nullptr || !toolResult->ok) {
        return;
    }
    if (!toolResult->data.value(QStringLiteral("sectionName")).toString().trimmed().isEmpty()) {
        return;
    }
    const std::vector<int> beamIds = beamIdsFromJson(toolResult->data);
    if (beamIds.empty()) {
        return;
    }
    const double totalLength = totalBeamLength(model, beamIds);
    const double targetMass = targetSteelMassKg(parameters, toolResult->data);
    if (!(totalLength > 0.0) || !(targetMass > 0.0)) {
        return;
    }
    const double targetMassPerLength = targetMass / totalLength;
    const QJsonObject selection = chooseCircularTubeByMassPerLength(targetMassPerLength);
    const QJsonObject section = selection.value(QStringLiteral("selectedSection")).toObject();
    if (section.isEmpty()) {
        return;
    }
    int updated = 0;
    if (!applyCircularTubeToBeams(model, beamIds, section, &updated)) {
        return;
    }

    const double selectedMassPerLength =
        selection.value(QStringLiteral("selectedMassPerLengthKgPerM")).toDouble(0.0);
    const double estimatedMass = selectedMassPerLength * totalLength;
    const double referenceArea = templatePlanArea(parameters, toolResult->data);
    const double representativeSpan = templateRepresentativeSpan(parameters, toolResult->data);
    QJsonObject estimate = selection;
    estimate.insert(QStringLiteral("targetSteelMassKg"), targetMass);
    estimate.insert(QStringLiteral("beamTotalLengthM"), totalLength);
    estimate.insert(QStringLiteral("referenceAreaM2"), referenceArea);
    estimate.insert(QStringLiteral("representativeSpanM"), representativeSpan);
    estimate.insert(QStringLiteral("targetSteelUsageKgPerM2"),
                    referenceArea > 0.0 ? targetMass / referenceArea : 0.0);
    estimate.insert(QStringLiteral("estimatedSteelMassKg"), estimatedMass);
    estimate.insert(QStringLiteral("updatedBeamElementCount"), updated);
    toolResult->data.insert(QStringLiteral("targetSteelSectionEstimate"), estimate);
    toolResult->data.insert(QStringLiteral("sectionLibraryKind"), QStringLiteral("circular_tube"));
    toolResult->data.insert(QStringLiteral("sectionName"), section.value(QStringLiteral("name")).toString());
    toolResult->data.insert(QStringLiteral("sectionParameters"), circularTubeSectionParameters(section));
    toolResult->message += QStringLiteral(" 已按目标用钢量估算并应用圆管截面 %1（目标 %2 kg/m，选用 %3 kg/m，估算总重 %4 kg）。")
                               .arg(section.value(QStringLiteral("name")).toString())
                               .arg(QString::number(targetMassPerLength, 'g', 3))
                               .arg(QString::number(selectedMassPerLength, 'g', 3))
                               .arg(QString::number(estimatedMass, 'g', 3));
}

// 索结构模板创建时求平衡的结论（失败时含原因，模型已按 type0 原参数建立）。
QString withCableEquilibriumMessage(const QString& message,
                                    const gt::templates::CableTemplateEquilibriumResult& equilibrium) {
    return equilibrium.attempted() ? message + QLatin1Char(' ') + equilibrium.message : message;
}

} // namespace

void MainWindow::registerAiTemplateTools() {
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
        {QStringLiteral("template.create_space_frame"),
         QStringLiteral("创建平面/柱面/球面双层梁单元网架（正放四角锥为主；球面网架用本工具，不要用单层网壳工具）。未指定 sectionName 时按目标用钢量估算圆管截面。详见 modelling 指南。"),
         gt::ai::toolSchema(R"JSON({"properties":{"kind":{"type":"string","enum":["flat","cylindrical","spherical"]},"name":{"type":"string"},"size":{"type":"number"},"spanX":{"type":"number"},"spanY":{"type":"number"},"divisions":{"type":"integer"},"divisionsX":{"type":"integer"},"divisionsY":{"type":"integer"},"depth":{"type":"number"},"rise":{"type":"number"},"radius":{"type":"number"},"doubleLayer":{"type":"boolean"},"denseGridLayer":{"type":"string","enum":["upper","lower"]},"includeDiagonals":{"type":"boolean"},"includeSupports":{"type":"boolean"},"supportMode":{"type":"string","enum":["corners","edges","four_edges","all","none"],"description":"corners 四角；edges/four_edges/all 周边所有节点；none 不设支座"},"E":{"type":"number"},"A":{"type":"number"},"Iy":{"type":"number"},"Iz":{"type":"number"},"J":{"type":"number"},"density":{"type":"number"},"poissonRatio":{"type":"number"},"sectionLibraryKind":{"type":"string"},"sectionName":{"type":"string"},"sectionParameters":{"type":"object"},"targetSteelMassKg":{"type":"number"},"targetSteelMassT":{"type":"number"},"targetSteelUsageKgPerM2":{"type":"number"},"targetSteelReferenceArea":{"type":"number"},"targetSteelReferenceSpan":{"type":"number"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 创建网架模板"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const gt::templates::SpaceFrameTemplateOptions options =
                gt::templates::spaceFrameTemplateOptionsFromJson(parameters);
            const gt::templates::SpaceFrameTemplateResult result =
                gt::templates::createSpaceFrame(guiModel_, options);
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            gt::ai::ToolResult toolResult{true, result.message, result.data};
            maybeApplyTargetSteelSection(guiModel_, parameters, &toolResult);
            finishStructuralMutation();
            return toolResult;
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("template.create_curve_grid_frame"),
         QStringLiteral("沿 3D 曲线/折线（curvePoints）平移生成单/双层曲线网格梁结构（depth>0 为双层）。未指定 sectionName 时按目标用钢量估算圆管截面。"),
         gt::ai::toolSchema(R"JSON({"required":["curvePoints"],"properties":{"name":{"type":"string"},"curvePoints":{"type":"array","items":{"type":"array","items":{"type":"number"}},"description":"[[x,y,z],...]"},"width":{"type":"number"},"widthDivisions":{"type":"integer"},"curveDivisions":{"type":"integer"},"targetCurveGridLength":{"type":"number"},"depth":{"type":"number"},"widthDirection":{"type":"array","items":{"type":"number"}},"layerOffsetDirection":{"type":"array","items":{"type":"number"}},"centerWidth":{"type":"boolean"},"includeSupports":{"type":"boolean"},"supportMode":{"type":"string","enum":["curve_ends","corners","edges","width_edges","none"]},"E":{"type":"number"},"A":{"type":"number"},"Iy":{"type":"number"},"Iz":{"type":"number"},"J":{"type":"number"},"density":{"type":"number"},"poissonRatio":{"type":"number"},"sectionLibraryKind":{"type":"string"},"sectionName":{"type":"string"},"sectionParameters":{"type":"object"},"targetSteelMassKg":{"type":"number"},"targetSteelMassT":{"type":"number"},"targetSteelUsageKgPerM2":{"type":"number"},"targetSteelReferenceArea":{"type":"number"},"targetSteelReferenceSpan":{"type":"number"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 创建曲线网格梁结构"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const gt::templates::CurveGridFrameTemplateOptions options =
                gt::templates::curveGridFrameTemplateOptionsFromJson(parameters);
            const gt::templates::CurveGridFrameTemplateResult result =
                gt::templates::createCurveGridFrame(guiModel_, options);
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            gt::ai::ToolResult toolResult{true, result.message, result.data};
            maybeApplyTargetSteelSection(guiModel_, parameters, &toolResult);
            finishStructuralMutation();
            return toolResult;
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("template.create_spherical_lattice_shell"),
         QStringLiteral("创建单层梁单元球面网壳（kiewitt/schwedler/three_way/geodesic；不用于双层网架）。未指定 sectionName 时按目标用钢量估算圆管截面。"),
         gt::ai::toolSchema(R"JSON({"properties":{"type":{"type":"string","enum":["kiewitt","schwedler","three_way","geodesic"]},"name":{"type":"string"},"span":{"type":"number"},"rise":{"type":"number"},"radialDivisions":{"type":"integer"},"circumferentialDivisions":{"type":"integer"},"frequency":{"type":"integer"},"includeSupports":{"type":"boolean"},"supportMode":{"type":"string","enum":["boundary","edges","corners","none"]},"E":{"type":"number"},"A":{"type":"number"},"Iy":{"type":"number"},"Iz":{"type":"number"},"J":{"type":"number"},"density":{"type":"number"},"poissonRatio":{"type":"number"},"sectionLibraryKind":{"type":"string"},"sectionName":{"type":"string"},"sectionParameters":{"type":"object"},"targetSteelMassKg":{"type":"number"},"targetSteelMassT":{"type":"number"},"targetSteelUsageKgPerM2":{"type":"number"},"targetSteelReferenceArea":{"type":"number"},"targetSteelReferenceSpan":{"type":"number"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 创建球面网壳模板"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const gt::templates::SphericalShellTemplateOptions options =
                gt::templates::sphericalShellTemplateOptionsFromJson(parameters);
            const gt::templates::SphericalShellTemplateResult result =
                gt::templates::createSphericalShell(guiModel_, options);
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            gt::ai::ToolResult toolResult{true, result.message, result.data};
            maybeApplyTargetSteelSection(guiModel_, parameters, &toolResult);
            finishStructuralMutation();
            return toolResult;
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("template.create_cable_net"),
         QStringLiteral("创建椭圆/矩形边界鞍形索网模板，支持创建时按 equilibriumMode（默认 form_finding）求平衡并转为 type1，椭圆边界可选 includeRingBeam=true 生成环梁。详见 templates 指南。"),
         gt::ai::toolSchema(R"JSON({"properties":{"type":{"type":"string","enum":["saddle"]},"name":{"type":"string"},"boundaryShape":{"type":"string","enum":["ellipse","rectangle"]},"spanX":{"type":"number"},"spanY":{"type":"number"},"divisionsX":{"type":"integer"},"divisionsY":{"type":"integer"},"riseX":{"type":"number"},"sagY":{"type":"number"},"equilibriumMode":{"type":"string","enum":["form_finding","force_finding","none"]},"maxCableForce":{"type":"number"},"initialForce":{"type":"number"},"carryingForce":{"type":"number"},"stabilizingForce":{"type":"number"},"carryingE":{"type":"number"},"carryingA":{"type":"number"},"carryingDensity":{"type":"number"},"stabilizingE":{"type":"number"},"stabilizingA":{"type":"number"},"stabilizingDensity":{"type":"number"},"includeSupports":{"type":"boolean"},"supportMode":{"type":"string","enum":["boundary","corners","x_edges","y_edges","none"]},"includeRingBeam":{"type":"boolean"},"ringBeamShape":{"type":"string","enum":["triangle","rhombus"]},"ringBeamWidth":{"type":"number"},"ringBeamHeight":{"type":"number"},"ringBeamDiagonals":{"type":"boolean"},"ringBeamSectionSpacing":{"type":"number"},"ringBeam":{"type":"object"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 创建索网模板"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const gt::templates::CableNetTemplateOptions options =
                gt::templates::cableNetTemplateOptionsFromJson(parameters);
            const gt::templates::CableNetTemplateResult result =
                gt::templates::createCableNet(guiModel_, options);
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            finishStructuralMutation();
            return gt::ai::ToolResult{true, withCableEquilibriumMessage(result.message, result.equilibrium), result.data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("template.create_cable_dome"),
         QStringLiteral("创建索穹顶模板（geiger/rib_ring、levy/sunflower），支持创建时按 equilibriumMode（默认 force_finding）求平衡及 includeRingBeam=true 边界环梁。详见 templates 指南。"),
         gt::ai::toolSchema(R"JSON({"properties":{"type":{"type":"string","enum":["rib_ring","geiger","sunflower","levy"]},"name":{"type":"string"},"span":{"type":"number"},"rise":{"type":"number"},"ringCount":{"type":"integer"},"radialDivisions":{"type":"integer"},"sectorCount":{"type":"integer"},"circumferentialDivisions":{"type":"integer"},"strutDrop":{"type":"number"},"centerStrutDrop":{"type":"number"},"ringStrutDrops":{"type":"array","items":{"type":"number"}},"strutDrops":{"type":"array","items":{"type":"number"}},"equilibriumMode":{"type":"string","enum":["force_finding","form_finding","none"]},"maxCableForce":{"type":"number"},"initialForce":{"type":"number"},"ridgeCableForce":{"type":"number"},"hoopCableForce":{"type":"number"},"diagonalCableForce":{"type":"number"},"cableE":{"type":"number"},"cableA":{"type":"number"},"cableDensity":{"type":"number"},"strutE":{"type":"number"},"strutA":{"type":"number"},"strutDensity":{"type":"number"},"includeSupports":{"type":"boolean"},"supportMode":{"type":"string","enum":["boundary","none"]},"includeRingBeam":{"type":"boolean"},"ringBeamShape":{"type":"string","enum":["triangle","rhombus"]},"ringBeamWidth":{"type":"number"},"ringBeamHeight":{"type":"number"},"ringBeamDiagonals":{"type":"boolean"},"ringBeamSectionSpacing":{"type":"number"},"ringBeam":{"type":"object"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 创建索穹顶模板"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const gt::templates::CableDomeTemplateOptions options =
                gt::templates::cableDomeTemplateOptionsFromJson(parameters);
            gt::templates::CableDomeTemplateResult result;
            try {
                result = gt::templates::createCableDome(guiModel_, options);
            } catch (const std::exception& exception) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("创建索穹顶模板时发生异常：%1").arg(QString::fromUtf8(exception.what())),
                    {}};
            } catch (...) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("创建索穹顶模板时发生未知异常。"), {}};
            }
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            finishStructuralMutation();
            return gt::ai::ToolResult{true, withCableEquilibriumMessage(result.message, result.equilibrium), result.data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("template.create_cable_truss"),
         QStringLiteral("创建椭圆外环、中部开口的轮辐式/车辐式索桁架屋盖模板，支持创建时按 equilibriumMode（默认 force_finding）求平衡及 includeRingBeam=true 外压环梁。详见 templates 指南。"),
         gt::ai::toolSchema(R"JSON({"properties":{"name":{"type":"string"},"outerSemiAxisX":{"type":"number"},"outerSemiAxisY":{"type":"number"},"span":{"type":"number"},"innerSemiAxisX":{"type":"number"},"innerSemiAxisY":{"type":"number"},"openingRatio":{"type":"number"},"sectorCount":{"type":"integer"},"radialDivisions":{"type":"integer"},"innerRingDepth":{"type":"number"},"outerRingHeight":{"type":"number"},"innerRingHeight":{"type":"number"},"saddleHeight":{"type":"number"},"upperSag":{"type":"number"},"lowerSag":{"type":"number"},"equilibriumMode":{"type":"string","enum":["force_finding","form_finding","none"]},"maxCableForce":{"type":"number"},"initialForce":{"type":"number"},"upperRadialForce":{"type":"number"},"lowerRadialForce":{"type":"number"},"ringCableForce":{"type":"number"},"cableE":{"type":"number"},"cableA":{"type":"number"},"cableDensity":{"type":"number"},"strutE":{"type":"number"},"strutA":{"type":"number"},"strutDensity":{"type":"number"},"includeSupports":{"type":"boolean"},"supportMode":{"type":"string","enum":["outer_ring","none"]},"includeRingBeam":{"type":"boolean"},"ringBeamShape":{"type":"string","enum":["triangle","rhombus"]},"ringBeamWidth":{"type":"number"},"ringBeamHeight":{"type":"number"},"ringBeamDiagonals":{"type":"boolean"},"ringBeamSectionSpacing":{"type":"number"},"ringBeam":{"type":"object"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 创建轮辐式索桁架模板"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const gt::templates::CableTrussTemplateOptions options =
                gt::templates::cableTrussTemplateOptionsFromJson(parameters);
            gt::templates::CableTrussTemplateResult result;
            try {
                result = gt::templates::createCableTruss(guiModel_, options);
            } catch (const std::exception& exception) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("创建轮辐式索桁架模板时发生异常：%1").arg(QString::fromUtf8(exception.what())),
                    {}};
            } catch (...) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("创建轮辐式索桁架模板时发生未知异常。"), {}};
            }
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            finishStructuralMutation();
            return gt::ai::ToolResult{true, withCableEquilibriumMessage(result.message, result.equilibrium), result.data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("template.create_ring_truss"),
         QStringLiteral("沿圆/椭圆环创建三角形或菱形截面的空间管桁架（环桁架，全梁单元，含横隔框与斜腹杆）。详见 templates 指南。"),
         gt::ai::toolSchema(R"JSON({"properties":{"name":{"type":"string"},"sectionShape":{"type":"string","enum":["triangle","rhombus"]},"chordCount":{"type":"integer","enum":[3,4]},"semiAxisX":{"type":"number"},"semiAxisY":{"type":"number"},"span":{"type":"number"},"segmentCount":{"type":"integer"},"width":{"type":"number"},"height":{"type":"number"},"centerHeight":{"type":"number"},"saddleHeight":{"type":"number"},"includeFrames":{"type":"boolean"},"includeDiagonals":{"type":"boolean"},"includeSupports":{"type":"boolean"},"supportMode":{"type":"string","enum":["bottom_chord","inner_chord","none"]},"E":{"type":"number"},"A":{"type":"number"},"Iy":{"type":"number"},"Iz":{"type":"number"},"J":{"type":"number"},"density":{"type":"number"},"poissonRatio":{"type":"number"},"sectionLibraryKind":{"type":"string"},"sectionName":{"type":"string"},"sectionParameters":{"type":"object"},"targetSteelMassKg":{"type":"number"},"targetSteelMassT":{"type":"number"},"targetSteelUsageKgPerM2":{"type":"number"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 创建环桁架模板"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const gt::templates::RingTrussTemplateOptions options =
                gt::templates::ringTrussTemplateOptionsFromJson(parameters);
            gt::templates::RingTrussTemplateResult result;
            try {
                result = gt::templates::createRingTruss(guiModel_, options);
            } catch (const std::exception& exception) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("创建环桁架模板时发生异常：%1").arg(QString::fromUtf8(exception.what())),
                    {}};
            } catch (...) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("创建环桁架模板时发生未知异常。"), {}};
            }
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            gt::ai::ToolResult toolResult{true, result.message, result.data};
            maybeApplyTargetSteelSection(guiModel_, parameters, &toolResult);
            finishStructuralMutation();
            return toolResult;
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("template.create_string_truss"),
         QStringLiteral("创建空间张弦桁架模板（inverted_triangle 倒三角/rectangle 矩形/upright_triangle 正三角上弦管桁架 + 竖向/面内 V 形二力杆斜撑 + 分段或滑动连续下弦预应力拉索），支持单榀与多榀并列、纵向系杆与屋面水平支撑。详见 templates 指南。"),
         gt::ai::toolSchema(R"JSON({"properties":{"name":{"type":"string"},"sectionShape":{"type":"string","enum":["inverted_triangle","rectangle","upright_triangle"]},"cableLayout":{"type":"string","enum":["single","double"]},"span":{"type":"number"},"divisions":{"type":"integer"},"archRise":{"type":"number"},"trussDepth":{"type":"number"},"endTrussDepth":{"type":"number"},"trussWidth":{"type":"number"},"cableSag":{"type":"number"},"supportHeight":{"type":"number"},"strutInterval":{"type":"integer"},"strutStyle":{"type":"string","enum":["vertical","v_shape"]},"vStrutSpanPanels":{"type":"integer"},"includeFrames":{"type":"boolean"},"includeDiagonals":{"type":"boolean"},"trussCount":{"type":"integer"},"trussSpacing":{"type":"number"},"includeLongitudinalTies":{"type":"boolean"},"includeLowerTies":{"type":"boolean"},"roofBracingMode":{"type":"string","enum":["end_bays","all_bays","none"]},"includeSupports":{"type":"boolean"},"supportMode":{"type":"string","enum":["pinned_roller","pinned","fixed","none"]},"continuousSlidingCable":{"type":"boolean"},"cableAnalysisType":{"type":"integer","enum":[0,1]},"cablePrestress":{"type":"number"},"cableE":{"type":"number"},"cableA":{"type":"number"},"cableDensity":{"type":"number"},"strutE":{"type":"number"},"strutA":{"type":"number"},"strutDensity":{"type":"number"},"chordE":{"type":"number"},"chordA":{"type":"number"},"chordIy":{"type":"number"},"chordIz":{"type":"number"},"chordJ":{"type":"number"},"chordDensity":{"type":"number"},"webE":{"type":"number"},"webA":{"type":"number"},"webIy":{"type":"number"},"webIz":{"type":"number"},"webJ":{"type":"number"},"webDensity":{"type":"number"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 创建张弦桁架模板"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const gt::templates::StringTrussTemplateOptions options =
                gt::templates::stringTrussTemplateOptionsFromJson(parameters);
            gt::templates::StringTrussTemplateResult result;
            try {
                result = gt::templates::createStringTruss(guiModel_, options);
            } catch (const std::exception& exception) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("创建张弦桁架模板时发生异常：%1").arg(QString::fromUtf8(exception.what())),
                    {}};
            } catch (...) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("创建张弦桁架模板时发生未知异常。"), {}};
            }
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            finishStructuralMutation();
            return gt::ai::ToolResult{true, result.message, result.data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("template.create_transmission_line"),
         QStringLiteral("创建多基输电塔线模板（cup 酒杯型/cat_head 猫头型/drum 鼓型格构塔 + 悬链线导线/地线 + 绝缘子串）。后续静力/动力分析建议设 solverAlgorithm=damped_newton。详见 templates 指南。"),
         gt::ai::toolSchema(R"JSON({"properties":{"name":{"type":"string"},"towerType":{"type":"string","enum":["cup","cat_head","drum"]},"towerCount":{"type":"integer"},"spanLength":{"type":"number"},"elevationStep":{"type":"number"},"nominalHeight":{"type":"number"},"baseWidth":{"type":"number"},"waistWidth":{"type":"number"},"panelHeight":{"type":"number"},"bracing":{"type":"string","enum":["x","single"]},"crossarmLength":{"type":"number"},"headHeight":{"type":"number"},"crossarmDepth":{"type":"number"},"groundWireHeight":{"type":"number"},"insulatorLength":{"type":"number"},"insulatorE":{"type":"number"},"insulatorA":{"type":"number"},"insulatorDensity":{"type":"number"},"includeConductors":{"type":"boolean"},"includeGroundWires":{"type":"boolean"},"cableSegmentLength":{"type":"number"},"cableSegments":{"type":"integer"},"cableAnalysisType":{"type":"integer","enum":[0,1]},"conductorSag":{"type":"number"},"conductorTension":{"type":"number"},"conductorE":{"type":"number"},"conductorA":{"type":"number"},"conductorDensity":{"type":"number"},"groundWireSag":{"type":"number"},"groundWireTension":{"type":"number"},"groundWireE":{"type":"number"},"groundWireA":{"type":"number"},"groundWireDensity":{"type":"number"},"legE":{"type":"number"},"legA":{"type":"number"},"legIy":{"type":"number"},"legIz":{"type":"number"},"legJ":{"type":"number"},"legDensity":{"type":"number"},"legSectionLibraryKind":{"type":"string"},"legSectionName":{"type":"string"},"legSectionParameters":{"type":"object"},"braceE":{"type":"number"},"braceA":{"type":"number"},"braceIy":{"type":"number"},"braceIz":{"type":"number"},"braceJ":{"type":"number"},"braceDensity":{"type":"number"},"braceSectionLibraryKind":{"type":"string"},"braceSectionName":{"type":"string"},"braceSectionParameters":{"type":"object"},"supportMode":{"type":"string","enum":["pinned","fixed","none"]}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 创建输电塔线模板"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const gt::templates::TransmissionTowerTemplateOptions options =
                gt::templates::transmissionTowerTemplateOptionsFromJson(parameters);
            gt::templates::TransmissionTowerTemplateResult result;
            try {
                result = gt::templates::createTransmissionLine(guiModel_, options);
            } catch (const std::exception& exception) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("创建输电塔线模板时发生异常：%1").arg(QString::fromUtf8(exception.what())),
                    {}};
            } catch (...) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("创建输电塔线模板时发生未知异常。"), {}};
            }
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            finishStructuralMutation();
            return gt::ai::ToolResult{true, result.message, result.data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("template.create_inflatable_capsule"),
         QStringLiteral("创建建筑用半胶囊型充气膜结构模板。详细参数合同仅在识别到充气膜/半胶囊建模意图，或选择本工具后，通过 inflatable_capsule_template 指南包渐进加载。"),
         {}},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 创建胶囊型充气膜结构"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const gt::templates::InflatableCapsuleTemplateOptions options =
                gt::templates::inflatableCapsuleTemplateOptionsFromJson(parameters);
            gt::templates::InflatableCapsuleTemplateResult result;
            try {
                result = gt::templates::createInflatableCapsule(guiModel_, options);
            } catch (const std::exception& exception) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("创建胶囊型充气膜结构时发生异常：%1").arg(QString::fromUtf8(exception.what())),
                    {}};
            } catch (...) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("创建胶囊型充气膜结构时发生未知异常。"), {}};
            }
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            finishStructuralMutation();
            return gt::ai::ToolResult{true, result.message, result.data};
        });
}
