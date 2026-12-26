#include "MainWindow.h"
#include "model/ConstraintValidationService.h"
#include "model/ImportReviewGroup.h"

#include "model/GuiModel.h"
#include "model/GroupingService.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QSet>
#include <QVariant>
#include <QVector>
#include <QVector3D>

#include <algorithm>
#include <array>
#include <utility>
#include <vector>

namespace {

QVector3D vec3FromJson(const QJsonObject& object, const char* xKey, const char* yKey, const char* zKey) {
    return QVector3D(static_cast<float>(object.value(QString::fromLatin1(xKey)).toDouble()),
                     static_cast<float>(object.value(QString::fromLatin1(yKey)).toDouble()),
                     static_cast<float>(object.value(QString::fromLatin1(zKey)).toDouble()));
}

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

QVector<int> intQVectorFromJsonArray(const QJsonArray& array) {
    QVector<int> values;
    QSet<int> seen;
    for (const QJsonValue& value : array) {
        const int id = intFromJsonValue(value);
        if (id > 0 && !seen.contains(id)) {
            seen.insert(id);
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

QJsonArray vector3Json(const QVector3D& value) {
    QJsonArray array;
    array.push_back(value.x());
    array.push_back(value.y());
    array.push_back(value.z());
    return array;
}

QVector3D vector3FromJsonObject(const QJsonObject& object,
                                const QString& arrayKey,
                                const char* xKey,
                                const char* yKey,
                                const char* zKey,
                                const QVector3D& fallback) {
    const QJsonArray array = object.value(arrayKey).toArray();
    if (array.size() >= 3) {
        return QVector3D(static_cast<float>(array[0].toDouble(fallback.x())),
                         static_cast<float>(array[1].toDouble(fallback.y())),
                         static_cast<float>(array[2].toDouble(fallback.z())));
    }
    return QVector3D(static_cast<float>(object.value(QLatin1String(xKey)).toDouble(fallback.x())),
                     static_cast<float>(object.value(QLatin1String(yKey)).toDouble(fallback.y())),
                     static_cast<float>(object.value(QLatin1String(zKey)).toDouble(fallback.z())));
}

std::array<bool, 3> bool3FromJsonObject(const QJsonObject& object,
                                        const QString& arrayKey,
                                        const char* xKey,
                                        const char* yKey,
                                        const char* zKey,
                                        const std::array<bool, 3>& fallback) {
    std::array<bool, 3> values = fallback;
    const QJsonArray array = object.value(arrayKey).toArray();
    if (array.size() >= 3) {
        values[0] = array[0].toBool(values[0]);
        values[1] = array[1].toBool(values[1]);
        values[2] = array[2].toBool(values[2]);
        return values;
    }
    if (object.contains(QLatin1String(xKey))) {
        values[0] = object.value(QLatin1String(xKey)).toBool(values[0]);
    }
    if (object.contains(QLatin1String(yKey))) {
        values[1] = object.value(QLatin1String(yKey)).toBool(values[1]);
    }
    if (object.contains(QLatin1String(zKey))) {
        values[2] = object.value(QLatin1String(zKey)).toBool(values[2]);
    }
    return values;
}

} // namespace

void MainWindow::registerAiModelTools() {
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
        {QStringLiteral("model.clear_all"), QStringLiteral("重建模型前清空当前建模模型。"), gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this](const QJsonObject&) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 清空模型"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const int oldNodeCount = static_cast<int>(guiModel_.generalizedNodes().size());
            const int oldLineElementCount = static_cast<int>(guiModel_.elements().size());
            const int oldBeamElementCount = static_cast<int>(guiModel_.beamElements().size());
            const int oldPointLoadCount = static_cast<int>(guiModel_.loads().size());
            const int oldLineLoadCount = static_cast<int>(guiModel_.lineLoads().size());
            const int oldSurfaceLoadCount = static_cast<int>(guiModel_.surfaceLoads().size());
            const int oldTemperatureLoadCount = static_cast<int>(guiModel_.temperatureLoads().size());
            const int oldConstraintCount = static_cast<int>(guiModel_.constraints().size());
            const int oldSuperElementCount = static_cast<int>(guiModel_.superElements().size());

            guiModel_.clear();
            ++modellingModelVersion_;
            clearViewportSelection();
            resetTopologyDesignState();
            resetParameterDesignState();
            resetShapeDesignState();
            resetAnalysisTaskState(true);
            clearModellingUndoHistory();
            refreshModelTreeView();
            refreshTaskTreeView();
            updateDesignTreeUi();
            refreshSceneModelBindings();
            markProjectDirty();

            QJsonObject data;
            data.insert(QStringLiteral("cleared"), true);
            data.insert(QStringLiteral("oldGeneralizedNodes"), oldNodeCount);
            data.insert(QStringLiteral("oldLineElements"), oldLineElementCount);
            data.insert(QStringLiteral("oldBeamElements"), oldBeamElementCount);
            data.insert(QStringLiteral("oldPointLoads"), oldPointLoadCount);
            data.insert(QStringLiteral("oldLineLoads"), oldLineLoadCount);
            data.insert(QStringLiteral("oldSurfaceLoads"), oldSurfaceLoadCount);
            data.insert(QStringLiteral("oldTemperatureLoads"), oldTemperatureLoadCount);
            data.insert(QStringLiteral("oldConstraints"), oldConstraintCount);
            data.insert(QStringLiteral("oldSuperElements"), oldSuperElementCount);
            return gt::ai::ToolResult{true, QStringLiteral("模型已清空。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.create_single_nodes"), QStringLiteral("创建单节点。参数: nodes [{name,x,y,z,mass,density}]。density 保存到广义节点上；当节点具有刚体网格几何时，自重和模态质量由密度与网格体积贡献。"), gt::ai::toolSchema(R"JSON({"required":["nodes"],"properties":{"nodes":{"type":"array","items":{"type":"object","required":["x","y","z"],"properties":{"name":{"type":"string"},"x":{"type":"number"},"y":{"type":"number"},"z":{"type":"number"},"mass":{"type":"number","description":"kg"},"density":{"type":"number","description":"kg/m3"}}}}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const QJsonArray nodes = parameters.value(QStringLiteral("nodes")).toArray();
            if (nodes.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("未提供节点。"), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 创建节点"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray created;
            for (const QJsonValue& value : nodes) {
                const QJsonObject object = value.toObject();
                const int index = static_cast<int>(guiModel_.generalizedNodes().size()) + 1;
                const QString name = object.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                         ? QStringLiteral("AI Rigid %1").arg(index)
                                         : object.value(QStringLiteral("name")).toString().trimmed();
                const int id = guiModel_.addSingleNode(
                    name,
                    QVector3D(static_cast<float>(object.value(QStringLiteral("x")).toDouble()),
                              static_cast<float>(object.value(QStringLiteral("y")).toDouble()),
                              static_cast<float>(object.value(QStringLiteral("z")).toDouble())),
                    static_cast<float>(object.value(QStringLiteral("mass")).toDouble(0.0)),
                    object.value(QStringLiteral("density")).toDouble(0.0));
                if (id > 0) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), id);
                    item.insert(QStringLiteral("nodeId"), id);
                    if (const gt::model::GeneralizedNode* createdNode = guiModel_.findGeneralizedNode(id);
                        createdNode != nullptr && !createdNode->subnodes.empty()) {
                        item.insert(QStringLiteral("subnodeId"), createdNode->subnodes.front().id);
                    }
                    item.insert(QStringLiteral("name"), name);
                    if (const gt::model::GeneralizedNode* createdNode = guiModel_.findGeneralizedNode(id)) {
                        item.insert(QStringLiteral("density"), createdNode->density);
                        item.insert(QStringLiteral("effectiveMass"), gt::model::generalizedNodeEffectiveMass(*createdNode));
                    }
                    created.push_back(item);
                }
            }
            if (created.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("没有创建有效节点。"), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            return gt::ai::ToolResult{true, QStringLiteral("节点已创建。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.create_rigid_primitives"), QStringLiteral("创建刚体基础几何节点。参数: primitives [{type,name,x,y,z,mass,density,...}]。类型: ring,cuboid,triangle,prism,cylinder,cone,sphere。density 单位 kg/m3，会与网格体积一起用于自重和模态质量。"), gt::ai::toolSchema(R"JSON({"required":["primitives"],"properties":{"primitives":{"type":"array","items":{"type":"object","required":["type"],"properties":{"type":{"type":"string","enum":["ring","cuboid","triangle","prism","cylinder","cone","sphere"]},"name":{"type":"string"},"x":{"type":"number"},"y":{"type":"number"},"z":{"type":"number"},"mass":{"type":"number"},"density":{"type":"number","description":"kg/m3"},"radius":{"type":"number"},"segments":{"type":"integer"},"nx":{"type":"number"},"ny":{"type":"number"},"nz":{"type":"number"},"length":{"type":"number"},"width":{"type":"number"},"height":{"type":"number"},"x1":{"type":"number"},"y1":{"type":"number"},"z1":{"type":"number"},"x2":{"type":"number"},"y2":{"type":"number"},"z2":{"type":"number"},"x3":{"type":"number"},"y3":{"type":"number"},"z3":{"type":"number"},"sides":{"type":"integer"},"bottomRadius":{"type":"number"},"topRadius":{"type":"number"},"baseRadius":{"type":"number"},"latitudeSegments":{"type":"integer"},"longitudeSegments":{"type":"integer"}}}}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const QJsonArray primitives = parameters.value(QStringLiteral("primitives")).toArray();
            if (primitives.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("未提供刚体基础几何。"), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 创建刚体基础几何"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray created;
            for (const QJsonValue& value : primitives) {
                const QJsonObject object = value.toObject();
                const QString type = object.value(QStringLiteral("type")).toString().trimmed().toLower();
                const int index = static_cast<int>(guiModel_.generalizedNodes().size()) + 1;
                const QString name = object.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                         ? QStringLiteral("AI Membrane %1").arg(index)
                                         : object.value(QStringLiteral("name")).toString().trimmed();
                const float mass = static_cast<float>(object.value(QStringLiteral("mass")).toDouble(0.0));
                const double density = object.value(QStringLiteral("density")).toDouble(0.0);
                int id = 0;
                if (type == QStringLiteral("ring")) {
                    id = guiModel_.addRingNode(name,
                                               vec3FromJson(object, "x", "y", "z"),
                                               object.value(QStringLiteral("radius")).toDouble(1.0),
                                               std::max(3, object.value(QStringLiteral("segments")).toInt(16)),
                                               QVector3D(static_cast<float>(object.value(QStringLiteral("nx")).toDouble(0.0)),
                                                         static_cast<float>(object.value(QStringLiteral("ny")).toDouble(0.0)),
                                                         static_cast<float>(object.value(QStringLiteral("nz")).toDouble(1.0))),
                                               mass,
                                               density);
                } else if (type == QStringLiteral("cuboid")) {
                    id = guiModel_.addCuboidNode(name,
                                                 vec3FromJson(object, "x", "y", "z"),
                                                 object.value(QStringLiteral("length")).toDouble(1.0),
                                                 object.value(QStringLiteral("width")).toDouble(1.0),
                                                 object.value(QStringLiteral("height")).toDouble(1.0),
                                                 mass,
                                                 density);
                } else if (type == QStringLiteral("triangle")) {
                    id = guiModel_.addTriangleNode(name,
                                                   QVector3D(static_cast<float>(object.value(QStringLiteral("x1")).toDouble()),
                                                             static_cast<float>(object.value(QStringLiteral("y1")).toDouble()),
                                                             static_cast<float>(object.value(QStringLiteral("z1")).toDouble())),
                                                   QVector3D(static_cast<float>(object.value(QStringLiteral("x2")).toDouble()),
                                                             static_cast<float>(object.value(QStringLiteral("y2")).toDouble()),
                                                             static_cast<float>(object.value(QStringLiteral("z2")).toDouble())),
                                                   QVector3D(static_cast<float>(object.value(QStringLiteral("x3")).toDouble()),
                                                             static_cast<float>(object.value(QStringLiteral("y3")).toDouble()),
                                                             static_cast<float>(object.value(QStringLiteral("z3")).toDouble())),
                                                   mass,
                                                   density);
                } else if (type == QStringLiteral("prism")) {
                    id = guiModel_.addPrismNode(name,
                                                vec3FromJson(object, "x", "y", "z"),
                                                std::max(3, object.value(QStringLiteral("sides")).toInt(6)),
                                                object.value(QStringLiteral("bottomRadius")).toDouble(1.0),
                                                object.value(QStringLiteral("topRadius")).toDouble(1.0),
                                                object.value(QStringLiteral("height")).toDouble(1.0),
                                                mass,
                                                density);
                } else if (type == QStringLiteral("cylinder")) {
                    id = guiModel_.addCylinderNode(name,
                                                   vec3FromJson(object, "x", "y", "z"),
                                                   object.value(QStringLiteral("radius")).toDouble(1.0),
                                                   object.value(QStringLiteral("height")).toDouble(1.0),
                                                   std::max(3, object.value(QStringLiteral("segments")).toInt(16)),
                                                   mass,
                                                   density);
                } else if (type == QStringLiteral("cone")) {
                    id = guiModel_.addConeNode(name,
                                               vec3FromJson(object, "x", "y", "z"),
                                               object.value(QStringLiteral("baseRadius")).toDouble(1.0),
                                               object.value(QStringLiteral("height")).toDouble(1.0),
                                               std::max(3, object.value(QStringLiteral("segments")).toInt(16)),
                                               mass,
                                               density);
                } else if (type == QStringLiteral("sphere")) {
                    id = guiModel_.addSphereNode(name,
                                                 vec3FromJson(object, "x", "y", "z"),
                                                 object.value(QStringLiteral("radius")).toDouble(1.0),
                                                 std::max(3, object.value(QStringLiteral("latitudeSegments")).toInt(12)),
                                                 std::max(3, object.value(QStringLiteral("longitudeSegments")).toInt(24)),
                                                 mass,
                                                 density);
                }
                if (id > 0) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), id);
                    item.insert(QStringLiteral("name"), name);
                    item.insert(QStringLiteral("type"), type);
                    item.insert(QStringLiteral("density"), density);
                    if (const gt::model::GeneralizedNode* createdNode = guiModel_.findGeneralizedNode(id)) {
                        item.insert(QStringLiteral("meshVolume"), gt::model::generalizedNodeMeshVolume(*createdNode));
                        item.insert(QStringLiteral("effectiveMass"), gt::model::generalizedNodeEffectiveMass(*createdNode));
                    }
                    created.push_back(item);
                }
            }
            if (created.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("没有创建有效刚体基础几何。"), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            return gt::ai::ToolResult{true, QStringLiteral("刚体基础几何已创建。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.divide_cable"), QStringLiteral("划分一个索/杆单元。参数: elementId, segmentCount。"), gt::ai::toolSchema(R"JSON({"required":["elementId","segmentCount"],"properties":{"elementId":{"type":"integer"},"segmentCount":{"type":"integer"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const int elementId = parameters.value(QStringLiteral("elementId")).toInt();
            const int count = parameters.value(QStringLiteral("segmentCount")).toInt();
            if (elementId <= 0 || count < 2) {
                return gt::ai::ToolResult{false, QStringLiteral("elementId 或 segmentCount 无效。"), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 划分索/杆"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const std::vector<int> ids = guiModel_.divideCableElement(elementId, count);
            if (ids.empty()) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("索/杆划分失败。"), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("newElementIds"), idJsonArray(ids));
            return gt::ai::ToolResult{true, QStringLiteral("索/杆已划分。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.merge_cables"), QStringLiteral("合并索/杆单元。固定 schema: elementIds 数组，至少包含两个线单元 id。"), gt::ai::toolSchema(R"JSON({"required":["elementIds"],"properties":{"elementIds":{"type":"array","items":{"type":"integer"},"description":"至少两个 Cable 线单元"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const std::vector<int> ids = intVectorFromJsonArray(parameters.value(QStringLiteral("elementIds")).toArray());
            if (ids.size() < 2) {
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("elementIds 必须包含至少两个有效索/杆 id。请先用 query.selection 查询当前选择。"),
                    {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 合并索/杆"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QString error;
            const int id = guiModel_.mergeCableElementsToContinuousCable(ids, &error);
            if (id <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, error.isEmpty() ? QStringLiteral("索/杆合并失败。") : error, {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("newElementId"), id);
            return gt::ai::ToolResult{true, QStringLiteral("索/杆已合并。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.merge_nodes"), QStringLiteral("合并广义节点。参数: nodeIds。"), gt::ai::toolSchema(R"JSON({"required":["nodeIds"],"properties":{"nodeIds":{"type":"array","items":{"type":"integer"}}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const std::vector<int> ids = intVectorFromJsonArray(parameters.value(QStringLiteral("nodeIds")).toArray());
            if (ids.size() < 2) {
                return gt::ai::ToolResult{false, QStringLiteral("至少需要两个节点 id。"), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 合并节点"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QString error;
            const int id = guiModel_.mergeGeneralizedNodes(ids, &error);
            if (id <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, error.isEmpty() ? QStringLiteral("节点合并失败。") : error, {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("newNodeId"), id);
            return gt::ai::ToolResult{true, QStringLiteral("节点已合并。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.delete_items"), QStringLiteral("按 id 删除对象。"), gt::ai::toolSchema(R"JSON({"properties":{"nodeIds":{"type":"array","items":{"type":"integer"}},"lineElementIds":{"type":"array","items":{"type":"integer"}},"beamElementIds":{"type":"array","items":{"type":"integer"}},"pointLoadIds":{"type":"array","items":{"type":"integer"}},"lineLoadIds":{"type":"array","items":{"type":"integer"}},"surfaceLoadIds":{"type":"array","items":{"type":"integer"}},"temperatureLoadIds":{"type":"array","items":{"type":"integer"}},"inflationLoadIds":{"type":"array","items":{"type":"integer"}},"constraintIds":{"type":"array","items":{"type":"integer"}},"superElementIds":{"type":"array","items":{"type":"integer"}}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const QVector<int> elementIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("lineElementIds")).toArray());
            const QVector<int> beamIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("beamElementIds")).toArray());
            const std::vector<int> nodeIds = intVectorFromJsonArray(parameters.value(QStringLiteral("nodeIds")).toArray());
            const std::vector<int> loadIds = intVectorFromJsonArray(parameters.value(QStringLiteral("pointLoadIds")).toArray());
            const std::vector<int> lineLoadIds = intVectorFromJsonArray(parameters.value(QStringLiteral("lineLoadIds")).toArray());
            const std::vector<int> surfaceLoadIds = intVectorFromJsonArray(parameters.value(QStringLiteral("surfaceLoadIds")).toArray());
            const std::vector<int> temperatureLoadIds = intVectorFromJsonArray(parameters.value(QStringLiteral("temperatureLoadIds")).toArray());
            const std::vector<int> constraintIds = intVectorFromJsonArray(parameters.value(QStringLiteral("constraintIds")).toArray());
            const std::vector<int> superElementIds = intVectorFromJsonArray(parameters.value(QStringLiteral("superElementIds")).toArray());
            const bool structural = !elementIds.isEmpty()
                                    || !beamIds.isEmpty()
                                    || !nodeIds.empty()
                                    || !constraintIds.empty()
                                    || !superElementIds.empty();
            const std::vector<int> inflationLoadIds = intVectorFromJsonArray(parameters.value(QStringLiteral("inflationLoadIds")).toArray());
            const bool any = structural || !loadIds.empty() || !lineLoadIds.empty() || !surfaceLoadIds.empty()
                             || !temperatureLoadIds.empty() || !inflationLoadIds.empty();
            if (!any) {
                return gt::ai::ToolResult{false, QStringLiteral("未提供 id。"), {}};
            }
            if (!prepareModellingMutation(structural ? ModellingMutationImpact::StructuralInvalidating : ModellingMutationImpact::AnalysisInputOnly,
                                          QStringLiteral("AI 删除对象"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            int removed = 0;
            removed += guiModel_.removeElements(elementIds);
            removed += guiModel_.removeBeamElements(beamIds);
            for (int id : nodeIds) if (guiModel_.removeGeneralizedNode(id)) ++removed;
            for (int id : loadIds) if (guiModel_.removeLoad(id)) ++removed;
            for (int id : lineLoadIds) if (guiModel_.removeLineLoad(id)) ++removed;
            for (int id : surfaceLoadIds) if (guiModel_.removeSurfaceLoad(id)) ++removed;
            for (int id : temperatureLoadIds) if (guiModel_.removeTemperatureLoad(id)) ++removed;
            for (int id : inflationLoadIds) if (guiModel_.removeInflationLoad(id)) ++removed;
            for (int id : constraintIds) if (guiModel_.removeConstraint(id)) ++removed;
            for (int id : superElementIds) if (guiModel_.removeSuperElement(id)) ++removed;
            if (removed <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("没有删除任何对象。"), {}};
            }
            clearViewportSelection();
            if (structural) {
                finishStructuralMutation();
            } else {
                refreshModelTreeView();
                markProjectDirty();
            }
            QJsonObject data;
            data.insert(QStringLiteral("removed"), removed);
            return gt::ai::ToolResult{true, QStringLiteral("对象已删除。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("group.query"), QStringLiteral("查询当前模型的分组信息（节点组/线单元组/梁单元组）。参数: targetType?(nodes|elements|beams, 缺省返回全部), includeMembers?(默认 true, false 时只返回成员数量)。"), gt::ai::toolSchema(R"JSON({"properties":{"targetType":{"type":"string","enum":["nodes","elements","beams"],"description":"省略则返回全部"},"includeMembers":{"type":"boolean"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            QString targetType = parameters.value(QStringLiteral("targetType")).toString().trimmed().toLower();
            if (targetType == QStringLiteral("node")) {
                targetType = QStringLiteral("nodes");
            } else if (targetType == QStringLiteral("element") || targetType == QStringLiteral("line")) {
                targetType = QStringLiteral("elements");
            } else if (targetType == QStringLiteral("beam")) {
                targetType = QStringLiteral("beams");
            }
            if (!targetType.isEmpty()
                && targetType != QStringLiteral("nodes")
                && targetType != QStringLiteral("elements")
                && targetType != QStringLiteral("beams")) {
                return gt::ai::ToolResult{false, QStringLiteral("Invalid targetType. Use nodes, elements, or beams, or omit it to query all."), {}};
            }
            const bool includeMembers = parameters.contains(QStringLiteral("includeMembers"))
                                            ? parameters.value(QStringLiteral("includeMembers")).toBool(true)
                                            : true;
            const auto groupJson = [includeMembers](const gt::model::ItemGroup& group) {
                QJsonObject item;
                item.insert(QStringLiteral("id"), group.id);
                item.insert(QStringLiteral("name"), group.name);
                item.insert(QStringLiteral("memberCount"), static_cast<int>(group.memberIds.size()));
                if (includeMembers) {
                    item.insert(QStringLiteral("memberIds"), idJsonArray(group.memberIds));
                }
                if (!group.summary.trimmed().isEmpty()) {
                    item.insert(QStringLiteral("summary"), group.summary);
                }
                return item;
            };
            const auto isBeamGroup = [](const gt::model::ItemGroup& group) {
                return group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0;
            };
            QJsonObject data;
            if (targetType.isEmpty() || targetType == QStringLiteral("nodes")) {
                QJsonArray nodeGroups;
                for (const gt::model::ItemGroup& group : guiModel_.nodeGroups()) {
                    nodeGroups.push_back(groupJson(group));
                }
                data.insert(QStringLiteral("nodeGroups"), nodeGroups);
                data.insert(QStringLiteral("nodeGroupCount"), nodeGroups.size());
            }
            if (targetType.isEmpty() || targetType == QStringLiteral("elements")) {
                QJsonArray elementGroups;
                for (const gt::model::ItemGroup& group : guiModel_.elementGroups()) {
                    if (!isBeamGroup(group)) {
                        elementGroups.push_back(groupJson(group));
                    }
                }
                data.insert(QStringLiteral("elementGroups"), elementGroups);
                data.insert(QStringLiteral("elementGroupCount"), elementGroups.size());
            }
            if (targetType.isEmpty() || targetType == QStringLiteral("beams")) {
                QJsonArray beamGroups;
                for (const gt::model::ItemGroup& group : guiModel_.elementGroups()) {
                    if (isBeamGroup(group)) {
                        beamGroups.push_back(groupJson(group));
                    }
                }
                data.insert(QStringLiteral("beamElementGroups"), beamGroups);
                data.insert(QStringLiteral("beamElementGroupCount"), beamGroups.size());
            }
            return gt::ai::ToolResult{true, QStringLiteral("分组信息已返回。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("group.auto_group"), QStringLiteral("按几何/属性自动把给定对象聚类成若干分组（nodes 节点、elements 索杆和膜单元、beams 梁）。参数：targetType、ids（显式数组）、candidateIndex（可选，默认 0 = 评分最高的方案）、name（可选：只生成一个分组时就叫这个名字，多个时依次为“name 1”“name 2”…；不给则自动命名）。所选对象会先从同类旧分组中移出。要把一批对象直接建成一个指定名称的分组，用 group.create。"), gt::ai::toolSchema(R"JSON({"required":["targetType","ids"],"properties":{"targetType":{"type":"string","enum":["nodes","elements","beams"]},"ids":{"type":"array","items":{"type":"integer"}},"candidateIndex":{"type":"integer"},"name":{"type":"string"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            QString targetType = parameters.value(QStringLiteral("targetType")).toString().trimmed().toLower();
            if (targetType == QStringLiteral("node")) {
                targetType = QStringLiteral("nodes");
            } else if (targetType == QStringLiteral("element") || targetType == QStringLiteral("line")) {
                targetType = QStringLiteral("elements");
            } else if (targetType == QStringLiteral("beam")) {
                targetType = QStringLiteral("beams");
            }
            if (targetType != QStringLiteral("nodes")
                && targetType != QStringLiteral("elements")
                && targetType != QStringLiteral("beams")) {
                return gt::ai::ToolResult{false, QStringLiteral("Invalid targetType."), {}};
            }

            const std::vector<int> ids = intVectorFromJsonArray(parameters.value(QStringLiteral("ids")).toArray());
            if (ids.empty()) {
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("ids must be a non-empty explicit array. Use query.selection or query.model_items first, then pass ids explicitly."),
                    {}};
            }
            const std::vector<gt::model::GroupingCandidate> candidates =
                gt::model::GroupingService::buildCandidates(guiModel_, targetType, ids);
            if (candidates.empty()) {
                return gt::ai::ToolResult{false, QStringLiteral("No grouping candidate was generated."), {}};
            }
            const int candidateIndex = std::clamp(parameters.value(QStringLiteral("candidateIndex")).toInt(0),
                                                  0,
                                                  static_cast<int>(candidates.size()) - 1);
            const gt::model::GroupingCandidate& candidate = candidates[static_cast<std::size_t>(candidateIndex)];
            if (candidate.groups.empty()) {
                return gt::ai::ToolResult{false, QStringLiteral("Selected grouping candidate has no groups."), {}};
            }
            const QString groupName = parameters.value(QStringLiteral("name")).toString().trimmed();
            {
                // 先在副本上试写：重名等问题在改动模型之前报出。
                gt::model::GuiModel probe = guiModel_;
                QString error;
                if (gt::model::GroupingService::applyGroups(probe, targetType, ids, candidate.groups, groupName, &error).empty()) {
                    return gt::ai::toolError(error, QStringLiteral("invalid_group"), true);
                }
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Auto Group"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const std::vector<int> createdIds =
                gt::model::GroupingService::applyGroups(guiModel_, targetType, ids, candidate.groups, groupName);
            finishStructuralMutation();
            QJsonArray groups;
            for (std::size_t index = 0; index < candidate.groups.size(); ++index) {
                const int groupId = index < createdIds.size() ? createdIds[index] : 0;
                const gt::model::ItemGroup* stored = targetType == QStringLiteral("nodes") ? guiModel_.findNodeGroup(groupId)
                                                     : targetType == QStringLiteral("beams") ? guiModel_.findBeamElementGroup(groupId)
                                                                                             : guiModel_.findElementGroup(groupId);
                QJsonObject item;
                item.insert(QStringLiteral("groupId"), groupId);
                item.insert(QStringLiteral("name"), stored != nullptr ? stored->name : candidate.groups[index].name);
                item.insert(QStringLiteral("memberIds"), idJsonArray(candidate.groups[index].memberIds));
                groups.push_back(item);
            }
            QJsonObject data;
            data.insert(QStringLiteral("targetType"), targetType);
            data.insert(QStringLiteral("candidateIndex"), candidateIndex);
            data.insert(QStringLiteral("groupCount"), candidate.groupCount);
            data.insert(QStringLiteral("groups"), groups);
            return gt::ai::ToolResult{true, QStringLiteral("Auto grouping applied."), data};
        });

    const auto normalizedGroupTarget = [](const QJsonObject& parameters) {
        const QString value = parameters.value(QStringLiteral("targetType")).toString().trimmed().toLower();
        if (value == QStringLiteral("node") || value == QStringLiteral("nodes")) return QStringLiteral("nodes");
        if (value == QStringLiteral("beam") || value == QStringLiteral("beams")) return QStringLiteral("beams");
        if (value == QStringLiteral("element") || value == QStringLiteral("elements") || value == QStringLiteral("line")
            || value == QStringLiteral("membrane")) {
            return QStringLiteral("elements");
        }
        return QString();
    };
    const auto findGroup = [this](const QString& targetType, int groupId) -> const gt::model::ItemGroup* {
        return targetType == QStringLiteral("nodes") ? guiModel_.findNodeGroup(groupId)
               : targetType == QStringLiteral("beams") ? guiModel_.findBeamElementGroup(groupId)
                                                       : guiModel_.findElementGroup(groupId);
    };

    aiToolRegistry_.registerTool(
        {QStringLiteral("group.create"),
         QStringLiteral("把给定对象直接建成一个指定名称的分组（不做聚类）。参数：targetType（nodes 节点 | elements 索杆和膜单元 | beams 梁）、ids、name。"
                        "这些对象会先从同类旧分组中移出；名称不能与同类其他分组重复。分组参与分组找力，建组会清除已有设计/分析结果（与界面建组相同）。"
                        "常用于施工过程模拟前按“柱”“网架”“环索”等建组，便于按名称选择。"),
         gt::ai::toolSchema(R"JSON({"required":["targetType","ids","name"],"properties":{"targetType":{"type":"string","enum":["nodes","elements","beams"]},"ids":{"type":"array","items":{"type":"integer"}},"name":{"type":"string"}},"type":"object"})JSON")},
        [this, finishStructuralMutation, normalizedGroupTarget, findGroup](const QJsonObject& parameters) -> gt::ai::ToolResult {
            const QString targetType = normalizedGroupTarget(parameters);
            if (targetType.isEmpty()) {
                return gt::ai::toolError(QStringLiteral("targetType 必须为 nodes、elements 或 beams。"), QStringLiteral("invalid_arguments"), true);
            }
            const QString name = parameters.value(QStringLiteral("name")).toString().trimmed();
            if (name.isEmpty()) {
                return gt::ai::toolError(QStringLiteral("name 不能为空。"), QStringLiteral("invalid_arguments"), true);
            }
            const std::vector<int> ids = intVectorFromJsonArray(parameters.value(QStringLiteral("ids")).toArray());
            std::vector<int> valid;
            QStringList missing;
            for (int id : ids) {
                const bool exists = targetType == QStringLiteral("nodes") ? guiModel_.findGeneralizedNode(id) != nullptr
                                    : targetType == QStringLiteral("beams") ? guiModel_.findBeamElement(id) != nullptr
                                                                            : guiModel_.findElement(id) != nullptr;
                if (!exists) {
                    missing.push_back(QString::number(id));
                } else if (std::find(valid.begin(), valid.end(), id) == valid.end()) {
                    valid.push_back(id);
                }
            }
            if (!missing.isEmpty()) {
                return gt::ai::toolError(QStringLiteral("这些编号在模型中不存在：%1。").arg(missing.mid(0, 20).join(QStringLiteral(", "))),
                                         QStringLiteral("invalid_arguments"), true);
            }
            if (valid.empty()) {
                return gt::ai::toolError(QStringLiteral("ids 不能为空。"), QStringLiteral("invalid_arguments"), true);
            }
            gt::model::ItemGroup group;
            group.memberIds = valid;
            {
                gt::model::GuiModel probe = guiModel_;
                QString error;
                if (gt::model::GroupingService::applyGroups(probe, targetType, valid, {group}, name, &error).empty()) {
                    return gt::ai::toolError(error, QStringLiteral("invalid_group"), true);
                }
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 建立分组"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const std::vector<int> created = gt::model::GroupingService::applyGroups(guiModel_, targetType, valid, {group}, name);
            finishStructuralMutation();
            const int groupId = created.empty() ? 0 : created.front();
            const gt::model::ItemGroup* stored = findGroup(targetType, groupId);
            QJsonObject data{{QStringLiteral("targetType"), targetType},
                             {QStringLiteral("groupId"), groupId},
                             {QStringLiteral("name"), stored != nullptr ? stored->name : name},
                             {QStringLiteral("memberCount"), static_cast<int>(valid.size())}};
            return {true, QStringLiteral("已建立分组「%1」（%2 个对象）。").arg(name).arg(valid.size()), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("group.rename"),
         QStringLiteral("重命名分组。参数：targetType（nodes | elements | beams）、groupId 或 oldName（二选一）、name（新名称）。"
                        "名称不能与同类其他分组重复。只改名称，不清除计算结果。"),
         gt::ai::toolSchema(R"JSON({"required":["targetType","name"],"properties":{"targetType":{"type":"string","enum":["nodes","elements","beams"]},"groupId":{"type":"integer"},"oldName":{"type":"string"},"name":{"type":"string"}},"type":"object"})JSON")},
        [this, normalizedGroupTarget, findGroup](const QJsonObject& parameters) -> gt::ai::ToolResult {
            const QString targetType = normalizedGroupTarget(parameters);
            if (targetType.isEmpty()) {
                return gt::ai::toolError(QStringLiteral("targetType 必须为 nodes、elements 或 beams。"), QStringLiteral("invalid_arguments"), true);
            }
            int groupId = parameters.value(QStringLiteral("groupId")).toInt(0);
            const QString oldName = parameters.value(QStringLiteral("oldName")).toString().trimmed();
            if (groupId <= 0 && !oldName.isEmpty()) {
                const std::vector<gt::model::ItemGroup>& groups =
                    targetType == QStringLiteral("nodes") ? guiModel_.nodeGroups() : guiModel_.elementGroups();
                for (const gt::model::ItemGroup& group : groups) {
                    if (findGroup(targetType, group.id) == &group && group.name.trimmed().compare(oldName, Qt::CaseInsensitive) == 0) {
                        groupId = group.id;
                        break;
                    }
                }
            }
            const gt::model::ItemGroup* group = groupId > 0 ? findGroup(targetType, groupId) : nullptr;
            if (group == nullptr) {
                return gt::ai::toolError(QStringLiteral("找不到要重命名的分组；请用 group.query 查看分组编号和名称。"),
                                         QStringLiteral("invalid_arguments"), true);
            }
            const QString name = parameters.value(QStringLiteral("name")).toString().trimmed();
            const QString previous = group->name;
            const QString summary = group->summary;
            {
                gt::model::GuiModel probe = guiModel_;
                QString error;
                if (!gt::model::GroupingService::renameGroup(probe, targetType, groupId, name, &error)) {
                    return gt::ai::toolError(error, QStringLiteral("invalid_group"), true);
                }
            }
            // 只改名称不清除结果；“待核对·”导入复核组进出这一类会改变分组找力，按模型修改处理。
            const bool reviewStatusChanges =
                gt::model::isImportReviewGroup(previous, summary) != gt::model::isImportReviewGroup(name, summary);
            if (!prepareModellingMutation(reviewStatusChanges ? ModellingMutationImpact::StructuralInvalidating
                                                              : ModellingMutationImpact::DisplayOnly,
                                          QStringLiteral("AI 重命名分组"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            gt::model::GroupingService::renameGroup(guiModel_, targetType, groupId, name);
            if (hasDesignedModel_ && !isDesignedModelModellingBaseline()) {
                gt::model::GroupingService::renameGroup(designedModel_, targetType, groupId, name);
            }
            markProjectDirty();
            refreshModelTreeView();
            return {true, QStringLiteral("分组已重命名：%1 → %2。").arg(previous, name),
                    QJsonObject{{QStringLiteral("targetType"), targetType}, {QStringLiteral("groupId"), groupId},
                                {QStringLiteral("name"), name}}};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.update_nodes"), QStringLiteral("Update generalized nodes. Fixed schema: nodes [{nodeId,mass,density,subnodes:[{subnodeId,name,coord or x/y/z,active}]}]. density is kg/m3 and contributes through rigid mesh volume."), gt::ai::toolSchema(R"JSON({"required":["nodes"],"properties":{"nodes":{"type":"array","items":{"type":"object","required":["nodeId"],"properties":{"nodeId":{"type":"integer"},"mass":{"type":"number"},"density":{"type":"number"},"subnodes":{"type":"array","items":{"type":"object","required":["subnodeId"],"properties":{"subnodeId":{"type":"integer"},"name":{"type":"string"},"coord":{"type":"array","items":{"type":"number"},"description":"[x,y,z]，或分别给 x/y/z"},"x":{"type":"number"},"y":{"type":"number"},"z":{"type":"number"},"active":{"type":"boolean"}}}}}}}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const QJsonArray nodes = parameters.value(QStringLiteral("nodes")).toArray();
            if (nodes.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("No nodes provided."), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Update Nodes"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray updatedNodes;
            QJsonArray updatedSubnodes;
            int failed = 0;
            for (const QJsonValue& value : nodes) {
                const QJsonObject object = value.toObject();
                const int nodeId = object.value(QStringLiteral("nodeId")).toInt();
                const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(nodeId);
                if (node == nullptr) {
                    ++failed;
                    continue;
                }
                bool nodeChanged = false;
                if (object.contains(QStringLiteral("mass"))) {
                    if (guiModel_.setGeneralizedNodeMass(nodeId, static_cast<float>(object.value(QStringLiteral("mass")).toDouble(node->mass)))) {
                        nodeChanged = true;
                    }
                }
                if (object.contains(QStringLiteral("density"))) {
                    if (guiModel_.setGeneralizedNodeDensity(nodeId, object.value(QStringLiteral("density")).toDouble(node->density))) {
                        nodeChanged = true;
                    }
                }
                const QJsonArray subnodes = object.value(QStringLiteral("subnodes")).toArray();
                for (const QJsonValue& subnodeValue : subnodes) {
                    const QJsonObject subnodeObject = subnodeValue.toObject();
                    const int subnodeId = subnodeObject.value(QStringLiteral("subnodeId")).toInt();
                    const gt::model::Subnode* subnode = guiModel_.findSubnode(subnodeId);
                    if (subnode == nullptr || guiModel_.ownerNodeIdForSubnode(subnodeId) != nodeId) {
                        ++failed;
                        continue;
                    }
                    const QString name = subnodeObject.value(QStringLiteral("name")).toString(subnode->name);
                    const QVector3D coord = vector3FromJsonObject(subnodeObject,
                                                                  QStringLiteral("coord"),
                                                                  "x",
                                                                  "y",
                                                                  "z",
                                                                  subnode->localCoord);
                    const bool active = subnodeObject.value(QStringLiteral("active")).toBool(subnode->active);
                    if (guiModel_.updateSubnode(subnodeId, name, coord, active)) {
                        QJsonObject item;
                        item.insert(QStringLiteral("subnodeId"), subnodeId);
                        item.insert(QStringLiteral("coord"), vector3Json(coord));
                        item.insert(QStringLiteral("active"), active);
                        updatedSubnodes.push_back(item);
                        nodeChanged = true;
                    } else {
                        ++failed;
                    }
                }
                if (nodeChanged) {
                    updatedNodes.push_back(nodeId);
                }
            }
            if (updatedNodes.isEmpty() && updatedSubnodes.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("No nodes updated."), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("updatedNodeIds"), updatedNodes);
            data.insert(QStringLiteral("updatedSubnodes"), updatedSubnodes);
            data.insert(QStringLiteral("failed"), failed);
            return gt::ai::ToolResult{true, QStringLiteral("Nodes updated."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("constraint.update"), QStringLiteral("Update constraints. Fixed schema: constraints [{id,type,targetSubnodeId,subnodeIds,fixedTranslations/fixX/fixY/fixZ,fixedRotations/rx/ry/rz,prescribedTranslation,prescribedRotation,slidingStiffness,rotationalStiffness}]."), gt::ai::toolSchema(R"JSON({"required":["constraints"],"properties":{"constraints":{"type":"array","items":{"type":"object","required":["id"],"properties":{"id":{"type":"integer"},"type":{"type":"string","enum":["Support","Spherical","Revolute","Cylindrical","Prismatic"]},"targetSubnodeId":{"type":"integer"},"slidingStiffness":{"type":"number","minimum":0,"description":"滑动刚度 N/m"},"rotationalStiffness":{"type":"number","minimum":0,"description":"转动刚度 N·m/rad"},"subnodeIds":{"type":"array","items":{"type":"integer"}},"fixedTranslations":{"type":"array","items":{"type":"boolean"},"description":"[x,y,z]，或分别给 fixX/fixY/fixZ"},"fixX":{"type":"boolean"},"fixY":{"type":"boolean"},"fixZ":{"type":"boolean"},"fixedRotations":{"type":"array","items":{"type":"boolean"},"description":"[rx,ry,rz]"},"rx":{"type":"boolean"},"ry":{"type":"boolean"},"rz":{"type":"boolean"},"prescribedTranslation":{"type":"array","items":{"type":"number"}},"prescribedRotation":{"type":"array","items":{"type":"number"}}}}}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const QJsonArray constraints = parameters.value(QStringLiteral("constraints")).toArray();
            if (constraints.isEmpty()) {
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("constraints must be a non-empty array. Example: {\"constraints\":[{\"id\":1,\"type\":\"Support\",\"targetSubnodeId\":10,\"fixX\":true,\"fixY\":true,\"fixZ\":true}]}"),
                    {}};
            }
            // Repeated edits of the same constraint see previous edits in this batch,
            // but a rejected row must not change the actual model or invalidate results.
            auto working = guiModel_;
            QJsonArray updated;
            for (qsizetype i = 0; i < constraints.size(); ++i) {
                const QJsonObject object = constraints.at(i).toObject();
                const int id = intFromJsonValue(object.value(QStringLiteral("id")));
                const auto invalid = [i, id](const QString& message) {
                    return gt::ai::toolError(QStringLiteral("constraints[%1] (#%2) %3").arg(i).arg(id).arg(message),
                                             QStringLiteral("invalid_parameters"), true);
                };
                const auto* existing = working.findConstraint(id);
                if (!existing) return invalid(QStringLiteral("约束编号不存在。"));
                const QString type = object.value(QStringLiteral("type")).toString(existing->type).trimmed();
                const auto anchors = object.value(QStringLiteral("subnodeIds")).toArray();
                if (object.contains(QStringLiteral("subnodeIds"))
                    && anchors.size() != gt::model::ConstraintValidationService::expectedTargetCount(type))
                    return invalid(QStringLiteral("subnodeIds 的数量与约束类型不匹配。"));
                const auto previous = existing->stiffness.forType(type);
                const auto number = [&object](const QString& key, double fallback) {
                    return object.contains(key) ? object.value(key).toVariant().toDouble() : fallback;
                };
                const gt::model::JointStiffness stiffness{
                    number(QStringLiteral("slidingStiffness"), previous.sliding),
                    number(QStringLiteral("rotationalStiffness"), previous.rotational)};
                bool ok = false;
                if (type.compare(QStringLiteral("Support"), Qt::CaseInsensitive) == 0) {
                    const int anchor = !anchors.isEmpty() ? intFromJsonValue(anchors.first())
                        : (existing->subnodeIds.empty() ? 0 : existing->subnodeIds.front());
                    const int targetSubnodeId = object.contains(QStringLiteral("targetSubnodeId"))
                        ? intFromJsonValue(object.value(QStringLiteral("targetSubnodeId"))) : anchor;
                    if (!anchors.isEmpty() && targetSubnodeId != anchor)
                        return invalid(QStringLiteral("支座的 targetSubnodeId 与 subnodeIds 不一致。"));
                    for (const auto* key : {"fixedTranslations", "fixedRotations", "prescribedTranslation", "prescribedRotation"}) {
                        if (object.contains(key) && object.value(key).toArray().size() != 3)
                            return invalid(QStringLiteral("%1 应有三个分量。").arg(QLatin1String(key)));
                    }
                    const std::array<bool, 3> fixedTranslations =
                        bool3FromJsonObject(object,
                                            QStringLiteral("fixedTranslations"),
                                            "fixX",
                                            "fixY",
                                            "fixZ",
                                            existing->fixedTranslations);
                    const std::array<bool, 3> fixedRotations =
                        bool3FromJsonObject(object,
                                            QStringLiteral("fixedRotations"),
                                            "rx",
                                            "ry",
                                            "rz",
                                            existing->fixedRotations);
                    const auto check = gt::model::ConstraintValidationService::validate(
                        working, type, {targetSubnodeId}, fixedTranslations, fixedRotations, stiffness);
                    if (!check.success) return invalid(check.message);
                    const auto prescribed = [&](const QString& key, const char* x, const char* y, const char* z,
                                                const gt::math::Vector3& fallback) -> gt::math::Vector3 {
                        const auto values = object.value(key).toArray();
                        if (!values.isEmpty())
                            return {values.at(0).toVariant().toDouble(), values.at(1).toVariant().toDouble(),
                                    values.at(2).toVariant().toDouble()};
                        return {number(x, fallback.x()), number(y, fallback.y()), number(z, fallback.z())};
                    };
                    ok = working.updateSupportConstraint(
                        id, targetSubnodeId, fixedTranslations,
                        prescribed("prescribedTranslation", "dx", "dy", "dz", existing->precisePrescribedTranslation),
                        fixedRotations, prescribed("prescribedRotation", "rpx", "rpy", "rpz", existing->precisePrescribedRotation));
                } else {
                    const auto ids = object.contains(QStringLiteral("subnodeIds"))
                        ? intVectorFromJsonArray(anchors) : existing->subnodeIds;
                    const auto check = gt::model::ConstraintValidationService::validate(working, type, ids,
                                                                                       {}, {}, stiffness);
                    if (!check.success) return invalid(check.message);
                    if (type.compare(QStringLiteral("Spherical"), Qt::CaseInsensitive) == 0) {
                        ok = working.updateSphericalConstraint(id, ids[0], ids[1], stiffness);
                    } else if (type.compare(QStringLiteral("Revolute"), Qt::CaseInsensitive) == 0) {
                        ok = working.updateRevoluteConstraint(id, ids, stiffness);
                    } else if (type.compare(QStringLiteral("Cylindrical"), Qt::CaseInsensitive) == 0) {
                        ok = working.updateCylindricalConstraint(id, ids, stiffness);
                    } else if (type.compare(QStringLiteral("Prismatic"), Qt::CaseInsensitive) == 0) {
                        ok = working.updatePrismaticConstraint(id, ids, stiffness);
                    }
                }
                if (!ok) return invalid(QStringLiteral("无法更新该约束。"));
                const auto* changed = working.findConstraint(id);
                updated.append(QJsonObject{{"id", id}, {"type", changed->type},
                                           {"subnodeIds", idJsonArray(changed->subnodeIds)}});
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Update Constraints"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            guiModel_ = std::move(working);
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("updated"), updated);
            data.insert(QStringLiteral("failed"), 0);
            return gt::ai::ToolResult{true, QStringLiteral("Constraints updated."), data};
        });
}
