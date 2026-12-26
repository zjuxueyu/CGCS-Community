#include "MainWindow.h"
#include "geometry/TurnedPart.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace {
namespace turned = gt::geometry::turned;
namespace solid = gt::modelling::solid;
using Object = gt::geometry::GeometryWorkbench::WorkspaceObject;
using gt::ai::ToolResult;
using gt::ai::toolError;

ToolResult invalid(const QString& reason) {
    return toolError(reason, QStringLiteral("invalid_parameters"), true);
}

double number(const QJsonValue& v) {
    if (v.isDouble()) return v.toDouble();
    bool ok = false;
    const double value = v.toString().trimmed().toDouble(&ok);
    return ok ? value : std::numeric_limits<double>::quiet_NaN();
}

int positiveId(const QJsonValue& v) {
    const double value = number(v);
    return value >= 1. && value <= std::numeric_limits<int>::max() && std::floor(value) == value ? int(value) : 0;
}

bool vector3(const QJsonValue& v, QVector3D& out) {
    const auto a = v.toArray();
    if (a.size() != 3) return false;
    for (int i = 0; i < 3; ++i) {
        const double x = number(a.at(i));
        if (!std::isfinite(x) || std::abs(x) > 1.e9) return false;
        out[i] = float(x);
    }
    return true;
}

ToolResult partInfo(const Object& object, const solid::TurnedSection& section, bool changed = false) {
    auto data = section.toJson().toObject();
    data.insert("objectId", object.id);
    data.insert("bodyId", object.bodyNodeId);
    data.insert("name", object.name);
    data.insert("changed", changed);
    return {true, QStringLiteral("%1 · %2 个截面点").arg(object.name).arg(section.points.size()), data};
}

} // namespace

void MainWindow::registerAiTurnedPartTools(gt::ai::ToolRegistry& registry) {
    const auto readSchema = gt::ai::toolSchema(R"JSON({"type":"object","properties":{
        "objectId":{"type":"integer","description":"几何实体 ID，与 bodyId 二选一"},
        "bodyId":{"type":"integer","description":"结构刚体 ID"},
        "preset":{"type":"string","enum":["sleeve","piston","bushing"],"description":"仅读取新建预设的截面，不能同时指定目标"}
    },"additionalProperties":false})JSON");
    auto writeSchema = readSchema;
    auto properties = readSchema.value("properties").toObject();
    const auto extra = gt::ai::toolSchema(R"JSON({"type":"object","properties":{
        "action":{"type":"string","enum":["create","update"]},
        "name":{"type":"string","description":"新建构件名称"},
        "origin":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3,"description":"新建起点 [x,y,z]，米。默认原点"},
        "axis":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3,"description":"新建轴向向量，默认 [0,0,1]"},
        "profileMm":{"type":"array","minItems":3,"items":{"type":"array","minItems":2,"maxItems":2,"items":{"type":"number"}},"description":"完整的有序母线 [[轴向位置,直径],…]，均为 mm，末点自动连回首点。孔壁也必须保留"}
    }})JSON").value("properties").toObject();
    for (auto i = extra.begin(); i != extra.end(); ++i) properties.insert(i.key(), i.value());
    properties.insert("preset", gt::ai::toolSchema(R"JSON({"type":"string","enum":["sleeve","piston","bushing"],"description":"新建预设，分别为伸缩外筒、活塞杆、通孔轴套"})JSON"));
    writeSchema.insert("properties", properties);
    writeSchema.insert("required", QJsonArray{"action"});

    const auto run = [this, readSchema, writeSchema](const QJsonObject& params, bool write) -> ToolResult {
        const auto allowed = (write ? writeSchema : readSchema).value("properties").toObject();
        for (auto i = params.begin(); i != params.end(); ++i)
            if (!allowed.contains(i.key())) return invalid(QStringLiteral("未知参数 %1。").arg(i.key()));
        const auto action = params.value("action").toString().trimmed().toLower();
        const bool create = action == "create";
        const bool target = params.contains("objectId") || params.contains("bodyId");
        if (params.contains("objectId") && params.contains("bodyId"))
            return invalid(QStringLiteral("只能指定 objectId 或 bodyId 其中之一。"));
        if ((create || params.contains("preset")) && target)
            return invalid(QStringLiteral("新建或读取预设时不要指定已有构件。"));
        if (write && !create && (params.contains("name") || params.contains("origin") || params.contains("axis") || params.contains("preset")))
            return invalid(QStringLiteral("修改截面只接受 profileMm 与目标 ID，保留名称、起点和轴线。"));
        if (write && (params.contains("profileMm") == params.contains("preset")))
            return invalid(QStringLiteral("新建需指定 preset 或 profileMm 之一，更新需传完整的 profileMm。"));

        solid::TurnedSection section{{}, {0,0,1}, {}};
        QString name = QStringLiteral("旋转体");
        if (params.contains("preset")) {
            const auto key = params.value("preset").toString().trimmed().toLower();
            const auto kind = key == "sleeve" ? turned::Preset::Sleeve
                            : key == "piston" ? turned::Preset::Piston : turned::Preset::Bushing;
            section.points = turned::profile(kind);
            name = turned::presetName(kind);
            if (!write) {
                auto data = section.toJson().toObject();
                data.insert("preset", key);
                data.insert("name", name);
                return {true, QStringLiteral("预设 · %1").arg(name), data};
            }
        }
        if (create) {
            if (params.contains("name")) name = params.value("name").toString().trimmed();
            if (name.isEmpty()) return invalid(QStringLiteral("名称不能为空。"));
            if (params.contains("origin") && !vector3(params.value("origin"), section.origin))
                return invalid(QStringLiteral("origin 必须是三个有效的米制坐标。"));
            if (params.contains("axis")) {
                if (!vector3(params.value("axis"), section.axis) || section.axis.normalized().isNull())
                    return invalid(QStringLiteral("axis 必须是非零的三维向量。"));
                section.axis.normalize();
            }
        }
        if (params.contains("profileMm")) {
            const auto rows = params.value("profileMm").toArray();
            if (rows.size() < 3) return invalid(QStringLiteral("profileMm 至少需要三行。"));
            for (const auto& row : rows) {
                const auto pair = row.toArray();
                const double x = number(pair.at(0)), d = number(pair.at(1));
                if (pair.size() != 2 || !std::isfinite(x) || !std::isfinite(d) || d < 0.
                    || std::abs(x) > 1.e12 || d > 1.e12)
                    return invalid(QStringLiteral("profileMm 第 %1 行须为 [轴向位置,非负直径]，单位 mm。").arg(section.points.size() + 1));
                section.points.emplace_back(x,d);
            }
        }

        if (!geometryWorkbench_ || assetEditingBusy())
            return toolError(QStringLiteral("请等待当前任务结束。"), "busy", true);
        auto& bench = *geometryWorkbench_;
        if (geometryReconcileQueued_) reconcileGeometry();

        int objectId = 0;
        const Object* selected = nullptr;
        if (!create) {
            int bodyId = 0;
            if (params.contains("bodyId")) bodyId = positiveId(params.value("bodyId"));
            else if (params.contains("objectId")) objectId = positiveId(params.value("objectId"));
            else if (currentWorkspaceTab_ == GeometryTab) {
                const auto ids = bench.selectedObjectIds();
                if (ids.size() == 1) objectId = ids.front();
            } else {
                const auto ids = selectedOwnerNodeIds();
                if (ids.size() == 1) bodyId = ids.front();
            }
            if (!bodyId && !objectId) return invalid(QStringLiteral("请指定有效的 objectId、bodyId 或单选一个构件。"));
            if (bodyId) {
                const auto* body = guiModel_.findGeneralizedNode(bodyId);
                if (body && body->geometryLink.isEmpty() && !body->meshFaces.empty()) {
                    ensureRigidBodyGeometry();
                    refreshGeometryDisplayState();
                }
                for (const auto& obj : bench.objects()) {
                    if (obj.bodyNodeId == bodyId) { objectId = obj.id; break; }
                }
            }
            selected = bench.findObject(objectId);
            if (!selected || selected->bodyNodeId <= 0)
                return toolError(QStringLiteral("没有找到对应的几何实体和刚体。"), "unknown_object", true);
            const auto current = turned::readSection(bench, guiModel_, objectId);
            if (current.points.empty())
                return toolError(QStringLiteral("无法恢复该实体的旋转截面。请选择轴与套筒构件或可识别的棱柱副杆件。"), "not_turned_part", true);
            if (!write || current.points == section.points) return partInfo(*selected, current);
            section.origin = current.origin;
            section.axis = current.axis;
            name = selected->name;
        }

        const auto shape = turned::makeShape(section);
        if (!shape.ok()) return invalid(shape.error);
        // 在开始撤销步骤、清除旧结果之前，验证相同设置下的网格和连接点映射。
        const auto settings = bench.rigidBodySettings();
        if (selected) {
            gt::geometry::BodyLink link;
            const auto* node = guiModel_.findGeneralizedNode(selected->bodyNodeId);
            if (!node || !gt::geometry::BodyLink::fromJson(node->geometryLink, &link))
                return toolError(QStringLiteral("所选实体与结构刚体未关联。"), "missing_link", true);
            const auto sync = gt::geometry::syncBody(guiModel_, *node, link, selected->shape, shape.shape,
                                                     {selected->revision + 1}, settings);
            if (!sync.ok()) return invalid(sync.error);
        } else {
            const auto built = gt::geometry::buildBody(shape.shape, settings, {}, {}, {});
            if (!built.ok()) return invalid(built.error);
        }
        if (currentWorkspaceTab_ != GeometryTab) handleWorkspaceTabChanged(GeometryTab);
        if (bench.sessionActive()) bench.cancelSession();
        if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("轴与套筒"), true))
            return toolError(QStringLiteral("当前无法修改构件。"), "busy", true);
        const int id = turned::applyShape(bench, objectId, name, shape.shape);
        if (id <= 0) {
            discardLatestModellingUndoSnapshot();
            return toolError(QStringLiteral("未能修改构件。"), "unknown_object", true);
        }
        reconcileGeometry();
        const auto* result = bench.findObject(id);
        if (!result || result->bodyNodeId <= 0)
            return toolError(QStringLiteral("未能建立关联刚体，请检查几何命令栏。"), "geometry_sync_failed", false);
        bench.setSelectedObjectIds({id});
        if (create) bench.applyViewPreset(QStringLiteral("fit"));
        return partInfo(*result, section, true);
    };

    registry.registerTool(
        {"geometry.read_turned_part", QStringLiteral("读取轴与套筒的起点、轴线及完整截面 profileMm。用 objectId、bodyId 或当前唯一选择，也可用 preset 读取内置截面。"),
         readSchema},
        [run](const QJsonObject& params) { return run(params, false); });
    registry.registerTool(
        {"geometry.set_turned_part", QStringLiteral("新建或更新轴与套筒。create 传 preset 或 profileMm，update 先读取目标后提交完整 profileMm，保留原轴线和结构关联。改形会清除已有分析结果。"),
         writeSchema},
        [run](const QJsonObject& params) { return run(params, true); });
}
