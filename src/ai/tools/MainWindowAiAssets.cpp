#include "MainWindow.h"

#include <QJsonArray>
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
using gt::ai::ToolResult;
using gt::model::CollisionProxy;
using gt::rendering::AssetAppearance;
using Shape = CollisionProxy::Shape;

struct Asset {
    QString kind;
    int id;
    QString name;
    bool selected;
    AssetAppearance appearance;
    int objectId = 0;
    double density = 0.;
    CollisionProxy collision;

    bool body() const { return kind == "body"; }
    bool beam() const { return kind == "beam"; }
    QString idField() const {
        return body() ? QStringLiteral("bodyId") : beam() ? QStringLiteral("beamId") : QStringLiteral("elementId");
    }
    QJsonObject describe() const {
        const auto& a = appearance;
        QJsonObject out{{"kind",kind}, {idField(),id}, {"name",name}, {"selected",selected},
                        {"material",a.material.isEmpty() ? QStringLiteral("default") : a.material},
                        {"color",a.color.isValid() ? a.color.name() : QStringLiteral("default")},
                        {"metalness",a.metalness}, {"roughness",a.roughness}};
        if (!body()) {
            if (kind != "membrane") out["diameter"] = a.diameter;
            return out;
        }
        if (objectId > 0) out["objectId"] = objectId;
        out["density"] = density;
        QJsonObject proxy;
        switch (collision.shape) {
        case Shape::Automatic: proxy["shape"] = "automatic"; break;
        case Shape::Disabled: proxy["shape"] = "disabled"; break;
        case Shape::Sphere:
            proxy["shape"] = "sphere";
            proxy["radius"] = collision.radius;
            break;
        case Shape::Box:
            proxy["shape"] = "box";
            proxy["size"] = QJsonArray{collision.boxSize[0],collision.boxSize[1],collision.boxSize[2]};
            break;
        }
        out["collision"] = proxy;
        return out;
    }
};

ToolResult invalid(const QString& message) {
    return gt::ai::toolError(message, "invalid_assets", true);
}

QJsonObject assetSchema(bool write) {
    auto schema = gt::ai::toolSchema(R"JSON({"type":"object","properties":{
        "bodyIds":{"type":"array","items":{"type":"integer"},"description":"结构刚体编号"},
        "objectIds":{"type":"array","items":{"type":"integer"},"description":"几何实体编号，区别于结构刚体编号"},
        "elementIds":{"type":"array","items":{"type":"integer"},"description":"索、杆、膜单元编号"},
        "beamIds":{"type":"array","items":{"type":"integer"}},
        "selectedOnly":{"type":"boolean","description":"仅当前工作区选中的对象"},
        "kind":{"type":"string","enum":["body","cable","rod","beam","membrane"]},
        "nameContains":{"type":"string","description":"名称包含指定文本"}
    }})JSON");
    auto properties = schema["properties"].toObject();
    if (write) {
        const auto fields = gt::ai::toolSchema(R"JSON({"type":"object","properties":{
            "all":{"type":"boolean","description":"只按 kind 批量修改或全模型修改时须为 true"},
            "material":{"type":"string","enum":["default","steel","aluminum","plastic","rubber","cable","paint"]},
            "color":{"type":"string","description":"#RRGGBB 或 default 恢复材质默认色"},
            "metalness":{"type":"number","description":"0~1，-1 自动"},
            "roughness":{"type":"number","description":"0~1，-1 自动"},
            "diameter":{"type":"number","description":"仅索杆梁显示直径，米，0 自动"},
            "resetAppearance":{"type":"boolean","description":"先重置显示外观，保留密度和碰撞"},
            "density":{"type":"number","description":"刚体密度 kg/m³，非负，独立于外观材质，保留附加质量"},
            "collision":{"type":"object","description":"刚体碰撞代理。尺寸为米，0 自动。修改外形时未填尺寸恢复自动",
                "properties":{"shape":{"type":"string","enum":["automatic","box","sphere","disabled"]},
                              "size":{"type":"array","items":{"type":"number"},"description":"仅 box，三个方向全长 [x,y,z]"},
                              "radius":{"type":"number","description":"仅 sphere，半径"}}}
        }})JSON").value("properties").toObject();
        for (auto it = fields.begin(); it != fields.end(); ++it) properties.insert(it.key(), it.value());
    } else {
        properties["offset"] = QJsonObject{{"type","integer"},{"minimum",0}};
        properties["limit"] = QJsonObject{{"type","integer"},{"minimum",1},{"maximum",200}};
    }
    schema["properties"] = properties;
    return schema;
}

double number(const QJsonValue& v) {
    bool ok = false;
    const double d = v.isDouble() ? v.toDouble() : v.toString().toDouble(&ok);
    return (v.isDouble() || ok) && std::isfinite(d) ? d : std::numeric_limits<double>::quiet_NaN();
}

bool length(const QJsonValue& v, double& target) {
    const double d = number(v);
    if (!(d >= 0. && d <= 1.e6)) return false;
    target = d;
    return true;
}

QString patch(Asset& asset, const QJsonObject& p) {
    auto& a = asset.appearance;
    if (p["resetAppearance"].toBool()) a = {};
    if (p.contains("material")) {
        a.material = p["material"].toString();
        if (a.material == "default") a.material.clear();
    }
    if (p.contains("color")) {
        const QString color = p["color"].toString().trimmed();
        if (color == "default") a.color = {};
        else if (color.size() == 7 && color.startsWith('#') && QColor::isValidColorName(color)) a.color = QColor(color);
        else return QStringLiteral("color 应为 #RRGGBB 或 default。");
    }
    for (auto [key, field] : {std::pair{"metalness",&a.metalness}, std::pair{"roughness",&a.roughness}}) {
        if (!p.contains(key)) continue;
        const double d = number(p[key]);
        if (!(d == -1. || (d >= 0. && d <= 1.))) return QStringLiteral("%1 应为 0~1 或 -1。").arg(key);
        *field = d;
    }
    if (p.contains("diameter")) {
        if (asset.body() || asset.kind == "membrane") return QStringLiteral("仅索、杆、梁可设置显示直径。");
        if (!length(p["diameter"],a.diameter)) return QStringLiteral("显示直径应为非负数（米）。");
    }
    if ((p.contains("density") || p.contains("collision")) && !asset.body())
        return QStringLiteral("密度和碰撞外形只适用于刚体，请单独指定 bodyIds 或 objectIds。");
    if (p.contains("density")) {
        asset.density = number(p["density"]);
        if (!(asset.density >= 0. && asset.density <= 1.e12)) return QStringLiteral("刚体密度超出范围（0~1e12 kg/m³）。");
    }
    if (!p.contains("collision")) return {};
    auto& c = asset.collision;
    const auto proxy = p["collision"].toObject();
    if (proxy.isEmpty()) return QStringLiteral("collision 不能为空。");
    for (const auto& key : proxy.keys())
        if (key != "shape" && key != "size" && key != "radius")
            return QStringLiteral("未知碰撞参数 %1。").arg(key);
    if (proxy.contains("shape")) {
        const auto shape = proxy["shape"].toString();
        const Shape next = shape == "box" ? Shape::Box : shape == "sphere" ? Shape::Sphere :
                           shape == "disabled" ? Shape::Disabled : Shape::Automatic;
        if (c.shape != next) { c = {}; c.shape = next; }
    }
    if (proxy.contains("radius") && (c.shape != Shape::Sphere || !length(proxy["radius"], c.radius)))
        return QStringLiteral("radius 仅用于球体，须为非负数（米）。");
    if (proxy.contains("size")) {
        const auto size = proxy["size"].toArray();
        if (c.shape != Shape::Box || size.size() != 3)
            return QStringLiteral("size 仅用于包围盒，需填写三个方向的全长。");
        for (int i = 0; i < 3; ++i)
            if (!length(size[i],c.boxSize[i])) return QStringLiteral("包围盒尺寸须为非负数（米）。");
    }
    return {};
}
} // namespace

void MainWindow::registerAiAssetTools() {
    const auto handler = [this](bool write) {
        const auto schema = assetSchema(write)["properties"].toObject();
        return [this, write, schema](const QJsonObject& p) -> ToolResult {
            for (auto it = p.begin(); it != p.end(); ++it) {
                if (!schema.contains(it.key()) || it.value().isNull())
                    return invalid(QStringLiteral("未知或空字段 %1。").arg(it.key()));
            }
            if (write && assetEditingBusy())
                return gt::ai::toolError(QStringLiteral("请等待当前任务完成后编辑构件。"), "busy", false);
            QHash<QString,QSet<int>> filters;
            for (const auto* key : {"bodyIds","objectIds","elementIds","beamIds"}) {
                if (!p.contains(key)) continue;
                const auto values = p[key].toArray();
                if (values.empty()) return invalid(QStringLiteral("%1 不能为空。").arg(key));
                for (const auto& v : values) {
                    const double id = number(v);
                    if (!(id > 0. && id <= std::numeric_limits<int>::max() && id == std::floor(id)))
                        return invalid(QStringLiteral("%1 中的编号应为正整数。").arg(key));
                    filters[key].insert(int(id));
                }
            }
            const auto name = p["nameContains"].toString().trimmed();
            const auto kind = p["kind"].toString();
            const bool selection = p["selectedOnly"].toBool();
            if (p.contains("nameContains") && name.isEmpty()) return invalid(QStringLiteral("名称筛选不能为空。"));
            if (write) {
                if (filters.isEmpty() && !selection && name.isEmpty() && !p["all"].toBool())
                    return invalid(QStringLiteral("请指定对象编号、名称或 selectedOnly，批量设置整个类别须写 all=true。"));
                if (!p["resetAppearance"].toBool() && !p.contains("color") && !p.contains("material")
                    && !p.contains("metalness") && !p.contains("roughness") && !p.contains("diameter")
                    && !p.contains("collision") && !p.contains("density"))
                    return invalid(QStringLiteral("未提供要修改的外观、密度或碰撞外形。"));
            }
            const double from = p.contains("offset") ? number(p["offset"]) : 0.;
            const double count = p.contains("limit") ? number(p["limit"]) : 60.;
            if (!(from >= 0. && from <= 1.e9 && count >= 1. && count <= 200.))
                return invalid(QStringLiteral("offset 应非负，limit 应为 1~200。"));

            if (geometryReconcileQueued_) reconcileGeometry();
            const bool geometry = geometryWorkbench_ && currentWorkspaceTab_ == GeometryTab;
            QSet<int> owners, elements, beams;
            const auto ids = [](const auto& v) { return QSet<int>(v.begin(),v.end()); };
            if (geometry) {
                for (int id : geometryWorkbench_->selectedObjectIds()) {
                    const auto* o = geometryWorkbench_->findObject(id);
                    if (o && o->bodyNodeId > 0) owners.insert(o->bodyNodeId);
                }
            } else {
                owners = ids(selectedOwnerNodeIds());
                elements = ids(aiSelectedLineElementIds());
                beams = ids(aiSelectedBeamElementIds());
            }
            QHash<int,int> objects;
            if (geometryWorkbench_)
                for (const auto& o : geometryWorkbench_->objects())
                    if (o.bodyNodeId > 0) objects.insert(o.bodyNodeId, o.id);
            auto missing = filters;
            std::vector<Asset> changes;
            QJsonArray items;
            int matched = 0;
            bool physical = false;
            QString error;
            auto visit = [&](Asset item) {
                if (!error.isEmpty() || (!kind.isEmpty() && item.kind != kind)
                    || (!name.isEmpty() && !item.name.contains(name, Qt::CaseInsensitive))
                    || (selection && !item.selected)) return;
                if (!filters.isEmpty()) {
                    const auto key = item.idField() + "s";
                    const bool byId = filters.value(key).contains(item.id);
                    const bool byObject = item.objectId > 0 && filters.value("objectIds").contains(item.objectId);
                    if (!byId && !byObject) return;
                    if (byId) missing[key].remove(item.id);
                    if (byObject) missing["objectIds"].remove(item.objectId);
                }
                if (write) {
                    const auto original = item;
                    error = patch(item,p);
                    if (!error.isEmpty()) return;
                    const bool physics = original.density != item.density || original.collision != item.collision;
                    physical |= physics;
                    if (physics || original.appearance != item.appearance) changes.push_back(item);
                }
                if (++matched > int(from) && items.size() < int(count)) items.append(item.describe());
            };
            for (const auto& n : guiModel_.generalizedNodes())
                if (!n.meshVertices.empty() && !n.meshFaces.empty())
                    visit({"body",n.id,n.name,owners.contains(n.id),n.appearance,objects.value(n.id),n.density,n.collision});
            for (const auto& e : guiModel_.elements()) {
                if (gt::model::isContactElement(e)) continue;
                visit({gt::model::isMembraneElement(e) ? "membrane" : gt::model::isCableRole(e.role) ? "cable" : "rod",
                       e.id,e.name,elements.contains(e.id),e.appearance});
            }
            for (const auto& b : guiModel_.beamElements())
                visit({"beam",b.id,b.name,beams.contains(b.id),b.appearance});
            if (!error.isEmpty()) return invalid(error);
            for (auto it = missing.cbegin(); it != missing.cend(); ++it) {
                if (!it.value().isEmpty()) return invalid(QStringLiteral("%1 中的编号 %2 不存在或不符合筛选条件。")
                                                         .arg(it.key()).arg(*it.value().cbegin()));
            }
            if (write && !matched) return invalid(QStringLiteral("没有匹配的构件，未修改。"));

            // 在完整校验所有对象后一次提交，和手工编辑共用撤销、结果刷新及失效处理。
            if (!changes.empty()) {
                const auto impact = physical ? ModellingMutationImpact::StructuralInvalidating : ModellingMutationImpact::DisplayOnly;
                if (!prepareModellingMutation(impact, QStringLiteral("AI 构件外观与碰撞"), true))
                    return gt::ai::toolError(QStringLiteral("无法修改构件。"), "blocked", false);
                for (const auto& item : changes) {
                    if (item.body()) {
                        auto* n = guiModel_.findGeneralizedNodeMutable(item.id);
                        n->appearance = item.appearance;
                        n->collision = item.collision;
                        if (n->density != item.density) guiModel_.setGeneralizedNodeDensity(item.id,item.density);
                    } else if (item.beam()) guiModel_.setBeamAppearance(item.id,item.appearance);
                    else guiModel_.setElementAppearance(item.id,item.appearance);
                }
                finishAssetChanges(physical);
            }
            QJsonObject data{{"items",items},{"total",matched},{"offset",int(from)},{"hasMore",from + items.size() < matched}};
            if (write) {
                data["changed"] = int(changes.size());
                data["physicsChanged"] = physical;
            }
            return {true, QStringLiteral("匹配 %1 个构件，返回 %2 项。").arg(matched).arg(items.size()), data};
        };
    };
    aiToolRegistry_.registerTool({"query.assets",QStringLiteral(
        "读取当前模型的刚体、索、杆、梁、膜的编号、选中状态、显示材质、颜色及刚体密度和碰撞代理。"
        "不同编号列表取并集，再按类型、选中和名称筛选。长度为米。"), assetSchema(false)}, handler(false));
    aiToolRegistry_.registerTool({"model.set_assets",QStringLiteral(
        "按 query.assets 的编号或选择批量改构件。未填字段保留，修改密度或刚体碰撞外形会使旧结果失效，"
        "材质和颜色只影响显示。启用刚体间接触还需设置 analysis.update_contact_settings。"), assetSchema(true)}, handler(true));
}

// 两个对话入口使用相同的工具定义、校验和写入逻辑。
void MainWindow::registerAiGeometryBridge() {
    auto& tools = geometryWorkbench_->aiAgent()->tools();
    for (const auto* key : {"query.assets","model.set_assets","geometry.read_turned_part","geometry.set_turned_part",
                             "model.set_spring","model.list_springs","model.read_contacts","model.set_contacts","analysis.contact_faces",
                             "view.display_settings","view.render_settings","view.export","ground.get","ground.set","analysis.query_tasks",
                             "analysis.read_contact_settings","analysis.update_contact_settings"}) {
        if (const auto* spec = aiToolRegistry_.find(key))
            tools.registerTool(*spec, [this,key](const QJsonObject& args) {
                return aiToolRegistry_.execute({key,args});
            });
    }
}
