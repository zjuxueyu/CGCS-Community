#include "ai/StructureReadTool.h"

#include "geometry/GeometryBodyLink.h"
#include "model/GuiModel.h"
#include "model/SectionGeometry.h"

#include <QHash>
#include <QJsonArray>
#include <QStringList>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <vector>

namespace gt::ai {
namespace {

using gt::math::Vector3;

constexpr int kDefaultLimit = 50;
constexpr int kMaxLimit = 300;

double tidy(double value) {
    const double rounded = std::round(value * 1.0e6) / 1.0e6;
    return std::abs(rounded) < 5.0e-10 ? 0.0 : rounded;
}

QJsonArray vectorJson(const Vector3& value) {
    return QJsonArray{tidy(value.x()), tidy(value.y()), tidy(value.z())};
}

QString number(double value) {
    return QString::number(tidy(value), 'g', 7);
}

QString vectorText(const Vector3& value) {
    return QStringLiteral("(%1, %2, %3)").arg(number(value.x()), number(value.y()), number(value.z()));
}

bool vectorFromJson(const QJsonValue& value, Vector3* out) {
    const QJsonArray array = value.toArray();
    if (array.size() != 3) return false;
    for (int axis = 0; axis < 3; ++axis) {
        if (!array.at(axis).isDouble()) return false;
        (*out)(axis) = array.at(axis).toDouble();
    }
    return true;
}

const QString kCable = QStringLiteral("cable");
const QString kStrut = QStringLiteral("strut");
const QString kBeam = QStringLiteral("beam");
const QString kMembrane = QStringLiteral("membrane");

QString typeLabel(const QString& type) {
    if (type == kCable) return QStringLiteral("索");
    if (type == kStrut) return QStringLiteral("杆");
    if (type == kBeam) return QStringLiteral("梁");
    return QStringLiteral("膜");
}

bool isSingleNode(const gt::model::GeneralizedNode& node) {
    return node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0;
}

// 子节点 → 所属节点/刚体，以及显示名称（单节点用节点名，刚体子节点为“刚体名 / 子节点名”）。
struct NodeIndex {
    struct Entry {
        const gt::model::Subnode* subnode = nullptr;
        const gt::model::GeneralizedNode* owner = nullptr;
    };
    QHash<int, Entry> entries;

    explicit NodeIndex(const gt::model::GuiModel& model) {
        for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
            for (const gt::model::Subnode& subnode : node.subnodes) {
                entries.insert(subnode.id, {&subnode, &node});
            }
        }
    }
    const Entry* find(int subnodeId) const {
        const auto it = entries.constFind(subnodeId);
        return it == entries.constEnd() ? nullptr : &it.value();
    }
    QString label(int subnodeId) const {
        const Entry* entry = find(subnodeId);
        if (entry == nullptr) return QStringLiteral("#%1").arg(subnodeId);
        const QString owner = entry->owner->name.trimmed().isEmpty() ? QStringLiteral("节点 %1").arg(entry->owner->id)
                                                                      : entry->owner->name.trimmed();
        if (isSingleNode(*entry->owner) || entry->subnode->name.trimmed().isEmpty()) return owner;
        return QStringLiteral("%1 / %2").arg(owner, entry->subnode->name.trimmed());
    }
};

double pointSegmentDistance(const Vector3& point, const Vector3& a, const Vector3& b) {
    const Vector3 ab = b - a;
    const double lengthSquared = ab.squaredNorm();
    if (lengthSquared <= 0.0) return (point - a).norm();
    const double t = std::clamp((point - a).dot(ab) / lengthSquared, 0.0, 1.0);
    return (point - (a + ab * t)).norm();
}

double polylineDistance(const Vector3& point, const std::vector<Vector3>& points, bool closed) {
    if (points.empty()) return std::numeric_limits<double>::infinity();
    if (points.size() == 1) return (point - points.front()).norm();
    double best = std::numeric_limits<double>::infinity();
    const std::size_t segments = closed ? points.size() : points.size() - 1;
    for (std::size_t index = 0; index < segments; ++index) {
        best = std::min(best, pointSegmentDistance(point, points[index], points[(index + 1) % points.size()]));
    }
    return best;
}

// 线段与轴对齐包围盒是否相交（slab 裁剪）。
bool segmentHitsBox(const Vector3& a, const Vector3& b, const Vector3& low, const Vector3& high) {
    double t0 = 0.0;
    double t1 = 1.0;
    const Vector3 d = b - a;
    for (int axis = 0; axis < 3; ++axis) {
        if (std::abs(d(axis)) < 1.0e-15) {
            if (a(axis) < low(axis) || a(axis) > high(axis)) return false;
            continue;
        }
        double enter = (low(axis) - a(axis)) / d(axis);
        double leave = (high(axis) - a(axis)) / d(axis);
        if (enter > leave) std::swap(enter, leave);
        t0 = std::max(t0, enter);
        t1 = std::min(t1, leave);
        if (t0 > t1) return false;
    }
    return true;
}

bool polylineHitsBox(const std::vector<Vector3>& points, bool closed, const Vector3& low, const Vector3& high) {
    if (points.size() == 1) return segmentHitsBox(points.front(), points.front(), low, high);
    const std::size_t segments = closed ? points.size() : points.size() - 1;
    for (std::size_t index = 0; index < segments; ++index) {
        if (segmentHitsBox(points[index], points[(index + 1) % points.size()], low, high)) return true;
    }
    return false;
}

double positiveLength(const QJsonObject& parameters, std::initializer_list<const char*> meterKeys,
                      std::initializer_list<const char*> millimeterKeys) {
    for (const char* key : meterKeys) {
        const double value = parameters.value(QString::fromLatin1(key)).toDouble(0.0);
        if (std::isfinite(value) && value > 0.0) return value;
    }
    for (const char* key : millimeterKeys) {
        const double value = parameters.value(QString::fromLatin1(key)).toDouble(0.0);
        if (std::isfinite(value) && value > 0.0) return value * 1.0e-3;
    }
    return 0.0;
}

// 截面外形：参数化截面（圆/圆管给外径、内径；其他给外包宽高，宽沿局部 y、高沿局部 z），
// 索给公称直径；都没有时由面积折算等效圆直径。
QJsonObject sectionJson(const QString& kind, const QString& name, const QJsonObject& sectionParameters, double area) {
    QJsonObject section;
    if (!name.trimmed().isEmpty()) section.insert(QStringLiteral("name"), name.trimmed());
    QJsonObject parameters = sectionParameters;
    if (!parameters.contains(QStringLiteral("shape")) && !kind.trimmed().isEmpty()) {
        parameters.insert(QStringLiteral("shape"), kind.trimmed());
    }
    const gt::sections::SectionGeometry geometry = gt::sections::computeSectionGeometry(parameters);
    if (geometry.valid) {
        section.insert(QStringLiteral("shape"), geometry.shape);
        if (geometry.round) {
            section.insert(QStringLiteral("outerDiameter"), tidy(geometry.outerDiameter));
            if (geometry.innerDiameter > 0.0) section.insert(QStringLiteral("innerDiameter"), tidy(geometry.innerDiameter));
        } else {
            section.insert(QStringLiteral("width"), tidy(geometry.width));
            section.insert(QStringLiteral("height"), tidy(geometry.height));
        }
        return section;
    }
    const double diameter = positiveLength(sectionParameters,
                                           {"nominalDiameter_m", "equivalentDiameter_m", "outerDiameter_m", "diameter_m",
                                            "nominalDiameter", "equivalentDiameter", "outerDiameter", "diameter"},
                                           {"nominalDiameterMm", "diameterMm", "outerDiameterMm"});
    if (diameter > 0.0) {
        section.insert(QStringLiteral("shape"), QStringLiteral("circular"));
        section.insert(QStringLiteral("outerDiameter"), tidy(diameter));
    } else if (std::isfinite(area) && area > 0.0) {
        section.insert(QStringLiteral("shape"), QStringLiteral("circular"));
        section.insert(QStringLiteral("outerDiameter"), tidy(std::sqrt(4.0 * area / std::numbers::pi)));
        section.insert(QStringLiteral("fromArea"), true);
    }
    return section;
}

// 梁截面的局部轴，与求解器一致（FormFindingModelBuilder::buildBeamReferenceFrame）。
void beamAxes(const Vector3& start, const Vector3& end, const Vector3& localYHint, Vector3* axisY, Vector3* axisZ) {
    const Vector3 ex = (end - start).normalized();
    Vector3 hint = localYHint;
    if (hint.squaredNorm() <= 1.0e-12 || std::abs(ex.dot(hint.normalized())) > 0.98) {
        hint = std::abs(ex.dot(Vector3(0.0, 0.0, 1.0))) > 0.98 ? Vector3(0.0, 1.0, 0.0) : Vector3(0.0, 0.0, 1.0);
    }
    Vector3 ey = hint - ex * ex.dot(hint);
    if (ey.squaredNorm() <= 1.0e-12) ey = Vector3(0.0, 1.0, 0.0) - ex * ex.dot(Vector3(0.0, 1.0, 0.0));
    ey.normalize();
    *axisY = ey;
    *axisZ = ex.cross(ey).normalized();
}

struct ElementItem {
    QString type;
    int id = 0;
    QString name;
    std::vector<int> subnodeIds;
    std::vector<Vector3> points;
    const gt::model::Element* element = nullptr;
    const gt::model::BeamElement* beam = nullptr;
    bool selected = false;
    double distance = 0.0;

    QString displayName() const {
        return name.trimmed().isEmpty() ? QStringLiteral("%1 #%2").arg(typeLabel(type)).arg(id) : name.trimmed();
    }
};

// 线单元按角色分索/杆；膜单元；接触单元不是实物构件（返回空）。
QString elementType(const gt::model::Element& element) {
    if (gt::model::isMembraneElement(element)) return kMembrane;
    if (gt::model::isLineElement(element)) return gt::model::isStrutRole(element.role) ? kStrut : kCable;
    return QString();
}

// types 中的单元（先按类型筛掉再取坐标：大型膜模型不必为膜单元白算）。
std::vector<ElementItem> collectElements(const StructureView& view, const NodeIndex& index, const QSet<QString>& types) {
    std::vector<ElementItem> items;
    const gt::model::GuiModel& model = *view.model;
    const auto pointsOf = [&index](const std::vector<int>& ids, std::vector<Vector3>* points) {
        for (int id : ids) {
            const NodeIndex::Entry* entry = index.find(id);
            if (entry == nullptr) return false;
            points->push_back(entry->subnode->preciseLocalCoord);
        }
        return true;
    };
    for (const gt::model::Element& element : model.elements()) {
        ElementItem item;
        item.type = elementType(element);
        if (item.type.isEmpty() || !types.contains(item.type)) continue;
        item.id = element.id;
        item.name = element.name;
        item.subnodeIds = element.subnodeIds;
        item.element = &element;
        item.selected = view.selectedLineElementIds.contains(element.id);
        if (item.subnodeIds.size() < 2 || !pointsOf(item.subnodeIds, &item.points)) continue;
        items.push_back(std::move(item));
    }
    for (const gt::model::BeamElement& beam : model.beamElements()) {
        if (!types.contains(kBeam)) break;
        ElementItem item;
        item.type = kBeam;
        item.id = beam.id;
        item.name = beam.name;
        item.subnodeIds = {beam.startSubnodeId, beam.endSubnodeId};
        item.beam = &beam;
        item.selected = view.selectedBeamElementIds.contains(beam.id);
        if (!pointsOf(item.subnodeIds, &item.points)) continue;
        items.push_back(std::move(item));
    }
    return items;
}

QJsonObject elementJson(const ElementItem& item, const NodeIndex& index) {
    QJsonObject json{{QStringLiteral("type"), item.type},
                     {QStringLiteral("id"), item.id},
                     {QStringLiteral("name"), item.displayName()}};
    QJsonArray nodeNames;
    for (int id : item.subnodeIds) nodeNames.append(index.label(id));
    json.insert(QStringLiteral("nodes"), nodeNames);
    if (item.type == kMembrane) {
        QJsonArray points;
        for (const Vector3& point : item.points) points.append(vectorJson(point));
        json.insert(QStringLiteral("points"), points);
        Vector3 areaVector = Vector3::Zero();
        for (std::size_t corner = 1; corner + 1 < item.points.size(); ++corner) {
            areaVector += (item.points[corner] - item.points[0]).cross(item.points[corner + 1] - item.points[0]);
        }
        json.insert(QStringLiteral("area"), tidy(0.5 * areaVector.norm()));
        if (areaVector.norm() > 0.0) json.insert(QStringLiteral("normal"), vectorJson(areaVector.normalized()));
        if (item.element->thickness > 0.0) json.insert(QStringLiteral("thickness"), tidy(item.element->thickness));
    } else {
        double length = 0.0;
        for (std::size_t point = 1; point < item.points.size(); ++point) length += (item.points[point] - item.points[point - 1]).norm();
        const Vector3& start = item.points.front();
        const Vector3& end = item.points.back();
        json.insert(QStringLiteral("start"), vectorJson(start));
        json.insert(QStringLiteral("end"), vectorJson(end));
        json.insert(QStringLiteral("length"), tidy(length));
        if (item.points.size() > 2) {
            // 穿过多个节点的滑移索：按顺序给出全部折点。
            QJsonArray points;
            for (const Vector3& point : item.points) points.append(vectorJson(point));
            json.insert(QStringLiteral("points"), points);
        } else if ((end - start).norm() > 0.0) {
            json.insert(QStringLiteral("direction"), vectorJson((end - start).normalized()));
            json.insert(QStringLiteral("midpoint"), vectorJson(0.5 * (start + end)));
        }
        if (item.beam != nullptr) {
            json.insert(QStringLiteral("section"), sectionJson(item.beam->sectionLibraryKind, item.beam->sectionName,
                                                               item.beam->sectionParameters, item.beam->area));
            if ((end - start).norm() > 0.0) {
                Vector3 axisY;
                Vector3 axisZ;
                beamAxes(start, end, item.beam->localYHint, &axisY, &axisZ);
                json.insert(QStringLiteral("localY"), vectorJson(axisY));
                json.insert(QStringLiteral("localZ"), vectorJson(axisZ));
            }
        } else {
            json.insert(QStringLiteral("section"), sectionJson(item.element->sectionLibraryKind, item.element->sectionName,
                                                               item.element->sectionParameters, item.element->area));
        }
    }
    if (item.selected) json.insert(QStringLiteral("selected"), true);
    return json;
}

QList<int> geometryObjectIds(const gt::model::GeneralizedNode& node) {
    gt::geometry::BodyLink link;
    if (node.geometryLink.isEmpty() || !gt::geometry::BodyLink::fromJson(node.geometryLink, &link)) return {};
    return link.objectIds;
}

struct Filters {
    bool wantElements = true;
    bool wantNodes = false;
    bool wantBodies = false;
    QSet<QString> types;
    QStringList names;
    QSet<int> ids;
    bool selectedOnly = false;
    bool hasNear = false;
    Vector3 nearPoint = Vector3::Zero();
    double nearRadius = 0.0;
    bool hasBox = false;
    Vector3 boxLow = Vector3::Zero();
    Vector3 boxHigh = Vector3::Zero();
    int limit = kDefaultLimit;

    bool nameMatches(std::initializer_list<QString> candidates) const {
        if (names.isEmpty()) return true;
        for (const QString& candidate : candidates) {
            const QString trimmed = candidate.trimmed();
            if (trimmed.isEmpty()) continue;
            for (const QString& name : names) {
                if (trimmed.compare(name, Qt::CaseInsensitive) == 0) return true;
            }
        }
        return false;
    }
};

bool parseFilters(const QJsonObject& parameters, Filters* filters, QString* error) {
    const QString items = parameters.value(QStringLiteral("items")).toString(QStringLiteral("elements")).trimmed().toLower();
    filters->wantElements = items == QStringLiteral("elements") || items == QStringLiteral("all");
    filters->wantNodes = items == QStringLiteral("nodes") || items == QStringLiteral("all");
    filters->wantBodies = items == QStringLiteral("bodies") || items == QStringLiteral("all");
    if (!filters->wantElements && !filters->wantNodes && !filters->wantBodies) {
        *error = QStringLiteral("items 应为 elements、nodes、bodies 或 all");
        return false;
    }
    for (const QJsonValue& value : parameters.value(QStringLiteral("types")).toArray()) {
        filters->types.insert(value.toString().trimmed().toLower());
    }
    for (const QJsonValue& value : parameters.value(QStringLiteral("names")).toArray()) {
        const QString name = value.toString().trimmed();
        if (!name.isEmpty()) filters->names << name;
    }
    for (const QJsonValue& value : parameters.value(QStringLiteral("ids")).toArray()) {
        filters->ids.insert(value.toInt());
    }
    filters->selectedOnly = parameters.value(QStringLiteral("selected")).toBool(false);
    // 不指名道姓地查时膜单元数量往往很大，默认只列索、杆、梁。
    if (filters->types.isEmpty()) {
        filters->types = {kCable, kStrut, kBeam};
        if (!filters->names.isEmpty() || !filters->ids.isEmpty() || filters->selectedOnly) filters->types.insert(kMembrane);
    }
    if (parameters.contains(QStringLiteral("near"))) {
        const QJsonObject around = parameters.value(QStringLiteral("near")).toObject();
        filters->nearRadius = around.value(QStringLiteral("radius")).toDouble(-1.0);
        if (!vectorFromJson(around.value(QStringLiteral("point")), &filters->nearPoint) || !(filters->nearRadius > 0.0)) {
            *error = QStringLiteral("near 应为 {\"point\":[x,y,z],\"radius\":正数}");
            return false;
        }
        filters->hasNear = true;
    }
    if (parameters.contains(QStringLiteral("box"))) {
        const QJsonObject box = parameters.value(QStringLiteral("box")).toObject();
        Vector3 a;
        Vector3 b;
        if (!vectorFromJson(box.value(QStringLiteral("min")), &a) || !vectorFromJson(box.value(QStringLiteral("max")), &b)) {
            *error = QStringLiteral("box 应为 {\"min\":[x,y,z],\"max\":[x,y,z]}");
            return false;
        }
        filters->boxLow = a.cwiseMin(b);
        filters->boxHigh = a.cwiseMax(b);
        filters->hasBox = true;
    }
    filters->limit = std::clamp(parameters.value(QStringLiteral("limit")).toInt(kDefaultLimit), 1, kMaxLimit);
    return true;
}

template <typename Item>
void sortByDistance(std::vector<Item>& items, bool hasNear) {
    if (hasNear) {
        std::stable_sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.distance < b.distance; });
    }
}

struct NodeItem {
    int id = 0;
    const NodeIndex::Entry* entry = nullptr;
    double distance = 0.0;
};

struct BodyItem {
    const gt::model::GeneralizedNode* node = nullptr;
    Vector3 low = Vector3::Zero();
    Vector3 high = Vector3::Zero();
    double distance = 0.0;
};

} // namespace

QJsonObject structureReadSchema() {
    return toolSchema(R"({"type":"object","properties":{
        "items":{"type":"string","enum":["elements","nodes","bodies","all"],"description":"查什么：单元（默认）、节点、刚体或全部"},
        "types":{"type":"array","items":{"type":"string","enum":["cable","strut","beam","membrane"]},
                 "description":"单元类型：cable 索、strut 杆、beam 梁、membrane 膜；省略时为索/杆/梁（按名称、id 或选择查询时含膜）"},
        "names":{"type":"array","items":{"type":"string"},"description":"按名称（单元名、节点名、刚体名、子节点名）精确匹配，不区分大小写"},
        "ids":{"type":"array","items":{"type":"integer"},"description":"单元 id（线单元与梁各自编号，可配合 types）、子节点 id 或刚体 id"},
        "selected":{"type":"boolean","description":"只要结构页签中已选的对象（用户说“这根”“所选”时用）"},
        "near":{"type":"object","properties":{"point":{"type":"array","items":{"type":"number"}},"radius":{"type":"number"}},
                "required":["point","radius"],"description":"离 point 不超过 radius 的对象，按距离由近到远"},
        "box":{"type":"object","properties":{"min":{"type":"array","items":{"type":"number"}},"max":{"type":"array","items":{"type":"number"}}},
               "required":["min","max"],"description":"与包围盒相交的对象"},
        "limit":{"type":"integer","description":"每类最多返回的个数，默认 50，最多 300"}}})");
}

QString structureReadDescription() {
    return QStringLiteral(
        "只读查询结构模型（单位 m），不能修改结构模型。单元返回类型、名称、端节点名、起点 start、终点 end、长度、单位方向、中点、"
        "截面（圆形给 outerDiameter/innerDiameter；其他给外包 width/height，梁的宽沿 localY、高沿 localZ；"
        "fromArea=true 表示由面积折算的等效直径）；膜单元返回角点、面积、法向、厚度。"
        "节点返回坐标、所属刚体与连接的单元数；刚体返回包围盒、子节点数与对应的几何对象 id。");
}

ToolResult readStructure(const StructureView& view, const QJsonObject& parameters) {
    if (view.model == nullptr) {
        return toolError(QStringLiteral("结构模型不可用。"), QStringLiteral("no_structure"), false);
    }
    Filters filters;
    QString error;
    if (!parseFilters(parameters, &filters, &error)) {
        return toolError(error + QStringLiteral("。"), QStringLiteral("invalid_parameters"), true);
    }
    const gt::model::GuiModel& model = *view.model;
    const NodeIndex index(model);
    QJsonObject data{{QStringLiteral("units"), QStringLiteral("m")}};
    QStringList summary;
    bool truncated = false;

    if (filters.wantElements) {
        std::vector<ElementItem> matched;
        for (ElementItem& item : collectElements(view, index, filters.types)) {
            if (filters.selectedOnly && !item.selected) continue;
            if (!filters.ids.isEmpty() && !filters.ids.contains(item.id)) continue;
            if (!filters.nameMatches({item.name, item.displayName()})) continue;
            const bool closed = item.type == kMembrane;
            if (filters.hasBox && !polylineHitsBox(item.points, closed, filters.boxLow, filters.boxHigh)) continue;
            if (filters.hasNear) {
                item.distance = polylineDistance(filters.nearPoint, item.points, closed);
                if (item.distance > filters.nearRadius) continue;
            }
            matched.push_back(std::move(item));
        }
        sortByDistance(matched, filters.hasNear);
        QJsonArray elements;
        QHash<QString, int> counts;
        for (const ElementItem& item : matched) {
            ++counts[item.type];
            if (elements.size() >= filters.limit) continue;
            QJsonObject json = elementJson(item, index);
            if (filters.hasNear) json.insert(QStringLiteral("distance"), tidy(item.distance));
            elements.append(json);
        }
        truncated = truncated || static_cast<int>(matched.size()) > elements.size();
        data.insert(QStringLiteral("elements"), elements);
        data.insert(QStringLiteral("matchedElements"), static_cast<int>(matched.size()));
        QStringList parts;
        for (const QString& type : {kCable, kStrut, kBeam, kMembrane}) {
            if (counts.value(type) > 0) parts << QStringLiteral("%1 %2").arg(typeLabel(type)).arg(counts.value(type));
        }
        summary << (matched.empty() ? QStringLiteral("没有符合条件的单元")
                                    : QStringLiteral("单元 %1 个（%2）").arg(matched.size()).arg(parts.join(QStringLiteral("、"))));
    }

    if (filters.wantNodes) {
        QHash<int, int> connections;
        for (const gt::model::Element& element : model.elements()) {
            if (gt::model::isContactElement(element)) continue;
            for (int id : element.subnodeIds) ++connections[id];
        }
        for (const gt::model::BeamElement& beam : model.beamElements()) {
            ++connections[beam.startSubnodeId];
            ++connections[beam.endSubnodeId];
        }
        std::vector<NodeItem> matched;
        for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
            for (const gt::model::Subnode& subnode : node.subnodes) {
                if (!subnode.active) continue;
                const NodeIndex::Entry* entry = index.find(subnode.id);
                if (filters.selectedOnly && !view.selectedSubnodeIds.contains(subnode.id)) continue;
                if (!filters.ids.isEmpty() && !filters.ids.contains(subnode.id)) continue;
                if (!filters.nameMatches({index.label(subnode.id), node.name, subnode.name})) continue;
                const Vector3& point = subnode.preciseLocalCoord;
                if (filters.hasBox && !segmentHitsBox(point, point, filters.boxLow, filters.boxHigh)) continue;
                NodeItem item{subnode.id, entry, 0.0};
                if (filters.hasNear) {
                    item.distance = (point - filters.nearPoint).norm();
                    if (item.distance > filters.nearRadius) continue;
                }
                matched.push_back(item);
            }
        }
        sortByDistance(matched, filters.hasNear);
        QJsonArray nodes;
        for (const NodeItem& item : matched) {
            if (nodes.size() >= filters.limit) break;
            QJsonObject json{{QStringLiteral("id"), item.id},
                             {QStringLiteral("name"), index.label(item.id)},
                             {QStringLiteral("point"), vectorJson(item.entry->subnode->preciseLocalCoord)},
                             {QStringLiteral("elements"), connections.value(item.id)}};
            if (!isSingleNode(*item.entry->owner)) {
                json.insert(QStringLiteral("body"), item.entry->owner->name);
                json.insert(QStringLiteral("bodyId"), item.entry->owner->id);
            }
            if (view.selectedSubnodeIds.contains(item.id)) json.insert(QStringLiteral("selected"), true);
            if (filters.hasNear) json.insert(QStringLiteral("distance"), tidy(item.distance));
            nodes.append(json);
        }
        truncated = truncated || static_cast<int>(matched.size()) > nodes.size();
        data.insert(QStringLiteral("nodes"), nodes);
        data.insert(QStringLiteral("matchedNodes"), static_cast<int>(matched.size()));
        summary << (matched.empty() ? QStringLiteral("没有符合条件的节点") : QStringLiteral("节点 %1 个").arg(matched.size()));
    }

    if (filters.wantBodies) {
        std::vector<BodyItem> matched;
        for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
            if (isSingleNode(node)) continue;
            if (filters.selectedOnly) {
                const bool anySelected = std::any_of(node.subnodes.begin(), node.subnodes.end(), [&view](const gt::model::Subnode& subnode) {
                    return view.selectedSubnodeIds.contains(subnode.id);
                });
                if (!anySelected) continue;
            }
            if (!filters.ids.isEmpty() && !filters.ids.contains(node.id)) continue;
            if (!filters.nameMatches({node.name})) continue;
            BodyItem item;
            item.node = &node;
            item.low = Vector3::Constant(std::numeric_limits<double>::infinity());
            item.high = Vector3::Constant(-std::numeric_limits<double>::infinity());
            const auto grow = [&item](const Vector3& point) {
                item.low = item.low.cwiseMin(point);
                item.high = item.high.cwiseMax(point);
            };
            for (const QVector3D& vertex : node.meshVertices) grow(Vector3(vertex.x(), vertex.y(), vertex.z()));
            for (const gt::model::Subnode& subnode : node.subnodes) grow(subnode.preciseLocalCoord);
            if (!(item.low.x() <= item.high.x())) continue;
            if (filters.hasBox
                && ((item.high - filters.boxLow).minCoeff() < 0.0 || (filters.boxHigh - item.low).minCoeff() < 0.0)) {
                continue;
            }
            if (filters.hasNear) {
                item.distance = (filters.nearPoint - filters.nearPoint.cwiseMax(item.low).cwiseMin(item.high)).norm();
                if (item.distance > filters.nearRadius) continue;
            }
            matched.push_back(item);
        }
        sortByDistance(matched, filters.hasNear);
        QJsonArray bodies;
        for (const BodyItem& item : matched) {
            if (bodies.size() >= filters.limit) break;
            const int active = static_cast<int>(std::count_if(item.node->subnodes.begin(), item.node->subnodes.end(),
                                                              [](const gt::model::Subnode& subnode) { return subnode.active; }));
            QJsonObject json{{QStringLiteral("id"), item.node->id},
                             {QStringLiteral("name"), item.node->name},
                             {QStringLiteral("kind"), item.node->kind},
                             {QStringLiteral("bboxMin"), vectorJson(item.low)},
                             {QStringLiteral("bboxMax"), vectorJson(item.high)},
                             {QStringLiteral("subnodes"), active}};
            QJsonArray objects;
            for (int id : geometryObjectIds(*item.node)) objects.append(id);
            if (!objects.isEmpty()) json.insert(QStringLiteral("geometryObjects"), objects);
            if (filters.hasNear) json.insert(QStringLiteral("distance"), tidy(item.distance));
            bodies.append(json);
        }
        truncated = truncated || static_cast<int>(matched.size()) > bodies.size();
        data.insert(QStringLiteral("bodies"), bodies);
        data.insert(QStringLiteral("matchedBodies"), static_cast<int>(matched.size()));
        summary << (matched.empty() ? QStringLiteral("没有符合条件的刚体") : QStringLiteral("刚体 %1 个").arg(matched.size()));
    }

    QString message = summary.join(QStringLiteral("；")) + QStringLiteral("。");
    if (truncated) {
        data.insert(QStringLiteral("truncated"), true);
        message += QStringLiteral("超出 limit 的部分未列出，可加筛选条件或增大 limit。");
    }
    if (filters.selectedOnly && view.selectedSubnodeIds.isEmpty() && view.selectedLineElementIds.isEmpty()
        && view.selectedBeamElementIds.isEmpty()) {
        message += QStringLiteral("结构页签中当前没有选中的对象，可请用户先在结构页签中选择，或改用名称查询。");
    }
    return ToolResult{true, message, data};
}

QString structureContextSummary(const StructureView& view) {
    if (view.model == nullptr) return QString();
    const gt::model::GuiModel& model = *view.model;
    int singleNodes = 0;
    int bodies = 0;
    int linkedBodies = 0;
    Vector3 low = Vector3::Constant(std::numeric_limits<double>::infinity());
    Vector3 high = Vector3::Constant(-std::numeric_limits<double>::infinity());
    for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
        if (isSingleNode(node)) {
            ++singleNodes;
        } else {
            ++bodies;
            if (!node.geometryLink.isEmpty()) ++linkedBodies;
        }
        for (const gt::model::Subnode& subnode : node.subnodes) {
            low = low.cwiseMin(subnode.preciseLocalCoord);
            high = high.cwiseMax(subnode.preciseLocalCoord);
        }
    }
    QHash<QString, int> counts;
    for (const gt::model::Element& element : model.elements()) {
        const QString type = elementType(element);
        if (!type.isEmpty()) ++counts[type];
    }
    counts[kBeam] = static_cast<int>(model.beamElements().size());
    if (singleNodes == 0 && bodies == 0) {
        return QStringLiteral("结构模型：空（没有节点和单元）。");
    }
    QStringList parts;
    parts << QStringLiteral("节点 %1").arg(singleNodes);
    for (const QString& type : {kCable, kStrut, kBeam, kMembrane}) {
        if (counts.value(type) > 0) parts << QStringLiteral("%1 %2").arg(typeLabel(type)).arg(counts.value(type));
    }
    if (bodies > 0) {
        parts << (linkedBodies > 0 ? QStringLiteral("刚体 %1（%2 个即几何实体）").arg(bodies).arg(linkedBodies)
                                   : QStringLiteral("刚体 %1").arg(bodies));
    }
    QString line = QStringLiteral("结构模型（只读，坐标、长度、截面用 solid.read_structure 查询）：%1；范围 %2~%3。")
                       .arg(parts.join(QStringLiteral("、")), vectorText(low), vectorText(high));

    // 结构页签中已选的对象：用户说“这根梁”“所选的索”时指的就是它们。
    QStringList selected;
    int selectedCount = 0;
    constexpr int kListed = 8;
    const auto listSelected = [&selected, &selectedCount](const QString& type, int id, const QString& name) {
        if (++selectedCount > kListed) return;
        ElementItem item;
        item.type = type;
        item.id = id;
        item.name = name;
        selected << QStringLiteral("%1 %2").arg(typeLabel(type), item.displayName());
    };
    if (!view.selectedLineElementIds.isEmpty()) {
        for (const gt::model::Element& element : model.elements()) {
            const QString type = elementType(element);
            if (!type.isEmpty() && view.selectedLineElementIds.contains(element.id)) listSelected(type, element.id, element.name);
        }
    }
    if (!view.selectedBeamElementIds.isEmpty()) {
        for (const gt::model::BeamElement& beam : model.beamElements()) {
            if (view.selectedBeamElementIds.contains(beam.id)) listSelected(kBeam, beam.id, beam.name);
        }
    }
    if (!view.selectedSubnodeIds.isEmpty()) {
        const NodeIndex index(model);
        for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
            for (const gt::model::Subnode& subnode : node.subnodes) {
                if (!view.selectedSubnodeIds.contains(subnode.id)) continue;
                if (++selectedCount <= kListed) selected << QStringLiteral("节点 %1").arg(index.label(subnode.id));
            }
        }
    }
    if (selectedCount > 0) {
        line += QStringLiteral("\n结构页签中已选 %1 个：%2%3。")
                    .arg(selectedCount)
                    .arg(selected.join(QStringLiteral("、")))
                    .arg(selectedCount > kListed ? QStringLiteral(" 等") : QString());
    }
    return line;
}

} // namespace gt::ai
