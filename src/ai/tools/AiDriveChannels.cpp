#include "AiDriveChannels.h"

#include "ai/AiToolRegistry.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/DynamicAnalysisTypes.h"
#include "model/AxialSpring.h"
#include "model/GuiModel.h"

#include <QJsonArray>
#include <QMap>
#include <QSet>
#include <QStringList>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace gt::ai::drives::channels {

void extend(QJsonObject& fields) {
    const auto schema = toolSchema(R"JSON({
      "cableDrives":{"type":"array","description":"完整替换索驱动，[] 清空。时间 s、原长增量 m，负值收索。每条用 duration+deltaLength 或 timeDeltaTable。同步组首项提供曲线，其余成员可只给目标和组号。","items":{
        "type":"object","required":["elementId"],"properties":{
          "elementId":{"type":"integer","minimum":1},
          "segmentIndex":{"type":"integer","minimum":0,"description":"0 或省略为整索，连续索启用摩擦后可指定从 1 开始的索段。"},
          "groupId":{"type":"integer","minimum":1,"description":"相同正整数代表共用一条曲线。省略表示独立驱动。"},
          "startTime":{"type":"number","minimum":0},"duration":{"type":"number"},"deltaLength":{"type":"number"},
          "timeDeltaTable":{"type":"array","description":"[[时间,原长增量],...]，单点表示全程恒定增量，多点线性插值。","items":{"type":"array","items":{"type":"number"}}}
        }}},
      "inflationDrives":{"type":"array","description":"完整替换充气驱动，[] 清空。根据模型气室取恒压增量 Pa 或封闭气体参考体积增量 m³。","items":{
        "type":"object","required":["loadId","points"],"properties":{
          "loadId":{"type":"integer","description":"正数为模型充气荷载。负数仅用于编辑当前旧分步任务已有临时气室，须沿用 analysis.read_drives 返回的编号。"},
          "points":{"type":"array","description":"[[时间 s,增量],...]，线性插值。","items":{"type":"array","items":{"type":"number"}}}
        }}},
      "supportDrives":{"type":"array","description":"完整替换支座位移，[] 清空。只允许支座已约束的平动方向，动力分析首个位移须为零。","items":{
        "type":"object","required":["constraintId","axis","points"],"properties":{
          "constraintId":{"type":"integer","minimum":1},"axis":{"type":"string","enum":["X","Y","Z"]},
          "points":{"type":"array","description":"[[时间 s,相对支座原位置的位移 m],...]，线性插值。","items":{"type":"array","items":{"type":"number"}}}
        }}}
    })JSON");
    for (auto it = schema.begin(); it != schema.end(); ++it) fields.insert(it.key(), it.value());
}

namespace {
using Options = analysis::DynamicAnalysisOptions;
using Cable = analysis::DrivenCableSchedule;
using Target = QPair<int, int>; // model element and one-based span (0 = whole)
using Points = std::vector<std::array<double, 2>>;

void require(bool ok, const QString& why) {
    if (!ok) throw std::invalid_argument(why.toStdString());
}

Points parsePoints(const QJsonValue& raw, const QString& tag) {
    const auto rows = raw.toArray();
    require(!rows.isEmpty(), tag + "至少需要一个时程点。");
    Points points;
    points.reserve(rows.size());
    for (const auto& value : rows) {
        const auto pair = value.toArray();
        require(pair.size() == 2 && pair.at(0).isDouble() && pair.at(1).isDouble(),
                tag + "时程应为 [时间, 增量] 两列。");
        const double t = pair.at(0).toDouble(), delta = pair.at(1).toDouble();
        require(std::isfinite(t) && t >= 0. && std::isfinite(delta * 1000.)
                    && (points.empty() || t > points.back()[0]),
                tag + "时间须非负且严格递增，增量须为有限值。");
        points.push_back({t, delta});
    }
    return points;
}

double interpolate(const Points& points, double t) {
    const auto b = std::lower_bound(points.begin(), points.end(), t,
                                    [](const auto& pt, double t) { return pt[0] < t; });
    if (b == points.begin()) return b->at(1);
    if (b == points.end()) return points.back()[1];
    const auto& a = *(b - 1);
    return std::lerp(a[1], (*b)[1], (t - a[0]) / ((*b)[0] - a[0]));
}

Points cablePoints(const Cable& c) {
    if (!c.timeDeltaTable.empty()) return c.timeDeltaTable;
    return {{c.startTime, 0.}, {c.startTime + c.duration, c.deltaLength}};
}

Cable readCable(const QJsonObject& v, double duration, const QString& tag) {
    Cable c;
    if (v.contains("timeDeltaTable")) {
        require(!v.contains("startTime") && !v.contains("duration") && !v.contains("deltaLength"),
                tag + "时程表与单段斜坡不能同时使用。");
        c.timeDeltaTable = parsePoints(v["timeDeltaTable"], tag);
        c.startTime = c.timeDeltaTable.front()[0];
        c.duration = c.timeDeltaTable.back()[0] - c.startTime;
        c.deltaLength = c.timeDeltaTable.back()[1];
    } else {
        c.startTime = v["startTime"].toDouble();
        c.duration = v["duration"].toDouble();
        c.deltaLength = v["deltaLength"].toDouble();
        require((!v.contains("startTime") || v["startTime"].isDouble())
                    && c.startTime >= 0. && c.startTime < duration && c.duration > 0.
                    && std::isfinite(c.startTime + c.duration) && c.startTime + c.duration > c.startTime
                    && std::isfinite(c.deltaLength * 1000.) && c.deltaLength != 0.,
                tag + "斜坡须在分析时段内开始，duration 为正且 deltaLength 非零。");
    }
    return c;
}

void saveArray(QJsonObject& cfg, const QString& key, const QJsonArray& rows) {
    if (rows.isEmpty()) cfg.remove(key);
    else cfg[key] = rows;
}

// The UI stores groups by member identity. Associate external group IDs with
// the same membership so reordering curves cannot attach an ID to another group.
QString signature(const QList<Target>& members) {
    QStringList keys;
    for (const auto& [id, segment] : members) keys.append(QString("%1:%2").arg(id).arg(segment));
    keys.sort();
    return keys.join(',');
}

void setCables(const QJsonArray& input, const model::GuiModel& model, Options& o) {
    QSet<Target> assigned;
    QSet<int> whole, split;
    QMap<int, QList<Target>> groups;
    QList<int> order;
    QMap<int, int> leaders;
    QMap<int, std::vector<int>> spans;
    QJsonArray segments;
    auto& cables = o.cableDrives;
    cables.clear();
    cables.reserve(input.size());
    for (const auto& raw : input) {
        const auto v = raw.toObject();
        const int id = v.value("elementId").toInt();
        const int segment = v.contains("segmentIndex") ? v.value("segmentIndex").toInt(-1) : 0;
        const int group = v.contains("groupId") ? v.value("groupId").toInt(-1) : 0;
        const auto tag = QString("索 #%1 · ").arg(id);
        const auto* el = model.findElement(id);
        require(id > 0 && el && model::isLineElement(*el) && !model::isAxialSpring(*el)
                    && el->analysisType == 1 && std::isfinite(el->stiffness) && el->stiffness > 0.
                    && std::isfinite(el->restLength) && el->restLength > 0. && el->subnodeIds.size() >= 2,
                tag + "需要有效的弹性线单元，EA 和原长必须为正。");
        require(segment >= 0 && (!segment || (o.considerCableFriction
                    && analysis::isDrivenFrictionSegmentCable(*el) && segment < int(el->subnodeIds.size()))),
                tag + "分段驱动需要启用连续索摩擦，段号从 1 到节点数减一。");
        const Target target{id, segment};
        require(!assigned.contains(target) && !(segment ? whole : split).contains(id),
                tag + "驱动目标重复或同时指定了整索与索段。");
        assigned.insert(target);
        (segment ? split : whole).insert(id);
        require(!v.contains("groupId") || group > 0, tag + "groupId 必须为正整数。");

        Cable c;
        if (group && leaders.contains(group)) {
            c = cables.at(leaders.value(group));
            if (v.contains("timeDeltaTable") || v.contains("duration") || v.contains("startTime")
                || v.contains("deltaLength"))
                require(cablePoints(c) == cablePoints(readCable(v, o.totalTime, tag)),
                        tag + "同一同步组的索必须共用相同时程。");
        } else {
            c = readCable(v, o.totalTime, tag);
            if (group) {
                order.append(group);
                leaders.insert(group, int(cables.size()));
            }
        }
        c.elementId = id;
        if (segment) spans[id].push_back(int(cables.size()));
        else {
            for (const auto& point : cablePoints(c)) {
                const double targetLength = el->restLength + point[1];
                require(std::isfinite(targetLength) && targetLength > 1.e-6 * el->restLength,
                        tag + "驱动后目标原长过小或无效。");
            }
        }
        if (group) groups[group].append(target);
        cables.push_back(std::move(c));
        segments.append(segment);
    }

    // The sliding law transfers material between spans. Check the sum at
    // every breakpoint of the piecewise-linear commands, not each nominal span.
    for (auto it = spans.cbegin(); it != spans.cend(); ++it) {
        const double initial = model.findElement(it.key())->restLength;
        std::vector<double> times;
        std::vector<Points> curves;
        for (int index : it.value()) {
            curves.push_back(cablePoints(cables[index]));
            for (const auto& point : curves.back()) times.push_back(point[0]);
        }
        std::sort(times.begin(), times.end());
        times.erase(std::unique(times.begin(), times.end()), times.end());
        for (double t : times) {
            double stock = initial;
            for (const auto& curve : curves) stock += interpolate(curve, t);
            require(std::isfinite(stock) && stock > 1.e-12,
                    QString("连续索 #%1 在 %2 s 的各段驱动使总原长无效。").arg(it.key()).arg(t));
        }
    }

    QJsonArray lines, mixed;
    QJsonObject ids;
    for (int group : order) {
        const auto& members = groups[group];
        const bool segmented = std::any_of(members.begin(), members.end(), [](Target p) { return p.second != 0; });
        QJsonArray values;
        for (const auto& [id, span] : members) {
            if (segmented) values.append(QJsonArray{id, span});
            else values.append(id);
        }
        (segmented ? mixed : lines).append(values);
        ids[signature(members)] = group;
    }
    auto& cfg = o.robotDynamics;
    saveArray(cfg, "cableDriveSegments", split.isEmpty() ? QJsonArray{} : segments);
    saveArray(cfg, "cableDriveGroups", lines);
    saveArray(cfg, "segmentDriveGroups", mixed);
    if (ids.isEmpty()) cfg.remove("cableDriveGroupIds");
    else cfg["cableDriveGroupIds"] = ids;
}

QString chamberMode(const model::InflationLoad& load) {
    return load.pressureMode == model::InflationPressureMode::SealedGas ? "volume_delta" : "pressure";
}

void setChambers(const QJsonArray& values, const model::GuiModel& model, Options& o) {
    // SteppedDriveAdapter maps old task-local chambers to negative range
    // indices. Preserve those references until the adapter writes back.
    const auto extras = o.robotDynamics.value("extraChambers").toArray();
    QMap<int, QJsonObject> byId;
    for (const auto& entry : extras) {
        const auto c = entry.toObject();
        const int id = c.value("id").toInt();
        if (id < 0) byId.insert(id, c);
    }
    QSet<int> used;
    QJsonArray result;
    for (const auto& raw : values) {
        const auto v = raw.toObject();
        const int id = v.value("loadId").toInt();
        const auto tag = QString("气室 #%1 · ").arg(id);
        require(id != 0 && !used.contains(id), tag + "气室编号不能为零或重复。");
        used.insert(id);
        QString mode;
        double base;
        if (id < 0) {
            const auto c = byId.value(id);
            mode = c.value("mode").toString();
            require((mode == "pressure" || mode == "volume_delta") && c.value("base").isDouble()
                        && !c.value("membranes").toArray().isEmpty(),
                    tag + "请沿用当前分步任务的临时气室编号。");
            base = c.value("base").toDouble();
            if (mode == "pressure") base += c.value("external").toDouble(101325.);
        } else {
            const auto* load = model.findInflationLoad(id);
            require(load && !load->targetMembraneElementIds.empty(), tag + "充气荷载不存在或未指定气室膜面。");
            mode = chamberMode(*load);
            double geometry = 0.;
            QString error;
            if (!model.inflationCavityVolume(load->targetMembraneElementIds, load->closureMode, &geometry, &error))
                throw std::invalid_argument((tag + error).toStdString());
            base = load->externalPressure + load->initialGaugePressure;
            if (mode == "volume_delta") {
                require(base > 0. && std::isfinite(base), tag + "封闭气体的初始绝对压强须为正。");
                base = load->referenceVolume > 0. ? load->referenceVolume : geometry;
            }
        }
        const bool volume = mode == "volume_delta";
        for (const auto& point : parsePoints(v["points"], tag)) {
            const double target = base + point[1];
            require(std::isfinite(target) && target > (volume ? 1.e-12 : 0.),
                    tag + (volume ? "驱动后参考体积须大于 1e-12 m³。" : "驱动后绝对压强须为正。"));
        }
        result.append(QJsonObject{{"loadId", id}, {"mode", mode}, {"points", v["points"]}});
    }
    saveArray(o.robotDynamics, "inflationDrives", result);
    QJsonArray retained;
    for (const auto& entry : extras)
        if (used.contains(entry.toObject().value("id").toInt())) retained.append(entry);
    saveArray(o.robotDynamics, "extraChambers", retained);
}

void setSupports(const QJsonArray& values, const model::GuiModel& model, Options& o) {
    QSet<QPair<int,int>> used;
    QJsonArray result;
    const bool dynamic = !o.robotDynamics.value("quasiStatic").toBool();
    for (const auto& raw : values) {
        const auto v = raw.toObject();
        const int id = v.value("constraintId").toInt();
        const auto axis = v.value("axis").toString();
        const int direction = axis.size() == 1 ? int(QStringLiteral("XYZ").indexOf(axis)) : -1;
        const auto* c = model.findConstraint(id);
        const auto tag = QString("支座 #%1 %2 · ").arg(id).arg(axis);
        require(id > 0 && c && c->type.compare("support", Qt::CaseInsensitive) == 0
                    && !c->subnodeIds.empty() && model.findSubnode(c->subnodeIds.front())
                    && direction >= 0 && c->fixedTranslations[direction],
                tag + "请选择有效支座已约束的 X、Y 或 Z 平动方向。");
        const int node = c->subnodeIds.front();
        require(!used.contains({node, direction}), tag + "同一节点的支座方向不能重复指定。");
        used.insert({node, direction});
        const auto points = parsePoints(v["points"], tag);
        require(!dynamic || points.front()[1] == 0., tag + "动力分析的支座位移须从零开始。");
        for (size_t i = 1; i < points.size(); ++i)
            require(std::isfinite((points[i][1] - points[i-1][1]) / (points[i][0] - points[i-1][0])),
                    tag + "支座速度须为有限值。");
        result.append(QJsonObject{{"constraintId", id}, {"subnodeId", node}, {"axis", axis}, {"points", v["points"]}});
    }
    saveArray(o.robotDynamics, "supportDrives", result);
}

QMap<Target, int> groupNumbers(const QJsonObject& cfg) {
    const auto ids = cfg.value("cableDriveGroupIds").toObject();
    QList<QList<Target>> groups;
    for (const auto& entry : cfg.value("cableDriveGroups").toArray()) {
        QList<Target> members;
        for (const auto& id : entry.toArray()) members.append({id.toInt(), 0});
        if (!members.isEmpty()) groups.append(members);
    }
    for (const auto& entry : cfg.value("segmentDriveGroups").toArray()) {
        QList<Target> members;
        for (const auto& row : entry.toArray()) {
            const auto pair = row.toArray();
            if (pair.size() == 2) members.append({pair.at(0).toInt(), pair.at(1).toInt()});
        }
        if (!members.isEmpty()) groups.append(members);
    }

    // Older UI-created files have no numeric IDs. Allocate them in the
    // same order on every page, reserving any existing explicit IDs first.
    QSet<int> used;
    for (const auto& group : groups) used.insert(ids.value(signature(group)).toInt());
    QMap<Target, int> result;
    int next = 1;
    for (const auto& group : groups) {
        int id = ids.value(signature(group)).toInt();
        if (id <= 0) {
            while (used.contains(next)) ++next;
            id = next++;
        }
        for (const auto& target : group) result.insert(target, id);
    }
    return result;
}

void annotateCables(QJsonObject& data, const Options& o) {
    const auto spans = o.robotDynamics.value("cableDriveSegments").toArray();
    const auto groups = groupNumbers(o.robotDynamics);
    // Count the whole task even when the current page contains no cables.
    int independent = 0;
    QSet<int> activeGroups;
    for (int i = 0; i < int(o.cableDrives.size()); ++i) {
        const int segment = i < spans.size() ? spans.at(i).toInt() : 0;
        const int group = groups.value({o.cableDrives[i].elementId, segment});
        if (group > 0) activeGroups.insert(group);
        else ++independent;
    }
    data["cableCurveCount"] = independent + int(activeGroups.size());
    auto cables = data.value("cableDrives").toArray();
    if (cables.isEmpty()) return;
    for (int i = 0; i < cables.size(); ++i) {
        auto row = cables.at(i).toObject();
        const int index = row.take("_scheduleIndex").toInt(i);
        const int segment = index >= 0 && index < spans.size() ? spans.at(index).toInt() : 0;
        const int group = groups.value({row.value("elementId").toInt(), segment});
        row["segmentIndex"] = segment;
        if (group > 0) row["groupId"] = group;
        cables[i] = row;
    }
    data["cableDrives"] = cables;
}

QJsonArray pageDrives(const QJsonArray& array, int offset, int limit, const QJsonObject& request, bool air) {
    const int first = request.value("pointOffset").toInt(), n = request.value("pointLimit").toInt(8);
    QJsonArray page;
    for (int i = offset; i < array.size() && i - offset < limit; ++i) {
        auto row = array.at(i).toObject();
        const auto all = row.value("points").toArray();
        if (request.contains("atTime") && row.value("enabled").toBool(true) && !all.isEmpty()) {
            const auto points = parsePoints(all, air ? "充气驱动" : "支座位移");
            row["commandDelta"] = interpolate(points, request.value("atTime").toDouble());
        }
        row["unit"] = !air ? "m" : row.value("mode") == "volume_delta" ? "m³" : "Pa";
        QJsonArray points;
        for (int j = first; j < all.size() && j - first < n; ++j) points.append(all.at(j));
        row["pointCount"] = int(all.size());
        row["points"] = points;
        row["nextPointOffset"] = first < all.size() - n ? QJsonValue(first + n) : QJsonValue(QJsonValue::Null);
        page.append(row);
    }
    return page;
}
} // namespace

void apply(const QJsonObject& p, const model::GuiModel& model, Options& options) {
    // A mixed request is atomic, including its grouping metadata.
    for (const auto key : {"cableDrives", "inflationDrives", "supportDrives"})
        require(!p.contains(key) || p.value(key).isArray(), QString("%1 必须是数组。").arg(key));
    if (!p.contains("cableDrives") && !options.considerCableFriction) {
        for (const auto span : options.robotDynamics.value("cableDriveSegments").toArray())
            require(span.toInt() == 0, "仍有索段驱动。请同时移除分段命令或保留连续索摩擦。");
    }
    if (!p.contains("supportDrives") && !options.robotDynamics.value("quasiStatic").toBool()) {
        for (const auto& entry : options.robotDynamics.value("supportDrives").toArray()) {
            const auto row = entry.toObject();
            const auto points = row.value("points").toArray();
            if (!row.value("enabled").toBool(true) || points.isEmpty()) continue;
            const auto first = points.first().toArray();
            require(first.size() == 2 && first.at(1).toDouble() == 0., "动力分析的支座位移须从零开始。");
        }
    }
    if (!p.contains("cableDrives") && !p.contains("inflationDrives") && !p.contains("supportDrives")) return;
    Options draft = options;
    if (p.contains("cableDrives")) setCables(p["cableDrives"].toArray(), model, draft);
    if (p.contains("inflationDrives")) setChambers(p["inflationDrives"].toArray(), model, draft);
    if (p.contains("supportDrives")) setSupports(p["supportDrives"].toArray(), model, draft);
    if (p.contains("cableDrives")) options.cableDrives = std::move(draft.cableDrives);
    options.robotDynamics = std::move(draft.robotDynamics);
}

void describe(QJsonObject& data, const model::GuiModel& model, const Options& options,
              const QJsonObject& request) {
    annotateCables(data, options);
    if (request.contains("jointId") || request.contains("axis") || request.contains("elementId")) return;

    // Keep the original joint/cable page and cursor independent. A page
    // here advances each of the four lists by the same number of rows.
    const int offset = request.value("channelOffset").toInt();
    const int limit = request.value("channelLimit").toInt(12);
    require(offset >= 0 && limit >= 1 && limit <= 32, "请检查非关节驱动分页参数。");
    const auto air = options.robotDynamics.value("inflationDrives").toArray();
    const auto supports = options.robotDynamics.value("supportDrives").toArray();
    QJsonArray availableAir, availableSupports;
    int chamberCount = 0, supportCount = 0;
    for (const auto& load : model.inflationLoads()) {
        if (load.targetMembraneElementIds.empty()) continue;
        const int i = chamberCount++;
        if (i < offset || i - offset >= limit) continue;
        const auto mode = chamberMode(load);
        availableAir.append(QJsonObject{{"loadId", load.id}, {"name", load.name}, {"mode", mode},
            {"unit", mode == "pressure" ? "Pa" : "m³"}, {"initialGaugePressure", load.initialGaugePressure},
            {"externalPressure", load.externalPressure}, {"referenceVolume", load.referenceVolume}});
    }
    for (const auto& entry : options.robotDynamics.value("extraChambers").toArray()) {
        const auto c = entry.toObject();
        const int id = c.value("id").toInt();
        if (id >= 0) continue;
        const int i = chamberCount++;
        if (i < offset || i - offset >= limit) continue;
        const bool pressure = c.value("mode") == "pressure";
        QJsonObject available{{"loadId", id}, {"temporary", true}, {"mode", c.value("mode")},
            {"unit", pressure ? "Pa" : "m³"}, {"targetMembraneElementIds", c.value("membranes")},
            {"externalPressure", c.value("external").toDouble(101325.)}};
        available[pressure ? "initialGaugePressure" : "referenceVolume"] = c.value("base");
        availableAir.append(available);
    }
    for (const auto& c : model.constraints()) {
        if (c.type.compare("support", Qt::CaseInsensitive) || c.subnodeIds.empty()
            || !model.findSubnode(c.subnodeIds.front())) continue;
        for (int k = 0; k < 3; ++k) {
            if (!c.fixedTranslations[k]) continue;
            const int i = supportCount++;
            if (i < offset || i - offset >= limit) continue;
            availableSupports.append(QJsonObject{{"constraintId", c.id}, {"subnodeId", c.subnodeIds.front()},
                {"name", c.name}, {"axis", QStringLiteral("XYZ").mid(k,1)}, {"unit", "m"}});
        }
    }
    const int count = std::max({chamberCount, supportCount, int(air.size()), int(supports.size())});
    require(offset == 0 || offset < count, "气室和支座分页偏移超出范围。");
    data["channelOffset"] = offset;
    data["channelLimit"] = limit;
    data["nextChannelOffset"] = offset < count - limit ? QJsonValue(offset + limit) : QJsonValue(QJsonValue::Null);
    data["availableChamberCount"] = chamberCount;
    data["availableSupportCount"] = supportCount;
    data["inflationDriveCount"] = int(air.size());
    data["supportDriveCount"] = int(supports.size());
    data["availableChambers"] = availableAir;
    data["availableSupports"] = availableSupports;
    data["inflationDrives"] = pageDrives(air, offset, limit, request, true);
    data["supportDrives"] = pageDrives(supports, offset, limit, request, false);
}

} // namespace gt::ai::drives::channels
