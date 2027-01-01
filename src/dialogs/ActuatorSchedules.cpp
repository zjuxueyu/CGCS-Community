#include "dialogs/ActuatorSchedules.h"

#include "model/AxialSpring.h"
#include "analysis/DrivenSimulationService.h"
#include "ui/UiLanguage.h"

#include <QHash>
#include <QJsonArray>
#include <QJsonObject>
#include <QSet>
#include <algorithm>
#include <cmath>
#include <utility>
#include <stdexcept>

namespace gt::ui {
namespace {
using Kind = ActuatorSchedule::Kind;

QString label(const char* zh, const char* en) {
    return QString::fromUtf8(isEnglish() ? en : zh);
}

QString invalidPoints() {
    return label("每行填写两个有限数值，时间须非负且严格递增。",
                 "Enter two finite numbers per row with nonnegative, strictly increasing times.");
}

QString checkCurve(const ActuatorSchedule& c, bool friction) {
    if (!c.issue.isEmpty()) return c.issue;
    if (!validActuatorPoints(c.points)) return invalidPoints();
    for (const auto& p : c.points) {
        const double target = c.base + p[1];
        if (!std::isfinite(target)) return invalidPoints();
        if (c.kind == Kind::Cable && (!friction || !c.segmentIndex) && target <= 0.)
            return label("收索后原长须大于零。", "The resulting rest length must be positive.");
        if (c.kind == Kind::Volume && c.base > 0. && target <= 1.e-12)
            return label("气量变化后参考体积须大于零。", "The resulting reference volume must be positive.");
        if (c.kind == Kind::Pressure && !(c.external + target > 0.))
            return label("绝对压强须大于零。", "Absolute pressure must be positive.");
    }
    return {};
}
} // namespace

bool validActuatorPoints(const ActuatorPoints& points) {
    double previous = -1.;
    for (const auto& p : points) {
        if (!std::isfinite(p[0]) || p[0] < 0. || p[0] <= previous || !std::isfinite(p[1] * 1000.)) return false;
        previous = p[0];
    }
    return !points.empty();
}

double ActuatorSchedule::scale() const { return kind == Kind::Pressure ? .001 : 1000.; }
QString ActuatorSchedule::unit() const { return kind == Kind::Support || kind == Kind::Cable ? "mm" : kind == Kind::Pressure ? "kPa" : "L"; }
QString ActuatorSchedule::quantity() const { return kind == Kind::Support ? "Δ" + axis : kind == Kind::Cable ? "ΔL" : kind == Kind::Pressure ? "Δp" : "ΔV"; }
QString ActuatorSchedule::mode() const { return kind == Kind::Pressure ? "pressure" : "volume_delta"; }

QString ActuatorSchedule::description() const {
    const auto valueText = QString::number(base * scale(), 'g', 7);
    if (kind == Kind::Support) return label("支座位移 · %1", "Support displacement · %1").arg(axis);
    if (segmentIndex) return label("选中第 %1 段。开启索摩擦时在该段收放，关闭时调整整根索的原长。",
                                   "Span %1 selected. Feed this span with cable friction on, or change the whole rest length with it off.").arg(segmentIndex);
    if (kind == Kind::Cable)
        return label("原长 %1 mm · 负值收索，正值放索", "Rest length %1 mm · Negative reels in, positive pays out").arg(valueText);
    if (kind == Kind::Pressure)
        return label("初始表压 %1 kPa · 输入表压增量", "Initial gauge pressure %1 kPa · Enter the change").arg(valueText);
    if (base > 0.)
        return label("参考体积 %1 L · 输入气量变化", "Reference volume %1 L · Enter the change").arg(valueText);
    return label("参考体积由初始几何确定 · 输入气量变化", "Initial geometry sets the reference volume");
}

double ActuatorSchedule::value(double t) const {
    if (points.empty()) return 0.;
    const auto b = std::lower_bound(points.begin(), points.end(), t,
                                    [](const auto& p, double x) { return p[0] < x; });
    if (b == points.end()) return points.back()[1];
    if (b == points.begin()) return (*b)[1];
    const auto& a = *(b - 1);
    return std::lerp(a[1], (*b)[1], (t - a[0]) / ((*b)[0] - a[0]));
}

ActuatorSchedules::ActuatorSchedules(const model::GuiModel& model, const analysis::DynamicAnalysisOptions& options,
                                     bool pneumatic, bool supports)
    : air_(pneumatic), supports_(supports), friction_(options.considerCableFriction) {
    const auto segments = options.robotDynamics.value("cableDriveSegments").toArray();
    QHash<QPair<int,int>,int> bySegment;
    QHash<int, int> byId;
    const auto append = [&](int id, const QString& name, Kind kind, double base, double external = 0.) {
        ActuatorSchedule c;
        c.id = id;
        c.title = QString("#%1  %2").arg(id).arg(name).trimmed();
        c.kind = kind;
        c.base = base;
        c.external = external;
        c.points = {{0., 0.}, {std::max(1.e-9, options.totalTime), 0.}};
        byId.insert(id, int(curves.size()));
        curves.push_back(std::move(c));
    };
    if (supports_) {
        for (const auto& constraint : model.constraints()) {
            if (constraint.type.compare("support", Qt::CaseInsensitive) || constraint.subnodeIds.empty()) continue;
            for (int d=0; d<3; ++d) if (constraint.fixedTranslations[d]) {
                const auto axis = QStringLiteral("XYZ").mid(d,1);
                // Put the axis first so it stays visible in a narrow sidebar.
                append(constraint.id, axis + " · " + constraint.name, Kind::Support, 0.);
                curves.back().axis = axis;
                curves.back().subnodeId = constraint.subnodeIds.front();
            }
        }
        for (const auto& value : options.robotDynamics.value("supportDrives").toArray()) {
            const auto spec=value.toObject();
            auto it=std::find_if(curves.begin(),curves.end(),[&](const auto& c) {
                return c.id==spec["constraintId"].toInt() && c.axis==spec["axis"].toString();
            });
            if (it==curves.end()) throw std::invalid_argument("驱动支座或其约束方向已不存在。");
            it->points.clear();
            it->enabled=true;
            it->untouched=false;
            for (const auto& row:spec["points"].toArray()) {
                const auto pair=row.toArray();
                if (pair.size()!=2 || !pair[0].isDouble() || !pair[1].isDouble())
                    throw std::invalid_argument("支座位移曲线无效。");
                it->points.push_back({pair[0].toDouble(),pair[1].toDouble()});
            }
            if (!validActuatorPoints(it->points)) throw std::invalid_argument("支座位移曲线无效。");
        }
        setGroups({});
        return;
    }
    if (air_) {
        for (const auto& load : model.inflationLoads()) {
            const bool sealed = load.pressureMode == model::InflationPressureMode::SealedGas;
            append(load.id, load.name, sealed ? Kind::Volume : Kind::Pressure,
                   sealed ? load.referenceVolume : load.initialGaugePressure, load.externalPressure);
            curves.back().membranes = load.targetMembraneElementIds;
            if (load.targetMembraneElementIds.empty())
                curves.back().issue = label("未指定气室膜面。", "No chamber membranes assigned.");
        }
        for (const auto& v : options.robotDynamics.value("extraChambers").toArray()) {
            const auto c = v.toObject();
            append(c["id"].toInt(),label("气室","Chamber"),c["mode"].toString()=="pressure" ? Kind::Pressure : Kind::Volume,
                   c["base"].toDouble(), c["external"].toDouble(101325.));
            for (const auto& id:c["membranes"].toArray()) curves.back().membranes.push_back(id.toInt());
        }
    } else {
        QSet<int> assigned;
        for (const auto& d : options.cableDrives) assigned.insert(d.elementId);
        for (const auto& e : model.elements()) {
            if (!model::isLineElement(e) || model::isAxialSpring(e) || e.analysisType != 1
                || !(e.stiffness > 0.) || !(e.restLength > 0.)) continue;
            if (!model::isCableRole(e.role) && !assigned.contains(e.id)) continue;
            if (analysis::isDrivenFrictionSegmentCable(e)) {
                const int first = int(curves.size());
                for (int k=1; k<int(e.subnodeIds.size()); ++k) {
                    append(e.id, e.name + label(" · 第 %1 段"," · Span %1").arg(k), Kind::Cable, e.restLength);
                    curves.back().segmentIndex=k;
                    bySegment.insert({e.id,k},int(curves.size())-1);
                }
                byId[e.id] = first;
            } else append(e.id, e.name, Kind::Cable, e.restLength);
        }
    }

    int order = 0;
    // Keep every missing or duplicate entry visible until explicitly removed.
    const auto restore = [&](int id, ActuatorPoints knots, int segment = 0) -> ActuatorSchedule& {
        int idx = segment ? bySegment.value({id,segment}, -1) : byId.value(id, -1);
        if (idx < 0 || curves[idx].enabled) {
            auto& invalid = curves.emplace_back();
            invalid.id = id;
            invalid.kind = air_ ? Kind::Pressure : Kind::Cable;
            invalid.title = QString("#%1  ").arg(id) + label("请检查", "Check target");
            invalid.issue = idx >= 0 ? label("驱动重复，请移除此项。", "Duplicate drive. Remove this row.")
                                     : label("找不到可用目标，请移除此项。", "Target unavailable. Remove this row.");
            invalid.points = {{0., 0.}};
            idx = int(curves.size()) - 1;
        }
        auto& c = curves[idx];
        c.order = order++;
        c.enabled = true;
        c.untouched = false;
        if (validActuatorPoints(knots)) c.points = std::move(knots);
        else if (c.issue.isEmpty()) c.issue = invalidPoints();
        return c;
    };
    if (air_) {
        const auto definitions = options.robotDynamics.value("inflationDrives");
        if (!definitions.isUndefined() && !definitions.isArray())
            restore(0, {}).issue = label("充气驱动格式错误。", "Invalid inflation drive list.");
        for (const auto& item : definitions.toArray()) {
            const auto spec = item.toObject();
            if (!spec.value("enabled").toBool(true)) continue;
            ActuatorPoints knots;
            for (const auto& point : spec.value("points").toArray()) {
                const auto p = point.toArray();
                if (p.size() != 2 || !p[0].isDouble() || !p[1].isDouble()) { knots.clear(); break; }
                knots.push_back({p[0].toDouble(), p[1].toDouble()});
            }
            auto& c = restore(spec.value("loadId").toInt(), std::move(knots));
            if (c.issue.isEmpty() && spec.value("mode").toString() != c.mode())
                c.issue = label("驱动模式与充气荷载不匹配。", "Drive mode does not match the load.");
        }
    } else {
        int index=0;
        for (const auto& d : options.cableDrives) {
            auto knots = d.timeDeltaTable;
            if (knots.empty()) {
                // A zero-duration ramp jumps immediately after startTime.
                const double end = d.duration > 0. ? d.startTime + d.duration
                    : std::nextafter(d.startTime, std::numeric_limits<double>::infinity());
                knots = {{d.startTime, 0.}, {end, d.deltaLength}};
            }
            const int segment = index < segments.size() ? segments.at(index).toInt(-1) : 0;
            auto& c = restore(d.elementId, std::move(knots), segment);
            c.original = d;
            c.legacyWhole = !segment && c.segmentIndex == 1;
            ++index;
        }
    }

    if (!air_ && options.robotDynamics.value("preserveDriveOrder").toBool()) {
        // The saved construction sequence need not follow element numbering.
        std::stable_sort(curves.begin(),curves.end(),[](const auto& a,const auto& b){return a.order<b.order;});
        byId.clear();
        bySegment.clear();
        for (int i=0; i<int(curves.size()); ++i) {
            const auto& c=curves[i];
            if (c.segmentIndex) bySegment.insert({c.id,c.segmentIndex},i);
            if (c.segmentIndex <= 1 && c.issue.isEmpty()) byId.insert(c.id,i);
        }
    }
    // Explicit membership only. A model edited in another version may have
    // stale metadata. Never overwrite a divergent saved command on opening.
    std::vector<std::vector<int>> groups;
    if (!air_) {
        for (const auto& entry : options.robotDynamics.value("cableDriveGroups").toArray()) {
            std::vector<int> group;
            for (const auto& id : entry.toArray()) {
                const int i = byId.value(id.toInt(), -1);
                if (i < 0 || !curves[i].enabled || !curves[i].issue.isEmpty()) continue;
                if (!group.empty() && curves[i].points != curves[group.front()].points) {
                    group.clear();
                    break;
                }
                group.push_back(i);
            }
            if (group.size() > 1) groups.push_back(std::move(group));
        }
        for (const auto& entry:options.robotDynamics.value("segmentDriveGroups").toArray()) {
            std::vector<int> group;
            for (const auto& raw:entry.toArray()) {
                const auto pair=raw.toArray();
                if (pair.size()!=2) {group.clear();break;}
                const int id=pair.at(0).toInt(), segment=pair.at(1).toInt();
                const int i=segment ? bySegment.value({id,segment},-1) : byId.value(id,-1);
                if (i<0 || !curves[i].enabled || !curves[i].issue.isEmpty()) continue;
                if (!group.empty() && curves[i].points!=curves[group.front()].points) {group.clear();break;}
                group.push_back(i);
            }
            if (group.size()>1) groups.push_back(std::move(group));
        }
    }
    setGroups(groups);
}

void ActuatorSchedules::setDuration(double seconds) {
    if (!(seconds > 0.) || !std::isfinite(seconds)) return;
    for (auto& c : curves) if (c.untouched) c.points.back()[0] = seconds;
}

std::vector<int> ActuatorSchedules::members(int index) const {
    if (index < 0 || index >= int(curves.size())) return {};
    const int group = membership_[index];
    if (group < 0) return {index};
    return groups_[group];
}

bool ActuatorSchedules::multipleSpansOnOneCable() const {
    QSet<int> seen;
    for (const auto& c : curves) if (c.enabled && c.segmentIndex) {
        if (seen.contains(c.id)) return true;
        seen.insert(c.id);
    }
    return false;
}

void ActuatorSchedules::applyCableSelection(const std::vector<std::vector<int>>& groups) {
    // With friction off, picking another span only moves the inlet. Preserve
    // the same cable's edited curve and its position in the task sequence.
    QHash<int, int> previous;
    for (int i = 0; i < int(curves.size()); ++i) {
        auto& c = curves[i];
        if (!friction_ && c.enabled && c.segmentIndex) previous.insert(c.id, i);
        c.enabled = false;
    }
    for (const auto& group : groups) for (int i : group) {
        auto& c = curves[i];
        const int prior = previous.value(c.id, i);
        if (prior != i && c.segmentIndex) {
            const auto& old = curves[prior];
            c.points = old.points;
            c.original = old.original;
            c.untouched = old.untouched;
            c.order = old.order;
            c.legacyWhole = false;
        }
        c.enabled = true;
    }
    setGroups(groups);
}

void ActuatorSchedules::setGroups(const std::vector<std::vector<int>>& groups) {
    groups_.clear();
    membership_.assign(curves.size(), -1);
    if (air_ || supports_) return;
    for (const auto& requested : groups) {
        std::vector<int> group;
        for (const int i : requested) {
            if (i < 0 || i >= int(curves.size()) || membership_[i] >= 0 || !curves[i].issue.isEmpty()) continue;
            membership_[i] = int(groups_.size());
            group.push_back(i);
        }
        if (group.empty()) continue;
        if (group.size() == 1) {
            membership_[group.front()] = -1;
            continue;
        }
        const auto& source = curves[group.front()];
        for (const int i : group) {
            auto& c = curves[i];
            // Preserve each original representation if the histories already agree.
            if (c.points != source.points || c.untouched != source.untouched) {
                c.points = source.points;
                c.original = source.original;
                if (c.original) c.original->elementId = c.id;
            }
            c.untouched = source.untouched;
        }
        groups_.push_back(std::move(group));
    }
}

void ActuatorSchedules::setPoints(int index, const ActuatorPoints& points) {
    if (!validActuatorPoints(points)) return;
    for (const int i : members(index)) {
        auto& c = curves[i];
        c.points = points;
        c.untouched = false;
        c.original.reset();
    }
}

QString ActuatorSchedules::problem(int index) const {
    for (const int i : members(index)) {
        const auto reason = checkCurve(curves[i], friction_);
        if (!reason.isEmpty()) return i == index ? reason : curves[i].title + "  " + reason;
    }
    return {};
}

QString ActuatorSchedules::error() const {
    if (!friction_ && multipleSpansOnOneCable())
        return label("关闭索摩擦时，每根连续索只能选择一段。", "Select one span per cable when cable friction is off.");
    for (const auto& c : curves) if (c.enabled) {
        const auto reason = checkCurve(c, friction_);
        if (!reason.isEmpty()) return c.title + "  " + reason;
    }
    return {};
}

void ActuatorSchedules::save(analysis::DynamicAnalysisOptions& options) const {
    std::vector<const ActuatorSchedule*> selected;
    for (const auto& c : curves) if (c.enabled) selected.push_back(&c);
    std::stable_sort(selected.begin(), selected.end(), [](const auto* a, const auto* b) {
        return a->order < b->order;
    });
    if (air_ || supports_) {
        QJsonArray entries;
        for (const auto* c : selected) {
            QJsonArray rows;
            for (const auto& p : c->points) rows.append(QJsonArray{p[0], p[1]});
            if (supports_) entries.append(QJsonObject{{"constraintId",c->id},{"subnodeId",c->subnodeId},{"axis",c->axis},{"points",rows}});
            else entries.append(QJsonObject{{"loadId", c->id}, {"mode", c->mode()}, {"points", rows}});
        }
        const QString key=supports_ ? "supportDrives" : "inflationDrives";
        if (entries.isEmpty()) options.robotDynamics.remove(key);
        else options.robotDynamics.insert(key, entries);
        return;
    }

    // Keep the picked span aligned with its schedule in both friction modes.
    options.cableDrives.clear();
    QSet<int> otherInlets;
    for (const auto* c : selected) {
        if (c->segmentIndex > 1) otherInlets.insert(c->id);
        if (c->original) {
            options.cableDrives.push_back(*c->original);
            continue;
        }
        analysis::DrivenCableSchedule d;
        d.elementId = c->id;
        d.startTime = c->points.front()[0];
        d.duration = c->points.back()[0] - d.startTime;
        d.deltaLength = c->points.back()[1];
        d.timeDeltaTable = c->points;
        options.cableDrives.push_back(std::move(d));
    }

    QJsonArray groups, segmentGroups, segments;
    bool segmented = false;
    // If a second inlet has been added to a legacy command, explicitly
    // encode the first inlet too. Zero cannot coexist with named spans.
    const auto segmentFor = [&](const ActuatorSchedule& c) {
        return c.legacyWhole && !otherInlets.contains(c.id) ? 0 : c.segmentIndex;
    };
    for (const auto* c:selected) {
        segments.append(segmentFor(*c));
        segmented |= segmentFor(*c)>0;
    }
    for (const auto& group : groups_) {
        QJsonArray ids, pairs;
        bool hasSpans=false;
        for (const int i : group) if (curves[i].enabled) {
            const auto& c=curves[i];
            ids.append(c.id);
            pairs.append(QJsonArray{c.id,segmentFor(c)});
            hasSpans |= segmentFor(c)>0;
        }
        if (ids.size() > 1) {
            if (hasSpans) segmentGroups.append(pairs);
            else groups.append(ids);
        }
    }
    if (segmented) options.robotDynamics["cableDriveSegments"]=segments;
    else options.robotDynamics.remove("cableDriveSegments");
    if (segmentGroups.isEmpty()) options.robotDynamics.remove("segmentDriveGroups");
    else options.robotDynamics["segmentDriveGroups"]=segmentGroups;
    if (groups.isEmpty()) options.robotDynamics.remove("cableDriveGroups");
    else options.robotDynamics.insert("cableDriveGroups", groups);
}
} // namespace gt::ui
