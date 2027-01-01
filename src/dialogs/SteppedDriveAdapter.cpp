#include "dialogs/SteppedDriveAdapter.h"

#include "analysis/AnalysisTaskTypes.h"
#include "analysis/DrivenSimulationService.h"
#include "model/JointMotor.h"

#include <QJsonArray>
#include <QSet>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <set>
#include <utility>
#include <vector>

namespace gt::ui {
namespace {
using namespace analysis;
using Curve = std::vector<std::array<double, 2>>;
using Model = model::GuiModel;

struct ConversionError { QString message; };

void require(bool condition, const QString& error) {
    if (!condition) throw ConversionError{error};
}

QJsonArray jsonCurve(const Curve& values) {
    QJsonArray rows;
    for (const auto& p : values) rows.append(QJsonArray{p[0], p[1]});
    return rows;
}

Curve readCurve(const QJsonObject& spec) {
    Curve curve;
    for (const auto& entry : spec["points"].toArray()) {
        const auto p = entry.toArray();
        require(p.size() >= 2 && p[0].isDouble() && p[1].isDouble(), "驱动曲线的时间或数值无效。");
        curve.push_back({p[0].toDouble(), p[1].toDouble()});
    }
    return curve;
}

struct Ramp {
    int first, last;
    double from, to;
};

// Static solves sample t=T/N,...,T. Timed runs first solve the initial
// equilibrium at t=0, then integrate according to their own time step.
struct Grid {
    int count;
    double duration;
    bool timed;

    void validate() const {
        require(count >= 2 && std::isfinite(duration) && duration > 0., "驱动时长须大于零，分步数至少为 2。");
    }

    double time(int k) const { return duration * (double(k - int(timed)) / (count - int(timed))); }

    Curve points(int first, int last, double a, double b) const {
        first = std::clamp(first, 1, count);
        last = std::clamp(last <= 0 ? count : last, first, count);
        require(!timed || first < last, "动力驱动要求起始步小于结束步。");
        require(std::isfinite(a) && std::isfinite(b), "驱动曲线的起始值或结束值无效。");
        // A one-step jump is represented by two adjacent samples.
        return {{time(last == first ? first - 1 : first), a}, {time(last), b}};
    }

    int step(double t) const {
        const double x = t / duration * (count - int(timed)) + int(timed);
        const double k = std::round(x);
        require(k >= 1. && k <= count && std::abs(x - k) <= 1.e-6,
                QString("时刻 %1 s 未对齐分步位置，请调整曲线或步数。").arg(t, 0, 'g', 10));
        return int(k);
    }

    Ramp ramp(Curve p, bool joint = false, bool support = false) const {
        double prev = -1.;
        for (const auto& v : p) {
            require(std::isfinite(v[0]) && std::isfinite(v[1]) && v[0] >= 0. && v[0] > prev,
                    "驱动曲线须按时间递增，数值须有效。");
            prev = v[0];
        }
        require(!p.empty(), "驱动曲线不能为空。");
        if (joint && p.size() > 2 && p[0][0] == 0. && p[0][1] == 0.) {
            // Strip only the synthetic reference pose, never an actual ramp.
            if ((!timed && p[1][0] <= time(1)) || (timed && p[1][0] == initialTime()) || p[1][1] == 0.) {
                p.erase(p.begin());
                if (timed && p[0][0] == initialTime()) p[0][0] = 0.;
            }
        }
        auto first = p.begin();
        while (p.end() - first > 2 && (*first)[1] == (*(first + 1))[1]) ++first;
        p.erase(p.begin(), first);
        while (p.size() > 2 && p.back()[1] == p[p.size() - 2][1]) p.pop_back();
        require(p.size() <= 2, "原分步求解只能表示一段线性驱动及前后的保持段。");
        if (p.size() == 1) return {1, count, p.front()[1], p.front()[1]};
        const int end = step(p[1][0]);
        if (!timed && p.front()[0] == 0.) {
            if (end == 1 || support) return {1, end, p.front()[1], p.back()[1]};
            return {1, end, std::lerp(p.front()[1], p.back()[1], 1. / end), p.back()[1]};
        }
        const int begin = step(p[0][0]);
        require(begin < end, "驱动区间不足一个分步。");
        return {begin, end, p.front()[1], p.back()[1]};
    }

    // Nonzero starting positions are legal in the old equilibrium solve. A
    // joint history in the editor must still begin at the reference pose.
    double initialTime() const { return timed ? std::min(1.e-9, time(2) * .01) : time(1); }

    template<class Range>
    void setSpan(Range& target, const Ramp& span, const Range* old = nullptr) const {
        target.startStep = span.first;
        target.endStep = span.last;
        if (old) {
            const int first = std::clamp(old->startStep, 1, count);
            const int last = std::clamp(old->endStep <= 0 ? count : old->endStep, first, count);
            if (last == span.last && (first == span.first || (first == last && first == span.first + 1))) {
                target.startStep = old->startStep;
                target.endStep = old->endStep;
            }
        }
    }
};

void importCables(const Model& model, const DrivenSimulationOptions& s, const Grid& grid, DynamicAnalysisOptions& d) {
    std::vector<DrivenElementDriveRange> ranges = s.drivenElementRanges;
    if (ranges.empty()) {
        auto ids = s.targetElementIds;
        if (ids.empty() && s.targetElementId > 0) ids.push_back(s.targetElementId);
        for (int id : ids) {
            DrivenElementDriveRange r;
            r.elementId = id;
            if (s.startLength > 0. && s.endLength > 0.) {
                const auto* e = model.findElement(id);
                require(e != nullptr, QString("找不到原绝对长度驱动的单元 #%1。").arg(id));
                const double length = e->restLength > 0. ? e->restLength : model.lineElementLengthPrecise(*e);
                r.startDelta = s.startLength - length;
                r.endDelta = s.endLength - length;
            }
            ranges.push_back(r);
        }
    }
    require(!ranges.empty(), "原任务没有驱动索。");
    std::map<Curve, std::size_t> lookup;
    std::vector<std::vector<DrivenElementDriveRange>> groups;
    bool segmented = false;
    QJsonArray segments;
    for (const auto& r : ranges) {
        const auto curve = grid.points(r.startStep, r.endStep, r.startDelta, r.endDelta);
        const double t = curve.front()[0];
        d.cableDrives.push_back({r.elementId, t, curve.back()[0] - t, r.endDelta, curve});
        segments.append(r.segmentIndex);
        segmented |= r.segmentIndex > 0;
        const auto [it, inserted] = lookup.try_emplace(curve, groups.size());
        if (inserted) groups.emplace_back();
        groups[it->second].push_back(r);
    }
    QJsonArray whole, spans;
    for (const auto& group : groups) {
        if (group.size() < 2) continue;
        QJsonArray ids, pairs;
        bool hasSegments = false;
        for (const auto& r : group) {
            ids.append(r.elementId);
            pairs.append(QJsonArray{r.elementId, r.segmentIndex});
            hasSegments |= r.segmentIndex > 0;
        }
        if (hasSegments) spans.append(pairs);
        else whole.append(ids);
    }
    // Infer groups only for files saved before explicit membership was available.
    // A split group may still have identical values when the user saves it.
    if (s.dynamicDrive.contains("cableDriveGroupIds"))
        d.robotDynamics["cableDriveGroupIds"] = s.dynamicDrive["cableDriveGroupIds"];
    if (s.dynamicDrive.contains("cableDriveGroups")) {
        whole=s.dynamicDrive["cableDriveGroups"].toArray();
        spans=s.dynamicDrive["segmentDriveGroups"].toArray();
    }
    if (!whole.isEmpty()) d.robotDynamics["cableDriveGroups"] = whole;
    if (segmented) d.robotDynamics["cableDriveSegments"] = segments;
    if (!spans.isEmpty()) d.robotDynamics["segmentDriveGroups"] = spans;
}

QJsonArray importJoints(const DrivenSimulationOptions& s, const Grid& grid) {
    QJsonArray entries;
    for (const auto& r : s.drivenJointRanges) {
        const bool revolute = r.jointType.compare("revolute", Qt::CaseInsensitive) == 0;
        require(revolute || r.jointType.compare("prismatic", Qt::CaseInsensitive) == 0,
                "原分步关节驱动仅支持转动副和移动副。");
        auto p = grid.points(r.startStep, r.endStep, r.startValue, r.endValue);
        model::JointMotor motor;
        motor.mode = "ideal";
        motor.limit = 0.;
        motor.axis = revolute ? "rotation" : "translation";
        if (p.front()[0] == 0. && p.front()[1] != 0. && grid.timed) p.front()[0] = grid.initialTime();
        if (p.front()[1] != 0. && p.front()[0] > grid.initialTime())
            motor.points.push_back({grid.initialTime(), p.front()[1], 0., 0.});
        for (auto v : p)
            if (v[0] > 0.) motor.points.push_back({v[0], v[1], 0., 0.});
        auto spec = model::jointMotorsToJson({motor}).first().toObject();
        spec["jointId"] = r.constraintId;
        entries.append(spec);
    }
    require(!entries.isEmpty(), "原任务没有驱动关节。");
    return entries;
}

QJsonArray importSupports(const Model& model, const DrivenSimulationOptions& s, const Grid& grid) {
    QJsonArray entries;
    for (const auto& r : s.drivenSupportRanges) {
        const auto* support = model.findConstraint(r.constraintId);
        require(support && !support->subnodeIds.empty() && support->type.compare("support", Qt::CaseInsensitive) == 0,
                QString("找不到驱动支座 #%1。").arg(r.constraintId));
        int first = -1;
        const auto add = [&](int axis) {
            const auto curve = grid.points(r.startStep, r.endStep, 0., r.displacement[axis]);
            entries.append(QJsonObject{{"constraintId", r.constraintId}, {"subnodeId", support->subnodeIds.front()},
                                       {"axis", QStringLiteral("XYZ").mid(axis, 1)},
                                       {"points", jsonCurve(curve)}});
        };
        const auto before = entries.size();
        for (int k = 0; k < 3; ++k) if (support->fixedTranslations[k]) {
            if (first < 0) first = k;
            if (r.displacement[k] != 0.) add(k);
        }
        require(first >= 0, QString("支座 #%1 没有约束平动方向。").arg(r.constraintId));
        if (entries.size() == before) add(first);
    }
    require(!entries.isEmpty(), "原任务没有驱动支座。");
    return entries;
}

// Old pressure is an absolute gauge pressure. Old gas volume is relative to
// the base geometry. The unified editor shows increments from the load.
struct Chamber {
    DrivenInflationDriveRange range;
    double base = 0., offset = 0.;
    bool bound = false;
};

Chamber chamber(const Model& model, DrivenInflationDriveRange r, bool pressure) {
    const auto* load = model.findInflationLoad(r.loadId);
    const bool inherit = r.targetMembraneElementIds.empty() && load;
    if (inherit) {
        r.targetMembraneElementIds = load->targetMembraneElementIds;
        r.closureMode = load->closureMode;
        r.externalPressure = load->externalPressure;
        r.gasTemperature = load->gasTemperature;
        r.volumeRegularization = load->volumeRegularization;
        r.reverseDirection = load->reverseDirection;
    }
    require(!r.targetMembraneElementIds.empty(), "充气驱动未指定气室膜面。");
    const bool bound = load && (load->pressureMode == model::InflationPressureMode::SealedGas) != pressure
        && r.targetMembraneElementIds == load->targetMembraneElementIds && r.closureMode == load->closureMode;
    double geometry = 0.;
    if (!pressure) {
        QString error;
        if (!model.inflationCavityVolume(r.targetMembraneElementIds, r.closureMode, &geometry, &error))
            throw ConversionError{error.isEmpty() ? QStringLiteral("无法计算驱动气室体积。") : error};
    }
    if (inherit) {
        if (pressure && r.startGaugePressure == 0. && r.endGaugePressure == 0.)
            r.startGaugePressure = r.endGaugePressure = load->initialGaugePressure;
        if (!pressure && r.startVolumeDelta == 0. && r.endVolumeDelta == 0.)
            r.startVolumeDelta = r.endVolumeDelta = load->referenceVolume - geometry;
    }
    double base = geometry;
    if (bound && pressure) base = load->initialGaugePressure;
    if (bound && !pressure && load->referenceVolume > 0.) base = load->referenceVolume;
    return {r, base, geometry - base, bound};
}

void importAir(const Model& model, const DrivenSimulationOptions& s, const Grid& grid, DynamicAnalysisOptions& d) {
    const bool pressure = s.airDriveMode == "pressure";
    QJsonArray entries, extra;
    QSet<int> assigned;
    for (int i = 0; i < int(s.drivenInflationRanges.size()); ++i) {
        const auto c = chamber(model, s.drivenInflationRanges[i], pressure);
        const auto& r = c.range;
        int id = r.loadId;
        if (!c.bound || assigned.contains(id)) {
            id = -(i + 1);
            QJsonArray membranes;
            for (int element : r.targetMembraneElementIds) membranes.append(element);
            extra.append(QJsonObject{{"id", id}, {"mode", s.airDriveMode}, {"membranes", membranes},
                                     {"base", c.base}, {"external", r.externalPressure}});
        }
        assigned.insert(id);
        const auto p = grid.points(r.startStep, r.endStep,
            (pressure ? r.startGaugePressure : r.startVolumeDelta) + c.offset,
            (pressure ? r.endGaugePressure : r.endVolumeDelta) + c.offset);
        entries.append(QJsonObject{{"loadId", id}, {"mode", s.airDriveMode}, {"points", jsonCurve(p)}});
    }
    require(!entries.isEmpty(), "原任务没有驱动气室。");
    d.robotDynamics["inflationDrives"] = entries;
    if (!extra.isEmpty()) d.robotDynamics["extraChambers"] = extra;
}

template<class From, class To>
void copyStaticSettings(const From& from, To& to) {
    to.solverAlgorithm = from.solverAlgorithm;
    to.autoResidualTolerance = from.autoResidualTolerance;
    to.residualTolerance = from.residualTolerance;
    to.stepTolerance = from.stepTolerance;
    to.maxIterations = from.maxIterations;
    to.initialLambda = from.initialLambda;
    to.lambdaFactor = from.lambdaFactor;
    to.maxLambda = from.maxLambda;
    to.minLambda = from.minLambda;
    to.finiteDifferenceStep = from.finiteDifferenceStep;
    to.membraneHomotopyFactors = from.membraneHomotopyFactors;
    to.considerSelfWeight = from.considerSelfWeight;
    to.considerGroundContact = from.considerGroundContact;
    to.activeLoadGroupIds = from.activeLoadGroupIds;
    to.contactOptions = from.contactOptions;
}

void importSettings(const DrivenSimulationOptions& s, const Grid& grid, DynamicAnalysisOptions& d, FormFindingOptions& f) {
    copyStaticSettings(s, f);
    f.considerLoads = !f.activeLoadGroupIds.empty();
    d.analysisType = "driven";
    d.useJointMotors = f.includeJointMotors = s.driverMode == "joint";
    d.considerStaticLoads = true;
    d.startFromCurrentState = true;
    d.considerGroundContact = s.considerGroundContact;
    d.considerCableFriction = normalizedStaticFrictionMode(s.frictionMode) == "enabled";
    d.cableFrictionMu = s.globalFrictionMu;
    d.maxNewtonIterations = s.maxIterations;
    d.autoResidualTolerance = s.autoResidualTolerance;
    d.residualTolerance = s.residualTolerance;
    d.stepTolerance = s.stepTolerance;
    d.totalTime = grid.duration;
    d.timeStep = grid.timed ? s.dynamicDrive["timeStep"].toDouble(.001) : grid.duration / grid.count;
    d.outputEveryNSteps = s.dynamicDrive["outputEveryNSteps"].toInt(1);
    d.autoContactTimeStep = s.dynamicDrive["autoContactTimeStep"].toBool(true);
    d.frictionMu = s.dynamicDrive["frictionMu"].toDouble();
    d.frictionRegularizationVelocity = s.dynamicDrive["frictionRegularizationVelocity"].toDouble(d.frictionRegularizationVelocity);
    d.contactStiffness = s.dynamicDrive["contactStiffness"].toDouble(d.contactStiffness);
    d.contactDampingRatio = s.dynamicDrive["contactDampingRatio"].toDouble(d.contactDampingRatio);
    d.rayleighAlphaM = s.dynamicDrive["massDamping"].toDouble();
    d.robotDynamics["driveStepCount"] = grid.count;
    if (!grid.timed) {
        d.robotDynamics["quasiStatic"] = true;
        d.robotDynamics["driveDynamicDt"] = s.dynamicDrive["timeStep"].toDouble(.001);
        d.robotDynamics["driveDynamicStride"] = d.outputEveryNSteps;
        d.outputEveryNSteps = 1;
    }
    for (const auto key : {"surfaceContacts", "pulleys"})
        if (s.contactOptions.contains(key)) d.robotDynamics[key] = s.contactOptions.value(key);
    d.robotDynamics["jointDrives"] = QJsonArray{};
}

void exportSettings(const Model& model, const AnalysisTask& task, const Grid& grid, DrivenSimulationOptions& s) {
    const auto& old = task.drivenOptions;
    const auto& d = task.dynamicOptions;
    const auto& f = task.options;
    require(!d.rigidBodyContact && !d.rigidNodeContact && !d.contactStickSlip,
            "原分步求解不支持时程中的刚体接触或粘滑设置。");
    require(d.loadCases.empty() && d.velocityImpacts.empty() && d.groundMotions.empty() && f.loadGroupFactors.empty(),
            "时变荷载、初速度冲击或自定义荷载系数需要通用时程求解。");
    require(d.startFromCurrentState || d.baseStaticTaskId <= 0, "引用静力分析结果起步需要通用时程求解。");
    for (const auto key : {"bodies", "tensionOnly", "motors", "motorOverrides"})
        require(d.robotDynamics.value(key).toArray().isEmpty(), "自定义惯量、单元或电机参数需要通用时程求解。");
    if (grid.timed) {
        require(d.integrator == DynamicIntegrator::Newmark && d.newmarkGamma == .5 && d.newmarkBeta == .25
                && d.massModel == "consistent" && d.linearSolver == "auto" && !d.modifiedNewton
                && d.dampingRatio == 0. && d.rayleighBetaK == 0. && d.contactStepsPerPeriod == 40
                && d.maxAutomaticContactSubsteps == 1000,
                "所选积分、质量、阻尼或求解参数需要通用时程求解。");
    }
    copyStaticSettings(f, s);
    for (const auto key : {"surfaceContacts", "pulleys"}) {
        if (d.robotDynamics.contains(key)) s.contactOptions[key] = d.robotDynamics.value(key);
        else s.contactOptions.remove(key);
    }
    if (!f.considerLoads) s.activeLoadGroupIds.clear();
    const int weight = model.selfWeightGroupId();
    const auto gravity = std::find(old.activeLoadGroupIds.begin(), old.activeLoadGroupIds.end(), weight);
    if (weight > 0 && gravity != old.activeLoadGroupIds.end() && f.considerSelfWeight) {
        // The editor folds the weight group into the gravity checkbox.
        std::erase(s.activeLoadGroupIds, weight);
        const auto index = std::min(s.activeLoadGroupIds.size(), std::size_t(gravity - old.activeLoadGroupIds.begin()));
        s.activeLoadGroupIds.insert(s.activeLoadGroupIds.begin() + index, weight);
        s.considerSelfWeight = old.considerSelfWeight;
    }
    if (d.maxNewtonIterations != old.maxIterations) s.maxIterations = d.maxNewtonIterations;
    if (d.autoResidualTolerance != old.autoResidualTolerance) s.autoResidualTolerance = d.autoResidualTolerance;
    if (d.residualTolerance != old.residualTolerance) s.residualTolerance = d.residualTolerance;
    if (d.stepTolerance != old.stepTolerance) s.stepTolerance = d.stepTolerance;
    if (d.considerGroundContact != old.considerGroundContact) s.considerGroundContact = d.considerGroundContact;
    s.stepCount = grid.count;
    if (d.considerCableFriction != (normalizedStaticFrictionMode(s.frictionMode) == "enabled"))
        s.frictionMode = d.considerCableFriction ? "enabled" : "disabled";
    s.globalFrictionMu = d.cableFrictionMu;
    auto& config = s.dynamicDrive;
    if (config.value("massDamping").toDouble() != d.rayleighAlphaM) config["massDamping"] = d.rayleighAlphaM;
    if (config.value("frictionMu").toDouble() != d.frictionMu) config["frictionMu"] = d.frictionMu;
    // A legacy task may have no dynamic settings at all. Only persist
    // non-default values or updates to previously saved contact parameters.
    const DynamicAnalysisOptions defaults;
    const auto saveContact = [&](const QString& key, double value, double fallback) {
        if (config.value(key).toDouble(fallback) != value) config[key] = value;
    };
    saveContact("frictionRegularizationVelocity", d.frictionRegularizationVelocity, defaults.frictionRegularizationVelocity);
    saveContact("contactStiffness", d.contactStiffness, defaults.contactStiffness);
    saveContact("contactDampingRatio", d.contactDampingRatio, defaults.contactDampingRatio);
    if (config.value("autoContactTimeStep").toBool(true) != d.autoContactTimeStep) config["autoContactTimeStep"] = d.autoContactTimeStep;
    const bool wasTimed = config.value("enabled").toBool(false);
    if (wasTimed != grid.timed) config["enabled"] = grid.timed;
    if (config.value("duration").toDouble(1.) != d.totalTime) config["duration"] = d.totalTime;
    if (!grid.timed && d.robotDynamics.contains("driveDynamicDt")) {
        const auto dt=d.robotDynamics.value("driveDynamicDt").toDouble(.001);
        if (config.value("timeStep").toDouble(.001)!=dt) config["timeStep"]=dt;
        const auto stride = d.robotDynamics.value("driveDynamicStride").toInt(1);
        if (config.value("outputEveryNSteps").toInt(1) != stride) config["outputEveryNSteps"] = stride;
    }
    if (grid.timed) {
        require(std::isfinite(d.timeStep) && d.timeStep > 0. && d.timeStep <= d.totalTime,
                "动力驱动的时间步长无效。");
        if (!wasTimed && !config.contains("smooth")) config["smooth"] = false;
        if (config.value("timeStep").toDouble(.001) != d.timeStep) config["timeStep"] = d.timeStep;
        if (config.value("outputEveryNSteps").toInt(1) != d.outputEveryNSteps) config["outputEveryNSteps"] = d.outputEveryNSteps;
    }
}

template<class Range, class Predicate>
const Range* findRange(const std::vector<Range>& list, Predicate predicate) {
    const auto it = std::find_if(list.begin(), list.end(), predicate);
    return it == list.end() ? nullptr : &*it;
}

void exportCables(const Model& model, const AnalysisTask& task, const Grid& grid, DrivenSimulationOptions& s) {
    const auto& d = task.dynamicOptions;
    const auto& old = task.drivenOptions;
    const auto raw = d.robotDynamics.value("cableDriveSegments");
    const auto segments = raw.toArray();
    require(raw.isUndefined() || (raw.isArray() && segments.size() == int(d.cableDrives.size())),
            "分段索与时程条数不一致。");
    std::set<std::pair<int,int>> seen;
    for (int i = 0; i < int(d.cableDrives.size()); ++i) {
        const auto& cmd = d.cableDrives[i];
        const int segment = segments.isEmpty() ? 0 : segments[i].toInt(-1);
        require(cmd.elementId > 0 && segment >= 0, "索或索段驱动编号无效。");
        if (segment > 0) {
            const auto* cable = model.findElement(cmd.elementId);
            require(cable && isDrivenFrictionSegmentCable(*cable) && segment < int(cable->subnodeIds.size()),
                    "驱动索段不存在，请检查连续索和段号。");
        }
        // Retain the selected inlet for reopening, but check uniqueness by
        // the effective target used by the stepped solver.
        const int inlet = d.considerCableFriction ? std::max(1, segment) : 0;
        require(seen.emplace(cmd.elementId, inlet).second, d.considerCableFriction ?
                "索或索段驱动编号重复。" : "关闭连续索摩擦时，同一根索只能设置一条驱动曲线。");
        auto points = cmd.timeDeltaTable;
        if (points.empty()) points = {{cmd.startTime, 0.}, {cmd.startTime + cmd.duration, cmd.deltaLength}};
        const auto span = grid.ramp(points);
        const auto* prior = findRange(old.drivenElementRanges, [&](const auto& r) {
            return r.elementId == cmd.elementId && r.segmentIndex == segment;
        });
        DrivenElementDriveRange r{cmd.elementId, segment, span.from, span.to};
        grid.setSpan(r, span, prior);
        s.drivenElementRanges.push_back(r);
        if (std::find(s.targetElementIds.begin(), s.targetElementIds.end(), cmd.elementId) == s.targetElementIds.end())
            s.targetElementIds.push_back(cmd.elementId);
    }
    const auto& first = s.drivenElementRanges.front();
    s.targetElementId = first.elementId;
    s.startLength = first.startDelta;
    s.endLength = first.endDelta;
    if (old.drivenElementRanges.empty() && old.targetElementId == first.elementId && old.startLength > 0.
        && old.endLength > 0. && s.drivenElementRanges.size() == 1 && first.segmentIndex == 0
        && first.startStep == 1 && first.endStep == grid.count) {
        if (const auto* e = model.findElement(first.elementId)) {
            const auto length = e->restLength > 0. ? e->restLength : model.lineElementLengthPrecise(*e);
            if (first.startDelta == old.startLength - length && first.endDelta == old.endLength - length) {
                s.startLength = old.startLength;
                s.endLength = old.endLength;
                s.drivenElementRanges.clear();
            }
        }
    }
}

void exportJoints(const Model& model, const AnalysisTask& task, const Grid& grid,
                  const QJsonArray& specs, DrivenSimulationOptions& s) {
    // The editor emits model order. Keep the old leading joint (and the
    // remaining order) because its stroke also defines the task's range.
    const auto& prior = task.drivenOptions.drivenJointRanges;
    std::map<int, std::size_t> order;
    for (std::size_t i = 0; i < prior.size(); ++i) order.emplace(prior[i].constraintId, i);
    QSet<int> seen;
    for (const auto& entry : specs) {
        const auto spec = entry.toObject();
        const int id = spec["jointId"].toInt();
        const QString axis = spec["axis"].toString();
        require(id > 0 && !seen.contains(id) && (axis == "rotation" || axis == "translation")
                && spec["mode"].toString() == "ideal" && !spec["idealVelocity"].toBool() && !spec["limitsEnabled"].toBool(),
                "原分步关节求解只支持转动副和移动副的理想位置驱动。");
        seen.insert(id);
        const auto [it, added] = order.emplace(id, prior.size());
        const auto* old = added ? nullptr : &prior[it->second];
        auto span = grid.ramp(readCurve(spec), true);
        if (old && !grid.timed && old->startStep == 1 && old->endStep == 1 && span.last == 1)
            span.from = old->startValue;
        require(std::abs(span.from) > 1.e-12 || std::abs(span.to) > 1.e-12,
                "原分步求解会忽略恒为零的关节驱动。");
        DrivenJointDriveRange r{id, axis == "rotation" ? "revolute" : "prismatic",
                                 axis == "rotation" ? "angle" : "translation", span.from, span.to};
        if (const auto* joint = model.findConstraint(id))
            require(joint->type.compare(r.jointType, Qt::CaseInsensitive) == 0, "该关节类型需要通用时程求解。");
        grid.setSpan(r, span, old);
        s.drivenJointRanges.push_back(r);
    }
    std::stable_sort(s.drivenJointRanges.begin(), s.drivenJointRanges.end(), [&](const auto& a, const auto& b) {
        return order.at(a.constraintId) < order.at(b.constraintId);
    });
    s.startLength = s.drivenJointRanges.front().startValue;
    s.endLength = s.drivenJointRanges.front().endValue;
}

void exportSupports(const Model& model, const AnalysisTask& task, const Grid& grid,
                    const QJsonArray& specs, DrivenSimulationOptions& s) {
    std::set<std::pair<int,int>> seen;
    for (const auto& entry : specs) {
        const auto spec = entry.toObject();
        const int id = spec["constraintId"].toInt();
        const auto name = spec["axis"].toString();
        const int axis = int(QStringLiteral("XYZ").indexOf(name));
        const auto* support = model.findConstraint(id);
        require(support && !support->subnodeIds.empty() && support->type.compare("support", Qt::CaseInsensitive) == 0
                && (!spec.contains("subnodeId") || spec["subnodeId"].toInt() == support->subnodeIds.front())
                && name.size() == 1
                && axis >= 0 && support->fixedTranslations[axis], QString("支座 #%1 的约束方向无效。").arg(id));
        require(!seen.contains({id, axis}), "同一支座方向的驱动不能重复。");
        seen.insert({id, axis});
        const auto span = grid.ramp(readCurve(spec), false, true);
        require(span.from == 0., "原支座驱动须从零位移开始。");
        const auto match = [id](const auto& r) { return r.constraintId == id; };
        const auto* old = findRange(task.drivenOptions.drivenSupportRanges, match);
        DrivenSupportDriveRange r;
        r.constraintId = id;
        grid.setSpan(r, span, old);
        auto& ranges = s.drivenSupportRanges;
        auto it = std::find_if(ranges.begin(), ranges.end(), match);
        if (it == ranges.end()) {
            if (old) for (int i = 0; i < 3; ++i)
                if (!support->fixedTranslations[i]) r.displacement[i] = old->displacement[i];
            ranges.push_back(r);
            it = ranges.end() - 1;
        } else {
            require(it->startStep == r.startStep && it->endStep == r.endStep,
                    QString("支座 #%1 的各方向须使用相同的起止步。").arg(id));
        }
        it->displacement[axis] = span.to;
    }
    s.startLength = 0.;
    s.endLength = s.drivenSupportRanges.front().displacement.norm();
}

void exportAir(const Model& model, const AnalysisTask& task, const Grid& grid,
               const QJsonArray& specs, DrivenSimulationOptions& s) {
    const auto& prior = task.drivenOptions.drivenInflationRanges;
    s.airDriveMode = specs.first().toObject()["mode"].toString();
    const bool pressure = s.airDriveMode == "pressure";
    QSet<int> seen;
    for (const auto& entry : specs) {
        const auto spec = entry.toObject();
        require((pressure || s.airDriveMode == "volume_delta") && spec["mode"].toString() == s.airDriveMode,
                "原分步求解不能同时驱动压强和气量。");
        const int id = spec["loadId"].toInt();
        require(id != 0 && !seen.contains(id), "气室驱动编号无效或重复。");
        seen.insert(id);
        const auto* old = id < 0 ? (id >= -int(prior.size()) ? &prior[-id - 1] : nullptr)
            : findRange(prior, [id](const auto& r) { return r.loadId == id; });
        require(id > 0 || old, "找不到分步任务中的原气室。");
        DrivenInflationDriveRange source;
        if (old) source = *old;
        else source.chamberId = source.loadId = id;
        const auto c = chamber(model, source, pressure);
        require(id < 0 || c.bound, "充气驱动模式与荷载不匹配。");
        const auto span = grid.ramp(readCurve(spec));
        auto r = c.range;
        const auto setValues = [&](double& a, double& b) {
            // Avoid subtracting and adding the baseline on an unedited curve.
            if (span.from != a + c.offset) a = span.from - c.offset;
            if (span.to != b + c.offset) b = span.to - c.offset;
        };
        if (pressure) setValues(r.startGaugePressure, r.endGaugePressure);
        else setValues(r.startVolumeDelta, r.endVolumeDelta);
        if (old && r.startGaugePressure == c.range.startGaugePressure && r.endGaugePressure == c.range.endGaugePressure
            && r.startVolumeDelta == c.range.startVolumeDelta && r.endVolumeDelta == c.range.endVolumeDelta) r = *old;
        grid.setSpan(r, span, old);
        s.drivenInflationRanges.push_back(std::move(r));
    }
    const auto& first = s.drivenInflationRanges.front();
    s.startLength = pressure ? first.startGaugePressure : first.startVolumeDelta;
    s.endLength = pressure ? first.endGaugePressure : first.endVolumeDelta;
}

QJsonArray active(const QJsonValue& entries) {
    QJsonArray list;
    for (const auto& entry : entries.toArray())
        if (entry.toObject()["enabled"].toBool(true)) list.append(entry);
    return list;
}

} // namespace

QString importSteppedDrive(const model::GuiModel& model, analysis::AnalysisTask& task) {
    try {
        const auto& s = task.drivenOptions;
        const Grid grid{s.stepCount, s.dynamicDrive["duration"].toDouble(1.), s.dynamicDrive["enabled"].toBool()};
        grid.validate();
        analysis::DynamicAnalysisOptions d;
        analysis::FormFindingOptions f;
        importSettings(s, grid, d, f);
        if (s.driverMode == "line") importCables(model, s, grid, d);
        else if (s.driverMode == "joint") d.robotDynamics["jointDrives"] = importJoints(s, grid);
        else if (s.driverMode == "support") d.robotDynamics["supportDrives"] = importSupports(model, s, grid);
        else if (s.driverMode == "air") importAir(model, s, grid, d);
        else return QStringLiteral("无法识别原分步任务的驱动类型。");
        task.dynamicOptions = std::move(d);
        task.options = std::move(f);
        task.typeKey = "dynamic";
        return {};
    } catch (const ConversionError& error) {
        return error.message;
    }
}

QString exportSteppedDrive(const model::GuiModel& model, analysis::AnalysisTask& task) {
    try {
        const auto& d = task.dynamicOptions;
        const auto& robot = d.robotDynamics;
        const Grid grid{robot["driveStepCount"].toInt(100), d.totalTime, !robot["quasiStatic"].toBool()};
        grid.validate();
        const auto joints = d.useJointMotors ? active(robot["jointDrives"]) : QJsonArray{};
        const auto supports = active(robot["supportDrives"]);
        const auto air = active(robot["inflationDrives"]);
        const int count = int(!d.cableDrives.empty()) + int(!joints.isEmpty())
                        + int(!supports.isEmpty()) + int(!air.isEmpty());
        require(count == 1, count ? "组合驱动需要通用时程求解。" : "请先激活一条驱动曲线。");
        auto s = task.drivenOptions;
        exportSettings(model, task, grid, s);
        s.targetElementId = 0;
        s.targetElementIds.clear();
        s.drivenElementRanges.clear();
        s.drivenJointRanges.clear();
        s.drivenSupportRanges.clear();
        s.drivenInflationRanges.clear();
        s.driverMode = !d.cableDrives.empty() ? "line" : !joints.isEmpty() ? "joint" : !air.isEmpty() ? "air" : "support";
        require(!d.considerCableFriction || s.driverMode == "line" || s.driverMode == "support",
                "关节或充气驱动与连续索摩擦同时启用时需要通用时程求解。");
        if (s.driverMode != task.drivenOptions.driverMode) s.returnToStart = false;
        if (s.driverMode == "line") {
            exportCables(model, task, grid, s);
            if (robot.contains("cableDriveGroupIds"))
                s.dynamicDrive["cableDriveGroupIds"] = robot.value("cableDriveGroupIds");
            else s.dynamicDrive.remove("cableDriveGroupIds");
            DynamicAnalysisOptions inferred;
            importCables(model,s,grid,inferred);
            if (inferred.robotDynamics.value("cableDriveGroups").toArray()!=robot.value("cableDriveGroups").toArray()
                || inferred.robotDynamics.value("segmentDriveGroups").toArray()!=robot.value("segmentDriveGroups").toArray()) {
                for (const auto key:{"cableDriveGroups","segmentDriveGroups"})
                    s.dynamicDrive[key]=robot.value(key).toArray();
            }
        }
        else if (s.driverMode == "support") exportSupports(model, task, grid, supports, s);
        else if (s.driverMode == "joint") exportJoints(model, task, grid, joints, s);
        else exportAir(model, task, grid, air, s);
        task.drivenOptions = std::move(s);
        task.typeKey = "drivensimulation";
        return {};
    } catch (const ConversionError& error) {
        return error.message;
    }
}

} // namespace gt::ui
