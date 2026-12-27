#include "AiDrives.h"
#include "AiDynamicAnalysis.h"
#include "analysis/IdealJointDrive.h"
#include "analysis/JointDriveTasks.h"
#include <Eigen/Eigenvalues>
#include <QJsonArray>
#include <QMap>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <set>
#include <stdexcept>

namespace gt::ai::drives {
using namespace gt::analysis;

QJsonObject extendSchema(QJsonObject schema) {
    auto fields = schema["properties"].toObject();
    const auto more = toolSchema(R"JSON({
      "inheritDriveTaskId":{"type":"integer","description":"复制指定驱动任务的惯量、单拉索和接触条件，不继承驱动命令"},
      "useJointMotors":{"type":"boolean","description":"关节驱动总开关。未指定的轴保持被动"},
      "jointDrives":{"type":"array","description":"任务独立的关节驱动。先用 analysis.read_drives 查询轴。默认 ideal，不施加电机限幅。","items":{
        "type":"object","required":["jointId","axis"],"properties":{
          "jointId":{"type":"integer","description":"运动副约束 ID"},
          "axis":{"type":"string","enum":["rotation","translation","x","y","z"]},
          "mode":{"type":"string","enum":["ideal","position","velocity","effort","power"]},
          "angleUnit":{"type":"string","enum":["rad","deg"],"description":"默认 rad。仅转换角度、角速度及其上下限，增益始终按弧度"},
          "enabled":{"type":"boolean"},
          "points":{"type":"array","description":"[时间s,目标] 或 [时间s,位置,速度,力矩/推力前馈或功率]。两列目标按模式取位置、速度、力矩/推力或W。理想位置从[0,0]起。平移用m。",
                    "items":{"type":"array","items":{"type":"number"}}},
          "kp":{"type":"number"},"kd":{"type":"number"},
          "limit":{"type":"number","description":"电机力矩 N·m 或推力 N 上限，正值"},
          "power":{"type":"number","description":"功率上限 W，0 不限"},
          "speed":{"type":"number","description":"速度上限，0 不限"},
          "limitsEnabled":{"type":"boolean","description":"启用弹性限位"},
          "lowerLimit":{"type":"number"},"upperLimit":{"type":"number"},
          "limitStiffness":{"type":"number"},"limitDamping":{"type":"number"}
        }}},
      "cableDrives":{"type":"array","description":"原长增量，单段 duration+deltaLength 或多点 timeDeltaTable，单位 s、m","items":{
        "type":"object","required":["elementId"],"properties":{
          "elementId":{"type":"integer"},"startTime":{"type":"number"},"duration":{"type":"number"},
          "deltaLength":{"type":"number"},"timeDeltaTable":{"type":"array","items":{"type":"array","items":{"type":"number"}}}
        }}},
      "bodies":{"type":"array","description":"覆盖刚体质心偏移(m)与质心惯量(kg·m²)，初始全局轴顺序 xx yy zz xy xz yz","items":{
        "type":"object","required":["id","inertia"],"properties":{
          "id":{"type":"integer"},"com":{"type":"array","items":{"type":"number"}},"inertia":{"type":"array","items":{"type":"number"}}
        }}},
      "tensionOnly":{"type":"array","description":"仅受拉的弹性索 ID","items":{"type":"integer"}},
      "motors":{"type":"array","description":"兼容旧版刚体铰电机，SI。新任务优先 jointDrives","items":{
        "type":"object","required":["parent","child","axis","kp","kd","maxTorque","points"],"properties":{
          "parent":{"type":"integer"},"child":{"type":"integer"},"axis":{"type":"array","items":{"type":"number"}},
          "kp":{"type":"number"},"kd":{"type":"number"},"maxTorque":{"type":"number"},"maxPower":{"type":"number"},"maxSpeed":{"type":"number"},
          "points":{"type":"array","items":{"type":"array","items":{"type":"number"}}}
        }}},
      "considerCableFriction":{"type":"boolean"},
      "cableFrictionMu":{"type":"number"},"linearSolver":{"type":"string","enum":["auto","lu","damped_lm"]},
      "maxNewtonIterations":{"type":"integer"},"modifiedNewton":{"type":"boolean"},"autoResidualTolerance":{"type":"boolean"},
      "residualTolerance":{"type":"number"},"stepTolerance":{"type":"number"},
      "newmarkGamma":{"type":"number"},"newmarkBeta":{"type":"number"},
      "rayleighAlphaM":{"type":"number"},"rayleighBetaK":{"type":"number"}
    })JSON");
    for (auto it = more.begin(); it != more.end(); ++it)
        fields.insert(it.key(), it.value());
    schema["properties"] = fields;
    return schema;
}

QJsonObject editSchema() {
    auto schema = dynamic::creationSchema();
    auto fields = schema["properties"].toObject();
    for (auto key : {"analysisType", "inheritDriveTaskId", "groundMotions", "velocityImpacts", "impactLoad",
                     "cableRuptures", "ruptureStressMPa"})
        fields.remove(key);
    fields["taskId"] = QJsonObject{{"type", "integer"}};
    fields["replaceJointDrives"] = QJsonObject{
        {"type", "boolean"}, {"description", "true 时用 jointDrives 完整替换所有轴。默认仅修改指定轴的指定字段"}};
    schema["properties"] = fields;
    schema["required"] = QJsonArray{"taskId"};
    return schema;
}

QJsonObject readSchema() {
    return toolSchema(R"JSON({"type":"object","properties":{
       "taskId":{"type":"integer"},"jointId":{"type":"integer"},"axis":{"type":"string","enum":["rotation","translation","x","y","z"]},
       "elementId":{"type":"integer"},"atTime":{"type":"number","description":"额外采样该时刻的指令，单位秒，非求解结果"},
       "offset":{"type":"integer"},"limit":{"type":"integer","description":"轴和索计划分页，默认 12，最大 32"},
       "pointOffset":{"type":"integer"},"pointLimit":{"type":"integer","description":"每条曲线返回的点数，默认 8，最大 100"}
    }})JSON");
}

namespace {
using Axis = std::pair<int, QString>;
using Motor = model::JointMotor;
constexpr auto degrees = std::numbers::pi / 180.0;

void require(bool good, const QString& text) {
    if (!good)
        throw std::invalid_argument(text.toStdString());
}
Axis axisKey(const QJsonObject& s) { return {s.value("jointId").toInt(), s.value("axis").toString()}; }
const AnalysisTask* lookup(const AnalysisTaskState& state, int id) {
    for (const auto& t : state.tasks)
        if (t.id == id && id > 0)
            return &t;
    return nullptr;
}

void patchAxes(const QJsonObject& p, const model::GuiModel& model, DynamicAnalysisOptions& o, bool edit) {
    auto& cfg = o.robotDynamics;
    const bool replace = !edit || p.value("replaceJointDrives").toBool();
    require(!p.contains("replaceJointDrives") || p.contains("jointDrives"), "替换关节驱动时请提供 jointDrives。");
    if (!p.contains("jointDrives"))
        return;
    if (!replace)
        importLegacyJointDrives(model, o);
    QJsonArray axes = replace ? QJsonArray{} : cfg.value("jointDrives").toArray();
    std::set<Axis> seen;
    for (const auto& raw : p.value("jointDrives").toArray()) {
        const auto patch = raw.toObject();
        const auto [id, key] = axisKey(patch);
        const auto* joint = model.findConstraint(id);
        auto tag = QString("运动副 #%1 %2 · ").arg(id).arg(key);
        require(joint && model::jointMotorAxes(joint->type).contains(key),
                tag + "该运动副或轴不存在。请用 analysis.read_drives 核对。");
        require(seen.emplace(id, key).second, tag + "不能重复指定。");
        int slot = -1;
        for (int i = 0; i < axes.size(); ++i)
            if (axisKey(axes[i].toObject()) == Axis{id, key})
                slot = i;
        const bool linear = key == "translation";
        require(!linear || !patch.contains("angleUnit"), tag + "平移轴使用米，不接受角度单位。");
        const double factor = patch.value("angleUnit") == "deg" ? degrees : 1.;
        const auto old = slot < 0 ? QJsonObject{} : axes.at(slot).toObject();
        const auto mode = patch.value("mode").toString(old.value("mode").toString("ideal"));
        const bool ideal = mode == "ideal";
        const bool changed = slot >= 0 && old.value("mode") != mode;
        Motor defaults;
        defaults.axis = key;
        defaults.mode = mode;
        if (linear) {
            defaults.kp = 400.;
            defaults.kd = 20.;
            defaults.limit = 100.;
        }
        defaults.upperLimit = linear ? .1 : std::numbers::pi / 2;
        defaults.lowerLimit = -defaults.upperLimit;
        auto spec = model::jointMotorsToJson({defaults}).first().toObject();
        if (slot >= 0 && !(old.value("mode") == "ideal" && !ideal))
            spec = old;
        spec["mode"] = mode;
        spec["enabled"] = patch.value("enabled").toBool(slot < 0 || old.value("enabled").toBool(true));
        for (auto name : {"kp", "kd", "limit", "power", "speed", "limitsEnabled", "lowerLimit", "upperLimit",
                          "limitStiffness", "limitDamping"}) {
            if (!patch.contains(name))
                continue;
            require(!ideal, tag + "理想位置不使用电机设置，请先选择电机模式。");
            spec[name] = patch[name];
        }
        for (auto name : {"lowerLimit", "upperLimit", "speed"})
            if (patch.contains(name))
                spec[name] = patch[name].toDouble() * factor;
        if (ideal) {
            spec["limitsEnabled"] = false;
            for (auto name : {"kp", "kd", "power", "speed", "limit"})
                spec[name] = 0.;
        }
        if (patch.contains("points")) {
            QJsonArray rows;
            for (const auto& value : patch.value("points").toArray()) {
                auto row = value.toArray();
                require(row.size() == 2 || row.size() == 4, tag + "时程每行应有 2 或 4 列。");
                if (row.size() == 2) {
                    const int col = mode == "velocity" ? 2 : (mode == "effort" || mode == "power") ? 3 : 1;
                    QJsonArray expanded{row.at(0), 0., 0., 0.};
                    expanded[col] = row.at(1);
                    row = expanded;
                }
                row[1] = row.at(1).toDouble() * factor;
                row[2] = row.at(2).toDouble() * factor;
                require(!ideal || (row[2].toDouble() == 0. && row[3].toDouble() == 0.),
                        tag + "理想位置只指定时间和位置。");
                rows.append(row);
            }
            spec["points"] = rows;
        } else if (changed) {
            require((mode == "position" && old["mode"] == "ideal") || (ideal && old["mode"] == "position"),
                    tag + "切换指令物理量时请重新提供 points。");
            QJsonArray rows;
            for (const auto& point : old["points"].toArray()) {
                const auto row = point.toArray();
                rows.append(QJsonArray{row.at(0), row.at(1), 0., 0.});
            }
            spec["points"] = rows;
        } else {
            require(slot >= 0 || !spec["enabled"].toBool(), tag + "新驱动需指定 points，零位保持可填 [[0,0]]。");
        }
        QJsonObject normalized;
        try {
            normalized =
                model::jointMotorsToJson(model::jointMotorsFromJson({spec}, joint->type)).first().toObject();
        } catch (const std::exception& ex) {
            throw std::invalid_argument((tag + QString::fromUtf8(ex.what())).toStdString());
        }
        normalized["jointId"] = id;
        if (slot < 0)
            axes.append(normalized);
        else
            axes[slot] = normalized;
    }
    cfg.remove("motorOverrides");
    cfg["jointDrives"] = axes;
}

void setCables(const QJsonArray& values, const model::GuiModel& m, DynamicAnalysisOptions& o) {
    o.cableDrives.clear();
    QSet<int> used;
    for (auto entry : values) {
        auto v = entry.toObject();
        DrivenCableSchedule c;
        c.elementId = v["elementId"].toInt();
        const auto* el = m.findElement(c.elementId);
        const auto tag = QString("索 #%1 · ").arg(c.elementId);
        require(el && model::isLineElement(*el) && el->analysisType == 1 && el->stiffness > 0. &&
                    el->restLength > 0. && !used.contains(c.elementId),
                tag + "需要未重复的弹性线单元，EA 和原长必须为正。");
        used.insert(c.elementId);
        const auto valid = [&](double delta) { return el->restLength + delta > 1.e-6 * el->restLength; };
        if (v.contains("timeDeltaTable")) {
            require(!v.contains("startTime") && !v.contains("duration") && !v.contains("deltaLength"),
                    tag + "多点时程和单段斜坡只能二选一。");
            double previous = -1.;
            for (auto pair : v["timeDeltaTable"].toArray()) {
                const auto row = pair.toArray();
                require(row.size() == 2 && row[0].toDouble() >= 0. && row[0].toDouble() > previous &&
                            valid(row[1].toDouble()),
                        tag + "时程须为 [非负递增时间,原长增量]，各时刻目标原长必须为正。");
                previous = row[0].toDouble();
                c.timeDeltaTable.push_back({previous, row[1].toDouble()});
            }
            require(c.timeDeltaTable.size() >= 2, tag + "时程至少两个点。");
            c.startTime = c.timeDeltaTable.front()[0];
            c.duration = previous - c.startTime;
            c.deltaLength = c.timeDeltaTable.back()[1];
        } else {
            c.startTime = v["startTime"].toDouble();
            c.duration = v["duration"].toDouble();
            c.deltaLength = v["deltaLength"].toDouble();
            require(c.startTime >= 0 && c.startTime < o.totalTime && c.duration > 0 && c.deltaLength != 0. &&
                        valid(c.deltaLength),
                    tag + "斜坡须在分析时段内开始，持续时间为正，原长增量非零且目标原长为正。");
        }
        o.cableDrives.push_back(std::move(c));
    }
}

void physicalSettings(const QJsonObject& p, const model::GuiModel& m, DynamicAnalysisOptions& o) {
    auto& cfg = o.robotDynamics;
    if (p.contains("bodies")) {
        QSet<int> seen;
        for (auto value : p["bodies"].toArray()) {
            auto b = value.toObject();
            int id = b["id"].toInt();
            const auto* node = m.findGeneralizedNode(id);
            require(node && node->kind.trimmed().compare("Single node", Qt::CaseInsensitive) != 0 &&
                        node->mass > 0 && !seen.contains(id),
                    "须为不重复的刚体编号，且质量为正。");
            seen.insert(id);
            auto v = b["inertia"].toArray();
            require(v.size() == 6 && (!b.contains("com") || b["com"].toArray().size() == 3),
                    "质心偏移须为三维向量，惯量须为 [xx,yy,zz,xy,xz,yz]。");
            Eigen::Matrix3d I;
            I << v[0].toDouble(), v[3].toDouble(), v[4].toDouble(), v[3].toDouble(), v[1].toDouble(),
                v[5].toDouble(), v[4].toDouble(), v[5].toDouble(), v[2].toDouble();
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(I, Eigen::EigenvaluesOnly);
            require(es.info() == Eigen::Success && es.eigenvalues().minCoeff() > 0. &&
                        2. * es.eigenvalues().maxCoeff() <= I.trace() * (1. + 1.e-10),
                    "刚体惯量须正定并满足主惯量三角不等式。");
        }
    }
    if (p.contains("tensionOnly")) {
        QSet<int> seen;
        for (auto v : p["tensionOnly"].toArray()) {
            auto* e = m.findElement(v.toInt());
            require(e && model::isLineElement(*e) && e->analysisType == 1 && !seen.contains(e->id),
                    "仅受拉列表需提供不重复的弹性线单元编号。");
            seen.insert(e->id);
        }
    }
    if (p.contains("motors")) {
        for (auto value : p["motors"].toArray()) {
            auto b = value.toObject();
            auto n = b["axis"].toArray();
            int a = b["parent"].toInt(), child = b["child"].toInt();
            require((a == 0 || m.findGeneralizedNode(a)) && m.findGeneralizedNode(child) && child != a &&
                        n.size() == 3 && std::hypot(n[0].toDouble(), n[1].toDouble(), n[2].toDouble()) > 1.e-12,
                    "旧版电机需要有效的父子刚体和非零转轴。");
            require(b["kp"].toDouble() >= 0 && b["kd"].toDouble() >= 0 && b["maxTorque"].toDouble() > 0 &&
                        b["maxPower"].toDouble(1) > 0 && b["maxSpeed"].toDouble(1) > 0 &&
                        !b["points"].toArray().isEmpty(),
                    "请核对旧版电机的增益、限幅和时程。");
            double prev = -1.;
            for (auto row : b["points"].toArray()) {
                auto v = row.toArray();
                require(v.size() == 4 && v[0].toDouble() >= 0 && v[0].toDouble() > prev,
                        "旧版电机时程为 [秒,rad,rad/s,N·m]，时间严格递增。");
                prev = v[0].toDouble();
            }
        }
    }
    for (auto key : {"bodies", "motors", "tensionOnly"})
        if (p.contains(key))
            cfg[key] = p.value(key);
    if (!cfg.value("motors").toArray().isEmpty()) {
        require(cfg.value("jointDrives").toArray().isEmpty(),
                "旧版 motors 与关节驱动不得重复使用，可先用空数组清除旧版设置。");
        cfg.remove("jointDrives");
    }
    if (o.considerCableFriction && !cfg.value("pulleys").toArray().isEmpty()) {
        const auto error = validateMechanismSettings(cfg, &m, true);
        require(error.isEmpty(), error);
    }
    require(!o.considerCableFriction || cfg.value("tensionOnly").toArray().isEmpty(),
            "连续索滑移与单拉索覆盖不能同时使用。");
}

void numericalOptions(const QJsonObject& p, DynamicAnalysisOptions& o) {
    o.timeStep = p["timeStep"].toDouble(o.timeStep);
    o.totalTime = p["totalTime"].toDouble(o.totalTime);
    o.outputEveryNSteps = p["outputEveryNSteps"].toInt(o.outputEveryNSteps);
    const auto grid = dynamic::checkTimeGrid(o);
    require(grid.isEmpty(), grid);
    o.massModel = p["massModel"].toString(o.massModel);
    o.dampingRatio = p["dampingRatio"].toDouble(o.dampingRatio);
    o.dampingModel = p["dampingModel"].toString(o.dampingModel);
    o.rayleighAlphaM = p["rayleighAlphaM"].toDouble(o.rayleighAlphaM);
    o.rayleighBetaK = p["rayleighBetaK"].toDouble(o.rayleighBetaK);
    require(o.dampingRatio >= 0 && o.dampingRatio <= 1 && o.rayleighAlphaM >= 0 && o.rayleighBetaK >= 0,
            "阻尼比须在 0 至 1，瑞雷阻尼系数非负。");
    if (p.contains("integrator"))
        o.integrator = p["integrator"] == "hht_alpha" ? DynamicIntegrator::HHTAlpha : DynamicIntegrator::Newmark;
    require(!p.contains("hhtAlpha") || o.integrator == DynamicIntegrator::HHTAlpha, "仅 HHT-α 可指定 hhtAlpha。");
    o.hhtAlpha = p["hhtAlpha"].toDouble(o.hhtAlpha);
    o.newmarkGamma = p["newmarkGamma"].toDouble(o.newmarkGamma);
    o.newmarkBeta = p["newmarkBeta"].toDouble(o.newmarkBeta);
    require(o.newmarkBeta > 0 && o.newmarkGamma > 0 && o.hhtAlpha >= -1. / 3 && o.hhtAlpha <= 0.,
            "Newmark 参数须为正，HHT-α 范围为 [-1/3,0]。");
    o.linearSolver = p["linearSolver"].toString(o.linearSolver);
    o.maxNewtonIterations = p["maxNewtonIterations"].toInt(o.maxNewtonIterations);
    o.modifiedNewton = p["modifiedNewton"].toBool(o.modifiedNewton);
    o.autoResidualTolerance = p["autoResidualTolerance"].toBool(o.autoResidualTolerance);
    o.residualTolerance = p["residualTolerance"].toDouble(o.residualTolerance);
    o.stepTolerance = p["stepTolerance"].toDouble(o.stepTolerance);
    require(o.maxNewtonIterations > 0 && o.residualTolerance > 0 && o.stepTolerance > 0,
            "牛顿迭代次数与容差须为正。");
    o.considerCableFriction = p["considerCableFriction"].toBool(o.considerCableFriction);
    o.cableFrictionMu = p["cableFrictionMu"].toDouble(o.cableFrictionMu);
    require(o.cableFrictionMu >= 0 && o.cableFrictionMu <= 5., "连续索摩擦系数须在 0 到 5 之间。");
}

void initialState(const QJsonObject& p, const model::GuiModel& m, const AnalysisTaskState& state,
                  AnalysisTask& t) {
    auto& o = t.dynamicOptions;
    if (p.contains("baseStaticTaskId") && p["startFromCurrentState"].toBool())
        throw std::invalid_argument("不能同时选择静力基准和当前构形起步。");
    o.startFromCurrentState =
        p["startFromCurrentState"].toBool(!p.contains("baseStaticTaskId") && o.startFromCurrentState);
    if (!o.startFromCurrentState) {
        auto* base = lookup(state, p["baseStaticTaskId"].toInt(o.baseStaticTaskId));
        require(dynamic::usableBase(base), "需要已收敛的静力基准任务，或指定 startFromCurrentState=true。");
        require(!p.contains("considerSelfWeight") && !p.contains("activeLoadGroupIds"),
                "静力起步自动继承基准荷载。");
        o.baseStaticTaskId = base->id;
        t.options.activeLoadGroupIds = base->options.activeLoadGroupIds;
        t.options.considerLoads = base->options.considerLoads;
        t.options.considerSelfWeight = base->options.considerSelfWeight;
    } else {
        o.baseStaticTaskId = 0;
        if (p.contains("activeLoadGroupIds")) {
            t.options.activeLoadGroupIds.clear();
            QSet<int> used;
            for (auto v : p["activeLoadGroupIds"].toArray()) {
                int id = v.toInt();
                require(m.findLoadGroup(id) && !used.contains(id), "恒载组不存在或编号重复。");
                used.insert(id);
                if (id == m.selfWeightGroupId())
                    t.options.considerSelfWeight = true;
                else
                    t.options.activeLoadGroupIds.push_back(id);
            }
        }
        t.options.considerSelfWeight = p["considerSelfWeight"].toBool(t.options.considerSelfWeight);
        t.options.considerLoads = !t.options.activeLoadGroupIds.empty();
    }
}

bool isDrive(const AnalysisTask* t) {
    return t && t->typeKey == "dynamic" && t->dynamicOptions.analysisType == "driven";
}
void describeSettings(QJsonObject& data, const AnalysisTask& task) {
    const auto& o = task.dynamicOptions;
    data["startFromCurrentState"] = o.startFromCurrentState;
    data["baseStaticTaskId"] = o.baseStaticTaskId;
    data["considerSelfWeight"] = task.options.considerSelfWeight;
    QJsonArray groups;
    for (auto id : task.options.activeLoadGroupIds)
        groups.append(id);
    data["activeLoadGroupIds"] = groups;
    data["timeStep"] = o.timeStep;
    data["totalTime"] = o.totalTime;
    data["outputEveryNSteps"] = o.outputEveryNSteps;
    data["massModel"] = o.massModel;
    data["integrator"] = dynamicIntegratorKey(o.integrator);
    data["hhtAlpha"] = o.hhtAlpha;
    data["newmarkGamma"] = o.newmarkGamma;
    data["newmarkBeta"] = o.newmarkBeta;
    data["linearSolver"] = o.linearSolver;
    data["dampingRatio"] = o.dampingRatio;
    data["dampingModel"] = o.dampingModel;
    data["rayleighAlphaM"] = o.rayleighAlphaM;
    data["rayleighBetaK"] = o.rayleighBetaK;
    data["modifiedNewton"] = o.modifiedNewton;
    data["maxNewtonIterations"] = o.maxNewtonIterations;
    data["residualTolerance"] = o.residualTolerance;
    data["autoResidualTolerance"] = o.autoResidualTolerance;
    data["stepTolerance"] = o.stepTolerance;
    data["considerCableFriction"] = o.considerCableFriction;
    data["cableFrictionMu"] = o.cableFrictionMu;
    data["useJointMotors"] = o.useJointMotors;
    dynamic::describeContact(data, o);
}
} // namespace

bool sameSettings(const AnalysisTask& current, const AnalysisTask& revised) {
    const auto& a = current.dynamicOptions;
    const auto& b = revised.dynamicOptions;
    if (a.robotDynamics != b.robotDynamics || current.options.considerLoads != revised.options.considerLoads)
        return false;
    QJsonObject oldSettings, newSettings;
    describeSettings(oldSettings, current);
    describeSettings(newSettings, revised);
    return oldSettings == newSettings &&
           std::equal(a.cableDrives.begin(), a.cableDrives.end(), b.cableDrives.begin(), b.cableDrives.end(),
                      [](const auto& x, const auto& y) {
                          return x.elementId == y.elementId && x.startTime == y.startTime &&
                                 x.duration == y.duration && x.deltaLength == y.deltaLength &&
                                 x.timeDeltaTable == y.timeDeltaTable;
                      });
}

QString configure(const QJsonObject& p, const model::GuiModel& m, const AnalysisTaskState& state, AnalysisTask& t,
                  bool editing) {
    try {
        const auto error = dynamic::checkFields(p, editing ? editSchema() : dynamic::creationSchema());
        if (!error.isEmpty())
            return error;
        if (editing && !isDrive(&t)) {
            if (t.typeKey != "dynamic" || (!p.contains("profileContacts") && !p.contains("pulleys")))
                return QStringLiteral("请指定驱动动力任务，其他动力任务只能更新轮廓接触和滑轮索。");
            for (const auto& key : p.keys())
                if (key != "taskId" && key != "profileContacts" && key != "pulleys" && key != "rigidBodyContact")
                    return QStringLiteral("非驱动任务此处仅支持 profileContacts、pulleys、rigidBodyContact。");
            return dynamic::configureContact(p, m, t);
        }
        for (auto key : {"groundMotions", "velocityImpacts", "impactLoad", "cableRuptures", "ruptureStressMPa"})
            require(!p.contains(key), "驱动分析不能包含其他分析类型的激励。");
        if (!editing) {
            if (p.contains("jointDrives") || p.contains("inheritDriveTaskId") || p.contains("motors")) {
                AnalysisTaskState source;
                if (p.contains("inheritDriveTaskId")) {
                    auto* ref = lookup(state, p["inheritDriveTaskId"].toInt());
                    require(isDrive(ref), "inheritDriveTaskId 必须指向已有的驱动动力任务。");
                    auto& prior = source.tasks.emplaceBack();
                    prior.typeKey = "dynamic";
                    prior.dynamicOptions = ref->dynamicOptions;
                }
                t = makeJointDriveTask(t.id, t.name, m, source.tasks.empty() ? state : source);
                // Use the same inertia/contact defaults as the dialog. Only the
                // requested commands are active, including in legacy projects.
                t.dynamicOptions.robotDynamics["jointDrives"] = QJsonArray{};
                if (!source.tasks.empty()) {
                    t.dynamicOptions.considerGroundContact =
                        source.tasks.front().dynamicOptions.considerGroundContact;
                    t.dynamicOptions.maxAutomaticContactSubsteps =
                        source.tasks.front().dynamicOptions.maxAutomaticContactSubsteps;
                    t.dynamicOptions.contactStepsPerPeriod =
                        source.tasks.front().dynamicOptions.contactStepsPerPeriod;
                } else if (!p.contains("outputEveryNSteps") && state.tasks.empty())
                    t.dynamicOptions.outputEveryNSteps = defaultDynamicOutputEveryNSteps(p["timeStep"].toDouble());
            } else {
                t.dynamicOptions.analysisType = "driven";
                t.dynamicOptions.outputEveryNSteps = defaultDynamicOutputEveryNSteps(p["timeStep"].toDouble());
                t.dynamicOptions.useJointMotors = false;
            }
        } else {
            require(isDrive(&t), "仅能编辑驱动动力任务。");
            require(p.size() > 1, "请提供需要修改的参数。");
            if (p.contains("name")) {
                t.name = p["name"].toString().trimmed();
                require(!t.name.isEmpty(), "任务名称不能为空。");
            }
        }
        auto& o = t.dynamicOptions;
        numericalOptions(p, o);
        initialState(p, m, state, t);
        if (const auto error = dynamic::inheritGround(p, m, lookup(state, o.baseStaticTaskId), t); !error.isEmpty())
            return error;
        if (const auto contactError = dynamic::configureContact(p, m, t); !contactError.isEmpty())
            return contactError;
        o.useJointMotors = p["useJointMotors"].toBool((!editing && p.contains("jointDrives")) || o.useJointMotors);
        t.options.includeJointMotors = o.useJointMotors;
        if (p.contains("cableDrives"))
            setCables(p["cableDrives"].toArray(), m, o);
        patchAxes(p, m, o, editing);
        physicalSettings(p, m, o);
        if (o.useJointMotors && o.robotDynamics.contains("jointDrives"))
            (void)jointDriveModel(m, o);
        require(editing || !o.cableDrives.empty() || hasActiveDrives(m, o) ||
                    !o.robotDynamics.value("motors").toArray().isEmpty(),
                "请启用至少一条关节驱动或提供索驱动计划。");
    } catch (const std::exception& e) {
        return QString::fromUtf8(e.what());
    }
    return {};
}

QJsonObject counts(const AnalysisTask& t) {
    const auto& o = t.dynamicOptions;
    int enabled = 0, ideal = 0;
    for (auto raw : o.robotDynamics.value("jointDrives").toArray()) {
        const auto spec = raw.toObject();
        if (o.useJointMotors && spec.value("enabled").toBool(true)) {
            ++enabled;
            if (spec["mode"] == "ideal")
                ++ideal;
        }
    }
    QJsonObject data{{"cableDriveCount", int(o.cableDrives.size())},
                     {"useJointMotors", o.useJointMotors},
                     {"profileContactCount", o.robotDynamics.value("profileContacts").toArray().size()},
                     {"pulleyCount", o.robotDynamics.value("pulleys").toArray().size()},
                     {"resultAxisCount", int(t.dynamicResult.motorHistory.size())}};
    if (o.robotDynamics.contains("jointDrives")) {
        data["enabledAxes"] = enabled;
        data["idealAxes"] = ideal;
    }
    return data;
}

namespace {
QJsonArray slice(const QJsonArray& src, int first, int count) {
    QJsonArray part;
    for (int j = first; j < src.size() && j - first < count; j++)
        part.append(src.at(j));
    return part;
}
QJsonArray sample(const Motor& motor, double time) {
    if (motor.mode == "ideal") {
        auto s = idealJointStateAt(motor, time);
        return {time, s.position, s.velocity, 0.};
    }
    const auto& points = motor.points;
    auto hi =
        std::upper_bound(points.begin(), points.end(), time, [](double t, const auto& row) { return t < row[0]; });
    const auto& a = hi == points.begin() ? points.front() : *(hi - 1);
    const auto& b = hi == points.end() ? points.back() : *hi;
    double w = a[0] == b[0] ? 0. : (time - a[0]) / (b[0] - a[0]);
    return {time, std::lerp(a[1], b[1], w), std::lerp(a[2], b[2], w), std::lerp(a[3], b[3], w)};
}
} // namespace

ToolResult read(const QJsonObject& p, const model::GuiModel& m, const AnalysisTask* task) {
    try {
        auto error = dynamic::checkFields(p, readSchema());
        require(error.isEmpty(), error);
        if (p.contains("taskId"))
            require(task && task->typeKey == "dynamic", "请提供有效的动力任务 ID。");
        else
            task = nullptr;
        const int offset = p["offset"].toInt(), limit = p["limit"].toInt(12);
        const int first = p["pointOffset"].toInt(), n = p["pointLimit"].toInt(8);
        const int jointId = p["jointId"].toInt(), elementId = p["elementId"].toInt();
        const auto key = p["axis"].toString();
        const bool sampled = p.contains("atTime");
        const double time = p["atTime"].toDouble();
        require(offset >= 0 && limit >= 1 && limit <= 32 && first >= 0 && n >= 1 && n <= 100, "请检查分页参数。");
        require((!p.contains("jointId") || jointId > 0) &&
                    (!p.contains("elementId") || (elementId > 0 && !jointId && key.isEmpty())),
                "请核对过滤条件，运动副和索分别查询。");
        require(!sampled || (isDrive(task) && time >= 0), "采样指令需要驱动任务编号与非负时刻。");
        QJsonObject data{{"units", "s, m, rad, m/s, rad/s, N, N·m, W"},
                         {"defaultMode", "ideal"},
                         {"pointColumns", QJsonArray{"time", "position", "velocity", "effortOrPower"}},
                         {"pointOffset", first},
                         {"offset", offset},
                         {"limit", limit}};
        DynamicAnalysisOptions o;
        if (task) {
            o = task->dynamicOptions;
            data["taskId"] = task->id;
            data["name"] = task->name;
            data["status"] = task->runtimeStatus;
            data["hasResult"] = task->hasResult;
            data["counts"] = counts(*task);
            describeSettings(data, *task);
            data["analysisType"] = o.analysisType;
            if (isDrive(task)) {
                data["source"] = o.robotDynamics.contains("jointDrives") ? "task" : "legacy";
                importLegacyJointDrives(m, o);
            }
        }
        data["modelGroundEnabled"] = m.groundContactOptions().enabled;
        if (sampled)
            data["atTime"] = time;
        const auto pagePoints = [&](QJsonObject& row, const char* field) {
            auto a = row.value(field).toArray();
            row["pointCount"] = a.size();
            row[field] = slice(a, first, n);
            row["nextPointOffset"] = first < a.size() - n ? QJsonValue(first + n) : QJsonValue(QJsonValue::Null);
        };
        QMap<Axis, QJsonObject> configured;
        for (auto raw : o.robotDynamics.value("jointDrives").toArray()) {
            auto obj = raw.toObject();
            configured.insert(axisKey(obj), obj);
        }
        int count = 0;
        const auto include = [&]() {
            int i = count++;
            return i >= offset && i - offset < limit;
        };
        QJsonArray axes, cables, bodies, motors, tension, profiles, pulleys;
        for (const auto& joint : m.constraints()) {
            if ((task && !isDrive(task)) || elementId || (jointId && jointId != joint.id))
                continue;
            for (const auto& axis : model::jointMotorAxes(joint.type)) {
                if ((!key.isEmpty() && axis != key) || !include())
                    continue;
                auto row = configured.value({joint.id, axis});
                bool present = !row.isEmpty();
                bool active = present && o.useJointMotors && row.value("enabled").toBool(true);
                if (present) {
                    if (sampled && active)
                        row["command"] = sample(model::jointMotorsFromJson({row}, joint.type).front(), time);
                    pagePoints(row, "points");
                    if (row.value("mode") == "ideal") {
                        for (auto field : {"kp", "kd", "speed", "power", "limit", "limitsEnabled", "lowerLimit",
                                           "upperLimit", "limitStiffness", "limitDamping"})
                            row.remove(field);
                    }
                } else {
                    row = {{"jointId", joint.id}, {"axis", axis}, {"mode", "ideal"}, {"enabled", false}};
                }
                QJsonArray nodes;
                for (int id : joint.subnodeIds)
                    nodes.append(id);
                row["name"] = joint.name;
                row["type"] = joint.type;
                row["subnodeIds"] = nodes;
                row["configured"] = present;
                row["active"] = active;
                row["unit"] = axis == "translation" ? "m" : "rad";
                axes.append(row);
            }
        }
        if (!jointId && key.isEmpty()) {
            for (const auto& c : o.cableDrives) {
                if ((elementId && elementId != c.elementId) || !include())
                    continue;
                QJsonObject row{{"elementId", c.elementId}};
                if (c.timeDeltaTable.empty()) {
                    row["startTime"] = c.startTime;
                    row["duration"] = c.duration;
                    row["deltaLength"] = c.deltaLength;
                } else {
                    QJsonArray q;
                    for (auto pair : c.timeDeltaTable)
                        q.append(QJsonArray{pair[0], pair[1]});
                    row["timeDeltaTable"] = q;
                    pagePoints(row, "timeDeltaTable");
                }
                if (sampled)
                    row["commandDeltaLength"] = drivenCableDeltaAt(c, time);
                cables.append(row);
            }
            if (!elementId) {
                for (auto raw : o.robotDynamics.value("motors").toArray()) {
                    if (!include())
                        continue;
                    auto obj = raw.toObject();
                    pagePoints(obj, "points");
                    motors.append(obj);
                }
                for (auto raw : o.robotDynamics.value("bodies").toArray())
                    if (include())
                        bodies.append(raw);
                for (auto raw : o.robotDynamics.value("tensionOnly").toArray())
                    if (include())
                        tension.append(raw);
                for (auto raw : o.robotDynamics.value("profileContacts").toArray()) {
                    if (!include()) continue;
                    auto obj = gt::model::compactContact(raw.toObject());
                    pagePoints(obj, "points");
                    profiles.append(obj);
                }
            }
            for (auto raw : o.robotDynamics.value("pulleys").toArray()) {
                if (elementId && raw.toObject()["elementId"].toInt() != elementId) continue;
                if (include()) pulleys.append(raw);
            }
        }
        require(offset == 0 || offset < count, "分页偏移超出范围。");
        require(count || (!jointId && !elementId && key.isEmpty()), "没有匹配的驱动轴或索计划。");
        data["jointDrives"] = axes;
        data["cableDrives"] = cables;
        data["motors"] = motors;
        data["bodies"] = bodies;
        data["tensionOnly"] = tension;
        data["profileContacts"] = profiles;
        data["pulleys"] = pulleys;
        data["total"] = count;
        data["nextOffset"] = offset < count - limit ? QJsonValue(offset + limit) : QJsonValue(QJsonValue::Null);
        return {true,
                task ? "已读取驱动设置。command 是插值指令，实际响应请读 post.read_drive_results。"
                     : "已列出模型可用关节轴。传 taskId 可读取任务设置。",
                data};
    } catch (const std::exception& e) {
        return toolError(QString::fromUtf8(e.what()), "invalid_parameters", true);
    }
}
} // namespace gt::ai::drives
