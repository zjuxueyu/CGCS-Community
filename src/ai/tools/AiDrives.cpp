#include "AiDrives.h"
#include "AiDriveChannels.h"
#include "AiDynamicAnalysis.h"
#include "analysis/IdealJointDrive.h"
#include "analysis/ModelContactOptions.h"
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
      "jointDrives":{"type":"array","description":"先用 analysis.read_drives 查询轴。新轴默认理想位置控制。更新按 jointId、axis 合并，改变指令物理量时须重给 points。","items":{
        "type":"object","required":["jointId","axis"],"properties":{
          "jointId":{"type":"integer","description":"运动副约束 ID"},
          "axis":{"type":"string","enum":["rotation","translation","x","y","z"]},
          "controlMode":{"type":"string","enum":["position","velocity","effort","power"],"description":"位置、速度、力矩或推力、功率。后两种须启用 motorLimitsEnabled。"},
          "motorLimitsEnabled":{"type":"boolean","description":"新轴、首次启用的空白轴及用 controlMode 和 points 接管被动阻尼轴时默认 false，直接施加理想位置或速度。true 使用有输出上限的电机。已有曲线局部修改保留原开关。"},
          "idealVelocity":{"type":"boolean","description":"兼容字段。true 表示理想速度，按时间积分为相对位置。"},
          "mode":{"type":"string","enum":["ideal","position","velocity","effort","power"],"description":"旧接口，ideal 表示理想驱动，其余表示开启电机限制的对应控制。与新字段同时给出时必须一致。"},
          "angleUnit":{"type":"string","enum":["rad","deg"],"description":"默认 rad。仅转换角度、角速度及其上下限，增益始终按弧度"},
          "enabled":{"type":"boolean","description":"同时提供 controlMode 和 points 时默认激活。false 取消曲线并恢复原有被动阻尼，true 可重新激活保存的曲线。"},
          "points":{"type":"array","description":"[时间s,目标] 或 [时间s,位置,速度,力矩/推力前馈或功率]。理想位置从 [0,0] 起，分段线性插值。理想速度仅给速度，位置由积分得到。理想模式下四列中的非目标值须为零。平移用 m 或 m/s。",
                    "items":{"type":"array","items":{"type":"number"}}},
          "kp":{"type":"number"},"kd":{"type":"number"},
          "limit":{"type":"number","description":"电机力矩 N·m 或推力 N 上限，正值"},
          "power":{"type":"number","description":"功率上限 W，0 不限"},
          "speed":{"type":"number","description":"速度上限，0 不限"},
          "limitsEnabled":{"type":"boolean","description":"电机的弹性行程限位开关，需 motorLimitsEnabled=true。"},
          "lowerLimit":{"type":"number"},"upperLimit":{"type":"number"},
          "limitStiffness":{"type":"number"},"limitDamping":{"type":"number"}
        }}},
      "includeDynamics":{"type":"boolean","description":"driven 默认 true，须设 totalTime 和 timeStep。false 为逐步静力，按 driveStepCount 求解。"},
      "driveStepCount":{"type":"integer","minimum":1,"maximum":10000000,"description":"逐步静力步数，默认 100。动力时保存供切换使用。"},
      "curveAbscissa":{"type":"string","enum":["seconds","step"],"description":"本次输入曲线的横坐标，默认秒。逐步静力可用 step，0 到 driveStepCount。读回始终用秒。"},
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
      "linearSolver":{"type":"string","enum":["auto","lu","damped_lm"]},
      "maxNewtonIterations":{"type":"integer"},"modifiedNewton":{"type":"boolean"},"autoResidualTolerance":{"type":"boolean"},
      "residualTolerance":{"type":"number"},"stepTolerance":{"type":"number"},
      "newmarkGamma":{"type":"number"},"newmarkBeta":{"type":"number"},
      "rayleighAlphaM":{"type":"number"},"rayleighBetaK":{"type":"number"}
    })JSON");
    for (auto it = more.begin(); it != more.end(); ++it)
        fields.insert(it.key(), it.value());
    channels::extend(fields);
    // Static drives take a step count. Dynamic requests still require both time fields.
    schema["required"] = QJsonArray{"analysisType"};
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
       "channelOffset":{"type":"integer"},"channelLimit":{"type":"integer","description":"气室、支座、对应驱动分别分页，默认 12，最大 32"},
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

// The editor separates the commanded quantity from the motor switch.
// Projects use mode=ideal plus idealVelocity for prescribed motion.
QString axisControl(const QJsonObject& spec) {
    const auto mode = spec.value("mode").toString("ideal");
    if (mode != "ideal") return mode;
    return spec.value("idealVelocity").toBool() ? "velocity" : "position";
}

bool zeroSpeedServo(const QJsonObject& spec) {
    if (spec.value("mode") != "velocity" || !spec.value("enabled").toBool(true)) return false;
    const auto points = spec.value("points").toArray();
    return !points.isEmpty() && std::all_of(points.begin(), points.end(), [](const auto& point) {
        const auto row = point.toArray();
        return row.size() == 4 && row.at(2) == 0. && row.at(3) == 0.;
    });
}

bool passiveDamper(const QJsonObject& spec) {
    return zeroSpeedServo(spec) && !spec.value("showZeroSpeed").toBool();
}

bool unusedServo(const QJsonObject& spec) {
    if (spec.value("enabled").toBool(true) || (spec.value("mode") != "position" && spec.value("mode") != "velocity"))
        return false;
    const auto points = spec.value("points").toArray();
    return !points.isEmpty() && std::all_of(points.begin(), points.end(), [](const auto& point) {
        const auto row = point.toArray();
        return row.size() == 4 && row.at(1) == 0. && row.at(2) == 0. && row.at(3) == 0.;
    });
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
        const auto unit = patch.value("angleUnit").toString("rad");
        require(unit == "deg" || unit == "rad", tag + "角度单位只支持 deg 或 rad。");
        const double factor = unit == "deg" ? degrees : 1.;
        const auto stored = slot < 0 ? QJsonObject{} : axes.at(slot).toObject();
        const bool standby = passiveDamper(stored);
        const bool newCommand = patch.contains("points") && (patch.contains("controlMode") || patch.contains("idealVelocity"));
        const bool activate = patch.value("enabled").toBool(newCommand);
        // The solver sees only the top-level motor. A passive axis can
        // hold a second, dormant curve that the editor reopens on demand.
        const bool editCurve = standby && (activate || newCommand ||
                                           (patch.contains("enabled") && patch.contains("points")));
        const bool reopen = editCurve && stored.value("inactiveCurve").isObject();
        const auto old = reopen ? stored.value("inactiveCurve").toObject() : stored;
        require(!reopen || old.value("axis") == key, tag + "未激活曲线的轴不匹配。");
        const bool firstUse = (editCurve && !reopen) ||
                              (activate && !standby && !stored.contains("passiveMotor") && unusedServo(stored));
        const bool oldLimited = old.value("mode").toString("ideal") != "ideal";
        const auto oldControl = axisControl(old);
        const auto legacy = patch.value("mode").toString();
        const bool legacyMode = patch.contains("mode");
        const bool speedAlias = patch.value("idealVelocity").toBool();
        const bool limited = patch.value("motorLimitsEnabled").toBool(
            legacyMode ? legacy != "ideal" : oldLimited && !speedAlias && !firstUse && !(standby && newCommand));
        auto control = oldControl;
        if (legacyMode && legacy != "ideal") control = legacy;
        else if (legacyMode && oldLimited) control = "position";
        if (speedAlias) control = "velocity";
        else if (patch.contains("idealVelocity") && !limited) control = "position";
        control = patch.value("controlMode").toString(control);
        require(control == "position" || control == "velocity" || control == "effort" || control == "power",
                tag + "未知的关节控制方式。");
        require(limited || control == "position" || control == "velocity",
                tag + "力、力矩和功率控制须开启 motorLimitsEnabled。");
        const bool prescribedSpeed = !limited && control == "velocity";
        const auto mode = limited ? control : QStringLiteral("ideal");
        require(!legacyMode || legacy == mode, tag + "mode 与 controlMode 或 motorLimitsEnabled 冲突。");
        require(!patch.contains("idealVelocity") || speedAlias == prescribedSpeed,
                tag + "idealVelocity 与控制方式或电机开关冲突。");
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
        if (slot >= 0 && oldLimited == limited)
            spec = old;
        if (oldLimited && limited && oldControl != control) {
            // The previous controller can have a zero gain that was unused.
            // Match the editor's initial gain unless the patch supplies one.
            if (control == "position" && spec.value("kp").toDouble() == 0.) spec["kp"] = defaults.kp;
            if (control == "velocity" && spec.value("kd").toDouble() == 0.) spec["kd"] = defaults.kd;
        }
        spec["mode"] = mode;
        spec["idealVelocity"] = prescribedSpeed;
        spec["enabled"] = patch.value("enabled").toBool(newCommand || slot < 0 || old.value("enabled").toBool(true));
        for (auto name : {"kp", "kd", "limit", "power", "speed", "limitsEnabled", "lowerLimit", "upperLimit",
                          "limitStiffness", "limitDamping"}) {
            if (!patch.contains(name))
                continue;
            require(limited, tag + "理想驱动不使用电机参数。请先开启 motorLimitsEnabled。");
            spec[name] = patch[name];
        }
        for (auto name : {"lowerLimit", "upperLimit", "speed"})
            if (patch.contains(name))
                spec[name] = patch[name].toDouble() * factor;
        if (!limited && (slot < 0 || oldLimited)) {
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
                    const int col = control == "velocity" ? 2 : control == "position" ? 1 : 3;
                    QJsonArray expanded{row.at(0), 0., 0., 0.};
                    expanded[col] = row.at(1);
                    row = expanded;
                }
                row[1] = row.at(1).toDouble() * factor;
                row[2] = row.at(2).toDouble() * factor;
                require(limited || (row.at(prescribedSpeed ? 1 : 2).toDouble() == 0. && row.at(3).toDouble() == 0.),
                        tag + (prescribedSpeed ? "理想速度只指定时间和速度。" : "理想位置只指定时间和位置。"));
                rows.append(row);
            }
            spec["points"] = rows;
        } else if (slot >= 0 && oldControl != control) {
            throw std::invalid_argument((tag + "切换指令物理量时请重新提供 points。").toStdString());
        } else if (slot >= 0 && oldLimited != limited) {
            // A motor switch alone keeps the primary target in its original
            // units. A servo's auxiliary target and feed-forward do not apply
            // to a prescribed displacement or speed.
            QJsonArray rows;
            for (const auto& point : old["points"].toArray()) {
                const auto row = point.toArray();
                require(row.size() == 4, tag + "原时程格式无效，请重新提供 points。");
                rows.append(QJsonArray{row.at(0), control == "position" ? row.at(1).toDouble() : 0.,
                                       control == "velocity" ? row.at(2).toDouble() : 0., 0.});
            }
            spec["points"] = rows;
        } else {
            require(slot >= 0 || !spec["enabled"].toBool(), tag + "新驱动需指定 points，零位保持可填 [[0,0]]。");
        }
        if (firstUse && !limited && !patch.contains("points")) {
            // A damper's timestamp is not a motion knot. Start with the
            // same blank full-duration curve as the drive editor.
            auto rows = standby ? QJsonArray{} : spec.value("points").toArray();
            if (rows.isEmpty() || (!prescribedSpeed && rows.first().toArray().at(0).toDouble() > 0.))
                rows.prepend(QJsonArray{0., 0., 0., 0.});
            if (rows.size() == 1 && rows.first().toArray().at(0).toDouble() == 0.)
                rows.append(QJsonArray{std::max(1.e-9, o.totalTime), 0., 0., 0.});
            spec["points"] = rows;
        }
        QJsonObject normalized;
        try {
            normalized =
                model::jointMotorsToJson(model::jointMotorsFromJson({spec}, joint->type)).first().toObject();
        } catch (const std::exception& ex) {
            throw std::invalid_argument((tag + QString::fromUtf8(ex.what())).toStdString());
        }
        // Save the same two-way fallback as the editor. In particular,
        // disabling a command must not turn off a finger's passive damper.
        if (standby && !editCurve && !normalized.value("enabled").toBool()) {
            // Cancelling an already inactive curve leaves the damper in
            // force. An explicitly disabled replacement stays a draft.
            auto damper = normalized;
            damper["enabled"] = true;
            if (passiveDamper(damper)) normalized = damper;
        }
        if (zeroSpeedServo(normalized) && ((slot >= 0 && !standby) || patch.value("enabled").toBool() || newCommand))
            normalized["showZeroSpeed"] = true;
        if (standby && passiveDamper(normalized)) {
            if (stored.value("inactiveCurve").isObject())
                normalized["inactiveCurve"] = stored.value("inactiveCurve");
        } else if (standby || stored.value("passiveMotor").isObject()) {
            auto backup = standby ? stored : stored.value("passiveMotor").toObject();
            require(backup.value("axis") == key && passiveDamper(backup), tag + "被动阻尼备份无效。");
            backup.remove("jointId");
            backup.remove("inactiveCurve");
            if (normalized.value("enabled").toBool()) {
                normalized["passiveMotor"] = backup;
            } else {
                backup["inactiveCurve"] = normalized;
                normalized = backup;
            }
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
}

int staticSteps(const DynamicAnalysisOptions& o) {
    const bool fromGrid = o.robotDynamics.value("quasiStatic").toBool() && o.timeStep > 0.;
    const auto fallback = fromGrid ? int(std::clamp(std::round(o.totalTime / o.timeStep), 1., 1.e7)) : 100;
    return o.robotDynamics.value("driveStepCount").toInt(fallback);
}

void numericalOptions(const QJsonObject& p, DynamicAnalysisOptions& o, bool editing) {
    auto& cfg = o.robotDynamics;
    const bool wasStatic = cfg.value("quasiStatic").toBool();
    const bool dynamic = p["includeDynamics"].toBool(!wasStatic);
    require(editing || !dynamic || (p.contains("totalTime") && p.contains("timeStep")),
            "动力驱动须指定 totalTime 和 timeStep，单位为秒。");
    const auto count = p["driveStepCount"].toInt(staticSteps(o));
    require(count >= 1 && count <= 10000000, "驱动步数须为 1 至 1000 万。");
    if (p.contains("driveStepCount") || !dynamic) cfg["driveStepCount"] = count;
    o.totalTime = p["totalTime"].toDouble(editing ? o.totalTime : 1.);
    const auto dt = p["timeStep"].toDouble(cfg.value("driveDynamicDt").toDouble(o.timeStep));
    const auto stride = p["outputEveryNSteps"].toInt(cfg.value("driveDynamicStride").toInt(o.outputEveryNSteps));
    require(dt >= 1.e-9 && dt <= 1000. && stride > 0, "动力步长须为 1e-9 至 1000 s，输出间隔须为正。");
    if (dynamic) {
        cfg.remove("quasiStatic");
        cfg.remove("driveDynamicDt");
        cfg.remove("driveDynamicStride");
        o.timeStep = dt;
        o.outputEveryNSteps = stride;
    } else {
        cfg["quasiStatic"] = true;
        cfg["driveDynamicDt"] = dt;
        cfg["driveDynamicStride"] = stride;
        o.timeStep = o.totalTime / count;
        o.outputEveryNSteps = 1;
    }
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
}

QJsonObject inSeconds(QJsonObject p, const DynamicAnalysisOptions& o) {
    if (p.value("curveAbscissa").toString("seconds") == "seconds") return p;
    require(p["curveAbscissa"] == "step" && o.robotDynamics.value("quasiStatic").toBool(),
            "仅逐步静力分析允许以驱动步为横坐标。");
    const int steps = staticSteps(o);
    const auto seconds = [&](const QJsonValue& x) {
        require(x.isDouble() && x.toDouble() >= 0. && x.toDouble() <= steps,
                "驱动步坐标应在 0 至 driveStepCount 之间。");
        return (x.toDouble() / steps) * o.totalTime;
    };
    for (const auto key : {"jointDrives", "cableDrives", "inflationDrives", "supportDrives"}) {
        if (!p.contains(key)) continue;
        auto rows = p.value(key).toArray();
        for (int i = 0; i < rows.size(); ++i) {
            auto row = rows.at(i).toObject();
            for (const auto name : {"startTime", "duration"})
                if (row.contains(name)) row[name] = seconds(row.value(name));
            for (const auto name : {"points", "timeDeltaTable"}) {
                if (!row.contains(name)) continue;
                auto points = row.value(name).toArray();
                for (int j = 0; j < points.size(); ++j) {
                    auto point = points.at(j).toArray();
                    require(!point.isEmpty(), "曲线点不能为空。");
                    point[0] = seconds(point.first());
                    points[j] = point;
                }
                row[name] = points;
            }
            rows[i] = row;
        }
        p[key] = rows;
    }
    return p;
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
    if (isDrive(&task)) {
        data["includeDynamics"] = !o.robotDynamics.value("quasiStatic").toBool();
        data["driveStepCount"] = staticSteps(o);
        data["curveAbscissa"] = "seconds";
        if (o.robotDynamics.value("quasiStatic").toBool()) {
            data["driveDynamicDt"] = o.robotDynamics.value("driveDynamicDt").toDouble(o.timeStep);
            data["driveDynamicStride"] = o.robotDynamics.value("driveDynamicStride").toInt(o.outputEveryNSteps);
        }
    }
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
    data["useJointMotors"] = o.useJointMotors;
    dynamic::describeContact(data, o);
}
} // namespace

bool hasCommands(const model::GuiModel& m, const DynamicAnalysisOptions& o) {
    if (!o.cableDrives.empty() || hasActiveDrives(m, o) || !o.robotDynamics.value("motors").toArray().isEmpty())
        return true;
    for (const auto key : {"supportDrives", "inflationDrives"})
        for (const auto& value : o.robotDynamics.value(key).toArray())
            if (value.toObject().value("enabled").toBool(true)) return true;
    return false;
}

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
            if (t.typeKey != "dynamic" || p.size() <= 1)
                return QStringLiteral("请指定动力任务和至少一个待更新参数。");
            for (const auto& key : p.keys())
                if (key != "taskId" && key != "surfaceContacts" && key != "pulleys" && key != "rigidBodyContact"
                    && key != "considerCableFriction" && key != "cableFrictionMu")
                    return QStringLiteral("非驱动任务此处仅支持面接触、滑轮、刚体碰撞与连续索摩擦。");
            return dynamic::configureContact(p, m, t);
        }
        for (auto key : {"groundMotions", "velocityImpacts", "impactLoad", "cableRuptures", "ruptureStressMPa"})
            require(!p.contains(key), "驱动分析不能包含其他分析类型的激励。");
        if (!editing) {
            if (p.contains("jointDrives") || p.contains("inheritDriveTaskId") || p.contains("motors") ||
                p.contains("inflationDrives") || p.contains("supportDrives")) {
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
                t.dynamicOptions.startFromCurrentState = true;
                t.dynamicOptions.robotDynamics["jointDrives"] = QJsonArray{};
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
        numericalOptions(p, o, editing);
        initialState(p, m, state, t);
        if (const auto error = dynamic::inheritGround(p, m, lookup(state, o.baseStaticTaskId), t); !error.isEmpty())
            return error;
        if (const auto contactError = dynamic::configureContact(p, m, t); !contactError.isEmpty())
            return contactError;
        if (editing && !o.useJointMotors && p.contains("jointDrives") && !o.robotDynamics.contains("jointDrives"))
            o.robotDynamics["jointDrives"] = QJsonArray{};
        const bool addingAxes = !p["jointDrives"].toArray().isEmpty() &&
                                (!editing || o.robotDynamics.value("jointDrives").toArray().isEmpty());
        o.useJointMotors = p["useJointMotors"].toBool(addingAxes || (editing && o.useJointMotors) || p.contains("motors"));
        t.options.includeJointMotors = o.useJointMotors;
        const auto commands = inSeconds(p, o);
        patchAxes(commands, m, o, editing);
        physicalSettings(p, m, o);
        channels::apply(commands, m, o);
        require(!o.robotDynamics.value("quasiStatic").toBool() || o.robotDynamics.value("motors").toArray().isEmpty(),
                "旧式刚体铰电机需要动力效应。逐步静力请使用 jointDrives。");
        if (o.useJointMotors && o.robotDynamics.contains("jointDrives")) {
            (void)jointDriveModel(m, o);
            if (o.robotDynamics.value("quasiStatic").toBool()) {
                for (const auto& value : o.robotDynamics.value("jointDrives").toArray()) {
                    const auto axis = value.toObject();
                    if (!axis.value("enabled").toBool(true)) continue;
                    require(axis["mode"] != "power", "功率控制需要考虑动力效应。");
                    if (axis["mode"] == "velocity")
                        for (const auto& point : axis["points"].toArray())
                            require(point.toArray().at(2).toDouble() == 0., "启用电机限制的非零速度控制需要考虑动力效应。");
                }
            }
        }
        require(editing || hasCommands(m, o), "请至少提供一条关节、索、充气或支座驱动。");
    } catch (const std::exception& e) {
        return QString::fromUtf8(e.what());
    }
    return {};
}

QJsonObject counts(const AnalysisTask& t) {
    const auto& o = t.dynamicOptions;
    int enabled = 0, ideal = 0, curves = 0;
    for (auto raw : o.robotDynamics.value("jointDrives").toArray()) {
        const auto spec = raw.toObject();
        if (o.useJointMotors && spec.value("enabled").toBool(true)) {
            ++enabled;
            if (!passiveDamper(spec)) ++curves;
            if (spec["mode"] == "ideal")
                ++ideal;
        }
    }
    QJsonObject data{{"cableDriveCount", int(o.cableDrives.size())},
                     {"includeDynamics", !o.robotDynamics.value("quasiStatic").toBool()},
                     {"driveStepCount", staticSteps(o)},
                     {"supportDriveCount", o.robotDynamics.value("supportDrives").toArray().size()},
                     {"inflationDriveCount", o.robotDynamics.value("inflationDrives").toArray().size()},
                     {"useJointMotors", o.useJointMotors},
                     {"surfaceContactCount", o.robotDynamics.value("surfaceContacts").toArray().size()},
                     {"pulleyCount", o.robotDynamics.value("pulleys").toArray().size()},
                     {"resultAxisCount", int(t.dynamicResult.motorHistory.size())}};
    if (o.robotDynamics.contains("jointDrives")) {
        data["activeJointCurveCount"] = curves;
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
void sample(QJsonObject& row, const Motor& motor, double time) {
    // Match the editor's companion column. The raw finite-servo command
    // may separately contain an explicit rate target or feed-forward.
    if (motor.mode == "ideal" || motor.mode == "position" || motor.mode == "velocity") {
        const auto motion = motor.mode == "velocity" ? integratedSpeedAt(motor.points, time)
                                                     : idealJointStateAt(motor, time);
        row["referencePosition"] = motion.position;
        row["referenceVelocity"] = motion.velocity;
        if (motor.mode == "ideal") {
            row["command"] = QJsonArray{time, motion.position, motion.velocity, 0.};
            return;
        }
    }
    const auto& points = motor.points;
    auto hi =
        std::upper_bound(points.begin(), points.end(), time, [](double t, const auto& row) { return t < row[0]; });
    const auto& a = hi == points.begin() ? points.front() : *(hi - 1);
    const auto& b = hi == points.end() ? points.back() : *hi;
    double w = a[0] == b[0] ? 0. : (time - a[0]) / (b[0] - a[0]);
    row["command"] = QJsonArray{time, std::lerp(a[1], b[1], w), std::lerp(a[2], b[2], w), std::lerp(a[3], b[3], w)};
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
        QJsonObject data{{"units", "s, m, rad, m/s, rad/s, N, N·m, W, Pa, m³"},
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
        QJsonArray axes, cables, bodies, motors, tension, pairs, pulleys;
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
                        sample(row, model::jointMotorsFromJson({row}, joint.type).front(), time);
                    row["passiveDamping"] = passiveDamper(row);
                    pagePoints(row, "points");
                    if (row.value("mode") == "ideal") {
                        for (auto field : {"kp", "kd", "speed", "power", "limit", "limitsEnabled", "lowerLimit",
                                           "upperLimit", "limitStiffness", "limitDamping"})
                            row.remove(field);
                    }
                } else {
                    row = {{"jointId", joint.id}, {"axis", axis}, {"mode", "ideal"}, {"enabled", false},
                           {"passiveDamping", false}};
                }
                row["controlMode"] = axisControl(row);
                row["motorLimitsEnabled"] = row.value("mode") != "ideal";
                row["idealVelocity"] = row.value("idealVelocity").toBool();
                row["curveActive"] = active && !row.value("passiveDamping").toBool();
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
            for (int i = 0; i < int(o.cableDrives.size()); ++i) {
                const auto& c = o.cableDrives[i];
                if ((elementId && elementId != c.elementId) || !include())
                    continue;
                QJsonObject row{{"elementId", c.elementId}, {"_scheduleIndex", i}};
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
                // Contact rows are always complete. Curve point pagination applies only to commands.
                pairs = surfaces::editableRows(o.robotDynamics.value("surfaceContacts").toArray());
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
        data["surfaceContacts"] = pairs;
        data["pulleys"] = pulleys;
        data["total"] = count;
        data["nextOffset"] = offset < count - limit ? QJsonValue(offset + limit) : QJsonValue(QJsonValue::Null);
        channels::describe(data, m, o, p);
        if (task) {
            const auto effective = resolvedModelContactOptions(m, o.robotDynamics);
            data["effectiveAutomaticRigidContact"] = o.rigidBodyContact || effective.value("rigidBodyContact").toBool();
            data["effectiveSurfaceContactCount"] = effective.value("surfaceContacts").toArray().size();
            data["effectivePulleyCount"] = effective.value("pulleys").toArray().size();
            int active = data["cableCurveCount"].toInt();
            for (const auto key : {"supportDrives", "inflationDrives", "jointDrives"}) {
                const bool joint = key == QStringLiteral("jointDrives");
                if (joint && !o.useJointMotors) continue;
                for (const auto& entry : o.robotDynamics.value(key).toArray()) {
                    const auto row = entry.toObject();
                    if (row.value("enabled").toBool(true) && (!joint || !passiveDamper(row))) ++active;
                }
            }
            data["activeCurveCount"] = active;
        }
        return {true,
                task ? "已读取驱动设置。command 是插值指令，实际响应请读 post.read_drive_results。"
                     : "已列出关节、气室和支座。索编号查 query.model_items。传 taskId 读取任务设置。",
                data};
    } catch (const std::exception& e) {
        return toolError(QString::fromUtf8(e.what()), "invalid_parameters", true);
    }
}
} // namespace gt::ai::drives
