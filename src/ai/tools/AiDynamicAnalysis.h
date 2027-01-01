#pragma once

#include "ai/AiToolRegistry.h"
#include "AiDrives.h"
#include "AiSurfaceContacts.h"
#include "analysis/AnalysisTaskTypes.h"
#include "analysis/MechanismSettings.h"
#include "model/ContactPairPick.h"
#include "model/FaceSelection.h"

#include <QJsonArray>
#include <QSet>
#include <algorithm>
#include <cmath>
#include <set>

namespace gt::ai::dynamic {

inline QJsonObject baseSchema() {
    return surfaces::addSchema(toolSchema(R"JSON({
        "type":"object","required":["analysisType","totalTime","timeStep"],
        "properties":{
            "name":{"type":"string"},
            "analysisType":{"type":"string","enum":["seismic","impact","cable_rupture","driven"]},
            "baseStaticTaskId":{"type":"integer","description":"已完成且收敛的静力任务，与直接起步二选一"},
            "startFromCurrentState":{"type":"boolean","description":"从当前构形直接起步，不能同时指定静力基准。关节驱动默认 true。"},
            "activeLoadGroupIds":{"type":"array","items":{"type":"integer"}},
            "considerSelfWeight":{"type":"boolean","description":"计入自重。模拟自由落体时选 impact，startFromCurrentState 和 considerSelfWeight 均设 true，可省略 impactLoad 和 velocityImpacts。"},
            "totalTime":{"type":"number","description":"动力必填，秒，取步长的整数倍。逐步静力可省略，默认 1 s"},
            "timeStep":{"type":"number","description":"动力必填，秒。静力用 driveStepCount 代替"},
            "outputEveryNSteps":{"type":"integer"},
            "massModel":{"type":"string","enum":["lumped","consistent"]},
            "integrator":{"type":"string","enum":["newmark","hht_alpha"]},
            "hhtAlpha":{"type":"number"},
            "dampingRatio":{"type":"number","description":"小数，如 0.02 表示 2%"},
            "dampingModel":{"type":"string","enum":["rayleigh","stiffness"]},
            "considerGroundContact":{"type":"boolean"},
            "considerCableFriction":{"type":"boolean","description":"连续索经导孔或有限半径滑轮时允许摩擦滑移。独立于物体接触摩擦。"},
            "cableFrictionMu":{"type":"number","minimum":0,"maximum":5,"description":"连续索摩擦系数，须启用 considerCableFriction 才生效。"},
            "pulleys":{"type":"array","description":"有限半径绕索，整组替换。A、轮心 C、B 位于选定的同一平面。","items":{
                "type":"object","required":["elementId","radius"],"additionalProperties":false,"properties":{
                    "elementId":{"type":"integer","description":"A-C-B 或 D-A-C-B-E 连续索 ID，C 为轮心"},
                    "radius":{"type":"number","description":"滑轮半径，m，正值"},
                    "plane":{"type":"string","enum":["XY","XZ","YX","YZ","ZX","ZY"],"description":"有序世界坐标轴，默认 XY。两轴顺序决定侧向。"},
                    "side":{"type":"integer","enum":[1,-1],"description":"按 A 指向 B 的左侧 1（默认）或右侧 -1"}
                }}},
            "rigidBodyContact":{"type":"boolean","description":"自动刚体碰撞。检查各刚体的碰撞外形（默认凸包、包围盒、球体或禁用）。凹槽与有间隙的组件需避免凸包误穿。同对刚体的显式接触优先。"},
            "rigidNodeContact":{"type":"boolean","description":"附加刚体表面对独立结构单节点的接触，杆梁只检测端点，需要 rigidBodyContact=true"},
            "excludeJointContacts":{"type":"boolean","description":"默认排除通过运动副直接相连的刚体对"},
            "contactStiffness":{"type":"number","minimum":1e-6,"maximum":1e15,"description":"刚体之间及刚体与结构节点接触刚度 N/m，须为正。地面和显式接触单元沿用建模参数。"},
            "contactDampingRatio":{"type":"number","minimum":0,"maximum":5,"description":"刚体间及刚体与结构节点接触阻尼比"},
            "frictionMu":{"type":"number","minimum":0,"maximum":10,"description":"动摩擦系数，用于地面、显式排斥接触及刚体碰撞"},
            "contactStickSlip":{"type":"boolean","description":"true 用锚点静动摩擦，false 用正则化库仑摩擦"},
            "staticFrictionMu":{"type":"number","minimum":0,"maximum":10,"description":"锚点模型静摩擦系数，0 沿用动摩擦系数，非零时不小于动摩擦系数"},
            "frictionRegularizationVelocity":{"type":"number","minimum":1e-12,"maximum":1e6,"description":"正则化速度 m/s，须为正"},
            "autoContactTimeStep":{"type":"boolean"},
            "contactStepsPerPeriod":{"type":"integer","minimum":10,"maximum":1000},
            "maxAutomaticContactSubsteps":{"type":"integer","minimum":1,"maximum":100000},
            "groundMotions":{"type":"array","items":{"type":"object","required":["direction","accelTable"],"properties":{
                "name":{"type":"string"},"direction":{"type":"string","enum":["x","y","z"]},"scale":{"type":"number"},
                "accelTable":{"type":"array","description":"[[秒,加速度 m/s²],...]","items":{"type":"array","items":{"type":"number"}}}
            }}},
            "velocityImpacts":{"type":"array","items":{"type":"object","required":["nodeId","speed","direction"],"properties":{
                "nodeId":{"type":"integer","description":"广义节点 ID"},"speed":{"type":"number","description":"m/s"},
                "direction":{"type":"array","items":{"type":"number"}},"applicationTime":{"type":"number"}
            }}},
            "impactLoad":{"type":"object","required":["loadGroupId","duration","shape"],"properties":{
                "loadGroupId":{"type":"integer","description":"节点集中力工况"},"duration":{"type":"number"},
                "shape":{"type":"string","enum":["half_sine","rectangular"]},"amplitude":{"type":"number"},"startTime":{"type":"number"}
            }},
            "cableRuptures":{"type":"array","items":{"type":"object","required":["elementId","ruptureTime"],"properties":{
                "elementId":{"type":"integer"},"ruptureTime":{"type":"number"}
            }}},
            "ruptureStressMPa":{"type":"number","description":"仅用户要求自动应力断索时设置"}
        }
    })JSON"));
}

inline QJsonObject creationSchema() {
    return drives::extendSchema(baseSchema());
}

// The shared registry permits numeric strings and extra fields. Reject either here so a
// misspelled excitation or a quoted number cannot silently become a zero/default value.
inline QString checkFields(const QJsonValue& value, const QJsonObject& schema, const QString& path = {}) {
    if (((schema["type"]=="integer" || schema["type"]=="number") && !value.isDouble()) ||
        (schema["type"]=="boolean" && !value.isBool()) || (schema["type"]=="string" && !value.isString()) ||
        (schema["type"]=="array" && !value.isArray()) || (schema["type"]=="object" && !value.isObject()))
        return QStringLiteral("动力参数 %1 的类型错误。").arg(path);
    if (value.isObject()) {
        const auto fields = schema.value("properties").toObject();
        const auto object = value.toObject();
        for (auto it = object.begin(); it != object.end(); ++it) {
            const QString key = path.isEmpty() ? it.key() : path + "." + it.key();
            if (!fields.contains(it.key())) return QStringLiteral("未知动力参数 %1").arg(key);
            const auto error = checkFields(it.value(), fields.value(it.key()).toObject(), key);
            if (!error.isEmpty()) return error;
        }
    } else if (value.isArray()) {
        const auto items = schema.value("items").toObject();
        for (const auto& entry : value.toArray()) {
            const auto error = checkFields(entry, items, path);
            if (!error.isEmpty()) return error;
        }
    } else if (schema.value("type") == "number" || schema.value("type") == "integer") {
        if (!value.isDouble() || !std::isfinite(value.toDouble())
            || (schema.value("type") == "integer" && value.toInt() != value.toDouble())) {
            return QStringLiteral("%1 需要有效 JSON 数值。").arg(path);
        }
    }
    return {};
}

inline bool usableBase(const analysis::AnalysisTask* task) {
    return task && task->typeKey == "static" && task->runtimeStatus == "completed"
        && task->hasResult && task->result.exitFlag > 0 && task->result.solution.size() > 0;
}

inline QString checkTimeGrid(const analysis::DynamicAnalysisOptions& o) {
    const double count = o.totalTime / o.timeStep;
    if (o.analysisType == "driven" && o.robotDynamics.value("quasiStatic").toBool()) {
        if (!(o.timeStep > 0 && std::isfinite(count) && count >= 1 && count <= 10000000. + 1.e-8)
            || std::abs(count - std::round(count)) > 1.e-8 || o.outputEveryNSteps != 1)
            return QStringLiteral("逐步静力分析须设置 1 至 1000 万个驱动步，每步输出。");
        return {};
    }
    if (!(o.timeStep >= 1.e-9 && o.timeStep <= 1000.0 && count >= 1 && count <= 1000000)
        || std::abs(count - std::round(count)) > 1.e-8) {
        return QStringLiteral("时间单位为秒。AI 单次运行要求总时长为步长的整数倍，1 至 100 万步，步长 1e-9 至 1000 s。");
    }
    if (o.outputEveryNSteps < 1 || std::ceil(std::round(count) / o.outputEveryNSteps) > 20000) {
        return QStringLiteral("输出间隔须为正整数。常规输出超过 2 万步时请增大 outputEveryNSteps 或缩短时长。");
    }
    return {};
}

// The same contact law and time controls apply to all dynamic excitations.
inline QString configureContact(const QJsonObject& p, const model::GuiModel& model, analysis::AnalysisTask& task) {
    auto& o = task.dynamicOptions;
    o.considerCableFriction = p["considerCableFriction"].toBool(o.considerCableFriction);
    o.cableFrictionMu = p["cableFrictionMu"].toDouble(o.cableFrictionMu);
    if (!(o.cableFrictionMu >= 0. && o.cableFrictionMu <= 5.))
        return QStringLiteral("连续索摩擦系数须在 0 到 5 之间。");
    if (o.considerCableFriction) {
        if (!p.value("tensionOnly").toArray(o.robotDynamics.value("tensionOnly").toArray()).isEmpty())
            return QStringLiteral("连续索滑移与单拉索覆盖不能同时使用。");
        if (std::none_of(model.elements().begin(), model.elements().end(), [](const auto& e) {
                return model::isLineElement(e) && model::isCableRole(e.role)
                    && e.analysisType == 1 && e.subnodeIds.size() >= 3;
            }))
            return QStringLiteral("启用连续索摩擦需要至少一根经过 3 个及以上节点的 type1 索。");
    } else if (!p.contains("cableDrives")) {
        // A replacement list is checked separately against the new friction setting.
        QSet<int> driven;
        for (const auto& command : o.cableDrives) {
            if (driven.contains(command.elementId))
                return QStringLiteral("连续索 #%1 有多段驱动。关闭连续索摩擦前请仅保留一段。").arg(command.elementId);
            driven.insert(command.elementId);
        }
    }
    const auto modelSettings=model.modelContactOptions();
    if (p.contains("surfaceContacts") || p.contains("pulleys")) {
        auto next = o.robotDynamics;
        for (const auto key : {"surfaceContacts", "pulleys"}) {
            if (!p.contains(key)) continue;
            if (modelSettings.contains(key))
                return QStringLiteral("模型已有对应定义，请用 model.set_contacts 修改。");
            if (p[key].isArray() && p[key].toArray().isEmpty()) next.remove(key);
            else next[key] = p[key];
        }
        if (p.contains("surfaceContacts")) {
            try {
                const auto pairs=surfaces::resolve(model,p.value("surfaceContacts"),o.robotDynamics.value("surfaceContacts").toArray());
                if(!pairs.isEmpty()) next["surfaceContacts"]=pairs;
            } catch (const std::exception& e) {return QString::fromUtf8(e.what());}
            if(const auto issue=gt::model::checkFaceReferences(model,next); !issue.isEmpty()) return issue;
        }
        if (const auto error = analysis::validateMechanismSettings(next, &model, o.considerCableFriction); !error.isEmpty())
            return error;
        o.robotDynamics = std::move(next);
    }
    o.rigidBodyContact = p["rigidBodyContact"].toBool(o.rigidBodyContact);
    o.rigidNodeContact = p["rigidNodeContact"].toBool(o.rigidNodeContact);
    o.excludeJointContacts = p["excludeJointContacts"].toBool(o.excludeJointContacts);
    o.contactStiffness = p["contactStiffness"].toDouble(o.contactStiffness);
    o.contactDampingRatio = p["contactDampingRatio"].toDouble(o.contactDampingRatio);
    o.contactStickSlip = p["contactStickSlip"].toBool(o.contactStickSlip);
    o.staticFrictionMu = p["staticFrictionMu"].toDouble(o.staticFrictionMu);
    o.considerGroundContact = p["considerGroundContact"].toBool(o.considerGroundContact);
    o.autoContactTimeStep = p["autoContactTimeStep"].toBool(o.autoContactTimeStep);
    o.contactStepsPerPeriod = p["contactStepsPerPeriod"].toInt(o.contactStepsPerPeriod);
    o.maxAutomaticContactSubsteps = p["maxAutomaticContactSubsteps"].toInt(o.maxAutomaticContactSubsteps);
    o.frictionRegularizationVelocity = p["frictionRegularizationVelocity"].toDouble(o.frictionRegularizationVelocity);
    const bool autoRigid=o.rigidBodyContact || modelSettings.value("rigidBodyContact").toBool();
    if (o.rigidNodeContact && !autoRigid) {
        if (p["rigidNodeContact"].toBool())
            return QStringLiteral("刚体对结构节点接触需要同时启用 rigidBodyContact。");
        o.rigidNodeContact = false;
    }
    if (!(o.contactStiffness >= 1.e-6 && o.contactStiffness <= 1.e15 &&
          o.contactDampingRatio >= 0. && o.contactDampingRatio <= 5.))
        return QStringLiteral("刚体接触刚度范围是 1e-6 至 1e15 N/m，接触阻尼比为 0 至 5。");
    if (o.contactStepsPerPeriod < 10 || o.contactStepsPerPeriod > 1000 ||
        o.maxAutomaticContactSubsteps < 1 || o.maxAutomaticContactSubsteps > 100000)
        return QStringLiteral("每个接触周期为 10 到 1000 步，自动子步上限为 1 到 100000。");
    const auto contacts=modelSettings.contains("surfaceContacts") ? modelSettings.value("surfaceContacts")
                                                                 : o.robotDynamics.value("surfaceContacts");
    const bool hasFrictionContact = o.considerGroundContact || autoRigid || !contacts.toArray().isEmpty() ||
        std::any_of(model.elements().begin(), model.elements().end(), [](const auto& e) {
            return gt::model::isContactElement(e) && !gt::model::isAdhesiveContactElement(e);
        });
    const bool changingContacts = p.contains("considerGroundContact") || p.contains("rigidBodyContact")
                               || p.contains("surfaceContacts");
    o.frictionMu = p["frictionMu"].toDouble(!hasFrictionContact && changingContacts ? 0. : o.frictionMu);
    if (!(o.frictionMu >= 0. && o.frictionMu <= 10. && o.staticFrictionMu >= 0. && o.staticFrictionMu <= 10.))
        return QStringLiteral("静、动摩擦系数均应在 0 至 10 之间。");
    if (!(o.frictionRegularizationVelocity >= 1.e-12 && o.frictionRegularizationVelocity <= 1.e6))
        return QStringLiteral("摩擦正则化速度范围是 1e-12 至 1e6 m/s。");
    if (p.contains("frictionMu") && o.frictionMu > 0. && !hasFrictionContact)
        return QStringLiteral("非零摩擦需要地面、排斥接触单元、面接触或刚体碰撞。");
    if (o.staticFrictionMu != 0. && o.staticFrictionMu < o.frictionMu)
        return QStringLiteral("静摩擦系数应为 0（沿用动摩擦系数）或不小于动摩擦系数。");
    task.options.considerGroundContact = o.considerGroundContact;
    task.options.includeRigidContact = o.rigidBodyContact;
    return {};
}

inline void describeContact(QJsonObject& data, const analysis::DynamicAnalysisOptions& o) {
    data["considerCableFriction"] = o.considerCableFriction;
    data["cableFrictionMu"] = o.cableFrictionMu;
    data["rigidBodyContact"] = o.rigidBodyContact;
    data["rigidNodeContact"] = o.rigidNodeContact;
    data["excludeJointContacts"] = o.excludeJointContacts;
    data["contactStiffness"] = o.contactStiffness;
    data["contactDampingRatio"] = o.contactDampingRatio;
    data["contactStickSlip"] = o.contactStickSlip;
    data["staticFrictionMu"] = o.staticFrictionMu;
    data["considerGroundContact"] = o.considerGroundContact;
    data["autoContactTimeStep"] = o.autoContactTimeStep;
    data["contactStepsPerPeriod"] = o.contactStepsPerPeriod;
    data["maxAutomaticContactSubsteps"] = o.maxAutomaticContactSubsteps;
    data["frictionRegularizationVelocity"] = o.frictionRegularizationVelocity;
    data["frictionMu"] = o.frictionMu;
}

// Only expose fields from the shared dynamic contact editor, with the same units and bounds.
inline QJsonObject contactSchema(bool editable) {
    QJsonObject properties{{"taskId", QJsonObject{{"type", "integer"}, {"minimum", 1}}}};
    if (editable) {
        const auto fields = baseSchema().value("properties").toObject();
        QJsonObject options;
        describeContact(options, {});
        for (auto it = options.constBegin(); it != options.constEnd(); ++it)
            properties.insert(it.key(), fields.value(it.key()));
    }
    return {{"type", "object"}, {"required", QJsonArray{"taskId"}}, {"properties", properties},
            {"additionalProperties", false}};
}

inline QString inheritGround(const QJsonObject& p, const model::GuiModel& model, const analysis::AnalysisTask* base,
                             analysis::AnalysisTask& task) {
    if (task.dynamicOptions.startFromCurrentState || !base || base->typeKey != "static" ||
        !base->options.considerGroundContact || !model.groundContactOptions().enabled) return {};
    if (p.contains("considerGroundContact") && !p["considerGroundContact"].toBool())
        return QStringLiteral("起步静力任务依赖地面支承，动力任务须继承地面接触。");
    task.dynamicOptions.considerGroundContact = true;
    return {};
}

inline QString configure(const QJsonObject& p, const model::GuiModel& model,
                         const analysis::AnalysisTask* base, analysis::AnalysisTask& task) {
    const auto fieldError = checkFields(p, baseSchema());
    if (!fieldError.isEmpty()) return fieldError;
    auto& o = task.dynamicOptions;
    o.analysisType = p.value("analysisType").toString().trimmed().toLower();
    o.totalTime = p.value("totalTime").toDouble();
    o.timeStep = p.value("timeStep").toDouble();
    o.outputEveryNSteps = p.value("outputEveryNSteps").toInt(analysis::defaultDynamicOutputEveryNSteps(o.timeStep));
    const auto gridError = checkTimeGrid(o);
    if (!gridError.isEmpty()) return gridError;
    o.startFromCurrentState = p.value("startFromCurrentState").toBool();
    if (o.startFromCurrentState) {
        if (p.contains("baseStaticTaskId")) return QStringLiteral("直接起步和静力起步不能同时指定。");
        task.options.considerSelfWeight = p.value("considerSelfWeight").toBool();
        for (const auto& v : p.value("activeLoadGroupIds").toArray()) {
            if (!model.findLoadGroup(v.toInt())) return QStringLiteral("恒载工况不存在，请核对荷载组。");
            task.options.activeLoadGroupIds.push_back(v.toInt());
        }
        task.options.considerLoads = !task.options.activeLoadGroupIds.empty();
    } else {
        if (!usableBase(base)) return QStringLiteral("需要有效的已收敛静力任务 baseStaticTaskId。仅明确直接起步时才用 startFromCurrentState=true。");
        if (p.contains("activeLoadGroupIds") || p.contains("considerSelfWeight"))
            return QStringLiteral("静力起步自动继承基准荷载，不能另设恒载。");
        o.baseStaticTaskId = base->id;
        task.options.activeLoadGroupIds = base->options.activeLoadGroupIds;
        task.options.considerLoads = base->options.considerLoads;
        task.options.considerSelfWeight = base->options.considerSelfWeight;
    }
    o.massModel = p.value("massModel").toString(o.massModel).trimmed().toLower();
    o.dampingRatio = p.value("dampingRatio").toDouble(o.dampingRatio);
    o.dampingModel = p.value("dampingModel").toString().trimmed().toLower();
    if (o.dampingRatio < 0 || o.dampingRatio > 1) return QStringLiteral("阻尼比应在 0 至 1 之间，例如 2% 填 0.02。");
    if (p.value("integrator").toString().trimmed().toLower() == "hht_alpha") {
        o.integrator = analysis::DynamicIntegrator::HHTAlpha;
        o.hhtAlpha = p.value("hhtAlpha").toDouble(-0.05);
        if (o.hhtAlpha < -1.0/3 || o.hhtAlpha > 0) return QStringLiteral("HHT α 应在 [-1/3,0]。");
    } else if (p.contains("hhtAlpha")) {
        return QStringLiteral("只有 hht_alpha 积分可设置 hhtAlpha。");
    }
    if (const auto error = inheritGround(p, model, base, task); !error.isEmpty()) return error;
    if (const auto error = configureContact(p, model, task); !error.isEmpty())
        return error;

    const auto type = o.analysisType;
    if ((type != "seismic" && p.contains("groundMotions"))
        || (type != "impact" && (p.contains("impactLoad") || p.contains("velocityImpacts")))
        || (type != "cable_rupture" && (p.contains("cableRuptures") || p.contains("ruptureStressMPa")))) {
        return QStringLiteral("激励字段与 analysisType 不匹配，请分开创建任务。");
    }
    const auto eventTimeOk = [&](double t) {
        return t >= 0 && t <= o.totalTime - 0.5 * o.timeStep
            && std::abs(t/o.timeStep - std::round(t/o.timeStep)) < 1.e-8;
    };
    if (type == "seismic") {
        QSet<int> axes;
        for (const auto& entry : p.value("groundMotions").toArray()) {
            const auto m = entry.toObject();
            analysis::DynamicGroundMotion motion;
            motion.direction = QStringLiteral("xyz").indexOf(m.value("direction").toString().trimmed().toLower());
            if (motion.direction < 0 || axes.contains(motion.direction)) return QStringLiteral("每个方向只能指定一条地震记录。");
            axes.insert(motion.direction);
            motion.name = m.value("name").toString(QStringLiteral("AI 时程 %1").arg(axes.size()));
            motion.scale = m.value("scale").toDouble(1);
            double previous = -1;
            bool excited = false;
            for (const auto& v : m.value("accelTable").toArray()) {
                const auto pair = v.toArray();
                if (pair.size() != 2) return QStringLiteral("地震记录每行必须为 [秒, m/s²]。");
                const double t = pair[0].toDouble(), a = pair[1].toDouble();
                if (t < 0 || t <= previous || !std::isfinite(a * motion.scale))
                    return QStringLiteral("地震记录时间须非负、严格递增，加速度须有限。");
                if (t <= o.totalTime && a * motion.scale != 0) excited = true;
                previous = t;
                motion.accelTable.push_back({t, a});
            }
            if (!excited || motion.accelTable.size() < 2)
                return QStringLiteral("需要至少两个地震记录点，分析时域内须有非零激励。");
            o.groundMotions.push_back(std::move(motion));
        }
        if (axes.isEmpty()) return QStringLiteral("地震任务须提供真实的 groundMotions 记录，请勿猜测地震波。");
    } else if (type == "impact") {
        std::set<std::pair<int, double>> targets;
        for (const auto& entry : p.value("velocityImpacts").toArray()) {
            const auto v = entry.toObject();
            analysis::DynamicVelocityImpact hit;
            hit.targetId = v.value("nodeId").toInt();
            hit.speed = v.value("speed").toDouble();
            hit.applicationTime = v.value("applicationTime").toDouble();
            const auto dir = v.value("direction").toArray();
            if (!model.findGeneralizedNode(hit.targetId) || dir.size() != 3 || hit.speed <= 1.e-12
                || !eventTimeOk(hit.applicationTime) || !targets.emplace(hit.targetId, hit.applicationTime).second)
                return QStringLiteral("请核对广义节点、正速度、三维方向及冲击时刻。时刻须对齐步长且早于终点，同一节点同一时刻只设一次。");
            hit.direction = {dir[0].toDouble(), dir[1].toDouble(), dir[2].toDouble()};
            const double norm = std::hypot(hit.direction[0], hit.direction[1], hit.direction[2]);
            if (!std::isfinite(norm) || norm <= 1.e-12) return QStringLiteral("冲击方向不能为零或非有限值。");
            for (auto& component : hit.direction) component /= norm;
            o.velocityImpacts.push_back(hit);
        }
        if (p.contains("impactLoad")) {
            const auto load = p.value("impactLoad").toObject();
            const int group = load.value("loadGroupId").toInt();
            if (!model.findLoadGroup(group) || std::none_of(model.loads().begin(), model.loads().end(),
                    [group](const auto& point) { return point.groupId == group && point.preciseForce.norm() > 0; }))
                return QStringLiteral("冲击荷载工况须有非零节点集中力。");
            analysis::DynamicLoadCase pulse;
            pulse.name = model.findLoadGroup(group)->name;
            pulse.sourceLoadGroupIds.push_back(group);
            pulse.timeFunction = load.value("shape").toString().trimmed().toLower() == "half_sine"
                ? analysis::DynamicLoadTimeFunction::HalfSinePulse : analysis::DynamicLoadTimeFunction::Rectangular;
            pulse.amplitude = load.value("amplitude").toDouble(1);
            pulse.startTime = load.value("startTime").toDouble();
            pulse.duration = load.value("duration").toDouble();
            if (!eventTimeOk(pulse.startTime) || pulse.duration < 2*o.timeStep
                || pulse.startTime + pulse.duration > o.totalTime + 1.e-9*o.timeStep || std::abs(pulse.amplitude) <= 1.e-12)
                return QStringLiteral("脉冲须在时域内，起点对齐步长，持续至少两个步长，幅值非零。");
            o.loadCases.push_back(pulse);
        }
        if (o.loadCases.empty() && o.velocityImpacts.empty() && !(o.startFromCurrentState && task.options.considerSelfWeight))
            return QStringLiteral("请提供速度冲击或荷载脉冲。自由落体可选从当前状态直接起步并开启自重。");
    } else {

        if (p.contains("ruptureStressMPa")) {
            o.autoRuptureByStress = true;
            o.ruptureStressThreshold = p.value("ruptureStressMPa").toDouble() * 1.e6;
            if (!(o.ruptureStressThreshold > 0) || !std::isfinite(o.ruptureStressThreshold))
                return QStringLiteral("自动断索应力阈值必须为正，单位 MPa。");
        }
        QSet<int> seen;
        for (const auto& entry : p.value("cableRuptures").toArray()) {
            const auto item = entry.toObject();
            const int id = item.value("elementId").toInt();
            const auto* e = model.findElement(id);
            if (!e || !model::isLineElement(*e) || !model::isCableRole(e->role) || seen.contains(id))
                return QStringLiteral("单元 %1 不存在、不是索或重复指定。").arg(id);
            seen.insert(id);
            const double t = item.value("ruptureTime").toDouble();
            if (!eventTimeOk(t)) return QStringLiteral("事件起点必须对齐步长且早于终点。");
            o.cableRuptures.push_back({id, t});
        }
        if (seen.isEmpty() && !o.autoRuptureByStress) return QStringLiteral("缺少断索事件或自动断索阈值。");
    }
    return {};
}

inline QJsonObject summary(const analysis::AnalysisTask& task, int subnodeId = 0,
                           int offset = 0, int limit = 0) {
    const auto& o = task.dynamicOptions;
    const auto& history = task.dynamicResult;
    const auto& frames = task.staticResult.steps;
    const bool metadata = history.totalSteps > 0;
    const bool complete = task.hasResult && !frames.empty() && task.runtimeStatus == "completed"
        && (!metadata || (history.completed && history.completedSteps == history.totalSteps));
    QJsonObject data{{"taskId", task.id}, {"analysisType", o.analysisType},
                     {"status", task.runtimeStatus}, {"completed", complete},
                     {"message", task.runtimeMessage}, {"baseStaticTaskId", o.baseStaticTaskId},
                     {"startFromCurrentState", o.startFromCurrentState},
                     {"requestedTimeStep", o.timeStep}, {"requestedDuration", o.totalTime},
                     {"dampingRatio", o.dampingRatio}, {"massModel", o.massModel},
                     {"integrator", analysis::dynamicIntegratorKey(o.integrator)},
                     {"outputEveryNSteps", o.outputEveryNSteps},
                     {"frameCount", int(frames.size())}, {"solverMetadataAvailable", metadata},
                     {"peakScope", "saved_frames_only"}, {"kinematicsAvailable", !history.steps.empty()}};
    describeContact(data, o);
    if (o.analysisType == "driven" || o.robotDynamics.contains("pulleys") || o.robotDynamics.contains("surfaceContacts"))
        data.insert("drives", drives::counts(task));
    if (history.timeStepUsed > 0) {
        data.insert("timeStepUsed", history.timeStepUsed);
        data.insert("recommendedContactTimeStep", history.recommendedContactTimeStep);
        data.insert("contactSubsteps", history.contactSubsteps);
    }
    if (metadata) {
        QJsonArray notes, ruptures;
        for (const auto& warning : history.warnings) notes.append(warning);
        for (const auto& event : history.triggeredRuptures) {
            ruptures.append(QJsonObject{{"elementId",event.elementId},{"timeS",event.ruptureTime}});
        }
        data.insert("warnings", notes);
        data.insert("triggeredRuptures", ruptures);
        data.insert("totalSteps", history.totalSteps);
        data.insert("completedSteps", history.completedSteps);
    }
    if (frames.empty()) return data;
    if (!metadata) data.insert("metadataNote", QStringLiteral("此工程没有保存求解警告及实际断索记录。"));
    data.insert("lastFrameTimeS", frames.back().loadFactor);
    const auto& reference = task.staticResult.referenceModel;
    const auto dof = history.subnodeToDofBase.find(subnodeId);
    const int base = dof == history.subnodeToDofBase.end() ? -1 : dof->second;
    double peakLineForce = -1;
    QJsonObject forceInfo;
    double peak = -1;
    QJsonObject peakInfo;
    QJsonArray samples;
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto& frame = frames[i];
        const auto& coords = frame.formFindingResult.solvedSubnodeCoords;
        const auto sample = [&](int id, const math::Vector3& position) {
            const auto* origin = reference.findSubnode(id);
            if (!origin) return;
            const math::Vector3 u = position - origin->preciseLocalCoord;
            const double norm = u.norm();
            if (!std::isfinite(norm)) return;
            if (norm > peak) {
                peak = norm;
                peakInfo = {{"subnodeId", id}, {"timeS", frame.loadFactor}, {"frame",frame.index},
                            {"magnitudeM", norm}, {"xyzM", QJsonArray{u.x(),u.y(),u.z()}}};
            }
            if (subnodeId <= 0 || int(i) < offset || int(i) - offset >= limit) return;
            QJsonObject row{{"frame", frame.index}, {"timeS", frame.loadFactor},
                            {"displacementM", QJsonArray{u.x(),u.y(),u.z()}}};
            if (base >= 0 && i < history.steps.size()) {
                const auto& step = history.steps[i];
                const auto triple = [base](const auto& v) {
                    return QJsonArray{v(base), v(base+1), v(base+2)};
                };
                if (step.time == frame.loadFactor && base+2 < step.velocity.size()
                    && base+2 < step.acceleration.size()) {
                    row.insert("bodyVelocityMps", triple(step.velocity));
                    row.insert("bodyAccelerationMps2", triple(step.acceleration));
                }
            }
            samples.append(row);
        };
        if (subnodeId > 0) {
            const auto it = coords.find(subnodeId);
            if (it != coords.end()) sample(it->first, it->second);
        } else {
            for (const auto& [id, position] : coords) sample(id, position);
            const auto& result = frame.formFindingResult;
            const auto& ids = result.tables.modelElementIds;
            for (std::size_t k = 0; k < std::min(ids.size(), result.elementForces.size()); ++k) {
                const double force = result.elementForces[k];
                if (!std::isfinite(force) || std::abs(force) <= peakLineForce) continue;
                const auto* element = reference.findElement(ids[k]);
                if (!element || !model::isLineElement(*element)) continue;
                peakLineForce = std::abs(force);
                forceInfo = {{"elementId", ids[k]}, {"timeS", frame.loadFactor},
                             {"frame", frame.index}, {"signedForceN", force}};
            }
        }
    }
    if (!forceInfo.isEmpty()) data.insert("peakAbsLineForce", forceInfo);
    if (!peakInfo.isEmpty()) data.insert("peakDisplacement", peakInfo);
    if (subnodeId > 0) {
        data.insert("subnodeId", subnodeId);
        data.insert("samples", samples);
        if (offset + limit < int(frames.size())) data.insert("nextOffset", offset + limit);
    }
    return data;
}

} // namespace gt::ai::dynamic
