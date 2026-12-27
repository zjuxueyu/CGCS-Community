#include "model/ModelContact.h"
#include "model/LineElementLength.h"
#include "analysis/DrivenContact.h"
#include "analysis/MechanismSettings.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gt::model {
bool setModelContactOptions(GuiModel& m, const QJsonObject& options, QString* error, bool preserveStrain) {
    const auto fail=[&](const QString& message) {
        if (error) *error=message;
        return false;
    };
    if (m.modelContactOptions_ == options) return true;
    auto spec=options;
    if (spec.contains("rigidBodyContact") && !spec.take("rigidBodyContact").isBool())
        return fail(QStringLiteral("自动刚体接触开关应为布尔值。"));
    // Dynamic contact policy is model-only. It is kept in SolverTables alongside
    // the model definition, never embedded in per-pair or task contact settings.
    if (spec.contains("unifiedContact") && !spec.take("unifiedContact").isBool())
        return fail(QStringLiteral("unifiedContact 动力统一接触开关应为布尔值。"));
    if (spec.contains("contactRestitution")) {
        const auto value=spec.take("contactRestitution");
        const double e=value.toDouble();
        if (!value.isDouble() || !std::isfinite(e) || e<0. || e>1.)
            return fail(QStringLiteral("contactRestitution 冲击恢复系数必须是 0 到 1 之间的数值。"));
    }
    for (auto it=spec.begin();it!=spec.end();++it) {
        if ((it.key()!="surfaceContacts" && it.key()!="pulleys") || !it.value().isArray())
            return fail(QStringLiteral("模型接触未知字段或格式错误 %1。").arg(it.key()));
    }
    try {
        auto rows=spec.value("surfaceContacts").toArray();
        for (int i=0;i<rows.size();++i) {
            auto c=rows.at(i).toObject();
            auto* a=m.findGeneralizedNode(c.value("slaveBody").toInt());
            auto* b=m.findGeneralizedNode(c.value("masterBody").toInt());
            const auto bad=[&](const QString& reason) {
                return fail(QStringLiteral("接触 %1 · %2").arg(i+1).arg(reason));
            };
            if (!a || !b || a==b) return bad(QStringLiteral("需要两个不同的刚体。"));
            for (auto* body : {a,b}) {
                if (std::count_if(body->subnodes.begin(),body->subnodes.end(),
                                  [](const auto& s){return s.active;})<3)
                    return bad(QStringLiteral("刚体 #%1 至少需要三个有效子节点。").arg(body->id));
            }
            if (c.value("mu").toDouble()>10.) return bad(QStringLiteral("摩擦系数过大。"));
        }
        analysis::validateDrivenContactOptions(spec);
        // Geometry of a saved frame may differ from its unloaded model. Do
        // not resize a preloaded rope during loading or task migration.
        const auto validate=analysis::validateMechanismSettings(
            {{"pulleys",spec.value("pulleys").toArray()}}, &m, false);
        if (!validate.isEmpty()) return fail(validate);
        if (preserveStrain && !retensionForPulleyEdit(m,options,error)) return false;
    } catch(const std::exception& ex) {
        return fail(QString::fromUtf8(ex.what()));
    }
    m.modelContactOptions_=options;
    m.clearSolutionGuess();
    if (preserveStrain) m.syncSelfWeightLoads();
    return true;
}
} // namespace gt::model
