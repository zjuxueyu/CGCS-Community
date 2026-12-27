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
    for (auto it=spec.begin();it!=spec.end();++it) {
        if ((it.key()!="profileContacts" && it.key()!="pulleys") || !it.value().isArray())
            return fail(QStringLiteral("模型接触未知字段或格式错误 %1。").arg(it.key()));
    }
    try {
        auto rows=spec.value("profileContacts").toArray();
        for (int i=0;i<rows.size();++i) {
            auto c=rows.at(i).toObject();
            auto* a=m.findGeneralizedNode(c.value("roller").toInt());
            auto* b=m.findGeneralizedNode(c.value("rail").toInt());
            const auto bad=[&](const QString& reason) {
                return fail(QStringLiteral("接触 %1 · %2").arg(i+1).arg(reason));
            };
            if (!a || !b || a==b) return bad(QStringLiteral("需要两个不同的刚体。"));
            for (auto* body : {a,b}) {
                if (std::count_if(body->subnodes.begin(),body->subnodes.end(),
                                  [](const auto& s){return s.active;})<3)
                    return bad(QStringLiteral("刚体 #%1 至少需要三个有效子节点。").arg(body->id));
            }
            if (c.contains("rollerSite") && !std::any_of(a->subnodes.begin(),a->subnodes.end(),[&](const auto& site){
                    return site.active && site.id==c.value("rollerSite").toInt();
                })) return bad(QStringLiteral("滚心或从面参考点未启用或不属于该刚体。"));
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
