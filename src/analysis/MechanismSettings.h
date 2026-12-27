#pragma once

#include "analysis/DrivenContact.h"
#include "analysis/PulleyCable.h"
#include "analysis/MechanismPlane.h"
#include "model/GuiModel.h"
#include <QJsonArray>
#include <QJsonObject>
#include <QSet>
#include <algorithm>

namespace gt::analysis {

// Validate SI task data at both JSON entry points, before replacing a task or
// invalidating its results. The solver additionally checks the live DOF table.
inline QString validateMechanismSettings(const QJsonObject& settings, const model::GuiModel* model,
                                         bool cableFriction) {
    QSet<int> seen;
    for (const auto key:{"surfaceContacts","pulleys"}) {
        if (!settings.contains(key)) continue;
        if (!settings[key].isArray()) return QStringLiteral("%1 需要数组。").arg(key);
        const bool surface=QString::fromLatin1(key)=="surfaceContacts";
        int index=0;
        for (const auto& entry:settings[key].toArray()) {
            const auto prefix=QStringLiteral("%1[%2] ").arg(key).arg(index++);
            const auto spec=entry.toObject();
            try {
                // Use the same geometry and SI validation as the solver and
                // model editor. Only the body/element lookups depend on a model.
                validateDrivenContactOptions({{key,QJsonArray{spec}}});
                if (surface) {
                    if (model) for (const auto role:{"masterBody","slaveBody"}) {
                        const int id=spec[role].toInt();
                        const auto* body=model->findGeneralizedNode(id);
                        if (!body || body->subnodes.size()<3)
                            return prefix+QStringLiteral("刚体 #%1 需要三个不共线的有效子节点。").arg(id);
                    }
                    continue;
                }
                const int id=spec["elementId"].toInt();
                if (seen.contains(id)) return prefix+"elementId 应为不重复的索单元 ID。";
                seen.insert(id);
                if (!model) continue;
                const auto* cable=model->findElement(id);
                if (!cable || !model::isLineElement(*cable) || !model::isCableRole(cable->role) ||
                    (cable->subnodeIds.size()!=3 && cable->subnodeIds.size()!=5))
                    return prefix+"需要一根 A–C–B 或 D–A–C–B–E 连续索，C 为轮心。";
                if (cableFriction && cable->frictionEnabled)
                    return prefix+"有限半径滑轮索不能同时启用分段滑移摩擦。";
                const auto axes=mechanismAxes(spec.value("plane"));
                std::array<std::array<double,3>,3> xyz;
                for (int i=0;i<3;++i) {
                    const auto* node=model->findSubnode(cable->subnodeIds[i+(cable->subnodeIds.size()==5)]);
                    if (!node) return prefix+"找不到滑轮索子节点。";
                    const auto& v=node->preciseLocalCoord;
                    xyz[i]={v[axes[0]],v[axes[1]],v[axes[2]]};
                }
                (void)pulleyCableLength(xyz[0],xyz[1],xyz[2],spec["radius"].toDouble(),spec["side"].toInt(1));
            } catch (const std::exception& e) {
                return prefix+QString::fromUtf8(e.what());
            }
        }
    }
    return {};
}
} // namespace gt::analysis
