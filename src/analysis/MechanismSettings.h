#pragma once

#include "analysis/ProfileContactGeometry.h"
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
    auto numeric = [](const QJsonValue& x) { return x.isDouble() && std::isfinite(x.toDouble()); };
    auto vector = [&](const QJsonValue& x, int size) {
        const auto a=x.toArray();
        return a.size()==size && std::all_of(a.begin(),a.end(),numeric);
    };
    QSet<int> seen;
    for (const auto key:{"profileContacts","pulleys"}) {
        if (!settings.contains(key)) continue;
        if (!settings[key].isArray()) return QStringLiteral("%1 需要数组。").arg(key);
        const bool profile=QString::fromLatin1(key)=="profileContacts";
        const QStringList fields=profile
            ? QStringList{"rail","roller","rollerSite","radius","center","plane","points","side","mu","stiffness","dampingRatio"}
            : QStringList{"elementId","radius","side","plane"};
        int index=0;
        for (const auto& entry:settings[key].toArray()) {
            const auto prefix=QStringLiteral("%1[%2] ").arg(key).arg(index++);
            const auto spec=entry.toObject();
            const bool pair=profile && (spec.contains("surfacePair") || spec.contains("facePair"));
            if (pair) {
                try { validateDrivenContactOptions({{"profileContacts",QJsonArray{spec}}}); }
                catch(const std::exception& e) {return prefix+QString::fromUtf8(e.what());}
            } else for (const auto& name:spec.keys())
                if (!fields.contains(name)) return prefix+QStringLiteral("未知字段 %1。").arg(name);
            const double radius=spec["radius"].toDouble();
            const int side=spec.contains("side") ? spec["side"].toInt() : 1;
            if (!pair && (!(radius>0.) || !std::isfinite(radius) || (side!=1 && side!=-1)))
                return prefix+"radius 必须为正，side 取 1 或 -1。";
            try {
                const auto axes=mechanismAxes(spec.value("plane"));
                if (profile) {
                    const int rail=spec["rail"].toInt(), roller=spec["roller"].toInt();
                    if (rail<=0 || roller<=0 || rail==roller)
                        return prefix+"rail 和 roller 应为不同的刚体 ID。";
                    if (model) for (int id:{rail,roller}) {
                        const auto* body=model->findGeneralizedNode(id);
                        if (!body || body->subnodes.size()<3)
                            return prefix+QStringLiteral("刚体 #%1 需要三个不共线的有效子节点。").arg(id);
                    }
                    if (spec.contains("rollerSite")) {
                        const int site=spec["rollerSite"].toInt();
                        if (site<=0) return prefix+"rollerSite 应为正整数子节点 ID。";
                        if (model) {
                            const auto& sites=model->findGeneralizedNode(roller)->subnodes;
                            if (std::none_of(sites.begin(),sites.end(),[&](const auto& s){ return s.active && s.id==site; }))
                                return prefix+"rollerSite 应为滚子刚体的有效子节点。";
                        }
                    } else if (!spec.contains("center")) return prefix+"需要 rollerSite 或 center 指定滚心。";
                    if (spec.contains("center") && !vector(spec["center"],3))
                        return prefix+"center 应为初始全局坐标 [x,y,z]。";
                    const auto range=[&](const QString& name,double lo,double hi) {
                        return !spec.contains(name) || (numeric(spec[name]) && spec[name].toDouble()>=lo &&
                                                        spec[name].toDouble()<=hi);
                    };
                    if (!range("mu",0.,10.) || !range("dampingRatio",0.,5.) ||
                        !range("stiffness",1.e-6,1.e15))
                        return prefix+"mu 范围 0 至 10，dampingRatio 范围 0 至 5，stiffness 范围 1e-6 至 1e15 N/m。";
                    if (pair) continue;
                    std::vector<Eigen::Vector2d> points;
                    for (const auto& point:spec["points"].toArray()) {
                        if (!vector(point,2)) return prefix+"points 应为按 plane 轴序给出的 [u,v] 数组。";
                        const auto xy=point.toArray();
                        points.emplace_back(xy[0].toDouble(),xy[1].toDouble());
                    }
                    (void)ProfileContactGeometry(points,side);
                } else {
                    const int id=spec["elementId"].toInt();
                    if (id<=0 || seen.contains(id)) return prefix+"elementId 应为不重复的索单元 ID。";
                    seen.insert(id);
                    if (!model) continue;
                    const auto* cable=model->findElement(id);
                    if (!cable || !model::isLineElement(*cable) || !model::isCableRole(cable->role) ||
                        (cable->subnodeIds.size()!=3 && cable->subnodeIds.size()!=5))
                        return prefix+"需要一根 A–C–B 或 D–A–C–B–E 连续索，C 为轮心。";
                    if (cableFriction && cable->frictionEnabled)
                        return prefix+"有限半径滑轮索不能同时启用分段滑移摩擦。";
                    std::array<std::array<double,3>,3> xyz;
                    for (int i=0;i<3;++i) {
                        const auto* node=model->findSubnode(cable->subnodeIds[i+(cable->subnodeIds.size()==5)]);
                        if (!node) return prefix+"找不到滑轮索子节点。";
                        const auto& v=node->preciseLocalCoord;
                        xyz[i]={v[axes[0]],v[axes[1]],v[axes[2]]};
                    }
                    (void)pulleyCableLength(xyz[0],xyz[1],xyz[2],radius,side);
                }
            } catch (const std::invalid_argument& e) {
                return prefix+QString::fromUtf8(e.what());
            }
        }
    }
    return {};
}
} // namespace gt::analysis
