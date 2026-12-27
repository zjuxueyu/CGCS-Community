#pragma once

#include "model/GuiModel.h"
#include "model/LineElementLength.h"
#include "analysis/PulleyCable.h"
#include "analysis/MechanismPlane.h"
#include <algorithm>
#include <cmath>

namespace gt::rendering::compound {

inline QVector3D leftNormal(const QVector3D& direction, const std::array<int,3>& axes, int side) {
    QVector3D n;
    n[axes[0]]=-float(side)*direction[axes[1]];
    n[axes[1]]= float(side)*direction[axes[0]];
    return n;
}

// Per-vertex finishes apply to disjoint component meshes. A selected object,
// result contours, or an explicit preview can still override their colors.
inline void paint(const model::GeneralizedNode& node, std::vector<QColor>& colors) {
    for(const auto& raw:node.meshParts) {
        auto spec=raw.toObject();
        int begin=spec["first"].toInt(-1), n=spec["count"].toInt();
        if(begin<0 || n<1 || begin>int(colors.size())-n) continue;
        QColor fill(spec["color"].toString());
        if(!fill.isValid()) continue;
        fill.setAlpha(colors[begin].alpha());
        std::fill_n(colors.begin()+begin,n,fill);
    }
}

// The two identical compliant ends have been condensed to one series
// stiffness in the structural residual. Recover their visible compression
// from the same tangent-arc-tangent length, without changing the baseline.
inline void springs(const model::GeneralizedNode& node, const model::GuiModel& m,
                    std::vector<QVector3D>& vertices) {
    if(node.meshParts.isEmpty()) return;
    auto settings=node.meshParts.last().toObject();
    if(settings["key"]!="pulleyRoute") return;
    const auto* e=m.findElement(settings["element"].toInt());
    if(!e || e->subnodeIds.size()!=3 || e->restLength<=0.) return;
    const auto* a=m.findSubnode(e->subnodeIds[0]);
    const auto* c=m.findSubnode(e->subnodeIds[1]);
    const auto* b=m.findSubnode(e->subnodeIds[2]);
    if(!a || !b || !c) return;
    const auto spec=model::linePulleySettings(m,*e);
    if(m.modelContactOptions().contains("pulleys") && spec.isEmpty()) return;
    const int side=spec.value("side").toInt(spec.isEmpty()?settings.value("side").toInt(1):1);
    std::array<int,3> axes;
    double length;
    try {
        axes=analysis::mechanismAxes(spec.isEmpty()?settings.value("plane"):spec.value("plane"));
        const auto vec=[&](const QVector3D& p) {
            return std::array<double,3>{p[axes[0]],p[axes[1]],p[axes[2]]};
        };
        length=analysis::pulleyCableLength(vec(a->localCoord),vec(c->localCoord),vec(b->localCoord),
                                            spec.value("radius").toDouble(settings["radius"].toDouble()),side);
    } catch(const std::invalid_argument&) { return; }
    const double initial=settings["springLength"].toDouble();
    const double current=settings.value("springFreeLength").toDouble(.055)-.5*std::max(0.,length-e->restLength);
    if(initial<=0. || current<=0. || std::abs(current-initial)<1.e-8) return;
    const float offset=float(settings.value("springSeatOffset").toDouble(.004));
    const QVector3D u=(b->localCoord-a->localCoord).normalized();
    const QVector3D down=-leftNormal(u,axes,side);
    for(const auto& raw:node.meshParts) {
        auto part=raw.toObject();
        auto key=part["key"].toString();
        const bool spring=key=="springL" || key=="springR";
        if(!spring && key!="screwL" && key!="screwR") continue;
        const int first=part["first"].toInt(-1),n=part["count"].toInt();
        if(first<0 || n<=0 || first>int(vertices.size())-n) continue;
        bool left=key.endsWith("L");
        const auto axis=(down+(left?-u:u)).normalized();
        const auto start=(left?a:b)->localCoord+offset*axis;
        for(int i=first;i<first+n;++i) {
            const double w=spring?QVector3D::dotProduct(vertices[i]-start,axis)/initial:1.;
            vertices[i]+=float((current-initial)*w)*axis;
        }
    }
}

// The original A-C-B route may have two straight tails, D-A and B-E.
// The tangent and wrap always use the same *middle* three attachment sites.
template<class Locate>
std::vector<QVector3D> route(const model::Element& e, const Locate& locate, const QJsonObject& spec) {
    const bool tails=e.subnodeIds.size()==5;
    if((e.subnodeIds.size()!=3 && !tails) || !model::isCableRole(e.role)) return {};
    const double radius=spec.value("radius").toDouble();
    if(radius<=0.) return {};
    const int i=tails?1:0;
    QVector3D a,c,b,d,end;
    if(!locate(e.subnodeIds[i],&a) || !locate(e.subnodeIds[i+1],&c) || !locate(e.subnodeIds[i+2],&b)) return {};
    if(tails && (!locate(e.subnodeIds.front(),&d) || !locate(e.subnodeIds.back(),&end))) return {};
    std::array<int,3> axes;
    try {
        axes=analysis::mechanismAxes(spec.value("plane"));
    } catch(const std::invalid_argument&) { return {}; }
    const int side=spec.value("side").toInt(1);
    if((side!=1 && side!=-1) || std::abs((c-a)[axes[2]])>1.e-6 || std::abs((b-c)[axes[2]])>1.e-6) return {};
    // Use A -> C as the angular reference. The signed turn then agrees
    // with the energy expression even when C projects beyond either end.
    const QVector3D x=(c-a).normalized(),y=leftNormal(x,axes,side);
    const double da=(c-a).length(), db=(b-c).length();
    if(!(da>radius && db>radius)) return {};
    const double turn=std::atan2(-double(QVector3D::dotProduct(b-c,y)),
                                  double(QVector3D::dotProduct(b-c,x)));
    const double from=-std::asin(radius/da),to=turn+std::asin(radius/db);
    if(!(to>from)) return {};
    std::vector<QVector3D> points;
    points.reserve(tails?37:35);
    if(tails) points.push_back(d);
    points.push_back(a);
    for(int j=0;j<=32;++j) {
        double t=std::lerp(from,to,double(j)/32.);
        points.push_back(c+float(radius*std::sin(t))*x+float(radius*std::cos(t))*y);
    }
    points.push_back(b);
    if(tails) points.push_back(end);
    return points;
}

template<class Locate>
std::vector<QVector3D> route(const model::Element& e, const Locate& locate) {
    return route(e,locate,model::elementPulleyDefaults(e));
}

template<class Locate>
std::vector<QVector3D> route(const model::GuiModel& m, const model::Element& e, const Locate& locate) {
    return route(e,locate,model::linePulleySettings(m,e));
}

// Map each drawn chord [j-1,j] to its zero-based topological segment.
// Split the wrap at its midpoint for picking and segment highlights.
inline size_t routeSegment(const model::Element& e,size_t j,size_t pointCount) {
    const bool tails=e.subnodeIds.size()==5;
    if(tails && j==1) return 0;
    if(tails && j==pointCount-1) return 3;
    return (tails?1:0)+(j>pointCount/2?1:0);
}
} // namespace gt::rendering::compound
