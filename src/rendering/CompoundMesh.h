#pragma once

#include "model/GuiModel.h"
#include "analysis/PulleyCable.h"
#include <algorithm>
#include <cmath>

namespace gt::rendering::compound {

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
    auto vec=[](const QVector3D& p){return std::array<double,3>{p.x(),p.y(),p.z()};};
    double length;
    try {
        length=analysis::pulleyCableLength(vec(a->localCoord),vec(c->localCoord),vec(b->localCoord),
                                            settings["radius"].toDouble());
    } catch(const std::invalid_argument&) { return; }
    const double initial=settings["springLength"].toDouble();
    const double current=.055-.5*std::max(0.,length-e->restLength);
    if(initial<=0. || current<=0. || std::abs(current-initial)<1.e-8) return;
    const QVector3D u=(b->localCoord-a->localCoord).normalized();
    const QVector3D down(u.y(),-u.x(),0.f);
    for(const auto& raw:node.meshParts) {
        auto part=raw.toObject();
        auto key=part["key"].toString();
        const bool spring=key=="springL" || key=="springR";
        if(!spring && key!="screwL" && key!="screwR") continue;
        const int first=part["first"].toInt(-1),n=part["count"].toInt();
        if(first<0 || n<=0 || first>int(vertices.size())-n) continue;
        bool left=key.endsWith("L");
        const auto axis=(down+(left?-u:u)).normalized();
        const auto start=(left?a:b)->localCoord+.004f*axis;
        for(int i=first;i<first+n;++i) {
            const double w=spring?QVector3D::dotProduct(vertices[i]-start,axis)/initial:1.;
            vertices[i]+=float((current-initial)*w)*axis;
        }
    }
}

// Render the physical route on the driven mechanism. Centerline edge IDs
// and the three solver sites stay unchanged for selection and connectivity.
template<class Locate>
std::vector<QVector3D> route(const model::Element& e, const Locate& locate) {
    if(e.subnodeIds.size()!=3 || !model::isCableRole(e.role)) return {};
    const double radius=e.sectionParameters["pulleyRadius"].toDouble();
    if(radius<=0.) return {};
    QVector3D a,c,b;
    if(!locate(e.subnodeIds[0],&a) || !locate(e.subnodeIds[1],&c) || !locate(e.subnodeIds[2],&b)) return {};
    const QVector3D x=(b-a).normalized(),y(-x.y(),x.x(),0.f);
    auto proj=[](QVector3D p,QVector3D axis){return double(QVector3D::dotProduct(p,axis));};
    const double left=proj(c-a,x),right=proj(b-c,x),height=proj(c-a,y);
    if(height<=0. || left<=radius || right<=radius || std::abs(x.z())>1.e-5) return {};
    auto angle=[&](double l){return std::atan2(height,l)+std::asin(radius/std::hypot(height,l));};
    const double from=-angle(left),to=angle(right);
    std::vector<QVector3D> points{a};
    for(int j=0;j<=32;++j) {
        double t=std::lerp(from,to,double(j)/32.);
        points.push_back(c+float(radius*std::sin(t))*x+float(radius*std::cos(t))*y);
    }
    points.push_back(b);
    return points;
}
} // namespace gt::rendering::compound
