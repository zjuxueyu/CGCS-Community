#pragma once

#include "model/AxialSpring.h"
#include <QQuaternion>
#include <QVector3D>
#include <algorithm>
#include <cmath>
#include <vector>

namespace gt::rendering {

// One geometry for wireframe, picking, shaded views and animation. The two
// endpoints are seat centres in the current frame, never mesh attachments.
struct MemberLine {
    QVector3D a,b;
    float radius;
    size_t segment=0;
};

struct SpringGeometry {
    struct Vertex { QVector3D centre,offset,normal; };
    std::vector<MemberLine> edges;
    std::vector<Vertex> vertices;
    std::vector<unsigned> indices;

    void triangle(unsigned a,unsigned b,unsigned c) {
        indices.insert(indices.end(),{a,b,c});
    }
};

inline SpringGeometry springGeometry(const model::Element& element,const QVector3D& a,
                                     const QVector3D& b,bool solid=false,bool solidPick=false) {
    SpringGeometry out;
    const float length=(b-a).length();
    if(!(length>1.e-9f) || !model::isAxialSpring(element)) return out;
    const auto settings=model::springSettings(element);
    const float diameter=float(settings["coilDiameter"].toDouble(element.restLength*.2));
    const float thickness=float(settings["wireDiameter"].toDouble(element.restLength*.02));
    const float width=float(settings["wireWidth"].toDouble());
    if(!(diameter>0.f && thickness>0.f)) return out;
    constexpr float tau=6.28318530718f;
    const QVector3D axis=(b-a)/length;
    const auto rotation=QQuaternion::rotationTo({0,0,1},axis);
    const auto x=rotation.rotatedVector({1,0,0});
    const auto y=rotation.rotatedVector({0,1,0});
    auto radial=[&](float angle){return x*std::cos(angle)+y*std::sin(angle);};
    auto vertex=[&](const QVector3D& centre,const QVector3D& offset,const QVector3D& normal) {
        const auto index=unsigned(out.vertices.size());
        out.vertices.push_back({centre,offset,normal});
        return index;
    };
    if(settings["mode"]=="damper") {
        auto tube=[&](float from,float to,float radius) {
            const auto start=a+axis*from,end=a+axis*to;
            constexpr int sides=24;
            if(solidPick) {
                out.edges.push_back({start,end,radius});
                return;
            }
            if(!solid) {
                for(int j=0;j<sides;++j) {
                    const auto u=radial(j*tau/sides)*radius,v=radial((j+1)*tau/sides)*radius;
                    out.edges.push_back({start+u,start+v,0});
                    out.edges.push_back({end+u,end+v,0});
                    if(j%6==0) out.edges.push_back({start+u,end+u,0});
                }
                return;
            }
            const auto front=vertex(start,{},-axis),back=vertex(end,{},axis);
            for(int j=0;j<sides;++j) {
                const auto u=radial(j*tau/sides),v=radial((j+1)*tau/sides);
                const auto i=vertex(start,u*radius,u);
                vertex(start,v*radius,v);
                vertex(end,v*radius,v);
                vertex(end,u*radius,u);
                out.triangle(i,i+1,i+2);
                out.triangle(i,i+2,i+3);
                out.triangle(front,vertex(start,v*radius,-axis),vertex(start,u*radius,-axis));
                out.triangle(back,vertex(end,u*radius,axis),vertex(end,v*radius,axis));
            }
        };
        const float housing=std::min(length*.84f,float(settings["freeLength"].toDouble())*.55f);
        tube(0,housing,.5f*diameter);
        tube(housing,length,.17f*diameter);
        return out;
    }
    const bool rectangular=width>0.f;
    const float radialSize=rectangular?width:thickness;
    const float radius=.5f*(diameter-radialSize);
    if(!(radius>0)) return out;
    const float turns=std::clamp(float(settings["turns"].toDouble(6)),.25f,512.f);
    const int steps=int(std::ceil(turns*32.f));
    const float rise=std::max(0.f,length-thickness);
    const float margin=(length-rise)*.5f;
    const int sides=rectangular?4:12;
    const unsigned stride=rectangular?8:12;
    if(solid) {
        out.vertices.reserve((steps+1)*stride+2*(2*sides+1));
        out.indices.reserve(6*sides*(steps+1));
    }
    out.edges.reserve(steps);
    QVector3D previous;
    for(int i=0;i<=steps;++i) {
        const float u=float(i)/steps;
        const auto r=radial(u*tau*turns);
        const auto centre=a+axis*(margin+rise*u)+r*radius;
        if(i) out.edges.push_back({previous,centre,.5f*std::max(radialSize,thickness)});
        previous=centre;
        if(!solid) continue;
        const auto circumferential=QVector3D::crossProduct(axis,r);
        const auto tangent=(circumferential*(radius*tau*turns)+axis*rise).normalized();
        const auto transverse=QVector3D::crossProduct(r,tangent);
        const unsigned ring=unsigned(i)*stride;
        if(rectangular) {
            const auto dr=r*(width*.5f),dz=axis*(thickness*.5f);
            const QVector3D corners[]={dr-dz,dr+dz,-dr+dz,-dr-dz};
            const QVector3D normals[]={r,transverse,-r,-transverse};
            for(int j=0;j<4;++j) {
                vertex(centre,corners[j],normals[j]);
                vertex(centre,corners[(j+1)%4],normals[j]);
            }
        } else {
            for(int j=0;j<sides;++j) {
                const float angle=j*tau/sides;
                const auto normal=r*std::cos(angle)+transverse*std::sin(angle);
                vertex(centre,normal*(thickness*.5f),normal);
            }
        }
        if(i) for(int j=0;j<sides;++j) {
            const unsigned p=ring+(rectangular?2*j:j),q=ring+(rectangular?2*j+1:(j+1)%sides);
            out.triangle(p-stride,p,q);
            out.triangle(p-stride,q,q-stride);
        }
    }
    if(!solid) return out;
    for(int i:{0,steps}) {
        const unsigned ring=unsigned(i)*stride;
        const auto centre=out.vertices[ring].centre;
        const auto normal=QVector3D::crossProduct(out.vertices[ring].normal,
                                                  out.vertices[ring+(rectangular?2:3)].normal);
        const auto n=i?-normal:normal;
        const auto hub=vertex(centre,{},n);
        for(int j=0;j<sides;++j) {
            const auto p=out.vertices[ring+(rectangular?2*j:j)].offset;
            const auto q=out.vertices[ring+(rectangular?2*j+1:(j+1)%sides)].offset;
            out.triangle(hub,vertex(centre,i?q:p,n),vertex(centre,i?p:q,n));
        }
    }
    return out;
}

} // namespace gt::rendering
