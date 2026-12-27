#pragma once
#include "model/GuiModel.h"
#include <cmath>
#include <stdexcept>

namespace gt::test {
using V=QVector3D;
using P=gt::math::Vector3;
using Arr=QJsonArray;
using Obj=QJsonObject;
using namespace gt::model;
// Geometry in m. Each part has its own vertex range so that its appearance
// can be adjusted without affecting the rest of the rigid assembly.
struct Mesh {
    std::vector<V> vertices;
    std::vector<std::array<int,3>> faces;
    Arr parts;
    void part(int first,QString name,QString color) {
        parts.append(Obj{{"key",QString("piece-%1").arg(parts.size())},{"name",name},{"color",color},
                         {"first",first},{"count",int(vertices.size())-first}});
    }
    void quad(int a,int b,int c,int d) {
        faces.push_back({a,b,c});faces.push_back({a,c,d});
    }
    void box(QString name,QString color,double x,double y,double z,double sx,double sy,double sz) {
        const int f=int(vertices.size());
        for(int h:{-1,1}) for(int j=0;j<4;++j)
            vertices.emplace_back(x+(j==1||j==2?.5:-.5)*sx,y+(j>1?.5:-.5)*sy,z+.5*sz*h);
        quad(f+3,f+2,f+1,f);quad(f+4,f+5,f+6,f+7);
        for(int i=0;i<4;++i) {
            const int a=f+i,b=f+(i+1)%4;
            quad(a,b,b+4,a+4);
        }
        part(f,name,color);
    }
    void shaft(QString name,QString color,double x,double y,double bottom,double top,double r,double bore=0.) {
        constexpr int n=40;
        int f=int(vertices.size());
        for(double radius:{r,bore}) for(double z:{bottom,top}) {
            if(radius==0.) {vertices.emplace_back(x,y,z);continue;}
            for(int i=0;i<n;++i) {
                const double a=6.283185307179586*i/n;
                vertices.emplace_back(x+radius*std::cos(a),y+radius*std::sin(a),z);
            }
        }
        for(int i=0;i<n;++i) {
            int a=f+i,b=f+(i+1)%n;
            quad(a,b,b+n,a+n);
            if(bore>0.) {
                quad(b+2*n,a+2*n,a+3*n,b+3*n);
                quad(a+2*n,b+2*n,b,a);
                quad(a+n,b+n,b+3*n,a+3*n);
            } else {
                faces.push_back({b,a,f+2*n});faces.push_back({a+n,b+n,f+2*n+1});
            }
        }
        part(f,name,color);
    }
    int body(GuiModel& m,QString label,double mass,const std::vector<P>& points) {
        std::vector<Subnode> refs;
        for(const auto& p:points) {
            Subnode s;
            s.name=QString("P%1").arg(int(refs.size())+1);
            s.active=true;s.preciseLocalCoord=p;s.localCoord=V(p.x(),p.y(),p.z());
            refs.push_back(s);
        }
        const int id=m.addMeshSolidNode(label,"Solid body",vertices,faces,refs,mass);
        if (id<=0) throw std::invalid_argument("mesh body");
        auto* node=m.findGeneralizedNodeMutable(id);
        node->meshParts=parts;
        node->appearance.color=QColor("#95A7B7");
        node->appearance.metalness=.64;node->appearance.roughness=.31;
        node->collision.shape=CollisionProxy::Shape::Disabled;
        return id;
    }
};

} // namespace gt::test
