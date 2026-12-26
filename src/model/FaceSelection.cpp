#include "model/FaceSelection.h"
#include "model/ContactFaceGeometry.h"
#include "analysis/MechanismPlane.h"
#include <QCryptographicHash>
#include <QSet>
#include <cmath>
#include <stdexcept>

namespace gt::model {
namespace {
using Obj=QJsonObject;
using Arr=QJsonArray;
void expect(bool ok,const char* reason) { if(!ok) throw std::invalid_argument(reason); }
Arr triangleVertices(const GeneralizedNode& body,const Obj& face,bool reverse) {
    expect(face["kind"]=="plane","请选取平面，曲面导轨请切换至滚轮接触。");
    Arr out;
    for(auto i:face["triangles"].toArray()) {
        auto f=body.meshFaces.at(i.toInt());
        if(reverse!=face["reversed"].toBool()) std::swap(f[1],f[2]);
        for(int v:f) {
            const auto p=body.meshVertices.at(v);
            out.append(Arr{p.x(),p.y(),p.z()});
        }
    }
    expect(!out.empty(),"选中的面没有有效三角形。");
    return out;
}
}

QString faceGeometryKey(const GeneralizedNode& body) {
    QCryptographicHash hash(QCryptographicHash::Sha256);
    auto bytes=[&](const auto& array) {
        hash.addData(QByteArrayView(reinterpret_cast<const char*>(array.data()),
                                    qsizetype(array.size()*sizeof(array[0]))));
    };
    // ProjectFileService serializes mesh coordinates to micrometres.
    // Fingerprint that representation, not transient GPU float bits.
    std::vector<qint64> xyz;
    xyz.reserve(body.meshVertices.size()*3);
    for(const auto& v:body.meshVertices)
        for(int axis=0;axis<3;++axis) xyz.push_back(std::llround(double(v[axis])/1.e-6));
    bytes(xyz);bytes(body.meshFaces);
    return QString::fromLatin1(hash.result().toHex());
}

Obj selectedContactFace(const GeneralizedNode& body,int triangle,const QString& plane,bool planar) {
    expect(triangle>=0 && triangle<int(body.meshFaces.size()),"选取的面不在当前刚体上。");
    if(!planar) for(const auto& value:body.meshParts) {
        const Obj part=value.toObject();
        for(auto surface:part["contactFaces"].toArray()) {
            const auto f=surface.toObject();
            if(!f["triangles"].toArray().contains(triangle)) continue;
            expect(f["plane"]==plane,"该工作面的截面为 ZY，请切换平面。");
            if(part["referenceMesh"]!=faceGeometryKey(body)) break; // refit from the live mesh
            return f;
        }
    }
    QString why;
    auto f=planar?contactPlanarFace(body,triangle,&why):contactFace(body,triangle,plane,&why);
    if(f.isEmpty()) throw std::invalid_argument(why.isEmpty()?"无法识别此面。":why.toStdString());
    // An end-cap hit resolves to the same cylindrical band as a rim hit.
    // Prefer its exact centre and radius over a fit to rounded vertices.
    if(!planar && f["kind"]=="cylinder" && !f["triangles"].toArray().isEmpty()) {
        const auto band=f["triangles"].toArray().first();
        for(const auto& item:body.meshParts) {
            auto part=item.toObject();
            for(auto raw:part["contactFaces"].toArray()) {
                auto surface=raw.toObject();
                if(surface["kind"]=="cylinder" && surface["plane"]==plane &&
                   surface["triangles"].toArray().contains(band) && part["referenceMesh"]==faceGeometryKey(body))
                    return surface;
            }
        }
    }
    return f;
}

Obj contactFromFaces(const GuiModel& m,int master,int first,int slave,int second,
                     const QString& plane,bool planar,double stiffness,double mu,bool reverse) {
    const auto* a=m.findGeneralizedNode(master);
    const auto* b=m.findGeneralizedNode(slave);
    expect(a && b && master!=slave,"接触必须位于两个不同的刚体。");
    expect(std::isfinite(stiffness) && stiffness>0. && std::isfinite(mu) && mu>=0.,"请检查法向刚度和摩擦系数。");
    const auto axes=analysis::mechanismAxes(plane);
    const auto rail=selectedContactFace(*a,first,plane,planar);
    const auto wheel=selectedContactFace(*b,second,plane,planar);
    const auto center=wheel["center"].toArray();
    const Subnode* site=nullptr;
    double distance=1.e100;
    for(const auto& s:b->subnodes) if(s.active) {
        const double d=center.size()==3 ? (s.preciseLocalCoord-math::Vector3(
            center[0].toDouble(),center[1].toDouble(),center[2].toDouble())).norm():0.;
        if(d<distance) { site=&s;distance=d; }
    }
    expect(site,"从面刚体需要至少一个有效子节点。");
    Obj pick{{"master",first},{"slave",second},{"masterMesh",faceGeometryKey(*a)},
             {"slaveMesh",faceGeometryKey(*b)},{"reverse",reverse},{"planar",planar},
             {"first",rail["triangles"].toArray().first()},{"second",wheel["triangles"].toArray().first()}};
    Obj result{{"rail",master},{"roller",slave},{"rollerSite",site->id},{"pick",pick},
               {"stiffness",stiffness},{"mu",mu},{"plane",plane}};
    if(planar) {
        result["facePair"]=Obj{{"master",triangleVertices(*a,rail,reverse)},
                               {"slave",triangleVertices(*b,wheel,false)}};
    } else {
        const auto pts=rail["points"].toArray();
        expect(pts.size()>=2,"主面需为沿截面法向拉伸的工作面，请检查平面或点选槽内侧壁。");
        expect(center.size()==3 && wheel["radius"].toDouble()>0.,"请点选滚轮外圆柱面，检查截面是否垂直于滚轮轴。");
        const int w=axes[2];
        auto span=[w](const GeneralizedNode& body,const Obj& face) {
            double lo=1.e100,hi=-lo;
            for(auto id:face["triangles"].toArray()) for(int v:body.meshFaces.at(id.toInt())) {
                double x=body.meshVertices.at(v)[w];
                lo=std::min(lo,x);hi=std::max(hi,x);
            }
            return std::pair(lo,hi);
        };
        const auto [lo,hi]=span(*a,rail);
        const auto [l,h]=span(*b,wheel);
        expect(std::min(hi,h)>=std::max(lo,l)-1.e-6,"两面在轮轴方向没有重叠，请检查前后侧。");
        result["points"]=pts;result["radius"]=wheel["radius"];
        result["side"]=rail["side"].toInt(1)*(reverse?-1:1);
        if(distance>1.e-7) result["center"]=center;
    }
    return result;
}

QString checkFaceReferences(const GuiModel& m,const Obj& options) {
    QHash<int,QString> keys;
    QSet<QString> pairs;
    int i=0;
    for(auto raw:options["profileContacts"].toArray()) {
        ++i;
        auto row=raw.toObject();
        if(!row.contains("pick")) continue;
        auto p=row["pick"].toObject();
        for(bool master:{true,false}) {
            const int id=row[master?"rail":"roller"].toInt();
            const auto* node=m.findGeneralizedNode(id);
            const int t=p[master?"master":"slave"].toInt(-1);
            if(node && !keys.contains(id)) keys.insert(id,faceGeometryKey(*node));
            if(!node || t<0 || t>=int(node->meshFaces.size()) || keys[id]!=p[master?"masterMesh":"slaveMesh"].toString())
                return QString("接触 %1 的几何已变化，请重新点选工作面。").arg(i);
        }
        const QString key=QString("%1/%2/%3/%4").arg(row["rail"].toInt()).arg(p["first"].toInt(-1))
            .arg(row["roller"].toInt()).arg(p["second"].toInt(-1));
        if(pairs.contains(key)) return QString("接触 %1 重复选择了同一对面。").arg(i);
        pairs.insert(key);
    }
    return {};
}
}
