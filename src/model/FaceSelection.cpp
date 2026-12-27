#include "model/FaceSelection.h"
#include "model/ContactFaceGeometry.h"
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
    expect(face["kind"]=="plane","请选取平面，曲面请使用三维面接触。");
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

Obj planarFromFaces(const GuiModel& m,int master,int first,int slave,int second,
                     double stiffness,double mu,bool reverse) {
    const auto* a=m.findGeneralizedNode(master);
    const auto* b=m.findGeneralizedNode(slave);
    expect(a && b && master!=slave,"接触必须位于两个不同的刚体。");
    expect(std::isfinite(stiffness) && stiffness>0. && std::isfinite(mu) && mu>=0.,"请检查法向刚度和摩擦系数。");
    const auto x=contactPlanarFace(*a,first);
    const auto y=contactPlanarFace(*b,second);
    const Obj pair{{"master",triangleVertices(*a,x,reverse)},{"slave",triangleVertices(*b,y,false)}};
    const Obj pick{{"master",first},{"slave",second},{"masterMesh",faceGeometryKey(*a)},
                   {"slaveMesh",faceGeometryKey(*b)},{"reverse",reverse},{"planar",true},
                   {"first",x["triangles"].toArray().first()},{"second",y["triangles"].toArray().first()}};
    return {{"masterBody",master},{"slaveBody",slave},{"pick",pick},
            {"stiffness",stiffness},{"mu",mu},{"facePair",pair}};
}

QString checkFaceReferences(const GuiModel& m,const Obj& options) {
    QHash<int,QString> keys;
    QSet<QString> pairs;
    int i=0;
    for(auto raw:options["surfaceContacts"].toArray()) {
        ++i;
        auto row=raw.toObject();
        if(!row.contains("pick")) continue;
        auto p=row["pick"].toObject();
        for(bool master:{true,false}) {
            const int id=row[master?"masterBody":"slaveBody"].toInt();
            const auto* node=m.findGeneralizedNode(id);
            const int t=p[master?"master":"slave"].toInt(-1);
            if(node && !keys.contains(id)) keys.insert(id,faceGeometryKey(*node));
            if(!node || t<0 || t>=int(node->meshFaces.size()) || keys[id]!=p[master?"masterMesh":"slaveMesh"].toString())
                return QString("接触 %1 的几何已变化，请重新点选工作面。").arg(i);
        }
        const QString first=QString("%1/%2").arg(row["masterBody"].toInt()).arg(p["first"].toInt(-1));
        const QString second=QString("%1/%2").arg(row["slaveBody"].toInt()).arg(p["second"].toInt(-1));
        const auto key=std::min(first,second)+"/"+std::max(first,second);
        if(pairs.contains(key)) return QString("接触 %1 重复选择了同一对面。").arg(i);
        pairs.insert(key);
    }
    return {};
}
}
