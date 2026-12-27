#include "model/ContactPairPick.h"
#include "model/FaceSelection.h"
#include "model/ContactFaceGeometry.h"
#include "analysis/MechanismPlane.h"
#include <QSet>
#include <array>
#include <stdexcept>

namespace gt::model {
QJsonObject compactContact(QJsonObject row) {
    if(!row.contains("pick")) return row;
    if(row.contains("surfacePair")) {
        auto pair=row["surfacePair"].toObject();
        for(auto key:{"master","slave"}) {
            auto side=pair[key].toObject();
            side["triangleCount"]=side.take("triangles").toArray().size()/3;
            if(side.contains("points")) side["pointCount"]=side.take("points").toArray().size();
            pair[key]=side;
        }
        row["surfacePair"]=pair;
    } else if(row.contains("facePair")) {
        row.remove("facePair"); // pick.planar reconstructs the two polygons
    }
    return row;
}

QJsonObject resolveContactPick(const GuiModel& model,const QJsonObject& request) {
    if(!request.contains("pick")) return request;
    const auto pick=request["pick"].toObject();
    const QString mode=pick["mode"].toString();
    ContactPickMode choice=ContactPickMode::Keep;
    if(mode=="auto") choice=ContactPickMode::Auto;
    else if(mode=="surface") choice=ContactPickMode::Surface;
    else if(mode=="analytic") choice=ContactPickMode::Analytic;
    else if(mode=="planar") choice=ContactPickMode::Planar;
    else if(!mode.isEmpty()) throw std::invalid_argument("pick.mode 必须为 auto、surface、planar 或 analytic。");
    else if(pick["surface"].toBool()) choice=ContactPickMode::Surface;
    else if(pick.contains("planar")) choice=pick["planar"].toBool()?ContactPickMode::Planar:ContactPickMode::Analytic;
    for(const auto name:{"mu","dampingRatio","stiffness"})
        if(request.contains(name) && !request[name].isDouble())
            throw std::invalid_argument("接触刚度、摩擦系数和阻尼比需要数值。");
    for(const bool master:{true,false}) {
        const auto* node=model.findGeneralizedNode(request[master?"rail":"roller"].toInt());
        const auto hash=pick[master?"masterMesh":"slaveMesh"];
        if(node && !hash.isUndefined() && hash.toString()!=faceGeometryKey(*node))
            throw std::invalid_argument("工作面已变化，请重新查询面编号。");
    }
    QString error;
    auto row=contactFromPick(model,request["rail"].toInt(),pick["master"].toInt(-1),
        request["roller"].toInt(),pick["slave"].toInt(-1),request,&error,choice);
    if(row.isEmpty()) throw std::invalid_argument(error.toStdString());
    if(request.contains("dampingRatio") && !row.contains("dampingRatio") && request["dampingRatio"].toDouble()!=0.)
        throw std::invalid_argument("有阻尼的平面接触请指定 pick.mode 为 surface。");
    return row;
}

QJsonObject contactFromPick(const GuiModel& model, int firstBody, int firstTri,
                            int secondBody, int secondTri, const QJsonObject& previous,
                            QString* error, ContactPickMode mode) {
    if (error) error->clear();
    const auto fail = [error](const QString& why) {
        if (error) *error = why;
        return QJsonObject{};
    };
    const std::array bodies{model.findGeneralizedNode(firstBody),model.findGeneralizedNode(secondBody)};
    const std::array triangles{firstTri,secondTri};
    if (firstBody == secondBody) return fail(QStringLiteral("请在另一个刚体上选择第二个面。"));
    for (int i : {0,1}) {
        if (!bodies[i] || triangles[i]<0 || triangles[i]>=int(bodies[i]->meshFaces.size()))
            return fail(QStringLiteral("请重新选择有效的刚体表面。"));
    }
    const auto stiffness = previous["stiffness"].toDouble(1.e7);
    const auto mu = previous["mu"].toDouble();
    const auto reverse = previous["pick"].toObject()["reverse"].toBool();
    const auto make = [&](int master, const QString& plane, bool flat) {
        const int slave = 1-master;
        auto row = contactFromFaces(model, bodies[master]->id, triangles[master],
                                     bodies[slave]->id, triangles[slave], plane, flat,
                                     stiffness, mu, reverse);
        if (!flat && previous["dampingRatio"].isDouble()) row["dampingRatio"]=previous["dampingRatio"];
        return row;
    };
    if (mode==ContactPickMode::Keep) {
        if (previous.contains("surfacePair")) mode=ContactPickMode::Surface;
        else if (previous.contains("facePair")) mode=ContactPickMode::Planar;
        else if (previous.contains("points")) mode=ContactPickMode::Analytic;
        else mode=ContactPickMode::Auto;
    }
    if (mode!=ContactPickMode::Analytic) {
        const auto flat = [&] { return make(0,previous["plane"].toString("ZY"),true); };
        try {
            if (mode==ContactPickMode::Planar) return flat();
            auto row = surfaceFromFaces(model,firstBody,firstTri,secondBody,secondTri,stiffness,mu,reverse);
            const auto pair = row["surfacePair"].toObject();
            const auto first = pair["master"].toObject()["kind"].toString();
            const auto second = pair["slave"].toObject()["kind"].toString();
            if (mode==ContactPickMode::Auto && first=="plane" && second=="plane" && !previous.contains("dampingRatio")) return flat();
            if ((first=="cylinder" || first=="sphere") && (second=="extrusion" || second=="plane" || second=="mesh"))
                row = surfaceFromFaces(model,secondBody,secondTri,firstBody,firstTri,stiffness,mu,reverse);
            if (previous["dampingRatio"].isDouble()) row["dampingRatio"]=previous["dampingRatio"];
            return row;
        } catch (const std::exception& e) {
            return fail(QString::fromUtf8(e.what()));
        }
    }
    const auto a = namedContactFace(*bodies[0],firstTri), b = namedContactFace(*bodies[1],secondTri);
    const QStringList planes{a["plane"].toString(), b["plane"].toString(),
        previous["plane"].toString(), "ZY", "XY", "XZ"};
    QSet<int> tried;
    QString issue;
    // Opposite orderings of the same two axes give the same section.
    // Prefer the CAD section to avoid resampling a named curved track.
    for (const auto& plane : planes) {
        if (plane.isEmpty()) continue;
        try {
            const auto w = analysis::mechanismAxes(plane)[2];
            if (tried.contains(w)) continue;
            tried.insert(w);
            const auto f = selectedContactFace(*bodies[0],firstTri,plane);
            const auto g = selectedContactFace(*bodies[1],secondTri,plane);
            const bool c1=f["kind"]=="cylinder", c2=g["kind"]=="cylinder";
            if (c1==c2) continue;
            if ((c1?g:f)["points"].toArray().size()<2) continue;
            try {
                return make(c1?1:0,plane,false);
            } catch(const std::exception& e) {
                // Never silently turn an invalid rail / roller pair into two facets.
                return fail(QString::fromUtf8(e.what()));
            }
        } catch (const std::exception& e) {
            issue=QString::fromUtf8(e.what());
        }
    }
    return fail(issue.isEmpty()?QStringLiteral("请选取匹配的导轨工作面和滚轮外圆面。"):issue);
}
} // namespace gt::model
