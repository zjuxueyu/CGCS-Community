#include "model/ContactPairPick.h"
#include "model/FaceSelection.h"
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
    else if(mode=="planar") choice=ContactPickMode::Planar;
    else if(!mode.isEmpty()) throw std::invalid_argument("pick.mode 必须为 auto、surface 或 planar。");
    else if(pick["surface"].toBool()) choice=ContactPickMode::Surface;
    else if(pick["planar"].toBool()) choice=ContactPickMode::Planar;
    for(const auto name:{"mu","dampingRatio","stiffness"})
        if(request.contains(name) && !request[name].isDouble())
            throw std::invalid_argument("接触刚度、摩擦系数和阻尼比需要数值。");
    for(const bool master:{true,false}) {
        const auto* node=model.findGeneralizedNode(request[master?"masterBody":"slaveBody"].toInt());
        const auto hash=pick[master?"masterMesh":"slaveMesh"];
        if(node && !hash.isUndefined() && hash.toString()!=faceGeometryKey(*node))
            throw std::invalid_argument("工作面已变化，请重新查询面编号。");
    }
    QString error;
    auto row=contactFromPick(model,request["masterBody"].toInt(),pick["master"].toInt(-1),
        request["slaveBody"].toInt(),pick["slave"].toInt(-1),request,&error,choice);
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
    if (mode==ContactPickMode::Keep) {
        if (previous.contains("surfacePair")) mode=ContactPickMode::Surface;
        else if (previous.contains("facePair")) mode=ContactPickMode::Planar;
        else mode=ContactPickMode::Auto;
    }
    const auto keepDefaults = [&](QJsonObject row) {
        if (previous.contains("contactMethod")) row["contactMethod"]=previous.value("contactMethod");
        if (previous.contains("surfacePair") || previous.contains("facePair")) {
            for (const auto key : {"stiffness","mu"})
                if (!previous.contains(key)) row.remove(key);
        }
        return row;
    };
    const auto flat = [&] {
        if (previous["dampingRatio"].toDouble()!=0.)
            throw std::invalid_argument("有阻尼的平面接触请选择三维面接触。");
        return keepDefaults(planarFromFaces(model,firstBody,firstTri,secondBody,secondTri,stiffness,mu,reverse));
    };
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
        return keepDefaults(row);
    } catch (const std::exception& e) {
        return fail(QString::fromUtf8(e.what()));
    }
}
} // namespace gt::model
