#include "model/SurfaceMigration.h"
#include "model/FaceSelection.h"
#include "analysis/DrivenContact.h"
#include "analysis/MechanismPlane.h"
#include <cmath>
#include <stdexcept>

namespace gt::model {
namespace {
using Object = QJsonObject;
using Array = QJsonArray;

// Only the file reader knows the old section-based representation. Prefer the
// actual faces (and their axial limits) if both original meshes still match.
Object pickedSurfaces(const GuiModel& model, int master, int slave, const Object& old) {
    const auto pick=old["pick"].toObject();
    if (pick.isEmpty()) return {};
    const auto usable=[&](int id, const QString& key) {
        const auto* body=model.findGeneralizedNode(id);
        const int triangle=pick[key].toInt(-1);
        const auto signature=pick[key+"Mesh"];
        return body && triangle>=0 && triangle<int(body->meshFaces.size()) &&
               signature.isString() && signature==faceGeometryKey(*body);
    };
    if (!usable(master,"master") || !usable(slave,"slave")) return {};
    try {
        auto row=surfaceFromFaces(model,master,pick["master"].toInt(),slave,pick["slave"].toInt(),
                                  1.,0.,pick["reverse"].toBool());
        const auto pair=row.value("surfacePair").toObject();
        const auto a=pair["master"].toObject(), b=pair["slave"].toObject();
        // Some old pickers accepted a cap as a shortcut to a cylinder.
        // Do not replace that cylinder with the planar cap.
        if (b["kind"]!="cylinder" || (a["kind"]!="extrusion" && a["kind"]!="plane")) return {};
        if (old.contains("radius") && std::abs(b["radius"].toDouble()-old["radius"].toDouble())>1.e-6)
            return {};
        if (old.contains("center")) {
            const auto center=old["center"].toArray();
            const auto picked=b["center"].toArray();
            if (center.size()!=3 || picked.size()!=3) return {};
            for (int i=0;i<3;++i)
                if (!center[i].isDouble() || std::abs(center[i].toDouble()-picked[i].toDouble())>1.e-6)
                    return {};
        }
        if (a["kind"]=="extrusion" && old.contains("points") &&
            (a["points"]!=old["points"] || a["plane"]!=old["plane"] ||
             a["side"].toInt(1)!=old["side"].toInt(1))) return {};
        return {{"pick",row.value("pick")},{"surfacePair",pair}};
    } catch (const std::invalid_argument&) {
        return {}; // detached or damaged patch, try the stored metric geometry
    }
}

// No face references: construct two finite, body-attached surfaces. The file
// specified no axial width. Centre a diameter-wide band on the original site
// to preserve its moment arm, and keep the original total stiffness per pair.
Object detachedSurfaces(const GuiModel& model, int slave, const Object& old) {
    const auto axes=analysis::mechanismAxes(old.value("plane"));
    const int w=axes[2];
    const double r=old["radius"].toDouble();
    if (!(r>0.) || !std::isfinite(r)) throw std::invalid_argument("缺少有效半径。");
    Array center=old["center"].toArray();
    if (!old.contains("center")) {
        const int id=old["rollerSite"].toInt();
        const auto* site=model.findSubnode(id);
        if (!site || !site->active || model.ownerNodeIdForSubnode(id)!=slave)
            throw std::invalid_argument("缺少圆心坐标，或原参考点不属于从面刚体。");
        const auto& v=site->preciseLocalCoord;
        center={v.x(),v.y(),v.z()};
    }
    if (center.size()!=3 || !center[0].isDouble() || !center[1].isDouble() || !center[2].isDouble())
        throw std::invalid_argument("圆心必须包含三个坐标。");
    Array axis{0.,0.,0.};
    axis[w]=1.;
    const double depth=center[w].toDouble();
    const Array range{depth-r,depth+r};
    const Object master{{"kind","extrusion"},{"range",range},{"points",old["points"]},
                        {"side",old.value("side").isUndefined()?1:old["side"].toInt()},
                        {"plane",old["plane"].toString("XY").trimmed().toUpper()}};
    const Object cylinder{{"kind","cylinder"},{"axis",axis},{"range",range},
                          {"center",center},{"radius",r}};
    return {{"surfacePair",Object{{"master",master},{"slave",cylinder}}}};
}

Object upgradePair(const GuiModel& model, const Object& old) {
    const int master=old["rail"].toInt(), slave=old["roller"].toInt();
    if (master==slave || !model.findGeneralizedNode(master) || !model.findGeneralizedNode(slave))
        throw std::invalid_argument("找不到两个不同的接触刚体。");
    Object row;
    if (old.contains("surfacePair") || old.contains("facePair")) {
        if (old.contains("points")) throw std::invalid_argument("同一接触对包含两套几何定义。");
        for (const auto key:{"surfacePair","facePair","pick"})
            if (old.contains(key)) row.insert(key,old[key]);
    } else {
        row=pickedSurfaces(model,master,slave,old);
        if (row.isEmpty()) {
            row=detachedSurfaces(model,slave,old);
            // Retain stale mesh fingerprints: historical frames remain readable,
            // while re-solving a changed assembly still requires re-selection.
            const auto pick=old["pick"].toObject();
            if (pick.contains("masterMesh") && pick.contains("slaveMesh") &&
                !checkFaceReferences(model,{{"surfaceContacts",Array{Object{
                    {"masterBody",master},{"slaveBody",slave},{"pick",pick}}}}}).isEmpty()) {
                auto ref=pick;
                ref.remove("planar");
                ref.remove("mode");
                ref.insert("surface",true);
                row.insert("pick",ref);
            }
        }
    }
    row.insert("masterBody",master);
    row.insert("slaveBody",slave);
    for (const auto key:{"stiffness","mu","dampingRatio"})
        if (old.contains(key)) row.insert(key,old[key]);
    analysis::validateDrivenContactOptions({{"surfaceContacts",Array{row}}});
    return row;
}
} // namespace

bool upgradeSurfaceContacts(const GuiModel& model, QJsonObject& settings, QString* error) {
    if (!settings.contains("profileContacts")) return true;
    const auto source=settings.value("profileContacts");
    if (!source.isArray() || settings.contains("surfaceContacts")) {
        if (error) *error=QStringLiteral("旧接触列表格式错误，或工程同时包含新旧两套接触列表。");
        return false;
    }
    Array rows;
    try {
        for (const auto& entry:source.toArray()) rows.append(upgradePair(model,entry.toObject()));
    } catch (const std::exception& ex) {
        if (error) *error=QStringLiteral("无法转换第 %1 对面接触。%2").arg(rows.size()+1).arg(QString::fromUtf8(ex.what()));
        return false;
    }
    settings.remove("profileContacts");
    settings.insert("surfaceContacts",rows); // an explicit empty array disables inherited pairs
    return true;
}

QJsonArray upgradeContactFaceKinds(QJsonArray parts) {
    for (int i=0;i<parts.size();++i) {
        auto part=parts.at(i).toObject();
        auto faces=part.value("contactFaces").toArray();
        bool changed=false;
        for (int j=0;j<faces.size();++j) {
            auto face=faces.at(j).toObject();
            if (face.value("kind")!="profile") continue;
            face.insert("kind","extrusion");
            faces[j]=face;
            changed=true;
        }
        if (changed) {
            part.insert("contactFaces",faces);
            parts[i]=part;
        }
    }
    return parts;
}
} // namespace gt::model
