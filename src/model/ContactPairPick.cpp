#include "model/ContactPairPick.h"
#include "model/FaceSelection.h"
#include "model/ContactFaceGeometry.h"
#include "analysis/MechanismPlane.h"
#include <QSet>
#include <array>
#include <stdexcept>

namespace gt::model {
namespace {
QJsonObject namedFace(const GeneralizedNode& body, int triangle) {
    for (auto part : body.meshParts) {
        const auto entry = part.toObject();
        for (auto surface : entry["contactFaces"].toArray()) {
            const auto face = surface.toObject();
            if (face["triangles"].toArray().contains(triangle) &&
                entry["referenceMesh"] == faceGeometryKey(body))
                return face;
        }
    }
    return {};
}
}

QJsonArray contactHighlight(const GeneralizedNode& body, int triangle) {
    const auto named = namedFace(body, triangle);
    if (!named.empty()) return named["triangles"].toArray();
    return contactPlanarFace(body, triangle)["triangles"].toArray();
}

QJsonObject contactFromPick(const GuiModel& model, int firstBody, int firstTri,
                            int secondBody, int secondTri, const QJsonObject& previous,
                            QString* error) {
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
    const auto a = namedFace(*bodies[0],firstTri), b = namedFace(*bodies[1],secondTri);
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
    if (!a.empty() || !b.empty())
        return fail(QStringLiteral("请选取匹配的导轨工作面和滚轮外圆面。"));
    try {
        return make(0, previous["plane"].toString("ZY"), true);
    } catch(const std::exception& e) {
        return fail(issue.isEmpty()?QString::fromUtf8(e.what()):issue);
    }
}
} // namespace gt::model
