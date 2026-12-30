#pragma once

#include "analysis/MechanismPlane.h"
#include "model/FaceSelection.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace gt::model::detail {

// Picked faces are stored in the reference world's SI coordinates. Changing
// that reference moves the *metric* data too, even below mesh file precision.
// Never regenerate it from the micron-rounded display mesh.
struct SolvedContactPose {
    using V = gt::math::Vector3;
    using Array = QJsonArray;
    using Object = QJsonObject;

    gt::math::Matrix3 rotation;
    V translation;

    V point(const V& p) const { return rotation*p + translation; }
    static Array xyz(const V& p) { return {p.x(), p.y(), p.z()}; }
    static V vector(const Array& p) { return {p.at(0).toDouble(), p.at(1).toDouble(), p.at(2).toDouble()}; }

    // A partial or non-rigid edit must not legitimize a changed primitive.
    bool matches(const std::vector<QVector3D>& before, const std::vector<QVector3D>& after) const {
        for (size_t i=0; i<before.size(); ++i) {
            const auto& a = before[i];
            const auto& b = after[i];
            const V predicted = point({a.x(),a.y(),a.z()});
            if ((predicted - V(b.x(),b.y(),b.z())).norm() > 1.e-6 * std::max({1.f,a.length(),b.length()}))
                return false;
        }
        return true;
    }

    Array movedTriangles(const Array& vertices) const {
        Array result;
        for (const auto& v : vertices) result.append(xyz(point(vector(v.toArray()))));
        return result;
    }

    // Named patches store triangle *indices* instead of world coordinates.
    Object surface(Object data, bool named = false) const {
        if (!named && data.contains("triangles"))
            data["triangles"] = movedTriangles(data.value("triangles").toArray());
        if (data.contains("center"))
            data["center"] = xyz(point(vector(data.value("center").toArray())));
        const auto kind = data.value("kind").toString();
        const auto range = data.value("range").toArray();
        if (kind == "cylinder" && !named) {
            const V axis = rotation * vector(data.value("axis").toArray());
            data["axis"] = xyz(axis);
            const double offset = axis.dot(translation);
            data["range"] = Array{range.at(0).toDouble()+offset, range.at(1).toDouble()+offset};
        } else if (kind == "extrusion" || (named && kind == "cylinder")) {
            const auto [u,v,w] = analysis::mechanismAxes(data.value("plane"));
            const V axis = rotation.col(w);
            const auto path = data.value("points").toArray();
            const auto section = [&](const Array& xy, double depth) -> V {
                return point(xy.at(0).toDouble()*V::Unit(u) + xy.at(1).toDouble()*V::Unit(v) + depth*V::Unit(w));
            };
            if (std::hypot(axis[u],axis[v]) > 1.e-6) {
                // A tilted section no longer has an axis-aligned plane. Use
                // the same finite patch, tessellating unpicked legacy rails.
                if (named) return {};
                auto triangles = data.value("triangles").toArray();
                if (triangles.isEmpty()) {
                    const double lo = range.at(0).toDouble(), hi = range.at(1).toDouble();
                    const bool reverse = data.value("side").toInt(1)*V::Unit(u).cross(V::Unit(v))[w] > 0.;
                    for (int i=1; i<path.size(); ++i) {
                        auto a = path.at(i-1).toArray(), b = path.at(i).toArray();
                        if (reverse) std::swap(a,b);
                        for (const auto& p : {section(a,lo),section(b,lo),section(b,hi),
                                              section(a,lo),section(b,hi),section(a,hi)})
                            triangles.append(xyz(p));
                    }
                }
                return {{"kind","mesh"},{"triangles",triangles}};
            }
            if (kind == "cylinder") return data;
            Array points;
            for (const auto& xy : path) {
                const V p = section(xy.toArray(),0.);
                points.append(Array{p[u],p[v]});
            }
            data["points"] = points;
            if (axis[w] < 0.) data["side"] = -data.value("side").toInt(1);
            if (!named) {
                const double lo = range.at(0).toDouble(), hi = range.at(1).toDouble();
                data["range"] = Array{translation[w]+(axis[w]<0. ? -hi : lo),
                                      translation[w]+(axis[w]<0. ? -lo : hi)};
            }
        }
        return data;
    }

    void apply(GeneralizedNode& body, const QString& oldKey, Array& contacts) const {
        const auto newKey = faceGeometryKey(body);
        for (int i=0; i<contacts.size(); ++i) {
            auto row = contacts.at(i).toObject();
            const bool master = row.value("masterBody").toInt() == body.id;
            if (!master && row.value("slaveBody").toInt() != body.id) continue;
            const auto side = master ? "master" : "slave";
            if (row.contains("pick")) {
                auto pick = row.value("pick").toObject();
                const auto meshKey = master ? "masterMesh" : "slaveMesh";
                if (pick.value(meshKey) != oldKey) continue; // already stale before this solve
                pick[meshKey] = newKey;
                row["pick"] = pick;
            }
            if (row.contains("facePair")) {
                auto pair = row.value("facePair").toObject();
                pair[side] = movedTriangles(pair.value(side).toArray());
                row["facePair"] = pair;
            } else {
                auto pair = row.value("surfacePair").toObject();
                pair[side] = surface(pair.value(side).toObject());
                row["surfacePair"] = pair;
            }
            contacts[i] = row;
        }
        for (int i=0; i<body.meshParts.size(); ++i) {
            auto part = body.meshParts.at(i).toObject();
            if (part.value("referenceMesh") != oldKey || !part.contains("contactFaces")) continue;
            Array faces;
            for (const auto& item : part.value("contactFaces").toArray()) {
                const auto face = surface(item.toObject(),true);
                if (!face.isEmpty()) faces.append(face);
            }
            part["contactFaces"] = faces;
            part["referenceMesh"] = newKey;
            body.meshParts[i] = part;
        }
    }
};
} // namespace gt::model::detail
