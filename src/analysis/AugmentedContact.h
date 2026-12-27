#pragma once
#include "analysis/PlanePairContact.h"
#include <Eigen/Geometry>
#include <QJsonArray>
#include <QJsonObject>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace gt::analysis {

inline constexpr double augmentedGapTolerance=1.e-6; // metres, projected normal gap

inline bool usesAugmentedContact(const QJsonObject& row) {
    const auto method=row.value("contactMethod");
    if(method.isUndefined() || method=="penalty") return false;
    if(method=="augmented_lagrangian") return true;
    throw std::invalid_argument("contactMethod must be penalty or augmented_lagrangian.");
}

// The planar penalty operator integrates clipped triangles. For unilateral
// multipliers use the spatial witness representation of the same picked faces.
inline QJsonObject asSpatialContact(const QJsonObject& row,bool unified=false) {
    if((!usesAugmentedContact(row) && !unified) || !row.contains("facePair")) return row;
    if(row.contains("surfacePair")) throw std::invalid_argument("Ambiguous surface pair.");
    auto out=row;
    const auto faces=out.take("facePair").toObject();
    // The old clipped-area law used only the master's winding. Spatial
    // witnesses test both normals, so orient every slave triangle toward
    // the master. Face also removes the same storage roundoff as before.
    const plane_contact::Face master(faces["master"].toArray(),Eigen::Vector3d::Zero());
    const plane_contact::Face slave(faces["slave"].toArray(),Eigen::Vector3d::Zero());
    auto mesh=[](const plane_contact::Face& face,bool flip) {
        QJsonArray vertices;
        for(const auto& tri:face.triangles) {
            for(int i=0;i<3;++i) {
                const auto& p=tri[flip && i>0 ? 3-i : i];
                vertices.append(QJsonArray{p.x(),p.y(),p.z()});
            }
        }
        return QJsonObject{{"kind","plane"},{"triangles",vertices}};
    };
    QJsonObject pair{{"master",mesh(master,false)},
                     {"slave",mesh(slave,master.normal.dot(slave.normal)>0.)}};
    out.insert("surfacePair",pair);
    return out;
}

// Both anchors use the initial material coordinates of their respective
// bodies. Multipliers are normal forces before the quadrature weight.
struct AugmentedPoint {
    Eigen::Vector3d a,b;
    double lambda;
};
using AugmentedPoints=std::vector<AugmentedPoint>;
inline AugmentedPoints readAugmentedPoints(const QJsonObject& row) {
    AugmentedPoints points;
    for(const auto& raw:row.value("_al").toArray()) {
        const auto s=raw.toArray();
        if(s.size()!=7 || !(s[6].toDouble()>0.)) continue;
        points.push_back({{s[0].toDouble(),s[1].toDouble(),s[2].toDouble()},
                          {s[3].toDouble(),s[4].toDouble(),s[5].toDouble()},s[6].toDouble()});
    }
    return points;
}
inline QJsonArray writeAugmentedPoints(const AugmentedPoints& points) {
    QJsonArray result;
    for(const auto& pt:points)
        result.append(QJsonArray{pt.a.x(),pt.a.y(),pt.a.z(),pt.b.x(),pt.b.y(),pt.b.z(),pt.lambda});
    return result;
}
inline double matchAugmentedPoint(const AugmentedPoints& points,std::vector<bool>& used,
                                  const Eigen::Vector3d& a,const Eigen::Vector3d& b,double maxDistance) {
    double best=maxDistance*maxDistance;
    size_t index=points.size();
    for(size_t i=0;i<points.size();++i) {
        if(used[i]) continue;
        const double d=(points[i].a-a).squaredNorm()+(points[i].b-b).squaredNorm();
        if(d<best) { index=i; best=d; }
    }
    if(index==points.size()) return 0.;
    used[index]=true;
    return points[index].lambda;
}

} // namespace gt::analysis
