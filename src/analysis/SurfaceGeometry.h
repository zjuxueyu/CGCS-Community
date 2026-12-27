#pragma once

#include "analysis/RigidContactGeometry.h"

#include <QJsonObject>
#include <memory>
#include <vector>

namespace gt::analysis::surface3d {
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;

// Master initial world frame. a belongs to the moving slave, b to the
// master. n points out of the master, so n.dot(a - b) < 0 is compression.
struct Hit {
    V a, b, n;
    double gap, weight;
};

class Geometry {
public:
    explicit Geometry(const QJsonObject& pair);
    std::vector<Hit> contacts(const M& R, const V& t, double margin = 0.) const;
    // Earliest contact along linear translation + shortest-arc rigid rotation.
    // 1 also denotes no event or a pair already touching at the start.
    double impactFraction(const M& r0, const V& t0, const M& r1, const V& t1) const;
private:
    struct Data;
    std::shared_ptr<const Data> data_;
};

double rigidImpactFraction(const RigidContactShape& a, const RigidContactPose& a0, const RigidContactPose& a1,
                           const RigidContactShape& b, const RigidContactPose& b0, const RigidContactPose& b1);
} // namespace gt::analysis::surface3d
