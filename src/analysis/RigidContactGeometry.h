#pragma once

#include "math/LinearAlgebra.h"

#include <array>
#include <vector>

namespace gt::analysis {

using Vec3 = gt::math::Vector3;

// Geometry in the undeformed body frame. Build once and share across trial poses.
// Coplanar triangles are merged so that triangulation seams are never contacts.
struct RigidContactShape {
    struct Face {
        Vec3 normal;
        std::vector<int> vertices; // CCW from outside
    };
    struct Edge {
        int a, b, faceA, faceB;
    };
    std::vector<Vec3> vertices;
    std::vector<Face> faces;
    std::vector<Edge> edges;
    Vec3 boxCenter = Vec3::Zero();
    Vec3 boxHalfExtent = Vec3::Zero();
    Vec3 sphereCenter = Vec3::Zero();
    double sphereRadius = 0.; // positive for a recognized tessellated sphere
    bool convexified = false;
    double radius = 0.;       // about the body reference point
    double minThickness = 0.;
};

struct RigidContactPose {
    Vec3 center = Vec3::Zero();
    Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
};

// World witnesses. Normal points from B toward A. Negative projected gap
// (pointA - pointB).dot(normal) means penetration.
struct SurfaceContact {
    Vec3 pointA, pointB, normal;
};

// Zero-based triangle indices. Nonconvex meshes use a single outer convex hull
// (convexified=true). Flat and degenerate meshes have no solid volume.
bool buildRigidContactShape(const std::vector<Vec3>& vertices,
                            const std::vector<std::array<int, 3>>& faces,
                            RigidContactShape& out);

// Return up to four contacts with signed gap <= margin, or none.
std::vector<SurfaceContact> rigidSurfaceContacts(const RigidContactShape& a, const RigidContactPose& pa,
                                                const RigidContactShape& b, const RigidContactPose& pb,
                                                double margin);
std::vector<SurfaceContact> nodeSurfaceContacts(const Vec3& pointA, const RigidContactShape& b,
                                               const RigidContactPose& pb, double margin);
std::vector<SurfaceContact> groundSurfaceContacts(const RigidContactShape& a, const RigidContactPose& pa,
                                                 double groundZ, double margin);

} // namespace gt::analysis
