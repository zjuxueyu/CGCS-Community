#pragma once

#include <QString>

#include <vector>

#include <Eigen/Core>

#include "math/LinearAlgebra.h"

namespace gt::analysis {

// A point the symmetry must preserve: anchors map to anchors of the same label, and all
// points of one body map into one body.
struct TopologySymmetryPoint {
    int subnodeId = 0;
    int bodyId = 0;
    int label = 0;
    gt::math::Vector3 position = gt::math::Vector3::Zero();
};

// A pair of points (indices into the point list) that every symmetry element must map onto
// a pair with the same label, e.g. the end points of a kept strut.
struct TopologySymmetryEdge {
    int first = 0;
    int second = 0;
    int label = 0;
};

enum class TopologySymmetryMode {
    None,
    Rotation,  // proper rotations about axes
    Mirror,    // reflections (and the rotations they generate)
    All,
};

TopologySymmetryMode topologySymmetryModeFromKey(const QString& key);

struct TopologySymmetryGroup {
    // permutations[e][i] = index of the point that element e maps point i to; element 0 is
    // the identity.
    std::vector<std::vector<int>> permutations;
    // Orthogonal part of each element: x -> centroid + transform * (x - centroid).
    std::vector<Eigen::Matrix3d> transforms;
    gt::math::Vector3 centroid = gt::math::Vector3::Zero();
    int rotationCount = 0;    // non-identity proper elements
    int reflectionCount = 0;  // improper elements
    int maxAxisOrder = 1;     // largest n of a detected C_n axis

    int order() const { return static_cast<int>(permutations.size()); }
    QString description() const;
};

// Positions made exactly symmetric by averaging each point over its images: a self-stress is
// a non-generic property, so near-symmetric input (e.g. float CAD coordinates) must be
// snapped before members related by symmetry can be forced to carry equal forces.
std::vector<gt::math::Vector3> symmetrizedPositions(const std::vector<TopologySymmetryPoint>& points,
                                                    const TopologySymmetryGroup& group);

// Largest point symmetry group (about the centroid) of the given mode; relativeTolerance is a
// fraction of the point cloud radius. Every element also preserves `edges`.
TopologySymmetryGroup detectTopologySymmetry(const std::vector<TopologySymmetryPoint>& points,
                                             TopologySymmetryMode mode,
                                             double relativeTolerance,
                                             const std::vector<TopologySymmetryEdge>& edges = {});

} // namespace gt::analysis
