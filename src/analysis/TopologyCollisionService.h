#pragma once

#include <array>
#include <memory>
#include <vector>

#include "math/LinearAlgebra.h"
#include "model/GuiModel.h"

namespace gt::analysis {

// Rejects candidate members that pass through a body. Body meshes (or the fallback hull of
// their subnodes) are built once. A member must keep the clearance from every other body and
// may not lie inside a solid one (a closed mesh of its own). Inside its own solids it may run
// only as deep as its anchor on that body lies off the tessellation; open meshes and subnode
// hulls have no inside, so there only the stretch next to that anchor is skipped.
class TopologyCollisionChecker {
public:
    TopologyCollisionChecker(const gt::model::GuiModel& guiModel, double clearance, bool enabled);
    ~TopologyCollisionChecker();
    TopologyCollisionChecker(const TopologyCollisionChecker&) = delete;
    TopologyCollisionChecker& operator=(const TopologyCollisionChecker&) = delete;

    bool blocked(const gt::math::Vector3& pointA,
                 const gt::math::Vector3& pointB,
                 const std::array<int, 2>& ownerNodeIds) const;

    // Straight obstacles such as kept struts: a member passing within radius + clearance of
    // the segment is blocked. Members leaving one of its end points are only tested away
    // from that joint.
    void addSegmentObstacle(const gt::math::Vector3& pointA, const gt::math::Vector3& pointB, double radius);

private:
    struct BodyGeometry;
    struct SegmentObstacle {
        gt::math::Vector3 pointA = gt::math::Vector3::Zero();
        gt::math::Vector3 pointB = gt::math::Vector3::Zero();
        double radius = 0.0;
    };
    std::vector<std::unique_ptr<BodyGeometry>> bodies_;
    std::vector<SegmentObstacle> segments_;
    double clearance_ = 1.0e-8;
    bool enabled_ = true;
};

} // namespace gt::analysis
