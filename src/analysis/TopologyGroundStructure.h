#pragma once

#include <array>
#include <limits>
#include <unordered_map>
#include <vector>

#include "math/LinearAlgebra.h"
#include "model/GuiModel.h"

namespace gt::analysis {

// Small-motion model of rigid bodies joined by straight two-node members, used by topology
// finding to evaluate equilibrium and prestress stability without rebuilding solver models.
//
// Every body has 3 translation dofs; bodies with more than one subnode also have 3 rotation
// dofs w = radius * theta, so all generalized coordinates are lengths. For a member k with
// length L_k(q): a_k = dL_k/dq is its equilibrium column and H_k = d2L_k/dq2 its geometric
// stiffness per unit force (both evaluated at the reference geometry).
class TopologyGroundStructure {
public:
    struct Body {
        int nodeId = 0;
        int dofOffset = 0;
        int dofCount = 3;
        gt::math::Vector3 center = gt::math::Vector3::Zero();
        double radius = 1.0;
        bool supported = false;
        // A body whose whole geometry (subnodes and mesh) lies on a line is strut-like: its
        // spin about that line moves nothing and is not a mechanism.
        bool lineShaped = false;
        gt::math::Vector3 axis = gt::math::Vector3::UnitZ();
    };

    struct Member {
        int candidateIndex = 0;
        std::array<int, 2> subnodeIds = {0, 0};
        std::array<int, 2> ownerNodeIds = {0, 0};
        std::array<int, 2> bodies = {0, 0};
        std::array<gt::math::Vector3, 2> points = {gt::math::Vector3::Zero(), gt::math::Vector3::Zero()};
        double length = 0.0;
    };

    // Fixed support dof of a body point (dof 0..2) or body rotation (dof 3..5).
    struct Support {
        int body = 0;
        int subnodeId = 0;
        int dof = 0;
        gt::math::Vector3 point = gt::math::Vector3::Zero();
    };

    // Dofs touched by a member or support (at most two 6-dof bodies) and the gradient on them.
    struct Stencil {
        std::array<int, 12> dofs{};
        std::array<double, 12> gradient{};
        int size = 0;
    };

    // Throws std::runtime_error for model content the analytic model does not represent.
    // Without supports the assembly is free-floating (rigid motions are trivial).
    // positionOverrides replaces subnode coordinates of supports (symmetrized geometry).
    static TopologyGroundStructure build(const gt::model::GuiModel& baseModel,
                                         bool includeSupports,
                                         const std::unordered_map<int, gt::math::Vector3>& positionOverrides = {});

    int addMember(const Member& member);

    int dofCount() const { return dofCount_; }
    const std::vector<Body>& bodies() const { return bodies_; }
    const std::vector<Member>& members() const { return members_; }
    const std::vector<Support>& supports() const { return supports_; }
    int bodyIndexForNode(int nodeId) const;

    Stencil memberStencil(int member) const;
    gt::math::Matrix memberHessian(int member) const;
    double memberProjection(int member, const gt::math::Vector& mode) const;
    double memberCurvature(int member, const gt::math::Vector& mode) const;
    Stencil supportStencil(int support) const;
    gt::math::Matrix supportHessian(int support) const;
    double supportCurvature(int support, const gt::math::Vector& mode) const;

    // Rigid motions of the whole assembly (dofCount x 6).
    gt::math::Matrix rigidMotions() const;
    // Body motions that move none of the body's geometry (dofCount x k): the spin of
    // line-shaped bodies. Rotations of any other body about its attachments are mechanisms.
    gt::math::Matrix invisibleBodyMotions() const;

private:
    gt::math::Matrix pointJacobian(int body, const gt::math::Vector3& point) const;
    void removeSpin(int body, gt::math::Vector* gradient) const;
    // sum_i dir_i * d2x_i/dq2 on the body's dofs.
    gt::math::Matrix pointCurvature(int body, const gt::math::Vector3& point, const gt::math::Vector3& dir) const;

    std::vector<Body> bodies_;
    std::vector<Member> members_;
    std::vector<Support> supports_;
    int dofCount_ = 0;
};

struct TopologyStabilityAssessment {
    int mechanismCount = 0;
    // Smallest eigenvalue of the geometric stiffness on the mechanism space (+inf when the
    // layout has no infinitesimal mechanism).
    double minPrestressEigenvalue = std::numeric_limits<double>::infinity();
    bool stable = false;
    // Mechanism directions whose prestress stiffness is below the threshold (full dof vectors).
    std::vector<gt::math::Vector> weakModes;
    std::vector<double> weakEigenvalues;
};

// forces: signed member forces (tension > 0) aligned with memberIndices.
TopologyStabilityAssessment assessTopologyPrestressStability(const TopologyGroundStructure& structure,
                                                             const std::vector<int>& memberIndices,
                                                             const std::vector<double>& forces,
                                                             const std::vector<double>& reactions,
                                                             double threshold,
                                                             double rankTolerance,
                                                             int maxWeakModes);

struct TopologyTangentStiffnessSummary {
    double minEigenvalue = std::numeric_limits<double>::quiet_NaN();
    double eigenvalueSum = std::numeric_limits<double>::quiet_NaN();
    int zeroCount = 0;
};

// axialRigidities: EA of each member, aligned with memberIndices.
TopologyTangentStiffnessSummary topologyTangentStiffness(const TopologyGroundStructure& structure,
                                                         const std::vector<int>& memberIndices,
                                                         const std::vector<double>& forces,
                                                         const std::vector<double>& reactions,
                                                         const std::vector<double>& axialRigidities,
                                                         double zeroTolerance,
                                                         double rankTolerance);

// Independent self-stress states (member forces with matching support reactions).
int topologySelfStressCount(const TopologyGroundStructure& structure,
                            const std::vector<int>& memberIndices,
                            double rankTolerance);

} // namespace gt::analysis
