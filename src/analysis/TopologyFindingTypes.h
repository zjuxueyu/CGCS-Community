#pragma once

#include <QString>

#include <array>
#include <functional>
#include <limits>
#include <vector>

#include "math/LinearAlgebra.h"

namespace gt::analysis {

// Topology finding connects the rigid bodies (generalized nodes) of a model with cables
// (and optionally struts) drawn from a ground structure of anchor-to-anchor candidates,
// such that the result carries a self-stress with every cable in tension and is prestress
// stable. The search is LP/MILP based (HiGHS) on an analytic rigid-body kinematic model.
struct TopologyFindingOptions {
    struct ProgressSnapshot {
        int stepIndex = 0;
        int elementCount = 0;
        double objectiveValue = std::numeric_limits<double>::quiet_NaN();
        bool objectiveAvailable = false;
        QString phase;
        int replacementRoundIndex = 0;
        int replacementRoundCount = 0;
        QString detailStage;
        int candidateIndex = 0;
        int candidateCount = 0;
        QString detailMessage;
    };

    // Axial rigidity and target maximum force of the generated members.
    double candidateElementEA = 1.0e5;
    double targetElementForce = 100.0;
    // Upper bound of max/min member force in the minimal-member search; also the force
    // band used to normalize the self-stress.
    double maxForceRatio = 10.0;
    // Objective = member count + lengthPenaltyWeight * sum(L_i / mean L): breaks ties
    // between equally sparse layouts in favour of short members.
    double lengthPenaltyWeight = 0.1;
    // Struts between bodies (compression members). Off: bodies are the only compression
    // components and every generated member is a cable.
    bool allowStrutMembers = false;
    double strutCostFactor = 3.0;
    // Existing two-node struts (and optionally cables) of the model stay in the layout as
    // fixed members: inextensible during the search (rigid bars), struts in compression of at
    // least the lower end of the cable force band, cables inside the band. Kept struts are
    // not counted in the force ratio. Off: existing members are removed before the search.
    bool keepExistingStruts = true;
    bool keepExistingCables = false;
    // Off: the layout must be self-equilibrated and stable as a free body; model supports
    // are ignored. On: supports react and restrain the layout.
    bool useSupportReactions = false;
    // Symmetry imposed on the layout and its self-stress: "none", "rotation" (rotation axes),
    // "mirror" (mirror planes) or "all". Detected from the anchors (and reacting supports)
    // within symmetryTolerance (fraction of the model radius); members related by symmetry are
    // chosen together and carry equal forces.
    QString symmetry = QStringLiteral("none");
    double symmetryTolerance = 1.0e-4;
    // Candidate thinning: keep a candidate when it is among the N shortest candidates of
    // either anchor. 0 = automatic (all candidates for small models).
    int maxCandidatesPerAnchor = 0;
    // Wall-clock budget of the exact (MILP) stage; 0 disables it and only the LP
    // sparsification + pruning heuristic runs.
    double mipTimeLimitSeconds = 10.0;
    // Objectives of the MILP stage, which keeps at most as many members as the heuristic
    // result: weighted member count with length penalty (the heuristic's cost), force
    // uniformity (max/min member force) and direction uniformity (how evenly the member
    // forces on each body spread over directions, see finalDirectionUniformity). Several
    // objectives are combined with the weights, each normalized by the heuristic result's value.
    bool objectiveCost = true;
    bool objectiveForceUniformity = false;
    bool objectiveDirectionUniformity = false;
    double objectiveCostWeight = 1.0;
    double objectiveForceUniformityWeight = 1.0;
    double objectiveDirectionUniformityWeight = 1.0;
    // Required prestress stiffness on every infinitesimal mechanism, relative to
    // (minimum member force / mean member length).
    double stabilityMargin = 1.0e-2;
    // Relative rank tolerance for equilibrium / mechanism subspaces.
    double forceFindingSingularTolerance = 1.0e-6;
    // Members with |force| below this fraction of the maximum force count as absent.
    double nonzeroForceTolerance = 1.0e-6;
    // Eigenvalue threshold of the final tangent-stiffness check (absolute, N/m).
    double stabilityEigenvalueTolerance = 1.0e-6;
    double collisionTolerance = 1.0e-8;
    bool enableCollisionFilter = true;
    std::function<bool(const QString& stage, const QString& message)> statusCallback;
    std::function<void(const ProgressSnapshot& snapshot)> progressCallback;
};

struct TopologyCandidateEdge {
    int candidateIndex = 0;
    int elementId = 0;
    bool selected = false;
    std::array<int, 2> subnodeIds = {0, 0};
    std::array<int, 2> ownerNodeIds = {0, 0};
    std::array<gt::math::Vector3, 2> points = {
        gt::math::Vector3::Zero(),
        gt::math::Vector3::Zero()
    };
};

struct TopologyHistoryRecord {
    // "sparse_lp" / "stable_layout" (sparse search), "prune_start" / "prune_remove" (pruning),
    // "milp" (minimal-member search) or "final".
    QString phase;
    // Round the step belongs to: groupKind "run" (reweighting sequence, group = 1-based run),
    // "repair" (force-band repair round), "prune" (pruned candidate rank), "prune_milp"
    // (pruning of the MILP result), "milp" (MILP round) or "final". Empty in old projects.
    QString groupKind;
    int group = 0;
    int stepIndex = 0;
    int addedCandidateIndex = 0;
    int addedElementId = 0;
    int removedCandidateIndex = 0;
    int removedElementId = 0;
    int elementCount = 0;
    bool allMemberForcesNonzero = false;
    bool hasSelfStress = false;
    bool stable = false;
    int nullity = 0;
    double eigenvalueSum = std::numeric_limits<double>::quiet_NaN();
    double minEigenvalue = std::numeric_limits<double>::quiet_NaN();
    double minPositiveEigenvalue = std::numeric_limits<double>::quiet_NaN();
    double totalElementEnergy = std::numeric_limits<double>::quiet_NaN();
    double pruneObjectiveValue = std::numeric_limits<double>::quiet_NaN();
    double forceUniformityMetric = std::numeric_limits<double>::quiet_NaN();
    double maxForceDeviation = std::numeric_limits<double>::quiet_NaN();
    double positiveForceRatio = std::numeric_limits<double>::quiet_NaN();
    std::vector<int> activeCandidateIndices;
    // Members of activeCandidateIndices in compression (struts).
    std::vector<int> compressedCandidateIndices;
    // Stable sparse-LP layouts: rank among all of them (1 = most promising), the order in
    // which pruning takes them. 0 otherwise.
    int candidateRank = 0;
    // The layout went on to the next stage: a sparse-LP layout that was pruned, or the pruned
    // result the MILP started from (the result itself without MILP).
    bool adopted = false;
};

struct TopologyFindingForceSummary {
    int nullity = 0;
    int rank = 0;
    bool hasSelfStress = false;
};

struct TopologyFindingOptimizationSummary {
    int updatedElementCount = 0;
    int convertedType0Count = 0;
    double positiveForceRatio = std::numeric_limits<double>::quiet_NaN();
    double maxAbsElementForce = std::numeric_limits<double>::quiet_NaN();
    double constraintForceNorm = std::numeric_limits<double>::quiet_NaN();
};

struct TopologyFindingStabilitySummary {
    double eigenvalueSum = std::numeric_limits<double>::quiet_NaN();
    double minEigenvalue = std::numeric_limits<double>::quiet_NaN();
    QString classification = QStringLiteral("undetermined");
};

struct TopologyFindingResult {
    TopologyFindingOptions options;
    int initialCandidateCount = 0;
    // Sparse-LP iterations (reweighting + stability cuts).
    int growthStepCount = 0;
    // Members removed by the final irreducibility pruning.
    int pruneStepCount = 0;
    int baseFullRankElementCount = 0;
    int postFullRankGrowthCount = 0;
    // Members generated by the search (kept existing members not included).
    int finalElementCount = 0;
    // Existing members kept as fixed members of the layout.
    int fixedStrutCount = 0;
    int fixedCableCount = 0;
    int roundCount = 0;
    // Zero-stiffness directions of the final tangent stiffness (0 when stable).
    int finalNullity = 0;
    double finalEigenvalueSum = std::numeric_limits<double>::quiet_NaN();
    double finalMinEigenvalue = std::numeric_limits<double>::quiet_NaN();
    double finalPositiveForceRatio = std::numeric_limits<double>::quiet_NaN();
    bool finalHasSelfStress = false;
    bool finalAllMemberForcesNonzero = false;
    // Independent self-stress states and infinitesimal mechanisms of the final layout.
    int finalSelfStressCount = 0;
    int finalMechanismCount = 0;
    // Smallest prestress stiffness on the mechanisms (N/m, at the final forces).
    double finalMinPrestressStiffness = std::numeric_limits<double>::quiet_NaN();
    // max/min |force| over the generated members and kept cables (kept struts excluded).
    double finalForceRatio = std::numeric_limits<double>::quiet_NaN();
    // Direction coverage of the final layout: over the bodies the search could connect, the
    // smallest eigenvalue of sum_k g_k g_k^T (g_k: member k's equilibrium column on the body,
    // unit axial stiffness, other bodies held). 0 means a body is free in some direction.
    double finalDirectionCoverage = std::numeric_limits<double>::quiet_NaN();
    // Direction (non-)uniformity of the final layout: mean over the bodies the search could
    // connect (and no support holds) of (2 r + q) / m, read off 26 sample directions n of the
    // member force directions e on the body (cables pull, struts push): r = max_n sum e.n (the
    // lean to one side), q = max over the 13 axes of |sum ((e.n)^2 - 1/3)| (an axis crowded or
    // left empty); rigid bodies add the same for their moment directions. m is the body's
    // member count in the heuristic result. 0 = evenly spread (regular tetrahedron at a node);
    // smaller is more uniform.
    double finalDirectionUniformity = std::numeric_limits<double>::quiet_NaN();
    double finalTotalLength = std::numeric_limits<double>::quiet_NaN();
    int stabilityCutCount = 0;
    // Order of the imposed symmetry group (1 = none) and the number of member orbits searched.
    int symmetryOrder = 1;
    QString symmetryDescription;
    int designGroupCount = 0;
    // "milp_optimal", "milp_incomplete" (stopped before proving minimality) or "lp_heuristic".
    QString searchMethod;
    double elapsedSeconds = 0.0;
    std::vector<TopologyCandidateEdge> candidateEdgeTable;
    std::vector<TopologyHistoryRecord> history;
    std::vector<TopologyHistoryRecord> growthHistory;
    std::vector<TopologyHistoryRecord> pruneHistory;
    TopologyFindingForceSummary finalForceFinding;
    TopologyFindingOptimizationSummary finalForceOptimization;
    TopologyFindingStabilitySummary finalStability;
    QString runtimeMessage;
};

inline TopologyFindingOptions defaultTopologyFindingOptions() {
    return TopologyFindingOptions();
}

} // namespace gt::analysis
