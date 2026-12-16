// HiGHS goes first: MKL direct-call macros (pulled in through Eigen) redefine names such
// as saxpy that HiGHS headers declare.
#ifdef GT_HAS_HIGHS
#include "Highs.h"
#endif

#include "analysis/TopologyFindingService.h"

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/StabilityAnalysisService.h"
#include "analysis/TopologyCollisionService.h"
#include "analysis/TopologyGroundStructure.h"
#include "analysis/TopologySymmetry.h"

#include <QElapsedTimer>
#include <QStringList>

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

// Topology finding as a ground-structure problem:
//   find a member set S, signs (cable/strut) and forces f with
//     sum_k f_k a_k + sum_c r_c b_c = 0           (self-equilibrium, supports may react)
//     cables: f_k > 0, struts: f_k < 0
//     phi^T K_G(f, r) phi > 0 for every infinitesimal mechanism phi of S (prestress stability)
//   using as few (and as short) members as possible.
// a_k / K_G come from TopologyGroundStructure (analytic, no solver model rebuilds).
//
// 1. Sparse LP: reweighted-l1 minimisation of weighted member forces (with deterministic
//    restarts) gives sparse self-stressed layouts; each one is checked for prestress
//    stability on its own (a max-min force LP with cutting planes phi^T K_G phi >= eps on
//    weak mechanisms). Layouts outside the force band get their weakest members forbidden.
// 2. Pruning: members are dropped while the layout stays self-stressed and stable.
// 3. MILP (HiGHS, time limited): minimum weighted member count with force band
//    [1, maxForceRatio], seeded with the best layout; mechanism cuts are added lazily until
//    the optimum is prestress stable.

namespace {

using gt::analysis::TopologyCandidateEdge;
using gt::analysis::TopologyFindingOptions;
using gt::analysis::TopologyFindingResult;
using gt::analysis::TopologyGroundStructure;
using gt::analysis::TopologyHistoryRecord;
using gt::analysis::TopologyStabilityAssessment;
using gt::analysis::TopologySymmetryGroup;
using gt::analysis::TopologySymmetryMode;
using gt::math::Matrix;
using gt::math::Vector;
using gt::math::Vector3;
using gt::model::GeneralizedNode;
using gt::model::GuiModel;
using gt::model::Subnode;

constexpr int kAutoCandidateCap = 6000;
constexpr int kMinCandidatesPerAnchor = 8;
// Accept a layout when its weakest mechanism keeps this share of the required margin.
constexpr double kAcceptFactor = 0.5;
// Normalised squared projection a_k.phi above which member k counts as blocking mode phi.
constexpr double kBlockingProjection = 1.0e-3;
constexpr int kMaxStressCutRounds = 30;
constexpr int kMaxSparseIterations = 12;
constexpr int kSparseRestarts = 24;
constexpr qint64 kSparseRestartBudgetMs = 4000;
constexpr int kPrunedCandidates = 4;
constexpr int kBandRepairRounds = 6;
constexpr qint64 kPruneBudgetMs = 6000;
constexpr double kReweightFloor = 0.02;
// A self-stress's weakest force must exceed the equilibrium slack by this factor.
constexpr double kStressNoiseFactor = 100.0;
// Direction uniformity below this counts as this much when it normalizes its objective.
constexpr double kDirectionFloor = 0.05;
// Cost factor on the members of an unstable layout the sparse LP returns again.
constexpr double kRepeatPenalty = 4.0;
// Up to this many kept strut groups get individual force bounds for the MILP's big-M (one LP
// each); beyond that they share the bound of their sum.
constexpr int kIndividualStrutBounds = 32;
// Improving MILP incumbents checked per round.
constexpr int kMaxRoundIncumbents = 24;
// Heuristic modes seeding the MILP: at most this many, skipping near-repeats.
constexpr int kMaxSeedModes = 48;
constexpr double kSameModeCosine = 0.98;
// Relative force imbalance tolerated per equilibrium equation.
constexpr double kEquilibriumSlack = 1.0e-6;

struct StopRequestedError : public std::runtime_error {
    StopRequestedError()
        : std::runtime_error("Topology finding stopped by user.") {
    }
};

bool emitStatus(const TopologyFindingOptions& options, const QString& stage, const QString& message) {
    if (!options.statusCallback) {
        return false;
    }
    try {
        return options.statusCallback(stage, message);
    } catch (...) {
        return false;
    }
}

void throwIfStopped(const TopologyFindingOptions& options, const QString& stage, const QString& message) {
    if (emitStatus(options, stage, message)) {
        throw StopRequestedError();
    }
}

// Anchors are the subnodes the modelling view offers for connections (active subnodes and
// selected anchors of imported meshes).
std::vector<const Subnode*> topologyAnchorSubnodes(const GuiModel& model, const GeneralizedNode& node) {
    std::vector<const Subnode*> anchors;
    for (int subnodeId : model.interactiveSubnodeIdsForOwner(node.id)) {
        if (const Subnode* subnode = model.findSubnode(subnodeId)) {
            anchors.push_back(subnode);
        }
    }
    return anchors;
}

// Existing line elements the options keep in the layout.
bool isKeptElement(const gt::model::Element& element, const TopologyFindingOptions& options) {
    if (!gt::model::isLineElement(element)) {
        return false;
    }
    if (gt::model::isStrutRole(element.role)) {
        return options.keepExistingStruts;
    }
    return gt::model::isCableRole(element.role) && options.keepExistingCables;
}

// An existing member kept in every layout: a rigid bar during the search whose force is
// found together with the new members' (struts compressed, cables tensioned).
struct FixedMember {
    int elementId = 0;
    int sign = 1;  // +1 cable, -1 strut
    std::array<int, 2> subnodeIds = {0, 0};
    std::array<int, 2> ownerNodeIds = {0, 0};
    double axialRigidity = 0.0;
    double radius = 0.0;  // collision radius from the section area
};

// Kept elements joining two different bodies; elements inside one rigid body have no effect
// on the rigid-body model and stay in the design model untouched.
std::vector<FixedMember> collectFixedMembers(const GuiModel& model, const TopologyFindingOptions& options) {
    std::unordered_map<int, int> ownerOfSubnode;
    for (const auto& node : model.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            ownerOfSubnode.emplace(subnode.id, node.id);
        }
    }
    std::vector<FixedMember> fixed;
    for (const auto& element : model.elements()) {
        if (!isKeptElement(element, options)) {
            continue;
        }
        const bool strut = gt::model::isStrutRole(element.role);
        if (element.subnodeIds.size() != 2) {
            throw std::runtime_error(
                QStringLiteral("Element %1 runs over %2 subnodes; only two-node %3 can be kept as fixed members (turn off keeping existing %3).")
                    .arg(element.id)
                    .arg(element.subnodeIds.size())
                    .arg(strut ? QStringLiteral("struts") : QStringLiteral("cables"))
                    .toStdString());
        }
        const auto ownerA = ownerOfSubnode.find(element.subnodeIds[0]);
        const auto ownerB = ownerOfSubnode.find(element.subnodeIds[1]);
        if (ownerA == ownerOfSubnode.end() || ownerB == ownerOfSubnode.end() || ownerA->second == ownerB->second) {
            continue;
        }
        FixedMember member;
        member.elementId = element.id;
        member.sign = strut ? -1 : 1;
        member.subnodeIds = {element.subnodeIds[0], element.subnodeIds[1]};
        member.ownerNodeIds = {ownerA->second, ownerB->second};
        member.axialRigidity = element.stiffness > 0.0 && std::isfinite(element.stiffness) ? element.stiffness
                                                                                          : options.candidateElementEA;
        member.radius = element.area > 0.0 && std::isfinite(element.area) ? std::sqrt(element.area / M_PI) : 0.0;
        fixed.push_back(member);
    }
    return fixed;
}

std::uint64_t subnodePairKey(int a, int b) {
    const auto [low, high] = std::minmax(a, b);
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(low)) << 32) | static_cast<std::uint32_t>(high);
}

GuiModel createBaseModel(const GuiModel& guiModel, const TopologyFindingOptions& options) {
    GuiModel baseModel = guiModel;
    const std::vector<gt::model::Element> elements = baseModel.elements();
    for (const auto& element : elements) {
        if (!isKeptElement(element, options)) {
            baseModel.removeElement(element.id);
        }
    }
    const auto loads = baseModel.loads();
    for (const auto& load : loads) {
        baseModel.removeLoad(load.id);
    }
    baseModel.clearElementGroups();
    baseModel.clearSolutionGuess();
    return baseModel;
}

// Points the symmetry has to preserve: every anchor, the end points of kept members, plus
// the supports when they react (labelled by their fixed dofs so that supports only map onto
// equal supports).
std::vector<gt::analysis::TopologySymmetryPoint> symmetryPoints(const GuiModel& baseModel,
                                                                bool includeSupports,
                                                                const std::vector<FixedMember>& fixed) {
    std::map<int, gt::analysis::TopologySymmetryPoint> bySubnode;
    for (const auto& node : baseModel.generalizedNodes()) {
        for (const Subnode* subnode : topologyAnchorSubnodes(baseModel, node)) {
            auto& point = bySubnode[subnode->id];
            point.subnodeId = subnode->id;
            point.bodyId = node.id;
            point.label |= 1;
            point.position = subnode->preciseLocalCoord;
        }
    }
    for (const auto& member : fixed) {
        for (int end = 0; end < 2; ++end) {
            const Subnode* subnode = baseModel.findSubnode(member.subnodeIds[static_cast<std::size_t>(end)]);
            if (subnode == nullptr) {
                continue;
            }
            auto& point = bySubnode[subnode->id];
            point.subnodeId = subnode->id;
            point.bodyId = member.ownerNodeIds[static_cast<std::size_t>(end)];
            point.position = subnode->preciseLocalCoord;
        }
    }
    if (includeSupports) {
        for (const auto& constraint : baseModel.constraints()) {
            if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
                || constraint.subnodeIds.empty()) {
                continue;
            }
            const Subnode* subnode = baseModel.findSubnode(constraint.subnodeIds.front());
            if (subnode == nullptr) {
                continue;
            }
            int mask = 0;
            for (int dof = 0; dof < 3; ++dof) {
                mask |= constraint.fixedTranslations[static_cast<std::size_t>(dof)] ? (1 << dof) : 0;
                mask |= constraint.fixedRotations[static_cast<std::size_t>(dof)] ? (8 << dof) : 0;
            }
            auto& point = bySubnode[subnode->id];
            point.subnodeId = subnode->id;
            point.position = subnode->preciseLocalCoord;
            point.label |= mask << 1;
            for (const auto& node : baseModel.generalizedNodes()) {
                for (const auto& owned : node.subnodes) {
                    if (owned.id == subnode->id) {
                        point.bodyId = node.id;
                    }
                }
            }
        }
    }
    std::vector<gt::analysis::TopologySymmetryPoint> points;
    for (const auto& [id, point] : bySubnode) {
        points.push_back(point);
    }
    return points;
}

// Kept members as point pairs that every symmetry element must map onto kept members of the
// same kind.
std::vector<gt::analysis::TopologySymmetryEdge> symmetryEdges(const std::vector<gt::analysis::TopologySymmetryPoint>& points,
                                                              const std::vector<FixedMember>& fixed) {
    std::unordered_map<int, int> indexOfSubnode;
    for (int i = 0; i < static_cast<int>(points.size()); ++i) {
        indexOfSubnode.emplace(points[static_cast<std::size_t>(i)].subnodeId, i);
    }
    std::vector<gt::analysis::TopologySymmetryEdge> edges;
    for (const auto& member : fixed) {
        const auto first = indexOfSubnode.find(member.subnodeIds[0]);
        const auto second = indexOfSubnode.find(member.subnodeIds[1]);
        if (first != indexOfSubnode.end() && second != indexOfSubnode.end()) {
            edges.push_back({first->second, second->second, member.sign > 0 ? 2 : 1});
        }
    }
    return edges;
}

struct CandidateSet {
    std::vector<TopologyGroundStructure::Member> members;
    // Symmetry orbits of the members (indices into members); one member each without symmetry.
    std::vector<std::vector<int>> groups;
    int rawCount = 0;
    int perAnchorLimit = 0;
    int collisionRejected = 0;
};

// Symmetry elements as subnode maps; empty when symmetry is not used.
using SubnodeMaps = std::vector<std::unordered_map<int, int>>;

// Keep a candidate when it ranks below `limit` among the candidates of either anchor.
std::vector<char> rankFilter(const std::vector<TopologyGroundStructure::Member>& members,
                             const std::vector<char>& alive,
                             int limit) {
    std::unordered_map<int, std::vector<int>> byAnchor;
    for (int k = 0; k < static_cast<int>(members.size()); ++k) {
        if (!alive[static_cast<std::size_t>(k)]) {
            continue;
        }
        byAnchor[members[static_cast<std::size_t>(k)].subnodeIds[0]].push_back(k);
        byAnchor[members[static_cast<std::size_t>(k)].subnodeIds[1]].push_back(k);
    }
    std::vector<char> keep(members.size(), 0);
    for (auto& [anchor, list] : byAnchor) {
        std::sort(list.begin(), list.end(), [&](int lhs, int rhs) {
            return members[static_cast<std::size_t>(lhs)].length < members[static_cast<std::size_t>(rhs)].length;
        });
        for (int i = 0; i < static_cast<int>(list.size()) && i < limit; ++i) {
            keep[static_cast<std::size_t>(list[static_cast<std::size_t>(i)])] = 1;
        }
    }
    return keep;
}

// Orbits of the candidates under the symmetry maps. An orbit with an image outside the
// candidate set is returned empty (its members are dropped, keeping the set symmetric).
std::vector<std::vector<int>> candidateOrbits(const std::vector<TopologyGroundStructure::Member>& raw,
                                              const SubnodeMaps& symmetry,
                                              std::vector<int>* orbitOf) {
    orbitOf->assign(raw.size(), -1);
    std::vector<std::vector<int>> orbits;
    const auto pairKey = subnodePairKey;
    std::unordered_map<std::uint64_t, int> byPair;
    for (int k = 0; k < static_cast<int>(raw.size()); ++k) {
        byPair.emplace(pairKey(raw[static_cast<std::size_t>(k)].subnodeIds[0], raw[static_cast<std::size_t>(k)].subnodeIds[1]), k);
    }
    for (int k = 0; k < static_cast<int>(raw.size()); ++k) {
        if ((*orbitOf)[static_cast<std::size_t>(k)] >= 0) {
            continue;
        }
        std::vector<int> orbit{k};
        bool complete = true;
        for (const auto& map : symmetry) {
            const auto a = map.find(raw[static_cast<std::size_t>(k)].subnodeIds[0]);
            const auto b = map.find(raw[static_cast<std::size_t>(k)].subnodeIds[1]);
            const auto image = a != map.end() && b != map.end() ? byPair.find(pairKey(a->second, b->second)) : byPair.end();
            if (image == byPair.end()) {
                complete = false;
                break;
            }
            if (std::find(orbit.begin(), orbit.end(), image->second) == orbit.end()) {
                orbit.push_back(image->second);
            }
        }
        for (int member : orbit) {
            (*orbitOf)[static_cast<std::size_t>(member)] = static_cast<int>(orbits.size());
        }
        orbits.push_back(complete ? orbit : std::vector<int>());
    }
    return orbits;
}

CandidateSet generateCandidates(const GuiModel& baseModel,
                                const TopologyFindingOptions& options,
                                const SubnodeMaps& symmetry,
                                const std::vector<FixedMember>& fixed) {
    CandidateSet set;
    const auto& nodes = baseModel.generalizedNodes();
    // Anchor pairs already joined by a kept member are not candidates.
    std::set<std::uint64_t> fixedPairs;
    for (const auto& member : fixed) {
        fixedPairs.insert(subnodePairKey(member.subnodeIds[0], member.subnodeIds[1]));
    }
    std::vector<TopologyGroundStructure::Member> raw;
    for (std::size_t idxA = 0; idxA < nodes.size(); ++idxA) {
        const auto subnodesA = topologyAnchorSubnodes(baseModel, nodes[idxA]);
        for (std::size_t idxB = idxA + 1; idxB < nodes.size(); ++idxB) {
            const auto subnodesB = topologyAnchorSubnodes(baseModel, nodes[idxB]);
            for (const Subnode* subnodeA : subnodesA) {
                for (const Subnode* subnodeB : subnodesB) {
                    TopologyGroundStructure::Member member;
                    member.subnodeIds = {subnodeA->id, subnodeB->id};
                    member.ownerNodeIds = {nodes[idxA].id, nodes[idxB].id};
                    member.points = {subnodeA->preciseLocalCoord, subnodeB->preciseLocalCoord};
                    member.length = (member.points[1] - member.points[0]).norm();
                    if (!std::isfinite(member.length)
                        || member.length <= std::max(1.0e-9, options.collisionTolerance)
                        || fixedPairs.contains(subnodePairKey(subnodeA->id, subnodeB->id))) {
                        continue;
                    }
                    raw.push_back(member);
                }
            }
        }
    }
    set.rawCount = static_cast<int>(raw.size());

    // Filters act on whole orbits so that the candidate set stays symmetric.
    std::vector<int> orbitOf;
    const std::vector<std::vector<int>> orbits = candidateOrbits(raw, symmetry, &orbitOf);
    const auto wholeOrbits = [&](const std::vector<char>& flags) {
        std::vector<char> result(raw.size(), 0);
        for (const auto& orbit : orbits) {
            if (std::any_of(orbit.begin(), orbit.end(), [&](int k) { return flags[static_cast<std::size_t>(k)] != 0; })) {
                for (int k : orbit) {
                    result[static_cast<std::size_t>(k)] = 1;
                }
            }
        }
        return result;
    };
    std::vector<char> alive = wholeOrbits(std::vector<char>(raw.size(), 1));

    int limit = options.maxCandidatesPerAnchor;
    if (limit <= 0 && set.rawCount > kAutoCandidateCap) {
        // Largest per-anchor limit that keeps the candidate count manageable.
        int lo = kMinCandidatesPerAnchor;
        int hi = std::max(lo, set.rawCount);
        while (lo < hi) {
            const int mid = (lo + hi + 1) / 2;
            const auto keep = rankFilter(raw, alive, mid);
            if (std::count(keep.begin(), keep.end(), 1) <= kAutoCandidateCap) {
                lo = mid;
            } else {
                hi = mid - 1;
            }
        }
        limit = lo;
    }
    if (limit > 0) {
        // Leave room for collision rejections before applying the final limit.
        alive = wholeOrbits(rankFilter(raw, alive, 2 * limit));
    }

    gt::analysis::TopologyCollisionChecker checker(baseModel, options.collisionTolerance, options.enableCollisionFilter);
    for (const auto& member : fixed) {
        const Subnode* subnodeA = baseModel.findSubnode(member.subnodeIds[0]);
        const Subnode* subnodeB = baseModel.findSubnode(member.subnodeIds[1]);
        if (member.sign < 0 && subnodeA != nullptr && subnodeB != nullptr) {
            checker.addSegmentObstacle(subnodeA->preciseLocalCoord, subnodeB->preciseLocalCoord, member.radius);
        }
    }
    std::vector<char> orbitBlocked(orbits.size(), 0);
    for (int k = 0; k < static_cast<int>(raw.size()); ++k) {
        const int orbit = orbitOf[static_cast<std::size_t>(k)];
        if (!alive[static_cast<std::size_t>(k)] || orbitBlocked[static_cast<std::size_t>(orbit)]) {
            continue;
        }
        if (k % 256 == 0) {
            throwIfStopped(options,
                           QStringLiteral("candidate_generation"),
                           QStringLiteral("Generating candidate members (%1 / %2)...").arg(k).arg(raw.size()));
        }
        const auto& member = raw[static_cast<std::size_t>(k)];
        if (checker.blocked(member.points[0], member.points[1], member.ownerNodeIds)) {
            orbitBlocked[static_cast<std::size_t>(orbit)] = 1;
        }
    }
    for (int k = 0; k < static_cast<int>(raw.size()); ++k) {
        if (alive[static_cast<std::size_t>(k)] && orbitBlocked[static_cast<std::size_t>(orbitOf[static_cast<std::size_t>(k)])]) {
            alive[static_cast<std::size_t>(k)] = 0;
            ++set.collisionRejected;
        }
    }
    if (limit > 0) {
        std::vector<char> keep = rankFilter(raw, alive, limit);
        for (std::size_t k = 0; k < keep.size(); ++k) {
            keep[k] = keep[k] && alive[k];
        }
        alive = wholeOrbits(keep);
    }
    set.perAnchorLimit = limit;

    std::vector<int> order;
    for (int k = 0; k < static_cast<int>(raw.size()); ++k) {
        if (alive[static_cast<std::size_t>(k)]) {
            order.push_back(k);
        }
    }
    std::sort(order.begin(), order.end(), [&raw](int lhsIndex, int rhsIndex) {
        const auto& lhs = raw[static_cast<std::size_t>(lhsIndex)];
        const auto& rhs = raw[static_cast<std::size_t>(rhsIndex)];
        if (std::abs(lhs.length - rhs.length) > 1.0e-12) {
            return lhs.length < rhs.length;
        }
        if (lhs.ownerNodeIds != rhs.ownerNodeIds) {
            return lhs.ownerNodeIds < rhs.ownerNodeIds;
        }
        return lhs.subnodeIds < rhs.subnodeIds;
    });
    std::vector<int> finalIndex(raw.size(), -1);
    for (int position = 0; position < static_cast<int>(order.size()); ++position) {
        const int k = order[static_cast<std::size_t>(position)];
        finalIndex[static_cast<std::size_t>(k)] = position;
        set.members.push_back(raw[static_cast<std::size_t>(k)]);
        set.members.back().candidateIndex = position + 1;
    }
    for (const auto& orbit : orbits) {
        if (orbit.empty() || finalIndex[static_cast<std::size_t>(orbit.front())] < 0) {
            continue;
        }
        std::vector<int> group;
        for (int k : orbit) {
            group.push_back(finalIndex[static_cast<std::size_t>(k)]);
        }
        std::sort(group.begin(), group.end());
        set.groups.push_back(group);
    }
    std::sort(set.groups.begin(), set.groups.end());
    return set;
}

// A layout selects whole groups (symmetry orbits; single members without symmetry). All
// members of a group share the sign (+1 cable, -1 strut) and the force.
struct Layout {
    std::vector<int> groups;
    std::vector<int> groupSigns;
    std::vector<int> members;      // expanded in group order
    std::vector<int> memberSigns;
};

// Kept members related by symmetry share one force; one member each without symmetry.
struct FixedGroup {
    std::vector<int> members;  // indices into the ground structure's members
    int sign = 1;              // +1 cable, -1 strut
};

// Direction uniformity is read off fixed sample directions: the 26 directions to the faces,
// edges and corners of a cube. The first 13 are one of each opposite pair (the axes).
constexpr int kDirectionSamples = 26;
constexpr int kDirectionAxes = 13;

const std::array<Vector3, kDirectionSamples>& directionSamples() {
    static const std::array<Vector3, kDirectionSamples> samples = [] {
        std::array<Vector3, kDirectionSamples> result;
        int axes = 0;
        for (int i = -1; i <= 1; ++i) {
            for (int j = -1; j <= 1; ++j) {
                for (int k = -1; k <= 1; ++k) {
                    if (i > 0 || (i == 0 && (j > 0 || (j == 0 && k > 0)))) {
                        result[static_cast<std::size_t>(axes++)] = Vector3(double(i), double(j), double(k)).normalized();
                    }
                }
            }
        }
        for (int a = 0; a < kDirectionAxes; ++a) {
            result[static_cast<std::size_t>(kDirectionAxes + a)] = -result[static_cast<std::size_t>(a)];
        }
        return result;
    }();
    return samples;
}

// Adds one member's terms for one part of a body: its lean v.n on every sample direction
// (leanSign -1 for a pushing member) and, on every axis, (v.n)^2 minus its isotropic share
// |v|^2 / 3 (or |v|^2 (1 - (a.n)^2) / 2 when v lies in the plane normal to planeNormal, the
// moments on a line-shaped body).
void addDirectionTerms(const Vector3& v, const Vector3* planeNormal, double leanSign, double* lean, double* axis) {
    const auto& samples = directionSamples();
    const double squared = v.squaredNorm();
    for (int n = 0; n < kDirectionSamples; ++n) {
        lean[n] += leanSign * v.dot(samples[static_cast<std::size_t>(n)]);
    }
    for (int n = 0; n < kDirectionAxes; ++n) {
        const double along = v.dot(samples[static_cast<std::size_t>(n)]);
        const double normal = planeNormal != nullptr ? planeNormal->dot(samples[static_cast<std::size_t>(n)]) : 0.0;
        const double share = planeNormal == nullptr ? squared / 3.0 : squared * (1.0 - normal * normal) / 2.0;
        axis[n] += along * along - share;
    }
}

// r: the largest lean, how far the directions lean to one side.
double directionLean(const double* lean) {
    double r = 0.0;
    for (int n = 0; n < kDirectionSamples; ++n) {
        r = std::max(r, lean[n]);
    }
    return r;
}

// q: the largest axis term in size, an axis crowded with members or left empty.
double directionSpread(const double* axis) {
    double q = 0.0;
    for (int n = 0; n < kDirectionAxes; ++n) {
        q = std::max(q, std::abs(axis[n]));
    }
    return q;
}

// Non-uniformity 2 r + q of one part: 0 when the directions are evenly spread; for unit
// directions two opposite members and three coplanar members at 120 degrees are the best of
// their counts. Linear in the member choice once r and q are lids over their bars.
double directionPartScore(const double* lean, const double* axis) {
    return 2.0 * directionLean(lean) + directionSpread(axis);
}

struct StressState {
    bool feasible = false;
    bool stable = false;
    std::vector<double> forces;       // per member (layout.members), signed, max cable |f| = 1
    std::vector<double> groupForces;  // per group (layout.groups), signed
    std::vector<double> fixedForces;  // per fixed group, signed, same scale
    std::vector<double> reactions;    // same scale
    double minForce = 0.0;            // min |f| over all members (= max-min objective)
    TopologyStabilityAssessment assessment;
    std::vector<Vector> weakModes;    // all modes cut while stabilizing
};

struct Candidate {
    Layout layout;
    StressState stress;
    double cost = std::numeric_limits<double>::infinity();
    // History record of a sparse-LP layout, -1 otherwise.
    int historyIndex = -1;
};

bool sameLayout(const Layout& lhs, const Layout& rhs) {
    return lhs.groups == rhs.groups && lhs.groupSigns == rhs.groupSigns;
}

#ifdef GT_HAS_HIGHS

struct SparseColumn {
    std::vector<HighsInt> rows;
    std::vector<double> values;
};

HighsLp makeLp(const std::vector<SparseColumn>& columns,
               const std::vector<double>& cost,
               const std::vector<double>& colLower,
               const std::vector<double>& colUpper,
               const std::vector<double>& rowLower,
               const std::vector<double>& rowUpper) {
    HighsLp lp;
    lp.num_col_ = static_cast<HighsInt>(columns.size());
    lp.num_row_ = static_cast<HighsInt>(rowLower.size());
    lp.col_cost_ = cost;
    lp.col_lower_ = colLower;
    lp.col_upper_ = colUpper;
    lp.row_lower_ = rowLower;
    lp.row_upper_ = rowUpper;
    lp.a_matrix_.format_ = MatrixFormat::kColwise;
    lp.a_matrix_.num_col_ = lp.num_col_;
    lp.a_matrix_.num_row_ = lp.num_row_;
    lp.a_matrix_.start_.assign(1, 0);
    for (const auto& column : columns) {
        lp.a_matrix_.index_.insert(lp.a_matrix_.index_.end(), column.rows.begin(), column.rows.end());
        lp.a_matrix_.value_.insert(lp.a_matrix_.value_.end(), column.values.begin(), column.values.end());
        lp.a_matrix_.start_.push_back(static_cast<HighsInt>(lp.a_matrix_.index_.size()));
    }
    return lp;
}

void configureQuiet(Highs& highs) {
    highs.setOptionValue("output_flag", false);
    highs.setOptionValue("log_to_console", false);
}

class TopologySearch {
public:
    // equilibriumSlack: admissible force imbalance per equilibrium equation, relative to the
    // largest member force. Model coordinates are only so accurate, and a self-stress exists only
    // on special geometry, so exact equality would reject layouts that form-finding settles.
    //
    // Fixed groups (kept existing members) belong to every layout. Their forces are bounded
    // below like the force band (struts in compression >= the weakest allowed cable force)
    // but kept struts have no upper bound: the force ratio only covers cables and new members.
    TopologySearch(const TopologyGroundStructure& structure,
                   std::vector<std::vector<int>> groups,
                   std::vector<FixedGroup> fixedGroups,
                   double equilibriumSlack,
                   const TopologyFindingOptions& options,
                   std::vector<TopologyHistoryRecord>* history,
                   int* progressStep)
        : structure_(structure)
        , options_(options)
        , history_(history)
        , progressStep_(progressStep)
        , groups_(std::move(groups))
        , fixedGroups_(std::move(fixedGroups))
        , equilibriumSlack_(equilibriumSlack) {
        const auto& members = structure_.members();
        double totalLength = 0.0;
        int candidateCount = 0;
        for (const auto& group : groups_) {
            for (int k : group) {
                totalLength += members[static_cast<std::size_t>(k)].length;
                ++candidateCount;
            }
        }
        meanLength_ = candidateCount == 0 ? 1.0 : totalLength / static_cast<double>(candidateCount);
        cutMargin_ = std::max(options_.stabilityMargin, 0.0) / meanLength_;
        rankTolerance_ = std::clamp(options_.forceFindingSingularTolerance, 1.0e-12, 1.0e-2);
        maxForceRatio_ = std::max(1.0, options_.maxForceRatio);
        groupCost_.assign(groups_.size(), 0.0);
        groupIncidence_.resize(structure_.bodies().size());
        for (int g = 0; g < groupCount(); ++g) {
            std::map<int, int> bodyCounts;
            for (int k : groups_[static_cast<std::size_t>(g)]) {
                const auto& member = members[static_cast<std::size_t>(k)];
                groupCost_[static_cast<std::size_t>(g)] +=
                    1.0 + std::max(0.0, options_.lengthPenaltyWeight) * member.length / meanLength_;
                ++bodyCounts[member.bodies[0]];
                ++bodyCounts[member.bodies[1]];
            }
            for (const auto& [body, count] : bodyCounts) {
                groupIncidence_[static_cast<std::size_t>(body)].push_back({g, count});
            }
        }
        fixedIncidence_.resize(structure_.bodies().size());
        fixedMemberCount_.assign(structure_.bodies().size(), 0);
        for (int h = 0; h < fixedGroupCount(); ++h) {
            std::map<int, int> bodyCounts;
            for (int k : fixedGroups_[static_cast<std::size_t>(h)].members) {
                const auto& member = members[static_cast<std::size_t>(k)];
                ++bodyCounts[member.bodies[0]];
                ++bodyCounts[member.bodies[1]];
            }
            for (const auto& [body, count] : bodyCounts) {
                fixedIncidence_[static_cast<std::size_t>(body)].push_back({h, count});
                fixedMemberCount_[static_cast<std::size_t>(body)] += count;
            }
        }
        buildCoverage();
        buildDirections();
    }

    // Direction coverage of a layout: over the bodies the search can connect, the smallest
    // eigenvalue of the body's restraint matrix sum_k g_k g_k^T, where g_k is member k's (or a
    // support's) equilibrium column on the body's own dofs -- the stiffness the members give
    // the body with unit axial stiffness while every other body is held. weakDirections
    // receives each body's weakest direction (coverage body index, direction).
    double coverageOf(const Layout& layout, std::vector<std::pair<int, Vector>>* weakDirections = nullptr) const {
        if (coverage_.empty()) {
            return 0.0;
        }
        std::vector<char> selected(static_cast<std::size_t>(groupCount()), 0);
        for (int g : layout.groups) {
            selected[static_cast<std::size_t>(g)] = 1;
        }
        double smallest = std::numeric_limits<double>::infinity();
        for (int i = 0; i < static_cast<int>(coverage_.size()); ++i) {
            const CoverageBody& entry = coverage_[static_cast<std::size_t>(i)];
            Matrix matrix = entry.fixed;
            for (const auto& [g, part] : entry.groups) {
                if (selected[static_cast<std::size_t>(g)]) {
                    matrix += part;
                }
            }
            Eigen::SelfAdjointEigenSolver<Matrix> eigen(0.5 * (matrix + matrix.transpose()));
            // The matrix is a sum of outer products, so a negative eigenvalue is roundoff of a
            // rank-deficient (e.g. too few members) restraint.
            smallest = std::min(smallest, std::max(0.0, eigen.eigenvalues()(0)));
            if (weakDirections != nullptr) {
                weakDirections->push_back({i, eigen.eigenvectors().col(0)});
            }
        }
        return smallest;
    }

    // Variant of every group in a layout: -1 absent, 0 cable, 1 strut.
    std::vector<int> variantsOf(const Layout& layout) const {
        std::vector<int> variant(static_cast<std::size_t>(groupCount()), -1);
        for (std::size_t p = 0; p < layout.groups.size(); ++p) {
            variant[static_cast<std::size_t>(layout.groups[p])] = layout.groupSigns[p] > 0 ? 0 : 1;
        }
        return variant;
    }

    // Direction uniformity per body that candidates reach and no support holds (a reaction can
    // point anywhere). The member forces on a body form one part per kind of direction: the
    // force directions (unit pull vectors: a cable pulls the body along -a_k, a strut pushes)
    // and, on a rigid body, the moment directions (r x u / radius, without the spin about a
    // line-shaped body's own axis). Terms per part: lean[part * 26 + n], axis[part * 13 + n].
    struct DirectionTerms {
        std::vector<double> lean;
        std::vector<double> axis;
        int count = 0;
    };
    struct DirectionGroup {
        int group = 0;
        DirectionTerms terms;  // cable variant; the strut variant negates the lean
    };
    struct DirectionBody {
        int body = 0;
        DirectionTerms fixed;  // kept members
        std::vector<DirectionGroup> groups;
    };

    // Summed direction terms of direction body i for the given group variants.
    DirectionTerms directionTerms(int i, const std::vector<int>& variant) const {
        const DirectionBody& entry = directions_[static_cast<std::size_t>(i)];
        DirectionTerms terms = entry.fixed;
        for (const DirectionGroup& part : entry.groups) {
            const int v = variant[static_cast<std::size_t>(part.group)];
            if (v < 0) {
                continue;
            }
            const double sign = v == 0 ? 1.0 : -1.0;
            for (std::size_t n = 0; n < terms.lean.size(); ++n) {
                terms.lean[n] += sign * part.terms.lean[n];
            }
            for (std::size_t n = 0; n < terms.axis.size(); ++n) {
                terms.axis[n] += part.terms.axis[n];
            }
            terms.count += part.terms.count;
        }
        return terms;
    }

    // Non-uniformity of a body: the sum over its parts of 2 r + q.
    static double directionScore(const DirectionTerms& terms) {
        double total = 0.0;
        for (std::size_t part = 0; part * kDirectionSamples < terms.lean.size(); ++part) {
            total += directionPartScore(terms.lean.data() + part * kDirectionSamples, terms.axis.data() + part * kDirectionAxes);
        }
        return total;
    }

    // Members per direction body in the reference layout (the heuristic result). Each body's
    // non-uniformity is divided by it: the measure stays linear in the member choice and is
    // the same yardstick for every objective of a run.
    void setDirectionReference(const Layout& layout) {
        const std::vector<int> variant = variantsOf(layout);
        directionReference_.assign(directions_.size(), 1.0);
        for (int i = 0; i < static_cast<int>(directions_.size()); ++i) {
            directionReference_[static_cast<std::size_t>(i)] = std::max(1, directionTerms(i, variant).count);
        }
    }

    // Direction uniformity of a layout: the mean over the direction bodies of the
    // non-uniformity divided by the reference member count (the layout's own count before a
    // reference is set); NaN when there is no such body.
    double directionUniformityOf(const Layout& layout) const {
        if (directions_.empty()) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        const std::vector<int> variant = variantsOf(layout);
        double total = 0.0;
        for (int i = 0; i < static_cast<int>(directions_.size()); ++i) {
            const DirectionTerms terms = directionTerms(i, variant);
            const double reference = static_cast<std::size_t>(i) < directionReference_.size()
                                         ? directionReference_[static_cast<std::size_t>(i)]
                                         : std::max(1, terms.count);
            total += directionScore(terms) / reference;
        }
        return total / static_cast<double>(directions_.size());
    }

    int groupCount() const {
        return static_cast<int>(groups_.size());
    }

    // Round that the following history records belong to (see TopologyHistoryRecord).
    void setHistoryGroup(const QString& kind, int group) {
        historyGroupKind_ = kind;
        historyGroup_ = group;
    }

    int fixedGroupCount() const {
        return static_cast<int>(fixedGroups_.size());
    }

    const std::vector<FixedGroup>& fixedGroups() const {
        return fixedGroups_;
    }

    // Ground-structure members of the layout followed by the kept members, with their signed
    // forces in the same order.
    std::vector<int> allMembers(const Layout& layout) const {
        std::vector<int> result = layout.members;
        for (const auto& group : fixedGroups_) {
            result.insert(result.end(), group.members.begin(), group.members.end());
        }
        return result;
    }

    std::vector<double> allForces(const std::vector<double>& layoutForces, const std::vector<double>& fixedForces) const {
        std::vector<double> result = layoutForces;
        for (int h = 0; h < fixedGroupCount(); ++h) {
            result.insert(result.end(),
                          fixedGroups_[static_cast<std::size_t>(h)].members.size(),
                          h < static_cast<int>(fixedForces.size()) ? fixedForces[static_cast<std::size_t>(h)] : 0.0);
        }
        return result;
    }

    int selfStressCount(const Layout& layout) const {
        return gt::analysis::topologySelfStressCount(structure_, allMembers(layout), rankTolerance_);
    }

    Layout makeLayout(const std::vector<int>& groups, const std::vector<int>& signs) const {
        std::vector<int> order(groups.size());
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int lhs, int rhs) {
            return groups[static_cast<std::size_t>(lhs)] < groups[static_cast<std::size_t>(rhs)];
        });
        Layout layout;
        for (int position : order) {
            const int g = groups[static_cast<std::size_t>(position)];
            const int sign = signs[static_cast<std::size_t>(position)];
            layout.groups.push_back(g);
            layout.groupSigns.push_back(sign);
            for (int k : groups_[static_cast<std::size_t>(g)]) {
                layout.members.push_back(k);
                layout.memberSigns.push_back(sign);
            }
        }
        return layout;
    }

    double cost(const Layout& layout) const {
        double total = 0.0;
        for (std::size_t p = 0; p < layout.groups.size(); ++p) {
            const double base = groupCost_[static_cast<std::size_t>(layout.groups[p])];
            total += layout.groupSigns[p] < 0 ? base * strutFactor() : base;
        }
        return total;
    }

    double strutFactor() const {
        return std::max(1.0, options_.strutCostFactor);
    }

    double maxForceRatio() const {
        return maxForceRatio_;
    }

    int cutCount() const {
        return cutCount_;
    }

    const std::vector<Vector>& collectedModes() const {
        return collectedModes_;
    }

    // Best self-stress of a fixed layout: maximise the smallest member force (largest cable /
    // new member = 1, kept struts unbounded above) subject to prestress-stability cuts on its
    // mechanisms.
    StressState solveStress(const Layout& layout, double minForce) {
        StressState state;
        const int layoutGroups = static_cast<int>(layout.groups.size());
        const int fixedCount = fixedGroupCount();
        const int supportCount = static_cast<int>(structure_.supports().size());
        bool banded = layoutGroups > 0;
        for (const auto& group : fixedGroups_) {
            banded = banded || group.sign > 0;
        }
        if (!banded) {
            return state;
        }
        const int dofCount = structure_.dofCount();
        const int fixedCol = layoutGroups;
        const int tauCol = fixedCol + fixedCount;
        const int reactionCol = tauCol + 1;
        const int forceCount = layoutGroups + fixedCount;
        std::vector<SparseColumn> columns(static_cast<std::size_t>(reactionCol + supportCount));
        std::vector<double> columnCost(columns.size(), 0.0);
        std::vector<double> lower(columns.size(), 0.0);
        std::vector<double> upper(columns.size(), 1.0);
        std::vector<double> rowLower(static_cast<std::size_t>(dofCount + forceCount), 0.0);
        std::vector<double> rowUpper(static_cast<std::size_t>(dofCount + forceCount), kHighsInf);
        for (int row = 0; row < dofCount; ++row) {
            rowLower[static_cast<std::size_t>(row)] = -equilibriumSlack_;
            rowUpper[static_cast<std::size_t>(row)] = equilibriumSlack_;
        }
        for (int p = 0; p < layoutGroups; ++p) {
            columns[static_cast<std::size_t>(p)] =
                groupColumn(layout.groups[static_cast<std::size_t>(p)], layout.groupSigns[static_cast<std::size_t>(p)]);
        }
        for (int h = 0; h < fixedCount; ++h) {
            columns[static_cast<std::size_t>(fixedCol + h)] = fixedColumn(h);
            if (fixedGroups_[static_cast<std::size_t>(h)].sign < 0) {
                upper[static_cast<std::size_t>(fixedCol + h)] = kHighsInf;
            }
        }
        // t - tau >= 0 for every force.
        for (int col = 0; col < forceCount; ++col) {
            columns[static_cast<std::size_t>(col)].rows.push_back(dofCount + col);
            columns[static_cast<std::size_t>(col)].values.push_back(1.0);
            columns[static_cast<std::size_t>(tauCol)].rows.push_back(dofCount + col);
            columns[static_cast<std::size_t>(tauCol)].values.push_back(-1.0);
        }
        columnCost[static_cast<std::size_t>(tauCol)] = 1.0;
        for (int c = 0; c < supportCount; ++c) {
            columns[static_cast<std::size_t>(reactionCol + c)] = supportColumn(c);
            lower[static_cast<std::size_t>(reactionCol + c)] = -kHighsInf;
            upper[static_cast<std::size_t>(reactionCol + c)] = kHighsInf;
        }

        Highs highs;
        configureQuiet(highs);
        HighsLp lp = makeLp(columns, columnCost, lower, upper, rowLower, rowUpper);
        lp.sense_ = ObjSense::kMaximize;
        highs.passModel(std::move(lp));

        // Cuts first ask for the full margin, which settles the stress inside the stable region.
        // Only cuts at the acceptance level are implied by acceptance, so an infeasible LP is
        // retried at that level before the layout is declared unstabilizable.
        const double acceptLevel = kAcceptFactor * cutMargin_;
        // Forces are capped at 1 but not pushed up to it, and equilibrium holds only up to an
        // absolute slack: a weakest force near that slack is a fake stress made of round-off
        // (scaling it to the target force would expose a huge imbalance), not a self-stress.
        const double tauFloor = std::max({minForce, 1.0e-9, kStressNoiseFactor * equilibriumSlack_});
        double cutLevel = cutMargin_;
        std::vector<HighsInt> cutRows;
        for (int round = 0; round < kMaxStressCutRounds; ++round) {
            highs.run();
            const bool solved = highs.getModelStatus() == HighsModelStatus::kOptimal;
            const double tau = solved ? highs.getSolution().col_value[static_cast<std::size_t>(tauCol)] : 0.0;
            if (!solved || !(tau > tauFloor)) {
                if (cutLevel > acceptLevel && !cutRows.empty()) {
                    cutLevel = acceptLevel;
                    for (HighsInt row : cutRows) {
                        highs.changeCoeff(row, tauCol, -cutLevel);
                    }
                    continue;
                }
                state.feasible = false;
                return state;
            }
            const auto& values = highs.getSolution().col_value;
            state.feasible = true;
            state.minForce = tau;
            state.groupForces.assign(static_cast<std::size_t>(layoutGroups), 0.0);
            state.forces.clear();
            for (int p = 0; p < layoutGroups; ++p) {
                const double force = layout.groupSigns[static_cast<std::size_t>(p)] * values[static_cast<std::size_t>(p)];
                state.groupForces[static_cast<std::size_t>(p)] = force;
                state.forces.insert(state.forces.end(),
                                    groups_[static_cast<std::size_t>(layout.groups[static_cast<std::size_t>(p)])].size(),
                                    force);
            }
            state.fixedForces.assign(static_cast<std::size_t>(fixedCount), 0.0);
            for (int h = 0; h < fixedCount; ++h) {
                state.fixedForces[static_cast<std::size_t>(h)] =
                    fixedGroups_[static_cast<std::size_t>(h)].sign * values[static_cast<std::size_t>(fixedCol + h)];
            }
            state.reactions.assign(static_cast<std::size_t>(supportCount), 0.0);
            for (int c = 0; c < supportCount; ++c) {
                state.reactions[static_cast<std::size_t>(c)] = values[static_cast<std::size_t>(reactionCol + c)];
            }
            state.assessment = gt::analysis::assessTopologyPrestressStability(structure_,
                                                                              allMembers(layout),
                                                                              allForces(state.forces, state.fixedForces),
                                                                              state.reactions,
                                                                              kAcceptFactor * cutMargin_ * tau,
                                                                              rankTolerance_,
                                                                              4);
            if (state.assessment.stable) {
                state.stable = true;
                return state;
            }
            // phi^T K_G phi = sum_g f_g sum_{k in g} phi^T H_k phi + sum_c r_c phi^T H_c phi >= level * tau
            for (const Vector& mode : state.assessment.weakModes) {
                std::vector<HighsInt> index;
                std::vector<double> value;
                for (int p = 0; p < layoutGroups; ++p) {
                    const double curvature = groupCurvature(layout.groups[static_cast<std::size_t>(p)], mode);
                    if (curvature != 0.0) {
                        index.push_back(p);
                        value.push_back(layout.groupSigns[static_cast<std::size_t>(p)] * curvature);
                    }
                }
                appendFixedCurvatures(mode, fixedCol, &index, &value);
                appendSupportCurvatures(mode, reactionCol, &index, &value);
                index.push_back(tauCol);
                value.push_back(-cutLevel);
                cutRows.push_back(highs.getNumRow());
                highs.addRow(0.0, kHighsInf, static_cast<HighsInt>(index.size()), index.data(), value.data());
                state.weakModes.push_back(mode);
                collectedModes_.push_back(mode);
                ++cutCount_;
            }
        }
        state.stable = false;
        return state;
    }

    // Reweighted-l1 sparsification over all candidate groups with lazy stability cuts.
    std::vector<Candidate> sparsify() {
        const int count = groupCount();
        const int supportCount = static_cast<int>(structure_.supports().size());
        const int dofCount = structure_.dofCount();
        const int bodyCount = static_cast<int>(structure_.bodies().size());
        const bool struts = options_.allowStrutMembers;
        const int strutOffset = count;
        const int reactionOffset = struts ? 2 * count : count;
        const int fixedOffset = reactionOffset + supportCount;

        // Participation rows: every body (node) carries at least unit force in its new members
        // and kept cables. Kept struts do not count: the end of a compressed strut needs other
        // members to balance it, so every acceptable layout passes this normalization (scaled),
        // strut ends cannot stay bare, and parts already stressed by kept cables need no new
        // members.
        std::vector<std::map<int, int>> candidateAt(static_cast<std::size_t>(bodyCount));
        for (int b = 0; b < bodyCount; ++b) {
            for (const auto& [g, members] : groupIncidence_[static_cast<std::size_t>(b)]) {
                candidateAt[static_cast<std::size_t>(b)][g] += members;
            }
        }
        struct ParticipationRow {
            std::map<int, int> candidates;  // candidate group -> incident members
            std::map<int, int> kept;        // kept cable group -> incident members
        };
        std::vector<ParticipationRow> participation;
        for (int b = 0; b < bodyCount; ++b) {
            ParticipationRow row{candidateAt[static_cast<std::size_t>(b)], {}};
            for (const auto& [h, members] : fixedIncidence_[static_cast<std::size_t>(b)]) {
                if (fixedGroups_[static_cast<std::size_t>(h)].sign > 0) {
                    row.kept[h] += members;
                }
            }
            participation.push_back(std::move(row));
        }
        const int participationCount = static_cast<int>(participation.size());

        std::vector<SparseColumn> columns(static_cast<std::size_t>(fixedOffset + fixedGroupCount()));
        std::vector<double> lower(columns.size(), 0.0);
        std::vector<double> upper(columns.size(), kHighsInf);
        for (int g = 0; g < count; ++g) {
            for (int variant = 0; variant < (struts ? 2 : 1); ++variant) {
                columns[static_cast<std::size_t>(variant == 0 ? g : strutOffset + g)] = groupColumn(g, variant == 0 ? 1 : -1);
            }
        }
        for (int c = 0; c < supportCount; ++c) {
            columns[static_cast<std::size_t>(reactionOffset + c)] = supportColumn(c);
            lower[static_cast<std::size_t>(reactionOffset + c)] = -kHighsInf;
        }
        // Kept members carry their force at no cost (struts compressed, cables tensioned).
        for (int h = 0; h < fixedGroupCount(); ++h) {
            columns[static_cast<std::size_t>(fixedOffset + h)] = fixedColumn(h);
        }
        for (int r = 0; r < participationCount; ++r) {
            const ParticipationRow& row = participation[static_cast<std::size_t>(r)];
            for (const auto& [g, members] : row.candidates) {
                for (int variant = 0; variant < (struts ? 2 : 1); ++variant) {
                    auto& column = columns[static_cast<std::size_t>(variant == 0 ? g : strutOffset + g)];
                    column.rows.push_back(dofCount + r);
                    column.values.push_back(static_cast<double>(members));
                }
            }
            for (const auto& [h, members] : row.kept) {
                columns[static_cast<std::size_t>(fixedOffset + h)].rows.push_back(dofCount + r);
                columns[static_cast<std::size_t>(fixedOffset + h)].values.push_back(static_cast<double>(members));
            }
        }
        std::vector<double> rowLower(static_cast<std::size_t>(dofCount + participationCount), 1.0);
        std::vector<double> rowUpper(static_cast<std::size_t>(dofCount + participationCount), kHighsInf);
        for (int row = 0; row < dofCount; ++row) {
            rowLower[static_cast<std::size_t>(row)] = -equilibriumSlack_;
            rowUpper[static_cast<std::size_t>(row)] = equilibriumSlack_;
        }

        std::vector<double> baseCost(columns.size(), 0.0);
        for (int g = 0; g < count; ++g) {
            baseCost[static_cast<std::size_t>(g)] = groupCost_[static_cast<std::size_t>(g)];
            if (struts) {
                baseCost[static_cast<std::size_t>(strutOffset + g)] = groupCost_[static_cast<std::size_t>(g)] * strutFactor();
            }
        }

        Highs highs;
        configureQuiet(highs);
        highs.passModel(makeLp(columns, baseCost, lower, upper, rowLower, rowUpper));

        std::vector<Candidate> found;
        std::set<std::vector<int>> seen;
        std::mt19937 random(20261008u);
        std::normal_distribution<double> noise(0.0, 0.5);
        QElapsedTimer clock;
        clock.start();
        std::vector<HighsInt> allColumns(static_cast<std::size_t>(reactionOffset));
        std::iota(allColumns.begin(), allColumns.end(), 0);
        bool solvedOnce = false;
        // One reweighting sequence from the given column costs; false when the LP is infeasible.
        const auto runSequence = [&](const std::vector<double>& runCost, const QString& label) {
            highs.changeColsCost(static_cast<HighsInt>(allColumns.size()), allColumns.data(), runCost.data());
            const HighsInt firstSequenceRow = highs.getNumRow();
            std::vector<double> sequenceCost = runCost;
            // An empty layout is a valid answer when the kept members are already stable.
            std::optional<Layout> previous;
            bool previousStable = false;
            // The cuts are homogeneous in the forces, so the LP may answer them by scaling up the
            // same unstable layout; then its members are made dearer for this sequence.
            const auto penalize = [&](const Layout& layout) {
                for (std::size_t p = 0; p < layout.groups.size(); ++p) {
                    const int col = layout.groupSigns[p] > 0 ? layout.groups[p] : strutOffset + layout.groups[p];
                    sequenceCost[static_cast<std::size_t>(col)] *= kRepeatPenalty;
                }
                highs.changeColsCost(static_cast<HighsInt>(allColumns.size()), allColumns.data(), sequenceCost.data());
            };
            for (int iteration = 0; iteration < kMaxSparseIterations; ++iteration) {
                throwIfStopped(options_,
                               QStringLiteral("sparse_lp"),
                               QStringLiteral("Sparse self-stress search, %1 iteration %2 (%3 layouts)...")
                                   .arg(label)
                                   .arg(iteration + 1)
                                   .arg(found.size()));
                highs.run();
                if (highs.getModelStatus() != HighsModelStatus::kOptimal) {
                    if (!solvedOnce && fixedGroupCount() > 0) {
                        throw std::runtime_error(
                            options_.allowStrutMembers
                                ? "No self-stress among the candidate members compresses every kept strut and tensions every kept cable."
                                : "No tension-only self-stress among the candidate members compresses every kept strut and tensions every kept cable (add anchors, allow struts between bodies or check the strut layout).");
                    }
                    if (!solvedOnce) {
                        throw std::runtime_error(
                            options_.allowStrutMembers
                                ? "No self-stress exists among the candidate members: the bodies cannot be connected into a self-equilibrated system."
                                : "No tension-only self-stress exists among the candidate members: the body layout cannot be stressed by cables alone (allow struts, add anchors or move bodies so that they interlock).");
                    }
                    if (iteration > 0 && highs.getNumRow() > firstSequenceRow) {
                        // This sequence's cuts over-constrain the heuristic (e.g. compressed kept
                        // struts outweigh every cable): drop them so later runs stay feasible.
                        highs.deleteRows(firstSequenceRow, highs.getNumRow() - 1);
                    }
                    return iteration > 0;
                }
                solvedOnce = true;
                const std::vector<double> values = highs.getSolution().col_value;
                double maxValue = 0.0;
                for (int col = 0; col < reactionOffset; ++col) {
                    maxValue = std::max(maxValue, values[static_cast<std::size_t>(col)]);
                }
                std::vector<int> selected;
                std::vector<int> signs;
                // Values near the equilibrium slack are round-off, not members (they carry no real stress).
                const double threshold = std::max({options_.nonzeroForceTolerance, 1.0e-9, kStressNoiseFactor * equilibriumSlack_}) * maxValue;
                for (int g = 0; g < count; ++g) {
                    const double tension = values[static_cast<std::size_t>(g)];
                    const double compression = struts ? values[static_cast<std::size_t>(strutOffset + g)] : 0.0;
                    const double net = tension - compression;
                    if (std::abs(net) > threshold) {
                        selected.push_back(g);
                        signs.push_back(net > 0.0 ? 1 : -1);
                    }
                }
                const Layout layout = makeLayout(selected, signs);
                if (previous && sameLayout(layout, *previous)) {
                    if (previousStable) {
                        break;  // reweighting has settled
                    }
                    penalize(layout);
                    continue;
                }
                previous = layout;

                std::vector<int> key = layout.groups;
                for (std::size_t p = 0; p < layout.groupSigns.size(); ++p) {
                    key[p] = layout.groupSigns[p] > 0 ? key[p] : -key[p] - 1;
                }
                const bool isNew = seen.insert(key).second;
                StressState stress = solveStress(layout, 0.0);
                if (isNew) {
                    recordHistory(stress.feasible && stress.stable ? QStringLiteral("stable_layout")
                                                                  : QStringLiteral("sparse_lp"),
                                  layout,
                                  stress,
                                  cost(layout));
                }

                previousStable = stress.feasible && stress.stable;
                if (!previousStable) {
                    // Make the global LP prefer groups that block or stiffen the weak modes.
                    const auto modes = stress.weakModes.empty() ? stress.assessment.weakModes : stress.weakModes;
                    if (modes.empty()) {
                        penalize(layout);
                        continue;
                    }
                    for (std::size_t m = 0; m < modes.size() && m < 6; ++m) {
                        addSparseCut(highs, modes[m], strutOffset, reactionOffset);
                    }
                    continue;
                }
                if (isNew) {
                    Candidate candidate;
                    candidate.layout = layout;
                    candidate.stress = stress;
                    candidate.cost = cost(layout);
                    candidate.historyIndex = static_cast<int>(history_->size()) - 1;
                    found.push_back(candidate);
                }

                // Reweighting towards fewer members: w_g = c_g / (t_g / max t + floor).
                std::vector<double> newCost(sequenceCost.size());
                for (int col = 0; col < reactionOffset; ++col) {
                    const double normalized = maxValue > 0.0 ? values[static_cast<std::size_t>(col)] / maxValue : 0.0;
                    newCost[static_cast<std::size_t>(col)] = sequenceCost[static_cast<std::size_t>(col)] / (normalized + kReweightFloor);
                }
                highs.changeColsCost(static_cast<HighsInt>(allColumns.size()), allColumns.data(), newCost.data());
            }
            return true;
        };

        const std::vector<double> plainCost(baseCost.begin(), baseCost.begin() + reactionOffset);
        // Run 0 uses the plain costs; later runs perturb them (deterministically) so that
        // reweighting settles in different sparse vertices.
        for (int run = 0; run <= kSparseRestarts; ++run) {
            if (run > 0 && clock.elapsed() > kSparseRestartBudgetMs) {
                break;
            }
            setHistoryGroup(QStringLiteral("run"), run + 1);
            std::vector<double> runCost = plainCost;
            if (run > 0) {
                for (double& value : runCost) {
                    value *= std::exp(noise(random));
                }
            }
            runSequence(runCost, QStringLiteral("run %1").arg(run + 1));
        }

        // Force-band repair: a layout whose weakest members carry less than 1/maxForceRatio of
        // the largest force is a poor design even when stable. Forbid those groups and search
        // again until some layout fits the band.
        const double bandMin = 1.0 / maxForceRatio_;
        for (int repair = 0; repair < kBandRepairRounds; ++repair) {
            const Candidate* weakest = nullptr;
            bool inBand = false;
            for (const auto& candidate : found) {
                if (candidate.stress.minForce >= bandMin * (1.0 - 1.0e-9)) {
                    inBand = true;
                    break;
                }
                if (weakest == nullptr || candidate.cost < weakest->cost) {
                    weakest = &candidate;
                }
            }
            if (inBand || weakest == nullptr) {
                break;
            }
            std::vector<HighsInt> forbidden;
            for (std::size_t p = 0; p < weakest->layout.groups.size(); ++p) {
                if (std::abs(weakest->stress.groupForces[p]) < bandMin) {
                    const int g = weakest->layout.groups[p];
                    forbidden.push_back(weakest->layout.groupSigns[p] > 0 ? g : strutOffset + g);
                }
            }
            if (forbidden.empty()) {
                break;
            }
            const std::vector<double> zeros(forbidden.size(), 0.0);
            highs.changeColsBounds(static_cast<HighsInt>(forbidden.size()), forbidden.data(), zeros.data(), zeros.data());
            const std::size_t before = found.size();
            setHistoryGroup(QStringLiteral("repair"), repair + 1);
            if (!runSequence(plainCost, QStringLiteral("force-band repair %1").arg(repair + 1)) && found.size() == before) {
                const std::vector<double> unbounded(forbidden.size(), kHighsInf);
                highs.changeColsBounds(static_cast<HighsInt>(forbidden.size()), forbidden.data(), zeros.data(), unbounded.data());
                break;
            }
        }
        return found;
    }

    // Removes groups one at a time while a stable self-stress (within the force band) remains.
    // Each removal costs at least one self-stress state, so a layout with a single state is
    // irreducible.
    Candidate prune(Candidate current, double minForce, const QElapsedTimer& clock, qint64 deadlineMs) {
        recordHistory(QStringLiteral("prune_start"), current.layout, current.stress, current.cost);
        bool changed = true;
        while (changed && clock.elapsed() < deadlineMs) {
            changed = false;
            if (selfStressCount(current.layout) <= 1) {
                break;
            }
            std::vector<int> order(current.layout.groups.size());
            std::iota(order.begin(), order.end(), 0);
            std::sort(order.begin(), order.end(), [&](int lhs, int rhs) {
                return std::abs(current.stress.groupForces[static_cast<std::size_t>(lhs)])
                       < std::abs(current.stress.groupForces[static_cast<std::size_t>(rhs)]);
            });
            std::vector<int> removalOrder;
            for (int position : order) {
                removalOrder.push_back(current.layout.groups[static_cast<std::size_t>(position)]);
            }
            for (int group : removalOrder) {
                if (clock.elapsed() >= deadlineMs) {
                    break;
                }
                throwIfStopped(options_,
                               QStringLiteral("prune"),
                               QStringLiteral("Pruning redundant members (%1 members)...").arg(current.layout.members.size()));
                std::vector<int> groups;
                std::vector<int> signs;
                for (std::size_t p = 0; p < current.layout.groups.size(); ++p) {
                    if (current.layout.groups[p] != group) {
                        groups.push_back(current.layout.groups[p]);
                        signs.push_back(current.layout.groupSigns[p]);
                    }
                }
                if (groups.size() == current.layout.groups.size()) {
                    continue;
                }
                const Layout trial = makeLayout(groups, signs);
                StressState stress = solveStress(trial, minForce);
                if (stress.feasible && stress.stable) {
                    current.layout = trial;
                    current.stress = stress;
                    current.cost = cost(trial);
                    TopologyHistoryRecord& record = recordHistory(QStringLiteral("prune_remove"), trial, stress, current.cost);
                    record.removedCandidateIndex =
                        structure_.members()[static_cast<std::size_t>(groups_[static_cast<std::size_t>(group)].front())].candidateIndex;
                    changed = true;
                }
            }
        }
        return current;
    }

    // Largest |value| of kept forces and support reactions over the MILP's continuous
    // relaxation (members in [0, ratio], kept cables in [1, ratio], kept struts >= 1,
    // equilibrium), solved on first use; +inf when unbounded (e.g. redundant supports).
    class ForceBounds {
    public:
        ForceBounds(const TopologySearch& search, double ratio)
            : search_(search)
            , ratio_(ratio) {
            const int fixedCount = search_.fixedGroupCount();
            const int supportCount = static_cast<int>(search_.structure_.supports().size());
            fixedUpper_.assign(static_cast<std::size_t>(fixedCount), std::numeric_limits<double>::quiet_NaN());
            reactionBound_.assign(static_cast<std::size_t>(supportCount), std::numeric_limits<double>::quiet_NaN());
            for (int h = 0; h < fixedCount; ++h) {
                if (search_.fixedGroups_[static_cast<std::size_t>(h)].sign > 0) {
                    fixedUpper_[static_cast<std::size_t>(h)] = ratio_;
                } else {
                    ++strutCount_;
                }
            }
        }

        double fixedUpper(int fixedGroup) {
            double& bound = fixedUpper_[static_cast<std::size_t>(fixedGroup)];
            if (std::isnan(bound)) {
                // With many strut groups one LP bounds them all by their sum.
                if (strutCount_ > kIndividualStrutBounds) {
                    if (std::isnan(strutSum_)) {
                        std::vector<std::pair<int, double>> objective;
                        for (int h = 0; h < search_.fixedGroupCount(); ++h) {
                            if (search_.fixedGroups_[static_cast<std::size_t>(h)].sign < 0) {
                                objective.push_back({fixedOffset() + h, 1.0});
                            }
                        }
                        strutSum_ = maximize(objective);
                    }
                    bound = strutSum_;
                } else {
                    bound = maximize({{fixedOffset() + fixedGroup, 1.0}});
                }
            }
            return bound;
        }

        double reactionBound(int support) {
            double& bound = reactionBound_[static_cast<std::size_t>(support)];
            if (std::isnan(bound)) {
                bound = std::max({0.0,
                                  maximize({{reactionOffset() + support, 1.0}}),
                                  maximize({{reactionOffset() + support, -1.0}})});
            }
            return bound;
        }

    private:
        int variants() const {
            return search_.options_.allowStrutMembers ? 2 : 1;
        }
        int fixedOffset() const {
            return variants() * search_.groupCount();
        }
        int reactionOffset() const {
            return fixedOffset() + search_.fixedGroupCount();
        }

        double maximize(const std::vector<std::pair<int, double>>& objective) {
            const int count = search_.groupCount();
            const int fixedCount = search_.fixedGroupCount();
            const int supportCount = static_cast<int>(search_.structure_.supports().size());
            const int columnCount = reactionOffset() + supportCount;
            if (!built_) {
                built_ = true;
                std::vector<SparseColumn> columns(static_cast<std::size_t>(columnCount));
                std::vector<double> lower(columns.size(), 0.0);
                std::vector<double> upper(columns.size(), ratio_);
                for (int variant = 0; variant < variants(); ++variant) {
                    for (int g = 0; g < count; ++g) {
                        columns[static_cast<std::size_t>(variant * count + g)] = search_.groupColumn(g, variant == 0 ? 1 : -1);
                    }
                }
                for (int h = 0; h < fixedCount; ++h) {
                    columns[static_cast<std::size_t>(fixedOffset() + h)] = search_.fixedColumn(h);
                    lower[static_cast<std::size_t>(fixedOffset() + h)] = 1.0;
                    if (search_.fixedGroups_[static_cast<std::size_t>(h)].sign < 0) {
                        upper[static_cast<std::size_t>(fixedOffset() + h)] = kHighsInf;
                    }
                }
                for (int c = 0; c < supportCount; ++c) {
                    columns[static_cast<std::size_t>(reactionOffset() + c)] = search_.supportColumn(c);
                    lower[static_cast<std::size_t>(reactionOffset() + c)] = -kHighsInf;
                    upper[static_cast<std::size_t>(reactionOffset() + c)] = kHighsInf;
                }
                const int dofCount = search_.structure_.dofCount();
                const std::vector<double> rowLower(static_cast<std::size_t>(dofCount), -search_.equilibriumSlack_ * ratio_);
                const std::vector<double> rowUpper(static_cast<std::size_t>(dofCount), search_.equilibriumSlack_ * ratio_);
                configureQuiet(highs_);
                highs_.passModel(makeLp(columns, std::vector<double>(columns.size(), 0.0), lower, upper, rowLower, rowUpper));
                highs_.changeObjectiveSense(ObjSense::kMaximize);
            }
            std::vector<double> cost(static_cast<std::size_t>(columnCount), 0.0);
            for (const auto& [column, weight] : objective) {
                cost[static_cast<std::size_t>(column)] = weight;
            }
            std::vector<HighsInt> all(static_cast<std::size_t>(columnCount));
            std::iota(all.begin(), all.end(), 0);
            highs_.changeColsCost(static_cast<HighsInt>(all.size()), all.data(), cost.data());
            highs_.run();
            const HighsModelStatus status = highs_.getModelStatus();
            if (status == HighsModelStatus::kInfeasible) {
                return 0.0;  // the MILP is infeasible as well; any bound will do
            }
            return status == HighsModelStatus::kOptimal ? highs_.getInfo().objective_function_value
                                                        : std::numeric_limits<double>::infinity();
        }

        const TopologySearch& search_;
        double ratio_ = 1.0;
        int strutCount_ = 0;
        double strutSum_ = std::numeric_limits<double>::quiet_NaN();
        std::vector<double> fixedUpper_;
        std::vector<double> reactionBound_;
        bool built_ = false;
        Highs highs_;
    };

    // The MILP stage over groups with lazily added mechanism cuts: the selected objectives
    // (TopologyFindingOptions) with at most as many members as the incumbent (the heuristic
    // result). Returns true when a layout better than the incumbent was found (resultOut).
    // The MILP value bounds the objective of every layout from below (it only knows part of
    // the stability conditions); evaluated layouts give exact values, so the incumbent is
    // proven optimal once it reaches the bound or no better layout remains.
    bool solveMinimal(const Candidate& incumbent,
                      const std::vector<Vector>& knownModes,
                      double timeLimitSeconds,
                      Candidate* resultOut,
                      bool* provenOptimalOut) {
        *provenOptimalOut = false;
        const int count = groupCount();
        const int supportCount = static_cast<int>(structure_.supports().size());
        const int dofCount = structure_.dofCount();
        const int bodyCount = static_cast<int>(structure_.bodies().size());
        const bool struts = options_.allowStrutMembers;
        const int variants = struts ? 2 : 1;
        // Columns: forces [variant][g], binaries [variant][g], reactions, kept forces.
        const int forceOffset = 0;
        const int binaryOffset = variants * count;
        const int reactionOffset = 2 * variants * count;
        const int fixedOffset = reactionOffset + supportCount;
        const double ratio = maxForceRatio_;
        if (directionReference_.size() != directions_.size()) {
            setDirectionReference(incumbent.layout);
        }
        // Objectives (each normalized by the incumbent's value; weights only with several).
        const bool useUniformity = options_.objectiveForceUniformity;
        const bool useDirection = options_.objectiveDirectionUniformity && !directions_.empty();
        const bool useCost = options_.objectiveCost || (!useUniformity && !useDirection);
        const int objectiveCount = (useCost ? 1 : 0) + (useUniformity ? 1 : 0) + (useDirection ? 1 : 0);
        const auto weightOf = [objectiveCount](double weight) { return objectiveCount > 1 ? std::max(0.0, weight) : 1.0; };
        const double costWeight = useCost ? weightOf(options_.objectiveCostWeight) : 0.0;
        const double uniformityWeight = useUniformity ? weightOf(options_.objectiveForceUniformityWeight) : 0.0;
        const double directionWeight = useDirection ? weightOf(options_.objectiveDirectionUniformityWeight) : 0.0;
        const double costRef = std::max(cost(incumbent.layout), 1.0e-9);
        const double uniformityRef = incumbent.stress.minForce > 0.0 ? std::max(1.0, 1.0 / incumbent.stress.minForce) : ratio;
        const double directionRef = useDirection ? std::max(directionUniformityOf(incumbent.layout), kDirectionFloor) : 1.0;
        const auto objectiveOf = [&](const Layout& layout, const StressState& stress) {
            double value = 0.0;
            if (useCost) {
                value += costWeight * cost(layout) / costRef;
            }
            if (useUniformity) {
                value += uniformityWeight * (stress.minForce > 0.0 ? 1.0 / stress.minForce : 10.0 * ratio) / uniformityRef;
            }
            if (useDirection) {
                value += directionWeight * directionUniformityOf(layout) / directionRef;
            }
            return value;
        };
        const double objectiveTolerance = 1.0e-6 * std::max(1.0, costWeight + uniformityWeight + directionWeight);
        // Direction uniformity: per direction body i and part p two lids, r_ip >= every lean
        // and q_ip >= every |axis term| (each bar is linear in x). Minimizing pushes each lid
        // onto its tallest bar, so 2 r + q is exact at every layout.
        const int directionBodies = useDirection ? static_cast<int>(directions_.size()) : 0;
        std::vector<int> lidStart(static_cast<std::size_t>(directionBodies), 0);
        int lidCount = 0;
        for (int i = 0; i < directionBodies; ++i) {
            lidStart[static_cast<std::size_t>(i)] = lidCount;
            lidCount += 2 * static_cast<int>(directions_[static_cast<std::size_t>(i)].fixed.lean.size() / kDirectionSamples);
        }
        const int uniformityCol = fixedOffset + fixedGroupCount();
        const int directionCol = uniformityCol + (useUniformity ? 1 : 0);
        const int columnCount = directionCol + lidCount;

        std::vector<SparseColumn> columns(static_cast<std::size_t>(columnCount));
        std::vector<double> columnCost(static_cast<std::size_t>(columnCount), 0.0);
        std::vector<double> lower(static_cast<std::size_t>(columnCount), 0.0);
        std::vector<double> upper(static_cast<std::size_t>(columnCount), ratio);
        std::vector<double> rowLower;
        std::vector<double> rowUpper;
        // Equilibrium rows (forces up to `ratio`).
        rowLower.assign(static_cast<std::size_t>(dofCount), -equilibriumSlack_ * ratio);
        rowUpper.assign(static_cast<std::size_t>(dofCount), equilibriumSlack_ * ratio);
        auto addRowBounds = [&](double lo, double hi) {
            rowLower.push_back(lo);
            rowUpper.push_back(hi);
            return static_cast<HighsInt>(rowLower.size()) - 1;
        };
        for (int variant = 0; variant < variants; ++variant) {
            for (int g = 0; g < count; ++g) {
                const int forceCol = forceOffset + variant * count + g;
                const int binaryCol = binaryOffset + variant * count + g;
                columns[static_cast<std::size_t>(forceCol)] = groupColumn(g, variant == 0 ? 1 : -1);
                // x <= t <= ratio * x
                const HighsInt lowRow = addRowBounds(0.0, kHighsInf);
                columns[static_cast<std::size_t>(forceCol)].rows.push_back(lowRow);
                columns[static_cast<std::size_t>(forceCol)].values.push_back(1.0);
                columns[static_cast<std::size_t>(binaryCol)].rows.push_back(lowRow);
                columns[static_cast<std::size_t>(binaryCol)].values.push_back(-1.0);
                const HighsInt highRow = addRowBounds(-kHighsInf, 0.0);
                columns[static_cast<std::size_t>(forceCol)].rows.push_back(highRow);
                columns[static_cast<std::size_t>(forceCol)].values.push_back(1.0);
                columns[static_cast<std::size_t>(binaryCol)].rows.push_back(highRow);
                columns[static_cast<std::size_t>(binaryCol)].values.push_back(-ratio);
                upper[static_cast<std::size_t>(binaryCol)] = 1.0;
                columnCost[static_cast<std::size_t>(binaryCol)] =
                    costWeight * groupCost_[static_cast<std::size_t>(g)] * (variant == 0 ? 1.0 : strutFactor()) / costRef;
            }
        }
        if (struts) {
            for (int g = 0; g < count; ++g) {
                const HighsInt row = addRowBounds(-kHighsInf, 1.0);
                for (int variant = 0; variant < 2; ++variant) {
                    const int binaryCol = binaryOffset + variant * count + g;
                    columns[static_cast<std::size_t>(binaryCol)].rows.push_back(row);
                    columns[static_cast<std::size_t>(binaryCol)].values.push_back(1.0);
                }
            }
        }
        // Participation: a free body needs two members to be in equilibrium (kept ones count).
        for (int b = 0; b < bodyCount; ++b) {
            const int required = (structure_.bodies()[static_cast<std::size_t>(b)].supported ? 1 : 2)
                                 - fixedMemberCount_[static_cast<std::size_t>(b)];
            if (required <= 0) {
                continue;
            }
            const HighsInt row = addRowBounds(static_cast<double>(required), kHighsInf);
            for (const auto& [g, members] : groupIncidence_[static_cast<std::size_t>(b)]) {
                for (int variant = 0; variant < variants; ++variant) {
                    const int binaryCol = binaryOffset + variant * count + g;
                    columns[static_cast<std::size_t>(binaryCol)].rows.push_back(row);
                    columns[static_cast<std::size_t>(binaryCol)].values.push_back(static_cast<double>(members));
                }
            }
        }
        for (int c = 0; c < supportCount; ++c) {
            columns[static_cast<std::size_t>(reactionOffset + c)] = supportColumn(c);
            lower[static_cast<std::size_t>(reactionOffset + c)] = -kHighsInf;
            upper[static_cast<std::size_t>(reactionOffset + c)] = kHighsInf;
        }
        // Kept cables inside the band [1, ratio]; kept struts compressed by at least 1.
        for (int h = 0; h < fixedGroupCount(); ++h) {
            columns[static_cast<std::size_t>(fixedOffset + h)] = fixedColumn(h);
            lower[static_cast<std::size_t>(fixedOffset + h)] = 1.0;
            upper[static_cast<std::size_t>(fixedOffset + h)] = fixedGroups_[static_cast<std::size_t>(h)].sign > 0 ? ratio : kHighsInf;
        }
        // At most as many members as the incumbent.
        {
            const HighsInt row = addRowBounds(-kHighsInf, static_cast<double>(incumbent.layout.members.size()));
            for (int g = 0; g < count; ++g) {
                for (int variant = 0; variant < variants; ++variant) {
                    const int binaryCol = binaryOffset + variant * count + g;
                    columns[static_cast<std::size_t>(binaryCol)].rows.push_back(row);
                    columns[static_cast<std::size_t>(binaryCol)].values.push_back(
                        static_cast<double>(groups_[static_cast<std::size_t>(g)].size()));
                }
            }
        }
        // Force uniformity: M >= every banded force (forces have a minimum of 1, so M is the
        // max/min ratio; unselected forces are 0).
        if (useUniformity) {
            lower[static_cast<std::size_t>(uniformityCol)] = 1.0;
            upper[static_cast<std::size_t>(uniformityCol)] = ratio;
            columnCost[static_cast<std::size_t>(uniformityCol)] = uniformityWeight / uniformityRef;
            const auto bound = [&](int forceColumn) {
                const HighsInt row = addRowBounds(-kHighsInf, 0.0);
                columns[static_cast<std::size_t>(forceColumn)].rows.push_back(row);
                columns[static_cast<std::size_t>(forceColumn)].values.push_back(1.0);
                columns[static_cast<std::size_t>(uniformityCol)].rows.push_back(row);
                columns[static_cast<std::size_t>(uniformityCol)].values.push_back(-1.0);
            };
            for (int col = forceOffset; col < binaryOffset; ++col) {
                bound(col);
            }
            for (int h = 0; h < fixedGroupCount(); ++h) {
                if (fixedGroups_[static_cast<std::size_t>(h)].sign > 0) {
                    bound(fixedOffset + h);
                }
            }
        }
        // Direction uniformity lids; the objective takes the mean over the bodies of
        // (2 r + q) / reference count.
        const double directionShare = directionBodies > 0 ? directionWeight / (directionRef * directionBodies) : 0.0;
        for (int i = 0; i < directionBodies; ++i) {
            const DirectionBody& entry = directions_[static_cast<std::size_t>(i)];
            const int parts = static_cast<int>(entry.fixed.lean.size() / kDirectionSamples);
            const double reference = directionReference_[static_cast<std::size_t>(i)];
            for (int part = 0; part < parts; ++part) {
                const int leanCol = directionCol + lidStart[static_cast<std::size_t>(i)] + 2 * part;
                const int spreadCol = leanCol + 1;
                for (int column : {leanCol, spreadCol}) {
                    lower[static_cast<std::size_t>(column)] = 0.0;
                    upper[static_cast<std::size_t>(column)] = kHighsInf;
                }
                columnCost[static_cast<std::size_t>(leanCol)] = 2.0 * directionShare / reference;
                columnCost[static_cast<std::size_t>(spreadCol)] = directionShare / reference;
                // r >= kept lean + sum_g lean_g x_g on every sample direction (struts push).
                for (int n = 0; n < kDirectionSamples; ++n) {
                    const std::size_t at = static_cast<std::size_t>(part * kDirectionSamples + n);
                    const HighsInt row = addRowBounds(entry.fixed.lean[at], kHighsInf);
                    columns[static_cast<std::size_t>(leanCol)].rows.push_back(row);
                    columns[static_cast<std::size_t>(leanCol)].values.push_back(1.0);
                    for (const DirectionGroup& group : entry.groups) {
                        const double coefficient = group.terms.lean[at];
                        if (coefficient == 0.0) {
                            continue;
                        }
                        for (int variant = 0; variant < variants; ++variant) {
                            const int binaryCol = binaryOffset + variant * count + group.group;
                            columns[static_cast<std::size_t>(binaryCol)].rows.push_back(row);
                            columns[static_cast<std::size_t>(binaryCol)].values.push_back(variant == 0 ? -coefficient : coefficient);
                        }
                    }
                }
                // q >= +-(kept axis term + sum_g axis_g x_g) on every axis.
                for (int n = 0; n < kDirectionAxes; ++n) {
                    const std::size_t at = static_cast<std::size_t>(part * kDirectionAxes + n);
                    for (double side : {1.0, -1.0}) {
                        const HighsInt row = addRowBounds(side * entry.fixed.axis[at], kHighsInf);
                        columns[static_cast<std::size_t>(spreadCol)].rows.push_back(row);
                        columns[static_cast<std::size_t>(spreadCol)].values.push_back(1.0);
                        for (const DirectionGroup& group : entry.groups) {
                            const double coefficient = group.terms.axis[at];
                            if (coefficient == 0.0) {
                                continue;
                            }
                            for (int variant = 0; variant < variants; ++variant) {
                                const int binaryCol = binaryOffset + variant * count + group.group;
                                columns[static_cast<std::size_t>(binaryCol)].rows.push_back(row);
                                columns[static_cast<std::size_t>(binaryCol)].values.push_back(-side * coefficient);
                            }
                        }
                    }
                }
            }
        }

        HighsLp lp = makeLp(columns, columnCost, lower, upper, rowLower, rowUpper);
        lp.integrality_.assign(static_cast<std::size_t>(columnCount), HighsVarType::kContinuous);
        for (int col = binaryOffset; col < reactionOffset; ++col) {
            lp.integrality_[static_cast<std::size_t>(col)] = HighsVarType::kInteger;
        }

        Highs highs;
        configureQuiet(highs);
        highs.setOptionValue("mip_rel_gap", 1.0e-6);
        highs.passModel(std::move(lp));

        // A mechanism cut only binds layouts in which the mode stays a mechanism: a selected
        // blocking member must switch it off whatever the forces, so its coefficient is a big-M
        // over the bounds of every continuous variable (compressed members and reactions can
        // make phi^T K_G phi of a blocked mode arbitrarily negative). A mode involving an
        // unbounded variable gets no cut; no-good and superset cuts still exclude its layouts.
        ForceBounds bounds(*this, ratio);
        // Accepted layouts keep kAcceptFactor of the margin (forces scaled to a minimum of 1).
        const double cutLevel = kAcceptFactor * cutMargin_;
        auto addModeCut = [&](const Vector& mode) {
            if (fixedBlocks(mode)) {
                return;
            }
            std::vector<HighsInt> index;
            std::vector<double> value;
            std::vector<HighsInt> blockingColumns;
            double bigM = cutLevel;
            for (int g = 0; g < count; ++g) {
                const double curvature = groupCurvature(g, mode);
                const bool blocking = groupBlocks(g, mode);
                for (int variant = 0; variant < variants; ++variant) {
                    const double coefficient = (variant == 0 ? 1.0 : -1.0) * curvature;
                    if (coefficient != 0.0) {
                        index.push_back(forceOffset + variant * count + g);
                        value.push_back(coefficient);
                        bigM += std::max(0.0, -coefficient) * ratio;
                    }
                    if (blocking) {
                        blockingColumns.push_back(binaryOffset + variant * count + g);
                    }
                }
            }
            const std::size_t fixedStart = index.size();
            appendFixedCurvatures(mode, fixedOffset, &index, &value);
            for (std::size_t i = fixedStart; i < index.size(); ++i) {
                if (value[i] < 0.0) {
                    bigM += -value[i] * bounds.fixedUpper(static_cast<int>(index[i] - fixedOffset));
                }
            }
            const std::size_t supportStart = index.size();
            appendSupportCurvatures(mode, reactionOffset, &index, &value);
            for (std::size_t i = supportStart; i < index.size(); ++i) {
                bigM += std::abs(value[i]) * bounds.reactionBound(static_cast<int>(index[i] - reactionOffset));
            }
            if (!std::isfinite(bigM)) {
                return;
            }
            for (HighsInt column : blockingColumns) {
                index.push_back(column);
                value.push_back(bigM);
            }
            highs.addRow(cutLevel, kHighsInf, static_cast<HighsInt>(index.size()), index.data(), value.data());
            ++cutCount_;
        };
        auto addNoGoodCut = [&](const Layout& layout) {
            // sum_{g in S} (1 - x_g) + sum_{g not in S} x_g >= 1
            std::vector<HighsInt> index;
            std::vector<double> value;
            std::vector<char> inLayout(static_cast<std::size_t>(variants * count), 0);
            for (std::size_t p = 0; p < layout.groups.size(); ++p) {
                const int variant = layout.groupSigns[p] > 0 ? 0 : 1;
                inLayout[static_cast<std::size_t>(variant * count + layout.groups[p])] = 1;
            }
            for (int v = 0; v < variants * count; ++v) {
                index.push_back(binaryOffset + v);
                value.push_back(inLayout[static_cast<std::size_t>(v)] ? -1.0 : 1.0);
            }
            highs.addRow(1.0 - static_cast<double>(layout.groups.size()),
                         kHighsInf,
                         static_cast<HighsInt>(index.size()),
                         index.data(),
                         value.data());
        };
        auto addSupersetCut = [&](const Layout& layout) {
            // sum_{g not in S} x_g >= 1
            std::vector<char> inLayout(static_cast<std::size_t>(variants * count), 0);
            for (std::size_t p = 0; p < layout.groups.size(); ++p) {
                const int variant = layout.groupSigns[p] > 0 ? 0 : 1;
                inLayout[static_cast<std::size_t>(variant * count + layout.groups[p])] = 1;
            }
            std::vector<HighsInt> index;
            for (int v = 0; v < variants * count; ++v) {
                if (!inLayout[static_cast<std::size_t>(v)]) {
                    index.push_back(binaryOffset + v);
                }
            }
            const std::vector<double> value(index.size(), 1.0);
            highs.addRow(1.0, kHighsInf, static_cast<HighsInt>(index.size()), index.data(), value.data());
        };
        // Modes collected by the heuristic repeat a lot; dense big-M rows slow every node, so
        // only distinct recent ones seed the MILP (dropping valid cuts only weakens it).
        std::vector<const Vector*> seedModes;
        for (auto it = knownModes.rbegin(); it != knownModes.rend() && static_cast<int>(seedModes.size()) < kMaxSeedModes; ++it) {
            const bool repeated = std::any_of(seedModes.begin(), seedModes.end(), [&](const Vector* kept) {
                return std::abs(kept->dot(*it)) > kSameModeCosine * kept->norm() * it->norm();
            });
            if (!repeated) {
                seedModes.push_back(&*it);
            }
        }
        for (const Vector* mode : seedModes) {
            addModeCut(*mode);
        }

        auto seed = [&](const Candidate& candidate) {
            if (!candidate.stress.feasible || candidate.stress.minForce <= 0.0) {
                return;
            }
            const double scale = 1.0 / candidate.stress.minForce;
            if (scale > ratio * (1.0 + 1.0e-9)) {
                return;
            }
            HighsSolution start;
            start.col_value.assign(static_cast<std::size_t>(columnCount), 0.0);
            for (std::size_t p = 0; p < candidate.layout.groups.size(); ++p) {
                const int variant = candidate.layout.groupSigns[p] > 0 ? 0 : 1;
                const int g = candidate.layout.groups[p];
                start.col_value[static_cast<std::size_t>(forceOffset + variant * count + g)] =
                    std::abs(candidate.stress.groupForces[p]) * scale;
                start.col_value[static_cast<std::size_t>(binaryOffset + variant * count + g)] = 1.0;
            }
            for (int c = 0; c < supportCount; ++c) {
                start.col_value[static_cast<std::size_t>(reactionOffset + c)] =
                    candidate.stress.reactions[static_cast<std::size_t>(c)] * scale;
            }
            for (int h = 0; h < fixedGroupCount() && h < static_cast<int>(candidate.stress.fixedForces.size()); ++h) {
                start.col_value[static_cast<std::size_t>(fixedOffset + h)] =
                    std::abs(candidate.stress.fixedForces[static_cast<std::size_t>(h)]) * scale;
            }
            if (useUniformity) {
                double largest = 1.0;
                for (double force : candidate.stress.groupForces) {
                    largest = std::max(largest, std::abs(force) * scale);
                }
                for (int h = 0; h < fixedGroupCount() && h < static_cast<int>(candidate.stress.fixedForces.size()); ++h) {
                    if (fixedGroups_[static_cast<std::size_t>(h)].sign > 0) {
                        largest = std::max(largest, std::abs(candidate.stress.fixedForces[static_cast<std::size_t>(h)]) * scale);
                    }
                }
                start.col_value[static_cast<std::size_t>(uniformityCol)] = std::min(largest, ratio);
            }
            if (directionBodies > 0) {
                const std::vector<int> variant = variantsOf(candidate.layout);
                for (int i = 0; i < directionBodies; ++i) {
                    const DirectionTerms terms = directionTerms(i, variant);
                    for (std::size_t part = 0; part * kDirectionSamples < terms.lean.size(); ++part) {
                        const int leanCol = directionCol + lidStart[static_cast<std::size_t>(i)] + 2 * static_cast<int>(part);
                        start.col_value[static_cast<std::size_t>(leanCol)] = directionLean(terms.lean.data() + part * kDirectionSamples);
                        start.col_value[static_cast<std::size_t>(leanCol + 1)] =
                            directionSpread(terms.axis.data() + part * kDirectionAxes);
                    }
                }
            }
            start.value_valid = true;
            highs.setSolution(start);
        };

        QElapsedTimer timer;
        timer.start();
        // Branch and bound rarely closes the gap of this big-M model; stop once the incumbent
        // has not improved for a while (or the user asked to stop). Every improving incumbent
        // is kept and checked after the round: a stable layout met on the way counts even when
        // the round's optimum is rejected, and each rejected one is cut off.
        struct MipWatch {
            QElapsedTimer clock;
            qint64 lastImprovementMs = 0;
            qint64 lastStatusMs = 0;
            double bestObjective = std::numeric_limits<double>::infinity();
            double stallSeconds = 5.0;
            int round = 0;
            bool stopRequested = false;
            std::vector<std::vector<double>> incumbents;
        } watch;
        watch.stallSeconds = std::max(2.0, 0.5 * timeLimitSeconds);
        highs.setCallback(
            [this](int callbackType, const std::string&, const HighsCallbackOutput* out, HighsCallbackInput* in, void* data) {
                auto* state = static_cast<MipWatch*>(data);
                const qint64 now = state->clock.elapsed();
                if (callbackType == kCallbackMipImprovingSolution) {
                    if (out->objective_function_value < state->bestObjective - 1.0e-9) {
                        state->bestObjective = out->objective_function_value;
                        state->lastImprovementMs = now;
                    }
                    if (state->incumbents.size() < static_cast<std::size_t>(kMaxRoundIncumbents)) {
                        state->incumbents.push_back(out->mip_solution);
                    }
                    return;
                }
                if (callbackType != kCallbackMipInterrupt) {
                    return;
                }
                if (now - state->lastStatusMs > 250) {
                    state->lastStatusMs = now;
                    const QString message =
                        QStringLiteral("Minimal-member search (MILP round %1): best %2, bound %3")
                            .arg(state->round)
                            .arg(out->mip_primal_bound, 0, 'f', 2)
                            .arg(out->mip_dual_bound, 0, 'f', 2);
                    state->stopRequested = state->stopRequested || emitStatus(options_, QStringLiteral("milp"), message);
                }
                if (state->stopRequested || now - state->lastImprovementMs > static_cast<qint64>(1000.0 * state->stallSeconds)) {
                    in->user_interrupt = true;
                }
            },
            &watch);
        highs.startCallback(kCallbackMipImprovingSolution);
        highs.startCallback(kCallbackMipInterrupt);

        const auto layoutOf = [&](const std::vector<double>& values) {
            std::vector<int> selected;
            std::vector<int> signs;
            for (int g = 0; g < count; ++g) {
                for (int variant = 0; variant < variants; ++variant) {
                    if (values[static_cast<std::size_t>(binaryOffset + variant * count + g)] > 0.5) {
                        selected.push_back(g);
                        signs.push_back(variant == 0 ? 1 : -1);
                    }
                }
            }
            return makeLayout(selected, signs);
        };
        // Verdict (stable or not) of every layout checked so far.
        std::map<std::vector<int>, bool> verdicts;
        bool found = false;
        double bestObjective = objectiveOf(incumbent.layout, incumbent.stress);
        // Objectives that depend on more than the member choice are evaluated per layout, so
        // evaluated layouts are excluded and the loop runs until the bound meets the best value.
        const bool exactObjective = !useUniformity;
        for (int round = 0; round < 200; ++round) {
            const double remaining = timeLimitSeconds - timer.elapsed() / 1000.0;
            if (remaining <= 0.0) {
                break;
            }
            throwIfStopped(options_,
                           QStringLiteral("milp"),
                           QStringLiteral("Minimal-member search (MILP round %1, %2 s left)...")
                               .arg(round + 1)
                               .arg(remaining, 0, 'f', 1));
            highs.setOptionValue("time_limit", remaining);
            seed(found ? *resultOut : incumbent);
            setHistoryGroup(QStringLiteral("milp"), round + 1);
            watch.round = round + 1;
            watch.clock.start();
            watch.lastImprovementMs = 0;
            watch.lastStatusMs = 0;
            watch.bestObjective = std::numeric_limits<double>::infinity();
            watch.incumbents.clear();
            highs.run();
            if (watch.stopRequested) {
                throw StopRequestedError();
            }
            const bool optimal = highs.getModelStatus() == HighsModelStatus::kOptimal;
            const bool infeasible = highs.getModelStatus() == HighsModelStatus::kInfeasible;
            const bool hasSolution = optimal || highs.getInfo().primal_solution_status == kSolutionStatusFeasible;
            // Lower bound of the objective over every layout the MILP still allows.
            const double lowerBound = optimal ? highs.getInfo().objective_function_value : highs.getInfo().mip_dual_bound;
            // The round's incumbents in the order found, its final solution last.
            std::vector<std::vector<double>> solutions = std::move(watch.incumbents);
            watch.incumbents.clear();
            if (hasSolution) {
                solutions.push_back(highs.getSolution().col_value);
            }
            bool finalStable = false;
            for (std::size_t i = 0; i < solutions.size(); ++i) {
                if (solutions[i].size() != static_cast<std::size_t>(columnCount)) {
                    continue;
                }
                const Layout layout = layoutOf(solutions[i]);
                std::vector<int> key = layout.groups;
                for (std::size_t q = 0; q < layout.groupSigns.size(); ++q) {
                    key[q] = layout.groupSigns[q] > 0 ? key[q] : -key[q] - 1;
                }
                bool stable = false;
                const auto known = verdicts.find(key);
                if (known != verdicts.end()) {
                    stable = known->second;
                } else {
                    StressState stress = solveStress(layout, 1.0 / ratio);
                    stable = stress.feasible && stress.stable;
                    verdicts.emplace(key, stable);
                    const double objective = stable ? objectiveOf(layout, stress) : std::numeric_limits<double>::quiet_NaN();
                    recordHistory(QStringLiteral("milp"), layout, stress, objective);
                    if (stable) {
                        if (objective < bestObjective - objectiveTolerance) {
                            resultOut->layout = layout;
                            resultOut->stress = stress;
                            resultOut->cost = cost(layout);
                            bestObjective = objective;
                            found = true;
                        }
                        if (!exactObjective) {
                            // Evaluated exactly: exclude it, and tighten the model where it was
                            // optimistic (stability limits on the forces).
                            addNoGoodCut(layout);
                            for (const Vector& mode : stress.weakModes) {
                                addModeCut(mode);
                            }
                        }
                    } else {
                        // A layout without any stabilizing self-stress (force band ignored) has no
                        // acceptable subset either: adding the stress of such a subset to the
                        // layout's own positive stress would stabilize the layout. Otherwise only
                        // the layout itself is excluded. Its weak modes cut off similar layouts.
                        if (!stress.feasible && !solveStress(layout, 0.0).feasible) {
                            addSupersetCut(layout);
                        } else {
                            addNoGoodCut(layout);
                        }
                        const auto& modes = stress.weakModes.empty() ? stress.assessment.weakModes : stress.weakModes;
                        for (const Vector& mode : modes) {
                            addModeCut(mode);
                        }
                    }
                }
                if (hasSolution && i + 1 == solutions.size()) {
                    finalStable = stable;
                }
            }
            if (infeasible) {
                *provenOptimalOut = true;  // no layout better than the best one remains
                break;
            }
            if (!hasSolution) {
                break;
            }
            if (bestObjective <= lowerBound + objectiveTolerance) {
                *provenOptimalOut = true;
                break;
            }
            if (exactObjective && finalStable) {
                // The weighted count is exact for stable layouts; a stable solution that is not
                // proven optimal means branch and bound stalled.
                *provenOptimalOut = optimal;
                break;
            }
        }
        return found;
    }

    TopologyHistoryRecord& recordHistory(const QString& phase,
                                         const Layout& layout,
                                         const StressState& stress,
                                         double objective) {
        TopologyHistoryRecord record;
        record.phase = phase;
        record.groupKind = historyGroupKind_;
        record.group = historyGroup_;
        record.stepIndex = static_cast<int>(history_->size()) + 1;
        record.elementCount = static_cast<int>(layout.members.size());
        record.hasSelfStress = stress.feasible;
        record.allMemberForcesNonzero = stress.feasible;
        record.stable = stress.feasible && stress.stable;
        record.nullity = stress.assessment.mechanismCount;
        record.minEigenvalue = stress.assessment.minPrestressEigenvalue;
        record.pruneObjectiveValue = objective;
        record.forceUniformityMetric = stress.minForce;
        const auto cables = std::count(layout.memberSigns.begin(), layout.memberSigns.end(), 1);
        record.positiveForceRatio =
            layout.members.empty() ? 0.0 : static_cast<double>(cables) / static_cast<double>(layout.members.size());
        for (std::size_t j = 0; j < layout.members.size(); ++j) {
            const int candidateIndex = structure_.members()[static_cast<std::size_t>(layout.members[j])].candidateIndex;
            record.activeCandidateIndices.push_back(candidateIndex);
            if (layout.memberSigns[j] < 0) {
                record.compressedCandidateIndices.push_back(candidateIndex);
            }
        }
        std::sort(record.activeCandidateIndices.begin(), record.activeCandidateIndices.end());
        std::sort(record.compressedCandidateIndices.begin(), record.compressedCandidateIndices.end());
        history_->push_back(record);

        if (options_.progressCallback) {
            TopologyFindingOptions::ProgressSnapshot snapshot;
            snapshot.stepIndex = ++(*progressStep_);
            snapshot.elementCount = record.elementCount;
            snapshot.objectiveValue = objective;
            snapshot.objectiveAvailable = std::isfinite(objective);
            snapshot.phase = phase;
            snapshot.detailMessage = QStringLiteral("%1 | members %2 | %3")
                                         .arg(phase)
                                         .arg(record.elementCount)
                                         .arg(record.stable ? QStringLiteral("stable") : QStringLiteral("not stable"));
            options_.progressCallback(snapshot);
        }
        return history_->back();
    }

private:
    // Equilibrium column of a group: the members' columns summed (they share one force).
    SparseColumn groupColumn(int group, int sign) const {
        std::map<int, double> entries;
        for (int k : groups_[static_cast<std::size_t>(group)]) {
            const auto stencil = structure_.memberStencil(k);
            for (int i = 0; i < stencil.size; ++i) {
                entries[stencil.dofs[static_cast<std::size_t>(i)]] += sign * stencil.gradient[static_cast<std::size_t>(i)];
            }
        }
        SparseColumn column;
        for (const auto& [row, value] : entries) {
            if (value != 0.0) {
                column.rows.push_back(row);
                column.values.push_back(value);
            }
        }
        return column;
    }

    SparseColumn supportColumn(int support) const {
        SparseColumn column;
        const auto stencil = structure_.supportStencil(support);
        for (int i = 0; i < stencil.size; ++i) {
            column.rows.push_back(stencil.dofs[static_cast<std::size_t>(i)]);
            column.values.push_back(stencil.gradient[static_cast<std::size_t>(i)]);
        }
        return column;
    }

    // Equilibrium column of a kept group, oriented so that its variable is the force magnitude.
    SparseColumn fixedColumn(int fixedGroup) const {
        const FixedGroup& group = fixedGroups_[static_cast<std::size_t>(fixedGroup)];
        std::map<int, double> entries;
        for (int k : group.members) {
            const auto stencil = structure_.memberStencil(k);
            for (int i = 0; i < stencil.size; ++i) {
                entries[stencil.dofs[static_cast<std::size_t>(i)]] += group.sign * stencil.gradient[static_cast<std::size_t>(i)];
            }
        }
        SparseColumn column;
        for (const auto& [row, value] : entries) {
            if (value != 0.0) {
                column.rows.push_back(row);
                column.values.push_back(value);
            }
        }
        return column;
    }

    // Signed prestress curvature phi^T H phi of the kept groups (columns hold magnitudes).
    void appendFixedCurvatures(const Vector& mode, int firstColumn, std::vector<HighsInt>* index, std::vector<double>* value) const {
        for (int h = 0; h < fixedGroupCount(); ++h) {
            const FixedGroup& group = fixedGroups_[static_cast<std::size_t>(h)];
            double curvature = 0.0;
            for (int k : group.members) {
                curvature += structure_.memberCurvature(k, mode);
            }
            if (curvature != 0.0) {
                index->push_back(firstColumn + h);
                value->push_back(group.sign * curvature);
            }
        }
    }

    // A kept member that stretches along the mode rules it out as a mechanism of any layout.
    bool fixedBlocks(const Vector& mode) const {
        for (const auto& group : fixedGroups_) {
            for (int k : group.members) {
                if (memberBlocking(k, mode) >= kBlockingProjection) {
                    return true;
                }
            }
        }
        return false;
    }

    void appendSupportCurvatures(const Vector& mode, int firstColumn, std::vector<HighsInt>* index, std::vector<double>* value) const {
        for (int c = 0; c < static_cast<int>(structure_.supports().size()); ++c) {
            const double curvature = structure_.supportCurvature(c, mode);
            if (curvature != 0.0) {
                index->push_back(firstColumn + c);
                value->push_back(curvature);
            }
        }
    }

    double groupCurvature(int group, const Vector& mode) const {
        double total = 0.0;
        for (int k : groups_[static_cast<std::size_t>(group)]) {
            total += structure_.memberCurvature(k, mode);
        }
        return total;
    }

    // cos^2 between a member's equilibrium column and the mode: how strongly it blocks it.
    double memberBlocking(int member, const Vector& mode) const {
        const auto stencil = structure_.memberStencil(member);
        double gradNorm2 = 0.0;
        double projection = 0.0;
        for (int i = 0; i < stencil.size; ++i) {
            const double g = stencil.gradient[static_cast<std::size_t>(i)];
            gradNorm2 += g * g;
            projection += g * mode(stencil.dofs[static_cast<std::size_t>(i)]);
        }
        return gradNorm2 > 0.0 ? projection * projection / gradNorm2 : 0.0;
    }

    double groupBlocking(int group, const Vector& mode) const {
        double total = 0.0;
        for (int k : groups_[static_cast<std::size_t>(group)]) {
            total += memberBlocking(k, mode);
        }
        return total;
    }

    bool groupBlocks(int group, const Vector& mode) const {
        for (int k : groups_[static_cast<std::size_t>(group)]) {
            if (memberBlocking(k, mode) >= kBlockingProjection) {
                return true;
            }
        }
        return false;
    }

    void addSparseCut(Highs& highs, const Vector& mode, int strutOffset, int reactionOffset) {
        // Linear relaxation of "block the mode with a stressed member or stiffen it
        // geometrically": sum_g (phi^T H_g phi + kappa * cos^2(a_g, phi)) t_g >= eps. Kept members
        // are left out: compressed kept struts would make it infeasible exactly when strut ends
        // are loaded; the per-layout stress LP accounts for them.
        const double kappa = 10.0 / meanLength_;
        std::vector<HighsInt> index;
        std::vector<double> value;
        const int variants = options_.allowStrutMembers ? 2 : 1;
        for (int g = 0; g < groupCount(); ++g) {
            const double blocking = groupBlocking(g, mode);
            const double curvature = groupCurvature(g, mode);
            for (int variant = 0; variant < variants; ++variant) {
                const double coefficient = (variant == 0 ? curvature : -curvature) + kappa * blocking;
                if (coefficient != 0.0) {
                    index.push_back(variant == 0 ? g : strutOffset + g);
                    value.push_back(coefficient);
                }
            }
        }
        appendSupportCurvatures(mode, reactionOffset, &index, &value);
        highs.addRow(0.1 * cutMargin_, kHighsInf, static_cast<HighsInt>(index.size()), index.data(), value.data());
        ++cutCount_;
    }

    const TopologyGroundStructure& structure_;
    const TopologyFindingOptions& options_;
    std::vector<TopologyHistoryRecord>* history_;
    int* progressStep_;
    std::vector<std::vector<int>> groups_;
    std::vector<FixedGroup> fixedGroups_;
    QString historyGroupKind_;
    int historyGroup_ = 0;
    double equilibriumSlack_ = 0.0;
    double meanLength_ = 1.0;
    double cutMargin_ = 0.0;
    double rankTolerance_ = 1.0e-6;
    double maxForceRatio_ = 10.0;
    int cutCount_ = 0;
    std::vector<Vector> collectedModes_;
    std::vector<double> groupCost_;
    // Per body: (group, number of the group's members incident to the body).
    std::vector<std::vector<std::pair<int, int>>> groupIncidence_;
    // Per body: (fixed group, incident members) and the total of incident kept members.
    std::vector<std::vector<std::pair<int, int>>> fixedIncidence_;
    std::vector<int> fixedMemberCount_;
    // Direction coverage per body that candidates reach: basis of the body's own motions
    // (without the spin of a line-shaped body), the restraint from kept members and supports,
    // and each candidate group's restraint, all in that basis.
    struct CoverageBody {
        int body = 0;
        Matrix basis;
        Matrix fixed;
        std::vector<std::pair<int, Matrix>> groups;
    };
    std::vector<CoverageBody> coverage_;

    void buildCoverage() {
        const auto& bodies = structure_.bodies();
        std::vector<int> coverageIndex(bodies.size(), -1);
        for (int b = 0; b < static_cast<int>(bodies.size()); ++b) {
            if (groupIncidence_[static_cast<std::size_t>(b)].empty()) {
                continue;  // nothing the search can change
            }
            const auto& body = bodies[static_cast<std::size_t>(b)];
            CoverageBody entry;
            entry.body = b;
            if (body.dofCount == 6 && body.lineShaped) {
                // The spin about the body's own line moves nothing.
                Vector spin = Vector::Zero(6);
                spin.tail(3) = body.axis;
                const Matrix projector = Matrix::Identity(6, 6) - spin * spin.transpose();
                Eigen::SelfAdjointEigenSolver<Matrix> eigen(projector);
                entry.basis = eigen.eigenvectors().rightCols(5);
            } else {
                entry.basis = Matrix::Identity(body.dofCount, body.dofCount);
            }
            entry.fixed = Matrix::Zero(entry.basis.cols(), entry.basis.cols());
            coverageIndex[static_cast<std::size_t>(b)] = static_cast<int>(coverage_.size());
            coverage_.push_back(std::move(entry));
        }
        // A stencil's part on body b, in the body's coverage basis (empty when it misses b).
        const auto part = [&](const TopologyGroundStructure::Stencil& stencil, int b) {
            const auto& body = bodies[static_cast<std::size_t>(b)];
            Vector local = Vector::Zero(body.dofCount);
            bool touches = false;
            for (int i = 0; i < stencil.size; ++i) {
                const int dof = stencil.dofs[static_cast<std::size_t>(i)] - body.dofOffset;
                if (dof >= 0 && dof < body.dofCount) {
                    local(dof) = stencil.gradient[static_cast<std::size_t>(i)];
                    touches = true;
                }
            }
            const CoverageBody& entry = coverage_[static_cast<std::size_t>(coverageIndex[static_cast<std::size_t>(b)])];
            return touches ? Vector(entry.basis.transpose() * local) : Vector();
        };
        const auto addFixed = [&](const TopologyGroundStructure::Stencil& stencil, int b) {
            if (b < 0 || coverageIndex[static_cast<std::size_t>(b)] < 0) {
                return;
            }
            const Vector y = part(stencil, b);
            if (y.size() > 0) {
                coverage_[static_cast<std::size_t>(coverageIndex[static_cast<std::size_t>(b)])].fixed += y * y.transpose();
            }
        };
        for (const auto& group : fixedGroups_) {
            for (int k : group.members) {
                const auto stencil = structure_.memberStencil(k);
                for (int end = 0; end < 2; ++end) {
                    addFixed(stencil, structure_.members()[static_cast<std::size_t>(k)].bodies[static_cast<std::size_t>(end)]);
                }
            }
        }
        for (int c = 0; c < static_cast<int>(structure_.supports().size()); ++c) {
            addFixed(structure_.supportStencil(c), structure_.supports()[static_cast<std::size_t>(c)].body);
        }
        for (int g = 0; g < groupCount(); ++g) {
            std::map<int, Matrix> perBody;
            for (int k : groups_[static_cast<std::size_t>(g)]) {
                const auto stencil = structure_.memberStencil(k);
                for (int end = 0; end < 2; ++end) {
                    const int b = structure_.members()[static_cast<std::size_t>(k)].bodies[static_cast<std::size_t>(end)];
                    if (b < 0 || coverageIndex[static_cast<std::size_t>(b)] < 0) {
                        continue;
                    }
                    const Vector y = part(stencil, b);
                    if (y.size() == 0) {
                        continue;
                    }
                    auto it = perBody.find(b);
                    if (it == perBody.end()) {
                        it = perBody.emplace(b, Matrix::Zero(y.size(), y.size())).first;
                    }
                    it->second += y * y.transpose();
                }
            }
            for (auto& [b, matrix] : perBody) {
                coverage_[static_cast<std::size_t>(coverageIndex[static_cast<std::size_t>(b)])].groups.push_back({g, std::move(matrix)});
            }
        }
    }

    // Direction bodies (see DirectionTerms) and their reference member counts.
    std::vector<DirectionBody> directions_;
    std::vector<double> directionReference_;

    void buildDirections() {
        const auto& bodies = structure_.bodies();
        std::vector<int> directionIndex(bodies.size(), -1);
        const auto emptyTerms = [&](int b) {
            const std::size_t parts = bodies[static_cast<std::size_t>(b)].dofCount == 6 ? 2 : 1;
            DirectionTerms terms;
            terms.lean.assign(parts * kDirectionSamples, 0.0);
            terms.axis.assign(parts * kDirectionAxes, 0.0);
            return terms;
        };
        for (const CoverageBody& entry : coverage_) {
            if (bodies[static_cast<std::size_t>(entry.body)].supported) {
                continue;
            }
            DirectionBody direction;
            direction.body = entry.body;
            direction.fixed = emptyTerms(entry.body);
            directionIndex[static_cast<std::size_t>(entry.body)] = static_cast<int>(directions_.size());
            directions_.push_back(std::move(direction));
        }
        const auto isDirectionBody = [&](int b) { return b >= 0 && directionIndex[static_cast<std::size_t>(b)] >= 0; };
        // Adds member k's pull on body b (sign -1 for a pushing member) to `terms`.
        const auto add = [&](int k, int b, double sign, DirectionTerms& terms) {
            const auto& body = bodies[static_cast<std::size_t>(b)];
            const auto stencil = structure_.memberStencil(k);
            Vector local = Vector::Zero(body.dofCount);
            for (int i = 0; i < stencil.size; ++i) {
                const int dof = stencil.dofs[static_cast<std::size_t>(i)] - body.dofOffset;
                if (dof >= 0 && dof < body.dofCount) {
                    local(dof) = stencil.gradient[static_cast<std::size_t>(i)];
                }
            }
            const Vector3 force = -local.head<3>();
            addDirectionTerms(force, nullptr, sign, terms.lean.data(), terms.axis.data());
            if (body.dofCount == 6) {
                Vector3 moment = -local.segment<3>(3);
                if (body.lineShaped) {
                    moment -= moment.dot(body.axis) * body.axis;
                }
                addDirectionTerms(moment,
                                  body.lineShaped ? &body.axis : nullptr,
                                  sign,
                                  terms.lean.data() + kDirectionSamples,
                                  terms.axis.data() + kDirectionAxes);
            }
            ++terms.count;
        };
        for (const auto& group : fixedGroups_) {
            for (int k : group.members) {
                for (int end = 0; end < 2; ++end) {
                    const int b = structure_.members()[static_cast<std::size_t>(k)].bodies[static_cast<std::size_t>(end)];
                    if (isDirectionBody(b)) {
                        add(k, b, static_cast<double>(group.sign),
                            directions_[static_cast<std::size_t>(directionIndex[static_cast<std::size_t>(b)])].fixed);
                    }
                }
            }
        }
        for (int g = 0; g < groupCount(); ++g) {
            std::map<int, DirectionGroup> perBody;
            for (int k : groups_[static_cast<std::size_t>(g)]) {
                for (int end = 0; end < 2; ++end) {
                    const int b = structure_.members()[static_cast<std::size_t>(k)].bodies[static_cast<std::size_t>(end)];
                    if (!isDirectionBody(b)) {
                        continue;
                    }
                    auto it = perBody.find(b);
                    if (it == perBody.end()) {
                        it = perBody.emplace(b, DirectionGroup{g, emptyTerms(b)}).first;
                    }
                    add(k, b, 1.0, it->second.terms);
                }
            }
            for (auto& [b, part] : perBody) {
                directions_[static_cast<std::size_t>(directionIndex[static_cast<std::size_t>(b)])].groups.push_back(std::move(part));
            }
        }
    }
};

#endif // GT_HAS_HIGHS

// Layouts inside the force band first, then cost, then the more uniform stress. Costs are
// rounded so that layouts equal up to round-off compare by stress; the key is an exact
// lexicographic order (std::sort needs a strict weak ordering).
std::tuple<int, double, double> candidateRank(const Candidate& candidate, double maxForceRatio) {
    const bool inBand = candidate.stress.minForce * maxForceRatio >= 1.0 - 1.0e-9;
    return {inBand ? 0 : 1, std::round(candidate.cost * 1.0e8) / 1.0e8, -candidate.stress.minForce};
}

bool betterCandidate(const Candidate& lhs, const Candidate& rhs, double maxForceRatio) {
    return candidateRank(lhs, maxForceRatio) < candidateRank(rhs, maxForceRatio);
}

TopologyCandidateEdge buildCandidateEdgeRecord(const TopologyGroundStructure::Member& member,
                                               const std::unordered_map<int, int>& finalMap) {
    TopologyCandidateEdge edge;
    edge.candidateIndex = member.candidateIndex;
    const auto it = finalMap.find(member.candidateIndex);
    edge.elementId = it != finalMap.end() ? it->second : 0;
    edge.selected = it != finalMap.end();
    edge.subnodeIds = member.subnodeIds;
    edge.ownerNodeIds = member.ownerNodeIds;
    edge.points = member.points;
    return edge;
}

struct SolverStabilityCheck {
    QString classification;
    double minEigenvalue = std::numeric_limits<double>::quiet_NaN();
};

// Seeds the form-finding guess of the design model and returns the stability verdict of the
// solver's own tangent stiffness, as a cross-check of the analytic assessment.
SolverStabilityCheck seedAndCheckDesignModel(GuiModel& designModel, const TopologyFindingOptions& options) {
    gt::analysis::FormFindingOptions formOptions;
    formOptions.considerLoads = false;
    formOptions.considerSelfWeight = false;
    const gt::analysis::SolverTables tables = gt::analysis::FormFindingModelBuilder::build(designModel, formOptions);
    const gt::analysis::CasadiEquilibriumSystem system = gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
    const Vector q0 = system.initialGuess.head(system.dofNumber);

    gt::analysis::StabilityAnalysisOptions stabilityOptions;
    stabilityOptions.eigenvalueTolerance = options.stabilityEigenvalueTolerance;
    stabilityOptions.eigenvalueCount = 10;
    stabilityOptions.eigenSolver = QStringLiteral("dense");
    stabilityOptions.fallbackToDenseEigenSolver = true;
    stabilityOptions.forceZeroLagrangeMultipliers = false;
    gt::analysis::StabilityAnalysisResult stability;
    if (options.useSupportReactions || designModel.constraints().empty()) {
        stability = gt::analysis::StabilityAnalysisService::analyze(tables, q0, stabilityOptions);
    } else {
        // A self-equilibrated layout must be stable without the model's supports.
        GuiModel freeModel = designModel;
        for (const auto& constraint : designModel.constraints()) {
            freeModel.removeConstraint(constraint.id);
        }
        const gt::analysis::SolverTables freeTables = gt::analysis::FormFindingModelBuilder::build(freeModel, formOptions);
        stability = gt::analysis::StabilityAnalysisService::analyze(freeTables, Vector(), stabilityOptions);
    }

    std::vector<double> guess(static_cast<std::size_t>(system.unknownNumber), 0.0);
    for (int i = 0; i < system.dofNumber; ++i) {
        guess[static_cast<std::size_t>(i)] = q0(i);
    }
    // Support reactions only exist for supported layouts; the recovered multipliers then
    // belong to the same constraint set (no reference constraints are added).
    if (options.useSupportReactions && system.constraintNumber > 0
        && stability.lagrangeMultipliers.size() == system.constraintNumber) {
        for (int i = 0; i < system.constraintNumber; ++i) {
            guess[static_cast<std::size_t>(system.dofNumber + i)] = stability.lagrangeMultipliers(i);
        }
    }
    designModel.setSolutionGuess(guess,
                                 system.dofNumber,
                                 system.constraintNumber,
                                 system.unknownNumber,
                                 QStringLiteral("topology_finding"));
    return {stability.classification, stability.minStabilityEigenvalue};
}

} // namespace

namespace gt::analysis {

TopologyFindingResult TopologyFindingService::run(const GuiModel& guiModel,
                                                  GuiModel* designModelOut,
                                                  const TopologyFindingOptions& options) {
#ifndef GT_HAS_HIGHS
    Q_UNUSED(guiModel);
    Q_UNUSED(designModelOut);
    Q_UNUSED(options);
    throw std::runtime_error("Topology finding requires the HiGHS linear programming solver, which is missing from this build.");
#else
    QElapsedTimer timer;
    timer.start();
    if (!(options.candidateElementEA > 0.0) || !(options.targetElementForce > 0.0)) {
        throw std::runtime_error("Candidate EA and target force must be positive.");
    }
    if (options.allowStrutMembers && options.targetElementForce >= options.candidateElementEA) {
        throw std::runtime_error("Target force must be smaller than the candidate EA when struts are allowed.");
    }

    throwIfStopped(options, QStringLiteral("preparing_model"), QStringLiteral("Preparing topology-finding base model..."));
    const std::vector<FixedMember> fixed = collectFixedMembers(guiModel, options);
    const GuiModel baseModel = createBaseModel(guiModel, options);

    // Symmetry of the anchors (and, when they react, the supports) that maps kept members onto
    // kept members of the same kind: candidates are grouped into orbits that are selected and
    // stressed together.
    const TopologySymmetryMode symmetryMode = topologySymmetryModeFromKey(options.symmetry);
    TopologySymmetryGroup symmetryGroup;
    SubnodeMaps symmetryMaps;
    std::unordered_map<int, Vector3> symmetricPositions;
    double symmetrySnap = 0.0;
    if (symmetryMode != TopologySymmetryMode::None) {
        throwIfStopped(options, QStringLiteral("symmetry"), QStringLiteral("Detecting model symmetry..."));
        const auto points = symmetryPoints(baseModel, options.useSupportReactions, fixed);
        symmetryGroup =
            detectTopologySymmetry(points, symmetryMode, options.symmetryTolerance, symmetryEdges(points, fixed));
        if (symmetryGroup.order() > 1) {
            for (const auto& permutation : symmetryGroup.permutations) {
                std::unordered_map<int, int> map;
                for (std::size_t i = 0; i < permutation.size(); ++i) {
                    map.emplace(points[i].subnodeId, points[static_cast<std::size_t>(permutation[i])].subnodeId);
                }
                symmetryMaps.push_back(std::move(map));
            }
            const auto snapped = gt::analysis::symmetrizedPositions(points, symmetryGroup);
            for (std::size_t i = 0; i < points.size(); ++i) {
                symmetricPositions.emplace(points[i].subnodeId, snapped[i]);
                symmetrySnap = std::max(symmetrySnap, (snapped[i] - points[i].position).norm());
            }
        }
        emitStatus(options,
                   QStringLiteral("symmetry_detected"),
                   QStringLiteral("Symmetry of %1 anchor points: %2").arg(points.size()).arg(symmetryGroup.description()));
    }

    CandidateSet candidates = generateCandidates(baseModel, options, symmetryMaps, fixed);
    if (candidates.members.empty()) {
        throw std::runtime_error(
            QStringLiteral("No valid candidate members can be generated (%1 anchor pairs, %2 rejected by the collision filter).")
                .arg(candidates.rawCount)
                .arg(candidates.collisionRejected)
                .toStdString());
    }

    TopologyGroundStructure structure =
        TopologyGroundStructure::build(baseModel, options.useSupportReactions, symmetricPositions);
    std::set<int> connectableNodes;
    for (auto& member : candidates.members) {
        if (!symmetricPositions.empty()) {
            member.points = {symmetricPositions.at(member.subnodeIds[0]), symmetricPositions.at(member.subnodeIds[1])};
            member.length = (member.points[1] - member.points[0]).norm();
        }
        member.bodies = {structure.bodyIndexForNode(member.ownerNodeIds[0]),
                         structure.bodyIndexForNode(member.ownerNodeIds[1])};
        connectableNodes.insert(member.ownerNodeIds[0]);
        connectableNodes.insert(member.ownerNodeIds[1]);
        structure.addMember(member);
    }
    // Kept members follow the candidates in the ground structure.
    std::vector<int> fixedMemberIndex;
    std::vector<TopologyGroundStructure::Member> fixedRaw;
    for (const auto& kept : fixed) {
        TopologyGroundStructure::Member member;
        member.subnodeIds = kept.subnodeIds;
        member.ownerNodeIds = kept.ownerNodeIds;
        for (int end = 0; end < 2; ++end) {
            const int subnodeId = kept.subnodeIds[static_cast<std::size_t>(end)];
            const auto snapped = symmetricPositions.find(subnodeId);
            member.points[static_cast<std::size_t>(end)] = snapped != symmetricPositions.end()
                                                               ? snapped->second
                                                               : baseModel.findSubnode(subnodeId)->preciseLocalCoord;
        }
        member.length = (member.points[1] - member.points[0]).norm();
        member.bodies = {structure.bodyIndexForNode(member.ownerNodeIds[0]),
                         structure.bodyIndexForNode(member.ownerNodeIds[1])};
        if (!(member.length > 1.0e-12) || member.bodies[0] < 0 || member.bodies[1] < 0) {
            throw std::runtime_error(
                QStringLiteral("Kept element %1 has no valid geometry between two bodies.").arg(kept.elementId).toStdString());
        }
        connectableNodes.insert(member.ownerNodeIds[0]);
        connectableNodes.insert(member.ownerNodeIds[1]);
        fixedRaw.push_back(member);
        fixedMemberIndex.push_back(structure.addMember(member));
    }
    // Kept members related by symmetry share one force (the detected group maps them onto
    // each other, so their orbits are complete).
    std::vector<FixedGroup> fixedGroups;
    {
        std::vector<int> orbitOf;
        for (const auto& orbit : candidateOrbits(fixedRaw, symmetryMaps, &orbitOf)) {
            if (orbit.empty()) {
                throw std::runtime_error("Internal error: the symmetry group does not map the kept members onto each other.");
            }
            FixedGroup group;
            group.sign = fixed[static_cast<std::size_t>(orbit.front())].sign;
            for (int i : orbit) {
                group.members.push_back(fixedMemberIndex[static_cast<std::size_t>(i)]);
            }
            fixedGroups.push_back(std::move(group));
        }
    }
    QStringList isolatedBodies;
    for (const auto& body : structure.bodies()) {
        if (!connectableNodes.contains(body.nodeId)) {
            const auto* node = baseModel.findGeneralizedNode(body.nodeId);
            isolatedBodies << (node != nullptr && !node->name.isEmpty() ? node->name : QString::number(body.nodeId));
        }
    }
    if (!isolatedBodies.isEmpty()) {
        throw std::runtime_error(
            QStringLiteral("No candidate or kept member reaches body %1 (check its anchors or the collision filter).")
                .arg(isolatedBodies.join(QStringLiteral(", ")))
                .toStdString());
    }
    if (structure.bodies().size() < 2) {
        throw std::runtime_error("Topology finding needs at least two bodies.");
    }

    std::vector<TopologyHistoryRecord> history;
    int progressStep = 0;
    // Allowed imbalance: coordinate round-off plus the geometric error removed by snapping to
    // symmetry (a force times the rotation of its direction).
    double meanLength = 0.0;
    for (const auto& member : candidates.members) {
        meanLength += member.length;
    }
    meanLength /= static_cast<double>(std::max<std::size_t>(1, candidates.members.size()));
    const double equilibriumSlack = kEquilibriumSlack + 4.0 * symmetrySnap / std::max(meanLength, 1.0e-12);
    TopologySearch search(structure, candidates.groups, fixedGroups, equilibriumSlack, options, &history, &progressStep);

    // 1. Sparse self-stressed layouts.
    emitStatus(options,
               QStringLiteral("sparse_lp"),
               QStringLiteral("Searching sparse self-stressed layouts over %1 candidates...").arg(structure.members().size()));
    std::vector<Candidate> found = search.sparsify();
    const int sparseIterations = static_cast<int>(history.size());
    if (found.empty()) {
        throw std::runtime_error(
            "No prestress-stable layout was found among the candidate members. Add anchors or candidates, allow struts, or lower the stability margin.");
    }
    const auto bandMinForce = [&search](const Candidate& candidate) {
        return candidate.stress.minForce * search.maxForceRatio() >= 1.0 - 1.0e-9 ? 1.0 / search.maxForceRatio()
                                                                                    : 1.0e-6;
    };
    // Prefer each layout's stress inside the force band, then rank.
    for (auto& candidate : found) {
        StressState banded = search.solveStress(candidate.layout, 1.0 / search.maxForceRatio());
        if (banded.feasible && banded.stable) {
            candidate.stress = banded;
        }
    }
    std::sort(found.begin(), found.end(), [&search](const Candidate& lhs, const Candidate& rhs) {
        return betterCandidate(lhs, rhs, search.maxForceRatio());
    });

    // 2. Irreducible layouts from the most promising candidates (best first, time boxed).
    Candidate best;
    bool haveBest = false;
    int bestPruneGroup = 0;
    std::size_t prunedCount = 0;
    QElapsedTimer pruneClock;
    pruneClock.start();
    for (std::size_t i = 0; i < found.size() && i < static_cast<std::size_t>(kPrunedCandidates); ++i) {
        if (i > 0 && pruneClock.elapsed() >= kPruneBudgetMs) {
            break;
        }
        search.setHistoryGroup(QStringLiteral("prune"), static_cast<int>(i) + 1);
        Candidate pruned = search.prune(found[i], bandMinForce(found[i]), pruneClock, kPruneBudgetMs);
        prunedCount = i + 1;
        if (!haveBest || betterCandidate(pruned, best, search.maxForceRatio())) {
            best = pruned;
            haveBest = true;
            bestPruneGroup = static_cast<int>(i) + 1;
        }
    }
    // Mark the hand-overs for the post-processing: ranked LP layouts (the pruned ones went on)
    // and the pruned result the MILP starts from.
    for (std::size_t i = 0; i < found.size(); ++i) {
        const int index = found[i].historyIndex;
        if (index >= 0 && index < static_cast<int>(history.size())) {
            history[static_cast<std::size_t>(index)].candidateRank = static_cast<int>(i) + 1;
            history[static_cast<std::size_t>(index)].adopted = i < prunedCount;
        }
    }
    for (auto it = history.rbegin(); it != history.rend(); ++it) {
        if (it->groupKind == QStringLiteral("prune") && it->group == bestPruneGroup) {
            it->adopted = true;
            break;
        }
    }

    // Direction uniformity is measured against the heuristic result's member counts.
    search.setDirectionReference(best.layout);

    // 3. Minimal-member MILP.
    QString searchMethod = QStringLiteral("lp_heuristic");
    if (options.mipTimeLimitSeconds > 0.0) {
        Candidate minimal;
        bool provenOptimal = false;
        const std::vector<Vector> knownModes = search.collectedModes();
        const bool costOnly = !options.objectiveForceUniformity && !options.objectiveDirectionUniformity;
        if (search.solveMinimal(best, knownModes, options.mipTimeLimitSeconds, &minimal, &provenOptimal)) {
            if (!provenOptimal && costOnly) {
                // Fewer members only help the weighted count; other objectives keep the MILP layout.
                QElapsedTimer clock;
                clock.start();
                search.setHistoryGroup(QStringLiteral("prune_milp"), 1);
                minimal = search.prune(minimal, bandMinForce(minimal), clock, kPruneBudgetMs);
            }
            if (!costOnly || betterCandidate(minimal, best, search.maxForceRatio())) {
                best = minimal;
            }
        }
        searchMethod = provenOptimal ? QStringLiteral("milp_optimal") : QStringLiteral("milp_incomplete");
    }
    const int pruneSteps = static_cast<int>(std::count_if(history.begin(),
                                                          history.end(),
                                                          [](const TopologyHistoryRecord& record) {
                                                              return record.phase == QStringLiteral("prune_remove");
                                                          }));

    // 4. Design model: forces scaled to the target maximum force (over all members).
    throwIfStopped(options, QStringLiteral("design_model"), QStringLiteral("Writing topology design model..."));
    double largestForce = 0.0;
    for (double force : best.stress.forces) {
        largestForce = std::max(largestForce, std::abs(force));
    }
    for (double force : best.stress.fixedForces) {
        largestForce = std::max(largestForce, std::abs(force));
    }
    const double forceScale = options.targetElementForce / std::max(largestForce, 1.0e-12);
    GuiModel designModel = baseModel;
    std::unordered_map<int, int> candidateToElementId;
    std::vector<double> finalForces;
    double totalLength = 0.0;
    double minAbsForce = std::numeric_limits<double>::infinity();
    double maxAbsForce = 0.0;
    int cableCount = 0;
    for (std::size_t j = 0; j < best.layout.members.size(); ++j) {
        const auto& member = structure.members()[static_cast<std::size_t>(best.layout.members[j])];
        const double force = forceScale * best.stress.forces[j];
        // The search may have used symmetrized anchors; the rest length follows the model geometry.
        const double modelLength = designModel.sequenceLengthPrecise({member.subnodeIds[0], member.subnodeIds[1]});
        const double restLength = options.candidateElementEA * modelLength / (options.candidateElementEA + force);
        const bool cable = force > 0.0;
        const int elementId = designModel.addElement(QStringLiteral("Topology member %1").arg(member.candidateIndex),
                                                     std::vector<int>{member.subnodeIds[0], member.subnodeIds[1]},
                                                     1,
                                                     cable ? QStringLiteral("Cable") : QStringLiteral("Strut"),
                                                     options.candidateElementEA,
                                                     restLength,
                                                     force,
                                                     0.0);
        if (elementId <= 0) {
            throw std::runtime_error("Failed to add a topology member to the design model.");
        }
        candidateToElementId[member.candidateIndex] = elementId;
        finalForces.push_back(force);
        totalLength += member.length;
        minAbsForce = std::min(minAbsForce, std::abs(force));
        maxAbsForce = std::max(maxAbsForce, std::abs(force));
        cableCount += cable ? 1 : 0;
    }
    // Kept members stay as they are modelled; their force and rest length follow the self-stress.
    std::unordered_map<int, std::size_t> fixedOfMember;
    for (std::size_t i = 0; i < fixedMemberIndex.size(); ++i) {
        fixedOfMember.emplace(fixedMemberIndex[i], i);
    }
    std::vector<int> allMemberIndices = best.layout.members;
    std::vector<double> allForces = finalForces;
    std::vector<double> allRigidities(finalForces.size(), options.candidateElementEA);
    int fixedStrutCount = 0;
    int fixedCableCount = 0;
    double minStrutForce = std::numeric_limits<double>::infinity();
    const auto& fixedGroupList = search.fixedGroups();
    for (std::size_t h = 0; h < fixedGroupList.size(); ++h) {
        for (int memberIndex : fixedGroupList[h].members) {
            const FixedMember& kept = fixed[fixedOfMember.at(memberIndex)];
            const double force = forceScale * best.stress.fixedForces[h];
            if (!(kept.axialRigidity + force > 0.0)) {
                throw std::runtime_error(
                    QStringLiteral("Kept strut %1 cannot take a compression of %2 with EA %3: raise its EA or lower the maximum force.")
                        .arg(kept.elementId)
                        .arg(-force, 0, 'g', 6)
                        .arg(kept.axialRigidity, 0, 'g', 6)
                        .toStdString());
            }
            const gt::model::Element element = *designModel.findElement(kept.elementId);
            const double modelLength = designModel.sequenceLengthPrecise(element.subnodeIds);
            const double restLength =
                element.analysisType == 1 ? kept.axialRigidity * modelLength / (kept.axialRigidity + force) : element.restLength;
            designModel.updateElement(kept.elementId,
                                      element.analysisType,
                                      element.role,
                                      kept.axialRigidity,
                                      restLength,
                                      force,
                                      element.rhoOverE);
            allMemberIndices.push_back(memberIndex);
            allForces.push_back(force);
            allRigidities.push_back(kept.axialRigidity);
            if (kept.sign > 0) {
                ++fixedCableCount;
                minAbsForce = std::min(minAbsForce, std::abs(force));
                maxAbsForce = std::max(maxAbsForce, std::abs(force));
            } else {
                ++fixedStrutCount;
                minStrutForce = std::min(minStrutForce, std::abs(force));
            }
        }
    }
    std::vector<double> finalReactions;
    for (double reaction : best.stress.reactions) {
        finalReactions.push_back(forceScale * reaction);
    }
    TopologyFindingResult result;
    result.options = options;
    result.options.statusCallback = nullptr;
    result.options.progressCallback = nullptr;
    result.initialCandidateCount = static_cast<int>(candidates.members.size());
    result.growthStepCount = sparseIterations;
    result.pruneStepCount = pruneSteps;
    result.finalElementCount = static_cast<int>(best.layout.members.size());
    result.fixedStrutCount = fixedStrutCount;
    result.fixedCableCount = fixedCableCount;
    result.finalHasSelfStress = true;
    result.finalAllMemberForcesNonzero = minAbsForce > 0.0;
    result.finalPositiveForceRatio =
        best.layout.members.empty() ? 0.0 : static_cast<double>(cableCount) / static_cast<double>(best.layout.members.size());
    result.finalForceRatio = minAbsForce > 0.0 ? maxAbsForce / minAbsForce : std::numeric_limits<double>::infinity();
    result.finalDirectionCoverage = search.coverageOf(best.layout);
    result.finalDirectionUniformity = search.directionUniformityOf(best.layout);
    result.finalTotalLength = totalLength;
    result.finalSelfStressCount =
        topologySelfStressCount(structure, allMemberIndices, std::clamp(options.forceFindingSingularTolerance, 1.0e-12, 1.0e-2));
    result.finalMechanismCount = best.stress.assessment.mechanismCount;
    result.finalMinPrestressStiffness = std::isfinite(best.stress.assessment.minPrestressEigenvalue)
                                            ? forceScale * best.stress.assessment.minPrestressEigenvalue
                                            : std::numeric_limits<double>::quiet_NaN();
    result.stabilityCutCount = search.cutCount();
    result.symmetryOrder = std::max(1, symmetryGroup.order());
    result.symmetryDescription = symmetryGroup.description();
    result.designGroupCount = static_cast<int>(candidates.groups.size());
    result.searchMethod = searchMethod;
    result.finalForceFinding.nullity = result.finalSelfStressCount;
    result.finalForceFinding.rank = static_cast<int>(allMemberIndices.size()) - result.finalSelfStressCount;
    result.finalForceFinding.hasSelfStress = result.finalSelfStressCount > 0;
    result.finalForceOptimization.updatedElementCount = result.finalElementCount;
    result.finalForceOptimization.positiveForceRatio = result.finalPositiveForceRatio;
    result.finalForceOptimization.maxAbsElementForce = maxAbsForce;
    double reactionNorm = 0.0;
    for (double reaction : finalReactions) {
        reactionNorm += reaction * reaction;
    }
    result.finalForceOptimization.constraintForceNorm = std::sqrt(reactionNorm);

    const auto tangent = topologyTangentStiffness(structure,
                                                  allMemberIndices,
                                                  allForces,
                                                  finalReactions,
                                                  allRigidities,
                                                  options.stabilityEigenvalueTolerance,
                                                  std::clamp(options.forceFindingSingularTolerance, 1.0e-12, 1.0e-2));
    result.finalMinEigenvalue = tangent.minEigenvalue;
    result.finalEigenvalueSum = tangent.eigenvalueSum;
    result.finalNullity = tangent.zeroCount;
    result.finalStability.minEigenvalue = tangent.minEigenvalue;
    result.finalStability.eigenvalueSum = tangent.eigenvalueSum;
    result.finalStability.classification =
        tangent.minEigenvalue > options.stabilityEigenvalueTolerance ? QStringLiteral("stable") : QStringLiteral("unstable");

    QString verificationNote;
    try {
        throwIfStopped(options, QStringLiteral("verification"), QStringLiteral("Cross-checking the design model with the solver..."));
        const SolverStabilityCheck check = seedAndCheckDesignModel(designModel, options);
        if (check.classification != result.finalStability.classification) {
            verificationNote = QStringLiteral(" | solver check: %1 (min eigenvalue %2)")
                                   .arg(check.classification)
                                   .arg(check.minEigenvalue, 0, 'e', 3);
        }
    } catch (const StopRequestedError&) {
        throw;
    } catch (const std::exception& ex) {
        verificationNote = QStringLiteral(" | solver check skipped: %1").arg(QString::fromLocal8Bit(ex.what()));
    }

    {
        TopologyHistoryRecord record;
        record.phase = QStringLiteral("final");
        record.groupKind = QStringLiteral("final");
        record.stepIndex = static_cast<int>(history.size()) + 1;
        record.elementCount = result.finalElementCount;
        record.hasSelfStress = true;
        record.allMemberForcesNonzero = result.finalAllMemberForcesNonzero;
        record.stable = result.finalStability.classification == QStringLiteral("stable");
        record.nullity = result.finalNullity;
        record.minEigenvalue = result.finalMinEigenvalue;
        record.pruneObjectiveValue = best.cost;
        record.forceUniformityMetric = 1.0 / result.finalForceRatio;
        record.positiveForceRatio = result.finalPositiveForceRatio;
        for (const auto& entry : candidateToElementId) {
            record.activeCandidateIndices.push_back(entry.first);
        }
        std::sort(record.activeCandidateIndices.begin(), record.activeCandidateIndices.end());
        for (std::size_t j = 0; j < best.layout.members.size(); ++j) {
            if (best.layout.memberSigns[j] < 0) {
                record.compressedCandidateIndices.push_back(
                    structure.members()[static_cast<std::size_t>(best.layout.members[j])].candidateIndex);
            }
        }
        std::sort(record.compressedCandidateIndices.begin(), record.compressedCandidateIndices.end());
        record.adopted = true;
        history.push_back(record);
    }

    result.history = history;
    for (const auto& record : history) {
        if (record.phase.startsWith(QStringLiteral("prune"))) {
            result.pruneHistory.push_back(record);
        } else if (record.phase != QStringLiteral("final")) {
            result.growthHistory.push_back(record);
        }
    }
    result.roundCount = static_cast<int>(history.size());
    result.candidateEdgeTable.reserve(candidates.members.size());
    for (std::size_t k = 0; k < candidates.members.size(); ++k) {
        result.candidateEdgeTable.push_back(buildCandidateEdgeRecord(structure.members()[k], candidateToElementId));
    }
    result.elapsedSeconds = timer.elapsed() / 1000.0;

    QString symmetryNote;
    if (symmetryMode != TopologySymmetryMode::None) {
        symmetryNote = symmetryGroup.order() > 1
                           ? QStringLiteral(" | symmetry %1, %2 member orbits, anchors snapped by up to %3")
                                 .arg(symmetryGroup.description())
                                 .arg(result.designGroupCount)
                                 .arg(symmetrySnap, 0, 'g', 3)
                           : QStringLiteral(" | no symmetry detected");
    }
    QString keptNote = fixedStrutCount + fixedCableCount > 0
                           ? QStringLiteral(" | kept %1 struts, %2 cables").arg(fixedStrutCount).arg(fixedCableCount)
                           : QString();
    // Kept struts are outside the force ratio; say so when no layout kept them in the band.
    const double bandFloor = maxAbsForce / std::max(1.0, options.maxForceRatio);
    if (fixedStrutCount > 0 && maxAbsForce > 0.0 && minStrutForce < bandFloor * (1.0 - 1.0e-6)) {
        keptNote += QStringLiteral(" | warning: weakest kept strut carries %1 of the largest cable force, below the force band")
                        .arg(minStrutForce / maxAbsForce, 0, 'g', 3);
    }
    const bool costObjectiveOnly = !options.objectiveForceUniformity && !options.objectiveDirectionUniformity;
    const QString methodText = searchMethod == QStringLiteral("milp_optimal")
                                   ? (costObjectiveOnly ? QStringLiteral("minimal (MILP optimal)")
                                                        : QStringLiteral("optimal for the selected objectives (MILP)"))
                               : searchMethod == QStringLiteral("milp_incomplete")
                                   ? (costObjectiveOnly ? QStringLiteral("MILP stopped early, not proven minimal")
                                                        : QStringLiteral("MILP stopped early, not proven optimal"))
                                   : QStringLiteral("LP heuristic");
    result.runtimeMessage =
        QStringLiteral("Topology finding completed | %1 / %2 members (%3 cables) | %4 | self-stress %5 | mechanisms %6 | force ratio %7 | direction uniformity %12 | direction coverage %11 | min eigenvalue %8 | %9 s%10")
            .arg(result.finalElementCount)
            .arg(result.initialCandidateCount)
            .arg(cableCount)
            .arg(methodText)
            .arg(result.finalSelfStressCount)
            .arg(result.finalMechanismCount)
            .arg(result.finalForceRatio, 0, 'f', 2)
            .arg(result.finalMinEigenvalue, 0, 'e', 3)
            .arg(result.elapsedSeconds, 0, 'f', 1)
            .arg(keptNote + symmetryNote + verificationNote)
            .arg(result.finalDirectionCoverage, 0, 'g', 3)
            .arg(std::isfinite(result.finalDirectionUniformity) ? QString::number(result.finalDirectionUniformity, 'f', 3)
                                                                : QStringLiteral("n/a"));

    if (designModelOut != nullptr) {
        *designModelOut = std::move(designModel);
    }
    emitStatus(options, QStringLiteral("completed"), result.runtimeMessage);
    return result;
#endif
}

double topologyDirectionUniformity(const std::vector<gt::math::Vector>& forceDirections) {
    if (forceDirections.empty()) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    std::array<double, kDirectionSamples> lean{};
    std::array<double, kDirectionAxes> axis{};
    for (const Vector& direction : forceDirections) {
        if (direction.size() != 3 || direction.norm() == 0.0) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        addDirectionTerms(Vector3(direction.normalized()), nullptr, 1.0, lean.data(), axis.data());
    }
    return directionPartScore(lean.data(), axis.data()) / static_cast<double>(forceDirections.size());
}

} // namespace gt::analysis
