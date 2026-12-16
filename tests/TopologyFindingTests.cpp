// Topology finding regression tests (rigid bodies and kept struts joined into self-stressed
// tensegrities).
// Build general_tensegrity_native first, then:
//   python tests/run_native_section_design_tests.py --source tests/TopologyFindingTests.cpp
//          --work-dir build/topology-finding-native-tests
#include "analysis/TopologyCollisionService.h"
#include "analysis/TopologyFindingService.h"
#include "analysis/TopologyGroundStructure.h"
#include "geometry/GeometryBodyLink.h"
#include "modelling/SolidModelingKernel.h"
#include "tasks/TopologyHistoryPresentation.h"

#include <QCoreApplication>
#include <QTextStream>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

namespace {
using gt::analysis::TopologyFindingOptions;
using gt::analysis::TopologyFindingResult;
using gt::analysis::TopologyFindingService;
using gt::analysis::TopologyGroundStructure;
using gt::math::Matrix;
using gt::math::Vector;
using gt::math::Vector3;
using gt::model::GeneralizedNode;
using gt::model::GuiModel;
using gt::model::Subnode;
using Segment = std::pair<Vector3, Vector3>;

int checks = 0;
void require(bool ok, const QString& message) {
    ++checks;
    if (!ok) {
        throw std::runtime_error(message.toStdString());
    }
}

const Eigen::Matrix3d& genericRotation() {
    static const Eigen::Matrix3d rotation = (Eigen::AngleAxisd(0.37, Vector3::UnitZ())
                                             * Eigen::AngleAxisd(0.53, Vector3::UnitY())
                                             * Eigen::AngleAxisd(0.21, Vector3::UnitX()))
                                                .toRotationMatrix();
    return rotation;
}

GeneralizedNode rigidBody(int id, int& nextSubnodeId, const std::vector<Vector3>& points) {
    GeneralizedNode node;
    node.id = id;
    node.name = QStringLiteral("Body %1").arg(id);
    node.kind = QStringLiteral("Rigid body");
    for (const Vector3& point : points) {
        Subnode subnode;
        subnode.id = nextSubnodeId++;
        subnode.name = QStringLiteral("A%1").arg(subnode.id);
        subnode.preciseLocalCoord = point;
        subnode.localCoord = QVector3D(float(point(0)), float(point(1)), float(point(2)));
        subnode.active = true;
        node.subnodes.push_back(subnode);
    }
    return node;
}

GuiModel modelFromBodies(const std::vector<std::vector<Vector3>>& bodies) {
    std::vector<GeneralizedNode> nodes;
    int nextSubnodeId = 1;
    for (std::size_t i = 0; i < bodies.size(); ++i) {
        nodes.push_back(rigidBody(int(i) + 1, nextSubnodeId, bodies[i]));
    }
    GuiModel model;
    model.replaceData(std::move(nodes), {}, {}, {}, {}, {}, {});
    return model;
}

GuiModel strutModel(const std::vector<Segment>& struts, bool rotate) {
    std::vector<std::vector<Vector3>> bodies;
    for (const auto& strut : struts) {
        const Eigen::Matrix3d rotation = rotate ? genericRotation() : Eigen::Matrix3d::Identity();
        bodies.push_back({rotation * strut.first, rotation * strut.second});
    }
    return modelFromBodies(bodies);
}

// Struts as two-node Strut elements between single nodes (the usual way struts are drawn).
// Optional cables join the listed end-point pairs (indices 2 * strut + end).
GuiModel pointStrutModel(const std::vector<Segment>& struts,
                         bool rotate,
                         const std::vector<std::pair<int, int>>& cables = {}) {
    const Eigen::Matrix3d rotation = rotate ? genericRotation() : Eigen::Matrix3d::Identity();
    std::vector<GeneralizedNode> nodes;
    std::vector<gt::model::Element> elements;
    int nextSubnodeId = 1;
    const auto addPoint = [&](const Vector3& point) {
        GeneralizedNode node = rigidBody(static_cast<int>(nodes.size()) + 1, nextSubnodeId, {rotation * point});
        node.kind = QStringLiteral("Single node");
        nodes.push_back(node);
        return node.subnodes.front().id;
    };
    const auto addElement = [&](int a, int b, const QString& role, double length) {
        gt::model::Element element;
        element.id = static_cast<int>(elements.size()) + 1;
        element.name = QStringLiteral("%1 %2").arg(role).arg(element.id);
        element.role = role;
        element.analysisType = 1;
        element.stiffness = 1.0e7;
        element.restLength = length;
        element.subnodeIds = {a, b};
        elements.push_back(element);
    };
    std::vector<int> ends;
    for (const auto& strut : struts) {
        ends.push_back(addPoint(strut.first));
        ends.push_back(addPoint(strut.second));
        addElement(ends[ends.size() - 2], ends.back(), QStringLiteral("Strut"), (strut.second - strut.first).norm());
    }
    const auto endPoint = [&](int index) {
        const Segment& strut = struts[static_cast<std::size_t>(index / 2)];
        return index % 2 == 0 ? strut.first : strut.second;
    };
    for (const auto& [a, b] : cables) {
        addElement(ends[static_cast<std::size_t>(a)], ends[static_cast<std::size_t>(b)], QStringLiteral("Cable"),
                   (endPoint(b) - endPoint(a)).norm());
    }
    GuiModel model;
    model.replaceData(std::move(nodes), std::move(elements), {}, {}, {}, {}, {});
    return model;
}

// Struts as end-point index pairs into a shared point list (class 2 when points are shared).
GuiModel sharedStrutModel(const std::vector<Vector3>& points, const std::vector<std::pair<int, int>>& struts) {
    std::vector<GeneralizedNode> nodes;
    std::vector<gt::model::Element> elements;
    int nextSubnodeId = 1;
    std::vector<int> subnodeOf;
    for (const Vector3& point : points) {
        GeneralizedNode node = rigidBody(static_cast<int>(nodes.size()) + 1, nextSubnodeId, {genericRotation() * point});
        node.kind = QStringLiteral("Single node");
        subnodeOf.push_back(node.subnodes.front().id);
        nodes.push_back(node);
    }
    for (const auto& [a, b] : struts) {
        gt::model::Element element;
        element.id = static_cast<int>(elements.size()) + 1;
        element.name = QStringLiteral("Strut %1").arg(element.id);
        element.role = QStringLiteral("Strut");
        element.analysisType = 1;
        element.stiffness = 1.0e7;
        element.restLength = (points[static_cast<std::size_t>(b)] - points[static_cast<std::size_t>(a)]).norm();
        element.subnodeIds = {subnodeOf[static_cast<std::size_t>(a)], subnodeOf[static_cast<std::size_t>(b)]};
        elements.push_back(element);
    }
    GuiModel model;
    model.replaceData(std::move(nodes), std::move(elements), {}, {}, {}, {}, {});
    return model;
}

// `model` plus one more strut between two new single nodes (coordinates after genericRotation).
GuiModel withExtraStrut(const GuiModel& model, const Segment& strut) {
    std::vector<GeneralizedNode> nodes = model.generalizedNodes();
    std::vector<gt::model::Element> elements = model.elements();
    int nextNodeId = 0;
    int nextSubnodeId = 0;
    int nextElementId = 0;
    for (const auto& node : nodes) {
        nextNodeId = std::max(nextNodeId, node.id);
        for (const auto& subnode : node.subnodes) {
            nextSubnodeId = std::max(nextSubnodeId, subnode.id);
        }
    }
    for (const auto& element : elements) {
        nextElementId = std::max(nextElementId, element.id);
    }
    ++nextSubnodeId;
    std::vector<int> ends;
    for (const Vector3& point : {strut.first, strut.second}) {
        GeneralizedNode node = rigidBody(++nextNodeId, nextSubnodeId, {genericRotation() * point});
        node.kind = QStringLiteral("Single node");
        ends.push_back(node.subnodes.front().id);
        nodes.push_back(node);
    }
    gt::model::Element element;
    element.id = nextElementId + 1;
    element.name = QStringLiteral("Strut %1").arg(element.id);
    element.role = QStringLiteral("Strut");
    element.analysisType = 1;
    element.stiffness = 1.0e7;
    element.restLength = (strut.second - strut.first).norm();
    element.subnodeIds = {ends[0], ends[1]};
    elements.push_back(element);
    GuiModel result;
    result.replaceData(std::move(nodes), std::move(elements), {}, {}, {}, {}, {});
    return result;
}

std::vector<Segment> prismStruts(int n) {
    std::vector<Segment> struts;
    const double twist = M_PI / 2.0 + M_PI / n;
    for (int i = 0; i < n; ++i) {
        const double t0 = 2.0 * M_PI * i / n;
        struts.push_back({Vector3(std::cos(t0), std::sin(t0), 0.0),
                          Vector3(std::cos(t0 + twist), std::sin(t0 + twist), 1.5)});
    }
    return struts;
}

std::vector<Segment> octahedronStruts() {
    std::vector<Segment> struts;
    for (int s : {-1, 1}) {
        struts.push_back({Vector3(-1, 0, 0.5 * s), Vector3(1, 0, 0.5 * s)});
        struts.push_back({Vector3(0.5 * s, -1, 0), Vector3(0.5 * s, 1, 0)});
        struts.push_back({Vector3(0, 0.5 * s, -1), Vector3(0, 0.5 * s, 1)});
    }
    return struts;
}

TopologyFindingResult runTopology(const GuiModel& model, GuiModel* designed, TopologyFindingOptions options = {}) {
    return TopologyFindingService::run(model, designed, options);
}

// Every unsupported body (single node or rigid body) of the design is in equilibrium: the
// member forces on it have zero resultant force and moment.
void checkEquilibrium(const GuiModel& designed, const QString& label) {
    std::set<int> supportedSubnodes;
    for (const auto& constraint : designed.constraints()) {
        supportedSubnodes.insert(constraint.subnodeIds.begin(), constraint.subnodeIds.end());
    }
    std::map<int, int> bodyOf;
    std::map<int, Vector3> center;
    std::map<int, bool> supported;
    for (const auto& node : designed.generalizedNodes()) {
        Vector3 sum = Vector3::Zero();
        for (const auto& subnode : node.subnodes) {
            bodyOf[subnode.id] = node.id;
            sum += subnode.preciseLocalCoord;
            supported[node.id] = supported[node.id] || supportedSubnodes.contains(subnode.id);
        }
        center[node.id] = sum / static_cast<double>(std::max<std::size_t>(1, node.subnodes.size()));
    }
    std::map<int, Vector3> force;
    std::map<int, Vector3> moment;
    for (const auto& element : designed.elements()) {
        const Vector3 a = designed.findSubnode(element.subnodeIds[0])->preciseLocalCoord;
        const Vector3 b = designed.findSubnode(element.subnodeIds[1])->preciseLocalCoord;
        const Vector3 pull = element.forceValue * (b - a).normalized();  // on end a, towards b
        for (const auto& [subnodeId, point, f] : {std::tuple{element.subnodeIds[0], a, pull},
                                                  std::tuple{element.subnodeIds[1], b, Vector3(-pull)}}) {
            const int body = bodyOf.at(subnodeId);
            force.try_emplace(body, Vector3::Zero());
            moment.try_emplace(body, Vector3::Zero());
            force[body] += f;
            moment[body] += (point - center[body]).cross(f);
        }
    }
    const double tolerance = 1.0e-4 * TopologyFindingOptions().targetElementForce;
    for (const auto& [body, f] : force) {
        if (supported[body]) {
            continue;
        }
        require(f.norm() < tolerance && moment[body].norm() < tolerance * 2.0,
                label + QStringLiteral(": body %1 in equilibrium (force %2, moment %3)")
                            .arg(body)
                            .arg(f.norm(), 0, 'g', 3)
                            .arg(moment[body].norm(), 0, 'g', 3));
    }
}

// Shared invariants of every successful run.
void checkResult(const TopologyFindingResult& result, const GuiModel& designed, const QString& label) {
    checkEquilibrium(designed, label);
    require(result.finalStability.classification == QStringLiteral("stable"),
            label + QStringLiteral(": stable (%1)").arg(result.runtimeMessage));
    require(result.finalMinEigenvalue > 0.0, label + QStringLiteral(": positive tangent stiffness"));
    require(result.finalSelfStressCount >= 1, label + QStringLiteral(": has a self-stress"));
    require(static_cast<int>(designed.elements().size())
                == result.finalElementCount + result.fixedStrutCount + result.fixedCableCount,
            label + QStringLiteral(": design model holds the final and kept members"));
    int selected = 0;
    for (const auto& edge : result.candidateEdgeTable) {
        selected += edge.selected ? 1 : 0;
    }
    require(selected == result.finalElementCount, label + QStringLiteral(": candidate table marks the final members"));
    require(!result.history.empty() && result.history.back().phase == QStringLiteral("final"),
            label + QStringLiteral(": history ends with the final layout"));
    // The history reads as a process: every step belongs to a round, and the stages run in
    // order (sparse search, pruning, MILP, pruning of the MILP result, final layout).
    const auto stageOf = [](const gt::analysis::TopologyHistoryRecord& record) {
        if (record.groupKind == QStringLiteral("run") || record.groupKind == QStringLiteral("repair")) return 0;
        if (record.groupKind == QStringLiteral("prune")) return 1;
        if (record.groupKind == QStringLiteral("milp")) return 2;
        if (record.groupKind == QStringLiteral("prune_milp")) return 3;
        if (record.groupKind == QStringLiteral("final")) return 4;
        return -1;
    };
    int previousStage = 0;
    for (const auto& record : result.history) {
        const int stage = stageOf(record);
        require(stage >= previousStage, label + QStringLiteral(": history stages in order (%1 after stage %2)")
                                                    .arg(record.groupKind)
                                                    .arg(previousStage));
        require(stage == 4 || record.group > 0, label + QStringLiteral(": step tagged with its round"));
        previousStage = stage;
    }
    double maxForce = 0.0;
    for (const auto& element : designed.elements()) {
        maxForce = std::max(maxForce, std::abs(element.forceValue));
        const double length = designed.sequenceLengthPrecise(element.subnodeIds);
        if (element.role == QStringLiteral("Cable")) {
            require(element.forceValue > 0.0 && element.restLength < length,
                    label + QStringLiteral(": cable %1 is pretensioned").arg(element.id));
        } else if (element.role == QStringLiteral("Strut")) {
            require(element.forceValue < 0.0 && element.restLength > length,
                    label + QStringLiteral(": strut %1 is compressed").arg(element.id));
        }
    }
    require(std::abs(maxForce - TopologyFindingOptions().targetElementForce) < 1.0e-6,
            label + QStringLiteral(": forces scaled to the target maximum"));
}

Vector3 rotateVector(const Vector3& w, const Vector3& d) {
    const double angle = w.norm();
    return angle < 1.0e-300 ? d : Vector3(Eigen::AngleAxisd(angle, w / angle) * d);
}

// The analytic member gradient/Hessian against central differences of the exact length
// under rigid motions x = c + v + exp(w / radius) (p - c).
void analyticMemberDerivatives() {
    GuiModel model = modelFromBodies({{Vector3(0.1, 0.2, 0.0), Vector3(1.3, -0.2, 0.4), Vector3(0.4, 0.9, -0.3)},
                                      {Vector3(2.5, 0.3, 1.1), Vector3(3.1, 1.2, 0.2), Vector3(2.2, -0.8, 0.7)}});
    TopologyGroundStructure structure = TopologyGroundStructure::build(model, false);
    require(structure.dofCount() == 12, QStringLiteral("two rigid bodies have 12 dofs"));
    const auto& bodyA = structure.bodies()[0];
    const auto& bodyB = structure.bodies()[1];
    TopologyGroundStructure::Member member;
    member.subnodeIds = {2, 5};
    member.ownerNodeIds = {1, 2};
    member.bodies = {0, 1};
    member.points = {Vector3(1.3, -0.2, 0.4), Vector3(3.1, 1.2, 0.2)};
    member.length = (member.points[1] - member.points[0]).norm();
    structure.addMember(member);

    const auto length = [&](const Vector& q) {
        const Vector3 a = bodyA.center + q.segment<3>(0)
                          + rotateVector(q.segment<3>(3) / bodyA.radius, member.points[0] - bodyA.center);
        const Vector3 b = bodyB.center + q.segment<3>(6)
                          + rotateVector(q.segment<3>(9) / bodyB.radius, member.points[1] - bodyB.center);
        return (b - a).norm();
    };
    const auto stencil = structure.memberStencil(0);
    const Matrix hessian = structure.memberHessian(0);
    require(stencil.size == 12, QStringLiteral("member stencil spans both bodies"));
    const double h = 1.0e-4;
    for (int i = 0; i < 12; ++i) {
        Vector ei = Vector::Zero(12);
        ei(stencil.dofs[static_cast<std::size_t>(i)]) = h;
        const double gradient = (length(ei) - length(-ei)) / (2.0 * h);
        require(std::abs(gradient - stencil.gradient[static_cast<std::size_t>(i)]) < 1.0e-7,
                QStringLiteral("gradient %1: fd %2 vs %3").arg(i).arg(gradient).arg(stencil.gradient[static_cast<std::size_t>(i)]));
        for (int j = 0; j < 12; ++j) {
            Vector ej = Vector::Zero(12);
            ej(stencil.dofs[static_cast<std::size_t>(j)]) = h;
            const double second =
                (length(ei + ej) - length(ei - ej) - length(-ei + ej) + length(-ei - ej)) / (4.0 * h * h);
            require(std::abs(second - hessian(i, j)) < 1.0e-5,
                    QStringLiteral("hessian %1,%2: fd %3 vs %4").arg(i).arg(j).arg(second).arg(hessian(i, j)));
        }
    }
}

void classicPrisms() {
    for (int n : {3, 4, 6}) {
        GuiModel designed;
        const auto result = runTopology(strutModel(prismStruts(n), true), &designed);
        const QString label = QStringLiteral("%1-strut prism").arg(n);
        checkResult(result, designed, label);
        require(result.finalElementCount == 3 * n,
                label + QStringLiteral(": %1 cables (got %2)").arg(3 * n).arg(result.finalElementCount));
        require(result.finalPositiveForceRatio == 1.0, label + QStringLiteral(": cables only"));
        require(result.finalSelfStressCount == 1, label + QStringLiteral(": single self-stress"));
    }
}

void expandedOctahedron() {
    // Axis-aligned struts hit the solver's two-angle strut parametrization singularity; the
    // topology search uses its own rotation-vector model and must not care.
    for (bool rotate : {false, true}) {
        GuiModel designed;
        const auto result = runTopology(strutModel(octahedronStruts(), rotate), &designed);
        const QString label = rotate ? QStringLiteral("octahedron (rotated)") : QStringLiteral("octahedron");
        checkResult(result, designed, label);
        require(result.finalElementCount == 24, label + QStringLiteral(": 24 cables (got %1)").arg(result.finalElementCount));
        require(result.finalForceRatio < 1.0 + 1.0e-6, label + QStringLiteral(": uniform cable forces"));
    }
}

// Two interlocking bodies: base plate with a mast and a hanging top plate with a mast.
GuiModel tableModel() {
    std::vector<Vector3> lower;
    std::vector<Vector3> upper;
    for (int i = 0; i < 3; ++i) {
        const double t = 2.0 * M_PI * i / 3.0;
        lower.push_back(Vector3(std::cos(t), std::sin(t), 0.0));
        upper.push_back(Vector3(std::cos(t + M_PI / 3.0), std::sin(t + M_PI / 3.0), 1.0));
    }
    lower.push_back(Vector3(0.0, 0.0, 0.7));
    upper.push_back(Vector3(0.0, 0.0, 0.3));
    return modelFromBodies({lower, upper});
}

void tensegrityTable() {
    // Hanging a plate on a single anchor leaves it free to swing: the four cables meeting at
    // the lower mast top are not a solution, five are.
    GuiModel designed;
    const auto result = runTopology(tableModel(), &designed);
    checkResult(result, designed, QStringLiteral("table"));
    require(result.finalElementCount == 5, QStringLiteral("table: 5 cables (got %1)").arg(result.finalElementCount));
    require(result.searchMethod == QStringLiteral("milp_optimal"), QStringLiteral("table: minimality proven"));
    std::set<int> lowerAnchors;
    for (const auto& element : designed.elements()) {
        for (int subnodeId : element.subnodeIds) {
            if (subnodeId <= 4) {
                lowerAnchors.insert(subnodeId);
            }
        }
    }
    require(lowerAnchors.size() >= 3, QStringLiteral("table: the base plate is held at several anchors"));

    // Post-processing: four stages of panels, the layouts handed on to the next stage first.
    using gt::mainwindow_tasks::TopologyGalleryStage;
    const auto ground = gt::mainwindow_tasks::topologyGallerySection(result, TopologyGalleryStage::GroundStructure);
    require(ground.panels.size() == 1 && ground.panels.front().groundStructure
                && ground.panels.front().memberCandidateIndices.size() == result.candidateEdgeTable.size(),
            QStringLiteral("table: ground structure panel"));
    const auto sparse = gt::mainwindow_tasks::topologyGallerySection(result, TopologyGalleryStage::SparseLp);
    const auto pruning = gt::mainwindow_tasks::topologyGallerySection(result, TopologyGalleryStage::Prune);
    const auto milp = gt::mainwindow_tasks::topologyGallerySection(result, TopologyGalleryStage::Milp);
    require(ground.title.startsWith(QStringLiteral("① 基结构")) && sparse.title.startsWith(QStringLiteral("② 稀疏 LP"))
                && pruning.title.startsWith(QStringLiteral("③ 剪枝")) && milp.title.startsWith(QStringLiteral("④ MILP")),
            QStringLiteral("table: stage titles"));
    const auto sparseRecords = std::count_if(result.history.begin(), result.history.end(), [](const auto& record) {
        return record.phase == QStringLiteral("sparse_lp") || record.phase == QStringLiteral("stable_layout");
    });
    require(static_cast<long long>(sparse.panels.size()) == sparseRecords, QStringLiteral("table: one panel per LP layout"));
    std::size_t handedOn = 0;
    while (handedOn < sparse.panels.size() && sparse.panels[handedOn].adopted) {
        require(sparse.panels[handedOn].badge == QStringLiteral("→ 剪枝 %1").arg(handedOn + 1),
                QStringLiteral("table: pruned LP layouts first, in pruning order"));
        ++handedOn;
    }
    require(handedOn == pruning.panels.size() && handedOn > 0, QStringLiteral("table: every pruned layout comes from the LP stage"));
    for (std::size_t i = handedOn; i < sparse.panels.size(); ++i) {
        require(!sparse.panels[i].adopted, QStringLiteral("table: only pruned LP layouts are marked"));
        require(i + 1 == sparse.panels.size() || sparse.panels[i].dimmed <= sparse.panels[i + 1].dimmed,
                QStringLiteral("table: unstable LP layouts last"));
    }
    require(pruning.panels.front().adopted && pruning.panels.front().badge == QStringLiteral("→ MILP")
                && std::count_if(pruning.panels.begin(), pruning.panels.end(), [](const auto& panel) { return panel.adopted; }) == 1,
            QStringLiteral("table: the pruned layout the MILP starts from comes first"));
    require(milp.panels.front().adopted && milp.panels.front().badge == QStringLiteral("最终采用")
                && milp.panels.front().memberCandidateIndices == result.history.back().activeCandidateIndices
                && static_cast<int>(milp.panels.front().memberCandidateIndices.size()) == result.finalElementCount,
            QStringLiteral("table: the adopted result leads the MILP stage"));

    // With its C3 symmetry imposed the table becomes the classic central tie plus six
    // perimeter cables of equal force.
    TopologyFindingOptions options;
    options.symmetry = QStringLiteral("rotation");
    GuiModel symmetric;
    const auto symmetricResult = runTopology(tableModel(), &symmetric, options);
    checkResult(symmetricResult, symmetric, QStringLiteral("symmetric table"));
    require(symmetricResult.finalElementCount == 7,
            QStringLiteral("symmetric table: 7 cables (got %1)").arg(symmetricResult.finalElementCount));
    std::vector<double> perimeter;
    for (const auto& element : symmetric.elements()) {
        if (element.forceValue < 99.999) {
            perimeter.push_back(element.forceValue);
        }
    }
    require(perimeter.size() == 6, QStringLiteral("symmetric table: six perimeter cables"));
    for (double force : perimeter) {
        require(std::abs(force - perimeter.front()) < 1.0e-6, QStringLiteral("symmetric table: equal perimeter forces"));
    }
}

// The base plate held by redundant supports (three corners fixed in x, y and z): relative to
// the fixed base the hanging plate needs the same five cables as the free table. Redundant
// supports leave reactions unbounded along their self-equilibrated combinations, which the
// minimal-member search must tolerate.
void supportedTable() {
    GuiModel model = tableModel();
    std::vector<gt::model::Constraint> constraints;
    for (int subnodeId : {1, 2, 3}) {
        gt::model::Constraint support;
        support.id = subnodeId;
        support.name = QStringLiteral("Support %1").arg(subnodeId);
        support.type = QStringLiteral("Support");
        support.subnodeIds = {subnodeId};
        support.fixedTranslations = {true, true, true};
        constraints.push_back(support);
    }
    model.replaceData(model.generalizedNodes(), {}, {}, {}, {}, {}, constraints);
    TopologyFindingOptions options;
    options.useSupportReactions = true;
    GuiModel designed;
    const auto result = runTopology(model, &designed, options);
    checkResult(result, designed, QStringLiteral("supported table"));
    require(result.finalElementCount == 5,
            QStringLiteral("supported table: 5 cables (got %1, %2)").arg(result.finalElementCount).arg(result.runtimeMessage));
    require(result.searchMethod == QStringLiteral("milp_optimal"),
            QStringLiteral("supported table: minimality proven (%1)").arg(result.runtimeMessage));
}

void symmetryReducesSearch() {
    TopologyFindingOptions options;
    options.symmetry = QStringLiteral("all");
    GuiModel designed;
    const auto prism = runTopology(strutModel(prismStruts(3), true), &designed, options);
    checkResult(prism, designed, QStringLiteral("D3 prism"));
    require(prism.symmetryOrder == 6, QStringLiteral("prism: D3 detected (order %1)").arg(prism.symmetryOrder));
    require(prism.designGroupCount == 3, QStringLiteral("prism: 12 candidates in 3 orbits (got %1)").arg(prism.designGroupCount));
    require(prism.finalElementCount == 9, QStringLiteral("prism: 9 cables"));

    const auto octahedron = runTopology(strutModel(octahedronStruts(), true), &designed, options);
    checkResult(octahedron, designed, QStringLiteral("Th octahedron"));
    require(octahedron.symmetryOrder == 24, QStringLiteral("octahedron: order 24 (got %1)").arg(octahedron.symmetryOrder));
    require(octahedron.designGroupCount == 4, QStringLiteral("octahedron: 4 orbits (got %1)").arg(octahedron.designGroupCount));
    require(octahedron.finalElementCount == 24, QStringLiteral("octahedron: 24 cables"));
    require(octahedron.searchMethod == QStringLiteral("milp_optimal"), QStringLiteral("octahedron: minimality proven"));

    // Coordinates that are symmetric only up to float noise are snapped before forces are
    // tied together; otherwise the non-generic self-stress would vanish.
    std::vector<Segment> noisy = prismStruts(3);
    const double noise[] = {3e-7, -2e-7, 1e-7, 4e-7, -3e-7, 2e-7};
    for (std::size_t i = 0; i < noisy.size(); ++i) {
        noisy[i].first(0) += noise[(2 * i) % 6];
        noisy[i].second(1) += noise[(2 * i + 1) % 6];
    }
    options.symmetry = QStringLiteral("rotation");
    const auto snapped = runTopology(strutModel(noisy, false), &designed, options);
    checkResult(snapped, designed, QStringLiteral("near-symmetric prism"));
    require(snapped.symmetryOrder == 6 && snapped.finalElementCount == 9,
            QStringLiteral("near-symmetric prism: symmetric 9-cable layout (order %1, %2 cables)")
                .arg(snapped.symmetryOrder)
                .arg(snapped.finalElementCount));
}

// Separated boxes cannot be stressed by cables alone; struts make it possible.
void separatedBoxesNeedStruts() {
    const auto box = [](const Vector3& center) {
        std::vector<Vector3> corners;
        for (int x : {-1, 1}) {
            for (int y : {-1, 1}) {
                for (int z : {-1, 1}) {
                    corners.push_back(center + 0.25 * Vector3(x, y, z));
                }
            }
        }
        return corners;
    };
    const GuiModel model = modelFromBodies({box(Vector3(0, 0, 0)), box(Vector3(1.5, 0, 0)), box(Vector3(0.7, 1.4, 0))});
    bool failed = false;
    try {
        GuiModel designed;
        runTopology(model, &designed);
    } catch (const std::exception& error) {
        failed = QString::fromLocal8Bit(error.what()).contains(QStringLiteral("tension-only"));
    }
    require(failed, QStringLiteral("boxes: cable-only search reports that no tension-only self-stress exists"));

    TopologyFindingOptions options;
    options.allowStrutMembers = true;
    GuiModel designed;
    const auto result = runTopology(model, &designed, options);
    checkResult(result, designed, QStringLiteral("boxes with struts"));
    require(result.finalPositiveForceRatio < 1.0, QStringLiteral("boxes with struts: uses struts"));
    // Corner anchors sit on the bodies' own hulls: candidates leaving them outwards are valid.
    require(result.initialCandidateCount > 0, QStringLiteral("boxes: surface anchors produce candidates"));
}
// Struts drawn as Strut elements between single nodes are kept as rigid, compressed bars:
// the classic cable layouts appear around them.
void keptStrutElements() {
    for (int n : {3, 4, 6}) {
        GuiModel designed;
        const auto result = runTopology(pointStrutModel(prismStruts(n), true), &designed);
        const QString label = QStringLiteral("kept-strut %1-prism").arg(n);
        checkResult(result, designed, label);
        require(result.fixedStrutCount == n && result.fixedCableCount == 0,
                label + QStringLiteral(": %1 kept struts (got %2)").arg(n).arg(result.fixedStrutCount));
        require(result.finalElementCount == 3 * n,
                label + QStringLiteral(": %1 cables (got %2)").arg(3 * n).arg(result.finalElementCount));
        require(result.finalPositiveForceRatio == 1.0, label + QStringLiteral(": new members are cables"));
        require(result.finalSelfStressCount == 1, label + QStringLiteral(": single self-stress"));
    }
    for (bool rotate : {false, true}) {
        GuiModel designed;
        const auto result = runTopology(pointStrutModel(octahedronStruts(), rotate), &designed);
        const QString label = rotate ? QStringLiteral("kept-strut octahedron (rotated)") : QStringLiteral("kept-strut octahedron");
        checkResult(result, designed, label);
        require(result.finalElementCount == 24, label + QStringLiteral(": 24 cables (got %1)").arg(result.finalElementCount));
        // The force ratio covers the cables only, although the struts carry more.
        require(result.finalForceRatio < 1.0 + 1.0e-6,
                label + QStringLiteral(": uniform cable forces (ratio %1)").arg(result.finalForceRatio));
        double strutForce = 0.0;
        for (const auto& element : designed.elements()) {
            if (element.role == QStringLiteral("Strut")) {
                strutForce = std::max(strutForce, -element.forceValue);
            }
        }
        require(std::abs(strutForce - TopologyFindingOptions().targetElementForce) < 1.0e-6,
                label + QStringLiteral(": struts carry the largest force"));
    }

    // Symmetry has to map struts onto struts; equal-force orbits then cover struts as well.
    TopologyFindingOptions symmetric;
    symmetric.symmetry = QStringLiteral("all");
    GuiModel designed;
    const auto prism = runTopology(pointStrutModel(prismStruts(3), true), &designed, symmetric);
    checkResult(prism, designed, QStringLiteral("symmetric kept-strut prism"));
    require(prism.symmetryOrder == 6, QStringLiteral("kept-strut prism: D3 (order %1)").arg(prism.symmetryOrder));
    require(prism.finalElementCount == 9, QStringLiteral("kept-strut prism: 9 cables"));
    std::vector<double> strutForces;
    for (const auto& element : designed.elements()) {
        if (element.role == QStringLiteral("Strut")) {
            strutForces.push_back(element.forceValue);
        }
    }
    require(strutForces.size() == 3, QStringLiteral("kept-strut prism: three struts"));
    for (double force : strutForces) {
        require(std::abs(force - strutForces.front()) < 1.0e-6, QStringLiteral("kept-strut prism: equal strut forces"));
    }

    // Without keeping them, the single nodes alone cannot be stressed by cables.
    TopologyFindingOptions dropStruts;
    dropStruts.keepExistingStruts = false;
    bool failed = false;
    try {
        runTopology(pointStrutModel(prismStruts(3), true), &designed, dropStruts);
    } catch (const std::exception& error) {
        failed = QString::fromLocal8Bit(error.what()).contains(QStringLiteral("tension-only"));
    }
    require(failed, QStringLiteral("dropped struts: no tension-only self-stress among free nodes"));
}

// Kept cables stay as they are; the search only adds what is missing.
void keptCables() {
    // Ends 2i (bottom) and 2i+1 (top) of a 3-strut prism: keep both triangles.
    const std::vector<std::pair<int, int>> rings = {{0, 2}, {2, 4}, {4, 0}, {1, 3}, {3, 5}, {5, 1}};
    TopologyFindingOptions options;
    options.keepExistingCables = true;
    GuiModel designed;
    const auto result = runTopology(pointStrutModel(prismStruts(3), true, rings), &designed, options);
    checkResult(result, designed, QStringLiteral("kept rings"));
    require(result.fixedStrutCount == 3 && result.fixedCableCount == 6,
            QStringLiteral("kept rings: 3 struts and 6 cables kept (got %1, %2)").arg(result.fixedStrutCount).arg(result.fixedCableCount));
    require(result.finalElementCount == 3, QStringLiteral("kept rings: 3 new cables (got %1)").arg(result.finalElementCount));
    require(result.finalSelfStressCount == 1, QStringLiteral("kept rings: single self-stress"));

    // Not kept, the ring cables are removed and found again.
    GuiModel redesigned;
    const auto again = runTopology(pointStrutModel(prismStruts(3), true, rings), &redesigned);
    checkResult(again, redesigned, QStringLiteral("dropped rings"));
    require(again.fixedCableCount == 0 && again.finalElementCount == 9, QStringLiteral("dropped rings: 9 cables found"));
}

// Class 2: two V's whose struts share their apexes (pin joints), interlocked like the table's
// masts. Every strut end, the shared apexes included, must end up with cables.
void classTwoStruts() {
    const auto doubleV = [](double lowerApex, double upperApex) {
        const std::vector<Vector3> points = {Vector3(-1, 0, 0), Vector3(0, 0, upperApex), Vector3(1, 0, 0),
                                             Vector3(0, -1, 1.2), Vector3(0, 0, lowerApex), Vector3(0, 1, 1.2)};
        return sharedStrutModel(points, {{0, 1}, {1, 2}, {3, 4}, {4, 5}});
    };
    GuiModel designed;
    const auto result = runTopology(doubleV(0.3, 0.9), &designed);
    checkResult(result, designed, QStringLiteral("double V"));
    require(result.fixedStrutCount == 4 && result.finalElementCount == 7,
            QStringLiteral("double V: 7 cables around 4 struts (got %1)").arg(result.runtimeMessage));
    require(result.searchMethod == QStringLiteral("milp_optimal"), QStringLiteral("double V: minimality proven"));
    require(!result.runtimeMessage.contains(QStringLiteral("warning")), QStringLiteral("double V: struts inside the band"));
}

// Incremental design: a finished prism kept as it is, plus a strut along its axis that sticks
// out at both ends. Only the new strut needs cables; the kept cables count as participation.
void keptModule() {
    GuiModel module;
    runTopology(pointStrutModel(prismStruts(3), true), &module);
    TopologyFindingOptions options;
    options.keepExistingCables = true;
    GuiModel designed;
    const auto result =
        runTopology(withExtraStrut(module, {Vector3(0.05, 0.02, -0.5), Vector3(-0.03, 0.04, 2.0)}), &designed, options);
    checkResult(result, designed, QStringLiteral("kept module"));
    require(result.fixedStrutCount == 4 && result.fixedCableCount == 9,
            QStringLiteral("kept module: 4 struts and 9 cables kept (%1)").arg(result.runtimeMessage));
    require(result.finalElementCount == 6, QStringLiteral("kept module: 6 new cables (got %1)").arg(result.finalElementCount));
    require(result.searchMethod == QStringLiteral("milp_optimal"), QStringLiteral("kept module: minimality proven"));
    require(!result.runtimeMessage.contains(QStringLiteral("warning")), QStringLiteral("kept module: struts inside the band"));

    // A finished module needs nothing more.
    GuiModel unchanged;
    const auto nothing = runTopology(module, &unchanged, options);
    checkResult(nothing, unchanged, QStringLiteral("finished module"));
    require(nothing.finalElementCount == 0 && nothing.fixedCableCount == 9,
            QStringLiteral("finished module: no new members (%1)").arg(nothing.runtimeMessage));

    // Two separate modules side by side cannot be joined by cables alone (nothing pushes them
    // apart). The search must say so instead of returning a "self-stress" made of round-off.
    GuiModel sideBySide = module;
    for (const auto& strut : prismStruts(3)) {
        sideBySide = withExtraStrut(sideBySide, {strut.first + Vector3(2.4, 0.3, 0.2), strut.second + Vector3(2.4, 0.3, 0.2)});
    }
    bool rejected = false;
    try {
        GuiModel joined;
        runTopology(sideBySide, &joined, options);
    } catch (const std::exception&) {
        rejected = true;
    }
    require(rejected, QStringLiteral("side-by-side modules: no fake self-stress"));
}

// A 5-prism with every strut end moved by up to 0.18 (deterministically), so its minimal
// layouts are not unique by symmetry.
std::vector<Segment> irregularPrismStruts() {
    auto struts = prismStruts(5);
    for (int i = 0; i < 5; ++i) {
        auto& strut = struts[static_cast<std::size_t>(i)];
        for (int e = 0; e < 2; ++e) {
            Vector3& point = e == 0 ? strut.first : strut.second;
            for (int c = 0; c < 3; ++c) {
                point(c) += 0.18 * std::sin(1.7 + 2.3 * i + 3.1 * e + 1.3 * c + 2.1 + 1.11 * i);
            }
        }
    }
    return struts;
}

// Direction (non-)uniformity (2 r + q) / m of the forces on a node, read off 26 sample
// directions: 0 for evenly spread directions in any orientation, opposite pair and coplanar
// 120-degree triple best for their counts, sign-aware (unlike sum e e^T). Directions along
// the samples give exact values.
void directionUniformityMeasure() {
    using gt::analysis::topologyDirectionUniformity;
    const auto value = [](std::vector<Vector3> directions) {
        std::vector<gt::math::Vector> converted;
        for (const Vector3& direction : directions) {
            converted.push_back(direction);
        }
        return topologyDirectionUniformity(converted);
    };
    const auto near = [](double actual, double expected) { return std::abs(actual - expected) < 1.0e-12; };
    const double c = std::cos(2.0 * M_PI / 3.0);
    const double t = std::sin(2.0 * M_PI / 3.0);
    const Vector3 x = Vector3::UnitX();
    const Vector3 y = Vector3::UnitY();
    const Vector3 z = Vector3::UnitZ();
    require(near(value({x}), 8.0 / 3.0), QStringLiteral("direction uniformity: one member"));
    require(near(value({x, -x}), 2.0 / 3.0), QStringLiteral("direction uniformity: opposite pair"));
    require(near(value({x, y}), std::sqrt(2.0) + 1.0 / 3.0), QStringLiteral("direction uniformity: perpendicular pair"));
    require(value({x, Vector3(c, t, 0.0)}) > value({x, -x}) + 0.1, QStringLiteral("direction uniformity: opposite pair is the best pair"));
    require(near(value({x, Vector3(c, t, 0.0), Vector3(c, -t, 0.0)}), 1.0 / 3.0),
            QStringLiteral("direction uniformity: coplanar 120-degree triple"));
    require(near(value({x, -x, y}), 1.0), QStringLiteral("direction uniformity: T-shaped triple"));
    require(near(value({x, y, z}), 2.0 * std::sqrt(3.0) / 3.0), QStringLiteral("direction uniformity: one-sided orthogonal triple"));
    require(near(value({x, -x, y, -y}), 1.0 / 3.0), QStringLiteral("direction uniformity: planar cross"));
    require(near(value({x, -x, x, -x}), 2.0 / 3.0), QStringLiteral("direction uniformity: collinear pairs"));
    require(near(value({Vector3(1, 1, 1), Vector3(1, -1, -1), Vector3(-1, 1, -1), Vector3(-1, -1, 1)}), 0.0),
            QStringLiteral("direction uniformity: regular tetrahedron (unnormalized input)"));
    require(near(value({x, -x, y, -y, z, -z}), 0.0), QStringLiteral("direction uniformity: octahedron"));
    // Off the sample directions: perfect spreads stay 0, others are slightly underestimated.
    const Eigen::Matrix3d rotation = genericRotation();
    require(value({rotation * Vector3(1, 1, 1), rotation * Vector3(1, -1, -1), rotation * Vector3(-1, 1, -1),
                   rotation * Vector3(-1, -1, 1)})
                < 1.0e-12,
            QStringLiteral("direction uniformity: rotated tetrahedron"));
    const double exact = std::sqrt(2.0) + 1.0 / 3.0;
    const double rotated = value({rotation * x, rotation * y});
    require(rotated <= exact + 1.0e-12 && rotated >= 0.9 * exact,
            QStringLiteral("direction uniformity: rotated perpendicular pair %1 within 10% below %2").arg(rotated).arg(exact));
}

// Selectable MILP objectives: under the same member cap (the heuristic result's count) the
// default weighted-count result is a feasible layout for every objective, so an objective
// proven optimal never ends worse in its own measure. On the irregular prism the alternative
// objectives must actually move the layout.
void milpObjectives() {
    const std::vector<std::pair<QString, GuiModel>> models = {
        {QStringLiteral("table"), tableModel()},
        {QStringLiteral("kept-strut 4-prism"), pointStrutModel(prismStruts(4), true)},
        {QStringLiteral("irregular 5-prism"), pointStrutModel(irregularPrismStruts(), true)},
    };
    for (const auto& [name, model] : models) {
        GuiModel byCost;
        const auto cost = runTopology(model, &byCost);
        checkResult(cost, byCost, name + QStringLiteral(" (weighted count)"));
        require(cost.finalDirectionCoverage >= 0.0, name + QStringLiteral(": coverage reported"));
        require(std::isfinite(cost.finalDirectionUniformity) && cost.finalDirectionUniformity > 0.0,
                name + QStringLiteral(": direction uniformity reported (%1)").arg(cost.finalDirectionUniformity));

        TopologyFindingOptions uniform;
        uniform.objectiveCost = false;
        uniform.objectiveForceUniformity = true;
        GuiModel byUniformity;
        const auto uniformity = runTopology(model, &byUniformity, uniform);
        checkResult(uniformity, byUniformity, name + QStringLiteral(" (force uniformity)"));
        if (uniformity.searchMethod == QStringLiteral("milp_optimal")) {
            require(uniformity.finalForceRatio <= cost.finalForceRatio * (1.0 + 1.0e-6),
                    name + QStringLiteral(": force uniformity objective gives force ratio %1 <= %2")
                               .arg(uniformity.finalForceRatio)
                               .arg(cost.finalForceRatio));
        }

        TopologyFindingOptions spread;
        spread.objectiveCost = false;
        spread.objectiveDirectionUniformity = true;
        GuiModel byDirection;
        const auto direction = runTopology(model, &byDirection, spread);
        checkResult(direction, byDirection, name + QStringLiteral(" (direction uniformity)"));
        if (direction.searchMethod == QStringLiteral("milp_optimal")) {
            require(direction.finalDirectionUniformity <= cost.finalDirectionUniformity + 1.0e-9,
                    name + QStringLiteral(": direction objective gives direction uniformity %1 <= %2")
                               .arg(direction.finalDirectionUniformity)
                               .arg(cost.finalDirectionUniformity));
        }

        TopologyFindingOptions mixed;
        mixed.objectiveForceUniformity = true;
        mixed.objectiveDirectionUniformity = true;
        mixed.objectiveForceUniformityWeight = 2.0;
        GuiModel byMix;
        const auto mix = runTopology(model, &byMix, mixed);
        checkResult(mix, byMix, name + QStringLiteral(" (weighted mix)"));

        if (name == QStringLiteral("irregular 5-prism")) {
            require(uniformity.searchMethod == QStringLiteral("milp_optimal")
                        && direction.searchMethod == QStringLiteral("milp_optimal"),
                    name + QStringLiteral(": objectives proven optimal"));
            require(uniformity.finalForceRatio < cost.finalForceRatio * 0.95,
                    name + QStringLiteral(": force uniformity objective lowers the force ratio (%1 vs %2)")
                               .arg(uniformity.finalForceRatio)
                               .arg(cost.finalForceRatio));
            // Small but real on this instance (both proven optimal): the count-optimal layout is
            // already nearly direction-optimal.
            require(direction.finalDirectionUniformity < cost.finalDirectionUniformity - 1.0e-3,
                    name + QStringLiteral(": direction objective makes the directions more uniform (%1 vs %2)")
                               .arg(direction.finalDirectionUniformity)
                               .arg(cost.finalDirectionUniformity));
            for (const auto* result : {&uniformity, &direction, &mix}) {
                require(result->finalForceRatio <= result->options.maxForceRatio * (1.0 + 1.0e-6),
                        name + QStringLiteral(": objective result stays in the force band"));
            }
        }
    }
}

// Kept struts are obstacles: a member may not pass through one, but may leave its joints.
void strutObstacles() {
    GuiModel empty;
    gt::analysis::TopologyCollisionChecker checker(empty, 1.0e-8, true);
    checker.addSegmentObstacle(Vector3(-1, 0, 0), Vector3(1, 0, 0), 0.01);
    require(checker.blocked(Vector3(0, -1, 0.005), Vector3(0, 1, 0.005), {1, 2}),
            QStringLiteral("obstacle: crossing within the strut radius is blocked"));
    require(!checker.blocked(Vector3(0, -1, 0.05), Vector3(0, 1, 0.05), {1, 2}),
            QStringLiteral("obstacle: passing clear of the strut is free"));
    require(!checker.blocked(Vector3(1, 0, 0), Vector3(1.5, 1, 0.3), {1, 2}),
            QStringLiteral("obstacle: leaving a strut joint is free"));
    require(checker.blocked(Vector3(1, 0, 0), Vector3(-2, 0, 0), {1, 2}),
            QStringLiteral("obstacle: running back along the strut is blocked"));
}

struct MeshBody {
    int id = 0;
    std::vector<Vector3> anchors;
};

// A geometry-tab solid: meshed and anchored with the default rigid-body settings.
MeshBody addSolid(GuiModel& model, const gt::modelling::solid::Result& shape, const QString& name) {
    require(shape.ok(), name + QStringLiteral(": shape builds"));
    const gt::geometry::BuiltBody built =
        gt::geometry::buildBody(shape.shape, gt::geometry::RigidBodySettings(), gt::geometry::RigidTransform(), {1}, {1});
    require(built.ok(), name + QStringLiteral(": body builds"));
    std::vector<Subnode> anchors;
    for (std::size_t k = 0; k < built.anchorPoints.size(); ++k) {
        Subnode anchor;
        anchor.name = built.anchorNames[k];
        anchor.preciseLocalCoord = built.anchorPoints[k];
        anchors.push_back(anchor);
    }
    MeshBody body;
    body.id = model.addMeshSolidNode(name, QStringLiteral("Solid body"), built.vertices, built.faces, anchors, 0.0f, 0.0, built.faceGroups);
    body.anchors = built.anchorPoints;
    require(body.id > 0, name + QStringLiteral(": body added"));
    return body;
}

Vector3 anchorNear(const MeshBody& body, const Vector3& target) {
    return *std::min_element(body.anchors.begin(), body.anchors.end(), [&](const Vector3& lhs, const Vector3& rhs) {
        return (lhs - target).norm() < (rhs - target).norm();
    });
}

gt::modelling::solid::Placement placedAt(double x, double y, double z) {
    gt::modelling::solid::Placement placement;
    placement.origin = QVector3D(float(x), float(y), float(z));
    return placement;
}

// Solids as obstacles. Thin and nearby bodies used to slip through (the stretch skipped next to
// an anchor was 2% of the body at both member ends) and so did a member lying inside a body.
void bodyObstacles() {
    namespace solid = gt::modelling::solid;
    using gt::analysis::TopologyCollisionChecker;
    {
        GuiModel model;
        const MeshBody disc = addSolid(model, solid::makeCylinder(placedAt(0, 0, 0), 5.0, 0.1), QStringLiteral("thin disc"));
        const MeshBody block = addSolid(model, solid::makeBox(placedAt(0, 0, -3), 1.0, 1.0, 1.0), QStringLiteral("block"));
        const Vector3 corner = anchorNear(block, Vector3(0.5, 0.5, -2.0));
        TopologyCollisionChecker checker(model, 1.0e-8, true);
        require(checker.blocked(anchorNear(disc, Vector3(0, 0, 0.1)), corner, {disc.id, block.id}),
                QStringLiteral("thin disc: from its top centre down through the disc is blocked"));
        require(!checker.blocked(anchorNear(disc, Vector3(0, 0, 0)), corner, {disc.id, block.id}),
                QStringLiteral("thin disc: from its underside down is free"));
    }
    {
        GuiModel model;
        const MeshBody lower = addSolid(model, solid::makeCylinder(placedAt(0, 0, 0), 5.0, 1.0), QStringLiteral("lower disc"));
        const MeshBody upper = addSolid(model, solid::makeCylinder(placedAt(0, 0, 1.1), 0.3, 0.5), QStringLiteral("upper"));
        const Vector3 upperBottom = anchorNear(upper, Vector3(0, 0, 1.1));
        TopologyCollisionChecker checker(model, 1.0e-8, true);
        require(checker.blocked(anchorNear(lower, Vector3(0, 0, 0)), upperBottom, {lower.id, upper.id}),
                QStringLiteral("stacked: through the disc to a body 0.1 above it is blocked"));
        require(!checker.blocked(anchorNear(lower, Vector3(0, 0, 1)), upperBottom, {lower.id, upper.id}),
                QStringLiteral("stacked: across the gap is free"));
    }
    {
        GuiModel model;
        addSolid(model, solid::makeBox(placedAt(0, 0, 0), 2.0, 2.0, 10.0), QStringLiteral("column"));
        TopologyCollisionChecker checker(model, 1.0e-8, true);
        require(checker.blocked(Vector3(0, 0, 2), Vector3(0, 0, 8), {-1, -2}),
                QStringLiteral("overlap: a member wholly inside another body is blocked"));
        require(checker.blocked(Vector3(-3, 0, 5), Vector3(3, 0, 5), {-1, -2}),
                QStringLiteral("overlap: a member crossing another body is blocked"));
        require(!checker.blocked(Vector3(1.5, 0, 2), Vector3(1.5, 0, 8), {-1, -2}),
                QStringLiteral("overlap: a member beside the body is free"));
    }
    {
        // Anchors on curved edges and surfaces lie a chord height off the mesh (outside it on a
        // convex shape, inside on the bore of a tube): leaving them away from the body is free.
        GuiModel model;
        const MeshBody cylinder = addSolid(model, solid::makeCylinder(placedAt(0, 0, 0), 1.0, 2.0), QStringLiteral("cylinder"));
        const MeshBody sphere = addSolid(model, solid::makeSphere(placedAt(8, 0, 1), 1.0), QStringLiteral("sphere"));
        const MeshBody tube = addSolid(model, solid::makeTube(placedAt(16, 0, 0), 1.0, 0.6, 2.0), QStringLiteral("tube"));
        TopologyCollisionChecker checker(model, 1.0e-8, true);
        for (const auto& [body, centre] : {std::pair{cylinder, Vector3(0, 0, 1)}, std::pair{sphere, Vector3(8, 0, 1)}}) {
            for (const Vector3& anchor : body.anchors) {
                const Vector3 out = (anchor - centre).normalized();
                require(!checker.blocked(anchor, anchor + 2.0 * out, {body.id, -1}),
                        QStringLiteral("curved: leaving an anchor outwards is free"));
                require(checker.blocked(anchor, 2.0 * centre - anchor, {body.id, -1}),
                        QStringLiteral("curved: through the body to its far side is blocked"));
            }
        }
        const Vector3 axis(16, 0, 0);
        int boreAnchors = 0;
        for (const Vector3& anchor : tube.anchors) {
            Vector3 radial = anchor - axis;
            radial(2) = 0.0;
            if (std::abs(radial.norm() - 0.6) > 1.0e-6) {
                continue;
            }
            ++boreAnchors;
            const double up = anchor(2) > 1.0 ? 1.0 : -1.0;
            require(!checker.blocked(anchor, anchor + Vector3(0, 0, 2.0 * up), {tube.id, -1}),
                    QStringLiteral("tube: leaving a bore-rim anchor along the axis is free"));
            const Vector3 across = axis - radial + Vector3(0, 0, anchor(2) > 1.0 ? 0.0 : 2.0);
            require(!checker.blocked(anchor, across, {tube.id, tube.id}),
                    QStringLiteral("tube: through the bore to the opposite rim is free"));
            require(checker.blocked(anchor, axis + 3.0 * radial + Vector3(0, 0, anchor(2) - 1.5 * up), {tube.id, -1}),
                    QStringLiteral("tube: from a bore-rim anchor out through the wall is blocked"));
        }
        require(boreAnchors >= 12, QStringLiteral("tube: bore rims carry anchors"));
    }
    {
        // An STL-style cube (every triangle with its own corners) is welded before the inside
        // test; an open sheet has no inside and blocks only members meeting it.
        const std::array<Vector3, 8> corners = {Vector3(-1, -1, -1), Vector3(1, -1, -1), Vector3(1, 1, -1), Vector3(-1, 1, -1),
                                                Vector3(-1, -1, 1),  Vector3(1, -1, 1),  Vector3(1, 1, 1),  Vector3(-1, 1, 1)};
        const std::array<std::array<int, 3>, 12> cubeFaces = {{{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4},
                                                               {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}}};
        std::vector<QVector3D> vertices;
        std::vector<std::array<int, 3>> faces;
        for (const auto& face : cubeFaces) {
            const int first = int(vertices.size());
            for (int corner : face) {
                const Vector3& point = corners[std::size_t(corner)];
                vertices.push_back(QVector3D(float(point(0)), float(point(1)), float(point(2))));
            }
            faces.push_back({first, first + 1, first + 2});
        }
        std::vector<Subnode> anchors(1);
        anchors[0].preciseLocalCoord = Vector3(-1, -1, -1);
        GuiModel model;
        model.addMeshSolidNode(QStringLiteral("stl cube"), QStringLiteral("Solid body"), vertices, faces, anchors);
        const std::vector<QVector3D> sheetVertices = {QVector3D(4, -1, 0), QVector3D(6, -1, 0), QVector3D(6, 1, 0), QVector3D(4, 1, 0)};
        model.addMeshSolidNode(QStringLiteral("sheet"), QStringLiteral("Solid body"), sheetVertices, {{0, 1, 2}, {0, 2, 3}}, anchors);
        TopologyCollisionChecker checker(model, 1.0e-8, true);
        require(checker.blocked(Vector3(0, 0, -0.5), Vector3(0, 0, 0.5), {-1, -2}),
                QStringLiteral("stl: a member inside an unwelded cube is blocked"));
        require(checker.blocked(Vector3(5, 0, -1), Vector3(5, 0, 1), {-1, -2}),
                QStringLiteral("sheet: crossing an open sheet is blocked"));
        require(!checker.blocked(Vector3(4.5, 0, -0.5), Vector3(5.5, 0, -0.5), {-1, -2}),
                QStringLiteral("sheet: beneath an open sheet is free"));
    }
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QTextStream out(stdout);
    int failures = 0;
    const QString only = qEnvironmentVariable("TT_ONLY");
    auto run = [&](const QString& name, const std::function<void()>& test) {
        if (!only.isEmpty() && !name.contains(only)) {
            return;
        }
        try {
            test();
        } catch (const std::exception& error) {
            ++failures;
            out << "FAIL " << name << ": " << error.what() << Qt::endl;
        }
    };
    run(QStringLiteral("analytic member derivatives"), analyticMemberDerivatives);
    run(QStringLiteral("classic prisms"), classicPrisms);
    run(QStringLiteral("expanded octahedron"), expandedOctahedron);
    run(QStringLiteral("tensegrity table"), tensegrityTable);
    run(QStringLiteral("supported table"), supportedTable);
    run(QStringLiteral("symmetry"), symmetryReducesSearch);
    run(QStringLiteral("separated boxes"), separatedBoxesNeedStruts);
    run(QStringLiteral("kept strut elements"), keptStrutElements);
    run(QStringLiteral("kept cables"), keptCables);
    run(QStringLiteral("class-2 struts"), classTwoStruts);
    run(QStringLiteral("kept module"), keptModule);
    run(QStringLiteral("direction uniformity measure"), directionUniformityMeasure);
    run(QStringLiteral("milp objectives"), milpObjectives);
    run(QStringLiteral("strut obstacles"), strutObstacles);
    run(QStringLiteral("body obstacles"), bodyObstacles);
    out << (failures ? "FAIL " : "PASS ") << checks << " topology finding checks, " << failures << " failed cases" << Qt::endl;
    return failures ? 1 : 0;
}
