#include "analysis/MembraneMaterial.h"
#include "model/GuiModel.h"
#include "model/MembraneRefinementService.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using gt::math::Vector3;
using gt::model::Element;
using gt::model::GuiModel;
using gt::model::MembraneRefinementService;

int checks = 0;

void require(bool condition, const std::string& message) {
    ++checks;
    if (!condition) {
        throw std::runtime_error(message);
    }
}

int addNode(GuiModel& model, const Vector3& p) {
    const int owner = model.addSingleNodePrecise(QStringLiteral("N"), p);
    return model.findGeneralizedNode(owner)->subnodes.front().id;
}

Vector3 at(const GuiModel& model, int subnodeId) {
    return model.findSubnode(subnodeId)->preciseLocalCoord;
}

std::array<double, 3> currentMetric(const GuiModel& model, const Element& element) {
    const Vector3 e1 = at(model, element.subnodeIds[1]) - at(model, element.subnodeIds[0]);
    const Vector3 e2 = at(model, element.subnodeIds[2]) - at(model, element.subnodeIds[0]);
    return {e1.dot(e1), e1.dot(e2), e2.dot(e2)};
}

constexpr double kE1 = 1.2e9;
constexpr double kE2 = 0.8e9;
constexpr double kG12 = 0.05e9;
constexpr double kNu12 = 0.3;
constexpr double kThickness = 0.001;
constexpr double kAngle = 0.37;

gt::analysis::MembraneStressResult stressOf(const GuiModel& model, const Element& element) {
    gt::analysis::MembraneStressResult stress;
    require(gt::analysis::computeOrthotropicMembraneStress(currentMetric(model, element), element.referenceMetric,
                                                           kE1 * kThickness, kE2 * kThickness, kG12 * kThickness,
                                                           kNu12, element.membraneMaterialAngle, &stress),
            "stress evaluates");
    return stress;
}

double referenceArea(const std::array<double, 3>& metric) {
    return 0.5 * std::sqrt(metric[0] * metric[2] - metric[1] * metric[1]);
}

std::vector<const Element*> membranes(const GuiModel& model) {
    std::vector<const Element*> out;
    for (const Element& element : model.elements()) {
        if (gt::model::isMembraneElement(element)) {
            out.push_back(&element);
        }
    }
    return out;
}

// 单个 type-1 正交异性三角形，非等双轴、带剪切的预应力状态，三角都固定。
void testType1StatePreserved() {
    GuiModel model;
    const int a = addNode(model, Vector3(0.0, 0.0, 0.0));
    const int b = addNode(model, Vector3(4.0, 0.5, 0.3));
    const int c = addNode(model, Vector3(1.0, 3.0, -0.2));
    for (int id : {a, b, c}) {
        model.addSupportConstraint(QStringLiteral("S"), id, {true, true, true}, QVector3D());
    }
    std::array<double, 3> metric{};
    require(gt::analysis::computeOrthotropicReferenceMetricFromTargetStress(
                at(model, a), at(model, b), at(model, c), 3000.0, 1500.0, 400.0, kE1, kE2, kG12, kNu12, kThickness,
                kAngle, &metric),
            "reference metric for target stress");
    const int id = model.addMembraneElement(QStringLiteral("M"), {a, b, c}, 1, kE1 * kThickness, 0.0, kNu12, metric,
                                            0.0, kE1, kThickness, 0.0);
    model.updateMembraneMaterialModel(id, QStringLiteral("orthotropic"), kE1, kE2, kG12, kNu12, kAngle);
    const auto parentStress = stressOf(model, *model.findElement(id));

    for (int passes : {1, 2}) {
        const auto result = MembraneRefinementService::refine(model, {id}, passes);
        require(result.changed && result.passes == passes, "refinement runs");
        const auto children = membranes(result.model);
        require(static_cast<int>(children.size()) == (passes == 1 ? 4 : 16), "1 -> 4^passes children");
        double area = 0.0;
        for (const Element* child : children) {
            const auto stress = stressOf(result.model, *child);
            const double scale = 3000.0;
            require(std::abs(stress.N1 - parentStress.N1) < 1.0e-6 * scale
                        && std::abs(stress.N2 - parentStress.N2) < 1.0e-6 * scale
                        && std::abs(stress.N12 - parentStress.N12) < 1.0e-6 * scale,
                    "every child keeps the parent's stress state (incl. shear and fibre direction)");
            area += referenceArea(child->referenceMetric);
        }
        require(std::abs(area - referenceArea(metric)) < 1.0e-9 * referenceArea(metric),
                "children tile the parent's stress-free reference shape");
        // 三条边都是两端固定、没有索的自由边：中点补支座（只第一遍的边端都固定）。
        require(result.addedSupportCount == (passes == 1 ? 3 : 3 + 6), "midpoints of fixed free edges are supported");
        for (int original : {a, b, c}) {
            require((at(result.model, original) - at(model, original)).norm() == 0.0, "original nodes do not move");
        }
    }
}

struct GridModel {
    GuiModel model;
    std::array<int, 6> nodes{};
    std::vector<int> membraneIds;
    int bottomCable = 0;
    int topLeftCable = 0;
    int topRightCable = 0;
    int leftCable = 0;
    int beam = 0;
    int isolated = 0;
    int lineLoad = 0;
};

// 2×1 格膜（4 个三角形，type-0），底边连续索 n0-n1-n2（带包角），顶边两段索，
// 左边一段索，右边一根梁，四角固定；另有一块不相连的独立三角形。
GridModel makeGrid() {
    GridModel grid;
    GuiModel& m = grid.model;
    const std::array<Vector3, 6> points = {Vector3(0, 0, 0), Vector3(2, 0, 0), Vector3(4, 0, 0),
                                           Vector3(0, 2, 0.5), Vector3(2, 2, 0.5), Vector3(4, 2, 0.5)};
    for (std::size_t i = 0; i < points.size(); ++i) {
        grid.nodes[i] = addNode(m, points[i]);
    }
    const auto& n = grid.nodes;
    const auto addMembrane = [&](int a, int b, int c) {
        const int id = m.addMembraneElement(QStringLiteral("M"), {a, b, c}, 0, 1.0e6, 1000.0, 0.3, {0.0, 0.0, 0.0},
                                            0.0, 1.0e9, 0.001, 0.0);
        grid.membraneIds.push_back(id);
    };
    addMembrane(n[0], n[1], n[4]);
    addMembrane(n[0], n[4], n[3]);
    addMembrane(n[1], n[2], n[5]);
    addMembrane(n[1], n[5], n[4]);
    grid.bottomCable = m.addElement(QStringLiteral("bottom"), std::vector<int>{n[0], n[1], n[2]}, 0,
                                    QStringLiteral("Cable"), 1.0e7, 0.0, 5000.0);
    m.updateElementFriction(grid.bottomCable, true, {0.1});
    grid.topLeftCable = m.addElement(QStringLiteral("top-left"), n[3], n[4], 1, QStringLiteral("Cable"), 1.0e7, 1.9);
    grid.topRightCable = m.addElement(QStringLiteral("top-right"), n[4], n[5], 0, QStringLiteral("Cable"), 1.0e7, 0.0,
                                      5000.0);
    grid.leftCable = m.addElement(QStringLiteral("left"), n[0], n[3], 0, QStringLiteral("Cable"), 1.0e7, 0.0, 5000.0);
    grid.beam = m.addBeamElement(QStringLiteral("edge beam"), n[2], n[5], 2.06e11, 1.0e-3, 1.0e-6, 1.0e-6, 2.0e-6,
                                 7850.0, 0.3);
    for (int corner : {n[0], n[2], n[3], n[5]}) {
        m.addSupportConstraint(QStringLiteral("S"), corner, {true, true, true}, QVector3D());
    }
    const int i0 = addNode(m, Vector3(10, 0, 0));
    const int i1 = addNode(m, Vector3(11, 0, 0));
    const int i2 = addNode(m, Vector3(10, 1, 0));
    grid.isolated = m.addMembraneElement(QStringLiteral("iso"), {i0, i1, i2}, 0, 1.0e6, 1000.0, 0.3, {0.0, 0.0, 0.0},
                                         0.0, 1.0e9, 0.001, 0.0);

    const int loadGroup = m.addLoadGroup(QStringLiteral("LG"));
    grid.lineLoad = m.addLineLoad(QStringLiteral("wind"), gt::model::LineLoadTargetKind::LineElement,
                                  grid.topLeftCable, loadGroup, QVector3D(0, 0, -100));
    m.addFittedSurfaceLoad(QStringLiteral("snow"), {n[0], n[1], n[2], n[3], n[4], n[5]}, loadGroup,
                           QVector3D(0, 0, -500));
    gt::model::InflationLoad inflation;
    inflation.id = 1;
    inflation.name = QStringLiteral("p");
    inflation.groupId = loadGroup;
    inflation.targetMembraneElementIds = grid.membraneIds;
    m.replaceLoadData(m.loadGroups(), m.loads(), m.lineLoads(), m.surfaceLoads(), true, m.temperatureLoads(),
                      {inflation});

    gt::model::ItemGroup membraneGroup;
    membraneGroup.id = 1;
    membraneGroup.name = QStringLiteral("membranes");
    membraneGroup.objectType = QStringLiteral("element");
    membraneGroup.memberIds = grid.membraneIds;
    membraneGroup.memberIds.push_back(grid.topLeftCable);
    m.setElementGroups({membraneGroup});
    gt::model::ItemGroup nodeGroup;
    nodeGroup.id = 1;
    nodeGroup.name = QStringLiteral("grid nodes");
    nodeGroup.objectType = QStringLiteral("node");
    for (int subnode : n) {
        nodeGroup.memberIds.push_back(m.ownerNodeIdForSubnode(subnode));
    }
    m.setNodeGroups({nodeGroup});
    return grid;
}

void testRegionAndAttachments() {
    const GridModel grid = makeGrid();
    const auto region = MembraneRefinementService::connectedMembraneRegion(grid.model, {grid.membraneIds.front()});
    require(region.size() == 4, "one seed expands to the whole connected membrane");

    const auto result = MembraneRefinementService::refine(grid.model, {grid.membraneIds.front()});
    const GuiModel& m = result.model;
    require(result.sourceMembraneCount == 4 && result.membraneCount == 16, "4 membranes become 16");
    require(m.findElement(grid.isolated) != nullptr, "disconnected membrane is untouched");
    require(result.createdNodeCount == 9, "one node per edge of the 2x1 grid");
    // 半边之和等于原边长，中位线是对边的一半，均值约为一半（不同边加权不同，不严格相等）。
    require(std::abs(result.meanEdgeLengthAfter / result.meanEdgeLengthBefore - 0.5) < 0.05,
            "mean edge length roughly halves");

    // 连续索：仍是一个单元，插入两个经过点，原内部点包角保留，新点包角 0。
    const Element* bottom = m.findElement(grid.bottomCable);
    require(bottom != nullptr && bottom->subnodeIds.size() == 5, "continuous cable gains pass-through points");
    require(bottom->frictionWrapAngles == std::vector<double>({0.0, 0.1, 0.0}), "wrap angles stay aligned");
    require(result.extendedContinuousCableCount == 1, "continuous cable counted");

    // 两节点索拆两段，原长减半；左索、顶索都拆。
    const Element* topLeft = m.findElement(grid.topLeftCable);
    require(topLeft != nullptr && topLeft->subnodeIds.size() == 2 && std::abs(topLeft->restLength - 0.95) < 1.0e-12,
            "split cable keeps half the rest length");
    int topLeftHalves = 0;
    for (const Element& element : m.elements()) {
        if (element.name == QStringLiteral("top-left")) {
            ++topLeftHalves;
            require(std::abs(element.restLength - 0.95) < 1.0e-12, "both halves have half rest length");
        }
    }
    require(topLeftHalves == 2 && result.splitLineElementCount == 3, "three two-node cables split");

    // 梁拆两段，中点连在两段上。
    require(m.beamElements().size() == 2 && result.splitBeamElementCount == 1, "edge beam split");
    require(m.beamElements()[0].endSubnodeId == m.beamElements()[1].startSubnodeId, "beam halves share the midpoint");

    // 所有膜边都有索/梁，不补支座。
    require(result.addedSupportCount == 0, "edges carried by cables or beams get no extra support");

    // 每个膜单元的边要么被别的膜单元共用，要么落在索/梁上（无悬挂边）。
    std::set<std::pair<int, int>> carried;
    for (const Element& element : m.elements()) {
        if (gt::model::isLineElement(element)) {
            for (std::size_t i = 0; i + 1 < element.subnodeIds.size(); ++i) {
                carried.insert(std::minmax(element.subnodeIds[i], element.subnodeIds[i + 1]));
            }
        }
    }
    for (const auto& beam : m.beamElements()) {
        carried.insert(std::minmax(beam.startSubnodeId, beam.endSubnodeId));
    }
    std::map<std::pair<int, int>, int> edgeUse;
    for (int id : result.refinedMembraneElementIds) {
        const Element* element = m.findElement(id);
        for (std::size_t k = 0; k < 3; ++k) {
            ++edgeUse[std::minmax(element->subnodeIds[k], element->subnodeIds[(k + 1) % 3])];
        }
    }
    for (const auto& [edge, use] : edgeUse) {
        require(use == 2 || carried.count(edge) == 1, "every free membrane edge stays attached to its cable/beam");
    }

    // 荷载与分组。
    require(m.inflationLoads().size() == 1 && m.inflationLoads().front().targetMembraneElementIds.size() == 16,
            "inflation load follows the children");
    require(m.surfaceLoads().front().targetSubnodeIds.size() == 6 + 9, "surface load includes the new nodes");
    int windLoads = 0;
    for (const auto& load : m.lineLoads()) {
        if (load.name == QStringLiteral("wind")) {
            ++windLoads;
            require(std::abs(load.referenceLength - 1.0) < 1.0e-9, "line load reference length halves");
        }
    }
    require(windLoads == 2, "line load is carried onto both cable halves");
    const auto* group = m.findElementGroup(1);
    require(group != nullptr && group->memberIds.size() == 16 + 2, "element group: 16 membranes + both cable halves");
    require(m.nodeGroups().front().memberIds.size() == 6 + 9, "node group gains the midpoint nodes");
}

void testChildMetricFormulas() {
    // 直角等腰参考三角形：中心子单元第一条边沿 E2，材料角应减去 90°。
    const std::array<double, 3> parent = {4.0, 0.0, 4.0};
    const auto center = MembraneRefinementService::childReferenceMetric(parent, 3);
    require(center == std::array<double, 3>({1.0, 1.0, 2.0}), "center child metric");
    require(std::abs(MembraneRefinementService::childMaterialAngle(parent, 0.2, 3) - (0.2 - 0.5 * 3.14159265358979323846))
                < 1.0e-12,
            "center child angle keeps the fibre direction");
    require(MembraneRefinementService::childMaterialAngle(parent, 0.2, 1) == 0.2, "corner child angle unchanged");
}

} // namespace

int main() {
    int failures = 0;
    const std::vector<std::pair<const char*, std::function<void()>>> cases = {
        {"type-1 state preserved", testType1StatePreserved},
        {"region and attachments", testRegionAndAttachments},
        {"child metric formulas", testChildMetricFormulas},
    };
    for (const auto& [name, test] : cases) {
        try {
            test();
            std::cout << "[PASS] " << name << std::endl;
        } catch (const std::exception& error) {
            ++failures;
            std::cout << "[FAIL] " << name << ": " << error.what() << std::endl;
        }
    }
    std::cout << checks << " checks, " << failures << " failed cases" << std::endl;
    return failures == 0 ? 0 : 1;
}
