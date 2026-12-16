#include "model/GuiModel.h"

#include <QCoreApplication>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <unordered_set>

namespace {
using namespace gt::model;
using gt::math::Vector3;
int checks = 0;
void check(bool ok, const char* message) {
    ++checks;
    if (!ok) throw std::runtime_error(message);
}
GeneralizedNode node(int owner, int sub, const Vector3& position, float mass = 0) {
    GeneralizedNode result;
    result.id = owner;
    result.name = QString::number(owner);
    result.kind = "Single node";
    result.mass = mass;
    result.subnodes.push_back({sub, "P1", QVector3D(position.x(), position.y(), position.z()), position, true});
    return result;
}
Element element(int id, std::vector<int> ids, bool membrane = false) {
    Element result;
    result.id = id;
    result.name = QString::number(id);
    result.subnodeIds = std::move(ids);
    result.family = membrane ? "membrane" : "line";
    result.role = membrane ? "Membrane" : "Strut";
    result.stiffness = 1000;
    result.restLength = membrane ? 0 : 1;
    return result;
}
BeamElement beam(int id, int a, int b, const Vector3& start, const Vector3& end) {
    BeamElement result;
    result.id = id;
    result.name = QString::number(id);
    result.startSubnodeId = a;
    result.endSubnodeId = b;
    result.referenceStart = start;
    result.referenceEnd = end;
    return result;
}
GuiModel fixture() {
    // Owner 10 owns subnodes 100/101; owner 20 owns subnode 10. Element and
    // beam IDs deliberately overlap, but each family has different survivors.
    auto multi = node(10, 100, Vector3(0, 0, 1));
    multi.kind = "Rigid body";
    multi.subnodes.push_back({101, "P2", QVector3D(0, 0, 2), Vector3(0, 0, 2), false});
    std::vector<GeneralizedNode> nodes = {multi, node(20, 10, Vector3(0, 0, 0)),
        node(30, 300, Vector3(1, 0, 0)), node(40, 400, Vector3(0, 1, 0)),
        node(50, 500, Vector3(2, 0, 0), 2), node(60, 600, Vector3(3, 0, 0), 3)};
    std::vector<PointLoad> points;
    for (const auto& target : {std::pair{1, 101}, std::pair{2, 10}}) {
        PointLoad load;
        load.id = target.first; load.groupId = 2; load.targetSubnodeId = target.second;
        load.force = QVector3D(0, 0, -7);
        points.push_back(load);
    }
    std::vector<LineLoad> lines;
    for (int id = 1; id <= 4; ++id) {
        LineLoad load;
        load.id = id; load.groupId = 2;
        load.targetKind = id <= 2 ? LineLoadTargetKind::LineElement : LineLoadTargetKind::BeamElement;
        load.targetElementId = id % 2 ? 10 : 20;
        lines.push_back(load);
    }
    SurfaceLoad hullOnly;
    hullOnly.id = 1; hullOnly.groupId = 2; hullOnly.targetSubnodeIds = {10, 300, 400};
    hullOnly.projectedHullSubnodeIds = {100, 300, 400}; hullOnly.referenceArea = .5;
    auto retainedSurface = hullOnly;
    retainedSurface.id = 2; retainedSurface.projectedHullSubnodeIds = {10, 300, 400};
    auto deletedTargetSurface = retainedSurface;
    deletedTargetSurface.id = 3; deletedTargetSurface.targetSubnodeIds = {101, 300, 400};
    Constraint removedConstraint;
    removedConstraint.id = 1; removedConstraint.type = "Support";
    removedConstraint.subnodeIds = {100}; removedConstraint.fixedTranslations = {true, true, true};
    auto retainedConstraint = removedConstraint;
    retainedConstraint.id = 2; retainedConstraint.subnodeIds = {300};
    SuperElement removedSuper;
    removedSuper.id = 1; removedSuper.name = "Removed"; removedSuper.subnodeIds = {101, 400};
    removedSuper.referenceCoords = {Vector3(0, 0, 2), Vector3(0, 1, 0)};
    removedSuper.stiffnessMatrix = gt::math::Matrix::Identity(6, 6);
    auto retainedSuper = removedSuper;
    retainedSuper.id = 2; retainedSuper.subnodeIds = {10, 300};
    retainedSuper.referenceCoords = {Vector3(0, 0, 0), Vector3(1, 0, 0)};
    TemperatureLoad heat;
    heat.id = 1; heat.groupId = 2; heat.deltaTemperature = 20;
    heat.targets = {{TemperatureLoadTargetKind::LineElement, 10},
        {TemperatureLoadTargetKind::LineElement, 20}, {TemperatureLoadTargetKind::BeamElement, 10},
        {TemperatureLoadTargetKind::BeamElement, 20}};
    auto removedHeat = heat;
    removedHeat.id = 2; removedHeat.targets = {{TemperatureLoadTargetKind::BeamElement, 10}};
    InflationLoad pressure;
    pressure.id = 1; pressure.groupId = 2; pressure.targetMembraneElementIds = {30, 40};
    auto removedPressure = pressure;
    removedPressure.id = 2; removedPressure.targetMembraneElementIds = {30};
    GuiModel model;
    model.replaceData(nodes, {element(10, {10, 300}), element(20, {101, 10}),
        element(30, {100, 300, 400}, true), element(40, {10, 300, 400}, true)},
        {{1, "self-weight", true}, {2, "Manual", false}}, points, lines,
        {hullOnly, retainedSurface, deletedTargetSurface}, {removedConstraint, retainedConstraint},
        {removedSuper, retainedSuper}, {{1, "Nodes", "node", {10, 20, 60}, ""}},
        {{1, "Elements", "element", {10, 20, 30, 40}, ""}, {2, "Beams", "beam", {10, 20}, ""}},
        {beam(10, 100, 10, Vector3(0, 0, 1), Vector3(0, 0, 0)),
         beam(20, 300, 400, Vector3(1, 0, 0), Vector3(0, 1, 0))}, {heat, removedHeat}, {pressure, removedPressure});
    return model;
}
double weight(const GuiModel& model) {
    double result = 0;
    for (const auto& load : model.loads())
        if (model.findLoadGroup(load.groupId)->autoGenerated) result += load.preciseForce.z();
    return result;
}
void noDanglingReferences(const GuiModel& model) {
    std::unordered_set<int> subnodes;
    for (const auto& owner : model.generalizedNodes())
        for (const auto& sub : owner.subnodes) subnodes.insert(sub.id);
    const auto existing = [&](const auto& ids) {
        return std::all_of(ids.begin(), ids.end(), [&](int id) { return subnodes.contains(id); });
    };
    for (const auto& e : model.elements()) check(existing(e.subnodeIds), "element references existing subnodes");
    for (const auto& e : model.superElements()) check(existing(e.subnodeIds), "super element references existing subnodes");
    for (const auto& e : model.beamElements())
        check(subnodes.contains(e.startSubnodeId) && subnodes.contains(e.endSubnodeId), "beam endpoints exist");
    for (const auto& c : model.constraints()) check(existing(c.subnodeIds), "constraint references existing subnodes");
    for (const auto& l : model.loads()) check(subnodes.contains(l.targetSubnodeId), "point load target exists");
    for (const auto& l : model.surfaceLoads())
        check(existing(l.targetSubnodeIds) && existing(l.projectedHullSubnodeIds), "surface targets and hull exist");
    for (const auto& g : model.nodeGroups())
        for (int id : g.memberIds) check(model.findGeneralizedNode(id) != nullptr, "node group member exists");
    for (const auto& g : model.elementGroups())
        for (int id : g.memberIds)
            check(g.objectType == "beam" ? model.findBeamElement(id) != nullptr : model.findElement(id) != nullptr,
                "element group member exists in its own family");
}
void noOpAndCascade() {
    auto model = fixture();
    model.setSolutionGuess({1, 2, 3}, 3, 0, 3, "retained on no-op");
    check(model.removeGeneralizedNodes({}) == 0, "empty batch does nothing");
    check(model.removeGeneralizedNodes({-1, 0, 9999, 9999}) == 0, "absent IDs do nothing");
    check(model.solutionGuess().values == std::vector<double>({1, 2, 3}), "no-op preserves solution guess");
    check(model.findGeneralizedNode(20)->rotationalDofsEnabled, "fixture beam enables endpoint rotations");
    check(model.findBeamElementGroup(2) && model.findBeamElementGroup(2)->memberIds == std::vector<int>({10, 20}),
        "fixture contains an independent beam group");
    check(std::abs(weight(model) + 49.05) < 1e-4, "fixture mass gives expected total weight");
    check(model.removeGeneralizedNodes({10, 10, 9999, 60}) == 2, "counts distinct removed owners only");
    check(model.generalizedNodes().size() == 4 && model.totalSubnodeCount() == 4, "all subnodes of removed owner disappear");
    check(!model.findSubnode(100) && !model.findSubnode(101) && model.findSubnode(10), "owner and subnode namespaces stay distinct");
    check(model.findElement(10) && !model.findElement(20) && !model.findElement(30) && model.findElement(40), "only attached elements are removed");
    check(!model.findBeamElement(10) && model.findBeamElement(20), "beam and line element IDs are independent");
    check(model.findLineLoad(1) && !model.findLineLoad(2) && !model.findLineLoad(3) && model.findLineLoad(4), "line loads preserve target family");
    check(!model.findLoad(1) && model.findLoad(2), "secondary-subnode point load is removed");
    check(!model.findSurfaceLoad(1) && model.findSurfaceLoad(2) && !model.findSurfaceLoad(3), "surface load is removed for target or hull references");
    check(!model.findConstraint(1) && model.findConstraint(2), "constraints are cleaned selectively");
    check(!model.findSuperElement(1) && model.findSuperElement(2), "super elements are cleaned selectively");
    const auto* heat = model.findTemperatureLoad(1);
    check(heat && heat->targets.size() == 2 && !model.findTemperatureLoad(2), "temperature load retains surviving targets and removes empty load");
    check(heat->targets[0].kind == TemperatureLoadTargetKind::LineElement && heat->targets[0].elementId == 10
        && heat->targets[1].kind == TemperatureLoadTargetKind::BeamElement && heat->targets[1].elementId == 20,
        "temperature targets preserve distinct line and beam namespaces");
    check(model.findInflationLoad(1) && model.findInflationLoad(1)->targetMembraneElementIds == std::vector<int>{40}
        && !model.findInflationLoad(2), "pressure load retains surviving membrane and removes empty load");
    check(!model.findGeneralizedNode(20)->rotationalDofsEnabled && model.findGeneralizedNode(30)->rotationalDofsEnabled,
        "rotation modes follow surviving beams");
    check(model.findNodeGroup(1) && model.findNodeGroup(1)->memberIds == std::vector<int>{20}, "node group prunes removed owners");
    check(model.findBeamElementGroup(2) && model.findBeamElementGroup(2)->memberIds == std::vector<int>{20}, "beam group retains its family and survivor");
    check(std::abs(weight(model) + 19.62) < 1e-4, "regenerated self weight equals surviving physical mass");
    check(model.solutionGuess().values.empty(), "successful removal invalidates stored solution");
    noDanglingReferences(model);
}
void nestedBulkMutation() {
    auto model = fixture();
    {
        auto outer = model.beginBulkMutation();
        check(model.findSubnode(101) && model.findBeamElement(10), "warm lookup cache inside outer bulk mutation");
        {
            auto inner = model.beginBulkMutation();
            check(model.removeGeneralizedNodes({10, 60}) == 2, "batch removal works in nested bulk guard");
            check(!model.findGeneralizedNode(10) && !model.findSubnode(101) && model.findSubnode(10), "nested deletion refreshes lookup indexes");
        }
        check(model.findBeamElement(20) && !model.findBeamElement(10), "remaining beam lookup remains correct after inner guard");
    }
    check(std::abs(weight(model) + 19.62) < 1e-4, "outer guard flushes self weight for final topology");
    noDanglingReferences(model);
}
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    int failures = 0;
    const auto run = [&](const char* name, void (*test)()) {
        try { test(); }
        catch (const std::exception& error) {
            ++failures;
            std::cerr << "FAIL " << name << ": " << error.what() << '\n';
        }
    };
    run("cascade", noOpAndCascade);
    run("nested bulk", nestedBulkMutation);
    if (failures == 0) std::cout << "Passed " << checks << " batch node removal checks\n";
    return failures == 0 ? 0 : 1;
}
