// Cable net template: large grids must build in bulk (no per-item O(n) rescans) and still
// end with the same self-weight loads, beam DOF modes and sections as item-by-item creation.
// Build and run (rebuild general_tensegrity_native first):
//   python tests/run_solid_modeling_integration_tests.py --source tests/CableNetTemplateTests.cpp
//          --work-dir <dir>
#include "model/GuiModel.h"
#include "templates/CableNetTemplateService.h"

#include <QCoreApplication>
#include <QElapsedTimer>

#include <cmath>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>

namespace {
using namespace gt::model;
using gt::templates::CableNetTemplateOptions;

int checks = 0;
void check(bool ok, const std::string& message) {
    ++checks;
    if (!ok) {
        throw std::runtime_error(message);
    }
}

double memberLength(const GuiModel& model, int a, int b) {
    const Subnode* start = model.findSubnode(a);
    const Subnode* end = model.findSubnode(b);
    check(start != nullptr && end != nullptr, "member end subnodes exist");
    return (end->preciseLocalCoord - start->preciseLocalCoord).norm();
}

void checkDeferredState(const GuiModel& model, const std::string& label) {
    double expectedWeight = 0.0;
    for (const Element& element : model.elements()) {
        const double length = element.restLength > 0.0
                                  ? element.restLength
                                  : memberLength(model, element.subnodeIds.front(), element.subnodeIds.back());
        expectedWeight += element.rhoOverE * element.stiffness * length * 9.81;
    }
    std::set<int> beamSubnodes;
    for (const BeamElement& beam : model.beamElements()) {
        expectedWeight += beam.density * beam.area * memberLength(model, beam.startSubnodeId, beam.endSubnodeId) * 9.81;
        if (beam.enabled) {
            beamSubnodes.insert(beam.startSubnodeId);
            beamSubnodes.insert(beam.endSubnodeId);
        }
    }
    double loadSum = 0.0;
    for (const PointLoad& load : model.loads()) {
        loadSum += load.preciseForce.z();
    }
    check(expectedWeight > 0.0 && std::abs(expectedWeight + loadSum) < 1.0e-6 * expectedWeight,
          label + ": self-weight is regenerated once after the bulk build");

    int mismatches = 0;
    for (const GeneralizedNode& node : model.generalizedNodes()) {
        const bool expected = node.kind == QStringLiteral("Single node") && node.subnodes.size() == 1
                              && beamSubnodes.contains(node.subnodes.front().id);
        mismatches += expected != node.rotationalDofsEnabled ? 1 : 0;
    }
    check(mismatches == 0, label + ": rotational DOFs match a full beam reconcile");
}

void largeGridIsNotQuadratic() {
    // 100x100 took ~167 s (~0.3 s for 20x20) before the template ran in bulk mode.
    CableNetTemplateOptions options;
    options.divisionsX = 100;
    options.divisionsY = 100;
    // Only the bulk build is timed here; the equilibrium solve has its own tests.
    options.equilibriumMode = gt::templates::CableEquilibriumMode::None;
    options.includeRingBeam = true;
    options.carryingSectionLibraryKind = QStringLiteral("cable");
    options.carryingSectionName = QStringLiteral("carrying");
    options.stabilizingSectionLibraryKind = QStringLiteral("cable");
    options.stabilizingSectionName = QStringLiteral("stabilizing");
    options.ringBeam.sectionName = QStringLiteral("ring");

    GuiModel model;
    QElapsedTimer timer;
    timer.start();
    const auto result = gt::templates::createCableNet(model, options);
    const qint64 elapsedMs = timer.elapsed();
    check(result.ok && model.generalizedNodes().size() > 8000 && !result.ringBeamBeamElementIds.empty(),
          "100x100 net with ring beam is created");
    check(elapsedMs < 3000, "100x100 net builds in under 3 s (took " + std::to_string(elapsedMs) + " ms)");
    checkDeferredState(model, "100x100 ring beam");

    for (int id : result.carryingCableElementIds) {
        check(model.findElement(id)->sectionName == QStringLiteral("carrying"), "carrying cables get their section");
    }
    for (int id : result.stabilizingCableElementIds) {
        check(model.findElement(id)->sectionName == QStringLiteral("stabilizing"), "stabilizing cables get their section");
    }
    for (int id : result.ringBeamBeamElementIds) {
        check(model.findBeamElement(id)->sectionName == QStringLiteral("ring"), "ring beams get their section");
    }
}

void appendsToExistingModel() {
    // A template added next to existing items continues their ids.
    GuiModel model;
    CableNetTemplateOptions options;
    options.boundaryShape = QStringLiteral("rectangle");
    const auto first = gt::templates::createCableNet(model, options);
    options.name = QStringLiteral("Second Net");
    const auto second = gt::templates::createCableNet(model, options);
    check(first.ok && second.ok, "two nets are created in one model");
    check(second.nodeIds.front() > first.nodeIds.back()
              && second.carryingCableElementIds.front() > first.stabilizingCableElementIds.back()
              && second.supportConstraintIds.front() > first.supportConstraintIds.back(),
          "second net continues node, element and support ids");
    std::set<int> elementIds;
    for (const Element& element : model.elements()) {
        check(elementIds.insert(element.id).second, "element ids stay unique");
    }
    checkDeferredState(model, "two rectangle nets");
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        largeGridIsNotQuadratic();
        appendsToExistingModel();
    } catch (const std::exception& exception) {
        std::cerr << "FAILED: " << exception.what() << '\n';
        return 1;
    }
    std::cout << "cable net template tests passed (" << checks << " checks)\n";
    return 0;
}
