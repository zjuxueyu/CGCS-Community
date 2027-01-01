#include "model/GuiModel.h"
#include "templates/InflatableCapsuleTemplateService.h"

#include <QCoreApplication>
#include <QElapsedTimer>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
using namespace gt::model;
using gt::templates::InflatableCapsuleTemplateOptions;

int checks = 0;
void check(bool ok, const std::string& message) {
    ++checks;
    if (!ok) {
        throw std::runtime_error(message);
    }
}

int subnodeOf(const GuiModel& model, int nodeId) {
    const GeneralizedNode* node = model.findGeneralizedNode(nodeId);
    check(node != nullptr && !node->subnodes.empty(), "created node must be found by id");
    return node->subnodes.front().id;
}

// Bulk builders interleave appends with id lookups; the cache must keep up
// without being rebuilt per item.
void bulkLookupsSeeAppendedItems() {
    GuiModel model;
    const int inactiveNode = model.addSingleNode(QStringLiteral("inactive"), QVector3D(0.0f, 0.0f, 1.0f));
    const int inactiveSubnode = subnodeOf(model, inactiveNode);
    check(model.updateSubnode(inactiveSubnode, QStringLiteral("P1"), QVector3D(0.0f, 0.0f, 1.0f), false),
          "subnode can be deactivated");

    auto bulk = model.beginBulkMutation();
    const int a = subnodeOf(model, model.addSingleNode(QStringLiteral("a"), QVector3D(0.0f, 0.0f, 0.0f)));
    const int b = subnodeOf(model, model.addSingleNode(QStringLiteral("b"), QVector3D(1.0f, 0.0f, 0.0f)));
    const int c = subnodeOf(model, model.addSingleNode(QStringLiteral("c"), QVector3D(0.0f, 1.0f, 0.0f)));
    check(model.findSubnode(a) != nullptr && model.findSubnode(c) != nullptr, "appended subnodes are indexed");

    const int membrane = model.addMembraneElement(QStringLiteral("m"), {a, b, c}, 1, 1000.0, 0.0);
    check(membrane > 0 && model.findElement(membrane) != nullptr, "appended membrane is indexed");
    const int second = model.addMembraneElement(QStringLiteral("m2"), {b, inactiveSubnode, c}, 1, 1000.0, 0.0);
    check(second > 0 && model.findElement(second) != nullptr, "second appended membrane is indexed");
    check(model.findSubnode(inactiveSubnode)->active, "membrane activates its referenced subnode");

    QString error;
    const int cable = model.addElement(QStringLiteral("l"), a, b, 1, QStringLiteral("Cable"), 1000.0, 1.0, 0.0, 0.0, &error);
    check(cable > 0 && model.findElement(cable) != nullptr, "appended line element is indexed");

    // These appends never invalidated the cache inside a bulk mutation.
    const int group = model.addLoadGroup(QStringLiteral("g"), false);
    check(model.findLoadGroup(group) != nullptr, "load group added in a bulk mutation is found");
    const int support = model.addSupportConstraint(QStringLiteral("s"), a, {true, true, true}, QVector3D());
    check(model.findConstraint(support) != nullptr, "support added in a bulk mutation is found");
}

int createdNodeCount(const InflatableCapsuleTemplateOptions& options, const std::string& label) {
    GuiModel model;
    const auto result = gt::templates::createInflatableCapsule(model, options);
    check(result.ok, label + ": template is created");
    const int nodes = static_cast<int>(result.nodeIds.size());
    check(gt::templates::estimatedInflatableCapsuleNodeCount(options) == nodes,
          label + ": node estimate matches the created mesh");
    return nodes;
}

void estimateMatchesCreatedMesh() {
    for (const char* density : {"coarse", "medium", "fine"}) {
        InflatableCapsuleTemplateOptions options;
        options.meshDensity = QString::fromLatin1(density);
        createdNodeCount(options, std::string("half capsule ") + density);
    }
    InflatableCapsuleTemplateOptions plainCaps;
    plainCaps.meshDensity = QStringLiteral("coarse");
    plainCaps.cutAwareCapMesh = false;
    createdNodeCount(plainCaps, "half capsule without cut-aware caps");

    InflatableCapsuleTemplateOptions full;
    full.halfCapsule = false;
    full.meshDensity = QStringLiteral("coarse");
    full.includeLongitudinalCables = true;
    full.includeHelicalCables = true;
    createdNodeCount(full, "full capsule");

    InflatableCapsuleTemplateOptions sphere;
    sphere.halfCapsule = false;
    sphere.length = 6.0;
    sphere.radius = 3.0;
    sphere.meshDensity = QStringLiteral("coarse");
    createdNodeCount(sphere, "capsule without cylinder");

    InflatableCapsuleTemplateOptions explicitMesh;
    explicitMesh.explicitAxialDivisions = true;
    explicitMesh.explicitCapDivisions = true;
    explicitMesh.explicitCircumferentialDivisions = true;
    explicitMesh.axialDivisions = 30;
    explicitMesh.capDivisions = 12;
    explicitMesh.circumferentialDivisions = 40;
    createdNodeCount(explicitMesh, "explicit divisions");

    // The dialog pauses its preview from this estimate; the division spin
    // boxes it used before ignored target-scale meshes entirely.
    InflatableCapsuleTemplateOptions huge;
    huge.meshDensity = QString();
    huge.targetMembraneElementCount = 100000;
    check(gt::templates::estimatedInflatableCapsuleNodeCount(huge) > 16000,
          "a 100k-element target is estimated above the preview limit");
}

void checkInitialPressure(const InflatableCapsuleTemplateOptions& options, const std::string& label) {
    GuiModel model;
    const auto result = gt::templates::createInflatableCapsule(model, options);
    const auto* load = model.findInflationLoad(result.inflationLoadId);
    const auto closure = options.halfCapsule ? InflationClosureMode::AutoPlanarCap
                                             : InflationClosureMode::ClosedSurface;
    check(result.ok && load && load->pressureMode == InflationPressureMode::SealedGas
          && load->closureMode == closure, label + ": missing chamber");
    double volume = 0.;
    check(model.inflationCavityVolume(result.membraneElementIds, closure, &volume)
          && volume > 0., label + ": invalid mesh volume");
    check(std::abs(load->referenceVolume - volume) < 1.e-11 * volume,
          label + ": reference volume must match the closed mesh");
    const double gauge = (load->externalPressure + load->initialGaugePressure) * load->referenceVolume
                         / std::hypot(volume, load->volumeRegularization) - load->externalPressure;
    // The default volume regularization shifts the pressure by about 5e-8 Pa.
    check(std::abs(gauge - options.initialGaugePressure) < 1.e-6, label + ": wrong starting pressure");
}

void capsulesStartAtRequestedPressure() {
    InflatableCapsuleTemplateOptions options;
    options.pressureMode = QStringLiteral("sealed_gas");
    options.initialGaugePressure = 300.;
    for (const char* density : {"coarse", "medium", "fine"}) {
        options.meshDensity = QString::fromLatin1(density);
        options.halfCapsule = true;
        checkInitialPressure(options, std::string("sealed half capsule ") + density);
        options.halfCapsule = false;
        checkInitialPressure(options, std::string("sealed full capsule ") + density);
    }
    options.halfCapsule = false;
    options.meshDensity = QStringLiteral("coarse");
    options.length = 2. * options.radius;
    options.initialGaugePressure = 1275.25;
    checkInitialPressure(options, "sealed sphere");
}

void defaultTemplateIsNotQuadratic() {
    // ~10k membranes; rebuilding the lookup cache per element took ~10 s.
    InflatableCapsuleTemplateOptions options;
    GuiModel model;
    QElapsedTimer timer;
    timer.start();
    const auto result = gt::templates::createInflatableCapsule(model, options);
    const qint64 elapsedMs = timer.elapsed();
    check(result.ok && result.membraneElementIds.size() > 9000, "default template builds ~10k membranes");
    check(elapsedMs < 2000, "default template builds in under 2 s (took " + std::to_string(elapsedMs) + " ms)");
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        bulkLookupsSeeAppendedItems();
        estimateMatchesCreatedMesh();
        capsulesStartAtRequestedPressure();
        defaultTemplateIsNotQuadratic();
    } catch (const std::exception& exception) {
        std::cerr << "FAILED: " << exception.what() << '\n';
        return 1;
    }
    std::cout << "inflatable capsule template tests passed (" << checks << " checks)\n";
    return 0;
}
