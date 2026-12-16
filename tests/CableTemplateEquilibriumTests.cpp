// Cable net / spoke cable truss / cable dome templates solve their prestressed equilibrium on creation
// (form finding from given cable forces, or force finding from the given shape) and leave every
// template member as a type1 element whose rest length reproduces that equilibrium. When no
// equilibrium is found the template is built exactly as without solving (type0 cables).
// Build and run (rebuild general_tensegrity_native first):
//   python tests/run_solid_modeling_integration_tests.py --source tests/CableTemplateEquilibriumTests.cpp
//          --work-dir <dir>
#include "analysis/FormFindingService.h"
#include "model/GuiModel.h"
#include "templates/CableDomeTemplateService.h"
#include "templates/CableNetTemplateService.h"
#include "templates/CableTrussTemplateService.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QJsonObject>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace {
using namespace gt::model;
using namespace gt::templates;

int checks = 0;
void check(bool ok, const std::string& message) {
    ++checks;
    if (!ok) {
        throw std::runtime_error(message);
    }
}

double type1Force(const GuiModel& model, const Element& element) {
    const double length = model.sequenceLengthPrecise(element.subnodeIds);
    return element.stiffness / element.restLength * (length - element.restLength);
}

std::unordered_map<int, gt::math::Vector3> coordinates(const GuiModel& model) {
    std::unordered_map<int, gt::math::Vector3> coords;
    for (const GeneralizedNode& node : model.generalizedNodes()) {
        for (const Subnode& subnode : node.subnodes) {
            coords.emplace(subnode.id, subnode.preciseLocalCoord);
        }
    }
    return coords;
}

double maxMove(const std::unordered_map<int, gt::math::Vector3>& before, const GuiModel& after) {
    double move = 0.0;
    for (const auto& [id, coord] : coordinates(after)) {
        const auto it = before.find(id);
        if (it != before.end()) {
            move = std::max(move, (coord - it->second).norm());
        }
    }
    return move;
}

// The written-back model must already be in equilibrium: a plain static solve barely moves it.
void checkSelfEquilibrium(const GuiModel& model, double span, const std::string& label) {
    GuiModel copy = model;
    gt::analysis::FormFindingOptions options;
    options.maxIterations = 200;
    const gt::analysis::FormFindingResult result = gt::analysis::FormFindingService::run(copy, options);
    check(result.exitFlag > 0, label + ": static solve of the converted model converges");
    double move = 0.0;
    for (const auto& [id, coord] : result.solvedSubnodeCoords) {
        move = std::max(move, (coord - model.findSubnode(id)->preciseLocalCoord).norm());
    }
    check(move < 1.0e-6 * span, label + ": converted model is already in equilibrium (moved " + std::to_string(move) + " m)");
}

// A failed solve leaves exactly the model the template builds without solving.
void checkFallsBackToGeometry(const GuiModel& model, const GuiModel& geometryOnly, const std::string& label) {
    check(model.elements().size() == geometryOnly.elements().size(), label + ": same members as without equilibrium");
    for (const Element& expected : geometryOnly.elements()) {
        const Element* element = model.findElement(expected.id);
        check(element != nullptr && element->analysisType == expected.analysisType
                  && element->forceValue == expected.forceValue && element->restLength == expected.restLength,
              label + ": member " + std::to_string(expected.id) + " keeps its type and force");
    }
    const auto expectedCoords = coordinates(geometryOnly);
    for (const auto& [id, coord] : coordinates(model)) {
        check(coord == expectedCoords.at(id), label + ": subnode " + std::to_string(id) + " keeps its coordinates");
    }
}

void checkAllType1(const GuiModel& model, const std::vector<int>& ids, const std::string& label) {
    for (int id : ids) {
        const Element* element = model.findElement(id);
        check(element != nullptr && element->analysisType == 1 && element->restLength > 0.0,
              label + ": member " + std::to_string(id) + " is type1");
    }
}

void cableNetFormFinding() {
    GuiModel model;
    CableNetTemplateOptions options;
    options.carryingForce = 12000.0;
    options.stabilizingForce = 9000.0;
    const auto result = createCableNet(model, options);
    check(result.ok && result.equilibrium.ok, "net form finding: " + result.equilibrium.message.toStdString());
    check(result.equilibrium.mode == CableEquilibriumMode::FormFinding, "net defaults to form finding");
    checkAllType1(model, result.carryingCableElementIds, "net carrying");
    checkAllType1(model, result.stabilizingCableElementIds, "net stabilizing");
    for (int id : result.carryingCableElementIds) {
        check(std::abs(type1Force(model, *model.findElement(id)) - 12000.0) < 1.0e-3,
              "net carrying cables keep the given force");
    }
    for (int id : result.stabilizingCableElementIds) {
        check(std::abs(type1Force(model, *model.findElement(id)) - 9000.0) < 1.0e-3,
              "net stabilizing cables keep the given force");
    }
    check(result.equilibrium.maxNodeMove > 1.0e-3, "net form finding changes the interior shape");
    checkSelfEquilibrium(model, options.spanX, "net form finding");
    check(result.data.value(QStringLiteral("equilibrium")).toObject().value(QStringLiteral("ok")).toBool(),
          "net result data reports the equilibrium");
    check(cableEquilibriumFallbackNotice(result.equilibrium).isEmpty(), "no fallback notice after a solved equilibrium");
}

void cableNetForceFindingFailsWithoutSelfStress() {
    // An elliptic boundary on a regular plan grid has no self-stress state.
    GuiModel model;
    CableNetTemplateOptions options;
    options.equilibriumMode = CableEquilibriumMode::ForceFinding;
    const auto result = createCableNet(model, options);
    check(result.ok && !result.equilibrium.ok && result.equilibrium.selfStressModeCount == 0,
          "elliptic net force finding reports no self-stress");
    for (int id : result.carryingCableElementIds) {
        check(model.findElement(id)->analysisType == 0, "failed force finding leaves the cables as type0");
    }
    GuiModel geometryOnly;
    options.equilibriumMode = CableEquilibriumMode::None;
    createCableNet(geometryOnly, options);
    checkFallsBackToGeometry(model, geometryOnly, "net force finding fallback");
    check(cableEquilibriumFallbackNotice(result.equilibrium).contains(QStringLiteral("还需要找力")),
          "fallback notice asks for force finding");
}

void cableNetCornerSupports() {
    // Corner supports on a rectangular net: the boundary rows become free edge cables.
    GuiModel model;
    CableNetTemplateOptions options;
    options.boundaryShape = QStringLiteral("rectangle");
    options.supportMode = QStringLiteral("corners");
    options.divisionsX = 8;
    options.divisionsY = 8;
    options.riseX = 3.0;
    options.sagY = 3.0;
    const auto result = createCableNet(model, options);
    std::printf("net corners: %s\n", qPrintable(result.equilibrium.message));
    if (result.equilibrium.ok) {
        checkSelfEquilibrium(model, options.spanX, "corner-supported net");
    }
}

void cableNetRectangleForceFinding() {
    GuiModel model;
    CableNetTemplateOptions options;
    options.boundaryShape = QStringLiteral("rectangle");
    options.equilibriumMode = CableEquilibriumMode::ForceFinding;
    options.maxCableForce = 20000.0;
    const auto before = [&] {
        GuiModel probe;
        CableNetTemplateOptions geometry = options;
        geometry.equilibriumMode = CableEquilibriumMode::None;
        createCableNet(probe, geometry);
        return coordinates(probe);
    }();
    const auto result = createCableNet(model, options);
    check(result.ok && result.equilibrium.ok, "rectangular net force finding: " + result.equilibrium.message.toStdString());
    check(std::abs(result.equilibrium.maxCableForce - 20000.0) < 1.0e-3 * 20000.0, "force finding scales to the max cable force");
    check(result.equilibrium.minCableForce > 0.0, "force finding keeps every cable in tension");
    check(maxMove(before, model) < 1.0e-6 * options.spanX, "force finding keeps the given shape");
    checkSelfEquilibrium(model, options.spanX, "rectangular net force finding");
}

void cableTrussDefault() {
    // Straight radial cables: the intermediate struts carry no force, the inner-ring struts do.
    GuiModel model;
    CableTrussTemplateOptions options;
    QElapsedTimer timer;
    timer.start();
    const auto result = createCableTruss(model, options);
    std::printf("truss default (%lld ms): %s\n", timer.elapsed(), qPrintable(result.equilibrium.message));
    check(result.ok && result.equilibrium.ok, "truss default: " + result.equilibrium.message.toStdString());
    check(result.equilibrium.mode == CableEquilibriumMode::ForceFinding, "truss defaults to force finding");
    check(result.equilibrium.minCableForce > 0.0 && result.equilibrium.minStrutForce < 0.0,
          "default truss: cables in tension, inner struts in compression");
    checkAllType1(model, result.upperRadialCableElementIds, "truss upper radial");
    checkAllType1(model, result.ringCableElementIds, "truss ring");
    checkAllType1(model, result.strutElementIds, "truss struts");
    checkSelfEquilibrium(model, 2.0 * options.outerSemiAxisX, "truss default");
}

void cableTrussFormFindingFallsBack() {
    // Equal radial and inner-ring forces cannot hold 32 sectors of the inner ring: form finding does
    // not converge, and the truss is built as without equilibrium (type0 cables) plus a one-line notice.
    CableTrussTemplateOptions options;
    options.equilibriumMode = CableEquilibriumMode::FormFinding;
    GuiModel model;
    QElapsedTimer timer;
    timer.start();
    const auto result = createCableTruss(model, options);
    std::printf("truss form finding fallback (%lld ms): %s\n", timer.elapsed(), qPrintable(result.equilibrium.message));
    check(result.ok && result.equilibrium.attempted() && !result.equilibrium.ok,
          "equal-force truss form finding fails but the truss is still created");
    GuiModel geometryOnly;
    options.equilibriumMode = CableEquilibriumMode::None;
    createCableTruss(geometryOnly, options);
    checkFallsBackToGeometry(model, geometryOnly, "truss form finding fallback");
    check(cableEquilibriumFallbackNotice(result.equilibrium).contains(QStringLiteral("还需要找形")),
          "fallback notice asks for form finding");
    check(!result.data.value(QStringLiteral("equilibrium")).toObject().value(QStringLiteral("ok")).toBool(true),
          "truss result data reports the failed equilibrium");
}

void cableTrussLensFormFinding() {
    // Lens-shaped radial trusses: the radial cables keep a constant horizontal force, so the
    // struts stay vertical and compressed.
    GuiModel model;
    CableTrussTemplateOptions options;
    options.equilibriumMode = CableEquilibriumMode::FormFinding;
    options.upperSag = 2.0;
    options.lowerSag = 2.0;
    const auto result = createCableTruss(model, options);
    check(result.ok && result.equilibrium.ok, "lens truss form finding: " + result.equilibrium.message.toStdString());
    double maxTilt = 0.0;
    for (int id : result.strutElementIds) {
        const Element* strut = model.findElement(id);
        const gt::math::Vector3 axis = model.findSubnode(strut->subnodeIds.back())->preciseLocalCoord
                                       - model.findSubnode(strut->subnodeIds.front())->preciseLocalCoord;
        maxTilt = std::max(maxTilt, std::hypot(axis.x(), axis.y()) / std::abs(axis.z()));
    }
    check(maxTilt < 1.0e-6, "lens truss struts stay vertical");
    for (std::size_t sector = 0; sector < 4; ++sector) {
        const int first = result.upperRadialCableElementIds[sector * options.radialDivisions];
        check(std::abs(type1Force(model, *model.findElement(first)) - options.initialForce) < 1.0e-2,
              "the inner segment of each radial cable carries the given force");
    }
    checkSelfEquilibrium(model, 2.0 * options.outerSemiAxisX, "lens truss form finding");
}

void cableTrussForceFinding() {
    GuiModel model;
    CableTrussTemplateOptions options;
    options.equilibriumMode = CableEquilibriumMode::ForceFinding;
    options.upperSag = 2.0;
    options.lowerSag = 2.0;
    const auto result = createCableTruss(model, options);
    check(result.ok && result.equilibrium.ok, "truss force finding: " + result.equilibrium.message.toStdString());
    check(result.equilibrium.selfStressModeCount == 1, "spoke truss has one symmetric self-stress mode");
    check(std::abs(result.equilibrium.maxCableForce - options.maxCableForce) < 1.0e-3 * options.maxCableForce,
          "truss force finding scales to the max cable force");
    checkAllType1(model, result.strutElementIds, "truss struts");
    checkSelfEquilibrium(model, 2.0 * options.outerSemiAxisX, "truss force finding");
}

void cableDomeForceFinding(const QString& type) {
    GuiModel model;
    CableDomeTemplateOptions options;
    options.type = type;
    QElapsedTimer timer;
    timer.start();
    const auto result = createCableDome(model, options);
    std::printf("dome %s (%lld ms): %s\n", qPrintable(type), timer.elapsed(), qPrintable(result.equilibrium.message));
    const std::string label = "dome " + type.toStdString();
    check(result.ok && result.equilibrium.ok, label + " force finding: " + result.equilibrium.message.toStdString());
    check(result.equilibrium.mode == CableEquilibriumMode::ForceFinding, "dome defaults to force finding");
    check(result.equilibrium.selfStressModeCount == 1, label + " has one integral self-stress mode");
    check(result.equilibrium.minCableForce > 0.0 && result.equilibrium.maxStrutForce < 0.0,
          label + ": cables in tension, struts in compression");
    check(std::abs(result.equilibrium.maxCableForce - options.maxCableForce) < 1.0e-3 * options.maxCableForce,
          label + " scales to the max cable force");
    checkAllType1(model, result.ridgeCableElementIds, label + " ridge");
    checkAllType1(model, result.hoopCableElementIds, label + " hoop");
    checkAllType1(model, result.diagonalCableElementIds, label + " diagonal");
    checkAllType1(model, result.strutElementIds, label + " strut");
    checkSelfEquilibrium(model, options.span, label);
}

void cableDomeWithRingBeamAndNeighbours() {
    // Only the template's own members take part: an existing net next to it and the dome's ring
    // beam stay as they are, the boundary ring is anchored.
    CableNetTemplateOptions netOptions;
    netOptions.equilibriumMode = CableEquilibriumMode::None;
    CableDomeTemplateOptions options;
    options.includeRingBeam = true;

    GuiModel geometryOnly;
    createCableNet(geometryOnly, netOptions);
    CableDomeTemplateOptions geometryOptions = options;
    geometryOptions.equilibriumMode = CableEquilibriumMode::None;
    createCableDome(geometryOnly, geometryOptions);
    const auto initial = coordinates(geometryOnly);

    GuiModel model;
    const auto net = createCableNet(model, netOptions);
    const auto dome = createCableDome(model, options);
    check(dome.ok && dome.equilibrium.ok, "dome with ring beam: " + dome.equilibrium.message.toStdString());
    check(!dome.ringBeamBeamElementIds.empty(), "ring beam is still created");
    for (int id : net.carryingCableElementIds) {
        check(model.findElement(id)->analysisType == 0, "neighbouring net cables are untouched");
    }
    std::vector<int> fixedIds = net.subnodeIds;
    for (int nodeId : dome.ringBeamNodeIds) {
        for (const Subnode& subnode : model.findGeneralizedNode(nodeId)->subnodes) {
            fixedIds.push_back(subnode.id);
        }
    }
    for (int id : fixedIds) {
        check((model.findSubnode(id)->preciseLocalCoord - initial.at(id)).norm() == 0.0,
              "neighbouring net and ring beam nodes keep their coordinates");
    }
}

void jsonOptions() {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("equilibriumMode"), QStringLiteral("force_finding"));
    parameters.insert(QStringLiteral("maxCableForce"), 55000.0);
    const CableNetTemplateOptions net = cableNetTemplateOptionsFromJson(parameters);
    check(net.equilibriumMode == CableEquilibriumMode::ForceFinding && net.maxCableForce == 55000.0,
          "net reads equilibriumMode/maxCableForce");
    parameters.insert(QStringLiteral("equilibriumMode"), QStringLiteral("none"));
    check(cableTrussTemplateOptionsFromJson(parameters).equilibriumMode == CableEquilibriumMode::None,
          "truss reads equilibriumMode none");
    check(cableDomeTemplateOptionsFromJson(QJsonObject()).equilibriumMode == CableEquilibriumMode::ForceFinding,
          "dome JSON defaults to force finding");
    check(cableTrussTemplateOptionsFromJson(QJsonObject()).equilibriumMode == CableEquilibriumMode::ForceFinding,
          "truss JSON defaults to force finding");
    check(cableNetTemplateOptionsFromJson(QJsonObject()).equilibriumMode == CableEquilibriumMode::FormFinding,
          "net JSON defaults to form finding");
    // The dialogs store the mode key in their combo boxes.
    for (CableEquilibriumMode mode :
         {CableEquilibriumMode::FormFinding, CableEquilibriumMode::ForceFinding, CableEquilibriumMode::None}) {
        check(cableEquilibriumModeFromKey(cableEquilibriumModeKey(mode), CableEquilibriumMode::FormFinding) == mode,
              "mode keys round-trip");
    }
    check(cableEquilibriumModeFromKey(QStringLiteral("找力"), CableEquilibriumMode::None) == CableEquilibriumMode::ForceFinding
              && cableEquilibriumModeFromKey(QStringLiteral("?"), CableEquilibriumMode::None) == CableEquilibriumMode::None,
          "mode keys accept Chinese names and fall back on unknown ones");
}

void timings() {
    {
        GuiModel model;
        CableNetTemplateOptions options;
        options.divisionsX = 40;
        options.divisionsY = 40;
        QElapsedTimer timer;
        timer.start();
        const auto result = createCableNet(model, options);
        std::printf("net 40x40 form finding: %lld ms, %s\n", timer.elapsed(), qPrintable(result.equilibrium.message));
    }
    {
        GuiModel model;
        CableDomeTemplateOptions options;
        options.ringCount = 8;
        options.sectorCount = 48;
        options.span = 80.0;
        QElapsedTimer timer;
        timer.start();
        const auto result = createCableDome(model, options);
        std::printf("dome 8x48 force finding: %lld ms, %s\n", timer.elapsed(), qPrintable(result.equilibrium.message));
    }
    {
        GuiModel model;
        CableTrussTemplateOptions options;
        options.sectorCount = 64;
        options.radialDivisions = 6;
        QElapsedTimer timer;
        timer.start();
        const auto result = createCableTruss(model, options);
        std::printf("truss 64x6 force finding: %lld ms, %s\n", timer.elapsed(), qPrintable(result.equilibrium.message));
    }
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    setvbuf(stdout, nullptr, _IONBF, 0);
    try {
        jsonOptions();
        cableNetFormFinding();
        cableNetForceFindingFailsWithoutSelfStress();
        cableNetRectangleForceFinding();
        cableNetCornerSupports();
        cableDomeForceFinding(QStringLiteral("rib_ring"));
        cableDomeForceFinding(QStringLiteral("sunflower"));
        cableDomeWithRingBeamAndNeighbours();
        cableTrussForceFinding();
        cableTrussLensFormFinding();
        cableTrussDefault();
        cableTrussFormFindingFallsBack();
        timings();
    } catch (const std::exception& exception) {
        std::cerr << "FAILED: " << exception.what() << '\n';
        return 1;
    }
    std::cout << "cable template equilibrium tests passed (" << checks << " checks)\n";
    return 0;
}
