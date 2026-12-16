// Cable dome, cable truss, curve grid frame, ring truss, space frame and spherical shell
// templates: large builds must run in bulk (no per-item O(n) rescans) and still end with the same
// self-weight loads, beam DOF modes, sections and ids as item-by-item creation.
// Build and run (rebuild general_tensegrity_native first):
//   python tests/run_solid_modeling_integration_tests.py --source tests/TemplateBulkBuildTests.cpp
//          --work-dir <dir>
#include "model/GuiModel.h"
#include "templates/CableDomeTemplateService.h"
#include "templates/CableTrussTemplateService.h"
#include "templates/CurveGridFrameTemplateService.h"
#include "templates/RingTrussTemplateService.h"
#include "templates/SpaceFrameTemplateService.h"
#include "templates/SphericalShellTemplateService.h"

#include <QCoreApplication>
#include <QElapsedTimer>

#include <cmath>
#include <functional>
#include <iostream>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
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

// Ids a template reported, grouped with the section name each group should carry.
struct Built {
    bool ok = false;
    std::vector<int> nodeIds;
    std::vector<int> supportIds;
    std::vector<std::pair<std::vector<int>, QString>> lineGroups;
    std::vector<std::pair<std::vector<int>, QString>> beamGroups;

    std::vector<int> lineIds() const {
        std::vector<int> ids;
        for (const auto& group : lineGroups) {
            ids.insert(ids.end(), group.first.begin(), group.first.end());
        }
        return ids;
    }
    std::vector<int> beamIds() const {
        std::vector<int> ids;
        for (const auto& group : beamGroups) {
            ids.insert(ids.end(), group.first.begin(), group.first.end());
        }
        return ids;
    }
};

using Builder = std::function<Built(GuiModel&, int size, const QString& name)>;

std::vector<int> joined(std::initializer_list<const std::vector<int>*> parts) {
    std::vector<int> ids;
    for (const std::vector<int>* part : parts) {
        ids.insert(ids.end(), part->begin(), part->end());
    }
    return ids;
}

RingBeamProfile ringBeamProfile() {
    RingBeamProfile profile;
    profile.sectionShape = QStringLiteral("rhombus");
    profile.sectionLibraryKind = QStringLiteral("pipe");
    profile.sectionName = QStringLiteral("ring");
    return profile;
}

Built buildDome(GuiModel& model, int size, const QString& name) {
    CableDomeTemplateOptions options;
    options.name = name;
    options.type = QStringLiteral("sunflower");
    options.ringCount = size;
    options.sectorCount = 3 * size;
    // Only the bulk build is timed here; the equilibrium solve has its own tests.
    options.equilibriumMode = CableEquilibriumMode::None;
    options.includeRingBeam = true;
    options.ringBeam = ringBeamProfile();
    options.cableSectionLibraryKind = QStringLiteral("cable");
    options.cableSectionName = QStringLiteral("cable");
    options.strutSectionLibraryKind = QStringLiteral("pipe");
    options.strutSectionName = QStringLiteral("strut");
    const auto result = createCableDome(model, options);
    Built built;
    built.ok = result.ok && !result.ringBeamBeamElementIds.empty();
    built.nodeIds = result.nodeIds;
    built.supportIds = result.supportConstraintIds;
    built.lineGroups = {{joined({&result.ridgeCableElementIds, &result.hoopCableElementIds, &result.diagonalCableElementIds}),
                         QStringLiteral("cable")},
                        {result.strutElementIds, QStringLiteral("strut")}};
    built.beamGroups = {{result.ringBeamBeamElementIds, QStringLiteral("ring")}};
    return built;
}

Built buildTruss(GuiModel& model, int size, const QString& name) {
    CableTrussTemplateOptions options;
    options.name = name;
    options.sectorCount = 360;
    options.radialDivisions = size;
    options.equilibriumMode = CableEquilibriumMode::None;
    options.includeRingBeam = true;
    options.ringBeam = ringBeamProfile();
    options.cableSectionLibraryKind = QStringLiteral("cable");
    options.cableSectionName = QStringLiteral("cable");
    options.strutSectionLibraryKind = QStringLiteral("pipe");
    options.strutSectionName = QStringLiteral("strut");
    const auto result = createCableTruss(model, options);
    Built built;
    built.ok = result.ok && !result.ringBeamBeamElementIds.empty();
    built.nodeIds = result.nodeIds;
    built.supportIds = result.supportConstraintIds;
    built.lineGroups = {{joined({&result.upperRadialCableElementIds, &result.lowerRadialCableElementIds, &result.ringCableElementIds}),
                         QStringLiteral("cable")},
                        {result.strutElementIds, QStringLiteral("strut")}};
    built.beamGroups = {{result.ringBeamBeamElementIds, QStringLiteral("ring")}};
    return built;
}

Built buildCurveGrid(GuiModel& model, int size, const QString& name) {
    CurveGridFrameTemplateOptions options;
    options.name = name;
    for (int i = 0; i <= 20; ++i) {
        const double t = 3.14159265358979 * i / 20.0;
        options.curvePoints.emplace_back(static_cast<float>(-40.0 * std::cos(t)), 0.0f, static_cast<float>(15.0 * std::sin(t)));
    }
    options.curveDivisions = 2 * size;
    options.widthDivisions = size;
    options.width = 40.0;
    options.includeSupports = true;
    options.supportMode = QStringLiteral("edges");
    options.sectionLibraryKind = QStringLiteral("pipe");
    options.sectionName = QStringLiteral("frame");
    const auto result = createCurveGridFrame(model, options);
    Built built;
    built.ok = result.ok;
    built.nodeIds = result.nodeIds;
    built.supportIds = result.supportConstraintIds;
    built.beamGroups = {{result.beamElementIds, QStringLiteral("frame")}};
    return built;
}

Built buildRingTruss(GuiModel& model, int size, const QString& name) {
    RingTrussTemplateOptions options;
    options.name = name;
    options.sectionShape = QStringLiteral("rhombus");
    options.segmentCount = size;
    options.includeSupports = true;
    options.sectionLibraryKind = QStringLiteral("pipe");
    options.sectionName = QStringLiteral("ring");
    const auto result = createRingTruss(model, options);
    Built built;
    built.ok = result.ok && !result.webBeamElementIds.empty();
    built.nodeIds = result.nodeIds;
    built.supportIds = result.supportConstraintIds;
    built.beamGroups = {{joined({&result.chordBeamElementIds, &result.frameBeamElementIds, &result.webBeamElementIds}),
                         QStringLiteral("ring")}};
    return built;
}

Built buildSpaceFrame(GuiModel& model, int size, const QString& name) {
    SpaceFrameTemplateOptions options;
    options.name = name;
    options.divisionsX = size;
    options.divisionsY = size;
    options.spanX = size;
    options.spanY = size;
    options.includeSupports = true;
    options.supportMode = QStringLiteral("edges");
    options.sectionLibraryKind = QStringLiteral("pipe");
    options.sectionName = QStringLiteral("frame");
    const auto result = createSpaceFrame(model, options);
    Built built;
    built.ok = result.ok;
    built.nodeIds = result.nodeIds;
    built.supportIds = result.supportConstraintIds;
    built.beamGroups = {{result.beamElementIds, QStringLiteral("frame")}};
    return built;
}

Built buildShell(GuiModel& model, int size, const QString& name) {
    SphericalShellTemplateOptions options;
    options.name = name;
    options.type = QStringLiteral("kiewitt");
    options.span = 80.0;
    options.rise = 15.0;
    options.radialDivisions = size;
    options.circumferentialDivisions = 6 * size;
    // Kiewitt subdivides each sector by frequency (else circumferential / sectors = 6),
    // so size 24 gives 1 + 24 * 24 * 25 / 2 = 7201 nodes.
    options.frequency = size;
    options.includeSupports = true;
    options.sectionLibraryKind = QStringLiteral("pipe");
    options.sectionName = QStringLiteral("shell");
    const auto result = createSphericalShell(model, options);
    Built built;
    built.ok = result.ok;
    built.nodeIds = result.nodeIds;
    built.supportIds = result.supportConstraintIds;
    built.beamGroups = {{result.beamElementIds, QStringLiteral("shell")}};
    return built;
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

    std::set<int> nodeIds;
    std::set<int> elementIds;
    std::set<int> beamIds;
    std::set<int> constraintIds;
    for (const GeneralizedNode& node : model.generalizedNodes()) {
        check(nodeIds.insert(node.id).second, label + ": node ids stay unique");
    }
    for (const Element& element : model.elements()) {
        check(elementIds.insert(element.id).second, label + ": element ids stay unique");
    }
    for (const BeamElement& beam : model.beamElements()) {
        check(beamIds.insert(beam.id).second, label + ": beam ids stay unique");
    }
    for (const Constraint& constraint : model.constraints()) {
        check(constraintIds.insert(constraint.id).second, label + ": constraint ids stay unique");
    }
}

void checkSections(const GuiModel& model, const Built& built, const std::string& label) {
    for (const auto& [ids, sectionName] : built.lineGroups) {
        for (int id : ids) {
            const Element* element = model.findElement(id);
            check(element != nullptr && element->sectionName == sectionName, label + ": line members get their section");
        }
    }
    for (const auto& [ids, sectionName] : built.beamGroups) {
        for (int id : ids) {
            const BeamElement* beam = model.findBeamElement(id);
            check(beam != nullptr && beam->sectionName == sectionName, label + ": beams get their section");
        }
    }
}

struct TemplateCase {
    std::string label;
    Builder build;
    int largeSize;
    std::size_t minNodes;
    int smallSize;
};

// Large sizes: item-by-item builds took 144-174 s each (the ring truss, capped at 360 segments,
// 6 s; a 100x100 space frame still 17 s with bulk scopes until beam ids got a bulk counter).
const std::vector<TemplateCase>& templateCases() {
    static const std::vector<TemplateCase> cases = {
        {"cable dome", buildDome, 30, 5000, 3},
        {"cable truss", buildTruss, 8, 7000, 1},
        {"curve grid frame", buildCurveGrid, 35, 5000, 4},
        {"ring truss", buildRingTruss, 360, 1000, 16},
        {"space frame", buildSpaceFrame, 100, 20000, 4},
        {"spherical shell", buildShell, 24, 7000, 4},
    };
    return cases;
}

void largeBuildsAreNotQuadratic() {
    for (const TemplateCase& templateCase : templateCases()) {
        GuiModel model;
        QElapsedTimer timer;
        timer.start();
        const Built built = templateCase.build(model, templateCase.largeSize, QString::fromStdString(templateCase.label));
        const qint64 elapsedMs = timer.elapsed();
        const std::string label = templateCase.label + " " + std::to_string(templateCase.largeSize);
        check(built.ok && model.generalizedNodes().size() >= templateCase.minNodes && !built.supportIds.empty(),
              label + ": large template is created");
        check(elapsedMs < 3000, label + ": builds in under 3 s (took " + std::to_string(elapsedMs) + " ms)");
        std::cout << label << ": " << model.generalizedNodes().size() << " nodes, " << model.elements().size()
                  << " line elements, " << model.beamElements().size() << " beams in " << elapsedMs << " ms\n";
        checkDeferredState(model, label);
        checkSections(model, built, label);
    }
}

void appendsToExistingModel() {
    // A template added next to existing items continues their ids (beam ids included).
    for (const TemplateCase& templateCase : templateCases()) {
        GuiModel model;
        const Built first = templateCase.build(model, templateCase.smallSize, QStringLiteral("First"));
        const Built second = templateCase.build(model, templateCase.smallSize, QStringLiteral("Second"));
        const std::string label = templateCase.label + " twice";
        check(first.ok && second.ok, label + ": both templates are created");
        check(second.nodeIds.front() > first.nodeIds.back(), label + ": node ids continue");
        check(second.supportIds.front() > first.supportIds.back(), label + ": support ids continue");
        if (!first.lineIds().empty()) {
            check(second.lineIds().front() > first.lineIds().back(), label + ": line element ids continue");
        }
        const std::vector<int> firstBeams = first.beamIds();
        const std::vector<int> secondBeams = second.beamIds();
        check(!firstBeams.empty() && secondBeams.front() > firstBeams.back(), label + ": beam ids continue");
        check(secondBeams.front() == static_cast<int>(firstBeams.size()) + 1,
              label + ": beam ids stay dense (no id skipped by the bulk counter)");
        checkDeferredState(model, label);
        checkSections(model, second, label);
    }
}

int addRejectedThenValidBeam(GuiModel& model) {
    const int a = model.findGeneralizedNode(model.addSingleNode(QStringLiteral("A"), QVector3D(0.0f, 0.0f, 0.0f), 0.0f))
                      ->subnodes.front().id;
    const int b = model.findGeneralizedNode(model.addSingleNode(QStringLiteral("B"), QVector3D(0.0f, 0.0f, 0.0f), 0.0f))
                      ->subnodes.front().id;
    const int c = model.findGeneralizedNode(model.addSingleNode(QStringLiteral("C"), QVector3D(1.0f, 0.0f, 0.0f), 0.0f))
                      ->subnodes.front().id;
    check(model.addBeamElement(QStringLiteral("zero length"), a, b, 2.06e11, 1.0e-4, 1.0e-8, 1.0e-8, 1.0e-8, 7850.0, 0.3, true)
              == 0,
          "a zero-length beam is rejected");
    return model.addBeamElement(QStringLiteral("valid"), a, c, 2.06e11, 1.0e-4, 1.0e-8, 1.0e-8, 1.0e-8, 7850.0, 0.3, true);
}

void rejectedBeamKeepsIdSequence() {
    GuiModel itemByItem;
    const int expectedId = addRejectedThenValidBeam(itemByItem);
    GuiModel bulk;
    int bulkId = 0;
    {
        auto bulkMutation = bulk.beginBulkMutation();
        bulkId = addRejectedThenValidBeam(bulk);
    }
    check(expectedId == 1 && bulkId == expectedId, "a rejected beam does not use up a bulk beam id");
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        largeBuildsAreNotQuadratic();
        appendsToExistingModel();
        rejectedBeamKeepsIdSequence();
    } catch (const std::exception& exception) {
        std::cerr << "FAILED: " << exception.what() << '\n';
        return 1;
    }
    std::cout << "template bulk build tests passed (" << checks << " checks)\n";
    return 0;
}
