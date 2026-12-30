// Run with tests/run_solid_modeling_integration_tests.py --source tests/MembraneCutBackTests.cpp
#include "model/DesignBaselineService.h"
#include "model/MembraneCuttingPatternService.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using namespace gt::model;
using gt::math::Vector3;
using Service = MembraneCuttingPatternService;

int checks = 0;
void require(bool value, const char* message) {
    ++checks;
    if (!value) throw std::runtime_error(message);
}

struct FlatSheet {
    GuiModel model;
    std::vector<int> ids;
    std::array<int, 25> points{};
    int node(double x, double y) {
        const int owner = model.addSingleNodePrecise("point", Vector3(x, y, 0.0));
        return model.findGeneralizedNode(owner)->subnodes.front().id;
    }
    FlatSheet() {
        for (int i = 0; i < 25; ++i) points[i] = node(i % 5, i / 5);
        auto add = [&](int a, int b, int c) {
            int id = model.addMembraneElement("sheet", {points[a], points[b], points[c]},
                                              0, 1.e5, 1000., .3, {}, 0., 1.e8, .001, 0.);
            require(id > 0, "fixture membrane creation");
            ids.push_back(id);
        };
        for (int i = 0; i < 20; ++i) {
            if (i % 5 == 4) continue;
            add(i, i + 1, i + 6);
            add(i, i + 5, i + 6); // Opposite winding. Restore the element's own corner order.
        }
    }
    MembraneCuttingPatternResult cut() const {
        MembraneCuttingPatternOptions options;
        options.stripWidth = 12.;
        options.relaxationIterations = 60;
        MembraneCuttingPatternResult result;
        QString error;
        if (!Service::build(model, ids, options, &result, &error)) {
            throw std::runtime_error(error.toStdString());
        }
        require(result.panels.size() == 1, "one sheet panel");
        return result;
    }
    GuiModel assemble(const MembraneCuttingPatternResult& cut) const {
        GuiModel draft;
        QString error;
        MembraneCuttingCutBackModelSummary summary;
        if (!Service::buildCutBackDraftModel(model, ids, cut, &draft, &summary, &error)) {
            throw std::runtime_error(error.toStdString());
        }
        require(summary.membraneElements == static_cast<int>(ids.size())
                && !summary.staleSourceMembranes && !summary.droppedTriangles, "complete assembly");
        return draft;
    }
};

void dimensionsDriveStress() {
    FlatSheet sheet;
    const auto cut = sheet.cut();
    const double expectedArea = 16. / (1. + 2. * (1. - .3) * 1000. / 1.e5);
    require(std::abs(cut.panels.front().targetArea2d - expectedArea) < 1.e-9,
            "target area uses the same finite strain as the material");
    auto smaller = cut;
    for (auto& v : smaller.panels.front().vertices) v.x *= .99;
    auto first = sheet.assemble(cut);
    auto second = sheet.assemble(smaller);
    for (int id : sheet.ids) {
        const auto& a = *first.findElement(id);
        const auto& b = *second.findElement(id);
        require(a.analysisType == 1 && b.analysisType == 1, "converted to elastic");
        require(a.referenceMetric != b.referenceMetric, "stored pattern metric");
        require(second.membraneStressValue(b) > first.membraneStressValue(a) + 100.,
                "shortening the pattern increases tension at fixed geometry");
        require(sheet.model.findElement(id)->analysisType == 0, "source unchanged");
    }
    auto previous = second.elements();
    require(DesignBaselineService::applyType1Baseline(second), "apply design baseline");
    for (const auto& e : previous) {
        require(second.findElement(e.id)->referenceMetric == e.referenceMetric, "baseline preserves pattern");
    }
}

void orthotropicTargetIsConsistent() {
    FlatSheet sheet;
    for (int id : sheet.ids) {
        require(sheet.model.updateMembraneMaterialModel(id, "orthotropic", 1.e9, 2.e8, 1.e8, .2, .37),
                "orthotropic material");
    }
    auto a = sheet.cut();
    require(DesignBaselineService::applyType1Baseline(sheet.model), "equivalent type 1");
    auto b = sheet.cut();
    const auto& before = a.panels.front().triangles;
    const auto& after = b.panels.front().triangles;
    require(before.size() == after.size(), "identical number of triangles");
    for (const auto& t : before) {
        auto i = std::find_if(after.begin(), after.end(), [&](const auto& v) {
            return v.sourceElementId == t.sourceElementId;
        });
        require(i != after.end(), "matching orthotropic source triangle");
        require(std::abs(t.targetN1 - t.targetN2) > .1, "equal spatial tension has unequal material resultants");
        require(std::abs(i->targetN1 - t.targetN1) < 1.e-6 && std::abs(i->targetN2 - t.targetN2) < 1.e-6
                && std::abs(i->targetN12 - t.targetN12) < 1.e-6, "type 0 and type 1 targets agree");
    }
}

void compressiveAndZeroTargets() {
    FlatSheet sheet;
    const auto setMetric = [&](double ratio) {
        auto elements = sheet.model.elements();
        for (auto& e : elements) {
            e.analysisType = 1;
            require(sheet.model.membraneReferenceMetricPrecise(e.subnodeIds, &e.referenceMetric), "current metric");
            for (double& g : e.referenceMetric) g /= ratio;
        }
        require(sheet.model.updateMembraneElementsBatch(elements) == static_cast<int>(elements.size()),
                "assign reference metric");
    };
    setMetric(.98);
    const auto compressed = sheet.cut();
    const auto& panel = compressed.panels.front();
    require(panel.invalidStressTargetCount == static_cast<int>(sheet.ids.size())
            && panel.qualityStatus == "STRESS_CONFLICT", "compressive state cannot pass");
    require(compressed.warnings.join(" ").contains(QStringLiteral("受压")), "compression warning");
    for (const auto& t : panel.triangles)
        require(t.targetN1 < -1400. && t.targetN2 < -1400., "signed target preserved");
    // Both normal components can be tensile while shear makes a principal force negative.
    auto sheared = sheet.model.elements();
    for (auto& e : sheared) {
        e.referenceMetric = {.998 * .998, .998 * .978, .978 * .978 + .998 * .998};
    }
    require(sheet.model.updateMembraneElementsBatch(sheared) == static_cast<int>(sheared.size()),
            "assign sheared metric");
    const auto mixed = sheet.cut();
    require(mixed.panels.front().invalidStressTargetCount == static_cast<int>(sheared.size()),
            "principal compression detected under shear");
    require(std::any_of(mixed.panels.front().triangles.begin(), mixed.panels.front().triangles.end(),
                        [](const auto& t) {
                            return t.targetN1 > 0. && t.targetN2 > 0.
                                && t.targetN1 * t.targetN2 < t.targetN12 * t.targetN12;
                        }), "opposite principal signs despite two tensile normal components");
    setMetric(1. - 1.e-12);
    const auto zero = sheet.cut();
    require(!zero.panels.front().hasStressTarget && !zero.panels.front().invalidStressTargetCount
            && zero.panels.front().qualityStatus == "NO_STRESS_TARGET", "roundoff near zero is not compression");
}

double totalWeight(const GuiModel& model) {
    double w = 0.;
    for (auto& load : model.loads()) if (load.groupId == model.selfWeightGroupId()) w -= load.preciseForce.z();
    return w;
}

void supportsAndLoads() {
    FlatSheet sheet;
    auto cut = sheet.cut();
    auto& model = sheet.model;
    const int supported = sheet.points[2], shared = sheet.points[0], moving = sheet.points[1];
    int support = model.addSupportConstraint("support", supported, {true,true,true}, QVector3D(2.f,0.f,0.f));
    const int roller = model.addSupportConstraint("roller", sheet.points[3], {true,false,false}, QVector3D(3.f,0.f,0.f));
    const int other = model.addMembraneElement("outside", {shared, sheet.node(-1, 0), sheet.node(0, -1)},
                                               0, 1.e5, 1000., .3, {}, 0., 1.e8, .001, 0.);
    const int cable = model.addElement("cable", shared, moving, 1, "Cable", 1.e6, .95, 0., 1.e-6);
    const int beam = model.addBeamElement("beam", moving, supported, 2.06e11, .01, 1.e-6, 1.e-6, 1.e-6, 0., .3);
    require(support > 0 && other > 0 && cable > 0 && beam > 0, "add support, adjacent panel, line and beam");
    for (auto& v : cut.panels.front().vertices) {
        if (v.xyz.y() == 0. && v.xyz.x() <= 3.) v.xyz.x() += .1;
    }
    const GuiModel draft = sheet.assemble(cut);
    require(draft.findSubnode(supported)->preciseLocalCoord == model.findSubnode(supported)->preciseLocalCoord
            && draft.findConstraint(support)->precisePrescribedTranslation
                == model.findConstraint(support)->precisePrescribedTranslation, "support stays fixed");
    require(roller > 0 && draft.findSubnode(sheet.points[3])->preciseLocalCoord.x() == 3.
            && draft.findConstraint(roller)->fixedTranslations == model.findConstraint(roller)->fixedTranslations
            && draft.findConstraint(roller)->precisePrescribedTranslation
                == model.findConstraint(roller)->precisePrescribedTranslation, "roller keeps its fixed coordinate and DOFs");
    require(draft.findSubnode(shared)->preciseLocalCoord == model.findSubnode(shared)->preciseLocalCoord
            && draft.findElement(other)->analysisType == 0
            && draft.findElement(other)->referenceMetric == model.findElement(other)->referenceMetric,
            "unselected membrane not altered");
    require(std::abs(draft.findSubnode(moving)->preciseLocalCoord.x() - 1.1) < 1.e-12, "free point moves");
    require(std::abs(draft.findElement(cable)->restLength - .95 * 1.1) < 1.e-12, "initial cable strain preserved");
    require(draft.findBeamElement(beam)->referenceStart == draft.findSubnode(moving)->preciseLocalCoord,
            "beam reference follows free point");
    require(totalWeight(model) > 0. && std::abs(totalWeight(draft) / totalWeight(model) - 1.1) < 1.e-10,
            "self weight uses updated line rest length");
}

void incompleteDraftIsNeverPublished() {
    FlatSheet sheet;
    const auto cut = sheet.cut();
    GuiModel output;
    output.addSingleNodePrecise("sentinel", Vector3(123., 456., 789.));
    auto reject = [&](const auto& change) {
        auto bad = cut;
        change(bad.panels[0]);
        QString error;
        MembraneCuttingCutBackModelSummary summary;
        require(!Service::buildCutBackDraftModel(sheet.model, sheet.ids, bad, &output, &summary, &error),
                "invalid assembly rejected");
        require(!error.isEmpty() && output.generalizedNodes().size() == 1
                && output.generalizedNodes().front().name == "sentinel", "failure leaves output unchanged");
    };
    reject([](auto& p) { p.triangles.pop_back(); });
    reject([](auto& p) { p.triangles.push_back(p.triangles.front()); });
    reject([](auto& p) { p.triangles.front().vertexIndices[0] = -1; });
    reject([](auto& p) { std::swap(p.triangles.front().vertexIndices[0], p.triangles.front().vertexIndices[1]); });
    reject([](auto& p) { p.vertices.front().anchorKey = 0; });
    // Passes the flattening tolerance but GuiModel would silently replace it with the 3D metric.
    reject([](auto& p) { for (auto& v : p.vertices) { v.x *= .005; v.y *= .005; } });
}
}

int main() {
    try {
        dimensionsDriveStress();
        orthotropicTargetIsConsistent();
        compressiveAndZeroTargets();
        supportsAndLoads();
        incompleteDraftIsNeverPublished();
        std::cout << "[PASS] " << checks << " cut-back checks\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "[FAIL] " << e.what() << '\n';
        return 1;
    }
}
