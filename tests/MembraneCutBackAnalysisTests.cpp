#include "analysis/MembraneCutBackAnalysis.h"
#include "model/GuiModel.h"
#include "model/MembraneCuttingPatternService.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::model;
using namespace gt::analysis;
using gt::math::Vector3;
using Pattern = MembraneCuttingPatternResult;
using Cutting = MembraneCuttingPatternService;
using Comparison = MembraneCutBackComparison;

void check(bool pass, const QString& message) {
    if (!pass) throw std::runtime_error(message.toStdString());
}

// Four triangles in a two-metre square. The sliding centre has no tangential
// stiffness in the constant-tension model, so constrain only its in-plane DOFs.
struct Fixture {
    GuiModel design;
    int center, load;
    std::vector<int> ids;
    Pattern cut;

    Fixture() {
        auto node = [&](int x, int y, bool fixed) {
            const int id = design.addSingleNodePrecise("Node", Vector3(x, y, 0));
            const int sub = design.findGeneralizedNode(id)->subnodes.front().id;
            check(design.addSupportConstraint("Support", sub, {true, true, fixed},
                                               QVector3D(float(x), float(y), 0)) > 0, "support");
            return sub;
        };
        const int corner[] = {node(-1,-1,true), node(1,-1,true), node(1,1,true), node(-1,1,true)};
        center = node(0, 0, false);
        for (int i = 0; i < 4; ++i) {
            int id = design.addMembraneElement("M", {corner[i], corner[(i+1)%4], center},
                                               0, 120000., 3000., .3, {}, 0., 1.2e8, .001, 0.);
            check(id > 0, "Type 0 membrane");
            ids.push_back(id);
        }
        load = design.addLoadGroup("selected");
        const int other = design.addLoadGroup("excluded");
        check(design.addPointLoad("P", center, load, {0,0,-120}) > 0, "point load");
        check(design.addPointLoad("ignored", center, other, {0,0,500}) > 0, "other point load");
        QString error;
        MembraneCuttingPatternOptions opts;
        opts.stripWidth = 5.;
        check(Cutting::build(design, ids, opts, &cut, &error), error);
        check(cut.panels.size() == 1 && cut.panels.front().triangles.size() == 4, "flat panel");
    }

    GuiModel assemble(const Pattern& pattern) const {
        QString error;
        GuiModel draft;
        check(Cutting::buildCutBackDraftModel(design, ids, pattern, &draft, nullptr, &error), error);
        return draft;
    }

    Comparison analyze(const Pattern& pattern, const GuiModel& draft) const {
        QString error;
        GuiModel solved;
        Comparison data;
        CutBackSolveOptions options;
        options.loadGroups = {load};
        bool before = false, after = false;
        options.stopRequested = [&](bool second, int, double) {
            (second ? after : before) = true;
            return false;
        };
        check(MembraneCutBackAnalysis::run(design, draft, pattern, options, &solved, &data, &error), error);
        check(before && after && std::isfinite(data.baseline.residual) && std::isfinite(data.solved.residual),
              "both equilibrium runs completed");
        check(data.nodes.size() == 5 && data.faces.size() == 4 && data.reactions.size() == 5, "comparison coverage");
        const auto it = std::find_if(data.nodes.begin(), data.nodes.end(), [&](const auto& n) { return n.id == center; });
        check(it != data.nodes.end() && it->baseline.z() < -1.e-4 && it->solved.z() < -1.e-4, "downward deflection");
        check(std::abs(data.maxDeviation + it->solved.z()) < 1.e-6 &&
              std::abs(data.baselineDrift + it->baseline.z()) < 1.e-6, "displacement output");
        check((solved.findSubnode(center)->preciseLocalCoord - it->solved).norm() < 1.e-9, "applied equilibrium");
        check(!solved.solutionGuess().values.empty(), "solution available for continuation");
        for (const auto& c : design.constraints()) {
            const auto& p = solved.findSubnode(c.subnodeIds.front())->preciseLocalCoord;
            for (int k = 0; k < 3; ++k)
                check(!c.fixedTranslations[k] || p[k] == c.precisePrescribedTranslation[k],
                      "fixed coordinates restored exactly");
        }
        check(design.findSubnode(center)->preciseLocalCoord.isZero() &&
              draft.findSubnode(center)->preciseLocalCoord.isZero(), "unchanged input coordinates");
        Vector3 initial = Vector3::Zero(), final = Vector3::Zero();
        for (const auto& r : data.reactions) {
            initial += r.baseline;
            final += r.solved;
        }
        const Vector3 expected(0, 0, 120);
        check((initial - expected).norm() < .01 && (final - expected).norm() < .01, "both runs balance selected load");
        for (const auto& f : data.faces) {
            check(f.baseline.isApprox(Vector3(3000,3000,0)) && f.solved.allFinite() && f.minPrincipal > 0.,
                  "initial tension and tensile solved result");
            const auto* e = solved.findElement(f.id);
            check(e->analysisType == 1 && e->referenceMetric == draft.findElement(f.id)->referenceMetric
                  && design.findElement(f.id)->analysisType == 0, "elastic cut metric retained");
        }
        return data;
    }
};

void testCutSizeAndLoad() {
    Fixture f;
    const auto draft = f.assemble(f.cut);
    const Comparison normal = f.analyze(f.cut, draft);
    auto smaller = f.cut;
    auto& panel = smaller.panels.front();
    for (auto* points : {&panel.vertices, &panel.outline}) {
        for (auto& p : *points) {
            p.x *= .99;
            p.y *= .99;
        }
    }
    const auto shrunkDraft = f.assemble(smaller);
    const Comparison shrunk = f.analyze(smaller, shrunkDraft);
    check(std::abs(normal.baselineDrift - shrunk.baselineDrift) < 1.e-7, "same design baseline");
    check(shrunk.maxDeviation < normal.maxDeviation - 1.e-5, "smaller cut reduces deflection");
    check(shrunk.maxReactionChange > normal.maxReactionChange + 1., "support response to smaller cut");
    check(shrunk.maxMembraneChange.norm() > normal.maxMembraneChange.norm() + 1., "stress response to smaller cut");
}

void testCancellationAndInvalidData() {
    Fixture f;
    const auto draft = f.assemble(f.cut);
    GuiModel output = f.design;
    Comparison data;
    data.maxDeviation = 123.;
    CutBackSolveOptions options;
    options.loadGroups = {f.load};
    auto rejected = [&](const Pattern& pattern) {
        QString error;
        check(!MembraneCutBackAnalysis::run(f.design, draft, pattern, options, &output, &data, &error),
              "invalid or interrupted solve must fail");
        check(!error.isEmpty() && data.maxDeviation == 123. && data.nodes.empty() &&
              output.findElement(f.ids.front())->analysisType == 0 && output.solutionGuess().values.empty() &&
              draft.findSubnode(f.center)->preciseLocalCoord.isZero(), "failed solve leaves input and outputs intact");
        return error;
    };
    for (bool stopAfter : {false, true}) {
        bool reached = false;
        options.stopRequested = [&](bool after, int, double) { return reached = (after == stopAfter); };
        const auto error = rejected(f.cut);
        check(reached && error.contains(QStringLiteral("取消")), "cancellation during requested stage");
    }
    options.stopRequested = {};
    auto broken = f.cut;
    broken.panels.front().triangles.pop_back();
    rejected(broken);
    broken = f.cut;
    broken.panels.front().invalidStressTargetCount = 1;
    rejected(broken);
    options.loadGroups = {123456};
    check(rejected(f.cut).contains(QStringLiteral("荷载组")), "unknown load group");
    options.loadGroups = {f.load};
    gt::model::InflationLoad pressure;
    pressure.id = 22;
    pressure.groupId = f.load;
    pressure.targetMembraneElementIds = f.ids;
    pressure.initialGaugePressure = 100.;
    f.design.replaceLoadData(f.design.loadGroups(), f.design.loads(), {}, {}, true, {}, {pressure});
    check(rejected(f.cut).contains(QStringLiteral("充气荷载")), "dropped pressure must block comparison");
}
} // namespace

int main() {
    try {
        testCutSizeAndLoad();
        testCancellationAndInvalidData();
        std::cout << "PASS membrane cut-back equilibrium, sensitivity and cancellation\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "FAIL " << ex.what() << '\n';
        return 1;
    }
}
