#include "analysis/FormFindingService.h"
#include "analysis/FormFindingModelBuilder.h"
#include "model/DesignBaselineService.h"
#include "model/FormFindingResultApplier.h"

#include <QCoreApplication>
#include <QTextStream>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::model;
using gt::math::Vector;
using gt::math::Vector3;
int checks = 0;
void require(bool condition, const char* message) {
    ++checks;
    if (!condition) throw std::runtime_error(message);
}

GuiModel makeModel(bool orthotropic = false) {
    GuiModel model;
    std::vector<int> ids;
    for (const Vector3 p : std::vector<Vector3>{{0,0,0},{10,0,0},{0,10,0}}) {
        const int owner = model.addSingleNodePrecise("support", p);
        const auto node = model.findGeneralizedNode(owner)->subnodes.front();
        ids.push_back(node.id);
        model.addSupportConstraint("fixed", node.id, {true,true,true}, node.localCoord);
    }
    const int id = model.addMembraneElement("membrane", ids, 0, 1e6, 1000, .3, {}, 0, 1e9, .001, 0);
    require(id > 0, "create membrane");
    if (orthotropic) require(model.updateMembraneMaterialModel(id, "orthotropic", 1e9, 8e8, 3e8, .2, .37),
                             "set orthotropic material");
    return model;
}

FormFindingOptions optionsWithoutWeight() {
    FormFindingOptions options;
    options.autoResidualTolerance = false;
    options.residualTolerance = 1e-7;
    options.maxIterations = 400;
    options.considerSelfWeight = false;
    options.considerLoads = false;
    return options;
}

CasadiEquilibriumSystem systemFor(const GuiModel& model, const FormFindingOptions& options) {
    return CasadiEquilibriumSystemBuilder::build(FormFindingModelBuilder::build(model, options));
}

bool updateSingle(GuiModel& model, const Element& value) {
    return model.updateMembraneElement(value.id, value.analysisType, value.stiffness, value.forceValue,
        value.poissonRatio, value.referenceMetric, value.rhoOverE, value.elasticModulus, value.thickness, value.density);
}

void sameGuess(const GuiModel& model, const SolutionGuess& expected) {
    const auto& actual = model.solutionGuess();
    require(actual.values == expected.values && actual.dofNumber == expected.dofNumber
            && actual.constraintNumber == expected.constraintNumber && actual.unknownNumber == expected.unknownNumber
            && actual.source == expected.source, "density-only/no-op edit must preserve the complete initial state");
}

void seedGuess(GuiModel& model) {
    const auto system = systemFor(model, optionsWithoutWeight());
    model.setSolutionGuess(std::vector<double>(system.initialGuess.data(), system.initialGuess.data() + system.initialGuess.size()),
        system.dofNumber, system.constraintNumber, system.unknownNumber, "density-regression");
    require(!model.solutionGuess().values.empty(), "seed valid initial state");
}

void testDensityAfterEquilibrium(bool type1, bool orthotropic, bool batch, QTextStream& out) {
    auto model = makeModel(orthotropic);
    const auto options = optionsWithoutWeight();
    const auto solved = FormFindingService::run(model, options);
    require(solved.exitFlag > 0, "solve fixed membrane");
    QString error;
    require(FormFindingResultApplier::apply(model, solved, &error), "apply equilibrium result");
    if (type1) require(DesignBaselineService::applyType1Baseline(model, nullptr, &error), "establish type1 baseline");
    const auto before = systemFor(model, options);
    auto guess = before.initialGuess;
    guess.tail(before.constraintNumber) = solved.solution.tail(solved.constraintNumber);
    model.setSolutionGuess(std::vector<double>(guess.data(), guess.data() + guess.size()),
        before.dofNumber, before.constraintNumber, before.unknownNumber, "density-regression");
    const auto savedGuess = model.solutionGuess();
    const Vector oldResidual = before.residualFunction(guess);
    const auto old = model.elements().front();
    auto changed = old;
    changed.density = 1000;
    changed.rhoOverE = changed.density / changed.elasticModulus;
    if (batch) {
        int failed = -1;
        require(model.updateMembraneElementsBatch({changed}, &failed) == 1 && failed == 0, "batch density edit");
    } else {
        require(updateSingle(model, changed), "single density edit");
        require(model.updateMembraneMaterialModel(old.id, old.membraneMaterialModel, old.membraneE1,
            old.membraneE2, old.membraneG12, old.membraneNu12, old.membraneMaterialAngle), "unchanged material update");
    }
    sameGuess(model, savedGuess);
    const auto now = model.elements().front();
    require(now.referenceMetric == old.referenceMetric && now.stiffness == old.stiffness
        && now.forceValue == old.forceValue && now.elasticModulus == old.elasticModulus
        && now.thickness == old.thickness && now.analysisType == old.analysisType
        && now.poissonRatio == old.poissonRatio && now.membraneMaterialModel == old.membraneMaterialModel
        && now.membraneE1 == old.membraneE1 && now.membraneE2 == old.membraneE2
        && now.membraneG12 == old.membraneG12 && now.membraneNu12 == old.membraneNu12
        && now.membraneMaterialAngle == old.membraneMaterialAngle, "density edit preserves all mechanical parameters");
    const auto after = systemFor(model, options);
    require((after.residualFunction(guess) - oldResidual).norm() < 1e-10, "no-load equations unchanged by density");
    const auto warm = FormFindingService::run(model, options);
    require(warm.initialGuessSource == "stored_solution_guess", "solver actually reuses saved state");
    require(!warm.output.history.empty() && std::abs(warm.output.history.front().residualNorm - residualRmsNorm(oldResidual)) < 1e-9,
        "no-load initial residual is unchanged");

    auto gravity = options;
    gravity.considerLoads = true;
    for (const auto& group : model.loadGroups()) if (group.autoGenerated) gravity.activeLoadGroupIds.push_back(group.id);
    require(!gravity.activeLoadGroupIds.empty(), "automatic weight load group exists");
    double weight = 0;
    for (const auto& load : model.loads()) weight += load.preciseForce.z();
    const double expectedWeight = -1000 * old.thickness * .5
        * std::sqrt(old.referenceMetric[0] * old.referenceMetric[2] - old.referenceMetric[1] * old.referenceMetric[1]) * 9.81;
    require(std::abs(weight - expectedWeight) < std::abs(expectedWeight) * 1e-6, "weight loads regenerate for new density");
    const auto weightedSystem = systemFor(model, gravity);
    const double weightedResidual = residualRmsNorm(weightedSystem.residualFunction(guess));
    require(weightedResidual > 10, "selected weight changes the residual despite retaining the guess");
    const auto weightedRun = FormFindingService::run(model, gravity);
    require(weightedRun.exitFlag > 0, "re-equilibrate changed weight");
    require(!weightedRun.output.history.empty() && std::abs(weightedRun.output.history.front().residualNorm - weightedResidual) < 1e-9,
        "solver evaluates changed loads rather than treating saved state as converged");
    auto directWeightOptions = options;
    directWeightOptions.considerSelfWeight = true;
    require(residualRmsNorm(systemFor(model, directWeightOptions).residualFunction(guess)) > 10,
        "explicit self-weight option also evaluates the new density");

    auto zeroDensity = now;
    zeroDensity.density = 0;
    zeroDensity.rhoOverE = 0;
    require(batch ? model.updateMembraneElementsBatch({zeroDensity}) == 1 : updateSingle(model, zeroDensity),
        "remove density and corresponding rho/E");
    sameGuess(model, savedGuess);
    require(model.loads().empty(), "zero density removes generated weight loads");
    require((systemFor(model, gravity).residualFunction(guess) - oldResidual).norm() < 1e-10,
        "removing weight restores the original equilibrium equations");
    out << "type=" << (type1 ? 1 : 0) << " orthotropic=" << orthotropic << " batch=" << batch
        << " noWeightInitial=" << warm.output.history.front().residualNorm
        << " weightInitial=" << weightedRun.output.history.front().residualNorm << Qt::endl;
}

void testMutationSafety() {
    auto source = makeModel(true);
    seedGuess(source);
    const auto expected = source.solutionGuess();
    auto old = source.elements().front();
    for (bool batch : {false, true}) {
        auto model = source;
        require(batch ? model.updateMembraneElementsBatch({old}) == 1 : updateSingle(model, old), "no-op update");
        sameGuess(model, expected);
    }
    {
        auto model = source;
        require(model.updateMembraneMaterialModel(old.id, " ORTHOTROPIC ", old.membraneE1,
            old.membraneE2, old.membraneG12, old.membraneNu12, old.membraneMaterialAngle), "normalized material no-op");
        sameGuess(model, expected);
    }
    const std::vector<std::function<void(Element&)>> edits = {
        [](Element& e) { e.analysisType = 1; }, [](Element& e) { e.elasticModulus *= 1.1; },
        [](Element& e) { e.thickness *= 1.1; }, [](Element& e) { e.forceValue += 1; },
        [](Element& e) { e.poissonRatio += .01; }, [](Element& e) { e.referenceMetric[0] *= 1.1; },
        [](Element& e) { e.membraneMaterialModel = "isotropic"; }, [](Element& e) { e.membraneE1 *= 1.1; },
        [](Element& e) { e.membraneE2 *= 1.1; }, [](Element& e) { e.membraneG12 *= 1.1; },
        [](Element& e) { e.membraneNu12 += .01; }, [](Element& e) { e.membraneMaterialAngle += .01; }
    };
    for (std::size_t index = 0; index < edits.size(); ++index) {
        auto model = source;
        auto changed = old;
        edits[index](changed);
        require(model.updateMembraneElementsBatch({changed}) == 1, "structural batch edit");
        require(model.solutionGuess().values.empty(), "structural changes must discard stale initial state");
        if (index < 6) {
            model = source;
            require(updateSingle(model, changed), "structural single edit");
            require(model.solutionGuess().values.empty(), "structural single edit clears initial state");
        } else {
            model = source;
            require(model.updateMembraneMaterialModel(changed.id, changed.membraneMaterialModel, changed.membraneE1,
                changed.membraneE2, changed.membraneG12, changed.membraneNu12, changed.membraneMaterialAngle), "structural material edit");
            require(model.solutionGuess().values.empty(), "material changes clear initial state");
        }
    }
    auto density = old;
    density.density = 800;
    density.rhoOverE = density.density / density.elasticModulus;
    auto missing = density;
    missing.id = 999999;
    {
        auto model = source;
        int failed = 0;
        require(model.updateMembraneElementsBatch({missing, density, missing}, &failed) == 1 && failed == 2, "partial density batch errors");
        sameGuess(model, expected);
        auto structural = density;
        structural.thickness *= 2;
        require(model.updateMembraneElementsBatch({missing, structural, density}, &failed) == 2 && failed == 1, "mixed batch errors");
        require(model.solutionGuess().values.empty(), "density-only tail cannot restore state invalidated earlier in batch");
    }
    for (bool clearBefore : {false, true}) {
        auto model = source;
        {
            GuiModel::BulkMutationGuard outer(model);
            if (clearBefore) model.clearSolutionGuess();
            { GuiModel::BulkMutationGuard inner(model);
              require(updateSingle(model, density), "bulk density edit");
              require(model.updateMembraneElementsBatch({density}) == 1, "bulk density batch"); }
        }
        if (clearBefore) require(model.solutionGuess().values.empty(), "density edit must respect pending bulk invalidation");
        else { sameGuess(model, expected); require(!model.loads().empty(), "bulk density updates regenerate weight on exit"); }
    }
    {
        auto model = makeModel();
        seedGuess(model);
        const auto saved = model.solutionGuess();
        auto e = model.elements().front();
        e.stiffness = -123; // Recomputed from unchanged E and h during normalization.
        e.membraneE1 = -5; // Ignored for isotropic membranes.
        require(model.updateMembraneElementsBatch({e}) == 1, "normalization-only update");
        sameGuess(model, saved);
    }
    {
        auto model = source;
        int failed = 0;
        require(model.updateMembraneElementsBatch({missing}, &failed) == 0 && failed == 1, "all failed batch");
        sameGuess(model, expected);
    }
}

void testWeightLookupCache() {
    for (bool batch : {false, true}) for (bool bulk : {false, true}) {
        auto model = makeModel();
        const auto original = model.elements().front();
        const int manualGroup = model.addLoadGroup("manual");
        const int manualId = model.addPointLoad("manual force", original.subnodeIds.front(), manualGroup, {1,2,3});
        require(manualId > 0, "create manual load for lookup regression");
        seedGuess(model);
        const auto saved = model.solutionGuess();
        require(model.findLoad(manualId) && model.findElement(original.id), "warm element and load caches");
        auto update = [&](double density) {
            auto changed = original;
            changed.density = density;
            changed.rhoOverE = density / changed.elasticModulus;
            auto apply = [&] {
                require(batch ? model.updateMembraneElementsBatch({changed}) == 1 : updateSingle(model, changed),
                    "density edit for load lookup regression");
            };
            if (bulk) { GuiModel::BulkMutationGuard guard(model); apply(); }
            else apply();
            sameGuess(model, saved);
        };
        update(800);
        std::vector<int> weightIds;
        for (const auto& load : model.loads()) {
            const auto* found = model.findLoad(load.id);
            require(found && found->id == load.id && found->force == load.force,
                "new and manual load IDs remain queryable after density creates weight");
            if (load.id != manualId) weightIds.push_back(load.id);
        }
        require(!weightIds.empty(), "positive density generates weight loads");
        const int trailingManualId = model.addPointLoad("trailing manual force", original.subnodeIds.back(), manualGroup, {4,5,6});
        // This ordinary load edit legitimately clears the guess; restore a valid
        // one before testing the subsequent density-only edit independently.
        model.setSolutionGuess(saved);
        require(model.findLoad(trailingManualId) && model.findLoad(weightIds.front()), "warm cache with weight before a manual load");
        update(0);
        require(model.loads().size() == 2 && model.findLoad(manualId) && model.findLoad(manualId)->force == QVector3D(1,2,3),
            "manual load remains queryable after density removes weight");
        require(model.findLoad(trailingManualId) && model.findLoad(trailingManualId)->force == QVector3D(4,5,6),
            "shifted manual load remains queryable after removing preceding weight loads");
        for (int id : weightIds) require(model.findLoad(id) == nullptr, "removed weight IDs must not return stale loads");
    }
}
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QTextStream out(stdout);
    try {
        testWeightLookupCache();
        for (bool type1 : {false, true}) for (bool orthotropic : {false, true}) for (bool batch : {false, true})
            testDensityAfterEquilibrium(type1, orthotropic, batch, out);
        testMutationSafety();
        out << "PASS " << checks << " density initial-state checks" << Qt::endl;
        return 0;
    } catch (const std::exception& error) {
        out << "FAIL after " << checks << " checks: " << error.what() << Qt::endl;
        return 1;
    }
}
