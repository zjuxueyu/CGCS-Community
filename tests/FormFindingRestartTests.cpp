// Standalone regression: link against the native application objects except main.cpp.
#include "analysis/FormFindingService.h"
#include "io/ProjectFileService.h"
#include "model/DesignBaselineService.h"
#include "model/FormFindingResultApplier.h"

#include <QCoreApplication>
#include <QTemporaryDir>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
using gt::model::GuiModel;
using gt::analysis::FormFindingOptions;
using gt::analysis::FormFindingResult;
using gt::analysis::FormFindingService;

void require(bool condition, const QString& message) {
    if (!condition) throw std::runtime_error(message.toStdString());
}

void checkRestart(QTextStream& out, const QString& label, const GuiModel& model,
                  FormFindingOptions options, const FormFindingResult& original) {
    double firstResidual = -1.0;
    options.iterationCallback = [&](const gt::analysis::FormFindingIteration& iteration) {
        if (firstResidual < 0.0) firstResidual = iteration.residualNorm;
        return false;
    };
    const auto restarted = FormFindingService::run(model, options);
    out << label << " source=" << restarted.initialGuessSource
        << " first=" << firstResidual << " iterations=" << restarted.output.iterations << Qt::endl;
    require(restarted.initialGuessSource == "stored_solution_guess", label + ": discarded saved state");
    require(restarted.exitFlag > 0 && restarted.output.iterations == 0, label + ": repeated equilibrium iterations");
    require(firstResidual >= 0.0 && firstResidual <= options.residualTolerance, label + ": large initial residual");
    require((restarted.solution - original.solution).norm() < 1e-10, label + ": changed rotations or reactions");
    for (const auto& [id, coord] : restarted.solvedSubnodeCoords) {
        const auto* node = model.findSubnode(id);
        require(node && (coord - node->preciseLocalCoord).norm() < 1e-10, label + ": moved node");
    }
}

FormFindingResult initialStateOnly(const GuiModel& model, FormFindingOptions options) {
    options.iterationCallback = [](const gt::analysis::FormFindingIteration&) { return true; };
    return FormFindingService::run(model, options);
}
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QTextStream out(stdout); out.setRealNumberPrecision(15);
    try {
        GuiModel model;
        const int rootOwner = model.addSingleNodePrecise("root", gt::math::Vector3(0, 0, 0));
        const int tipOwner = model.addSingleNodePrecise("tip", gt::math::Vector3(2, 0, 0));
        const int root = model.findGeneralizedNode(rootOwner)->subnodes.front().id;
        const int tip = model.findGeneralizedNode(tipOwner)->subnodes.front().id;
        require(model.addBeamElement("cantilever", root, tip, 2e8, .01, 1e-5, 1e-5, 2e-5, 1000, .3) > 0, "beam creation");
        require(model.addSupportConstraint("fixed", root, {true, true, true}, QVector3D(),
                                           {true, true, true}, QVector3D()) > 0, "support creation");
        const int group = model.addLoadGroup("tip force");
        require(model.addPointLoad("tip force", tip, group, QVector3D(0, 10, -30)) > 0, "load creation");
        FormFindingOptions options;
        options.solverAlgorithm = "improved_lm";
        options.maxIterations = 500;
        options.autoResidualTolerance = false;
        options.residualTolerance = 1e-7;
        options.considerLoads = true;
        options.activeLoadGroupIds = {group};
        options.considerSelfWeight = false;
        options.estimateInitialLagrangeMultipliers = false;
        const auto original = FormFindingService::run(model, options);
        require(original.exitFlag > 0, "cantilever did not converge");
        double maxRotation = 0.0;
        for (const auto& body : original.tables.bodyRecords) if (body.solverType == 6)
            maxRotation = std::max(maxRotation, original.solution.segment(body.baseIndex + 3, 3).norm());
        require(maxRotation > 1e-3, "test must exercise finite beam rotation");
        require(original.solution.tail(original.constraintNumber).norm() > 1.0, "test must exercise reactions");
        QString error;
        require(gt::model::FormFindingResultApplier::apply(model, original, &error), "apply: " + error);
        require(gt::model::DesignBaselineService::applyType1Baseline(model, nullptr, &error), "baseline: " + error);
        // All nodes in this test are single nodes: absolute translations retain
        // their solver coordinates after writeback; no rigid-body reparameterization.
        model.setSolutionGuess(std::vector<double>(original.solution.data(), original.solution.data() + original.solution.size()),
                               original.dofNumber, original.constraintNumber, original.unknownNumber, "formfinding");
        checkRestart(out, "applied design", model, options, original);

        QTemporaryDir directory;
        require(directory.isValid(), "temporary directory");
        gt::io::ProjectWorkspace workspace;
        workspace.modellingModel = model;
        const QString filename = directory.filePath("restart.cgcs");
        require(gt::io::ProjectFileService::saveProjectWorkspace(filename, workspace, &error), "save: " + error);
        gt::io::ProjectWorkspace reopened;
        require(gt::io::ProjectFileService::loadProjectWorkspace(filename, reopened, &error), "reload: " + error);
        checkRestart(out, "saved and reopened", reopened.modellingModel, options, original);

        auto changed = model;
        const auto* tipNode = model.findSubnode(tip);
        const gt::math::Vector3 moved = tipNode->preciseLocalCoord + gt::math::Vector3(.05, 0, 0);
        require(changed.updateSubnode(tip, tipNode->name, moved, true), "edit node");
        require(changed.solutionGuess().values.empty(), "geometry edit retained cache");
        require(initialStateOnly(changed, options).initialGuessSource == "geometry_default", "geometry edit reused state");
        // Even an explicitly restored stale cache must not revert a geometry edit.
        changed.setSolutionGuess(model.solutionGuess());
        const auto stale = initialStateOnly(changed, options);
        require(stale.initialGuessSource == "geometry_q_plus_stored_lambda", "stale coordinates were accepted");
        require((stale.solvedSubnodeCoords.at(tip) - moved).norm() < 1e-10, "stale cache overwrote edited coordinates");
        out << "PASS geometry edits invalidate/reject old coordinates" << Qt::endl;

        changed = model;
        auto mismatched = model.solutionGuess();
        --mismatched.dofNumber;
        changed.setSolutionGuess(mismatched);
        require(initialStateOnly(changed, options).initialGuessSource == "geometry_default", "mismatched DOF layout accepted");
        out << "PASS incompatible DOF layout rejected" << Qt::endl;

        // Changing the selected load case may reuse a starting point, but must
        // evaluate the new equations and solve instead of declaring old convergence.
        auto unloaded = options;
        unloaded.considerLoads = false;
        unloaded.activeLoadGroupIds.clear();
        double unloadedInitial = -1.0;
        unloaded.iterationCallback = [&](const gt::analysis::FormFindingIteration& iteration) {
            if (unloadedInitial < 0.0) unloadedInitial = iteration.residualNorm;
            return false;
        };
        const auto newCase = FormFindingService::run(model, unloaded);
        require(unloadedInitial > 1.0 && newCase.output.iterations > 0, "new load case reused old convergence");
        require(newCase.exitFlag > 0, "unloaded solve failed");
        require((newCase.solvedSubnodeCoords.at(tip) - gt::math::Vector3(2, 0, 0)).norm() < 1e-6, "unloaded beam did not recover");
        out << "PASS changed load case recomputes equilibrium; first=" << unloadedInitial << Qt::endl;

        changed = model;
        changed.clearSolutionGuess();
        const auto fresh = initialStateOnly(changed, options);
        require(fresh.initialGuessSource == "geometry_default", "missing cache fallback failed");
        out << "PASS missing-cache fallback; all restart checks passed" << Qt::endl;
        return 0;
    } catch (const std::exception& ex) {
        out << "FAIL " << ex.what() << Qt::endl;
        return 1;
    }
}
