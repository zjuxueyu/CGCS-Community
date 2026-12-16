// Standalone regression for the structural (shape + prestress) optimizer: link against the
// native application objects except main.cpp, e.g.
//   python tests/run_native_section_design_tests.py --source tests/OptimizationServicesTests.cpp
//       --work-dir build/optimization-services-tests
#include "analysis/FormFindingService.h"
#include "analysis/OptimizationObjectiveUtils.h"
#include "analysis/SensitivityAnalysisService.h"
#include "analysis/StructuralOptimizationService.h"
#include "model/FormFindingResultApplier.h"

#include <QCoreApplication>
#include <QJsonObject>
#include <QSet>
#include <QTextStream>

#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace {
using Service = gt::analysis::StructuralOptimizationService;
using gt::math::Vector3;
using gt::model::GuiModel;

constexpr double kElasticModulus = 2.0e11;
constexpr double kArea = 1.0e-4;

void require(bool condition, const QString& message) {
    if (!condition) {
        throw std::runtime_error(message.toStdString());
    }
}

void requireNear(double actual, double expected, double tolerance, const QString& message) {
    require(std::abs(actual - expected) <= tolerance,
            QStringLiteral("%1: %2 vs %3").arg(message).arg(actual, 0, 'g', 15).arg(expected, 0, 'g', 15));
}

int addNode(GuiModel& model, const Vector3& coordinate, bool support) {
    const int owner = model.addSingleNodePrecise("node", coordinate);
    const gt::model::Subnode subnode = model.findGeneralizedNode(owner)->subnodes.front();
    if (support) {
        require(model.addSupportConstraint("support", subnode.id, {true, true, true}, subnode.localCoord) > 0,
                "support creation");
    }
    return subnode.id;
}

int addLine(GuiModel& model, int a, int b, const QString& role, double initialStrain) {
    const double length = model.sequenceLengthPrecise({a, b});
    const int id = model.addElement(role, a, b, 1, role, kElasticModulus * kArea,
                                    gt::model::restLengthFromInitialStrain(length, initialStrain));
    require(id > 0 && model.updateElementMaterial(id, kElasticModulus, kArea, 0.0), "line creation");
    return id;
}

double initialStrain(const GuiModel& model, int elementId) {
    const gt::model::Element* element = model.findElement(elementId);
    require(element != nullptr, "element lookup");
    return gt::model::initialStrainFromRestLength(model.sequenceLengthPrecise(element->subnodeIds),
                                                  element->restLength);
}

double prestress(const GuiModel& model, int elementId) {
    return model.findElement(elementId)->stiffness * initialStrain(model, elementId);
}

gt::analysis::FormFindingOptions solverOptions(bool loads) {
    gt::analysis::FormFindingOptions options;
    options.solverAlgorithm = "improved_lm";
    options.maxIterations = 500;
    options.autoResidualTolerance = false;
    options.residualTolerance = 1.0e-7;
    options.considerLoads = loads;
    options.considerSelfWeight = false;
    options.estimateInitialLagrangeMultipliers = false;
    return options;
}

// Free node at the origin held by a horizontal cable cross (x and y arms of
// length 2), optionally with a vertical cable pair of length 1.
struct CableNode {
    GuiModel model;
    int center = 0;
    std::vector<int> xCables;
    std::vector<int> yCables;
    std::vector<int> verticalCables;
};

CableNode cableNode(double xStrain, double yStrain, bool verticalPair, double verticalStrain) {
    CableNode fixture;
    GuiModel& model = fixture.model;
    fixture.center = addNode(model, Vector3::Zero(), false);
    for (double sign : {1.0, -1.0}) {
        fixture.xCables.push_back(addLine(model, fixture.center, addNode(model, Vector3(2.0 * sign, 0, 0), true),
                                          "Cable", xStrain));
        fixture.yCables.push_back(addLine(model, fixture.center, addNode(model, Vector3(0, 2.0 * sign, 0), true),
                                          "Cable", yStrain));
        if (verticalPair) {
            fixture.verticalCables.push_back(
                addLine(model, fixture.center, addNode(model, Vector3(0, 0, sign), true), "Cable", verticalStrain));
        }
    }
    return fixture;
}

int addLoadCaseGroup(GuiModel& model, const QString& name, int subnodeId, const QVector3D& force) {
    const int group = model.addLoadGroup(name);
    require(group > 0 && model.addPointLoad(name, subnodeId, group, force) > 0, "load creation");
    return group;
}

std::vector<int> concat(std::initializer_list<std::vector<int>> parts) {
    std::vector<int> ids;
    for (const std::vector<int>& part : parts) {
        ids.insert(ids.end(), part.begin(), part.end());
    }
    return ids;
}

const Service::Iteration& start(const Service::Result& result) {
    require(!result.iterations.empty() && result.iterations.front().index == 0, "starting state reported");
    return result.iterations.front();
}

// The reported best state must be the lowest score that was evaluated.
void requireBestIsMinimum(const Service::Result& result, const QString& label) {
    bool found = false;
    for (const Service::Iteration& iteration : result.iterations) {
        if (std::isfinite(iteration.score)) {
            require(iteration.score >= result.bestScore, label + ": a lower-scoring state was not reported as best");
            found = found || iteration.score == result.bestScore;
        }
    }
    require(found, label + ": bestScore is not an evaluated state's score");
}

std::vector<Service::PrestressGroup> elementGroups(const std::vector<int>& ids) {
    std::vector<Service::PrestressGroup> groups;
    for (int id : ids) {
        groups.push_back({QStringLiteral("e%1").arg(id), {id}});
    }
    return groups;
}

Service::Options prestressOptions(std::vector<Service::PrestressGroup> groups) {
    Service::Options options;
    options.prestressGroups = std::move(groups);
    options.displacementNorm = {1.0, 0.0, false};
    options.maxIterations = 8;
    options.formFindingOptions = solverOptions(false);
    options.staticOptions = solverOptions(true);
    return options;
}

double prestressValue(const Service::Result& result, int index) {
    int seen = 0;
    for (const Service::VariableValue& variable : result.variables) {
        if (variable.prestress && seen++ == index) {
            return variable.value;
        }
    }
    throw std::runtime_error("prestress variable missing");
}

// Member-force sensitivities on a model held by Lagrange-multiplier supports
// must match finite differences on both solve paths (the supports used to be
// dropped by a truncated SVD after a spurious sparse-LU failure).
void sensitivityMatchesFiniteDifference(QTextStream& out) {
    CableNode fixture = cableNode(3.0e-4, 3.0e-4, true, 5.0e-5);
    const int down = addLoadCaseGroup(fixture.model, "down", fixture.center, QVector3D(0, 0, -4000));
    GuiModel& model = fixture.model;
    const auto form = gt::analysis::FormFindingService::run(model, solverOptions(false));
    QString error;
    require(form.exitFlag > 0 && gt::model::FormFindingResultApplier::apply(model, form, &error), "fd: form finding");
    gt::analysis::FormFindingOptions staticOptions = solverOptions(true);
    staticOptions.activeLoadGroupIds = {down};
    staticOptions.residualTolerance = 1.0e-9;
    staticOptions.initialGuess = form.solution;
    const auto base = gt::analysis::FormFindingService::run(model, staticOptions);
    require(base.exitFlag > 0, "fd: static solve");

    const std::vector<int> cables = concat({fixture.xCables, fixture.yCables, fixture.verticalCables});
    std::vector<gt::analysis::SensitivityParameter> parameters;
    std::vector<gt::analysis::SensitivityResponse> responses;
    for (int id : cables) {
        parameters.push_back({"lineInitialStrain", id, QString(), std::numeric_limits<double>::quiet_NaN()});
        responses.push_back({"internalForce", id, QString()});
    }
    const gt::analysis::optimization::MemberForces baseForces(base);
    constexpr double step = 1.0e-6;
    gt::math::Matrix finiteDifference(static_cast<int>(cables.size()), static_cast<int>(cables.size()));
    for (int col = 0; col < static_cast<int>(cables.size()); ++col) {
        GuiModel perturbed = model;
        gt::model::LineElementBatchUpdate update;
        update.overwriteInitialStrain = true;
        update.initialStrain = initialStrain(model, cables[static_cast<std::size_t>(col)]) + step;
        require(perturbed.updateLineElementsBatch({cables[static_cast<std::size_t>(col)]}, update) == 1, "fd: perturb");
        gt::analysis::FormFindingOptions options = staticOptions;
        options.initialGuess = base.solution;
        const auto solved = gt::analysis::FormFindingService::run(perturbed, options);
        require(solved.exitFlag > 0, "fd: perturbed static solve");
        const gt::analysis::optimization::MemberForces forces(solved);
        for (int row = 0; row < static_cast<int>(cables.size()); ++row) {
            const int id = cables[static_cast<std::size_t>(row)];
            finiteDifference(row, col) = (forces.line(id) - baseForces.line(id)) / step;
        }
    }
    for (bool sparse : {true, false}) {
        gt::analysis::SensitivityOptions options;
        options.useSparseSolve = sparse;
        const auto sensitivity = gt::analysis::SensitivityAnalysisService::analyze(base, parameters, responses, options);
        require(sensitivity.success, "fd: sensitivity analysis");
        const double error = (sensitivity.responseSensitivity - finiteDifference).cwiseAbs().maxCoeff()
                             / finiteDifference.cwiseAbs().maxCoeff();
        out << "sensitivity " << (sparse ? "sparse" : "dense") << " method=" << sensitivity.linearSolveMethod
            << " relative error=" << error << Qt::endl;
        require(error < 1.0e-3, "fd: force sensitivity disagrees with finite differences");
    }
    out << "PASS force sensitivities match finite differences" << Qt::endl;
}

void prestressGroupsWithDisplacementLimit(QTextStream& out) {
    CableNode fixture = cableNode(2.0e-4, 3.0e-4, false, 0.0);
    const int down = addLoadCaseGroup(fixture.model, "down", fixture.center, QVector3D(0, 0, -200));

    Service::Options options =
        prestressOptions({{QStringLiteral("x"), fixture.xCables}, {QStringLiteral("y"), fixture.yCables}});
    options.loadCases = {{QStringLiteral("down"), {{down, 1.0}}}};
    GuiModel optimized;
    const auto result = Service::run(fixture.model, options, &optimized);
    out << "prestress groups: " << result.message << " iterations=" << result.iterationCount
        << " initial=" << start(result).score << " final=" << result.bestScore << Qt::endl;
    require(result.ok && result.iterationCount > 0, "prestress groups: optimization did not advance");
    requireNear(start(result).score, 1.0, 1.0e-12, "prestress groups: single weight-1 objective starts at 1");
    requireBestIsMinimum(result, "prestress groups");
    require(result.objectives.displacementNorm < 0.9 * start(result).objectives.displacementNorm,
            "prestress groups: deformation did not drop");
    for (const std::vector<int>& group : {fixture.xCables, fixture.yCables}) {
        require(initialStrain(optimized, group.front()) > initialStrain(fixture.model, group.front()),
                "prestress groups: prestress did not increase");
        requireNear(prestress(optimized, group.back()), prestress(optimized, group.front()), 1.0e-9 * kElasticModulus * kArea,
                    "prestress groups: one group must share one prestress");
    }

    // A limit alone is a constraint: the run moves the violated start inside it,
    // paying only the small change penalty for leaving the start.
    const double startDisplacement = start(result).objectives.maxDisplacement;
    const double limit = 0.5 * (startDisplacement + result.objectives.maxDisplacement);
    Service::Options limited = options;
    limited.displacementNorm = {};
    limited.maxDisplacement = {0.0, limit, true};
    const auto constrained = Service::run(fixture.model, limited, nullptr);
    out << "prestress limit: " << constrained.message << " start=" << startDisplacement << " limit=" << limit
        << " final=" << constrained.objectives.maxDisplacement << " score=" << constrained.bestScore << Qt::endl;
    require(!start(constrained).feasible && start(constrained).score > 0.0,
            "prestress limit: the start must violate the limit");
    require(constrained.ok && constrained.feasible && constrained.objectives.maxDisplacement <= limit
                && constrained.bestScore < 1.0e-3,
            "prestress limit: displacement limit not reached");
    out << "PASS prestress groups, displacement limit and best candidate" << Qt::endl;
}

// The force-spread term's model gradient is the gradient of the coefficient
// of variation for forces of either sign.
void forceSpreadGradient(QTextStream& out) {
    namespace opt = gt::analysis::optimization;
    const std::vector<std::pair<int, double>> forces = {{1, 3.0e4}, {2, -1.2e4}, {3, 2.1e4}, {4, 0.9e4}};
    gt::math::Matrix gradients(4, 2);
    gradients << 1.0e5, -3.0e4, 2.0e4, 5.0e4, -4.0e4, 1.0e4, 7.0e4, 2.0e4;
    opt::GaussNewtonModel model(2);
    opt::addForceSpreadTerm(&model, forces, gradients, 1.0);
    constexpr double step = 1.0e-7;
    for (int col = 0; col < 2; ++col) {
        std::vector<std::pair<int, double>> plus = forces;
        std::vector<std::pair<int, double>> minus = forces;
        for (int row = 0; row < 4; ++row) {
            plus[static_cast<std::size_t>(row)].second += step * gradients(row, col);
            minus[static_cast<std::size_t>(row)].second -= step * gradients(row, col);
        }
        const double finiteDifference = (opt::forceSpread(plus) - opt::forceSpread(minus)) / (2.0 * step);
        requireNear(model.gradient(col), finiteDifference, 1.0e-6 * std::abs(finiteDifference),
                    "force spread: model gradient");
    }
    requireNear(opt::forceSpread({{1, 1.0}, {2, -3.0}}), 0.5, 1.0e-15, "force spread: coefficient of |F|");
    out << "PASS force spread value and gradient" << Qt::endl;
}

// Form-finding force sensitivities to lineInitialStrain refer to the strain in
// the input (baseline) geometry, which is how the prestress optimizer maps its
// group variables. The centre starts 0.3 m out of plane and settles in the
// plane, so a strain referred to the equilibrium length would be 1% off.
void formForceSensitivityMatchesBaselineStrain(QTextStream& out) {
    GuiModel model;
    const int center = addNode(model, Vector3(0, 0, 0.3), false);
    std::vector<int> cables;
    for (const Vector3& end : {Vector3(2, 0, 0), Vector3(-2, 0, 0), Vector3(0, 2, 0), Vector3(0, -2, 0)}) {
        cables.push_back(addLine(model, center, addNode(model, end, true), "Cable", end(0) != 0.0 ? 0.02 : 0.025));
    }
    gt::analysis::FormFindingOptions options = solverOptions(false);
    options.residualTolerance = 1.0e-9;
    const auto base = gt::analysis::FormFindingService::run(model, options);
    require(base.exitFlag > 0, "form fd: form finding");
    double centerHeight = 1.0;
    for (const auto& [subnodeId, coord] : base.solvedSubnodeCoords) {
        if (subnodeId == center) {
            centerHeight = coord(2);
        }
    }
    require(std::abs(centerHeight) < 1.0e-6, "form fd: the centre must settle in the plane");

    std::vector<gt::analysis::SensitivityParameter> parameters;
    std::vector<gt::analysis::SensitivityResponse> responses;
    for (int id : cables) {
        parameters.push_back({"lineInitialStrain", id, QString(), std::numeric_limits<double>::quiet_NaN()});
        responses.push_back({"internalForce", id, QString()});
    }
    const auto sensitivity = gt::analysis::SensitivityAnalysisService::analyze(base, parameters, responses, {});
    require(sensitivity.success, "form fd: sensitivity analysis");
    const gt::analysis::optimization::MemberForces baseForces(base);
    constexpr double step = 1.0e-6;
    double worst = 0.0;
    for (int col = 0; col < static_cast<int>(cables.size()); ++col) {
        GuiModel perturbed = model;
        gt::model::LineElementBatchUpdate update;
        update.overwriteInitialStrain = true;
        update.initialStrain = initialStrain(model, cables[static_cast<std::size_t>(col)]) + step;
        require(perturbed.updateLineElementsBatch({cables[static_cast<std::size_t>(col)]}, update) == 1, "form fd: perturb");
        gt::analysis::FormFindingOptions perturbedOptions = options;
        perturbedOptions.initialGuess = base.solution;
        const auto solved = gt::analysis::FormFindingService::run(perturbed, perturbedOptions);
        require(solved.exitFlag > 0, "form fd: perturbed form finding");
        const gt::analysis::optimization::MemberForces forces(solved);
        const double scale = sensitivity.responseSensitivity.col(col).cwiseAbs().maxCoeff();
        for (int row = 0; row < static_cast<int>(cables.size()); ++row) {
            const int id = cables[static_cast<std::size_t>(row)];
            const double finiteDifference = (forces.line(id) - baseForces.line(id)) / step;
            worst = std::max(worst, std::abs(sensitivity.responseSensitivity(row, col) - finiteDifference) / scale);
        }
    }
    out << "form fd: relative error=" << worst << Qt::endl;
    require(worst < 1.0e-3, "form fd: form-finding force sensitivity is not per baseline strain");
    out << "PASS form-finding force sensitivities refer to the baseline strain" << Qt::endl;
}

// Uniformity alone needs no load case: three cable groups starting from 4, 6
// and 1 kN reach one common prestress in the no-load form-found state.
void prestressForceUniformity(QTextStream& out) {
    CableNode fixture = cableNode(2.0e-4, 3.0e-4, true, 5.0e-5);
    addLoadCaseGroup(fixture.model, "down", fixture.center, QVector3D(0, 0, -4000));

    Service::Options options = prestressOptions({{QStringLiteral("x"), fixture.xCables},
                                                 {QStringLiteral("y"), fixture.yCables},
                                                 {QStringLiteral("v"), fixture.verticalCables}});
    options.displacementNorm = {};
    options.forceUniformity = {1.0, 0.0, false};
    options.maxIterations = 15;
    QSet<QString> solveNames;
    options.monitorCallback = [&](const Service::MonitorSnapshot& snapshot) {
        solveNames.insert(snapshot.solveName);
    };
    const auto result = Service::run(fixture.model, options, nullptr);
    const double startSpread = start(result).objectives.forceUniformity;
    out << "prestress uniformity: " << result.message << " iterations=" << result.iterationCount
        << " start=" << startSpread << " final=" << result.objectives.forceUniformity << " groups=["
        << prestressValue(result, 0) << ", " << prestressValue(result, 1) << ", " << prestressValue(result, 2) << "]"
        << Qt::endl;
    require(result.ok && startSpread > 0.3, "prestress uniformity: fixture must start uneven");
    require(result.objectives.forceUniformity < 0.01, "prestress uniformity: forces did not even out");
    requireNear(prestressValue(result, 0), prestressValue(result, 2), 0.03 * prestressValue(result, 0),
                "prestress uniformity: groups did not meet");
    for (const QString& name : solveNames) {
        require(!name.contains(QStringLiteral("静力工况")), "prestress uniformity: a load case was solved");
    }
    GuiModel single;
    const int strut =
        addLine(single, addNode(single, Vector3::Zero(), false), addNode(single, Vector3(1, 0, 0), true), "Strut", 1.0e-4);
    Service::Options lonely = options;
    lonely.prestressGroups = elementGroups({strut});
    require(!Service::run(single, lonely, nullptr).ok,
            "prestress uniformity: a model without two cables was accepted");
    out << "PASS prestress force uniformity over every cable" << Qt::endl;
}

// Every member of a group carries the group's prestress (force, not strain),
// starting from the entered value; members with zero initial strain take part.
void prestressGroupsShareOneValue(QTextStream& out) {
    CableNode fixture = cableNode(3.0e-4, 3.0e-4, true, 0.0);
    // Stiffer y cables: equal force means half the strain of the x cables.
    for (int id : fixture.yCables) {
        require(fixture.model.updateElementMaterial(id, kElasticModulus, 2.0 * kArea, 0.0), "stiffer y cables");
        gt::model::LineElementBatchUpdate update;
        update.overwriteInitialStrain = true;
        update.initialStrain = 3.0e-4;
        require(fixture.model.updateLineElementsBatch({id}, update) == 1, "y cable strain");
    }
    const int down = addLoadCaseGroup(fixture.model, "down", fixture.center, QVector3D(0, 0, -4000));

    Service::Options options =
        prestressOptions({{QStringLiteral("vertical"), fixture.verticalCables, 500.0},
                          {QStringLiteral("horizontal"), concat({fixture.xCables, fixture.yCables})}});
    options.loadCases = {{QStringLiteral("down"), {{down, 1.0}}}};
    options.keepCableTension = true;
    std::vector<double> startValues;
    options.monitorCallback = [&](const Service::MonitorSnapshot& snapshot) {
        if (snapshot.phase == QStringLiteral("iteration_evaluated") && snapshot.iteration == 0) {
            for (const auto& variable : snapshot.variables) {
                startValues.push_back(variable.value);
            }
        }
    };
    GuiModel optimized;
    const auto result = Service::run(fixture.model, options, &optimized);
    out << "prestress shared: " << result.message << " start=[" << (startValues.size() > 1 ? startValues[0] : 0.0) << ", "
        << (startValues.size() > 1 ? startValues[1] : 0.0) << "] final=[" << prestressValue(result, 0) << ", "
        << prestressValue(result, 1) << "]" << Qt::endl;
    // x cables start at EA*3e-4 = 6 kN, y cables at 12 kN: the group starts at their mean.
    require(startValues.size() == 2, "shared: starting group values reported");
    requireNear(startValues[0], 500.0, 1.0e-6, "shared: entered starting prestress");
    requireNear(startValues[1], 9000.0, 1.0e-6, "shared: group starts at its mean current prestress");
    require(result.ok && result.feasible, "shared: compression in the vertical group was not removed");
    require(result.variables.size() == 2 && prestressValue(result, 0) > 2000.0,
            "shared: zero-strain vertical group did not gain prestress");
    for (const std::vector<int>& members :
         {fixture.verticalCables, concat({fixture.xCables, fixture.yCables})}) {
        for (int id : members) {
            requireNear(prestress(optimized, id), prestress(optimized, members.front()), 1.0e-6,
                        "shared: group members carry different prestress");
        }
    }
    requireNear(initialStrain(optimized, fixture.yCables.front()), 0.5 * initialStrain(optimized, fixture.xCables.front()),
                1.0e-12, "shared: equal force must give half the strain in the stiffer cables");
    out << "PASS prestress groups share one prestress from the entered start" << Qt::endl;
}

void prestressTensionAndLoadCases(QTextStream& out) {
    CableNode fixture = cableNode(3.0e-4, 3.0e-4, true, 5.0e-5);
    const int down = addLoadCaseGroup(fixture.model, "down", fixture.center, QVector3D(0, 0, -4000));
    const int side = addLoadCaseGroup(fixture.model, "side", fixture.center, QVector3D(500, 0, 0));

    const std::vector<int> cables = concat({fixture.xCables, fixture.yCables, fixture.verticalCables});
    Service::Options options = prestressOptions(elementGroups(cables));
    options.loadCases = {{QStringLiteral("LC-down"), {{down, 1.0}}}, {QStringLiteral("LC-side"), {{side, 1.0}}}};
    options.keepCableTension = true;
    QSet<QString> solveNames;
    int finishedVariables = -1;
    options.monitorCallback = [&](const Service::MonitorSnapshot& snapshot) {
        solveNames.insert(snapshot.solveName);
        if (snapshot.phase == QStringLiteral("finished")) {
            finishedVariables = static_cast<int>(snapshot.variables.size());
        }
    };
    const auto result = Service::run(fixture.model, options, nullptr);
    const Service::Iteration& first = start(result);
    out << "prestress tension: " << result.message << " start score=" << first.score
        << " compressed=" << first.compressedCableCount << " final=" << result.bestScore << Qt::endl;
    try {
        require(!first.feasible && first.compressedCableCount > 0, "prestress tension: fixture must start compressed");
        require(first.score > 10.0, "prestress tension: compression penalty missing from the score");
        require(result.ok && result.feasible, "prestress tension: compression was not removed");
        requireBestIsMinimum(result, "prestress tension");
    } catch (const std::exception&) {
        for (const auto& iteration : result.iterations) {
            out << "  it=" << iteration.index << " alpha=" << iteration.stepScale << " score=" << iteration.score
                << " compressed=" << iteration.compressedCableCount
                << " disp=" << iteration.objectives.displacementNorm << Qt::endl;
        }
        for (const QString& warning : result.warnings) {
            out << "  warning: " << warning << Qt::endl;
        }
        throw;
    }
    bool sawDown = false;
    bool sawSide = false;
    for (const QString& name : solveNames) {
        sawDown = sawDown || name.contains(QStringLiteral("LC-down"));
        sawSide = sawSide || name.contains(QStringLiteral("LC-side"));
    }
    require(sawDown && sawSide, "prestress tension: every load case must be solved");
    require(finishedVariables == static_cast<int>(cables.size()),
            "prestress tension: every one-element group must be its own variable");
    out << "PASS prestress tension constraint, load cases and per-element groups" << Qt::endl;

    Service::Options none = options;
    none.displacementNorm = {};
    none.keepCableTension = false;
    require(!Service::run(fixture.model, none, nullptr).ok, "prestress: no objective must fail");
    Service::Options empty = options;
    empty.prestressGroups.clear();
    require(!Service::run(fixture.model, empty, nullptr).ok, "prestress: no variable must fail");
    out << "PASS prestress rejects a run without objectives" << Qt::endl;
}

// Three struts from supports on the unit circle to an apex at height 0.5.
// Under a vertical apex load the deflection is P(1+h^2)^1.5 / (3 EA h^2),
// minimal at h = sqrt(2); the strut stress falls monotonically with h.
struct Tripod {
    GuiModel model;
    int apex = 0;
    std::vector<int> struts;
    int load = 0;
};

Tripod tripod() {
    Tripod fixture;
    fixture.apex = addNode(fixture.model, Vector3(0, 0, 0.5), false);
    for (int idx = 0; idx < 3; ++idx) {
        const double angle = 2.0 * std::numbers::pi * idx / 3.0;
        const int support = addNode(fixture.model, Vector3(std::cos(angle), std::sin(angle), 0), true);
        fixture.struts.push_back(addLine(fixture.model, fixture.apex, support, "Strut", 0.0));
    }
    fixture.load = addLoadCaseGroup(fixture.model, "apex", fixture.apex, QVector3D(0, 0, -1.0e4));
    return fixture;
}

Service::ShapeVariable heightVariable(const QString& name, int apex, double coefficient, double upperBound) {
    Service::ShapeVariable variable;
    variable.name = name;
    variable.lowerBound = -0.4;
    variable.upperBound = upperBound;
    variable.terms = {{apex, Vector3(0, 0, 1), coefficient}};
    return variable;
}

Service::Options shapeOptions(int loadGroup) {
    Service::Options options;
    options.loadCases = {{QStringLiteral("apex"), {{loadGroup, 1.0}}}};
    options.maxIterations = 15;
    options.formFindingOptions = solverOptions(false);
    options.staticOptions = solverOptions(true);
    return options;
}

Service::Options shapeOptions(const Tripod& fixture) {
    return shapeOptions(fixture.load);
}

double offset(const Service::Result& result, int apex) {
    for (const auto& update : result.nodeUpdates) {
        if (update.subnodeId == apex) {
            return update.coord(2) - 0.5;
        }
    }
    throw std::runtime_error("apex update missing");
}

Service::Options shapeOnly(Service::Options options, std::vector<Service::ShapeVariable> variables) {
    options.shapeVariables = std::move(variables);
    return options;
}

void shapeHeightOptimum(QTextStream& out) {
    Tripod fixture = tripod();
    Service::Options options =
        shapeOnly(shapeOptions(fixture), {heightVariable(QStringLiteral("h"), fixture.apex, 1.0, 2.0)});
    options.maxDisplacement = {1.0, 0.0, false};
    GuiModel optimized;
    const auto result = Service::run(fixture.model, options, &optimized);
    const double value = result.variables.front().value;
    out << "shape height: " << result.message << " iterations=" << result.iterationCount << " offset=" << value
        << " displacement=" << result.objectives.maxDisplacement << " (start "
        << result.iterations.front().objectives.maxDisplacement << ")" << Qt::endl;
    require(result.ok && result.feasible, "shape height: optimization failed");
    requireNear(result.iterations.front().score, 1.0, 1.0e-12, "shape height: single weight-1 objective starts at 1");
    requireNear(value, std::sqrt(2.0) - 0.5, 0.05, "shape height: optimum height");
    require(result.objectives.maxDisplacement < 0.6 * result.iterations.front().objectives.maxDisplacement,
            "shape height: deflection did not drop");
    // Double-precision coordinates: a float round trip would be off by ~1e-7.
    requireNear(offset(result, fixture.apex), value, 1.0e-12, "shape height: suggested coordinate lost precision");
    requireNear(optimized.findSubnode(fixture.apex)->preciseLocalCoord(2), 0.5 + value, 1.0e-12,
                "shape height: optimized model coordinate lost precision");

    // The before/after views solve the start and the optimum again: same states, same displacements.
    QString stateError;
    std::array<Service::StateSolution, 2> states;
    require(Service::solveState(fixture.model, options, {0.0}, &states[0], &stateError)
                && Service::solveState(fixture.model, options, {value}, &states[1], &stateError),
            "shape states: " + stateError);
    const std::array<double, 2> expected = {result.iterations.front().objectives.maxDisplacement,
                                            result.objectives.maxDisplacement};
    for (int side = 0; side < 2; ++side) {
        const Service::StateSolution& state = states[static_cast<std::size_t>(side)];
        require(state.cases.size() == 1 && state.cases.front().name == QStringLiteral("apex"), "shape states: load case");
        const double apexDisplacement = (state.cases.front().resultModel.findSubnode(fixture.apex)->preciseLocalCoord
                                         - state.designModel.findSubnode(fixture.apex)->preciseLocalCoord)
                                            .norm();
        requireNear(apexDisplacement, expected[static_cast<std::size_t>(side)],
                    1.0e-6 * expected[static_cast<std::size_t>(side)], "shape states: displacement as the optimizer saw it");
    }
    requireNear(states[1].designModel.findSubnode(fixture.apex)->preciseLocalCoord(2), 0.5 + value, 1.0e-12,
                "shape states: the optimum's design geometry");

    GuiModel target = fixture.model;
    gt::model::InflationLoad inflation;
    inflation.id = 1;
    inflation.name = QStringLiteral("kept");
    inflation.groupId = fixture.load;
    target.replaceData(target.generalizedNodes(), target.elements(), target.loadGroups(), target.loads(),
                       target.lineLoads(), target.surfaceLoads(), target.constraints(), target.superElements(),
                       target.nodeGroups(), target.elementGroups(), target.beamElements(), target.temperatureLoads(),
                       {inflation});
    require(target.inflationLoads().size() == 1, "shape apply: fixture inflation load");
    const std::size_t loadCount = target.loads().size();
    const std::size_t constraintCount = target.constraints().size();
    QString error;
    require(Service::applyOptimizedModel(optimized, options, &target, &error), "shape apply: " + error);
    requireNear(target.findSubnode(fixture.apex)->preciseLocalCoord(2), 0.5 + value, 1.0e-12, "shape apply: apex");
    for (int strut : fixture.struts) {
        requireNear(initialStrain(target, strut), 0.0, 1.0e-12, "shape apply: type1 initial strain kept");
    }
    require(target.inflationLoads().size() == 1 && target.loads().size() == loadCount
                && target.constraints().size() == constraintCount,
            "shape apply: other model data changed");
    out << "PASS shape height optimum, precision and writeback" << Qt::endl;
}

const gt::model::Constraint* supportAt(const GuiModel& model, int subnodeId) {
    for (const gt::model::Constraint& constraint : model.constraints()) {
        if (constraint.type.compare(QStringLiteral("support"), Qt::CaseInsensitive) == 0
            && constraint.subnodeIds.front() == subnodeId) {
            return &constraint;
        }
    }
    throw std::runtime_error("support not found");
}

// Lowering the three tripod supports together is the same as raising the apex:
// the supports move with their nodes, so the best drop is sqrt(2) - 0.5.
void shapeSupportOptimum(QTextStream& out) {
    Tripod fixture = tripod();
    std::vector<int> supports;
    for (const gt::model::Constraint& constraint : fixture.model.constraints()) {
        supports.push_back(constraint.subnodeIds.front());
    }
    require(supports.size() == 3, "support drop: three supports");
    Service::ShapeVariable drop;
    drop.name = QStringLiteral("drop");
    drop.lowerBound = -0.4;
    drop.upperBound = 2.0;
    for (int id : supports) {
        drop.terms.push_back({id, Vector3(0, 0, -1), 1.0});
    }
    Service::Options options = shapeOnly(shapeOptions(fixture), {drop});
    options.maxDisplacement = {1.0, 0.0, false};
    GuiModel optimized;
    const auto result = Service::run(fixture.model, options, &optimized);
    const double value = result.variables.empty() ? 0.0 : result.variables.front().value;
    out << "support drop: " << result.message << " iterations=" << result.iterationCount << " drop=" << value
        << " displacement=" << result.objectives.maxDisplacement << Qt::endl;
    require(result.ok && result.feasible, "support drop: optimization failed: " + result.message);
    requireNear(value, std::sqrt(2.0) - 0.5, 0.05, "support drop: optimum");
    for (int id : supports) {
        requireNear(optimized.findSubnode(id)->preciseLocalCoord(2), -value, 1.0e-12, "support drop: node");
        requireNear(supportAt(optimized, id)->precisePrescribedTranslation(2), -value, 1.0e-6,
                    "support drop: the support must go with its node");
    }

    GuiModel target = fixture.model;
    QString error;
    require(Service::applyOptimizedModel(optimized, options, &target, &error), "support apply: " + error);
    for (int id : supports) {
        requireNear(target.findSubnode(id)->preciseLocalCoord(2), -value, 1.0e-12, "support apply: node");
        requireNear(supportAt(target, id)->precisePrescribedTranslation(2), -value, 1.0e-6, "support apply: support");
    }

    // A support with an imposed displacement keeps its target off the node and is refused.
    GuiModel imposed = fixture.model;
    const gt::model::Constraint shifted = *supportAt(imposed, supports.front());
    require(imposed.updateSupportConstraint(shifted.id, supports.front(), shifted.fixedTranslations,
                                            Vector3(shifted.precisePrescribedTranslation + Vector3(0, 0, 0.01)),
                                            shifted.fixedRotations, shifted.precisePrescribedRotation),
            "support drop: imposing a displacement");
    require(!Service::run(imposed, options, nullptr).ok, "support drop: an imposed support displacement must be refused");
    out << "PASS shape variables on support nodes move their supports" << Qt::endl;
}

// Two tripods in one model, each with its own height variable; the
// deformation norm sums their squared deflections, so each height finds its
// own optimum unless its bound stops it.
void shapeBoundProjection(QTextStream& out) {
    Tripod fixture = tripod();
    const int second = addNode(fixture.model, Vector3(5, 0, 0.5), false);
    for (int idx = 0; idx < 3; ++idx) {
        const double angle = 2.0 * std::numbers::pi * idx / 3.0;
        const int support = addNode(fixture.model, Vector3(5 + std::cos(angle), std::sin(angle), 0), true);
        addLine(fixture.model, second, support, "Strut", 0.0);
    }
    require(fixture.model.addPointLoad("apex2", second, fixture.load, QVector3D(0, 0, -1.0e4)) > 0, "second apex load");
    Service::Options options = shapeOnly(shapeOptions(fixture),
                                         {heightVariable(QStringLiteral("capped"), fixture.apex, 1.0, 0.2),
                                          heightVariable(QStringLiteral("free"), second, 1.0, 2.0)});
    options.displacementNorm = {1.0, 0.0, false};
    const auto result = Service::run(fixture.model, options, nullptr);
    require(result.variables.size() == 2, "shape bounds: two variables reported");
    const Service::VariableValue& capped = result.variables[0];
    const Service::VariableValue& free = result.variables[1];
    out << "shape bounds: " << result.message << " capped=" << capped.value << " (" << capped.activeBound
        << ", dScore/dValue=" << capped.boundGradient << ") free=" << free.value << Qt::endl;
    require(result.ok, "shape bounds: optimization failed");
    requireNear(capped.value, 0.2, 1.0e-12, "shape bounds: capped variable must sit on its bound");
    requireNear(offset(result, fixture.apex), 0.2, 1.0e-12, "shape bounds: capped apex coordinate");
    require(capped.activeBound == QStringLiteral("upper") && capped.boundGradient < 0.0,
            "shape bounds: the capped variable must report its active upper bound");
    require(free.activeBound.isEmpty(), "shape bounds: the free variable reported a bound");
    requireNear(free.value, std::sqrt(2.0) - 0.5, 0.05, "shape bounds: free variable must keep optimizing");

    Service::Options invalid = options;
    invalid.shapeVariables[0].lowerBound = 0.1;
    require(!Service::run(fixture.model, invalid, nullptr).ok, "shape bounds: 0 outside bounds accepted");
    out << "PASS shape bound projection and active-bound report" << Qt::endl;
}

// The tripod moves only its apex, so the deformation norm equals the maximum
// displacement: both terms start at 1 and share the optimum h = sqrt 2.
void shapeDisplacementNorm(QTextStream& out) {
    Tripod fixture = tripod();
    Service::Options options =
        shapeOnly(shapeOptions(fixture), {heightVariable(QStringLiteral("h"), fixture.apex, 1.0, 2.0)});
    options.displacementNorm = {1.0, 0.0, false};
    options.maxDisplacement = {1.0, 0.0, false};
    const auto result = Service::run(fixture.model, options, nullptr);
    const double value = result.variables.front().value;
    const auto& start = result.iterations.front().objectives;
    out << "shape norm: " << result.message << " offset=" << value << " start=" << result.iterations.front().score
        << " final=" << result.bestScore << Qt::endl;
    require(result.ok, "shape norm: optimization failed");
    requireNear(start.displacementNorm, start.maxDisplacement, 1.0e-12 * start.maxDisplacement,
                "shape norm: one moving node makes the norm the maximum");
    requireNear(result.iterations.front().score, 2.0, 1.0e-12, "shape norm: two weight-1 objectives start at 2");
    requireNear(value, std::sqrt(2.0) - 0.5, 0.05, "shape norm: optimum height");

    // Uniformity needs no load case; three equal struts stay uniform at any height.
    Service::Options uniformity = options;
    uniformity.displacementNorm = {};
    uniformity.maxDisplacement = {};
    uniformity.loadCases.clear();
    uniformity.forceUniformity = {1.0, 0.0, false};
    uniformity.lineElementIdsForUniformity = fixture.struts;
    const auto even = Service::run(fixture.model, uniformity, nullptr);
    require(even.ok && even.objectives.forceUniformity < 1.0e-9, "shape norm: uniformity without load cases");
    uniformity.lineElementIdsForUniformity = {fixture.struts.front()};
    require(!Service::run(fixture.model, uniformity, nullptr).ok,
            "shape norm: uniformity over one element accepted");
    out << "PASS shape deformation norm and uniformity without load cases" << Qt::endl;
}

// Each load case is a combination with its own factor per load group, and
// several cases are evaluated as an envelope.
void loadCombinationFactors(QTextStream& out) {
    Tripod fixture = tripod();
    const int second = addLoadCaseGroup(fixture.model, "apex2", fixture.apex, QVector3D(0, 0, -1.0e4));
    auto startDisplacement = [&](std::vector<Service::LoadCase> loadCases) {
        Service::Options options =
            shapeOnly(shapeOptions(fixture), {heightVariable(QStringLiteral("h"), fixture.apex, 1.0, 2.0)});
        options.maxDisplacement = {1.0, 0.0, false};
        options.maxIterations = 1;
        options.loadCases = std::move(loadCases);
        const auto result = Service::run(fixture.model, options, nullptr);
        require(result.ok, "combination: " + result.message);
        return result.iterations.front().objectives.maxDisplacement;
    };
    const double single = startDisplacement({{QStringLiteral("G1"), {{fixture.load, 1.0}}}});
    const double combined =
        startDisplacement({{QStringLiteral("0.5 G1 + 1.5 G2"), {{fixture.load, 0.5}, {second, 1.5}}}});
    const double envelope = startDisplacement({{QStringLiteral("G1"), {{fixture.load, 1.0}}},
                                               {QStringLiteral("3 G2"), {{second, 3.0}}}});
    out << "combination: single=" << single << " combined=" << combined << " envelope=" << envelope << Qt::endl;
    requireNear(combined / single, 2.0, 0.02, "combination: per-group factors not applied");
    requireNear(envelope / single, 3.0, 0.03, "combination: load cases not enveloped");

    // Cases follow one another, each continuing from the state before it; the elastic
    // tripod ends where an independent solve of the same total loads ends.
    {
        Service::Options options =
            shapeOnly(shapeOptions(fixture), {heightVariable(QStringLiteral("h"), fixture.apex, 1.0, 2.0)});
        options.maxDisplacement = {1.0, 0.0, false};
        const std::vector<Service::LoadCase> sequence = {
            {QStringLiteral("G1"), {{fixture.load, 1.0}}},
            {QStringLiteral("G1 + 1.5 G2"), {{fixture.load, 1.0}, {second, 1.5}}}};
        Service::StateSolution sequential;
        Service::StateSolution alone;
        QString error;
        options.loadCases = sequence;
        require(Service::solveState(fixture.model, options, {0.0}, &sequential, &error), "sequence: " + error);
        options.loadCases = {sequence.back()};
        require(Service::solveState(fixture.model, options, {0.0}, &alone, &error), "sequence alone: " + error);
        require(sequential.cases.size() == 2 && alone.cases.size() == 1, "sequence: every case must be solved");
        const auto apexZ = [&](const Service::StateSolution& state, std::size_t caseIndex) {
            return state.cases[caseIndex].resultModel.findSubnode(fixture.apex)->preciseLocalCoord(2);
        };
        out << "sequence: apex z " << apexZ(sequential, 0) << " then " << apexZ(sequential, 1) << ", alone "
            << apexZ(alone, 0) << Qt::endl;
        requireNear(apexZ(sequential, 1), apexZ(alone, 0), 1.0e-6,
                    "sequence: the second case must end where its loads alone end");
        require(apexZ(sequential, 1) < apexZ(sequential, 0), "sequence: the added load must push the apex further down");
    }

    Service::Options invalid =
        shapeOnly(shapeOptions(fixture), {heightVariable(QStringLiteral("h"), fixture.apex, 1.0, 2.0)});
    invalid.maxDisplacement = {1.0, 0.0, false};
    invalid.loadCases = {{QStringLiteral("missing"), {{9999, 1.0}}}};
    require(!Service::run(fixture.model, invalid, nullptr).ok, "combination: missing load group accepted");
    out << "PASS load combinations with per-group factors" << Qt::endl;
}

// Two slender beams from clamped supports at x = +-2 to a free apex at height 1,
// rigidly joined there. Axial action dominates, so the apex deflection under a
// vertical load is close to the two-bar value P(4+h^2)^1.5 / (2 EA h^2), which is
// minimal at h = 2 sqrt 2.
struct BeamArch {
    GuiModel model;
    int apex = 0;
    std::vector<int> beams;
    int load = 0;
};

BeamArch beamArch() {
    BeamArch fixture;
    GuiModel& model = fixture.model;
    fixture.apex = addNode(model, Vector3(0, 0, 1.0), false);
    for (double sign : {-1.0, 1.0}) {
        const int support = addNode(model, Vector3(2.0 * sign, 0, 0), false);
        require(model.addSupportConstraint("clamp", support, {true, true, true}, model.findSubnode(support)->localCoord,
                                           {true, true, true}) > 0,
                "beam arch: clamp");
        const int beam =
            model.addBeamElement("beam", support, fixture.apex, kElasticModulus, 1.0e-3, 1.0e-7, 1.0e-7, 2.0e-7, 0.0, 0.3);
        require(beam > 0, "beam arch: beam creation");
        fixture.beams.push_back(beam);
    }
    fixture.load = addLoadCaseGroup(model, "apex", fixture.apex, QVector3D(0, 0, -1.0e4));
    return fixture;
}

gt::analysis::FormFindingResult solveBeamArch(const BeamArch& fixture, const GuiModel& model) {
    gt::analysis::FormFindingOptions options = solverOptions(true);
    options.activeLoadGroupIds = {fixture.load};
    // Round-off floor: EA/L ~ 1e8 N/m times the rounding of L - L0 leaves ~5e-9.
    options.residualTolerance = 1.0e-8;
    const auto result = gt::analysis::FormFindingService::run(model, options);
    require(result.exitFlag > 0,
            QStringLiteral("beam arch: static solve exitFlag=%1 iterations=%2 residual=%3 dofs=%4")
                .arg(result.exitFlag)
                .arg(result.output.iterations)
                .arg(gt::analysis::convergenceResidualRmsNorm(result))
                .arg(result.dofNumber));
    return result;
}

// Apex displacement (x, y, z) from the model's own reference geometry, then the
// beam axial forces: the same rows as the sensitivity responses below.
gt::math::Vector beamArchResponses(const BeamArch& fixture, const GuiModel& model,
                                   const gt::analysis::FormFindingResult& result) {
    gt::math::Vector values = gt::math::Vector::Zero(3 + static_cast<int>(fixture.beams.size()));
    for (const auto& [subnodeId, coord] : result.solvedSubnodeCoords) {
        if (subnodeId == fixture.apex) {
            values.head(3) = coord - model.findSubnode(subnodeId)->preciseLocalCoord;
        }
    }
    const gt::analysis::optimization::MemberForces forces(result);
    for (int idx = 0; idx < static_cast<int>(fixture.beams.size()); ++idx) {
        values(3 + idx) = forces.beamN(fixture.beams[static_cast<std::size_t>(idx)]);
    }
    return values;
}

// Shape sensitivities assume a moved node carries the reference ends of its
// beams along, as type1 elements keep their initial strain. The optimizer's
// geometry update must do the same, or its gradient describes another model.
void shapeBeamSensitivityMatchesFiniteDifference(QTextStream& out) {
    BeamArch fixture = beamArch();
    const GuiModel& model = fixture.model;
    const auto base = solveBeamArch(fixture, model);

    std::vector<gt::analysis::SensitivityResponse> responses;
    for (const QString& component : {QStringLiteral("x"), QStringLiteral("y"), QStringLiteral("z")}) {
        responses.push_back({"subnodeDisplacement", fixture.apex, component});
    }
    for (int beam : fixture.beams) {
        responses.push_back({"beamInternalForce", beam, QString()});
    }
    const std::vector<std::pair<QString, Vector3>> coordinates = {{QStringLiteral("z"), Vector3(0, 0, 1)},
                                                                   {QStringLiteral("x"), Vector3(1, 0, 0)}};
    std::vector<gt::analysis::SensitivityParameter> parameters;
    for (const auto& [component, direction] : coordinates) {
        parameters.push_back({"subnodeCoordinate", fixture.apex, component, std::numeric_limits<double>::quiet_NaN()});
    }
    const auto sensitivity = gt::analysis::SensitivityAnalysisService::analyze(base, parameters, responses, {});
    require(sensitivity.success && sensitivity.responseSensitivity.rows() == static_cast<int>(responses.size()),
            "shape beams: sensitivity analysis");

    // `shiftBeams` = through the optimizer's writeback; otherwise the node alone moves.
    auto moved = [&](const Vector3& offset, bool shiftBeams) {
        GuiModel source = model;
        const gt::model::Subnode apex = *source.findSubnode(fixture.apex);
        require(source.updateSubnode(fixture.apex, apex.name, apex.preciseLocalCoord + offset, apex.active),
                "shape beams: move apex");
        if (!shiftBeams) {
            return source;
        }
        Service::Options writeback;
        writeback.shapeVariables = {{QStringLiteral("apex"), -1.0, 1.0, {{fixture.apex, offset.normalized(), 1.0}}}};
        GuiModel target = model;
        QString error;
        require(Service::applyOptimizedModel(source, writeback, &target, &error), "shape beams: writeback " + error);
        return target;
    };
    auto finiteDifference = [&](const Vector3& direction, bool shiftBeams) {
        constexpr double step = 1.0e-4;
        const GuiModel plus = moved(step * direction, shiftBeams);
        const GuiModel minus = moved(-step * direction, shiftBeams);
        return gt::math::Vector((beamArchResponses(fixture, plus, solveBeamArch(fixture, plus))
                                 - beamArchResponses(fixture, minus, solveBeamArch(fixture, minus)))
                                / (2.0 * step));
    };
    // Displacement rows and force rows are compared on their own scales.
    auto columnError = [&](const gt::math::Vector& ad, const gt::math::Vector& fd) {
        auto relative = [](const gt::math::Vector& a, const gt::math::Vector& b) {
            const double scale = std::max(a.cwiseAbs().maxCoeff(), b.cwiseAbs().maxCoeff());
            return scale > 0.0 ? (a - b).cwiseAbs().maxCoeff() / scale : 0.0;
        };
        const int beams = static_cast<int>(fixture.beams.size());
        return std::max(relative(ad.head(3), fd.head(3)), relative(ad.tail(beams), fd.tail(beams)));
    };
    for (int col = 0; col < static_cast<int>(coordinates.size()); ++col) {
        const gt::math::Vector ad = sensitivity.responseSensitivity.col(col);
        const double error = columnError(ad, finiteDifference(coordinates[static_cast<std::size_t>(col)].second, true));
        out << "shape beams: apex " << coordinates[static_cast<std::size_t>(col)].first
            << " relative error=" << error << Qt::endl;
        require(error < 1.0e-4, "shape beams: sensitivity disagrees with the optimizer's geometry update");
    }
    // Moving the node alone strains the beams, which the sensitivity does not
    // describe: the comparison above would catch a writeback that forgets them.
    const double unshifted =
        columnError(sensitivity.responseSensitivity.col(0), finiteDifference(coordinates.front().second, false));
    out << "shape beams: node-only move relative error=" << unshifted << Qt::endl;
    require(unshifted > 0.1, "shape beams: fixture cannot tell shifted from unshifted beams");
    out << "PASS shape sensitivities with beams match the optimizer's geometry update" << Qt::endl;
}

void shapeBeamOptimumAndWriteback(QTextStream& out) {
    BeamArch fixture = beamArch();
    Service::Options options =
        shapeOnly(shapeOptions(fixture.load), {heightVariable(QStringLiteral("h"), fixture.apex, 1.0, 3.0)});
    options.maxDisplacement = {1.0, 0.0, false};
    GuiModel optimized;
    const auto result = Service::run(fixture.model, options, &optimized);
    const double value = result.variables.front().value;
    out << "shape beams: " << result.message << " iterations=" << result.iterationCount << " offset=" << value
        << " displacement=" << result.objectives.maxDisplacement << " (start "
        << result.iterations.front().objectives.maxDisplacement << ")" << Qt::endl;
    require(result.ok && result.feasible, "shape beams: optimization failed");
    requireNear(value, 2.0 * std::sqrt(2.0) - 1.0, 0.15, "shape beams: optimum height");
    require(result.objectives.maxDisplacement < 0.6 * result.iterations.front().objectives.maxDisplacement,
            "shape beams: deflection did not drop");

    // A beam with a built-in strain keeps it: the apex ends of the references
    // move by the apex increment and the support ends stay where they were.
    GuiModel target = fixture.model;
    const gt::model::BeamElement strained = *target.findBeamElement(fixture.beams.front());
    require(target.setBeamElementReferenceGeometry(strained.id, strained.referenceStart,
                                                   strained.referenceEnd + Vector3(0, 0, -1.0e-3)),
            "shape beams: built-in strain");
    std::vector<gt::model::BeamElement> before;
    for (int id : fixture.beams) {
        before.push_back(*target.findBeamElement(id));
    }
    QString error;
    require(Service::applyOptimizedModel(optimized, options, &target, &error), "shape beams apply: " + error);
    requireNear(target.findSubnode(fixture.apex)->preciseLocalCoord(2), 1.0 + value, 1.0e-12, "shape beams apply: apex");
    for (const gt::model::BeamElement& old : before) {
        const gt::model::BeamElement* beam = target.findBeamElement(old.id);
        requireNear((beam->referenceStart - old.referenceStart).norm(), 0.0, 1.0e-12,
                    "shape beams apply: support end of the reference moved");
        requireNear((beam->referenceEnd - old.referenceEnd - Vector3(0, 0, value)).norm(), 0.0, 1.0e-12,
                    "shape beams apply: apex end of the reference not shifted by the apex increment");
    }
    out << "PASS shape optimum with beams and reference writeback" << Qt::endl;
}

// Shape and prestress in one run: the tripod's apex height next to an
// unconnected cable cross whose centre carries a small load. The two parts
// decouple, so the height still settles at sqrt 2 while stiffer cables always
// help and their group must end on its upper bound with the bound reported.
void jointShapeAndPrestress(QTextStream& out) {
    Tripod fixture = tripod();
    GuiModel& model = fixture.model;
    const int center = addNode(model, Vector3(10, 0, 0), false);
    std::vector<int> cables;
    for (const Vector3& end : {Vector3(12, 0, 0), Vector3(8, 0, 0), Vector3(10, 2, 0), Vector3(10, -2, 0)}) {
        cables.push_back(addLine(model, center, addNode(model, end, true), "Cable", 2.0e-4));
    }
    require(model.addPointLoad("cross", center, fixture.load, QVector3D(0, 0, -8.0)) > 0, "joint: cable load");

    Service::Options options =
        shapeOnly(shapeOptions(fixture), {heightVariable(QStringLiteral("h"), fixture.apex, 1.0, 2.0)});
    options.prestressGroups = {
        {QStringLiteral("cross"), cables, std::numeric_limits<double>::quiet_NaN(), 0.0, 12000.0}};
    options.displacementNorm = {1.0, 0.0, false};
    options.maxIterations = 20;
    GuiModel optimized;
    const auto result = Service::run(model, options, &optimized);
    require(result.variables.size() == 2, "joint: one shape and one prestress variable");
    const Service::VariableValue& height = result.variables[0];
    const Service::VariableValue& group = result.variables[1];
    out << "joint: " << result.message << " iterations=" << result.iterationCount << " h=" << height.value
        << " prestress=" << group.start << " -> " << group.value << " (" << group.activeBound
        << ", dScore/dValue=" << group.boundGradient << ") score=" << result.bestScore << Qt::endl;
    require(result.ok && result.feasible, "joint: optimization failed");
    require(!height.prestress && group.prestress, "joint: variable order is shape first, then prestress");
    requireNear(group.start, 4000.0, 1.0e-6, "joint: group starts at its mean current prestress");
    requireNear(group.value, 12000.0, 1.0e-6, "joint: stiffer cables always help, the group must reach its bound");
    require(group.activeBound == QStringLiteral("upper") && group.boundGradient < 0.0,
            "joint: the prestress group must report its active upper bound");
    requireNear(height.value, std::sqrt(2.0) - 0.5, 0.05, "joint: optimum height");
    require(height.activeBound.isEmpty(), "joint: the free height reported a bound");
    requireBestIsMinimum(result, "joint");

    GuiModel target = model;
    QString error;
    require(Service::applyOptimizedModel(optimized, options, &target, &error), "joint apply: " + error);
    requireNear(target.findSubnode(fixture.apex)->preciseLocalCoord(2), 0.5 + height.value, 1.0e-12,
                "joint apply: apex");
    for (int id : cables) {
        requireNear(prestress(target, id), 12000.0, 1.0e-6, "joint apply: cable prestress");
    }
    for (int strut : fixture.struts) {
        requireNear(initialStrain(target, strut), 0.0, 1.0e-12, "joint apply: strut strain kept");
    }

    // designModel() rebuilds the same optimized model from the variable values.
    GuiModel rebuilt;
    require(Service::designModel(model, options, {height.value, group.value}, &rebuilt, &error),
            "joint design: " + error);
    requireNear(rebuilt.findSubnode(fixture.apex)->preciseLocalCoord(2), 0.5 + height.value, 1.0e-12,
                "joint design: apex");
    requireNear(prestress(rebuilt, cables.front()), 12000.0, 1.0e-6, "joint design: prestress");
    out << "PASS joint shape and prestress optimization with an active bound" << Qt::endl;
}

// A square mesh plate (side 0.6, 0.1 thick, bottom at z = 0.5) whose four
// bottom corners hang on two struts each, from supports on the unit circle 30
// degrees either side of the corner. The top centre carries the load and a top
// corner is an inactive subnode. The load moves the plate without turning it,
// by P L^3 / (8 EA h^2) with L^2 = d^2 + h^2: least at h = sqrt(2) d.
struct RigidPlatform {
    GuiModel model;
    int body = 0;
    std::vector<int> corners;
    int top = 0;
    int inactive = 0;
    std::vector<int> struts;
    int load = 0;
    double optimumOffset = 0.0;
};

RigidPlatform rigidPlatform() {
    RigidPlatform fixture;
    GuiModel& model = fixture.model;
    constexpr double half = 0.3;
    constexpr double bottom = 0.5;
    constexpr double top = 0.6;
    std::vector<QVector3D> vertices;
    for (double z : {bottom, top}) {
        for (const auto& [x, y] : {std::pair(-half, -half), std::pair(half, -half), std::pair(half, half),
                                   std::pair(-half, half)}) {
            vertices.emplace_back(x, y, z);
        }
    }
    const std::vector<std::array<int, 3>> faces = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4},
                                                   {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    std::vector<gt::model::Subnode> anchors;
    auto anchor = [&anchors](const Vector3& coord, bool active) {
        gt::model::Subnode subnode;
        subnode.preciseLocalCoord = coord;
        subnode.localCoord = QVector3D(coord(0), coord(1), coord(2));
        subnode.active = active;
        anchors.push_back(subnode);
    };
    for (int idx = 0; idx < 4; ++idx) {
        anchor(Vector3(vertices[static_cast<std::size_t>(idx)].x(), vertices[static_cast<std::size_t>(idx)].y(), bottom),
               true);
    }
    anchor(Vector3(0, 0, top), true);
    anchor(Vector3(half, half, top), false);
    fixture.body = model.addMeshSolidNode("plate", "Solid body", vertices, faces, anchors);
    require(fixture.body > 0, "platform: body creation");
    const auto& subnodes = model.findGeneralizedNode(fixture.body)->subnodes;
    require(subnodes.size() == 6, "platform: six subnodes");
    for (int idx = 0; idx < 4; ++idx) {
        fixture.corners.push_back(subnodes[static_cast<std::size_t>(idx)].id);
    }
    fixture.top = subnodes[4].id;
    fixture.inactive = subnodes[5].id;
    require(!subnodes[5].active, "platform: inactive subnode");

    const double radius = half * std::sqrt(2.0);
    const double spread = std::numbers::pi / 6.0;
    for (int idx = 0; idx < 4; ++idx) {
        // Corner idx sits at 225 + 90 idx degrees.
        const double angle = 1.25 * std::numbers::pi + std::numbers::pi / 2.0 * idx;
        for (double side : {-1.0, 1.0}) {
            const int support =
                addNode(model, Vector3(std::cos(angle + side * spread), std::sin(angle + side * spread), 0), true);
            fixture.struts.push_back(addLine(model, fixture.corners[static_cast<std::size_t>(idx)], support, "Strut", 0.0));
        }
    }
    fixture.load = addLoadCaseGroup(model, "top", fixture.top, QVector3D(0, 0, -1.0e4));
    const double span = std::sqrt(1.0 + radius * radius - 2.0 * radius * std::cos(spread));
    fixture.optimumOffset = std::sqrt(2.0) * span - bottom;
    return fixture;
}

Service::ShapeVariable bodyVariable(int body, const Vector3& direction) {
    Service::ShapeVariable variable;
    variable.name = QStringLiteral("plate");
    variable.lowerBound = -0.4;
    variable.upperBound = 1.0;
    Service::VariableTerm term;
    term.nodeId = body;
    term.direction = direction;
    variable.terms = {term};
    return variable;
}

// Displacements of the top centre and the inactive corner from the model's own
// design geometry, then two strut forces: the rows of the sensitivity responses below.
gt::math::Vector platformResponses(const RigidPlatform& fixture, const GuiModel& model) {
    gt::analysis::FormFindingOptions options = solverOptions(true);
    options.activeLoadGroupIds = {fixture.load};
    options.residualTolerance = 1.0e-9;
    const auto result = gt::analysis::FormFindingService::run(model, options);
    require(result.exitFlag > 0, QStringLiteral("platform: static solve exitFlag=%1").arg(result.exitFlag));
    gt::math::Vector values = gt::math::Vector::Zero(8);
    int row = 0;
    for (int subnodeId : {fixture.top, fixture.inactive}) {
        const auto solved = result.solvedSubnodeCoords.find(subnodeId);
        require(solved != result.solvedSubnodeCoords.end(), "platform: solved coordinate missing");
        values.segment(row, 3) = solved->second - model.findSubnode(subnodeId)->preciseLocalCoord;
        row += 3;
    }
    const gt::analysis::optimization::MemberForces forces(result);
    values(6) = forces.line(fixture.struts[0]);
    values(7) = forces.line(fixture.struts[1]);
    return values;
}

// A body translation moves every subnode of the body with its supports and the
// design points displacements are measured from, also of subnodes outside the
// solve (the inactive corner): the sensitivities must match finite differences
// of the optimizer's own design update.
void bodyTranslationSensitivityMatchesFiniteDifference(QTextStream& out) {
    RigidPlatform fixture = rigidPlatform();
    const GuiModel& model = fixture.model;
    gt::analysis::FormFindingOptions options = solverOptions(true);
    options.activeLoadGroupIds = {fixture.load};
    options.residualTolerance = 1.0e-9;
    const auto base = gt::analysis::FormFindingService::run(model, options);
    require(base.exitFlag > 0, "platform: base solve");

    std::vector<gt::analysis::SensitivityResponse> responses;
    for (int subnodeId : {fixture.top, fixture.inactive}) {
        for (const QString& component : {QStringLiteral("x"), QStringLiteral("y"), QStringLiteral("z")}) {
            responses.push_back({"subnodeDisplacement", subnodeId, component});
        }
    }
    responses.push_back({"internalForce", fixture.struts[0], QString()});
    responses.push_back({"internalForce", fixture.struts[1], QString()});
    const std::vector<std::pair<QString, Vector3>> directions = {{QStringLiteral("z"), Vector3(0, 0, 1)},
                                                                  {QStringLiteral("x"), Vector3(1, 0, 0)}};
    std::vector<gt::analysis::SensitivityParameter> parameters;
    for (const auto& [component, direction] : directions) {
        parameters.push_back({"nodeTranslation", fixture.body, component, std::numeric_limits<double>::quiet_NaN()});
    }
    const auto sensitivity = gt::analysis::SensitivityAnalysisService::analyze(base, parameters, responses, {});
    require(sensitivity.success && sensitivity.responseSensitivity.rows() == static_cast<int>(responses.size()),
            "platform: sensitivity analysis");
    for (const QString& warning : sensitivity.warnings) {
        require(!warning.contains(QStringLiteral("Invalid")), "platform: sensitivity warning " + warning);
    }

    auto moved = [&](const Vector3& direction, double offset) {
        Service::Options design = shapeOnly(shapeOptions(fixture.load), {bodyVariable(fixture.body, direction)});
        design.maxDisplacement = {1.0, 0.0, false};
        GuiModel result;
        QString error;
        require(Service::designModel(model, design, {offset}, &result, &error), "platform: design model " + error);
        return result;
    };
    auto relative = [](const gt::math::Vector& a, const gt::math::Vector& b) {
        const double scale = std::max(a.cwiseAbs().maxCoeff(), b.cwiseAbs().maxCoeff());
        return scale > 0.0 ? (a - b).cwiseAbs().maxCoeff() / scale : 0.0;
    };
    for (int col = 0; col < static_cast<int>(directions.size()); ++col) {
        constexpr double step = 1.0e-4;
        const Vector3& direction = directions[static_cast<std::size_t>(col)].second;
        const gt::math::Vector fd =
            (platformResponses(fixture, moved(direction, step)) - platformResponses(fixture, moved(direction, -step)))
            / (2.0 * step);
        const gt::math::Vector ad = sensitivity.responseSensitivity.col(col);
        const double error = std::max(relative(ad.head(6), fd.head(6)), relative(ad.tail(2), fd.tail(2)));
        out << "platform: translation " << directions[static_cast<std::size_t>(col)].first
            << " relative error=" << error << Qt::endl;
        require(error < 1.0e-4, "platform: body translation sensitivity disagrees with finite differences");
    }
    out << "PASS body translation sensitivities match finite differences" << Qt::endl;
}

void bodyTranslationOptimumAndWriteback(QTextStream& out) {
    RigidPlatform fixture = rigidPlatform();
    Service::Options options =
        shapeOnly(shapeOptions(fixture.load), {bodyVariable(fixture.body, Vector3(0, 0, 1))});
    options.maxDisplacement = {1.0, 0.0, false};
    GuiModel optimized;
    const auto result = Service::run(fixture.model, options, &optimized);
    const double value = result.variables.empty() ? 0.0 : result.variables.front().value;
    out << "platform: " << result.message << " iterations=" << result.iterationCount << " offset=" << value
        << " (expected " << fixture.optimumOffset << ") displacement=" << result.objectives.maxDisplacement
        << Qt::endl;
    require(result.ok && result.feasible, "platform: optimization failed: " + result.message);
    requireNear(value, fixture.optimumOffset, 0.05, "platform: optimum height");
    require(result.objectives.maxDisplacement < 0.8 * start(result).objectives.maxDisplacement,
            "platform: deflection did not drop");
    for (const QString& warning : result.warnings) {
        require(!warning.contains(QStringLiteral("Invalid")), "platform: optimizer warning " + warning);
    }

    // The whole body moves: every subnode (the inactive one too) and the mesh;
    // the struts keep their initial strain.
    auto requireMoved = [&](const GuiModel& model, const QString& label) {
        const gt::model::GeneralizedNode* before = fixture.model.findGeneralizedNode(fixture.body);
        const gt::model::GeneralizedNode* after = model.findGeneralizedNode(fixture.body);
        for (std::size_t idx = 0; idx < before->subnodes.size(); ++idx) {
            requireNear((after->subnodes[idx].preciseLocalCoord - before->subnodes[idx].preciseLocalCoord
                         - Vector3(0, 0, value))
                            .norm(),
                        0.0, 1.0e-12, label + ": subnode not translated");
        }
        for (std::size_t idx = 0; idx < before->meshVertices.size(); ++idx) {
            requireNear((after->meshVertices[idx] - before->meshVertices[idx] - QVector3D(0, 0, value)).length(), 0.0,
                        1.0e-5, label + ": mesh not translated");
        }
        for (int strut : fixture.struts) {
            requireNear(initialStrain(model, strut), 0.0, 1.0e-12, label + ": strut strain kept");
        }
    };
    requireMoved(optimized, QStringLiteral("platform optimum"));
    QSet<int> updated;
    for (const auto& update : result.nodeUpdates) {
        updated.insert(update.subnodeId);
    }
    for (const gt::model::Subnode& subnode : fixture.model.findGeneralizedNode(fixture.body)->subnodes) {
        require(updated.contains(subnode.id), "platform: node update missing for a body subnode");
    }

    GuiModel target = fixture.model;
    QString error;
    require(Service::applyOptimizedModel(optimized, options, &target, &error), "platform apply: " + error);
    requireMoved(target, QStringLiteral("platform apply"));

    // A subnode of a rigid body cannot move on its own.
    Service::Options single = options;
    single.shapeVariables.front().terms = {{fixture.corners.front(), Vector3(0, 0, 1), 1.0}};
    const auto refused = Service::run(fixture.model, single, nullptr);
    require(!refused.ok && refused.message.contains(QStringLiteral("rigid body")),
            "platform: a rigid body subnode term must be refused: " + refused.message);
    out << "PASS rigid body translation optimum and writeback" << Qt::endl;
}

// A 0.4 m cube whose lowest corner is the apex of a tripod (struts to the
// unit circle round it, 0.5 below) and carries the load. Only that corner takes
// part in the solve, so the body is solved as one point: its other corners
// must move with that point, not land on it. Raising the cube is raising the
// tripod apex, best at sqrt(2) - 0.5.
void pointSolvedBodyKeepsItsShape(QTextStream& out) {
    GuiModel model;
    const int body = model.addCuboidNode("box", QVector3D(0, 0, 0.7f), 0.4, 0.4, 0.4);
    const std::vector<gt::model::Subnode> corners = model.findGeneralizedNode(body)->subnodes;
    int anchor = corners.front().id;
    for (const gt::model::Subnode& corner : corners) {
        const Vector3& best = model.findSubnode(anchor)->preciseLocalCoord;
        if (corner.preciseLocalCoord(2) < best(2) - 1.0e-9
            || (std::abs(corner.preciseLocalCoord(2) - best(2)) <= 1.0e-9
                && corner.preciseLocalCoord(0) + corner.preciseLocalCoord(1) < best(0) + best(1) - 1.0e-9)) {
            anchor = corner.id;
        }
    }
    const Vector3 apex = model.findSubnode(anchor)->preciseLocalCoord;
    for (int idx = 0; idx < 3; ++idx) {
        const double angle = 2.0 * std::numbers::pi * idx / 3.0;
        addLine(model, anchor, addNode(model, apex + Vector3(std::cos(angle), std::sin(angle), -0.5), true), "Strut", 0.0);
    }
    const int load = addLoadCaseGroup(model, "corner", anchor, QVector3D(0, 0, -1.0e4));

    gt::analysis::FormFindingOptions options = solverOptions(true);
    options.activeLoadGroupIds = {load};
    const auto result = gt::analysis::FormFindingService::run(model, options);
    require(result.exitFlag > 0, "point body: static solve");
    bool pointSolved = false;
    for (const auto& record : result.tables.bodyRecords) {
        pointSolved = pointSolved || (record.nodeId == body && record.solverType == 4);
    }
    require(pointSolved, "point body: the fixture must solve the cube as one point");
    const Vector3 move = result.solvedSubnodeCoords.at(anchor) - apex;
    double largest = 0.0;
    for (const gt::model::Subnode& corner : corners) {
        largest = std::max(largest,
                           (result.solvedSubnodeCoords.at(corner.id) - corner.preciseLocalCoord - move).norm());
    }
    out << "point body: corner move " << move.norm() << ", largest corner difference " << largest << Qt::endl;
    require(move.norm() > 1.0e-4 && largest < 1.0e-12, "point body: every corner must move with the solved corner");

    GuiModel applied = model;
    QString error;
    require(gt::model::FormFindingResultApplier::apply(applied, result, &error), "point body: apply " + error);
    for (const gt::model::Subnode& corner : corners) {
        requireNear((applied.findSubnode(corner.id)->preciseLocalCoord - corner.preciseLocalCoord - move).norm(), 0.0,
                    1.0e-12, "point body: the result model keeps the cube's shape");
    }

    // A far corner's displacement sensitivity is the solved corner's.
    std::vector<gt::analysis::SensitivityResponse> responses;
    const int far = corners.back().id == anchor ? corners.front().id : corners.back().id;
    for (int id : {anchor, far}) {
        responses.push_back({"subnodeDisplacement", id, QStringLiteral("z")});
    }
    const auto sensitivity = gt::analysis::SensitivityAnalysisService::analyze(
        result, {{"nodeTranslation", body, QStringLiteral("z"), std::numeric_limits<double>::quiet_NaN()}}, responses, {});
    require(sensitivity.success && sensitivity.responseSensitivity.rows() == 2, "point body: sensitivity");
    requireNear(sensitivity.responseSensitivity(1, 0), sensitivity.responseSensitivity(0, 0), 1.0e-12,
                "point body: a far corner's sensitivity");
    require(std::abs(sensitivity.responseSensitivity(0, 0)) > 0.0, "point body: the sensitivity is not zero");

    Service::Options shape = shapeOnly(shapeOptions(load), {bodyVariable(body, Vector3(0, 0, 1))});
    shape.shapeVariables.front().upperBound = 2.0;
    shape.maxDisplacement = {1.0, 0.0, false};
    const auto run = Service::run(model, shape, nullptr);
    const double value = run.variables.empty() ? 0.0 : run.variables.front().value;
    out << "point body: " << run.message << " start displacement=" << start(run).objectives.maxDisplacement
        << " offset=" << value << Qt::endl;
    require(run.ok && run.feasible, "point body: optimization failed: " + run.message);
    requireNear(start(run).objectives.maxDisplacement, move.norm(), 1.0e-6 * move.norm(),
                "point body: the starting displacement is the corner's, not a corner-to-corner distance");
    requireNear(value, std::sqrt(2.0) - 0.5, 0.05, "point body: optimum height");
    out << "PASS a body solved as one point keeps its shape" << Qt::endl;
}

void defaultBounds(QTextStream& out) {
    const auto tension = Service::defaultPrestressBounds(4000.0, 3000.0, 2.0e5);
    requireNear(tension.first, 0.0, 0.0, "default bounds: tension lower");
    requireNear(tension.second, 8000.0, 1.0e-9, "default bounds: tension upper");
    const auto compression = Service::defaultPrestressBounds(-1000.0, 3000.0, 2.0e5);
    requireNear(compression.first, -6000.0, 1.0e-9, "default bounds: compression lower");
    requireNear(compression.second, 0.0, 0.0, "default bounds: compression upper");
    const auto zero = Service::defaultPrestressBounds(0.0, 0.0, 2.0e7);
    requireNear(zero.second, 4.0e4, 1.0e-9, "default bounds: zero start uses 1e-3 EA");
    out << "PASS default prestress bounds" << Qt::endl;
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QTextStream out(stdout);
    out.setRealNumberPrecision(10);
    try {
        forceSpreadGradient(out);
        sensitivityMatchesFiniteDifference(out);
        formForceSensitivityMatchesBaselineStrain(out);
        prestressGroupsWithDisplacementLimit(out);
        prestressForceUniformity(out);
        prestressTensionAndLoadCases(out);
        prestressGroupsShareOneValue(out);
        shapeHeightOptimum(out);
        shapeSupportOptimum(out);
        shapeBoundProjection(out);
        shapeDisplacementNorm(out);
        loadCombinationFactors(out);
        shapeBeamSensitivityMatchesFiniteDifference(out);
        shapeBeamOptimumAndWriteback(out);
        bodyTranslationSensitivityMatchesFiniteDifference(out);
        bodyTranslationOptimumAndWriteback(out);
        pointSolvedBodyKeepsItsShape(out);
        defaultBounds(out);
        jointShapeAndPrestress(out);
    } catch
 (const std::exception& error) {
        out << "FAIL " << error.what() << Qt::endl;
        return 1;
    }
    out << "ALL OPTIMIZATION TESTS PASSED" << Qt::endl;
    return 0;
}
