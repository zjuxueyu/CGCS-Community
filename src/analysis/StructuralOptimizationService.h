#pragma once

#include <QJsonObject>
#include <QString>
#include <functional>
#include <limits>
#include <utility>
#include <vector>

#include "analysis/FormFindingTypes.h"
#include "math/LinearAlgebra.h"
#include "model/GuiModel.h"

namespace gt::analysis {

// 工程结构优化: node shape and cable prestress optimized together by sensitivity
// Gauss-Newton steps. Every variable is scaled by its bound range, the bounds
// are a box held by an active set and projection, and the step length lives in
// a trust region that adapts to how well the linearisation predicted the last step.
class StructuralOptimizationService {
public:
    // A load combination: each listed load group enters with its own factor. The
    // factors are the case's total loads; cases are applied in list order, each
    // continuing from the previous case's equilibrium, like construction stages.
    struct LoadCase {
        struct LoadFactor {
            int loadGroupId = 0;
            double factor = 1.0;
        };
        QString name;
        std::vector<LoadFactor> loadFactors;
    };

    // Each objective is normalised by its value in the starting state, so the
    // weights compare terms of different units. A limit is a constraint:
    // exceeding it adds kViolationPenalty * (value / limit - 1) to the score.
    struct ObjectiveConfig {
        double weight = 0.0;
        double limit = 0.0;
        bool hasLimit = false;
    };

    // Moves one subnode of a single node, or with nodeId > 0 a whole rigid body
    // (every subnode, its mesh and its supports) as a rigid translation. A
    // subnode of a rigid body cannot move on its own.
    struct VariableTerm {
        int subnodeId = 0;
        gt::math::Vector3 direction = gt::math::Vector3::Zero();
        double coefficient = 1.0;
        int nodeId = 0;
    };

    // Offset of the terms' subnodes and bodies from the current geometry (m).
    // The bounds must contain 0; type1 elements keep their initial strain and
    // attached beams' reference ends move with the subnodes.
    struct ShapeVariable {
        QString name;
        double lowerBound = -1.0;
        double upperBound = 1.0;
        std::vector<VariableTerm> terms;
    };

    // Every member carries the same prestress EA * initialStrain (N). NaN
    // starts from the members' mean current prestress; NaN bounds take
    // defaultPrestressBounds().
    struct PrestressGroup {
        QString name;
        std::vector<int> lineElementIds;
        double initialPrestress = std::numeric_limits<double>::quiet_NaN();
        double lowerBound = std::numeric_limits<double>::quiet_NaN();
        double upperBound = std::numeric_limits<double>::quiet_NaN();
    };

    struct ObjectiveValues {
        double displacementNorm = 0.0;
        double maxDisplacement = 0.0;
        double forceUniformity = 0.0;
    };

    // One variable of the best state: shape offsets in m, prestress in N.
    struct VariableValue {
        QString name;
        bool prestress = false;
        double start = 0.0;
        double value = 0.0;
        double lowerBound = 0.0;
        double upperBound = 0.0;
        // "lower" or "upper" when the variable rests on a bound the score
        // would cross; boundGradient = dScore/dValue there (per m or per N).
        QString activeBound;
        double boundGradient = 0.0;
    };

    struct NodeUpdate {
        int subnodeId = 0;
        gt::math::Vector3 coord = gt::math::Vector3::Zero();
    };

    // Index 0 is the starting state; trials of iteration k carry index k.
    struct Iteration {
        int index = 0;
        double score = 0.0;
        double stepScale = 0.0;
        // Largest variable change as a fraction of its bound range.
        double maxVariableStep = 0.0;
        ObjectiveValues objectives;
        bool feasible = true;
        int compressedCableCount = 0;
    };

    struct MonitorVariable {
        QString name;
        bool prestress = false;
        double value = 0.0;
        double lowerBound = 0.0;
        double upperBound = 0.0;
    };

    struct MonitorObjective {
        QString name;
        double weight = 0.0;
        double limit = 0.0;
        bool hasLimit = false;
        double value = 0.0;
    };

    struct MonitorSnapshot {
        QString phase;
        int iteration = 0;
        QString message;
        QString solveName;
        std::vector<MonitorVariable> variables;
        std::vector<MonitorObjective> objectives;
        std::vector<Iteration> iterations;
        std::vector<FormFindingIteration> convergenceHistory;
    };

    using MonitorCallback = std::function<void(const MonitorSnapshot&)>;
    using StopRequestedCallback = std::function<bool()>;

    struct Options {
        QString name;
        std::vector<ShapeVariable> shapeVariables;
        std::vector<PrestressGroup> prestressGroups;
        std::vector<LoadCase> loadCases;
        // Displacements of every load case from the design geometry (the
        // variables' geometry before form finding): the root of their summed
        // squares (m) and the largest one.
        ObjectiveConfig displacementNorm;
        ObjectiveConfig maxDisplacement;
        // Coefficient of variation of |force| over lineElementIdsForUniformity
        // (empty: every cable element) in the no-load form-found state.
        ObjectiveConfig forceUniformity;
        std::vector<int> lineElementIdsForUniformity;
        // Compression of a cable element under any load case violates the constraint.
        bool keepCableTension = false;
        int maxIterations = 20;
        // Relative score decrease below which the iteration stops.
        double convergenceTolerance = 1.0e-4;
        bool applyBest = true;
        bool useSparseSensitivitySolve = true;
        FormFindingOptions formFindingOptions;
        FormFindingOptions staticOptions;
        gt::model::SolutionGuess initialSolutionGuess;
        MonitorCallback monitorCallback;
        StopRequestedCallback stopRequestedCallback;
    };

    struct Result {
        bool ok = false;
        bool applied = false;
        bool stopped = false;
        // The best state satisfies every objective limit and the tension constraint.
        bool feasible = false;
        QString message;
        int iterationCount = 0;
        double bestScore = 0.0;
        ObjectiveValues objectives;
        int maxDisplacementSubnodeId = 0;
        // Shape variables first, then prestress groups.
        std::vector<VariableValue> variables;
        // Optimized coordinates of the shape variables' subnodes, every subnode
        // of a moved rigid body included.
        std::vector<NodeUpdate> nodeUpdates;
        std::vector<Iteration> iterations;
        std::vector<QString> warnings;

        QJsonObject toJson() const;
    };

    // One load case of a solved state; resultModel is the deformed structure.
    struct StateCase {
        QString name;
        FormFindingResult result;
        gt::model::GuiModel resultModel;
    };

    // A design state as run() evaluates it: the design geometry (displacements
    // are measured from it), its no-load equilibrium and every load case of
    // the options (also when no objective needs them).
    struct StateSolution {
        gt::model::GuiModel designModel;
        gt::model::GuiModel equilibriumModel;
        FormFindingResult formResult;
        std::vector<StateCase> cases;
    };

    static Result run(const gt::model::GuiModel& baselineModel,
                      const Options& options,
                      gt::model::GuiModel* optimizedModel = nullptr);

    // Solves the design of variable values (as in Result::variables). The
    // options' callbacks are used, so a caller may watch or stop the solves.
    static bool solveState(const gt::model::GuiModel& baselineModel,
                           const Options& options,
                           const std::vector<double>& values,
                           StateSolution* solution,
                           QString* errorMessage = nullptr);

    // Bounds a prestress group gets without explicit ones: [0, 2s] for a
    // tension start, [-2s, 0] for compression, s = max(|start|, meanAbsStart,
    // 1e-3 * meanStiffness, 1 N) where meanAbsStart is over all groups and
    // meanStiffness is the group members' mean EA.
    static std::pair<double, double> defaultPrestressBounds(double start, double meanAbsStart, double meanStiffness);

    // Writes the optimized state into `target` (the model the optimization
    // started from): the shape variables' subnode coordinates and rigid body
    // translations (attached type1 elements keep their initial strain,
    // attached beams' reference ends move by the same increments) and the
    // prestress groups' initial strains. All other model data stays as it is.
    static bool applyOptimizedModel(const gt::model::GuiModel& optimizedModel,
                                    const Options& options,
                                    gt::model::GuiModel* target,
                                    QString* errorMessage = nullptr);

    // The design model of variable values (shape offsets in m, then group
    // prestress in N, as in Result::variables): what run() returns as the
    // optimized model for those values.
    static bool designModel(const gt::model::GuiModel& baselineModel,
                            const Options& options,
                            const std::vector<double>& values,
                            gt::model::GuiModel* model,
                            QString* errorMessage = nullptr);
};

} // namespace gt::analysis
