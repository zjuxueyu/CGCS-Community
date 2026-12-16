#include "analysis/StructuralOptimizationService.h"

#include "util/ExceptionText.h"

#include <QJsonArray>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

#include "analysis/FormFindingService.h"
#include "analysis/OptimizationObjectiveUtils.h"
#include "analysis/SensitivityAnalysisService.h"
#include "model/FormFindingResultApplier.h"

namespace gt::analysis {
using gt::math::Matrix;
using gt::math::Vector;
using gt::math::Vector3;

namespace {

namespace opt = optimization;
using Service = StructuralOptimizationService;

constexpr double kEpsilon = opt::kTiny;
constexpr int kGoldenSearchEvaluations = 6;
constexpr int kMaxWarnings = 20;
// Levenberg damping of the Gauss-Newton step, relative to its largest diagonal.
constexpr double kRelativeDamping = 1.0e-3;
// Trust region on the variables scaled by their bound ranges.
constexpr double kInitialTrustRadius = 0.2;
constexpr double kMinTrustRadius = 1.0e-6;
// Score of moving every variable across its whole range: among states that
// score alike, the optimizer keeps the one closest to the start.
constexpr double kChangePenalty = 1.0e-3;
// Cable compression is measured against A times this stress.
constexpr double kCompressionReferenceStress = 160.0e6;
// Linearised tension a step keeps, as a fraction of A * kCompressionReferenceStress.
constexpr double kTensionMargin = 1.0e-3;

enum Term {
    kDisplacementNorm = 0,
    kMaxDisplacement,
    kForceUniformity,
    kTermCount
};

using TermScales = std::array<double, kTermCount>;

const Service::ObjectiveConfig& termConfig(const Service::Options& options, int term) {
    switch (term) {
    case kDisplacementNorm:
        return options.displacementNorm;
    case kMaxDisplacement:
        return options.maxDisplacement;
    default:
        return options.forceUniformity;
    }
}

QString termName(int term) {
    switch (term) {
    case kDisplacementNorm:
        return QStringLiteral("整体变形");
    case kMaxDisplacement:
        return QStringLiteral("最大位移");
    default:
        return QStringLiteral("索力均匀性");
    }
}

double termValue(const Service::ObjectiveValues& values, int term) {
    switch (term) {
    case kDisplacementNorm:
        return values.displacementNorm;
    case kMaxDisplacement:
        return values.maxDisplacement;
    default:
        return values.forceUniformity;
    }
}

bool displacementObjectives(const Service::Options& options) {
    return opt::objectiveActive(options.displacementNorm) || opt::objectiveActive(options.maxDisplacement);
}

// Load cases are solved for the displacement terms and the tension constraint only.
bool needsStaticCases(const Service::Options& options) {
    return displacementObjectives(options) || options.keepCableTension;
}

QJsonObject objectiveValuesToJson(const Service::ObjectiveValues& values) {
    QJsonObject object;
    object.insert(QStringLiteral("displacementNorm"), values.displacementNorm);
    object.insert(QStringLiteral("maxDisplacement"), values.maxDisplacement);
    object.insert(QStringLiteral("forceUniformity"), values.forceUniformity);
    return object;
}

std::optional<double> initialStrainForElement(const gt::model::GuiModel& model, const gt::model::Element& element) {
    if (element.analysisType != 1) {
        return std::nullopt;
    }
    const double currentLength = model.sequenceLengthPrecise(element.subnodeIds);
    const double initialStrain = gt::model::initialStrainFromRestLength(currentLength, element.restLength);
    if (!std::isfinite(initialStrain) || initialStrain <= -1.0) {
        return std::nullopt;
    }
    return initialStrain;
}

bool isCable(const gt::model::Element& element) {
    return gt::model::isLineElement(element) && gt::model::isCableRole(element.role);
}

bool isSingleNode(const gt::model::GeneralizedNode& node) {
    return node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0;
}

// The subnodes the shape variables move: their single subnodes and every subnode of their bodies.
std::set<int> variableSubnodeIds(const gt::model::GuiModel& model, const std::vector<Service::ShapeVariable>& variables) {
    std::set<int> ids;
    for (const Service::ShapeVariable& variable : variables) {
        for (const Service::VariableTerm& term : variable.terms) {
            if (term.nodeId <= 0) {
                ids.insert(term.subnodeId);
            } else if (const gt::model::GeneralizedNode* node = model.findGeneralizedNode(term.nodeId)) {
                for (const gt::model::Subnode& subnode : node->subnodes) {
                    ids.insert(subnode.id);
                }
            }
        }
    }
    return ids;
}

// Initial strains of the type1 line elements attached to a moved subnode.
std::unordered_map<int, double> affectedType1InitialStrains(const gt::model::GuiModel& model,
                                                            const std::set<int>& movedSubnodeIds) {
    std::unordered_map<int, double> values;
    if (movedSubnodeIds.empty()) {
        return values;
    }
    for (const gt::model::Element& element : model.elements()) {
        if (!gt::model::isLineElement(element) || element.analysisType != 1) {
            continue;
        }
        const bool touchesMovedSubnode =
            std::any_of(element.subnodeIds.begin(), element.subnodeIds.end(), [&](int subnodeId) {
                return movedSubnodeIds.find(subnodeId) != movedSubnodeIds.end();
            });
        if (!touchesMovedSubnode) {
            continue;
        }
        const std::optional<double> initialStrain = initialStrainForElement(model, element);
        if (initialStrain.has_value()) {
            values[element.id] = *initialStrain;
        }
    }
    return values;
}

bool refreshType1RestLengths(gt::model::GuiModel& model,
                             const std::unordered_map<int, double>& initialStrains,
                             QString* errorMessage) {
    for (const auto& [elementId, initialStrain] : initialStrains) {
        const gt::model::Element* element = model.findElement(elementId);
        if (element == nullptr || !gt::model::isLineElement(*element) || element->analysisType != 1) {
            continue;
        }
        const double currentLength = model.sequenceLengthPrecise(element->subnodeIds);
        const double restLength = gt::model::restLengthFromInitialStrain(currentLength, initialStrain);
        if (!(restLength > 0.0) || !std::isfinite(restLength)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Cannot preserve initialStrain for line element %1.").arg(elementId);
            }
            return false;
        }
        if (!model.updateElement(element->id,
                                 element->analysisType,
                                 element->role,
                                 element->stiffness,
                                 restLength,
                                 element->forceValue,
                                 element->rhoOverE)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to refresh restLength for line element %1.").arg(elementId);
            }
            return false;
        }
    }
    return true;
}

// Shifts the stress-free reference ends of the beams attached to moved subnodes
// by the subnodes' increments, so a moved beam keeps its strain state just as a
// type1 element keeps its initial strain. The sensitivity analysis assumes the same.
bool shiftBeamReferences(gt::model::GuiModel& model,
                         const std::map<int, Vector3>& increments,
                         QString* errorMessage) {
    struct ReferenceUpdate {
        int beamId = 0;
        Vector3 start = Vector3::Zero();
        Vector3 end = Vector3::Zero();
    };
    std::vector<ReferenceUpdate> updates;
    for (const gt::model::BeamElement& beam : model.beamElements()) {
        const auto startIt = increments.find(beam.startSubnodeId);
        const auto endIt = increments.find(beam.endSubnodeId);
        if (startIt == increments.end() && endIt == increments.end()) {
            continue;
        }
        updates.push_back({beam.id,
                           beam.referenceStart + (startIt != increments.end() ? startIt->second : Vector3::Zero()),
                           beam.referenceEnd + (endIt != increments.end() ? endIt->second : Vector3::Zero())});
    }
    for (const ReferenceUpdate& update : updates) {
        if (!model.setBeamElementReferenceGeometry(update.beamId, update.start, update.end)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to move the reference geometry of beam %1.").arg(update.beamId);
            }
            return false;
        }
    }
    return true;
}

bool isSupport(const gt::model::Constraint& constraint) {
    return constraint.type.trimmed().compare(QStringLiteral("support"), Qt::CaseInsensitive) == 0;
}

// A support pins its subnode at an absolute coordinate, so a moved support subnode
// takes its support along; the sensitivity analysis moves the target with the node too.
bool shiftSupportTargets(gt::model::GuiModel& model,
                         const std::map<int, Vector3>& increments,
                         QString* errorMessage) {
    std::vector<gt::model::Constraint> moved;
    for (const gt::model::Constraint& constraint : model.constraints()) {
        if (!isSupport(constraint) || constraint.subnodeIds.empty()) {
            continue;
        }
        const auto increment = increments.find(constraint.subnodeIds.front());
        if (increment != increments.end()) {
            gt::model::Constraint shifted = constraint;
            shifted.precisePrescribedTranslation += increment->second;
            moved.push_back(std::move(shifted));
        }
    }
    for (const gt::model::Constraint& constraint : moved) {
        if (!model.updateSupportConstraint(constraint.id,
                                           constraint.subnodeIds.front(),
                                           constraint.fixedTranslations,
                                           constraint.precisePrescribedTranslation,
                                           constraint.fixedRotations,
                                           constraint.precisePrescribedRotation)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to move support %1 with its subnode.").arg(constraint.id);
            }
            return false;
        }
    }
    return true;
}

// Moves subnodes to `coords` and translates whole bodies by `bodyOffsets` (node
// id -> offset, mesh included) in double precision, keeps the initial strains of
// the attached type1 elements and moves the attached beams' reference ends and
// supports with them.
bool setSubnodeCoordinates(gt::model::GuiModel& model,
                           const std::map<int, Vector3>& coords,
                           const std::map<int, Vector3>& bodyOffsets,
                           const std::unordered_map<int, double>& type1InitialStrains,
                           QString* errorMessage) {
    std::map<int, Vector3> increments;
    for (const auto& [nodeId, offset] : bodyOffsets) {
        const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
        if (node == nullptr) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Node %1 was not found.").arg(nodeId);
            }
            return false;
        }
        if (offset.isZero(0.0)) {
            continue;
        }
        for (const gt::model::Subnode& subnode : node->subnodes) {
            increments.emplace(subnode.id, offset);
        }
        if (!model.translateGeneralizedNodePrecise(nodeId, offset)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to move node %1.").arg(nodeId);
            }
            return false;
        }
    }
    for (const auto& [subnodeId, coord] : coords) {
        const gt::model::Subnode* subnode = model.findSubnode(subnodeId);
        if (subnode == nullptr) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Subnode %1 was not found.").arg(subnodeId);
            }
            return false;
        }
        const Vector3 increment = coord - subnode->preciseLocalCoord;
        if (!model.updateSubnode(subnodeId, subnode->name, coord, subnode->active)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to update subnode %1.").arg(subnodeId);
            }
            return false;
        }
        if (!increment.isZero(0.0)) {
            increments.emplace(subnodeId, increment);
        }
    }
    return refreshType1RestLengths(model, type1InitialStrains, errorMessage)
        && shiftBeamReferences(model, increments, errorMessage) && shiftSupportTargets(model, increments, errorMessage);
}

bool setInitialStrain(gt::model::GuiModel& model, int elementId, double initialStrain, QString* errorMessage) {
    gt::model::LineElementBatchUpdate update;
    update.overwriteInitialStrain = true;
    update.initialStrain = initialStrain;
    int failed = 0;
    if (!std::isfinite(initialStrain) || initialStrain <= -1.0
        || model.updateLineElementsBatch({elementId}, update, &failed) <= 0 || failed > 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Invalid initial strain %1 for line element %2.")
                                .arg(initialStrain, 0, 'g', 6)
                                .arg(elementId);
        }
        return false;
    }
    return true;
}

// The support pinning `subnodeId`, if any.
const gt::model::Constraint* supportOfSubnode(const gt::model::GuiModel& model, int subnodeId) {
    for (const gt::model::Constraint& constraint : model.constraints()) {
        if (isSupport(constraint) && !constraint.subnodeIds.empty() && constraint.subnodeIds.front() == subnodeId) {
            return &constraint;
        }
    }
    return nullptr;
}

double resultResidualRms(const FormFindingResult& result) {
    if (!result.output.history.empty()) {
        return opt::finiteOrZero(result.output.history.back().residualNorm);
    }
    return result.residual.size() > 0 ? residualRmsNorm(result.residual) : 0.0;
}

void emitMonitorSnapshot(const Service::Options& options, Service::MonitorSnapshot snapshot) {
    if (options.monitorCallback) {
        options.monitorCallback(snapshot);
    }
}

bool stopRequested(const Service::Options& options) {
    return options.stopRequestedCallback && options.stopRequestedCallback();
}

bool runSolve(const gt::model::GuiModel& model,
              const FormFindingOptions& baseOptions,
              const std::vector<Service::LoadCase::LoadFactor>& loadFactors,
              const Service::Options& optimizationOptions,
              int optimizationIteration,
              const QString& solveName,
              const Vector& initialGuess,
              FormFindingResult* result,
              QString* errorMessage) {
    if (result == nullptr) {
        return false;
    }
    FormFindingOptions options = baseOptions;
    options.activeLoadGroupIds.clear();
    options.loadGroupFactors.clear();
    for (const Service::LoadCase::LoadFactor& loadFactor : loadFactors) {
        options.activeLoadGroupIds.push_back(loadFactor.loadGroupId);
        options.loadGroupFactors.push_back({loadFactor.loadGroupId, loadFactor.factor});
    }
    options.considerLoads = !options.activeLoadGroupIds.empty();
    options.initialGuess = initialGuess;
    std::vector<FormFindingIteration> convergenceHistory;
    options.iterationCallback = [&optimizationOptions, optimizationIteration, solveName, &convergenceHistory](
                                    const FormFindingIteration& iteration) {
        convergenceHistory.push_back(iteration);
        if (optimizationOptions.monitorCallback) {
            Service::MonitorSnapshot snapshot;
            snapshot.phase = QStringLiteral("solve_iteration");
            snapshot.iteration = optimizationIteration;
            snapshot.solveName = solveName;
            snapshot.message = QStringLiteral("%1：求解迭代 %2，残差 %3")
                                   .arg(solveName)
                                   .arg(iteration.iteration)
                                   .arg(iteration.residualNorm, 0, 'e', 3);
            snapshot.convergenceHistory = convergenceHistory;
            optimizationOptions.monitorCallback(snapshot);
        }
        return stopRequested(optimizationOptions);
    };
    options.stageCallback = {};
    options.lmxWeakTrialCallback = {};
    // Optimization compares evaluations on one fixed discretization.
    options.remeshMembranesBetweenHomotopyStages = false;
    try {
        *result = FormFindingService::run(model, options);
    } catch (const std::exception& ex) {
        if (errorMessage != nullptr) {
            *errorMessage = gt::util::decodeExceptionText(ex.what());
        }
        return false;
    } catch (...) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Unknown structural optimization solve failure.");
        }
        return false;
    }
    if (result->exitFlag <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("%1. Exit flag %2 | iterations %3/%4 | RMS residual %5.")
                                .arg(result->exitFlag == -2 ? QStringLiteral("Solve stopped by user")
                                                            : QStringLiteral("Solve did not converge"))
                                .arg(result->exitFlag)
                                .arg(result->output.iterations)
                                .arg(options.maxIterations)
                                .arg(resultResidualRms(*result), 0, 'e', 3);
        }
        return false;
    }
    if (optimizationOptions.monitorCallback) {
        Service::MonitorSnapshot snapshot;
        snapshot.phase = QStringLiteral("solve_complete");
        snapshot.iteration = optimizationIteration;
        snapshot.solveName = solveName;
        snapshot.message = QStringLiteral("%1：求解完成，迭代 %2，残差 %3")
                               .arg(solveName)
                               .arg(result->output.iterations)
                               .arg(resultResidualRms(*result), 0, 'e', 3);
        snapshot.convergenceHistory = convergenceHistory;
        optimizationOptions.monitorCallback(snapshot);
    }
    return true;
}

QString componentName(int component) {
    if (component == 0) {
        return QStringLiteral("x");
    }
    if (component == 1) {
        return QStringLiteral("y");
    }
    return QStringLiteral("z");
}

int componentIndex(const QString& component) {
    const QString value = component.trimmed().toLower();
    if (value == QStringLiteral("x")) {
        return 0;
    }
    if (value == QStringLiteral("y")) {
        return 1;
    }
    if (value == QStringLiteral("z")) {
        return 2;
    }
    return -1;
}

// A subnode coordinate, or with nodeId > 0 the translation of a whole body.
struct CoordinateParameter {
    int subnodeId = 0;
    int component = 0;
    int nodeId = 0;
};

// Shape variables -> subnode coordinates and body translations: parameter = baseline + b * values.
struct ShapeMapping {
    std::vector<CoordinateParameter> coordinateParameters;
    Matrix b;
};

// (node id, subnode id, component) of the parameter a term moves.
std::tuple<int, int, int> coordinateKey(const Service::VariableTerm& term, int component) {
    return term.nodeId > 0 ? std::tuple<int, int, int>(term.nodeId, 0, component)
                           : std::tuple<int, int, int>(0, term.subnodeId, component);
}

ShapeMapping buildShapeMapping(const std::vector<Service::ShapeVariable>& variables) {
    std::map<std::tuple<int, int, int>, int> rowByCoordinate;
    for (const Service::ShapeVariable& variable : variables) {
        for (const Service::VariableTerm& term : variable.terms) {
            for (int component = 0; component < 3; ++component) {
                if (std::abs(term.direction(component) * term.coefficient) <= 0.0) {
                    continue;
                }
                const auto key = coordinateKey(term, component);
                if (!rowByCoordinate.contains(key)) {
                    const int row = static_cast<int>(rowByCoordinate.size());
                    rowByCoordinate.emplace(key, row);
                }
            }
        }
    }
    ShapeMapping mapping;
    mapping.coordinateParameters.resize(rowByCoordinate.size());
    for (const auto& [key, row] : rowByCoordinate) {
        mapping.coordinateParameters[static_cast<std::size_t>(row)] =
            CoordinateParameter{std::get<1>(key), std::get<2>(key), std::get<0>(key)};
    }
    mapping.b = Matrix::Zero(static_cast<int>(mapping.coordinateParameters.size()),
                             static_cast<int>(variables.size()));
    for (int col = 0; col < static_cast<int>(variables.size()); ++col) {
        for (const Service::VariableTerm& term : variables[static_cast<std::size_t>(col)].terms) {
            for (int component = 0; component < 3; ++component) {
                const double value = term.direction(component) * term.coefficient;
                if (std::abs(value) <= 0.0) {
                    continue;
                }
                const auto it = rowByCoordinate.find(coordinateKey(term, component));
                if (it != rowByCoordinate.end()) {
                    mapping.b(it->second, col) += value;
                }
            }
        }
    }
    return mapping;
}

// Fixed data shared by every evaluation of one run.
struct RunContext {
    const gt::model::GuiModel* baselineModel = nullptr;
    // Variables: shape offsets (m) first, then group prestress (N).
    int shapeCount = 0;
    std::vector<QString> names;
    Vector lower;
    Vector upper;
    Vector range;
    Vector start;
    ShapeMapping mapping;
    std::set<int> movedSubnodeIds;
    // Baseline initial strains of the type1 elements attached to moved subnodes.
    std::unordered_map<int, double> type1InitialStrains;
    std::vector<QString> groupNames;
    // Members of every prestress group in parameter order, with their group and EA.
    std::vector<int> memberIds;
    std::vector<int> memberGroups;
    std::vector<double> memberStiffness;
    std::vector<int> cableIds;
    std::vector<int> uniformityIds;
    std::vector<SensitivityParameter> parameters;
    std::vector<Service::LoadCase> loadCases;
    TermScales scales{};

    int variableCount() const {
        return static_cast<int>(names.size());
    }
    int groupCount() const {
        return variableCount() - shapeCount;
    }
};

// The design model of variable values `x`: the baseline with the shape
// offsets applied and every group member carrying its group's prestress.
bool makeDesignModel(const RunContext& context, const Vector& x, gt::model::GuiModel* model, QString* errorMessage) {
    *model = *context.baselineModel;
    if (context.shapeCount > 0) {
        std::map<int, Vector3> coords;
        std::map<int, Vector3> bodyOffsets;
        for (int row = 0; row < static_cast<int>(context.mapping.coordinateParameters.size()); ++row) {
            const CoordinateParameter& parameter = context.mapping.coordinateParameters[static_cast<std::size_t>(row)];
            const double change = context.mapping.b.row(row).dot(x.head(context.shapeCount));
            if (parameter.nodeId > 0) {
                bodyOffsets.try_emplace(parameter.nodeId, Vector3::Zero()).first->second(parameter.component) += change;
                continue;
            }
            auto coord = coords.find(parameter.subnodeId);
            if (coord == coords.end()) {
                const gt::model::Subnode* subnode = model->findSubnode(parameter.subnodeId);
                if (subnode == nullptr) {
                    if (errorMessage != nullptr) {
                        *errorMessage = QStringLiteral("Subnode %1 was not found.").arg(parameter.subnodeId);
                    }
                    return false;
                }
                coord = coords.emplace(parameter.subnodeId, subnode->preciseLocalCoord).first;
            }
            coord->second(parameter.component) += change;
        }
        if (!setSubnodeCoordinates(*model, coords, bodyOffsets, context.type1InitialStrains, errorMessage)) {
            return false;
        }
    }
    for (int idx = 0; idx < static_cast<int>(context.memberIds.size()); ++idx) {
        const double prestress = x(context.shapeCount + context.memberGroups[static_cast<std::size_t>(idx)]);
        if (!setInitialStrain(*model,
                              context.memberIds[static_cast<std::size_t>(idx)],
                              prestress / context.memberStiffness[static_cast<std::size_t>(idx)],
                              errorMessage)) {
            return false;
        }
    }
    return true;
}

std::vector<Service::MonitorVariable> monitorVariables(const RunContext& context, const Vector& x) {
    std::vector<Service::MonitorVariable> items;
    items.reserve(context.names.size());
    for (int idx = 0; idx < context.variableCount(); ++idx) {
        items.push_back({context.names[static_cast<std::size_t>(idx)],
                         idx >= context.shapeCount,
                         x(idx),
                         context.lower(idx),
                         context.upper(idx)});
    }
    return items;
}

std::vector<Service::MonitorObjective> monitorObjectives(const Service::Options& options,
                                                         const Service::ObjectiveValues& values) {
    std::vector<Service::MonitorObjective> items;
    for (int term = 0; term < kTermCount; ++term) {
        const Service::ObjectiveConfig& config = termConfig(options, term);
        if (!opt::objectiveActive(config)) {
            continue;
        }
        items.push_back({termName(term), config.weight, config.limit, config.hasLimit, termValue(values, term)});
    }
    return items;
}

struct CompressedCable {
    int loadCase = 0;
    int id = 0;
    double force = 0.0;
    // Force giving a unit compression measure (A * reference stress).
    double reference = 1.0;
};

double compressionReference(const gt::model::GuiModel& model, int cableId) {
    const gt::model::Element* element = model.findElement(cableId);
    return element != nullptr && element->area > kEpsilon ? element->area * kCompressionReferenceStress : 1.0;
}

// A cable's force in one load case over its compression reference, and the
// gradient of that ratio over the variables scaled by their bound ranges.
struct TensionRow {
    double value = 0.0;
    Vector gradient;
};

struct Evaluation {
    bool ok = false;
    QString message;
    Vector values;
    gt::model::GuiModel designModel;
    gt::model::GuiModel equilibriumModel;
    FormFindingResult formResult;
    std::vector<FormFindingResult> staticResults;
    // Form-found forces of the uniformity elements that have solver rows.
    std::vector<std::pair<int, double>> uniformityForces;
    std::vector<CompressedCable> compressedCables;
    double compressionMeasure = 0.0;
    Service::ObjectiveValues objectives;
    int maxDisplacementCase = -1;
    int maxDisplacementSubnodeId = 0;
    double score = std::numeric_limits<double>::infinity();
    bool feasible = true;
};

double changePenalty(const RunContext& context, const Vector& x) {
    return kChangePenalty * ((x - context.start).cwiseQuotient(context.range)).squaredNorm();
}

void scoreEvaluation(const Service::Options& options, const RunContext& context, Evaluation* evaluation) {
    double score = changePenalty(context, evaluation->values);
    bool feasible = true;
    for (int term = 0; term < kTermCount; ++term) {
        const Service::ObjectiveConfig& config = termConfig(options, term);
        const double value = termValue(evaluation->objectives, term);
        score += opt::objectiveScore(config, context.scales[static_cast<std::size_t>(term)], value);
        feasible = feasible && !opt::limitViolated(config, value);
    }
    if (options.keepCableTension && !evaluation->compressedCables.empty()) {
        feasible = false;
        score += opt::kViolationPenalty * evaluation->compressionMeasure;
    }
    evaluation->score = std::isfinite(score) ? score : std::numeric_limits<double>::infinity();
    evaluation->feasible = feasible;
}

Evaluation evaluateState(const RunContext& context,
                         const Service::Options& options,
                         const Vector& x,
                         int optimizationIteration,
                         const Vector& formWarmStart) {
    Evaluation evaluation;
    evaluation.values = x;
    QString error;
    if (!makeDesignModel(context, x, &evaluation.designModel, &error)) {
        evaluation.message = error;
        return evaluation;
    }
    gt::model::GuiModel model = evaluation.designModel;
    if (!runSolve(model,
                  options.formFindingOptions,
                  {},
                  options,
                  optimizationIteration,
                  QStringLiteral("基准平衡"),
                  formWarmStart,
                  &evaluation.formResult,
                  &error)) {
        evaluation.message = QStringLiteral("Form finding failed: %1").arg(error);
        return evaluation;
    }
    if (!gt::model::FormFindingResultApplier::apply(model, evaluation.formResult, &error)) {
        evaluation.message = QStringLiteral("Failed to apply form-finding result: %1").arg(error);
        return evaluation;
    }
    evaluation.equilibriumModel = model;
    if (opt::objectiveActive(options.forceUniformity)) {
        evaluation.uniformityForces = opt::solverLineForces(evaluation.formResult, context.uniformityIds);
        evaluation.objectives.forceUniformity = opt::forceSpread(evaluation.uniformityForces);
    }

    double displacementSquares = 0.0;
    for (int caseIndex = 0; caseIndex < static_cast<int>(context.loadCases.size()); ++caseIndex) {
        const Service::LoadCase& loadCase = context.loadCases[static_cast<std::size_t>(caseIndex)];
        FormFindingResult staticResult;
        // The cases are applied in order, like construction stages: each solves the
        // design model under its own total loads, continuing from the previous case's
        // state (the first from the no-load equilibrium). Rest lengths, beam references
        // and supports are those of the design, so this is the loaded state of the
        // prestressed structure, and its sensitivity refers to the design geometry the
        // shape variables move. Linearising on the equilibrium model instead takes the
        // rest-length changes of a moved node's members from the equilibrium geometry
        // and strains. Those differ from the design's by only ~0.1 %, but a node moved
        // with its members' strains kept changes their rest lengths almost compatibly:
        // the large member terms nearly cancel and the gradient is their small
        // remainder, so it came out 17 % off on 小网架.
        const Vector& startState =
            evaluation.staticResults.empty() ? evaluation.formResult.solution : evaluation.staticResults.back().solution;
        if (!runSolve(evaluation.designModel,
                      options.staticOptions,
                      loadCase.loadFactors,
                      options,
                      optimizationIteration,
                      loadCase.name.trimmed().isEmpty()
                          ? QStringLiteral("静力工况")
                          : QStringLiteral("静力工况：%1").arg(loadCase.name),
                      startState,
                      &staticResult,
                      &error)) {
            evaluation.message = QStringLiteral("Static load case %1 failed: %2")
                                     .arg(loadCase.name.isEmpty() ? QStringLiteral("(unnamed)") : loadCase.name,
                                          error);
            return evaluation;
        }
        // Displacements are measured from the design geometry.
        for (const auto& [subnodeId, coord] : staticResult.solvedSubnodeCoords) {
            const gt::model::Subnode* design = evaluation.designModel.findSubnode(subnodeId);
            if (design == nullptr) {
                continue;
            }
            const double displacement = (coord - design->preciseLocalCoord).norm();
            if (!std::isfinite(displacement)) {
                continue;
            }
            displacementSquares += displacement * displacement;
            if (displacement > evaluation.objectives.maxDisplacement) {
                evaluation.objectives.maxDisplacement = displacement;
                evaluation.maxDisplacementSubnodeId = subnodeId;
                evaluation.maxDisplacementCase = caseIndex;
            }
        }
        if (options.keepCableTension) {
            const opt::MemberForces forces(staticResult);
            for (int cableId : context.cableIds) {
                const double force = forces.line(cableId);
                if (force < -kEpsilon) {
                    CompressedCable compressed;
                    compressed.loadCase = caseIndex;
                    compressed.id = cableId;
                    compressed.force = force;
                    compressed.reference = compressionReference(model, cableId);
                    evaluation.compressionMeasure += -force / compressed.reference;
                    evaluation.compressedCables.push_back(compressed);
                }
            }
        }
        evaluation.staticResults.push_back(std::move(staticResult));
    }
    evaluation.objectives.displacementNorm = std::sqrt(displacementSquares);
    evaluation.ok = true;
    evaluation.message = QStringLiteral("State evaluated.");
    return evaluation;
}

// Linearised responses of one solve over the variables (physical units).
struct Linearisation {
    bool valid = false;
    Matrix jacobian;
    Vector values;
    std::unordered_map<int, int> lineRows;
    std::unordered_map<int, std::array<int, 3>> displacementRows;
};

// d parameter / d variable: coordinates follow the shape variables, member
// strains 1/EA of their group's prestress. Every solve is made on the design
// model, so the parameters are the design geometry and strains themselves.
Matrix parameterMap(const RunContext& context) {
    const int coordinateCount = static_cast<int>(context.mapping.coordinateParameters.size());
    const int memberCount = static_cast<int>(context.memberIds.size());
    Matrix map = Matrix::Zero(coordinateCount + memberCount, context.variableCount());
    if (coordinateCount > 0) {
        map.topLeftCorner(coordinateCount, context.shapeCount) = context.mapping.b;
    }
    for (int idx = 0; idx < memberCount; ++idx) {
        map(coordinateCount + idx, context.shapeCount + context.memberGroups[static_cast<std::size_t>(idx)]) =
            1.0 / context.memberStiffness[static_cast<std::size_t>(idx)];
    }
    return map;
}

Linearisation analyzeSolve(const FormFindingResult& solve,
                           const std::vector<SensitivityResponse>& responses,
                           const Evaluation& evaluation,
                           const Service::Options& options,
                           const RunContext& context,
                           int optimizationIteration,
                           const QString& label,
                           const std::vector<Service::Iteration>& iterations,
                           std::vector<QString>* warnings) {
    Linearisation linearisation;
    if (responses.empty() || context.parameters.empty()) {
        return linearisation;
    }
    Service::MonitorSnapshot sensitivityStart;
    sensitivityStart.phase = QStringLiteral("sensitivity_start");
    sensitivityStart.iteration = optimizationIteration;
    sensitivityStart.message = QStringLiteral("第 %1 轮正在计算%2灵敏度矩阵：%3 个参数，%4 个响应。")
                                   .arg(optimizationIteration)
                                   .arg(label)
                                   .arg(static_cast<int>(context.parameters.size()))
                                   .arg(static_cast<int>(responses.size()));
    sensitivityStart.variables = monitorVariables(context, evaluation.values);
    sensitivityStart.objectives = monitorObjectives(options, evaluation.objectives);
    sensitivityStart.iterations = iterations;
    emitMonitorSnapshot(options, std::move(sensitivityStart));

    // Every solve has its own tangent, so no factorization is shared.
    SensitivityOptions sensitivityOptions;
    sensitivityOptions.useSparseSolve = options.useSparseSensitivitySolve;
    const SensitivityResult analyzed =
        SensitivityAnalysisService::analyze(solve, context.parameters, responses, sensitivityOptions);

    Service::MonitorSnapshot sensitivityDone;
    sensitivityDone.phase = QStringLiteral("sensitivity_complete");
    sensitivityDone.iteration = optimizationIteration;
    sensitivityDone.message =
        analyzed.success
            ? QStringLiteral("第 %1 轮%2灵敏度矩阵计算完成：%3 x %4。")
                  .arg(optimizationIteration)
                  .arg(label)
                  .arg(analyzed.responseSensitivity.rows())
                  .arg(analyzed.responseSensitivity.cols())
            : QStringLiteral("第 %1 轮%2灵敏度矩阵计算失败，继续检查其他目标。").arg(optimizationIteration).arg(label);
    sensitivityDone.variables = monitorVariables(context, evaluation.values);
    sensitivityDone.objectives = monitorObjectives(options, evaluation.objectives);
    sensitivityDone.iterations = iterations;
    emitMonitorSnapshot(options, std::move(sensitivityDone));
    if (warnings != nullptr) {
        warnings->insert(warnings->end(), analyzed.warnings.begin(), analyzed.warnings.end());
    }
    if (!analyzed.success
        || analyzed.responseSensitivity.cols() != static_cast<int>(context.parameters.size())
        || analyzed.responseSensitivity.rows() != static_cast<int>(analyzed.responses.size())
        || analyzed.baseResponses.size() != analyzed.responseSensitivity.rows()) {
        return linearisation;
    }
    linearisation.jacobian = analyzed.responseSensitivity * parameterMap(context);
    // Displacements are measured from the solve's reference, the design geometry.
    linearisation.values = analyzed.baseResponses;
    for (int row = 0; row < static_cast<int>(analyzed.responses.size()); ++row) {
        const SensitivityResponse& response = analyzed.responses[static_cast<std::size_t>(row)];
        const QString kind = response.kind.trimmed().toLower();
        if (kind == QStringLiteral("subnodedisplacement")) {
            const int component = componentIndex(response.component);
            if (component < 0) {
                continue;
            }
            auto [it, inserted] =
                linearisation.displacementRows.try_emplace(response.targetId, std::array<int, 3>{-1, -1, -1});
            it->second[static_cast<std::size_t>(component)] = row;
        } else if (kind == QStringLiteral("internalforce")) {
            linearisation.lineRows.emplace(response.targetId, row);
        }
    }
    linearisation.valid = true;
    return linearisation;
}

int lineRow(const Linearisation& linearisation, int elementId) {
    const auto it = linearisation.lineRows.find(elementId);
    return it != linearisation.lineRows.end() ? it->second : -1;
}

// Gauss-Newton model of the score over the variables scaled by their bound
// ranges (x~ = x / range), including the change penalty. With keepCableTension,
// `tensionRows` receives every cable's linearised force in every load case.
opt::GaussNewtonModel buildModel(const Evaluation& evaluation,
                                 const Service::Options& options,
                                 const RunContext& context,
                                 int optimizationIteration,
                                 const std::vector<Service::Iteration>& iterations,
                                 std::vector<QString>* warnings,
                                 std::vector<TensionRow>* tensionRows = nullptr) {
    const int n = context.variableCount();
    opt::GaussNewtonModel model(n);
    auto slopeOf = [&](int term) {
        return opt::objectiveSlope(termConfig(options, term),
                                   context.scales[static_cast<std::size_t>(term)],
                                   termValue(evaluation.objectives, term));
    };

    // Force spread of the form-found state (no loads).
    const double uniformitySlope = slopeOf(kForceUniformity);
    if (uniformitySlope > 0.0 && evaluation.uniformityForces.size() >= 2) {
        std::vector<SensitivityResponse> responses;
        for (const auto& [elementId, force] : evaluation.uniformityForces) {
            responses.push_back({QStringLiteral("internalForce"), elementId, QString()});
        }
        const Linearisation form = analyzeSolve(evaluation.formResult, responses, evaluation, options, context,
                                                optimizationIteration, QStringLiteral("找形索力"), iterations, warnings);
        if (form.valid) {
            const int count = static_cast<int>(evaluation.uniformityForces.size());
            Matrix forceGradients(count, n);
            bool complete = true;
            for (int idx = 0; idx < count && complete; ++idx) {
                const int row = lineRow(form, evaluation.uniformityForces[static_cast<std::size_t>(idx)].first);
                complete = row >= 0;
                if (complete) {
                    forceGradients.row(idx) = form.jacobian.row(row);
                }
            }
            if (complete) {
                opt::addForceSpreadTerm(&model, evaluation.uniformityForces, forceGradients, uniformitySlope);
            }
        }
    }

    // Deformation norm = ||u|| over every node and load case; the maximum
    // displacement linearises its governing node; compressed cables the
    // tension penalty.
    const double normSlope = slopeOf(kDisplacementNorm);
    const double maxSlope = slopeOf(kMaxDisplacement);
    std::vector<Linearisation> cases(evaluation.staticResults.size());
    for (int caseIndex = 0; caseIndex < static_cast<int>(evaluation.staticResults.size()); ++caseIndex) {
        const FormFindingResult& staticResult = evaluation.staticResults[static_cast<std::size_t>(caseIndex)];
        const bool governingCase = maxSlope > 0.0 && caseIndex == evaluation.maxDisplacementCase;
        std::vector<SensitivityResponse> responses;
        for (const auto& [subnodeId, coord] : staticResult.solvedSubnodeCoords) {
            if (normSlope > 0.0 || (governingCase && subnodeId == evaluation.maxDisplacementSubnodeId)) {
                for (const QString& component : {QStringLiteral("x"), QStringLiteral("y"), QStringLiteral("z")}) {
                    responses.push_back({QStringLiteral("subnodeDisplacement"), subnodeId, component});
                }
            }
        }
        // Every cable's force when tension is kept: the step holds them in tension to
        // first order, and compressed ones also enter the penalty. Only members with
        // solver rows: one unbindable response fails the whole analysis.
        if (options.keepCableTension) {
            for (const auto& [elementId, force] : opt::solverLineForces(staticResult, context.cableIds)) {
                responses.push_back({QStringLiteral("internalForce"), elementId, QString()});
            }
        }
        if (!responses.empty()) {
            cases[static_cast<std::size_t>(caseIndex)] =
                analyzeSolve(staticResult, responses, evaluation, options, context, optimizationIteration,
                             QStringLiteral("静力响应"), iterations, warnings);
        }
    }

    if (normSlope > 0.0) {
        std::vector<std::pair<const Linearisation*, int>> rows;
        for (const Linearisation& linearisation : cases) {
            if (!linearisation.valid) {
                continue;
            }
            for (const auto& [subnodeId, componentRows] : linearisation.displacementRows) {
                for (int row : componentRows) {
                    if (row >= 0) {
                        rows.emplace_back(&linearisation, row);
                    }
                }
            }
        }
        if (!rows.empty()) {
            Matrix jacobian(static_cast<int>(rows.size()), n);
            Vector residual(static_cast<int>(rows.size()));
            for (int idx = 0; idx < static_cast<int>(rows.size()); ++idx) {
                const auto& [linearisation, row] = rows[static_cast<std::size_t>(idx)];
                jacobian.row(idx) = linearisation->jacobian.row(row);
                residual(idx) = linearisation->values(row);
            }
            model.addTerm(jacobian, residual, normSlope);
        }
    }
    if (maxSlope > 0.0 && evaluation.maxDisplacementCase >= 0
        && evaluation.maxDisplacementCase < static_cast<int>(cases.size())) {
        const Linearisation& linearisation = cases[static_cast<std::size_t>(evaluation.maxDisplacementCase)];
        const auto it = linearisation.displacementRows.find(evaluation.maxDisplacementSubnodeId);
        if (linearisation.valid && it != linearisation.displacementRows.end()
            && std::all_of(it->second.begin(), it->second.end(), [](int row) { return row >= 0; })) {
            Matrix jacobian(3, n);
            Vector residual(3);
            for (int component = 0; component < 3; ++component) {
                const int row = it->second[static_cast<std::size_t>(component)];
                jacobian.row(component) = linearisation.jacobian.row(row);
                residual(component) = linearisation.values(row);
            }
            model.addTerm(jacobian, residual, maxSlope);
        }
    }
    for (const CompressedCable& cable : evaluation.compressedCables) {
        const Linearisation& linearisation = cases[static_cast<std::size_t>(cable.loadCase)];
        const int row = linearisation.valid ? lineRow(linearisation, cable.id) : -1;
        if (row >= 0) {
            model.addScalarTerm(Vector(-linearisation.jacobian.row(row).transpose() / cable.reference),
                                -cable.force / cable.reference,
                                opt::kViolationPenalty);
        }
    }
    if (tensionRows != nullptr && options.keepCableTension) {
        for (const Linearisation& linearisation : cases) {
            if (!linearisation.valid) {
                continue;
            }
            for (int cableId : context.cableIds) {
                const int row = lineRow(linearisation, cableId);
                if (row < 0) {
                    continue;
                }
                const double reference = compressionReference(evaluation.designModel, cableId);
                tensionRows->push_back({linearisation.values(row) / reference,
                                        context.range.cwiseProduct(linearisation.jacobian.row(row).transpose())
                                            / reference});
            }
        }
    }

    // Scale to range units and add the change penalty k * ||(x - x0) / range||^2.
    opt::GaussNewtonModel scaled(n);
    const Vector& range = context.range;
    scaled.hessian = range.asDiagonal() * model.hessian * range.asDiagonal();
    scaled.gradient = range.cwiseProduct(model.gradient)
                      + 2.0 * kChangePenalty * (evaluation.values - context.start).cwiseQuotient(range);
    scaled.hessian.diagonal().array() += 2.0 * kChangePenalty;
    scaled.termCount = model.termCount;
    return scaled;
}

double boundTolerance(const RunContext& context, int idx) {
    return 1.0e-12 * std::max(1.0, context.range(idx));
}

bool atLowerBound(const RunContext& context, const Vector& x, int idx) {
    return x(idx) <= context.lower(idx) + boundTolerance(context, idx);
}

bool atUpperBound(const RunContext& context, const Vector& x, int idx) {
    return x(idx) >= context.upper(idx) - boundTolerance(context, idx);
}

bool blockedByBound(const RunContext& context, const Vector& x, int idx, double descentComponent) {
    return (atLowerBound(context, x, idx) && descentComponent < 0.0)
           || (atUpperBound(context, x, idx) && descentComponent > 0.0);
}

// The Gauss-Newton step over the free variables that keeps every cable's
// linearised force from falling below its target: kTensionMargin of the
// compression reference (0.16 MPa, which absorbs the curvature the
// linearisation misses), or the current value for a cable already below it, so
// a feasible start keeps a feasible model step. A compressed cable is driven
// back to the margin. The rows only hold inside the trust region, so the
// damping is first raised until the free step fits the radius; a row the
// full Gauss-Newton step would break far outside the region must not bend a
// step that stops well before it. Working set: the targets of its rows are
// held as equalities; the most violated predicted row is added, the row with
// the most negative multiplier dropped, until neither happens. A row that
// depends linearly on the working set is skipped. Without the rows the model
// alone does not see a cable going slack, and the line search can only creep
// along that boundary.
Vector constrainedStep(const opt::GaussNewtonModel& model,
                       const std::vector<bool>& freeVariables,
                       const std::vector<TensionRow>& rows,
                       double relativeDamping,
                       double radius) {
    Vector step = opt::gaussNewtonStep(model, freeVariables, relativeDamping);
    if (rows.empty() || step.size() == 0) {
        return step;
    }
    const int n = static_cast<int>(model.gradient.size());
    std::vector<int> freeIndices;
    for (int idx = 0; idx < n; ++idx) {
        if (freeVariables[static_cast<std::size_t>(idx)]) {
            freeIndices.push_back(idx);
        }
    }
    const int m = static_cast<int>(freeIndices.size());
    if (m == 0) {
        return step;
    }
    Matrix hessian(m, m);
    Vector gradient(m);
    double maxDiagonal = 0.0;
    for (int row = 0; row < m; ++row) {
        gradient(row) = model.gradient(freeIndices[static_cast<std::size_t>(row)]);
        for (int col = 0; col < m; ++col) {
            hessian(row, col) =
                model.hessian(freeIndices[static_cast<std::size_t>(row)], freeIndices[static_cast<std::size_t>(col)]);
        }
        maxDiagonal = std::max(maxDiagonal, std::abs(hessian(row, row)));
    }
    double damping = std::max(relativeDamping, 1.0e-14) * std::max(maxDiagonal, 1.0e-300);
    for (int attempt = 0; attempt < 40; ++attempt) {
        Matrix damped = hessian;
        damped.diagonal().array() += damping;
        const Vector free = damped.ldlt().solve(-gradient);
        if (!free.allFinite() || free.cwiseAbs().maxCoeff() <= radius) {
            break;
        }
        damping *= 4.0;
    }
    hessian.diagonal().array() += damping;
    auto freePart = [&](const TensionRow& row) {
        Vector part(m);
        for (int idx = 0; idx < m; ++idx) {
            part(idx) = row.gradient(freeIndices[static_cast<std::size_t>(idx)]);
        }
        return part;
    };
    auto target = [](const TensionRow& row) {
        return row.value > 0.0 ? std::min(kTensionMargin, row.value) : kTensionMargin;
    };

    std::vector<int> working;
    std::vector<bool> skipped(rows.size(), false);
    const int maxPasses = 2 * (static_cast<int>(rows.size()) + m) + 2;
    for (int pass = 0; pass < maxPasses; ++pass) {
        const int w = static_cast<int>(working.size());
        Matrix kkt = Matrix::Zero(m + w, m + w);
        Vector rhs(m + w);
        kkt.topLeftCorner(m, m) = hessian;
        rhs.head(m) = -gradient;
        for (int k = 0; k < w; ++k) {
            const TensionRow& row = rows[static_cast<std::size_t>(working[static_cast<std::size_t>(k)])];
            const Vector part = freePart(row);
            kkt.block(0, m + k, m, 1) = -part;
            kkt.block(m + k, 0, 1, m) = part.transpose();
            rhs(m + k) = target(row) - row.value;
        }
        const Vector solution = kkt.fullPivLu().solve(rhs);
        if (!solution.allFinite()) {
            break;
        }
        for (int idx = 0; idx < m; ++idx) {
            step(freeIndices[static_cast<std::size_t>(idx)]) = solution(idx);
        }
        int worst = -1;
        double worstShortfall = -1.0e-12;
        for (int j = 0; j < static_cast<int>(rows.size()); ++j) {
            if (skipped[static_cast<std::size_t>(j)]
                || std::find(working.begin(), working.end(), j) != working.end()) {
                continue;
            }
            const TensionRow& row = rows[static_cast<std::size_t>(j)];
            const double shortfall = row.value + row.gradient.dot(step) - target(row);
            if (shortfall < worstShortfall) {
                worstShortfall = shortfall;
                worst = j;
            }
        }
        if (worst >= 0) {
            Matrix stacked(m, w + 1);
            for (int k = 0; k < w; ++k) {
                stacked.col(k) = freePart(rows[static_cast<std::size_t>(working[static_cast<std::size_t>(k)])]);
            }
            stacked.col(w) = freePart(rows[static_cast<std::size_t>(worst)]);
            Eigen::ColPivHouseholderQR<Matrix> qr(stacked);
            qr.setThreshold(1.0e-10);
            if (qr.rank() == w + 1) {
                working.push_back(worst);
            } else {
                skipped[static_cast<std::size_t>(worst)] = true;
            }
            continue;
        }
        int drop = -1;
        double mostNegative = -1.0e-12;
        for (int k = 0; k < w; ++k) {
            if (solution(m + k) < mostNegative) {
                mostNegative = solution(m + k);
                drop = k;
            }
        }
        if (drop < 0) {
            break;
        }
        working.erase(working.begin() + drop);
    }
    return step;
}

struct TrialState {
    bool valid = false;
    double alpha = 0.0;
    Evaluation evaluation;
};

// Values moved along the scaled direction `direction` by `alpha` and projected
// onto the bounds.
Vector projectedValues(const RunContext& context, const Vector& x, const Vector& direction, double alpha) {
    Vector values = x + alpha * context.range.cwiseProduct(direction);
    return values.cwiseMax(context.lower).cwiseMin(context.upper);
}

TrialState evaluateTrial(const RunContext& context,
                         const Service::Options& options,
                         int iteration,
                         const Vector& x,
                         const Vector& direction,
                         double alpha,
                         const Vector& formWarmStart,
                         std::vector<Service::Iteration>* iterations,
                         std::vector<QString>* warnings) {
    TrialState trial;
    trial.alpha = alpha;
    if (!std::isfinite(alpha) || alpha <= 0.0) {
        return trial;
    }
    const Vector values = projectedValues(context, x, direction, alpha);
    trial.evaluation = evaluateState(context, options, values, iteration, formWarmStart);
    if (trial.evaluation.ok) {
        scoreEvaluation(options, context, &trial.evaluation);
    } else {
        warnings->push_back(trial.evaluation.message);
    }
    const double maxVariableStep =
        values.size() > 0 ? (values - x).cwiseQuotient(context.range).cwiseAbs().maxCoeff() : 0.0;
    iterations->push_back(Service::Iteration{iteration,
                                             trial.evaluation.score,
                                             alpha,
                                             maxVariableStep,
                                             trial.evaluation.objectives,
                                             trial.evaluation.feasible,
                                             static_cast<int>(trial.evaluation.compressedCables.size())});
    trial.valid = trial.evaluation.ok && std::isfinite(trial.evaluation.score);
    if (trial.valid && options.monitorCallback) {
        Service::MonitorSnapshot snapshot;
        snapshot.phase = QStringLiteral("trial_evaluated");
        snapshot.iteration = iteration;
        snapshot.message = QStringLiteral("第 %1 轮线搜索试探 alpha=%2 完成，目标值 %3。")
                               .arg(iteration)
                               .arg(alpha, 0, 'g', 4)
                               .arg(trial.evaluation.score, 0, 'g', 8);
        snapshot.variables = monitorVariables(context, values);
        snapshot.objectives = monitorObjectives(options, trial.evaluation.objectives);
        snapshot.iterations = *iterations;
        emitMonitorSnapshot(options, std::move(snapshot));
    }
    return trial;
}

// Golden-section search on [0, right] along the projected path, then two
// short backtracking steps.
TrialState searchAlongDirection(const RunContext& context,
                                const Service::Options& options,
                                int iteration,
                                const Vector& x,
                                const Vector& direction,
                                double right,
                                double currentScore,
                                const Vector& formWarmStart,
                                std::vector<Service::Iteration>* iterations,
                                std::vector<QString>* warnings) {
    TrialState best;
    auto consider = [&](TrialState trial) {
        if (trial.valid && (!best.valid || trial.evaluation.score < best.evaluation.score)) {
            best = std::move(trial);
        }
    };
    auto improves = [&]() {
        const double tolerance = 1.0e-12 * std::max(1.0, std::abs(currentScore));
        return best.valid && best.evaluation.score + tolerance < currentScore;
    };
    auto trialAt = [&](double alpha) {
        return evaluateTrial(context, options, iteration, x, direction, alpha, formWarmStart, iterations, warnings);
    };

    const double goldenRatio = (std::sqrt(5.0) - 1.0) * 0.5;
    double left = 0.0;
    double c = right - goldenRatio * (right - left);
    double d = left + goldenRatio * (right - left);
    double cScore = std::numeric_limits<double>::infinity();
    double dScore = std::numeric_limits<double>::infinity();
    bool haveC = false;
    bool haveD = false;
    for (int evaluations = 0; evaluations < kGoldenSearchEvaluations && !stopRequested(options);) {
        if (!haveC) {
            TrialState trial = trialAt(c);
            cScore = trial.valid ? trial.evaluation.score : std::numeric_limits<double>::infinity();
            consider(std::move(trial));
            haveC = true;
            ++evaluations;
        }
        if (!haveD && evaluations < kGoldenSearchEvaluations && !stopRequested(options)) {
            TrialState trial = trialAt(d);
            dScore = trial.valid ? trial.evaluation.score : std::numeric_limits<double>::infinity();
            consider(std::move(trial));
            haveD = true;
            ++evaluations;
        }
        if (cScore <= dScore) {
            right = d;
            d = c;
            dScore = cScore;
            c = right - goldenRatio * (right - left);
            haveC = false;
        } else {
            left = c;
            c = d;
            cScore = dScore;
            d = left + goldenRatio * (right - left);
            haveD = false;
        }
    }
    const double smallestTried = std::min(c, d);
    for (double fraction : {0.1, 0.01}) {
        if (improves() || stopRequested(options)) {
            break;
        }
        consider(trialAt(fraction * smallestTried));
    }
    if (!improves()) {
        best.valid = false;
    }
    return best;
}

std::vector<QString> uniqueWarnings(const std::vector<QString>& warnings) {
    std::vector<QString> unique;
    for (const QString& warning : warnings) {
        if (!warning.trimmed().isEmpty()
            && std::find(unique.begin(), unique.end(), warning) == unique.end()
            && static_cast<int>(unique.size()) < kMaxWarnings) {
            unique.push_back(warning);
        }
    }
    return unique;
}

// Validates the options and fills the variables, groups and element sets of `context`.
bool prepareContext(const gt::model::GuiModel& model,
                    const Service::Options& options,
                    RunContext* context,
                    QString* errorMessage) {
    auto fail = [errorMessage](const QString& message) {
        if (errorMessage != nullptr) {
            *errorMessage = message;
        }
        return false;
    };
    if (options.shapeVariables.empty() && options.prestressGroups.empty()) {
        return fail(QStringLiteral("Structural optimization needs at least one shape variable or prestress group."));
    }
    bool anyObjective = options.keepCableTension;
    for (int term = 0; term < kTermCount; ++term) {
        anyObjective = anyObjective || opt::objectiveActive(termConfig(options, term));
    }
    if (!anyObjective) {
        return fail(QStringLiteral("Structural optimization needs at least one objective weight or limit."));
    }

    for (const gt::model::Element& element : model.elements()) {
        if (isCable(element)) {
            context->cableIds.push_back(element.id);
        }
    }
    context->uniformityIds = options.lineElementIdsForUniformity.empty() ? context->cableIds
                                                                         : options.lineElementIdsForUniformity;
    for (int elementId : options.lineElementIdsForUniformity) {
        const gt::model::Element* element = model.findElement(elementId);
        if (element == nullptr || !gt::model::isLineElement(*element)) {
            return fail(QStringLiteral("Line element %1 for forceUniformity was not found.").arg(elementId));
        }
    }
    if (opt::objectiveActive(options.forceUniformity) && context->uniformityIds.size() < 2) {
        return fail(QStringLiteral("forceUniformity needs at least two elements (every cable element when none are listed)."));
    }

    if (needsStaticCases(options)) {
        context->loadCases = options.loadCases;
        if (context->loadCases.empty()) {
            return fail(QStringLiteral("loadCases must be a non-empty array for the displacement objectives and keepCableTension."));
        }
    }
    for (const Service::LoadCase& loadCase : context->loadCases) {
        if (loadCase.loadFactors.empty()) {
            return fail(QStringLiteral("Load case '%1' has no load factors.").arg(loadCase.name));
        }
        for (const Service::LoadCase::LoadFactor& loadFactor : loadCase.loadFactors) {
            const auto& groups = model.loadGroups();
            const bool exists = std::any_of(groups.begin(), groups.end(), [&](const gt::model::LoadGroup& group) {
                return group.id == loadFactor.loadGroupId;
            });
            if (!exists || !std::isfinite(loadFactor.factor)) {
                return fail(QStringLiteral("Load case '%1' has an invalid load group %2 or factor.")
                                .arg(loadCase.name)
                                .arg(loadFactor.loadGroupId));
            }
        }
    }

    // Shape variables.
    std::vector<double> lower;
    std::vector<double> upper;
    std::vector<double> start;
    // Nodes moved as a whole.
    std::set<int> bodyIds;
    for (const Service::ShapeVariable& variable : options.shapeVariables) {
        for (const Service::VariableTerm& term : variable.terms) {
            if (term.nodeId > 0) {
                bodyIds.insert(term.nodeId);
            }
        }
    }
    for (const Service::ShapeVariable& variable : options.shapeVariables) {
        const QString name = variable.name.trimmed().isEmpty()
                                 ? QStringLiteral("shape_%1").arg(static_cast<int>(context->names.size()) + 1)
                                 : variable.name;
        if (!std::isfinite(variable.lowerBound) || !std::isfinite(variable.upperBound)
            || variable.lowerBound > 0.0 || variable.upperBound < 0.0
            || !(variable.upperBound - variable.lowerBound > kEpsilon)) {
            return fail(QStringLiteral("Shape variable '%1' must have lowerBound <= 0 <= upperBound with a positive range; values are offsets from the current geometry.")
                            .arg(name));
        }
        if (variable.terms.empty()) {
            return fail(QStringLiteral("Shape variable '%1' has no terms.").arg(name));
        }
        for (const Service::VariableTerm& term : variable.terms) {
            // The subnodes the term moves.
            std::vector<int> subnodeIds;
            if (term.nodeId > 0) {
                const gt::model::GeneralizedNode* node = model.findGeneralizedNode(term.nodeId);
                if (node == nullptr || node->subnodes.empty()) {
                    return fail(QStringLiteral("Node %1 was not found.").arg(term.nodeId));
                }
                if (term.subnodeId > 0) {
                    return fail(QStringLiteral("A shape variable term moves subnode %1 or node %2, not both.")
                                    .arg(term.subnodeId)
                                    .arg(term.nodeId));
                }
                for (const gt::model::Subnode& subnode : node->subnodes) {
                    subnodeIds.push_back(subnode.id);
                }
            } else {
                if (model.findSubnode(term.subnodeId) == nullptr) {
                    return fail(QStringLiteral("Subnode %1 was not found.").arg(term.subnodeId));
                }
                // The solver keeps a rigid body's shape, and so does its sensitivity analysis.
                const int ownerId = model.ownerNodeIdForSubnode(term.subnodeId);
                const gt::model::GeneralizedNode* owner = model.findGeneralizedNode(ownerId);
                if (owner != nullptr && !isSingleNode(*owner)) {
                    return fail(QStringLiteral("Subnode %1 belongs to rigid body %2, which moves only as a whole (a term with nodeId %2).")
                                    .arg(term.subnodeId)
                                    .arg(ownerId));
                }
                if (bodyIds.contains(ownerId)) {
                    return fail(QStringLiteral("Subnode %1 also moves with its whole node %2.").arg(term.subnodeId).arg(ownerId));
                }
                subnodeIds.push_back(term.subnodeId);
            }
            // A support moves with its subnode. The sensitivity analysis then places the
            // support's target on the node, so a support with an imposed displacement
            // (target off the node by more than float rounding) cannot be a variable.
            for (int subnodeId : subnodeIds) {
                const gt::model::Constraint* support = supportOfSubnode(model, subnodeId);
                if (support == nullptr) {
                    continue;
                }
                const Vector3& coord = model.findSubnode(subnodeId)->preciseLocalCoord;
                for (int dof = 0; dof < 3; ++dof) {
                    if (support->fixedTranslations[static_cast<std::size_t>(dof)]
                        && std::abs(support->precisePrescribedTranslation(dof) - coord(dof))
                               > 1.0e-6 * std::max(1.0, std::abs(coord(dof)))) {
                        return fail(QStringLiteral("Support subnode %1 has an imposed displacement and cannot be a shape variable.")
                                        .arg(subnodeId));
                    }
                }
            }
            if (!(term.direction.norm() > kEpsilon) || !std::isfinite(term.direction.norm())) {
                return fail(QStringLiteral("Shape variable '%1' has a zero or invalid direction for %2 %3.")
                                .arg(name)
                                .arg(term.nodeId > 0 ? QStringLiteral("node") : QStringLiteral("subnode"))
                                .arg(term.nodeId > 0 ? term.nodeId : term.subnodeId));
            }
        }
        context->names.push_back(name);
        lower.push_back(variable.lowerBound);
        upper.push_back(variable.upperBound);
        start.push_back(0.0);
    }
    context->shapeCount = static_cast<int>(context->names.size());
    context->mapping = buildShapeMapping(options.shapeVariables);
    context->movedSubnodeIds = variableSubnodeIds(model, options.shapeVariables);
    context->type1InitialStrains = affectedType1InitialStrains(model, context->movedSubnodeIds);
    for (int row = 0; row < static_cast<int>(context->mapping.coordinateParameters.size()); ++row) {
        const CoordinateParameter& coordinate = context->mapping.coordinateParameters[static_cast<std::size_t>(row)];
        // A support subnode's parameter moves its support's target along; a body
        // translation moves the targets of the body's supports.
        if (coordinate.nodeId > 0) {
            context->parameters.push_back({QStringLiteral("nodeTranslation"),
                                           coordinate.nodeId,
                                           componentName(coordinate.component),
                                           std::numeric_limits<double>::quiet_NaN()});
            continue;
        }
        context->parameters.push_back({supportOfSubnode(model, coordinate.subnodeId) != nullptr
                                           ? QStringLiteral("supportSubnodeCoordinate")
                                           : QStringLiteral("subnodeCoordinate"),
                                       coordinate.subnodeId,
                                       componentName(coordinate.component),
                                       std::numeric_limits<double>::quiet_NaN()});
    }

    // Prestress groups: starting prestress first, then the default bounds that depend on all of them.
    std::unordered_set<int> grouped;
    std::vector<double> groupStarts;
    std::vector<double> groupStiffness;
    for (const Service::PrestressGroup& group : options.prestressGroups) {
        const QString name = group.name.trimmed().isEmpty()
                                 ? QStringLiteral("预应力分组 %1").arg(static_cast<int>(groupStarts.size()) + 1)
                                 : group.name;
        if (group.lineElementIds.empty()) {
            return fail(QStringLiteral("Prestress group '%1' has no line elements.").arg(name));
        }
        double prestressSum = 0.0;
        double stiffnessSum = 0.0;
        const int groupIndex = static_cast<int>(groupStarts.size());
        for (int id : group.lineElementIds) {
            const gt::model::Element* element = model.findElement(id);
            if (element == nullptr || !gt::model::isLineElement(*element)) {
                return fail(QStringLiteral("Line element %1 was not found.").arg(id));
            }
            if (element->analysisType != 1) {
                return fail(QStringLiteral("Prestress groups only accept type1 line elements. Element %1 is type%2.")
                                .arg(id)
                                .arg(element->analysisType));
            }
            const std::optional<double> strain = initialStrainForElement(model, *element);
            if (!strain.has_value()) {
                return fail(QStringLiteral("Line element %1 has an invalid initialStrain.").arg(id));
            }
            if (!(element->stiffness > kEpsilon)) {
                return fail(QStringLiteral("Line element %1 has no axial rigidity EA.").arg(id));
            }
            if (!grouped.insert(id).second) {
                return fail(QStringLiteral("Line element %1 belongs to more than one prestress group.").arg(id));
            }
            prestressSum += element->stiffness * *strain;
            stiffnessSum += element->stiffness;
            context->memberIds.push_back(id);
            context->memberGroups.push_back(groupIndex);
            context->memberStiffness.push_back(element->stiffness);
            context->parameters.push_back({QStringLiteral("lineInitialStrain"), id, QString(),
                                           std::numeric_limits<double>::quiet_NaN()});
        }
        const double count = static_cast<double>(group.lineElementIds.size());
        groupStarts.push_back(std::isfinite(group.initialPrestress) ? group.initialPrestress : prestressSum / count);
        groupStiffness.push_back(stiffnessSum / count);
        context->groupNames.push_back(name);
    }
    double meanAbsStart = 0.0;
    for (double value : groupStarts) {
        meanAbsStart += std::abs(value);
    }
    meanAbsStart = groupStarts.empty() ? 0.0 : meanAbsStart / static_cast<double>(groupStarts.size());
    for (int idx = 0; idx < static_cast<int>(groupStarts.size()); ++idx) {
        const Service::PrestressGroup& group = options.prestressGroups[static_cast<std::size_t>(idx)];
        const auto defaults = Service::defaultPrestressBounds(groupStarts[static_cast<std::size_t>(idx)],
                                                              meanAbsStart,
                                                              groupStiffness[static_cast<std::size_t>(idx)]);
        const double low = std::isfinite(group.lowerBound) ? group.lowerBound : defaults.first;
        const double high = std::isfinite(group.upperBound) ? group.upperBound : defaults.second;
        const double value = groupStarts[static_cast<std::size_t>(idx)];
        const QString& name = context->groupNames[static_cast<std::size_t>(idx)];
        const double tolerance = 1.0e-9 * std::max(1.0, std::abs(high - low));
        if (!(high - low > kEpsilon) || value < low - tolerance || value > high + tolerance) {
            return fail(QStringLiteral("Prestress group '%1' needs lowerBound < upperBound with the starting prestress %2 N inside.")
                            .arg(name)
                            .arg(value, 0, 'g', 6));
        }
        context->names.push_back(name);
        lower.push_back(low);
        upper.push_back(high);
        start.push_back(std::clamp(value, low, high));
    }

    const int n = static_cast<int>(context->names.size());
    context->lower = Vector::Map(lower.data(), n);
    context->upper = Vector::Map(upper.data(), n);
    context->start = Vector::Map(start.data(), n);
    context->range = context->upper - context->lower;
    if (context->parameters.empty()) {
        return fail(QStringLiteral("No valid optimization parameters were assembled."));
    }
    return true;
}

} // namespace

std::pair<double, double> StructuralOptimizationService::defaultPrestressBounds(double start,
                                                                               double meanAbsStart,
                                                                               double meanStiffness) {
    const double scale = std::max({std::abs(start), std::abs(meanAbsStart), 1.0e-3 * std::abs(meanStiffness), 1.0});
    return start >= 0.0 ? std::make_pair(0.0, 2.0 * scale) : std::make_pair(-2.0 * scale, 0.0);
}

QJsonObject StructuralOptimizationService::Result::toJson() const {
    QJsonObject object;
    object.insert(QStringLiteral("ok"), ok);
    object.insert(QStringLiteral("applied"), applied);
    object.insert(QStringLiteral("stopped"), stopped);
    object.insert(QStringLiteral("feasible"), feasible);
    object.insert(QStringLiteral("message"), message);
    object.insert(QStringLiteral("iterationCount"), iterationCount);
    object.insert(QStringLiteral("bestScore"), bestScore);
    object.insert(QStringLiteral("objectives"), objectiveValuesToJson(objectives));
    object.insert(QStringLiteral("maxDisplacementSubnodeId"), maxDisplacementSubnodeId);

    QJsonArray variableArray;
    for (const VariableValue& variable : variables) {
        QJsonObject item;
        item.insert(QStringLiteral("name"), variable.name);
        item.insert(QStringLiteral("kind"), variable.prestress ? QStringLiteral("prestress") : QStringLiteral("shape"));
        item.insert(QStringLiteral("start"), variable.start);
        item.insert(QStringLiteral("value"), variable.value);
        item.insert(QStringLiteral("lowerBound"), variable.lowerBound);
        item.insert(QStringLiteral("upperBound"), variable.upperBound);
        if (!variable.activeBound.isEmpty()) {
            item.insert(QStringLiteral("activeBound"), variable.activeBound);
            item.insert(QStringLiteral("boundGradient"), variable.boundGradient);
        }
        variableArray.push_back(item);
    }
    object.insert(QStringLiteral("variables"), variableArray);

    QJsonArray nodeArray;
    for (const NodeUpdate& update : nodeUpdates) {
        nodeArray.push_back(QJsonObject{{QStringLiteral("subnodeId"), update.subnodeId},
                                        {QStringLiteral("x"), update.coord(0)},
                                        {QStringLiteral("y"), update.coord(1)},
                                        {QStringLiteral("z"), update.coord(2)}});
    }
    object.insert(QStringLiteral("nodeUpdates"), nodeArray);

    QJsonArray iterationArray;
    for (const Iteration& iteration : iterations) {
        QJsonObject item;
        item.insert(QStringLiteral("index"), iteration.index);
        item.insert(QStringLiteral("score"), iteration.score);
        item.insert(QStringLiteral("stepScale"), iteration.stepScale);
        item.insert(QStringLiteral("maxVariableStep"), iteration.maxVariableStep);
        item.insert(QStringLiteral("feasible"), iteration.feasible);
        item.insert(QStringLiteral("compressedCableCount"), iteration.compressedCableCount);
        item.insert(QStringLiteral("objectives"), objectiveValuesToJson(iteration.objectives));
        iterationArray.push_back(item);
    }
    object.insert(QStringLiteral("iterations"), iterationArray);

    QJsonArray warningArray;
    for (const QString& warning : warnings) {
        warningArray.push_back(warning);
    }
    object.insert(QStringLiteral("warnings"), warningArray);
    return object;
}

bool StructuralOptimizationService::applyOptimizedModel(const gt::model::GuiModel& optimizedModel,
                                                       const Options& options,
                                                       gt::model::GuiModel* target,
                                                       QString* errorMessage) {
    if (target == nullptr) {
        return false;
    }
    auto missing = [errorMessage](const QString& message) {
        if (errorMessage != nullptr) {
            *errorMessage = message;
        }
        return false;
    };
    std::map<int, Vector3> coords;
    // A body moves by the translation of its first subnode.
    std::map<int, Vector3> bodyOffsets;
    for (const ShapeVariable& variable : options.shapeVariables) {
        for (const VariableTerm& term : variable.terms) {
            if (term.nodeId <= 0) {
                const gt::model::Subnode* optimized = optimizedModel.findSubnode(term.subnodeId);
                if (optimized == nullptr) {
                    return missing(QStringLiteral("Subnode %1 was not found in the optimized model.").arg(term.subnodeId));
                }
                coords.emplace(term.subnodeId, optimized->preciseLocalCoord);
                continue;
            }
            const gt::model::GeneralizedNode* node = target->findGeneralizedNode(term.nodeId);
            const gt::model::Subnode* optimized =
                node != nullptr && !node->subnodes.empty() ? optimizedModel.findSubnode(node->subnodes.front().id) : nullptr;
            if (optimized == nullptr) {
                return missing(QStringLiteral("Node %1 was not found in the optimized model.").arg(term.nodeId));
            }
            bodyOffsets.emplace(term.nodeId, optimized->preciseLocalCoord - node->subnodes.front().preciseLocalCoord);
        }
    }
    const std::set<int> movedSubnodeIds = variableSubnodeIds(*target, options.shapeVariables);
    if (!movedSubnodeIds.empty()
        && !setSubnodeCoordinates(*target, coords, bodyOffsets, affectedType1InitialStrains(*target, movedSubnodeIds),
                                  errorMessage)) {
        return false;
    }
    // Shape moves keep the strains, so each member's prestress comes from the optimized model.
    for (const PrestressGroup& group : options.prestressGroups) {
        for (int id : group.lineElementIds) {
            const gt::model::Element* element = optimizedModel.findElement(id);
            const std::optional<double> strain =
                element != nullptr ? initialStrainForElement(optimizedModel, *element) : std::nullopt;
            if (!strain.has_value()) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("Line element %1 has no optimized initial strain.").arg(id);
                }
                return false;
            }
            if (!setInitialStrain(*target, id, *strain, errorMessage)) {
                return false;
            }
        }
    }
    return true;
}

bool StructuralOptimizationService::designModel(const gt::model::GuiModel& baselineModel,
                                               const Options& options,
                                               const std::vector<double>& values,
                                               gt::model::GuiModel* model,
                                               QString* errorMessage) {
    RunContext context;
    context.baselineModel = &baselineModel;
    if (model == nullptr || !prepareContext(baselineModel, options, &context, errorMessage)) {
        return false;
    }
    if (static_cast<int>(values.size()) != context.variableCount()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Expected %1 variable values, got %2.")
                                .arg(context.variableCount())
                                .arg(static_cast<int>(values.size()));
        }
        return false;
    }
    const Vector x = Vector::Map(values.data(), context.variableCount());
    return makeDesignModel(context, x, model, errorMessage);
}

bool StructuralOptimizationService::solveState(const gt::model::GuiModel& baselineModel,
                                              const Options& options,
                                              const std::vector<double>& values,
                                              StateSolution* solution,
                                              QString* errorMessage) {
    RunContext context;
    context.baselineModel = &baselineModel;
    if (solution == nullptr || !prepareContext(baselineModel, options, &context, errorMessage)) {
        return false;
    }
    if (static_cast<int>(values.size()) != context.variableCount()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Expected %1 variable values, got %2.")
                                .arg(context.variableCount())
                                .arg(static_cast<int>(values.size()));
        }
        return false;
    }
    // Results are shown for every listed case, not only those an objective uses.
    if (context.loadCases.empty()) {
        for (const LoadCase& loadCase : options.loadCases) {
            if (!loadCase.loadFactors.empty()) {
                context.loadCases.push_back(loadCase);
            }
        }
    }
    Vector warmStart = Vector::Zero(0);
    if (!options.initialSolutionGuess.values.empty()) {
        warmStart = Vector::Map(options.initialSolutionGuess.values.data(),
                                static_cast<int>(options.initialSolutionGuess.values.size()));
    }
    Evaluation evaluation =
        evaluateState(context, options, Vector::Map(values.data(), context.variableCount()), 0, warmStart);
    if (!evaluation.ok) {
        if (errorMessage != nullptr) {
            *errorMessage = evaluation.message;
        }
        return false;
    }
    solution->designModel = std::move(evaluation.designModel);
    solution->equilibriumModel = std::move(evaluation.equilibriumModel);
    solution->formResult = std::move(evaluation.formResult);
    solution->cases.clear();
    for (std::size_t idx = 0; idx < evaluation.staticResults.size(); ++idx) {
        StateCase stateCase;
        stateCase.name = context.loadCases[idx].name;
        stateCase.result = std::move(evaluation.staticResults[idx]);
        stateCase.resultModel = solution->equilibriumModel;
        QString error;
        if (!gt::model::FormFindingResultApplier::apply(stateCase.resultModel, stateCase.result, &error)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to apply load case %1: %2").arg(stateCase.name, error);
            }
            return false;
        }
        solution->cases.push_back(std::move(stateCase));
    }
    return true;
}

StructuralOptimizationService::Result StructuralOptimizationService::run(const gt::model::GuiModel& baselineModel,
                                                                       const Options& options,
                                                                       gt::model::GuiModel* optimizedModel) {
    Result result;
    RunContext context;
    context.baselineModel = &baselineModel;
    QString validationError;
    if (!prepareContext(baselineModel, options, &context, &validationError)) {
        result.message = validationError;
        return result;
    }

    Vector formWarmStart = Vector::Zero(0);
    if (!options.initialSolutionGuess.values.empty()) {
        formWarmStart = Vector::Map(options.initialSolutionGuess.values.data(),
                                    static_cast<int>(options.initialSolutionGuess.values.size()));
    }
    const int n = context.variableCount();
    std::vector<QString> warnings;
    // The last model and the values it was built at, for the bound report.
    std::optional<opt::GaussNewtonModel> lastModel;
    Vector lastModelValues;

    auto finish = [&](const Evaluation& best) {
        result.ok = best.ok && std::isfinite(best.score);
        result.bestScore = result.ok ? best.score : 0.0;
        result.feasible = result.ok && best.feasible;
        result.objectives = best.objectives;
        result.maxDisplacementSubnodeId = best.maxDisplacementSubnodeId;
        result.variables.clear();
        result.nodeUpdates.clear();
        if (result.ok) {
            // Multipliers of the active bounds come from the score gradient at the best state.
            bool onBound = false;
            for (int idx = 0; idx < n; ++idx) {
                onBound = onBound || atLowerBound(context, best.values, idx) || atUpperBound(context, best.values, idx);
            }
            if (onBound && !result.stopped && (!lastModel.has_value() || lastModelValues != best.values)) {
                lastModel = buildModel(best, options, context, result.iterationCount, result.iterations, &warnings);
                lastModelValues = best.values;
            }
            for (int idx = 0; idx < n; ++idx) {
                VariableValue variable;
                variable.name = context.names[static_cast<std::size_t>(idx)];
                variable.prestress = idx >= context.shapeCount;
                variable.start = context.start(idx);
                variable.value = best.values(idx);
                variable.lowerBound = context.lower(idx);
                variable.upperBound = context.upper(idx);
                if (lastModel.has_value() && lastModelValues == best.values) {
                    const double gradient = lastModel->gradient(idx);
                    if (atLowerBound(context, best.values, idx) && gradient > 0.0) {
                        variable.activeBound = QStringLiteral("lower");
                    } else if (atUpperBound(context, best.values, idx) && gradient < 0.0) {
                        variable.activeBound = QStringLiteral("upper");
                    }
                    if (!variable.activeBound.isEmpty()) {
                        variable.boundGradient = gradient / context.range(idx);
                    }
                }
                result.variables.push_back(std::move(variable));
            }
            for (int subnodeId : context.movedSubnodeIds) {
                if (const gt::model::Subnode* subnode = best.designModel.findSubnode(subnodeId)) {
                    result.nodeUpdates.push_back({subnodeId, subnode->preciseLocalCoord});
                }
            }
            if (optimizedModel != nullptr) {
                *optimizedModel = best.designModel;
            }
        }
        result.applied = options.applyBest && result.ok;
        if (result.stopped) {
            result.message = result.ok
                                 ? QStringLiteral("Structural optimization stopped by user; the best state so far is returned.")
                                 : QStringLiteral("Structural optimization stopped by user.");
        } else if (result.ok) {
            result.message = result.feasible
                                 ? QStringLiteral("Structural optimization completed.")
                                 : QStringLiteral("Structural optimization completed, but the best state violates a limit.");
        } else if (result.message.isEmpty()) {
            result.message = QStringLiteral("Structural optimization did not produce a valid state.");
        }
        result.warnings = uniqueWarnings(warnings);
        MonitorSnapshot finishedSnapshot;
        finishedSnapshot.phase = result.ok ? QStringLiteral("finished") : QStringLiteral("failed");
        finishedSnapshot.iteration = result.iterationCount;
        finishedSnapshot.message = result.message;
        finishedSnapshot.variables = monitorVariables(context, best.values.size() == n ? best.values : context.start);
        finishedSnapshot.objectives = monitorObjectives(options, result.objectives);
        finishedSnapshot.iterations = result.iterations;
        emitMonitorSnapshot(options, std::move(finishedSnapshot));
        return result;
    };

    Evaluation current = evaluateState(context, options, context.start, 0, formWarmStart);
    if (!current.ok) {
        result.message = current.message;
        result.stopped = stopRequested(options);
        return finish(current);
    }
    if (opt::objectiveActive(options.forceUniformity)) {
        if (current.uniformityForces.size() < 2) {
            result.message = QStringLiteral("forceUniformity needs at least two unsegmented line elements.");
            return result;
        }
        if (current.uniformityForces.size() < context.uniformityIds.size()) {
            warnings.push_back(QStringLiteral("%1 segmented line elements are left out of forceUniformity.")
                                   .arg(static_cast<int>(context.uniformityIds.size() - current.uniformityForces.size())));
        }
    }
    for (int term = 0; term < kTermCount; ++term) {
        context.scales[static_cast<std::size_t>(term)] =
            opt::objectiveScale(termConfig(options, term), termValue(current.objectives, term));
    }
    scoreEvaluation(options, context, &current);
    result.iterations.push_back(Iteration{0,
                                          current.score,
                                          0.0,
                                          0.0,
                                          current.objectives,
                                          current.feasible,
                                          static_cast<int>(current.compressedCables.size())});
    {
        MonitorSnapshot evaluatedSnapshot;
        evaluatedSnapshot.phase = QStringLiteral("iteration_evaluated");
        evaluatedSnapshot.iteration = 0;
        evaluatedSnapshot.message = QStringLiteral("初始状态评价完成，目标值 %1。").arg(current.score, 0, 'g', 8);
        evaluatedSnapshot.variables = monitorVariables(context, current.values);
        evaluatedSnapshot.objectives = monitorObjectives(options, current.objectives);
        evaluatedSnapshot.iterations = result.iterations;
        emitMonitorSnapshot(options, std::move(evaluatedSnapshot));
    }

    double radius = kInitialTrustRadius;
    const int maxIterations = std::clamp(options.maxIterations, 1, 100);
    for (int iteration = 1; iteration <= maxIterations; ++iteration) {
        if (stopRequested(options)) {
            result.stopped = true;
            break;
        }
        MonitorSnapshot startSnapshot;
        startSnapshot.phase = QStringLiteral("iteration_start");
        startSnapshot.iteration = iteration;
        startSnapshot.message = QStringLiteral("开始第 %1 轮工程结构优化。").arg(iteration);
        startSnapshot.variables = monitorVariables(context, current.values);
        startSnapshot.objectives = monitorObjectives(options, current.objectives);
        startSnapshot.iterations = result.iterations;
        emitMonitorSnapshot(options, std::move(startSnapshot));

        std::vector<TensionRow> tensionRows;
        const opt::GaussNewtonModel model =
            buildModel(current, options, context, iteration, result.iterations, &warnings, &tensionRows);
        lastModel = model;
        lastModelValues = current.values;
        if (stopRequested(options)) {
            result.stopped = true;
            break;
        }
        if (!(model.gradient.norm() > 0.0) || !model.gradient.allFinite()) {
            warnings.push_back(QStringLiteral("No usable sensitivity was assembled in iteration %1.").arg(iteration));
            break;
        }

        // Active set: a variable on a bound whose descent leaves the box is
        // held; the Gauss-Newton step is solved over the remaining ones.
        std::vector<bool> freeVariables(static_cast<std::size_t>(n), true);
        for (int idx = 0; idx < n; ++idx) {
            freeVariables[static_cast<std::size_t>(idx)] =
                !blockedByBound(context, current.values, idx, -model.gradient(idx));
        }
        Vector step;
        for (int pass = 0; pass <= n; ++pass) {
            step = constrainedStep(model, freeVariables, tensionRows, kRelativeDamping, radius);
            if (step.size() != n) {
                break;
            }
            bool changed = false;
            for (int idx = 0; idx < n; ++idx) {
                if (freeVariables[static_cast<std::size_t>(idx)] && blockedByBound(context, current.values, idx, step(idx))) {
                    freeVariables[static_cast<std::size_t>(idx)] = false;
                    changed = true;
                }
            }
            if (!changed) {
                break;
            }
        }
        Vector steepest = -model.gradient;
        for (int idx = 0; idx < n; ++idx) {
            if (!freeVariables[static_cast<std::size_t>(idx)]) {
                steepest(idx) = 0.0;
            }
        }
        if (!(steepest.cwiseAbs().maxCoeff() > 0.0)) {
            MonitorSnapshot convergedSnapshot;
            convergedSnapshot.phase = QStringLiteral("iteration_rejected");
            convergedSnapshot.iteration = iteration;
            convergedSnapshot.message = QStringLiteral("第 %1 轮所有变量都停在边界上，优化收敛。").arg(iteration);
            convergedSnapshot.variables = monitorVariables(context, current.values);
            convergedSnapshot.objectives = monitorObjectives(options, current.objectives);
            convergedSnapshot.iterations = result.iterations;
            emitMonitorSnapshot(options, std::move(convergedSnapshot));
            break;
        }

        // Gauss-Newton step, kept only if it descends the linearised score;
        // projected steepest descent otherwise and as the fallback. Directions
        // have unit largest scaled component, so alpha is a fraction of the range.
        struct Direction {
            Vector values;
            double right = 0.0;
        };
        std::vector<Direction> directions;
        auto addDirection = [&](const Vector& raw, bool gaussNewton) {
            const double length = raw.size() > 0 ? raw.cwiseAbs().maxCoeff() : 0.0;
            if (!std::isfinite(length) || length <= kEpsilon) {
                return;
            }
            const Vector unit = raw / length;
            // Bracket twice the model's minimiser along the direction: the Gauss-Newton
            // length, or for steepest descent -g.d / d'Hd. The whole trust radius would
            // put the golden-section probes far out, wasting solves on very high scores.
            double minimiser = gaussNewton ? length : radius;
            if (!gaussNewton) {
                const double slope = unit.dot(model.gradient);
                const double curvature = unit.dot(model.hessian * unit);
                if (slope < 0.0 && curvature > 0.0 && std::isfinite(curvature)) {
                    minimiser = -slope / curvature;
                }
            }
            const double right = std::min(radius, 2.0 * minimiser);
            if (right > kEpsilon) {
                directions.push_back({unit, right});
            }
        };
        const bool gaussNewtonDescends = step.size() == n && step.dot(model.gradient) < 0.0;
        if (gaussNewtonDescends) {
            addDirection(step, true);
            const double cosine = -step.dot(model.gradient) / std::max(step.norm() * steepest.norm(), 1.0e-300);
            if (cosine < 0.95) {
                addDirection(steepest, false);
            }
        } else {
            addDirection(steepest, false);
        }

        TrialState accepted;
        for (const Direction& direction : directions) {
            accepted = searchAlongDirection(context, options, iteration, current.values, direction.values,
                                            direction.right, current.score, current.formResult.solution,
                                            &result.iterations, &warnings);
            if (accepted.valid || stopRequested(options)) {
                break;
            }
        }
        if (stopRequested(options)) {
            result.stopped = true;
        }
        if (!accepted.valid) {
            MonitorSnapshot rejectedSnapshot;
            rejectedSnapshot.phase = QStringLiteral("iteration_rejected");
            rejectedSnapshot.iteration = iteration;
            rejectedSnapshot.message = QStringLiteral("第 %1 轮没有找到可接受的更新，优化收敛。").arg(iteration);
            rejectedSnapshot.variables = monitorVariables(context, current.values);
            rejectedSnapshot.objectives = monitorObjectives(options, current.objectives);
            rejectedSnapshot.iterations = result.iterations;
            emitMonitorSnapshot(options, std::move(rejectedSnapshot));
            break;
        }

        // Trust region: compare the model's predicted decrease for the step
        // actually taken with the evaluated one.
        const Vector scaledStep = (accepted.evaluation.values - current.values).cwiseQuotient(context.range);
        const double stepLength = scaledStep.cwiseAbs().maxCoeff();
        const double predicted = -(model.gradient.dot(scaledStep) + 0.5 * scaledStep.dot(model.hessian * scaledStep));
        const double previousScore = current.score;
        const double actual = previousScore - accepted.evaluation.score;
        const double agreement = predicted > kEpsilon * std::max(1.0, std::abs(previousScore)) ? actual / predicted : 1.0;
        if (agreement < 0.25) {
            radius = std::max(0.5 * stepLength, kMinTrustRadius);
        } else if (agreement > 0.75 && stepLength >= 0.9 * radius) {
            radius = std::min(2.0 * radius, 1.0);
        }

        current = std::move(accepted.evaluation);
        result.iterationCount = iteration;
        MonitorSnapshot completeSnapshot;
        completeSnapshot.phase = QStringLiteral("iteration_complete");
        completeSnapshot.iteration = iteration;
        completeSnapshot.message = QStringLiteral("第 %1 轮接受更新，目标 %2 → %3。")
                                       .arg(iteration)
                                       .arg(previousScore, 0, 'g', 8)
                                       .arg(current.score, 0, 'g', 8);
        completeSnapshot.variables = monitorVariables(context, current.values);
        completeSnapshot.objectives = monitorObjectives(options, current.objectives);
        completeSnapshot.iterations = result.iterations;
        emitMonitorSnapshot(options, std::move(completeSnapshot));
        if (result.stopped
            || actual <= std::max(1.0e-14, options.convergenceTolerance) * std::max(std::abs(previousScore), kEpsilon)) {
            break;
        }
    }
    return finish(current);
}

} // namespace gt::analysis
