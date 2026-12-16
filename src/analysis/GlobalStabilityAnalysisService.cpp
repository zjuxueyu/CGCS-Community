#include "analysis/GlobalStabilityAnalysisService.h"

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingService.h"
#include "math/ConstraintNullspace.h"
#include "util/ExceptionText.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

using gt::analysis::CasadiEquilibriumSystem;
using gt::analysis::CasadiEquilibriumSystemBuilder;
using gt::analysis::FormFindingOptions;
using gt::analysis::FormFindingResult;
using gt::analysis::FormFindingService;
using gt::analysis::GlobalStabilityNonlinearRun;
using gt::analysis::GlobalStabilityOptions;
using gt::analysis::GlobalStabilityPathPoint;
using gt::analysis::GlobalStabilityProgress;
using gt::analysis::GlobalStabilityResult;
using gt::analysis::SolverTables;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;
using gt::math::Vector3;

constexpr double kConstraintRankTolerance = 1.0e-6;
constexpr double kModeDisplayRatio = 0.04;
// 弧长跟踪的起步荷载（相对初始增量）。只求一个肯定收敛的近处平衡点，后面全程走弧长，
// 不再用荷载控制把求解器跑到不收敛。
constexpr double kProbeIncrementRatio = 0.02;

const char* const kStoppedMessage = "Global stability analysis stopped by user.";

struct Tangent {
    SparseMatrix stiffness;    // 对称化后的 dof×dof 切线刚度（拉格朗日函数 Hessian）
    SparseMatrix constraints;  // 约束雅可比 m×dof
};

SparseMatrix symmetrized(const SparseMatrix& matrix) {
    SparseMatrix result = 0.5 * (matrix + SparseMatrix(matrix.transpose()));
    result.prune(0.0);
    result.makeCompressed();
    return result;
}

Tangent tangentAt(const CasadiEquilibriumSystem& system, const Vector& state) {
    const int dof = system.dofNumber;
    const int cons = system.constraintNumber;
    if (dof <= 0) {
        throw std::runtime_error("Global stability: equilibrium system has no DOF.");
    }
    if (state.size() != system.unknownNumber) {
        throw std::runtime_error("Global stability: state vector does not match the equilibrium system.");
    }
    SparseMatrix jacobian;
    if (system.sparseJacobianFunction) {
        jacobian = system.sparseJacobianFunction(state);
    }
    if (jacobian.rows() < dof + cons || jacobian.cols() < dof) {
        const Matrix dense = system.jacobianFunction(state);
        if (dense.rows() < dof + cons || dense.cols() < dof) {
            throw std::runtime_error("Global stability: Jacobian is smaller than the DOF block.");
        }
        jacobian = dense.sparseView();
    }
    Tangent tangent;
    const SparseMatrix dofBlock = jacobian.block(0, 0, dof, dof);
    tangent.stiffness = symmetrized(dofBlock);
    if (cons > 0) {
        tangent.constraints = jacobian.block(dof, 0, cons, dof);
        tangent.constraints.makeCompressed();
    } else {
        tangent.constraints = SparseMatrix(0, dof);
    }
    return tangent;
}

SparseMatrix constraintSpaceOf(const SparseMatrix& constraints, int dof) {
    if (constraints.rows() <= 0) {
        SparseMatrix identity(dof, dof);
        identity.setIdentity();
        return identity;
    }
    return gt::math::constraintNullspaceBasis(constraints, kConstraintRankTolerance);
}

SparseMatrix project(const SparseMatrix& matrix, const SparseMatrix& basis) {
    const SparseMatrix basisTranspose = basis.transpose();
    return symmetrized(basisTranspose * (matrix * basis));
}

// 节点坐标对广义坐标方向 dq 的线性化位移场（每行一个求解节点）。
Matrix linearizedDisplacementField(const CasadiEquilibriumSystem& system,
                                   const Vector& q,
                                   const Vector& direction) {
    constexpr double fdStep = 1.0e-6;
    const Matrix base = system.coordinateFunction(q);
    const double norm = direction.norm();
    if (norm <= 1.0e-14) {
        return Matrix::Zero(base.rows(), base.cols());
    }
    const Matrix perturbed = system.coordinateFunction(q + fdStep * (direction / norm));
    return (perturbed - base) / fdStep;
}

double maxRowNorm(const Matrix& field) {
    double value = 0.0;
    for (int row = 0; row < field.rows(); ++row) {
        value = std::max(value, field.row(row).norm());
    }
    return value;
}

// 节点表（列 1..3 为坐标）之间的最大节点位移。
double maxNodeTableDisplacement(const Matrix& a, const Matrix& b) {
    if (a.rows() != b.rows() || a.cols() < 4 || b.cols() < 4) {
        return 0.0;
    }
    double value = 0.0;
    for (int row = 0; row < a.rows(); ++row) {
        const Vector3 pa(a(row, 1), a(row, 2), a(row, 3));
        const Vector3 pb(b(row, 1), b(row, 2), b(row, 3));
        value = std::max(value, (pa - pb).norm());
    }
    return value;
}

double referenceSpanOf(const Matrix& nodeTable) {
    if (nodeTable.rows() <= 0 || nodeTable.cols() < 4) {
        return 0.0;
    }
    Vector3 minCoord(nodeTable(0, 1), nodeTable(0, 2), nodeTable(0, 3));
    Vector3 maxCoord = minCoord;
    for (int row = 1; row < nodeTable.rows(); ++row) {
        const Vector3 p(nodeTable(row, 1), nodeTable(row, 2), nodeTable(row, 3));
        minCoord = minCoord.cwiseMin(p);
        maxCoord = maxCoord.cwiseMax(p);
    }
    const Vector3 extent = maxCoord - minCoord;
    // 跨度取水平面（x、y）最大尺寸；纯竖向构件（塔、柱）退回包围盒对角线。
    const double horizontal = std::max(extent.x(), extent.y());
    return horizontal > 1.0e-9 ? horizontal : extent.norm();
}

std::vector<Matrix> buildModeNodeTables(const SolverTables& tables,
                                        const CasadiEquilibriumSystem& system,
                                        const Vector& q,
                                        const Matrix& fullModeVectors,
                                        double referenceLength) {
    std::vector<Matrix> out;
    if (!system.coordinateFunction || fullModeVectors.cols() <= 0) {
        return out;
    }
    const Matrix base = system.coordinateFunction(q);
    if (base.rows() != tables.nodeTable.rows() || base.cols() != 3) {
        return out;
    }
    const double target = kModeDisplayRatio * std::max(1.0e-6, referenceLength);
    for (int col = 0; col < fullModeVectors.cols(); ++col) {
        Matrix field = linearizedDisplacementField(system, q, fullModeVectors.col(col));
        const double maxDisp = maxRowNorm(field);
        if (maxDisp > 1.0e-14) {
            field *= target / maxDisp;
        } else {
            field.setZero();
        }
        Matrix table = tables.nodeTable;
        table.block(0, 1, base.rows(), 3) = base + field;
        out.push_back(std::move(table));
    }
    return out;
}

bool isSelfWeightGroup(const gt::model::LoadGroup& group) {
    return group.autoGenerated
           || group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0;
}

// 与 FormFindingModelBuilder 的 collectActiveLoadGroupIds 同口径。
std::vector<int> activeLoadGroupIds(const gt::model::GuiModel& model, const FormFindingOptions& options) {
    std::vector<int> ids;
    if (options.considerLoads) {
        ids = options.activeLoadGroupIds;
    }
    if (options.considerSelfWeight) {
        for (const auto& group : model.loadGroups()) {
            if (isSelfWeightGroup(group)) {
                ids.push_back(group.id);
            }
        }
    }
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    return ids;
}

FormFindingOptions scaledLoadOptions(const gt::model::GuiModel& model,
                                     const FormFindingOptions& designOptions,
                                     double loadFactor) {
    FormFindingOptions scaled = designOptions;
    const std::vector<int> ids = activeLoadGroupIds(model, designOptions);
    for (int groupId : ids) {
        bool found = false;
        for (FormFindingOptions::LoadGroupFactor& factor : scaled.loadGroupFactors) {
            if (factor.loadGroupId == groupId) {
                const double base = std::isfinite(factor.factor) ? factor.factor : 1.0;
                factor.factor = base * loadFactor;
                found = true;
            }
        }
        if (!found) {
            scaled.loadGroupFactors.push_back({groupId, loadFactor});
        }
    }
    return scaled;
}

// 充气压力、温度（热应变改变原长）等对刚度的贡献与荷载大小相关，平衡系统不能跨荷载系数复用；
// 面荷载一并按相关处理。
bool hasLoadDependentStiffness(const gt::model::GuiModel& model, const std::vector<int>& activeIds) {
    auto active = [&activeIds](int groupId) {
        return std::binary_search(activeIds.begin(), activeIds.end(), groupId);
    };
    for (const auto& load : model.surfaceLoads()) {
        if (active(load.groupId)) {
            return true;
        }
    }
    for (const auto& load : model.inflationLoads()) {
        if (active(load.groupId)) {
            return true;
        }
    }
    for (const auto& load : model.temperatureLoads()) {
        if (active(load.groupId)) {
            return true;
        }
    }
    return false;
}

bool sameLayout(const FormFindingResult& a, const FormFindingResult& b) {
    return a.dofNumber == b.dofNumber
           && a.constraintNumber == b.constraintNumber
           && a.unknownNumber == b.unknownNumber
           && a.tables.solverNodeToSubnodeId == b.tables.solverNodeToSubnodeId
           && a.tables.nodeTable.rows() == b.tables.nodeTable.rows();
}

// 按节点坐标的变化同比缩放线单元原长，使缺陷几何保持原有预应变（缺陷是“几何”而非“附加应力”）。
void preserveLineElementStrains(const gt::model::GuiModel& perfect, gt::model::GuiModel* imperfect) {
    if (imperfect == nullptr) {
        return;
    }
    std::vector<int> ids;
    std::vector<double> restLengths;
    for (const auto& element : imperfect->elements()) {
        if (!gt::model::isLineElement(element) || !(element.restLength > 0.0)) {
            continue;
        }
        const double oldLength = perfect.sequenceLengthPrecise(element.subnodeIds);
        const double newLength = imperfect->sequenceLengthPrecise(element.subnodeIds);
        if (!(oldLength > 1.0e-12) || !(newLength > 1.0e-12)
            || !std::isfinite(oldLength) || !std::isfinite(newLength)) {
            continue;
        }
        ids.push_back(element.id);
        restLengths.push_back(element.restLength * newLength / oldLength);
    }
    if (!ids.empty()) {
        imperfect->applyLineElementRestLengths(ids, restLengths);
    }
}

// Preview geometry moves the nodes but keeps each beam's stored reference endpoints.
// Shift those endpoints by the same nodal increments, retaining any pre-existing offset.
void applyBeamReferenceImperfections(const gt::model::GuiModel& baseline, gt::model::GuiModel& imperfect) {
    auto bulk = imperfect.beginBulkMutation();
    auto endpointShift = [&](int subnodeId) -> Vector3 {
        const auto* before = baseline.findSubnode(subnodeId);
        const auto* after = imperfect.findSubnode(subnodeId);
        if (!before || !after) {
            throw std::runtime_error("Failed to apply the initial geometric imperfection.");
        }
        return after->preciseLocalCoord - before->preciseLocalCoord;
    };
    for (const auto& beam : baseline.beamElements()) {
        if (!beam.enabled) continue;
        const Vector3 start = beam.referenceStart + endpointShift(beam.startSubnodeId);
        const Vector3 end = beam.referenceEnd + endpointShift(beam.endSubnodeId);
        if (!imperfect.setBeamElementReferenceGeometry(beam.id, start, end)) {
            throw std::runtime_error("Failed to apply the initial geometric imperfection.");
        }
    }
}

class ProgressReporter {
public:
    explicit ProgressReporter(const GlobalStabilityOptions& options) : options_(options) {}

    void stage(const QString& key, const QString& message, int step, int total) const {
        GlobalStabilityProgress progress;
        progress.stageKey = key;
        progress.message = message;
        progress.step = step;
        progress.totalSteps = total;
        deliver(progress);
    }

    void pathPoint(int runIndex, int runCount, double loadFactor, double maxDisplacement,
                   const QString& message) const {
        GlobalStabilityProgress progress;
        progress.stageKey = QStringLiteral("nonlinear_path");
        progress.message = message;
        progress.hasPathPoint = true;
        progress.runIndex = runIndex;
        progress.runCount = runCount;
        progress.loadFactor = loadFactor;
        progress.maxDisplacement = maxDisplacement;
        deliver(progress);
    }

private:
    void deliver(const GlobalStabilityProgress& progress) const {
        if (options_.progressCallback && options_.progressCallback(progress)) {
            throw std::runtime_error(kStoppedMessage);
        }
    }

    const GlobalStabilityOptions& options_;
};

FormFindingResult runEquilibrium(const gt::model::GuiModel& model,
                                 FormFindingOptions options,
                                 const GlobalStabilityOptions& stabilityOptions) {
    options.remeshMembranesBetweenHomotopyStages = false;
    options.iterationCallback = stabilityOptions.iterationCallback;
    FormFindingResult result = FormFindingService::run(model, options);
    if (result.exitFlag == -2) {
        throw std::runtime_error(kStoppedMessage);
    }
    return result;
}

// 求解器抛出的异常（分解失败、非有限值等）按不收敛处理，用户停止照常上抛。
FormFindingResult tryEquilibrium(const gt::model::GuiModel& model,
                                 const FormFindingOptions& options,
                                 const GlobalStabilityOptions& stabilityOptions) {
    try {
        return runEquilibrium(model, options, stabilityOptions);
    } catch (const std::exception& ex) {
        if (std::string(ex.what()) == kStoppedMessage) {
            throw;
        }
        FormFindingResult failed;
        failed.exitFlag = -3;
        return failed;
    }
}

// Continue from the last two converged states, using a secant predictor and a
// normal-plane corrector. Constraint multipliers are solved for but excluded
// from the path metric. All load evaluations go through this task's load groups.
void traceLimitPoint(const gt::model::GuiModel& model, const FormFindingOptions& design,
                     const GlobalStabilityOptions& options, const FormFindingResult& zero,
                     const Vector& before, double beforeFactor, const Vector& last, double lastFactor,
                     double maxFactor, GlobalStabilityNonlinearRun& run, const ProgressReporter& report,
                     int runIndex, int runCount, QStringList& warnings) {
    const int n = zero.unknownNumber;
    const int dof = zero.dofNumber;
    if (before.size() != n || last.size() != n || lastFactor <= beforeFactor || dof <= 0) return;
    auto systemAt = [&](double load) {
        auto scaled = scaledLoadOptions(model, design, load);
        scaled.considerGroundContact = false;
        const SolverTables tables = gt::analysis::FormFindingModelBuilder::build(model, scaled);
        if (tables.solverNodeToSubnodeId != zero.tables.solverNodeToSubnodeId)
            throw std::runtime_error("Arc-length continuation: solver node layout changed.");
        auto system = CasadiEquilibriumSystemBuilder::build(tables);
        if (system.unknownNumber != n || system.dofNumber != dof)
            throw std::runtime_error("Arc-length continuation: equation layout changed.");
        return system;
    };
    Vector current(n + 1), direction(n + 1);
    current << last, lastFactor;
    direction << last - before, lastFactor - beforeFactor;
    // Match the load-coordinate scale to the observed configuration change. This
    // keeps the path metric invariant under a rescaling of the design load.
    const double loadWeight = std::max(1.e-8, (last - zero.solution).head(dof).norm()) / lastFactor;
    auto length = [dof,n,loadWeight](const Vector& v) { return std::hypot(v.head(dof).norm(), loadWeight * v(n)); };
    auto borderedJacobian = [&](const CasadiEquilibriumSystem& system, const Vector& x, double load,
                               const Vector& residual, const Vector& normal) {
        // Differentiate the state with AD and the task's load parameter by finite difference.
        const double h = 1.e-6 * std::max(1.0, std::abs(load));
        const Vector loadColumn = (systemAt(load + h).residualFunction(x) - residual) / h;
        SparseMatrix matrix = system.sparseJacobianFunction
            ? system.sparseJacobianFunction(x) : SparseMatrix(system.jacobianFunction(x).sparseView());
        matrix.conservativeResize(n + 1, n + 1);
        for (int i = 0; i < n; ++i) {
            if (loadColumn(i) != 0.0) matrix.coeffRef(i, n) = loadColumn(i);
            if (normal(i) != 0.0) matrix.coeffRef(n, i) = normal(i);
        }
        matrix.coeffRef(n, n) = normal(n);
        matrix.makeCompressed();
        return matrix;
    };
    double step = length(direction);
    direction /= step;
    double currentLoadSlope = direction(n);
    const double peakResolution = std::max(1.e-9, lastFactor * options.loadFactorTolerance);
    const double initialStep = step;
    const double minStep = initialStep * 1.0e-3;
    // Regular steps grow adaptively. The first fold is resolved with shorter steps.
    double high = lastFactor;
    double lastStableFactor = lastFactor;
    int ascendingIndefinite = 0;
    bool descending = false;
    const double residualTolerance = FormFindingService::withAdaptiveResidualTolerance(design, zero.tables).residualTolerance;
    const double maxStep = std::max(initialStep * 64.0, loadWeight * std::max(maxFactor, lastFactor) * 0.15);
    QString endReason;
    while (run.solveCount < options.maxNonlinearSolves && step >= minStep) {
        ++run.solveCount;
        Vector normal = direction;
        normal.segment(dof, n - dof).setZero();
        normal(n) *= loadWeight * loadWeight;
        const Vector predictor = current + step * direction;
        Vector trial = predictor;
        bool accepted = false;
        const double resolution = std::max(peakResolution, high * options.loadFactorTolerance);
        for (int iter = 0; iter < 12; ++iter) {
            report.stage(QStringLiteral("arc_length"), QStringLiteral("缺陷方向 %1 · 弧长跟踪 λ = %2")
                         .arg(runIndex + 1).arg(trial(n), 0, 'g', 5), runIndex + 1, runCount);
            if (!trial.allFinite() || trial(n) < 0.0 || trial(n) > maxFactor) break;
            const Vector x = trial.head(n);
            auto system = systemAt(trial(n));
            const Vector residual = system.residualFunction(x);
            const double plane = normal.dot(trial - predictor);
            if (!residual.allFinite() || length(trial - predictor) > step * 0.75) break;
            if (residual.norm() / std::sqrt(double(n)) <= residualTolerance && std::abs(plane) < 1.e-9 * (1 + step)) {
                const Vector chord = trial - current;
                const double chordLength = length(chord);
                if (!(chordLength > 0.0) || !std::isfinite(chordLength)) break;
                double trialLoadSlope = 0.0;
                bool crossesPeak = false;
                if (!descending) {
                    gt::math::SparseLUSolver tangentSolver;
                    tangentSolver.compute(borderedJacobian(system, x, trial(n), residual, normal));
                    if (tangentSolver.info() != Eigen::Success) break;
                    Vector rhs = Vector::Zero(n + 1);
                    rhs(n) = 1.0;
                    const Vector pathTangent = tangentSolver.solve(rhs);
                    const double tangentLength = length(pathTangent);
                    if (tangentSolver.info() != Eigen::Success || !pathTangent.allFinite()
                        || !(tangentLength > 0.0) || !std::isfinite(tangentLength)) break;
                    trialLoadSlope = pathTangent(n) / tangentLength;
                    crossesPeak = currentLoadSlope > 0.0 && trialLoadSlope <= 0.0;
                    // Endpoint loads may be almost equal across a broad peak. Use the
                    // interval width and the endpoint slopes to estimate the unresolved rise.
                    const double peakRise = chordLength * std::max(currentLoadSlope, -trialLoadSlope);
                    if (crossesPeak && peakRise > resolution) break;
                    if (!crossesPeak && trial(n) < current(n) - resolution) break;
                }
                const Tangent tangent = tangentAt(system, x);
                const auto basis = constraintSpaceOf(tangent.constraints, dof);
                const auto inertia = gt::analysis::projectedStiffnessInertia(project(tangent.stiffness, basis));
                // 上升途中失去正定：步长还粗就减半，把临界荷载卡住。
                // 已经卡到分辨率内仍继续上升，才是分岔；只出现一次则先收下，看下一步会不会折返（极值点）。
                if (!descending && !crossesPeak && trial(n) >= current(n) && !inertia.positiveDefinite) {
                    if (trial(n) - current(n) > resolution && step > minStep * 2.0) {
                        break;
                    }
                    if (ascendingIndefinite >= 1) {
                        endReason = QStringLiteral("上升分支失去正定性，未确认荷载峰值");
                        run.criticalFactor = lastStableFactor;
                        run.terminationReason = QStringLiteral("stiffness_loss");
                        break;
                    }
                }
                if (crossesPeak) {
                    descending = true;
                    run.criticalFactor = std::max(high, trial(n));
                    run.terminationReason = QStringLiteral("arc_peak");
                }
                high = std::max(high, trial(n));
                Matrix table = zero.solvedNodeTable;
                table.middleCols(1, 3) = system.coordinateFunction(x.head(dof));
                GlobalStabilityPathPoint point;
                point.loadFactor = trial(n);
                point.maxDisplacement = maxNodeTableDisplacement(table, zero.solvedNodeTable);
                point.accepted = point.converged = true;
                point.stiffnessPositive = inertia.positiveDefinite;
                point.negativePivotCount = inertia.negativeCount;
                point.minPivotRatio = inertia.minPivotRatio;
                run.path.push_back(point);
                run.acceptedLoadFactors.push_back(point.loadFactor);
                run.acceptedNodeTables.push_back(std::move(table));
                report.pathPoint(runIndex + 1, runCount, point.loadFactor, point.maxDisplacement,
                                 QStringLiteral("弧长平衡点 λ = %1").arg(point.loadFactor, 0, 'g', 6));
                direction = chord / chordLength;
                current = trial;
                currentLoadSlope = trialLoadSlope;
                accepted = true;
                if (!descending && inertia.positiveDefinite) {
                    lastStableFactor = current(n);
                    ascendingIndefinite = 0;
                    run.criticalFactor = current(n);
                } else if (!descending) {
                    ++ascendingIndefinite;
                }
                break;
            }
            gt::math::SparseLUSolver lu;
            lu.compute(borderedJacobian(system, x, trial(n), residual, normal));
            if (lu.info() != Eigen::Success) break;
            Vector rhs(n + 1);
            rhs << -residual, -plane;
            const Vector correction = lu.solve(rhs);
            if (lu.info() != Eigen::Success || !correction.allFinite()) break;
            trial += correction;
        }
        if (!endReason.isEmpty()) break;
        if (descending && current(n) <= resolution) return;
        if (!descending && maxFactor - current(n) <= resolution) {
            run.criticalFactor = current(n);
            run.reachedMaxFactor = true;
            run.terminationReason = QStringLiteral("max_factor");
            return;
        }
        step = accepted ? std::min(maxStep * (descending ? 2.0 : 1.0), step * 1.5) : step * 0.5;
    }
    if (endReason.isEmpty()) {
        endReason = step < minStep ? QStringLiteral("弧长步已减至下限") : QStringLiteral("达到求解次数上限");
        if (!descending && run.terminationReason != QStringLiteral("arc_peak")
            && run.terminationReason != QStringLiteral("max_factor")
            && run.terminationReason != QStringLiteral("stiffness_loss")) {
            run.criticalFactor = lastStableFactor;
            run.terminationReason = QStringLiteral("max_solves");
        }
    }
    const QString outcome = descending
                                ? QStringLiteral("已识别首个峰值，峰后曲线显示至最后收敛点。")
                                : run.terminationReason == QStringLiteral("stiffness_loss")
                                      ? QStringLiteral("K 取最后一个刚度仍正定的荷载。")
                                      : QStringLiteral("未追踪到首个峰值，K 取路径上最后一个稳定点。");
    warnings.append(QStringLiteral("加载路径 %1：%2。%3").arg(runIndex + 1).arg(endReason, outcome));
}

} // namespace

namespace gt::analysis {

GlobalStabilityResult GlobalStabilityAnalysisService::analyze(const gt::model::GuiModel& baselineModel,
                                                              const FormFindingOptions& designLoadOptions,
                                                              const Vector& referenceInitialGuess,
                                                              const GlobalStabilityOptions& options,
                                                              FormFindingResult* referenceStateOut) {
    const ProgressReporter report(options);
    constexpr int kLinearSteps = 6;
    GlobalStabilityResult result;
    result.requiredFactor = options.requiredFactor;

    // ---------------- 1. 无外荷载（预应力）平衡态 S0 ----------------
    report.stage(QStringLiteral("reference_state"),
                 QStringLiteral("正在求解无外荷载（预应力）平衡态..."), 1, kLinearSteps);
    if (activeLoadGroupIds(baselineModel, designLoadOptions).empty()) {
        throw std::runtime_error("Global stability analysis requires at least one design load group.");
    }
    FormFindingOptions referenceOptions = designLoadOptions;
    referenceOptions.considerLoads = false;
    referenceOptions.considerSelfWeight = false;
    referenceOptions.activeLoadGroupIds.clear();
    referenceOptions.loadGroupFactors.clear();
    referenceOptions.considerGroundContact = false;
    FormFindingResult reference;
    bool referenceConverged = false;
    if (referenceInitialGuess.size() > 0) {
        referenceOptions.initialGuess = referenceInitialGuess;
        reference = tryEquilibrium(baselineModel, referenceOptions, options);
        referenceConverged = reference.exitFlag > 0;
    }
    if (!referenceConverged) {
        // 设计流程给出的初值与当前模型不匹配时退回几何默认初值。
        referenceOptions.initialGuess = Vector();
        reference = runEquilibrium(baselineModel, referenceOptions, options);
    }
    if (reference.exitFlag <= 0) {
        throw std::runtime_error("Global stability reference equilibrium did not converge.");
    }
    if (referenceStateOut != nullptr) {
        *referenceStateOut = reference;
    }
    result.dofNumber = reference.dofNumber;
    result.constraintNumber = reference.constraintNumber;
    result.referenceSpan = referenceSpanOf(reference.solvedNodeTable);

    const CasadiEquilibriumSystem referenceSystem = CasadiEquilibriumSystemBuilder::build(reference.tables);
    if (reference.solution.size() != referenceSystem.unknownNumber) {
        throw std::runtime_error("Global stability: state vector does not match the equilibrium system.");
    }
    const Vector q0 = reference.solution.head(referenceSystem.dofNumber);

    // ---------------- 2. 设计荷载平衡态 S1 ----------------
    report.stage(QStringLiteral("design_state"),
                 QStringLiteral("正在求解设计荷载平衡态..."), 2, kLinearSteps);
    FormFindingOptions designOptions = designLoadOptions;
    designOptions.considerGroundContact = false;
    designOptions.initialGuess = reference.solution;
    const FormFindingResult design = tryEquilibrium(baselineModel, designOptions, options);
    const bool designConverged = design.exitFlag > 0;

    // ---------------- 3. 线性屈曲 ----------------
    Matrix firstModeFull;
    if (!designConverged) {
        result.linearOk = false;
        result.linearMessage =
            QStringLiteral("设计荷载下静力平衡不收敛（设计荷载可能已超过结构极限荷载），未计算线性稳定系数。");
        result.warnings.push_back(result.linearMessage);
    } else if (!sameLayout(reference, design)) {
        result.linearOk = false;
        result.linearMessage =
            QStringLiteral("设计荷载作用在未与结构相连的节点上，荷载态与无荷载态自由度布置不同，未计算线性稳定系数。");
        result.warnings.push_back(result.linearMessage);
    } else {
        result.designMaxDisplacement = maxNodeTableDisplacement(design.solvedNodeTable, reference.solvedNodeTable);
        report.stage(QStringLiteral("tangent"),
                     QStringLiteral("正在计算无荷载态与设计荷载态的切线刚度..."), 3, kLinearSteps);
        const CasadiEquilibriumSystem designSystem = CasadiEquilibriumSystemBuilder::build(design.tables);
        const Tangent t0 = tangentAt(referenceSystem, reference.solution);
        const Tangent t1 = tangentAt(designSystem, design.solution);

        report.stage(QStringLiteral("projection"),
                     QStringLiteral("正在投影到约束零空间..."), 4, kLinearSteps);
        const SparseMatrix basis = constraintSpaceOf(t0.constraints, referenceSystem.dofNumber);
        result.projectedDofNumber = static_cast<int>(basis.cols());
        if (basis.cols() <= 0) {
            throw std::runtime_error("Global stability analysis has no unconstrained DOF after projection.");
        }
        const SparseMatrix k0 = project(t0.stiffness, basis);
        const SparseMatrix k1 = project(t1.stiffness, basis);
        SparseMatrix deltaK = k1 - k0;
        deltaK = symmetrized(deltaK);
        // 约束非线性（刚体姿态、运动副）时零空间随构形变化，荷载态的正定性在其自身零空间上判断。
        const SparseMatrix designBasis = constraintSpaceOf(t1.constraints, designSystem.dofNumber);
        result.designLoadStiffnessPositive =
            projectedStiffnessInertia(project(t1.stiffness, designBasis)).positiveDefinite;
        if (!result.designLoadStiffnessPositive) {
            result.warnings.push_back(QStringLiteral("设计荷载态切线刚度不正定：设计荷载下结构已处于失稳或临界状态。"));
        }

        report.stage(QStringLiteral("eigen"),
                     QStringLiteral("正在求解屈曲特征值..."), 5, kLinearSteps);
        const LinearBucklingEigenResult eigen =
            solveLinearBucklingEigenproblem(k0,
                                            deltaK,
                                            std::max(1, options.bucklingModeCount),
                                            options.eigenSolver,
                                            options.eigenvalueTolerance,
                                            options.maxEigenIterations);
        result.linearOk = eigen.ok;
        result.linearMessage = eigen.message;
        result.eigenSolverUsed = eigen.solverUsed;
        if (!eigen.ok) {
            result.warnings.push_back(eigen.message);
        } else {
            result.bucklingFactors = eigen.factors;
            if (eigen.factors.size() > 0) {
                result.linearFactor = eigen.factors(0);
                const Matrix fullModes = basis * eigen.modes;
                firstModeFull = fullModes.col(0);
                result.bucklingModeNodeTables = buildModeNodeTables(reference.tables,
                                                                    referenceSystem,
                                                                    q0,
                                                                    fullModes,
                                                                    result.referenceSpan);
            } else if (!eigen.message.isEmpty()) {
                result.warnings.push_back(eigen.message);
            }
        }
    }
    report.stage(QStringLiteral("linear_done"),
                 std::isfinite(result.linearFactor)
                     ? QStringLiteral("线性稳定系数 λ1 = %1").arg(result.linearFactor, 0, 'g', 5)
                     : QStringLiteral("线性屈曲分析结束"),
                 6, kLinearSteps);

    if (!options.computeNonlinear) {
        return result;
    }

    // ---------------- 4. 非线性全过程 ----------------
    result.nonlinearComputed = true;
    const bool wantImperfection =
        options.imperfectionMode.trimmed().toLower() == QStringLiteral("first_mode");
    double amplitude = options.imperfectionAmplitude > 0.0
                           ? options.imperfectionAmplitude
                           : (options.imperfectionSpanDivisor > 0.0
                                  ? result.referenceSpan / options.imperfectionSpanDivisor
                                  : 0.0);
    Matrix unitImperfectionField;
    if (wantImperfection) {
        if (firstModeFull.size() <= 0) {
            result.warnings.push_back(QStringLiteral("未得到一阶屈曲模态，非线性分析按无缺陷的完善结构计算。"));
        } else if (!options.geometryUpdater) {
            result.warnings.push_back(QStringLiteral("未提供缺陷几何更新器，非线性分析按无缺陷的完善结构计算。"));
        } else if (!(amplitude > 0.0)) {
            result.warnings.push_back(QStringLiteral("缺陷幅值为 0，非线性分析按无缺陷的完善结构计算。"));
        } else {
            unitImperfectionField = linearizedDisplacementField(referenceSystem, q0, firstModeFull.col(0));
            const double maxDisp = maxRowNorm(unitImperfectionField);
            if (unitImperfectionField.rows() != reference.tables.nodeTable.rows()
                || unitImperfectionField.cols() != 3) {
                unitImperfectionField.resize(0, 0);
                result.warnings.push_back(QStringLiteral("屈曲模态与节点表维数不一致，非线性分析按无缺陷的完善结构计算。"));
            } else if (maxDisp > 1.0e-14) {
                unitImperfectionField /= maxDisp;
            } else {
                unitImperfectionField.resize(0, 0);
                result.warnings.push_back(QStringLiteral("一阶屈曲模态没有节点平动分量，非线性分析按无缺陷的完善结构计算。"));
            }
        }
    }
    const bool useImperfection = unitImperfectionField.size() > 0;
    if (!useImperfection) {
        amplitude = 0.0;
    }
    result.imperfectionDescription =
        useImperfection
            ? QStringLiteral("一阶屈曲模态，幅值 %1 m（跨度 %2 m%3）")
                  .arg(amplitude, 0, 'g', 4)
                  .arg(result.referenceSpan, 0, 'g', 5)
                  .arg(options.imperfectionAmplitude > 0.0
                           ? QString()
                           : QStringLiteral(" 的 1/%1").arg(options.imperfectionSpanDivisor, 0, 'g', 4))
            : QStringLiteral("无（完善结构）");

    std::vector<double> signs{1.0};
    if (useImperfection && options.imperfectionBothSigns) {
        signs.push_back(-1.0);
    }

    double maxFactor = options.maxLoadFactor;
    if (!(maxFactor > 0.0)) {
        maxFactor = std::isfinite(result.linearFactor)
                        ? std::max(1.2 * result.linearFactor, 1.5 * options.requiredFactor)
                        : std::max(10.0, 2.0 * options.requiredFactor);
        maxFactor = std::min(maxFactor, 1.0e4);
    }
    LoadFactorSearchOptions searchOptions;
    searchOptions.maxLoadFactor = maxFactor;
    searchOptions.initialIncrement =
        options.initialLoadIncrement > 0.0 ? options.initialLoadIncrement : maxFactor / 15.0;
    searchOptions.relativeTolerance = options.loadFactorTolerance;
    searchOptions.maxSolves = options.maxNonlinearSolves;

    const std::vector<int> activeIds = activeLoadGroupIds(baselineModel, designLoadOptions);
    const bool rebuildSystemEachStep = hasLoadDependentStiffness(baselineModel, activeIds);
    const int runCount = static_cast<int>(signs.size());

    for (int runIndex = 0; runIndex < runCount; ++runIndex) {
        GlobalStabilityNonlinearRun run;
        run.imperfectionSign = signs[static_cast<std::size_t>(runIndex)];
        run.imperfectionAmplitude = amplitude;

        gt::model::GuiModel runModel = baselineModel;
        if (useImperfection) {
            Matrix imperfectTable = reference.tables.nodeTable;
            imperfectTable.block(0, 1, unitImperfectionField.rows(), 3) +=
                run.imperfectionSign * amplitude * unitImperfectionField;
            gt::model::GuiModel imperfect;
            if (!options.geometryUpdater(baselineModel, imperfectTable, &imperfect)) {
                throw std::runtime_error("Failed to apply the initial geometric imperfection.");
            }
            preserveLineElementStrains(baselineModel, &imperfect);
            applyBeamReferenceImperfections(baselineModel, imperfect);
            runModel = std::move(imperfect);
        }

        const QString runLabel =
            useImperfection
                ? QStringLiteral("缺陷方向 %1").arg(run.imperfectionSign > 0.0 ? QStringLiteral("+") : QStringLiteral("−"))
                : QStringLiteral("完善结构");

        Vector previousSolution;
        std::unique_ptr<CasadiEquilibriumSystem> system;

        auto solveAt = [&](double loadFactor, const Vector& initialGuess) {
            FormFindingOptions stepOptions = scaledLoadOptions(runModel, designLoadOptions, loadFactor);
            stepOptions.considerGroundContact = false;
            stepOptions.initialGuess = initialGuess;
            ++run.solveCount;
            return tryEquilibrium(runModel, stepOptions, options);
        };
        auto inertiaAt = [&](const FormFindingResult& step) {
            if (!system || rebuildSystemEachStep || step.solution.size() != system->unknownNumber) {
                system = std::make_unique<CasadiEquilibriumSystem>(
                    CasadiEquilibriumSystemBuilder::build(step.tables));
            }
            const Tangent tangent = tangentAt(*system, step.solution);
            const SparseMatrix basis = constraintSpaceOf(tangent.constraints, system->dofNumber);
            return projectedStiffnessInertia(project(tangent.stiffness, basis));
        };

        // λ = 0 平衡态：位移的零点。模型几何不一定处于预应力平衡，不能拿它当零点。
        Matrix zeroNodeTable;
        report.stage(QStringLiteral("nonlinear_step"),
                     QStringLiteral("%1 | 无荷载平衡态求解中...").arg(runLabel),
                     runIndex + 1,
                     runCount);
        FormFindingResult zero = solveAt(0.0, reference.solution);
        if (zero.exitFlag <= 0) {
            zero = solveAt(0.0, Vector());
        }
        if (zero.exitFlag > 0) {
            zeroNodeTable = zero.solvedNodeTable;
            previousSolution = zero.solution;
            const StiffnessInertia inertia = inertiaAt(zero);
            if (inertia.positiveDefinite) {
                GlobalStabilityPathPoint point;
                point.converged = true;
                point.stiffnessPositive = true;
                point.accepted = true;
                point.minPivotRatio = inertia.minPivotRatio;
                run.path.push_back(point);
                run.acceptedLoadFactors.push_back(0.0);
                run.acceptedNodeTables.push_back(zero.solvedNodeTable);
                report.pathPoint(runIndex + 1, runCount, 0.0, 0.0,
                                 QStringLiteral("%1 | 无荷载平衡态").arg(runLabel));
            } else {
                result.warnings.push_back(
                    QStringLiteral("%1：无荷载状态切线刚度不正定（机构或已失稳），仅靠荷载维持刚度。").arg(runLabel));
            }
        } else {
            result.warnings.push_back(QStringLiteral("%1：无荷载平衡态不收敛，位移从模型几何起算。").arg(runLabel));
        }

        // 只用一次很小的、应当收敛的荷载步确定弧长方向，随后整条路径都用弧长法。
        bool seeded = false;
        Vector seedSolution;
        double seedFactor = 0.0;
        if (zero.exitFlag > 0 && previousSolution.size() == zero.solution.size() && zero.solution.size() > 0) {
            double factor = std::min(maxFactor, std::max(1.0e-8, kProbeIncrementRatio * searchOptions.initialIncrement));
            for (int attempt = 0; attempt < 4; ++attempt) {
                report.stage(QStringLiteral("nonlinear_step"),
                             QStringLiteral("%1 | 弧长起步 λ = %2").arg(runLabel).arg(factor, 0, 'g', 5),
                             runIndex + 1,
                             runCount);
                const FormFindingResult probe = solveAt(factor, previousSolution);
                if (probe.exitFlag <= 0) {
                    factor *= 0.25;
                    continue;
                }
                const StiffnessInertia inertia = inertiaAt(probe);
                if (!inertia.positiveDefinite) {
                    factor *= 0.25;
                    continue;
                }
                GlobalStabilityPathPoint point;
                point.loadFactor = factor;
                point.maxDisplacement = maxNodeTableDisplacement(
                    probe.solvedNodeTable, zeroNodeTable.size() > 0 ? zeroNodeTable : probe.solvedNodeTable);
                point.converged = true;
                point.stiffnessPositive = true;
                point.accepted = true;
                point.minPivotRatio = inertia.minPivotRatio;
                run.path.push_back(point);
                run.acceptedLoadFactors.push_back(factor);
                run.acceptedNodeTables.push_back(probe.solvedNodeTable);
                report.pathPoint(runIndex + 1, runCount, factor, point.maxDisplacement,
                                 QStringLiteral("%1 | 弧长起步 λ = %2").arg(runLabel).arg(factor, 0, 'g', 5));
                seedSolution = probe.solution;
                seedFactor = factor;
                seeded = true;
                break;
            }
        }
        if (!seeded) {
            run.criticalFactor = 0.0;
            run.terminationReason = QStringLiteral("no_convergence");
            if (zero.exitFlag > 0) {
                result.warnings.push_back(
                    QStringLiteral("%1：很小的荷载步也不能得到稳定平衡，非线性稳定系数取 0。").arg(runLabel));
            }
        } else {
            run.criticalFactor = seedFactor;
            QStringList pathWarnings;
            traceLimitPoint(runModel, designLoadOptions, options, zero, zero.solution, 0.0,
                            seedSolution, seedFactor, maxFactor, run, report, runIndex, runCount, pathWarnings);
            for (const auto& warning : pathWarnings) result.warnings.push_back(warning);
        }
        result.nonlinearRuns.push_back(std::move(run));
    }

    for (int idx = 0; idx < static_cast<int>(result.nonlinearRuns.size()); ++idx) {
        const GlobalStabilityNonlinearRun& run = result.nonlinearRuns[static_cast<std::size_t>(idx)];
        if (result.governingRunIndex < 0
            || run.criticalFactor
                   < result.nonlinearRuns[static_cast<std::size_t>(result.governingRunIndex)].criticalFactor) {
            result.governingRunIndex = idx;
        }
    }
    if (result.governingRunIndex >= 0) {
        const GlobalStabilityNonlinearRun& governing =
            result.nonlinearRuns[static_cast<std::size_t>(result.governingRunIndex)];
        result.nonlinearFactor = governing.criticalFactor;
        result.nonlinearIsLowerBound = governing.reachedMaxFactor;
        result.nonlinearTerminationReason = governing.terminationReason;
        if (governing.reachedMaxFactor) {
            result.warnings.push_back(
                QStringLiteral("荷载系数加到 %1 仍未失稳，非线性稳定系数 K ≥ %1；如需准确值请增大最大荷载系数。")
                    .arg(governing.criticalFactor, 0, 'g', 5));
        }
        if (governing.criticalFactor < 1.0 && !governing.reachedMaxFactor && std::isfinite(result.linearFactor)) {
            result.warnings.push_back(
                QStringLiteral("设计荷载已超过非线性稳定承载力（K < 1），线性稳定系数取自设计荷载态切线刚度，仅供参考。"));
        }
        if (governing.terminationReason == QStringLiteral("max_solves")) {
            result.warnings.push_back(QStringLiteral("达到最大求解次数，非线性稳定系数未完全收敛到设定精度。"));
        }
    }
    return result;
}

} // namespace gt::analysis
