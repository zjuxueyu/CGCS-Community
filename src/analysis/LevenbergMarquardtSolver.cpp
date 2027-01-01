#include "analysis/LevenbergMarquardtSolver.h"
#include "analysis/LevenbergMarquardtXSolver.h"
#include "analysis/LowRankSystem.h"

#include <QDateTime>

#include <Eigen/Cholesky>
#ifdef GT_HAS_MKL_PARDISO
#include <Eigen/PardisoSupport>
#endif
#include <Eigen/SparseCholesky>
#include <Eigen/SparseLU>
#include <Eigen/SparseQR>
#include <Eigen/QR>
#include <Eigen/SVD>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <vector>
#include <stdexcept>
#include <utility>
#include <cstdlib>

namespace {

using gt::analysis::FormFindingIteration;
using gt::analysis::FormFindingOptions;
using gt::analysis::LevenbergMarquardtOutput;
using gt::analysis::LevenbergMarquardtResult;
using gt::analysis::LowRankFunction;
using gt::analysis::LowRankUpdate;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;

constexpr double kMinCentralDifferenceStep = 1.0e-6;
constexpr double kLineSearchReduction = 0.5;
constexpr int kMaxLineSearchSteps = 16;
constexpr double kMinLineSearchScale = 1.0e-2;
constexpr int kMaxConsecutiveRejectedSteps = 64;
constexpr double kMaxDenseFallbackBytes = 1.0 * 1024.0 * 1024.0 * 1024.0;
constexpr double kDiagonalDampingRelativeFloor = 1.0e-12;
constexpr double kDiagonalDampingAbsoluteFloor = 1.0e-18;
constexpr double kDiagonalDampingMedianFloor = 1.0e-6;
constexpr double kUnitDampingMaxLambda = 1.0e-10;
// Damped Newton: consecutive full steps allowed without residual decrease (watchdog) before
// the best iterate is restored and the solve gives up.
constexpr int kNewtonWatchdogSteps = 10;

FormFindingIteration makeIteration(int iteration,
                                   double residualNorm,
                                   double lambda,
                                   double stepNorm,
                                   bool accepted) {
    FormFindingIteration info;
    info.iteration = iteration;
    info.residualNorm = residualNorm;
    info.lambda = lambda;
    info.stepNorm = stepNorm;
    info.accepted = accepted;
    info.timestamp = QDateTime::currentDateTimeUtc();
    return info;
}

// Iteration record of a solver with watchdog steps: residual monitors get the best residual so
// far (what the solve returns if it stops here), so the excursions of tolerated full steps are
// not plotted; the residual at the current iterate stays available as trialResidualNorm.
FormFindingIteration makeWatchdogIteration(int iteration,
                                           double residualNorm,
                                           double bestResidualNorm,
                                           double lambda,
                                           double stepNorm,
                                           bool accepted) {
    FormFindingIteration info =
        makeIteration(iteration, std::min(bestResidualNorm, residualNorm), lambda, stepNorm, accepted);
    info.trialResidualNorm = residualNorm;
    return info;
}

double elapsedMilliseconds(const std::chrono::steady_clock::time_point& startTime,
                           const std::chrono::steady_clock::time_point& endTime) {
    return std::chrono::duration<double, std::milli>(endTime - startTime).count();
}

bool emitIteration(const FormFindingOptions& options, const FormFindingIteration& iteration) {
    if (!options.iterationCallback) {
        return false;
    }
    return options.iterationCallback(iteration);
}

Vector evaluateFunction(const std::function<Vector(const Vector&)>& residualFunction,
                        const Vector& x,
                        int* functionCount) {
    if (functionCount != nullptr) {
        ++(*functionCount);
    }
    return residualFunction(x);
}

bool denseFallbackAllowed(int rows, int cols) {
    if (rows <= 0 || cols <= 0) {
        return true;
    }
    const long double bytes = static_cast<long double>(rows)
                              * static_cast<long double>(cols)
                              * static_cast<long double>(sizeof(double));
    return bytes <= static_cast<long double>(kMaxDenseFallbackBytes);
}

QString denseFallbackBlockedMessage(int rows, int cols) {
    const long double gib = static_cast<long double>(rows)
                            * static_cast<long double>(cols)
                            * static_cast<long double>(sizeof(double))
                            / (1024.0L * 1024.0L * 1024.0L);
    return QStringLiteral("dense_fallback_blocked_%1x%2_%3GiB")
        .arg(rows)
        .arg(cols)
        .arg(static_cast<double>(gib), 0, 'f', 2);
}

bool preferEigenLinearSolver() {
    const char* raw = std::getenv("GT_LINEAR_SOLVER");
    if (raw == nullptr) {
        return false;
    }
    const QString value = QString::fromLocal8Bit(raw).trimmed().toLower();
    return value == QStringLiteral("eigen")
           || value == QStringLiteral("original")
           || value == QStringLiteral("legacy");
}

std::pair<Vector, QString> solveSparseSystemWithPardiso(const SparseMatrix& system,
                                                        const Vector& rhs) {
#ifdef GT_HAS_MKL_PARDISO
    if (preferEigenLinearSolver() || system.rows() <= 0 || system.cols() <= 0) {
        return {Vector(), QString()};
    }

    using PardisoSparseMatrix = Eigen::SparseMatrix<double, Eigen::ColMajor, long long>;
    std::vector<Eigen::Triplet<double, long long>> triplets;
    triplets.reserve(static_cast<std::size_t>(system.nonZeros()));
    for (int outer = 0; outer < system.outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(system, outer); it; ++it) {
            triplets.emplace_back(static_cast<long long>(it.row()),
                                  static_cast<long long>(it.col()),
                                  it.value());
        }
    }
    PardisoSparseMatrix pardisoSystem(system.rows(), system.cols());
    pardisoSystem.setFromTriplets(triplets.begin(), triplets.end());
    pardisoSystem.makeCompressed();

    Eigen::PardisoLLT<PardisoSparseMatrix, Eigen::Upper> llt;
    llt.compute(pardisoSystem);
    if (llt.info() == Eigen::Success) {
        const Vector solution = llt.solve(rhs);
        if (llt.info() == Eigen::Success && solution.allFinite()) {
            return {solution, QStringLiteral("pardiso_llt")};
        }
    }

    Eigen::PardisoLDLT<PardisoSparseMatrix, Eigen::Upper> ldlt;
    ldlt.compute(pardisoSystem);
    if (ldlt.info() == Eigen::Success) {
        const Vector solution = ldlt.solve(rhs);
        if (ldlt.info() == Eigen::Success && solution.allFinite()) {
            return {solution, QStringLiteral("pardiso_ldlt")};
        }
    }
#else
    Q_UNUSED(system);
    Q_UNUSED(rhs);
#endif
    return {Vector(), QString()};
}

Matrix centralDifferenceJacobian(const std::function<Vector(const Vector&)>& residualFunction,
                                 const Vector& x,
                                 const Vector& baseResidual,
                                 double epsilon,
                                 int* functionCount) {
    Matrix jacobian = Matrix::Zero(baseResidual.size(), x.size());
    for (int idx = 0; idx < x.size(); ++idx) {
        const double step = epsilon * std::max(std::abs(x(idx)), 1.0);
        Vector xPlus = x;
        Vector xMinus = x;
        xPlus(idx) += step;
        xMinus(idx) -= step;
        const Vector fPlus = evaluateFunction(residualFunction, xPlus, functionCount);
        const Vector fMinus = evaluateFunction(residualFunction, xMinus, functionCount);
        jacobian.col(idx) = (fPlus - fMinus) / (2.0 * step);
    }
    return jacobian;
}

Vector dampingDiagonalFromNormalDiagonal(const Vector& normalDiagonal) {
    if (normalDiagonal.size() <= 0) {
        return Vector();
    }

    double maxDiagonal = 0.0;
    for (int idx = 0; idx < normalDiagonal.size(); ++idx) {
        const double value = normalDiagonal(idx);
        if (std::isfinite(value)) {
            maxDiagonal = std::max(maxDiagonal, std::abs(value));
        }
    }

    // Directions with (almost) no stiffness still get damped: never less than a fraction of a
    // typical column. In the solver's units a typical column is O(1); relative to the largest
    // diagonal alone the floor vanishes there and near-singular directions go undamped.
    std::vector<double> sorted(normalDiagonal.data(), normalDiagonal.data() + normalDiagonal.size());
    std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(sorted.size() / 2), sorted.end());
    const double median = std::isfinite(sorted[sorted.size() / 2]) ? std::abs(sorted[sorted.size() / 2]) : 0.0;
    const double floor = maxDiagonal > 0.0
                             ? std::max({maxDiagonal * kDiagonalDampingRelativeFloor,
                                         median * kDiagonalDampingMedianFloor,
                                         kDiagonalDampingAbsoluteFloor})
                             : 1.0;
    Vector damping = Vector::Constant(normalDiagonal.size(), floor);
    for (int idx = 0; idx < normalDiagonal.size(); ++idx) {
        const double value = normalDiagonal(idx);
        if (std::isfinite(value)) {
            damping(idx) = std::max(std::abs(value), floor);
        }
    }
    return damping;
}

Vector denseNormalDiagonal(const Matrix& jacobian) {
    Vector diagonal = Vector::Zero(jacobian.cols());
    for (int col = 0; col < jacobian.cols(); ++col) {
        diagonal(col) = jacobian.col(col).squaredNorm();
    }
    return diagonal;
}

Vector sparseNormalDiagonal(const SparseMatrix& jacobian) {
    Vector diagonal = Vector::Zero(jacobian.cols());
    for (int outer = 0; outer < jacobian.outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(jacobian, outer); it; ++it) {
            const int col = static_cast<int>(it.col());
            if (col >= 0 && col < diagonal.size()) {
                diagonal(col) += it.value() * it.value();
            }
        }
    }
    return diagonal;
}

void addDiagonalDamping(Matrix* system, const Vector& dampingDiagonal, double lambda) {
    if (system == nullptr) {
        return;
    }
    const double dampingScale = std::max(lambda, 0.0);
    const int count = std::min<int>(system->rows(), dampingDiagonal.size());
    for (int idx = 0; idx < count; ++idx) {
        (*system)(idx, idx) += dampingScale * dampingDiagonal(idx);
    }
}

void addDiagonalDamping(SparseMatrix* system, const Vector& dampingDiagonal, double lambda) {
    if (system == nullptr) {
        return;
    }
    const double dampingScale = std::max(lambda, 0.0);
    const int count = std::min<int>(system->rows(), dampingDiagonal.size());
    for (int idx = 0; idx < count; ++idx) {
        system->coeffRef(idx, idx) += dampingScale * dampingDiagonal(idx);
    }
    system->makeCompressed();
}

void addUnitDamping(Matrix* system, double lambda) {
    if (system == nullptr) {
        return;
    }
    const double dampingScale = std::max(lambda, 0.0);
    const int count = std::min(system->rows(), system->cols());
    for (int idx = 0; idx < count; ++idx) {
        (*system)(idx, idx) += dampingScale;
    }
}

void addUnitDamping(SparseMatrix* system, double lambda) {
    if (system == nullptr) {
        return;
    }
    const double dampingScale = std::max(lambda, 0.0);
    const int count = std::min(system->rows(), system->cols());
    for (int idx = 0; idx < count; ++idx) {
        system->coeffRef(idx, idx) += dampingScale;
    }
    system->makeCompressed();
}

std::pair<Vector, QString> solveDampedLeastSquares(const Matrix& jacobian,
                                                   const Vector& residual,
                                                   double lambda) {
    const Matrix jtj = jacobian.transpose() * jacobian;
    Matrix system = jtj;
    addDiagonalDamping(&system, dampingDiagonalFromNormalDiagonal(denseNormalDiagonal(jacobian)), lambda);
    const Vector rhs = jacobian.transpose() * residual;

    Eigen::LLT<Matrix> llt(system);
    if (llt.info() == Eigen::Success) {
        return {-llt.solve(rhs), QStringLiteral("llt")};
    }

    Eigen::LDLT<Matrix> ldlt(system);
    if (ldlt.info() == Eigen::Success) {
        return {-ldlt.solve(rhs), QStringLiteral("ldlt")};
    }

    const Eigen::JacobiSVD<Matrix> svd(system, Eigen::ComputeThinU | Eigen::ComputeThinV);
    return {-svd.solve(rhs), QStringLiteral("svd")};
}

std::pair<Vector, QString> solveSparseDampedLeastSquares(const SparseMatrix& jacobian,
                                                         const Vector& residual,
                                                         double lambda) {
    SparseMatrix system = jacobian.transpose() * jacobian;
    system.makeCompressed();
    addDiagonalDamping(&system, dampingDiagonalFromNormalDiagonal(sparseNormalDiagonal(jacobian)), lambda);

    const Vector rhs = jacobian.transpose() * residual;

    const auto pardisoSolve = solveSparseSystemWithPardiso(system, rhs);
    if (!pardisoSolve.second.isEmpty()) {
        return {-pardisoSolve.first, pardisoSolve.second};
    }

    Eigen::SimplicialLLT<SparseMatrix> llt;
    llt.compute(system);
    if (llt.info() == Eigen::Success) {
        const Vector solution = llt.solve(rhs);
        if (llt.info() == Eigen::Success && solution.allFinite()) {
            return {-solution, QStringLiteral("sparse_llt")};
        }
    }

    Eigen::SimplicialLDLT<SparseMatrix> ldlt;
    ldlt.compute(system);
    if (ldlt.info() == Eigen::Success) {
        const Vector solution = ldlt.solve(rhs);
        if (ldlt.info() == Eigen::Success && solution.allFinite()) {
            return {-solution, QStringLiteral("sparse_ldlt")};
        }
    }

    if (!denseFallbackAllowed(jacobian.rows(), jacobian.cols())) {
        return {Vector::Zero(jacobian.cols()),
                denseFallbackBlockedMessage(jacobian.rows(), jacobian.cols())};
    }
    return solveDampedLeastSquares(Matrix(jacobian), residual, lambda);
}

// Newton step J * delta = -residual from a direct sparse LU of the (square) Jacobian. Row scaling of
// the equations does not change this step, and unlike the normal equations it does not square the
// condition number (slender beams next to support multipliers reach cond(J) ~ 1e8). Returns an empty
// vector when J is singular or the solve is inaccurate, so the caller can fall back to least squares.
std::pair<Vector, QString> solveSparseNewtonStep(const SparseMatrix& jacobian, const Vector& residual) {
    if (jacobian.rows() != jacobian.cols() || jacobian.rows() != residual.size() || jacobian.rows() <= 0) {
        return {Vector(), QString()};
    }
    const auto accurate = [&](const Vector& delta) {
        return delta.allFinite()
               && (jacobian * delta + residual).norm() <= 1.0e-6 * std::max(residual.norm(), 1.0e-300);
    };
#ifdef GT_HAS_MKL_PARDISO
    if (!preferEigenLinearSolver()) {
        using PardisoSparseMatrix = Eigen::SparseMatrix<double, Eigen::ColMajor, long long>;
        std::vector<Eigen::Triplet<double, long long>> triplets;
        triplets.reserve(static_cast<std::size_t>(jacobian.nonZeros()));
        for (int outer = 0; outer < jacobian.outerSize(); ++outer) {
            for (SparseMatrix::InnerIterator it(jacobian, outer); it; ++it) {
                triplets.emplace_back(static_cast<long long>(it.row()), static_cast<long long>(it.col()), it.value());
            }
        }
        PardisoSparseMatrix pardisoSystem(jacobian.rows(), jacobian.cols());
        pardisoSystem.setFromTriplets(triplets.begin(), triplets.end());
        pardisoSystem.makeCompressed();
        Eigen::PardisoLU<PardisoSparseMatrix> lu;
        lu.compute(pardisoSystem);
        if (lu.info() == Eigen::Success) {
            const Vector delta = lu.solve(Vector(-residual));
            if (lu.info() == Eigen::Success && accurate(delta)) {
                return {delta, QStringLiteral("pardiso_lu")};
            }
        }
    }
#endif
    SparseMatrix compressed = jacobian;
    compressed.makeCompressed();
    Eigen::SparseLU<SparseMatrix, Eigen::COLAMDOrdering<int>> lu;
    lu.compute(compressed);
    if (lu.info() != Eigen::Success) {
        return {Vector(), QString()};
    }
    const Vector delta = lu.solve(Vector(-residual));
    if (lu.info() != Eigen::Success || !accurate(delta)) {
        return {Vector(), QString()};
    }
    return {delta, QStringLiteral("sparse_lu")};
}

// Auxiliary variables never participate in the nonlinear residual, convergence
// tests, or damping. Both augmented matrices can be indefinite, so use the
// checked sparse LU path, not the positive-definite normal-equation solver.
std::pair<Vector, QString> solveBorderedNewton(const SparseMatrix& base, const Vector& residual,
                                              const LowRankUpdate& update) {
    const int m = int(update.left.cols());
    const auto system = gt::analysis::borderedSystem(base, update.left, update.right,
                                                     -Matrix::Identity(m, m));
    Vector rhs = Vector::Zero(system.rows());
    rhs.head(residual.size()) = residual;
    auto step = solveSparseNewtonStep(system, rhs);
    if (step.first.size() != system.rows()) return {};
    step.first.conservativeResize(residual.size());
    const Vector error = base * step.first + update.left * (update.right.transpose() * step.first)
                         + residual;
    if (!(error.norm() <= 1.e-6 * std::max(residual.norm(), 1.e-300))) return {};
    step.second += QStringLiteral("_low_rank");
    return step;
}

void ensureSparseDiagonalPresent(SparseMatrix* matrix);

class BorderedNormalEquations {
    SparseMatrix normal_;
    Vector diagonal_, damping_, rhs_;

public:
    void prepare(const SparseMatrix& base, const LowRankUpdate& update, const Vector& residual) {
        const int n = int(base.cols()), m = int(update.left.cols());
        // J = B + U V^T. J^T J = B^T B + Q C Q^T, Q = [B^T U, V],
        // C = [0 I; I U^T U]. The full Gram block matters for shared nodes.
        Matrix q(n, 2 * m);
        q.leftCols(m).noalias() = base.transpose() * update.left;
        q.rightCols(m) = update.right;
        Matrix corner = Matrix::Zero(2 * m, 2 * m);  // -inverse(C)
        corner.topLeftCorner(m, m).noalias() = update.left.transpose() * update.left;
        corner.bottomLeftCorner(m, m).diagonal().setConstant(-1.);
        corner.topRightCorner(m, m).diagonal().setConstant(-1.);
        SparseMatrix local = base.transpose() * base;
        ensureSparseDiagonalPresent(&local);
        diagonal_ = local.diagonal();
        const Matrix correction = 2. * q.leftCols(m) + update.right * corner.topLeftCorner(m, m);
        const Vector fullDiagonal = diagonal_ +
            (correction.array() * update.right.array()).rowwise().sum().matrix();
        damping_ = dampingDiagonalFromNormalDiagonal(fullDiagonal);
        rhs_ = Vector::Zero(n + 2 * m);
        rhs_.head(n) = base.transpose() * residual +
                       update.right * (update.left.transpose() * residual);
        normal_ = gt::analysis::borderedSystem(local, q, q, corner);
    }

    std::pair<Vector, QString> solveStep(double lambda) {
        // A rejected trial only changes the physical diagonal.
        for (double shift = std::max(0., lambda);;) {
            for (int i = 0; i < diagonal_.size(); ++i)
                normal_.coeffRef(i, i) = diagonal_[i] + shift * damping_[i];
            auto step = solveSparseNewtonStep(normal_, rhs_);
            if (step.first.size() == normal_.cols()) {
                step.first.conservativeResize(diagonal_.size());
                step.second += QStringLiteral("_low_rank_lm");
                return step;
            }
            if (shift >= 1.e-4) return {};
            shift = std::min(1.e-4, std::max(shift * 10., 1.e-12));
        }
    }
};

std::pair<Vector, QString> solveUnitDampedLeastSquares(const Matrix& jacobian,
                                                       const Vector& residual,
                                                       double lambda) {
    Matrix system = jacobian.transpose() * jacobian;
    addUnitDamping(&system, lambda);
    const Vector rhs = jacobian.transpose() * residual;

    Eigen::LLT<Matrix> llt(system);
    if (llt.info() == Eigen::Success) {
        return {-llt.solve(rhs), QStringLiteral("unit_llt")};
    }

    Eigen::LDLT<Matrix> ldlt(system);
    if (ldlt.info() == Eigen::Success) {
        return {-ldlt.solve(rhs), QStringLiteral("unit_ldlt")};
    }

    const Eigen::JacobiSVD<Matrix> svd(system, Eigen::ComputeThinU | Eigen::ComputeThinV);
    return {-svd.solve(rhs), QStringLiteral("unit_svd")};
}

std::pair<Vector, QString> solveSparseUnitDampedLeastSquares(const SparseMatrix& jacobian,
                                                             const Vector& residual,
                                                             double lambda) {
    SparseMatrix system = jacobian.transpose() * jacobian;
    system.makeCompressed();
    addUnitDamping(&system, lambda);

    const Vector rhs = jacobian.transpose() * residual;

    const auto pardisoSolve = solveSparseSystemWithPardiso(system, rhs);
    if (!pardisoSolve.second.isEmpty()) {
        return {-pardisoSolve.first, QStringLiteral("unit_") + pardisoSolve.second};
    }

    Eigen::SimplicialLLT<SparseMatrix> llt;
    llt.compute(system);
    if (llt.info() == Eigen::Success) {
        const Vector solution = llt.solve(rhs);
        if (llt.info() == Eigen::Success && solution.allFinite()) {
            return {-solution, QStringLiteral("unit_sparse_llt")};
        }
    }

    Eigen::SimplicialLDLT<SparseMatrix> ldlt;
    ldlt.compute(system);
    if (ldlt.info() == Eigen::Success) {
        const Vector solution = ldlt.solve(rhs);
        if (ldlt.info() == Eigen::Success && solution.allFinite()) {
            return {-solution, QStringLiteral("unit_sparse_ldlt")};
        }
    }

    if (!denseFallbackAllowed(jacobian.rows(), jacobian.cols())) {
        return {Vector::Zero(jacobian.cols()),
                denseFallbackBlockedMessage(jacobian.rows(), jacobian.cols())};
    }
    return solveUnitDampedLeastSquares(Matrix(jacobian), residual, lambda);
}

std::pair<Vector, QString> solveLinearSystem(const Matrix& system,
                                             const Vector& rhs) {
    Eigen::LLT<Matrix> llt(system);
    if (llt.info() == Eigen::Success) {
        return {llt.solve(rhs), QStringLiteral("chol")};
    }

    Eigen::LDLT<Matrix> ldlt(system);
    if (ldlt.info() == Eigen::Success) {
        return {ldlt.solve(rhs), QStringLiteral("ldlt")};
    }

    const Eigen::JacobiSVD<Matrix> svd(system, Eigen::ComputeThinU | Eigen::ComputeThinV);
    return {svd.solve(rhs), QStringLiteral("svd")};
}

std::pair<Vector, QString> solveLeastSquares(const Matrix& system,
                                             const Vector& rhs) {
    if (system.size() <= 0) {
        return {Vector::Zero(system.cols()), QStringLiteral("svd")};
    }

    const Eigen::JacobiSVD<Matrix> svd(system, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const Vector singularValues = svd.singularValues();
    if (singularValues.size() <= 0) {
        return {Vector::Zero(system.cols()), QStringLiteral("svd")};
    }

    const double maxSingularValue = singularValues.maxCoeff();
    const double tolerance = std::max(system.rows(), system.cols())
                             * std::numeric_limits<double>::epsilon()
                             * maxSingularValue;

    Vector inverseValues = Vector::Zero(singularValues.size());
    for (int idx = 0; idx < singularValues.size(); ++idx) {
        if (singularValues(idx) > tolerance) {
            inverseValues(idx) = 1.0 / singularValues(idx);
        }
    }

    const Vector rhsProjected = svd.matrixU().transpose() * rhs;
    return {svd.matrixV() * (inverseValues.asDiagonal() * rhsProjected.head(singularValues.size())),
            QStringLiteral("svd")};
}

double decreaseLambda(double lambda, double alphaUsed, double minLambda) {
    const double floor = gt::analysis::normalizedLmMinLambda(minLambda);
    if (lambda <= floor) {
        return 0.0;
    }
    const auto clampToFloorOrZero = [floor](double candidate) {
        if (candidate < floor) {
            return floor;
        }
        return candidate;
    };
    if (alphaUsed >= 0.99) {
        return clampToFloorOrZero(lambda * 0.05);
    }
    if (alphaUsed >= 0.49) {
        return clampToFloorOrZero(lambda * 0.5);
    }
    return clampToFloorOrZero(lambda * 0.8);
}

double decreaseUnitDampingLambda(double lambda, double alphaUsed, double minLambda) {
    const double floor =
        std::min(gt::analysis::normalizedLmMinLambda(minLambda), kUnitDampingMaxLambda);
    const double current = std::clamp(lambda, floor, kUnitDampingMaxLambda);
    if (alphaUsed >= 0.99) {
        return std::max(current * 0.5, floor);
    }
    if (alphaUsed >= 0.49) {
        return std::max(current * 0.8, floor);
    }
    return std::max(current * 0.95, floor);
}

double increaseLambda(double lambda, double lambdaFactor, double maxLambda) {
    const double growthFactor = std::max(2.0, std::sqrt(std::max(lambdaFactor, 2.0)));
    if (lambda <= 0.0) {
        return std::min(gt::analysis::defaultLmMinLambda() * growthFactor, maxLambda);
    }
    return std::min(lambda * growthFactor, maxLambda);
}

QString normalizedAlgorithmName(const FormFindingOptions& options) {
    return gt::analysis::normalizedFormFindingAlgorithm(options.solverAlgorithm);
}

void recordLinearSolveMethod(LevenbergMarquardtOutput* output, const QString& methodName) {
    if (output == nullptr) {
        return;
    }
    output->linearSolveMethod = methodName;
    if (methodName == QStringLiteral("chol")) {
        ++output->linearSolveCholCount;
    } else if (methodName == QStringLiteral("ldlt")
               || methodName == QStringLiteral("sparse_ldlt")
               || methodName == QStringLiteral("pardiso_ldlt")) {
        ++output->linearSolveLdltCount;
    } else if (methodName == QStringLiteral("svd")) {
        ++output->linearSolveSvdCount;
    } else if (methodName == QStringLiteral("llt")
               || methodName == QStringLiteral("sparse_llt")
               || methodName == QStringLiteral("pardiso_llt")) {
        ++output->linearSolveLltCount;
    }
}

struct TrialStepResult {
    bool accepted = false;
    Vector x;
    Vector residual;
    double residualNorm = 0.0;
    double alphaUsed = 0.0;
};

TrialStepResult tryBacktrackingStep(const std::function<Vector(const Vector&)>& residualFunction,
                                    const Vector& x,
                                    const Vector& residual,
                                    double residualNorm,
                                    const Vector& delta,
                                    int* functionCount,
                                    double* residualEvalTimeMs) {
    TrialStepResult result;
    result.x = x;
    result.residual = residual;
    result.residualNorm = residualNorm;
    double alpha = 1.0;

    for (int stepIndex = 0; stepIndex < kMaxLineSearchSteps; ++stepIndex) {
        const Vector trialX = x + alpha * delta;
        const auto startTime = std::chrono::steady_clock::now();
        const Vector trialResidual = evaluateFunction(residualFunction, trialX, functionCount);
        if (residualEvalTimeMs != nullptr) {
            *residualEvalTimeMs += elapsedMilliseconds(startTime, std::chrono::steady_clock::now());
        }
        const double trialNorm = gt::analysis::residualRmsNorm(trialResidual);
        if (trialNorm < residualNorm) {
            result.accepted = true;
            result.x = trialX;
            result.residual = trialResidual;
            result.residualNorm = trialNorm;
            result.alphaUsed = alpha;
            return result;
        }
        alpha *= kLineSearchReduction;
        if (alpha < kMinLineSearchScale) {
            result.alphaUsed = alpha;
            return result;
        }
    }

    result.alphaUsed = alpha;
    return result;
}

LevenbergMarquardtResult solveClassicLevenbergMarquardt(
    const std::function<Vector(const Vector&)>& residualFunction,
    const std::function<Matrix(const Vector&)>& jacobianFunction,
    const std::function<SparseMatrix(const Vector&)>& sparseJacobianFunction,
    const Vector& initialGuess,
    const FormFindingOptions& options) {
    LevenbergMarquardtResult result;
    result.output.algorithm = QStringLiteral("lm");

    Vector x = initialGuess;
    int functionCount = 0;
    const double lambdaFactor = std::max(options.lambdaFactor, 1.0);
    double lambda = std::max(options.initialLambda, 0.0);
    const double minLambda = gt::analysis::normalizedLmMinLambda(options.minLambda);
    if (lambda <= 0.0) {
        lambda = 1.0e-3;
    }

    auto stageStart = std::chrono::steady_clock::now();
    Vector residual = evaluateFunction(residualFunction, x, &functionCount);
    result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
    double residualNorm = gt::analysis::residualRmsNorm(residual);

    result.output.history.push_back(makeIteration(0, residualNorm, lambda, 0.0, true));
    if (emitIteration(options, result.output.history.back())) {
        result.x = x;
        result.residual = residual;
        result.exitFlag = -2;
        result.output.functionEvaluations = functionCount;
        result.output.lambda = lambda;
        return result;
    }

    int iter = 0;
    while (iter < options.maxIterations && residualNorm > options.residualTolerance) {
        bool usedSparseJacobian = false;
        SparseMatrix sparseJacobian;
        Matrix jacobian;
        stageStart = std::chrono::steady_clock::now();
        if (sparseJacobianFunction) {
            sparseJacobian = sparseJacobianFunction(x);
            usedSparseJacobian = true;
        } else {
            jacobian = jacobianFunction
                           ? jacobianFunction(x)
                           : centralDifferenceJacobian(residualFunction,
                                                       x,
                                                       residual,
                                                       options.finiteDifferenceStep,
                                                       &functionCount);
        }
        result.output.jacobianEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
        const int jacobianRows = usedSparseJacobian ? sparseJacobian.rows() : jacobian.rows();
        const int jacobianCols = usedSparseJacobian ? sparseJacobian.cols() : jacobian.cols();
        if (jacobianRows != residual.size() || jacobianCols != x.size()) {
            throw std::runtime_error("LevenbergMarquardtSolver received a Jacobian with inconsistent size.");
        }

        stageStart = std::chrono::steady_clock::now();
        Matrix system;
        Vector rhs;
        SparseMatrix sparseSystem;
        if (usedSparseJacobian) {
            sparseSystem = sparseJacobian.transpose() * sparseJacobian;
            sparseSystem.makeCompressed();
            addDiagonalDamping(&sparseSystem,
                               dampingDiagonalFromNormalDiagonal(sparseNormalDiagonal(sparseJacobian)),
                               lambda);
            rhs = sparseJacobian.transpose() * residual;
        } else {
            const Matrix jtj = jacobian.transpose() * jacobian;
            system = jtj;
            addDiagonalDamping(&system,
                               dampingDiagonalFromNormalDiagonal(denseNormalDiagonal(jacobian)),
                               lambda);
            rhs = jacobian.transpose() * residual;
        }
        result.output.normalEquationTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());

        stageStart = std::chrono::steady_clock::now();
        std::pair<Vector, QString> linearSolve;
        if (usedSparseJacobian) {
            linearSolve = solveSparseSystemWithPardiso(sparseSystem, rhs);
            Eigen::SimplicialLLT<SparseMatrix> llt;
            if (linearSolve.second.isEmpty()) {
            llt.compute(sparseSystem);
            if (llt.info() == Eigen::Success) {
                const Vector solution = llt.solve(rhs);
                if (llt.info() == Eigen::Success && solution.allFinite()) {
                    linearSolve = {solution, QStringLiteral("sparse_llt")};
                }
            }
            }
            if (linearSolve.second.isEmpty()) {
                Eigen::SimplicialLDLT<SparseMatrix> ldlt;
                ldlt.compute(sparseSystem);
                if (ldlt.info() == Eigen::Success) {
                    const Vector solution = ldlt.solve(rhs);
                    if (ldlt.info() == Eigen::Success && solution.allFinite()) {
                        linearSolve = {solution, QStringLiteral("sparse_ldlt")};
                    }
                }
            }
            if (linearSolve.second.isEmpty()) {
                if (!denseFallbackAllowed(sparseSystem.rows(), sparseSystem.cols())) {
                    throw std::runtime_error(
                        denseFallbackBlockedMessage(sparseSystem.rows(), sparseSystem.cols()).toStdString());
                }
                linearSolve = solveLinearSystem(Matrix(sparseSystem), rhs);
            }
        } else {
            linearSolve = solveLinearSystem(system, rhs);
        }
        const auto& [linearSolution, methodName] = linearSolve;
        result.output.linearSolveTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
        recordLinearSolveMethod(&result.output, methodName);
        const Vector delta = -linearSolution;
        const double stepNorm = delta.norm();

        const Vector trialX = x + delta;
        stageStart = std::chrono::steady_clock::now();
        const Vector trialResidual = evaluateFunction(residualFunction, trialX, &functionCount);
        result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
        const double trialNorm = gt::analysis::residualRmsNorm(trialResidual);

        Vector denominatorVector;
        if (usedSparseJacobian) {
            const Vector dampingDiagonal =
                dampingDiagonalFromNormalDiagonal(sparseNormalDiagonal(sparseJacobian));
            denominatorVector = std::max(lambda, 0.0) * dampingDiagonal.cwiseProduct(delta)
                                - sparseJacobian.transpose() * residual;
        } else {
            const Vector dampingDiagonal =
                dampingDiagonalFromNormalDiagonal(denseNormalDiagonal(jacobian));
            denominatorVector = std::max(lambda, 0.0) * dampingDiagonal.cwiseProduct(delta)
                                - jacobian.transpose() * residual;
        }
        const double denominator = delta.dot(denominatorVector);
        const double rho = std::abs(denominator) <= std::numeric_limits<double>::epsilon()
                               ? std::numeric_limits<double>::infinity()
                               : (residualNorm * residualNorm - trialNorm * trialNorm) / denominator;

        const bool accepted = rho > 0.0;
        if (accepted) {
            x = trialX;
            residual = trialResidual;
            residualNorm = trialNorm;
            lambda = decreaseLambda(lambda, 1.0, minLambda);
        } else {
            lambda = lambda * lambdaFactor;
            if (lambda > options.maxLambda) {
                result.exitFlag = -1;
            }
        }

        ++iter;
        result.output.history.push_back(makeIteration(iter, residualNorm, lambda, stepNorm, accepted));
        if (emitIteration(options, result.output.history.back())) {
            result.exitFlag = -2;
            break;
        }

        if (stepNorm < options.stepTolerance) {
            result.exitFlag = residualNorm <= options.residualTolerance ? 1 : 0;
            break;
        }
        if (result.exitFlag == -1 || result.exitFlag == -2) {
            break;
        }
    }

    result.x = x;
    result.residual = residual;
    result.output.iterations = iter;
    result.output.functionEvaluations = functionCount;
    result.output.lambda = lambda;

    if (result.exitFlag == 0 && residualNorm <= options.residualTolerance) {
        result.exitFlag = 1;
    }

    return result;
}

// Solves the LM damped least-squares step for the dense Jacobian path via QR on the stacked
// matrix [ scaledJ ; sqrt(lambda) * diag(sqrt(dampingDiagonal)) ] against [ -residual ; 0 ],
// which has the same solution as the normal equations (J^T J + lambda D) d = -J^T r but never
// forms J^T J, so the condition number is not squared. The sparse path uses CachedSparseQrSolver
// instead so the QR column ordering / symbolic analysis is reused across lambda values. Falls
// back to the normal-equation solver if the QR factorization does not succeed.
std::pair<Vector, QString> solveDenseQrDampedLeastSquares(const Matrix& scaledJacobian,
                                                          const Vector& dampingDiagonal,
                                                          const Vector& residual,
                                                          double lambda) {
    const int rows = scaledJacobian.rows();
    const int cols = scaledJacobian.cols();
    const double sqrtLambda = std::sqrt(std::max(lambda, 0.0));

    Matrix augmented = Matrix::Zero(rows + cols, cols);
    augmented.topRows(rows) = scaledJacobian;
    if (sqrtLambda > 0.0) {
        for (int col = 0; col < cols; ++col) {
            augmented(rows + col, col) = sqrtLambda * std::sqrt(std::max(dampingDiagonal(col), 0.0));
        }
    }

    Vector rhs = Vector::Zero(rows + cols);
    rhs.head(rows) = -residual;

    Eigen::ColPivHouseholderQR<Matrix> qr(augmented);
    const Vector solution = qr.solve(rhs);
    if (solution.allFinite()) {
        return {solution, QStringLiteral("dense_qr")};
    }
    return solveDampedLeastSquares(scaledJacobian, residual, lambda);
}

void ensureSparseDiagonalPresent(SparseMatrix* matrix) {
    if (matrix == nullptr) {
        return;
    }
    const int count = std::min<int>(matrix->rows(), matrix->cols());
    bool inserted = false;
    for (int idx = 0; idx < count; ++idx) {
        if (matrix->coeff(idx, idx) == 0.0) {
            matrix->coeffRef(idx, idx) += 0.0;
            inserted = true;
        }
    }
    if (inserted) {
        matrix->makeCompressed();
    }
}

// Both matrices must be compressed. True when the CSC index structure is identical,
// i.e. nonzero k refers to the same (row, col) in both matrices.
bool sparsePatternMatches(const SparseMatrix& a, const SparseMatrix& b) {
    if (a.rows() != b.rows() || a.cols() != b.cols() || a.nonZeros() != b.nonZeros()) {
        return false;
    }
    if (!a.isCompressed() || !b.isCompressed()) {
        return false;
    }
    if (!std::equal(a.outerIndexPtr(), a.outerIndexPtr() + a.outerSize() + 1, b.outerIndexPtr())) {
        return false;
    }
    return std::equal(a.innerIndexPtr(), a.innerIndexPtr() + a.nonZeros(), b.innerIndexPtr());
}

// Computes A^T A for a sequence of matrices sharing one sparsity pattern. The product
// pattern and a CSR view of A are built once (first call or pattern change); afterwards
// each call only reruns the numeric accumulation into the cached result, skipping
// Eigen's per-product pattern computation, sorting and allocation. Summation order
// differs from Eigen's product, so results match up to floating-point roundoff.
class CachedNormalMatrixBuilder {
public:
    const SparseMatrix& compute(const SparseMatrix& a) {
        if (!prepared_ || !patternMatches(a)) {
            prepare(a);
        }
        computeValues(a);
        return result_;
    }

private:
    bool patternMatches(const SparseMatrix& a) const {
        if (a.rows() != rows_ || a.cols() != cols_ || !a.isCompressed()
            || static_cast<std::size_t>(a.nonZeros()) != patternInner_.size()) {
            return false;
        }
        return std::equal(patternOuter_.begin(), patternOuter_.end(), a.outerIndexPtr())
               && std::equal(patternInner_.begin(), patternInner_.end(), a.innerIndexPtr());
    }

    void prepare(const SparseMatrix& a) {
        rows_ = a.rows();
        cols_ = a.cols();
        patternOuter_.assign(a.outerIndexPtr(), a.outerIndexPtr() + a.outerSize() + 1);
        patternInner_.assign(a.innerIndexPtr(), a.innerIndexPtr() + a.nonZeros());

        result_ = SparseMatrix(a.transpose() * a);  // pattern via Eigen; values redone below
        result_.makeCompressed();

        // CSR view of A: per row the (column, value-slot-in-CSC) pairs.
        const int nnz = static_cast<int>(a.nonZeros());
        rowPtr_.assign(static_cast<std::size_t>(rows_) + 1, 0);
        rowCol_.resize(static_cast<std::size_t>(nnz));
        rowValueSlot_.resize(static_cast<std::size_t>(nnz));
        for (int idx = 0; idx < nnz; ++idx) {
            ++rowPtr_[static_cast<std::size_t>(patternInner_[static_cast<std::size_t>(idx)]) + 1];
        }
        for (std::size_t row = 0; row < static_cast<std::size_t>(rows_); ++row) {
            rowPtr_[row + 1] += rowPtr_[row];
        }
        std::vector<int> cursor(rowPtr_.begin(), rowPtr_.end() - 1);
        for (int col = 0; col < cols_; ++col) {
            for (int idx = patternOuter_[static_cast<std::size_t>(col)];
                 idx < patternOuter_[static_cast<std::size_t>(col) + 1]; ++idx) {
                const int row = patternInner_[static_cast<std::size_t>(idx)];
                const int dst = cursor[static_cast<std::size_t>(row)]++;
                rowCol_[static_cast<std::size_t>(dst)] = col;
                rowValueSlot_[static_cast<std::size_t>(dst)] = idx;
            }
        }

        scatter_.assign(static_cast<std::size_t>(cols_), -1);
        prepared_ = true;
    }

    // Gustavson numeric phase: C(i,j) = sum_k A(k,i) * A(k,j), scattering through the
    // cached C pattern of column j.
    void computeValues(const SparseMatrix& a) {
        const double* aValues = a.valuePtr();
        double* cValues = result_.valuePtr();
        const int* cOuter = result_.outerIndexPtr();
        const int* cInner = result_.innerIndexPtr();
        std::fill(cValues, cValues + result_.nonZeros(), 0.0);

        for (int j = 0; j < cols_; ++j) {
            for (int p = cOuter[j]; p < cOuter[j + 1]; ++p) {
                scatter_[static_cast<std::size_t>(cInner[p])] = p;
            }
            for (int q = patternOuter_[static_cast<std::size_t>(j)];
                 q < patternOuter_[static_cast<std::size_t>(j) + 1]; ++q) {
                const int k = patternInner_[static_cast<std::size_t>(q)];
                const double vkj = aValues[q];
                for (int r = rowPtr_[static_cast<std::size_t>(k)];
                     r < rowPtr_[static_cast<std::size_t>(k) + 1]; ++r) {
                    const int slot = scatter_[static_cast<std::size_t>(rowCol_[static_cast<std::size_t>(r)])];
                    if (slot >= 0) {
                        cValues[slot] += aValues[rowValueSlot_[static_cast<std::size_t>(r)]] * vkj;
                    }
                }
            }
            for (int p = cOuter[j]; p < cOuter[j + 1]; ++p) {
                scatter_[static_cast<std::size_t>(cInner[p])] = -1;
            }
        }
    }

    bool prepared_ = false;
    int rows_ = 0;
    int cols_ = 0;
    std::vector<int> patternOuter_;
    std::vector<int> patternInner_;
    std::vector<int> rowPtr_;
    std::vector<int> rowCol_;
    std::vector<int> rowValueSlot_;
    std::vector<int> scatter_;
    SparseMatrix result_;
};

// Caches everything that stays constant while the Jacobian (and therefore J^T J, the
// damping diagonal and the right-hand side) is fixed, so that successive damped solves
// for different lambda only re-touch the diagonal and re-run the numeric factorization.
//
// Across lambda values only the diagonal of (J^T J + lambda * D) changes, so the column
// pattern is constant: the symbolic factorization (Eigen analyzePattern / Pardiso pattern
// analysis) is computed once per Jacobian and reused. The returned vector is the LM step in
// the scaled variables, i.e. -(J^T J + lambda * D)^{-1} (J^T r), matching the sign
// convention of solveSparseDampedLeastSquares.
class CachedSparseDampedSolver {
public:
    void setSystem(SparseMatrix normalMatrix, Vector dampingDiagonal, Vector rhs) {
        rhs_ = std::move(rhs);
        damping_ = std::move(dampingDiagonal);
        SparseMatrix incoming = std::move(normalMatrix);
        incoming.makeCompressed();
        ensureSparseDiagonalPresent(&incoming);
        incoming.makeCompressed();

        // The element topology is fixed while the solver runs, so successive
        // Jacobians yield J^T J with an identical sparsity pattern. In that case the
        // symbolic factorizations (Eigen analyzePattern / Pardiso pattern analysis)
        // stay valid and only the numeric values need refreshing.
        const bool samePattern = ready_ && sparsePatternMatches(base_, incoming);
        base_ = std::move(incoming);

        const int columns = base_.cols();
        if (!samePattern) {
            diagValueIndex_.assign(static_cast<std::size_t>(columns), -1);
            const int* outerPtr = base_.outerIndexPtr();
            for (int column = 0; column < columns; ++column) {
                int valueIndex = outerPtr[column];
                for (SparseMatrix::InnerIterator it(base_, column); it; ++it, ++valueIndex) {
                    if (static_cast<int>(it.row()) == column) {
                        diagValueIndex_[static_cast<std::size_t>(column)] = valueIndex;
                        break;
                    }
                }
            }
        }
        baseDiagonal_ = Vector::Zero(columns);
        const double* baseValues = base_.valuePtr();
        for (int column = 0; column < columns; ++column) {
            const int idx = diagValueIndex_[static_cast<std::size_t>(column)];
            if (idx >= 0) {
                baseDiagonal_(column) = baseValues[idx];
            }
        }

        work_ = base_;  // identical pattern; off-diagonals stay constant across lambda
        if (!samePattern) {
            lltAnalyzed_ = false;
            ldltAnalyzed_ = false;
#ifdef GT_HAS_MKL_PARDISO
            pardisoPrepared_ = false;
            pardisoAnalyzed_ = false;
#endif
        }
        ready_ = true;
    }

    bool ready() const { return ready_; }

    std::pair<Vector, QString> solveStep(double lambda) {
        if (!ready_) {
            return {Vector(), QString()};
        }
        applyDampingToWork(lambda);

#ifdef GT_HAS_MKL_PARDISO
        if (!preferEigenLinearSolver()) {
            const auto pardiso = solveWithPardiso();
            if (!pardiso.second.isEmpty()) {
                return {-pardiso.first, pardiso.second};
            }
        }
#endif
        const auto simplicial = solveWithSimplicial();
        if (!simplicial.second.isEmpty()) {
            return {-simplicial.first, simplicial.second};
        }

        // Singular J^T J at (almost) zero damping (mechanisms, slack members): retry the sparse
        // factorizations with a slightly larger damping before the dense fallback, which costs
        // minutes on models with thousands of unknowns. The step is then that of a slightly
        // more damped LM iteration.
        for (double regularized = std::max(lambda * 10.0, 1.0e-12); regularized <= 1.0e-4; regularized *= 100.0) {
            applyDampingToWork(regularized);
#ifdef GT_HAS_MKL_PARDISO
            if (!preferEigenLinearSolver()) {
                const auto pardiso = solveWithPardiso();
                if (!pardiso.second.isEmpty()) {
                    return {-pardiso.first, pardiso.second};
                }
            }
#endif
            const auto retry = solveWithSimplicial();
            if (!retry.second.isEmpty()) {
                return {-retry.first, retry.second};
            }
        }
        applyDampingToWork(lambda);

        if (!denseFallbackAllowed(work_.rows(), work_.cols())) {
            return {Vector::Zero(work_.cols()),
                    denseFallbackBlockedMessage(work_.rows(), work_.cols())};
        }
        const auto dense = solveLinearSystem(Matrix(work_), rhs_);
        return {-dense.first, dense.second};
    }

private:
    void applyDampingToWork(double lambda) {
        const double scale = std::max(lambda, 0.0);
        double* values = work_.valuePtr();
        for (int column = 0; column < damping_.size(); ++column) {
            const int idx = diagValueIndex_[static_cast<std::size_t>(column)];
            if (idx >= 0) {
                values[idx] = baseDiagonal_(column) + scale * damping_(column);
            }
        }
    }

    std::pair<Vector, QString> solveWithSimplicial() {
        if (!lltAnalyzed_) {
            llt_.analyzePattern(work_);
            lltAnalyzed_ = true;
        }
        llt_.factorize(work_);
        if (llt_.info() == Eigen::Success) {
            const Vector solution = llt_.solve(rhs_);
            if (llt_.info() == Eigen::Success && solution.allFinite()) {
                return {solution, QStringLiteral("sparse_llt")};
            }
        }

        if (!ldltAnalyzed_) {
            ldlt_.analyzePattern(work_);
            ldltAnalyzed_ = true;
        }
        ldlt_.factorize(work_);
        if (ldlt_.info() == Eigen::Success) {
            const Vector solution = ldlt_.solve(rhs_);
            if (ldlt_.info() == Eigen::Success && solution.allFinite()) {
                return {solution, QStringLiteral("sparse_ldlt")};
            }
        }
        return {Vector(), QString()};
    }

#ifdef GT_HAS_MKL_PARDISO
    std::pair<Vector, QString> solveWithPardiso() {
        if (!pardisoPrepared_) {
            preparePardisoStructure();
        }
        if (!pardisoPrepared_) {
            return {Vector(), QString()};
        }
        refreshPardisoValues();
        if (!pardisoAnalyzed_) {
            pardisoLlt_.analyzePattern(pardisoWork_);
            pardisoAnalyzed_ = pardisoLlt_.info() == Eigen::Success;
            if (!pardisoAnalyzed_) {
                return {Vector(), QString()};
            }
        }
        pardisoLlt_.factorize(pardisoWork_);
        if (pardisoLlt_.info() == Eigen::Success) {
            const Vector solution = pardisoLlt_.solve(rhs_);
            if (pardisoLlt_.info() == Eigen::Success && solution.allFinite()) {
                return {solution, QStringLiteral("pardiso_llt")};
            }
        }
        return {Vector(), QString()};
    }

    void preparePardisoStructure() {
        if (work_.rows() <= 0 || work_.cols() <= 0) {
            return;
        }
        std::vector<Eigen::Triplet<double, long long>> triplets;
        triplets.reserve(static_cast<std::size_t>(base_.nonZeros()));
        for (int outer = 0; outer < base_.outerSize(); ++outer) {
            for (SparseMatrix::InnerIterator it(base_, outer); it; ++it) {
                triplets.emplace_back(static_cast<long long>(it.row()),
                                      static_cast<long long>(it.col()),
                                      it.value());
            }
        }
        pardisoWork_ = PardisoMatrix(base_.rows(), base_.cols());
        pardisoWork_.setFromTriplets(triplets.begin(), triplets.end());
        pardisoWork_.makeCompressed();
        pardisoPrepared_ = true;
    }

    // work_ and pardisoWork_ share the same sorted CSC pattern, so their nonzero
    // value arrays are index-aligned. The structure persists across Jacobians (see
    // setSystem), so every value — not just the damped diagonal — must be synced.
    void refreshPardisoValues() {
        if (pardisoWork_.nonZeros() != work_.nonZeros()) {
            return;
        }
        std::copy(work_.valuePtr(), work_.valuePtr() + work_.nonZeros(), pardisoWork_.valuePtr());
    }
#endif

    bool ready_ = false;
    SparseMatrix base_;
    SparseMatrix work_;
    Vector baseDiagonal_;
    Vector damping_;
    Vector rhs_;
    std::vector<int> diagValueIndex_;

    Eigen::SimplicialLLT<SparseMatrix> llt_;
    Eigen::SimplicialLDLT<SparseMatrix> ldlt_;
    bool lltAnalyzed_ = false;
    bool ldltAnalyzed_ = false;

#ifdef GT_HAS_MKL_PARDISO
    using PardisoMatrix = Eigen::SparseMatrix<double, Eigen::ColMajor, long long>;
    PardisoMatrix pardisoWork_;
    Eigen::PardisoLLT<PardisoMatrix, Eigen::Upper> pardisoLlt_;
    bool pardisoPrepared_ = false;
    bool pardisoAnalyzed_ = false;
#endif
};

// QR counterpart of CachedSparseDampedSolver: the stacked least-squares matrix
// [ scaledJ ; sqrt(lambda) * diag(sqrt(dampingDiagonal)) ] only changes its bottom diagonal
// block as lambda varies, so its sparsity pattern is constant and the SparseQR column ordering
// / symbolic analysis is computed once per Jacobian and reused. Each lambda only rewrites the
// bottom diagonal values and re-runs the numeric factorization, avoiding the per-step rebuild
// and re-ordering of the matrix. Returns the step in scaled variables (sign matches
// solveSparseDampedLeastSquares); falls back to the normal equations if QR fails.
class CachedSparseQrSolver {
public:
    void setSystem(SparseMatrix scaledJacobian, const Vector& dampingDiagonal, Vector residual) {
        scaledJacobian_ = std::move(scaledJacobian);
        scaledJacobian_.makeCompressed();
        residual_ = std::move(residual);
        rows_ = scaledJacobian_.rows();
        cols_ = scaledJacobian_.cols();

        dampingSqrt_ = Vector::Zero(cols_);
        for (int col = 0; col < cols_; ++col) {
            dampingSqrt_(col) = std::sqrt(std::max(dampingDiagonal(col), 0.0));
        }

        std::vector<Eigen::Triplet<double>> triplets;
        triplets.reserve(static_cast<std::size_t>(scaledJacobian_.nonZeros())
                         + static_cast<std::size_t>(cols_));
        for (int outer = 0; outer < scaledJacobian_.outerSize(); ++outer) {
            for (SparseMatrix::InnerIterator it(scaledJacobian_, outer); it; ++it) {
                triplets.emplace_back(static_cast<int>(it.row()), static_cast<int>(it.col()), it.value());
            }
        }
        // Always keep the bottom diagonal block structurally present (value filled per lambda)
        // so the pattern stays constant and the symbolic analysis can be reused.
        for (int col = 0; col < cols_; ++col) {
            triplets.emplace_back(rows_ + col, col, 0.0);
        }
        SparseMatrix augmented(rows_ + cols_, cols_);
        augmented.setFromTriplets(triplets.begin(), triplets.end());
        augmented.makeCompressed();
        // Same-structure Jacobians keep the stacked pattern unchanged, so the
        // SparseQR column ordering / symbolic analysis stays valid across setSystem.
        const bool samePattern = ready_ && sparsePatternMatches(augmented_, augmented);
        augmented_ = std::move(augmented);

        if (!samePattern) {
            bottomDiagValueIndex_.assign(static_cast<std::size_t>(cols_), -1);
            const int* outerPtr = augmented_.outerIndexPtr();
            for (int col = 0; col < cols_; ++col) {
                int valueIndex = outerPtr[col];
                for (SparseMatrix::InnerIterator it(augmented_, col); it; ++it, ++valueIndex) {
                    if (static_cast<int>(it.row()) == rows_ + col) {
                        bottomDiagValueIndex_[static_cast<std::size_t>(col)] = valueIndex;
                        break;
                    }
                }
            }
            analyzed_ = false;
        }

        rhs_ = Vector::Zero(rows_ + cols_);
        rhs_.head(rows_) = -residual_;

        ready_ = true;
    }

    std::pair<Vector, QString> solveStep(double lambda) {
        if (!ready_) {
            return {Vector(), QString()};
        }
        const double sqrtLambda = std::sqrt(std::max(lambda, 0.0));
        double* values = augmented_.valuePtr();
        for (int col = 0; col < cols_; ++col) {
            const int idx = bottomDiagValueIndex_[static_cast<std::size_t>(col)];
            if (idx >= 0) {
                values[idx] = sqrtLambda * dampingSqrt_(col);
            }
        }

        if (!analyzed_) {
            qr_.analyzePattern(augmented_);
            analyzed_ = qr_.info() == Eigen::Success;
        }
        if (analyzed_) {
            qr_.factorize(augmented_);
            if (qr_.info() == Eigen::Success) {
                const Vector solution = qr_.solve(rhs_);
                if (qr_.info() == Eigen::Success && solution.allFinite()) {
                    return {solution, QStringLiteral("sparse_qr")};
                }
            }
        }
        return solveSparseDampedLeastSquares(scaledJacobian_, residual_, lambda);
    }

private:
    bool ready_ = false;
    int rows_ = 0;
    int cols_ = 0;
    SparseMatrix scaledJacobian_;
    SparseMatrix augmented_;
    Vector dampingSqrt_;
    Vector residual_;
    Vector rhs_;
    std::vector<int> bottomDiagValueIndex_;
    Eigen::SparseQR<SparseMatrix, Eigen::COLAMDOrdering<int>> qr_;
    bool analyzed_ = false;
};

LevenbergMarquardtResult solveImprovedLevenbergMarquardt(
    const std::function<Vector(const Vector&)>& residualFunction,
    const std::function<Matrix(const Vector&)>& jacobianFunction,
    const std::function<SparseMatrix(const Vector&)>& sparseJacobianFunction,
    const Vector& initialGuess,
    const FormFindingOptions& options, const LowRankFunction& update) {
    LevenbergMarquardtResult result;
    result.output.algorithm = options.solverAlgorithm.trimmed().isEmpty()
                                  ? QStringLiteral("improved_lm")
                                  : options.solverAlgorithm;

    Vector x = initialGuess;
    int functionCount = 0;
    const double minLambda = gt::analysis::normalizedLmMinLambda(options.minLambda);
    double lambda = std::max(options.initialLambda, minLambda);
    auto stageStart = std::chrono::steady_clock::now();
    Vector residual = evaluateFunction(residualFunction, x, &functionCount);
    result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
    double residualNorm = gt::analysis::residualRmsNorm(residual);

    result.output.history.push_back(makeIteration(0, residualNorm, lambda, 0.0, true));
    if (emitIteration(options, result.output.history.back())) {
        result.x = x;
        result.residual = residual;
        result.exitFlag = -2;
        result.output.functionEvaluations = functionCount;
        result.output.lambda = lambda;
        return result;
    }

    int iter = 0;
    // Reused across iterations so that a rejected step (x unchanged -> identical Jacobian)
    // does not rebuild the Jacobian or J^T J; only lambda is increased and the cached system is
    // re-factorized.
    bool usedSparseJacobian = false;
    bool needJacobian = true;
    Matrix denseJacobian;
    CachedSparseDampedSolver cachedSolver;
    CachedNormalMatrixBuilder normalBuilder;
    BorderedNormalEquations bordered;
    // Non-monotone acceptance (watchdog), as in solveDampedNewton: while the damping is small
    // the step is close to the Newton step, whose linearization of stiff members (axial stretch
    // of rotating slender beams) can raise the residual for a few iterations although the
    // iteration converges quickly afterwards. A rejected step taken at lambda <= the initial
    // lambda is then accepted anyway, up to kNewtonWatchdogSteps times in a row without
    // improving on the best iterate. If the residual does not recover, the best iterate is
    // restored and the watchdog stays off for the rest of the solve, so a problem where full
    // steps keep failing pays at most kNewtonWatchdogSteps extra iterations.
    const double watchdogLambda = std::max(options.initialLambda, minLambda);
    bool watchdogEnabled = true;
    int watchdogBudget = kNewtonWatchdogSteps;
    Vector bestX = x;
    Vector bestResidual = residual;
    double bestResidualNorm = residualNorm;

    while (iter < options.maxIterations && residualNorm > options.residualTolerance) {
        if (needJacobian) {
            SparseMatrix sparseJacobian;
            Matrix jacobian;
            stageStart = std::chrono::steady_clock::now();
            if (sparseJacobianFunction) {
                sparseJacobian = sparseJacobianFunction(x);
                usedSparseJacobian = true;
            } else {
                usedSparseJacobian = false;
                jacobian = jacobianFunction
                               ? jacobianFunction(x)
                               : centralDifferenceJacobian(residualFunction,
                                                           x,
                                                           residual,
                                                           options.finiteDifferenceStep,
                                                           &functionCount);
            }
            result.output.jacobianEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
            const int jacobianRows = usedSparseJacobian ? sparseJacobian.rows() : jacobian.rows();
            const int jacobianCols = usedSparseJacobian ? sparseJacobian.cols() : jacobian.cols();
            if (jacobianRows != residual.size() || jacobianCols != x.size()) {
                throw std::runtime_error("LevenbergMarquardtSolver received a Jacobian with inconsistent size.");
            }

            stageStart = std::chrono::steady_clock::now();
            if (update) {
                bordered.prepare(sparseJacobian, update(x), residual);
            } else if (usedSparseJacobian) {
                Vector dampingDiagonal = dampingDiagonalFromNormalDiagonal(sparseNormalDiagonal(sparseJacobian));
                Vector rhs = sparseJacobian.transpose() * residual;
                cachedSolver.setSystem(normalBuilder.compute(sparseJacobian),
                                       std::move(dampingDiagonal),
                                       std::move(rhs));
            } else {
                denseJacobian = std::move(jacobian);
            }
            result.output.normalEquationTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
            needJacobian = false;
        }

        struct TrialStep {
            bool accepted = false;
            double alphaUsed = 0.0;
            double stepNorm = 0.0;
            Vector acceptedX;
            Vector acceptedResidual;
            double acceptedNorm = 0.0;
            // the full step (alpha = 1), kept for the watchdog
            Vector fullX;
            Vector fullResidual;
            double fullNorm = std::numeric_limits<double>::quiet_NaN();
        };

        // fullStepOnly: watchdog phase, only alpha = 1 is tried (backtracking would accept tiny
        // decreases at small alpha and creep along the stiff directions)
        auto tryStepWithLambda = [&](double trialLambda, bool fullStepOnly) {
            TrialStep trial;
            trial.acceptedX = x;
            trial.acceptedResidual = residual;
            trial.acceptedNorm = residualNorm;

            stageStart = std::chrono::steady_clock::now();
            const auto [delta, methodName] = update ? bordered.solveStep(trialLambda) :
                usedSparseJacobian
                    ? cachedSolver.solveStep(trialLambda)
                    : solveDampedLeastSquares(denseJacobian, residual, trialLambda);
            result.output.linearSolveTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
            if (update && delta.size() != x.size()) return trial;
            recordLinearSolveMethod(&result.output, methodName);
            trial.stepNorm = delta.norm();

            for (double alpha = 1.0; alpha >= kMinLineSearchScale; alpha *= kLineSearchReduction) {
                const Vector trialX = x + alpha * delta;
                stageStart = std::chrono::steady_clock::now();
                const Vector trialResidual = evaluateFunction(residualFunction, trialX, &functionCount);
                result.output.residualEvalTimeMs +=
                    elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
                const double trialNorm = gt::analysis::residualRmsNorm(trialResidual);
                if (alpha == 1.0) {
                    trial.fullX = trialX;
                    trial.fullResidual = trialResidual;
                    trial.fullNorm = trialNorm;
                }
                if (trialNorm < trial.acceptedNorm) {
                    trial.accepted = true;
                    trial.alphaUsed = alpha;
                    trial.acceptedX = trialX;
                    trial.acceptedResidual = trialResidual;
                    trial.acceptedNorm = trialNorm;
                    break;
                }
                if (fullStepOnly) {
                    break;
                }
            }
            return trial;
        };

        const double lambdaBeforeAttempt = lambda;
        const bool watchdogPhase = watchdogEnabled && watchdogBudget > 0 && lambdaBeforeAttempt <= watchdogLambda;
        TrialStep step = tryStepWithLambda(lambdaBeforeAttempt, watchdogPhase);
        bool watchdogStep = false;
        if (!step.accepted && watchdogPhase && std::isfinite(step.fullNorm)) {
            step.accepted = true;
            step.alphaUsed = 1.0;
            step.acceptedX = std::move(step.fullX);
            step.acceptedResidual = std::move(step.fullResidual);
            step.acceptedNorm = step.fullNorm;
            watchdogStep = true;
            --watchdogBudget;
        }

        if (step.accepted) {
            x = step.acceptedX;
            residual = step.acceptedResidual;
            residualNorm = step.acceptedNorm;
            // a watchdog step counts as a full step: the damping keeps shrinking towards Newton
            lambda = decreaseLambda(lambdaBeforeAttempt, step.alphaUsed, minLambda);
            needJacobian = true;
            if (residualNorm < bestResidualNorm) {
                bestX = x;
                bestResidual = residual;
                bestResidualNorm = residualNorm;
                watchdogBudget = kNewtonWatchdogSteps;
            } else if (watchdogStep && watchdogBudget <= 0) {
                // the residual did not recover: back to the best iterate, plain LM from here on
                x = bestX;
                residual = bestResidual;
                residualNorm = bestResidualNorm;
                watchdogEnabled = false;
                lambda = increaseLambda(lambdaBeforeAttempt, options.lambdaFactor, options.maxLambda);
            }
        } else {
            lambda = increaseLambda(lambdaBeforeAttempt, options.lambdaFactor, options.maxLambda);
            if (lambda >= options.maxLambda) {
                result.exitFlag = -1;
            }
            // x is unchanged: keep the cached Jacobian / J^T J and only re-solve with the
            // larger lambda on the next iteration instead of rebuilding the Jacobian.
            needJacobian = false;
        }

        ++iter;
        result.output.history.push_back(
            makeWatchdogIteration(iter, residualNorm, bestResidualNorm, lambda, step.stepNorm, step.accepted));
        if (emitIteration(options, result.output.history.back())) {
            result.exitFlag = -2;
            break;
        }

        if (result.exitFlag == -1 || result.exitFlag == -2) {
            break;
        }
    }

    if (bestResidualNorm < residualNorm) {
        // stopped during watchdog steps: report the best iterate
        x = std::move(bestX);
        residual = std::move(bestResidual);
        residualNorm = bestResidualNorm;
    }
    result.x = x;
    result.residual = residual;
    result.output.iterations = iter;
    result.output.functionEvaluations = functionCount;
    result.output.lambda = lambda;

    if (result.exitFlag == 0) {
        if (residualNorm <= options.residualTolerance) {
            result.exitFlag = 1;
        } else if (iter >= options.maxIterations) {
            result.exitFlag = 0;
        }
    }

    return result;
}

// Levenberg-Marquardt that solves each damped step with a QR factorization of the stacked
// [J; sqrt(lambda) D] system instead of the normal equations. Slower per step than the
// J^T J / Cholesky path, but it does not square the condition number, so it stays accurate on
// ill-conditioned / nearly rank-deficient problems where the default improved_lm degrades into
// the LDLT/SVD fallbacks. Selected via the "lm_qr" algorithm name.
LevenbergMarquardtResult solveQrLevenbergMarquardt(
    const std::function<Vector(const Vector&)>& residualFunction,
    const std::function<Matrix(const Vector&)>& jacobianFunction,
    const std::function<SparseMatrix(const Vector&)>& sparseJacobianFunction,
    const Vector& initialGuess,
    const FormFindingOptions& options) {
    LevenbergMarquardtResult result;
    result.output.algorithm = QStringLiteral("lm_qr");

    Vector x = initialGuess;
    int functionCount = 0;
    const double minLambda = gt::analysis::normalizedLmMinLambda(options.minLambda);
    double lambda = std::max(options.initialLambda, minLambda);
    auto stageStart = std::chrono::steady_clock::now();
    Vector residual = evaluateFunction(residualFunction, x, &functionCount);
    result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
    double residualNorm = gt::analysis::residualRmsNorm(residual);

    result.output.history.push_back(makeIteration(0, residualNorm, lambda, 0.0, true));
    if (emitIteration(options, result.output.history.back())) {
        result.x = x;
        result.residual = residual;
        result.exitFlag = -2;
        result.output.functionEvaluations = functionCount;
        result.output.lambda = lambda;
        return result;
    }

    int iter = 0;
    bool usedSparseJacobian = false;
    bool needJacobian = true;
    Vector dampingDiagonal;
    Matrix denseJacobian;
    CachedSparseQrSolver cachedQr;

    while (iter < options.maxIterations && residualNorm > options.residualTolerance) {
        if (needJacobian) {
            SparseMatrix sparseJacobian;
            Matrix jacobian;
            stageStart = std::chrono::steady_clock::now();
            if (sparseJacobianFunction) {
                sparseJacobian = sparseJacobianFunction(x);
                usedSparseJacobian = true;
            } else {
                usedSparseJacobian = false;
                jacobian = jacobianFunction
                               ? jacobianFunction(x)
                               : centralDifferenceJacobian(residualFunction,
                                                           x,
                                                           residual,
                                                           options.finiteDifferenceStep,
                                                           &functionCount);
            }
            result.output.jacobianEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
            const int jacobianRows = usedSparseJacobian ? sparseJacobian.rows() : jacobian.rows();
            const int jacobianCols = usedSparseJacobian ? sparseJacobian.cols() : jacobian.cols();
            if (jacobianRows != residual.size() || jacobianCols != x.size()) {
                throw std::runtime_error("LevenbergMarquardtSolver received a Jacobian with inconsistent size.");
            }

            stageStart = std::chrono::steady_clock::now();
            if (usedSparseJacobian) {
                dampingDiagonal = dampingDiagonalFromNormalDiagonal(sparseNormalDiagonal(sparseJacobian));
                cachedQr.setSystem(sparseJacobian, dampingDiagonal, residual);
            } else {
                denseJacobian = std::move(jacobian);
                dampingDiagonal = dampingDiagonalFromNormalDiagonal(denseNormalDiagonal(denseJacobian));
            }
            result.output.normalEquationTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
            needJacobian = false;
        }

        struct TrialStep {
            bool accepted = false;
            double alphaUsed = 0.0;
            double stepNorm = 0.0;
            Vector acceptedX;
            Vector acceptedResidual;
            double acceptedNorm = 0.0;
        };

        auto tryStepWithLambda = [&](double trialLambda) {
            TrialStep trial;
            trial.acceptedX = x;
            trial.acceptedResidual = residual;
            trial.acceptedNorm = residualNorm;

            stageStart = std::chrono::steady_clock::now();
            const auto [delta, methodName] =
                usedSparseJacobian
                    ? cachedQr.solveStep(trialLambda)
                    : solveDenseQrDampedLeastSquares(denseJacobian, dampingDiagonal, residual, trialLambda);
            result.output.linearSolveTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
            recordLinearSolveMethod(&result.output, methodName);
            trial.stepNorm = delta.norm();

            for (double alpha = 1.0; alpha >= kMinLineSearchScale; alpha *= kLineSearchReduction) {
                const Vector trialX = x + alpha * delta;
                stageStart = std::chrono::steady_clock::now();
                const Vector trialResidual = evaluateFunction(residualFunction, trialX, &functionCount);
                result.output.residualEvalTimeMs +=
                    elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
                const double trialNorm = gt::analysis::residualRmsNorm(trialResidual);
                if (trialNorm < trial.acceptedNorm) {
                    trial.accepted = true;
                    trial.alphaUsed = alpha;
                    trial.acceptedX = trialX;
                    trial.acceptedResidual = trialResidual;
                    trial.acceptedNorm = trialNorm;
                    break;
                }
            }
            return trial;
        };

        const double lambdaBeforeAttempt = lambda;
        const TrialStep step = tryStepWithLambda(lambdaBeforeAttempt);

        if (step.accepted) {
            x = step.acceptedX;
            residual = step.acceptedResidual;
            residualNorm = step.acceptedNorm;
            lambda = decreaseLambda(lambdaBeforeAttempt, step.alphaUsed, minLambda);
            needJacobian = true;
        } else {
            lambda = increaseLambda(lambdaBeforeAttempt, options.lambdaFactor, options.maxLambda);
            if (lambda >= options.maxLambda) {
                result.exitFlag = -1;
            }
            needJacobian = false;
        }

        ++iter;
        result.output.history.push_back(makeIteration(iter, residualNorm, lambda, step.stepNorm, step.accepted));
        if (emitIteration(options, result.output.history.back())) {
            result.exitFlag = -2;
            break;
        }

        if (result.exitFlag == -1 || result.exitFlag == -2) {
            break;
        }
    }

    result.x = x;
    result.residual = residual;
    result.output.iterations = iter;
    result.output.functionEvaluations = functionCount;
    result.output.lambda = lambda;

    if (result.exitFlag == 0) {
        if (residualNorm <= options.residualTolerance) {
            result.exitFlag = 1;
        } else if (iter >= options.maxIterations) {
            result.exitFlag = 0;
        }
    }

    return result;
}

LevenbergMarquardtResult solveUnitDampedLevenbergMarquardt(
    const std::function<Vector(const Vector&)>& residualFunction,
    const std::function<Matrix(const Vector&)>& jacobianFunction,
    const std::function<SparseMatrix(const Vector&)>& sparseJacobianFunction,
    const Vector& initialGuess,
    const FormFindingOptions& options) {
    LevenbergMarquardtResult result;
    result.output.algorithm = QStringLiteral("lm_unit_damping");

    Vector x = initialGuess;
    int functionCount = 0;
    const double minLambda =
        std::min(gt::analysis::normalizedLmMinLambda(options.minLambda), kUnitDampingMaxLambda);
    double lambda = std::clamp(options.initialLambda, minLambda, kUnitDampingMaxLambda);
    auto stageStart = std::chrono::steady_clock::now();
    Vector residual = evaluateFunction(residualFunction, x, &functionCount);
    result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
    double residualNorm = gt::analysis::residualRmsNorm(residual);

    result.output.history.push_back(makeIteration(0, residualNorm, lambda, 0.0, true));
    if (emitIteration(options, result.output.history.back())) {
        result.x = x;
        result.residual = residual;
        result.exitFlag = -2;
        result.output.functionEvaluations = functionCount;
        result.output.lambda = lambda;
        return result;
    }

    int iter = 0;
    while (iter < options.maxIterations && residualNorm > options.residualTolerance) {
        bool usedSparseJacobian = false;
        SparseMatrix sparseJacobian;
        Matrix jacobian;
        stageStart = std::chrono::steady_clock::now();
        if (sparseJacobianFunction) {
            sparseJacobian = sparseJacobianFunction(x);
            usedSparseJacobian = true;
        } else {
            jacobian = jacobianFunction
                           ? jacobianFunction(x)
                           : centralDifferenceJacobian(residualFunction,
                                                       x,
                                                       residual,
                                                       options.finiteDifferenceStep,
                                                       &functionCount);
        }
        result.output.jacobianEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
        const int jacobianRows = usedSparseJacobian ? sparseJacobian.rows() : jacobian.rows();
        const int jacobianCols = usedSparseJacobian ? sparseJacobian.cols() : jacobian.cols();
        if (jacobianRows != residual.size() || jacobianCols != x.size()) {
            throw std::runtime_error("LevenbergMarquardtSolver received a Jacobian with inconsistent size.");
        }

        stageStart = std::chrono::steady_clock::now();
        const auto [delta, methodName] =
            usedSparseJacobian
                ? solveSparseUnitDampedLeastSquares(sparseJacobian, residual, lambda)
                : solveUnitDampedLeastSquares(jacobian, residual, lambda);
        result.output.linearSolveTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
        recordLinearSolveMethod(&result.output, methodName);
        const double stepNorm = delta.norm();

        bool accepted = false;
        double alphaUsed = 0.0;
        Vector acceptedX = x;
        Vector acceptedResidual = residual;
        double acceptedNorm = residualNorm;
        for (double alpha = 1.0; alpha >= kMinLineSearchScale; alpha *= kLineSearchReduction) {
            const Vector trialX = x + alpha * delta;
            stageStart = std::chrono::steady_clock::now();
            const Vector trialResidual = evaluateFunction(residualFunction, trialX, &functionCount);
            result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
            const double trialNorm = gt::analysis::residualRmsNorm(trialResidual);
            if (trialNorm < acceptedNorm) {
                accepted = true;
                alphaUsed = alpha;
                acceptedX = trialX;
                acceptedResidual = trialResidual;
                acceptedNorm = trialNorm;
                break;
            }
        }

        if (accepted) {
            x = acceptedX;
            residual = acceptedResidual;
            residualNorm = acceptedNorm;
            lambda = decreaseUnitDampingLambda(lambda, alphaUsed, minLambda);
        } else {
            lambda = std::min(increaseLambda(lambda, options.lambdaFactor, kUnitDampingMaxLambda),
                              kUnitDampingMaxLambda);
            if (lambda >= kUnitDampingMaxLambda) {
                result.exitFlag = -1;
            }
        }

        ++iter;
        result.output.history.push_back(makeIteration(iter, residualNorm, lambda, stepNorm, accepted));
        if (emitIteration(options, result.output.history.back())) {
            result.exitFlag = -2;
            break;
        }

        if (stepNorm < options.stepTolerance) {
            result.exitFlag = residualNorm <= options.residualTolerance ? 1 : 0;
            break;
        }
        if (result.exitFlag == -1 || result.exitFlag == -2) {
            break;
        }
    }

    result.x = x;
    result.residual = residual;
    result.output.iterations = iter;
    result.output.functionEvaluations = functionCount;
    result.output.lambda = lambda;

    if (result.exitFlag == 0) {
        if (residualNorm <= options.residualTolerance) {
            result.exitFlag = 1;
        } else if (iter >= options.maxIterations) {
            result.exitFlag = 0;
        }
    }

    return result;
}

LevenbergMarquardtResult solveDampedNewton(
    const std::function<Vector(const Vector&)>& residualFunction,
    const std::function<Matrix(const Vector&)>& jacobianFunction,
    const std::function<SparseMatrix(const Vector&)>& sparseJacobianFunction,
    const Vector& initialGuess,
    const FormFindingOptions& options, const LowRankFunction& update) {
    LevenbergMarquardtResult result;
    result.output.algorithm = QStringLiteral("damped_newton");

    Vector x = initialGuess;
    int functionCount = 0;
    auto stageStart = std::chrono::steady_clock::now();
    Vector residual = evaluateFunction(residualFunction, x, &functionCount);
    result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
    double residualNorm = gt::analysis::residualRmsNorm(residual);
    const double finiteDifferenceStep = std::max(options.finiteDifferenceStep, kMinCentralDifferenceStep);

    result.output.history.push_back(makeIteration(0, residualNorm, std::numeric_limits<double>::quiet_NaN(), 0.0, true));
    if (emitIteration(options, result.output.history.back())) {
        result.x = x;
        result.residual = residual;
        result.exitFlag = -2;
        result.output.functionEvaluations = functionCount;
        result.output.lambda = std::numeric_limits<double>::quiet_NaN();
        return result;
    }

    int iter = 0;
    int consecutiveRejectedSteps = 0;
    // Watchdog: the linearized step of stiff members (axial stretch of rotating slender beams) can
    // raise the residual for a few iterations although Newton converges quadratically afterwards.
    // Full steps are taken while at most kNewtonWatchdogSteps of them in a row fail to improve on the
    // best iterate; then the best iterate is restored and backtracking takes over until a new best
    // iterate renews the budget.
    int watchdogBudget = kNewtonWatchdogSteps;
    Vector bestX = x;
    Vector bestResidual = residual;
    double bestResidualNorm = residualNorm;
    while (iter < options.maxIterations && residualNorm > options.residualTolerance) {
        stageStart = std::chrono::steady_clock::now();
        bool usedSparseJacobian = false;
        SparseMatrix sparseJacobian;
        Matrix jacobian;
        if (sparseJacobianFunction) {
            sparseJacobian = sparseJacobianFunction(x);
            usedSparseJacobian = true;
        } else {
            jacobian = jacobianFunction
                           ? jacobianFunction(x)
                           : centralDifferenceJacobian(residualFunction,
                                                       x,
                                                       residual,
                                                       finiteDifferenceStep,
                                                       &functionCount);
        }
        result.output.jacobianEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
        const int jacobianRows = usedSparseJacobian ? sparseJacobian.rows() : jacobian.rows();
        const int jacobianCols = usedSparseJacobian ? sparseJacobian.cols() : jacobian.cols();
        if (jacobianRows != residual.size() || jacobianCols != x.size()) {
            throw std::runtime_error("DampedNewton received a Jacobian with inconsistent size.");
        }

        stageStart = std::chrono::steady_clock::now();
        std::pair<Vector, QString> step;
        if (update) {
            const auto factors = update(x);
            step = solveBorderedNewton(sparseJacobian, residual, factors);
            if (step.first.size() != x.size()) {
                BorderedNormalEquations fallback;
                fallback.prepare(sparseJacobian, factors, residual);
                step = fallback.solveStep(0.);
                if (step.first.size() != x.size()) {
                    result.exitFlag = -1;
                    break;
                }
            }
        } else if (usedSparseJacobian) {
            step = solveSparseNewtonStep(sparseJacobian, residual);
            if (step.first.size() != x.size()) {
                // singular J (mechanisms, redundant constraints): least-squares step
                step = solveSparseDampedLeastSquares(sparseJacobian, residual, 0.0);
            }
        } else {
            step = solveLeastSquares(jacobian, -residual);
        }
        const auto& [delta, methodName] = step;
        result.output.linearSolveTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
        recordLinearSolveMethod(&result.output, methodName);
        const double stepNorm = delta.norm();

        if (stepNorm < options.stepTolerance && residualNorm <= options.residualTolerance) {
            ++iter;
            result.output.history.push_back(makeWatchdogIteration(iter,
                                                                  residualNorm,
                                                                  bestResidualNorm,
                                                                  std::numeric_limits<double>::quiet_NaN(),
                                                                  stepNorm,
                                                                  true));
            result.exitFlag = 1;
            break;
        }

        TrialStepResult trial;
        bool fullStep = false;
        if (watchdogBudget > 0 && delta.allFinite()) {
            // full Newton step; a residual increase is tolerated while the watchdog budget lasts
            stageStart = std::chrono::steady_clock::now();
            const Vector fullX = x + delta;
            const Vector fullResidual = evaluateFunction(residualFunction, fullX, &functionCount);
            result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
            const double fullNorm = gt::analysis::residualRmsNorm(fullResidual);
            if (std::isfinite(fullNorm)) {
                trial.accepted = true;
                trial.x = fullX;
                trial.residual = fullResidual;
                trial.residualNorm = fullNorm;
                trial.alphaUsed = 1.0;
                fullStep = true;
                if (fullNorm >= bestResidualNorm) {
                    --watchdogBudget;
                }
            }
        }
        if (!trial.accepted) {
            if (residualNorm > bestResidualNorm) {
                // the watchdog ran out: backtrack from the best iterate instead
                x = bestX;
                residual = bestResidual;
                residualNorm = bestResidualNorm;
                continue;
            }
            trial = tryBacktrackingStep(residualFunction,
                                        x,
                                        residual,
                                        residualNorm,
                                        delta,
                                        &functionCount,
                                        &result.output.residualEvalTimeMs);
        }

        if (trial.accepted) {
            x = std::move(trial.x);
            residual = std::move(trial.residual);
            residualNorm = trial.residualNorm;
            consecutiveRejectedSteps = 0;
            if (residualNorm < bestResidualNorm) {
                bestX = x;
                bestResidual = residual;
                bestResidualNorm = residualNorm;
                watchdogBudget = kNewtonWatchdogSteps;
            } else if (fullStep && watchdogBudget <= 0) {
                // watchdog exhausted: back to the best iterate
                x = bestX;
                residual = bestResidual;
                residualNorm = bestResidualNorm;
            }
        } else if (trial.alphaUsed <= kMinLineSearchScale) {
            result.exitFlag = -1;
        } else {
            ++consecutiveRejectedSteps;
        }

        ++iter;
        result.output.history.push_back(makeWatchdogIteration(iter,
                                                              residualNorm,
                                                              bestResidualNorm,
                                                              std::numeric_limits<double>::quiet_NaN(),
                                                              stepNorm * std::max(trial.alphaUsed, 0.0),
                                                              trial.accepted));
        if (emitIteration(options, result.output.history.back())) {
            result.exitFlag = -2;
            break;
        }

        if (result.exitFlag == -1 || result.exitFlag == -2) {
            break;
        }

        if (consecutiveRejectedSteps >= kMaxConsecutiveRejectedSteps) {
            result.exitFlag = 0;
            break;
        }

        if (stepNorm * std::max(trial.alphaUsed, 0.0) < options.stepTolerance
            && residualNorm <= options.residualTolerance) {
            result.exitFlag = 1;
            break;
        }
    }

    if (bestResidualNorm < residualNorm) {
        // watchdog steps that never recovered: report the best iterate
        x = std::move(bestX);
        residual = std::move(bestResidual);
        residualNorm = bestResidualNorm;
    }
    result.x = x;
    result.residual = residual;
    result.output.iterations = iter;
    result.output.functionEvaluations = functionCount;
    result.output.lambda = std::numeric_limits<double>::quiet_NaN();

    if (residualNorm <= options.residualTolerance) {
        result.exitFlag = 1;
    } else if (result.exitFlag != -1 && result.exitFlag != -2 && iter >= options.maxIterations) {
        result.exitFlag = 0;
    }

    return result;
}

LevenbergMarquardtResult solveBroyden(
    const std::function<Vector(const Vector&)>& residualFunction,
    const std::function<Matrix(const Vector&)>& jacobianFunction,
    const Vector& initialGuess,
    const FormFindingOptions& options) {
    LevenbergMarquardtResult result;
    result.output.algorithm = QStringLiteral("broyden");

    Vector x = initialGuess;
    int functionCount = 0;
    auto stageStart = std::chrono::steady_clock::now();
    Vector residual = evaluateFunction(residualFunction, x, &functionCount);
    result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
    double residualNorm = gt::analysis::residualRmsNorm(residual);
    const double finiteDifferenceStep = std::max(options.finiteDifferenceStep, kMinCentralDifferenceStep);

    stageStart = std::chrono::steady_clock::now();
    Matrix jacobian = jacobianFunction
                          ? jacobianFunction(x)
                          : centralDifferenceJacobian(residualFunction,
                                                      x,
                                                      residual,
                                                      finiteDifferenceStep,
                                                      &functionCount);
    result.output.jacobianEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());

    result.output.history.push_back(makeIteration(0, residualNorm, std::numeric_limits<double>::quiet_NaN(), 0.0, true));
    if (emitIteration(options, result.output.history.back())) {
        result.x = x;
        result.residual = residual;
        result.exitFlag = -2;
        result.output.functionEvaluations = functionCount;
        result.output.lambda = std::numeric_limits<double>::quiet_NaN();
        return result;
    }

    int iter = 0;
    int consecutiveRejectedSteps = 0;
    while (iter < options.maxIterations && residualNorm > options.residualTolerance) {
        if (jacobian.rows() != residual.size() || jacobian.cols() != x.size()) {
            throw std::runtime_error("Broyden received a Jacobian with inconsistent size.");
        }

        stageStart = std::chrono::steady_clock::now();
        const auto [delta, methodName] = solveLeastSquares(jacobian, -residual);
        result.output.linearSolveTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
        recordLinearSolveMethod(&result.output, methodName);
        const double stepNorm = delta.norm();

        if (stepNorm < options.stepTolerance && residualNorm <= options.residualTolerance) {
            ++iter;
            result.output.history.push_back(makeIteration(iter,
                                                          residualNorm,
                                                          std::numeric_limits<double>::quiet_NaN(),
                                                          stepNorm,
                                                          true));
            result.exitFlag = 1;
            break;
        }

        TrialStepResult trial = tryBacktrackingStep(residualFunction,
                                                    x,
                                                    residual,
                                                    residualNorm,
                                                    delta,
                                                    &functionCount,
                                                    &result.output.residualEvalTimeMs);

        if (trial.accepted) {
            const Vector s = trial.x - x;
            const Vector y = trial.residual - residual;
            const double denominator = s.dot(s);
            if (denominator > std::numeric_limits<double>::epsilon()) {
                jacobian = jacobian + ((y - jacobian * s) * s.transpose()) / denominator;
            }
            x = std::move(trial.x);
            residual = std::move(trial.residual);
            residualNorm = trial.residualNorm;
            consecutiveRejectedSteps = 0;
        } else {
            stageStart = std::chrono::steady_clock::now();
            jacobian = jacobianFunction
                           ? jacobianFunction(x)
                           : centralDifferenceJacobian(residualFunction,
                                                       x,
                                                       residual,
                                                       finiteDifferenceStep,
                                                       &functionCount);
            result.output.jacobianEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
            if (trial.alphaUsed <= kMinLineSearchScale) {
                result.exitFlag = -1;
            } else {
                ++consecutiveRejectedSteps;
            }
        }

        ++iter;
        result.output.history.push_back(makeIteration(iter,
                                                      residualNorm,
                                                      std::numeric_limits<double>::quiet_NaN(),
                                                      stepNorm * std::max(trial.alphaUsed, 0.0),
                                                      trial.accepted));
        if (emitIteration(options, result.output.history.back())) {
            result.exitFlag = -2;
            break;
        }

        if (result.exitFlag == -1 || result.exitFlag == -2) {
            break;
        }

        if (consecutiveRejectedSteps >= kMaxConsecutiveRejectedSteps) {
            result.exitFlag = 0;
            break;
        }
    }

    result.x = x;
    result.residual = residual;
    result.output.iterations = iter;
    result.output.functionEvaluations = functionCount;
    result.output.lambda = std::numeric_limits<double>::quiet_NaN();

    if (residualNorm <= options.residualTolerance) {
        result.exitFlag = 1;
    } else if (result.exitFlag != -1 && result.exitFlag != -2 && iter >= options.maxIterations) {
        result.exitFlag = 0;
    }

    return result;
}

} // namespace

namespace gt::analysis {

namespace {

// The algorithm the options name, run on the system as given.
LevenbergMarquardtResult dispatchAlgorithm(
    const std::function<Vector(const Vector&)>& residualFunction,
    const std::function<Matrix(const Vector&)>& jacobianFunction,
    const Vector& initialGuess,
    const FormFindingOptions& options,
    const std::function<SparseMatrix(const Vector&)>& sparseJacobianFunction,
    const LowRankFunction& update = {}) {
    const QString algorithm = normalizedAlgorithmName(options);
    if (update && algorithm != QStringLiteral("damped_newton") && algorithm != QStringLiteral("improved_lm"))
        throw std::logic_error("Low-rank tangent is unsupported by this solver.");
    if (algorithm == QStringLiteral("lm")) {
        return solveClassicLevenbergMarquardt(residualFunction,
                                              jacobianFunction,
                                              sparseJacobianFunction,
                                              initialGuess,
                                              options);
    }
    if (algorithm == QStringLiteral("lm_x")) {
        return solveLmX(residualFunction,
                        jacobianFunction,
                        sparseJacobianFunction,
                        initialGuess,
                        options);
    }
    if (algorithm == QStringLiteral("lm_qr")) {
        return solveQrLevenbergMarquardt(residualFunction,
                                         jacobianFunction,
                                         sparseJacobianFunction,
                                         initialGuess,
                                         options);
    }
    if (algorithm == QStringLiteral("lm_unit_damping")) {
        return solveUnitDampedLevenbergMarquardt(residualFunction,
                                                jacobianFunction,
                                                sparseJacobianFunction,
                                                initialGuess,
                                                options);
    }
    if (algorithm == QStringLiteral("damped_newton")) {
        return solveDampedNewton(residualFunction,
                                 jacobianFunction,
                                 sparseJacobianFunction,
                                 initialGuess,
                                 options, update);
    }
    if (algorithm == QStringLiteral("broyden")) {
        return solveBroyden(residualFunction,
                            jacobianFunction,
                            initialGuess,
                            options);
    }
    return solveImprovedLevenbergMarquardt(residualFunction,
                                           jacobianFunction,
                                           sparseJacobianFunction,
                                           initialGuess,
                                           options, update);
}

// ---------------------------------------------------------------------------------------------
// Units of the unknowns: the solver's only internal scaling.
//
// The algorithms iterate on F(x0 + d o y) in the unknowns y (y = 0 at the start). F is the caller's
// residual itself, unweighted: the problem the algorithms minimise is the one convergence is judged
// on, so the scaling cannot create local minima of its own. d, the unit of each unknown, comes from
// a two-sided Ruiz equilibration of J(x0), so short stiff beams, long soft cables and support
// multipliers all get units in which their steps are commensurate. Unknowns are increments from x0,
// so a DOF that does not move stays bit-exact.

constexpr int kEquilibrationPasses = 12;

double positiveMedian(std::vector<double> values) {
    values.erase(std::remove_if(values.begin(), values.end(),
                                [](double v) { return !(v > 0.0) || !std::isfinite(v); }),
                 values.end());
    if (values.empty()) {
        return 1.0;
    }
    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

// Ruiz (inf-norm) scaling of j: row factors r and column factors c that bring every row and column
// of diag(r) j diag(c) close to 1 in inf-norm. The units are the column factors, with three rules:
//  1. an empty column takes the median factor of its block (nothing to measure yet);
//  2. no factor exceeds its block median: stiff columns are attenuated, near-empty ones are never
//     amplified (that would only magnify rounding in zero-stiffness directions and degenerate
//     constraint gradients). Blocks: coordinates (the first `structural`), multipliers (the rest);
//  3. the units are multiplied by the median equilibrium row factor, so a typical equilibrium row
//     has entries of order 1. The rows themselves are not reweighted.
Vector variableUnits(const SparseMatrix& j, int structural, const LowRankUpdate* update) {
    const int rows = static_cast<int>(j.rows());
    const int cols = static_cast<int>(j.cols());
    Vector r = Vector::Ones(rows);
    Vector c = Vector::Ones(cols);
    Vector rowMax = Vector::Zero(rows);
    Vector colMax = Vector::Zero(cols);
    const auto measure = [&] {
        rowMax.setZero();
        colMax.setZero();
        if (update) {
            update->measureMaxima(j, r, c, rowMax, colMax);
            return;
        }
        for (int outer = 0; outer < j.outerSize(); ++outer) {
            for (SparseMatrix::InnerIterator it(j, outer); it; ++it) {
                const int row = static_cast<int>(it.row());
                const int col = static_cast<int>(it.col());
                const double value = std::abs(it.value()) * r(row) * c(col);
                if (std::isfinite(value)) {
                    rowMax(row) = std::max(rowMax(row), value);
                    colMax(col) = std::max(colMax(col), value);
                }
            }
        }
    };
    for (int pass = 0; pass < kEquilibrationPasses; ++pass) {
        measure();
        for (int row = 0; row < rows; ++row) {
            if (rowMax(row) > 0.0) r(row) /= std::sqrt(rowMax(row));
        }
        for (int col = 0; col < cols; ++col) {
            if (colMax(col) > 0.0) c(col) /= std::sqrt(colMax(col));
        }
    }
    measure();

    const int structuralRows = std::clamp(structural, 0, rows);
    const int structuralCols = std::clamp(structural, 0, cols);
    const auto blockMedian = [](const Vector& factors, const Vector& norms, int begin, int end, double fallback) {
        std::vector<double> values;
        for (int k = begin; k < end; ++k) {
            if (norms(k) > 0.0) values.push_back(factors(k));
        }
        return values.empty() ? fallback : positiveMedian(std::move(values));
    };
    const double rowMedian = blockMedian(r, rowMax, 0, structuralRows, 1.0);
    const double colMedian = blockMedian(c, colMax, 0, structuralCols, 1.0);
    const double multiplierColMedian = blockMedian(c, colMax, structuralCols, cols, colMedian);
    for (int col = 0; col < cols; ++col) {
        const double median = col < structuralCols ? colMedian : multiplierColMedian;
        c(col) = colMax(col) > 0.0 ? std::min(c(col), median) : median;  // rules 1, 2
    }
    return c * rowMedian;  // rule 3
}

// ---------------------------------------------------------------------------------------------
// Convergence at the precision limit.
//
// For some models the tolerance lies below what double precision can reach (short stiff beams:
// a rotation of 1e-16 rad already leaves ~0.1 N on their rows). Such a residual is rounding, not
// imbalance: the exact Newton correction is below what the coordinates resolve and applying it
// does not reduce the residual. The units do not change the Newton correction, so the check runs
// on the caller's coordinates. It decides convergence only; it never moves the solution.

constexpr double kPrecisionStepRelative = 1.0e-14;    // ~50 units in the last place of the model size
constexpr double kPrecisionNoProgress = 0.9;          // Newton must cut the residual RMS below this
constexpr double kPrecisionCheckNearFactor = 1.0e3;   // checked once the residual is this close
constexpr int kPrecisionCheckStallIterations = 8;     // ... and has not improved for this long
constexpr double kPrecisionCheckProgress = 0.99;      // "improved" = best RMS down by 1 %

bool atPrecisionLimit(const std::function<Vector(const Vector&)>& residualFunction,
                      const std::function<SparseMatrix(const Vector&)>& jacobian,
                      const Vector& x,
                      int structural, const LowRankFunction& update) {
    const Vector residual = residualFunction(x);
    const auto newton = update ? solveBorderedNewton(jacobian(x), residual, update(x))
                               : solveSparseNewtonStep(jacobian(x), residual);
    const Vector& delta = newton.first;
    if (delta.size() != x.size()) {
        return false;  // singular or inaccurate: no verdict
    }
    double stepMax = 0.0;
    double size = 1.0;
    for (int i = 0; i < std::min<int>(structural, static_cast<int>(x.size())); ++i) {
        stepMax = std::max(stepMax, std::abs(delta(i)));
        size = std::max(size, std::abs(x(i)));
    }
    if (!(stepMax <= kPrecisionStepRelative * size)) {
        return false;
    }
    const double before = residualRmsNorm(residual);
    const double after = residualRmsNorm(residualFunction(x + delta));
    return !(std::isfinite(after) && after < kPrecisionNoProgress * before);
}

} // namespace

LevenbergMarquardtResult LevenbergMarquardtSolver::solve(
    const std::function<Vector(const Vector&)>& residualFunction,
    const std::function<Matrix(const Vector&)>& jacobianFunction,
    const Vector& initialGuess,
    const FormFindingOptions& options,
    const std::function<SparseMatrix(const Vector&)>& sparseJacobianFunction) {
    return detail::solveWithLowRank(residualFunction, jacobianFunction, initialGuess, options,
                                    sparseJacobianFunction, {});
}

LevenbergMarquardtResult detail::solveWithLowRank(
    const std::function<Vector(const Vector&)>& residualFunction,
    const std::function<Matrix(const Vector&)>& jacobianFunction,
    const Vector& initialGuess, const FormFindingOptions& options,
    const std::function<SparseMatrix(const Vector&)>& sparseJacobianFunction,
    const LowRankFunction& update) {
    if (update && !sparseJacobianFunction)
        throw std::logic_error("Low-rank solve requires a sparse local tangent.");
    if (!residualFunction) {
        throw std::runtime_error("LevenbergMarquardtSolver requires a residual function.");
    }
    const int n = static_cast<int>(initialGuess.size());
    if ((!sparseJacobianFunction && !jacobianFunction) || n <= 0) {
        // finite-difference Jacobians: nothing to equilibrate
        return dispatchAlgorithm(residualFunction, jacobianFunction, initialGuess, options, sparseJacobianFunction);
    }
    const std::function<SparseMatrix(const Vector&)> callerJacobian = [&](const Vector& x) -> SparseMatrix {
        if (sparseJacobianFunction) {
            return sparseJacobianFunction(x);
        }
        return SparseMatrix(jacobianFunction(x).sparseView());
    };
    const SparseMatrix startJacobian = callerJacobian(initialGuess);
    if (startJacobian.rows() != n || startJacobian.cols() != n) {
        if (update) throw std::logic_error("Non-square low-rank equilibrium tangent.");
        return dispatchAlgorithm(residualFunction, jacobianFunction, initialGuess, options, sparseJacobianFunction);
    }
    const int structural = options.dofCountHint > 0 ? std::min(options.dofCountHint, n) : n;
    const double tolerance = options.residualTolerance;
    const LowRankUpdate initialUpdate = update ? update(initialGuess) : LowRankUpdate{};
    const Vector units = variableUnits(startJacobian, structural, update ? &initialUpdate : nullptr);
    const auto toCoordinates = [&](const Vector& y) -> Vector {
        return initialGuess + units.cwiseProduct(y);
    };
    LowRankFunction updateInUnits;
    if (update) {
        updateInUnits = [&](const Vector& y) {
            auto factors = update(toCoordinates(y));
            factors.right.array().colwise() *= units.array();
            factors.balance();
            return factors;
        };
    }

    // The best point evaluated so far, for the precision check.
    double bestRms = std::numeric_limits<double>::infinity();
    Vector bestY = Vector::Zero(n);
    const std::function<Vector(const Vector&)> residualInUnits = [&](const Vector& y) -> Vector {
        Vector f = residualFunction(toCoordinates(y));
        const double rms = residualRmsNorm(f);
        if (rms < bestRms) {
            bestRms = rms;
            bestY = y;
        }
        return f;
    };
    std::function<Matrix(const Vector&)> jacobianInUnits;
    if (jacobianFunction) {
        jacobianInUnits = [&](const Vector& y) -> Matrix {
            Matrix a = jacobianFunction(toCoordinates(y));
            for (int col = 0; col < a.cols(); ++col) {
                a.col(col) *= units(col);
            }
            return a;
        };
    }
    std::function<SparseMatrix(const Vector&)> sparseJacobianInUnits;
    if (sparseJacobianFunction) {
        sparseJacobianInUnits = [&](const Vector& y) -> SparseMatrix {
            SparseMatrix a = sparseJacobianFunction(toCoordinates(y));
            for (int outer = 0; outer < a.outerSize(); ++outer) {
                for (SparseMatrix::InnerIterator it(a, outer); it; ++it) {
                    it.valueRef() *= units(static_cast<int>(it.col()));
                }
            }
            a.makeCompressed();
            return a;
        };
    }

    FormFindingOptions inner = options;
    bool userStop = false;
    bool stoppedAtPrecisionLimit = false;
    double bestReported = std::numeric_limits<double>::infinity();
    int iterationsWithoutProgress = 0;
    inner.iterationCallback = [&, userCallback = options.iterationCallback](const FormFindingIteration& it) -> bool {
        if (userCallback && userCallback(it)) {
            userStop = true;
            return true;
        }
        // Stalled close to the tolerance: is the remaining residual rounding?
        if (it.residualNorm < kPrecisionCheckProgress * bestReported) {
            bestReported = it.residualNorm;
            iterationsWithoutProgress = 0;
            return false;
        }
        if (++iterationsWithoutProgress < kPrecisionCheckStallIterations
            || !(it.residualNorm <= kPrecisionCheckNearFactor * tolerance)
            || it.residualNorm != bestRms) {
            return false;
        }
        iterationsWithoutProgress = 0;
        if (atPrecisionLimit(residualFunction, callerJacobian, toCoordinates(bestY), structural, update)) {
            stoppedAtPrecisionLimit = true;
            return true;
        }
        return false;
    };

    LevenbergMarquardtResult result = dispatchAlgorithm(residualInUnits,
                                                        jacobianInUnits,
                                                        Vector::Zero(n),
                                                        inner,
                                                        sparseJacobianInUnits, updateInUnits);
    result.x = result.x.size() == n ? toCoordinates(result.x) : initialGuess;
    if (result.residual.size() != n) {
        result.residual = residualFunction(result.x);
    }
    if (userStop) {
        return result;
    }
    const double finalRms = residualRmsNorm(result.residual);
    if (finalRms <= tolerance) {
        result.exitFlag = 1;
    } else if (atPrecisionLimit(residualFunction, callerJacobian, result.x, structural, update)) {
        result.exitFlag = 1;
        result.output.convergedAtPrecisionLimit = true;
        result.output.precisionLimitResidualRatio = tolerance > 0.0 ? finalRms / tolerance : 0.0;
    } else if (result.exitFlag == 1 || stoppedAtPrecisionLimit) {
        result.exitFlag = 0;
    }
    return result;
}

} // namespace gt::analysis
