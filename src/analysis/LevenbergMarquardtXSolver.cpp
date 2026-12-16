#include "analysis/LevenbergMarquardtXSolver.h"

#include <QDateTime>

#include <Eigen/Cholesky>
#ifdef GT_HAS_MKL_PARDISO
#include <Eigen/PardisoSupport>
#endif
#include <Eigen/SparseCholesky>
#include <Eigen/SVD>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <vector>
#include <stdexcept>
#include <utility>
#include <cstdlib>

namespace {

using gt::analysis::FormFindingIteration;
using gt::analysis::FormFindingOptions;
using gt::analysis::LevenbergMarquardtOutput;
using gt::analysis::LevenbergMarquardtResult;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;

constexpr double kMaxDenseFallbackBytes = 1.0 * 1024.0 * 1024.0 * 1024.0;
constexpr double kDiagonalDampingRelativeFloor = 1.0e-12;
constexpr double kDiagonalDampingAbsoluteFloor = 1.0e-18;
constexpr double kDiagonalDampingMedianFloor = 1.0e-6;

FormFindingIteration makeIteration(int iteration,
                                   double residualNorm,
                                   double lambda,
                                   double gradientShift,
                                   double stepNorm,
                                   bool accepted) {
    FormFindingIteration info;
    info.iteration = iteration;
    info.residualNorm = residualNorm;
    info.lambda = lambda;
    info.lmxGradientShift = gradientShift;
    info.stepNorm = stepNorm;
    info.accepted = accepted;
    info.timestamp = QDateTime::currentDateTimeUtc();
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

std::pair<Vector, QString> solveDampedLeastSquaresWithGradientShift(const Matrix& jacobian,
                                                                    const Vector& residual,
                                                                    double lambda,
                                                                    double gradientShift) {
    const Matrix jtj = jacobian.transpose() * jacobian;
    Matrix system = jtj;
    addDiagonalDamping(&system, dampingDiagonalFromNormalDiagonal(denseNormalDiagonal(jacobian)), lambda);
    Vector rhs = jacobian.transpose() * residual;
    if (gradientShift > 0.0) {
        const int copyCount = std::min<int>(rhs.size(), residual.size());
        rhs.head(copyCount) += gradientShift * residual.head(copyCount);
    }

    Eigen::LLT<Matrix> llt(system);
    if (llt.info() == Eigen::Success) {
        const Vector solution = llt.solve(rhs);
        if (llt.info() == Eigen::Success && solution.allFinite()) {
            return {-solution, QStringLiteral("llt")};
        }
    }

    Eigen::LDLT<Matrix> ldlt(system);
    if (ldlt.info() == Eigen::Success) {
        const Vector solution = ldlt.solve(rhs);
        if (ldlt.info() == Eigen::Success && solution.allFinite()) {
            return {-solution, QStringLiteral("ldlt")};
        }
    }

    return solveDampedLeastSquares(jacobian, residual, lambda);
}

std::pair<Vector, QString> solveSparseDampedLeastSquaresWithGradientShift(const SparseMatrix& jacobian,
                                                                          const Vector& residual,
                                                                          double lambda,
                                                                          double gradientShift) {
    SparseMatrix system = jacobian.transpose() * jacobian;
    system.makeCompressed();
    addDiagonalDamping(&system, dampingDiagonalFromNormalDiagonal(sparseNormalDiagonal(jacobian)), lambda);

    Vector rhs = jacobian.transpose() * residual;
    if (gradientShift > 0.0) {
        const int copyCount = std::min<int>(rhs.size(), residual.size());
        rhs.head(copyCount) += gradientShift * residual.head(copyCount);
    }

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
    return solveDampedLeastSquaresWithGradientShift(Matrix(jacobian), residual, lambda, gradientShift);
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

double increaseLambda(double lambda, double lambdaFactor, double maxLambda) {
    const double growthFactor = std::max(2.0, std::sqrt(std::max(lambdaFactor, 2.0)));
    if (lambda <= 0.0) {
        return std::min(gt::analysis::defaultLmMinLambda() * growthFactor, maxLambda);
    }
    return std::min(lambda * growthFactor, maxLambda);
}

double auxiliaryShiftIncreaseFactor(double lambdaFactor) {
    (void)lambdaFactor;
    return 2.0;
}

double auxiliaryShiftDecreaseFactor(double lambdaFactor) {
    (void)lambdaFactor;
    return 2.0;
}

double increaseAuxiliaryShift(double value, double lambdaFactor, double maxValue) {
    const double growthFactor = auxiliaryShiftIncreaseFactor(lambdaFactor);
    return std::min(value * growthFactor, maxValue);
}

double decreaseAuxiliaryShift(double value, double lambdaFactor, double minValue) {
    const double growthFactor = auxiliaryShiftDecreaseFactor(lambdaFactor);
    return std::max(value / growthFactor, minValue);
}

double weakAcceptanceTolerance(double residualNorm) {
    return 1.0e-12 + 1.0e-8 * std::max(1.0, std::abs(residualNorm));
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

} // namespace

namespace gt::analysis {

LevenbergMarquardtResult solveLmX(
    const std::function<Vector(const Vector&)>& residualFunction,
    const std::function<Matrix(const Vector&)>& jacobianFunction,
    const std::function<SparseMatrix(const Vector&)>& sparseJacobianFunction,
    const Vector& initialGuess,
    const FormFindingOptions& options) {
    LevenbergMarquardtResult result;
    result.output.algorithm = QStringLiteral("lm_x");

    Vector x = initialGuess;
    int functionCount = 0;
    const double minLambda = gt::analysis::normalizedLmMinLambda(options.minLambda);
    double lambda = std::max(options.initialLambda, minLambda);
    const double maxLambda = std::max(options.maxLambda, minLambda);
    const double lambdaFactor = std::max(options.lambdaFactor, 2.0);
    const double aMin = minLambda;
    const double aMax = std::max(maxLambda * 100.0, aMin);
    double gradientShift = aMin;

    auto stageStart = std::chrono::steady_clock::now();
    Vector residual = evaluateFunction(residualFunction, x, &functionCount);
    result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
    double residualNorm = gt::analysis::residualRmsNorm(residual);

    result.output.history.push_back(makeIteration(0, residualNorm, lambda, gradientShift, 0.0, true));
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
            throw std::runtime_error("LM-X received a Jacobian with inconsistent size.");
        }

        bool accepted = false;
        bool weakAccepted = false;
        double alphaUsed = 0.0;
        double stepNorm = 0.0;
        Vector latestDelta = Vector::Zero(x.size());
        Vector acceptedX = x;
        Vector acceptedResidual = residual;
        double acceptedNorm = residualNorm;
        QString methodName;

        auto solveAndTry = [&](double trialLambda, double trialShift, bool weakMode) {
            stageStart = std::chrono::steady_clock::now();
            const auto [delta, solveMethod] =
                usedSparseJacobian
                    ? solveSparseDampedLeastSquaresWithGradientShift(sparseJacobian,
                                                                     residual,
                                                                     trialLambda,
                                                                     trialShift)
                    : solveDampedLeastSquaresWithGradientShift(jacobian,
                                                               residual,
                                                               trialLambda,
                                                               trialShift);
            result.output.linearSolveTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
            methodName = solveMethod;
            latestDelta = delta;
            stepNorm = delta.norm();

            bool localAccepted = false;
            bool localWeakAccepted = false;
            double localAlpha = 0.0;
            Vector localX = x;
            Vector localResidual = residual;
            double localNorm = residualNorm;
            const double weakTolerance = weakAcceptanceTolerance(residualNorm);

            for (double alpha : std::array<double, 5>{1.0, 0.5, 0.25, 0.1, 0.01}) {
                const Vector trialX = x + alpha * delta;
                stageStart = std::chrono::steady_clock::now();
                const Vector trialResidual = evaluateFunction(residualFunction, trialX, &functionCount);
                result.output.residualEvalTimeMs += elapsedMilliseconds(stageStart, std::chrono::steady_clock::now());
                const double trialNorm = gt::analysis::residualRmsNorm(trialResidual);
                if (weakMode && options.lmxWeakTrialCallback) {
                    gt::analysis::LmXWeakTrialDiagnostic diagnostic;
                    diagnostic.iteration = iter + 1;
                    diagnostic.lambda = trialLambda;
                    diagnostic.gradientShift = trialShift;
                    diagnostic.alpha = alpha;
                    diagnostic.residualNorm = residualNorm;
                    diagnostic.trialResidualNorm = trialNorm;
                    diagnostic.stepNorm = stepNorm;
                    diagnostic.x = x;
                    diagnostic.delta = alpha * delta;
                    diagnostic.residual = residual;
                    diagnostic.trialResidual = trialResidual;
                    options.lmxWeakTrialCallback(diagnostic);
                }
                if (!weakMode && trialNorm < residualNorm) {
                    localAccepted = true;
                    localAlpha = alpha;
                    localX = trialX;
                    localResidual = trialResidual;
                    localNorm = trialNorm;
                    break;
                }
                if (weakMode && !localWeakAccepted && trialNorm <= residualNorm + weakTolerance) {
                    localWeakAccepted = true;
                    localAlpha = alpha;
                    localX = trialX;
                    localResidual = trialResidual;
                    localNorm = trialNorm;
                }
            }

            if (localAccepted || localWeakAccepted) {
                accepted = localAccepted;
                weakAccepted = !localAccepted && localWeakAccepted;
                alphaUsed = localAlpha;
                acceptedX = std::move(localX);
                acceptedResidual = std::move(localResidual);
                acceptedNorm = localNorm;
                return true;
            }
            return false;
        };

        bool stepAccepted = false;
        if (solveAndTry(lambda, gradientShift, false)) {
            stepAccepted = true;
            lambda = decreaseLambda(lambda, alphaUsed, minLambda);
            const double minimumShift = gradientShift <= aMin ? gradientShift : aMin;
            gradientShift = decreaseAuxiliaryShift(gradientShift, lambdaFactor, minimumShift);
        }
        if (stepAccepted) {
            x = std::move(acceptedX);
            residual = std::move(acceptedResidual);
            residualNorm = acceptedNorm;
        } else {
            lambda = increaseLambda(lambda, lambdaFactor, maxLambda);
            if (lambda >= maxLambda) {
                bool fallbackAccepted = false;
                bool exhaustedWeakSearch = false;
                double weakLambda = lambda;
                double weakShift = gradientShift;
                const double minimumShift = gradientShift <= aMin ? gradientShift : aMin;
                while (true) {
                    if (solveAndTry(weakLambda, weakShift, true)) {
                        fallbackAccepted = true;
                        x = std::move(acceptedX);
                        residual = std::move(acceptedResidual);
                        residualNorm = acceptedNorm;

                        if (weakShift < aMax) {
                            weakShift = increaseAuxiliaryShift(weakShift, lambdaFactor, aMax);
                        } else {
                            weakLambda = decreaseLambda(weakLambda, alphaUsed, minLambda);
                        }
                        lambda = weakLambda;
                        gradientShift = weakShift;
                        break;
                    }

                    const double increasedLambda = increaseLambda(weakLambda, lambdaFactor, maxLambda);
                    if (increasedLambda > weakLambda) {
                        weakLambda = increasedLambda;
                        continue;
                    }

                    const double nextShift =
                        decreaseAuxiliaryShift(weakShift, lambdaFactor, minimumShift);
                    if (nextShift < weakShift) {
                        weakShift = nextShift;
                        continue;
                    }

                    exhaustedWeakSearch = true;
                    break;
                }

                if (!fallbackAccepted && exhaustedWeakSearch) {
                    result.exitFlag = -1;
                } else if (!fallbackAccepted) {
                    result.exitFlag = -1;
                }
            }
        }

        if (!methodName.isEmpty()) {
            recordLinearSolveMethod(&result.output, methodName);
        }

        ++iter;
        result.output.history.push_back(makeIteration(iter,
                                                      residualNorm,
                                                      lambda,
                                                      gradientShift,
                                                      stepNorm,
                                                      accepted || weakAccepted));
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

} // namespace gt::analysis
