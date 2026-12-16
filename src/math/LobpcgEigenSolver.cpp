#include "math/LobpcgEigenSolver.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <vector>

#include <Eigen/QR>

namespace {

using gt::math::LobpcgOptions;
using gt::math::LobpcgProgress;
using gt::math::LobpcgProgressCallback;
using gt::math::LobpcgResult;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;

constexpr double kOrthonormalTolerance = 1.0e-10;

Matrix stableOrthonormalColumns(const Matrix& input) {
    if (input.rows() <= 0 || input.cols() <= 0) {
        return Matrix::Zero(input.rows(), 0);
    }

    std::vector<Vector> columns;
    columns.reserve(static_cast<std::size_t>(input.cols()));
    for (int col = 0; col < input.cols(); ++col) {
        Vector v = input.col(col);
        for (const Vector& q : columns) {
            v -= q * q.dot(v);
        }
        for (const Vector& q : columns) {
            v -= q * q.dot(v);
        }
        const double norm = v.norm();
        if (std::isfinite(norm) && norm > kOrthonormalTolerance) {
            columns.push_back(v / norm);
        }
    }

    Matrix result(input.rows(), static_cast<int>(columns.size()));
    for (int col = 0; col < static_cast<int>(columns.size()); ++col) {
        result.col(col) = columns[static_cast<std::size_t>(col)];
    }
    return result;
}

Matrix deterministicInitialBlock(int rows, int cols) {
    Matrix block = Matrix::Zero(rows, cols);
    for (int col = 0; col < cols; ++col) {
        for (int row = 0; row < rows; ++row) {
            const double a = std::sin(0.731 * static_cast<double>((row + 1) * (col + 1)));
            const double b = std::cos(0.193 * static_cast<double>((row + 3) * (col + 2)));
            block(row, col) = a + b;
        }
    }
    return stableOrthonormalColumns(block);
}

Vector jacobiInverseDiagonal(const SparseMatrix& matrix) {
    Vector diagonal = Vector::Zero(matrix.rows());
    for (int outer = 0; outer < matrix.outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(matrix, outer); it; ++it) {
            if (it.row() == it.col()) {
                diagonal(it.row()) = it.value();
            }
        }
    }
    double maxAbs = 0.0;
    for (int idx = 0; idx < diagonal.size(); ++idx) {
        if (std::isfinite(diagonal(idx))) {
            maxAbs = std::max(maxAbs, std::abs(diagonal(idx)));
        }
    }
    const double floorValue = std::max(1.0e-18, 1.0e-14 * std::max(1.0, maxAbs));
    Vector inverse = Vector::Zero(diagonal.size());
    for (int idx = 0; idx < diagonal.size(); ++idx) {
        const double value = std::abs(diagonal(idx));
        inverse(idx) = 1.0 / std::max(value, floorValue);
    }
    return inverse;
}

Matrix applyJacobi(const Matrix& residuals, const Vector& inverseDiagonal) {
    if (residuals.rows() != inverseDiagonal.size()) {
        return residuals;
    }
    return inverseDiagonal.asDiagonal() * residuals;
}

void sortEigenpairs(Vector* eigenvalues, Matrix* eigenvectors) {
    if (eigenvalues == nullptr || eigenvectors == nullptr || eigenvalues->size() <= 1) {
        return;
    }
    std::vector<int> order(static_cast<std::size_t>(eigenvalues->size()));
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [eigenvalues](int lhs, int rhs) {
        return (*eigenvalues)(lhs) < (*eigenvalues)(rhs);
    });
    Vector sortedValues(eigenvalues->size());
    Matrix sortedVectors(eigenvectors->rows(), eigenvectors->cols());
    for (int idx = 0; idx < static_cast<int>(order.size()); ++idx) {
        sortedValues(idx) = (*eigenvalues)(order[static_cast<std::size_t>(idx)]);
        sortedVectors.col(idx) = eigenvectors->col(order[static_cast<std::size_t>(idx)]);
    }
    *eigenvalues = sortedValues;
    *eigenvectors = sortedVectors;
}

Vector residualNormsFor(const SparseMatrix& matrix,
                        const Vector& eigenvalues,
                        const Matrix& eigenvectors) {
    Vector residuals = Vector::Zero(eigenvalues.size());
    for (int col = 0; col < eigenvalues.size(); ++col) {
        const Vector r = matrix * eigenvectors.col(col) - eigenvalues(col) * eigenvectors.col(col);
        residuals(col) = r.norm();
    }
    return residuals;
}

int countConverged(const Vector& residualNorms, double tolerance) {
    int count = 0;
    for (int idx = 0; idx < residualNorms.size(); ++idx) {
        if (std::isfinite(residualNorms(idx)) && residualNorms(idx) <= tolerance) {
            ++count;
        }
    }
    return count;
}

Matrix selectUnconvergedColumns(const Matrix& source,
                                const Vector& residualNorms,
                                double tolerance,
                                int maxColumns) {
    if (source.rows() <= 0 || source.cols() <= 0 || maxColumns <= 0) {
        return Matrix::Zero(source.rows(), 0);
    }
    std::vector<int> indices;
    indices.reserve(static_cast<std::size_t>(
        std::min(static_cast<int>(source.cols()), maxColumns)));
    for (int col = 0; col < source.cols() && static_cast<int>(indices.size()) < maxColumns; ++col) {
        if (col >= residualNorms.size() || residualNorms(col) > tolerance) {
            indices.push_back(col);
        }
    }
    Matrix result(source.rows(), static_cast<int>(indices.size()));
    for (int col = 0; col < static_cast<int>(indices.size()); ++col) {
        result.col(col) = source.col(indices[static_cast<std::size_t>(col)]);
    }
    return result;
}

} // namespace

namespace gt::math {

LobpcgResult solveSmallestEigenpairsLobpcg(const SparseMatrix& matrix,
                                           const LobpcgOptions& options,
                                           const LobpcgProgressCallback& progressCallback) {
    LobpcgResult result;
    const int n = static_cast<int>(matrix.rows());
    if (n <= 0 || matrix.cols() != matrix.rows()) {
        result.status = QStringLiteral("invalid_matrix");
        return result;
    }

    const int targetCount = std::clamp(options.eigenvalueCount, 1, n);
    const int maxIterations = std::max(1, options.maxIterations);
    const double tolerance = options.residualTolerance > 0.0
                                 ? options.residualTolerance
                                 : 1.0e-8;
    const Vector inverseDiagonal = options.useJacobiPreconditioner
                                       ? jacobiInverseDiagonal(matrix)
                                       : Vector::Ones(n);

    Matrix x = deterministicInitialBlock(n, targetCount);
    if (x.cols() < targetCount) {
        Matrix identitySeed = Matrix::Zero(n, targetCount);
        for (int col = 0; col < targetCount; ++col) {
            identitySeed(col % n, col) = 1.0;
        }
        x = stableOrthonormalColumns([&]() {
            Matrix combined(n, x.cols() + identitySeed.cols());
            if (x.cols() > 0) {
                combined.block(0, 0, n, x.cols()) = x;
            }
            combined.block(0, x.cols(), n, identitySeed.cols()) = identitySeed;
            return combined;
        }());
    }
    x = x.leftCols(std::min(targetCount, static_cast<int>(x.cols())));
    Matrix p = Matrix::Zero(n, 0);
    Vector theta = Vector::Zero(x.cols());
    Matrix residual = Matrix::Zero(n, x.cols());
    Vector residualNorms = Vector::Constant(x.cols(), std::numeric_limits<double>::infinity());

    for (int iteration = 1; iteration <= maxIterations; ++iteration) {
        Matrix trial(n, x.cols() + p.cols());
        trial.block(0, 0, n, x.cols()) = x;
        if (p.cols() > 0) {
            trial.block(0, x.cols(), n, p.cols()) = p;
        }
        if (iteration > 1 && residual.cols() > 0) {
            const Matrix unconvergedResiduals =
                selectUnconvergedColumns(residual, residualNorms, tolerance, targetCount);
            if (unconvergedResiduals.cols() > 0) {
                const Matrix w = applyJacobi(unconvergedResiduals, inverseDiagonal);
                Matrix expanded(n, trial.cols() + w.cols());
                expanded.block(0, 0, n, trial.cols()) = trial;
                expanded.block(0, trial.cols(), n, w.cols()) = w;
                trial = expanded;
            }
        }

        Matrix q = stableOrthonormalColumns(trial);
        if (q.cols() <= 0) {
            result.status = QStringLiteral("empty_trial_space");
            return result;
        }

        const Matrix aq = matrix * q;
        Matrix smallMatrix = q.transpose() * aq;
        smallMatrix = 0.5 * (smallMatrix + smallMatrix.transpose());

        Vector smallValues;
        Matrix smallVectors;
        if (!denseSelfAdjointEigenSolve(smallMatrix, &smallValues, &smallVectors)) {
            result.status = QStringLiteral("rayleigh_ritz_failed");
            return result;
        }
        sortEigenpairs(&smallValues, &smallVectors);

        const int keepCount = std::min(targetCount, static_cast<int>(smallValues.size()));
        theta = smallValues.head(keepCount);
        x = q * smallVectors.leftCols(keepCount);
        Matrix orthonormalX = stableOrthonormalColumns(x);
        if (orthonormalX.cols() < keepCount) {
            result.eigenvalues = theta.head(std::min<int>(theta.size(), orthonormalX.cols()));
            result.eigenvectors = orthonormalX;
            result.residualNorms = residualNormsFor(matrix, result.eigenvalues, result.eigenvectors);
            result.converged = false;
            result.status = QStringLiteral("rank_deficient_iteration_space");
            return result;
        }
        x = orthonormalX.leftCols(keepCount);

        residual.resize(n, keepCount);
        for (int col = 0; col < keepCount; ++col) {
            residual.col(col) = matrix * x.col(col) - theta(col) * x.col(col);
        }
        residualNorms = Vector::Zero(keepCount);
        for (int col = 0; col < keepCount; ++col) {
            residualNorms(col) = residual.col(col).norm();
        }

        const int convergedCount = countConverged(residualNorms, tolerance);
        result.iterations = iteration;
        result.convergedCount = convergedCount;

        if (progressCallback) {
            LobpcgProgress progress;
            progress.iteration = iteration;
            progress.maxIterations = maxIterations;
            progress.convergedCount = convergedCount;
            progress.targetCount = targetCount;
            progress.minEigenvalue = theta.size() > 0
                                         ? theta.minCoeff()
                                         : std::numeric_limits<double>::quiet_NaN();
            progress.maxResidualNorm = residualNorms.size() > 0
                                           ? residualNorms.maxCoeff()
                                           : 0.0;
            if (progressCallback(progress)) {
                result.eigenvalues = theta;
                result.eigenvectors = x;
                result.residualNorms = residualNorms;
                result.converged = false;
                result.status = QStringLiteral("stopped");
                return result;
            }
        }

        if (convergedCount >= targetCount) {
            result.eigenvalues = theta;
            result.eigenvectors = x;
            result.residualNorms = residualNorms;
            result.converged = true;
            result.status = QStringLiteral("converged");
            return result;
        }

        Matrix correction = applyJacobi(residual, inverseDiagonal);
        correction = -correction;
        p = stableOrthonormalColumns(correction);
        if (p.cols() > targetCount) {
            p = p.leftCols(targetCount);
        }
    }

    result.eigenvalues = theta;
    result.eigenvectors = x;
    result.residualNorms = residualNorms;
    result.converged = result.convergedCount >= targetCount;
    result.status = result.converged ? QStringLiteral("converged") : QStringLiteral("not_converged");
    return result;
}

} // namespace gt::math
