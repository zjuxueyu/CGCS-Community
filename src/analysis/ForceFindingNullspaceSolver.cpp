#include "analysis/ForceFindingNullspaceSolver.h"

#include <Eigen/SVD>

#include <algorithm>
#include <cmath>

namespace {

using gt::analysis::ForceFindingNullspaceResult;
using gt::analysis::ForceFindingOptions;
using gt::math::Matrix;
using gt::math::Vector;

Matrix computePseudoinverse(const Matrix& matrix, double tolerance) {
    if (matrix.rows() == 0 || matrix.cols() == 0) {
        return Matrix::Zero(matrix.cols(), matrix.rows());
    }

    const Eigen::JacobiSVD<Matrix> svd(matrix, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const Vector singularValues = svd.singularValues();
    if (singularValues.size() == 0) {
        return Matrix::Zero(matrix.cols(), matrix.rows());
    }

    Matrix inverseS = Matrix::Zero(svd.matrixV().cols(), svd.matrixU().cols());
    for (int idx = 0; idx < singularValues.size(); ++idx) {
        if (singularValues(idx) > tolerance) {
            inverseS(idx, idx) = 1.0 / singularValues(idx);
        }
    }
    return svd.matrixV() * inverseS * svd.matrixU().transpose();
}

Vector normalizeMode(const Vector& modeVector,
                     const QString& normalizationMode) {
    if (modeVector.size() == 0) {
        return modeVector;
    }

    double scaleValue = 1.0;
    if (normalizationMode.trimmed().compare(QStringLiteral("norm2"), Qt::CaseInsensitive) == 0) {
        scaleValue = modeVector.norm();
    } else {
        scaleValue = modeVector.cwiseAbs().maxCoeff();
    }
    if (!(std::isfinite(scaleValue)) || scaleValue < 1.0e-14) {
        scaleValue = 1.0;
    }
    return modeVector / scaleValue;
}

} // namespace

namespace gt::analysis {

ForceFindingNullspaceResult ForceFindingNullspaceSolver::solve(const Matrix& equilibriumMatrixA,
                                                               const Matrix& constraintMatrixC,
                                                               const ForceFindingOptions& options) {
    ForceFindingNullspaceResult result;

    const int memberCount = static_cast<int>(equilibriumMatrixA.cols());
    const int constraintCount = static_cast<int>(constraintMatrixC.cols());
    if (memberCount <= 0) {
        result.singularValues = Vector::Zero(0);
        result.nullspaceBasis = Matrix::Zero(0, 0);
        result.forceModes = Matrix::Zero(0, 0);
        result.lambdaModes = Matrix::Zero(constraintCount, 0);
        result.modeResidualNorms = Vector::Zero(0);
        result.projectedMatrix = Matrix::Zero(equilibriumMatrixA.rows(), 0);
        result.pseudoinverseC = Matrix::Zero(constraintCount, constraintMatrixC.rows());
        return result;
    }

    Matrix constraintBasis = Matrix::Zero(constraintMatrixC.rows(), 0);
    result.pseudoinverseC = Matrix::Zero(constraintCount, constraintMatrixC.rows());
    result.constraintRank = 0;
    if (constraintCount > 0 && constraintMatrixC.rows() > 0) {
        const Eigen::JacobiSVD<Matrix> constraintSvd(constraintMatrixC, Eigen::ComputeThinU | Eigen::ComputeThinV);
        const Vector constraintSingularValues = constraintSvd.singularValues();
        result.constraintRank = 0;
        for (int idx = 0; idx < constraintSingularValues.size(); ++idx) {
            if (constraintSingularValues(idx) > options.singularTolerance) {
                ++result.constraintRank;
            }
        }
        if (result.constraintRank > 0) {
            constraintBasis = constraintSvd.matrixU().leftCols(result.constraintRank);
        }
        result.pseudoinverseC = computePseudoinverse(constraintMatrixC, options.singularTolerance);
    }

    result.projectedMatrix = equilibriumMatrixA;
    if (constraintBasis.cols() > 0) {
        result.projectedMatrix = equilibriumMatrixA - constraintBasis * (constraintBasis.transpose() * equilibriumMatrixA);
    }

    const Eigen::JacobiSVD<Matrix> svd(result.projectedMatrix, Eigen::ComputeThinU | Eigen::ComputeThinV);
    result.singularValues = svd.singularValues();
    result.rank = 0;
    for (int idx = 0; idx < result.singularValues.size(); ++idx) {
        if (result.singularValues(idx) > options.singularTolerance) {
            ++result.rank;
        }
    }

    const int vCols = static_cast<int>(svd.matrixV().cols());
    result.rank = std::min(result.rank, vCols);
    result.nullity = std::max(0, vCols - result.rank);
    if (result.nullity <= 0) {
        result.nullspaceBasis = Matrix::Zero(memberCount, 0);
        result.forceModes = Matrix::Zero(memberCount, 0);
        result.lambdaModes = Matrix::Zero(constraintCount, 0);
        result.modeResidualNorms = Vector::Zero(0);
        return result;
    }

    result.nullspaceBasis = svd.matrixV().rightCols(result.nullity);
    result.forceModes = Matrix::Zero(memberCount, result.nullity);
    result.lambdaModes = Matrix::Zero(constraintCount, result.nullity);
    result.modeResidualNorms = Vector::Zero(result.nullity);

    for (int modeIdx = 0; modeIdx < result.nullity; ++modeIdx) {
        Vector forceVector = result.nullspaceBasis.col(modeIdx);
        forceVector = normalizeMode(forceVector, options.modeNormalization);
        result.nullspaceBasis.col(modeIdx) = forceVector;
        result.forceModes.col(modeIdx) = forceVector;
        if (constraintCount > 0) {
            result.lambdaModes.col(modeIdx) = -result.pseudoinverseC * (equilibriumMatrixA * forceVector);
        }
        result.modeResidualNorms(modeIdx) =
            (equilibriumMatrixA * forceVector + constraintMatrixC * result.lambdaModes.col(modeIdx)).norm();
    }

    return result;
}

} // namespace gt::analysis
