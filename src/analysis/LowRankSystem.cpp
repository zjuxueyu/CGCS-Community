#include "analysis/LowRankSystem.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gt::analysis {
using math::Matrix;
using math::Vector;
using math::SparseMatrix;

void LowRankUpdate::balance() {
    // In LM units one factor can be many orders larger than the other.
    // Rescale each pair without changing its outer product.
    for (int k = 0; k < left.cols(); ++k) {
        const double a = left.col(k).norm(), b = right.col(k).norm();
        if (a > 0. && b > 0.) {
            const double s = std::sqrt(b) / std::sqrt(a);
            left.col(k) *= s;
            right.col(k) /= s;
        }
    }
}

Vector lowRankRowSquaredNorms(const SparseMatrix& base, const Matrix& left, const Matrix& right) {
    // diag((B + U V^T)(B + U V^T)^T), including cross terms between chambers.
    const Matrix gram = right.transpose() * right;
    const Matrix cross = base * right;
    Vector norms = ((left * gram + 2. * cross).array() * left.array()).rowwise().sum();
    for (int j = 0; j < base.outerSize(); ++j)
        for (SparseMatrix::InnerIterator it(base, j); it; ++it)
            norms[it.row()] += it.value() * it.value();
    return norms.cwiseMax(0.);
}

void LowRankUpdate::measureMaxima(const SparseMatrix& base, const Vector& r, const Vector& c,
                                  Vector& rows, Vector& cols) const {
    // Exact Ruiz maxima. First visit the structural entries, then use a bound
    // on |UV^T| to skip implicit entries that cannot improve a row/column.
    for (int j = 0; j < base.outerSize(); ++j) {
        for (SparseMatrix::InnerIterator it(base, j); it; ++it) {
            const int i = int(it.row());
            const double v = std::abs(it.value() + left.row(i).dot(right.row(j))) * r[i] * c[j];
            if (std::isfinite(v)) {
                rows[i] = std::max(rows[i], v);
                cols[j] = std::max(cols[j], v);
            }
        }
    }
    const Vector maxLeft = (left.cwiseAbs().array().colwise() * r.array()).colwise().maxCoeff().transpose();
    const Vector maxRight = (right.cwiseAbs().array().colwise() * c.array()).colwise().maxCoeff().transpose();
    for (int i = 0; i < base.rows(); ++i) {
        if (r[i] * left.row(i).cwiseAbs().dot(maxRight) <= rows[i]) continue;
        for (int j = 0; j < base.cols(); ++j) {
            const double v = std::abs(left.row(i).dot(right.row(j))) * r[i] * c[j];
            if (v > rows[i] && std::isfinite(v) && base.coeff(i, j) == 0.) rows[i] = v;
        }
    }
    for (int j = 0; j < base.cols(); ++j) {
        if (c[j] * right.row(j).cwiseAbs().dot(maxLeft) <= cols[j]) continue;
        for (int i = 0; i < base.rows(); ++i) {
            const double v = std::abs(left.row(i).dot(right.row(j))) * r[i] * c[j];
            if (v > cols[j] && std::isfinite(v) && base.coeff(i, j) == 0.) cols[j] = v;
        }
    }
}

SparseMatrix borderedSystem(const SparseMatrix& base, const Matrix& left,
                            const Matrix& right, const Matrix& corner) {
    const int n = int(base.rows()), m = int(left.cols());
    if (base.cols() != n || left.rows() != n || right.rows() != n || right.cols() != m
        || corner.rows() != m || corner.cols() != m)
        throw std::logic_error("Inconsistent low-rank linear system sizes.");
    SparseMatrix out(n + m, n + m);
    out.reserve(base.nonZeros() + left.size() + right.size() + corner.size());
    for (int j = 0; j < n; ++j) {
        out.startVec(j);
        for (SparseMatrix::InnerIterator it(base, j); it; ++it)
            out.insertBack(it.row(), j) = it.value();
        for (int k = 0; k < m; ++k)
            if (right(j,k) != 0.) out.insertBack(n + k, j) = right(j,k);
    }
    for (int k = 0; k < m; ++k) {
        out.startVec(n + k);
        for (int i = 0; i < n; ++i)
            if (left(i,k) != 0.) out.insertBack(i, n + k) = left(i,k);
        for (int i = 0; i < m; ++i)
            if (corner(i,k) != 0.) out.insertBack(n + i, n + k) = corner(i,k);
    }
    out.finalize();
    return out;
}

} // namespace gt::analysis
