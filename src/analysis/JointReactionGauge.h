#pragma once

#include "math/ConstraintRank.h"
#include "math/LinearAlgebra.h"
#include <Eigen/LU>
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace gt::analysis {

// For a bilateral constraint Jacobian G the only indeterminate reaction
// increments are in ker(G^T). Add -s N N^T there, never in the displacement
// space or on independent constraints. With compatible b in G dq = b,
// projection onto N gives N^T dlambda = 0 exactly. Incompatible b MUST
// still be rejected against the original residual, not the gauged matrix.
// Appended load parameters, friction slip variables and unilateral contact
// witnesses are not bilateral constraints and must not enter this block.
class ConstraintReactionGauge {
    struct Block {
        std::vector<int> rows;
        math::Matrix basis;
        double scale = 1.;
    };
    int dofs_, count_, nullity_ = 0;
    std::vector<Block> blocks_;

public:
    ConstraintReactionGauge(const math::SparseMatrix& kkt, int dofs, int count)
        : dofs_(dofs), count_(count) {
        using namespace math;
        if (dofs < 0 || count < 0 || dofs + count > std::min(kkt.cols(), kkt.rows()))
            throw std::invalid_argument("Invalid constraint block in KKT matrix.");
        if (!count) return;

        // Work on the original G^T, before equation scaling. Coupling via
        // shared DOFs catches loops through several bodies and supports,
        // but keeps independent supports O(nnz), even for very large FE meshes.
        std::vector<int> parent(count), owner(dofs, -1);
        std::iota(parent.begin(), parent.end(), 0);
        const auto root = [&](int i) {
            while (parent[i] != i) {
                parent[i] = parent[parent[i]];
                i = parent[i];
            }
            return i;
        };
        for (int j = 0; j < count; ++j) {
            for (SparseMatrix::InnerIterator it(kkt, dofs + j); it && it.row() < dofs; ++it) {
                if (it.value() == 0.) continue;
                int& first = owner[it.row()];
                if (first < 0) first = j;
                else parent[root(j)] = root(first);
            }
        }
        std::vector<std::vector<int>> rows(count), coordinates(count);
        for (int j = 0; j < count; ++j) rows[root(j)].push_back(j);
        for (int i = 0; i < dofs; ++i) {
            if (owner[i] < 0) continue;
            auto& ids = coordinates[root(owner[i])];
            owner[i] = static_cast<int>(ids.size());
            ids.push_back(i);
        }
        for (int k = 0; k < count; ++k) {
            const int m = static_cast<int>(rows[k].size());
            const int n = static_cast<int>(coordinates[k].size());
            if (!m || (m == 1 && n)) continue;
            if (!n) {
                // A zero row has no reaction. Its original geometric residual
                // must still vanish, even when the linearization is singular.
                blocks_.push_back({std::move(rows[k]), Matrix::Identity(1, 1), 1.});
                ++nullity_;
                continue;
            }
            Matrix gt = Matrix::Zero(n, m);
            Vector norms(m);
            double diagonal = 0.;
            for (int i : coordinates[k])
                diagonal = std::max(diagonal, std::abs(kkt.coeff(i, i)));
            for (int j = 0; j < m; ++j) {
                for (SparseMatrix::InnerIterator it(kkt, dofs + rows[k][j]); it && it.row() < dofs; ++it)
                    if (it.value() != 0.) gt(owner[it.row()], j) = it.value();
                norms[j] = gt.col(j).stableNorm();
                if (!(norms[j] > 0.) || !std::isfinite(norms[j]))
                    throw std::runtime_error("Nonfinite constraint Jacobian.");
                gt.col(j) /= norms[j];
            }
            Eigen::FullPivLU<Matrix> lu(gt);
            lu.setThreshold(kConstraintRelativeRankTolerance);
            const int d = static_cast<int>(lu.dimensionOfKernel());
            if (!d) continue;

            // Undo column scaling before orthonormalizing: minimum change in
            // physical multipliers, not in scaled Newton coordinates.
            const Matrix kernel = norms.cwiseInverse().asDiagonal() * lu.kernel();
            Eigen::HouseholderQR<Matrix> qr(kernel);
            Matrix basis = qr.householderQ() * Matrix::Identity(m, d);
            // Match the order of G A^-1 G^T for small Newmark steps. This
            // scale only affects the unobservable eigenspace of the dual.
            const double scale = std::clamp(norms.squaredNorm() / m / std::max(1., diagonal), 1.e-24, 1.e12);
            blocks_.push_back({std::move(rows[k]), std::move(basis), scale});
            nullity_ += d;
        }
    }

    int nullity() const { return nullity_; }

    math::Vector redundantPart(const math::Vector& lambda) const {
        if (lambda.size() != count_) throw std::invalid_argument("Wrong reaction vector size.");
        math::Vector result = math::Vector::Zero(count_);
        for (const auto& b : blocks_) {
            math::Vector x(b.rows.size());
            for (int i = 0; i < x.size(); ++i) x[i] = lambda[b.rows[i]];
            const math::Vector y = b.basis * (b.basis.transpose() * x);
            for (int i = 0; i < x.size(); ++i) result[b.rows[i]] = y[i];
        }
        return result;
    }

    void apply(math::SparseMatrix& kkt) const {
        if (!nullity_) return;
        std::vector<math::Triplet> terms;
        for (const auto& b : blocks_) {
            const math::Matrix gauge = -b.scale * (b.basis * b.basis.transpose());
            for (int j = 0; j < gauge.cols(); ++j)
                for (int i = 0; i < gauge.rows(); ++i)
                    terms.emplace_back(dofs_ + b.rows[i], dofs_ + b.rows[j], gauge(i, j));
        }
        math::SparseMatrix dual(kkt.rows(), kkt.cols());
        dual.setFromTriplets(terms.begin(), terms.end());
        kkt += dual;
        kkt.makeCompressed();
    }
};

inline int fixConstraintReactionGauge(math::SparseMatrix& kkt, int dofs, int count) {
    const ConstraintReactionGauge gauge(kkt, dofs, count);
    gauge.apply(kkt);
    return gauge.nullity();
}
} // namespace gt::analysis
