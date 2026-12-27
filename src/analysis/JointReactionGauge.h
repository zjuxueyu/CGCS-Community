#pragma once
#include "analysis/FormFindingTypes.h"
#include <Eigen/LU>
#include <unordered_map>
#include <stdexcept>

namespace gt::analysis {
// A rigid hinge described by two coincident point pairs has six equations
// but only five independent reactions. Cylinders and slides likewise contain
// one and two dependent equations. Fix only the unobservable part of each
// local multiplier increment, never remove a physical equation or soften G.
// In [A G'; G -N*N'] the extra block acts in ker(G') and leaves the primal
// solution and G'*lambda unchanged. Keep the original residual for acceptance.
// Closed-loop dependencies between different joints still use the ordinary
// global fallback. Other constraints, including cable slip, are untouched.
inline void fixJointReactionGauge(math::SparseMatrix& kkt, const math::Matrix& constraints, int dofNumber) {
    using math::Triplet;
    using math::Matrix;
    using math::SparseMatrix;
    std::vector<Triplet> terms;
    int offset = dofNumber;
    for (int row = 0; row < constraints.rows(); ++row) {
        const int type = static_cast<int>(std::llround(constraints(row, 1)));
        const int count = type == 2 ? 6 : type == 3 ? 3 : type == 4 ? 5 : type == 5 ? 7 : 1;
        const int first = offset;
        offset += count;
        if (type != 2 && type != 4 && type != 5)
            continue;
        if (offset > kkt.cols())
            throw std::logic_error("Inconsistent joint constraint layout.");
        // Extract G' on this joint's DOFs only. Each column has at most
        // seven anchors, each with at most six DOFs. Using G' directly
        // avoids squaring the condition number on very short guide axes.
        std::unordered_map<int, int> local;
        Matrix transpose = Matrix::Zero(42, count);
        for (int j = 0; j < count; ++j) {
            for (SparseMatrix::InnerIterator it(kkt, first + j); it; ++it) {
                if (it.row() >= dofNumber || it.value() == 0.)
                    continue;
                const auto index = local.emplace(int(it.row()), int(local.size())).first->second;
                if (index >= transpose.rows())
                    throw std::logic_error("Invalid joint kinematics.");
                transpose(index, j) = it.value();
            }
        }
        if (local.empty() || !transpose.allFinite())
            continue;
        Eigen::FullPivLU<Matrix> lu(transpose.topRows(local.size()));
        lu.setThreshold(1.e-11);
        const int nullity = static_cast<int>(lu.dimensionOfKernel());
        if (nullity <= 0 || nullity > (type == 5 ? 2 : 1))
            continue;
        const Matrix null = lu.kernel();
        const Matrix gauge = null * null.transpose();
        for (int i = 0; i < count; ++i)
            for (int j = 0; j < count; ++j)
                terms.emplace_back(first + i, first + j, -gauge(i, j));
    }
    if (!terms.empty()) {
        SparseMatrix gauge(kkt.rows(), kkt.cols());
        gauge.setFromTriplets(terms.begin(), terms.end());
        kkt += gauge;
        kkt.makeCompressed();
    }
}
} // namespace gt::analysis
