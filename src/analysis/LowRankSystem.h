#pragma once

#include "analysis/FormFindingTypes.h"

namespace gt::analysis {

// A tangent represented as B + left * right.transpose(). Scaling the equilibrium
// rows and the unknowns generally makes the two factors different.
struct LowRankUpdate {
    math::Matrix left, right;
    void balance();
    void measureMaxima(const math::SparseMatrix& base, const math::Vector& rowScale,
                       const math::Vector& colScale, math::Vector& rows, math::Vector& cols) const;
};
using LowRankFunction = std::function<LowRankUpdate(const math::Vector&)>;

math::Vector lowRankRowSquaredNorms(const math::SparseMatrix& base,
                                    const math::Matrix& left, const math::Matrix& right);

// [ base, left ; right^T, corner ]. Auxiliary rows only exist in the linear solver.
math::SparseMatrix borderedSystem(const math::SparseMatrix& base, const math::Matrix& left,
                                  const math::Matrix& right, const math::Matrix& corner);

namespace detail {
LevenbergMarquardtResult solveWithLowRank(
    const std::function<math::Vector(const math::Vector&)>& residualFunction,
    const std::function<math::Matrix(const math::Vector&)>& jacobianFunction,
    const math::Vector& initialGuess, const FormFindingOptions& options,
    const std::function<math::SparseMatrix(const math::Vector&)>& sparseJacobianFunction,
    const LowRankFunction& update);
}
} // namespace gt::analysis
