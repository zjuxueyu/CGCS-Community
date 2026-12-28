#pragma once

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "math/ConstraintNullspace.h"

#include <cmath>
#include <stdexcept>

namespace gt::analysis::constraint_tangent {

// 同一个切线状态用于模态和稳定分析。约束行必须完整，不能把缺失的雅可比块当成自由度。
inline math::SparseMatrix jacobianAt(const CasadiEquilibriumSystem& system, const math::Vector& state) {
    const int rows = system.dofNumber + system.constraintNumber;
    if (state.size() != system.unknownNumber) {
        throw std::invalid_argument("Tangent state does not match the equilibrium system.");
    }
    if (system.sparseJacobianFunction) {
        math::SparseMatrix jacobian = system.sparseJacobianFunction(state);
        if (jacobian.rows() >= rows && jacobian.cols() >= system.dofNumber) {
            return jacobian;
        }
    }
    if (system.jacobianFunction) {
        const math::Matrix dense = system.jacobianFunction(state);
        if (dense.rows() >= rows && dense.cols() >= system.dofNumber) {
            return dense.sparseView();
        }
    }
    throw std::runtime_error("Tangent Jacobian is missing DOF or constraint rows.");
}

inline math::SparseMatrix constraintRows(const CasadiEquilibriumSystem& system,
                                         const math::SparseMatrix& jacobian) {
    return jacobian.block(system.dofNumber, 0, system.constraintNumber, system.dofNumber);
}

inline math::Vector equilibriumState(const CasadiEquilibriumSystem& system,
                                     const math::Vector& input, bool forceZeroMultipliers) {
    const int dof = system.dofNumber;
    const int count = system.constraintNumber;
    const auto& source = input.size() ? input : system.initialGuess;
    if (source.size() < dof || !source.head(dof).allFinite()) {
        throw std::invalid_argument("Incomplete or non-finite tangent configuration.");
    }
    math::Vector state = math::Vector::Zero(system.unknownNumber);
    state.head(dof) = source.head(dof);
    if (count == 0 || forceZeroMultipliers) {
        return state;
    }
    // 已知反力可贡献几何刚度，尤其不能因约束冗余将其置零。只补齐缺失的反力
    // （例如局部稳定附加的参考支座），输入为空时 initialGuess 只提供位形。
    int missing = 0;
    for (int i = dof; i < dof + count; ++i) {
        if (i < input.size() && std::isfinite(input(i))) {
            state(i) = input(i);
        } else {
            ++missing;
        }
    }
    if (missing == 0) {
        return state;
    }
    const math::Vector residual = system.residualFunction(state);
    if (residual.size() < dof || !residual.head(dof).allFinite()) {
        throw std::runtime_error("Cannot recover reactions from the equilibrium residual.");
    }
    math::SparseMatrix rows = constraintRows(system, jacobianAt(system, state));
    if (missing != count) {
        // 将已知乘子列排除在最小范数补解之外，其广义力已在 residual 中。
        for (int col = 0; col < rows.outerSize(); ++col) {
            for (math::SparseMatrix::InnerIterator it(rows, col); it; ++it) {
                const auto i = dof + it.row();
                if (i < input.size() && std::isfinite(input(i))) {
                    it.valueRef() = 0.;
                }
            }
        }
    }
    state.tail(count) += math::minimumNormConstraintReactions(rows, -residual.head(dof));
    return state;
}

inline math::SparseMatrix symmetrized(const math::SparseMatrix& matrix) {
    math::SparseMatrix result = 0.5 * (matrix + math::SparseMatrix(matrix.transpose()));
    result.prune(0.);
    result.makeCompressed();
    return result;
}

inline math::SparseMatrix project(const math::SparseMatrix& matrix, const math::SparseMatrix& basis) {
    const math::SparseMatrix basisTranspose = basis.transpose();
    return symmetrized(basisTranspose * (matrix * basis));
}

} // namespace gt::analysis::constraint_tangent
