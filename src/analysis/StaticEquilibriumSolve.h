#pragma once

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/JointReactionGauge.h"
#include "analysis/LevenbergMarquardtSolver.h"
#include "analysis/LowRankSystem.h"
#include "analysis/SealedGas.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace gt::analysis {

// Both equilibrium paths use [coordinates, bilateral reactions, optional slips].
// The gauge belongs only to the tangent, in the original physical units. The
// residual, line search and convergence checks always see *all* original rows.
inline LevenbergMarquardtResult solveStaticEquilibrium(
    const CasadiEquilibriumSystem& system, int constraintCount,
    const math::Vector& rowScale, const math::Vector& initialGuess,
    const FormFindingOptions& options, bool preserveInitialReactions = true,
    const SealedGas* gas = nullptr) {
    using math::Matrix;
    using math::SparseMatrix;
    using math::Vector;
    const int dofs = system.dofNumber;
    if (constraintCount < 0 || dofs + constraintCount > system.unknownNumber
        || rowScale.size() != system.unknownNumber || initialGuess.size() != system.unknownNumber)
        throw std::logic_error("Inconsistent static constraint layout.");

    const auto residual = [&](const Vector& x) -> Vector {
        return rowScale.cwiseProduct(system.residualFunction(x));
    };
    bool hasRedundancy = false;
    const auto fix = [&](SparseMatrix& kkt) {
        if (constraintCount > 0 && fixConstraintReactionGauge(kkt, dofs, constraintCount) > 0)
            hasRedundancy = true;
    };
    const auto dense = [&](const Vector& x) -> Matrix {
        Matrix jacobian = system.jacobianFunction(x);
        if (constraintCount > 0) {
            SparseMatrix kkt = jacobian.sparseView();
            fix(kkt);
            if (hasRedundancy) jacobian = Matrix(kkt);
        }
        jacobian.array().colwise() *= rowScale.array();
        return jacobian;
    };
    std::function<SparseMatrix(const Vector&)> sparse;
    if (system.sparseJacobianFunction) {
        sparse = [&](const Vector& x) {
            SparseMatrix jacobian = system.sparseJacobianFunction(x);
            if (gas && constraintCount > 0) {
                // The nullspace depends only on the constraint columns. For a
                // redundant block its scale also needs the full physical diagonal.
                if (ConstraintReactionGauge(jacobian, dofs, constraintCount).nullity() > 0) {
                    const Matrix u = gas->columns(x);
                    const Vector correction = u.cwiseAbs2() * gas->signs(x);
                    SparseMatrix fullDiagonal = jacobian;
                    for (int i = 0; i < dofs; ++i)
                        if (correction(i) != 0.) fullDiagonal.coeffRef(i, i) += correction(i);
                    ConstraintReactionGauge(fullDiagonal, dofs, constraintCount).apply(jacobian);
                    hasRedundancy = true;
                }
            } else {
                fix(jacobian);
            }
            for (int col = 0; col < jacobian.outerSize(); ++col)
                for (SparseMatrix::InnerIterator it(jacobian, col); it; ++it)
                    it.valueRef() *= rowScale(it.row());
            jacobian.makeCompressed();
            return jacobian;
        };
    }
    LowRankFunction update;
    if (gas) {
        update = [&](const Vector& x) {
            Matrix u = gas->columns(x);
            Matrix v = u * gas->signs(x).asDiagonal();
            u.array().colwise() *= rowScale.array();
            return LowRankUpdate{std::move(u), std::move(v)};
        };
    }
    auto result = gas ? detail::solveWithLowRank(residual, dense, initialGuess, options, sparse, update)
                      : LevenbergMarquardtSolver::solve(residual, dense, initialGuess, options, sparse);
    if (result.exitFlag <= 0 || !hasRedundancy) return result;

    // A stalled Newton step in the reaction nullspace need not move the
    // coordinates. It cannot certify incompatible support targets as rounding.
    // Re-evaluate at the accepted geometry (the nullspace may have rotated).
    const auto kkt = system.sparseJacobianFunction
        ? system.sparseJacobianFunction(result.x)
        : SparseMatrix(system.jacobianFunction(result.x).sparseView());
    const ConstraintReactionGauge gauge(kkt, dofs, constraintCount);
    const Vector physical = system.residualFunction(result.x);
    result.residual = rowScale.cwiseProduct(physical);
    const Vector gaps = physical.segment(dofs, constraintCount);
    const auto scales = rowScale.segment(dofs, constraintCount);
    const double eps = std::numeric_limits<double>::epsilon();
    const double rounding = 128. * eps * std::max(1., result.x.head(dofs).lpNorm<Eigen::Infinity>());
    const double admissible = options.residualTolerance * std::sqrt(double(result.x.size()));
    const bool badGeometry = result.output.convergedAtPrecisionLimit
        && ((gaps.cwiseAbs().array() - rounding) * scales.array() > admissible).any();
    const bool incompatible = gauge.nullity() > 0
        && gauge.redundantPart(gaps).lpNorm<Eigen::Infinity>() >
           rounding + std::min(std::sqrt(eps), admissible / scales.minCoeff());
    if (!result.residual.allFinite() || badGeometry || incompatible) {
        result.exitFlag = 0;
        result.output.convergedAtPrecisionLimit = false;
        result.output.precisionLimitResidualRatio = 0.;
        return result;
    }

    // Select the minimum-norm increment. Preserve any explicit self-stress
    // carried by the initial state and leave slip variables exactly as solved.
    if (gauge.nullity() > 0) {
        Vector candidate = result.x;
        // Old form-finding caches may contain arbitrary, very large null
        // reactions from a singular solve. They are numerical starting values.
        Vector increment = result.x.segment(dofs, constraintCount);
        if (preserveInitialReactions)
            increment -= initialGuess.segment(dofs, constraintCount);
        candidate.segment(dofs, constraintCount) -= gauge.redundantPart(increment);
        Vector checked = residual(candidate);
        if (checked.allFinite() && residualRmsNorm(checked)
                <= std::max(options.residualTolerance, residualRmsNorm(result.residual))) {
            result.x = std::move(candidate);
            result.residual = std::move(checked);
        }
    }
    return result;
}

} // namespace gt::analysis
