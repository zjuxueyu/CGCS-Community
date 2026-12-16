#pragma once

#include <functional>

#include "analysis/FormFindingTypes.h"

namespace gt::analysis {

class LevenbergMarquardtSolver {
public:
    static LevenbergMarquardtResult solve(
        const std::function<gt::math::Vector(const gt::math::Vector&)>& residualFunction,
        const std::function<gt::math::Matrix(const gt::math::Vector&)>& jacobianFunction,
        const gt::math::Vector& initialGuess,
        const FormFindingOptions& options = FormFindingOptions(),
        const std::function<gt::math::SparseMatrix(const gt::math::Vector&)>& sparseJacobianFunction = {});
};

} // namespace gt::analysis
