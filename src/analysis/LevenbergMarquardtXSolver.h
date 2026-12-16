#pragma once

#include <functional>

#include "analysis/FormFindingTypes.h"

namespace gt::analysis {

LevenbergMarquardtResult solveLmX(
    const std::function<gt::math::Vector(const gt::math::Vector&)>& residualFunction,
    const std::function<gt::math::Matrix(const gt::math::Vector&)>& jacobianFunction,
    const std::function<gt::math::SparseMatrix(const gt::math::Vector&)>& sparseJacobianFunction,
    const gt::math::Vector& initialGuess,
    const FormFindingOptions& options);

} // namespace gt::analysis
