#pragma once

#include "analysis/DynamicAnalysisTypes.h"

namespace gt::analysis {

// Each time sample is a load parameter. Accept history only after static equilibrium.
DynamicAnalysisResult analyzeDriveEquilibrium(const SolverTables &tables,
                                             const gt::math::Vector &equilibriumState,
                                             const DynamicAnalysisOptions &options);

namespace detail {
// Implemented alongside the ordinary static solve to share scaling, guide
// continuation and contact multiplier updates without rebuilding the model.
LevenbergMarquardtResult solveDriveStep(CasadiEquilibriumSystem &system, SolverTables &tables,
                                       const FormFindingOptions &options, const math::Vector &guess);
}

} // namespace gt::analysis
