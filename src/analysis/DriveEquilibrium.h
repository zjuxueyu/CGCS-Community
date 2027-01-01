#pragma once

#include "analysis/DynamicAnalysisService.h"

namespace gt::analysis {
class SealedGas;

// Each time sample is a load parameter. Accept history only after static equilibrium.
DynamicAnalysisResult analyzeDriveEquilibrium(const SolverTables &tables,
                                             const gt::math::Vector &equilibriumState,
                                             const DynamicAnalysisOptions &options,
                                             FrameCoordinates* frameCoordinates = nullptr);

namespace detail {
// Implemented alongside the ordinary static solve to share scaling, guide
// continuation and contact multiplier updates without rebuilding the model.
LevenbergMarquardtResult solveDriveStep(CasadiEquilibriumSystem &system, SolverTables &tables,
                                       const FormFindingOptions &options, const math::Vector &guess,
                                       const SealedGas* gas = nullptr);
}

} // namespace gt::analysis
