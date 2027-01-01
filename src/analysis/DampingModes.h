#pragma once

#include "analysis/ModalAnalysisService.h"

namespace gt::analysis {
struct CasadiEquilibriumSystem;

namespace detail {
// For damping calibration only. Reuse operators from this initial state
// when they match the ordinary (elastic, no motor overrides) modal problem.
ModalAnalysisResult dampingModes(const SolverTables& tables, const math::Vector& state,
                                 const ModalAnalysisOptions& options,
                                 const CasadiEquilibriumSystem* system,
                                 const math::SparseMatrix* initialMass);
} // namespace detail
} // namespace gt::analysis
