#pragma once

#include "analysis/CasadiEquilibriumSystemBuilder.h"

namespace gt::analysis::detail {
// Insert exact joint position equations and reaction multipliers before any
// cable slip variables. The time-dependent right hand side is set per step.
void addIdealJointConstraints(CasadiEquilibriumSystem &system, const SolverTables &tables, int slipCount);
} // namespace gt::analysis::detail
