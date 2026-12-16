#pragma once

#include "analysis/FormFindingTypes.h"
#include <casadi/casadi.hpp>

namespace gt::analysis {

// Implemented alongside the prescribed joint coordinates in CasadiEquilibriumSystemBuilder.cpp.
casadi::SX jointSpringEnergy(const SolverTables& tables, const casadi::SX& q,
                              const casadi::SX& modifiedNodeC);

} // namespace gt::analysis
