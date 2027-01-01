#pragma once

#include "analysis/SealedGas.h"

namespace gt::analysis {

// Only for callers that use the accompanying gas factors in every sparse
// solve. Leave the original builder intact for all other consumers.
inline CasadiEquilibriumSystem buildSplitSystem(const SolverTables& tables,
                                                std::shared_ptr<SealedGas>& gas) {
    gas = SealedGas::prepare(tables);
    if (!gas) return CasadiEquilibriumSystemBuilder::build(tables);
    auto local = tables;
    SealedGas::strip(local);
    auto system = CasadiEquilibriumSystemBuilder::build(local);
    gas->attach(system);
    return system;
}

// Local to one fixed-model air-volume history. Never share graphs between
// tasks or reuse the system across a change to supports or member properties.
struct SealedGasDriveCache {
    std::shared_ptr<SealedGas> gas;
    CasadiEquilibriumSystem system;
};

FormFindingResult solveInflationStep(const model::GuiModel& model,
                                     const FormFindingOptions& options,
                                     SealedGasDriveCache& cache);

} // namespace gt::analysis
