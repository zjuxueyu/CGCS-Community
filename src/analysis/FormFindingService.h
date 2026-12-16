#pragma once

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/LevenbergMarquardtSolver.h"
#include "model/GuiModel.h"

namespace gt::analysis {

class FormFindingService {
public:
    static double adaptiveResidualToleranceForTables(const SolverTables& tables);
    static FormFindingOptions withAdaptiveResidualTolerance(const FormFindingOptions& options,
                                                            const SolverTables& tables);

    static FormFindingResult run(const gt::model::GuiModel& guiModel,
                                 const FormFindingOptions& options = FormFindingOptions());
};

} // namespace gt::analysis
