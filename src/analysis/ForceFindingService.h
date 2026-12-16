#pragma once

#include "analysis/ForceFindingMatrixBuilder.h"
#include "analysis/ForceFindingNullspaceSolver.h"
#include "analysis/FormFindingModelBuilder.h"
#include "model/GuiModel.h"

namespace gt::analysis {

class ForceFindingService {
public:
    static ForceFindingResult runInternal(const SolverTables& tables,
                                          const gt::model::GuiModel* guiModel,
                                          const ForceFindingOptions& options);

    static ForceFindingResult run(const gt::model::GuiModel& guiModel,
                                  const FormFindingOptions& formFindingOptions = FormFindingOptions(),
                                  const ForceFindingOptions& options = ForceFindingOptions());

    static ForceFindingResult run(const SolverTables& tables,
                                  const ForceFindingOptions& options = ForceFindingOptions());
};

} // namespace gt::analysis
