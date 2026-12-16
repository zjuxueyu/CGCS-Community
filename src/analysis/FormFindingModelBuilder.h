#pragma once

#include "analysis/FormFindingTypes.h"
#include "model/GuiModel.h"

namespace gt::analysis {

class FormFindingModelBuilder {
public:
    static SolverTables build(const gt::model::GuiModel& guiModel,
                              const FormFindingOptions& options = FormFindingOptions());
};

} // namespace gt::analysis
