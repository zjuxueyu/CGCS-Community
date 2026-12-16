#pragma once

#include "analysis/FormFindingTypes.h"
#include "model/GuiModel.h"

namespace gt::model {

class FormFindingResultApplier {
public:
    static bool apply(GuiModel& guiModel,
                      const gt::analysis::FormFindingResult& result,
                      QString* errorMessage = nullptr);
};

} // namespace gt::model
