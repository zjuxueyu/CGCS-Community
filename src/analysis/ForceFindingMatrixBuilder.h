#pragma once

#include "analysis/ForceFindingTypes.h"

namespace gt::model {
class GuiModel;
}

namespace gt::analysis {

class ForceFindingMatrixBuilder {
public:
    static ForceFindingMatrixData build(const SolverTables& tables,
                                        const gt::model::GuiModel* guiModel = nullptr,
                                        const ForceFindingOptions& options = ForceFindingOptions());
};

} // namespace gt::analysis
