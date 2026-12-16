#pragma once

#include "analysis/ForceFindingTypes.h"

namespace gt::analysis {

class ForceFindingNullspaceSolver {
public:
    static ForceFindingNullspaceResult solve(const gt::math::Matrix& equilibriumMatrixA,
                                             const gt::math::Matrix& constraintMatrixC,
                                             const ForceFindingOptions& options = ForceFindingOptions());
};

} // namespace gt::analysis
