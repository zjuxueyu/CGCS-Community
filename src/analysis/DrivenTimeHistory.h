#pragma once
#include "analysis/DrivenSimulationTypes.h"

namespace gt::analysis {
DrivenSimulationResult runDrivenTimeHistory(DrivenSimulationResult result,
    const DrivenSimulationOptions& options, const FormFindingResult& initial,
    const std::vector<std::vector<double>>& targets,
    const std::vector<std::vector<double>>& deltas,
    const std::vector<gt::math::Vector3>& supportDirections, std::shared_ptr<SlidingCableLaw> sliding = {});
}
