#pragma once

#include "analysis/TopologyFindingTypes.h"
#include "math/LinearAlgebra.h"
#include "model/GuiModel.h"

#include <vector>

namespace gt::analysis {

class TopologyFindingService {
public:
    static TopologyFindingResult run(const gt::model::GuiModel& guiModel,
                                     gt::model::GuiModel* designModelOut = nullptr,
                                     const TopologyFindingOptions& options = TopologyFindingOptions());
};

// Direction (non-)uniformity (2 r + q) / m of the forces on one node (see
// TopologyFindingResult::finalDirectionUniformity): forceDirections are the 3d directions of
// the member forces (normalized here). NaN without directions or for other dimensions.
double topologyDirectionUniformity(const std::vector<gt::math::Vector>& forceDirections);

} // namespace gt::analysis
