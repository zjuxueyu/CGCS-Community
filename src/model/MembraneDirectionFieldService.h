#pragma once

#include <unordered_map>
#include <vector>

#include <QString>

#include "math/LinearAlgebra.h"

namespace gt::model {

class GuiModel;

struct MembraneDirectionOptions {
    enum class Mode {
        GlobalDirection,
        BoundaryTangent,
        BoundaryNormal
    };

    Mode mode = Mode::GlobalDirection;
    std::vector<int> elementIds;
    gt::math::Vector3 direction = gt::math::Vector3(1.0, 0.0, 0.0);
    std::vector<int> boundarySubnodeIds;
    std::vector<int> boundaryElementIds;
    int smoothingIterations = 30;
};

struct MembraneDirectionResult {
    bool success = false;
    QString message;
    std::unordered_map<int, double> materialAngles;
    int assignedCount = 0;
    int lowProjectionCount = 0;
    double maxNeighborAngleJump = 0.0;
};

class MembraneDirectionFieldService {
public:
    static MembraneDirectionResult assign(const GuiModel& guiModel,
                                          const MembraneDirectionOptions& options);
};

} // namespace gt::model
