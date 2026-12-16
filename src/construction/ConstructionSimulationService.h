#pragma once

#include <QJsonObject>
#include <QSet>
#include "construction/ConstructionSimulationTypes.h"

namespace gt::construction {

class ConstructionSimulationService {
public:
    // A rigid body exists in construction while any installed member touches
    // one of its anchors. Single nodes retain their existing behavior.
    static QSet<int> connectedRigidNodeIds(const gt::model::GuiModel& baseline,
                                          const QSet<QString>& inactive);
    // Keep future members available for picking, but show only the loads and
    // constraints of the current installed structure.
    static gt::model::GuiModel schematic(const gt::model::GuiModel& baseline,
                                         const QSet<QString>& inactive);
    // Installation/removal and standalone load changes take one equilibrium
    // step. Only length changes or support drives use construction substeps.
    static int stageSubstepCount(const QJsonObject& stage);
    // Progress returns true to cancel. Only successfully equilibrated frames
    // are published; a failed/cancelled step never becomes the next baseline.
    static ConstructionRunResult run(
        const gt::model::GuiModel& baseline,
        const QJsonObject& settings,
        const ConstructionProgressCallback& progress = {},
        const ConstructionFrameCallback& onFrame = {});

    static gt::model::GuiModel preview(const ConstructionFrame& frame);
};

} // namespace gt::construction
