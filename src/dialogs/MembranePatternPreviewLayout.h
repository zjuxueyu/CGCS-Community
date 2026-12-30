#pragma once

#include <QPointF>
#include <QRectF>
#include <QTransform>
#include <vector>

namespace gt::model { struct MembraneCuttingPatternResult; }

namespace gt::ui {

struct MembranePatternPlacement {
    // Length-preserving view of the net sheet from the common membrane side.
    // The local cutting frame may have its normal pointing the other way.
    QTransform transform;
    QPointF labelCenter;
};

struct MembranePatternPreviewLayout {
    std::vector<MembranePatternPlacement> placements;
    QRectF bounds;
    double typicalSize = 0.;
};

MembranePatternPreviewLayout layoutMembranePatterns(const model::MembraneCuttingPatternResult& result);

} // namespace gt::ui
