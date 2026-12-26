#pragma once

#include <QColor>
#include <QString>

namespace gt::rendering {

// Visualization only. An unset channel inherits the style for its object type.
struct AssetAppearance {
    QString material;
    QColor color;
    double diameter = 0.;   // m, 0 = automatic
    double metalness = -1.;
    double roughness = -1.;
    bool operator==(const AssetAppearance&) const = default;
};

} // namespace gt::rendering
