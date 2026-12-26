#pragma once

#include <QJsonValue>
#include <array>
#include <stdexcept>

namespace gt::analysis {

// Ordered world axes (u,v) determine which side of a path is "left".
// w is used only to check that the sites share the same plane.
inline std::array<int,3> mechanismAxes(const QJsonValue& plane) {
    if (plane.isUndefined()) return {0,1,2};
    const QString s = plane.toString().trimmed().toUpper();
    if (s.size()==2) {
        const QString axes = QStringLiteral("XYZ");
        const int u = int(axes.indexOf(s[0])), v = int(axes.indexOf(s[1]));
        if (u>=0 && v>=0 && u!=v) return {u,v,3-u-v};
    }
    throw std::invalid_argument("Expected plane XY, XZ, YX, YZ, ZX or ZY.");
}

template<class T>
inline std::array<T,3> mechanismCoordinates(const std::array<T,3>& xyz, const std::array<int,3>& axes) {
    return {xyz[axes[0]],xyz[axes[1]],xyz[axes[2]]};
}

} // namespace gt::analysis
