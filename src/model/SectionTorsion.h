#pragma once
#include <algorithm>
#include <cmath>
#include <numbers>

namespace gt::model {
// Saint-Venant series for a solid rectangle. The first 100 odd terms give
// relative error below 1e-8 for the square, and improve for slender sections.
inline double solidRectangleTorsion(double width, double height) {
    if (!std::isfinite(width) || !std::isfinite(height) || width <= 0 || height <= 0) return 0;
    const double a = std::max(width, height), b = std::min(width, height);
    double sum = 0;
    for (int n = 1; n < 200; n += 2)
        sum += std::tanh(n * std::numbers::pi * a / (2 * b)) / std::pow(double(n), 5);
    return a * b * b * b / 3 * (1 - 192 * b * sum / (std::pow(std::numbers::pi, 5) * a));
}
// Closed rectangular tube: Bredt's median-line approximation. This is an
// engineering approximation for hollow sections, not polar second moment.
inline double rectangularSectionTorsion(double width, double height, double innerWidth = 0, double innerHeight = 0) {
    if (innerWidth <= 0 || innerHeight <= 0) return solidRectangleTorsion(width, height);
    const double ty = (height - innerHeight) / 2, tz = (width - innerWidth) / 2;
    if (ty <= 0 || tz <= 0) return 0;
    const double bm = (width + innerWidth) / 2, hm = (height + innerHeight) / 2;
    return 4 * bm * bm * hm * hm / (2 * bm / ty + 2 * hm / tz);
}
}
