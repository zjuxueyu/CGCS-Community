#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <type_traits>

namespace gt::analysis {

// A -> tangent -> circular arc about C -> tangent -> B, in local (u,v) coordinates.
// side = +1 wraps on the left of oriented AB, -1 on the right. The sign is
// fixed throughout the motion. Changing it at y=0 would switch the cable path.
// The AD and numeric paths use the same signed turn and tangent correction.
template<class T>
T pulleyCableLength(const std::array<T, 3>& a, const std::array<T, 3>& c,
                    const std::array<T, 3>& b, double radius, int side = 1) {
    using std::asin;
    using std::atan2;
    using std::sqrt;
    if (!(radius > 0.) || !std::isfinite(radius) || (side != 1 && side != -1))
        throw std::invalid_argument("Pulley cable requires radius > 0 and side +1 or -1.");

    const T ux = c[0] - a[0], uy = c[1] - a[1];
    const T vx = b[0] - c[0], vy = b[1] - c[1];
    const T da2 = ux*ux + uy*uy, db2 = vx*vx + vy*vy;
    const double r2 = radius * radius;
    const T turn = side * (uy*vx - ux*vy);
    const T dot = ux*vx + uy*vy;
    if constexpr (std::is_floating_point_v<T>) {
        if (!std::isfinite(da2) || !std::isfinite(db2) || !(da2 > r2 && db2 > r2))
            throw std::invalid_argument("Both cable anchors must lie outside the pulley.");
        const double tol = 1.e-8 * std::max(1., static_cast<double>(sqrt(da2 + db2)));
        if (!(std::abs(a[2]-c[2]) <= tol && std::abs(b[2]-c[2]) <= tol))
            throw std::invalid_argument("Pulley cable A, C and B must lie in the selected plane.");
        if (dot < 0. && turn == 0.)
            throw std::invalid_argument("Degenerate pulley route: coincident anchors or reversed tangents.");
    }

    const T wrap = atan2(turn, dot) + asin(radius / sqrt(da2)) + asin(radius / sqrt(db2));
    if constexpr (std::is_floating_point_v<T>) {
        if (!(wrap > 0.))
            throw std::invalid_argument("Cable lost contact with the pulley. Check side and motion range.");
    }
    return sqrt(da2 - r2) + sqrt(db2 - r2) + radius * wrap;
}

} // namespace gt::analysis
