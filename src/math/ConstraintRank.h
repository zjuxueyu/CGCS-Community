#pragma once

namespace gt::math {
// Relative cutoff on unit-length constraint rows (independent of equation units).
inline constexpr double kConstraintRelativeRankTolerance = 1.e-11;
}
