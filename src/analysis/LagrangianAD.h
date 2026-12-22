#pragma once
#include <casadi/casadi.hpp>

namespace gt::analysis::lagrangian {
// For a time independent chart, d/dt T_v - T_q = M a + bias. Derivatives
// must be taken before evaluating a local rotation chart at its origin.
inline casadi::SX mass(const casadi::SX &T, const casadi::SX &v) {
    return casadi::SX::hessian(T, v);
}
inline casadi::SX bias(const casadi::SX &T, const casadi::SX &q, const casadi::SX &v) {
    using casadi::SX;
    return SX::jtimes(SX::gradient(T, v), q, v) - SX::gradient(T, q);
}
} // namespace gt::analysis::lagrangian
