#pragma once

#include <array>
#include <cmath>

namespace gt::analysis {

// Reference/current metrics use the two triangle edges as parameter coordinates.
// Always transform to an orthonormal reference material basis before applying D.
// Scalar may be double or a CasADi symbolic scalar; validation belongs to callers.
template <class Scalar>
std::array<Scalar, 3> membraneMaterialStrain(const std::array<Scalar, 3>& g,
                                            const std::array<Scalar, 3>& G,
                                            const Scalar& angle) {
    using std::cos;
    using std::sin;
    using std::sqrt;
    const Scalar det = G[0] * G[2] - G[1] * G[1];
    const Scalar l22 = sqrt(det / G[0]);
    const Scalar u1 = 1.0 / sqrt(G[0]);
    const Scalar v1 = -G[1] / (G[0] * l22);
    const Scalar v2 = 1.0 / l22;
    const Scalar c = cos(angle), s = sin(angle);
    const Scalar a1 = c * u1 + s * v1, a2 = s * v2;
    const Scalar b1 = -s * u1 + c * v1, b2 = c * v2;
    const Scalar C11 = a1 * (g[0] * a1 + g[1] * a2) + a2 * (g[1] * a1 + g[2] * a2);
    const Scalar C22 = b1 * (g[0] * b1 + g[1] * b2) + b2 * (g[1] * b1 + g[2] * b2);
    const Scalar C12 = a1 * (g[0] * b1 + g[1] * b2) + a2 * (g[1] * b1 + g[2] * b2);
    return {0.5 * (C11 - 1.0), 0.5 * (C22 - 1.0), C12}; // E11, E22, 2 E12
}

template <class Scalar>
std::array<Scalar, 3> membraneMaterialStress(const std::array<Scalar, 3>& strain,
                                            const Scalar& E1h, const Scalar& E2h,
                                            const Scalar& G12h, const Scalar& nu12) {
    const Scalar denom = 1.0 - nu12 * nu12 * E2h / E1h;
    const Scalar D11 = E1h / denom, D22 = E2h / denom, D12 = nu12 * E2h / denom;
    return {D11 * strain[0] + D12 * strain[1],
            D12 * strain[0] + D22 * strain[1], G12h * strain[2]};
}

template <class Scalar>
Scalar membraneMaterialEnergy(const std::array<Scalar, 3>& g,
                               const std::array<Scalar, 3>& G,
                               const Scalar& E1h, const Scalar& E2h,
                               const Scalar& G12h, const Scalar& nu12,
                               const Scalar& angle) {
    using std::sqrt;
    const auto strain = membraneMaterialStrain(g, G, angle);
    const auto stress = membraneMaterialStress(strain, E1h, E2h, G12h, nu12);
    const Scalar area = 0.5 * sqrt(G[0] * G[2] - G[1] * G[1]);
    return 0.5 * area * (strain[0] * stress[0] + strain[1] * stress[1] + strain[2] * stress[2]);
}

} // namespace gt::analysis
