#include "analysis/MembraneConstitutive.h"
#include "analysis/MembraneMaterial.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr double kMetricEpsilon = 1.0e-12;

bool isFinitePositive(double value) {
    return value > 0.0 && std::isfinite(value);
}





bool validateOrthotropicStiffness(double E1h,
                                  double E2h,
                                  double G12h,
                                  double nu12,
                                  double* nu21Out,
                                  double* denomOut) {
    if (!isFinitePositive(E1h) || !isFinitePositive(E2h) || !isFinitePositive(G12h)) {
        return false;
    }
    const double nu21 = nu12 * E2h / E1h;
    const double denom = 1.0 - nu12 * nu21;
    if (!(denom > kMetricEpsilon) || !std::isfinite(denom)) {
        return false;
    }
    if (nu21Out != nullptr) {
        *nu21Out = nu21;
    }
    if (denomOut != nullptr) {
        *denomOut = denom;
    }
    return true;
}

bool sym2PositiveDefinite(double a11, double a12, double a22) {
    const double det = a11 * a22 - a12 * a12;
    return a11 > kMetricEpsilon
           && a22 > kMetricEpsilon
           && det > kMetricEpsilon
           && std::isfinite(a11)
           && std::isfinite(a12)
           && std::isfinite(a22);
}

} // namespace

namespace gt::analysis {

MembraneOrthotropicParameters membraneParametersFromElement(const gt::model::Element& element) {
    MembraneOrthotropicParameters params;
    params.orthotropic = gt::model::isOrthotropicMembraneElement(element);
    params.E1 = params.orthotropic ? element.membraneE1 : element.elasticModulus;
    params.E2 = params.orthotropic ? element.membraneE2 : element.elasticModulus;
    params.G12 = params.orthotropic
                     ? element.membraneG12
                     : (element.elasticModulus > 0.0
                            ? element.elasticModulus / (2.0 * (1.0 + std::clamp(element.poissonRatio, -0.49, 0.49)))
                            : 0.0);
    params.nu12 = params.orthotropic ? element.membraneNu12 : element.poissonRatio;
    params.thickness = element.thickness;
    params.angle = params.orthotropic ? element.membraneMaterialAngle : 0.0;
    return params;
}

bool computeIsotropicMembraneStress(const std::array<double, 3>& currentMetric,
                                    const std::array<double, 3>& referenceMetric,
                                    double surfaceStiffness, double poissonRatio,
                                    MembraneStressResult* resultOut) {
    const double nu = std::clamp(poissonRatio, -0.49, 0.49);
    if (!computeOrthotropicMembraneStress(currentMetric, referenceMetric,
                                          surfaceStiffness, surfaceStiffness,
                                          surfaceStiffness / (2.0 * (1.0 + nu)), nu, 0.0, resultOut)) {
        return false;
    }
    // Preserve the historical scalar mean used by result frames/force estimates.
    // Directional contours must use N1/N2/N12, never this scalar summary.
    resultOut->scalarForce = 0.5 * (resultOut->N1 + resultOut->N2);
    return true;
}

bool computeOrthotropicMembraneStress(const std::array<double, 3>& currentMetric,
                                      const std::array<double, 3>& referenceMetric,
                                      double E1h,
                                      double E2h,
                                      double G12h,
                                      double nu12,
                                      double materialAngle,
                                      MembraneStressResult* resultOut) {
    if (resultOut == nullptr || !std::isfinite(materialAngle)
        || !sym2PositiveDefinite(referenceMetric[0], referenceMetric[1], referenceMetric[2])
        || !validateOrthotropicStiffness(E1h, E2h, G12h, nu12, nullptr, nullptr)) {
        return false;
    }
    const auto strain = membraneMaterialStrain(currentMetric, referenceMetric, materialAngle);
    const auto stress = membraneMaterialStress(strain, E1h, E2h, G12h, nu12);
    resultOut->N1 = stress[0];
    resultOut->N2 = stress[1];
    resultOut->N12 = stress[2];
    resultOut->scalarForce = std::max(std::abs(stress[0]), std::abs(stress[1]));
    return std::isfinite(resultOut->N1) && std::isfinite(resultOut->N2)
           && std::isfinite(resultOut->N12) && std::isfinite(resultOut->scalarForce);
}

bool computeOrthotropicReferenceMetricFromTargetStress(const gt::math::Vector3& p1,
                                                       const gt::math::Vector3& p2,
                                                       const gt::math::Vector3& p3,
                                                       double targetN1,
                                                       double targetN2,
                                                       double targetN12,
                                                       double E1,
                                                       double E2,
                                                       double G12,
                                                       double nu12,
                                                       double thickness,
                                                       double materialAngle,
                                                       std::array<double, 3>* referenceMetricOut) {
    if (referenceMetricOut == nullptr || !isFinitePositive(thickness)) {
        return false;
    }
    const double E1h = E1 * thickness;
    const double E2h = E2 * thickness;
    const double G12h = G12 * thickness;
    double denom = 0.0;
    if (!validateOrthotropicStiffness(E1h, E2h, G12h, nu12, nullptr, &denom)) {
        return false;
    }

    const double D11 = E1h / denom;
    const double D22 = E2h / denom;
    const double D12 = nu12 * E2h / denom;
    const double detD = D11 * D22 - D12 * D12;
    if (!(detD > kMetricEpsilon)) {
        return false;
    }
    const double e1 = (D22 * targetN1 - D12 * targetN2) / detD;
    const double e2 = (-D12 * targetN1 + D11 * targetN2) / detD;
    const double gamma12 = targetN12 / G12h;

    const double c11 = 1.0 + 2.0 * e1;
    const double c12 = gamma12;
    const double c22 = 1.0 + 2.0 * e2;
    if (!sym2PositiveDefinite(c11, c12, c22)) {
        return false;
    }

    const Eigen::Matrix2d C = (Eigen::Matrix2d() << c11, c12, c12, c22).finished();
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(C);
    if (eig.info() != Eigen::Success || eig.eigenvalues()(0) <= kMetricEpsilon) {
        return false;
    }
    const Eigen::Matrix2d sqrtC =
        eig.eigenvectors()
        * (Eigen::Vector2d(std::sqrt(eig.eigenvalues()(0)),
                           std::sqrt(eig.eigenvalues()(1))).asDiagonal())
        * eig.eigenvectors().transpose();
    const Eigen::Matrix2d invSqrtC =
        eig.eigenvectors()
        * (Eigen::Vector2d(1.0 / std::sqrt(eig.eigenvalues()(0)),
                           1.0 / std::sqrt(eig.eigenvalues()(1))).asDiagonal())
        * eig.eigenvectors().transpose();

    const gt::math::Vector3 d1 = p2 - p1;
    const gt::math::Vector3 d2 = p3 - p1;
    const gt::math::Vector3 normalRaw = d1.cross(d2);
    if (!(normalRaw.squaredNorm() > kMetricEpsilon)) {
        return false;
    }
    const gt::math::Vector3 normal = normalRaw.normalized();
    const double g11 = d1.dot(d1);
    const double g12 = d1.dot(d2);
    const double g22 = d2.dot(d2);
    const double detCurrent = g11 * g22 - g12 * g12;
    if (!(g11 > kMetricEpsilon) || !(detCurrent > kMetricEpsilon)) {
        return false;
    }

    const Eigen::Vector2d edge1Direction(std::cos(materialAngle), -std::sin(materialAngle));
    const double directionalStretch = edge1Direction.transpose() * C * edge1Direction;
    if (!(directionalStretch > kMetricEpsilon) || !std::isfinite(directionalStretch)) {
        return false;
    }
    Eigen::Matrix2d Xref;
    Xref.col(0) = std::sqrt(g11 / directionalStretch) * edge1Direction;

    const Eigen::Vector2d z1 = sqrtC * Xref.col(0);
    const double z1NormSquared = z1.squaredNorm();
    if (!(z1NormSquared > kMetricEpsilon)) {
        return false;
    }
    const double z1Norm = std::sqrt(z1NormSquared);
    const Eigen::Vector2d zPerp(-z1(1) / z1Norm, z1(0) / z1Norm);
    const double transverse = std::sqrt(detCurrent / g11);
    Eigen::Vector2d bestX2 = Eigen::Vector2d::Zero();
    bool haveBest = false;
    for (double sign : {1.0, -1.0}) {
        const Eigen::Vector2d z2 = (g12 / g11) * z1 + sign * transverse * zPerp;
        const Eigen::Vector2d candidateX2 = invSqrtC * z2;
        Eigen::Matrix2d candidateX = Xref;
        candidateX.col(1) = candidateX2;
        if (candidateX.determinant() > kMetricEpsilon) {
            bestX2 = candidateX2;
            haveBest = true;
            break;
        }
        if (!haveBest) {
            bestX2 = candidateX2;
            haveBest = true;
        }
    }
    if (!haveBest) {
        return false;
    }
    Xref.col(1) = bestX2;
    const Eigen::Matrix2d Gref = Xref.transpose() * Xref;
    if (!sym2PositiveDefinite(Gref(0, 0), Gref(0, 1), Gref(1, 1))) {
        return false;
    }
    *referenceMetricOut = {Gref(0, 0), Gref(0, 1), Gref(1, 1)};
    return true;
}

bool computeOrthotropicReferenceMetricFromIsotropicTension(const gt::math::Vector3& p1,
                                                           const gt::math::Vector3& p2,
                                                           const gt::math::Vector3& p3,
                                                           double tension,
                                                           double E1, double E2, double G12,
                                                           double nu12, double thickness,
                                                           double materialAngle,
                                                           std::array<double, 3>* referenceMetricOut) {
    const double E1h = E1 * thickness, E2h = E2 * thickness, G12h = G12 * thickness;
    double denom = 0.0;
    if (referenceMetricOut == nullptr || !isFinitePositive(thickness)
        || !std::isfinite(tension) || !std::isfinite(materialAngle)
        || !validateOrthotropicStiffness(E1h, E2h, G12h, nu12, nullptr, &denom)) {
        return false;
    }
    const double D11 = E1h / denom, D22 = E2h / denom, D12 = nu12 * E2h / denom;
    // Equal spatial tension has coaxial material stretch/stress. Solve for the
    // two positive principal stretches, not for S1=S2=tension. With u=log(lambda),
    // n1=exp(u1-u2)*S1 and n2=exp(u2-u1)*S2 (n=F*S*F^T/Js).
    auto evaluate = [&](const Eigen::Vector2d& u, Eigen::Vector2d* residual,
                        Eigen::Matrix2d* jacobian, Eigen::Vector2d* materialStress) {
        const double c1 = std::exp(2.0 * u(0)), c2 = std::exp(2.0 * u(1));
        const double e1 = 0.5 * std::expm1(2.0 * u(0)), e2 = 0.5 * std::expm1(2.0 * u(1));
        const double ratio = std::exp(u(0) - u(1));
        const double S1 = D11 * e1 + D12 * e2, S2 = D12 * e1 + D22 * e2;
        const double n1 = ratio * S1, n2 = S2 / ratio;
        *residual = Eigen::Vector2d(n1 - tension, n2 - tension);
        if (!residual->allFinite() || !std::isfinite(c1) || !std::isfinite(c2)
            || !(c1 > kMetricEpsilon) || !(c2 > kMetricEpsilon)) {
            return false;
        }
        if (materialStress) *materialStress = Eigen::Vector2d(S1, S2);
        if (jacobian) {
            (*jacobian) << n1 + ratio * D11 * c1, -n1 + ratio * D12 * c2,
                           -n2 + D12 * c1 / ratio, n2 + D22 * c2 / ratio;
            return jacobian->allFinite();
        }
        return true;
    };
    Eigen::Vector2d u = Eigen::Vector2d::Zero(), stress = Eigen::Vector2d::Zero();
    const double tolerance = 1.0e-10 * std::max(1.0, std::abs(tension));
    bool converged = false;
    for (int iteration = 0; iteration < 100; ++iteration) {
        Eigen::Vector2d residual;
        Eigen::Matrix2d jacobian;
        if (!evaluate(u, &residual, &jacobian, &stress)) return false;
        const double norm = residual.lpNorm<Eigen::Infinity>();
        if (norm <= tolerance) { converged = true; break; }
        const Eigen::FullPivLU<Eigen::Matrix2d> lu(jacobian);
        if (!lu.isInvertible()) return false;
        Eigen::Vector2d step = lu.solve(-residual);
        if (!step.allFinite()) return false;
        step /= std::max(1.0, step.lpNorm<Eigen::Infinity>());
        bool accepted = false;
        for (double alpha = 1.0; alpha >= 1.0e-8; alpha *= 0.5) {
            Eigen::Vector2d candidateResidual;
            const Eigen::Vector2d candidate = u + alpha * step;
            if (evaluate(candidate, &candidateResidual, nullptr, nullptr)
                && candidateResidual.lpNorm<Eigen::Infinity>() < norm) {
                u = candidate;
                accepted = true;
                break;
            }
        }
        if (!accepted) return false;
    }
    if (!converged) return false;
    std::array<double, 3> reference{};
    if (!computeOrthotropicReferenceMetricFromTargetStress(p1, p2, p3, stress(0), stress(1), 0.0,
            E1, E2, G12, nu12, thickness, materialAngle, &reference)) {
        return false;
    }
    // Check the reconstructed metric as well as the local stretch solve before
    // publishing it. C*S=Js*tension*I is equivalent to n=tension*I.
    const gt::math::Vector3 d1 = p2 - p1, d2 = p3 - p1;
    const std::array<double, 3> current{d1.dot(d1), d1.dot(d2), d2.dot(d2)};
    const auto strain = membraneMaterialStrain(current, reference, materialAngle);
    const auto S = membraneMaterialStress(strain, E1h, E2h, G12h, nu12);
    Eigen::Matrix2d C, tensor;
    C << 1.0 + 2.0 * strain[0], strain[2], strain[2], 1.0 + 2.0 * strain[1];
    tensor << S[0], S[2], S[2], S[1];
    const double Js = std::sqrt(C.determinant());
    const Eigen::Matrix2d error = C * tensor / Js - tension * Eigen::Matrix2d::Identity();
    if (!error.allFinite() || error.cwiseAbs().maxCoeff() > 1.0e-8 * std::max(1.0, std::abs(tension))) {
        return false;
    }
    *referenceMetricOut = reference;
    return true;
}

} // namespace gt::analysis
