#pragma once

#include <array>

#include "math/LinearAlgebra.h"
#include "model/GuiModel.h"

namespace gt::analysis {

constexpr int kMembraneTableBaseColumns = 11;
constexpr int kMembraneTableMaterialModelColumn = 11;
constexpr int kMembraneTableE1hColumn = 12;
constexpr int kMembraneTableE2hColumn = 13;
constexpr int kMembraneTableG12hColumn = 14;
constexpr int kMembraneTableNu12Column = 15;
constexpr int kMembraneTableMaterialAngleColumn = 16;
constexpr int kMembraneTableColumnCount = 17;

struct MembraneOrthotropicParameters {
    bool orthotropic = false;
    double E1 = 0.0;
    double E2 = 0.0;
    double G12 = 0.0;
    double nu12 = 0.3;
    double thickness = 0.0;
    double angle = 0.0;
};

struct MembraneStressResult {
    // Second Piola-Kirchhoff resultants (force/reference length) in the reference
    // orthonormal material axes; these are not current Cauchy stress resultants.
    double N1 = 0.0;
    double N2 = 0.0;
    double N12 = 0.0;
    double scalarForce = 0.0;
};

MembraneOrthotropicParameters membraneParametersFromElement(const gt::model::Element& element);

bool computeIsotropicMembraneStress(const std::array<double, 3>& currentMetric,
                                    const std::array<double, 3>& referenceMetric,
                                    double surfaceStiffness, double poissonRatio,
                                    MembraneStressResult* resultOut);

bool computeOrthotropicMembraneStress(const std::array<double, 3>& currentMetric,
                                      const std::array<double, 3>& referenceMetric,
                                      double E1h,
                                      double E2h,
                                      double G12h,
                                      double nu12,
                                      double materialAngle,
                                      MembraneStressResult* resultOut);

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
                                                       std::array<double, 3>* referenceMetricOut);

// Unlike the PK2 target above, this matches the current equal-biaxial tension of
// Type 0 (U = tension * current area), preserving nodal forces on conversion.
bool computeOrthotropicReferenceMetricFromIsotropicTension(const gt::math::Vector3& p1,
                                                           const gt::math::Vector3& p2,
                                                           const gt::math::Vector3& p3,
                                                           double tension,
                                                           double E1, double E2, double G12,
                                                           double nu12, double thickness,
                                                           double materialAngle,
                                                           std::array<double, 3>* referenceMetricOut);

} // namespace gt::analysis
