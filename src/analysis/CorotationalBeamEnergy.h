#pragma once

#include <casadi/casadi.hpp>

#include <cmath>

#include "analysis/FormFindingTypes.h"
#include "analysis/BeamBending.h"

// 共旋直梁的应变能，平衡方程（全局表达式与逐单元 AD）和灵敏度分析共用这一份公式。

namespace gt::analysis {

// Scalar 为 double（全局表达式）或 casadi::SX（逐单元 AD / 灵敏度的符号参数）。
// axial = EA/轴向原长，torsion = GJ/L，bendingY/Z = EI/L；include* 为 false 的项不进能量。
template <typename Scalar>
struct CorotationalBeamStiffness {
    Scalar axialRestLength{};
    Scalar axial{};
    Scalar torsion{};
    Scalar bendingY{};
    Scalar bendingZ{};
    Scalar factorY{1.0};
    Scalar factorZ{1.0};
    bool includeTorsion = true;
    bool includeBendingY = true;
    bool includeBendingZ = true;
};

// 全局表达式用的数值刚度：零刚度项直接省略。
inline CorotationalBeamStiffness<double> corotationalBeamStiffness(const BeamElementRecord& beam) {
    const double L0 = beam.referenceLength;
    CorotationalBeamStiffness<double> stiffness;
    stiffness.axialRestLength = L0 * (1.0 + beam.thermalStrain);
    stiffness.axial = beam.axialRigidity / stiffness.axialRestLength;
    stiffness.torsion = beam.torsionalRigidity / L0;
    stiffness.bendingY = beam.elasticModulus * beam.inertiaY / L0;
    stiffness.bendingZ = beam.elasticModulus * beam.inertiaZ / L0;
    stiffness.factorY = beamBendingFactor(stiffness.bendingY, L0, beam.shearComplianceZ);
    stiffness.factorZ = beamBendingFactor(stiffness.bendingZ, L0, beam.shearComplianceY);
    stiffness.includeTorsion = beam.torsionalRigidity > 0.0;
    stiffness.includeBendingY = beam.elasticModulus > 0.0 && beam.inertiaY > 0.0;
    stiffness.includeBendingZ = beam.elasticModulus > 0.0 && beam.inertiaZ > 0.0;
    return stiffness;
}

// 梁参考三轴，列为 ex/ey/ez：ex 沿参考弦，ey 取 referenceAxisY 在法平面内的投影。
inline gt::math::Matrix3 beamReferenceTriad(const BeamElementRecord& beam) {
    using gt::math::Vector3;
    const Vector3 axis = beam.referenceEnd - beam.referenceStart;
    Vector3 ex = Vector3(1.0, 0.0, 0.0);
    if (axis.squaredNorm() > 1.0e-12) {
        ex = axis.normalized();
    }
    Vector3 ey = beam.referenceAxisY;
    if (ey.squaredNorm() <= 1.0e-12) {
        ey = std::abs(ex.dot(Vector3(0.0, 0.0, 1.0))) > 0.98
                 ? Vector3(0.0, 1.0, 0.0)
                 : Vector3(0.0, 0.0, 1.0);
    }
    ey = ey - ex * ex.dot(ey);
    if (ey.squaredNorm() <= 1.0e-12) {
        ey = Vector3(0.0, 1.0, 0.0) - ex * ex.dot(Vector3(0.0, 1.0, 0.0));
    }
    if (ey.squaredNorm() <= 1.0e-12) {
        ey = Vector3(0.0, 0.0, 1.0) - ex * ex.dot(Vector3(0.0, 0.0, 1.0));
    }
    ey.normalize();
    Vector3 ez = ex.cross(ey);
    if (ez.squaredNorm() <= 1.0e-12) {
        ez = beam.referenceAxisZ;
    }
    if (ez.squaredNorm() <= 1.0e-12) {
        ez = Vector3(0.0, 0.0, 1.0);
    }
    ez.normalize();
    ey = ez.cross(ex).normalized();
    gt::math::Matrix3 triad;
    triad.col(0) = ex;
    triad.col(1) = ey;
    triad.col(2) = ez;
    return triad;
}

inline casadi::SX beamReferenceTriadSx(const BeamElementRecord& beam) {
    const gt::math::Matrix3 triad = beamReferenceTriad(beam);
    casadi::SX frame = casadi::SX::zeros(3, 3);
    for (int col = 0; col < 3; ++col) {
        for (int row = 0; row < 3; ++row) {
            frame(row, col) = triad(row, col);
        }
    }
    return frame;
}

namespace corotational_beam_detail {

inline casadi::SX dot3(const casadi::SX& a, const casadi::SX& b) {
    return a(0) * b(0) + a(1) * b(1) + a(2) * b(2);
}

inline casadi::SX cross3(const casadi::SX& a, const casadi::SX& b) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    value(0) = a(1) * b(2) - a(2) * b(1);
    value(1) = a(2) * b(0) - a(0) * b(2);
    value(2) = a(0) * b(1) - a(1) * b(0);
    return value;
}

inline casadi::SX norm3(const casadi::SX& value) {
    using std::sqrt;
    return sqrt(dot3(value, value));
}

inline casadi::SX normalize3(const casadi::SX& value) {
    using std::sqrt;
    return value / sqrt(dot3(value, value) + 1.0e-16);
}

inline casadi::SX column3(const casadi::SX& matrix, int col) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    value(0) = matrix(0, col);
    value(1) = matrix(1, col);
    value(2) = matrix(2, col);
    return value;
}

inline casadi::SX matrixFromColumns3(const casadi::SX& c0, const casadi::SX& c1, const casadi::SX& c2) {
    casadi::SX matrix = casadi::SX::zeros(3, 3);
    for (int row = 0; row < 3; ++row) {
        matrix(row, 0) = c0(row);
        matrix(row, 1) = c1(row);
        matrix(row, 2) = c2(row);
    }
    return matrix;
}

inline casadi::SX rotationVectorFromMatrixLogMap(const casadi::SX& rotation) {
    using std::atan2;
    casadi::SX skewVee = casadi::SX::zeros(3, 1);
    skewVee(0) = rotation(2, 1) - rotation(1, 2);
    skewVee(1) = rotation(0, 2) - rotation(2, 0);
    skewVee(2) = rotation(1, 0) - rotation(0, 1);

    const casadi::SX sinAngle = 0.5 * norm3(skewVee);
    const casadi::SX cosAngle =
        0.5 * (rotation(0, 0) + rotation(1, 1) + rotation(2, 2) - 1.0);
    const casadi::SX angle = atan2(sinAngle, cosAngle);
    const casadi::SX logScale = angle / (2.0 * sinAngle);
    const casadi::SX exactOmega = logScale * skewVee;
    const casadi::SX smallAngleOmega = 0.5 * skewVee;
    return casadi::SX::if_else(sinAngle > 1.0e-8, exactOmega, smallAngleOmega);
}

} // namespace corotational_beam_detail

// p1/p2：两端节点当前坐标（3×1）；startRotationIncrement/endRotationIncrement：两端节点
// 三轴相对参考构形的转动（3×3）；referenceFrame：参考三轴（3×3，列为 ex/ey/ez）。
template <typename Scalar>
casadi::SX corotationalBeamEnergy(const casadi::SX& p1,
                                  const casadi::SX& p2,
                                  const casadi::SX& startRotationIncrement,
                                  const casadi::SX& endRotationIncrement,
                                  const casadi::SX& referenceFrame,
                                  const CorotationalBeamStiffness<Scalar>& stiffness) {
    using namespace corotational_beam_detail;
    const casadi::SX chord = p2 - p1;
    const casadi::SX currentLength = norm3(chord);
    const casadi::SX ex = normalize3(chord);
    const casadi::SX startRotation = casadi::SX::mtimes(startRotationIncrement, referenceFrame);
    const casadi::SX endRotation = casadi::SX::mtimes(endRotationIncrement, referenceFrame);

    casadi::SX ey = column3(startRotation, 1) + column3(endRotation, 1);
    ey = ey - dot3(ey, ex) * ex;
    ey = normalize3(ey);
    casadi::SX ez = normalize3(cross3(ex, ey));
    ey = normalize3(cross3(ez, ex));
    const casadi::SX corotationalFrame = matrixFromColumns3(ex, ey, ez);

    const casadi::SX startOmega =
        rotationVectorFromMatrixLogMap(casadi::SX::mtimes(corotationalFrame.T(), startRotation));
    const casadi::SX endOmega =
        rotationVectorFromMatrixLogMap(casadi::SX::mtimes(corotationalFrame.T(), endRotation));

    const casadi::SX axialDelta = currentLength - stiffness.axialRestLength;
    casadi::SX energy = 0.5 * stiffness.axial * axialDelta * axialDelta;

    if (stiffness.includeTorsion) {
        const casadi::SX twistDelta = endOmega(0) - startOmega(0);
        energy = energy + 0.5 * stiffness.torsion * twistDelta * twistDelta;
    }
    const auto bendingEnergy = [&](int axis, const Scalar& bending, const Scalar& factor) {
        const casadi::SX difference = startOmega(axis) - endOmega(axis);
        const casadi::SX sum = startOmega(axis) + endOmega(axis);
        return 0.5 * bending * (difference * difference + 3.0 * factor * sum * sum);
    };
    if (stiffness.includeBendingY) energy += bendingEnergy(1, stiffness.bendingY, stiffness.factorY);
    if (stiffness.includeBendingZ) energy += bendingEnergy(2, stiffness.bendingZ, stiffness.factorZ);
    return energy;
}

} // namespace gt::analysis
