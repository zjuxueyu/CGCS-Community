#include "model/AxialSpringPotential.h"
#include "analysis/ContactLaw.h"
#include "analysis/CableTrajectoryDerivative.h"
#include "analysis/MembraneConstitutive.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/CorotationalBeamEnergy.h"
#include "analysis/BeamLoadPotential.h"
#include "analysis/JointSpringEnergy.h"
#include "analysis/PulleyCableTables.h"

#include "analysis/MembraneMaterial.h"

#include <casadi/casadi.hpp>
#include "analysis/DrivenContact.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <cstdint>
#include <cstdlib>
#include <iterator>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {

using gt::analysis::BodyRecord;
using gt::analysis::CasadiEquilibriumSystem;
using gt::analysis::InflationLoadRecord;
using gt::analysis::SolverTables;
using gt::analysis::kMembraneTableColumnCount;
using gt::analysis::kMembraneTableE1hColumn;
using gt::analysis::kMembraneTableE2hColumn;
using gt::analysis::kMembraneTableG12hColumn;
using gt::analysis::kMembraneTableMaterialAngleColumn;
using gt::analysis::kMembraneTableMaterialModelColumn;
using gt::analysis::kMembraneTableNu12Column;
using gt::math::Matrix;
using gt::math::Vector;
using gt::math::Vector3;

template <typename T>
T casadiSqrt(const T& value) {
    using std::sqrt;
    return sqrt(value);
}

template <typename T>
T casadiSin(const T& value) {
    using std::sin;
    return sin(value);
}

template <typename T>
T casadiCos(const T& value) {
    using std::cos;
    return cos(value);
}

template <typename T>
T casadiLog(const T& value) {
    using std::log;
    return log(value);
}

template <typename T>
T casadiAtan2(const T& y, const T& x) {
    using std::atan2;
    return atan2(y, x);
}

casadi::SX concatVertical(std::initializer_list<casadi::SX> values) {
    return casadi::SX::vertcat(std::vector<casadi::SX>(values));
}

casadi::SX concatVertical(const std::vector<casadi::SX>& values) {
    return casadi::SX::vertcat(values);
}

int countBodies(const std::vector<BodyRecord>& bodyRecords, int solverType) {
    int count = 0;
    for (const auto& record : bodyRecords) {
        if (record.solverType == solverType && record.baseIndex >= 0) {
            ++count;
        }
    }
    return count;
}

const BodyRecord* beamNodeRecordForSolverNodeId(const SolverTables& tables, int solverNodeIdOneBased) {
    if (solverNodeIdOneBased <= 0) {
        return nullptr;
    }
    for (const BodyRecord& record : tables.bodyRecords) {
        if (!(record.solverType == 6 || record.solverType == 3) || record.baseIndex < 0) {
            continue;
        }
        if (std::find(record.solverNodeIds.begin(), record.solverNodeIds.end(), solverNodeIdOneBased)
            != record.solverNodeIds.end()) {
            return &record;
        }
    }
    return nullptr;
}

// solverNodeId（1 起）→ 独占该节点的自由单节点体（类型 4/6）；多条记录命中时取第一条。
// 一次建表后按下标查找，替代逐单元线性扫描全部 bodyRecords（数万单元时为 O(单元×节点)）。
class FreeSingleNodeRecordIndex {
public:
    explicit FreeSingleNodeRecordIndex(const SolverTables& tables) {
        for (const BodyRecord& record : tables.bodyRecords) {
            if (record.baseIndex < 0
                || !(record.solverType == 4 || record.solverType == 6)
                || record.solverNodeIds.size() != 1
                || record.solverNodeIds.front() <= 0) {
                continue;
            }
            const std::size_t id = static_cast<std::size_t>(record.solverNodeIds.front());
            if (id >= records_.size()) {
                records_.resize(id + 1, nullptr);
            }
            if (records_[id] == nullptr) {
                records_[id] = &record;
            }
        }
    }

    const BodyRecord* find(int solverNodeIdOneBased) const {
        return solverNodeIdOneBased > 0 && static_cast<std::size_t>(solverNodeIdOneBased) < records_.size()
                   ? records_[static_cast<std::size_t>(solverNodeIdOneBased)]
                   : nullptr;
    }

private:
    std::vector<const BodyRecord*> records_;
};

std::vector<int> getNodeSequence(const Matrix& elementTable, int row) {
    std::vector<int> sequence;
    if (row < 0 || row >= elementTable.rows() || elementTable.cols() < 6) {
        return sequence;
    }

    const int nodeCount = std::max(0, static_cast<int>(std::llround(elementTable(row, 5))));
    sequence.reserve(static_cast<std::size_t>(nodeCount));
    for (int idx = 0; idx < nodeCount && 6 + idx < elementTable.cols(); ++idx) {
        const int solverNodeId = static_cast<int>(std::llround(elementTable(row, 6 + idx)));
        if (solverNodeId > 0) {
            sequence.push_back(solverNodeId);
        }
    }
    return sequence;
}

casadi::SX buildLengthExpression(const casadi::SX& coords, int nodeCount) {
    casadi::SX result = casadi::SX(0);
    for (int idx = 0; idx + 1 < nodeCount; ++idx) {
        const casadi::SX dx = coords(3 * idx + 0) - coords(3 * (idx + 1) + 0);
        const casadi::SX dy = coords(3 * idx + 1) - coords(3 * (idx + 1) + 1);
        const casadi::SX dz = coords(3 * idx + 2) - coords(3 * (idx + 1) + 2);
        result = result + casadiSqrt(dx * dx + dy * dy + dz * dz);
    }
    return result;
}

casadi::SX vectorFromRow(const casadi::SX& table, int row, int colStart) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    value(0) = table(row, colStart + 0);
    value(1) = table(row, colStart + 1);
    value(2) = table(row, colStart + 2);
    return value;
}

casadi::SX dot3(const casadi::SX& a, const casadi::SX& b) {
    return a(0) * b(0) + a(1) * b(1) + a(2) * b(2);
}

casadi::SX cross3(const casadi::SX& a, const casadi::SX& b) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    value(0) = a(1) * b(2) - a(2) * b(1);
    value(1) = a(2) * b(0) - a(0) * b(2);
    value(2) = a(0) * b(1) - a(1) * b(0);
    return value;
}

casadi::SX norm3(const casadi::SX& value) {
    return casadiSqrt(dot3(value, value));
}

casadi::SX triangleVolumeExpression(const casadi::SX& p1,
                                    const casadi::SX& p2,
                                    const casadi::SX& p3) {
    return dot3(p1, cross3(p2, p3)) / 6.0;
}

casadi::SX inflationVolumeExpression(const InflationLoadRecord& record,
                                     const casadi::SX& modifiedNodeC) {
    casadi::SX volume = casadi::SX(0);
    auto accumulateTriangle = [&](const std::array<int, 3>& triangle) {
        const int n1 = triangle[0] - 1;
        const int n2 = triangle[1] - 1;
        const int n3 = triangle[2] - 1;
        if (n1 < 0 || n2 < 0 || n3 < 0) {
            return;
        }
        const casadi::SX p1 = vectorFromRow(modifiedNodeC, n1, 0);
        const casadi::SX p2 = vectorFromRow(modifiedNodeC, n2, 0);
        const casadi::SX p3 = vectorFromRow(modifiedNodeC, n3, 0);
        volume = volume + triangleVolumeExpression(p1, p2, p3);
    };
    for (const auto& triangle : record.membraneTriangles) {
        accumulateTriangle(triangle);
    }
    for (const auto& triangle : record.capTriangles) {
        accumulateTriangle(triangle);
    }
    return volume;
}

casadi::SX inflationEnergyExpression(const InflationLoadRecord& record,
                                     const casadi::SX& modifiedNodeC) {
    const casadi::SX volume = inflationVolumeExpression(record, modifiedNodeC);
    if (record.pressureMode == gt::analysis::InflationPressureMode::SealedGas) {
        const double p0Abs = record.externalPressure + record.initialGaugePressure;
        if (!(p0Abs > 0.0) || !(record.referenceVolume > 0.0)) {
            return casadi::SX(0);
        }
        const double regularization = std::max(0.0, record.volumeRegularization);
        const casadi::SX vEff =
            regularization > 0.0
                ? 0.5 * (volume + casadi::SX::sqrt(volume * volume + regularization * regularization))
                : volume;
        return -record.directionSign
               * (p0Abs * record.referenceVolume * casadiLog(vEff) - record.externalPressure * volume);
    }
    return -record.directionSign * record.initialGaugePressure * volume;
}

casadi::SX membraneAreaExpression(const casadi::SX& p1,
                                  const casadi::SX& p2,
                                  const casadi::SX& p3,
                                  double smoothingArea = 0.0) {
    const casadi::SX cross = cross3(p2 - p1, p3 - p1);
    const double smoothingTerm = smoothingArea > 0.0 ? 4.0 * smoothingArea * smoothingArea : 0.0;
    return 0.5 * casadiSqrt(dot3(cross, cross) + smoothingTerm);
}

casadi::SX membraneType1EnergyExpression(double surfaceStiffness,
                                         double poissonRatio,
                                         double g11Ref,
                                         double g12Ref,
                                         double g22Ref,
                                         const casadi::SX& p1,
                                         const casadi::SX& p2,
                                         const casadi::SX& p3) {
    const double detRef = g11Ref * g22Ref - g12Ref * g12Ref;
    if (!(surfaceStiffness > 0.0) || !(g11Ref > 0.0) || !(detRef > 1.0e-12)) {
        return casadi::SX(0);
    }
    const double nu = std::clamp(poissonRatio, -0.49, 0.49);
    const casadi::SX d1 = p2 - p1, d2 = p3 - p1;
    return gt::analysis::membraneMaterialEnergy<casadi::SX>(
        {dot3(d1, d1), dot3(d1, d2), dot3(d2, d2)},
        {g11Ref, g12Ref, g22Ref}, surfaceStiffness, surfaceStiffness,
        surfaceStiffness / (2.0 * (1.0 + nu)), nu, 0.0);
}

casadi::SX membraneOrthotropicType1EnergyExpression(double E1h,
                                                    double E2h,
                                                    double G12h,
                                                    double nu12,
                                                    double materialAngle,
                                                    double g11Ref,
                                                    double g12Ref,
                                                    double g22Ref,
                                                    const casadi::SX& p1,
                                                    const casadi::SX& p2,
                                                    const casadi::SX& p3) {
    const double detRef = g11Ref * g22Ref - g12Ref * g12Ref;
    const double denom = E1h > 0.0 ? 1.0 - nu12 * nu12 * E2h / E1h : 0.0;
    if (!(E1h > 0.0) || !(E2h > 0.0) || !(G12h > 0.0)
        || !(denom > 1.0e-12) || !(g11Ref > 0.0) || !(detRef > 1.0e-12)) {
        return casadi::SX(0);
    }
    const casadi::SX d1 = p2 - p1, d2 = p3 - p1;
    return gt::analysis::membraneMaterialEnergy<casadi::SX>(
        {dot3(d1, d1), dot3(d1, d2), dot3(d2, d2)},
        {g11Ref, g12Ref, g22Ref}, E1h, E2h, G12h, nu12, materialAngle);
}

Vector3 meanPoint(const std::vector<Vector3>& coords) {
    if (coords.empty()) {
        return Vector3::Zero();
    }
    Vector3 mean = Vector3::Zero();
    for (const auto& coord : coords) {
        mean += coord;
    }
    return mean / static_cast<double>(coords.size());
}

Vector3 axisUnit(const std::vector<Vector3>& coords) {
    if (coords.size() < 2) {
        return Vector3(1.0, 0.0, 0.0);
    }
    const Vector3 axis = coords.back() - coords.front();
    if (axis.squaredNorm() <= 1.0e-12) {
        return Vector3(1.0, 0.0, 0.0);
    }
    return axis.normalized();
}

casadi::SX rotationMatrixA1(const casadi::SX& angle) {
    casadi::SX A = casadi::SX::zeros(3, 3);
    A(0, 0) = 1;
    A(1, 1) = casadiCos(angle);
    A(1, 2) = -casadiSin(angle);
    A(2, 1) = casadiSin(angle);
    A(2, 2) = casadiCos(angle);
    return A;
}

casadi::SX rotationMatrixA2(const casadi::SX& angle) {
    casadi::SX A = casadi::SX::zeros(3, 3);
    A(0, 0) = casadiCos(angle);
    A(0, 2) = casadiSin(angle);
    A(1, 1) = 1;
    A(2, 0) = -casadiSin(angle);
    A(2, 2) = casadiCos(angle);
    return A;
}

casadi::SX rotationMatrixA3(const casadi::SX& angle) {
    casadi::SX A = casadi::SX::zeros(3, 3);
    A(0, 0) = casadiCos(angle);
    A(0, 1) = -casadiSin(angle);
    A(1, 0) = casadiSin(angle);
    A(1, 1) = casadiCos(angle);
    A(2, 2) = 1;
    return A;
}

casadi::SX vector3(double x, double y, double z) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    value(0) = x;
    value(1) = y;
    value(2) = z;
    return value;
}

casadi::SX beamNodeRotationIncrement(const casadi::SX& q, int baseIndex) {
    if (baseIndex < 0) {
        return casadi::SX::eye(3);
    }
    return casadi::SX::mtimes(rotationMatrixA1(q(baseIndex + 3)),
                              casadi::SX::mtimes(rotationMatrixA2(q(baseIndex + 4)),
                                                 rotationMatrixA3(q(baseIndex + 5))));
}

casadi::SX bodyRotationExpression(const BodyRecord* record, const casadi::SX& q) {
    if (record == nullptr || record->baseIndex < 0) {
        return casadi::SX::eye(3);
    }
    if (record->solverType == 3 || record->solverType == 6) {
        return beamNodeRotationIncrement(q, record->baseIndex);
    }
    return casadi::SX::eye(3);
}

Vector3 initialCoordForSolverNode(const SolverTables& tables, int solverNodeIdOneBased) {
    if (solverNodeIdOneBased <= 0 || tables.nodeTable.cols() < 4) {
        return Vector3::Zero();
    }
    const int index = solverNodeIdOneBased - 1;
    if (index < tables.nodeTable.rows() && tables.nodeTable(index, 0) == solverNodeIdOneBased) {
        return tables.nodeTable.block<1, 3>(index, 1).transpose();
    }
    for (int row = 0; row < tables.nodeTable.rows(); ++row) {
        const int solverNodeId = static_cast<int>(std::llround(tables.nodeTable(row, 0)));
        if (solverNodeId == solverNodeIdOneBased) {
            return Vector3(tables.nodeTable(row, 1),
                           tables.nodeTable(row, 2),
                           tables.nodeTable(row, 3));
        }
    }
    return Vector3::Zero();
}

Vector3 defaultReferenceDirection(const Vector3& axis) {
    Vector3 n = Vector3(0.0, 0.0, 1.0);
    if (axis.squaredNorm() > 1.0e-24) {
        n = axis.normalized();
    }
    const Vector3 seed = std::abs(n.dot(Vector3(0.0, 0.0, 1.0))) < 0.9
                             ? Vector3(0.0, 0.0, 1.0)
                             : Vector3(0.0, 1.0, 0.0);
    const Vector3 ref = n.cross(seed);
    if (ref.squaredNorm() > 1.0e-12) {
        return ref.normalized();
    }
    return Vector3(1.0, 0.0, 0.0);
}

constexpr double kJointAxisEpsilonSquared = 1.0e-30;

casadi::SX normalize3(const casadi::SX& value) {
    return value / casadiSqrt(dot3(value, value) + kJointAxisEpsilonSquared);
}

// The spring and the prescribed drive use the same joint coordinate.
casadi::SX jointAngle(const SolverTables& tables, const casadi::SX& modifiedNodeC,
                      int a1, int a2, const casadi::SX& rotationA, const casadi::SX& rotationB) {
    const casadi::SX pA1 = vectorFromRow(modifiedNodeC, a1, 0);
    const casadi::SX pA2 = vectorFromRow(modifiedNodeC, a2, 0);
    const casadi::SX axis = normalize3(pA2 - pA1);
    const Vector3 initialAxis =
        initialCoordForSolverNode(tables, a2 + 1) - initialCoordForSolverNode(tables, a1 + 1);
    const Vector3 reference = defaultReferenceDirection(initialAxis);
    const casadi::SX referenceVector = vector3(reference(0), reference(1), reference(2));
    const casadi::SX uARaw = casadi::SX::mtimes(rotationA, referenceVector);
    const casadi::SX uBRaw = casadi::SX::mtimes(rotationB, referenceVector);
    const casadi::SX uA = normalize3(uARaw - dot3(uARaw, axis) * axis);
    const casadi::SX uB = normalize3(uBRaw - dot3(uBRaw, axis) * axis);
    return casadiAtan2(dot3(axis, cross3(uA, uB)), dot3(uA, uB));
}

casadi::SX jointSlide(const SolverTables& tables, const casadi::SX& modifiedNodeC,
                      int a1, int a2, int b1) {
    const casadi::SX pA1 = vectorFromRow(modifiedNodeC, a1, 0);
    const casadi::SX pA2 = vectorFromRow(modifiedNodeC, a2, 0);
    const casadi::SX pB1 = vectorFromRow(modifiedNodeC, b1, 0);
    const casadi::SX axis = normalize3(pA2 - pA1);
    const Vector3 iA1 = initialCoordForSolverNode(tables, a1 + 1);
    const Vector3 iA2 = initialCoordForSolverNode(tables, a2 + 1);
    const Vector3 iB1 = initialCoordForSolverNode(tables, b1 + 1);
    const Vector3 initialAxis = iA2 - iA1;
    // Normalize both projections identically, including for short guide axes.
    const double initialTranslation = (iB1 - iA1).dot(initialAxis)
        / std::sqrt(initialAxis.squaredNorm() + kJointAxisEpsilonSquared);
    return dot3(pB1 - pA1, axis) - initialTranslation;
}

casadi::SX sphericalAngleSquared(const casadi::SX& rotationA, const casadi::SX& rotationB) {
    using std::acos;
    using std::fmax;
    using std::fmin;
    const casadi::SX relative = casadi::SX::mtimes(rotationA.T(), rotationB);
    const casadi::SX cosine = 0.5 * (relative(0, 0) + relative(1, 1) + relative(2, 2) - 1.0);
    // acos has a singular derivative at the reference pose. Expand the squared
    // angle in d = 1 - cos(theta) to keep both the residual and Hessian finite.
    const casadi::SX d = 1.0 - cosine;
    const casadi::SX small = d * (2.0 + d * (1.0 / 3.0 + d * (4.0 / 45.0)));
    const casadi::SX angle = acos(fmax(-1.0 + 1.e-15, fmin(1.0 - 1.e-8, cosine)));
    return casadi::SX::if_else(d < 1.e-5, small, angle * angle);
}

casadi::SX corotationalStraightBeamEnergyExpression(const gt::analysis::BeamElementRecord& beamElement,
                                                    const casadi::SX& q,
                                                    const casadi::SX& modifiedNodeC,
                                                    const std::unordered_map<int, casadi::SX>& beamNodeRotations) {
    if (beamElement.startBaseIndex < 0
        || beamElement.endBaseIndex < 0
        || beamElement.startSolverNodeId <= 0
        || beamElement.endSolverNodeId <= 0
        || !(beamElement.referenceLength > 1.0e-12)
        || !(beamElement.axialRigidity > 0.0)) {
        return casadi::SX(0);
    }

    auto startRotationIt = beamNodeRotations.find(beamElement.startSolverNodeId);
    auto endRotationIt = beamNodeRotations.find(beamElement.endSolverNodeId);
    const casadi::SX startRotationIncrement =
        startRotationIt != beamNodeRotations.end()
            ? startRotationIt->second
            : beamNodeRotationIncrement(q, beamElement.startBaseIndex);
    const casadi::SX endRotationIncrement =
        endRotationIt != beamNodeRotations.end()
            ? endRotationIt->second
            : beamNodeRotationIncrement(q, beamElement.endBaseIndex);
    return gt::analysis::corotationalBeamEnergy(vectorFromRow(modifiedNodeC, beamElement.startSolverNodeId - 1, 0),
                                                vectorFromRow(modifiedNodeC, beamElement.endSolverNodeId - 1, 0),
                                                startRotationIncrement,
                                                endRotationIncrement,
                                                gt::analysis::beamReferenceTriadSx(beamElement),
                                                gt::analysis::corotationalBeamStiffness(beamElement));
}

std::pair<casadi::SX, Vector> buildModifiedNodeCoordinates(const SolverTables& tables,
                                                           const casadi::SX& q) {
    const int solverNodeCount = static_cast<int>(tables.nodeTable.rows());
    casadi::SX modifiedNodeC = casadi::SX::zeros(solverNodeCount, 3);

    int dofNumber = 0;
    for (const auto& record : tables.bodyRecords) {
        if (record.solverType == 3) {
            dofNumber += 6;
        } else if (record.solverType == 2) {
            dofNumber += 5;
        } else if (record.solverType == 6) {
            dofNumber += 6;
        } else if (record.solverType == 4) {
            dofNumber += 3;
        }
    }

    Vector initialGuess = Vector::Zero(dofNumber);
    for (const auto& record : tables.bodyRecords) {
        if (record.baseIndex < 0 || record.solverNodeIds.empty()) {
            continue;
        }

        if (record.solverType == 3) {
            const Vector3 center = meanPoint(record.initialActiveCoords);
            initialGuess.segment(record.baseIndex, 3) << center(0), center(1), center(2);

            const casadi::SX translation = concatVertical({
                q(record.baseIndex + 0),
                q(record.baseIndex + 1),
                q(record.baseIndex + 2)});
            const casadi::SX rotation =
                casadi::SX::mtimes(rotationMatrixA1(q(record.baseIndex + 3)),
                                   casadi::SX::mtimes(rotationMatrixA2(q(record.baseIndex + 4)),
                                                      rotationMatrixA3(q(record.baseIndex + 5))));

            for (int idx = 0; idx < static_cast<int>(record.solverNodeIds.size()); ++idx) {
                const int solverNodeId = record.solverNodeIds[static_cast<std::size_t>(idx)];
                const Vector3 local = record.initialActiveCoords[static_cast<std::size_t>(idx)] - center;
                const casadi::SX transformed = translation + casadi::SX::mtimes(
                    rotation, vector3(local(0), local(1), local(2)));
                modifiedNodeC(solverNodeId - 1, 0) = transformed(0);
                modifiedNodeC(solverNodeId - 1, 1) = transformed(1);
                modifiedNodeC(solverNodeId - 1, 2) = transformed(2);
            }
        } else if (record.solverType == 2) {
            const Vector3 center = meanPoint(record.initialActiveCoords);
            const Vector3 axis = axisUnit(record.initialActiveCoords);
            initialGuess.segment(record.baseIndex, 3) << center(0), center(1), center(2);

            const double axisX = std::clamp(axis(0), -1.0, 1.0);
            initialGuess(record.baseIndex + 4) = std::asin(axisX);
            const double cosPhi = std::max(1.0e-12, std::sqrt(std::max(0.0, 1.0 - axisX * axisX)));
            initialGuess(record.baseIndex + 3) = cosPhi < 1.0e-12 ? 0.0 : std::atan2(-axis(1), axis(2));

            const casadi::SX axisDirection = concatVertical({
                casadiSin(q(record.baseIndex + 4)),
                -casadiCos(q(record.baseIndex + 4)) * casadiSin(q(record.baseIndex + 3)),
                casadiCos(q(record.baseIndex + 4)) * casadiCos(q(record.baseIndex + 3))});
            const casadi::SX translation = concatVertical({
                q(record.baseIndex + 0),
                q(record.baseIndex + 1),
                q(record.baseIndex + 2)});

            for (int idx = 0; idx < static_cast<int>(record.solverNodeIds.size()); ++idx) {
                const int solverNodeId = record.solverNodeIds[static_cast<std::size_t>(idx)];
                const Vector3 delta = record.initialActiveCoords[static_cast<std::size_t>(idx)] - center;
                const double scalarCoord = delta.dot(axis);
                const casadi::SX transformed = translation + scalarCoord * axisDirection;
                modifiedNodeC(solverNodeId - 1, 0) = transformed(0);
                modifiedNodeC(solverNodeId - 1, 1) = transformed(1);
                modifiedNodeC(solverNodeId - 1, 2) = transformed(2);
            }
        } else if (record.solverType == 4) {
            const Vector3 coord = record.initialActiveCoords.empty()
                                        ? Vector3::Zero()
                                        : record.initialActiveCoords.front();
            initialGuess.segment(record.baseIndex, 3) << coord(0), coord(1), coord(2);
            const int solverNodeId = record.solverNodeIds.front();
            modifiedNodeC(solverNodeId - 1, 0) = q(record.baseIndex + 0);
            modifiedNodeC(solverNodeId - 1, 1) = q(record.baseIndex + 1);
            modifiedNodeC(solverNodeId - 1, 2) = q(record.baseIndex + 2);
        } else if (record.solverType == 6) {
            const Vector3 coord = record.initialActiveCoords.empty()
                                        ? Vector3::Zero()
                                        : record.initialActiveCoords.front();
            initialGuess.segment(record.baseIndex, 3) << coord(0), coord(1), coord(2);
            initialGuess.segment(record.baseIndex + 3, 3) << 0.0, 0.0, 0.0;
            const int solverNodeId = record.solverNodeIds.front();
            modifiedNodeC(solverNodeId - 1, 0) = q(record.baseIndex + 0);
            modifiedNodeC(solverNodeId - 1, 1) = q(record.baseIndex + 1);
            modifiedNodeC(solverNodeId - 1, 2) = q(record.baseIndex + 2);
        }
    }

    return {modifiedNodeC, initialGuess};
}

struct ElementAdSkipPlan {
    std::unordered_set<int> lineRows;
    std::unordered_set<int> membraneRows;
    std::unordered_set<int> inflationLoadIds;
    bool skipBeams = false;
};

// 地面接触的光滑罚能量，逐项累加到 energy，返回累加的项数。平衡能量（buildEnergy）与
// 动力阻尼剔除地面罚刚度（buildNormalContact 的 groundPenaltyStiffnessFunction）共用此
// 函数，保证剔除的 Hessian 与切线刚度中的地面贡献逐项一致。
int appendGroundContactPenaltyEnergy(const SolverTables& tables,
                                     const casadi::SX& modifiedNodeC,
                                     casadi::SX* energy) {
    int termCount = 0;
    for (int row = 0; row < tables.groundContactTable.rows(); ++row) {
        if (tables.groundContactTable.cols() < 6) {
            continue;
        }
        const int solverNodeId = static_cast<int>(std::llround(tables.groundContactTable(row, 0))) - 1;
        if (solverNodeId < 0) {
            continue;
        }
        const double groundZ = tables.groundContactTable(row, 2);
        const double stiffness = tables.groundContactTable(row, 3);
        const double activationDistance = tables.groundContactTable(row, 4);
        const double smoothWidth = std::max(tables.groundContactTable(row, 5), 1.0e-12);
        if (!(stiffness > 0.0)) {
            continue;
        }
        const casadi::SX gap = modifiedNodeC(solverNodeId, 2) - groundZ;
        const casadi::SX activation = activationDistance - gap;
        const casadi::SX penetration =
            0.5 * (activation + casadi::SX::sqrt(activation * activation + smoothWidth * smoothWidth));
        *energy = *energy + 0.5 * stiffness * penetration * penetration;
        ++termCount;
    }
    return termCount;
}

// 点对点接触单元的光滑罚能量，逐项累加到 energy。
void appendContactPairPenaltyEnergy(const SolverTables& tables,
                                    const casadi::SX& modifiedNodeC,
                                    casadi::SX* energy) {
    for (int row = 0; row < tables.contactPairTable.rows(); ++row) {
        if (tables.contactPairTable.cols() < 7) {
            continue;
        }
        const int solverNodeA = static_cast<int>(std::llround(tables.contactPairTable(row, 0))) - 1;
        const int solverNodeB = static_cast<int>(std::llround(tables.contactPairTable(row, 1))) - 1;
        if (solverNodeA < 0 || solverNodeB < 0 || solverNodeA == solverNodeB) {
            continue;
        }
        const double contactDistance = tables.contactPairTable(row, 3);
        const double stiffness = tables.contactPairTable(row, 4);
        const double activationDistance = tables.contactPairTable(row, 5);
        const double smoothWidth = std::max(tables.contactPairTable(row, 6), 1.0e-12);
        // 第 8 列 modeSign：+1 排斥 / −1 吸附；旧 7 列表按排斥。
        const double modeSign =
            tables.contactPairTable.cols() >= 8 && tables.contactPairTable(row, 7) < 0.0 ? -1.0
                                                                                         : 1.0;
        if (!(stiffness > 0.0)) {
            continue;
        }
        // 球面接触：间距用 eps 正则避免两点重合时梯度奇异。
        const double epsilon = 1.0e-6 * std::max(contactDistance, 1.0e-3);
        const casadi::SX dx = modifiedNodeC(solverNodeA, 0) - modifiedNodeC(solverNodeB, 0);
        const casadi::SX dy = modifiedNodeC(solverNodeA, 1) - modifiedNodeC(solverNodeB, 1);
        const casadi::SX dz = modifiedNodeC(solverNodeA, 2) - modifiedNodeC(solverNodeB, 2);
        const casadi::SX distance =
            casadi::SX::sqrt(dx * dx + dy * dy + dz * dz + epsilon * epsilon);
        const casadi::SX activation = (contactDistance + activationDistance) - distance;
        const casadi::SX penetration =
            0.5 * (activation + casadi::SX::sqrt(activation * activation + smoothWidth * smoothWidth));
        *energy = *energy + modeSign * 0.5 * stiffness * penetration * penetration;
    }
}

std::pair<casadi::SX, Vector> buildEnergy(const SolverTables& tables,
                                          const casadi::SX& q,
                                          const casadi::SX& lambda,
                                          const casadi::SX& modifiedNodeC,
                                          const ElementAdSkipPlan& skipPlan,
                                          std::vector<casadi::SX>& lengths,
                                          std::unordered_map<int,int>& lengthSlot,
                                          const std::unordered_set<int>& tensionRows) {
    casadi::SX energy = casadi::SX(0);
    std::unordered_map<int, casadi::SX> beamNodeRotations;
    if (!skipPlan.skipBeams && !tables.beamElementRecords.empty()) {
        beamNodeRotations.reserve(tables.beamElementRecords.size() * 2);
        for (const auto& beamElement : tables.beamElementRecords) {
            if (beamElement.startSolverNodeId > 0
                && beamNodeRotations.find(beamElement.startSolverNodeId) == beamNodeRotations.end()) {
                beamNodeRotations.emplace(beamElement.startSolverNodeId,
                                          beamNodeRotationIncrement(q, beamElement.startBaseIndex));
            }
            if (beamElement.endSolverNodeId > 0
                && beamNodeRotations.find(beamElement.endSolverNodeId) == beamNodeRotations.end()) {
                beamNodeRotations.emplace(beamElement.endSolverNodeId,
                                          beamNodeRotationIncrement(q, beamElement.endBaseIndex));
            }
        }
    }

    const auto pulleys = gt::analysis::pulleyCableRows(tables);
    for (int row = 0; row < tables.elementTable.rows(); ++row) {
        if (skipPlan.lineRows.find(row) != skipPlan.lineRows.end()) {
            continue;
        }
        const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
        const std::vector<int> nodeSequence = getNodeSequence(tables.elementTable, row);
        const int nodeCount = static_cast<int>(nodeSequence.size());
        if (nodeCount <= 0) {
            continue;
        }

        casadi::SX nodeCoords = casadi::SX::zeros(3 * nodeCount, 1);
        for (int idx = 0; idx < nodeCount; ++idx) {
            const int solverNodeId = nodeSequence[static_cast<std::size_t>(idx)] - 1;
            nodeCoords(3 * idx + 0) = modifiedNodeC(solverNodeId, 0);
            nodeCoords(3 * idx + 1) = modifiedNodeC(solverNodeId, 1);
            nodeCoords(3 * idx + 2) = modifiedNodeC(solverNodeId, 2);
        }

        const double axialRigidity = tables.elementTable(row, 2);
        const double forceValue = tables.elementTable(row, 3);
        const double restLength = tables.elementTable(row, 4);
        const auto pulley = pulleys.find(row);
        casadi::SX currentLength;
        if (pulley != pulleys.end()) {
            // A stopped/ruptured cable contributes neither forces nor a routing constraint.
            if ((elemType == 0 && forceValue == 0.) || (elemType == 1 && axialRigidity == 0.))
                continue;
            pulley->second.length([&](int i) {
                const Vector3 xyz = initialCoordForSolverNode(tables, i + 1);
                return std::array<double, 3>{xyz[0], xyz[1], xyz[2]};
            });
            currentLength = pulley->second.length([&](int i) {
                return std::array<casadi::SX, 3>{modifiedNodeC(i, 0), modifiedNodeC(i, 1), modifiedNodeC(i, 2)};
            });
        } else {
            currentLength = buildLengthExpression(nodeCoords, nodeCount);
        }
        const int lineIndex=row-(int(tables.elementTable.rows())-int(tables.lineElementIds.size()));
        if(auto it=tables.axialSprings.constFind(lineIndex);it!=tables.axialSprings.cend()) {
            lengthSlot.emplace(row,int(lengths.size()));
            lengths.push_back(casadi::SX::sym("spring_L"+std::to_string(row)));
            energy+=gt::model::axialSpringPotential(it.value(),currentLength,lengths.back());
        } else if (elemType == 0) {
            energy = energy + forceValue * currentLength;
        } else if (elemType == 1 && axialRigidity > 0.0 && restLength > 0.0) {
            // Global AD rows (e.g. two different rigid bodies) keep a parameter
            // for the actuator. Drives must not rebuild the whole graph every step.
            lengthSlot.emplace(row,static_cast<int>(lengths.size()));
            lengths.push_back(casadi::SX::sym("L"+std::to_string(row)));
            casadi::SX deltaLength = currentLength - lengths.back();
            if (pulley != pulleys.end() || tensionRows.contains(row)) {
                using std::fmax;
                deltaLength = fmax(deltaLength, 0.0);
            }
            energy += 0.5 * axialRigidity / lengths.back() * deltaLength * deltaLength;
        }
    }

    for (int row = 0; row < tables.membraneTable.rows(); ++row) {
        if (skipPlan.membraneRows.find(row) != skipPlan.membraneRows.end()) {
            continue;
        }
        const int elemType = static_cast<int>(std::llround(tables.membraneTable(row, 1)));
        const double surfaceStiffness = tables.membraneTable(row, 2);
        const double forceValue = tables.membraneTable(row, 3);
        const double poissonRatio = tables.membraneTable(row, 4);
        const double g11Ref = tables.membraneTable(row, 5);
        const double g12Ref = tables.membraneTable(row, 6);
        const double g22Ref = tables.membraneTable(row, 7);
        const bool orthotropic =
            tables.membraneTable.cols() > kMembraneTableMaterialModelColumn
            && std::llround(tables.membraneTable(row, kMembraneTableMaterialModelColumn)) == 1;
        const int n1 = static_cast<int>(std::llround(tables.membraneTable(row, 8))) - 1;
        const int n2 = static_cast<int>(std::llround(tables.membraneTable(row, 9))) - 1;
        const int n3 = static_cast<int>(std::llround(tables.membraneTable(row, 10))) - 1;
        if (n1 < 0 || n2 < 0 || n3 < 0) {
            continue;
        }

        const casadi::SX p1 = vectorFromRow(modifiedNodeC, n1, 0);
        const casadi::SX p2 = vectorFromRow(modifiedNodeC, n2, 0);
        const casadi::SX p3 = vectorFromRow(modifiedNodeC, n3, 0);
        if (elemType == 0) {
            energy = energy + forceValue * membraneAreaExpression(p1, p2, p3, tables.membraneAreaSmoothing);
        } else if (elemType == 1) {
            if (orthotropic && tables.membraneTable.cols() >= kMembraneTableColumnCount) {
                energy = energy + membraneOrthotropicType1EnergyExpression(
                                      tables.membraneTable(row, kMembraneTableE1hColumn),
                                      tables.membraneTable(row, kMembraneTableE2hColumn),
                                      tables.membraneTable(row, kMembraneTableG12hColumn),
                                      tables.membraneTable(row, kMembraneTableNu12Column),
                                      tables.membraneTable(row, kMembraneTableMaterialAngleColumn),
                                      g11Ref,
                                      g12Ref,
                                      g22Ref,
                                      p1,
                                      p2,
                                      p3);
            } else {
                energy = energy + membraneType1EnergyExpression(surfaceStiffness,
                                                                poissonRatio,
                                                                g11Ref,
                                                                g12Ref,
                                                                g22Ref,
                                                                p1,
                                                                p2,
                                                                p3);
            }
        }
    }

    for (const auto& superElement : tables.superElementRecords) {
        const int nodeCount = static_cast<int>(superElement.solverNodeIds.size());
        const int dofCount = 3 * nodeCount;
        if (nodeCount <= 0
            || superElement.referenceCoords.size() != superElement.solverNodeIds.size()
            || superElement.stiffnessMatrix.rows() != dofCount
            || superElement.stiffnessMatrix.cols() != dofCount) {
            continue;
        }

        casadi::SX u = casadi::SX::zeros(dofCount, 1);
        for (int idx = 0; idx < nodeCount; ++idx) {
            const int solverNodeId = superElement.solverNodeIds[static_cast<std::size_t>(idx)] - 1;
            if (solverNodeId < 0) {
                continue;
            }
            const Vector3& referenceCoord = superElement.referenceCoords[static_cast<std::size_t>(idx)];
            u(3 * idx + 0) = modifiedNodeC(solverNodeId, 0) - referenceCoord(0);
            u(3 * idx + 1) = modifiedNodeC(solverNodeId, 1) - referenceCoord(1);
            u(3 * idx + 2) = modifiedNodeC(solverNodeId, 2) - referenceCoord(2);
        }

        casadi::SX Ku = casadi::SX::zeros(dofCount, 1);
        for (int row = 0; row < dofCount; ++row) {
            for (int col = 0; col < dofCount; ++col) {
                const double value = superElement.stiffnessMatrix(row, col);
                if (value != 0.0) {
                    Ku(row) = Ku(row) + value * u(col);
                }
            }
        }
        casadi::SX strainEnergy = casadi::SX(0);
        for (int idx = 0; idx < dofCount; ++idx) {
            strainEnergy = strainEnergy + u(idx) * Ku(idx);
        }
        energy = energy + 0.5 * strainEnergy;
    }

    for (const auto& regularization : tables.nodePositionRegularizations) {
        const int solverNodeId = regularization.solverNodeId - 1;
        const double stiffness = regularization.stiffness;
        if (solverNodeId < 0 || !(stiffness > 0.0) || !std::isfinite(stiffness)) {
            continue;
        }
        const casadi::SX dx = modifiedNodeC(solverNodeId, 0) - regularization.referenceCoord(0);
        const casadi::SX dy = modifiedNodeC(solverNodeId, 1) - regularization.referenceCoord(1);
        const casadi::SX dz = modifiedNodeC(solverNodeId, 2) - regularization.referenceCoord(2);
        energy = energy + 0.5 * stiffness * (dx * dx + dy * dy + dz * dz);
    }

    if (!skipPlan.skipBeams) {
        for (const auto& beamElement : tables.beamElementRecords) {
            energy = energy + corotationalStraightBeamEnergyExpression(beamElement,
                                                                       q,
                                                                       modifiedNodeC,
                                                                       beamNodeRotations);
        }
    }

    // A point on a line has two transverse constraints. Selecting world Z for
    // both minors loses a constraint for horizontal rails. Choose the dominant
    // axis once in the guide's own frame so this pair stays independent as it moves.
    const auto pointOnGuide = [&](int point, int first, int second, int offset) {
        using casadi::SX;
        const Vector3 reference =
            initialCoordForSolverNode(tables, first + 1) - initialCoordForSolverNode(tables, second + 1);
        Eigen::Index major = 0;
        reference.cwiseAbs().maxCoeff(&major);
        const int k = static_cast<int>(major);
        const SX local = bodyRotationExpression(beamNodeRecordForSolverNodeId(tables, first + 1), q).T();
        const SX end = vectorFromRow(modifiedNodeC, second, 0);
        const SX line = SX::mtimes(local, vectorFromRow(modifiedNodeC, first, 0) - end);
        const SX delta = SX::mtimes(local, vectorFromRow(modifiedNodeC, point, 0) - end);
        for (int m = 0; m < 2; ++m) {
            const int j = (k + m + 1) % 3;
            energy += lambda(offset + m) * (line(j) * delta(k) - delta(j) * line(k));
        }
    };

    int lambdaOffset = 0;
    for (int row = 0; row < tables.constraintTable.rows(); ++row) {
        const int type = static_cast<int>(std::llround(tables.constraintTable(row, 1)));
        if (type == 1) {
            const int solverNodeId = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int dof = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            if (solverNodeId >= 0 && dof >= 0 && dof < 3) {
                energy = energy + lambda(lambdaOffset++) * (modifiedNodeC(solverNodeId, dof) - tables.constraintTable(row, 4));
            } else if (dof >= 3 && dof < 6) {
                const BodyRecord* beamNodeRecord = beamNodeRecordForSolverNodeId(tables, solverNodeId + 1);
                if (beamNodeRecord != nullptr) {
                    energy = energy
                             + lambda(lambdaOffset++)
                                   * (q(beamNodeRecord->baseIndex + dof) - tables.constraintTable(row, 4));
                }
            }
        } else if (type == 2) {
            const int a1 = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int a2 = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            const int b1 = static_cast<int>(std::llround(tables.constraintTable(row, 4))) - 1;
            const int b2 = static_cast<int>(std::llround(tables.constraintTable(row, 5))) - 1;
            if (a1 >= 0 && a2 >= 0 && b1 >= 0 && b2 >= 0) {
                energy = energy + lambda(lambdaOffset + 0) * (modifiedNodeC(a1, 0) - modifiedNodeC(b1, 0));
                energy = energy + lambda(lambdaOffset + 1) * (modifiedNodeC(a1, 1) - modifiedNodeC(b1, 1));
                energy = energy + lambda(lambdaOffset + 2) * (modifiedNodeC(a1, 2) - modifiedNodeC(b1, 2));
                energy = energy + lambda(lambdaOffset + 3) * (modifiedNodeC(a2, 0) - modifiedNodeC(b2, 0));
                energy = energy + lambda(lambdaOffset + 4) * (modifiedNodeC(a2, 1) - modifiedNodeC(b2, 1));
                energy = energy + lambda(lambdaOffset + 5) * (modifiedNodeC(a2, 2) - modifiedNodeC(b2, 2));
                lambdaOffset += 6;
            }
        } else if (type == 3) {
            const int a = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int b = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            if (a >= 0 && b >= 0) {
                energy = energy + lambda(lambdaOffset + 0) * (modifiedNodeC(a, 0) - modifiedNodeC(b, 0));
                energy = energy + lambda(lambdaOffset + 1) * (modifiedNodeC(a, 1) - modifiedNodeC(b, 1));
                energy = energy + lambda(lambdaOffset + 2) * (modifiedNodeC(a, 2) - modifiedNodeC(b, 2));
                lambdaOffset += 3;
            }
        } else if (type == 4) {
            const int a1 = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int a2 = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            const int b1 = static_cast<int>(std::llround(tables.constraintTable(row, 4))) - 1;
            const int b2 = static_cast<int>(std::llround(tables.constraintTable(row, 5))) - 1;
            const double ratio = tables.constraintTable(row, 6);
            if (a1 >= 0 && a2 >= 0 && b1 >= 0 && b2 >= 0) {
                for (int j = 0; j < 3; ++j) {
                    energy +=
                        lambda(lambdaOffset + j) * (modifiedNodeC(a1, j) - modifiedNodeC(a2, j) -
                                                    ratio * (modifiedNodeC(b1, j) - modifiedNodeC(b2, j)));
                }
                pointOnGuide(a1, b1, b2, lambdaOffset + 3);
                lambdaOffset += 5;
            }
        } else if (type == 5) {
            const int a1 = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int a2 = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            const int b1 = static_cast<int>(std::llround(tables.constraintTable(row, 4))) - 1;
            const int b2 = static_cast<int>(std::llround(tables.constraintTable(row, 5))) - 1;
            const int c1 = static_cast<int>(std::llround(tables.constraintTable(row, 7))) - 1;
            const int c2 = static_cast<int>(std::llround(tables.constraintTable(row, 8))) - 1;
            const int c3 = static_cast<int>(std::llround(tables.constraintTable(row, 9))) - 1;
            const double ratio = tables.constraintTable(row, 6);
            if (a1 >= 0 && a2 >= 0 && b1 >= 0 && b2 >= 0 && c1 >= 0 && c2 >= 0 && c3 >= 0) {
                for (int j = 0; j < 3; ++j) {
                    energy +=
                        lambda(lambdaOffset + j) * (modifiedNodeC(a1, j) - modifiedNodeC(a2, j) -
                                                    ratio * (modifiedNodeC(b1, j) - modifiedNodeC(b2, j)));
                }
                pointOnGuide(a1, b1, b2, lambdaOffset + 3);
                pointOnGuide(c1, c3, c2, lambdaOffset + 5);
                lambdaOffset += 7;
            }
        } else if (type == 6) {
            const int a1 = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int a2 = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            const int b1 = static_cast<int>(std::llround(tables.constraintTable(row, 4))) - 1;
            const int b2 = static_cast<int>(std::llround(tables.constraintTable(row, 5))) - 1;
            const double targetAngle = tables.constraintTable(row, 9);
            if (a1 >= 0 && a2 >= 0 && b1 >= 0 && b2 >= 0) {
                const casadi::SX angle = jointAngle(tables, modifiedNodeC, a1, a2,
                    bodyRotationExpression(beamNodeRecordForSolverNodeId(tables, a1 + 1), q),
                    bodyRotationExpression(beamNodeRecordForSolverNodeId(tables, b1 + 1), q));
                energy = energy + lambda(lambdaOffset++) * (angle - targetAngle);
            }
        } else if (type == 7) {
            const int a1 = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int a2 = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            const int b1 = static_cast<int>(std::llround(tables.constraintTable(row, 4))) - 1;
            const double targetTranslation = tables.constraintTable(row, 9);
            if (a1 >= 0 && a2 >= 0 && b1 >= 0) {
                const casadi::SX translation = jointSlide(tables, modifiedNodeC, a1, a2, b1);
                energy = energy + lambda(lambdaOffset++) * (translation - targetTranslation);
            }
        }
    }

    for (int row = 0; row < tables.loadTable.rows(); ++row) {
        const int solverNodeId = static_cast<int>(std::llround(tables.loadTable(row, 0))) - 1;
        if (solverNodeId < 0) {
            continue;
        }
        energy = energy - modifiedNodeC(solverNodeId, 0) * tables.loadTable(row, 1);
        energy = energy - modifiedNodeC(solverNodeId, 1) * tables.loadTable(row, 2);
        energy = energy - modifiedNodeC(solverNodeId, 2) * tables.loadTable(row, 3);
    }

    for (const InflationLoadRecord& record : tables.inflationLoadRecords) {
        if (skipPlan.inflationLoadIds.find(record.id) != skipPlan.inflationLoadIds.end()) {
            continue;
        }
        energy = energy + inflationEnergyExpression(record, modifiedNodeC);
    }

    energy += gt::analysis::jointSpringEnergy(tables, q, modifiedNodeC);
    energy += gt::analysis::beamMomentLoadPotential(tables, q, beamNodeRotationIncrement);
    appendGroundContactPenaltyEnergy(tables, modifiedNodeC, &energy);
    appendContactPairPenaltyEnergy(tables, modifiedNodeC, &energy);

    return {energy, Vector::Zero(lambdaOffset)};
}

casadi::DM vectorToDm(const Vector& value) {
    return casadi::DM(std::vector<double>(value.data(), value.data() + value.size()));
}

// Column-major copy through the nonzero arrays: element access value(row, col) searches the
// column of a sparse DM, which made converting a residual vector O(n^2).
Vector dmToVector(const casadi::DM& value) {
    Vector result = Vector::Zero(value.size1() * value.size2());
    const casadi_int rowCount = value.size1();
    const std::vector<casadi_int> colind = value.get_colind();
    const std::vector<casadi_int> rows = value.get_row();
    const std::vector<double>& nonzeros = value.nonzeros();
    for (casadi_int col = 0; col < value.size2(); ++col) {
        for (casadi_int k = colind[col]; k < colind[col + 1]; ++k) {
            result(static_cast<Eigen::Index>(col * rowCount + rows[k])) = nonzeros[k];
        }
    }
    return result;
}

Matrix dmToMatrix(const casadi::DM& value) {
    Matrix result = Matrix::Zero(value.size1(), value.size2());
    const std::vector<casadi_int> colind = value.get_colind();
    const std::vector<casadi_int> rows = value.get_row();
    const std::vector<double> nonzeros = value.get_nonzeros();
    if (colind.size() != static_cast<std::size_t>(value.size2() + 1)
        || rows.size() != nonzeros.size()) {
        for (casadi_int row = 0; row < value.size1(); ++row) {
            for (casadi_int col = 0; col < value.size2(); ++col) {
                result(row, col) = static_cast<double>(value(row, col));
            }
        }
        return result;
    }

    for (casadi_int col = 0; col < value.size2(); ++col) {
        const casadi_int begin = colind[static_cast<std::size_t>(col)];
        const casadi_int end = colind[static_cast<std::size_t>(col + 1)];
        for (casadi_int nz = begin; nz < end; ++nz) {
            if (nz < 0 || nz >= static_cast<casadi_int>(nonzeros.size())) {
                continue;
            }
            const casadi_int row = rows[static_cast<std::size_t>(nz)];
            if (row >= 0 && row < value.size1()) {
                result(row, col) = nonzeros[static_cast<std::size_t>(nz)];
            }
        }
    }
    return result;
}

gt::math::SparseMatrix dmToSparseMatrix(const casadi::DM& value) {
    std::vector<gt::math::Triplet> triplets;
    const std::vector<casadi_int> colind = value.get_colind();
    const std::vector<casadi_int> rows = value.get_row();
    const std::vector<double> nonzeros = value.get_nonzeros();
    if (colind.size() != static_cast<std::size_t>(value.size2() + 1)
        || rows.size() != nonzeros.size()) {
        gt::math::SparseMatrix result(value.size1(), value.size2());
        return result;
    }

    triplets.reserve(nonzeros.size());
    for (casadi_int col = 0; col < value.size2(); ++col) {
        const casadi_int begin = colind[static_cast<std::size_t>(col)];
        const casadi_int end = colind[static_cast<std::size_t>(col + 1)];
        for (casadi_int nz = begin; nz < end; ++nz) {
            if (nz < 0 || nz >= static_cast<casadi_int>(nonzeros.size())) {
                continue;
            }
            const double entryValue = nonzeros[static_cast<std::size_t>(nz)];
            if (entryValue == 0.0) {
                continue;
            }
            const casadi_int row = rows[static_cast<std::size_t>(nz)];
            if (row >= 0 && row < value.size1()) {
                triplets.emplace_back(row, col, entryValue);
            }
        }
    }
    gt::math::SparseMatrix result(value.size1(), value.size2());
    result.setFromTriplets(triplets.begin(), triplets.end());
    result.makeCompressed();
    return result;
}

std::uint64_t sparsePatternKey(int row, int col) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(col)) << 32)
           | static_cast<std::uint32_t>(row);
}

std::vector<gt::math::Triplet> sparsityToUnitTriplets(const casadi::Sparsity& sparsity) {
    std::vector<gt::math::Triplet> triplets;
    const std::vector<casadi_int> colind = sparsity.get_colind();
    const std::vector<casadi_int> rows = sparsity.get_row();
    if (colind.size() != static_cast<std::size_t>(sparsity.size2() + 1)
        || rows.size() != static_cast<std::size_t>(sparsity.nnz())) {
        return triplets;
    }

    triplets.reserve(rows.size());
    for (casadi_int col = 0; col < sparsity.size2(); ++col) {
        const casadi_int begin = colind[static_cast<std::size_t>(col)];
        const casadi_int end = colind[static_cast<std::size_t>(col + 1)];
        for (casadi_int nz = begin; nz < end; ++nz) {
            if (nz < 0 || nz >= static_cast<casadi_int>(rows.size())) {
                continue;
            }
            const casadi_int row = rows[static_cast<std::size_t>(nz)];
            if (row >= 0 && row < sparsity.size1()) {
                triplets.emplace_back(static_cast<int>(row), static_cast<int>(col), 1.0);
            }
        }
    }
    return triplets;
}

std::vector<gt::math::Triplet> dmPatternToUnitTriplets(const casadi::DM& value) {
    return sparsityToUnitTriplets(value.sparsity());
}

std::unordered_map<std::uint64_t, int> sparseValueIndexMap(const gt::math::SparseMatrix& matrix) {
    std::unordered_map<std::uint64_t, int> valueIndexByKey;
    valueIndexByKey.reserve(static_cast<std::size_t>(matrix.nonZeros()));
    const int* outerIndex = matrix.outerIndexPtr();
    const int* innerIndex = matrix.innerIndexPtr();
    if (outerIndex == nullptr || innerIndex == nullptr) {
        return valueIndexByKey;
    }
    for (int outer = 0; outer < matrix.outerSize(); ++outer) {
        const int begin = outerIndex[outer];
        const int end = outerIndex[outer + 1];
        for (int valueIndex = begin; valueIndex < end; ++valueIndex) {
            const int row = gt::math::SparseMatrix::IsRowMajor ? outer : innerIndex[valueIndex];
            const int col = gt::math::SparseMatrix::IsRowMajor ? innerIndex[valueIndex] : outer;
            valueIndexByKey.emplace(sparsePatternKey(row, col), valueIndex);
        }
    }
    return valueIndexByKey;
}

void addDenseBlockPatternTriplets(const std::vector<int>& globalDofs,
                                  std::vector<gt::math::Triplet>* triplets) {
    if (triplets == nullptr) {
        return;
    }
    for (int row : globalDofs) {
        for (int col : globalDofs) {
            triplets->emplace_back(row, col, 1.0);
        }
    }
}

constexpr int beamParameterCount = 18;
using BeamParameters = std::array<double, beamParameterCount>;

struct ElementAdBeamFunction {
    std::array<int, 12> globalDofs{};
    BeamParameters parameters{};
    casadi::DM parameterDm;
};

struct ElementAdLineFunction {
    std::array<int, 6> globalDofs{};
    std::array<double, 4> parameters{};
    casadi::DM parameterDm;
    // 该单元在 tables.elementTable 中的行号，供运行期按行定位做参数热更新（驱动动力）。
    int elementTableRow = -1;
};

struct ElementAdMembraneFunction {
    std::array<int, 9> globalDofs{};
    std::array<double, 14> parameters{};
    casadi::DM parameterDm;
};

struct ElementAdInflationTriangleFunction {
    std::array<int, 9> globalDofs{};
    double pressureCoefficient = 0.0;
    casadi::DM parameterDm;
};

struct ElementAdPatternEntry {
    int valueIndex = -1;
    int localRow = -1;
    int localCol = -1;
};

struct ElementAdSystemData {
    int dofNumber = 0;
    int constraintNumber = 0;
    int unknownNumber = 0;
    std::vector<ElementAdBeamFunction> beamFunctions;
    std::vector<ElementAdLineFunction> lineFunctions;
    std::vector<ElementAdMembraneFunction> membraneFunctions;
    std::vector<ElementAdInflationTriangleFunction> inflationTriangleFunctions;
    std::vector<std::array<ElementAdPatternEntry, 144>> beamPatternEntries;
    std::vector<std::array<ElementAdPatternEntry, 36>> linePatternEntries;
    std::vector<std::array<ElementAdPatternEntry, 81>> membranePatternEntries;
    std::vector<std::array<ElementAdPatternEntry, 81>> inflationTrianglePatternEntries;
    std::shared_ptr<casadi::Function> beamResidualFunction;
    std::shared_ptr<casadi::Function> beamHessianFunction;
    std::shared_ptr<casadi::Function> lineResidualFunction;
    std::shared_ptr<casadi::Function> lineHessianFunction;
    std::shared_ptr<casadi::Function> membraneResidualFunction;
    std::shared_ptr<casadi::Function> membraneHessianFunction;
    std::shared_ptr<casadi::Function> inflationTriangleResidualFunction;
    std::shared_ptr<casadi::Function> inflationTriangleHessianFunction;
    // Worker-thread count for the (dominant) element Hessian assembly; 1 = serial.
    int elementAdThreadCount = 1;
};

struct SparseJacobianAssemblyCache {
    gt::math::SparseMatrix patternMatrix;
    std::vector<int> globalNonzeroValueIndices;
};

bool elementAdDisabledByEnvironment() {
    const char* value = std::getenv("GT_DISABLE_ELEMENT_AD");
    if (value == nullptr) {
        return false;
    }
    const std::string text(value);
    return text == "1" || text == "true" || text == "TRUE" || text == "on" || text == "ON";
}

bool sparsePatternCacheDisabledByEnvironment() {
    const char* value = std::getenv("GT_DISABLE_SPARSE_PATTERN_CACHE");
    if (value == nullptr) {
        return false;
    }
    const std::string text(value);
    return text == "1" || text == "true" || text == "TRUE" || text == "on" || text == "ON";
}

// Below this element count, thread-spawn + per-thread buffer reduction overhead
// outweighs the parallel speedup, so the serial path is used instead.
constexpr int kElementAdThreadThreshold = 512;

// Resolves the worker-thread count for element Hessian assembly.
// GT_ELEMENT_AD_THREADS overrides; 0 or 1 disables threading.  Defaults to the
// hardware concurrency, capped to keep per-call thread spawn overhead bounded.
int resolveElementAdThreadCount() {
    const char* value = std::getenv("GT_ELEMENT_AD_THREADS");
    if (value != nullptr) {
        const int parsed = std::atoi(value);
        return parsed >= 1 ? parsed : 1;
    }
    unsigned int concurrency = std::thread::hardware_concurrency();
    if (concurrency == 0) {
        concurrency = 4;
    }
    return static_cast<int>(std::min<unsigned int>(concurrency, 16u));
}

casadi::SX lineLocalEnergyExpression(const casadi::SX& qe, const casadi::SX& params) {
    const casadi::SX elemType = params(0);
    const casadi::SX axialRigidity = params(1);
    const casadi::SX forceValue = params(2);
    const casadi::SX restLength = params(3);
    const casadi::SX p1 = concatVertical({qe(0), qe(1), qe(2)});
    const casadi::SX p2 = concatVertical({qe(3), qe(4), qe(5)});
    const casadi::SX currentLength = norm3(p2 - p1);
    const casadi::SX type0Energy = forceValue * currentLength;
    const casadi::SX deltaLength = currentLength - restLength;
    const casadi::SX type1Energy = 0.5 * axialRigidity / restLength * deltaLength * deltaLength;
    return casadi::SX::if_else(elemType < 0.5, type0Energy, type1Energy);
}

casadi::SX membraneLocalEnergyExpression(const casadi::SX& qe, const casadi::SX& params) {
    const casadi::SX elemType = params(0);
    const casadi::SX surfaceStiffness = params(1);
    const casadi::SX forceValue = params(2);
    const casadi::SX poissonRatio = params(3);
    const casadi::SX g11Ref = params(4);
    const casadi::SX g12Ref = params(5);
    const casadi::SX g22Ref = params(6);
    const casadi::SX smoothingArea = params(7);
    const casadi::SX materialModel = params(8);
    const casadi::SX E1h = params(9);
    const casadi::SX E2h = params(10);
    const casadi::SX G12h = params(11);
    const casadi::SX nu12 = params(12);
    const casadi::SX materialAngle = params(13);

    const casadi::SX p1 = concatVertical({qe(0), qe(1), qe(2)});
    const casadi::SX p2 = concatVertical({qe(3), qe(4), qe(5)});
    const casadi::SX p3 = concatVertical({qe(6), qe(7), qe(8)});
    const casadi::SX cross = cross3(p2 - p1, p3 - p1);
    const casadi::SX area = 0.5 * casadiSqrt(dot3(cross, cross) + 4.0 * smoothingArea * smoothingArea);
    const casadi::SX areaEnergy = forceValue * area;

    const casadi::SX d1 = p2 - p1, d2 = p3 - p1;
    const std::array<casadi::SX, 3> currentMetric{dot3(d1, d1), dot3(d1, d2), dot3(d2, d2)};
    const std::array<casadi::SX, 3> referenceMetric{g11Ref, g12Ref, g22Ref};
    const casadi::SX type1Energy = gt::analysis::membraneMaterialEnergy<casadi::SX>(
        currentMetric, referenceMetric, surfaceStiffness, surfaceStiffness,
        surfaceStiffness / (2.0 * (1.0 + poissonRatio)), poissonRatio, casadi::SX(0));
    const casadi::SX orthotropicEnergy = gt::analysis::membraneMaterialEnergy<casadi::SX>(
        currentMetric, referenceMetric, E1h, E2h, G12h, nu12, materialAngle);
    const casadi::SX selectedType1Energy =
        casadi::SX::if_else(materialModel > 0.5, orthotropicEnergy, type1Energy);
    return casadi::SX::if_else(elemType < 0.5, areaEnergy, selectedType1Energy);
}

casadi::SX inflationTriangleLocalEnergyExpression(const casadi::SX& qe, const casadi::SX& params) {
    const casadi::SX p1 = concatVertical({qe(0), qe(1), qe(2)});
    const casadi::SX p2 = concatVertical({qe(3), qe(4), qe(5)});
    const casadi::SX p3 = concatVertical({qe(6), qe(7), qe(8)});
    return params(0) * triangleVolumeExpression(p1, p2, p3);
}

casadi::SX corotationalStraightBeamLocalEnergyExpression(const casadi::SX& qe,
                                                         const casadi::SX& params) {
    const casadi::SX L0 = params(0);
    gt::analysis::CorotationalBeamStiffness<casadi::SX> stiffness;
    stiffness.axialRestLength = L0 * (1.0 + params(15));
    stiffness.axial = params(1) / stiffness.axialRestLength;
    stiffness.torsion = params(2) / L0;
    stiffness.bendingY = params(3) * params(4) / L0;
    stiffness.bendingZ = params(3) * params(5) / L0;
    stiffness.factorY = params(16);
    stiffness.factorZ = params(17);
    casadi::SX referenceFrame = casadi::SX::zeros(3, 3);
    for (int col = 0; col < 3; ++col) {
        for (int row = 0; row < 3; ++row) {
            referenceFrame(row, col) = params(6 + 3 * col + row);
        }
    }
    return gt::analysis::corotationalBeamEnergy(concatVertical({qe(0), qe(1), qe(2)}),
                                                concatVertical({qe(6), qe(7), qe(8)}),
                                                beamNodeRotationIncrement(qe, 0),
                                                beamNodeRotationIncrement(qe, 6),
                                                referenceFrame,
                                                stiffness);
}

std::shared_ptr<casadi::Function> makeElementBeamResidualFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 12, 1);
    casadi::SX params = casadi::SX::sym("p", beamParameterCount, 1);
    const casadi::SX energy = corotationalStraightBeamLocalEnergyExpression(qe, params);
    const casadi::SX residual = casadi::SX::jacobian(energy, qe).T();
    return std::make_shared<casadi::Function>(
        "gtm_element_beam_residual",
        std::vector<casadi::SX>{qe, params},
        std::vector<casadi::SX>{residual});
}

std::shared_ptr<casadi::Function> makeElementBeamHessianFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 12, 1);
    casadi::SX params = casadi::SX::sym("p", beamParameterCount, 1);
    const casadi::SX energy = corotationalStraightBeamLocalEnergyExpression(qe, params);
    const casadi::SX residual = casadi::SX::jacobian(energy, qe).T();
    const casadi::SX hessian = casadi::SX::jacobian(residual, qe);
    return std::make_shared<casadi::Function>(
        "gtm_element_beam_hessian",
        std::vector<casadi::SX>{qe, params},
        std::vector<casadi::SX>{hessian});
}

std::shared_ptr<casadi::Function> makeElementLineResidualFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 6, 1);
    casadi::SX params = casadi::SX::sym("p", 4, 1);
    const casadi::SX energy = lineLocalEnergyExpression(qe, params);
    const casadi::SX residual = casadi::SX::jacobian(energy, qe).T();
    return std::make_shared<casadi::Function>(
        "gtm_element_line_residual",
        std::vector<casadi::SX>{qe, params},
        std::vector<casadi::SX>{residual});
}

std::shared_ptr<casadi::Function> makeElementLineHessianFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 6, 1);
    casadi::SX params = casadi::SX::sym("p", 4, 1);
    const casadi::SX energy = lineLocalEnergyExpression(qe, params);
    const casadi::SX residual = casadi::SX::jacobian(energy, qe).T();
    const casadi::SX hessian = casadi::SX::jacobian(residual, qe);
    return std::make_shared<casadi::Function>(
        "gtm_element_line_hessian",
        std::vector<casadi::SX>{qe, params},
        std::vector<casadi::SX>{hessian});
}

std::shared_ptr<casadi::Function> makeElementMembraneResidualFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 9, 1);
    casadi::SX params = casadi::SX::sym("p", 14, 1);
    const casadi::SX energy = membraneLocalEnergyExpression(qe, params);
    const casadi::SX residual = casadi::SX::jacobian(energy, qe).T();
    return std::make_shared<casadi::Function>(
        "gtm_element_membrane_residual",
        std::vector<casadi::SX>{qe, params},
        std::vector<casadi::SX>{residual});
}

std::shared_ptr<casadi::Function> makeElementMembraneHessianFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 9, 1);
    casadi::SX params = casadi::SX::sym("p", 14, 1);
    const casadi::SX energy = membraneLocalEnergyExpression(qe, params);
    const casadi::SX residual = casadi::SX::jacobian(energy, qe).T();
    const casadi::SX hessian = casadi::SX::jacobian(residual, qe);
    return std::make_shared<casadi::Function>(
        "gtm_element_membrane_hessian",
        std::vector<casadi::SX>{qe, params},
        std::vector<casadi::SX>{hessian});
}

std::shared_ptr<casadi::Function> makeElementInflationTriangleResidualFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 9, 1);
    casadi::SX params = casadi::SX::sym("p", 1, 1);
    const casadi::SX energy = inflationTriangleLocalEnergyExpression(qe, params);
    const casadi::SX residual = casadi::SX::jacobian(energy, qe).T();
    return std::make_shared<casadi::Function>(
        "gtm_element_inflation_triangle_residual",
        std::vector<casadi::SX>{qe, params},
        std::vector<casadi::SX>{residual});
}

std::shared_ptr<casadi::Function> makeElementInflationTriangleHessianFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 9, 1);
    casadi::SX params = casadi::SX::sym("p", 1, 1);
    const casadi::SX energy = inflationTriangleLocalEnergyExpression(qe, params);
    const casadi::SX residual = casadi::SX::jacobian(energy, qe).T();
    const casadi::SX hessian = casadi::SX::jacobian(residual, qe);
    return std::make_shared<casadi::Function>(
        "gtm_element_inflation_triangle_hessian",
        std::vector<casadi::SX>{qe, params},
        std::vector<casadi::SX>{hessian});
}

casadi::DM gatherLocalBeamDm(const Vector& xValue, const std::array<int, 12>& globalDofs) {
    casadi::DM local = casadi::DM::zeros(12, 1);
    for (int idx = 0; idx < 12; ++idx) {
        local(idx) = xValue(globalDofs[static_cast<std::size_t>(idx)]);
    }
    return local;
}

casadi::DM gatherLocalLineDm(const Vector& xValue, const std::array<int, 6>& globalDofs) {
    casadi::DM local = casadi::DM::zeros(6, 1);
    for (int idx = 0; idx < 6; ++idx) {
        local(idx) = xValue(globalDofs[static_cast<std::size_t>(idx)]);
    }
    return local;
}

casadi::DM gatherLocalMembraneDm(const Vector& xValue, const std::array<int, 9>& globalDofs) {
    casadi::DM local = casadi::DM::zeros(9, 1);
    for (int idx = 0; idx < 9; ++idx) {
        local(idx) = xValue(globalDofs[static_cast<std::size_t>(idx)]);
    }
    return local;
}

casadi::DM gatherLocalInflationTriangleDm(const Vector& xValue, const std::array<int, 9>& globalDofs) {
    return gatherLocalMembraneDm(xValue, globalDofs);
}

casadi::DM arrayToDm(const BeamParameters& values) {
    casadi::DM result = casadi::DM::zeros(beamParameterCount, 1);
    for (int idx = 0; idx < beamParameterCount; ++idx) {
        result(idx) = values[static_cast<std::size_t>(idx)];
    }
    return result;
}

casadi::DM lineArrayToDm(const std::array<double, 4>& values) {
    casadi::DM result = casadi::DM::zeros(4, 1);
    for (int idx = 0; idx < 4; ++idx) {
        result(idx) = values[static_cast<std::size_t>(idx)];
    }
    return result;
}

casadi::DM membraneArrayToDm(const std::array<double, 14>& values) {
    casadi::DM result = casadi::DM::zeros(14, 1);
    for (int idx = 0; idx < 14; ++idx) {
        result(idx) = values[static_cast<std::size_t>(idx)];
    }
    return result;
}

casadi::DM scalarToDm(double value) {
    casadi::DM result = casadi::DM::zeros(1, 1);
    result(0) = value;
    return result;
}

BeamParameters elementBeamParameters(const gt::analysis::BeamElementRecord& beamElement) {
    BeamParameters params{};
    params[0] = beamElement.referenceLength;
    params[1] = beamElement.axialRigidity;
    params[2] = beamElement.torsionalRigidity;
    params[3] = beamElement.elasticModulus;
    params[4] = beamElement.inertiaY;
    params[5] = beamElement.inertiaZ;

    const gt::math::Matrix3 triad = gt::analysis::beamReferenceTriad(beamElement);
    for (int col = 0; col < 3; ++col) {
        for (int row = 0; row < 3; ++row) {
            params[static_cast<std::size_t>(6 + 3 * col + row)] = triad(row, col);
        }
    }
    params[15] = beamElement.thermalStrain;
    const auto stiffness = gt::analysis::corotationalBeamStiffness(beamElement);
    params[16] = stiffness.factorY;
    params[17] = stiffness.factorZ;
    return params;
}

std::array<ElementAdPatternEntry, 144> makeBeamPatternEntries(
    const ElementAdBeamFunction& beamFunction,
    const std::unordered_map<std::uint64_t, int>& valueIndexByKey) {
    std::array<ElementAdPatternEntry, 144> entries{};
    for (int localRow = 0; localRow < 12; ++localRow) {
        const int globalRow = beamFunction.globalDofs[static_cast<std::size_t>(localRow)];
        for (int localCol = 0; localCol < 12; ++localCol) {
            const int globalCol = beamFunction.globalDofs[static_cast<std::size_t>(localCol)];
            ElementAdPatternEntry entry;
            entry.localRow = localRow;
            entry.localCol = localCol;
            const auto found = valueIndexByKey.find(sparsePatternKey(globalRow, globalCol));
            entry.valueIndex = found == valueIndexByKey.end() ? -1 : found->second;
            entries[static_cast<std::size_t>(12 * localRow + localCol)] = entry;
        }
    }
    return entries;
}

std::array<ElementAdPatternEntry, 36> makeLinePatternEntries(
    const ElementAdLineFunction& lineFunction,
    const std::unordered_map<std::uint64_t, int>& valueIndexByKey) {
    std::array<ElementAdPatternEntry, 36> entries{};
    for (int localRow = 0; localRow < 6; ++localRow) {
        const int globalRow = lineFunction.globalDofs[static_cast<std::size_t>(localRow)];
        for (int localCol = 0; localCol < 6; ++localCol) {
            const int globalCol = lineFunction.globalDofs[static_cast<std::size_t>(localCol)];
            ElementAdPatternEntry entry;
            entry.localRow = localRow;
            entry.localCol = localCol;
            const auto found = valueIndexByKey.find(sparsePatternKey(globalRow, globalCol));
            entry.valueIndex = found == valueIndexByKey.end() ? -1 : found->second;
            entries[static_cast<std::size_t>(6 * localRow + localCol)] = entry;
        }
    }
    return entries;
}

std::array<ElementAdPatternEntry, 81> makeMembranePatternEntries(
    const ElementAdMembraneFunction& membraneFunction,
    const std::unordered_map<std::uint64_t, int>& valueIndexByKey) {
    std::array<ElementAdPatternEntry, 81> entries{};
    for (int localRow = 0; localRow < 9; ++localRow) {
        const int globalRow = membraneFunction.globalDofs[static_cast<std::size_t>(localRow)];
        for (int localCol = 0; localCol < 9; ++localCol) {
            const int globalCol = membraneFunction.globalDofs[static_cast<std::size_t>(localCol)];
            ElementAdPatternEntry entry;
            entry.localRow = localRow;
            entry.localCol = localCol;
            const auto found = valueIndexByKey.find(sparsePatternKey(globalRow, globalCol));
            entry.valueIndex = found == valueIndexByKey.end() ? -1 : found->second;
            entries[static_cast<std::size_t>(9 * localRow + localCol)] = entry;
        }
    }
    return entries;
}

std::array<ElementAdPatternEntry, 81> makeInflationTrianglePatternEntries(
    const ElementAdInflationTriangleFunction& triangleFunction,
    const std::unordered_map<std::uint64_t, int>& valueIndexByKey) {
    std::array<ElementAdPatternEntry, 81> entries{};
    for (int localRow = 0; localRow < 9; ++localRow) {
        const int globalRow = triangleFunction.globalDofs[static_cast<std::size_t>(localRow)];
        for (int localCol = 0; localCol < 9; ++localCol) {
            const int globalCol = triangleFunction.globalDofs[static_cast<std::size_t>(localCol)];
            ElementAdPatternEntry entry;
            entry.localRow = localRow;
            entry.localCol = localCol;
            const auto found = valueIndexByKey.find(sparsePatternKey(globalRow, globalCol));
            entry.valueIndex = found == valueIndexByKey.end() ? -1 : found->second;
            entries[static_cast<std::size_t>(9 * localRow + localCol)] = entry;
        }
    }
    return entries;
}

void buildElementAdPatternEntries(
    ElementAdSystemData* data,
    const std::unordered_map<std::uint64_t, int>& valueIndexByKey) {
    if (data == nullptr) {
        return;
    }
    data->beamPatternEntries.clear();
    data->beamPatternEntries.reserve(data->beamFunctions.size());
    for (const ElementAdBeamFunction& beamFunction : data->beamFunctions) {
        data->beamPatternEntries.push_back(makeBeamPatternEntries(beamFunction, valueIndexByKey));
    }

    data->linePatternEntries.clear();
    data->linePatternEntries.reserve(data->lineFunctions.size());
    for (const ElementAdLineFunction& lineFunction : data->lineFunctions) {
        data->linePatternEntries.push_back(makeLinePatternEntries(lineFunction, valueIndexByKey));
    }

    data->membranePatternEntries.clear();
    data->membranePatternEntries.reserve(data->membraneFunctions.size());
    for (const ElementAdMembraneFunction& membraneFunction : data->membraneFunctions) {
        data->membranePatternEntries.push_back(makeMembranePatternEntries(membraneFunction, valueIndexByKey));
    }

    data->inflationTrianglePatternEntries.clear();
    data->inflationTrianglePatternEntries.reserve(data->inflationTriangleFunctions.size());
    for (const ElementAdInflationTriangleFunction& triangleFunction : data->inflationTriangleFunctions) {
        data->inflationTrianglePatternEntries.push_back(
            makeInflationTrianglePatternEntries(triangleFunction, valueIndexByKey));
    }
}

SparseJacobianAssemblyCache makeSparseJacobianAssemblyCache(const casadi::Sparsity& globalJacobianSparsity,
                                                            ElementAdSystemData* data,
                                                            int unknownNumber) {
    std::vector<gt::math::Triplet> patternTriplets = sparsityToUnitTriplets(globalJacobianSparsity);
    if (data != nullptr) {
        patternTriplets.reserve(patternTriplets.size()
                                + data->beamFunctions.size() * 144
                                + data->lineFunctions.size() * 36
                                + data->membraneFunctions.size() * 81
                                + data->inflationTriangleFunctions.size() * 81);
        for (const ElementAdBeamFunction& beamFunction : data->beamFunctions) {
            addDenseBlockPatternTriplets(
                std::vector<int>(beamFunction.globalDofs.begin(), beamFunction.globalDofs.end()),
                &patternTriplets);
        }
        for (const ElementAdLineFunction& lineFunction : data->lineFunctions) {
            addDenseBlockPatternTriplets(
                std::vector<int>(lineFunction.globalDofs.begin(), lineFunction.globalDofs.end()),
                &patternTriplets);
        }
        for (const ElementAdMembraneFunction& membraneFunction : data->membraneFunctions) {
            addDenseBlockPatternTriplets(
                std::vector<int>(membraneFunction.globalDofs.begin(), membraneFunction.globalDofs.end()),
                &patternTriplets);
        }
        for (const ElementAdInflationTriangleFunction& triangleFunction : data->inflationTriangleFunctions) {
            addDenseBlockPatternTriplets(
                std::vector<int>(triangleFunction.globalDofs.begin(), triangleFunction.globalDofs.end()),
                &patternTriplets);
        }
    }

    SparseJacobianAssemblyCache cache;
    cache.patternMatrix.resize(unknownNumber, unknownNumber);
    cache.patternMatrix.setFromTriplets(patternTriplets.begin(), patternTriplets.end());
    cache.patternMatrix.makeCompressed();
    if (cache.patternMatrix.valuePtr() != nullptr) {
        std::fill(cache.patternMatrix.valuePtr(),
                  cache.patternMatrix.valuePtr() + cache.patternMatrix.nonZeros(),
                  0.0);
    }

    const auto valueIndexByKey = sparseValueIndexMap(cache.patternMatrix);
    cache.globalNonzeroValueIndices.reserve(static_cast<std::size_t>(globalJacobianSparsity.nnz()));
    const std::vector<casadi_int> colind = globalJacobianSparsity.get_colind();
    const std::vector<casadi_int> rows = globalJacobianSparsity.get_row();
    if (colind.size() == static_cast<std::size_t>(globalJacobianSparsity.size2() + 1)
        && rows.size() == static_cast<std::size_t>(globalJacobianSparsity.nnz())) {
        for (casadi_int col = 0; col < globalJacobianSparsity.size2(); ++col) {
            const casadi_int begin = colind[static_cast<std::size_t>(col)];
            const casadi_int end = colind[static_cast<std::size_t>(col + 1)];
            for (casadi_int nz = begin; nz < end; ++nz) {
                if (nz < 0 || nz >= static_cast<casadi_int>(rows.size())) {
                    continue;
                }
                const casadi_int row = rows[static_cast<std::size_t>(nz)];
                const auto found = valueIndexByKey.find(sparsePatternKey(static_cast<int>(row),
                                                                          static_cast<int>(col)));
                cache.globalNonzeroValueIndices.push_back(found == valueIndexByKey.end() ? -1 : found->second);
            }
        }
    }

    buildElementAdPatternEntries(data, valueIndexByKey);
    return cache;
}

bool validBeamElementForElementAd(const gt::analysis::BeamElementRecord& beamElement) {
    return beamElement.startBaseIndex >= 0
           && beamElement.endBaseIndex >= 0
           && !beamElement.startUsesRigidBodyKinematics
           && !beamElement.endUsesRigidBodyKinematics
           && beamElement.startSolverNodeId > 0
           && beamElement.endSolverNodeId > 0
           && beamElement.referenceLength > 1.0e-12
           && (1.0 + beamElement.thermalStrain) > 1.0e-12
           && beamElement.axialRigidity > 0.0;
}

int lineBodyRowCount(const SolverTables& tables) {
    return tables.elementTable.rows() - static_cast<int>(tables.lineElementIds.size());
}

bool makeElementAdLineFunction(const SolverTables& tables,
                               const FreeSingleNodeRecordIndex& freeNodes,
                               int row,
                               ElementAdLineFunction* function) {
    if (function == nullptr || row < 0 || row >= tables.elementTable.rows()) {
        return false;
    }
    const std::vector<int> nodeSequence = getNodeSequence(tables.elementTable, row);
    if (nodeSequence.size() != 2) {
        return false;
    }
    const BodyRecord* startRecord = freeNodes.find(nodeSequence[0]);
    const BodyRecord* endRecord = freeNodes.find(nodeSequence[1]);
    if (startRecord == nullptr || endRecord == nullptr) {
        return false;
    }

    for (int idx = 0; idx < 3; ++idx) {
        function->globalDofs[static_cast<std::size_t>(idx)] = startRecord->baseIndex + idx;
        function->globalDofs[static_cast<std::size_t>(3 + idx)] = endRecord->baseIndex + idx;
    }
    function->parameters[0] = tables.elementTable(row, 1);
    function->parameters[1] = tables.elementTable(row, 2);
    function->parameters[2] = tables.elementTable(row, 3);
    function->parameters[3] = tables.elementTable(row, 4);
    function->elementTableRow = row;

    const int elemType = static_cast<int>(std::llround(function->parameters[0]));
    if (elemType == 1
        && !(function->parameters[1] > 0.0 && function->parameters[3] > 0.0)) {
        return false;
    }
    if (elemType == 0 && !(function->parameters[3] > 0.0)) {
        function->parameters[3] = 1.0;
    }
    function->parameterDm = lineArrayToDm(function->parameters);
    return elemType == 0 || elemType == 1;
}

bool makeElementAdMembraneFunction(const SolverTables& tables,
                                   const FreeSingleNodeRecordIndex& freeNodes,
                                   int row,
                                   ElementAdMembraneFunction* function) {
    if (function == nullptr
        || row < 0
        || row >= tables.membraneTable.rows()
        || tables.membraneTable.cols() < 11) {
        return false;
    }

    const int elemType = static_cast<int>(std::llround(tables.membraneTable(row, 1)));
    if (!(elemType == 0 || elemType == 1)) {
        return false;
    }

    std::array<const BodyRecord*, 3> records{};
    for (int idx = 0; idx < 3; ++idx) {
        const int solverNodeId =
            static_cast<int>(std::llround(tables.membraneTable(row, 8 + idx)));
        records[static_cast<std::size_t>(idx)] = freeNodes.find(solverNodeId);
        if (records[static_cast<std::size_t>(idx)] == nullptr) {
            return false;
        }
    }

    const double surfaceStiffness = tables.membraneTable(row, 2);
    const double poissonRatio = std::clamp(tables.membraneTable(row, 4), -0.49, 0.49);
    double g11Ref = tables.membraneTable(row, 5);
    double g12Ref = tables.membraneTable(row, 6);
    double g22Ref = tables.membraneTable(row, 7);
    const double detRef = g11Ref * g22Ref - g12Ref * g12Ref;
    if (elemType == 1 && !(surfaceStiffness > 0.0 && detRef > 1.0e-12)) {
        return false;
    }
    if (elemType == 0 && !(detRef > 1.0e-12)) {
        g11Ref = 1.0;
        g12Ref = 0.0;
        g22Ref = 1.0;
    }

    for (int nodeIdx = 0; nodeIdx < 3; ++nodeIdx) {
        for (int dof = 0; dof < 3; ++dof) {
            function->globalDofs[static_cast<std::size_t>(3 * nodeIdx + dof)] =
                records[static_cast<std::size_t>(nodeIdx)]->baseIndex + dof;
        }
    }
    function->parameters[0] = static_cast<double>(elemType);
    function->parameters[1] = surfaceStiffness;
    function->parameters[2] = tables.membraneTable(row, 3);
    function->parameters[3] = poissonRatio;
    function->parameters[4] = g11Ref;
    function->parameters[5] = g12Ref;
    function->parameters[6] = g22Ref;
    function->parameters[7] = elemType == 0 ? tables.membraneAreaSmoothing : 0.0;
    const bool orthotropic =
        tables.membraneTable.cols() >= kMembraneTableColumnCount
        && std::llround(tables.membraneTable(row, kMembraneTableMaterialModelColumn)) == 1;
    function->parameters[8] = orthotropic ? 1.0 : 0.0;
    function->parameters[9] =
        orthotropic ? tables.membraneTable(row, kMembraneTableE1hColumn) : std::max(surfaceStiffness, 1.0);
    function->parameters[10] =
        orthotropic ? tables.membraneTable(row, kMembraneTableE2hColumn) : std::max(surfaceStiffness, 1.0);
    function->parameters[11] =
        orthotropic
            ? tables.membraneTable(row, kMembraneTableG12hColumn)
            : std::max(surfaceStiffness / (2.0 * (1.0 + poissonRatio)), 1.0);
    function->parameters[12] =
        orthotropic ? tables.membraneTable(row, kMembraneTableNu12Column) : poissonRatio;
    function->parameters[13] =
        orthotropic ? tables.membraneTable(row, kMembraneTableMaterialAngleColumn) : 0.0;
    function->parameterDm = membraneArrayToDm(function->parameters);
    return true;
}

bool makeElementAdInflationTriangleFunction(const FreeSingleNodeRecordIndex& freeNodes,
                                            const std::array<int, 3>& triangle,
                                            double pressureCoefficient,
                                            ElementAdInflationTriangleFunction* function) {
    if (function == nullptr || !std::isfinite(pressureCoefficient)) {
        return false;
    }

    for (int nodeIdx = 0; nodeIdx < 3; ++nodeIdx) {
        const int solverNodeId = triangle[static_cast<std::size_t>(nodeIdx)];
        const BodyRecord* record = freeNodes.find(solverNodeId);
        if (record == nullptr || record->baseIndex < 0) {
            return false;
        }
        for (int dof = 0; dof < 3; ++dof) {
            function->globalDofs[static_cast<std::size_t>(3 * nodeIdx + dof)] =
                record->baseIndex + dof;
        }
    }
    function->pressureCoefficient = pressureCoefficient;
    function->parameterDm = scalarToDm(pressureCoefficient);
    return true;
}

bool addElementAdInflationLoad(const FreeSingleNodeRecordIndex& freeNodes,
                               const InflationLoadRecord& record,
                               ElementAdSystemData* data) {
    if (data == nullptr
        || record.pressureMode != gt::analysis::InflationPressureMode::ConstantPressure
        || !std::isfinite(record.initialGaugePressure)
        || !std::isfinite(record.directionSign)) {
        return false;
    }

    std::vector<ElementAdInflationTriangleFunction> functions;
    functions.reserve(record.membraneTriangles.size() + record.capTriangles.size());
    const double pressureCoefficient = -record.directionSign * record.initialGaugePressure;
    auto appendTriangle = [&](const std::array<int, 3>& triangle) {
        ElementAdInflationTriangleFunction function;
        if (!makeElementAdInflationTriangleFunction(freeNodes, triangle, pressureCoefficient, &function)) {
            return false;
        }
        functions.push_back(std::move(function));
        return true;
    };
    for (const auto& triangle : record.membraneTriangles) {
        if (!appendTriangle(triangle)) {
            return false;
        }
    }
    for (const auto& triangle : record.capTriangles) {
        if (!appendTriangle(triangle)) {
            return false;
        }
    }
    if (functions.empty()) {
        return false;
    }
    data->inflationTriangleFunctions.insert(data->inflationTriangleFunctions.end(),
                                            std::make_move_iterator(functions.begin()),
                                            std::make_move_iterator(functions.end()));
    return true;
}

struct ElementAdPlan {
    ElementAdSkipPlan skipPlan;
    ElementAdSystemData data;
    QString reason;
};

ElementAdPlan buildElementAdPlan(const SolverTables& tables,
                                 int dofNumber,
                                 int constraintNumber,
                                 int unknownNumber, const std::unordered_set<int>& tensionRows,
                                 bool differentiateLengths) {
    ElementAdPlan plan;
    if (elementAdDisabledByEnvironment()) {
        plan.reason = QStringLiteral("disabled_by_environment");
        return plan;
    }

    ElementAdSystemData& data = plan.data;
    data.dofNumber = dofNumber;
    data.constraintNumber = constraintNumber;
    data.unknownNumber = unknownNumber;
    const bool allBeamsValid =
        !tables.beamElementRecords.empty()
        && std::all_of(tables.beamElementRecords.begin(),
                       tables.beamElementRecords.end(),
                       validBeamElementForElementAd);
    if (allBeamsValid) {
        data.beamFunctions.reserve(tables.beamElementRecords.size());
        for (const auto& beamElement : tables.beamElementRecords) {
            ElementAdBeamFunction beamFunction;
            for (int idx = 0; idx < 6; ++idx) {
                beamFunction.globalDofs[static_cast<std::size_t>(idx)] = beamElement.startBaseIndex + idx;
                beamFunction.globalDofs[static_cast<std::size_t>(6 + idx)] = beamElement.endBaseIndex + idx;
            }
            beamFunction.parameters = elementBeamParameters(beamElement);
            beamFunction.parameterDm = arrayToDm(beamFunction.parameters);
            data.beamFunctions.push_back(std::move(beamFunction));
        }
        plan.skipPlan.skipBeams = true;
    }

    const FreeSingleNodeRecordIndex freeNodes(tables);
    const int bodyRowCount = lineBodyRowCount(tables);
    for (int lineIdx = 0; lineIdx < static_cast<int>(tables.lineElementIds.size()); ++lineIdx) {
        const int row = bodyRowCount + lineIdx;
        ElementAdLineFunction lineFunction;
        // The cross derivative dR/dL is assembled from the global graph.
        // Include ordinary two-point elastic cables there on gradient runs,
        // even when both endpoints would otherwise use element-local AD.
        if (!differentiateLengths && !tensionRows.contains(row) && !tables.axialSprings.contains(lineIdx) &&
            makeElementAdLineFunction(tables, freeNodes, row, &lineFunction)) {
            data.lineFunctions.push_back(std::move(lineFunction));
            plan.skipPlan.lineRows.insert(row);
        }
    }

    for (int row = 0; row < tables.membraneTable.rows(); ++row) {
        ElementAdMembraneFunction membraneFunction;
        if (makeElementAdMembraneFunction(tables, freeNodes, row, &membraneFunction)) {
            data.membraneFunctions.push_back(std::move(membraneFunction));
            plan.skipPlan.membraneRows.insert(row);
        }
    }

    for (const InflationLoadRecord& record : tables.inflationLoadRecords) {
        if (addElementAdInflationLoad(freeNodes, record, &data)) {
            plan.skipPlan.inflationLoadIds.insert(record.id);
        }
    }

    if (data.beamFunctions.empty()
        && data.lineFunctions.empty()
        && data.membraneFunctions.empty()
        && data.inflationTriangleFunctions.empty()) {
        plan.reason = QStringLiteral("no_element_ad_terms");
        return plan;
    }

    data.beamResidualFunction = data.beamFunctions.empty() ? nullptr : makeElementBeamResidualFunction();
    data.beamHessianFunction = data.beamFunctions.empty() ? nullptr : makeElementBeamHessianFunction();
    data.lineResidualFunction = data.lineFunctions.empty() ? nullptr : makeElementLineResidualFunction();
    data.lineHessianFunction = data.lineFunctions.empty() ? nullptr : makeElementLineHessianFunction();
    data.membraneResidualFunction =
        data.membraneFunctions.empty() ? nullptr : makeElementMembraneResidualFunction();
    data.membraneHessianFunction =
        data.membraneFunctions.empty() ? nullptr : makeElementMembraneHessianFunction();
    data.inflationTriangleResidualFunction =
        data.inflationTriangleFunctions.empty() ? nullptr : makeElementInflationTriangleResidualFunction();
    data.inflationTriangleHessianFunction =
        data.inflationTriangleFunctions.empty() ? nullptr : makeElementInflationTriangleHessianFunction();

    data.elementAdThreadCount = resolveElementAdThreadCount();
    return plan;
}

bool elementAdFastCallDisabledByEnvironment() {
    const char* value = std::getenv("GT_DISABLE_ELEMENT_AD_FASTCALL");
    if (value == nullptr) {
        return false;
    }
    const std::string text(value);
    return text == "1" || text == "true" || text == "TRUE" || text == "on" || text == "ON";
}

// Evaluates a small per-element CasADi Function (residual gradient or local
// Hessian) for many elements without allocating a casadi::DM per call.  The
// numerical graph is identical to the casadi::DM calling convention used
// previously; only the invocation path changes.  Inputs are passed as raw
// contiguous doubles (the element DOFs gathered from x and the precomputed
// parameter array), and the output is scattered into a dense column-major
// buffer using the Function's output sparsity, reproducing the previous
// dmToVector/dmToMatrix behaviour bit-for-bit.  Set
// GT_DISABLE_ELEMENT_AD_FASTCALL=1 to fall back to the casadi::DM path; the
// independent GT_DISABLE_ELEMENT_AD switch (pure global CasADi AD) remains the
// gold correctness reference.
class ElementLocalEvaluator {
public:
    ElementLocalEvaluator(const casadi::Function& function,
                          int inputDim,
                          int parameterDim,
                          bool useBuffered)
        : function_(&function),
          inputDim_(inputDim),
          parameterDim_(parameterDim),
          useBuffered_(useBuffered) {
        const casadi::Sparsity outputSparsity = function.sparsity_out(0);
        rows_ = static_cast<int>(outputSparsity.size1());
        cols_ = static_cast<int>(outputSparsity.size2());
        if (useBuffered_) {
            arg_.assign(std::max<std::size_t>(function.sz_arg(), 2), nullptr);
            res_.assign(std::max<std::size_t>(function.sz_res(), 1), nullptr);
            iw_.assign(function.sz_iw(), 0);
            w_.assign(function.sz_w(), 0.0);
            outputColind_ = outputSparsity.get_colind();
            outputRow_ = outputSparsity.get_row();
            nonzeros_.assign(static_cast<std::size_t>(outputSparsity.nnz()), 0.0);
            mem_ = static_cast<int>(function.checkout());
        }
    }

    ~ElementLocalEvaluator() {
        if (useBuffered_ && function_ != nullptr && mem_ >= 0) {
            function_->release(mem_);
        }
    }

    ElementLocalEvaluator(const ElementLocalEvaluator&) = delete;
    ElementLocalEvaluator& operator=(const ElementLocalEvaluator&) = delete;

    int rows() const { return rows_; }
    int cols() const { return cols_; }

    // Fills `outputDense` (size rows()*cols(), column-major) with the function
    // value at the given local DOF / parameter buffers.
    void evaluate(const double* localDofs, const double* parameters, double* outputDense) {
        const std::size_t denseCount =
            static_cast<std::size_t>(rows_) * static_cast<std::size_t>(cols_);
        std::fill(outputDense, outputDense + denseCount, 0.0);

        if (useBuffered_) {
            arg_[0] = localDofs;
            arg_[1] = parameters;
            res_[0] = nonzeros_.data();
            (*function_)(arg_.data(), res_.data(), iw_.data(), w_.data(), mem_);
            for (int col = 0; col < cols_; ++col) {
                const casadi_int begin = outputColind_[static_cast<std::size_t>(col)];
                const casadi_int end = outputColind_[static_cast<std::size_t>(col + 1)];
                for (casadi_int nz = begin; nz < end; ++nz) {
                    const casadi_int row = outputRow_[static_cast<std::size_t>(nz)];
                    outputDense[static_cast<std::size_t>(col) * static_cast<std::size_t>(rows_)
                                + static_cast<std::size_t>(row)] =
                        nonzeros_[static_cast<std::size_t>(nz)];
                }
            }
            return;
        }

        // Fallback: original casadi::DM calling convention.
        casadi::DM localDm = casadi::DM::zeros(inputDim_, 1);
        for (int idx = 0; idx < inputDim_; ++idx) {
            localDm(idx) = localDofs[idx];
        }
        casadi::DM parameterDm = casadi::DM::zeros(parameterDim_, 1);
        for (int idx = 0; idx < parameterDim_; ++idx) {
            parameterDm(idx) = parameters[idx];
        }
        const std::vector<casadi::DM> outputs =
            (*function_)(std::vector<casadi::DM>{localDm, parameterDm});
        if (outputs.empty()) {
            return;
        }
        const casadi::DM& out = outputs.front();
        for (int col = 0; col < cols_; ++col) {
            for (int row = 0; row < rows_; ++row) {
                outputDense[static_cast<std::size_t>(col) * static_cast<std::size_t>(rows_)
                            + static_cast<std::size_t>(row)] =
                    static_cast<double>(out(row, col));
            }
        }
    }

private:
    const casadi::Function* function_;
    int inputDim_ = 0;
    int parameterDim_ = 0;
    bool useBuffered_ = true;
    int rows_ = 0;
    int cols_ = 0;
    int mem_ = -1;
    std::vector<const double*> arg_;
    std::vector<double*> res_;
    std::vector<casadi_int> iw_;
    std::vector<double> w_;
    std::vector<double> nonzeros_;
    std::vector<casadi_int> outputColind_;
    std::vector<casadi_int> outputRow_;
};

// Accumulates the residual contribution of one element type into `residual`
// via the serial buffered path.  N = element DOF count, M = parameter count,
// PARAM(el) yields a pointer to the element's M contiguous parameters.
// (Residual assembly is cheap relative to the Hessian, so it is not threaded.)
template <int N, int M, typename ElementT, typename ParamFn>
void assembleElementResidual(const std::vector<ElementT>& elements,
                             const std::shared_ptr<casadi::Function>& serialFunction,
                             bool useBuffered,
                             const Vector& xValue,
                             Vector* residual,
                             ParamFn parameterPointer) {
    if (elements.empty() || serialFunction == nullptr) {
        return;
    }
    ElementLocalEvaluator evaluator(*serialFunction, N, M, useBuffered);
    std::array<double, N> localDofs{};
    std::array<double, N> localResidual{};
    for (const ElementT& element : elements) {
        for (int idx = 0; idx < N; ++idx) {
            localDofs[static_cast<std::size_t>(idx)] =
                xValue(element.globalDofs[static_cast<std::size_t>(idx)]);
        }
        evaluator.evaluate(localDofs.data(), parameterPointer(element), localResidual.data());
        for (int idx = 0; idx < N; ++idx) {
            (*residual)(element.globalDofs[static_cast<std::size_t>(idx)]) +=
                localResidual[static_cast<std::size_t>(idx)];
        }
    }
}

// Evaluates the local Hessians of one element-type slice [begin, end) with a
// dedicated evaluator (its own checked-out CasADi memory, so parallel slices do
// not race) and scatters them into `values` through the precomputed pattern
// entries.  Column-major dense local Hessian: entry (row, col) at col*N + row.
template <int N, typename ElementT, std::size_t PE>
void runElementHessianSlice(const std::vector<ElementT>& elements,
                            const std::vector<std::array<ElementAdPatternEntry, PE>>& patternEntries,
                            ElementLocalEvaluator& evaluator,
                            const Vector& xValue,
                            int begin,
                            int end,
                            const std::function<const double*(const ElementT&)>& parameterPointer,
                            double* values) {
    std::array<double, N> localDofs{};
    std::array<double, static_cast<std::size_t>(N) * N> localHessian{};
    for (int e = begin; e < end; ++e) {
        const ElementT& element = elements[static_cast<std::size_t>(e)];
        for (int idx = 0; idx < N; ++idx) {
            localDofs[static_cast<std::size_t>(idx)] =
                xValue(element.globalDofs[static_cast<std::size_t>(idx)]);
        }
        evaluator.evaluate(localDofs.data(), parameterPointer(element), localHessian.data());
        if (static_cast<std::size_t>(e) >= patternEntries.size()) {
            continue;
        }
        for (const ElementAdPatternEntry& entry : patternEntries[static_cast<std::size_t>(e)]) {
            if (entry.valueIndex >= 0) {
                values[entry.valueIndex] +=
                    localHessian[static_cast<std::size_t>(entry.localCol) * N
                                 + static_cast<std::size_t>(entry.localRow)];
            }
        }
    }
}

// Accumulates the local Hessian contribution of one element type into the
// sparse Jacobian value array `values` (length `valueCount`).  When the element
// count is large enough, the work is split across `threadCount` worker threads,
// each accumulating into its own value buffer; the buffers are then reduced
// into `values`.  Numerically equivalent to the serial path up to summation
// order.
template <int N, int M, typename ElementT, std::size_t PE, typename ParamFn>
void assembleElementHessian(const std::vector<ElementT>& elements,
                            const std::vector<std::array<ElementAdPatternEntry, PE>>& patternEntries,
                            const std::shared_ptr<casadi::Function>& serialFunction,
                            int threadCount,
                            bool useBuffered,
                            const Vector& xValue,
                            double* values,
                            std::size_t valueCount,
                            ParamFn parameterPointer) {
    if (elements.empty() || serialFunction == nullptr) {
        return;
    }
    const int elementCount = static_cast<int>(elements.size());
    const std::function<const double*(const ElementT&)> paramFn = parameterPointer;

    const int effectiveThreads =
        (useBuffered && threadCount > 1 && elementCount >= kElementAdThreadThreshold)
            ? std::min(threadCount, elementCount)
            : 1;

    if (effectiveThreads <= 1) {
        ElementLocalEvaluator evaluator(*serialFunction, N, M, useBuffered);
        runElementHessianSlice<N>(elements, patternEntries, evaluator, xValue, 0, elementCount,
                                  paramFn, values);
        return;
    }

    // Pre-construct one evaluator per thread on this thread (CasADi checkout
    // serialized), then evaluate slices in parallel into per-thread buffers.
    std::vector<std::unique_ptr<ElementLocalEvaluator>> evaluators;
    std::vector<std::vector<double>> threadValues;
    evaluators.reserve(static_cast<std::size_t>(effectiveThreads));
    threadValues.reserve(static_cast<std::size_t>(effectiveThreads));
    for (int t = 0; t < effectiveThreads; ++t) {
        evaluators.push_back(std::make_unique<ElementLocalEvaluator>(*serialFunction, N, M, useBuffered));
        threadValues.emplace_back(valueCount, 0.0);
    }

    const int chunk = (elementCount + effectiveThreads - 1) / effectiveThreads;
    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(effectiveThreads - 1));
    for (int t = 0; t < effectiveThreads; ++t) {
        const int begin = t * chunk;
        const int end = std::min(elementCount, begin + chunk);
        if (begin >= end) {
            break;
        }
        auto task = [&, t, begin, end]() {
            runElementHessianSlice<N>(elements, patternEntries, *evaluators[static_cast<std::size_t>(t)],
                                      xValue, begin, end, paramFn, threadValues[static_cast<std::size_t>(t)].data());
        };
        if (t + 1 == effectiveThreads) {
            task();  // run the final slice on the calling thread
        } else {
            workers.emplace_back(std::move(task));
        }
    }
    for (std::thread& worker : workers) {
        worker.join();
    }

    for (int t = 0; t < effectiveThreads; ++t) {
        const double* source = threadValues[static_cast<std::size_t>(t)].data();
        for (std::size_t idx = 0; idx < valueCount; ++idx) {
            values[idx] += source[idx];
        }
    }
}

Vector evaluateElementAdResidual(const ElementAdSystemData& data, const Vector& xValue) {
    Vector residual = Vector::Zero(data.unknownNumber);
    const bool useBuffered = !elementAdFastCallDisabledByEnvironment();

    const auto arrayParameters = [](const auto& element) { return element.parameters.data(); };
    const auto pressureParameter =
        [](const ElementAdInflationTriangleFunction& element) { return &element.pressureCoefficient; };

    assembleElementResidual<12, beamParameterCount>(data.beamFunctions, data.beamResidualFunction,
                                    useBuffered, xValue, &residual, arrayParameters);
    assembleElementResidual<6, 4>(data.lineFunctions, data.lineResidualFunction,
                                  useBuffered, xValue, &residual, arrayParameters);
    assembleElementResidual<9, 14>(data.membraneFunctions, data.membraneResidualFunction,
                                   useBuffered, xValue, &residual, arrayParameters);
    assembleElementResidual<9, 1>(data.inflationTriangleFunctions, data.inflationTriangleResidualFunction,
                                  useBuffered, xValue, &residual, pressureParameter);

    return residual;
}

void addElementAdSparseJacobianValues(const ElementAdSystemData& data,
                                      const Vector& xValue,
                                      gt::math::SparseMatrix* jacobian) {
    if (jacobian == nullptr || jacobian->valuePtr() == nullptr) {
        return;
    }
    double* values = jacobian->valuePtr();
    const std::size_t valueCount = static_cast<std::size_t>(jacobian->nonZeros());
    const bool useBuffered = !elementAdFastCallDisabledByEnvironment();
    const int threads = data.elementAdThreadCount;

    const auto arrayParameters = [](const auto& element) { return element.parameters.data(); };
    const auto pressureParameter =
        [](const ElementAdInflationTriangleFunction& element) { return &element.pressureCoefficient; };

    // Column-major dense local Hessian: entry (row, col) lives at col * N + row.
    // Beams dominate, so they are threaded; the smaller types stay serial.
    assembleElementHessian<12, beamParameterCount>(data.beamFunctions, data.beamPatternEntries, data.beamHessianFunction,
                                   threads, useBuffered, xValue, values, valueCount, arrayParameters);
    assembleElementHessian<6, 4>(data.lineFunctions, data.linePatternEntries, data.lineHessianFunction,
                                 threads, useBuffered, xValue, values, valueCount, arrayParameters);
    assembleElementHessian<9, 14>(data.membraneFunctions, data.membranePatternEntries,
                                  data.membraneHessianFunction, threads, useBuffered, xValue, values,
                                  valueCount, arrayParameters);
    assembleElementHessian<9, 1>(data.inflationTriangleFunctions, data.inflationTrianglePatternEntries,
                                 data.inflationTriangleHessianFunction, threads, useBuffered, xValue, values,
                                 valueCount, pressureParameter);
}

gt::math::SparseMatrix evaluateElementAdSparseJacobian(const ElementAdSystemData& data,
                                                       const Vector& xValue) {
    std::vector<gt::math::Triplet> patternTriplets;
    patternTriplets.reserve(data.beamFunctions.size() * 144
                            + data.lineFunctions.size() * 36
                            + data.membraneFunctions.size() * 81
                            + data.inflationTriangleFunctions.size() * 81);
    for (const ElementAdBeamFunction& beamFunction : data.beamFunctions) {
        addDenseBlockPatternTriplets(
            std::vector<int>(beamFunction.globalDofs.begin(), beamFunction.globalDofs.end()),
            &patternTriplets);
    }
    for (const ElementAdLineFunction& lineFunction : data.lineFunctions) {
        addDenseBlockPatternTriplets(
            std::vector<int>(lineFunction.globalDofs.begin(), lineFunction.globalDofs.end()),
            &patternTriplets);
    }
    for (const ElementAdMembraneFunction& membraneFunction : data.membraneFunctions) {
        addDenseBlockPatternTriplets(
            std::vector<int>(membraneFunction.globalDofs.begin(), membraneFunction.globalDofs.end()),
            &patternTriplets);
    }
    for (const ElementAdInflationTriangleFunction& triangleFunction : data.inflationTriangleFunctions) {
        addDenseBlockPatternTriplets(
            std::vector<int>(triangleFunction.globalDofs.begin(), triangleFunction.globalDofs.end()),
            &patternTriplets);
    }
    gt::math::SparseMatrix jacobian(data.unknownNumber, data.unknownNumber);
    jacobian.setFromTriplets(patternTriplets.begin(), patternTriplets.end());
    jacobian.makeCompressed();
    if (jacobian.valuePtr() != nullptr) {
        std::fill(jacobian.valuePtr(), jacobian.valuePtr() + jacobian.nonZeros(), 0.0);
    }
    auto dataCopy = data;
    buildElementAdPatternEntries(&dataCopy, sparseValueIndexMap(jacobian));
    addElementAdSparseJacobianValues(dataCopy, xValue, &jacobian);
    return jacobian;
}

gt::math::SparseMatrix evaluateCachedSparseJacobian(
    const SparseJacobianAssemblyCache& cache,
    const casadi::DM& globalJacobian,
    const std::shared_ptr<ElementAdSystemData>& elementData,
    const Vector& xValue) {
    gt::math::SparseMatrix result = cache.patternMatrix;
    if (result.valuePtr() != nullptr) {
        std::fill(result.valuePtr(), result.valuePtr() + result.nonZeros(), 0.0);
    }

    const std::vector<double> globalValues = globalJacobian.get_nonzeros();
    const std::size_t copyCount =
        std::min(globalValues.size(), cache.globalNonzeroValueIndices.size());
    double* values = result.valuePtr();
    if (values != nullptr) {
        for (std::size_t idx = 0; idx < copyCount; ++idx) {
            const int valueIndex = cache.globalNonzeroValueIndices[idx];
            if (valueIndex >= 0) {
                values[valueIndex] += globalValues[idx];
            }
        }
    }

    if (elementData) {
        addElementAdSparseJacobianValues(*elementData, xValue, &result);
    }
    return result;
}

Matrix evaluateElementAdDenseJacobian(const ElementAdSystemData& data, const Vector& xValue) {
    return Matrix(evaluateElementAdSparseJacobian(data, xValue));
}

void addSparseMatrix(gt::math::SparseMatrix* target, const gt::math::SparseMatrix& addend) {
    if (target == nullptr) {
        return;
    }
    if (target->rows() == 0 && target->cols() == 0) {
        *target = addend;
        return;
    }
    *target = (*target + addend).eval();
    target->makeCompressed();
}

QString elementAdBackendReason(const ElementAdPlan& plan) {
    if (!plan.reason.isEmpty()) {
        return plan.reason;
    }
    return QStringLiteral("beams=%1;lines=%2;membranes=%3;inflation_triangles=%4")
        .arg(static_cast<int>(plan.data.beamFunctions.size()))
        .arg(static_cast<int>(plan.data.lineFunctions.size()))
        .arg(static_cast<int>(plan.data.membraneFunctions.size()))
        .arg(static_cast<int>(plan.data.inflationTriangleFunctions.size()));
}

} // namespace

namespace gt::analysis {

// Use exactly the same reference, axis order and signed coordinates as the
// joint springs. An ordinary support may supply the fixed side of a hinge.
casadi::SX jointMotorCoordinate(const SolverTables& tables, const gt::model::MotorChannel& channel,
                                const casadi::SX& q, const casadi::SX& coords) {
    using casadi::SX;
    const auto& ids = channel.solverIds;
    const auto& axis = channel.motor.axis;
    const bool ball = axis == "x" || axis == "y" || axis == "z";
    if (ids.size() < (ball ? 2u : 4u))
        throw std::invalid_argument("Missing motor anchors.");
    const int a = ids[0] - 1, b = ids[ball ? 1 : 2] - 1;
    if (!ball &&
        (initialCoordForSolverNode(tables, ids[1]) - initialCoordForSolverNode(tables, ids[0])).norm() < 1.e-10)
        throw std::invalid_argument("Motor axis endpoints must be distinct.");
    if (axis == "translation")
        return jointSlide(tables, coords, a, ids[1] - 1, b);
    const auto supported = [&](int id) {
        int mask = 0;
        const auto& c = tables.constraintTable;
        for (int row = 0; row < c.rows(); ++row)
            if (c(row, 1) == 1 && c(row, 2) == id) {
                for (int k = 0; k < 3; k++)
                    if (c(row, 3) == k + 1)
                        mask |= 1 << k;
            }
        return mask == 7;
    };
    auto rotation = [&](int index) {
        for (const auto& body : tables.bodyRecords) {
            const auto& nodes = body.solverNodeIds;
            if (std::find(nodes.begin(), nodes.end(), ids[index]) == nodes.end())
                continue;
            if ((body.solverType == 3 || body.solverType == 6) && body.baseIndex >= 0) {
                if (!ball && std::find(nodes.begin(), nodes.end(), ids[index + 1]) == nodes.end())
                    throw std::invalid_argument("A motor axis must belong to one rigid body per side.");
                return bodyRotationExpression(&body, q);
            }
        }
        if (supported(ids[index]) && (ball || supported(ids[index + 1])))
            return SX::eye(3);
        throw std::invalid_argument("Rotation motor needs two rigid ends or a fully supported ground side.");
    };
    const auto ra = rotation(0), rb = rotation(ball ? 1 : 2);
    if (!ball)
        return jointAngle(tables, coords, a, ids[1] - 1, ra, rb);
    // Swing-twist projection about an axis of the A reference frame.
    const int i = axis == "x" ? 0 : axis == "y" ? 1 : 2, j = (i + 1) % 3, k = (i + 2) % 3;
    const SX relative = SX::mtimes(ra.T(), rb);
    return casadiAtan2(relative(k, j) - relative(j, k), relative(j, j) + relative(k, k));
}
casadi::SX jointSpringEnergy(const SolverTables& tables, const casadi::SX& q,
                              const casadi::SX& modifiedNodeC) {
    const auto& rows = tables.constraintTable;
    if (rows.cols() < kElasticConstraintColumnCount) {
        return 0.0;
    }

    // Both anchors must carry a physical orientation. Never treat a point
    // with translation DOFs alone as a fixed rotation in the world frame.
    std::unordered_map<int, const BodyRecord*> bodyByRow;
    for (const auto& body : tables.bodyRecords) {
        if ((body.solverType == 3 || body.solverType == 6) && body.baseIndex >= 0) {
            for (int id : body.solverNodeIds) {
                bodyByRow.emplace(id - 1, &body);
            }
        }
    }
    casadi::SX energy = 0.0;
    for (int row = 0; row < rows.rows(); ++row) {
        const double ks = rows(row, kConstraintSlidingStiffnessColumn);
        const double kr = rows(row, kConstraintRotationalStiffnessColumn);
        if (!(ks > 0.0 || kr > 0.0)) {
            continue;
        }
        const int type = static_cast<int>(std::llround(rows(row, 1)));
        const int a1 = static_cast<int>(std::llround(rows(row, 2))) - 1;
        const int a2 = static_cast<int>(std::llround(rows(row, 3))) - 1;
        const int b1 = type == 3 ? a2 : static_cast<int>(std::llround(rows(row, 4))) - 1;
        if (ks > 0.0 && (type == 4 || type == 5)) {
            const casadi::SX slide = jointSlide(tables, modifiedNodeC, a1, a2, b1);
            energy += 0.5 * ks * slide * slide;
        }
        if (kr > 0.0 && (type == 2 || type == 3 || type == 4)) {
            if (!bodyByRow.contains(a1) || !bodyByRow.contains(b1)) {
                throw std::runtime_error("Joint rotational stiffness requires rotational DOFs at both ends.");
            }
            const casadi::SX rotationA = bodyRotationExpression(bodyByRow.at(a1), q);
            const casadi::SX rotationB = bodyRotationExpression(bodyByRow.at(b1), q);
            if (type == 3) {
                energy += 0.5 * kr * sphericalAngleSquared(rotationA, rotationB);
            } else {
                const casadi::SX angle = jointAngle(tables, modifiedNodeC, a1, a2, rotationA, rotationB);
                energy += 0.5 * kr * angle * angle;
            }
        }
    }
    return energy;
}

CasadiEquilibriumSystem CasadiEquilibriumSystemBuilder::build(
        const SolverTables& tables, const std::unordered_set<int>& tensionOnlyIds) {
    auto system=detail::buildParametric(tables,tensionOnlyIds,nullptr);
    if (!tables.profileContacts.empty()) addDrivenContact(system,tables);
    return system;
}

CasadiEquilibriumSystem detail::buildParametric(const SolverTables& tables,
        const std::unordered_set<int>& tensionOnlyIds, LengthPartials* partials) {
    std::unordered_set<int> tensionRows;
    if (!tensionOnlyIds.empty()) {
        const int offset = lineBodyRowCount(tables);
        for (int i = 0; i < static_cast<int>(tables.lineElementIds.size()); ++i) {
            if (!tensionOnlyIds.contains(tables.lineElementIds[i]))
                continue;
            if (tables.elementTable(offset + i, 1) != 1.)
                throw std::invalid_argument("Tension-only behavior requires an elastic line with a rest length.");
            tensionRows.insert(offset + i);
        }
        if (tensionRows.size()!=tensionOnlyIds.size())
            throw std::invalid_argument("Unknown tension-only cable id.");
    }
    const int rigidBodyNumber = countBodies(tables.bodyRecords, 3);
    const int strutNumber = countBodies(tables.bodyRecords, 2);
    const int beamNodeNumber = countBodies(tables.bodyRecords, 6);
    const int otherNodeNumber = countBodies(tables.bodyRecords, 4);
    const int dofNumber =
        6 * rigidBodyNumber + 5 * strutNumber + 6 * beamNodeNumber + 3 * otherNodeNumber;

    int supportNumber = 0;
    int revoluteNumber = 0;
    int sphericalNumber = 0;
    int cylindricalNumber = 0;
    int prismaticNumber = 0;
    int jointDriveNumber = 0;
    for (int row = 0; row < tables.constraintTable.rows(); ++row) {
        const int type = static_cast<int>(std::llround(tables.constraintTable(row, 1)));
        if (type == 1) {
            ++supportNumber;
        } else if (type == 2) {
            ++revoluteNumber;
        } else if (type == 3) {
            ++sphericalNumber;
        } else if (type == 4) {
            ++cylindricalNumber;
        } else if (type == 5) {
            ++prismaticNumber;
        } else if (type == 6 || type == 7) {
            ++jointDriveNumber;
        }
    }
    const int constraintNumber = supportNumber + 6 * revoluteNumber + 3 * sphericalNumber +
                                 5 * cylindricalNumber + 7 * prismaticNumber + jointDriveNumber;
    const int unknownNumber = dofNumber + constraintNumber;

    ElementAdPlan elementAdPlan =
        buildElementAdPlan(tables, dofNumber, constraintNumber, unknownNumber, tensionRows, partials != nullptr);

    casadi::SX q = casadi::SX::sym("q", dofNumber, 1);
    casadi::SX lambda = casadi::SX::sym("lambda", constraintNumber, 1);
    casadi::SX X = concatVertical({q, lambda});

    const auto [modifiedNodeC, initialX] = buildModifiedNodeCoordinates(tables, q);
    std::vector<casadi::SX> lengths;
    auto lengthSlot = std::make_shared<std::unordered_map<int, int>>();
    const auto [energy, initialLambda] = buildEnergy(tables, q, lambda, modifiedNodeC, elementAdPlan.skipPlan,
                                                     lengths, *lengthSlot, tensionRows);
    auto lineParams = std::make_shared<casadi::DM>(casadi::DM::zeros(lengths.size(), 1));
    for (const auto &[row, index] : *lengthSlot)
        (*lineParams)(index) = tables.elementTable(row, 4);
    const casadi::SX lengthVector = concatVertical(lengths);
    const casadi::SX residual = casadi::SX::jacobian(energy, X).T();
    const casadi::SX jacobianMatrix = casadi::SX::jacobian(residual, X);

    auto coordinateFunction = std::make_shared<casadi::Function>(
        "gtm_cpp_coords", std::vector<casadi::SX>{q}, std::vector<casadi::SX>{modifiedNodeC});
    auto residualFunction = std::make_shared<casadi::Function>(
        "gtm_cpp_residual", std::vector<casadi::SX>{X,lengthVector}, std::vector<casadi::SX>{residual});
    auto jacobianFunction = std::make_shared<casadi::Function>(
        "gtm_cpp_jacobian", std::vector<casadi::SX>{X,lengthVector}, std::vector<casadi::SX>{jacobianMatrix});

    CasadiEquilibriumSystem system;
    system.dofNumber = dofNumber;
    system.constraintNumber = constraintNumber;
    system.unknownNumber = unknownNumber;
    const bool useElementAd =
        !elementAdPlan.data.beamFunctions.empty()
        || !elementAdPlan.data.lineFunctions.empty()
        || !elementAdPlan.data.membraneFunctions.empty()
        || !elementAdPlan.data.inflationTriangleFunctions.empty();
    system.derivativeBackend =
        useElementAd ? QStringLiteral("element_ad_mixed") : QStringLiteral("casadi_global");
    system.derivativeBackendReason = elementAdBackendReason(elementAdPlan);
    system.initialGuess = Vector::Zero(unknownNumber);
    if (initialX.size() > 0) {
        const int copyCount = std::min<int>(initialX.size(), system.unknownNumber);
        system.initialGuess.segment(0, copyCount) = initialX.head(copyCount);
    }
    if (initialLambda.size() > 0) {
        const int lambdaOffset = std::min<int>(initialX.size(), system.unknownNumber);
        const int remainingCount = std::max(0, system.unknownNumber - lambdaOffset);
        const int copyCount = std::min<int>(initialLambda.size(), remainingCount);
        if (copyCount > 0) {
            system.initialGuess.segment(lambdaOffset, copyCount) = initialLambda.head(copyCount);
        }
        if (initialX.size() + initialLambda.size() > system.unknownNumber) {
            throw std::runtime_error("Initial CasADi equilibrium guess size exceeds system unknown count.");
        }
    }

    system.coordinateFunction = [coordinateFunction](const Vector &qValue) {
        const std::vector<casadi::DM> outputs =
            (*coordinateFunction)(std::vector<casadi::DM>{vectorToDm(qValue)});
        return outputs.empty() ? gt::math::Matrix::Zero(0, 0) : dmToMatrix(outputs.front());
    };
    if (partials && !lengths.empty()) {
        partials->columnByRow = *lengthSlot;
        auto crossDerivative = std::make_shared<casadi::Function>(
            "cgcs_drive_partials", std::vector<casadi::SX>{X, lengthVector},
            std::vector<casadi::SX>{casadi::SX::jacobian(residual, lengthVector)});
        partials->evaluate = [crossDerivative, lineParams](const Vector &x) {
            return dmToSparseMatrix(
                (*crossDerivative)(std::vector<casadi::DM>{vectorToDm(x), *lineParams}).front());
        };
    }
    auto sharedElementData = useElementAd
                                 ? std::make_shared<ElementAdSystemData>(std::move(elementAdPlan.data))
                                 : std::shared_ptr<ElementAdSystemData>();
    std::shared_ptr<SparseJacobianAssemblyCache> sharedSparseAssemblyCache;
    if (!sparsePatternCacheDisabledByEnvironment()) {
        sharedSparseAssemblyCache =
            std::make_shared<SparseJacobianAssemblyCache>(makeSparseJacobianAssemblyCache(
                jacobianMatrix.sparsity(), sharedElementData.get(), system.unknownNumber));
    }

    system.residualFunction = [residualFunction, sharedElementData, lineParams](const Vector &xValue) {
        const std::vector<casadi::DM> outputs =
            (*residualFunction)(std::vector<casadi::DM>{vectorToDm(xValue), *lineParams});
        Vector result = outputs.empty() ? gt::math::Vector::Zero(0) : dmToVector(outputs.front());
        if (sharedElementData) {
            result += evaluateElementAdResidual(*sharedElementData, xValue);
        }
        return result;
    };
    system.jacobianFunction = [jacobianFunction, lineParams, sharedElementData](const Vector &xValue) {
        const std::vector<casadi::DM> outputs =
            (*jacobianFunction)(std::vector<casadi::DM>{vectorToDm(xValue), *lineParams});
        Matrix result = outputs.empty() ? gt::math::Matrix::Zero(0, 0) : dmToMatrix(outputs.front());
        if (sharedElementData) {
            result += evaluateElementAdDenseJacobian(*sharedElementData, xValue);
        }
        return result;
    };
    // Both global and local line energy parameters are shared by residual and tangent.
    system.setLineRestLength = [sharedElementData, lineParams, lengthSlot](int elementTableRow,
                                                                           double restLength) {
        if (!(restLength > 0.0) || !std::isfinite(restLength))
            return false;
        if (auto it = lengthSlot->find(elementTableRow); it != lengthSlot->end()) {
            (*lineParams)(it->second) = restLength;
            return true;
        }
        if (!sharedElementData)
            return false;
        for (ElementAdLineFunction &lineFunction : sharedElementData->lineFunctions) {
            if (lineFunction.elementTableRow != elementTableRow) {
                continue;
            }
            const int elemType = static_cast<int>(std::llround(lineFunction.parameters[0]));
            if (elemType != 1) {
                return false;
            }
            lineFunction.parameters[3] = restLength;
            lineFunction.parameterDm = lineArrayToDm(lineFunction.parameters);
            return true;
        }
        return false;
    };
    system.sparseJacobianFunction = [jacobianFunction, lineParams, sharedElementData,
                                     sharedSparseAssemblyCache](const Vector &xValue) {
        const std::vector<casadi::DM> outputs =
            (*jacobianFunction)(std::vector<casadi::DM>{vectorToDm(xValue), *lineParams});
        if (outputs.empty()) {
            return gt::math::SparseMatrix(0, 0);
        }
        if (sharedSparseAssemblyCache) {
            return evaluateCachedSparseJacobian(*sharedSparseAssemblyCache,
                                                outputs.front(),
                                                sharedElementData,
                                                xValue);
        }
        gt::math::SparseMatrix result = dmToSparseMatrix(outputs.front());
        if (sharedElementData) {
            addSparseMatrix(&result, evaluateElementAdSparseJacobian(*sharedElementData, xValue));
        }
        return result;
    };
    return system;
}

CasadiGroundFrictionForce CasadiEquilibriumSystemBuilder::buildGroundFriction(
    const SolverTables& tables, const Vector& damping, bool stickSlip, double staticMu) {
    CasadiGroundFrictionForce result;
    const int rigidBodyNumber = countBodies(tables.bodyRecords, 3);
    const int strutNumber = countBodies(tables.bodyRecords, 2);
    const int beamNodeNumber = countBodies(tables.bodyRecords, 6);
    const int otherNodeNumber = countBodies(tables.bodyRecords, 4);
    const int dofNumber =
        6 * rigidBodyNumber + 5 * strutNumber + 6 * beamNodeNumber + 3 * otherNodeNumber;
    result.dofNumber = dofNumber;
    if (dofNumber <= 0 || (tables.groundContactTable.rows() == 0 && tables.contactPairTable.rows() == 0)) {
        return result;
    }

    casadi::SX q = casadi::SX::sym("q", dofNumber, 1);
    casadi::SX qPrev = casadi::SX::sym("q_prev", dofNumber, 1);
    casadi::SX vPrev = casadi::SX::sym("v_prev", dofNumber, 1);
    casadi::SX aPrev = casadi::SX::sym("a_prev", dofNumber, 1);
    casadi::SX par = casadi::SX::sym("par", 7, 1); // [a0,a2,a3,a6,a7,mu,v0]

    // Newmark 步内速度是 q 的仿射函数；par 前 5 项全零时退化为 vNext=vPrev，
    // 供初始加速度/断索瞬间以“当前速度”直接求摩擦力。
    const casadi::SX aNext = par(0) * (q - qPrev) - par(1) * vPrev - par(2) * aPrev;
    const casadi::SX vNext = vPrev + par(3) * aPrev + par(4) * aNext;

    const auto [modifiedNodeC, initialGuessUnused] = buildModifiedNodeCoordinates(tables, q);
    (void)initialGuessUnused;

    using casadi::SX;
    const int historyCount = int(tables.groundContactTable.rows()+tables.contactPairTable.rows());
    SX force = SX::zeros(dofNumber,1);
    const SX previous = SX::sym("tangent_history",3*historyCount,1);
    SX next = SX::zeros(3*historyCount,1);
    int index = 0;
    const auto append = [&](const SX& relative, const SX& normal, const SX& gap,
                            double k, double width) {
        const SX J = SX::jacobian(relative,q);
        const SX v = SX::mtimes(J,vNext);
        const double c = index < damping.size() ? damping[index] : 0.;
        const auto reaction = contact::normalResponse(gap,SX::dot(normal,v),k,width,c);
        const auto slot = casadi::Slice(3*index,3*index+3);
        const auto friction = contact::tangentResponse(v, normal, reaction.total,
            par(5), par(6), stickSlip, staticMu>0. ? SX(staticMu) : SX(par(5)), k,
            previous(slot), par(3)+par(4));
        next(slot) = friction.slip;
        force += SX::mtimes(J.T(), friction.force);
        ++index;
        ++result.contactCount;
    };
    // Keep damping indices in exactly the same order as buildNormalContact.
    const auto& g = tables.groundContactTable;
    for (int row=0; g.cols()>=6 && row<g.rows(); ++row) {
        const int id = int(std::llround(g(row,0)))-1;
        if (id<0 || id>=tables.nodeTable.rows() || !(g(row,3)>0.)) continue;
        const SX point = vectorFromRow(modifiedNodeC,id,0);
        append(point,vector3(0.,0.,1.),point(2)-g(row,2)-g(row,4),g(row,3),
               std::max(g(row,5),1.e-12));
    }
    const auto& pairs = tables.contactPairTable;
    for (int row=0; pairs.cols()>=7 && row<pairs.rows(); ++row) {
        const int a = int(std::llround(pairs(row,0)))-1;
        const int b = int(std::llround(pairs(row,1)))-1;
        if (a<0 || b<0 || a>=tables.nodeTable.rows() || b>=tables.nodeTable.rows()
            || a==b || !(pairs(row,4)>0.)) continue;
        if (pairs.cols()>=8 && pairs(row,7)<0.) { ++index; continue; }
        const SX rel = vectorFromRow(modifiedNodeC,a,0)-vectorFromRow(modifiedNodeC,b,0);
        const double radius = std::max(0.,pairs(row,3));
        const double eps = 1.e-6*std::max(1.e-3,radius);
        const SX distance = SX::sqrt(SX::dot(rel,rel)+eps*eps);
        append(rel,rel/distance,distance-radius-pairs(row,5),pairs(row,4),
               std::max(pairs(row,6),1.e-12));
    }
    if (result.contactCount==0) return result;
    if (damping.size()!=0 && damping.size()!=index)
        throw std::logic_error("Inconsistent contact damping and friction rows.");
    const auto history = std::make_shared<Vector>(Vector::Zero(3*historyCount));
    auto function = std::make_shared<casadi::Function>(
        "cgcs_contact_friction", std::vector<SX>{q,qPrev,vPrev,aPrev,par,previous},
        std::vector<SX>{force,SX::jacobian(force,q),next});
    const auto evaluate = [function,history,dofNumber](const Vector& x, const Vector& qp,
            const Vector& vp,const Vector& ap,const std::array<double,7>& params) {
        return (*function)(std::vector<casadi::DM>{vectorToDm(x.head(dofNumber)),
            vectorToDm(qp),vectorToDm(vp),vectorToDm(ap),
            casadi::DM(std::vector<double>(params.begin(),params.end())),vectorToDm(*history)});
    };
    result.evaluate = [evaluate](const Vector& x,const Vector& qp,const Vector& vp,const Vector& ap,
            const std::array<double,7>& params, Vector* f, gt::math::SparseMatrix* j) {
        const auto out = evaluate(x,qp,vp,ap,params);
        if (f) *f=dmToVector(out[0]);
        if (j) *j=dmToSparseMatrix(out[1]);
    };
    if (stickSlip) {
        result.commit = [evaluate,history](const Vector& x,const Vector& qp,const Vector& vp,
                const Vector& ap,const std::array<double,7>& params) {
            *history=dmToVector(evaluate(x,qp,vp,ap,params)[2]);
        };
    }
    return result;
}

CasadiNormalContactForce CasadiEquilibriumSystemBuilder::buildNormalContact(
    const SolverTables& tables) {
    CasadiNormalContactForce result;
    const int rigidBodyNumber = countBodies(tables.bodyRecords, 3);
    const int strutNumber = countBodies(tables.bodyRecords, 2);
    const int beamNodeNumber = countBodies(tables.bodyRecords, 6);
    const int otherNodeNumber = countBodies(tables.bodyRecords, 4);
    const int dofNumber =
        6 * rigidBodyNumber + 5 * strutNumber + 6 * beamNodeNumber + 3 * otherNodeNumber;
    result.dofNumber = dofNumber;
    if (dofNumber <= 0) {
        return result;
    }

    struct ContactDefinition {
        bool ground = true;
        int solverNodeA = -1;
        int solverNodeB = -1;
        double threshold = 0.0;
        double contactDistance = 0.0;
        double stiffness = 0.0;
        double smoothWidth = 1.0e-12;
        double modeSign = 1.0;
        double dampingRatio = 0.0;
    };
    std::vector<ContactDefinition> contacts;
    contacts.reserve(static_cast<std::size_t>(
        tables.groundContactTable.rows() + tables.contactPairTable.rows()));

    for (int row = 0; row < tables.groundContactTable.rows(); ++row) {
        if (tables.groundContactTable.cols() < 6) {
            continue;
        }
        ContactDefinition contact;
        contact.ground = true;
        contact.solverNodeA =
            static_cast<int>(std::llround(tables.groundContactTable(row, 0))) - 1;
        contact.threshold = tables.groundContactTable(row, 2)
                            + tables.groundContactTable(row, 4);
        contact.stiffness = tables.groundContactTable(row, 3);
        contact.smoothWidth = std::max(tables.groundContactTable(row, 5), 1.0e-12);
        contact.dampingRatio =
            tables.groundContactTable.cols() >= 7
                ? std::clamp(tables.groundContactTable(row, 6), 0.0, 5.0)
                : 0.0;
        if (contact.solverNodeA < 0 || contact.solverNodeA >= tables.nodeTable.rows()
            || !(contact.stiffness > 0.0)) {
            continue;
        }
        contacts.push_back(contact);
    }

    for (int row = 0; row < tables.contactPairTable.rows(); ++row) {
        if (tables.contactPairTable.cols() < 7) {
            continue;
        }
        ContactDefinition contact;
        contact.ground = false;
        contact.solverNodeA =
            static_cast<int>(std::llround(tables.contactPairTable(row, 0))) - 1;
        contact.solverNodeB =
            static_cast<int>(std::llround(tables.contactPairTable(row, 1))) - 1;
        contact.contactDistance = std::max(0.0, tables.contactPairTable(row, 3));
        contact.threshold = contact.contactDistance + tables.contactPairTable(row, 5);
        contact.stiffness = tables.contactPairTable(row, 4);
        contact.smoothWidth = std::max(tables.contactPairTable(row, 6), 1.0e-12);
        contact.modeSign =
            tables.contactPairTable.cols() >= 8 && tables.contactPairTable(row, 7) < 0.0
                ? -1.0
                : 1.0;
        contact.dampingRatio =
            tables.contactPairTable.cols() >= 9
                ? std::clamp(tables.contactPairTable(row, 8), 0.0, 5.0)
                : 0.0;
        if (contact.solverNodeA < 0 || contact.solverNodeB < 0
            || contact.solverNodeA >= tables.nodeTable.rows()
            || contact.solverNodeB >= tables.nodeTable.rows()
            || contact.solverNodeA == contact.solverNodeB
            || !(contact.stiffness > 0.0)) {
            continue;
        }
        contacts.push_back(contact);
    }

    result.contactCount = static_cast<int>(contacts.size());
    if (contacts.empty()) {
        return result;
    }
    result.stiffnesses.reserve(contacts.size());
    result.dampingRatios.reserve(contacts.size());
    result.modeSigns.reserve(contacts.size());
    for (const ContactDefinition& contact : contacts) {
        result.stiffnesses.push_back(contact.stiffness);
        result.dampingRatios.push_back(contact.dampingRatio);
        result.modeSigns.push_back(contact.modeSign);
    }

    casadi::SX q = casadi::SX::sym("q", dofNumber, 1);
    casadi::SX qPrev = casadi::SX::sym("q_prev", dofNumber, 1);
    casadi::SX vPrev = casadi::SX::sym("v_prev", dofNumber, 1);
    casadi::SX aPrev = casadi::SX::sym("a_prev", dofNumber, 1);
    casadi::SX par = casadi::SX::sym("par", 5, 1); // [a0,a2,a3,a6,a7]
    casadi::SX damping =
        casadi::SX::sym("contact_damping", static_cast<casadi_int>(contacts.size()), 1);
    const casadi::SX aNext = par(0) * (q - qPrev) - par(1) * vPrev - par(2) * aPrev;
    const casadi::SX vNext = vPrev + par(3) * aPrev + par(4) * aNext;
    const auto [modifiedNodeC, initialGuessUnused] = buildModifiedNodeCoordinates(tables, q);
    (void)initialGuessUnused;

    casadi::SX force = casadi::SX::zeros(dofNumber, 1);
    std::vector<casadi::SX> gapExpressions;
    gapExpressions.reserve(contacts.size());
    bool hasDampingContact = false;
    for (int contactIndex = 0; contactIndex < static_cast<int>(contacts.size()); ++contactIndex) {
        const ContactDefinition& contact = contacts[static_cast<std::size_t>(contactIndex)];
        casadi::SX gap;
        if (contact.ground) {
            gap = modifiedNodeC(contact.solverNodeA, 2) - contact.threshold;
        } else {
            const casadi::SX dx = modifiedNodeC(contact.solverNodeA, 0)
                                  - modifiedNodeC(contact.solverNodeB, 0);
            const casadi::SX dy = modifiedNodeC(contact.solverNodeA, 1)
                                  - modifiedNodeC(contact.solverNodeB, 1);
            const casadi::SX dz = modifiedNodeC(contact.solverNodeA, 2)
                                  - modifiedNodeC(contact.solverNodeB, 2);
            const double epsilon = 1.0e-6 * std::max(contact.contactDistance, 1.0e-3);
            gap = casadi::SX::sqrt(dx * dx + dy * dy + dz * dz + epsilon * epsilon)
                  - contact.threshold;
        }
        gapExpressions.push_back(gap);
        const casadi::SX gapJac = casadi::SX::jacobian(gap, q);
        if (!(contact.dampingRatio > 0.0) || !(contact.modeSign > 0.0)) {
            continue;
        }
        hasDampingContact = true;

        const auto normal = contact::normalResponse(gap,casadi::SX::mtimes(gapJac,vNext),
            contact.stiffness,contact.smoothWidth,damping(contactIndex));
        const casadi::SX dampingContribution = normal.total-normal.elastic;
        force = force + casadi::SX::mtimes(gapJac.T(), dampingContribution);
    }

    const casadi::SX gapJacobian =
        casadi::SX::jacobian(concatVertical(gapExpressions), q);
    auto gapFunction = std::make_shared<casadi::Function>(
        "gtm_cpp_contact_gap_jacobian",
        std::vector<casadi::SX>{q},
        std::vector<casadi::SX>{gapJacobian});
    const int dof = dofNumber;
    const int contactCount = result.contactCount;
    result.gapJacobianFunction = [gapFunction, dof](const Vector& x) {
        const Vector qValue = x.size() >= dof ? Vector(x.head(dof)) : Vector::Zero(dof);
        const std::vector<casadi::DM> outputs =
            (*gapFunction)(std::vector<casadi::DM>{vectorToDm(qValue)});
        return outputs.empty() ? gt::math::SparseMatrix(0, dof)
                               : dmToSparseMatrix(outputs.front());
    };

    casadi::SX groundPenaltyEnergy = casadi::SX(0);
    result.groundContactCount =
        appendGroundContactPenaltyEnergy(tables, modifiedNodeC, &groundPenaltyEnergy);
    if (result.groundContactCount > 0) {
        const casadi::SX groundPenaltyGradient =
            casadi::SX::jacobian(groundPenaltyEnergy, q).T();
        auto groundPenaltyStiffness = std::make_shared<casadi::Function>(
            "gtm_cpp_ground_penalty_stiffness",
            std::vector<casadi::SX>{q},
            std::vector<casadi::SX>{casadi::SX::jacobian(groundPenaltyGradient, q)});
        result.groundPenaltyStiffnessFunction = [groundPenaltyStiffness, dof](const Vector& x) {
            const Vector qValue = x.size() >= dof ? Vector(x.head(dof)) : Vector::Zero(dof);
            const std::vector<casadi::DM> outputs =
                (*groundPenaltyStiffness)(std::vector<casadi::DM>{vectorToDm(qValue)});
            return outputs.empty() ? gt::math::SparseMatrix(dof, dof)
                                   : dmToSparseMatrix(outputs.front());
        };
    }
    if (!hasDampingContact) {
        return result;
    }

    const casadi::SX forceJacobian = casadi::SX::jacobian(force, q);
    auto forceFunction = std::make_shared<casadi::Function>(
        "gtm_cpp_normal_contact_damping",
        std::vector<casadi::SX>{q, qPrev, vPrev, aPrev, par, damping},
        std::vector<casadi::SX>{force, forceJacobian});
    auto forceOnlyFunction = std::make_shared<casadi::Function>(
        "gtm_cpp_normal_contact_damping_force_only",
        std::vector<casadi::SX>{q, qPrev, vPrev, aPrev, par, damping},
        std::vector<casadi::SX>{force});
    result.evaluate = [forceFunction, forceOnlyFunction, dof, contactCount](
                          const Vector& x,
                          const Vector& qPrevValue,
                          const Vector& vPrevValue,
                          const Vector& aPrevValue,
                          const std::array<double, 5>& params,
                          const Vector& dampingCoefficients,
                          Vector* forceOut,
                          gt::math::SparseMatrix* jacobianOut) {
        const Vector qValue = x.size() >= dof ? Vector(x.head(dof)) : Vector::Zero(dof);
        casadi::DM parDm = casadi::DM::zeros(5, 1);
        for (int idx = 0; idx < 5; ++idx) {
            parDm(idx) = params[static_cast<std::size_t>(idx)];
        }
        Vector coefficients = Vector::Zero(contactCount);
        if (dampingCoefficients.size() == contactCount) {
            coefficients = dampingCoefficients;
        }
        const std::vector<casadi::DM> inputs{
            vectorToDm(qValue), vectorToDm(qPrevValue), vectorToDm(vPrevValue),
            vectorToDm(aPrevValue), parDm, vectorToDm(coefficients)};
        const std::vector<casadi::DM> outputs =
            jacobianOut != nullptr ? (*forceFunction)(inputs) : (*forceOnlyFunction)(inputs);
        if (forceOut != nullptr) {
            *forceOut = !outputs.empty() ? dmToVector(outputs[0]) : Vector::Zero(dof);
        }
        if (jacobianOut != nullptr) {
            *jacobianOut = outputs.size() > 1 ? dmToSparseMatrix(outputs[1])
                                              : gt::math::SparseMatrix(dof, dof);
        }
    };
    return result;
}

} // namespace gt::analysis
