#include "analysis/FrictionalCasadiEquilibriumSystemBuilder.h"

#include <casadi/casadi.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {

using gt::analysis::CasadiEquilibriumSystem;
using gt::analysis::FrictionalCableDefinition;
using gt::analysis::FrictionalCableContactDefinition;
using gt::analysis::FrictionalCasadiEquilibriumOptions;
using gt::analysis::SolverTables;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Triplet;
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

casadi::SX concatVertical(std::initializer_list<casadi::SX> values) {
    return casadi::SX::vertcat(std::vector<casadi::SX>(values));
}

casadi::SX vector3(double x, double y, double z) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    value(0) = x;
    value(1) = y;
    value(2) = z;
    return value;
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

casadi::SX norm3(const casadi::SX& value) {
    return casadiSqrt(dot3(value, value));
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

std::pair<casadi::SX, Vector> buildModifiedNodeCoordinates(const SolverTables& tables,
                                                           const casadi::SX& q) {
    const int solverNodeCount = static_cast<int>(tables.nodeTable.rows());
    casadi::SX modifiedNodeC = casadi::SX::zeros(solverNodeCount, 3);
    int dofNumber = 0;
    for (const auto& record : tables.bodyRecords) {
        if (record.solverType == 3 || record.solverType == 6) {
            dofNumber += 6;
        } else if (record.solverType == 2) {
            dofNumber += 5;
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
                q(record.baseIndex + 0), q(record.baseIndex + 1), q(record.baseIndex + 2)});
            const casadi::SX rotation =
                casadi::SX::mtimes(rotationMatrixA1(q(record.baseIndex + 3)),
                                   casadi::SX::mtimes(rotationMatrixA2(q(record.baseIndex + 4)),
                                                      rotationMatrixA3(q(record.baseIndex + 5))));
            for (int idx = 0; idx < static_cast<int>(record.solverNodeIds.size()); ++idx) {
                const int solverNodeId = record.solverNodeIds[static_cast<std::size_t>(idx)];
                const Vector3 local = record.initialActiveCoords[static_cast<std::size_t>(idx)] - center;
                const casadi::SX transformed =
                    translation + casadi::SX::mtimes(rotation, vector3(local(0), local(1), local(2)));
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
                q(record.baseIndex + 0), q(record.baseIndex + 1), q(record.baseIndex + 2)});
            for (int idx = 0; idx < static_cast<int>(record.solverNodeIds.size()); ++idx) {
                const int solverNodeId = record.solverNodeIds[static_cast<std::size_t>(idx)];
                const Vector3 delta = record.initialActiveCoords[static_cast<std::size_t>(idx)] - center;
                const casadi::SX transformed = translation + delta.dot(axis) * axisDirection;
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

casadi::SX segmentLength(const casadi::SX& modifiedNodeC, int solverNodeA, int solverNodeB) {
    const casadi::SX p1 = vectorFromRow(modifiedNodeC, solverNodeA - 1, 0);
    const casadi::SX p2 = vectorFromRow(modifiedNodeC, solverNodeB - 1, 0);
    return norm3(p2 - p1);
}

casadi::SX sequenceLengthExpression(const casadi::SX& modifiedNodeC,
                                    const std::vector<int>& nodeSequence) {
    casadi::SX length = casadi::SX(0);
    for (std::size_t idx = 0; idx + 1 < nodeSequence.size(); ++idx) {
        length = length + segmentLength(modifiedNodeC,
                                        nodeSequence[idx],
                                        nodeSequence[idx + 1]);
    }
    return length;
}

int lineRowForElementId(const SolverTables& tables, int elementId) {
    if (elementId <= 0) {
        return -1;
    }
    const int lineStartRow = tables.elementTable.rows()
                             - static_cast<int>(tables.lineElementIds.size());
    for (int idx = 0; idx < static_cast<int>(tables.lineElementIds.size()); ++idx) {
        if (tables.lineElementIds[static_cast<std::size_t>(idx)] == elementId) {
            return lineStartRow + idx;
        }
    }
    return -1;
}

struct FrictionAssembly {
    std::unordered_map<int, std::pair<std::size_t, std::size_t>> segmentByElementId;
    std::vector<std::vector<casadi::SX>> restLengths;
    std::vector<std::vector<casadi::SX>> segmentLengths;
    std::vector<std::vector<casadi::SX>> segmentForces;
    std::vector<casadi::SX> capstanResiduals;
    Vector initialSlipValues;
};

SolverTables makeBaseTablesWithoutFrictionSegments(
    const SolverTables& tables,
    const FrictionalCasadiEquilibriumOptions& options) {
    SolverTables baseTables = tables;
    std::unordered_set<int> frictionSegmentIds;
    for (const auto& cable : options.cables) {
        frictionSegmentIds.insert(cable.segmentElementIds.begin(), cable.segmentElementIds.end());
    }
    if (frictionSegmentIds.empty()) {
        return baseTables;
    }

    for (int elementId : frictionSegmentIds) {
        const int row = lineRowForElementId(baseTables, elementId);
        if (row < 0 || row >= baseTables.elementTable.rows() || baseTables.elementTable.cols() < 5) {
            continue;
        }
        // Keep topology, loads, and result indexing intact, but remove this segment's structural energy
        // from the base system. The frictional augmented system adds it back with slip-dependent L0.
        baseTables.elementTable(row, 1) = 1.0;
        baseTables.elementTable(row, 2) = 0.0;
        baseTables.elementTable(row, 3) = 0.0;
    }
    return baseTables;
}

FrictionAssembly buildFrictionAssembly(const SolverTables& tables,
                                       const FrictionalCasadiEquilibriumOptions& options,
                                       const casadi::SX& slip,
                                       const casadi::SX& modifiedNodeC) {
    FrictionAssembly assembly;
    const int slipCount = gt::analysis::FrictionalCasadiEquilibriumSystemBuilder::slipUnknownCount(options);
    assembly.initialSlipValues = Vector::Zero(slipCount);
    int slipOffset = 0;

    for (std::size_t cableIdx = 0; cableIdx < options.cables.size(); ++cableIdx) {
        const FrictionalCableDefinition& cable = options.cables[cableIdx];
        const std::size_t segmentCount = cable.segmentElementIds.size();
        if (segmentCount == 0 || cable.referenceRestLengths.size() != segmentCount) {
            assembly.restLengths.emplace_back();
            assembly.segmentLengths.emplace_back();
            assembly.segmentForces.emplace_back();
            continue;
        }

        std::vector<casadi::SX> contactSlips(cable.contacts.size(), casadi::SX(0));
        for (std::size_t contactIdx = 0; contactIdx < cable.contacts.size(); ++contactIdx) {
            const FrictionalCableContactDefinition& contact = cable.contacts[contactIdx];
            if (contact.state == 0) {
                contactSlips[contactIdx] = contact.slip;
            } else {
                contactSlips[contactIdx] = slip(slipOffset);
                assembly.initialSlipValues(slipOffset) = contact.slip;
                ++slipOffset;
            }
        }

        std::vector<casadi::SX> restLengths(segmentCount, casadi::SX(0));
        for (std::size_t segIdx = 0; segIdx < segmentCount; ++segIdx) {
            casadi::SX delta = casadi::SX(0);
            if (segIdx > 0) {
                delta = delta + contactSlips[segIdx - 1];
            }
            if (segIdx < contactSlips.size()) {
                delta = delta - contactSlips[segIdx];
            }
            // 参考原长不钳位：驱动模拟里被驱动段的参考原长可以 ≤0（材料从相邻段滑进来），
            // 段原长 = 参考原长 + 滑移转移，与 evaluateSegmentRestLengths 一致。
            restLengths[segIdx] = cable.referenceRestLengths[segIdx] + delta;
            assembly.segmentByElementId[cable.segmentElementIds[segIdx]] = {cableIdx, segIdx};
        }

        std::vector<casadi::SX> lengths(segmentCount, casadi::SX(0));
        std::vector<casadi::SX> forces(segmentCount, casadi::SX(0));
        for (std::size_t segIdx = 0; segIdx < segmentCount; ++segIdx) {
            const int row = lineRowForElementId(tables, cable.segmentElementIds[segIdx]);
            const std::vector<int> nodeSequence = getNodeSequence(tables.elementTable, row);
            if (nodeSequence.size() >= 2) {
                lengths[segIdx] = sequenceLengthExpression(modifiedNodeC, nodeSequence);
                if (cable.axialRigidity > 0.0) {
                    forces[segIdx] =
                        cable.axialRigidity / restLengths[segIdx] * (lengths[segIdx] - restLengths[segIdx]);
                }
            }
        }

        for (std::size_t contactIdx = 0; contactIdx < cable.contacts.size(); ++contactIdx) {
            const FrictionalCableContactDefinition& contact = cable.contacts[contactIdx];
            if (contact.state == 0 || contactIdx + 1 >= segmentCount || contactIdx + 2 >= cable.subnodeIds.size()) {
                continue;
            }
            const double mu = std::max(0.0, cable.mu);
            const double theta = std::max(0.0, contact.wrapAngle);
            const casadi::SX left = forces[contactIdx];
            const casadi::SX right = forces[contactIdx + 1];
            if (options.dynamicSlipLaw) {
                // 动力滑移律的静态部分 −g·φ：φ 为张力比对欧拉带锥
                // [e^{−μθ}·T_L, e^{+μθ}·T_L] 的光滑超出量。s_i 增大 → 原长流向右段 →
                // T_R 下降，故 φ>0（右段过紧）驱动 s 增大是负反馈，方向自洽。
                const double upperScale = std::exp(mu * theta);
                const double lowerScale = std::exp(-mu * theta);
                const double forceWidth =
                    options.slipLawForceWidth > 0.0
                        ? options.slipLawForceWidth
                        : std::max(1.0e-6 * std::max(cable.axialRigidity, 1.0), 1.0e-9);
                const auto smoothMaxWidth = [](const casadi::SX& value, double width) {
                    return 0.5
                           * (value + casadi::SX::sqrt(value * value + width * width));
                };
                const casadi::SX overshoot =
                    smoothMaxWidth(right - upperScale * left, forceWidth)
                    - smoothMaxWidth(lowerScale * left - right, forceWidth);
                // 张力门控：capstan 锥以 T_L 为基准，T_L≤0（左段松弛）时锥退化甚至
                // 上下界颠倒，φ 的符号与物理脱钩且幅值无界（松弛索本无法向压力、
                // 本不该有摩擦）。g = sm(T_L)/(sm(T_L)+T_floor) 在张紧区 ≈1（比例
                // 误差 ~T_floor/T_L），深松弛时把失义驱动压到蠕滑级；重新张紧后
                // g→1，正常滑移律自动把松弛期的蠕移偏差拉回锥面。
                const double tensionFloor =
                    options.slipLawTensionFloor > 0.0
                        ? options.slipLawTensionFloor
                        : std::max(1.0e-7 * std::max(cable.axialRigidity, 1.0), 1.0e-9);
                const casadi::SX leftPositive = smoothMaxWidth(left, tensionFloor);
                const casadi::SX tensionGate = leftPositive / (leftPositive + tensionFloor);
                assembly.capstanResiduals.push_back(-tensionGate * overshoot);
            } else {
                const int sign = contact.state > 0 ? 1 : -1;
                const double capstanScale = std::exp(static_cast<double>(sign) * mu * theta);
                assembly.capstanResiduals.push_back(right - capstanScale * left);
            }
        }

        assembly.restLengths.push_back(std::move(restLengths));
        assembly.segmentLengths.push_back(std::move(lengths));
        assembly.segmentForces.push_back(std::move(forces));
    }

    return assembly;
}

casadi::SX buildFrictionSegmentEnergy(const SolverTables& tables,
                                      const FrictionAssembly& frictionAssembly) {
    casadi::SX energy = casadi::SX(0);
    for (const auto& entry : frictionAssembly.segmentByElementId) {
        const std::size_t cableIdx = entry.second.first;
        const std::size_t segmentIdx = entry.second.second;
        if (cableIdx >= frictionAssembly.segmentLengths.size()
            || cableIdx >= frictionAssembly.restLengths.size()
            || segmentIdx >= frictionAssembly.segmentLengths[cableIdx].size()
            || segmentIdx >= frictionAssembly.restLengths[cableIdx].size()) {
            continue;
        }
        const int row = lineRowForElementId(tables, entry.first);
        if (row < 0 || row >= tables.elementTable.rows() || tables.elementTable.cols() < 5) {
            continue;
        }
        const double axialRigidity = tables.elementTable(row, 2);
        if (!(axialRigidity > 0.0)) {
            continue;
        }
        const casadi::SX restLength = frictionAssembly.restLengths[cableIdx][segmentIdx];
        const casadi::SX currentLength = frictionAssembly.segmentLengths[cableIdx][segmentIdx];
        const casadi::SX deltaLength = currentLength - restLength;
        energy = energy + 0.5 * axialRigidity / restLength * deltaLength * deltaLength;
    }
    return energy;
}

casadi::DM vectorToDm(const Vector& value) {
    return casadi::DM(std::vector<double>(value.data(), value.data() + value.size()));
}

// Column-major copy through the nonzero arrays (element access on a sparse DM is O(n) per entry).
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

SparseMatrix dmToSparseMatrix(const casadi::DM& value) {
    std::vector<Triplet> triplets;
    const std::vector<casadi_int> colind = value.get_colind();
    const std::vector<casadi_int> rows = value.get_row();
    const std::vector<double> nonzeros = value.get_nonzeros();
    if (colind.size() != static_cast<std::size_t>(value.size2() + 1)
        || rows.size() != nonzeros.size()) {
        return SparseMatrix(value.size1(), value.size2());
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
    SparseMatrix result(value.size1(), value.size2());
    result.setFromTriplets(triplets.begin(), triplets.end());
    result.makeCompressed();
    return result;
}

SparseMatrix addSparseJacobians(const SparseMatrix& baseJacobian,
                                const SparseMatrix& frictionJacobian,
                                int combinedRows,
                                int combinedCols) {
    std::vector<Triplet> triplets;
    triplets.reserve(static_cast<std::size_t>(baseJacobian.nonZeros() + frictionJacobian.nonZeros()));
    for (int outer = 0; outer < baseJacobian.outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(baseJacobian, outer); it; ++it) {
            triplets.emplace_back(static_cast<int>(it.row()),
                                  static_cast<int>(it.col()),
                                  it.value());
        }
    }
    for (int outer = 0; outer < frictionJacobian.outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(frictionJacobian, outer); it; ++it) {
            triplets.emplace_back(static_cast<int>(it.row()),
                                  static_cast<int>(it.col()),
                                  it.value());
        }
    }
    SparseMatrix result(combinedRows, combinedCols);
    result.setFromTriplets(triplets.begin(), triplets.end());
    result.makeCompressed();
    return result;
}

} // namespace

namespace gt::analysis {

int FrictionalCasadiEquilibriumSystemBuilder::slipUnknownCount(
    const FrictionalCasadiEquilibriumOptions& options) {
    int count = 0;
    for (const auto& cable : options.cables) {
        for (const auto& contact : cable.contacts) {
            if (contact.state != 0) {
                ++count;
            }
        }
    }
    return count;
}

std::vector<std::vector<double>> FrictionalCasadiEquilibriumSystemBuilder::evaluateSegmentRestLengths(
    const FrictionalCasadiEquilibriumOptions& options,
    const Vector& slipValues) {
    std::vector<std::vector<double>> allRestLengths;
    allRestLengths.reserve(options.cables.size());
    int slipOffset = 0;
    for (const auto& cable : options.cables) {
        std::vector<double> contactSlips(cable.contacts.size(), 0.0);
        for (std::size_t contactIdx = 0; contactIdx < cable.contacts.size(); ++contactIdx) {
            if (cable.contacts[contactIdx].state == 0) {
                contactSlips[contactIdx] = cable.contacts[contactIdx].slip;
            } else {
                contactSlips[contactIdx] =
                    slipOffset < slipValues.size() ? slipValues(slipOffset) : cable.contacts[contactIdx].slip;
                ++slipOffset;
            }
        }

        std::vector<double> restLengths(cable.referenceRestLengths.size(), 0.0);
        for (std::size_t segIdx = 0; segIdx < restLengths.size(); ++segIdx) {
            double delta = 0.0;
            if (segIdx > 0) {
                delta += contactSlips[segIdx - 1];
            }
            if (segIdx < contactSlips.size()) {
                delta -= contactSlips[segIdx];
            }
            restLengths[segIdx] = cable.referenceRestLengths[segIdx] + delta;
        }
        allRestLengths.push_back(std::move(restLengths));
    }
    return allRestLengths;
}

std::vector<std::vector<double>> FrictionalCasadiEquilibriumSystemBuilder::extractContactSlips(
    const FrictionalCasadiEquilibriumOptions& options,
    const Vector& slipValues) {
    std::vector<std::vector<double>> allSlips;
    allSlips.reserve(options.cables.size());
    int slipOffset = 0;
    for (const auto& cable : options.cables) {
        std::vector<double> slips(cable.contacts.size(), 0.0);
        for (std::size_t contactIdx = 0; contactIdx < cable.contacts.size(); ++contactIdx) {
            if (cable.contacts[contactIdx].state == 0) {
                slips[contactIdx] = cable.contacts[contactIdx].slip;
            } else {
                slips[contactIdx] =
                    slipOffset < slipValues.size() ? slipValues(slipOffset) : cable.contacts[contactIdx].slip;
                ++slipOffset;
            }
        }
        allSlips.push_back(std::move(slips));
    }
    return allSlips;
}

CasadiEquilibriumSystem FrictionalCasadiEquilibriumSystemBuilder::build(
    const SolverTables& tables,
    const FrictionalCasadiEquilibriumOptions& options) {
    const SolverTables baseTables = makeBaseTablesWithoutFrictionSegments(tables, options);
    const CasadiEquilibriumSystem baseSystem = CasadiEquilibriumSystemBuilder::build(baseTables);
    const int constraintNumber = baseSystem.constraintNumber;
    const int dofNumber = baseSystem.dofNumber;
    const int slipNumber = slipUnknownCount(options);
    const int unknownNumber = dofNumber + constraintNumber + slipNumber;

    casadi::SX q = casadi::SX::sym("q", dofNumber);
    casadi::SX slip = casadi::SX::sym("slip", slipNumber);
    const auto [modifiedNodeC, initialQ] = buildModifiedNodeCoordinates(tables, q);
    const FrictionAssembly frictionAssembly =
        buildFrictionAssembly(tables, options, slip, modifiedNodeC);
    const casadi::SX frictionEnergy = buildFrictionSegmentEnergy(tables, frictionAssembly);
    const casadi::SX frictionResidualQ =
        casadi::SX::jacobian(frictionEnergy, q).T();
    casadi::SX frictionResidual = casadi::SX::zeros(unknownNumber, 1);
    for (int row = 0; row < dofNumber; ++row) {
        frictionResidual(row) = frictionResidualQ(row);
    }
    if (!frictionAssembly.capstanResiduals.empty()) {
        const casadi::SX capstan = casadi::SX::vertcat(frictionAssembly.capstanResiduals);
        for (int row = 0; row < capstan.size1(); ++row) {
            frictionResidual(dofNumber + constraintNumber + row) = capstan(row);
        }
    }
    const casadi::SX frictionX = casadi::SX::vertcat({q, slip});
    const casadi::SX frictionJacobianReduced =
        casadi::SX::jacobian(frictionResidual, frictionX);

    auto coordinateFunction = std::make_shared<casadi::Function>(
        "gtm_friction_coordinates", std::vector<casadi::SX>{q}, std::vector<casadi::SX>{modifiedNodeC});
    auto residualFunction = std::make_shared<casadi::Function>(
        "gtm_friction_augmented_residual",
        std::vector<casadi::SX>{frictionX},
        std::vector<casadi::SX>{frictionResidual});
    auto jacobianFunction = std::make_shared<casadi::Function>(
        "gtm_friction_augmented_jacobian",
        std::vector<casadi::SX>{frictionX},
        std::vector<casadi::SX>{frictionJacobianReduced});

    CasadiEquilibriumSystem system;
    system.dofNumber = dofNumber;
    system.constraintNumber = constraintNumber + slipNumber;
    system.unknownNumber = unknownNumber;
    system.initialGuess = Vector::Zero(unknownNumber);
    if (baseSystem.initialGuess.size() == dofNumber + constraintNumber) {
        system.initialGuess.head(dofNumber + constraintNumber) = baseSystem.initialGuess;
    } else {
        system.initialGuess.head(dofNumber) = initialQ;
        if (constraintNumber > 0) {
            system.initialGuess.segment(dofNumber, constraintNumber).setZero();
        }
    }
    if (slipNumber > 0) {
        system.initialGuess.tail(slipNumber) = frictionAssembly.initialSlipValues;
    }
    system.derivativeBackend = QStringLiteral("frictional_element_ad_mixed_augmented");
    system.derivativeBackendReason =
        QStringLiteral("base=%1;friction_segments=%2;slip_unknowns=%3")
            .arg(baseSystem.derivativeBackend)
            .arg(static_cast<int>(frictionAssembly.segmentByElementId.size()))
            .arg(slipNumber);
    system.coordinateFunction = [coordinateFunction](const Vector& qValue) {
        const std::vector<casadi::DM> outputs = (*coordinateFunction)(std::vector<casadi::DM>{vectorToDm(qValue)});
        return dmToMatrix(outputs.front());
    };
    system.residualFunction = [baseResidualFunction = baseSystem.residualFunction,
                               residualFunction,
                               dofNumber,
                               constraintNumber,
                               slipNumber,
                               unknownNumber](const Vector& xValue) {
        Vector result = Vector::Zero(unknownNumber);
        if (baseResidualFunction) {
            const Vector baseX = xValue.head(dofNumber + constraintNumber);
            const Vector baseResidual = baseResidualFunction(baseX);
            const int copyCount = std::min<int>(baseResidual.size(), dofNumber + constraintNumber);
            if (copyCount > 0) {
                result.head(copyCount) += baseResidual.head(copyCount);
            }
        }
        Vector frictionX(dofNumber + slipNumber);
        frictionX.head(dofNumber) = xValue.head(dofNumber);
        if (slipNumber > 0) {
            frictionX.tail(slipNumber) = xValue.tail(slipNumber);
        }
        const std::vector<casadi::DM> outputs = (*residualFunction)(std::vector<casadi::DM>{vectorToDm(frictionX)});
        const Vector frictionResidual = outputs.empty() ? Vector::Zero(0) : dmToVector(outputs.front());
        const int copyCount = std::min<int>(frictionResidual.size(), result.size());
        if (copyCount > 0) {
            result.head(copyCount) += frictionResidual.head(copyCount);
        }
        return result;
    };
    system.jacobianFunction = [baseJacobianFunction = baseSystem.jacobianFunction,
                               jacobianFunction,
                               dofNumber,
                               constraintNumber,
                               slipNumber,
                               unknownNumber](const Vector& xValue) {
        Matrix result = Matrix::Zero(unknownNumber, unknownNumber);
        if (baseJacobianFunction) {
            const Vector baseX = xValue.head(dofNumber + constraintNumber);
            const Matrix baseJacobian = baseJacobianFunction(baseX);
            const int rows = std::min<int>(baseJacobian.rows(), dofNumber + constraintNumber);
            const int cols = std::min<int>(baseJacobian.cols(), dofNumber + constraintNumber);
            if (rows > 0 && cols > 0) {
                result.block(0, 0, rows, cols) += baseJacobian.block(0, 0, rows, cols);
            }
        }
        Vector frictionX(dofNumber + slipNumber);
        frictionX.head(dofNumber) = xValue.head(dofNumber);
        if (slipNumber > 0) {
            frictionX.tail(slipNumber) = xValue.tail(slipNumber);
        }
        const std::vector<casadi::DM> outputs = (*jacobianFunction)(std::vector<casadi::DM>{vectorToDm(frictionX)});
        const Matrix frictionJacobian = outputs.empty() ? Matrix::Zero(0, 0) : dmToMatrix(outputs.front());
        const int rows = std::min<int>(frictionJacobian.rows(), unknownNumber);
        const int qCols = std::min<int>(frictionJacobian.cols(), dofNumber);
        if (rows > 0 && qCols > 0) {
            result.block(0, 0, rows, qCols) += frictionJacobian.block(0, 0, rows, qCols);
        }
        if (slipNumber > 0 && frictionJacobian.cols() >= dofNumber + slipNumber) {
            result.block(0, dofNumber + constraintNumber, rows, slipNumber) +=
                frictionJacobian.block(0, dofNumber, rows, slipNumber);
        }
        return result;
    };
    system.sparseJacobianFunction = [baseSparseJacobianFunction = baseSystem.sparseJacobianFunction,
                                     jacobianFunction,
                                     dofNumber,
                                     constraintNumber,
                                     slipNumber,
                                     unknownNumber](const Vector& xValue) {
        std::vector<Triplet> baseTriplets;
        if (baseSparseJacobianFunction) {
            const Vector baseX = xValue.head(dofNumber + constraintNumber);
            const SparseMatrix baseJacobian = baseSparseJacobianFunction(baseX);
            baseTriplets.reserve(static_cast<std::size_t>(baseJacobian.nonZeros()));
            for (int outer = 0; outer < baseJacobian.outerSize(); ++outer) {
                for (SparseMatrix::InnerIterator it(baseJacobian, outer); it; ++it) {
                    baseTriplets.emplace_back(static_cast<int>(it.row()),
                                              static_cast<int>(it.col()),
                                              it.value());
                }
            }
        }
        SparseMatrix basePadded(unknownNumber, unknownNumber);
        basePadded.setFromTriplets(baseTriplets.begin(), baseTriplets.end());
        basePadded.makeCompressed();

        Vector frictionX(dofNumber + slipNumber);
        frictionX.head(dofNumber) = xValue.head(dofNumber);
        if (slipNumber > 0) {
            frictionX.tail(slipNumber) = xValue.tail(slipNumber);
        }
        const std::vector<casadi::DM> outputs = (*jacobianFunction)(std::vector<casadi::DM>{vectorToDm(frictionX)});
        const SparseMatrix reducedFrictionJacobian =
            outputs.empty() ? SparseMatrix(unknownNumber, dofNumber + slipNumber)
                            : dmToSparseMatrix(outputs.front());
        std::vector<Triplet> frictionTriplets;
        frictionTriplets.reserve(static_cast<std::size_t>(reducedFrictionJacobian.nonZeros()));
        for (int outer = 0; outer < reducedFrictionJacobian.outerSize(); ++outer) {
            for (SparseMatrix::InnerIterator it(reducedFrictionJacobian, outer); it; ++it) {
                const int row = static_cast<int>(it.row());
                const int reducedCol = static_cast<int>(it.col());
                const int col =
                    reducedCol < dofNumber
                        ? reducedCol
                        : dofNumber + constraintNumber + (reducedCol - dofNumber);
                if (row >= 0 && row < unknownNumber && col >= 0 && col < unknownNumber) {
                    frictionTriplets.emplace_back(row, col, it.value());
                }
            }
        }
        SparseMatrix frictionPadded(unknownNumber, unknownNumber);
        frictionPadded.setFromTriplets(frictionTriplets.begin(), frictionTriplets.end());
        frictionPadded.makeCompressed();
        return addSparseJacobians(basePadded, frictionPadded, unknownNumber, unknownNumber);
    };
    return system;
}

} // namespace gt::analysis

#include "analysis/SlidingCableLaw.inc"
