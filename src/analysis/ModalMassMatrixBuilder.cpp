#include "analysis/LagrangianAD.h"
#include "analysis/IdealJointSystem.h"
#include "analysis/ModalMassMatrixBuilder.h"

#include <casadi/casadi.hpp>
#include <QJsonArray>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <array>
#include <string>
#include <unordered_set>
#include <unordered_map>

namespace {

using gt::analysis::BodyRecord;
using gt::analysis::BeamElementRecord;
using gt::analysis::ModalMassOptions;
using gt::analysis::SolverTables;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Triplet;
using gt::math::Vector;
using gt::math::Vector3;

struct ModalMassSkipPlan {
    std::unordered_set<int> bodyMassRecordIndices;
    std::unordered_set<int> lineRows;
    std::unordered_set<int> membraneRows;
    bool skipBeams = false;
};

struct ModalElementNodeMassFunction {
    std::array<int, 3> globalDofs{};
    double mass = 0.0;
};

struct ModalElementLineMassFunction {
    std::array<int, 6> globalDofs{};
    double mass = 0.0;
};

struct ModalElementBeamMassFunction {
    std::array<int, 12> globalDofs{};
    Matrix localMass;
};

struct ModalElementMembraneMassFunction {
    std::array<int, 9> globalDofs{};
    double mass = 0.0;
};

struct ModalMassPatternEntry {
    int valueIndex = -1;
    int localRow = -1;
    int localCol = -1;
};

// 节点/线/膜单元的动能是速度的二次型、系数与质量成正比，其 Hessian（局部质量阵）
// 与构形无关：对每类单元只用 CasADi 自动微分求一次单位质量的局部阵，组装时乘以单元质量，
// 避免对数万个单元逐个调用 CasADi 函数。
struct ModalElementMassSystemData {
    int dofNumber = 0;
    std::vector<ModalElementNodeMassFunction> nodeFunctions;
    std::vector<ModalElementLineMassFunction> lineFunctions;
    std::vector<ModalElementBeamMassFunction> beamFunctions;
    std::vector<ModalElementMembraneMassFunction> membraneFunctions;
    std::vector<std::array<ModalMassPatternEntry, 9>> nodePatternEntries;
    std::vector<std::array<ModalMassPatternEntry, 36>> linePatternEntries;
    std::vector<std::array<ModalMassPatternEntry, 144>> beamPatternEntries;
    std::vector<std::array<ModalMassPatternEntry, 81>> membranePatternEntries;
    Matrix nodeUnitMass;
    Matrix lineConsistentUnitMass;
    Matrix lineLumpedUnitMass;
    Matrix membraneConsistentUnitMass;
    Matrix membraneLumpedUnitMass;
};

struct SparseMassAssemblyCache {
    SparseMatrix patternMatrix;
    std::vector<int> remainingNonzeroValueIndices;
};

casadi::SX vector3(double x, double y, double z) {
    casadi::SX v = casadi::SX::zeros(3, 1);
    v(0) = x;
    v(1) = y;
    v(2) = z;
    return v;
}

casadi::SX concatVertical(const std::vector<casadi::SX>& values) {
    if (values.empty()) {
        return casadi::SX::zeros(0, 1);
    }
    casadi::SX result = values.front();
    for (std::size_t idx = 1; idx < values.size(); ++idx) {
        result = casadi::SX::vertcat({result, values[idx]});
    }
    return result;
}

casadi::SX rotationMatrixA1(const casadi::SX& angle) {
    casadi::SX R = casadi::SX::eye(3);
    R(1, 1) = casadi::SX::cos(angle);
    R(1, 2) = -casadi::SX::sin(angle);
    R(2, 1) = casadi::SX::sin(angle);
    R(2, 2) = casadi::SX::cos(angle);
    return R;
}

casadi::SX rotationMatrixA2(const casadi::SX& angle) {
    casadi::SX R = casadi::SX::eye(3);
    R(0, 0) = casadi::SX::cos(angle);
    R(0, 2) = casadi::SX::sin(angle);
    R(2, 0) = -casadi::SX::sin(angle);
    R(2, 2) = casadi::SX::cos(angle);
    return R;
}

casadi::SX rotationMatrixA3(const casadi::SX& angle) {
    casadi::SX R = casadi::SX::eye(3);
    R(0, 0) = casadi::SX::cos(angle);
    R(0, 1) = -casadi::SX::sin(angle);
    R(1, 0) = casadi::SX::sin(angle);
    R(1, 1) = casadi::SX::cos(angle);
    return R;
}

Vector3 meanPoint(const std::vector<Vector3>& coords) {
    if (coords.empty()) {
        return Vector3::Zero();
    }
    Vector3 sum = Vector3::Zero();
    for (const Vector3& coord : coords) {
        sum += coord;
    }
    return sum / static_cast<double>(coords.size());
}

Vector3 axisUnit(const std::vector<Vector3>& coords) {
    if (coords.size() < 2) {
        return Vector3(1.0, 0.0, 0.0);
    }
    const Vector3 delta = coords.back() - coords.front();
    if (delta.squaredNorm() <= 1.0e-24) {
        return Vector3(1.0, 0.0, 0.0);
    }
    return delta.normalized();
}

double axisLength(const std::vector<Vector3>& coords) {
    if (coords.size() < 2) {
        return 0.0;
    }
    return (coords.back() - coords.front()).norm();
}

int countBodies(const std::vector<BodyRecord>& records, int solverType) {
    int count = 0;
    for (const BodyRecord& record : records) {
        if (record.solverType == solverType && record.baseIndex >= 0) {
            ++count;
        }
    }
    return count;
}

int modalDofNumber(const SolverTables& tables) {
    const int rigidBodyNumber = countBodies(tables.bodyRecords, 3);
    const int strutNumber = countBodies(tables.bodyRecords, 2);
    const int beamNodeNumber = countBodies(tables.bodyRecords, 6);
    const int otherNodeNumber = countBodies(tables.bodyRecords, 4);
    return 6 * rigidBodyNumber + 5 * strutNumber + 6 * beamNodeNumber + 3 * otherNodeNumber;
}

std::pair<casadi::SX, Vector> buildNodeCoordinates(const SolverTables& tables,
                                                   const casadi::SX& q) {
    const int solverNodeCount = static_cast<int>(tables.nodeTable.rows());
    casadi::SX nodeCoords = casadi::SX::zeros(solverNodeCount, 3);
    Vector initialGuess = Vector::Zero(modalDofNumber(tables));

    for (const BodyRecord& record : tables.bodyRecords) {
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
                if (solverNodeId <= 0 || solverNodeId > solverNodeCount) {
                    continue;
                }
                const Vector3 local = record.initialActiveCoords[static_cast<std::size_t>(idx)] - center;
                const casadi::SX transformed =
                    translation + casadi::SX::mtimes(rotation, vector3(local(0), local(1), local(2)));
                nodeCoords(solverNodeId - 1, 0) = transformed(0);
                nodeCoords(solverNodeId - 1, 1) = transformed(1);
                nodeCoords(solverNodeId - 1, 2) = transformed(2);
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
                casadi::SX::sin(q(record.baseIndex + 4)),
                -casadi::SX::cos(q(record.baseIndex + 4)) * casadi::SX::sin(q(record.baseIndex + 3)),
                casadi::SX::cos(q(record.baseIndex + 4)) * casadi::SX::cos(q(record.baseIndex + 3))});
            const casadi::SX translation = concatVertical({
                q(record.baseIndex + 0),
                q(record.baseIndex + 1),
                q(record.baseIndex + 2)});
            for (int idx = 0; idx < static_cast<int>(record.solverNodeIds.size()); ++idx) {
                const int solverNodeId = record.solverNodeIds[static_cast<std::size_t>(idx)];
                if (solverNodeId <= 0 || solverNodeId > solverNodeCount) {
                    continue;
                }
                const Vector3 delta = record.initialActiveCoords[static_cast<std::size_t>(idx)] - center;
                const double scalarCoord = delta.dot(axis);
                const casadi::SX transformed = translation + scalarCoord * axisDirection;
                nodeCoords(solverNodeId - 1, 0) = transformed(0);
                nodeCoords(solverNodeId - 1, 1) = transformed(1);
                nodeCoords(solverNodeId - 1, 2) = transformed(2);
            }
        } else if (record.solverType == 4 || record.solverType == 6) {
            const Vector3 coord = record.initialActiveCoords.empty()
                                      ? Vector3::Zero()
                                      : record.initialActiveCoords.front();
            initialGuess.segment(record.baseIndex, 3) << coord(0), coord(1), coord(2);
            if (record.solverType == 6) {
                initialGuess.segment(record.baseIndex + 3, 3).setZero();
            }
            const int solverNodeId = record.solverNodeIds.front();
            if (solverNodeId <= 0 || solverNodeId > solverNodeCount) {
                continue;
            }
            nodeCoords(solverNodeId - 1, 0) = q(record.baseIndex + 0);
            nodeCoords(solverNodeId - 1, 1) = q(record.baseIndex + 1);
            nodeCoords(solverNodeId - 1, 2) = q(record.baseIndex + 2);
        }
    }

    return {nodeCoords, initialGuess};
}

casadi::SX nodeVector(const casadi::SX& nodeCoords, int solverNodeIdOneBased) {
    const int row = solverNodeIdOneBased - 1;
    casadi::SX value = casadi::SX::zeros(3, 1);
    value(0) = nodeCoords(row, 0);
    value(1) = nodeCoords(row, 1);
    value(2) = nodeCoords(row, 2);
    return value;
}

std::vector<int> getNodeSequence(const Matrix& table, int row) {
    std::vector<int> sequence;
    if (row < 0 || row >= table.rows() || table.cols() < 6) {
        return sequence;
    }
    const int count = std::max(0, static_cast<int>(std::llround(table(row, 5))));
    sequence.reserve(static_cast<std::size_t>(count));
    for (int idx = 0; idx < count && 6 + idx < table.cols(); ++idx) {
        const int id = static_cast<int>(std::llround(table(row, 6 + idx)));
        if (id > 0) {
            sequence.push_back(id);
        }
    }
    return sequence;
}

casadi::SX dotSelf(const casadi::SX& v) {
    return casadi::SX::dot(v, v);
}

casadi::DM vectorToDm(const Vector& value) {
    casadi::DM dm = casadi::DM::zeros(value.size(), 1);
    for (int idx = 0; idx < value.size(); ++idx) {
        dm(idx) = value(idx);
    }
    return dm;
}

Matrix dmToMatrix(const casadi::DM& value) {
    const int rows = static_cast<int>(value.size1());
    const int cols = static_cast<int>(value.size2());
    Matrix result = Matrix::Zero(rows, cols);
    for (int row = 0; row < rows; ++row) {
        for (int col = 0; col < cols; ++col) {
            result(row, col) = static_cast<double>(value(row, col));
        }
    }
    return result;
}

casadi::DM scalarToDm(double value) {
    casadi::DM dm = casadi::DM::zeros(1, 1);
    dm(0) = value;
    return dm;
}

void addDenseBlockPatternTriplets(const std::vector<int>& globalDofs,
                                  std::vector<Triplet>* triplets) {
    if (triplets == nullptr) {
        return;
    }
    for (int row : globalDofs) {
        if (row < 0) {
            continue;
        }
        for (int col : globalDofs) {
            if (col >= 0) {
                triplets->emplace_back(row, col, 1.0);
            }
        }
    }
}

std::uint64_t sparsePatternKey(int row, int col) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(row)) << 32)
           | static_cast<std::uint32_t>(col);
}

std::unordered_map<std::uint64_t, int> sparseValueIndexMap(const SparseMatrix& matrix) {
    std::unordered_map<std::uint64_t, int> valueIndexByKey;
    valueIndexByKey.reserve(static_cast<std::size_t>(matrix.nonZeros()));
    int valueIndex = 0;
    for (int outer = 0; outer < matrix.outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(matrix, outer); it; ++it) {
            valueIndexByKey.emplace(sparsePatternKey(static_cast<int>(it.row()),
                                                     static_cast<int>(it.col())),
                                    valueIndex);
            ++valueIndex;
        }
    }
    return valueIndexByKey;
}

std::vector<Triplet> sparsityToUnitTriplets(const casadi::Sparsity& sparsity) {
    std::vector<Triplet> triplets;
    const std::vector<casadi_int> colind = sparsity.get_colind();
    const std::vector<casadi_int> rows = sparsity.get_row();
    if (colind.size() != static_cast<std::size_t>(sparsity.size2() + 1)
        || rows.size() != static_cast<std::size_t>(sparsity.nnz())) {
        return triplets;
    }
    triplets.reserve(static_cast<std::size_t>(sparsity.nnz()));
    for (casadi_int col = 0; col < sparsity.size2(); ++col) {
        const casadi_int begin = colind[static_cast<std::size_t>(col)];
        const casadi_int end = colind[static_cast<std::size_t>(col + 1)];
        for (casadi_int nz = begin; nz < end; ++nz) {
            if (nz < 0 || nz >= static_cast<casadi_int>(rows.size())) {
                continue;
            }
            triplets.emplace_back(static_cast<int>(rows[static_cast<std::size_t>(nz)]),
                                  static_cast<int>(col),
                                  1.0);
        }
    }
    return triplets;
}

SparseMatrix dmToSparseMatrix(const casadi::DM& value) {
    std::vector<Triplet> triplets;
    const casadi::Sparsity sparsity = value.sparsity();
    const std::vector<casadi_int> colind = sparsity.get_colind();
    const std::vector<casadi_int> rows = sparsity.get_row();
    const std::vector<double> nonzeros = value.get_nonzeros();
    if (colind.size() == static_cast<std::size_t>(value.size2() + 1)
        && rows.size() == nonzeros.size()) {
        triplets.reserve(nonzeros.size());
        for (casadi_int col = 0; col < value.size2(); ++col) {
            const casadi_int begin = colind[static_cast<std::size_t>(col)];
            const casadi_int end = colind[static_cast<std::size_t>(col + 1)];
            for (casadi_int nz = begin; nz < end; ++nz) {
                if (nz < 0 || nz >= static_cast<casadi_int>(rows.size())) {
                    continue;
                }
                triplets.emplace_back(static_cast<int>(rows[static_cast<std::size_t>(nz)]),
                                      static_cast<int>(col),
                                      nonzeros[static_cast<std::size_t>(nz)]);
            }
        }
    }
    SparseMatrix result(static_cast<int>(value.size1()), static_cast<int>(value.size2()));
    result.setFromTriplets(triplets.begin(), triplets.end());
    result.makeCompressed();
    return result;
}

std::shared_ptr<casadi::Function> makeNodeMassFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 3, 1);
    casadi::SX mass = casadi::SX::sym("m", 1, 1);
    const casadi::SX energy = 0.5 * mass(0) * dotSelf(qe);
    const casadi::SX localMass = casadi::SX::hessian(energy, qe);
    return std::make_shared<casadi::Function>(
        "gtm_modal_node_mass",
        std::vector<casadi::SX>{qe, mass},
        std::vector<casadi::SX>{localMass});
}

std::shared_ptr<casadi::Function> makeMembraneMassFunction(bool consistent) {
    casadi::SX qe = casadi::SX::sym("qe", 9, 1);
    casadi::SX mass = casadi::SX::sym("m", 1, 1);
    const casadi::SX v1 = concatVertical({qe(0), qe(1), qe(2)});
    const casadi::SX v2 = concatVertical({qe(3), qe(4), qe(5)});
    const casadi::SX v3 = concatVertical({qe(6), qe(7), qe(8)});
    const casadi::SX energy =
        consistent
            ? mass(0) / 12.0
                  * (dotSelf(v1) + dotSelf(v2) + dotSelf(v3)
                     + casadi::SX::dot(v1, v2)
                     + casadi::SX::dot(v1, v3)
                     + casadi::SX::dot(v2, v3))
            : mass(0) / 6.0 * (dotSelf(v1) + dotSelf(v2) + dotSelf(v3));
    const casadi::SX localMass = casadi::SX::hessian(energy, qe);
    return std::make_shared<casadi::Function>(
        consistent ? "gtm_modal_membrane_consistent_mass" : "gtm_modal_membrane_lumped_mass",
        std::vector<casadi::SX>{qe, mass},
        std::vector<casadi::SX>{localMass});
}

std::shared_ptr<casadi::Function> makeLineMassFunction(bool consistent) {
    casadi::SX qe = casadi::SX::sym("qe", 6, 1);
    casadi::SX mass = casadi::SX::sym("m", 1, 1);
    const casadi::SX v1 = concatVertical({qe(0), qe(1), qe(2)});
    const casadi::SX v2 = concatVertical({qe(3), qe(4), qe(5)});
    const casadi::SX energy =
        consistent
            ? mass(0) / 6.0 * (dotSelf(v1) + casadi::SX::dot(v1, v2) + dotSelf(v2))
            : 0.25 * mass(0) * (dotSelf(v1) + dotSelf(v2));
    const casadi::SX localMass = casadi::SX::hessian(energy, qe);
    return std::make_shared<casadi::Function>(
        consistent ? "gtm_modal_line_consistent_mass" : "gtm_modal_line_lumped_mass",
        std::vector<casadi::SX>{qe, mass},
        std::vector<casadi::SX>{localMass});
}

// 在 qe = 0、m = 1 处求一次局部质量阵（Hessian 与 qe 无关，对 m 线性）。
Matrix evaluateUnitLocalMass(const std::shared_ptr<casadi::Function>& function, int size) {
    const std::vector<casadi::DM> outputs =
        (*function)(std::vector<casadi::DM>{casadi::DM::zeros(size, 1), scalarToDm(1.0)});
    return outputs.empty() ? Matrix::Zero(size, size) : dmToMatrix(outputs.front());
}

template <std::size_t Size>
std::array<ModalMassPatternEntry, Size * Size> makeModalMassPatternEntries(
    const std::array<int, Size>& globalDofs,
    const std::unordered_map<std::uint64_t, int>& valueIndexByKey) {
    std::array<ModalMassPatternEntry, Size * Size> entries{};
    for (int localRow = 0; localRow < static_cast<int>(Size); ++localRow) {
        const int globalRow = globalDofs[static_cast<std::size_t>(localRow)];
        for (int localCol = 0; localCol < static_cast<int>(Size); ++localCol) {
            const int globalCol = globalDofs[static_cast<std::size_t>(localCol)];
            ModalMassPatternEntry entry;
            entry.localRow = localRow;
            entry.localCol = localCol;
            const auto found = valueIndexByKey.find(sparsePatternKey(globalRow, globalCol));
            entry.valueIndex = found == valueIndexByKey.end() ? -1 : found->second;
            entries[static_cast<std::size_t>(Size * localRow + localCol)] = entry;
        }
    }
    return entries;
}

void buildModalMassPatternEntries(
    ModalElementMassSystemData* data,
    const std::unordered_map<std::uint64_t, int>& valueIndexByKey) {
    if (data == nullptr) {
        return;
    }
    data->nodePatternEntries.clear();
    data->nodePatternEntries.reserve(data->nodeFunctions.size());
    for (const ModalElementNodeMassFunction& function : data->nodeFunctions) {
        data->nodePatternEntries.push_back(makeModalMassPatternEntries(function.globalDofs, valueIndexByKey));
    }

    data->linePatternEntries.clear();
    data->linePatternEntries.reserve(data->lineFunctions.size());
    for (const ModalElementLineMassFunction& function : data->lineFunctions) {
        data->linePatternEntries.push_back(makeModalMassPatternEntries(function.globalDofs, valueIndexByKey));
    }

    data->beamPatternEntries.clear();
    data->beamPatternEntries.reserve(data->beamFunctions.size());
    for (const ModalElementBeamMassFunction& function : data->beamFunctions) {
        data->beamPatternEntries.push_back(makeModalMassPatternEntries(function.globalDofs, valueIndexByKey));
    }

    data->membranePatternEntries.clear();
    data->membranePatternEntries.reserve(data->membraneFunctions.size());
    for (const ModalElementMembraneMassFunction& function : data->membraneFunctions) {
        data->membranePatternEntries.push_back(makeModalMassPatternEntries(function.globalDofs, valueIndexByKey));
    }
}

void addLocalMassValues(double* values,
                        const Matrix& localMass,
                        double scale,
                        const ModalMassPatternEntry* entries,
                        std::size_t entryCount) {
    if (values == nullptr || entries == nullptr) {
        return;
    }
    for (std::size_t idx = 0; idx < entryCount; ++idx) {
        const ModalMassPatternEntry& entry = entries[idx];
        if (entry.valueIndex >= 0
            && entry.localRow >= 0
            && entry.localRow < localMass.rows()
            && entry.localCol >= 0
            && entry.localCol < localMass.cols()) {
            values[entry.valueIndex] += scale * localMass(entry.localRow, entry.localCol);
        }
    }
}

template <typename ElementFunction, std::size_t PatternSize>
void addScaledElementMassValues(const std::vector<ElementFunction>& functions,
                                const std::vector<std::array<ModalMassPatternEntry, PatternSize>>& patternEntries,
                                const Matrix& unitMass,
                                double* values) {
    for (std::size_t elementIndex = 0;
         elementIndex < functions.size() && elementIndex < patternEntries.size();
         ++elementIndex) {
        const auto& entries = patternEntries[elementIndex];
        addLocalMassValues(values, unitMass, functions[elementIndex].mass, entries.data(), entries.size());
    }
}

void addElementMassSparseValues(const ModalElementMassSystemData& data,
                                bool consistent,
                                SparseMatrix* mass) {
    if (mass == nullptr || mass->valuePtr() == nullptr) {
        return;
    }
    double* values = mass->valuePtr();

    addScaledElementMassValues(data.nodeFunctions, data.nodePatternEntries, data.nodeUnitMass, values);
    addScaledElementMassValues(data.lineFunctions,
                               data.linePatternEntries,
                               consistent ? data.lineConsistentUnitMass : data.lineLumpedUnitMass,
                               values);
    for (std::size_t elementIndex = 0;
         elementIndex < data.beamFunctions.size() && elementIndex < data.beamPatternEntries.size();
         ++elementIndex) {
        const auto& entries = data.beamPatternEntries[elementIndex];
        addLocalMassValues(values, data.beamFunctions[elementIndex].localMass, 1.0, entries.data(), entries.size());
    }
    addScaledElementMassValues(data.membraneFunctions,
                               data.membranePatternEntries,
                               consistent ? data.membraneConsistentUnitMass : data.membraneLumpedUnitMass,
                               values);
}

SparseMassAssemblyCache makeSparseMassAssemblyCache(const casadi::Sparsity& remainingMassSparsity,
                                                    ModalElementMassSystemData* data,
                                                    int dofNumber) {
    std::vector<Triplet> patternTriplets = sparsityToUnitTriplets(remainingMassSparsity);
    if (data != nullptr) {
        patternTriplets.reserve(patternTriplets.size()
                                + data->nodeFunctions.size() * 9
                                + data->lineFunctions.size() * 36
                                + data->beamFunctions.size() * 144
                                + data->membraneFunctions.size() * 81);
        for (const ModalElementNodeMassFunction& function : data->nodeFunctions) {
            addDenseBlockPatternTriplets(
                std::vector<int>(function.globalDofs.begin(), function.globalDofs.end()),
                &patternTriplets);
        }
        for (const ModalElementLineMassFunction& function : data->lineFunctions) {
            addDenseBlockPatternTriplets(
                std::vector<int>(function.globalDofs.begin(), function.globalDofs.end()),
                &patternTriplets);
        }
        for (const ModalElementBeamMassFunction& function : data->beamFunctions) {
            addDenseBlockPatternTriplets(
                std::vector<int>(function.globalDofs.begin(), function.globalDofs.end()),
                &patternTriplets);
        }
        for (const ModalElementMembraneMassFunction& function : data->membraneFunctions) {
            addDenseBlockPatternTriplets(
                std::vector<int>(function.globalDofs.begin(), function.globalDofs.end()),
                &patternTriplets);
        }
    }

    SparseMassAssemblyCache cache;
    cache.patternMatrix.resize(dofNumber, dofNumber);
    cache.patternMatrix.setFromTriplets(patternTriplets.begin(), patternTriplets.end());
    cache.patternMatrix.makeCompressed();
    if (cache.patternMatrix.valuePtr() != nullptr) {
        std::fill(cache.patternMatrix.valuePtr(),
                  cache.patternMatrix.valuePtr() + cache.patternMatrix.nonZeros(),
                  0.0);
    }

    const auto valueIndexByKey = sparseValueIndexMap(cache.patternMatrix);
    cache.remainingNonzeroValueIndices.reserve(static_cast<std::size_t>(remainingMassSparsity.nnz()));
    const std::vector<casadi_int> colind = remainingMassSparsity.get_colind();
    const std::vector<casadi_int> rows = remainingMassSparsity.get_row();
    if (colind.size() == static_cast<std::size_t>(remainingMassSparsity.size2() + 1)
        && rows.size() == static_cast<std::size_t>(remainingMassSparsity.nnz())) {
        for (casadi_int col = 0; col < remainingMassSparsity.size2(); ++col) {
            const casadi_int begin = colind[static_cast<std::size_t>(col)];
            const casadi_int end = colind[static_cast<std::size_t>(col + 1)];
            for (casadi_int nz = begin; nz < end; ++nz) {
                if (nz < 0 || nz >= static_cast<casadi_int>(rows.size())) {
                    continue;
                }
                const casadi_int row = rows[static_cast<std::size_t>(nz)];
                const auto found = valueIndexByKey.find(
                    sparsePatternKey(static_cast<int>(row), static_cast<int>(col)));
                cache.remainingNonzeroValueIndices.push_back(
                    found == valueIndexByKey.end() ? -1 : found->second);
            }
        }
    }

    buildModalMassPatternEntries(data, valueIndexByKey);
    return cache;
}

SparseMatrix evaluateCachedSparseMassMatrix(const SparseMassAssemblyCache& cache,
                                            const casadi::DM& remainingMass,
                                            const std::shared_ptr<ModalElementMassSystemData>& elementData,
                                            bool consistent) {
    SparseMatrix result = cache.patternMatrix;
    if (result.valuePtr() != nullptr) {
        std::fill(result.valuePtr(), result.valuePtr() + result.nonZeros(), 0.0);
    }

    const std::vector<double> remainingValues = remainingMass.get_nonzeros();
    const std::size_t copyCount =
        std::min(remainingValues.size(), cache.remainingNonzeroValueIndices.size());
    double* values = result.valuePtr();
    if (values != nullptr) {
        for (std::size_t idx = 0; idx < copyCount; ++idx) {
            const int valueIndex = cache.remainingNonzeroValueIndices[idx];
            if (valueIndex >= 0) {
                values[valueIndex] += remainingValues[idx];
            }
        }
    }

    if (elementData) {
        addElementMassSparseValues(*elementData, consistent, &result);
    }
    return result;
}

Matrix beamReferenceRotation(const BeamElementRecord& beam) {
    Vector3 ex = beam.referenceEnd - beam.referenceStart;
    if (ex.squaredNorm() <= 1.0e-24) {
        return Matrix::Identity(3, 3);
    }
    ex.normalize();
    Vector3 ey = beam.referenceAxisY;
    if (ey.squaredNorm() <= 1.0e-24 || std::abs(ex.dot(ey.normalized())) > 0.98) {
        ey = std::abs(ex.dot(Vector3(0.0, 0.0, 1.0))) > 0.98
                 ? Vector3(0.0, 1.0, 0.0)
                 : Vector3(0.0, 0.0, 1.0);
    }
    ey = ey - ex * ex.dot(ey);
    if (ey.squaredNorm() <= 1.0e-24) {
        ey = Vector3(0.0, 1.0, 0.0) - ex * ex.dot(Vector3(0.0, 1.0, 0.0));
    }
    ey.normalize();
    const Vector3 ez = ex.cross(ey).normalized();
    Matrix rotation = Matrix::Zero(3, 3);
    rotation.col(0) = ex;
    rotation.col(1) = ey;
    rotation.col(2) = ez;
    return rotation;
}

casadi::SX numericMatrixTimesSx(const Matrix& matrix, const casadi::SX& vector) {
    casadi::SX result = casadi::SX::zeros(matrix.rows(), 1);
    for (int row = 0; row < matrix.rows(); ++row) {
        for (int col = 0; col < matrix.cols(); ++col) {
            const double value = matrix(row, col);
            if (value != 0.0) {
                result(row) = result(row) + value * vector(col);
            }
        }
    }
    return result;
}

Matrix beamLocalConsistentMass(double density,
                               double area,
                               double inertiaY,
                               double inertiaZ,
                               double torsionConstant,
                               double length) {
    Matrix m = Matrix::Zero(12, 12);
    if (!(density > 0.0) || !(area > 0.0) || !(length > 1.0e-12)) {
        return m;
    }
    const double L = length;
    const double mu = density * area;
    const double a = mu * L / 420.0;

    m(0, 0) = 140.0 * a;
    m(0, 6) = 70.0 * a;
    m(6, 0) = 70.0 * a;
    m(6, 6) = 140.0 * a;

    const double massPolarInertia = inertiaY > 0.0 || inertiaZ > 0.0
                                        ? std::max(0.0, inertiaY) + std::max(0.0, inertiaZ)
                                        : std::max(0.0, torsionConstant);
    const double torsion = density * massPolarInertia * L / 6.0;
    m(3, 3) = 2.0 * torsion;
    m(3, 9) = torsion;
    m(9, 3) = torsion;
    m(9, 9) = 2.0 * torsion;

    auto addBending = [&m, a, L](int v1, int r1, int v2, int r2, double sign) {
        m(v1, v1) += 156.0 * a;
        m(v1, r1) += sign * 22.0 * L * a;
        m(v1, v2) += 54.0 * a;
        m(v1, r2) += -sign * 13.0 * L * a;
        m(r1, v1) += sign * 22.0 * L * a;
        m(r1, r1) += 4.0 * L * L * a;
        m(r1, v2) += sign * 13.0 * L * a;
        m(r1, r2) += -3.0 * L * L * a;
        m(v2, v1) += 54.0 * a;
        m(v2, r1) += sign * 13.0 * L * a;
        m(v2, v2) += 156.0 * a;
        m(v2, r2) += -sign * 22.0 * L * a;
        m(r2, v1) += -sign * 13.0 * L * a;
        m(r2, r1) += -3.0 * L * L * a;
        m(r2, v2) += -sign * 22.0 * L * a;
        m(r2, r2) += 4.0 * L * L * a;
    };
    addBending(1, 5, 7, 11, 1.0);
    addBending(2, 4, 8, 10, -1.0);

    const double rotaryY = density * std::max(0.0, inertiaY) * L / 6.0;
    const double rotaryZ = density * std::max(0.0, inertiaZ) * L / 6.0;
    m(4, 4) += 2.0 * rotaryY;
    m(4, 10) += rotaryY;
    m(10, 4) += rotaryY;
    m(10, 10) += 2.0 * rotaryY;
    m(5, 5) += 2.0 * rotaryZ;
    m(5, 11) += rotaryZ;
    m(11, 5) += rotaryZ;
    m(11, 11) += 2.0 * rotaryZ;

    return 0.5 * (m + m.transpose());
}

Matrix beamLocalLumpedMass(double density,
                           double area,
                           double inertiaY,
                           double inertiaZ,
                           double torsionConstant,
                           double length) {
    Matrix m = Matrix::Zero(12, 12);
    if (!(density > 0.0) || !(area > 0.0) || !(length > 1.0e-12)) {
        return m;
    }
    const double L = length;
    const double mass = density * area * L;
    for (int idx = 0; idx < 3; ++idx) {
        m(idx, idx) = 0.5 * mass;
        m(6 + idx, 6 + idx) = 0.5 * mass;
    }

    const double massPolarInertia = inertiaY > 0.0 || inertiaZ > 0.0
                                        ? std::max(0.0, inertiaY) + std::max(0.0, inertiaZ)
                                        : std::max(0.0, torsionConstant);
    const double rotaryX = density * massPolarInertia * L;
    const double rotaryY = density * std::max(0.0, inertiaY) * L;
    const double rotaryZ = density * std::max(0.0, inertiaZ) * L;
    m(3, 3) = 0.5 * rotaryX;
    m(4, 4) = 0.5 * rotaryY;
    m(5, 5) = 0.5 * rotaryZ;
    m(9, 9) = 0.5 * rotaryX;
    m(10, 10) = 0.5 * rotaryY;
    m(11, 11) = 0.5 * rotaryZ;

    return m;
}

int lineBodyRowCount(const SolverTables& tables) {
    return tables.elementTable.rows() - static_cast<int>(tables.lineElementIds.size());
}

int bodyDofWidth(int solverType) {
    if (solverType == 3 || solverType == 6) {
        return 6;
    }
    if (solverType == 2) {
        return 5;
    }
    if (solverType == 4) {
        return 3;
    }
    return 0;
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

bool makeModalElementLineMassFunction(const SolverTables& tables,
                                      const FreeSingleNodeRecordIndex& freeNodes,
                                      int row,
                                      double mass,
                                      ModalElementLineMassFunction* function) {
    if (function == nullptr || row < 0 || row >= tables.elementTable.rows() || !(mass > 0.0)) {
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
    function->mass = mass;
    return true;
}

bool validBeamElementForModalElementMass(const BeamElementRecord& beam) {
    return beam.startBaseIndex >= 0
           && beam.endBaseIndex >= 0
           && !beam.startUsesRigidBodyKinematics
           && !beam.endUsesRigidBodyKinematics
           && beam.startSolverNodeId > 0
           && beam.endSolverNodeId > 0
           && beam.referenceLength > 1.0e-12
           && beam.density > 0.0
           && beam.area > 0.0;
}

bool validBeamElementForModalElementMass(const BeamElementRecord& beam, int dofNumber) {
    return validBeamElementForModalElementMass(beam)
           && beam.startBaseIndex + 5 < dofNumber
           && beam.endBaseIndex + 5 < dofNumber;
}

bool makeModalElementNodeMassFunction(const BodyRecord& record,
                                      int dofNumber,
                                      ModalElementNodeMassFunction* function) {
    if (function == nullptr
        || !(record.mass > 0.0)
        || record.activeSubnodeIds.empty()
        || record.baseIndex < 0
        || !(record.solverType == 4 || record.solverType == 6)
        || record.solverNodeIds.size() != 1
        || record.baseIndex + 2 >= dofNumber) {
        return false;
    }
    for (int idx = 0; idx < 3; ++idx) {
        function->globalDofs[static_cast<std::size_t>(idx)] = record.baseIndex + idx;
    }
    function->mass = record.mass;
    return true;
}

bool makeModalElementMembraneMassFunction(const SolverTables& tables,
                                          const FreeSingleNodeRecordIndex& freeNodes,
                                          int row,
                                          double mass,
                                          ModalElementMembraneMassFunction* function) {
    if (function == nullptr
        || row < 0
        || row >= tables.membraneTable.rows()
        || tables.membraneTable.cols() < 11
        || !(mass > 0.0)) {
        return false;
    }

    std::array<const BodyRecord*, 3> records{};
    for (int nodeIdx = 0; nodeIdx < 3; ++nodeIdx) {
        const int solverNodeId =
            static_cast<int>(std::llround(tables.membraneTable(row, 8 + nodeIdx)));
        records[static_cast<std::size_t>(nodeIdx)] = freeNodes.find(solverNodeId);
        if (records[static_cast<std::size_t>(nodeIdx)] == nullptr) {
            return false;
        }
    }

    for (int nodeIdx = 0; nodeIdx < 3; ++nodeIdx) {
        const BodyRecord* record = records[static_cast<std::size_t>(nodeIdx)];
        for (int dof = 0; dof < 3; ++dof) {
            function->globalDofs[static_cast<std::size_t>(3 * nodeIdx + dof)] =
                record->baseIndex + dof;
        }
    }
    function->mass = mass;
    return true;
}

ModalElementMassSystemData buildModalElementMassPlan(const SolverTables& tables,
                                                     bool consistent,
                                                     ModalMassSkipPlan* skipPlan,
                                                     std::vector<QString>* warnings,
                                                     int dofNumber) {
    ModalElementMassSystemData data;
    data.dofNumber = dofNumber;
    if (skipPlan == nullptr) {
        return data;
    }

    for (int recordIndex = 0; recordIndex < static_cast<int>(tables.bodyRecords.size()); ++recordIndex) {
        const BodyRecord& record = tables.bodyRecords[static_cast<std::size_t>(recordIndex)];
        ModalElementNodeMassFunction nodeFunction;
        if (makeModalElementNodeMassFunction(record, dofNumber, &nodeFunction)) {
            data.nodeFunctions.push_back(std::move(nodeFunction));
            skipPlan->bodyMassRecordIndices.insert(recordIndex);
        }
    }

    const FreeSingleNodeRecordIndex freeNodes(tables);
    const int bodyRowCount = lineBodyRowCount(tables);
    for (int lineIdx = 0; lineIdx < static_cast<int>(tables.lineElementIds.size()); ++lineIdx) {
        if (tables.axialSprings.contains(lineIdx)) continue; // Dedicated endpoint kinetic energy below.
        const int row = bodyRowCount + lineIdx;
        const double mass = lineIdx < static_cast<int>(tables.lineElementMasses.size())
                                ? tables.lineElementMasses[static_cast<std::size_t>(lineIdx)]
                                : 0.0;
        if (!(mass > 0.0)) {
            if (warnings != nullptr) {
                warnings->push_back(QStringLiteral("Line element row %1 has zero modal mass.").arg(row + 1));
            }
            continue;
        }
        ModalElementLineMassFunction lineFunction;
        if (makeModalElementLineMassFunction(tables, freeNodes, row, mass, &lineFunction)) {
            data.lineFunctions.push_back(std::move(lineFunction));
            skipPlan->lineRows.insert(row);
        }
    }

    for (int row = 0; row < tables.membraneTable.rows(); ++row) {
        const double mass =
            row < static_cast<int>(tables.membraneElementMasses.size())
                ? tables.membraneElementMasses[static_cast<std::size_t>(row)]
                : 0.0;
        if (!(mass > 0.0)) {
            if (warnings != nullptr) {
                warnings->push_back(QStringLiteral("Membrane element row %1 has zero modal mass.").arg(row + 1));
            }
            continue;
        }
        ModalElementMembraneMassFunction membraneFunction;
        if (makeModalElementMembraneMassFunction(tables, freeNodes, row, mass, &membraneFunction)) {
            data.membraneFunctions.push_back(std::move(membraneFunction));
            skipPlan->membraneRows.insert(row);
        }
    }

    const bool allBeamsValid =
        !tables.beamElementRecords.empty()
        && std::all_of(tables.beamElementRecords.begin(),
                       tables.beamElementRecords.end(),
                       [dofNumber](const BeamElementRecord& beam) {
                           return validBeamElementForModalElementMass(beam, dofNumber);
                       });
    if (allBeamsValid) {
        data.beamFunctions.reserve(tables.beamElementRecords.size());
        for (const BeamElementRecord& beam : tables.beamElementRecords) {
            ModalElementBeamMassFunction beamFunction;
            for (int idx = 0; idx < 6; ++idx) {
                beamFunction.globalDofs[static_cast<std::size_t>(idx)] = beam.startBaseIndex + idx;
                beamFunction.globalDofs[static_cast<std::size_t>(6 + idx)] = beam.endBaseIndex + idx;
            }
            if (consistent) {
                const Matrix rotation = beamReferenceRotation(beam);
                Matrix transform = Matrix::Zero(12, 12);
                const Matrix block = rotation.transpose();
                for (int blockIdx = 0; blockIdx < 4; ++blockIdx) {
                    transform.block(3 * blockIdx, 3 * blockIdx, 3, 3) = block;
                }
                const Matrix localMass = beamLocalConsistentMass(beam.density,
                                                                 beam.area,
                                                                 beam.inertiaY,
                                                                 beam.inertiaZ,
                                                                 beam.torsionConstant,
                                                                 beam.referenceLength);
                beamFunction.localMass = transform.transpose() * localMass * transform;
            } else {
                const Matrix rotation = beamReferenceRotation(beam);
                Matrix transform = Matrix::Zero(12, 12);
                const Matrix block = rotation.transpose();
                for (int blockIdx = 0; blockIdx < 4; ++blockIdx) {
                    transform.block(3 * blockIdx, 3 * blockIdx, 3, 3) = block;
                }
                const Matrix localMass = beamLocalLumpedMass(beam.density,
                                                             beam.area,
                                                             beam.inertiaY,
                                                             beam.inertiaZ,
                                                             beam.torsionConstant,
                                                             beam.referenceLength);
                beamFunction.localMass = transform.transpose() * localMass * transform;
            }
            data.beamFunctions.push_back(std::move(beamFunction));
        }
        skipPlan->skipBeams = true;
    }

    if (!data.nodeFunctions.empty()) {
        data.nodeUnitMass = evaluateUnitLocalMass(makeNodeMassFunction(), 3);
    }
    if (!data.lineFunctions.empty()) {
        data.lineConsistentUnitMass = evaluateUnitLocalMass(makeLineMassFunction(true), 6);
        data.lineLumpedUnitMass = evaluateUnitLocalMass(makeLineMassFunction(false), 6);
    }
    if (!data.membraneFunctions.empty()) {
        data.membraneConsistentUnitMass = evaluateUnitLocalMass(makeMembraneMassFunction(true), 9);
        data.membraneLumpedUnitMass = evaluateUnitLocalMass(makeMembraneMassFunction(false), 9);
    }
    return data;
}

std::unordered_map<int, std::vector<int>> buildSolverNodeDofMap(const SolverTables& tables) {
    std::unordered_map<int, std::vector<int>> map;
    for (const BodyRecord& record : tables.bodyRecords) {
        const int width = bodyDofWidth(record.solverType);
        if (record.baseIndex < 0 || width <= 0) {
            continue;
        }
        std::vector<int> dofs;
        dofs.reserve(static_cast<std::size_t>(width));
        for (int idx = 0; idx < width; ++idx) {
            dofs.push_back(record.baseIndex + idx);
        }
        for (int solverNodeId : record.solverNodeIds) {
            if (solverNodeId > 0) {
                map[solverNodeId] = dofs;
            }
        }
    }
    return map;
}

void appendUniqueDofs(std::vector<int>* target, const std::vector<int>& source, int dofNumber) {
    if (target == nullptr) {
        return;
    }
    for (int dof : source) {
        if (dof < 0 || dof >= dofNumber) {
            continue;
        }
        if (std::find(target->begin(), target->end(), dof) == target->end()) {
            target->push_back(dof);
        }
    }
}

std::vector<int> dofsForNodes(const std::unordered_map<int, std::vector<int>>& nodeDofs,
                              const std::vector<int>& solverNodeIds,
                              int dofNumber) {
    std::vector<int> dofs;
    for (int solverNodeId : solverNodeIds) {
        const auto it = nodeDofs.find(solverNodeId);
        if (it != nodeDofs.end()) {
            appendUniqueDofs(&dofs, it->second, dofNumber);
        }
    }
    std::sort(dofs.begin(), dofs.end());
    return dofs;
}

casadi::SX localSolverNodeVelocity(const casadi::SX& nodeCoords,
                                   const casadi::SX& q,
                                   const casadi::SX& localQdot,
                                   const std::vector<int>& globalDofs,
                                   int solverNodeIdOneBased) {
    const casadi::SX x = nodeVector(nodeCoords, solverNodeIdOneBased);
    const casadi::SX jac = casadi::SX::jacobian(x, q);
    casadi::SX velocity = casadi::SX::zeros(3, 1);
    for (int localIdx = 0; localIdx < static_cast<int>(globalDofs.size()); ++localIdx) {
        const int dof = globalDofs[static_cast<std::size_t>(localIdx)];
        if (dof < 0 || dof >= static_cast<int>(localQdot.size1())) {
            continue;
        }
        for (int row = 0; row < 3; ++row) {
            velocity(row) = velocity(row) + jac(row, dof) * localQdot(dof);
        }
    }
    return velocity;
}

casadi::SX localQdotAt(const casadi::SX& localQdot,
                       const std::vector<int>& globalDofs,
                       int globalDof) {
    for (int localIdx = 0; localIdx < static_cast<int>(globalDofs.size()); ++localIdx) {
        if (globalDofs[static_cast<std::size_t>(localIdx)] == globalDof) {
            if (globalDof >= 0 && globalDof < static_cast<int>(localQdot.size1())) {
                return localQdot(globalDof);
            }
            return casadi::SX(0);
        }
    }
    return casadi::SX(0);
}

casadi::SX localBeamNodeRotationVelocity(const casadi::SX& localQdot,
                                         const std::vector<int>& globalDofs,
                                         int baseIndex) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    if (baseIndex >= 0) {
        value(0) = localQdotAt(localQdot, globalDofs, baseIndex + 3);
        value(1) = localQdotAt(localQdot, globalDofs, baseIndex + 4);
        value(2) = localQdotAt(localQdot, globalDofs, baseIndex + 5);
    }
    return value;
}

// SI mass properties are relative to the centroid of the active reference points.
// I is the inertia at the COM, expressed in the initial global axes.
using SX = casadi::SX;
using BodyMap = std::unordered_map<int, const BodyRecord *>;

double requiredDouble(const QJsonValue &v) {
    if (!v.isDouble() || !std::isfinite(v.toDouble()))
        throw std::invalid_argument("Robot dynamics: expected finite numeric inputs.");
    return v.toDouble();
}

Vector3 robotVector(const QJsonValue &v) {
    const auto a = v.toArray();
    if (a.size() != 3)
        throw std::invalid_argument("Robot dynamics: expected three components.");
    return Vector3(requiredDouble(a[0]), requiredDouble(a[1]), requiredDouble(a[2]));
}

SX bodyR(const BodyMap &bodies, int id, const SX &q) {
    if (id == 0)
        return SX::eye(3);
    if (!bodies.contains(id))
        throw std::invalid_argument("Robot dynamics: unknown rigid body id.");
    const int i = bodies.at(id)->baseIndex + 3;
    return SX::mtimes(rotationMatrixA1(q(i)),
                      SX::mtimes(rotationMatrixA2(q(i + 1)), rotationMatrixA3(q(i + 2))));
}

SX bodyKinetic(const BodyMap &bodies, int id, const QJsonObject &spec, const SX &q, const SX &v,
               double gravity, SX& weightCorrection) {
    const auto &rec = *bodies.at(id);
    const int i = rec.baseIndex;
    if (!(rec.mass > 0.0))
        throw std::invalid_argument("Specify a positive rigid body mass.");
    const Vector3 offset = spec.contains("com") ? robotVector(spec["com"]) : Vector3::Zero();
    const auto inertia = spec["inertia"].toArray();
    if (inertia.size() != 6)
        throw std::invalid_argument("Inertia must be [Ixx,Iyy,Izz,Ixy,Ixz,Iyz].");
    Eigen::Matrix3d I;
    I << requiredDouble(inertia[0]), requiredDouble(inertia[3]), requiredDouble(inertia[4]),
        requiredDouble(inertia[3]), requiredDouble(inertia[1]), requiredDouble(inertia[5]),
        requiredDouble(inertia[4]), requiredDouble(inertia[5]), requiredDouble(inertia[2]);
    const auto eigen = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(I).eigenvalues().eval();
    if (eigen.minCoeff() <= 0.0 || 2 * eigen.maxCoeff() > I.trace() * (1.0 + 1.e-10))
        throw std::invalid_argument("Nonphysical inertia tensor: check moments and triangle inequality.");
    const SX R = bodyR(bodies, id, q);
    const SX offsetWorld = SX::mtimes(R, vector3(offset.x(), offset.y(), offset.z()));
    const SX center = SX::vertcat({q(i), q(i + 1), q(i + 2)}) + offsetWorld;
    // The static load table already applies mg at the point centroid. Its
    // translational potential stays there; move only the body-weight moment.
    weightCorrection += rec.mass * gravity * offsetWorld(2);
    const SX vc = SX::jtimes(center, q, v);
    const SX spin = SX::mtimes(R.T(), SX::jtimes(R, q, v));
    const SX w = SX::vertcat({spin(2, 1), spin(0, 2), spin(1, 0)});
    SX energy = rec.mass * SX::dot(vc, vc);
    for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
            energy += w(a) * I(a, b) * w(b);
    return 0.5 * energy;
}

// Native channels and legacy JSON must not silently apply the same torque
// twice, even if the axis or the order of the bodies was reversed.
void checkMotorOverlap(const SolverTables& tables, bool useJoints, const QJsonArray& legacy) {
    if (legacy.isEmpty())
        return;
    struct Axis {
        int first, second;
        Vector3 direction;
    };
    std::vector<Axis> axes;
    std::unordered_map<int, int> owner, fixed;
    for (const auto& body : tables.bodyRecords)
        for (int id : body.solverNodeIds)
            owner[id] = body.solverType == 3 || body.solverType == 6 ? body.nodeId : 0;
    const auto& c = tables.constraintTable;
    for (int row = 0; row < c.rows(); ++row) {
        if (c(row, 1) == 1 && c(row, 3) >= 4 && c(row, 3) <= 6)
            fixed[owner[int(c(row, 2))]] |= 1 << (int(c(row, 3)) - 4);
    }
    const auto axis = [&](int a, int b, const Vector3& n) {
        if (fixed[a] == 7) a = 0;
        if (fixed[b] == 7) b = 0;
        return Axis{std::min(a, b), std::max(a, b), n.normalized()};
    };
    if (useJoints) {
        for (const auto& channel : tables.jointMotors) {
            const auto& key = channel.motor.axis;
            if (key == "translation")
                continue;
            const auto& ids = channel.solverIds;
            if (key == "rotation") {
                const Vector3 n = (tables.nodeTable.block<1, 3>(ids.at(1) - 1, 1) -
                                   tables.nodeTable.block<1, 3>(ids.at(0) - 1, 1)).transpose();
                axes.push_back(axis(owner.at(ids[0]), owner.at(ids.at(2)), n));
            } else {
                axes.push_back(axis(owner.at(ids.at(0)), owner.at(ids.at(1)),
                                    Vector3::Unit(key == "x" ? 0 : key == "y" ? 1 : 2)));
            }
        }
    }
    for (const auto& item : legacy) {
        const auto spec = item.toObject();
        const auto current = axis(spec["parent"].toInt(-1), spec["child"].toInt(-1), robotVector(spec["axis"]));
        for (const auto& other : axes) {
            if (other.first == current.first && other.second == current.second &&
                std::abs(other.direction.dot(current.direction)) > 1. - 1.e-10) {
                throw std::invalid_argument("Duplicate motor on the same body pair and axis. "
                                            "Remove the duplicate entry from robotDynamics.motors.");
            }
        }
        axes.push_back(current);
    }
}

// A servo applies virtual work tau * d(theta), with equal and opposite action
// on its two bodies. The hinge itself is imposed by the model constraints.
SX legacyHingeAngle(const BodyMap& bodies, const QJsonObject& spec, const SX& q) {
    const int a = spec["parent"].toInt(-1), b = spec["child"].toInt(-1);
    const Vector3 axis = robotVector(spec["axis"]);
    if (a < 0 || b <= 0 || b == a || axis.norm() < 1.e-12)
        throw std::invalid_argument("Invalid motor body pair or hinge axis.");
    const Vector3 n = axis.normalized(), u = n.unitOrthogonal(), w = n.cross(u);
    const SX ref = vector3(u.x(), u.y(), u.z());
    const SX perp = vector3(w.x(), w.y(), w.z());
    const SX r = SX::mtimes(bodyR(bodies, a, q).T(), SX::mtimes(bodyR(bodies, b, q), ref));
    using std::atan2;
    return atan2(SX::dot(perp, r), SX::dot(ref, r));
}

gt::model::JointMotor legacyMotor(const QJsonObject& spec) {
    gt::model::JointMotor motor;
    motor.kp = requiredDouble(spec["kp"]);
    motor.kd = requiredDouble(spec["kd"]);
    motor.limit = requiredDouble(spec["maxTorque"]);
    if (spec.contains("maxPower")) {
        motor.power = requiredDouble(spec["maxPower"]);
        if (!(motor.power > 0.))
            throw std::invalid_argument("Motor power must be positive.");
    }
    if (spec.contains("maxSpeed")) {
        motor.speed = requiredDouble(spec["maxSpeed"]);
        if (!(motor.speed > 0.))
            throw std::invalid_argument("Motor speed limit must be positive.");
    }
    motor.points.clear();
    for (const auto& point : spec["points"].toArray()) {
        const auto row = point.toArray();
        if (row.size() != 4)
            throw std::invalid_argument("Servo rows: [s,rad,rad/s,Nm].");
        motor.points.push_back(
            {requiredDouble(row[0]), requiredDouble(row[1]), requiredDouble(row[2]), requiredDouble(row[3])});
    }
    return motor;
}

SX actuatorWork(const SX& theta, const gt::model::JointMotor& motor, const SX& q, const SX& v, const SX& time,
                std::vector<SX>* samples) {
    using std::atan2;
    using std::cos;
    using std::fabs;
    using std::fmax;
    using std::fmin;
    using std::sin;
    const SX grad = SX::gradient(theta, q);
    const SX speed = SX::dot(grad, v);
    const double kp = motor.mode == "position" ? motor.kp : 0.;
    const bool powerControl = motor.mode == "power";
    const double kd = motor.mode == "effort" || powerControl ? 0. : motor.kd;
    const double limit = motor.limit;
    const bool linear = motor.axis == "translation";
    if (!(limit > 0.0) || kp < 0.0 || kd < 0.0 || motor.points.empty())
        throw std::invalid_argument("Motor requires an effort limit, nonnegative gains and a trajectory.");
    double lastT = -1, lastPos = 0, lastVel = 0, lastFF = 0;
    SX target = 0, rate = 0, ff = 0;
    for (const auto& [t, pos, vel, feed] : motor.points) {
        if (t < 0.0 || t <= lastT)
            throw std::invalid_argument("Motor times must be increasing.");
        if (lastT < 0.0) {
            target = pos;
            rate = vel;
            ff = feed;
        } else {
            const SX mix = fmax(0.0, fmin(1.0, (time - lastT) / (t - lastT)));
            target += (pos - lastPos) * mix;
            rate += (vel - lastVel) * mix;
            ff += (feed - lastFF) * mix;
        }
        lastT = t;
        lastPos = pos;
        lastVel = vel;
        lastFF = feed;
    }
    // A bounded axis cannot take a shortcut across the principal-angle cut.
    const SX error = linear || motor.limitsEnabled ? SX(target - theta)
                                                  : SX(atan2(sin(target - theta), cos(target - theta)));
    // The sign of a power command sets the drive direction. Dividing by
    // absolute speed brakes a reversing shaft before it accelerates forwards.
    // At rest the effort limit bounds startup, including a zero command.
    const SX speedMagnitude = fmax(fabs(speed), 1.e-10);
    const SX command = powerControl ? SX(ff / speedMagnitude) : SX(kp * error + kd * (rate - speed) + ff);
    SX torque = fmax(-limit, fmin(limit, command));
    if (motor.power > 0.) {
        const SX cap = motor.power / speedMagnitude;
        torque = fmax(-cap, fmin(cap, torque));
    }
    if (motor.speed > 0.) {
        // A hard effort cut can leave the implicit step with no root. Reduce
        // motoring effort continuously over the final 10% of speed. External
        // forces can still back-drive the shaft; braking remains available.
        const SX taper = fmax(0., fmin(1., (motor.speed - fabs(speed)) / (0.1 * motor.speed)));
        torque = SX::if_else(torque * speed > 0., torque * taper, torque);
    }
    if (samples) {
        // Keep the seven-column history. Power mode uses the otherwise
        // unused target-position column for the signed command in watts.
        if (powerControl) {
            target = ff;
            rate = 0.;
        }
        samples->push_back(SX::vertcat({time, target, theta, rate, speed, torque, torque * speed}));
    }
    if (motor.limitsEnabled) {
        // Passive, unilateral end stops are outside the motor envelope and
        // shaft-power measurement. Damping only resists further penetration.
        // Ramp it in over 1% of the allowed travel for a continuous residual.
        const double ramp = 0.01 * (motor.upperLimit - motor.lowerLimit);
        const auto stop = [&](const SX& overtravel, const SX& outwardSpeed) {
            const SX depth = fmax(0., overtravel);
            return motor.limitStiffness * depth +
                   motor.limitDamping * fmin(1., depth / ramp) * fmax(0., outwardSpeed);
        };
        torque += stop(motor.lowerLimit - theta, -speed) - stop(theta - motor.upperLimit, speed);
    }
    return grad * torque;
}

casadi::SX buildRemainingKineticEnergy(const SolverTables& tables,
                                       const casadi::SX& q,
                                       const casadi::SX& qdot,
                                       const casadi::SX& nodeCoords,
                                       const ModalMassSkipPlan& skipPlan,
                                       bool consistent,
                                       std::vector<QString>* warnings) {
    casadi::SX energy = casadi::SX(0);
    const int solverNodeCount = static_cast<int>(tables.nodeTable.rows());
    const int dofNumber = static_cast<int>(q.size1());
    const auto nodeDofs = buildSolverNodeDofMap(tables);

    auto validNode = [solverNodeCount](int nodeId) {
        return nodeId > 0 && nodeId <= solverNodeCount;
    };

    for (int recordIndex = 0; recordIndex < static_cast<int>(tables.bodyRecords.size()); ++recordIndex) {
        if (skipPlan.bodyMassRecordIndices.find(recordIndex) != skipPlan.bodyMassRecordIndices.end()) {
            continue;
        }
        const BodyRecord& record = tables.bodyRecords[static_cast<std::size_t>(recordIndex)];
        if (!(record.mass > 0.0) || record.activeSubnodeIds.empty() || record.solverNodeIds.empty()) {
            continue;
        }
        const double share = record.mass / static_cast<double>(record.solverNodeIds.size());
        for (int solverNodeId : record.solverNodeIds) {
            if (!validNode(solverNodeId)) {
                continue;
            }
            const std::vector<int> dofs = dofsForNodes(nodeDofs, {solverNodeId}, dofNumber);
            if (dofs.empty()) {
                continue;
            }
            const casadi::SX v = localSolverNodeVelocity(nodeCoords, q, qdot, dofs, solverNodeId);
            energy = energy + 0.5 * share * dotSelf(v);
        }
    }

    const int bodyRowCount = lineBodyRowCount(tables);
    for (int lineIdx = 0; lineIdx < static_cast<int>(tables.lineElementIds.size()); ++lineIdx) {
        if (tables.axialSprings.contains(lineIdx)) continue; // Dedicated endpoint kinetic energy below.
        const int row = bodyRowCount + lineIdx;
        if (row < 0 || row >= tables.elementTable.rows()) {
            continue;
        }
        if (skipPlan.lineRows.find(row) != skipPlan.lineRows.end()) {
            continue;
        }
        const std::vector<int> nodes = getNodeSequence(tables.elementTable, row);
        if (nodes.size() < 2) {
            continue;
        }
        const double mass =
            lineIdx < static_cast<int>(tables.lineElementMasses.size())
                ? tables.lineElementMasses[static_cast<std::size_t>(lineIdx)]
                : 0.0;
        if (!(mass > 0.0)) {
            if (warnings != nullptr) {
                warnings->push_back(QStringLiteral("Line element row %1 has zero modal mass.").arg(row + 1));
            }
            continue;
        }
        const int segmentCount = static_cast<int>(nodes.size()) - 1;
        const double segmentMass = mass / static_cast<double>(segmentCount);
        for (int idx = 0; idx < segmentCount; ++idx) {
            const int a = nodes[static_cast<std::size_t>(idx)];
            const int b = nodes[static_cast<std::size_t>(idx + 1)];
            if (!validNode(a) || !validNode(b)) {
                continue;
            }
            const std::vector<int> dofs = dofsForNodes(nodeDofs, {a, b}, dofNumber);
            if (dofs.empty()) {
                continue;
            }
            const casadi::SX va = localSolverNodeVelocity(nodeCoords, q, qdot, dofs, a);
            const casadi::SX vb = localSolverNodeVelocity(nodeCoords, q, qdot, dofs, b);
            if (consistent) {
                energy = energy + segmentMass / 6.0
                                      * (dotSelf(va) + casadi::SX::dot(va, vb) + dotSelf(vb));
            } else {
                energy = energy + 0.25 * segmentMass * (dotSelf(va) + dotSelf(vb));
            }
        }
    }

    for (int row = 0; row < tables.membraneTable.rows(); ++row) {
        if (tables.membraneTable.cols() < 11) {
            continue;
        }
        if (skipPlan.membraneRows.find(row) != skipPlan.membraneRows.end()) {
            continue;
        }
        const double mass =
            row < static_cast<int>(tables.membraneElementMasses.size())
                ? tables.membraneElementMasses[static_cast<std::size_t>(row)]
                : 0.0;
        if (!(mass > 0.0)) {
            if (warnings != nullptr) {
                warnings->push_back(QStringLiteral("Membrane element row %1 has zero modal mass.").arg(row + 1));
            }
            continue;
        }
        const int n1 = static_cast<int>(std::llround(tables.membraneTable(row, 8)));
        const int n2 = static_cast<int>(std::llround(tables.membraneTable(row, 9)));
        const int n3 = static_cast<int>(std::llround(tables.membraneTable(row, 10)));
        if (!validNode(n1) || !validNode(n2) || !validNode(n3)) {
            continue;
        }
        const std::vector<int> dofs = dofsForNodes(nodeDofs, {n1, n2, n3}, dofNumber);
        if (dofs.empty()) {
            continue;
        }
        const casadi::SX v1 = localSolverNodeVelocity(nodeCoords, q, qdot, dofs, n1);
        const casadi::SX v2 = localSolverNodeVelocity(nodeCoords, q, qdot, dofs, n2);
        const casadi::SX v3 = localSolverNodeVelocity(nodeCoords, q, qdot, dofs, n3);
        if (consistent) {
            energy = energy + mass / 12.0
                                  * (dotSelf(v1) + dotSelf(v2) + dotSelf(v3)
                                     + casadi::SX::dot(v1, v2)
                                     + casadi::SX::dot(v1, v3)
                                     + casadi::SX::dot(v2, v3));
        } else {
            energy = energy + mass / 6.0 * (dotSelf(v1) + dotSelf(v2) + dotSelf(v3));
        }
    }

    if (!skipPlan.skipBeams) {
    for (const BeamElementRecord& beam : tables.beamElementRecords) {
        if (!(beam.density > 0.0) || !(beam.area > 0.0) || !(beam.referenceLength > 1.0e-12)) {
            if (warnings != nullptr) {
                warnings->push_back(QStringLiteral("Beam element %1 has zero modal mass.").arg(beam.id));
            }
            continue;
        }
        if (!validNode(beam.startSolverNodeId) || !validNode(beam.endSolverNodeId)) {
            continue;
        }
        const std::vector<int> dofs =
            dofsForNodes(nodeDofs, {beam.startSolverNodeId, beam.endSolverNodeId}, dofNumber);
        if (dofs.empty()) {
            continue;
        }
        const casadi::SX v1 =
            localSolverNodeVelocity(nodeCoords, q, qdot, dofs, beam.startSolverNodeId);
        const casadi::SX v2 =
            localSolverNodeVelocity(nodeCoords, q, qdot, dofs, beam.endSolverNodeId);
        const casadi::SX w1 = localBeamNodeRotationVelocity(qdot, dofs, beam.startBaseIndex);
        const casadi::SX w2 = localBeamNodeRotationVelocity(qdot, dofs, beam.endBaseIndex);
        if (!consistent) {
            const double mass = beam.density * beam.area * beam.referenceLength;
            energy = energy + 0.25 * mass * (dotSelf(v1) + dotSelf(v2));
            continue;
        }
        casadi::SX ve = casadi::SX::zeros(12, 1);
        for (int i = 0; i < 3; ++i) {
            ve(i) = v1(i);
            ve(3 + i) = w1(i);
            ve(6 + i) = v2(i);
            ve(9 + i) = w2(i);
        }
        const Matrix rotation = beamReferenceRotation(beam);
        Matrix transform = Matrix::Zero(12, 12);
        const Matrix block = rotation.transpose();
        for (int blockIdx = 0; blockIdx < 4; ++blockIdx) {
            transform.block(3 * blockIdx, 3 * blockIdx, 3, 3) = block;
        }
        const Matrix localMass = beamLocalConsistentMass(beam.density,
                                                         beam.area,
                                                         beam.inertiaY,
                                                         beam.inertiaZ,
                                                         beam.torsionConstant,
                                                         beam.referenceLength);
        const casadi::SX localVelocity = numericMatrixTimesSx(transform, ve);
        const casadi::SX massVelocity = numericMatrixTimesSx(localMass, localVelocity);
        energy = energy + 0.5 * casadi::SX::dot(localVelocity, massVelocity);
    }
    }

    return energy;
}

} // namespace

namespace gt::analysis {
casadi::SX jointMotorCoordinate(const SolverTables&, const gt::model::MotorChannel&, const casadi::SX&,
                                const casadi::SX&);

void detail::addIdealJointConstraints(CasadiEquilibriumSystem &system, const SolverTables &tables,
                                      int slipCount) {
    // Differentiate λᵀθ(q) once for [Gᵀλ, θ] and twice for the symmetric
    // constraint Jacobian, including the geometric stiffness Σ λᵢ θᵢ''.
    const int n = system.dofNumber, split = system.unknownNumber - slipCount;
    const SX q = SX::sym("q", n);
    const auto coordinates = buildNodeCoordinates(tables, q).first;
    std::vector<SX> axes;
    for (const auto &channel : tables.jointMotors)
        if (channel.motor.mode == "ideal")
            axes.push_back(jointMotorCoordinate(tables, channel, q, coordinates));
    const int k = static_cast<int>(axes.size());
    if (!k)
        return;
    const SX lambda = SX::sym("lambda", k), z = SX::vertcat({q, lambda});
    const SX residual = SX::gradient(SX::dot(lambda, SX::vertcat(axes)), z);
    const casadi::Function reaction("ideal_joint_reaction", std::vector<SX>{z},
                                    std::vector<SX>{SX::densify(residual)});
    const casadi::Function tangent("ideal_joint_tangent", std::vector<SX>{z},
                                   std::vector<SX>{SX::jacobian(residual, z)});
    const auto originalState = [=](const Vector &x) {
        Vector original(split + slipCount);
        original.head(split) = x.head(split);
        original.tail(slipCount) = x.tail(slipCount);
        return original;
    };
    const auto jointState = [=](const Vector &x) {
        Vector local(n + k);
        local.head(n) = x.head(n);
        local.tail(k) = x.segment(split, k);
        return std::vector<casadi::DM>{vectorToDm(local)};
    };
    const auto baseResidual = system.residualFunction;
    system.residualFunction = [=](const Vector &x) {
        const Vector base = baseResidual(originalState(x));
        const auto values = reaction(jointState(x));
        const Eigen::Map<const Vector> local(values[0].ptr(), n + k);
        Vector result(x.size());
        result.head(split) = base.head(split);
        result.head(n) += local.head(n);
        result.segment(split, k) = local.tail(k);
        result.tail(slipCount) = base.tail(slipCount);
        return result;
    };
    const auto sparse = system.sparseJacobianFunction;
    const auto dense = system.jacobianFunction;
    system.sparseJacobianFunction = [=](const Vector &x) {
        const Vector original = originalState(x);
        const SparseMatrix base = sparse ? sparse(original) : SparseMatrix(dense(original).sparseView());
        const SparseMatrix local = dmToSparseMatrix(tangent(jointState(x)).at(0));
        std::vector<Triplet> terms;
        terms.reserve(base.nonZeros() + local.nonZeros());
        const auto insert = [&](const SparseMatrix &matrix, int offset, int gap) {
            for (int col = 0; col < matrix.outerSize(); ++col)
                for (SparseMatrix::InnerIterator it(matrix, col); it; ++it)
                    terms.emplace_back(it.row() < offset ? it.row() : it.row() + gap,
                                       col < offset ? col : col + gap, it.value());
        };
        insert(base, split, k);
        insert(local, n, split - n);
        SparseMatrix combined(x.size(), x.size());
        combined.setFromTriplets(terms.begin(), terms.end());
        return combined;
    };
    system.jacobianFunction = [jac = system.sparseJacobianFunction](const Vector &x) {
        return Matrix(jac(x));
    };
    system.unknownNumber += k;
    system.constraintNumber += k;
    Vector initial = Vector::Zero(system.unknownNumber);
    initial.head(split) = system.initialGuess.head(split);
    initial.tail(slipCount) = system.initialGuess.tail(slipCount);
    system.initialGuess = std::move(initial);
}

ModalMassSystem ModalMassMatrixBuilder::build(const SolverTables& tables,
                                              const ModalMassOptions& options) {
    ModalMassSystem system;
    system.dofNumber = modalDofNumber(tables);
    system.solverNodeCount = static_cast<int>(tables.nodeTable.rows());
    if (system.dofNumber <= 0) {
        system.massMatrixFunction = [](const Vector&) { return Matrix::Zero(0, 0); };
        system.sparseMassMatrixFunction = [](const Vector&) { return SparseMatrix(0, 0); };
        return system;
    }

    const bool consistent =
        options.massModel.trimmed().toLower() != QStringLiteral("lumped");
    casadi::SX q = casadi::SX::sym("q", system.dofNumber, 1);
    casadi::SX qdot = casadi::SX::sym("qdot", system.dofNumber, 1);
    const auto [nodeCoords, initialGuess] = buildNodeCoordinates(tables, q);
    (void)initialGuess;

    std::vector<QString> warnings;
    ModalMassSkipPlan skipPlan;
    auto elementData = std::make_shared<ModalElementMassSystemData>(
        buildModalElementMassPlan(tables,
                                  consistent,
                                  &skipPlan,
                                  &warnings,
                                  system.dofNumber));
    BodyMap bodies;
    for (const auto &body : tables.bodyRecords) {
        if (body.solverType == 3 && body.baseIndex >= 0)
            bodies.emplace(body.nodeId, &body);
    }
    const auto &config = options.robotDynamics;
    for (const auto &key : config.keys()) {
        if ((key != "bodies" && key != "motors" && key != "tensionOnly") || !config[key].isArray())
            throw std::invalid_argument("Expected bodies, motors or tensionOnly arrays.");
    }
    SX kinetic = 0, weightCorrection = 0;
    for (const QJsonValue &item : config["bodies"].toArray()) {
        const auto spec = item.toObject();
        const int id = spec["id"].toInt(-1);
        if (id <= 0 || !bodies.contains(id) ||
            !skipPlan.bodyMassRecordIndices
                 .insert(static_cast<int>(bodies.at(id) - tables.bodyRecords.data()))
                 .second)
            throw std::invalid_argument("Invalid or duplicate body inertia id.");
        kinetic += bodyKinetic(bodies, id, spec, q, qdot, tables.selfWeightAcceleration, weightCorrection);
    }
    // Both translational and body-attached endpoints use the actual node
    // velocities in the current coordinate chart. Split spring mass equally
    // even when ordinary line elements use a consistent mass matrix.
    SX springDissipation = 0;
    if (!tables.axialSprings.isEmpty()) {
        auto rows = tables.axialSprings.keys();
        std::sort(rows.begin(), rows.end());
        std::vector<SX> channels;
        for (int idx : rows) {
            const int row = lineBodyRowCount(tables) + idx;
            const auto nodes = getNodeSequence(tables.elementTable, row);
            if (idx < 0 || idx >= static_cast<int>(tables.lineElementIds.size()) ||
                nodes.size() != 2 || nodes[0] > system.solverNodeCount || nodes[1] > system.solverNodeCount)
                throw std::invalid_argument("Invalid axial spring endpoints.");
            const auto spec = tables.axialSprings.value(idx);
            const double mass = idx < static_cast<int>(tables.lineElementMasses.size())
                ? tables.lineElementMasses[idx] : spec["mass"].toDouble();
            const double rest = tables.elementTable(row, 4);
            const double damping = spec["damping"].toDouble();
            if (!std::isfinite(mass) || mass < 0 || !std::isfinite(rest) || rest <= 0 ||
                !std::isfinite(damping) || damping < 0)
                throw std::invalid_argument("Invalid spring mass, free length or damping.");
            if (!options.buildDynamics && mass == 0) continue;
            const SX a = nodeVector(nodeCoords, nodes[0]), b = nodeVector(nodeCoords, nodes[1]);
            const SX va = SX::jtimes(a, q, qdot), vb = SX::jtimes(b, q, qdot);
            if (mass > 0) kinetic += 0.25 * mass * (dotSelf(va) + dotSelf(vb));
            if (!options.buildDynamics) continue;
            const SX span = b - a;
            const SX length = sqrt(dotSelf(span) + 1e-30);
            const SX rate = SX::dot(span, vb - va) / length;
            channels.push_back(SX::vertcat({length, rate}));
            if (damping <= 0) continue;
            // Rayleigh dissipation: dD/d(qdot) contributes to the residual.
            // The slack side and the free-length boundary have no dashpot.
            SX loss = 0.5 * damping * rate * rate;
            const auto mode = spec["mode"].toString();
            if (mode == "tension") loss = SX::if_else(length > rest, loss, 0.);
            if (mode == "compression") loss = SX::if_else(length < rest, loss, 0.);
            springDissipation += loss;
        }
        if (!channels.empty()) {
            auto response = std::make_shared<casadi::Function>(
                "cgcs_spring_response", std::vector<SX>{q, qdot},
                std::vector<SX>{SX::densify(SX::horzcat(channels))});
            system.springResponse = [response](const Vector& pos, const Vector& velocity) -> Matrix {
                auto values = (*response)(std::vector<casadi::DM>{vectorToDm(pos), vectorToDm(velocity)});
                return dmToMatrix(values.at(0));
            };
        }
    }
    const casadi::SX remainingKineticEnergy =
        kinetic + buildRemainingKineticEnergy(tables, q, qdot, nodeCoords, skipPlan, consistent, &warnings);
    const casadi::SX remainingMassMatrix = gt::analysis::lagrangian::mass(remainingKineticEnergy, qdot);
    // Constant local matrices are already assembled by the sparse cache. Only
    // configuration-dependent kinetic energy contributes to the bias term.
    const bool useJoints = options.enableJointMotors && !tables.jointMotors.empty();
    if (options.buildDynamics &&
        (SX::depends_on(remainingMassMatrix, q) || !config["motors"].toArray().isEmpty() ||
         useJoints || system.springResponse)) {
        const SX acc = SX::sym("acc", system.dofNumber);
        const SX time = SX::sym("time"), dv = SX::sym("dv");
        SX bias = gt::analysis::lagrangian::bias(remainingKineticEnergy, q, qdot) +
                  SX::gradient(weightCorrection, q);
        if (system.springResponse) bias += SX::gradient(springDissipation, qdot);
        checkMotorOverlap(tables, useJoints, config["motors"].toArray());
        for (const QJsonValue &item : config["motors"].toArray())
            bias -= actuatorWork(legacyHingeAngle(bodies, item.toObject(), q), legacyMotor(item.toObject()), q,
                                 qdot, time, nullptr);
        if (useJoints) {
            std::vector<SX> channels;
            for (const auto& channel : tables.jointMotors) {
                const SX theta = jointMotorCoordinate(tables, channel, q, nodeCoords);
                if (channel.motor.mode == "ideal") {
                    // Slots for the prescribed motion and reaction are filled
                    // by the integrator after the constrained solve.
                    const SX speed = SX::jtimes(theta, q, qdot);
                    channels.push_back(SX::vertcat({time, 0., theta, 0., speed, 0., 0.}));
                } else {
                    bias -= actuatorWork(theta, channel.motor, q, qdot, time, &channels);
                }
            }
            auto response =
                std::make_shared<casadi::Function>("cgcs_joint_response", std::vector<SX>{q, qdot, time},
                                                   std::vector<SX>{SX::densify(SX::horzcat(channels))});
            system.motorResponse = [response](const Vector& pos, const Vector& velocity, double t) -> Matrix {
                auto values = (*response)(std::vector<casadi::DM>{vectorToDm(pos), vectorToDm(velocity), t});
                return dmToMatrix(values.at(0));
            };
        }
        const SX tangent =
            SX::jacobian(SX::mtimes(remainingMassMatrix, acc) + bias, q) + dv * SX::jacobian(bias, qdot);
        const auto fn =
            std::make_shared<casadi::Function>("cgcs_inertia", std::vector<SX>{q, qdot, acc, time, dv},
                                               std::vector<SX>{SX::densify(bias), tangent});
        system.velocityBias = [fn](const Vector &pos, const Vector &vel, const Vector &a, double t,
                                   double dvDq, SparseMatrix *jac) -> Vector {
            auto out =
                (*fn)(std::vector<casadi::DM>{vectorToDm(pos), vectorToDm(vel), vectorToDm(a), t, dvDq});
            if (jac)
                *jac = dmToSparseMatrix(out[1]);
            return Eigen::Map<const Vector>(out[0].ptr(), pos.size());
        };
    }
    auto remainingMassFunction = std::make_shared<casadi::Function>(
        "gtm_modal_remaining_mass", std::vector<casadi::SX>{q}, std::vector<casadi::SX>{remainingMassMatrix});
    auto sparseAssemblyCache = std::make_shared<SparseMassAssemblyCache>(
        makeSparseMassAssemblyCache(remainingMassMatrix.sparsity(),
                                    elementData.get(),
                                    system.dofNumber));

    system.warnings = std::move(warnings);
    system.sparseMassMatrixFunction = [elementData,
                                       remainingMassFunction,
                                       sparseAssemblyCache,
                                       consistent](const Vector& qValue) {
        const std::vector<casadi::DM> outputs =
            (*remainingMassFunction)(std::vector<casadi::DM>{vectorToDm(qValue)});
        if (outputs.empty()) {
            SparseMatrix mass = sparseAssemblyCache->patternMatrix;
            if (mass.valuePtr() != nullptr) {
                std::fill(mass.valuePtr(), mass.valuePtr() + mass.nonZeros(), 0.0);
            }
            addElementMassSparseValues(*elementData, consistent, &mass);
            return mass;
        }
        return evaluateCachedSparseMassMatrix(*sparseAssemblyCache,
                                              outputs.front(),
                                              elementData,
                                              consistent);
    };
    system.massMatrixFunction = [sparseFunction = system.sparseMassMatrixFunction,
                                 dofNumber = system.dofNumber](const Vector& qValue) -> Matrix {
        if (!sparseFunction) {
            return Matrix::Zero(dofNumber, dofNumber);
        }
        Matrix mass = Matrix(sparseFunction(qValue));
        if (mass.rows() != dofNumber || mass.cols() != dofNumber) {
            return Matrix::Zero(dofNumber, dofNumber);
        }
        Matrix symmetrized = 0.5 * (mass + mass.transpose());
        return symmetrized;
    };
    return system;
}

} // namespace gt::analysis
