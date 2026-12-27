#include "analysis/MembraneConstitutive.h"
#include "analysis/SensitivityAnalysisService.h"
#include "analysis/PulleyCableTables.h"
#include "model/AxialSpringPotential.h"

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/CorotationalBeamEnergy.h"
#include "analysis/BeamLoadPotential.h"
#include "analysis/JointSpringEnergy.h"
#include "analysis/MembraneMaterial.h"

#include <casadi/casadi.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <QElapsedTimer>

#include <Eigen/SparseLU>
#include <Eigen/SVD>

namespace {

using gt::analysis::BeamElementRecord;
using gt::analysis::BodyRecord;
using gt::analysis::FormFindingResult;
using gt::analysis::InflationLoadRecord;
using gt::analysis::SensitivityOptions;
using gt::analysis::SensitivityParameter;
using gt::analysis::SensitivityResponse;
using gt::analysis::SolverTables;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;
using gt::math::Vector3;

double medianOfPositiveValues(std::vector<double>* values) {
    if (values == nullptr || values->empty()) {
        return 0.0;
    }
    values->erase(std::remove_if(values->begin(),
                                 values->end(),
                                 [](double value) {
                                     return !std::isfinite(value) || value <= 0.0;
                                 }),
                  values->end());
    if (values->empty()) {
        return 0.0;
    }
    const std::size_t middle = values->size() / 2;
    std::nth_element(values->begin(),
                     values->begin() + static_cast<std::ptrdiff_t>(middle),
                     values->end());
    double median = (*values)[middle];
    if (values->size() % 2 == 0 && middle > 0) {
        std::nth_element(values->begin(),
                         values->begin() + static_cast<std::ptrdiff_t>(middle - 1),
                         values->begin() + static_cast<std::ptrdiff_t>(middle));
        median = 0.5 * (median + (*values)[middle - 1]);
    }
    return median;
}

struct EquationRowGroups {
    std::vector<int> translationRows;
    std::vector<int> rotationRows;
    std::vector<int> constraintRows;
};

EquationRowGroups classifyEquationRows(const SolverTables& tables, int dofNumber, int constraintNumber, int unknownNumber) {
    EquationRowGroups groups;
    groups.translationRows.reserve(static_cast<std::size_t>(std::max(0, dofNumber)));
    groups.rotationRows.reserve(static_cast<std::size_t>(std::max(0, dofNumber)));
    groups.constraintRows.reserve(static_cast<std::size_t>(std::max(0, constraintNumber)));

    auto addRow = [&](int row, std::vector<int>* target) {
        if (target == nullptr || row < 0 || row >= dofNumber) {
            return;
        }
        target->push_back(row);
    };

    for (const BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0) {
            continue;
        }
        if (record.solverType == 3 || record.solverType == 6) {
            addRow(record.baseIndex + 0, &groups.translationRows);
            addRow(record.baseIndex + 1, &groups.translationRows);
            addRow(record.baseIndex + 2, &groups.translationRows);
            addRow(record.baseIndex + 3, &groups.rotationRows);
            addRow(record.baseIndex + 4, &groups.rotationRows);
            addRow(record.baseIndex + 5, &groups.rotationRows);
        } else if (record.solverType == 2) {
            addRow(record.baseIndex + 0, &groups.translationRows);
            addRow(record.baseIndex + 1, &groups.translationRows);
            addRow(record.baseIndex + 2, &groups.translationRows);
            addRow(record.baseIndex + 3, &groups.rotationRows);
            addRow(record.baseIndex + 4, &groups.rotationRows);
        } else if (record.solverType == 4) {
            addRow(record.baseIndex + 0, &groups.translationRows);
            addRow(record.baseIndex + 1, &groups.translationRows);
            addRow(record.baseIndex + 2, &groups.translationRows);
        }
    }

    for (int row = dofNumber; row < dofNumber + constraintNumber && row < unknownNumber; ++row) {
        groups.constraintRows.push_back(row);
    }
    return groups;
}

template <typename RowNormAccessor>
double medianSelectedRowNorm(const std::vector<int>& rows, RowNormAccessor&& rowNorm) {
    std::vector<double> values;
    values.reserve(rows.size());
    for (int row : rows) {
        const double norm = rowNorm(row);
        if (std::isfinite(norm) && norm > 0.0) {
            values.push_back(norm);
        }
    }
    return medianOfPositiveValues(&values);
}

Vector sensitivityEquationRowScale(const SolverTables& tables,
                                   int dofNumber,
                                   int constraintNumber,
                                   int unknownNumber,
                                   const Matrix& jacobian) {
    Vector rowScale = Vector::Ones(std::max(0, unknownNumber));
    if (unknownNumber <= 0 || jacobian.rows() != unknownNumber || jacobian.cols() != unknownNumber) {
        return rowScale;
    }

    const EquationRowGroups groups =
        classifyEquationRows(tables, dofNumber, constraintNumber, unknownNumber);
    const auto rowNorm = [&jacobian](int row) {
        return jacobian.row(row).norm();
    };

    std::vector<int> structuralRows;
    structuralRows.reserve(static_cast<std::size_t>(std::max(0, dofNumber)));
    for (int row = 0; row < dofNumber; ++row) {
        structuralRows.push_back(row);
    }

    const double translationMedian = medianSelectedRowNorm(groups.translationRows, rowNorm);
    const double rotationMedian = medianSelectedRowNorm(groups.rotationRows, rowNorm);
    const double structuralMedian = medianSelectedRowNorm(structuralRows, rowNorm);
    const double constraintMedian = medianSelectedRowNorm(groups.constraintRows, rowNorm);

    double rotationScale = 1.0;
    double constraintScale = 1.0;
    if (translationMedian > 0.0 && rotationMedian > 0.0) {
        rotationScale = std::clamp(translationMedian / rotationMedian, 1.0e-3, 1.0e3);
    }
    if (structuralMedian > 0.0 && constraintMedian > 0.0) {
        constraintScale = std::clamp(structuralMedian / constraintMedian, 1.0, 1.0e12);
    }

    for (int row : groups.rotationRows) {
        if (row >= 0 && row < rowScale.size()) {
            rowScale(row) = rotationScale;
        }
    }
    for (int row : groups.constraintRows) {
        if (row >= 0 && row < rowScale.size()) {
            rowScale(row) = constraintScale;
        }
    }
    return rowScale;
}

Vector sensitivityEquationRowScale(const SolverTables& tables,
                                   int dofNumber,
                                   int constraintNumber,
                                   int unknownNumber,
                                   const SparseMatrix& jacobian) {
    Vector rowScale = Vector::Ones(std::max(0, unknownNumber));
    if (unknownNumber <= 0 || jacobian.rows() != unknownNumber || jacobian.cols() != unknownNumber) {
        return rowScale;
    }

    std::vector<double> rowSquaredNorms(static_cast<std::size_t>(unknownNumber), 0.0);
    for (int outer = 0; outer < jacobian.outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(jacobian, outer); it; ++it) {
            const int row = static_cast<int>(it.row());
            if (row >= 0 && row < unknownNumber) {
                rowSquaredNorms[static_cast<std::size_t>(row)] += it.value() * it.value();
            }
        }
    }

    const EquationRowGroups groups =
        classifyEquationRows(tables, dofNumber, constraintNumber, unknownNumber);
    const auto rowNorm = [&rowSquaredNorms](int row) {
        return std::sqrt(rowSquaredNorms[static_cast<std::size_t>(row)]);
    };

    std::vector<int> structuralRows;
    structuralRows.reserve(static_cast<std::size_t>(std::max(0, dofNumber)));
    for (int row = 0; row < dofNumber; ++row) {
        structuralRows.push_back(row);
    }

    const double translationMedian = medianSelectedRowNorm(groups.translationRows, rowNorm);
    const double rotationMedian = medianSelectedRowNorm(groups.rotationRows, rowNorm);
    const double structuralMedian = medianSelectedRowNorm(structuralRows, rowNorm);
    const double constraintMedian = medianSelectedRowNorm(groups.constraintRows, rowNorm);

    double rotationScale = 1.0;
    double constraintScale = 1.0;
    if (translationMedian > 0.0 && rotationMedian > 0.0) {
        rotationScale = std::clamp(translationMedian / rotationMedian, 1.0e-3, 1.0e3);
    }
    if (structuralMedian > 0.0 && constraintMedian > 0.0) {
        constraintScale = std::clamp(structuralMedian / constraintMedian, 1.0, 1.0e12);
    }

    for (int row : groups.rotationRows) {
        if (row >= 0 && row < rowScale.size()) {
            rowScale(row) = rotationScale;
        }
    }
    for (int row : groups.constraintRows) {
        if (row >= 0 && row < rowScale.size()) {
            rowScale(row) = constraintScale;
        }
    }
    return rowScale;
}

void scaleDenseRows(Matrix* matrix, const Vector& rowScale) {
    if (matrix == nullptr || rowScale.size() != matrix->rows()) {
        return;
    }
    for (int row = 0; row < matrix->rows(); ++row) {
        const double scale = rowScale(row);
        if (scale != 1.0) {
            matrix->row(row) *= scale;
        }
    }
}

void scaleSparseRows(SparseMatrix* matrix, const Vector& rowScale) {
    if (matrix == nullptr || rowScale.size() != matrix->rows()) {
        return;
    }
    for (int outer = 0; outer < matrix->outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(*matrix, outer); it; ++it) {
            const int row = static_cast<int>(it.row());
            if (row >= 0 && row < rowScale.size()) {
                const double scale = rowScale(row);
                if (scale != 1.0) {
                    it.valueRef() *= scale;
                }
            }
        }
    }
    matrix->makeCompressed();
}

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

casadi::SX concatVertical(std::initializer_list<casadi::SX> values) {
    return casadi::SX::vertcat(std::vector<casadi::SX>(values));
}

casadi::DM vectorToDm(const Vector& value) {
    casadi::DM result = casadi::DM::zeros(value.size(), 1);
    for (int idx = 0; idx < value.size(); ++idx) {
        result(idx) = value(idx);
    }
    return result;
}

Vector dmToVector(const casadi::DM& value) {
    Vector result(value.size1() * value.size2());
    int offset = 0;
    for (casadi_int col = 0; col < value.size2(); ++col) {
        for (casadi_int row = 0; row < value.size1(); ++row) {
            result(offset++) = static_cast<double>(value(row, col));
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
        for (casadi_int nz = colind[static_cast<std::size_t>(col)];
             nz < colind[static_cast<std::size_t>(col + 1)];
             ++nz) {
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

int countBodies(const std::vector<BodyRecord>& bodyRecords, int solverType) {
    int count = 0;
    for (const BodyRecord& record : bodyRecords) {
        if (record.solverType == solverType && record.baseIndex >= 0) {
            ++count;
        }
    }
    return count;
}

int constraintCount(const SolverTables& tables) {
    int supportNumber = 0;
    int revoluteNumber = 0;
    int sphericalNumber = 0;
    int cylindricalNumber = 0;
    int prismaticNumber = 0;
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
        }
    }
    return supportNumber + 6 * revoluteNumber + 3 * sphericalNumber
           + 5 * cylindricalNumber + 7 * prismaticNumber;
}

int dofCount(const SolverTables& tables) {
    const int rigidBodyNumber = countBodies(tables.bodyRecords, 3);
    const int strutNumber = countBodies(tables.bodyRecords, 2);
    const int beamNodeNumber = countBodies(tables.bodyRecords, 6);
    const int otherNodeNumber = countBodies(tables.bodyRecords, 4);
    return 6 * rigidBodyNumber + 5 * strutNumber + 6 * beamNodeNumber + 3 * otherNodeNumber;
}

int componentIndex(const QString& component) {
    const QString key = component.trimmed().toLower();
    if (key == QStringLiteral("x") || key == QStringLiteral("dx")) {
        return 0;
    }
    if (key == QStringLiteral("y") || key == QStringLiteral("dy")) {
        return 1;
    }
    if (key == QStringLiteral("z") || key == QStringLiteral("dz")) {
        return 2;
    }
    if (key == QStringLiteral("ea")) {
        return 0;
    }
    if (key == QStringLiteral("eiy")) {
        return 1;
    }
    if (key == QStringLiteral("eiz")) {
        return 2;
    }
    if (key == QStringLiteral("gj")) {
        return 3;
    }
    return -1;
}

Vector3 meanPoint(const std::vector<Vector3>& coords) {
    if (coords.empty()) {
        return Vector3::Zero();
    }
    Vector3 mean = Vector3::Zero();
    for (const Vector3& coord : coords) {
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

casadi::SX vector3(double x, double y, double z) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    value(0) = x;
    value(1) = y;
    value(2) = z;
    return value;
}

casadi::SX vector3(const Vector3& value) {
    return vector3(value(0), value(1), value(2));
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

casadi::SX normalize3(const casadi::SX& value) {
    return value / casadiSqrt(dot3(value, value) + 1.0e-16);
}

casadi::SX matrix3FromColumns(const casadi::SX& c0,
                              const casadi::SX& c1,
                              const casadi::SX& c2) {
    casadi::SX matrix = casadi::SX::zeros(3, 3);
    for (int row = 0; row < 3; ++row) {
        matrix(row, 0) = c0(row);
        matrix(row, 1) = c1(row);
        matrix(row, 2) = c2(row);
    }
    return matrix;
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

casadi::SX beamNodeRotationIncrement(const casadi::SX& q, int baseIndex) {
    if (baseIndex < 0) {
        return casadi::SX::eye(3);
    }
    return casadi::SX::mtimes(rotationMatrixA1(q(baseIndex + 3)),
                              casadi::SX::mtimes(rotationMatrixA2(q(baseIndex + 4)),
                                                 rotationMatrixA3(q(baseIndex + 5))));
}

casadi::SX parametricBeamFrameMatrix(const BeamElementRecord& beamElement,
                                     const casadi::SX& referenceStart,
                                     const casadi::SX& referenceEnd) {
    const casadi::SX ex = normalize3(referenceEnd - referenceStart);
    Vector3 ey0 = beamElement.referenceAxisY;
    if (ey0.squaredNorm() <= 1.0e-12) {
        const Vector3 axis = beamElement.referenceEnd - beamElement.referenceStart;
        Vector3 fallbackEx = Vector3(1.0, 0.0, 0.0);
        if (axis.squaredNorm() > 1.0e-12) {
            fallbackEx = axis.normalized();
        }
        ey0 = std::abs(fallbackEx.dot(Vector3(0.0, 0.0, 1.0))) > 0.98
                  ? Vector3(0.0, 1.0, 0.0)
                  : Vector3(0.0, 0.0, 1.0);
    }
    casadi::SX ey = vector3(ey0);
    ey = normalize3(ey - dot3(ey, ex) * ex);
    casadi::SX ez = normalize3(cross3(ex, ey));
    ey = normalize3(cross3(ez, ex));
    return matrix3FromColumns(ex, ey, ez);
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

const BodyRecord* freeSingleNodeRecordForSolverNodeId(const SolverTables& tables, int solverNodeIdOneBased) {
    if (solverNodeIdOneBased <= 0) {
        return nullptr;
    }
    for (const BodyRecord& record : tables.bodyRecords) {
        if ((record.solverType == 4 || record.solverType == 6)
            && record.baseIndex >= 0
            && record.solverNodeIds.size() == 1
            && record.solverNodeIds.front() == solverNodeIdOneBased) {
            return &record;
        }
    }
    return nullptr;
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

casadi::SX vectorFromRow(const casadi::SX& table, int row, int colStart) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    value(0) = table(row, colStart + 0);
    value(1) = table(row, colStart + 1);
    value(2) = table(row, colStart + 2);
    return value;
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
        volume = volume + triangleVolumeExpression(vectorFromRow(modifiedNodeC, n1, 0),
                                                   vectorFromRow(modifiedNodeC, n2, 0),
                                                   vectorFromRow(modifiedNodeC, n3, 0));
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

struct ParameterBinding {
    enum class Kind {
        LineEA,
        LineInitialStrain,
        BeamEA,
        BeamEIy,
        BeamEIz,
        BeamGJ,
        SubnodeCoordinate,
        SupportSubnodeCoordinate,
        // Rigid translation of a whole generalized node (targetId): every solver
        // node of the body, with its supports, by p along `component`.
        NodeTranslation,
        Unsupported
    };
    Kind kind = Kind::Unsupported;
    int targetId = 0;
    int component = -1;
    int tableRow = -1;
    int solverNodeId = 0;
    // NodeTranslation: the body's solver nodes, sorted.
    std::vector<int> solverNodeIds;
    double baseValue = 0.0;
};

struct ResponseBinding {
    enum class Kind {
        SubnodeDisplacement,
        LineInternalForce,
        BeamInternalForce,
        Unsupported
    };
    Kind kind = Kind::Unsupported;
    int targetId = 0;
    int component = -1;
    int tableRow = -1;
    int beamIndex = -1;
    int solverNodeId = 0;
    // A body subnode outside the solve (unreferenced or inactive) follows its
    // body's pose: bodyRecords[bodyRecord].ownedSubnodeIds[ownedIndex].
    int bodyRecord = -1;
    int ownedIndex = -1;
};

struct ParametricSystem {
    int dofNumber = 0;
    int constraintNumber = 0;
    int unknownNumber = 0;
    std::vector<ParameterBinding> parameterBindings;
    std::vector<ResponseBinding> responseBindings;
    Vector parameterValues;
    std::shared_ptr<casadi::Function> residualFunction;
    std::shared_ptr<casadi::Function> jacobianXFunction;
    std::shared_ptr<casadi::Function> jacobianPFunction;
    std::shared_ptr<casadi::Function> responseFunction;
    std::shared_ptr<casadi::Function> responseXFunction;
    std::shared_ptr<casadi::Function> responsePFunction;
};

struct LocalParameterDerivativeFunctions {
    std::shared_ptr<casadi::Function> lineEa;
    std::shared_ptr<casadi::Function> lineInitialStrain;
    std::shared_ptr<casadi::Function> beamEa;
};

QString canonicalKind(const QString& value) {
    return value.trimmed().toLower();
}

int lineRowForElementId(const SolverTables& tables, int elementId) {
    const auto it = std::find(tables.lineElementIds.begin(), tables.lineElementIds.end(), elementId);
    if (it == tables.lineElementIds.end()) {
        return -1;
    }
    const int lineIndex = static_cast<int>(std::distance(tables.lineElementIds.begin(), it));
    return tables.elementTable.rows() - static_cast<int>(tables.lineElementIds.size()) + lineIndex;
}

int beamIndexForElementId(const SolverTables& tables, int elementId) {
    for (int idx = 0; idx < static_cast<int>(tables.beamElementRecords.size()); ++idx) {
        if (tables.beamElementRecords[static_cast<std::size_t>(idx)].id == elementId) {
            return idx;
        }
    }
    return -1;
}

int solverNodeForSubnodeId(const SolverTables& tables, int subnodeId) {
    const auto it = tables.subnodeIdToSolverId.find(subnodeId);
    return it == tables.subnodeIdToSolverId.end() ? 0 : it->second;
}

bool supportReferencesSolverNode(const SolverTables& tables, int solverNodeId) {
    if (solverNodeId <= 0) {
        return false;
    }
    for (int row = 0; row < tables.constraintTable.rows(); ++row) {
        const int type = static_cast<int>(std::llround(tables.constraintTable(row, 1)));
        const int target = static_cast<int>(std::llround(tables.constraintTable(row, 2)));
        if (type == 1 && target == solverNodeId) {
            return true;
        }
    }
    return false;
}

double coordinateBaseValue(const SolverTables& tables, int solverNodeId, int component) {
    if (solverNodeId <= 0
        || solverNodeId > tables.nodeTable.rows()
        || component < 0
        || component >= 3
        || tables.nodeTable.cols() < 4) {
        return 0.0;
    }
    return tables.nodeTable(solverNodeId - 1, 1 + component);
}

using Pulley = std::optional<gt::analysis::PulleyCableRow>;

Pulley pulleyForLine(const SolverTables& tables, int row) {
    if (tables.pulleys.isEmpty() || tables.elementTable(row, 5) < 3.) return {};
    const auto rows = gt::analysis::pulleyCableRows(tables);
    const auto it = rows.find(row);
    return it == rows.end() ? Pulley{} : Pulley{it->second};
}

double referenceLengthForLineRow(const SolverTables& tables, int row) {
    if (row < 0 || row >= tables.elementTable.rows()) {
        return 0.0;
    }
    if (const auto pulley = pulleyForLine(tables, row)) {
        return pulley->length([&](int i) {
            return std::array<double, 3>{tables.nodeTable(i, 1), tables.nodeTable(i, 2), tables.nodeTable(i, 3)};
        });
    }
    const std::vector<int> sequence = getNodeSequence(tables.elementTable, row);
    if (sequence.size() < 2) {
        return 0.0;
    }
    double length = 0.0;
    for (std::size_t idx = 0; idx + 1 < sequence.size(); ++idx) {
        const int a = sequence[idx] - 1;
        const int b = sequence[idx + 1] - 1;
        if (a < 0 || b < 0 || a >= tables.nodeTable.rows() || b >= tables.nodeTable.rows()) {
            continue;
        }
        const Vector3 pa(tables.nodeTable(a, 1), tables.nodeTable(a, 2), tables.nodeTable(a, 3));
        const Vector3 pb(tables.nodeTable(b, 1), tables.nodeTable(b, 2), tables.nodeTable(b, 3));
        length += (pa - pb).norm();
    }
    return length;
}

double lineInitialStrainBaseValue(const SolverTables& tables, int row) {
    if (row < 0 || row >= tables.elementTable.rows()) return 0.;
    return gt::model::initialStrainFromRestLength(referenceLengthForLineRow(tables, row), tables.elementTable(row, 4));
}

ParameterBinding bindParameter(const SolverTables& tables,
                               const SensitivityParameter& parameter,
                               QString* warning) {
    ParameterBinding binding;
    binding.targetId = parameter.targetId;
    const QString kind = canonicalKind(parameter.kind);
    if (kind == QStringLiteral("lineea") || kind == QStringLiteral("line_axial_rigidity")) {
        binding.kind = ParameterBinding::Kind::LineEA;
        binding.tableRow = lineRowForElementId(tables, parameter.targetId);
        if (tables.axialSprings.contains(binding.tableRow-int(tables.elementTable.rows())+int(tables.lineElementIds.size()))) {
            if (warning) *warning = QStringLiteral("Spring parameters cannot be varied as EA or cable strain.");
            binding.kind=ParameterBinding::Kind::Unsupported;
            return binding;
        }
        if (binding.tableRow >= 0) {
            binding.baseValue = tables.elementTable(binding.tableRow, 2);
        }
    } else if (kind == QStringLiteral("lineinitialstrain") || kind == QStringLiteral("line_initial_strain")) {
        binding.kind = ParameterBinding::Kind::LineInitialStrain;
        binding.tableRow = lineRowForElementId(tables, parameter.targetId);
        if (tables.axialSprings.contains(binding.tableRow-int(tables.elementTable.rows())+int(tables.lineElementIds.size()))) {
            if (warning) *warning = QStringLiteral("Spring parameters cannot be varied as EA or cable strain.");
            binding.kind=ParameterBinding::Kind::Unsupported;
            return binding;
        }
        if (binding.tableRow >= 0) {
            const int elemType = static_cast<int>(std::llround(tables.elementTable(binding.tableRow, 1)));
            if (elemType != 1 && warning != nullptr) {
                *warning = QStringLiteral("lineInitialStrain is only valid for type1 line element %1.")
                               .arg(parameter.targetId);
                binding.kind = ParameterBinding::Kind::Unsupported;
                return binding;
            }
            binding.baseValue = lineInitialStrainBaseValue(tables, binding.tableRow);
        }
    } else if (kind == QStringLiteral("beamea")) {
        binding.kind = ParameterBinding::Kind::BeamEA;
        binding.tableRow = beamIndexForElementId(tables, parameter.targetId);
        if (binding.tableRow >= 0) {
            binding.baseValue = tables.beamElementRecords[static_cast<std::size_t>(binding.tableRow)].axialRigidity;
        }
    } else if (kind == QStringLiteral("beameiy")) {
        binding.kind = ParameterBinding::Kind::BeamEIy;
        binding.tableRow = beamIndexForElementId(tables, parameter.targetId);
        if (binding.tableRow >= 0) {
            const BeamElementRecord& beam = tables.beamElementRecords[static_cast<std::size_t>(binding.tableRow)];
            binding.baseValue = beam.elasticModulus * beam.inertiaY;
        }
    } else if (kind == QStringLiteral("beameiz")) {
        binding.kind = ParameterBinding::Kind::BeamEIz;
        binding.tableRow = beamIndexForElementId(tables, parameter.targetId);
        if (binding.tableRow >= 0) {
            const BeamElementRecord& beam = tables.beamElementRecords[static_cast<std::size_t>(binding.tableRow)];
            binding.baseValue = beam.elasticModulus * beam.inertiaZ;
        }
    } else if (kind == QStringLiteral("beamgj")) {
        binding.kind = ParameterBinding::Kind::BeamGJ;
        binding.tableRow = beamIndexForElementId(tables, parameter.targetId);
        if (binding.tableRow >= 0) {
            binding.baseValue = tables.beamElementRecords[static_cast<std::size_t>(binding.tableRow)].torsionalRigidity;
        }
    } else if (kind == QStringLiteral("subnodecoordinate") || kind == QStringLiteral("subnode_coordinate")) {
        binding.kind = ParameterBinding::Kind::SubnodeCoordinate;
        binding.component = componentIndex(parameter.component);
        binding.solverNodeId = solverNodeForSubnodeId(tables, parameter.targetId);
        binding.baseValue = coordinateBaseValue(tables, binding.solverNodeId, binding.component);
    } else if (kind == QStringLiteral("supportsubnodecoordinate")
               || kind == QStringLiteral("support_subnode_coordinate")) {
        binding.kind = ParameterBinding::Kind::SupportSubnodeCoordinate;
        binding.component = componentIndex(parameter.component);
        binding.solverNodeId = solverNodeForSubnodeId(tables, parameter.targetId);
        binding.baseValue = coordinateBaseValue(tables, binding.solverNodeId, binding.component);
        if (!supportReferencesSolverNode(tables, binding.solverNodeId) && warning != nullptr) {
            *warning = QStringLiteral("supportSubnodeCoordinate target %1 is not referenced by a support constraint.")
                           .arg(parameter.targetId);
            binding.kind = ParameterBinding::Kind::Unsupported;
            return binding;
        }
    } else if (kind == QStringLiteral("nodetranslation") || kind == QStringLiteral("node_translation")) {
        binding.kind = ParameterBinding::Kind::NodeTranslation;
        binding.component = componentIndex(parameter.component);
        // A body none of whose subnodes takes part in this solve is valid and moves nothing.
        const auto record = std::find_if(tables.bodyRecords.begin(), tables.bodyRecords.end(),
                                         [&](const BodyRecord& body) { return body.nodeId == parameter.targetId; });
        if (record != tables.bodyRecords.end()) {
            binding.tableRow = static_cast<int>(record - tables.bodyRecords.begin());
            binding.solverNodeIds = record->solverNodeIds;
            std::sort(binding.solverNodeIds.begin(), binding.solverNodeIds.end());
        }
        binding.baseValue = 0.0;
    }

    if (binding.kind == ParameterBinding::Kind::Unsupported && warning != nullptr) {
        *warning = QStringLiteral("Unsupported sensitivity parameter kind '%1'.").arg(parameter.kind);
    } else if ((binding.kind == ParameterBinding::Kind::LineEA
                || binding.kind == ParameterBinding::Kind::LineInitialStrain)
               && binding.tableRow < 0
               && warning != nullptr) {
        *warning = QStringLiteral("Line element %1 was not found for sensitivity parameter '%2'.")
                       .arg(parameter.targetId)
                       .arg(parameter.kind);
    } else if ((binding.kind == ParameterBinding::Kind::BeamEA
                || binding.kind == ParameterBinding::Kind::BeamEIy
                || binding.kind == ParameterBinding::Kind::BeamEIz
                || binding.kind == ParameterBinding::Kind::BeamGJ)
               && binding.tableRow < 0
               && warning != nullptr) {
        *warning = QStringLiteral("Beam element %1 was not found for sensitivity parameter '%2'.")
                       .arg(parameter.targetId)
                       .arg(parameter.kind);
    } else if ((binding.kind == ParameterBinding::Kind::SubnodeCoordinate
                || binding.kind == ParameterBinding::Kind::SupportSubnodeCoordinate)
               && (binding.solverNodeId <= 0 || binding.component < 0)
               && warning != nullptr) {
        *warning = QStringLiteral("Invalid subnode coordinate sensitivity parameter for target %1 component '%2'.")
                       .arg(parameter.targetId)
                       .arg(parameter.component);
    } else if (binding.kind == ParameterBinding::Kind::NodeTranslation
               && (binding.tableRow < 0 || binding.component < 0)
               && warning != nullptr) {
        *warning = QStringLiteral("Invalid node translation sensitivity parameter for node %1 component '%2'.")
                       .arg(parameter.targetId)
                       .arg(parameter.component);
    }

    if (std::isfinite(parameter.baseValue)) {
        binding.baseValue = parameter.baseValue;
    }
    return binding;
}

ResponseBinding bindResponse(const SolverTables& tables,
                             const SensitivityResponse& response,
                             QString* warning) {
    ResponseBinding binding;
    binding.targetId = response.targetId;
    const QString kind = canonicalKind(response.kind);
    if (kind == QStringLiteral("subnodedisplacement")
        || kind == QStringLiteral("subnode_displacement")) {
        binding.kind = ResponseBinding::Kind::SubnodeDisplacement;
        binding.component = componentIndex(response.component);
        binding.solverNodeId = solverNodeForSubnodeId(tables, response.targetId);
        for (int row = 0; binding.solverNodeId <= 0 && row < static_cast<int>(tables.bodyRecords.size()); ++row) {
            const BodyRecord& record = tables.bodyRecords[static_cast<std::size_t>(row)];
            const auto owned = std::find(record.ownedSubnodeIds.begin(), record.ownedSubnodeIds.end(), response.targetId);
            if (record.baseIndex >= 0 && owned != record.ownedSubnodeIds.end()
                && (record.solverType == 2 || record.solverType == 3 || record.solverType == 4)) {
                binding.bodyRecord = row;
                binding.ownedIndex = static_cast<int>(owned - record.ownedSubnodeIds.begin());
                break;
            }
        }
    } else if (kind == QStringLiteral("internalforce")
               || kind == QStringLiteral("lineinternalforce")
               || kind == QStringLiteral("line_internal_force")) {
        binding.tableRow = lineRowForElementId(tables, response.targetId);
        if (binding.tableRow >= 0) {
            binding.kind = ResponseBinding::Kind::LineInternalForce;
        } else {
            binding.beamIndex = beamIndexForElementId(tables, response.targetId);
            if (binding.beamIndex >= 0) {
                binding.kind = ResponseBinding::Kind::BeamInternalForce;
            }
        }
    } else if (kind == QStringLiteral("beaminternalforce")
               || kind == QStringLiteral("beam_internal_force")) {
        binding.kind = ResponseBinding::Kind::BeamInternalForce;
        binding.beamIndex = beamIndexForElementId(tables, response.targetId);
    }

    if (binding.kind == ResponseBinding::Kind::Unsupported && warning != nullptr) {
        *warning = QStringLiteral("Unsupported sensitivity response kind '%1'.").arg(response.kind);
    } else if (binding.kind == ResponseBinding::Kind::SubnodeDisplacement
               && ((binding.solverNodeId <= 0 && binding.bodyRecord < 0) || binding.component < 0)
               && warning != nullptr) {
        *warning = QStringLiteral("Invalid subnode displacement response for target %1 component '%2'.")
                       .arg(response.targetId)
                       .arg(response.component);
    } else if (binding.kind == ResponseBinding::Kind::BeamInternalForce
               && binding.beamIndex < 0
               && warning != nullptr) {
        *warning = QStringLiteral("Beam element %1 was not found for internalForce response.")
                       .arg(response.targetId);
    }
    return binding;
}

casadi::SX parameterValue(const std::vector<ParameterBinding>& bindings,
                          const casadi::SX& p,
                          ParameterBinding::Kind kind,
                          int targetRow,
                          double fallback) {
    for (int idx = 0; idx < static_cast<int>(bindings.size()); ++idx) {
        const ParameterBinding& binding = bindings[static_cast<std::size_t>(idx)];
        if (binding.kind == kind && binding.tableRow == targetRow) {
            return p(idx);
        }
    }
    return casadi::SX(fallback);
}

// The node's coordinate parameter (else `fallback`) plus the translations of
// the body it belongs to.
casadi::SX coordinateParameterValue(const std::vector<ParameterBinding>& bindings,
                                    const casadi::SX& p,
                                    int solverNodeId,
                                    int component,
                                    double fallback) {
    casadi::SX coordinate(fallback);
    casadi::SX translation;
    bool coordinateFound = false;
    bool translated = false;
    for (int idx = 0; idx < static_cast<int>(bindings.size()); ++idx) {
        const ParameterBinding& binding = bindings[static_cast<std::size_t>(idx)];
        if (binding.component != component) {
            continue;
        }
        if ((binding.kind == ParameterBinding::Kind::SubnodeCoordinate
             || binding.kind == ParameterBinding::Kind::SupportSubnodeCoordinate)
            && binding.solverNodeId == solverNodeId) {
            if (!coordinateFound) {
                coordinate = p(idx);
                coordinateFound = true;
            }
        } else if (binding.kind == ParameterBinding::Kind::NodeTranslation
                   && std::binary_search(binding.solverNodeIds.begin(), binding.solverNodeIds.end(), solverNodeId)) {
            translation = translated ? translation + p(idx) : p(idx);
            translated = true;
        }
    }
    return translated ? coordinate + translation : coordinate;
}

casadi::SX parametricReferenceCoord(const SolverTables& tables,
                                    const std::vector<ParameterBinding>& bindings,
                                    const casadi::SX& p,
                                    int solverNodeId) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    if (solverNodeId <= 0 || solverNodeId > tables.nodeTable.rows() || tables.nodeTable.cols() < 4) {
        return value;
    }
    for (int component = 0; component < 3; ++component) {
        value(component) =
            coordinateParameterValue(bindings,
                                     p,
                                     solverNodeId,
                                     component,
                                     tables.nodeTable(solverNodeId - 1, 1 + component));
    }
    return value;
}

casadi::SX parametricReferenceCoordForBase(const std::vector<ParameterBinding>& bindings,
                                           const SolverTables& tables,
                                           const casadi::SX& p,
                                           int solverNodeId,
                                           const Vector3& fallback) {
    casadi::SX value = casadi::SX::zeros(3, 1);
    for (int component = 0; component < 3; ++component) {
        const double nodeBase = coordinateBaseValue(tables, solverNodeId, component);
        value(component) =
            fallback(component)
            + coordinateParameterValue(bindings, p, solverNodeId, component, nodeBase)
                  - nodeBase;
    }
    return value;
}

casadi::SX parametricReferenceLength(const SolverTables& tables,
                                     const std::vector<ParameterBinding>& bindings,
                                     const casadi::SX& p,
                                     const std::vector<int>& sequence, const Pulley& pulley) {
    if (pulley) {
        return pulley->length([&](int i) {
            const auto xyz = parametricReferenceCoord(tables, bindings, p, i + 1);
            return std::array<casadi::SX, 3>{xyz(0), xyz(1), xyz(2)};
        });
    }
    casadi::SX length = casadi::SX(0);
    for (std::size_t idx = 0; idx + 1 < sequence.size(); ++idx) {
        const casadi::SX a = parametricReferenceCoord(tables, bindings, p, sequence[idx]);
        const casadi::SX b = parametricReferenceCoord(tables, bindings, p, sequence[idx + 1]);
        length = length + norm3(a - b);
    }
    return length;
}

casadi::SX routedLength(const gt::analysis::PulleyCableRow& pulley, const casadi::SX& modifiedNodeC) {
    return pulley.length([&](int i) {
        return std::array<casadi::SX, 3>{modifiedNodeC(i, 0), modifiedNodeC(i, 1), modifiedNodeC(i, 2)};
    });
}

casadi::SX parametricConstraintValue(const SolverTables& tables,
                                     const std::vector<ParameterBinding>& bindings,
                                     const casadi::SX& p,
                                     int row) {
    const int solverNodeId = static_cast<int>(std::llround(tables.constraintTable(row, 2)));
    const int dof = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
    if (dof >= 0 && dof < 3) {
        return coordinateParameterValue(bindings,
                                        p,
                                        solverNodeId,
                                        dof,
                                        tables.constraintTable(row, 4));
    }
    return casadi::SX(tables.constraintTable(row, 4));
}

std::pair<casadi::SX, Vector> buildModifiedNodeCoordinates(const SolverTables& tables,
                                                           const std::vector<ParameterBinding>& bindings,
                                                           const casadi::SX& q,
                                                           const casadi::SX& p) {
    const int solverNodeCount = static_cast<int>(tables.nodeTable.rows());
    casadi::SX modifiedNodeC = casadi::SX::zeros(solverNodeCount, 3);

    int dofNumber = 0;
    for (const BodyRecord& record : tables.bodyRecords) {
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
    for (const BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0 || record.solverNodeIds.empty()) {
            continue;
        }

        std::vector<casadi::SX> activeCoords;
        activeCoords.reserve(record.solverNodeIds.size());
        for (int solverNodeId : record.solverNodeIds) {
            activeCoords.push_back(parametricReferenceCoord(tables, bindings, p, solverNodeId));
        }

        if (record.solverType == 3) {
            const Vector3 center = meanPoint(record.initialActiveCoords);
            initialGuess.segment(record.baseIndex, 3) << center(0), center(1), center(2);
            const casadi::SX translation =
                concatVertical({q(record.baseIndex + 0), q(record.baseIndex + 1), q(record.baseIndex + 2)});
            const casadi::SX rotation =
                casadi::SX::mtimes(rotationMatrixA1(q(record.baseIndex + 3)),
                                   casadi::SX::mtimes(rotationMatrixA2(q(record.baseIndex + 4)),
                                                      rotationMatrixA3(q(record.baseIndex + 5))));
            for (int idx = 0; idx < static_cast<int>(record.solverNodeIds.size()); ++idx) {
                const int solverNodeId = record.solverNodeIds[static_cast<std::size_t>(idx)];
                const Vector3 local = record.initialActiveCoords[static_cast<std::size_t>(idx)] - center;
                const casadi::SX transformed = translation + casadi::SX::mtimes(rotation, vector3(local));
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
            const casadi::SX axisDirection =
                concatVertical({casadiSin(q(record.baseIndex + 4)),
                                -casadiCos(q(record.baseIndex + 4)) * casadiSin(q(record.baseIndex + 3)),
                                casadiCos(q(record.baseIndex + 4)) * casadiCos(q(record.baseIndex + 3))});
            const casadi::SX translation =
                concatVertical({q(record.baseIndex + 0), q(record.baseIndex + 1), q(record.baseIndex + 2)});
            for (int idx = 0; idx < static_cast<int>(record.solverNodeIds.size()); ++idx) {
                const int solverNodeId = record.solverNodeIds[static_cast<std::size_t>(idx)];
                const Vector3 delta = record.initialActiveCoords[static_cast<std::size_t>(idx)] - center;
                const casadi::SX transformed = translation + delta.dot(axis) * axisDirection;
                modifiedNodeC(solverNodeId - 1, 0) = transformed(0);
                modifiedNodeC(solverNodeId - 1, 1) = transformed(1);
                modifiedNodeC(solverNodeId - 1, 2) = transformed(2);
            }
        } else if (record.solverType == 4 || record.solverType == 6) {
            const Vector3 coord = record.initialActiveCoords.empty()
                                      ? Vector3::Zero()
                                      : record.initialActiveCoords.front();
            initialGuess.segment(record.baseIndex, 3) << coord(0), coord(1), coord(2);
            if (record.solverType == 6) {
                initialGuess.segment(record.baseIndex + 3, 3) << 0.0, 0.0, 0.0;
            }
            const int solverNodeId = record.solverNodeIds.front();
            modifiedNodeC(solverNodeId - 1, 0) = q(record.baseIndex + 0);
            modifiedNodeC(solverNodeId - 1, 1) = q(record.baseIndex + 1);
            modifiedNodeC(solverNodeId - 1, 2) = q(record.baseIndex + 2);
        }
    }

    return {modifiedNodeC, initialGuess};
}

casadi::SX parametricCorotationalBeamEnergy(const BeamElementRecord& beamElement,
                                            const SolverTables& tables,
                                            const std::vector<ParameterBinding>& bindings,
                                            int beamIndex,
                                            const casadi::SX& q,
                                            const casadi::SX& p,
                                            const casadi::SX& modifiedNodeC,
                                            const std::unordered_map<int, casadi::SX>& beamNodeRotations) {
    if (beamElement.startBaseIndex < 0
        || beamElement.endBaseIndex < 0
        || beamElement.startSolverNodeId <= 0
        || beamElement.endSolverNodeId <= 0
        || !(beamElement.referenceLength > 1.0e-12)) {
        return casadi::SX(0);
    }

    const casadi::SX referenceStart =
        parametricReferenceCoordForBase(bindings,
                                        tables,
                                        p,
                                        beamElement.startSolverNodeId,
                                        beamElement.referenceStart);
    const casadi::SX referenceEnd =
        parametricReferenceCoordForBase(bindings,
                                        tables,
                                        p,
                                        beamElement.endSolverNodeId,
                                        beamElement.referenceEnd);
    const casadi::SX safeL0 = norm3(referenceEnd - referenceStart) + 1.0e-16;
    const double thermalScale = 1.0 + beamElement.thermalStrain;
    if (!std::isfinite(thermalScale) || thermalScale <= 1.0e-12) {
        return casadi::SX(0);
    }

    const auto startRotationIt = beamNodeRotations.find(beamElement.startSolverNodeId);
    const auto endRotationIt = beamNodeRotations.find(beamElement.endSolverNodeId);
    const casadi::SX startRotationIncrement =
        startRotationIt != beamNodeRotations.end()
            ? startRotationIt->second
            : beamNodeRotationIncrement(q, beamElement.startBaseIndex);
    const casadi::SX endRotationIncrement =
        endRotationIt != beamNodeRotations.end()
            ? endRotationIt->second
            : beamNodeRotationIncrement(q, beamElement.endBaseIndex);

    gt::analysis::CorotationalBeamStiffness<casadi::SX> stiffness;
    stiffness.axialRestLength = safeL0 * thermalScale;
    const casadi::SX axialRigidity =
        parameterValue(bindings, p, ParameterBinding::Kind::BeamEA, beamIndex, beamElement.axialRigidity);
    stiffness.axial = axialRigidity / stiffness.axialRestLength;
    stiffness.torsion =
        parameterValue(bindings, p, ParameterBinding::Kind::BeamGJ, beamIndex, beamElement.torsionalRigidity)
        / safeL0;
    stiffness.bendingY = parameterValue(bindings,
                                        p,
                                        ParameterBinding::Kind::BeamEIy,
                                        beamIndex,
                                        beamElement.elasticModulus * beamElement.inertiaY)
                         / safeL0;
    stiffness.bendingZ = parameterValue(bindings,
                                        p,
                                        ParameterBinding::Kind::BeamEIz,
                                        beamIndex,
                                        beamElement.elasticModulus * beamElement.inertiaZ)
                         / safeL0;
    const casadi::SX areaScale = beamElement.axialRigidity / axialRigidity;
    stiffness.factorY = gt::analysis::beamBendingFactor(stiffness.bendingY, safeL0, beamElement.shearComplianceZ * areaScale);
    stiffness.factorZ = gt::analysis::beamBendingFactor(stiffness.bendingZ, safeL0, beamElement.shearComplianceY * areaScale);
    return gt::analysis::corotationalBeamEnergy(vectorFromRow(modifiedNodeC, beamElement.startSolverNodeId - 1, 0),
                                                vectorFromRow(modifiedNodeC, beamElement.endSolverNodeId - 1, 0),
                                                startRotationIncrement,
                                                endRotationIncrement,
                                                parametricBeamFrameMatrix(beamElement, referenceStart, referenceEnd),
                                                stiffness);
}

casadi::SX localLineEnergyForSensitivity(const casadi::SX& qe,
                                         const casadi::SX& axialRigidity,
                                         const casadi::SX& initialStrain,
                                         double referenceLength) {
    const casadi::SX p1 = concatVertical({qe(0), qe(1), qe(2)});
    const casadi::SX p2 = concatVertical({qe(3), qe(4), qe(5)});
    const casadi::SX currentLength = norm3(p2 - p1);
    const casadi::SX restLength = referenceLength / (1.0 + initialStrain);
    const casadi::SX deltaLength = currentLength - restLength;
    return 0.5 * axialRigidity / restLength * deltaLength * deltaLength;
}

casadi::SX localBeamEnergyForSensitivity(const casadi::SX& qe,
                                         const casadi::SX& axialRigidity,
                                         const casadi::SX& params) {
    const casadi::SX L0 = params(0);
    gt::analysis::CorotationalBeamStiffness<casadi::SX> stiffness;
    stiffness.axialRestLength = L0 * (1.0 + params(14));
    stiffness.axial = axialRigidity / stiffness.axialRestLength;
    stiffness.torsion = params(1) / L0;
    stiffness.bendingY = params(2) * params(3) / L0;
    stiffness.bendingZ = params(2) * params(4) / L0;
    stiffness.factorY = gt::analysis::beamBendingFactor(stiffness.bendingY, L0, params(15) / axialRigidity);
    stiffness.factorZ = gt::analysis::beamBendingFactor(stiffness.bendingZ, L0, params(16) / axialRigidity);
    casadi::SX referenceFrame = casadi::SX::zeros(3, 3);
    for (int col = 0; col < 3; ++col) {
        for (int row = 0; row < 3; ++row) {
            referenceFrame(row, col) = params(5 + 3 * col + row);
        }
    }
    return gt::analysis::corotationalBeamEnergy(concatVertical({qe(0), qe(1), qe(2)}),
                                                concatVertical({qe(6), qe(7), qe(8)}),
                                                beamNodeRotationIncrement(qe, 0),
                                                beamNodeRotationIncrement(qe, 6),
                                                referenceFrame,
                                                stiffness);
}

std::shared_ptr<casadi::Function> makeLineEaResidualParameterDerivativeFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 6, 1);
    casadi::SX axialRigidity = casadi::SX::sym("ea");
    casadi::SX params = casadi::SX::sym("p", 2, 1);
    const casadi::SX restLength = params(1) / (1.0 + params(0));
    const casadi::SX p1 = concatVertical({qe(0), qe(1), qe(2)});
    const casadi::SX p2 = concatVertical({qe(3), qe(4), qe(5)});
    const casadi::SX currentLength = norm3(p2 - p1);
    const casadi::SX deltaLength = currentLength - restLength;
    const casadi::SX actualEnergy = 0.5 * axialRigidity / restLength * deltaLength * deltaLength;
    const casadi::SX residual = casadi::SX::jacobian(actualEnergy, qe).T();
    const casadi::SX derivative = casadi::SX::jacobian(residual, axialRigidity);
    return std::make_shared<casadi::Function>(
        "gtm_sensitivity_line_ea_residual_parameter_derivative",
        std::vector<casadi::SX>{qe, axialRigidity, params},
        std::vector<casadi::SX>{derivative});
}

std::shared_ptr<casadi::Function> makeLineInitialStrainResidualParameterDerivativeFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 6, 1);
    casadi::SX initialStrain = casadi::SX::sym("eps");
    casadi::SX params = casadi::SX::sym("p", 2, 1);
    const casadi::SX axialRigidity = params(0);
    const casadi::SX referenceLength = params(1);
    const casadi::SX p1 = concatVertical({qe(0), qe(1), qe(2)});
    const casadi::SX p2 = concatVertical({qe(3), qe(4), qe(5)});
    const casadi::SX currentLength = norm3(p2 - p1);
    const casadi::SX restLength = referenceLength / (1.0 + initialStrain);
    const casadi::SX deltaLength = currentLength - restLength;
    const casadi::SX energy = 0.5 * axialRigidity / restLength * deltaLength * deltaLength;
    const casadi::SX residual = casadi::SX::jacobian(energy, qe).T();
    const casadi::SX derivative = casadi::SX::jacobian(residual, initialStrain);
    return std::make_shared<casadi::Function>(
        "gtm_sensitivity_line_initial_strain_residual_parameter_derivative",
        std::vector<casadi::SX>{qe, initialStrain, params},
        std::vector<casadi::SX>{derivative});
}

std::shared_ptr<casadi::Function> makeBeamEaResidualParameterDerivativeFunction() {
    casadi::SX qe = casadi::SX::sym("qe", 12, 1);
    casadi::SX axialRigidity = casadi::SX::sym("ea");
    casadi::SX params = casadi::SX::sym("p", 17, 1);
    const casadi::SX energy = localBeamEnergyForSensitivity(qe, axialRigidity, params);
    const casadi::SX residual = casadi::SX::jacobian(energy, qe).T();
    const casadi::SX derivative = casadi::SX::jacobian(residual, axialRigidity);
    return std::make_shared<casadi::Function>(
        "gtm_sensitivity_beam_ea_residual_parameter_derivative",
        std::vector<casadi::SX>{qe, axialRigidity, params},
        std::vector<casadi::SX>{derivative});
}

casadi::SX buildEnergy(const SolverTables& tables,
                       const std::vector<ParameterBinding>& bindings,
                       const casadi::SX& q,
                       const casadi::SX& lambda,
                       const casadi::SX& p,
                       const casadi::SX& modifiedNodeC) {
    casadi::SX energy = casadi::SX(0);
    std::unordered_map<int, casadi::SX> beamNodeRotations;
    beamNodeRotations.reserve(tables.beamElementRecords.size() * 2);
    for (const BeamElementRecord& beamElement : tables.beamElementRecords) {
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

    for (int row = 0; row < tables.elementTable.rows(); ++row) {
        const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
        const std::vector<int> sequence = getNodeSequence(tables.elementTable, row);
        if (sequence.empty()) {
            continue;
        }
        casadi::SX nodeCoords = casadi::SX::zeros(3 * static_cast<int>(sequence.size()), 1);
        for (int idx = 0; idx < static_cast<int>(sequence.size()); ++idx) {
            const int solverNodeId = sequence[static_cast<std::size_t>(idx)] - 1;
            if (solverNodeId < 0 || solverNodeId >= modifiedNodeC.size1()) {
                continue;
            }
            nodeCoords(3 * idx + 0) = modifiedNodeC(solverNodeId, 0);
            nodeCoords(3 * idx + 1) = modifiedNodeC(solverNodeId, 1);
            nodeCoords(3 * idx + 2) = modifiedNodeC(solverNodeId, 2);
        }
        const auto pulley = pulleyForLine(tables, row);
        const casadi::SX currentLength = pulley ? routedLength(*pulley, modifiedNodeC)
                                                 : buildLengthExpression(nodeCoords, static_cast<int>(sequence.size()));
        const double forceValue = tables.elementTable(row, 3);
        const int lineIndex=row-int(tables.elementTable.rows())+int(tables.lineElementIds.size());
        if(auto it=tables.axialSprings.constFind(lineIndex); it!=tables.axialSprings.cend()) {
            energy+=gt::model::axialSpringPotential(it.value(),currentLength,casadi::SX(tables.elementTable(row,4)));
            continue;
        }
        if (elemType == 0) {
            energy = energy + forceValue * currentLength;
        } else if (elemType == 1) {
            const casadi::SX axialRigidity =
                parameterValue(bindings, p, ParameterBinding::Kind::LineEA, row, tables.elementTable(row, 2));
            const casadi::SX initialStrain =
                parameterValue(bindings,
                               p,
                               ParameterBinding::Kind::LineInitialStrain,
                               row,
                               lineInitialStrainBaseValue(tables, row));
            const casadi::SX referenceLength = parametricReferenceLength(tables, bindings, p, sequence, pulley);
            const casadi::SX restLength = referenceLength / (1.0 + initialStrain);
            casadi::SX deltaLength = currentLength - restLength;
            if (pulley) deltaLength = fmax(deltaLength, 0.);
            energy = energy + 0.5 * axialRigidity / restLength * deltaLength * deltaLength;
        }
    }

    for (int row = 0; row < tables.membraneTable.rows(); ++row) {
        const int elemType = static_cast<int>(std::llround(tables.membraneTable(row, 1)));
        const double surfaceStiffness = tables.membraneTable(row, 2);
        const double forceValue = tables.membraneTable(row, 3);
        const double poissonRatio = tables.membraneTable(row, 4);
        const double g11Ref = tables.membraneTable(row, 5);
        const double g12Ref = tables.membraneTable(row, 6);
        const double g22Ref = tables.membraneTable(row, 7);
        const bool orthotropic =
            tables.membraneTable.cols() >= gt::analysis::kMembraneTableColumnCount
            && std::llround(tables.membraneTable(row, gt::analysis::kMembraneTableMaterialModelColumn)) == 1;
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
            if (orthotropic) {
                energy = energy + membraneOrthotropicType1EnergyExpression(
                                      tables.membraneTable(row, gt::analysis::kMembraneTableE1hColumn),
                                      tables.membraneTable(row, gt::analysis::kMembraneTableE2hColumn),
                                      tables.membraneTable(row, gt::analysis::kMembraneTableG12hColumn),
                                      tables.membraneTable(row, gt::analysis::kMembraneTableNu12Column),
                                      tables.membraneTable(row, gt::analysis::kMembraneTableMaterialAngleColumn),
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
        const int localDofCount = 3 * nodeCount;
        if (nodeCount <= 0
            || superElement.referenceCoords.size() != superElement.solverNodeIds.size()
            || superElement.stiffnessMatrix.rows() != localDofCount
            || superElement.stiffnessMatrix.cols() != localDofCount) {
            continue;
        }
        casadi::SX u = casadi::SX::zeros(localDofCount, 1);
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
        casadi::SX Ku = casadi::SX::zeros(localDofCount, 1);
        for (int localRow = 0; localRow < localDofCount; ++localRow) {
            for (int localCol = 0; localCol < localDofCount; ++localCol) {
                const double value = superElement.stiffnessMatrix(localRow, localCol);
                if (value != 0.0) {
                    Ku(localRow) = Ku(localRow) + value * u(localCol);
                }
            }
        }
        casadi::SX strainEnergy = casadi::SX(0);
        for (int idx = 0; idx < localDofCount; ++idx) {
            strainEnergy = strainEnergy + u(idx) * Ku(idx);
        }
        energy = energy + 0.5 * strainEnergy;
    }

    for (int beamIndex = 0; beamIndex < static_cast<int>(tables.beamElementRecords.size()); ++beamIndex) {
        const BeamElementRecord& beam = tables.beamElementRecords[static_cast<std::size_t>(beamIndex)];
        energy = energy + parametricCorotationalBeamEnergy(beam,
                                                           tables,
                                                           bindings,
                                                           beamIndex,
                                                           q,
                                                           p,
                                                           modifiedNodeC,
                                                           beamNodeRotations);
    }

    int lambdaOffset = 0;
    for (int row = 0; row < tables.constraintTable.rows(); ++row) {
        const int type = static_cast<int>(std::llround(tables.constraintTable(row, 1)));
        if (type == 1) {
            const int solverNodeId = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int dof = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            if (solverNodeId >= 0 && dof >= 0 && dof < 3) {
                energy = energy + lambda(lambdaOffset++)
                                      * (modifiedNodeC(solverNodeId, dof)
                                         - parametricConstraintValue(tables, bindings, p, row));
            } else if (dof >= 3 && dof < 6) {
                const BodyRecord* beamNodeRecord = beamNodeRecordForSolverNodeId(tables, solverNodeId + 1);
                if (beamNodeRecord != nullptr) {
                    energy = energy + lambda(lambdaOffset++)
                                          * (q(beamNodeRecord->baseIndex + dof)
                                             - tables.constraintTable(row, 4));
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
                energy = energy + lambda(lambdaOffset + 0) * (modifiedNodeC(a1, 0) - modifiedNodeC(a2, 0) - ratio * modifiedNodeC(b1, 0) + ratio * modifiedNodeC(b2, 0));
                energy = energy + lambda(lambdaOffset + 1) * (modifiedNodeC(a1, 1) - modifiedNodeC(a2, 1) - ratio * modifiedNodeC(b1, 1) + ratio * modifiedNodeC(b2, 1));
                energy = energy + lambda(lambdaOffset + 2) * (modifiedNodeC(a1, 2) - modifiedNodeC(a2, 2) - ratio * modifiedNodeC(b1, 2) + ratio * modifiedNodeC(b2, 2));
                energy = energy + lambda(lambdaOffset + 3) * ((modifiedNodeC(b1, 0) - modifiedNodeC(b2, 0)) * (modifiedNodeC(a1, 2) - modifiedNodeC(b2, 2)) - (modifiedNodeC(a1, 0) - modifiedNodeC(b2, 0)) * (modifiedNodeC(b1, 2) - modifiedNodeC(b2, 2)));
                energy = energy + lambda(lambdaOffset + 4) * ((modifiedNodeC(b1, 1) - modifiedNodeC(b2, 1)) * (modifiedNodeC(a1, 2) - modifiedNodeC(b2, 2)) - (modifiedNodeC(a1, 1) - modifiedNodeC(b2, 1)) * (modifiedNodeC(b1, 2) - modifiedNodeC(b2, 2)));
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
                energy = energy + lambda(lambdaOffset + 0) * (modifiedNodeC(a1, 0) - modifiedNodeC(a2, 0) - ratio * modifiedNodeC(b1, 0) + ratio * modifiedNodeC(b2, 0));
                energy = energy + lambda(lambdaOffset + 1) * (modifiedNodeC(a1, 1) - modifiedNodeC(a2, 1) - ratio * modifiedNodeC(b1, 1) + ratio * modifiedNodeC(b2, 1));
                energy = energy + lambda(lambdaOffset + 2) * (modifiedNodeC(a1, 2) - modifiedNodeC(a2, 2) - ratio * modifiedNodeC(b1, 2) + ratio * modifiedNodeC(b2, 2));
                energy = energy + lambda(lambdaOffset + 3) * ((modifiedNodeC(b1, 0) - modifiedNodeC(b2, 0)) * (modifiedNodeC(a1, 2) - modifiedNodeC(b2, 2)) - (modifiedNodeC(a1, 0) - modifiedNodeC(b2, 0)) * (modifiedNodeC(b1, 2) - modifiedNodeC(b2, 2)));
                energy = energy + lambda(lambdaOffset + 4) * ((modifiedNodeC(b1, 1) - modifiedNodeC(b2, 1)) * (modifiedNodeC(a1, 2) - modifiedNodeC(b2, 2)) - (modifiedNodeC(a1, 1) - modifiedNodeC(b2, 1)) * (modifiedNodeC(b1, 2) - modifiedNodeC(b2, 2)));
                energy = energy + lambda(lambdaOffset + 5) * ((modifiedNodeC(c1, 0) - modifiedNodeC(c2, 0)) * (modifiedNodeC(c2, 2) - modifiedNodeC(c3, 2)) - (modifiedNodeC(c2, 0) - modifiedNodeC(c3, 0)) * (modifiedNodeC(c1, 2) - modifiedNodeC(c2, 2)));
                energy = energy + lambda(lambdaOffset + 6) * ((modifiedNodeC(c1, 1) - modifiedNodeC(c2, 1)) * (modifiedNodeC(c2, 2) - modifiedNodeC(c3, 2)) - (modifiedNodeC(c2, 1) - modifiedNodeC(c3, 1)) * (modifiedNodeC(c1, 2) - modifiedNodeC(c2, 2)));
                lambdaOffset += 7;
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
        energy = energy + inflationEnergyExpression(record, modifiedNodeC);
    }

    energy += gt::analysis::jointSpringEnergy(tables, q, modifiedNodeC);
    energy += gt::analysis::beamMomentLoadPotential(tables, q, beamNodeRotationIncrement);
    if (tables.groundContactTable.rows() > 0 || tables.contactPairTable.rows() > 0) {
        // Ground contact and point contact pairs are intentionally omitted from v1 sensitivity.
    }

    return energy;
}

casadi::SX lineForceExpression(const SolverTables& tables,
                               const std::vector<ParameterBinding>& bindings,
                               const casadi::SX& p,
                               const casadi::SX& modifiedNodeC,
                               int row) {
    if (row < 0 || row >= tables.elementTable.rows()) {
        return casadi::SX(0);
    }
    const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
    const std::vector<int> sequence = getNodeSequence(tables.elementTable, row);
    if (sequence.size() < 2) {
        return casadi::SX(0);
    }
    casadi::SX nodeCoords = casadi::SX::zeros(3 * static_cast<int>(sequence.size()), 1);
    for (int idx = 0; idx < static_cast<int>(sequence.size()); ++idx) {
        const int solverNodeId = sequence[static_cast<std::size_t>(idx)] - 1;
        nodeCoords(3 * idx + 0) = modifiedNodeC(solverNodeId, 0);
        nodeCoords(3 * idx + 1) = modifiedNodeC(solverNodeId, 1);
        nodeCoords(3 * idx + 2) = modifiedNodeC(solverNodeId, 2);
    }
    const int lineIndex=row-int(tables.elementTable.rows())+int(tables.lineElementIds.size());
    if(auto it=tables.axialSprings.constFind(lineIndex); it!=tables.axialSprings.cend()) {
        const auto L=casadi::SX::sym("spring_length");
        const auto U=gt::model::axialSpringPotential(it.value(),L,casadi::SX(tables.elementTable(row,4)));
        return casadi::SX::substitute(casadi::SX::jacobian(U,L),L,buildLengthExpression(nodeCoords,int(sequence.size())));
    }
    if (elemType == 0) {
        return casadi::SX(tables.elementTable(row, 3));
    }
    if (elemType != 1) {
        return casadi::SX(0);
    }
    const casadi::SX axialRigidity =
        parameterValue(bindings, p, ParameterBinding::Kind::LineEA, row, tables.elementTable(row, 2));
    const casadi::SX initialStrain =
        parameterValue(bindings,
                       p,
                       ParameterBinding::Kind::LineInitialStrain,
                       row,
                       lineInitialStrainBaseValue(tables, row));
    const auto pulley = pulleyForLine(tables, row);
    const casadi::SX referenceLength = parametricReferenceLength(tables, bindings, p, sequence, pulley);
    const casadi::SX restLength = referenceLength / (1.0 + initialStrain);
    if (pulley) return axialRigidity / restLength * fmax(routedLength(*pulley, modifiedNodeC) - restLength, 0.);
    const casadi::SX currentLength = buildLengthExpression(nodeCoords, static_cast<int>(sequence.size()));
    return axialRigidity / restLength * (currentLength - restLength);
}

casadi::SX beamForceExpression(const SolverTables& tables,
                               const std::vector<ParameterBinding>& bindings,
                               const casadi::SX& p,
                               const casadi::SX& modifiedNodeC,
                               int beamIndex) {
    if (beamIndex < 0 || beamIndex >= static_cast<int>(tables.beamElementRecords.size())) {
        return casadi::SX(0);
    }
    const BeamElementRecord& beam = tables.beamElementRecords[static_cast<std::size_t>(beamIndex)];
    const int a = beam.startSolverNodeId - 1;
    const int b = beam.endSolverNodeId - 1;
    if (a < 0 || b < 0 || !(beam.referenceLength > 1.0e-12)) {
        return casadi::SX(0);
    }
    const casadi::SX currentLength = norm3(vectorFromRow(modifiedNodeC, b, 0)
                                           - vectorFromRow(modifiedNodeC, a, 0));
    const casadi::SX referenceLength =
        norm3(parametricReferenceCoordForBase(bindings, tables, p, beam.endSolverNodeId, beam.referenceEnd)
              - parametricReferenceCoordForBase(bindings, tables, p, beam.startSolverNodeId, beam.referenceStart));
    const double thermalScale = 1.0 + beam.thermalStrain;
    if (!std::isfinite(thermalScale) || thermalScale <= 1.0e-12) {
        return casadi::SX(0);
    }
    const casadi::SX axialRestLength = referenceLength * thermalScale;
    const casadi::SX safeReferenceLength = axialRestLength + 1.0e-16;
    const casadi::SX axialRigidity =
        parameterValue(bindings, p, ParameterBinding::Kind::BeamEA, beamIndex, beam.axialRigidity);
    return axialRigidity / safeReferenceLength * (currentLength - safeReferenceLength);
}

// Pose of a body for its points outside the solve, as reconstructSolvedSubnodeCoords
// places them: a rigid body turns about the mean of its solved points, a collinear
// body keeps the points' positions along its axis and a body solved as one point
// translates every point with it.
struct BodyPose {
    int solverType = 0;
    Vector3 center = Vector3::Zero();
    Vector3 axis = Vector3::UnitX();
    casadi::SX translation;
    // Rigid body: rotation matrix; collinear body: axis direction.
    casadi::SX rotation;
};

BodyPose bodyPose(const BodyRecord& record, const casadi::SX& q) {
    BodyPose pose;
    pose.solverType = record.solverType;
    pose.center = meanPoint(record.initialActiveCoords);
    pose.translation = concatVertical({q(record.baseIndex + 0), q(record.baseIndex + 1), q(record.baseIndex + 2)});
    if (record.solverType == 3) {
        pose.rotation = casadi::SX::mtimes(rotationMatrixA1(q(record.baseIndex + 3)),
                                           casadi::SX::mtimes(rotationMatrixA2(q(record.baseIndex + 4)),
                                                              rotationMatrixA3(q(record.baseIndex + 5))));
    } else if (record.solverType == 2) {
        pose.axis = axisUnit(record.initialActiveCoords);
        pose.rotation = concatVertical({casadiSin(q(record.baseIndex + 4)),
                                        -casadiCos(q(record.baseIndex + 4)) * casadiSin(q(record.baseIndex + 3)),
                                        casadiCos(q(record.baseIndex + 4)) * casadiCos(q(record.baseIndex + 3))});
    }
    return pose;
}

casadi::SX bodyPointPosition(const BodyPose& pose, const Vector3& point) {
    if (pose.solverType == 3) {
        return pose.translation + casadi::SX::mtimes(pose.rotation, vector3(point - pose.center));
    }
    if (pose.solverType == 2) {
        return pose.translation + (point - pose.center).dot(pose.axis) * pose.rotation;
    }
    return pose.translation + vector3(point - pose.center);
}

casadi::SX buildResponses(const SolverTables& tables,
                          const std::vector<ParameterBinding>& bindings,
                          const std::vector<ResponseBinding>& responses,
                          const casadi::SX& q,
                          const casadi::SX& p,
                          const casadi::SX& modifiedNodeC) {
    casadi::SX y = casadi::SX::zeros(static_cast<int>(responses.size()), 1);
    std::unordered_map<int, BodyPose> poses;
    for (int idx = 0; idx < static_cast<int>(responses.size()); ++idx) {
        const ResponseBinding& response = responses[static_cast<std::size_t>(idx)];
        if (response.kind == ResponseBinding::Kind::SubnodeDisplacement) {
            const int solverRow = response.solverNodeId - 1;
            if (solverRow >= 0 && response.component >= 0 && response.component < 3) {
                const casadi::SX reference =
                    parametricReferenceCoord(tables, bindings, p, response.solverNodeId);
                y(idx) = modifiedNodeC(solverRow, response.component) - reference(response.component);
            } else if (response.bodyRecord >= 0 && response.component >= 0 && response.component < 3) {
                const BodyRecord& record = tables.bodyRecords[static_cast<std::size_t>(response.bodyRecord)];
                auto pose = poses.find(response.bodyRecord);
                if (pose == poses.end()) {
                    pose = poses.emplace(response.bodyRecord, bodyPose(record, q)).first;
                }
                const Vector3& design = record.initialOwnedCoords[static_cast<std::size_t>(response.ownedIndex)];
                // The design point moves with the translations of its body.
                casadi::SX reference(design(response.component));
                for (int col = 0; col < static_cast<int>(bindings.size()); ++col) {
                    const ParameterBinding& binding = bindings[static_cast<std::size_t>(col)];
                    if (binding.kind == ParameterBinding::Kind::NodeTranslation
                        && binding.tableRow == response.bodyRecord
                        && binding.component == response.component) {
                        reference = reference + p(col);
                    }
                }
                y(idx) = bodyPointPosition(pose->second, design)(response.component) - reference;
            }
        } else if (response.kind == ResponseBinding::Kind::LineInternalForce) {
            y(idx) = lineForceExpression(tables, bindings, p, modifiedNodeC, response.tableRow);
        } else if (response.kind == ResponseBinding::Kind::BeamInternalForce) {
            y(idx) = beamForceExpression(tables, bindings, p, modifiedNodeC, response.beamIndex);
        }
    }
    return y;
}

bool parameterCanUseLocalFpAssembly(const ParameterBinding& binding) {
    return binding.kind == ParameterBinding::Kind::BeamEA
           || binding.kind == ParameterBinding::Kind::LineEA
           || binding.kind == ParameterBinding::Kind::LineInitialStrain;
}

bool allParametersCanUseLocalFpAssembly(const std::vector<ParameterBinding>& bindings) {
    return !bindings.empty()
           && std::all_of(bindings.begin(), bindings.end(), parameterCanUseLocalFpAssembly);
}

std::array<int, 6> lineGlobalDofsForLocalFpAssembly(const SolverTables& tables, int row) {
    std::array<int, 6> dofs{};
    dofs.fill(-1);
    const std::vector<int> sequence = getNodeSequence(tables.elementTable, row);
    if (sequence.size() != 2) {
        return dofs;
    }
    const BodyRecord* startRecord = freeSingleNodeRecordForSolverNodeId(tables, sequence[0]);
    const BodyRecord* endRecord = freeSingleNodeRecordForSolverNodeId(tables, sequence[1]);
    if (startRecord == nullptr || endRecord == nullptr) {
        return dofs;
    }
    for (int idx = 0; idx < 3; ++idx) {
        dofs[static_cast<std::size_t>(idx)] = startRecord->baseIndex + idx;
        dofs[static_cast<std::size_t>(3 + idx)] = endRecord->baseIndex + idx;
    }
    return dofs;
}

std::array<int, 12> beamGlobalDofsForLocalFpAssembly(const SolverTables& tables, int beamIndex) {
    std::array<int, 12> dofs{};
    dofs.fill(-1);
    if (beamIndex < 0 || beamIndex >= static_cast<int>(tables.beamElementRecords.size())) {
        return dofs;
    }
    const BeamElementRecord& beam = tables.beamElementRecords[static_cast<std::size_t>(beamIndex)];
    if (beam.startBaseIndex < 0 || beam.endBaseIndex < 0
        || beam.startUsesRigidBodyKinematics || beam.endUsesRigidBodyKinematics) {
        return dofs;
    }
    for (int idx = 0; idx < 6; ++idx) {
        dofs[static_cast<std::size_t>(idx)] = beam.startBaseIndex + idx;
        dofs[static_cast<std::size_t>(6 + idx)] = beam.endBaseIndex + idx;
    }
    return dofs;
}

template <std::size_t N>
bool localDofsValid(const std::array<int, N>& dofs, int unknownNumber) {
    return std::all_of(dofs.begin(), dofs.end(), [unknownNumber](int dof) {
        return dof >= 0 && dof < unknownNumber;
    });
}

template <std::size_t N>
casadi::DM gatherLocalDm(const Vector& xValue, const std::array<int, N>& globalDofs) {
    casadi::DM local = casadi::DM::zeros(static_cast<casadi_int>(N), 1);
    for (int idx = 0; idx < static_cast<int>(N); ++idx) {
        local(idx) = xValue(globalDofs[static_cast<std::size_t>(idx)]);
    }
    return local;
}

casadi::DM lineLocalFpParams(const SolverTables& tables, const ParameterBinding& binding) {
    casadi::DM params = casadi::DM::zeros(2, 1);
    if (binding.tableRow < 0 || binding.tableRow >= tables.elementTable.rows()) {
        return params;
    }
    if (binding.kind == ParameterBinding::Kind::LineEA) {
        params(0) = lineInitialStrainBaseValue(tables, binding.tableRow);
        params(1) = referenceLengthForLineRow(tables, binding.tableRow);
    } else if (binding.kind == ParameterBinding::Kind::LineInitialStrain) {
        params(0) = tables.elementTable(binding.tableRow, 2);
        params(1) = referenceLengthForLineRow(tables, binding.tableRow);
    }
    return params;
}

casadi::DM beamLocalFpParams(const BeamElementRecord& beam) {
    casadi::DM params = casadi::DM::zeros(17, 1);
    params(0) = beam.referenceLength;
    params(1) = beam.torsionalRigidity;
    params(2) = beam.elasticModulus;
    params(3) = beam.inertiaY;
    params(4) = beam.inertiaZ;
    const gt::math::Matrix3 triad = gt::analysis::beamReferenceTriad(beam);
    for (int col = 0; col < 3; ++col) {
        for (int row = 0; row < 3; ++row) {
            params(5 + 3 * col + row) = triad(row, col);
        }
    }
    params(14) = beam.thermalStrain;
    params(15) = beam.shearComplianceZ * beam.axialRigidity;
    params(16) = beam.shearComplianceY * beam.axialRigidity;
    return params;
}

const LocalParameterDerivativeFunctions& localParameterDerivativeFunctions() {
    static const LocalParameterDerivativeFunctions functions{
        makeLineEaResidualParameterDerivativeFunction(),
        makeLineInitialStrainResidualParameterDerivativeFunction(),
        makeBeamEaResidualParameterDerivativeFunction()
    };
    return functions;
}

bool buildLocalSparseFpMatrix(const SolverTables& tables,
                              const std::vector<ParameterBinding>& bindings,
                              const Vector& x,
                              int unknownNumber,
                              SparseMatrix* fp,
                              QString* warning) {
    if (fp == nullptr || !allParametersCanUseLocalFpAssembly(bindings)) {
        return false;
    }
    const LocalParameterDerivativeFunctions& functions = localParameterDerivativeFunctions();
    std::vector<gt::math::Triplet> triplets;
    triplets.reserve(bindings.size() * 12);
    for (int col = 0; col < static_cast<int>(bindings.size()); ++col) {
        const ParameterBinding& binding = bindings[static_cast<std::size_t>(col)];
        if (binding.kind == ParameterBinding::Kind::LineEA
            || binding.kind == ParameterBinding::Kind::LineInitialStrain) {
            if (binding.tableRow < 0 || binding.tableRow >= tables.elementTable.rows()) {
                return false;
            }
            const int elemType = static_cast<int>(std::llround(tables.elementTable(binding.tableRow, 1)));
            if (elemType != 1) {
                return false;
            }
            const std::array<int, 6> dofs = lineGlobalDofsForLocalFpAssembly(tables, binding.tableRow);
            if (!localDofsValid(dofs, unknownNumber)) {
                if (warning != nullptr) {
                    *warning = QStringLiteral("Local sparse F/p skipped because line element %1 is not a two-node free line.")
                                   .arg(binding.targetId);
                }
                return false;
            }
            const casadi::DM localQ = gatherLocalDm(x, dofs);
            const casadi::DM params = lineLocalFpParams(tables, binding);
            const std::shared_ptr<casadi::Function>& function =
                binding.kind == ParameterBinding::Kind::LineEA
                    ? functions.lineEa
                    : functions.lineInitialStrain;
            const std::vector<casadi::DM> outputs =
                function ? (*function)(std::vector<casadi::DM>{localQ, casadi::DM(binding.baseValue), params})
                         : std::vector<casadi::DM>{};
            const Vector localDerivative = outputs.empty() ? Vector::Zero(6) : dmToVector(outputs.front());
            for (int localRow = 0; localRow < 6; ++localRow) {
                if (std::abs(localDerivative(localRow)) > 0.0) {
                    triplets.emplace_back(dofs[static_cast<std::size_t>(localRow)],
                                          col,
                                          localDerivative(localRow));
                }
            }
        } else if (binding.kind == ParameterBinding::Kind::BeamEA) {
            if (binding.tableRow < 0
                || binding.tableRow >= static_cast<int>(tables.beamElementRecords.size())) {
                return false;
            }
            const BeamElementRecord& beam = tables.beamElementRecords[static_cast<std::size_t>(binding.tableRow)];
            if (!(beam.referenceLength > 1.0e-12) || !(beam.axialRigidity > 0.0)) {
                return false;
            }
            const std::array<int, 12> dofs = beamGlobalDofsForLocalFpAssembly(tables, binding.tableRow);
            if (!localDofsValid(dofs, unknownNumber)) {
                if (warning != nullptr) {
                    *warning = QStringLiteral("Local sparse F/p skipped because beam element %1 is not a standard beam-node element.")
                                   .arg(binding.targetId);
                }
                return false;
            }
            const casadi::DM localQ = gatherLocalDm(x, dofs);
            const casadi::DM params = beamLocalFpParams(beam);
            const std::vector<casadi::DM> outputs =
                functions.beamEa
                    ? (*functions.beamEa)(std::vector<casadi::DM>{localQ, casadi::DM(binding.baseValue), params})
                    : std::vector<casadi::DM>{};
            const Vector localDerivative = outputs.empty() ? Vector::Zero(12) : dmToVector(outputs.front());
            for (int localRow = 0; localRow < 12; ++localRow) {
                if (std::abs(localDerivative(localRow)) > 0.0) {
                    triplets.emplace_back(dofs[static_cast<std::size_t>(localRow)],
                                          col,
                                          localDerivative(localRow));
                }
            }
        } else {
            return false;
        }
    }
    fp->resize(unknownNumber, static_cast<int>(bindings.size()));
    fp->setFromTriplets(triplets.begin(), triplets.end());
    fp->makeCompressed();
    return true;
}

ParametricSystem buildParametricSystem(const SolverTables& tables,
                                       const std::vector<SensitivityParameter>& parameters,
                                       const std::vector<SensitivityResponse>& responses,
                                       bool buildDenseStateJacobian,
                                       bool buildParameterJacobian,
                                       std::vector<QString>* warnings) {
    ParametricSystem system;
    system.dofNumber = dofCount(tables);
    system.constraintNumber = constraintCount(tables);
    system.unknownNumber = system.dofNumber + system.constraintNumber;

    system.parameterBindings.reserve(parameters.size());
    for (const SensitivityParameter& parameter : parameters) {
        QString warning;
        ParameterBinding binding = bindParameter(tables, parameter, &warning);
        if (!warning.isEmpty() && warnings != nullptr) {
            warnings->push_back(warning);
        }
        if (binding.kind != ParameterBinding::Kind::Unsupported) {
            system.parameterBindings.push_back(binding);
        }
    }

    system.responseBindings.reserve(responses.size());
    for (const SensitivityResponse& response : responses) {
        QString warning;
        ResponseBinding binding = bindResponse(tables, response, &warning);
        if (!warning.isEmpty() && warnings != nullptr) {
            warnings->push_back(warning);
        }
        if (binding.kind != ResponseBinding::Kind::Unsupported) {
            system.responseBindings.push_back(binding);
        }
    }

    system.parameterValues = Vector::Zero(static_cast<int>(system.parameterBindings.size()));
    for (int idx = 0; idx < system.parameterValues.size(); ++idx) {
        system.parameterValues(idx) = system.parameterBindings[static_cast<std::size_t>(idx)].baseValue;
    }

    casadi::SX q = casadi::SX::sym("q", system.dofNumber, 1);
    casadi::SX lambda = casadi::SX::sym("lambda", system.constraintNumber, 1);
    casadi::SX x = concatVertical({q, lambda});
    casadi::SX p = casadi::SX::sym("p", static_cast<int>(system.parameterBindings.size()), 1);
    const auto [modifiedNodeC, initialX] = buildModifiedNodeCoordinates(tables, system.parameterBindings, q, p);
    (void)initialX;
    const casadi::SX energy = buildEnergy(tables, system.parameterBindings, q, lambda, p, modifiedNodeC);
    const casadi::SX residual = casadi::SX::jacobian(energy, x).T();
    const casadi::SX response =
        buildResponses(tables, system.parameterBindings, system.responseBindings, q, p, modifiedNodeC);

    system.residualFunction = std::make_shared<casadi::Function>(
        "gtm_sensitivity_residual", std::vector<casadi::SX>{x, p}, std::vector<casadi::SX>{residual});
    if (buildDenseStateJacobian) {
        system.jacobianXFunction = std::make_shared<casadi::Function>(
            "gtm_sensitivity_jx", std::vector<casadi::SX>{x, p}, std::vector<casadi::SX>{casadi::SX::jacobian(residual, x)});
    }
    if (buildParameterJacobian) {
        system.jacobianPFunction = std::make_shared<casadi::Function>(
            "gtm_sensitivity_jp", std::vector<casadi::SX>{x, p}, std::vector<casadi::SX>{casadi::SX::jacobian(residual, p)});
    }
    system.responseFunction = std::make_shared<casadi::Function>(
        "gtm_sensitivity_response", std::vector<casadi::SX>{x, p}, std::vector<casadi::SX>{response});
    system.responseXFunction = std::make_shared<casadi::Function>(
        "gtm_sensitivity_yx", std::vector<casadi::SX>{x, p}, std::vector<casadi::SX>{casadi::SX::jacobian(response, x)});
    system.responsePFunction = std::make_shared<casadi::Function>(
        "gtm_sensitivity_yp", std::vector<casadi::SX>{x, p}, std::vector<casadi::SX>{casadi::SX::jacobian(response, p)});
    return system;
}

Vector evaluateVector(const std::shared_ptr<casadi::Function>& function,
                      const Vector& x,
                      const Vector& p) {
    if (!function) {
        return Vector::Zero(0);
    }
    const std::vector<casadi::DM> outputs = (*function)(std::vector<casadi::DM>{vectorToDm(x), vectorToDm(p)});
    return outputs.empty() ? Vector::Zero(0) : dmToVector(outputs.front());
}

Matrix evaluateMatrix(const std::shared_ptr<casadi::Function>& function,
                      const Vector& x,
                      const Vector& p) {
    if (!function) {
        return Matrix::Zero(0, 0);
    }
    const std::vector<casadi::DM> outputs = (*function)(std::vector<casadi::DM>{vectorToDm(x), vectorToDm(p)});
    return outputs.empty() ? Matrix::Zero(0, 0) : dmToMatrix(outputs.front());
}

double conditionEstimateFromSvd(const Eigen::JacobiSVD<Matrix>& svd) {
    if (svd.singularValues().size() <= 0) {
        return 0.0;
    }
    const double maxValue = svd.singularValues()(0);
    double minValue = std::numeric_limits<double>::infinity();
    for (int idx = 0; idx < svd.singularValues().size(); ++idx) {
        const double value = svd.singularValues()(idx);
        if (value > 0.0 && value < minValue) {
            minValue = value;
        }
    }
    return std::isfinite(minValue) && minValue > 0.0
               ? maxValue / minValue
               : std::numeric_limits<double>::infinity();
}

Vector coerceBaseState(const FormFindingResult& result, int unknownNumber) {
    if (result.solution.size() == unknownNumber) {
        return result.solution;
    }
    Vector state = Vector::Zero(unknownNumber);
    const int count = std::min<int>(result.solution.size(), unknownNumber);
    if (count > 0) {
        state.head(count) = result.solution.head(count);
    }
    return state;
}

struct LinearSensitivitySolve {
    Matrix dxdp;
    QString method;
    QString warning;
    bool ok = false;
};

LinearSensitivitySolve solveSensitivityDense(const Matrix& jx,
                                             const Matrix& jp,
                                             double rankTolerance,
                                             double* conditionEstimate) {
    LinearSensitivitySolve solve;
    // Equilibrium with Lagrange-multiplier supports is a saddle-point system
    // whose condition number routinely exceeds 1/rankTolerance although it is
    // regular; truncating it drops the support constraints. Solve it exactly
    // when it is invertible and keep the SVD for genuinely singular systems.
    Eigen::FullPivLU<Matrix> lu(jx);
    if (lu.isInvertible()) {
        const Matrix dxdp = lu.solve(-jp);
        const double residual = (jx * dxdp + jp).norm() / std::max(1.0, jp.norm());
        if (dxdp.allFinite() && residual <= 1.0e-8) {
            if (conditionEstimate != nullptr) {
                const double rcond = lu.rcond();
                *conditionEstimate = rcond > 0.0 ? 1.0 / rcond : std::numeric_limits<double>::infinity();
            }
            solve.dxdp = dxdp;
            solve.method = QStringLiteral("dense_lu");
            solve.ok = true;
            return solve;
        }
    }
    Eigen::JacobiSVD<Matrix> svd(jx, Eigen::ComputeThinU | Eigen::ComputeThinV);
    if (rankTolerance > 0.0) {
        svd.setThreshold(rankTolerance);
    }
    if (conditionEstimate != nullptr) {
        *conditionEstimate = conditionEstimateFromSvd(svd);
    }
    solve.dxdp = svd.solve(-jp);
    solve.method = QStringLiteral("dense_svd");
    solve.ok = solve.dxdp.rows() == jx.cols() && solve.dxdp.cols() == jp.cols();
    return solve;
}

LinearSensitivitySolve solveSensitivitySparseLu(const SparseMatrix& jx,
                                                const Matrix& jp,
                                                double residualTolerance,
                                                gt::analysis::SensitivitySparseSolveCache* cache) {
    LinearSensitivitySolve solve;
    if (jx.rows() <= 0 || jx.cols() <= 0 || jx.rows() != jx.cols()) {
        solve.warning = QStringLiteral("Sparse sensitivity solve skipped because Jx is not a non-empty square matrix.");
        return solve;
    }
    if (jp.rows() != jx.rows()) {
        solve.warning = QStringLiteral("Sparse sensitivity solve skipped because Fp row count does not match Jx.");
        return solve;
    }

    Eigen::SparseLU<SparseMatrix> localLu;
    Eigen::SparseLU<SparseMatrix>* lu = &localLu;
    if (cache != nullptr) {
        const bool compatible =
            cache->factorized
            && cache->rows == jx.rows()
            && cache->cols == jx.cols()
            && cache->nonZeros == jx.nonZeros();
        if (!compatible) {
            // SparseLU sets info() only in factorize(); reading it after
            // analyzePattern() returns an uninitialized value.
            cache->lu.analyzePattern(jx);
            cache->lu.factorize(jx);
            if (cache->lu.info() != Eigen::Success) {
                cache->factorized = false;
                solve.warning = QStringLiteral("Sparse sensitivity solve failed during factorization.");
                return solve;
            }
            cache->rows = static_cast<int>(jx.rows());
            cache->cols = static_cast<int>(jx.cols());
            cache->nonZeros = static_cast<int>(jx.nonZeros());
            cache->factorized = true;
        }
        lu = &cache->lu;
    } else {
        localLu.analyzePattern(jx);
        localLu.factorize(jx);
        if (localLu.info() != Eigen::Success) {
            solve.warning = QStringLiteral("Sparse sensitivity solve failed during factorization.");
            return solve;
        }
    }

    solve.dxdp = lu->solve(-jp);
    if (lu->info() != Eigen::Success) {
        solve.warning = QStringLiteral("Sparse sensitivity solve failed during back substitution.");
        return solve;
    }
    if (solve.dxdp.rows() != jx.cols() || solve.dxdp.cols() != jp.cols()) {
        solve.warning = QStringLiteral("Sparse sensitivity solve returned invalid dimensions.");
        return solve;
    }

    const Matrix residual = Matrix(jx * solve.dxdp + jp);
    const double residualNorm = residual.norm();
    const double rhsNorm = jp.norm();
    const double relativeResidual = residualNorm / std::max(1.0, rhsNorm);
    if (!std::isfinite(relativeResidual)
        || relativeResidual > std::max(residualTolerance, 1.0e-10)) {
        solve.warning = QStringLiteral("Sparse sensitivity solve residual is %1, falling back to dense SVD.")
                            .arg(relativeResidual);
        return solve;
    }

    solve.method = QStringLiteral("sparse_lu");
    solve.ok = true;
    return solve;
}

} // namespace

namespace gt::analysis {

SensitivityResult SensitivityAnalysisService::analyze(
    const FormFindingResult& baseResult,
    const std::vector<SensitivityParameter>& parameters,
    const std::vector<SensitivityResponse>& responses,
    const SensitivityOptions& options) {
    SensitivityResult result;
    result.parameters = parameters;
    result.responses = responses;
    result.responseSensitivity = Matrix::Zero(static_cast<int>(responses.size()),
                                              static_cast<int>(parameters.size()));
    result.responseStateSensitivity = Matrix::Zero(static_cast<int>(responses.size()),
                                                   static_cast<int>(parameters.size()));
    result.responseExplicitSensitivity = Matrix::Zero(static_cast<int>(responses.size()),
                                                      static_cast<int>(parameters.size()));
    result.baseResponses = Vector::Zero(static_cast<int>(responses.size()));
    result.parameterValues = Vector::Zero(static_cast<int>(parameters.size()));

    if (parameters.empty()) {
        result.warnings.push_back(QStringLiteral("No sensitivity parameters were provided."));
        return result;
    }
    if (responses.empty()) {
        result.warnings.push_back(QStringLiteral("No sensitivity responses were provided."));
        return result;
    }

    QElapsedTimer timer;
    timer.start();
    const bool preferLocalParameterJacobian = options.useSparseSolve;
    ParametricSystem system = buildParametricSystem(baseResult.tables,
                                                    parameters,
                                                    responses,
                                                    !options.useSparseSolve,
                                                    !preferLocalParameterJacobian,
                                                    &result.warnings);
    result.parametricBuildTimeMs = static_cast<double>(timer.elapsed());
    result.dofNumber = system.dofNumber;
    result.constraintNumber = system.constraintNumber;
    result.unknownNumber = system.unknownNumber;
    result.parameterValues = system.parameterValues;

    if (system.parameterBindings.size() != parameters.size()) {
        result.warnings.push_back(QStringLiteral("One or more sensitivity parameters were ignored because they are unsupported or invalid."));
        return result;
    }
    if (system.responseBindings.size() != responses.size()) {
        result.warnings.push_back(QStringLiteral("One or more sensitivity responses were ignored because they are unsupported or invalid."));
        return result;
    }
    if (system.parameterBindings.empty() || system.responseBindings.empty()) {
        return result;
    }
    if (baseResult.tables.membraneTable.rows() > 0) {
        result.warnings.push_back(QStringLiteral("Membrane stiffness parameter sensitivity is not included in v1."));
    }
    if (baseResult.tables.superElementRecords.size() > 0) {
        result.warnings.push_back(QStringLiteral("Super element stiffness parameter sensitivity is not included in v1."));
    }
    if (baseResult.tables.groundContactTable.rows() > 0) {
        result.warnings.push_back(QStringLiteral("Ground contact terms are omitted from v1 sensitivity."));
    }
    if (baseResult.tables.contactPairTable.rows() > 0) {
        result.warnings.push_back(QStringLiteral("Point contact pair terms are omitted from v1 sensitivity."));
    }

    const Vector x = coerceBaseState(baseResult, system.unknownNumber);
    const Vector p = system.parameterValues;
    result.baseResidual = evaluateVector(system.residualFunction, x, p);
    result.baseResidualNorm = result.baseResidual.size() > 0 ? result.baseResidual.norm() : 0.0;
    if (result.baseResidualNorm > options.residualWarningTolerance) {
        result.warnings.push_back(QStringLiteral("Base equilibrium residual is %1; sensitivity is linearized around a possibly non-equilibrium state.")
                                      .arg(result.baseResidualNorm));
    }

    timer.restart();
    SparseMatrix sparseJp;
    QString localFpWarning;
    const bool usedLocalSparseFp =
        preferLocalParameterJacobian
        && buildLocalSparseFpMatrix(baseResult.tables,
                                    system.parameterBindings,
                                    x,
                                    system.unknownNumber,
                                    &sparseJp,
                                    &localFpWarning);
    Matrix jp;
    if (usedLocalSparseFp) {
        jp = Matrix(sparseJp);
    } else {
        if (!localFpWarning.trimmed().isEmpty()) {
            result.warnings.push_back(localFpWarning);
        }
        if (!system.jacobianPFunction) {
            const double elapsedBeforeFallbackBuild = static_cast<double>(timer.elapsed());
            result.derivativeEvalTimeMs += elapsedBeforeFallbackBuild;
            timer.restart();
            ParametricSystem parameterJacobianSystem =
                buildParametricSystem(baseResult.tables,
                                      parameters,
                                      responses,
                                      false,
                                      true,
                                      &result.warnings);
            result.parametricBuildTimeMs += static_cast<double>(timer.elapsed());
            timer.restart();
            system.jacobianPFunction = parameterJacobianSystem.jacobianPFunction;
        }
        jp = evaluateMatrix(system.jacobianPFunction, x, p);
    }
    const Matrix yx = evaluateMatrix(system.responseXFunction, x, p);
    const Matrix yp = evaluateMatrix(system.responsePFunction, x, p);
    const Vector y = evaluateVector(system.responseFunction, x, p);
    result.derivativeEvalTimeMs = static_cast<double>(timer.elapsed());

    result.baseResponses = Vector::Zero(static_cast<int>(responses.size()));
    for (int idx = 0; idx < std::min<int>(result.baseResponses.size(), y.size()); ++idx) {
        result.baseResponses(idx) = y(idx);
    }

    if (jp.rows() != system.unknownNumber) {
        result.warnings.push_back(QStringLiteral("Sensitivity Jacobian dimensions are invalid."));
        return result;
    }

    Vector equationRowScale = Vector::Ones(system.unknownNumber);
    bool equationRowScaleApplied = false;

    LinearSensitivitySolve linearSolve;
    bool sparseSolveAttempted = false;
    if (options.useSparseSolve) {
        const gt::analysis::CasadiEquilibriumSystem baseSystem =
            gt::analysis::CasadiEquilibriumSystemBuilder::build(baseResult.tables);
        if (baseSystem.sparseJacobianFunction
            && baseSystem.unknownNumber == system.unknownNumber) {
            timer.restart();
            const SparseMatrix sparseJx = baseSystem.sparseJacobianFunction(x);
            result.sparseJacobianBuildTimeMs += static_cast<double>(timer.elapsed());
            if (sparseJx.rows() == system.unknownNumber
                && sparseJx.cols() == system.unknownNumber) {
                equationRowScale =
                    sensitivityEquationRowScale(baseResult.tables,
                                                system.dofNumber,
                                                system.constraintNumber,
                                                system.unknownNumber,
                                                sparseJx);
                scaleDenseRows(&jp, equationRowScale);
                equationRowScaleApplied = true;
                SparseMatrix scaledSparseJx = sparseJx;
                scaleSparseRows(&scaledSparseJx, equationRowScale);
                sparseSolveAttempted = true;
                timer.restart();
                linearSolve = solveSensitivitySparseLu(scaledSparseJx,
                                                       jp,
                                                       options.sparseSolveResidualTolerance,
                                                       options.sparseSolveCache.get());
                result.linearSolveTimeMs += static_cast<double>(timer.elapsed());
                if (!linearSolve.ok && !linearSolve.warning.trimmed().isEmpty()) {
                    result.warnings.push_back(linearSolve.warning);
                }
            } else {
                result.warnings.push_back(QStringLiteral("Sparse sensitivity solve skipped because sparse Jx dimensions are invalid."));
            }
        } else {
            result.warnings.push_back(QStringLiteral("Sparse sensitivity solve skipped because the equilibrium sparse Jacobian is unavailable."));
        }
    }

    if (!linearSolve.ok) {
        if (!system.jacobianXFunction) {
            timer.restart();
            ParametricSystem denseSystem = buildParametricSystem(baseResult.tables,
                                                                 parameters,
                                                                 responses,
                                                                 true,
                                                                 false,
                                                                 &result.warnings);
            result.parametricBuildTimeMs += static_cast<double>(timer.elapsed());
            system.jacobianXFunction = denseSystem.jacobianXFunction;
        }
        timer.restart();
        Matrix denseJx = evaluateMatrix(system.jacobianXFunction, x, p);
        result.derivativeEvalTimeMs += static_cast<double>(timer.elapsed());
        if (denseJx.rows() != system.unknownNumber || denseJx.cols() != system.unknownNumber) {
            result.warnings.push_back(QStringLiteral("Sensitivity state Jacobian dimensions are invalid."));
            return result;
        }
        if (!equationRowScaleApplied) {
            equationRowScale =
                sensitivityEquationRowScale(baseResult.tables,
                                            system.dofNumber,
                                            system.constraintNumber,
                                            system.unknownNumber,
                                            denseJx);
            scaleDenseRows(&jp, equationRowScale);
            equationRowScaleApplied = true;
        }
        scaleDenseRows(&denseJx, equationRowScale);
        timer.restart();
        linearSolve = solveSensitivityDense(denseJx,
                                            jp,
                                            options.rankTolerance,
                                            &result.jacobianConditionEstimate);
        result.linearSolveTimeMs += static_cast<double>(timer.elapsed());
        if (sparseSolveAttempted && linearSolve.ok) {
            result.warnings.push_back(QStringLiteral("Dense fallback (%1) was used for sensitivity solve.")
                                          .arg(linearSolve.method));
        }
    } else {
        result.jacobianConditionEstimate = 0.0;
    }

    if (!linearSolve.ok) {
        result.warnings.push_back(QStringLiteral("Sensitivity linear solve failed."));
        return result;
    }
    result.linearSolveMethod = linearSolve.method;
    const Matrix dxdp = linearSolve.dxdp;
    result.stateSensitivity = dxdp;

    Matrix stateDydp = Matrix::Zero(yx.rows(), jp.cols());
    Matrix dydp = Matrix::Zero(yx.rows(), jp.cols());
    if (yx.cols() == dxdp.rows() && yp.cols() == dxdp.cols()) {
        stateDydp = yx * dxdp;
        dydp = stateDydp + yp;
    } else {
        result.warnings.push_back(QStringLiteral("Response derivative dimensions are invalid."));
        return result;
    }

    result.responseSensitivity =
        Matrix::Zero(static_cast<int>(responses.size()), static_cast<int>(parameters.size()));
    result.responseStateSensitivity =
        Matrix::Zero(static_cast<int>(responses.size()), static_cast<int>(parameters.size()));
    result.responseExplicitSensitivity =
        Matrix::Zero(static_cast<int>(responses.size()), static_cast<int>(parameters.size()));
    for (int row = 0; row < std::min<int>(result.responseSensitivity.rows(), dydp.rows()); ++row) {
        for (int col = 0; col < std::min<int>(result.responseSensitivity.cols(), dydp.cols()); ++col) {
            result.responseSensitivity(row, col) = dydp(row, col);
            result.responseStateSensitivity(row, col) = stateDydp(row, col);
            result.responseExplicitSensitivity(row, col) = yp(row, col);
        }
    }

    if (result.linearSolveMethod == QStringLiteral("dense_svd")
        && (!std::isfinite(result.jacobianConditionEstimate)
            || result.jacobianConditionEstimate > 1.0 / std::max(options.rankTolerance, 1.0e-16))) {
        result.warnings.push_back(QStringLiteral("Sensitivity state Jacobian is rank deficient or ill-conditioned."));
    }
    if (!options.useSparseSolve
        && options.linearSolveMethod.trimmed().toLower() != QStringLiteral("cod")
        && options.linearSolveMethod.trimmed().toLower() != QStringLiteral("svd")) {
        result.warnings.push_back(QStringLiteral("Requested linearSolveMethod '%1' is not implemented in v1; dense %2 solve was used.")
                                      .arg(options.linearSolveMethod, result.linearSolveMethod));
    }
    result.success = true;
    return result;
}

} // namespace gt::analysis
