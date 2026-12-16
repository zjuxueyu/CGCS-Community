#include "analysis/ForceFindingMatrixBuilder.h"

#include <casadi/casadi.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>
#include <unordered_map>
#include <vector>

#include "model/GuiModel.h"
#include "model/ImportReviewGroup.h"

namespace {

using gt::analysis::BodyRecord;
using gt::analysis::ForceFindingMatrixData;
using gt::analysis::SolverTables;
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

casadi::SX concatVertical(std::initializer_list<casadi::SX> values) {
    return casadi::SX::vertcat(std::vector<casadi::SX>(values));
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

casadi::DM vectorToDm(const Vector& value) {
    casadi::DM result = casadi::DM::zeros(value.size(), 1);
    for (int idx = 0; idx < value.size(); ++idx) {
        result(idx) = value(idx);
    }
    return result;
}

Matrix dmToMatrix(const casadi::DM& value) {
    Matrix result(value.size1(), value.size2());
    for (casadi_int row = 0; row < value.size1(); ++row) {
        for (casadi_int col = 0; col < value.size2(); ++col) {
            result(row, col) = static_cast<double>(value(row, col));
        }
    }
    return result;
}

Matrix buildElementGroupMap(const std::vector<int>& lineElementIds,
                            const gt::model::GuiModel* guiModel,
                            const gt::analysis::ForceFindingOptions& options,
                            int* effectiveMemberCountOut) {
    const int memberCount = static_cast<int>(lineElementIds.size());
    if (effectiveMemberCountOut != nullptr) {
        *effectiveMemberCountOut = memberCount;
    }
    if (memberCount <= 0) {
        return Matrix::Zero(0, 0);
    }

    Matrix groupMap = Matrix::Identity(memberCount, memberCount);
    if (!options.useElementGroups) {
        return groupMap;
    }

    if (guiModel == nullptr) {
        throw std::runtime_error("Grouped self-stress solving requires a GUI model context.");
    }
    if (guiModel->elementGroups().empty()) {
        throw std::runtime_error("Element grouping is enabled, but no element groups are defined.");
    }

    std::vector<int> memberGroupIndex(static_cast<std::size_t>(memberCount), -1);
    int groupCount = 0;

    for (const auto& group : guiModel->elementGroups()) {
        if (gt::model::isImportReviewGroup(group.name,group.summary)) continue;
        if (group.memberIds.empty()) {
            continue;
        }

        const std::unordered_set<int> groupMembers(group.memberIds.begin(), group.memberIds.end());
        bool hitAny = false;
        for (int memberIdx = 0; memberIdx < memberCount; ++memberIdx) {
            if (!groupMembers.contains(lineElementIds[static_cast<std::size_t>(memberIdx)])) {
                continue;
            }
            if (memberGroupIndex[static_cast<std::size_t>(memberIdx)] >= 0) {
                throw std::runtime_error("At least one line element belongs to multiple element groups.");
            }
            memberGroupIndex[static_cast<std::size_t>(memberIdx)] = groupCount;
            hitAny = true;
        }

        if (hitAny) {
            ++groupCount;
        }
    }

    for (int memberIdx = 0; memberIdx < memberCount; ++memberIdx) {
        if (memberGroupIndex[static_cast<std::size_t>(memberIdx)] >= 0) {
            continue;
        }
        memberGroupIndex[static_cast<std::size_t>(memberIdx)] = groupCount;
        ++groupCount;
    }

    groupMap = Matrix::Zero(memberCount, groupCount);
    for (int memberIdx = 0; memberIdx < memberCount; ++memberIdx) {
        groupMap(memberIdx, memberGroupIndex[static_cast<std::size_t>(memberIdx)]) = 1.0;
    }
    if (effectiveMemberCountOut != nullptr) {
        *effectiveMemberCountOut = groupCount;
    }
    return groupMap;
}

casadi::SX buildConstraintFunctions(const SolverTables& tables,
                                    const casadi::SX& q,
                                    const casadi::SX& modifiedNodeC) {
    casadi::SX constraintFunctions = casadi::SX::zeros(0, 1);
    for (int row = 0; row < tables.constraintTable.rows(); ++row) {
        const int type = static_cast<int>(std::llround(tables.constraintTable(row, 1)));
        if (type == 1) {
            const int nodeId = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int dofIdx = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            const double prescribedValue = tables.constraintTable(row, 4);
            if (nodeId >= 0 && dofIdx >= 0 && dofIdx < 3) {
                constraintFunctions = casadi::SX::vertcat({constraintFunctions, modifiedNodeC(nodeId, dofIdx) - prescribedValue});
            } else if (dofIdx >= 3 && dofIdx < 6) {
                const BodyRecord* beamNodeRecord = beamNodeRecordForSolverNodeId(tables, nodeId + 1);
                if (beamNodeRecord != nullptr) {
                    constraintFunctions = casadi::SX::vertcat({
                        constraintFunctions,
                        q(beamNodeRecord->baseIndex + dofIdx) - prescribedValue});
                }
            }
        } else if (type == 2) {
            const int n1 = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int n2 = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            const int n3 = static_cast<int>(std::llround(tables.constraintTable(row, 4))) - 1;
            const int n4 = static_cast<int>(std::llround(tables.constraintTable(row, 5))) - 1;
            constraintFunctions = casadi::SX::vertcat({
                constraintFunctions,
                modifiedNodeC(n1, 0) - modifiedNodeC(n3, 0),
                modifiedNodeC(n1, 1) - modifiedNodeC(n3, 1),
                modifiedNodeC(n1, 2) - modifiedNodeC(n3, 2),
                modifiedNodeC(n2, 0) - modifiedNodeC(n4, 0),
                modifiedNodeC(n2, 1) - modifiedNodeC(n4, 1),
                modifiedNodeC(n2, 2) - modifiedNodeC(n4, 2)});
        } else if (type == 3) {
            const int n1 = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int n2 = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            constraintFunctions = casadi::SX::vertcat({
                constraintFunctions,
                modifiedNodeC(n1, 0) - modifiedNodeC(n2, 0),
                modifiedNodeC(n1, 1) - modifiedNodeC(n2, 1),
                modifiedNodeC(n1, 2) - modifiedNodeC(n2, 2)});
        } else if (type == 4) {
            const int n1 = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int n2 = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            const int n3 = static_cast<int>(std::llround(tables.constraintTable(row, 4))) - 1;
            const int n4 = static_cast<int>(std::llround(tables.constraintTable(row, 5))) - 1;
            const double ratio = tables.constraintTable(row, 6);
            const casadi::SX x1 = modifiedNodeC(n1, 0);
            const casadi::SX y1 = modifiedNodeC(n1, 1);
            const casadi::SX z1 = modifiedNodeC(n1, 2);
            const casadi::SX x2 = modifiedNodeC(n2, 0);
            const casadi::SX y2 = modifiedNodeC(n2, 1);
            const casadi::SX z2 = modifiedNodeC(n2, 2);
            const casadi::SX x3 = modifiedNodeC(n3, 0);
            const casadi::SX y3 = modifiedNodeC(n3, 1);
            const casadi::SX z3 = modifiedNodeC(n3, 2);
            const casadi::SX x4 = modifiedNodeC(n4, 0);
            const casadi::SX y4 = modifiedNodeC(n4, 1);
            const casadi::SX z4 = modifiedNodeC(n4, 2);
            constraintFunctions = casadi::SX::vertcat({
                constraintFunctions,
                x1 - x2 - ratio * x3 + ratio * x4,
                y1 - y2 - ratio * y3 + ratio * y4,
                z1 - z2 - ratio * z3 + ratio * z4,
                (x3 - x4) * (z1 - z4) - (x1 - x4) * (z3 - z4),
                (y3 - y4) * (z1 - z4) - (y1 - y4) * (z3 - z4)});
        } else if (type == 5) {
            const int n1 = static_cast<int>(std::llround(tables.constraintTable(row, 2))) - 1;
            const int n2 = static_cast<int>(std::llround(tables.constraintTable(row, 3))) - 1;
            const int n3 = static_cast<int>(std::llround(tables.constraintTable(row, 4))) - 1;
            const int n4 = static_cast<int>(std::llround(tables.constraintTable(row, 5))) - 1;
            const int n5 = static_cast<int>(std::llround(tables.constraintTable(row, 7))) - 1;
            const int n6 = static_cast<int>(std::llround(tables.constraintTable(row, 8))) - 1;
            const int n7 = static_cast<int>(std::llround(tables.constraintTable(row, 9))) - 1;
            const double ratio = tables.constraintTable(row, 6);
            const casadi::SX x1 = modifiedNodeC(n1, 0);
            const casadi::SX y1 = modifiedNodeC(n1, 1);
            const casadi::SX z1 = modifiedNodeC(n1, 2);
            const casadi::SX x2 = modifiedNodeC(n2, 0);
            const casadi::SX y2 = modifiedNodeC(n2, 1);
            const casadi::SX z2 = modifiedNodeC(n2, 2);
            const casadi::SX x3 = modifiedNodeC(n3, 0);
            const casadi::SX y3 = modifiedNodeC(n3, 1);
            const casadi::SX z3 = modifiedNodeC(n3, 2);
            const casadi::SX x4 = modifiedNodeC(n4, 0);
            const casadi::SX y4 = modifiedNodeC(n4, 1);
            const casadi::SX z4 = modifiedNodeC(n4, 2);
            const casadi::SX x5 = modifiedNodeC(n5, 0);
            const casadi::SX y5 = modifiedNodeC(n5, 1);
            const casadi::SX z5 = modifiedNodeC(n5, 2);
            const casadi::SX x6 = modifiedNodeC(n6, 0);
            const casadi::SX y6 = modifiedNodeC(n6, 1);
            const casadi::SX z6 = modifiedNodeC(n6, 2);
            const casadi::SX x7 = modifiedNodeC(n7, 0);
            const casadi::SX y7 = modifiedNodeC(n7, 1);
            const casadi::SX z7 = modifiedNodeC(n7, 2);
            constraintFunctions = casadi::SX::vertcat({
                constraintFunctions,
                x1 - x2 - ratio * x3 + ratio * x4,
                y1 - y2 - ratio * y3 + ratio * y4,
                z1 - z2 - ratio * z3 + ratio * z4,
                (x3 - x4) * (z1 - z4) - (x1 - x4) * (z3 - z4),
                (y3 - y4) * (z1 - z4) - (y1 - y4) * (z3 - z4),
                (x5 - x6) * (z6 - z7) - (x6 - x7) * (z5 - z6),
                (y5 - y6) * (z6 - z7) - (y6 - y7) * (z5 - z6)});
        }
    }
    return constraintFunctions;
}

} // namespace

namespace gt::analysis {

ForceFindingMatrixData ForceFindingMatrixBuilder::build(const SolverTables& tables,
                                                        const gt::model::GuiModel* guiModel,
                                                        const ForceFindingOptions& options) {
    ForceFindingMatrixData matrixData;
    const int rigidBodyNumber = countBodies(tables.bodyRecords, 3);
    const int strutNumber = countBodies(tables.bodyRecords, 2);
    const int beamNodeNumber = countBodies(tables.bodyRecords, 6);
    const int otherNodeNumber = countBodies(tables.bodyRecords, 4);
    const int dofNumber =
        6 * rigidBodyNumber + 5 * strutNumber + 6 * beamNodeNumber + 3 * otherNodeNumber;

    casadi::SX q = casadi::SX::sym("q", dofNumber, 1);
    const auto [modifiedNodeC, initialQ] = buildModifiedNodeCoordinates(tables, q);

    matrixData.memberElementIds = tables.lineElementIds;
    matrixData.memberCount = static_cast<int>(tables.lineElementIds.size());
    matrixData.effectiveMemberCount = matrixData.memberCount;
    matrixData.groupMap = Matrix::Identity(matrixData.memberCount, matrixData.memberCount);
    matrixData.memberTypes.reserve(static_cast<std::size_t>(matrixData.memberCount));

    casadi::SX lengthFunctions = casadi::SX::zeros(0, 1);
    const int lineRowOffset = static_cast<int>(tables.elementTable.rows()) - matrixData.memberCount;
    for (int memberIdx = 0; memberIdx < matrixData.memberCount; ++memberIdx) {
        const int row = lineRowOffset + memberIdx;
        if (row < 0 || row >= tables.elementTable.rows()) {
            continue;
        }

        const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
        matrixData.memberTypes.push_back(elemType);
        if (elemType != 0 && elemType != 1) {
            continue;
        }

        const std::vector<int> nodeSequence = getNodeSequence(tables.elementTable, row);
        const int nodeCount = static_cast<int>(nodeSequence.size());
        if (nodeCount < 2) {
            lengthFunctions = casadi::SX::vertcat({lengthFunctions, casadi::SX(0)});
            continue;
        }

        casadi::SX nodeCoords = casadi::SX::zeros(3 * nodeCount, 1);
        for (int idx = 0; idx < nodeCount; ++idx) {
            const int solverNodeId = nodeSequence[static_cast<std::size_t>(idx)] - 1;
            nodeCoords(3 * idx + 0) = modifiedNodeC(solverNodeId, 0);
            nodeCoords(3 * idx + 1) = modifiedNodeC(solverNodeId, 1);
            nodeCoords(3 * idx + 2) = modifiedNodeC(solverNodeId, 2);
        }
        lengthFunctions = casadi::SX::vertcat({lengthFunctions, buildLengthExpression(nodeCoords, nodeCount)});
    }

    if (matrixData.memberCount > 0) {
        const casadi::SX AExpr = casadi::SX::jacobian(lengthFunctions, q).T();
        casadi::Function AFunc("gtm_cpp_forcefinding_A", std::vector<casadi::SX>{q}, std::vector<casadi::SX>{AExpr});
        matrixData.A = dmToMatrix(AFunc(std::vector<casadi::DM>{vectorToDm(initialQ)}).front());
    } else {
        matrixData.A = Matrix::Zero(dofNumber, 0);
    }

    const casadi::SX constraintFunctions = buildConstraintFunctions(tables, q, modifiedNodeC);
    matrixData.constraintEquationCount = static_cast<int>(constraintFunctions.size1());
    if (matrixData.constraintEquationCount > 0) {
        const casadi::SX CExpr = casadi::SX::jacobian(constraintFunctions, q).T();
        casadi::Function CFunc("gtm_cpp_forcefinding_C", std::vector<casadi::SX>{q}, std::vector<casadi::SX>{CExpr});
        matrixData.C = dmToMatrix(CFunc(std::vector<casadi::DM>{vectorToDm(initialQ)}).front());
    } else {
        matrixData.C = Matrix::Zero(dofNumber, 0);
    }

    if (matrixData.memberCount > 0) {
        matrixData.groupMap = buildElementGroupMap(tables.lineElementIds,
                                                   guiModel,
                                                   options,
                                                   &matrixData.effectiveMemberCount);
        matrixData.AEffective = matrixData.A * matrixData.groupMap;
    } else {
        matrixData.groupMap = Matrix::Zero(0, 0);
        matrixData.AEffective = matrixData.A;
    }

    matrixData.equilibriumMatrix =
        Matrix::Zero(dofNumber, matrixData.effectiveMemberCount + matrixData.constraintEquationCount);
    if (matrixData.effectiveMemberCount > 0) {
        matrixData.equilibriumMatrix.block(0, 0, dofNumber, matrixData.effectiveMemberCount) = matrixData.AEffective;
    }
    if (matrixData.constraintEquationCount > 0) {
        matrixData.equilibriumMatrix.block(0,
                                           matrixData.effectiveMemberCount,
                                           dofNumber,
                                           matrixData.constraintEquationCount) = matrixData.C;
    }
    return matrixData;
}

} // namespace gt::analysis
