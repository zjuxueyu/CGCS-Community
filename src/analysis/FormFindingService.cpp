#include "analysis/SlidingCableLaw.h"
#include "model/AxialSpring.h"
#include "analysis/StaticEquilibriumSolve.h"
#include "analysis/SealedGasSystem.h"
#include "analysis/FormFindingService.h"
#include "analysis/DrivenContact.h"
#include "analysis/DriveEquilibrium.h"
#include <utility>
#include "analysis/PulleyCableTables.h"

#include "analysis/MembraneMaterial.h"
#include "model/MembraneRemeshingService.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <limits>
#include <vector>

#include "analysis/FormFindingResultFrame.h"

namespace {

using gt::analysis::BodyRecord;
using gt::analysis::FormFindingResult;
using gt::analysis::MembraneStressResult;
using gt::analysis::SolverTables;
using gt::analysis::SealedGas;
using gt::analysis::SealedGasDriveCache;
using gt::analysis::buildSplitSystem;
using gt::analysis::computeOrthotropicMembraneStress;
using gt::analysis::kMembraneTableColumnCount;
using gt::analysis::kMembraneTableE1hColumn;
using gt::analysis::kMembraneTableE2hColumn;
using gt::analysis::kMembraneTableG12hColumn;
using gt::analysis::kMembraneTableMaterialAngleColumn;
using gt::analysis::kMembraneTableMaterialModelColumn;
using gt::analysis::kMembraneTableNu12Column;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;
using gt::math::Vector3;

constexpr double kAdaptiveResidualRelativeFactor = 1.0e-10;
constexpr double kAdaptiveResidualMinimum = 1.0e-5;

double beamAxialRestLength(const gt::analysis::BeamElementRecord& beamElement) {
    const double thermalScale = 1.0 + beamElement.thermalStrain;
    if (!(beamElement.referenceLength > 1.0e-12) || !std::isfinite(thermalScale) || thermalScale <= 1.0e-12) {
        return 0.0;
    }
    return beamElement.referenceLength * thermalScale;
}

double elapsedMilliseconds(const std::chrono::steady_clock::time_point& startTime,
                           const std::chrono::steady_clock::time_point& endTime) {
    return std::chrono::duration<double, std::milli>(endTime - startTime).count();
}

void emitStage(const gt::analysis::FormFindingOptions& options,
               const QString& stage,
               const std::chrono::steady_clock::time_point& startTime) {
    if (options.stageCallback) {
        options.stageCallback(stage,
                              elapsedMilliseconds(startTime, std::chrono::steady_clock::now()));
    }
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

gt::math::Matrix3 rotationMatrix(double ax, double ay, double az) {
    const double cx = std::cos(ax);
    const double sx = std::sin(ax);
    const double cy = std::cos(ay);
    const double sy = std::sin(ay);
    const double cz = std::cos(az);
    const double sz = std::sin(az);

    gt::math::Matrix3 A1;
    A1 << 1.0, 0.0, 0.0,
          0.0, cx, -sx,
          0.0, sx, cx;
    gt::math::Matrix3 A2;
    A2 << cy, 0.0, sy,
          0.0, 1.0, 0.0,
          -sy, 0.0, cy;
    gt::math::Matrix3 A3;
    A3 << cz, -sz, 0.0,
          sz, cz, 0.0,
          0.0, 0.0, 1.0;
    return A1 * A2 * A3;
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

double sequenceLength(const std::unordered_map<int, Vector3>& coords,
                      const std::vector<int>& sequence) {
    if (sequence.size() < 2) {
        return 0.0;
    }
    double totalLength = 0.0;
    for (std::size_t idx = 0; idx + 1 < sequence.size(); ++idx) {
        const auto aIt = coords.find(sequence[idx]);
        const auto bIt = coords.find(sequence[idx + 1]);
        if (aIt == coords.end() || bIt == coords.end()) {
            continue;
        }
        totalLength += (aIt->second - bIt->second).norm();
    }
    return totalLength;
}

std::unordered_map<int, Vector3> solverNodeCoordinates(const SolverTables& tables) {
    std::unordered_map<int, Vector3> coords;
    coords.reserve(static_cast<std::size_t>(std::max(0, static_cast<int>(tables.nodeTable.rows()))));
    if (tables.nodeTable.cols() < 4) {
        return coords;
    }
    for (int row = 0; row < tables.nodeTable.rows(); ++row) {
        const int solverNodeId = static_cast<int>(std::llround(tables.nodeTable(row, 0)));
        if (solverNodeId <= 0) {
            continue;
        }
        coords[solverNodeId] = Vector3(tables.nodeTable(row, 1),
                                       tables.nodeTable(row, 2),
                                       tables.nodeTable(row, 3));
    }
    return coords;
}

double loadForceRms(const SolverTables& tables) {
    if (tables.loadTable.rows() <= 0 || tables.loadTable.cols() < 4) {
        return 0.0;
    }
    long double sumSquared = 0.0L;
    int count = 0;
    for (int row = 0; row < tables.loadTable.rows(); ++row) {
        const double fx = tables.loadTable(row, 1);
        const double fy = tables.loadTable(row, 2);
        const double fz = tables.loadTable(row, 3);
        const double squared = fx * fx + fy * fy + fz * fz;
        if (!std::isfinite(squared)) {
            continue;
        }
        sumSquared += static_cast<long double>(squared);
        ++count;
    }
    return count > 0
               ? std::sqrt(static_cast<double>(sumSquared / static_cast<long double>(count)))
               : 0.0;
}

double lineElementForceRms(const SolverTables& tables) {
    if (tables.elementTable.rows() <= 0 || tables.elementTable.cols() < 6 || tables.lineElementIds.empty()) {
        return 0.0;
    }

    const std::unordered_map<int, Vector3> coords = solverNodeCoordinates(tables);
    const int lineStartRow = std::max(0,
                                      static_cast<int>(tables.elementTable.rows())
                                          - static_cast<int>(tables.lineElementIds.size()));
    long double sumSquared = 0.0L;
    int count = 0;
    const auto pulleys=gt::analysis::pulleyCableRows(tables);

    for (int row = lineStartRow; row < tables.elementTable.rows(); ++row) {
        const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
        const double axialRigidity = tables.elementTable(row, 2);
        const double forceValue = tables.elementTable(row, 3);
        const double restLength = tables.elementTable(row, 4);

        double force = 0.0;
        if (elemType == 0) {
            force = forceValue;
        } else if (elemType == 1 && restLength > 0.0 && axialRigidity > 0.0) {
            const std::vector<int> nodeSequence = getNodeSequence(tables.elementTable, row);
            const auto pulley=pulleys.find(row);
            const double currentLength = pulley==pulleys.end() ? sequenceLength(coords,nodeSequence)
                : pulley->second.length([&](int i) {
                    const auto& v=coords.at(i+1);
                    return std::array<double,3>{v[0],v[1],v[2]};
                });
            if (std::isfinite(currentLength)) {
                auto it=tables.axialSprings.constFind(row-lineStartRow);
                force = it!=tables.axialSprings.cend() ? gt::model::springForce(it.value(),currentLength)
                                                      : axialRigidity / restLength * (currentLength - restLength);
                if (pulley != pulleys.end()) force = std::max(0., force);
            }
        }

        if (!std::isfinite(force)) {
            continue;
        }
        sumSquared += static_cast<long double>(force) * static_cast<long double>(force);
        ++count;
    }

    return count > 0
               ? std::sqrt(static_cast<double>(sumSquared / static_cast<long double>(count)))
               : 0.0;
}

bool membraneMetric(const std::unordered_map<int, Vector3>& coords,
                    int subnodeId1,
                    int subnodeId2,
                    int subnodeId3,
                    double* g11Out,
                    double* g12Out,
                    double* g22Out) {
    if (g11Out == nullptr || g12Out == nullptr || g22Out == nullptr) {
        return false;
    }
    const auto it1 = coords.find(subnodeId1);
    const auto it2 = coords.find(subnodeId2);
    const auto it3 = coords.find(subnodeId3);
    if (it1 == coords.end() || it2 == coords.end() || it3 == coords.end()) {
        return false;
    }

    const Vector3 d1 = it2->second - it1->second;
    const Vector3 d2 = it3->second - it1->second;
    *g11Out = d1.dot(d1);
    *g12Out = d1.dot(d2);
    *g22Out = d2.dot(d2);
    return std::isfinite(*g11Out)
           && std::isfinite(*g12Out)
           && std::isfinite(*g22Out)
           && (*g11Out * *g22Out - *g12Out * *g12Out) > 1.0e-12;
}

double membraneStressFromRow(const Matrix& membraneTable,
                             int row,
                             const std::vector<int>& solverNodeToSubnodeId,
                             const std::unordered_map<int, Vector3>& solvedSubnodeCoords) {
    if (row < 0 || row >= membraneTable.rows() || membraneTable.cols() < 11) {
        return 0.0;
    }

    const int elemType = static_cast<int>(std::llround(membraneTable(row, 1)));
    const double surfaceStiffness = membraneTable(row, 2);
    const double forceValue = membraneTable(row, 3);
    if (elemType == 0) {
        return forceValue;
    }
    if (elemType != 1 || !(surfaceStiffness > 0.0)) {
        return 0.0;
    }

    const int solverNode1 = static_cast<int>(std::llround(membraneTable(row, 8)));
    const int solverNode2 = static_cast<int>(std::llround(membraneTable(row, 9)));
    const int solverNode3 = static_cast<int>(std::llround(membraneTable(row, 10)));
    if (solverNode1 <= 0
        || solverNode2 <= 0
        || solverNode3 <= 0
        || solverNode1 > static_cast<int>(solverNodeToSubnodeId.size())
        || solverNode2 > static_cast<int>(solverNodeToSubnodeId.size())
        || solverNode3 > static_cast<int>(solverNodeToSubnodeId.size())) {
        return 0.0;
    }

    const int subnodeId1 = solverNodeToSubnodeId[static_cast<std::size_t>(solverNode1 - 1)];
    const int subnodeId2 = solverNodeToSubnodeId[static_cast<std::size_t>(solverNode2 - 1)];
    const int subnodeId3 = solverNodeToSubnodeId[static_cast<std::size_t>(solverNode3 - 1)];

    double g11 = 0.0;
    double g12 = 0.0;
    double g22 = 0.0;
    if (!membraneMetric(solvedSubnodeCoords, subnodeId1, subnodeId2, subnodeId3, &g11, &g12, &g22)) {
        return 0.0;
    }

    const double G11 = membraneTable(row, 5);
    const double G12 = membraneTable(row, 6);
    const double G22 = membraneTable(row, 7);
    const double detG = G11 * G22 - G12 * G12;
    if (!(detG > 1.0e-12)) {
        return 0.0;
    }

    if (membraneTable.cols() >= kMembraneTableColumnCount
        && std::llround(membraneTable(row, kMembraneTableMaterialModelColumn)) == 1) {
        MembraneStressResult stress;
        if (computeOrthotropicMembraneStress({g11, g12, g22},
                                             {G11, G12, G22},
                                             membraneTable(row, kMembraneTableE1hColumn),
                                             membraneTable(row, kMembraneTableE2hColumn),
                                             membraneTable(row, kMembraneTableG12hColumn),
                                             membraneTable(row, kMembraneTableNu12Column),
                                             membraneTable(row, kMembraneTableMaterialAngleColumn),
                                             &stress)) {
            return stress.scalarForce;
        }
        return 0.0;
    }

    gt::analysis::MembraneStressResult stress;
    if (gt::analysis::computeIsotropicMembraneStress({g11, g12, g22}, {G11, G12, G22},
                                                     surfaceStiffness, membraneTable(row, 4), &stress)) {
        return stress.scalarForce;
    }
    return 0.0;
}

std::unordered_map<int, Vector3> reconstructSolvedSubnodeCoords(const SolverTables& tables,
                                                                const Vector& q,
                                                                const Matrix& activeCoords) {
    std::unordered_map<int, Vector3> coords;
    for (int row = 0; row < activeCoords.rows() && row < static_cast<int>(tables.solverNodeToSubnodeId.size()); ++row) {
        coords[tables.solverNodeToSubnodeId[static_cast<std::size_t>(row)]] =
            Vector3(activeCoords(row, 0), activeCoords(row, 1), activeCoords(row, 2));
    }

    for (const BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0 || record.ownedSubnodeIds.empty()) {
            continue;
        }

        if (record.solverType == 3) {
            const Vector3 center = meanPoint(record.initialActiveCoords);
            const Vector3 translation(q(record.baseIndex + 0),
                                      q(record.baseIndex + 1),
                                      q(record.baseIndex + 2));
            const gt::math::Matrix3 rotation = rotationMatrix(q(record.baseIndex + 3),
                                                              q(record.baseIndex + 4),
                                                              q(record.baseIndex + 5));
            for (std::size_t idx = 0; idx < record.ownedSubnodeIds.size(); ++idx) {
                const Vector3 local = record.initialOwnedCoords[idx] - center;
                coords[record.ownedSubnodeIds[idx]] = translation + rotation * local;
            }
        } else if (record.solverType == 2) {
            const Vector3 center = meanPoint(record.initialActiveCoords);
            const Vector3 axis = axisUnit(record.initialActiveCoords);
            const Vector3 translation(q(record.baseIndex + 0),
                                      q(record.baseIndex + 1),
                                      q(record.baseIndex + 2));
            const Vector3 direction(std::sin(q(record.baseIndex + 4)),
                                    -std::cos(q(record.baseIndex + 4)) * std::sin(q(record.baseIndex + 3)),
                                    std::cos(q(record.baseIndex + 4)) * std::cos(q(record.baseIndex + 3)));
            for (std::size_t idx = 0; idx < record.ownedSubnodeIds.size(); ++idx) {
                const double scalarCoord = (record.initialOwnedCoords[idx] - center).dot(axis);
                coords[record.ownedSubnodeIds[idx]] = translation + scalarCoord * direction;
            }
        } else if (record.solverType == 4) {
            // Solved as its one solved point: the other subnodes keep their offsets from it.
            const Vector3 point(q(record.baseIndex + 0),
                                q(record.baseIndex + 1),
                                q(record.baseIndex + 2));
            const Vector3 anchor = meanPoint(record.initialActiveCoords);
            for (std::size_t idx = 0; idx < record.ownedSubnodeIds.size(); ++idx) {
                coords[record.ownedSubnodeIds[idx]] =
                    idx < record.initialOwnedCoords.size() ? point + (record.initialOwnedCoords[idx] - anchor) : point;
            }
        }
    }

    return coords;
}

std::vector<double> computeElementForces(const SolverTables& tables,
                                         const std::unordered_map<int, Vector3>& solvedSubnodeCoords) {
    const auto pulleys=gt::analysis::pulleyCableRows(tables);
    std::vector<double> forces;
    forces.assign(tables.modelElementIds.size(), 0.0);
    std::unordered_map<int, int> elementIndexById;
    elementIndexById.reserve(tables.modelElementIds.size());
    for (int idx = 0; idx < static_cast<int>(tables.modelElementIds.size()); ++idx) {
        elementIndexById[tables.modelElementIds[static_cast<std::size_t>(idx)]] = idx;
    }

    for (int row = 0; row < tables.elementTable.rows(); ++row) {
        const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
        const std::vector<int> nodeSequence = getNodeSequence(tables.elementTable, row);
        if (nodeSequence.size() < 2) {
            continue;
        }

        std::vector<int> subnodeSequence;
        subnodeSequence.reserve(nodeSequence.size());
        for (int solverNodeId : nodeSequence) {
            if (solverNodeId <= 0 || solverNodeId > static_cast<int>(tables.solverNodeToSubnodeId.size())) {
                continue;
            }
            subnodeSequence.push_back(tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverNodeId - 1)]);
        }

        const double axialRigidity = tables.elementTable(row, 2);
        const double forceValue = tables.elementTable(row, 3);
        const double restLength = tables.elementTable(row, 4);
        const auto pulley=pulleys.find(row);
        const double currentLength = pulley==pulleys.end() ? sequenceLength(solvedSubnodeCoords, subnodeSequence)
                                                            : pulley->second.lengthAt(tables,solvedSubnodeCoords);
        const int lineIndex = row - (tables.elementTable.rows() - static_cast<int>(tables.lineElementIds.size()));
        if (lineIndex < 0 || lineIndex >= static_cast<int>(tables.lineElementIds.size())) {
            continue;
        }
        const int elementId = tables.lineElementIds[static_cast<std::size_t>(lineIndex)];
        const auto indexIt = elementIndexById.find(elementId);
        if (indexIt == elementIndexById.end()) {
            continue;
        }

        if(auto it=tables.axialSprings.constFind(lineIndex);it!=tables.axialSprings.cend()) {
            auto s=it.value();s["freeLength"]=restLength;
            forces[indexIt->second]=gt::model::springForce(s,currentLength);
        } else if (elemType == 0) {
            forces[static_cast<std::size_t>(indexIt->second)] = forceValue;
        } else if (elemType == 1 && restLength > 0.0) {
            const double force=axialRigidity/restLength*(currentLength-restLength);
            forces[static_cast<std::size_t>(indexIt->second)] =
                pulley==pulleys.end() ? force : std::max(0.,force);
        } else {
            forces[static_cast<std::size_t>(indexIt->second)] = 0.0;
        }
    }

    for (int row = 0; row < tables.membraneTable.rows() && row < static_cast<int>(tables.membraneElementIds.size()); ++row) {
        const int elementId = tables.membraneElementIds[static_cast<std::size_t>(row)];
        const auto indexIt = elementIndexById.find(elementId);
        if (indexIt == elementIndexById.end()) {
            continue;
        }
        forces[static_cast<std::size_t>(indexIt->second)] =
            membraneStressFromRow(tables.membraneTable, row, tables.solverNodeToSubnodeId, solvedSubnodeCoords);
    }

    return forces;
}

std::vector<double> computeBeamElementForces(const SolverTables& tables,
                                             const std::unordered_map<int, Vector3>& solvedSubnodeCoords) {
    std::vector<double> forces;
    forces.reserve(tables.beamElementRecords.size());
    for (const auto& beamElement : tables.beamElementRecords) {
        const auto startIt = solvedSubnodeCoords.find(
            beamElement.startSolverNodeId > 0
                && beamElement.startSolverNodeId <= static_cast<int>(tables.solverNodeToSubnodeId.size())
                ? tables.solverNodeToSubnodeId[static_cast<std::size_t>(beamElement.startSolverNodeId - 1)]
                : 0);
        const auto endIt = solvedSubnodeCoords.find(
            beamElement.endSolverNodeId > 0
                && beamElement.endSolverNodeId <= static_cast<int>(tables.solverNodeToSubnodeId.size())
                ? tables.solverNodeToSubnodeId[static_cast<std::size_t>(beamElement.endSolverNodeId - 1)]
                : 0);
        if (startIt == solvedSubnodeCoords.end() || endIt == solvedSubnodeCoords.end()) {
            forces.push_back(0.0);
            continue;
        }
        const double referenceLength = beamAxialRestLength(beamElement);
        const double currentLength = (endIt->second - startIt->second).norm();
        if (!(referenceLength > 1.0e-12) || !(beamElement.axialRigidity > 0.0) || !std::isfinite(currentLength)) {
            forces.push_back(0.0);
            continue;
        }
        forces.push_back(beamElement.axialRigidity / referenceLength * (currentLength - referenceLength));
    }
    return forces;
}

Vector coerceStoredGuess(const gt::model::SolutionGuess& storedGuess,
                         int expectedDof,
                         int expectedConstraint,
                         int expectedUnknown) {
    if (storedGuess.values.empty()) {
        return Vector::Zero(0);
    }
    if (storedGuess.dofNumber > 0 && storedGuess.dofNumber != expectedDof) {
        return Vector::Zero(0);
    }
    if (storedGuess.unknownNumber > 0 && storedGuess.unknownNumber != expectedUnknown) {
        return Vector::Zero(0);
    }
    if (storedGuess.constraintNumber > 0 && storedGuess.constraintNumber != expectedConstraint) {
        return Vector::Zero(0);
    }

    const int valueCount = static_cast<int>(storedGuess.values.size());
    if (valueCount != expectedUnknown && valueCount != expectedDof) {
        return Vector::Zero(0);
    }

    Vector candidate;
    if (valueCount == expectedUnknown) {
        candidate = Vector::Zero(expectedUnknown);
        for (int idx = 0; idx < expectedUnknown; ++idx) {
            candidate(idx) = storedGuess.values[static_cast<std::size_t>(idx)];
        }
        if (!candidate.allFinite()) {
            return Vector::Zero(0);
        }
        return candidate;
    }

    candidate = Vector::Zero(expectedUnknown);
    for (int idx = 0; idx < expectedDof; ++idx) {
        candidate(idx) = storedGuess.values[static_cast<std::size_t>(idx)];
    }
    if (!candidate.allFinite()) {
        return Vector::Zero(0);
    }
    return candidate;
}

double medianOfPositiveValues(std::vector<double>* values) {
    if (values == nullptr || values->empty()) {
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

struct EquationRowScaling {
    Vector rowScale;
    double translationScale = 1.0;
    double rotationScale = 1.0;
    double constraintScale = 1.0;
};

EquationRowGroups classifyEquationRows(const SolverTables& tables,
                                       const gt::analysis::CasadiEquilibriumSystem& system) {
    EquationRowGroups groups;
    groups.translationRows.reserve(static_cast<std::size_t>(std::max(0, system.dofNumber)));
    groups.rotationRows.reserve(static_cast<std::size_t>(std::max(0, system.dofNumber)));
    groups.constraintRows.reserve(static_cast<std::size_t>(std::max(0, system.constraintNumber)));

    auto addRow = [&](int row, std::vector<int>* target) {
        if (target == nullptr || row < 0 || row >= system.dofNumber) {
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

    for (int row = system.dofNumber;
         row < system.dofNumber + system.constraintNumber && row < system.unknownNumber;
         ++row) {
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

EquationRowScaling autoEquationRowScaling(const SolverTables& tables,
                                          const gt::analysis::CasadiEquilibriumSystem& system,
                                          const gt::analysis::FormFindingOptions& options,
                                          const Vector& initialGuess, const SealedGas* gas) {
    EquationRowScaling scaling;
    if (system.unknownNumber <= 0 || initialGuess.size() != system.unknownNumber) {
        scaling.rowScale = Vector::Ones(std::max(0, system.unknownNumber));
        return scaling;
    }

    scaling.rowScale = Vector::Ones(system.unknownNumber);
    const EquationRowGroups groups = classifyEquationRows(tables, system);

    double translationMedian = 0.0;
    double rotationMedian = 0.0;
    double structuralMedian = 0.0;
    double constraintMedian = 0.0;

    if (system.sparseJacobianFunction) {
        const SparseMatrix jacobian = system.sparseJacobianFunction(initialGuess);
        if (jacobian.rows() != system.unknownNumber || jacobian.cols() != system.unknownNumber) {
            return scaling;
        }

        Vector rowSquaredNorms = Vector::Zero(system.unknownNumber);
        if (gas) {
            const Matrix u = gas->columns(initialGuess);
            rowSquaredNorms = gt::analysis::lowRankRowSquaredNorms(
                jacobian, u, u * gas->signs(initialGuess).asDiagonal());
        } else {
            for (int outer = 0; outer < jacobian.outerSize(); ++outer) {
                for (SparseMatrix::InnerIterator it(jacobian, outer); it; ++it) {
                    const int row = static_cast<int>(it.row());
                    if (row >= 0 && row < system.unknownNumber)
                        rowSquaredNorms[row] += it.value() * it.value();
                }
            }
        }

        const auto rowNorm = [&rowSquaredNorms](int row) {
            return std::sqrt(rowSquaredNorms[row]);
        };
        std::vector<int> structuralRows;
        structuralRows.reserve(static_cast<std::size_t>(std::max(0, system.dofNumber)));
        for (int row = 0; row < system.dofNumber; ++row) {
            structuralRows.push_back(row);
        }
        translationMedian = medianSelectedRowNorm(groups.translationRows, rowNorm);
        rotationMedian = medianSelectedRowNorm(groups.rotationRows, rowNorm);
        structuralMedian = medianSelectedRowNorm(structuralRows, rowNorm);
        constraintMedian = medianSelectedRowNorm(groups.constraintRows, rowNorm);
    } else {
        const Matrix jacobian = system.jacobianFunction(initialGuess);
        if (jacobian.rows() != system.unknownNumber || jacobian.cols() != system.unknownNumber) {
            return scaling;
        }

        const auto rowNorm = [&jacobian](int row) {
            return jacobian.row(row).norm();
        };
        std::vector<int> structuralRows;
        structuralRows.reserve(static_cast<std::size_t>(std::max(0, system.dofNumber)));
        for (int row = 0; row < system.dofNumber; ++row) {
            structuralRows.push_back(row);
        }
        translationMedian = medianSelectedRowNorm(groups.translationRows, rowNorm);
        rotationMedian = medianSelectedRowNorm(groups.rotationRows, rowNorm);
        structuralMedian = medianSelectedRowNorm(structuralRows, rowNorm);
        constraintMedian = medianSelectedRowNorm(groups.constraintRows, rowNorm);
    }

    if (translationMedian > 0.0 && rotationMedian > 0.0) {
        scaling.rotationScale = std::clamp(translationMedian / rotationMedian, 1.0e-3, 1.0e3);
    }
    if (structuralMedian > 0.0 && constraintMedian > 0.0) {
        scaling.constraintScale = std::clamp(structuralMedian / constraintMedian, 1.0, 1.0e12);
    }

    for (int row : groups.rotationRows) {
        if (row >= 0 && row < scaling.rowScale.size()) {
            scaling.rowScale(row) = scaling.rotationScale;
        }
    }
    for (int row : groups.constraintRows) {
        if (row >= 0 && row < scaling.rowScale.size()) {
            scaling.rowScale(row) = scaling.constraintScale;
        }
    }

    scaling.translationScale = 1.0;
    Q_UNUSED(options);
    return scaling;
}

struct InternalMembraneNode {
    int solverNodeId = 0;
    Vector3 referenceCoord = Vector3::Zero();
};

std::vector<InternalMembraneNode> collectInternalMembraneNodes(
    const gt::model::GuiModel& guiModel,
    const SolverTables& tables) {
    std::set<int> membraneSubnodes;
    std::map<std::pair<int, int>, int> membraneEdgeUseCount;
    std::set<int> connectedToNonMembrane;
    // type0 单元（给定内力，索或杆）本身不提供材料切线刚度，仅连接此类单元的节点和
    // 内部膜节点一样存在切线亏秩，需要同伦虚拟支座。type0Subnodes 记录触及 type0 单元
    // 的节点；connectedToOther 记录触及任何"非 type0"单元（膜/type1 线单元/梁）的节点，
    // 二者结合即可判定"仅连接 type0 单元"的节点。
    std::set<int> type0Subnodes;
    std::set<int> connectedToOther;

    const auto isType0Line = [](const gt::model::Element& element) {
        return gt::model::isLineElement(element) && element.analysisType == 0;
    };

    for (const gt::model::Element& element : guiModel.elements()) {
        if (gt::model::isMembraneElement(element) && element.subnodeIds.size() == 3) {
            for (int subnodeId : element.subnodeIds) {
                membraneSubnodes.insert(subnodeId);
                connectedToOther.insert(subnodeId);
            }
            const std::array<std::pair<int, int>, 3> edges = {
                std::pair<int, int>{element.subnodeIds[0], element.subnodeIds[1]},
                std::pair<int, int>{element.subnodeIds[1], element.subnodeIds[2]},
                std::pair<int, int>{element.subnodeIds[2], element.subnodeIds[0]}
            };
            for (auto edge : edges) {
                if (edge.second < edge.first) {
                    std::swap(edge.first, edge.second);
                }
                ++membraneEdgeUseCount[edge];
            }
            continue;
        }
        if (gt::model::isLineElement(element)) {
            const bool type0 = isType0Line(element);
            for (int subnodeId : element.subnodeIds) {
                connectedToNonMembrane.insert(subnodeId);
                if (type0) {
                    type0Subnodes.insert(subnodeId);
                } else {
                    connectedToOther.insert(subnodeId);
                }
            }
        }
    }

    for (const gt::model::BeamElement& beam : guiModel.beamElements()) {
        if (beam.enabled) {
            connectedToNonMembrane.insert(beam.startSubnodeId);
            connectedToNonMembrane.insert(beam.endSubnodeId);
            connectedToOther.insert(beam.startSubnodeId);
            connectedToOther.insert(beam.endSubnodeId);
        }
    }

    std::set<int> boundarySubnodes;
    for (const auto& entry : membraneEdgeUseCount) {
        if (entry.second == 1) {
            boundarySubnodes.insert(entry.first.first);
            boundarySubnodes.insert(entry.first.second);
        }
    }

    std::set<int> fixedSubnodes;
    for (const gt::model::Constraint& constraint : guiModel.constraints()) {
        if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
            || constraint.subnodeIds.empty()) {
            continue;
        }
        if (constraint.fixedTranslations[0]
            && constraint.fixedTranslations[1]
            && constraint.fixedTranslations[2]) {
            fixedSubnodes.insert(constraint.subnodeIds.front());
        }
    }

    std::vector<InternalMembraneNode> nodes;
    nodes.reserve(membraneSubnodes.size() + type0Subnodes.size());

    const auto appendNode = [&](int subnodeId) {
        const auto solverIt = tables.subnodeIdToSolverId.find(subnodeId);
        if (solverIt == tables.subnodeIdToSolverId.end()) {
            return;
        }
        const int solverNodeId = solverIt->second;
        if (solverNodeId <= 0
            || solverNodeId > tables.nodeTable.rows()
            || tables.nodeTable.cols() < 4) {
            return;
        }
        nodes.push_back({solverNodeId,
                         Vector3(tables.nodeTable(solverNodeId - 1, 1),
                                 tables.nodeTable(solverNodeId - 1, 2),
                                 tables.nodeTable(solverNodeId - 1, 3))});
    };

    for (int subnodeId : membraneSubnodes) {
        if (boundarySubnodes.contains(subnodeId)
            || connectedToNonMembrane.contains(subnodeId)
            || fixedSubnodes.contains(subnodeId)) {
            continue;
        }
        appendNode(subnodeId);
    }

    // 仅连接 type0 单元、且不触及任何提供刚度的单元（膜/type1 线单元/梁）的节点：
    // 切线刚度同样亏秩，纳入同伦虚拟支座。固定支座节点照膜节点逻辑跳过。
    // connectedToOther 已含全部膜节点，故该集合与上面的膜内部节点天然不重叠。
    for (int subnodeId : type0Subnodes) {
        if (connectedToOther.contains(subnodeId)
            || fixedSubnodes.contains(subnodeId)) {
            continue;
        }
        appendNode(subnodeId);
    }
    return nodes;
}

double medianInternalDiagonal(const std::vector<InternalMembraneNode>& internalNodes,
                              const SolverTables& tables) {
    std::shared_ptr<SealedGas> gas;
    const auto probe = buildSplitSystem(tables, gas);
    const SparseMatrix jacobian = probe.sparseJacobianFunction
        ? probe.sparseJacobianFunction(probe.initialGuess)
        : probe.jacobianFunction(probe.initialGuess).sparseView();
    Vector diagonal = jacobian.diagonal();
    if (gas) {
        const Matrix u = gas->columns(probe.initialGuess);
        diagonal += u.cwiseAbs2() * gas->signs(probe.initialGuess);
    }
    std::vector<double> values;
    values.reserve(internalNodes.size() * 3);
    for (const InternalMembraneNode& node : internalNodes) {
        const int row = node.solverNodeId - 1;
        if (row < 0 || row >= static_cast<int>(tables.solverNodeToSubnodeId.size())) {
            continue;
        }
        for (int dof = 0; dof < 3; ++dof) {
            const int idx = 3 * row + dof;
            if (idx >= 0 && idx < jacobian.rows() && idx < jacobian.cols()) {
                const double value = std::abs(diagonal[idx]);
                if (std::isfinite(value) && value > 0.0) {
                    values.push_back(value);
                }
            }
        }
    }
    const double median = medianOfPositiveValues(&values);
    return std::isfinite(median) && median > 0.0 ? median : 1.0;
}

void applyNodePositionRegularization(SolverTables* tables,
                                     const std::vector<InternalMembraneNode>& internalNodes,
                                     double stiffness) {
    if (tables == nullptr) {
        return;
    }
    tables->nodePositionRegularizations.clear();
    if (!(stiffness > 0.0) || !std::isfinite(stiffness)) {
        return;
    }
    tables->nodePositionRegularizations.reserve(internalNodes.size());
    for (const InternalMembraneNode& node : internalNodes) {
        gt::analysis::NodePositionRegularizationRecord record;
        record.solverNodeId = node.solverNodeId;
        record.referenceCoord = node.referenceCoord;
        record.stiffness = stiffness;
        tables->nodePositionRegularizations.push_back(record);
    }
}

void appendSolveHistory(gt::analysis::LevenbergMarquardtOutput* output,
                        const gt::analysis::LevenbergMarquardtOutput& stageOutput,
                        int stageIndex,
                        double regularizationStiffness) {
    if (output == nullptr) {
        return;
    }
    output->algorithm = QStringLiteral("lm_membrane");
    output->iterations += stageOutput.iterations;
    output->functionEvaluations += stageOutput.functionEvaluations;
    output->linearSolveCholCount += stageOutput.linearSolveCholCount;
    output->linearSolveLdltCount += stageOutput.linearSolveLdltCount;
    output->linearSolveSvdCount += stageOutput.linearSolveSvdCount;
    output->linearSolveLltCount += stageOutput.linearSolveLltCount;
    output->residualEvalTimeMs += stageOutput.residualEvalTimeMs;
    output->jacobianEvalTimeMs += stageOutput.jacobianEvalTimeMs;
    output->normalEquationTimeMs += stageOutput.normalEquationTimeMs;
    output->linearSolveTimeMs += stageOutput.linearSolveTimeMs;
    output->lambda = stageOutput.lambda;
    output->linearSolveMethod = stageOutput.linearSolveMethod;
    const int offset = output->history.empty() ? 0 : output->history.back().iteration + 1;
    for (gt::analysis::FormFindingIteration iteration : stageOutput.history) {
        iteration.iteration += offset;
        iteration.lmxGradientShift = regularizationStiffness;
        if (iteration.iteration == offset && stageIndex > 0) {
            iteration.accepted = true;
        }
        output->history.push_back(iteration);
    }
}

std::vector<double> normalizedMembraneHomotopyFactors(const gt::analysis::FormFindingOptions& options) {
    if (options.membraneHomotopyFactors.empty()) {
        return {1000.0, 100.0, 10.0, 1.0, 0.1, 0.01, 0.001, 0.0001, 0.00001, 0.0};
    }
    std::vector<double> factors;
    factors.reserve(options.membraneHomotopyFactors.size() + 1);
    for (double factor : options.membraneHomotopyFactors) {
        if (!std::isfinite(factor)) {
            continue;
        }
        factors.push_back(std::max(0.0, factor));
    }
    if (factors.empty()) {
        return {1000.0, 100.0, 10.0, 1.0, 0.1, 0.01, 0.001, 0.0001, 0.00001, 0.0};
    }
    if (factors.back() != 0.0) {
        factors.push_back(0.0);
    }
    return factors;
}

// One (subnode, dof) key per multiplier, valid only when every constraint row is
// a single-node support row with exactly one multiplier (the remeshed homotopy
// path rejects joints). Returns false whenever that layout cannot be proven.
bool supportMultiplierKeys(const SolverTables& tables,
                           int constraintNumber,
                           std::vector<std::pair<int, int>>* keys) {
    keys->clear();
    if (tables.constraintTable.rows() != constraintNumber || tables.constraintTable.cols() < 4) {
        return false;
    }
    for (int row = 0; row < tables.constraintTable.rows(); ++row) {
        const int type = static_cast<int>(std::llround(tables.constraintTable(row, 1)));
        const int solverNodeId = static_cast<int>(std::llround(tables.constraintTable(row, 2)));
        const int dof = static_cast<int>(std::llround(tables.constraintTable(row, 3)));
        if (type != 1 || solverNodeId <= 0
            || solverNodeId > static_cast<int>(tables.solverNodeToSubnodeId.size())) {
            return false;
        }
        keys->push_back({tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverNodeId - 1)], dof});
    }
    return true;
}

gt::analysis::LevenbergMarquardtResult solvePreparedEquilibrium(
    const gt::analysis::CasadiEquilibriumSystem& system, SolverTables& tables,
    const gt::analysis::FormFindingOptions& solveOptions, const Vector& initialGuess,
    bool preserveReactions, const gt::analysis::ContactAugmentation& augment, const SealedGas* gas) {
    const EquationRowScaling equationRowScaling =
        autoEquationRowScaling(tables, system, solveOptions, initialGuess, gas);
    // The row scaling defines the residual whose RMS is compared with the tolerance (force units;
    // moments and support offsets converted to force). The solver iterates on this same residual;
    // it only chooses the units of the unknowns.
    auto solve = [&](const Vector& guess) {
        return gt::analysis::solveStaticEquilibrium(system, system.constraintNumber,
                                                    equationRowScaling.rowScale, guess, solveOptions,
                                                    preserveReactions, gas);
    };
    auto solveResult=solve(initialGuess);
    // At the first take-up many guides can switch simultaneously. Continue
    // the trial cone from zero to its specified width using one AD graph.
    // No trial changes the accepted stock, surface multipliers or slip.
    if(solveOptions.slidingLaw && solveResult.exitFlag<=0 && solveResult.exitFlag!=-2) {
        auto& law=*solveOptions.slidingLaw;
        struct Reset { gt::analysis::SlidingCableLaw& law; ~Reset(){law.trialFrictionFraction(1.);} } reset{law};
        law.trialFrictionFraction(0.);
        auto trial=solve(initialGuess);
        if(trial.exitFlag==-2)solveResult=std::move(trial);
        else if(trial.exitFlag>0){
            double a=0.,h=.25;
            for(int iteration=0;iteration<32 && h>=1./256.;++iteration) {
                const double b=std::min(1.,a+h);
                law.trialFrictionFraction(b);
                auto next=solve(trial.x);
                if(next.exitFlag==-2 || (b==1. && next.exitFlag>0)){
                    solveResult=std::move(next);break;
                }
                if(next.exitFlag<=0){h*=.5;continue;}
                trial=std::move(next);
                a=b;h*=1.5;
            }
        }
    }
    if(augment) {
        gt::analysis::LevenbergMarquardtOutput combined;
        constexpr int maxAugmentations=24;
        for(int pass=0;;++pass) {
            appendSolveHistory(&combined,solveResult.output,pass,0.);
            if(solveResult.exitFlag<=0 || !augment(solveResult.x,tables)) break;
            if(pass>=maxAugmentations)
                throw std::runtime_error("增广拉格朗日接触未达到间隙容差，请检查支座是否强制两面穿透，或增大接触刚度。");
            solveResult=solve(solveResult.x);
        }
        combined.algorithm=solveResult.output.algorithm;
        combined.convergedAtPrecisionLimit=solveResult.output.convergedAtPrecisionLimit;
        combined.precisionLimitResidualRatio=solveResult.output.precisionLimitResidualRatio;
        solveResult.output=std::move(combined);
    }
    return solveResult;
}

struct SingleSolveResult {
    FormFindingResult result;
    gt::analysis::CasadiEquilibriumSystem system;
};

SingleSolveResult runSingleFormFindingSolve(const gt::model::GuiModel& guiModel,
                                            SolverTables tables,
                                            const gt::analysis::FormFindingOptions& options,
                                            const Vector& forcedInitialGuess,
                                            const QString& forcedInitialGuessSource,
                                            const FormFindingResult* previousMeshResult = nullptr,
                                            SealedGasDriveCache* cache = nullptr) {
    SingleSolveResult single;
    single.result.tables = std::move(tables);
    auto stageStart = std::chrono::steady_clock::now();
    // Attach the contact operator exactly once, retaining its multiplier
    // update alongside the residual/tangent so AL iterations reuse the AD graph.
    auto surfaces=std::exchange(single.result.tables.surfaceContacts,QJsonArray{});
    std::shared_ptr<SealedGas> gas;
    const QString algorithm = gt::analysis::normalizedFormFindingAlgorithm(options.solverAlgorithm);
    const bool canSplit = algorithm == "improved_lm" || algorithm == "damped_newton";
    if (cache && (options.slidingLaw || !surfaces.isEmpty() || !canSplit)) cache = nullptr;
    if (cache && cache->gas && cache->gas->update(single.result.tables)) {
        gas = cache->gas;
        single.system = cache->system;
    } else if (options.slidingLaw) {
        auto elastic=single.result.tables;
        options.slidingLaw->strip(elastic);
        if (canSplit) gas = SealedGas::prepare(elastic);
        if (gas) SealedGas::strip(elastic);
        single.system = gt::analysis::CasadiEquilibriumSystemBuilder::build(elastic);
        options.slidingLaw->attach(single.system,single.result.tables);
        if (gas) gas->attach(single.system);
    } else if (canSplit) {
        single.system = buildSplitSystem(single.result.tables, gas);
        if (cache) {
            cache->gas = gas;
            if (gas) cache->system = single.system;
        }
    } else single.system = gt::analysis::CasadiEquilibriumSystemBuilder::build(single.result.tables);
    single.result.tables.surfaceContacts=std::move(surfaces);
    const auto augment=gt::analysis::addDrivenContact(single.system,single.result.tables);
    emitStage(options, QStringLiteral("build_casadi_system"), stageStart);

    gt::analysis::FormFindingOptions solveOptions =
        gt::analysis::FormFindingService::withAdaptiveResidualTolerance(options, single.result.tables);
    solveOptions.dofCountHint = single.system.dofNumber;
    Vector initialGuess = single.system.initialGuess;
    single.result.initialGuessSource = QStringLiteral("geometry_default");
    bool cachedFormFindingReactions = false;

    if (forcedInitialGuess.size() == single.system.unknownNumber) {
        initialGuess = forcedInitialGuess;
        single.result.initialGuessSource = forcedInitialGuessSource;
    } else if (solveOptions.initialGuess.size() == single.system.unknownNumber) {
        initialGuess = solveOptions.initialGuess;
        single.result.initialGuessSource = QStringLiteral("options_initial_guess");
    } else {
        const Vector storedGuess = coerceStoredGuess(guiModel.solutionGuess(),
                                                     single.system.dofNumber,
                                                     single.system.constraintNumber,
                                                     single.system.unknownNumber);
        if (storedGuess.size() == single.system.unknownNumber) {
            cachedFormFindingReactions = guiModel.solutionGuess().source == QStringLiteral("formfinding");
            const Vector qReference = single.system.initialGuess.head(single.system.dofNumber);
            const Vector qStored = storedGuess.head(single.system.dofNumber);
            Vector geometryDifference = qStored - qReference;
            // Single beam-node rotations live only in the solved state; coordinates
            // cannot reconstruct them and the geometry default sets them to zero.
            // Test geometry compatibility without discarding these physical DOFs.
            for (const auto& body : single.result.tables.bodyRecords) {
                if (body.solverType == 6 && body.baseIndex >= 0
                    && body.baseIndex + 6 <= single.system.dofNumber) {
                    geometryDifference.segment(body.baseIndex + 3, 3).setZero();
                }
            }
            const double qScale = std::max(1.0, qReference.norm());
            const double relativeMismatch = geometryDifference.norm() / qScale;
            if (relativeMismatch <= 1.0e-6) {
                initialGuess = storedGuess;
                single.result.initialGuessSource = QStringLiteral("stored_solution_guess");
            } else if (single.system.constraintNumber > 0) {
                initialGuess = single.system.initialGuess;
                initialGuess.tail(single.system.constraintNumber) = storedGuess.tail(single.system.constraintNumber);
                single.result.initialGuessSource = QStringLiteral("geometry_q_plus_stored_lambda");
            }
        }
    }

    if (previousMeshResult != nullptr) {
        // Geometry supplies translations and rigid-body orientation after remeshing.
        // Single beam-node rotations exist only in the solver state, so transfer by node ID.
        initialGuess = single.system.initialGuess;
        for (const auto& body : single.result.tables.bodyRecords) {
            if (body.solverType != 6 || body.baseIndex < 0) {
                continue;
            }
            for (const auto& oldBody : previousMeshResult->tables.bodyRecords) {
                if (oldBody.nodeId == body.nodeId && oldBody.solverType == 6
                    && oldBody.baseIndex >= 0
                    && oldBody.baseIndex + 6 <= previousMeshResult->solution.size()) {
                    initialGuess.segment(body.baseIndex + 3, 3) =
                        previousMeshResult->solution.segment(oldBody.baseIndex + 3, 3);
                    break;
                }
            }
        }
        // Multipliers follow their support (subnode, dof), never their row
        // position: remeshing renumbers solver nodes and may reorder rows.
        const int oldConstraintCount = static_cast<int>(previousMeshResult->solution.size())
                                       - previousMeshResult->dofNumber;
        std::vector<std::pair<int, int>> oldKeys;
        std::vector<std::pair<int, int>> newKeys;
        if (oldConstraintCount > 0 && single.system.constraintNumber > 0
            && supportMultiplierKeys(previousMeshResult->tables, oldConstraintCount, &oldKeys)
            && supportMultiplierKeys(single.result.tables, single.system.constraintNumber, &newKeys)) {
            std::map<std::pair<int, int>, int> oldIndex;
            for (int i = 0; i < static_cast<int>(oldKeys.size()); ++i) {
                oldIndex.emplace(oldKeys[static_cast<std::size_t>(i)], i);
            }
            const int oldBase = previousMeshResult->dofNumber;
            const int newBase = single.system.dofNumber;
            for (int i = 0; i < static_cast<int>(newKeys.size()); ++i) {
                const auto found = oldIndex.find(newKeys[static_cast<std::size_t>(i)]);
                if (found != oldIndex.end()) {
                    initialGuess(newBase + i) = previousMeshResult->solution(oldBase + found->second);
                }
            }
        }
        single.result.initialGuessSource = QStringLiteral("lm_membrane_remeshed_previous_stage");
        cachedFormFindingReactions = false;
    }

    stageStart = std::chrono::steady_clock::now();
    auto solveResult = solvePreparedEquilibrium(single.system, single.result.tables, solveOptions,
                                                initialGuess, !cachedFormFindingReactions, augment, gas.get());
    emitStage(options, QStringLiteral("solve"), stageStart);

    single.result.solution = solveResult.x;
    single.result.exitFlag = solveResult.exitFlag;
    single.result.output = solveResult.output;
    single.result.dofNumber = single.system.dofNumber;
    single.result.constraintNumber = single.system.constraintNumber;
    single.result.unknownNumber = single.system.unknownNumber;
    single.result.derivativeBackend = single.system.derivativeBackend;
    single.result.residual =
        single.result.solution.size() == single.system.unknownNumber
            ? single.system.residualFunction(single.result.solution)
            : Vector::Zero(0);
    // solveResult.residual 是行缩放后的残差（迭代/判收敛/监控所用），result.residual 是未缩放的。
    if (solveResult.residual.size() > 0) {
        single.result.convergenceResidualNorm = gt::analysis::residualRmsNorm(solveResult.residual);
    }

    if (!single.system.coordinateFunction) {
        throw std::runtime_error("FormFindingService requires a coordinate function.");
    }

    const Matrix activeCoords = single.system.coordinateFunction(single.result.solution.head(single.system.dofNumber));
    single.result.solvedNodeTable = single.result.tables.nodeTable;
    if (activeCoords.rows() == single.result.solvedNodeTable.rows() && activeCoords.cols() == 3) {
        single.result.solvedNodeTable.block(0, 1, activeCoords.rows(), 3) = activeCoords;
    }

    single.result.solvedSubnodeCoords =
        reconstructSolvedSubnodeCoords(single.result.tables,
                                       single.result.solution.head(single.system.dofNumber),
                                       activeCoords);
    single.result.elementForces = computeElementForces(single.result.tables, single.result.solvedSubnodeCoords);
    single.result.beamElementForces =
        computeBeamElementForces(single.result.tables, single.result.solvedSubnodeCoords);
    single.result.beamEndMoments = computeBeamEndMoments(single.result);
    return single;
}

struct SolvedMembraneCheck {
    QString invalidGeometry;
    QString invalidBaseline;
    QString poorQuality;

    bool needsRepair() const { return !invalidBaseline.isEmpty() || !poorQuality.isEmpty(); }
};

SolvedMembraneCheck checkSolvedMembranes(const gt::model::GuiModel& model,
                                         const FormFindingResult& result) {
    SolvedMembraneCheck check;
    for (const auto& element : model.elements()) {
        if (!gt::model::isMembraneElement(element) || element.analysisType != 0) {
            continue;
        }
        if (element.subnodeIds.size() != 3) {
            check.invalidGeometry = QStringLiteral("膜单元 %1 的节点数量无效").arg(element.id);
            return check;
        }
        std::array<Vector3, 3> p;
        for (int i = 0; i < 3; ++i) {
            const auto it = result.solvedSubnodeCoords.find(element.subnodeIds[i]);
            if (it == result.solvedSubnodeCoords.end() || !it->second.allFinite()) {
                check.invalidGeometry = QStringLiteral("膜单元 %1 缺少有效坐标").arg(element.id);
                return check;
            }
            p[i] = it->second;
        }
        const Vector3 a = p[1] - p[0];
        const Vector3 b = p[2] - p[0];
        const double twiceArea = a.cross(b).norm();
        const double a2 = a.squaredNorm(), b2 = b.squaredNorm();
        const double c2 = (p[2] - p[1]).squaredNorm();
        const double edgeSum = a2 + b2 + c2;
        const double quality = edgeSum > 0.0 ? 2.0 * std::sqrt(3.0) * twiceArea / edgeSum : 0.0;
        // During continuation, reject numerical collapse, not a merely thin mesh.
        // The relative area floor is independent of the model's length units.
        if (!std::isfinite(twiceArea) || !std::isfinite(edgeSum) || edgeSum <= 0.0
            || std::min({a2, b2, c2}) <= edgeSum * 1.0e-24
            || twiceArea <= edgeSum * 1.0e-12) {
            check.invalidGeometry = QStringLiteral("膜单元 %1 退化：面积 %2，质量 %3")
                .arg(element.id).arg(twiceArea * 0.5, 0, 'g', 6).arg(quality, 0, 'g', 4);
            return check;
        }
        // GuiModel uses this metric floor when constructing the design baseline.
        // It is an output requirement, not a reason to reject an intermediate stage.
        const double ab = a.dot(b);
        const double metricDeterminant = a2 * b2 - ab * ab;
        if (check.invalidBaseline.isEmpty()
            && (a2 <= 1.0e-8 || b2 <= 1.0e-8 || !std::isfinite(metricDeterminant)
                || metricDeterminant <= 1.0e-8)) {
            check.invalidBaseline = QStringLiteral("膜单元 %1 的面积不足以生成设计基准（面积 %2）")
                .arg(element.id).arg(twiceArea * 0.5, 0, 'g', 6);
        }
        if (quality < 0.01 && check.poorQuality.isEmpty()) {
            check.poorQuality = QStringLiteral("膜单元 %1 偏瘦：质量 %2")
                .arg(element.id).arg(quality, 0, 'g', 4);
        }
    }
    return check;
}

FormFindingResult runRemeshedMembraneHomotopy(const gt::model::GuiModel& initialModel,
                                             const gt::analysis::FormFindingOptions& options) {
    gt::model::GuiModel acceptedModel = initialModel;
    acceptedModel.clearSolutionGuess();
    gt::model::MembraneRemeshingOptions meshOptions;
    const bool selfWeightActive = options.considerSelfWeight
        || (options.considerLoads && std::any_of(initialModel.loadGroups().begin(), initialModel.loadGroups().end(),
            [&](const auto& group) {
                return (group.autoGenerated || group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0)
                    && std::find(options.activeLoadGroupIds.begin(), options.activeLoadGroupIds.end(), group.id)
                        != options.activeLoadGroupIds.end();
            }));
    // Rebuilding a folded initial surface changes its area. Do not alter the
    // area-derived dead load in a solve that actually includes self-weight.
    meshOptions.allowFreeInteriorRecovery = !selfWeightActive;
    std::vector<double> initialEdgeLengths;
    for (const auto& element : initialModel.elements()) {
        if (!gt::model::isMembraneElement(element) || element.analysisType != 0 || element.subnodeIds.size() != 3) {
            continue;
        }
        for (int i = 0; i < 3; ++i) {
            const auto* a = initialModel.findSubnode(element.subnodeIds[i]);
            const auto* b = initialModel.findSubnode(element.subnodeIds[(i + 1) % 3]);
            if (a != nullptr && b != nullptr) {
                const double length = (a->preciseLocalCoord - b->preciseLocalCoord).norm();
                if (std::isfinite(length) && length > 0.0) {
                    initialEdgeLengths.push_back(length);
                }
            }
        }
    }
    // Remesh only regions that became poor (about a 14-degree minimum angle) or
    // folded; untouched regions keep the user's mesh and local grading. The
    // reference spacing only clamps regions without a per-element spacing.
    constexpr double kStageRemeshQualityTrigger = 0.2;
    meshOptions.targetSpacing = 0.0;
    meshOptions.referenceSpacing = medianOfPositiveValues(&initialEdgeLengths);
    meshOptions.qualityTrigger = kStageRemeshQualityTrigger;
    // Desired spacing per membrane from the user's initial mesh, inherited by
    // remeshed elements from their source; keeps grading and prevents drift.
    std::unordered_map<int, double> acceptedSpacing;
    for (const auto& element : initialModel.elements()) {
        if (!gt::model::isMembraneElement(element) || element.analysisType != 0 || element.subnodeIds.size() != 3) {
            continue;
        }
        double sum = 0.0;
        bool valid = true;
        for (int i = 0; i < 3; ++i) {
            const auto* a = initialModel.findSubnode(element.subnodeIds[i]);
            const auto* b = initialModel.findSubnode(element.subnodeIds[(i + 1) % 3]);
            valid = valid && a != nullptr && b != nullptr;
            if (valid) {
                sum += (a->preciseLocalCoord - b->preciseLocalCoord).norm();
            }
        }
        if (valid && std::isfinite(sum) && sum > 0.0) {
            acceptedSpacing.emplace(element.id, sum / 3.0);
        }
    }
    std::unordered_map<int, double> acceptedQualityBaseline;
    QStringList remeshNotes;
    std::unordered_map<int, Vector3> acceptedReferences;
    for (const auto& node : initialModel.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            acceptedReferences.emplace(subnode.id, subnode.preciseLocalCoord);
        }
    }
    FormFindingResult initialState;
    if (options.initialGuess.size() > 0 || !initialModel.solutionGuess().values.empty()) {
        initialState.tables = gt::analysis::FormFindingModelBuilder::build(initialModel, options);
        std::shared_ptr<SealedGas> gas;
        const auto system = buildSplitSystem(initialState.tables, gas);
        initialState.dofNumber = system.dofNumber;
        initialState.solution = options.initialGuess.size() == system.unknownNumber
            ? options.initialGuess
            : coerceStoredGuess(initialModel.solutionGuess(), system.dofNumber,
                                system.constraintNumber, system.unknownNumber);
    }
    auto pendingFactors = normalizedMembraneHomotopyFactors(options);
    FormFindingResult acceptedResult;
    FormFindingResult finalResult;
    gt::analysis::LevenbergMarquardtOutput history;
    double baseStiffness = 0.0;
    int acceptedStages = 0;
    int meshPasses = 0;
    int insertions = 0;
    bool topologyChanged = false;
    bool finalRepairPending = false;
    int finalRepairAttempts = 0;
    constexpr int kMaxFinalRepairAttempts = 3;
    SolvedMembraneCheck acceptedCheck;

    for (std::size_t stage = 0; stage < pendingFactors.size();) {
        const auto started = std::chrono::steady_clock::now();
        emitStage(options, QStringLiteral("膜网格重划分：同伦阶段 %1").arg(acceptedStages + 1), started);
        gt::model::MembraneRemeshingOptions stageMeshOptions = meshOptions;
        stageMeshOptions.elementSpacing = acceptedSpacing;
        stageMeshOptions.elementQualityBaseline = acceptedQualityBaseline;
        if (finalRepairPending) {
            // A final repair is a last resort: rebuild every eligible region.
            stageMeshOptions.qualityTrigger = 0.0;
            ++finalRepairAttempts;
        }
        auto remesh = gt::model::MembraneRemeshingService::remesh(acceptedModel, stageMeshOptions);
        auto stageSpacing = acceptedSpacing;
        auto stageQualityBaseline = acceptedQualityBaseline;
        for (int id : remesh.replacedElementIds) {
            stageSpacing.erase(id);
            stageQualityBaseline.erase(id);
        }
        for (const auto& [id, source] : remesh.newElementSourceId) {
            const auto spacing = acceptedSpacing.find(source);
            if (spacing != acceptedSpacing.end()) {
                stageSpacing[id] = spacing->second;
            }
            const auto quality = remesh.createdElementRegionQuality.find(id);
            if (quality != remesh.createdElementRegionQuality.end()) {
                stageQualityBaseline[id] = quality->second;
            }
        }
        for (const QString& note : remesh.diagnostics) {
            if (!note.startsWith(QStringLiteral("已重划")) && !remeshNotes.contains(note)) {
                remeshNotes.append(note);
            }
        }
        const bool repairUnavailable = finalRepairPending && !remesh.changed;
        gt::model::GuiModel stageModel = std::move(remesh.model);
        auto references = acceptedReferences;
        for (const auto& [id, interpolation] : remesh.newNodeInterpolation) {
            Vector3 reference = Vector3::Zero();
            bool complete = true;
            for (int i = 0; i < 3; ++i) {
                const auto it = acceptedReferences.find(interpolation.sourceSubnodeIds[i]);
                if (it == acceptedReferences.end()) {
                    complete = false;
                    break;
                }
                reference += interpolation.weights[i] * it->second;
            }
            const auto* node = stageModel.findSubnode(id);
            if (complete) {
                references[id] = reference;
            } else if (node != nullptr) {
                references[id] = node->preciseLocalCoord;
            }
        }
        for (int id : remesh.removedSubnodeIds) {
            references.erase(id);
        }
        // A recovered chart is a new free-node initial surface. Retaining the
        // old virtual-support targets would immediately pull it back into the
        // same fold; boundary/structural nodes are never in this list.
        for (int id : remesh.recoveredSubnodeIds) {
            if (const auto* node = stageModel.findSubnode(id)) {
                references[id] = node->preciseLocalCoord;
            }
        }
        if (remesh.changed) {
            ++meshPasses;
        }
        emitStage(options,
                  QStringLiteral("膜网格：已重划 %1 个区域%2")
                      .arg(remesh.remeshedRegionCount)
                      .arg(remesh.diagnostics.isEmpty() ? QString() : QStringLiteral("；") + remesh.diagnostics.join(QStringLiteral("；"))),
                  started);
        gt::analysis::FormFindingOptions stageOptions = options;
        stageOptions.solverAlgorithm = QStringLiteral("improved_lm");
        stageOptions.initialGuess = Vector::Zero(0);
        SolverTables tables = gt::analysis::FormFindingModelBuilder::build(stageModel, stageOptions);
        auto internalNodes = collectInternalMembraneNodes(stageModel, tables);
        if (baseStiffness == 0.0) {
            baseStiffness = std::max(1.0e-12, medianInternalDiagonal(internalNodes, tables));
        }
        for (auto& node : internalNodes) {
            const int subnodeId = tables.solverNodeToSubnodeId.at(node.solverNodeId - 1);
            const auto it = references.find(subnodeId);
            if (it != references.end()) {
                node.referenceCoord = it->second;
            }
        }
        const double factor = pendingFactors[stage];
        const double stiffness = factor * baseStiffness;
        applyNodePositionRegularization(&tables, internalNodes, stiffness);
        stageOptions.iterationCallback = [callback = options.iterationCallback, stiffness](auto iteration) {
            iteration.lmxGradientShift = stiffness;
            return callback ? callback(iteration) : false;
        };
        auto single = runSingleFormFindingSolve(stageModel, std::move(tables), stageOptions,
                                                Vector::Zero(0), QString(),
                                                acceptedStages > 0 ? &acceptedResult
                                                    : initialState.solution.size() > 0 ? &initialState : nullptr);
        const auto check = single.result.exitFlag > 0
            ? checkSolvedMembranes(stageModel, single.result) : SolvedMembraneCheck{};
        if (single.result.exitFlag > 0 && !check.invalidGeometry.isEmpty()) {
            single.result.exitFlag = -3;
            emitStage(options, QStringLiteral("同伦阶段回退：%1").arg(check.invalidGeometry), started);
        }
        const bool finalStage = stage + 1 == pendingFactors.size();
        const bool requestFinalRepair = single.result.exitFlag > 0 && finalStage && check.needsRepair()
            && !repairUnavailable && finalRepairAttempts < kMaxFinalRepairAttempts;
        if (single.result.exitFlag > 0 && finalStage && !requestFinalRepair
            && !check.invalidBaseline.isEmpty()) {
            single.result.exitFlag = -3;
            emitStage(options, QStringLiteral("同伦终态无效：%1").arg(check.invalidBaseline), started);
        } else if (single.result.exitFlag > 0 && !check.poorQuality.isEmpty()) {
            emitStage(options, QStringLiteral("膜网格：%1；%2").arg(check.poorQuality,
                finalStage && !requestFinalRepair ? QStringLiteral("保留已平衡的有效网格")
                                                 : QStringLiteral("交由下一阶段重划")), started);
        }
        appendSolveHistory(&history, single.result.output, acceptedStages, stiffness);
        if (single.result.exitFlag <= 0 && single.result.exitFlag != -2 && acceptedStages > 0) {
            const double previous = pendingFactors[stage - 1];
            const double midpoint = 0.5 * (previous + factor);
            const double scale = std::max({1.0, std::abs(previous), std::abs(factor)});
            if (insertions < 128 && std::abs(midpoint - previous) > scale * 1.0e-12
                && std::abs(midpoint - factor) > scale * 1.0e-12) {
                pendingFactors.insert(pendingFactors.begin() + static_cast<std::ptrdiff_t>(stage), midpoint);
                ++insertions;
                emitStage(options, QStringLiteral("同伦阶段回退：减小步长后重试（%1）").arg(insertions), started);
                continue;
            }
        }
        if (single.result.exitFlag <= 0 && single.result.exitFlag != -2
            && finalRepairPending && acceptedStages > 0) {
            // The repaired topology did not re-equilibrate. The accepted mesh
            // before the repair is already a zero-factor equilibrium; keep it
            // unless it cannot form a design baseline.
            finalResult = acceptedResult;
            if (!acceptedCheck.invalidBaseline.isEmpty()) {
                finalResult.exitFlag = -3;
                emitStage(options, QStringLiteral("同伦终态无效：%1").arg(acceptedCheck.invalidBaseline), started);
            } else {
                const QString note = QStringLiteral("终态网格修复未收敛，保留修复前已平衡的网格%1")
                    .arg(acceptedCheck.poorQuality.isEmpty() ? QString() : QStringLiteral("（") + acceptedCheck.poorQuality + QStringLiteral("）"));
                remeshNotes.append(note);
                emitStage(options, QStringLiteral("同伦终态：%1").arg(note), started);
            }
            break;
        }
        if (single.result.exitFlag <= 0) {
            // Never expose a collapsed trial mesh as a successful result.
            finalResult = acceptedStages > 0 ? acceptedResult : single.result;
            finalResult.exitFlag = single.result.exitFlag;
            if (acceptedStages == 0 && remesh.changed) {
                finalResult.remeshedModel = std::make_shared<const gt::model::GuiModel>(stageModel);
            }
            break;
        }
        stageModel.applySolvedSubnodeCoords(single.result.solvedSubnodeCoords, false);
        stageModel.clearSolutionGuess();
        topologyChanged = topologyChanged || remesh.changed;
        acceptedModel = std::move(stageModel);
        acceptedReferences = std::move(references);
        acceptedSpacing = std::move(stageSpacing);
        acceptedQualityBaseline = std::move(stageQualityBaseline);
        acceptedResult = std::move(single.result);
        acceptedCheck = check;
        if (topologyChanged) {
            acceptedResult.remeshedModel = std::make_shared<const gt::model::GuiModel>(acceptedModel);
        }
        finalResult = acceptedResult;
        ++acceptedStages;
        ++stage;
        finalRepairPending = requestFinalRepair;
        if (requestFinalRepair) {
            // Remeshing changes discretized forces. Always solve again on the
            // repaired topology with zero regularization before reporting success.
            pendingFactors.push_back(0.0);
        }
    }
    finalResult.output = std::move(history);
    finalResult.output.algorithm = QStringLiteral("lm_membrane");
    finalResult.membraneRemeshingPasses = meshPasses;
    finalResult.membraneRemeshingNotes = remeshNotes;
    return finalResult;
}

} // namespace

namespace gt::analysis {

double FormFindingService::adaptiveResidualToleranceForTables(const SolverTables& tables) {
    const double loadScale = loadForceRms(tables);
    const double memberScale = lineElementForceRms(tables);
    const double forceReference = std::max(loadScale, memberScale);
    if (!std::isfinite(forceReference) || forceReference <= 0.0) {
        return kAdaptiveResidualMinimum;
    }
    return std::max(kAdaptiveResidualMinimum,
                    kAdaptiveResidualRelativeFactor * forceReference);
}

FormFindingOptions FormFindingService::withAdaptiveResidualTolerance(const FormFindingOptions& options,
                                                                     const SolverTables& tables) {
    FormFindingOptions adjusted = options;
    if (adjusted.autoResidualTolerance || !std::isfinite(adjusted.residualTolerance) || adjusted.residualTolerance <= 0.0) {
        adjusted.residualTolerance = adaptiveResidualToleranceForTables(tables);
    }
    return adjusted;
}

LevenbergMarquardtResult detail::solveDriveStep(CasadiEquilibriumSystem& system, SolverTables& tables,
                                                const FormFindingOptions& options, const math::Vector& guess,
                                                const SealedGas* gas) {
    const auto augment = addDrivenContact(system, tables);
    auto configured = FormFindingService::withAdaptiveResidualTolerance(options, tables);
    configured.dofCountHint = system.dofNumber;
    auto result = solvePreparedEquilibrium(system, tables, configured, guess, true, augment, gas);
    // Redundant joint constraints can still fail the geometry check when the
    // scaled force RMS has just reached tolerance. Continue at the same load
    // with a tighter tolerance. Never accept on residual alone or commit slip
    // before the original compatibility checks have also passed.
    if (result.exitFlag == 0 && system.constraintNumber > 0 && result.x.allFinite()
        && result.residual.size() == system.unknownNumber
        && residualRmsNorm(result.residual) <= configured.residualTolerance
        && result.output.iterations < configured.maxIterations) {
        const int used = result.output.iterations;
        configured.maxIterations -= used;
        configured.residualTolerance *= .01;
        configured.autoResidualTolerance = false;
        result = solvePreparedEquilibrium(system, tables, configured, result.x, true, augment, gas);
        result.output.iterations += used;
    }
    return result;
}

FormFindingResult solveInflationStep(const model::GuiModel& guiModel,
                                     const FormFindingOptions& options, SealedGasDriveCache& cache) {
    const auto algorithm = normalizedFormFindingAlgorithm(options.solverAlgorithm);
    if (algorithm != "improved_lm" && algorithm != "damped_newton")
        return FormFindingService::run(guiModel, options);
    const auto start = std::chrono::steady_clock::now();
    auto tables = FormFindingModelBuilder::build(guiModel, options);
    emitStage(options, QStringLiteral("build_tables"), start);
    return runSingleFormFindingSolve(guiModel, std::move(tables), options, {}, {}, nullptr, &cache).result;
}

FormFindingResult FormFindingService::run(const gt::model::GuiModel& guiModel,
                                         const FormFindingOptions& options) {
    if (normalizedFormFindingAlgorithm(options.solverAlgorithm) == QStringLiteral("lm_membrane")
        && options.remeshMembranesBetweenHomotopyStages
        && std::any_of(guiModel.elements().begin(), guiModel.elements().end(), [](const auto& element) {
            return gt::model::isMembraneElement(element) && element.analysisType == 0;
        })) {
        const bool hasRigidBodies = std::any_of(guiModel.generalizedNodes().begin(), guiModel.generalizedNodes().end(),
            [](const auto& node) { return node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) != 0; });
        const bool hasJoints = std::any_of(guiModel.constraints().begin(), guiModel.constraints().end(),
            [](const auto& constraint) { return constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0; });
        if (!hasRigidBodies && !hasJoints && options.transientInflationLoads.empty()
            && options.transientJointDriveConstraints.empty() && options.additionalReferencedSubnodeIds.empty()) {
            return runRemeshedMembraneHomotopy(guiModel, options);
        }
        if (options.stageCallback) {
            options.stageCallback(QStringLiteral("膜网格：当前刚体、运动副或临时气压荷载需保留原拓扑，使用原同伦求解"), 0.0);
        }
    }
    auto stageStart = std::chrono::steady_clock::now();
    SolverTables baseTables = FormFindingModelBuilder::build(guiModel, options);
    emitStage(options, QStringLiteral("build_tables"), stageStart);

    if (normalizedFormFindingAlgorithm(options.solverAlgorithm) != QStringLiteral("lm_membrane")) {
        return runSingleFormFindingSolve(guiModel,
                                         std::move(baseTables),
                                         options,
                                         Vector::Zero(0),
                                         QString()).result;
    }

    // 不再以"有无膜"作为闸门：type0 单元的同伦虚拟支座在无膜模型里同样适用。
    // 若既无内部膜节点也无"仅连 type0"节点，internalNodes 为空，下面退回 improved_lm。
    const std::vector<InternalMembraneNode> internalNodes =
        collectInternalMembraneNodes(guiModel, baseTables);
    if (internalNodes.empty()) {
        FormFindingOptions fallbackOptions = options;
        fallbackOptions.solverAlgorithm = QStringLiteral("improved_lm");
        return runSingleFormFindingSolve(guiModel,
                                         std::move(baseTables),
                                         fallbackOptions,
                                         Vector::Zero(0),
                                         QString()).result;
    }

    const double baseStiffness =
        std::max(1.0e-12, medianInternalDiagonal(internalNodes, baseTables));

    const std::vector<double> factors = normalizedMembraneHomotopyFactors(options);
    Vector acceptedInitialGuess = options.initialGuess;
    FormFindingResult finalResult;
    gt::analysis::LevenbergMarquardtOutput combinedOutput;
    QString acceptedInitialGuessSource = QStringLiteral("geometry_default");
    std::vector<double> pendingFactors = factors;
    constexpr int kMaxAdaptiveHomotopyInsertions = 128;
    int adaptiveHomotopyInsertions = 0;
    int acceptedStageCount = 0;

    for (std::size_t stage = 0; stage < pendingFactors.size();) {
        SolverTables stageTables = baseTables;
        const double factor = pendingFactors[stage];
        const double regularizationStiffness = factor * baseStiffness;
        applyNodePositionRegularization(&stageTables, internalNodes, regularizationStiffness);

        gt::analysis::FormFindingOptions stageOptions = options;
        stageOptions.solverAlgorithm = QStringLiteral("improved_lm");
        stageOptions.initialGuess = acceptedInitialGuess;
        const auto originalIterationCallback = stageOptions.iterationCallback;
        stageOptions.iterationCallback =
            [originalIterationCallback,
             regularizationStiffness](gt::analysis::FormFindingIteration iteration) {
                iteration.lmxGradientShift = regularizationStiffness;
                return originalIterationCallback ? originalIterationCallback(iteration) : false;
            };
        const SingleSolveResult stageSolve =
            runSingleFormFindingSolve(guiModel,
                                      std::move(stageTables),
                                      stageOptions,
                                      acceptedInitialGuess,
                                      acceptedInitialGuessSource);

        if (stageSolve.result.exitFlag <= 0 && stageSolve.result.exitFlag != -2 && acceptedStageCount > 0) {
            const double previousFactor = pendingFactors[stage - 1];
            const double midpointFactor = 0.5 * (previousFactor + factor);
            const double intervalScale = std::max({1.0, std::abs(previousFactor), std::abs(factor)});
            const bool midpointIsDistinct =
                std::isfinite(midpointFactor)
                && std::abs(midpointFactor - previousFactor) > intervalScale * 1.0e-12
                && std::abs(midpointFactor - factor) > intervalScale * 1.0e-12;
            if (midpointIsDistinct && adaptiveHomotopyInsertions < kMaxAdaptiveHomotopyInsertions) {
                pendingFactors.insert(pendingFactors.begin() + static_cast<std::ptrdiff_t>(stage), midpointFactor);
                ++adaptiveHomotopyInsertions;
                continue;
            }
        }

        appendSolveHistory(&combinedOutput,
                           stageSolve.result.output,
                           acceptedStageCount,
                           regularizationStiffness);
        finalResult = stageSolve.result;
        finalResult.output = combinedOutput;
        finalResult.output.algorithm = QStringLiteral("lm_membrane");
        finalResult.initialGuessSource =
            acceptedStageCount == 0 ? stageSolve.result.initialGuessSource : QStringLiteral("lm_membrane_continuation");
        finalResult.exitFlag = stageSolve.result.exitFlag;

        if (finalResult.exitFlag <= 0) {
            break;
        }

        if (finalResult.solution.size() == stageSolve.system.unknownNumber) {
            acceptedInitialGuess = finalResult.solution;
            acceptedInitialGuessSource = QStringLiteral("lm_membrane_previous_stage");
        }
        ++acceptedStageCount;
        ++stage;
    }

    return finalResult;
}

} // namespace gt::analysis
