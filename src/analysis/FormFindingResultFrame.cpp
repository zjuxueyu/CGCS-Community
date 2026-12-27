#include "model/AxialSpring.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/FrameReactions.h"
#include "analysis/BeamBending.h"

#include "analysis/FormFindingModelBuilder.h"
#include "analysis/MembraneMaterial.h"
#include "analysis/PulleyCableTables.h"
#include "analysis/DrivenContact.h"
#include "model/FormFindingResultApplier.h"
#include "model/ModelContact.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_map>
#include <vector>

namespace gt::analysis {

namespace {

SolverTables makeRuntimeSolverTablesFrame(const SolverTables& tables) {
    SolverTables frame;
    frame.modelElementIds = tables.modelElementIds;
    frame.lineElementIds = tables.lineElementIds;
    if (!tables.pulleys.isEmpty() || !tables.axialSprings.isEmpty()) {
        frame.axialSprings=tables.axialSprings;
        frame.pulleys = tables.pulleys;
        frame.elementTable = tables.elementTable;
    }
    frame.membraneElementIds = tables.membraneElementIds;
    frame.loadTable = tables.loadTable;
    frame.momentLoadTable = tables.momentLoadTable;
    // 膜应力云图需要材料参数与节点映射，逐帧后处理保留这些小表。
    frame.membraneTable = tables.membraneTable;
    frame.membraneAreaSmoothing = tables.membraneAreaSmoothing;
    frame.solverNodeToSubnodeId = tables.solverNodeToSubnodeId;
    frame.subnodeIdToSolverId = tables.subnodeIdToSolverId;
    // 后处理只用梁单元 id 映射内力。
    frame.beamElementRecords = tables.beamElementRecords;
    return frame;
}

LevenbergMarquardtOutput makeRuntimeOutputFrame(const LevenbergMarquardtOutput& output) {
    LevenbergMarquardtOutput frame = output;
    frame.history.clear();
    return frame;
}

gt::math::Matrix3 beamReferenceFrame(const BeamElementRecord& beamElement) {
    const gt::math::Vector3 axis = beamElement.referenceEnd - beamElement.referenceStart;
    gt::math::Vector3 ex(1.0, 0.0, 0.0);
    if (axis.squaredNorm() > 1.0e-12) {
        ex = axis.normalized();
    }
    gt::math::Vector3 ey = beamElement.referenceAxisY;
    if (ey.squaredNorm() <= 1.0e-12) {
        ey = std::abs(ex.dot(gt::math::Vector3(0.0, 0.0, 1.0))) > 0.98
                 ? gt::math::Vector3(0.0, 1.0, 0.0)
                 : gt::math::Vector3(0.0, 0.0, 1.0);
    }
    ey = ey - ex * ex.dot(ey);
    if (ey.squaredNorm() <= 1.0e-12) {
        ey = gt::math::Vector3(0.0, 1.0, 0.0) - ex * ex.dot(gt::math::Vector3(0.0, 1.0, 0.0));
    }
    ey.normalize();
    gt::math::Vector3 ez = ex.cross(ey);
    if (ez.squaredNorm() <= 1.0e-12) {
        ez = beamElement.referenceAxisZ;
    }
    if (ez.squaredNorm() <= 1.0e-12) {
        ez = gt::math::Vector3(0.0, 0.0, 1.0);
    }
    ez.normalize();
    ey = ez.cross(ex).normalized();

    gt::math::Matrix3 frame = gt::math::Matrix3::Zero();
    frame.col(0) = ex;
    frame.col(1) = ey;
    frame.col(2) = ez;
    return frame;
}

gt::math::Matrix3 beamRotationMatrixA1(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    gt::math::Matrix3 matrix = gt::math::Matrix3::Identity();
    matrix(1, 1) = c;
    matrix(1, 2) = -s;
    matrix(2, 1) = s;
    matrix(2, 2) = c;
    return matrix;
}

gt::math::Matrix3 beamRotationMatrixA2(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    gt::math::Matrix3 matrix = gt::math::Matrix3::Identity();
    matrix(0, 0) = c;
    matrix(0, 2) = s;
    matrix(2, 0) = -s;
    matrix(2, 2) = c;
    return matrix;
}

gt::math::Matrix3 beamRotationMatrixA3(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    gt::math::Matrix3 matrix = gt::math::Matrix3::Identity();
    matrix(0, 0) = c;
    matrix(0, 1) = -s;
    matrix(1, 0) = s;
    matrix(1, 1) = c;
    return matrix;
}

gt::math::Matrix3 beamNodeRotationIncrement(const gt::math::Vector& solution, int baseIndex) {
    if (baseIndex < 0 || solution.size() <= baseIndex + 5) {
        return gt::math::Matrix3::Identity();
    }
    return beamRotationMatrixA1(solution(baseIndex + 3))
           * beamRotationMatrixA2(solution(baseIndex + 4))
           * beamRotationMatrixA3(solution(baseIndex + 5));
}

bool solvedPositionForSolverNode(const FormFindingResult& result,
                                 int solverNodeId,
                                 gt::math::Vector3* position) {
    if (position == nullptr || solverNodeId <= 0) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(solverNodeId - 1);
    if (index < result.tables.solverNodeToSubnodeId.size()) {
        const auto solvedIt = result.solvedSubnodeCoords.find(result.tables.solverNodeToSubnodeId[index]);
        if (solvedIt != result.solvedSubnodeCoords.end() && solvedIt->second.allFinite()) {
            *position = solvedIt->second;
            return true;
        }
    }
    const int row = solverNodeId - 1;
    if (row >= 0 && row < result.solvedNodeTable.rows() && result.solvedNodeTable.cols() >= 4) {
        gt::math::Vector3 value(result.solvedNodeTable(row, 1),
                                result.solvedNodeTable(row, 2),
                                result.solvedNodeTable(row, 3));
        if (value.allFinite()) {
            *position = value;
            return true;
        }
    }
    return false;
}

gt::math::Vector3 normalizedBeamVector(const gt::math::Vector3& value,
                                       const gt::math::Vector3& fallback) {
    const double norm = value.norm();
    if (norm > 1.0e-12 && std::isfinite(norm)) {
        return value / norm;
    }
    const double fallbackNorm = fallback.norm();
    if (fallbackNorm > 1.0e-12 && std::isfinite(fallbackNorm)) {
        return fallback / fallbackNorm;
    }
    return gt::math::Vector3(1.0, 0.0, 0.0);
}

gt::math::Vector3 rotationVectorFromMatrixLogMap(const gt::math::Matrix3& rotation) {
    gt::math::Vector3 skewVee;
    skewVee(0) = rotation(2, 1) - rotation(1, 2);
    skewVee(1) = rotation(0, 2) - rotation(2, 0);
    skewVee(2) = rotation(1, 0) - rotation(0, 1);

    const double sinAngle = 0.5 * skewVee.norm();
    const double cosAngle = 0.5 * (rotation.trace() - 1.0);
    if (sinAngle > 1.0e-8 && std::isfinite(sinAngle) && std::isfinite(cosAngle)) {
        const double angle = std::atan2(sinAngle, cosAngle);
        return (angle / (2.0 * sinAngle)) * skewVee;
    }
    return 0.5 * skewVee;
}

bool beamCorotationalEndRotations(const BeamElementRecord& beamElement,
                                  const FormFindingResult& result,
                                  gt::math::Vector3* startOmega,
                                  gt::math::Vector3* endOmega,
                                  gt::math::Matrix3* frameOut = nullptr) {
    if (startOmega == nullptr
        || endOmega == nullptr
        || beamElement.startBaseIndex < 0
        || beamElement.endBaseIndex < 0
        || result.solution.size() <= std::max(beamElement.startBaseIndex + 5,
                                       beamElement.endBaseIndex + 5)) {
        return false;
    }

    gt::math::Vector3 startPosition = gt::math::Vector3::Zero();
    gt::math::Vector3 endPosition = gt::math::Vector3::Zero();
    if (!solvedPositionForSolverNode(result, beamElement.startSolverNodeId, &startPosition)
        || !solvedPositionForSolverNode(result, beamElement.endSolverNodeId, &endPosition)) {
        return false;
    }
    const gt::math::Vector3 chord = endPosition - startPosition;
    if (!(chord.squaredNorm() > 1.0e-16)) {
        return false;
    }

    const gt::math::Matrix3 referenceFrame = beamReferenceFrame(beamElement);
    const gt::math::Matrix3 startRotation =
        beamNodeRotationIncrement(result.solution, beamElement.startBaseIndex) * referenceFrame;
    const gt::math::Matrix3 endRotation =
        beamNodeRotationIncrement(result.solution, beamElement.endBaseIndex) * referenceFrame;

    const gt::math::Vector3 ex = normalizedBeamVector(chord, referenceFrame.col(0));
    gt::math::Vector3 ey = startRotation.col(1) + endRotation.col(1);
    ey = ey - ex * ex.dot(ey);
    ey = normalizedBeamVector(ey, referenceFrame.col(1) - ex * ex.dot(referenceFrame.col(1)));
    gt::math::Vector3 ez = normalizedBeamVector(ex.cross(ey), referenceFrame.col(2));
    ey = normalizedBeamVector(ez.cross(ex), ey);

    gt::math::Matrix3 corotationalFrame = gt::math::Matrix3::Zero();
    corotationalFrame.col(0) = ex;
    corotationalFrame.col(1) = ey;
    corotationalFrame.col(2) = ez;

    *startOmega = rotationVectorFromMatrixLogMap(corotationalFrame.transpose() * startRotation);
    *endOmega = rotationVectorFromMatrixLogMap(corotationalFrame.transpose() * endRotation);
    if (frameOut != nullptr) {
        *frameOut = corotationalFrame;
    }
    return startOmega->allFinite() && endOmega->allFinite();
}

} // namespace

std::vector<BeamEndMomentRecord> computeBeamEndMoments(const FormFindingResult& result) {
    std::vector<BeamEndMomentRecord> moments;
    if (result.solution.size() <= 0 || result.tables.beamElementRecords.empty()) {
        return moments;
    }
    moments.reserve(result.tables.beamElementRecords.size());
    for (const BeamElementRecord& beamElement : result.tables.beamElementRecords) {
        if (beamElement.id <= 0
            || beamElement.startBaseIndex < 0
            || beamElement.endBaseIndex < 0
            || result.solution.size() <= std::max(beamElement.startBaseIndex + 5,
                                                  beamElement.endBaseIndex + 5)
            || !(beamElement.referenceLength > 1.0e-12)) {
            continue;
        }
        gt::math::Vector3 startOmega = gt::math::Vector3::Zero();
        gt::math::Vector3 endOmega = gt::math::Vector3::Zero();
        gt::math::Matrix3 frame;
        if (!beamCorotationalEndRotations(beamElement, result, &startOmega, &endOmega, &frame)) {
            continue;
        }
        const double coeffY = beamElement.elasticModulus * beamElement.inertiaY / beamElement.referenceLength;
        const double coeffZ = beamElement.elasticModulus * beamElement.inertiaZ / beamElement.referenceLength;
        if (!std::isfinite(coeffY) || !std::isfinite(coeffZ)) {
            continue;
        }
        BeamEndMomentRecord record;
        record.id = beamElement.id;
        const double factorY = beamBendingFactor(coeffY, beamElement.referenceLength, beamElement.shearComplianceZ);
        const double factorZ = beamBendingFactor(coeffZ, beamElement.referenceLength, beamElement.shearComplianceY);
        record.startMy = beamEndMoment(coeffY, factorY, startOmega(1), endOmega(1));
        record.endMy = beamEndMoment(coeffY, factorY, endOmega(1), startOmega(1));
        record.startMz = beamEndMoment(coeffZ, factorZ, startOmega(2), endOmega(2));
        record.endMz = beamEndMoment(coeffZ, factorZ, endOmega(2), startOmega(2));
        if (!beamElement.distributedLoadWeight.isZero(0.0)) {
            const gt::math::Vector3 axis = (beamElement.referenceEnd - beamElement.referenceStart).normalized();
            const auto localMoment = [&](int base) -> gt::math::Vector3 {
                const gt::math::Vector3 director = beamNodeRotationIncrement(result.solution, base) * axis;
                return frame.transpose() * director.cross(beamElement.distributedLoadWeight);
            };
            const auto startLoad = localMoment(beamElement.startBaseIndex);
            const auto endLoad = localMoment(beamElement.endBaseIndex);
            record.startMy -= startLoad.y();
            record.startMz -= startLoad.z();
            record.endMy += endLoad.y();
            record.endMz += endLoad.z();
        }
        moments.push_back(record);
    }
    return moments;
}

std::vector<BeamEndRotationRecord> computeStoredBeamEndRotations(const gt::model::GuiModel& model,
                                                                 bool* storedStateUsed) {
    if (storedStateUsed != nullptr) {
        *storedStateUsed = false;
    }
    std::vector<BeamEndRotationRecord> records;
    if (model.beamElements().empty()) {
        return records;
    }
    FormFindingResult result;
    result.tables = FormFindingModelBuilder::build(model);
    if (result.tables.beamElementRecords.empty()) {
        return records;
    }
    // Same layout as buildModifiedNodeCoordinates: rigid body / beam node 6, collinear body 5,
    // single node 3 (absolute coordinates first).
    int dofNumber = 0;
    for (const BodyRecord& body : result.tables.bodyRecords) {
        dofNumber += (body.solverType == 3 || body.solverType == 6) ? 6 : (body.solverType == 2 ? 5 : (body.solverType == 4 ? 3 : 0));
    }
    for (const auto& node : model.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            result.solvedSubnodeCoords[subnode.id] = subnode.preciseLocalCoord;
        }
    }
    result.solution = gt::math::Vector::Zero(dofNumber);
    const gt::model::SolutionGuess& guess = model.solutionGuess();
    if (dofNumber > 0 && (guess.dofNumber <= 0 || guess.dofNumber == dofNumber)
        && static_cast<int>(guess.values.size()) >= dofNumber) {
        gt::math::Vector stored(dofNumber);
        for (int idx = 0; idx < dofNumber; ++idx) {
            stored(idx) = guess.values[static_cast<std::size_t>(idx)];
        }
        // The stored state belongs to this geometry only if the node positions in it match.
        double mismatch = 0.0;
        double scale = 1.0;
        for (const BodyRecord& body : result.tables.bodyRecords) {
            if ((body.solverType != 4 && body.solverType != 6) || body.baseIndex < 0
                || body.initialActiveCoords.empty() || body.baseIndex + 3 > dofNumber) {
                continue;
            }
            const gt::math::Vector3 position(stored(body.baseIndex), stored(body.baseIndex + 1), stored(body.baseIndex + 2));
            mismatch = std::max(mismatch, (position - body.initialActiveCoords.front()).norm());
            scale = std::max(scale, body.initialActiveCoords.front().norm());
        }
        if (stored.allFinite() && mismatch <= 1.0e-6 * scale) {
            result.solution = stored;
            if (storedStateUsed != nullptr) {
                *storedStateUsed = true;
            }
        }
    }
    records.reserve(result.tables.beamElementRecords.size());
    for (const BeamElementRecord& beamElement : result.tables.beamElementRecords) {
        BeamEndRotationRecord record;
        record.id = beamElement.id;
        if (beamElement.id > 0
            && beamCorotationalEndRotations(beamElement, result, &record.startOmega, &record.endOmega, &record.frame)) {
            records.push_back(record);
        }
    }
    return records;
}

FormFindingResult makeRuntimeResultFrame(const FormFindingResult& result) {
    FormFindingResult frame;
    frame.tables = makeRuntimeSolverTablesFrame(result.tables);
    frame.solution = result.solution;
    frame.frameForces = result.frameForces.empty()
        ? frameReactions(result.tables, result.solution, result.dofNumber) : result.frameForces;
    if (!result.tables.surfaceContacts.empty() && result.frameForces.empty() &&
        result.dofNumber>0 && result.solution.size()>=result.dofNumber) {
        const auto contact=surfaceReactions(result.tables,result.solution);
        frame.frameForces.insert(frame.frameForces.end(),contact.begin(),contact.end());
    }
    frame.residual = result.residual;
    frame.convergenceResidualNorm = result.convergenceResidualNorm;
    frame.solvedNodeTable = result.solvedNodeTable;
    frame.solvedSubnodeCoords = result.solvedSubnodeCoords;
    frame.remeshedModel = result.remeshedModel;
    frame.membraneRemeshingPasses = result.membraneRemeshingPasses;
    frame.elementForces = result.elementForces;
    for(const auto& force:frame.frameForces) if(force.kind==FrameForce::Kind::Spring) {
        const auto& ids=frame.tables.modelElementIds;
        auto it=std::find(ids.begin(),ids.end(),force.a);
        if(it!=ids.end() && size_t(it-ids.begin())<frame.elementForces.size())
            frame.elementForces[it-ids.begin()]=force.normal;
    }
    frame.elementSegmentForces = result.elementSegmentForces;
    frame.beamElementForces = result.beamElementForces;
    frame.beamEndMoments =
        !result.beamEndMoments.empty() ? result.beamEndMoments : computeBeamEndMoments(result);
    frame.exitFlag = result.exitFlag;
    frame.dofNumber = result.dofNumber;
    frame.constraintNumber = result.constraintNumber;
    frame.unknownNumber = result.unknownNumber;
    frame.derivativeBackend = result.derivativeBackend;
    frame.initialGuessSource = result.initialGuessSource;
    frame.output = makeRuntimeOutputFrame(result.output);
    return frame;
}

bool buildPreviewModelFromResultFrame(const gt::model::GuiModel& referenceModel,
                                      const FormFindingResult& result,
                                      gt::model::GuiModel* previewModel,
                                      QString* errorMessage) {
    if (previewModel == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Preview model output is null.");
        }
        return false;
    }

    *previewModel = result.remeshedModel ? *result.remeshedModel : referenceModel;
    // A legacy task can carry its own pulley radii. Draw its solved route
    // and report its strain without changing the reference model or L0.
    if (!result.tables.pulleys.isEmpty() && !previewModel->modelContactOptions().contains("pulleys")) {
        auto options = previewModel->modelContactOptions();
        options.insert("pulleys", result.tables.pulleys);
        if (!gt::model::setModelContactOptions(*previewModel, options, errorMessage, false)) return false;
    }
    if (!result.solvedSubnodeCoords.empty()) {
        if (!previewModel->applySolvedSubnodeCoords(result.solvedSubnodeCoords)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to apply solved coordinates to the preview model.");
            }
            return false;
        }
    } else if (!gt::model::FormFindingResultApplier::apply(*previewModel, result, errorMessage)) {
        return false;
    }

    previewModel->applyElementForceValues(result.tables.modelElementIds, result.elementForces);
    return true;
}

namespace {

using gt::math::Matrix;
using gt::math::Vector;
using gt::math::Vector3;

// 以下几何/内力重建辅助为 FormFindingService 同名逻辑的忠实副本，独立放在此处供
// buildResultFrame 复用（动力时程逐帧后处理），避免改动找形求解核心。两处若有差异
// 应同步。详见 spawn 的去重任务。
double frameBeamAxialRestLength(const BeamElementRecord& beamElement) {
    const double thermalScale = 1.0 + beamElement.thermalStrain;
    if (!(beamElement.referenceLength > 1.0e-12) || !std::isfinite(thermalScale) || thermalScale <= 1.0e-12) {
        return 0.0;
    }
    return beamElement.referenceLength * thermalScale;
}

Vector3 frameMeanPoint(const std::vector<Vector3>& coords) {
    if (coords.empty()) {
        return Vector3::Zero();
    }
    Vector3 mean = Vector3::Zero();
    for (const auto& coord : coords) {
        mean += coord;
    }
    return mean / static_cast<double>(coords.size());
}

Vector3 frameAxisUnit(const std::vector<Vector3>& coords) {
    if (coords.size() < 2) {
        return Vector3(1.0, 0.0, 0.0);
    }
    const Vector3 axis = coords.back() - coords.front();
    if (axis.squaredNorm() <= 1.0e-12) {
        return Vector3(1.0, 0.0, 0.0);
    }
    return axis.normalized();
}

gt::math::Matrix3 frameRotationMatrix(double ax, double ay, double az) {
    const double cx = std::cos(ax);
    const double sx = std::sin(ax);
    const double cy = std::cos(ay);
    const double sy = std::sin(ay);
    const double cz = std::cos(az);
    const double sz = std::sin(az);
    gt::math::Matrix3 A1;
    A1 << 1.0, 0.0, 0.0, 0.0, cx, -sx, 0.0, sx, cx;
    gt::math::Matrix3 A2;
    A2 << cy, 0.0, sy, 0.0, 1.0, 0.0, -sy, 0.0, cy;
    gt::math::Matrix3 A3;
    A3 << cz, -sz, 0.0, sz, cz, 0.0, 0.0, 0.0, 1.0;
    return A1 * A2 * A3;
}

std::vector<int> frameNodeSequence(const Matrix& elementTable, int row) {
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

double frameSequenceLength(const std::unordered_map<int, Vector3>& coords,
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

bool frameMembraneMetric(const std::unordered_map<int, Vector3>& coords,
                         int subnodeId1, int subnodeId2, int subnodeId3,
                         double* g11Out, double* g12Out, double* g22Out) {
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
    return std::isfinite(*g11Out) && std::isfinite(*g12Out) && std::isfinite(*g22Out)
           && (*g11Out * *g22Out - *g12Out * *g12Out) > 1.0e-12;
}

double frameMembraneStressFromRow(const Matrix& membraneTable, int row,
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
    if (solverNode1 <= 0 || solverNode2 <= 0 || solverNode3 <= 0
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
    if (!frameMembraneMetric(solvedSubnodeCoords, subnodeId1, subnodeId2, subnodeId3, &g11, &g12, &g22)) {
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
        if (computeOrthotropicMembraneStress({g11, g12, g22}, {G11, G12, G22},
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

std::unordered_map<int, Vector3> frameReconstructSolvedSubnodeCoords(const SolverTables& tables,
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
            const Vector3 center = frameMeanPoint(record.initialActiveCoords);
            const Vector3 translation(q(record.baseIndex + 0), q(record.baseIndex + 1), q(record.baseIndex + 2));
            const gt::math::Matrix3 rotation = frameRotationMatrix(q(record.baseIndex + 3),
                                                                   q(record.baseIndex + 4),
                                                                   q(record.baseIndex + 5));
            for (std::size_t idx = 0; idx < record.ownedSubnodeIds.size(); ++idx) {
                const Vector3 local = record.initialOwnedCoords[idx] - center;
                coords[record.ownedSubnodeIds[idx]] = translation + rotation * local;
            }
        } else if (record.solverType == 2) {
            const Vector3 center = frameMeanPoint(record.initialActiveCoords);
            const Vector3 axis = frameAxisUnit(record.initialActiveCoords);
            const Vector3 translation(q(record.baseIndex + 0), q(record.baseIndex + 1), q(record.baseIndex + 2));
            const Vector3 direction(std::sin(q(record.baseIndex + 4)),
                                    -std::cos(q(record.baseIndex + 4)) * std::sin(q(record.baseIndex + 3)),
                                    std::cos(q(record.baseIndex + 4)) * std::cos(q(record.baseIndex + 3)));
            for (std::size_t idx = 0; idx < record.ownedSubnodeIds.size(); ++idx) {
                const double scalarCoord = (record.initialOwnedCoords[idx] - center).dot(axis);
                coords[record.ownedSubnodeIds[idx]] = translation + scalarCoord * direction;
            }
        } else if (record.solverType == 4) {
            // Solved as its one solved point: the other subnodes keep their offsets from it.
            const Vector3 point(q(record.baseIndex + 0), q(record.baseIndex + 1), q(record.baseIndex + 2));
            const Vector3 anchor = frameMeanPoint(record.initialActiveCoords);
            for (std::size_t idx = 0; idx < record.ownedSubnodeIds.size(); ++idx) {
                coords[record.ownedSubnodeIds[idx]] =
                    idx < record.initialOwnedCoords.size() ? point + (record.initialOwnedCoords[idx] - anchor) : point;
            }
        }
    }
    return coords;
}

std::vector<double> frameComputeElementForces(const SolverTables& tables,
                                              const std::unordered_map<int, Vector3>& solvedSubnodeCoords) {
    const auto pulleys = pulleyCableRows(tables);
    std::vector<double> forces;
    forces.assign(tables.modelElementIds.size(), 0.0);
    std::unordered_map<int, int> elementIndexById;
    elementIndexById.reserve(tables.modelElementIds.size());
    for (int idx = 0; idx < static_cast<int>(tables.modelElementIds.size()); ++idx) {
        elementIndexById[tables.modelElementIds[static_cast<std::size_t>(idx)]] = idx;
    }
    for (int row = 0; row < tables.elementTable.rows(); ++row) {
        const int elemType = static_cast<int>(std::llround(tables.elementTable(row, 1)));
        const std::vector<int> nodeSequence = frameNodeSequence(tables.elementTable, row);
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
            forces[indexIt->second]=gt::model::springForce(s,frameSequenceLength(solvedSubnodeCoords,subnodeSequence));
        } else if (elemType == 0) {
            forces[static_cast<std::size_t>(indexIt->second)] = forceValue;
        } else if (elemType == 1 && restLength > 0.0 && axialRigidity != 0.) {
            const auto pulley = pulleys.find(row);
            const double currentLength = pulley == pulleys.end()
                ? frameSequenceLength(solvedSubnodeCoords, subnodeSequence)
                : pulley->second.lengthAt(tables, solvedSubnodeCoords);
            const double force = axialRigidity / restLength * (currentLength - restLength);
            forces[static_cast<std::size_t>(indexIt->second)] =
                pulley == pulleys.end() ? force : std::max(force, 0.);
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
            frameMembraneStressFromRow(tables.membraneTable, row, tables.solverNodeToSubnodeId, solvedSubnodeCoords);
    }
    return forces;
}

std::vector<double> frameComputeBeamElementForces(const SolverTables& tables,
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
        const double referenceLength = frameBeamAxialRestLength(beamElement);
        const double currentLength = (endIt->second - startIt->second).norm();
        if (!(referenceLength > 1.0e-12) || !(beamElement.axialRigidity > 0.0) || !std::isfinite(currentLength)) {
            forces.push_back(0.0);
            continue;
        }
        forces.push_back(beamElement.axialRigidity / referenceLength * (currentLength - referenceLength));
    }
    return forces;
}

} // namespace

FormFindingResult buildResultFrame(
    const SolverTables& tables,
    const std::function<gt::math::Matrix(const gt::math::Vector&)>& coordinateFunction,
    const gt::math::Vector& solution,
    int dofNumber) {
    FormFindingResult frame;
    frame.tables = tables;
    frame.solution = solution;
    frame.dofNumber = dofNumber;
    const int safeDof = std::max(0, std::min(dofNumber, static_cast<int>(solution.size())));
    const Vector q = solution.head(safeDof);
    Matrix activeCoords;
    if (coordinateFunction) {
        activeCoords = coordinateFunction(q);
    }
    frame.solvedNodeTable = tables.nodeTable;
    if (activeCoords.rows() == frame.solvedNodeTable.rows()
        && activeCoords.cols() == 3
        && frame.solvedNodeTable.cols() >= 4) {
        frame.solvedNodeTable.block(0, 1, activeCoords.rows(), 3) = activeCoords;
    }
    frame.solvedSubnodeCoords = frameReconstructSolvedSubnodeCoords(tables, q, activeCoords);
    frame.elementForces = frameComputeElementForces(tables, frame.solvedSubnodeCoords);
    frame.beamElementForces = frameComputeBeamElementForces(tables, frame.solvedSubnodeCoords);
    frame.beamEndMoments = computeBeamEndMoments(frame);
    return frame;
}

} // namespace gt::analysis
