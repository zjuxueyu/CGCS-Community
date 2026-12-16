#include "model/ConstraintAlignmentService.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace {

struct PrimaryAxisAlignmentState {
    int ownerId = 0;
    QVector3D delta = QVector3D(0.0f, 0.0f, 0.0f);
    double tolerance = 1.0e-8;
    bool applied = false;
};

QVector3D findPerpendicularUnitVector(const QVector3D& vec) {
    for (const QVector3D& axis : {QVector3D(1.0f, 0.0f, 0.0f),
                                  QVector3D(0.0f, 1.0f, 0.0f),
                                  QVector3D(0.0f, 0.0f, 1.0f)}) {
        const QVector3D candidate = QVector3D::crossProduct(vec, axis);
        if (candidate.length() > 1.0e-12f) {
            return candidate.normalized();
        }
    }
    return QVector3D(1.0f, 0.0f, 0.0f);
}

std::pair<QVector3D, double> computeRotationBetweenVectors(const QVector3D& sourceVec, const QVector3D& targetVec) {
    const QVector3D sourceUnit = sourceVec.normalized();
    const QVector3D targetUnit = targetVec.normalized();
    const QVector3D crossVec = QVector3D::crossProduct(sourceUnit, targetUnit);
    const double crossNorm = static_cast<double>(crossVec.length());
    const double dotValue = std::clamp(static_cast<double>(QVector3D::dotProduct(sourceUnit, targetUnit)), -1.0, 1.0);

    if (crossNorm <= 1.0e-12) {
        if (dotValue >= 0.0) {
            return {QVector3D(1.0f, 0.0f, 0.0f), 0.0};
        }
        return {findPerpendicularUnitVector(sourceUnit), std::numbers::pi};
    }

    return {crossVec / crossNorm, std::atan2(crossNorm, dotValue)};
}

QVector3D rejectAlongAxis(const QVector3D& inputVec, const QVector3D& axisUnit) {
    return inputVec - QVector3D::dotProduct(inputVec, axisUnit) * axisUnit;
}

PrimaryAxisAlignmentState alignPrimaryAxisPair(gt::model::GuiModel& guiModel, const std::vector<int>& subnodeIds) {
    const gt::model::Subnode* anchorA1 = guiModel.findSubnode(subnodeIds[0]);
    const gt::model::Subnode* anchorA2 = guiModel.findSubnode(subnodeIds[1]);
    const gt::model::Subnode* anchorB1 = guiModel.findSubnode(subnodeIds[2]);
    const gt::model::Subnode* anchorB2 = guiModel.findSubnode(subnodeIds[3]);
    if (anchorA1 == nullptr || anchorA2 == nullptr || anchorB1 == nullptr || anchorB2 == nullptr) {
        throw std::runtime_error("Constraint alignment failed because one or more anchor subnodes are missing.");
    }

    const QVector3D vecA = anchorA1->localCoord - anchorA2->localCoord;
    const QVector3D vecB = anchorB1->localCoord - anchorB2->localCoord;
    const double lenA = static_cast<double>(vecA.length());
    const double lenB = static_cast<double>(vecB.length());
    const double tolerance = std::max(1.0e-8, 1.0e-6 * std::max({lenA, lenB, 1.0}));
    if (lenA <= tolerance || lenB <= tolerance) {
        throw std::runtime_error("Joint axis definition cannot use coincident points.");
    }

    const int ownerId = guiModel.ownerNodeIdForSubnode(anchorB1->id);
    const auto [axisVec, angleRad] = computeRotationBetweenVectors(vecB, vecA);
    bool applied = false;
    if (angleRad > 1.0e-10) {
        guiModel.rotateGeneralizedNode(ownerId, anchorB1->localCoord, axisVec, angleRad);
        applied = true;
    }

    anchorB1 = guiModel.findSubnode(subnodeIds[2]);
    anchorB2 = guiModel.findSubnode(subnodeIds[3]);
    const QVector3D midpointA = 0.5f * (anchorA1->localCoord + anchorA2->localCoord);
    const QVector3D midpointB = 0.5f * (anchorB1->localCoord + anchorB2->localCoord);
    const QVector3D delta = midpointA - midpointB;
    if (delta.length() > 1.0e-10f) {
        guiModel.translateGeneralizedNode(ownerId, delta);
        applied = true;
    }

    return PrimaryAxisAlignmentState{ownerId, delta, tolerance, applied};
}

bool verifyCylindricalState(gt::model::GuiModel& guiModel, const gt::model::Constraint& item, double tolerance) {
    const std::vector<int>& subnodeIds = item.subnodeIds;
    if (subnodeIds.size() < 4) {
        return false;
    }

    QVector3D pts[4];
    for (int idx = 0; idx < 4; ++idx) {
        const gt::model::Subnode* subnode = guiModel.findSubnode(subnodeIds[static_cast<std::size_t>(idx)]);
        if (subnode == nullptr) {
            return false;
        }
        pts[idx] = subnode->localCoord;
    }

    const QVector3D vecA = pts[0] - pts[1];
    const QVector3D vecB = pts[2] - pts[3];
    const double lenA = static_cast<double>(vecA.length());
    const double lenB = static_cast<double>(vecB.length());
    if (lenA <= tolerance || lenB <= tolerance) {
        return false;
    }

    const double ratioA = lenA / lenB;
    const double ratioError = static_cast<double>((vecA - static_cast<float>(ratioA) * vecB).length());
    const double colError1 = static_cast<double>(QVector3D::crossProduct(vecA, pts[2] - pts[0]).length()) / lenA;
    const double colError2 = static_cast<double>(QVector3D::crossProduct(vecA, pts[3] - pts[0]).length()) / lenA;
    return std::max({ratioError, colError1, colError2}) <= std::max(tolerance, 1.0e-6);
}

bool verifyPrismaticState(gt::model::GuiModel& guiModel, const gt::model::Constraint& item, double tolerance) {
    if (item.subnodeIds.size() < 7) {
        return false;
    }

    gt::model::Constraint primaryItem = item;
    primaryItem.subnodeIds = {item.subnodeIds[0], item.subnodeIds[1], item.subnodeIds[2], item.subnodeIds[3]};
    if (!verifyCylindricalState(guiModel, primaryItem, tolerance)) {
        return false;
    }

    const gt::model::Subnode* pt5 = guiModel.findSubnode(item.subnodeIds[4]);
    const gt::model::Subnode* pt6 = guiModel.findSubnode(item.subnodeIds[5]);
    const gt::model::Subnode* pt7 = guiModel.findSubnode(item.subnodeIds[6]);
    const gt::model::Subnode* axisA = guiModel.findSubnode(item.subnodeIds[0]);
    const gt::model::Subnode* axisB = guiModel.findSubnode(item.subnodeIds[1]);
    if (pt5 == nullptr || pt6 == nullptr || pt7 == nullptr || axisA == nullptr || axisB == nullptr) {
        return false;
    }

    const QVector3D guideVec = pt7->localCoord - pt6->localCoord;
    const double guideLen = static_cast<double>(guideVec.length());
    if (guideLen <= tolerance) {
        return false;
    }

    const double guideError = static_cast<double>(QVector3D::crossProduct(guideVec, pt5->localCoord - pt6->localCoord).length()) / guideLen;
    const QVector3D axisVec = axisB->localCoord - axisA->localCoord;
    const double axisLen = static_cast<double>(axisVec.length());
    if (axisLen <= tolerance) {
        return false;
    }
    const double directionError = static_cast<double>(QVector3D::crossProduct(axisVec / axisLen, guideVec / guideLen).length());
    return std::max(guideError, directionError) <= std::max(tolerance, 1.0e-6);
}

bool alignPrismaticGuide(gt::model::GuiModel& guiModel,
                         const std::vector<int>& subnodeIds,
                         int ownerId,
                         double tolerance) {
    const gt::model::Subnode* baseP1 = guiModel.findSubnode(subnodeIds[0]);
    const gt::model::Subnode* baseP2 = guiModel.findSubnode(subnodeIds[1]);
    const gt::model::Subnode* baseGuide = guiModel.findSubnode(subnodeIds[4]);
    const gt::model::Subnode* connGuide1 = guiModel.findSubnode(subnodeIds[5]);
    const gt::model::Subnode* connGuide2 = guiModel.findSubnode(subnodeIds[6]);
    if (baseP1 == nullptr || baseP2 == nullptr || baseGuide == nullptr || connGuide1 == nullptr || connGuide2 == nullptr) {
        throw std::runtime_error("Prismatic guide alignment failed because one or more guide points are missing.");
    }

    const QVector3D axisVec = baseP2->localCoord - baseP1->localCoord;
    const double axisLen = static_cast<double>(axisVec.length());
    if (axisLen <= tolerance) {
        throw std::runtime_error("Prismatic primary axis is degenerate.");
    }
    const QVector3D axisUnit = axisVec / axisLen;

    const QVector3D guideVec = connGuide2->localCoord - connGuide1->localCoord;
    const double guideLen = static_cast<double>(guideVec.length());
    if (guideLen <= tolerance) {
        throw std::runtime_error("Prismatic secondary guide is degenerate.");
    }

    const double parallelError = static_cast<double>(QVector3D::crossProduct(axisUnit, guideVec / guideLen).length());
    if (parallelError > 1.0e-4) {
        throw std::runtime_error("The secondary prismatic guide must be selected approximately parallel to the primary axis.");
    }

    const QVector3D radialA = rejectAlongAxis(baseGuide->localCoord - baseP1->localCoord, axisUnit);
    const QVector3D guideCenter = 0.5f * (connGuide1->localCoord + connGuide2->localCoord);
    const QVector3D radialB = rejectAlongAxis(guideCenter - baseP1->localCoord, axisUnit);

    const double normA = static_cast<double>(radialA.length());
    const double normB = static_cast<double>(radialB.length());
    if (normA <= tolerance && normB <= tolerance) {
        return false;
    }
    if (normA <= tolerance || normB <= tolerance) {
        throw std::runtime_error("The prismatic guide point and guide line must both stay away from the primary axis.");
    }

    const double angleRad = std::atan2(static_cast<double>(QVector3D::dotProduct(axisUnit, QVector3D::crossProduct(radialB, radialA))),
                                       static_cast<double>(QVector3D::dotProduct(radialB, radialA)));
    if (std::abs(angleRad) <= 1.0e-10) {
        return false;
    }

    guiModel.rotateGeneralizedNode(ownerId, baseP1->localCoord, axisUnit, angleRad);
    return true;
}

gt::model::ConstraintAlignmentResult alignSpherical(gt::model::GuiModel& guiModel, const gt::model::Constraint& item) {
    gt::model::ConstraintAlignmentResult result;
    const std::vector<int>& subnodeIds = item.subnodeIds;
    if (subnodeIds.size() != 2) {
        result.success = false;
        result.message = QStringLiteral("A spherical joint requires exactly two subnodes.");
        return result;
    }

    const gt::model::Subnode* anchorA = guiModel.findSubnode(subnodeIds[0]);
    const gt::model::Subnode* anchorB = guiModel.findSubnode(subnodeIds[1]);
    if (anchorA == nullptr || anchorB == nullptr) {
        result.success = false;
        result.message = QStringLiteral("Spherical joint alignment failed because one or more anchor subnodes are missing.");
        return result;
    }

    const QVector3D delta = anchorA->localCoord - anchorB->localCoord;
    if (delta.length() <= 1.0e-10f) {
        result.message = QStringLiteral("Spherical joint added. The two anchor subnodes already coincide.");
        return result;
    }

    guiModel.translateGeneralizedNode(guiModel.ownerNodeIdForSubnode(anchorB->id), delta);
    result.applied = true;
    result.movedNodeId = guiModel.ownerNodeIdForSubnode(anchorB->id);
    result.delta = delta;
    result.message = QStringLiteral("Spherical joint added. Moved the second selected node by (%1, %2, %3).")
                         .arg(delta.x(), 0, 'f', 3)
                         .arg(delta.y(), 0, 'f', 3)
                         .arg(delta.z(), 0, 'f', 3);
    return result;
}

gt::model::ConstraintAlignmentResult alignRevolute(gt::model::GuiModel& guiModel, const gt::model::Constraint& item) {
    gt::model::ConstraintAlignmentResult result;
    const std::vector<int>& subnodeIds = item.subnodeIds;
    if (subnodeIds.size() != 4) {
        result.success = false;
        result.message = QStringLiteral("A revolute joint requires exactly four subnodes.");
        return result;
    }

    const gt::model::Subnode* anchorA1 = guiModel.findSubnode(subnodeIds[0]);
    const gt::model::Subnode* anchorA2 = guiModel.findSubnode(subnodeIds[1]);
    const gt::model::Subnode* anchorB1 = guiModel.findSubnode(subnodeIds[2]);
    const gt::model::Subnode* anchorB2 = guiModel.findSubnode(subnodeIds[3]);
    if (anchorA1 == nullptr || anchorA2 == nullptr || anchorB1 == nullptr || anchorB2 == nullptr) {
        result.success = false;
        result.message = QStringLiteral("Revolute joint alignment failed because one or more anchor subnodes are missing.");
        return result;
    }

    const QVector3D vecA = anchorA2->localCoord - anchorA1->localCoord;
    const QVector3D vecB = anchorB2->localCoord - anchorB1->localCoord;
    const double lenA = static_cast<double>(vecA.length());
    const double lenB = static_cast<double>(vecB.length());
    const double tolerance = std::max(1.0e-8, 1.0e-6 * std::max(lenA, lenB));
    if (lenA <= tolerance || lenB <= tolerance) {
        result.success = false;
        result.message = QStringLiteral("The revolute axis definition cannot use coincident points.");
        return result;
    }
    if (std::abs(lenA - lenB) > tolerance) {
        result.success = false;
        result.message = QStringLiteral("The two revolute point pairs do not have the same spacing, so rigid alignment is impossible.");
        return result;
    }

    const int ownerId = guiModel.ownerNodeIdForSubnode(anchorB1->id);
    const auto [axisVec, angleRad] = computeRotationBetweenVectors(vecB, vecA);
    if (angleRad > 1.0e-10) {
        guiModel.rotateGeneralizedNode(ownerId, anchorB1->localCoord, axisVec, angleRad);
    }

    anchorB1 = guiModel.findSubnode(subnodeIds[2]);
    const QVector3D delta = anchorA1->localCoord - anchorB1->localCoord;
    if (delta.length() > 1.0e-10f) {
        guiModel.translateGeneralizedNode(ownerId, delta);
    }

    anchorB2 = guiModel.findSubnode(subnodeIds[3]);
    const double mismatch = static_cast<double>((anchorB2->localCoord - anchorA2->localCoord).length());
    if (mismatch > std::max(tolerance, 1.0e-7)) {
        result.success = false;
        result.message = QStringLiteral("The revolute joint could not be aligned to satisfy both coincidence pairs.");
        return result;
    }

    result.applied = true;
    result.movedNodeId = ownerId;
    result.delta = delta;
    result.message = QStringLiteral("Revolute joint added. Rotated and moved the second selected node to match the first node axis.");
    return result;
}

gt::model::ConstraintAlignmentResult alignCylindrical(gt::model::GuiModel& guiModel, const gt::model::Constraint& item) {
    gt::model::ConstraintAlignmentResult result;
    if (item.subnodeIds.size() != 4) {
        result.success = false;
        result.message = QStringLiteral("A cylindrical joint requires exactly four subnodes.");
        return result;
    }

    try {
        const PrimaryAxisAlignmentState state = alignPrimaryAxisPair(guiModel, item.subnodeIds);
        if (!verifyCylindricalState(guiModel, item, state.tolerance)) {
            result.success = false;
            result.message = QStringLiteral("The cylindrical joint could not be aligned to satisfy the collinear axis condition.");
            return result;
        }

        result.applied = state.applied;
        result.movedNodeId = state.ownerId;
        result.delta = state.delta;
        result.message = state.applied
                             ? QStringLiteral("Cylindrical joint added. Rotated and moved the second selected node so the two axes become collinear.")
                             : QStringLiteral("Cylindrical joint added. The two selected axes already satisfy the joint condition.");
        return result;
    } catch (const std::exception& ex) {
        result.success = false;
        result.message = QString::fromUtf8(ex.what());
        return result;
    }
}

gt::model::ConstraintAlignmentResult alignPrismatic(gt::model::GuiModel& guiModel, const gt::model::Constraint& item) {
    gt::model::ConstraintAlignmentResult result;
    if (item.subnodeIds.size() != 7) {
        result.success = false;
        result.message = QStringLiteral("A prismatic joint requires exactly seven subnodes.");
        return result;
    }

    try {
        const PrimaryAxisAlignmentState state = alignPrimaryAxisPair(guiModel, item.subnodeIds);
        const bool extraApplied = alignPrismaticGuide(guiModel, item.subnodeIds, state.ownerId, state.tolerance);
        if (!verifyPrismaticState(guiModel, item, state.tolerance)) {
            result.success = false;
            result.message = QStringLiteral("The prismatic joint could not be aligned to satisfy the guide-line condition.");
            return result;
        }

        result.applied = state.applied || extraApplied;
        result.movedNodeId = state.ownerId;
        result.delta = state.delta;
        result.message = result.applied
                             ? QStringLiteral("Prismatic joint added. Rotated and moved the second selected node to satisfy the axis and guide-line conditions.")
                             : QStringLiteral("Prismatic joint added. The selected points already satisfy the prismatic condition.");
        return result;
    } catch (const std::exception& ex) {
        result.success = false;
        result.message = QString::fromUtf8(ex.what());
        return result;
    }
}

} // namespace

namespace gt::model {

ConstraintAlignmentResult ConstraintAlignmentService::alignConstraint(GuiModel& guiModel, int constraintId) {
    const Constraint* item = guiModel.findConstraint(constraintId);
    if (item == nullptr) {
        return ConstraintAlignmentResult{false, false, QStringLiteral("Constraint is not available."), 0, QVector3D(0.0f, 0.0f, 0.0f)};
    }

    const QString kind = item->type.trimmed().toLower();
    if (kind == QStringLiteral("spherical")) {
        return ::alignSpherical(guiModel, *item);
    }
    if (kind == QStringLiteral("revolute")) {
        return ::alignRevolute(guiModel, *item);
    }
    if (kind == QStringLiteral("cylindrical")) {
        return ::alignCylindrical(guiModel, *item);
    }
    if (kind == QStringLiteral("prismatic")) {
        return ::alignPrismatic(guiModel, *item);
    }

    return ConstraintAlignmentResult{};
}

} // namespace gt::model
