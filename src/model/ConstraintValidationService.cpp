#include "model/ConstraintValidationService.h"

#include <algorithm>
#include <cmath>

namespace {

constexpr double kConstraintTolerance = 1.0e-10;

std::vector<int> normalizedIds(const std::vector<int>& subnodeIds) {
    std::vector<int> ids;
    ids.reserve(subnodeIds.size());
    for (int id : subnodeIds) {
        if (id > 0) {
            ids.push_back(id);
        }
    }
    return ids;
}

bool hasUniqueIds(const std::vector<int>& ids) {
    std::vector<int> uniqueIds;
    uniqueIds.reserve(ids.size());
    for (int id : ids) {
        if (std::find(uniqueIds.begin(), uniqueIds.end(), id) != uniqueIds.end()) {
            return false;
        }
        uniqueIds.push_back(id);
    }
    return true;
}

QVector3D pointOf(const gt::model::GuiModel& guiModel, int subnodeId) {
    const gt::model::Subnode* subnode = guiModel.findSubnode(subnodeId);
    return subnode == nullptr ? QVector3D(0.0f, 0.0f, 0.0f) : subnode->localCoord;
}

double distanceOf(const gt::model::GuiModel& guiModel, int subnodeIdA, int subnodeIdB) {
    return static_cast<double>((pointOf(guiModel, subnodeIdA) - pointOf(guiModel, subnodeIdB)).length());
}

} // namespace

namespace gt::model {

ConstraintValidationResult ConstraintValidationService::validate(const GuiModel& guiModel,
                                                                 const QString& typeKey,
                                                                 const std::vector<int>& subnodeIds,
                                                                 const std::array<bool, 3>& fixedTranslations,
                                                                 const std::array<bool, 3>& fixedRotations,
                                                                 JointStiffness stiffness) {
    ConstraintValidationResult result;
    const QString key = typeKey.trimmed().toLower();
    const std::vector<int> ids = normalizedIds(subnodeIds);

    if (!std::isfinite(stiffness.sliding) || !std::isfinite(stiffness.rotational)
        || stiffness.sliding < 0.0 || stiffness.rotational < 0.0) {
        result.message = QStringLiteral("运动副刚度必须是非负有限数值。");
        return result;
    }
    const auto allowed = stiffness.forType(key);
    if (allowed.sliding != stiffness.sliding || allowed.rotational != stiffness.rotational) {
        result.message = QStringLiteral("该运动副只能在允许的运动方向设置刚度。");
        return result;
    }

    if (key == QStringLiteral("support")) {
        if (ids.empty() || ids.front() <= 0 || guiModel.findSubnode(ids.front()) == nullptr) {
            result.message = QStringLiteral("Please select a valid target subnode.");
            return result;
        }
        const bool hasFixedTranslation =
            fixedTranslations[0] || fixedTranslations[1] || fixedTranslations[2];
        const bool hasFixedRotation = fixedRotations[0] || fixedRotations[1] || fixedRotations[2];
        if (!hasFixedTranslation && !hasFixedRotation) {
            result.message = QStringLiteral("Please select at least one fixed support direction.");
            return result;
        }
        result.success = true;
        return result;
    }

    for (int id : ids) {
        if (id <= 0 || guiModel.findSubnode(id) == nullptr) {
            result.message = QStringLiteral("Please select valid subnodes for the constraint.");
            return result;
        }
    }

    const auto ownerOf = [&guiModel](int subnodeId) {
        return guiModel.ownerNodeIdForSubnode(subnodeId);
    };

    if (key == QStringLiteral("spherical")) {
        if (ids.size() != 2) {
            result.message = QStringLiteral("A spherical joint requires exactly 2 subnodes.");
            return result;
        }
        if (!hasUniqueIds(ids)) {
            result.message = QStringLiteral("A spherical joint must use two different subnodes.");
            return result;
        }
        if (ownerOf(ids[0]) == ownerOf(ids[1])) {
            result.message = QStringLiteral("A spherical joint must connect two different generalized nodes.");
            return result;
        }
        if (stiffness.rotational > 0.0) {
            for (int id : ids) {
                const auto* node = guiModel.findGeneralizedNode(ownerOf(id));
                if (node && node->kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0
                    && !node->rotationalDofsEnabled) {
                    result.message = QStringLiteral("球副设置转动刚度时，两端都需要转动自由度。请连接刚体或梁节点，或将刚度设为 0。");
                    return result;
                }
            }
        }
        result.success = true;
        return result;
    }

    if (key == QStringLiteral("revolute")) {
        if (ids.size() != 4) {
            result.message = QStringLiteral("A revolute joint requires exactly 4 subnodes.");
            return result;
        }
        if (!hasUniqueIds(ids)) {
            result.message = QStringLiteral("A revolute joint must use four different subnodes.");
            return result;
        }
        if (ownerOf(ids[0]) != ownerOf(ids[1])) {
            result.message = QStringLiteral("A1 and A2 must belong to the same generalized node.");
            return result;
        }
        if (ownerOf(ids[2]) != ownerOf(ids[3])) {
            result.message = QStringLiteral("B1 and B2 must belong to the same generalized node.");
            return result;
        }
        if (ownerOf(ids[0]) == ownerOf(ids[2])) {
            result.message = QStringLiteral("A revolute joint must connect two different generalized nodes.");
            return result;
        }
        if (distanceOf(guiModel, ids[0], ids[1]) <= kConstraintTolerance
            || distanceOf(guiModel, ids[2], ids[3]) <= kConstraintTolerance) {
            result.message = QStringLiteral("Revolute axis definition cannot use coincident points.");
            return result;
        }
        result.success = true;
        return result;
    }

    if (key == QStringLiteral("cylindrical")) {
        if (ids.size() != 4) {
            result.message = QStringLiteral("A cylindrical joint requires exactly 4 subnodes.");
            return result;
        }
        if (!hasUniqueIds(ids)) {
            result.message = QStringLiteral("A cylindrical joint must use four different subnodes.");
            return result;
        }
        if (ownerOf(ids[0]) != ownerOf(ids[1])) {
            result.message = QStringLiteral("A1 and A2 must belong to the same generalized node.");
            return result;
        }
        if (ownerOf(ids[2]) != ownerOf(ids[3])) {
            result.message = QStringLiteral("B1 and B2 must belong to the same generalized node.");
            return result;
        }
        if (ownerOf(ids[0]) == ownerOf(ids[2])) {
            result.message = QStringLiteral("A cylindrical joint must connect two different generalized nodes.");
            return result;
        }
        const double lenA = distanceOf(guiModel, ids[0], ids[1]);
        const double lenB = distanceOf(guiModel, ids[2], ids[3]);
        if (lenA <= kConstraintTolerance || lenB <= kConstraintTolerance) {
            result.message = QStringLiteral("Cylindrical axis definition cannot use coincident points.");
            return result;
        }
        result.success = true;
        result.ratio = lenA / lenB;
        return result;
    }

    if (key == QStringLiteral("prismatic")) {
        if (ids.size() != 7) {
            result.message = QStringLiteral("A prismatic joint requires exactly 7 subnodes.");
            return result;
        }
        if (!hasUniqueIds(ids)) {
            result.message = QStringLiteral("A prismatic joint must use seven different subnodes.");
            return result;
        }
        if (!(ownerOf(ids[0]) == ownerOf(ids[1]) && ownerOf(ids[1]) == ownerOf(ids[4]))) {
            result.message = QStringLiteral("A1, A2, and A3 must belong to the same generalized node.");
            return result;
        }
        if (!(ownerOf(ids[2]) == ownerOf(ids[3]) && ownerOf(ids[3]) == ownerOf(ids[5])
              && ownerOf(ids[5]) == ownerOf(ids[6]))) {
            result.message = QStringLiteral("B1, B2, B3, and B4 must belong to the same generalized node.");
            return result;
        }
        if (ownerOf(ids[0]) == ownerOf(ids[2])) {
            result.message = QStringLiteral("A prismatic joint must connect two different generalized nodes.");
            return result;
        }
        const double lenA = distanceOf(guiModel, ids[0], ids[1]);
        const double lenB = distanceOf(guiModel, ids[2], ids[3]);
        if (lenA <= kConstraintTolerance || lenB <= kConstraintTolerance) {
            result.message = QStringLiteral("Prismatic primary axis definition cannot use coincident points.");
            return result;
        }
        if (distanceOf(guiModel, ids[5], ids[6]) <= kConstraintTolerance) {
            result.message = QStringLiteral("Prismatic guide-line definition cannot use coincident points.");
            return result;
        }
        result.success = true;
        result.ratio = lenA / lenB;
        return result;
    }

    result.message = QStringLiteral("Unsupported constraint type.");
    return result;
}

QString ConstraintValidationService::constraintDisplayName(const QString& typeKey) {
    const QString key = typeKey.trimmed().toLower();
    if (key == QStringLiteral("support")) return QStringLiteral("Support");
    if (key == QStringLiteral("spherical")) return QStringLiteral("Spherical Joint");
    if (key == QStringLiteral("revolute")) return QStringLiteral("Revolute Joint");
    if (key == QStringLiteral("cylindrical")) return QStringLiteral("Cylindrical Joint");
    if (key == QStringLiteral("prismatic")) return QStringLiteral("Prismatic Joint");
    return QStringLiteral("Constraint");
}

int ConstraintValidationService::expectedTargetCount(const QString& typeKey) {
    const QString key = typeKey.trimmed().toLower();
    if (key == QStringLiteral("support")) return 1;
    if (key == QStringLiteral("spherical")) return 2;
    if (key == QStringLiteral("revolute") || key == QStringLiteral("cylindrical")) return 4;
    if (key == QStringLiteral("prismatic")) return 7;
    return 0;
}

QString ConstraintValidationService::suggestedTypeKey(int selectedCount) {
    switch (selectedCount) {
    case 1:
        return QStringLiteral("support");
    case 2:
        return QStringLiteral("spherical");
    case 4:
        return QStringLiteral("revolute");
    case 7:
        return QStringLiteral("prismatic");
    default:
        return QStringLiteral("support");
    }
}

} // namespace gt::model
