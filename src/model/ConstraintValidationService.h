#pragma once

#include <array>
#include <QString>
#include <vector>

#include "model/GuiModel.h"

namespace gt::model {

struct ConstraintValidationResult {
    bool success = false;
    QString message;
    double ratio = 0.0;
};

class ConstraintValidationService {
public:
    static ConstraintValidationResult validate(const GuiModel& guiModel,
                                               const QString& typeKey,
                                               const std::vector<int>& subnodeIds,
                                               const std::array<bool, 3>& fixedTranslations,
                                               const std::array<bool, 3>& fixedRotations = {false, false, false},
                                               JointStiffness stiffness = {});

    static QString constraintDisplayName(const QString& typeKey);
    static int expectedTargetCount(const QString& typeKey);
    static QString suggestedTypeKey(int selectedCount);
};

} // namespace gt::model
