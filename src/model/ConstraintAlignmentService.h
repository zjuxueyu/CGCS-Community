#pragma once

#include <QString>
#include <QVector3D>

#include "model/GuiModel.h"

namespace gt::model {

struct ConstraintAlignmentResult {
    bool success = true;
    bool applied = false;
    QString message;
    int movedNodeId = 0;
    QVector3D delta = QVector3D(0.0f, 0.0f, 0.0f);
};

class ConstraintAlignmentService {
public:
    static ConstraintAlignmentResult alignConstraint(GuiModel& guiModel, int constraintId);
};

} // namespace gt::model
