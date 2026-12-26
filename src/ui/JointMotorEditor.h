#pragma once
#include "model/JointMotor.h"
class QWidget;
namespace gt::ui {
bool editJointMotors(QWidget *, const QString &jointType, model::JointMotors &, bool taskOverride = false);
QString motorAxisLabel(const QString &axis);
} // namespace gt::ui
