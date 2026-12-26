#pragma once
#include "model/JointMotor.h"
class QWidget;
namespace gt::ui {
bool editJointMotors(QWidget *, const QString &jointType, model::JointMotors &);
QString motorAxisLabel(const QString &axis);
} // namespace gt::ui
