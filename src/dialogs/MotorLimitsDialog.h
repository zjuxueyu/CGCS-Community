#pragma once

#include "model/JointMotor.h"

class QWidget;

namespace gt::ui {
bool editMotorLimits(QWidget* parent, const QString& jointType, const QString& title, model::JointMotor& motor);
} // namespace gt::ui
