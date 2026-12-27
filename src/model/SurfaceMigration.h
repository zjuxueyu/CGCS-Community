#pragma once
#include "model/GuiModel.h"

namespace gt::model {
// Import only. A failed conversion leaves all rows and other settings unchanged.
QJsonArray upgradeContactFaceKinds(QJsonArray parts);
bool upgradeSurfaceContacts(const GuiModel& model, QJsonObject& settings, QString* error);
}
