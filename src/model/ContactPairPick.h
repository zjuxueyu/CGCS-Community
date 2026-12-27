#pragma once

#include "model/GuiModel.h"

namespace gt::model {

// Resolve two viewport hits into the same SI contact data as explicit selection.
// A cylinder is the roller regardless of click order. For two planes the first
// click defines the master and its outward normal.
QJsonObject contactFromPick(const GuiModel& model, int firstBody, int firstTri,
                            int secondBody, int secondTri, const QJsonObject& previous,
                            QString* error = nullptr);
QJsonArray contactHighlight(const GeneralizedNode& body, int triangle);

} // namespace gt::model
