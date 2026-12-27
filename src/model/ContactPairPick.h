#pragma once

#include "model/GuiModel.h"

namespace gt::model {

enum class ContactPickMode { Keep, Auto, Surface, Analytic, Planar };

// Resolve two viewport hits into the same SI contact data as explicit selection.
// A cylinder is the roller regardless of click order. For two planes the first
// click defines the master and its outward normal.
QJsonObject contactFromPick(const GuiModel& model, int firstBody, int firstTri,
                            int secondBody, int secondTri, const QJsonObject& previous,
                            QString* error = nullptr, ContactPickMode mode = ContactPickMode::Keep);
// Resolve compact tool requests with exactly the viewport's mode and orientation rules.
QJsonObject resolveContactPick(const GuiModel& model,const QJsonObject& request);
QJsonObject compactContact(QJsonObject row);
QJsonObject surfaceDescription(const GeneralizedNode& body,int triangle);
QJsonObject namedContactFace(const GeneralizedNode& body, int triangle);
QJsonArray contactHighlight(const GeneralizedNode& body, int triangle);

} // namespace gt::model
