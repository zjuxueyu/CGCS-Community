#pragma once

#include <QJsonObject>

class SceneViewportWidget;
namespace gt::model { class GuiModel; }
namespace gt::ui {
// Runs while the contact draft is hidden. A cancelled pick has no side effects on the model.
QJsonObject pickViewportContact(SceneViewportWidget* viewport, const model::GuiModel& model,
                                const QJsonObject& previous);
}
