#pragma once
#include <QJsonObject>

class QWidget;

namespace gt::ui {

// Only a confirmed run replaces config. An existing result belongs to the
// previous run and stays available while editing the next one.
bool editSlidingInterface(QWidget* parent, QJsonObject& config, const QJsonObject& result = {});

} // namespace gt::ui
