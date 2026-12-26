#pragma once

#include "rendering/RenderSettings.h"

#include <functional>

class QWidget;

namespace RenderSettingsDialog {
using Settings = gt::rendering::RenderSettings;
QString modeName(gt::rendering::RenderMode mode);
Settings load();
void save(const Settings& settings);

// The callback previews each change. The caller commits or rolls back on return.
bool edit(QWidget* parent, Settings& settings, const std::function<void(const Settings&)>& preview);
}
