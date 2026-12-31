#pragma once

#include <QString>

namespace gt::analysis { struct AnalysisTask; }
namespace gt::model { class GuiModel; }

namespace gt::ui {

// The editor works on the time histories. Keep the original stepped options
// alongside them for settings that belong to the engineering solver.
// Both conversions are transactional. On failure the message is non-empty.
QString importSteppedDrive(const model::GuiModel& model, analysis::AnalysisTask& task);
QString exportSteppedDrive(const model::GuiModel& model, analysis::AnalysisTask& task);

} // namespace gt::ui
