#pragma once

#include <functional>

class QWidget;
namespace gt::model { class GuiModel; }
namespace gt::analysis { struct AnalysisTask; }

namespace gt::ui {
// Edits a task-local copy. Neither the model nor a cancelled task is modified.
bool editJointDrives(QWidget* parent, const model::GuiModel& model,
                     analysis::AnalysisTask& task, bool creating = false);

// Open existing drive tasks in their trajectory editor. The full dynamics
// dialog remains available for other tasks and for additional settings.
bool editDynamicTask(QWidget* parent, const model::GuiModel& model, analysis::AnalysisTask& task,
                     const std::function<bool(analysis::AnalysisTask&)>& editSettings);
}
