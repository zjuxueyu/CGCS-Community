#pragma once

#include <functional>

class QWidget;
namespace gt::model { class GuiModel; }
namespace gt::analysis { struct AnalysisTask; }

namespace gt::ui {
// Edits a task-local copy. Neither the model nor a cancelled task is modified.
bool editJointDrives(QWidget* parent, const model::GuiModel& model,
                     analysis::AnalysisTask& task, bool creating = false);

// Existing engineering tasks and new drive histories share a single editor.
// Models without joint axes can still use cable or chamber actuation.
bool editDynamicTask(QWidget* parent, const model::GuiModel& model, analysis::AnalysisTask& task,
                     const std::function<bool(analysis::AnalysisTask&)>& editSettings,
                     bool creating = false);
}
