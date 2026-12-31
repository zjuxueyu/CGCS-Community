#pragma once

#include <functional>

class QWidget;
namespace gt::model { class GuiModel; }
namespace gt::analysis { struct AnalysisTask; }

namespace gt::ui {
// Existing engineering tasks and new drive histories share a single editor.
// Edits a task-local copy. Neither the model nor a cancelled task is modified.
bool editDynamicTask(QWidget* parent, const model::GuiModel& model, analysis::AnalysisTask& task,
                     const std::function<bool(analysis::AnalysisTask&)>& editSettings,
                     bool creating = false);
}
