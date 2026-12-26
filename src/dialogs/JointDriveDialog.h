#pragma once

class QWidget;
namespace gt::model { class GuiModel; }
namespace gt::analysis { struct AnalysisTask; }

namespace gt::ui {
// Edits a task-local copy. Neither the model nor a cancelled task is modified.
bool editJointDrives(QWidget* parent, const model::GuiModel& model,
                     analysis::AnalysisTask& task, bool creating = false);
}
