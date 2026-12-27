#pragma once
class QWidget;
namespace gt::model { class GuiModel; }
namespace gt::analysis { struct AnalysisTaskState; }
namespace gt::ui {
// Modal draft editor. Returns true only for a validated, changed draft.
bool editModelContacts(QWidget* owner, model::GuiModel& draft, const analysis::AnalysisTaskState& tasks);
}
