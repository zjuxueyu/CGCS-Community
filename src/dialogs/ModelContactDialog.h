#pragma once
class QWidget;
class SceneViewportWidget;
namespace gt::model { class GuiModel; }
namespace gt::analysis { struct AnalysisTaskState; }
namespace gt::ui {
// Modal draft editor. Returns true only for a validated, changed draft.
bool editModelContacts(QWidget* owner, model::GuiModel& draft, const analysis::AnalysisTaskState& tasks,
                       SceneViewportWidget* viewport = nullptr);
}
