#pragma once

class QWidget;
namespace gt::analysis { struct AnalysisTask; }
namespace gt::model { class GuiModel; }

namespace gt::ui {
void showForceDisplacementDialog(QWidget* parent, const analysis::AnalysisTask& task,
                                 const model::GuiModel& baseline);
} // namespace gt::ui
