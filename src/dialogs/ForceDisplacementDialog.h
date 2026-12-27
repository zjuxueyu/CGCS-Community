#pragma once

#include "postprocessing/PlaybackCurve.h"

class QWidget;
namespace gt::analysis { struct AnalysisTask; }
namespace gt::model { class GuiModel; }

namespace gt::ui {
PlaybackCurve showForceDisplacementDialog(QWidget* parent, const analysis::AnalysisTask& task,
                                 const model::GuiModel& baseline);
} // namespace gt::ui
