#pragma once
#include "analysis/AnalysisTaskTypes.h"

namespace gt::geometry {
// Parametric preprocessing for the two-plate assembly. All constraints and
// loading are ordinary CGCS model entities. The solver has no template state.
QJsonObject guideDefaults(bool bistable=false);
analysis::AnalysisTask buildGuide(model::GuiModel& model, const QJsonObject& settings);
}
