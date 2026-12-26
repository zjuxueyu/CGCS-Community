#pragma once

#include "analysis/AnalysisTaskTypes.h"
#include <QJsonObject>

namespace gt::analysis::fd {

// All units are SI. The opaque force keys are local to the solved task.
// Each node entry identifies an owned subnode, not its parent rigid body.
QJsonObject catalog(const AnalysisTask& task, const model::GuiModel& baseline);

// selection: nodeId, optional referenceId (0 = fixed origin), component
// (x, y, z or norm), forceKey, forceComponent, optional xSign/ySign (+1/-1).
// Or supply forceKeys instead of forceKey to sum compatible individual
// sources in one family. Sum the vectors before extracting a norm.
// rows: displacement, force, time/load factor, frame index. Frame order is
// retained through reversals. Unavailable quantities throw invalid_argument.
QJsonObject curve(const AnalysisTask& task, const model::GuiModel& baseline,
                  const QJsonObject& selection);

} // namespace gt::analysis::fd
