#pragma once

#include "analysis/AnalysisTaskTypes.h"

namespace gt::analysis {
bool hasDriveAxes(const model::GuiModel& model);
bool hasActiveDrives(const model::GuiModel& model, const DynamicAnalysisOptions& options);
// New tasks have an independent schedule. A legacy motor is only a source
// of position knots. No previous feedback gains or limits are activated.
AnalysisTask makeJointDriveTask(int id, const QString& name, const model::GuiModel& model,
                                const AnalysisTaskState& state);
void importLegacyJointDrives(const model::GuiModel& model, DynamicAnalysisOptions& options);
model::GuiModel jointDriveModel(const model::GuiModel& model, const DynamicAnalysisOptions& options);
SolverTables buildDynamicTables(const model::GuiModel& model, FormFindingOptions form,
                                const DynamicAnalysisOptions& options);
} // namespace gt::analysis
