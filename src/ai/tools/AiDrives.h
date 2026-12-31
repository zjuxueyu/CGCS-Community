#pragma once
#include "ai/AiToolRegistry.h"
#include "analysis/AnalysisTaskTypes.h"

namespace gt::ai::drives {
// Keep the agent representation at the boundary. The stored motor and cable
// commands are the same SI values consumed by the editor and native solver.
QJsonObject extendSchema(QJsonObject schema);
QJsonObject editSchema();
QJsonObject readSchema();
ToolResult read(const QJsonObject& request, const model::GuiModel& model, const analysis::AnalysisTask* task);
QString configure(const QJsonObject& parameters, const model::GuiModel& model,
                  const analysis::AnalysisTaskState& state, analysis::AnalysisTask& task, bool editing);
QJsonObject counts(const analysis::AnalysisTask& task);
bool hasCommands(const model::GuiModel& model, const analysis::DynamicAnalysisOptions& options);
bool sameSettings(const analysis::AnalysisTask& current, const analysis::AnalysisTask& revised);
} // namespace gt::ai::drives
