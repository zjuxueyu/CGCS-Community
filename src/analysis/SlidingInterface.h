#pragma once

#include "analysis/AnalysisTaskTypes.h"

namespace gt::analysis::sliding {

QJsonObject defaults(const QString& preset);
QJsonObject profile(const QJsonObject& config);
AnalysisTask build(const QJsonObject& config, model::GuiModel& model);
DynamicAnalysisResult cycle(const SolverTables& tables, const DynamicAnalysisOptions& options);
QJsonObject results(const AnalysisTask& task);

} // namespace gt::analysis::sliding
