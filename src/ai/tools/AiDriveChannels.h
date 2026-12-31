#pragma once

#include <QJsonObject>

namespace gt::model { class GuiModel; }
namespace gt::analysis { struct DynamicAnalysisOptions; }

namespace gt::ai::drives::channels {

void extend(QJsonObject& fields);
void apply(const QJsonObject& p, const model::GuiModel& model, analysis::DynamicAnalysisOptions& options);
void describe(QJsonObject& data, const model::GuiModel& model, const analysis::DynamicAnalysisOptions& options,
              const QJsonObject& request);

} // namespace gt::ai::drives::channels
