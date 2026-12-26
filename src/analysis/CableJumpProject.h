#pragma once
#include <QJsonObject>
#include <QStringList>
#include <atomic>

namespace gt::model { class GuiModel; }
namespace gt::analysis {
struct AnalysisTask;
int runCableJumpProject(const QStringList& args);
int runMotorProject(const QStringList& args);
// Only the selected task command is changed, after a successful search.
// The caller runs the final full-length solve with the updated options.
QString optimizeMotorDrive(const gt::model::GuiModel &model, AnalysisTask &task,
                           const QJsonObject &request, double &scale, std::atomic_bool *cancel = nullptr);
}
