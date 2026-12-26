#pragma once
#include <QJsonObject>
#include <QStringList>
#include <functional>
class QWidget;
namespace gt::ui {
using SaveRobotState = std::function<void(const QJsonObject &)>;
void showRobotWorkbench(QWidget *parent, const QJsonObject &state = {}, SaveRobotState save = {});

namespace robots {
// Saved scenario records take priority. Unsaved go2 / flip need an embedded
// model and cannot be loaded from a path. Throws std::runtime_error on failure.
QStringList driveScenarios();
QJsonObject driveRecord(const QJsonObject &state, const QString &scenario);
// The editor and solver share SI coordinates and the same joint ordering.
QJsonObject preview(const QJsonObject &spec);
bool editModel(QWidget *parent, QByteArray &xml, bool floating);
bool editDrives(QWidget *parent, QJsonObject &spec, bool preset);
QWidget *resultsView(const QJsonObject &result, QWidget *parent);
}
}
