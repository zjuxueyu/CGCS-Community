#pragma once
#include <QJsonObject>
#include <functional>
class QWidget;
namespace gt::ui {
using SaveRobotState = std::function<void(const QJsonObject &)>;
void showRobotWorkbench(QWidget *parent, const QJsonObject &state = {}, SaveRobotState save = {});

namespace robots {
// The editor and solver share SI coordinates and the same joint ordering.
QJsonObject preview(const QJsonObject &spec);
bool editModel(QWidget *parent, QByteArray &xml, bool floating);
bool editDrives(QWidget *parent, QJsonObject &spec, bool preset);
QWidget *resultsView(const QJsonObject &result, QWidget *parent);
}
}
