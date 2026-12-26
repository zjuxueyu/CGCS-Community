#pragma once
#include <QJsonObject>
#include <QStringList>

namespace gt::analysis {
struct ArticulatedResult {
    QJsonObject summary;
    QJsonObject playback;
    QByteArray samples;
};
int runRobotAnalysis(const QStringList &arguments);
// Parse and validate a workbench scenario and report its joint indices and
// effective parameter vector without stepping the simulation.
QJsonObject inspectArticulatedDrives(const QJsonObject &spec);
} // namespace gt::analysis
