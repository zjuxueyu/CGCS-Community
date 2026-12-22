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
} // namespace gt::analysis
