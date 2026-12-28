#pragma once

#include <QPolygonF>
#include <QJsonObject>
#include <QString>
#include <functional>

class QImage;
class QTreeWidget;
class QWidget;
namespace gt::analysis { struct AnalysisTask; }

namespace gt::ui {

// Slots correspond to the original result vector, including invalid frames.
// No lookup by X: loading and unloading often pass through the same displacement.
struct PlaybackCurve {
    QString title, xLabel, yLabel;
    QPolygonF points;
    QPolygonF reference; // optional motor command
    QString alternateLabel;
    QVector<double> alternateX; // optional time/step axis for force–displacement
    QPointF sample(int index, double fraction = 0.) const;
    static QPointF missing();
    static bool valid(QPointF point);
};

PlaybackCurve overviewCurve(const analysis::AnalysisTask& task);
PlaybackCurve forcePlaybackCurve(const analysis::AnalysisTask& task, const QJsonObject& result, QString title = {});
bool swapPlaybackAxis(PlaybackCurve& curve);
QJsonObject playbackCurveState(QWidget* panel);
// Non-draggable chart for a results dialog. The same curve can be pinned to playback.
struct PlaybackPreview {
    QWidget* widget;
    std::function<void(PlaybackCurve)> setCurve;
    std::function<void(int)> setFrame;
};
PlaybackPreview createPlaybackPreview(QWidget* parent);
void hidePlaybackCurve(QWidget* panel);
enum class CurveSelection { Overview, Response, Internal, ForceDisplacement };
void syncPlaybackCurve(QWidget* panel, const analysis::AnalysisTask* task, int frame, double fraction,
                       const std::function<void(CurveSelection)>& choose);
void pinPlaybackCurve(QWidget* panel, QTreeWidget* tree, int taskId, PlaybackCurve curve);
void paintPlaybackCurve(QWidget* panel, QImage& image);

} // namespace gt::ui
