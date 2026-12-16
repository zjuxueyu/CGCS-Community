#pragma once

#include <QDialog>
#include <QPoint>
#include <QRectF>
#include <QVector3D>
#include <array>
#include <vector>

#include "model/StlAnchorService.h"

class QListWidget;
class QListWidgetItem;
class QLabel;
class QWidget;

class StlAnchorImportDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        bool confirmed = false;
        std::vector<QVector3D> anchorPoints;
        std::vector<QVector3D> candidatePoints;
        std::vector<bool> selectedMask;
        std::vector<QVector3D> meshVertices;
        std::vector<std::array<int, 3>> meshFaces;
    };

    explicit StlAnchorImportDialog(const gt::model::StlImportData& importData,
                                   QWidget* parent = nullptr);

    Result result() const;

private:
    class PreviewWidget;

    friend class PreviewWidget;

    struct PreviewCameraState {
        float yawDeg = -35.0f;
        float pitchDeg = 22.0f;
        float zoomScale = 1.0f;
    };

    void refreshCandidateList();
    void refreshSummary();
    void toggleCandidate(int index);
    QRectF previewSafeRect() const;
    QPointF projectPoint(const QVector3D& point, const QRectF& viewRect, float scale, const QVector3D& center) const;
    void computePreviewBounds(QVector3D& minPoint, QVector3D& maxPoint, bool& hasPoints) const;
    int resolveClickedCandidateIndex(const QPoint& pos) const;
    QVector3D applyPreviewRotation(const QVector3D& point, const QVector3D& center) const;

    gt::model::StlImportData importData_;
    PreviewCameraState previewCamera_;
    QListWidget* candidateList_ = nullptr;
    QLabel* summaryLabel_ = nullptr;
    PreviewWidget* previewWidget_ = nullptr;
};
