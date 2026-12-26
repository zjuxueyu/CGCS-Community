#pragma once

#include <functional>
#include <QDialog>
#include <QImage>
#include <QSize>
#include "SceneViewportWidget.h"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QRadioButton;
class QSlider;
class QSpinBox;
class QTableWidget;

struct ViewportExportSettings {
    struct CameraKey {
        double progress;
        SceneViewportWidget::CameraState pose;
    };
    SceneViewportWidget::DisplayStyle displayStyle;
    QSize outputSize = QSize(1920, 1080);
    int fps = 8;
    bool transparent = false;
    bool highQuality = false;
    bool motionBlur = false;
    int follow = 0; // -1 = structure centroid, 0 = fixed, otherwise GeneralizedNode id
    SceneViewportWidget::CameraState camera;
    QVector<CameraKey> keys;
    SceneViewportWidget::CameraState cameraAt(double progress) const;
};

class ViewportExportDialog : public QDialog {
public:
    using Preview = std::function<QImage(const ViewportExportSettings&, const QSize&, double)>;
    ViewportExportDialog(const SceneViewportWidget& viewport, bool movie, Preview preview,
                         QWidget* parent = nullptr, double duration = 0., int resultCount = 0);
    ViewportExportSettings settings() const;

private:
    void updatePreview();
    void updateColorButton();
    void addKey(double progress, const SceneViewportWidget::CameraState& pose);
    ViewportExportSettings initial_;
    Preview preview_;
    QComboBox* sizeCombo_ = nullptr;
    QDoubleSpinBox* widthScaleSpin_ = nullptr;
    QRadioButton* gradientRadio_ = nullptr;
    QRadioButton* solidRadio_ = nullptr;
    QPushButton* colorButton_ = nullptr;
    QSpinBox* fpsSpin_ = nullptr;
    QLabel* previewLabel_ = nullptr;
    QLabel* previewInfoLabel_ = nullptr;
    QCheckBox* transparent_ = nullptr;
    QCheckBox* quality_ = nullptr;
    QCheckBox* blur_ = nullptr;
    QCheckBox* useKeys_ = nullptr;
    QComboBox* follow_ = nullptr;
    QTableWidget* keys_ = nullptr;
    QSlider* scrub_ = nullptr;
    QColor selectedColor_;
};
