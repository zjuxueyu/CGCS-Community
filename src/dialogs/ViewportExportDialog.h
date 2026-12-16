#pragma once

#include <functional>

#include <QColor>
#include <QDialog>
#include <QImage>
#include <QSize>

#include "SceneViewportWidget.h"

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QRadioButton;
class QSpinBox;
class QWidget;

struct ViewportExportSettings {
    SceneViewportWidget::DisplayStyle displayStyle;
    QSize outputSize = QSize(1920, 1080);
    int fps = 8;
};

class ViewportExportDialog : public QDialog {
public:
    explicit ViewportExportDialog(
        const SceneViewportWidget::DisplayStyle& currentStyle,
        bool gifMode,
        const std::function<QImage(const SceneViewportWidget::DisplayStyle&, const QSize&)>& previewProvider,
        QWidget* parent = nullptr,
        bool realtimePaced = false);

    ViewportExportSettings settings(const QSize& fallbackSize) const;

private:
    void updatePreview();
    void updateColorButton();

    bool gifMode_ = false;
    bool realtimePaced_ = false;
    ViewportExportSettings settings_;
    QComboBox* sizeCombo_ = nullptr;
    QDoubleSpinBox* widthScaleSpin_ = nullptr;
    QRadioButton* gradientRadio_ = nullptr;
    QRadioButton* solidRadio_ = nullptr;
    QPushButton* colorButton_ = nullptr;
    QSpinBox* fpsSpin_ = nullptr;
    QLabel* previewLabel_ = nullptr;
    QLabel* previewInfoLabel_ = nullptr;
    QColor selectedColor_;
    std::function<QImage(const SceneViewportWidget::DisplayStyle&, const QSize&)> previewProvider_;
};
