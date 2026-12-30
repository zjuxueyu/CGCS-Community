#pragma once

#include <QDialog>
#include <QVector3D>
#include "rendering/AssetAppearance.h"

#include <optional>

namespace gt::model { class GuiModel; }
class QFormLayout;
class QToolButton;

class QComboBox;
class QDoubleSpinBox;
class QLabel;

namespace gt::ui {
class UnitValueWidget;
}

// The inspector commits one change at a time. The node dialog stages the
// same changes locally until accepted, including mixed multi-selections.
class BodyAppearanceEditor final : public QWidget {
    Q_OBJECT
public:
    explicit BodyAppearanceEditor(QWidget* parent = nullptr);
    bool setBodies(const gt::model::GuiModel& model, const QVector<int>& ids);
    const QVector<int>& bodyIds() const { return ids_; }
    gt::rendering::AssetAppearance edited(gt::rendering::AssetAppearance original) const;

signals:
    void editedByUser();

private:
    void updateControls();
    QVector<int> ids_;
    QVector<gt::rendering::AssetAppearance> originals_;
    std::optional<QString> material_;
    std::optional<QColor> color_;
    QComboBox* materialCombo_ = nullptr;
    QPushButton* colorButton_ = nullptr;
    QToolButton* resetButton_ = nullptr;
};

class GeneralizedNodeEditDialog : public QDialog {
    Q_OBJECT

public:
    enum class EditMode {
        Rotate,
        Scale,
        Mass,
        Density,
        Appearance
    };

    struct Result {
        EditMode mode = EditMode::Rotate;
        QString axisName;
        QString directionName;
        double angleDeg = 30.0;
        double scaleFactor = 1.2;
        double massValue = 0.0;
        double densityValue = 0.0;
    };

    explicit GeneralizedNodeEditDialog(const QString& nodeName,
                                       float currentMass,
                                       double currentDensity,
                                       QWidget* parent = nullptr,
                                       bool batchMode = false);

    Result result() const;
    void setBodies(const gt::model::GuiModel& model, const QVector<int>& ids);
    const BodyAppearanceEditor& appearanceEditor() const { return *appearance_; }
    void setDialogTitles(const QString& windowTitle, const QString& headline, const QString& hint = QString());

private:
    void updateUiState();

    bool batchMode_ = false;
    BodyAppearanceEditor* appearance_ = nullptr;
    QFormLayout* form_ = nullptr;
    QComboBox* modeCombo_ = nullptr;
    QComboBox* axisCombo_ = nullptr;
    QDoubleSpinBox* angleSpin_ = nullptr;
    QComboBox* directionCombo_ = nullptr;
    QDoubleSpinBox* scaleSpin_ = nullptr;
    gt::ui::UnitValueWidget* massSpin_ = nullptr;
    gt::ui::UnitValueWidget* densitySpin_ = nullptr;
    QLabel* titleLabel_ = nullptr;
};
