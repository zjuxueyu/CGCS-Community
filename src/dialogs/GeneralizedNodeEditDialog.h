#pragma once

#include <QDialog>
#include <QVector3D>

class QComboBox;
class QDoubleSpinBox;
class QLabel;

namespace gt::ui {
class UnitValueWidget;
}

class GeneralizedNodeEditDialog : public QDialog {
    Q_OBJECT

public:
    enum class EditMode {
        Rotate,
        Scale,
        Mass,
        Density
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
    void setDialogTitles(const QString& windowTitle, const QString& headline, const QString& hint = QString());

private:
    void updateUiState();

    bool batchMode_ = false;
    QComboBox* modeCombo_ = nullptr;
    QComboBox* axisCombo_ = nullptr;
    QDoubleSpinBox* angleSpin_ = nullptr;
    QComboBox* directionCombo_ = nullptr;
    QDoubleSpinBox* scaleSpin_ = nullptr;
    gt::ui::UnitValueWidget* massSpin_ = nullptr;
    gt::ui::UnitValueWidget* densitySpin_ = nullptr;
    QLabel* titleLabel_ = nullptr;
};
