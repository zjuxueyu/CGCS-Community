#pragma once

#include <QDialog>

#include <memory>

#include "templates/InflatableCapsuleTemplateService.h"

class QCheckBox;
class QComboBox;
class QDialogButtonBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;
class QTimer;
class SceneViewportWidget;

namespace gt::model {
class GuiModel;
}

namespace gt::ui {
class UnitValueWidget;
}

class InflatableCapsuleTemplateDialog : public QDialog {
    Q_OBJECT

public:
    explicit InflatableCapsuleTemplateDialog(QWidget* parent = nullptr);

    void setOptions(const gt::templates::InflatableCapsuleTemplateOptions& options);
    gt::templates::InflatableCapsuleTemplateOptions options() const;

private:
    void buildUi();
    void connectPreviewInputs();
    void updateControlState();
    void schedulePreviewRefresh();
    void refreshPreview();
    void chooseCableSection();
    void updateSectionLabel();
    int estimatedNodeCount() const;

    QLineEdit* nameEdit_ = nullptr;
    QCheckBox* halfCapsuleCheck_ = nullptr;
    gt::ui::UnitValueWidget* lengthEdit_ = nullptr;
    gt::ui::UnitValueWidget* radiusEdit_ = nullptr;
    gt::ui::UnitValueWidget* cylinderLengthEdit_ = nullptr;
    QComboBox* meshModeCombo_ = nullptr;
    QComboBox* meshDensityCombo_ = nullptr;
    gt::ui::UnitValueWidget* targetMeshLengthEdit_ = nullptr;
    QSpinBox* targetMembraneElementCountSpin_ = nullptr;
    QSpinBox* axialDivisionsSpin_ = nullptr;
    QSpinBox* capDivisionsSpin_ = nullptr;
    QSpinBox* circumferentialDivisionsSpin_ = nullptr;
    QCheckBox* cutAwareCapMeshCheck_ = nullptr;
    QSpinBox* capSectorCountSpin_ = nullptr;
    gt::ui::UnitValueWidget* membraneElasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* membraneThicknessEdit_ = nullptr;
    QDoubleSpinBox* membranePoissonRatioSpin_ = nullptr;
    gt::ui::UnitValueWidget* membraneDensityEdit_ = nullptr;
    QCheckBox* createInflationLoadCheck_ = nullptr;
    QComboBox* pressureModeCombo_ = nullptr;
    QDoubleSpinBox* initialGaugePressureSpin_ = nullptr;
    QDoubleSpinBox* externalPressureSpin_ = nullptr;
    QDoubleSpinBox* gasTemperatureSpin_ = nullptr;
    QCheckBox* reversePressureDirectionCheck_ = nullptr;
    QCheckBox* includeSupportsCheck_ = nullptr;
    QComboBox* supportModeCombo_ = nullptr;
    QCheckBox* includeHoopCablesCheck_ = nullptr;
    QCheckBox* includeLongitudinalCablesCheck_ = nullptr;
    QCheckBox* includeHelicalCablesCheck_ = nullptr;
    QCheckBox* continuousCablesCheck_ = nullptr;
    QCheckBox* geodesicCablesCheck_ = nullptr;
    QCheckBox* alignMeshToCablesCheck_ = nullptr;
    QSpinBox* hoopCableEverySpin_ = nullptr;
    QSpinBox* longitudinalCableCountSpin_ = nullptr;
    QSpinBox* helicalCableCountSpin_ = nullptr;
    QSpinBox* helicalPitchRingsSpin_ = nullptr;
    gt::ui::UnitValueWidget* cableForceEdit_ = nullptr;
    gt::ui::UnitValueWidget* cableElasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* cableAreaEdit_ = nullptr;
    gt::ui::UnitValueWidget* cableDensityEdit_ = nullptr;
    QPushButton* cableSectionButton_ = nullptr;
    QLabel* cableSectionLabel_ = nullptr;
    QLabel* previewInfoLabel_ = nullptr;
    SceneViewportWidget* previewViewport_ = nullptr;
    QTimer* previewTimer_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    QString cableSectionLibraryKind_;
    QString cableSectionName_;
    QJsonObject cableSectionParameters_;
    std::unique_ptr<gt::model::GuiModel> previewModel_;
};
