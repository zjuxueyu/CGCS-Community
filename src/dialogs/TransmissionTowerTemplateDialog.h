#pragma once

#include <QDialog>
#include <QJsonObject>

#include <memory>

#include "templates/TransmissionTowerTemplateService.h"

class QCheckBox;
class QComboBox;
class QDialogButtonBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;
class QTimer;
class QWidget;
class SceneViewportWidget;

namespace gt::model {
class GuiModel;
}

namespace gt::ui {
class UnitValueWidget;
}

class TransmissionTowerTemplateDialog : public QDialog {
    Q_OBJECT

public:
    explicit TransmissionTowerTemplateDialog(QWidget* parent = nullptr);

    void setOptions(const gt::templates::TransmissionTowerTemplateOptions& options);
    gt::templates::TransmissionTowerTemplateOptions options() const;

private:
    // 一组塔材（主材或辅材）的材料与截面输入。
    struct BeamMaterialEditors {
        gt::ui::UnitValueWidget* elasticModulus = nullptr;
        gt::ui::UnitValueWidget* area = nullptr;
        gt::ui::UnitValueWidget* inertiaY = nullptr;
        gt::ui::UnitValueWidget* inertiaZ = nullptr;
        gt::ui::UnitValueWidget* torsionConstant = nullptr;
        gt::ui::UnitValueWidget* density = nullptr;
        QPushButton* sectionButton = nullptr;
        QLabel* sectionLabel = nullptr;
        QString sectionLibraryKind;
        QString sectionName;
        QJsonObject sectionParameters;
    };

    void buildUi();
    QWidget* buildBeamMaterialGroup(const QString& title, QWidget* parent, BeamMaterialEditors* editors);
    void connectPreviewInputs();
    void applyTowerTypeDefaults();
    void updateTowerTypeLabels();
    void updateControlState();
    void schedulePreviewRefresh();
    void refreshPreview();
    void chooseSection(BeamMaterialEditors* editors);
    static void updateSectionLabel(BeamMaterialEditors* editors);
    int estimatedNodeCount() const;

    QLineEdit* nameEdit_ = nullptr;
    QComboBox* towerTypeCombo_ = nullptr;
    QSpinBox* towerCountSpin_ = nullptr;
    gt::ui::UnitValueWidget* spanLengthEdit_ = nullptr;
    gt::ui::UnitValueWidget* elevationStepEdit_ = nullptr;
    QComboBox* supportModeCombo_ = nullptr;

    gt::ui::UnitValueWidget* nominalHeightEdit_ = nullptr;
    gt::ui::UnitValueWidget* baseWidthEdit_ = nullptr;
    gt::ui::UnitValueWidget* waistWidthEdit_ = nullptr;
    gt::ui::UnitValueWidget* panelHeightEdit_ = nullptr;
    QComboBox* bracingCombo_ = nullptr;
    QLabel* crossarmLengthLabel_ = nullptr;
    gt::ui::UnitValueWidget* crossarmLengthEdit_ = nullptr;
    QLabel* headHeightLabel_ = nullptr;
    gt::ui::UnitValueWidget* headHeightEdit_ = nullptr;
    gt::ui::UnitValueWidget* crossarmDepthEdit_ = nullptr;
    gt::ui::UnitValueWidget* groundWireHeightEdit_ = nullptr;
    QPushButton* resetTypeDefaultsButton_ = nullptr;

    QCheckBox* includeConductorsCheck_ = nullptr;
    QCheckBox* includeGroundWiresCheck_ = nullptr;
    gt::ui::UnitValueWidget* cableSegmentLengthEdit_ = nullptr;
    QComboBox* cableAnalysisTypeCombo_ = nullptr;
    gt::ui::UnitValueWidget* conductorSagEdit_ = nullptr;
    gt::ui::UnitValueWidget* conductorTensionEdit_ = nullptr;
    gt::ui::UnitValueWidget* conductorElasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* conductorAreaEdit_ = nullptr;
    gt::ui::UnitValueWidget* conductorDensityEdit_ = nullptr;
    gt::ui::UnitValueWidget* groundWireSagEdit_ = nullptr;
    gt::ui::UnitValueWidget* groundWireTensionEdit_ = nullptr;
    gt::ui::UnitValueWidget* groundWireElasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* groundWireAreaEdit_ = nullptr;
    gt::ui::UnitValueWidget* groundWireDensityEdit_ = nullptr;

    gt::ui::UnitValueWidget* insulatorLengthEdit_ = nullptr;
    gt::ui::UnitValueWidget* insulatorElasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* insulatorAreaEdit_ = nullptr;
    gt::ui::UnitValueWidget* insulatorDensityEdit_ = nullptr;

    BeamMaterialEditors legEditors_;
    BeamMaterialEditors braceEditors_;

    QLabel* previewInfoLabel_ = nullptr;
    SceneViewportWidget* previewViewport_ = nullptr;
    QTimer* previewTimer_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    std::unique_ptr<gt::model::GuiModel> previewModel_;
};
