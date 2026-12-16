#pragma once

#include <QDialog>

#include <memory>

#include "templates/CableNetTemplateService.h"

class RingBeamOptionGroup;
class QCheckBox;
class QGroupBox;
class QComboBox;
class QDialogButtonBox;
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

class CableNetTemplateDialog : public QDialog {
    Q_OBJECT

public:
    explicit CableNetTemplateDialog(QWidget* parent = nullptr);

    void setOptions(const gt::templates::CableNetTemplateOptions& options);
    gt::templates::CableNetTemplateOptions options() const;

private:
    void buildUi();
    void connectPreviewInputs();
    void updateControlState();
    void schedulePreviewRefresh();
    void refreshPreview();
    void chooseCarryingSection();
    void chooseStabilizingSection();
    void updateSectionLabels();
    int estimatedNodeCount() const;

    QLineEdit* nameEdit_ = nullptr;
    QComboBox* boundaryShapeCombo_ = nullptr;
    gt::ui::UnitValueWidget* spanXEdit_ = nullptr;
    gt::ui::UnitValueWidget* spanYEdit_ = nullptr;
    QSpinBox* divisionsXSpin_ = nullptr;
    QSpinBox* divisionsYSpin_ = nullptr;
    gt::ui::UnitValueWidget* riseXEdit_ = nullptr;
    gt::ui::UnitValueWidget* sagYEdit_ = nullptr;
    QComboBox* equilibriumModeCombo_ = nullptr;
    gt::ui::UnitValueWidget* maxCableForceEdit_ = nullptr;
    gt::ui::UnitValueWidget* initialForceEdit_ = nullptr;
    gt::ui::UnitValueWidget* carryingForceEdit_ = nullptr;
    gt::ui::UnitValueWidget* stabilizingForceEdit_ = nullptr;
    gt::ui::UnitValueWidget* carryingElasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* carryingAreaEdit_ = nullptr;
    gt::ui::UnitValueWidget* carryingDensityEdit_ = nullptr;
    QPushButton* carryingSectionButton_ = nullptr;
    QLabel* carryingSectionLabel_ = nullptr;
    gt::ui::UnitValueWidget* stabilizingElasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* stabilizingAreaEdit_ = nullptr;
    gt::ui::UnitValueWidget* stabilizingDensityEdit_ = nullptr;
    QPushButton* stabilizingSectionButton_ = nullptr;
    QLabel* stabilizingSectionLabel_ = nullptr;
    QCheckBox* includeSupportsCheck_ = nullptr;
    QComboBox* supportModeCombo_ = nullptr;
    RingBeamOptionGroup* ringBeamGroup_ = nullptr;
    QGroupBox* ringBeamGroupBox_ = nullptr;
    QLabel* previewInfoLabel_ = nullptr;
    SceneViewportWidget* previewViewport_ = nullptr;
    QTimer* previewTimer_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    QString carryingSectionLibraryKind_;
    QString carryingSectionName_;
    QJsonObject carryingSectionParameters_;
    QString stabilizingSectionLibraryKind_;
    QString stabilizingSectionName_;
    QJsonObject stabilizingSectionParameters_;
    std::unique_ptr<gt::model::GuiModel> previewModel_;
};
