#pragma once

#include <QDialog>

#include <memory>

#include "templates/CableTrussTemplateService.h"

class RingBeamOptionGroup;
class QCheckBox;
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

class CableTrussTemplateDialog : public QDialog {
    Q_OBJECT

public:
    explicit CableTrussTemplateDialog(QWidget* parent = nullptr);

    void setOptions(const gt::templates::CableTrussTemplateOptions& options);
    gt::templates::CableTrussTemplateOptions options() const;

private:
    void buildUi();
    void connectPreviewInputs();
    void updateControlState();
    void schedulePreviewRefresh();
    void refreshPreview();
    void chooseCableSection();
    void chooseStrutSection();
    void updateSectionLabels();
    int estimatedNodeCount() const;

    QLineEdit* nameEdit_ = nullptr;
    gt::ui::UnitValueWidget* outerSemiAxisXEdit_ = nullptr;
    gt::ui::UnitValueWidget* outerSemiAxisYEdit_ = nullptr;
    gt::ui::UnitValueWidget* innerSemiAxisXEdit_ = nullptr;
    gt::ui::UnitValueWidget* innerSemiAxisYEdit_ = nullptr;
    QSpinBox* sectorCountSpin_ = nullptr;
    QSpinBox* radialDivisionsSpin_ = nullptr;
    gt::ui::UnitValueWidget* innerRingDepthEdit_ = nullptr;
    gt::ui::UnitValueWidget* outerRingHeightEdit_ = nullptr;
    gt::ui::UnitValueWidget* innerRingHeightEdit_ = nullptr;
    gt::ui::UnitValueWidget* saddleHeightEdit_ = nullptr;
    gt::ui::UnitValueWidget* upperSagEdit_ = nullptr;
    gt::ui::UnitValueWidget* lowerSagEdit_ = nullptr;
    QComboBox* equilibriumModeCombo_ = nullptr;
    gt::ui::UnitValueWidget* maxCableForceEdit_ = nullptr;
    gt::ui::UnitValueWidget* initialForceEdit_ = nullptr;
    gt::ui::UnitValueWidget* upperRadialForceEdit_ = nullptr;
    gt::ui::UnitValueWidget* lowerRadialForceEdit_ = nullptr;
    gt::ui::UnitValueWidget* ringCableForceEdit_ = nullptr;
    gt::ui::UnitValueWidget* cableElasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* cableAreaEdit_ = nullptr;
    gt::ui::UnitValueWidget* cableDensityEdit_ = nullptr;
    QPushButton* cableSectionButton_ = nullptr;
    QLabel* cableSectionLabel_ = nullptr;
    gt::ui::UnitValueWidget* strutElasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* strutAreaEdit_ = nullptr;
    gt::ui::UnitValueWidget* strutDensityEdit_ = nullptr;
    QPushButton* strutSectionButton_ = nullptr;
    QLabel* strutSectionLabel_ = nullptr;
    QCheckBox* includeSupportsCheck_ = nullptr;
    QComboBox* supportModeCombo_ = nullptr;
    RingBeamOptionGroup* ringBeamGroup_ = nullptr;
    QLabel* previewInfoLabel_ = nullptr;
    SceneViewportWidget* previewViewport_ = nullptr;
    QTimer* previewTimer_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    QString cableSectionLibraryKind_;
    QString cableSectionName_;
    QJsonObject cableSectionParameters_;
    QString strutSectionLibraryKind_;
    QString strutSectionName_;
    QJsonObject strutSectionParameters_;
    std::unique_ptr<gt::model::GuiModel> previewModel_;
};
