#pragma once

#include <QDialog>
#include <QJsonObject>

#include <memory>

#include "templates/StringTrussTemplateService.h"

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

class StringTrussTemplateDialog : public QDialog {
    Q_OBJECT

public:
    explicit StringTrussTemplateDialog(QWidget* parent = nullptr);

    void setOptions(const gt::templates::StringTrussTemplateOptions& options);
    gt::templates::StringTrussTemplateOptions options() const;

private:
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

    struct LineMaterialEditors {
        gt::ui::UnitValueWidget* elasticModulus = nullptr;
        gt::ui::UnitValueWidget* area = nullptr;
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
    void updateControlState();
    void schedulePreviewRefresh();
    void refreshPreview();
    void chooseBeamSection(BeamMaterialEditors* editors);
    void chooseLineSection(LineMaterialEditors* editors);
    static void updateSectionLabel(QLabel* label, const QString& sectionLibraryKind, const QString& sectionName);
    int estimatedNodeCount() const;

    QLineEdit* nameEdit_ = nullptr;
    QComboBox* sectionShapeCombo_ = nullptr;
    QComboBox* cableLayoutCombo_ = nullptr;
    gt::ui::UnitValueWidget* spanEdit_ = nullptr;
    QSpinBox* divisionsSpin_ = nullptr;
    gt::ui::UnitValueWidget* archRiseEdit_ = nullptr;
    gt::ui::UnitValueWidget* trussDepthEdit_ = nullptr;
    gt::ui::UnitValueWidget* endTrussDepthEdit_ = nullptr;
    gt::ui::UnitValueWidget* trussWidthEdit_ = nullptr;
    gt::ui::UnitValueWidget* cableSagEdit_ = nullptr;
    gt::ui::UnitValueWidget* supportHeightEdit_ = nullptr;
    QSpinBox* strutIntervalSpin_ = nullptr;
    QComboBox* strutStyleCombo_ = nullptr;
    QSpinBox* vStrutSpanPanelsSpin_ = nullptr;
    QCheckBox* includeFramesCheck_ = nullptr;
    QCheckBox* includeDiagonalsCheck_ = nullptr;

    QSpinBox* trussCountSpin_ = nullptr;
    gt::ui::UnitValueWidget* trussSpacingEdit_ = nullptr;
    QCheckBox* includeLongitudinalTiesCheck_ = nullptr;
    QCheckBox* includeLowerTiesCheck_ = nullptr;
    QComboBox* roofBracingModeCombo_ = nullptr;
    QCheckBox* includeSupportsCheck_ = nullptr;
    QComboBox* supportModeCombo_ = nullptr;

    QComboBox* cableContinuityCombo_ = nullptr;
    QComboBox* cableAnalysisTypeCombo_ = nullptr;
    QLabel* cablePrestressLabel_ = nullptr;
    gt::ui::UnitValueWidget* cablePrestressEdit_ = nullptr;
    LineMaterialEditors cableEditors_;
    LineMaterialEditors strutEditors_;
    BeamMaterialEditors chordEditors_;
    BeamMaterialEditors webEditors_;

    QLabel* previewInfoLabel_ = nullptr;
    SceneViewportWidget* previewViewport_ = nullptr;
    QTimer* previewTimer_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    std::unique_ptr<gt::model::GuiModel> previewModel_;
};
