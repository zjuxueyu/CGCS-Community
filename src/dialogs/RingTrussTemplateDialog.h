#pragma once

#include <QDialog>

#include <memory>

#include "templates/RingTrussTemplateService.h"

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

class RingTrussTemplateDialog : public QDialog {
    Q_OBJECT

public:
    explicit RingTrussTemplateDialog(QWidget* parent = nullptr);

    void setOptions(const gt::templates::RingTrussTemplateOptions& options);
    gt::templates::RingTrussTemplateOptions options() const;

private:
    void buildUi();
    void connectPreviewInputs();
    void updateControlState();
    void schedulePreviewRefresh();
    void refreshPreview();
    void chooseSection();
    void updateSectionLabel();
    int estimatedNodeCount() const;

    QLineEdit* nameEdit_ = nullptr;
    QComboBox* sectionShapeCombo_ = nullptr;
    gt::ui::UnitValueWidget* semiAxisXEdit_ = nullptr;
    gt::ui::UnitValueWidget* semiAxisYEdit_ = nullptr;
    QSpinBox* segmentCountSpin_ = nullptr;
    gt::ui::UnitValueWidget* widthEdit_ = nullptr;
    gt::ui::UnitValueWidget* heightEdit_ = nullptr;
    gt::ui::UnitValueWidget* centerHeightEdit_ = nullptr;
    gt::ui::UnitValueWidget* saddleHeightEdit_ = nullptr;
    QCheckBox* includeFramesCheck_ = nullptr;
    QCheckBox* includeDiagonalsCheck_ = nullptr;
    gt::ui::UnitValueWidget* elasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* areaEdit_ = nullptr;
    gt::ui::UnitValueWidget* inertiaYEdit_ = nullptr;
    gt::ui::UnitValueWidget* inertiaZEdit_ = nullptr;
    gt::ui::UnitValueWidget* torsionConstantEdit_ = nullptr;
    gt::ui::UnitValueWidget* densityEdit_ = nullptr;
    QPushButton* sectionButton_ = nullptr;
    QLabel* sectionLabel_ = nullptr;
    QCheckBox* includeSupportsCheck_ = nullptr;
    QComboBox* supportModeCombo_ = nullptr;
    QLabel* previewInfoLabel_ = nullptr;
    SceneViewportWidget* previewViewport_ = nullptr;
    QTimer* previewTimer_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    QString sectionLibraryKind_;
    QString sectionName_;
    QJsonObject sectionParameters_;
    std::unique_ptr<gt::model::GuiModel> previewModel_;
};
