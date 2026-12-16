#pragma once

#include <QDialog>

#include <memory>

#include "templates/SpaceFrameTemplateService.h"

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

class SpaceFrameTemplateDialog : public QDialog {
    Q_OBJECT

public:
    explicit SpaceFrameTemplateDialog(QWidget* parent = nullptr);

    void setOptions(const gt::templates::SpaceFrameTemplateOptions& options);
    gt::templates::SpaceFrameTemplateOptions options() const;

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
    QComboBox* kindCombo_ = nullptr;
    gt::ui::UnitValueWidget* spanXEdit_ = nullptr;
    gt::ui::UnitValueWidget* spanYEdit_ = nullptr;
    QSpinBox* divisionsXSpin_ = nullptr;
    QSpinBox* divisionsYSpin_ = nullptr;
    gt::ui::UnitValueWidget* depthEdit_ = nullptr;
    gt::ui::UnitValueWidget* riseEdit_ = nullptr;
    gt::ui::UnitValueWidget* radiusEdit_ = nullptr;
    QCheckBox* doubleLayerCheck_ = nullptr;
    QComboBox* denseGridLayerCombo_ = nullptr;
    QCheckBox* includeDiagonalsCheck_ = nullptr;
    QCheckBox* includeSupportsCheck_ = nullptr;
    QComboBox* supportModeCombo_ = nullptr;
    gt::ui::UnitValueWidget* elasticModulusEdit_ = nullptr;
    gt::ui::UnitValueWidget* areaEdit_ = nullptr;
    gt::ui::UnitValueWidget* inertiaYEdit_ = nullptr;
    gt::ui::UnitValueWidget* inertiaZEdit_ = nullptr;
    gt::ui::UnitValueWidget* torsionEdit_ = nullptr;
    gt::ui::UnitValueWidget* densityEdit_ = nullptr;
    QDoubleSpinBox* poissonRatioSpin_ = nullptr;
    QPushButton* sectionButton_ = nullptr;
    QLabel* sectionLabel_ = nullptr;
    QLabel* previewInfoLabel_ = nullptr;
    SceneViewportWidget* previewViewport_ = nullptr;
    QTimer* previewTimer_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    QString sectionLibraryKind_;
    QString sectionName_;
    QJsonObject sectionParameters_;
    std::unique_ptr<gt::model::GuiModel> previewModel_;
};
