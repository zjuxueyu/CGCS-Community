#pragma once

#include <QDialog>

#include <memory>

#include "templates/CurveGridFrameTemplateService.h"

class QCheckBox;
class QComboBox;
class QDialogButtonBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QSpinBox;
class QTableWidget;
class QTimer;
class SceneViewportWidget;

namespace gt::model {
class GuiModel;
}

namespace gt::ui {
class UnitValueWidget;
}

class CurveGridFrameTemplateDialog : public QDialog {
    Q_OBJECT

public:
    explicit CurveGridFrameTemplateDialog(QWidget* parent = nullptr);

    void setOptions(const gt::templates::CurveGridFrameTemplateOptions& options);
    gt::templates::CurveGridFrameTemplateOptions options() const;

private:
    void buildUi();
    void connectPreviewInputs();
    void updateControlState();
    void schedulePreviewRefresh();
    void refreshPreview();
    void chooseSection();
    void updateSectionLabel();
    void addCurvePoint(const QVector3D& point);
    void removeSelectedCurvePoints();
    void resetStraightCurve();
    void resetArchCurve();
    std::vector<QVector3D> curvePoints() const;
    int estimatedNodeCount() const;

    QLineEdit* nameEdit_ = nullptr;
    QComboBox* fitModeCombo_ = nullptr;
    QTableWidget* curvePointTable_ = nullptr;
    QPushButton* addPointButton_ = nullptr;
    QPushButton* removePointButton_ = nullptr;
    QPushButton* straightButton_ = nullptr;
    QPushButton* archButton_ = nullptr;
    gt::ui::UnitValueWidget* widthEdit_ = nullptr;
    QSpinBox* widthDivisionsSpin_ = nullptr;
    QSpinBox* curveDivisionsSpin_ = nullptr;
    gt::ui::UnitValueWidget* targetCurveGridLengthEdit_ = nullptr;
    gt::ui::UnitValueWidget* depthEdit_ = nullptr;
    QDoubleSpinBox* widthDirectionXSpin_ = nullptr;
    QDoubleSpinBox* widthDirectionYSpin_ = nullptr;
    QDoubleSpinBox* widthDirectionZSpin_ = nullptr;
    QDoubleSpinBox* layerOffsetXSpin_ = nullptr;
    QDoubleSpinBox* layerOffsetYSpin_ = nullptr;
    QDoubleSpinBox* layerOffsetZSpin_ = nullptr;
    QCheckBox* centerWidthCheck_ = nullptr;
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
