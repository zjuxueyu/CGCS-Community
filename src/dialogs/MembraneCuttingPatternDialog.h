#pragma once

#include <QDialog>
#include <QJsonObject>

#include <functional>
#include <memory>
#include <vector>

#include "model/MembraneCuttingPatternService.h"

class QComboBox;
class QCheckBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QTableWidget;
class MembranePatternPreviewWidget;

namespace gt::model {
class GuiModel;
}

class MembraneCuttingPatternDialog : public QDialog {
    Q_OBJECT

public:
    MembraneCuttingPatternDialog(const gt::model::GuiModel& guiModel,
                                 std::vector<int> membraneElementIds,
                                 const QJsonObject& savedSettings = QJsonObject(),
                                 QWidget* parent = nullptr);
    ~MembraneCuttingPatternDialog() override;

    bool hasCutBackDraftModel() const;
    std::unique_ptr<gt::model::GuiModel> takeCutBackDraftModel();
    const gt::model::MembraneCuttingCutBackModelSummary& cutBackDraftModelSummary() const;
    QJsonObject savedCuttingSettings() const;

signals:
    void cuttingSettingsStaged(const QJsonObject& settings);

private slots:
    void stageCuttingSettings();
    void refreshCuttingPreview();
    void regenerateCutLines();
    void generatePattern();
    void generateCutBackDraftModel();
    void handleRegionChanged(int index);
    void exportCsv();
    void exportDxf();
    void showDetailedResults();
    void handleInteractivePointPicked(int pointId);
    void handleLineSelectionChanged();
    void deleteSelectedLine();
    void copySelectedLine();
    void translateSelectedLine();
    void rotateSelectedLine();

private:
    struct MembraneRegion {
        QString name;
        std::vector<int> elementIds;
    };

    void buildUiV2();
    void buildRegions();
    std::vector<int> activeMembraneElementIds() const;
    void applyEstimatedParameters();
    void updateSummary();
    void clearGeneratedResult();
    void setStructuralCutLines(bool enabled);
    void refreshControlPoints();
    gt::model::MembraneCuttingInteractiveOptions currentInteractiveOptions() const;
    gt::model::MembraneCuttingPatternOptions currentOptions() const;
    void runDebugStep(gt::model::MembraneCuttingDebugStep step);
    void showResultPreview(const gt::model::MembraneCuttingPatternResult& result);
    void setStatusText(const QString& text, const QString& tooltip = QString());
    void updateWorkflowState();
    void handleLinePicked(int seedIndex);
    void refreshLineTable(const gt::model::MembraneCuttingInteractivePreview& preview);
    int selectedSeedIndex() const;
    bool applyTransformToSelected(double offsetDistance, double rotateDegrees, bool copyAsNew);
    void applySavedCuttingSettings(const QJsonObject& settings);
    QString geometryKey() const;
    void updatePartitionMode();
    // 在工作线程里跑耗时的纯计算（不得访问界面对象），期间界面照常重绘、屏蔽用户
    // 输入；超过约 0.4 s 才弹出忙碌提示。
    void runBusy(const QString& text, const std::function<void()>& work);
    void markCuttingSettingsModified();

    const gt::model::GuiModel& guiModel_;
    std::vector<int> membraneElementIds_;
    std::vector<MembraneRegion> regions_;
    std::vector<gt::model::MembraneCuttingManualLineSeed> manualLineSeeds_;
    // 与 manualLineSeeds_ 平行：该线是否来自自动分割物化。
    std::vector<bool> lineSeedAutoFlags_;
    bool lineListEdited_ = false;
    gt::model::MembraneCuttingPatternResult result_;
    std::unique_ptr<gt::model::GuiModel> cutBackDraftModel_;
    gt::model::MembraneCuttingCutBackModelSummary cutBackSummary_;
    bool hasGeneratedResult_ = false;
    bool cutLinePreviewValid_ = false;
    int selectedInteractivePointId_ = 0;
    int firstLightweightLineSeedIndex_ = 0;
    // 最近一次交互预览（含边界点与各线控制点的 uv），供取点解析 T 形分支端点用。
    gt::model::MembraneCuttingInteractivePreview lastInteractivePreview_;

    gt::model::MembraneCuttingInteractivePreviewCache interactivePreviewCache_;
    // 施工图（DXF）导出选项，随裁剪设置一起存入项目。
    QJsonObject drawingExportSettings_;
    QJsonObject settingsByRegion_;
    int previousRegion_ = 0;

    QLabel* sourceLabel_ = nullptr;
    QComboBox* regionCombo_ = nullptr;
    QCheckBox* partitionCheck_ = nullptr;
    QLabel* previewHint_ = nullptr;
    QComboBox* cuttingLineModeCombo_ = nullptr;
    QDoubleSpinBox* stripWidthSpin_ = nullptr;
    QCheckBox* seamCouplingRefinementCheck_ = nullptr;
    QDoubleSpinBox* directionAngleSpin_ = nullptr;
    QDoubleSpinBox* seamAllowanceSpin_ = nullptr;
    QDoubleSpinBox* relaxationSpin_ = nullptr;
    QSpinBox* boundaryPointCountSpin_ = nullptr;
    QSpinBox* linePointCountSpin_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QTableWidget* panelTable_ = nullptr;
    QTableWidget* lineTable_ = nullptr;
    QDoubleSpinBox* translateOffsetSpin_ = nullptr;
    QDoubleSpinBox* rotateAngleSpin_ = nullptr;
    QPushButton* deleteLineButton_ = nullptr;
    QPushButton* copyLineButton_ = nullptr;
    QPushButton* translateLineButton_ = nullptr;
    QPushButton* rotateLineButton_ = nullptr;
    MembranePatternPreviewWidget* previewWidget_ = nullptr;
    QPushButton* divideButton_ = nullptr;
    QPushButton* debugResultsButton_ = nullptr;
    QPushButton* cutBackModelButton_ = nullptr;
    QPushButton* refreshCuttingPreviewButton_ = nullptr;
    QPushButton* stageCuttingLinesButton_ = nullptr;
    QPushButton* undoManualLineButton_ = nullptr;
    QPushButton* clearManualLinesButton_ = nullptr;
    QPushButton* exportDxfButton_ = nullptr;
    QPushButton* exportCsvButton_ = nullptr;
    QPushButton* detailResultsButton_ = nullptr;
};
