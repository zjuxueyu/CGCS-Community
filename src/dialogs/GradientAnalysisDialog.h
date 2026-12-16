#pragma once

#include <QDialog>
#include <QString>
#include <QVector>

#include <unordered_map>
#include <vector>

#include "analysis/FormFindingTypes.h"
#include "analysis/SensitivityAnalysisService.h"

namespace gt::model {
class GuiModel;
}

class QLabel;
class QComboBox;
class QGroupBox;
class QKeyEvent;
class QPlainTextEdit;
class QPushButton;
class QScrollArea;
class QTableWidget;
class QTabWidget;
class QToolButton;
class GradientRankingCanvas;

// 灵敏度（梯度矩阵）分析弹窗。
// 设置页：荷载工况 + 拾取的变化参数/目标响应（表格可逐项删除）；
// 结果页：排序条形图 + 热力矩阵表，三种数值口径（工程扰动 / 原始梯度 / 相对灵敏度），
// 并通过 currentCloud() 把当前焦点的数值交给 MainWindow 画到绘图区。
class GradientAnalysisDialog : public QDialog {
    Q_OBJECT

public:
    struct LoadGroupOption {
        int id = 0;
        QString name;
        int loadCount = 0;
    };

    enum class ValueMode {
        Perturbation = 0, // 按工程扰动（EA/EI/GJ +1%，初应变 +1e-4，坐标 +1 mm）折算的响应变化量
        Raw = 1,          // ∂R/∂p，国际单位
        Relative = 2,     // (∂R/∂p)·p0/R0，参数增加 1% 时响应变化的百分数
    };

    enum class FocusKind {
        Parameter = 0, // 看某个变化参数影响了哪些响应
        Response = 1,  // 看某个目标响应对哪些参数敏感
    };

    // 绘图区标注点：变化参数或目标响应本身的位置提示。
    struct CloudMarker {
        int subnodeId = 0;
        int lineElementId = 0;
        int beamElementId = 0;
        QString text;
    };

    // 当前焦点下的绘图区云图数据，数值已换算为当前数值口径的显示单位。
    struct ViewportCloud {
        bool valid = false;
        QString title;
        QString nodalLabel;
        QString elementLabel;
        double nodalMaxAbs = 0.0;
        double elementMaxAbs = 0.0;
        std::unordered_map<int, double> subnodeValues;
        std::unordered_map<int, double> lineElementValues;
        std::unordered_map<int, double> beamElementValues;
        std::unordered_map<int, QString> subnodeTexts;
        std::unordered_map<int, QString> lineElementTexts;
        std::unordered_map<int, QString> beamElementTexts;
        std::vector<CloudMarker> markers;
    };

    explicit GradientAnalysisDialog(QWidget* parent = nullptr);

    void setModel(const gt::model::GuiModel* model);
    void setLoadGroupOptions(const std::vector<LoadGroupOption>& groups);

    std::vector<gt::analysis::FormFindingOptions::LoadGroupFactor> selectedLoadGroupFactors() const;
    std::vector<gt::analysis::SensitivityParameter> selectedParameters() const;
    std::vector<gt::analysis::SensitivityResponse> selectedResponses() const;
    QVector<int> previewLineElementIds() const;
    QVector<int> previewBeamElementIds() const;
    QVector<int> previewSubnodeIds() const;
    // component 传 "xyz" 时一次加入 X/Y/Z 三个分量。返回目标是否有效（重复加入也算有效）。
    bool addPickedParameter(const QString& kind, int targetId, const QString& component = QString());
    bool addPickedResponse(const QString& kind, int targetId, const QString& component = QString());
    // 框选批量加入，只刷新一次列表；返回有效目标个数。
    int addPickedParameters(const QString& kind, const QVector<int>& targetIds, const QString& component = QString());
    int addPickedResponses(const QString& kind, const QVector<int>& targetIds, const QString& component = QString());
    void clearPickedSelections();
    void restoreSelections(const std::vector<gt::analysis::SensitivityParameter>& parameters,
                           const std::vector<gt::analysis::SensitivityResponse>& responses);

    // 绘图区拾取被外部结束（Esc、切换工具）时同步按钮状态，不再回发 stopPickRequested。
    void setPickActive(bool active);
    bool isResultPageActive() const;

    void setRunning(bool running, const QString& message = QString());
    void setResult(const gt::analysis::SensitivityResult& result, const QString& loadCaseName);
    void setFailure(const QString& message);

    ViewportCloud currentCloud() const;
    static QString parameterLabel(const gt::analysis::SensitivityParameter& parameter);
    static QString responseLabel(const gt::analysis::SensitivityResponse& response);

signals:
    void computeRequested();
    void pickParameterRequested(const QString& kind, const QString& component);
    void pickResponseRequested(const QString& kind, const QString& component);
    void stopPickRequested();
    // 已选参数/响应变化，或切回设置页：MainWindow 应刷新拾取预览。
    void selectionsChanged();
    // 结果焦点/数值口径变化，或切到结果页：MainWindow 应按 currentCloud() 重画云图。
    void resultCloudChanged();
    // 在已选列表中选中行：MainWindow 在绘图区闪烁对应对象。
    void pickedItemsFocused(const QVector<int>& lineElementIds,
                            const QVector<int>& beamElementIds,
                            const QVector<int>& subnodeIds);

protected:
    void keyPressEvent(QKeyEvent* event) override;

private:
    friend class GradientRankingCanvas;
    struct RankGroupData;

    void buildUi();
    QWidget* buildSetupPage();
    QWidget* buildResultPage();
    QGroupBox* buildPickGroup(bool parameterGroup);
    void rebuildLoadGroupTable();
    void rebuildParameterTable();
    void rebuildResponseTable();
    bool appendParameter(const QString& kind, int targetId, const QString& component);
    bool appendResponse(const QString& kind, int targetId, const QString& component);
    void removeSelectedRows(bool parameterTable);
    void emitPickedFocus(bool parameterTable);
    void updateSelectionSummary();
    void updateReadiness();
    void updateComponentVisibility();
    void startPick(bool parameter);
    void stopPick(bool notify);
    void updatePickBanner();
    void exportResultCsv();
    void copyResultTable();

    void rebuildResultViews();
    void rebuildResultSummary();
    void rebuildFocusCombo();
    void rebuildResultTable();
    void applyTableFocusSelection();
    void rebuildRanking();
    void updateModeHint();
    void setResultFocus(FocusKind kind, int index, bool syncTable = true);

    ValueMode valueMode() const;
    double parameterNominalValue(int column) const;
    double perturbationDelta(int column) const;
    double displayValue(int row, int column) const;
    double displayValue(int row, int column, ValueMode mode) const;
    QString displayUnit(int row, int column) const;
    QString formatDisplayValue(int row, int column, bool withUnit) const;
    QString perturbationText(int column) const;
    QString cellToolTip(int row, int column) const;
    std::vector<RankGroupData> rankingGroups() const;

    double parameterBaseValue(const QString& kind, int targetId, const QString& component) const;

    const gt::model::GuiModel* model_ = nullptr;
    std::vector<LoadGroupOption> loadGroups_;
    std::vector<gt::analysis::SensitivityParameter> pickedParameters_;
    std::vector<gt::analysis::SensitivityResponse> pickedResponses_;
    gt::analysis::SensitivityResult result_;
    QString resultLoadCaseName_;
    bool hasResult_ = false;
    bool running_ = false;
    bool pickActive_ = false;
    bool pickingParameter_ = true;
    bool rebuildingTables_ = false;
    FocusKind focusKind_ = FocusKind::Parameter;
    int focusIndex_ = 0;

    QTabWidget* pageTabs_ = nullptr;
    QWidget* setupPage_ = nullptr;
    QWidget* resultPage_ = nullptr;

    QLabel* pickBanner_ = nullptr;
    QTableWidget* loadGroupTable_ = nullptr;
    QLabel* loadGroupEmptyLabel_ = nullptr;
    QGroupBox* parameterGroup_ = nullptr;
    QGroupBox* responseGroup_ = nullptr;
    QComboBox* parameterKindCombo_ = nullptr;
    QComboBox* parameterComponentCombo_ = nullptr;
    QComboBox* responseKindCombo_ = nullptr;
    QComboBox* responseComponentCombo_ = nullptr;
    QPushButton* pickParameterButton_ = nullptr;
    QPushButton* pickResponseButton_ = nullptr;
    QPushButton* removeParameterButton_ = nullptr;
    QPushButton* removeResponseButton_ = nullptr;
    QPushButton* clearParameterButton_ = nullptr;
    QPushButton* clearResponseButton_ = nullptr;
    QTableWidget* parameterTable_ = nullptr;
    QTableWidget* responseTable_ = nullptr;

    QLabel* resultEmptyLabel_ = nullptr;
    QWidget* resultContent_ = nullptr;
    QLabel* resultSummaryLabel_ = nullptr;
    QToolButton* warningToggle_ = nullptr;
    QPlainTextEdit* diagnosticText_ = nullptr;
    QComboBox* valueModeCombo_ = nullptr;
    QLabel* modeHintLabel_ = nullptr;
    QPushButton* focusParameterButton_ = nullptr;
    QPushButton* focusResponseButton_ = nullptr;
    QComboBox* focusCombo_ = nullptr;
    QTabWidget* resultViewTabs_ = nullptr;
    QScrollArea* rankingScroll_ = nullptr;
    GradientRankingCanvas* rankingCanvas_ = nullptr;
    QTableWidget* resultTable_ = nullptr;

    QLabel* statusLabel_ = nullptr;
    QPushButton* computeButton_ = nullptr;
    QPushButton* exportButton_ = nullptr;
    QPushButton* copyButton_ = nullptr;
};
