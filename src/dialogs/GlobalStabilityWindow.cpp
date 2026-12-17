#include <QCoreApplication>
#include "dialogs/GlobalStabilityWindow.h"
#include "dialogs/SolveMonitorDialog.h"
#include "SceneViewportWidget.h"
#include "postprocessing/MainWindowPostProcessingHelpers.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

#include <QAbstractItemView>
#include <QAbstractSpinBox>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QListWidget>
#include <QListWidgetItem>
#include <QMessageBox>
#include <QPushButton>
#include <QScreen>
#include <QScrollArea>
#include <QShowEvent>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QStackedWidget>
#include <QStyle>
#include <QTimer>
#include <QToolButton>
#include <QTreeWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace {

QString number(double value, int digits = 5) {
    return std::isfinite(value) ? QString::number(value, 'g', digits) : QStringLiteral("—");
}

QString directionName(const gt::analysis::GlobalStabilityNonlinearRun& run) {
    if (run.imperfectionAmplitude == 0.0) return QStringLiteral("完善结构");
    return run.imperfectionSign > 0.0 ? QCoreApplication::translate("CGCS", "正向缺陷") : QCoreApplication::translate("CGCS", "负向缺陷");
}

void emphasize(QTreeWidgetItem* item) {
    QFont font = QApplication::font();
    font.setBold(true);
    item->setFont(0, font);
    item->setFont(1, font);
}

int criticalFrame(const gt::analysis::GlobalStabilityNonlinearRun& run) {
    int frame = 0;
    int lastAccepted = -1;
    int peak = -1;
    for (const auto& point : run.path) {
        if (!point.accepted) continue;
        lastAccepted = frame;
        if (run.terminationReason == QStringLiteral("arc_peak") && point.loadFactor == run.criticalFactor) {
            peak = frame;
        }
        ++frame;
    }
    return peak >= 0 ? peak : lastAccepted;
}

QTreeWidgetItem* addRow(QTreeWidgetItem* parent, const QString& name, const QString& value) {
    auto* item = new QTreeWidgetItem(parent, {name, value});
    item->setToolTip(0, name);
    item->setToolTip(1, value);
    return item;
}

QDoubleSpinBox* makeDoubleSpin(QWidget* parent, double minimum, double maximum, int decimals, double value) {
    auto* spin = new gt::ui::SmartDoubleSpinBox(parent);
    spin->setRange(minimum, maximum);
    spin->setDecimals(decimals);
    spin->setValue(value);
    spin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    return spin;
}

void setDynamicProperty(QWidget* widget, const char* name, const QVariant& value) {
    if (widget == nullptr || widget->property(name) == value) return;
    widget->setProperty(name, value);
    widget->style()->unpolish(widget);
    widget->style()->polish(widget);
    widget->update();
}

QString cleanBaselineLabel(QString name) {
    name = name.trimmed();
    name.replace(QStringLiteral("Baseline: modelling model"), QStringLiteral("建模模型"), Qt::CaseInsensitive);
    name.replace(QStringLiteral("Baseline: designed model"), QStringLiteral("设计模型"), Qt::CaseInsensitive);
    name.replace(QStringLiteral("Baseline: "), QString(), Qt::CaseInsensitive);
    return name;
}

enum { ModeRole = Qt::UserRole, RunRole, FrameRole };
const QColor kRunColors[] = {QColor(86, 148, 235), QColor(52, 190, 146)};

} // namespace

GlobalStabilityWindow::GlobalStabilityWindow(const gt::analysis::AnalysisTaskState& state, QWidget* parent)
    : QDialog(parent), state_(state) {
    setWindowTitle(QCoreApplication::translate("CGCS", "整体稳定分析"));
    setWindowFlag(Qt::WindowMinMaxButtonsHint, true);
    setWindowFlag(Qt::WindowMaximizeButtonHint, true);
    resize(gt::ui::dps(1140, 710));

    setStyleSheet(QStringLiteral(R"(
        QFrame#stabilityActions {
            background: #1f252c;
            border: 1px solid #2e3740;
            border-radius: 6px;
        }
        QLabel#baselineTitle {
            color: #dde5ec;
            font-weight: 600;
        }
        QLabel#statusBadge {
            border-radius: 4px;
            padding: 2px 8px;
            font-weight: 600;
            background: #28313a;
            color: #9aabba;
        }
        QLabel#statusBadge[tone="running"] {
            background: #1e3552;
            color: #7ab3ff;
            border: 1px solid #355d8c;
        }
        QLabel#statusBadge[tone="completed"] {
            background: #1d382c;
            color: #7fc79a;
            border: 1px solid #2f6048;
        }
        QLabel#statusBadge[tone="warning"] {
            background: #3a301e;
            color: #e2b340;
            border: 1px solid #66522b;
        }
        QLabel#statusBadge[tone="failed"] {
            background: #3d2326;
            color: #ef8a80;
            border: 1px solid #6e3a3f;
        }
        QPushButton#primaryRunBtn {
            background: #2f6fed;
            border: 1px solid #4580f2;
            border-radius: 5px;
            color: #ffffff;
            font-weight: 700;
            padding: 3px 12px;
        }
        QPushButton#primaryRunBtn:hover {
            background: #3b7bf6;
        }
        QPushButton#primaryRunBtn:disabled {
            background: #27313b;
            border-color: #34404c;
            color: #6c7a87;
        }
        QPushButton#stopSolveBtn:enabled {
            background: #472629;
            border: 1px solid #7a3c42;
            color: #f4a49c;
            font-weight: 600;
        }
        QPushButton#stopSolveBtn:enabled:hover {
            background: #592e32;
        }
        QToolButton#inlineLinkBtn {
            background: transparent;
            border: none;
            color: #7ab3ff;
            padding: 1px 4px;
        }
        QToolButton#inlineLinkBtn:hover {
            color: #a7ccff;
            text-decoration: underline;
        }
        QToolButton#viewPresetBtn {
            padding: 2px 8px;
        }
        QFrame#stabilityPlaybackBar {
            background: #212830;
            border: 1px solid #333e49;
            border-radius: 5px;
        }
        QFrame#factorCard {
            background: #212830;
            border: 1px solid #333e49;
            border-radius: 6px;
        }
        QLabel#factorTitle {
            color: #8e9eac;
        }
        QLabel#factorValue {
            color: #f2f6f9;
            font-weight: 700;
        }
        QSlider::groove:horizontal { height: 4px; background: #2c3640; border-radius: 2px; }
        QSlider::sub-page:horizontal { background: #3d6ea8; border-radius: 2px; }
        QSlider::handle:horizontal { width: 12px; margin: -5px 0; background: #e2b340; border-radius: 6px; }
        QTreeWidget, QTreeWidget::item, QHeaderView::section { font-family: "Microsoft YaHei"; font-size: %1pt; }
    )").arg(QApplication::font().pointSizeF(), 0, 'f', 2));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10));
    rootLayout->setSpacing(gt::ui::dp(8));

    // ---------------- Main Horizontal Splitter ----------------
    auto* workspaceScroll = new QScrollArea(this);
    workspaceScroll->setFrameShape(QFrame::NoFrame);
    workspaceScroll->setWidgetResizable(true);
    mainSplitter_ = new QSplitter(Qt::Horizontal, workspaceScroll);
    mainSplitter_->setChildrenCollapsible(false);

    // ======== 1. Left Settings Panel ========
    auto* settingsPane = new QWidget(mainSplitter_);
    settingsPane->setMinimumWidth(gt::ui::dp(225));
    settingsPane->setMaximumWidth(gt::ui::dp(390));
    auto* settingsPaneLayout = new QVBoxLayout(settingsPane);
    settingsPaneLayout->setContentsMargins(0, 0, 0, 0);
    settingsPaneLayout->setSpacing(gt::ui::dp(6));
    auto* settingsScroll = new QScrollArea(settingsPane);
    settingsScroll->setWidgetResizable(true);
    settingsScroll->setFrameShape(QFrame::NoFrame);
    settingsScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

    settingsHost_ = new QWidget(settingsScroll);
    auto* settingsLayout = new QVBoxLayout(settingsHost_);
    settingsLayout->setContentsMargins(0, 0, gt::ui::dp(4), 0);
    settingsLayout->setSpacing(gt::ui::dp(8));

    auto tuneForm = [](QFormLayout* form) {
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        form->setHorizontalSpacing(gt::ui::dp(10));
        form->setVerticalSpacing(gt::ui::dp(6));
    };

    // Group A: 设计荷载工况 (λ = 1)
    auto* loadsBox = new QGroupBox(QCoreApplication::translate("CGCS", "设计荷载工况 (λ = 1)"), settingsHost_);
    auto* loadsLayout = new QVBoxLayout(loadsBox);
    loadsLayout->setContentsMargins(gt::ui::dp(10), gt::ui::dp(8), gt::ui::dp(10), gt::ui::dp(10));
    loadsLayout->setSpacing(gt::ui::dp(6));

    auto* loadsTopRow = new QHBoxLayout;
    loadsTopRow->setSpacing(gt::ui::dp(4));
    auto* checkAllBtn = new QToolButton(loadsBox);
    checkAllBtn->setObjectName(QStringLiteral("inlineLinkBtn"));
    checkAllBtn->setText(QCoreApplication::translate("CGCS", "全选"));
    checkAllBtn->setCursor(Qt::PointingHandCursor);
    auto* clearAllBtn = new QToolButton(loadsBox);
    clearAllBtn->setObjectName(QStringLiteral("inlineLinkBtn"));
    clearAllBtn->setText(QCoreApplication::translate("CGCS", "清空"));
    clearAllBtn->setCursor(Qt::PointingHandCursor);
    loadsTopRow->addStretch(1);
    loadsTopRow->addWidget(checkAllBtn);
    loadsTopRow->addWidget(clearAllBtn);
    loadsLayout->addLayout(loadsTopRow);

    loadGroupList_ = new QListWidget(loadsBox);
    loadGroupList_->setSelectionMode(QAbstractItemView::NoSelection);
    loadGroupList_->setMinimumHeight(gt::ui::dp(96));
    loadGroupList_->setMaximumHeight(gt::ui::dp(176));
    loadGroupList_->setToolTip(QCoreApplication::translate("CGCS", "勾选参与整体稳定分析的设计荷载组（在 λ = 1 时代表设计基准荷载）。"));
    loadsLayout->addWidget(loadGroupList_);
    settingsLayout->addWidget(loadsBox);

    // Group B: 线性屈曲
    auto* linearBox = new QGroupBox(QCoreApplication::translate("CGCS", "线性屈曲"), settingsHost_);
    auto* linearForm = new QFormLayout(linearBox);
    tuneForm(linearForm);
    modeCountSpin_ = new gt::ui::SmartSpinBox(linearBox);
    modeCountSpin_->setRange(1, 100);
    modeCountSpin_->setValue(6);
    modeCountSpin_->setButtonSymbols(QAbstractSpinBox::NoButtons);
    linearForm->addRow(QCoreApplication::translate("CGCS", "模态阶数"), modeCountSpin_);

    eigenSolverCombo_ = new gt::ui::SmartComboBox(linearBox);
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "自动"), QStringLiteral("auto"));
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "稀疏 Lanczos"), QStringLiteral("sparse"));
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "稠密分解"), QStringLiteral("dense"));
    eigenSolverCombo_->setToolTip(
        QCoreApplication::translate("CGCS", "自动：投影自由度 ≤ %1 时用稠密广义特征分解，否则用稀疏 Lanczos。")
            .arg(gt::analysis::kGlobalStabilityAutoDenseDofLimit));
    linearForm->addRow(QCoreApplication::translate("CGCS", "特征求解"), eigenSolverCombo_);
    settingsLayout->addWidget(linearBox);

    // Group C: 非线性全过程（含初始缺陷 + 加载控制）
    nonlinearBox_ = new QGroupBox(QCoreApplication::translate("CGCS", "非线性全过程分析"), settingsHost_);
    nonlinearBox_->setCheckable(true);
    nonlinearBox_->setChecked(true);
    nonlinearBox_->setToolTip(QCoreApplication::translate("CGCS", "勾选后同时进行考虑初始几何缺陷的弧长法非线性全过程稳定跟踪。"));
    auto* nonlinearForm = new QFormLayout(nonlinearBox_);
    tuneForm(nonlinearForm);

    imperfectionModeCombo_ = new gt::ui::SmartComboBox(nonlinearBox_);
    imperfectionModeCombo_->addItem(QCoreApplication::translate("CGCS", "一阶模态 · 跨度比例"), QStringLiteral("span_ratio"));
    imperfectionModeCombo_->addItem(QCoreApplication::translate("CGCS", "一阶模态 · 指定幅值"), QStringLiteral("custom_amplitude"));
    imperfectionModeCombo_->addItem(QCoreApplication::translate("CGCS", "无缺陷（完善结构）"), QStringLiteral("none"));
    nonlinearForm->addRow(QCoreApplication::translate("CGCS", "初始缺陷"), imperfectionModeCombo_);

    defectValueLabel_ = new QLabel(QCoreApplication::translate("CGCS", "缺陷幅值"), nonlinearBox_);
    defectValueStack_ = new QStackedWidget(nonlinearBox_);
    spanDivisorSpin_ = makeDoubleSpin(defectValueStack_, 1.0, 100000.0, 0, 300.0);
    spanDivisorSpin_->setPrefix(QCoreApplication::translate("CGCS", "跨度 / "));
    spanDivisorSpin_->setToolTip(QCoreApplication::translate("CGCS", "缺陷最大值按结构跨度比例取值（默认跨度 / 300）。"));
    amplitudeSpin_ = makeDoubleSpin(defectValueStack_, 0.0001, 1000.0, 4, 0.02);
    amplitudeSpin_->setSuffix(QStringLiteral(" m"));
    amplitudeSpin_->setToolTip(QCoreApplication::translate("CGCS", "直接指定一阶屈曲模态的最大节点位移幅值（m）。"));
    defectValueStack_->addWidget(spanDivisorSpin_);
    defectValueStack_->addWidget(amplitudeSpin_);
    nonlinearForm->addRow(defectValueLabel_, defectValueStack_);

    bothSignsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "正、负双向缺陷包络"), nonlinearBox_);
    bothSignsCheck_->setChecked(true);
    bothSignsCheck_->setToolTip(QCoreApplication::translate("CGCS", "分别沿一阶模态正、负两个方向施加缺陷求解，取较小的临界稳定系数 K。"));
    nonlinearForm->addRow(QString(), bothSignsCheck_);

    auto* divider = new QFrame(nonlinearBox_);
    divider->setFrameShape(QFrame::HLine);
    divider->setFrameShadow(QFrame::Sunken);
    nonlinearForm->addRow(divider);

    maxFactorSpin_ = makeDoubleSpin(nonlinearBox_, 0.0, 10000.0, 3, 0.0);
    maxFactorSpin_->setSpecialValueText(QStringLiteral("自动"));
    maxFactorSpin_->setToolTip(QCoreApplication::translate("CGCS", "0 表示自动估计荷载系数搜索上限。"));
    nonlinearForm->addRow(QCoreApplication::translate("CGCS", "最大 λ"), maxFactorSpin_);

    initialIncrementSpin_ = makeDoubleSpin(nonlinearBox_, 0.0, 1000.0, 4, 0.0);
    initialIncrementSpin_->setSpecialValueText(QStringLiteral("自动"));
    initialIncrementSpin_->setToolTip(QCoreApplication::translate("CGCS", "0 表示自动：取最大荷载系数的 1/15 作为初始加载步长。"));
    nonlinearForm->addRow(QCoreApplication::translate("CGCS", "初始步长"), initialIncrementSpin_);

    toleranceSpin_ = makeDoubleSpin(nonlinearBox_, 0.01, 20.0, 2, 1.0);
    toleranceSpin_->setSuffix(QStringLiteral(" %"));
    toleranceSpin_->setToolTip(QCoreApplication::translate("CGCS", "临界峰值附近荷载系数的相对收敛精度。"));
    nonlinearForm->addRow(QCoreApplication::translate("CGCS", "峰值精度"), toleranceSpin_);

    maxSolvesSpin_ = new gt::ui::SmartSpinBox(nonlinearBox_);
    maxSolvesSpin_->setRange(5, 1000);
    maxSolvesSpin_->setValue(80);
    maxSolvesSpin_->setButtonSymbols(QAbstractSpinBox::NoButtons);
    maxSolvesSpin_->setToolTip(QCoreApplication::translate("CGCS", "每个缺陷方向允许的最大平衡步求解次数。"));
    nonlinearForm->addRow(QCoreApplication::translate("CGCS", "步数上限"), maxSolvesSpin_);

    settingsLayout->addWidget(nonlinearBox_);

    auto* resetRow = new QHBoxLayout;
    auto* resetDefaultsBtn = new QPushButton(QCoreApplication::translate("CGCS", "恢复默认参数"), settingsHost_);
    resetDefaultsBtn->setAutoDefault(false);
    resetDefaultsBtn->setToolTip(QCoreApplication::translate("CGCS", "恢复默认参数并勾选全部荷载组"));
    resetRow->addWidget(resetDefaultsBtn);
    resetRow->addStretch(1);
    settingsLayout->addLayout(resetRow);
    settingsLayout->addStretch(1);

    settingsScroll->setWidget(settingsHost_);
    settingsPaneLayout->addWidget(settingsScroll, 1);

    auto* actionsFrame = new QFrame(settingsPane);
    actionsFrame->setObjectName(QStringLiteral("stabilityActions"));
    auto* actionsLayout = new QVBoxLayout(actionsFrame);
    actionsLayout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(5), gt::ui::dp(8), gt::ui::dp(5));
    actionsLayout->setSpacing(gt::ui::dp(4));

    auto* baselineRow = new QHBoxLayout;
    baselineLabel_ = new QLabel(QCoreApplication::translate("CGCS", "基准 · 当前模型"), actionsFrame);
    baselineLabel_->setObjectName(QStringLiteral("baselineTitle"));
    baselineLabel_->setMinimumWidth(1);
    statusBadge_ = new QLabel(QCoreApplication::translate("CGCS", "就绪"), actionsFrame);
    statusBadge_->setObjectName(QStringLiteral("statusBadge"));
    statusBadge_->setProperty("tone", QStringLiteral("neutral"));
    baselineRow->addWidget(baselineLabel_, 1);
    baselineRow->addWidget(statusBadge_);
    actionsLayout->addLayout(baselineRow);

    auto* buttonRow = new QHBoxLayout;
    buttonRow->setSpacing(gt::ui::dp(4));
    monitorBtn_ = new QPushButton(QCoreApplication::translate("CGCS", "监控"), actionsFrame);
    monitorBtn_->setAutoDefault(false);
    monitorBtn_->setToolTip(QCoreApplication::translate("CGCS", "查看后台静力平衡迭代残差"));
    stop_ = new QPushButton(QCoreApplication::translate("CGCS", "停止"), actionsFrame);
    stop_->setObjectName(QStringLiteral("stopSolveBtn"));
    stop_->setAutoDefault(false);
    stop_->setEnabled(false);
    stop_->setToolTip(QCoreApplication::translate("CGCS", "停止当前整体稳定分析"));
    run_ = new QPushButton(QCoreApplication::translate("CGCS", "运行"), actionsFrame);
    run_->setObjectName(QStringLiteral("primaryRunBtn"));
    run_->setDefault(true);
    run_->setToolTip(QCoreApplication::translate("CGCS", "按当前参数计算稳定系数"));
    buttonRow->addWidget(monitorBtn_);
    buttonRow->addWidget(stop_);
    buttonRow->addWidget(run_, 1);
    actionsLayout->addLayout(buttonRow);
    settingsPaneLayout->addWidget(actionsFrame);
    mainSplitter_->addWidget(settingsPane);

    // ======== 2. Right Workspace ========
    auto* rightHost = new QWidget(mainSplitter_);
    auto* rightLayout = new QVBoxLayout(rightHost);
    rightLayout->setContentsMargins(gt::ui::dp(4), 0, 0, 0);
    rightLayout->setSpacing(gt::ui::dp(6));

    // ---- Top KPI Cards (ONLY 2 cards: 线性屈曲 λ₁ | 非线性稳定 K) ----
    auto* cardsRow = new QHBoxLayout;
    cardsRow->setSpacing(gt::ui::dp(8));
    auto makeCard = [&](const QString& titleText, QLabel** valueOut) {
        auto* card = new QFrame(rightHost);
        card->setObjectName(QStringLiteral("factorCard"));
        auto* row = new QHBoxLayout(card);
        row->setContentsMargins(gt::ui::dp(12), gt::ui::dp(7), gt::ui::dp(12), gt::ui::dp(7));
        row->setSpacing(gt::ui::dp(8));
        auto* name = new QLabel(titleText, card);
        name->setObjectName(QStringLiteral("factorTitle"));
        name->setFont(QApplication::font());
        *valueOut = new QLabel(QStringLiteral("—"), card);
        (*valueOut)->setObjectName(QStringLiteral("factorValue"));
        (*valueOut)->setFont(QApplication::font());
        (*valueOut)->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        (*valueOut)->setTextInteractionFlags(Qt::TextSelectableByMouse);
        row->addWidget(name);
        row->addStretch(1);
        row->addWidget(*valueOut);
        return card;
    };
    cardsRow->addWidget(makeCard(QStringLiteral("线性屈曲 λ₁"), &linearValue_), 1);
    cardsRow->addWidget(makeCard(QStringLiteral("非线性稳定 K"), &nonlinearValue_), 1);
    rightLayout->addLayout(cardsRow);

    // ---- Preview Control Strip ----
    auto* previewControls = new QHBoxLayout;
    previewControls->setSpacing(gt::ui::dp(6));
    caption_ = new QLabel(QCoreApplication::translate("CGCS", "分析基准构形"), rightHost);
    caption_->setWordWrap(true);
    previewControls->addWidget(caption_, 1);

    auto* scaleLabel = new QLabel(QCoreApplication::translate("CGCS", "变形放大"), rightHost);
    deformationScale_ = new QDoubleSpinBox(rightHost);
    deformationScale_->setObjectName(QStringLiteral("stabilityDeformationScale"));
    deformationScale_->setDecimals(2);
    deformationScale_->setRange(0.0, 1000.0);
    deformationScale_->setValue(1.0);
    deformationScale_->setSuffix(QStringLiteral(" ×"));
    deformationScale_->setKeyboardTracking(false);
    deformationScale_->setEnabled(false);
    deformationScale_->setToolTip(QCoreApplication::translate("CGCS", "相对于本方向的零荷载构形放大动画变形。1× 为真实比例。"));
    scaleLabel->setBuddy(deformationScale_);
    previewControls->addWidget(scaleLabel);
    previewControls->addWidget(deformationScale_);

    const std::pair<QString, SceneViewportWidget::ViewPreset> presets[] = {
        {QStringLiteral("轴测"), SceneViewportWidget::ViewPreset::Isometric},
        {QStringLiteral("俯视"), SceneViewportWidget::ViewPreset::Top},
        {QStringLiteral("正视"), SceneViewportWidget::ViewPreset::Front}};
    for (const auto& [label, preset] : presets) {
        auto* btn = new QToolButton(rightHost);
        btn->setObjectName(QStringLiteral("viewPresetBtn"));
        btn->setText(label);
        connect(btn, &QToolButton::clicked, this, [this, preset] {
            view_->setViewPreset(preset);
            view_->fitView();
        });
        previewControls->addWidget(btn);
    }
    auto* fitBtn = new QToolButton(rightHost);
    fitBtn->setObjectName(QStringLiteral("viewPresetBtn"));
    fitBtn->setText(QCoreApplication::translate("CGCS", "适配"));
    fitBtn->setToolTip(QCoreApplication::translate("CGCS", "缩放视图以完整显示当前结构"));
    connect(fitBtn, &QToolButton::clicked, this, [this] { view_->fitView(); });
    previewControls->addWidget(fitBtn);
    rightLayout->addLayout(previewControls);

    // ---- Content Splitter: [ Middle: Upper Result Tree + Lower Curve ] | [ Right: Full-Height 3D Viewport ] ----
    contentSplitter_ = new QSplitter(Qt::Horizontal, rightHost);
    contentSplitter_->setChildrenCollapsible(false);

    resultCurveSplitter_ = new QSplitter(Qt::Vertical, contentSplitter_);
    resultCurveSplitter_->setChildrenCollapsible(false);

    // Middle Upper: 分析结果树
    tree_ = new QTreeWidget(resultCurveSplitter_);
    tree_->setHeaderLabels({QCoreApplication::translate("CGCS", "结果"), QCoreApplication::translate("CGCS", "数值")});
    tree_->setHeaderHidden(true);
    tree_->header()->setStretchLastSection(false);
    tree_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    tree_->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    tree_->setTextElideMode(Qt::ElideRight);
    tree_->setAlternatingRowColors(true);
    tree_->setFont(QApplication::font());
    tree_->header()->setFont(QApplication::font());
    tree_->setMinimumWidth(gt::ui::dp(195));

    // Middle Lower: 荷载–位移全过程曲线
    auto* pathHost = new QWidget(resultCurveSplitter_);
    auto* pathLayout = new QVBoxLayout(pathHost);
    pathLayout->setContentsMargins(0, gt::ui::dp(4), 0, 0);
    pathLayout->setSpacing(gt::ui::dp(4));
    curveLabel_ = new QLabel(QCoreApplication::translate("CGCS", "荷载–位移全过程曲线"), pathHost);
    curveLabel_->setTextFormat(Qt::RichText);
    curve_ = new ResponseCurvePlot(pathHost);
    curve_->setPlotMinimumSize(gt::ui::dps(195, 150));
    pathLayout->addWidget(curveLabel_);
    pathLayout->addWidget(curve_, 1);

    resultCurveSplitter_->addWidget(tree_);
    resultCurveSplitter_->addWidget(pathHost);
    resultCurveSplitter_->setStretchFactor(0, 1);
    resultCurveSplitter_->setStretchFactor(1, 1);
    resultCurveSplitter_->setSizes({gt::ui::dp(280), gt::ui::dp(310)});

    // Playback overlays the lower right corner of the 3D viewport.
    view_ = new SceneViewportWidget(contentSplitter_);
    view_->setMinimumSize(gt::ui::dps(310, 300));
    auto* viewportOverlay = new QGridLayout(view_);
    const int overlayMargin = gt::ui::dp(12);
    viewportOverlay->setContentsMargins(overlayMargin, overlayMargin, overlayMargin, overlayMargin);
    auto* playbackBar = new QFrame(view_);
    playbackBar->setObjectName(QStringLiteral("stabilityPlaybackBar"));
    auto* playbackRow = new QHBoxLayout(playbackBar);
    playbackRow->setContentsMargins(gt::ui::dp(6), gt::ui::dp(4), gt::ui::dp(8), gt::ui::dp(4));
    playbackRow->setSpacing(gt::ui::dp(8));
    play_ = new QPushButton(QCoreApplication::translate("CGCS", "播放"), playbackBar);
    play_->setObjectName(QStringLiteral("stabilityPlay"));
    play_->setAutoDefault(false);
    play_->setDefault(false);
    play_->setEnabled(false);
    play_->setToolTip(QCoreApplication::translate("CGCS", "沿非线性加载路径播放结构变形，曲线上的高亮点同步移动"));
    playbackSlider_ = new QSlider(Qt::Horizontal, playbackBar);
    playbackSlider_->setObjectName(QStringLiteral("stabilityPlaybackPosition"));
    playbackSlider_->setAccessibleName(QCoreApplication::translate("CGCS", "动画进度"));
    playbackSlider_->setEnabled(false);
    playbackSlider_->setMinimumWidth(gt::ui::dp(120));
    playbackSlider_->setToolTip(QCoreApplication::translate("CGCS", "拖动滑块定位到加载路径上的任一平衡点"));
    playbackRow->addWidget(play_);
    playbackRow->addWidget(playbackSlider_, 1);
    viewportOverlay->addWidget(playbackBar, 0, 0, Qt::AlignBottom | Qt::AlignRight);
    viewportOverlay->setRowStretch(0, 1);
    viewportOverlay->setColumnStretch(0, 1);

    contentSplitter_->addWidget(resultCurveSplitter_);
    contentSplitter_->addWidget(view_);
    contentSplitter_->setStretchFactor(0, 0);
    contentSplitter_->setStretchFactor(1, 1);
    contentSplitter_->setSizes({gt::ui::dp(255), gt::ui::dp(600)});

    rightLayout->addWidget(contentSplitter_, 1);

    mainSplitter_->addWidget(rightHost);
    mainSplitter_->setStretchFactor(0, 0);
    mainSplitter_->setStretchFactor(1, 1);
    mainSplitter_->setSizes({gt::ui::dp(245), gt::ui::dp(855)});
    workspaceScroll->setWidget(mainSplitter_);
    rootLayout->addWidget(workspaceScroll, 1);

    // ---------------- Signal Wiring ----------------
    connect(run_, &QPushButton::clicked, this, &GlobalStabilityWindow::triggerRun);
    connect(stop_, &QPushButton::clicked, this, [this] { emit stopRequested(taskId_); });
    connect(monitorBtn_, &QPushButton::clicked, this, &GlobalStabilityWindow::openConvergenceMonitor);
    connect(checkAllBtn, &QToolButton::clicked, this, [this] { setAllLoadGroupsChecked(true); });
    connect(clearAllBtn, &QToolButton::clicked, this, [this] { setAllLoadGroupsChecked(false); });
    connect(resetDefaultsBtn, &QPushButton::clicked, this, &GlobalStabilityWindow::resetDefaultSettings);

    connect(loadGroupList_, &QListWidget::itemChanged, this, [this](QListWidgetItem*) {
        notifySettingsEdited();
    });
    connect(modeCountSpin_, &QSpinBox::valueChanged, this, [this](int) { notifySettingsEdited(); });
    connect(eigenSolverCombo_, &QComboBox::currentIndexChanged, this, [this](int) { notifySettingsEdited(); });
    connect(nonlinearBox_, &QGroupBox::toggled, this, [this](bool) {
        updateImperfectionControls();
        notifySettingsEdited();
    });
    connect(imperfectionModeCombo_, &QComboBox::currentIndexChanged, this, [this](int) {
        updateImperfectionControls();
        notifySettingsEdited();
    });
    connect(spanDivisorSpin_, &QDoubleSpinBox::valueChanged, this, [this](double) { notifySettingsEdited(); });
    connect(amplitudeSpin_, &QDoubleSpinBox::valueChanged, this, [this](double) { notifySettingsEdited(); });
    connect(bothSignsCheck_, &QCheckBox::toggled, this, [this](bool) { notifySettingsEdited(); });
    connect(maxFactorSpin_, &QDoubleSpinBox::valueChanged, this, [this](double) { notifySettingsEdited(); });
    connect(initialIncrementSpin_, &QDoubleSpinBox::valueChanged, this, [this](double) { notifySettingsEdited(); });
    connect(toleranceSpin_, &QDoubleSpinBox::valueChanged, this, [this](double) { notifySettingsEdited(); });
    connect(maxSolvesSpin_, &QSpinBox::valueChanged, this, [this](int) { notifySettingsEdited(); });

    connect(tree_, &QTreeWidget::currentItemChanged, this, &GlobalStabilityWindow::displaySelection);
    connect(play_, &QPushButton::clicked, this, &GlobalStabilityWindow::togglePlayback);
    connect(playbackSlider_, &QSlider::sliderPressed, this, &GlobalStabilityWindow::pausePlayback);
    connect(playbackSlider_, &QSlider::valueChanged, this, [this](int value) {
        if (playbackRun_ < 0 || value == playbackFrame_) return;
        pausePlayback();
        playbackFrame_ = value;
        renderPlaybackFrame();
    });
    connect(deformationScale_, &QDoubleSpinBox::valueChanged, this, [this] {
        if (playbackRun_ >= 0) renderPlaybackFrame();
    });

    updateImperfectionControls();
}

void GlobalStabilityWindow::showEvent(QShowEvent* event) {
    QDialog::showEvent(event);
    const bool firstShow = !initialShowFitted_;
    initialShowFitted_ = true;
    QTimer::singleShot(0, this, [this, firstShow] {
        if (!isVisible() || isMaximized()) return;
        const QScreen* target = firstShow && parentWidget() ? parentWidget()->screen() : screen();
        if (target != nullptr) {
            const QRect available = target->availableGeometry().adjusted(12, 12, -12, -12);
            const QSize frameExtra = frameGeometry().size() - size();
            resize(size().boundedTo(available.size() - frameExtra));
            const QRect frame = frameGeometry();
            const QPoint desired = firstShow ? available.center() - QPoint(frame.width() / 2, frame.height() / 2)
                                             : frame.topLeft();
            move(std::clamp(desired.x(), available.left(), std::max(available.left(), available.right() - frame.width() + 1)),
                 std::clamp(desired.y(), available.top(), std::max(available.top(), available.bottom() - frame.height() + 1)));
        }
        if (firstShow) view_->fitView();
    });
}

bool GlobalStabilityWindow::event(QEvent* event) {
    if (event != nullptr && event->type() == QEvent::WindowActivate) {
        emit activated();
    }
    return QDialog::event(event);
}

void GlobalStabilityWindow::setBaselineContext(const gt::model::GuiModel* baseline,
                                               const QString& baselineName,
                                               const std::vector<LoadGroupOption>& loadGroups) {
    const QString cleanedName = cleanBaselineLabel(baselineName);
    const QString labelText = cleanedName.isEmpty()
                                  ? QStringLiteral("分析基准：当前模型")
                                  : QCoreApplication::translate("CGCS", "分析基准：%1").arg(cleanedName);
    const QString modelLabel = cleanedName.section(QStringLiteral(" · "), -1).trimmed();
    baselineLabel_->setText(modelLabel.isEmpty() ? QCoreApplication::translate("CGCS", "基准 · 当前模型")
                                                : QCoreApplication::translate("CGCS", "基准 · %1").arg(modelLabel));
    baselineLabel_->setToolTip(labelText);

    const bool hadNoBaseline = !hasBaselineModel_;
    hasBaselineModel_ = baseline != nullptr && !baseline->generalizedNodes().empty();
    if (hasBaselineModel_) {
        baselineModel_ = *baseline;
    } else {
        baselineModel_.clear();
    }

    const bool hadNoGroups = loadGroups_.empty();
    bool groupsChanged = loadGroups_.size() != loadGroups.size();
    if (!groupsChanged) {
        for (std::size_t i = 0; i < loadGroups_.size(); ++i) {
            if (loadGroups_[i].id != loadGroups[i].id
                || loadGroups_[i].name != loadGroups[i].name
                || loadGroups_[i].autoGenerated != loadGroups[i].autoGenerated) {
                groupsChanged = true;
                break;
            }
        }
    }

    std::vector<int> currentChecked = checkedLoadGroupIds();
    loadGroups_ = loadGroups;

    if (syncedTaskId_ >= 0 && groupsChanged) {
        if (hadNoGroups && !loadGroups_.empty() && currentChecked.empty()) {
            for (const auto& group : loadGroups_) currentChecked.push_back(group.id);
        }
        rebuildLoadGroupList(currentChecked);
    }

    const auto* task = selectedTask();
    if (!task || !task->hasResult) {
        displaySelection();
        if (hadNoBaseline && hasBaselineModel_ && isVisible()) {
            view_->fitView();
        }
    }
    updateStatusBanner(task);
}

const gt::analysis::AnalysisTask* GlobalStabilityWindow::selectedTask() const {
    for (const auto& task : state_.tasks) {
        if (task.typeKey == QStringLiteral("globalstability") && (taskId_ <= 0 || task.id == taskId_)) {
            return &task;
        }
    }
    for (const auto& task : state_.tasks) {
        if (task.typeKey == QStringLiteral("globalstability")) {
            return &task;
        }
    }
    return nullptr;
}

void GlobalStabilityWindow::syncControlsFromTask(const gt::analysis::AnalysisTask& task) {
    syncingControls_ = true;
    const gt::analysis::GlobalStabilityOptions& options = task.globalStabilityOptions;

    modeCountSpin_->setValue(std::max(1, options.bucklingModeCount));
    const int solverIdx = eigenSolverCombo_->findData(options.eigenSolver.trimmed().toLower());
    eigenSolverCombo_->setCurrentIndex(solverIdx >= 0 ? solverIdx : 0);

    nonlinearBox_->setChecked(options.computeNonlinear);
    const QString modeKey = options.imperfectionMode.trimmed().toLower();
    if (modeKey == QStringLiteral("none")) {
        imperfectionModeCombo_->setCurrentIndex(imperfectionModeCombo_->findData(QStringLiteral("none")));
    } else if (options.imperfectionAmplitude > 0.0) {
        imperfectionModeCombo_->setCurrentIndex(imperfectionModeCombo_->findData(QStringLiteral("custom_amplitude")));
    } else {
        imperfectionModeCombo_->setCurrentIndex(imperfectionModeCombo_->findData(QStringLiteral("span_ratio")));
    }
    spanDivisorSpin_->setValue(options.imperfectionSpanDivisor > 0.0 ? options.imperfectionSpanDivisor : 300.0);
    amplitudeSpin_->setValue(options.imperfectionAmplitude > 0.0 ? options.imperfectionAmplitude : 0.02);
    bothSignsCheck_->setChecked(options.imperfectionBothSigns);
    maxFactorSpin_->setValue(std::max(0.0, options.maxLoadFactor));
    initialIncrementSpin_->setValue(std::max(0.0, options.initialLoadIncrement));
    toleranceSpin_->setValue(std::clamp(options.loadFactorTolerance * 100.0, 0.01, 20.0));
    maxSolvesSpin_->setValue(std::max(5, options.maxNonlinearSolves));

    rebuildLoadGroupList(task.options.activeLoadGroupIds);
    updateImperfectionControls();
    syncedTaskId_ = task.id;
    syncingControls_ = false;
}

void GlobalStabilityWindow::rebuildLoadGroupList(const std::vector<int>& checkedIds) {
    const QSignalBlocker blocker(loadGroupList_);
    loadGroupList_->clear();
    if (loadGroups_.empty()) {
        auto* empty = new QListWidgetItem(QCoreApplication::translate("CGCS", "当前模型暂无荷载组（请先在建模中添加荷载或开启自重）"), loadGroupList_);
        empty->setFlags(Qt::NoItemFlags);
        return;
    }

    for (const LoadGroupOption& group : loadGroups_) {
        const bool selfWeight =
            group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0;
        const QString display = selfWeight
                                    ? QStringLiteral("自重（自动）")
                                    : (group.autoGenerated ? QCoreApplication::translate("CGCS", "%1（自动）").arg(group.name) : group.name);
        auto* item = new QListWidgetItem(display, loadGroupList_);
        item->setData(Qt::UserRole, group.id);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
        const bool checked = std::find(checkedIds.begin(), checkedIds.end(), group.id) != checkedIds.end();
        item->setCheckState(checked ? Qt::Checked : Qt::Unchecked);
    }
}

std::vector<int> GlobalStabilityWindow::checkedLoadGroupIds() const {
    std::vector<int> ids;
    if (loadGroupList_ == nullptr) return ids;
    for (int row = 0; row < loadGroupList_->count(); ++row) {
        const QListWidgetItem* item = loadGroupList_->item(row);
        if (item != nullptr
            && item->flags().testFlag(Qt::ItemIsUserCheckable)
            && item->checkState() == Qt::Checked) {
            ids.push_back(item->data(Qt::UserRole).toInt());
        }
    }
    return ids;
}

void GlobalStabilityWindow::setAllLoadGroupsChecked(bool checked) {
    if (loadGroupList_ == nullptr || loadGroups_.empty()) return;
    {
        const QSignalBlocker blocker(loadGroupList_);
        for (int row = 0; row < loadGroupList_->count(); ++row) {
            QListWidgetItem* item = loadGroupList_->item(row);
            if (item != nullptr && item->flags().testFlag(Qt::ItemIsUserCheckable)) {
                item->setCheckState(checked ? Qt::Checked : Qt::Unchecked);
            }
        }
    }
    notifySettingsEdited();
}

void GlobalStabilityWindow::updateImperfectionControls() {
    const bool nonlinear = nonlinearBox_->isChecked();
    const QString mode = imperfectionModeCombo_->currentData().toString();
    const bool withDefect = nonlinear && mode != QStringLiteral("none");
    const bool customAmp = withDefect && mode == QStringLiteral("custom_amplitude");

    defectValueStack_->setCurrentIndex(customAmp ? 1 : 0);
    defectValueLabel_->setVisible(withDefect);
    defectValueStack_->setVisible(withDefect);
    spanDivisorSpin_->setEnabled(withDefect && !customAmp);
    amplitudeSpin_->setEnabled(withDefect && customAmp);
    bothSignsCheck_->setEnabled(withDefect);
}

void GlobalStabilityWindow::collectCurrentSettings(gt::analysis::FormFindingOptions* loadOptions,
                                                   gt::analysis::GlobalStabilityOptions* stabilityOptions) const {
    if (loadOptions != nullptr) {
        if (const auto* task = selectedTask()) {
            *loadOptions = task->options;
        } else {
            *loadOptions = gt::analysis::defaultStaticOptions();
        }
        if (loadOptions->solverAlgorithm.trimmed().isEmpty()) {
            loadOptions->solverAlgorithm = gt::analysis::defaultStaticOptions().solverAlgorithm;
        }
        if (loadOptions->residualTolerance <= 0.0) {
            loadOptions->residualTolerance = gt::analysis::defaultStaticOptions().residualTolerance;
        }
        if (loadOptions->stepTolerance <= 0.0) {
            loadOptions->stepTolerance = gt::analysis::defaultStaticOptions().stepTolerance;
        }
        loadOptions->activeLoadGroupIds = checkedLoadGroupIds();
        loadOptions->considerLoads = !loadOptions->activeLoadGroupIds.empty();
        loadOptions->considerSelfWeight = false;
    }

    if (stabilityOptions != nullptr) {
        if (const auto* task = selectedTask()) {
            *stabilityOptions = task->globalStabilityOptions;
        } else {
            *stabilityOptions = gt::analysis::GlobalStabilityOptions();
        }
        stabilityOptions->bucklingModeCount = modeCountSpin_->value();
        stabilityOptions->eigenSolver = eigenSolverCombo_->currentData().toString();
        stabilityOptions->computeNonlinear = nonlinearBox_->isChecked();

        const QString mode = imperfectionModeCombo_->currentData().toString();
        if (mode == QStringLiteral("none")) {
            stabilityOptions->imperfectionMode = QStringLiteral("none");
            stabilityOptions->imperfectionAmplitude = 0.0;
        } else if (mode == QStringLiteral("custom_amplitude")) {
            stabilityOptions->imperfectionMode = QStringLiteral("first_mode");
            stabilityOptions->imperfectionAmplitude = amplitudeSpin_->value();
        } else {
            stabilityOptions->imperfectionMode = QStringLiteral("first_mode");
            stabilityOptions->imperfectionAmplitude = 0.0;
        }
        stabilityOptions->imperfectionSpanDivisor = spanDivisorSpin_->value();
        stabilityOptions->imperfectionBothSigns = bothSignsCheck_->isChecked();
        stabilityOptions->maxLoadFactor = maxFactorSpin_->value();
        stabilityOptions->initialLoadIncrement = initialIncrementSpin_->value();
        stabilityOptions->loadFactorTolerance = toleranceSpin_->value() / 100.0;
        stabilityOptions->maxNonlinearSolves = maxSolvesSpin_->value();
    }
}

void GlobalStabilityWindow::notifySettingsEdited() {
    if (syncingControls_) return;
    const auto* task = selectedTask();
    if (task != nullptr && task->hasResult) {
        settingsDirtySinceSolve_ = true;
    }
    gt::analysis::FormFindingOptions loadOptions;
    gt::analysis::GlobalStabilityOptions stabilityOptions;
    collectCurrentSettings(&loadOptions, &stabilityOptions);
    emittingSettings_ = true;
    emit settingsChanged(taskId_, loadOptions, stabilityOptions);
    emittingSettings_ = false;
    updateStatusBanner(selectedTask());
}

void GlobalStabilityWindow::resetDefaultSettings() {
    syncingControls_ = true;
    gt::analysis::GlobalStabilityOptions defaults;
    modeCountSpin_->setValue(defaults.bucklingModeCount);
    eigenSolverCombo_->setCurrentIndex(0);
    nonlinearBox_->setChecked(defaults.computeNonlinear);
    imperfectionModeCombo_->setCurrentIndex(0);
    spanDivisorSpin_->setValue(defaults.imperfectionSpanDivisor);
    amplitudeSpin_->setValue(0.02);
    bothSignsCheck_->setChecked(defaults.imperfectionBothSigns);
    maxFactorSpin_->setValue(defaults.maxLoadFactor);
    initialIncrementSpin_->setValue(defaults.initialLoadIncrement);
    toleranceSpin_->setValue(defaults.loadFactorTolerance * 100.0);
    maxSolvesSpin_->setValue(defaults.maxNonlinearSolves);

    std::vector<int> allIds;
    allIds.reserve(loadGroups_.size());
    for (const auto& group : loadGroups_) allIds.push_back(group.id);
    rebuildLoadGroupList(allIds);
    updateImperfectionControls();
    syncingControls_ = false;

    notifySettingsEdited();
    displayTask();
}

void GlobalStabilityWindow::triggerRun() {
    const auto* task = selectedTask();
    if (task != nullptr && task->runtimeStatus == QStringLiteral("running")) return;

    if (loadGroups_.empty()) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "整体稳定分析"),
                             QCoreApplication::translate("CGCS", "当前模型没有可用的荷载组。\n请先在建模工作区创建设计荷载或开启构件自重后再运行分析。"));
        return;
    }
    const std::vector<int> checked = checkedLoadGroupIds();
    if (checked.empty()) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "整体稳定分析"),
                             QCoreApplication::translate("CGCS", "请在左侧「设计荷载工况」中至少勾选一个荷载组。"));
        return;
    }

    settingsDirtySinceSolve_ = false;
    gt::analysis::FormFindingOptions loadOptions;
    gt::analysis::GlobalStabilityOptions stabilityOptions;
    collectCurrentSettings(&loadOptions, &stabilityOptions);
    emit runRequested(taskId_, loadOptions, stabilityOptions);
}

void GlobalStabilityWindow::refresh(int preferredId) {
    if (preferredId > 0) taskId_ = preferredId;
    const auto* task = selectedTask();
    if (task != nullptr) {
        taskId_ = task->id;
        if (!emittingSettings_) {
            const bool running = task->runtimeStatus == QStringLiteral("running");
            if (running) settingsDirtySinceSolve_ = false;
            if (syncedTaskId_ != task->id || !settingsDirtySinceSolve_) {
                syncControlsFromTask(*task);
            }
        }
    } else {
        taskId_ = 0;
        if (!emittingSettings_ && syncedTaskId_ < 0) {
            auto defaults = gt::analysis::makeGlobalStabilityTask(0, QStringLiteral("整体稳定系数"));
            for (const auto& group : loadGroups_) {
                defaults.options.activeLoadGroupIds.push_back(group.id);
            }
            defaults.options.considerLoads = !defaults.options.activeLoadGroupIds.empty();
            syncControlsFromTask(defaults);
        }
    }
    displayTask();
}

void GlobalStabilityWindow::updateStatusBanner(const gt::analysis::AnalysisTask* task) {
    const bool running = task && task->runtimeStatus == QStringLiteral("running");

    if (running) {
        statusBadge_->setText(QCoreApplication::translate("CGCS", "求解中"));
        setDynamicProperty(statusBadge_, "tone", QStringLiteral("running"));
        statusBadge_->setToolTip(task->runtimeMessage.trimmed());
        return;
    }

    if (task && task->runtimeStatus == QStringLiteral("failed")) {
        statusBadge_->setText(QCoreApplication::translate("CGCS", "求解失败"));
        setDynamicProperty(statusBadge_, "tone", QStringLiteral("failed"));
        statusBadge_->setToolTip(task->runtimeMessage.trimmed());
        return;
    }

    if (task && task->hasResult) {
        QStringList notes;
        if (settingsDirtySinceSolve_) {
            statusBadge_->setText(QCoreApplication::translate("CGCS", "参数已更改"));
            setDynamicProperty(statusBadge_, "tone", QStringLiteral("warning"));
            notes.append(QStringLiteral("当前显示上次计算结果，点击「运行」更新结果"));
        } else {
            statusBadge_->setText(QCoreApplication::translate("CGCS", "计算完成"));
            setDynamicProperty(statusBadge_, "tone", QStringLiteral("completed"));
        }
        for (const auto& warning : task->globalStabilityResult.warnings) notes.append(warning);
        statusBadge_->setToolTip(notes.join(QLatin1Char('\n')));
        return;
    }

    if (task && !task->runtimeMessage.trimmed().isEmpty()) {
        statusBadge_->setText(QCoreApplication::translate("CGCS", "已停止"));
        setDynamicProperty(statusBadge_, "tone", QStringLiteral("warning"));
        statusBadge_->setToolTip(task->runtimeMessage.trimmed());
        return;
    }

    statusBadge_->setText(QCoreApplication::translate("CGCS", "就绪"));
    setDynamicProperty(statusBadge_, "tone", QStringLiteral("neutral"));
    statusBadge_->setToolTip({});
}

void GlobalStabilityWindow::displayTask() {
    stopPlayback();
    const auto* task = selectedTask();
    const bool running = task && task->runtimeStatus == QStringLiteral("running");
    settingsHost_->setEnabled(!running);
    run_->setEnabled(!running);
    stop_->setEnabled(running);
    monitorBtn_->setEnabled(running || convergence_ != nullptr);

    updateStatusBanner(task);

    QSignalBlocker block(tree_);
    tree_->clear();
    view_->setGuiModel(nullptr);
    view_->setReferenceModel(nullptr);
    reference_.clear();
    if (task && task->hasResult && !task->resultModel.generalizedNodes().empty()) {
        reference_ = task->resultModel;
    } else if (hasBaselineModel_) {
        reference_ = baselineModel_;
    }

    if (!task || !task->hasResult) {
        const QString pending = running ? QStringLiteral("…") : QStringLiteral("—");
        linearValue_->setText(pending);
        nonlinearValue_->setText(pending);

        displaySelection();
        fittedHadResult_ = false;
        return;
    }

    const auto& result = task->globalStabilityResult;
    QString nonlinearText = result.nonlinearComputed ? number(result.nonlinearFactor, 4) : QStringLiteral("未启用");
    if (result.nonlinearComputed && result.nonlinearIsLowerBound && std::isfinite(result.nonlinearFactor)) {
        nonlinearText.prepend(QStringLiteral("≥ "));
    }
    linearValue_->setText(number(result.linearFactor, 4));
    nonlinearValue_->setText(nonlinearText);

    auto* linear = new QTreeWidgetItem(tree_, {QStringLiteral("线性屈曲"), QString()});
    emphasize(linear);
    for (int i = 0; i < result.bucklingFactors.size(); ++i) {
        auto* item = addRow(linear, QCoreApplication::translate("CGCS", "第 %1 阶").arg(i + 1), number(result.bucklingFactors(i)));
        item->setData(0, ModeRole, i);
    }
    if (result.bucklingFactors.size() == 0 && !result.linearMessage.isEmpty()) {
        auto* note = addRow(linear, QCoreApplication::translate("CGCS", "屈曲"), QCoreApplication::translate("CGCS", "无结果"));
        note->setToolTip(0, result.linearMessage);
        note->setToolTip(1, result.linearMessage);
    }
    linear->setExpanded(result.nonlinearRuns.empty());

    QTreeWidgetItem* group = nullptr;
    if (result.nonlinearComputed) {
        group = new QTreeWidgetItem(tree_, {QStringLiteral("非线性全过程"), QString()});
        emphasize(group);
        for (int i = 0; i < int(result.nonlinearRuns.size()); ++i) {
            const auto& run = result.nonlinearRuns[i];
            const bool governing = i == result.governingRunIndex;
            const QString name = directionName(run);
            QString factor = number(run.criticalFactor);
            if (run.reachedMaxFactor) factor.prepend(QStringLiteral("≥ "));
            auto* branch = addRow(group, name, factor);
            if (governing) emphasize(branch);
            branch->setData(0, RunRole, i);
            const int frame = criticalFrame(run);
            if (frame >= 0) branch->setData(0, FrameRole, frame);
            const QString reason = gt::analysis::globalStabilityTerminationText(run.terminationReason);
            const QString details = governing ? QCoreApplication::translate("CGCS", "控制方向 · %1").arg(reason) : reason;
            branch->setToolTip(0, details);
            branch->setToolTip(1, details);
        }
        group->setExpanded(true);
    }
    QTreeWidgetItem* focus = linear;
    if (group != nullptr && result.governingRunIndex >= 0 && result.governingRunIndex < group->childCount()) {
        focus = group->child(result.governingRunIndex);
    } else if (result.bucklingFactors.size() > 0) {
        focus = linear->child(0);
    }
    tree_->setCurrentItem(focus);
    displaySelection();

    const bool shouldFit = task->id != fittedTaskId_ || !fittedHadResult_;
    fittedTaskId_ = task->id;
    fittedHadResult_ = true;
    if (shouldFit && playbackRun_ >= 0 && playbackSlider_->maximum() > 0) {
        const int end = playbackSlider_->maximum();
        playbackFrame_ = end;
        renderPlaybackFrame();
        view_->fitView();
        playbackFrame_ = 0;
        renderPlaybackFrame();
    } else if (shouldFit) {
        view_->fitView();
    }
}

void GlobalStabilityWindow::showProgress(const QString& status, const QVector<QPointF>& points, int direction) {
    stopPlayback();
    statusBadge_->setText(QCoreApplication::translate("CGCS", "求解中"));
    setDynamicProperty(statusBadge_, "tone", QStringLiteral("running"));
    if (!status.trimmed().isEmpty()) {
        statusBadge_->setToolTip(status.trimmed());
    }
    if (direction > 0) {
        curveLabel_->setText(QCoreApplication::translate("CGCS", "正在跟踪方向 %1 的荷载–位移路径").arg(direction));
        curve_->setSeries(points, QStringLiteral("位移 (m)"), QStringLiteral("λ"));
    }
}

void GlobalStabilityWindow::togglePlayback() {
    if (playbackRun_ < 0 || !play_->isEnabled()) return;
    if (!playbackPaused_) {
        pausePlayback();
        return;
    }
    if (playbackFrame_ == playbackSlider_->maximum()) {
        playbackFrame_ = 0;
        renderPlaybackFrame();
    }
    playbackPaused_ = false;
    play_->setText(QCoreApplication::translate("CGCS", "暂停"));
    playbackTimer_->start(180);
}

void GlobalStabilityWindow::pausePlayback() {
    playbackPaused_ = true;
    if (playbackTimer_ != nullptr) playbackTimer_->stop();
    play_->setText(QCoreApplication::translate("CGCS", "播放"));
}

void GlobalStabilityWindow::stopPlayback() {
    pausePlayback();
    playbackRun_ = -1;
    playbackFrame_ = 0;
    play_->setEnabled(false);
    deformationScale_->setEnabled(false);
    if (playbackSlider_ != nullptr) {
        QSignalBlocker block(playbackSlider_);
        playbackSlider_->setRange(0, 0);
        playbackSlider_->setEnabled(false);
    }
}

void GlobalStabilityWindow::startPlayback(int runIndex) {
    const auto* task = selectedTask();
    if (task == nullptr || !task->hasResult || runIndex < 0
        || runIndex >= int(task->globalStabilityResult.nonlinearRuns.size())) {
        stopPlayback();
        return;
    }
    const auto& frames = task->globalStabilityResult.nonlinearRuns[runIndex].acceptedNodeTables;
    if (frames.empty()) {
        stopPlayback();
        return;
    }
    const int count = int(frames.size());
    pausePlayback();
    playbackRun_ = runIndex;
    playbackFrame_ = 0;
    play_->setEnabled(count > 1);
    const bool hasReference = gt::mainwindow_post::buildStabilityPreviewModel(reference_, frames.front(), &playbackReference_);
    if (!hasReference) playbackReference_ = reference_;
    deformationScale_->setEnabled(hasReference && count > 1);
    {
        QSignalBlocker block(playbackSlider_);
        playbackSlider_->setEnabled(count > 1);
        playbackSlider_->setRange(0, std::max(0, count - 1));
        playbackSlider_->setValue(0);
    }
    if (playbackTimer_ == nullptr) {
        playbackTimer_ = new QTimer(this);
        connect(playbackTimer_, &QTimer::timeout, this, &GlobalStabilityWindow::advancePlayback);
    }
    renderPlaybackFrame();
}

void GlobalStabilityWindow::advancePlayback() {
    if (playbackPaused_ || playbackRun_ < 0 || playbackSlider_ == nullptr) return;
    const int count = playbackSlider_->maximum() + 1;
    if (count <= 1) return;
    if (playbackFrame_ < count - 1) ++playbackFrame_;
    renderPlaybackFrame();
    if (playbackFrame_ == count - 1) pausePlayback();
}

void GlobalStabilityWindow::renderPlaybackFrame() {
    const auto* task = selectedTask();
    if (task == nullptr || !task->hasResult || playbackRun_ < 0) return;
    const auto& result = task->globalStabilityResult;
    if (playbackRun_ >= int(result.nonlinearRuns.size())) return;
    const auto& active = result.nonlinearRuns[playbackRun_];
    const int count = int(active.acceptedNodeTables.size());
    if (count <= 0) return;
    playbackFrame_ = std::clamp(playbackFrame_, 0, count - 1);

    QVector<QVector<QPointF>> runs;
    QStringList legend;
    const gt::analysis::GlobalStabilityPathPoint* shown = nullptr;
    for (int i = 0; i < int(result.nonlinearRuns.size()); ++i) {
        const auto& run = result.nonlinearRuns[i];
        QVector<QPointF> points;
        int index = 0;
        for (const auto& point : run.path) {
            if (!point.accepted) continue;
            points.append(QPointF(point.maxDisplacement, point.loadFactor));
            if (i == playbackRun_ && index == playbackFrame_) shown = &point;
            ++index;
        }
        runs.append(points);
        const QColor color = kRunColors[i % 2];
        const QString mark = i == playbackRun_ ? QStringLiteral("●") : QStringLiteral("○");
        legend << QStringLiteral("<span style='color:%1'>%2 %3</span>").arg(color.name(), mark, directionName(run));
    }
    const auto& table = active.acceptedNodeTables[playbackFrame_];
    const auto& base = active.acceptedNodeTables.front();
    const double scale = deformationScale_->isEnabled() ? deformationScale_->value() : 1.0;
    const bool physical = gt::mainwindow_post::buildStabilityPreviewModel(playbackReference_, table, &physicalPreview_);
    bool amplified = false;
    if (physical && scale != 1.0 && table.rows() == base.rows() && table.cols() >= 4 && base.cols() >= 4) {
        gt::math::Matrix scaled = table;
        scaled.middleCols(1, 3) = base.middleCols(1, 3) + scale * (table.middleCols(1, 3) - base.middleCols(1, 3));
        amplified = gt::mainwindow_post::buildStabilityPreviewModel(playbackReference_, scaled, &preview_);
    }
    view_->setReferenceModel(physical ? &playbackReference_ : nullptr);
    view_->setGuiModel(amplified ? &preview_ : (physical ? &physicalPreview_ : &playbackReference_));
    view_->setNodalScalarStyle({});
    view_->setPreviewTexts({});
    if (physical) emit previewChanged(physicalPreview_, playbackReference_);

    QString caption = directionName(active);
    if (shown != nullptr) {
        caption += QCoreApplication::translate("CGCS", "    λ = %1    位移 %2 m")
                       .arg(number(shown->loadFactor, 4), number(shown->maxDisplacement, 4));
        if (playbackFrame_ == criticalFrame(active)) caption += QStringLiteral("    ·  临界");
    }
    if (!physical) caption = QStringLiteral("无构形");
    caption_->setText(caption);
    caption_->setToolTip(shown ? QCoreApplication::translate("CGCS", "位移为相对本方向零荷载平衡构形的最大节点位移") : QString());
    curveLabel_->setText(legend.isEmpty() ? QCoreApplication::translate("CGCS", "荷载–位移全过程曲线")
                                          : legend.join(QStringLiteral("&nbsp;&nbsp;")));
    curve_->setRuns(runs, playbackRun_, playbackFrame_, QStringLiteral("位移 (m)"), QStringLiteral("λ"));
    if (playbackSlider_->value() != playbackFrame_) {
        QSignalBlocker block(playbackSlider_);
        playbackSlider_->setValue(playbackFrame_);
    }
}

void GlobalStabilityWindow::displaySelection() {
    const auto* task = selectedTask();
    const auto* item = tree_->currentItem();
    const gt::math::Matrix* table = nullptr;
    QVector<QVector<QPointF>> runs;
    int activeRun = -1;
    int highlight = -1;
    bool modeSelected = false;

    const gt::model::GuiModel* fallbackModel =
        !reference_.generalizedNodes().empty()
            ? &reference_
            : (hasBaselineModel_ ? &baselineModel_ : nullptr);
    QString caption = fallbackModel == nullptr
                          ? QStringLiteral("暂无模型")
                          : (task && task->hasResult ? QStringLiteral("初始平衡构形") : QStringLiteral("分析基准构形"));
    QString pathLabel = QCoreApplication::translate("CGCS", "荷载–位移全过程曲线（运行后显示）");

    if (task && task->hasResult) {
        const auto& r = task->globalStabilityResult;
        int runIndex = r.governingRunIndex;
        for (auto* ancestor = item; ancestor; ancestor = ancestor->parent()) {
            if (ancestor->data(0, RunRole).isValid()) {
                runIndex = ancestor->data(0, RunRole).toInt();
                break;
            }
        }
        activeRun = runIndex;
        QStringList legend;
        for (int i = 0; i < int(r.nonlinearRuns.size()); ++i) {
            const auto& run = r.nonlinearRuns[i];
            QVector<QPointF> points;
            for (const auto& point : run.path)
                if (point.accepted) points.append(QPointF(point.maxDisplacement, point.loadFactor));
            runs.append(points);
            const QColor color = kRunColors[i % 2];
            const QString mark = i == runIndex ? QStringLiteral("●") : QStringLiteral("○");
            legend << QStringLiteral("<span style='color:%1'>%2 %3</span>")
                          .arg(color.name(), mark, directionName(run));
        }
        if (!legend.isEmpty()) pathLabel = legend.join(QStringLiteral("&nbsp;&nbsp;"));
        else pathLabel = QCoreApplication::translate("CGCS", "无非线性加载曲线");

        if (item && item->data(0, ModeRole).isValid()) {
            modeSelected = true;
            stopPlayback();
            const int mode = item->data(0, ModeRole).toInt();
            if (mode < int(r.bucklingModeNodeTables.size())) table = &r.bucklingModeNodeTables[mode];
            caption = QCoreApplication::translate("CGCS", "线性屈曲 · %1    λ = %2").arg(item->text(0), item->text(1));
            highlight = -1;
        } else if (runIndex >= 0 && runIndex < int(r.nonlinearRuns.size())
                   && !r.nonlinearRuns[runIndex].acceptedNodeTables.empty()) {
            if (playbackRun_ != runIndex) startPlayback(runIndex);
            else renderPlaybackFrame();
            return;
        }
    }

    const bool deformed = table && fallbackModel != nullptr
                          && gt::mainwindow_post::buildStabilityPreviewModel(*fallbackModel, *table, &preview_);
    view_->setReferenceModel(deformed ? fallbackModel : nullptr);
    view_->setGuiModel(deformed ? &preview_ : fallbackModel);
    view_->setNodalScalarStyle({});
    view_->setPreviewTexts({});
    if (deformed && fallbackModel != nullptr) emit previewChanged(preview_, *fallbackModel);
    if (!deformed && item && modeSelected) caption = QStringLiteral("无模态构形");
    caption_->setText(caption);
    caption_->setToolTip(modeSelected && deformed ? QCoreApplication::translate("CGCS", "屈曲振型按参考尺寸的 4% 归一化显示") : QString());
    curveLabel_->setText(pathLabel);
    if (runs.isEmpty()) curve_->setSeries({}, QStringLiteral("位移 (m)"), QStringLiteral("λ"));
    else curve_->setRuns(runs, activeRun, highlight, QStringLiteral("位移 (m)"), QStringLiteral("λ"));
}

void GlobalStabilityWindow::ensureConvergenceMonitor() {
    if (convergence_ != nullptr) return;
    convergence_ = new SolveMonitorDialog(this);
    convergence_->setAttribute(Qt::WA_DeleteOnClose, false);
    convergence_->setCloseStopsRunning(false);
    convergence_->setMonitorTitle(QCoreApplication::translate("CGCS", "求解收敛监控"));
    convergence_->installEventFilter(this);
    connect(convergence_, &SolveMonitorDialog::stopRequestedByUser, this, [this] {
        emit stopRequested(taskId_);
    });
}

void GlobalStabilityWindow::openConvergenceMonitor() {
    ensureConvergenceMonitor();
    convergenceDismissed_ = false;
    convergence_->show();
    convergence_->raise();
    convergence_->activateWindow();
}

void GlobalStabilityWindow::beginSolverConvergence() {
    ensureConvergenceMonitor();
    convergenceDismissed_ = false;
    convergence_->resetMonitor();
    convergence_->setCloseStopsRunning(false);
    convergence_->setMonitorTitle(QCoreApplication::translate("CGCS", "求解收敛监控"));
    convergence_->configurePlot(QStringLiteral("迭代"), QStringLiteral("残差"), true, false);
    convergence_->setPlotEmptyText(QStringLiteral("等待求解器迭代"));
    convergence_->setStatusText(QCoreApplication::translate("CGCS", "后台求解启动中"));
    convergence_->setTaskRunning(true);
    convergence_->resize(gt::ui::dps(680, 480));
    const QRect frame = frameGeometry();
    QPoint pos(frame.right() - convergence_->width() - gt::ui::dp(24), frame.top() + gt::ui::dp(56));
    if (QScreen* screen = this->screen()) {
        const QRect avail = screen->availableGeometry();
        pos.setX(std::clamp(pos.x(), avail.left() + 8, std::max(avail.left() + 8, avail.right() - convergence_->width() - 8)));
        pos.setY(std::clamp(pos.y(), avail.top() + 8, std::max(avail.top() + 8, avail.bottom() - convergence_->height() - 8)));
    }
    convergence_->move(pos);
    monitorBtn_->setEnabled(true);
}

void GlobalStabilityWindow::showSolverConvergence(const QString& status,
                                                  const QString& summary,
                                                  double iteration,
                                                  double residual,
                                                  bool resetSeries,
                                                  bool hasPoint) {
    ensureConvergenceMonitor();
    if (resetSeries) {
        convergence_->configurePlot(QStringLiteral("迭代"), QStringLiteral("残差"), true, false);
        convergence_->setPlotEmptyText(QStringLiteral("等待求解器迭代"));
    }
    if (!status.isEmpty()) convergence_->setStatusText(status);
    if (!summary.isEmpty()) convergence_->setSummaryText(summary);
    if (hasPoint && std::isfinite(iteration) && std::isfinite(residual)) {
        convergence_->appendPoint(iteration, residual);
    }
}

void GlobalStabilityWindow::finishSolverConvergence(const QString& status) {
    if (convergence_ == nullptr) return;
    convergence_->setTaskRunning(false);
    if (!status.isEmpty()) convergence_->setStatusText(status);
}

bool GlobalStabilityWindow::eventFilter(QObject* watched, QEvent* event) {
    if (watched == convergence_ && event->type() == QEvent::Close) {
        convergenceDismissed_ = true;
    }
    return QDialog::eventFilter(watched, event);
}
