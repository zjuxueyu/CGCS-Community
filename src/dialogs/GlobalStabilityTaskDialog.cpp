#include <QCoreApplication>
#include "dialogs/GlobalStabilityTaskDialog.h"

#include <algorithm>

#include <QAbstractItemView>
#include <QAbstractSpinBox>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QListWidgetItem>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"

namespace {

QDoubleSpinBox* makeDoubleSpin(QWidget* parent, double minimum, double maximum, int decimals, double value) {
    auto* spin = new gt::ui::SmartDoubleSpinBox(parent);
    spin->setRange(minimum, maximum);
    spin->setDecimals(decimals);
    spin->setValue(value);
    spin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    return spin;
}

} // namespace

GlobalStabilityTaskDialog::GlobalStabilityTaskDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "稳定分析参数"));
    setModal(true);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(12, 12, 12, 12);
    rootLayout->setSpacing(8);

    auto* columns = new QHBoxLayout;
    columns->setSpacing(16);
    auto* left = new QVBoxLayout;
    auto* right = new QVBoxLayout;
    right->setSpacing(8);

    auto* nameForm = new QFormLayout;
    nameForm->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    nameEdit_ = new QLineEdit(this);
    nameEdit_->setPlaceholderText(QCoreApplication::translate("CGCS", "整体稳定系数"));
    nameForm->addRow(QCoreApplication::translate("CGCS", "任务名"), nameEdit_);
    left->addLayout(nameForm);
    auto* loadsLabel = new QLabel(QCoreApplication::translate("CGCS", "荷载组 · λ = 1"), this);
    loadsLabel->setToolTip(QCoreApplication::translate("CGCS", "所选设计荷载组同步放大。"));
    left->addWidget(loadsLabel);
    loadGroupList_ = new QListWidget(this);
    loadGroupList_->setSelectionMode(QAbstractItemView::NoSelection);
    loadGroupList_->setMinimumHeight(160);
    loadGroupList_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    left->addWidget(loadGroupList_, 1);

    auto tune = [](QFormLayout* form) {
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setHorizontalSpacing(12);
        form->setVerticalSpacing(6);
    };
    auto* linearBox = new QGroupBox(QCoreApplication::translate("CGCS", "线性屈曲"), this);
    auto* linearForm = new QFormLayout(linearBox);
    tune(linearForm);
    modeCountSpin_ = new gt::ui::SmartSpinBox(linearBox);
    modeCountSpin_->setRange(1, 100);
    modeCountSpin_->setValue(6);
    linearForm->addRow(QCoreApplication::translate("CGCS", "模态数"), modeCountSpin_);
    eigenSolverCombo_ = new gt::ui::SmartComboBox(linearBox);
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "自动"), QStringLiteral("auto"));
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "稀疏 Lanczos"), QStringLiteral("sparse"));
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "稠密"), QStringLiteral("dense"));
    eigenSolverCombo_->setToolTip(
        QCoreApplication::translate("CGCS", "自动：投影自由度 ≤ %1 时用稠密分解，否则用稀疏 Lanczos。")
            .arg(gt::analysis::kGlobalStabilityAutoDenseDofLimit));
    linearForm->addRow(QCoreApplication::translate("CGCS", "求解器"), eigenSolverCombo_);
    right->addWidget(linearBox);

    auto* defectBox = new QGroupBox(QCoreApplication::translate("CGCS", "初始缺陷"), this);
    auto* defectForm = new QFormLayout(defectBox);
    tune(defectForm);
    imperfectionModeCombo_ = new gt::ui::SmartComboBox(defectBox);
    imperfectionModeCombo_->addItem(QCoreApplication::translate("CGCS", "一阶屈曲模态"), QStringLiteral("first_mode"));
    imperfectionModeCombo_->addItem(QCoreApplication::translate("CGCS", "无缺陷"), QStringLiteral("none"));
    defectForm->addRow(QCoreApplication::translate("CGCS", "形状"), imperfectionModeCombo_);
    spanDivisorSpin_ = makeDoubleSpin(defectBox, 1.0, 100000.0, 0, 300.0);
    spanDivisorSpin_->setPrefix(QCoreApplication::translate("CGCS", "跨度 / "));
    spanDivisorSpin_->setToolTip(QCoreApplication::translate("CGCS", "JGJ 7：缺陷最大值取网壳跨度的 1/300。指定幅值后此项不生效。"));
    defectForm->addRow(QCoreApplication::translate("CGCS", "跨度比"), spanDivisorSpin_);
    amplitudeSpin_ = makeDoubleSpin(defectBox, 0.0, 1000.0, 4, 0.0);
    amplitudeSpin_->setSuffix(QStringLiteral(" m"));
    amplitudeSpin_->setSpecialValueText(QStringLiteral("按跨度比例"));
    amplitudeSpin_->setToolTip(QCoreApplication::translate("CGCS", "大于 0 时直接采用该幅值，不再按跨度比例。"));
    defectForm->addRow(QCoreApplication::translate("CGCS", "幅值"), amplitudeSpin_);
    bothSignsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "双向缺陷"), defectBox);
    bothSignsCheck_->setToolTip(QCoreApplication::translate("CGCS", "计算正、负方向，取较小的稳定系数。"));
    bothSignsCheck_->setChecked(true);
    defectForm->addRow(bothSignsCheck_);
    right->addWidget(defectBox);

    auto* searchBox = new QGroupBox(QCoreApplication::translate("CGCS", "加载控制"), this);
    auto* searchForm = new QFormLayout(searchBox);
    tune(searchForm);
    maxFactorSpin_ = makeDoubleSpin(searchBox, 0.0, 10000.0, 3, 0.0);
    maxFactorSpin_->setSpecialValueText(QStringLiteral("自动"));
    maxFactorSpin_->setToolTip(QCoreApplication::translate("CGCS", "自动：按线性稳定系数估计搜索上限。"));
    searchForm->addRow(QCoreApplication::translate("CGCS", "最大 λ"), maxFactorSpin_);
    initialIncrementSpin_ = makeDoubleSpin(searchBox, 0.0, 1000.0, 4, 0.0);
    initialIncrementSpin_->setSpecialValueText(QStringLiteral("自动"));
    initialIncrementSpin_->setToolTip(QCoreApplication::translate("CGCS", "自动：最大荷载系数 / 15。"));
    searchForm->addRow(QCoreApplication::translate("CGCS", "初始步长"), initialIncrementSpin_);
    toleranceSpin_ = makeDoubleSpin(searchBox, 0.01, 20.0, 2, 1.0);
    toleranceSpin_->setSuffix(QStringLiteral(" %"));
    searchForm->addRow(QCoreApplication::translate("CGCS", "峰值精度"), toleranceSpin_);
    maxSolvesSpin_ = new gt::ui::SmartSpinBox(searchBox);
    maxSolvesSpin_->setRange(5, 1000);
    maxSolvesSpin_->setValue(80);
    searchForm->addRow(QCoreApplication::translate("CGCS", "步数上限"), maxSolvesSpin_);
    maxSolvesSpin_->setToolTip(QCoreApplication::translate("CGCS", "每个缺陷方向的最大求解次数。"));
    right->addWidget(searchBox);
    right->addStretch(1);

    columns->addLayout(left, 2);
    columns->addLayout(right, 3);
    auto* body = new QWidget(this);
    body->setLayout(columns);
    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidget(body);
    rootLayout->addWidget(scroll, 1);

    connect(imperfectionModeCombo_, &QComboBox::currentIndexChanged, this, [this](int) {
        updateImperfectionControls();
    });
    connect(amplitudeSpin_, &QDoubleSpinBox::valueChanged, this, [this](double) {
        updateImperfectionControls();
    });

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    if (auto* ok = buttonBox->button(QDialogButtonBox::Ok)) ok->setDefault(true);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &GlobalStabilityTaskDialog::validateAndAccept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(760, 520), 18, false);
}

void GlobalStabilityTaskDialog::setTask(const gt::analysis::AnalysisTask& task) {
    task_ = task.typeKey == QStringLiteral("globalstability")
                ? task
                : gt::analysis::makeGlobalStabilityTask(task.id, task.name);
    const gt::analysis::GlobalStabilityOptions& options = task_.globalStabilityOptions;
    nameEdit_->setText(task_.name);
    modeCountSpin_->setValue(std::max(1, options.bucklingModeCount));
    const int solverIdx = eigenSolverCombo_->findData(options.eigenSolver.trimmed().toLower());
    eigenSolverCombo_->setCurrentIndex(solverIdx >= 0 ? solverIdx : 0);
    const int modeIdx = imperfectionModeCombo_->findData(options.imperfectionMode.trimmed().toLower());
    imperfectionModeCombo_->setCurrentIndex(modeIdx >= 0 ? modeIdx : 0);
    spanDivisorSpin_->setValue(options.imperfectionSpanDivisor > 0.0 ? options.imperfectionSpanDivisor : 300.0);
    amplitudeSpin_->setValue(std::max(0.0, options.imperfectionAmplitude));
    bothSignsCheck_->setChecked(options.imperfectionBothSigns);
    maxFactorSpin_->setValue(std::max(0.0, options.maxLoadFactor));
    initialIncrementSpin_->setValue(std::max(0.0, options.initialLoadIncrement));
    toleranceSpin_->setValue(std::clamp(options.loadFactorTolerance * 100.0, 0.01, 20.0));
    maxSolvesSpin_->setValue(std::max(5, options.maxNonlinearSolves));
    updateImperfectionControls();
    rebuildLoadGroupList();
}

void GlobalStabilityTaskDialog::setLoadGroupOptions(const std::vector<LoadGroupOption>& groups) {
    loadGroups_ = groups;
    rebuildLoadGroupList();
}

std::vector<int> GlobalStabilityTaskDialog::checkedLoadGroupIds() const {
    std::vector<int> ids;
    for (int row = 0; row < loadGroupList_->count(); ++row) {
        const QListWidgetItem* item = loadGroupList_->item(row);
        if (item != nullptr && item->checkState() == Qt::Checked) {
            ids.push_back(item->data(Qt::UserRole).toInt());
        }
    }
    return ids;
}

void GlobalStabilityTaskDialog::rebuildLoadGroupList() {
    loadGroupList_->clear();
    if (loadGroups_.empty()) {
        auto* empty = new QListWidgetItem(QCoreApplication::translate("CGCS", "当前模型没有荷载组"), loadGroupList_);
        empty->setFlags(Qt::NoItemFlags);
        return;
    }
    for (const LoadGroupOption& group : loadGroups_) {
        const bool selfWeight =
            group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0;
        auto* item = new QListWidgetItem(
            selfWeight
                ? QCoreApplication::translate("CGCS", "自重（自动）")
                : (group.autoGenerated ? QCoreApplication::translate("CGCS", "%1（自动）").arg(group.name) : group.name),
            loadGroupList_);
        item->setData(Qt::UserRole, group.id);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
        const bool checked =
            std::find(task_.options.activeLoadGroupIds.begin(),
                      task_.options.activeLoadGroupIds.end(),
                      group.id) != task_.options.activeLoadGroupIds.end();
        item->setCheckState(checked ? Qt::Checked : Qt::Unchecked);
    }
}

void GlobalStabilityTaskDialog::updateImperfectionControls() {
    const bool withImperfection =
        imperfectionModeCombo_->currentData().toString() == QStringLiteral("first_mode");
    const bool customAmplitude = withImperfection && amplitudeSpin_->value() > 0.0;
    spanDivisorSpin_->setEnabled(withImperfection && !customAmplitude);
    amplitudeSpin_->setEnabled(withImperfection);
    bothSignsCheck_->setEnabled(withImperfection);
}

void GlobalStabilityTaskDialog::validateAndAccept() {
    if (checkedLoadGroupIds().empty()) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "整体稳定系数"),
                             QCoreApplication::translate("CGCS", "请至少勾选一个荷载组。"));
        return;
    }
    accept();
}

gt::analysis::AnalysisTask GlobalStabilityTaskDialog::resultTask() const {
    gt::analysis::AnalysisTask result = task_;
    result.typeKey = QStringLiteral("globalstability");
    result.name = !nameEdit_->text().trimmed().isEmpty() ? nameEdit_->text().trimmed()
                                                         : QStringLiteral("整体稳定系数");
    gt::analysis::GlobalStabilityOptions& options = result.globalStabilityOptions;
    options.bucklingModeCount = modeCountSpin_->value();
    options.eigenSolver = eigenSolverCombo_->currentData().toString();
    options.computeNonlinear = true;
    options.imperfectionMode = imperfectionModeCombo_->currentData().toString();
    options.imperfectionSpanDivisor = spanDivisorSpin_->value();
    options.imperfectionAmplitude = amplitudeSpin_->value();
    options.imperfectionBothSigns = bothSignsCheck_->isChecked();
    options.maxLoadFactor = maxFactorSpin_->value();
    options.initialLoadIncrement = initialIncrementSpin_->value();
    options.loadFactorTolerance = toleranceSpin_->value() / 100.0;
    options.maxNonlinearSolves = maxSolvesSpin_->value();

    if (result.options.solverAlgorithm.trimmed().isEmpty()) {
        result.options.solverAlgorithm = gt::analysis::defaultStaticOptions().solverAlgorithm;
    }
    if (result.options.residualTolerance <= 0.0) {
        result.options.residualTolerance = gt::analysis::defaultStaticOptions().residualTolerance;
    }
    if (result.options.stepTolerance <= 0.0) {
        result.options.stepTolerance = gt::analysis::defaultStaticOptions().stepTolerance;
    }
    result.options.activeLoadGroupIds = checkedLoadGroupIds();
    result.options.considerLoads = !result.options.activeLoadGroupIds.empty();
    result.options.considerSelfWeight = false;  // 自重以荷载组形式在列表中勾选
    result.runtimeStatus = QStringLiteral("pending");
    result.runtimeMessage.clear();
    result.hasResult = false;
    result.globalStabilityResult = gt::analysis::GlobalStabilityResult();
    result.result = gt::analysis::FormFindingResult();
    result.resultModel.clear();
    return result;
}
