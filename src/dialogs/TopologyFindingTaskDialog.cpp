#include <QCoreApplication>
#include "dialogs/TopologyFindingTaskDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFont>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSignalBlocker>
#include <QStringList>
#include <QVBoxLayout>
#include <algorithm>
#include <array>
#include <cmath>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

namespace {

gt::ui::SmartDoubleSpinBox* makeSpin(QWidget* parent, double minimum, double maximum, int decimals, const QString& toolTip) {
    auto* spin = new gt::ui::SmartDoubleSpinBox(parent);
    spin->setRange(minimum, maximum);
    spin->setDecimals(decimals);
    spin->setToolTip(toolTip);
    return spin;
}

QFormLayout* makeForm() {
    auto* form = new QFormLayout();
    form->setHorizontalSpacing(12);
    form->setVerticalSpacing(8);
    return form;
}

bool sameValue(double value, double reference) {
    return std::abs(value - reference) <= 1.0e-12 * std::max(1.0, std::abs(reference));
}

// Names of the advanced options that differ from their defaults.
QStringList changedAdvancedOptions(const gt::analysis::TopologyFindingOptions& options) {
    const gt::analysis::TopologyFindingOptions defaults = gt::analysis::defaultTopologyFindingOptions();
    QStringList changed;
    if (!sameValue(options.symmetryTolerance, defaults.symmetryTolerance)) {
        changed << QStringLiteral("对称容差");
    }
    if (!sameValue(options.forceFindingSingularTolerance, defaults.forceFindingSingularTolerance)) {
        changed << QStringLiteral("秩容差");
    }
    if (!sameValue(options.nonzeroForceTolerance, defaults.nonzeroForceTolerance)) {
        changed << QStringLiteral("零内力容差");
    }
    if (!sameValue(options.stabilityEigenvalueTolerance, defaults.stabilityEigenvalueTolerance)) {
        changed << QStringLiteral("刚度特征值容差");
    }
    if (options.enableCollisionFilter != defaults.enableCollisionFilter) {
        changed << QStringLiteral("碰撞过滤");
    }
    if (!sameValue(options.collisionTolerance, defaults.collisionTolerance)) {
        changed << QStringLiteral("净距");
    }
    return changed;
}

} // namespace

TopologyFindingTaskDialog::TopologyFindingTaskDialog(QWidget* parent)
    : QDialog(parent)
    , options_(gt::analysis::defaultTopologyFindingOptions()) {
    setWindowTitle(QCoreApplication::translate("CGCS", "拓扑寻找"));
    setModal(true);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(16, 14, 16, 14);
    rootLayout->setSpacing(8);

    auto* titleLabel = new QLabel(QCoreApplication::translate("CGCS", "刚体张拉整体拓扑寻找"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    titleLabel->setToolTip(
        QCoreApplication::translate("CGCS", "在刚体锚点之间寻找构件最少、全部受拉且预应力稳定的自平衡连接方式；可保留已有撑杆和索。"));
    rootLayout->addWidget(titleLabel);

    // Two columns: basics and the exact search on the left, kept members and the search
    // parameters on the right.
    auto* columns = new QHBoxLayout();
    columns->setSpacing(12);
    auto* leftColumn = new QVBoxLayout();
    leftColumn->setSpacing(8);
    auto* rightColumn = new QVBoxLayout();
    rightColumn->setSpacing(8);
    columns->addLayout(leftColumn, 1);
    columns->addLayout(rightColumn, 1);
    rootLayout->addLayout(columns);

    auto* generalForm = makeForm();
    nameEdit_ = new QLineEdit(this);
    generalForm->addRow(QCoreApplication::translate("CGCS", "任务名称"), nameEdit_);
    candidateEaSpin_ = makeSpin(this, 1.0e-8, 1.0e12, 8, QStringLiteral("生成构件的轴向刚度 EA"));
    generalForm->addRow(QCoreApplication::translate("CGCS", "构件 EA"), candidateEaSpin_);
    targetForceSpin_ = makeSpin(this, 1.0e-8, 1.0e12, 8, QStringLiteral("自应力缩放后的最大构件内力"));
    generalForm->addRow(QCoreApplication::translate("CGCS", "最大内力"), targetForceSpin_);
    auto* generalBox = new QGroupBox(QCoreApplication::translate("CGCS", "基本"), this);
    generalBox->setLayout(generalForm);
    leftColumn->addWidget(generalBox);

    // Exact search: time limit and objectives (one or several, weighted when several).
    auto* exactForm = makeForm();
    mipTimeSpin_ = makeSpin(this, 0.0, 3600.0, 1, QStringLiteral("混合整数规划（精确搜索）的时间上限；0 表示只用快速启发式"));
    mipTimeSpin_->setSuffix(QStringLiteral(" s"));
    mipTimeSpin_->setSpecialValueText(QStringLiteral("关闭（仅启发式）"));
    exactForm->addRow(QCoreApplication::translate("CGCS", "时间上限"), mipTimeSpin_);
    const QString objectiveNote =
        QStringLiteral("\n构件数不超过启发式结果；多选时各项以启发式结果为基准归一化后按权重相加。");
    const auto addObjective = [&](const QString& text, const QString& toolTip, QCheckBox** check, gt::ui::SmartDoubleSpinBox** weight) {
        *check = new QCheckBox(text, this);
        (*check)->setToolTip(toolTip + objectiveNote);
        *weight = makeSpin(this, 0.0, 1000.0, 3, QStringLiteral("该目标在加权和中的权重（选择多个目标时生效）"));
        auto* row = new QHBoxLayout();
        row->addWidget(*check, 1);
        auto* weightLabel = new QLabel(QCoreApplication::translate("CGCS", "权重"), this);
        weightLabel->setBuddy(*weight);
        row->addWidget(weightLabel, 0);
        row->addWidget(*weight, 0);
        exactForm->addRow(row);
        connect(*check, &QCheckBox::toggled, this, [this, check](bool) { updateObjectiveWidgets(*check); });
    };
    addObjective(QStringLiteral("加权构件数与长度"),
                 QStringLiteral("构件数（压杆乘代价系数）加长度惩罚，即启发式阶段的代价；越小越省"),
                 &objectiveCostCheck_, &objectiveCostWeightSpin_);
    addObjective(QStringLiteral("内力均匀性"),
                 QStringLiteral("最大/最小内力比（不含保留撑杆）；越小越均匀"),
                 &objectiveForceCheck_, &objectiveForceWeightSpin_);
    addObjective(QStringLiteral("方向均匀性"),
                 QStringLiteral("各节点（刚体）所受构件力的方向是否偏向一侧、是否有方向缺少构件（索为拉、撑杆为推），"
                                "按所有节点平均；2 根反向、3 根共面互成 120°、4 根呈正四面体时最均匀"),
                 &objectiveDirectionCheck_, &objectiveDirectionWeightSpin_);
    auto* exactBox = new QGroupBox(QCoreApplication::translate("CGCS", "精确搜索"), this);
    exactBox->setLayout(exactForm);
    leftColumn->addWidget(exactBox);
    leftColumn->addStretch(1);

    auto* existingRow = new QHBoxLayout();
    existingRow->setContentsMargins(10, 6, 10, 6);
    keepStrutsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "保留已有撑杆"), this);
    keepStrutsCheck_->setToolTip(QStringLiteral(
        "模型中的两节点撑杆单元保留在结果中：搜索时视为不可伸长的刚性杆，压力与新构件一同求出，\n"
        "且不低于索内力带的下限（最大索力 / 最大最小内力比）；撑杆不计入内力比。\n"
        "关闭时已有撑杆在搜索前被删除。"));
    existingRow->addWidget(keepStrutsCheck_);
    keepCablesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "保留已有索"), this);
    keepCablesCheck_->setToolTip(QStringLiteral(
        "模型中的两节点索作为固定构件保留在结果中并必须受拉，内力计入内力比；搜索只补充新的构件。\n"
        "关闭时已有索在搜索前被删除。"));
    existingRow->addWidget(keepCablesCheck_);
    existingRow->addStretch(1);
    auto* existingBox = new QGroupBox(QCoreApplication::translate("CGCS", "已有构件"), this);
    existingBox->setLayout(existingRow);
    rightColumn->addWidget(existingBox);

    auto* searchForm = makeForm();
    supportReactionsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "考虑支座反力（不要求自平衡）"), this);
    supportReactionsCheck_->setToolTip(
        QCoreApplication::translate("CGCS", "关闭时忽略模型支座，结果必须自平衡且作为自由体稳定；开启时支座参与平衡并约束结构。"));
    searchForm->addRow(supportReactionsCheck_);
    allowStrutsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "允许刚体间压杆"), this);
    allowStrutsCheck_->setToolTip(QCoreApplication::translate("CGCS", "关闭时刚体是唯一的受压构件，生成的构件全部为索。"));
    strutCostLabel_ = new QLabel(QCoreApplication::translate("CGCS", "压杆代价系数"), this);
    strutCostSpin_ = makeSpin(this, 1.0, 1000.0, 2, QStringLiteral("一根压杆相当于多少根索的代价；越大越倾向于只用索"));
    auto* strutRow = new QHBoxLayout();
    strutRow->addWidget(allowStrutsCheck_, 0);
    strutRow->addSpacing(8);
    strutRow->addWidget(strutCostLabel_, 0);
    strutRow->addWidget(strutCostSpin_, 1);
    searchForm->addRow(strutRow);
    connect(allowStrutsCheck_, &QCheckBox::toggled, strutCostSpin_, &QWidget::setEnabled);
    connect(allowStrutsCheck_, &QCheckBox::toggled, strutCostLabel_, &QWidget::setEnabled);
    maxForceRatioSpin_ = makeSpin(this, 1.0, 1.0e6, 2, QStringLiteral("最大内力与最小内力之比的上限，控制内力均匀性"));
    searchForm->addRow(QCoreApplication::translate("CGCS", "最大/最小内力比"), maxForceRatioSpin_);
    stabilityMarginSpin_ = makeSpin(this, 0.0, 10.0, 6, QStringLiteral("每个无穷小机构所需的预应力刚度，相对于 最小内力/平均长度；越大结构越刚，可能需要更多构件"));
    searchForm->addRow(QCoreApplication::translate("CGCS", "预应力稳定裕度"), stabilityMarginSpin_);
    lengthPenaltySpin_ = makeSpin(this, 0.0, 100.0, 3, QStringLiteral("构件数相同时偏好较短构件的权重"));
    searchForm->addRow(QCoreApplication::translate("CGCS", "长度惩罚权重"), lengthPenaltySpin_);
    symmetryCombo_ = new QComboBox(this);
    symmetryCombo_->addItem(QCoreApplication::translate("CGCS", "不考虑"), QStringLiteral("none"));
    symmetryCombo_->addItem(QCoreApplication::translate("CGCS", "旋转对称"), QStringLiteral("rotation"));
    symmetryCombo_->addItem(QCoreApplication::translate("CGCS", "镜像对称"), QStringLiteral("mirror"));
    symmetryCombo_->addItem(QCoreApplication::translate("CGCS", "旋转 + 镜像"), QStringLiteral("all"));
    symmetryCombo_->setToolTip(QStringLiteral(
        "自动识别锚点（及参与平衡的支座）的对称性，对称位置的构件同时选用且内力相等。\n"
        "搜索更快、结果更规则；镜像对称会排除扭转（手性）布置，可能需要更多构件。"));
    searchForm->addRow(QCoreApplication::translate("CGCS", "对称约束"), symmetryCombo_);
    perAnchorSpin_ = makeSpin(this, 0.0, 100000.0, 0, QStringLiteral("每个锚点保留的最短候选构件数；0 表示自动（候选超过 6000 时才限制）。\n越小搜索越快，但可能漏掉需要长构件的布置"));
    perAnchorSpin_->setSpecialValueText(QStringLiteral("自动"));
    searchForm->addRow(QCoreApplication::translate("CGCS", "每锚点候选数上限"), perAnchorSpin_);
    auto* searchBox = new QGroupBox(QCoreApplication::translate("CGCS", "拓扑搜索"), this);
    searchBox->setLayout(searchForm);
    rightColumn->addWidget(searchBox);
    rightColumn->addStretch(1);

    auto* bottomRow = new QHBoxLayout();
    advancedSummaryLabel_ = new QLabel(this);
    advancedSummaryLabel_->setWordWrap(true);
    bottomRow->addWidget(advancedSummaryLabel_, 1);
    auto* advancedButton = new QPushButton(QCoreApplication::translate("CGCS", "高级参数…"), this);
    advancedButton->setToolTip(QCoreApplication::translate("CGCS", "对称容差、数值容差与碰撞过滤"));
    bottomRow->addWidget(advancedButton, 0);
    connect(advancedButton, &QPushButton::clicked, this, [this]() { openAdvancedSettings(); });
    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    bottomRow->addSpacing(12);
    bottomRow->addWidget(buttonBox, 0);
    rootLayout->addLayout(bottomRow);

    updateAdvancedSummary();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(780, 0), 18, false);
}

void TopologyFindingTaskDialog::setTask(const gt::design::ParameterDesignTask& task) {
    task_ = gt::design::ParameterDesignTask();
    task_.id = task.id;
    task_.typeKey = task.typeKey;
    task_.stepKey = task.stepKey;
    task_.name = task.name;

    const gt::analysis::TopologyFindingOptions& source = task.topologyFindingOptions;
    gt::analysis::TopologyFindingOptions& target = options_;
    target = gt::analysis::defaultTopologyFindingOptions();
    if (source.candidateElementEA > 0.0) {
        target.candidateElementEA = source.candidateElementEA;
    }
    if (source.targetElementForce > 0.0) {
        target.targetElementForce = source.targetElementForce;
    }
    if (source.maxForceRatio >= 1.0) {
        target.maxForceRatio = source.maxForceRatio;
    }
    if (source.lengthPenaltyWeight >= 0.0) {
        target.lengthPenaltyWeight = source.lengthPenaltyWeight;
    }
    target.allowStrutMembers = source.allowStrutMembers;
    if (source.strutCostFactor >= 1.0) {
        target.strutCostFactor = source.strutCostFactor;
    }
    target.useSupportReactions = source.useSupportReactions;
    target.keepExistingStruts = source.keepExistingStruts;
    target.keepExistingCables = source.keepExistingCables;
    target.maxCandidatesPerAnchor = std::max(0, source.maxCandidatesPerAnchor);
    if (source.mipTimeLimitSeconds >= 0.0) {
        target.mipTimeLimitSeconds = source.mipTimeLimitSeconds;
    }
    if (source.stabilityMargin >= 0.0) {
        target.stabilityMargin = source.stabilityMargin;
    }
    if (source.forceFindingSingularTolerance > 0.0) {
        target.forceFindingSingularTolerance = source.forceFindingSingularTolerance;
    }
    if (source.nonzeroForceTolerance >= 0.0) {
        target.nonzeroForceTolerance = source.nonzeroForceTolerance;
    }
    if (source.stabilityEigenvalueTolerance > 0.0) {
        target.stabilityEigenvalueTolerance = source.stabilityEigenvalueTolerance;
    }
    if (source.collisionTolerance > 0.0) {
        target.collisionTolerance = source.collisionTolerance;
    }
    target.enableCollisionFilter = source.enableCollisionFilter;
    target.symmetry = source.symmetry;
    if (source.symmetryTolerance > 0.0) {
        target.symmetryTolerance = source.symmetryTolerance;
    }

    nameEdit_->setText(task.name);
    candidateEaSpin_->setValue(target.candidateElementEA);
    targetForceSpin_->setValue(target.targetElementForce);
    keepStrutsCheck_->setChecked(target.keepExistingStruts);
    keepCablesCheck_->setChecked(target.keepExistingCables);
    supportReactionsCheck_->setChecked(target.useSupportReactions);
    allowStrutsCheck_->setChecked(target.allowStrutMembers);
    strutCostSpin_->setValue(target.strutCostFactor);
    strutCostSpin_->setEnabled(target.allowStrutMembers);
    strutCostLabel_->setEnabled(target.allowStrutMembers);
    maxForceRatioSpin_->setValue(target.maxForceRatio);
    stabilityMarginSpin_->setValue(target.stabilityMargin);
    lengthPenaltySpin_->setValue(target.lengthPenaltyWeight);
    perAnchorSpin_->setValue(target.maxCandidatesPerAnchor);
    const int symmetryIndex = symmetryCombo_->findData(target.symmetry.trimmed().toLower());
    symmetryCombo_->setCurrentIndex(symmetryIndex >= 0 ? symmetryIndex : 0);
    mipTimeSpin_->setValue(target.mipTimeLimitSeconds);
    {
        const QSignalBlocker blockCost(objectiveCostCheck_);
        const QSignalBlocker blockUniformity(objectiveForceCheck_);
        const QSignalBlocker blockCoverage(objectiveDirectionCheck_);
        objectiveCostCheck_->setChecked(source.objectiveCost);
        objectiveForceCheck_->setChecked(source.objectiveForceUniformity);
        objectiveDirectionCheck_->setChecked(source.objectiveDirectionUniformity);
    }
    objectiveCostWeightSpin_->setValue(source.objectiveCostWeight >= 0.0 ? source.objectiveCostWeight : 1.0);
    objectiveForceWeightSpin_->setValue(source.objectiveForceUniformityWeight >= 0.0 ? source.objectiveForceUniformityWeight : 1.0);
    objectiveDirectionWeightSpin_->setValue(source.objectiveDirectionUniformityWeight >= 0.0 ? source.objectiveDirectionUniformityWeight : 1.0);
    updateObjectiveWidgets(nullptr);
    updateAdvancedSummary();
}

void TopologyFindingTaskDialog::updateObjectiveWidgets(QCheckBox* changed) {
    const std::array<QCheckBox*, 3> checks = {objectiveCostCheck_, objectiveForceCheck_, objectiveDirectionCheck_};
    const std::array<gt::ui::SmartDoubleSpinBox*, 3> weights = {objectiveCostWeightSpin_, objectiveForceWeightSpin_,
                                                               objectiveDirectionWeightSpin_};
    int selected = 0;
    for (QCheckBox* check : checks) {
        selected += check->isChecked() ? 1 : 0;
    }
    if (selected == 0) {
        // Keep at least one objective: re-select the one just cleared (or the first).
        QCheckBox* keep = changed != nullptr ? changed : objectiveCostCheck_;
        const QSignalBlocker blocker(keep);
        keep->setChecked(true);
        selected = 1;
    }
    for (std::size_t i = 0; i < checks.size(); ++i) {
        weights[i]->setEnabled(selected > 1 && checks[i]->isChecked());
    }
    // The "权重" labels grey out with their spin boxes.
    for (QLabel* label : findChildren<QLabel*>()) {
        if (std::find(weights.begin(), weights.end(), label->buddy()) != weights.end()) {
            label->setEnabled(label->buddy()->isEnabled());
        }
    }
}

gt::design::ParameterDesignTask TopologyFindingTaskDialog::resultTask() const {
    gt::design::ParameterDesignTask task = task_;
    task.name = nameEdit_->text().trimmed();
    if (task.name.isEmpty()) {
        task.name = QStringLiteral("Topology finding");
    }
    gt::analysis::TopologyFindingOptions& options = task.topologyFindingOptions;
    options = options_;
    options.candidateElementEA = candidateEaSpin_->value();
    options.targetElementForce = targetForceSpin_->value();
    options.keepExistingStruts = keepStrutsCheck_->isChecked();
    options.keepExistingCables = keepCablesCheck_->isChecked();
    options.useSupportReactions = supportReactionsCheck_->isChecked();
    options.allowStrutMembers = allowStrutsCheck_->isChecked();
    options.strutCostFactor = strutCostSpin_->value();
    options.maxForceRatio = maxForceRatioSpin_->value();
    options.stabilityMargin = stabilityMarginSpin_->value();
    options.lengthPenaltyWeight = lengthPenaltySpin_->value();
    options.maxCandidatesPerAnchor = static_cast<int>(perAnchorSpin_->value());
    options.symmetry = symmetryCombo_->currentData().toString();
    options.mipTimeLimitSeconds = mipTimeSpin_->value();
    options.objectiveCost = objectiveCostCheck_->isChecked();
    options.objectiveForceUniformity = objectiveForceCheck_->isChecked();
    options.objectiveDirectionUniformity = objectiveDirectionCheck_->isChecked();
    options.objectiveCostWeight = objectiveCostWeightSpin_->value();
    options.objectiveForceUniformityWeight = objectiveForceWeightSpin_->value();
    options.objectiveDirectionUniformityWeight = objectiveDirectionWeightSpin_->value();
    return task;
}

void TopologyFindingTaskDialog::updateAdvancedSummary() {
    if (advancedSummaryLabel_ == nullptr) {
        return;
    }
    const QStringList changed = changedAdvancedOptions(options_);
    advancedSummaryLabel_->setText(changed.isEmpty()
                                       ? QCoreApplication::translate("CGCS", "高级参数均为默认值")
                                       : QCoreApplication::translate("CGCS", "高级参数已修改：%1").arg(changed.join(QStringLiteral("、"))));
}

void TopologyFindingTaskDialog::openAdvancedSettings() {
    QDialog dialog(this);
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "拓扑寻找高级参数"));
    dialog.setModal(true);
    auto* layout = new QVBoxLayout(&dialog);
    layout->setContentsMargins(16, 16, 16, 16);
    layout->setSpacing(10);

    auto* hint = new QLabel(QCoreApplication::translate("CGCS", "一般无需修改：对称容差只在开启对称约束时生效，其余是数值判断和碰撞过滤的细节。"), &dialog);
    hint->setWordWrap(true);
    layout->addWidget(hint);

    auto* searchForm = makeForm();
    auto* symmetryToleranceSpin = makeSpin(&dialog, 1.0e-12, 1.0e-1, 12, QStringLiteral("识别对称时允许的坐标偏差，相对于模型半径（仅在开启对称约束时生效）"));
    symmetryToleranceSpin->setEnabled(symmetryCombo_->currentIndex() > 0);
    searchForm->addRow(QCoreApplication::translate("CGCS", "对称容差"), symmetryToleranceSpin);
    auto* searchBox = new QGroupBox(QCoreApplication::translate("CGCS", "对称"), &dialog);
    searchBox->setLayout(searchForm);
    layout->addWidget(searchBox);

    auto* stabilityForm = makeForm();
    auto* rankToleranceSpin = makeSpin(&dialog, 1.0e-14, 1.0e-2, 12, QStringLiteral("平衡矩阵与机构空间的相对秩容差"));
    stabilityForm->addRow(QCoreApplication::translate("CGCS", "秩容差"), rankToleranceSpin);
    auto* nonzeroForceToleranceSpin = makeSpin(&dialog, 0.0, 1.0, 12, QStringLiteral("内力低于 最大内力×该值 的构件视为不存在"));
    stabilityForm->addRow(QCoreApplication::translate("CGCS", "零内力容差"), nonzeroForceToleranceSpin);
    auto* stabilityEigenToleranceSpin = makeSpin(&dialog, 1.0e-14, 1.0, 12, QStringLiteral("最终切线刚度判稳的特征值阈值"));
    stabilityForm->addRow(QCoreApplication::translate("CGCS", "刚度特征值容差"), stabilityEigenToleranceSpin);
    auto* stabilityBox = new QGroupBox(QCoreApplication::translate("CGCS", "数值容差"), &dialog);
    stabilityBox->setLayout(stabilityForm);
    layout->addWidget(stabilityBox);

    auto* collisionForm = makeForm();
    auto* collisionCheck = new QCheckBox(QCoreApplication::translate("CGCS", "过滤穿过刚体或已有撑杆的候选构件"), &dialog);
    collisionForm->addRow(QString(), collisionCheck);
    auto* collisionToleranceSpin = makeSpin(&dialog, 1.0e-14, 1.0, 12, QStringLiteral("构件与其他刚体之间的最小净距"));
    collisionForm->addRow(QCoreApplication::translate("CGCS", "净距"), collisionToleranceSpin);
    auto* collisionBox = new QGroupBox(QCoreApplication::translate("CGCS", "碰撞过滤"), &dialog);
    collisionBox->setLayout(collisionForm);
    layout->addWidget(collisionBox);
    connect(collisionCheck, &QCheckBox::toggled, collisionToleranceSpin, &QWidget::setEnabled);

    const auto load = [&](const gt::analysis::TopologyFindingOptions& source) {
        symmetryToleranceSpin->setValue(source.symmetryTolerance);
        rankToleranceSpin->setValue(source.forceFindingSingularTolerance);
        nonzeroForceToleranceSpin->setValue(source.nonzeroForceTolerance);
        stabilityEigenToleranceSpin->setValue(source.stabilityEigenvalueTolerance);
        collisionCheck->setChecked(source.enableCollisionFilter);
        collisionToleranceSpin->setValue(source.collisionTolerance);
        collisionToleranceSpin->setEnabled(source.enableCollisionFilter);
    };
    load(options_);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    auto* resetButton = buttonBox->addButton(QCoreApplication::translate("CGCS", "恢复默认"), QDialogButtonBox::ResetRole);
    connect(resetButton, &QPushButton::clicked, &dialog, [&]() { load(gt::analysis::defaultTopologyFindingOptions()); });
    connect(buttonBox, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttonBox);

    gt::ui::finalizeDialogWindow(&dialog, this, QSize(440, 0), 18, false);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    options_.symmetryTolerance = symmetryToleranceSpin->value();
    options_.forceFindingSingularTolerance = rankToleranceSpin->value();
    options_.nonzeroForceTolerance = nonzeroForceToleranceSpin->value();
    options_.stabilityEigenvalueTolerance = stabilityEigenToleranceSpin->value();
    options_.enableCollisionFilter = collisionCheck->isChecked();
    options_.collisionTolerance = collisionToleranceSpin->value();
    updateAdvancedSummary();
}
