#include <QCoreApplication>
#include "dialogs/SectionOptimizationTaskDialog.h"

#include "analysis/AnalysisTaskTypes.h"
#include "ui/UiScale.h"

#include <QAbstractItemView>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QListWidgetItem>
#include <QPushButton>
#include <QScreen>
#include <QScrollArea>
#include <QSpinBox>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <cmath>

namespace {

constexpr int kLoadGroupIdRole = Qt::UserRole + 1;
constexpr int kLoadCaseIndexRole = Qt::UserRole + 2;

QDoubleSpinBox* createLoadFactorSpin(QWidget* parent) {
    auto* spin = new QDoubleSpinBox(parent);
    spin->setRange(-1000.0, 1000.0);
    spin->setDecimals(3);
    spin->setSingleStep(0.1);
    spin->setValue(1.0);
    spin->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    return spin;
}

} // namespace

SectionOptimizationTaskDialog::SectionOptimizationTaskDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "满应力截面选配"));
    setModal(true);
    buildUi();

    const QScreen* screen = parent != nullptr && parent->screen() != nullptr
                                ? parent->screen()
                                : QApplication::primaryScreen();
    const int availableHeight = screen != nullptr ? screen->availableGeometry().height() : gt::ui::dp(760);
    const int availableWidth = screen != nullptr ? screen->availableGeometry().width() : gt::ui::dp(1180);
    const int targetHeight = std::clamp(gt::ui::dp(600),
                                        gt::ui::dp(460),
                                        std::max(gt::ui::dp(460), availableHeight - gt::ui::dp(120)));
    const int targetWidth = std::clamp(gt::ui::dp(840),
                                       gt::ui::dp(700),
                                       std::max(gt::ui::dp(700), availableWidth - gt::ui::dp(120)));
    setMinimumSize(gt::ui::dps(700, 460));
    resize(targetWidth, targetHeight);
}

void SectionOptimizationTaskDialog::buildUi() {
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(10));
    rootLayout->setSpacing(gt::ui::dp(8));

    auto* body = new QWidget(this);
    auto* bodyLayout = new QHBoxLayout(body);
    bodyLayout->setContentsMargins(0, 0, 0, 0);
    bodyLayout->setSpacing(gt::ui::dp(10));

    auto* loadGroup = new QGroupBox(QCoreApplication::translate("CGCS", "荷载组合"), body);
    loadGroup->setMinimumWidth(gt::ui::dp(300));
    loadGroup->setMaximumWidth(gt::ui::dp(360));
    auto* loadLayout = new QVBoxLayout(loadGroup);
    loadLayout->setContentsMargins(gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10));
    loadLayout->setSpacing(gt::ui::dp(6));

    auto* factorTitle = new QLabel(QCoreApplication::translate("CGCS", "荷载组系数"), loadGroup);
    factorTitle->setStyleSheet(QStringLiteral("font-weight: 600;"));
    loadLayout->addWidget(factorTitle);

    loadGroupFactorTable_ = new QTableWidget(loadGroup);
    loadGroupFactorTable_->setColumnCount(3);
    loadGroupFactorTable_->setHorizontalHeaderLabels({
        QStringLiteral("选"),
        QStringLiteral("荷载组"),
        QStringLiteral("系数")
    });
    loadGroupFactorTable_->verticalHeader()->setVisible(false);
    loadGroupFactorTable_->setSelectionMode(QAbstractItemView::NoSelection);
    loadGroupFactorTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    loadGroupFactorTable_->horizontalHeader()->setStretchLastSection(false);
    loadGroupFactorTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Fixed);
    loadGroupFactorTable_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    loadGroupFactorTable_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Fixed);
    loadGroupFactorTable_->setColumnWidth(0, gt::ui::dp(42));
    loadGroupFactorTable_->setColumnWidth(2, gt::ui::dp(86));
    loadGroupFactorTable_->setMinimumHeight(gt::ui::dp(170));
    loadLayout->addWidget(loadGroupFactorTable_, 2);

    addLoadCaseButton_ = new QPushButton(QCoreApplication::translate("CGCS", "添加荷载工况"), loadGroup);
    connect(addLoadCaseButton_, &QPushButton::clicked, this, &SectionOptimizationTaskDialog::addLoadCaseFromCurrentFactors);
    loadLayout->addWidget(addLoadCaseButton_);

    auto* caseTitle = new QLabel(QCoreApplication::translate("CGCS", "已添加工况"), loadGroup);
    caseTitle->setStyleSheet(QStringLiteral("font-weight: 600; margin-top: 4px;"));
    loadLayout->addWidget(caseTitle);

    loadCaseList_ = new QListWidget(loadGroup);
    loadCaseList_->setSelectionMode(QAbstractItemView::SingleSelection);
    loadCaseList_->setMinimumHeight(gt::ui::dp(120));
    loadLayout->addWidget(loadCaseList_, 1);

    removeLoadCaseButton_ = new QPushButton(QCoreApplication::translate("CGCS", "删除选中工况"), loadGroup);
    connect(removeLoadCaseButton_, &QPushButton::clicked, this, &SectionOptimizationTaskDialog::removeSelectedLoadCase);
    loadLayout->addWidget(removeLoadCaseButton_);

    loadHintLabel_ = new QLabel(QCoreApplication::translate("CGCS", "运行时只采用下方已添加且勾选的工况。每个工况可以包含多个荷载组及不同系数。"),
                                loadGroup);
    loadHintLabel_->setWordWrap(true);
    loadLayout->addWidget(loadHintLabel_);
    bodyLayout->addWidget(loadGroup, 0);

    auto* scrollArea = new QScrollArea(body);
    scrollArea->setWidgetResizable(true);
    scrollArea->setFrameShape(QFrame::NoFrame);
    scrollArea->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

    auto* content = new QWidget(scrollArea);
    auto* contentLayout = new QVBoxLayout(content);
    contentLayout->setContentsMargins(0, 0, gt::ui::dp(4), 0);
    contentLayout->setSpacing(gt::ui::dp(8));

    auto* targetGroup = new QGroupBox(QCoreApplication::translate("CGCS", "选配目标"), content);
    auto* targetLayout = new QVBoxLayout(targetGroup);
    targetLayout->setContentsMargins(gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10));
    targetLayout->setSpacing(gt::ui::dp(5));
    optimizeCableCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "索"), targetGroup);
    optimizeStrutCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "杆"), targetGroup);
    optimizeBeamCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "梁"), targetGroup);
    optimizeCableCheck_->setChecked(true);
    optimizeStrutCheck_->setChecked(true);
    optimizeBeamCheck_->setChecked(true);
    targetLayout->addWidget(optimizeCableCheck_);
    targetLayout->addWidget(optimizeStrutCheck_);
    targetLayout->addWidget(optimizeBeamCheck_);
    contentLayout->addWidget(targetGroup);

    auto* designGroup = new QGroupBox(QCoreApplication::translate("CGCS", "设计控制"), content);
    auto* designForm = new QFormLayout(designGroup);
    designForm->setContentsMargins(gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10));
    designForm->setFieldGrowthPolicy(QFormLayout::ExpandingFieldsGrow);
    targetUtilizationSpin_ = new QDoubleSpinBox(designGroup);
    targetUtilizationSpin_->setRange(0.1, 1.0);
    targetUtilizationSpin_->setDecimals(3);
    targetUtilizationSpin_->setSingleStep(0.05);
    targetUtilizationSpin_->setValue(0.85);
    beamAllowableStressSpin_ = new QDoubleSpinBox(designGroup);
    beamAllowableStressSpin_->setRange(1.0, 5000.0);
    beamAllowableStressSpin_->setDecimals(1);
    beamAllowableStressSpin_->setSuffix(QStringLiteral(" MPa"));
    beamAllowableStressSpin_->setValue(160.0);
    beamAllowableStressSpin_->setToolTip(QCoreApplication::translate("CGCS", "梁的强度设计值 f；按规范校核且指定钢材牌号时改按牌号与壁厚取值"));
    lineAllowableStressSpin_ = new QDoubleSpinBox(designGroup);
    lineAllowableStressSpin_->setRange(1.0, 5000.0);
    lineAllowableStressSpin_->setDecimals(1);
    lineAllowableStressSpin_->setSuffix(QStringLiteral(" MPa"));
    lineAllowableStressSpin_->setValue(160.0);
    lineAllowableStressSpin_->setToolTip(QCoreApplication::translate("CGCS", "钢管杆件的强度设计值 f；索不使用此值，只按破断力/γR 校核"));
    cableSafetyFactorSpin_ = new QDoubleSpinBox(designGroup);
    cableSafetyFactorSpin_->setRange(1.0, 20.0);
    cableSafetyFactorSpin_->setDecimals(2);
    cableSafetyFactorSpin_->setSingleStep(0.25);
    cableSafetyFactorSpin_->setValue(2.0);
    cableSafetyFactorSpin_->setToolTip(QCoreApplication::translate("CGCS", "JGJ 257 拉索抗力分项系数 γR（索利用率 = γR·N/Ftk），常取 2.0"));
    maxIterationsSpin_ = new QSpinBox(designGroup);
    maxIterationsSpin_->setRange(1, 20);
    maxIterationsSpin_->setValue(20);
    designForm->addRow(QCoreApplication::translate("CGCS", "目标利用率"), targetUtilizationSpin_);
    designForm->addRow(QCoreApplication::translate("CGCS", "梁允许应力"), beamAllowableStressSpin_);
    designForm->addRow(QCoreApplication::translate("CGCS", "杆允许应力"), lineAllowableStressSpin_);
    designForm->addRow(QCoreApplication::translate("CGCS", "索抗力分项系数 γR"), cableSafetyFactorSpin_);
    designForm->addRow(QCoreApplication::translate("CGCS", "最大轮数"), maxIterationsSpin_);
    contentLayout->addWidget(designGroup);

    // 规范校核：杆/梁按 GB 50017 逐工况校核强度、稳定、长细比、径厚比；索按 JGJ 257。
    auto* codeGroup = new QGroupBox(QCoreApplication::translate("CGCS", "规范校核"), content);
    auto* codeForm = new QFormLayout(codeGroup);
    codeForm->setContentsMargins(gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10));
    codeForm->setFieldGrowthPolicy(QFormLayout::ExpandingFieldsGrow);
    designCodeCombo_ = new QComboBox(codeGroup);
    designCodeCombo_->addItem(QCoreApplication::translate("CGCS", "无（名义应力比）"), QStringLiteral("none"));
    designCodeCombo_->addItem(QCoreApplication::translate("CGCS", "中国规范（GB 50017 + JGJ 7 + JGJ 257）"), QStringLiteral("gb50017"));
    designCodeCombo_->setToolTip(QStringLiteral("名义应力比 (N/A+M/W)/[σ]；或按规范逐工况校核："
                                                "截面强度、受压/压弯稳定 φ、长细比、圆管径厚比，取最不利工况。"
                                                "索始终按破断力/γR，并检查是否松弛。"));
    structurePresetCombo_ = new QComboBox(codeGroup);
    structurePresetCombo_->addItem(QCoreApplication::translate("CGCS", "自定义"), QStringLiteral("custom"));
    structurePresetCombo_->addItem(QCoreApplication::translate("CGCS", "网架 / 双层网壳 / 立体桁架（JGJ 7）"), QStringLiteral("grid"));
    structurePresetCombo_->addItem(QCoreApplication::translate("CGCS", "单层网壳（JGJ 7）"), QStringLiteral("single_layer_shell"));
    structurePresetCombo_->addItem(QCoreApplication::translate("CGCS", "桁架 / 框架（GB 50017）"), QStringLiteral("truss"));
    structurePresetCombo_->setToolTip(QStringLiteral("按结构类型填入计算长度系数与容许长细比（JGJ 7-2010 表 5.1.2、5.1.3，"
                                                     "GB 50017-2017 表 7.4.6、7.4.7），填入后仍可逐项修改"));
    steelGradeCombo_ = new QComboBox(codeGroup);
    steelGradeCombo_->addItem(QCoreApplication::translate("CGCS", "按允许应力"), QString());
    for (const QString& grade : {QStringLiteral("Q235"), QStringLiteral("Q355"), QStringLiteral("Q390"),
                                 QStringLiteral("Q420"), QStringLiteral("Q460")}) {
        steelGradeCombo_->addItem(grade, grade);
    }
    steelGradeCombo_->setToolTip(QStringLiteral("指定牌号时 f、fy 按 GB 50017-2017 表 4.4.1 随壁厚分档取值，"
                                                "覆盖上方允许应力；无缝钢管请核对表 4.4.4 后选“按允许应力”自行输入"));
    stabilityCurveCombo_ = new QComboBox(codeGroup);
    stabilityCurveCombo_->addItem(QCoreApplication::translate("CGCS", "a 类（热轧无缝钢管）"), QStringLiteral("a"));
    stabilityCurveCombo_->addItem(QCoreApplication::translate("CGCS", "b 类（焊接圆管，常用）"), QStringLiteral("b"));
    stabilityCurveCombo_->addItem(QCoreApplication::translate("CGCS", "c 类"), QStringLiteral("c"));
    stabilityCurveCombo_->addItem(QCoreApplication::translate("CGCS", "d 类"), QStringLiteral("d"));
    stabilityCurveCombo_->setCurrentIndex(1);
    stabilityCurveCombo_->setToolTip(QCoreApplication::translate("CGCS", "GB 50017 轴心受压稳定 φ 的柱曲线类别"));
    auto makeFactorSpin = [codeGroup](double value, const QString& toolTip) {
        auto* spin = new QDoubleSpinBox(codeGroup);
        spin->setRange(0.5, 3.0);
        spin->setDecimals(2);
        spin->setSingleStep(0.05);
        spin->setValue(value);
        spin->setToolTip(toolTip);
        return spin;
    };
    effectiveLengthFactorSpin_ =
        makeFactorSpin(1.0, QStringLiteral("杆件计算长度系数 μ（λ = μl/i），网架弦杆、螺栓球节点腹杆取 1.0，焊接球腹杆 0.9"));
    beamEffectiveLengthFactorSpin_ =
        makeFactorSpin(1.0, QStringLiteral("梁计算长度系数 μ；单层网壳曲面外取 1.6。被细分的共线梁单元按节点间整根构件长度计算"));
    auto makeSlendernessSpin = [codeGroup](double value, const QString& toolTip) {
        auto* spin = new QDoubleSpinBox(codeGroup);
        spin->setRange(0.0, 1000.0);
        spin->setDecimals(0);
        spin->setSingleStep(10.0);
        spin->setValue(value);
        spin->setSpecialValueText(QStringLiteral("不校核"));
        spin->setToolTip(toolTip);
        return spin;
    };
    compressionSlendernessSpin_ =
        makeSlendernessSpin(180.0, QStringLiteral("受压构件容许长细比：网架/双层网壳 180，单层网壳 150，桁架 150"));
    tensionSlendernessSpin_ =
        makeSlendernessSpin(300.0, QStringLiteral("受拉构件容许长细比：网架一般杆件 300、支座附近 250，单层网壳 250，桁架 350"));
    checkLocalBucklingCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "校核圆管径厚比 D/t ≤ 100εk²"), codeGroup);
    checkLocalBucklingCheck_->setChecked(true);
    checkLocalBucklingCheck_->setToolTip(QCoreApplication::translate("CGCS", "GB 50017-2017 7.3.1 / 表 3.5.1；压弯构件 D/t > 90εk² 时 γm 取 1.0"));

    auto applyStructurePreset = [this](const QString& key) {
        double strutFactor = 1.0;
        double beamFactor = 1.0;
        double compressionLimit = 180.0;
        double tensionLimit = 300.0;
        if (key == QStringLiteral("single_layer_shell")) {
            beamFactor = 1.6;
            compressionLimit = 150.0;
            tensionLimit = 250.0;
        } else if (key == QStringLiteral("truss")) {
            compressionLimit = 150.0;
            tensionLimit = 350.0;
        } else if (key != QStringLiteral("grid")) {
            return;
        }
        effectiveLengthFactorSpin_->setValue(strutFactor);
        beamEffectiveLengthFactorSpin_->setValue(beamFactor);
        compressionSlendernessSpin_->setValue(compressionLimit);
        tensionSlendernessSpin_->setValue(tensionLimit);
    };
    connect(structurePresetCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this, applyStructurePreset](int) {
                applyStructurePreset(structurePresetCombo_->currentData().toString());
            });
    auto syncDesignCodeControls = [this]() {
        const bool codeActive = designCodeCombo_ != nullptr
                                && designCodeCombo_->currentData().toString() != QStringLiteral("none");
        for (QWidget* widget : std::initializer_list<QWidget*>{
                 structurePresetCombo_, steelGradeCombo_, stabilityCurveCombo_, effectiveLengthFactorSpin_,
                 beamEffectiveLengthFactorSpin_, compressionSlendernessSpin_, tensionSlendernessSpin_,
                 checkLocalBucklingCheck_}) {
            if (widget != nullptr) {
                widget->setEnabled(codeActive);
            }
        }
        const bool gradeSet = codeActive && steelGradeCombo_ != nullptr
                              && !steelGradeCombo_->currentData().toString().isEmpty();
        beamAllowableStressSpin_->setEnabled(!gradeSet);
        lineAllowableStressSpin_->setEnabled(!gradeSet);
    };
    connect(designCodeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [syncDesignCodeControls](int) { syncDesignCodeControls(); });
    connect(steelGradeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, [syncDesignCodeControls](int) { syncDesignCodeControls(); });
    syncDesignCodeControls();
    codeForm->addRow(QCoreApplication::translate("CGCS", "设计规范"), designCodeCombo_);
    codeForm->addRow(QCoreApplication::translate("CGCS", "结构类型预设"), structurePresetCombo_);
    codeForm->addRow(QCoreApplication::translate("CGCS", "钢材牌号"), steelGradeCombo_);
    codeForm->addRow(QCoreApplication::translate("CGCS", "柱曲线"), stabilityCurveCombo_);
    codeForm->addRow(QCoreApplication::translate("CGCS", "计算长度系数 μ（杆）"), effectiveLengthFactorSpin_);
    codeForm->addRow(QCoreApplication::translate("CGCS", "计算长度系数 μ（梁）"), beamEffectiveLengthFactorSpin_);
    codeForm->addRow(QCoreApplication::translate("CGCS", "容许长细比（压）"), compressionSlendernessSpin_);
    codeForm->addRow(QCoreApplication::translate("CGCS", "容许长细比（拉）"), tensionSlendernessSpin_);
    codeForm->addRow(QString(), checkLocalBucklingCheck_);
    contentLayout->addWidget(codeGroup);

    auto* libraryGroup = new QGroupBox(QCoreApplication::translate("CGCS", "截面库"), content);
    auto* libraryForm = new QFormLayout(libraryGroup);
    libraryForm->setContentsMargins(gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10));
    libraryForm->setFieldGrowthPolicy(QFormLayout::ExpandingFieldsGrow);
    beamLibraryKeywordEdit_ = new QLineEdit(QStringLiteral("space_frame"), libraryGroup);
    lineLibraryKeywordEdit_ = new QLineEdit(QStringLiteral("cable"), libraryGroup);
    libraryForm->addRow(QCoreApplication::translate("CGCS", "梁/杆钢管库关键字"), beamLibraryKeywordEdit_);
    libraryForm->addRow(QCoreApplication::translate("CGCS", "索库关键字"), lineLibraryKeywordEdit_);
    contentLayout->addWidget(libraryGroup);

    auto* optionGroup = new QGroupBox(QCoreApplication::translate("CGCS", "运行选项"), content);
    auto* optionLayout = new QVBoxLayout(optionGroup);
    optionLayout->setContentsMargins(gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10));
    optionLayout->setSpacing(gt::ui::dp(5));
    includeBeamBendingCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "梁考虑弯矩"), optionGroup);
    includeBeamBendingCheck_->setChecked(true);
    applyFinalSectionsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "完成后写回模型"), optionGroup);
    applyFinalSectionsCheck_->setChecked(true);
    enforceSymmetryCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "对称构件保持相同截面"), optionGroup);
    enforceSymmetryCheck_->setChecked(false);
    optionLayout->addWidget(includeBeamBendingCheck_);
    optionLayout->addWidget(applyFinalSectionsCheck_);
    optionLayout->addWidget(enforceSymmetryCheck_);
    contentLayout->addWidget(optionGroup);
    contentLayout->addStretch(1);

    scrollArea->setWidget(content);
    bodyLayout->addWidget(scrollArea, 1);
    rootLayout->addWidget(body, 1);

    buttonBox_ = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    if (QPushButton* okButton = buttonBox_->button(QDialogButtonBox::Ok)) {
        okButton->setText(QCoreApplication::translate("CGCS", "运行"));
    }
    if (QPushButton* cancelButton = buttonBox_->button(QDialogButtonBox::Cancel)) {
        cancelButton->setText(QCoreApplication::translate("CGCS", "取消"));
    }
    connect(buttonBox_, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox_, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox_);
}

void SectionOptimizationTaskDialog::setLoadGroupOptions(const std::vector<LoadGroupOption>& groups) {
    loadGroups_ = groups;
    rebuildLoadGroupFactorTable();
    loadCaseDrafts_.clear();
    refreshLoadCaseList();
}

QString SectionOptimizationTaskDialog::targetScope() const {
    if (optimizeCableTargets() && optimizeStrutTargets() && optimizeBeamTargets()) {
        return QStringLiteral("all");
    }
    QStringList parts;
    if (optimizeCableTargets()) {
        parts.push_back(QStringLiteral("cable"));
    }
    if (optimizeStrutTargets()) {
        parts.push_back(QStringLiteral("strut"));
    }
    if (optimizeBeamTargets()) {
        parts.push_back(QStringLiteral("beam"));
    }
    return parts.join(QLatin1Char('+'));
}

bool SectionOptimizationTaskDialog::optimizeCableTargets() const {
    return optimizeCableCheck_ != nullptr && optimizeCableCheck_->isChecked();
}

bool SectionOptimizationTaskDialog::optimizeStrutTargets() const {
    return optimizeStrutCheck_ != nullptr && optimizeStrutCheck_->isChecked();
}

bool SectionOptimizationTaskDialog::optimizeBeamTargets() const {
    return optimizeBeamCheck_ != nullptr && optimizeBeamCheck_->isChecked();
}

gt::analysis::SectionOptimizationService::Options SectionOptimizationTaskDialog::options() const {
    gt::analysis::SectionOptimizationService::Options value;
    const bool cableTargets = optimizeCableTargets();
    const bool strutTargets = optimizeStrutTargets();
    value.optimizeBeams = optimizeBeamTargets();
    value.optimizeLineElements = cableTargets || strutTargets;
    value.loadCases = selectedLoadCases();
    value.targetUtilization = targetUtilizationSpin_ != nullptr ? targetUtilizationSpin_->value() : value.targetUtilization;
    value.beamAllowableStress = (beamAllowableStressSpin_ != nullptr ? beamAllowableStressSpin_->value() : 160.0) * 1.0e6;
    value.lineAllowableStress = (lineAllowableStressSpin_ != nullptr ? lineAllowableStressSpin_->value() : 160.0) * 1.0e6;
    value.cableSafetyFactor = cableSafetyFactorSpin_ != nullptr ? cableSafetyFactorSpin_->value() : value.cableSafetyFactor;
    value.designCode = designCodeCombo_ != nullptr
                           ? designCodeCombo_->currentData().toString()
                           : QStringLiteral("none");
    value.effectiveLengthFactor = effectiveLengthFactorSpin_ != nullptr
                                      ? effectiveLengthFactorSpin_->value()
                                      : value.effectiveLengthFactor;
    value.beamEffectiveLengthFactor = beamEffectiveLengthFactorSpin_ != nullptr
                                          ? beamEffectiveLengthFactorSpin_->value()
                                          : value.beamEffectiveLengthFactor;
    value.stabilityCurve = stabilityCurveCombo_ != nullptr
                               ? stabilityCurveCombo_->currentData().toString()
                               : value.stabilityCurve;
    value.steelGrade = steelGradeCombo_ != nullptr ? steelGradeCombo_->currentData().toString() : QString();
    value.compressionSlendernessLimit = compressionSlendernessSpin_ != nullptr
                                            ? compressionSlendernessSpin_->value()
                                            : value.compressionSlendernessLimit;
    value.tensionSlendernessLimit = tensionSlendernessSpin_ != nullptr
                                        ? tensionSlendernessSpin_->value()
                                        : value.tensionSlendernessLimit;
    value.checkLocalBuckling = checkLocalBucklingCheck_ == nullptr || checkLocalBucklingCheck_->isChecked();
    value.maxIterations = maxIterationsSpin_ != nullptr ? maxIterationsSpin_->value() : value.maxIterations;
    value.includeBeamBending = includeBeamBendingCheck_ == nullptr || includeBeamBendingCheck_->isChecked();
    value.applyFinalSections = applyFinalSectionsCheck_ == nullptr || applyFinalSectionsCheck_->isChecked();
    value.enforceSymmetricSections = enforceSymmetryCheck_ != nullptr && enforceSymmetryCheck_->isChecked();
    value.beamLibraryKeyword = beamLibraryKeywordEdit_ != nullptr ? beamLibraryKeywordEdit_->text().trimmed() : QStringLiteral("space_frame");
    if (value.beamLibraryKeyword.isEmpty()) {
        value.beamLibraryKeyword = QStringLiteral("space_frame");
    }
    value.lineLibraryKeyword = lineLibraryKeywordEdit_ != nullptr ? lineLibraryKeywordEdit_->text().trimmed() : QStringLiteral("cable");
    if (value.lineLibraryKeyword.isEmpty()) {
        value.lineLibraryKeyword = QStringLiteral("cable");
    }
    value.lineLibraryKind = cableTargets && !strutTargets
                                ? QStringLiteral("cable")
                                : (!cableTargets && strutTargets ? QStringLiteral("tube") : QStringLiteral("auto"));
    value.solverOptions = gt::analysis::defaultStaticOptions();
    value.solverOptions.considerLoads = true;
    return value;
}

void SectionOptimizationTaskDialog::rebuildLoadGroupFactorTable() {
    if (loadGroupFactorTable_ == nullptr) {
        return;
    }
    loadGroupFactorTable_->setRowCount(static_cast<int>(loadGroups_.size()));
    for (int row = 0; row < static_cast<int>(loadGroups_.size()); ++row) {
        const LoadGroupOption& group = loadGroups_.at(static_cast<size_t>(row));
        auto* selectItem = new QTableWidgetItem();
        selectItem->setFlags(Qt::ItemIsEnabled | Qt::ItemIsUserCheckable);
        selectItem->setCheckState(Qt::Unchecked);
        selectItem->setData(kLoadGroupIdRole, group.id);
        loadGroupFactorTable_->setItem(row, 0, selectItem);

        auto* nameItem = new QTableWidgetItem(QStringLiteral("%1  %2 (%3)")
                                                  .arg(group.id)
                                                  .arg(group.name)
                                                  .arg(group.loadCount));
        nameItem->setFlags(Qt::ItemIsEnabled);
        nameItem->setData(kLoadGroupIdRole, group.id);
        loadGroupFactorTable_->setItem(row, 1, nameItem);
        loadGroupFactorTable_->setCellWidget(row, 2, createLoadFactorSpin(loadGroupFactorTable_));
    }
}

void SectionOptimizationTaskDialog::addLoadCaseFromCurrentFactors() {
    if (loadGroupFactorTable_ == nullptr) {
        return;
    }
    LoadCaseDraft draft;
    for (int row = 0; row < loadGroupFactorTable_->rowCount(); ++row) {
        const QTableWidgetItem* selectItem = loadGroupFactorTable_->item(row, 0);
        if (selectItem == nullptr || selectItem->checkState() != Qt::Checked) {
            continue;
        }
        const int groupId = selectItem->data(kLoadGroupIdRole).toInt();
        const auto* spin = qobject_cast<QDoubleSpinBox*>(loadGroupFactorTable_->cellWidget(row, 2));
        const double factor = spin != nullptr ? spin->value() : 0.0;
        if (groupId <= 0 || std::abs(factor) <= 1.0e-12) {
            continue;
        }
        draft.loadFactors.push_back({groupId, factor});
    }
    if (draft.loadFactors.empty()) {
        return;
    }
    draft.name = QStringLiteral("工况 %1").arg(static_cast<int>(loadCaseDrafts_.size()) + 1);
    loadCaseDrafts_.push_back(std::move(draft));
    refreshLoadCaseList();
}

void SectionOptimizationTaskDialog::removeSelectedLoadCase() {
    if (loadCaseList_ == nullptr || loadCaseList_->currentItem() == nullptr) {
        return;
    }
    const int index = loadCaseList_->currentItem()->data(kLoadCaseIndexRole).toInt();
    if (index < 0 || index >= static_cast<int>(loadCaseDrafts_.size())) {
        return;
    }
    loadCaseDrafts_.erase(loadCaseDrafts_.begin() + index);
    refreshLoadCaseList();
}

void SectionOptimizationTaskDialog::refreshLoadCaseList() {
    if (loadCaseList_ == nullptr) {
        return;
    }
    loadCaseList_->clear();
    for (int index = 0; index < static_cast<int>(loadCaseDrafts_.size()); ++index) {
        const LoadCaseDraft& draft = loadCaseDrafts_.at(static_cast<size_t>(index));
        auto* item = new QListWidgetItem(QStringLiteral("%1: %2")
                                             .arg(draft.name, formatLoadFactors(draft.loadFactors)),
                                         loadCaseList_);
        item->setData(kLoadCaseIndexRole, index);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
        item->setCheckState(Qt::Checked);
    }
}

QString SectionOptimizationTaskDialog::loadGroupNameById(int groupId) const {
    for (const LoadGroupOption& group : loadGroups_) {
        if (group.id == groupId) {
            return group.name;
        }
    }
    return QCoreApplication::translate("CGCS", "荷载组 %1").arg(groupId);
}

QString SectionOptimizationTaskDialog::formatLoadFactors(const std::vector<LoadFactor>& factors) const {
    QStringList parts;
    for (const LoadFactor& factor : factors) {
        parts.push_back(QStringLiteral("%1 x %2")
                            .arg(loadGroupNameById(factor.loadGroupId))
                            .arg(factor.factor, 0, 'g', 4));
    }
    return parts.join(QStringLiteral(" + "));
}

std::vector<gt::analysis::SectionOptimizationService::LoadCase>
SectionOptimizationTaskDialog::selectedLoadCases() const {
    std::vector<gt::analysis::SectionOptimizationService::LoadCase> cases;
    if (loadCaseList_ == nullptr) {
        return cases;
    }
    for (int row = 0; row < loadCaseList_->count(); ++row) {
        const QListWidgetItem* item = loadCaseList_->item(row);
        if (item == nullptr || item->checkState() != Qt::Checked) {
            continue;
        }
        const int index = item->data(kLoadCaseIndexRole).toInt();
        if (index < 0 || index >= static_cast<int>(loadCaseDrafts_.size())) {
            continue;
        }
        const LoadCaseDraft& draft = loadCaseDrafts_.at(static_cast<size_t>(index));
        gt::analysis::SectionOptimizationService::LoadCase loadCase;
        loadCase.name = draft.name;
        loadCase.loadFactors = draft.loadFactors;
        cases.push_back(std::move(loadCase));
    }
    return cases;
}
