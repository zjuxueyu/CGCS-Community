#include "dialogs/CalculationReportDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDate>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QVBoxLayout>

#include "ui/UiScale.h"

namespace gt::dialogs {

CalculationReportDialog::CalculationReportDialog(const QString& defaultProjectName,
                                                 const AvailabilitySummary& availability,
                                                 QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QStringLiteral("导出 Word 结构计算书 (.docx)"));
    setMinimumWidth(gt::ui::dp(760));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(14), gt::ui::dp(12), gt::ui::dp(14), gt::ui::dp(12));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* introLabel = new QLabel(
        QStringLiteral("按大型空间钢结构 / 索杆结构计算书交付标准，纯原生生成图文并茂的 Word (.docx) 文档（含封面、自动目录、三维视图、云图、曲线图表与规范验算表）。"),
        this);
    introLabel->setWordWrap(true);
    introLabel->setStyleSheet(QStringLiteral("color: #475569;"));
    rootLayout->addWidget(introLabel);

    auto* columnsLayout = new QHBoxLayout();
    columnsLayout->setSpacing(gt::ui::dp(12));
    rootLayout->addLayout(columnsLayout, 1);

    // =========================================================================
    // 左栏：工程封面信息 + 规范校核参数
    // =========================================================================
    auto* leftCol = new QVBoxLayout();
    leftCol->setSpacing(gt::ui::dp(10));
    columnsLayout->addLayout(leftCol, 1);

    auto* metaGroup = new QGroupBox(QStringLiteral("工程与封面信息"), this);
    auto* metaForm = new QFormLayout(metaGroup);
    metaForm->setLabelAlignment(Qt::AlignRight | Qt::AlignVCenter);
    metaForm->setHorizontalSpacing(gt::ui::dp(8));
    metaForm->setVerticalSpacing(gt::ui::dp(6));

    projectNameEdit_ = new QLineEdit(defaultProjectName.trimmed().isEmpty()
                                         ? QStringLiteral("大型空间结构工程")
                                         : defaultProjectName.trimmed(),
                                     metaGroup);
    projectCodeEdit_ = new QLineEdit(metaGroup);
    projectCodeEdit_->setPlaceholderText(QStringLiteral("选填，如 2026-ST-001"));

    structureTypeCombo_ = new QComboBox(metaGroup);
    structureTypeCombo_->setEditable(true);
    structureTypeCombo_->addItems({
        QStringLiteral("大型空间钢结构 / 索杆张力结构"),
        QStringLiteral("大跨度空间网格结构（网架 / 网壳）"),
        QStringLiteral("索穹顶 / 弦支穹顶预应力结构"),
        QStringLiteral("张拉索膜空间结构"),
        QStringLiteral("张拉整体（Tensegrity）空间结构")
    });

    designStageCombo_ = new QComboBox(metaGroup);
    designStageCombo_->setEditable(true);
    designStageCombo_->addItems({
        QStringLiteral("施工图设计"),
        QStringLiteral("初步设计"),
        QStringLiteral("方案设计"),
        QStringLiteral("专项复核计算")
    });

    designUnitEdit_ = new QLineEdit(metaGroup);
    designUnitEdit_->setPlaceholderText(QStringLiteral("选填，如 XX 建筑设计研究院"));
    designerEdit_ = new QLineEdit(metaGroup);
    checkerEdit_ = new QLineEdit(metaGroup);
    approverEdit_ = new QLineEdit(metaGroup);

    metaForm->addRow(QStringLiteral("工程名称："), projectNameEdit_);
    metaForm->addRow(QStringLiteral("工程编号："), projectCodeEdit_);
    metaForm->addRow(QStringLiteral("结构体系："), structureTypeCombo_);
    metaForm->addRow(QStringLiteral("设计阶段："), designStageCombo_);
    metaForm->addRow(QStringLiteral("设计单位："), designUnitEdit_);
    metaForm->addRow(QStringLiteral("编    制："), designerEdit_);
    metaForm->addRow(QStringLiteral("校    核："), checkerEdit_);
    metaForm->addRow(QStringLiteral("审    核："), approverEdit_);
    leftCol->addWidget(metaGroup);

    auto* codeGroup = new QGroupBox(QStringLiteral("规范验算参数（GB 50017 / JGJ 7 / JGJ 257）"), this);
    auto* codeForm = new QFormLayout(codeGroup);
    codeForm->setLabelAlignment(Qt::AlignRight | Qt::AlignVCenter);
    codeForm->setHorizontalSpacing(gt::ui::dp(8));
    codeForm->setVerticalSpacing(gt::ui::dp(6));

    steelGradeCombo_ = new QComboBox(codeGroup);
    steelGradeCombo_->addItems({QStringLiteral("Q355"), QStringLiteral("Q235"), QStringLiteral("Q345"),
                                QStringLiteral("Q390"), QStringLiteral("Q420"), QStringLiteral("Q460")});

    muSpin_ = new QDoubleSpinBox(codeGroup);
    muSpin_->setRange(0.5, 2.5);
    muSpin_->setDecimals(2);
    muSpin_->setSingleStep(0.05);
    muSpin_->setValue(1.00);

    compSlenderSpin_ = new QDoubleSpinBox(codeGroup);
    compSlenderSpin_->setRange(60.0, 300.0);
    compSlenderSpin_->setDecimals(0);
    compSlenderSpin_->setValue(180.0);

    tensSlenderSpin_ = new QDoubleSpinBox(codeGroup);
    tensSlenderSpin_->setRange(100.0, 400.0);
    tensSlenderSpin_->setDecimals(0);
    tensSlenderSpin_->setValue(300.0);

    cableStrengthSpin_ = new QDoubleSpinBox(codeGroup);
    cableStrengthSpin_->setRange(500.0, 2500.0);
    cableStrengthSpin_->setDecimals(0);
    cableStrengthSpin_->setValue(1670.0);
    cableStrengthSpin_->setSuffix(QStringLiteral(" MPa"));

    cableSafetySpin_ = new QDoubleSpinBox(codeGroup);
    cableSafetySpin_->setRange(1.2, 4.0);
    cableSafetySpin_->setDecimals(2);
    cableSafetySpin_->setSingleStep(0.1);
    cableSafetySpin_->setValue(2.00);

    deflectionDivisorSpin_ = new QDoubleSpinBox(codeGroup);
    deflectionDivisorSpin_->setRange(100.0, 600.0);
    deflectionDivisorSpin_->setDecimals(0);
    deflectionDivisorSpin_->setValue(250.0);
    deflectionDivisorSpin_->setPrefix(QStringLiteral("L / "));

    stabilityLimitSpin_ = new QDoubleSpinBox(codeGroup);
    stabilityLimitSpin_->setRange(1.5, 10.0);
    stabilityLimitSpin_->setDecimals(1);
    stabilityLimitSpin_->setSingleStep(0.2);
    stabilityLimitSpin_->setValue(4.2);

    codeForm->addRow(QStringLiteral("钢材牌号："), steelGradeCombo_);
    codeForm->addRow(QStringLiteral("压杆计算长度系数 μ："), muSpin_);
    codeForm->addRow(QStringLiteral("压杆容许长细比 [λc]："), compSlenderSpin_);
    codeForm->addRow(QStringLiteral("拉杆容许长细比 [λt]："), tensSlenderSpin_);
    codeForm->addRow(QStringLiteral("拉索公称抗拉强度："), cableStrengthSpin_);
    codeForm->addRow(QStringLiteral("拉索安全系数 γR："), cableSafetySpin_);
    codeForm->addRow(QStringLiteral("屋盖挠度控制限值："), deflectionDivisorSpin_);
    codeForm->addRow(QStringLiteral("整体稳定系数限值 [K]："), stabilityLimitSpin_);
    leftCol->addWidget(codeGroup);

    // =========================================================================
    // 右栏：章节可选模块 + 出图设置
    // =========================================================================
    auto* rightCol = new QVBoxLayout();
    rightCol->setSpacing(gt::ui::dp(10));
    columnsLayout->addLayout(rightCol, 1);

    auto* sectionsGroup = new QGroupBox(QStringLiteral("计算书章节与可选模块"), this);
    auto* secLayout = new QVBoxLayout(sectionsGroup);
    secLayout->setSpacing(gt::ui::dp(5));

    auto makeTag = [](const QString& title, int count) {
        if (count > 0) {
            return QStringLiteral("%1（已检出 %2 项结果）").arg(title).arg(count);
        }
        return QStringLiteral("%1（当前工程暂无结果）").arg(title);
    };

    chkOverview_ = new QCheckBox(QStringLiteral("工程概况与设计依据（规范与控制指标）"), sectionsGroup);
    chkOverview_->setChecked(true);
    chkModelInfo_ = new QCheckBox(QStringLiteral("结构计算模型（统计、截面用量、多视角三维图）"), sectionsGroup);
    chkModelInfo_->setChecked(true);
    chkLoads_ = new QCheckBox(QStringLiteral("边界条件与荷载工况（支座汇总、荷载布置图）"), sectionsGroup);
    chkLoads_->setChecked(true);

    chkFormForce_ = new QCheckBox(makeTag(QStringLiteral("找形与找力分析"), availability.designTaskCount), sectionsGroup);
    chkFormForce_->setChecked(availability.designTaskCount > 0);
    chkFormForce_->setEnabled(availability.designTaskCount > 0);

    chkStatic_ = new QCheckBox(makeTag(QStringLiteral("静力分析（位移/轴力云图、荷载-位移曲线）"), availability.staticTaskCount), sectionsGroup);
    chkStatic_->setChecked(availability.staticTaskCount > 0);
    chkStatic_->setEnabled(availability.staticTaskCount > 0);

    chkModal_ = new QCheckBox(makeTag(QStringLiteral("模态分析（频率/周期表、频率柱状图、振型图）"), availability.modalTaskCount), sectionsGroup);
    chkModal_->setChecked(availability.modalTaskCount > 0);
    chkModal_->setEnabled(availability.modalTaskCount > 0);

    chkStability_ = new QCheckBox(makeTag(QStringLiteral("整体稳定分析（线性屈曲、全过程稳定曲线）"), availability.stabilityTaskCount), sectionsGroup);
    chkStability_->setChecked(availability.stabilityTaskCount > 0);
    chkStability_->setEnabled(availability.stabilityTaskCount > 0);

    chkDynamic_ = new QCheckBox(makeTag(QStringLiteral("动力时程分析（峰值响应与时程曲线）"), availability.dynamicTaskCount), sectionsGroup);
    chkDynamic_->setChecked(availability.dynamicTaskCount > 0);
    chkDynamic_->setEnabled(availability.dynamicTaskCount > 0);

    chkConstruction_ = new QCheckBox(makeTag(QStringLiteral("施工过程模拟（阶段响应与演变曲线）"), availability.constructionStageCount), sectionsGroup);
    chkConstruction_->setChecked(availability.constructionStageCount > 0);
    chkConstruction_->setEnabled(availability.constructionStageCount > 0);

    chkCodeCheck_ = new QCheckBox(QStringLiteral("构件规范承载力与稳定验算（直方图、云图、明细表）"), sectionsGroup);
    chkCodeCheck_->setChecked(true);
    chkConclusion_ = new QCheckBox(QStringLiteral("计算结论与建议（总评表与结论框）"), sectionsGroup);
    chkConclusion_->setChecked(true);

    for (QCheckBox* cb : {chkOverview_, chkModelInfo_, chkLoads_, chkFormForce_, chkStatic_,
                          chkModal_, chkStability_, chkDynamic_, chkConstruction_, chkCodeCheck_, chkConclusion_}) {
        secLayout->addWidget(cb);
    }
    rightCol->addWidget(sectionsGroup);

    auto* imgGroup = new QGroupBox(QStringLiteral("出图与表格细化设置"), this);
    auto* imgForm = new QFormLayout(imgGroup);
    imgForm->setLabelAlignment(Qt::AlignRight | Qt::AlignVCenter);
    imgForm->setHorizontalSpacing(gt::ui::dp(8));
    imgForm->setVerticalSpacing(gt::ui::dp(6));

    chkInclude3D_ = new QCheckBox(QStringLiteral("自动批量截取高清 3D 模型、云图与振型图"), imgGroup);
    chkInclude3D_->setChecked(true);
    chkWhiteBg_ = new QCheckBox(QStringLiteral("使用白底工程视图（推荐，打印清晰）"), imgGroup);
    chkWhiteBg_->setChecked(true);

    resolutionCombo_ = new QComboBox(imgGroup);
    resolutionCombo_->addItem(QStringLiteral("标准高清 1280 × 800"), QSize(1280, 800));
    resolutionCombo_->addItem(QStringLiteral("交付推荐 1440 × 900"), QSize(1440, 900));
    resolutionCombo_->addItem(QStringLiteral("超清印刷 1920 × 1080"), QSize(1920, 1080));
    resolutionCombo_->setCurrentIndex(1);

    modalFigureCountSpin_ = new QSpinBox(imgGroup);
    modalFigureCountSpin_->setRange(1, 12);
    modalFigureCountSpin_->setValue(4);
    modalFigureCountSpin_->setSuffix(QStringLiteral(" 阶"));

    topMemberLimitSpin_ = new QSpinBox(imgGroup);
    topMemberLimitSpin_->setRange(5, 100);
    topMemberLimitSpin_->setValue(20);
    topMemberLimitSpin_->setSuffix(QStringLiteral(" 根"));

    imgForm->addRow(chkInclude3D_);
    imgForm->addRow(chkWhiteBg_);
    imgForm->addRow(QStringLiteral("3D 插图分辨率："), resolutionCombo_);
    imgForm->addRow(QStringLiteral("振型出图阶数："), modalFigureCountSpin_);
    imgForm->addRow(QStringLiteral("最不利构件明细："), topMemberLimitSpin_);
    rightCol->addWidget(imgGroup);
    rightCol->addStretch(1);

    // 底部按钮
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    buttons->button(QDialogButtonBox::Ok)->setText(QStringLiteral("生成 Word 计算书…"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QStringLiteral("取消"));
    connect(buttons, &QDialogButtonBox::accepted, this, [this]() {
        saveUserDefaults();
        accept();
    });
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttons);

    loadSavedDefaults();
}

void CalculationReportDialog::loadSavedDefaults() {
    QSettings settings;
    designUnitEdit_->setText(settings.value(QStringLiteral("report/designUnit")).toString());
    designerEdit_->setText(settings.value(QStringLiteral("report/designer")).toString());
    checkerEdit_->setText(settings.value(QStringLiteral("report/checker")).toString());
    approverEdit_->setText(settings.value(QStringLiteral("report/approver")).toString());
}

void CalculationReportDialog::saveUserDefaults() const {
    QSettings settings;
    settings.setValue(QStringLiteral("report/designUnit"), designUnitEdit_->text().trimmed());
    settings.setValue(QStringLiteral("report/designer"), designerEdit_->text().trimmed());
    settings.setValue(QStringLiteral("report/checker"), checkerEdit_->text().trimmed());
    settings.setValue(QStringLiteral("report/approver"), approverEdit_->text().trimmed());
}

gt::exporting::CalculationReportConfig CalculationReportDialog::buildConfig() const {
    gt::exporting::CalculationReportConfig cfg;
    cfg.projectName = projectNameEdit_->text().trimmed().isEmpty()
                          ? QStringLiteral("大型空间结构工程")
                          : projectNameEdit_->text().trimmed();
    cfg.projectCode = projectCodeEdit_->text().trimmed();
    cfg.structureType = structureTypeCombo_->currentText().trimmed();
    cfg.designStage = designStageCombo_->currentText().trimmed();
    cfg.designUnit = designUnitEdit_->text().trimmed();
    cfg.designer = designerEdit_->text().trimmed();
    cfg.checker = checkerEdit_->text().trimmed();
    cfg.approver = approverEdit_->text().trimmed();
    cfg.dateText = QDate::currentDate().toString(QStringLiteral("yyyy 年 MM 月 dd 日"));

    cfg.designCode.codeKey = QStringLiteral("gb50017");
    cfg.designCode.steelGrade = steelGradeCombo_->currentText().trimmed();
    cfg.designCode.effectiveLengthFactor = muSpin_->value();
    cfg.designCode.compressionSlendernessLimit = compSlenderSpin_->value();
    cfg.designCode.tensionSlendernessLimit = tensSlenderSpin_->value();
    cfg.designCode.checkLocalBuckling = true;

    cfg.cableBreakingStrengthMpa = cableStrengthSpin_->value();
    cfg.cableSafetyFactor = cableSafetySpin_->value();
    cfg.deflectionSpanDivisor = deflectionDivisorSpin_->value();
    cfg.requiredStabilityFactor = stabilityLimitSpin_->value();

    cfg.includeOverview = chkOverview_->isChecked();
    cfg.includeModelInfo = chkModelInfo_->isChecked();
    cfg.includeLoads = chkLoads_->isChecked();
    cfg.includeFormForceFinding = chkFormForce_->isChecked();
    cfg.includeStaticAnalysis = chkStatic_->isChecked();
    cfg.includeModalAnalysis = chkModal_->isChecked();
    cfg.includeStabilityAnalysis = chkStability_->isChecked();
    cfg.includeDynamicAnalysis = chkDynamic_->isChecked();
    cfg.includeConstructionSimulation = chkConstruction_->isChecked();
    cfg.includeDesignCodeCheck = chkCodeCheck_->isChecked();
    cfg.includeConclusion = chkConclusion_->isChecked();

    cfg.include3DFigures = chkInclude3D_->isChecked();
    cfg.whiteBackground = chkWhiteBg_->isChecked();
    const QSize res = resolutionCombo_->currentData().toSize();
    if (res.isValid() && res.width() > 0 && res.height() > 0) {
        cfg.imageWidth = res.width();
        cfg.imageHeight = res.height();
    }
    cfg.modalFigureCount = modalFigureCountSpin_->value();
    cfg.topMemberTableLimit = topMemberLimitSpin_->value();
    return cfg;
}

} // namespace gt::dialogs
