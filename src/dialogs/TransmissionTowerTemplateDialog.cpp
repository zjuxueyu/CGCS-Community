#include <QCoreApplication>
#include "dialogs/TransmissionTowerTemplateDialog.h"

#include "dialogs/SectionSelectionDialog.h"
#include "SceneViewportWidget.h"
#include "model/GuiModel.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"
#include "model/SectionGeometry.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QSplitter>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <exception>
#include <initializer_list>

namespace {

constexpr int kPreviewNodeLimit = 15000;

void setComboData(QComboBox* combo, const QString& value) {
    if (combo == nullptr) {
        return;
    }
    const int index = combo->findData(value.trimmed().toLower());
    combo->setCurrentIndex(index >= 0 ? index : 0);
}

void setupEdit(gt::ui::UnitValueWidget* edit, double value, const QString& unitId) {
    if (edit == nullptr) {
        return;
    }
    edit->setRange(0.0, 1.0e18);
    edit->setDecimals(6);
    edit->setSingleStep(0.1);
    edit->setSiValue(value, unitId);
}

void setupSignedEdit(gt::ui::UnitValueWidget* edit, double value, const QString& unitId) {
    if (edit == nullptr) {
        return;
    }
    edit->setRange(-1.0e18, 1.0e18);
    edit->setDecimals(6);
    edit->setSingleStep(0.1);
    edit->setSiValue(value, unitId);
}

double siOr(const gt::ui::UnitValueWidget* edit, double fallback) {
    return edit != nullptr ? edit->siValue() : fallback;
}

QFormLayout* makeForm(QGroupBox* group) {
    auto* form = new QFormLayout(group);
    form->setHorizontalSpacing(gt::ui::dp(12));
    form->setVerticalSpacing(gt::ui::dp(8));
    return form;
}

} // namespace

TransmissionTowerTemplateDialog::TransmissionTowerTemplateDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "输电塔线模板"));
    setModal(true);
    resize(gt::ui::dp(1180), gt::ui::dp(760));
    setMinimumSize(gt::ui::dps(920, 580));
    buildUi();
    setOptions(gt::templates::transmissionTowerTypeDefaults(QStringLiteral("cup")));
    connectPreviewInputs();
    refreshPreview();
}

void TransmissionTowerTemplateDialog::buildUi() {
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(12));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* splitter = new QSplitter(Qt::Horizontal, this);
    splitter->setChildrenCollapsible(false);
    rootLayout->addWidget(splitter, 1);

    auto* scrollArea = new QScrollArea(splitter);
    scrollArea->setWidgetResizable(true);
    scrollArea->setFrameShape(QFrame::NoFrame);
    scrollArea->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    auto* parameterPanel = new QWidget(scrollArea);
    auto* parameterLayout = new QVBoxLayout(parameterPanel);
    parameterLayout->setContentsMargins(0, 0, gt::ui::dp(8), 0);
    parameterLayout->setSpacing(gt::ui::dp(10));

    auto* lineGroup = new QGroupBox(QCoreApplication::translate("CGCS", "线路"), parameterPanel);
    auto* lineForm = makeForm(lineGroup);
    nameEdit_ = new QLineEdit(lineGroup);
    towerTypeCombo_ = new QComboBox(lineGroup);
    towerTypeCombo_->addItem(QCoreApplication::translate("CGCS", "酒杯型（单回路 · 三相水平排列）"), QStringLiteral("cup"));
    towerTypeCombo_->addItem(QCoreApplication::translate("CGCS", "猫头型（单回路 · 三角排列）"), QStringLiteral("cat_head"));
    towerTypeCombo_->addItem(QCoreApplication::translate("CGCS", "鼓型（双回路 · 每侧三相垂直排列）"), QStringLiteral("drum"));
    towerCountSpin_ = new QSpinBox(lineGroup);
    towerCountSpin_->setRange(1, 30);
    spanLengthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, lineGroup);
    elevationStepEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, lineGroup);
    elevationStepEdit_->setToolTip(QCoreApplication::translate("CGCS", "后一基塔基础相对前一基的高差，用于模拟山地档距。"));
    supportModeCombo_ = new QComboBox(lineGroup);
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "塔腿固定铰支（约束平动）"), QStringLiteral("pinned"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "塔腿固结（平动 + 转动）"), QStringLiteral("fixed"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "不生成"), QStringLiteral("none"));
    lineForm->addRow(QCoreApplication::translate("CGCS", "名称"), nameEdit_);
    lineForm->addRow(QCoreApplication::translate("CGCS", "塔型"), towerTypeCombo_);
    lineForm->addRow(QCoreApplication::translate("CGCS", "塔数"), towerCountSpin_);
    lineForm->addRow(QCoreApplication::translate("CGCS", "档距"), spanLengthEdit_);
    lineForm->addRow(QCoreApplication::translate("CGCS", "相邻塔基高差"), elevationStepEdit_);
    lineForm->addRow(QCoreApplication::translate("CGCS", "支座"), supportModeCombo_);
    parameterLayout->addWidget(lineGroup);

    auto* towerGroup = new QGroupBox(QCoreApplication::translate("CGCS", "塔身与塔头"), parameterPanel);
    auto* towerForm = makeForm(towerGroup);
    nominalHeightEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, towerGroup);
    nominalHeightEdit_->setToolTip(QCoreApplication::translate("CGCS", "塔基到最下层导线横担下平面的高度。"));
    baseWidthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, towerGroup);
    waistWidthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, towerGroup);
    panelHeightEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, towerGroup);
    bracingCombo_ = new QComboBox(towerGroup);
    bracingCombo_->addItem(QCoreApplication::translate("CGCS", "交叉斜材（交点设节点）"), QStringLiteral("x"));
    bracingCombo_->addItem(QCoreApplication::translate("CGCS", "单斜材（Z 形交替）"), QStringLiteral("single"));
    crossarmLengthLabel_ = new QLabel(towerGroup);
    crossarmLengthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, towerGroup);
    headHeightLabel_ = new QLabel(towerGroup);
    headHeightEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, towerGroup);
    crossarmDepthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, towerGroup);
    groundWireHeightEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, towerGroup);
    resetTypeDefaultsButton_ = new QPushButton(QCoreApplication::translate("CGCS", "恢复该塔型推荐尺寸"), towerGroup);
    towerForm->addRow(QCoreApplication::translate("CGCS", "呼高"), nominalHeightEdit_);
    towerForm->addRow(QCoreApplication::translate("CGCS", "根开"), baseWidthEdit_);
    towerForm->addRow(QCoreApplication::translate("CGCS", "塔身上口宽度"), waistWidthEdit_);
    towerForm->addRow(QCoreApplication::translate("CGCS", "节间高度"), panelHeightEdit_);
    towerForm->addRow(QCoreApplication::translate("CGCS", "斜材形式"), bracingCombo_);
    towerForm->addRow(crossarmLengthLabel_, crossarmLengthEdit_);
    towerForm->addRow(headHeightLabel_, headHeightEdit_);
    towerForm->addRow(QCoreApplication::translate("CGCS", "横担高度"), crossarmDepthEdit_);
    towerForm->addRow(QCoreApplication::translate("CGCS", "地线支架高度"), groundWireHeightEdit_);
    towerForm->addRow(QString(), resetTypeDefaultsButton_);
    parameterLayout->addWidget(towerGroup);

    auto* cableGroup = new QGroupBox(QCoreApplication::translate("CGCS", "导线与地线"), parameterPanel);
    auto* cableForm = makeForm(cableGroup);
    includeConductorsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成导线（含绝缘子串）"), cableGroup);
    includeGroundWiresCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成地线"), cableGroup);
    cableSegmentLengthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, cableGroup);
    cableSegmentLengthEdit_->setToolTip(QCoreApplication::translate("CGCS", "导线/地线单元的目标长度；每档分段数 = ceil(档内弦长 / 该长度)。"));
    cableAnalysisTypeCombo_ = new QComboBox(cableGroup);
    cableAnalysisTypeCombo_->addItem(QCoreApplication::translate("CGCS", "type1 · 弹性原长（按张力反算，可直接分析）"), 1);
    cableAnalysisTypeCombo_->addItem(QCoreApplication::translate("CGCS", "type0 · 初始力（恒力，用于找形）"), 0);
    conductorSagEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, cableGroup);
    conductorTensionEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, cableGroup);
    conductorTensionEdit_->setToolTip(QCoreApplication::translate("CGCS", "导线水平张力；0 表示按标准档悬链线弧垂与自重自动计算。导线初始形状为悬链线。"));
    conductorElasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, cableGroup);
    conductorAreaEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, cableGroup);
    conductorDensityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, cableGroup);
    groundWireSagEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, cableGroup);
    groundWireTensionEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, cableGroup);
    groundWireTensionEdit_->setToolTip(QCoreApplication::translate("CGCS", "地线水平张力；0 表示按弧垂与自重自动计算。"));
    groundWireElasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, cableGroup);
    groundWireAreaEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, cableGroup);
    groundWireDensityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, cableGroup);
    cableForm->addRow(QString(), includeConductorsCheck_);
    cableForm->addRow(QString(), includeGroundWiresCheck_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "索单元长度"), cableSegmentLengthEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "索单元类型"), cableAnalysisTypeCombo_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "导线弧垂"), conductorSagEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "导线水平张力"), conductorTensionEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "导线 E"), conductorElasticModulusEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "导线截面积"), conductorAreaEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "导线密度"), conductorDensityEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "地线弧垂"), groundWireSagEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "地线水平张力"), groundWireTensionEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "地线 E"), groundWireElasticModulusEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "地线截面积"), groundWireAreaEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "地线密度"), groundWireDensityEdit_);
    parameterLayout->addWidget(cableGroup);

    auto* insulatorGroup = new QGroupBox(QCoreApplication::translate("CGCS", "绝缘子串（中间塔 V 串 / 首末塔耐张串）"), parameterPanel);
    auto* insulatorForm = makeForm(insulatorGroup);
    insulatorLengthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, insulatorGroup);
    insulatorElasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, insulatorGroup);
    insulatorAreaEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, insulatorGroup);
    insulatorDensityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, insulatorGroup);
    insulatorForm->addRow(QCoreApplication::translate("CGCS", "串长"), insulatorLengthEdit_);
    insulatorForm->addRow(QStringLiteral("E"), insulatorElasticModulusEdit_);
    insulatorForm->addRow(QCoreApplication::translate("CGCS", "截面积"), insulatorAreaEdit_);
    insulatorForm->addRow(QCoreApplication::translate("CGCS", "密度"), insulatorDensityEdit_);
    parameterLayout->addWidget(insulatorGroup);

    parameterLayout->addWidget(buildBeamMaterialGroup(QStringLiteral("主材（塔腿、曲臂与横担弦杆）"), parameterPanel, &legEditors_));
    parameterLayout->addWidget(buildBeamMaterialGroup(QStringLiteral("辅材（横材、斜材、横隔面）"), parameterPanel, &braceEditors_));
    parameterLayout->addStretch(1);

    scrollArea->setWidget(parameterPanel);
    splitter->addWidget(scrollArea);

    auto* previewPanel = new QWidget(splitter);
    auto* previewLayout = new QVBoxLayout(previewPanel);
    previewLayout->setContentsMargins(gt::ui::dp(10), 0, 0, 0);
    previewLayout->setSpacing(gt::ui::dp(8));
    auto* previewTitle = new QLabel(QCoreApplication::translate("CGCS", "预览"), previewPanel);
    QFont titleFont = previewTitle->font();
    titleFont.setBold(true);
    previewTitle->setFont(titleFont);
    previewLayout->addWidget(previewTitle, 0);
    previewViewport_ = new SceneViewportWidget(previewPanel);
    previewViewport_->setMinimumSize(gt::ui::dps(420, 360));
    previewViewport_->setInteractionMode(SceneViewportWidget::InteractionMode::Rotate);
    SceneViewportWidget::DisplayOptions displayOptions = previewViewport_->displayOptions();
    displayOptions.showGround = false;
    displayOptions.showGroundReactions = false;
    displayOptions.showLoads = false;
    displayOptions.showBrandOverlay = false;
    displayOptions.showNodes = false;
    previewViewport_->setDisplayOptions(displayOptions);
    SceneViewportWidget::DisplayStyle displayStyle = previewViewport_->displayStyle();
    displayStyle.cableWidth = 1.6;
    displayStyle.beamWidth = 1.4;
    previewViewport_->setDisplayStyle(displayStyle);
    previewLayout->addWidget(previewViewport_, 1);
    previewInfoLabel_ = new QLabel(previewPanel);
    previewInfoLabel_->setWordWrap(true);
    previewInfoLabel_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Minimum);
    previewLayout->addWidget(previewInfoLabel_, 0);
    splitter->addWidget(previewPanel);
    splitter->setSizes({gt::ui::dp(420), gt::ui::dp(720)});

    buttonBox_ = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    if (QPushButton* okButton = buttonBox_->button(QDialogButtonBox::Ok)) {
        okButton->setText(QCoreApplication::translate("CGCS", "创建"));
    }
    if (QPushButton* cancelButton = buttonBox_->button(QDialogButtonBox::Cancel)) {
        cancelButton->setText(QCoreApplication::translate("CGCS", "取消"));
    }
    connect(buttonBox_, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox_, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox_, 0);

    previewTimer_ = new QTimer(this);
    previewTimer_->setSingleShot(true);
    previewTimer_->setInterval(150);
    connect(previewTimer_, &QTimer::timeout, this, &TransmissionTowerTemplateDialog::refreshPreview);
}

QWidget* TransmissionTowerTemplateDialog::buildBeamMaterialGroup(const QString& title,
                                                                 QWidget* parent,
                                                                 BeamMaterialEditors* editors) {
    auto* group = new QGroupBox(title, parent);
    auto* form = makeForm(group);
    editors->elasticModulus = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, group);
    editors->area = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, group);
    editors->inertiaY = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, group);
    editors->inertiaZ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, group);
    editors->torsionConstant = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, group);
    editors->density = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, group);
    auto* sectionRow = new QWidget(group);
    auto* sectionLayout = new QHBoxLayout(sectionRow);
    sectionLayout->setContentsMargins(0, 0, 0, 0);
    sectionLayout->setSpacing(gt::ui::dp(8));
    editors->sectionButton = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), sectionRow);
    editors->sectionLabel = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), sectionRow);
    editors->sectionLabel->setWordWrap(true);
    sectionLayout->addWidget(editors->sectionButton);
    sectionLayout->addWidget(editors->sectionLabel, 1);
    form->addRow(QCoreApplication::translate("CGCS", "截面"), sectionRow);
    form->addRow(QStringLiteral("E"), editors->elasticModulus);
    form->addRow(QStringLiteral("A"), editors->area);
    form->addRow(QStringLiteral("Iy"), editors->inertiaY);
    form->addRow(QStringLiteral("Iz"), editors->inertiaZ);
    form->addRow(QStringLiteral("J"), editors->torsionConstant);
    form->addRow(QCoreApplication::translate("CGCS", "密度"), editors->density);
    return group;
}

void TransmissionTowerTemplateDialog::connectPreviewInputs() {
    connect(nameEdit_, &QLineEdit::textChanged, this, &TransmissionTowerTemplateDialog::schedulePreviewRefresh);
    connect(towerTypeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
        applyTowerTypeDefaults();
        schedulePreviewRefresh();
    });
    connect(resetTypeDefaultsButton_, &QPushButton::clicked, this, [this] {
        applyTowerTypeDefaults();
        schedulePreviewRefresh();
    });
    connect(towerCountSpin_, qOverload<int>(&QSpinBox::valueChanged), this, &TransmissionTowerTemplateDialog::schedulePreviewRefresh);
    for (QComboBox* combo : {supportModeCombo_, bracingCombo_, cableAnalysisTypeCombo_}) {
        connect(combo, qOverload<int>(&QComboBox::currentIndexChanged), this, &TransmissionTowerTemplateDialog::schedulePreviewRefresh);
    }
    for (QCheckBox* check : {includeConductorsCheck_, includeGroundWiresCheck_}) {
        connect(check, &QCheckBox::toggled, this, [this] {
            updateControlState();
            schedulePreviewRefresh();
        });
    }
    for (gt::ui::UnitValueWidget* edit : {spanLengthEdit_, elevationStepEdit_, cableSegmentLengthEdit_, nominalHeightEdit_, baseWidthEdit_,
                                          waistWidthEdit_, panelHeightEdit_, crossarmLengthEdit_, headHeightEdit_,
                                          crossarmDepthEdit_, groundWireHeightEdit_, conductorSagEdit_,
                                          conductorTensionEdit_, conductorElasticModulusEdit_, conductorAreaEdit_,
                                          conductorDensityEdit_, groundWireSagEdit_, groundWireTensionEdit_,
                                          groundWireElasticModulusEdit_, groundWireAreaEdit_, groundWireDensityEdit_,
                                          insulatorLengthEdit_, insulatorElasticModulusEdit_, insulatorAreaEdit_,
                                          insulatorDensityEdit_}) {
        connect(edit, &gt::ui::UnitValueWidget::valueChanged, this, &TransmissionTowerTemplateDialog::schedulePreviewRefresh);
    }
    for (BeamMaterialEditors* editors : {&legEditors_, &braceEditors_}) {
        for (gt::ui::UnitValueWidget* edit : {editors->elasticModulus, editors->area, editors->inertiaY,
                                              editors->inertiaZ, editors->torsionConstant, editors->density}) {
            connect(edit, &gt::ui::UnitValueWidget::valueChanged, this, &TransmissionTowerTemplateDialog::schedulePreviewRefresh);
        }
        connect(editors->sectionButton, &QPushButton::clicked, this, [this, editors] { chooseSection(editors); });
    }
}

void TransmissionTowerTemplateDialog::setOptions(const gt::templates::TransmissionTowerTemplateOptions& inputOptions) {
    const QSignalBlocker typeBlocker(towerTypeCombo_);
    const QSignalBlocker countBlocker(towerCountSpin_);
    const QSignalBlocker supportBlocker(supportModeCombo_);
    const QSignalBlocker bracingBlocker(bracingCombo_);
    const QSignalBlocker analysisBlocker(cableAnalysisTypeCombo_);
    const QSignalBlocker conductorsBlocker(includeConductorsCheck_);
    const QSignalBlocker groundWiresBlocker(includeGroundWiresCheck_);

    gt::templates::TransmissionTowerTemplateOptions value = inputOptions;
    value.towerType = gt::templates::normalizedTransmissionTowerType(value.towerType);
    const gt::templates::TransmissionTowerTemplateOptions typeDefaults =
        gt::templates::transmissionTowerTypeDefaults(value.towerType);
    if (!(value.crossarmLength > 0.0)) {
        value.crossarmLength = typeDefaults.crossarmLength;
    }
    if (!(value.headHeight > 0.0)) {
        value.headHeight = typeDefaults.headHeight;
    }
    nameEdit_->setText(value.name.trimmed().isEmpty() ? QStringLiteral("Transmission Line") : value.name);
    setComboData(towerTypeCombo_, value.towerType);
    towerCountSpin_->setValue(std::clamp(value.towerCount, 1, 30));
    setupEdit(spanLengthEdit_, value.spanLength, QStringLiteral("m"));
    setupSignedEdit(elevationStepEdit_, value.elevationStep, QStringLiteral("m"));
    setComboData(supportModeCombo_, value.supportMode);
    setupEdit(nominalHeightEdit_, value.nominalHeight, QStringLiteral("m"));
    setupEdit(baseWidthEdit_, value.baseWidth, QStringLiteral("m"));
    setupEdit(waistWidthEdit_, value.waistWidth, QStringLiteral("m"));
    setupEdit(panelHeightEdit_, value.panelHeight, QStringLiteral("m"));
    setComboData(bracingCombo_, value.bracing);
    setupEdit(crossarmLengthEdit_, value.crossarmLength, QStringLiteral("m"));
    setupEdit(headHeightEdit_, value.headHeight, QStringLiteral("m"));
    setupEdit(crossarmDepthEdit_, value.crossarmDepth, QStringLiteral("m"));
    setupEdit(groundWireHeightEdit_, value.groundWireHeight, QStringLiteral("m"));
    includeConductorsCheck_->setChecked(value.includeConductors);
    includeGroundWiresCheck_->setChecked(value.includeGroundWires);
    setupEdit(cableSegmentLengthEdit_, value.cableSegmentLength, QStringLiteral("m"));
    cableAnalysisTypeCombo_->setCurrentIndex(std::max(0, cableAnalysisTypeCombo_->findData(value.cableAnalysisType == 0 ? 0 : 1)));
    setupEdit(conductorSagEdit_, value.conductorSag, QStringLiteral("m"));
    setupEdit(conductorTensionEdit_, std::max(0.0, value.conductorTension), QStringLiteral("kN"));
    setupEdit(conductorElasticModulusEdit_, value.conductorElasticModulus, QStringLiteral("GPa"));
    setupEdit(conductorAreaEdit_, value.conductorArea, QStringLiteral("mm2"));
    setupEdit(conductorDensityEdit_, value.conductorDensity, QStringLiteral("kg/m3"));
    setupEdit(groundWireSagEdit_, value.groundWireSag, QStringLiteral("m"));
    setupEdit(groundWireTensionEdit_, std::max(0.0, value.groundWireTension), QStringLiteral("kN"));
    setupEdit(groundWireElasticModulusEdit_, value.groundWireElasticModulus, QStringLiteral("GPa"));
    setupEdit(groundWireAreaEdit_, value.groundWireArea, QStringLiteral("mm2"));
    setupEdit(groundWireDensityEdit_, value.groundWireDensity, QStringLiteral("kg/m3"));
    setupEdit(insulatorLengthEdit_, value.insulatorLength, QStringLiteral("m"));
    setupEdit(insulatorElasticModulusEdit_, value.insulatorElasticModulus, QStringLiteral("GPa"));
    setupEdit(insulatorAreaEdit_, value.insulatorArea, QStringLiteral("mm2"));
    setupEdit(insulatorDensityEdit_, value.insulatorDensity, QStringLiteral("kg/m3"));

    auto setMaterial = [](BeamMaterialEditors* editors,
                          double elasticModulus,
                          double area,
                          double inertiaY,
                          double inertiaZ,
                          double torsionConstant,
                          double density,
                          const QString& kind,
                          const QString& name,
                          const QJsonObject& parameters) {
        setupEdit(editors->elasticModulus, elasticModulus, QStringLiteral("GPa"));
        setupEdit(editors->area, area, QStringLiteral("mm2"));
        setupEdit(editors->inertiaY, inertiaY, QStringLiteral("mm4"));
        setupEdit(editors->inertiaZ, inertiaZ, QStringLiteral("mm4"));
        setupEdit(editors->torsionConstant, torsionConstant, QStringLiteral("mm4"));
        setupEdit(editors->density, density, QStringLiteral("kg/m3"));
        editors->sectionLibraryKind = kind.trimmed().toLower();
        editors->sectionName = name.trimmed();
        editors->sectionParameters = parameters;
        updateSectionLabel(editors);
    };
    setMaterial(&legEditors_, value.legElasticModulus, value.legArea, value.legInertiaY, value.legInertiaZ,
                value.legTorsionConstant, value.legDensity, value.legSectionLibraryKind, value.legSectionName,
                value.legSectionParameters);
    setMaterial(&braceEditors_, value.braceElasticModulus, value.braceArea, value.braceInertiaY, value.braceInertiaZ,
                value.braceTorsionConstant, value.braceDensity, value.braceSectionLibraryKind, value.braceSectionName,
                value.braceSectionParameters);
    updateTowerTypeLabels();
    updateControlState();
}

gt::templates::TransmissionTowerTemplateOptions TransmissionTowerTemplateDialog::options() const {
    gt::templates::TransmissionTowerTemplateOptions value;
    value.name = nameEdit_ != nullptr && !nameEdit_->text().trimmed().isEmpty() ? nameEdit_->text().trimmed()
                                                                                 : QStringLiteral("Transmission Line");
    value.towerType = towerTypeCombo_ != nullptr ? towerTypeCombo_->currentData().toString() : QStringLiteral("cup");
    value.towerCount = towerCountSpin_ != nullptr ? towerCountSpin_->value() : value.towerCount;
    value.spanLength = siOr(spanLengthEdit_, value.spanLength);
    value.elevationStep = siOr(elevationStepEdit_, value.elevationStep);
    value.supportMode = supportModeCombo_ != nullptr ? supportModeCombo_->currentData().toString() : value.supportMode;
    value.nominalHeight = siOr(nominalHeightEdit_, value.nominalHeight);
    value.baseWidth = siOr(baseWidthEdit_, value.baseWidth);
    value.waistWidth = siOr(waistWidthEdit_, value.waistWidth);
    value.panelHeight = siOr(panelHeightEdit_, value.panelHeight);
    value.bracing = bracingCombo_ != nullptr ? bracingCombo_->currentData().toString() : value.bracing;
    value.crossarmLength = siOr(crossarmLengthEdit_, value.crossarmLength);
    value.headHeight = siOr(headHeightEdit_, value.headHeight);
    value.crossarmDepth = siOr(crossarmDepthEdit_, value.crossarmDepth);
    value.groundWireHeight = siOr(groundWireHeightEdit_, value.groundWireHeight);
    value.includeConductors = includeConductorsCheck_ == nullptr || includeConductorsCheck_->isChecked();
    value.includeGroundWires = includeGroundWiresCheck_ == nullptr || includeGroundWiresCheck_->isChecked();
    value.cableSegmentLength = siOr(cableSegmentLengthEdit_, value.cableSegmentLength);
    value.cableAnalysisType = cableAnalysisTypeCombo_ != nullptr ? cableAnalysisTypeCombo_->currentData().toInt() : 1;
    value.conductorSag = siOr(conductorSagEdit_, value.conductorSag);
    value.conductorTension = siOr(conductorTensionEdit_, value.conductorTension);
    value.conductorElasticModulus = siOr(conductorElasticModulusEdit_, value.conductorElasticModulus);
    value.conductorArea = siOr(conductorAreaEdit_, value.conductorArea);
    value.conductorDensity = siOr(conductorDensityEdit_, value.conductorDensity);
    value.groundWireSag = siOr(groundWireSagEdit_, value.groundWireSag);
    value.groundWireTension = siOr(groundWireTensionEdit_, value.groundWireTension);
    value.groundWireElasticModulus = siOr(groundWireElasticModulusEdit_, value.groundWireElasticModulus);
    value.groundWireArea = siOr(groundWireAreaEdit_, value.groundWireArea);
    value.groundWireDensity = siOr(groundWireDensityEdit_, value.groundWireDensity);
    value.insulatorLength = siOr(insulatorLengthEdit_, value.insulatorLength);
    value.insulatorElasticModulus = siOr(insulatorElasticModulusEdit_, value.insulatorElasticModulus);
    value.insulatorArea = siOr(insulatorAreaEdit_, value.insulatorArea);
    value.insulatorDensity = siOr(insulatorDensityEdit_, value.insulatorDensity);
    value.legElasticModulus = siOr(legEditors_.elasticModulus, value.legElasticModulus);
    value.legArea = siOr(legEditors_.area, value.legArea);
    value.legInertiaY = siOr(legEditors_.inertiaY, value.legInertiaY);
    value.legInertiaZ = siOr(legEditors_.inertiaZ, value.legInertiaZ);
    value.legTorsionConstant = siOr(legEditors_.torsionConstant, value.legTorsionConstant);
    value.legDensity = siOr(legEditors_.density, value.legDensity);
    value.legSectionLibraryKind = legEditors_.sectionLibraryKind;
    value.legSectionName = legEditors_.sectionName;
    value.legSectionParameters = legEditors_.sectionParameters;
    value.braceElasticModulus = siOr(braceEditors_.elasticModulus, value.braceElasticModulus);
    value.braceArea = siOr(braceEditors_.area, value.braceArea);
    value.braceInertiaY = siOr(braceEditors_.inertiaY, value.braceInertiaY);
    value.braceInertiaZ = siOr(braceEditors_.inertiaZ, value.braceInertiaZ);
    value.braceTorsionConstant = siOr(braceEditors_.torsionConstant, value.braceTorsionConstant);
    value.braceDensity = siOr(braceEditors_.density, value.braceDensity);
    value.braceSectionLibraryKind = braceEditors_.sectionLibraryKind;
    value.braceSectionName = braceEditors_.sectionName;
    value.braceSectionParameters = braceEditors_.sectionParameters;
    return value;
}

// 切换塔型时只重置塔头相关尺寸，线路、导线与材料参数保持用户输入。
void TransmissionTowerTemplateDialog::applyTowerTypeDefaults() {
    const QString type = towerTypeCombo_ != nullptr ? towerTypeCombo_->currentData().toString() : QStringLiteral("cup");
    const gt::templates::TransmissionTowerTemplateOptions defaults = gt::templates::transmissionTowerTypeDefaults(type);
    const QSignalBlocker b1(nominalHeightEdit_);
    const QSignalBlocker b2(baseWidthEdit_);
    const QSignalBlocker b3(waistWidthEdit_);
    const QSignalBlocker b4(crossarmLengthEdit_);
    const QSignalBlocker b5(headHeightEdit_);
    const QSignalBlocker b6(crossarmDepthEdit_);
    const QSignalBlocker b7(groundWireHeightEdit_);
    const QSignalBlocker b8(insulatorLengthEdit_);
    setupEdit(nominalHeightEdit_, defaults.nominalHeight, QStringLiteral("m"));
    setupEdit(baseWidthEdit_, defaults.baseWidth, QStringLiteral("m"));
    setupEdit(waistWidthEdit_, defaults.waistWidth, QStringLiteral("m"));
    setupEdit(crossarmLengthEdit_, defaults.crossarmLength, QStringLiteral("m"));
    setupEdit(headHeightEdit_, defaults.headHeight, QStringLiteral("m"));
    setupEdit(crossarmDepthEdit_, defaults.crossarmDepth, QStringLiteral("m"));
    setupEdit(groundWireHeightEdit_, defaults.groundWireHeight, QStringLiteral("m"));
    setupEdit(insulatorLengthEdit_, defaults.insulatorLength, QStringLiteral("m"));
    updateTowerTypeLabels();
}

void TransmissionTowerTemplateDialog::updateTowerTypeLabels() {
    const QString type = towerTypeCombo_ != nullptr ? towerTypeCombo_->currentData().toString() : QStringLiteral("cup");
    if (type == QStringLiteral("drum")) {
        crossarmLengthLabel_->setText(QCoreApplication::translate("CGCS", "中横担半长"));
        crossarmLengthEdit_->setToolTip(QCoreApplication::translate("CGCS", "塔中心线到中相挂点的距离；上、下横担分别取 0.75、0.85 倍，地线横担取 0.85 倍。"));
        headHeightLabel_->setText(QCoreApplication::translate("CGCS", "导线层间距"));
        headHeightEdit_->setToolTip(QCoreApplication::translate("CGCS", "上、中、下三层导线横担之间的竖向距离。"));
    } else if (type == QStringLiteral("cat_head")) {
        crossarmLengthLabel_->setText(QCoreApplication::translate("CGCS", "下横担半长"));
        crossarmLengthEdit_->setToolTip(QCoreApplication::translate("CGCS", "塔中心线到两边相挂点的距离；中相挂在塔头窗口顶横担中部。"));
        headHeightLabel_->setText(QCoreApplication::translate("CGCS", "塔头高度"));
        headHeightEdit_->setToolTip(QCoreApplication::translate("CGCS", "下横担上平面（腰部）到顶横担下平面的高度。"));
    } else {
        crossarmLengthLabel_->setText(QCoreApplication::translate("CGCS", "横担半长"));
        crossarmLengthEdit_->setToolTip(QCoreApplication::translate("CGCS", "塔中心线到边相挂点的距离；中相挂在两曲臂之间的横担中部。"));
        headHeightLabel_->setText(QCoreApplication::translate("CGCS", "曲臂高度"));
        headHeightEdit_->setToolTip(QCoreApplication::translate("CGCS", "腰部到横担下平面的高度；呼高即横担下平面标高。"));
    }
}

void TransmissionTowerTemplateDialog::updateControlState() {
    const bool conductors = includeConductorsCheck_ == nullptr || includeConductorsCheck_->isChecked();
    const bool groundWires = includeGroundWiresCheck_ == nullptr || includeGroundWiresCheck_->isChecked();
    for (QWidget* widget : std::initializer_list<QWidget*>{conductorSagEdit_, conductorTensionEdit_,
                                                           conductorElasticModulusEdit_, conductorAreaEdit_,
                                                           conductorDensityEdit_, insulatorLengthEdit_,
                                                           insulatorElasticModulusEdit_, insulatorAreaEdit_,
                                                           insulatorDensityEdit_}) {
        widget->setEnabled(conductors);
    }
    for (QWidget* widget : std::initializer_list<QWidget*>{groundWireSagEdit_, groundWireTensionEdit_,
                                                           groundWireElasticModulusEdit_, groundWireAreaEdit_,
                                                           groundWireDensityEdit_}) {
        widget->setEnabled(groundWires);
    }
    cableSegmentLengthEdit_->setEnabled(conductors || groundWires);
    cableAnalysisTypeCombo_->setEnabled(conductors || groundWires);
}

void TransmissionTowerTemplateDialog::schedulePreviewRefresh() {
    if (previewTimer_ != nullptr) {
        previewTimer_->start();
    }
}

void TransmissionTowerTemplateDialog::chooseSection(BeamMaterialEditors* editors) {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = editors->sectionLibraryKind;
    initial.sectionName = editors->sectionName;
    initial.sectionParameters = editors->sectionParameters;
    initial.elasticModulus = siOr(editors->elasticModulus, initial.elasticModulus);
    initial.area = siOr(editors->area, initial.area);
    initial.inertiaY = siOr(editors->inertiaY, initial.inertiaY);
    initial.inertiaZ = siOr(editors->inertiaZ, initial.inertiaZ);
    initial.torsionConstant = siOr(editors->torsionConstant, initial.torsionConstant);
    initial.density = siOr(editors->density, initial.density);

    SectionSelectionDialog dialog(initial, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const SectionSelectionDialog::Result selected = dialog.result();
    editors->sectionLibraryKind = selected.sectionLibraryKind.trimmed().toLower();
    editors->sectionName = selected.sectionName.trimmed();
    editors->sectionParameters = selected.sectionParameters;
    editors->elasticModulus->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    editors->area->setSiValue(selected.area, QStringLiteral("mm2"));
    editors->inertiaY->setSiValue(selected.inertiaY, QStringLiteral("mm4"));
    editors->inertiaZ->setSiValue(selected.inertiaZ, QStringLiteral("mm4"));
    editors->torsionConstant->setSiValue(selected.torsionConstant, QStringLiteral("mm4"));
    editors->density->setSiValue(selected.density, QStringLiteral("kg/m3"));
    updateSectionLabel(editors);
    schedulePreviewRefresh();
}

void TransmissionTowerTemplateDialog::updateSectionLabel(BeamMaterialEditors* editors) {
    if (editors == nullptr || editors->sectionLabel == nullptr) {
        return;
    }
    const QString kindLabel = gt::sections::sectionShapeLabel(editors->sectionLibraryKind);
    if (kindLabel.isEmpty() && editors->sectionName.trimmed().isEmpty()) {
        editors->sectionLabel->setText(QCoreApplication::translate("CGCS", "未选择截面（按下方参数）"));
        return;
    }
    editors->sectionLabel->setText(editors->sectionName.trimmed().isEmpty()
                                       ? kindLabel
                                       : QStringLiteral("%1 · %2").arg(kindLabel.isEmpty() ? QCoreApplication::translate("CGCS", "截面") : kindLabel,
                                                                       editors->sectionName.trimmed()));
}

int TransmissionTowerTemplateDialog::estimatedNodeCount() const {
    const int towers = towerCountSpin_ != nullptr ? towerCountSpin_->value() : 3;
    const double panel = std::max(0.5, siOr(panelHeightEdit_, 3.0));
    const double height = siOr(nominalHeightEdit_, 30.0) + 3.0 * siOr(headHeightEdit_, 10.0);
    const double segmentLength = std::max(0.2, siOr(cableSegmentLengthEdit_, 5.0));
    const int segments = static_cast<int>(std::ceil(siOr(spanLengthEdit_, 300.0) / segmentLength));
    return static_cast<int>(towers * (8.0 * height / panel + 200.0) + (towers - 1) * 8.0 * segments);
}

void TransmissionTowerTemplateDialog::refreshPreview() {
    if (previewViewport_ == nullptr || previewInfoLabel_ == nullptr) {
        return;
    }
    const int estimate = estimatedNodeCount();
    if (estimate > kPreviewNodeLimit) {
        previewModel_.reset();
        previewViewport_->setGuiModel(nullptr);
        previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "当前规模约 %1 个节点，预览已暂停；创建时仍会按当前参数生成。").arg(estimate));
        return;
    }

    auto model = std::make_unique<gt::model::GuiModel>();
    gt::templates::TransmissionTowerTemplateResult result;
    try {
        result = gt::templates::createTransmissionLine(*model, options());
    } catch (const std::exception& ex) {
        previewModel_.reset();
        previewViewport_->setGuiModel(nullptr);
        previewInfoLabel_->setText(QString::fromUtf8(ex.what()));
        return;
    }
    if (!result.ok) {
        previewModel_.reset();
        previewViewport_->setGuiModel(nullptr);
        previewInfoLabel_->setText(result.message);
        return;
    }

    previewModel_ = std::move(model);
    previewViewport_->setGuiModel(previewModel_.get());
    previewViewport_->fitView();
    const QJsonObject data = result.data;
    QString text = QCoreApplication::translate("CGCS", "塔 %1 基（塔高 %2 m）| 节点 %3 | 塔材 %4（主材 %5 / 辅材 %6）| 支座 %7")
                       .arg(data.value(QStringLiteral("towerCount")).toInt())
                       .arg(data.value(QStringLiteral("towerHeight")).toDouble(), 0, 'f', 1)
                       .arg(data.value(QStringLiteral("nodeCount")).toInt())
                       .arg(data.value(QStringLiteral("beamElementCount")).toInt())
                       .arg(data.value(QStringLiteral("legBeamCount")).toInt())
                       .arg(data.value(QStringLiteral("braceBeamCount")).toInt())
                       .arg(data.value(QStringLiteral("supportCount")).toInt());
    const int conductorCount = data.value(QStringLiteral("conductorElementCount")).toInt();
    const int groundWireCount = data.value(QStringLiteral("groundWireElementCount")).toInt();
    if (conductorCount > 0) {
        text += QCoreApplication::translate("CGCS", "\n导线 %1 相 · %2 段（每档 %5 段），水平张力 %3 kN | 绝缘子串 %4")
                    .arg(data.value(QStringLiteral("phaseCount")).toInt())
                    .arg(conductorCount)
                    .arg(data.value(QStringLiteral("conductorHorizontalTension")).toDouble() / 1000.0, 0, 'f', 2)
                    .arg(data.value(QStringLiteral("insulatorCount")).toInt())
                    .arg(data.value(QStringLiteral("cableSegmentsPerSpan")).toInt());
    }
    if (groundWireCount > 0) {
        text += QCoreApplication::translate("CGCS", "\n地线 %1 根 · %2 段，水平张力 %3 kN")
                    .arg(data.value(QStringLiteral("groundWireCount")).toInt())
                    .arg(groundWireCount)
                    .arg(data.value(QStringLiteral("groundWireHorizontalTension")).toDouble() / 1000.0, 0, 'f', 2);
    }
    if (data.value(QStringLiteral("towerCount")).toInt() < 2) {
        text += QStringLiteral("\n单基塔不生成导线与地线。");
    } else {
        text += QStringLiteral("\n提示：塔与长索刚度相差悬殊，静力/动力分析的求解算法建议选“快速”（阻尼牛顿）。");
    }
    previewInfoLabel_->setText(text);
}
