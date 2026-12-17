#include <QCoreApplication>
#include "dialogs/CableNetTemplateDialog.h"

#include "dialogs/RingBeamOptionGroup.h"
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

namespace {

constexpr int kPreviewNodeLimit = 12000;

int findDataIndex(QComboBox* combo, const QString& value) {
    if (combo == nullptr) {
        return -1;
    }
    const int index = combo->findData(value.trimmed().toLower());
    return index >= 0 ? index : 0;
}

void setComboData(QComboBox* combo, const QString& value) {
    if (combo != nullptr) {
        combo->setCurrentIndex(findDataIndex(combo, value));
    }
}

void addEquilibriumModes(QComboBox* combo) {
    using gt::templates::CableEquilibriumMode;
    combo->addItem(QCoreApplication::translate("CGCS", "找形"), gt::templates::cableEquilibriumModeKey(CableEquilibriumMode::FormFinding));
    combo->addItem(QCoreApplication::translate("CGCS", "找力"), gt::templates::cableEquilibriumModeKey(CableEquilibriumMode::ForceFinding));
    combo->addItem(QCoreApplication::translate("CGCS", "不求平衡"), gt::templates::cableEquilibriumModeKey(CableEquilibriumMode::None));
    combo->setToolTip(QStringLiteral("找形：按各类索初始力求平衡形状；找力：按给定形状求自应力，最大索力取给定值。"
                                     "求得平衡后模板杆件转为 type1，未能求得平衡时按原参数建立。"));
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

} // namespace

CableNetTemplateDialog::CableNetTemplateDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "索网模板"));
    setModal(true);
    resize(gt::ui::dp(1120), gt::ui::dp(720));
    setMinimumSize(gt::ui::dps(900, 560));
    buildUi();
    setOptions(gt::templates::CableNetTemplateOptions());
    connectPreviewInputs();
    refreshPreview();
}

void CableNetTemplateDialog::buildUi() {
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

    auto* basicGroup = new QGroupBox(QCoreApplication::translate("CGCS", "几何与网格"), parameterPanel);
    auto* basicForm = new QFormLayout(basicGroup);
    basicForm->setHorizontalSpacing(gt::ui::dp(12));
    basicForm->setVerticalSpacing(gt::ui::dp(8));
    nameEdit_ = new QLineEdit(basicGroup);
    boundaryShapeCombo_ = new QComboBox(basicGroup);
    boundaryShapeCombo_->addItem(QCoreApplication::translate("CGCS", "椭圆边界"), QStringLiteral("ellipse"));
    boundaryShapeCombo_->addItem(QCoreApplication::translate("CGCS", "矩形边界"), QStringLiteral("rectangle"));
    spanXEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    spanYEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    divisionsXSpin_ = new QSpinBox(basicGroup);
    divisionsYSpin_ = new QSpinBox(basicGroup);
    divisionsXSpin_->setRange(1, 300);
    divisionsYSpin_->setRange(1, 300);
    riseXEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    sagYEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    basicForm->addRow(QCoreApplication::translate("CGCS", "名称"), nameEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "边界"), boundaryShapeCombo_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "X 向跨度"), spanXEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "Y 向跨度"), spanYEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "X 向划分"), divisionsXSpin_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "Y 向划分"), divisionsYSpin_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "X 向起拱"), riseXEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "Y 向下垂"), sagYEdit_);
    parameterLayout->addWidget(basicGroup);

    auto* forceGroup = new QGroupBox(QCoreApplication::translate("CGCS", "初始力"), parameterPanel);
    auto* forceForm = new QFormLayout(forceGroup);
    equilibriumModeCombo_ = new QComboBox(forceGroup);
    addEquilibriumModes(equilibriumModeCombo_);
    maxCableForceEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    initialForceEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    carryingForceEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    stabilizingForceEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    forceForm->addRow(QCoreApplication::translate("CGCS", "平衡方式"), equilibriumModeCombo_);
    forceForm->addRow(QCoreApplication::translate("CGCS", "最大索力"), maxCableForceEdit_);
    forceForm->addRow(QCoreApplication::translate("CGCS", "默认初始力"), initialForceEdit_);
    forceForm->addRow(QCoreApplication::translate("CGCS", "承重索初始力"), carryingForceEdit_);
    forceForm->addRow(QCoreApplication::translate("CGCS", "稳定索初始力"), stabilizingForceEdit_);
    parameterLayout->addWidget(forceGroup);

    auto* materialGroup = new QGroupBox(QCoreApplication::translate("CGCS", "索材料"), parameterPanel);
    auto* materialForm = new QFormLayout(materialGroup);
    carryingElasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, materialGroup);
    carryingAreaEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, materialGroup);
    carryingDensityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, materialGroup);
    stabilizingElasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, materialGroup);
    stabilizingAreaEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, materialGroup);
    stabilizingDensityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, materialGroup);
    auto* carryingSectionRow = new QWidget(materialGroup);
    auto* carryingSectionLayout = new QHBoxLayout(carryingSectionRow);
    carryingSectionLayout->setContentsMargins(0, 0, 0, 0);
    carryingSectionLayout->setSpacing(gt::ui::dp(8));
    carryingSectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), carryingSectionRow);
    carryingSectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), carryingSectionRow);
    carryingSectionLabel_->setWordWrap(true);
    carryingSectionLayout->addWidget(carryingSectionButton_);
    carryingSectionLayout->addWidget(carryingSectionLabel_, 1);
    auto* stabilizingSectionRow = new QWidget(materialGroup);
    auto* stabilizingSectionLayout = new QHBoxLayout(stabilizingSectionRow);
    stabilizingSectionLayout->setContentsMargins(0, 0, 0, 0);
    stabilizingSectionLayout->setSpacing(gt::ui::dp(8));
    stabilizingSectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), stabilizingSectionRow);
    stabilizingSectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), stabilizingSectionRow);
    stabilizingSectionLabel_->setWordWrap(true);
    stabilizingSectionLayout->addWidget(stabilizingSectionButton_);
    stabilizingSectionLayout->addWidget(stabilizingSectionLabel_, 1);
    materialForm->addRow(QCoreApplication::translate("CGCS", "承重索 E"), carryingElasticModulusEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "承重索 A"), carryingAreaEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "承重索密度"), carryingDensityEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "稳定索 E"), stabilizingElasticModulusEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "稳定索 A"), stabilizingAreaEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "稳定索密度"), stabilizingDensityEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "承重索截面"), carryingSectionRow);
    materialForm->addRow(QCoreApplication::translate("CGCS", "稳定索截面"), stabilizingSectionRow);
    parameterLayout->addWidget(materialGroup);

    auto* supportGroup = new QGroupBox(QCoreApplication::translate("CGCS", "支座"), parameterPanel);
    auto* supportForm = new QFormLayout(supportGroup);
    includeSupportsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成支座约束"), supportGroup);
    supportModeCombo_ = new QComboBox(supportGroup);
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "边界"), QStringLiteral("boundary"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "角点"), QStringLiteral("corners"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "X 向边"), QStringLiteral("x_edges"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "Y 向边"), QStringLiteral("y_edges"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "不生成"), QStringLiteral("none"));
    supportForm->addRow(QString(), includeSupportsCheck_);
    supportForm->addRow(QCoreApplication::translate("CGCS", "支座位置"), supportModeCombo_);
    parameterLayout->addWidget(supportGroup);

    ringBeamGroup_ = new RingBeamOptionGroup(this);
    ringBeamGroupBox_ = ringBeamGroup_->build(parameterPanel);
    ringBeamGroupBox_->setToolTip(QCoreApplication::translate("CGCS", "仅椭圆边界支持环梁；矩形边界将忽略此设置。"));
    parameterLayout->addWidget(ringBeamGroupBox_);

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
    previewViewport_->setDisplayOptions(displayOptions);
    SceneViewportWidget::DisplayStyle displayStyle = previewViewport_->displayStyle();
    displayStyle.cableWidth = 1.8;
    previewViewport_->setDisplayStyle(displayStyle);
    previewLayout->addWidget(previewViewport_, 1);
    previewInfoLabel_ = new QLabel(previewPanel);
    previewInfoLabel_->setWordWrap(true);
    previewInfoLabel_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Minimum);
    previewLayout->addWidget(previewInfoLabel_, 0);
    splitter->addWidget(previewPanel);
    splitter->setSizes({gt::ui::dp(390), gt::ui::dp(700)});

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
    previewTimer_->setInterval(120);
    connect(previewTimer_, &QTimer::timeout, this, &CableNetTemplateDialog::refreshPreview);
}

void CableNetTemplateDialog::connectPreviewInputs() {
    connect(nameEdit_, &QLineEdit::textChanged, this, &CableNetTemplateDialog::schedulePreviewRefresh);
    connect(boundaryShapeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &CableNetTemplateDialog::schedulePreviewRefresh);
    for (gt::ui::UnitValueWidget* edit : {spanXEdit_, spanYEdit_, riseXEdit_, sagYEdit_,
                                          initialForceEdit_, carryingForceEdit_, stabilizingForceEdit_,
                                          carryingElasticModulusEdit_, carryingAreaEdit_, carryingDensityEdit_,
                                          stabilizingElasticModulusEdit_, stabilizingAreaEdit_, stabilizingDensityEdit_}) {
        connect(edit, &gt::ui::UnitValueWidget::valueChanged, this, &CableNetTemplateDialog::schedulePreviewRefresh);
    }
    for (QSpinBox* spin : {divisionsXSpin_, divisionsYSpin_}) {
        connect(spin, qOverload<int>(&QSpinBox::valueChanged), this, &CableNetTemplateDialog::schedulePreviewRefresh);
    }
    connect(includeSupportsCheck_, &QCheckBox::toggled, this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    connect(supportModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &CableNetTemplateDialog::schedulePreviewRefresh);
    connect(equilibriumModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &CableNetTemplateDialog::updateControlState);
    connect(carryingSectionButton_, &QPushButton::clicked, this, &CableNetTemplateDialog::chooseCarryingSection);
    connect(stabilizingSectionButton_, &QPushButton::clicked, this, &CableNetTemplateDialog::chooseStabilizingSection);
    // 矩形边界不支持环梁：切换边界时更新环梁组可用状态。
    connect(boundaryShapeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
        updateControlState();
    });
    if (ringBeamGroup_ != nullptr) {
        connect(ringBeamGroup_, &RingBeamOptionGroup::changed, this, &CableNetTemplateDialog::schedulePreviewRefresh);
    }
}

void CableNetTemplateDialog::setOptions(const gt::templates::CableNetTemplateOptions& inputOptions) {
    const QSignalBlocker nameBlocker(nameEdit_);
    const QSignalBlocker boundaryBlocker(boundaryShapeCombo_);
    const QSignalBlocker dxBlocker(divisionsXSpin_);
    const QSignalBlocker dyBlocker(divisionsYSpin_);
    const QSignalBlocker supportsBlocker(includeSupportsCheck_);
    const QSignalBlocker supportModeBlocker(supportModeCombo_);
    const QSignalBlocker equilibriumBlocker(equilibriumModeCombo_);

    gt::templates::CableNetTemplateOptions value = inputOptions;
    if (value.name.trimmed().isEmpty()) {
        value.name = QStringLiteral("Cable Net");
    }
    nameEdit_->setText(value.name);
    setComboData(boundaryShapeCombo_, value.boundaryShape);
    setupEdit(spanXEdit_, value.spanX, QStringLiteral("m"));
    setupEdit(spanYEdit_, value.spanY, QStringLiteral("m"));
    divisionsXSpin_->setValue(std::clamp(value.divisionsX, 1, 300));
    divisionsYSpin_->setValue(std::clamp(value.divisionsY, 1, 300));
    setupEdit(riseXEdit_, value.riseX, QStringLiteral("m"));
    setupEdit(sagYEdit_, value.sagY, QStringLiteral("m"));
    setComboData(equilibriumModeCombo_, gt::templates::cableEquilibriumModeKey(value.equilibriumMode));
    setupEdit(maxCableForceEdit_, value.maxCableForce, QStringLiteral("kN"));
    setupEdit(initialForceEdit_, value.initialForce, QStringLiteral("kN"));
    setupEdit(carryingForceEdit_, value.carryingForce, QStringLiteral("kN"));
    setupEdit(stabilizingForceEdit_, value.stabilizingForce, QStringLiteral("kN"));
    setupEdit(carryingElasticModulusEdit_, value.carryingElasticModulus, QStringLiteral("GPa"));
    setupEdit(carryingAreaEdit_, value.carryingArea, QStringLiteral("mm2"));
    setupEdit(carryingDensityEdit_, value.carryingDensity, QStringLiteral("kg/m3"));
    carryingSectionLibraryKind_ = value.carryingSectionLibraryKind.trimmed().toLower();
    carryingSectionName_ = value.carryingSectionName.trimmed();
    carryingSectionParameters_ = value.carryingSectionParameters;
    setupEdit(stabilizingElasticModulusEdit_, value.stabilizingElasticModulus, QStringLiteral("GPa"));
    setupEdit(stabilizingAreaEdit_, value.stabilizingArea, QStringLiteral("mm2"));
    setupEdit(stabilizingDensityEdit_, value.stabilizingDensity, QStringLiteral("kg/m3"));
    stabilizingSectionLibraryKind_ = value.stabilizingSectionLibraryKind.trimmed().toLower();
    stabilizingSectionName_ = value.stabilizingSectionName.trimmed();
    stabilizingSectionParameters_ = value.stabilizingSectionParameters;
    includeSupportsCheck_->setChecked(value.includeSupports);
    setComboData(supportModeCombo_, value.supportMode);
    if (ringBeamGroup_ != nullptr) {
        ringBeamGroup_->setState(value.includeRingBeam, value.ringBeam);
    }
    updateSectionLabels();
    updateControlState();
}

gt::templates::CableNetTemplateOptions CableNetTemplateDialog::options() const {
    gt::templates::CableNetTemplateOptions value;
    value.name = nameEdit_ != nullptr && !nameEdit_->text().trimmed().isEmpty()
                     ? nameEdit_->text().trimmed()
                     : QStringLiteral("Cable Net");
    value.boundaryShape = boundaryShapeCombo_ != nullptr ? boundaryShapeCombo_->currentData().toString() : QStringLiteral("ellipse");
    value.spanX = spanXEdit_ != nullptr ? spanXEdit_->siValue() : value.spanX;
    value.spanY = spanYEdit_ != nullptr ? spanYEdit_->siValue() : value.spanY;
    value.divisionsX = divisionsXSpin_ != nullptr ? divisionsXSpin_->value() : value.divisionsX;
    value.divisionsY = divisionsYSpin_ != nullptr ? divisionsYSpin_->value() : value.divisionsY;
    value.riseX = riseXEdit_ != nullptr ? riseXEdit_->siValue() : value.riseX;
    value.sagY = sagYEdit_ != nullptr ? sagYEdit_->siValue() : value.sagY;
    if (equilibriumModeCombo_ != nullptr) {
        value.equilibriumMode =
            gt::templates::cableEquilibriumModeFromKey(equilibriumModeCombo_->currentData().toString(), value.equilibriumMode);
    }
    value.maxCableForce = maxCableForceEdit_ != nullptr ? maxCableForceEdit_->siValue() : value.maxCableForce;
    value.initialForce = initialForceEdit_ != nullptr ? initialForceEdit_->siValue() : value.initialForce;
    value.carryingForce = carryingForceEdit_ != nullptr ? carryingForceEdit_->siValue() : value.carryingForce;
    value.stabilizingForce = stabilizingForceEdit_ != nullptr ? stabilizingForceEdit_->siValue() : value.stabilizingForce;
    value.carryingElasticModulus = carryingElasticModulusEdit_ != nullptr ? carryingElasticModulusEdit_->siValue() : value.carryingElasticModulus;
    value.carryingArea = carryingAreaEdit_ != nullptr ? carryingAreaEdit_->siValue() : value.carryingArea;
    value.carryingDensity = carryingDensityEdit_ != nullptr ? carryingDensityEdit_->siValue() : value.carryingDensity;
    value.carryingSectionLibraryKind = carryingSectionLibraryKind_;
    value.carryingSectionName = carryingSectionName_;
    value.carryingSectionParameters = carryingSectionParameters_;
    value.stabilizingElasticModulus = stabilizingElasticModulusEdit_ != nullptr ? stabilizingElasticModulusEdit_->siValue() : value.stabilizingElasticModulus;
    value.stabilizingArea = stabilizingAreaEdit_ != nullptr ? stabilizingAreaEdit_->siValue() : value.stabilizingArea;
    value.stabilizingDensity = stabilizingDensityEdit_ != nullptr ? stabilizingDensityEdit_->siValue() : value.stabilizingDensity;
    value.stabilizingSectionLibraryKind = stabilizingSectionLibraryKind_;
    value.stabilizingSectionName = stabilizingSectionName_;
    value.stabilizingSectionParameters = stabilizingSectionParameters_;
    value.includeSupports = includeSupportsCheck_ != nullptr ? includeSupportsCheck_->isChecked() : value.includeSupports;
    value.supportMode = supportModeCombo_ != nullptr ? supportModeCombo_->currentData().toString() : QStringLiteral("boundary");
    if (ringBeamGroup_ != nullptr) {
        value.includeRingBeam = ringBeamGroup_->enabled();
        value.ringBeam = ringBeamGroup_->profile();
    }
    return value;
}

void CableNetTemplateDialog::updateControlState() {
    if (supportModeCombo_ != nullptr) {
        supportModeCombo_->setEnabled(includeSupportsCheck_ != nullptr && includeSupportsCheck_->isChecked());
    }
    if (maxCableForceEdit_ != nullptr && equilibriumModeCombo_ != nullptr) {
        maxCableForceEdit_->setEnabled(equilibriumModeCombo_->currentData().toString()
                                       == gt::templates::cableEquilibriumModeKey(gt::templates::CableEquilibriumMode::ForceFinding));
    }
    if (ringBeamGroupBox_ != nullptr) {
        const bool isEllipse = boundaryShapeCombo_ == nullptr
                               || boundaryShapeCombo_->currentData().toString() == QStringLiteral("ellipse");
        ringBeamGroupBox_->setEnabled(isEllipse);
    }
}

void CableNetTemplateDialog::schedulePreviewRefresh() {
    if (previewTimer_ != nullptr) {
        previewTimer_->start();
    }
}

void CableNetTemplateDialog::chooseCarryingSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = carryingSectionLibraryKind_;
    initial.sectionName = carryingSectionName_;
    initial.sectionParameters = carryingSectionParameters_;
    initial.elasticModulus = carryingElasticModulusEdit_ != nullptr ? carryingElasticModulusEdit_->siValue() : initial.elasticModulus;
    initial.area = carryingAreaEdit_ != nullptr ? carryingAreaEdit_->siValue() : initial.area;
    initial.density = carryingDensityEdit_ != nullptr ? carryingDensityEdit_->siValue() : initial.density;

    SectionSelectionDialog dialog(initial, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const SectionSelectionDialog::Result selected = dialog.result();
    carryingSectionLibraryKind_ = selected.sectionLibraryKind.trimmed().toLower();
    carryingSectionName_ = selected.sectionName.trimmed();
    carryingSectionParameters_ = selected.sectionParameters;
    if (carryingElasticModulusEdit_ != nullptr) {
        carryingElasticModulusEdit_->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    }
    if (carryingAreaEdit_ != nullptr) {
        carryingAreaEdit_->setSiValue(selected.area, QStringLiteral("mm2"));
    }
    if (carryingDensityEdit_ != nullptr) {
        carryingDensityEdit_->setSiValue(selected.density, QStringLiteral("kg/m3"));
    }
    updateSectionLabels();
    schedulePreviewRefresh();
}

void CableNetTemplateDialog::chooseStabilizingSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = stabilizingSectionLibraryKind_;
    initial.sectionName = stabilizingSectionName_;
    initial.sectionParameters = stabilizingSectionParameters_;
    initial.elasticModulus = stabilizingElasticModulusEdit_ != nullptr ? stabilizingElasticModulusEdit_->siValue() : initial.elasticModulus;
    initial.area = stabilizingAreaEdit_ != nullptr ? stabilizingAreaEdit_->siValue() : initial.area;
    initial.density = stabilizingDensityEdit_ != nullptr ? stabilizingDensityEdit_->siValue() : initial.density;

    SectionSelectionDialog dialog(initial, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const SectionSelectionDialog::Result selected = dialog.result();
    stabilizingSectionLibraryKind_ = selected.sectionLibraryKind.trimmed().toLower();
    stabilizingSectionName_ = selected.sectionName.trimmed();
    stabilizingSectionParameters_ = selected.sectionParameters;
    if (stabilizingElasticModulusEdit_ != nullptr) {
        stabilizingElasticModulusEdit_->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    }
    if (stabilizingAreaEdit_ != nullptr) {
        stabilizingAreaEdit_->setSiValue(selected.area, QStringLiteral("mm2"));
    }
    if (stabilizingDensityEdit_ != nullptr) {
        stabilizingDensityEdit_->setSiValue(selected.density, QStringLiteral("kg/m3"));
    }
    updateSectionLabels();
    schedulePreviewRefresh();
}

void CableNetTemplateDialog::updateSectionLabels() {
    auto updateLabel = [](QLabel* label, const QString& sectionLibraryKind, const QString& sectionName) {
        if (label == nullptr) {
            return;
        }
        const QString kindLabel = gt::sections::sectionShapeLabel(sectionLibraryKind);
        if (kindLabel.isEmpty() && sectionName.trimmed().isEmpty()) {
            label->setText(QCoreApplication::translate("CGCS", "未选择截面"));
            return;
        }
        label->setText(sectionName.trimmed().isEmpty()
                           ? kindLabel
                           : QStringLiteral("%1 · %2").arg(kindLabel.isEmpty() ? QCoreApplication::translate("CGCS", "截面") : kindLabel,
                                                           sectionName.trimmed()));
    };
    updateLabel(carryingSectionLabel_, carryingSectionLibraryKind_, carryingSectionName_);
    updateLabel(stabilizingSectionLabel_, stabilizingSectionLibraryKind_, stabilizingSectionName_);
}

int CableNetTemplateDialog::estimatedNodeCount() const {
    const int nx = (divisionsXSpin_ != nullptr ? divisionsXSpin_->value() : 10) + 1;
    const int ny = (divisionsYSpin_ != nullptr ? divisionsYSpin_->value() : 10) + 1;
    const QString boundary = boundaryShapeCombo_ != nullptr ? boundaryShapeCombo_->currentData().toString() : QStringLiteral("ellipse");
    return boundary == QStringLiteral("ellipse") ? nx * ny + 2 * nx + 2 * ny : nx * ny;
}

void CableNetTemplateDialog::refreshPreview() {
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
    // 预览只生成几何，求平衡在创建时进行。
    gt::templates::CableNetTemplateOptions previewOptions = options();
    previewOptions.equilibriumMode = gt::templates::CableEquilibriumMode::None;
    auto model = std::make_unique<gt::model::GuiModel>();
    const gt::templates::CableNetTemplateResult result = gt::templates::createCableNet(*model, previewOptions);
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
    previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "节点 %1 | 承重索 %2 | 稳定索 %3 | 支座 %4")
                                   .arg(data.value(QStringLiteral("nodeCount")).toInt())
                                   .arg(data.value(QStringLiteral("carryingCableCount")).toInt())
                                   .arg(data.value(QStringLiteral("stabilizingCableCount")).toInt())
                                   .arg(data.value(QStringLiteral("supportCount")).toInt()));
}
