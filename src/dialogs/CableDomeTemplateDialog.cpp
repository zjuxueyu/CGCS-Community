#include <QCoreApplication>
#include "dialogs/CableDomeTemplateDialog.h"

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
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QSplitter>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <exception>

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
    combo->setToolTip(QStringLiteral("找形：按各类索初始力求平衡形状；找力：按给定形状求对称自应力，最大索力取给定值。"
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

CableDomeTemplateDialog::CableDomeTemplateDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "索穹顶模板"));
    setModal(true);
    resize(gt::ui::dp(1120), gt::ui::dp(720));
    setMinimumSize(gt::ui::dps(900, 560));
    buildUi();
    setOptions(gt::templates::CableDomeTemplateOptions());
    connectPreviewInputs();
    refreshPreview();
}

void CableDomeTemplateDialog::buildUi() {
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

    auto* basicGroup = new QGroupBox(QCoreApplication::translate("CGCS", "几何与分环"), parameterPanel);
    auto* basicForm = new QFormLayout(basicGroup);
    basicForm->setHorizontalSpacing(gt::ui::dp(12));
    basicForm->setVerticalSpacing(gt::ui::dp(8));
    nameEdit_ = new QLineEdit(basicGroup);
    typeCombo_ = new QComboBox(basicGroup);
    typeCombo_->addItem(QCoreApplication::translate("CGCS", "Geiger / 肋环索穹顶"), QStringLiteral("rib_ring"));
    typeCombo_->addItem(QCoreApplication::translate("CGCS", "葵花 / Levy 索穹顶"), QStringLiteral("sunflower"));
    spanEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    riseEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    ringCountSpin_ = new QSpinBox(basicGroup);
    sectorCountSpin_ = new QSpinBox(basicGroup);
    ringCountSpin_->setRange(2, 80);
    sectorCountSpin_->setRange(6, 360);
    strutDropEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    centerStrutDropEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    basicForm->addRow(QCoreApplication::translate("CGCS", "名称"), nameEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "类型"), typeCombo_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "跨度"), spanEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "矢高"), riseEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "环数"), ringCountSpin_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "扇区数"), sectorCountSpin_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "撑杆下落"), strutDropEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "中心撑杆下落"), centerStrutDropEdit_);
    parameterLayout->addWidget(basicGroup);

    auto* forceGroup = new QGroupBox(QCoreApplication::translate("CGCS", "初始力"), parameterPanel);
    auto* forceForm = new QFormLayout(forceGroup);
    equilibriumModeCombo_ = new QComboBox(forceGroup);
    addEquilibriumModes(equilibriumModeCombo_);
    maxCableForceEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    initialForceEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    ridgeCableForceEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    hoopCableForceEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    diagonalCableForceEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    forceForm->addRow(QCoreApplication::translate("CGCS", "平衡方式"), equilibriumModeCombo_);
    forceForm->addRow(QCoreApplication::translate("CGCS", "最大索力"), maxCableForceEdit_);
    forceForm->addRow(QCoreApplication::translate("CGCS", "默认初始力"), initialForceEdit_);
    forceForm->addRow(QCoreApplication::translate("CGCS", "径向索"), ridgeCableForceEdit_);
    forceForm->addRow(QCoreApplication::translate("CGCS", "环向索"), hoopCableForceEdit_);
    forceForm->addRow(QCoreApplication::translate("CGCS", "斜索"), diagonalCableForceEdit_);
    parameterLayout->addWidget(forceGroup);

    auto* cableGroup = new QGroupBox(QCoreApplication::translate("CGCS", "索材料"), parameterPanel);
    auto* cableForm = new QFormLayout(cableGroup);
    cableElasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, cableGroup);
    cableAreaEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, cableGroup);
    cableDensityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, cableGroup);
    auto* cableSectionRow = new QWidget(cableGroup);
    auto* cableSectionLayout = new QHBoxLayout(cableSectionRow);
    cableSectionLayout->setContentsMargins(0, 0, 0, 0);
    cableSectionLayout->setSpacing(gt::ui::dp(8));
    cableSectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), cableSectionRow);
    cableSectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), cableSectionRow);
    cableSectionLabel_->setWordWrap(true);
    cableSectionLayout->addWidget(cableSectionButton_);
    cableSectionLayout->addWidget(cableSectionLabel_, 1);
    cableForm->addRow(QCoreApplication::translate("CGCS", "截面"), cableSectionRow);
    cableForm->addRow(QStringLiteral("E"), cableElasticModulusEdit_);
    cableForm->addRow(QStringLiteral("A"), cableAreaEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "密度"), cableDensityEdit_);
    parameterLayout->addWidget(cableGroup);

    auto* strutGroup = new QGroupBox(QCoreApplication::translate("CGCS", "撑杆材料"), parameterPanel);
    auto* strutForm = new QFormLayout(strutGroup);
    strutElasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, strutGroup);
    strutAreaEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, strutGroup);
    strutDensityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, strutGroup);
    auto* strutSectionRow = new QWidget(strutGroup);
    auto* strutSectionLayout = new QHBoxLayout(strutSectionRow);
    strutSectionLayout->setContentsMargins(0, 0, 0, 0);
    strutSectionLayout->setSpacing(gt::ui::dp(8));
    strutSectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), strutSectionRow);
    strutSectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), strutSectionRow);
    strutSectionLabel_->setWordWrap(true);
    strutSectionLayout->addWidget(strutSectionButton_);
    strutSectionLayout->addWidget(strutSectionLabel_, 1);
    strutForm->addRow(QCoreApplication::translate("CGCS", "截面"), strutSectionRow);
    strutForm->addRow(QStringLiteral("E"), strutElasticModulusEdit_);
    strutForm->addRow(QStringLiteral("A"), strutAreaEdit_);
    strutForm->addRow(QCoreApplication::translate("CGCS", "密度"), strutDensityEdit_);
    parameterLayout->addWidget(strutGroup);

    auto* supportGroup = new QGroupBox(QCoreApplication::translate("CGCS", "支座"), parameterPanel);
    auto* supportForm = new QFormLayout(supportGroup);
    includeSupportsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成支座约束"), supportGroup);
    supportModeCombo_ = new QComboBox(supportGroup);
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "边界环"), QStringLiteral("boundary"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "不生成"), QStringLiteral("none"));
    supportForm->addRow(QString(), includeSupportsCheck_);
    supportForm->addRow(QCoreApplication::translate("CGCS", "支座位置"), supportModeCombo_);
    parameterLayout->addWidget(supportGroup);

    ringBeamGroup_ = new RingBeamOptionGroup(this);
    parameterLayout->addWidget(ringBeamGroup_->build(parameterPanel));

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
    displayStyle.beamWidth = 2.0;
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
    connect(previewTimer_, &QTimer::timeout, this, &CableDomeTemplateDialog::refreshPreview);
}

void CableDomeTemplateDialog::connectPreviewInputs() {
    connect(nameEdit_, &QLineEdit::textChanged, this, &CableDomeTemplateDialog::schedulePreviewRefresh);
    connect(typeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &CableDomeTemplateDialog::schedulePreviewRefresh);
    for (gt::ui::UnitValueWidget* edit : {spanEdit_, riseEdit_, strutDropEdit_, centerStrutDropEdit_,
                                          initialForceEdit_, ridgeCableForceEdit_, hoopCableForceEdit_, diagonalCableForceEdit_,
                                          cableElasticModulusEdit_, cableAreaEdit_, cableDensityEdit_,
                                          strutElasticModulusEdit_, strutAreaEdit_, strutDensityEdit_}) {
        connect(edit, &gt::ui::UnitValueWidget::valueChanged, this, &CableDomeTemplateDialog::schedulePreviewRefresh);
    }
    for (QSpinBox* spin : {ringCountSpin_, sectorCountSpin_}) {
        connect(spin, qOverload<int>(&QSpinBox::valueChanged), this, &CableDomeTemplateDialog::schedulePreviewRefresh);
    }
    connect(includeSupportsCheck_, &QCheckBox::toggled, this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    connect(supportModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &CableDomeTemplateDialog::schedulePreviewRefresh);
    connect(equilibriumModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &CableDomeTemplateDialog::updateControlState);
    connect(cableSectionButton_, &QPushButton::clicked, this, &CableDomeTemplateDialog::chooseCableSection);
    connect(strutSectionButton_, &QPushButton::clicked, this, &CableDomeTemplateDialog::chooseStrutSection);
    if (ringBeamGroup_ != nullptr) {
        connect(ringBeamGroup_, &RingBeamOptionGroup::changed, this, &CableDomeTemplateDialog::schedulePreviewRefresh);
    }
}

void CableDomeTemplateDialog::setOptions(const gt::templates::CableDomeTemplateOptions& inputOptions) {
    const QSignalBlocker nameBlocker(nameEdit_);
    const QSignalBlocker typeBlocker(typeCombo_);
    const QSignalBlocker ringsBlocker(ringCountSpin_);
    const QSignalBlocker sectorsBlocker(sectorCountSpin_);
    const QSignalBlocker supportsBlocker(includeSupportsCheck_);
    const QSignalBlocker supportModeBlocker(supportModeCombo_);
    const QSignalBlocker equilibriumBlocker(equilibriumModeCombo_);

    gt::templates::CableDomeTemplateOptions value = inputOptions;
    if (value.name.trimmed().isEmpty()) {
        value.name = QStringLiteral("Cable Dome");
    }
    nameEdit_->setText(value.name);
    setComboData(typeCombo_, value.type);
    setupEdit(spanEdit_, value.span, QStringLiteral("m"));
    setupEdit(riseEdit_, value.rise, QStringLiteral("m"));
    ringCountSpin_->setValue(std::clamp(value.ringCount, 2, 80));
    sectorCountSpin_->setValue(std::clamp(value.sectorCount, 6, 360));
    setupEdit(strutDropEdit_, value.strutDrop, QStringLiteral("m"));
    setupEdit(centerStrutDropEdit_, value.centerStrutDrop, QStringLiteral("m"));
    setComboData(equilibriumModeCombo_, gt::templates::cableEquilibriumModeKey(value.equilibriumMode));
    setupEdit(maxCableForceEdit_, value.maxCableForce, QStringLiteral("kN"));
    setupEdit(initialForceEdit_, value.initialForce, QStringLiteral("kN"));
    setupEdit(ridgeCableForceEdit_, value.ridgeCableForce, QStringLiteral("kN"));
    setupEdit(hoopCableForceEdit_, value.hoopCableForce, QStringLiteral("kN"));
    setupEdit(diagonalCableForceEdit_, value.diagonalCableForce, QStringLiteral("kN"));
    setupEdit(cableElasticModulusEdit_, value.cableElasticModulus, QStringLiteral("GPa"));
    setupEdit(cableAreaEdit_, value.cableArea, QStringLiteral("mm2"));
    setupEdit(cableDensityEdit_, value.cableDensity, QStringLiteral("kg/m3"));
    cableSectionLibraryKind_ = value.cableSectionLibraryKind.trimmed().toLower();
    cableSectionName_ = value.cableSectionName.trimmed();
    cableSectionParameters_ = value.cableSectionParameters;
    setupEdit(strutElasticModulusEdit_, value.strutElasticModulus, QStringLiteral("GPa"));
    setupEdit(strutAreaEdit_, value.strutArea, QStringLiteral("mm2"));
    setupEdit(strutDensityEdit_, value.strutDensity, QStringLiteral("kg/m3"));
    strutSectionLibraryKind_ = value.strutSectionLibraryKind.trimmed().toLower();
    strutSectionName_ = value.strutSectionName.trimmed();
    strutSectionParameters_ = value.strutSectionParameters;
    includeSupportsCheck_->setChecked(value.includeSupports);
    setComboData(supportModeCombo_, value.supportMode);
    if (ringBeamGroup_ != nullptr) {
        ringBeamGroup_->setState(value.includeRingBeam, value.ringBeam);
    }
    updateSectionLabels();
    updateControlState();
}

gt::templates::CableDomeTemplateOptions CableDomeTemplateDialog::options() const {
    gt::templates::CableDomeTemplateOptions value;
    value.name = nameEdit_ != nullptr && !nameEdit_->text().trimmed().isEmpty()
                     ? nameEdit_->text().trimmed()
                     : QStringLiteral("Cable Dome");
    value.type = typeCombo_ != nullptr ? typeCombo_->currentData().toString() : QStringLiteral("rib_ring");
    value.span = spanEdit_ != nullptr ? spanEdit_->siValue() : value.span;
    value.rise = riseEdit_ != nullptr ? riseEdit_->siValue() : value.rise;
    value.ringCount = ringCountSpin_ != nullptr ? ringCountSpin_->value() : value.ringCount;
    value.sectorCount = sectorCountSpin_ != nullptr ? sectorCountSpin_->value() : value.sectorCount;
    value.strutDrop = strutDropEdit_ != nullptr ? strutDropEdit_->siValue() : value.strutDrop;
    value.centerStrutDrop = centerStrutDropEdit_ != nullptr ? centerStrutDropEdit_->siValue() : value.centerStrutDrop;
    if (equilibriumModeCombo_ != nullptr) {
        value.equilibriumMode =
            gt::templates::cableEquilibriumModeFromKey(equilibriumModeCombo_->currentData().toString(), value.equilibriumMode);
    }
    value.maxCableForce = maxCableForceEdit_ != nullptr ? maxCableForceEdit_->siValue() : value.maxCableForce;
    value.initialForce = initialForceEdit_ != nullptr ? initialForceEdit_->siValue() : value.initialForce;
    value.ridgeCableForce = ridgeCableForceEdit_ != nullptr ? ridgeCableForceEdit_->siValue() : value.ridgeCableForce;
    value.hoopCableForce = hoopCableForceEdit_ != nullptr ? hoopCableForceEdit_->siValue() : value.hoopCableForce;
    value.diagonalCableForce = diagonalCableForceEdit_ != nullptr ? diagonalCableForceEdit_->siValue() : value.diagonalCableForce;
    value.cableElasticModulus = cableElasticModulusEdit_ != nullptr ? cableElasticModulusEdit_->siValue() : value.cableElasticModulus;
    value.cableArea = cableAreaEdit_ != nullptr ? cableAreaEdit_->siValue() : value.cableArea;
    value.cableDensity = cableDensityEdit_ != nullptr ? cableDensityEdit_->siValue() : value.cableDensity;
    value.cableSectionLibraryKind = cableSectionLibraryKind_;
    value.cableSectionName = cableSectionName_;
    value.cableSectionParameters = cableSectionParameters_;
    value.strutElasticModulus = strutElasticModulusEdit_ != nullptr ? strutElasticModulusEdit_->siValue() : value.strutElasticModulus;
    value.strutArea = strutAreaEdit_ != nullptr ? strutAreaEdit_->siValue() : value.strutArea;
    value.strutDensity = strutDensityEdit_ != nullptr ? strutDensityEdit_->siValue() : value.strutDensity;
    value.strutSectionLibraryKind = strutSectionLibraryKind_;
    value.strutSectionName = strutSectionName_;
    value.strutSectionParameters = strutSectionParameters_;
    value.includeSupports = includeSupportsCheck_ != nullptr ? includeSupportsCheck_->isChecked() : value.includeSupports;
    value.supportMode = supportModeCombo_ != nullptr ? supportModeCombo_->currentData().toString() : QStringLiteral("boundary");
    if (ringBeamGroup_ != nullptr) {
        value.includeRingBeam = ringBeamGroup_->enabled();
        value.ringBeam = ringBeamGroup_->profile();
    }
    return value;
}

void CableDomeTemplateDialog::updateControlState() {
    if (supportModeCombo_ != nullptr) {
        supportModeCombo_->setEnabled(includeSupportsCheck_ != nullptr && includeSupportsCheck_->isChecked());
    }
    if (maxCableForceEdit_ != nullptr && equilibriumModeCombo_ != nullptr) {
        maxCableForceEdit_->setEnabled(equilibriumModeCombo_->currentData().toString()
                                       == gt::templates::cableEquilibriumModeKey(gt::templates::CableEquilibriumMode::ForceFinding));
    }
}

void CableDomeTemplateDialog::schedulePreviewRefresh() {
    if (previewTimer_ != nullptr) {
        previewTimer_->start();
    }
}

void CableDomeTemplateDialog::chooseCableSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = cableSectionLibraryKind_;
    initial.sectionName = cableSectionName_;
    initial.sectionParameters = cableSectionParameters_;
    initial.elasticModulus = cableElasticModulusEdit_ != nullptr ? cableElasticModulusEdit_->siValue() : initial.elasticModulus;
    initial.area = cableAreaEdit_ != nullptr ? cableAreaEdit_->siValue() : initial.area;
    initial.density = cableDensityEdit_ != nullptr ? cableDensityEdit_->siValue() : initial.density;

    SectionSelectionDialog dialog(initial, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const SectionSelectionDialog::Result selected = dialog.result();
    cableSectionLibraryKind_ = selected.sectionLibraryKind.trimmed().toLower();
    cableSectionName_ = selected.sectionName.trimmed();
    cableSectionParameters_ = selected.sectionParameters;
    if (cableElasticModulusEdit_ != nullptr) {
        cableElasticModulusEdit_->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    }
    if (cableAreaEdit_ != nullptr) {
        cableAreaEdit_->setSiValue(selected.area, QStringLiteral("mm2"));
    }
    if (cableDensityEdit_ != nullptr) {
        cableDensityEdit_->setSiValue(selected.density, QStringLiteral("kg/m3"));
    }
    updateSectionLabels();
    schedulePreviewRefresh();
}

void CableDomeTemplateDialog::chooseStrutSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = strutSectionLibraryKind_;
    initial.sectionName = strutSectionName_;
    initial.sectionParameters = strutSectionParameters_;
    initial.elasticModulus = strutElasticModulusEdit_ != nullptr ? strutElasticModulusEdit_->siValue() : initial.elasticModulus;
    initial.area = strutAreaEdit_ != nullptr ? strutAreaEdit_->siValue() : initial.area;
    initial.density = strutDensityEdit_ != nullptr ? strutDensityEdit_->siValue() : initial.density;

    SectionSelectionDialog dialog(initial, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const SectionSelectionDialog::Result selected = dialog.result();
    strutSectionLibraryKind_ = selected.sectionLibraryKind.trimmed().toLower();
    strutSectionName_ = selected.sectionName.trimmed();
    strutSectionParameters_ = selected.sectionParameters;
    if (strutElasticModulusEdit_ != nullptr) {
        strutElasticModulusEdit_->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    }
    if (strutAreaEdit_ != nullptr) {
        strutAreaEdit_->setSiValue(selected.area, QStringLiteral("mm2"));
    }
    if (strutDensityEdit_ != nullptr) {
        strutDensityEdit_->setSiValue(selected.density, QStringLiteral("kg/m3"));
    }
    updateSectionLabels();
    schedulePreviewRefresh();
}

void CableDomeTemplateDialog::updateSectionLabels() {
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
    updateLabel(cableSectionLabel_, cableSectionLibraryKind_, cableSectionName_);
    updateLabel(strutSectionLabel_, strutSectionLibraryKind_, strutSectionName_);
}

int CableDomeTemplateDialog::estimatedNodeCount() const {
    const int rings = ringCountSpin_ != nullptr ? ringCountSpin_->value() : 4;
    const int sectors = sectorCountSpin_ != nullptr ? sectorCountSpin_->value() : 24;
    const QString type = typeCombo_ != nullptr ? typeCombo_->currentData().toString() : QStringLiteral("rib_ring");
    return type == QStringLiteral("sunflower")
               ? 2 + sectors + 2 * rings * sectors
               : 2 + rings * sectors + std::max(0, rings - 1) * sectors;
}

void CableDomeTemplateDialog::refreshPreview() {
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
    gt::templates::CableDomeTemplateOptions previewOptions = options();
    previewOptions.equilibriumMode = gt::templates::CableEquilibriumMode::None;
    auto model = std::make_unique<gt::model::GuiModel>();
    gt::templates::CableDomeTemplateResult result;
    try {
        result = gt::templates::createCableDome(*model, previewOptions);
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
    previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "节点 %1 | 索 %2 | 撑杆 %3 | 支座 %4")
                                   .arg(data.value(QStringLiteral("nodeCount")).toInt())
                                   .arg(data.value(QStringLiteral("cableElementCount")).toInt())
                                   .arg(data.value(QStringLiteral("strutElementCount")).toInt())
                                   .arg(data.value(QStringLiteral("supportCount")).toInt()));
}
