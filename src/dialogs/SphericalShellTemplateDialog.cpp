#include <QCoreApplication>
#include "dialogs/SphericalShellTemplateDialog.h"

#include "dialogs/SectionSelectionDialog.h"
#include "SceneViewportWidget.h"
#include "model/GuiModel.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"
#include "model/SectionGeometry.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonObject>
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
    if (combo == nullptr) {
        return;
    }
    combo->setCurrentIndex(findDataIndex(combo, value));
}

void setupLengthEdit(gt::ui::UnitValueWidget* edit, double value) {
    if (edit == nullptr) {
        return;
    }
    edit->setRange(0.0, 1.0e9);
    edit->setDecimals(6);
    edit->setSingleStep(0.1);
    edit->setSiValue(value, QStringLiteral("m"));
}

void setupPositivePhysicalEdit(gt::ui::UnitValueWidget* edit,
                               double value,
                               const QString& unitId,
                               double minimum = 0.0) {
    if (edit == nullptr) {
        return;
    }
    edit->setRange(minimum, 1.0e18);
    edit->setDecimals(6);
    edit->setSiValue(value, unitId);
}

} // namespace

SphericalShellTemplateDialog::SphericalShellTemplateDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "球面网壳模板"));
    setModal(true);
    resize(gt::ui::dp(1120), gt::ui::dp(720));
    setMinimumSize(gt::ui::dps(920, 560));
    buildUi();
    setOptions(gt::templates::SphericalShellTemplateOptions());
    connectPreviewInputs();
    refreshPreview();
}

void SphericalShellTemplateDialog::buildUi() {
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

    auto* basicGroup = new QGroupBox(QCoreApplication::translate("CGCS", "基础参数"), parameterPanel);
    auto* basicForm = new QFormLayout(basicGroup);
    basicForm->setHorizontalSpacing(gt::ui::dp(12));
    basicForm->setVerticalSpacing(gt::ui::dp(8));
    nameEdit_ = new QLineEdit(basicGroup);
    typeCombo_ = new QComboBox(basicGroup);
    typeCombo_->addItem(QCoreApplication::translate("CGCS", "Kiewitt 网壳"), QStringLiteral("kiewitt"));
    typeCombo_->addItem(QCoreApplication::translate("CGCS", "Schwedler 网壳"), QStringLiteral("schwedler"));
    typeCombo_->addItem(QCoreApplication::translate("CGCS", "三向网壳"), QStringLiteral("three_way"));
    typeCombo_->addItem(QCoreApplication::translate("CGCS", "测地网壳"), QStringLiteral("geodesic"));
    spanEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    riseEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    basicForm->addRow(QCoreApplication::translate("CGCS", "名称"), nameEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "类型"), typeCombo_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "水平跨度"), spanEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "矢高"), riseEdit_);
    parameterLayout->addWidget(basicGroup);

    auto* gridGroup = new QGroupBox(QCoreApplication::translate("CGCS", "网格划分"), parameterPanel);
    auto* gridForm = new QFormLayout(gridGroup);
    gridForm->setHorizontalSpacing(gt::ui::dp(12));
    gridForm->setVerticalSpacing(gt::ui::dp(8));
    radialDivisionsSpin_ = new QSpinBox(gridGroup);
    radialDivisionsSpin_->setRange(1, 80);
    circumferentialDivisionsSpin_ = new QSpinBox(gridGroup);
    circumferentialDivisionsSpin_->setRange(6, 360);
    frequencySpin_ = new QSpinBox(gridGroup);
    frequencySpin_->setRange(0, 80);
    frequencySpin_->setSpecialValueText(QStringLiteral("自动"));
    gridForm->addRow(QCoreApplication::translate("CGCS", "径向划分"), radialDivisionsSpin_);
    gridForm->addRow(QCoreApplication::translate("CGCS", "环向划分"), circumferentialDivisionsSpin_);
    gridForm->addRow(QCoreApplication::translate("CGCS", "频率/细分"), frequencySpin_);
    parameterLayout->addWidget(gridGroup);

    auto* supportGroup = new QGroupBox(QCoreApplication::translate("CGCS", "支座"), parameterPanel);
    auto* supportForm = new QFormLayout(supportGroup);
    supportForm->setHorizontalSpacing(gt::ui::dp(12));
    supportForm->setVerticalSpacing(gt::ui::dp(8));
    includeSupportsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成支座约束"), supportGroup);
    supportModeCombo_ = new QComboBox(supportGroup);
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "边界环"), QStringLiteral("boundary"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "边界边"), QStringLiteral("edges"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "角点/特征点"), QStringLiteral("corners"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "不生成"), QStringLiteral("none"));
    supportForm->addRow(QString(), includeSupportsCheck_);
    supportForm->addRow(QCoreApplication::translate("CGCS", "支座位置"), supportModeCombo_);
    parameterLayout->addWidget(supportGroup);

    auto* materialGroup = new QGroupBox(QCoreApplication::translate("CGCS", "材料与截面"), parameterPanel);
    auto* materialForm = new QFormLayout(materialGroup);
    materialForm->setHorizontalSpacing(gt::ui::dp(12));
    materialForm->setVerticalSpacing(gt::ui::dp(8));
    elasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, materialGroup);
    areaEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, materialGroup);
    inertiaYEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, materialGroup);
    inertiaZEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, materialGroup);
    torsionEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, materialGroup);
    densityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, materialGroup);
    poissonRatioSpin_ = new QDoubleSpinBox(materialGroup);
    poissonRatioSpin_->setRange(-0.49, 0.49);
    poissonRatioSpin_->setDecimals(4);
    poissonRatioSpin_->setSingleStep(0.01);
    auto* sectionRow = new QWidget(materialGroup);
    auto* sectionLayout = new QHBoxLayout(sectionRow);
    sectionLayout->setContentsMargins(0, 0, 0, 0);
    sectionLayout->setSpacing(gt::ui::dp(8));
    sectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), sectionRow);
    sectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), sectionRow);
    sectionLabel_->setWordWrap(true);
    sectionLayout->addWidget(sectionButton_);
    sectionLayout->addWidget(sectionLabel_, 1);
    materialForm->addRow(QCoreApplication::translate("CGCS", "截面"), sectionRow);
    materialForm->addRow(QStringLiteral("E"), elasticModulusEdit_);
    materialForm->addRow(QStringLiteral("A"), areaEdit_);
    materialForm->addRow(QStringLiteral("Iy"), inertiaYEdit_);
    materialForm->addRow(QStringLiteral("Iz"), inertiaZEdit_);
    materialForm->addRow(QStringLiteral("J"), torsionEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "密度"), densityEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "泊松比"), poissonRatioSpin_);
    parameterLayout->addWidget(materialGroup);
    parameterLayout->addStretch(1);

    scrollArea->setWidget(parameterPanel);
    splitter->addWidget(scrollArea);

    auto* previewPanel = new QWidget(splitter);
    auto* previewLayout = new QVBoxLayout(previewPanel);
    previewLayout->setContentsMargins(gt::ui::dp(10), 0, 0, 0);
    previewLayout->setSpacing(gt::ui::dp(8));
    auto* previewTitle = new QLabel(QCoreApplication::translate("CGCS", "预览"), previewPanel);
    QFont previewTitleFont = previewTitle->font();
    previewTitleFont.setBold(true);
    previewTitle->setFont(previewTitleFont);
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
    connect(previewTimer_, &QTimer::timeout, this, &SphericalShellTemplateDialog::refreshPreview);
}

void SphericalShellTemplateDialog::connectPreviewInputs() {
    connect(nameEdit_, &QLineEdit::textChanged, this, &SphericalShellTemplateDialog::schedulePreviewRefresh);
    connect(typeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    for (gt::ui::UnitValueWidget* edit : {spanEdit_,
                                          riseEdit_,
                                          elasticModulusEdit_,
                                          areaEdit_,
                                          inertiaYEdit_,
                                          inertiaZEdit_,
                                          torsionEdit_,
                                          densityEdit_}) {
        connect(edit, &gt::ui::UnitValueWidget::valueChanged, this, &SphericalShellTemplateDialog::schedulePreviewRefresh);
    }
    for (QSpinBox* spin : {radialDivisionsSpin_, circumferentialDivisionsSpin_, frequencySpin_}) {
        connect(spin, qOverload<int>(&QSpinBox::valueChanged), this, &SphericalShellTemplateDialog::schedulePreviewRefresh);
    }
    connect(includeSupportsCheck_, &QCheckBox::toggled, this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    connect(supportModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &SphericalShellTemplateDialog::schedulePreviewRefresh);
    connect(poissonRatioSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, &SphericalShellTemplateDialog::schedulePreviewRefresh);
    connect(sectionButton_, &QPushButton::clicked, this, &SphericalShellTemplateDialog::chooseSection);
}

void SphericalShellTemplateDialog::setOptions(const gt::templates::SphericalShellTemplateOptions& inputOptions) {
    const QSignalBlocker nameBlocker(nameEdit_);
    const QSignalBlocker typeBlocker(typeCombo_);
    const QSignalBlocker radialBlocker(radialDivisionsSpin_);
    const QSignalBlocker circumferentialBlocker(circumferentialDivisionsSpin_);
    const QSignalBlocker frequencyBlocker(frequencySpin_);
    const QSignalBlocker supportsBlocker(includeSupportsCheck_);
    const QSignalBlocker supportModeBlocker(supportModeCombo_);
    const QSignalBlocker poissonBlocker(poissonRatioSpin_);

    gt::templates::SphericalShellTemplateOptions value = inputOptions;
    if (value.name.trimmed().isEmpty()) {
        value.name = QStringLiteral("Spherical Shell");
    }
    nameEdit_->setText(value.name);
    setComboData(typeCombo_, value.type);
    setupLengthEdit(spanEdit_, value.span);
    setupLengthEdit(riseEdit_, value.rise);
    radialDivisionsSpin_->setValue(std::clamp(value.radialDivisions, 1, 80));
    circumferentialDivisionsSpin_->setValue(std::clamp(value.circumferentialDivisions, 6, 360));
    frequencySpin_->setValue(std::clamp(value.frequency, 0, 80));
    includeSupportsCheck_->setChecked(value.includeSupports);
    setComboData(supportModeCombo_, value.supportMode);
    setupPositivePhysicalEdit(elasticModulusEdit_, value.elasticModulus, QStringLiteral("GPa"));
    setupPositivePhysicalEdit(areaEdit_, value.area, QStringLiteral("mm2"));
    setupPositivePhysicalEdit(inertiaYEdit_, value.inertiaY, QStringLiteral("mm4"));
    setupPositivePhysicalEdit(inertiaZEdit_, value.inertiaZ, QStringLiteral("mm4"));
    setupPositivePhysicalEdit(torsionEdit_, value.torsionConstant, QStringLiteral("mm4"));
    setupPositivePhysicalEdit(densityEdit_, value.density, QStringLiteral("kg/m3"));
    poissonRatioSpin_->setValue(std::clamp(std::isfinite(value.poissonRatio) ? value.poissonRatio : 0.3,
                                           -0.49,
                                           0.49));
    sectionLibraryKind_ = value.sectionLibraryKind.trimmed().toLower();
    sectionName_ = value.sectionName.trimmed();
    sectionParameters_ = value.sectionParameters;
    updateSectionLabel();
    updateControlState();
}

gt::templates::SphericalShellTemplateOptions SphericalShellTemplateDialog::options() const {
    gt::templates::SphericalShellTemplateOptions value;
    value.name = nameEdit_ != nullptr ? nameEdit_->text().trimmed() : QString();
    if (value.name.isEmpty()) {
        value.name = QStringLiteral("Spherical Shell");
    }
    value.type = typeCombo_ != nullptr ? typeCombo_->currentData().toString() : QStringLiteral("kiewitt");
    if (value.type.isEmpty()) {
        value.type = QStringLiteral("kiewitt");
    }
    value.span = spanEdit_ != nullptr ? spanEdit_->siValue() : value.span;
    value.rise = riseEdit_ != nullptr ? riseEdit_->siValue() : value.rise;
    value.radialDivisions = radialDivisionsSpin_ != nullptr ? radialDivisionsSpin_->value() : value.radialDivisions;
    value.circumferentialDivisions =
        circumferentialDivisionsSpin_ != nullptr ? circumferentialDivisionsSpin_->value() : value.circumferentialDivisions;
    value.frequency = frequencySpin_ != nullptr ? frequencySpin_->value() : value.frequency;
    value.includeSupports = includeSupportsCheck_ != nullptr ? includeSupportsCheck_->isChecked() : value.includeSupports;
    value.supportMode = supportModeCombo_ != nullptr ? supportModeCombo_->currentData().toString() : QStringLiteral("boundary");
    if (value.supportMode.isEmpty()) {
        value.supportMode = QStringLiteral("boundary");
    }
    value.elasticModulus = elasticModulusEdit_ != nullptr ? elasticModulusEdit_->siValue() : value.elasticModulus;
    value.area = areaEdit_ != nullptr ? areaEdit_->siValue() : value.area;
    value.inertiaY = inertiaYEdit_ != nullptr ? inertiaYEdit_->siValue() : value.inertiaY;
    value.inertiaZ = inertiaZEdit_ != nullptr ? inertiaZEdit_->siValue() : value.inertiaZ;
    value.torsionConstant = torsionEdit_ != nullptr ? torsionEdit_->siValue() : value.torsionConstant;
    value.density = densityEdit_ != nullptr ? densityEdit_->siValue() : value.density;
    value.poissonRatio = poissonRatioSpin_ != nullptr ? poissonRatioSpin_->value() : value.poissonRatio;
    value.sectionLibraryKind = sectionLibraryKind_;
    value.sectionName = sectionName_;
    value.sectionParameters = sectionParameters_;
    return value;
}

void SphericalShellTemplateDialog::updateControlState() {
    const QString type = typeCombo_ != nullptr ? typeCombo_->currentData().toString() : QStringLiteral("kiewitt");
    if (circumferentialDivisionsSpin_ != nullptr) {
        circumferentialDivisionsSpin_->setEnabled(type != QStringLiteral("geodesic"));
    }
    if (frequencySpin_ != nullptr) {
        frequencySpin_->setToolTip(type == QStringLiteral("kiewitt")
                                       ? QCoreApplication::translate("CGCS", "Kiewitt 网壳中表示每个扇区内的细分数；0 为按环向划分自动估算。")
                                       : QCoreApplication::translate("CGCS", "三向和测地网壳的细分频率；0 为自动。"));
    }
    if (supportModeCombo_ != nullptr) {
        supportModeCombo_->setEnabled(includeSupportsCheck_ != nullptr && includeSupportsCheck_->isChecked());
    }
}

void SphericalShellTemplateDialog::schedulePreviewRefresh() {
    if (previewTimer_ != nullptr) {
        previewTimer_->start();
    }
}

void SphericalShellTemplateDialog::chooseSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = sectionLibraryKind_;
    initial.sectionName = sectionName_;
    initial.sectionParameters = sectionParameters_;
    initial.elasticModulus = elasticModulusEdit_ != nullptr ? elasticModulusEdit_->siValue() : initial.elasticModulus;
    initial.area = areaEdit_ != nullptr ? areaEdit_->siValue() : initial.area;
    initial.inertiaY = inertiaYEdit_ != nullptr ? inertiaYEdit_->siValue() : initial.inertiaY;
    initial.inertiaZ = inertiaZEdit_ != nullptr ? inertiaZEdit_->siValue() : initial.inertiaZ;
    initial.torsionConstant = torsionEdit_ != nullptr ? torsionEdit_->siValue() : initial.torsionConstant;
    initial.density = densityEdit_ != nullptr ? densityEdit_->siValue() : initial.density;
    initial.poissonRatio = poissonRatioSpin_ != nullptr ? poissonRatioSpin_->value() : initial.poissonRatio;

    SectionSelectionDialog dialog(initial, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    const SectionSelectionDialog::Result selected = dialog.result();
    sectionLibraryKind_ = selected.sectionLibraryKind.trimmed().toLower();
    sectionName_ = selected.sectionName.trimmed();
    sectionParameters_ = selected.sectionParameters;
    if (elasticModulusEdit_ != nullptr) {
        elasticModulusEdit_->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    }
    if (areaEdit_ != nullptr) {
        areaEdit_->setSiValue(selected.area, QStringLiteral("mm2"));
    }
    if (inertiaYEdit_ != nullptr) {
        inertiaYEdit_->setSiValue(selected.inertiaY, QStringLiteral("mm4"));
    }
    if (inertiaZEdit_ != nullptr) {
        inertiaZEdit_->setSiValue(selected.inertiaZ, QStringLiteral("mm4"));
    }
    if (torsionEdit_ != nullptr) {
        torsionEdit_->setSiValue(selected.torsionConstant, QStringLiteral("mm4"));
    }
    if (densityEdit_ != nullptr) {
        densityEdit_->setSiValue(selected.density, QStringLiteral("kg/m3"));
    }
    if (poissonRatioSpin_ != nullptr) {
        poissonRatioSpin_->setValue(std::clamp(std::isfinite(selected.poissonRatio) ? selected.poissonRatio : 0.3,
                                               -0.49,
                                               0.49));
    }
    updateSectionLabel();
    schedulePreviewRefresh();
}

void SphericalShellTemplateDialog::updateSectionLabel() {
    if (sectionLabel_ == nullptr) {
        return;
    }
    const QString label = gt::sections::sectionShapeLabel(sectionLibraryKind_);
    if (label.isEmpty() && sectionName_.trimmed().isEmpty()) {
        sectionLabel_->setText(QCoreApplication::translate("CGCS", "未选择截面"));
        return;
    }
    sectionLabel_->setText(sectionName_.trimmed().isEmpty()
                               ? label
                               : QStringLiteral("%1 · %2").arg(label.isEmpty() ? QCoreApplication::translate("CGCS", "截面") : label,
                                                               sectionName_.trimmed()));
}

int SphericalShellTemplateDialog::estimatedNodeCount() const {
    const QString type = typeCombo_ != nullptr ? typeCombo_->currentData().toString() : QStringLiteral("kiewitt");
    const int radial = radialDivisionsSpin_ != nullptr ? radialDivisionsSpin_->value() : 6;
    const int circumferential = circumferentialDivisionsSpin_ != nullptr ? circumferentialDivisionsSpin_->value() : 24;
    const int frequency = frequencySpin_ != nullptr ? frequencySpin_->value() : 0;
    if (type == QStringLiteral("geodesic")) {
        const int f = std::clamp(frequency > 0 ? frequency : 3, 1, 10);
        return 10 * f * f + 2;
    }
    if (type == QStringLiteral("three_way")) {
        const int f = std::clamp(frequency > 0 ? frequency : radial, 2, 80);
        return 3 * f * f;
    }
    if (type == QStringLiteral("kiewitt")) {
        const int sectors = std::max(3, radial);
        const int subdivisions = std::max(1, frequency > 0 ? frequency : circumferential / std::max(1, sectors));
        return 1 + sectors * subdivisions * radial;
    }
    return 1 + radial * circumferential;
}

void SphericalShellTemplateDialog::refreshPreview() {
    if (previewViewport_ == nullptr || previewInfoLabel_ == nullptr) {
        return;
    }

    const int estimate = estimatedNodeCount();
    if (estimate > kPreviewNodeLimit) {
        previewModel_.reset();
        previewViewport_->setGuiModel(nullptr);
        previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "当前规模约 %1 个节点，预览已暂停；创建时仍会按当前参数生成。")
                                       .arg(estimate));
        return;
    }

    auto model = std::make_unique<gt::model::GuiModel>();
    const gt::templates::SphericalShellTemplateResult result =
        gt::templates::createSphericalShell(*model, options());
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
    previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "节点 %1 | 梁单元 %2 | 支座 %3")
                                   .arg(data.value(QStringLiteral("nodeCount")).toInt())
                                   .arg(data.value(QStringLiteral("beamElementCount")).toInt())
                                   .arg(data.value(QStringLiteral("supportCount")).toInt()));
}
