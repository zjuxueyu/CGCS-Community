#include <QCoreApplication>
#include "dialogs/SpaceFrameTemplateDialog.h"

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

void setupLengthEdit(gt::ui::UnitValueWidget* edit, double value, const QString& unitId = QStringLiteral("m")) {
    if (edit == nullptr) {
        return;
    }
    edit->setRange(0.0, 1.0e9);
    edit->setDecimals(6);
    edit->setSingleStep(0.1);
    edit->setSiValue(value, unitId);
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

SpaceFrameTemplateDialog::SpaceFrameTemplateDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "网架模板"));
    setModal(true);
    resize(gt::ui::dp(1120), gt::ui::dp(720));
    setMinimumSize(gt::ui::dps(920, 560));
    buildUi();
    setOptions(gt::templates::SpaceFrameTemplateOptions());
    connectPreviewInputs();
    refreshPreview();
}

void SpaceFrameTemplateDialog::buildUi() {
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
    kindCombo_ = new QComboBox(basicGroup);
    kindCombo_->addItem(QCoreApplication::translate("CGCS", "平面网架"), QStringLiteral("flat"));
    kindCombo_->addItem(QCoreApplication::translate("CGCS", "柱面网架"), QStringLiteral("cylindrical"));
    kindCombo_->addItem(QCoreApplication::translate("CGCS", "球面网架"), QStringLiteral("spherical"));
    spanXEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    spanYEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    divisionsXSpin_ = new QSpinBox(basicGroup);
    divisionsYSpin_ = new QSpinBox(basicGroup);
    for (QSpinBox* spin : {divisionsXSpin_, divisionsYSpin_}) {
        spin->setRange(1, 200);
        spin->setSingleStep(1);
    }
    basicForm->addRow(QCoreApplication::translate("CGCS", "名称"), nameEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "类型"), kindCombo_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "X向跨度"), spanXEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "Y向跨度"), spanYEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "X向划分"), divisionsXSpin_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "Y向划分"), divisionsYSpin_);
    parameterLayout->addWidget(basicGroup);

    auto* shapeGroup = new QGroupBox(QCoreApplication::translate("CGCS", "曲面与层高"), parameterPanel);
    auto* shapeForm = new QFormLayout(shapeGroup);
    shapeForm->setHorizontalSpacing(gt::ui::dp(12));
    shapeForm->setVerticalSpacing(gt::ui::dp(8));
    depthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, shapeGroup);
    riseEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, shapeGroup);
    radiusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, shapeGroup);
    shapeForm->addRow(QCoreApplication::translate("CGCS", "层间高度"), depthEdit_);
    shapeForm->addRow(QCoreApplication::translate("CGCS", "矢高"), riseEdit_);
    shapeForm->addRow(QCoreApplication::translate("CGCS", "半径"), radiusEdit_);
    parameterLayout->addWidget(shapeGroup);

    auto* systemGroup = new QGroupBox(QCoreApplication::translate("CGCS", "体系设置"), parameterPanel);
    auto* systemForm = new QFormLayout(systemGroup);
    systemForm->setHorizontalSpacing(gt::ui::dp(12));
    systemForm->setVerticalSpacing(gt::ui::dp(8));
    doubleLayerCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "双层网架"), systemGroup);
    denseGridLayerCombo_ = new QComboBox(systemGroup);
    denseGridLayerCombo_->addItem(QCoreApplication::translate("CGCS", "上弦密网格"), QStringLiteral("upper"));
    denseGridLayerCombo_->addItem(QCoreApplication::translate("CGCS", "下弦密网格"), QStringLiteral("lower"));
    includeDiagonalsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成腹杆"), systemGroup);
    includeSupportsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成支座约束"), systemGroup);
    supportModeCombo_ = new QComboBox(systemGroup);
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "角点"), QStringLiteral("corners"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "边界"), QStringLiteral("edges"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "全部网格点"), QStringLiteral("all"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "不生成"), QStringLiteral("none"));
    systemForm->addRow(QString(), doubleLayerCheck_);
    systemForm->addRow(QCoreApplication::translate("CGCS", "密网格层"), denseGridLayerCombo_);
    systemForm->addRow(QString(), includeDiagonalsCheck_);
    systemForm->addRow(QString(), includeSupportsCheck_);
    systemForm->addRow(QCoreApplication::translate("CGCS", "支座位置"), supportModeCombo_);
    parameterLayout->addWidget(systemGroup);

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
    displayStyle.cableWidth = 2.0;
    displayStyle.rodWidth = 2.0;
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
    connect(previewTimer_, &QTimer::timeout, this, &SpaceFrameTemplateDialog::refreshPreview);
}

void SpaceFrameTemplateDialog::connectPreviewInputs() {
    connect(nameEdit_, &QLineEdit::textChanged, this, &SpaceFrameTemplateDialog::schedulePreviewRefresh);
    connect(kindCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    for (gt::ui::UnitValueWidget* edit : {spanXEdit_,
                                          spanYEdit_,
                                          depthEdit_,
                                          riseEdit_,
                                          radiusEdit_,
                                          elasticModulusEdit_,
                                          areaEdit_,
                                          inertiaYEdit_,
                                          inertiaZEdit_,
                                          torsionEdit_,
                                          densityEdit_}) {
        connect(edit, &gt::ui::UnitValueWidget::valueChanged, this, &SpaceFrameTemplateDialog::schedulePreviewRefresh);
    }
    for (QSpinBox* spin : {divisionsXSpin_, divisionsYSpin_}) {
        connect(spin, qOverload<int>(&QSpinBox::valueChanged), this, &SpaceFrameTemplateDialog::schedulePreviewRefresh);
    }
    connect(doubleLayerCheck_, &QCheckBox::toggled, this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    connect(includeDiagonalsCheck_, &QCheckBox::toggled, this, &SpaceFrameTemplateDialog::schedulePreviewRefresh);
    connect(includeSupportsCheck_, &QCheckBox::toggled, this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    connect(denseGridLayerCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &SpaceFrameTemplateDialog::schedulePreviewRefresh);
    connect(supportModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &SpaceFrameTemplateDialog::schedulePreviewRefresh);
    connect(poissonRatioSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, &SpaceFrameTemplateDialog::schedulePreviewRefresh);
    connect(sectionButton_, &QPushButton::clicked, this, &SpaceFrameTemplateDialog::chooseSection);
}

void SpaceFrameTemplateDialog::setOptions(const gt::templates::SpaceFrameTemplateOptions& inputOptions) {
    const QSignalBlocker nameBlocker(nameEdit_);
    const QSignalBlocker kindBlocker(kindCombo_);
    const QSignalBlocker divisionsXBlocker(divisionsXSpin_);
    const QSignalBlocker divisionsYBlocker(divisionsYSpin_);
    const QSignalBlocker doubleLayerBlocker(doubleLayerCheck_);
    const QSignalBlocker denseLayerBlocker(denseGridLayerCombo_);
    const QSignalBlocker diagonalsBlocker(includeDiagonalsCheck_);
    const QSignalBlocker supportsBlocker(includeSupportsCheck_);
    const QSignalBlocker supportModeBlocker(supportModeCombo_);
    const QSignalBlocker poissonBlocker(poissonRatioSpin_);

    gt::templates::SpaceFrameTemplateOptions value = inputOptions;
    if (value.name.trimmed().isEmpty()) {
        value.name = QStringLiteral("Space Frame");
    }
    nameEdit_->setText(value.name);
    setComboData(kindCombo_, value.kind);
    setupLengthEdit(spanXEdit_, value.spanX);
    setupLengthEdit(spanYEdit_, value.spanY);
    divisionsXSpin_->setValue(std::clamp(value.divisionsX, 1, 200));
    divisionsYSpin_->setValue(std::clamp(value.divisionsY, 1, 200));
    setupLengthEdit(depthEdit_, value.depth);
    setupLengthEdit(riseEdit_, value.rise);
    setupLengthEdit(radiusEdit_, value.radius);
    doubleLayerCheck_->setChecked(value.doubleLayer);
    setComboData(denseGridLayerCombo_, value.denseGridLayer);
    includeDiagonalsCheck_->setChecked(value.includeDiagonals);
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

gt::templates::SpaceFrameTemplateOptions SpaceFrameTemplateDialog::options() const {
    gt::templates::SpaceFrameTemplateOptions value;
    value.name = nameEdit_ != nullptr ? nameEdit_->text().trimmed() : QString();
    if (value.name.isEmpty()) {
        value.name = QStringLiteral("Space Frame");
    }
    value.kind = kindCombo_ != nullptr ? kindCombo_->currentData().toString() : QStringLiteral("flat");
    if (value.kind.isEmpty()) {
        value.kind = QStringLiteral("flat");
    }
    value.topology = QStringLiteral("upright_square_pyramid");
    value.spanX = spanXEdit_ != nullptr ? spanXEdit_->siValue() : value.spanX;
    value.spanY = spanYEdit_ != nullptr ? spanYEdit_->siValue() : value.spanY;
    value.divisionsX = divisionsXSpin_ != nullptr ? divisionsXSpin_->value() : value.divisionsX;
    value.divisionsY = divisionsYSpin_ != nullptr ? divisionsYSpin_->value() : value.divisionsY;
    value.depth = depthEdit_ != nullptr ? depthEdit_->siValue() : value.depth;
    value.rise = riseEdit_ != nullptr ? riseEdit_->siValue() : value.rise;
    value.radius = radiusEdit_ != nullptr ? radiusEdit_->siValue() : value.radius;
    value.doubleLayer = doubleLayerCheck_ != nullptr ? doubleLayerCheck_->isChecked() : value.doubleLayer;
    value.denseGridLayer = denseGridLayerCombo_ != nullptr ? denseGridLayerCombo_->currentData().toString() : QStringLiteral("upper");
    if (value.denseGridLayer.isEmpty()) {
        value.denseGridLayer = QStringLiteral("upper");
    }
    value.includeDiagonals = includeDiagonalsCheck_ != nullptr ? includeDiagonalsCheck_->isChecked() : value.includeDiagonals;
    value.includeSupports = includeSupportsCheck_ != nullptr ? includeSupportsCheck_->isChecked() : value.includeSupports;
    value.supportMode = supportModeCombo_ != nullptr ? supportModeCombo_->currentData().toString() : QStringLiteral("corners");
    if (value.supportMode.isEmpty()) {
        value.supportMode = QStringLiteral("corners");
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

void SpaceFrameTemplateDialog::updateControlState() {
    QString kind = kindCombo_ != nullptr ? kindCombo_->currentData().toString() : QStringLiteral("flat");
    if (kind.isEmpty()) {
        kind = QStringLiteral("flat");
    }
    const bool curved = kind != QStringLiteral("flat");
    if (riseEdit_ != nullptr) {
        riseEdit_->setEnabled(curved);
    }
    if (radiusEdit_ != nullptr) {
        radiusEdit_->setEnabled(curved);
    }
    const bool doubleLayer = doubleLayerCheck_ != nullptr && doubleLayerCheck_->isChecked();
    if (depthEdit_ != nullptr) {
        depthEdit_->setEnabled(doubleLayer);
    }
    if (denseGridLayerCombo_ != nullptr) {
        denseGridLayerCombo_->setEnabled(doubleLayer);
    }
    if (includeDiagonalsCheck_ != nullptr) {
        includeDiagonalsCheck_->setEnabled(doubleLayer);
    }
    if (supportModeCombo_ != nullptr) {
        supportModeCombo_->setEnabled(includeSupportsCheck_ != nullptr && includeSupportsCheck_->isChecked());
    }
}

void SpaceFrameTemplateDialog::schedulePreviewRefresh() {
    if (previewTimer_ != nullptr) {
        previewTimer_->start();
    }
}

void SpaceFrameTemplateDialog::chooseSection() {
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

void SpaceFrameTemplateDialog::updateSectionLabel() {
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

int SpaceFrameTemplateDialog::estimatedNodeCount() const {
    const int dx = divisionsXSpin_ != nullptr ? divisionsXSpin_->value() : 1;
    const int dy = divisionsYSpin_ != nullptr ? divisionsYSpin_->value() : 1;
    const int gridCount = (dx + 1) * (dy + 1);
    if (doubleLayerCheck_ != nullptr && doubleLayerCheck_->isChecked()) {
        return gridCount + dx * dy;
    }
    return gridCount;
}

void SpaceFrameTemplateDialog::refreshPreview() {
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
    const gt::templates::SpaceFrameTemplateResult result =
        gt::templates::createSpaceFrame(*model, options());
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
    previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "节点 %1 | 梁单元 %2 | 腹杆 %3 | 支座 %4")
                                   .arg(data.value(QStringLiteral("nodeCount")).toInt())
                                   .arg(data.value(QStringLiteral("beamElementCount")).toInt())
                                   .arg(data.value(QStringLiteral("webMemberCount")).toInt())
                                   .arg(data.value(QStringLiteral("supportCount")).toInt()));
}
