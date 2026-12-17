#include <QCoreApplication>
#include "dialogs/RingTrussTemplateDialog.h"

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

} // namespace

RingTrussTemplateDialog::RingTrussTemplateDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "环桁架模板"));
    setModal(true);
    resize(gt::ui::dp(1120), gt::ui::dp(720));
    setMinimumSize(gt::ui::dps(900, 560));
    buildUi();
    setOptions(gt::templates::RingTrussTemplateOptions());
    connectPreviewInputs();
    refreshPreview();
}

void RingTrussTemplateDialog::buildUi() {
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

    auto* basicGroup = new QGroupBox(QCoreApplication::translate("CGCS", "几何与分段"), parameterPanel);
    auto* basicForm = new QFormLayout(basicGroup);
    basicForm->setHorizontalSpacing(gt::ui::dp(12));
    basicForm->setVerticalSpacing(gt::ui::dp(8));
    nameEdit_ = new QLineEdit(basicGroup);
    sectionShapeCombo_ = new QComboBox(basicGroup);
    sectionShapeCombo_->addItem(QCoreApplication::translate("CGCS", "三角形截面（3 根主梁，尖朝内）"), QStringLiteral("triangle"));
    sectionShapeCombo_->addItem(QCoreApplication::translate("CGCS", "菱形截面（4 根主梁）"), QStringLiteral("rhombus"));
    semiAxisXEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    semiAxisYEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    segmentCountSpin_ = new QSpinBox(basicGroup);
    segmentCountSpin_->setRange(8, 360);
    widthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    heightEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    centerHeightEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    saddleHeightEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    includeFramesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成横隔框"), basicGroup);
    includeDiagonalsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成 Warren 斜腹杆"), basicGroup);
    basicForm->addRow(QCoreApplication::translate("CGCS", "名称"), nameEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "截面形式"), sectionShapeCombo_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "内圈长半轴"), semiAxisXEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "内圈短半轴"), semiAxisYEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "环向分段数"), segmentCountSpin_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "截面径向宽度"), widthEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "截面竖向高度"), heightEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "内圈标高"), centerHeightEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "马鞍起伏幅值"), saddleHeightEdit_);
    basicForm->addRow(QString(), includeFramesCheck_);
    basicForm->addRow(QString(), includeDiagonalsCheck_);
    parameterLayout->addWidget(basicGroup);

    auto* materialGroup = new QGroupBox(QCoreApplication::translate("CGCS", "主梁与腹杆材料"), parameterPanel);
    auto* materialForm = new QFormLayout(materialGroup);
    elasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, materialGroup);
    areaEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, materialGroup);
    inertiaYEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, materialGroup);
    inertiaZEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, materialGroup);
    torsionConstantEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, materialGroup);
    densityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, materialGroup);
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
    materialForm->addRow(QStringLiteral("J"), torsionConstantEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "密度"), densityEdit_);
    parameterLayout->addWidget(materialGroup);

    auto* supportGroup = new QGroupBox(QCoreApplication::translate("CGCS", "支座"), parameterPanel);
    auto* supportForm = new QFormLayout(supportGroup);
    includeSupportsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成支座约束"), supportGroup);
    supportModeCombo_ = new QComboBox(supportGroup);
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "下弦节点"), QStringLiteral("bottom_chord"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "内弦节点"), QStringLiteral("inner_chord"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "不生成"), QStringLiteral("none"));
    supportForm->addRow(QString(), includeSupportsCheck_);
    supportForm->addRow(QCoreApplication::translate("CGCS", "支座位置"), supportModeCombo_);
    parameterLayout->addWidget(supportGroup);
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
    connect(previewTimer_, &QTimer::timeout, this, &RingTrussTemplateDialog::refreshPreview);
}

void RingTrussTemplateDialog::connectPreviewInputs() {
    connect(nameEdit_, &QLineEdit::textChanged, this, &RingTrussTemplateDialog::schedulePreviewRefresh);
    connect(sectionShapeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &RingTrussTemplateDialog::schedulePreviewRefresh);
    for (gt::ui::UnitValueWidget* edit : {semiAxisXEdit_, semiAxisYEdit_, widthEdit_, heightEdit_,
                                          centerHeightEdit_, saddleHeightEdit_,
                                          elasticModulusEdit_, areaEdit_, inertiaYEdit_, inertiaZEdit_,
                                          torsionConstantEdit_, densityEdit_}) {
        connect(edit, &gt::ui::UnitValueWidget::valueChanged, this, &RingTrussTemplateDialog::schedulePreviewRefresh);
    }
    connect(segmentCountSpin_, qOverload<int>(&QSpinBox::valueChanged), this, &RingTrussTemplateDialog::schedulePreviewRefresh);
    for (QCheckBox* check : {includeFramesCheck_, includeDiagonalsCheck_}) {
        connect(check, &QCheckBox::toggled, this, &RingTrussTemplateDialog::schedulePreviewRefresh);
    }
    connect(includeSupportsCheck_, &QCheckBox::toggled, this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    connect(supportModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &RingTrussTemplateDialog::schedulePreviewRefresh);
    connect(sectionButton_, &QPushButton::clicked, this, &RingTrussTemplateDialog::chooseSection);
}

void RingTrussTemplateDialog::setOptions(const gt::templates::RingTrussTemplateOptions& inputOptions) {
    const QSignalBlocker nameBlocker(nameEdit_);
    const QSignalBlocker shapeBlocker(sectionShapeCombo_);
    const QSignalBlocker segmentsBlocker(segmentCountSpin_);
    const QSignalBlocker framesBlocker(includeFramesCheck_);
    const QSignalBlocker diagonalsBlocker(includeDiagonalsCheck_);
    const QSignalBlocker supportsBlocker(includeSupportsCheck_);
    const QSignalBlocker supportModeBlocker(supportModeCombo_);

    gt::templates::RingTrussTemplateOptions value = inputOptions;
    if (value.name.trimmed().isEmpty()) {
        value.name = QStringLiteral("Ring Truss");
    }
    nameEdit_->setText(value.name);
    setComboData(sectionShapeCombo_, value.sectionShape);
    setupEdit(semiAxisXEdit_, value.semiAxisX, QStringLiteral("m"));
    setupEdit(semiAxisYEdit_, value.semiAxisY, QStringLiteral("m"));
    segmentCountSpin_->setValue(std::clamp(value.segmentCount, 8, 360));
    setupEdit(widthEdit_, value.width, QStringLiteral("m"));
    setupEdit(heightEdit_, value.height, QStringLiteral("m"));
    setupSignedEdit(centerHeightEdit_, value.centerHeight, QStringLiteral("m"));
    setupSignedEdit(saddleHeightEdit_, value.saddleHeight, QStringLiteral("m"));
    includeFramesCheck_->setChecked(value.includeFrames);
    includeDiagonalsCheck_->setChecked(value.includeDiagonals);
    setupEdit(elasticModulusEdit_, value.elasticModulus, QStringLiteral("GPa"));
    setupEdit(areaEdit_, value.area, QStringLiteral("mm2"));
    setupEdit(inertiaYEdit_, value.inertiaY, QStringLiteral("mm4"));
    setupEdit(inertiaZEdit_, value.inertiaZ, QStringLiteral("mm4"));
    setupEdit(torsionConstantEdit_, value.torsionConstant, QStringLiteral("mm4"));
    setupEdit(densityEdit_, value.density, QStringLiteral("kg/m3"));
    sectionLibraryKind_ = value.sectionLibraryKind.trimmed().toLower();
    sectionName_ = value.sectionName.trimmed();
    sectionParameters_ = value.sectionParameters;
    includeSupportsCheck_->setChecked(value.includeSupports);
    setComboData(supportModeCombo_, value.supportMode);
    updateSectionLabel();
    updateControlState();
}

gt::templates::RingTrussTemplateOptions RingTrussTemplateDialog::options() const {
    gt::templates::RingTrussTemplateOptions value;
    value.name = nameEdit_ != nullptr && !nameEdit_->text().trimmed().isEmpty()
                     ? nameEdit_->text().trimmed()
                     : QStringLiteral("Ring Truss");
    value.sectionShape = sectionShapeCombo_ != nullptr ? sectionShapeCombo_->currentData().toString() : QStringLiteral("triangle");
    value.semiAxisX = semiAxisXEdit_ != nullptr ? semiAxisXEdit_->siValue() : value.semiAxisX;
    value.semiAxisY = semiAxisYEdit_ != nullptr ? semiAxisYEdit_->siValue() : value.semiAxisY;
    value.segmentCount = segmentCountSpin_ != nullptr ? segmentCountSpin_->value() : value.segmentCount;
    value.width = widthEdit_ != nullptr ? widthEdit_->siValue() : value.width;
    value.height = heightEdit_ != nullptr ? heightEdit_->siValue() : value.height;
    value.centerHeight = centerHeightEdit_ != nullptr ? centerHeightEdit_->siValue() : value.centerHeight;
    value.saddleHeight = saddleHeightEdit_ != nullptr ? saddleHeightEdit_->siValue() : value.saddleHeight;
    value.includeFrames = includeFramesCheck_ != nullptr ? includeFramesCheck_->isChecked() : value.includeFrames;
    value.includeDiagonals = includeDiagonalsCheck_ != nullptr ? includeDiagonalsCheck_->isChecked() : value.includeDiagonals;
    value.elasticModulus = elasticModulusEdit_ != nullptr ? elasticModulusEdit_->siValue() : value.elasticModulus;
    value.area = areaEdit_ != nullptr ? areaEdit_->siValue() : value.area;
    value.inertiaY = inertiaYEdit_ != nullptr ? inertiaYEdit_->siValue() : value.inertiaY;
    value.inertiaZ = inertiaZEdit_ != nullptr ? inertiaZEdit_->siValue() : value.inertiaZ;
    value.torsionConstant = torsionConstantEdit_ != nullptr ? torsionConstantEdit_->siValue() : value.torsionConstant;
    value.density = densityEdit_ != nullptr ? densityEdit_->siValue() : value.density;
    value.sectionLibraryKind = sectionLibraryKind_;
    value.sectionName = sectionName_;
    value.sectionParameters = sectionParameters_;
    value.includeSupports = includeSupportsCheck_ != nullptr ? includeSupportsCheck_->isChecked() : value.includeSupports;
    value.supportMode = supportModeCombo_ != nullptr ? supportModeCombo_->currentData().toString() : QStringLiteral("bottom_chord");
    return value;
}

void RingTrussTemplateDialog::updateControlState() {
    if (supportModeCombo_ != nullptr) {
        supportModeCombo_->setEnabled(includeSupportsCheck_ != nullptr && includeSupportsCheck_->isChecked());
    }
}

void RingTrussTemplateDialog::schedulePreviewRefresh() {
    if (previewTimer_ != nullptr) {
        previewTimer_->start();
    }
}

void RingTrussTemplateDialog::chooseSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = sectionLibraryKind_;
    initial.sectionName = sectionName_;
    initial.sectionParameters = sectionParameters_;
    initial.elasticModulus = elasticModulusEdit_ != nullptr ? elasticModulusEdit_->siValue() : initial.elasticModulus;
    initial.area = areaEdit_ != nullptr ? areaEdit_->siValue() : initial.area;
    initial.inertiaY = inertiaYEdit_ != nullptr ? inertiaYEdit_->siValue() : initial.inertiaY;
    initial.inertiaZ = inertiaZEdit_ != nullptr ? inertiaZEdit_->siValue() : initial.inertiaZ;
    initial.torsionConstant = torsionConstantEdit_ != nullptr ? torsionConstantEdit_->siValue() : initial.torsionConstant;
    initial.density = densityEdit_ != nullptr ? densityEdit_->siValue() : initial.density;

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
    if (torsionConstantEdit_ != nullptr) {
        torsionConstantEdit_->setSiValue(selected.torsionConstant, QStringLiteral("mm4"));
    }
    if (densityEdit_ != nullptr) {
        densityEdit_->setSiValue(selected.density, QStringLiteral("kg/m3"));
    }
    updateSectionLabel();
    schedulePreviewRefresh();
}

void RingTrussTemplateDialog::updateSectionLabel() {
    if (sectionLabel_ == nullptr) {
        return;
    }
    const QString kindLabel = gt::sections::sectionShapeLabel(sectionLibraryKind_);
    if (kindLabel.isEmpty() && sectionName_.trimmed().isEmpty()) {
        sectionLabel_->setText(QCoreApplication::translate("CGCS", "未选择截面"));
        return;
    }
    sectionLabel_->setText(sectionName_.trimmed().isEmpty()
                               ? kindLabel
                               : QStringLiteral("%1 · %2").arg(kindLabel.isEmpty() ? QCoreApplication::translate("CGCS", "截面") : kindLabel,
                                                               sectionName_.trimmed()));
}

int RingTrussTemplateDialog::estimatedNodeCount() const {
    const int segments = segmentCountSpin_ != nullptr ? segmentCountSpin_->value() : 48;
    const QString shape = sectionShapeCombo_ != nullptr ? sectionShapeCombo_->currentData().toString() : QStringLiteral("triangle");
    return segments * (shape == QStringLiteral("rhombus") ? 4 : 3);
}

void RingTrussTemplateDialog::refreshPreview() {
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
    gt::templates::RingTrussTemplateResult result;
    try {
        result = gt::templates::createRingTruss(*model, options());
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
    previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "节点 %1 | 主梁 %2 | 横隔框 %3 | 腹杆 %4 | 支座 %5")
                                   .arg(data.value(QStringLiteral("nodeCount")).toInt())
                                   .arg(data.value(QStringLiteral("chordBeamCount")).toInt())
                                   .arg(data.value(QStringLiteral("frameBeamCount")).toInt())
                                   .arg(data.value(QStringLiteral("webMemberCount")).toInt())
                                   .arg(data.value(QStringLiteral("supportCount")).toInt()));
}
