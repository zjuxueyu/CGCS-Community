#include <QCoreApplication>
#include "dialogs/InflatableCapsuleTemplateDialog.h"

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

constexpr int kPreviewNodeLimit = 16000;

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

void setupPressureSpin(QDoubleSpinBox* spin, double value, double minimum = 0.0) {
    if (spin == nullptr) {
        return;
    }
    spin->setRange(minimum, 1.0e8);
    spin->setDecimals(3);
    spin->setSingleStep(100.0);
    spin->setSuffix(QStringLiteral(" Pa"));
    spin->setValue(value);
}

} // namespace

InflatableCapsuleTemplateDialog::InflatableCapsuleTemplateDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "充气膜模板"));
    setModal(true);
    resize(gt::ui::dp(1180), gt::ui::dp(760));
    setMinimumSize(gt::ui::dps(940, 580));
    buildUi();
    setOptions(gt::templates::InflatableCapsuleTemplateOptions());
    connectPreviewInputs();
    // Show the dialog first; building the default ~10k-triangle preview in the
    // constructor delayed its appearance.
    previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "正在生成预览…"));
    schedulePreviewRefresh();
}

void InflatableCapsuleTemplateDialog::buildUi() {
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

    auto* geometryGroup = new QGroupBox(QCoreApplication::translate("CGCS", "几何"), parameterPanel);
    auto* geometryForm = new QFormLayout(geometryGroup);
    geometryForm->setHorizontalSpacing(gt::ui::dp(12));
    geometryForm->setVerticalSpacing(gt::ui::dp(8));
    nameEdit_ = new QLineEdit(geometryGroup);
    halfCapsuleCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "半胶囊"), geometryGroup);
    lengthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, geometryGroup);
    radiusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, geometryGroup);
    cylinderLengthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, geometryGroup);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "名称"), nameEdit_);
    geometryForm->addRow(QString(), halfCapsuleCheck_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "总长度"), lengthEdit_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "半径"), radiusEdit_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "圆柱段长度"), cylinderLengthEdit_);
    parameterLayout->addWidget(geometryGroup);

    auto* meshGroup = new QGroupBox(QCoreApplication::translate("CGCS", "网格"), parameterPanel);
    auto* meshForm = new QFormLayout(meshGroup);
    meshModeCombo_ = new QComboBox(meshGroup);
    meshModeCombo_->addItem(QCoreApplication::translate("CGCS", "按目标规模"), QStringLiteral("target"));
    meshModeCombo_->addItem(QCoreApplication::translate("CGCS", "指定划分"), QStringLiteral("explicit"));
    meshDensityCombo_ = new QComboBox(meshGroup);
    meshDensityCombo_->addItem(QCoreApplication::translate("CGCS", "粗"), QStringLiteral("coarse"));
    meshDensityCombo_->addItem(QCoreApplication::translate("CGCS", "中等"), QStringLiteral("medium"));
    meshDensityCombo_->addItem(QCoreApplication::translate("CGCS", "细"), QStringLiteral("fine"));
    meshDensityCombo_->addItem(QCoreApplication::translate("CGCS", "很细"), QStringLiteral("very_fine"));
    targetMeshLengthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, meshGroup);
    targetMembraneElementCountSpin_ = new QSpinBox(meshGroup);
    targetMembraneElementCountSpin_->setRange(500, 100000);
    targetMembraneElementCountSpin_->setSingleStep(500);
    axialDivisionsSpin_ = new QSpinBox(meshGroup);
    capDivisionsSpin_ = new QSpinBox(meshGroup);
    circumferentialDivisionsSpin_ = new QSpinBox(meshGroup);
    cutAwareCapMeshCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "端帽裁剪友好网格"), meshGroup);
    capSectorCountSpin_ = new QSpinBox(meshGroup);
    axialDivisionsSpin_->setRange(1, 240);
    capDivisionsSpin_->setRange(2, 80);
    circumferentialDivisionsSpin_->setRange(6, 360);
    capSectorCountSpin_->setRange(2, 72);
    capSectorCountSpin_->setSingleStep(1);
    cutAwareCapMeshCheck_->setToolTip(QCoreApplication::translate("CGCS", "半胶囊端帽从中心主扇区逐步向柱面加密，并保留主放射方向的连续网格线，便于测地线裁剪沿已有网格边走。"));
    capSectorCountSpin_->setToolTip(QCoreApplication::translate("CGCS", "半圆端帽的主放射扇区数；12 表示每 15° 一条主网格线。"));
    meshForm->addRow(QCoreApplication::translate("CGCS", "控制方式"), meshModeCombo_);
    meshForm->addRow(QCoreApplication::translate("CGCS", "密度"), meshDensityCombo_);
    meshForm->addRow(QCoreApplication::translate("CGCS", "目标边长"), targetMeshLengthEdit_);
    meshForm->addRow(QCoreApplication::translate("CGCS", "目标膜单元数"), targetMembraneElementCountSpin_);
    meshForm->addRow(QCoreApplication::translate("CGCS", "轴向划分"), axialDivisionsSpin_);
    meshForm->addRow(QCoreApplication::translate("CGCS", "端帽划分"), capDivisionsSpin_);
    meshForm->addRow(QCoreApplication::translate("CGCS", "环向划分"), circumferentialDivisionsSpin_);
    meshForm->addRow(QString(), cutAwareCapMeshCheck_);
    meshForm->addRow(QCoreApplication::translate("CGCS", "端帽主扇区"), capSectorCountSpin_);
    parameterLayout->addWidget(meshGroup);

    auto* membraneGroup = new QGroupBox(QCoreApplication::translate("CGCS", "膜材"), parameterPanel);
    auto* membraneForm = new QFormLayout(membraneGroup);
    membraneElasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, membraneGroup);
    membraneThicknessEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, membraneGroup);
    membranePoissonRatioSpin_ = new QDoubleSpinBox(membraneGroup);
    membranePoissonRatioSpin_->setRange(0.0, 0.49);
    membranePoissonRatioSpin_->setDecimals(4);
    membranePoissonRatioSpin_->setSingleStep(0.01);
    membraneDensityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, membraneGroup);
    membraneForm->addRow(QStringLiteral("E"), membraneElasticModulusEdit_);
    membraneForm->addRow(QCoreApplication::translate("CGCS", "厚度"), membraneThicknessEdit_);
    membraneForm->addRow(QCoreApplication::translate("CGCS", "泊松比"), membranePoissonRatioSpin_);
    membraneForm->addRow(QCoreApplication::translate("CGCS", "密度"), membraneDensityEdit_);
    parameterLayout->addWidget(membraneGroup);

    auto* pressureGroup = new QGroupBox(QCoreApplication::translate("CGCS", "充气荷载"), parameterPanel);
    auto* pressureForm = new QFormLayout(pressureGroup);
    createInflationLoadCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "创建充气荷载"), pressureGroup);
    pressureModeCombo_ = new QComboBox(pressureGroup);
    pressureModeCombo_->addItem(QCoreApplication::translate("CGCS", "定压"), QStringLiteral("constant_pressure"));
    pressureModeCombo_->addItem(QCoreApplication::translate("CGCS", "定量气体"), QStringLiteral("sealed_gas"));
    initialGaugePressureSpin_ = new QDoubleSpinBox(pressureGroup);
    externalPressureSpin_ = new QDoubleSpinBox(pressureGroup);
    gasTemperatureSpin_ = new QDoubleSpinBox(pressureGroup);
    gasTemperatureSpin_->setRange(1.0, 10000.0);
    gasTemperatureSpin_->setDecimals(2);
    gasTemperatureSpin_->setSingleStep(1.0);
    gasTemperatureSpin_->setSuffix(QStringLiteral(" K"));
    reversePressureDirectionCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "反向压力"), pressureGroup);
    pressureForm->addRow(QString(), createInflationLoadCheck_);
    pressureForm->addRow(QCoreApplication::translate("CGCS", "压力模式"), pressureModeCombo_);
    pressureForm->addRow(QCoreApplication::translate("CGCS", "初始表压"), initialGaugePressureSpin_);
    pressureForm->addRow(QCoreApplication::translate("CGCS", "外部压力"), externalPressureSpin_);
    pressureForm->addRow(QCoreApplication::translate("CGCS", "气体温度"), gasTemperatureSpin_);
    pressureForm->addRow(QString(), reversePressureDirectionCheck_);
    parameterLayout->addWidget(pressureGroup);

    auto* supportGroup = new QGroupBox(QCoreApplication::translate("CGCS", "支座"), parameterPanel);
    auto* supportForm = new QFormLayout(supportGroup);
    includeSupportsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成支座约束"), supportGroup);
    supportModeCombo_ = new QComboBox(supportGroup);
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "边界"), QStringLiteral("boundary"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "端环"), QStringLiteral("end_rings"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "最小约束"), QStringLiteral("minimal"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "不生成"), QStringLiteral("none"));
    supportForm->addRow(QString(), includeSupportsCheck_);
    supportForm->addRow(QCoreApplication::translate("CGCS", "支座位置"), supportModeCombo_);
    parameterLayout->addWidget(supportGroup);

    auto* cableGroup = new QGroupBox(QCoreApplication::translate("CGCS", "附加索"), parameterPanel);
    auto* cableForm = new QFormLayout(cableGroup);
    includeHoopCablesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "环向索"), cableGroup);
    includeLongitudinalCablesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "纵向索"), cableGroup);
    includeHelicalCablesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "螺旋索"), cableGroup);
    continuousCablesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "连续索"), cableGroup);
    geodesicCablesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "测地线布置"), cableGroup);
    alignMeshToCablesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "网格对齐索线"), cableGroup);
    hoopCableEverySpin_ = new QSpinBox(cableGroup);
    longitudinalCableCountSpin_ = new QSpinBox(cableGroup);
    helicalCableCountSpin_ = new QSpinBox(cableGroup);
    helicalPitchRingsSpin_ = new QSpinBox(cableGroup);
    hoopCableEverySpin_->setRange(1, 80);
    longitudinalCableCountSpin_->setRange(0, 360);
    helicalCableCountSpin_->setRange(0, 360);
    helicalPitchRingsSpin_->setRange(1, 120);
    cableForceEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, cableGroup);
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
    cableForm->addRow(QCoreApplication::translate("CGCS", "索截面"), cableSectionRow);
    cableForm->addRow(QString(), includeHoopCablesCheck_);
    cableForm->addRow(QString(), includeLongitudinalCablesCheck_);
    cableForm->addRow(QString(), includeHelicalCablesCheck_);
    cableForm->addRow(QString(), continuousCablesCheck_);
    cableForm->addRow(QString(), geodesicCablesCheck_);
    cableForm->addRow(QString(), alignMeshToCablesCheck_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "环向间隔"), hoopCableEverySpin_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "纵向索数"), longitudinalCableCountSpin_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "螺旋索数"), helicalCableCountSpin_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "螺旋节距环数"), helicalPitchRingsSpin_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "索初始力"), cableForceEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "索 E"), cableElasticModulusEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "索 A"), cableAreaEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "索密度"), cableDensityEdit_);
    parameterLayout->addWidget(cableGroup);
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
    previewViewport_->setMinimumSize(gt::ui::dps(460, 380));
    previewViewport_->setInteractionMode(SceneViewportWidget::InteractionMode::Rotate);
    SceneViewportWidget::DisplayOptions displayOptions = previewViewport_->displayOptions();
    displayOptions.showGround = false;
    displayOptions.showGroundReactions = false;
    displayOptions.showLoads = false;
    displayOptions.showNodes = false;
    displayOptions.showBrandOverlay = false;
    previewViewport_->setDisplayOptions(displayOptions);
    SceneViewportWidget::DisplayStyle displayStyle = previewViewport_->displayStyle();
    displayStyle.cableWidth = 1.6;
    previewViewport_->setDisplayStyle(displayStyle);
    previewLayout->addWidget(previewViewport_, 1);
    previewInfoLabel_ = new QLabel(previewPanel);
    previewInfoLabel_->setWordWrap(true);
    previewInfoLabel_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Minimum);
    previewLayout->addWidget(previewInfoLabel_, 0);
    splitter->addWidget(previewPanel);
    splitter->setSizes({gt::ui::dp(420), gt::ui::dp(730)});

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
    previewTimer_->setInterval(140);
    connect(previewTimer_, &QTimer::timeout, this, &InflatableCapsuleTemplateDialog::refreshPreview);
}

void InflatableCapsuleTemplateDialog::connectPreviewInputs() {
    connect(nameEdit_, &QLineEdit::textChanged, this, &InflatableCapsuleTemplateDialog::schedulePreviewRefresh);
    connect(halfCapsuleCheck_, &QCheckBox::toggled, this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    for (gt::ui::UnitValueWidget* edit : {lengthEdit_, radiusEdit_, cylinderLengthEdit_, targetMeshLengthEdit_,
                                          membraneElasticModulusEdit_, membraneThicknessEdit_, membraneDensityEdit_,
                                          cableForceEdit_, cableElasticModulusEdit_, cableAreaEdit_, cableDensityEdit_}) {
        connect(edit, &gt::ui::UnitValueWidget::valueChanged, this, &InflatableCapsuleTemplateDialog::schedulePreviewRefresh);
    }
    connect(meshModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    connect(meshDensityCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &InflatableCapsuleTemplateDialog::schedulePreviewRefresh);
    for (QSpinBox* spin : {targetMembraneElementCountSpin_, axialDivisionsSpin_, capDivisionsSpin_,
                           circumferentialDivisionsSpin_, capSectorCountSpin_, hoopCableEverySpin_, longitudinalCableCountSpin_,
                           helicalCableCountSpin_, helicalPitchRingsSpin_}) {
        connect(spin, qOverload<int>(&QSpinBox::valueChanged), this, &InflatableCapsuleTemplateDialog::schedulePreviewRefresh);
    }
    for (QDoubleSpinBox* spin : {membranePoissonRatioSpin_, initialGaugePressureSpin_, externalPressureSpin_, gasTemperatureSpin_}) {
        connect(spin, qOverload<double>(&QDoubleSpinBox::valueChanged), this, &InflatableCapsuleTemplateDialog::schedulePreviewRefresh);
    }
    connect(pressureModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &InflatableCapsuleTemplateDialog::schedulePreviewRefresh);
    for (QCheckBox* check : {cutAwareCapMeshCheck_, createInflationLoadCheck_, reversePressureDirectionCheck_, includeSupportsCheck_,
                            includeHoopCablesCheck_, includeLongitudinalCablesCheck_, includeHelicalCablesCheck_,
                            continuousCablesCheck_, geodesicCablesCheck_, alignMeshToCablesCheck_}) {
        connect(check, &QCheckBox::toggled, this, [this] {
            updateControlState();
            schedulePreviewRefresh();
        });
    }
    connect(supportModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &InflatableCapsuleTemplateDialog::schedulePreviewRefresh);
    connect(cableSectionButton_, &QPushButton::clicked, this, &InflatableCapsuleTemplateDialog::chooseCableSection);
}

void InflatableCapsuleTemplateDialog::setOptions(const gt::templates::InflatableCapsuleTemplateOptions& inputOptions) {
    const QSignalBlocker nameBlocker(nameEdit_);
    const QSignalBlocker halfBlocker(halfCapsuleCheck_);
    const QSignalBlocker meshModeBlocker(meshModeCombo_);
    const QSignalBlocker meshBlocker(meshDensityCombo_);
    const QSignalBlocker targetBlocker(targetMembraneElementCountSpin_);
    const QSignalBlocker axialBlocker(axialDivisionsSpin_);
    const QSignalBlocker capBlocker(capDivisionsSpin_);
    const QSignalBlocker circumBlocker(circumferentialDivisionsSpin_);
    const QSignalBlocker cutAwareCapBlocker(cutAwareCapMeshCheck_);
    const QSignalBlocker capSectorBlocker(capSectorCountSpin_);
    const QSignalBlocker poissonBlocker(membranePoissonRatioSpin_);
    const QSignalBlocker loadBlocker(createInflationLoadCheck_);
    const QSignalBlocker pressureModeBlocker(pressureModeCombo_);
    const QSignalBlocker gaugeBlocker(initialGaugePressureSpin_);
    const QSignalBlocker externalBlocker(externalPressureSpin_);
    const QSignalBlocker tempBlocker(gasTemperatureSpin_);
    const QSignalBlocker reverseBlocker(reversePressureDirectionCheck_);
    const QSignalBlocker supportsBlocker(includeSupportsCheck_);
    const QSignalBlocker supportModeBlocker(supportModeCombo_);

    gt::templates::InflatableCapsuleTemplateOptions value = inputOptions;
    if (value.name.trimmed().isEmpty()) {
        value.name = QStringLiteral("Inflatable Capsule");
    }
    nameEdit_->setText(value.name);
    halfCapsuleCheck_->setChecked(value.halfCapsule);
    setupEdit(lengthEdit_, value.length, QStringLiteral("m"));
    setupEdit(radiusEdit_, value.radius, QStringLiteral("m"));
    setupEdit(cylinderLengthEdit_, value.cylinderLength, QStringLiteral("m"));
    setComboData(meshModeCombo_,
                 value.explicitAxialDivisions || value.explicitCapDivisions || value.explicitCircumferentialDivisions
                     ? QStringLiteral("explicit")
                     : QStringLiteral("target"));
    setComboData(meshDensityCombo_, value.meshDensity);
    setupEdit(targetMeshLengthEdit_, value.targetMeshLength, QStringLiteral("m"));
    targetMembraneElementCountSpin_->setValue(std::clamp(value.targetMembraneElementCount, 500, 100000));
    axialDivisionsSpin_->setValue(std::clamp(value.axialDivisions, 1, 240));
    capDivisionsSpin_->setValue(std::clamp(value.capDivisions, 2, 80));
    circumferentialDivisionsSpin_->setValue(std::clamp(value.circumferentialDivisions, 6, 360));
    cutAwareCapMeshCheck_->setChecked(value.cutAwareCapMesh);
    capSectorCountSpin_->setValue(std::clamp(value.capSectorCount, 2, 72));
    setupEdit(membraneElasticModulusEdit_, value.membraneE, QStringLiteral("MPa"));
    setupEdit(membraneThicknessEdit_, value.membraneThickness, QStringLiteral("mm"));
    membranePoissonRatioSpin_->setValue(value.membranePoissonRatio);
    setupEdit(membraneDensityEdit_, value.membraneDensity, QStringLiteral("kg/m3"));
    createInflationLoadCheck_->setChecked(value.createInflationLoad);
    setComboData(pressureModeCombo_, value.pressureMode);
    setupPressureSpin(initialGaugePressureSpin_, value.initialGaugePressure, -1.0e6);
    setupPressureSpin(externalPressureSpin_, value.externalPressure, 0.0);
    gasTemperatureSpin_->setValue(value.gasTemperature);
    reversePressureDirectionCheck_->setChecked(value.reversePressureDirection);
    includeSupportsCheck_->setChecked(value.includeSupports);
    setComboData(supportModeCombo_, value.supportMode);
    includeHoopCablesCheck_->setChecked(value.includeHoopCables);
    includeLongitudinalCablesCheck_->setChecked(value.includeLongitudinalCables);
    includeHelicalCablesCheck_->setChecked(value.includeHelicalCables);
    continuousCablesCheck_->setChecked(value.continuousCables);
    geodesicCablesCheck_->setChecked(value.geodesicCables);
    alignMeshToCablesCheck_->setChecked(value.alignMeshToCables);
    hoopCableEverySpin_->setValue(std::clamp(value.hoopCableEvery, 1, 80));
    longitudinalCableCountSpin_->setValue(std::clamp(value.longitudinalCableCount, 0, 360));
    helicalCableCountSpin_->setValue(std::clamp(value.helicalCableCount, 0, 360));
    helicalPitchRingsSpin_->setValue(std::clamp(value.helicalPitchRings, 1, 120));
    setupEdit(cableForceEdit_, value.cableForce, QStringLiteral("kN"));
    setupEdit(cableElasticModulusEdit_, value.cableE, QStringLiteral("GPa"));
    setupEdit(cableAreaEdit_, value.cableA, QStringLiteral("mm2"));
    setupEdit(cableDensityEdit_, value.cableDensity, QStringLiteral("kg/m3"));
    cableSectionLibraryKind_ = value.cableSectionLibraryKind.trimmed().toLower();
    cableSectionName_ = value.cableSectionName.trimmed();
    cableSectionParameters_ = value.cableSectionParameters;
    updateSectionLabel();
    updateControlState();
}

gt::templates::InflatableCapsuleTemplateOptions InflatableCapsuleTemplateDialog::options() const {
    gt::templates::InflatableCapsuleTemplateOptions value;
    value.name = nameEdit_ != nullptr && !nameEdit_->text().trimmed().isEmpty()
                     ? nameEdit_->text().trimmed()
                     : QStringLiteral("Inflatable Capsule");
    value.halfCapsule = halfCapsuleCheck_ != nullptr ? halfCapsuleCheck_->isChecked() : value.halfCapsule;
    value.length = lengthEdit_ != nullptr ? lengthEdit_->siValue() : value.length;
    value.radius = radiusEdit_ != nullptr ? radiusEdit_->siValue() : value.radius;
    value.cylinderLength = cylinderLengthEdit_ != nullptr ? cylinderLengthEdit_->siValue() : value.cylinderLength;
    value.meshDensity = meshDensityCombo_ != nullptr ? meshDensityCombo_->currentData().toString() : value.meshDensity;
    value.targetMeshLength = targetMeshLengthEdit_ != nullptr ? targetMeshLengthEdit_->siValue() : value.targetMeshLength;
    value.targetMembraneElementCount = targetMembraneElementCountSpin_ != nullptr ? targetMembraneElementCountSpin_->value() : value.targetMembraneElementCount;
    value.axialDivisions = axialDivisionsSpin_ != nullptr ? axialDivisionsSpin_->value() : value.axialDivisions;
    value.capDivisions = capDivisionsSpin_ != nullptr ? capDivisionsSpin_->value() : value.capDivisions;
    value.circumferentialDivisions = circumferentialDivisionsSpin_ != nullptr ? circumferentialDivisionsSpin_->value() : value.circumferentialDivisions;
    value.cutAwareCapMesh = cutAwareCapMeshCheck_ != nullptr ? cutAwareCapMeshCheck_->isChecked() : value.cutAwareCapMesh;
    value.capSectorCount = capSectorCountSpin_ != nullptr ? capSectorCountSpin_->value() : value.capSectorCount;
    const bool explicitMesh = meshModeCombo_ != nullptr
                              && meshModeCombo_->currentData().toString() == QStringLiteral("explicit");
    value.explicitAxialDivisions = explicitMesh;
    value.explicitCapDivisions = explicitMesh;
    value.explicitCircumferentialDivisions = explicitMesh;
    value.membraneE = membraneElasticModulusEdit_ != nullptr ? membraneElasticModulusEdit_->siValue() : value.membraneE;
    value.membraneThickness = membraneThicknessEdit_ != nullptr ? membraneThicknessEdit_->siValue() : value.membraneThickness;
    value.membranePoissonRatio = membranePoissonRatioSpin_ != nullptr ? membranePoissonRatioSpin_->value() : value.membranePoissonRatio;
    value.membraneDensity = membraneDensityEdit_ != nullptr ? membraneDensityEdit_->siValue() : value.membraneDensity;
    value.createInflationLoad = createInflationLoadCheck_ != nullptr ? createInflationLoadCheck_->isChecked() : value.createInflationLoad;
    value.pressureMode = pressureModeCombo_ != nullptr ? pressureModeCombo_->currentData().toString() : value.pressureMode;
    value.initialGaugePressure = initialGaugePressureSpin_ != nullptr ? initialGaugePressureSpin_->value() : value.initialGaugePressure;
    value.externalPressure = externalPressureSpin_ != nullptr ? externalPressureSpin_->value() : value.externalPressure;
    value.gasTemperature = gasTemperatureSpin_ != nullptr ? gasTemperatureSpin_->value() : value.gasTemperature;
    value.reversePressureDirection = reversePressureDirectionCheck_ != nullptr ? reversePressureDirectionCheck_->isChecked() : value.reversePressureDirection;
    value.includeSupports = includeSupportsCheck_ != nullptr ? includeSupportsCheck_->isChecked() : value.includeSupports;
    value.supportMode = supportModeCombo_ != nullptr ? supportModeCombo_->currentData().toString() : value.supportMode;
    value.includeHoopCables = includeHoopCablesCheck_ != nullptr ? includeHoopCablesCheck_->isChecked() : value.includeHoopCables;
    value.includeLongitudinalCables = includeLongitudinalCablesCheck_ != nullptr ? includeLongitudinalCablesCheck_->isChecked() : value.includeLongitudinalCables;
    value.includeHelicalCables = includeHelicalCablesCheck_ != nullptr ? includeHelicalCablesCheck_->isChecked() : value.includeHelicalCables;
    value.continuousCables = continuousCablesCheck_ != nullptr ? continuousCablesCheck_->isChecked() : value.continuousCables;
    value.geodesicCables = geodesicCablesCheck_ != nullptr ? geodesicCablesCheck_->isChecked() : value.geodesicCables;
    value.alignMeshToCables = alignMeshToCablesCheck_ != nullptr ? alignMeshToCablesCheck_->isChecked() : value.alignMeshToCables;
    value.hoopCableEvery = hoopCableEverySpin_ != nullptr ? hoopCableEverySpin_->value() : value.hoopCableEvery;
    value.longitudinalCableCount = longitudinalCableCountSpin_ != nullptr ? longitudinalCableCountSpin_->value() : value.longitudinalCableCount;
    value.helicalCableCount = helicalCableCountSpin_ != nullptr ? helicalCableCountSpin_->value() : value.helicalCableCount;
    value.helicalPitchRings = helicalPitchRingsSpin_ != nullptr ? helicalPitchRingsSpin_->value() : value.helicalPitchRings;
    value.cableForce = cableForceEdit_ != nullptr ? cableForceEdit_->siValue() : value.cableForce;
    value.cableE = cableElasticModulusEdit_ != nullptr ? cableElasticModulusEdit_->siValue() : value.cableE;
    value.cableA = cableAreaEdit_ != nullptr ? cableAreaEdit_->siValue() : value.cableA;
    value.cableDensity = cableDensityEdit_ != nullptr ? cableDensityEdit_->siValue() : value.cableDensity;
    value.cableSectionLibraryKind = cableSectionLibraryKind_;
    value.cableSectionName = cableSectionName_;
    value.cableSectionParameters = cableSectionParameters_;
    value.hoopCableForce = 0.0;
    value.longitudinalCableForce = 0.0;
    value.helicalCableForce = 0.0;
    return value;
}

void InflatableCapsuleTemplateDialog::updateControlState() {
    const bool explicitMesh = meshModeCombo_ != nullptr
                              && meshModeCombo_->currentData().toString() == QStringLiteral("explicit");
    if (meshDensityCombo_ != nullptr) {
        meshDensityCombo_->setEnabled(!explicitMesh);
    }
    if (targetMeshLengthEdit_ != nullptr) {
        targetMeshLengthEdit_->setEnabled(!explicitMesh);
    }
    if (targetMembraneElementCountSpin_ != nullptr) {
        targetMembraneElementCountSpin_->setEnabled(!explicitMesh);
    }
    for (QSpinBox* spin : {axialDivisionsSpin_, capDivisionsSpin_, circumferentialDivisionsSpin_}) {
        if (spin != nullptr) {
            spin->setEnabled(explicitMesh);
        }
    }
    const bool halfCapsule = halfCapsuleCheck_ != nullptr && halfCapsuleCheck_->isChecked();
    const bool cutAwareCapMesh = cutAwareCapMeshCheck_ != nullptr && cutAwareCapMeshCheck_->isChecked();
    if (cutAwareCapMeshCheck_ != nullptr) {
        cutAwareCapMeshCheck_->setEnabled(halfCapsule);
    }
    if (capSectorCountSpin_ != nullptr) {
        capSectorCountSpin_->setEnabled(halfCapsule && cutAwareCapMesh);
    }

    const bool createLoad = createInflationLoadCheck_ != nullptr && createInflationLoadCheck_->isChecked();
    if (pressureModeCombo_ != nullptr) {
        pressureModeCombo_->setEnabled(createLoad);
    }
    for (QDoubleSpinBox* spin : {initialGaugePressureSpin_, externalPressureSpin_, gasTemperatureSpin_}) {
        if (spin != nullptr) {
            spin->setEnabled(createLoad);
        }
    }
    if (reversePressureDirectionCheck_ != nullptr) {
        reversePressureDirectionCheck_->setEnabled(createLoad);
    }
    if (supportModeCombo_ != nullptr) {
        supportModeCombo_->setEnabled(includeSupportsCheck_ != nullptr && includeSupportsCheck_->isChecked());
    }
    if (hoopCableEverySpin_ != nullptr) {
        hoopCableEverySpin_->setEnabled(includeHoopCablesCheck_ != nullptr && includeHoopCablesCheck_->isChecked());
    }
    if (longitudinalCableCountSpin_ != nullptr) {
        longitudinalCableCountSpin_->setEnabled(includeLongitudinalCablesCheck_ != nullptr && includeLongitudinalCablesCheck_->isChecked());
    }
    if (helicalCableCountSpin_ != nullptr) {
        helicalCableCountSpin_->setEnabled(includeHelicalCablesCheck_ != nullptr && includeHelicalCablesCheck_->isChecked());
    }
    if (helicalPitchRingsSpin_ != nullptr) {
        helicalPitchRingsSpin_->setEnabled(includeHelicalCablesCheck_ != nullptr && includeHelicalCablesCheck_->isChecked());
    }
}

void InflatableCapsuleTemplateDialog::schedulePreviewRefresh() {
    if (previewTimer_ != nullptr) {
        previewTimer_->start();
    }
}

void InflatableCapsuleTemplateDialog::chooseCableSection() {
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
    updateSectionLabel();
    schedulePreviewRefresh();
}

void InflatableCapsuleTemplateDialog::updateSectionLabel() {
    if (cableSectionLabel_ == nullptr) {
        return;
    }
    const QString kindLabel = gt::sections::sectionShapeLabel(cableSectionLibraryKind_);
    if (kindLabel.isEmpty() && cableSectionName_.trimmed().isEmpty()) {
        cableSectionLabel_->setText(QCoreApplication::translate("CGCS", "未选择截面"));
        return;
    }
    cableSectionLabel_->setText(cableSectionName_.trimmed().isEmpty()
                                    ? kindLabel
                                    : QStringLiteral("%1 · %2").arg(kindLabel.isEmpty() ? QCoreApplication::translate("CGCS", "截面") : kindLabel,
                                                                    cableSectionName_.trimmed()));
}

int InflatableCapsuleTemplateDialog::estimatedNodeCount() const {
    // The division spin boxes only apply in explicit mode; target-scale and
    // density presets resolve to different divisions inside the service.
    return gt::templates::estimatedInflatableCapsuleNodeCount(options());
}

void InflatableCapsuleTemplateDialog::refreshPreview() {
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
    gt::templates::InflatableCapsuleTemplateResult result;
    try {
        result = gt::templates::createInflatableCapsule(*model, options());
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
    previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "节点 %1 | 膜单元 %2 | 环向索 %3 | 纵向索 %4 | 螺旋索 %5 | 支座 %6 | 充气荷载 %7")
                                   .arg(data.value(QStringLiteral("nodeCount")).toInt())
                                   .arg(data.value(QStringLiteral("membraneElementCount")).toInt())
                                   .arg(data.value(QStringLiteral("hoopCableCount")).toInt())
                                   .arg(data.value(QStringLiteral("longitudinalCableCount")).toInt())
                                   .arg(data.value(QStringLiteral("helicalCableCount")).toInt())
                                   .arg(data.value(QStringLiteral("supportCount")).toInt())
                                   .arg(data.value(QStringLiteral("inflationLoadId")).toInt() > 0 ? QStringLiteral("已创建") : QStringLiteral("未创建")));
}
