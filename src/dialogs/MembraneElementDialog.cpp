#include <QCoreApplication>
#include "dialogs/MembraneElementDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QDoubleSpinBox>
#include <QSpinBox>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "ui/UnitValueWidget.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "units/UnitSystem.h"

namespace {

double sanitizedFiniteValue(double value, double fallback) {
    return std::isfinite(value) ? value : fallback;
}

constexpr double kDefaultMembraneElasticModulus = 1.0e9;
constexpr double kDefaultMembraneThickness = 1.0e-3;

double positiveOr(double value, double fallback) {
    return value > 0.0 && std::isfinite(value) ? value : fallback;
}

double nonNegativeOr(double value, double fallback) {
    return value >= 0.0 && std::isfinite(value) ? value : fallback;
}

}

MembraneElementDialog::MembraneElementDialog(QWidget* parent)
    : MembraneElementDialog(parent, false) {
}

MembraneElementDialog::MembraneElementDialog(QWidget* parent, bool batchMode)
    : QDialog(parent),
      batchMode_(batchMode) {
    setWindowTitle(batchMode_ ? QCoreApplication::translate("CGCS", "批量编辑膜单元")
                              : QCoreApplication::translate("CGCS", "创建膜单元"));
    setModal(true);
    resize(gt::ui::dps(400, 380));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    titleLabel_ = new QLabel(batchMode_
                                 ? QCoreApplication::translate("CGCS", "批量编辑膜单元")
                                 : QCoreApplication::translate("CGCS", "创建膜单元"),
                             this);
    QFont titleFont = titleLabel_->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel_->setFont(titleFont);
    rootLayout->addWidget(titleLabel_);

    formLayout_ = new QFormLayout();
    formLayout_->setHorizontalSpacing(12);
    formLayout_->setVerticalSpacing(8);

    typeCombo_ = new QComboBox(this);
    typeCombo_->addItem(QCoreApplication::translate("CGCS", "类型 0：指定膜力"), 0);
    typeCombo_->addItem(QCoreApplication::translate("CGCS", "类型 1：参考形状 + Eh"), 1);
    formLayout_->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "分析类型"), &analysisTypeCheck_), typeCombo_);

    forceSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::LineStiffness, this);
    forceSpin_->setRange(-1.0e12, 1.0e12);
    forceSpin_->setDecimals(6);
    forceSpin_->setSiValue(1.0);
    formLayout_->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "膜力 T"), &forceCheck_), forceSpin_);

    materialModelCombo_ = new QComboBox(this);
    materialModelCombo_->addItem(QCoreApplication::translate("CGCS", "各向同性"), QStringLiteral("isotropic"));
    materialModelCombo_->addItem(QCoreApplication::translate("CGCS", "正交各向异性"), QStringLiteral("orthotropic"));
    formLayout_->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "材料模型"), &materialModelCheck_), materialModelCombo_);

    elasticModulusSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, this);
    elasticModulusSpin_->setRange(1.0e-12, 1.0e15);
    elasticModulusSpin_->setDecimals(6);
    elasticModulusSpin_->setSiValue(kDefaultMembraneElasticModulus, QStringLiteral("GPa"));
    formLayout_->addRow(makeLabelWidget(QStringLiteral("E"), &elasticModulusCheck_), elasticModulusSpin_);

    membraneE1Spin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, this);
    membraneE1Spin_->setRange(1.0e-12, 1.0e15);
    membraneE1Spin_->setDecimals(6);
    membraneE1Spin_->setSiValue(kDefaultMembraneElasticModulus, QStringLiteral("GPa"));
    formLayout_->addRow(makeLabelWidget(QStringLiteral("E1"), &membraneE1Check_), membraneE1Spin_);

    membraneE2Spin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, this);
    membraneE2Spin_->setRange(1.0e-12, 1.0e15);
    membraneE2Spin_->setDecimals(6);
    membraneE2Spin_->setSiValue(kDefaultMembraneElasticModulus, QStringLiteral("GPa"));
    formLayout_->addRow(makeLabelWidget(QStringLiteral("E2"), &membraneE2Check_), membraneE2Spin_);

    membraneG12Spin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, this);
    membraneG12Spin_->setRange(1.0e-12, 1.0e15);
    membraneG12Spin_->setDecimals(6);
    membraneG12Spin_->setSiValue(kDefaultMembraneElasticModulus / (2.0 * (1.0 + 0.3)), QStringLiteral("GPa"));
    formLayout_->addRow(makeLabelWidget(QStringLiteral("G12"), &membraneG12Check_), membraneG12Spin_);

    thicknessSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, this);
    thicknessSpin_->setRange(1.0e-12, 1.0e6);
    thicknessSpin_->setDecimals(6);
    thicknessSpin_->setSiValue(kDefaultMembraneThickness, QStringLiteral("mm"));
    formLayout_->addRow(makeLabelWidget(QStringLiteral("h"), &thicknessCheck_), thicknessSpin_);

    poissonRatioSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    poissonRatioSpin_->setRange(-0.49, 0.49);
    poissonRatioSpin_->setDecimals(4);
    poissonRatioSpin_->setSingleStep(0.01);
    poissonRatioSpin_->setValue(0.3);
    formLayout_->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "泊松比"), &poissonRatioCheck_), poissonRatioSpin_);

    membraneNu12Spin_ = new gt::ui::SmartDoubleSpinBox(this);
    membraneNu12Spin_->setRange(-0.95, 0.95);
    membraneNu12Spin_->setDecimals(4);
    membraneNu12Spin_->setSingleStep(0.01);
    membraneNu12Spin_->setValue(0.3);
    formLayout_->addRow(makeLabelWidget(QStringLiteral("nu12"), &membraneNu12Check_), membraneNu12Spin_);

    materialAngleSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    materialAngleSpin_->setRange(-360.0, 360.0);
    materialAngleSpin_->setDecimals(3);
    materialAngleSpin_->setSingleStep(5.0);
    materialAngleSpin_->setValue(0.0);
    formLayout_->addRow(makeLabelWidget(batchMode_
                                            ? QCoreApplication::translate("CGCS", "全局方向角（度）")
                                            : QCoreApplication::translate("CGCS", "材料方向角（度）"),
                                        &materialAngleCheck_),
                        materialAngleSpin_);

    densitySpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, this);
    densitySpin_->setRange(0.0, 1.0e12);
    densitySpin_->setDecimals(6);
    densitySpin_->setSiValue(0.0, QStringLiteral("kg/m3"));
    formLayout_->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "密度"), &densityCheck_), densitySpin_);

    divisionSpin_ = new QSpinBox(this);
    divisionSpin_->setRange(1, 200);
    divisionSpin_->setValue(4);
    formLayout_->addRow(QCoreApplication::translate("CGCS", "分割数"), divisionSpin_);
    if (batchMode_) {
        divisionSpin_->setVisible(false);
        if (QWidget* divisionLabel = formLayout_->labelForField(divisionSpin_)) {
            divisionLabel->setVisible(false);
        }
    }

    auto* paramGroup = new QGroupBox(QCoreApplication::translate("CGCS", "参数"), this);
    paramGroup->setLayout(formLayout_);
    rootLayout->addWidget(paramGroup);

    resetReferenceMetricCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "使用当前三角形作为参考形状"), this);
    resetReferenceMetricCheck_->setChecked(true);
    if (batchMode_) {
        auto* referenceMetricRow = makeLabelWidget(QCoreApplication::translate("CGCS", "参考形状"), &referenceMetricCheck_);
        auto* referenceLayout = new QHBoxLayout();
        referenceLayout->setContentsMargins(0, 0, 0, 0);
        referenceLayout->setSpacing(8);
        referenceLayout->addWidget(referenceMetricRow);
        referenceLayout->addWidget(resetReferenceMetricCheck_, 1);
        rootLayout->addLayout(referenceLayout);
    } else {
        rootLayout->addWidget(resetReferenceMetricCheck_);
    }

    buttonBox_ = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox_, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox_, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox_);

    connect(typeCombo_, &QComboBox::currentIndexChanged, this, [this]() { updateUiState(); });
    connect(materialModelCombo_, &QComboBox::currentIndexChanged, this, [this]() { updateUiState(); });
    connect(resetReferenceMetricCheck_, &QCheckBox::checkStateChanged, this, [this]() { updateUiState(); });
    for (QCheckBox* checkBox : {analysisTypeCheck_,
                                forceCheck_,
                                materialModelCheck_,
                                elasticModulusCheck_,
                                membraneE1Check_,
                                membraneE2Check_,
                                membraneG12Check_,
                                thicknessCheck_,
                                poissonRatioCheck_,
                                membraneNu12Check_,
                                materialAngleCheck_,
                                densityCheck_,
                                referenceMetricCheck_}) {
        if (checkBox != nullptr) {
            connect(checkBox, &QCheckBox::checkStateChanged, this, [this]() { updateUiState(); });
        }
    }

    updateUiState();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(400, 380));
}

MembraneElementDialog::MembraneElementDialog(const Result& initialValue, QWidget* parent)
    : MembraneElementDialog(initialValue, parent, false) {
}

MembraneElementDialog::MembraneElementDialog(const Result& initialValue, QWidget* parent, bool batchMode)
    : MembraneElementDialog(parent, batchMode) {
    const Result safeValue = sanitizedResult(initialValue);
    typeCombo_->setCurrentIndex(safeValue.analysisType == 1 ? 1 : 0);
    materialModelCombo_->setCurrentIndex(safeValue.materialModel == QStringLiteral("orthotropic") ? 1 : 0);
    forceSpin_->setSiValue(safeValue.forceValue);
    elasticModulusSpin_->setSiValue(safeValue.elasticModulus, safeValue.elasticModulusUnit);
    membraneE1Spin_->setSiValue(safeValue.membraneE1, safeValue.membraneE1Unit);
    membraneE2Spin_->setSiValue(safeValue.membraneE2, safeValue.membraneE2Unit);
    membraneG12Spin_->setSiValue(safeValue.membraneG12, safeValue.membraneG12Unit);
    thicknessSpin_->setSiValue(safeValue.thickness, safeValue.thicknessUnit);
    poissonRatioSpin_->setValue(safeValue.poissonRatio);
    membraneNu12Spin_->setValue(safeValue.membraneNu12);
    materialAngleSpin_->setValue(safeValue.membraneMaterialAngle * 180.0 / M_PI);
    densitySpin_->setSiValue(safeValue.density, safeValue.densityUnit);
    resetReferenceMetricCheck_->setChecked(safeValue.resetReferenceMetricToCurrent);
    divisionSpin_->setValue(std::max(1, safeValue.divisionCount));
    updateUiState();
}

MembraneElementDialog::Result MembraneElementDialog::sanitizedResult(Result value) {
    value.analysisType = value.analysisType == 1 ? 1 : 0;
    value.forceValue = sanitizedFiniteValue(value.forceValue, 1.0);
    value.elasticModulus = positiveOr(value.elasticModulus, kDefaultMembraneElasticModulus);
    if (!(value.thickness > 0.0) || !std::isfinite(value.thickness)) {
        value.thickness = value.stiffness > 0.0
                              ? value.stiffness / value.elasticModulus
                              : kDefaultMembraneThickness;
    }
    value.thickness = positiveOr(value.thickness, kDefaultMembraneThickness);
    value.stiffness = value.elasticModulus * value.thickness;
    value.poissonRatio = std::clamp(sanitizedFiniteValue(value.poissonRatio, 0.3), -0.49, 0.49);
    value.materialModel = value.materialModel.trimmed().compare(QStringLiteral("orthotropic"), Qt::CaseInsensitive) == 0
                              ? QStringLiteral("orthotropic")
                              : QStringLiteral("isotropic");
    value.membraneE1 = positiveOr(value.membraneE1, value.elasticModulus);
    value.membraneE2 = positiveOr(value.membraneE2, value.elasticModulus);
    value.membraneG12 = positiveOr(value.membraneG12, value.elasticModulus / (2.0 * (1.0 + value.poissonRatio)));
    value.membraneNu12 = std::clamp(sanitizedFiniteValue(value.membraneNu12, value.poissonRatio), -0.95, 0.95);
    if (!std::isfinite(value.membraneMaterialAngle)) {
        value.membraneMaterialAngle = 0.0;
    }
    value.density = nonNegativeOr(value.density, value.rhoOverE > 0.0 ? value.rhoOverE * value.elasticModulus : 0.0);
    value.rhoOverE = value.elasticModulus > 0.0 ? value.density / value.elasticModulus : 0.0;
    value.surfaceDensity = value.density * value.thickness;
    value.divisionCount = std::clamp(value.divisionCount, 1, 200);
    return value;
}

MembraneElementDialog::Result MembraneElementDialog::result() const {
    Result value;
    value.analysisType = typeCombo_->currentData().toInt();
    value.forceValue = forceSpin_->siValue();
    value.materialModel = materialModelCombo_->currentData().toString();
    value.elasticModulus = elasticModulusSpin_->siValue();
    value.membraneE1 = membraneE1Spin_->siValue();
    value.membraneE2 = membraneE2Spin_->siValue();
    value.membraneG12 = membraneG12Spin_->siValue();
    value.thickness = thicknessSpin_->siValue();
    value.density = densitySpin_->siValue();
    value.stiffness = value.elasticModulus * value.thickness;
    value.poissonRatio = poissonRatioSpin_->value();
    value.membraneNu12 = membraneNu12Spin_->value();
    value.membraneMaterialAngle = materialAngleSpin_->value() * M_PI / 180.0;
    value.surfaceDensity = std::max(0.0, value.density * value.thickness);
    value.rhoOverE = value.elasticModulus > 0.0 ? value.density / value.elasticModulus : 0.0;
    value.elasticModulusUnit = elasticModulusSpin_->unitId();
    value.thicknessUnit = thicknessSpin_->unitId();
    value.densityUnit = densitySpin_->unitId();
    value.membraneE1Unit = membraneE1Spin_->unitId();
    value.membraneE2Unit = membraneE2Spin_->unitId();
    value.membraneG12Unit = membraneG12Spin_->unitId();
    value.resetReferenceMetricToCurrent = resetReferenceMetricCheck_->isChecked();
    value.divisionCount = divisionSpin_ != nullptr ? divisionSpin_->value() : 4;
    value.overwriteAnalysisType = !batchMode_ || (analysisTypeCheck_ != nullptr && analysisTypeCheck_->isChecked());
    value.overwriteForceValue = !batchMode_ || (forceCheck_ != nullptr && forceCheck_->isChecked());
    value.overwriteMaterialModel = !batchMode_ || (materialModelCheck_ != nullptr && materialModelCheck_->isChecked());
    value.overwriteStiffness =
        !batchMode_
        || (elasticModulusCheck_ != nullptr && elasticModulusCheck_->isChecked())
        || (thicknessCheck_ != nullptr && thicknessCheck_->isChecked());
    value.overwritePoissonRatio = !batchMode_ || (poissonRatioCheck_ != nullptr && poissonRatioCheck_->isChecked());
    value.overwriteOrthotropicParameters =
        !batchMode_
        || (membraneE1Check_ != nullptr && membraneE1Check_->isChecked())
        || (membraneE2Check_ != nullptr && membraneE2Check_->isChecked())
        || (membraneG12Check_ != nullptr && membraneG12Check_->isChecked())
        || (membraneNu12Check_ != nullptr && membraneNu12Check_->isChecked());
    value.overwriteMaterialAngle =
        !batchMode_ || (materialAngleCheck_ != nullptr && materialAngleCheck_->isChecked());
    value.overwriteRhoOverE =
        !batchMode_
        || (densityCheck_ != nullptr && densityCheck_->isChecked())
        || (elasticModulusCheck_ != nullptr && elasticModulusCheck_->isChecked());
    value.overwriteReferenceMetric =
        !batchMode_ || (referenceMetricCheck_ != nullptr && referenceMetricCheck_->isChecked());
    return value;
}

void MembraneElementDialog::setDialogTitles(const QString& windowTitle, const QString& headline) {
    if (!windowTitle.trimmed().isEmpty()) {
        setWindowTitle(windowTitle);
    }
    if (titleLabel_ != nullptr && !headline.trimmed().isEmpty()) {
        titleLabel_->setText(headline);
    }
}

void MembraneElementDialog::setEmbeddedMode(bool embedded) {
    if (titleLabel_ != nullptr) {
        titleLabel_->setVisible(!embedded);
    }
    if (buttonBox_ != nullptr) {
        buttonBox_->setVisible(!embedded);
    }
    if (embedded) {
        setWindowFlags(Qt::Widget);
        setWindowTitle(QCoreApplication::translate("CGCS", "膜参数"));
        setModal(false);
        setWindowModality(Qt::NonModal);
        setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
        setMinimumSize(QSize(0, 0));
        setMaximumSize(QWIDGETSIZE_MAX, QWIDGETSIZE_MAX);
        adjustSize();
    }
}

QWidget* MembraneElementDialog::makeLabelWidget(const QString& text, QCheckBox** checkBoxOut) {
    auto* labelWidget = new QWidget(this);
    auto* labelLayout = new QHBoxLayout(labelWidget);
    labelLayout->setContentsMargins(0, 0, 0, 0);
    labelLayout->setSpacing(6);

    if (batchMode_ && checkBoxOut != nullptr) {
        *checkBoxOut = new QCheckBox(labelWidget);
        (*checkBoxOut)->setChecked(false);
        labelLayout->addWidget(*checkBoxOut);
    }

    auto* label = new QLabel(text, labelWidget);
    labelLayout->addWidget(label);
    labelLayout->addStretch(1);
    return labelWidget;
}

void MembraneElementDialog::setFormRowVisible(QWidget* field, bool visible) {
    if (field == nullptr) {
        return;
    }
    field->setVisible(visible);
    if (formLayout_ != nullptr) {
        if (QWidget* label = formLayout_->labelForField(field)) {
            label->setVisible(visible);
        }
    }
}

void MembraneElementDialog::updateUiState() {
    const bool prescribedStress = typeCombo_->currentData().toInt() == 0;
    const bool orthotropic = materialModelCombo_->currentData().toString() == QStringLiteral("orthotropic");
    const bool applyType = !batchMode_ || (analysisTypeCheck_ != nullptr && analysisTypeCheck_->isChecked());
    const bool applyForce = !batchMode_ || (forceCheck_ != nullptr && forceCheck_->isChecked());
    const bool applyMaterialModel = !batchMode_ || (materialModelCheck_ != nullptr && materialModelCheck_->isChecked());
    const bool applyElasticModulus =
        !batchMode_ || (elasticModulusCheck_ != nullptr && elasticModulusCheck_->isChecked());
    const bool applyE1 = !batchMode_ || (membraneE1Check_ != nullptr && membraneE1Check_->isChecked());
    const bool applyE2 = !batchMode_ || (membraneE2Check_ != nullptr && membraneE2Check_->isChecked());
    const bool applyG12 = !batchMode_ || (membraneG12Check_ != nullptr && membraneG12Check_->isChecked());
    const bool applyThickness = !batchMode_ || (thicknessCheck_ != nullptr && thicknessCheck_->isChecked());
    const bool applyPoisson = !batchMode_ || (poissonRatioCheck_ != nullptr && poissonRatioCheck_->isChecked());
    const bool applyNu12 = !batchMode_ || (membraneNu12Check_ != nullptr && membraneNu12Check_->isChecked());
    const bool applyAngle = !batchMode_ || (materialAngleCheck_ != nullptr && materialAngleCheck_->isChecked());
    const bool applyDensity = !batchMode_ || (densityCheck_ != nullptr && densityCheck_->isChecked());
    const bool applyReference = !batchMode_ || (referenceMetricCheck_ != nullptr && referenceMetricCheck_->isChecked());

    typeCombo_->setEnabled(applyType);
    forceSpin_->setEnabled(applyForce && prescribedStress);
    materialModelCombo_->setEnabled(applyMaterialModel);
    elasticModulusSpin_->setEnabled(applyElasticModulus && !orthotropic);
    membraneE1Spin_->setEnabled(applyE1 && orthotropic);
    membraneE2Spin_->setEnabled(applyE2 && orthotropic);
    membraneG12Spin_->setEnabled(applyG12 && orthotropic);
    thicknessSpin_->setEnabled(applyThickness);
    poissonRatioSpin_->setEnabled(applyPoisson && !orthotropic);
    membraneNu12Spin_->setEnabled(applyNu12 && orthotropic);
    materialAngleSpin_->setEnabled(applyAngle && orthotropic);
    densitySpin_->setEnabled(applyDensity);
    resetReferenceMetricCheck_->setEnabled(applyReference && !prescribedStress);

    setFormRowVisible(elasticModulusSpin_, !orthotropic);
    setFormRowVisible(poissonRatioSpin_, !orthotropic);
    setFormRowVisible(membraneE1Spin_, orthotropic);
    setFormRowVisible(membraneE2Spin_, orthotropic);
    setFormRowVisible(membraneG12Spin_, orthotropic);
    setFormRowVisible(membraneNu12Spin_, orthotropic);
    setFormRowVisible(materialAngleSpin_, orthotropic);

}
