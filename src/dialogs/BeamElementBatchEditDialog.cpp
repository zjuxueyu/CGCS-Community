#include <QCoreApplication>
#include "dialogs/BeamElementBatchEditDialog.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"
#include "dialogs/SectionSelectionDialog.h"
#include "model/SectionGeometry.h"

namespace {

double positiveOr(double value, double fallback) {
    return std::isfinite(value) && value > 0.0 ? value : fallback;
}

double nonNegativeOr(double value, double fallback) {
    return std::isfinite(value) && value >= 0.0 ? value : fallback;
}

}

BeamElementBatchEditDialog::BeamElementBatchEditDialog(const Result& initialValue,
                                                       int beamCount,
                                                       QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "批量编辑梁单元"));
    setModal(true);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    titleLabel_ = new QLabel(QCoreApplication::translate("CGCS", "批量编辑梁单元 (%1 个)").arg(std::max(0, beamCount)), this);
    QFont titleFont = titleLabel_->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel_->setFont(titleFont);
    rootLayout->addWidget(titleLabel_);

    auto* paramGroup = new QGroupBox(QCoreApplication::translate("CGCS", "参数"), this);
    auto* formLayout = new QFormLayout(paramGroup);
    formLayout->setHorizontalSpacing(gt::ui::dp(12));
    formLayout->setVerticalSpacing(gt::ui::dp(8));

    elasticModulusSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, paramGroup);
    areaSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, paramGroup);
    inertiaYSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, paramGroup);
    inertiaZSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, paramGroup);
    torsionSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, paramGroup);
    densitySpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, paramGroup);
    for (gt::ui::UnitValueWidget* spin : {elasticModulusSpin_,
                                          areaSpin_,
                                          inertiaYSpin_,
                                          inertiaZSpin_,
                                          torsionSpin_,
                                          densitySpin_}) {
        spin->setRange(0.0, 1.0e18);
        spin->setDecimals(6);
    }
    elasticModulusSpin_->setSiValue(positiveOr(initialValue.elasticModulus, 2.06e11), QStringLiteral("GPa"));
    areaSpin_->setSiValue(positiveOr(initialValue.area, 1.0e-4), QStringLiteral("mm2"));
    inertiaYSpin_->setSiValue(positiveOr(initialValue.inertiaY, 1.0e-8), QStringLiteral("mm4"));
    inertiaZSpin_->setSiValue(positiveOr(initialValue.inertiaZ, 1.0e-8), QStringLiteral("mm4"));
    torsionSpin_->setSiValue(positiveOr(initialValue.torsionConstant, 1.0e-8), QStringLiteral("mm4"));
    densitySpin_->setSiValue(nonNegativeOr(initialValue.density, 0.0), QStringLiteral("kg/m3"));

    poissonRatioSpin_ = new gt::ui::SmartDoubleSpinBox(paramGroup);
    poissonRatioSpin_->setRange(-0.49, 0.49);
    poissonRatioSpin_->setDecimals(4);
    poissonRatioSpin_->setSingleStep(0.01);
    poissonRatioSpin_->setValue(std::clamp(std::isfinite(initialValue.poissonRatio) ? initialValue.poissonRatio : 0.3,
                                           -0.49,
                                           0.49));

    formLayout->addRow(makeLabelWidget(QStringLiteral("E"), &elasticModulusCheck_), elasticModulusSpin_);
    formLayout->addRow(makeLabelWidget(QStringLiteral("A"), &areaCheck_), areaSpin_);
    formLayout->addRow(makeLabelWidget(QStringLiteral("Iy"), &inertiaYCheck_), inertiaYSpin_);
    formLayout->addRow(makeLabelWidget(QStringLiteral("Iz"), &inertiaZCheck_), inertiaZSpin_);
    formLayout->addRow(makeLabelWidget(QStringLiteral("J"), &torsionCheck_), torsionSpin_);
    formLayout->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "密度"), &densityCheck_), densitySpin_);
    formLayout->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "泊松比"), &poissonRatioCheck_), poissonRatioSpin_);
    sectionLibraryKind_ = initialValue.sectionLibraryKind.trimmed().toLower();
    sectionName_ = initialValue.sectionName.trimmed();
    sectionParameters_ = initialValue.sectionParameters;
    auto* sectionRow = new QWidget(paramGroup);
    auto* sectionLayout = new QHBoxLayout(sectionRow);
    sectionLayout->setContentsMargins(0, 0, 0, 0);
    sectionLayout->setSpacing(gt::ui::dp(8));
    sectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), sectionRow);
    sectionLabel_ = new QLabel(sectionRow);
    sectionLabel_->setWordWrap(true);
    sectionLayout->addWidget(sectionButton_);
    sectionLayout->addWidget(sectionLabel_, 1);
    formLayout->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "截面"), &sectionCheck_), sectionRow);
    updateSectionLabel();
    rootLayout->addWidget(paramGroup);

    buttonBox_ = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox_, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox_, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox_);

    for (QCheckBox* checkBox : {elasticModulusCheck_,
                                areaCheck_,
                                inertiaYCheck_,
                                inertiaZCheck_,
                                torsionCheck_,
                                densityCheck_,
                                poissonRatioCheck_,
                                sectionCheck_}) {
        if (checkBox != nullptr) {
            connect(checkBox, &QCheckBox::checkStateChanged, this, [this]() { updateUiState(); });
        }
    }
    connect(sectionButton_, &QPushButton::clicked, this, &BeamElementBatchEditDialog::chooseSection);

    updateUiState();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(400, 380));
}

BeamElementBatchEditDialog::Result BeamElementBatchEditDialog::result() const {
    Result value;
    value.elasticModulus = elasticModulusSpin_->siValue();
    value.area = areaSpin_->siValue();
    value.inertiaY = inertiaYSpin_->siValue();
    value.inertiaZ = inertiaZSpin_->siValue();
    value.torsionConstant = torsionSpin_->siValue();
    value.density = densitySpin_->siValue();
    value.poissonRatio = poissonRatioSpin_->value();
    value.sectionLibraryKind = sectionLibraryKind_;
    value.sectionName = sectionName_;
    value.sectionParameters = sectionParameters_;
    value.overwriteElasticModulus = elasticModulusCheck_ != nullptr && elasticModulusCheck_->isChecked();
    value.overwriteArea = areaCheck_ != nullptr && areaCheck_->isChecked();
    value.overwriteInertiaY = inertiaYCheck_ != nullptr && inertiaYCheck_->isChecked();
    value.overwriteInertiaZ = inertiaZCheck_ != nullptr && inertiaZCheck_->isChecked();
    value.overwriteTorsionConstant = torsionCheck_ != nullptr && torsionCheck_->isChecked();
    value.overwriteDensity = densityCheck_ != nullptr && densityCheck_->isChecked();
    value.overwritePoissonRatio = poissonRatioCheck_ != nullptr && poissonRatioCheck_->isChecked();
    value.overwriteSection = sectionCheck_ != nullptr && sectionCheck_->isChecked();
    return value;
}

QWidget* BeamElementBatchEditDialog::makeLabelWidget(const QString& text, QCheckBox** checkBoxOut) {
    auto* labelWidget = new QWidget(this);
    auto* labelLayout = new QHBoxLayout(labelWidget);
    labelLayout->setContentsMargins(0, 0, 0, 0);
    labelLayout->setSpacing(gt::ui::dp(6));

    if (checkBoxOut != nullptr) {
        *checkBoxOut = new QCheckBox(labelWidget);
        (*checkBoxOut)->setChecked(false);
        labelLayout->addWidget(*checkBoxOut);
    }

    auto* label = new QLabel(text, labelWidget);
    labelLayout->addWidget(label);
    labelLayout->addStretch(1);
    return labelWidget;
}

void BeamElementBatchEditDialog::updateUiState() {
    elasticModulusSpin_->setEnabled(elasticModulusCheck_ != nullptr && elasticModulusCheck_->isChecked());
    areaSpin_->setEnabled(areaCheck_ != nullptr && areaCheck_->isChecked());
    inertiaYSpin_->setEnabled(inertiaYCheck_ != nullptr && inertiaYCheck_->isChecked());
    inertiaZSpin_->setEnabled(inertiaZCheck_ != nullptr && inertiaZCheck_->isChecked());
    torsionSpin_->setEnabled(torsionCheck_ != nullptr && torsionCheck_->isChecked());
    densitySpin_->setEnabled(densityCheck_ != nullptr && densityCheck_->isChecked());
    poissonRatioSpin_->setEnabled(poissonRatioCheck_ != nullptr && poissonRatioCheck_->isChecked());
    if (sectionButton_ != nullptr) {
        sectionButton_->setEnabled(sectionCheck_ != nullptr && sectionCheck_->isChecked());
    }
    if (sectionLabel_ != nullptr) {
        sectionLabel_->setEnabled(sectionCheck_ != nullptr && sectionCheck_->isChecked());
    }
}

void BeamElementBatchEditDialog::chooseSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = sectionLibraryKind_;
    initial.sectionName = sectionName_;
    initial.sectionParameters = sectionParameters_;
    initial.elasticModulus = positiveOr(elasticModulusSpin_->siValue(), 2.06e11);
    initial.area = positiveOr(areaSpin_->siValue(), 1.0e-4);
    initial.inertiaY = positiveOr(inertiaYSpin_->siValue(), 1.0e-8);
    initial.inertiaZ = positiveOr(inertiaZSpin_->siValue(), 1.0e-8);
    initial.torsionConstant = positiveOr(torsionSpin_->siValue(), 1.0e-8);
    initial.density = nonNegativeOr(densitySpin_->siValue(), 0.0);
    initial.poissonRatio = poissonRatioSpin_->value();
    SectionSelectionDialog dialog(initial, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const SectionSelectionDialog::Result selected = dialog.result();
    sectionLibraryKind_ = selected.sectionLibraryKind.trimmed().toLower();
    sectionName_ = selected.sectionName.trimmed();
    sectionParameters_ = selected.sectionParameters;
    elasticModulusSpin_->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    areaSpin_->setSiValue(selected.area, QStringLiteral("mm2"));
    inertiaYSpin_->setSiValue(selected.inertiaY, QStringLiteral("mm4"));
    inertiaZSpin_->setSiValue(selected.inertiaZ, QStringLiteral("mm4"));
    torsionSpin_->setSiValue(selected.torsionConstant, QStringLiteral("mm4"));
    densitySpin_->setSiValue(selected.density, QStringLiteral("kg/m3"));
    if (sectionCheck_ != nullptr) {
        sectionCheck_->setChecked(true);
    }
    for (QCheckBox* checkBox : {elasticModulusCheck_,
                                areaCheck_,
                                inertiaYCheck_,
                                inertiaZCheck_,
                                torsionCheck_,
                                densityCheck_}) {
        if (checkBox != nullptr) {
            checkBox->setChecked(true);
        }
    }
    updateSectionLabel();
    updateUiState();
}

void BeamElementBatchEditDialog::updateSectionLabel() {
    if (sectionLabel_ == nullptr) {
        return;
    }
    const QString label = gt::sections::sectionShapeLabel(sectionLibraryKind_);
    sectionLabel_->setText(label.isEmpty() ? QCoreApplication::translate("CGCS", "未选择截面") : label);
}
