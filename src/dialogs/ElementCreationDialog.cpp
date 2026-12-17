#include <QCoreApplication>
#include "dialogs/ElementCreationDialog.h"

#include <QCheckBox>
#include <QComboBox>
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
constexpr double kDefaultElasticModulus = 2.06e11;

double safeElasticModulus(double value) {
    return std::isfinite(value) && value > 0.0 ? value : kDefaultElasticModulus;
}

double areaFromStiffness(double stiffness, double elasticModulus) {
    const double e = safeElasticModulus(elasticModulus);
    return std::isfinite(stiffness) && stiffness > 0.0 ? stiffness / e : 10000.0 / e;
}

double densityFromRhoOverE(double rhoOverE, double elasticModulus) {
    const double e = safeElasticModulus(elasticModulus);
    return std::isfinite(rhoOverE) && rhoOverE > 0.0 ? rhoOverE * e : 0.0;
}

} // namespace

ElementCreationDialog::ElementCreationDialog(QWidget* parent, bool batchMode)
    : QDialog(parent),
      batchMode_(batchMode) {
    setWindowTitle(batchMode_ ? QStringLiteral("Batch Edit Elements")
                              : QStringLiteral("Create Element"));
    setModal(true);
    resize(gt::ui::dps(380, 360));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(16, 16, 16, 16);
    rootLayout->setSpacing(10);

    titleLabel_ = new QLabel(batchMode_
                                 ? QStringLiteral("Batch Edit Elements")
                                 : QStringLiteral("Create Line Element"),
                             this);
    QFont titleFont = titleLabel_->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel_->setFont(titleFont);
    rootLayout->addWidget(titleLabel_);

    auto* topFormLayout = new QFormLayout();
    topFormLayout->setHorizontalSpacing(12);
    topFormLayout->setVerticalSpacing(8);

    auto makeLabelWidget = [this](const QString& text, QCheckBox** checkBoxOut) {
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
    };

    typeCombo_ = new QComboBox(this);
    typeCombo_->addItem(QStringLiteral("Type 0: Prescribed Force"), 0);
    typeCombo_->addItem(QCoreApplication::translate("CGCS", "Type 1: 初应变 + EA"), 1);
    typeCombo_->setCurrentIndex(1);
    topFormLayout->addRow(makeLabelWidget(QStringLiteral("Analysis Type"), &analysisTypeCheck_), typeCombo_);

    roleCombo_ = new QComboBox(this);
    roleCombo_->addItem(QStringLiteral("Cable"), QStringLiteral("Cable"));
    roleCombo_->addItem(QStringLiteral("Strut"), QStringLiteral("Strut"));
    topFormLayout->addRow(makeLabelWidget(QStringLiteral("Role"), &roleCheck_), roleCombo_);
    rootLayout->addLayout(topFormLayout);

    auto* paramGroup = new QGroupBox(QStringLiteral("Parameters"), this);
    auto* paramLayout = new QFormLayout(paramGroup);
    paramLayout->setHorizontalSpacing(12);
    paramLayout->setVerticalSpacing(8);

    forceSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, paramGroup);
    forceSpin_->setRange(-1.0e12, 1.0e12);
    forceSpin_->setDecimals(6);
    forceSpin_->setSiValue(0.0);
    paramLayout->addRow(makeLabelWidget(QStringLiteral("Force"), &forceCheck_), forceSpin_);

    elasticModulusSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, paramGroup);
    elasticModulusSpin_->setRange(1.0e-12, 1.0e12);
    elasticModulusSpin_->setDecimals(6);
    elasticModulusSpin_->setSiValue(kDefaultElasticModulus, QStringLiteral("GPa"));
    paramLayout->addRow(makeLabelWidget(QStringLiteral("E"), &elasticModulusCheck_), elasticModulusSpin_);

    areaSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, paramGroup);
    areaSpin_->setRange(1.0e-18, 1.0e12);
    areaSpin_->setDecimals(6);
    areaSpin_->setSiValue(10000.0 / kDefaultElasticModulus, QStringLiteral("mm2"));
    paramLayout->addRow(makeLabelWidget(QStringLiteral("A"), &areaCheck_), areaSpin_);

    initialStrainSpin_ = new gt::ui::SmartDoubleSpinBox(paramGroup);
    initialStrainSpin_->setRange(-0.999999999, 1.0e6);
    initialStrainSpin_->setDecimals(9);
    initialStrainSpin_->setSingleStep(0.0001);
    initialStrainSpin_->setValue(0.0);
    paramLayout->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "初应变"), &initialStrainCheck_), initialStrainSpin_);

    densitySpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, paramGroup);
    densitySpin_->setRange(0.0, 1.0e12);
    densitySpin_->setDecimals(6);
    densitySpin_->setSiValue(0.0);
    paramLayout->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "密度"), &densityCheck_), densitySpin_);
    auto* sectionRow = new QWidget(paramGroup);
    auto* sectionLayout = new QHBoxLayout(sectionRow);
    sectionLayout->setContentsMargins(0, 0, 0, 0);
    sectionLayout->setSpacing(gt::ui::dp(8));
    sectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), sectionRow);
    sectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), sectionRow);
    sectionLabel_->setWordWrap(true);
    sectionLayout->addWidget(sectionButton_);
    sectionLayout->addWidget(sectionLabel_, 1);
    paramLayout->addRow(makeLabelWidget(QCoreApplication::translate("CGCS", "截面"), &sectionCheck_), sectionRow);
    rootLayout->addWidget(paramGroup);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    connect(typeCombo_, &QComboBox::currentIndexChanged, this, [this]() { updateUiState(); });
    connect(roleCombo_, &QComboBox::currentIndexChanged, this, [this]() { updateUiState(); });
    for (QCheckBox* checkBox : {analysisTypeCheck_,
                                roleCheck_,
                                forceCheck_,
                                elasticModulusCheck_,
                                areaCheck_,
                                initialStrainCheck_,
                                densityCheck_,
                                sectionCheck_}) {
        if (checkBox != nullptr) {
            connect(checkBox, &QCheckBox::checkStateChanged, this, [this]() { updateUiState(); });
        }
    }
    connect(sectionButton_, &QPushButton::clicked, this, &ElementCreationDialog::chooseSection);
    updateUiState();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(380, batchMode_ ? 360 : 320));
}

ElementCreationDialog::ElementCreationDialog(const Result& initialValue, QWidget* parent, bool batchMode)
    : ElementCreationDialog(parent, batchMode) {
    typeCombo_->setCurrentIndex(initialValue.analysisType == 0 ? 0 : 1);
    const int roleIndex = roleCombo_->findData(initialValue.role);
    if (roleIndex >= 0) {
        roleCombo_->setCurrentIndex(roleIndex);
    }
    const double elasticModulus = safeElasticModulus(initialValue.elasticModulus);
    const double area = initialValue.area > 0.0
                            ? initialValue.area
                            : areaFromStiffness(initialValue.stiffness, elasticModulus);
    const double density = initialValue.density > 0.0
                               ? initialValue.density
                               : densityFromRhoOverE(initialValue.rhoOverE, elasticModulus);
    forceSpin_->setSiValue(initialValue.forceValue, initialValue.forceUnit);
    elasticModulusSpin_->setSiValue(elasticModulus,
                                    initialValue.elasticModulusUnit.trimmed().isEmpty()
                                        ? QStringLiteral("GPa")
                                        : initialValue.elasticModulusUnit);
    areaSpin_->setSiValue(area,
                          initialValue.areaUnit.trimmed().isEmpty()
                              ? QStringLiteral("mm2")
                              : initialValue.areaUnit);
    initialStrainSpin_->setValue(std::isfinite(initialValue.initialStrain) ? initialValue.initialStrain : 0.0);
    densitySpin_->setSiValue(density, initialValue.densityUnit);
    sectionLibraryKind_ = initialValue.sectionLibraryKind.trimmed().toLower();
    sectionName_ = initialValue.sectionName.trimmed();
    sectionParameters_ = initialValue.sectionParameters;
    updateSectionLabel();
    updateUiState();
}

ElementCreationDialog::Result ElementCreationDialog::result() const {
    Result value;
    value.analysisType = typeCombo_->currentData().toInt();
    value.role = roleCombo_->currentData().toString();
    value.forceValue = forceSpin_->siValue();
    value.elasticModulus = safeElasticModulus(elasticModulusSpin_->siValue());
    value.area = std::max(0.0, areaSpin_->siValue());
    value.density = std::max(0.0, densitySpin_->siValue());
    value.sectionLibraryKind = sectionLibraryKind_;
    value.sectionName = sectionName_;
    value.sectionParameters = sectionParameters_;
    value.stiffness = value.elasticModulus * value.area;
    value.initialStrain = initialStrainSpin_->value();
    value.restLength = value.initialStrain;
    value.rhoOverE = value.elasticModulus > 0.0 ? value.density / value.elasticModulus : 0.0;
    value.forceUnit = forceSpin_->unitId();
    value.elasticModulusUnit = elasticModulusSpin_->unitId();
    value.areaUnit = areaSpin_->unitId();
    value.restLengthUnit = QString();
    value.densityUnit = densitySpin_->unitId();
    value.overwriteAnalysisType = !batchMode_ || (analysisTypeCheck_ != nullptr && analysisTypeCheck_->isChecked());
    value.overwriteRole = !batchMode_ || (roleCheck_ != nullptr && roleCheck_->isChecked());
    value.overwriteForceValue = !batchMode_ || (forceCheck_ != nullptr && forceCheck_->isChecked());
    value.overwriteStiffness = !batchMode_
                               || (elasticModulusCheck_ != nullptr && elasticModulusCheck_->isChecked())
                               || (areaCheck_ != nullptr && areaCheck_->isChecked());
    value.overwriteInitialStrain = !batchMode_ || (initialStrainCheck_ != nullptr && initialStrainCheck_->isChecked());
    value.overwriteRestLength = value.overwriteInitialStrain;
    value.overwriteRhoOverE = !batchMode_ || (densityCheck_ != nullptr && densityCheck_->isChecked());
    value.overwriteElasticModulus = !batchMode_
                                    || (elasticModulusCheck_ != nullptr && elasticModulusCheck_->isChecked());
    value.overwriteArea = !batchMode_ || (areaCheck_ != nullptr && areaCheck_->isChecked());
    value.overwriteDensity = !batchMode_ || (densityCheck_ != nullptr && densityCheck_->isChecked());
    value.overwriteSection = !batchMode_ || (sectionCheck_ != nullptr && sectionCheck_->isChecked());
    return value;
}

void ElementCreationDialog::setDialogTitles(const QString& windowTitle, const QString& headline) {
    if (!windowTitle.trimmed().isEmpty()) {
        setWindowTitle(windowTitle);
    }
    if (titleLabel_ != nullptr && !headline.trimmed().isEmpty()) {
        titleLabel_->setText(headline);
    }
}

void ElementCreationDialog::updateUiState() {
    const int analysisType = typeCombo_->currentData().toInt();
    const bool prescribedForce = analysisType == 0;
    const bool applyType = !batchMode_ || (analysisTypeCheck_ != nullptr && analysisTypeCheck_->isChecked());
    const bool applyRole = !batchMode_ || (roleCheck_ != nullptr && roleCheck_->isChecked());
    const bool applyForce = !batchMode_ || (forceCheck_ != nullptr && forceCheck_->isChecked());
    const bool applyElasticModulus = !batchMode_ || (elasticModulusCheck_ != nullptr && elasticModulusCheck_->isChecked());
    const bool applyArea = !batchMode_ || (areaCheck_ != nullptr && areaCheck_->isChecked());
    const bool applyInitialStrain = !batchMode_ || (initialStrainCheck_ != nullptr && initialStrainCheck_->isChecked());
    const bool applyDensity = !batchMode_ || (densityCheck_ != nullptr && densityCheck_->isChecked());
    const bool applySection = !batchMode_ || (sectionCheck_ != nullptr && sectionCheck_->isChecked());

    typeCombo_->setEnabled(applyType);
    roleCombo_->setEnabled(applyRole);
    forceSpin_->setEnabled(applyForce && prescribedForce);
    elasticModulusSpin_->setEnabled(applyElasticModulus);
    areaSpin_->setEnabled(applyArea);
    initialStrainSpin_->setEnabled(applyInitialStrain && !prescribedForce);
    densitySpin_->setEnabled(applyDensity);
    if (sectionButton_ != nullptr) {
        sectionButton_->setEnabled(applySection);
    }
    if (sectionLabel_ != nullptr) {
        sectionLabel_->setEnabled(applySection);
    }
}

void ElementCreationDialog::chooseSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = sectionLibraryKind_;
    initial.sectionName = sectionName_;
    initial.sectionParameters = sectionParameters_;
    initial.elasticModulus = safeElasticModulus(elasticModulusSpin_->siValue());
    initial.area = std::max(0.0, areaSpin_->siValue());
    initial.density = std::max(0.0, densitySpin_->siValue());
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
    densitySpin_->setSiValue(selected.density, QStringLiteral("kg/m3"));
    if (batchMode_) {
        if (sectionCheck_ != nullptr) {
            sectionCheck_->setChecked(true);
        }
        if (elasticModulusCheck_ != nullptr) {
            elasticModulusCheck_->setChecked(true);
        }
        if (areaCheck_ != nullptr) {
            areaCheck_->setChecked(true);
        }
        if (densityCheck_ != nullptr) {
            densityCheck_->setChecked(true);
        }
    }
    updateSectionLabel();
    updateUiState();
}

void ElementCreationDialog::updateSectionLabel() {
    if (sectionLabel_ == nullptr) {
        return;
    }
    const QString label = gt::sections::sectionShapeLabel(sectionLibraryKind_);
    sectionLabel_->setText(label.isEmpty() ? QCoreApplication::translate("CGCS", "未选择截面") : label);
}
