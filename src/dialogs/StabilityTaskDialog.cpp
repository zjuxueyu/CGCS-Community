#include <QCoreApplication>
#include "dialogs/StabilityTaskDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFont>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QSpinBox>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

StabilityTaskDialog::StabilityTaskDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QStringLiteral("Stability Analysis"));
    setModal(true);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(16, 16, 16, 16);
    rootLayout->setSpacing(10);

    auto* titleLabel = new QLabel(QStringLiteral("Stability Analysis Task"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(12);
    formLayout->setVerticalSpacing(8);

    nameEdit_ = new QLineEdit(this);
    formLayout->addRow(QStringLiteral("Task name"), nameEdit_);

    differenceStepSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    differenceStepSpin_->setRange(1.0e-12, 1.0);
    differenceStepSpin_->setDecimals(12);
    differenceStepSpin_->setSingleStep(1.0e-7);
    differenceStepSpin_->setValue(1.0e-7);
    formLayout->addRow(QStringLiteral("Difference step"), differenceStepSpin_);

    eigenToleranceSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    eigenToleranceSpin_->setRange(1.0e-12, 1.0);
    eigenToleranceSpin_->setDecimals(12);
    eigenToleranceSpin_->setSingleStep(1.0e-6);
    eigenToleranceSpin_->setValue(1.0e-6);
    formLayout->addRow(QStringLiteral("Eigen tolerance"), eigenToleranceSpin_);

    eigenCountSpin_ = new QSpinBox(this);
    eigenCountSpin_->setRange(1, 999);
    eigenCountSpin_->setValue(10);
    formLayout->addRow(QStringLiteral("Eigenvalue count"), eigenCountSpin_);

    eigenSolverCombo_ = new QComboBox(this);
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "Dense 全特征值"), QStringLiteral("dense"));
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "Sparse LOBPCG 最低阶"), QStringLiteral("lobpcg"));
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "Sparse Spectra 最低阶"), QStringLiteral("spectra"));
    formLayout->addRow(QStringLiteral("Eigen solver"), eigenSolverCombo_);

    maxEigenIterationsSpin_ = new QSpinBox(this);
    maxEigenIterationsSpin_->setRange(1, 10000);
    maxEigenIterationsSpin_->setValue(200);
    formLayout->addRow(QStringLiteral("LOBPCG max iterations"), maxEigenIterationsSpin_);

    eigenResidualToleranceSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    eigenResidualToleranceSpin_->setRange(1.0e-14, 1.0);
    eigenResidualToleranceSpin_->setDecimals(14);
    eigenResidualToleranceSpin_->setSingleStep(1.0e-8);
    eigenResidualToleranceSpin_->setValue(1.0e-8);
    formLayout->addRow(QStringLiteral("LOBPCG residual tolerance"), eigenResidualToleranceSpin_);

    rootLayout->addLayout(formLayout);

    jacobiPreconditionerCheck_ = new QCheckBox(QStringLiteral("LOBPCG Jacobi preconditioner"), this);
    jacobiPreconditionerCheck_->setChecked(true);
    rootLayout->addWidget(jacobiPreconditionerCheck_);

    fallbackDenseCheck_ = new QCheckBox(QStringLiteral("Fallback to dense if LOBPCG does not converge"), this);
    fallbackDenseCheck_->setChecked(true);
    rootLayout->addWidget(fallbackDenseCheck_);

    zeroLagrangeCheck_ = new QCheckBox(QStringLiteral("Zero Lagrange multipliers"), this);
    zeroLagrangeCheck_->setChecked(false);
    rootLayout->addWidget(zeroLagrangeCheck_);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(440, 320));
}

void StabilityTaskDialog::setTaskName(const QString& taskName) {
    if (nameEdit_ != nullptr) {
        nameEdit_->setText(taskName);
    }
}

QString StabilityTaskDialog::taskName() const {
    return nameEdit_ != nullptr ? nameEdit_->text().trimmed() : QString();
}

void StabilityTaskDialog::setOptions(const gt::analysis::StabilityAnalysisOptions& options) {
    options_ = options;
    differenceStepSpin_->setValue(options.stabilityDifferenceStep > 0.0 ? options.stabilityDifferenceStep : 1.0e-7);
    eigenToleranceSpin_->setValue(options.eigenvalueTolerance > 0.0 ? options.eigenvalueTolerance : 1.0e-6);
    eigenCountSpin_->setValue(std::max(1, options.eigenvalueCount));
    if (eigenSolverCombo_ != nullptr) {
        const int idx = eigenSolverCombo_->findData(options.eigenSolver.trimmed().toLower());
        eigenSolverCombo_->setCurrentIndex(idx >= 0 ? idx : 0);
    }
    if (maxEigenIterationsSpin_ != nullptr) {
        maxEigenIterationsSpin_->setValue(std::max(1, options.maxEigenIterations));
    }
    if (eigenResidualToleranceSpin_ != nullptr) {
        eigenResidualToleranceSpin_->setValue(options.eigenResidualTolerance > 0.0
                                                  ? options.eigenResidualTolerance
                                                  : 1.0e-8);
    }
    if (jacobiPreconditionerCheck_ != nullptr) {
        jacobiPreconditionerCheck_->setChecked(options.useEigenJacobiPreconditioner);
    }
    if (fallbackDenseCheck_ != nullptr) {
        fallbackDenseCheck_->setChecked(options.fallbackToDenseEigenSolver);
    }
    if (zeroLagrangeCheck_ != nullptr) {
        zeroLagrangeCheck_->setChecked(options.forceZeroLagrangeMultipliers);
    }
}

gt::analysis::StabilityAnalysisOptions StabilityTaskDialog::options() const {
    gt::analysis::StabilityAnalysisOptions value = options_;
    value.stabilityDifferenceStep = differenceStepSpin_->value();
    value.eigenvalueTolerance = eigenToleranceSpin_->value();
    value.eigenvalueCount = eigenCountSpin_->value();
    value.eigenSolver = QStringLiteral("spectra");
    if (eigenSolverCombo_ != nullptr) {
        const QString selectedSolver = eigenSolverCombo_->currentData().toString();
        if (!selectedSolver.trimmed().isEmpty()) {
            value.eigenSolver = selectedSolver.trimmed().toLower();
        }
    }
    value.maxEigenIterations = maxEigenIterationsSpin_ != nullptr
                                   ? maxEigenIterationsSpin_->value()
                                   : 200;
    value.eigenResidualTolerance = eigenResidualToleranceSpin_ != nullptr
                                       ? eigenResidualToleranceSpin_->value()
                                       : 1.0e-8;
    value.useEigenJacobiPreconditioner =
        jacobiPreconditionerCheck_ == nullptr || jacobiPreconditionerCheck_->isChecked();
    value.fallbackToDenseEigenSolver =
        fallbackDenseCheck_ == nullptr || fallbackDenseCheck_->isChecked();
    value.forceZeroLagrangeMultipliers =
        zeroLagrangeCheck_ != nullptr && zeroLagrangeCheck_->isChecked();
    return value;
}
