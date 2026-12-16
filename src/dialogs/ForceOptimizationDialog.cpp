#include "dialogs/ForceOptimizationDialog.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QFont>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

ForceOptimizationDialog::ForceOptimizationDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QStringLiteral("Force Optimization"));
    setModal(true);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(16, 16, 16, 16);
    rootLayout->setSpacing(10);

    auto* titleLabel = new QLabel(QStringLiteral("Force Optimization"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(12);
    formLayout->setVerticalSpacing(8);

    taskNameEdit_ = new QLineEdit(QStringLiteral("Force opt"), this);
    formLayout->addRow(QStringLiteral("Task name"), taskNameEdit_);

    baseTaskLabel_ = new QLabel(QStringLiteral("Selected self-stress task"), this);
    baseTaskLabel_->setWordWrap(true);
    formLayout->addRow(QStringLiteral("Base task"), baseTaskLabel_);

    targetForceSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    targetForceSpin_->setRange(1.0e-12, 1.0e12);
    targetForceSpin_->setDecimals(10);
    targetForceSpin_->setSingleStep(10.0);
    targetForceSpin_->setValue(100.0);
    formLayout->addRow(QStringLiteral("Target max |element force|"), targetForceSpin_);

    constraintWeightSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    constraintWeightSpin_->setRange(0.0, 1.0e12);
    constraintWeightSpin_->setDecimals(10);
    constraintWeightSpin_->setSingleStep(0.1);
    constraintWeightSpin_->setValue(0.0);
    formLayout->addRow(QStringLiteral("Constraint force weight"), constraintWeightSpin_);

    regularizationWeightSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    regularizationWeightSpin_->setRange(0.0, 1.0);
    regularizationWeightSpin_->setDecimals(12);
    regularizationWeightSpin_->setSingleStep(1.0e-8);
    regularizationWeightSpin_->setValue(1.0e-8);
    formLayout->addRow(QStringLiteral("Regularization weight"), regularizationWeightSpin_);

    biasWeightSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    biasWeightSpin_->setRange(0.0, 1.0e6);
    biasWeightSpin_->setDecimals(8);
    biasWeightSpin_->setSingleStep(0.1);
    biasWeightSpin_->setValue(1.0);
    formLayout->addRow(QStringLiteral("Positive-force bias"), biasWeightSpin_);

    rootLayout->addLayout(formLayout);

    updateInitialLengthsCheck_ =
        new QCheckBox(QStringLiteral("Update initial lengths"), this);
    updateInitialLengthsCheck_->setChecked(true);
    rootLayout->addWidget(updateInitialLengthsCheck_);

    updateType0ForceValuesCheck_ =
        new QCheckBox(QStringLiteral("Write type 0 forces"), this);
    updateType0ForceValuesCheck_->setChecked(true);
    rootLayout->addWidget(updateType0ForceValuesCheck_);

    updateDisplayRoleCheck_ =
        new QCheckBox(QStringLiteral("Update role from force sign"), this);
    rootLayout->addWidget(updateDisplayRoleCheck_);

    writeSolutionGuessCheck_ =
        new QCheckBox(QStringLiteral("Write solution guess"), this);
    writeSolutionGuessCheck_->setChecked(true);
    rootLayout->addWidget(writeSolutionGuessCheck_);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(500, 430));
}

void ForceOptimizationDialog::setTaskName(const QString& taskName) {
    if (taskNameEdit_ != nullptr) {
        taskNameEdit_->setText(taskName.trimmed().isEmpty()
                                   ? QStringLiteral("Force opt")
                                   : taskName);
    }
}

QString ForceOptimizationDialog::taskName() const {
    return taskNameEdit_ != nullptr ? taskNameEdit_->text().trimmed() : QString();
}

void ForceOptimizationDialog::setBaseTaskName(const QString& taskName) {
    if (baseTaskLabel_ != nullptr) {
        baseTaskLabel_->setText(taskName.trimmed().isEmpty()
                                    ? QStringLiteral("Selected self-stress task")
                                    : taskName);
    }
}

void ForceOptimizationDialog::setOptions(const gt::analysis::SelfStressOptimizationOptions& options) {
    options_ = options;
    targetForceSpin_->setValue(options.targetElementForce > 0.0 ? options.targetElementForce : 100.0);
    constraintWeightSpin_->setValue(std::max(0.0, options.constraintForceWeight));
    regularizationWeightSpin_->setValue(std::max(0.0, options.regularizationWeight));
    biasWeightSpin_->setValue(std::max(0.0, options.positiveForceBiasWeight));
    updateInitialLengthsCheck_->setChecked(options.updateInitialLengths);
    updateType0ForceValuesCheck_->setChecked(options.updateType0ForceValues);
    updateDisplayRoleCheck_->setChecked(options.updateDisplayRoleFromForceSign);
    writeSolutionGuessCheck_->setChecked(options.writeSolutionGuess);
}

gt::analysis::SelfStressOptimizationOptions ForceOptimizationDialog::options() const {
    gt::analysis::SelfStressOptimizationOptions value = options_;
    value.targetElementForce = targetForceSpin_->value();
    value.constraintForceWeight = constraintWeightSpin_->value();
    value.regularizationWeight = regularizationWeightSpin_->value();
    value.positiveForceBiasWeight = biasWeightSpin_->value();
    value.updateInitialLengths = updateInitialLengthsCheck_->isChecked();
    value.updateType0ForceValues = updateType0ForceValuesCheck_->isChecked();
    value.updateDisplayRoleFromForceSign = updateDisplayRoleCheck_->isChecked();
    value.writeSolutionGuess = writeSolutionGuessCheck_->isChecked();
    return value;
}
