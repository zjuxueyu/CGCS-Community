#include "dialogs/ForceFindingTaskDialog.h"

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

ForceFindingTaskDialog::ForceFindingTaskDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QStringLiteral("Self-Stress Task"));
    setModal(true);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(16, 16, 16, 16);
    rootLayout->setSpacing(10);

    auto* titleLabel = new QLabel(QStringLiteral("Self-Stress Task"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(12);
    formLayout->setVerticalSpacing(8);

    taskNameEdit_ = new QLineEdit(QStringLiteral("Self-stress"), this);
    formLayout->addRow(QStringLiteral("Task name"), taskNameEdit_);

    singularToleranceSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    singularToleranceSpin_->setRange(1.0e-12, 1.0);
    singularToleranceSpin_->setDecimals(12);
    singularToleranceSpin_->setSingleStep(1.0e-6);
    singularToleranceSpin_->setValue(1.0e-6);
    formLayout->addRow(QStringLiteral("Singular tolerance"), singularToleranceSpin_);

    normalizationCombo_ = new QComboBox(this);
    normalizationCombo_->addItem(QStringLiteral("Max abs"), QStringLiteral("max_abs"));
    normalizationCombo_->addItem(QStringLiteral("Norm 2"), QStringLiteral("norm2"));
    formLayout->addRow(QStringLiteral("Mode normalization"), normalizationCombo_);

    useElementGroupsCheck_ = new QCheckBox(QStringLiteral("Use element groups"), this);
    formLayout->addRow(QStringLiteral("Grouping"), useElementGroupsCheck_);

    precisionDigitsSpin_ = new QSpinBox(this);
    precisionDigitsSpin_->setRange(1, 16);
    precisionDigitsSpin_->setValue(8);
    formLayout->addRow(QStringLiteral("Precision digits"), precisionDigitsSpin_);

    rootLayout->addLayout(formLayout);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(420, 316));
}

void ForceFindingTaskDialog::setTaskName(const QString& taskName) {
    if (taskNameEdit_ != nullptr) {
        taskNameEdit_->setText(taskName.trimmed().isEmpty()
                                   ? QStringLiteral("Self-stress")
                                   : taskName);
    }
}

QString ForceFindingTaskDialog::taskName() const {
    return taskNameEdit_ != nullptr ? taskNameEdit_->text().trimmed() : QString();
}

void ForceFindingTaskDialog::setOptions(const gt::analysis::ForceFindingOptions& options) {
    options_ = options;
    singularToleranceSpin_->setValue(options.singularTolerance > 0.0 ? options.singularTolerance : 1.0e-6);
    const QString normalizedMode = options.modeNormalization.trimmed().toLower();
    int comboIndex = normalizationCombo_->findData(normalizedMode);
    if (comboIndex < 0) {
        comboIndex = normalizationCombo_->findData(QStringLiteral("max_abs"));
    }
    normalizationCombo_->setCurrentIndex(comboIndex >= 0 ? comboIndex : 0);
    if (useElementGroupsCheck_ != nullptr) {
        useElementGroupsCheck_->setChecked(options.useElementGroups);
    }
    if (precisionDigitsSpin_ != nullptr) {
        precisionDigitsSpin_->setValue(std::max(1, options.precisionDigits));
    }
}

gt::analysis::ForceFindingOptions ForceFindingTaskDialog::options() const {
    gt::analysis::ForceFindingOptions value = options_;
    value.singularTolerance = singularToleranceSpin_->value();
    value.modeNormalization = normalizationCombo_->currentData().toString();
    if (useElementGroupsCheck_ != nullptr) {
        value.useElementGroups = useElementGroupsCheck_->isChecked();
    }
    if (precisionDigitsSpin_ != nullptr) {
        value.precisionDigits = precisionDigitsSpin_->value();
    }
    return value;
}
