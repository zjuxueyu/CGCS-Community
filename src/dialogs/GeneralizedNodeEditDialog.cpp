#include "dialogs/GeneralizedNodeEditDialog.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QFormLayout>
#include <QLabel>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

GeneralizedNodeEditDialog::GeneralizedNodeEditDialog(const QString& nodeName,
                                                     float currentMass,
                                                     double currentDensity,
                                                     QWidget* parent,
                                                     bool batchMode)
    : QDialog(parent),
      batchMode_(batchMode) {
    setWindowTitle(batchMode_ ? QStringLiteral("Batch Edit Nodes")
                              : QStringLiteral("Edit Node"));
    setModal(true);
    resize(gt::ui::dps(380, 280));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    titleLabel_ = new QLabel(batchMode_
                                 ? QStringLiteral("Batch Edit %1").arg(nodeName)
                                 : QStringLiteral("Edit \"%1\"").arg(nodeName),
                             this);
    QFont titleFont = titleLabel_->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel_->setFont(titleFont);
    titleLabel_->setWordWrap(true);
    rootLayout->addWidget(titleLabel_);

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(12);
    formLayout->setVerticalSpacing(8);

    modeCombo_ = new QComboBox(this);
    modeCombo_->addItem(QStringLiteral("Rotate"), static_cast<int>(EditMode::Rotate));
    modeCombo_->addItem(QStringLiteral("Scale"), static_cast<int>(EditMode::Scale));
    modeCombo_->addItem(QStringLiteral("Mass"), static_cast<int>(EditMode::Mass));
    modeCombo_->addItem(QStringLiteral("Density"), static_cast<int>(EditMode::Density));
    formLayout->addRow(QStringLiteral("Mode"), modeCombo_);

    axisCombo_ = new QComboBox(this);
    axisCombo_->addItem(QStringLiteral("X"), QStringLiteral("X"));
    axisCombo_->addItem(QStringLiteral("Y"), QStringLiteral("Y"));
    axisCombo_->addItem(QStringLiteral("Z"), QStringLiteral("Z"));
    formLayout->addRow(QStringLiteral("Axis"), axisCombo_);

    angleSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    angleSpin_->setRange(-3600.0, 3600.0);
    angleSpin_->setDecimals(4);
    angleSpin_->setSingleStep(5.0);
    angleSpin_->setValue(30.0);
    formLayout->addRow(QStringLiteral("Angle (deg)"), angleSpin_);

    directionCombo_ = new QComboBox(this);
    directionCombo_->addItem(QStringLiteral("Global"), QStringLiteral("Global"));
    directionCombo_->addItem(QStringLiteral("X"), QStringLiteral("X"));
    directionCombo_->addItem(QStringLiteral("Y"), QStringLiteral("Y"));
    directionCombo_->addItem(QStringLiteral("Z"), QStringLiteral("Z"));
    formLayout->addRow(QStringLiteral("Direction"), directionCombo_);

    scaleSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    scaleSpin_->setRange(1.0e-6, 1.0e6);
    scaleSpin_->setDecimals(6);
    scaleSpin_->setSingleStep(0.1);
    scaleSpin_->setValue(1.2);
    formLayout->addRow(QStringLiteral("Scale"), scaleSpin_);

    massSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Mass, this);
    massSpin_->setRange(0.0, 1.0e12);
    massSpin_->setDecimals(6);
    massSpin_->setSiValue(currentMass);
    formLayout->addRow(QStringLiteral("Mass"), massSpin_);

    densitySpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, this);
    densitySpin_->setRange(0.0, 1.0e12);
    densitySpin_->setDecimals(6);
    densitySpin_->setSiValue(currentDensity, QStringLiteral("kg/m3"));
    formLayout->addRow(QStringLiteral("Density"), densitySpin_);

    rootLayout->addLayout(formLayout);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    connect(modeCombo_, &QComboBox::currentIndexChanged, this, [this]() { updateUiState(); });
    updateUiState();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(380, 280));
}

GeneralizedNodeEditDialog::Result GeneralizedNodeEditDialog::result() const {
    Result value;
    value.mode = static_cast<EditMode>(modeCombo_->currentData().toInt());
    value.axisName = axisCombo_->currentData().toString();
    value.directionName = directionCombo_->currentData().toString();
    value.angleDeg = angleSpin_->value();
    value.scaleFactor = scaleSpin_->value();
    value.massValue = massSpin_->siValue();
    value.densityValue = densitySpin_->siValue();
    return value;
}

void GeneralizedNodeEditDialog::setDialogTitles(const QString& windowTitle,
                                                const QString& headline,
                                                const QString& hint) {
    Q_UNUSED(hint);
    if (!windowTitle.trimmed().isEmpty()) {
        setWindowTitle(windowTitle);
    }
    if (titleLabel_ != nullptr && !headline.trimmed().isEmpty()) {
        titleLabel_->setText(headline);
    }
}

void GeneralizedNodeEditDialog::updateUiState() {
    const EditMode mode = static_cast<EditMode>(modeCombo_->currentData().toInt());
    const bool rotateMode = mode == EditMode::Rotate;
    const bool scaleMode = mode == EditMode::Scale;
    const bool massMode = mode == EditMode::Mass;
    const bool densityMode = mode == EditMode::Density;

    axisCombo_->setEnabled(rotateMode);
    angleSpin_->setEnabled(rotateMode);
    directionCombo_->setEnabled(scaleMode);
    scaleSpin_->setEnabled(scaleMode);
    massSpin_->setEnabled(massMode);
    densitySpin_->setEnabled(densityMode);
}
