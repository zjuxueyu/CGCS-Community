#include "dialogs/SubnodeEditDialog.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

SubnodeEditDialog::SubnodeEditDialog(const QString& initialName,
                                     const QVector3D& initialCoord,
                                     bool initialActive,
                                     QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QStringLiteral("Edit Subnode"));
    setModal(true);
    resize(gt::ui::dps(360, 280));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* titleLabel = new QLabel(QStringLiteral("Edit Subnode"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(gt::ui::dp(12));
    formLayout->setVerticalSpacing(gt::ui::dp(8));

    nameEdit_ = new QLineEdit(this);
    nameEdit_->setText(initialName);
    formLayout->addRow(QStringLiteral("Name"), nameEdit_);

    xSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, this);
    ySpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, this);
    zSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, this);
    for (gt::ui::UnitValueWidget* spin : {xSpin_, ySpin_, zSpin_}) {
        spin->setRange(-1.0e9, 1.0e9);
        spin->setDecimals(6);
    }
    xSpin_->setSiValue(initialCoord.x());
    ySpin_->setSiValue(initialCoord.y());
    zSpin_->setSiValue(initialCoord.z());
    formLayout->addRow(QStringLiteral("X"), xSpin_);
    formLayout->addRow(QStringLiteral("Y"), ySpin_);
    formLayout->addRow(QStringLiteral("Z"), zSpin_);

    activeCheck_ = new QCheckBox(QStringLiteral("Active"), this);
    activeCheck_->setChecked(initialActive);
    formLayout->addRow(QStringLiteral("Status"), activeCheck_);
    rootLayout->addLayout(formLayout);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(360, 280));
}

SubnodeEditDialog::Result SubnodeEditDialog::result() const {
    Result value;
    value.name = nameEdit_->text().trimmed();
    value.coord = QVector3D(static_cast<float>(xSpin_->siValue()),
                            static_cast<float>(ySpin_->siValue()),
                            static_cast<float>(zSpin_->siValue()));
    value.active = activeCheck_->isChecked();
    return value;
}
