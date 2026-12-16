#include "ui/UnitValueWidget.h"

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QHBoxLayout>
#include <QSignalBlocker>

#include "ui/UiHelpers.h"

namespace gt::ui {

UnitValueWidget::UnitValueWidget(gt::units::Quantity quantity, QWidget* parent)
    : QWidget(parent)
    , quantity_(quantity) {
    auto* layout = new QHBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(6);

    spin_ = new SmartDoubleSpinBox(this);
    unitCombo_ = new QComboBox(this);
    populateUnits();

    layout->addWidget(spin_, 1);
    layout->addWidget(unitCombo_, 0);

    connect(spin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this]() {
        emit valueChanged(siValue());
    });
    connect(unitCombo_, &QComboBox::currentIndexChanged, this, [this](int previousIndex) {
        Q_UNUSED(previousIndex);
        const double currentDisplay = displayValue();
        const QString previousUnitId = unitCombo_->property("gt_previous_unit_id").toString();
        const double currentSi = gt::units::toSi(quantity_,
                                                 currentDisplay,
                                                 previousUnitId.trimmed().isEmpty()
                                                     ? gt::units::defaultUnitId(quantity_)
                                                     : previousUnitId);
        setSiValue(currentSi, unitId());
        unitCombo_->setProperty("gt_previous_unit_id", unitId());
        emit valueChanged(currentSi);
    });
}

void UnitValueWidget::setRange(double minimum, double maximum) {
    if (spin_ != nullptr) {
        spin_->setRange(minimum, maximum);
    }
}

void UnitValueWidget::setDecimals(int decimals) {
    if (spin_ != nullptr) {
        spin_->setDecimals(decimals);
    }
}

void UnitValueWidget::setSingleStep(double step) {
    if (spin_ != nullptr) {
        spin_->setSingleStep(step);
    }
}

void UnitValueWidget::setSiValue(double siValue, const QString& preferredUnitId) {
    if (!preferredUnitId.trimmed().isEmpty()) {
        setUnitId(preferredUnitId, false);
    }
    if (spin_ == nullptr) {
        return;
    }
    const QSignalBlocker blockSpin(spin_);
    spin_->setValue(gt::units::fromSi(quantity_, siValue, unitId()));
}

double UnitValueWidget::siValue() const {
    return gt::units::toSi(quantity_, displayValue(), unitId());
}

double UnitValueWidget::displayValue() const {
    return spin_ != nullptr ? spin_->value() : 0.0;
}

QString UnitValueWidget::unitId() const {
    return unitCombo_ != nullptr
               ? gt::units::normalizedUnitId(quantity_, unitCombo_->currentData().toString())
               : gt::units::defaultUnitId(quantity_);
}

void UnitValueWidget::setUnitId(const QString& unitId, bool preservePhysicalValue) {
    if (unitCombo_ == nullptr) {
        return;
    }
    const double currentSi = preservePhysicalValue ? siValue() : 0.0;
    const QString normalized = gt::units::normalizedUnitId(quantity_, unitId);
    const int index = unitCombo_->findData(normalized);
    if (index >= 0 && index != unitCombo_->currentIndex()) {
        const QSignalBlocker blockCombo(unitCombo_);
        unitCombo_->setCurrentIndex(index);
    }
    unitCombo_->setProperty("gt_previous_unit_id", normalized);
    if (preservePhysicalValue) {
        setSiValue(currentSi, QString());
    }
}

void UnitValueWidget::setQuantity(gt::units::Quantity quantity, double siValue) {
    quantity_ = quantity;
    populateUnits();
    setSiValue(siValue);
}

void UnitValueWidget::populateUnits() {
    if (unitCombo_ == nullptr) {
        return;
    }
    unitCombo_->clear();
    for (const gt::units::UnitDef& unit : gt::units::unitsFor(quantity_)) {
        unitCombo_->addItem(unit.label, unit.id);
    }
    unitCombo_->setProperty("gt_previous_unit_id", unitId());
}

} // namespace gt::ui
