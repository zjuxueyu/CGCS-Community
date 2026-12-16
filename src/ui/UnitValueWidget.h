#pragma once

#include <QWidget>

#include "units/UnitSystem.h"

class QComboBox;
class QDoubleSpinBox;

namespace gt::ui {

class UnitValueWidget : public QWidget {
    Q_OBJECT

public:
    explicit UnitValueWidget(gt::units::Quantity quantity, QWidget* parent = nullptr);

    QDoubleSpinBox* spinBox() const noexcept { return spin_ ; }
    QComboBox* unitComboBox() const noexcept { return unitCombo_; }

    void setRange(double minimum, double maximum);
    void setDecimals(int decimals);
    void setSingleStep(double step);
    void setSiValue(double siValue, const QString& preferredUnitId = QString());
    double siValue() const;
    double displayValue() const;
    QString unitId() const;
    void setUnitId(const QString& unitId, bool preservePhysicalValue = true);
    void setQuantity(gt::units::Quantity quantity, double siValue = 0.0);

signals:
    void valueChanged(double siValue);

private:
    void populateUnits();

    gt::units::Quantity quantity_;
    QDoubleSpinBox* spin_ = nullptr;
    QComboBox* unitCombo_ = nullptr;
};

} // namespace gt::ui
