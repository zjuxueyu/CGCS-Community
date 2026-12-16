#pragma once

#include <QDialog>

#include "analysis/ForceFindingTypes.h"

class QComboBox;
class QCheckBox;
class QLabel;
class QLineEdit;
class QSpinBox;

namespace gt::ui {
class SmartDoubleSpinBox;
}

class ForceFindingTaskDialog : public QDialog {
    Q_OBJECT

public:
    explicit ForceFindingTaskDialog(QWidget* parent = nullptr);

    void setTaskName(const QString& taskName);
    QString taskName() const;
    void setOptions(const gt::analysis::ForceFindingOptions& options);
    gt::analysis::ForceFindingOptions options() const;

private:
    gt::analysis::ForceFindingOptions options_;

    QLineEdit* taskNameEdit_ = nullptr;
    gt::ui::SmartDoubleSpinBox* singularToleranceSpin_ = nullptr;
    QComboBox* normalizationCombo_ = nullptr;
    QCheckBox* useElementGroupsCheck_ = nullptr;
    QSpinBox* precisionDigitsSpin_ = nullptr;
};
