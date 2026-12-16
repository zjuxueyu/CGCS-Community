#pragma once

#include <QDialog>

#include "analysis/StabilityAnalysisService.h"

class QLabel;
class QLineEdit;
class QCheckBox;
class QComboBox;

namespace gt::ui {
class SmartDoubleSpinBox;
}

class QSpinBox;

class StabilityTaskDialog : public QDialog {
    Q_OBJECT

public:
    explicit StabilityTaskDialog(QWidget* parent = nullptr);

    void setTaskName(const QString& taskName);
    QString taskName() const;
    void setOptions(const gt::analysis::StabilityAnalysisOptions& options);
    gt::analysis::StabilityAnalysisOptions options() const;

private:
    gt::analysis::StabilityAnalysisOptions options_;

    QLineEdit* nameEdit_ = nullptr;
    gt::ui::SmartDoubleSpinBox* differenceStepSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* eigenToleranceSpin_ = nullptr;
    QSpinBox* eigenCountSpin_ = nullptr;
    QComboBox* eigenSolverCombo_ = nullptr;
    QSpinBox* maxEigenIterationsSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* eigenResidualToleranceSpin_ = nullptr;
    QCheckBox* jacobiPreconditionerCheck_ = nullptr;
    QCheckBox* fallbackDenseCheck_ = nullptr;
    QCheckBox* zeroLagrangeCheck_ = nullptr;
};
