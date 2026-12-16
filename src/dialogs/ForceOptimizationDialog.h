#pragma once

#include <QDialog>

#include "analysis/SelfStressOptimizationService.h"

class QCheckBox;
class QLabel;
class QLineEdit;

namespace gt::ui {
class SmartDoubleSpinBox;
}

class ForceOptimizationDialog : public QDialog {
    Q_OBJECT

public:
    explicit ForceOptimizationDialog(QWidget* parent = nullptr);

    void setTaskName(const QString& taskName);
    QString taskName() const;
    void setBaseTaskName(const QString& taskName);
    void setOptions(const gt::analysis::SelfStressOptimizationOptions& options);
    gt::analysis::SelfStressOptimizationOptions options() const;

private:
    gt::analysis::SelfStressOptimizationOptions options_;

    QLineEdit* taskNameEdit_ = nullptr;
    QLabel* baseTaskLabel_ = nullptr;
    gt::ui::SmartDoubleSpinBox* targetForceSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* constraintWeightSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* regularizationWeightSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* biasWeightSpin_ = nullptr;
    QCheckBox* updateInitialLengthsCheck_ = nullptr;
    QCheckBox* updateType0ForceValuesCheck_ = nullptr;
    QCheckBox* updateDisplayRoleCheck_ = nullptr;
    QCheckBox* writeSolutionGuessCheck_ = nullptr;
};
