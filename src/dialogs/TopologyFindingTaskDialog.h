#pragma once

#include <QDialog>

#include "design/ParameterDesignWorkflow.h"

class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;

namespace gt::ui {
class SmartDoubleSpinBox;
}

// Topology finding settings: the parameters that shape the result in the dialog itself, the
// search and tolerance internals in an "advanced" sub-dialog.
class TopologyFindingTaskDialog : public QDialog {
    Q_OBJECT

public:
    explicit TopologyFindingTaskDialog(QWidget* parent = nullptr);

    void setTask(const gt::design::ParameterDesignTask& task);
    gt::design::ParameterDesignTask resultTask() const;

private:
    void openAdvancedSettings();
    void updateAdvancedSummary();
    // Weights only matter (and are editable) when several MILP objectives are selected; at
    // least one objective stays selected.
    void updateObjectiveWidgets(QCheckBox* changed);

    gt::design::ParameterDesignTask task_;
    // All options; the main dialog's widgets override their fields in resultTask(), the
    // advanced sub-dialog edits the rest in place.
    gt::analysis::TopologyFindingOptions options_;

    QLineEdit* nameEdit_ = nullptr;
    gt::ui::SmartDoubleSpinBox* candidateEaSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* targetForceSpin_ = nullptr;
    QCheckBox* keepStrutsCheck_ = nullptr;
    QCheckBox* keepCablesCheck_ = nullptr;
    QCheckBox* supportReactionsCheck_ = nullptr;
    QCheckBox* allowStrutsCheck_ = nullptr;
    QLabel* strutCostLabel_ = nullptr;
    gt::ui::SmartDoubleSpinBox* strutCostSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* maxForceRatioSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* stabilityMarginSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* lengthPenaltySpin_ = nullptr;
    QComboBox* symmetryCombo_ = nullptr;
    gt::ui::SmartDoubleSpinBox* perAnchorSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* mipTimeSpin_ = nullptr;
    QCheckBox* objectiveCostCheck_ = nullptr;
    QCheckBox* objectiveForceCheck_ = nullptr;
    QCheckBox* objectiveDirectionCheck_ = nullptr;
    gt::ui::SmartDoubleSpinBox* objectiveCostWeightSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* objectiveForceWeightSpin_ = nullptr;
    gt::ui::SmartDoubleSpinBox* objectiveDirectionWeightSpin_ = nullptr;
    QLabel* advancedSummaryLabel_ = nullptr;
};
