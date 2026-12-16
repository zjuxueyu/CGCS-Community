#pragma once

#include <QWidget>

#include <vector>

#include "analysis/StructuralOptimizationService.h"

class QLabel;
class QTableWidget;
class StructuralOptimizationCurveCanvas;

// Progress of a 工程结构优化 run: variable values per step, the score per
// trial and the convergence of the solve in progress.
class StructuralOptimizationMonitorPanel : public QWidget {
    Q_OBJECT

public:
    explicit StructuralOptimizationMonitorPanel(QWidget* parent = nullptr);

    void resetMonitor();
    void applySnapshot(const gt::analysis::StructuralOptimizationService::MonitorSnapshot& snapshot);
    // A saved run: the score curve and the last summary, no variable history.
    void showIterations(const std::vector<gt::analysis::StructuralOptimizationService::Iteration>& iterations);

private:
    void appendVariablesStep(const QString& stepLabel,
                             const std::vector<gt::analysis::StructuralOptimizationService::MonitorVariable>& variables);
    QString snapshotStepLabel(const gt::analysis::StructuralOptimizationService::MonitorSnapshot& snapshot) const;

    QLabel* summaryLabel_ = nullptr;
    QTableWidget* variablesTable_ = nullptr;
    StructuralOptimizationCurveCanvas* objectiveCanvas_ = nullptr;
    StructuralOptimizationCurveCanvas* convergenceCanvas_ = nullptr;
    int variableHistoryRow_ = 0;
};
