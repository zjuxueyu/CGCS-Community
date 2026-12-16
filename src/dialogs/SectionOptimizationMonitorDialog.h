#pragma once

#include <QDialog>

#include "analysis/SectionOptimizationService.h"

class QLabel;
class QPushButton;
class QCloseEvent;
class QTableWidget;
class SectionOptimizationConvergenceCanvas;
class SectionOptimizationMassCanvas;
class SectionOptimizationStressCanvas;

class SectionOptimizationMonitorDialog : public QDialog {
    Q_OBJECT

public:
    explicit SectionOptimizationMonitorDialog(QWidget* parent = nullptr);

    void resetMonitor();
    void applySnapshot(const gt::analysis::SectionOptimizationService::MonitorSnapshot& snapshot);
    void setFinished(bool ok, const QString& message);
    // 最终截面验算结果：更新摘要并启用“验算报告”按钮。
    void setDesignReport(const gt::analysis::SectionOptimizationService::Result& result);
    void setTaskRunning(bool running);
    bool stopRequested() const noexcept;
    void clearStopRequested();

signals:
    void stopRequestedByUser();

protected:
    void closeEvent(QCloseEvent* event) override;

private:
    void updateStatsTable(const gt::analysis::SectionOptimizationService::MonitorIterationStats& stats);
    void updateActionButton();
    void requestStop();
    void showDesignReport();
    void exportDesignReportCsv(QWidget* parent);

    QLabel* statusLabel_ = nullptr;
    QLabel* summaryLabel_ = nullptr;
    SectionOptimizationStressCanvas* stressCanvas_ = nullptr;
    SectionOptimizationConvergenceCanvas* convergenceCanvas_ = nullptr;
    SectionOptimizationMassCanvas* massCanvas_ = nullptr;
    QTableWidget* processTable_ = nullptr;
    QPushButton* actionButton_ = nullptr;
    QPushButton* reportButton_ = nullptr;
    std::vector<gt::analysis::SectionOptimizationService::MemberDesignCheck> designChecks_;
    QString designSummary_;
    bool taskRunning_ = false;
    bool stopRequested_ = false;
};
