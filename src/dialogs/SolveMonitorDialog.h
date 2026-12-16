#pragma once

#include <QDialog>
#include <QVector>

class QLabel;
class QPushButton;
class SolveMonitorCurveCanvas;

// Embeddable single-series view using the same axes and renderer as the solve monitor.
class ResponseCurvePlot : public QWidget {
public:
    explicit ResponseCurvePlot(QWidget* parent = nullptr);
    void setSeries(const QVector<QPointF>& points, const QString& xLabel, const QString& yLabel);
    // 每条曲线一个加载方向。activeRun 加粗，highlightIndex 是该方向上要圈出的点，-1 表示不圈。
    void setRuns(const QVector<QVector<QPointF>>& runs,
                 int activeRun,
                 int highlightIndex,
                 const QString& xLabel,
                 const QString& yLabel);
    void setPlotMinimumSize(const QSize& size);
private:
    SolveMonitorCurveCanvas* canvas_;
};

class SolveMonitorDialog : public QDialog {
    Q_OBJECT

public:
    struct CurvePoint {
        double x = 0.0;
        double y = 0.0;
    };

    struct DualAxisPoint {
        double x = 0.0;
        double leftY = 0.0;
        double rightY = 0.0;
        bool hasRightY = false;
    };

    explicit SolveMonitorDialog(QWidget* parent = nullptr);

    void resetMonitor();
    void setMonitorTitle(const QString& title);
    void configurePlot(const QString& xLabel,
                       const QString& yLabel,
                       bool logScale,
                       bool multiSeries = false);
    void setPlotEmptyText(const QString& text);
    void setStatusText(const QString& text);
    void setSummaryText(const QString& text);
    void appendPoint(double xValue, double yValue);
    void appendStepPoint(int stepIndex, int totalSteps, double xValue, double yValue);
    void clearCurrentStepSeries(const QString& xLabel,
                                const QString& yLabel,
                                bool logScale);
    void setSeries(const QVector<CurvePoint>& points,
                   const QString& xLabel,
                   const QString& yLabel,
                   bool logScale);
    void setSeries(const QVector<double>& yValues,
                   const QVector<double>& xValues,
                   const QString& xLabel,
                   const QString& yLabel,
                   bool logScale);
    void configureDualAxisPlot(const QString& xLabel,
                               const QString& leftYLabel,
                               const QString& rightYLabel);
    void appendDualAxisPoint(double xValue,
                             double leftYValue,
                             double rightYValue,
                             bool hasRightYValue = true);
    void setDualAxisSeries(const QVector<DualAxisPoint>& points,
                           const QString& xLabel,
                           const QString& leftYLabel,
                           const QString& rightYLabel);
    void setTaskRunning(bool running);
    void setCloseStopsRunning(bool enabled);
    bool stopRequested() const noexcept;
    void clearStopRequested();
    void requestStop();

signals:
    void stopRequestedByUser();

protected:
    void closeEvent(QCloseEvent* event) override;

private:
    void updateActionButton();

    QLabel* titleLabel_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    QLabel* summaryLabel_ = nullptr;
    SolveMonitorCurveCanvas* curveCanvas_ = nullptr;
    QPushButton* actionButton_ = nullptr;

    bool taskRunning_ = false;
    bool stopRequested_ = false;
    bool closeStopsRunning_ = true;
};
