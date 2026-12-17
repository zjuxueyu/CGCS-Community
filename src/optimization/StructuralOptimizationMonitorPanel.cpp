#include <QCoreApplication>
#include "optimization/StructuralOptimizationMonitorPanel.h"

#include <QAbstractItemView>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QStringList>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

#include "ui/PlotAxisHelpers.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

namespace {

constexpr double kMinLogValue = 1.0e-16;

double finiteOrZero(double value) {
    return std::isfinite(value) ? value : 0.0;
}

QString formatNumber(double value) {
    return QString::number(finiteOrZero(value), 'g', 8);
}

// The objectives the run uses (`used` holds their names; empty = all three).
QString metricSummary(const gt::analysis::StructuralOptimizationService::ObjectiveValues& objectives,
                      const QStringList& used = {}) {
    const auto include = [&used](const QString& name) { return used.isEmpty() || used.contains(name); };
    QStringList parts;
    if (include(QStringLiteral("整体变形"))) {
        parts << QCoreApplication::translate("CGCS", "整体变形 %1 m").arg(formatNumber(objectives.displacementNorm));
    }
    if (include(QStringLiteral("最大位移"))) {
        parts << QCoreApplication::translate("CGCS", "最大位移 %1 m").arg(formatNumber(objectives.maxDisplacement));
    }
    if (include(QStringLiteral("索力均匀性"))) {
        parts << QCoreApplication::translate("CGCS", "索力均匀性 %1 %").arg(formatNumber(100.0 * objectives.forceUniformity));
    }
    return parts.join(QStringLiteral("，"));
}

} // namespace

class StructuralOptimizationCurveCanvas : public QWidget {
public:
    explicit StructuralOptimizationCurveCanvas(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(gt::ui::dps(360, 260));
    }

    void setTitle(const QString& title) {
        title_ = title;
        update();
    }

    void setAxisLabels(const QString& xLabel, const QString& yLabel, bool logScale) {
        xLabel_ = xLabel;
        yLabel_ = yLabel;
        logScale_ = logScale;
        update();
    }

    void setPoints(const QVector<QPointF>& points) {
        points_ = points;
        update();
    }

    // Faint dots that do not set the scale (line-search trials); those off the scale are clipped.
    void setSecondaryPoints(const QVector<QPointF>& points) {
        secondaryPoints_ = points;
        update();
    }

protected:
    void paintEvent(QPaintEvent* event) override {
        QWidget::paintEvent(event);
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(30, 36, 43));

        // 先算数据范围与刻度文字，再按文字实宽定左边距，避免长数字被固定窄矩形裁掉。
        double xMin = std::numeric_limits<double>::infinity();
        double xMax = -std::numeric_limits<double>::infinity();
        double yMin = std::numeric_limits<double>::infinity();
        double yMax = -std::numeric_limits<double>::infinity();
        for (const QPointF& point : points_) {
            const double x = point.x();
            const double rawY = finiteOrZero(point.y());
            const double y = logScale_ ? std::log10(std::max(kMinLogValue, rawY)) : rawY;
            xMin = std::min(xMin, x);
            xMax = std::max(xMax, x);
            yMin = std::min(yMin, y);
            yMax = std::max(yMax, y);
        }
        const bool hasValidData = !points_.isEmpty()
                                  && std::isfinite(xMin) && std::isfinite(xMax)
                                  && std::isfinite(yMin) && std::isfinite(yMax);
        if (hasValidData) {
            if (std::abs(xMax - xMin) < 1.0e-12) {
                xMax = xMin + 1.0;
            }
            if (std::abs(yMax - yMin) < 1.0e-12) {
                yMax += 1.0;
                yMin -= 1.0;
            }
        }

        const QString yTop = logScale_ ? QStringLiteral("1e%1").arg(static_cast<int>(std::round(yMax)))
                                       : formatNumber(yMax);
        const QString yBottom = logScale_ ? QStringLiteral("1e%1").arg(static_cast<int>(std::round(yMin)))
                                          : formatNumber(yMin);
        const QFontMetricsF metrics(font());
        const qreal leftMargin = hasValidData
                                     ? gt::ui::plotMarginForTicks(metrics,
                                                                  {yTop, yBottom},
                                                                  gt::ui::dp(62),
                                                                  gt::ui::dp(12))
                                     : gt::ui::dp(62);
        const QRectF plotRect = rect().adjusted(leftMargin,
                                                gt::ui::dp(36),
                                                -gt::ui::dp(20),
                                                -gt::ui::dp(42));
        painter.setPen(QPen(QColor(58, 69, 80), 1.0));
        painter.setBrush(QColor(38, 45, 53));
        painter.drawRoundedRect(plotRect.adjusted(-8, -8, 8, 8), 8.0, 8.0);
        painter.setBrush(Qt::NoBrush);
        painter.drawRect(plotRect);

        painter.setPen(QColor(201, 211, 220));
        painter.drawText(QRectF(12, 8, width() - 24, 22),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         title_);

        if (!hasValidData) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(plotRect,
                             Qt::AlignCenter,
                             points_.isEmpty() ? QCoreApplication::translate("CGCS", "暂无数据")
                                               : QCoreApplication::translate("CGCS", "暂无有效数据"));
            return;
        }

        auto mapPoint = [&](const QPointF& point) {
            const double y = logScale_
                                 ? std::log10(std::max(kMinLogValue, finiteOrZero(point.y())))
                                 : finiteOrZero(point.y());
            const double px = plotRect.left() + (point.x() - xMin) / (xMax - xMin) * plotRect.width();
            const double py = plotRect.bottom() - (y - yMin) / (yMax - yMin) * plotRect.height();
            return QPointF(px, py);
        };

        painter.setPen(QPen(QColor(58, 68, 78, 170), 1.0));
        for (int i = 1; i < 4; ++i) {
            const double y = plotRect.top() + plotRect.height() * i / 4.0;
            painter.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
        }

        if (!secondaryPoints_.isEmpty()) {
            painter.save();
            painter.setClipRect(plotRect.adjusted(-4, -4, 4, 4));
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(150, 162, 176, 110));
            for (const QPointF& point : secondaryPoints_) {
                painter.drawEllipse(mapPoint(point), 2.2, 2.2);
            }
            painter.restore();
        }

        QPainterPath path;
        path.moveTo(mapPoint(points_.front()));
        for (int idx = 1; idx < points_.size(); ++idx) {
            path.lineTo(mapPoint(points_[idx]));
        }
        painter.setPen(QPen(QColor(86, 148, 235), 2.0));
        painter.drawPath(path);
        painter.setBrush(QColor(86, 148, 235));
        for (const QPointF& point : points_) {
            painter.drawEllipse(mapPoint(point), 3.0, 3.0);
        }

        painter.setPen(QColor(154, 166, 178));
        const qreal yTickWidth = plotRect.left() - gt::ui::dp(10);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.top() - 8, yTickWidth, 16),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         yTop);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.bottom() - 8, yTickWidth, 16),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         yBottom);
        painter.drawText(QRectF(plotRect.left(), height() - 24, plotRect.width(), 18),
                         Qt::AlignCenter,
                         xLabel_);
        painter.save();
        painter.translate(16, plotRect.center().y());
        painter.rotate(-90);
        painter.drawText(QRectF(-plotRect.height() * 0.5, -8, plotRect.height(), 16),
                         Qt::AlignCenter,
                         yLabel_);
        painter.restore();
    }

private:
    QString title_ = QCoreApplication::translate("CGCS", "曲线");
    QString xLabel_ = QCoreApplication::translate("CGCS", "迭代");
    QString yLabel_ = QCoreApplication::translate("CGCS", "值");
    bool logScale_ = false;
    QVector<QPointF> points_;
    QVector<QPointF> secondaryPoints_;
};

StructuralOptimizationMonitorPanel::StructuralOptimizationMonitorPanel(QWidget* parent)
    : QWidget(parent) {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(gt::ui::dp(6), gt::ui::dp(6), gt::ui::dp(6), gt::ui::dp(6));
    root->setSpacing(gt::ui::dp(6));
    summaryLabel_ = new QLabel(this);
    summaryLabel_->setWordWrap(true);
    root->addWidget(summaryLabel_);

    variablesTable_ = new QTableWidget(this);
    variablesTable_->setMinimumHeight(gt::ui::dp(90));
    variablesTable_->verticalHeader()->setVisible(false);
    variablesTable_->horizontalHeader()->setStretchLastSection(false);
    variablesTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    variablesTable_->setSelectionMode(QAbstractItemView::NoSelection);
    variablesTable_->setAlternatingRowColors(true);
    variablesTable_->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
    variablesTable_->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);

    auto* chartRow = new QHBoxLayout();
    chartRow->setSpacing(gt::ui::dp(8));
    objectiveCanvas_ = new StructuralOptimizationCurveCanvas(this);
    objectiveCanvas_->setMinimumSize(gt::ui::dps(240, 160));
    objectiveCanvas_->setTitle(QCoreApplication::translate("CGCS", "优化目标-轮次曲线"));
    objectiveCanvas_->setAxisLabels(QCoreApplication::translate("CGCS", "优化轮次"), QCoreApplication::translate("CGCS", "总目标"), false);
    convergenceCanvas_ = new StructuralOptimizationCurveCanvas(this);
    convergenceCanvas_->setMinimumSize(gt::ui::dps(240, 160));
    convergenceCanvas_->setTitle(QCoreApplication::translate("CGCS", "当前步骤收敛曲线"));
    convergenceCanvas_->setAxisLabels(QCoreApplication::translate("CGCS", "求解迭代"), QCoreApplication::translate("CGCS", "残差"), true);
    chartRow->addWidget(objectiveCanvas_, 1);
    chartRow->addWidget(convergenceCanvas_, 1);
    root->addLayout(chartRow, 1);
    root->addWidget(variablesTable_);
    resetMonitor();
}

void StructuralOptimizationMonitorPanel::resetMonitor() {
    variableHistoryRow_ = 0;
    summaryLabel_->clear();
    variablesTable_->clear();
    variablesTable_->setRowCount(0);
    variablesTable_->setColumnCount(0);
    objectiveCanvas_->setPoints({});
    objectiveCanvas_->setSecondaryPoints({});
    convergenceCanvas_->setTitle(QCoreApplication::translate("CGCS", "当前步骤收敛曲线"));
    convergenceCanvas_->setPoints({});
}

void StructuralOptimizationMonitorPanel::showIterations(
    const std::vector<gt::analysis::StructuralOptimizationService::Iteration>& iterations) {
    resetMonitor();
    gt::analysis::StructuralOptimizationService::MonitorSnapshot snapshot;
    snapshot.iterations = iterations;
    applySnapshot(snapshot);
}

void StructuralOptimizationMonitorPanel::applySnapshot(
    const gt::analysis::StructuralOptimizationService::MonitorSnapshot& snapshot) {
    // One row per evaluated state: the start, every trial, each accepted step and the result.
    static const QStringList kRowPhases = {QStringLiteral("iteration_evaluated"),
                                           QStringLiteral("trial_evaluated"),
                                           QStringLiteral("iteration_complete"),
                                           QStringLiteral("finished")};
    if (!snapshot.variables.empty() && kRowPhases.contains(snapshot.phase)) {
        appendVariablesStep(snapshotStepLabel(snapshot), snapshot.variables);
    }
    if (!snapshot.iterations.empty()) {
        // `iterations` holds the start and every line-search trial (index = round). A round
        // accepts its lowest trial when that beats the previous round, so the line joins
        // those accepted states; the other trials, often far out on the search line with
        // high scores, are faint dots that do not set the scale.
        using Iteration = gt::analysis::StructuralOptimizationService::Iteration;
        std::map<int, const Iteration*> bestByRound;
        QVector<QPointF> trials;
        for (const Iteration& iteration : snapshot.iterations) {
            if (!std::isfinite(iteration.score)) {
                continue;
            }
            if (iteration.index > 0) {
                trials.push_back(QPointF(iteration.index, iteration.score));
            }
            const auto it = bestByRound.find(iteration.index);
            if (it == bestByRound.end() || iteration.score < it->second->score) {
                bestByRound[iteration.index] = &iteration;
            }
        }
        QVector<QPointF> points;
        const Iteration* lastAccepted = nullptr;
        for (const auto& [round, best] : bestByRound) {
            if (lastAccepted != nullptr && !(best->score < lastAccepted->score)) {
                break;
            }
            points.push_back(QPointF(round, best->score));
            lastAccepted = best;
        }
        objectiveCanvas_->setPoints(points);
        objectiveCanvas_->setSecondaryPoints(trials);
        const Iteration& last = lastAccepted != nullptr ? *lastAccepted : snapshot.iterations.front();
        QStringList used;
        for (const auto& objective : snapshot.objectives) {
            used << objective.name;
        }
        const QString metrics = metricSummary(last.objectives, used);
        summaryLabel_->setText(QCoreApplication::translate("CGCS", "第 %1 轮：总目标 %2%3")
                                   .arg(last.index)
                                   .arg(formatNumber(last.score))
                                   .arg(metrics.isEmpty() ? QString() : QStringLiteral("，") + metrics));
    }
    if (!snapshot.convergenceHistory.empty()) {
        QVector<QPointF> points;
        for (const auto& iteration : snapshot.convergenceHistory) {
            points.push_back(QPointF(iteration.iteration, iteration.residualNorm));
        }
        convergenceCanvas_->setTitle(snapshot.solveName.trimmed().isEmpty()
                                         ? QCoreApplication::translate("CGCS", "当前步骤收敛曲线")
                                         : QCoreApplication::translate("CGCS", "%1 收敛曲线").arg(snapshot.solveName));
        convergenceCanvas_->setPoints(points);
    }
}

void StructuralOptimizationMonitorPanel::appendVariablesStep(
    const QString& stepLabel,
    const std::vector<gt::analysis::StructuralOptimizationService::MonitorVariable>& variables) {
    const int variableCount = static_cast<int>(variables.size());
    if (variablesTable_->columnCount() != variableCount + 1) {
        variablesTable_->clear();
        variablesTable_->setRowCount(0);
        variablesTable_->setColumnCount(variableCount + 1);
        QStringList headers;
        headers << QCoreApplication::translate("CGCS", "步骤");
        for (const auto& variable : variables) {
            headers << QStringLiteral("%1 (%2)").arg(variable.name, variable.prestress ? QStringLiteral("kN") : QStringLiteral("m"));
        }
        variablesTable_->setHorizontalHeaderLabels(headers);
        variablesTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
        for (int col = 1; col < variableCount + 1; ++col) {
            variablesTable_->horizontalHeader()->setSectionResizeMode(col, QHeaderView::Interactive);
            variablesTable_->setColumnWidth(col, gt::ui::dp(120));
        }
        variableHistoryRow_ = 0;
    }
    variablesTable_->insertRow(variableHistoryRow_);
    auto* labelItem = new QTableWidgetItem(stepLabel);
    labelItem->setTextAlignment(Qt::AlignCenter);
    variablesTable_->setItem(variableHistoryRow_, 0, labelItem);
    for (int col = 0; col < variableCount; ++col) {
        const auto& variable = variables[static_cast<std::size_t>(col)];
        auto* item = new QTableWidgetItem(formatNumber(variable.prestress ? variable.value / 1000.0 : variable.value));
        item->setTextAlignment(Qt::AlignCenter);
        variablesTable_->setItem(variableHistoryRow_, col + 1, item);
    }
    ++variableHistoryRow_;
    variablesTable_->scrollToBottom();
}

QString StructuralOptimizationMonitorPanel::snapshotStepLabel(
    const gt::analysis::StructuralOptimizationService::MonitorSnapshot& snapshot) const {
    if (snapshot.phase == QStringLiteral("iteration_start")) {
        return QCoreApplication::translate("CGCS", "第%1轮开始").arg(snapshot.iteration);
    }
    if (snapshot.phase == QStringLiteral("iteration_evaluated")) {
        return QCoreApplication::translate("CGCS", "初始");
    }
    if (snapshot.phase == QStringLiteral("trial_evaluated")) {
        return QCoreApplication::translate("CGCS", "第%1轮试探").arg(snapshot.iteration);
    }
    if (snapshot.phase == QStringLiteral("iteration_complete")) {
        return QCoreApplication::translate("CGCS", "第%1轮接受").arg(snapshot.iteration);
    }
    if (snapshot.phase == QStringLiteral("iteration_rejected")) {
        return QCoreApplication::translate("CGCS", "第%1轮结束").arg(snapshot.iteration);
    }
    if (snapshot.phase == QStringLiteral("finished")) {
        return QCoreApplication::translate("CGCS", "最终");
    }
    if (snapshot.phase == QStringLiteral("failed")) {
        return QCoreApplication::translate("CGCS", "失败");
    }
    return QCoreApplication::translate("CGCS", "第%1轮").arg(snapshot.iteration);
}
