#include "dialogs/SolveMonitorDialog.h"

#include <QCloseEvent>
#include <QFont>
#include <QHBoxLayout>
#include <QLabel>
#include <QMap>
#include <QPainter>
#include <QPen>
#include <QPushButton>
#include <QStyle>
#include <QVBoxLayout>
#include <QWidget>
#include <algorithm>
#include <cmath>
#include <limits>

#include "ui/PlotAxisHelpers.h"
#include "ui/UiHelpers.h"
#include "ui/ChineseLocalization.h"
#include "ui/UiScale.h"

namespace {

constexpr double kMinLogValue = 1.0e-16;

QColor seriesColor(int index, int totalCount) {
    // 暗色底板上的曲线色板：整体提亮以保证对比度。
    static const QVector<QColor> palette = {
        QColor(86, 148, 235),
        QColor(52, 190, 146),
        QColor(240, 158, 74),
        QColor(235, 106, 106),
        QColor(158, 132, 232),
        QColor(66, 196, 219),
        QColor(206, 152, 88),
        QColor(142, 176, 84)
    };
    if (palette.isEmpty()) {
        return QColor(86, 148, 235);
    }
    if (totalCount <= palette.size()) {
        return palette[index % palette.size()];
    }
    const int clampedIndex = std::max(0, index);
    const double hue = std::fmod(210.0 + static_cast<double>(clampedIndex) * 41.0, 360.0);
    return QColor::fromHslF(hue / 360.0, 0.62, 0.62);
}

double clampLogInput(double value) {
    if (!std::isfinite(value)) {
        return kMinLogValue;
    }
    return std::max(value, kMinLogValue);
}

} // namespace

class SolveMonitorCurveCanvas : public QWidget {
public:
    explicit SolveMonitorCurveCanvas(QWidget* parent = nullptr, bool compact = false)
        : QWidget(parent), compact_(compact) {
        setMinimumSize(gt::ui::dps(560, 340));
    }

    void configure(const QString& xLabel, const QString& yLabel, bool logScale, bool multiSeries) {
        mode_ = PlotMode::SingleAxis;
        xLabel_ = xLabel;
        yLabel_ = yLabel;
        rightYLabel_.clear();
        logScale_ = logScale;
        multiSeries_ = multiSeries;
        totalSteps_ = 0;
        activeStepIndex_ = -1;
        highlightIndex_ = -1;
        singleSeries_.clear();
        stepSeries_.clear();
        dualAxisSeries_.clear();
        update();
    }

    void configureDualAxis(const QString& xLabel,
                           const QString& leftYLabel,
                           const QString& rightYLabel) {
        mode_ = PlotMode::DualAxis;
        xLabel_ = xLabel;
        yLabel_ = leftYLabel;
        rightYLabel_ = rightYLabel;
        logScale_ = false;
        multiSeries_ = false;
        totalSteps_ = 0;
        activeStepIndex_ = -1;
        highlightIndex_ = -1;
        singleSeries_.clear();
        stepSeries_.clear();
        dualAxisSeries_.clear();
        update();
    }

    void setSingleSeries(const QVector<SolveMonitorDialog::CurvePoint>& points,
                         const QString& xLabel,
                         const QString& yLabel,
                         bool logScale) {
        mode_ = PlotMode::SingleAxis;
        xLabel_ = xLabel;
        yLabel_ = yLabel;
        rightYLabel_.clear();
        logScale_ = logScale;
        multiSeries_ = false;
        totalSteps_ = 0;
        activeStepIndex_ = -1;
        highlightIndex_ = -1;
        singleSeries_ = points;
        stepSeries_.clear();
        dualAxisSeries_.clear();
        update();
    }

    void setEmptyText(const QString& text) { emptyText_ = text; }

    void setRunSeries(const QVector<QVector<SolveMonitorDialog::CurvePoint>>& runs,
                      int activeRun,
                      int highlightIndex,
                      const QString& xLabel,
                      const QString& yLabel) {
        mode_ = PlotMode::SingleAxis;
        xLabel_ = xLabel;
        yLabel_ = yLabel;
        rightYLabel_.clear();
        logScale_ = false;
        multiSeries_ = true;
        totalSteps_ = runs.size();
        activeStepIndex_ = activeRun + 1;
        highlightIndex_ = highlightIndex;
        singleSeries_.clear();
        stepSeries_.clear();
        dualAxisSeries_.clear();
        for (int index = 0; index < runs.size(); ++index) {
            if (!runs[index].isEmpty()) {
                stepSeries_.insert(index + 1, runs[index]);
            }
        }
        update();
    }

    void setDualAxisSeries(const QVector<SolveMonitorDialog::DualAxisPoint>& points,
                           const QString& xLabel,
                           const QString& leftYLabel,
                           const QString& rightYLabel) {
        mode_ = PlotMode::DualAxis;
        xLabel_ = xLabel;
        yLabel_ = leftYLabel;
        rightYLabel_ = rightYLabel;
        logScale_ = false;
        multiSeries_ = false;
        totalSteps_ = 0;
        activeStepIndex_ = -1;
        highlightIndex_ = -1;
        singleSeries_.clear();
        stepSeries_.clear();
        dualAxisSeries_ = points;
        update();
    }

    void appendPoint(double xValue, double yValue) {
        if (mode_ == PlotMode::DualAxis) {
            dualAxisSeries_.clear();
            mode_ = PlotMode::SingleAxis;
        }
        if (multiSeries_) {
            singleSeries_.clear();
            stepSeries_.clear();
            multiSeries_ = false;
            totalSteps_ = 0;
            activeStepIndex_ = -1;
            highlightIndex_ = -1;
        }
        if (!singleSeries_.isEmpty()
            && std::abs(singleSeries_.back().x - xValue) <= 1.0e-12) {
            singleSeries_.back().y = yValue;
            update();
            return;
        }
        singleSeries_.push_back({xValue, yValue});
        update();
    }

    void appendStepPoint(int stepIndex, int totalSteps, double xValue, double yValue) {
        if (mode_ == PlotMode::DualAxis) {
            dualAxisSeries_.clear();
            mode_ = PlotMode::SingleAxis;
        }
        if (!multiSeries_) {
            singleSeries_.clear();
            stepSeries_.clear();
            multiSeries_ = true;
            activeStepIndex_ = -1;
            highlightIndex_ = -1;
        }
        if (activeStepIndex_ != stepIndex) {
            activeStepIndex_ = stepIndex;
        }
        totalSteps_ = std::max(totalSteps_, totalSteps);
        QVector<SolveMonitorDialog::CurvePoint>& series = stepSeries_[stepIndex];
        if (!series.isEmpty()
            && std::abs(series.back().x - xValue) <= 1.0e-12) {
            series.back().y = yValue;
            update();
            return;
        }
        series.push_back({xValue, yValue});
        update();
    }

    void clearCurrentStepSeries(const QString& xLabel,
                                const QString& yLabel,
                                bool logScale) {
        mode_ = PlotMode::SingleAxis;
        xLabel_ = xLabel;
        yLabel_ = yLabel;
        rightYLabel_.clear();
        logScale_ = logScale;
        multiSeries_ = true;
        activeStepIndex_ = -1;
        highlightIndex_ = -1;
        singleSeries_.clear();
        stepSeries_.clear();
        dualAxisSeries_.clear();
        update();
    }

    void appendDualAxisPoint(double xValue,
                             double leftYValue,
                             double rightYValue,
                             bool hasRightYValue) {
        if (!std::isfinite(xValue) || !std::isfinite(leftYValue)) {
            return;
        }
        if (hasRightYValue && !std::isfinite(rightYValue)) {
            hasRightYValue = false;
        }
        if (mode_ != PlotMode::DualAxis) {
            configureDualAxis(xLabel_.isEmpty() ? QStringLiteral("Step") : xLabel_,
                              yLabel_.isEmpty() ? QStringLiteral("Element count") : yLabel_,
                              rightYLabel_.isEmpty() ? QStringLiteral("Objective") : rightYLabel_);
        }
        SolveMonitorDialog::DualAxisPoint point;
        point.x = xValue;
        point.leftY = leftYValue;
        point.rightY = rightYValue;
        point.hasRightY = hasRightYValue;
        dualAxisSeries_.push_back(point);
        update();
    }

protected:
    void paintEvent(QPaintEvent* event) override {
        QWidget::paintEvent(event);

        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(30, 36, 43));

        // 预扫描数据范围，按刻度文字实宽自适应左右边距（长科学计数法数字不再被裁）。
        const QFontMetricsF tickMetrics(axisTickFont());
        qreal leftMargin = gt::ui::dp(compact_ ? 24 : (mode_ == PlotMode::DualAxis ? 72 : 68));
        qreal rightMargin = gt::ui::dp(compact_ ? 10 : (mode_ == PlotMode::DualAxis ? 72 : 26));
        if (mode_ == PlotMode::DualAxis) {
            double leftMin = std::numeric_limits<double>::infinity();
            double leftMax = -std::numeric_limits<double>::infinity();
            double rightMin = std::numeric_limits<double>::infinity();
            double rightMax = -std::numeric_limits<double>::infinity();
            bool hasRight = false;
            for (const auto& point : dualAxisSeries_) {
                leftMin = std::min(leftMin, point.leftY);
                leftMax = std::max(leftMax, point.leftY);
                if (point.hasRightY && std::isfinite(point.rightY)) {
                    rightMin = std::min(rightMin, point.rightY);
                    rightMax = std::max(rightMax, point.rightY);
                    hasRight = true;
                }
            }
            if (leftMin <= leftMax) {
                leftMargin = gt::ui::plotMarginForTicks(tickMetrics,
                                                        {QString::number(leftMin, 'g', 5),
                                                         QString::number(leftMax, 'g', 5)},
                                                        leftMargin,
                                                        gt::ui::dp(14));
            }
            if (hasRight) {
                rightMargin = gt::ui::plotMarginForTicks(tickMetrics,
                                                         {QString::number(rightMin, 'g', 5),
                                                          QString::number(rightMax, 'g', 5)},
                                                         rightMargin,
                                                         gt::ui::dp(14));
            }
        } else {
            double yMin = std::numeric_limits<double>::infinity();
            double yMax = -std::numeric_limits<double>::infinity();
            auto scanSeries = [&](const QVector<SolveMonitorDialog::CurvePoint>& series) {
                for (const auto& point : series) {
                    const double plotY = mappedYValue(point.y);
                    yMin = std::min(yMin, plotY);
                    yMax = std::max(yMax, plotY);
                }
            };
            scanSeries(singleSeries_);
            for (auto it = stepSeries_.cbegin(); it != stepSeries_.cend(); ++it) {
                scanSeries(it.value());
            }
            if (yMin <= yMax || compact_) {
                const bool hasData = yMin <= yMax;
                leftMargin = gt::ui::plotMarginForTicks(
                    tickMetrics,
                    {formatYTickLabel(hasData ? yMin : 0.0), formatYTickLabel(hasData ? yMax : 1.0)},
                    leftMargin, gt::ui::dp(compact_ ? 9 : 14));
            }
        }

        const qreal topMargin = compact_ ? tickMetrics.height() / 2 + gt::ui::dp(4) : gt::ui::dp(24);
        const qreal bottomMargin = compact_ ? 2 * tickMetrics.height() + gt::ui::dp(6) : gt::ui::dp(58);
        const QRectF plotRect = QRectF(rect()).adjusted(leftMargin, topMargin, -rightMargin, -bottomMargin);
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(24, 29, 35, 235));
        painter.drawRoundedRect(plotRect.adjusted(-8, -8, 8, 8), 10.0, 10.0);

        painter.setPen(QPen(QColor(58, 69, 80), 1.0));
        painter.setBrush(Qt::NoBrush);
        painter.drawRoundedRect(plotRect, 6.0, 6.0);

        if (mode_ == PlotMode::DualAxis) {
            paintDualAxisPlot(painter, plotRect);
            return;
        }

        QVector<QVector<SolveMonitorDialog::CurvePoint>> allSeries;
        if (multiSeries_) {
            if (!singleSeries_.isEmpty()) {
                allSeries.push_back(singleSeries_);
            }
            for (auto it = stepSeries_.cbegin(); it != stepSeries_.cend(); ++it) {
                if (!it.value().isEmpty()) {
                    allSeries.push_back(it.value());
                }
            }
        } else if (!singleSeries_.isEmpty()) {
            allSeries.push_back(singleSeries_);
        }

        if (allSeries.isEmpty()) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(plotRect, Qt::AlignCenter, emptyText_);
            drawAxisLabels(painter,
                           plotRect,
                           0.0,
                           1.0,
                           logScale_ ? -6.0 : 0.0,
                           logScale_ ? 0.0 : 1.0);
            return;
        }

        double xMin = std::numeric_limits<double>::infinity();
        double xMax = -std::numeric_limits<double>::infinity();
        double yMin = std::numeric_limits<double>::infinity();
        double yMax = -std::numeric_limits<double>::infinity();

        for (const auto& series : allSeries) {
            for (const auto& point : series) {
                const double plotY = mappedYValue(point.y);
                xMin = std::min(xMin, point.x);
                xMax = std::max(xMax, point.x);
                yMin = std::min(yMin, plotY);
                yMax = std::max(yMax, plotY);
            }
        }

        if (!std::isfinite(xMin) || !std::isfinite(xMax)) {
            xMin = 0.0;
            xMax = 1.0;
        }
        if (!std::isfinite(yMin) || !std::isfinite(yMax)) {
            yMin = 0.0;
            yMax = 1.0;
        }

        if (std::abs(xMax - xMin) < 1.0e-12) {
            const double pad = std::max(1.0, std::abs(xMax) * 0.1);
            xMin -= pad;
            xMax += pad;
        }
        if (std::abs(yMax - yMin) < 1.0e-12) {
            const double pad = logScale_
                                   ? 0.5
                                   : std::max(1.0e-6, std::max(std::abs(yMax), std::abs(yMin)) * 0.1);
            yMin -= pad;
            yMax += pad;
        }

        painter.setPen(QPen(QColor(58, 68, 78, 170), 1.0, Qt::DashLine));
        for (int idx = 1; idx < 5; ++idx) {
            const double tx = static_cast<double>(idx) / 5.0;
            const double x = plotRect.left() + plotRect.width() * tx;
            painter.drawLine(QPointF(x, plotRect.top()), QPointF(x, plotRect.bottom()));
            const double y = plotRect.bottom() - plotRect.height() * tx;
            painter.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
        }

        auto mapPoint = [&](const SolveMonitorDialog::CurvePoint& point) {
            const double mappedX =
                plotRect.left() + (point.x - xMin) / (xMax - xMin) * plotRect.width();
            const double mappedY =
                plotRect.bottom() - (mappedYValue(point.y) - yMin) / (yMax - yMin) * plotRect.height();
            return QPointF(mappedX, mappedY);
        };

        if (multiSeries_) {
            const int colorCount =
                std::max(1, std::max(totalSteps_, static_cast<int>(stepSeries_.size())));
            auto drawSeries = [&](const QVector<SolveMonitorDialog::CurvePoint>& series,
                                  int colorIndex,
                                  bool active) {
                if (series.isEmpty()) {
                    return;
                }
                const QColor color = seriesColor(std::max(0, colorIndex), colorCount);
                painter.setPen(QPen(color,
                                    active ? 2.2 : 1.5,
                                    Qt::SolidLine,
                                    Qt::RoundCap,
                                    Qt::RoundJoin));
                for (int idx = 1; idx < series.size(); ++idx) {
                    painter.drawLine(mapPoint(series[idx - 1]), mapPoint(series[idx]));
                }
                painter.setBrush(color);
                painter.setPen(Qt::NoPen);
                const double radius = active ? 3.6 : 2.8;
                for (const auto& point : series) {
                    painter.drawEllipse(mapPoint(point), radius, radius);
                }
            };
            if (!singleSeries_.isEmpty()) {
                drawSeries(singleSeries_, 0, stepSeries_.isEmpty());
            }
            for (auto it = stepSeries_.cbegin(); it != stepSeries_.cend(); ++it) {
                drawSeries(it.value(), it.key() - 1, it.key() == activeStepIndex_);
            }
        } else {
            const QColor color = seriesColor(0, 1);
            painter.setPen(QPen(color, 2.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            for (int idx = 1; idx < singleSeries_.size(); ++idx) {
                painter.drawLine(mapPoint(singleSeries_[idx - 1]), mapPoint(singleSeries_[idx]));
            }
            painter.setBrush(color);
            painter.setPen(Qt::NoPen);
            for (const auto& point : singleSeries_) {
                painter.drawEllipse(mapPoint(point), 3.8, 3.8);
            }
        }

        if (highlightIndex_ >= 0) {
            const QVector<SolveMonitorDialog::CurvePoint> marked =
                multiSeries_ ? stepSeries_.value(activeStepIndex_) : singleSeries_;
            if (highlightIndex_ < marked.size()) {
                painter.setBrush(QColor(255, 214, 120));
                painter.setPen(QPen(QColor(28, 34, 41), 1.5));
                painter.drawEllipse(mapPoint(marked[highlightIndex_]), 6.5, 6.5);
            }
        }

        drawAxisLabels(painter, plotRect, xMin, xMax, yMin, yMax);
    }

private:
    enum class PlotMode {
        SingleAxis,
        DualAxis
    };

    double mappedYValue(double yValue) const {
        if (!logScale_) {
            return yValue;
        }
        return std::log10(clampLogInput(yValue));
    }

    QString formatYTickLabel(double mappedY) const {
        const double axisValue = logScale_ ? std::pow(10.0, mappedY) : mappedY;
        return QString::number(axisValue, 'g', 5);
    }

    QFont axisTickFont() const {
        QFont labelFont = font();
        labelFont.setFamily(QStringLiteral("Microsoft YaHei"));
        labelFont.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
        return labelFont;
    }

    void drawAxisLabels(QPainter& painter,
                        const QRectF& plotRect,
                        double xMin,
                        double xMax,
                        double yMin,
                        double yMax) {
        painter.setFont(axisTickFont());
        painter.setPen(QColor(154, 166, 178));
        if (compact_) {
            const qreal labelHeight = QFontMetricsF(painter.font()).height();
            const qreal gap = gt::ui::dp(3);
            const qreal tickTop = plotRect.bottom() + gap;
            const qreal halfWidth = plotRect.width() / 2.0;
            painter.drawText(QRectF(plotRect.left(), tickTop + labelHeight, plotRect.width(), labelHeight),
                             Qt::AlignCenter, xLabel_);
            painter.drawText(QRectF(plotRect.left(), tickTop, halfWidth, labelHeight),
                             Qt::AlignLeft | Qt::AlignVCenter, QString::number(xMin, 'g', 5));
            painter.drawText(QRectF(plotRect.center().x(), tickTop, halfWidth, labelHeight),
                             Qt::AlignRight | Qt::AlignVCenter, QString::number(xMax, 'g', 5));
            const qreal tickLeft = gap;
            const qreal tickWidth = plotRect.left() - tickLeft - gap;
            painter.drawText(QRectF(tickLeft, plotRect.top() - labelHeight / 2, tickWidth, labelHeight),
                             Qt::AlignRight | Qt::AlignVCenter, formatYTickLabel(yMax));
            painter.drawText(QRectF(tickLeft, plotRect.bottom() - labelHeight / 2, tickWidth, labelHeight),
                             Qt::AlignRight | Qt::AlignVCenter, formatYTickLabel(yMin));
            painter.save();
            painter.translate(plotRect.left() / 2, plotRect.center().y());
            painter.rotate(-90.0);
            painter.drawText(QRectF(-plotRect.height() / 2, -labelHeight / 2, plotRect.height(), labelHeight),
                             Qt::AlignCenter, yLabel_);
            painter.restore();
            return;
        }
        painter.drawText(QRectF(plotRect.left(), plotRect.bottom() + 12, plotRect.width(), 20),
                         Qt::AlignCenter,
                         xLabel_);

        painter.save();
        painter.translate(18, plotRect.center().y());
        painter.rotate(-90.0);
        painter.drawText(QRectF(-plotRect.height() / 2.0, -24, plotRect.height(), 20),
                         Qt::AlignCenter,
                         yLabel_);
        painter.restore();

        painter.drawText(QRectF(plotRect.left() - 6, plotRect.bottom() + 4, 90, 18),
                         Qt::AlignLeft | Qt::AlignTop,
                         QString::number(xMin, 'g', 5));
        painter.drawText(QRectF(plotRect.right() - 90, plotRect.bottom() + 4, 90, 18),
                         Qt::AlignRight | Qt::AlignTop,
                         QString::number(xMax, 'g', 5));
        const qreal yTickWidth = plotRect.left() - gt::ui::dp(10);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.top() - 8, yTickWidth, 18),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         formatYTickLabel(yMax));
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.bottom() - 8, yTickWidth, 18),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         formatYTickLabel(yMin));
    }

    void paintDualAxisPlot(QPainter& painter, const QRectF& plotRect) {
        if (dualAxisSeries_.isEmpty()) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(plotRect, Qt::AlignCenter, QStringLiteral("No topology progress data"));
            drawDualAxisLabels(painter, plotRect, 0.0, 1.0, 0.0, 1.0, 0.0, 1.0);
            return;
        }

        double xMin = std::numeric_limits<double>::infinity();
        double xMax = -std::numeric_limits<double>::infinity();
        double leftMin = std::numeric_limits<double>::infinity();
        double leftMax = -std::numeric_limits<double>::infinity();
        double rightMin = std::numeric_limits<double>::infinity();
        double rightMax = -std::numeric_limits<double>::infinity();
        bool hasRightValues = false;

        for (const auto& point : dualAxisSeries_) {
            xMin = std::min(xMin, point.x);
            xMax = std::max(xMax, point.x);
            leftMin = std::min(leftMin, point.leftY);
            leftMax = std::max(leftMax, point.leftY);
            if (point.hasRightY && std::isfinite(point.rightY)) {
                rightMin = std::min(rightMin, point.rightY);
                rightMax = std::max(rightMax, point.rightY);
                hasRightValues = true;
            }
        }

        if (std::abs(xMax - xMin) < 1.0e-12) {
            const double pad = std::max(1.0, std::abs(xMax) * 0.1);
            xMin -= pad;
            xMax += pad;
        }
        if (std::abs(leftMax - leftMin) < 1.0e-12) {
            const double pad = std::max(1.0, std::max(std::abs(leftMax), std::abs(leftMin)) * 0.1);
            leftMin -= pad;
            leftMax += pad;
        }
        if (!hasRightValues) {
            rightMin = 0.0;
            rightMax = 1.0;
        } else if (std::abs(rightMax - rightMin) < 1.0e-12) {
            const double pad = std::max(1.0e-9, std::max(std::abs(rightMax), std::abs(rightMin)) * 0.1);
            rightMin -= pad;
            rightMax += pad;
        }

        painter.setPen(QPen(QColor(58, 68, 78, 170), 1.0, Qt::DashLine));
        for (int idx = 1; idx < 5; ++idx) {
            const double tx = static_cast<double>(idx) / 5.0;
            const double x = plotRect.left() + plotRect.width() * tx;
            painter.drawLine(QPointF(x, plotRect.top()), QPointF(x, plotRect.bottom()));
            const double y = plotRect.bottom() - plotRect.height() * tx;
            painter.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
        }

        auto mapX = [&](double xValue) {
            return plotRect.left() + (xValue - xMin) / (xMax - xMin) * plotRect.width();
        };
        auto mapLeftY = [&](double yValue) {
            return plotRect.bottom() - (yValue - leftMin) / (leftMax - leftMin) * plotRect.height();
        };
        auto mapRightY = [&](double yValue) {
            return plotRect.bottom() - (yValue - rightMin) / (rightMax - rightMin) * plotRect.height();
        };

        const QColor leftColor = QColor(86, 148, 235);
        const QColor rightColor = QColor(240, 158, 74);

        painter.setPen(QPen(leftColor, 2.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        for (int idx = 1; idx < dualAxisSeries_.size(); ++idx) {
            const auto& p0 = dualAxisSeries_[idx - 1];
            const auto& p1 = dualAxisSeries_[idx];
            painter.drawLine(QPointF(mapX(p0.x), mapLeftY(p0.leftY)),
                             QPointF(mapX(p1.x), mapLeftY(p1.leftY)));
        }
        painter.setBrush(leftColor);
        painter.setPen(Qt::NoPen);
        for (const auto& point : dualAxisSeries_) {
            painter.drawEllipse(QPointF(mapX(point.x), mapLeftY(point.leftY)), 3.6, 3.6);
        }

        if (hasRightValues) {
            QVector<QPointF> rightPoints;
            rightPoints.reserve(dualAxisSeries_.size());
            for (const auto& point : dualAxisSeries_) {
                if (point.hasRightY && std::isfinite(point.rightY)) {
                    rightPoints.push_back(QPointF(mapX(point.x), mapRightY(point.rightY)));
                }
            }
            painter.setPen(QPen(rightColor, 2.0, Qt::DashLine, Qt::RoundCap, Qt::RoundJoin));
            for (int idx = 1; idx < rightPoints.size(); ++idx) {
                painter.drawLine(rightPoints[idx - 1], rightPoints[idx]);
            }
            painter.setBrush(rightColor);
            painter.setPen(Qt::NoPen);
            for (const auto& point : dualAxisSeries_) {
                if (point.hasRightY && std::isfinite(point.rightY)) {
                    painter.drawEllipse(QPointF(mapX(point.x), mapRightY(point.rightY)), 3.6, 3.6);
                }
            }
        }

        drawDualAxisLabels(painter, plotRect, xMin, xMax, leftMin, leftMax, rightMin, rightMax);
        drawDualAxisLegend(painter, plotRect, leftColor, rightColor, hasRightValues);
    }

    void drawDualAxisLabels(QPainter& painter,
                            const QRectF& plotRect,
                            double xMin,
                            double xMax,
                            double leftMin,
                            double leftMax,
                            double rightMin,
                            double rightMax) {
        painter.setFont(axisTickFont());
        painter.setPen(QColor(154, 166, 178));
        painter.drawText(QRectF(plotRect.left(), plotRect.bottom() + 12, plotRect.width(), 20),
                         Qt::AlignCenter,
                         xLabel_);

        painter.save();
        painter.translate(18, plotRect.center().y());
        painter.rotate(-90.0);
        painter.drawText(QRectF(-plotRect.height() / 2.0, -24, plotRect.height(), 20),
                         Qt::AlignCenter,
                         yLabel_);
        painter.restore();

        painter.save();
        painter.translate(width() - 18, plotRect.center().y());
        painter.rotate(90.0);
        painter.drawText(QRectF(-plotRect.height() / 2.0, -24, plotRect.height(), 20),
                         Qt::AlignCenter,
                         rightYLabel_);
        painter.restore();

        painter.drawText(QRectF(plotRect.left() - 6, plotRect.bottom() + 4, 90, 18),
                         Qt::AlignLeft | Qt::AlignTop,
                         QString::number(xMin, 'g', 5));
        painter.drawText(QRectF(plotRect.right() - 90, plotRect.bottom() + 4, 90, 18),
                         Qt::AlignRight | Qt::AlignTop,
                         QString::number(xMax, 'g', 5));
        const qreal yTickWidth = plotRect.left() - gt::ui::dp(10);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.top() - 8, yTickWidth, 18),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         QString::number(leftMax, 'g', 5));
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.bottom() - 8, yTickWidth, 18),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         QString::number(leftMin, 'g', 5));
        const qreal rightTickWidth = width() - plotRect.right() - gt::ui::dp(8);
        painter.drawText(QRectF(plotRect.right() + gt::ui::dp(6), plotRect.top() - 8, rightTickWidth, 18),
                         Qt::AlignLeft | Qt::AlignVCenter | Qt::TextDontClip,
                         QString::number(rightMax, 'g', 5));
        painter.drawText(QRectF(plotRect.right() + gt::ui::dp(6), plotRect.bottom() - 8, rightTickWidth, 18),
                         Qt::AlignLeft | Qt::AlignVCenter | Qt::TextDontClip,
                         QString::number(rightMin, 'g', 5));
    }

    void drawDualAxisLegend(QPainter& painter,
                            const QRectF& plotRect,
                            const QColor& leftColor,
                            const QColor& rightColor,
                            bool hasRightValues) {
        const QRectF legendRect(plotRect.left() + 8, plotRect.top() + 8, 232, 20);
        painter.setBrush(QColor(30, 37, 44, 225));
        painter.setPen(QPen(QColor(62, 74, 86), 1.0));
        painter.drawRoundedRect(legendRect, 5.0, 5.0);

        QFont legendFont = painter.font();
        legendFont.setFamily(QStringLiteral("Microsoft YaHei"));
        legendFont.setPointSizeF(8.0 * gt::ui::UiScale::instance().fontScale());
        painter.setFont(legendFont);

        painter.setPen(QPen(leftColor, 2.2));
        painter.drawLine(QPointF(legendRect.left() + 10, legendRect.top() + 10),
                         QPointF(legendRect.left() + 30, legendRect.top() + 10));
        painter.setPen(QColor(201, 211, 220));
        painter.drawText(QRectF(legendRect.left() + 35, legendRect.top() + 1, 88, 18),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         QStringLiteral("Elements"));

        if (hasRightValues) {
            painter.setPen(QPen(rightColor, 2.2, Qt::DashLine));
            painter.drawLine(QPointF(legendRect.left() + 120, legendRect.top() + 10),
                             QPointF(legendRect.left() + 140, legendRect.top() + 10));
            painter.setPen(QColor(201, 211, 220));
            painter.drawText(QRectF(legendRect.left() + 146, legendRect.top() + 1, 72, 18),
                             Qt::AlignLeft | Qt::AlignVCenter,
                             QStringLiteral("Objective"));
        }
    }

    QString xLabel_ = QStringLiteral("Iteration");
    QString yLabel_ = QStringLiteral("RMS residual");
    QString rightYLabel_;
    const bool compact_;
    PlotMode mode_ = PlotMode::SingleAxis;
    bool logScale_ = true;
    bool multiSeries_ = false;
    int totalSteps_ = 0;
    int activeStepIndex_ = -1;
    int highlightIndex_ = -1;
    QString emptyText_ = QStringLiteral("No convergence data");
    QVector<SolveMonitorDialog::CurvePoint> singleSeries_;
    QMap<int, QVector<SolveMonitorDialog::CurvePoint>> stepSeries_;
    QVector<SolveMonitorDialog::DualAxisPoint> dualAxisSeries_;
};

ResponseCurvePlot::ResponseCurvePlot(QWidget* parent)
    : QWidget(parent), canvas_(new SolveMonitorCurveCanvas(this, true)) {
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->addWidget(canvas_);
    canvas_->setEmptyText(QStringLiteral("暂无加载路径"));
}

void ResponseCurvePlot::setSeries(const QVector<QPointF>& points, const QString& xLabel, const QString& yLabel) {
    QVector<SolveMonitorDialog::CurvePoint> series;
    series.reserve(points.size());
    for (const auto& point : points) series.push_back({point.x(), point.y()});
    canvas_->setSingleSeries(series, xLabel, yLabel, false);
}

void ResponseCurvePlot::setRuns(const QVector<QVector<QPointF>>& runs,
                                int activeRun,
                                int highlightIndex,
                                const QString& xLabel,
                                const QString& yLabel) {
    QVector<QVector<SolveMonitorDialog::CurvePoint>> series;
    series.reserve(runs.size());
    for (const auto& run : runs) {
        QVector<SolveMonitorDialog::CurvePoint> points;
        points.reserve(run.size());
        for (const auto& point : run) points.push_back({point.x(), point.y()});
        series.push_back(points);
    }
    canvas_->setRunSeries(series, activeRun, highlightIndex, xLabel, yLabel);
}

void ResponseCurvePlot::setPlotMinimumSize(const QSize& size) {
    canvas_->setMinimumSize(size);
}

SolveMonitorDialog::SolveMonitorDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QStringLiteral("Solve Monitor"));
    setModal(false);
    setWindowModality(Qt::NonModal);
    auto px = [](double value) { return QString::number(gt::ui::dp(value)); };
    setStyleSheet(QStringLiteral(R"(
        QDialog {
            background: #1e242b;
        }
        QLabel {
            color: #c9d3dc;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial, "Segoe UI";
        }
        QLabel#monitorTitle {
            color: #dde5ec;
            font-weight: 700;
        }
        QLabel#monitorStatus {
            color: #7db4ff;
            font-weight: 600;
        }
        QLabel#monitorSummary {
            color: #8a97a4;
            font-weight: 400;
        }
        QPushButton {
            min-width: %1px;
            min-height: %2px;
            padding: 0 %3px;
            border: 1px solid #3a4550;
            border-radius: %4px;
            background: #262d35;
            color: #d5dde5;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
        }
        QPushButton:hover {
            background: #2e3843;
            border-color: #465361;
        }
        QPushButton:disabled {
            color: #5c6873;
            background: #1c2127;
        }
        QPushButton[stopAction="true"] {
            background: #8f3038;
            border-color: #b04a52;
            color: #ffe3e3;
        }
        QPushButton[stopAction="true"]:hover {
            background: #a63b44;
            border-color: #c85b64;
        }
        QPushButton[stopAction="true"]:disabled {
            background: #57272c;
            border-color: #6e353b;
            color: #b98f92;
        }
    )")
                      .arg(px(88.0))
                      .arg(px(28.0))
                      .arg(px(12.0))
                      .arg(px(7.0)));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(14));
    rootLayout->setSpacing(gt::ui::dp(8));

    titleLabel_ = new QLabel(QStringLiteral("Solve Monitor"), this);
    titleLabel_->setObjectName(QStringLiteral("monitorTitle"));
    titleLabel_->setFont(gt::ui::scaledFont(13.0, true));
    rootLayout->addWidget(titleLabel_);

    statusLabel_ = new QLabel(QStringLiteral("Status: idle"), this);
    statusLabel_->setObjectName(QStringLiteral("monitorStatus"));
    statusLabel_->setFont(gt::ui::scaledFont(11.0, true));
    statusLabel_->setWordWrap(true);
    rootLayout->addWidget(statusLabel_);

    summaryLabel_ = new QLabel(QStringLiteral("Summary: -"), this);
    summaryLabel_->setObjectName(QStringLiteral("monitorSummary"));
    summaryLabel_->setFont(gt::ui::scaledFont(10.0));
    summaryLabel_->setWordWrap(true);
    rootLayout->addWidget(summaryLabel_);

    curveCanvas_ = new SolveMonitorCurveCanvas(this);
    rootLayout->addWidget(curveCanvas_, 1);

    auto* buttonLayout = new QHBoxLayout();
    buttonLayout->addStretch(1);
    actionButton_ = new QPushButton(QStringLiteral("Close"), this);
    actionButton_->setFont(gt::ui::scaledFont(10.0));
    buttonLayout->addWidget(actionButton_);
    rootLayout->addLayout(buttonLayout);

    connect(actionButton_, &QPushButton::clicked, this, [this]() {
        if (taskRunning_) {
            requestStop();
            return;
        }
        hide();
    });

    resetMonitor();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(760, 560));
}

void SolveMonitorDialog::resetMonitor() {
    clearStopRequested();
    taskRunning_ = false;
    setMonitorTitle(QStringLiteral("Solve Monitor"));
    setStatusText(QStringLiteral("Ready to solve"));
    setSummaryText(QStringLiteral("Summary: -"));
    if (curveCanvas_ != nullptr) {
        curveCanvas_->configure(QStringLiteral("Iteration"),
                                QStringLiteral("RMS residual"),
                                true,
                                false);
    }
    updateActionButton();
}

void SolveMonitorDialog::setMonitorTitle(const QString& title) {
    const QString text = title.trimmed().isEmpty() ? QStringLiteral("Solve Monitor") : title.trimmed();
    setWindowTitle(gt::ui::zhText(text));
    if (titleLabel_ != nullptr) {
        titleLabel_->setText(gt::ui::zhText(text));
    }
}

void SolveMonitorDialog::configurePlot(const QString& xLabel,
                                       const QString& yLabel,
                                       bool logScale,
                                       bool multiSeries) {
    if (curveCanvas_ != nullptr) {
        curveCanvas_->configure(xLabel, yLabel, logScale, multiSeries);
    }
}

void SolveMonitorDialog::setPlotEmptyText(const QString& text) {
    if (curveCanvas_ != nullptr) {
        curveCanvas_->setEmptyText(text);
        curveCanvas_->update();
    }
}

void SolveMonitorDialog::setStatusText(const QString& text) {
    if (statusLabel_ == nullptr) {
        return;
    }
    statusLabel_->setText(gt::ui::zhText(QStringLiteral("Status: %1").arg(text.isEmpty() ? QStringLiteral("-") : text)));
}

void SolveMonitorDialog::setSummaryText(const QString& text) {
    if (summaryLabel_ == nullptr) {
        return;
    }
    summaryLabel_->setText(gt::ui::zhText(text.isEmpty() ? QStringLiteral("Summary: -") : text));
}

void SolveMonitorDialog::appendPoint(double xValue, double yValue) {
    if (curveCanvas_ != nullptr) {
        curveCanvas_->appendPoint(xValue, yValue);
    }
}

void SolveMonitorDialog::appendStepPoint(int stepIndex, int totalSteps, double xValue, double yValue) {
    if (curveCanvas_ != nullptr) {
        curveCanvas_->appendStepPoint(stepIndex, totalSteps, xValue, yValue);
    }
}

void SolveMonitorDialog::clearCurrentStepSeries(const QString& xLabel,
                                                const QString& yLabel,
                                                bool logScale) {
    if (curveCanvas_ != nullptr) {
        curveCanvas_->clearCurrentStepSeries(xLabel, yLabel, logScale);
    }
}

void SolveMonitorDialog::setSeries(const QVector<CurvePoint>& points,
                                   const QString& xLabel,
                                   const QString& yLabel,
                                   bool logScale) {
    if (curveCanvas_ != nullptr) {
        curveCanvas_->setSingleSeries(points, xLabel, yLabel, logScale);
    }
}

void SolveMonitorDialog::setSeries(const QVector<double>& yValues,
                                   const QVector<double>& xValues,
                                   const QString& xLabel,
                                   const QString& yLabel,
                                   bool logScale) {
    QVector<CurvePoint> points;
    points.reserve(yValues.size());
    for (int idx = 0; idx < yValues.size(); ++idx) {
        CurvePoint point;
        point.x = idx < xValues.size() ? xValues[idx] : static_cast<double>(idx + 1);
        point.y = yValues[idx];
        points.push_back(point);
    }
    setSeries(points, xLabel, yLabel, logScale);
}

void SolveMonitorDialog::configureDualAxisPlot(const QString& xLabel,
                                               const QString& leftYLabel,
                                               const QString& rightYLabel) {
    if (curveCanvas_ != nullptr) {
        curveCanvas_->configureDualAxis(xLabel, leftYLabel, rightYLabel);
    }
}

void SolveMonitorDialog::appendDualAxisPoint(double xValue,
                                             double leftYValue,
                                             double rightYValue,
                                             bool hasRightYValue) {
    if (curveCanvas_ != nullptr) {
        curveCanvas_->appendDualAxisPoint(xValue, leftYValue, rightYValue, hasRightYValue);
    }
}

void SolveMonitorDialog::setDualAxisSeries(const QVector<DualAxisPoint>& points,
                                           const QString& xLabel,
                                           const QString& leftYLabel,
                                           const QString& rightYLabel) {
    if (curveCanvas_ != nullptr) {
        curveCanvas_->setDualAxisSeries(points, xLabel, leftYLabel, rightYLabel);
    }
}

void SolveMonitorDialog::setTaskRunning(bool running) {
    const bool wasRunning = taskRunning_;
    taskRunning_ = running;
    if (taskRunning_ && !wasRunning) {
        clearStopRequested();
    }
    updateActionButton();
}

void SolveMonitorDialog::setCloseStopsRunning(bool enabled) {
    closeStopsRunning_ = enabled;
}

bool SolveMonitorDialog::stopRequested() const noexcept {
    return stopRequested_;
}

void SolveMonitorDialog::clearStopRequested() {
    stopRequested_ = false;
}

void SolveMonitorDialog::closeEvent(QCloseEvent* event) {
    if (taskRunning_) {
        if (!closeStopsRunning_) {
            hide();
            event->ignore();
            return;
        }
        requestStop();
        event->ignore();
        return;
    }
    QDialog::closeEvent(event);
}

void SolveMonitorDialog::updateActionButton() {
    if (actionButton_ == nullptr) {
        return;
    }
    if (taskRunning_) {
        if (stopRequested_) {
            actionButton_->setText(gt::ui::zhText(QStringLiteral("Stopping...")));
            actionButton_->setEnabled(false);
        } else {
            actionButton_->setText(gt::ui::zhText(QStringLiteral("Stop")));
            actionButton_->setEnabled(true);
        }
    } else {
        actionButton_->setText(gt::ui::zhText(QStringLiteral("Close")));
        actionButton_->setEnabled(true);
    }
    if (actionButton_->property("stopAction").toBool() != taskRunning_) {
        // 运行期按钮承担“停止”动作，切为红色调。
        actionButton_->setProperty("stopAction", taskRunning_);
        actionButton_->style()->unpolish(actionButton_);
        actionButton_->style()->polish(actionButton_);
    }
}

void SolveMonitorDialog::requestStop() {
    if (stopRequested_) {
        return;
    }
    stopRequested_ = true;
    setStatusText(QStringLiteral("Stopping requested, waiting for a safe interruption point..."));
    updateActionButton();
    emit stopRequestedByUser();
}
