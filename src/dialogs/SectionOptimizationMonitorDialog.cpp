#include "ui/UiLanguage.h"
#include <QCoreApplication>
#include "dialogs/SectionOptimizationMonitorDialog.h"

#include <QAbstractItemView>
#include <QCloseEvent>
#include <QDialog>
#include <QFile>
#include <QFileDialog>
#include <QFrame>
#include <QMessageBox>
#include <QTextStream>
#include <QGridLayout>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSizePolicy>
#include <QStringList>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <limits>

#include "ui/PlotAxisHelpers.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

namespace {

constexpr double kMinLogValue = 1.0e-16;
constexpr int kStressCanvasBaseWidth = 560;
constexpr int kStressCanvasBaseHeight = 260;
constexpr double kUtilizationBinWidth = 0.05;
constexpr double kUtilizationLowerLumpedLimit = 0.20;
constexpr double kUtilizationUpperLumpedLimit = 1.00;

double finiteOrZero(double value) {
    return std::isfinite(value) ? value : 0.0;
}

QString formatRatio(double value) {
    return QString::number(finiteOrZero(value), 'f', 3);
}

QString formatMassTon(double massKg) {
    return QString::number(finiteOrZero(massKg) / 1000.0, 'f', 3);
}

using MemberDesignCheck = gt::analysis::SectionOptimizationService::MemberDesignCheck;

QString governingLabel(const QString& governing) {
    if (governing == QStringLiteral("strength")) {
        return QStringLiteral("截面强度");
    }
    if (governing == QStringLiteral("stability")) {
        return QStringLiteral("稳定");
    }
    if (governing == QStringLiteral("slenderness")) {
        return QStringLiteral("长细比");
    }
    if (governing == QStringLiteral("local_buckling")) {
        return QStringLiteral("径厚比");
    }
    if (governing == QStringLiteral("cable_breaking")) {
        return QStringLiteral("破断力");
    }
    if (governing == QStringLiteral("nominal")) {
        return QStringLiteral("名义应力");
    }
    return governing;
}

QString memberTypeLabel(const QString& memberType) {
    if (memberType == QStringLiteral("beam")) {
        return QStringLiteral("梁");
    }
    if (memberType == QStringLiteral("cable")) {
        return QStringLiteral("索");
    }
    return QStringLiteral("杆");
}

QString designVerdict(const MemberDesignCheck& check) {
    if (check.passed) {
        return QStringLiteral("满足");
    }
    QStringList reasons;
    if (check.slack) {
        reasons.push_back(QCoreApplication::translate("CGCS", "松弛@%1").arg(check.slackLoadCase));
    }
    if (check.capacityExceeded) {
        reasons.push_back(QStringLiteral("超出截面库"));
    }
    return reasons.isEmpty() ? QCoreApplication::translate("CGCS", "不满足")
                             : QCoreApplication::translate("CGCS", "不满足（%1）").arg(reasons.join(QStringLiteral("，")));
}

const QStringList& designReportHeaders() {
    static const QStringList headers = {
        QStringLiteral("结论"), QStringLiteral("构件"), QStringLiteral("类型"), QStringLiteral("截面"),
        QStringLiteral("控制工况"), QStringLiteral("控制项"), QStringLiteral("利用率"),
        QStringLiteral("N (kN)"), QStringLiteral("M (kN·m)"), QStringLiteral("l (m)"), QStringLiteral("μ"),
        QStringLiteral("λ / [λ]"), QStringLiteral("φ"), QStringLiteral("D/t / 限值"),
        QStringLiteral("f (MPa)"), QStringLiteral("Ftk (kN)")};
    return headers;
}

QStringList designReportRow(const MemberDesignCheck& check) {
    const bool cable = check.memberType == QStringLiteral("cable");
    auto number = [](double value, int decimals) {
        return std::isfinite(value) ? QString::number(value, 'f', decimals) : QStringLiteral("—");
    };
    QString slenderness;
    QString diameterThickness;
    if (!cable && check.slenderness > 0.0) {
        slenderness = check.slendernessLimit > 0.0
                          ? QStringLiteral("%1 / %2").arg(number(check.slenderness, 1), number(check.slendernessLimit, 0))
                          : number(check.slenderness, 1);
    }
    if (!cable && check.diameterThicknessRatio > 0.0) {
        diameterThickness = check.diameterThicknessLimit > 0.0
                                ? QStringLiteral("%1 / %2").arg(number(check.diameterThicknessRatio, 1),
                                                                number(check.diameterThicknessLimit, 1))
                                : number(check.diameterThicknessRatio, 1);
    }
    return {
        designVerdict(check),
        QStringLiteral("%1 %2").arg(check.targetKind == QStringLiteral("beam") ? QStringLiteral("梁") : QStringLiteral("线"))
            .arg(check.targetId),
        memberTypeLabel(check.memberType),
        check.sectionName.isEmpty() ? QStringLiteral("（未命名）") : check.sectionName,
        check.governingLoadCase,
        governingLabel(check.governing),
        number(check.utilization, 3),
        number(check.axialForce / 1000.0, 2),
        cable ? QString() : number(check.bendingMoment / 1000.0, 2),
        number(check.length, 3),
        cable || check.effectiveLengthFactor <= 0.0 ? QString() : number(check.effectiveLengthFactor, 2),
        slenderness,
        cable || check.phi >= 1.0 ? QString() : number(check.phi, 3),
        diameterThickness,
        cable || check.designStrength <= 0.0 ? QString() : number(check.designStrength / 1.0e6, 0),
        cable ? number(check.breakingForce / 1000.0, 1) : QString()};
}

QString elementLabel(const gt::analysis::SectionOptimizationService::MonitorElementStress& item) {
    return QStringLiteral("%1 %2")
        .arg(item.targetKind == QStringLiteral("beam") ? QStringLiteral("梁") : QStringLiteral("线"))
        .arg(item.targetId);
}

struct UtilizationBin {
    QString label;
    int count = 0;
    int changedCount = 0;
};

std::vector<UtilizationBin> makeUtilizationBins() {
    std::vector<UtilizationBin> bins;
    bins.push_back(UtilizationBin{QStringLiteral("<0.20")});
    for (int idx = 4; idx < 20; ++idx) {
        const double lower = static_cast<double>(idx) * kUtilizationBinWidth;
        const double upper = lower + kUtilizationBinWidth;
        bins.push_back(UtilizationBin{QStringLiteral("%1-%2")
                                          .arg(lower, 0, 'f', 2)
                                          .arg(upper, 0, 'f', 2)});
    }
    bins.push_back(UtilizationBin{QStringLiteral(">1.00")});
    return bins;
}

int utilizationBinIndex(double utilization) {
    const double value = finiteOrZero(utilization);
    if (value < kUtilizationLowerLumpedLimit) {
        return 0;
    }
    if (value > kUtilizationUpperLumpedLimit) {
        return 17;
    }
    const int index =
        1 + static_cast<int>(std::floor((value - kUtilizationLowerLumpedLimit) / kUtilizationBinWidth));
    return std::clamp(index, 1, 16);
}

} // namespace

class SectionOptimizationStressCanvas : public QWidget {
public:
    explicit SectionOptimizationStressCanvas(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(gt::ui::dps(kStressCanvasBaseWidth, kStressCanvasBaseHeight));
    }

    void setItems(std::vector<gt::analysis::SectionOptimizationService::MonitorElementStress> items,
                  int iteration) {
        iteration_ = iteration;
        items_ = std::move(items);
        setMinimumWidth(gt::ui::dp(kStressCanvasBaseWidth));
        resize(std::max(width(), gt::ui::dp(kStressCanvasBaseWidth)),
               std::max(height(), gt::ui::dp(kStressCanvasBaseHeight)));
        update();
    }

protected:
    void paintEvent(QPaintEvent* event) override {
        QWidget::paintEvent(event);
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(30, 36, 43));

        // 先统计直方图并按最大计数文字实宽定左边距，避免大数字刻度被裁。
        std::vector<UtilizationBin> bins = makeUtilizationBins();
        int maxCount = 1;
        for (const auto& item : items_) {
            const int binIndex = utilizationBinIndex(item.utilization);
            UtilizationBin& bin = bins[static_cast<std::size_t>(binIndex)];
            ++bin.count;
            maxCount = std::max(maxCount, bin.count);
            if (item.changed) {
                ++bin.changedCount;
            }
        }

        const QFontMetricsF metrics(font());
        const qreal leftMargin = items_.empty()
                                     ? gt::ui::dp(58)
                                     : gt::ui::plotMarginForTicks(metrics,
                                                                  {QString::number(maxCount)},
                                                                  gt::ui::dp(58),
                                                                  gt::ui::dp(14));
        const QRectF plotRect = rect().adjusted(leftMargin,
                                                gt::ui::dp(36),
                                                -gt::ui::dp(18),
                                                -gt::ui::dp(62));
        painter.setPen(QPen(QColor(58, 69, 80), 1.0));
        painter.setBrush(QColor(38, 45, 53));
        painter.drawRoundedRect(plotRect.adjusted(-8, -8, 8, 8), 8.0, 8.0);
        painter.setBrush(Qt::NoBrush);
        painter.drawRect(plotRect);

        if (items_.empty()) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(plotRect, Qt::AlignCenter, QCoreApplication::translate("CGCS", "暂无利用率数据"));
            return;
        }

        auto mapCountY = [&](int count) {
            const double ratio = maxCount > 0
                                     ? std::clamp(static_cast<double>(count) / static_cast<double>(maxCount), 0.0, 1.0)
                                     : 0.0;
            return plotRect.bottom() - ratio * plotRect.height();
        };

        painter.setPen(QColor(154, 166, 178));
        for (int i = 0; i <= 4; ++i) {
            const int value = static_cast<int>(std::ceil(static_cast<double>(maxCount) * i / 4.0));
            const double y = mapCountY(value);
            if (i > 0) {
                painter.setPen(QPen(QColor(58, 68, 78, 170), 1.0));
                painter.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
            }
            painter.setPen(QColor(154, 166, 178));
            painter.drawLine(QPointF(plotRect.left() - 4, y), QPointF(plotRect.left(), y));
            painter.drawText(QRectF(gt::ui::dp(2), y - 8, plotRect.left() - gt::ui::dp(10), 16),
                             Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                             QString::number(value));
        }

        const int binCount = static_cast<int>(bins.size());
        const double histogramSlot = plotRect.width() / std::max(1, binCount);
        const double histogramBarWidth = std::max(8.0, histogramSlot * 0.64);
        for (int idx = 0; idx < binCount; ++idx) {
            const UtilizationBin& bin = bins[static_cast<std::size_t>(idx)];
            const double x = plotRect.left() + idx * histogramSlot + (histogramSlot - histogramBarWidth) * 0.5;
            const double y = mapCountY(bin.count);
            const QRectF bar(x, y, histogramBarWidth, plotRect.bottom() - y);
            const QColor color = idx == binCount - 1
                                     ? QColor(235, 106, 106)
                                     : (bin.changedCount > 0 ? QColor(240, 158, 74)
                                                             : QColor(86, 148, 235));
            painter.setPen(Qt::NoPen);
            painter.setBrush(color);
            painter.drawRect(bar);
            if (bin.count > 0) {
                painter.setPen(QColor(201, 211, 220));
                const double labelY = std::max(plotRect.top() + 2.0, y - 18.0);
                painter.drawText(QRectF(x - histogramSlot * 0.2, labelY, histogramSlot * 1.4, 16),
                                 Qt::AlignCenter,
                                 QString::number(bin.count));
            }
            painter.setPen(QColor(154, 166, 178));
            painter.save();
            painter.translate(x + histogramBarWidth * 0.5, plotRect.bottom() + 12);
            painter.rotate(-45.0);
            painter.drawText(QRectF(-72, -8, 72, 16),
                             Qt::AlignRight | Qt::AlignVCenter,
                             bin.label);
            painter.restore();
        }

    }

private:
    int iteration_ = 0;
    std::vector<gt::analysis::SectionOptimizationService::MonitorElementStress> items_;
};

class SectionOptimizationConvergenceCanvas : public QWidget {
    struct Series {
        QString loadCaseName;
        std::vector<gt::analysis::FormFindingIteration> history;
    };

public:
    explicit SectionOptimizationConvergenceCanvas(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(gt::ui::dps(420, 210));
    }

    void clearForIteration(int iteration) {
        iteration_ = iteration;
        series_.clear();
        update();
    }

    void setHistory(const std::vector<gt::analysis::FormFindingIteration>& history,
                    const QString& loadCaseName,
                    int iteration) {
        if (iteration_ != iteration) {
            series_.clear();
        }
        iteration_ = iteration;
        const QString normalizedName = loadCaseName.trimmed();
        auto it = std::find_if(series_.begin(), series_.end(), [&normalizedName](const Series& series) {
            return series.loadCaseName == normalizedName;
        });
        if (it == series_.end()) {
            series_.push_back(Series{normalizedName, history});
        } else {
            it->history = history;
        }
        update();
    }

protected:
    void paintEvent(QPaintEvent* event) override {
        QWidget::paintEvent(event);
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(30, 36, 43));

        const QRectF plotRect = rect().adjusted(gt::ui::dp(62),
                                                gt::ui::dp(34),
                                                -gt::ui::dp(18),
                                                -gt::ui::dp(42));
        painter.setPen(QPen(QColor(58, 69, 80), 1.0));
        painter.setBrush(QColor(38, 45, 53));
        painter.drawRoundedRect(plotRect.adjusted(-8, -8, 8, 8), 8.0, 8.0);
        painter.setBrush(Qt::NoBrush);
        painter.drawRect(plotRect);

        painter.setPen(QColor(201, 211, 220));
        painter.drawText(QRectF(12, 8, width() - 24, 22),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         QCoreApplication::translate("CGCS", "静力分析收敛曲线 - 第 %1 轮")
                             .arg(iteration_ > 0 ? iteration_ : 0));

        if (series_.empty()) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(plotRect, Qt::AlignCenter, QCoreApplication::translate("CGCS", "暂无收敛数据"));
            return;
        }

        double xMin = std::numeric_limits<double>::infinity();
        double xMax = -std::numeric_limits<double>::infinity();
        double yMin = std::numeric_limits<double>::infinity();
        double yMax = -std::numeric_limits<double>::infinity();
        for (const Series& series : series_) {
            for (const auto& point : series.history) {
                const double x = static_cast<double>(point.iteration);
                const double y = std::log10(std::max(kMinLogValue, finiteOrZero(point.residualNorm)));
                xMin = std::min(xMin, x);
                xMax = std::max(xMax, x);
                yMin = std::min(yMin, y);
                yMax = std::max(yMax, y);
            }
        }
        if (!std::isfinite(xMin) || !std::isfinite(xMax) || !std::isfinite(yMin) || !std::isfinite(yMax)) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(plotRect, Qt::AlignCenter, QCoreApplication::translate("CGCS", "暂无收敛数据"));
            return;
        }
        if (std::abs(xMax - xMin) < 1.0e-12) {
            xMax = xMin + 1.0;
        }
        if (std::abs(yMax - yMin) < 1.0e-12) {
            yMax += 1.0;
            yMin -= 1.0;
        }

        auto mapPoint = [&](const auto& point) {
            const double x = static_cast<double>(point.iteration);
            const double y = std::log10(std::max(kMinLogValue, finiteOrZero(point.residualNorm)));
            const double px = plotRect.left() + (x - xMin) / (xMax - xMin) * plotRect.width();
            const double py = plotRect.bottom() - (y - yMin) / (yMax - yMin) * plotRect.height();
            return QPointF(px, py);
        };

        painter.setPen(QPen(QColor(58, 68, 78, 170), 1.0));
        for (int i = 1; i < 4; ++i) {
            const double y = plotRect.top() + plotRect.height() * i / 4.0;
            painter.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
        }

        const QVector<QColor> colors = {
            QColor(86, 148, 235),
            QColor(235, 106, 106),
            QColor(52, 190, 146),
            QColor(240, 158, 74),
            QColor(158, 132, 232),
            QColor(66, 196, 219),
            QColor(129, 140, 248),
            QColor(232, 121, 168)
        };
        for (int seriesIndex = 0; seriesIndex < series_.size(); ++seriesIndex) {
            const Series& series = series_[seriesIndex];
            if (series.history.empty()) {
                continue;
            }
            QPainterPath path;
            path.moveTo(mapPoint(series.history.front()));
            for (std::size_t idx = 1; idx < series.history.size(); ++idx) {
                path.lineTo(mapPoint(series.history[idx]));
            }
            painter.setPen(QPen(colors[seriesIndex % colors.size()], 2.0));
            painter.drawPath(path);
        }

        painter.setPen(QColor(154, 166, 178));
        const qreal yTickWidth = plotRect.left() - gt::ui::dp(10);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.top() - 8, yTickWidth, 16),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         QStringLiteral("1e%1").arg(static_cast<int>(std::round(yMax))));
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.bottom() - 8, yTickWidth, 16),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         QStringLiteral("1e%1").arg(static_cast<int>(std::round(yMin))));
        painter.drawText(QRectF(plotRect.left(), height() - 24, plotRect.width(), 18),
                         Qt::AlignCenter,
                         QCoreApplication::translate("CGCS", "求解迭代"));
    }

private:
    int iteration_ = 0;
    QVector<Series> series_;
};

class SectionOptimizationMassCanvas : public QWidget {
public:
    explicit SectionOptimizationMassCanvas(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(gt::ui::dps(420, 210));
    }

    void appendPoints(const std::vector<gt::analysis::SectionOptimizationService::MonitorMassPoint>& points) {
        for (const auto& point : points) {
            if (std::isfinite(point.massKg) && point.massKg > 0.0) {
                points_.push_back(point);
            }
        }
        update();
    }

    void clear() {
        points_.clear();
        update();
    }

protected:
    void paintEvent(QPaintEvent* event) override {
        QWidget::paintEvent(event);
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(30, 36, 43));

        // 先算质量范围与刻度文字，再按文字实宽定左边距，避免大吨位数字被裁。
        double minMass = std::numeric_limits<double>::infinity();
        double maxMass = -std::numeric_limits<double>::infinity();
        for (const auto& point : points_) {
            minMass = std::min(minMass, finiteOrZero(point.massKg));
            maxMass = std::max(maxMass, finiteOrZero(point.massKg));
        }
        const bool hasValidData = !points_.empty()
                                  && std::isfinite(minMass) && std::isfinite(maxMass);
        if (hasValidData && std::abs(maxMass - minMass) < 1.0e-9) {
            maxMass += std::max(1.0, maxMass * 0.02);
            minMass = std::max(0.0, minMass - std::max(1.0, minMass * 0.02));
        }

        const QString massTopText = QStringLiteral("%1 t").arg(formatMassTon(maxMass));
        const QString massBottomText = QStringLiteral("%1 t").arg(formatMassTon(minMass));
        const QFontMetricsF metrics(font());
        const qreal leftMargin = hasValidData
                                     ? gt::ui::plotMarginForTicks(metrics,
                                                                  {massTopText, massBottomText},
                                                                  gt::ui::dp(70),
                                                                  gt::ui::dp(12))
                                     : gt::ui::dp(70);
        const QRectF plotRect = rect().adjusted(leftMargin,
                                                gt::ui::dp(34),
                                                -gt::ui::dp(18),
                                                -gt::ui::dp(42));
        painter.setPen(QPen(QColor(58, 69, 80), 1.0));
        painter.setBrush(QColor(38, 45, 53));
        painter.drawRoundedRect(plotRect.adjusted(-8, -8, 8, 8), 8.0, 8.0);
        painter.setBrush(Qt::NoBrush);
        painter.drawRect(plotRect);

        painter.setPen(QColor(201, 211, 220));
        painter.drawText(QRectF(12, 6, width() - 24, 22),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         QCoreApplication::translate("CGCS", "质量变化曲线"));

        if (!hasValidData) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(plotRect, Qt::AlignCenter, QCoreApplication::translate("CGCS", "暂无质量数据"));
            return;
        }
        const int count = static_cast<int>(points_.size());
        auto mapPoint = [&](int index, double massKg) {
            const double x = count > 1
                                 ? plotRect.left() + static_cast<double>(index) / static_cast<double>(count - 1) * plotRect.width()
                                 : plotRect.center().x();
            const double ratio = std::clamp((finiteOrZero(massKg) - minMass) / (maxMass - minMass), 0.0, 1.0);
            const double y = plotRect.bottom() - ratio * plotRect.height();
            return QPointF(x, y);
        };

        painter.setPen(QPen(QColor(58, 68, 78, 170), 1.0));
        for (int i = 1; i < 4; ++i) {
            const double y = plotRect.top() + plotRect.height() * i / 4.0;
            painter.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
        }

        QPainterPath path;
        path.moveTo(mapPoint(0, points_.front().massKg));
        for (int index = 1; index < count; ++index) {
            path.lineTo(mapPoint(index, points_[index].massKg));
        }
        painter.setPen(QPen(QColor(86, 148, 235), 2.2));
        painter.drawPath(path);
        painter.setBrush(QColor(86, 148, 235));
        for (int index = 0; index < count; ++index) {
            painter.drawEllipse(mapPoint(index, points_[index].massKg), 3.5, 3.5);
        }

        painter.setPen(QColor(154, 166, 178));
        const qreal yTickWidth = plotRect.left() - gt::ui::dp(10);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.top() - 8, yTickWidth, 16),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         massTopText);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.bottom() - 8, yTickWidth, 16),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         massBottomText);
        painter.drawText(QRectF(plotRect.left(), height() - 24, plotRect.width(), 18),
                         Qt::AlignCenter,
                         points_.back().label);
    }

private:
    std::vector<gt::analysis::SectionOptimizationService::MonitorMassPoint> points_;
};

SectionOptimizationMonitorDialog::SectionOptimizationMonitorDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "满应力优化监控"));
    setModal(false);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10));
    root->setSpacing(gt::ui::dp(6));

    auto* header = new QVBoxLayout();
    auto* title = new QLabel(QCoreApplication::translate("CGCS", "满应力优化监控"), this);
    QFont titleFont = title->font();
    titleFont.setPointSize(titleFont.pointSize() + 1);
    titleFont.setBold(true);
    title->setFont(titleFont);
    statusLabel_ = new QLabel(QCoreApplication::translate("CGCS", "等待优化开始..."), this);
    summaryLabel_ = new QLabel(QCoreApplication::translate("CGCS", "暂无迭代统计。"), this);
    summaryLabel_->setWordWrap(true);
    header->addWidget(title);
    header->addWidget(statusLabel_);
    header->addWidget(summaryLabel_);
    root->addLayout(header);

    auto* body = new QGridLayout();
    body->setSpacing(gt::ui::dp(6));

    stressCanvas_ = new SectionOptimizationStressCanvas(this);
    stressCanvas_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    convergenceCanvas_ = new SectionOptimizationConvergenceCanvas(this);
    convergenceCanvas_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    massCanvas_ = new SectionOptimizationMassCanvas(this);
    massCanvas_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

    processTable_ = new QTableWidget(this);
    processTable_->setColumnCount(8);
    const QStringList processHeaders = {
        QStringLiteral("轮次"),
        QStringLiteral("总数"),
        QStringLiteral("替换"),
        QStringLiteral("未变"),
        QStringLiteral("增大"),
        QStringLiteral("减小"),
        QStringLiteral("最大"),
        QStringLiteral("平均")
    };
    processTable_->setFont(gt::ui::scaledFont(9.0));
    processTable_->setHorizontalHeaderLabels(processHeaders);
    processTable_->verticalHeader()->setVisible(false);
    processTable_->verticalHeader()->setDefaultSectionSize(gt::ui::dp(24));
    processTable_->horizontalHeader()->setFixedHeight(gt::ui::dp(26));
    processTable_->horizontalHeader()->setStretchLastSection(false);
    processTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    processTable_->horizontalHeader()->setMinimumSectionSize(gt::ui::dp(40));
    processTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    processTable_->setSelectionMode(QAbstractItemView::NoSelection);
    processTable_->setAlternatingRowColors(true);
    processTable_->setShowGrid(false);
    processTable_->setMinimumHeight(gt::ui::dp(190));

    body->addWidget(stressCanvas_, 0, 0);
    body->addWidget(convergenceCanvas_, 0, 1);
    body->addWidget(processTable_, 1, 0);
    body->addWidget(massCanvas_, 1, 1);
    body->setColumnStretch(0, 3);
    body->setColumnStretch(1, 2);
    body->setRowStretch(0, 1);
    body->setRowStretch(1, 1);
    root->addLayout(body, 1);
    auto* buttonLayout = new QHBoxLayout();
    buttonLayout->addStretch(1);
    reportButton_ = new QPushButton(QCoreApplication::translate("CGCS", "验算报告"), this);
    reportButton_->setFont(gt::ui::scaledFont(10.0));
    reportButton_->setEnabled(false);
    reportButton_->setToolTip(QCoreApplication::translate("CGCS", "最终截面的逐构件规范验算明细（控制工况、控制项、利用率），可导出 CSV"));
    reportButton_->setVisible(!gt::ui::isEnglish());
    buttonLayout->addWidget(reportButton_);
    connect(reportButton_, &QPushButton::clicked, this, &SectionOptimizationMonitorDialog::showDesignReport);
    actionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "关闭"), this);
    actionButton_->setFont(gt::ui::scaledFont(10.0));
    buttonLayout->addWidget(actionButton_);
    root->addLayout(buttonLayout);
    connect(actionButton_, &QPushButton::clicked, this, [this]() {
        if (taskRunning_) {
            requestStop();
            return;
        }
        hide();
    });

    gt::ui::finalizeDialogWindow(this, parent, QSize(1080, 650));
    updateActionButton();
}

void SectionOptimizationMonitorDialog::resetMonitor() {
    clearStopRequested();
    taskRunning_ = false;
    if (statusLabel_ != nullptr) {
        statusLabel_->setText(QCoreApplication::translate("CGCS", "等待优化开始..."));
    }
    if (summaryLabel_ != nullptr) {
        summaryLabel_->setVisible(true);
        summaryLabel_->setText(QCoreApplication::translate("CGCS", "暂无迭代统计。"));
        summaryLabel_->setStyleSheet(QString());
    }
    if (processTable_ != nullptr) {
        processTable_->setRowCount(0);
    }
    if (massCanvas_ != nullptr) {
        massCanvas_->clear();
    }
    designChecks_.clear();
    designSummary_.clear();
    if (reportButton_ != nullptr) {
        reportButton_->setEnabled(false);
    }
    updateActionButton();
}

void SectionOptimizationMonitorDialog::applySnapshot(
    const gt::analysis::SectionOptimizationService::MonitorSnapshot& snapshot) {
    if (snapshot.phase == QStringLiteral("iteration_start") && convergenceCanvas_ != nullptr) {
        convergenceCanvas_->clearForIteration(snapshot.iteration);
    }
    if (summaryLabel_ != nullptr) {
        summaryLabel_->setVisible(true);
    }
    if (statusLabel_ != nullptr) {
        if (snapshot.phase == QStringLiteral("analysis_iteration")
            || snapshot.phase == QStringLiteral("analysis_complete")) {
            statusLabel_->setText(QCoreApplication::translate("CGCS", "第 %1 轮，正在分析工况：%2")
                                      .arg(snapshot.iteration)
                                      .arg(snapshot.loadCaseName.trimmed().isEmpty()
                                               ? QCoreApplication::translate("CGCS", "未命名")
                                               : snapshot.loadCaseName));
        } else if (snapshot.phase == QStringLiteral("iteration_complete")) {
            statusLabel_->setText(QCoreApplication::translate("CGCS", "第 %1 轮截面选配完成。").arg(snapshot.iteration));
        } else if (snapshot.phase == QStringLiteral("failed")) {
            statusLabel_->setText(QCoreApplication::translate("CGCS", "优化失败：%1").arg(snapshot.message));
        } else {
            statusLabel_->setText(snapshot.message.trimmed().isEmpty()
                                      ? QCoreApplication::translate("CGCS", "正在优化...")
                                      : snapshot.message);
        }
    }
    if (!snapshot.convergenceHistory.empty() && convergenceCanvas_ != nullptr) {
        convergenceCanvas_->setHistory(snapshot.convergenceHistory,
                                       snapshot.loadCaseName,
                                       snapshot.iteration);
    }
    if (!snapshot.elementStresses.empty() && stressCanvas_ != nullptr) {
        stressCanvas_->setItems(snapshot.elementStresses, snapshot.iteration);
    }
    if (!snapshot.massPoints.empty() && massCanvas_ != nullptr) {
        massCanvas_->appendPoints(snapshot.massPoints);
    }
    if (snapshot.stats.totalCount > 0) {
        updateStatsTable(snapshot.stats);
        if (summaryLabel_ != nullptr) {
            summaryLabel_->setVisible(true);
            summaryLabel_->setText(QCoreApplication::translate("CGCS", "第 %1 轮：目标 %2 个，替换 %3 个，增大 %4 个，减小 %5 个，未变 %6 个；最大利用率 %7，平均利用率 %8。")
                                       .arg(snapshot.stats.iteration)
                                       .arg(snapshot.stats.totalCount)
                                       .arg(snapshot.stats.changedCount)
                                       .arg(snapshot.stats.increasedSectionCount)
                                       .arg(snapshot.stats.decreasedSectionCount)
                                       .arg(snapshot.stats.unchangedCount)
                                       .arg(formatRatio(snapshot.stats.maxUtilization))
                                       .arg(formatRatio(snapshot.stats.meanUtilization)));
        }
    }
}

void SectionOptimizationMonitorDialog::setFinished(bool ok, const QString& message) {
    setTaskRunning(false);
    if (statusLabel_ != nullptr) {
        statusLabel_->setText(ok
                                  ? QCoreApplication::translate("CGCS", "优化完成：%1").arg(message)
                                  : QCoreApplication::translate("CGCS", "优化失败：%1").arg(message));
    }
}

void SectionOptimizationMonitorDialog::setDesignReport(
    const gt::analysis::SectionOptimizationService::Result& result) {
    designChecks_ = result.designChecks;
    std::stable_sort(designChecks_.begin(), designChecks_.end(),
                     [](const MemberDesignCheck& a, const MemberDesignCheck& b) {
                         if (a.passed != b.passed) {
                             return !a.passed;
                         }
                         return finiteOrZero(a.utilization) > finiteOrZero(b.utilization);
                     });
    if (designChecks_.empty()) {
        designSummary_.clear();
    } else if (result.designSatisfied) {
        designSummary_ = QCoreApplication::translate("CGCS", "验算：%1 根构件全部满足，最大利用率 %2。")
                             .arg(static_cast<int>(designChecks_.size()))
                             .arg(formatRatio(result.maxDesignUtilization));
    } else {
        designSummary_ = QCoreApplication::translate("CGCS", "验算：%1 / %2 根构件不满足，最大利用率 %3")
                             .arg(result.failedMemberCount)
                             .arg(static_cast<int>(designChecks_.size()))
                             .arg(formatRatio(result.maxDesignUtilization));
        if (result.capacityExceededCount > 0) {
            designSummary_ += QCoreApplication::translate("CGCS", "；%1 根超出截面库最大截面（需扩充截面库或调整结构）")
                                  .arg(result.capacityExceededCount);
        }
        if (result.slackCableCount > 0) {
            designSummary_ += QCoreApplication::translate("CGCS", "；%1 根索松弛（需提高预应力）").arg(result.slackCableCount);
        }
        designSummary_ += QStringLiteral("。");
    }
    if (!designSummary_.isEmpty() && !result.finalVerificationAnalyzed) {
        designSummary_ += QStringLiteral("（复核分析未完成，按最后一轮内力验算）");
    }
    if (summaryLabel_ != nullptr && !designSummary_.isEmpty()) {
        summaryLabel_->setVisible(true);
        summaryLabel_->setText(designSummary_);
        summaryLabel_->setStyleSheet(result.designSatisfied ? QString()
                                                            : QStringLiteral("color: #d9534f; font-weight: 600;"));
    }
    if (reportButton_ != nullptr) {
        reportButton_->setEnabled(!designChecks_.empty());
    }
}

void SectionOptimizationMonitorDialog::showDesignReport() {
    if (designChecks_.empty()) {
        return;
    }
    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose, true);
    dialog->setWindowTitle(QCoreApplication::translate("CGCS", "构件规范验算报告"));
    auto* layout = new QVBoxLayout(dialog);
    layout->setContentsMargins(gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10));
    auto* summary = new QLabel(designSummary_, dialog);
    summary->setWordWrap(true);
    layout->addWidget(summary);

    const QStringList& headers = designReportHeaders();
    auto* table = new QTableWidget(static_cast<int>(designChecks_.size()), headers.size(), dialog);
    table->setHorizontalHeaderLabels(headers);
    table->setFont(gt::ui::scaledFont(9.0));
    table->verticalHeader()->setVisible(false);
    table->verticalHeader()->setDefaultSectionSize(gt::ui::dp(22));
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setAlternatingRowColors(true);
    for (int row = 0; row < static_cast<int>(designChecks_.size()); ++row) {
        const MemberDesignCheck& check = designChecks_[static_cast<std::size_t>(row)];
        const QStringList values = designReportRow(check);
        for (int col = 0; col < values.size(); ++col) {
            auto* item = new QTableWidgetItem(values[col]);
            item->setTextAlignment(col <= 5 ? (Qt::AlignLeft | Qt::AlignVCenter) : (Qt::AlignRight | Qt::AlignVCenter));
            if (!check.passed && (col == 0 || col == 6)) {
                item->setForeground(QColor(217, 83, 79));
            }
            table->setItem(row, col, item);
        }
    }
    table->resizeColumnsToContents();
    layout->addWidget(table, 1);

    auto* buttons = new QHBoxLayout();
    auto* note = new QLabel(QCoreApplication::translate("CGCS", "利用率按规范限值 1.0 判定；N 拉正压负；梁的 l 为合并共线细分单元后的节点间长度。"),
                            dialog);
    note->setWordWrap(true);
    buttons->addWidget(note, 1);
    auto* exportButton = new QPushButton(QCoreApplication::translate("CGCS", "导出 CSV"), dialog);
    auto* closeButton = new QPushButton(QCoreApplication::translate("CGCS", "关闭"), dialog);
    buttons->addWidget(exportButton);
    buttons->addWidget(closeButton);
    layout->addLayout(buttons);
    connect(exportButton, &QPushButton::clicked, dialog, [this, dialog]() { exportDesignReportCsv(dialog); });
    connect(closeButton, &QPushButton::clicked, dialog, &QDialog::close);
    // 报告表格行数不定，窗口需可缩放（默认的 fixedSize 会按表格 sizeHint 锁死成很小的窗口）。
    gt::ui::finalizeDialogWindow(dialog, this, QSize(1180, 620), 18, false);
    dialog->show();
}

void SectionOptimizationMonitorDialog::exportDesignReportCsv(QWidget* parent) {
    const QString path = QFileDialog::getSaveFileName(parent,
                                                      QCoreApplication::translate("CGCS", "导出验算报告"),
                                                      QCoreApplication::translate("CGCS", "构件验算报告.csv"),
                                                      QCoreApplication::translate("CGCS", "CSV 文件 (*.csv)"));
    if (path.isEmpty()) {
        return;
    }
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        QMessageBox::warning(parent, QCoreApplication::translate("CGCS", "导出验算报告"),
                             QCoreApplication::translate("CGCS", "无法写入文件：%1").arg(path));
        return;
    }
    auto csvField = [](QString value) {
        if (value.contains(QLatin1Char(',')) || value.contains(QLatin1Char('"')) || value.contains(QLatin1Char('\n'))) {
            value.replace(QStringLiteral("\""), QStringLiteral("\"\""));
            return QStringLiteral("\"%1\"").arg(value);
        }
        return value;
    };
    QTextStream stream(&file);
    stream.setEncoding(QStringConverter::Utf8);
    stream.setGenerateByteOrderMark(true); // Excel 识别 UTF-8 中文
    if (!designSummary_.isEmpty()) {
        stream << csvField(designSummary_) << '\n';
    }
    QStringList header;
    for (const QString& value : designReportHeaders()) {
        header.push_back(csvField(value));
    }
    stream << header.join(QLatin1Char(',')) << '\n';
    for (const MemberDesignCheck& check : designChecks_) {
        QStringList fields;
        for (const QString& value : designReportRow(check)) {
            fields.push_back(csvField(value));
        }
        stream << fields.join(QLatin1Char(',')) << '\n';
    }
}

void SectionOptimizationMonitorDialog::setTaskRunning(bool running) {
    taskRunning_ = running;
    if (taskRunning_) {
        clearStopRequested();
    }
    updateActionButton();
}

bool SectionOptimizationMonitorDialog::stopRequested() const noexcept {
    return stopRequested_;
}

void SectionOptimizationMonitorDialog::clearStopRequested() {
    stopRequested_ = false;
}

void SectionOptimizationMonitorDialog::closeEvent(QCloseEvent* event) {
    if (taskRunning_) {
        hide();
        event->ignore();
        return;
    }
    QDialog::closeEvent(event);
}

void SectionOptimizationMonitorDialog::updateActionButton() {
    if (actionButton_ == nullptr) {
        return;
    }
    if (taskRunning_) {
        if (stopRequested_) {
            actionButton_->setText(QCoreApplication::translate("CGCS", "正在停止..."));
            actionButton_->setEnabled(false);
        } else {
            actionButton_->setText(QCoreApplication::translate("CGCS", "停止"));
            actionButton_->setEnabled(true);
        }
    } else {
        actionButton_->setText(QCoreApplication::translate("CGCS", "关闭"));
        actionButton_->setEnabled(true);
    }
}

void SectionOptimizationMonitorDialog::requestStop() {
    if (stopRequested_) {
        return;
    }
    stopRequested_ = true;
    if (statusLabel_ != nullptr) {
        statusLabel_->setText(QCoreApplication::translate("CGCS", "已请求停止，等待安全中断点..."));
    }
    updateActionButton();
    emit stopRequestedByUser();
}

void SectionOptimizationMonitorDialog::updateStatsTable(
    const gt::analysis::SectionOptimizationService::MonitorIterationStats& stats) {
    if (processTable_ == nullptr) {
        return;
    }
    int row = processTable_->rowCount();
    if (row > 0) {
        const QTableWidgetItem* lastIterationItem = processTable_->item(row - 1, 0);
        if (lastIterationItem != nullptr
            && lastIterationItem->text().toInt() == stats.iteration) {
            row = row - 1;
        }
    }
    if (row == processTable_->rowCount()) {
        processTable_->insertRow(row);
        processTable_->setRowHeight(row, gt::ui::dp(24));
    }
    const QStringList values = {
        QString::number(stats.iteration),
        QString::number(stats.totalCount),
        QString::number(stats.changedCount),
        QString::number(stats.unchangedCount),
        QString::number(stats.increasedSectionCount),
        QString::number(stats.decreasedSectionCount),
        formatRatio(stats.maxUtilization),
        formatRatio(stats.meanUtilization)
    };
    for (int col = 0; col < values.size(); ++col) {
        auto* item = new QTableWidgetItem(values[col]);
        item->setTextAlignment(Qt::AlignCenter);
        processTable_->setItem(row, col, item);
    }
    processTable_->scrollToBottom();
}

