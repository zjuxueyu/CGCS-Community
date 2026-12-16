#include "export/ReportChartRenderer.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <QBuffer>
#include <QFont>
#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>
#include <QPen>

namespace gt::exporting {
namespace {

double computeNiceStep(double range, int targetTicks) {
    if (!(range > 0.0) || !std::isfinite(range)) {
        return 1.0;
    }
    const double raw = range / std::max(1, targetTicks);
    const double exp10 = std::pow(10.0, std::floor(std::log10(raw)));
    const double frac = raw / exp10;
    double niceFrac = 1.0;
    if (frac <= 1.2) {
        niceFrac = 1.0;
    } else if (frac <= 2.5) {
        niceFrac = 2.0;
    } else if (frac <= 5.5) {
        niceFrac = 5.0;
    } else {
        niceFrac = 10.0;
    }
    return niceFrac * exp10;
}

QString formatTickValue(double v, double step = 0.0) {
    if (!std::isfinite(v) || std::abs(v) < 1.0e-12) {
        return QStringLiteral("0");
    }
    const double av = std::abs(v);
    if (av >= 1.0e6 || av < 1.0e-3) {
        return QString::number(v, 'e', 2);
    }

    // 根据刻度步长智能决定小数位，避免整刻度出现冗余的 .00
    if (step > 0.0 && std::isfinite(step)) {
        if (step >= 1.0 - 1.0e-9 && std::abs(v - std::round(v)) < 1.0e-6) {
            return QString::number(static_cast<long long>(std::llround(v)));
        }
        int decimals = 0;
        if (step < 1.0) {
            decimals = std::clamp(static_cast<int>(std::ceil(-std::log10(step) - 1.0e-9)), 1, 3);
        }
        QString s = QString::number(v, 'f', decimals);
        if (s.contains(QLatin1Char('.'))) {
            while (s.endsWith(QLatin1Char('0'))) s.chop(1);
            if (s.endsWith(QLatin1Char('.'))) s.chop(1);
        }
        return s;
    }

    if (std::abs(v - std::round(v)) < 1.0e-6 && av >= 1.0) {
        return QString::number(static_cast<long long>(std::llround(v)));
    }
    if (av >= 100.0) {
        return QString::number(v, 'f', 1);
    }
    if (av >= 1.0) {
        return QString::number(v, 'f', 2);
    }
    return QString::number(v, 'f', 3);
}

// 使用像素字号，避免受操作系统 DPI 缩放影响，确保 Word 插入 A4 页面后字号严格一致、清晰可读。
QFont makeChartFontPx(int pixelSize, bool bold = false) {
    QFont font(QStringLiteral("Microsoft YaHei"));
    font.setPixelSize(std::max(10, pixelSize));
    font.setBold(bold);
    return font;
}

void drawRefLineLabel(QPainter& p,
                      const QRectF& plotRect,
                      double py,
                      const QString& label,
                      const QColor& color,
                      const QFont& font,
                      double s) {
    if (label.isEmpty()) return;
    p.setFont(font);
    const QFontMetricsF fm(font);
    const double padX = 10.0 * s;
    const double padY = 4.0 * s;
    const double w = fm.horizontalAdvance(label) + padX * 2.0;
    const double h = fm.height() + padY * 2.0;

    double topY = py - h - 6.0 * s;
    if (topY < plotRect.top() + 4.0 * s) {
        topY = py + 6.0 * s;
    }
    const QRectF badge(plotRect.right() - w - 12.0 * s, topY, w, h);

    p.save();
    p.setBrush(QColor(255, 255, 255, 238));
    p.setPen(QPen(color, std::max(1.2, 1.4 * s)));
    p.drawRoundedRect(badge, 4.0 * s, 4.0 * s);
    p.setPen(color);
    p.drawText(badge, Qt::AlignCenter, label);
    p.restore();
}

void drawChartFrameAndOuterBorder(QPainter& p, const QImage& img, const QRectF& plotRect, double s) {
    // 绘图区外框：左、底深色主轴，上、右浅色辅助框
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(203, 213, 225), std::max(1.0, 1.2 * s)));
    p.drawLine(plotRect.topLeft(), plotRect.topRight());
    p.drawLine(plotRect.topRight(), plotRect.bottomRight());

    p.setPen(QPen(QColor(51, 65, 85), std::max(1.8, 2.2 * s)));
    p.drawLine(plotRect.topLeft(), plotRect.bottomLeft());
    p.drawLine(plotRect.bottomLeft(), plotRect.bottomRight());

    // 整张图表外围细边框，在 Word 白底页面上轮廓分明
    p.setPen(QPen(QColor(209, 217, 228), std::max(1.2, 1.5 * s)));
    p.drawRect(QRectF(0.75, 0.75, img.width() - 1.5, img.height() - 1.5));
}

} // namespace

QByteArray ReportChartRenderer::encodePng(const QImage& image) {
    if (image.isNull()) {
        return {};
    }
    QByteArray bytes;
    QBuffer buffer(&bytes);
    buffer.open(QIODevice::WriteOnly);
    image.save(&buffer, "PNG");
    return bytes;
}

QImage ReportChartRenderer::renderLineChart(const QString& title,
                                            const QString& xLabel,
                                            const QString& yLabel,
                                            const QVector<LineSeries>& series,
                                            const QVector<HorizontalRefLine>& refLines,
                                            int width,
                                            int height) {
    const int W = std::max(720, width);
    const int H = std::max(420, height);
    const double s = std::clamp(std::min(W / 1440.0, H / 820.0), 0.65, 2.0);

    QImage img(W, H, QImage::Format_ARGB32_Premultiplied);
    img.fill(Qt::white);

    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setRenderHint(QPainter::TextAntialiasing, true);

    const QFont titleFont = makeChartFontPx(static_cast<int>(std::lround(28.0 * s)), true);
    const QFont axisTitleFont = makeChartFontPx(static_cast<int>(std::lround(22.0 * s)), true);
    const QFont tickFont = makeChartFontPx(static_cast<int>(std::lround(19.0 * s)), false);
    const QFont legendFont = makeChartFontPx(static_cast<int>(std::lround(19.0 * s)), false);
    const QFont refFont = makeChartFontPx(static_cast<int>(std::lround(18.0 * s)), true);

    // 标题
    const double titleTop = 18.0 * s;
    const double titleH = 42.0 * s;
    p.setFont(titleFont);
    p.setPen(QColor(27, 54, 93));
    p.drawText(QRectF(24.0 * s, titleTop, W - 48.0 * s, titleH), Qt::AlignCenter, title);

    // 收集需要展示的图例项（位于标题下方、绘图区上方居中横排，绝不遮挡曲线）
    struct LegendEntry {
        QString name;
        QColor color;
        bool dashed = false;
        bool showMarkers = false;
    };
    QVector<LegendEntry> legendEntries;
    for (const LineSeries& sr : series) {
        if (!sr.name.trimmed().isEmpty()) {
            legendEntries.push_back({sr.name.trimmed(), sr.color, sr.dashed, sr.showMarkers});
        }
    }
    for (const HorizontalRefLine& ref : refLines) {
        if (!ref.label.trimmed().isEmpty() && std::isfinite(ref.value)) {
            legendEntries.push_back({ref.label.trimmed(), ref.color, true, false});
        }
    }
    const bool showTopLegend = legendEntries.size() >= 2;

    // 统计数据范围
    double minX = std::numeric_limits<double>::infinity();
    double maxX = -std::numeric_limits<double>::infinity();
    double minY = std::numeric_limits<double>::infinity();
    double maxY = -std::numeric_limits<double>::infinity();
    for (const LineSeries& sr : series) {
        for (const QPointF& pt : sr.points) {
            if (!std::isfinite(pt.x()) || !std::isfinite(pt.y())) continue;
            minX = std::min(minX, pt.x());
            maxX = std::max(maxX, pt.x());
            minY = std::min(minY, pt.y());
            maxY = std::max(maxY, pt.y());
        }
    }
    for (const HorizontalRefLine& ref : refLines) {
        if (std::isfinite(ref.value)) {
            minY = std::min(minY, ref.value);
            maxY = std::max(maxY, ref.value);
        }
    }

    const double marginTop = showTopLegend ? (titleTop + titleH + 46.0 * s) : (titleTop + titleH + 18.0 * s);
    const double marginBottom = 96.0 * s;
    const double marginRight = 46.0 * s;

    if (!std::isfinite(minX) || !std::isfinite(minY)) {
        const QRectF emptyRect(110.0 * s, marginTop, W - 110.0 * s - marginRight, H - marginTop - marginBottom);
        p.fillRect(emptyRect, QColor(250, 252, 255));
        drawChartFrameAndOuterBorder(p, img, emptyRect, s);
        p.setFont(axisTitleFont);
        p.setPen(QColor(120, 130, 140));
        p.drawText(emptyRect, Qt::AlignCenter, QStringLiteral("无可用曲线数据"));
        return img;
    }

    if (std::abs(maxX - minX) < 1.0e-12) {
        minX -= 0.5;
        maxX += 0.5;
    }
    if (std::abs(maxY - minY) < 1.0e-12) {
        const double pad = std::max(std::abs(minY) * 0.2, 1.0);
        minY -= pad;
        maxY += pad;
    } else {
        const double padY = (maxY - minY) * 0.10;
        if (minY >= 0.0) {
            minY = std::max(0.0, minY - padY * 0.4);
        } else {
            minY -= padY;
        }
        maxY += padY;
    }

    const double stepX = computeNiceStep(maxX - minX, 7);
    const double stepY = computeNiceStep(maxY - minY, 6);
    const double axisMinX = std::floor(minX / stepX) * stepX;
    const double axisMaxX = std::ceil(maxX / stepX) * stepX;
    const double axisMinY = std::floor(minY / stepY) * stepY;
    const double axisMaxY = std::ceil(maxY / stepY) * stepY;

    // 按实际 Y 轴刻度文字宽度自适应左边距，防止刻度数字与纵轴标题重叠
    const QFontMetricsF tickFm(tickFont);
    double maxYTickW = 0.0;
    for (double y = axisMinY; y <= axisMaxY + stepY * 0.25; y += stepY) {
        maxYTickW = std::max(maxYTickW, tickFm.horizontalAdvance(formatTickValue(y, stepY)));
    }
    const double marginLeft = std::max(122.0 * s, maxYTickW + 70.0 * s);

    const QRectF plotRect(marginLeft,
                          marginTop,
                          W - marginLeft - marginRight,
                          H - marginTop - marginBottom);

    // 绘制顶部水平居中图例条
    if (showTopLegend) {
        p.setFont(legendFont);
        const QFontMetricsF lfm(legendFont);
        const double sampleW = 34.0 * s;
        const double itemGap = 28.0 * s;
        double totalW = 0.0;
        for (int i = 0; i < legendEntries.size(); ++i) {
            totalW += sampleW + 8.0 * s + lfm.horizontalAdvance(legendEntries[i].name);
            if (i + 1 < legendEntries.size()) totalW += itemGap;
        }
        const double legendCenterY = titleTop + titleH + 22.0 * s;
        double curX = (W - totalW) * 0.5;
        if (curX < marginLeft) curX = marginLeft;

        // 浅灰底胶囊框
        const QRectF legendBox(curX - 16.0 * s, legendCenterY - 15.0 * s,
                               std::min(totalW + 32.0 * s, W - curX - marginRight + 16.0 * s), 30.0 * s);
        p.setBrush(QColor(248, 250, 252));
        p.setPen(QPen(QColor(218, 226, 236), std::max(1.0, 1.0 * s)));
        p.drawRoundedRect(legendBox, 5.0 * s, 5.0 * s);

        for (const LegendEntry& item : legendEntries) {
            QPen lPen(item.color, std::max(2.2, 2.8 * s), item.dashed ? Qt::DashLine : Qt::SolidLine);
            lPen.setCapStyle(Qt::RoundCap);
            p.setPen(lPen);
            p.drawLine(QPointF(curX, legendCenterY), QPointF(curX + sampleW, legendCenterY));
            if (item.showMarkers) {
                p.setBrush(Qt::white);
                p.setPen(QPen(item.color, std::max(1.8, 2.2 * s)));
                p.drawEllipse(QPointF(curX + sampleW * 0.5, legendCenterY), 4.5 * s, 4.5 * s);
            }
            p.setPen(QColor(30, 41, 59));
            const double textW = lfm.horizontalAdvance(item.name);
            p.drawText(QRectF(curX + sampleW + 8.0 * s, legendCenterY - 14.0 * s, textW + 8.0 * s, 28.0 * s),
                       Qt::AlignLeft | Qt::AlignVCenter,
                       item.name);
            curX += sampleW + 8.0 * s + textW + itemGap;
        }
    }

    auto mapX = [&](double x) {
        return plotRect.left() + (x - axisMinX) / std::max(1.0e-15, axisMaxX - axisMinX) * plotRect.width();
    };
    auto mapY = [&](double y) {
        return plotRect.bottom() - (y - axisMinY) / std::max(1.0e-15, axisMaxY - axisMinY) * plotRect.height();
    };

    // 绘图区浅色底纹
    p.fillRect(plotRect, QColor(250, 252, 255));

    // 网格线与刻度文字
    QPen gridPen(QColor(224, 231, 240), std::max(1.0, 1.1 * s), Qt::DashLine);
    QPen tickPen(QColor(71, 85, 105), std::max(1.4, 1.6 * s));
    p.setFont(tickFont);

    for (double x = axisMinX; x <= axisMaxX + stepX * 0.25; x += stepX) {
        const double px = mapX(x);
        if (px < plotRect.left() - 1.0 || px > plotRect.right() + 1.0) continue;
        p.setPen(gridPen);
        p.drawLine(QPointF(px, plotRect.top()), QPointF(px, plotRect.bottom()));
        p.setPen(tickPen);
        p.drawLine(QPointF(px, plotRect.bottom()), QPointF(px, plotRect.bottom() + 7.0 * s));
        p.setPen(QColor(30, 41, 59));
        p.drawText(QRectF(px - 60.0 * s, plotRect.bottom() + 10.0 * s, 120.0 * s, 28.0 * s),
                   Qt::AlignHCenter | Qt::AlignTop,
                   formatTickValue(x, stepX));
    }

    for (double y = axisMinY; y <= axisMaxY + stepY * 0.25; y += stepY) {
        const double py = mapY(y);
        if (py < plotRect.top() - 1.0 || py > plotRect.bottom() + 1.0) continue;
        p.setPen(gridPen);
        p.drawLine(QPointF(plotRect.left(), py), QPointF(plotRect.right(), py));
        p.setPen(tickPen);
        p.drawLine(QPointF(plotRect.left() - 7.0 * s, py), QPointF(plotRect.left(), py));
        p.setPen(QColor(30, 41, 59));
        p.drawText(QRectF(48.0 * s, py - 15.0 * s, plotRect.left() - 60.0 * s, 30.0 * s),
                   Qt::AlignRight | Qt::AlignVCenter,
                   formatTickValue(y, stepY));
    }

    // 水平参考线与数据曲线（裁剪在绘图区内）
    p.save();
    p.setClipRect(plotRect.adjusted(1.0, 1.0, -1.0, -1.0));
    for (const HorizontalRefLine& ref : refLines) {
        if (!std::isfinite(ref.value)) continue;
        const double py = mapY(ref.value);
        QPen refPen(ref.color, std::max(2.0, 2.4 * s), Qt::DashLine);
        p.setPen(refPen);
        p.drawLine(QPointF(plotRect.left(), py), QPointF(plotRect.right(), py));
        drawRefLineLabel(p, plotRect, py, ref.label, ref.color, refFont, s);
    }

    for (const LineSeries& sr : series) {
        if (sr.points.isEmpty()) continue;
        QPen linePen(sr.color, std::max(2.6, 3.2 * s), sr.dashed ? Qt::DashLine : Qt::SolidLine);
        linePen.setJoinStyle(Qt::RoundJoin);
        linePen.setCapStyle(Qt::RoundCap);
        p.setPen(linePen);
        p.setBrush(Qt::NoBrush);

        QPainterPath path;
        bool started = false;
        for (const QPointF& pt : sr.points) {
            if (!std::isfinite(pt.x()) || !std::isfinite(pt.y())) {
                started = false;
                continue;
            }
            const QPointF sp(mapX(pt.x()), mapY(pt.y()));
            if (!started) {
                path.moveTo(sp);
                started = true;
            } else {
                path.lineTo(sp);
            }
        }
        p.drawPath(path);

        if (sr.showMarkers && sr.points.size() <= 80) {
            p.setBrush(Qt::white);
            p.setPen(QPen(sr.color, std::max(2.0, 2.4 * s)));
            const double mr = 5.0 * s;
            for (const QPointF& pt : sr.points) {
                if (!std::isfinite(pt.x()) || !std::isfinite(pt.y())) continue;
                p.drawEllipse(QPointF(mapX(pt.x()), mapY(pt.y())), mr, mr);
            }
        }
    }
    p.restore();

    // 坐标轴边框与外框
    drawChartFrameAndOuterBorder(p, img, plotRect, s);

    // X / Y 轴标题
    p.setFont(axisTitleFont);
    p.setPen(QColor(27, 54, 93));
    p.drawText(QRectF(plotRect.left(), plotRect.bottom() + 46.0 * s, plotRect.width(), 34.0 * s),
               Qt::AlignCenter,
               xLabel);

    p.save();
    p.translate(28.0 * s, plotRect.center().y());
    p.rotate(-90.0);
    p.drawText(QRectF(-plotRect.height() * 0.5, -18.0 * s, plotRect.height(), 36.0 * s), Qt::AlignCenter, yLabel);
    p.restore();

    return img;
}

QImage ReportChartRenderer::renderBarChart(const QString& title,
                                           const QString& xLabel,
                                           const QString& yLabel,
                                           const QVector<BarItem>& items,
                                           const QVector<HorizontalRefLine>& refLines,
                                           bool showValueLabels,
                                           int width,
                                           int height) {
    const int W = std::max(720, width);
    const int H = std::max(420, height);
    const double s = std::clamp(std::min(W / 1440.0, H / 800.0), 0.65, 2.0);

    QImage img(W, H, QImage::Format_ARGB32_Premultiplied);
    img.fill(Qt::white);

    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setRenderHint(QPainter::TextAntialiasing, true);

    const QFont titleFont = makeChartFontPx(static_cast<int>(std::lround(28.0 * s)), true);
    const QFont axisTitleFont = makeChartFontPx(static_cast<int>(std::lround(22.0 * s)), true);
    const QFont tickFont = makeChartFontPx(static_cast<int>(std::lround(19.0 * s)), false);
    const QFont valueFont = makeChartFontPx(static_cast<int>(std::lround(19.0 * s)), true);
    const QFont refFont = makeChartFontPx(static_cast<int>(std::lround(18.0 * s)), true);

    // 标题
    const double titleTop = 18.0 * s;
    const double titleH = 42.0 * s;
    p.setFont(titleFont);
    p.setPen(QColor(27, 54, 93));
    p.drawText(QRectF(24.0 * s, titleTop, W - 48.0 * s, titleH), Qt::AlignCenter, title);

    const double marginTop = titleTop + titleH + 22.0 * s;
    const double marginBottom = 108.0 * s;
    const double marginRight = 46.0 * s;

    if (items.isEmpty()) {
        const QRectF emptyRect(110.0 * s, marginTop, W - 110.0 * s - marginRight, H - marginTop - marginBottom);
        p.fillRect(emptyRect, QColor(250, 252, 255));
        drawChartFrameAndOuterBorder(p, img, emptyRect, s);
        p.setFont(axisTitleFont);
        p.setPen(QColor(120, 130, 140));
        p.drawText(emptyRect, Qt::AlignCenter, QStringLiteral("无可用统计数据"));
        return img;
    }

    double maxY = 0.0;
    for (const BarItem& item : items) {
        if (std::isfinite(item.value)) {
            maxY = std::max(maxY, item.value);
        }
    }
    for (const HorizontalRefLine& ref : refLines) {
        if (std::isfinite(ref.value)) {
            maxY = std::max(maxY, ref.value);
        }
    }
    if (maxY <= 0.0) {
        maxY = 1.0;
    }
    // 顶部预留 18% 余量确保柱顶数值标签完全落在绘图区内
    const double stepY = computeNiceStep(maxY * 1.18, 6);
    const double axisMaxY = std::ceil((maxY * 1.16) / stepY) * stepY;

    const QFontMetricsF tickFm(tickFont);
    double maxYTickW = 0.0;
    for (double y = 0.0; y <= axisMaxY + stepY * 0.25; y += stepY) {
        maxYTickW = std::max(maxYTickW, tickFm.horizontalAdvance(formatTickValue(y, stepY)));
    }
    const double marginLeft = std::max(118.0 * s, maxYTickW + 70.0 * s);

    const QRectF plotRect(marginLeft,
                          marginTop,
                          W - marginLeft - marginRight,
                          H - marginTop - marginBottom);

    auto mapY = [&](double y) {
        return plotRect.bottom() - (y / std::max(1.0e-15, axisMaxY)) * plotRect.height();
    };

    p.fillRect(plotRect, QColor(250, 252, 255));

    // 水平网格线与 Y 轴刻度
    QPen gridPen(QColor(224, 231, 240), std::max(1.0, 1.1 * s), Qt::DashLine);
    QPen tickPen(QColor(71, 85, 105), std::max(1.4, 1.6 * s));
    p.setFont(tickFont);
    for (double y = 0.0; y <= axisMaxY + stepY * 0.25; y += stepY) {
        const double py = mapY(y);
        if (py < plotRect.top() - 1.0 || py > plotRect.bottom() + 1.0) continue;
        p.setPen(gridPen);
        p.drawLine(QPointF(plotRect.left(), py), QPointF(plotRect.right(), py));
        p.setPen(tickPen);
        p.drawLine(QPointF(plotRect.left() - 7.0 * s, py), QPointF(plotRect.left(), py));
        p.setPen(QColor(30, 41, 59));
        p.drawText(QRectF(48.0 * s, py - 15.0 * s, plotRect.left() - 60.0 * s, 30.0 * s),
                   Qt::AlignRight | Qt::AlignVCenter,
                   formatTickValue(y, stepY));
    }

    // 柱体
    const int n = items.size();
    const double slotW = plotRect.width() / n;
    const double barW = std::clamp(slotW * 0.54, 18.0 * s, 88.0 * s);
    const QFont catFont = makeChartFontPx(static_cast<int>(std::lround((n > 10 ? 17.0 : 19.0) * s)), false);

    for (int i = 0; i < n; ++i) {
        const BarItem& item = items[i];
        const double cx = plotRect.left() + (i + 0.5) * slotW;
        const double val = std::max(0.0, std::isfinite(item.value) ? item.value : 0.0);
        const double topY = mapY(val);
        const double barH = std::max(0.0, plotRect.bottom() - topY);

        if (barH > 0.5) {
            const QRectF barRect(cx - barW * 0.5, topY, barW, barH);
            QLinearGradient barGrad(barRect.topLeft(), barRect.bottomLeft());
            barGrad.setColorAt(0.0, item.color.lighter(112));
            barGrad.setColorAt(1.0, item.color);
            p.setBrush(barGrad);
            p.setPen(QPen(item.color.darker(122), std::max(1.0, 1.2 * s)));

            const double r = std::min(4.0 * s, barH * 0.45);
            QPainterPath barPath;
            barPath.moveTo(barRect.left(), barRect.bottom());
            barPath.lineTo(barRect.left(), barRect.top() + r);
            barPath.quadTo(barRect.left(), barRect.top(), barRect.left() + r, barRect.top());
            barPath.lineTo(barRect.right() - r, barRect.top());
            barPath.quadTo(barRect.right(), barRect.top(), barRect.right(), barRect.top() + r);
            barPath.lineTo(barRect.right(), barRect.bottom());
            barPath.closeSubpath();
            p.drawPath(barPath);
        }

        if (showValueLabels && val > 0.0) {
            p.setFont(valueFont);
            p.setPen(QColor(27, 54, 93));
            const QString valText = (std::abs(val - std::round(val)) < 1.0e-6 && val >= 1.0)
                                        ? QString::number(static_cast<long long>(std::llround(val)))
                                        : formatTickValue(val);
            p.drawText(QRectF(cx - slotW * 0.55, topY - 30.0 * s, slotW * 1.10, 26.0 * s),
                       Qt::AlignHCenter | Qt::AlignBottom,
                       valText);
        }

        // X 轴类别标签
        p.setFont(catFont);
        p.setPen(QColor(30, 41, 59));
        p.drawText(QRectF(cx - slotW * 0.52, plotRect.bottom() + 10.0 * s, slotW * 1.04, 42.0 * s),
                   Qt::AlignHCenter | Qt::AlignTop | Qt::TextWordWrap,
                   item.label);
    }

    // 水平参考线
    for (const HorizontalRefLine& ref : refLines) {
        if (!std::isfinite(ref.value)) continue;
        const double py = mapY(ref.value);
        if (py < plotRect.top() || py > plotRect.bottom()) continue;
        p.setPen(QPen(ref.color, std::max(2.0, 2.4 * s), Qt::DashLine));
        p.drawLine(QPointF(plotRect.left(), py), QPointF(plotRect.right(), py));
        drawRefLineLabel(p, plotRect, py, ref.label, ref.color, refFont, s);
    }

    // 坐标轴边框（已正确清除画刷，避免覆盖柱体）
    drawChartFrameAndOuterBorder(p, img, plotRect, s);

    // 轴标题
    p.setFont(axisTitleFont);
    p.setPen(QColor(27, 54, 93));
    p.drawText(QRectF(plotRect.left(), plotRect.bottom() + 56.0 * s, plotRect.width(), 34.0 * s),
               Qt::AlignCenter,
               xLabel);

    p.save();
    p.translate(28.0 * s, plotRect.center().y());
    p.rotate(-90.0);
    p.drawText(QRectF(-plotRect.height() * 0.5, -18.0 * s, plotRect.height(), 36.0 * s), Qt::AlignCenter, yLabel);
    p.restore();

    return img;
}

} // namespace gt::exporting
