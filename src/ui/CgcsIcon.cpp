#include "ui/CgcsIcon.h"

#include <QFont>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>

#include <cmath>

namespace {

using GlyphPainter = QPainter;

void setStroke(GlyphPainter& painter, const QColor& color, qreal width = 1.6,
               Qt::PenStyle style = Qt::SolidLine) {
    painter.setPen(QPen(color, width, style, Qt::RoundCap, Qt::RoundJoin));
    painter.setBrush(Qt::NoBrush);
}

void drawNode(GlyphPainter& painter, const QPointF& point, const QColor& color, qreal radius = 1.45) {
    painter.save();
    painter.setPen(Qt::NoPen);
    painter.setBrush(color);
    painter.drawEllipse(point, radius, radius);
    painter.restore();
}

void drawArrow(GlyphPainter& painter, const QPointF& from, const QPointF& to,
               const QColor& color, qreal width = 1.6, qreal headLength = 4.4) {
    setStroke(painter, color, width);
    painter.drawLine(from, to);
    const qreal angle = std::atan2(to.y() - from.y(), to.x() - from.x());
    const qreal spread = 0.68;
    const QPointF left(to.x() - headLength * std::cos(angle - spread),
                       to.y() - headLength * std::sin(angle - spread));
    const QPointF right(to.x() - headLength * std::cos(angle + spread),
                        to.y() - headLength * std::sin(angle + spread));
    painter.save();
    painter.setPen(Qt::NoPen);
    painter.setBrush(color);
    painter.drawPolygon(QPolygonF{to, left, right});
    painter.restore();
}

void drawStructure(GlyphPainter& painter, const QColor& ink, const QColor& accent) {
    setStroke(painter, ink, 1.45);
    painter.drawLine(QPointF(5, 17), QPointF(12, 6));
    painter.drawLine(QPointF(12, 6), QPointF(19, 17));
    painter.drawLine(QPointF(5, 17), QPointF(19, 17));
    drawNode(painter, QPointF(5, 17), ink);
    drawNode(painter, QPointF(19, 17), ink);
    drawNode(painter, QPointF(12, 6), accent);
}

void drawConstraintSymbol(GlyphPainter& painter, const QColor& ink) {
    // 与绘图区约束显示保持一致：节点引线、空心支座和单一基线。
    setStroke(painter, ink, 1.55);
    painter.drawLine(QPointF(12, 3.5), QPointF(12, 9));
    painter.drawPolygon(QPolygonF{QPointF(12, 9), QPointF(6.5, 17), QPointF(17.5, 17)});
    painter.drawLine(QPointF(4, 20), QPointF(20, 20));
}

void drawGroundGrid(GlyphPainter& painter, const QColor& ink, const QColor& accent) {
    // 透视平面上的 2x2 平行四边形网格，直接表达地面区域。
    setStroke(painter, ink, 1.55);
    painter.drawPolygon(QPolygonF{QPointF(8, 5), QPointF(21, 5),
                                  QPointF(16, 18), QPointF(3, 18)});
    setStroke(painter, accent, 1.35);
    painter.drawLine(QPointF(14.5, 5), QPointF(9.5, 18));
    painter.drawLine(QPointF(5.5, 11.5), QPointF(18.5, 11.5));
}

void fillPolygon(GlyphPainter& painter, const QPolygonF& polygon, const QColor& fill) {
    painter.save();
    painter.setPen(Qt::NoPen);
    painter.setBrush(fill);
    painter.drawPolygon(polygon);
    painter.restore();
}

// 轴测立方体；highlight：0 顶面 1 左（前）面 2 右面，-1 不高亮。
void drawIsoCube(GlyphPainter& painter, const QColor& ink, const QColor& accent, int highlight,
                 qreal scale = 1.0, const QPointF& offset = QPointF()) {
    const auto p = [&](qreal x, qreal y) { return QPointF(12 + (x - 12) * scale, 12 + (y - 12) * scale) + offset; };
    const QPolygonF faces[3] = {
        QPolygonF{p(12, 3.5), p(19.5, 7.8), p(12, 12), p(4.5, 7.8)},
        QPolygonF{p(4.5, 7.8), p(12, 12), p(12, 20.5), p(4.5, 16.2)},
        QPolygonF{p(12, 12), p(19.5, 7.8), p(19.5, 16.2), p(12, 20.5)},
    };
    if (highlight >= 0 && highlight < 3) {
        QColor strong = accent;
        strong.setAlpha(150);
        fillPolygon(painter, faces[highlight], strong);
    }
    setStroke(painter, ink, 1.45);
    painter.drawPolygon(QPolygonF{p(12, 3.5), p(19.5, 7.8), p(19.5, 16.2), p(12, 20.5), p(4.5, 16.2), p(4.5, 7.8)});
    painter.drawLine(p(4.5, 7.8), p(12, 12));
    painter.drawLine(p(19.5, 7.8), p(12, 12));
    painter.drawLine(p(12, 12), p(12, 20.5));
}

void drawCurvedArrow(GlyphPainter& painter, const QRectF& rect, int startDeg, int spanDeg, const QColor& color, qreal width = 1.6) {
    setStroke(painter, color, width);
    painter.drawArc(rect, startDeg * 16, spanDeg * 16);
    const double end = (startDeg + spanDeg) * 3.14159265358979323846 / 180.0;
    const QPointF center = rect.center();
    const QPointF tip(center.x() + 0.5 * rect.width() * std::cos(end), center.y() - 0.5 * rect.height() * std::sin(end));
    // 箭头沿切线方向（逆时针为正）。
    const double sign = spanDeg >= 0 ? 1.0 : -1.0;
    const QPointF tangent(-std::sin(end) * 0.5 * rect.width() * sign, -std::cos(end) * 0.5 * rect.height() * sign);
    const double length = std::hypot(tangent.x(), tangent.y());
    if (length < 1.0e-6) {
        return;
    }
    const QPointF d = tangent / length;
    const QPointF n(-d.y(), d.x());
    painter.save();
    painter.setPen(Qt::NoPen);
    painter.setBrush(color);
    painter.drawPolygon(QPolygonF{tip + d * 2.6, tip - d * 2.2 + n * 2.6, tip - d * 2.2 - n * 2.6});
    painter.restore();
}

// 三维实体建模的命令图标（键为 “solid.” 之后的部分）。
bool drawSolidGlyph(GlyphPainter& painter, const QString& key, const QColor& ink, const QColor& accent, const QColor& fill) {
    QColor solidFill = accent;
    solidFill.setAlpha(70);
    setStroke(painter, ink, 1.45);
    // —— 基本实体 ——
    if (key == QStringLiteral("box")) {
        drawIsoCube(painter, ink, accent, 0);
    } else if (key == QStringLiteral("cylinder") || key == QStringLiteral("tube")) {
        painter.save();
        painter.setPen(QPen(ink, 1.45));
        painter.setBrush(solidFill);
        painter.drawEllipse(QRectF(5, 3.5, 14, 5.5));
        painter.restore();
        setStroke(painter, ink, 1.45);
        painter.drawLine(QPointF(5, 6.25), QPointF(5, 17.5));
        painter.drawLine(QPointF(19, 6.25), QPointF(19, 17.5));
        painter.drawArc(QRectF(5, 14.75, 14, 5.5), 180 * 16, 180 * 16);
        if (key == QStringLiteral("tube")) {
            setStroke(painter, accent, 1.4);
            painter.drawEllipse(QRectF(8.5, 4.9, 7, 2.7));
        }
    } else if (key == QStringLiteral("cone")) {
        painter.drawLine(QPointF(12, 3), QPointF(4.5, 17));
        painter.drawLine(QPointF(12, 3), QPointF(19.5, 17));
        painter.drawArc(QRectF(4.5, 14, 15, 6), 180 * 16, 180 * 16);
        setStroke(painter, ink, 1.1, Qt::DashLine);
        painter.drawArc(QRectF(4.5, 14, 15, 6), 0, 180 * 16);
        drawNode(painter, QPointF(12, 3), accent, 1.8);
    } else if (key == QStringLiteral("sphere")) {
        painter.save();
        painter.setPen(QPen(ink, 1.45));
        painter.setBrush(fill);
        painter.drawEllipse(QPointF(12, 12), 8.5, 8.5);
        painter.restore();
        setStroke(painter, accent, 1.35);
        painter.drawEllipse(QRectF(3.5, 9.5, 17, 5));
        setStroke(painter, ink, 1.1);
        painter.drawEllipse(QRectF(9.5, 3.5, 5, 17));
    } else if (key == QStringLiteral("torus")) {
        painter.save();
        painter.setPen(QPen(ink, 1.45));
        painter.setBrush(solidFill);
        QPainterPath ring;
        ring.setFillRule(Qt::OddEvenFill);
        ring.addEllipse(QRectF(2.5, 6, 19, 12));
        ring.addEllipse(QRectF(8, 9.6, 8, 4.4));
        painter.drawPath(ring);
        painter.restore();
    } else if (key == QStringLiteral("wedge")) {
        const QPolygonF top{QPointF(4, 6), QPointF(11, 3.5), QPointF(20, 15.5), QPointF(13, 18)};
        fillPolygon(painter, top, solidFill);
        setStroke(painter, ink, 1.45);
        painter.drawPolygon(QPolygonF{QPointF(4, 6), QPointF(11, 3.5), QPointF(20, 15.5), QPointF(20, 18), QPointF(13, 20.5),
                                      QPointF(4, 20.5)});
        painter.drawLine(QPointF(4, 6), QPointF(13, 18));
        painter.drawLine(QPointF(13, 18), QPointF(13, 20.5));
        painter.drawLine(QPointF(13, 18), QPointF(20, 15.5));
    } else if (key == QStringLiteral("pyramid")) {
        const QPolygonF base{QPointF(3.5, 16), QPointF(12, 12.5), QPointF(20.5, 16), QPointF(12, 20.5)};
        fillPolygon(painter, base, fill);
        painter.drawPolygon(base);
        painter.drawLine(QPointF(12, 3), QPointF(3.5, 16));
        painter.drawLine(QPointF(12, 3), QPointF(20.5, 16));
        painter.drawLine(QPointF(12, 3), QPointF(12, 20.5));
        drawNode(painter, QPointF(12, 3), accent, 1.8);
    } else if (key == QStringLiteral("ellipsoid")) {
        painter.save();
        painter.setPen(QPen(ink, 1.45));
        painter.setBrush(fill);
        painter.drawEllipse(QRectF(2.5, 6, 19, 12));
        painter.restore();
        setStroke(painter, accent, 1.3);
        painter.drawEllipse(QRectF(2.5, 10.2, 19, 3.6));
        setStroke(painter, ink, 1.1);
        painter.drawEllipse(QRectF(9.2, 6, 5.6, 12));
    // —— 二维轮廓（浅填充的平面图形）——
    } else if (key == QStringLiteral("rect")) {
        painter.save();
        painter.setPen(QPen(accent, 1.6));
        painter.setBrush(fill);
        painter.drawRect(QRectF(3.5, 6.5, 17, 11));
        painter.restore();
        drawNode(painter, QPointF(3.5, 6.5), ink, 1.6);
        drawNode(painter, QPointF(20.5, 17.5), ink, 1.6);
    } else if (key == QStringLiteral("circle")) {
        painter.save();
        painter.setPen(QPen(accent, 1.6));
        painter.setBrush(fill);
        painter.drawEllipse(QPointF(12, 12), 8.5, 8.5);
        painter.restore();
        setStroke(painter, ink, 1.2);
        painter.drawLine(QPointF(12, 12), QPointF(20.5, 12));
        drawNode(painter, QPointF(12, 12), ink, 1.6);
    } else if (key == QStringLiteral("ellipse")) {
        painter.save();
        painter.setPen(QPen(accent, 1.6));
        painter.setBrush(fill);
        painter.drawEllipse(QPointF(12, 12), 9.5, 5.8);
        painter.restore();
        setStroke(painter, ink, 1.1, Qt::DashLine);
        painter.drawLine(QPointF(2.5, 12), QPointF(21.5, 12));
        painter.drawLine(QPointF(12, 6.2), QPointF(12, 17.8));
    } else if (key == QStringLiteral("polygon")) {
        QPolygonF hexagon;
        for (int k = 0; k < 6; ++k) {
            const double angle = (90.0 + 60.0 * k) * 3.14159265358979323846 / 180.0;
            hexagon << QPointF(12 + 9.0 * std::cos(angle), 12 - 9.0 * std::sin(angle));
        }
        painter.save();
        painter.setPen(QPen(accent, 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.setBrush(fill);
        painter.drawPolygon(hexagon);
        painter.restore();
        drawNode(painter, QPointF(12, 12), ink, 1.5);
    } else if (key == QStringLiteral("annulus")) {
        painter.save();
        painter.setPen(QPen(accent, 1.6));
        QColor ringFill = accent;
        ringFill.setAlpha(80);
        painter.setBrush(ringFill);
        QPainterPath ring;
        ring.setFillRule(Qt::OddEvenFill);
        ring.addEllipse(QPointF(12, 12), 9, 9);
        ring.addEllipse(QPointF(12, 12), 5, 5);
        painter.drawPath(ring);
        painter.restore();
    } else if (key == QStringLiteral("hollowrect")) {
        painter.save();
        painter.setPen(QPen(accent, 1.6));
        QColor ringFill = accent;
        ringFill.setAlpha(80);
        painter.setBrush(ringFill);
        QPainterPath tube;
        tube.setFillRule(Qt::OddEvenFill);
        tube.addRect(QRectF(4, 4, 16, 16));
        tube.addRect(QRectF(7.5, 7.5, 9, 9));
        painter.drawPath(tube);
        painter.restore();
    } else if (key == QStringLiteral("isection")) {
        const QPolygonF section{QPointF(4, 4), QPointF(20, 4), QPointF(20, 7.5), QPointF(13.6, 7.5), QPointF(13.6, 16.5),
                                QPointF(20, 16.5), QPointF(20, 20), QPointF(4, 20), QPointF(4, 16.5), QPointF(10.4, 16.5),
                                QPointF(10.4, 7.5), QPointF(4, 7.5)};
        QColor sectionFill = accent;
        sectionFill.setAlpha(80);
        fillPolygon(painter, section, sectionFill);
        setStroke(painter, accent, 1.5);
        painter.drawPolygon(section);
    } else if (key == QStringLiteral("pline")) {
        const QPolygonF outline{QPointF(4, 18), QPointF(4, 9), QPointF(11, 4), QPointF(20, 8), QPointF(17, 19)};
        fillPolygon(painter, outline, fill);
        setStroke(painter, accent, 1.6);
        painter.drawPolygon(outline);
        for (const QPointF& point : outline) {
            drawNode(painter, point, ink, 1.55);
        }
    } else if (key == QStringLiteral("region")) {
        // 直线与圆弧首尾相连围成的拱形，填成一块面。
        QPainterPath arch;
        arch.moveTo(4, 20);
        arch.lineTo(20, 20);
        arch.lineTo(20, 12);
        arch.arcTo(QRectF(4, 4, 16, 16), 0, 180);
        arch.closeSubpath();
        QColor regionFill = accent;
        regionFill.setAlpha(110);
        painter.save();
        painter.setPen(Qt::NoPen);
        painter.setBrush(regionFill);
        painter.drawPath(arch);
        painter.restore();
        setStroke(painter, ink, 1.5);
        painter.drawPath(arch);
        for (const QPointF& point : {QPointF(4, 20), QPointF(20, 20), QPointF(20, 12), QPointF(4, 12)}) {
            drawNode(painter, point, accent, 1.7);
        }
    // —— 路径（只有线）——
    } else if (key == QStringLiteral("line")) {
        setStroke(painter, accent, 1.9);
        painter.drawLine(QPointF(4.5, 19.5), QPointF(19.5, 4.5));
        drawNode(painter, QPointF(4.5, 19.5), ink, 1.9);
        drawNode(painter, QPointF(19.5, 4.5), ink, 1.9);
    } else if (key == QStringLiteral("polypath")) {
        const QPolygonF path{QPointF(3.5, 19), QPointF(8.5, 8), QPointF(14.5, 15), QPointF(20.5, 4.5)};
        setStroke(painter, accent, 1.8);
        painter.drawPolyline(path);
        for (const QPointF& point : path) {
            drawNode(painter, point, ink, 1.6);
        }
    } else if (key == QStringLiteral("arc")) {
        setStroke(painter, accent, 1.9);
        painter.drawArc(QRectF(3.5, 6, 17, 17), 15 * 16, 150 * 16);
        drawNode(painter, QPointF(4.1, 12.3), ink, 1.7);
        drawNode(painter, QPointF(12, 6), ink, 1.7);
        drawNode(painter, QPointF(19.9, 12.3), ink, 1.7);
    } else if (key == QStringLiteral("circlepath")) {
        drawCurvedArrow(painter, QRectF(3.5, 3.5, 17, 17), 100, 300, accent, 1.8);
        drawNode(painter, QPointF(12, 12), ink, 1.4);
    } else if (key == QStringLiteral("helix")) {
        setStroke(painter, accent, 1.6);
        for (int turn = 0; turn < 3; ++turn) {
            const qreal y = 4.0 + turn * 5.0;
            painter.drawArc(QRectF(5, y, 14, 5), 180 * 16, 180 * 16);
            setStroke(painter, ink, 1.0, Qt::DotLine);
            painter.drawArc(QRectF(5, y + 2.5, 14, 5), 0, 180 * 16);
            setStroke(painter, accent, 1.6);
        }
    } else if (key == QStringLiteral("spline")) {
        QPainterPath curve;
        curve.moveTo(3.5, 17);
        curve.cubicTo(7, 3, 13, 21, 20.5, 6);
        setStroke(painter, accent, 1.8);
        painter.drawPath(curve);
        drawNode(painter, QPointF(3.5, 17), ink, 1.6);
        drawNode(painter, QPointF(12, 12.2), ink, 1.6);
        drawNode(painter, QPointF(20.5, 6), ink, 1.6);
    // —— 由轮廓生成 ——
    } else if (key == QStringLiteral("extrude")) {
        const QPolygonF base{QPointF(3, 17), QPointF(13, 17), QPointF(17, 21), QPointF(7, 21)};
        QColor baseFill = accent;
        baseFill.setAlpha(90);
        fillPolygon(painter, base, baseFill);
        setStroke(painter, accent, 1.5);
        painter.drawPolygon(base);
        setStroke(painter, ink, 1.2, Qt::DashLine);
        painter.drawPolygon(QPolygonF{QPointF(3, 6), QPointF(13, 6), QPointF(17, 10), QPointF(7, 10)});
        painter.drawLine(QPointF(3, 6), QPointF(3, 17));
        painter.drawLine(QPointF(17, 10), QPointF(17, 21));
        drawArrow(painter, QPointF(20.5, 18), QPointF(20.5, 4), ink, 1.6, 4.0);
    } else if (key == QStringLiteral("revolve")) {
        setStroke(painter, ink, 1.2, Qt::DashLine);
        painter.drawLine(QPointF(12, 2.5), QPointF(12, 21.5));
        const QPolygonF profile{QPointF(13.5, 7), QPointF(18.5, 9), QPointF(18.5, 16), QPointF(13.5, 16)};
        QColor profileFill = accent;
        profileFill.setAlpha(90);
        fillPolygon(painter, profile, profileFill);
        setStroke(painter, accent, 1.5);
        painter.drawPolygon(profile);
        drawCurvedArrow(painter, QRectF(3.5, 15.5, 17, 6), 200, 290, ink, 1.4);
    } else if (key == QStringLiteral("sweep")) {
        QPainterPath path;
        path.moveTo(5, 19);
        path.cubicTo(5, 8, 13, 4, 20.5, 5);
        setStroke(painter, ink, 1.4, Qt::DashLine);
        painter.drawPath(path);
        painter.save();
        painter.setPen(QPen(accent, 1.6));
        QColor profileFill = accent;
        profileFill.setAlpha(90);
        painter.setBrush(profileFill);
        painter.drawEllipse(QRectF(1.8, 17.5, 6.4, 3.4));
        painter.restore();
        drawArrow(painter, QPointF(15, 4.6), QPointF(20.5, 5), accent, 1.5, 3.4);
    } else if (key == QStringLiteral("loft")) {
        painter.save();
        painter.setPen(QPen(accent, 1.5));
        QColor sectionFill = accent;
        sectionFill.setAlpha(80);
        painter.setBrush(sectionFill);
        painter.drawRect(QRectF(4, 16, 16, 4.5));
        painter.drawEllipse(QRectF(7.5, 3, 9, 3.6));
        painter.restore();
        setStroke(painter, ink, 1.3);
        painter.drawLine(QPointF(4, 16), QPointF(7.5, 4.8));
        painter.drawLine(QPointF(20, 16), QPointF(16.5, 4.8));
        painter.drawLine(QPointF(12, 20.5), QPointF(12, 6.6));
    // —— 布尔 ——
    } else if (key == QStringLiteral("union") || key == QStringLiteral("subtract") || key == QStringLiteral("intersect")) {
        QPainterPath left;
        left.addEllipse(QPointF(9, 12), 6.5, 6.5);
        QPainterPath right;
        right.addEllipse(QPointF(15, 12), 6.5, 6.5);
        QColor booleanFill = accent;
        booleanFill.setAlpha(110);
        QPainterPath result = key == QStringLiteral("union")       ? left.united(right)
                              : key == QStringLiteral("subtract") ? left.subtracted(right)
                                                                   : left.intersected(right);
        painter.save();
        painter.setPen(Qt::NoPen);
        painter.setBrush(booleanFill);
        painter.drawPath(result);
        painter.restore();
        setStroke(painter, ink, 1.4);
        painter.drawEllipse(QPointF(9, 12), 6.5, 6.5);
        if (key == QStringLiteral("subtract")) {
            setStroke(painter, ink, 1.2, Qt::DashLine);
        }
        painter.drawEllipse(QPointF(15, 12), 6.5, 6.5);
    // —— 修改 ——
    } else if (key == QStringLiteral("rotate")) {
        // 3D 旋转：竖直旋转轴 + 绕轴的椭圆箭头 + 小立方体。
        drawIsoCube(painter, ink, accent, -1, 0.5, QPointF(0, 1.5));
        setStroke(painter, accent, 1.3, Qt::DashLine);
        painter.drawLine(QPointF(12, 2), QPointF(12, 22));
        drawCurvedArrow(painter, QRectF(2.5, 13.5, 19, 7), 200, 300, accent, 1.6);
    } else if (key == QStringLiteral("mirror")) {
        setStroke(painter, accent, 1.3, Qt::DashLine);
        painter.drawLine(QPointF(12, 2.5), QPointF(12, 21.5));
        const QPolygonF original{QPointF(3.5, 18), QPointF(9.5, 18), QPointF(9.5, 7)};
        setStroke(painter, ink, 1.5);
        painter.drawPolygon(original);
        const QPolygonF mirrored{QPointF(20.5, 18), QPointF(14.5, 18), QPointF(14.5, 7)};
        QColor mirroredFill = accent;
        mirroredFill.setAlpha(90);
        fillPolygon(painter, mirrored, mirroredFill);
        setStroke(painter, accent, 1.5);
        painter.drawPolygon(mirrored);
    } else if (key == QStringLiteral("scale")) {
        setStroke(painter, ink, 1.45);
        painter.drawRect(QRectF(3.5, 3.5, 17, 17));
        painter.save();
        painter.setPen(QPen(accent, 1.5));
        QColor smallFill = accent;
        smallFill.setAlpha(90);
        painter.setBrush(smallFill);
        painter.drawRect(QRectF(3.5, 13, 7.5, 7.5));
        painter.restore();
        drawArrow(painter, QPointF(11, 13), QPointF(18.5, 5.5), ink, 1.5, 3.8);
    } else if (key == QStringLiteral("array")) {
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                const QRectF cell(3.5 + column * 6.0, 3.5 + row * 6.0, 4.5, 4.5);
                if (row == 2 && column == 0) {
                    painter.save();
                    painter.setPen(QPen(ink, 1.3));
                    painter.setBrush(ink);
                    painter.drawRect(cell);
                    painter.restore();
                } else {
                    setStroke(painter, accent, 1.3);
                    painter.drawRect(cell);
                }
            }
        }
    } else if (key == QStringLiteral("fillet") || key == QStringLiteral("chamfer")) {
        setStroke(painter, ink, 1.6);
        painter.drawLine(QPointF(4, 20), QPointF(4, 11));
        painter.drawLine(QPointF(13, 4), QPointF(20, 4));
        setStroke(painter, ink, 1.0, Qt::DotLine);
        painter.drawLine(QPointF(4, 11), QPointF(4, 4));
        painter.drawLine(QPointF(4, 4), QPointF(13, 4));
        setStroke(painter, accent, 2.0);
        if (key == QStringLiteral("fillet")) {
            painter.drawArc(QRectF(4, 4, 18, 14), 90 * 16, 90 * 16);
        } else {
            painter.drawLine(QPointF(4, 11), QPointF(13, 4));
        }
    } else if (key == QStringLiteral("shell")) {
        drawIsoCube(painter, ink, accent, -1);
        // 顶面开口：内偏移的顶面轮廓。
        const QPolygonF inner{QPointF(12, 5.6), QPointF(16.4, 8.1), QPointF(12, 10.6), QPointF(7.6, 8.1)};
        QColor hollow = accent;
        hollow.setAlpha(120);
        fillPolygon(painter, inner, hollow);
        setStroke(painter, accent, 1.3);
        painter.drawPolygon(inner);
    } else if (key == QStringLiteral("slice")) {
        drawIsoCube(painter, ink, accent, -1);
        const QPolygonF plane{QPointF(2.5, 12.5), QPointF(13.5, 5.5), QPointF(21.5, 11.5), QPointF(10.5, 18.5)};
        QColor planeFill = accent;
        planeFill.setAlpha(110);
        fillPolygon(painter, plane, planeFill);
        setStroke(painter, accent, 1.4);
        painter.drawPolygon(plane);
    } else if (key == QStringLiteral("trim")) {
        // 两条剪切边之间的一段被剪掉（虚线），两边保留。
        setStroke(painter, ink, 1.6);
        painter.drawLine(QPointF(8.5, 3.5), QPointF(8.5, 20.5));
        painter.drawLine(QPointF(15.5, 3.5), QPointF(15.5, 20.5));
        setStroke(painter, accent, 2.0);
        painter.drawLine(QPointF(3.0, 12.0), QPointF(8.5, 12.0));
        painter.drawLine(QPointF(15.5, 12.0), QPointF(21.0, 12.0));
        QColor removed = accent;
        removed.setAlpha(130);
        setStroke(painter, removed, 1.5, Qt::DotLine);
        painter.drawLine(QPointF(9.5, 12.0), QPointF(14.5, 12.0));
        drawNode(painter, QPointF(8.5, 12.0), accent, 1.8);
        drawNode(painter, QPointF(15.5, 12.0), accent, 1.8);
    // —— 视图与开关 ——
    } else if (key == QStringLiteral("view.iso")) {
        drawIsoCube(painter, ink, accent, -1);
        drawNode(painter, QPointF(12, 12), accent, 2.0);
    } else if (key == QStringLiteral("view.top")) {
        drawIsoCube(painter, ink, accent, 0);
    } else if (key == QStringLiteral("view.front")) {
        drawIsoCube(painter, ink, accent, 1);
    } else if (key == QStringLiteral("view.right")) {
        drawIsoCube(painter, ink, accent, 2);
    } else if (key == QStringLiteral("snap.grid")) {
        for (int row = 0; row < 4; ++row) {
            for (int column = 0; column < 4; ++column) {
                drawNode(painter, QPointF(4.5 + column * 5.0, 4.5 + row * 5.0), ink, 1.0);
            }
        }
        setStroke(painter, accent, 1.5);
        painter.drawLine(QPointF(14.5, 9.5), QPointF(14.5, 19.5));
        painter.drawLine(QPointF(9.5, 14.5), QPointF(19.5, 14.5));
        drawNode(painter, QPointF(14.5, 14.5), accent, 2.0);
    } else if (key == QStringLiteral("snap.object")) {
        setStroke(painter, ink, 1.5);
        painter.drawLine(QPointF(3, 20), QPointF(13, 10));
        painter.drawLine(QPointF(13, 10), QPointF(21, 13));
        setStroke(painter, accent, 1.8);
        painter.drawRect(QRectF(9.5, 6.5, 7, 7));
        drawNode(painter, QPointF(13, 10), accent, 1.2);
    } else if (key == QStringLiteral("snap.face")) {
        // 动态工作平面：立方体右侧面上画着一个（实心）圆。
        drawIsoCube(painter, ink, accent, -1);
        painter.save();
        painter.translate(15.75, 14.1);
        painter.rotate(-60.0);
        QColor disc = accent;
        disc.setAlpha(170);
        painter.setPen(QPen(accent, 1.5));
        painter.setBrush(disc);
        painter.drawEllipse(QPointF(0.0, 0.0), 3.5, 2.3);
        painter.restore();
    } else if (key == QStringLiteral("anchors")) {
        drawIsoCube(painter, ink, accent, -1);
        QColor node(110, 232, 150);
        for (const QPointF& point : {QPointF(12, 3.5), QPointF(19.5, 7.8), QPointF(19.5, 16.2), QPointF(12, 20.5), QPointF(4.5, 16.2),
                                     QPointF(4.5, 7.8), QPointF(12, 12)}) {
            drawNode(painter, point, node, 1.9);
        }
    } else if (key == QStringLiteral("delete_source")) {
        // 轮廓（虚线）生成实体后被消耗。
        setStroke(painter, ink, 1.2, Qt::DashLine);
        painter.drawRect(QRectF(2.5, 12, 8, 8));
        drawIsoCube(painter, ink, accent, 0, 0.55, QPointF(4.5, -4.5));
        setStroke(painter, accent, 1.7);
        painter.drawLine(QPointF(4.5, 14), QPointF(8.5, 18));
        painter.drawLine(QPointF(8.5, 14), QPointF(4.5, 18));
    } else if (key == QStringLiteral("undo") || key == QStringLiteral("redo")) {
        const bool undo = key == QStringLiteral("undo");
        painter.save();
        if (!undo) {
            painter.translate(24, 0);
            painter.scale(-1, 1);
        }
        setStroke(painter, ink, 1.7);
        QPainterPath path;
        path.moveTo(7, 9);
        path.lineTo(14, 9);
        path.cubicTo(18.5, 9, 20.5, 12, 20.5, 14.5);
        path.cubicTo(20.5, 17, 18.5, 20, 14, 20);
        path.lineTo(10, 20);
        painter.drawPath(path);
        painter.setPen(Qt::NoPen);
        painter.setBrush(accent);
        painter.drawPolygon(QPolygonF{QPointF(3, 9), QPointF(8.5, 4.5), QPointF(8.5, 13.5)});
        painter.restore();
    } else {
        return false;
    }
    return true;
}

bool drawGlyph(GlyphPainter& painter, const QString& rawKey,
               const QColor& ink, const QColor& accent, const QColor& fill) {
    const QString key = rawKey.trimmed().toLower();
    setStroke(painter, ink);

    if (key == QStringLiteral("new project")) {
        painter.drawRoundedRect(QRectF(6, 3, 12, 18), 1.5, 1.5);
        painter.drawLine(QPointF(14, 3), QPointF(18, 7));
        painter.drawLine(QPointF(14, 3), QPointF(14, 7));
        painter.drawLine(QPointF(14, 7), QPointF(18, 7));
        setStroke(painter, accent, 1.8);
        painter.drawLine(QPointF(9, 14), QPointF(15, 14));
        painter.drawLine(QPointF(12, 11), QPointF(12, 17));
    } else if (key == QStringLiteral("project_import")) {
        QPainterPath folder;
        folder.moveTo(3, 8); folder.lineTo(9, 8); folder.lineTo(11, 10);
        folder.lineTo(21, 10); folder.lineTo(19, 20); folder.lineTo(4, 20); folder.closeSubpath();
        painter.drawPath(folder);
        drawArrow(painter, QPointF(15, 4), QPointF(10, 14), accent, 1.7);
    } else if (key == QStringLiteral("project_save") || key == QStringLiteral("save_as")) {
        setStroke(painter, ink, 1.65);
        painter.drawRoundedRect(QRectF(5, 3, 14, 18), 2, 2);
        painter.drawPolyline(QPolygonF{QPointF(8, 3), QPointF(8, 9), QPointF(16, 9), QPointF(16, 3)});
        painter.drawLine(QPointF(9, 16), QPointF(15, 16));
        if (key == QStringLiteral("save_as")) {
            setStroke(painter, accent, 1.9);
            painter.drawLine(QPointF(17.5, 14.5), QPointF(17.5, 20.5));
            painter.drawLine(QPointF(14.5, 17.5), QPointF(20.5, 17.5));
        }
    } else if (key == QStringLiteral("list")) {
        setStroke(painter, ink, 1.7);
        painter.drawLine(QPointF(4, 6), QPointF(20, 6));
        painter.drawLine(QPointF(7, 12), QPointF(20, 12));
        painter.drawLine(QPointF(10, 18), QPointF(20, 18));
    } else if (key == QStringLiteral("measure")) {
        painter.save();
        painter.translate(12, 12);
        painter.rotate(-35);
        setStroke(painter, ink, 1.6);
        painter.drawRoundedRect(QRectF(-10, -4.5, 20, 9), 1.1, 1.1);
        for (int x : {-6, -2, 2, 6}) {
            setStroke(painter, accent, 1.3);
            painter.drawLine(QPointF(x, -4.5), QPointF(x, x == -2 || x == 6 ? 0 : -1.5));
        }
        painter.restore();
    } else if (key == QStringLiteral("modelcheck")) {
        painter.drawRoundedRect(QRectF(4, 4, 16, 16), 2, 2);
        for (int y : {9, 15}) {
            setStroke(painter, accent, 1.45);
            painter.drawPolyline(QPolygonF{QPointF(6.5, y), QPointF(8, y + 1.4), QPointF(10.2, y - 1.5)});
            setStroke(painter, ink, 1.45);
            painter.drawLine(QPointF(12, y), QPointF(17.5, y));
        }
    } else if (key == QStringLiteral("result_table")) {
        painter.drawRoundedRect(QRectF(3, 4, 18, 16), 1.5, 1.5);
        painter.drawLine(QPointF(3, 9), QPointF(21, 9));
        painter.drawLine(QPointF(3, 14.5), QPointF(21, 14.5));
        setStroke(painter, accent, 1.4);
        painter.drawLine(QPointF(9, 4), QPointF(9, 20));
    } else if (key == QStringLiteral("construction_curve")) {
        painter.drawPolyline(QPolygonF{QPointF(4, 4), QPointF(4, 20), QPointF(21, 20)});
        setStroke(painter, accent, 1.8);
        painter.drawPolyline(QPolygonF{QPointF(6, 16), QPointF(10, 10), QPointF(14, 13), QPointF(19, 6)});
        for (const auto& point : {QPointF(6, 16), QPointF(10, 10), QPointF(14, 13), QPointF(19, 6)}) drawNode(painter, point, accent, 1.2);
    } else if (key == QStringLiteral("view_cube")) {
        painter.drawPolygon(QPolygonF{QPointF(12, 3), QPointF(21, 8), QPointF(21, 17),
            QPointF(12, 22), QPointF(3, 17), QPointF(3, 8)});
        painter.drawPolyline(QPolygonF{QPointF(3, 8), QPointF(12, 13), QPointF(21, 8)});
        setStroke(painter, accent, 1.6);
        painter.drawLine(QPointF(12, 13), QPointF(12, 22));
    } else if (key == QStringLiteral("fit_view")) {
        for (const auto& corner : {QPointF(4, 4), QPointF(20, 4), QPointF(4, 20), QPointF(20, 20)}) {
            painter.drawLine(corner, corner + QPointF(corner.x() < 12 ? 5 : -5, 0));
            painter.drawLine(corner, corner + QPointF(0, corner.y() < 12 ? 5 : -5));
        }
        setStroke(painter, accent, 1.5);
        painter.drawRoundedRect(QRectF(9, 9, 6, 6), 1, 1);
    } else if (key == QStringLiteral("display_eye")) {
        QPainterPath eye;
        eye.moveTo(2, 12); eye.cubicTo(7, 4, 17, 4, 22, 12);
        eye.cubicTo(17, 20, 7, 20, 2, 12);
        painter.drawPath(eye);
        setStroke(painter, accent, 1.6);
        painter.drawEllipse(QPointF(12, 12), 3, 3);
    } else if (key == QStringLiteral("viewsettings")) {
        painter.save();
        painter.translate(12, 12);
        painter.setPen(Qt::NoPen);
        painter.setBrush(ink);
        for (int tooth = 0; tooth < 8; ++tooth) {
            painter.save();
            painter.rotate(tooth * 45.0);
            painter.drawRoundedRect(QRectF(-1.35, -10.5, 2.7, 4.2), 0.6, 0.6);
            painter.restore();
        }
        painter.restore();
        setStroke(painter, ink, 1.8);
        painter.drawEllipse(QRectF(5, 5, 14, 14));
        setStroke(painter, accent, 1.8);
        painter.drawEllipse(QRectF(9.2, 9.2, 5.6, 5.6));
    } else if (key == QStringLiteral("interface_scale")) {
        for (int y : {6, 12, 18}) painter.drawLine(QPointF(4, y), QPointF(20, y));
        drawNode(painter, QPointF(9, 6), accent, 1.7);
        drawNode(painter, QPointF(16, 12), accent, 1.7);
        drawNode(painter, QPointF(11, 18), accent, 1.7);
    } else if (key == QStringLiteral("appearance")) {
        painter.drawEllipse(QRectF(3, 3, 18, 18));
        drawNode(painter, QPointF(8, 10), ink, 2.3);
        drawNode(painter, QPointF(15, 9), accent, 2.8);
        drawNode(painter, QPointF(12, 16), ink, 2.1);
    } else if (key == QStringLiteral("turned_part")) {
        painter.drawRect(QRectF(3, 6, 12, 12));
        painter.drawLine(QPointF(6, 6), QPointF(6, 18));
        setStroke(painter, accent);
        painter.drawRect(QRectF(15, 9, 6, 6));
        painter.drawLine(QPointF(12, 6), QPointF(12, 18));
    } else if (key == QStringLiteral("model_import") || key == QStringLiteral("model_export")) {
        // 导入=箭头落入托盘，导出=箭头自托盘升出：方向语义直接可辨，避免两键同貌。
        QPainterPath tray;
        tray.moveTo(4, 14);
        tray.lineTo(4, 19);
        tray.lineTo(20, 19);
        tray.lineTo(20, 14);
        painter.drawPath(tray);
        if (key == QStringLiteral("model_import")) {
            drawArrow(painter, QPointF(12, 3), QPointF(12, 14.5), accent, 1.8);
        } else {
            drawArrow(painter, QPointF(12, 14.5), QPointF(12, 3), accent, 1.8);
        }
    } else if (key == QStringLiteral("move_up") || key == QStringLiteral("move_down")) {
        const bool up = key == QStringLiteral("move_up");
        drawArrow(painter, QPointF(12, up ? 19 : 5), QPointF(12, up ? 5 : 19), ink, 1.8, 5.0);
    } else if (key == QStringLiteral("plus")) {
        setStroke(painter, accent, 1.8);
        painter.drawLine(QPointF(5, 12), QPointF(19, 12));
        painter.drawLine(QPointF(12, 5), QPointF(12, 19));
    } else if (key == QStringLiteral("add")) {
        // 新建节点：定位十字围绕单一节点，避免与“结构/单元”图标混淆。
        setStroke(painter, ink, 1.5);
        painter.drawLine(QPointF(3, 12), QPointF(7, 12));
        painter.drawLine(QPointF(17, 12), QPointF(21, 12));
        painter.drawLine(QPointF(12, 3), QPointF(12, 7));
        painter.drawLine(QPointF(12, 17), QPointF(12, 21));
        painter.drawEllipse(QPointF(12, 12), 4, 4);
        painter.save();
        painter.setPen(Qt::NoPen);
        painter.setBrush(accent);
        painter.drawEllipse(QPointF(12, 12), 2.1, 2.1);
        painter.restore();
        setStroke(painter, accent, 1.8);
        painter.drawLine(QPointF(17.5, 4.5), QPointF(22, 4.5));
        painter.drawLine(QPointF(19.75, 2.25), QPointF(19.75, 6.75));
    } else if (key == QStringLiteral("move")) {
        painter.drawLine(QPointF(12, 4), QPointF(12, 20));
        painter.drawLine(QPointF(4, 12), QPointF(20, 12));
        painter.drawPolyline(QPolygonF{QPointF(9, 7), QPointF(12, 4), QPointF(15, 7)});
        painter.drawPolyline(QPolygonF{QPointF(9, 17), QPointF(12, 20), QPointF(15, 17)});
        painter.drawPolyline(QPolygonF{QPointF(7, 9), QPointF(4, 12), QPointF(7, 15)});
        painter.drawPolyline(QPolygonF{QPointF(17, 9), QPointF(20, 12), QPointF(17, 15)});
    } else if (key == QStringLiteral("copy")) {
        painter.drawRoundedRect(QRectF(7, 4, 12, 13), 1.5, 1.5);
        painter.drawRoundedRect(QRectF(4, 8, 12, 13), 1.5, 1.5);
        setStroke(painter, accent, 1.5);
        painter.drawLine(QPointF(9, 13), QPointF(13, 13));
        painter.drawLine(QPointF(11, 11), QPointF(11, 15));
    } else if (key == QStringLiteral("element")) {
        setStroke(painter, ink, 1.9);
        painter.drawLine(QPointF(5, 18), QPointF(19, 6));
        drawNode(painter, QPointF(5, 18), accent, 1.8);
        drawNode(painter, QPointF(19, 6), accent, 1.8);
    } else if (key == QStringLiteral("axial_spring")) {
        setStroke(painter, ink, 1.55);
        painter.drawPolyline(QPolygonF{{3, 12}, {6, 12}, {7.5, 7}, {10.5, 17}, {13.5, 7},
                                       {16.5, 17}, {18, 12}, {21, 12}});
        drawNode(painter, QPointF(3, 12), accent, 1.7);
        drawNode(painter, QPointF(21, 12), accent, 1.7);
    } else if (key == QStringLiteral("beam") || key == QStringLiteral("super_element")) {
        painter.drawLine(QPointF(4, 6), QPointF(20, 6));
        painter.drawLine(QPointF(4, 18), QPointF(20, 18));
        painter.drawLine(QPointF(7, 6), QPointF(7, 18));
        painter.drawLine(QPointF(17, 6), QPointF(17, 18));
        if (key == QStringLiteral("super_element")) {
            setStroke(painter, accent, 1.3);
            painter.drawLine(QPointF(7, 6), QPointF(17, 18));
            painter.drawLine(QPointF(17, 6), QPointF(7, 18));
        }
    } else if (key == QStringLiteral("membrane")) {
        painter.save(); painter.setBrush(fill);
        painter.drawPolygon(QPolygonF{QPointF(4, 17), QPointF(8, 5), QPointF(20, 8), QPointF(17, 20)});
        painter.restore();
        setStroke(painter, accent, 1.25);
        painter.drawLine(QPointF(6, 11), QPointF(19, 14));
    } else if (key == QStringLiteral("membrane_refine")) {
        // 膜加密：三角形按边中点一分四，与“新建膜”的四边形区分。
        const QPointF a(3.5, 19.5), b(12, 4.5), c(20.5, 19.5);
        const QPointF ab = (a + b) / 2.0, bc = (b + c) / 2.0, ca = (c + a) / 2.0;
        painter.save(); painter.setBrush(fill);
        painter.drawPolygon(QPolygonF{a, b, c});
        painter.restore();
        setStroke(painter, accent, 1.3);
        painter.drawPolygon(QPolygonF{ab, bc, ca});
        drawNode(painter, ab, accent, 1.6);
        drawNode(painter, bc, accent, 1.6);
        drawNode(painter, ca, accent, 1.6);
    } else if (key == QStringLiteral("divide_cable")) {
        // “X”易读成删除，改为断开的索段+插入节点+单条切分短线。
        painter.drawLine(QPointF(3, 16), QPointF(10, 12));
        painter.drawLine(QPointF(14, 10), QPointF(21, 6));
        drawNode(painter, QPointF(12, 11), accent, 1.9);
        setStroke(painter, accent, 1.5);
        painter.drawLine(QPointF(10, 6), QPointF(14, 16));
    } else if (key == QStringLiteral("connect_cables")) {
        painter.drawRoundedRect(QRectF(3, 8, 10, 7), 3.5, 3.5);
        painter.drawRoundedRect(QRectF(11, 9, 10, 7), 3.5, 3.5);
        setStroke(painter, accent, 1.8);
        painter.drawLine(QPointF(9, 12), QPointF(15, 12));
    } else if (key == QStringLiteral("connect_nodes")) {
        painter.drawLine(QPointF(4, 5), QPointF(12, 12));
        painter.drawLine(QPointF(4, 19), QPointF(12, 12));
        painter.drawLine(QPointF(12, 12), QPointF(21, 12));
        drawNode(painter, QPointF(4, 5), ink);
        drawNode(painter, QPointF(4, 19), ink);
        drawNode(painter, QPointF(12, 12), accent, 1.9);
    } else if (key == QStringLiteral("solid_modeling")) {
        // 实体建模：轴测立方体被圆柱贯穿（布尔/拉伸意象）。
        setStroke(painter, ink, 1.45);
        painter.drawPolygon(QPolygonF{QPointF(12, 3), QPointF(20, 7.5), QPointF(20, 16.5), QPointF(12, 21),
                                      QPointF(4, 16.5), QPointF(4, 7.5)});
        painter.drawLine(QPointF(4, 7.5), QPointF(12, 12));
        painter.drawLine(QPointF(20, 7.5), QPointF(12, 12));
        painter.drawLine(QPointF(12, 12), QPointF(12, 21));
        painter.save();
        painter.setPen(QPen(accent, 1.6));
        painter.setBrush(fill);
        painter.drawEllipse(QRectF(13.2, 12.6, 6.0, 4.0));
        painter.restore();
        setStroke(painter, accent, 1.6);
        painter.drawLine(QPointF(13.2, 14.6), QPointF(13.2, 19.0));
        painter.drawLine(QPointF(19.2, 14.6), QPointF(19.2, 19.0));
        painter.drawArc(QRectF(13.2, 17.0, 6.0, 4.0), 180 * 16, 180 * 16);
    } else if (key == QStringLiteral("subnode_edit")) {
        // 子节点编辑：刚体轮廓上的节点，其中一个带加号。
        setStroke(painter, ink, 1.5);
        painter.drawRoundedRect(QRectF(3.5, 6, 14, 12), 2.5, 2.5);
        drawNode(painter, QPointF(3.5, 6), ink, 1.7);
        drawNode(painter, QPointF(17.5, 18), ink, 1.7);
        drawNode(painter, QPointF(3.5, 18), ink, 1.7);
        painter.save();
        painter.setPen(QPen(ink, 1.2));
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(QPointF(10.5, 18), 1.7, 1.7);
        painter.restore();
        drawNode(painter, QPointF(17.5, 6), accent, 2.1);
        setStroke(painter, accent, 1.8);
        painter.drawLine(QPointF(20.2, 2.2), QPointF(22.8, 2.2));
        painter.drawLine(QPointF(21.5, 0.9), QPointF(21.5, 3.5));
    } else if (key == QStringLiteral("realjoint")) {
        setStroke(painter, ink, 2.35);
        painter.drawLine(QPointF(12, 3), QPointF(12, 21));
        painter.drawLine(QPointF(3, 9), QPointF(21, 9));
        setStroke(painter, accent, 1.55);
        painter.drawRoundedRect(QRectF(8.8, 5.8, 6.4, 6.4), 1.2, 1.2);
    } else if (key == QStringLiteral("load")) {
        painter.drawLine(QPointF(4, 19), QPointF(20, 19));
        drawArrow(painter, QPointF(12, 3), QPointF(12, 15), accent, 1.8);
    } else if (key == QStringLiteral("constraint")) {
        drawConstraintSymbol(painter, ink);
    } else if (key == QStringLiteral("contact_faces")) {
        setStroke(painter, ink, 1.6);
        painter.drawEllipse(QPointF(12, 8), 5.2, 5.2);
        drawNode(painter, QPointF(12, 8), accent, 1.25);
        QPainterPath rail;
        rail.moveTo(2, 19);
        rail.cubicTo(9, 12, 15, 19, 22, 12);
        setStroke(painter, accent, 2.);
        painter.drawPath(rail);
        setStroke(painter, ink, 1.2);
        painter.drawPath(rail.translated(0, 3));
    } else if (key == QStringLiteral("contact")) {
        // 两节点相向而行，中间背靠背双弧表示接触界面。
        drawNode(painter, QPointF(5, 12), ink, 1.9);
        drawNode(painter, QPointF(19, 12), ink, 1.9);
        drawArrow(painter, QPointF(6.8, 12), QPointF(9.8, 12), accent, 1.6, 3.6);
        drawArrow(painter, QPointF(17.2, 12), QPointF(14.2, 12), accent, 1.6, 3.6);
        setStroke(painter, ink, 1.55);
        QPainterPath leftArc;
        leftArc.moveTo(10.6, 7.6);
        leftArc.quadTo(12.5, 12, 10.6, 16.4);
        painter.drawPath(leftArc);
        QPainterPath rightArc;
        rightArc.moveTo(13.4, 7.6);
        rightArc.quadTo(11.5, 12, 13.4, 16.4);
        painter.drawPath(rightArc);
    } else if (key == QStringLiteral("ground")) {
        drawGroundGrid(painter, ink, accent);
    } else if (key == QStringLiteral("group")) {
        painter.drawRoundedRect(QRectF(4, 4, 16, 16), 2, 2);
        drawNode(painter, QPointF(8, 9), accent);
        drawNode(painter, QPointF(16, 9), ink);
        drawNode(painter, QPointF(12, 16), ink);
        painter.drawLine(QPointF(8, 9), QPointF(12, 16));
        painter.drawLine(QPointF(16, 9), QPointF(12, 16));
    } else if (key == QStringLiteral("edit")) {
        // 规整的铅笔轮廓（笔身+笔帽线+笔尖）+ 高亮书写线。
        painter.save();
        painter.translate(11, 11);
        painter.rotate(45.0);
        setStroke(painter, ink, 1.5);
        painter.drawRoundedRect(QRectF(-2.2, -9, 4.4, 12.5), 1.2, 1.2);
        painter.drawLine(QPointF(-2.2, -5.8), QPointF(2.2, -5.8));
        painter.drawPolygon(QPolygonF{QPointF(-2.2, 3.5), QPointF(0, 7.6), QPointF(2.2, 3.5)});
        painter.restore();
        setStroke(painter, accent, 1.6);
        painter.drawLine(QPointF(4, 20.5), QPointF(11, 20.5));
    } else if (key == QStringLiteral("delete")) {
        painter.drawRoundedRect(QRectF(7, 7, 10, 13), 1.5, 1.5);
        painter.drawLine(QPointF(5, 7), QPointF(19, 7));
        painter.drawLine(QPointF(9, 4), QPointF(15, 4));
        painter.drawLine(QPointF(10, 10), QPointF(10, 17));
        painter.drawLine(QPointF(14, 10), QPointF(14, 17));
    } else if (key == QStringLiteral("delete_useless_nodes")) {
        painter.drawLine(QPointF(4, 6), QPointF(11, 12));
        painter.drawLine(QPointF(4, 18), QPointF(11, 12));
        drawNode(painter, QPointF(4, 6), ink);
        drawNode(painter, QPointF(4, 18), ink);
        drawNode(painter, QPointF(11, 12), ink);
        drawNode(painter, QPointF(19, 9), accent, 1.7);
        setStroke(painter, accent, 1.6);
        painter.drawLine(QPointF(17, 17), QPointF(21, 21));
        painter.drawLine(QPointF(21, 17), QPointF(17, 21));
    } else if (key == QStringLiteral("clear")) {
        // “方框+叉”易与关闭/删除混淆，改为橡皮擦+擦拭线。
        setStroke(painter, ink, 1.6);
        painter.save();
        painter.translate(13, 10);
        painter.rotate(-45.0);
        painter.drawRoundedRect(QRectF(-6, -3.5, 12, 7), 1.5, 1.5);
        painter.drawLine(QPointF(-1, -3.5), QPointF(-1, 3.5));
        painter.restore();
        setStroke(painter, accent, 1.6);
        painter.drawLine(QPointF(4, 20), QPointF(12, 20));
    } else if (key == QStringLiteral("topologyfinding")) {
        painter.drawLine(QPointF(5, 7), QPointF(12, 4));
        painter.drawLine(QPointF(5, 7), QPointF(8, 18));
        painter.drawLine(QPointF(12, 4), QPointF(19, 9));
        painter.drawLine(QPointF(8, 18), QPointF(19, 9));
        painter.drawLine(QPointF(8, 18), QPointF(18, 19));
        for (const QPointF& pt : {QPointF(5, 7), QPointF(12, 4), QPointF(19, 9), QPointF(8, 18), QPointF(18, 19)})
            drawNode(painter, pt, pt == QPointF(19, 9) ? accent : ink);
    } else if (key == QStringLiteral("formfind") || key == QStringLiteral("shape")) {
        QPainterPath curve;
        curve.moveTo(3, 16); curve.cubicTo(8, 5, 16, 5, 21, 16);
        painter.drawPath(curve);
        painter.drawLine(QPointF(3, 16), QPointF(21, 16));
        drawNode(painter, QPointF(3, 16), ink);
        drawNode(painter, QPointF(12, 8), accent);
        drawNode(painter, QPointF(21, 16), ink);
    } else if (key == QStringLiteral("forcefinding")) {
        painter.drawLine(QPointF(7, 12), QPointF(17, 12));
        drawArrow(painter, QPointF(11, 12), QPointF(3, 12), accent, 1.7);
        drawArrow(painter, QPointF(13, 12), QPointF(21, 12), accent, 1.7);
        drawNode(painter, QPointF(12, 12), ink, 1.7);
    } else if (key == QStringLiteral("occupy")) {
        // 写入模型：线框模型配确认标记，与导入/导出的箭头语义彻底分离。
        setStroke(painter, ink, 1.45);
        painter.drawRect(QRectF(3.5, 8, 10, 10));
        painter.drawPolyline(QPolygonF{QPointF(3.5, 8), QPointF(8, 3.5), QPointF(18, 3.5),
                                       QPointF(13.5, 8)});
        painter.drawLine(QPointF(13.5, 8), QPointF(18, 3.5));
        painter.drawLine(QPointF(13.5, 18), QPointF(18, 13.5));
        painter.drawLine(QPointF(18, 3.5), QPointF(18, 13.5));
        setStroke(painter, accent, 2.0);
        painter.drawPolyline(QPolygonF{QPointF(11.5, 16), QPointF(15, 19.5), QPointF(21, 11.5)});
    } else if (key == QStringLiteral("drive") || key == QStringLiteral("drivensimulation")) {
        painter.drawPolyline(QPolygonF{QPointF(4, 5), QPointF(11, 12), QPointF(4, 19)});
        setStroke(painter, accent, 1.9);
        painter.drawPolyline(QPolygonF{QPointF(11, 5), QPointF(18, 12), QPointF(11, 19)});
    } else if (key == QStringLiteral("static")) {
        painter.drawLine(QPointF(4, 20), QPointF(4, 4));
        painter.drawLine(QPointF(4, 20), QPointF(21, 20));
        painter.drawLine(QPointF(8, 18), QPointF(8, 12));
        painter.drawLine(QPointF(13, 18), QPointF(13, 7));
        setStroke(painter, accent, 1.8);
        painter.drawLine(QPointF(18, 18), QPointF(18, 4));
    } else if (key == QStringLiteral("globalstability")) {
        // 整体稳定：受压拱 + 屈曲后的虚线形状。
        QPainterPath arch;
        arch.moveTo(3, 20);
        arch.quadTo(12, 2, 21, 20);
        painter.drawPath(arch);
        painter.drawLine(QPointF(2, 20.5), QPointF(22, 20.5));
        setStroke(painter, accent, 1.8);
        painter.drawLine(QPointF(12, 2.5), QPointF(12, 8));
        painter.drawPolyline(QPolygonF{QPointF(10, 6.5), QPointF(12, 9), QPointF(14, 6.5)});
    } else if (key == QStringLiteral("modal")) {
        for (qreal radius : {4.0, 7.0, 10.0}) painter.drawArc(QRectF(12 - radius, 12 - radius, radius * 2, radius * 2), -55 * 16, 110 * 16);
        drawNode(painter, QPointF(7, 12), accent, 1.5);
    } else if (key == QStringLiteral("dynamic")) {
        QPainterPath wave;
        wave.moveTo(2, 12); wave.lineTo(6, 12); wave.lineTo(9, 5); wave.lineTo(13, 19);
        wave.lineTo(17, 8); wave.lineTo(20, 12); wave.lineTo(22, 12);
        painter.drawPath(wave);
        drawNode(painter, QPointF(13, 19), accent, 1.3);
    } else if (key == QStringLiteral("play")) {
        painter.save(); painter.setPen(Qt::NoPen); painter.setBrush(accent);
        painter.drawPolygon(QPolygonF{QPointF(7, 4), QPointF(20, 12), QPointF(7, 20)}); painter.restore();
    } else if (key == QStringLiteral("stop")) {
        painter.save(); painter.setPen(Qt::NoPen); painter.setBrush(ink);
        painter.drawRoundedRect(QRectF(6, 6, 12, 12), 1.5, 1.5); painter.restore();
    } else if (key == QStringLiteral("ai")) {
        // AI 四角星光徽标（主星描边+浅填充、伴星实心高亮），比拟物机器人更专业。
        auto sparkle = [](const QPointF& c, qreal r) {
            const qreal q = r * 0.22;
            QPainterPath star;
            star.moveTo(c.x(), c.y() - r);
            star.quadTo(c.x() + q, c.y() - q, c.x() + r, c.y());
            star.quadTo(c.x() + q, c.y() + q, c.x(), c.y() + r);
            star.quadTo(c.x() - q, c.y() + q, c.x() - r, c.y());
            star.quadTo(c.x() - q, c.y() - q, c.x(), c.y() - r);
            star.closeSubpath();
            return star;
        };
        painter.save();
        painter.setPen(QPen(ink, 1.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.setBrush(fill);
        painter.drawPath(sparkle(QPointF(10.5, 13), 8.0));
        painter.setPen(Qt::NoPen);
        painter.setBrush(accent);
        painter.drawPath(sparkle(QPointF(18.5, 5.5), 3.4));
        painter.restore();
    } else if (key == QStringLiteral("toolbox")) {
        // 扩展入口：采用通用拼图符号，表达可插接、可增加的功能模块。
        QPainterPath extensionPiece;
        extensionPiece.moveTo(4, 6);
        extensionPiece.lineTo(9, 6);
        extensionPiece.cubicTo(9, 3.8, 10.3, 2.5, 12, 2.5);
        extensionPiece.cubicTo(13.7, 2.5, 15, 3.8, 15, 6);
        extensionPiece.lineTo(20, 6);
        extensionPiece.lineTo(20, 10);
        extensionPiece.cubicTo(17.8, 10, 16.5, 11.3, 16.5, 13);
        extensionPiece.cubicTo(16.5, 14.7, 17.8, 16, 20, 16);
        extensionPiece.lineTo(20, 20);
        extensionPiece.lineTo(15, 20);
        extensionPiece.cubicTo(15, 17.8, 13.7, 16.5, 12, 16.5);
        extensionPiece.cubicTo(10.3, 16.5, 9, 17.8, 9, 20);
        extensionPiece.lineTo(4, 20);
        extensionPiece.lineTo(4, 15);
        extensionPiece.cubicTo(6.2, 15, 7.5, 13.7, 7.5, 12);
        extensionPiece.cubicTo(7.5, 10.3, 6.2, 9, 4, 9);
        extensionPiece.closeSubpath();
        painter.save();
        setStroke(painter, ink, 1.55);
        painter.setBrush(fill);
        painter.drawPath(extensionPiece);
        painter.restore();
    } else if (key == QStringLiteral("format_brush")) {
        // 竖置宽头刷子：窄柄+梯形箍+刷头+刷毛，与斜置铅笔（edit）明显区分。
        setStroke(painter, ink, 1.5);
        painter.drawRoundedRect(QRectF(10.2, 2.5, 3.6, 6.0), 1.2, 1.2);
        QPainterPath ferrule;
        ferrule.moveTo(10.2, 8.5);
        ferrule.lineTo(13.8, 8.5);
        ferrule.lineTo(16.5, 11.0);
        ferrule.lineTo(7.5, 11.0);
        ferrule.closeSubpath();
        painter.drawPath(ferrule);
        painter.drawRect(QRectF(7.5, 11.0, 9.0, 4.5));
        setStroke(painter, accent, 1.5);
        painter.drawLine(QPointF(9.0, 15.5), QPointF(9.0, 20.0));
        painter.drawLine(QPointF(12.0, 15.5), QPointF(12.0, 21.3));
        painter.drawLine(QPointF(15.0, 15.5), QPointF(15.0, 20.0));
    } else if (key == QStringLiteral("more")) {
        drawNode(painter, QPointF(6, 12), ink, 1.2);
        drawNode(painter, QPointF(12, 12), accent, 1.2);
        drawNode(painter, QPointF(18, 12), ink, 1.2);
    } else if (key.startsWith(QStringLiteral("solid."))) {
        return drawSolidGlyph(painter, key.mid(6), ink, accent, fill);
    } else if (key.startsWith(QStringLiteral("view."))) {
        const QString view = key.mid(5);
        if (view == QStringLiteral("sel")) {
            QPolygonF cursor{QPointF(5, 3), QPointF(17, 13), QPointF(12, 14), QPointF(15, 20),
                             QPointF(12, 21), QPointF(9, 15), QPointF(5, 18)};
            painter.drawPolygon(cursor);
        } else if (view == QStringLiteral("pan")) {
            // 分离的空心折线小尺寸下显散，改为实心箭头十字+中心抓点（与 move 的空心折线区分）。
            drawArrow(painter, QPointF(12, 12), QPointF(12, 3.8), ink, 1.6, 3.6);
            drawArrow(painter, QPointF(12, 12), QPointF(12, 20.2), ink, 1.6, 3.6);
            drawArrow(painter, QPointF(12, 12), QPointF(3.8, 12), ink, 1.6, 3.6);
            drawArrow(painter, QPointF(12, 12), QPointF(20.2, 12), ink, 1.6, 3.6);
            drawNode(painter, QPointF(12, 12), accent, 1.9);
        } else if (view == QStringLiteral("rot")) {
            painter.drawEllipse(QPointF(12, 12), 4, 4);
            painter.drawArc(QRectF(3, 3, 18, 18), 35 * 16, 270 * 16);
            painter.save(); painter.setPen(Qt::NoPen); painter.setBrush(accent);
            painter.drawPolygon(QPolygonF{QPointF(19, 4), QPointF(21, 10), QPointF(15, 8)}); painter.restore();
        } else if (view == QStringLiteral("zoo")) {
            // 纯放大镜只表达“放大”，补上虚线框选区点明“拉框后放大”。
            QPen marquee(ink, 1.3, Qt::CustomDashLine, Qt::FlatCap, Qt::MiterJoin);
            marquee.setDashPattern({2.0, 1.7});
            painter.setPen(marquee);
            painter.setBrush(Qt::NoBrush);
            painter.drawRect(QRectF(3, 3, 10, 8));
            setStroke(painter, ink, 1.6);
            painter.drawEllipse(QPointF(16, 16), 4.0, 4.0);
            painter.drawLine(QPointF(18.9, 18.9), QPointF(21.3, 21.3));
            setStroke(painter, accent, 1.5);
            painter.drawLine(QPointF(14.2, 16), QPointF(17.8, 16));
            painter.drawLine(QPointF(16, 14.2), QPointF(16, 17.8));
        } else if (view == QStringLiteral("fit")) {
            // “尖顶”符号语义含混，改为四支对角外扩箭头，直接表达“内容撑满视口”。
            painter.drawLine(QPointF(3, 8), QPointF(3, 3)); painter.drawLine(QPointF(3, 3), QPointF(8, 3));
            painter.drawLine(QPointF(21, 8), QPointF(21, 3)); painter.drawLine(QPointF(21, 3), QPointF(16, 3));
            painter.drawLine(QPointF(3, 16), QPointF(3, 21)); painter.drawLine(QPointF(3, 21), QPointF(8, 21));
            painter.drawLine(QPointF(21, 16), QPointF(21, 21)); painter.drawLine(QPointF(21, 21), QPointF(16, 21));
            drawArrow(painter, QPointF(10.9, 10.9), QPointF(6.7, 6.7), accent, 1.4, 3.2);
            drawArrow(painter, QPointF(13.1, 10.9), QPointF(17.3, 6.7), accent, 1.4, 3.2);
            drawArrow(painter, QPointF(10.9, 13.1), QPointF(6.7, 17.3), accent, 1.4, 3.2);
            drawArrow(painter, QPointF(13.1, 13.1), QPointF(17.3, 17.3), accent, 1.4, 3.2);
        } else if (view == QStringLiteral("sec")) {
            painter.drawLine(QPointF(5, 5), QPointF(19, 5)); painter.drawLine(QPointF(5, 19), QPointF(19, 19));
            painter.drawLine(QPointF(12, 5), QPointF(12, 19));
            setStroke(painter, accent, 1.2); painter.drawLine(QPointF(7, 8), QPointF(17, 16));
        } else {
            return false;
        }
    } else if (key.startsWith(QStringLiteral("display."))) {
        const QString display = key.mid(8).toUpper();
        if (display == QStringLiteral("ED")) {
            QFont viewFont = painter.font();
            viewFont.setFamily(QStringLiteral("Segoe UI"));
            viewFont.setPixelSize(10);
            viewFont.setBold(true);
            painter.setFont(viewFont);
            painter.setPen(ink);
            painter.drawText(QRectF(0, 1, 24, 18), Qt::AlignCenter, QStringLiteral("3D"));
            setStroke(painter, accent, 1.5);
            painter.drawLine(QPointF(6, 20), QPointF(18, 20));
        } else if (display == QStringLiteral("VIS")) {
            setStroke(painter, ink, 1.4);
            painter.drawLine(QPointF(4, 6), QPointF(20, 6));
            painter.drawLine(QPointF(4, 12), QPointF(20, 12));
            painter.drawLine(QPointF(4, 18), QPointF(20, 18));
            painter.save();
            painter.setPen(Qt::NoPen);
            painter.setBrush(accent);
            painter.drawEllipse(QPointF(9, 6), 2.2, 2.2);
            painter.drawEllipse(QPointF(15, 12), 2.2, 2.2);
            painter.drawEllipse(QPointF(11, 18), 2.2, 2.2);
            painter.restore();
        } else if (display == QStringLiteral("ND")) {
            drawStructure(painter, ink, accent);
        } else if (display == QStringLiteral("REF")) {
            setStroke(painter, ink, 1.4, Qt::DashLine); painter.drawRect(QRectF(4, 4, 16, 16));
            setStroke(painter, accent, 1.2); painter.drawLine(QPointF(6, 17), QPointF(18, 7));
        } else if (display == QStringLiteral("VAL")) {
            // 直接用 “123” 表意数值显示。
            QFont valueFont = painter.font();
            valueFont.setFamily(QStringLiteral("Segoe UI"));
            valueFont.setPixelSize(12);
            valueFont.setBold(true);
            painter.setFont(valueFont);
            painter.setPen(ink);
            painter.drawText(QRectF(0, 1, 24, 16), Qt::AlignCenter, QStringLiteral("123"));
            setStroke(painter, accent, 1.5);
            painter.drawLine(QPointF(6, 19.5), QPointF(18, 19.5));
        } else if (display == QStringLiteral("CN")) {
            drawConstraintSymbol(painter, ink);
        } else if (display == QStringLiteral("LD")) {
            painter.drawLine(QPointF(4, 19), QPointF(20, 19)); drawArrow(painter, QPointF(12, 3), QPointF(12, 15), accent, 1.8);
        } else if (display == QStringLiteral("MEM")) {
            painter.save(); painter.setBrush(fill); painter.drawPolygon(QPolygonF{QPointF(4, 17), QPointF(8, 5), QPointF(20, 8), QPointF(17, 20)}); painter.restore();
            setStroke(painter, accent, 1.2); painter.drawLine(QPointF(6, 11), QPointF(19, 14));
        } else if (display == QStringLiteral("GD")) {
            drawGroundGrid(painter, ink, accent);
        } else if (display == QStringLiteral("AX")) {
            drawArrow(painter, QPointF(7, 18), QPointF(20, 18), ink, 1.4); drawArrow(painter, QPointF(7, 18), QPointF(7, 4), accent, 1.4); drawArrow(painter, QPointF(7, 18), QPointF(15, 10), ink, 1.4);
        } else if (display == QStringLiteral("ID")) {
            // 直接用 “ID” 表意编号显示。
            QFont idFont = painter.font();
            idFont.setFamily(QStringLiteral("Segoe UI"));
            idFont.setPixelSize(12);
            idFont.setBold(true);
            painter.setFont(idFont);
            painter.setPen(ink);
            painter.drawText(QRectF(0, 1, 24, 16), Qt::AlignCenter, QStringLiteral("ID"));
            setStroke(painter, accent, 1.5);
            painter.drawLine(QPointF(6, 19.5), QPointF(18, 19.5));
        } else if (display == QStringLiteral("SEL")) {
            // 只显示选中：眼睛轮廓配高亮节点，比“方框+三角形”更直观。
            QPainterPath eye;
            eye.moveTo(2.5, 12);
            eye.cubicTo(6.5, 6.5, 17.5, 6.5, 21.5, 12);
            eye.cubicTo(17.5, 17.5, 6.5, 17.5, 2.5, 12);
            eye.closeSubpath();
            setStroke(painter, ink, 1.5);
            painter.drawPath(eye);
            painter.save();
            painter.setPen(Qt::NoPen);
            painter.setBrush(accent);
            painter.drawEllipse(QPointF(12, 12), 2.5, 2.5);
            painter.restore();
        } else if (display == QStringLiteral("SL")) {
            painter.drawLine(QPointF(4, 18), QPointF(20, 8)); drawArrow(painter, QPointF(9, 15), QPointF(18, 9), accent, 1.7);
        } else if (display == QStringLiteral("RD")) {
            painter.drawArc(QRectF(4, 4, 16, 16), 35 * 16, 285 * 16); painter.save(); painter.setPen(Qt::NoPen); painter.setBrush(accent); painter.drawPolygon(QPolygonF{QPointF(19, 4), QPointF(21, 10), QPointF(15, 8)}); painter.restore();
        } else if (display == QStringLiteral("SEC")) {
            painter.drawLine(QPointF(5, 5), QPointF(19, 5)); painter.drawLine(QPointF(5, 19), QPointF(19, 19)); painter.drawLine(QPointF(12, 5), QPointF(12, 19));
        } else {
            return false;
        }
    } else {
        return false;
    }
    return true;
}

QPixmap renderGlyph(const QString& key, const QColor& ink, const QColor& accent) {
    QPixmap pixmap(64, 64);
    pixmap.fill(Qt::transparent);
    QPainter painter(&pixmap);
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setWindow(0, 0, 24, 24);
    const QColor fill(accent.red(), accent.green(), accent.blue(), 30);
    if (!drawGlyph(painter, key, ink, accent, fill)) {
        return QPixmap();
    }
    return pixmap;
}

} // namespace

namespace gt::ui {

QIcon cgcsIcon(const QString& key) {
    const QPixmap normal = renderGlyph(key, QColor(QStringLiteral("#b7c3ce")), QColor(QStringLiteral("#44bceb")));
    if (normal.isNull()) {
        return QIcon();
    }
    const QPixmap active = renderGlyph(key, QColor(QStringLiteral("#ecf3f8")), QColor(QStringLiteral("#75d2f4")));
    const QPixmap disabled = renderGlyph(key, QColor(QStringLiteral("#596672")), QColor(QStringLiteral("#45535e")));
    const QPixmap checked = renderGlyph(key, QColor(QStringLiteral("#44bceb")), QColor(QStringLiteral("#75d2f4")));
    const QPixmap checkedActive = renderGlyph(key, QColor(QStringLiteral("#75d2f4")), QColor(QStringLiteral("#a4e2f8")));
    const QPixmap checkedDisabled = renderGlyph(key, QColor(QStringLiteral("#45535e")), QColor(QStringLiteral("#45535e")));

    QIcon icon;
    icon.addPixmap(normal, QIcon::Normal, QIcon::Off);
    icon.addPixmap(active, QIcon::Active, QIcon::Off);
    icon.addPixmap(disabled, QIcon::Disabled, QIcon::Off);
    icon.addPixmap(checked, QIcon::Normal, QIcon::On);
    icon.addPixmap(checkedActive, QIcon::Active, QIcon::On);
    icon.addPixmap(checkedDisabled, QIcon::Disabled, QIcon::On);
    return icon;
}

QCursor cgcsRotateCursor() {
    static const QCursor cursor = []() {
        QPixmap pixmap(32, 32);
        pixmap.fill(Qt::transparent);

        QPainter painter(&pixmap);
        painter.setRenderHint(QPainter::Antialiasing, true);

        QPen pen(QColor(238, 244, 248), 2.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
        painter.setPen(pen);
        painter.setBrush(QColor(238, 244, 248));

        const QRectF arcRect(6.5, 6.5, 19.0, 19.0);
        painter.drawArc(arcRect, 28 * 16, 285 * 16);

        const QPointF arrowTip(24.5, 12.5);
        const QPointF arrowBase(20.0, 8.5);
        const QPointF arrowBaseAlt(19.2, 14.1);
        QPolygonF arrowHead;
        arrowHead << arrowTip << arrowBase << arrowBaseAlt;
        painter.drawPolygon(arrowHead);

        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(QColor(110, 210, 255, 210), 1.3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.drawEllipse(QPointF(16.0, 16.0), 2.1, 2.1);
        painter.end();

        return QCursor(pixmap, 15, 15);
    }();
    return cursor;
}

} // namespace gt::ui
