#include "SceneViewportWidget.h"
#include "ui/UiScale.h"

#include <QFontMetricsF>
#include <QLineF>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>

void SceneViewportWidget::setDrivePreview(const QVector<DrivePreview>& drives) {
    drivePreviews_ = drives;
    update();
}

namespace {
constexpr QColor accent(61, 239, 202);
constexpr QColor ink(9, 31, 39);

struct DriveLabel {
    QPointF center;
    QPointF normal;
    QString id;
    QString value;
    double gap;
};

void drawLabels(QPainter& painter, const QVector<DriveLabel>& labels, const QRectF& view,
                const QPainterPath& geometry, QVector<QRectF> placed, double ui, double fontScale) {
    QFont font(QStringLiteral("Microsoft YaHei"));
    font.setPointSizeF(8.5 * fontScale);
    font.setWeight(QFont::DemiBold);
    painter.setFont(font);
    const QFontMetricsF metrics(font);
    const QRectF bounds = view.adjusted(5 * ui, 5 * ui, -5 * ui, -5 * ui);
    for (const auto& label : labels) {
        const double inset = 8 * ui;
        const double idWidth = metrics.horizontalAdvance(label.id);
        const double suffix = label.value.isEmpty() ? 0.0 : metrics.horizontalAdvance(label.value) + 12 * ui;
        const double width = 2 * inset + idWidth + suffix;
        const double height = metrics.height() + 6 * ui;
        // Prefer the outside of the structure. Try alternate sides when another
        // selected cable, its label or the viewport edge occupies that space.
        QPointF side = label.normal;
        if (QPointF::dotProduct(side, label.center - view.center()) < 0.0) {
            side = -side;
        }
        const QPointF tangent(-side.y(), side.x());
        for (const QPointF& dir : {side, -side, tangent, -tangent}) {
            const double offset = label.gap + 0.5 * (width * std::abs(dir.x()) + height * std::abs(dir.y()));
            QRectF box(0, 0, width, height);
            box.moveCenter(label.center + offset * dir);
            const QRectF expanded = box.adjusted(-4 * ui, -4 * ui, 4 * ui, 4 * ui);
            if (!bounds.contains(box) || geometry.intersects(expanded)
                || std::any_of(placed.begin(), placed.end(), [&](const auto& r) { return r.intersects(expanded); })) {
                continue;
            }
            placed.push_back(box);
            const QPointF end(std::clamp(label.center.x(), box.left() + 3 * ui, box.right() - 3 * ui),
                              std::clamp(label.center.y(), box.top() + 3 * ui, box.bottom() - 3 * ui));
            const QLineF leader(label.center, end);
            const QPointF start = leader.pointAt(std::min(1.0, (label.gap - 16 * ui) / leader.length()));
            painter.setPen(QPen(ink, 2.5 * ui));
            painter.drawLine(start, end);
            painter.setPen(QPen(accent, ui));
            painter.drawLine(start, end);
            painter.setBrush(QColor(10, 34, 40, 248));
            painter.setPen(QPen(QColor(61, 239, 202, 184), ui));
            painter.drawRoundedRect(box, 4 * ui, 4 * ui);
            const auto textBox = box.adjusted(inset, 0, -inset, 0);
            painter.setPen(accent);
            painter.drawText(textBox, Qt::AlignLeft | Qt::AlignVCenter, label.id);
            if (!label.value.isEmpty()) {
                painter.setPen(QColor(241, 252, 252));
                painter.drawText(textBox, Qt::AlignRight | Qt::AlignVCenter, label.value);
            }
            break;
        }
    }
}

void chevron(QPainterPath& path, const QPointF& tip, const QPointF& dir, double size) {
    const QPointF back = tip - dir * size;
    const QPointF wing = QPointF(-dir.y(), dir.x()) * (0.72 * size);
    path.moveTo(back + wing);
    path.lineTo(tip);
    path.lineTo(back - wing);
}
} // namespace

void SceneViewportWidget::renderDrivePreview(QPainter& painter, const QRectF& viewRect,
                                             const ProjectionFrame& frame,
                                             const std::unordered_map<int, QPointF>& pointMap,
                                             double ui, double fontScale) const {
    using Kind = DrivePreview::Kind;
    const bool single = drivePreviews_.size() == 1;
    const bool dense = drivePreviews_.size() > 12;
    QPainterPath members;
    QPainterPath symbols;
    QHash<int, QPointF> ends;
    QVector<DriveLabel> labels;
    for (const auto& drive : drivePreviews_) {
        const auto& ids = drive.subnodeIds;
        if (ids.size() < 2) {
            continue;
        }
        // The primary axis is A1 -> A2. A polyline has one drive even when it
        // contains several spans, so put a single pair of arrows on its longest span.
        QLineF main;
        QPointF first;
        QPointF previous;
        QVector3D axisPoints[2];
        const auto count = drive.kind == Kind::Length ? ids.size() : std::size_t{2};
        QPainterPath path;
        bool complete = true;
        for (std::size_t i = 0; i < count; ++i) {
            QPointF point;
            auto* world = drive.kind == Kind::Length ? nullptr : &axisPoints[i];
            if (!tryScreenPointForSubnode(ids[i], viewRect, frame, pointMap, &point, world)) {
                complete = false;
                break;
            }
            if (i == 0) {
                first = point;
                path.moveTo(point);
            } else {
                const QLineF span(previous, point);
                if (i == 1 || span.length() > main.length()) {
                    main = span;
                }
                path.lineTo(point);
            }
            previous = point;
        }
        if (!complete) {
            continue;
        }
        members.addPath(path);
        if (!dense) {
            ends.insert(ids.front(), first);
            ends.insert(ids[count - 1], previous);
        }
        const auto center = main.center();
        const double length = main.length();
        const QPointF dir = length > 1.e-5 ? (main.p2() - main.p1()) / length : QPointF(1, 0);
        const QPointF normal(-dir.y(), dir.x());
        const double sign = drive.delta < 0.0 ? -1.0 : 1.0;
        const bool moving = std::abs(drive.delta) > 1.e-12;
        double gap = 20 * ui;
        if (drive.kind == Kind::Rotation) {
            // View coordinates project (x,y,z) to (x,-z). The sign of the depth
            // component determines the handedness of the projected rotation.
            const QVector3D axis = applyViewRotation(axisPoints[1], axisPoints[0]).normalized();
            const double depth = std::copysign(std::max(0.38, std::abs(double(axis.y()))), axis.y());
            const double radius = std::clamp(0.22 * length, 17 * ui, 26 * ui);
            const auto arcPoint = [&](double t) {
                return center + radius * (normal * std::cos(t) - dir * (depth * std::sin(t)));
            };
            if (moving && (!dense || length > 60 * ui)) {
                QPointF last = arcPoint(-2.25 * sign);
                symbols.moveTo(last);
                for (int j = 1; j <= 36; ++j) {
                    const QPointF next = arcPoint((-2.25 + 4.5 * j / 36.0) * sign);
                    symbols.lineTo(next);
                    if (j == 36) {
                        const auto along = (next - last) / QLineF(last, next).length();
                        chevron(symbols, next, along, 6 * ui);
                    }
                    last = next;
                }
                gap += radius;
            }
        } else if (moving && length >= (dense ? 76 : 40) * ui) {
            const double size = std::clamp(length / 12, 4 * ui, 7 * ui);
            if (drive.kind == Kind::Length) {
                const double offset = std::clamp(length * 0.14, 8 * ui, 21 * ui);
                for (double side : {-1.0, 1.0}) {
                    chevron(symbols, center + dir * (side * offset), dir * (side * sign), size);
                }
            } else {
                chevron(symbols, center, dir * sign, size);
                chevron(symbols, center + dir * (sign * size * 1.4), dir * sign, size);
            }
        }
        if (drivePreviews_.size() <= 8 && (single || length > 32 * ui)) {
            QString value;
            if (single && moving) {
                // Linear inputs use the model's length unit. Only angles have a fixed unit in the dialog.
                value = (sign > 0 ? QStringLiteral("+") : QString()) + QString::number(drive.delta, 'g', 6);
                if (drive.kind == Kind::Rotation) {
                    value += QStringLiteral(" rad");
                }
            }
            labels.push_back({center, normal, drive.label, value, gap});
        }
    }
    painter.save();
    painter.setClipRect(viewRect, Qt::IntersectClip);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setBrush(Qt::NoBrush);
    const auto stroke = [&](const QPainterPath& path, double width) {
        painter.setPen(QPen(ink, (width + 2.5) * ui, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.drawPath(path);
        painter.setPen(QPen(accent, width * ui, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.drawPath(path);
    };
    stroke(members, dense ? 1.9 : 2.7);
    stroke(symbols, 2.4);
    painter.setBrush(ink);
    painter.setPen(QPen(accent, 1.9 * ui));
    for (const auto& point : ends) {
        painter.drawEllipse(point, 4.6 * ui, 4.6 * ui);
    }
    if (!labels.isEmpty()) {
        drawLabels(painter, labels, viewRect, members,
                   overlayObstacleRects(viewRect, ui / gt::ui::UiScale::instance().scale()), ui, fontScale);
    }
    painter.restore();
}
