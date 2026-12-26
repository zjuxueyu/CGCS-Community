#include "ui/JointDrivePreview.h"

#include "analysis/IdealJointDrive.h"
#include "model/GuiModel.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

#include <Eigen/Geometry>
#include <QApplication>
#include <QHash>
#include <QJsonObject>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>

namespace gt::ui {
namespace {
using V = Eigen::Vector3d;
using Pose = Eigen::Isometry3d;

QString label(const char* chinese, const char* english) {
    return QString::fromUtf8(isEnglish() ? english : chinese);
}

// Only angle/position commands have a kinematic interpretation. Keep the
// response of torque, velocity and power controllers in the dynamic solver.
bool positionAt(const QJsonObject& drive, double time, double& result) {
    const QString mode = drive.value("mode").toString();
    if (mode != "ideal" && mode != "position")
        return false;
    model::JointMotor motor;
    motor.points.clear();
    for (const auto& entry : drive.value("points").toArray()) {
        const auto row = entry.toArray();
        if (row.size() < 2 || !row[0].isDouble() || !row[1].isDouble())
            return false;
        const double t = row[0].toDouble(), position = row[1].toDouble();
        if (!std::isfinite(t) || !std::isfinite(position) || (!motor.points.empty() && t <= motor.points.back()[0]))
            return false;
        motor.points.push_back({t, position, 0., 0.});
    }
    if (motor.points.empty())
        return false;
    if (mode == "ideal") {
        result = analysis::idealPositionAt(motor, time);
    } else {
        result = motor.points.front()[1];
        for (size_t i = 1; i < motor.points.size(); ++i) {
            const auto& a = motor.points[i - 1];
            const auto& b = motor.points[i];
            result += (b[1] - a[1]) * std::clamp((time - a[0]) / (b[0] - a[0]), 0., 1.);
        }
    }
    return std::isfinite(result);
}

struct Joint {
    int id, a, b;
    QString name, clickAxis;
    QStringList axes;
    V origin, axis;
    QHash<QString, double> target;

    Pose relative() const {
        Pose transform = Pose::Identity();
        transform.translate(origin + axis * target.value("translation"));
        if (axes.contains("x")) {
            // Each CGCS spherical motor measures a swing-twist projection
            // 2 atan2(q_i, q_w), rather than a sequence of Euler rotations.
            Eigen::Quaterniond q(1., std::tan(.5 * target.value("x")), std::tan(.5 * target.value("y")),
                                 std::tan(.5 * target.value("z")));
            transform.rotate(q.normalized());
        } else {
            transform.rotate(Eigen::AngleAxisd(target.value("rotation"), axis));
        }
        return transform.translate(-origin);
    }
};

struct Body {
    std::vector<V> vertices;
    std::vector<std::array<int, 3>> faces;
    std::vector<int> joints;
    bool fixed = false, incoming = false;
    Pose pose = Pose::Identity();
};

struct Pin {
    int body;
    V point;
};

enum class Member { Cable, Rod, Beam };
struct Segment {
    Pin a, b;
    Member type;
};

// A node-only rigid body has no surface mesh. Show its projected pin
// envelope, with a thick segment for a collinear point set.
QPolygonF outline(QPolygonF points) {
    if (points.size() < 3)
        return points;
    std::sort(points.begin(), points.end(), [](const QPointF& a, const QPointF& b) {
        return a.x() == b.x() ? a.y() < b.y() : a.x() < b.x();
    });
    QPolygonF hull;
    for (int side = 0; side < 2; ++side) {
        const auto start = hull.size();
        for (const auto& p : points) {
            while (hull.size() >= start + 2) {
                const QPointF u = hull.back() - hull[hull.size() - 2], v = p - hull.back();
                if (u.x() * v.y() - u.y() * v.x() > 0.)
                    break;
                hull.pop_back();
            }
            hull << p;
        }
        hull.pop_back();
        std::reverse(points.begin(), points.end());
    }
    return hull;
}
} // namespace

struct JointDrivePreview::Scene {
    std::vector<Body> bodies;
    std::vector<Joint> joints;
    std::vector<Segment> segments;
    std::vector<Pin> supports;
    QHash<int, int> jointIndex;
    std::vector<std::pair<int, bool>> order;
    std::vector<std::pair<int, QPointF>> hits;
    Eigen::AlignedBox3d bounds;
    bool referenceOnly = false, hasTargets = false, dragging = false;
    double yaw = -.56, elevation = .36, zoom = 1., time = 0.;
    QPointF press, last, pan;
    int selected = -1;
    QString axis;

    explicit Scene(const model::GuiModel& model) {
        QHash<int, Pin> pins;
        for (const auto& node : model.generalizedNodes()) {
            const int index = int(bodies.size());
            auto& body = bodies.emplace_back();
            for (const auto& p : node.subnodes) {
                pins.insert(p.id, {index, p.preciseLocalCoord});
                bounds.extend(V(p.preciseLocalCoord));
            }
            if (!node.meshVertices.empty()) {
                for (const auto& v : node.meshVertices) {
                    const V point(v.x(), v.y(), v.z());
                    body.vertices.push_back(point);
                    bounds.extend(point);
                }
                for (const auto& face : node.meshFaces)
                    if (*std::min_element(face.begin(), face.end()) >= 0 &&
                        *std::max_element(face.begin(), face.end()) < int(body.vertices.size()))
                        body.faces.push_back(face);
            } else {
                for (const auto& p : node.subnodes)
                    body.vertices.push_back(p.preciseLocalCoord);
            }
        }
        for (const auto& c : model.constraints()) {
            if (c.type.compare("Support", Qt::CaseInsensitive) == 0 && !c.subnodeIds.empty() &&
                pins.contains(c.subnodeIds.front())) {
                const auto support = pins.value(c.subnodeIds.front());
                bodies[support.body].fixed = true;
                supports.push_back(support);
            }
        }
        for (const auto& c : model.constraints()) {
            const auto axes = model::jointMotorAxes(c.type);
            if (axes.isEmpty())
                continue;
            const auto& ids = c.subnodeIds;
            const bool ball = axes.contains("x");
            if (ids.size() < (ball ? 2u : 4u) ||
                std::any_of(ids.begin(), ids.end(), [&](int id) { return !pins.contains(id); })) {
                referenceOnly = true;
                continue;
            }
            const Pin a = pins.value(ids[0]), b = pins.value(ids[ball ? 1 : 2]);
            Joint joint{c.id, a.body, b.body, c.name, axes.front(), axes, a.point, V::UnitZ(), {}};
            if (!ball) {
                const Pin a2 = pins.value(ids[1]), b2 = pins.value(ids[3]);
                auto compatible = [&](int i, int j) {
                    return i == j || (bodies[i].fixed && bodies[j].fixed);
                };
                joint.origin = (a.point + a2.point) * .5;
                joint.axis = (a2.point - a.point).normalized();
                if (!compatible(a.body, a2.body) || !compatible(b.body, b2.body) || joint.axis.isZero())
                    referenceOnly = true;
            }
            const int i = int(joints.size());
            jointIndex.insert(c.id, i);
            bodies[a.body].joints.push_back(i);
            bodies[b.body].joints.push_back(i);
            bodies[b.body].incoming = true;
            joints.push_back(std::move(joint));
        }
        auto segment = [&](int a, int b, Member type) {
            if (pins.contains(a) && pins.contains(b))
                segments.push_back({pins.value(a), pins.value(b), type});
        };
        for (const auto& beam : model.beamElements())
            if (beam.enabled)
                segment(beam.startSubnodeId, beam.endSubnodeId, Member::Beam);
        for (const auto& element : model.elements()) {
            if (!model::isLineElement(element))
                continue;
            for (size_t i = 1; i < element.subnodeIds.size(); ++i)
                segment(element.subnodeIds[i - 1], element.subnodeIds[i],
                        model::isCableRole(element.role) ? Member::Cable : Member::Rod);
        }
        // Start with all supported bodies, then free roots. Revisiting a
        // body through a new edge implies a loop or conflicting supports.
        std::vector<bool> seen(bodies.size()), used(joints.size());
        std::vector<int> queue;
        auto push = [&](int i) { seen[i] = true; queue.push_back(i); };
        for (int i = 0; i < int(bodies.size()); ++i)
            if (bodies[i].fixed)
                push(i);
        size_t head = 0;
        auto traverse = [&] {
            while (head < queue.size()) {
                const int i = queue[head++];
                for (int edge : bodies[i].joints) {
                    if (used[edge])
                        continue;
                    used[edge] = true;
                    const auto& j = joints[edge];
                    const bool forward = j.a == i;
                    const int child = forward ? j.b : j.a;
                    if (seen[child]) {
                        referenceOnly = true;
                        continue;
                    }
                    order.emplace_back(edge, forward);
                    push(child);
                }
            }
        };
        traverse();
        for (int pass = 0; pass < 2; ++pass)
            for (int i = 0; i < int(bodies.size()); ++i)
                if (!seen[i] && (pass || !bodies[i].incoming)) {
                    push(i);
                    traverse();
                }
    }

    int pick(QPointF cursor) const {
        double radius = dp(13);
        int nearest = -1;
        for (const auto& [i, point] : hits) {
            const double distance = QLineF(point, cursor).length();
            if (distance <= radius) {
                nearest = i;
                radius = distance;
            }
        }
        return nearest;
    }
};

JointDrivePreview::JointDrivePreview(const model::GuiModel& model, QWidget* parent)
    : QWidget(parent), scene_(std::make_unique<Scene>(model)) {
    setObjectName("jointDrivePreview");
    setAccessibleName(label("关节目标姿态示意", "Joint target pose preview"));
    setMouseTracking(true);
    setMinimumSize(dps(270, 185));
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setCursor(Qt::OpenHandCursor);
    setToolTip(label("点击关节选择，左键旋转，右键平移，滚轮缩放，双击复位。仅显示位置目标，不计算接触、惯性或弹性变形。",
                     "Click a joint to select. Drag to rotate, right-drag to pan, scroll to zoom and double-click to reset. "
                     "Position targets only. Contact, inertia and elastic deformation are omitted."));
}

JointDrivePreview::~JointDrivePreview() = default;

void JointDrivePreview::setFrame(const QJsonArray& drives, double seconds, int selectedJoint, const QString& selectedAxis) {
    auto& s = *scene_;
    s.selected = s.jointIndex.value(selectedJoint, -1);
    s.axis = selectedAxis;
    s.time = std::isfinite(seconds) ? seconds : 0.;
    s.hasTargets = false;
    for (auto& j : s.joints) {
        j.target.clear();
        j.clickAxis.clear();
    }
    for (const auto& entry : drives) {
        const auto d = entry.toObject();
        const int i = s.jointIndex.value(d.value("jointId").toInt(), -1);
        if (i < 0)
            continue;
        auto& j = s.joints[i];
        const auto axis = d.value("axis").toString();
        if (!j.axes.contains(axis))
            continue;
        if (j.clickAxis.isEmpty())
            j.clickAxis = axis;
        double value = 0.;
        if (d.value("enabled").toBool(true) && positionAt(d, s.time, value)) {
            j.target.insert(axis, value);
            s.hasTargets = true;
        }
    }
    if (!s.referenceOnly)
        for (const auto& [index, forward] : s.order) {
            const auto& j = s.joints[index];
            if (forward)
                s.bodies[j.b].pose = s.bodies[j.a].pose * j.relative();
            else
                s.bodies[j.a].pose = s.bodies[j.b].pose * j.relative().inverse();
        }
    update();
}

void JointDrivePreview::paintEvent(QPaintEvent*) {
    auto& s = *scene_;
    s.hits.clear();
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const bool dark = palette().color(QPalette::Window).lightness() < 128;
    const QColor paper(dark ? "#17212d" : "#f6f9fc"), ink(dark ? "#c6d7ea" : "#425974");
    const QColor accent(dark ? "#45d9ca" : "#008b82"), edge(dark ? "#34485a" : "#d8e2ec");
    const int pad = dp(12), strip = fontMetrics().height() + dp(12);
    const QRectF canvas = QRectF(rect()).adjusted(.5, .5, -.5, -.5);
    QPainterPath mask;
    mask.addRoundedRect(canvas, dp(8), dp(8));
    p.fillPath(mask, paper);
    p.setPen(edge);
    p.drawPath(mask);
    p.setClipPath(mask);
    p.setPen(ink);
    if (s.bounds.isEmpty()) {
        p.drawText(rect(), Qt::AlignCenter, label("没有可预览的节点", "No geometry to preview"));
        return;
    }
    const QRectF viewport = canvas.adjusted(pad, strip, -pad, -strip);
    const V center = s.bounds.center();
    const V right(std::cos(s.yaw), std::sin(s.yaw), 0.);
    const V forward(std::sin(s.yaw) * std::cos(s.elevation), -std::cos(s.yaw) * std::cos(s.elevation),
                    std::sin(s.elevation));
    const V up = forward.cross(right);
    // Keep the reference framing while the drives move within it.
    const V half = .5 * s.bounds.sizes();
    const double span = std::max(half.norm(), 1.e-6);
    double x = std::max(right.cwiseAbs().dot(half), span * .08);
    double y = std::max(up.cwiseAbs().dot(half), span * .08);
    for (const auto& body : s.bodies) {
        for (const auto& v : body.vertices) {
            const V delta = body.pose * v - center;
            x = std::max(x, std::abs(delta.dot(right)));
            y = std::max(y, std::abs(delta.dot(up)));
        }
    }
    const double scale = .43 * s.zoom * std::min(viewport.width() / x, viewport.height() / y);
    auto direction = [&](const V& v) { return QPointF(right.dot(v), -up.dot(v)); };
    auto project = [&](const V& v) { return viewport.center() + s.pan + scale * direction(v - center); };
    p.save();
    p.setClipRect(viewport, Qt::IntersectClip);
    const double cell = span / 5.;
    const V base(center.x(), center.y(), s.bounds.min().z());
    QColor grid = edge;
    grid.setAlpha(130);
    p.setPen(grid);
    for (int i = -10; i <= 10; ++i) {
        p.drawLine(project(base + V(i, -10, 0) * cell), project(base + V(i, 10, 0) * cell));
        p.drawLine(project(base + V(-10, i, 0) * cell), project(base + V(10, i, 0) * cell));
    }
    struct Surface {
        double depth;
        QPolygonF vertices;
        QColor color;
        bool mesh;
    };
    std::vector<Surface> surfaces;
    const V light = (.55 * forward + .8 * up - .35 * right).normalized();
    const int active = s.selected >= 0 ? s.joints[s.selected].b : -1;
    for (int i = 0; i < int(s.bodies.size()); ++i) {
        const auto& body = s.bodies[i];
        if (body.vertices.empty())
            continue;
        QColor color = i == active ? QColor("#27b6aa") : QColor(dark ? "#8eaaca" : "#7397bc");
        if (body.fixed)
            color = QColor("#81909e");
        QPolygonF projected;
        std::vector<V> world;
        double depth = 0.;
        for (const auto& v : body.vertices) {
            const auto& point = world.emplace_back(body.pose * v);
            projected << project(point);
            depth += forward.dot(point);
        }
        if (body.faces.empty()) {
            surfaces.push_back({depth / double(world.size()), outline(std::move(projected)), color, false});
            continue;
        }
        for (const auto& face : body.faces) {
            const auto [a, b, c] = face;
            V normal = (world[b] - world[a]).cross(world[c] - world[a]).normalized();
            if (normal.dot(forward) < 0.)
                normal *= -1.;
            const int shade = int(72. + 52. * std::max(0., normal.dot(light)));
            const double z = forward.dot(world[a] + world[b] + world[c]) / 3.;
            surfaces.push_back({z, {projected[a], projected[b], projected[c]}, color.lighter(shade), true});
        }
    }
    std::sort(surfaces.begin(), surfaces.end(), [](const auto& a, const auto& b) { return a.depth < b.depth; });
    for (const auto& face : surfaces) {
        const auto& path = face.vertices;
        p.setBrush(face.color);
        if (path.size() == 1) {
            p.setPen(Qt::NoPen);
            p.drawEllipse(path.front(), dp(3), dp(3));
        } else if (path.size() == 2) {
            p.setPen(QPen(face.color, dp(6), Qt::SolidLine, Qt::RoundCap));
            p.drawLine(path[0], path[1]);
        } else {
            p.setPen(QPen(face.mesh ? face.color : face.color.darker(130), face.mesh ? .7 : dp(1)));
            p.drawPolygon(path);
        }
    }
    auto pin = [&](const Pin& a) { return project(s.bodies[a.body].pose * a.point); };
    for (const auto& link : s.segments) {
        const bool beam = link.type == Member::Beam, cable = link.type == Member::Cable;
        const QColor color = beam ? QColor("#eb9437") : cable ? accent : ink;
        p.setPen(QPen(color, dp(beam ? 4 : cable ? 1.5 : 2.5), Qt::SolidLine, Qt::RoundCap));
        p.drawLine(pin(link.a), pin(link.b));
    }
    p.setPen(QPen(ink, dp(1)));
    p.setBrush(paper);
    for (const auto& support : s.supports) {
        const auto a = pin(support);
        const int r = dp(6);
        p.drawPolygon(QPolygonF{a, a + QPointF(-r, r), a + QPointF(r, r)});
    }
    for (int index = 0; index <= int(s.joints.size()); ++index) {
        const bool selected = index == int(s.joints.size());
        if (selected ? s.selected < 0 : index == s.selected)
            continue;
        const int i = selected ? s.selected : index;
        const auto& j = s.joints[i];
        const auto& pose = s.bodies[j.a].pose;
        const V point = pose * (j.origin + j.axis * j.target.value("translation") * double(!s.referenceOnly));
        const QPointF mark = project(point);
        s.hits.emplace_back(i, mark);
        if (selected) {
            const V axis = s.axis == "x" ? V(V::UnitX()) : s.axis == "y" ? V(V::UnitY()) : j.axis;
            const QPointF d = direction(pose.linear() * axis) * dp(36);
            p.setPen(QPen(accent, dp(2), Qt::DashLine, Qt::RoundCap));
            p.drawLine(mark - d, mark + d);
            if (const double length = std::hypot(d.x(), d.y()); length > dp(11)) {
                const auto u = d / length;
                const QPointF v(-u.y(), u.x());
                p.setBrush(accent);
                p.setPen(Qt::NoPen);
                p.drawPolygon(QPolygonF{mark + d, mark + d - u * dp(8) + v * dp(4),
                                         mark + d - u * dp(8) - v * dp(4)});
            }
            QColor glow = accent;
            glow.setAlpha(45);
            p.setBrush(glow);
            p.setPen(QPen(accent, dp(1)));
            p.drawEllipse(mark, dp(11), dp(11));
        }
        p.setBrush(selected ? accent : paper);
        p.setPen(QPen(selected ? paper : ink, dp(2)));
        const int radius = dp(selected ? 6 : 4);
        p.drawEllipse(mark, radius, radius);
    }
    p.restore();
    // Coordinate triad always follows the camera, independent of zoom.
    const QPointF origin(pad + dp(24), height() - strip - dp(24));
    QFont small = font();
    small.setPixelSize(dp(11));
    p.setFont(small);
    const QColor colors[] = {QColor("#e86862"), QColor("#20aa8c"), QColor("#4898ec")};
    for (int i = 0; i < 3; ++i) {
        const QPointF d = direction(V::Unit(i));
        p.setPen(QPen(colors[i], dp(2), Qt::SolidLine, Qt::RoundCap));
        p.drawLine(origin, origin + d * dp(16));
        const QPointF a = origin + d * dp(23);
        p.drawText(QRectF(a.x() - dp(7), a.y() - dp(8), dp(14), dp(16)), Qt::AlignCenter,
                   QString(QChar('X' + i)));
    }
    p.setPen(ink);
    const QString hint = s.referenceOnly ? label("闭环或多重约束 · 显示参考构型", "Constrained linkage · reference pose")
                         : !s.hasTargets ? label("无位置指令 · 显示参考构型", "No position targets · reference pose")
                         : label("仅示意位置目标 · 基座固定", "Position targets · base held fixed");
    const QString gestures = label("拖动旋转 · 滚轮缩放 · 双击复位", "Drag to orbit · scroll to zoom · double-click to reset");
    const QRect footer(pad, height() - strip, width() - 2 * pad, strip);
    p.drawText(footer, Qt::AlignVCenter | Qt::AlignLeft, p.fontMetrics().elidedText(hint, Qt::ElideRight, footer.width()));
    if (p.fontMetrics().horizontalAdvance(hint + gestures) + pad < footer.width())
        p.drawText(footer, Qt::AlignVCenter | Qt::AlignRight, gestures);
    QFont heading = font();
    heading.setWeight(QFont::DemiBold);
    p.setFont(heading);
    const QRect header(pad, 0, width() - 2 * pad, strip);
    const auto time = QString::number(s.time, 'f', 3) + " s";
    p.drawText(header, Qt::AlignVCenter | Qt::AlignRight, time);
    auto title = label("目标姿态示意", "Target pose");
    if (s.selected >= 0)
        title += "  ·  " + s.joints[s.selected].name;
    const int available = header.width() - p.fontMetrics().horizontalAdvance(time) - pad;
    p.drawText(header, Qt::AlignVCenter | Qt::AlignLeft, p.fontMetrics().elidedText(title, Qt::ElideRight, available));
}

void JointDrivePreview::mousePressEvent(QMouseEvent* event) {
    scene_->last = scene_->press = event->position();
    scene_->dragging = false;
    setCursor(Qt::ClosedHandCursor);
}

void JointDrivePreview::mouseMoveEvent(QMouseEvent* event) {
    auto& s = *scene_;
    if (event->buttons() == Qt::NoButton) {
        setCursor(s.pick(event->position()) >= 0 ? Qt::PointingHandCursor : Qt::OpenHandCursor);
        return;
    }
    if (!s.dragging && (event->position() - s.press).manhattanLength() < QApplication::startDragDistance())
        return;
    s.dragging = true;
    const auto d = event->position() - s.last;
    s.last = event->position();
    if (event->buttons() & Qt::LeftButton) {
        s.yaw -= .01 * d.x();
        s.elevation = std::clamp(s.elevation + .01 * d.y(), -1.52, 1.52);
    } else {
        s.pan += d;
    }
    update();
}

void JointDrivePreview::mouseReleaseEvent(QMouseEvent* event) {
    setCursor(Qt::OpenHandCursor);
    auto& s = *scene_;
    if (s.dragging || event->button() != Qt::LeftButton || !onJointSelected)
        return;
    const int i = s.pick(event->position());
    if (i < 0)
        return;
    const auto& j = s.joints[i];
    const QString axis = i == s.selected && j.axes.contains(s.axis) ? s.axis
                         : !j.clickAxis.isEmpty() ? j.clickAxis : j.axes.first();
    onJointSelected(j.id, axis);
}

void JointDrivePreview::mouseDoubleClickEvent(QMouseEvent*) {
    auto& s = *scene_;
    s.dragging = true;
    s.yaw = -.56;
    s.elevation = .36;
    s.pan = {};
    s.zoom = 1.;
    update();
}

void JointDrivePreview::wheelEvent(QWheelEvent* event) {
    auto& s = *scene_;
    s.zoom = std::clamp(s.zoom * std::pow(1.15, event->angleDelta().y() / 120.), .15, 12.);
    update();
    event->accept();
}
} // namespace gt::ui
