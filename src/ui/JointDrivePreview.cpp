#include "ui/JointDrivePreview.h"

#include "analysis/IdealJointDrive.h"
#include "model/GuiModel.h"
#include "rendering/AxialSpringGeometry.h"
#include "rendering/CompoundMesh.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

#include <Eigen/Geometry>
#include <QApplication>
#include <QHash>
#include <QJsonObject>
#include <QLineF>
#include <QLinearGradient>
#include <QRadialGradient>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <iterator>

namespace gt::ui {
namespace {
using V = Eigen::Vector3d;
using Pose = Eigen::Isometry3d;

QString label(const char* chinese, const char* english) {
    return QString::fromUtf8(isEnglish() ? english : chinese);
}

// Prescribed speeds determine the target pose by integration. Finite
// speed, torque and power controllers need a dynamic response instead.
bool positionAt(const QJsonObject& drive, double time, double& result) {
    const QString mode = drive.value("mode").toString();
    if (mode != "ideal" && mode != "position")
        return false;
    model::JointMotor motor;
    motor.mode = mode;
    motor.idealVelocity = mode == "ideal" && drive.value("idealVelocity").toBool();
    motor.points.clear();
    for (const auto& entry : drive.value("points").toArray()) {
        const auto row = entry.toArray();
        if (row.size() < 2 || !row[0].isDouble() || !row[1].isDouble() ||
            (motor.idealVelocity && (row.size() < 3 || !row[2].isDouble())))
            return false;
        const double t = row[0].toDouble(), position = row[1].toDouble();
        const double speed = mode == "ideal" && row.size() >= 3 ? row[2].toDouble() : 0.;
        if (!std::isfinite(t) || !std::isfinite(position) || !std::isfinite(speed) ||
            (!motor.points.empty() && t <= motor.points.back()[0]))
            return false;
        motor.points.push_back({t, position, speed, 0.});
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
    QString clickAxis;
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
    int elementId, segmentIndex;
};

struct Membrane {
    int id;
    Pin a, b, c;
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
    std::vector<Membrane> membranes;
    QSet<int> eligibleCables, selectedCables, selectedMembranes;
    QSet<QPair<int, int>> selectedSpans;
    QHash<int, QString> memberNames;
    // Routes are hit-tested against the very same screen-space segments that were painted.
    std::vector<std::pair<int, QLineF>> cableHits;
    int hoveredCable = -1;
    bool boxing = false;
    QString defaultToolTip;
    std::vector<std::pair<model::Element,QJsonObject>> shapedMembers;
    QHash<int,Pin> shapePins;
    std::vector<Pin> supports;
    std::vector<int> supportIds;
    int selectedConstraint = -1;
    QHash<int, int> jointIndex;
    std::vector<std::pair<int, bool>> order;
    std::vector<std::pair<int, QPointF>> hits;
    Eigen::AlignedBox3d bounds;
    bool referenceOnly = false, hasCommands = false, hasTargets = false, dragging = false;
    QColor accent;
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
                supportIds.push_back(c.id);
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
            Joint joint{c.id, a.body, b.body, axes.front(), axes, a.point, V::UnitZ(), {}};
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
        auto segment = [&](int a, int b, Member type, int elementId = -1, int segmentIndex = 0) {
            if (pins.contains(a) && pins.contains(b))
                segments.push_back({pins.value(a), pins.value(b), type, elementId, segmentIndex});
        };
        for (const auto& beam : model.beamElements())
            if (beam.enabled)
                segment(beam.startSubnodeId, beam.endSubnodeId, Member::Beam);
        for (const auto& element : model.elements()) {
            if (model::isMembraneElement(element)) {
                const auto& ids = element.subnodeIds;
                if (ids.size() == 3 && pins.contains(ids[0]) && pins.contains(ids[1]) && pins.contains(ids[2]))
                    membranes.push_back({element.id, pins.value(ids[0]), pins.value(ids[1]), pins.value(ids[2])});
                continue;
            }
            if (!model::isLineElement(element))
                continue;
            memberNames.insert(element.id, element.name);
            const auto pulley = model::linePulleySettings(model,element);
            if (model::isAxialSpring(element) || !pulley.isEmpty()) {
                shapedMembers.emplace_back(element,pulley);
                for(int id:element.subnodeIds) if(pins.contains(id)) shapePins.insert(id,pins.value(id));
                continue;
            }
            for (size_t i = 1; i < element.subnodeIds.size(); ++i)
                segment(element.subnodeIds[i - 1], element.subnodeIds[i],
                        model::isCableRole(element.role) ? Member::Cable : Member::Rod, element.id, int(i));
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

    int cableAt(QPointF cursor) const {
        double nearest = dp(8);
        int id = -1;
        for (const auto& [element, line] : cableHits) {
            if (!eligibleCables.contains(element)) continue;
            const auto d = line.p2() - line.p1();
            const double len2 = QPointF::dotProduct(d, d);
            const double u = len2 > 0. ? std::clamp(QPointF::dotProduct(cursor - line.p1(), d) / len2, 0., 1.) : 0.;
            const double distance = QLineF(cursor, line.pointAt(u)).length();
            if (distance < nearest || (distance == nearest && selectedCables.contains(id))) {
                nearest = distance;
                id = element;
            }
        }
        return id;
    }

    QSet<int> cablesIn(QRectF box) const {
        QSet<int> ids;
        const QLineF edges[] = {{box.topLeft(), box.topRight()}, {box.topRight(), box.bottomRight()},
                                {box.bottomRight(), box.bottomLeft()}, {box.bottomLeft(), box.topLeft()}};
        for (const auto& [element, line] : cableHits) {
            if (!eligibleCables.contains(element) || ids.contains(element)) continue;
            if (box.contains(line.p1()) || box.contains(line.p2()) ||
                std::any_of(std::begin(edges), std::end(edges), [&](const auto& edge) {
                    return line.intersects(edge) == QLineF::BoundedIntersection;
                }))
                ids.insert(element);
        }
        return ids;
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
    setAccessibleName(label("结构与驱动预览", "Structure and drive preview"));
    setMouseTracking(true);
    setMinimumSize(dps(270, 185));
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setCursor(Qt::OpenHandCursor);
    setToolTip(label("点击选择关节，左键旋转，右键平移，滚轮缩放，双击复位。\n"
                     "预览显示固定基座下的位置目标和理想速度积分得到的姿态，不计算接触、惯性或弹性变形。\n"
                     "闭环、多重支承或没有目标姿态时显示参考构型。",
                     "Click a joint to select. Drag to orbit, right-drag to pan, scroll to zoom and double-click to reset.\n"
                     "Shows position targets and integrated ideal speeds with a fixed base. Omits contact, inertia and deformation.\n"
                     "Closed loops, multiple supports or no target pose show the reference pose."));
}

JointDrivePreview::~JointDrivePreview() = default;

void JointDrivePreview::setCableSelection(const QSet<int>& eligible, const QSet<int>& selected,
                                         const QSet<QPair<int, int>>& spans) {
    auto& s = *scene_;
    if (s.eligibleCables == eligible && s.selectedCables == selected && s.selectedSpans == spans) return;
    if (s.eligibleCables.isEmpty() != eligible.isEmpty()) {
        if (!eligible.isEmpty()) {
            s.defaultToolTip = toolTip();
            setToolTip(label("点选索，Shift + 左键拖动框选。连续索点选任意一段即可。\n"
                             "左键旋转，右键平移，滚轮缩放，双击复位。",
                             "Click cables or Shift-drag to cross-select. Any span picks its full cable.\n"
                             "Drag to orbit, right-drag to pan, scroll to zoom, double-click to reset."));
        } else {
            setToolTip(s.defaultToolTip);
        }
        s.boxing = false;
    }
    s.eligibleCables = eligible;
    s.selectedCables = selected;
    s.selectedSpans = spans;
    if (!eligible.contains(s.hoveredCable)) s.hoveredCable = -1;
    update();
}

void JointDrivePreview::setHighlightedMembranes(const QSet<int>& elementIds) {
    if (scene_->selectedMembranes == elementIds) return;
    scene_->selectedMembranes = elementIds;
    update();
}

void JointDrivePreview::setAccentColor(const QColor& color) {
    if (scene_->accent != color) {
        scene_->accent = color;
        update();
    }
}

void JointDrivePreview::setFrame(const QJsonArray& drives, double seconds, int selectedJoint, const QString& selectedAxis) {
    auto& s = *scene_;
    s.selected = s.jointIndex.value(selectedJoint, -1);
    s.selectedConstraint = selectedJoint;
    s.axis = selectedAxis;
    s.time = std::isfinite(seconds) ? seconds : 0.;
    s.hasCommands = s.hasTargets = false;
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
        if (!j.axes.contains(axis) || !d.value("enabled").toBool(true))
            continue;
        if (j.clickAxis.isEmpty())
            j.clickAxis = axis;
        double value = 0.;
        s.hasCommands = true;
        if (positionAt(d, s.time, value)) {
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
    s.cableHits.clear();
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const bool dark = palette().color(QPalette::Window).lightness() < 128;
    const QColor paper(dark ? "#172331" : "#f8fbfe"), ink(dark ? "#c6d7ea" : "#425974");
    const QColor edge(dark ? "#34485a" : "#d8e2ec");
    const QColor accent = s.accent.isValid() ? s.accent : QColor(dark ? "#60b9ff" : "#1675d1");
    const QColor selectedColor = s.eligibleCables.isEmpty() && s.accent.isValid()
                                 ? s.accent : QColor(dark ? "#ffca63" : "#d76713");
    const QRectF canvas = QRectF(rect()).adjusted(.5, .5, -.5, -.5);
    QPainterPath mask;
    mask.addRoundedRect(canvas, dp(8), dp(8));
    QLinearGradient background(canvas.topLeft(), canvas.bottomLeft());
    background.setColorAt(0, paper);
    background.setColorAt(1, QColor(dark ? "#101a26" : "#ebf1f7"));
    p.fillPath(mask, background);
    p.setClipPath(mask);
    if (s.bounds.isEmpty()) {
        p.setPen(ink);
        p.drawText(rect(), Qt::AlignCenter, label("无可用几何", "No geometry"));
        return;
    }
    const V center = s.bounds.center();
    const V right(std::cos(s.yaw), std::sin(s.yaw), 0.);
    const V forward(std::sin(s.yaw) * std::cos(s.elevation), -std::cos(s.yaw) * std::cos(s.elevation),
                    std::sin(s.elevation));
    const V up = forward.cross(right);
    auto direction = [&](const V& v) { return QPointF(right.dot(v), -up.dot(v)); };

    // Fit the visible silhouette, not the eight corners of a world-axis box.
    // Anchor the camera to the reference pose while scrubbing through a motion.
    const double span = std::max(.5 * s.bounds.sizes().norm(), 1.e-6);
    Eigen::AlignedBox2d reference, posed;
    auto extent = [&](const V& v) {
        const auto pt = direction(v - center);
        return Eigen::Vector2d(pt.x(), pt.y());
    };
    for (const auto& body : s.bodies) {
        for (const auto& v : body.vertices) {
            reference.extend(extent(v));
            posed.extend(extent(body.pose * v));
        }
    }
    const auto includePin = [&](const Pin& a) {
        reference.extend(extent(a.point));
        posed.extend(extent(s.bodies[a.body].pose * a.point));
    };
    for (const auto& link : s.segments) {
        includePin(link.a);
        includePin(link.b);
    }
    for (const auto& m : s.membranes) {
        includePin(m.a);
        includePin(m.b);
        includePin(m.c);
    }
    for (const auto& a : s.supports)
        includePin(a);
    for (const auto& a : std::as_const(s.shapePins)) includePin(a);
    for (const auto& j : s.joints)
        includePin({j.a, j.origin});
    if (reference.isEmpty())
        reference.extend(Eigen::Vector2d::Zero());
    const Eigen::Vector2d mid = reference.center();
    posed.extend(reference);
    const Eigen::Vector2d half = (posed.max() - mid).cwiseMax(mid - posed.min()).cwiseMax(span * .08);
    const double pad = std::clamp(.065 * std::min(canvas.width(), canvas.height()), double(dp(14)), double(dp(38)));
    const double scale = .5 * s.zoom * std::min((canvas.width() - 2 * pad) / half.x(),
                                                (canvas.height() - 2 * pad) / half.y());
    const QPointF originView = canvas.center() + s.pan - scale * QPointF(mid.x(), mid.y());
    auto project = [&](const V& v) { return originView + scale * direction(v - center); };

    // A fading ground plane leaves the full canvas available for orbit and pan.
    const V base(center.x(), center.y(), s.bounds.min().z());
    const double cell = span / 6.;
    constexpr int extentCells = 24;
    const auto gridPen = [&](bool major) {
        QColor tone(dark ? "#7695b5" : "#9eb3c8");
        tone.setAlpha(major ? (dark ? 70 : 102) : (dark ? 33 : 52));
        QRadialGradient grid(project(base), extentCells * cell * scale);
        grid.setColorAt(0, tone);
        grid.setColorAt(.36, tone);
        tone.setAlpha(0);
        grid.setColorAt(1, tone);
        return QPen(QBrush(grid), major ? 1.1 : .8);
    };
    const auto major = gridPen(true), minor = gridPen(false);
    for (int i = -extentCells; i <= extentCells; ++i) {
        p.setPen(i % 4 == 0 ? major : minor);
        p.drawLine(project(base + V(i, -extentCells, 0) * cell), project(base + V(i, extentCells, 0) * cell));
        p.drawLine(project(base + V(-extentCells, i, 0) * cell), project(base + V(extentCells, i, 0) * cell));
    }
    p.save();
    const double shadowRadius = std::max(double(dp(8)), half.x() * scale * 1.12);
    p.translate(project(base));
    p.scale(shadowRadius, shadowRadius * (.08 + .25 * std::abs(forward.z())));
    QRadialGradient shadow(QPointF(), 1.);
    shadow.setColorAt(0, dark ? QColor(0, 0, 0, 74) : QColor(46, 69, 98, 32));
    shadow.setColorAt(1, Qt::transparent);
    p.setPen(Qt::NoPen);
    p.setBrush(shadow);
    p.drawEllipse(QPointF(), 1., 1.);
    p.restore();
    struct Surface {
        double depth;
        QPolygonF vertices;
        QColor color;
        bool mesh;
        bool membrane = false;
    };
    std::vector<Surface> surfaces;
    const V light = (.55 * forward + .8 * up - .35 * right).normalized();
    int active = -1;
    if (s.selected >= 0) {
        const auto& joint = s.joints[s.selected];
        active = s.bodies[joint.b].fixed && !s.bodies[joint.a].fixed ? joint.a : joint.b;
    }
    auto worldPin = [&](const Pin& a) -> V { return s.bodies[a.body].pose * a.point; };
    for (const auto& face : s.membranes) {
        const V a = worldPin(face.a), b = worldPin(face.b), c = worldPin(face.c);
        const bool marked = s.selectedMembranes.contains(face.id);
        QColor color = marked ? selectedColor : QColor(dark ? "#608bb3" : "#64809c");
        const V normal = (b - a).cross(c - a).normalized();
        color = color.lighter(int(88. + 22. * std::abs(normal.dot(light))));
        color.setAlpha(marked ? 190 : s.selectedMembranes.isEmpty() ? 112 : 55);
        surfaces.push_back({forward.dot(a + b + c) / 3., {project(a), project(b), project(c)}, color, false, true});
    }
    for (int i = 0; i < int(s.bodies.size()); ++i) {
        const auto& body = s.bodies[i];
        if (body.vertices.empty())
            continue;
        const QColor color = i == active ? accent
                             : body.fixed ? QColor(dark ? "#738494" : "#8793a1")
                                          : QColor(dark ? "#9bb4ce" : "#7494b6");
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
            p.setPen(QPen(face.mesh ? face.color : face.color.darker(130), face.mesh || face.membrane ? .7 : dp(1)));
            p.drawPolygon(path);
        }
    }
    auto pin = [&](const Pin& a) { return project(worldPin(a)); };
    const QColor cableColor(dark ? "#49b6ab" : "#22857e");
    const bool selecting = !s.eligibleCables.isEmpty();
    const bool hasSelection = !s.selectedCables.isEmpty() || !s.selectedSpans.isEmpty();
    struct Highlight {
        QLineF line;
        bool hovered, markShort;
    };
    std::vector<Highlight> highlights;
    auto drawMember = [&](int id, int span, QPointF a, QPointF b, Member kind, bool routed = false) {
        const bool eligible = selecting && s.eligibleCables.contains(id);
        const bool selected = s.selectedCables.contains(id) || s.selectedSpans.contains({id, span});
        const bool hovered = eligible && id == s.hoveredCable;
        const bool cable = eligible || kind == Member::Cable;
        const bool beam = kind == Member::Beam;
        if (eligible)
            s.cableHits.emplace_back(id, QLineF(a, b));
        if (selected || hovered)
            highlights.push_back({QLineF(a, b), hovered, !selecting && !routed});
        QColor color = beam ? QColor("#eb9437") : cable ? cableColor : ink;
        if (selecting && !eligible) color.setAlpha(100);
        else if (!selecting && hasSelection && !selected)
            color.setAlpha(110);
        p.setPen(QPen(color, dp(eligible ? 2.3 : beam ? 4 : cable ? 1.5 : 2.5), Qt::SolidLine, Qt::RoundCap));
        p.drawLine(a, b);
    };
    for (const auto& link : s.segments) {
        drawMember(link.elementId, link.segmentIndex, pin(link.a), pin(link.b), link.type);
    }
    auto locate=[&](int id,QVector3D* out) {
        const auto it=s.shapePins.constFind(id);
        if(it==s.shapePins.constEnd()) return false;
        const V point=s.bodies[it->body].pose*it->point;
        *out=QVector3D(float(point.x()),float(point.y()),float(point.z()));
        return true;
    };
    auto screen=[&](const QVector3D& v){return project(V(v.x(),v.y(),v.z()));};
    for(const auto& [e,pulley]:s.shapedMembers) {
        if(model::isAxialSpring(e)) {
            QVector3D a,b;
            if(e.subnodeIds.size()!=2 || !locate(e.subnodeIds[0],&a) || !locate(e.subnodeIds[1],&b)) continue;
            p.setPen(QPen(e.appearance.color.isValid()?e.appearance.color:QColor("#e9ad39"),dp(1.8),
                          Qt::SolidLine,Qt::RoundCap));
            for(const auto& edge:rendering::springGeometry(e,a,b).edges)
                p.drawLine(screen(edge.a),screen(edge.b));
        } else {
            auto path=rendering::compound::route(e,locate,pulley);
            const bool routed = !path.empty();
            if(path.empty()) for(int id:e.subnodeIds) {
                QVector3D v;
                if(!locate(id,&v)) { path.clear(); break; }
                path.push_back(v);
            }
            // Match viewport picking. The many chords around a pulley belong
            // to the adjacent spans and do not each need a short-span marker.
            for (size_t i = 1; i < path.size(); ++i) {
                const int span = routed ? int(rendering::compound::routeSegment(e, i, path.size())) + 1 : int(i);
                drawMember(e.id, span, screen(path[i-1]), screen(path[i]), Member::Cable, routed);
            }
        }
    }
    // Draw selected spans over the mesh and over crossing lines. A dark/light
    // outline keeps them visible against both the mesh and the canvas.
    for (int pass = 0; pass < 2; ++pass) {
        for (const auto& [line, hovered, markShort] : highlights) {
            const auto color = hovered ? QColor(dark ? "#ffffff" : "#1475d1") : selectedColor;
            p.setPen(QPen(pass ? color : paper, dp(pass ? 3.2 : 5.5), Qt::SolidLine, Qt::RoundCap));
            p.drawLine(line);
            if (pass && markShort && line.length()<dp(18)) {
                p.setPen(QPen(color,dp(1.6)));
                p.setBrush(Qt::NoBrush);
                p.drawEllipse(line.center(),dp(5),dp(5));
            }
        }
    }
    p.setPen(QPen(ink, dp(1)));
    p.setBrush(paper);
    for (size_t i=0; i<s.supports.size(); ++i) {
        const auto a = pin(s.supports[i]);
        const bool selected=s.supportIds[i]==s.selectedConstraint;
        p.setPen(QPen(selected ? selectedColor : ink, dp(selected ? 2 : 1)));
        p.setBrush(selected ? selectedColor : paper);
        const int r = dp(selected ? 10 : 6);
        p.drawPolygon(QPolygonF{a, a + QPointF(-r, r), a + QPointF(r, r)});
    }
    for (int index = 0; !selecting && index <= int(s.joints.size()); ++index) {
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
            p.setPen(QPen(paper, dp(4), Qt::SolidLine, Qt::RoundCap));
            p.drawLine(mark - d, mark + d);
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
            glow.setAlpha(55);
            p.setBrush(glow);
            p.setPen(QPen(accent, dp(1.5)));
            p.drawEllipse(mark, dp(12), dp(12));
        }
        p.setBrush(selected ? accent : paper);
        p.setPen(QPen(selected ? paper : ink, dp(2)));
        const int radius = dp(selected ? 7 : 4);
        p.drawEllipse(mark, radius, radius);
    }
    // Coordinate triad always follows the camera, independent of zoom.
    const QPointF origin(dp(39), height() - dp(39));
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
    if (selecting && s.hoveredCable >= 0) {
        const QString name = QString("#%1  %2").arg(s.hoveredCable).arg(s.memberNames.value(s.hoveredCable)).trimmed();
        const QString text = p.fontMetrics().elidedText(name, Qt::ElideRight, width() - dp(56));
        const QRectF badge(dp(10), dp(10), p.fontMetrics().horizontalAdvance(text) + dp(20), dp(24));
        p.setBrush(paper);
        p.setPen(QPen(cableColor, 1.));
        p.drawRoundedRect(badge, dp(5), dp(5));
        p.setPen(ink);
        p.drawText(badge, Qt::AlignCenter, text);
    } else if (s.referenceOnly || (s.hasCommands && !s.hasTargets)) {
        p.setPen(ink);
        p.drawText(rect().adjusted(dp(12), dp(10), -dp(12), -dp(10)), Qt::AlignTop | Qt::AlignRight,
                   label("参考构型", "Reference pose"));
    }
    if (s.boxing && s.dragging) {
        QColor fill = selectedColor;
        fill.setAlpha(40);
        p.setPen(QPen(selectedColor, dp(1), Qt::DashLine));
        p.setBrush(fill);
        p.drawRect(QRectF(s.press, s.last).normalized());
    }
    p.setClipping(false);
    p.setPen(edge);
    p.setBrush(Qt::NoBrush);
    p.drawPath(mask);
}

void JointDrivePreview::mousePressEvent(QMouseEvent* event) {
    auto& s = *scene_;
    s.last = s.press = event->position();
    s.dragging = false;
    s.boxing = event->button() == Qt::LeftButton && event->modifiers().testFlag(Qt::ShiftModifier)
               && !s.eligibleCables.isEmpty();
    setCursor(s.boxing ? Qt::CrossCursor : Qt::ClosedHandCursor);
}

void JointDrivePreview::mouseMoveEvent(QMouseEvent* event) {
    auto& s = *scene_;
    if (event->buttons() == Qt::NoButton) {
        if (s.eligibleCables.isEmpty()) {
            setCursor(onJointSelected && s.pick(event->position()) >= 0 ? Qt::PointingHandCursor : Qt::OpenHandCursor);
            return;
        }
        const int hover = s.cableAt(event->position());
        if (s.hoveredCable != hover) {
            s.hoveredCable = hover;
            update();
        }
        setCursor(event->modifiers().testFlag(Qt::ShiftModifier) ? Qt::CrossCursor
                  : hover >= 0 ? Qt::PointingHandCursor : Qt::OpenHandCursor);
        return;
    }
    if (!s.dragging && (event->position() - s.press).manhattanLength() < QApplication::startDragDistance())
        return;
    s.dragging = true;
    s.hoveredCable = -1;
    const auto d = event->position() - s.last;
    s.last = event->position();
    if (s.boxing) {
        update();
        return;
    }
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
    const bool rectangle = s.boxing && s.dragging;
    s.boxing = false;
    if (event->button() != Qt::LeftButton)
        return;
    if (!s.eligibleCables.isEmpty()) {
        QSet<int> picked;
        if (rectangle) {
            picked = s.cablesIn(QRectF(s.press, event->position()).normalized());
        } else if (!s.dragging) {
            const int id = s.cableAt(event->position());
            if (id >= 0) picked.insert(id);
        }
        s.hoveredCable = -1;
        update();
        if (!picked.isEmpty() && onCablesPicked) onCablesPicked(picked);
        return;
    }
    if (s.dragging || !onJointSelected)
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
    s.hoveredCable = -1;
    s.boxing = false;
    s.yaw = -.56;
    s.elevation = .36;
    s.pan = {};
    s.zoom = 1.;
    update();
}

void JointDrivePreview::leaveEvent(QEvent* event) {
    if (scene_->hoveredCable >= 0) {
        scene_->hoveredCable = -1;
        update();
    }
    QWidget::leaveEvent(event);
}

void JointDrivePreview::wheelEvent(QWheelEvent* event) {
    auto& s = *scene_;
    s.hoveredCable = -1;
    s.zoom = std::clamp(s.zoom * std::pow(1.15, event->angleDelta().y() / 120.), .15, 12.);
    update();
    event->accept();
}
} // namespace gt::ui
