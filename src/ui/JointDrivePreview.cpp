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
#include <QLinearGradient>
#include <QRadialGradient>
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
    std::vector<model::Element> shapedMembers;
    QHash<int,Pin> shapePins;
    std::vector<Pin> supports;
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
            if (model::isAxialSpring(element) || (model::isCableRole(element.role)
                && (element.subnodeIds.size()==3 || element.subnodeIds.size()==5)
                && element.sectionParameters["pulleyRadius"].toDouble()>0.)) {
                shapedMembers.push_back(element);
                for(int id:element.subnodeIds) if(pins.contains(id)) shapePins.insert(id,pins.value(id));
                continue;
            }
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
    setToolTip(label("点击选择关节，左键旋转，右键平移，滚轮缩放，双击复位。\n"
                     "预览仅显示固定基座的位置目标，不计算接触、惯性或弹性变形。\n"
                     "闭环、多重支承或仅有非位置指令时显示参考构型。",
                     "Click a joint to select. Drag to orbit, right-drag to pan, scroll to zoom and double-click to reset.\n"
                     "Position targets only, with the base held fixed. Contact, inertia and elastic deformation are omitted.\n"
                     "Closed loops, multiple supports or no position commands show the reference pose."));
}

JointDrivePreview::~JointDrivePreview() = default;

void JointDrivePreview::setAccentColor(const QColor& color) {
    if (scene_->accent != color) {
        scene_->accent = color;
        update();
    }
}

void JointDrivePreview::setFrame(const QJsonArray& drives, double seconds, int selectedJoint, const QString& selectedAxis) {
    auto& s = *scene_;
    s.selected = s.jointIndex.value(selectedJoint, -1);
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
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const bool dark = palette().color(QPalette::Window).lightness() < 128;
    const QColor paper(dark ? "#172331" : "#f8fbfe"), ink(dark ? "#c6d7ea" : "#425974");
    const QColor edge(dark ? "#34485a" : "#d8e2ec");
    const QColor accent = s.accent.isValid() ? s.accent : QColor(dark ? "#60b9ff" : "#1675d1");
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
    };
    std::vector<Surface> surfaces;
    const V light = (.55 * forward + .8 * up - .35 * right).normalized();
    int active = -1;
    if (s.selected >= 0) {
        const auto& joint = s.joints[s.selected];
        active = s.bodies[joint.b].fixed && !s.bodies[joint.a].fixed ? joint.a : joint.b;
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
            p.setPen(QPen(face.mesh ? face.color : face.color.darker(130), face.mesh ? .7 : dp(1)));
            p.drawPolygon(path);
        }
    }
    auto pin = [&](const Pin& a) { return project(s.bodies[a.body].pose * a.point); };
    const QColor cableColor(dark ? "#49b6ab" : "#22857e");
    for (const auto& link : s.segments) {
        const bool beam = link.type == Member::Beam, cable = link.type == Member::Cable;
        const QColor color = beam ? QColor("#eb9437") : cable ? cableColor : ink;
        p.setPen(QPen(color, dp(beam ? 4 : cable ? 1.5 : 2.5), Qt::SolidLine, Qt::RoundCap));
        p.drawLine(pin(link.a), pin(link.b));
    }
    auto locate=[&](int id,QVector3D* out) {
        const auto it=s.shapePins.constFind(id);
        if(it==s.shapePins.constEnd()) return false;
        const V point=s.bodies[it->body].pose*it->point;
        *out=QVector3D(float(point.x()),float(point.y()),float(point.z()));
        return true;
    };
    auto screen=[&](const QVector3D& v){return project(V(v.x(),v.y(),v.z()));};
    for(const auto& e:s.shapedMembers) {
        if(model::isAxialSpring(e)) {
            QVector3D a,b;
            if(e.subnodeIds.size()!=2 || !locate(e.subnodeIds[0],&a) || !locate(e.subnodeIds[1],&b)) continue;
            p.setPen(QPen(e.appearance.color.isValid()?e.appearance.color:QColor("#e9ad39"),dp(1.8),
                          Qt::SolidLine,Qt::RoundCap));
            for(const auto& edge:rendering::springGeometry(e,a,b).edges)
                p.drawLine(screen(edge.a),screen(edge.b));
        } else {
            auto path=rendering::compound::route(e,locate);
            if(path.empty()) for(int id:e.subnodeIds) {
                QVector3D v;
                if(!locate(id,&v)) { path.clear(); break; }
                path.push_back(v);
            }
            p.setPen(QPen(cableColor,dp(1.5),Qt::SolidLine,Qt::RoundCap));
            for(size_t i=1;i<path.size();++i) p.drawLine(screen(path[i-1]),screen(path[i]));
        }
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
    if (s.referenceOnly || (s.hasCommands && !s.hasTargets)) {
        p.setPen(ink);
        p.drawText(rect().adjusted(dp(12), dp(10), -dp(12), -dp(10)), Qt::AlignTop | Qt::AlignRight,
                   label("参考构型", "Reference pose"));
    }
    p.setClipping(false);
    p.setPen(edge);
    p.setBrush(Qt::NoBrush);
    p.drawPath(mask);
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
