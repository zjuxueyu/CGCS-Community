#include "analysis/ArticulatedModel.h"
#include <Eigen/Eigenvalues>
#include <QFile>
#include <QMap>
#include <QXmlStreamReader>
#include <functional>
#include <fcl/geometry/shape/box.h>
#include <fcl/geometry/shape/capsule.h>
#include <fcl/geometry/shape/cylinder.h>
#include <fcl/geometry/shape/sphere.h>
#include <fcl/narrowphase/collision.h>

namespace gt::analysis::robot {
namespace {
using Attr = QMap<QString, QString>;
struct Xml {
    QString tag;
    Attr values;
    std::vector<Xml> nodes;
    const Xml *get(QString name) const {
        for (auto &n : nodes)
            if (n.tag == name)
                return &n;
        return nullptr;
    }
    Attr attrs(QString name) const {
        auto n = get(name);
        return n ? n->values : Attr{};
    }
};
Xml parse(QXmlStreamReader &in, int depth = 0) {
    check(depth < 80, "XML nesting too deep");
    Xml x;
    x.tag = in.name().toString();
    check(!QStringList{"include", "plugin", "extension", "attach", "equality", "tendon", "mimic", "flexcomp",
                       "composite"}
               .contains(x.tag),
          "Unsupported model feature: " + x.tag);
    for (auto a : in.attributes())
        x.values[a.name().toString()] = a.value().toString();
    while (in.readNextStartElement())
        x.nodes.push_back(parse(in, depth + 1));
    return x;
}
double number(QString s) {
    bool ok = false;
    double a = s.toDouble(&ok);
    check(ok && std::isfinite(a), "Invalid number: " + s);
    return a;
}
double num(const Attr &a, QString id, double fallback = 0) {
    return a.contains(id) ? number(a[id]) : fallback;
}
Vec values(QString s, int count) {
    const auto fields = s.simplified().split(' ', Qt::SkipEmptyParts);
    check(fields.size() == count, "Invalid vector: " + s);
    Vec v(count);
    for (int i = 0; i < count; i++)
        v[i] = number(fields[i]);
    return v;
}
V3 vec(const Attr &a, QString id, V3 fallback = V3::Zero()) {
    if (!a.contains(id))
        return fallback;
    return values(a[id], 3);
}
M3 rot(const Attr &a) {
    if (a.contains("quat")) {
        Vec v = values(a["quat"], 4);
        check(v.norm() > 1.e-10, "Zero orientation");
        return Eigen::Quaterniond(v[0], v[1], v[2], v[3]).normalized().toRotationMatrix();
    }
    check(!a.contains("euler") && !a.contains("xyaxes") && !a.contains("axisangle") && !a.contains("zaxis"),
          "Use a quaternion for MJCF frames");
    V3 v = vec(a, "rpy");
    return (Eigen::AngleAxisd(v.z(), V3::UnitZ()) * Eigen::AngleAxisd(v.y(), V3::UnitY()) *
            Eigen::AngleAxisd(v.x(), V3::UnitX()))
        .toRotationMatrix();
}
void inertia(Link &b, const Attr &a, double m, const M3 &r) {
    V3 d = vec(a, "diaginertia", V3(num(a, "ixx"), num(a, "iyy"), num(a, "izz")));
    M3 I;
    I << d.x(), num(a, "ixy"), num(a, "ixz"), num(a, "ixy"), d.y(), num(a, "iyz"), num(a, "ixz"),
        num(a, "iyz"), d.z();
    b.mass = m;
    b.I = r * I * r.transpose();
}
using Defaults = QMap<QString, Attr>;
void classes(const Xml &node, Defaults base, QMap<QString, Defaults> &table) {
    for (auto &n : node.nodes)
        if (n.tag != "default")
            base[n.tag].insert(n.values);
    table[node.values.value("class")] = base;
    for (auto &n : node.nodes)
        if (n.tag == "default")
            classes(n, base, table);
}

void fromMJCF(const Xml &xml, Model &m) {
    check(xml.get("worldbody"), "Missing worldbody");
    check(xml.attrs("compiler").value("angle", "degree") == "radian", "Use MJCF angle=radian");
    QMap<QString, Defaults> table;
    for (auto &x : xml.nodes)
        if (x.tag == "default")
            classes(x, {}, table);
    auto attrs = [&](const Xml &n, QString group = QString()) {
        Attr a = table.value(n.values.value("class", group)).value(n.tag);
        a.insert(n.values);
        return a;
    };
    QMap<QString, double> motors;
    if (auto *act = xml.get("actuator"))
        for (const auto &motor : act->nodes) {
            check(motor.tag == "motor", "Only direct torque motors supported");
            auto a = attrs(motor);
            check(num(a, "gear", 1) == 1, "Only direct motors with gear=1 supported");
            if (a.contains("ctrlrange")) {
                auto lim = values(a["ctrlrange"], 2);
                check(lim[0] == -lim[1] && lim[1] > 0, "Expected symmetric torque limits");
                motors[a["joint"]] = lim[1];
            }
        }
    if (auto *contact = xml.get("contact")) {
        for (const auto &item : contact->nodes) {
            check(item.tag == "exclude", "Only MJCF body exclusions supported for custom contact rules");
            m.exclusions.emplace_back(item.values["body1"], item.values["body2"]);
        }
    }
    std::function<void(const Xml &, int, QString)> add;
    add = [&](const Xml &x, int parent, QString group) {
        auto a = x.values;
        Link b;
        b.parent = parent;
        b.name = a.value("name", "body" + QString::number(m.links.size()));
        b.offset = vec(a, "pos");
        b.frame = rot(a);
        group = a.value("childclass", group);
        auto ia = x.attrs("inertial");
        if (!ia.isEmpty()) {
            check(ia.contains("diaginertia"), "Use explicit diaginertia and optional quaternion");
            b.com = vec(ia, "pos");
            inertia(b, ia, num(ia, "mass"), rot(ia));
        }
        bool found = false;
        for (auto &j : x.nodes)
            if (j.tag == "joint" || j.tag == "freejoint") {
                check(!found, "One joint per link supported");
                found = true;
                auto ja = attrs(j, group);
                auto type = ja.value("type", "hinge");
                if (j.tag == "freejoint" || type == "free") {
                    check(parent == 0 && m.links.size() == 1, "One floating root required");
                    m.floating = true;
                    m.n = 6;
                    continue;
                }
                check(type == "slide" || type == "hinge", "Unsupported joint type " + type);
                check(vec(ja, "pos").isZero() && num(ja, "ref") == 0,
                      "Place joint at body origin with zero reference");
                b.kind = type == "slide" ? Slide : Hinge;
                b.axis = vec(ja, "axis", V3::UnitZ()).normalized();
                b.joint = ja.value("name", b.name);
                b.damping = num(ja, "damping");
                b.loss = num(ja, "frictionloss");
                b.rotor = num(ja, "armature");
                b.spring = num(ja, "stiffness");
                b.limit = motors.value(b.joint, b.limit);
                if (ja.contains("range") && ja["limited"] != "false") {
                    auto lim = values(ja["range"], 2);
                    b.lo = lim[0];
                    b.hi = lim[1];
                }
            }
        int idx = m.add(b);
        for (auto &n : x.nodes)
            if (n.tag == "geom") {
                auto g = attrs(n, group);
                if (g.value("contype") == "0" && g.value("conaffinity") == "0")
                    continue;
                check(!g.contains("mesh") && !g.contains("fromto"),
                      "Use primitive collision geometry with pos/quat");
                Geometry s;
                s.link = idx;
                auto mask = [&](QString key) {
                    bool ok = false;
                    auto bits = g.value(key, "1").toUInt(&ok, 0);
                    check(ok, "Invalid MJCF collision mask");
                    return bits;
                };
                s.contactType = mask("contype");
                s.contactAffinity = mask("conaffinity");
                s.foot = n.values.value("class") == "foot";
                s.center = vec(g, "pos");
                s.axes = rot(g);
                auto type = g.value("type", "sphere");
                if (type == "sphere") {
                    s.type = Sphere;
                    s.size.x() = num(g, "size");
                } else if (type == "box") {
                    s.type = Box;
                    s.size = vec(g, "size");
                } else {
                    check(type == "capsule" || type == "cylinder", "Unsupported collision shape " + type);
                    s.type = type == "capsule" ? Capsule : Cylinder;
                    s.size.head<2>() = values(g["size"], 2);
                }
                if (g.contains("friction"))
                    s.friction = number(g["friction"].simplified().section(' ', 0, 0));
                m.shapes.push_back(s);
            }
        check(ia.contains("mass") || (!x.get("geom") && !found),
              "Explicit mass and inertia required for " + b.name);
        for (auto &child : x.nodes)
            if (child.tag == "body")
                add(child, idx, group);
    };
    for (auto &x : xml.get("worldbody")->nodes) {
        if (x.tag == "body") {
            check(!m.floating, "Only one floating tree supported");
            add(x, 0, {});
        } else if (x.tag == "geom") {
            check(x.values.value("type") == "plane" && vec(x.values, "pos").z() == 0 &&
                      rot(x.values).isIdentity(),
                  "Only the horizontal ground plane at z=0 is supported");
        }
    }
}
void fromURDF(const Xml &x, Model &m, bool floating) {
    QMap<QString, const Xml *> links, parents;
    QMultiMap<QString, QString> children;
    for (const auto &n : x.nodes) {
        if (n.tag == "link") {
            check(!links.contains(n.values["name"]), "Duplicate link");
            links.insert(n.values["name"], &n);
        }
        if (n.tag == "joint") {
            auto child = n.attrs("child")["link"];
            check(!parents.contains(child), "Multiple parents");
            parents.insert(child, &n);
            children.insert(n.attrs("parent")["link"], child);
        }
    }
    m.floating = floating;
    m.n = floating ? 6 : 0;
    std::function<void(QString, int)> add;
    add = [&](QString name, int parent) {
        check(links.contains(name) && m.links.size() <= 100, "Invalid URDF link tree");
        auto &n = *links[name];
        Link b;
        b.name = name;
        b.parent = parent;
        if (parent) {
            auto &j = *parents[name];
            auto o = j.attrs("origin");
            b.offset = vec(o, "xyz");
            b.frame = rot(o);
            auto type = j.values["type"];
            check(QStringList{"prismatic", "revolute", "continuous", "fixed"}.contains(type),
                  "Unsupported URDF joint");
            b.kind = type == "fixed" ? Fixed : type == "prismatic" ? Slide : Hinge;
            b.axis = vec(j.attrs("axis"), "xyz", V3::UnitX()).normalized();
            b.joint = j.values["name"];
            auto lim = j.attrs("limit");
            if (type != "continuous") {
                b.lo = num(lim, "lower", b.lo);
                b.hi = num(lim, "upper", b.hi);
            }
            b.limit = num(lim, "effort", b.limit);
            b.speed = num(lim, "velocity", b.speed);
            b.damping = num(j.attrs("dynamics"), "damping");
            b.loss = num(j.attrs("dynamics"), "friction");
        }
        if (auto i = n.get("inertial")) {
            b.com = vec(i->attrs("origin"), "xyz");
            inertia(b, i->attrs("inertia"), num(i->attrs("mass"), "value"), rot(i->attrs("origin")));
        }
        int idx = m.add(b);
        for (auto &c : n.nodes)
            if (c.tag == "collision") {
                Geometry g;
                g.link = idx;
                g.center = vec(c.attrs("origin"), "xyz");
                g.axes = rot(c.attrs("origin"));
                auto geom = c.get("geometry");
                check(geom && geom->nodes.size() == 1, "Missing geometry");
                auto &shape = geom->nodes.front();
                if (shape.tag == "box") {
                    g.type = Box;
                    g.size = vec(shape.values, "size") / 2;
                } else if (shape.tag == "sphere")
                    g.size.x() = num(shape.values, "radius");
                else {
                    check(shape.tag == "cylinder" || shape.tag == "capsule",
                          "Use primitive URDF collision geometry");
                    g.type = shape.tag == "cylinder" ? Cylinder : Capsule;
                    g.size = V3(num(shape.values, "radius"), num(shape.values, "length") / 2, 0);
                }
                m.shapes.push_back(g);
            }
        for (auto child : children.values(name))
            add(child, idx);
    };
    for (auto name : links.keys())
        if (!parents.contains(name)) {
            check(m.links.size() == 1, "URDF requires one root");
            add(name, 0);
        }
    check(int(m.links.size()) == links.size() + 1 && parents.size() + 1 == links.size(), "Disconnected URDF");
}
void builtIn(Model &m, bool leg) {
    for (int i = 0; i < 2; i++) {
        Link b;
        b.parent = i;
        b.kind = leg ? Slide : Hinge;
        b.name = b.joint = leg ? (i ? "leg" : "lift") : (i ? "elbow" : "shoulder");
        b.mass = leg ? (i ? .28 : 3.) : (i ? .7 : 1.);
        b.offset = leg ? V3(0, 0, i ? -.39 : .43) : (i ? V3(.5, 0, 0) : V3(0, 0, 1.5));
        b.axis = leg ? V3(0, 0, i ? -1 : 1) : V3(0, 1, 0);
        Geometry g;
        g.link = i + 1;
        if (leg) {
            if (i) {
                b.lo = -.18;
                b.hi = .15;
                b.damping = 3;
                b.limit = 210;
                g.size.x() = .04;
            } else {
                g.type = Box;
                g.size = V3(.08, .08, .055);
            }
            b.I = M3::Identity() * .001;
        } else {
            double len = i ? .4 : .5;
            b.com = g.center = V3(len / 2, 0, 0);
            b.I = V3(.00025, b.mass * len * len / 12, b.mass * len * len / 12).asDiagonal();
            g.type = Capsule;
            g.size = V3(.022, len / 2, 0);
            g.axes = Eigen::AngleAxisd(1.5707963267948966, V3::UnitY()).toRotationMatrix();
        }
        m.add(b);
        m.shapes.push_back(g);
    }
}
} // namespace
Model loadModel(const Obj &spec) {
    Model m;
    auto file = spec["model"].toString();
    if (file == "hopper" || file == "pendulum")
        builtIn(m, file == "hopper");
    else {
        QFile f(file);
        check(f.open(QIODevice::ReadOnly) && f.size() < 8000000, "Cannot open local model");
        QXmlStreamReader stream(&f);
        while (!stream.atEnd() && !stream.isStartElement()) {
            check(stream.readNext() != QXmlStreamReader::DTD, "DTD not supported");
        }
        check(stream.isStartElement(), "Missing model");
        auto xml = parse(stream);
        while (!stream.atEnd())
            stream.readNext();
        check(!stream.hasError(), "Malformed model XML");
        if (xml.tag == "robot")
            fromURDF(xml, m, spec["floating"].toBool());
        else {
            check(xml.tag == "mujoco", "Expected URDF or MJCF");
            fromMJCF(xml, m);
        }
    }
    check(m.n > 0 && m.n <= 48 && m.links.size() <= 100 && m.shapes.size() <= 300,
          "Expected 1..48 coordinates, up to 99 links and 300 shapes");
    QStringList joints, names;
    for (int i = 1; i < int(m.links.size()); ++i) {
        const Link &b = m.links[i];
        check(!b.name.isEmpty() && !names.contains(b.name), "Expected unique link names");
        names.append(b.name);
        if (b.dof >= 0) {
            check(!b.joint.isEmpty() && !joints.contains(b.joint), "Expected unique joint names");
            joints.append(b.joint);
            check(b.axis.norm() > .999 && b.lo < b.hi && b.rotor >= 0 && b.damping >= 0 && b.loss >= 0 &&
                      b.spring >= 0 && b.limit > 0 && b.speed > 0,
                  "Invalid joint parameters on " + b.name);
        }
        V3 moments = Eigen::SelfAdjointEigenSolver<M3>(b.I).eigenvalues();
        check(moments.minCoeff() >= -1.e-12 && 2 * moments.maxCoeff() <= moments.sum() + 1.e-9 && b.mass >= 0,
              "Invalid inertia for " + b.name);
        check((b.kind == Fixed && !(m.floating && i == 1)) || b.mass > 0,
              "Moving body without mass: " + b.name);
    }
    for (const auto &[a, b] : m.exclusions)
        check(names.contains(a) && names.contains(b), "Unknown MJCF contact exclusion");
    QStringList feet;
    if (spec.contains("footLinks")) {
        check(spec["footLinks"].isArray(), "Expected footLinks array");
        for (auto item : spec["footLinks"].toArray()) {
            check(names.contains(item.toString()), "Unknown foot link " + item.toString());
            feet.append(item.toString());
        }
    }
    for (auto &g : m.shapes) {
        const auto &name = m.links[g.link].name;
        g.foot = spec.contains("footLinks") ? feet.contains(name)
                                            : g.foot || name.endsWith("foot", Qt::CaseInsensitive) ||
                                                  (name.endsWith("_calf") && g.type == Sphere) ||
                                                  (file == "hopper" && name == "leg");
        check(g.size.x() > 0 && g.friction >= 0 && (g.type == Sphere || g.size.y() > 0) &&
                  (g.type != Box || g.size.z() > 0),
              "Invalid geometry");
    }
    return m;
}

struct SelfCollision::Impl {
    std::vector<std::shared_ptr<fcl::CollisionGeometryd>> geometry;
    std::vector<fcl::Transform3d> world;
    std::vector<V3> extents;
    std::vector<std::pair<int, int>> pairs;
};

SelfCollision::SelfCollision(const Model &m) : impl(std::make_unique<Impl>()) {
    // Merge fixed subtrees for filtering. Moving links separated by one
    // joint share a mechanical interface and must not repel one another.
    std::vector<int> owner(m.links.size());
    for (int i = 1; i < int(m.links.size()); ++i) {
        const auto &b = m.links[i];
        owner[i] = (b.parent && b.kind == Fixed) ? owner[b.parent] : i;
    }
    for (int i = 0; i < int(m.shapes.size()); ++i) {
        const auto &a = m.shapes[i];
        auto size = a.size;
        if (a.type == Box)
            impl->geometry.push_back(std::make_shared<fcl::Boxd>(2 * size.x(), 2 * size.y(), 2 * size.z()));
        else if (a.type == Sphere)
            impl->geometry.push_back(std::make_shared<fcl::Sphered>(size.x()));
        else if (a.type == Cylinder)
            impl->geometry.push_back(std::make_shared<fcl::Cylinderd>(size.x(), 2 * size.y()));
        else
            impl->geometry.push_back(std::make_shared<fcl::Capsuled>(size.x(), 2 * size.y()));
        for (int j = 0; j < i; ++j) {
            const auto &b = m.shapes[j];
            int x = owner[a.link], y = owner[b.link];
            if (x == y || owner[m.links[x].parent] == y || owner[m.links[y].parent] == x ||
                !((a.contactType & b.contactAffinity) || (b.contactType & a.contactAffinity)))
                continue;
            const auto &u = m.links[a.link].name, &v = m.links[b.link].name;
            if (std::any_of(m.exclusions.begin(), m.exclusions.end(), [&](const auto &ex) {
                    return (ex.first == u && ex.second == v) || (ex.first == v && ex.second == u);
                }))
                continue;
            impl->pairs.emplace_back(i, j);
        }
    }
    impl->world.resize(m.shapes.size(), fcl::Transform3d::Identity());
    impl->extents.resize(m.shapes.size());
}
SelfCollision::~SelfCollision() = default;

std::vector<SelfContact> SelfCollision::detect(const Model &model, const Mat &poses) {
    for (size_t i = 0; i < model.shapes.size(); ++i) {
        const auto &g = model.shapes[i];
        Eigen::Map<const M3> rotation(poses.col(g.link).data() + 3);
        auto &t = impl->world[i];
        t.linear() = rotation * g.axes;
        t.translation() = poses.col(g.link).head<3>() + rotation * g.center;
        V3 half = g.size;
        if (g.type != Box)
            half = V3(g.size.x(), g.size.x(), g.size.y() + (g.type == Cylinder ? 0 : g.size.x()));
        impl->extents[i] = t.linear().cwiseAbs() * half;
    }
    std::vector<SelfContact> result;
    const fcl::CollisionRequestd request(4, true);
    for (auto [i, j] : impl->pairs) {
        const auto &ta = impl->world[i], &tb = impl->world[j];
        if (((ta.translation() - tb.translation()).cwiseAbs().array() >
             (impl->extents[i] + impl->extents[j]).array())
                .any())
            continue;
        fcl::CollisionResultd hits;
        auto a = impl->geometry[i].get(), b = impl->geometry[j].get();
        fcl::collide(a, ta, b, tb, request, hits);
        const auto &g = model.shapes[i], &h = model.shapes[j];
        for (size_t k = 0; k < hits.numContacts(); ++k) {
            const auto &c = hits.getContact(k);
            if (!(c.penetration_depth > 0))
                continue;
            V3 n = c.normal;
            if (c.o1 == b)
                n = -n;
            if (!(n.norm() > 1.e-10))
                n = tb.translation() - ta.translation();
            check(n.norm() > 1.e-10 && n.allFinite() && c.pos.allFinite(),
                  "Degenerate self-contact, separate initial shapes");
            result.push_back({g.link, h.link, c.pos, n.normalized(), c.penetration_depth,
                              std::sqrt(g.friction * h.friction)});
        }
    }
    return result;
}
} // namespace gt::analysis::robot
