#include "analysis/ArticulatedDynamics.h"
#include "analysis/ArticulatedModel.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/LagrangianAD.h"
#include <Eigen/Cholesky>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QSaveFile>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#include <memory>

namespace gt::analysis {
namespace robot {
namespace {
using casadi::SX;
using Arr = QJsonArray;
constexpr double pi = 3.141592653589793;
using Quat = Eigen::Quaterniond;
template <typename T> Arr arr(const Eigen::MatrixBase<T> &v) {
    Arr a;
    for (Eigen::Index i = 0; i < v.rows(); ++i)
        for (Eigen::Index j = 0; j < v.cols(); ++j)
            a.append(v(i, j));
    return a;
}
double value(const QJsonValue &v) {
    check(v.isDouble() && std::isfinite(v.toDouble()), "Expected finite numeric parameter");
    return v.toDouble();
}
Vec readVec(const Arr &a, int n) {
    check(a.size() == n, "Expected " + QString::number(n) + " parameters");
    Vec v(n);
    for (int i = 0; i < n; i++)
        v[i] = value(a[i]);
    return v;
}
SX sx(const V3 &v) {
    return SX::vertcat({v.x(), v.y(), v.z()});
}
SX sm(const M3 &r) {
    SX a = SX::zeros(3, 3);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            a(i, j) = r(i, j);
    return SX::sparsify(a);
}
SX crossMatrix(const SX &v) {
    SX s = SX::zeros(3, 3);
    s(0, 1) = -v(2);
    s(0, 2) = v(1);
    s(1, 0) = v(2);
    s(1, 2) = -v(0);
    s(2, 0) = -v(1);
    s(2, 1) = v(0);
    return s;
}
SX mul(const SX &a, const SX &b) {
    return SX::mtimes(a, b);
}
struct State {
    Vec q, v;
    Quat orientation = Quat::Identity();
};
struct Terms {
    Mat M, poses, twists;
    Vec bias;
    Eigen::VectorXd obs;
    explicit Terms(const Model &m)
        : M(m.n, m.n), poses(12, m.links.size()), twists(6 * m.links.size(), m.n), bias(m.n), obs(8) {}
    V3 p(int i) const {
        return poses.col(i).head<3>();
    }
    M3 R(int i) const {
        return Eigen::Map<const M3>(poses.col(i).data() + 3);
    }
};
// Reduced coordinates impose hinge/slide compatibility by construction. Every
// energy and velocity here is a function of the same q,v as the actuator work.
class Equations {
    casadi::Function f;
    std::vector<const double *> args;
    std::vector<double *> res;
    std::vector<casadi_int> iw;
    std::vector<double> work;

  public:
    explicit Equations(const Model &m, double gravity, bool variableSpring) {
        SX stiffness = SX::sym("stiffness");
        SX q = SX::sym("q", m.n), v = SX::sym("v", m.n), frame = SX::sym("base", 3, 3);
        SX T = 0., V = 0., center = SX::zeros(3, 1);
        double total = 0;
        std::vector<SX> p{SX::zeros(3, 1)}, R{SX::eye(3)}, poses, twists;
        poses.push_back(SX::vertcat({p[0], SX::vec(R[0])}));
        twists.push_back(SX::zeros(6, 1));
        for (int i = 1; i < int(m.links.size()); ++i) {
            auto &b = m.links[i];
            SX x = p[b.parent] + mul(R[b.parent], sx(b.offset)), r = mul(R[b.parent], sm(b.frame));
            if (i == 1 && m.floating) {
                x = q(casadi::Slice(0, 3));
                // Only first and second differentials of exp at zero enter the
                // Lagrange equations. Retract on SO(3) after each accepted step.
                SX a = crossMatrix(q(casadi::Slice(3, 6)));
                r = mul(frame, SX::eye(3) + a + 0.5 * mul(a, a));
            } else if (b.kind == Hinge) {
                SX a = crossMatrix(sx(b.axis)), angle = q(b.dof);
                using std::cos;
                using std::sin;
                r = mul(r, SX::eye(3) + sin(angle) * a + (1 - cos(angle)) * mul(a, a));
            } else if (b.kind == Slide)
                x += mul(r, sx(b.axis)) * q(b.dof);
            if (b.dof >= 0) {
                T += .5 * b.rotor * v(b.dof) * v(b.dof);
                const SX k = variableSpring && b.dof == 1 ? stiffness : SX(b.spring);
                V += .5 * k * q(b.dof) * q(b.dof);
            }
            p.push_back(x);
            R.push_back(r);
            SX c = x + mul(r, sx(b.com)), cdot = SX::jtimes(c, q, v);
            SX W = mul(r.T(), SX::jtimes(r, q, v));
            SX w = SX::vertcat({W(2, 1), W(0, 2), W(1, 0)});
            T += .5 * (b.mass * SX::dot(cdot, cdot) + SX::dot(w, mul(sm(b.I), w)));
            V += gravity * b.mass * c(2);
            total += b.mass;
            center += b.mass * c;
            poses.push_back(SX::vertcat({x, SX::vec(r)}));
            twists.push_back(SX::vertcat({SX::jtimes(x, q, v), mul(r, w)}));
        }
        check(total > 0, "Zero system mass");
        center /= total;
        if (m.floating) {
            // Choose the system COM as the three translational coordinates.
            // Subtract the translation already in T before adding COM motion.
            SX translation = q(casadi::Slice(0, 3)), shift = translation - center;
            SX centroidRate = SX::jtimes(center, q, v), delta = SX::jtimes(shift, q, v);
            SX u = v(casadi::Slice(0, 3));
            T += .5 * total * (SX::dot(u, u) - SX::dot(centroidRate, centroidRate));
            V += gravity * total * shift(2);
            for (int i = 1; i < int(m.links.size()); ++i) {
                poses[i] += SX::vertcat({shift, SX::zeros(9, 1)});
                twists[i] += SX::vertcat({delta, SX::zeros(3, 1)});
            }
            center = translation;
        }
        auto eval = [&](SX a) {
            if (m.floating)
                a = SX::substitute(a, q(casadi::Slice(3, 6)), SX::zeros(3, 1));
            return SX::densify(a);
        };
        SX M = lagrangian::mass(T, v), h = lagrangian::bias(T, q, v) + SX::gradient(V, q);
        SX obs = SX::vertcat({center, SX::jtimes(center, q, v), T, V});
        f = casadi::Function("cgcs_articulated", std::vector<SX>{q, v, frame, stiffness},
                             std::vector<SX>{eval(M), eval(h), eval(SX::horzcat(poses)),
                                             eval(SX::jacobian(SX::vertcat(twists), v)), eval(obs)},
                             {{"cse", true}});
        args.resize(f.sz_arg());
        res.resize(f.sz_res());
        iw.resize(f.sz_iw());
        work.resize(f.sz_w());
    }
    void operator()(const State &s, Terms &e, double stiffness = 0.) {
        M3 r = s.orientation.toRotationMatrix();
        args[0] = s.q.data();
        args[1] = s.v.data();
        args[2] = r.data();
        args[3] = &stiffness;
        res[0] = e.M.data();
        res[1] = e.bias.data();
        res[2] = e.poses.data();
        res[3] = e.twists.data();
        res[4] = e.obs.data();
        check(f(args.data(), res.data(), iw.data(), work.data(), 0) == 0, "AD evaluation failed");
    }
};
double ramp(double t, double a, double b) {
    double u = std::clamp((t - a) / (b - a), 0., 1.);
    return u * u * (3. - 2. * u);
}
struct Servo {
    int index;
    double kp, kd, limit, power, speed;
    std::vector<Eigen::Vector4d> points;
    double get(double t, double x, double v) const {
        auto sample = points.front();
        for (size_t i = 1; i < points.size(); ++i) {
            auto &next = points[i];
            if (t < next[0]) {
                sample += std::clamp((t - sample[0]) / (next[0] - sample[0]), 0., 1.) * (next - sample);
                break;
            }
            sample = next;
        }
        double tau = kp * (sample[1] - x) + kd * (sample[2] - v) + sample[3];
        double cap = std::min(limit, power / std::max(1.e-8, std::abs(v)));
        return std::abs(v) >= speed && tau * v > 0 ? 0. : std::clamp(tau, -cap, cap);
    }
};
struct MotorControl {
    bool go, flip, leg;
    std::vector<Servo> servos;
    struct Axis {
        int i, j;
        bool front;
        double limit;
    };
    std::vector<Axis> axes;
    explicit MotorControl(const Model &m, const Obj &spec) {
        QString profile = spec["profile"].toString("passive");
        flip = profile == "flip";
        go = profile == "go2" || flip;
        leg = profile == "hopper";
        check(go || leg || profile == "pendulum" || profile == "passive", "Unknown profile");
        if (go) {
            check(m.floating && m.n == 18, "Choose floating Go2 with 12 leg joints");
            for (QString foot : {"FR", "FL", "RR", "RL"}) {
                int j = 0;
                for (QString name : {"hip", "thigh", "calf"}) {
                    const auto &b = m.byJoint(foot + "_" + name + "_joint");
                    check(b.kind == Hinge, "Expected Go2 revolute joints");
                    axes.push_back({b.dof, j, foot[0] == 'F', std::min(b.limit, j == 2 ? 45.43 : 23.7)});
                    ++j;
                }
            }
        }
        auto cfg = spec["servos"].toObject();
        check(cfg.isEmpty() || profile == "passive", "Select custom controls to use servos");
        for (auto it = cfg.begin(); it != cfg.end(); ++it) {
            auto &b = m.byJoint(it.key());
            auto o = it.value().toObject();
            Servo a{b.dof,
                    value(o["kp"]),
                    value(o["kd"]),
                    std::min(value(o["limit"]), b.limit),
                    value(o["power"]),
                    value(o["speed"]),
                    {}};
            check(a.kp >= 0 && a.kd >= 0 && a.limit > 0 && a.power > 0 && a.speed > 0, "Invalid servo limits");
            for (auto pt : o["points"].toArray()) {
                Vec p = readVec(pt.toArray(), 4);
                check(p[0] >= 0 && (a.points.empty() || p[0] > a.points.back()[0]), "Invalid servo times");
                a.points.emplace_back(p);
            }
            check(!a.points.empty(), "Missing servo points");
            servos.push_back(a);
        }
    }
    void drive(const State &s, double t, const Vec &p, Vec &tau) const {
        tau.setZero();
        if (leg) {
            double u = -.115 * ramp(t, .15, .38) + (.115 + p[0]) * ramp(t, .42, .42 + p[1]) -
                       p[0] * ramp(t, .54, .70) - .04 * (ramp(t, .54, .70) - ramp(t, .8, 1.05));
            tau[1] = std::clamp(1300 * (u - s.q[1]) - (t < .59 ? 20. : 75.) * s.v[1], -210., 210.);
        }
        for (auto &a : axes) {
            const int j = a.j, i = a.i;
            double home = j == 0   ? 0
                          : j == 1 ? .9
                                   : -1.8,
                   kp = j == 0   ? 55
                        : j == 1 ? 70
                                 : 80,
                   kd = j == 0   ? 2
                        : j == 1 ? 2.5
                                 : 2.2;
            double target = 0, ff = 0;
            if (flip) {
                kp = j == 0 ? 55 : j == 1 ? 80 : 100;
                const double z = t - .4 - (a.front ? 0 : p[0]), tm = a.front ? p[4] : p[3];
                target = home +
                         (j == 0   ? 0
                          : j == 1 ? .3
                                   : -.6) *
                             ramp(t, .14, .37) +
                         (j == 1 ? p[7] : 0) * ramp(t, .15, .4);
                double ext = j == 0 ? 0 : j == 1 ? (a.front ? p[5] : p[6]) : -.87;
                target += (ext - target) * ramp(z, 0, tm);
                target += ((j == 0   ? 0
                            : j == 1 ? 1.27
                                     : -2.56) -
                           target) *
                          ramp(z, tm + .005, tm + .005 + p[8]);
                target += (home - target) * ramp(t, p[9], p[9] + .1);
                if (j == 2)
                    ff = (a.front ? p[1] : p[2]) * (ramp(z, 0, .013) - ramp(z, tm, tm + .012));
            } else {
                double b = j == 0 ? 0 : j == 1 ? 1 : -2;
                target = home + b * (.27 * ramp(t, .14, .37) - .74 * ramp(t, .405, .405 + p[1]) +
                                     .74 * ramp(t, .54, .71) - .27 * ramp(t, .71, .87));
                if (j == 2)
                    ff = p[0] * (ramp(t, .4, .42) - ramp(t, .475, .505)) * (1 + (a.front ? p[2] : -p[2]));
            }
            // Increase leg impedance for landing, after the thrust phase.
            double landing = go ? ramp(t, flip ? 1.06 : .78, flip ? 1.18 : .88) : 0.;
            kp *= 1 + landing * .75;
            kd *= 1 + landing * .55;
            double v = s.v[i], cap = std::min(a.limit, 550. / std::max(1.e-6, std::abs(v)));
            double cmd = kp * (target - s.q[i]) - kd * v + ff;
            tau[i] = (std::abs(v) >= 30 && cmd * v > 0) ? 0. : std::clamp(cmd, -cap, cap);
        }
        for (auto &a : servos)
            tau[a.index] = a.get(t, s.q[a.index], s.v[a.index]);
    }
};
// Normal compliance: lambda = dt * max(0, -k(g + dt*vn) - c*vn).
// Tangential impulses are projected onto the Coulomb disk. The contact
// Jacobian maps velocities at the material point, including sphere spin.
struct Contact {
    int body, shape;
    double gap, mu;
    V3 point;
    Mat J, B;
    M3 A;
    V3 impulse = V3::Zero();
};
void contacts(const Model &m, const Terms &e, std::vector<Contact> &out) {
    out.clear();
    for (auto &g : m.shapes) {
        const int b = g.link;
        const auto r = e.R(b);
        V3 center = e.p(b) + r * g.center;
        if (center.z() > g.size.norm() + g.size.x())
            continue;
        M3 axes = r * g.axes;
        auto add = [&](V3 point) {
            if (point.z() > 0)
                return;
            V3 d = point - e.p(b);
            M3 S;
            S << 0, -d.z(), d.y(), d.z(), 0, -d.x(), -d.y(), d.x(), 0;
            Mat jac = e.twists.middleRows(b * 6, 3) - S * e.twists.middleRows(b * 6 + 3, 3);
            if (jac.squaredNorm() < 1.e-18)
                return;
            out.push_back({b, g.type, point.z(), g.friction, point, std::move(jac), {}, M3::Zero()});
        };
        if (g.type == Box) {
            for (int k = 0; k < 8; k++) {
                V3 offset = g.size;
                for (int j = 0; j < 3; j++)
                    if (k & (1 << j))
                        offset[j] *= -1;
                add(center + axes * offset);
            }
        } else if (g.type == Sphere)
            add(center - V3(0, 0, g.size.x()));
        else {
            V3 axis = axes.col(2), down = -V3::UnitZ();
            if (g.type == Cylinder) {
                down += axis * axis.z();
                down.normalize();
            }
            for (int sign : {-1, 1})
                add(center + g.size.x() * down + sign * g.size.y() * axis);
        }
    }
}
struct Bound {
    int i;
    double dir, gap;
    Vec B;
    double impulse = 0;
};
void advance(const Model &m, State &s, Terms &e, const Vec &tau, std::vector<Contact> &cs, double dt, double k,
             double damp, double mu) {
    // Velocity-implicit joint damping and locally linearized bearing friction.
    Vec rhs = tau - e.bias;
    for (auto &b : m.links)
        if (b.dof >= 0) {
            const int i = b.dof;
            double c = b.damping + b.loss / std::max(.05, std::abs(s.v[i]));
            rhs[i] -= c * s.v[i];
            e.M(i, i) += dt * c;
        }
    Eigen::LLT<Mat> factor(e.M);
    check(factor.info() == Eigen::Success, "Non-positive generalized mass matrix");
    V3 previous = V3::Zero();
    if (m.floating)
        previous = s.v.head<3>();
    s.v += dt * factor.solve(rhs);
    for (auto &c : cs) {
        c.B = factor.solve(c.J.transpose());
        c.A = c.J * c.B;
    }
    std::vector<Bound> bounds;
    for (auto &b : m.links)
        if (b.dof >= 0) {
            int i = b.dof;
            if (s.q[i] < b.lo || s.q[i] > b.hi) {
                double dir = s.q[i] < b.lo ? 1 : -1;
                bounds.push_back(
                    {i, dir, dir > 0 ? s.q[i] - b.lo : b.hi - s.q[i], factor.solve(Vec::Unit(m.n, i))});
            }
        }
    const double compliance = 1 / (dt * (dt * k + damp)), stabilize = k / (dt * k + damp);
    for (int sweep = 0; sweep < 24 && (!cs.empty() || !bounds.empty()); ++sweep) {
        double change = 0.;
        for (auto &c : cs) {
            V3 vel = c.J * s.v, prev = c.impulse;
            c.impulse.z() = std::max(0., prev.z() - (vel.z() + stabilize * c.gap + compliance * prev.z()) /
                                                        (c.A(2, 2) + compliance));
            const double cap = c.impulse.z() * (mu < 0 ? c.mu : mu);
            // A scalar proximal step preserves the direction of sliding.
            c.impulse.head<2>() -= vel.head<2>() / std::max(1.e-9, c.A(0, 0) + c.A(1, 1));
            double rn = c.impulse.head<2>().norm();
            if (rn > cap)
                c.impulse.head<2>() *= cap / rn;
            s.v.noalias() += c.B * (c.impulse - prev);
            change = std::max(change, (c.impulse - prev).squaredNorm());
        }
        for (auto &b : bounds) {
            const double old = b.impulse;
            const double soft = .002 / (dt * .02);
            b.impulse =
                std::max(0., old - (b.dir * s.v[b.i] + b.gap / (.002 + dt) + soft * old) / (b.B[b.i] + soft));
            s.v += b.B * (b.dir * (b.impulse - old));
            change = std::max(change, (b.impulse - old) * (b.impulse - old));
        }
        if (change < 1.e-16)
            break;
    }
    s.q += dt * s.v;
    if (m.floating) {
        // Midpoint translation is exact for uniform gravity during free flight.
        s.q.head<3>() += .5 * dt * (previous - s.v.head<3>());
        V3 increment = s.q.segment<3>(3);
        if (increment.norm() > 1.e-15)
            s.orientation = (s.orientation * Quat(Eigen::AngleAxisd(increment.norm(), increment.normalized())))
                                .normalized();
        s.q.segment<3>(3).setZero();
    }
}
// Smooth conservative check on fixed-base pendula.
void rk4(Equations &eq, State &s, double dt, Terms &e) {
    auto acc = [&](const State &u) {
        eq(u, e);
        return Vec(e.M.llt().solve(-e.bias));
    };
    Vec a1 = e.M.llt().solve(-e.bias);
    State b{s.q + .5 * dt * s.v, s.v + .5 * dt * a1};
    Vec a2 = acc(b);
    State c{s.q + .5 * dt * b.v, s.v + .5 * dt * a2};
    Vec a3 = acc(c);
    State d{s.q + dt * c.v, s.v + dt * a3};
    Vec a4 = acc(d);
    s.q += dt / 6 * (s.v + 2 * b.v + 2 * c.v + d.v);
    s.v += dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4);
}
Arr positions(const Model &m, const State &s, const Terms &e) {
    if (!m.floating)
        return arr(s.q);
    Arr a = arr(e.p(1));
    auto q = s.orientation;
    for (double u : {q.w(), q.x(), q.y(), q.z()})
        a.append(u);
    for (int i = 6; i < m.n; i++)
        a.append(s.q[i]);
    return a;
}
Vec velocities(const Model &m, const State &s, const Terms &e) {
    Vec u = s.v;
    if (m.floating)
        u.head<3>() = e.twists.middleRows(6, 3) * s.v;
    return u;
}
void frame(const Model &m, const Terms &e, double t, bool supported, Arr &frames) {
    Arr links, centers, framesR;
    for (int i = 0; i < int(m.links.size()); ++i)
        links.append(arr(e.p(i)));
    for (auto &g : m.shapes) {
        centers.append(arr(e.p(g.link) + e.R(g.link) * g.center));
        framesR.append(arr(e.R(g.link) * g.axes));
    }
    frames.append(Arr{t, links, centers, framesR, arr(e.obs.head(3)), int(supported)});
}
struct Run {
    Model model;
    Obj spec;
    MotorControl controller;
    double dt, duration, k, damp, mu, gravity;
    bool ground;
    Equations equations;
    State initial;
    Run(const Obj &cfg)
        : model(loadModel(cfg)), spec(cfg), controller(model, cfg), dt(cfg["dt"].toDouble(.001)),
          duration(cfg["duration"].toDouble(2.2)), k(cfg["groundStiffness"].toDouble(400000)),
          damp(cfg["groundDamping"].toDouble(500)), mu(cfg["friction"].toDouble(-1.)),
          gravity(cfg["gravity"].toDouble(9.81)), ground(cfg["floor"].toBool(true)),
          equations(model, gravity, controller.leg), initial{Vec::Zero(model.n), Vec::Zero(model.n)} {
        auto &m = model;
        check(dt >= 1.e-5 && dt <= .005 && duration >= .01 && duration <= 30 && duration / dt <= 100000,
              "Invalid time step or duration");
        check(k > 0 && damp >= 0 && (mu == -1 || mu >= 0) && gravity >= 0,
              "Invalid contact or gravity parameter");
        if (m.floating) {
            initial.q.head<3>() = m.links[1].offset;
            initial.orientation = Quat(m.links[1].frame);
        }
        if (controller.go) {
            initial.q[2] = .287;
            for (auto &a : controller.axes)
                initial.q[a.i] = a.j == 0 ? 0 : a.j == 1 ? .9 : -1.8;
        }
        if (spec.contains("qpos")) {
            Vec x = readVec(spec["qpos"].toArray(), m.n + int(m.floating));
            if (m.floating) {
                initial.q.head<3>() = x.head<3>();
                initial.orientation = Quat(x[3], x[4], x[5], x[6]);
                check(initial.orientation.norm() > 1.e-10, "Zero initial quaternion");
                initial.orientation.normalize();
                initial.q.tail(m.n - 6) = x.tail(m.n - 6);
            } else
                initial.q = x;
        }
        if (spec.contains("qvel"))
            initial.v = readVec(spec["qvel"].toArray(), m.n);
        if (m.floating) {
            // User data describe the root link. Shift only the internal state.
            Terms e(m);
            equations(initial, e);
            V3 dx = initial.q.head<3>() - e.p(1),
               dv = initial.v.head<3>() - e.twists.middleRows(6, 3) * initial.v;
            initial.q.head<3>() += dx;
            initial.v.head<3>() += dv;
        }
    }
    Obj simulate(const Vec &p, ArticulatedResult *output = nullptr) {
        auto &m = model;
        State s = initial;
        Terms e(m);
        const int n = int(std::round(duration / dt)), skip = std::max(1, int(std::round(.01 / dt)));
        const bool leg = controller.leg, go = controller.go, conservative = spec["profile"] == "pendulum";
        Vec tau = Vec::Zero(m.n);
        double z0 = 0, z = 0, peak = -1e5, maxPower = 0, peakTorque = 0, work = 0, energy0 = 0, drift = 0,
               rotation = 0, previous = 0, tilt = 0, maxTilt = 0, flight = 0, takeoff = 0, touchdown = 0,
               air = -1, penetration = 0, ballistic = 0, maxReaction = 0;
        V3 release = V3::Zero(), velocity = V3::Zero();
        double otherGround = 0, bodyCOMError = 0, maxLimit = 0;
        bool landed = false, started = false;
        Arr frames;
        QByteArray csv;
        QTextStream log(&csv, QIODevice::WriteOnly);
        log.setRealNumberPrecision(14);
        if (output) {
            log << "time_s,com_dz_m,world_contact,absolute_work_J,com_x,com_y,com_z,vx,vy,vz,kinetic,potential,"
                   "ground_N,Lx,Ly,Lz";
            for (int i = 0; i < m.n + int(m.floating); ++i)
                log << ",q" << i;
            for (int i = 0; i < m.n; ++i)
                log << ",v" << i;
            for (int i = 0; i < m.n; ++i)
                log << ",effort" << i;
            log << "\n";
        }
        V3 angular = V3::Zero();
        double angularError = 0;
        std::vector<Contact> cs;
        for (int step = 0; step <= n; ++step) {
            double t = dt * step;
            equations(s, e, leg ? p[2] : 0.);
            if (m.floating) {
                // Discrete balance about the translating COM. V, joint drives,
                // limit torques and damping have zero resultant moment about it.
                // The previous contact impulses supply the external moment.
                M3 R = e.R(1);
                auto rows = e.M.middleRows(3, 3);
                if (step == 0)
                    angular = R * (rows * s.v);
                else {
                    const M3 locked = rows.middleCols(3, 3);
                    Eigen::LLT<M3> chol(locked);
                    check(chol.info() == Eigen::Success, "Singular locked inertia");
                    const V3 correction = chol.solve(R.transpose() * angular - rows * s.v);
                    s.v.segment<3>(3) += correction;
                    equations(s, e);
                }
                // Independent check from each link's orbital and spin momentum.
                V3 measured = V3::Zero();
                for (int i = 1; i < int(m.links.size()); ++i) {
                    const Link &b = m.links[i];
                    const M3 r = e.R(i);
                    const V3 offset = r * b.com, arm = e.p(i) + offset - e.obs.head<3>();
                    const V3 w = e.twists.middleRows(6 * i + 3, 3) * s.v;
                    const V3 u = e.twists.middleRows(6 * i, 3) * s.v + w.cross(offset);
                    measured += arm.cross(b.mass * u) + r * b.I * r.transpose() * w;
                }
                angularError = std::max(angularError, (measured - angular).norm());
            }
            check(e.obs.allFinite() && s.v.squaredNorm() < 1.e10, "Unstable trajectory, reduce dt");
            if (ground)
                contacts(m, e, cs);
            bool nonFoot = false;
            for (auto &c : cs) {
                penetration = std::max(penetration, -c.gap);
                if (go && (c.shape != Sphere || !m.links[c.body].name.endsWith("_calf")))
                    nonFoot = true;
            }
            for (auto &b : m.links)
                if (b.dof >= 0)
                    maxLimit = std::max({maxLimit, b.lo - s.q[b.dof], s.q[b.dof] - b.hi});
            if (nonFoot)
                otherGround += dt;
            if (m.floating) {
                V3 actual = V3::Zero();
                double mass = 0;
                for (int i = 1; i < int(m.links.size()); ++i) {
                    const Link &b = m.links[i];
                    actual += b.mass * (e.p(i) + e.R(i) * b.com);
                    mass += b.mass;
                }
                bodyCOMError = std::max(bodyCOMError, (actual / mass - e.obs.head<3>()).norm());
            }
            controller.drive(s, t, p, tau);
            if (!step) {
                z0 = e.obs[2];
                energy0 = e.obs[6] + e.obs[7];
            }
            z = e.obs[2] - z0;
            if (t > .4 || (!leg && !go))
                peak = std::max(peak, z);
            drift = std::max(drift, std::abs(e.obs[6] + e.obs[7] - energy0));
            if (m.floating) {
                M3 r = s.orientation.toRotationMatrix();
                double angle = std::atan2(-r(2, 0), r(0, 0));
                if (step)
                    rotation += std::remainder(angle - previous, 2 * pi);
                previous = angle;
                tilt = std::acos(std::clamp(r(2, 2), -1., 1.));
                maxTilt = std::max(maxTilt, tilt);
            }
            auto power = (tau.array() * s.v.array()).abs().eval();
            maxPower = std::max(maxPower, power.maxCoeff());
            peakTorque = std::max(peakTorque, tau.cwiseAbs().maxCoeff());
            const bool sample = output && (step % skip == 0 || step == n);
            if (sample) {
                log << t << ',' << z << ',' << int(!cs.empty()) << ',' << work;
                for (double u : e.obs)
                    log << ',' << u;
                frame(m, e, t, !cs.empty(), frames);
            }
            if (!cs.empty() || step == n) {
                if (air >= 0 && t - air >= .01 && t - air > flight) {
                    flight = t - air;
                    takeoff = air;
                    touchdown = t;
                    landed = !cs.empty();
                    V3 error = e.obs.head<3>() -
                               (release + velocity * flight - .5 * gravity * flight * flight * V3::UnitZ());
                    ballistic = error.norm();
                }
                if (!cs.empty()) {
                    started = true;
                    air = -1;
                }
            } else if (started && air < 0) {
                air = t;
                release = e.obs.head<3>();
                velocity = e.obs.segment<3>(3);
            }
            const V3 before = angular;
            State old;
            if (sample)
                old = s;
            if (step < n) {
                work += power.sum() * dt;
                if (conservative && cs.empty() && controller.servos.empty())
                    rk4(equations, s, dt, e);
                else
                    advance(m, s, e, tau, cs, dt, k, damp, mu);
            }
            double reaction = 0;
            for (auto &c : cs) {
                reaction += c.impulse.z() / dt;
                if (m.floating)
                    angular += (c.point - e.obs.head<3>()).cross(c.impulse);
            }
            maxReaction = std::max(maxReaction, reaction);
            if (sample) {
                log << ',' << reaction;
                for (double u : before)
                    log << ',' << u;
                for (auto u : positions(m, old, e))
                    log << ',' << u.toDouble();
                for (double u : velocities(m, old, e))
                    log << ',' << u;
                for (double u : tau)
                    log << ',' << u;
                log << '\n';
            }
        }
        if (output) {
            log.flush();
            output->samples = csv;
            output->playback["frames"] = frames;
        }
        if (peak < -1.e4)
            peak = z;
        double score = peak - .00015 * work - .008 * s.v.norm() - .25 * maxTilt - (landed ? 0 : .5);
        if (go && (maxTilt > .8 || z < -.07))
            score -= 1;
        return Obj{{"peakRise", peak},
                   {"flight", flight},
                   {"landing", landed},
                   {"takeoff", takeoff},
                   {"touchdown", landed ? QJsonValue(touchdown) : QJsonValue()},
                   {"finalVelocityNorm", s.v.norm()},
                   {"maxPower", maxPower},
                   {"peakEffort", peakTorque},
                   {"absWork", work},
                   {"pitchTurns", rotation / (2 * pi)},
                   {"tilt", maxTilt},
                   {"finalTilt", tilt},
                   {"energyDrift", conservative ? QJsonValue(drift) : QJsonValue()},
                   {"finalRise", z},
                   {"score", score},
                   {"maxPenetration", penetration},
                   {"nonFootContactTime", otherGround},
                   {"centroidError", bodyCOMError},
                   {"angularMomentumError", angularError},
                   {"limitViolation", maxLimit},
                   {"ballisticError", m.floating && flight > 0 ? QJsonValue(ballistic) : QJsonValue()},
                   {"peakGroundForce", maxReaction},
                   {"lastPosition", positions(m, s, e)},
                   {"lastVelocity", arr(velocities(m, s, e))}};
    }
};
Arr defaults(QString profile) {
    if (profile == "flip")
        return {.11296503, 41.90953253, 23.43014016, .09925514, .084,
                .5036997,  2.36479317,  .2657824,    .09213208, .90462434};
    if (profile == "go2")
        return {12, .15, .9};
    if (profile == "hopper")
        return {.08, .065, 360};
    return {};
}
double score(const Obj &r) {
    return r["score"].toDouble() - 4 * r["limitViolation"].toDouble() -
           (r["nonFootContactTime"].toDouble() > 0 ? .5 : 0.);
}
// This outer, bounded search is separate from the AD of the mechanical
// equations. Trial runs reuse the same symbolic graph, not the trajectory.
void improve(Run &run, Vec &p, int budget, Arr &history) {
    const bool leg = run.controller.leg;
    const V3 lo = leg ? V3(.02, .04, 100) : V3(4, .1, -1);
    const V3 hi = leg ? V3(.14, .14, 1050) : V3(35, .20, 1);
    const V3 scale = leg ? V3(.012, .006, 90) : V3(1.5, .004, .06);
    check((p.array() >= lo.array()).all() && (p.array() <= hi.array()).all(),
          "Control parameters outside optimization bounds");
    double current = score(run.simulate(p));
    auto record = [&]() {
        history.append(Obj{{"parameters", arr(p)}, {"score", current}});
        QTextStream(stdout) << "Iteration " << history.size() - 1 << " score " << current << Qt::endl;
    };
    record();
    for (int step = 0; step < budget; step++) {
        V3 g;
        double best = current;
        Vec answer = p;
        auto trial = [&](Vec x) {
            x = x.cwiseMax(lo).cwiseMin(hi);
            double f = score(run.simulate(x));
            if (f > best) {
                answer = x;
                best = f;
            }
            return f;
        };
        for (int j = 0; j < 3; ++j) {
            V3 dir = V3::Unit(j) * scale[j] * .15;
            g[j] = (trial(p + dir) - trial(p - dir)) / .3;
        }
        if (g.norm() > 1.e-9) {
            V3 direction = scale.cwiseProduct(g.normalized());
            for (double h : {1., .5, .25}) {
                if (trial(p + h * direction) > current + 1.e-6)
                    break;
            }
        }
        if (best <= current + 1.e-8)
            break;
        p = answer;
        current = best;
        record();
    }
}
} // namespace
} // namespace robot
ArticulatedResult DynamicAnalysisService::analyzeArticulated(const QJsonObject &spec) {
    using namespace robot;
    const QString profile = spec["profile"].toString("passive"), path = spec["model"].toString();
    for (QString builtin : {"pendulum", "hopper"})
        check((profile == builtin) == (path == builtin), "Incompatible model and simulation profile");
    for (QString field :
         {"dt", "duration", "iterations", "groundStiffness", "groundDamping", "friction", "gravity"})
        if (spec.contains(field))
            value(spec[field]);
    for (QString field : {"qpos", "qvel", "parameters"})
        if (spec.contains(field))
            check(spec[field].isArray(), "Expected array for " + field);
    check(!spec.contains("servos") || spec["servos"].isObject(), "Invalid servos");
    Run run(spec);
    ArticulatedResult out;
    const auto base = defaults(profile);
    Vec p = readVec(spec["parameters"].toArray(base), int(base.size()));
    const int budget = spec["iterations"].toInt(0);
    check(budget >= 0 && budget <= 32 && budget == spec["iterations"].toDouble(0), "Invalid iteration count");
    check((p.size() == 0 || p[1] > 0) && (!run.controller.leg || (std::abs(p[0]) <= .15 && p[2] > 0)),
          "Invalid drive time, stroke or stiffness");
    if (run.controller.flip)
        check(p[3] > 0 && p[4] > 0 && p[8] > 0, "Expected positive times");
    Arr history;
    if (budget) {
        check(run.controller.leg || profile == "go2", "Choose spring leg or Go2 jump for optimization");
        improve(run, p, budget, history);
    }
    auto met = run.simulate(p, &out);
    auto &m = run.model;
    Arr geoms, names, parents;
    Obj qpos, qvel;
    for (auto &b : m.links) {
        parents.append(b.parent);
        names.append(b.name);
        if (b.dof >= 0) {
            qpos[b.joint] = b.dof + int(m.floating);
            qvel[b.joint] = b.dof;
        }
    }
    for (auto &g : m.shapes)
        geoms.append(Arr{g.type, arr(g.size), g.link, g.size.norm()});
    out.summary = {{"engine", "CGCS.LagrangeAD"},
                   {"profile", profile},
                   {"dof", m.n},
                   {"dt", run.dt},
                   {"base", m.floating ? "floating_SO3" : "fixed"},
                   {"bodyNames", names},
                   {"qpos", qpos},
                   {"qvel", qvel},
                   {"groundStiffness", run.k},
                   {"groundDamping", run.damp},
                   {"parameters", arr(p)},
                   {"metrics", met},
                   {"iterations", history}};
    auto &data = out.playback;
    data["metrics"] = met;
    data["parents"] = parents;
    data["geoms"] = geoms;
    data["en"] = spec["en"].toBool();
    data["history"] = history;
    data["profile"] = profile;
    return out;
}

int runRobotAnalysis(const QStringList &args) {
    using namespace robot;
    try {
        check(args.size() == 4, "Usage: cgcs.exe --robot-dynamics config.json output_folder");
        QFile input(args[2]);
        check(input.open(QIODevice::ReadOnly) && input.size() < 4000000, "Cannot load simulation config");
        Obj spec = QJsonDocument::fromJson(input.readAll()).object();
        check(!spec.isEmpty(), "Invalid simulation config");
        QFile html(QCoreApplication::applicationDirPath() + "/tools/robotics/viewer.html");
        check(html.open(QIODevice::ReadOnly), "Missing CGCS playback template");
        auto page = html.readAll();
        check(page.contains("__PAYLOAD__"), "Invalid playback template");
        QDir dest(args[3]);
        check(!args[3].isEmpty() && !dest.exists(), "Choose a new output folder");
        auto result = DynamicAnalysisService::analyzeArticulated(spec);
        check(QDir().mkdir(dest.absolutePath()), "Cannot create output folder");
        auto save = [&](QString name, QByteArray data) {
            QSaveFile f(dest.filePath(name));
            check(f.open(QIODevice::WriteOnly) && f.write(data) == data.size() && f.commit(),
                  "Cannot save " + name);
        };
        save("input.json", QJsonDocument(spec).toJson());
        spec["iterations"] = 0;
        spec["parameters"] = result.summary["parameters"];
        save("replay.json", QJsonDocument(spec).toJson());
        save("result.json", QJsonDocument(result.summary).toJson());
        save("history.csv", result.samples);
        page.replace("__PAYLOAD__",
                     QJsonDocument(result.playback).toJson(QJsonDocument::Compact).replace("<", "\\u003c"));
        save("index.html", page);
        auto met = result.summary["metrics"].toObject();
        QTextStream log(stdout);
        log << "CGCS Lagrange AD   DOF " << result.summary["dof"].toInt() << "   COM rise "
            << met["peakRise"].toDouble() << " m   Flight " << met["flight"].toDouble() << " s   Pitch "
            << met["pitchTurns"].toDouble() << " turns" << Qt::endl;
        auto mode = spec["profile"].toString();
        if ((mode == "go2" || mode == "flip" || mode == "hopper") &&
            (!met["landing"].toBool() || met["finalVelocityNorm"].toDouble() > .5 ||
             met["finalTilt"].toDouble() > .25 || met["nonFootContactTime"].toDouble() > 0 ||
             met["finalRise"].toDouble() < -.07 ||
             (mode == "flip" && std::abs(met["pitchTurns"].toDouble() + 1) > .08)))
            log << "Warning: check landing, orientation and contacts." << Qt::endl;
        return 0;
    } catch (const std::exception &err) {
        QTextStream(stderr) << QString::fromUtf8(err.what()) << Qt::endl;
        return 2;
    }
}
} // namespace gt::analysis
