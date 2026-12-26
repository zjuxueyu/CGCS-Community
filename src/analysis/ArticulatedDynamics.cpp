#include "analysis/ArticulatedDynamics.h"
#include "analysis/ArticulatedModel.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/LagrangianAD.h"
#include <Eigen/Cholesky>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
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
    double pitchAxis = 0., rollAxis = 0.;
    double get(double t, double x, double v, double pScale, double dScale, double timeScale,
               double feedback) const {
        t /= timeScale;
        auto sample = points.front();
        for (size_t i = 1; i < points.size(); ++i) {
            auto &next = points[i];
            if (t < next[0]) {
                sample += std::clamp((t - sample[0]) / (next[0] - sample[0]), 0., 1.) * (next - sample);
                break;
            }
            sample = next;
        }
        double tau =
            kp * pScale * (sample[1] - x) + kd * dScale * (sample[2] / timeScale - v) + sample[3] + feedback;
        double cap = std::min(limit, power / std::max(1.e-8, std::abs(v)));
        return std::abs(v) >= speed && tau * v > 0 ? 0. : std::clamp(tau, -cap, cap);
    }
};
// This state is local to one forward solve. A flight is latched only after
// the final launch stroke to avoid treating a staggered push-off as landing.
struct Feedback {
    int phase = 0;
    bool supported = false, armed = false;
    double airStart = -1, touchdown = -1, pitch = 0, roll = 0, launch = 0;
    Arr transitions;
    void observe(double t, const State &s, bool floating, bool support, bool flip, bool go, double vx) {
        supported = support;
        armed |= support;
        if (floating) {
            const M3 r = s.orientation.toRotationMatrix();
            pitch = std::atan2(-r(2, 0), r(0, 0));
            roll = std::atan2(r(2, 1), r(2, 2));
            // Sample actual velocity, pitch and gyro just before the hind
            // thrust. No dependence on a prescribed friction coefficient.
            if (flip && armed && t <= .49)
                launch = std::clamp(vx + .40 + .5 * (pitch + .365) + .01 * (s.v[4] + 8.2), -.22, .22);
        }
        if (!support && armed && airStart < 0)
            airStart = t;
        if (support)
            airStart = -1;
        const int prev = phase;
        if (phase < 3) {
            if (armed)
                phase = t < .12 ? 0 : t < (go ? .40 : .42) ? 1 : 2;
            if (airStart >= 0 && t - airStart >= .010 && (!go || t > (flip ? .59 : .42)))
                phase = 3;
        } else if (phase == 3 && support) {
            phase = 4;
            touchdown = t;
        } else if (phase == 4 && support && t - touchdown >= .16)
            phase = 5;
        if (phase != prev)
            transitions.append(Obj{{"time", t}, {"phase", phase}});
    }
};
struct MotorControl {
    bool go, flip, leg, closed;
    double delayGain, thighGain, recoveryDamping;
    bool hasBalanceAxes = false;
    std::vector<Servo> servos;
    struct Axis {
        int i, j;
        bool front;
        double limit, speed;
    };
    std::vector<Axis> axes;
    explicit MotorControl(const Model &m, const Obj &spec) {
        QString profile = spec["profile"].toString("passive");
        closed = spec["closedLoop"].toBool();
        delayGain = spec["delayGain"].toDouble(0.);
        thighGain = spec["thighGain"].toDouble(1.);
        recoveryDamping = spec["recoveryDamping"].toDouble(2.5);
        check(std::abs(delayGain) <= .3 && std::abs(thighGain) <= 3 && recoveryDamping >= .5 &&
                  recoveryDamping <= 4.,
              "Check delayGain, thighGain and recoveryDamping");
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
                    axes.push_back({b.dof, j, foot[0] == 'F', std::min(b.limit, j == 2 ? 45.43 : 23.7),
                                    std::min(b.speed, 30.)});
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
                    std::min(value(o["speed"]), b.speed),
                    {}};
            check(a.kp >= 0 && a.kd >= 0 && a.limit > 0 && a.power > 0 && a.speed > 0,
                  "Invalid servo limits");
            for (auto pt : o["points"].toArray()) {
                Vec p = readVec(pt.toArray(), 4);
                check(p[0] >= 0 && (a.points.empty() || p[0] > a.points.back()[0]), "Invalid servo times");
                a.points.emplace_back(p);
            }
            check(!a.points.empty(), "Missing servo points");
            // Apply a body-righting reaction through the hips only. The sign
            // also handles mirrored local axes in custom biped models.
            if (m.floating && b.kind == Hinge) {
                if (std::abs(b.axis.y()) > .99 && (b.joint == "left_hip" || b.joint == "right_hip"))
                    a.pitchAxis = b.axis.y();
                if (std::abs(b.axis.x()) > .99 && (b.joint == "left_hip_roll" || b.joint == "right_hip_roll"))
                    a.rollAxis = b.axis.x();
                hasBalanceAxes |= a.pitchAxis != 0. || a.rollAxis != 0.;
            }
            servos.push_back(a);
        }
    }
    void drive(const State &s, double t, const Vec &p, Vec &tau, Feedback &fb) const {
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
                const double trim = closed ? fb.launch : 0.;
                const double z = t - .4 - (a.front ? 0 : p[0] + delayGain * trim), tm = a.front ? p[4] : p[3];
                target = home +
                         (j == 0   ? 0
                          : j == 1 ? .3
                                   : -.6) *
                             ramp(t, .14, .37) +
                         (j == 1 ? p[7] : 0) * ramp(t, .15, .4);
                // Correct fore/aft launch error by changing the hind thrust
                // lever arm. Gains are tuned for the example, with a weaker
                // response on the reduced-traction side of the nominal gait.
                double correction = thighGain * trim * (trim < 0 ? 1.54 : std::min(.90, .60 + 1.60 * trim));
                double ext = j == 0 ? 0 : j == 1 ? (a.front ? p[5] : p[6] + correction) : -.87;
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
            // Actuate only the leg servos. The torso responds via inertial
            // coupling and ground reaction throughout stance and recovery.
            if (closed && fb.supported && fb.phase >= 4) {
                double weight = ramp(t - fb.touchdown, .08, .22);
                kd *= 1. + weight * (recoveryDamping - 1.);
                double correction = weight * (j == 0   ? 5 * fb.roll + .55 * s.v[3]
                                              : j == 1 ? 6 * fb.pitch + .65 * s.v[4]
                                                       : 0.);
                ff += std::clamp(correction, -4., 4.);
            }
            double cmd = kp * (target - s.q[i]) - kd * v + ff;
            tau[i] = (std::abs(v) >= a.speed && cmd * v > 0) ? 0. : std::clamp(cmd, -cap, cap);
        }
        for (auto &a : servos) {
            double feedback = 0;
            if (closed && fb.supported && fb.phase >= 4) {
                double pitch = a.pitchAxis * (8 * fb.pitch + 1.2 * s.v[4]);
                double roll = a.rollAxis * (8 * fb.roll + 1.2 * s.v[3]);
                feedback = std::clamp(pitch + roll, -5., 5.);
            }
            tau[a.index] = a.get(t, s.q[a.index], s.v[a.index], p[0], p[1], p[2], feedback);
        }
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
    bool foot = false;
    int other = -1; // -1 means contact with the inertial ground
    double tangentialCompliance = 0.; // inverse mass, (m/s)/(N s)
};
Mat pointJacobian(const Terms &e, int b, const V3 &point) {
    V3 d = point - e.p(b);
    M3 S;
    S << 0, -d.z(), d.y(), d.z(), 0, -d.x(), -d.y(), d.x(), 0;
    return e.twists.middleRows(b * 6, 3) - S * e.twists.middleRows(b * 6 + 3, 3);
}
void appendInternal(const Model &m, const Terms &e, SelfCollision &collision, std::vector<Contact> &out) {
    for (auto &hit : collision.detect(m, e.poses)) {
        M3 axes;
        axes.row(2) = hit.normal.transpose();
        V3 tangent = hit.normal.unitOrthogonal();
        axes.row(0) = tangent.transpose();
        axes.row(1) = hit.normal.cross(tangent).transpose();
        // Relative material velocity at one world point produces opposite
        // impulses with zero net linear and angular impulse on the system.
        Mat jac = axes * (pointJacobian(e, hit.second, hit.point) - pointJacobian(e, hit.first, hit.point));
        if (jac.squaredNorm() < 1.e-18)
            continue;
        out.push_back({hit.first, -1, -hit.depth, hit.friction, hit.point, std::move(jac), {}, M3::Zero()});
        out.back().other = hit.second;
    }
}
double groundContacts(const Model &m, const Terms &e, std::vector<Contact> &out) {
    double clearance = 1.e10;
    for (auto &g : m.shapes) {
        const int b = g.link;
        const auto r = e.R(b);
        V3 center = e.p(b) + r * g.center;
        if (!g.foot && center.z() > g.size.norm() + g.size.x())
            continue;
        M3 axes = r * g.axes;
        auto add = [&](V3 point) {
            if (g.foot)
                clearance = std::min(clearance, point.z());
            if (point.z() > 0)
                return;
            Mat jac = pointJacobian(e, b, point);
            if (jac.squaredNorm() < 1.e-18)
                return;
            out.push_back({b, g.type, point.z(), g.friction, point, std::move(jac), {}, M3::Zero()});
            out.back().foot = g.foot;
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
                if (down.norm() < 1.e-9) {
                    V3 bottom = center - V3::UnitZ() * g.size.y();
                    for (int sign : {-1, 1})
                        for (int j : {0, 1})
                            add(bottom + sign * g.size.x() * axes.col(j));
                    continue;
                }
                down.normalize();
            }
            for (int sign : {-1, 1})
                add(center + g.size.x() * down + sign * g.size.y() * axis);
        }
    }
    return clearance == 1.e10 ? 0. : clearance;
}
struct Bound {
    int i;
    double dir, gap;
    Vec B;
    double impulse = 0;
};
void advance(const Model &m, State &s, Terms &e, const Vec &tau, std::vector<Contact> &cs, double dt,
             double k, double damp, double mu, int sweepLimit, double tolerance, double &residual,
             int &iterations) {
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
    // A ground or self impulse can activate a joint stop mid-sweep. Check
    // both directions, building the inverse-mass column only on activation.
    auto activateStops = [&] {
        for (const auto &b : m.links) {
            const int i = b.dof;
            if (i < 0)
                continue;
            const double predicted = s.q[i] + dt * s.v[i];
            if (std::min(s.q[i], predicted) >= b.lo && std::max(s.q[i], predicted) <= b.hi)
                continue;
            const double dir = s.q[i] < b.lo || predicted < b.lo ? 1 : -1;
            if (std::none_of(bounds.begin(), bounds.end(),
                             [&](const auto &item) { return item.i == i && item.dir == dir; }))
                bounds.push_back(
                    {i, dir, dir > 0 ? s.q[i] - b.lo : b.hi - s.q[i], factor.solve(Vec::Unit(m.n, i))});
        }
    };
    activateStops();
    const double compliance = 1 / (dt * (dt * k + damp)), stabilize = k / (dt * k + damp);
    for (int sweep = 0; sweep < sweepLimit && (!cs.empty() || !bounds.empty()); ++sweep) {
        double change = 0.;
        for (auto &c : cs) {
            V3 vel = c.J * s.v, prev = c.impulse;
            c.impulse.z() = std::max(0., prev.z() - (vel.z() + stabilize * c.gap + compliance * prev.z()) /
                                                        (c.A(2, 2) + compliance));
            const double cap = c.impulse.z() * (mu < 0 || c.other >= 0 ? c.mu : mu);
            // A scalar proximal step preserves the direction of sliding.
            // Optional multi-point sole regularization. In sticking contact
            // the solution satisfies v_t + epsilon * impulse_t = 0. This
            // selects a finite distribution of otherwise redundant impulses
            // at the expense of creep proportional to epsilon * dt * F_t.
            const double eps = c.tangentialCompliance;
            const double scale = std::max(1.e-9, c.A(0, 0) + c.A(1, 1) + eps);
            c.impulse.head<2>() -= (vel.head<2>() + eps * prev.head<2>()) / scale;
            double rn = c.impulse.head<2>().norm();
            if (rn > cap)
                c.impulse.head<2>() *= cap / rn;
            s.v.noalias() += c.B * (c.impulse - prev);
            change = std::max(change, (c.impulse - prev).squaredNorm());
        }
        activateStops();
        for (auto &b : bounds) {
            const double old = b.impulse;
            // Predictive unilateral stop. Correct existing overlap gradually
            // without clamping a coordinate or bypassing momentum coupling.
            const double speed = b.gap / (b.gap < 0 ? std::max(.005, dt) : dt);
            b.impulse = std::max(0., old - (b.dir * s.v[b.i] + speed) / b.B[b.i]);
            s.v += b.B * (b.dir * (b.impulse - old));
            change = std::max(change, (b.impulse - old) * (b.impulse - old));
        }
        residual = std::sqrt(change);
        iterations = sweep + 1;
        if (residual < tolerance)
            break;
    }
    s.q += dt * s.v;
    if (m.floating) {
        // Midpoint translation is exact for uniform gravity during free flight.
        s.q.head<3>() += .5 * dt * (previous - s.v.head<3>());
        V3 increment = s.q.segment<3>(3);
        if (increment.norm() > 1.e-15)
            s.orientation =
                (s.orientation * Quat(Eigen::AngleAxisd(increment.norm(), increment.normalized())))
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
    double requestedStep, maxInternalStep;
    int substeps = 1, stepCount = 0;
    bool ground;
    int sweepLimit;
    double tolerance, footCompliance;
    std::unique_ptr<SelfCollision> collision;
    bool hasFeet = false;
    Equations equations;
    State initial;
    Run(const Obj &cfg)
        : model(loadModel(cfg)), spec(cfg), controller(model, cfg), dt(cfg["dt"].toDouble(.001)),
          duration(cfg["duration"].toDouble(2.2)), k(cfg["groundStiffness"].toDouble(400000)),
          damp(cfg["groundDamping"].toDouble(500)), mu(cfg["friction"].toDouble(-1.)),
          gravity(cfg["gravity"].toDouble(9.81)), ground(cfg["floor"].toBool(true)),
          sweepLimit(cfg["contactIterations"].toInt(24)), tolerance(cfg["impulseTolerance"].toDouble(1.e-8)),
          footCompliance(cfg["footTangentialCompliance"].toDouble(0.)),
          equations(model, gravity, controller.leg), initial{Vec::Zero(model.n), Vec::Zero(model.n)} {
        auto &m = model;
        check(dt >= 1.e-5 && dt <= .005 && duration >= .01 && duration <= 30 && duration / dt <= 100000,
              "Invalid time step or duration");
        // Preserve the nominal time grid, including rounding of the final
        // time and sample stride. Re-evaluate drives and contacts at every
        // internal step. Replay retains the original dt and optional cap.
        requestedStep = dt;
        maxInternalStep = cfg["maxInternalStep"].toDouble(0.);
        check(maxInternalStep == 0. || maxInternalStep >= 1.e-5,
              "maxInternalStep must be zero or at least 1e-5 seconds");
        if (maxInternalStep > 0.)
            substeps = std::max(1, int(std::ceil(requestedStep / maxInternalStep - 1.e-12)));
        stepCount = int(std::round(duration / requestedStep)) * substeps;
        check(stepCount <= 100000, "Too many internal steps, increase maxInternalStep or reduce duration");
        dt = requestedStep / substeps;
        check(k > 0 && damp >= 0 && (mu == -1 || mu >= 0) && gravity >= 0,
              "Invalid contact or gravity parameter");
        check(sweepLimit >= 1 && sweepLimit <= 512 && cfg["contactIterations"].toDouble(24) == sweepLimit &&
                  tolerance > 0. && tolerance <= .01,
              "Check contactIterations or impulseTolerance");
        check(footCompliance >= 0., "footTangentialCompliance must be non-negative");
        if (cfg["selfCollision"].toBool())
            collision = std::make_unique<SelfCollision>(m);
        hasFeet = std::any_of(m.shapes.begin(), m.shapes.end(), [](const auto &g) { return g.foot; });
        check(!controller.closed || controller.go || controller.hasBalanceAxes,
              "closedLoop needs Go2 or a floating biped with hip pitch or roll servos");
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
        const int n = stepCount;
        const int skip = std::max(1, int(std::round(.01 / requestedStep))) * substeps;
        const bool leg = controller.leg, go = controller.go, conservative = spec["profile"] == "pendulum";
        Vec tau = Vec::Zero(m.n);
        double z0 = 0, z = 0, peak = -1e5, maxPower = 0, peakTorque = 0, work = 0, energy0 = 0, drift = 0,
               rotation = 0, previous = 0, tilt = 0, maxTilt = 0, flight = 0, takeoff = 0, touchdown = 0,
               air = -1, penetration = 0, ballistic = 0, maxReaction = 0;
        V3 release = V3::Zero(), velocity = V3::Zero();
        double otherGround = 0, bodyCOMError = 0, maxLimit = 0;
        bool landed = false, started = false;
        Feedback feedback;
        double positiveWork = 0, negativeWork = 0, maxSelf = 0, selfTime = 0;
        Vec effortPeak = Vec::Zero(m.n), speedPeak = Vec::Zero(m.n), powerPeak = Vec::Zero(m.n);
        Vec workIn = Vec::Zero(m.n), workOut = Vec::Zero(m.n);
        Obj actuators;
        double maxCorrection = 0, preBalance = 0, clearancePeak = 0, slipPeak = 0, stable = 0;
        double releaseAngle = 0, flightTurns = 0, maxResidual = 0;
        int maxIterations = 0, iterationLimitSteps = 0;
        std::vector<double> slip(m.links.size()), tangential(m.links.size());
        std::vector<bool> active(m.links.size());
        V3 groundTotal = V3::Zero();
        Obj perFoot;
        std::vector<double> footImpulse(m.links.size()), footPeak(m.links.size()), footSlip(m.links.size());
        std::vector<bool> tagged(m.links.size());
        std::vector<bool> multiPoint(m.links.size());
        for (const auto &shape : m.shapes)
            if (shape.foot) {
                // A single rolling sphere never receives the sole penalty.
                multiPoint[shape.link] = tagged[shape.link] || shape.type != Sphere;
                tagged[shape.link] = true;
            }
        Arr frames;
        QByteArray csv;
        QTextStream log(&csv, QIODevice::WriteOnly);
        log.setRealNumberPrecision(14);
        if (output) {
            log << "time_s,com_dz_m,world_contact,absolute_work_J,com_x,com_y,com_z,vx,vy,vz,kinetic,"
                   "potential,"
                   "ground_N,Lx,Ly,Lz";
            for (int i = 0; i < m.n + int(m.floating); ++i)
                log << ",q" << i;
            for (int i = 0; i < m.n; ++i)
                log << ",v" << i;
            for (int i = 0; i < m.n; ++i)
                log << ",effort" << i;
            log << ",phase,foot_contacts,self_contacts,tilt_rad,slip_m,penetration_m,ground_Fx,ground_Fy,"
                   "ground_impulse_Ns,self_penetration_m,foot_clearance_m,contact_sweeps,impulse_delta_Ns,"
                   "positive_work_J,negative_work_J";
            for (int i = 1; i < int(m.links.size()); ++i)
                if (tagged[i])
                    log << ",foot_" << i << "_N";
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
                    maxCorrection = std::max(maxCorrection, correction.norm());
                    preBalance = std::max(preBalance, (angular - R * (rows * s.v)).norm());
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
            cs.clear();
            double clearance = ground ? groundContacts(m, e, cs) : 0.;
            if (footCompliance > 0.)
                for (auto &c : cs)
                    if (c.foot && multiPoint[c.body])
                        c.tangentialCompliance = footCompliance;
            const int groundCount = int(cs.size());
            clearancePeak = std::max(clearancePeak, clearance);
            if (collision)
                appendInternal(m, e, *collision, cs);
            const int selfCount = int(cs.size()) - groundCount;
            bool nonFoot = false;
            double groundDepth = 0, selfDepth = 0;
            int footCount = 0;
            std::fill(active.begin(), active.end(), false);
            for (const auto &c : cs) {
                if (c.other >= 0) {
                    selfDepth = std::max(selfDepth, -c.gap);
                    continue;
                }
                groundDepth = std::max(groundDepth, -c.gap);
                nonFoot |= hasFeet && !c.foot;
                if (c.foot && !active[c.body]) {
                    ++footCount;
                    active[c.body] = true;
                }
            }
            penetration = std::max(penetration, groundDepth);
            maxSelf = std::max(maxSelf, selfDepth);
            if (selfCount && step < n)
                selfTime += dt;
            for (auto &b : m.links)
                if (b.dof >= 0)
                    maxLimit = std::max({maxLimit, b.lo - s.q[b.dof], s.q[b.dof] - b.hi});
            if (nonFoot && step < n)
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
            feedback.observe(t, s, m.floating, hasFeet ? footCount > 0 : groundCount > 0, controller.flip, go,
                             e.obs[3]);
            controller.drive(s, t, p, tau, feedback);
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
            // Require sustained supported settling, not a single collision.
            bool settling = footCount > 0 && !nonFoot && !selfCount && tilt < .15 &&
                            e.obs.segment<3>(3).norm() < .15 &&
                            (!m.floating || s.v.segment<3>(3).norm() < .5) &&
                            s.v.tail(m.n - (m.floating ? 6 : 0)).norm() < 1.5;
            const auto signedPower = (tau.array() * s.v.array()).eval();
            auto power = signedPower.abs().eval();
            effortPeak = effortPeak.cwiseMax(tau.cwiseAbs());
            speedPeak = speedPeak.cwiseMax(s.v.cwiseAbs());
            powerPeak = powerPeak.cwiseMax(power.matrix());
            const double priorPositive = positiveWork, priorNegative = negativeWork;
            maxPower = std::max(maxPower, power.maxCoeff());
            peakTorque = std::max(peakTorque, tau.cwiseAbs().maxCoeff());
            const bool sample = output && (step % skip == 0 || step == n);
            if (sample) {
                log << t << ',' << z << ',' << int(groundCount > 0) << ',' << work;
                for (double u : e.obs)
                    log << ',' << u;
                frame(m, e, t, groundCount > 0, frames);
            }
            if (groundCount || step == n) {
                if (air >= 0 && t - air >= .01 && t - air > flight) {
                    flight = t - air;
                    takeoff = air;
                    touchdown = t;
                    landed = groundCount > 0;
                    flightTurns = (rotation - releaseAngle) / (2 * pi);
                    V3 error = e.obs.head<3>() -
                               (release + velocity * flight - .5 * gravity * flight * flight * V3::UnitZ());
                    ballistic = error.norm();
                }
                if (groundCount) {
                    started = true;
                    air = -1;
                }
            } else if (started && air < 0) {
                air = t;
                releaseAngle = rotation;
                release = e.obs.head<3>();
                velocity = e.obs.segment<3>(3);
            }
            const V3 before = angular;
            State old;
            if (sample)
                old = s;
            int sweeps = 0;
            double residual = 0;
            if (step < n) {
                work += power.sum() * dt;
                positiveWork += signedPower.max(0.).sum() * dt;
                negativeWork += signedPower.min(0.).sum() * dt;
                workIn += signedPower.max(0.).matrix() * dt;
                workOut += signedPower.min(0.).matrix() * dt;
                if (conservative && cs.empty() && controller.servos.empty())
                    rk4(equations, s, dt, e);
                else
                    advance(m, s, e, tau, cs, dt, k, damp, mu, sweepLimit, tolerance, residual, sweeps);
                maxResidual = std::max(maxResidual, residual);
                maxIterations = std::max(maxIterations, sweeps);
                if (sweeps == sweepLimit && residual >= tolerance)
                    ++iterationLimitSteps;
            }
            V3 groundForce = V3::Zero();
            std::fill(tangential.begin(), tangential.end(), 0.);
            std::vector<double> footN(m.links.size());
            for (auto &c : cs) {
                if (c.other >= 0)
                    continue;
                groundForce += c.impulse / dt;
                if (c.foot && c.impulse.z() > 0) {
                    footN[c.body] += c.impulse.z() / dt;
                    // Integrate slip at the material point; rolling alone
                    // should not count as slipping. Use post-impulse velocity.
                    tangential[c.body] = std::max(tangential[c.body], (c.J.topRows(2) * s.v).norm());
                }
                if (m.floating)
                    angular += (c.point - e.obs.head<3>()).cross(c.impulse);
            }
            double slipNow = 0;
            for (int i = 1; i < int(m.links.size()); ++i)
                if (tagged[i]) {
                    footImpulse[i] += footN[i] * dt;
                    footPeak[i] = std::max(footPeak[i], footN[i]);
                    slip[i] = active[i] ? slip[i] + dt * tangential[i] : 0;
                    footSlip[i] = std::max(footSlip[i], slip[i]);
                    slipNow = std::max(slipNow, slip[i]);
                }
            slipPeak = std::max(slipPeak, slipNow);
            groundTotal += groundForce * dt;
            const double reaction = groundForce.z();
            if (!settling || (step < n && reaction <= 1.e-6))
                stable = 0;
            else if (step < n)
                stable += dt;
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
                log << ',' << feedback.phase << ',' << footCount << ',' << selfCount << ',' << tilt << ','
                    << slipNow << ',' << groundDepth << ',' << groundForce.x() << ',' << groundForce.y()
                    << ',' << groundTotal.z() << ',' << selfDepth << ',' << clearance << ',' << sweeps << ','
                    << residual << ',' << priorPositive << ',' << priorNegative;
                for (int i = 1; i < int(m.links.size()); ++i)
                    if (tagged[i])
                        log << ',' << footN[i];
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
        for (int i = 1; i < int(m.links.size()); ++i)
            if (tagged[i])
                perFoot[m.links[i].name] = Obj{{"id", i},
                                               {"normalImpulse", footImpulse[i]},
                                               {"peakNormalForce", footPeak[i]},
                                               {"maxSlip", footSlip[i]}};
        for (auto &b : m.links) {
            int j = b.dof;
            if (j >= 0)
                actuators[b.joint] = Obj{{"peakEffort", effortPeak[j]},
                                         {"maxSpeed", speedPeak[j]},
                                         {"maxPower", powerPeak[j]},
                                         {"positiveWork", workIn[j]},
                                         {"negativeWork", workOut[j]}};
        }
        bool settled = landed && stable >= .15 - 1.e-10 && otherGround == 0. && maxLimit <= 1.e-3;
        double score = peak - .00015 * work - .008 * s.v.norm() - .25 * maxTilt - (landed ? 0 : .5);
        if (go && ((!controller.flip && maxTilt > .8) || z < -.07))
            score -= 1;
        // In a flip, rewarding small peak tilt would reward staying upright.
        // Count the turn separately and penalize instability after touchdown.
        if (controller.flip)
            score += .25 * maxTilt - 2. * std::abs(1. + rotation / (2 * pi)) - tilt;
        if (!controller.servos.empty() && hasFeet)
            score += clearancePeak + .1 * flight;
        if ((go || !controller.servos.empty()) && hasFeet && !settled)
            score -= .5;
        score -= 4 * maxLimit + (otherGround > 0 ? .5 : 0.) + 5 * maxSelf;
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
                   {"stableSupportTime", stable},
                   {"stableLanding", settled},
                   {"airPitchTurns", flightTurns},
                   {"peakFootClearance", clearancePeak},
                   {"maxFootSlip", slipPeak},
                   {"feet", perFoot},
                   {"groundImpulse", groundTotal.z()},
                   {"groundImpulseXYZ", arr(groundTotal)},
                   {"maxSelfPenetration", maxSelf},
                   {"selfContactTime", selfTime},
                   {"positiveWork", positiveWork},
                   {"negativeWork", negativeWork},
                   {"actuators", actuators},
                   {"maxMomentumCorrection", maxCorrection},
                   {"preProjectionMomentumError", preBalance},
                   {"maxContactIterations", maxIterations},
                   {"contactIterationLimitSteps", iterationLimitSteps},
                   {"maxImpulseDelta", maxResidual},
                   {"phaseTransitions", feedback.transitions},
                   {"launchFeedback", controller.closed ? feedback.launch : 0.},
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
// Bounded finite differences on only three selected controls. The AD
// equations are reused, but nonsmooth contact switches are re-simulated.
void improve(Run &run, Vec &p, int budget, Arr &history) {
    V3 lo(4, .1, -1), hi(35, .20, 1), scale(1.5, .004, .06);
    Eigen::Vector3i selected(0, 1, 2);
    if (run.controller.leg) {
        lo = V3(.02, .04, 100);
        hi = V3(.14, .14, 1050);
        scale = V3(.012, .006, 90);
    } else if (run.controller.flip) {
        // Hind delay, hind thigh extension and release of the tuck.
        selected = Eigen::Vector3i(0, 6, 9);
        lo = V3(.07, 1.85, .76);
        hi = V3(.16, 2.75, 1.07);
        scale = V3(.002, .025, .02);
    } else if (!run.controller.servos.empty()) {
        lo = V3(.8, .8, .9);
        hi = V3(1.2, 1.2, 1.1);
        scale = V3(.02, .02, .005);
    }
    auto controls = [&]() { return V3(p[selected[0]], p[selected[1]], p[selected[2]]); };
    check((controls().array() >= lo.array()).all() && (controls().array() <= hi.array()).all(),
          "Control parameters outside optimization bounds");
    auto score = [&](const Vec &x) { return run.simulate(x)["score"].toDouble(); };
    double current = score(p);
    auto record = [&]() {
        history.append(Obj{{"parameters", arr(p)}, {"score", current}});
        QTextStream(stdout) << "Iteration " << history.size() - 1 << " score " << current << Qt::endl;
    };
    record();
    for (int step = 0; step < budget; step++) {
        V3 g;
        double best = current;
        Vec answer = p;
        const V3 center = controls();
        auto trial = [&](const V3 &u) {
            Vec x = p;
            for (int i = 0; i < 3; ++i)
                x[selected[i]] = std::clamp(u[i], lo[i], hi[i]);
            double f = score(x);
            if (f > best) {
                answer = x;
                best = f;
            }
            return f;
        };
        for (int j = 0; j < 3; ++j) {
            V3 dir = V3::Unit(j) * scale[j] * .15;
            g[j] = (trial(center + dir) - trial(center - dir)) / .3;
        }
        if (g.norm() > 1.e-9) {
            V3 direction = scale.cwiseProduct(g.normalized());
            for (double h : {1., .5, .25}) {
                if (trial(center + h * direction) > current + 1.e-6)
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
static ArticulatedResult evaluateArticulated(const QJsonObject &spec, bool inspectOnly) {
    using namespace robot;
    const QString profile = spec["profile"].toString("passive"), path = spec["model"].toString();
    for (QString builtin : {"pendulum", "hopper"})
        check((profile == builtin) == (path == builtin), "Incompatible model and simulation profile");
    for (QString field :
         {"dt", "duration", "iterations", "groundStiffness", "groundDamping", "friction", "gravity",
          "delayGain", "thighGain", "recoveryDamping", "contactIterations", "impulseTolerance",
          "footTangentialCompliance", "maxInternalStep"})
        if (spec.contains(field))
            value(spec[field]);
    for (QString field : {"selfCollision", "closedLoop", "floor", "floating"})
        check(!spec.contains(field) || spec[field].isBool(), "Expected boolean for " + field);
    for (QString field : {"qpos", "qvel", "parameters"})
        if (spec.contains(field))
            check(spec[field].isArray(), "Expected array for " + field);
    check(!spec.contains("servos") || spec["servos"].isObject(), "Invalid servos");
    Run run(spec);
    ArticulatedResult out;
    auto base = defaults(profile);
    if (!run.controller.servos.empty())
        base = {1., 1., 1.};
    // Early replay files serialized an empty control vector for servos.
    auto requested = spec["parameters"].toArray(base);
    if (!run.controller.servos.empty() && requested.empty())
        requested = base;
    Vec p = readVec(requested, int(base.size()));
    const int budget = spec["iterations"].toInt(0);
    check(budget >= 0 && budget <= 32 && budget == spec["iterations"].toDouble(0), "Invalid iteration count");
    check((p.size() == 0 || p[1] > 0) && (!run.controller.leg || (std::abs(p[0]) <= .15 && p[2] > 0)),
          "Invalid drive time, stroke or stiffness");
    if (!run.controller.servos.empty())
        check(p[0] > 0 && p[2] > 0, "Servo gain and time scales must be positive");
    if (run.controller.flip)
        check(p[0] >= 0 && p[3] > 0 && p[4] > 0 && p[8] > 0 && p[9] > 0, "Expected positive times");
    Arr history;
    if (budget) {
        check(run.controller.leg || run.controller.go || !run.controller.servos.empty(),
              "Optimization needs active servos");
        if (!inspectOnly)
            improve(run, p, budget, history);
    }
    auto met = inspectOnly ? Obj{} : run.simulate(p, &out);
    auto &m = run.model;
    Arr geoms, names, parents;
    Obj qpos, qvel, jointTypes, limits;
    for (auto &b : m.links) {
        parents.append(b.parent);
        names.append(b.name);
        if (b.dof >= 0) {
            qpos[b.joint] = b.dof + int(m.floating);
            qvel[b.joint] = b.dof;
            jointTypes[b.joint] = b.kind == Hinge ? "revolute" : "prismatic";
            limits[b.joint] =
                Obj{{"lower", b.lo}, {"upper", b.hi}, {"effort", b.limit}, {"velocity", b.speed}};
        }
    }
    for (auto &g : m.shapes)
        geoms.append(Arr{g.type, arr(g.size), g.link, g.size.norm()});
    out.summary = {{"engine", "CGCS.LagrangeAD"},
                   {"profile", profile},
                   {"dof", m.n},
                   {"closedLoop", run.controller.closed},
                   {"selfCollision", bool(run.collision)},
                   {"dt", run.requestedStep},
                   {"maxInternalStep", run.maxInternalStep},
                   {"internalStep", run.dt},
                   {"substeps", run.substeps},
                   {"internalStepCount", run.stepCount},
                   {"base", m.floating ? "floating_SO3" : "fixed"},
                   {"bodyNames", names},
                   {"qpos", qpos},
                   {"qvel", qvel},
                   {"jointTypes", jointTypes},
                   {"jointLimits", limits},
                   {"contactIterations", run.sweepLimit},
                   {"impulseTolerance", run.tolerance},
                   {"footTangentialCompliance", run.footCompliance},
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

ArticulatedResult DynamicAnalysisService::analyzeArticulated(const QJsonObject &spec) {
    return evaluateArticulated(spec, false);
}

QJsonObject inspectArticulatedDrives(const QJsonObject &spec) {
    return evaluateArticulated(spec, true).summary;
}

int runRobotAnalysis(const QStringList &args) {
    using namespace robot;
    try {
        check(args.size() == 4, "Usage: cgcs.exe --robot-dynamics config.json output_folder");
        QFile input(args[2]);
        check(input.open(QIODevice::ReadOnly) && input.size() < 4000000, "Cannot load simulation config");
        Obj spec = QJsonDocument::fromJson(input.readAll()).object();
        check(!spec.isEmpty(), "Invalid simulation config");
        // Shipped inputs and user models travel together. Keep compatibility
        // with older configurations relative to the working directory.
        const auto model = spec["model"].toString();
        if (!model.isEmpty() && model != "hopper" && model != "pendulum" && QDir::isRelativePath(model)) {
            const auto nearby = QFileInfo(input).absoluteDir().absoluteFilePath(model);
            spec["model"] = QFileInfo(nearby).isFile() ? nearby : QFileInfo(model).absoluteFilePath();
        }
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
        save("frames.json", QJsonDocument(result.playback).toJson(QJsonDocument::Compact));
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
            (!met["stableLanding"].toBool() || met["finalVelocityNorm"].toDouble() > .5 ||
             met["finalTilt"].toDouble() > .25 || met["nonFootContactTime"].toDouble() > 0 ||
             met["finalRise"].toDouble() < -.07 ||
             (mode == "flip" && std::abs(met["pitchTurns"].toDouble() + 1) > .08)))
            log << "Warning: check landing, orientation and contacts." << Qt::endl;
        if (met["contactIterationLimitSteps"].toInt() > 0)
            log << "Contact iteration budget reached on " << met["contactIterationLimitSteps"].toInt()
                << " steps; maximum last impulse change " << met["maxImpulseDelta"].toDouble()
                << " N s. Check convergence by increasing contactIterations." << Qt::endl;
        return 0;
    } catch (const std::exception &err) {
        QTextStream(stderr) << QString::fromUtf8(err.what()) << Qt::endl;
        return 2;
    }
}
} // namespace gt::analysis
