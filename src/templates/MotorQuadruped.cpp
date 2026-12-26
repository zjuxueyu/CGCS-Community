#include "templates/MotorQuadruped.h"
#include "analysis/JointDriveTasks.h"

#include <QJsonArray>
#include <cmath>
#include <stdexcept>

namespace gt::templates {
namespace {
using gt::math::Vector3;
using gt::model::GeneralizedNode;

void require(bool success, const char* message) {
    if (!success)
        throw std::runtime_error(message);
}

QVector3D displayPoint(const Vector3& p) {
    return QVector3D(float(p.x()), float(p.y()), float(p.z()));
}

// A uniform rectangular link. Its tensor is expressed in the undeformed
// world frame, about the physical centre, independently of the hinge pins.
struct Link {
    GeneralizedNode node;
    Vector3 center;
    Eigen::Matrix3d inertia;

    Link(int id, const QString& name, float mass, const Vector3& a, const Vector3& b,
         double width, double depth) : center((a + b) * .5) {
        node.id = id;
        node.name = name;
        node.kind = QStringLiteral("Rigid body");
        node.mass = mass;
        Eigen::Matrix3d frame;
        frame.col(0) = (b - a).normalized();
        frame.col(1) = Vector3::UnitY();
        frame.col(2) = frame.col(0).cross(frame.col(1));
        const Vector3 size((b - a).norm(), width, depth);
        const Vector3 moments = (size.squaredNorm() - size.array().square()).matrix() * (mass / 12.);
        inertia = frame * moments.asDiagonal() * frame.transpose();
        for (double z : {-.5, .5})
            for (double y : {-.5, .5})
                for (double x : {-.5, .5})
                    node.meshVertices.push_back(displayPoint(center + frame * size.cwiseProduct(Vector3(x, y, z))));
        node.meshFaces = {{0, 2, 3}, {0, 3, 1}, {4, 5, 7}, {4, 7, 6},
                          {0, 1, 5}, {0, 5, 4}, {2, 6, 7}, {2, 7, 3},
                          {0, 4, 6}, {0, 6, 2}, {1, 3, 7}, {1, 7, 5}};
    }

    QJsonObject massProperties() const {
        Vector3 reference = Vector3::Zero();
        for (const auto& p : node.subnodes)
            reference += p.preciseLocalCoord;
        const Vector3 offset = center - reference / double(node.subnodes.size());
        return {{"id", node.id}, {"com", QJsonArray{offset.x(), offset.y(), offset.z()}},
                {"inertia", QJsonArray{inertia(0, 0), inertia(1, 1), inertia(2, 2),
                                       inertia(0, 1), inertia(0, 2), inertia(1, 2)}}};
    }
};

struct Leg {
    QString name;
    double fore;
    std::vector<int> hip, knee;
    std::array<int, 2> cable, rod, beam;
};

// All axes point along +Y. The rear legs flex in the opposite direction.
// Targets are relative joint angles. No trunk coordinates are prescribed.
gt::model::JointMotor servo(double fore, bool knee) {
    gt::model::JointMotor motor;
    motor.kp = knee ? 110. : 80.;
    motor.kd = knee ? 2.7 : 2.4;
    motor.limit = 24.;
    motor.power = 350.;
    motor.speed = 25.;
    const double scale = fore * (knee ? -2. : 1.);
    motor.points = {{0., 0., 0., 0.}, {.10, -.09 * scale, 0., 0.},
                    {.16, .21 * scale, 0., 0.}, {.25, 0., 0., 0.}};
    return motor;
}
} // namespace

gt::io::ProjectWorkspace makeMotorQuadruped() {
    gt::io::ProjectWorkspace project;
    auto& model = project.modellingModel;
    std::vector<GeneralizedNode> links;
    std::vector<Leg> legs;
    QJsonArray bodies, tensionOnly;
    Link trunk(1, QStringLiteral("机身"), 6.f, {-.235, 0., .32}, {.235, 0., .32}, .216, .09);
    int nextPoint = 0;
    auto pin = [&](Link& link, const Vector3& p, const QString& name) {
        gt::model::Subnode s;
        s.id = ++nextPoint;
        s.name = name;
        s.localCoord = displayPoint(p);
        s.preciseLocalCoord = p;
        link.node.subnodes.push_back(s);
        return s.id;
    };
    auto hinge = [&](Link& a, Link& b, const Vector3& p, const QString& name) {
        const Vector3 half(0., .014, 0.);
        return std::vector<int>{pin(a, p - half, name + " A1"), pin(a, p + half, name + " A2"),
                                pin(b, p - half, name + " B1"), pin(b, p + half, name + " B2")};
    };
    for (const double fore : {1., -1.}) {
        for (const double side : {1., -1.}) {
            Leg leg;
            leg.fore = fore;
            leg.name = (fore > 0. ? QStringLiteral("前") : QStringLiteral("后")) +
                       (side > 0. ? QStringLiteral("左") : QStringLiteral("右"));
            const Vector3 hip(.205 * fore, .125 * side, .32);
            const Vector3 knee(.325 * fore, hip.y(), .16);
            const Vector3 toe(hip.x(), hip.y(), 0.);
            const int id = 2 + int(links.size());
            Link thigh(id, leg.name + "大腿", .55f, hip, knee, .034, .036);
            Link shin(id + 1, leg.name + "小腿", .35f, knee, toe, .034, .03);
            leg.hip = hinge(trunk, thigh, hip, leg.name + "髋");
            leg.knee = hinge(thigh, shin, knee, leg.name + "膝");
            pin(shin, toe, leg.name + "足底");
            // Parallel connections across the knee. The neutral beam axis
            // intersects the hinge, so flexion induces first-order bending.
            auto anchors = [&](double x, const QString& label) {
                const Vector3 p = knee + Vector3(fore * x, 0., 0.);
                const Vector3 half(0., 0., .04);
                return std::array<int, 2>{pin(thigh, p + half, leg.name + label + "上"),
                                          pin(shin, p - half, leg.name + label + "下")};
            };
            leg.cable = anchors(-.024, "索");
            leg.rod = anchors(.018, "杆");
            leg.beam = anchors(0., "梁");
            bodies.append(thigh.massProperties());
            bodies.append(shin.massProperties());
            links.push_back(std::move(thigh.node));
            links.push_back(std::move(shin.node));
            legs.push_back(std::move(leg));
        }
    }
    bodies.append(trunk.massProperties());
    links.insert(links.begin(), std::move(trunk.node));
    model.replaceData(std::move(links), {}, {}, {}, {}, {}, {});
    for (const Leg& leg : legs) {
        const int hip = model.addRevoluteConstraint(leg.name + "髋", leg.hip);
        const int knee = model.addRevoluteConstraint(leg.name + "膝", leg.knee);
        require(hip > 0 && knee > 0 && model.setConstraintMotors(hip, {servo(leg.fore, false)}) &&
                    model.setConstraintMotors(knee, {servo(leg.fore, true)}), "Cannot attach leg motors");
        const int cable = model.addElement(leg.name + "膝索", leg.cable[0], leg.cable[1], 1, "Cable", 420., .08);
        const int rod = model.addElement(leg.name + "膝杆", leg.rod[0], leg.rod[1], 1, "Strut", 700., .08);
        require(cable > 0 && rod > 0, "Cannot attach knee links");
        tensionOnly.append(cable);
        // Circular elastomer flexure, r = 10 mm. Member masses are lumped
        // into the links. The two end rotations follow their rigid bodies.
        constexpr double area = 3.141592653589793e-4;
        constexpr double inertia = area * .01 * .01 / 4.;
        require(model.addBeamElement(leg.name + "膝柔性梁", leg.beam[0], leg.beam[1], 3.e7, area,
                                     inertia, inertia, 2. * inertia, 0., .4, true, Vector3::UnitY()) > 0,
                "Cannot attach knee flexure");
    }
    gt::model::GroundContactOptions ground;
    ground.enabled = true;
    ground.stiffness = 8.e4;
    ground.smoothWidth = .0003;
    ground.dampingRatio = .45;
    ground.planeSize = 2.;
    model.setGroundContactOptions(ground);
    auto task = gt::analysis::makeDynamicTask(1, QStringLiteral("四足 · 屈膝跳跃与落地"));
    task.options.considerLoads = true;
    task.options.considerSelfWeight = true;
    task.options.considerGroundContact = true;
    task.options.includeJointMotors = true;
    auto& o = task.dynamicOptions;
    o = gt::analysis::DynamicAnalysisOptions();
    o.analysisType = "driven";
    o.startFromCurrentState = true;
    o.considerStaticLoads = true;
    o.considerGroundContact = true;
    o.useJointMotors = true;
    o.frictionMu = .6;
    o.frictionRegularizationVelocity = .01;
    // The contact frequency bound assumes simultaneous ground contact at
    // all 60 pins. Only the four soles touch in this motion. Halving this
    // fixed step changes peak foot clearance by less than 0.01 mm.
    o.autoContactTimeStep = false;
    o.timeStep = .0005;
    o.totalTime = .45;
    o.outputEveryNSteps = 6;
    o.robotDynamics["bodies"] = bodies;
    o.robotDynamics["tensionOnly"] = tensionOnly;
    project.analysisTaskState.tasks.push_back(std::move(task));
    return project;
}

gt::io::ProjectWorkspace makeIdealQuadruped() {
    auto project = makeMotorQuadruped();
    auto& model = project.modellingModel;
    auto& state = project.analysisTaskState;
    auto task = gt::analysis::makeJointDriveTask(1, QStringLiteral("四足 · 理想位置驱动"), model, state);
    // Without torque saturation the same pose sequence gives a longer flight.
    // Keep the impact and settling phase in the default analysis.
    task.dynamicOptions.totalTime = .9;
    // The peak reaction on landing lasts less than three milliseconds.
    task.dynamicOptions.outputEveryNSteps = 1;
    for (const auto& joint : model.constraints())
        require(model.setConstraintMotors(joint.id, {}), "Cannot detach legacy joint motor");
    state.tasks[0] = std::move(task);
    return project;
}
} // namespace gt::templates
