// Run with tests/run_solid_modeling_integration_tests.py --source tests/IdealVelocityTests.cpp
#include "analysis/DynamicAnalysisService.h"
#include "analysis/IdealJointDrive.h"
#include "analysis/JointDriveTasks.h"
#include "model/GuiModel.h"
#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::model;

void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

void near(double actual, double expected, double tolerance = 1.e-12) {
    if (std::abs(actual - expected) <= tolerance)
        return;
    std::cerr << "Expected " << expected << ", got " << actual << '\n';
    throw std::runtime_error("Ideal speed regression");
}

void schedule() {
    JointMotor m;
    m.mode = "ideal";
    m.limit = 0.;
    m.idealVelocity = true;
    // The unused position column must never affect the pose or angular substeps.
    m.points = {{1., 25., 2., 0.}, {3., -47., -2., 0.}, {4., 38., 1., 0.}};
    const auto json = jointMotorsToJson({m});
    check(json.first().toObject()["idealVelocity"].toBool(), "missing ideal speed flag");
    check(jointMotorsFromJson(json, "Revolute") == JointMotors{m}, "speed schedule round trip");
    auto state = [&](double t, double q, double v, double a) {
        const auto actual = idealJointStateAt(m, t);
        near(actual.position, q);
        near(actual.velocity, v);
        near(actual.acceleration, a);
    };
    state(0., 0., 2., 0.);
    state(.5, 1., 2., 0.);
    state(1., 2., 2., -2.);
    state(1.5, 2.75, 1., -2.);
    state(2., 3., 0., -2.);
    state(3., 2., -2., 3.);
    state(4., 1.5, 1., 0.);
    state(4.5, 2., 1., 0.);
    near(idealJointTravel(m, 0., 3.), 4.);
    near(idealJointTravel(m, 1.5, 2.5), .5);
    near(idealJointTravel(m, 3., 4.), 5. / 6.);
    m.points = {{0., 0., -12., 0.}};
    state(.5, -6., -12., 0.);
    near(idealJointTravel(m, .5, 1.), 6.);
    m.limitsEnabled = true;
    m.lowerLimit = -1.;
    m.upperLimit = 1.;
    check(!validateJointMotors("Revolute", {m}), "prescribed speed accepted mechanical stops");
    m.limitsEnabled = false;
    m.mode = "velocity";
    m.limit = 1.;
    check(!validateJointMotors("Revolute", {m}), "misplaced ideal speed flag");
    m.mode = "ideal";
    m.idealVelocity = false;
    // The speed column is ignored for a position schedule. Interior
    // knots have the slope of the next segment, even across a reversal.
    m.points = {{0., 0., 7., 0.}, {1., 1., 8., 0.}, {2., 0., 9., 0.}};
    const auto old = jointMotorsToJson({m});
    check(!old.first().toObject().contains("idealVelocity"), "legacy schema changed");
    check(jointMotorsFromJson(old, "Revolute") == JointMotors{m}, "legacy position round trip");
    state(-.1, 0., 0., 0.);
    state(0., 0., 1., 0.);
    state(.25, .25, 1., 0.);
    state(1., 1., -1., 0.);
    state(1.75, .25, -1., 0.);
    state(2., 0., 0., 0.);
    state(2.5, 0., 0., 0.);
    near(idealJointTravel(m, 0., 2.), 2.);
    near(idealJointTravel(m, .25, 1.75), 1.5);
    m.points = {{0., 0., 5., 0.}, {.5, -1.5, 3., 0.}, {.75, -1.5, -1., 0.}};
    state(.2, -.6, -3., 0.);
    state(.5, -1.5, 0., 0.);
    near(idealJointTravel(m, .25, 1.), .75);
    m.points = {{0., 0., -3., 0.}};
    state(0., 0., 0., 0.);
    state(.5, 0., 0., 0.);
    near(idealJointTravel(m, 0., 1.), 0.);
}

void slider(bool speedControl) {
    // A 2 kg slider moves against a 200 N/m spring. Check the constrained
    // position, speed and inertial reaction as the speed reverses sign.
    GuiModel model;
    std::vector<GeneralizedNode> bodies(2);
    int id = 0;
    for (int i = 0; i < 2; ++i) {
        auto &body = bodies[i];
        body.id = i + 1;
        body.kind = "Rigid body";
        body.name = i ? "Slider" : "Frame";
        body.mass = 2.f;
        for (int j = 0; j < (i ? 4 : 3); ++j) {
            auto &p = body.subnodes.emplace_back();
            p.id = ++id;
            p.name = QString::number(p.id);
            p.preciseLocalCoord = gt::math::Vector3(j / 2, 0., i * .25 + j % 2);
            p.localCoord = QVector3D(float(p.preciseLocalCoord.x()), 0.f, float(p.preciseLocalCoord.z()));
        }
    }
    model.replaceData(bodies, {}, {}, {}, {}, {}, {});
    model.addSupportConstraint("Base", 1, {true, true, true}, {}, {true, true, true});
    const int joint = model.addPrismaticConstraint("Slide", {1, 2, 4, 5, 3, 6, 7}, {200., 0.});
    JointMotor m;
    m.mode = "ideal";
    m.axis = "translation";
    m.idealVelocity = speedControl;
    m.limit = 0.;
    if (speedControl)
        m.points = {{0., 0., 0., 0.}, {.02, 0., .1, 0.}, {.04, 0., -.1, 0.}};
    else
        m.points = {{0., 0., 0., 0.}, {.02, .001, .1, 0.}, {.04, .002, 0., 0.}};
    check(model.setConstraintMotors(joint, {m}), "install slider drive");
    auto task = makeJointDriveTask(1, "Prescribed motion", model, {});
    task.options.considerSelfWeight = false;
    auto &o = task.dynamicOptions;
    const auto drives = o.robotDynamics["jointDrives"].toArray();
    auto expected = m;
    if (!speedControl)
        for (auto& point : expected.points) point[2] = 0.;
    check(jointMotorsFromJson(drives, "Prismatic") == JointMotors{expected}, "new task kept an unrelated input");
    o.totalTime = .06;
    o.timeStep = .002;
    o.outputEveryNSteps = 1;
    o.linearSolver = "lu";
    const auto tables = buildDynamicTables(model, task.options, o);
    const auto r = DynamicAnalysisService::analyze(tables, {}, o);
    check(r.completed && r.motorHistory.size() == 1, "prescribed speed integration failed");
    const auto &history = r.motorHistory.front();
    check(history.samples.size() == 31 && history.effortLimit == 0., "speed history");
    near(history.samples.at(10)[4], speedControl ? .1 : .05, 1.e-7);
    if (!speedControl) {
        near(history.samples.at(5)[2], .0005, 1.e-8);
        near(history.samples.at(5)[4], .05, 1.e-7);
        near(history.samples.at(5)[5], .1, 1.e-5);
        near(history.samples.at(20)[4], 0., 1.e-7);
        near(history.samples.back()[2], .002, 1.e-8);
    }
    for (const auto &p : history.samples) {
        const auto target = idealJointStateAt(m, p[0]);
        near(p[1], target.position);
        near(p[2], target.position, 1.e-8);
        near(p[3], target.velocity);
        near(p[4], target.velocity, 1.e-7);
        near(p[5], 2. * target.acceleration + 200. * target.position, 1.e-5);
    }
}
} // namespace

int main(int argc, char **argv) {
    QCoreApplication app(argc, argv);
    try {
        schedule();
        slider(true);
        slider(false);
        std::cout << "Ideal velocity tests passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
