#include "analysis/JointDriveTasks.h"
#include "analysis/CableTrajectoryDerivative.h"
#include "analysis/CableJumpProject.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/ModalMassMatrixBuilder.h"
#include "dialogs/ConstraintCreationDialog.h"
#include "dialogs/DynamicAnalysisTaskDialog.h"
#include "dialogs/DynamicResponseCurveDialog.h"
#include "io/ProjectFileService.h"
#include "io/TxtModelFileService.h"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFontDatabase>
#include <QPushButton>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace gt::analysis;
using namespace gt::model;
using gt::math::Vector;
using gt::math::Vector3;
namespace {
const std::vector<int> axis{1, 2, 4, 5};
void check(bool ok, const char *msg) {
    if (!ok)
        throw std::runtime_error(msg);
}

GuiModel links(double z = 0., bool horizontal = false) {
    std::vector<GeneralizedNode> bodies(2);
    int id = 0;
    for (int i = 0; i < 2; ++i) {
        auto &body = bodies[i];
        body.kind = "Rigid body";
        body.name = i ? "Driven arm" : "Base";
        body.id = i + 1;
        body.mass = i ? 2.f : 4.f;
        const std::vector<Vector3> corners = {
            {0, 0, 0}, {0, 0, .12}, {i ? .5 : -.16, 0, .06}, {i ? .5 : -.16, 0, .12}};
        for (auto p : corners) {
            Subnode node;
            node.id = ++id;
            node.name = QString::number(id);
            if (i)
                p.z() += z;
            // For the prismatic joint A3 must lie on the B3-B4 guide.
            if (z != 0. && id == 3)
                p.x() = .5;
            if (horizontal)
                std::swap(p.x(), p.z());
            node.preciseLocalCoord = p;
            node.localCoord = QVector3D(p.x(), p.y(), p.z());
            body.subnodes.push_back(node);
            if (!i && id == 3)
                break;
        }
    }
    GuiModel model;
    model.replaceData(bodies, {}, {}, {}, {}, {}, {});
    model.addSupportConstraint("Base", 1, {true, true, true}, QVector3D(), {true, true, true});
    return model;
}
AnalysisTask drive() {
    auto task = makeDynamicTask(1, "运动副电机 · 索牵引刚臂");
    task.options.includeJointMotors = true;
    auto &o = task.dynamicOptions;
    o = DynamicAnalysisOptions();
    o.analysisType = "driven";
    o.linearSolver = "lu"; // no blanket constraint damping in these regressions
    o.startFromCurrentState = true;
    o.timeStep = .001;
    o.totalTime = 1.6;
    o.outputEveryNSteps = 5;
    return task;
}
DynamicAnalysisResult run(const GuiModel &model, const AnalysisTask &task) {
    auto options = task.options;
    options.includeJointMotors = task.dynamicOptions.useJointMotors && task.dynamicOptions.analysisType == "driven";
    const auto tables = FormFindingModelBuilder::build(model, options);
    const auto sys = CasadiEquilibriumSystemBuilder::build(tables);
    check(sys.residualFunction(sys.initialGuess).tail(sys.constraintNumber).norm() < 1.e-9,
          "incompatible joint geometry");
    auto result = DynamicAnalysisService::analyze(tables, Vector(), task.dynamicOptions);
    for (auto &w : result.warnings)
        std::cerr << w.toStdString() << "\n";
    std::cerr << "steps " << result.completedSteps << " frames " << result.steps.size() << " channels "
              << result.motorHistory.size() << "\n";
    check(result.completed && !result.steps.empty(), "integration failed");
    // Check every original equation, including dependent rows. The multiplier
    // gauge must not turn a joint into a compliant constraint.
    if (sys.constraintNumber > 0) {
        Vector x = sys.initialGuess;
        for (const auto& step : result.steps) {
            x.head(sys.dofNumber) = step.displacement;
            check(sys.residualFunction(x).tail(sys.constraintNumber).lpNorm<Eigen::Infinity>() < 2.e-6,
                  "joint compatibility lost");
        }
    }
    for (const auto &h : result.motorHistory) {
        check(h.samples.size() == result.steps.size(), "lost motor frames");
        for (auto &row : h.samples) {
            for (double v : row)
                check(std::isfinite(v), "nonfinite motor result");
            check(std::abs(row[6] - row[5] * row[4]) < 1.e-10, "shaft power");
        }
    }
    return result;
}

void idealAxisTest(const QString& directory) {
    using gt::io::ProjectFileService;
    auto model = links(.25);
    const int joint = model.addPrismaticConstraint("Ideal slider", {1, 2, 4, 5, 3, 6, 7}, {200., 0.});
    JointMotor ideal;
    ideal.axis = "translation";
    ideal.mode = "ideal";
    ideal.limit = ideal.speed = ideal.power = .0001;
    ideal.points = {{0., 0., 0., 0.}, {.25, .08, 0., 0.}, {.5, 0., 0., 0.}};
    auto config = jointMotorsToJson({ideal}).at(0).toObject();
    config["jointId"] = joint;
    auto task = makeJointDriveTask(1, "滑块 · 理想位置", model, {});
    auto& opt = task.dynamicOptions;
    opt.robotDynamics["jointDrives"] = QJsonArray{config};
    opt.totalTime = .55;
    opt.timeStep = .001;
    opt.linearSolver = "lu";
    opt.outputEveryNSteps = 1;
    task.options.considerSelfWeight = false;
    check(!model.hasActiveJointMotors() && hasActiveDrives(model, opt), "drive must be task-local");
    const auto tables = buildDynamicTables(model, task.options, opt);
    check(tables.jointMotors.size() == 1 && !model.hasActiveJointMotors(), "drive leakage to model");
    for (auto integrator : {DynamicIntegrator::Newmark, DynamicIntegrator::HHTAlpha}) {
        opt.integrator = integrator;
        opt.hhtAlpha = -.05;
        const auto r = DynamicAnalysisService::analyze(tables, Vector(), opt);
        check(r.completed && r.motorHistory.size() == 1, "ideal slider failed");
        const auto& h = r.motorHistory.front();
        check(h.mode == "ideal" && h.samples.size() == 551 && h.effortLimit == 0., "ideal history");
        double forceError = 0., maxError = 0., work = 0.;
        double previousForce = 0., previousPosition = 0.;
        for (const auto& a : h.samples) {
            const double pos = a[0] < .25 ? .32*a[0] : std::max(0., .32*(.5-a[0]));
            const double vel = a[0] < .25 ? .32 : a[0] < .5 ? -.32 : 0.;
            maxError = std::max(maxError, std::abs(a[2]-pos));
            forceError = std::max(forceError, std::abs(a[5]-200.*pos));
            check(std::abs(vel-a[4]) < 1.e-7 && std::abs(a[5]*vel-a[6]) < 1.e-6, "ideal speed or power");
            // At a velocity jump, integrate work in displacement space.
            work += .5 * (previousForce+a[5]) * (a[2]-previousPosition);
            previousForce = a[5];
            previousPosition = a[2];
        }
        std::cerr << "Ideal slider max position error " << maxError << " force error " << forceError
                  << " net work " << work << std::endl;
        check(maxError < 1.e-8 && forceError < 1.e-5 && std::abs(work) < 1.e-6, "ideal reaction error");
    }
    opt.integrator = DynamicIntegrator::Newmark;
    gt::io::ProjectWorkspace workspace, reopened;
    workspace.modellingModel = model;
    workspace.analysisTaskState.tasks.push_back(task);
    QTemporaryDir temp;
    QString input = temp.filePath("input.cgcs"), output = temp.filePath("out.cgcs"), error;
    check(ProjectFileService::saveProjectWorkspace(input, workspace, &error), "save ideal drive");
    check(runMotorProject({"cgcs", "--solve-drive", input, output}) == 0 &&
          ProjectFileService::loadProjectWorkspace(output, reopened, &error), "reopen ideal drive");
    const auto& copy = reopened.analysisTaskState.tasks.front();
    check(copy.dynamicOptions.robotDynamics == opt.robotDynamics &&
          copy.dynamicResult.motorHistory.front().mode == "ideal" &&
          copy.staticResult.steps.size() == 551 && !reopened.modellingModel.hasActiveJointMotors(),
          "ideal drive persistence");
    check(ProjectFileService::saveProjectWorkspace(directory + "/Ideal-slider.cgcs", reopened, &error),
          "save slider example");
    const auto scaled = temp.filePath("scaled.cgcs");
    gt::io::ProjectWorkspace optimized;
    check(runMotorProject({"cgcs", "--motor-optimize", input, scaled, ".25", "3",
                           QString::number(joint), "translation", ".5", "1.5", "joint:.04", "1"}) == 0 &&
          ProjectFileService::loadProjectWorkspace(scaled, optimized, &error), "optimize ideal drive");
    const auto& best = optimized.analysisTaskState.tasks.front();
    check(!best.dynamicOptions.robotDynamics.contains("motorOverrides") &&
          std::abs(best.dynamicOptions.robotDynamics["jointDrives"].toArray()[0].toObject()
                      ["points"].toArray()[1].toArray()[1].toDouble() - .04) < 1.e-10 &&
          std::abs(best.dynamicResult.motorHistory.front().samples.at(250)[2] - .04) < 1.e-10,
          "optimized target must reach the solver and survive save/reopen");
    // Blocking the sliding body makes the newly prescribed direction dependent.
    auto fixed = model;
    fixed.addSupportConstraint("Lock", 4, {true, true, true}, QVector3D(), {true, true, true});
    bool rejected = false;
    try {
        const auto locked = buildDynamicTables(fixed, task.options, opt);
        DynamicAnalysisService::analyze(locked, Vector(), opt);
    } catch (const std::exception& e) {
        rejected = QString::fromUtf8(e.what()).contains("overconstrained", Qt::CaseInsensitive);
    }
    check(rejected, "accepted a locked ideal drive");
}

void idealAndFiniteAxes() {
    for (bool spherical : {false, true}) {
        auto model = links();
        const int id = spherical ? model.addSphericalConstraint("Ball", 1, 4)
                                 : model.addCylindricalConstraint("Cylinder", axis);
        auto task = drive();
        auto& opt = task.dynamicOptions;
        opt.totalTime = .2;
        JointMotor rotation, other;
        rotation.mode = "ideal";
        rotation.axis = spherical ? "z" : "rotation";
        rotation.points = {{0.,0.,0.,0.},{.15,.3,0.,0.}};
        other.axis = spherical ? "x" : "translation";
        other.mode = "effort";
        other.points = {{0.,0.,0.,.1}};
        auto axes = jointMotorsToJson({other, rotation});
        for (int i=0; i<axes.size(); ++i) {
            auto spec = axes.at(i).toObject();
            spec["jointId"] = id;
            axes[i] = spec;
        }
        opt.robotDynamics["jointDrives"] = axes;
        const auto tables = buildDynamicTables(model, task.options, opt);
        auto r = DynamicAnalysisService::analyze(tables, Vector(), opt);
        check(r.completed && r.motorHistory.size() == 2, "ideal + finite joint");
        const auto& h = r.motorHistory;
        check(h[0].mode == "effort" && std::abs(h[0].samples.back()[5]-.1)<1.e-8 &&
              h[1].mode == "ideal" && std::abs(h[1].samples.back()[2]-.3)<1.e-8,
              "mixed channel order or target lost");
    }
}

void slide(bool horizontal) {
    auto model = links(.25, horizontal);
    int id = model.addPrismaticConstraint("Slide", {1, 2, 4, 5, 3, 6, 7}, {200., 0.});
    JointMotor m;
    m.mode = "effort";
    m.axis = "translation";
    m.limit = 10.;
    m.points = {{0, 0, 0, 12.}};
    check(model.setConstraintMotors(id, {m}), "install slider");
    check(!model.setConstraintMotors(id, {m, m}), "duplicate motor");
    auto task = drive();
    task.dynamicOptions.totalTime = .3;
    const auto sys = CasadiEquilibriumSystemBuilder::build(FormFindingModelBuilder::build(model, task.options));
    const gt::math::Matrix jac =
        sys.jacobianFunction(sys.initialGuess).bottomLeftCorner(sys.constraintNumber, sys.dofNumber);
    check(jac.fullPivLu().rank() == sys.dofNumber - 1, "prismatic guide must leave exactly one DOF");
    auto r = run(model, task);
    const auto &samples = r.motorHistory.at(0).samples;
    double error = 0;
    for (auto &p : samples) {
        error = std::max(error, std::abs(p[2] - .05 * (1. - std::cos(10. * p[0]))));
        check(std::abs(p[5] - 10.) < 1.e-10, "force saturation");
    }
    std::cerr << "slider z=" << samples.back()[2] << " max |error|=" << error << " m\n";
    check(error < 2.e-6, "slider exact comparison");
}
void speedEnvelope() {
    // Hard cutoffs formerly failed up to eight levels of step bisection.
    for (double k : {0., 200.}) {
        auto model = links(.25);
        int id = model.addPrismaticConstraint("Slide", {1, 2, 4, 5, 3, 6, 7}, {k, 0.});
        auto task = drive();
        task.dynamicOptions.totalTime = .08;
        task.dynamicOptions.outputEveryNSteps = 1;
        for (double speed : {0., .1, .101, .104995, .105, .2}) {
            JointMotor motor;
            motor.mode = "effort";
            motor.axis = "translation";
            motor.limit = 10.;
            motor.speed = speed;
            motor.points = {{0, 0, 0, 12.}};
            check(model.setConstraintMotors(id, {motor}), "speed envelope");
            const auto result = run(model, task);
            check(result.completedSteps == 80, "speed limit stopped the solver");
            bool tapered = false;
            for (const auto& row : result.motorHistory.at(0).samples) {
                if (speed <= 0.) {
                    check(std::abs(row[5] - 10.) < 1.e-8, "disabled speed limit");
                    continue;
                }
                const double expected = 10. * std::clamp((speed - row[4]) / (.1 * speed), 0., 1.);
                check(std::abs(row[5] - expected) < 1.e-7, "motor speed envelope");
                tapered |= row[5] < 9.99;
            }
            check(!speed || tapered, "limit not exercised");
        }
    }
}

void powerControl() {
    auto model = links(.25);
    const int id = model.addPrismaticConstraint("Slide", {1, 2, 4, 5, 3, 6, 7});
    auto task = drive();
    task.dynamicOptions.totalTime = .15;
    task.dynamicOptions.outputEveryNSteps = 1;
    for (const double sign : {1., -1.}) {
        JointMotor motor;
        motor.axis = "translation";
        motor.mode = "power";
        motor.limit = 10.;
        motor.power = 1.;
        motor.speed = .25;
        motor.points = {{0., 0., 0., sign * 2.}, {.15, 0., 0., sign * 3.}};
        const auto saved = jointMotorsToJson({motor});
        const auto restored = jointMotorsFromJson(saved, "prismatic");
        check(restored == JointMotors{motor}, "power command round trip");
        check(model.setConstraintMotors(id, restored), "install power motor");
        const auto result = run(model, task);
        const auto &history = result.motorHistory.at(0);
        check(history.mode == "power" && history.powerLimit == 1., "power metadata");
        check(std::abs(history.samples.front()[5] - sign * 10.) < 1.e-9, "startup effort");
        bool fullPower = false, tapered = false;
        for (const auto &row : history.samples) {
            const double speed = sign * row[4];
            check(std::abs(row[1] - sign * (2. + row[0] / .15)) < 1.e-9, "signed power command");
            check(speed >= -1.e-9 && sign * row[5] >= -1.e-9, "power drive direction");
            check(std::abs(row[5]) <= 10. + 1.e-9 && std::abs(row[6]) <= 1. + 1.e-9,
                  "effort or power exceeded");
            fullPower |= std::abs(row[6] - 1.) < 1.e-8;
            tapered |= speed > .225 && row[6] < .99;
        }
        check(fullPower && tapered, "power and speed limits not exercised");
    }
}

void feedbackTangent(bool power = false) {
    auto model = links(.25);
    const int id = model.addPrismaticConstraint("Slide", {1, 2, 4, 5, 3, 6, 7});
    JointMotor m;
    m.axis = "translation";
    m.speed = .1;
    m.limit = 10.;
    m.points = {{0., .10, 0., 0.}};
    if (power) {
        m.mode = "power";
        m.points = {{0., 1., 2., .5}, {1., 1., 2., -.5}};
    }
    check(model.setConstraintMotors(id, {m}), "feedback motor");
    const auto tables = FormFindingModelBuilder::build(model, drive().options);
    ModalMassOptions opts;
    opts.buildDynamics = opts.enableJointMotors = true;
    const auto system = ModalMassMatrixBuilder::build(tables, opts);
    const int n = system.dofNumber, z = tables.bodyRecords[1].baseIndex + 2;
    const Vector q = CasadiEquilibriumSystemBuilder::build(tables).initialGuess.head(n);
    Vector v = Vector::Zero(n);
    v[z] = -.2;
    const auto response = system.motorResponse(q, v, 0.);
    const double expected = power ? .5 / .2 : m.kp * .1 + m.kd * .2;
    check(std::abs(response(5, 0) - expected) < 1.e-9, "braking lost on overspeed");
    if (power) {
        check(std::abs(response(6, 0) + .5) < 1.e-9, "power reversal must brake");
        v[z] = 0.;
        const auto off = system.motorResponse(q, v, .5);
        check(off.allFinite() && off(1, 0) == 0. && off(5, 0) == 0., "zero power at rest");
    }
    v[z] = .095;
    const Vector a = Vector::LinSpaced(n, -.1, .2);
    const Vector dir = Vector::LinSpaced(n, .2, .8);
    constexpr double dv = 3.;
    gt::math::SparseMatrix derivative;
    system.velocityBias(q, v, a, 0., dv, &derivative);
    const auto evaluate = [&](double step) -> Vector {
        const Vector x = q + step * dir;
        return system.sparseMassMatrixFunction(x) * a +
               system.velocityBias(x, v + dv * step * dir, a, 0., dv, nullptr);
    };
    const Vector difference = (evaluate(1.e-7) - evaluate(-1.e-7)) / 2.e-7;
    check((difference - derivative * dir).norm() < 1.e-5, "implicit servo tangent");
}

void offsetGravity() {
    auto nodes = links().generalizedNodes();
    nodes.resize(1);
    GuiModel model;
    model.replaceData(nodes, {}, {}, {}, {}, {}, {});
    auto task = drive();
    task.dynamicOptions.totalTime = .02;
    task.dynamicOptions.considerStaticLoads = true;
    const QJsonObject body{{"id", 1}, {"com", QJsonArray{.05, 0., 0.}},
                           {"inertia", QJsonArray{.1, .1, .1, 0., 0., 0.}}};
    task.dynamicOptions.robotDynamics["bodies"] = QJsonArray{body};
    task.options.considerSelfWeight = true;
    for (double factor : {0., 1., 1.75}) {
        task.options.loadGroupFactors = {{model.selfWeightGroupId(), factor}};
        const auto result = run(model, task);
        for (const auto& frame : result.steps) {
            check(std::abs(frame.acceleration[2] + 9.81 * factor) < 1.e-6, "incorrect gravity");
            check(frame.acceleration.tail(3).norm() < 1.e-6, "gravity induced free-body spin");
        }
    }
}

void taskControl() {
    auto model = links();
    const int id = model.addRevoluteConstraint("Hinge", axis);
    const auto before = FormFindingModelBuilder::build(model, {});
    JointMotor m;
    m.kp = 30.;
    m.kd = 2.;
    m.points = {{0., .1, 0., 0.}};
    check(model.setConstraintMotors(id, {m}), "install task motor");
    const auto after = FormFindingModelBuilder::build(model, {});
    check(after.jointMotors.empty() && after.referencedSubnodeIds == before.referencedSubnodeIds &&
              after.bodyRecords[0].solverType == before.bodyRecords[0].solverType &&
              after.bodyRecords[1].solverType == before.bodyRecords[1].solverType,
          "disabled motor changed the baseline DOFs");
    auto task = drive();
    task.dynamicOptions.totalTime = .3;
    auto& cfg = task.dynamicOptions.robotDynamics;
    const auto tables = FormFindingModelBuilder::build(model, task.options);
    const auto expectInvalid = [&] {
        try {
            DynamicAnalysisService::analyze(tables, Vector(), task.dynamicOptions);
        } catch (const std::invalid_argument&) {
            return;
        }
        throw std::runtime_error("invalid motor configuration accepted");
    };
    const QJsonObject legacy{{"parent", 0}, {"child", 2}, {"axis", QJsonArray{0, 0, -1}},
                             {"maxTorque", 1.}, {"kp", 3.}, {"kd", 2.},
                             {"points", QJsonArray{QJsonValue(QJsonArray{0, 0, 0, 0})}}};
    cfg["motors"] = QJsonArray{legacy};
    expectInvalid();
    cfg.remove("motors");
    auto spec = jointMotorsToJson({m}).at(0).toObject();
    spec["jointId"] = id + 1;
    cfg["motorOverrides"] = QJsonArray{spec};
    expectInvalid();
    spec["jointId"] = id;
    cfg["motorOverrides"] = QJsonArray{spec, spec};
    expectInvalid();
    for (double sign : {1., -1.}) {
        spec["mode"] = "effort";
        spec["points"] = QJsonArray{QJsonValue(QJsonArray{0., 0., 0., sign})};
        spec["limit"] = 2.;
        spec["limitsEnabled"] = true;
        spec["lowerLimit"] = -.015;
        spec["upperLimit"] = .015;
        spec["limitStiffness"] = 500.;
        spec["limitDamping"] = 20.;
        cfg["motorOverrides"] = QJsonArray{spec};
        const auto result = run(model, task);
        const auto& h = result.motorHistory.at(0);
        check(h.mode == "effort" && h.effortLimit == 2., "task motor metadata");
        double peak = 0.;
        for (const auto& sample : h.samples) {
            peak = std::max(peak, sample[2] * sign);
            check(std::abs(sample[5] - sign) < 1.e-10, "stop counted as motor output");
        }
        check(peak > .015 && peak < .035, "angular stop");
        check(model.findConstraint(id)->motors.at(0) == m, "task edited installed motor");
    }
    spec["enabled"] = false;
    cfg["motorOverrides"] = QJsonArray{spec};
    check(run(model, task).motorHistory.empty(), "disabled task override");
}

void freeMotorWork() {
    GuiModel model;
    model.replaceData(links().generalizedNodes(), {}, {}, {}, {}, {}, {});
    const int id = model.addRevoluteConstraint("Internal actuator", axis);
    JointMotor m;
    m.mode = "effort";
    m.points = {{0., 0., 0., .2}};
    check(model.setConstraintMotors(id, {m}), "install free rotor");
    auto task = drive();
    task.dynamicOptions.totalTime = .2;
    task.dynamicOptions.autoResidualTolerance = false;
    task.dynamicOptions.residualTolerance = 1.e-9;
    QJsonArray bodies;
    for (int node : {1, 2})
        bodies.append(QJsonObject{{"id", node}, {"inertia", QJsonArray{.1, .1, .1, 0., 0., 0.}}});
    task.dynamicOptions.robotDynamics["bodies"] = bodies;
    const auto result = run(model, task);
    const auto& end = result.steps.back();
    const double work = .2 * result.motorHistory.at(0).samples.back()[2];
    check(work > 1.e-4 && std::abs(end.kineticEnergy - work) < 1.e-6, "internal motor work balance");
    const Vector3 momentum = 4. * end.velocity.head(3) + 2. * end.velocity.segment(6, 3);
    check(momentum.norm() < 1.e-7, "internal motor changed total momentum");
}

void cableGradient(const GuiModel& model, AnalysisTask task) {
    const auto tables = FormFindingModelBuilder::build(model, task.options);
    auto& options = task.dynamicOptions;
    options.autoResidualTolerance = false;
    options.residualTolerance = 1.e-9;
    Vector sensitivity;
    CableTrajectoryDerivative request;
    request.directions = {{options.cableDrives.at(0)}};
    request.sample = [&](double, const Vector&, const gt::math::Matrix& variation) {
        sensitivity = variation.col(0);
    };
    const auto nominal = differentiateCableTrajectory(tables, Vector(), options, request);
    check(nominal.completed && sensitivity.size() && sensitivity.norm() > 1.e-6, "drive sensitivity");
    const auto solve = [&](double factor) -> Vector {
        auto test = options;
        test.cableDrives[0].deltaLength *= factor;
        const auto result = DynamicAnalysisService::analyze(tables, Vector(), test);
        check(result.completed, "perturbed cable simulation");
        return result.steps.back().displacement;
    };
    const Vector fd = (solve(1.001) - solve(.999)) / .002;
    check((sensitivity - fd).norm() < 1.e-5, "trajectory gradient mismatch");
}

void cableStart() {
    GuiModel model;
    model.addSingleNodePrecise("Anchor", Vector3::Zero(), 1.f);
    model.addSingleNodePrecise("Free", Vector3(1., 0., 0.), 1.f);
    model.addSupportConstraint("Fixed", 1, {true, true, true}, QVector3D());
    const int cable = model.addElement("Cable", 1, 2, 1, "Cable", 200., 1.);
    auto task = drive();
    task.dynamicOptions.totalTime = .06;
    task.dynamicOptions.cableDrives.push_back({cable, 0., .04, -.02, {}});
    cableGradient(model, task);
    task.dynamicOptions.cableDrives.at(0).timeDeltaTable = {{0., -.02}, {.06, -.02}};
    const auto result = run(model, task);
    check(std::abs(result.steps.front().acceleration[3] + 200. * .02 / .98) < 1.e-7,
          "initial acceleration ignored the driven rest length");
}

void inspect(GuiModel &model, int id, AnalysisTask &task, const QString &dir) {
    ConstraintCreationDialog::Result edit;
    edit.typeKey = "revolute";
    edit.subnodeIds = axis;
    ConstraintCreationDialog dialog(model, edit);
    check(!dialog.findChild<QPushButton *>("jointMotorButton"), "model editor still exposes motor parameters");
    dialog.grab().save(dir + "/joint.png");
    edit.motors = model.findConstraint(id)->motors;
    ConstraintCreationDialog restored(model, edit);
    check(restored.result().motors == edit.motors, "edit erased motor");
    DynamicAnalysisTaskDialog config;
    config.setJointMotorModel(model);
    config.setTask(task);
    auto *box = config.findChild<QCheckBox *>("useJointMotors");
    check(box && box->isChecked() && box->isEnabled(), "drive checkbox");
    config.grab().save(dir + "/task.png");
    box->setChecked(false);
    check(!config.resultTask().dynamicOptions.useJointMotors, "drive switch ignored");
}
void project(const GuiModel &model, int id, AnalysisTask task, const QString &dir) {
    gt::io::ProjectWorkspace ws;
    ws.modellingModel = model;
    ws.hasDesignedModel = true;
    ws.designedModel = model;
    const auto tables = FormFindingModelBuilder::build(model, task.options);
    const auto system = CasadiEquilibriumSystemBuilder::build(tables);
    auto &series = task.staticResult;
    series.referenceModel = model;
    series.responseXAxisLabel = "Time (s)";
    series.responseCurveConfig.targetId = 6;
    series.responseCurveConfig.responseType = "node_displacement";
    series.responseCurveConfig.component = "umag";
    double peak = 0;
    for (auto &step : task.dynamicResult.steps) {
        auto full = buildResultFrame(tables, system.coordinateFunction, step.displacement,
                                     task.dynamicResult.dofNumber);
        for (auto &force : full.elementForces)
            force = std::max(0., force);
        for (double force : full.elementForces)
            peak = std::max(peak, std::abs(force));
        AnalysisTask::StaticStepResult record;
        record.index = int(series.steps.size()) + 1;
        record.success = true;
        record.exitFlag = 1;
        record.loadFactor = step.time;
        record.residualNorm = step.residualNorm;
        record.formFindingResult = makeRuntimeResultFrame(full);
        series.steps.push_back(std::move(record));
        series.responseXAxisValues.push_back(step.time);
    }
    std::cerr << "peak cable force=" << peak << " N\n";
    check(peak > 1., "cable force missing");
    series.stepCount = series.completedStepCount = int(series.steps.size());
    task.result = series.steps.back().formFindingResult;
    QString msg;
    check(buildPreviewModelFromResultFrame(model, task.result, &task.resultModel, &msg), "playback");
    task.hasResult = true;
    task.runtimeStatus = "completed";
    task.runtimeMessage = QString("Converged · %1 frames").arg(series.stepCount);
    ws.analysisTaskState.tasks.push_back(task);
    QString path = dir + "/Motor-passive-cable.cgcs";
    using gt::io::ProjectFileService;
    check(ProjectFileService::saveProjectWorkspace(path, ws, &msg), "save");
    gt::io::ProjectWorkspace loaded;
    check(ProjectFileService::loadProjectWorkspace(path, loaded, &msg), "open");
    auto *c = loaded.modellingModel.findConstraint(id);
    check(c && c->motors == model.findConstraint(id)->motors, "saved motors");
    const auto &copy = loaded.analysisTaskState.tasks.at(0);
    check(copy.hasResult && copy.staticResult.steps.size() == series.steps.size(), "animation");
    check(copy.dynamicResult.motorHistory.at(0).samples == task.dynamicResult.motorHistory.at(0).samples,
          "saved history");
    QTemporaryDir tmp;
    // Preserve the passive-cable result alongside a second task that reels
    // the same cable in and out. Use the application's frame builder so the
    // forces reflect the command at each saved time.
    AnalysisTask active = drive();
    active.id = 2;
    active.name = "电机与收放索联合驱动";
    active.dynamicOptions.robotDynamics = task.dynamicOptions.robotDynamics;
    int cableId = active.dynamicOptions.robotDynamics["tensionOnly"].toArray().first().toInt();
    active.dynamicOptions.cableDrives.push_back(
        {cableId, 0., 1.35, 0., {{0., 0.}, {.35, -.04}, {.95, -.04}, {1.35, 0.}}});
    ws.analysisTaskState.tasks.prepend(active);
    const QString ticket = tmp.filePath("input.cgcs"), output = tmp.filePath("joint.cgcs");
    check(ProjectFileService::saveProjectWorkspace(ticket, ws, &msg), "write coupled input");
    check(runCableJumpProject({"cgcs", "--cable-jump", ticket, output, ".95", "0"}) == 0,
          "coupled project solve");
    gt::io::ProjectWorkspace pair;
    check(ProjectFileService::loadProjectWorkspace(output, pair, &msg), "read coupled project");
    const auto &cases = pair.analysisTaskState.tasks;
    check(cases.size() == 2 && cases[0].hasResult && cases[1].hasResult, "missing comparison");
    check(cases[0].dynamicOptions.cableDrives.at(0).timeDeltaTable.size() == 4, "lost reel trajectory");
    double reeled = cases[0].dynamicResult.motorHistory.at(0).samples.at(190)[2];
    std::cerr << "at .95 s, reeled in=" << reeled << " rad\n";
    check(reeled < cases[1].dynamicResult.motorHistory.at(0).samples.at(190)[2] - .01,
          "reeling in the resisting cable did not reduce the angle");
    check(ProjectFileService::saveProjectWorkspace(dir + "/Motor-cable.cgcs", pair, &msg),
          "write comparison project");
    const auto txt = tmp.filePath("model.txt");
    GuiModel textCopy;
    check(gt::io::TxtModelFileService::saveGuiModel(txt, model, &msg), "txt save");
    check(gt::io::TxtModelFileService::loadGuiModel(txt, textCopy, &msg), "txt open");
    check(textCopy.findConstraint(id) && textCopy.findConstraint(id)->motors == c->motors,
          "txt motor parameters");
    check(textCopy.findConstraint(1)->fixedRotations == model.findConstraint(1)->fixedRotations,
          "txt base rotation");
    auto shorter = copy;
    shorter.dynamicOptions.totalTime = .20;
    const auto solved = run(loaded.modellingModel, shorter);
    check(std::abs(solved.motorHistory.at(0).samples.back()[2] -
                   task.dynamicResult.motorHistory[0].samples.at(40)[2]) < 1.e-7,
          "saved project re-solve");
    DynamicResponseCurveDialog response;
    response.setReferenceModel(&copy.staticResult.referenceModel);
    response.setResult(&copy.dynamicResult);
    check(response.findChild<QComboBox *>("responseMotor")->count() == 1, "motor curves");
    response.grab().save(dir + "/response.png");
    response.setResult(nullptr);
}

void powerProject(const QString &exampleDir) {
    using gt::io::ProjectFileService;
    gt::io::ProjectWorkspace ws, copy;
    ws.modellingModel = links();
    const int id = ws.modellingModel.addRevoluteConstraint("Power hinge", axis);
    JointMotor m;
    m.mode = "power";
    m.limit = .5;
    m.power = .06;
    m.points = {{0., 0., 0., -.03}};
    check(ws.modellingModel.setConstraintMotors(id, {m}), "install power hinge");
    ws.hasDesignedModel = true;
    ws.designedModel = ws.modellingModel;
    auto task = drive();
    task.name = "反向功率驱动 · 原始指令";
    task.dynamicOptions.totalTime = 1.;
    ws.analysisTaskState.tasks.push_back(task);
    QTemporaryDir dir;
    const QString path = dir.filePath("power.cgcs");
    const QString baseline = dir.filePath("baseline.cgcs");
    const QString optimized = dir.filePath("optimized.cgcs");
    QString message;
    check(ProjectFileService::saveProjectWorkspace(path, ws, &message), "save power model");
    check(runMotorProject({"cgcs", "--solve-drive", path, baseline, "1"}) == 0, "power CLI");
    check(ProjectFileService::loadProjectWorkspace(baseline, copy, &message), "load power model");
    const auto *joint = copy.modellingModel.findConstraint(id);
    check(joint && joint->motors == JointMotors{m}, "saved power settings");
    const auto original = copy.analysisTaskState.tasks.at(0);
    const auto &h = original.dynamicResult.motorHistory.at(0);
    check(h.mode == "power" && h.samples.size() == 201, "saved power history");
    check(h.samples.back()[1] < 0. && h.samples.back()[4] < 0. && h.samples.back()[6] > 0.,
          "reverse rotation delivers positive shaft power");

    const QJsonObject request{{"jointId", id}, {"axis", "rotation"}, {"objective", "joint"},
                              {"goal", -.4}, {"target", 1.}, {"budget", 3}, {"lower", .5}, {"upper", 1.5}};
    double scale = 1.;
    const auto report = optimizeMotorDrive(ws.modellingModel, task, request, scale);
    check(!report.isEmpty() && scale > 1. && scale <= 1.5, "bounded power optimization");
    const auto settings = task.dynamicOptions.robotDynamics;
    const auto overrides = settings["motorOverrides"].toArray();
    check(overrides.size() == 1 && overrides.first().toObject()["jointId"].toInt() == id, "power override");
    auto expected = m;
    expected.points[0][3] *= scale;
    check(jointMotorsFromJson(overrides, "revolute") == JointMotors{expected}, "scaled command only");
    check(ws.modellingModel.findConstraint(id)->motors == JointMotors{m}, "optimizer changed installed motor");
    std::atomic_bool cancelled{true};
    double untouched = -1.;
    bool stopped = false;
    try {
        optimizeMotorDrive(ws.modellingModel, task, request, untouched, &cancelled);
    } catch (const std::runtime_error &) {
        stopped = true;
    }
    check(stopped && untouched == -1. && task.dynamicOptions.robotDynamics == settings,
          "cancelled optimization changed the task");

    const auto selected = QString::number(id);
    check(runMotorProject({"cgcs", "--motor-optimize", path, optimized, "1", "3", selected,
                           "rotation", ".5", "1.5", "joint:-0.4", "1"}) == 0, "power optimization CLI");
    gt::io::ProjectWorkspace tuned;
    check(ProjectFileService::loadProjectWorkspace(optimized, tuned, &message), "load optimized motor");
    const auto &best = tuned.analysisTaskState.tasks.at(0);
    check(best.dynamicOptions.robotDynamics == settings, "GUI and CLI override mismatch");
    check(tuned.modellingModel.findConstraint(id)->motors == JointMotors{m} &&
              tuned.designedModel.findConstraint(id)->motors == JointMotors{m},
          "optimizer edited model file");
    const auto &samples = best.dynamicResult.motorHistory.at(0).samples;
    check(std::abs(samples.back()[2] + .4) < std::abs(h.samples.back()[2] + .4), "power target not improved");
    check(std::abs(samples.back()[1] + .03 * scale) < 1.e-12, "power command not saved");

    // Use the persisted override, sample between output frames, retain the original cadence.
    const auto repeated = dir.filePath("repeated.cgcs");
    check(runMotorProject({"cgcs", "--motor-optimize", optimized, repeated, ".997", "0",
                           selected, "rotation", "1", "1", "node:6:y"}) == 0, "saved override re-solve");
    gt::io::ProjectWorkspace replay;
    check(ProjectFileService::loadProjectWorkspace(repeated, replay, &message), "load repeated result");
    const auto &repeat = replay.analysisTaskState.tasks.at(0);
    check(repeat.dynamicOptions.robotDynamics == settings && repeat.staticResult.steps.size() == 201 &&
              std::abs(repeat.dynamicResult.motorHistory.at(0).samples.back()[2] - samples.back()[2]) < 1.e-8,
          "zero budget changed the saved command, response or output cadence");

    auto second = best;
    second.id = 2;
    second.name = "反向功率驱动 · 目标角度 −0.4 rad";
    copy.analysisTaskState.tasks.push_back(second);
    check(ProjectFileService::saveProjectWorkspace(exampleDir + "/Motor-power.cgcs", copy, &message),
          "write power comparison project");
}

void arm(const QString &dir) {
    auto model = links();
    int id = model.addRevoluteConstraint("Arm hinge", axis);
    JointMotor m;
    m.kp = 60;
    m.kd = 5;
    m.limit = 10;
    m.points = {{0, 0, 0, 0}, {.35, .65, 0, 0}, {1., .65, 0, 0}, {1.35, 0, 0, 0}};
    check(model.setConstraintMotors(id, {m}), "hinge motor");
    auto task = drive();
    auto free = run(model, task);
    model.addSingleNodePrecise("Anchor", Vector3(.5, -.4, .06), .2f);
    int pin = model.generalizedNodes().back().subnodes.front().id;
    model.addSupportConstraint("Anchor", pin, {true, true, true}, QVector3D());
    int cable = model.addElement("Cable", 6, pin, 1, "Cable", 65., .4, 0., 0.);
    check(cable > 0, "add cable");
    task.dynamicOptions.robotDynamics["tensionOnly"] = QJsonArray{cable};
    task.dynamicResult = run(model, task);
    double a = free.motorHistory.at(0).samples.at(190)[2];
    double b = task.dynamicResult.motorHistory.at(0).samples.at(190)[2];
    std::cerr << "at .95 s, unloaded=" << a << " with cable=" << b << " rad\n";
    check(std::abs(a - .65) < .005 && b > 0. && b < a - .1, "cable must affect motion");
    inspect(model, id, task, dir);
    project(model, id, task, dir);
    task.dynamicOptions.totalTime = .2;
    task.dynamicOptions.useJointMotors = false;
    auto passive = run(model, task);
    check(passive.motorHistory.empty() && passive.steps.back().velocity.norm() < 1.e-6, "passive mode");
    task.dynamicOptions.useJointMotors = true;
    task.dynamicOptions.cableDrives.push_back({cable, 0., .15, -.04, {}});
    auto combined = run(model, task);
    check(combined.motorHistory.at(0).samples.back()[2] < task.dynamicResult.motorHistory[0].samples.at(40)[2],
          "simultaneous cable shortening");
    cableGradient(model, task);
}

void multipleAxes() {
    for (bool ball : {false, true}) {
        auto model = links();
        int id = ball ? model.addSphericalConstraint("Ball", 1, 4)
                      : model.addCylindricalConstraint("Cylinder", axis);
        auto task = drive();
        task.dynamicOptions.totalTime = .15;
        task.dynamicOptions.integrator = DynamicIntegrator::HHTAlpha;
        task.dynamicOptions.hhtAlpha = -.05;
        JointMotor speed, linear;
        speed.mode = "velocity";
        speed.kd = 4.;
        speed.points = {{0, 0, 0, 0}, {.04, 0, 1., 0}};
        speed.power = 1.;
        linear.axis = "translation";
        linear.mode = "effort";
        linear.points = {{0, 0, 0, 0}, {.05, 0, 0, 3}};
        JointMotors motors{speed, linear};
        if (ball) {
            motors.assign(3, speed);
            for (int i = 0; i < 3; ++i) {
                motors[i].axis = QString("xyz").mid(i, 1);
                if (i != 2)
                    motors[i].points.back()[2] = 0.;
            }
        }
        check(model.setConstraintMotors(id, motors), "install multiple motors");
        auto r = run(model, task);
        check(r.motorHistory.size() == motors.size(), "missing motor history");
        auto &rotary = r.motorHistory.at(ball ? 2 : 0).samples;
        check(rotary.back()[4] > .1, "velocity servo");
        for (const auto &row : rotary)
            check(std::abs(row[6]) < 1. + 1.e-9, "power limit");
        if (!ball)
            check(r.motorHistory[1].samples.back()[2] > .005, "simultaneous axial motor");
    }
}
} // namespace
int main(int argc, char **argv) {
    QApplication app(argc, argv);
    if (!qEnvironmentVariableIsEmpty("CGCS_MOTOR_EXAMPLE")) {
        const int font = QFontDatabase::addApplicationFont("C:/Windows/Fonts/msyh.ttc");
        const auto names = QFontDatabase::applicationFontFamilies(font);
        if (!names.isEmpty())
            app.setFont(QFont(names.front(), 10));
    }
    QTemporaryDir tmp;
    try {
        idealAxisTest(qEnvironmentVariable("CGCS_MOTOR_EXAMPLE", tmp.path()));
        idealAndFiniteAxes();
        arm(qEnvironmentVariable("CGCS_MOTOR_EXAMPLE", tmp.path()));
        powerProject(qEnvironmentVariable("CGCS_MOTOR_EXAMPLE", tmp.path()));
        slide(false);
        slide(true);
        multipleAxes();
        speedEnvelope();
        powerControl();
        feedbackTangent();
        feedbackTangent(true);
        offsetGravity();
        taskControl();
        freeMotorWork();
        cableStart();
        std::cerr << "Joint motor tests passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
