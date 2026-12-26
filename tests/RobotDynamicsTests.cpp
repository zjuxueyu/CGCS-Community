#include "analysis/CableTrajectoryDerivative.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/ModalMassMatrixBuilder.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "templates/MotorQuadruped.h"
#include "io/ProjectFileService.h"
#include "dialogs/RobotWorkbench.h"
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QPlainTextEdit>
#include <QSpinBox>
#include <QTemporaryDir>
#include <algorithm>
#include <cmath>
#include <QJsonArray>
#include <QJsonDocument>
#include <iostream>
#include <stdexcept>
#include <iomanip>

using namespace gt::analysis;
using namespace gt::math;

static void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

static SolverTables body() {
    SolverTables tables;
    BodyRecord b;
    b.nodeId = 1;
    b.solverType = 3;
    b.baseIndex = 0;
    b.mass = 6.921;
    tables.nodeTable = Matrix::Zero(6, 4);
    for (int j = 0; j < 6; ++j) {
        Vector3 p = Vector3::Zero();
        p[j / 2] = (j % 2 ? 1 : -1) * 0.1;
        tables.nodeTable.row(j).head(3) = p.transpose();
        b.activeSubnodeIds.push_back(j + 1);
        b.ownedSubnodeIds.push_back(j + 1);
        b.solverNodeIds.push_back(j + 1);
        b.initialOwnedCoords.push_back(p);
        b.initialActiveCoords.push_back(p);
        tables.subnodeIdToSolverId[j + 1] = j + 1;
        tables.solverNodeToSubnodeId.push_back(j + 1);
        tables.referencedSubnodeIds.push_back(j + 1);
    }
    tables.bodyRecords.push_back(b);
    return tables;
}

static void checkRotor() {
    const auto t = body();
    DynamicAnalysisOptions opt;
    opt.totalTime = 0.12;
    opt.timeStep = 0.0005;
    opt.startFromCurrentState = true;
    opt.analysisType = "impact";
    opt.outputEveryNSteps = 1;
    opt.robotDynamics = QJsonDocument::fromJson(R"({"bodies":[{"id":1,
        "inertia":[0.107027,0.0980771,0.0244531,0,0,0]}]})")
                            .object();
    opt.initialCondition.rawVelocity = Vector::Zero(6);
    opt.initialCondition.rawVelocity[3] = opt.initialCondition.rawVelocity[4] = 4;
    auto result = DynamicAnalysisService::analyze(t, Vector(), opt);
    check(result.completed && result.steps.size() == 241, "free rotation did not complete");
    const auto &start = result.steps.front();
    // R=RxRyRz. At the identity alpha_z = qddot_z + wx*wy.
    double az = start.acceleration[5] + 16;
    double energyError = 0;
    for (const auto &f : result.steps)
        energyError = std::max(energyError, std::abs(f.kineticEnergy / start.kineticEnergy - 1));
    std::cout << "alpha_z=" << az << " max relative kinetic drift=" << energyError << std::endl;
    check(std::abs(az - 5.85604279212) < 1e-7, "Euler equation");
    check(energyError < 3e-5, "energy drift");
    opt.initialCondition.rawVelocity.setZero();
    opt.robotDynamics.insert("motors", QJsonDocument::fromJson(R"([{
        "parent":0,"child":1,"axis":[0,0,1],"maxTorque":1,
        "kp":5,"kd":0.2,"points":[[0,0.5,0,0]]}])")
                                           .array());
    result = DynamicAnalysisService::analyze(t, Vector(), opt);
    check(result.completed && std::abs(result.steps[0].acceleration[5] * 0.0244531 - 1) < 1e-8,
          "motor torque saturation");
    check(result.steps.back().displacement[5] > 0.1, "motor failed to advance");
    auto mo = ModalMassOptions();
    mo.buildDynamics = true;
    mo.robotDynamics = opt.robotDynamics;
    auto system = ModalMassMatrixBuilder::build(t, mo);
    Vector q = Vector::LinSpaced(6, 0.2, 0.4), v = q * 3, a = q * 4, dir = q.reverse();
    SparseMatrix tangent;
    system.velocityBias(q, v, a, 0, 3, &tangent);
    auto eval = [&](double h) -> Vector {
        const Vector x = q + dir * h;
        return system.sparseMassMatrixFunction(x) * a +
               system.velocityBias(x, v + dir * h * 3, a, 0, 3, nullptr);
    };
    double err = ((eval(1e-6) - eval(-1e-6)) / (2e-6) - tangent * dir).norm();
    std::cout << "motor angle=" << result.steps.back().displacement[5] << " tangent error=" << err
              << std::endl;
    check(err < 1e-6, "inconsistent inertia tangent");
}

static void checkMotorQuadruped() {
    QTemporaryDir dir;
    check(dir.isValid(), "temporary quadruped directory");
    const QString path = dir.filePath("quadruped.cgcs");
    gt::io::ProjectWorkspace project;
    QString error;
    if (!gt::io::ProjectFileService::saveProjectWorkspace(path, gt::templates::makeMotorQuadruped(), &error) ||
        !gt::io::ProjectFileService::loadProjectWorkspace(path, project, &error))
        throw std::runtime_error(error.toStdString());

    const auto &model = project.modellingModel;
    check(model.generalizedNodes().size() == 9 && model.constraints().size() == 8 &&
              model.elements().size() == 8 && model.beamElements().size() == 4,
          "quadruped topology lost on reload");
    for (const auto &joint : model.constraints())
        check(joint.type.compare("Revolute", Qt::CaseInsensitive) == 0 && joint.motors.size() == 1,
              "expected eight powered hinges and no fixed base");
    check(project.analysisTaskState.tasks.size() == 1, "quadruped task count");
    const auto &task = project.analysisTaskState.tasks.front();
    const auto &opt = task.dynamicOptions;
    check(task.typeKey == "dynamic" && opt.analysisType == "driven" && opt.useJointMotors &&
              opt.startFromCurrentState && opt.considerGroundContact && opt.considerStaticLoads &&
              task.options.considerSelfWeight && opt.frictionMu > 0.,
          "missing driven contact task");
    const auto cables = opt.robotDynamics.value("tensionOnly").toArray();
    check(cables.size() == 4 && opt.robotDynamics.value("bodies").toArray().size() == 9,
          "quadruped constitutive or inertia data lost");
    int cableCount = 0, rodCount = 0;
    for (const auto &element : model.elements()) {
        if (gt::model::isCableRole(element.role) && cables.contains(element.id))
            ++cableCount;
        if (gt::model::isStrutRole(element.role) && !cables.contains(element.id))
            ++rodCount;
    }
    check(cableCount == 4 && rodCount == 4, "expected four unilateral cables and four bilateral rods");
    auto form = task.options;
    form.includeJointMotors = opt.useJointMotors;
    form.considerLoads = opt.considerStaticLoads;
    form.considerGroundContact = opt.considerGroundContact;
    const auto tables = FormFindingModelBuilder::build(model, form);
    check(tables.bodyRecords.size() == 9 && tables.jointMotors.size() == 8 &&
              tables.beamElementRecords.size() == 4 && tables.selfWeightAcceleration > 9.8,
          "quadruped solver tables");
    // Locate the four original sole nodes geometrically. Their minimum
    // height is positive only if all four feet have cleared the plane.
    const double plane = model.groundContactOptions().groundZ;
    std::vector<int> soles;
    for (const auto &link : model.generalizedNodes())
        for (const auto &p : link.subnodes)
            if (std::abs(p.preciseLocalCoord.z() - plane) < 1.e-10)
                soles.push_back(tables.subnodeIdToSolverId.at(p.id) - 1);
    check(soles.size() == 4, "quadruped sole geometry");
    const auto sys = CasadiEquilibriumSystemBuilder::build(tables);
    check(sys.dofNumber == 54 && sys.residualFunction(sys.initialGuess).tail(sys.constraintNumber).norm() < 1.e-9,
          "incompatible quadruped assembly");
    const auto result = DynamicAnalysisService::analyze(tables, Vector(), opt);
    check(result.completed && result.completedSteps == result.totalSteps && result.steps.size() > 20 &&
              result.motorHistory.size() == 8 && std::abs(result.steps.back().time - opt.totalTime) < 1.e-9,
          "native quadruped time history incomplete");
    for (const auto &motor : result.motorHistory) {
        double peak = 0.;
        check(motor.samples.size() == result.steps.size(), "incomplete quadruped motor history");
        for (const auto &sample : motor.samples)
            peak = std::max(peak, std::abs(sample[5]));
        check(peak > .1 && peak <= motor.effortLimit + 1.e-8, "missing or excessive quadruped motor torque");
    }

    Vector x = sys.initialGuess;
    double clearance = 0., penetration = 0., finalGap = 0., peakMoment = 0.;
    for (const auto &step : result.steps) {
        x.head(sys.dofNumber) = step.displacement;
        check(sys.residualFunction(x).tail(sys.constraintNumber).norm() < 1.e-6, "quadruped hinge drift");
        const Matrix coords = sys.coordinateFunction(step.displacement);
        double lowest = coords(soles.front(), 2) - plane;
        finalGap = 0.;
        for (int row : soles) {
            const double gap = coords(row, 2) - plane;
            lowest = std::min(lowest, gap);
            finalGap = std::max(finalGap, std::abs(gap));
        }
        clearance = std::max(clearance, lowest);
        penetration = std::max(penetration, -lowest);
        const auto frame = buildResultFrame(tables, sys.coordinateFunction, step.displacement, sys.dofNumber);
        check(frame.beamEndMoments.size() == 4, "missing quadruped flexure results");
        for (const auto &beam : frame.beamEndMoments)
            peakMoment = std::max(peakMoment, std::hypot(beam.startMy, beam.startMz));
    }
    std::cout << "Quadruped clearance " << clearance << " penetration " << penetration
              << " peak knee beam moment " << peakMoment << " final kinetic energy "
              << result.steps.back().kineticEnergy << std::endl;
    check(clearance > .04 && clearance < .075 && penetration < .004, "quadruped takeoff or ground contact");
    check(peakMoment > .3, "unloaded knee flexures");
    check(finalGap < .001 && result.steps.back().kineticEnergy < .001, "quadruped failed to settle");
}

// Optional .cgcs dynamic regression run. Pass --gradient for drive sensitivities.
static void solveFile(const QString &file, const QString &dest) {
    gt::io::ProjectWorkspace ws;
    QString msg;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(file, ws, &msg))
        throw std::runtime_error(msg.toStdString());
    check(!ws.analysisTaskState.tasks.isEmpty(), "no task");
    auto &task = ws.analysisTaskState.tasks[0];
    auto opt = task.dynamicOptions;
    opt.storeDeformedNodeTables = true;
    auto form = task.options;
    form.considerLoads = opt.considerStaticLoads;
    form.considerGroundContact = opt.considerGroundContact;
    auto tables = FormFindingModelBuilder::build(ws.modellingModel, form);
    if (dest == "--gradient") {
        check(opt.cableDrives.size() == 24, "expected 24 drive schedules");
        opt.totalTime = .355;
        opt.outputEveryNSteps = 1;
        // Independent drive scale for each cable. Compare the simultaneous
        // derivative in the direction of uniformly stronger actuation.
        CableTrajectoryDerivative derivative;
        for (const auto &drive : opt.cableDrives)
            derivative.directions.push_back({drive});
        Vector gradient;
        derivative.sample = [&](double, const Vector &, const Matrix &dq) {
            gradient = Vector::Zero(dq.cols());
            for (const auto &b : tables.bodyRecords)
                gradient += dq.row(b.baseIndex + 2).transpose() / 6.;
        };
        const auto base = differentiateCableTrajectory(tables, Vector(), opt, derivative);
        check(base.completed, "gradient rollout incomplete");
        auto objective = [&](const DynamicAnalysisResult &r) {
            check(r.completed, "perturbed rollout incomplete");
            double total = 0.;
            for (const auto &b : tables.bodyRecords)
                total += r.steps.back().displacement[b.baseIndex + 2] / 6.;
            return total;
        };
        auto eval = [&](Vector step) {
            auto trial = opt;
            for (size_t i = 0; i < trial.cableDrives.size(); ++i)
                for (auto &knot : trial.cableDrives[i].timeDeltaTable)
                    knot[1] *= 1. + step[i];
            return objective(DynamicAnalysisService::analyze(tables, Vector(), trial));
        };
        const Vector delta = Vector::Constant(24, 1.e-4);
        double fd = (eval(delta) - eval(-delta)) / 2.e-4;
        std::cout << std::setprecision(12) << "dZ/dScale AD " << gradient.sum() << " FD " << fd
                  << " gradient norm " << gradient.norm() << std::endl;
        check(std::abs(fd - gradient.sum()) < 5.e-4 * std::abs(fd) + 1.e-7,
              "trajectory sensitivity mismatch");
        double reference = objective(base);
        double updated = eval(.06 * gradient / gradient.lpNorm<Eigen::Infinity>());
        std::cout << "Z at t=0.355 s " << reference << " -> " << updated << std::endl;
        check(updated > reference, "drive update did not improve target height");
        return;
    }
    auto result = DynamicAnalysisService::analyze(tables, Vector(), opt);
    std::cout << "steps " << result.completedSteps << " / " << result.totalSteps << " dt "
              << result.timeStepUsed << std::endl;
    for (const auto &warn : result.warnings)
        std::cerr << warn.toStdString() << "\n";
    check(result.completed, "did not complete");
    for (const auto &frame : result.steps) {
        check(frame.nodeTable.rows() >= 48 && frame.nodeTable.cols() >= 4, "need six-rod node tables");
        std::cout << "frame " << frame.time << " " << frame.nodeTable.col(3).head(48).minCoeff() << " "
                  << frame.nodeTable.col(3).head(48).mean() << " " << frame.kineticEnergy << "\n";
    }
}

int main(int argc, char **argv) {
    try {
        if (argc == 1) {
            qputenv("QT_QPA_PLATFORM", "offscreen");
            QApplication app(argc, argv);
            checkRotor();
            checkMotorQuadruped();
            QWidget parent;
            gt::ui::showRobotWorkbench(&parent);
            auto *dialog = parent.findChild<QDialog *>();
            check(dialog, "missing workbench");
            auto *mode = dialog->findChild<QComboBox *>("robotMode");
            auto *iterations = dialog->findChild<QSpinBox *>("robotIterations");
            check(mode && mode->count() >= 8 && iterations, "missing robot controls");
            check(mode->currentData() == "biped", "biped template unavailable");
            mode->setCurrentIndex(mode->findData("cables"));
            check(mode->currentData() == "cables" && iterations->maximum() == 12, "cable options");
            for (int i = 0; i < mode->count(); ++i) {
                mode->setCurrentIndex(i);
                auto *editor = dialog->findChild<QPlainTextEdit *>("robotAdvanced");
                check(editor && QJsonDocument::fromJson(editor->toPlainText().toUtf8()).isObject(),
                      "invalid control parameters");
            }
            std::cout << "Robot workbench: " << mode->count() << " modes" << std::endl;
            dialog->close();
        } else {
            QCoreApplication app(argc, argv);
            solveFile(app.arguments().at(1), app.arguments().value(2));
        }
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    return 0;
}
