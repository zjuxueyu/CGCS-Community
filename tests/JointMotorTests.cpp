#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingResultFrame.h"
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
    auto &o = task.dynamicOptions;
    o = DynamicAnalysisOptions();
    o.analysisType = "driven";
    o.startFromCurrentState = true;
    o.timeStep = .001;
    o.totalTime = 1.6;
    o.outputEveryNSteps = 5;
    return task;
}
DynamicAnalysisResult run(const GuiModel &model, const AnalysisTask &task) {
    const auto sys = CasadiEquilibriumSystemBuilder::build(FormFindingModelBuilder::build(model, task.options));
    check(sys.residualFunction(sys.initialGuess).tail(sys.constraintNumber).norm() < 1.e-9,
          "incompatible joint geometry");
    auto result = DynamicAnalysisService::analyze(FormFindingModelBuilder::build(model, task.options), Vector(),
                                                  task.dynamicOptions);
    for (auto &w : result.warnings)
        std::cerr << w.toStdString() << "\n";
    std::cerr << "steps " << result.completedSteps << " frames " << result.steps.size() << " channels "
              << result.motorHistory.size() << "\n";
    check(result.completed && !result.steps.empty(), "integration failed");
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
void inspect(GuiModel &model, int id, AnalysisTask &task, const QString &dir) {
    ConstraintCreationDialog::Result edit;
    edit.typeKey = "revolute";
    edit.subnodeIds = axis;
    ConstraintCreationDialog dialog(model, edit);
    auto *button = dialog.findChild<QPushButton *>("jointMotorButton");
    check(button && !button->isHidden(), "joint motor button missing");
    bool visited = false;
    QTimer::singleShot(0, [&] {
        auto *page = qobject_cast<QDialog *>(QApplication::activeModalWidget());
        if (!page)
            return;
        auto *mode = page->findChild<QComboBox *>("motorMode");
        auto *points = page->findChild<QTableWidget *>("motorPoints");
        if (!mode || !points) {
            page->reject();
            return;
        }
        mode->setCurrentIndex(mode->findData("position"));
        points->item(1, 1)->setText("45");
        visited = true;
        page->grab().save(dir + "/motor.png");
        page->findChild<QDialogButtonBox *>()->button(QDialogButtonBox::Ok)->click();
    });
    button->click();
    const auto edited = dialog.result().motors;
    dialog.grab().save(dir + "/joint.png");
    check(visited && edited.size() == 1 && std::abs(edited[0].points[1][1] - std::acos(-1.) / 4.) < 1.e-10,
          "motor editor units");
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
    QString path = dir + "/Motor-cable.cgcs";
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
        arm(qEnvironmentVariable("CGCS_MOTOR_EXAMPLE", tmp.path()));
        slide(false);
        slide(true);
        multipleAxes();
        std::cerr << "Joint motor tests passed\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
