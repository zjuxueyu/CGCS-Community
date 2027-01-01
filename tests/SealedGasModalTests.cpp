// tests/run_solid_modeling_integration_tests.py --source tests/SealedGasModalTests.cpp
#include "analysis/FormFindingService.h"
#include "analysis/ModalAnalysisService.h"
#include "MainWindow.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QElapsedTimer>
#include <QMessageBox>
#include <QSettings>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QThread>
#include <QTimer>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using gt::math::Matrix;
using gt::math::Vector;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

// Remove just the six rigid motions. On this constraint space, even after
// inflation, the tetrahedron volume is exactly x_B * y_C * z_D / 6.
FormFindingResult equilibrium(gt::model::GuiModel& model, FormFindingOptions& options) {
    const int group = model.addLoadGroup("Air");
    model.addSingleNode("A", {});
    model.addSingleNode("B", {1,0,0});
    model.addSingleNode("C", {0,1.25f,0});
    model.addSingleNode("D", {0,0,.75f});
    model.addSupportConstraint("Fix A", 1, {true,true,true}, {});
    model.addSupportConstraint("Guide B", 2, {false,true,true}, {1,0,0});
    model.addSupportConstraint("Plane C", 3, {false,false,true}, {0,1.25f,0});
    std::vector<int> faces;
    for (const auto& face : std::vector<std::vector<int>>{{1,3,2}, {1,2,4}, {1,4,3}, {2,3,4}}) {
        faces.push_back(model.addMembraneElement("Face", face, 1, 50000., 0., .3, {}, 0., 5.e7, .001, 1200.));
        check(faces.back() > 0, "Cannot create chamber membrane");
    }
    check(model.addInflationLoad("Air", faces, group, gt::model::InflationPressureMode::SealedGas,
                                 2500., 101325., 1.25 * .75 / 6., 293.15, 1.e-6,
                                 gt::model::InflationClosureMode::ClosedSurface, false) > 0,
          "Cannot create chamber");
    options.considerLoads = true;
    options.activeLoadGroupIds = {group};
    options.loadGroupFactors = {{group, .8}};
    options.solverAlgorithm = "damped_newton";
    options.autoResidualTolerance = false;
    options.residualTolerance = 1.e-8;
    auto result = FormFindingService::run(model, options);
    check(result.exitFlag > 0 && result.tables.inflationLoadRecords.size() == 1, "Missing pressure equilibrium");
    return result;
}

// Exercise both real task runners. A service-only check would not detect a
// dropped load group between the equilibrium solve and eigenvalue assembly.
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
struct Tasks {
    using type = AnalysisTaskState MainWindow::*;
    friend type member(Tasks);
};
struct Foreground {
    using type = bool (MainWindow::*)(AnalysisTask&);
    friend type member(Foreground);
};
struct Background {
    using type = bool (MainWindow::*)(AnalysisTask&);
    friend type member(Background);
};
template struct Access<Tasks, &MainWindow::analysisTaskState_>;
template struct Access<Foreground, &MainWindow::executeModalAnalysisTask>;
template struct Access<Background, &MainWindow::startBackgroundModalAnalysisTask>;

void checkTasks(const QString& path, const Vector& reference) {
    MainWindow window;
    QString error;
    check(window.loadProjectFromPath(path, &error), "Load modal fixture");
    auto& state = window.*member(Tasks{});
    for (bool background : {false, true}) {
        auto& task = state.tasks[findTaskIndex(state, 1)];
        const auto run = background ? member(Background{}) : member(Foreground{});
        check((window.*run)(task), "Start modal task");
        QElapsedTimer timer;
        timer.start();
        while (task.runtimeStatus == "running" && timer.elapsed() < 30000) {
            QApplication::processEvents();
            QThread::msleep(5);
        }
        check(task.hasResult && task.modalResult.converged, "Modal task did not complete");
        check(task.modalResult.projectedStiffnessColumns.cols() == 1
              && task.modalResult.frequencyHz.isApprox(reference, 1.e-6), "Modal task lost pressure or scale");
    }
}

void verifyModes(const ModalAnalysisResult& modes, const Matrix& expected) {
    check(modes.converged && modes.modeCount == 3 && modes.projectedDofNumber == 6
          && modes.frequencyHz.allFinite() && modes.frequencyHz.minCoeff() > 0., "Invalid modes");
    for (int j = 0; j < modes.modeCount; ++j) {
        const Vector phi = modes.modeVectorsReduced.col(j);
        const Vector force = expected * phi;
        check(modes.applyProjectedStiffness(phi).isApprox(force, 1.e-10), "Incomplete modal stiffness action");
        const Vector residual = force - modes.omegaSquared[j] * (modes.projectedMassMatrix * phi);
        check(residual.norm() < 1.e-8 * force.norm() && modes.modalResidualNorms[j] < 1.e-8 * force.norm(),
              "Modes or reported residuals omitted gas stiffness");
    }
}
} // namespace

int main(int argc, char** argv) try {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    QStandardPaths::setTestModeEnabled(true);
    QTemporaryDir tmp;
    check(tmp.isValid(), "Temporary directory");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, tmp.path());
    gt::ui::UiScale::instance().initialize();
    QTimer dialogGuard;
    QObject::connect(&dialogGuard, &QTimer::timeout, [] {
        for (auto* w : QApplication::topLevelWidgets())
            if (auto* box = qobject_cast<QMessageBox*>(w); box && box->isVisible()) {
                std::cerr << box->text().toStdString() << std::endl;
                box->reject();
            }
    });
    dialogGuard.start(100);
    check(qputenv("GT_DISABLE_ELEMENT_AD","0") && qputenv("GT_DISABLE_SEALED_GAS_LOW_RANK","0"),
          "Cannot enable split tangent");
    gt::io::ProjectWorkspace fixture;
    auto task = makeModalTask(1);
    task.modalOptions.modeCount = 3;
    const auto eq = equilibrium(fixture.modellingModel, task.options);
    fixture.analysisTaskState.tasks.push_back(task);
    const auto& t = eq.tables;
    const auto& gas = t.inflationLoadRecords.front();
    const auto& q = eq.solution;
    check(eq.dofNumber == 12 && eq.constraintNumber == 6, "Unexpected DOF layout");
    const double x = q[3], y = q[7], z = q[11];
    const double volume = x*y*z/6.;
    const double s = std::hypot(volume, gas.volumeRegularization);
    const double absolute = (gas.externalPressure + gas.initialGaugePressure) * gas.referenceVolume / s;
    const double pressure = absolute - gas.externalPressure;
    check(pressure > 0. && pressure < gas.initialGaugePressure, "Expected expansion under pressure");
    check(std::abs(gas.initialGaugePressure - 2000.) < 1.e-8, "Missing load scale");

    ModalAnalysisOptions opt;
    opt.modeCount = 3;
    opt.eigenSolver = "dense";
    const auto dense = ModalAnalysisService::analyze(t, q, opt);
    const auto path = tmp.filePath("modal.cgcs");
    QString error;
    check(gt::io::ProjectFileService::saveProjectWorkspace(path, fixture, &error), "Save modal fixture");
    checkTasks(path, dense.frequencyHz);
    auto control = t;
    control.inflationLoadRecords.front().pressureMode = InflationPressureMode::ConstantPressure;
    control.inflationLoadRecords.front().initialGaugePressure = pressure;
    const auto constant = ModalAnalysisService::analyze(control, q, opt);
    control.inflationLoadRecords.clear();
    const auto bare = ModalAnalysisService::analyze(control, q, opt);
    check(constant.projectedStiffnessColumns.cols() == 0 && bare.projectedStiffnessColumns.cols() == 0,
          "Ordinary or constant-pressure model entered the split path");

    // Independent analytic Hessian on the free coordinates, at matched pressure.
    const Matrix Z(dense.constraintSpace);
    const Vector g = (y*z*Z.row(3) + x*z*Z.row(7) + x*y*Z.row(11)).transpose() / 6.;
    const Matrix upper = (z*Z.row(3).transpose()*Z.row(7) + y*Z.row(3).transpose()*Z.row(11)
                          + x*Z.row(7).transpose()*Z.row(11)) / 6.;
    const Matrix follower = -pressure * (upper + upper.transpose());
    const Matrix compression = (absolute * volume / (s*s)) * g * g.transpose();
    const Matrix local = Matrix(bare.projectedStiffnessMatrix) + follower;
    const Matrix expected = local + compression;
    check(dense.denseProjectedStiffness().isApprox(expected, 1.e-10), "Incorrect dense modal matrix");
    check(Matrix(constant.projectedStiffnessMatrix).isApprox(local, 1.e-10), "Incorrect follower term");
    check(Matrix(dense.projectedStiffnessMatrix).isApprox(local, 1.e-10), "Incorrect split base");
    opt.eigenSolver = "sparse";
    const auto sparse = ModalAnalysisService::analyze(t, q, opt);
    check(sparse.eigenSolverUsed == "sparse_shift_invert_lanczos" && sparse.eigenSturmCount == 3,
          "Sparse gas solve fell back or returned the wrong inertia");
    check(qputenv("GT_DISABLE_SEALED_GAS_LOW_RANK","1"), "Cannot enable full AD reference");
    opt.eigenSolver = "dense";
    const auto reference = ModalAnalysisService::analyze(t, q, opt);
    check(reference.projectedStiffnessColumns.cols() == 0
          && Matrix(reference.projectedStiffnessMatrix).isApprox(expected, 1.e-10), "Incorrect full AD tangent");
    verifyModes(reference, expected);
    for (const auto* modes : {&dense, &sparse}) {
        const auto& u = modes->projectedStiffnessColumns;
        check(u.rows() == 6 && u.cols() == 1 && modes->projectedStiffnessSigns.size() == 1
              && (u * modes->projectedStiffnessSigns.asDiagonal() * u.transpose()).isApprox(compression, 1.e-10),
              "Incorrect projected gas compression term");
        verifyModes(*modes, expected);
        check(modes->frequencyHz.isApprox(reference.frequencyHz, 1.e-8), "Gas modal frequencies changed");
    }
    std::cout << "Sealed gas modes (Hz): " << sparse.frequencyHz.transpose() << '\n';
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
