// tests/run_solid_modeling_integration_tests.py --source tests/AxialSpringDynamicsTests.cpp
#include "analysis/DrivenSimulationService.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/ForceDisplacement.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/ModalMassMatrixBuilder.h"
#include "model/AxialSpring.h"
#include "io/ProjectFileService.h"
#include <QTemporaryDir>
#include <QCoreApplication>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <source_location>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;
using gt::math::Vector3;

void check(bool ok, std::source_location loc = std::source_location::current()) {
    if (!ok) throw std::runtime_error("Failed check at line " + std::to_string(loc.line()));
}

void near(double got, double expected, double tol, std::source_location loc = std::source_location::current()) {
    if (!(std::abs(got - expected) < tol)) {
        std::cerr << "Got " << got << ", expected " << expected << '\n';
        check(false, loc);
    }
}

const FrameForce& spring(const std::vector<FrameForce>& forces, int id) {
    auto it = std::find_if(forces.begin(), forces.end(), [=](const auto& f) {
        return f.kind == FrameForce::Kind::Spring && f.a == id;
    });
    check(it != forces.end());
    return *it;
}

// Quintic prescribed motion has exact derivatives and an exact work integral.
// Test dynamic support reactions, element force recovery and saved output stride.
void supportDrive() {
    gt::model::GuiModel m;
    m.addSingleNode("base", {}, 1.f);
    m.addSingleNode("mass", {0,0,1}, 2.f);
    m.addSupportConstraint("base", 1, {true,true,true}, {});
    int s = m.addSupportConstraint("vertical", 2, {true,true,true}, {0,0,1});
    int id = gt::model::setAxialSpring(m, 0, "spring", 1, 2,
        {{"stiffness",1000.},{"freeLength",1.},{"mass",2.},{"damping",20.}});
    check(s > 0 && id > 0);
    auto task = makeDrivenSimulationTask(1, "Spring");
    auto& o = task.drivenOptions;
    o.driverMode = "support";
    o.stepCount = 11;
    o.returnToStart = true;
    o.drivenSupportRanges.push_back({s, {0.,0.,.1}, 1, 11});
    o.dynamicDrive = {{"enabled",true},{"duration",.2},{"timeStep",.001},
                      {"outputEveryNSteps",5},{"smooth",true}};
    o.residualTolerance = 1.e-7;
    o.autoResidualTolerance = false;
    task.drivenResult = DrivenSimulationService::run(m, {}, o);
    task.hasResult = true;
    const auto& result = task.drivenResult;
    const auto rows = fd::curve(task, m, {})["rows"].toArray();
    check(result.completedStepCount == 81 && rows.size() == 81);
    double previous = 0.;
    for (int i = 0; i <= 80; ++i) {
        const auto& step = result.steps[i];
        const auto& frame = step.formFindingResult;
        const auto& f = spring(frame.frameForces, id);
        double t = .005*i, u = std::min(t, .4-t)/.2;
        double x = .1*u*u*u*(10.+u*(-15.+6.*u));
        double v = .5*30.*u*u*(1.-u)*(1.-u)*(t>.2 ? -1. : 1.);
        double a = 2.5*60.*u*(1.-u)*(1.-2.*u);
        near(f.value[0], 20.*v, 2.e-6);
        near(f.value[1], v, 1.e-7);
        near(f.normal, 1000.*x + 20.*v, 2.e-5);
        near(frame.elementForces.at(0), f.normal, 1.e-9);
        near(rows[i].toArray()[1].toDouble(), f.normal + 3.*a, 2.e-4);
        near(step.kineticEnergy, 1.5*v*v, 1.e-6);
        check(f.value[2] >= previous);
        previous = f.value[2];
    }
    near(previous, 2.*20.*.1*.1/.2*10./7., 1.e-7);
    // A changed runtime free length must not revert to the model's value
    // when the compact history drops the dense element table.
    const QJsonObject selection{{"springId",id},{"forceKey","springElastic:"+QString::number(id)}};
    auto& table = task.drivenResult.steps.at(20).formFindingResult.tables.elementTable;
    check(table.rows() > 0 && table.cols() > 4);
    table(table.rows()-1,4) = 1.02;
    gt::io::ProjectWorkspace workspace;
    workspace.modellingModel = m;
    task.runtimeStatus = "completed";
    workspace.analysisTaskState.tasks.push_back(task);
    QTemporaryDir dir;
    check(dir.isValid());
    for (int i = 0; i < 2; ++i) {
        const auto file = dir.filePath("saved.cgcs");
        check(gt::io::ProjectFileService::saveProjectWorkspace(file, workspace));
        gt::io::ProjectWorkspace loaded;
        check(gt::io::ProjectFileService::loadProjectWorkspace(file, loaded));
        const auto& saved = loaded.analysisTaskState.tasks.at(0);
        const auto& frame = saved.drivenResult.steps.at(20).formFindingResult;
        near(spring(frame.frameForces, id).value[0], 18.75, 1.e-5);
        near(frame.elementForces.at(0), 68.75, 2.e-5);
        near(frame.tables.axialSprings.value(0)["freeLength"].toDouble(), 1.02, 1.e-12);
        auto curve = fd::curve(saved, loaded.modellingModel, selection)["rows"].toArray();
        near(curve[20].toArray()[0].toDouble(), .03, 1.e-7);
        near(curve[20].toArray()[1].toDouble(), 30., 1.e-5);
        workspace = std::move(loaded);
    }
    std::cout << "Spring force, support reaction, dissipation and compact reload OK\n";
}

void freeOscillator() {
    gt::model::GuiModel m;
    m.addSingleNode("base", {}, 1.f);
    m.addSingleNode("mass", {0,0,1}, 2.f);
    m.addSupportConstraint("base", 1, {true,true,true}, {});
    m.addSupportConstraint("guide", 2, {true,true,false}, {0,0,1});
    int id = gt::model::setAxialSpring(m, 0, "spring", 1, 2,
        {{"stiffness",300.},{"freeLength",.9},{"mass",2.},{"damping",12.}});
    check(id > 0);
    auto tables = FormFindingModelBuilder::build(m);
    FormFindingResult snapshot;
    snapshot.tables = tables;
    const auto full = gt::io::ProjectFileService::loadFormFindingResultObject(
        gt::io::ProjectFileService::formFindingResultObject(snapshot));
    near(full.tables.lineElementMasses.at(0), 2., 1.e-12);
    near(full.tables.axialSprings.value(0)["damping"].toDouble(), 12., 1.e-12);
    DynamicAnalysisOptions o;
    o.startFromCurrentState = true;
    o.totalTime = .5;
    o.timeStep = .001;
    o.outputEveryNSteps = 10;
    const auto history = DynamicAnalysisService::analyze(tables, {}, o);
    check(history.steps.size() == 51);
    const double w = std::sqrt(96.);
    for (const auto& step : history.steps) {
        const double t = step.time;
        const double x = .1*std::exp(-2.*t)*(std::cos(w*t)+2./w*std::sin(w*t));
        const double v = -10./w*std::exp(-2.*t)*std::sin(w*t);
        const auto& f = spring(step.frameForces, id);
        near(f.value[1], v, 3.e-5);
        near(f.normal, 300.*x + 12.*v, .001);
        const double delta = (f.normal - f.value[0]) / 300.;
        near(step.kineticEnergy + 150.*delta*delta + f.value[2], 1.5, 1.e-4);
    }
    o.robotDynamics["tensionOnly"] = QJsonArray{id};
    bool rejected = false;
    try { DynamicAnalysisService::analyze(tables, {}, o); }
    catch (const std::invalid_argument&) { rejected = true; }
    check(rejected);
    std::cout << "Free spring oscillator and energy balance OK\n";
}

// Two rotating rigid bodies with eccentric attachment points. Compare analytic
// endpoint speeds and central differences to the full inertial + damping tangent.
void attachedEnds() {
    SolverTables t;
    t.nodeTable = Matrix::Zero(6, 4);
    for (int i = 0; i < 2; ++i) {
        auto& body = t.bodyRecords.emplace_back();
        body.nodeId = i + 1;
        body.solverType = 3;
        body.baseIndex = i*6;
        body.solverNodeIds = {3*i+1,3*i+2,3*i+3};
        body.initialActiveCoords = {{.15,.2,0.},{-.15,.2,0.},{0.,-.4,0.}};
    }
    t.lineElementIds = {7};
    t.lineElementMasses = {4.};
    t.elementTable = Matrix::Zero(3, 8);
    t.elementTable.row(2) << 7,1,100.,0.,1.,2.,1.,5.;
    t.axialSprings[0] = {{"mode","compression"},{"damping",8.},{"freeLength",.1}};
    ModalMassOptions opt;
    opt.buildDynamics = true;
    const auto sys = ModalMassMatrixBuilder::build(t, opt);
    Vector q = Vector::Zero(12), v = q;
    q[6] = 1.;
    v[5] = .75;
    v[11] = -.25;
    const Vector a = Vector::LinSpaced(12, -.4, .9);
    const double rate = .2;
    const auto response = sys.springResponse(q, v);
    near(response(0,0), .7, 1.e-12);
    near(response(1,0), rate, 1.e-12);
    near(.5*v.dot(sys.massMatrixFunction(q)*v), (.15*.15+.2*.2)*(.75*.75+.25*.25), 1.e-12);
    for (auto model : {"lumped","consistent"}) {
        ModalMassOptions modal;
        modal.massModel = model;
        const auto mass = ModalMassMatrixBuilder::build(t, modal);
        near((mass.massMatrixFunction(q) - sys.massMatrixFunction(q)).norm(), 0., 1.e-12);
    }
    SparseMatrix J;
    const auto h = sys.velocityBias(q, v, a, 0., 2., &J);
    near(v.dot(h), 8.*rate*rate, 1.e-12);
    auto inertia = [&](const Vector& z, const Vector& dz) -> Vector {
        return sys.massMatrixFunction(z)*a + sys.velocityBias(z, dz, a, 0., 0., nullptr);
    };
    for (int i = 0; i < 12; ++i) {
        Vector d = 1.e-6*Vector::Unit(12, i);
        Vector fd = (inertia(q+d, v+2.*d) - inertia(q-d, v-2.*d))/2.e-6;
        near((fd-Matrix(J).col(i)).norm(), 0., 1.e-6);
    }
    q[6] = 1.5;
    near(v.dot(sys.velocityBias(q, v, a, 0., 0., nullptr)), 0., 1.e-12);
    std::cout << "Rigid endpoint mass, unilateral damping and Newmark tangent OK\n";
}
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        attachedEnds();
        freeOscillator();
        supportDrive();
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
