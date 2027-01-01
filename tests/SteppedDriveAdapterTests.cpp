// python tests/run_solid_modeling_integration_tests.py --source tests/SteppedDriveAdapterTests.cpp
#include "dialogs/SteppedDriveAdapter.h"
#include "dialogs/ActuatorSchedules.h"
#include "io/ProjectFileService.h"

#include <QCoreApplication>
#include <QJsonArray>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt;
using analysis::AnalysisTask;

void check(bool condition, const char* error) {
    if (!condition) throw std::runtime_error(error);
}

void success(const QString& error) {
    if (!error.isEmpty()) throw std::runtime_error(error.toStdString());
}

void dome(const model::GuiModel& m, AnalysisTask& task) {
    const auto before = task.drivenOptions;
    success(ui::importSteppedDrive(m, task));
    auto& d = task.dynamicOptions;
    const auto groups = d.robotDynamics.value("cableDriveGroups").toArray();
    check(task.typeKey == "dynamic" && d.robotDynamics.value("quasiStatic").toBool()
          && d.robotDynamics.value("driveStepCount").toInt() == 60 && groups.size() == 3
          && d.cableDrives.size() == 36, "dome import");
    for (const auto& group : groups) check(group.toArray().size() == 12, "dome membership");
    for (int i = 0; i < 36; ++i) {
        const auto& r = before.drivenElementRanges.at(i);
        const auto& c = d.cableDrives.at(i);
        check(c.elementId == r.elementId, "cable order");
        for (int k = 1; k <= 60; ++k) {
            const double fraction = std::clamp((k - r.startStep) / double(r.endStep - r.startStep), 0., 1.);
            const double target = std::lerp(r.startDelta, r.endDelta, fraction);
            check(std::abs(analysis::drivenCableDeltaAt(c, k / 60.) - target) < 1.e-12, "dome step mismatch");
        }
    }
    ui::ActuatorSchedules lines(m, d, false);
    success(lines.error());
    lines.save(d);
    // Simulate the editor folding the self-weight load into its checkbox.
    check(m.selfWeightGroupId() > 0 && std::erase(task.options.activeLoadGroupIds, m.selfWeightGroupId()) == 1,
          "fixture lost its self-weight group");
    task.options.considerLoads = !task.options.activeLoadGroupIds.empty();
    task.options.considerSelfWeight = true;
    success(ui::exportSteppedDrive(m, task));
    const auto& s = task.drivenOptions;
    check(task.typeKey == "drivensimulation" && s.activeLoadGroupIds == before.activeLoadGroupIds
          && !s.considerSelfWeight && s.considerGroundContact && s.stepCount == 60
          && s.baseTaskSourceKey == before.baseTaskSourceKey && s.baseTaskId == before.baseTaskId
          && s.contactOptions == before.contactOptions && s.maxIterations == before.maxIterations
          && s.targetElementIds == before.targetElementIds && s.dynamicDrive == before.dynamicDrive
          && s.drivenElementRanges.size() == 36, "dome solver settings");
    for (int i = 0; i < 36; ++i) {
        const auto& a = before.drivenElementRanges.at(i);
        const auto& b = s.drivenElementRanges.at(i);
        check(a.elementId == b.elementId && a.segmentIndex == b.segmentIndex && a.startStep == b.startStep
              && a.endStep == b.endStep && a.startDelta == b.startDelta && a.endDelta == b.endDelta,
              "dome sequence changed");
    }
}

void stagedLift() {
    model::GuiModel m;
    m.addSingleNode("Anchor", QVector3D(), 1.f);
    AnalysisTask t;
    auto& s = t.drivenOptions;
    t.typeKey = "drivensimulation";
    s.considerGroundContact = true;
    s.activeLoadGroupIds = {m.selfWeightGroupId()};
    s.baseTaskSourceKey = "shape";
    s.baseTaskId = 42;
    s.contactOptions["unifiedContact"] = true;
    s.stepCount = 60;
    s.maxIterations = 4200;
    for (int i = 0; i < 36; ++i) {
        m.addSingleNode("Point", QVector3D(2.f, i * .01f, 0.f), 1.f);
        const int id = m.addElement("Cable", 1, i + 2, 1, "Cable", 1000., 2.5);
        const int start = (i / 12) * 20 + 1;
        s.targetElementIds.push_back(id);
        s.drivenElementRanges.push_back({id, 0, 0., 6., start, start + 19});
    }
    s.targetElementId = s.targetElementIds.front();
    dome(m, t);
    success(ui::importSteppedDrive(m, t));
    ui::ActuatorSchedules lines(m, t.dynamicOptions, false);
    check(lines.members(1).size() == 12, "group missing from editor");
    lines.setPoints(1, {{1. / 60., 0.}, {20. / 60., 3.5}});
    lines.save(t.dynamicOptions);
    t.options.considerSelfWeight = false;
    t.options.considerLoads = false;
    t.options.activeLoadGroupIds.clear();
    success(ui::exportSteppedDrive(m, t));
    check(s.activeLoadGroupIds.empty() && !s.considerSelfWeight, "weight group unexpectedly restored");
    for (int i = 0; i < 36; ++i)
        check(s.drivenElementRanges.at(i).endDelta == (i < 12 ? 3.5 : 6.), "group edit leaked");

    success(ui::importSteppedDrive(m, t));
    auto& d = t.dynamicOptions;
    d.cableDrives.front().timeDeltaTable = {{0., 0.}, {.5, -1.}, {1., 0.}};
    const auto saved = d.robotDynamics;
    check(!ui::exportSteppedDrive(m, t).isEmpty() && t.typeKey == "dynamic"
          && s.drivenElementRanges.front().endDelta == 3.5 && d.robotDynamics == saved,
          "nonlinear edit should fail transactionally");
    d.cableDrives.front().timeDeltaTable = {{.12345, 0.}, {.5, .1}};
    check(!ui::exportSteppedDrive(m, t).isEmpty(), "off-grid time accepted");
}

void segments() {
    model::GuiModel m;
    for (int i = 0; i < 3; ++i) m.addSingleNode("Node", QVector3D(i,0,0), 1.f);
    const int id = m.addElement("Continuous", {1,2,3}, 1, "Cable", 100., 2.);
    AnalysisTask t;
    auto& s = t.drivenOptions;
    s.frictionMode = "enabled";
    s.globalFrictionMu = .32;
    s.drivenElementRanges = {{id, 1, .025, -.01, 2, 4}, {id, 2, .025, -.01, 2, 4}};
    s.dynamicDrive = {{"enabled",true},{"duration",2.},{"timeStep",.002},{"smooth",true},{"massDamping",.9},
                      {"autoContactTimeStep",false},{"frictionMu",.45},{"outputEveryNSteps",4}};
    const auto config = s.dynamicDrive;
    success(ui::importSteppedDrive(m,t));
    auto& d = t.dynamicOptions;
    check(d.cableDrives.front().timeDeltaTable == ui::ActuatorPoints{{.5,.025},{1.5,-.01}}
          && d.robotDynamics.value("cableDriveSegments").toArray() == QJsonArray{1,2}
          && d.robotDynamics.value("segmentDriveGroups").toArray().size() == 1, "segment time or indices");
    ui::ActuatorSchedules lines(m, d, false);
    success(lines.error());
    lines.save(d);
    success(ui::exportSteppedDrive(m,t));
    check(s.dynamicDrive == config && s.globalFrictionMu == .32 && s.frictionMode == "enabled"
          && s.drivenElementRanges.size() == 2 && s.drivenElementRanges[1].segmentIndex == 2
          && s.targetElementIds == std::vector<int>{id}, "segment settings");
    success(ui::importSteppedDrive(m, t));
    ui::ActuatorSchedules separated(m,d,false);
    separated.setGroups({});
    separated.save(d);
    success(ui::exportSteppedDrive(m,t));
    success(ui::importSteppedDrive(m,t));
    check(d.robotDynamics.value("segmentDriveGroups").toArray().isEmpty(),"separate equal segment commands merged on save");
    d.robotDynamics["cableDriveSegments"] = QJsonArray{1};
    check(!ui::exportSteppedDrive(m, t).isEmpty(), "truncated segment map accepted");

    d.considerCableFriction = false;
    d.robotDynamics["cableDriveSegments"] = QJsonArray{1,2};
    check(!ui::exportSteppedDrive(m,t).isEmpty() && t.typeKey == "dynamic"
          && s.frictionMode == "enabled" && s.drivenElementRanges.size() == 2,
          "frictionless export silently discarded a second inlet");
    d.cableDrives.resize(1);
    d.robotDynamics["cableDriveSegments"] = QJsonArray{3};
    check(!ui::exportSteppedDrive(m,t).isEmpty(), "out-of-range inlet accepted without friction");
    d.robotDynamics["cableDriveSegments"] = QJsonArray{2};
    success(ui::exportSteppedDrive(m,t));
    check(s.frictionMode == "disabled" && s.drivenElementRanges.size() == 1
          && s.drivenElementRanges.front().segmentIndex == 2, "frictionless export lost the picked inlet");
    success(ui::importSteppedDrive(m,t));
    check(!d.considerCableFriction && d.robotDynamics["cableDriveSegments"].toArray() == QJsonArray{2}
          && d.cableDrives.front().timeDeltaTable == ui::ActuatorPoints{{.5,.025},{1.5,-.01}},
          "frictionless reopen lost the inlet or schedule");
    d.considerCableFriction = true;
    success(ui::exportSteppedDrive(m,t));
    check(s.frictionMode == "enabled" && s.drivenElementRanges.front().segmentIndex == 2,
          "re-enabling friction changed the selected inlet");
}

void legacyLengths() {
    model::GuiModel m;
    m.addSingleNode("A", QVector3D(), 1.f);
    m.addSingleNode("B", QVector3D(2,0,0), 1.f);
    const int id = m.addElement("Line", 1, 2, 1, "Cable", 100., 2.);
    AnalysisTask t;
    auto& s = t.drivenOptions;
    s.targetElementId = id;
    s.startLength = 2.25;
    s.endLength = 1.5;
    success(ui::importSteppedDrive(m,t));
    auto& d = t.dynamicOptions;
    check(d.cableDrives.front().timeDeltaTable == ui::ActuatorPoints{{.2,.25},{1.,-.5}}, "absolute to relative");
    success(ui::exportSteppedDrive(m,t));
    check(s.drivenElementRanges.empty() && s.startLength == 2.25 && s.endLength == 1.5,
          "absolute range became relative");
    s.drivenElementRanges = {{id, 0, 0., -.2, 3, 3}};
    success(ui::importSteppedDrive(m,t));
    check(analysis::drivenCableDeltaAt(d.cableDrives.front(),.4) == 0.
          && analysis::drivenCableDeltaAt(d.cableDrives.front(),.6) == -.2, "one-step jump");
    success(ui::exportSteppedDrive(m,t));
    check(s.drivenElementRanges.front().startStep == 3 && s.drivenElementRanges.front().endStep == 3,
          "one-step range expanded");
}

void supports() {
    model::GuiModel m;
    m.addSingleNode("Base", QVector3D(), 1.f);
    const int id = m.addSupportConstraint("Guide", 1, {true,false,true}, {});
    AnalysisTask t;
    auto& s = t.drivenOptions;
    s.driverMode = "support";
    s.returnToStart = true;
    s.drivenSupportRanges.push_back({id, math::Vector3(.01, .02, -.03), 2, 5});
    success(ui::importSteppedDrive(m, t));
    const auto entries = t.dynamicOptions.robotDynamics.value("supportDrives").toArray();
    check(entries.size() == 2 && entries.first().toObject().value("subnodeId").toInt() == 1,
          "support solver node missing");
    ui::ActuatorSchedules axes(m, t.dynamicOptions, false, true);
    check(axes.curves.size() == 2 && axes.curves.at(0).axis == "X" && axes.curves.at(1).axis == "Z",
          "support free axis became constrained");
    axes.setPoints(1, {{.4,0.},{1.,-.08}});
    axes.save(t.dynamicOptions);
    success(ui::exportSteppedDrive(m, t));
    const auto& r = s.drivenSupportRanges.front();
    check(r.constraintId == id && r.startStep == 2 && r.endStep == 5 && s.returnToStart
          && r.displacement == math::Vector3(.01,.02,-.08), "support vector or return stroke changed");
    success(ui::importSteppedDrive(m, t));
    axes.setPoints(0, {{.2,0.},{1.,.02}});
    axes.save(t.dynamicOptions);
    check(!ui::exportSteppedDrive(m,t).isEmpty(), "divergent support ramps accepted");
}

void joints() {
    model::GuiModel m;
    AnalysisTask t;
    auto& s = t.drivenOptions;
    s.driverMode = "joint";
    s.dynamicDrive = {{"enabled",true},{"duration",2.}};
    s.drivenJointRanges = {{1,"revolute","angle",.1,.5,1,4},{2,"prismatic","translation",.02,-.03,3,5}};
    success(ui::importSteppedDrive(m,t));
    auto& robot = t.dynamicOptions.robotDynamics;
    auto specs = robot.value("jointDrives").toArray();
    check(specs.size() == 2 && t.dynamicOptions.useJointMotors, "joint activation");
    auto start = specs.first().toObject();
    auto motor = model::jointMotorsFromJson({start}, "revolute").at(0);
    check(motor.points.size() == 3 && motor.points[0][0] == 0. && motor.points[0][1] == 0.
          && motor.points[1][0] > 0. && motor.points[1][1] == .1, "initial joint position");
    // The unified editor enumerates the model, which can disagree with the saved task order.
    robot["jointDrives"] = QJsonArray{specs.at(1), specs.at(0)};
    success(ui::exportSteppedDrive(m,t));
    check(s.drivenJointRanges.at(0).constraintId == 1 && s.startLength == .1 && s.endLength == .5,
          "editor order changed the leading joint and task range");
    check(s.drivenJointRanges.at(0).startValue == .1 && s.drivenJointRanges.at(0).startStep == 1
          && s.drivenJointRanges.at(1).startValue == .02 && s.drivenJointRanges.at(1).startStep == 3,
          "timed joint start changed");
    success(ui::importSteppedDrive(m,t));
    start["idealVelocity"] = true;
    specs[0] = start;
    robot["jointDrives"] = specs;
    check(!ui::exportSteppedDrive(m,t).isEmpty(), "velocity misinterpreted as position");
    success(ui::importSteppedDrive(m,t));
    t.dynamicOptions.cableDrives.push_back({1,0.,2.,.2,{}});
    check(!ui::exportSteppedDrive(m,t).isEmpty() && t.typeKey == "dynamic", "mixed drives silently downgraded");
}

void air() {
    model::GuiModel m;
    for (auto p : {QVector3D(), QVector3D(1,0,0), QVector3D(0,1,0), QVector3D(0,0,1)})
        m.addSingleNode("Node", p, 1.f);
    std::vector<int> faces;
    for (const auto& face : std::vector<std::vector<int>>{{1,3,2},{1,2,4},{1,4,3},{2,3,4}})
        faces.push_back(m.addMembraneElement("Face", face, 1, 1000., 0., .3, {}, 0., 1000., 1., 0.));
    const int group = m.addLoadGroup("Air");
    for (bool pressure : {true,false}) {
        const auto mode = pressure ? model::InflationPressureMode::ConstantPressure : model::InflationPressureMode::SealedGas;
        const int id = m.addInflationLoad("Load", faces, group, mode, 2000., 101325., .02, 293.15,
                                          0., model::InflationClosureMode::ClosedSurface, false);
        check(id > 0, "air fixture");
        AnalysisTask t;
        auto& s = t.drivenOptions;
        s.driverMode = "air";
        s.airDriveMode = pressure ? "pressure" : "volume_delta";
        analysis::DrivenInflationDriveRange bound;
        bound.loadId = id;
        bound.chamberId = 31;
        bound.startGaugePressure = 2600.;
        bound.endGaugePressure = 3500.;
        bound.endVolumeDelta = .025;
        bound.endStep = 5;
        auto extra = bound;
        extra.loadId = 0;
        extra.chamberId = 32;
        extra.targetMembraneElementIds = faces;
        extra.reverseDirection = true;
        extra.gasTemperature = 333.;
        s.drivenInflationRanges = {bound, extra};
        success(ui::importSteppedDrive(m,t));
        const auto& robot = t.dynamicOptions.robotDynamics;
        const auto specs = robot.value("inflationDrives").toArray();
        check(specs.size() == 2 && specs.first().toObject().value("loadId").toInt() == id
              && specs.last().toObject().value("loadId").toInt() == -2
              && robot.value("extraChambers").toArray().size() == 1, "air identities");
        const auto points = specs.first().toObject().value("points").toArray();
        check(std::abs(points.last().toArray().last().toDouble() - (pressure ? 1500. : 1. / 6. + .025 - .02)) < 1.e-12,
              "air baseline");
        ui::ActuatorSchedules chambers(m, t.dynamicOptions, true);
        success(chambers.error());
        chambers.save(t.dynamicOptions);
        success(ui::exportSteppedDrive(m,t));
        const auto& r = s.drivenInflationRanges.at(0);
        const auto& q = s.drivenInflationRanges.at(1);
        check(r.endVolumeDelta == .025 && r.endGaugePressure == 3500. && r.targetMembraneElementIds.empty()
              && q.chamberId == 32 && q.reverseDirection && q.gasTemperature == 333.
              && q.targetMembraneElementIds == faces, "air metadata changed");
    }
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        stagedLift();
        segments();
        legacyLengths();
        supports();
        joints();
        air();
        const auto path = qEnvironmentVariable("CGCS_TEST_DOME", qEnvironmentVariable("CGCS_DOME_PROJECT"));
        if (!path.isEmpty()) {
            gt::io::ProjectWorkspace p;
            QString error;
            if (!gt::io::ProjectFileService::loadProjectWorkspace(path,p,&error)) throw std::runtime_error(error.toStdString());
            auto& tasks = p.analysisTaskState.tasks;
            const auto it = std::find_if(tasks.begin(), tasks.end(), [](const auto& t) {
                return t.typeKey == "drivensimulation" && t.drivenOptions.drivenElementRanges.size() == 36;
            });
            check(it != tasks.end(), "dome project missing task");
            dome(p.modellingModel, *it);
        }
        std::cout << "Stepped drive adapter tests passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
