// python tests/run_solid_modeling_integration_tests.py --source tests/ActuatorSchedulesTests.cpp
#include "analysis/JointDriveTasks.h"
#include "dialogs/ActuatorSchedules.h"
#include "io/ProjectFileService.h"
#include <QCoreApplication>
#include <QJsonArray>
#include <QTemporaryDir>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using gt::ui::ActuatorPoints;
using gt::ui::ActuatorSchedules;
using gt::analysis::DynamicAnalysisOptions;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

int indexOf(const ActuatorSchedules& list, int id) {
    for (int i = 0; i < int(list.curves.size()); ++i)
        if (list.curves[i].id == id) return i;
    throw std::runtime_error("Missing actuator target");
}

void exercise() {
    namespace m = gt::model;
    m::GuiModel model;
    for (const auto& p : {QVector3D(0,0,0), QVector3D(1,0,0), QVector3D(0,1,0),
                         QVector3D(0,0,1), QVector3D(0,-1,0), QVector3D(1,-1,0)})
        model.addSingleNode("Anchor", p, 1.f);
    std::vector<int> faces;
    for (const auto& f : std::vector<std::vector<int>>{{1,3,2},{1,2,4},{1,4,3},{2,3,4}})
        faces.push_back(model.addMembraneElement("Face", f, 1, 1000., 0., .3, {}, 0., 1000., 1., 0.));
    const int longId = model.addElement("Continuous", {5,1,2}, 1, "Cable", 500., 2.);
    const int shortId = model.addElement("Short", 6, 2, 1, "Cable", 400., 1.);
    const int otherId = model.addElement("Independent", 5, 6, 1, "Cable", 500., 1.);
    const int loadGroup = model.addLoadGroup("Pneumatics");
    const auto load = [&](const QString& name, m::InflationPressureMode mode) {
        return model.addInflationLoad(name, faces, loadGroup, mode, 2000., 101325., .02, 293.15, 1.e-9,
                                      m::InflationClosureMode::ClosedSurface, false);
    };
    const int pressure = load("Pressure", m::InflationPressureMode::ConstantPressure);
    const int sealed = load("Volume", m::InflationPressureMode::SealedGas);
    check(longId > 0 && shortId > 0 && otherId > 0 && pressure > 0 && sealed > 0, "fixture");

    DynamicAnalysisOptions o;
    o.analysisType = "driven";
    o.robotDynamics["quasiStatic"] = true;
    o.cableDrives = {{otherId, .25, .5, -.01, {}}, {longId, .25, .5, -.01, {}}};
    ActuatorSchedules lines(model, o, false), chambers(model, o, true);
    check(lines.curves.size() == 4 && chambers.curves.size() == 2, "one target per cable span");
    const int a = indexOf(lines, longId), b = indexOf(lines, shortId), c = indexOf(lines, otherId);
    check(lines.curves[a].enabled && lines.curves[a].segmentIndex == 1 && lines.curves[a+1].segmentIndex == 2,
          "legacy whole-cable command uses the first inlet");
    const int p = indexOf(chambers, pressure), v = indexOf(chambers, sealed);
    const auto* stable = &lines.curves.front();
    check(lines.members(a) == std::vector<int>{a}, "coincident ramps were implicitly grouped");
    lines.setDuration(2.);
    check(lines.curves[b].points.back()[0] == 2. && lines.curves[a].points.back()[0] == .75,
          "duration change moved an existing command");
    lines.setGroups({{a, b}});
    check(!lines.curves[b].enabled && lines.members(b) == std::vector<int>{a,b}, "unexpected activation or leader");
    lines.curves[b].enabled = true;
    auto saved = o;
    lines.save(saved);
    check(!saved.robotDynamics.contains("cableDriveSegments"), "legacy whole entry changed on save");
    {
        auto both = lines;
        auto friction = saved;
        friction.considerCableFriction = true;
        both.setCableFriction(true);
        both.applyCableSelection({{a,b},{a+1},{c}});
        both.save(friction);
        const auto spans = friction.robotDynamics["cableDriveSegments"].toArray();
        check(spans == QJsonArray{0,1,2,0} && friction.robotDynamics["segmentDriveGroups"].toArray().size()==1,
              "adding an inlet to a legacy group must make the original inlet explicit");
        ActuatorSchedules reloaded(model, friction, false);
        check(reloaded.members(a)==std::vector<int>{a,b} && reloaded.multipleSpansOnOneCable()
              && reloaded.curves[a].points==lines.curves[a].points, "legacy inlet group damaged on reload");
    }
    check(saved.cableDrives.size() == 3 && saved.cableDrives[0].elementId == otherId
          && saved.cableDrives[1].elementId == longId && saved.cableDrives[2].elementId == shortId,
          "native cable order or identity");
    for (const auto& ramp : saved.cableDrives)
        check(ramp.timeDeltaTable.empty() && ramp.startTime == .25 && ramp.duration == .5 && ramp.deltaLength == -.01,
              "legacy ramp changed");

    lines.setPoints(a, {{0., 0.}, {.5, -1.}});
    check(!lines.error().isEmpty() && !lines.problem(a).isEmpty(), "short member lost its rest-length check");
    const ActuatorPoints cycle = {{0., 0.}, {.5, -.015}, {1., 0.}};
    lines.setPoints(b, cycle);
    check(lines.error().isEmpty() && lines.curves[a].points == cycle && &lines.curves.front() == stable,
          "editing through a group member did not update its leader");
    check(!gt::ui::validActuatorPoints({{0., 0.}, {0., -.01}}), "duplicate times accepted");
    lines.save(saved);
    check(saved.cableDrives[0].timeDeltaTable.empty() && saved.cableDrives[1].timeDeltaTable == cycle
          && saved.cableDrives[2].timeDeltaTable == cycle, "incorrect expansion to solver entries");
    for (double t : {0., .025, .5, .75, 1.2}) {
        const auto expected = gt::analysis::drivenCableDeltaAt(saved.cableDrives[1], t);
        check(std::abs(lines.curves[b].value(t)-expected)<1.e-12
              && gt::analysis::drivenCableDeltaAt(saved.cableDrives[2], t)==expected, "asynchronous group");
    }
    check(chambers.curves[p].unit()=="kPa" && chambers.curves[v].unit()=="L" && lines.curves[a].unit()=="mm",
          "display units");
    chambers.curves[p].enabled = chambers.curves[v].enabled = true;
    chambers.setPoints(p, {{0., 0.}, {1., -110000.}});
    chambers.setPoints(v, {{0., 0.}, {1., -.02}});
    check(!chambers.problem(p).isEmpty() && !chambers.problem(v).isEmpty(), "invalid pressure or volume");
    chambers.setPoints(p, {{0., 0.}, {1., 3500.}});
    chambers.setPoints(v, {{0., 0.}, {1., .00125}});
    chambers.save(saved);
    check(chambers.error().isEmpty() && o.cableDrives.size() == 2 && !o.robotDynamics.contains("inflationDrives"),
          "original options changed");

    auto task = gt::analysis::makeJointDriveTask(1, "Lift", model, {});
    task.dynamicOptions = saved;
    gt::io::ProjectWorkspace project, reopened;
    project.modellingModel = model;
    project.analysisTaskState.tasks.append(task);
    QTemporaryDir dir;
    const auto file = dir.filePath("synchronous.cgcs");
    QString error;
    check(dir.isValid() && gt::io::ProjectFileService::saveProjectWorkspace(file, project, &error)
          && gt::io::ProjectFileService::loadProjectWorkspace(file, reopened, &error)
          && reopened.analysisTaskState.tasks.size()==1, "save/reopen");
    const auto& fromDisk = reopened.analysisTaskState.tasks.front().dynamicOptions;
    ActuatorSchedules restored(reopened.modellingModel, fromDisk, false);
    ActuatorSchedules air(reopened.modellingModel, fromDisk, true);
    check(restored.members(b)==std::vector<int>{a,b} && restored.members(c)==std::vector<int>{c}
          && restored.curves[a].points==cycle, "group lost on reopen");
    check(air.curves[p].points.back()[1]==3500. && air.curves[v].points.back()[1]==.00125,
          "SI values lost on reopen");

    restored.setGroups({});
    restored.setPoints(a, {{0., 0.}, {1., -.05}});
    check(restored.curves[b].points==cycle, "members still coupled after ungroup");
    restored.curves[b].enabled = false;
    restored.save(saved);
    check(!saved.robotDynamics.contains("cableDriveGroups") && saved.cableDrives.size()==2
          && saved.robotDynamics["quasiStatic"].toBool() && saved.robotDynamics.contains("inflationDrives"),
          "disabling a cable damaged other options");
    auto external = fromDisk;
    external.cableDrives[2].timeDeltaTable[1][1] = -.016;
    ActuatorSchedules changed(model, external, false);
    check(changed.members(a).size()==1 && changed.curves[b].points[1][1]==-.016,
          "stale metadata overwrote separate changes");
    external.cableDrives.push_back(external.cableDrives[0]);
    external.cableDrives.push_back({999, 0., 1., -.1, {}});
    ActuatorSchedules invalid(model, external, false);
    check(invalid.curves.size()==6 && !invalid.error().isEmpty(), "missing or duplicate cable silently lost");
    invalid.curves[4].enabled = invalid.curves[5].enabled = false;
    check(invalid.error().isEmpty(), "invalid entries could not be removed");
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        exercise();
        std::cout << "Actuator schedule tests passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
