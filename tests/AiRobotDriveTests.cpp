// Run via tests/run_solid_modeling_integration_tests.py --source tests/AiRobotDriveTests.cpp
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QMessageBox>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace {
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(Tasks, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
#undef ACCESS

using Obj = QJsonObject;
using Arr = QJsonArray;

void check(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}

void testWorkbench(MainWindow &window) {
    const QString get = "analysis.read_robot_drives", edit = "analysis.update_robot_drives";
    const QString run = "analysis.run_robot_drives";
    auto &registry = window.*member(Registry{});
    auto &tasks = (window.*member(Tasks{})).tasks;
    check(tasks.empty(), "Expected an empty project");
    auto sentinel = gt::analysis::makeDrivenSimulationTask(71, "Structural task");
    sentinel.drivenOptions.stepCount = 17;
    sentinel.hasResult = true;
    tasks.push_back(sentinel);
    for (const auto &name : {get, edit, run}) {
        check(registry.contains(name), "Missing robot workbench tool");
        const auto def = gt::ai::nativeToolDefinitions({*registry.find(name)}, true).first().toObject();
        const auto fields = def["parameters"].toObject()["properties"].toObject();
        check(fields.contains("scenario"), "Missing scenario selector");
        if (name == edit)
            check(fields.contains("servos") && fields.contains("parameters"), "Missing robot drive settings");
    }
    auto call = [&](const QString &name, const Obj &args, bool success = true) {
        const auto result = registry.execute({name, args});
        if (result.ok != success) {
            std::cerr << name.toStdString() << " " << QJsonDocument(args).toJson(QJsonDocument::Compact).toStdString()
                      << " returned " << result.message.toStdString() << std::endl;
            throw std::runtime_error("Unexpected robot drive tool response");
        }
        check(tasks.size() == 1 && tasks.front().id == 71 && tasks.front().name == "Structural task" &&
              tasks.front().drivenOptions.stepCount == 17 && tasks.front().hasResult, "Changed structural task");
        return result.data;
    };
    const Obj passive{{"scenario", "passive"}}, quad{{"scenario", "quad"}};
    auto read = [&](const Obj &key) {
        auto state = call(get, key);
        check(state["scenario"] == key["scenario"] && state["config"].isObject() && state["hasResult"].isBool(),
              "Malformed workbench response");
        return state;
    };
    auto hinge = [](const Obj &cfg) { return cfg["servos"].toObject()["hinge"].toObject(); };
    for (QString name : {"biped","humanoid","quad","quadFlip","passive","hopper","pendulum","cables"}) {
        auto result=read({{"scenario",name}});
        check(name=="cables" || result["dof"].toInt()>0,"inspect bundled robot model");
    }
    for (QString name : {"go2","flip","invalid"}) call(get, {{"scenario",name}}, false);
    auto initial = read(passive);
    check(!initial["hasResult"].toBool() && !hinge(initial["config"].toObject()).isEmpty(), "Passive defaults");
    const Arr points{Arr{0, 0, 0, 0}, Arr{.05, .1, 0, 0}};
    const Obj servo{{"joint", "hinge"}, {"kp", 21}, {"kd", 2}, {"limit", 6}, {"power", 20}, {"speed", 9},
                    {"points", points}};
    const Arr zero{0};
    call(edit, {{"scenario", "passive"}, {"duration", .05}, {"dt", .001}, {"qpos", zero}, {"qvel", zero},
                {"servos", Arr{servo}}});
    const auto cfg = read(passive)["config"].toObject();
    check(cfg["duration"] == .05 && cfg["dt"] == .001 && cfg["qpos"].toArray() == zero &&
          cfg["qvel"].toArray() == zero, "Saved time and initial state");
    for (const auto &key : {"kp", "kd", "limit", "power", "speed", "points"})
        check(hinge(cfg)[key] == servo[key], "Saved hinge drive");
    call(run, passive);
    const auto solved = read(passive);
    check(solved["hasResult"].toBool(), "Robot solver did not publish its result");
    auto reject = [&](const Arr &rows) {
        call(edit, {{"scenario", "passive"}, {"duration", .1}, {"servos", rows}}, false);
        const auto state = read(passive);
        check(state["config"] == solved["config"] && state["hasResult"].toBool(),
              "Invalid edit changed settings or discarded the solution");
    };
    const Obj patch{{"joint", "hinge"}, {"kp", 28}};
    reject(Arr{patch, servo});
    Obj unknown = servo;
    unknown["joint"] = "missingJoint";
    reject(Arr{patch, unknown});
    reject(Arr{Obj{{"joint", "hinge"}, {"points", Arr{Arr{0, 0, 0, 0}, Arr{0, .1, 0, 0}}}}});
    reject(Arr{Obj{{"joint", "hinge"}, {"points", Arr{Arr{0, 0, 0}}}}});

    const auto quadCfg = read(quad)["config"].toObject();
    auto parameters = quadCfg["parameters"].toArray();
    check(parameters.size() == 3 && parameters[0].isDouble(), "Missing quadruped preset");
    parameters[0] = parameters.at(0).toDouble() * .95;
    call(edit, {{"scenario", "quad"}, {"parameters", parameters}});
    const auto editedQuad = read(quad)["config"].toObject();
    check(editedQuad["parameters"].toArray() == parameters && editedQuad["duration"] == quadCfg["duration"],
          "Quadruped parameter edit");
    const auto preserved = read(passive);
    check(preserved["hasResult"].toBool() && preserved["config"] == solved["config"], "Scenario isolation");

    call(edit, {{"scenario", "passive"}, {"servos", Arr{patch}}});
    const auto updated = read(passive);
    auto expected = hinge(solved["config"].toObject());
    expected["kp"] = 28;
    check(!updated["hasResult"].toBool() && hinge(updated["config"].toObject()) == expected,
          "Partial servo edit must retain trajectory and clear stale results");
    call(edit, {{"scenario", "passive"}, {"servos", Arr{Obj{{"joint", "hinge"}, {"enabled", false}}}}});
    check(!read(passive)["config"].toObject()["servos"].toObject().contains("hinge"), "Remove hinge servo");
    check(read(quad)["config"].toObject() == editedQuad, "Passive edits changed the quadruped");
    call(edit,{{"scenario","quadFlip"},{"delayGain",.02},{"thighGain",1.2},{"recoveryDamping",2.0}});
    auto flip=read({{"scenario","quadFlip"}})["config"].toObject();
    check(flip["delayGain"]==.02 && flip["thighGain"]==1.2 && flip["recoveryDamping"]==2.,
          "flip controller feedback gains");
    call(edit,{{"scenario","cables"},{"targetTime",.35},{"iterations",1}});
    check(read({{"scenario","cables"}})["config"].toObject()["targetTime"]==.35,"legacy cable controls");
    call(edit,{{"scenario","cables"},{"servos",Arr{servo}}},false);
}
} // namespace

int main(int argc, char **argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    QTemporaryDir settings;
    QCoreApplication::setOrganizationName("CGCS-AiRobotDrive");
    QCoreApplication::setApplicationName("AiRobotDrive");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settings.path());
    gt::ui::UiScale::instance().initialize();
    try {
        QTimer guard;
        QObject::connect(&guard, &QTimer::timeout, [] {
            for (auto *widget : QApplication::topLevelWidgets())
                if (auto *msg = qobject_cast<QMessageBox *>(widget); msg && msg->isVisible()) {
                    std::cerr << "Unexpected dialog: " << msg->text().toStdString() << std::endl;
                    std::_Exit(2);
                }
        });
        guard.start(100);
        MainWindow window;
        testWorkbench(window);
        std::cout << "AI robot workbench drive tests passed" << std::endl;
        std::_Exit(0);
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        std::_Exit(1);
    }
}
