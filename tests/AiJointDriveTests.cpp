// Run via tests/run_solid_modeling_integration_tests.py --source tests/AiJointDriveTests.cpp
#include "MainWindow.h"
#include "analysis/JointDriveTasks.h"
#include <cmath>
#include <algorithm>
#include <QProgressDialog>
#include <QMessageBox>
#include <QFile>
#include <QTimer>
#include "ai/AiNativeTools.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSettings>
#include <QTemporaryDir>

#include <array>
#include <cstdlib>
#include <iostream>
#include <vector>
#include <stdexcept>
#include <string>

namespace {

template <class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field)                                                                                 \
    struct Name {                                                                                                 \
        using type = Type;                                                                                        \
        friend type member(Name);                                                                                 \
    };                                                                                                            \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(Save, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(Route, QStringList (MainWindow::*)(const QString&, const QStringList&) const,
       MainWindow::aiGuidePacksForRequest)
ACCESS(Tasks, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
#undef ACCESS
int checks = 0;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

gt::ai::ToolResult tool(MainWindow& window, const QString& name, const QJsonObject& parameters = {}) {
    return (window.*member(Registry{})).execute({name, parameters});
}

std::string text(const gt::ai::ToolResult& result) {
    return (result.message + QStringLiteral(" ") +
            QString::fromUtf8(QJsonDocument(result.data).toJson(QJsonDocument::Compact)).left(4000))
        .toStdString();
}

using namespace gt::model;
using gt::math::Vector3;
GuiModel links(double z = 0., bool horizontal = false) {
    std::vector<GeneralizedNode> bodies(2);
    int id = 0;
    for (int i = 0; i < 2; ++i) {
        auto& body = bodies[i];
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

QJsonObject call(MainWindow& w, const QString& name, const QJsonObject& p = {}) {
    auto r = tool(w, name, p);
    if (!r.ok)
        std::cerr << text(r) << std::endl;
    check(r.ok, name.toStdString());
    return r.data;
}

const QString create = "analysis.create_dynamic_task", edit = "analysis.update_drives",
              read = "analysis.read_drives", post = "post.read_drive_results",
              optimize = "analysis.optimize_drives", run = "analysis.run_task";

// Optional end-to-end replay of the native SixStrut example. Always load a
// temporary copy. CGCS_LONG_DRIVE=1 enables all 18,000 time steps.
void sixStrut(MainWindow& window, const QString& dir) {
    auto path = dir + "/robot.cgcs";
    check(QFile::copy(qEnvironmentVariable("CGCS_SIX_STRUT"), path), "copy example");
    QString error;
    const bool loaded = window.loadProjectFromPath(path, &error);
    check(loaded, "load SixStrut " + error.toStdString());
    auto before = call(window, read, {{"taskId", 1}, {"atTime", .32}});
    auto original = call(window, post, {{"taskId", 1}});
    check(original["axisCount"] == 6 && original["completed"].toBool(), "read solved project");
    QJsonArray schedule;
    for (auto v : before["jointDrives"].toArray()) {
        auto row = v.toObject();
        check(row["active"].toBool() && row["axis"] == "translation" && row["mode"] == "ideal" &&
                  row["command"].toArray().at(1) == row["points"].toArray().at(2).toArray().at(1),
              "read prismatic actuator");
        schedule.append(
            QJsonObject{{"jointId", row["jointId"]}, {"axis", row["axis"]}, {"points", row["points"]}});
    }
    check(schedule.size() == 6, "six independent schedules");
    const bool full = qEnvironmentVariableIntValue("CGCS_LONG_DRIVE") != 0;
    auto created = call(window, create,
                        {{"analysisType", "driven"},
                         {"name", "AI 驱动复算 · 六杆跳跃翻滚"},
                         {"inheritDriveTaskId", 1},
                         {"jointDrives", schedule},
                         {"totalTime", full ? 1.8 : .002},
                         {"timeStep", .0001},
                         {"outputEveryNSteps", 20},
                         {"massModel", "consistent"},
                         {"linearSolver", "lu"},
                         {"dampingRatio", 0},
                         {"newmarkGamma", .5},
                         {"newmarkBeta", .25},
                         {"integrator", "newmark"}});
    int id = created["taskId"].toInt();
    auto& state = window.*member(Tasks{});
    const auto& o = state.tasks.back().dynamicOptions;
    check(id > 4 && o.robotDynamics["bodies"].toArray().size() == 12 &&
              o.robotDynamics["tensionOnly"].toArray().size() == 24 && o.frictionMu == .7 &&
              o.considerGroundContact,
          "inherit inertia, unilateral cables and ground");
    auto done = call(window, run, {{"taskId", id}});
    check(done["status"] == "completed", "agent completes the solver");
    auto info = call(window, post, {{"taskId", id}});
    check(info["axisCount"] == 6 && info["completed"].toBool(), "new six-axis results");
    if (!full)
        return;
    for (auto v : info["axes"].toArray()) {
        auto a = v.toObject();
        check(a["sampleCount"] == 901 && a["maxAbsPositionError"].toDouble() < 1.e-6,
              "ideal positions, 901 frames");
        auto old = original["axes"].toArray().at(a["jointId"].toInt() - 1).toObject();
        std::cout << "axis " << a["jointId"].toInt() << " peak force " << a["peakAbsEffort"].toDouble()
                  << " N, saved " << old["peakAbsEffort"].toDouble() << '\n';
        check(std::abs(a["peakAbsEffort"].toDouble() - old["peakAbsEffort"].toDouble()) < 1.e-4,
              "reproduce saved peak force");
        // Walk every returned page of the actual response, including the final sample.
        int offset = 0;
        double maxDeviation = 0.;
        while (offset < 901) {
            QJsonObject args{
                {"jointId", a["jointId"]}, {"axis", "translation"}, {"limit", 100}, {"offset", offset}};
            auto samples = [&](int task) {
                args["taskId"] = task;
                const auto response = tool(window, post, args);
                if (!response.ok)
                    throw std::runtime_error(text(response));
                return response.data["samples"].toArray();
            };
            const auto x = samples(1), y = samples(id);
            if (x.isEmpty() || x.size() != y.size())
                throw std::runtime_error("Mismatched history");
            for (int k = 0; k < x.size(); ++k) {
                const auto u = x.at(k).toArray(), v = y.at(k).toArray();
                if (u.size() != 7 || v.size() != 7)
                    throw std::runtime_error("Incomplete history");
                for (int col = 0; col < 7; ++col)
                    maxDeviation = std::max(maxDeviation, std::abs(u.at(col).toDouble() - v.at(col).toDouble()));
            }
            offset += int(x.size());
        }
        std::cout << "max absolute sample difference " << maxDeviation << '\n';
        check(offset == 901 && maxDeviation < 1.e-4, "seven columns match at every saved time");
    }
    if (const auto output = qEnvironmentVariable("CGCS_SIX_RESULT"); !output.isEmpty()) {
        check(!QFile::exists(output) && (window.*member(Save{}))(output), "save separate AI project");
        MainWindow reopened;
        check(reopened.loadProjectFromPath(output, &error), "reopen new project");
        auto restored = call(reopened, post, {{"taskId", id}});
        check(restored["completed"].toBool() && restored["axisCount"] == 6, "reopen six-axis solution");
    }
}

void testDrives() {
    MainWindow window;
    auto& model = window.*member(WindowModel{});
    auto& state = window.*member(Tasks{});
    const auto& registry = window.*member(Registry{});
    auto tools = registry.specs();
    std::cout << "Registered tools: " << tools.size() << '\n';
    for (bool responses : {false, true})
        check(gt::ai::nativeToolDefinitions(tools, responses).size() <= 128, "native tool budget");
    for (const QString& key : {read, create, edit, post, optimize, QString("analysis.get_driven_task"),
                               QString("analysis.update_driven_task"), QString("analysis.create_driven_task")}) {
        auto* spec = registry.find(key);
        check(spec && registry.promptText().contains(key), "text routing " + key.toStdString());
        auto definition = gt::ai::nativeToolDefinitions({*spec}, true).first().toObject();
        check(!definition["strict"].toBool(true) && definition["name"] == QString(key).replace(".", "__") &&
                  definition["parameters"].toObject()["properties"].toObject().size() > 0,
              "native routing " + key.toStdString());
    }
    check((window.*member(Route{}))("给机器人设置关节驱动", {}).contains("joint_drives"), "joint help routing");
    check((window.*member(Route{}))("收索跳跃", {}).contains("joint_drives"), "cable jump help routing");
    check(call(window, "guide.query", {{"query", "analysis__optimize_drives"}})["excerpt"].toString().contains(
              "budget"),
          "agent can retrieve installed drive guide");
    model = links(.25);
    auto joint = [](const QString& kind, QJsonArray ids) {
        return QJsonObject{{"type", kind}, {"subnodeIds", ids}};
    };
    auto guide = joint("prismatic", {1, 2, 4, 5, 3, 6, 7});
    guide["slidingStiffness"] = 200.;
    auto newJoint = call(window, "constraint.create_kinematic", {{"constraints", QJsonArray{guide}}});
    int j = newJoint["created"].toArray().first().toObject()["id"].toInt();
    auto list = call(window, read);
    check(list["total"] == 1 && list["defaultMode"] == "ideal", "model has a single ideal drive axis");
    const QJsonArray points{QJsonArray{0, 0}, QJsonArray{.05, .08}, QJsonArray{.1, 0}};
    QJsonObject slider{{"jointId", j}, {"axis", "translation"}, {"points", points}};
    QJsonObject settings{{"analysisType", "driven"}, {"timeStep", .001},
                         {"totalTime", .1},          {"outputEveryNSteps", 1},
                         {"linearSolver", "lu"},     {"considerSelfWeight", false},
                         {"dampingRatio", 0},        {"jointDrives", QJsonArray{slider}}};
    settings["maxAutomaticContactSubsteps"] = 185;
    auto created = call(window, create, settings);
    int id = created["taskId"].toInt();
    QJsonObject task{{"taskId", id}};
    auto axis = [&]() {
        return call(window, read, {{"taskId", id}, {"atTime", .025}, {"pointLimit", 2}})["jointDrives"]
            .toArray()
            .first()
            .toObject();
    };
    auto row = axis();
    check(call(window, read, task)["maxAutomaticContactSubsteps"] == 185, "contact subdivision settings");
    check(row["mode"] == "ideal" && !row.contains("limit") && row["active"].toBool() &&
              row["nextPointOffset"] == 2 && std::abs(row["command"].toArray().at(1).toDouble() - .04) < 1.e-10,
          "midpoint command in m");
    check(call(window, run, task)["hasResult"].toBool(), "solve slider");
    QJsonObject detail{{"taskId", id}, {"jointId", j}, {"axis", "translation"}, {"offset", 50}, {"limit", 1}};
    auto peak = call(window, post, detail);
    check(peak["total"] == 101 && peak["nextOffset"] == 51 && peak["columns"].toArray().size() == 7 &&
              std::abs(peak["samples"].toArray().first().toArray().at(2).toDouble() - .08) < 1.e-7,
          "actual saved position");
    QJsonObject patch{{"jointId", j}, {"axis", "translation"}};
    const auto prev = state.tasks.back().dynamicOptions.robotDynamics;
    auto noop = call(window, edit, {{"taskId", id}, {"jointDrives", QJsonArray{slider}}});
    check(!noop["needsSolve"].toBool(true) && state.tasks.back().hasResult, "no-op preserves solved frames");
    for (const auto& err :
         QJsonArray{QJsonObject{{"kp", 1}}, QJsonObject{{"axis", "rotation"}},
                    QJsonObject{{"points", QJsonArray{QJsonArray{0, 1}}}},
                    QJsonObject{{"points", QJsonArray{QJsonArray{0, 0}, QJsonArray{0, 2}}}},
                    QJsonObject{{"points", QJsonArray{QJsonArray{0, "0"}}}}, QJsonObject{{"mode", "velocity"}},
                    QJsonObject{{"angleUnit", "deg"}}, QJsonObject{{"limt", 2}}}) {
        auto a = patch;
        auto fields = err.toObject();
        for (auto it = fields.begin(); it != fields.end(); ++it)
            a[it.key()] = it.value();
        check(!tool(window, edit, {{"taskId", id}, {"jointDrives", QJsonArray{a}}}).ok &&
                  state.tasks.back().hasResult && prev == state.tasks.back().dynamicOptions.robotDynamics,
              "reject invalid edit without losing the solved task");
    }
    auto args = QJsonObject{{"taskId", id}, {"jointId", j},  {"axis", "translation"}, {"objective", "joint"},
                            {"goal", .04},  {"target", .05}, {"budget", 3},           {"apply", false}};
    auto best = call(window, optimize, args);
    check(best["scale"] == .5 && !best["changed"].toBool() && state.tasks.back().hasResult,
          "optimization preview");
    args["apply"] = true;
    best = call(window, optimize, args);
    check(best["changed"].toBool() && best["needsSolve"].toBool() && !tool(window, post, detail).ok &&
              std::abs(axis()["command"].toArray().at(1).toDouble() - .02) < 1.e-10,
          "apply optimum and invalidate saved frames");
    call(window, run, task);
    check(std::abs(call(window, post, detail)["samples"].toArray().first().toArray().at(2).toDouble() - .04) <
              1.e-7,
          "re-solve optimized drive");
    call(window, edit, {{"taskId", id}, {"useJointMotors", false}});
    call(window, edit, {{"taskId", id}, {"jointDrives", QJsonArray{slider}}});
    check(!axis()["active"].toBool() && !tool(window, run, task).ok, "editing a curve respects master switch");
    call(window, edit, {{"taskId", id}, {"useJointMotors", true}});
    for (QString mode : {"position", "velocity", "effort", "power"}) {
        auto m = patch;
        m["mode"] = mode;
        m["points"] = QJsonArray{QJsonArray{0, 0}, QJsonArray{.05, .4}};
        m["kp"] = 500;
        m["kd"] = 30;
        m["speed"] = 2.;
        m["limit"] = 16;
        m["power"] = 8.;
        m["limitsEnabled"] = true;
        m["lowerLimit"] = -.05;
        m["upperLimit"] = .05;
        m["limitStiffness"] = 200;
        m["limitDamping"] = 5;
        call(window, edit, {{"taskId", id}, {"jointDrives", QJsonArray{m}}});
        auto cmd = axis();
        int col = mode == "position" ? 1 : mode == "velocity" ? 2 : 3;
        check(cmd["mode"] == mode && cmd["limitsEnabled"].toBool() && cmd["limit"] == 16 &&
                  std::abs(cmd["command"].toArray().at(col).toDouble() - .2) < 1.e-10,
              "command column " + mode.toStdString());
        call(window, run, task);
        auto data = call(window, post, detail);
        check(data["completed"].toBool() && data["summary"].toObject()["mode"] == mode &&
                  data["summary"].toObject()["peakAbsEffort"].toDouble() <= 16.00001,
              "finite actuator response " + mode.toStdString());
    }
    // For schema, editing and unit coverage these joints deliberately share
    // the same two bodies. They must not be solved together.
    MainWindow mixed;
    auto& m = mixed.*member(WindowModel{});
    m = links();
    int cable = m.addElement("cable", 2, 6, 1, "Cable", 1000, .5);
    auto revolute = joint("revolute", {1, 2, 4, 5});
    for (const auto& bad :
         {joint("spherical", {1, 1, 4}), joint("spherical", {1, 0, 4}), joint("cylindrical", {1, 4, 5, 2})})
        check(!tool(mixed, "constraint.create_kinematic", {{"constraints", QJsonArray{revolute, bad}}}).ok &&
                  m.constraints().size() == 1,
              "invalid joint batch does not mutate model");
    auto ids = call(mixed, "constraint.create_kinematic",
                    {{"constraints", QJsonArray{joint("cylindrical", {1, 2, 4, 5}), revolute,
                                                joint("spherical", {1, 4})}}})["created"]
                   .toArray();
    const int cylinder = ids.at(0).toObject()["id"].toInt(), hinge = ids.at(1).toObject()["id"].toInt(),
              ball = ids.at(2).toObject()["id"].toInt();
    QJsonObject change{{"id", hinge}, {"rotationalStiffness", 77.}};
    check(
        !tool(mixed, "constraint.update", {{"constraints", QJsonArray{change, QJsonObject{{"id", 98765}}}}}).ok &&
            m.findConstraint(hinge)->stiffness.rotational == 0.,
        "invalid update batch rolls back");
    call(mixed, "constraint.update", {{"constraints", QJsonArray{change}}});
    check(m.findConstraint(hinge)->stiffness.rotational == 77., "edit passive stiffness");
    auto axes = call(mixed, read)["jointDrives"].toArray();
    check(axes.size() == 6 && cylinder != hinge && ball != hinge, "cylindrical, hinge and ball axes");
    QJsonArray commands;
    for (auto v : axes) {
        auto r = v.toObject();
        QJsonObject a{{"axis", r["axis"]}, {"jointId", r["jointId"]}, {"points", points}};
        if (r["axis"] != "translation") {
            a["angleUnit"] = "deg";
            a["points"] = QJsonArray{QJsonArray{0, 0}, QJsonArray{.1, 90}};
        }
        commands.append(a);
    }
    settings["jointDrives"] = commands;
    settings["cableDrives"] = QJsonArray{
        QJsonObject{{"elementId", cable}, {"timeDeltaTable", QJsonArray{QJsonArray{0, 0}, QJsonArray{.1, -.02}}}}};
    int mid = call(mixed, create, settings)["taskId"].toInt();
    call(mixed, edit,
         {{"taskId", mid},
          {"jointDrives", QJsonArray{QJsonObject{{"jointId", ball}, {"axis", "y"}, {"enabled", false}}}}});
    auto sampled = call(mixed, read, {{"taskId", mid}, {"atTime", .05}});
    check(sampled["counts"].toObject()["idealAxes"] == 5 &&
              std::abs(sampled["cableDrives"].toArray().first().toObject()["commandDeltaLength"].toDouble() +
                       .01) < 1.e-9,
          "preserve other axes and cable schedule");
    auto rot = call(mixed, read, {{"taskId", mid}, {"jointId", hinge}, {"atTime", .05}})["jointDrives"]
                   .toArray()
                   .first()
                   .toObject();
    check(std::abs(rot["command"].toArray().at(1).toDouble() - std::acos(-1.) / 4) < 1.e-9,
          "degree command converted to SI");
}
} // namespace

int main(int argc, char** argv) {
    std::cout << std::unitbuf;
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AiJointDrive"));
    QCoreApplication::setApplicationName(QStringLiteral("AiJointDrive"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();

    try {
        MainWindow window;
        QTimer guard;
        QObject::connect(&guard, &QTimer::timeout, []() {
            for (auto* w : QApplication::topLevelWidgets()) {
                if (auto* msg = qobject_cast<QMessageBox*>(w); msg && msg->isVisible()) {
                    std::cerr << "Unexpected dialog: " << msg->text().toStdString() << std::endl;
                    std::_Exit(2);
                }
            }
        });
        guard.start(100);
        if (qEnvironmentVariableIsSet("CGCS_SIX_STRUT"))
            sixStrut(window, settingsDirectory.path());
        testDrives();
        std::cout << "Passed " << checks << " checks." << std::endl;
    } catch (const std::exception& ex) {
        std::cout << "FAILED: " << ex.what() << std::endl;
        std::_Exit(1);
    }
    std::_Exit(0);
}
