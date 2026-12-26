// Run with tests/run_solid_modeling_integration_tests.py --source tests/AiStaticDriveTests.cpp
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "analysis/FormFindingModelBuilder.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QMessageBox>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>
#include <cmath>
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
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(Tasks, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
#undef ACCESS

using Obj = QJsonObject;
using Arr = QJsonArray;
const QString create = "analysis.create_driven_task";
const QString read = "analysis.get_driven_task";
const QString update = "analysis.update_driven_task";

void check(bool ok, const char *reason) {
    if (!ok)
        throw std::runtime_error(reason);
}

struct Tools {
    gt::ai::ToolRegistry &registry;
    Obj call(const QString &name, const Obj &args, bool expected = true) const {
        const auto result = registry.execute({name, args});
        if (result.ok != expected) {
            std::cerr << name.toStdString() << " " << QJsonDocument(args).toJson(QJsonDocument::Compact).toStdString()
                      << " returned " << result.message.toStdString() << std::endl;
            throw std::runtime_error("Unexpected tool result");
        }
        return result.data;
    }
};

void jointTasks(MainWindow &window, bool rotating) {
    Tools tools{window.*member(Registry{})};
    for (const auto &name : {create, read, update})
        check(tools.registry.contains(name), "Missing driven tool");
    const auto native = gt::ai::nativeToolDefinitions({*tools.registry.find(create)}, true).first().toObject();
    const auto fields = native["parameters"].toObject()["properties"].toObject();
    check(fields.contains("drivenJointRanges") && fields.contains("drivenSupportRanges") &&
          fields.contains("drivenElementRanges") && fields.contains("drivenInflationRanges"), "Native schema");

    auto &model = window.*member(WindowModel{});
    auto &tasks = (window.*member(Tasks{})).tasks;
    std::vector<gt::model::GeneralizedNode> bodies(2);
    int subnode = 0;
    for (int i = 0; i < 2; ++i) {
        auto &body = bodies[i];
        body.kind = "Rigid body";
        body.id = i + 1;
        body.name = i ? "Slider" : "Frame";
        for (int j = 0; j < 3 + i; ++j) {
            gt::model::Subnode p;
            p.id = ++subnode;
            p.name = QString::number(p.id);
            const double z = (rotating ? 0. : i * .25) + j % 2;
            p.preciseLocalCoord = gt::math::Vector3(j / 2, 0., z);
            p.localCoord = QVector3D(j / 2, 0., z);
            body.subnodes.push_back(p);
        }
    }
    model.replaceData(bodies, {}, {}, {}, {}, {}, {});
    int support = model.addSupportConstraint("Base", 1, {true, true, true}, {}, {true, true, true});
    if (rotating) {
        const int hinge = model.addRevoluteConstraint("Hinge", {1, 2, 4, 5});
        const auto passive = gt::analysis::FormFindingModelBuilder::build(model);
        check(passive.bodyRecords.at(0).solverType == 2 && passive.bodyRecords.at(1).solverType == 2,
              "An undriven axial body still uses the reduced model");
        gt::analysis::FormFindingOptions prescribed;
        prescribed.transientJointDriveConstraints.push_back({hinge, "revolute", "angle", 0.});
        const auto driven = gt::analysis::FormFindingModelBuilder::build(model, prescribed);
        check(driven.bodyRecords.at(0).solverType == 3 && driven.bodyRecords.at(1).solverType == 3,
              "The active zero-stiffness hinge retains both orientations even at the initial step");
        const Obj rotation{{"constraintId", hinge}, {"unit", "deg"}, {"endValue", -30}};
        const auto angle = tools.call(create, {{"driverMode", "joint"}, {"drivenJointRanges", Arr{rotation}},
                                                {"autoResidualTolerance", false}, {"residualTolerance", 1.e-9}});
        const auto converted = angle["drivenJointRanges"].toArray().first().toObject();
        check(converted["unit"] == "rad" && std::abs(converted["endValue"].toDouble() + std::acos(-1.) / 6.) < 1.e-12,
              "Degrees converted to radians");
        const auto reread = tools.call(update, {{"taskId", angle["taskId"]}, {"stepTolerance", 1.e-8}});
        check(reread["drivenJointRanges"] == angle["drivenJointRanges"], "Angle conversion applied exactly once");
        tools.call("analysis.run_task", {{"taskId", angle["taskId"]}});
        check(tasks.at(0).hasResult && tasks.at(0).drivenResult.completedStepCount == 5, "Real hinge solve");
        const auto &last = tasks.at(0).drivenResult.steps.back();
        const auto &point = last.formFindingResult.solvedSubnodeCoords.at(6);
        check(std::abs(point.x() - std::sqrt(.75)) < 1.e-5 && std::abs(point.y() + .5) < 1.e-5,
              "Hinge should rotate -30 degrees about +Z");
        return;
    }
    int slider = model.addPrismaticConstraint("Slider", {1, 2, 4, 5, 3, 6, 7});
    const Obj range{{"constraintId", slider}, {"unit", "m"}, {"endValue", .02}, {"endStep", 3}};
    Obj args{{"driverMode", "joint"}, {"drivenJointRanges", Arr{range}}, {"maxIterations", 500},
             {"autoResidualTolerance", false}, {"residualTolerance", 1.e-9}};
    const auto made = tools.call(create, args);
    const int id = made["taskId"].toInt();
    check(id > 0 && made["stepCount"] == 3 && tasks.size() == 1, "Joint task and inferred steps");
    const Obj taskId{{"taskId", id}};
    const auto info = tools.call(read, taskId);
    const auto row = info["drivenJointRanges"].toArray().first().toObject();
    check(row["coordinate"] == "translation" && row["jointType"] == "prismatic" && row["endValue"] == .02,
          "Prismatic joint lookup");
    tools.call("analysis.run_task", taskId);
    check(tasks.at(0).hasResult && tasks.at(0).drivenResult.completedStepCount == 3, "Real joint solve");
    const auto &last = tasks.at(0).drivenResult.steps.back();
    check(std::abs(last.formFindingResult.solvedSubnodeCoords.at(4).z() - .27) < 1.e-5,
          "Slider should move 20 mm");
    tools.call(update, {{"taskId", id}, {"stepCount", 2}}, false);
    tools.call(update, {{"taskId", id}, {"airDriveMode", "pressure"}}, false);
    tools.call(update, {{"taskId", id}, {"lambdaFactor", .5}}, false);
    tools.call(update, {{"taskId", id}, {"driverMode", "air"}}, false);
    tools.call(update, {{"taskId", id}, {"frictionMode", "enabled"}}, false);
    tools.call(update, {{"taskId", id}, {"drivenJointRanges", Arr{range, range}}}, false);
    tools.call(update, {{"taskId", id}, {"drivenJointRanges", Arr{Obj{{"constraintId", support}, {"endValue", 1.}}}}}, false);
    tools.call(update, {{"taskId", id}, {"drivenJointRanges", Arr{Obj{{"constraintId", slider}, {"unit", "deg"}, {"endValue", 1.}}}}}, false);
    tools.call(update, {{"taskId", id}, {"activeLoadGroupIds", Arr{123456}}}, false);
    tools.call(read, {{"taskId", 99999}}, false);
    check(tasks.at(0).hasResult && tasks.size() == 1, "Rejected edits preserved results");
    check(tools.call(update, {{"taskId", id}, {"stepCount", 3}})["hasResult"].toBool(),
          "Unchanged settings preserve results");
    const auto edited = tools.call(update, {{"taskId", id}, {"name", "Edited"}, {"considerGroundContact", true}});
    check(edited["drivenJointRanges"] == info["drivenJointRanges"] && edited["maxIterations"] == 500 &&
          edited["considerGroundContact"].toBool() && !edited["hasResult"].toBool() &&
          tasks.at(0).drivenResult.steps.empty() && tasks.size() == 1, "Partial edit resets stale results only");
}

void lineAndChamberTasks(MainWindow &window) {
    Tools tools{window.*member(Registry{})};
    auto &model = window.*member(WindowModel{});
    model.clear();
    for (const QVector3D &p : {QVector3D(), QVector3D(1, 0, 0), QVector3D(0, 1, 0), QVector3D(0, 0, 1)})
        model.addSingleNode("Point", p, 1);
    const int guide = model.addSupportConstraint("Support", 1, {true, false, false}, {});
    const int cable = model.addElement("Cable", 1, 2, 1, "Cable", 100., 1.);
    const Obj range{{"elementId", cable}, {"endDelta", -.02}};
    const auto line = tools.call(create, {{"drivenElementRanges", Arr{range}}});
    check(line["driverMode"] == "line" && line["stepCount"] == 5, "Legacy line defaults");
    const int id = line["taskId"].toInt();
    tools.call(update, {{"taskId", id}, {"drivenElementRanges", Arr{Obj{{"elementId", cable}, {"endDelta", -1.}}}}}, false);
    const Obj support{{"constraintId", guide}, {"displacement", Arr{.1, 0., 0.}}};
    const auto changed = tools.call(update, {{"taskId", id}, {"driverMode", "support"}, {"drivenSupportRanges", Arr{support}}});
    check(changed["driverMode"] == "support" && !changed.contains("drivenElementRanges"), "Switch to support");
    tools.call(update, {{"taskId", id}, {"drivenSupportRanges", Arr{Obj{{"constraintId", guide},
                                                                         {"displacement", Arr{0., 0., 0.}}}}}});
    tools.call(update, {{"taskId", id}, {"drivenSupportRanges", Arr{Obj{{"constraintId", guide},
                                                                         {"displacement", Arr{0., .1, 0.}}}}}}, false);
    int seed = 0;
    for (const auto &triangle : std::vector<std::vector<int>>{{1, 3, 2}, {1, 2, 4}, {1, 4, 3}, {2, 3, 4}}) {
        seed = model.addMembraneElement("Face", triangle, 1, 1000., 0., .3, {0.,0.,0.}, 0., 1000., 1., 0.);
        check(seed > 0, "Tetrahedron face");
    }
    const Obj gas{{"targetGasChamberSeedElementId", seed}, {"pressureUnit", "kPa"}, {"endGaugePressure", 2.5}};
    const auto air = tools.call(create, {{"driverMode", "air"}, {"airDriveMode", "pressure"}, {"drivenInflationRanges", Arr{gas}}});
    const auto chamber = air["drivenInflationRanges"].toArray().first().toObject();
    check(chamber["endGaugePressure"] == 2500. && chamber["targetMembraneElementCount"] == 4 &&
          std::abs(chamber["currentVolume"].toDouble() - 1. / 6.) < 1.e-9, "Connected chamber and kPa");
    const int airId = air["taskId"].toInt();
    tools.call(update, {{"taskId", airId}, {"drivenInflationRanges", Arr{gas, gas}}}, false);
    const auto edited = tools.call(update, {{"taskId", airId}, {"stepCount", 8}});
    const auto preserved = edited["drivenInflationRanges"].toArray().first().toObject();
    check(preserved["endGaugePressure"] == 2500. && preserved["targetMembraneElementIds"].toArray().size() == 4,
          "Chamber preserved on partial edit");
    tools.call(update, {{"taskId", airId}, {"airDriveMode", "volume_delta"}}, false);
    const auto volume = tools.call(update, {{"taskId", airId}, {"airDriveMode", "volume_delta"},
                                             {"drivenInflationRanges", Arr{Obj{{"targetGasChamberSeedElementId", seed},
                                                                                {"endVolumeDelta", .01}}}}});
    check(volume["drivenInflationRanges"].toArray().first().toObject()["endVolumeDelta"] == .01, "Volume drive");
}
} // namespace

int main(int argc, char **argv) {
    QApplication app(argc, argv);
    QTemporaryDir settings;
    QCoreApplication::setOrganizationName("CGCS-AiStaticDrive");
    QCoreApplication::setApplicationName("AiStaticDrive");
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
        lineAndChamberTasks(window);
        (window.*member(Tasks{})).tasks.clear();
        jointTasks(window, false);
        MainWindow hingeWindow;
        jointTasks(hingeWindow, true);
        std::cout << "AI static drive tests passed" << std::endl;
        std::_Exit(0);
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        std::_Exit(1);
    }
}
