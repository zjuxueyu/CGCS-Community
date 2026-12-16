// Run via tests/run_solid_modeling_integration_tests.py --source tests/AiDynamicAnalysisTests.cpp
#include "MainWindow.h"
#include "io/ProjectFileService.h"
#include "export/CalculationReportGenerator.h"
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

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(Route, QStringList (MainWindow::*)(const QString&, const QStringList&) const, MainWindow::aiGuidePacksForRequest)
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
    return (result.message + QStringLiteral(" ")
            + QString::fromUtf8(QJsonDocument(result.data).toJson(QJsonDocument::Compact)).left(4000))
        .toStdString();
}

void testHistory(MainWindow& window, const QString& temp) {
    auto& model = window.*member(WindowModel{});
    auto& state = window.*member(Tasks{});
    model.clear();
    model.addSingleNode("fixed", {}, 10);
    const int node = model.addSingleNode("free", {1,0,0}, 10);
    const int a = model.generalizedNodes()[0].subnodes[0].id;
    const int b = model.generalizedNodes()[1].subnodes[0].id;
    const int cable = model.addElement("cable", a, b, 1, "Cable", 10000, 1);
    model.addSupportConstraint("fixed", a, {true,true,true}, {});
    model.addSupportConstraint("guide", b, {false,true,true}, {});
    const int group = model.addLoadGroup("load");
    model.addPointLoad("pull", b, group, {100,0,0});

    const auto& registry = window.*member(Registry{});
    const QString create = "analysis.create_dynamic_task";
    const QString read = "post.read_dynamic_results";
    check(registry.contains(create) && registry.contains(read), "registered both dynamic tools");
    const auto* spec = registry.find(create);
    const auto native = gt::ai::nativeToolDefinitions({*spec}, true).first().toObject();
    check(native.value("name") == "analysis__create_dynamic_task"
          && native.value("parameters").toObject().value("properties").toObject().contains("groundMotions"),
          "native schema is available");
    check((window.*member(Route{}))(QStringLiteral("断索动力时程"), {}).contains("static_analysis"),
          "guide routing");
    auto call = [&](const QString& name, const QJsonObject& p) {
        auto r = tool(window,name,p);
        if (!r.ok) std::cerr << text(r) << std::endl;
        check(r.ok, name.toStdString());
        return r.data;
    };
    auto run = [&](int id) {
        auto r = call("analysis.run_task", {{"taskId",id}});
        check(r.value("status") == "completed" && r.value("hasResult").toBool(), "finished before tool returned");
        return r.value("resultSummary").toObject();
    };
    QJsonObject common{{"totalTime",0.01},{"timeStep",0.001},{"dampingRatio",0},
                       {"outputEveryNSteps",1},{"startFromCurrentState",true}};
    QJsonObject hit = common;
    hit.insert("analysisType","impact");
    QJsonObject velocity{{"nodeId",node},{"direction",QJsonArray{1,0,0}},{"speed",1}};
    hit.insert("velocityImpacts",QJsonArray{velocity});
    auto invalid = [&](QString key, QJsonValue value) {
        auto p = hit;
        p.insert(key,value);
        check(!tool(window,create,p).ok && state.tasks.empty(), "rejected without mutation: "+key.toStdString());
    };
    invalid("timeStep",0);
    invalid("totalTime",0.0001);
    invalid("totalTime",0.0095);
    invalid("timeStep","0.001");
    invalid("baseStaticTaskId",1);
    invalid("startFromCurrentState",false);
    invalid("dampingRatio",2);
    invalid("dampRatio",0.02);
    invalid("cableDrives",QJsonArray{});
    invalid("velocityImpacts",QJsonArray{});
    velocity.insert("direction",QJsonArray{0,0,0});
    invalid("velocityImpacts",QJsonArray{velocity});
    auto createId = [&](const QJsonObject& p) {return call(create,p).value("taskId").toInt();};
    const int hitId = createId(hit);
    check(!tool(window,read,{{"taskId",hitId}}).ok,"pending task has no results");
    auto summary = run(hitId);
    check(summary.value("completed").toBool() && summary.value("frameCount").toInt()==11
           && summary.value("peakDisplacement").toObject().value("magnitudeM").toDouble()>0.009,
           "impact produces expected motion");
    auto page = call(read,{{"taskId",hitId},{"subnodeId",b},{"limit",2}});
    auto first = page.value("samples").toArray().first().toObject();
    check(page.value("nextOffset").toInt()==2 && first.value("bodyVelocityMps").toArray().first().toDouble()==1,
          "velocity impulse and pagination");
    check(!tool(window,read,{{"taskId",hitId},{"subnodeId",9999}}).ok,"no fabricated result for missing node");
    auto previews = call("post.query_results",{}).value("tasks").toArray().first().toObject().value("previews").toArray();
    check(previews.contains("dynamic_envelope_displacement:total"),"dynamic envelope available");
    auto frame = call("post.summarize_result",{{"taskId",hitId},{"stepIndex",3},{"compact",true}});
    check(std::abs(frame.value("timeS").toDouble()-0.002)<1.e-10,"saved frame time");
    check(!tool(window,"post.summarize_result",{{"taskId",hitId},{"stepIndex",999}}).ok,
          "no fallback to final frame on invalid index");
    auto steps = call("post.read_result_steps",{{"taskId",hitId},{"stepIndices",QJsonArray{2}}}).value("steps").toArray();
    check(steps.size()==1 && steps.first().toObject().contains("timeS"),"step reader uses time units");

    QJsonObject quake = common;
    quake.insert("analysisType","seismic");
    QJsonObject motion{{"direction","x"},{"accelTable",QJsonArray{QJsonArray{0,1},QJsonArray{0,2}}}};
    quake.insert("groundMotions",QJsonArray{motion});
    check(!tool(window,create,quake).ok,"unordered earthquake table rejected");
    motion.insert("accelTable",QJsonArray{QJsonArray{0,1},QJsonArray{0.01,1}});
    quake.insert("groundMotions",QJsonArray{motion});
    const int quakeId = createId(quake);
    run(quakeId);
    page = call(read,{{"taskId",quakeId},{"subnodeId",b}});
    auto accel = page.value("samples").toArray().first().toObject().value("bodyAccelerationMps2").toArray();
    check(accel.size()==3 && std::abs(accel[0].toDouble()+1)<1.e-8,"nonzero first ground sample is retained");

    auto support = call(read,{{"taskId",quakeId},{"subnodeId",a}});
    auto fixed = support.value("samples").toArray().first().toObject().value("bodyAccelerationMps2").toArray();
    check(fixed.size()==3 && std::abs(fixed[0].toDouble())<1.e-10, "fixed relative acceleration at t=0 is zero");
    auto drive = common;
    drive.insert("analysisType","driven");
    drive.insert("cableDrives",QJsonArray{QJsonObject{{"elementId",cable},{"duration",0.01},{"deltaLength",-0.001}}});
    check(run(createId(drive)).value("peakDisplacement").toObject().value("magnitudeM").toDouble()>0,"rest length actuation");
    auto pulse = common;
    pulse.insert("analysisType","impact");
    pulse.insert("impactLoad",QJsonObject{{"loadGroupId",group},{"duration",0.01},{"shape","half_sine"}});
    check(run(createId(pulse)).value("peakDisplacement").toObject().value("magnitudeM").toDouble()>0,"load group pulse");
    QJsonArray factors{QJsonObject{{"loadGroupId",group},{"factor",1.5}}};
    const int staticId = call("analysis.create_static_task",{{"loadFactors",factors}}).value("taskId").toInt();
    run(staticId);
    auto cut = common;
    cut.remove("startFromCurrentState");
    cut.insert("baseStaticTaskId",staticId);
    cut.insert("analysisType","cable_rupture");
    cut.insert("cableRuptures",QJsonArray{QJsonObject{{"elementId",cable},{"ruptureTime",0.005}}});
    const int cutId = createId(cut);
    summary = run(cutId);
    check(summary.value("triggeredRuptures").toArray().size()==1,"manual rupture fired");
    page = call(read,{{"taskId",cutId},{"subnodeId",b}});
    auto samples = page.value("samples").toArray();
    check(std::abs(samples[4].toObject().value("displacementM").toArray()[0].toDouble())<1.e-8
          && samples.last().toObject().value("displacementM").toArray()[0].toDouble()>1.e-5,
          "1.5x static load remains balanced until cable rupture");
    check(std::abs(summary.value("peakAbsLineForce").toObject().value("signedForceN").toDouble()-150)<1.e-3,
          "static preload multiplied exactly once and read as 150 N");
    const auto exportReport = [&](const QString& suffix) {
        const QString dir = qEnvironmentVariable("CGCS_TEST_REPORT_DIR", temp);
        gt::exporting::CalculationReportInput input;
        input.model = &model;
        input.analysisTasks = &state;
        gt::exporting::CalculationReportConfig config;
        config.includeDynamicAnalysis = true;
        config.selectedDynamicTaskIds = {hitId,cutId};
        config.includeOverview = config.includeModelInfo = config.includeLoads = false;
        config.includeDesignCodeCheck = config.includeConclusion = config.include3DFigures = false;
        config.includeStaticAnalysis = false;
        QString reportError;
        check(gt::exporting::CalculationReportGenerator::generate(
                  dir + "/ai-test-" + suffix + ".docx",input,config,{},{},&reportError),
              "export dynamic report " + suffix.toStdString());
    };
    exportReport("live");
    gt::io::ProjectWorkspace workspace;
    workspace.modellingModel = model;
    workspace.analysisTaskState = state;
    const auto file = temp + "/roundtrip.cgcs";
    QString error;
    check(gt::io::ProjectFileService::saveProjectWorkspace(file,workspace,&error),"save workspace");
    gt::io::ProjectWorkspace loaded;
    check(gt::io::ProjectFileService::loadProjectWorkspace(file,loaded,&error),"reload workspace");
    state = std::move(loaded.analysisTaskState);
    page = call(read,{{"taskId",cutId},{"subnodeId",b}});
    check(page.value("triggeredRuptures").toArray().size()==1 && page.value("completed").toBool()
          && page.value("frameCount").toInt()==11 && !page.value("kinematicsAvailable").toBool()
          && !page.value("samples").toArray().first().toObject().contains("bodyVelocityMps"),
          "saved history retains rupture metadata without inventing velocity");
    const auto& live = workspace.analysisTaskState.tasks.back().staticResult;
    const auto& reopened = state.tasks.back().staticResult;
    std::cout << "reference X (live,loaded) " << live.referenceModel.findSubnode(b)->preciseLocalCoord.x()
              << ", " << reopened.referenceModel.findSubnode(b)->preciseLocalCoord.x()
              << " first frame X " << reopened.steps.front().formFindingResult.solvedSubnodeCoords.at(b).x()
              << " peak m (live,loaded) " << summary.value("peakDisplacement").toObject().value("magnitudeM").toDouble()
              << ", " << page.value("peakDisplacement").toObject().value("magnitudeM").toDouble() << std::endl;
    check(std::abs(page.value("peakDisplacement").toObject().value("magnitudeM").toDouble()
                   -summary.value("peakDisplacement").toObject().value("magnitudeM").toDouble()) < 1.e-10,
          "static deformation must not enter dynamic displacement on reload");
    check(!state.tasks.back().resultModel.findElement(cable) && reopened.referenceModel.findElement(cable),
          "reloaded final model hides ruptured cable and reference retains it");
    QFile saved(file);
    check(saved.open(QIODevice::ReadOnly), "open compressed project for legacy fixture");
    auto root = QJsonDocument::fromJson(qUncompress(saved.readAll().mid(8))).object();
    auto analysis = root.value("analysis").toObject();
    auto tasks = analysis.value("tasks").toArray();
    auto oldTask = tasks.last().toObject();
    auto carrier = oldTask.value("staticResult").toObject();
    check(carrier.contains("referenceModel"), "reference preserved in project");
    carrier.remove("referenceModel");
    oldTask.insert("staticResult", carrier);
    oldTask.remove("dynamicResult");
    tasks.replace(tasks.size()-1,oldTask);
    analysis.insert("tasks",tasks);
    root.insert("analysis",analysis);
    gt::io::ProjectWorkspace legacy;
    check(gt::io::ProjectFileService::loadProjectWorkspaceObject(root, legacy, &error), "load legacy history");
    const auto& oldHistory = legacy.analysisTaskState.tasks.back();
    check(std::abs(oldHistory.staticResult.referenceModel.findSubnode(b)->preciseLocalCoord.x()
                  -live.referenceModel.findSubnode(b)->preciseLocalCoord.x())<1.e-10,
          "legacy equilibrium origin recovered from t=0");
    exportReport("reloaded");
    state.tasks.back().runtimeStatus = "failed";
    check(!call(read,{{"taskId",cutId}}).value("completed").toBool(),"partial result clearly identified");
    const auto diag = call("diagnose.solve_failure",{{"taskId",cutId}});
    check(!diag.value("completed").toBool() && diag.value("warnings").toArray().size()>0,
          "stored warnings available to diagnostics");
    exportReport("partial");
    auto autoCut = cut;
    autoCut.insert("ruptureStressMPa",0.01);
    auto autoSummary = run(createId(autoCut));
    check(autoSummary.value("triggeredRuptures").toArray().size()==1,
          "stress release and later manual event do not double count");
    auto invalidTask = gt::analysis::makeDynamicTask(gt::analysis::nextTaskId(state));
    invalidTask.dynamicOptions.analysisType = "impact";
    state.tasks.push_back(invalidTask);
    check(tool(window,"analysis.run_task",{{"taskId",invalidTask.id}}).data.value("errorCode")=="dynamic_launch_failed",
          "invalid existing task returns an error without modal dialogs");
    auto lengthy = hit;
    lengthy.insert("totalTime",100.0);
    lengthy.insert("outputEveryNSteps",100);
    const int lengthyId = createId(lengthy);
    QTimer::singleShot(5, []() {
        for (QWidget* widget : QApplication::topLevelWidgets()) {
            if (auto* progress = qobject_cast<QProgressDialog*>(widget); progress && progress->isVisible())
                progress->close();
        }
    });
    const auto cancelled = tool(window,"analysis.run_task",{{"taskId",lengthyId}});
    check(!cancelled.ok && cancelled.data.value("errorCode")=="cancelled"
          && !state.tasks.back().hasResult,"cancelled solver does not publish a completed result");
}
} // namespace

int main(int argc, char** argv) {
    std::cout << std::unitbuf;
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AiDynamicAnalysis"));
    QCoreApplication::setApplicationName(QStringLiteral("AiDynamicAnalysis"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();

    try {
        MainWindow window;
        QTimer guard;
        QObject::connect(&guard,&QTimer::timeout,[](){
            for (auto* w : QApplication::topLevelWidgets()) {
                if (auto* msg = qobject_cast<QMessageBox*>(w); msg && msg->isVisible()) {
                    std::cerr << "Unexpected dialog: " << msg->text().toStdString() << std::endl;
                    std::_Exit(2);
                }
            }
        });
        guard.start(100);
        testHistory(window, settingsDirectory.path());
        std::cout << "Passed " << checks << " checks." << std::endl;
    } catch (const std::exception& ex) {
        std::cout << "FAILED: " << ex.what() << std::endl;
        std::_Exit(1);
    }
    std::_Exit(0);
}
