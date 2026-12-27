// Run with tests/run_solid_modeling_integration_tests.py --source tests/AiAssetToolsTests.cpp.
// Optional CGCS_TEST_PROJECT points to the unmodified Rebound-8kg.cgcs demonstration.
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "ai/AiNativeRouting.h"
#include <QSet>
#include "ui/UiScale.h"

#include <QApplication>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QMessageBox>
#include <QSettings>
#include <QStandardPaths>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>
#include <iostream>
#include <cstdlib>

namespace {
using Obj = QJsonObject;
using Arr = QJsonArray;
using Registry = gt::ai::ToolRegistry;
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
using SolidAgent = gt::ai::SolidModelingAgent;
ACCESS(Prompt, QString (SolidAgent::*)(bool) const, SolidAgent::systemPrompt)
ACCESS(Tools, Registry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(Tasks, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
ACCESS(Workbench, gt::geometry::GeometryWorkbench* MainWindow::*, MainWindow::geometryWorkbench_)
ACCESS(Save, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
ACCESS(Undo, bool (MainWindow::*)(), MainWindow::undoModellingStep)
ACCESS(Route, QStringList (MainWindow::*)(const QString&, const QStringList&) const, MainWindow::aiGuidePacksForRequest)
#undef ACCESS

int checks = 0;
void check(bool ok, const char* what) {
    ++checks;
    if (!ok) {
        std::cerr << "FAIL " << checks << " " << what << std::endl;
        std::_Exit(7);
    }
}
Obj call(Registry& registry, const QString& name, const Obj& args = {}) {
    const auto r = registry.execute({name, args});
    if (!r.ok) std::cerr << name.toStdString() << " " << r.message.toStdString() << std::endl;
    check(r.ok, "tool execution");
    return r.data;
}
Obj first(const Obj& response) { return response["items"].toArray().first().toObject(); }

void checkNativeDefinitions(const Registry& registry) {
    const auto specs=registry.specs();
    for (bool responses:{false,true}) {
        const auto definitions=gt::ai::nativeToolDefinitions(specs,responses);
        std::cout << (responses?"Responses":"Chat") << " native " << definitions.size()
                  << " registered " << specs.size() << std::endl;
        check(definitions.size()<=128,"native tools limit");
        QSet<QString> names;
        Obj templates;
        for (const auto& raw:definitions) {
            const auto item=responses?raw.toObject():raw.toObject()["function"].toObject();
            const auto name=item["name"].toString();
            check(!name.isEmpty() && !names.contains(name),"unique native function name");
            names.insert(name);
            if (name=="template__create") {
                templates=item["parameters"].toObject()["properties"].toObject();
                check(!templates.isEmpty() && (!responses || item["strict"]==false),"optional template alternatives");
            }
        }
        const Obj args{{"name","Example"}};
        QString error;
        for (const auto& spec:specs) {
            if (names.contains(gt::ai::wireToolName(spec.name))) continue;
            check(spec.name.startsWith("template.create_"),"every ungrouped tool is sent by original name");
            const auto suffix=spec.name.mid(gt::ai::templatePrefix.size());
            auto schema=templates[suffix].toObject();
            check(schema.take("description").toString().contains(spec.name) &&
                  schema==gt::ai::nativeToolDefinitions({spec},true).first().toObject()["parameters"].toObject(),
                  "grouped template preserves tool name and full schema");
            const auto call=gt::ai::unpackNativeCall("template__create",{{suffix,args}},error);
            check(error.isEmpty() && call.tool==spec.name && call.parameters==args,"unpack original template parameters");
            const auto direct=gt::ai::unpackNativeCall(spec.name,args,error);
            check(error.isEmpty() && direct.tool==spec.name && direct.parameters==args,"original tool remains callable");
        }
        for (const Obj& bad:{Obj{},Obj{{"space_frame",1}},Obj{{"space_frame",Obj{}},{"cable_net",Obj{}}}}) {
            error.clear();
            gt::ai::unpackNativeCall("template__create",bad,error);
            check(!error.isEmpty(),"invalid grouped call is not executed");
        }
    }
}

void replay(MainWindow& w, Registry& tools, Registry& geometry, const QString& path) {
    QString error;
    check(w.loadProjectFromPath(path,&error), "load example");
    QApplication::processEvents();
    auto& tasks = (w.*member(Tasks{})).tasks;
    const auto frames = [&] { return tasks.empty() ? 0 : int(tasks.front().staticResult.steps.size()); };
    check(frames() == 2101, "original frames");
    const int id = tasks.front().id;
    const Obj task{{"taskId",id}};
    const auto contact = call(geometry,"analysis.read_contact_settings",task);
    check(contact["rigidBodyContact"].toBool() && contact["hasResult"].toBool(), "solved impact task");
    check(call(tools,"query.assets",{{"kind","body"}})["total"] == 13, "robot and block");
    check(call(tools,"query.assets",{{"kind","cable"}})["total"] == 24, "cables");
    const auto cables = call(tools,"model.set_assets",{{"kind","cable"},{"all",true},{"diameter",.004},{"color","#45b6ae"}});
    check(cables["total"] == 24 && first(cables)["diameter"] == .004 && frames() == 2101, "batch cable appearance");
    const Obj find{{"bodyIds",Arr{13}}};
    const auto original = first(call(tools,"query.assets",find));
    const auto color = original["color"] == "#ab12cd" ? "#123456" : "#ab12cd";
    check(!tools.execute({"model.set_assets",{{"bodyIds",Arr{13,98765}},{"color",color}}}).ok
          && first(call(tools,"query.assets",find)) == original, "atomic batch");
    check(call(tools,"model.set_assets",{{"bodyIds",Arr{13}},{"color",color}})["changed"] == 1
          && first(call(geometry,"query.assets",find))["color"] == color && frames() == 2101, "appearance keeps frames");
    check((w.*member(Undo{}))() && first(call(tools,"query.assets",find)) == original && frames() == 2101, "undo");
    const auto section = call(tools,"geometry.read_turned_part",{{"bodyId",1}});
    check(section["objectId"].toInt() > 0 && section["profileMm"].toArray().size() >= 3 && frames() == 2101,
          "recover legacy part without invalidating results");
    call(tools,"post.show_result",{{"taskId",id},{"previewKind","static_animation"}});
    QApplication::processEvents();
    const auto state = call(tools,"view.animation",{{"frame",450},{"playing",false},{"result","appearance"},{"speed",1}});
    check(state["frame"] == 450 && state["result"] == "appearance" && !state["playing"].toBool(), "seek original color");
    check(call(tools,"view.export")["canExportMp4"].toBool(), "video available");
    QTemporaryDir dir;
    const auto capture = [&](const QString& name) {
        const auto image=dir.filePath(name);
        call(tools,"view.export",{{"path",image},{"width",640},{"height",360}});
        return QImage(image);
    };
    call(tools,"view.animation",{{"curve","off"}});
    const auto clean=capture("clean.png");
    const auto overlay=call(tools,"view.animation",{{"curve","overview"}})["curveState"].toObject();
    check(overlay["visible"].toBool() && overlay["frame"]==450 && overlay["sampleValid"].toBool(),
          "dynamic overview at the paused frame");
    const auto chart=capture("overview.png");
    check(!clean.isNull() && !chart.isNull() && chart!=clean,"PNG includes the same curve as the animation");
    const auto video = dir.filePath("replay.mp4");
    call(tools,"view.export",{{"path",video},{"fps",2},{"width",480},{"height",270}});
    QFile movie(video);
    check(movie.open(QIODevice::ReadOnly) && movie.read(16).contains("ftyp")
          && movie.size() > 1024 && call(tools,"view.animation")["frame"] == 450, "MP4 export and playback restoration");
    check(call(tools,"view.animation")["curveState"]==overlay, "MP4 restores the current curve point");
    check(!call(tools,"view.animation",{{"curve","off"}})["curveState"].toObject()["visible"].toBool(),
          "hide dynamic curve without an extra dialog");
    check(!call(tools,"analysis.update_contact_settings",
                {{"taskId",id},{"contactStiffness",contact["contactStiffness"]}})["changed"].toBool()
          && frames() == 2101, "unchanged physics keeps frames");
    const auto next = call(geometry,"analysis.update_contact_settings",
                           {{"taskId",id},{"contactStiffness",contact["contactStiffness"].toDouble()+100}});
    check(next["changed"].toBool() && next["needsSolve"].toBool() && frames() == 0, "changed physics invalidates results");
    check(call(tools,"analysis.read_contact_settings",task)["contactStiffness"] == next["contactStiffness"],
          "task changes shared");
}
} // namespace

int main(int argc, char** argv) {
    QStandardPaths::setTestModeEnabled(true);
    QSurfaceFormat fmt;
    fmt.setRenderableType(QSurfaceFormat::OpenGL);
    fmt.setProfile(QSurfaceFormat::CompatibilityProfile);
    fmt.setVersion(2,1);
    fmt.setDepthBufferSize(24);
    fmt.setStencilBufferSize(8);
    QSurfaceFormat::setDefaultFormat(fmt);
    QApplication app(argc,argv);
    QTemporaryDir dir;
    check(dir.isValid(), "temporary directory");
    app.setApplicationName("CGCS-AssetToolsTests");
    app.setOrganizationName("CGCS-Tests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
    app.setStyle("Fusion");
    gt::ui::UiScale::instance().initialize(app.primaryScreen());
    app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());
    QTimer guard;
    QObject::connect(&guard,&QTimer::timeout,[] {
        if (auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
            std::cerr << box->text().toStdString() << std::endl;
            check(false,"unexpected dialog");
        }
    });
    guard.start(100);
    MainWindow w;
    w.setAttribute(Qt::WA_ShowWithoutActivating);
    w.resize(1500,930);
    w.move(-12000,-12000);
    w.show();
    w.move(-12000,-12000);
    app.processEvents();
    auto& tools = w.*member(Tools{});
    auto* agent = (w.*member(Workbench{}))->aiAgent();
    auto& geometry = agent->tools();
    const auto prompt = (agent->*member(Prompt{}))(true);
    check(prompt.contains("model.set_assets") && prompt.contains("analysis.update_contact_settings")
          && prompt.contains("view.render_settings") && !prompt.contains("{{STRUCTURE_TOOLS}}"), "shared agent prompt");
    checkNativeDefinitions(tools);
    checkNativeDefinitions(geometry);
    for (const QString key : {"query.assets","model.set_assets","geometry.read_turned_part","geometry.set_turned_part",
                              "view.display_settings","view.render_settings","view.export","ground.get","ground.set",
                              "analysis.read_contact_settings","analysis.update_contact_settings"}) {
        const auto* spec = tools.find(key);
        check(spec && geometry.find(key) && geometry.find(key)->parametersSchema == spec->parametersSchema, "shared schema");
        const auto native = gt::ai::nativeToolDefinitions({*spec},true).first().toObject();
        check(!native["strict"].toBool(true) && native["name"] == QString(key).replace(".","__"), "native routing");
    }
    const auto route = (w.*member(Route{}))("调整碰撞外形和展示模式材质",{});
    check(route.contains("modelling") && route.contains("joint_drives"), "guide routing");
    const auto fixture = qEnvironmentVariable("CGCS_TEST_PROJECT");
    if (!fixture.isEmpty()) replay(w,tools,geometry,fixture);
    auto part = call(geometry,"geometry.set_turned_part",{{"action","create"},{"preset","bushing"},
                    {"axis",Arr{1,0,0}},{"origin",Arr{2,0,0}},{"name","AI-test-part"}});
    const int id = part["bodyId"].toInt(), object = part["objectId"].toInt();
    check(id > 0 && object > 0, "automatically linked");
    const Obj byId{{"bodyIds",Arr{id}}};
    auto info = first(call(tools,"query.assets",{{"selectedOnly",true}}));
    check(info["bodyId"] == id && info["objectId"] == object, "selection and ID mapping");
    auto style = call(geometry,"model.set_assets",{{"selectedOnly",true},{"material","steel"},{"color","#4080FF"},
                                                    {"metalness",0.7},{"roughness",0.24}});
    check(!style["physicsChanged"].toBool(true) && first(style)["density"] == info["density"], "visual material only");
    check(!tools.execute({"model.set_assets",{{"kind","body"},{"density",20}}}).ok, "requires explicit target");
    check(!tools.execute({"model.set_assets",{{"bodyIds",Arr{id}},{"color","#bad"},
                                          {"collision",Obj{{"shape","box"}}}}}).ok, "invalid color");
    for (const Obj proxy : {Obj{{"shape","sphere"},{"radius",.12}},Obj{{"shape","disabled"}},Obj{{"shape","automatic"}}}) {
        call(geometry,"model.set_assets",{{"nameContains","AI-test-part"},{"collision",proxy}});
        check(first(call(tools,"query.assets",byId))["collision"] == proxy, "name lookup and collision proxy");
    }
    const Obj box{{"shape","box"},{"size",Arr{0.2,0.1,0.1}}};
    const auto physics = call(tools,"model.set_assets",{{"objectIds",Arr{object}},{"collision",box},{"density",2720}});
    check(physics["physicsChanged"].toBool() && first(physics)["collision"] == box, "box dimensions in m");
    check(!tools.execute({"model.set_assets",{{"bodyIds",Arr{id}},{"collision",Obj{{"shape","sphere"},{"radius",-1}}}}}).ok,
          "reject negative radius");
    auto profile = call(tools,"geometry.read_turned_part",{{"bodyId",id}})["profileMm"].toArray();
    check(profile.size() >= 3, "read closed profile");
    for (int i=0; i<profile.size(); ++i) {
        auto point = profile.at(i).toArray();
        point[0] = point[0].toDouble()*1.1;
        profile[i] = point;
    }
    const auto edited = call(tools,"geometry.set_turned_part",{{"action","update"},{"objectId",object},{"profileMm",profile}});
    check(edited["changed"].toBool() && edited["bodyId"] == id, "edit in place");
    auto after = first(call(geometry,"query.assets",byId));
    check(after["density"] == 2720 && after["color"] == "#4080ff" && after["collision"] == box, "preserve properties");
    const auto ground = call(tools,"ground.get");
    for (const QString mode : {"wireframe","engineering","realistic","presentation"}) {
        const auto view = call(geometry,"view.render_settings",{{"mode",mode},{"shadows",false},{"ground",true}});
        check(view["mode"] == mode && call(tools,"view.display_settings")["renderMode"] == mode, "mode sync");
    }
    check(call(geometry,"ground.get") == ground, "render floor leaves physics alone");
    call(tools,"view.display_settings",{{"membraneOpacityPercent",58}});
    check(call(geometry,"view.display_settings")["membraneOpacityPercent"] == 58, "membrane opacity");
    const auto prev = call(tools,"view.render_settings");
    check(!geometry.execute({"view.render_settings",{{"mode","engineering"},{"shadowSize",11}}}).ok &&
          call(tools,"view.render_settings") == prev, "invalid rendering leaves settings intact");
    const auto png = dir.filePath("view.png");
    const Obj image{{"path",png},{"width",960},{"height",540},{"highQuality",true}};
    app.processEvents();
    call(geometry,"view.export",image);
    check(QImage(png).size() == QSize(960,540) && !tools.execute({"view.export",image}).ok, "PNG and overwrite protection");
    const QString file = dir.filePath("roundtrip.cgcs");
    check((w.*member(Save{}))(file), "save copy");
    QString error;
    check(w.loadProjectFromPath(file,&error), "reload copy");
    after = first(call(tools,"query.assets",byId));
    check(after["density"] == 2720 && after["color"] == "#4080ff" && after["collision"] == box, "saved settings");
    std::cout << "PASS " << checks << " AI asset and rendering checks\n";
}
