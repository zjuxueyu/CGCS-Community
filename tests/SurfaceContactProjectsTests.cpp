// Run with tests/run_solid_modeling_integration_tests.py and CGCS_SOURCE set
// to an unsolved NC input from GuidedDropTests or the support-drive example.
// Only replace the picked faces. Keep material, inertia, loads and time grid.
#include "model/ContactPairPick.h"
#include "model/FaceSelection.h"
#include "analysis/SurfacePair.h"
#include "MainWindow.h"
#include "SceneViewportWidget.h"

#include "analysis/DrivenSimulationService.h"
#include "io/ProjectFileService.h"
#include "geometry/RollerGuide.h"

#include <cmath>
#include <algorithm>
#include <QMessageBox>
#include <QFile>
#include <QTimer>
#include <QComboBox>
#include <QLineEdit>
#include <QThread>
#include "model/AxialSpring.h"
#include "model/ModelContact.h"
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

QJsonObject call(MainWindow& w, const QString& name, const QJsonObject& p = {}) {
    auto r = tool(w, name, p);
    if (!r.ok)
        std::cerr << text(r) << std::endl;
    check(r.ok, name.toStdString());
    return r.data;
}

using Obj=QJsonObject;
using Arr=QJsonArray;

int endFace(const gt::model::GeneralizedNode& body,bool top) {
    double extreme=-1.e30;
    double sign=top?1.:-1.;
    for(const auto& v:body.meshVertices) extreme=std::max(extreme,sign*v.z());
    for(int k=0;k<int(body.meshFaces.size());++k) {
        const auto& idx=body.meshFaces[k];
        auto z=[&](int j){return sign*body.meshVertices[idx[j]].z();};
        if(std::min({z(0),z(1),z(2)})>extreme-1.e-6) return k;
    }
    throw std::runtime_error("no end face");
}

void test() {
    std::cout<<std::unitbuf;
    QTemporaryDir scratch;
    auto dir=qEnvironmentVariable("CGCS_LAB_DIR",scratch.path());
    QString error;
    gt::io::ProjectWorkspace ws;
    if(!gt::io::ProjectFileService::loadProjectWorkspace(qEnvironmentVariable("CGCS_SOURCE"),ws,&error))
        throw std::runtime_error(error.toStdString());
    if(qEnvironmentVariableIsSet("CGCS_VERIFY_RESULT")) {
        MainWindow win;
        if(!win.loadProjectFromPath(qEnvironmentVariable("CGCS_SOURCE"),&error))
            throw std::runtime_error(error.toStdString());
        const auto settings=call(win,"model.read_contacts");
        const bool impact=settings["profileCount"].toInt()==5;
        check(impact || settings["profileCount"].toInt()==4,"project pair count");
        for(const auto& raw:settings["profileContacts"].toArray()) {
            const auto row=raw.toObject();
            check(row.contains("surfacePair") && !row.contains("points"),"saved result uses surface pairs");
        }
        const auto query=Obj{{"taskId",1},{"forceDisplacement","curve"},{"maxItems",8},
            {"selection",Obj{{"nodeId",5},{"component","z"},{"xSign",-1},
                {"forceKey",impact?"contact:6:2:4:normal":"contact:2:1:0:normal"},{"forceComponent","scalar"}}}};
        const auto curve=call(win,"post.read_result_steps",query);
        check(curve["rowsCount"].toInt()==(impact?3101:2002) && curve["rows"].toArray().size()==8,
              "AI force vs displacement output");
        return;
    }
    auto& m=ws.modellingModel;
    auto options=m.modelContactOptions();
    auto rows=options.value("profileContacts").toArray();
    check(rows.size()==4 || rows.size()==5,"NC source pairs");
    for(int i=0;i<rows.size();++i) {
        const auto old=rows[i].toObject(),pick=old["pick"].toObject();
        const int a=old["rail"].toInt(), b=old["roller"].toInt();
        const int f=i<4?pick["master"].toInt(-1):endFace(*m.findGeneralizedNode(a),true);
        const int g=i<4?pick["slave"].toInt(-1):endFace(*m.findGeneralizedNode(b),false);
        auto next=gt::model::contactFromPick(m,a,f,b,g,old,&error,gt::model::ContactPickMode::Surface);
        if(next.isEmpty()) throw std::runtime_error(error.toStdString());
        const auto pair=next["surfacePair"].toObject();
        const auto left=pair["master"].toObject(),right=pair["slave"].toObject();
        std::cout<<i<<" faces "<<f<<" "<<g<<" "<<left["kind"].toString().toStdString()<<" "
                 <<right["kind"].toString().toStdString()<<" triangles "
                 <<left["triangles"].toArray().size()/3<<" "<<right["triangles"].toArray().size()/3<<std::endl;
        check(!next.contains("points") && !next.contains("facePair") && !pair.isEmpty(),"surface only");
        check(next.value("dampingRatio")==old.value("dampingRatio") &&
              next["mu"]==old["mu"] && next["stiffness"]==old["stiffness"],"unchanged interaction parameters");
        if(i<4) {
            check(left["kind"]=="extrusion" && right["kind"]=="cylinder" &&
                  left["points"].toArray().size()==1001,"untrimmed working geometry");
            const auto hits=gt::analysis::surface3d::Pair(pair).contacts(Eigen::Matrix3d::Identity(),Eigen::Vector3d::Zero(),.0002);
            if(!hits.empty()) std::cout<<"initial gap "<<hits.front().gap<<" m"<<std::endl;
            check(hits.size()==2 && hits[0].radius>0.,"finite strip quadrature");
        } else check(left["kind"]=="plane" && right["kind"]=="plane","physical impact faces");
        rows[i]=next;
    }
    options["profileContacts"]=rows;
    if(!gt::model::setModelContactOptions(m,options,&error,false)) throw std::runtime_error(error.toStdString());
    // The input had no independent design. Loading created a baseline
    // copy, which must be regenerated from the edited model on reopen.
    if(ws.designedModelStageKey=="modelling_baseline") {
        ws.hasDesignedModel=false;
        ws.designedModel={};
        ws.designedModelStageKey.clear();
    }
    const auto input=dir+"/Input.cgcs";
    if(!gt::io::ProjectFileService::saveProjectWorkspace(input,ws,&error)) throw std::runtime_error(error.toStdString());
    MainWindow win;
    if(!win.loadProjectFromPath(input,&error)) throw std::runtime_error(error.toStdString());
    const auto settings=call(win,"model.read_contacts",{{"pointLimit",4}});
    check(settings["profileCount"]==rows.size() && settings["pulleyCount"]==1,"reopened pairs and route");
    if(qEnvironmentVariableIsSet("CGCS_CHECK_ONLY")) {
        const auto drawings=qEnvironmentVariable("CGCS_GUIDE_DRAWINGS");
        if(!drawings.isEmpty()) {
            const QString generated=dir+"/Assembly.cgcs";
            call(win,"geometry.create_roller_guide",{{"path",generated},{"bistable",true},
                {"upperFile",drawings+"/1010加工_上部.igs"},{"lowerFile",drawings+"/1215下半部分结构.igs"}});
            gt::io::ProjectWorkspace setup;
            check(gt::io::ProjectFileService::loadProjectWorkspace(generated,setup,&error),"load AI CAD assembly");
            const auto pairs=setup.modellingModel.modelContactOptions()["profileContacts"].toArray();
            check(pairs.size()==4,"assembly matched four guides");
            for(const auto& c:pairs) check(c.toObject().contains("surfacePair"),"CAD defaults to finite surfaces");
        }
        const auto compact=settings["profileContacts"].toArray();
        const auto first=compact[0].toObject();
        const auto master=first["surfacePair"].toObject()["master"].toObject();
        check(!master.contains("triangles") && master["pointCount"]==1001,"bounded AI geometry summary");
        const auto selection=call(win,"analysis.contact_faces",{{"bodyId",first["rail"]},
            {"triangle",first["pick"].toObject()["master"]}});
        check(selection["bodies"].toArray().at(0).toObject()["selected"].toObject()["kind"]=="extrusion",
            "AI query recognizes selected working face");
        Arr selected;
        for(const auto& raw:compact) {
            auto row=raw.toObject();
            const auto pick=row["pick"].toObject();
            row["pick"]=Obj{{"master",pick["master"]},{"slave",pick["slave"]},{"mode","surface"}};
            row.remove("surfacePair");row.remove("rollerSite");
            selected.append(row);
        }
        call(win,"model.set_contacts",{{"profileContacts",selected}});
        check(call(win,"model.read_contacts")["profileContacts"].toArray()==compact,"AI reselects the same faces");
        auto bad=selected;
        auto broken=bad[0].toObject();broken["pick"]=Obj{{"master",-1},{"slave",0}};
        bad[0]=broken;
        check(!tool(win,"model.set_contacts",{{"profileContacts",bad}}).ok,"reject invalid AI picks");
        check(call(win,"model.read_contacts")["profileContacts"].toArray()==compact,"preserve contacts on invalid edit");
        return;
    }
    QElapsedTimer timer;timer.start();
    call(win,"analysis.run_task",{{"taskId",1}});
    std::cout<<"solve seconds "<<timer.elapsed()*.001<<std::endl;
    check((win.*member(Save{}))(dir+"/Solved.cgcs"),"save results");
}
}
int main(int argc,char**argv){
    QApplication app(argc,argv);
    QTemporaryDir temp;
    app.setOrganizationName("CgcsSupportChecks");app.setApplicationName("DropTest");
    QSettings::setDefaultFormat(QSettings::IniFormat);QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,temp.path());
    QApplication::setStyle("Fusion");
    QPalette colors;
    colors.setColor(QPalette::Window,QColor("#1e242b"));
    colors.setColor(QPalette::WindowText,QColor("#d5dde5"));
    colors.setColor(QPalette::Base,QColor("#1c2127"));
    colors.setColor(QPalette::Text,QColor("#c9d3dc"));
    colors.setColor(QPalette::Button,QColor("#262d35"));
    colors.setColor(QPalette::ButtonText,QColor("#d5dde5"));
    colors.setColor(QPalette::Highlight,QColor("#2f6fed"));
    colors.setColor(QPalette::Disabled,QPalette::Text,QColor("#5c6873"));
    app.setPalette(colors);
    auto& ui=gt::ui::UiScale::instance();
    ui.initialize();
    ui.applyApplicationFont();
    app.setStyleSheet(ui.globalStyleSheet());

    struct Hidden : QObject {
        bool eventFilter(QObject* o,QEvent* e) override {
            if(e->type()==QEvent::Polish && o->isWidgetType() && static_cast<QWidget*>(o)->isWindow())
                static_cast<QWidget*>(o)->setAttribute(Qt::WA_DontShowOnScreen);
            return false;
        }
    } hidden;
    if(qEnvironmentVariableIsSet("CGCS_INTERACTIVE")) app.installEventFilter(&hidden);
    QTimer guard; QObject::connect(&guard,&QTimer::timeout,[](){for(auto *w:QApplication::topLevelWidgets())if(auto *b=qobject_cast<QMessageBox*>(w);b&&b->isVisible()){std::cerr<<b->text().toStdString()<<std::endl;std::_Exit(3);}});guard.start(100);
    try {test();}catch(std::exception&e){std::cerr<<e.what()<<std::endl;std::_Exit(1);}
    std::_Exit(0);
}
