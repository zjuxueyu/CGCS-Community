// Run via tests/run_solid_modeling_integration_tests.py --source tests/AiGuideProjectsTests.cpp
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "SupportGuideExample.h"
#include "analysis/DrivenSimulationService.h"
#include "io/ProjectFileService.h"
#include "geometry/RollerGuide.h"
#include "GuideFaceWorkflow.h"
#include <cmath>
#include <algorithm>
#include <QMessageBox>
#include <QFile>
#include <QTimer>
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
ACCESS(SetFrame, void (MainWindow::*)(int), MainWindow::handleDrivenAnimationStepChanged)
ACCESS(Viewport, SceneViewportWidget* MainWindow::*, MainWindow::viewport_)
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(Save, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
ACCESS(Route, QStringList (MainWindow::*)(const QString&, const QStringList&) const,
       MainWindow::aiGuidePacksForRequest)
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

const QString run = "analysis.run_task";
using Obj = QJsonObject;


void test() {
    const QString dir=qEnvironmentVariable("CGCS_LAB_DIR");
    const auto cad=qEnvironmentVariable("CGCS_GUIDE_CAD");
    const auto bi=qEnvironmentVariableIsSet("CGCS_BISTABLE");
    const int n=std::max(3,qEnvironmentVariable("CGCS_STEPS","101").toInt());
    QTemporaryDir temp;
    const auto root=dir.isEmpty()?temp.path():dir;
    gt::io::ProjectWorkspace workspace;
    auto settings=gt::geometry::guideDefaults(bi);
    const auto drawings=qEnvironmentVariable("CGCS_GUIDE_DRAWINGS");
    const bool useCAD=!drawings.isEmpty()||!cad.isEmpty();
    settings["upperFile"]=drawings+"/1010加工_上部.igs";
    settings["lowerFile"]=drawings+"/1215下半部分结构.igs";
    settings["cadDirectory"]=cad;
    settings["stepCount"]=n;
    auto task=useCAD?gt::geometry::buildGuide(workspace.modellingModel,settings):makeGuideTask(workspace.modellingModel,n);
    const double direction=useCAD?-1.:1.;
    const bool gui=qEnvironmentVariableIsSet("CGCS_INTERACTIVE");
    if(gui) {
        workspace={};
        guide_ui::exercise(workspace,drawings,root,n);
        task=workspace.analysisTaskState.tasks.takeFirst();
    }
    const double dt=qEnvironmentVariable("CGCS_DYNAMIC_DT").toDouble();
    const bool timed=dt>0.;
    const double duration=qEnvironmentVariable("CGCS_DURATION","0.25").toDouble();
    if(timed) {
        task.drivenOptions.dynamicDrive=Obj{{"enabled",true},{"duration",duration},{"timeStep",dt},
            {"smooth",true},{"massDamping",qEnvironmentVariable("CGCS_MASS_DAMPING","0").toDouble()},
            {"outputEveryNSteps",qEnvironmentVariable("CGCS_STRIDE","1").toInt()}};
    }
    const int expected=timed?2*n-1:2*n;
    if(qEnvironmentVariableIsSet("CGCS_METHOD")) task.drivenOptions.solverAlgorithm=qEnvironmentVariable("CGCS_METHOD");
    std::cout<<"START "<<n<<" "<<task.drivenOptions.solverAlgorithm.toStdString()<<std::endl;
    if(qEnvironmentVariableIsSet("CGCS_DIRECT")) {
        auto& o=task.drivenOptions;
        o.stepResultCallback=[](const auto& s){
            if(s.index<=3 || s.index%100==0 || !s.success) {
                std::cout<<"step "<<s.index<<" norm "<<s.residualNorm<<" exit "<<s.exitFlag<<" x "
                         <<s.formFindingResult.solution.transpose()<<std::endl;
                if(!s.success) throw std::runtime_error("did not converge");
            }
        };
        auto result=gt::analysis::DrivenSimulationService::run(workspace.modellingModel,{},o);
        check(int(result.steps.size())==expected,"all frames");
        if(timed) {
            std::cout<<"peak kinetic energy "<<std::max_element(result.steps.begin(),result.steps.end(),
                [](const auto& a,const auto& b){return a.kineticEnergy<b.kineticEnergy;})->kineticEnergy<<std::endl;
        }
        std::cout<<"OK"<<std::endl;
        return;
    }
    workspace.analysisTaskState.tasks.push_back(task);
    QString error;
    const auto input=root+"/Input.cgcs";
    check(gt::io::ProjectFileService::saveProjectWorkspace(input,workspace,&error),"save input");
    MainWindow win;
    check(win.loadProjectFromPath(input,&error),"open input");
    check(!tool(win,"analysis.sliding_interface").ok,"no specialist analysis tool");
    auto edit=call(win,"analysis.get_driven_task",{{"taskId",1}});
    std::cout<<QJsonDocument(edit).toJson(QJsonDocument::Compact).left(300).toStdString()<<std::endl;
    if(gui) {
        auto catalog=call(win,"analysis.contact_faces");
        check(catalog["bodies"].toArray().size()==2,"AI sees both faces");
        auto settings=task.drivenOptions.contactOptions;
        auto rows=settings["profileContacts"].toArray();
        for(int i=0;i<rows.size();++i) {
            auto row=rows.at(i).toObject();
            for(auto k:{"points","radius","rollerSite","side"}) row.remove(k);
            auto pick=row["pick"].toObject();
            row["pick"]=Obj{{"master",pick["master"]},{"slave",pick["slave"]}};
            rows[i]=row;
        }
        settings["profileContacts"]=rows;
        call(win,"analysis.update_driven_task",{{"taskId",1},{"contactOptions",settings}});
        call(win,"geometry.create_roller_guide",{{"upperFile",drawings+"/1010加工_上部.igs"},
              {"lowerFile",drawings+"/1215下半部分结构.igs"},{"path",root+"/AI.cgcs"},{"downward",false}});
    }
    call(win,run,{{"taskId",1}});
    const auto file=root+"/Solved.cgcs";
    check((win.*member(Save{}))(file),"save results");
    MainWindow w;
    check(w.loadProjectFromPath(file,&error),"open solved model");
    const QString fd="post.read_result_steps";
    auto cat=call(w,fd,{{"taskId",1},{"forceDisplacement","catalog"}});
    auto defaults=cat["defaults"].toObject();
    std::cout<<cat["frameCount"].toInt()<<" frames "<<QJsonDocument(defaults).toJson().toStdString()<<std::endl;
    check(cat["frameCount"]==expected,"completed support cycle");
    check(defaults["nodeId"]==5 && defaults["forceKey"]=="support:5" && defaults["component"]=="z" &&
          defaults["forceComponent"]=="z","default support Z reaction vs Z displacement");
    QJsonArray rows;
    int offset=0;
    do {
        auto page=call(w,fd,{{"taskId",1},{"forceDisplacement","curve"},{"offset",offset},{"maxItems",500}});
        for(auto row:page["rows"].toArray()) rows.append(row);
        offset=page.value("nextOffset").toInt();
    } while(offset>0);
    check(rows.size()==expected,"all reaction points");
    for(int i=0;i<expected;++i) {
        auto row=rows[i].toArray();
        double u=double(std::min(i,expected-1-i))/(n-1);
        if(timed) {
            if(std::abs(row[2].toDouble()-duration*i/(n-1))>1.e-8)
                throw std::runtime_error("wrong dynamic time after reloading");
            u=u*u*u*(10.-15.*u+6.*u*u);
        }
        if(std::abs(row[0].toDouble()-direction*.14*u)>1.e-6 ||
            !std::isfinite(row[1].toDouble())) throw std::runtime_error("wrong curve data");
    }
    std::cout<<"midpoint N "<<rows[n/2].toArray()[1].toDouble()<<" / "<<rows[expected-1-n/2].toArray()[1].toDouble()<<std::endl;
    check(direction*(rows[n/2].toArray()[1].toDouble()-rows[expected-1-n/2].toArray()[1].toDouble())>1.,"hysteresis");
    QFile csv(root+"/Curve.json");
    check(csv.open(QIODevice::WriteOnly),"curve output");
    csv.write(QJsonDocument(Obj{{"rows",rows},{"catalog",cat}}).toJson(QJsonDocument::Compact));csv.close();
    if(qEnvironmentVariableIsSet("CGCS_RENDER")) {
        w.resize(1280,980);w.show();QApplication::processEvents();
        call(w,"post.show_result",{{"taskId",1},{"previewKind","driven_animation"}});
        call(w,"view.render_settings",{{"mode","presentation"},{"shadows",true},{"ground",false},
                                       {"grid",false},{"background","#EAF0F5"}});
        for(int index:{1,n/2+1,n}) {
            (w.*member(SetFrame{}))(index);
            QApplication::processEvents();
            auto* view=w.*member(Viewport{});
            view->setElementScalarStyle({});
            view->setNodalScalarStyle({});
            call(w,"view.focus_items",{{"viewDir",QJsonArray{-.92,.46,-.65}},{"animate",false},{"fillRatio",.56}});
            const QString path=root+"/"+QString::number(index)+".png";
            call(w,"view.export",{{"path",path},{"width",1200},{"height",1260},{"highQuality",true},{"overwrite",true}});
        }
    }
    std::cout<<"Guide drive OK"<<std::endl;
}
}
int main(int argc,char**argv){
    QApplication app(argc,argv);
    QTemporaryDir temp;
    app.setOrganizationName("CgcsSupportChecks");app.setApplicationName("SupportGuideTest");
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
