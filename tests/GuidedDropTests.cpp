// Run via tests/run_solid_modeling_integration_tests.py --source tests/GuidedDropTests.cpp
// CGCS_GUIDE_DRAWINGS points to the two IGES drawings. CGCS_LAB_DIR is an existing
// output directory. To reproduce the Fig. 4 sweeps, set CGCS_T to 80, 200 or 290 N,
// CGCS_H to 325, 510 or 665 mm, CGCS_TIME=1.55, CGCS_DT=0.00002, CGCS_SAVE=0.0005.
// CGCS_DROP_AUTOMATIC=1 replaces the picked impact faces with a sphere and slider hull.
// The fixture is stored as ordinary solids, constraints and model contact pairs.
// Only analysis.run_task performs the integration. CGCS_REPLAY opens a saved result.
#include "MainWindow.h"
#include "SceneViewportWidget.h"

#include "analysis/DrivenSimulationService.h"
#include "io/ProjectFileService.h"
#include "geometry/RollerGuide.h"

#include <cmath>
#include <algorithm>
#include <QMessageBox>
#include <QMouseEvent>
#include <QFile>
#include <QTimer>
#include <QComboBox>
#include <QLineEdit>
#include <QThread>
#include "model/AxialSpring.h"
#include "model/ModelContact.h"
#include "model/FaceSelection.h"
#include "RigMesh.h"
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

const QString run = "analysis.run_task";
using Obj = QJsonObject;



using Arr=QJsonArray;
using V=QVector3D;
using P=gt::math::Vector3;
using namespace gt::model;
double param(const char* name,double fallback) {
    bool ok=false;
    const double result=qEnvironmentVariable(name).toDouble(&ok);
    return ok?result:fallback;
}

using gt::test::Mesh;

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

gt::analysis::AnalysisTask assemble(GuiModel& m) {
    const double tension=param("CGCS_T",200.);
    const double height=.001*param("CGCS_H",510.);
    auto cfg=gt::geometry::guideDefaults(true);
    const auto drawings=qEnvironmentVariable("CGCS_GUIDE_DRAWINGS");
    cfg["upperFile"]=drawings+"/1010加工_上部.igs";
    cfg["lowerFile"]=drawings+"/1215下半部分结构.igs";
    cfg["points"]=Arr{Arr{0,3},Arr{35,1},Arr{70,5.8},Arr{105,5.3},Arr{140,20}};
    cfg["interpolation"]="pchip";cfg["initialTravelMm"]=35.;
    cfg["tension"]=tension+std::sqrt(2.*19931.)*(std::sqrt(5.8)-1.);
    cfg["upperMass"]=param("CGCS_M",.85);
    cfg["mu"]=param("CGCS_MU",.01806);
    cfg["contactK"]=param("CGCS_RK",1.e7);
    auto guide=gt::geometry::buildGuide(m,cfg);
    auto site=[&](int body,int i){return m.findGeneralizedNode(body)->subnodes.at(i).id;};
    auto* slider=m.findGeneralizedNodeMutable(2);
    double top=-1.;
    for(const auto& v:slider->meshVertices) top=std::max(top,double(v.z()));
    const double cy=slider->subnodes[0].preciseLocalCoord.y()-.014;
    const auto drive=guide.drivenOptions.drivenSupportRanges.front().constraintId;
    const std::array<bool,3> locked{true,true,true};
    check(m.updateSupportConstraint(drive,site(2,0),{true,false,false},V(),locked),"free Y/Z on carriage");
    constexpr double a=.067,r=.008;
    const double cz=top+height+r,lo=-.219,hi=1.028;
    const QString steel="#B1C2CF",dark="#374759",light="#D4DDE4",bronze="#C48B43";
    Mesh base,head;
    base.box("底板",dark,0,.053,lo-.012,.230,.236,.024);
    base.box("固定支架",steel,0,.024,lo+.033,.084,.068,.066);
    base.box("安装块",dark,0,.028,lo+.065,.063,.048,.01);
    for(int s:{-1,1}) {
        const double x=a*s;
        const auto side=s<0?" L":" R";
        base.shaft(QString("导向杆")+side,steel,x,cy,lo,hi,.008);
        base.shaft("固定法兰",light,x,cy,lo,lo+.009,.026,.008);
        base.shaft("导杆座",dark,x,cy,lo+.009,lo+.031,.016,.008);
        base.shaft("限位环",dark,x,cy,hi-.013,hi,.013,.008);
        for(int j:{-1,1}) {
            base.shaft("地脚螺栓",light,s*.098,.053+j*.1,lo,lo+.005,.006);
            base.shaft("内六角",dark,s*.098,.053+j*.1,lo+.005,lo+.0052,.003);
            base.shaft("紧固件",steel,s*.034,.024+j*.025,lo+.066,lo+.071,.005);
        }
        head.shaft(QString("导向套")+side,light,x,cy,cz+.001,cz+.049,.017,.0083);
        head.shaft("衬套",dark,x,cy,cz+.049,cz+.051,.013,.0083);
        head.shaft("衬套",dark,x,cy,cz-.002,cz+.001,.013,.0083);
        head.shaft("压盖",bronze,x,cy,cz+.038,cz+.043,.019,.0083);
        for(int j:{-1,1}) head.shaft("螺栓",dark,s*.041,cy+j*.019,cz+.038,cz+.042,.004);
    }
    head.box("落锤横梁","#DFB368",0,cy,cz+.023,.109,.055,.030);
    head.shaft("冲击头座",dark,0,cy,cz-.001,cz+.008,.019);
    head.shaft("冲击头",steel,0,cy,cz-r,cz-.001,.012);
    const int frame=base.body(m,"固定台架 · 双导向杆",10.,{{-a,cy,0},{-a,cy,.1},{a,cy,0},{0,.02,lo}});
    const int hammer=head.body(m,"落锤 · 1.5 kg",1.5,{{-a,cy,cz},{-a,cy,cz+.042},{a,cy,cz},{a,cy,cz+.042},{0,cy,cz}});
    m.findGeneralizedNodeMutable(hammer)->subnodes[4].name="冲击头中心";
    check(m.addSupportConstraint("台架固定",site(frame,0),locked,V(),locked)>0,"fix rig");
    check(m.addPrismaticConstraint("落锤导向 · Z",{site(frame,0),site(frame,1),site(hammer,0),site(hammer,1),
                  site(frame,2),site(hammer,2),site(hammer,3)})>0,"guided mass");
    auto task=gt::analysis::makeDynamicTask(1,QString("双稳态落锤 · %1 mm · %2 N").arg(height*1000).arg(tension));
    task.options.considerSelfWeight=true;task.options.includeRigidContact=false;
    auto& o=task.dynamicOptions;
    o.analysisType="impact";o.startFromCurrentState=true;o.considerStaticLoads=true;
    o.dampingRatio=0.;o.rayleighAlphaM=param("CGCS_ALPHA",.17);
    o.useJointMotors=false;o.rigidBodyContact=false;
    o.totalTime=param("CGCS_TIME",1.2);o.timeStep=param("CGCS_DT",.0001);
    o.outputEveryNSteps=std::max(1,int(std::round(param("CGCS_SAVE",.0005)/o.timeStep)));
    o.newmarkGamma=param("CGCS_GAMMA",.55);o.newmarkBeta=std::pow(o.newmarkGamma+.5,2)/4.;
    o.frictionRegularizationVelocity=param("CGCS_V",.001);
    o.autoContactTimeStep=false;o.autoResidualTolerance=false;o.residualTolerance=1.e-5;
    o.stepTolerance=1.e-13;o.maxNewtonIterations=60;
    auto contact=m.modelContactOptions();
    auto pairs=contact["surfaceContacts"].toArray();
    check(pairs.size()==4,"four roller contacts");
    for(int i=0;i<4;++i) {
        auto c=pairs[i].toObject();c["dampingRatio"]=param("CGCS_RD",.12);pairs[i]=c;
    }
    if (qEnvironmentVariableIsSet("CGCS_DROP_AUTOMATIC")) {
        // The automatic sphere is centred at the body's rest AABB centre.
        // Set its bottom at the physical striker tip, not at the guide sleeves.
        auto* node=m.findGeneralizedNodeMutable(hammer);
        double bottom=1.e9,upper=-1.e9;
        for (const auto& v:node->meshVertices) {
            bottom=std::min(bottom,double(v.z()));upper=std::max(upper,double(v.z()));
        }
        node->collision.shape=CollisionProxy::Shape::Sphere;
        node->collision.radius=std::round((upper-bottom)*.5e6)*1.e-6;
        m.findGeneralizedNodeMutable(2)->collision.shape=CollisionProxy::Shape::Automatic;
        o.contactStiffness=param("CGCS_K",3.e6);
        o.contactDampingRatio=param("CGCS_D",.534);
        o.frictionMu=0.;
        contact["rigidBodyContact"]=true;
        task.name+=" · 自动碰撞";
    } else {
        auto row=surfaceFromFaces(m,2,endFace(*m.findGeneralizedNode(2),true),hammer,
                                  endFace(*m.findGeneralizedNode(hammer),false),param("CGCS_K",3.e6),0.);
        row["dampingRatio"]=param("CGCS_D",.534);
        pairs.append(row);
    }
    contact["surfaceContacts"]=pairs;
    QString error;
    if(!setModelContactOptions(m,contact,&error,false)) throw std::runtime_error(error.toStdString());
    check(o.robotDynamics.isEmpty(),"model-level contacts only");
    std::cout<<"z top "<<top<<" y "<<cy<<" z head "<<cz<<" site "<<site(hammer,4)<<std::endl;
    return task;
}

void test() {
    std::cout<<std::unitbuf;
    QTemporaryDir scratch;
    auto dir=qEnvironmentVariable("CGCS_LAB_DIR",scratch.path());
    QString error;
    const QString replay=qEnvironmentVariable("CGCS_REPLAY");
    if(!replay.isEmpty()) {
        MainWindow win;
        check(win.loadProjectFromPath(replay,&error),"reopen");
        win.setAttribute(Qt::WA_DontShowOnScreen);win.resize(1210,910);win.show();
        QApplication::processEvents();
        const bool driven=qEnvironmentVariableIsSet("CGCS_DRIVEN");
        call(win,"post.show_result",{{"taskId",1},{"previewKind",driven?"driven_animation":"static_animation"}});
        QApplication::processEvents();
        auto animation=QJsonDocument::fromJson(qEnvironmentVariable("CGCS_CURVE").toUtf8()).object();
        animation["frame"]=int(param("CGCS_FRAME",1));
        animation["speed"]=param("CGCS_SPEED",.125);
        animation["reverse"]=false;
        animation["playing"]=false;
        if(!driven) animation["result"]="appearance";
        const auto state=call(win,"view.animation",animation);
        if (animation.contains("curve")) {
            const auto c=state["curveState"].toObject();
            std::cout<<QJsonDocument(c).toJson(QJsonDocument::Compact).toStdString()<<std::endl;
            check(c["visible"].toBool() && c["sampleValid"].toBool(),"visible graph and synchronized sample");
        }
        call(win,"view.render_settings",{{"mode","presentation"},{"shadows",true},{"ground",false},
                                        {"grid",false},{"background","#EAF0F5"}});
        call(win,"view.focus_items",{{"viewDir",Arr{param("CGCS_X",-.73),param("CGCS_Y",.83),param("CGCS_Z",-.17)}},
                                    {"animate",false},{"fillRatio",param("CGCS_FILL",.84)}});
        for(int i=0;i<6;++i) QApplication::processEvents();
        if (qEnvironmentVariableIsSet("CGCS_CHART_TOP")) {
            auto* overlay=win.findChild<QWidget*>("viewportPlaybackCurve");
            check(overlay && overlay->isVisible(),"chart ready to drag");
            const QPoint point(20,16);
            const auto target=overlay->parentWidget()->mapToGlobal(QPoint(12,12)+point);
            for(const auto type:{QEvent::MouseButtonPress,QEvent::MouseMove,QEvent::MouseButtonRelease}) {
                QMouseEvent event(type,point,type==QEvent::MouseButtonPress?overlay->mapToGlobal(point):target,
                                  type==QEvent::MouseMove?Qt::NoButton:Qt::LeftButton,
                                  type==QEvent::MouseButtonRelease?Qt::NoButton:Qt::LeftButton,Qt::NoModifier);
                QApplication::sendEvent(overlay,&event);
            }
            QApplication::processEvents();
        }
        if(qEnvironmentVariableIsSet("CGCS_CAPTURE")) win.grab().save(dir+"/Playback.png");
        const bool video=qEnvironmentVariableIsSet("CGCS_MP4");
        Obj opts{{"path",dir+(video?"/Drop.mp4":"/Drop.png")},{"width",int(param("CGCS_W",680))},
                 {"height",int(param("CGCS_PX",1200))},{"overwrite",true}};
        if (video) opts["fps"]=30;
        call(win,"view.export",opts);
        return;
    }
    gt::io::ProjectWorkspace workspace;
    workspace.analysisTaskState.tasks.push_back(assemble(workspace.modellingModel));
    auto input=dir+"/Input.cgcs";
    check(gt::io::ProjectFileService::saveProjectWorkspace(input,workspace,&error),"save input");
    MainWindow win;
    check(win.loadProjectFromPath(input,&error),"open project");
    check(call(win,"model.list_springs")["total"]==2,"two compression springs");
    const auto contacts=call(win,"model.read_contacts");
    const int count=qEnvironmentVariableIsSet("CGCS_DROP_AUTOMATIC")?4:5;
    check(contacts["surfaceContactCount"]==count && contacts["pulleyCount"]==1,"reopened pairs and route");
    check(!tool(win,"model.set_contacts",{{"pulleys",Arr{Obj{{"elementId",1},{"radius",.5}}}}}).ok,
          "rejected oversized pulley");
    QElapsedTimer t;t.start();
    call(win,run,{{"taskId",1}});
    std::cout<<"solve seconds "<<t.elapsed()*.001<<std::endl;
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
