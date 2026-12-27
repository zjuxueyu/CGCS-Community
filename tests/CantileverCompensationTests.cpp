// Fig. 3 load sweep using ordinary contact, pulley, hinge, spring and support entities.
// Use tests/run_solid_modeling_integration_tests.py, set CGCS_GUIDE_DRAWINGS and CGCS_LAB_DIR.
#include "RigMesh.h"
#include "geometry/RollerGuide.h"
#include "model/ModelContact.h"
#include "model/FaceSelection.h"
#include "analysis/PulleyCable.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/ForceDisplacement.h"
#include "io/ProjectFileService.h"
#include "MainWindow.h"
#include "ui/UiScale.h"
#include <QSettings>
#include <QApplication>
#include <QMessageBox>
#include <QTimer>
#include <QDir>
#include <QTemporaryDir>
#include <QFile>
#include <QJsonDocument>
#include <iostream>

namespace {
using namespace gt::test;
using namespace gt::analysis;
void check(bool ok,const QString& why) {if(!ok) throw std::runtime_error(why.toStdString());}
using Project=gt::io::ProjectFileService;
using Workspace=gt::io::ProjectWorkspace;
template<class Tag,typename Tag::T x> struct Access {friend typename Tag::T get(Tag){return x;}};
struct Registry {using T=gt::ai::ToolRegistry MainWindow::*;friend T get(Registry);};
struct Save {using T=bool(MainWindow::*)(const QString&);friend T get(Save);};
template struct Access<Registry,&MainWindow::aiToolRegistry_>;
template struct Access<Save,&MainWindow::saveProjectToPath>;
Obj call(MainWindow& w,QString name,Obj args) {
    auto r=(w.*get(Registry{})).execute({name,args});
    check(r.ok,name+" "+r.message+" "+QString::fromUtf8(QJsonDocument(r.data).toJson().left(350)));
    return r.data;
}
double param(const char* key,double fallback) {
    bool ok=false; const double v=qEnvironmentVariable(key).toDouble(&ok);
    return ok?v:fallback;
}

// Cyclic permutation preserves handedness. The working plane is now XZ and
// gravity acts along -Z. Rebuild face references once from the rotated CAD.
void horizontal(GuiModel& m,AnalysisTask& task) {
    QString error;
    auto c=m.modelContactOptions();
    check(setModelContactOptions(m,{},&error,false),error);
    // Attach the transmission cable to a lug on the front of the moving
    // plate. It is part of that rigid body, not an unsupported cable end.
    const auto start=m.findSubnode(5)->preciseLocalCoord;
    const P attachment(start.z()-.128,-.032,start.y()+.009);
    for(int id=1;id<=4;++id) {
        auto& n=*m.findGeneralizedNodeMutable(id);
        for(auto& p:n.meshVertices) p=V(p.z(),p.x(),p.y());
        for(auto& p:n.candidatePoints) p=V(p.z(),p.x(),p.y());
        for(auto& s:n.subnodes) {
            const auto a=s.preciseLocalCoord;
            s.preciseLocalCoord=P(a.z(),a.x(),a.y());
            s.localCoord=V(a.z(),a.x(),a.y());
        }
        if(id==2) {
            Mesh lug;
            const auto x=attachment.x(),z=attachment.z();
            lug.box("牵引支耳","#708797",x+.031,-.032,z,.066,.009,.010);
            lug.box("滑座连接板","#506D84",x+.058,-.021,z,.012,.026,.016);
            lug.box("牵引索端","#DEAD58",x,-.032,z,.006,.012,.014);
            const int offset=int(n.meshVertices.size());
            n.meshVertices.insert(n.meshVertices.end(),lug.vertices.begin(),lug.vertices.end());
            for(auto f:lug.faces) {
                for(auto& i:f)i+=offset;
                n.meshFaces.push_back(f);
            }
            for(const auto& item:lug.parts) {
                auto part=item.toObject();
                part["first"]=part.value("first").toInt()+offset;
                n.meshParts.append(part);
            }
        }
        const auto meshKey=faceGeometryKey(n);
        for(int i=0;i<n.meshParts.size();++i) {
            auto part=n.meshParts.at(i).toObject();
            auto faces=part.value("contactFaces").toArray();
            if(faces.isEmpty()) continue;
            for(int j=0;j<faces.size();++j) {
                auto f=faces.at(j).toObject();
                f["plane"]="XZ";
                const auto center=f.value("center").toArray();
                if(!center.empty()) f["center"]=Arr{center[2],center[0],center[1]};
                faces[j]=f;
            }
            part["contactFaces"]=faces;
            part["referenceMesh"]=meshKey;
            n.meshParts[i]=part;
        }
    }
    m.findGeneralizedNodeMutable(2)->name="移动端 · 水平滑座";
    auto& o=task.drivenOptions;
    auto& drive=o.drivenSupportRanges.front();
    check(m.updateSupportConstraint(1,1,{true,true,true},V(),{true,true,true}),"rotated base");
    check(m.removeConstraint(drive.constraintId),"replace vertical actuator");
    const int id=m.addSupportConstraint("X 向往返",5,{true,true,false},V(),{true,true,true});
    check(id>0,"horizontal support");
    drive={id,P(-.080,0,0),1,o.stepCount};
    o.endLength=.080;
    Arr pairs;
    for(const auto& entry:c.value("surfaceContacts").toArray()) {
        const auto s=entry.toObject(),p=s["pick"].toObject();
        pairs.append(surfaceFromFaces(m,1,p["master"].toInt(),2,p["slave"].toInt(),
                                      s["stiffness"].toDouble(),s["mu"].toDouble()));
    }
    check(pairs.size()==4,"four selected finite surfaces");
    m.setLineElementSection(1,"cable","钢索 Ø2",Obj{{"shape","circular"},{"outerDiameter",.002},
                {"pulleyRadius",.012},{"pulleyPlane","XZ"},{"pulleySide",1}});
    c["surfaceContacts"]=pairs;
    c["pulleys"]=Arr{Obj{{"elementId",1},{"radius",.012},{"side",1},{"plane","XZ"}}};
    check(setModelContactOptions(m,c,&error,false),error);
}

AnalysisTask assemble(GuiModel& m,double mass,double tension,int count) {
    auto cfg=gt::geometry::guideDefaults();
    const auto dir=qEnvironmentVariable("CGCS_GUIDE_DRAWINGS");
    cfg["upperFile"]=dir+"/1010加工_上部.igs"; cfg["lowerFile"]=dir+"/1215下半部分结构.igs";
    cfg["points"]=Arr{Arr{0,-200},Arr{41,31},Arr{130,84},Arr{140,150}};
    cfg["stepCount"]=count; cfg["initialTravelMm"]=40.;
    const double design=param("CGCS_DESIGN",260.);
    // Integrate the two linear pieces from 35.5 to 70 mm. Use the same
    // reference length for all payloads on the same manufactured surface.
    constexpr double work=(31.+(-200.+231.*35.5/41.))*.0055/2.+
                            (31.+(31.+53.*29./89.))*.029/2.;
    const double t0=std::sqrt(design*design-2.*19931.*work);
    cfg["designTension"]=design;
    cfg["tension"]=design+tension-t0;
    cfg["mu"]=param("CGCS_MU",.01806);
    std::cout<<"T35 design "<<t0<<" T70 "<<design+tension-t0<<std::endl;
    auto task=gt::geometry::buildGuide(m,cfg);
    horizontal(m,task);
    std::cout<<"horizontal guide ready"<<std::endl;
    task.name=QString("悬臂重力补偿 · %1 kg · %2 N").arg(mass).arg(tension);
    const auto& s=m.findSubnode(5)->preciseLocalCoord;
    const P b(s.x()-.128,-.032,s.z()+.009);
    QString err;
    const int end=m.addSubnodeToGeneralizedNode(2,"滑座牵引点",b,&err);
    check(end>0,err);
    // Dimensions inferred from the scale of the Fig. 3h photograph and
    // the required force slope. Both pulley radii enter the actual solve.
    const double r1=.088,r2=.104,r3=param("CGCS_ARM",.292),rp=.004;
    const P wheel(-.256,b.y(),b.z()+param("CGCS_DZ",-.005)),pivot=wheel+P(0,0,r1);
    const auto tip=[&](double t){return P(pivot.x()-r2*std::cos(t),pivot.y(),pivot.z()-r2*std::sin(t));};
    auto xz=[](const P& x){return std::array<double,3>{x.x(),x.z(),x.y()};};
    auto length=[&](double t){return pulleyCableLength(xz(tip(t)),xz(wheel),xz(b),rp,-1);};
    const double nominal=b.x()-wheel.x()+.040+.001*1.646067/.148877;
    double lo=-.25,hi=std::asin((r1+rp-1.e-6)/r2);
    for(int i=0;i<60;++i) {
        const auto mid=.5*(lo+hi);
        (length(mid)>nominal?lo:hi)=mid;
    }
    const double t=.5*(lo+hi),cs=std::cos(t),sn=std::sin(t);
    const P u(cs,0,sn),e(0,.02,0),load=pivot+r3*u;
    const QString dark="#33475D",alloy="#A9BCC9",blue="#167B9B",brass="#E4AE52";
    Mesh frame,arm;
    frame.box("底板",dark,-.045,0,-.095,.49,.123,.014);
    frame.box("导轨底座",alloy,0,0,-.0515,.16,.074,.073);
    frame.box("支架",alloy,wheel.x(),.004,(pivot.z()-.069)/2.,.016,.021,pivot.z()+.107);
    frame.box("支脚",blue,wheel.x(),0,-.082,.048,.086,.012);
    frame.box("转轴座",dark,pivot.x(),-.004,pivot.z(),.032,.035,.036);
    const auto shaft=[&](Mesh& mesh,QString name,QString color,P p,double radius,double width,double bore=0.) {
        const auto start=mesh.vertices.size();
        mesh.shaft(name,color,0,0,-.5*width,.5*width,radius,bore);
        for(size_t k=start;k<mesh.vertices.size();++k) {
            auto a=mesh.vertices[k];
            mesh.vertices[k]=V(p.x()+a.x(),p.y()-a.z(),p.z()+a.y());
        }
    };
    shaft(frame,"定滑轮轴",dark,wheel+P(0,.017,0),.0018,.042);
    shaft(frame,"改向滑轮",brass,wheel,rp,.008,.0018);
    for(int sign:{-1,1}) shaft(frame,"轮缘",blue,wheel+P(0,.004*sign,0),rp+.0015,.001,.0018);
    shaft(frame,"悬臂转轴",alloy,pivot+P(0,.011,0),.005,.048);
    arm.box("平衡臂",alloy,.5*(r3-r2),0,0,r3+r2+.018,.012,.011);
    arm.box("悬臂色带",blue,.5*(r3-r2),-.0061,0,r3+r2+.018,.0004,.004);
    arm.shaft("配重芯轴",dark,r3,0,-.010,.082,.005);
    const int pieces=int(std::round(mass*2));
    for(int i=0;i<pieces;++i)
        arm.shaft(QString("配重片 %1").arg(i+1),i%2?"#BAC9D6":brass,r3,0,.006+.016*i,.0217+.016*i,.034,.005);
    for(auto& p:arm.vertices) p=V(pivot.x()+cs*p.x()-sn*p.z(),pivot.y()+p.y(),pivot.z()+sn*p.x()+cs*p.z());
    shaft(arm,"转轴套",blue,pivot,.012,.016,.005);
    shaft(arm,"牵引销",brass,tip(t),.004,.015);
    const int frameId=frame.body(m,"台架 · 传动滑轮",2.,{pivot,pivot+e,wheel,P(0,0,-.095)});
    const int lever=arm.body(m,"悬臂与配重",mass,{pivot,pivot+e,tip(t),load});
    auto ref=[&](int body,int i){return m.findGeneralizedNode(body)->subnodes.at(i).id;};
    const int anchor=ref(lever,2),payload=ref(lever,3),center=ref(frameId,2);
    m.findGeneralizedNodeMutable(lever)->subnodes[3].name="负载作用点";
    m.findGeneralizedNodeMutable(lever)->subnodes[2].name="短臂索端";
    check(m.addSupportConstraint("架体固定",ref(frameId,3),{true,true,true},V(),{true,true,true})>0,"frame");
    check(m.addRevoluteConstraint("悬臂转轴",{ref(frameId,0),ref(frameId,1),ref(lever,0),ref(lever,1)})>0,"hinge");
    const int group=m.addLoadGroup("配重 · 竖向重力");
    check(m.addPointLoad(QString("配重 %1 kg").arg(mass),payload,group,V(0,0,-mass*9.81))>0,"gravity");
    task.drivenOptions.activeLoadGroupIds={group};
    task.drivenOptions.maxIterations=220;
    task.drivenOptions.residualTolerance=param("CGCS_TOL",1.e-5);
    task.drivenOptions.solverAlgorithm=qEnvironmentVariable("CGCS_METHOD","damped_newton");
    task.options.activeLoadGroupIds={group};
    task.options.considerLoads=true;
    const double EA=param("CGCS_EA",1.e8);
    const double force=.297754*mass*(40.+1.646067/.148877);
    const int cable=m.addElement("悬臂传动索",{anchor,center,end},1,"Cable",EA,length(t)/(1.+force/EA),0.,0.,&err);
    check(cable>0,err);
    m.setLineElementSection(cable,"cable","牵引索 Ø1.6",Obj{{"shape","circular"},{"outerDiameter",.0016},
                {"pulleyRadius",rp},{"pulleyPlane","XZ"},{"pulleySide",-1}});
    auto style=m.findElement(cable)->appearance;
    style.diameter=.0016; style.color=QColor("#2086DC");
    m.setElementAppearance(cable,style);
    auto opts=m.modelContactOptions();
    auto sheaves=opts.value("pulleys").toArray();
    sheaves.append(Obj{{"elementId",cable},{"plane","XZ"},{"side",-1},{"radius",rp}});
    opts["pulleys"]=sheaves;
    check(setModelContactOptions(m,opts,&err,false),err);
    check(checkFaceReferences(m,opts).isEmpty(),"stale face in assembled model");
    std::cout<<"theta "<<t*180/3.14159<<" payload site "<<payload<<" drive 5 cable "<<cable<<std::endl;
    return task;
}

void dump(const Workspace& ws,const QString& dir) {
    const auto& task=ws.analysisTaskState.tasks.front();
    const auto& model=ws.modellingModel;
    const auto& steps=task.drivenResult.steps;
    check(int(steps.size())==2*task.drivenOptions.stepCount,"partial drive");
    for(const auto& step:steps) check(step.success && step.residualNorm<1.e-4,"unconverged frame");
    const auto& lever=model.generalizedNodes().back();
    const auto payload=lever.subnodes.at(3).id;
    const auto curve=[&](int node,const QString& component,const QString& key,const QString& force) {
        return fd::curve(task,model,{{"nodeId",node},{"component",component},{"forceKey",key},
            {"forceComponent",force},{"xSign",component=="x"?-1:1}});
    };
    Obj channels;
    channels["travel"]=curve(5,"x","support:5","x");
    channels["payload"]=curve(payload,"z","support:5","x");
    channels["rope"]=curve(5,"x","element:4","scalar");
    channels["internal"]=curve(5,"x","element:1","scalar");
    // A small residual alone does not exclude jumping to a distant equilibrium.
    const auto poses=channels.value("payload").toObject().value("rows").toArray();
    const auto tension=channels.value("rope").toObject().value("rows").toArray();
    const auto internal=channels.value("internal").toObject().value("rows").toArray();
    check(poses.size()==int(steps.size()) && tension.size()==poses.size() && internal.size()==poses.size(),"missing channel");
    double previous=0.;
    for(int i=0;i<poses.size();++i) {
        const auto dz=poses.at(i).toArray().at(0).toDouble();
        const auto t=tension.at(i).toArray().at(1).toDouble();
        check(std::abs(dz-previous)<.005 && t>0. && t<200. &&
              internal.at(i).toArray().at(1).toDouble()>0.,"branch jump or loose rope");
        previous=dz;
    }
    check(std::abs(previous)<1.e-4 && poses.at(poses.size()/2).toArray().at(0).toDouble()<-.20,"round trip");
    QFile file(dir+"/Curves.json");
    check(file.open(QIODevice::WriteOnly),"output curves");
    file.write(QJsonDocument(channels).toJson(QJsonDocument::Compact));
}

void test() {
    std::cout<<std::unitbuf;
    QTemporaryDir temp;
    const auto dir=qEnvironmentVariable("CGCS_LAB_DIR",temp.path());
    QString err;
    const auto source=dir+"/Input.cgcs",solved=dir+"/Solved.cgcs";
    if(!qEnvironmentVariableIsSet("CGCS_DUMP")) {
        Workspace ws;
        const auto mass=param("CGCS_MASS",2.);
        auto task=assemble(ws.modellingModel,mass,param("CGCS_T",mass<2.?90.:mass>2.?235.:135.),
                           int(param("CGCS_STEPS",1001)));
        if(qEnvironmentVariableIsSet("CGCS_DIRECT")) {
            task.drivenOptions.stepResultCallback=[](const auto& s) {
                if (s.index<5 || s.index%10==0 || !s.success)
                    std::cout<<"step "<<s.index<<" residual "<<s.residualNorm<<" flag "<<s.exitFlag<<" "<<s.message.toStdString().substr(0,115)<<std::endl;
                if (!s.success) throw std::runtime_error("step failed");
            };
            auto r=DrivenSimulationService::run(ws.modellingModel,{},task.drivenOptions);
            check(r.completedStepCount>=3,"incomplete");
            return;
        }
        ws.analysisTaskState.tasks.push_back(task);
        check(Project::saveProjectWorkspace(source,ws,&err),err);
        if(qEnvironmentVariableIsSet("CGCS_ONLY_SETUP")) return;
        MainWindow win;
        check(win.loadProjectFromPath(source,&err),err);
        std::cout<<"opened model"<<std::endl;
        const auto settings=call(win,"model.read_contacts",{});
        check(settings["surfaceContactCount"]==4 && settings["pulleyCount"]==2,"saved model pairs + two sheaves");
        call(win,"analysis.run_task",{{"taskId",1}});
        check((win.*get(Save{}))(solved),"save result");
        std::cout<<"saved"<<std::endl;
    }
    Workspace copy;
    check(Project::loadProjectWorkspace(solved,copy,&err),err);
    dump(copy,dir);
    std::cout<<"reopened "<<copy.analysisTaskState.tasks.front().drivenResult.steps.size()<<" frames"<<std::endl;
}
}
int main(int argc,char**argv){
    QApplication app(argc,argv);
    QTemporaryDir temp;
    app.setOrganizationName("CgcsSupportChecks");app.setApplicationName("GravityTest");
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
