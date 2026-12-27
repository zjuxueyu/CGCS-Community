#include "analysis/ForceDisplacement.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/FormFindingService.h"
#include "analysis/JointDriveTasks.h"
#include "analysis/DrivenSimulationService.h"
#include "SupportGuideExample.h"
#include "io/ProjectFileService.h"

#include <QCoreApplication>
#include <QTemporaryDir>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <source_location>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using Model=gt::model::GuiModel;
using V=gt::math::Vector3;
using Obj=QJsonObject;
using Arr=QJsonArray;

void check(bool ok,const char* what) {
    if(!ok) throw std::runtime_error(what);
}
void near(double actual,double expected,double tol=1.e-9,
          std::source_location location=std::source_location::current()) {
    if(std::abs(actual-expected)<=tol) return;
    throw std::runtime_error(QString("Line %1 expected %2, got %3")
        .arg(location.line()).arg(expected,0,'g',16).arg(actual,0,'g',16).toStdString());
}
double at(const Arr& rows,int i,int j) {
    const auto row=rows.at(i).toArray();
    check(row.size()==4 && row.at(j).isDouble(),"Invalid sample");
    return row.at(j).toDouble();
}
Arr rows(const AnalysisTask& task,const Obj& params={}) {
    const Model empty; // reference geometry must come from the saved task
    return fd::curve(task,empty,params)["rows"].toArray();
}
AnalysisTask reloaded(const AnalysisTask& task) {
    QTemporaryDir temp;
    check(temp.isValid(),"No temporary directory");
    auto file=temp.filePath("curves.cgcs");
    gt::io::ProjectWorkspace out,in;
    out.modellingModel=task.typeKey=="drivensimulation"?task.drivenResult.baseModel:task.staticResult.referenceModel;
    out.analysisTaskState.tasks.append(task);
    QString error;
    using Files=gt::io::ProjectFileService;
    if(!Files::saveProjectWorkspace(file,out,&error) || !Files::loadProjectWorkspace(file,in,&error))
        throw std::runtime_error(error.toStdString());
    check(in.analysisTaskState.tasks.size()==1,"Lost task");
    return in.analysisTaskState.tasks.first();
}

void staticHistory() {
    Model m;
    m.addSingleNode("support",{});
    m.addSingleNode("load",{1,0,0});
    m.addSupportConstraint("fix",1,{true,true,true},{});
    m.addSupportConstraint("slider",2,{false,true,true},{1,0,0});
    int member=m.addElement("cable",1,2,1,"Cable",1000.,1.);
    int group=m.addLoadGroup("tension"),point=m.addPointLoad("load",2,group,{10,0,0});
    int other=m.addLoadGroup("permanent");
    int constant=m.addPointLoad("constant",2,other,{0,4,0});
    check(member>0 && point>0 && constant>0,"Input fixture");
    AnalysisTask task;
    task.id=1;task.hasResult=true;task.runtimeStatus="completed";
    task.options.considerLoads=true;
    task.options.activeLoadGroupIds={group,other};
    task.options.loadGroupFactors={{group,2.},{other,-.75}};
    auto& history=task.staticResult;
    history.referenceModel=m;history.loadSteppingEnabled=true;
    history.steppedLoadGroupIds={group};history.loadFactors={.5,1.,.5};
    for(double factor:history.loadFactors) {
        Model current=m;
        current.scaleLoadGroupForPreview(group,factor);
        auto& step=history.steps.emplace_back();
        step.index=int(history.steps.size());step.loadFactor=factor;
        task.result=FormFindingService::run(current,task.options);
        check(task.result.exitFlag>0,"Axial test did not converge");
        step.formFindingResult=makeRuntimeResultFrame(task.result);
        step.success=true;step.exitFlag=1;
    }
    history.stepCount=history.completedStepCount=int(history.steps.size());
    history.finalStep=history.steps.back();
    for(const auto& key:QStringList{"external:all","external:2","point:"+QString::number(point),
                                    "group:"+QString::number(group),"element:"+QString::number(member),
                                    "support:1","support:all"}) {
        const auto data=rows(task,{{"forceKey",key},{"nodeId",2},{"referenceId",1},
                                   {"ySign",key.startsWith("support")?-1:1}});
        check(data.size()==3,"Lost reversal");
        near(at(data,0,0),.01,1.e-6);near(at(data,1,0),.02,1.e-6);near(at(data,2,0),.01,1.e-6);
        near(at(data,0,1),10.,1.e-4);near(at(data,1,1),20.,1.e-4);near(at(data,2,1),10.,1.e-4);
        near(at(data,0,2),.5);near(at(data,2,3),3.);
    }
    const auto constantCurve=rows(task,{{"forceKey","group:"+QString::number(other)},{"forceComponent","y"}});
    near(at(constantCurve,0,1),-3.);near(at(constantCurve,1,1),-3.);
    auto opened=reloaded(task);
    near(at(rows(opened,{{"forceKey","external:2"},{"forceComponent","norm"}}),0,1),std::hypot(10.,3.));
    near(at(rows(opened,{{"forceKey","group:"+QString::number(other)},{"forceComponent","y"}}),1,1),-3.);
    near(at(rows(opened,{{"forceKey","support:1"}}),0,1),-10.,1.e-4);
    near(at(rows(opened,{{"forceKey","external:2"}}),1,1),20.);

    task.typeKey="drivensimulation";task.drivenResult.baseModel=m;
    auto& drive=task.drivenResult.steps.emplace_back();
    drive.success=true;drive.index=5;drive.formFindingResult=history.steps.front().formFindingResult;
    auto data=rows(task,{{"forceKey","support:1"},{"component","x"},{"nodeId",2}});
    near(at(data,0,1),-10.,1.e-4);near(at(data,0,2),5.);
    task.typeKey="static";history={};
    check(fd::catalog(task,m)["frameCount"].toInt()==1,"Static point without steps");
    check(!fd::catalog(task,m)["warningsEn"].toArray().isEmpty(),"Expected single-step advice");
}

void dynamicHistory() {
    AnalysisTask task;
    task.typeKey="dynamic";task.hasResult=true;
    auto& m=task.staticResult.referenceModel;
    m.addSingleNode("base",{0,1,0});m.addSingleNode("tip",{1,1,0});
    const int group=m.addLoadGroup("pulse");
    m.addPointLoad("point",1,group,{0,4,0});
    task.dynamicOptions.analysisType="impact";
    auto& pulse=task.dynamicOptions.loadCases.emplace_back();
    pulse.timeFunction=DynamicLoadTimeFunction::HalfSinePulse;
    pulse.nodalForces={{2.,3.,0.,0.}};pulse.sourceLoadGroupIds={group};
    pulse.duration=1.;pulse.amplitude=2.;
    auto& ramp=task.dynamicOptions.loadCases.emplace_back();
    ramp.timeFunction=DynamicLoadTimeFunction::Table;
    ramp.timeAmplitudeTable={{0.,0.},{1.,-6.}};
    ramp.nodalForces={{2.,1.,0.,0.}};
    for(int i=0;i<3;++i) {
        auto& s=task.staticResult.steps.emplace_back();
        s.success=true;s.loadFactor=.5*i;s.index=i+1;
        s.formFindingResult.solvedSubnodeCoords={{1,V(i,1,0)},{2,V(1+4*i,1+4*i,0)}};
    }
    auto data=rows(task,{{"nodeId",2},{"referenceId",1},{"component","norm"},{"xSign",-1},
                         {"forceKey","case:1"},{"forceComponent","norm"}});
    near(at(data,1,0),-5.);near(at(data,1,1),10.);
    near(at(data,2,1),0.);near(at(data,1,2),.5);
    near(at(rows(task,{{"forceKey","external:all"},{"forceComponent","norm"}}),1,1),std::hypot(3.,8.));
    near(at(rows(task,{{"forceKey","external:2"},{"forceComponent","x"}}),1,1),3.);
    near(at(rows(task,{{"forceKey","group:"+QString::number(group)},{"forceComponent","y"}}),1,1),8.);
    for(const Obj& invalid:std::vector<Obj>{{{"nodeId",99}},{{"forceKey","no"}},{{"xSign",0}},
                                            {{"component","bad"}},{{"forceComponent","scalar"}}}) {
        bool caught=false;
        try { rows(task,invalid); } catch(const std::invalid_argument&) {caught=true;}
        check(caught,"Invalid selection was accepted");
    }
    // Transient compressive contacts have equal and opposite forces. The
    // absent first and last contacts are zero, not missing response frames.
    const int striker=m.ownerNodeIdForSubnode(1),target=m.ownerNodeIdForSubnode(2);
    check(fd::catalog(task,m)["defaults"].toObject()["forceKey"]=="external:all","Applied load default");
    auto& contact=task.staticResult.steps[1].formFindingResult.frameForces;
    contact.push_back({FrameForce::Kind::Surface,striker,target,4,V(-123.,0.,0.),123.});
    const auto impact=rows(task,{{"forceKey","bodyContact:"+QString::number(target)},
                                 {"nodeId",2},{"component","x"},{"forceComponent","x"}});
    near(at(impact,0,1),0.);near(at(impact,1,1),123.);near(at(impact,2,1),0.);
    near(at(rows(task,{{"forceKey","bodyContact:"+QString::number(striker)},{"forceComponent","x"}}),1,1),-123.);
    near(at(rows(task,{{"forceKey","external:all"},{"forceComponent","x"}}),1,1),3.);
    contact.clear();
    task.dynamicOptions.loadCases.clear();
    check(fd::catalog(task,m)["forces"].toArray().isEmpty(),"No synthetic load channels");
}

// Actual dynamic time integration remains a separate regression from the
// displacement-driven quasi-static test below. All dimensions are in metres.
AnalysisTask transientFixture() {
    Model m;
    std::vector<gt::model::GeneralizedNode> bodies;
    int site=0;
    auto body=[&](QString name,std::initializer_list<V> xyz) {
        auto& b=bodies.emplace_back();
        b.id=int(bodies.size()); b.name=name; b.kind="Rigid body"; b.mass=1.;
        b.collision.shape=gt::model::CollisionProxy::Shape::Disabled;
        for(const auto& p:xyz) {
            auto& n=b.subnodes.emplace_back();
            n.id=++site;n.name=QString::number(n.id);n.preciseLocalCoord=p;
            n.localCoord=QVector3D(p.x(),p.y(),p.z());
        }
    };
    body("Guide",{{-.03,.125,0},{-.015,.125,0},{-.03,.125,.01}});
    body("Carriage",{{0,.125,0},{.012,.125,0},{0,.125,.01},{.012,.125,.01}});
    body("Base",{{0,.035,0},{-.135,0,0},{.135,0,0},{0,.035,.012}});
    m.replaceData(bodies,{},{},{},{},{},{});
    m.addSupportConstraint("Guide",1,{true,false,true},{},{true,true,true});
    m.addSupportConstraint("Base",8,{true,true,true},{},{true,true,true});
    const auto id=m.addPrismaticConstraint("Travel",{1,2,4,5,3,6,7});
    const auto cable=m.addElement("Cable",{9,4,10},1,"Cable",6900.,.35);
    check(id>0 && cable>0,"Transient joint and pulley fixture");
    auto task=makeJointDriveTask(1,"Load ramp",m,{});
    task.options.considerSelfWeight=false;
    auto& o=task.dynamicOptions;
    o.timeStep=5.e-5;o.totalTime=60*o.timeStep;o.linearSolver="lu";
    o.outputEveryNSteps=5;
    o.rigidBodyContact=true;o.autoContactTimeStep=false;
    Arr patches;
    for(int x:{-1,1}) for(int z:{-1,1}) {
        const double axial=z*.0175;
        const Obj master{{"kind","extrusion"},{"range",Arr{axial-.006,axial+.006}},
                         {"plane","XY"},{"side",1},{"points",Arr{Arr{-.16,.0735},Arr{.16,.0735}}}};
        const Obj slave{{"kind","cylinder"},{"range",Arr{axial-.004,axial+.004}},
                        {"axis",Arr{0.,0.,1.}},{"center",Arr{x*.07,.08,axial}},{"radius",.0065}};
        patches.append(Obj{{"masterBody",3},{"slaveBody",2},{"surfacePair",Obj{{"master",master},{"slave",slave}}},
                           {"mu",.018},{"stiffness",1.e7},{"dampingRatio",.25}});
    }
    o.robotDynamics={{"surfaceContacts",patches},{"pulleys",Arr{Obj{{"elementId",cable},{"radius",.012}}}},
                     {"jointDrives",Arr{Obj{{"jointId",id},{"mode","ideal"},{"axis","translation"},
                              {"enabled",true},{"points",Arr{Arr{0,0,0,0},Arr{.1,.14,0,0}}}}}}};
    auto& ramp=o.loadCases.emplace_back();
    ramp.timeFunction=DynamicLoadTimeFunction::Ramp;
    ramp.duration=o.totalTime;
    ramp.nodalForces={{4.,12.,0.,0.}};
    const auto tables=buildDynamicTables(m,task.options,task.dynamicOptions);
    const auto sys=CasadiEquilibriumSystemBuilder::build(tables);
    task.id=1;task.hasResult=true;task.runtimeStatus="completed";
    task.dynamicResult=DynamicAnalysisService::analyze(tables,{},task.dynamicOptions);
    check(task.dynamicResult.completed,"Cycle failed");
    auto& frames=task.staticResult;
    frames.referenceModel=m;
    for(const auto& step:task.dynamicResult.steps) {
        auto& s=frames.steps.emplace_back();
        s.success=true;s.loadFactor=step.time;s.index=int(frames.steps.size());s.exitFlag=1;
        auto full=buildResultFrame(tables,sys.coordinateFunction,step.displacement,sys.dofNumber);
        full.frameForces=step.frameForces;
        s.formFindingResult=makeRuntimeResultFrame(full);
    }
    frames.completedStepCount=frames.stepCount=int(frames.steps.size());
    task.result=frames.steps.back().formFindingResult;
    return task;
}

void transientContact() {
    auto task=transientFixture();
    const auto applied=rows(task,{{"forceKey","external:all"},{"forceComponent","x"}});
    const auto drive=rows(task);
    check(applied.size()==13 && drive.size()==13,"Expected 13 accepted output frames");
    const auto& options=task.dynamicOptions;
    const auto patch=options.robotDynamics["surfaceContacts"].toArray().first().toObject();
    auto contact=[&](QString side) {
        const auto key=QString("bodyContact:%1").arg(patch[side].toInt());
        return rows(task,{{"forceKey",key},{"forceComponent","y"}});
    };
    auto a=contact("slaveBody"),b=contact("masterBody");
    bool compressed=false;
    for(int i=0;i<13;++i) {
        near(at(applied,i,1),double(i));
        near(at(drive,i,1),task.dynamicResult.motorHistory.at(0).samples.at(i)[5]);
        near(at(a,i,1),-at(b,i,1));
        compressed|=at(a,i,1)>1.;
    }
    check(compressed,"Expected a positive contact force");
    auto opened=reloaded(task);
    const auto saved=rows(opened,{{"forceKey","case:1"},{"forceComponent","x"}});
    near(at(saved,6,1),6.);near(at(saved,12,1),12.);
}

void drivenLoadSums() {
    // Two spans (2 m, 1 m) give three distinct supports. Selecting the
    // first and last must not silently fall back to the all-support sum.
    Model m;
    m.addSingleNode("left",{});
    m.addSingleNode("middle",{2,0,0});
    m.addSingleNode("right",{3,0,0});
    m.addSupportConstraint("A",1,{true,true,true},{});
    m.addSupportConstraint("B",2,{true,true,true},{2,0,0});
    const int drive=m.addSupportConstraint("C",3,{true,true,true},{3,0,0});
    const int ab=m.addElement("AB",1,2,1,"Cable",1000.,2.);
    const int bc=m.addElement("BC",2,3,1,"Cable",1000.,1.);
    const int g1=m.addLoadGroup("point"),g2=m.addLoadGroup("distributed");
    const int p=m.addPointLoad("Px",1,g1,{3,0,0}),q=m.addPointLoad("Py",3,g1,{0,4,0});
    using Line=gt::model::LineLoadTargetKind;
    const int w=m.addLineLoad("wz",Line::LineElement,ab,g2,{0,0,-6});
    const int v=m.addLineLoad("wy",Line::LineElement,bc,g2,{0,-4,0});
    const int off=m.addPointLoad("inactive",2,m.addLoadGroup("unused"),{100,0,0});
    check(drive>0 && ab>0 && bc>0 && p>0 && q>0 && w>0 && v>0 && off>0,"Drive input fixture");
    auto task=makeDrivenSimulationTask(1,"Oblique support drive");
    auto& opt=task.drivenOptions;
    opt.driverMode="support";opt.stepCount=5;opt.activeLoadGroupIds={g1,g2};
    opt.drivenSupportRanges.push_back({drive,V(.06,.08,0),1,5});
    opt.solverAlgorithm="damped_newton";opt.autoResidualTolerance=false;
    opt.residualTolerance=1.e-8;opt.stepTolerance=1.e-13;
    task.drivenResult=DrivenSimulationService::run(m,{},opt);
    check(task.drivenResult.completedStepCount==5,"Driven loads did not converge");
    task.hasResult=true;task.runtimeStatus="completed";
    task.result=task.drivenResult.steps.back().formFindingResult;
    const auto saved=reloaded(task);
    auto key=[](QString kind,int id){return kind+":"+QString::number(id);};
    auto sum=[&](const Arr& keys,QString component="norm"){
        return rows(saved,{{"forceKeys",keys},{"forceComponent",component},
                           {"nodeId",3},{"referenceId",2},{"component","y"}});
    };
    auto one=[&](QString source,QString component){
        return rows(saved,{{"forceKey",source},{"forceComponent",component},
                           {"nodeId",1},{"referenceId",3},{"component","x"}});
    };
    const auto point=sum({key("point",p),key("point",q)});
    const auto line=sum({key("line",w),key("line",v)});
    const auto group=sum({key("group",g1),key("group",g2)});
    const auto pair=sum({"support:1","support:3"});
    const auto reaction=one("support:2","y");
    const auto px=one(key("point",p),"x"),wz=one(key("line",w),"z");
    const auto nodal=sum({"external:1","external:3"});
    check(point.size()==5 && line.size()==5 && pair.size()==5,"Lost driven steps on reload");
    for(int i=0;i<5;++i) {
        const double f=i/4.;
        const V dir(1.+.06*f,.08*f,0.);
        const V axial=1000.*(dir.norm()-1.)*dir.normalized();
        // Applied nodal loads after integration are (3,0,-6),
        // (0,-2,-6) and (0,2,0). Take norms only after vector addition.
        near(at(reaction,i,0),-.06*f,1.e-7);
        near(at(pair,i,0),.08*f,1.e-7);
        near(at(reaction,i,1),2.-axial.y(),1.e-5);
        near(at(pair,i,1),(V(-3,-2,6)+axial).norm(),1.e-5);
        near(at(px,i,1),3.);near(at(wz,i,1),-12.);
        near(at(point,i,1),5.);near(at(line,i,1),std::hypot(4.,12.));
        near(at(group,i,1),std::hypot(3.,12.));near(at(nodal,i,1),7.);
    }
    const V total(3,0,-12);
    for(int j=0;j<3;++j) {
        const auto dim=QString("xyz").mid(j,1);
        const auto applied=one("external:all",dim),all=one("support:all",dim);
        const auto selected=sum({"support:1","support:2","support:3"},dim);
        for(int i=0;i<5;++i) {
            near(at(applied,i,1),total[j]);
            near(at(all,i,1)+at(applied,i,1),0.,1.e-5);
            near(at(selected,i,1),at(all,i,1),1.e-7);
        }
    }
    for(const auto& bad:std::vector<Obj>{
            {{"forceKeys",Arr{}}},{{"forceKeys","support:1"}},
            {{"forceKeys",Arr{"support:1","support:1"}}},
            {{"forceKeys",Arr{"support:1","support:all"}}},
            {{"forceKeys",Arr{"support:1","support:999"}}},
            {{"forceKeys",Arr{"support:1","external:1"}}},
            {{"forceKeys",Arr{key("point",p),key("line",v)}}},
            {{"forceKeys",Arr{key("point",q),key("point",off)}}},
            {{"forceKeys",Arr{"support:1","support:2"}},{"forceKey","support:3"}}}) {
        bool rejected=false;
        try { rows(saved,bad); } catch(const std::invalid_argument&) {rejected=true;}
        check(rejected,"Invalid or ambiguous force sum accepted");
    }
}

void supportCycle() {
    Model m;
    auto task=makeGuideTask(m,101);
    task.drivenResult=DrivenSimulationService::run(m,{},task.drivenOptions);
    check(task.drivenResult.completedStepCount==202,"Outward and return runs must converge");
    task.hasResult=true;task.runtimeStatus="completed";
    task.result=task.drivenResult.steps.back().formFindingResult;
    const auto defaults=fd::catalog(task,m)["defaults"].toObject();
    check(defaults["nodeId"]==5 && defaults["component"]=="z" && defaults["forceKey"]=="support:5"
          && defaults["forceComponent"]=="z","Automatic support site, force and axis");
    const auto data=rows(task);
    check(data.size()==202,"Cycle frame count");
    check(at(data,50,1)>at(data,151,1),"Lost friction hysteresis");
    check(at(data,100,0)>.139 && std::abs(at(data,201,0))<.001,"Lost reversal");
    for(int i=0;i<int(data.size());++i) {
        near(at(data,i,0),.14*std::min(i,201-i)/100.,1.e-6);
        const auto& frame=task.drivenResult.steps.at(i).formFindingResult;
        const auto it=std::find_if(frame.frameForces.begin(),frame.frameForces.end(),[](const FrameForce& f) {
            return f.kind==FrameForce::Kind::Support && f.a==5;
        });
        check(it!=frame.frameForces.end(),"Missing site reaction in original frame");
        near(at(data,i,1),it->value.z());
        // Recover both tangents and the arc independently of the AD graph.
        // A polyline-only postprocessor would report compression for this cable.
        const auto& xyz=frame.solvedSubnodeCoords;
        const V ca=xyz.at(5)-xyz.at(2), cb=xyz.at(5)-xyz.at(3);
        constexpr double R=.012;
        const double wrap=std::atan2(ca.y(),ca.z())+std::atan2(cb.y(),-cb.z())+
                          std::asin(R/ca.norm())+std::asin(R/cb.norm());
        const double length=std::sqrt(ca.squaredNorm()-R*R)+std::sqrt(cb.squaredNorm()-R*R)+R*wrap;
        near(frame.elementForces.at(0),6900.*std::max(0.,length/.35-1.),1.e-6);
    }
    auto opened=reloaded(task);
    const auto reread=rows(opened);
    check(reread.size()==202 && opened.drivenOptions.returnToStart,"Reopen support cycle");
    near(at(reread,50,1),at(data,50,1),1.e-6);
    double total=0.;int n=0;
    for(const auto& f:fd::catalog(opened,m)["forces"].toArray()) {
        auto item=f.toObject();
        if(item["kind"]=="normal") {
            total+=at(rows(opened,{{"forceKey",item["key"]}}),50,1);
            ++n;
        }
    }
    check(n==4 && total>0.,"Missing saved surface reactions");
    // The guide is straight along Z. Normal channels must sum to the Y
    // resultant, including their independently serialized contributions.
    const auto normal=rows(opened,{{"forceKey","bodyContact:2"},{"forceComponent","y"}});
    near(total,at(normal,50,1),1.e-5);

    // A 35 mm output increment spans several cylinder radii. Restart at a
    // subnanometre clearance to exercise the closing tangent and substeps.
    auto coarse=makeGuideTask(m,5);
    auto& opt=coarse.drivenOptions;
    auto tracks=opt.contactOptions["surfaceContacts"].toArray();
    for(int i=0;i<tracks.size();++i) {
        auto p=tracks[i].toObject();
        const double y=m.findSubnode(9+i)->preciseLocalCoord.y()-.0065-5.e-10;
        auto pair=p["surfacePair"].toObject();
        auto master=pair["master"].toObject();
        master["points"]=Arr{Arr{-.16,y},Arr{.16,y}};
        pair["master"]=master;
        p["surfacePair"]=pair;
        tracks[i]=p;
    }
    opt.contactOptions["surfaceContacts"]=tracks;
    const auto coarseResult=DrivenSimulationService::run(m,{},opt);
    check(coarseResult.completedStepCount==10,"Coarse step continuation failed");
    for(int i=0;i<10;++i) {
        const auto& frame=coarseResult.steps.at(i).formFindingResult;
        check(frame.elementForces.at(0)>1.,"Lost contact on tangent initial configuration");
        near(frame.elementForces.at(0),task.drivenResult.steps.at(i<5?i*25:101+(i-5)*25)
             .formFindingResult.elementForces.at(0),.001);
    }
}
}

int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        staticHistory();dynamicHistory();drivenLoadSums();supportCycle();transientContact();
        std::cout<<"Force-displacement tests passed\n";
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<'\n';return 1;
    }
    return 0;
}
