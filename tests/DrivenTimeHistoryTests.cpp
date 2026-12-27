// tests/run_solid_modeling_integration_tests.py --source tests/DrivenTimeHistoryTests.cpp
#include "analysis/DrivenSimulationService.h"
#include "analysis/ForceDisplacement.h"
#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <source_location>
namespace {
using namespace gt::analysis;
void check(bool ok, std::source_location loc=std::source_location::current()) {
    if(!ok) throw std::runtime_error("Failed check at line "+std::to_string(loc.line()));
}
void near(double a,double b,double tol,std::source_location loc=std::source_location::current()){
    if(!(std::abs(a-b)<tol)) {
        std::cerr<<"got "<<a<<" expected "<<b<<std::endl;
        check(false,loc);
    }
}
void massDrive() {
    gt::model::GuiModel m;
    m.addSingleNode("base",{},1.f);
    m.addSingleNode("mass",{0,0,1},2.f);
    m.addSupportConstraint("base",1,{true,true,true},{});
    int s=m.addSupportConstraint("vertical",2,{true,true,true},{0,0,1});
    int cable=m.addElement("spring",1,2,1,"Cable",1000.,1.);
    check(s>0 && cable>0);
    auto task=makeDrivenSimulationTask(1,"Mass test");
    auto& o=task.drivenOptions;
    o.driverMode="support";o.stepCount=11;o.returnToStart=true;
    o.drivenSupportRanges.push_back({s,{0.,0.,.1},1,11});
    o.dynamicDrive={{"enabled",true},{"duration",.2},{"timeStep",.001},{"outputEveryNSteps",5},
                    {"massDamping",.4},{"smooth",true}};
    o.residualTolerance=1.e-7;o.autoResidualTolerance=false;
    task.drivenResult=DrivenSimulationService::run(m,{},o);
    const auto& r=task.drivenResult;
    check(r.completedStepCount==81 && r.stepCount==81);
    task.hasResult=true;
    const auto curve=fd::curve(task,m,{});
    const auto data=curve["rows"].toArray();
    check(data.size()==81 && curve["columnsEn"].toArray().at(2).toString()=="Time (s)");
    for(int i=0;i<=80;++i) {
        auto row=data[i].toArray();
        double t=.005*i,u=std::min(t,.4-t)/.2;
        double x=.1*u*u*u*(10.+u*(-15.+6.*u));
        double v=.5*30.*u*u*(1.-u)*(1.-u)*(t>.2?-1.:1.);
        double a=2.5*60.*u*(1.-u)*(1.-2.*u);
        near(row[2].toDouble(),t,1.e-9);
        near(row[0].toDouble(),x,1.e-8);
        near(row[1].toDouble(),1000.*x+2.*(a+.4*v),2.e-4);
        near(r.steps[i].kineticEnergy,v*v,1.e-6);
    }
    o.dynamicDrive["timeStep"]=.0031;
    o.dynamicDrive["outputEveryNSteps"]=14;
    auto off=DrivenSimulationService::run(m,{},o);
    check(off.completedStepCount==12);
    near(off.steps.at(5).time,.2,1.e-8);
    near(off.steps.back().time,.4,1.e-8);
    o.dynamicDrive["enabled"]=false;
    auto q=DrivenSimulationService::run(m,{},o);
    check(q.completedStepCount==22 && q.steps[5].time<0.);
    std::cout<<"Prescribed inertia, spring, damping, exact turnaround OK\n";
}
void contactSubsteps() {
    gt::model::GuiModel m;
    m.addSingleNode("support",{0,0,2},1.f);
    m.addSingleNode("mass",{0,0,1},1.f);
    const int drive=m.addSupportConstraint("drive",1,{true,true,true},{0,0,2});
    check(drive>0 && m.addSupportConstraint("slide",2,{true,true,false},{0,0,1})>0);
    check(m.addElement("spring",1,2,1,"Cable",1000.,1.)>0);
    // The free vertical mass limits the contact time step even before touchdown.
    gt::model::GroundContactOptions ground;
    ground.enabled=true;
    ground.stiffness=1.e5;
    m.setGroundContactOptions(ground);
    DrivenSimulationOptions o;
    o.driverMode="support";o.stepCount=5;o.returnToStart=true;
    o.considerGroundContact=true;
    o.drivenSupportRanges.push_back({drive,{0.,0.,.001},1,5});
    o.dynamicDrive={{"enabled",true},{"duration",.004},{"timeStep",.001},{"outputEveryNSteps",2}};
    const auto run=[&](DrivenSimulationOptions options) {
        int steps=0,total=0;
        options.statusCallback=[&](const DrivenSimulationStatus& status) {
            if(status.stage=="dynamic_drive") {
                ++steps;
                check(status.currentStep==steps);
                total=status.totalSteps;
            }
            return false;
        };
        const auto r=DrivenSimulationService::run(m,{},options);
        check(steps==total && r.stepCount==5 && r.completedStepCount==5);
        for(int i=0;i<5;++i) near(r.steps.at(i).time,.002*i,1.e-10);
        return steps;
    };
    const int legacy=run(o);
    check(legacy>8);
    o.dynamicDrive["autoContactTimeStep"]=true;
    check(run(o)==legacy);
    o.dynamicDrive["autoContactTimeStep"]=false;
    check(run(o)==8);
    std::cout<<"Automatic contact substeps "<<legacy<<" vs 8, same output times\n";
}
void jointDrive(bool rotating) {
    gt::model::GuiModel model;
    std::vector<gt::model::GeneralizedNode> bodies(2);
    int subnode = 0;
    for (int i = 0; i < 2; ++i) {
        auto &body = bodies[i];
        body.kind = "Rigid body";
        body.id = i + 1;
        body.mass = 1.f;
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
    int id=rotating?model.addRevoluteConstraint("R",{1,2,4,5}):
                    model.addPrismaticConstraint("P",{1,2,4,5,3,6,7});
    check(support>0 && id>0);
    DrivenSimulationOptions o;
    o.driverMode="joint";o.stepCount=11;
    o.drivenJointRanges.push_back({id,rotating?"revolute":"prismatic",rotating?"angle":"translation",0.,.02,1,11});
    o.dynamicDrive={{"enabled",true},{"duration",.1},{"timeStep",.001},{"outputEveryNSteps",10}};
    auto result=DrivenSimulationService::run(model,{},o);
    check(result.completedStepCount==11 && result.steps.at(5).kineticEnergy>0.);
    const auto& q=result.steps.back().formFindingResult.solvedSubnodeCoords;
    if(rotating) near(std::abs(q.at(6).y()),std::sin(.02),1.e-6);
    else near(q.at(4).z(),.27,1.e-6);
    std::cout<<(rotating?"Revolute":"Prismatic")<<" drive OK\n";
}
void cableDrive() {
    gt::model::GuiModel m;
    m.addSingleNode("base",{},1.f);
    m.addSingleNode("mass",{1,0,0},1.f);
    m.addSupportConstraint("base",1,{true,true,true},{});
    m.addSupportConstraint("slide",2,{false,true,true},{1,0,0});
    const int id=m.addElement("spring",1,2,1,"Cable",1000.,1.);
    DrivenSimulationOptions o;
    o.driverMode="line";o.stepCount=11;o.targetElementId=id;o.targetElementIds={id};
    o.drivenElementRanges.push_back({id,0,0.,-.1,1,11});
    o.dynamicDrive={{"enabled",true},{"duration",.05},{"timeStep",.0005},{"outputEveryNSteps",10}};
    auto r=DrivenSimulationService::run(m,{},o);
    check(r.completedStepCount==11);
    near(r.steps.back().targetLength,.9,1.e-9);
    const double x=r.steps.back().formFindingResult.solvedSubnodeCoords.at(2).x();
    check(x>.901 && x<.999 && r.steps.back().kineticEnergy>0.);
    near(r.steps.back().formFindingResult.elementForces.front(),(x-.9)*1000./.9,1.e-5);
    std::cout<<"Cable trajectory and lag OK\n";
}
}
int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {massDrive();contactSubsteps();cableDrive();jointDrive(false);jointDrive(true);}
    catch(const std::exception& e) {std::cerr<<e.what()<<std::endl;return 1;}
    return 0;
}
