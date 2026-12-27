// tests/run_solid_modeling_integration_tests.py --source tests/ModelContactPropagationTests.cpp
#include "analysis/DrivenContact.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/FormFindingService.h"
#include "analysis/JointDriveTasks.h"
#include "analysis/ModelContactOptions.h"
#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <source_location>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using gt::model::GuiModel;
using O=QJsonObject;
using A=QJsonArray;
constexpr double z=.015625, penetration=.00025, stiffness=1.e5, load=stiffness*penetration;

void check(bool ok,std::source_location site=std::source_location::current()) {
    if (!ok) throw std::runtime_error("Failed check at line "+std::to_string(site.line()));
}
void near(double x,double y,double tolerance=1.e-6,std::source_location site=std::source_location::current()) {
    if (!(std::abs(x-y)<tolerance)) {
        std::cerr<<"found "<<x<<", expected "<<y<<"\n";
        check(false,site);
    }
}
struct Scene {
    GuiModel model;
    int rail=model.addCuboidNode("base",{0,0,-.0078125f},.125,.125,.03125,2.);
    int roller=model.addCuboidNode("slider",{0,0,float(z)},.03125,.03125,.03125,1.);
    int fix(int body) {
        const auto& node=model.findGeneralizedNode(body)->subnodes.front();
        return model.addSupportConstraint("fixed",node.id,{true,true,true},node.localCoord,{true,true,true});
    }
    Scene() { check(rail>0 && roller>0 && fix(rail)>0); }
    O profile(double k=stiffness) const {
        return {{"roller",roller},{"rail",rail},{"plane","XZ"},{"radius",z+penetration},
                {"points",A{A{-.1,0.},A{.1,0.}}},{"center",A{0.,0.,z}},
                {"stiffness",k},{"dampingRatio",0.},{"mu",0.}};
    }
    O face() const {
        auto square=[](double s,double h) {
            const A a{-s,-s,h},b{s,-s,h},c{s,s,h},d{-s,s,h};
            return A{a,b,c,a,c,d};
        };
        const int site=model.findGeneralizedNode(roller)->subnodes.front().id;
        return {{"roller",roller},{"rail",rail},{"rollerSite",site},{"stiffness",.5*stiffness},
                {"facePair",O{{"master",square(.03,0.)},{"slave",square(.01,-penetration)}}}};
    }
    void settings(O value) {
        QString error;
        if (!gt::model::setModelContactOptions(model,value,&error)) throw std::runtime_error(error.toStdString());
    }
};

double reaction(const std::vector<FrameForce>& forces,int index=0) {
    int count=0;
    double value=0.;
    for (const auto& f:forces) if (f.kind==FrameForce::Kind::Surface) {
        check(f.profile>=0); // no extra automatic hull response
        if (f.profile!=index) continue;
        near(f.value.z(),f.normal,1.e-5);
        value+=f.normal;
        ++count;
    }
    check(count==1);
    return value;
}

void equilibriumAndDrives() {
    Scene s;
    const int support=s.fix(s.roller);
    O row=s.profile();
    row.remove("stiffness"); // default in the equilibrium operator
    s.settings({{"profileContacts",A{row}}});
    FormFindingOptions form;
    form.contactOptions={{"profileContacts",A{s.profile(3.*stiffness)}}};
    auto t=FormFindingModelBuilder::build(s.model,form);
    check(t.profileContacts==A{row} && t.contactMeshes.empty());
    auto sys=CasadiEquilibriumSystemBuilder::build(t);
    near(profileReactions(t,sys.initialGuess).front().normal,load);
    const auto solved=FormFindingService::run(s.model,form);
    check(solved.exitFlag>0);
    near(reaction(makeRuntimeResultFrame(solved).frameForces),load,.02);
    for (bool timed:{false,true}) {
        DrivenSimulationOptions d;
        d.driverMode="support";
        d.contactOptions=form.contactOptions;
        d.stepCount=3;
        d.autoResidualTolerance=false;
        d.residualTolerance=1.e-9;
        d.stepTolerance=1.e-12;
        d.drivenSupportRanges.push_back({support,{0.,0.,-.0001},1,3});
        d.dynamicDrive={{"enabled",timed},{"duration",.002},{"timeStep",.0001}};
        auto r=DrivenSimulationService::run(s.model,{},d);
        check(r.completedStepCount==r.stepCount && r.stepCount>=3 && !r.steps.empty());
        const double endForce=reaction(r.steps.back().formFindingResult.frameForces);
        std::cout<<(timed ? "Newmark" : "Quasistatic")<<" "<<r.completedStepCount<<"/"<<r.stepCount
                 <<", residual "<<r.steps.back().residualNorm<<", force "<<endForce<<" N\n";
        near(reaction(r.steps.front().formFindingResult.frameForces),load,.05);
        near(endForce,load+10.,.05);
    }
    s.settings({{"profileContacts",A{}}});
    check(FormFindingModelBuilder::build(s.model,form).profileContacts.empty());
    s.settings({});
    check(FormFindingModelBuilder::build(s.model,form).profileContacts==form.contactOptions["profileContacts"].toArray());
}

void history(bool automatic,bool face,bool roller) {
    Scene s;
    A rows;
    if (roller) rows.append(s.profile());
    if (face) rows.append(s.face());
    s.settings({{"profileContacts",rows},{"rigidBodyContact",automatic}});
    DynamicAnalysisOptions d;
    d.startFromCurrentState=true;
    d.analysisType="impact";
    d.totalTime=.0004;
    d.timeStep=.0001;
    d.autoContactTimeStep=false;
    d.outputEveryNSteps=1;
    d.dampingRatio=0.;
    d.robotDynamics={{"profileContacts",A{s.profile(4.*stiffness)}}};
    auto t=buildDynamicTables(s.model,{},d);
    check(t.profileContacts==rows && t.contactMeshes.empty()!=automatic);
    auto r=DynamicAnalysisService::analyze(t,{},d);
    check(r.completed && r.steps.size()==5);
    const auto& initial=r.steps.front();
    if (roller) near(reaction(initial.frameForces,0),load,.02);
    if (face) near(reaction(initial.frameForces,int(roller)),.5*load,.02);
    int base=-1;
    for (const auto& body:t.bodyRecords) if (body.nodeId==s.roller) base=body.baseIndex;
    check(base>=0);
    near(initial.acceleration[base+2],load*(int(roller)+.5*int(face)),.02);
    check(r.steps.back().velocity[base+2]>0.);
    if (face) check(reaction(r.steps.back().frameForces,int(roller))<.5*load);
}

void removedAndLegacy() {
    Scene s;
    s.fix(s.roller);
    DynamicAnalysisOptions d;
    d.startFromCurrentState=true;
    d.analysisType="impact";
    d.totalTime=.0002;
    d.timeStep=.0001;
    d.autoContactTimeStep=false;
    d.dampingRatio=0.;
    d.robotDynamics={{"profileContacts",A{s.profile()}}};
    s.settings({{"profileContacts",A{}}});
    FormFindingOptions form;
    for (const auto& body:s.model.generalizedNodes())
        for (const auto& site:body.subnodes) form.additionalReferencedSubnodeIds.push_back(site.id);
    const auto t=buildDynamicTables(s.model,form,d);
    check(t.profileContacts.empty());
    const auto r=DynamicAnalysisService::analyze(t,{},d);
    check(r.completed);
    for (const auto& step:r.steps)
        for (const auto& f:step.frameForces) check(f.kind!=FrameForce::Kind::Surface);
    s.settings({{"rigidBodyContact",false}});
    d.rigidBodyContact=true;
    const auto legacy=buildDynamicTables(s.model,{},d);
    check(legacy.contactMeshes.size()==2);
    near(reaction(DynamicAnalysisService::analyze(legacy,{},d).steps.at(0).frameForces),load,.02);
}
void pulleyInheritance() {
    GuiModel m;
    std::vector<int> ids;
    for (const auto& p:{QVector3D(-1.,0.,0.),QVector3D(0.,1.,0.),QVector3D(1.,0.,0.)}) {
        m.addSingleNode("site",p,1.);
        ids.push_back(m.generalizedNodes().back().subnodes.front().id);
    }
    const int first=m.addElement("first",ids,1,"Cable",1.e4,2.8);
    const int second=m.addElement("second",ids,1,"Cable",1.e4,2.8);
    const O section{{"pulleyRadius",.1},{"pulleyPlane","XY"},{"pulleySide",1}};
    for (int id:{first,second}) check(m.setLineElementSection(id,"cable","fixture",section));
    const O wheel{{"elementId",first},{"radius",.22},{"side",1}};
    DynamicAnalysisOptions d;
    d.robotDynamics={{"pulleys",A{wheel}}};
    const auto legacy=buildDynamicTables(m,{},d);
    check(legacy.pulleys.size()==2 && legacy.pulleys.first().toObject()==wheel);
    check(legacy.pulleys.last().toObject().value("elementId").toInt()==second);
    const O replacement{{"elementId",first},{"radius",.3},{"side",1}};
    QString error;
    for (const A& rows:{A{replacement},A{}}) {
        check(gt::model::setModelContactOptions(m,{{"pulleys",rows}},&error));
        check(FormFindingModelBuilder::build(m).pulleys==rows);
        check(buildDynamicTables(m,{},d).pulleys==rows);
    }
    check(gt::model::setModelContactOptions(m,{},&error));
    check(buildDynamicTables(m,{},d).pulleys==legacy.pulleys);
}
} // namespace

int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        equilibriumAndDrives();
        history(false,false,true);
        history(true,false,true);
        history(false,true,false);
        history(true,true,true);
        removedAndLegacy();
        pulleyInheritance();
        std::cout<<"Model contact propagation regressions passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<"\n";
        return 1;
    }
}
