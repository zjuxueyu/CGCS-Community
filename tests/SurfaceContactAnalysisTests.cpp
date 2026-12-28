// tests/run_solid_modeling_integration_tests.py --source tests/SurfaceContactAnalysisTests.cpp
// Use picked native bodies and the public services. The reference is the
// one-dimensional penalty law of a sphere on the interior of a flat plate.
#include "analysis/AnalysisTaskTypes.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/ContactRateProjection.h"
#include "analysis/DrivenContact.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/FormFindingService.h"
#include "analysis/JointDriveTasks.h"
#include "analysis/ModelContactOptions.h"
#include "analysis/MechanismSettings.h"
#include "model/ContactPairPick.h"
#include "model/FaceSelection.h"
#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using A=QJsonArray;
using O=QJsonObject;
constexpr double radius=1./32., compression=1./4096., k=131072., force=k*compression;
// Dynamics smooths the onset over 2e-5 R. Once fully compressed, this
// C1 law shifts the linear penalty by one half of that depth (0.04096 N).
constexpr double onsetShift=k*1.e-5*radius;

void check(bool ok,const char* why) {
    if (!ok) throw std::runtime_error(why);
}
void near(double actual,double expected,double tolerance,const char* why) {
    if (!(std::abs(actual-expected)<tolerance)) {
        std::cerr<<why<<": "<<actual<<", expected "<<expected<<'\n';
        throw std::runtime_error(why);
    }
}
O options(const O& row) { return {{"surfaceContacts",A{row}}}; }

struct Scene {
    gt::model::GuiModel model;
    int base=model.addCuboidNode("base",{0,0,-.015625f},.25,.25,.03125,2.);
    int ball=model.addSphereNode("ball",{.015625f,0,float(radius-compression)},radius,8,16,1.);
    int center=model.findGeneralizedNode(ball)->subnodes.front().id;
    O row;
    Scene(bool automatic=false) {
        hold(base,true);
        QString error;
        row=gt::model::contactFromPick(model,ball,8,base,2,
            {{"stiffness",k},{"mu",0.},{"dampingRatio",0.}},&error);
        if (!error.isEmpty()) throw std::runtime_error(error.toStdString());
        const auto pair=row.value("surfacePair").toObject();
        check(pair["slave"].toObject()["kind"]=="sphere" && pair["master"].toObject()["kind"]=="plane",
              "automatic finite plane / sphere selection");
        check(row["slaveBody"]==ball && row["masterBody"]==base,"picked surface body mapping");
        const auto picked=row["pick"].toObject();
        check(picked["master"]==2 && picked["slave"]==8,"picked triangle order");
        const auto xyz=pair["slave"].toObject()["center"].toArray();
        check(xyz.size()==3,"missing sphere centre");
        near(xyz[0].toDouble(),.015625,1.e-7,"sphere centre x");
        near(xyz[1].toDouble(),0.,1.e-7,"sphere centre y");
        near(xyz[2].toDouble(),radius-compression,1.e-7,"sphere centre z");
        auto settings=options(row);
        settings["rigidBodyContact"]=automatic;
        if (!gt::model::setModelContactOptions(model,settings,&error))
            throw std::runtime_error(error.toStdString());
    }
    int hold(int body,bool vertical) {
        const auto& site=model.findGeneralizedNode(body)->subnodes.front();
        const auto id=model.addSupportConstraint("guide",site.id,{true,true,vertical},site.localCoord,{true,true,true});
        check(id>0,"create support");
        return id;
    }
    void copyPair() {
        // Imported analytic definitions do not have the viewport pick IDs
        // checked by the editor. Exercise this independent solver path.
        row.remove("pick");
        auto settings = model.modelContactOptions();
        settings["surfaceContacts"] = A{row, row};
        QString error;
        if (!gt::model::setModelContactOptions(model,settings,&error))
            throw std::runtime_error(error.toStdString());
    }
    O taskOnly() {
        QString error;
        if (!gt::model::setModelContactOptions(model,{},&error))
            throw std::runtime_error(error.toStdString());
        return options(row);
    }
    O differentTask() const {
        auto other=row;
        other["stiffness"]=4.*k;
        return options(other);
    }
    double reaction(const std::vector<FrameForce>& forces) const {
        int count=0;
        double total=0.;
        for (const auto& f:forces) if (f.kind==FrameForce::Kind::Surface) {
            check(f.pairIndex==0 && f.a==ball && f.b==base,"wrong identity or duplicate hull response");
            near(f.value.z(),f.normal,1.e-5,"surface force direction");
            total+=f.normal;
            ++count;
        }
        check(count==1,"one aggregated surface force per contact");
        return total;
    }
};

void validation() {
    Scene s;
    validateDrivenContactOptions(options(s.row));
    check(validateMechanismSettings(options(s.row),&s.model,false).isEmpty(),"task validator rejected valid surface");
    auto reject=[&](O row,const char* why) {
        QString error;
        const auto before=s.model.modelContactOptions();
        check(!validateMechanismSettings(options(row),&s.model,false).isEmpty(),why);
        check(!gt::model::setModelContactOptions(s.model,options(row),&error) && !error.isEmpty(),why);
        check(s.model.modelContactOptions()==before,"bad edit changed existing contact");
    };
    auto row=s.row;
    row["slaveBody"]=s.base;
    reject(row,"self contact accepted");
    row=s.row; row["masterBody"]=s.base+s.ball+1;
    reject(row,"missing body accepted");
    row=s.row; row["contactMethod"]="augmented_lagrange";
    reject(row,"unknown contact method accepted");
    row=s.row; row["contactMethod"]=false;
    reject(row,"non-string contact method accepted");
    row=s.row; row["dampingRatio"]=5.1;
    reject(row,"invalid damping accepted");
    row=s.row; row["points"]=A{A{0.,0.},A{1.,0.}};
    reject(row,"mixed geometry accepted");
    row=s.row;
    auto pair=row.value("surfacePair").toObject();
    auto slave=pair.value("slave").toObject();
    slave["radius"]=0.;
    pair["slave"]=slave;
    row["surfacePair"]=pair;
    reject(row,"zero sphere accepted");
    row=s.row;
    pair=row.value("surfacePair").toObject();
    pair["master"]=O{{"kind","mesh"},{"triangles",A{A{0.,0.,0.}}}};
    row["surfacePair"]=pair;
    reject(row,"incomplete triangle accepted");
    row=s.row;
    pair=row.value("surfacePair").toObject();
    auto master=pair.value("master").toObject();
    master["kind"]="unknown";
    pair["master"]=master;
    row["surfacePair"]=pair;
    reject(row,"unknown analytic type accepted");
    master["kind"]="cylinder";
    master["axis"]=A{0,0,1};
    master["center"]=A{0,0,0};
    master["radius"]=radius;
    master["range"]=A{.01,-.01};
    pair["master"]=master;
    row["surfacePair"]=pair;
    reject(row,"triangles masked invalid cylinder range");
    s.model.findGeneralizedNodeMutable(s.base)->meshVertices.front().setX(-.2f);
    check(!gt::model::checkFaceReferences(s.model,options(s.row)).isEmpty(),"stale picked surface");
    bool rejected=false;
    try { (void)FormFindingModelBuilder::build(s.model,{}); }
    catch(const std::invalid_argument&) { rejected=true; }
    check(rejected,"stale mesh reached the solver");
}

void equilibrium(bool loaded, bool duplicate=false) {
    Scene s;
    if (duplicate) s.copyPair();
    s.hold(s.ball,!loaded);
    auto form=loaded ? defaultStaticOptions() : FormFindingOptions{};
    form.contactOptions=s.differentTask();
    form.solverAlgorithm="damped_newton";
    form.autoResidualTolerance=false;
    form.residualTolerance=1.e-8;
    form.stepTolerance=1.e-12;
    const double target=loaded?1.5*force:force;
    if (loaded) {
        const int group=s.model.addLoadGroup("load");
        check(s.model.addPointLoad("vertical",s.center,group,{0,0,float(-target)})>0,"static load");
        form.activeLoadGroupIds.push_back(group);
    }
    const auto t=FormFindingModelBuilder::build(s.model,form);
    check(t.surfaceContacts==(duplicate?A{s.row,s.row}:A{s.row}) && t.contactMeshes.empty(),
          "resolve model surface before collecting DOFs");
    const auto solved=FormFindingService::run(s.model,form);
    check(solved.exitFlag>0,"equilibrium convergence");
    const double normal=s.reaction(makeRuntimeResultFrame(solved).frameForces);
    near(normal,target,.005,"equilibrium reaction");
    near(solved.solvedSubnodeCoords.at(s.center).z(),radius-target/k,1.e-7,"equilibrium displacement");
    std::cout<<(loaded?"static":"form")<<" "<<normal<<" N\n";
}

void obliqueImpactProjection() {
    // Two supporting planes with correlated normal responses. Testing only
    // for non-closing speeds would terminate after one sweep and add energy.
    const Eigen::Vector2d n(1.,0.),m(.8,.6);
    Eigen::VectorXd incoming(2);
    incoming<<-1.,-1./3.;
    // A second facet with a marginally stricter bound must unload the first.
    std::vector<contact_rate::Mode> duplicate{{n,n,1.},{n,n,1.000001}};
    Eigen::VectorXd v=incoming,a=Eigen::VectorXd::Zero(2);
    contact_rate::project(duplicate,.001,v,a);
    near(duplicate.front().impulse,0.,1.e-12,"redundant witness must release");
    near(n.dot(v),1.000001,1.e-10,"active bound on duplicate witnesses");
    for(double target:{1.,0.}) {
        std::vector<contact_rate::Mode> modes{{n,n,target},{m,m,target}};
        Eigen::VectorXd velocity=incoming,acceleration=1000.*incoming;
        contact_rate::project(modes,.001,velocity,acceleration);
        near(n.dot(velocity),target,2.e-9,"first complementary outgoing velocity");
        near(m.dot(velocity),target,2.e-9,"second complementary outgoing velocity");
        if(target>0.) near(velocity.squaredNorm(),incoming.squaredNorm(),5.e-9,"elastic corner energy");
        else near(acceleration.norm(),0.,3.e-6,"supported acceleration");
    }
}

void augmentedEquilibrium() {
    Scene s;
    s.hold(s.ball,false);
    s.row["contactMethod"]="augmented_lagrangian";
    QString error;
    check(gt::model::setModelContactOptions(s.model,options(s.row),&error),"set augmented contact");
    auto form=defaultStaticOptions();
    form.solverAlgorithm="damped_newton";
    form.autoResidualTolerance=false;
    form.residualTolerance=1.e-8;
    form.stepTolerance=1.e-12;
    const double target=1.5*force;
    const int group=s.model.addLoadGroup("vertical");
    check(s.model.addPointLoad("weight",s.center,group,{0,0,float(-target)})>0,"apply weight");
    form.activeLoadGroupIds.push_back(group);
    const auto result=FormFindingService::run(s.model,form);
    check(result.exitFlag>0,"augmented contact equilibrium");
    near(result.solvedSubnodeCoords.at(s.center).z(),radius,1.e-6,"augmented penetration");
    near(s.reaction(makeRuntimeResultFrame(result).frameForces),target,.005,"augmented reaction");
    const auto& tables=result.tables;
    const auto stored=tables.surfaceContacts.at(0).toObject()["_al"].toArray();
    check(!stored.isEmpty() && !s.model.modelContactOptions()["surfaceContacts"].toArray().at(0)
               .toObject().contains("_al"),"multipliers belong only to the equilibrium state");
    auto settings=options(s.row);
    setDrivenContactReference(settings,tables,result.solution);
    check(settings["surfaceContacts"].toArray().at(0).toObject()["_al"].toArray()==stored,
          "initial multiplier transfer");
    const auto system=CasadiEquilibriumSystemBuilder::build(tables);
    const auto index=std::find_if(tables.bodyRecords.begin(),tables.bodyRecords.end(),
                                  [&](const BodyRecord& b){return b.nodeId==s.ball;});
    check(index!=tables.bodyRecords.end(),"missing sphere in contact equilibrium");
    const int z=index->baseIndex+2;
    auto plus=result.solution, minus=result.solution;
    plus[z]+=1.e-7;
    minus[z]-=1.e-7;
    const auto slope=(system.residualFunction(plus)[z]-system.residualFunction(minus)[z])/2.e-7;
    near(system.jacobianFunction(result.solution)(z,z),slope,.1,"augmented contact tangent");
    plus[z]+=.01;
    near(s.reaction(surfaceReactions(tables,plus)),0.,1.e-8,"release after separation");
    std::cout<<"augmented contact "<<target<<" N, gap "<<result.solvedSubnodeCoords.at(s.center).z()-radius<<" m\n";
}

void drive(bool timed,bool taskOnly=false) {
    Scene s;
    const int support=s.hold(s.ball,true);
    DrivenSimulationOptions d;
    d.driverMode="support";
    d.stepCount=3;
    d.solverAlgorithm="damped_newton";
    d.autoResidualTolerance=false;
    d.residualTolerance=1.e-8;
    d.stepTolerance=1.e-12;
    d.contactOptions=taskOnly?s.taskOnly():s.differentTask();
    d.drivenSupportRanges.push_back({support,{0.,0.,-compression},1,3});
    d.dynamicDrive={{"enabled",timed},{"duration",.002},{"timeStep",.0001},{"outputEveryNSteps",5}};
    const auto r=DrivenSimulationService::run(s.model,{},d);
    check(r.stepCount>=3 && r.completedStepCount==r.stepCount,"incomplete support drive");
    const auto& last=r.steps.back();
    const double shift=timed?onsetShift:0.;
    near(s.reaction(r.steps.front().formFindingResult.frameForces),force-shift,.005,"initial drive reaction");
    near(s.reaction(last.formFindingResult.frameForces),2.*force-shift,.005,"final drive reaction");
    if (timed) near(last.time,.002,1.e-10,"time axis");
    std::cout<<(timed?"timed":"quasistatic")<<" "<<r.completedStepCount<<" frames\n";
}

void timedFriction(bool explicitMu) {
    Scene s;
    const int support=s.hold(s.ball,true);
    if (!explicitMu) s.row.remove("mu");
    QString why;
    check(gt::model::setModelContactOptions(s.model,options(s.row),&why),"configure sliding sphere");
    DrivenSimulationOptions d;
    d.driverMode="support";
    d.stepCount=3;
    d.solverAlgorithm="damped_newton";
    d.autoResidualTolerance=false;
    d.residualTolerance=1.e-8;
    d.stepTolerance=1.e-12;
    d.drivenSupportRanges.push_back({support,{.001,0.,0.},1,3});
    d.dynamicDrive={{"enabled",true},{"duration",.002},{"timeStep",.0001},{"outputEveryNSteps",5},
                    {"frictionMu",.25}};
    const auto r=DrivenSimulationService::run(s.model,{},d);
    check(r.completedStepCount==5,"incomplete friction drive");
    const auto& rows=r.steps.at(2).formFindingResult.frameForces;
    const double normal=s.reaction(rows);
    near(normal,force-onsetShift,.005,"sliding sphere normal load");
    for (const auto& f:rows) if (f.kind==FrameForce::Kind::Surface)
        near(f.value.x()/normal,explicitMu ? 0. : -.25,1.e-3,"timed drive friction and pair precedence");
}

void unifiedSlidingDrive() {
    Scene s;
    const int support=s.hold(s.ball,false);
    s.row["contactMethod"]="augmented_lagrangian";
    s.row.remove("mu");
    auto settings=options(s.row);
    settings["unifiedContact"]=true;
    QString why;
    check(gt::model::setModelContactOptions(s.model,settings,&why),"unified sliding sphere");
    const int group=s.model.addLoadGroup("normal");
    check(s.model.addPointLoad("normal",s.center,group,{0,0,-32.f})>0,"normal load");
    DrivenSimulationOptions d;
    d.activeLoadGroupIds.push_back(group);
    d.driverMode="support";
    d.stepCount=3;
    d.solverAlgorithm="damped_newton";
    d.autoResidualTolerance=false;
    d.residualTolerance=1.e-8;
    d.stepTolerance=1.e-12;
    d.drivenSupportRanges.push_back({support,{.001,0.,0.},1,3});
    d.dynamicDrive={{"enabled",true},{"smooth",false},{"duration",.002},{"timeStep",.0001},
                    {"outputEveryNSteps",5},{"frictionMu",.25}};
    const auto r=DrivenSimulationService::run(s.model,{},d);
    check(r.completedStepCount==5,"unified sliding drive");
    const auto& rows=r.steps.at(2).formFindingResult.frameForces;
    near(s.reaction(rows),32.,.01,"unified normal load");
    double drive=0.;
    for(const auto& f:rows) {
        if(f.kind==FrameForce::Kind::Surface) near(f.value.x(),-8.,.01,"sliding traction");
        if(f.kind==FrameForce::Kind::Support && f.a==s.center) drive+=f.value.x();
    }
    near(drive,8.,.01,"support effort opposite to friction");
}

void augmentedDrop(double ratio) {
    Scene s;
    s.row["contactMethod"]="augmented_lagrangian";
    s.row["dampingRatio"]=ratio;
    QString error;
    check(gt::model::setModelContactOptions(s.model,options(s.row),&error),"set augmented surface");
    DynamicAnalysisOptions d;
    d.startFromCurrentState=true;
    d.analysisType="impact";
    d.timeStep=.001;
    d.totalTime=.006;
    d.outputEveryNSteps=1;
    d.autoContactTimeStep=true;
    const auto t=buildDynamicTables(s.model,{},d);
    const auto it=std::find_if(t.bodyRecords.begin(),t.bodyRecords.end(),
                                 [&](const BodyRecord& b){return b.nodeId==s.ball;});
    check(it!=t.bodyRecords.end(),"augmented drop sphere");
    const auto system=CasadiEquilibriumSystemBuilder::build(t);
    const int z=it->baseIndex+2;
    d.initialCondition.rawDisplacement=gt::math::Vector::Zero(system.dofNumber);
    d.initialCondition.rawDisplacement[z]=compression+.0015;
    d.initialCondition.rawVelocity=gt::math::Vector::Zero(system.dofNumber);
    d.initialCondition.rawVelocity[z]=-1.;
    auto r=DynamicAnalysisService::analyze(t,{},d);
    check(r.completed && r.steps.size()==7 && r.contactSubsteps==1,"augmented drop history");
    const double expected=std::exp(-std::acos(-1.)*ratio/std::sqrt(1.-ratio*ratio));
    bool contact=false;
    for(const auto& step:r.steps) {
        check(step.displacement[z]>=radius-1.01e-6,"unilateral gap tolerance");
        for(const auto& force:step.frameForces) if(force.kind==FrameForce::Kind::Surface) {
            check(force.normal>=0.,"no tensile impulse");
            contact|=force.normal>0.;
        }
        check(step.kineticEnergy<=.50001,"impact must not generate kinetic energy");
    }
    check(contact,"augmented contact reaction");
    near(r.steps.back().velocity[z],expected,1.e-5,"augmented rebound velocity");
    std::cout<<"augmented drop ratio="<<ratio<<" rebound="<<r.steps.back().velocity[z]<<std::endl;
}

void dynamic(bool automatic,bool taskOnly=false,bool duplicate=false) {
    Scene s(automatic);
    if (duplicate) s.copyPair();
    DynamicAnalysisOptions d;
    d.startFromCurrentState=true;
    d.analysisType="impact";
    d.totalTime=.0004;
    d.timeStep=.0001;
    d.autoContactTimeStep=false;
    d.outputEveryNSteps=1;
    d.dampingRatio=0.;
    d.robotDynamics=taskOnly?s.taskOnly():s.differentTask();
    const auto t=buildDynamicTables(s.model,{},d);
    check(t.surfaceContacts==(duplicate?A{s.row,s.row}:A{s.row}) && t.contactMeshes.empty()!=automatic,
          "dynamics contact dispatch");
    const auto r=DynamicAnalysisService::analyze(t,{},d);
    check(r.completed && r.steps.size()==5,"dynamic history");
    int base=-1;
    for (const auto& b:t.bodyRecords) if (b.nodeId==s.ball) base=b.baseIndex;
    check(base>=0,"missing dynamic sphere");
    const auto& initial=r.steps.front();
    near(s.reaction(initial.frameForces),force-onsetShift,.005,"dynamic reaction");
    near(initial.acceleration[base+2],force-onsetShift,.005,"unit mass acceleration");
    check(r.steps.back().velocity[base+2]>0. && s.reaction(r.steps.back().frameForces)<force-onsetShift,
          "sphere must unload on release");
    std::cout<<"dynamic hulls="<<automatic<<" a0="<<initial.acceleration[base+2]<<" m/s^2\n";
}
} // namespace

int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        validation();
        equilibrium(false);
        equilibrium(true);
        // A copied face definition must leave both stored rows intact, but
        // cannot double the contact stiffness, tangent or reaction.
        equilibrium(false,true);
        equilibrium(true,true);
        dynamic(true,false,true);
        obliqueImpactProjection();
        augmentedEquilibrium();
        augmentedDrop(0.);
        augmentedDrop(.35);
        drive(false);
        drive(true);
        timedFriction(false);
        timedFriction(true);
        unifiedSlidingDrive();
        dynamic(false);
        dynamic(true);
        // A task-level pair remains active without an automatic hull switch.
        drive(true,true);
        dynamic(false,true);
        std::cout<<"PASS surface analysis paths\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
