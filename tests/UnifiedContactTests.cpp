// tests/run_solid_modeling_integration_tests.py --source tests/UnifiedContactTests.cpp
// Physical checks through GuiModel -> buildDynamicTables -> DynamicAnalysisService.
// No direct calls to the local contact kernel or the impact projection.
#include "analysis/DynamicAnalysisService.h"
#include "analysis/JointDriveTasks.h"
#include "model/ContactPairPick.h"
#include "model/ModelContact.h"

#include <QCoreApplication>
#include <QJsonArray>
#include <QJsonObject>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using gt::math::Vector3;
using gt::model::GuiModel;
constexpr double gravity = 9.81;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void near(double actual, double expected, double tolerance, const char* message) {
    if (!(std::abs(actual-expected) <= tolerance)) {
        std::cerr << message << " got " << actual << ", expected " << expected
                  << " +/- " << tolerance << '\n';
        throw std::runtime_error(message);
    }
}

struct Scene {
    GuiModel model;
    FormFindingOptions form;
    DynamicAnalysisOptions options;

    Scene(bool weight, double dt, int steps) {
        form.considerLoads = weight;
        form.considerSelfWeight = weight;
        form.considerGroundContact = false;
        options.analysisType = "impact";
        options.startFromCurrentState = true;
        options.considerStaticLoads = weight;
        options.useJointMotors = false;
        options.autoContactTimeStep = false;
        options.outputEveryNSteps = 1;
        options.contactStiffness = 1.e5;
        options.contactDampingRatio = 0.;
        options.timeStep = dt;
        options.totalTime = steps * dt;
    }

    void floor() {
        gt::model::GroundContactOptions ground;
        ground.enabled = true;
        ground.stiffness = options.contactStiffness;
        ground.smoothWidth = 1.e-5;
        model.setGroundContactOptions(ground);
        form.considerGroundContact = true;
        options.considerGroundContact = true;
    }

    int pin(int body) const {
        const auto* node = model.findGeneralizedNode(body);
        check(node && !node->subnodes.empty(), "missing body anchor");
        return node->subnodes.front().id;
    }

    void launch(int body, std::array<double,3> speed) {
        options.resolvedVelocityImpulses.push_back({pin(body),speed,0.});
    }

    int box(QVector3D center, Vector3 size, double mass) {
        const int id = model.addCuboidNode("block",center,size.x(),size.y(),size.z(),float(mass));
        check(id > 0,"cuboid creation");
        const Vector3 I = (mass/12.)*(Vector3::Constant(size.squaredNorm())-size.cwiseProduct(size));
        auto bodies = options.robotDynamics["bodies"].toArray();
        bodies.append(QJsonObject{{"id",id},{"com",QJsonArray{0.,0.,0.}},
                                 {"inertia",QJsonArray{I.x(),I.y(),I.z(),0.,0.,0.}}});
        options.robotDynamics["bodies"] = bodies;
        return id;
    }

    SolverTables tables(double restitution) const {
        auto t = buildDynamicTables(model,form,options);
        t.modelContactOptions["unifiedContact"] = true;
        t.modelContactOptions["contactRestitution"] = restitution;
        return t;
    }

    DynamicAnalysisResult solve(const SolverTables& t) const {
        auto r = DynamicAnalysisService::analyze(t,{},options);
        if (!r.completed)
            for (const auto& warning : r.warnings) std::cerr << warning.toStdString() << '\n';
        check(r.completed && r.completedSteps == r.totalSteps && r.steps.size() > 2,
              "incomplete integration");
        near(r.steps.front().time,0.,1.e-12,"initial time");
        near(r.steps.back().time,options.totalTime,1.e-10,"final time");
        for (const auto& frame : r.steps)
            check(frame.displacement.allFinite() && frame.velocity.allFinite() &&
                  frame.acceleration.allFinite() && std::isfinite(frame.kineticEnergy),
                  "nonfinite trajectory");
        return r;
    }
};

int base(const SolverTables& t, int id) {
    for (const auto& b : t.bodyRecords)
        if (b.nodeId == id && b.baseIndex >= 0) return b.baseIndex;
    throw std::runtime_error("missing translational DOFs");
}

// The sphere is released from rest. With no tangential motion, the first
// rebound apex is e^2 times the release height. Stop before a second hit.
void drop(double restitution) {
    constexpr double radius = 1./32., height = 1./128.;
    Scene s(true,.00025,320);
    const int plate = s.model.addCuboidNode("plate",{0,0,-.015625f},.25,.25,.03125,2.f);
    const int ball = s.model.addSphereNode("ball",{0,0,float(radius+height)},radius,8,16,1.f);
    const auto& anchor = s.model.findGeneralizedNode(plate)->subnodes.front();
    check(s.model.addSupportConstraint("hold",anchor.id,{true,true,true},anchor.localCoord,
                                      {true,true,true}) > 0,"plate support");
    QString error;
    const auto row = gt::model::contactFromPick(s.model,ball,8,plate,2,
        {{"stiffness",1.e5},{"mu",0.},{"dampingRatio",0.}},&error);
    if (!error.isEmpty() || !gt::model::setModelContactOptions(
            s.model,{{"surfaceContacts",QJsonArray{row}}},&error))
        throw std::runtime_error(error.toStdString());
    const auto t = s.tables(restitution);
    check(t.surfaceContacts.size() == 1 && t.contactMeshes.empty(),"selected pair dispatch");
    const int z = base(t,ball)+2;
    const auto r = s.solve(t);
    const double arrival = std::sqrt(2.*height/gravity);
    const double incident = gravity*arrival;
    double minimum = height, rebound = 0., apex = 0., maxEnergy = 0., first = -1.;
    for (const auto& f : r.steps) {
        const double gap = f.displacement[z]-radius;
        minimum = std::min(minimum,gap);
        maxEnergy = std::max(maxEnergy,f.kineticEnergy + gravity*gap);
        if (first < 0. && f.time > .8*arrival && f.velocity[z] > -.5*incident) first = f.time;
        if (f.time > arrival+2*s.options.timeStep) apex = std::max(apex,gap);
        rebound = std::max(rebound,f.velocity[z]);
    }
    std::cout << "  e=" << restitution << " first=" << first << " v+=" << rebound
              << " apex=" << apex << " min gap=" << minimum << " peak E=" << maxEnergy << '\n';
    near(first,arrival,3*s.options.timeStep,"gravity drop impact time");
    near(rebound,restitution*incident,.015,"normal restitution");
    near(apex,restitution*restitution*height,.00035,"rebound height");
    check(minimum >= -2.e-5 && maxEnergy <= 1.04*gravity*height,
          "excess penetration or energy injection");
    if (restitution == 0.) {
        near(r.steps.back().velocity[z],0.,.0025,"plastic landing did not settle");
        near(r.steps.back().displacement[z],radius,2.e-5,"persistent contact drift");
    }
}

// Two free boxes have four simultaneous face witnesses. Compare with the
// exact unequal-mass one-dimensional impact solution, including energy loss.
void collide() {
    Scene s(false,.00025,200);
    s.options.rigidBodyContact = true;
    constexpr double side = .125, u = 1.25, v = -.25, e = .5;
    const int a = s.box({-.078125f,0,.25f},Vector3::Constant(side),1.);
    const int b = s.box({ .078125f,0,.25f},Vector3::Constant(side),2.);
    s.launch(a,{u,0.,0.});
    s.launch(b,{v,0.,0.});
    const auto t = s.tables(e);
    check(t.contactMeshes.size() == 2 && t.surfaceContacts.isEmpty(),"automatic body dispatch");
    const int i = base(t,a), j = base(t,b);
    const auto r = s.solve(t);
    const double p = u+2.*v, initial = .5*u*u+v*v;
    const double loss = .5*(2./3.)*(1.-e*e)*(u-v)*(u-v);
    double first = -1., minGap = 1., momentumError = 0., peak = 0.;
    for (const auto& f : r.steps) {
        const Vector3 momentum = f.velocity.segment<3>(i)+2.*f.velocity.segment<3>(j);
        momentumError = std::max(momentumError,(momentum-Vector3(p,0.,0.)).norm());
        if (first < 0. && std::abs(f.velocity[j]-v) > .01) first = f.time;
        minGap = std::min(minGap,f.displacement[j]-f.displacement[i]-side);
        peak = std::max(peak,f.kineticEnergy);
    }
    const auto& last = r.steps.back();
    std::cout << "  dP=" << momentumError << " min gap=" << minGap << " final vx="
              << last.velocity[i] << " / " << last.velocity[j] << " loss="
              << initial-last.kineticEnergy << '\n';
    near(first,.03125/(u-v),3*s.options.timeStep,"box collision timing");
    near(last.velocity[i],(p-2.*e*(u-v))/3.,.015,"left rebound speed");
    near(last.velocity[j],(p+e*(u-v))/3.,.015,"right rebound speed");
    near(initial-last.kineticEnergy,loss,.015,"inelastic loss");
    bool found=false;
    for(const auto& note:r.warnings) {
        const QString key=QStringLiteral("新冲击点法向净耗能估计 ");
        if(!note.contains(key)) continue;
        near(note.section(key,1).section(" J",0,0).toDouble(),loss,.015,"normal impact work");
        found=true;
    }
    check(found,"missing impact work diagnostic");
    check(momentumError < 2.e-6 && minGap > -3.e-5 && peak <= 1.01*initial,
          "isolated pair momentum, overlap or energy");
}

// A broad footprint prevents tipping. Coulomb acceleration is -mu*g while
// sliding, and at zero initial velocity the same body should remain at rest.
void supportedBlock(bool slide) {
    constexpr double mu = .3;
    Scene s(true,.0005,240);
    s.options.rigidBodyContact = true;
    s.options.frictionMu = mu;
    s.options.staticFrictionMu = .45;
    s.options.contactStickSlip = true;
    s.floor();
    const int body = s.box({.75f,-.5f,.0625f},{.5,.3125,.125},1.);
    const double v0 = slide ? .5 : 0.;
    if (slide) s.launch(body,{v0,0.,0.});
    const auto t = s.tables(1.); // no fictitious restitution under static gravitational preload
    check(!t.groundContactTable.isZero() && t.contactMeshes.size()==1,"rigid ground dispatch");
    const int i = base(t,body);
    const auto r = s.solve(t);
    double drift = 0., tilt = 0., lateral = 0., maxSpeed = 0.;
    for (const auto& f : r.steps) {
        drift = std::max(drift,std::abs(f.displacement[i+2]-.0625));
        tilt = std::max(tilt,f.displacement.segment<3>(i+3).norm());
        lateral = std::max(lateral,std::abs(f.displacement[i+1]+.5));
        maxSpeed = std::max(maxSpeed,f.velocity.norm());
    }
    const auto& end = r.steps.back();
    const double duration = s.options.totalTime;
    std::cout << "  slide=" << slide << " vx=" << end.velocity[i] << " drift=" << drift
              << " tilt=" << tilt << " transverse=" << lateral << '\n';
    check(drift < 3.e-5 && tilt < .0005 && lateral < 1.e-5,"unstable multipoint support");
    if (slide) {
        near(end.velocity[i],v0-mu*gravity*duration,.025,"Coulomb sliding speed");
        near(end.displacement[i]-.75,v0*duration-.5*mu*gravity*duration*duration,.002,
             "Coulomb sliding distance");
        check(end.kineticEnergy < .2*r.steps.front().kineticEnergy,"friction dissipated too little energy");
    } else {
        check(maxSpeed < .005,"resting block chatter");
        near(end.displacement[i],.75,1.e-5,"resting block creep");
    }
}

// The floor carries both masses. The internal compression must be the
// weight of the upper box, independent of the number of active witnesses.
void stackedBoxes() {
    Scene s(true,.0005,200);
    s.floor();
    s.options.rigidBodyContact=true;
    const int low=s.box({0,0,.0625f},{.25,.25,.125},2.);
    const int high=s.box({0,0,.1875f},{.125,.125,.125},1.);
    const auto t=s.tables(0.);
    check(t.contactMeshes.size()==2,"stack requires both automatic hulls");
    const int i=base(t,low),j=base(t,high);
    const auto r=s.solve(t);
    double drift=0.,speed=0.,floorLoad=0.,between=0.;
    int frames=0;
    for(const auto& f:r.steps) {
        drift=std::max({drift,std::abs(f.displacement[i+2]-.0625),
                        std::abs(f.displacement[j+2]-f.displacement[i+2]-.125)});
        speed=std::max(speed,f.velocity.norm());
        if(f.time<.05) continue;
        ++frames;
        for(const auto& force:f.frameForces) if(force.kind==FrameForce::Kind::Surface) {
            if(force.a==low && force.b==0) floorLoad+=force.normal;
            if((force.a==low && force.b==high) || (force.a==high && force.b==low))
                between+=force.normal;
        }
    }
    check(frames>0,"missing stack support history");
    std::cout<<"  stack drift="<<drift<<" speed="<<speed<<" ground="<<floorLoad/frames
             <<" interface="<<between/frames<<'\n';
    check(drift<3.e-5 && speed<.005,"stack drift or spontaneous bounce");
    near(floorLoad/frames,3.*gravity,.15,"floor reaction under stacked boxes");
    near(between/frames,gravity,.08,"internal stack reaction");
}

// Independent component clamps allow sqrt(2)*mu at 45 degrees. Check the
// circular cone on the reported resultant and its effect on the momentum.
void diagonalSlide() {
    Scene s(true,.0005,160);
    s.floor();
    constexpr double mu=.25, component=.4;
    s.options.rigidBodyContact=true;
    s.options.frictionMu=mu;
    const int body=s.box({0,0,.0625f},{.375,.375,.125},1.);
    s.launch(body,{component,component,0.});
    const auto t=s.tables(0.);
    const int i=base(t,body);
    const auto r=s.solve(t);
    int measured=0;
    double maxRatio=0.;
    for(const auto& f:r.steps) {
        if(f.time<=0.) continue;
        Vector3 load=Vector3::Zero();
        for(const auto& force:f.frameForces)
            if(force.kind==FrameForce::Kind::Surface && force.a==body && force.b==0)
                load+=force.value;
        check(load.z()>0.,"sliding box lost ground reaction");
        const double ratio=std::hypot(load.x(),load.y())/load.z();
        maxRatio=std::max(maxRatio,ratio);
        check(ratio<=mu+1.e-6,"diagonal friction escaped the Coulomb cone");
        check(load.x()<0. && load.y()<0.,"sliding friction did positive work");
        ++measured;
    }
    check(measured>0 && maxRatio>.99*mu,"no saturated sliding contact");
    const double expected=component-mu*gravity*s.options.totalTime/std::sqrt(2.);
    const auto& v=r.steps.back().velocity;
    std::cout<<"  peak |Ft|/Fn="<<maxRatio<<" vx="<<v[i]<<" vy="<<v[i+1]<<'\n';
    near(v[i],expected,.005,"diagonal x speed");
    near(v[i+1],expected,.005,"diagonal y speed");
    near(v[i],v[i+1],1.e-4,"friction directional bias");
}

// Both rigid bodies are locked in a prescribed 1 mm overlap. No correction
// in the bilateral null space can close the gap, even with smaller steps.
void lockedPenetration() {
    Scene s(false,.0005,3);
    const int plate=s.model.addCuboidNode("plate",{0,0,-.015625f},.25,.25,.03125,2.f);
    const int ball=s.model.addSphereNode("ball",{0,0,.03025f},.03125,8,16,1.f);
    for(int id:{plate,ball}) {
        const auto& anchor=s.model.findGeneralizedNode(id)->subnodes.front();
        check(s.model.addSupportConstraint("lock",anchor.id,{true,true,true},anchor.localCoord,
                                           {true,true,true})>0,"fixed body support");
    }
    QString error;
    const auto row=gt::model::contactFromPick(s.model,ball,8,plate,2,
        {{"stiffness",1.e5},{"mu",0.},{"dampingRatio",0.}},&error);
    if(!error.isEmpty() || !gt::model::setModelContactOptions(
            s.model,{{"surfaceContacts",QJsonArray{row}}},&error))
        throw std::runtime_error(error.toStdString());
    const auto t=s.tables(0.);
    check(t.surfaceContacts.size()==1,"missing locked sphere contact");
    QString reason;
    bool accepted=false;
    try {
        const auto r=DynamicAnalysisService::analyze(t,{},s.options);
        accepted=r.completed || r.completedSteps>0;
        for(const auto& warning:r.warnings) reason+=warning;
    } catch(const std::exception& e) {
        reason=QString::fromUtf8(e.what());
    }
    check(!accepted,"accepted a forced interpenetration");
    if(!reason.contains(QStringLiteral("穿透")) && !reason.contains(QStringLiteral("间隙")) &&
       !reason.contains("penetrat",Qt::CaseInsensitive)) {
        std::cerr<<reason.toStdString()<<'\n';
        throw std::runtime_error("missing explicit contact incompatibility diagnostic");
    }
    std::cout<<"  constrained overlap rejected\n";
}

// No solid hull and no explicit pair. A point mass must see the same
// restitution control at the model ground as the picked surface does.
void nodeFloor() {
    Scene s(false,.00025,120);
    s.options.outputEveryNSteps=7;
    s.floor();
    const int node = s.model.addSingleNodePrecise("particle",{0.,0.,.0078125},1.f);
    s.launch(node,{0.,0.,-1.});
    const auto t = s.tables(.6);
    check(t.groundContactTable.rows()==1 && t.contactMeshes.empty(),"single node ground dispatch");
    const int z = base(t,node)+2;
    const auto r = s.solve(t);
    double minHeight = 1.;
    double impulse=0.,time=0.;
    for (const auto& f : r.steps) {
        minHeight=std::min(minHeight,f.displacement[z]);
        for(const auto& force:f.frameForces)
            if(force.kind==FrameForce::Kind::Surface && force.a==node && force.b==0)
                impulse+=force.value.z()*(f.time-time);
        time=f.time;
    }
    near(impulse,1.6,1.e-5,"decimated frames lost impact impulse");
    const auto& end = r.steps.back();
    std::cout << "  particle v+=" << end.velocity[z] << " min height=" << minHeight << '\n';
    near(end.velocity[z],.6,.01,"point mass restitution");
    near(end.kineticEnergy,.18,.008,"point mass rebound energy");
    check(minHeight >= -2.e-5,"point mass penetrated ground");
}
} // namespace

int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    int failures = 0;
    auto run = [&](const char* name,auto test) {
        std::cout << name << std::endl;
        try { test(); }
        catch (const std::exception& e) {
            std::cerr << "FAIL " << name << " " << e.what() << std::endl;
            ++failures;
        }
    };
    run("elastic drop",[]{drop(1.);});
    run("partially elastic drop",[]{drop(.65);});
    run("plastic drop",[]{drop(0.);});
    run("free box collision",collide);
    run("static support",[]{supportedBlock(false);});
    run("sliding support",[]{supportedBlock(true);});
    run("point ground",nodeFloor);
    run("stacked boxes",stackedBoxes);
    run("diagonal sliding cone",diagonalSlide);
    run("prescribed interpenetration",lockedPenetration);
    if (failures) return 1;
    std::cout << "PASS unified contact physics" << std::endl;
    return 0;
}
