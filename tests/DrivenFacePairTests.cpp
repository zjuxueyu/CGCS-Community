// tests/run_solid_modeling_integration_tests.py --source tests/DrivenFacePairTests.cpp
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DrivenContact.h"
#include "model/FaceSelection.h"
#include "analysis/DrivenSimulationService.h"

#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <source_location>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::math;
using A=QJsonArray;
using O=QJsonObject;
constexpr double k=2.e5;

void check(bool ok, std::source_location where=std::source_location::current()) {
    if(!ok) throw std::runtime_error("check failed at line "+std::to_string(where.line()));
}
void near(double a,double b,double tol=1.e-7,std::source_location where=std::source_location::current()) {
    if(std::abs(a-b)<=tol) return;
    std::cerr<<"got "<<a<<" expected "<<b<<'\n';
    check(false,where);
}

A square(double h,double z) {
    const A p{0.,0.,z},q{h,0.,z},r{h,h,z},s{0.,h,z};
    return A{p,q,r,p,r,s};
}
O pairRow(double mu=0.) {
    return {{"masterBody",1},{"slaveBody",2},{"stiffness",k},{"mu",mu},
            {"facePair",O{{"master",square(.2,0.)},{"slave",square(.1,.01)}}}};
}
SolverTables planes(O spec) {
    SolverTables t;
    for(int i=0;i<2;++i) {
        BodyRecord body;
        body.nodeId=i+1;
        body.solverType=3;
        body.baseIndex=6*i;
        body.activeSubnodeIds={1+3*i,2+3*i,3+3*i};
        body.initialActiveCoords={{.03,0,0},{0,.03,0},{-.03,-.03,0}};
        t.bodyRecords.push_back(body);
    }
    t.surfaceContacts=A{spec};
    return t;
}

void geometry() {
    auto row=pairRow();
    auto valid=[](const O& spec) {
        try { validateDrivenContactOptions({{"surfaceContacts",A{spec}}});return true; }
        catch(const std::invalid_argument&) { return false; }
    };
    check(valid(row));
    for(const auto& bad:A{A{},A{A{0.,0.,0.}},square(0.,0.),A{A{0.,0.},A{1.,0.,0.},A{0.,1.,0.}}}) {
        auto copy=row;
        copy["facePair"]=O{{"master",bad},{"slave",square(.1,.01)}};
        check(!valid(copy));
    }
    auto warped=square(.2,0.);
    warped[5]=A{0.,.2,.01};
    row["facePair"]=O{{"master",warped},{"slave",square(.1,.01)}};
    check(!valid(row));

    const auto tables=planes(pairRow());
    Vector q=Vector::Zero(12);
    auto reaction=[&] { return surfaceReactions(tables,q).at(0); };
    near(reaction().normal,0.);
    q[8]=-.011;
    q[6]=.025;
    near(reaction().normal,200.);
    // Legacy facePair admits co-oriented faces and mixed input winding.
    // Both must generate unilateral witnesses in the spatial AL operator.
    for(bool mixed:{false,true}) {
        auto augmented=pairRow();
        augmented["contactMethod"]="augmented_lagrangian";
        if(mixed) {
            auto face=augmented["facePair"].toObject();
            auto slave=face["slave"].toArray();
            const QJsonValue p=slave.at(4);
            slave[4]=slave.at(5);
            slave[5]=p;
            face["slave"]=slave;
            augmented["facePair"]=face;
        }
        check(valid(augmented));
        auto t=planes(augmented);
        CasadiEquilibriumSystem sys;
        sys.residualFunction=[](const Vector& x){return Vector::Zero(x.size());};
        sys.jacobianFunction=[](const Vector& x){return Matrix::Zero(x.size(),x.size());};
        const auto update=addDrivenContact(sys,t);
        near(surfaceReactions(t,q).at(0).normal,200.);
        check(update && update(q,t));
        Vector touch=q;
        touch[8]=-.01;
        check(!update(touch,t));
        near(surfaceReactions(t,touch).at(0).normal,200.);
        near(sys.residualFunction(touch)[8],-200.);
        touch[8]=0.;
        check(update(touch,t));
        near(surfaceReactions(t,touch).at(0).normal,0.);
    }
    // Half the slave is over the outer edge; the remaining material should
    // supply exactly half the nominal force, independently of triangulation.
    q[6]=.15;
    near(reaction().normal,100.);
    q[6]=.22;
    near(reaction().normal,0.);
    q[6]=0.;
    auto tiled=pairRow();
    A mesh;
    for(int x=0;x<4;++x) for(int y=0;y<4;++y) {
        if(x==1 && y==1) continue; // leave one quarter of the slave over a hole
        for(auto point:square(.05,0.)) {
            auto p=point.toArray();
            mesh.append(A{p[0].toDouble()+x*.05,p[1].toDouble()+y*.05,0.});
        }
    }
    tiled["facePair"]=O{{"master",mesh},{"slave",square(.1,.01)}};
    near(surfaceReactions(planes(tiled),q).at(0).normal,150.);
    q[6]=.05;q[7]=.05;
    q[9]=std::asin(.02);
    q[8]=-.001-.01*std::cos(q[9]);
    near(reaction().normal,50.); // tilted half-closed wedge
    q[9]=0.;q[8]=-.011;
    for(int direction:{-1,1}) {
        auto sliding=planes(pairRow(.3));
        O options{{"surfaceContacts",sliding.surfaceContacts}};
        Vector old=q;
        old[6]-=.001*direction;
        setDrivenContactReference(options,sliding,old);
        sliding.surfaceContacts=options["surfaceContacts"].toArray();
        const auto f=surfaceReactions(sliding,q).at(0);
        near(f.normal,200.);
        near(f.value.x(),-60.*direction);
    }
    q[8]=-.01;
    near(reaction().normal,0.);
    const O master{{"kind","extrusion"},{"plane","XY"},{"side",1},{"range",A{0.,.02}},
                   {"points",A{A{0.,0.},A{.2,0.}}}};
    O slave{{"kind","cylinder"},{"axis",A{0.,0.,1.}},{"range",A{.005,.015}},
            {"radius",.01},{"center",A{.04,.009,.01}}};
    O cylinder{{"masterBody",1},{"slaveBody",2},{"stiffness",k},
               {"surfacePair",O{{"master",master},{"slave",slave}}}};
    check(valid(cylinder));
    const auto picked=planes(cylinder);
    near(surfaceReactions(picked,Vector::Zero(12)).at(0).normal,200.);

    // Traverse several matching radii in small accepted increments. The
    // opening gap is within tolerance, so lambda must not change, but the
    // witness must move with the cylinder to avoid losing the contact.
    cylinder["contactMethod"]="augmented_lagrangian";
    auto accepted=planes(cylinder);
    auto apply=[&](const Vector& q) {
        CasadiEquilibriumSystem system;
        system.residualFunction=[](const Vector& x){return Vector::Zero(x.size());};
        system.jacobianFunction=[](const Vector& x){return Matrix::Zero(x.size(),x.size());};
        const auto update=addDrivenContact(system,accepted);
        return update(q,accepted);
    };
    Vector slide=Vector::Zero(12);
    check(apply(slide));
    slide[7]=.001+.2e-6;
    for(int step=0;step<32;++step) {
        auto next=planes(cylinder);
        O settings{{"surfaceContacts",next.surfaceContacts}};
        setDrivenContactReference(settings,accepted,slide);
        next.surfaceContacts=settings["surfaceContacts"].toArray();
        accepted=std::move(next);
        slide[6]+=.0005;
        check(!apply(slide));
        near(surfaceReactions(accepted,slide).at(0).normal,200.-k*.2e-6);
    }
    slave["center"]=A{.04,.009};
    cylinder["surfacePair"]=O{{"master",master},{"slave",slave}};
    check(!valid(cylinder));
}

void derivatives(bool sliding,bool partial) {
    auto t=planes(pairRow(sliding?.24:0.));
    Vector q(14);
    q << .02, -.03, .04, .006, -.012, .02, partial?.177:.055, .016, .027, -.007, .004, -.015, .09, -.5;
    Vector prev=q;
    prev[6]-=.0001;
    prev[7]-=.00003;
    prev[11]+=.0002;
    O options{{"surfaceContacts",t.surfaceContacts},{"_slipWidth",.00005}};
    setDrivenContactReference(options,t,prev);
    t.surfaceContacts=options["surfaceContacts"].toArray();
    CasadiEquilibriumSystem sys;
    sys.residualFunction=[](const Vector& x){return Vector::Zero(x.size());};
    sys.jacobianFunction=[](const Vector& x){return Matrix::Zero(x.size(),x.size());};
    sys.sparseJacobianFunction=[](const Vector& x){return SparseMatrix(x.size(),x.size());};
    addDrivenContact(sys,t);
    const auto r=sys.residualFunction(q);
    const auto f=surfaceReactions(t,q).at(0);
    check(f.normal>1.);
    check((r.head<3>()-f.value).norm()<1.e-9 && (r.segment<3>(6)+f.value).norm()<1.e-9);
    check(r.segment<3>(3).norm()>1. && r.segment<3>(9).norm()>1. && r.tail<2>().isZero());
    const auto jac=sys.jacobianFunction(q);
    check((jac-Matrix(sys.sparseJacobianFunction(q))).norm()<1.e-9);
    if(!sliding && !partial) check((jac-jac.transpose()).norm()<1.e-8);
    double worst=0.;
    for(int j=0;j<14;++j) {
        const double h=sliding?1.e-8:1.e-6;
        Vector plus=q,minus=q;
        plus[j]+=h;minus[j]-=h;
        const Vector col=(sys.residualFunction(plus)-sys.residualFunction(minus))/(2.*h);
        const double err=(col-jac.col(j)).norm()/std::max(1.,col.norm());
        worst=std::max(worst,err);
    }
    std::cout<<"sliding "<<sliding<<", partial "<<partial<<", max tangent error "<<worst<<'\n';
    check(worst<2.e-6);
}

void pickedBoxes(bool timed) {
    gt::model::GuiModel m;
    int a=m.addCuboidNode("base",{0,0,-.025f},.2,.2,.05,1.);
    int b=m.addCuboidNode("press",{0,0,.035f},.1,.1,.05,1.);
    auto row=gt::model::planarFromFaces(m,a,2,b,0,k,0.);
    const auto fixed=std::array<bool,3>{true,true,true};
    check(m.addSupportConstraint("base",1,fixed,{},fixed)>0);
    int drive=m.addSupportConstraint("press",9,fixed,{},fixed);
    check(drive>0);
    DrivenSimulationOptions o;
    o.driverMode="support";o.stepCount=11;o.returnToStart=true;
    o.drivenSupportRanges.push_back({drive,{0.,0.,-.012},1,11});
    o.solverAlgorithm="damped_newton";o.autoResidualTolerance=false;o.residualTolerance=1.e-8;o.stepTolerance=1.e-13;
    o.contactOptions={{"surfaceContacts",A{row}}};
    o.dynamicDrive={{"enabled",timed},{"duration",.1},{"timeStep",.001},{"outputEveryNSteps",10}};
    auto r=DrivenSimulationService::run(m,{},o);
    check(r.completedStepCount==(timed?21:22));
    for(auto& f:r.steps.at(10).formFindingResult.frameForces) if(f.kind==FrameForce::Kind::Surface) {
        near(f.normal,400.,.005);
        std::cout<<"picked boxes "<<(timed?"dynamic":"static")<<" "<<f.normal<<" N\n";
        return;
    }
    throw std::runtime_error("picked face force missing");
}

void runDrive(bool timed) {
    gt::model::GuiModel model;
    std::vector<gt::model::GeneralizedNode> bodies(2);
    for(int i=0;i<2;++i) {
        auto& b=bodies[i];
        b.id=i+1;b.name=QString::number(i+1);b.mass=1.;b.kind="Rigid body";
        for(int j=0;j<3;++j) {
            auto& p=b.subnodes.emplace_back();
            p.id=3*i+j+1;
            p.name=QString::number(p.id);
            p.preciseLocalCoord=Vector3(.1*(j==1),.1*(j==2),i*.01);
            p.localCoord=QVector3D(float(.1*(j==1)),float(.1*(j==2)),float(i*.01));
        }
    }
    model.replaceData(bodies, {}, {}, {}, {}, {}, {});
    int base=model.addSupportConstraint("Ground",1,{true,true,true},{},{true,true,true});
    int drive=model.addSupportConstraint("Press",4,{true,true,true},{0,0,.01},{true,true,true});
    check(base>0 && drive>0);
    DrivenSimulationOptions o;
    o.driverMode="support";o.stepCount=11;o.returnToStart=true;
    o.drivenSupportRanges.push_back({drive,{0.,0.,-.012},1,11});
    o.contactOptions={{"surfaceContacts",A{pairRow()}}};
    o.dynamicDrive={{"enabled",timed},{"duration",.1},{"timeStep",.001},{"outputEveryNSteps",10}};
    auto r=DrivenSimulationService::run(model,{},o);
    check(r.completedStepCount==(timed?21:22));
    auto force=[&](int i) {
        const auto& f=r.steps.at(i).formFindingResult.frameForces;
        for(const auto& entry:f)
            if(entry.kind==FrameForce::Kind::Surface && entry.pairIndex==0) return entry.normal;
        throw std::runtime_error("missing surface force");
    };
    near(force(0),0.);
    near(force(10),400.,1.e-4);
    near(force(r.completedStepCount-1),0.);
    std::cout<<(timed?"timed":"quasistatic")<<" face-pair support drive OK\n";
}
}

int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        geometry();
        pickedBoxes(false);pickedBoxes(true);
        for(bool sliding:{false,true}) for(bool partial:{false,true}) derivatives(sliding,partial);
        runDrive(false);
        runDrive(true);
        std::cout<<"Driven face-pair tests passed.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
