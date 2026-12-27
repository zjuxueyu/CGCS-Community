// Run with tests/run_solid_modeling_integration_tests.py --source tests/SurfaceContactTangentTests.cpp
#include "analysis/SurfacePair.h"
#include "analysis/DrivenContact.h"
#include "analysis/DynamicSurfaceContact.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include <QJsonArray>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::math;
using O=QJsonObject;
using A=QJsonArray;
using V=Eigen::Vector3d;
using M=Eigen::Matrix3d;
void require(bool ok,const char* why) { if(!ok) throw std::runtime_error(why); }
O pair() {
    A points;
    for(int j=-60;j<=60;++j) {
        const double x=.002*j;
        points.append(A{x,1.2*x*x});
    }
    return {{"master",O{{"kind","extrusion"},{"range",A{-.008,.008}},{"plane","XY"},
                         {"points",points},{"side",1}}},
            {"slave",O{{"kind","cylinder"},{"axis",A{0,0,1}},{"range",A{-.005,.005}},
                        {"center",A{.0237,.0104,0.}},{"radius",.01}}}};
}
void geometry() {
    const surface3d::Pair p(pair());
    const auto hits=p.contacts(M::Identity(),V::Zero());
    require(hits.size()==2 && (hits[0].a-hits[1].a).norm()>.005,"finite width Gauss points");
    require(std::abs(hits[0].weight+hits[1].weight-1.)<1.e-12,"pair stiffness normalization");
    // A residual support tilt below one nanometre at each end should not
    // change the face law or its reaction, even on the curved part.
    const auto tilt=[](double angle) {return Eigen::AngleAxisd(angle,V::UnitX()).toRotationMatrix();};
    for (double angle:{-5.e-8,5.e-8}) {
        const auto near=p.contacts(tilt(angle),V::Zero());
        require(near.size()==2 && near[0].radius==hits[0].radius &&
                std::abs(near[0].gap-hits[0].gap)<1.e-12,"numerical tilt changed contact branch");
    }
    const auto meshOnly=[](const auto& samples) {
        return std::all_of(samples.begin(),samples.end(),[](const auto& h){return h.radius==0.;});
    };
    require(meshOnly(p.contacts(tilt(2.e-6),V::Zero())),"tilted cylinder treated as parallel");
    auto longPair=pair();
    auto sleeve=longPair["slave"].toObject();
    sleeve["range"]=A{-.05,.05};
    longPair["slave"]=sleeve;
    require(meshOnly(surface3d::Pair(longPair).contacts(tilt(5.e-7),V::Zero())),
            "end offset exceeded geometric tolerance");
    require(p.contacts(M::Identity(),V(0,0,.014)).empty(),"cylinder cleared guide sideways");
    require(p.contacts(M::Identity(),V(0,.002,0)).empty(),"no tensile force");
    const double f=p.impactFraction(M::Identity(),V(0,.020,0),M::Identity(),V(0,-.020,0));
    require(f>.48 && f<.5,"swept strip");
    const auto active=p.contacts(M::Identity(),V(0,.020-.040*f,0),1.e-7);
    require(!active.empty() && std::abs(active[0].gap)<1.e-9,"swept surface residual");
    std::cout<<"surface TOI "<<f<<" gap "<<active[0].gap<<"\n";
}
void tangent(double mu) {
    // The two offsets, a common tilt and an eccentric force test the complete
    // affine-to-generalized AD chain on the parallel-ruling branch.
    SolverTables t;
    for(int i=0;i<2;++i) {
        BodyRecord b;
        b.nodeId=i+1;b.solverType=3;b.baseIndex=6*i;
        b.activeSubnodeIds={1+3*i,2+3*i,3+3*i};
        b.initialActiveCoords={V(.01,.01,0),V(.01,-.01,0),V(-.02,0,0)};
        t.bodyRecords.push_back(b);
    }
    const O row{{"slaveBody",1},{"masterBody",2},{"surfacePair",pair()},
                {"stiffness",4.e5},{"mu",mu},{"dampingRatio",0.}};
    t.surfaceContacts=A{row};
    Vector q=Vector::Zero(12);
    q[3]=q[9]=.21;q[4]=q[10]=-.08;q[5]=q[11]=.05;
    q.segment<3>(0)=q.segment<3>(6)=V(-.02,.06,.1);
    O settings{{"surfaceContacts",t.surfaceContacts}};
    Vector prev=q;
    prev[0]-=.0001;
    setDrivenContactReference(settings,t,prev);
    t.surfaceContacts=settings["surfaceContacts"].toArray();
    CasadiEquilibriumSystem system;
    system.residualFunction=[](const Vector& x){return Vector::Zero(x.size());};
    system.jacobianFunction=[](const Vector& x){return Matrix::Zero(x.size(),x.size());};
    system.sparseJacobianFunction=[](const Vector& x){return SparseMatrix(x.size(),x.size());};
    addDrivenContact(system,t);
    const auto f=system.residualFunction(q);
    const Matrix K=system.jacobianFunction(q);
    require((K-Matrix(system.sparseJacobianFunction(q))).norm()<1.e-9,"sparse and dense tangent");
    const auto forces=surfaceReactions(t,q);
    require(forces.size()==1 && forces.front().normal>70. && forces.front().normal<150.,"reaction");
    require((f.head<3>()+f.segment<3>(6)).norm()<1.e-9,"action reaction");
    require((forces.front().value+f.head<3>()).norm()<1.e-9,"reaction sign");
    DynamicAnalysisOptions o;
    o.robotDynamics={{"surfaceContacts",A{row}}};
    o.rigidBodyContact=false;
    t.surfaceContacts={};
    std::vector<QString> notes;
    DynamicSurfaceContact contacts(t,o,notes);
    SparseMatrix mass(12,12),J(12,12);
    mass.setIdentity();
    contacts.initialize(mass,mass,notes);
    Vector v=Vector::Zero(12);
    v[0]=.023;v[1]=-.03;
    const double h=.001,alpha=2./h;
    Vector before=Vector::Zero(12),after=Vector::Zero(12);
    before[1]=.02;after[1]=-.02;
    const double first=contacts.impactFraction(before,after);
    require(first>.48 && first<.5,"unresolved first impact");
    const Vector touch=before+first*(after-before);
    require(contacts.impactFraction(touch,after)<1.,"high-speed motion after TOI");
    require(contacts.impactFraction(touch,before)==1.,"separation after TOI");
    const auto force=contacts.force(q,v,h,alpha,&J,true);
    require(contacts.lastReactions().size()==1 && (force.head<3>()+force.segment<3>(6)).norm()<1.e-8,"dynamic reaction");
    require((contacts.lastReactions().front().value-force.head<3>()).norm()<1.e-8,"aggregate witnesses");
    double err=0.,dynamicErr=0.;
    for(int j:{0,1,2,6,7,8}) {
        Vector dx=Vector::Zero(12);
        dx[j]=1.e-8;
        const Vector diff=(system.residualFunction(q+dx)-system.residualFunction(q-dx))/(2.*dx[j]);
        // The velocity slope amplifies a displacement perturbation by
        // 2/h. Cancel the leading central-difference truncation in friction.
        const auto difference=[&](const Vector& dq)->Vector {
            return (contacts.force(q+dq,v+alpha*dq,h,alpha)-
                    contacts.force(q-dq,v-alpha*dq,h,alpha))/(2.*dq[j]);
        };
        const Vector df=(4.*difference(.5*dx)-difference(dx))/3.;
        const Vector actual=J.col(j);
        err=std::max(err,(K.col(j)-diff).norm()/4.e5);
        dynamicErr=std::max(dynamicErr,(actual-df).norm()/4.e5);
    }
    std::cout<<"mu "<<mu<<" static dF/k "<<err<<" dynamic dF/k "<<dynamicErr<<"\n";
    require(err<1.e-6 && dynamicErr<1.e-6,"contact tangent vs central differences");
}
}
int main() {
    try {geometry();tangent(0.);tangent(.12);}
    catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
    return 0;
}
