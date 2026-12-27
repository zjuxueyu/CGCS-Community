// Dynamic contact patches, finite surface geometry and Newmark tangent.
#include "analysis/DynamicSurfaceContact.h"
#include "analysis/SurfacePair.h"
#include <Eigen/Geometry>
#include <QJsonArray>
#include <QJsonObject>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::math;
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using A = QJsonArray;
using O = QJsonObject;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

surface3d::Pair extrusion(const A& points,double radius,int side=1) {
    const O face{{"kind","extrusion"},{"points",points},{"plane","XY"},
                 {"side",side},{"range",A{-.2,.2}}};
    const O cylinder{{"kind","cylinder"},{"center",A{0.,0.,0.}},{"axis",A{0.,0.,1.}},
                     {"range",A{-.1,.1}},{"radius",radius}};
    return surface3d::Pair(O{{"master",face},{"slave",cylinder}});
}

void geometry() {
    const A points{A{-1.,0.},A{0.,0.},A{1.,0.}};
    const auto track=extrusion(points,.6),underside=extrusion(points,.6,-1);
    const M I=M::Identity();
    const auto samples=track.contacts(I,{0.,.5,0.});
    check(samples.size()==2 && std::abs(samples[0].weight+samples[1].weight-1.)<1.e-12,
          "wrong quadrature weight at knot");
    check(track.contacts(I,{0.,-.5,0.}).empty() && underside.contacts(I,{0.,-.5,0.}).size()==2,
          "wrong working side");
    const auto cap=track.contacts(I,{1.3,.4,0.}).at(0);
    check(std::abs(cap.gap+.1)<1.e-12 && (cap.n-V(.6,.8,0.)).norm()<1.e-12,"open-end cap normal");
    check(track.contacts(I,{2.,.1,0.}).empty(),"extrapolated beyond endpoint");
    check(track.contacts(I,{0.,.5,.31}).empty(),"ignored axial limits");
    check(std::abs(track.impactFraction(I,{0.,1.,0.},I,{0.,-1.,0.})-.2)<1.e-9,"missed fast pass");
    const auto valley=extrusion(A{A{-2.,1.},A{-1.,0.},A{0.,-.3},A{1.,0.},A{2.,1.}},.7);
    const V c(.1,.35,0.);
    const auto hit=valley.contacts(I,c).at(0);
    const auto plus=valley.contacts(I,c+1.e-6*hit.tangent).at(0);
    const auto minus=valley.contacts(I,c-1.e-6*hit.tangent).at(0);
    check(((plus.n-minus.n)/2.e-6-hit.tangent*hit.dn).norm()<1.e-7,"curvature of signed distance");
}

constexpr double height=.00975;
O law(bool top=false) {
    const double y=top ? 2.*height : 0., x=top ? -.2 : .2;
    const O master{{"kind","plane"},{"triangles",A{A{-x,y,-.2},A{0.,y,.3},A{x,y,-.2}}}};
    const O slave{{"kind","sphere"},{"center",A{.002,height,0.}},{"radius",.01}};
    return {{"masterBody",2},{"slaveBody",1},{"surfacePair",O{{"master",master},{"slave",slave}}},
            {"stiffness",4.e5},{"mu",.35},{"dampingRatio",0.}};
}

SolverTables fixture(bool hull) {
    SolverTables t;
    for (int id:{1,2}) {
        auto& b=t.bodyRecords.emplace_back();
        b.nodeId=id;
        b.solverType=3;
        b.baseIndex=(id-1)*6;
        const Vector3 p(0.,id==1 ? height : 0.,0.);
        b.initialActiveCoords={p+Vector3(.01,0.,0.),p+Vector3(0.,.01,0.),p-Vector3(.01,.01,0.)};
        if (hull) {
            auto& mesh=t.contactMeshes.emplace_back();
            mesh.nodeId=id;
            mesh.sphereRadius=.02; // overlapping, must be suppressed for this pair
        }
    }
    return t;
}
struct Scene {
    SolverTables tables;
    DynamicAnalysisOptions o;
    std::vector<QString> warnings;
    std::unique_ptr<DynamicSurfaceContact> contact;
    Vector q=Vector::Zero(12), v=Vector::Zero(12);

    Scene(const A& pairs, bool hull=false, bool stick=false) : tables(fixture(hull)) {
        o.rigidBodyContact=true;
        o.contactStickSlip=stick;
        o.frictionMu=.0;
        o.robotDynamics.insert("surfaceContacts",pairs);
        contact=std::make_unique<DynamicSurfaceContact>(tables,o,warnings);
        SparseMatrix mass(12,12);
        mass.setIdentity();
        check(contact->initialize(mass,mass,warnings)>0., "missing contact time-step recommendation");
        q[1]=height;
    }
};

void pair() {
    Scene s({law()},true,true);
    s.v[0]=.1;
    const double h=1.e-4, normal=4.e5*(.01-height-1.e-7);
    auto f=s.contact->force(s.q,s.v,h,0.);
    check(std::abs(f[1]-normal)<1.e-7 && std::abs(f[0]+2.)<1.e-7, "normal force, friction or hull exclusion");
    check((f.head<3>()+f.segment<3>(6)).norm()<1.e-9 && std::abs(f[5]+f[11]-height*f[0])<1.e-9,
          "pair force or moment balance");
    check(std::abs(f[5]-(.002*normal-2.*(.01+height)/2.))<1.e-9, "off-centre contact torque");
    check((s.contact->force(s.q,s.v,h,0.)-f).norm()<1.e-10, "rejected trial changed history");
    s.contact->force(s.q,s.v,h,0.,nullptr,true);
    check(std::abs(s.contact->force(s.q,s.v,h,0.)[0]+4.)<1.e-7, "accepted stick history lost");

    // Two opposing faces on the same body have separate reactions even
    // though their resultant vanishes.
    Scene channel({law(),law(true)});
    check(channel.contact->force(channel.q,channel.v,h,0.,nullptr,true).norm()<1.e-8,"second working face ignored");
    const auto& rows=channel.contact->lastReactions();
    check(rows.size()==2 && rows[0].pairIndex==0 && rows[1].pairIndex==1 &&
          rows[0].value.y()>0. && rows[1].value.y()<0.,"different pairs merged in frame output");

    // A common spatial motion of both bodies must rotate the force with the master.
    Scene carried({law()});
    const Vector3 angles(.27,-.38,.52), shift(.08,-.04,.02);
    const Eigen::Matrix3d r=Eigen::AngleAxisd(angles.x(),Vector3::UnitX())*
                            Eigen::AngleAxisd(angles.y(),Vector3::UnitY())*
                            Eigen::AngleAxisd(angles.z(),Vector3::UnitZ()).toRotationMatrix();
    carried.q.head<3>()=shift+r*Vector3(0.,height,.05);
    carried.q.segment<3>(6)=shift;
    carried.q.segment<3>(3)=angles;
    carried.q.tail<3>()=angles;
    const auto force=carried.contact->force(carried.q,carried.v,h,0.);
    check((force.head<3>()-normal*r.col(1)).norm()<1.e-7,"moving master or tangential shift");

    Scene stop({law()});
    const Vector fast=3.*Vector::Unit(12,1);
    check(stop.contact->needsSubdivision(fast,.001),"missed high-speed approach");
    Vector behind=stop.q;
    behind[1]=-.001;
    check(stop.contact->force(behind,stop.v,h,0.).norm()==0., "back face triggered from outside");
    Vector above=stop.q;
    above[1]=.02;
    behind[1]=-.02;
    check(std::abs(stop.contact->impactFraction(above,behind)-.25)<1.e-7,"missed face crossing");
}

void tangent() {
    Scene s({law()});
    s.v[0]=.009;
    s.v[2]=.004;
    s.v[5]=-.1;
    s.q[3]=.025;
    s.q[11]=.02;
    SparseMatrix jac;
    constexpr double h=.0005, slope=2./h, eps=1.e-9;
    const Vector force=s.contact->force(s.q,s.v,h,slope,&jac);
    check(force.norm()>1., "no contact in tangent regression");
    Matrix fd(12,12);
    for (int i=0;i<12;++i) {
        const Vector dq=eps*Vector::Unit(12,i);
        const Vector plus=s.contact->force(s.q+dq,s.v+slope*dq,h,slope);
        const Vector minus=s.contact->force(s.q-dq,s.v-slope*dq,h,slope);
        fd.col(i)=(plus-minus)/(2.*eps);
    }
    const double relative=(fd-Matrix(jac)).norm()/fd.norm();
    std::cout<<"sphere-plane tangent relative error "<<relative<<"\n";
    check(relative<1.e-6,"inconsistent Newmark tangent");
}
} // namespace

int main() {
    try {
        geometry();
        pair();
        tangent();
        std::cout<<"Surface contact regressions passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<"\n";
        return 1;
    }
}
