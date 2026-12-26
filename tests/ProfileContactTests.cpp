// Independent regression for the profile geometry and the actual Newmark contact kernel.
// Link with DynamicSurfaceContact.cpp and RigidContactGeometry.cpp.
#include "analysis/DynamicSurfaceContact.h"
#include "analysis/ProfileContactGeometry.h"
#include <Eigen/Geometry>
#include <QJsonArray>
#include <QJsonObject>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::math;
using V = Eigen::Vector2d;
using A = QJsonArray;
using O = QJsonObject;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void geometry() {
    const std::vector<V> open{{-1.,0.},{0.,0.},{1.,0.}};
    ProfileContactGeometry track(open), underside(open,-1);
    check(track.contacts({0.,.5},.6).size()==1, "doubled knot contact");
    check(track.contacts({0.,-.5},.6).empty() && underside.contacts({0.,-.5},.6).size()==1,
          "wrong working side");
    const auto cap = track.closest({1.3,.4},.6);
    check(cap.endpoint && std::abs(cap.gap+.1)<1.e-12 && (cap.normal-V(.6,.8)).norm()<1.e-12,
          "open-end cap normal");
    check(track.contacts({2.,.1},.6).empty(), "extrapolated beyond the endpoint");
    const ProfileContactGeometry valley({{-2.,1.},{-1.,0.},{0.,-.3},{1.,0.},{2.,1.}});
    const auto both=valley.contacts({0.,2.},2.2);
    check(both.size()==2 && both.front().normal.x()>.7 && both.back().normal.x()<-.7,
          "two separated contacts in a concave profile");
    const V c(.1,.35);
    const auto hit=valley.closest(c,.7);
    const V tangent(-hit.normal.y(),hit.normal.x());
    const auto plus=valley.closest(c+1.e-6*tangent,.7), minus=valley.closest(c-1.e-6*tangent,.7);
    check(((plus.normal-minus.normal)/2.e-6-tangent*hit.normalDerivative(.7)).norm()<1.e-7,
          "curvature of signed distance");
    const ProfileContactGeometry loop({{1.,0.},{0.,1.},{-1.,0.},{0.,-1.},{1.,0.}},-1);
    const auto seam=loop.contacts({1.1,0.},.2);
    check(seam.size()==1 && !seam[0].endpoint && (seam[0].normal-V(1.,0.)).norm()<1.e-12,
          "periodic seam continuity");
    bool refused=false;
    try { ProfileContactGeometry bad({{0.,0.},{0.,0.},{1.,0.}}); }
    catch (const std::invalid_argument&) { refused=true; }
    check(refused, "repeated adjacent points accepted");
}

constexpr double height=.00975;
O law() {
    return {{"rail",2},{"roller",1},{"radius",.01},{"center",A{.002,height,0.}},
            {"points",A{A{-.03,0.},A{0.,0.},A{.03,0.}}},{"side",1},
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

    Scene(const A& profiles, bool hull=false, bool stick=false) : tables(fixture(hull)) {
        o.rigidBodyContact=true;
        o.contactStickSlip=stick;
        o.frictionMu=.0;
        o.robotDynamics.insert("profileContacts",profiles);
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

    // Two opposing profiles on the same body, with no automatic hull.
    O top=law();
    top["points"]=A{A{-.03,2.*height},A{.03,2.*height}};
    top["side"]=-1;
    Scene channel({law(),top});
    check(channel.contact->force(channel.q,channel.v,h,0.).norm()<1.e-8,"second working face ignored");

    // A common spatial motion of both bodies must rotate the force with the rail.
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
    check((force.head<3>()-normal*r.col(1)).norm()<1.e-7,"moving rail or z extrusion");

    Scene stop({law()});
    const Vector fast=3.*Vector::Unit(12,1);
    check(stop.contact->needsSubdivision(fast,.001),"missed high-speed approach");
    Vector behind=stop.q;
    behind[1]=-.001;
    check(stop.contact->force(behind,stop.v,h,0.).norm()==0., "back face triggered from outside");
    stop.contact->force(stop.q,stop.v,h,0.,nullptr,true);
    check(stop.contact->force(behind,stop.v,h,0.)[1]>4000., "lost restoring force through working face");
    behind[0]=.032;
    check(stop.contact->force(behind,stop.v,h,0.).norm()==0., "snagged on back of endpoint");
}

void tangent() {
    O curved=law();
    curved["points"]=A{A{-.03,.01},A{-.015,.0025},A{0.,0.},A{.015,.0025},A{.03,.01}};
    Scene s({curved});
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
    std::cout<<"profile tangent relative error "<<relative<<"\n";
    check(relative<1.e-6,"inconsistent Newmark tangent");
}
} // namespace

int main() {
    try {
        geometry();
        pair();
        tangent();
        std::cout<<"Profile contact regressions passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<"\n";
        return 1;
    }
}
