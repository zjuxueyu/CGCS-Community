// Standalone dynamic regression for finite extrusions in all six ordered planes.
#include "analysis/DynamicSurfaceContact.h"
#include "analysis/MechanismPlane.h"
#include <Eigen/Geometry>
#include <QJsonArray>
#include <QJsonObject>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::math;
using A=QJsonArray;
using O=QJsonObject;
constexpr double height=.00975, h=1.e-4, k=4.e5, normal=k*(.01-height-1.e-7);

void check(bool ok,const char* what) {
    if (!ok) throw std::runtime_error(what);
}

// Both faces move. The cylinder centre is offset from its body's
// reference point both in and out of the working plane.
struct Fixture {
    SolverTables t;
    DynamicAnalysisOptions o;
    std::vector<QString> warnings;
    Vector q=Vector::Zero(12),v=Vector::Zero(12);
    Vector3 origin{.137,-.041,.226},site;
    int uAxis,vAxis,extrusion;
    O spec,master,slave;
    explicit Fixture(const QString& plane) {
        auto axes=mechanismAxes(plane);
        uAxis=axes[0]; vAxis=axes[1]; extrusion=axes[2];
        const Vector3 arm=.002*Vector3::Unit(uAxis)+.005*Vector3::Unit(extrusion);
        const Vector3 across=.01*Vector3::Unit(vAxis);
        for (int id:{1,2}) {
            auto& b=t.bodyRecords.emplace_back();
            b.nodeId=id;
            b.solverType=3;
            b.baseIndex=6*(id-1);
            const Vector3 p=origin+(id==1?height:0.)*Vector3::Unit(vAxis);
            b.activeSubnodeIds={10*id,10*id+1,10*id+2};
            b.initialActiveCoords={p+arm,p+across,p-arm-across};
            q.segment<3>(b.baseIndex)=p;
        }
        site=t.bodyRecords.front().initialActiveCoords.front();
        const Vector3 axis=Vector3::Unit(extrusion);
        const double x=origin[extrusion],z=site[extrusion];
        master={{"kind","extrusion"},{"plane",plane},{"side",1},
                {"points",A{point(-.03),point(0.),point(.03)}},{"range",A{x-.04,x+.04}}};
        slave={{"kind","cylinder"},{"axis",A{axis.x(),axis.y(),axis.z()}},
               {"center",A{site.x(),site.y(),site.z()}},{"radius",.01},{"range",A{z-.003,z+.003}}};
        spec={{"masterBody",2},{"slaveBody",1},{"stiffness",k},{"mu",.35},{"dampingRatio",0.}};
        o.rigidBodyContact=true;
        o.contactStickSlip=false;
    }
    A point(double along,double up=0.) const { return A{origin[uAxis]+along,origin[vAxis]+up}; }
    std::unique_ptr<DynamicSurfaceContact> make() {
        spec["surfacePair"]=O{{"master",master},{"slave",slave}};
        o.robotDynamics["surfaceContacts"]=A{spec};
        auto p=std::make_unique<DynamicSurfaceContact>(t,o,warnings);
        SparseMatrix m(12,12);
        m.setIdentity();
        check(p->initialize(m,m,warnings)>0.,"missing contact step estimate");
        return p;
    }
};

void forces(Fixture& s) {
    auto p=s.make();
    const Vector base=p->force(s.q,s.v,h,0.);
    check(std::abs(base[s.vAxis]-normal)<1.e-7 && std::abs(base[s.uAxis])+std::abs(base[s.extrusion])<1.e-8,
          "non-XY normal or site placement");
    const Vector3 torque=(s.site-s.q.head<3>()).cross(base.head<3>());
    check((base.segment<3>(3)-torque).norm()<1.e-8,"wrong slave moment");
    Vector shifted=s.q;
    shifted[s.extrusion]+=.02;
    check((p->force(shifted,s.v,h,0.).head<3>()-base.head<3>()).norm()<1.e-8,
          "extrusion generated a spurious normal");
    shifted[s.extrusion]+=.03;
    check(p->force(shifted,s.v,h,0.).isZero(),"contact beyond finite face width");
    Vector slide=s.v;
    slide[s.uAxis]=.1;
    const Vector f=p->force(s.q,slide,h,0.);
    check(f[s.uAxis]<0. && (f.head<3>()+f.segment<3>(6)).norm()<1.e-9,
          "friction direction or force imbalance");
    const Vector3 moment=f.segment<3>(3)+f.tail<3>()+
        (s.q.head<3>()-s.q.segment<3>(6)).cross(f.head<3>());
    check(moment.norm()<1.e-8,"unbalanced spatial couple");
    slide[6+s.uAxis]=.1;
    check((p->force(s.q,slide,h,0.)-base).norm()<1.e-7,"friction under common translation");

    p.reset();
    s.spec["dampingRatio"]=.25;
    p=s.make();
    Vector approach=s.v;
    approach[s.vAxis]=-.1;
    check(p->force(s.q,approach,h,0.)[s.vAxis]>normal,"impact damping lost");
    approach[s.vAxis]=3.;
    check(p->force(s.q,approach,h,0.).norm()<1.e-8,"dashpot pulled on separating surface");
}

void curvature() {
    Fixture s("ZY");
    s.master["points"]=A{s.point(-.03,.01),s.point(-.015,.0025),s.point(0.),
                       s.point(.015,.0025),s.point(.03,.01)};
    s.q[3]=.013;
    s.q[9]=-.021;
    s.v[s.uAxis]=.009;
    s.v[s.extrusion]=.004;
    auto p=s.make();
    SparseMatrix tangent;
    // Keep the velocity perturbation small relative to the friction law's
    // regularization speed when the Newmark slope 2/h is large.
    constexpr double slope=2./h,eps=4.e-6/slope;
    check(p->force(s.q,s.v,h,slope,&tangent).norm()>1.,"curved ZY surface lost");
    // Test the curved surface Jacobian on motions preserving parallel
    // generators. General out-of-plane rotation uses triangle witnesses.
    double error2=0.,scale2=0.;
    const Matrix jac(tangent);
    for (int i:{0,1,2,3,6,7,8,9}) {
        const Vector delta=eps*Vector::Unit(12,i);
        const Vector plus=p->force(s.q+delta,s.v+slope*delta,h,slope);
        const Vector minus=p->force(s.q-delta,s.v-slope*delta,h,slope);
        const Vector fd=(plus-minus)/(2.*eps);
        error2+=(fd-jac.col(i)).squaredNorm();
        scale2+=fd.squaredNorm();
    }
    const double relative=std::sqrt(error2/scale2);
    std::cout<<"ZY surface tangent relative error "<<relative<<"\n";
    check(relative<1.e-6,"wrong curvature or friction tangent");
}

void validation() {
    Fixture s("ZY");
    const auto rejected=[&] {
        try { s.make(); } catch (const std::invalid_argument&) { return true; }
        return false;
    };
    s.master["plane"]="YY";
    check(rejected(),"invalid extrusion plane accepted");
    s.master["plane"]="ZY";
    s.spec["slaveBody"]=2;
    check(rejected(),"self contact accepted");
    s.spec["slaveBody"]=1;
    s.slave.remove("center");
    check(rejected(),"cylinder without centre accepted");
}
} // namespace

int main() {
    try {
        for (const auto* plane:{"XY","XZ","YX","YZ","ZX","ZY"}) {
            Fixture s(plane);
            forces(s);
        }
        curvature();
        validation();
        std::cout<<"Dynamic extrusion regressions passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<"\n";
        return 1;
    }
}
