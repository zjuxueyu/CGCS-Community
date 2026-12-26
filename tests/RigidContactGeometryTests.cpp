#include "analysis/RigidContactGeometry.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <vector>

namespace {
using namespace gt::analysis;
using Points = std::vector<Vec3>;
using Shape = RigidContactShape;
using Pose = RigidContactPose;
using Contacts = std::vector<SurfaceContact>;

void check(bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(msg);
}

double gap(const SurfaceContact& c) { return (c.pointA - c.pointB).dot(c.normal); }

void verify(const Contacts& c, int count, double depth, const Vec3& normal) {
    check(int(c.size()) == count, "wrong manifold cardinality");
    for (const auto& hit : c) {
        check((hit.normal-normal).norm() < 1.e-9, "normal sign");
        check((hit.pointA-hit.pointB-depth*normal).norm() < 1.e-9, "invalid witness points");
    }
}

Points corners(double x=1., double y=1., double z=1.) {
    Points v;
    for (double k : {-z,z})
        for (double j : {-y,y})
            for (double i : {-x,x})
                v.emplace_back(i,j,k);
    return v;
}

Shape make(const Points& points) {
    Shape s;
    check(buildRigidContactShape(points,{},s), "failed to build convex solid");
    return s;
}

Eigen::Matrix3d turn(const Vec3& axis, double angle) {
    return Eigen::AngleAxisd(angle,axis.normalized()).toRotationMatrix();
}

void hullAndGround() {
    Shape s;
    auto p = corners();
    p.emplace_back(0.,0.,-1.);
    p.push_back(p.front());
    check(buildRigidContactShape(p, {{0,1,8},{0,8,2},{1,3,8},{2,8,3}}, s) && !s.convexified,
          "surface vertices or duplicate seam");
    check(s.vertices.size()==8 && s.faces.size()==6 && s.edges.size()==12 &&
          std::abs(s.minThickness-2.) < 1.e-10 && std::abs(s.radius-std::sqrt(3.))<1.e-10,
          "cube hull topology and dimensions");
    const Vec3 up(0.,0.,1.);
    verify(groundSurfaceContacts(s,{{.5,1.,.95}},0.,0.),4,-.05,up);
    verify(groundSurfaceContacts(s,{{0.,0.,1.02}},0.,.04),4,.02,up);
    check(groundSurfaceContacts(s,{{0.,0.,1.05}},0.,.04).empty(),"ground margin cull");
    const double a = .31;
    verify(groundSurfaceContacts(s,{{0.,0.,std::sin(a)+std::cos(a)-.1},turn({1,0,0},a)},0.,0.),2,-.1,up);

    p.emplace_back(0.,0.,0.);
    check(buildRigidContactShape(p,{{0,1,10}},s) && s.convexified, "concavity unreported");
    check(!buildRigidContactShape(corners(1.,1.,0.),{},s) && s.vertices.empty(), "flat hull");
    check(!buildRigidContactShape(corners(),{{1,2,12}},s), "bad triangle");
    check(!buildRigidContactShape({{0,0,0},{0,0,1},{0,0,2},{0,0,3}}, {}, s), "line");
    const auto tilt = turn({1,2,3},.73);
    auto rounded = corners();
    for (auto& q : rounded) q = (tilt*q).cast<float>().cast<double>().eval();
    const auto cad = make(rounded);
    check(cad.faces.size()==6 && cad.edges.size()==12, "CAD facet roundoff");
    const Pose aligned{{0.,0.,1.99},tilt.transpose()};
    check(rigidSurfaceContacts(cad,aligned,make(corners()),{},0.).size()==4,
          "rotated CAD surface not planar");
    Points drum;
    for (double z : {-2.,2.})
        for (int k=0;k<24;++k) {
            const double theta = 2.*std::acos(-1.)*k/24;
            drum.emplace_back(.1*std::cos(theta),.1*std::sin(theta),z);
        }
    const auto cylinder = make(drum);
    check(cylinder.sphereRadius==0. && cylinder.faces.size()==26, "drum became sphere");
    const auto tetra = make({{0,0,0},{1,0,0},{0,1,0},{0,0,1}});
    check(tetra.faces.size()==4 && tetra.edges.size()==6, "tetrahedron");
    const Vec3 d(1.,1.,1.);
    verify(nodeSurfaceContacts({.32,.32,.32},tetra,{},0.),1,-.04/d.norm(),d.normalized());
}

void boxes() {
    const Shape box = make(corners());
    const Pose a{{0.,0.,1.96}}, b{};
    const Vec3 up(0.,0.,1.);
    verify(rigidSurfaceContacts(box,a,box,b,0.),4,-.04,up);
    verify(rigidSurfaceContacts(box,b,box,a,0.),4,-.04,-up);
    verify(rigidSurfaceContacts(box,{{0.,0.,2.01}},box,b,.02),4,.01,up);
    check(rigidSurfaceContacts(box,{{2.03,2.03,0}},box,b,.04).empty(), "diagonal margin false contact");
    const Vec3 diag = Vec3(1,1,0).normalized();
    verify(rigidSurfaceContacts(box,{{2.03,2.03,0}},box,b,.05),2,.03*std::sqrt(2.),diag);
    verify(rigidSurfaceContacts(box,{{2.01,2.01,2.01}},box,b,.02),1,.01*std::sqrt(3.),Vec3(1,1,1).normalized());
    const Pose yaw{a.center,turn(up,.7853981633974483)};
    const auto clipped = rigidSurfaceContacts(box,yaw,box,b,0.);
    verify(clipped,4,-.04,up);
    Vec3 sum = Vec3::Zero();
    for (const auto& c : clipped) sum += c.pointB;
    check((sum-4.*up).norm()<1.e-9,"unbalanced face reduction");
    for (double angle : {-.001, .001}) {
        auto small = rigidSurfaceContacts(box,{a.center,turn(up,angle)},box,b,0.);
        verify(small,4,-.04,up);
        Vec3 mean = Vec3::Zero();
        for (const auto& c : small) mean += c.pointB;
        check((mean-4.*up).norm()<1.e-9, "slight yaw unbalanced face manifold");
    }
    // No original corner projects inside the opposing face.
    const auto beam = make(corners(3.,.2,1.));
    verify(rigidSurfaceContacts(beam,{{0,0,1.96},turn(up,1.57)},beam,b,0.),4,-.04,up);
    const auto slope = turn({1,2,3},.52);
    const Vec3 shift(3.,-2.,.4);
    Pose onSlope{shift+slope*a.center,slope};
    Pose floor{shift,slope};
    const auto first = rigidSurfaceContacts(box,onSlope,box,floor,0.);
    verify(first,4,-.04,slope*up);
    onSlope.center += 1.e-6*slope.col(0);
    const auto second = rigidSurfaceContacts(box,onSlope,box,floor,0.);
    verify(second,4,-.04,slope*up);
    for (size_t i = 0; i < first.size(); ++i)
        check((first[i].pointA-second[i].pointA).norm()<1.e-5, "contact order changed");
    check(rigidSurfaceContacts(box,{{1.e3,0,0}},box,b,.01).empty(), "AABB cull");
}

void rounded() {
    const auto box = make(corners());
    const Vec3 offset(.21,-.03,.04);
    Points shell;
    for (int i=-2; i<=2; ++i)
        for (int j=-2; j<=2; ++j)
            for (int k=-2; k<=2; ++k)
                if (std::max({std::abs(i),std::abs(j),std::abs(k)})==2)
                    shell.push_back(offset + .5*Vec3(i,j,k).normalized());
    const auto ball = make(shell);
    check((ball.sphereCenter-offset).norm()<1.e-10 && std::abs(ball.sphereRadius-.5)<1.e-10,
          "off-center tessellated sphere");
    const Vec3 up(0,0,1);
    Pose a{1.4*up-offset};
    verify(rigidSurfaceContacts(ball,a,box,{},0.),1,-.1,up);
    verify(rigidSurfaceContacts(box,{},ball,a,0.),1,-.1,-up);
    verify(rigidSurfaceContacts(ball,a,ball,Pose{.5*up-offset},0.),1,-.1,up);
    verify(groundSurfaceContacts(ball,a,1.,0.),1,-.1,up);
    verify(nodeSurfaceContacts({0.,0.,1.95},ball,a,.10),1,.05,up);
    verify(nodeSurfaceContacts({.4,.5,.95},box,{},0.),1,-.05,up);
    const Vec3 d(1,1,1);
    verify(nodeSurfaceContacts(1.03*d,box,{},.06),1,.03*std::sqrt(3.),d.normalized());
    verify(rigidSurfaceContacts(ball,Pose{1.25*d-offset},box,{},0.),1,.25*std::sqrt(3.)-.5,d.normalized());
    check(nodeSurfaceContacts(1.03*d,box,{},.05).empty(), "corner margin false contact");
}

// Independent box support functions exercise all 15 SAT directions, including
// skew edge pairs. Require a penetrating witness realizing the minimum depth.
void skewEdgeRegression() {
    std::mt19937 rng(50219);
    std::uniform_real_distribution<double> random(-1.,1.);
    auto v = [&]() { return Vec3{random(rng),random(rng),random(rng)}; };
    const Vec3 half(1.,.43,.23);
    const auto box = make(corners(half.x(),half.y(),half.z()));
    int edgeCount = 0;
    for (int trial=0; trial<1500; ++trial) {
        Pose a{1.5*v(),turn(v(),random(rng)*3.)};
        Pose b{{0.,0.,0.},turn(v(),random(rng)*3.)};
        double best = -std::numeric_limits<double>::infinity();
        bool skew = false;
        auto axis = [&](Vec3 n, bool edge) {
            if (n.norm()<1.e-10) return;
            n.normalize();
            double g = std::abs(n.dot(a.center-b.center)) -
                half.dot((a.rotation.transpose()*n).cwiseAbs()+(b.rotation.transpose()*n).cwiseAbs());
            if (g > best) { best=g; skew=edge; }
        };
        for(int i=0;i<3;++i) {
            axis(a.rotation.col(i),false);
            axis(b.rotation.col(i),false);
            for(int j=0;j<3;++j) axis(a.rotation.col(i).cross(b.rotation.col(j)),true);
        }
        const auto hits = rigidSurfaceContacts(box,a,box,b,0.);
        check(hits.empty()==(best>0.),"oriented box SAT mismatch");
        if (hits.empty()) continue;
        if (skew) ++edgeCount;
        double deepest=1.;
        for (const auto& c : hits) {
            const Vec3 u=a.rotation.transpose()*(c.pointA-a.center);
            const Vec3 w=b.rotation.transpose()*(c.pointB-b.center);
            check(std::abs((u.cwiseAbs()-half).maxCoeff())<1.e-8 &&
                  std::abs((w.cwiseAbs()-half).maxCoeff())<1.e-8 &&
                  (c.pointA-c.pointB).cross(c.normal).norm()<1.e-8,"witness outside boundary");
            deepest=std::min(deepest,gap(c));
        }
        check(std::abs(deepest-best)<1.e-7,"wrong SAT depth");
    }
    check(edgeCount>50,"insufficient edge contacts");
    std::cout << "Skew edge cases: " << edgeCount << '\n';
}

void irregularHullRegression() {
    std::mt19937 rng(9031);
    std::uniform_real_distribution<double> random(-1.,1.);
    auto v = [&]() { return Vec3{random(rng),random(rng),random(rng)}; };
    Points cloud;
    for (int i=0;i<18;++i) cloud.push_back(v());
    const auto a = make(cloud);
    cloud.clear();
    for (int i=0;i<14;++i) cloud.push_back(v());
    const auto b = make(cloud);
    for (int trial=0;trial<300;++trial) {
        Pose pa{1.4*v(),turn(v(),random(rng)*3.)}, pb{};
        Points x;
        for (const auto& q:a.vertices) x.push_back(pa.center+pa.rotation*q);
        double best=-1.e100;
        auto test = [&](Vec3 n) {
            if (n.norm()<1.e-10) return;
            n.normalize();
            double p=1.e100,q=-1.e100,r=1.e100,s=-1.e100;
            for (const auto& y:x) {p=std::min(p,n.dot(y));q=std::max(q,n.dot(y));}
            for (const auto& y:b.vertices) {r=std::min(r,n.dot(y));s=std::max(s,n.dot(y));}
            best=std::max(best,std::max(p-s,r-q));
        };
        for (auto& f:a.faces) test(pa.rotation*f.normal);
        for (auto& f:b.faces) test(f.normal);
        for (auto e:a.edges)
            for (auto f:b.edges)
                test((x[e.a]-x[e.b]).cross(b.vertices[f.a]-b.vertices[f.b]));
        auto hits=rigidSurfaceContacts(a,pa,b,pb,0.);
        check(hits.empty()==(best>0.),"irregular polyhedral SAT mismatch");
        if (hits.empty()) continue;
        double deepest=1.;
        for (const auto& c:hits) deepest=std::min(deepest,gap(c));
        check(std::abs(deepest-best)<1.e-7,"irregular polyhedral depth mismatch");
    }
}
} // namespace

int main() {
    try {
        hullAndGround();
        boxes();
        rounded();
        skewEdgeRegression();
        irregularHullRegression();
        std::cout << "Rigid contact geometry tests passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
