// tests/run_solid_modeling_integration_tests.py --source tests/SurfaceGeometryTests.cpp
#include "analysis/SurfaceGeometry.h"
#include <Eigen/Geometry>
#include <QJsonArray>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::analysis::surface3d;
using Obj=QJsonObject;
using Arr=QJsonArray;
const M I=M::Identity();
const V O=V::Zero();

void check(bool ok,const char* what) {
    if (!ok) throw std::runtime_error(what);
}
void near(double x,double y,const char* what,double eps=1.e-8) {
    if (!(std::abs(x-y)<eps)) {
        std::cerr << what << ": got " << x << ", expected " << y << '\n';
        throw std::runtime_error(what);
    }
}
Obj ball(V c,double radius) {
    return {{"kind","sphere"},{"center",Arr{c.x(),c.y(),c.z()}},{"radius",radius}};
}
void quad(Arr& tris,V a,V b,V c,V d) {
    for (V p:{a,b,c,a,c,d}) tris.append(Arr{p.x(),p.y(),p.z()});
}
Obj sheet(double dx,double dy,double z,bool up=true) {
    Arr tris;
    if (!up) dx=-dx;
    quad(tris,{-dx,-dy,z},{dx,-dy,z},{dx,dy,z},{-dx,dy,z});
    return {{"kind","plane"},{"triangles",tris}};
}
Geometry pairOf(const Obj& master,const Obj& slave) {
    return Geometry(Obj{{"master",master},{"slave",slave}});
}
void verify(const std::vector<Hit>& hits) {
    double sum=0.;
    for (const auto& hit:hits) {
        near(hit.n.norm(),1.,"normal magnitude");
        near((hit.a-hit.b).dot(hit.n),hit.gap,"witness gap");
        check(hit.weight>0.,"nonpositive weight");
        sum+=hit.weight;
    }
    near(sum,1.,"contact weights");
}
void pointAndFace() {
    const auto floor=sheet(2,2,0);
    auto pair=pairOf(floor,ball({0,0,2},.25));
    check(pair.contacts(I,O).empty(),"separated ball");
    auto hits=pair.contacts(I,{0,0,-1.751});
    check(hits.size()==1,"duplicate at tessellation seam"); verify(hits);
    near(hits[0].gap,-.001,"ball penetration");
    near(hits[0].n.z(),1.,"ball normal");
    check(pair.contacts(I,{0,0,-2.05}).empty(),"sphere centre on non-working side");
    verify(pair.contacts(I,{0,0,-1.75+4.e-9},1.e-8));
    auto reverse=pairOf(ball({0,0,.249},.25),floor);
    hits=reverse.contacts(I,O); verify(hits);
    near(hits[0].gap,-.001,"reverse penetration");
    near(hits[0].n.z(),-1.,"reverse normal");
    near(pair.impactFraction(I,O,I,{0,0,-5}),.35,"tunnelling through sheet");
    near(pair.impactFraction(I,{3,0,0},I,{3,0,-5}),1.,"outside finite sheet");
    near(pair.impactFraction(I,{0,0,-1.751},I,O),1.,"initial contact");
    auto two=pairOf(ball(O,.5),ball({3,0,0},.25));
    near(two.impactFraction(I,O,I,{-6,0,0}),.375,"ball through ball");
    near(two.impactFraction(I,{0,.76,0},I,{-6,.76,0}),1.,"grazing near miss");
    near(two.impactFraction(I,{0,.75,0},I,{-6,.75,0}),.5,"tangent ball",2.e-5);
}
void meshPatches() {
    auto pair=pairOf(sheet(2,2,0),sheet(.8,.7,0,false));
    auto hits=pair.contacts(I,{0,0,-.0001});
    verify(hits);check(hits.size()==4,"flat manifold");
    for (const auto& h:hits) near(h.gap,-.0001,"flat gap");
    check(pair.contacts(I,{0,0,1.}).empty(),"separated sheets");
    verify(pair.contacts(I,{0,0,4.e-9},1.e-8));
    near(pair.impactFraction(I,{0,0,1.},I,{0,0,.2}),1.,"separated sheet sweep");
    const M tilt=Eigen::AngleAxisd(.02,V::UnitY()).toRotationMatrix();
    const auto tilted=pair.contacts(tilt,{0,0,.006});
    verify(tilted);
    check(tilted.front().gap < -.009,"tilted corner incorrectly rejected");
    near(pair.impactFraction(I,{0,0,1},I,{0,0,-2}),1./3.,"sheet through sheet");
    auto strips=pairOf(sheet(3,.25,0),sheet(.2,4,0,false));
    hits=strips.contacts(I,{0,0,-.0002});
    verify(hits);check(hits.size()==4,"crossed edges without interior vertices");
    Arr valley;
    quad(valley,{-1,-1,1},{0,-1,0},{0,1,0},{-1,1,1});
    quad(valley,{0,-1,0},{1,-1,1},{1,1,1},{0,1,0});
    auto groove=pairOf({{"kind","mesh"},{"triangles",valley}},ball({0,0,1.5},.5));
    hits=groove.contacts(I,{0,0,-.9});
    verify(hits);check(hits.size()==2,"both walls of concave groove");
    for (const auto& h:hits) near(h.gap,.6/std::sqrt(2.)-.5,"groove gap");
    check(groove.contacts(I,{0,0,-.6}).empty(),"concavity incorrectly filled");
    near(groove.impactFraction(I,O,I,{0,0,-2}),(1.5-std::sqrt(.5))/2.,"valley TOI");
}
void rotation() {
    const auto pair=pairOf(sheet(2,2,-.75),ball({1,0,0},.05));
    const double theta=3.;
    const M end=Eigen::AngleAxisd(theta,V::UnitY()).toRotationMatrix();
    check(pair.contacts(I,O).empty() && pair.contacts(end,O).empty(),"rotation endpoints");
    near(pair.impactFraction(I,O,end,O),std::asin(.7)/theta,"rotational swept arc");
    RigidContactShape box;
    std::vector<Vec3> v;
    for (double z:{-.5,.5}) for (double y:{-.5,.5}) for (double x:{-.5,.5}) v.emplace_back(x,y,z);
    const std::vector<std::array<int,3>> tris{{0,2,1},{2,3,1},{4,5,6},{5,7,6},{0,1,4},{1,5,4},
        {2,6,3},{3,6,7},{0,4,2},{2,4,6},{1,3,5},{3,7,5}};
    check(buildRigidContactShape(v,tris,box),"box construction");
    RigidContactPose a0,a1,b0,b1;
    a0.center.x()=-4.;a1.center.x()=4.;b1.center.x()=-1.;
    near(rigidImpactFraction(box,a0,a1,box,b0,b1),1./3.,"moving boxes");
    RigidContactShape sphere;sphere.sphereRadius=.25;
    near(rigidImpactFraction(sphere,a0,a1,box,b0,b1),3.25/9.,"moving sphere and box");
}

void striker() {
    // Downward finite Ø24 mm disk against the finite upper carriage.
    constexpr int count=40;
    constexpr double radius=.012,top=.22,height=.510,travel=.655;
    const V origin(0.,.12145767,top);
    const V centre=origin+height*V::UnitZ();
    const auto point=[](const V& x){return Arr{x.x(),x.y(),x.z()};};
    const auto rim=[&](int i)->V {
        const double angle=2.*std::numbers::pi*(i%count)/count;
        return centre+radius*V(std::cos(angle),std::sin(angle),0.);
    };
    Arr disk,table;
    for (int i=0;i<count;++i) {
        disk.append(point(rim(i+1)));disk.append(point(rim(i)));disk.append(point(centre));
    }
    quad(table,origin+V(-.014,-.039,0),origin+V(.014,-.039,0),
               origin+V(.014,.035,0),origin+V(-.014,.035,0));
    const auto pair=pairOf({{"kind","plane"},{"triangles",table}},{{"kind","plane"},{"triangles",disk}});
    const double toi=pair.impactFraction(I,O,I,{0,0,-travel});
    near(toi,height/travel,"24 mm striker impact",1.e-10);
    near(pair.impactFraction(I,O,I,{0,.010,-travel}),height/travel,"parallel face with lateral drift",1.e-10);
    near(pair.impactFraction(I,O,I,{0,.015,0}),1.,"pure in-plane motion");
    near(pair.impactFraction(I,{.04,0.,0.},I,{.04,0.,-travel}),1.,"finite striker off target");
    const auto hits=pair.contacts(I,{0,0,-height-.0001});
    verify(hits);check(hits.size()>=3,"disk support manifold");
    for (const auto& h:hits) near(h.gap,-.0001,"disk indentation");
    std::cout.precision(14);
    std::cout << "24 mm striker, TOI = " << toi << ", travel = " << toi*travel << " m\n";
}

void validation() {
    const Obj plane=sheet(1.,1.,0.);
    auto rejects=[](auto run) {
        try { run(); }
        catch (const std::invalid_argument&) { return; }
        throw std::runtime_error("Invalid contact geometry was accepted.");
    };
    const auto invalid=[&](Obj x,const char* key,QJsonValue value) {
        x.insert(key,value);
        rejects([&]{(void)pairOf(plane,x);});
    };
    const double inf=std::numeric_limits<double>::infinity();
    invalid(plane,"kind","tube");
    invalid(plane,"kind",QJsonValue::Undefined);
    invalid(plane,"triangles",Arr{Arr{0,0,0}});
    invalid(plane,"triangles",Arr{Arr{0,0,0},Arr{1,0,inf},Arr{0,1,0}});
    invalid(ball(O,1.),"radius",inf);
    invalid(ball(O,1.),"triangles","invalid");
    Obj cyl{{"kind","cylinder"},{"center",Arr{0,0,1}},{"axis",Arr{1,0,0}},{"radius",.2},
            {"range",Arr{-.4,.4}},{"triangles",plane["triangles"]}};
    Obj rail{{"kind","extrusion"},{"plane","YZ"},{"points",Arr{Arr{-1,0},Arr{1,0}}},
             {"side",1},{"range",Arr{-.4,.4}},{"triangles",plane["triangles"]}};
    (void)pairOf(rail,cyl);
    invalid(cyl,"axis",Arr{0,0,2});invalid(cyl,"center",Arr{0,1});
    invalid(cyl,"range",Arr{.4,.4});invalid(cyl,"radius",0.);
    invalid(rail,"range",Arr{-1,inf});invalid(rail,"side",0);invalid(rail,"plane","YY");
    invalid(rail,"points",Arr{Arr{0,0},Arr{0,0}});
    invalid(rail,"points",Arr{Arr{0,0},Arr{0,inf}});
    invalid(rail,"points",Arr{Arr{0,0},Arr{1,"0"}});
    const auto pair=pairOf(rail,cyl);
    rejects([&]{(void)pair.contacts(I,O,inf);});
    rejects([&]{(void)pair.impactFraction(I,O,I,{0,0,inf});});
}
} // namespace

int main() {
    try {
        pointAndFace();meshPatches();rotation();striker();validation();
        std::cout << "Surface geometry tests passed.\n";return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';return 1;
    }
}
