// tests/run_solid_modeling_integration_tests.py --source tests/PulleyPlaneTests.cpp
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/MechanismSettings.h"
#include "analysis/PulleyCableTables.h"
#include "rendering/CompoundMesh.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
constexpr double radius=.012, rest=.379127209014276, stiffness=19931.;
using Axes=std::array<int,3>;
using Point=std::array<double,3>;
constexpr Point a{-.135,0.,.022}, b{.135,0.,.022}, c{.014,.1335,.022};

void check(bool good,const char* label) {
    if(!good) throw std::runtime_error(label);
}

void test(const QString& plane,Axes axes,int side) {
    auto toWorld=[&](const Point& v) {
        gt::math::Vector3 xyz;
        for(int i=0;i<3;++i) xyz[axes[i]]=v[i]*(i==1?side:1);
        return xyz;
    };
    const auto asQ=[](const gt::math::Vector3& v) {return QVector3D(v.x(),v.y(),v.z());};
    const Point points[]={a,c,b};
    SolverTables t;
    t.nodeTable.resize(3,4);
    t.solverNodeToSubnodeId={11,22,33};
    gt::model::GuiModel m;
    std::vector<int> sites;
    for(int i=0;i<3;++i) {
        const auto xyz=toWorld(points[i]);
        t.nodeTable(i,0)=i+1;
        t.nodeTable.block<1,3>(i,1)=xyz.transpose();
        BodyRecord r;
        r.nodeId=i+1; r.baseIndex=3*i; r.solverType=4; r.solverNodeIds={i+1};
        r.initialActiveCoords.push_back(xyz);
        t.bodyRecords.push_back(r);
        m.addSingleNode("test",asQ(xyz),1.);
        sites.push_back(m.generalizedNodes().back().subnodes.at(0).id);
    }
    int id=m.addElement("test",sites,1,"Cable",stiffness*rest,rest);
    check(id>0,"Create continuous cable");
    t.modelElementIds={id}; t.lineElementIds={id};
    t.elementTable.resize(1,9);
    t.elementTable << 1,1,stiffness*rest,0,rest,3,1,2,3;
    const QJsonObject spec{{"elementId",id},{"radius",radius},{"side",side},{"plane",plane}};
    const QJsonObject cfg{{"pulleys",QJsonArray{spec}}};
    check(validateMechanismSettings(cfg,&m,false).isEmpty(),"Oriented plane rejected");
    applyPulleyOptions(t,cfg);
    auto sys=CasadiEquilibriumSystemBuilder::build(t);
    const auto x=sys.initialGuess;
    const auto force=sys.residualFunction(x);
    const auto tangent=sys.jacobianFunction(x);
    const auto frame=makeRuntimeResultFrame(buildResultFrame(t,sys.coordinateFunction,x,sys.dofNumber));
    const auto length=pulleyCableLength(a,c,b,radius);
    check(std::abs(pulleyCableLengthAt(frame,id)-length)<1.e-13,"Runtime cable length");
    check(std::abs(frame.elementForces.at(0)-stiffness*(length-rest))<1.e-9,"Recovered cable tension");
    const auto energy=[](const Point& p) {
        return .5*stiffness*std::pow(pulleyCableLength(a,p,b,radius)-rest,2.);
    };
    constexpr double h=1.e-7;
    for(int j:{0,1}) {
        const int col=3+axes[j];
        auto p=c,n=c;
        p[j]+=h; n[j]-=h;
        const double numerical=(j?side:1)*(energy(p)-energy(n))/(2*h);
        check(std::abs(force[col]-numerical)<1.e-5,"AD force");
        auto xp=x,xn=x;
        xp[col]+=h; xn[col]-=h;
        const gt::math::Vector fd=(sys.residualFunction(xp)-sys.residualFunction(xn))/(2*h);
        check((fd-tangent.col(col)).norm()<1.e-4,"AD tangent");
    }
    check(std::abs(force[3+axes[2]])<1.e-12,"Out-of-plane force");

    m.setLineElementSection(id,"cable","round",{{"pulleyRadius",radius},{"pulleyPlane",plane},{"pulleySide",side}});
    const auto path=gt::rendering::compound::route(*m.findElement(id),[&](int node,QVector3D* out) {
        *out=m.findSubnode(node)->localCoord;
        return true;
    });
    check(path.size()==35,"Rendered pulley route");
    double measured=0.;
    for(std::size_t i=1;i<path.size();++i) {
        measured+=(path[i]-path[i-1]).length();
        check(std::abs(path[i][axes[2]]-c[2])<1.e-7,"Arc escaped plane");
    }
    check(std::abs(measured-length)<5.e-6,"Rendered tangent + arc + tangent length");
    gt::model::GeneralizedNode body;
    body.meshParts={QJsonObject{{"key","springL"},{"first",0},{"count",1}},
                    QJsonObject{{"key","pulleyRoute"},{"plane",plane},{"side",side},{"element",id},
                                {"radius",radius},{"springLength",.05}}};
    const auto axis=asQ(toWorld({-1.,-1.,0.})).normalized();
    std::vector<QVector3D> vertices{asQ(toWorld(a))+.054f*axis};
    gt::rendering::compound::springs(body,m,vertices);
    const auto expected=asQ(toWorld(a))+float(.004+.055-.5*(length-rest))*axis;
    check((vertices[0]-expected).length()<1.e-7,"Spring displacement");
}
} // namespace

int main() {
    try {
        check(mechanismAxes(QJsonValue::Undefined)==Axes{0,1,2},"Default XY");
        for(const auto& invalid:{"XX","XYX","","UV"}) {
            bool rejected=false;
            try { (void)mechanismAxes(invalid); } catch(const std::invalid_argument&) {rejected=true;}
            check(rejected,"Invalid plane accepted");
        }
        for(int side:{1,-1}) {
            test("XY",{0,1,2},side); test("XZ",{0,2,1},side);
            test("YX",{1,0,2},side); test("YZ",{1,2,0},side);
            test("ZX",{2,0,1},side); test("ZY",{2,1,0},side);
        }
        std::cout<<"Pulley plane tests passed.\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
