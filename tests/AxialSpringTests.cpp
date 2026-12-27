// tests/run_solid_modeling_integration_tests.py --source tests/AxialSpringTests.cpp
#include "analysis/FormFindingService.h"
#include "model/AxialSpring.h"
#include <QCoreApplication>
#include <QJsonArray>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::model;
using namespace gt::analysis;
using A=QJsonArray;
using O=QJsonObject;
void require(bool ok,const char* why) { if(!ok) throw std::runtime_error(why); }
void near(double a,double b,double tol=1.e-6) {
    if(!(std::abs(a-b)<tol)) {
        std::cerr<<a<<" vs "<<b<<std::endl;
        throw std::runtime_error("Numerical mismatch");
    }
}
void exercise(O input,double L,double expected,double tangent) {
    GuiModel model;
    model.addSingleNode("anchor",{},1.f);
    model.addSingleNode("tip",{0,0,float(L)},1.f);
    input["freeLength"]=1.;
    QString error;
    const int id=setAxialSpring(model,0,"spring",1,2,input,&error);
    require(id>0,qPrintable(error));
    auto* e=model.findElement(id);
    auto s=springSettings(*e);
    near(springForce(s,L),expected);
    const double h=1.e-6;
    near((springEnergy(s,L+h)-springEnergy(s,L-h))/(2*h),expected);
    require(!setAxialSpring(model,id,"corrupt",1,2,{{"freeLength",-1.}},&error),"accepted negative free length");
    require(springSettings(*model.findElement(id))==s,"partial update on error");
    const auto tables=FormFindingModelBuilder::build(model,{});
    const auto graph=CasadiEquilibriumSystemBuilder::build(tables);
    const auto q=graph.initialGuess;
    require(graph.dofNumber==6 && q.size()==6,"two free point masses");
    auto f=graph.residualFunction(q);
    auto K=graph.jacobianFunction(q);
    near(f[5],expected);
    near(f[2],-expected);
    near(K(5,5),tangent);
    near(K(5,2),-tangent);
    near(K(3,3),expected/L);
    for(int i=0;i<q.size();++i) {
        auto a=q,b=q;
        a[i]+=h;b[i]-=h;
        near(((graph.residualFunction(a)-graph.residualFunction(b))/(2*h)-K.col(i)).norm(),0.);
    }
}
}
int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        O bilateral{{"stiffness",120.},{"curve",A{A{-.5,-45.},A{-.25,-20.},A{0.,0.},A{.25,15.},A{.5,45.}}}};
        exercise(bilateral,.625,-32.5,100.);
        exercise(bilateral,.875,-10.,80.);
        exercise(bilateral,1.125,7.5,60.);
        exercise(bilateral,1.625,60.,120.);
        O stop{{"mode","compression"},{"stiffness",80.},{"solidLength",.75},{"stopStiffness",800.}};
        exercise(stop,.625,-130.,880.);
        exercise(stop,1.125,0.,0.);
        exercise({{"mode","tension"},{"stiffness",30.}},.875,0.,0.);
        exercise({{"mode","tension"},{"stiffness",30.}},1.25,7.5,30.);
        exercise({{"mode","damper"},{"damping",10.}},1.25,0.,0.);
        std::cout<<"Spring energy, AD equilibrium residuals and tangents OK"<<std::endl;
    } catch(std::exception& e) { std::cerr<<e.what()<<std::endl;return 1; }
}
