#include "analysis/MembraneConstitutive.h"
#include "analysis/MembraneMaterial.h"
#include "model/DesignBaselineService.h"
#include "io/ProjectFileService.h"
#include "postprocessing/MainWindowPostProcessingHelpers.h"
#include <QCoreApplication>
#include <casadi/casadi.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>

namespace {
using casadi::SX;
using casadi::DM;
using gt::math::Vector3;
using Triangle = std::array<Vector3, 3>;
int checks = 0, failures = 0;
void check(bool value, const char* description) {
    ++checks;
    if (!value) { ++failures; std::cout << "FAIL " << description << '\n'; }
}
SX point(const SX& q, int i) { return q(casadi::Slice(3*i, 3*i+3)); }
SX dot3(const SX& a, const SX& b) { return SX::dot(a,b); }
std::array<double,3> metric(const Triangle& p) {
    const Vector3 a=p[1]-p[0], b=p[2]-p[0]; return {a.dot(a),a.dot(b),b.dot(b)};
}
double norm(const DM& a) {double v=0;for(double x:a.nonzeros())v+=x*x;return std::sqrt(v);}
double relative(const DM& a,const DM& b) {return norm(a-b)/std::max(1.,norm(b));}
std::vector<double> flat(const Triangle& p) {
    std::vector<double> v;for(const auto& x:p)for(int i=0;i<3;++i)v.push_back(x(i));return v;
}
std::vector<DM> evaluate(const SX& q,const SX& energy,const Triangle& p) {
    SX force=SX::gradient(energy,q);
    return casadi::Function("check",{q},{energy,force,SX::jacobian(force,q)})(std::vector<DM>{DM(flat(p))});
}
SX energy(const SX& q,const std::array<double,3>& G,double E1h,double E2h,double Gh,double nu,double angle) {
    SX a=point(q,1)-point(q,0),b=point(q,2)-point(q,0);
    return gt::analysis::membraneMaterialEnergy<SX>({dot3(a,a),dot3(a,b),dot3(b,b)},
        {G[0],G[1],G[2]},E1h,E2h,Gh,nu,angle);
}
SX cartesianEnergy(const SX& q,const Triangle& p,double E1h,double E2h,double Gh,double nu,double angle) {
    // Independent F calculation; reference coordinates lie in the XY plane.
    Eigen::Matrix2d X,R;
    X.col(0)=(p[1]-p[0]).head<2>();X.col(1)=(p[2]-p[0]).head<2>();
    R<<std::cos(angle),-std::sin(angle),std::sin(angle),std::cos(angle);
    const Eigen::Matrix2d B=(R.transpose()*X).inverse();
    SX a=point(q,1)-point(q,0),b=point(q,2)-point(q,0);
    SX f1=B(0,0)*a+B(1,0)*b,f2=B(0,1)*a+B(1,1)*b;
    SX e1=.5*(dot3(f1,f1)-1),e2=.5*(dot3(f2,f2)-1),gamma=dot3(f1,f2);
    const double d=1-nu*nu*E2h/E1h;
    return .5*std::abs(X.determinant())*.5*(E1h/d*e1*e1+2*nu*E2h/d*e1*e2+E2h/d*e2*e2+Gh*gamma*gamma);
}
void patches() {
    SX q=SX::sym("q",9);const double Eh=2e6,nu=.3,Gh=Eh/(2*(1+nu));
    const std::vector<Triangle> triangles{
        {Vector3(0,0,0),Vector3(1,0,0),Vector3(0,1,0)},
        {Vector3(0,0,0),Vector3(2,0,0),Vector3(0,1,0)},
        {Vector3(0,0,0),Vector3(1,0,0),Vector3(.3,1,0)}};
    std::vector<Eigen::Matrix3d> deformations;
    Eigen::Matrix3d F=Eigen::Matrix3d::Identity();F(0,1)=1e-4;deformations.push_back(F);
    F=Eigen::Matrix3d::Identity();F(0,0)=std::sqrt(1.02);F(1,1)=std::sqrt(.994);deformations.push_back(F);
    F<<1.02,.06,0,.01,.99,0,0,0,1;deformations.push_back(F);
    deformations.push_back(1.01*Eigen::Matrix3d::Identity());
    const Eigen::Matrix3d rotation=Eigen::AngleAxisd(.73,Vector3(1,2,3).normalized()).toRotationMatrix();
    deformations.push_back(rotation);
    for(const auto& triangle:triangles)for(const auto& deform:deformations) {
        double first=-1;std::array<int,3> order{0,1,2};
        do {
            Triangle r,x;for(int i=0;i<3;++i){r[i]=triangle[order[i]];x[i]=deform*r[i]+Vector3(1,2,-3);}
            const auto a=evaluate(q,energy(q,metric(r),Eh,Eh,Gh,nu,0),x);
            const auto b=evaluate(q,cartesianEnergy(q,r,Eh,Eh,Gh,nu,0),x);
            check(relative(a[0],b[0])<1e-9,"Cartesian energy");
            check(relative(a[1],b[1])<1e-8,"Cartesian nodal forces");
            check(relative(a[2],b[2])<1e-10,"Cartesian tangent stiffness");
            if(first<0)first=a[0].scalar();
            check(std::abs(a[0].scalar()-first)<1e-8*std::max(1.,first),"node permutation invariance");
        } while(std::next_permutation(order.begin(),order.end()));
    }
    Triangle ref=triangles.back(),x;for(int i=0;i<3;++i)x[i]=deformations[2]*ref[i];
    for(double angle:{0.,.4,1.1}) {
        const auto a=evaluate(q,energy(q,metric(ref),1e6,3e5,2e5,.23,angle),x);
        const auto b=evaluate(q,cartesianEnergy(q,ref,1e6,3e5,2e5,.23,angle),x);
        check(relative(a[0],b[0])<1e-10,"orthotropic energy with rotation");
        check(relative(a[1],b[1])<1e-10,"orthotropic force with rotation");
        check(relative(a[2],b[2])<1e-10,"orthotropic tangent with rotation");
    }
}
SX areaEnergy(const SX& q,double tension) {
    SX a=point(q,1)-point(q,0),b=point(q,2)-point(q,0);
    SX cross=SX::cross(a,b);return tension*.5*SX::sqrt(dot3(cross,cross));
}
void baselines() {
    SX q=SX::sym("q",9);
    const Triangle x{Vector3(0,0,0),Vector3(2,.4,.1),Vector3(.3,1.1,.2)};
    for(const auto& profile:std::vector<std::array<double,3>>{{1e6,2e5,.2},{2e5,1e6,.2},{1e6,1e6,.3},{1e6,2e4,-.3}})
    for(double N:{-1000.,0.,1.,1000.,20000.,1e6})for(double angle:{0.,.4,1.1}) {
        const double E1h=profile[0],E2h=profile[1],nu=profile[2],Gh=std::sqrt(E1h*E2h)/3;
        std::array<double,3> G{};
        bool ok=gt::analysis::computeOrthotropicReferenceMetricFromIsotropicTension(x[0],x[1],x[2],N,
                E1h/.001,E2h/.001,Gh/.001,nu,.001,angle,&G);
        if(!ok)std::cout<<"baseline parameters "<<E1h<<' '<<E2h<<' '<<nu<<' '<<N<<' '<<angle<<'\n';
        check(ok,"spatial equibiaxial baseline exists");if(!ok)continue;
        const auto a=evaluate(q,energy(q,G,E1h,E2h,Gh,nu,angle),x),b=evaluate(q,areaEnergy(q,N),x);
        check(relative(a[1],b[1])<1e-8,"Type 0/1 forces continuous");
        check(G[0]>0&&G[0]*G[2]-G[1]*G[1]>0,"baseline metric positive definite");
    }
    std::array<double,3> untouched{7,8,9};
    check(!gt::analysis::computeOrthotropicReferenceMetricFromIsotropicTension(x[0],x[0],x[2],1e3,1e9,2e8,1e8,.2,.001,.4,&untouched),"degenerate baseline rejected");
    check(untouched==std::array<double,3>{7,8,9},"failed baseline leaves output untouched");
    check(!gt::analysis::computeOrthotropicReferenceMetricFromIsotropicTension(x[0],x[1],x[2],1e3,1e9,2e8,1e8,.2,0,.4,&untouched),"zero thickness rejected");
    gt::model::GuiModel model;std::vector<int> ids;
    for(const auto&p:x){int owner=model.addSingleNodePrecise("p",p);ids.push_back(model.findGeneralizedNode(owner)->subnodes[0].id);}
    int id=model.addMembraneElement("membrane",ids,0,1e6,20000,.3,{},0,1e9,.001,0);
    check(id>0,"baseline source added");
    check(model.updateMembraneMaterialModel(id,"orthotropic",1e9,2e8,1e8,.2,.4),"baseline material assigned");
    QString error;gt::model::DesignBaselineSummary summary;
    check(gt::model::DesignBaselineService::applyType1Baseline(model,&summary,&error),"actual baseline service");
    const auto* e=model.findElement(id);
    check(e&&e->analysisType==1&&summary.convertedType0Count==1,"service commits conversion");
    if(e){
        const auto a=evaluate(q,energy(q,e->referenceMetric,1e6,2e5,1e5,.2,.4),x),b=evaluate(q,areaEnergy(q,20000),x);
        check(relative(a[1],b[1])<1e-8,"actual service force continuity");
        gt::model::GuiModel restored;
        check(gt::io::ProjectFileService::loadModelObject(gt::io::ProjectFileService::modelObject(model),restored,&error),"baseline project roundtrip");
        const auto* saved=restored.findElement(id);
        check(saved&&saved->referenceMetric==e->referenceMetric,"reference metric persisted");
    }
}
void contours() {
    gt::model::GuiModel model;
    Triangle x{Vector3(0,0,0),Vector3(std::sqrt(1.02),0,0),Vector3(0,std::sqrt(.994),0)};
    std::vector<int> ids;for(const auto&p:x){int owner=model.addSingleNodePrecise("p",p);ids.push_back(model.findGeneralizedNode(owner)->subnodes[0].id);}
    gt::model::Element e;e.family="membrane";e.analysisType=1;e.subnodeIds=ids;e.referenceMetric={1,0,1};e.stiffness=2e6;e.poissonRatio=.3;e.thickness=.001;
    using C=gt::mainwindow_post::MembraneContourComponent;
    double n1=0,n2=0,n12=0,mpa=0;
    check(gt::mainwindow_post::membraneContourForcePerLength(e,model,10000,C::N1,&n1),"N1 contour");
    check(gt::mainwindow_post::membraneContourForcePerLength(e,model,10000,C::N2,&n2),"N2 contour");
    check(gt::mainwindow_post::membraneContourForcePerLength(e,model,10000,C::N12,&n12),"N12 contour");
    check(std::abs(n1-20000)<1e-6&&std::abs(n2)<1e-6&&std::abs(n12)<1e-6,"uniaxial contours keep separate components");
    check(gt::mainwindow_post::signedMembraneContourStressMpa(e,model,10000,C::N1,&mpa)&&std::abs(mpa-20)<1e-8,"PK2 stress units");
    e.referenceMetric={0,0,0};
    check(!gt::mainwindow_post::membraneContourForcePerLength(e,model,10000,C::N1,&n1),"invalid metric not masked by scalar fallback");
    e.analysisType=0;
    check(gt::mainwindow_post::membraneContourForcePerLength(e,model,7,C::N1,&n1)&&n1==7,"Type 0 tension preserved");
    check(gt::mainwindow_post::membraneContourForcePerLength(e,model,7,C::N12,&n12)&&n12==0,"Type 0 shear zero");
    gt::analysis::MembraneStressResult stress;
    check(!gt::analysis::computeIsotropicMembraneStress({1,0,1},{0,0,0},2e6,.3,&stress),"invalid reference stress rejected");
}
}
int main(int argc,char**argv) {
    QCoreApplication app(argc,argv);
    patches();baselines();contours();
    std::cout<<"RESULT checks="<<checks<<" failures="<<failures<<std::endl;
    return failures?1:0;
}
