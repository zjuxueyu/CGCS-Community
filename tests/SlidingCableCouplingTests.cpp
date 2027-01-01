// Standalone native integration test. Link with the application objects except main.cpp.
#include "analysis/SlidingCableLaw.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/PulleyCable.h"
#include <QCoreApplication>
#include <iostream>
#include <stdexcept>
using namespace gt::analysis;
using namespace gt::math;
namespace {
void check(bool ok,const char* msg){if(!ok)throw std::runtime_error(msg);}
void addPoint(SolverTables& t,Vector& x,int i,const Vector3& p){
    x.segment(3*i,3)=p;
    t.nodeTable(i,0)=i+1;
    t.nodeTable.block(i,1,1,3)=p.transpose();
    BodyRecord b;b.nodeId=i+1;b.solverType=4;b.baseIndex=3*i;b.solverNodeIds={i+1};
    b.ownedSubnodeIds=b.activeSubnodeIds={i+1};b.initialOwnedCoords=b.initialActiveCoords={p};
    t.referencedSubnodeIds.push_back(i+1);
    b.mass=1.;t.bodyRecords.push_back(b);t.solverNodeToSubnodeId.push_back(i+1);t.subnodeIdToSolverId[i+1]=i+1;
}
void sharedGuide(){
    // Two independent material paths share node 3. The last path is disconnected.
    SolverTables t;
    t.nodeTable=Matrix::Zero(9,4);
    Vector x=Vector::Zero(27+2); // leave room for two constraint multipliers
    const Vector3 points[]={{-1,0,0},{0,-1,0},{0,0,.25},{0,1,0},{1,0,0},{.15,2,-.1},
                            {3,0,0},{4,.2,0},{5,0,0}};
    for(int i=0;i<9;++i)addPoint(t,x,i,points[i]);
    t.lineElementIds=t.modelElementIds={11,21,31};
    t.elementTable=Matrix::Zero(3,10);
    t.elementTable<<0,1,1000,0,2.,3,1,3,5,0,
                    0,1,1200,0,3.,4,2,3,4,6,
                    0,1, 800,0,2.,3,7,8,9,0;
    SlidingCableLaw law(t,nullptr,.15);
    CasadiEquilibriumSystem sys;
    sys.dofNumber=27;sys.constraintNumber=2;sys.unknownNumber=29;
    sys.residualFunction=[](const Vector& v){return Vector::Zero(v.size());};
    sys.jacobianFunction=[](const Vector& v){return Matrix::Zero(v.size(),v.size());};
    sys.sparseJacobianFunction=[](const Vector& v){return SparseMatrix(v.size(),v.size());};
    law.attach(sys,t);
    law.commit(x);
    law.prescribe(21,3,-.08); // slide through both guides of the middle path
    const Matrix K(sys.sparseJacobianFunction(x));
    check(K.rows()==29 && K.cols()==29 && K.rightCols(2).isZero() && K.bottomRows(2).isZero(),
          "sliding tangent leaked into constraint rows");
    check(K.block(0,18,18,9).isZero() && K.block(18,0,9,18).isZero() && K.block(18,18,9,9).norm()>1.,
          "disconnected cable tangent");
    check(K.block(3,15,3,3).norm()>1.,"missing coupling through two sliding guides");
    check((K-sys.jacobianFunction(x)).norm()<1.e-8,"shared guide sparse tangent");
    for(int i=0;i<x.size();++i){
        Vector dx=Vector::Zero(x.size());dx[i]=1.e-6;
        const Vector fd=(sys.residualFunction(x+dx)-sys.residualFunction(x-dx))/(2.*dx[i]);
        check((K.col(i)-fd).norm()<1.e-5*std::max(1.,fd.norm()),"shared guide tangent derivative");
    }
}
void run(double radius,double mu,int N){
    SolverTables t;
    t.nodeTable=Matrix::Zero(N,4);
    Vector x=Vector::Zero(3*N);
    for(int i=0;i<N;++i){
        const int j=i-N/2;
        addPoint(t,x,i,Vector3(j, j>0 ? -.25*j : 0.,0.));
    }
    t.elementTable=Matrix::Zero(1,N+6);t.elementTable(0,1)=1;t.elementTable(0,2)=1000;
    t.elementTable(0,4)=N-1.-.03;t.elementTable(0,5)=N;t.lineElementIds=t.modelElementIds={11};
    for(int i=0;i<N;++i)t.elementTable(0,6+i)=i+1;
    if(radius>0.)t.pulleys.append(QJsonObject{{"elementId",11},{"radius",radius},{"plane","XY"},{"side",1}});
    if (radius>0.) {
        DynamicAnalysisOptions opt;
        opt.analysisType="driven";opt.massModel="lumped";
        opt.timeStep=.0005;opt.totalTime=.01;opt.outputEveryNSteps=4;
        opt.considerCableFriction=true;opt.cableFrictionMu=mu;
        DrivenCableSchedule drive;drive.elementId=11;drive.deltaLength=-.01;drive.duration=opt.totalTime;
        opt.cableDrives.push_back(drive);
        auto dyn=DynamicAnalysisService::analyze(t,x,opt);
        check(dyn.completed && dyn.steps.size()==6,"pulley drive integration");
        const auto& row=dyn.steps.back().frictionContacts;
        check(row.size()==size_t(N-2),"pulley guide count");
        double stock=row.front().leftRestLength;
        for(const auto& guide:row){
            stock+=guide.rightRestLength;
            check(guide.capstanForceResidual<1.e-7,"dynamic capstan");
        }
        check(std::abs(stock-(N-1.-.04))<1.e-10,"dynamic pulley drive stock");
        check(row[N/2-1].dissipatedEnergy>0.,"dynamic pulley work");
    }
    SlidingCableLaw law(t,nullptr,mu);
    CasadiEquilibriumSystem sys;sys.dofNumber=sys.unknownNumber=3*N;
    sys.residualFunction=[](const Vector& x){return Vector::Zero(x.size());};
    sys.jacobianFunction=[](const Vector& x){return Matrix::Zero(x.size(),x.size());};
    sys.sparseJacobianFunction=[](const Vector& x){return SparseMatrix(x.size(),x.size());};
    law.attach(sys,t);
    law.commit(x);
    const double angle0=law.records()[N/2-1].wrapAngle;
    x[3*(N/2)+1]=.08;
    law.prescribe(11,1,-.045);
    const Matrix K=sys.jacobianFunction(x);
    check((K-Matrix(sys.sparseJacobianFunction(x))).norm()<1.e-8,"sparse tangent");
    Matrix fd=K;const double h=1.e-6;
    for(int i=0;i<x.size();++i){
        Vector dx=Vector::Zero(x.size());dx[i]=h;
        fd.col(i)=(sys.residualFunction(x+dx)-sys.residualFunction(x-dx))/(2*h);
    }
    const double error=(K-fd).norm()/std::max(1.,K.norm());
    std::cout<<"N "<<N<<" R "<<radius<<" mu "<<mu<<" tangent "<<error<<std::endl;
    check(error<1.e-5,"consistent tangent");
    check(law.records().front().dissipatedEnergy<1.e-14,"Newton trial changed history");
    law.commit(x);
    const auto& sample=law.records()[N/2-1];
    check(std::abs(angle0-sample.wrapAngle)>.04,"stale wrap angle");
    double L=law.records().front().leftLength,stock=law.records().front().leftRestLength,work=0.;
    for(const auto& g:law.records()){
        L+=g.rightLength;stock+=g.rightRestLength;work+=g.dissipatedEnergy;
        check(g.leftForce>0. && g.rightForce>0. && g.capstanForceResidual<1.e-7,"capstan cone");
    }
    check(std::abs(stock-(N-1.-.075))<1.e-10,"material conservation");
    check(mu==0.?work<1.e-10:work>1.e-6,"dissipation");
    if(radius>0.){
        std::array<double,3>A{-1.,0.,0.},C{0.,.08,0.},B{1.,-.25,0.};
        double taut=pulleyCableLength(A,C,B,radius);
        if(N==5)taut+=1.+std::hypot(1.,.25);
        check(std::abs(taut-L)<1.e-9,"pulley route");
    }
    const double before=sample.slip;
    law.prescribe(11,1,0.);
    law.commit(x);
    check(law.records()[N/2-1].slip>before,"slip reversal");
    law.prescribe(11,N-1,1.);
    law.commit(x);
    for(const auto& g:law.records())check(g.leftForce==0. && g.rightForce==0.,"slack cable compression");
}
}
int main(int argc,char**argv){
    QCoreApplication app(argc,argv);
    try {
        sharedGuide();
        run(0.,0.,3);run(0.,.15,3);run(.08,.15,3);run(.08,.15,5);
        std::cout<<"sliding cable checks passed\n";
        return 0;
    }catch(const std::exception& e){std::cerr<<e.what()<<std::endl;return 1;}
}
