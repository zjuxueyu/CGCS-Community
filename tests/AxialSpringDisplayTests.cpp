// tests/run_solid_modeling_integration_tests.py --source tests/AxialSpringDisplayTests.cpp
#include "analysis/ForceDisplacement.h"
#include "dialogs/ForceDisplacementDialog.h"
#include "rendering/AxialSpringGeometry.h"
#include "rendering/CompoundMesh.h"
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QPushButton>
#include <QTimer>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <source_location>
#include <stdexcept>

namespace {
using namespace gt;
using namespace gt::analysis;
void check(bool ok,std::source_location location=std::source_location::current()) {
    if(!ok) throw std::runtime_error("Failed check at line "+std::to_string(location.line()));
}

void checkGeometry(model::Element e) {
    const QVector3D start(.04f,.12f,-.07f),axis=QVector3D(1,-2,3).normalized();
    const float length=.041f;
    const auto end=start+axis*length;
    for(int type:{0,1,2}) {
        if(type==1) e.sectionParameters["wireWidth"]=.0042;
        if(type==2) e.sectionParameters["mode"]="damper";
        const auto shape=rendering::springGeometry(e,start,end,true);
        const auto wire=rendering::springGeometry(e,start,end);
        check(!wire.edges.empty() && wire.vertices.empty());
        check(!shape.vertices.empty() && shape.indices.size()%3==0);
        float low=length,high=0,radius=0;
        for(const auto& vertex:shape.vertices) {
            const auto v=vertex.centre+vertex.offset-start;
            const auto z=QVector3D::dotProduct(v,axis);
            low=std::min(low,z);
            high=std::max(high,z);
            radius=std::max(radius,(v-z*axis).length());
            check(std::abs(vertex.normal.length()-1.f)<1.e-5f);
        }
        check(std::abs(low)<1.e-5f && std::abs(high-length)<1.e-5f);
        check(std::abs(radius-.0175f)<1.e-5f);
        for(size_t i=0;i<shape.indices.size();i+=3) {
            auto point=[&](size_t j) {
                const auto& v=shape.vertices.at(shape.indices[i+j]);
                return v.centre+v.offset;
            };
            const auto n=QVector3D::crossProduct(point(1)-point(0),point(2)-point(0));
            check(QVector3D::dotProduct(n,shape.vertices[shape.indices[i]].normal)>0.f);
        }
        check(rendering::springGeometry(e,end,end,true).vertices.empty());
    }
}

void checkPulley() {
    const QVector3D points[]={{-2,-1,0},{-1,0,0},{0,.5f,0},{1,0,0},{2,-1,0}};
    auto locate=[&](int id,QVector3D* p){*p=points[id-1];return true;};
    model::Element e;
    e.role="Cable";
    e.sectionParameters={{"pulleyRadius",.1},{"pulleyPlane","XY"},{"pulleySide",1}};
    e.subnodeIds={2,3,4};
    auto three=rendering::compound::route(e,locate);
    e.subnodeIds={1,2,3,4,5};
    auto five=rendering::compound::route(e,locate);
    check(!three.empty() && five.size()==three.size()+2);
    check(five.front()==points[0] && five.back()==points[4]);
    check(std::equal(three.begin(),three.end(),five.begin()+1));
    double length=0.;
    for(size_t j=1;j<five.size();++j) {
        length+=(five[j]-five[j-1]).length();
        auto segment=rendering::compound::routeSegment(e,j,five.size());
        check(segment==(j==1?0:j+1==five.size()?3:j<=five.size()/2?1:2));
    }
    const auto exact=pulleyCableLength<double>({-1,0,0},{0,.5,0},{1,0,0},.1)+2.*std::sqrt(2.);
    check(std::abs(length-exact)<1.e-5);
}

void checkChannels(AnalysisTask& task,const model::GuiModel& m,int id) {
    const auto catalog=fd::catalog(task,m);
    check(catalog["springs"].toArray().size()==1);
    auto defaults=fd::curve(task,m,{{"springId",id}});
    check(defaults["selection"].toObject()["forceKey"].toString()==QString("element:%1").arg(id));
    check(defaults["selection"].toObject()["springMeasure"]=="extension");
    for(auto item:catalog["forces"].toArray()) check(!item.toObject()["kind"].toString().startsWith("joint"));
    auto read=[&](const QString& channel,const QString& unit,const QString& measure="compression") {
        const auto result=fd::curve(task,m,{{"springId",id},{"springMeasure",measure},
            {"forceKey",channel+":"+QString::number(id)}});
        check(result["yUnit"]==unit);
        const auto rows=result["rows"].toArray();
        check(rows.size()==2);
        check(std::abs(rows[0].toArray()[0].toDouble()-(measure=="length"?.05:measure=="extension"?-.005:.005))<1.e-9);
        check(std::abs(rows[1].toArray()[0].toDouble()-(measure=="length"?.05:measure=="extension"?-.01:.01))<1.e-9);
        return rows[1].toArray()[1].toDouble();
    };
    check(std::abs(read("element","N")+11.)<1.e-9);
    check(std::abs(read("springElastic","N","extension")+10.)<1.e-9);
    check(std::abs(read("springLength","m")-.05)<1.e-9);
    check(std::abs(read("springExtension","m")+.01)<1.e-9);
    check(std::abs(read("springCompression","m")-.01)<1.e-9);
    check(std::abs(read("springEnergy","J","length")-.05)<1.e-9);
    check(read("springViscous","N")==-1.);
    check(read("springSpeed","m/s")==-.1);
    check(read("springDissipation","J")==.3);
    bool passed=false;
    QTimer::singleShot(0,[&] {
        auto* win=qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if(!win) { QApplication::closeAllWindows(); return; }
        auto combo=[&](const char* name){return win->findChild<QComboBox*>(name);};
        auto* spring=combo("fdSpring");
        auto* channel=combo("fdForceKind");
        auto* target=combo("fdDisplacementComponent");
        auto* button=win->findChild<QPushButton*>("fdExport");
        if(spring && channel && target && button) {
            spring->setCurrentIndex(spring->findData(id));
            target->setCurrentIndex(target->findData("compression"));
            channel->setCurrentIndex(channel->findData("springEnergy"));
            passed=target->currentData()=="compression" && !combo("fdNode")->isVisible()
                && combo("fdYUnit")->currentText()=="J" && button->isEnabled();
            spring->setCurrentIndex(0);
            passed=passed && combo("fdNode")->isVisible() && target->findData("z")>=0 && button->isEnabled();
        }
        win->accept();
    });
    ui::showForceDisplacementDialog(nullptr,task,m);
    check(passed);
}
}

int main(int argc,char** argv) {
    QApplication app(argc,argv);
    try {
        model::GuiModel m;
        m.addSingleNode("a",{});
        m.addSingleNode("b",{.05f,0,0});
        const int id=model::setAxialSpring(m,0,"spring",1,2,{{"freeLength",.055},{"mode","compression"},
            {"coilDiameter",.035},{"wireDiameter",.0027},{"stiffness",1000.},{"damping",10.}});
        check(id>0);
        checkGeometry(*m.findElement(id));
        checkPulley();
        AnalysisTask task;
        task.typeKey="dynamic";
        task.hasResult=true;
        task.staticResult.referenceModel=m;
        for(int i=0;i<2;++i) {
            auto& step=task.staticResult.steps.emplace_back();
            step.index=i+1;step.success=true;step.loadFactor=i;
            auto& f=step.formFindingResult;
            f.solvedSubnodeCoords[1]=math::Vector3(0,0,0);
            f.solvedSubnodeCoords[2]=math::Vector3(.03,.04,0);
            f.tables.modelElementIds={id};
            if(i==1) {
                f.tables.lineElementIds={id};
                f.tables.elementTable=math::Matrix::Zero(2,5);
                f.tables.elementTable(1,4)=.06;
            }
            f.elementForces={-6.-5.*i};
            f.frameForces.push_back({FrameForce::Kind::Spring,id,0,-1,math::Vector3(-1.,-.1,.3),f.elementForces[0]});
        }
        checkChannels(task,m,id);
        std::cout<<"Spring display, pulley routing and force-displacement checks passed.\n";
        return 0;
    } catch(const std::exception& ex) {
        std::cerr<<ex.what()<<'\n';
        return 1;
    }
}
