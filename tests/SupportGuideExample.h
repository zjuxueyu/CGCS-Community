#pragma once

#include "analysis/AnalysisTaskTypes.h"
#include <stdexcept>

// Generic two-body support-drive fixture. No CAD file or specialised solver.
inline gt::analysis::AnalysisTask makeGuideTask(gt::model::GuiModel& model,int count) {
    using P=QVector3D;
    using A=QJsonArray;
    using O=QJsonObject;
    model.clear();
    const auto solid=[&](QString name,std::vector<P> vertices) {
        std::vector<gt::model::Subnode> sites;
        for(const auto& point:vertices) {
            gt::model::Subnode node;
            node.active=true;
            node.localCoord=point;
            node.preciseLocalCoord={point.x(),point.y(),point.z()};
            node.name="P"+QString::number(sites.size()+1);
            sites.push_back(node);
        }
        int id=model.addMeshSolidNode(name,"Solid body",{vertices[0],vertices[1],vertices[2],vertices[3]},
                    {{0,1,2},{0,2,3},{0,3,1},{1,3,2}},sites,1.);
        if(id<=0) throw std::runtime_error("mesh body");
        return id;
    };
    const P c(0,.125f,-.07f);
    const auto a=solid("Guide",{{0,.03f,0},{0,0,-.135f},{0,0,.135f},{.015f,.03f,0}});
    std::vector<P> pins={c,c+P(0,0,.02f),c+P(.012f,0,0),c+P(0,.014f,0)};
    for(int sign:{-1,1}) for(int side:{-1,1}) pins.push_back(c+P(side*.0175f,-.045f,.07f*sign));
    const auto b=solid("Carriage",pins);
    model.addSupportConstraint("Base",1,{true,true,true},{},{true,true,true});
    const int drive=model.addSupportConstraint("Z",5,{true,false,true},{},{true,true,true});
    const auto cable=model.addElement("A-C-B",{2,5,3},1,"Cable",6900.,.35);
    auto task=gt::analysis::makeDrivenSimulationTask(1,"Z support");
    auto& o=task.drivenOptions;
    o.driverMode="support";
    o.returnToStart=true;o.stepCount=count;
    o.solverAlgorithm="damped_newton";o.autoResidualTolerance=false;
    o.residualTolerance=1.e-5;o.stepTolerance=1.e-12;o.maxIterations=80;
    o.drivenSupportRanges.push_back({drive,gt::math::Vector3(0,0,.14),1,count});
    A pairs;
    for(int i=0;i<4;++i) {
        const auto& p=pins.at(4+i);
        const A width{p.x()-.004,p.x()+.004};
        O master{{"kind","extrusion"},{"plane","ZY"},{"range",width},{"side",1},
                 {"points",A{A{-.16,.0735},A{0,.0735},A{.16,.0735}}}};
        O slave{{"kind","cylinder"},{"range",width},{"center",A{p.x(),p.y(),p.z()}},
                {"axis",A{1.,0.,0.}},{"radius",.0065}};
        pairs.append(O{{"masterBody",a},{"slaveBody",b},{"stiffness",1.e7},{"mu",.018},
                       {"surfacePair",O{{"master",master},{"slave",slave}}}});
    }
    o.contactOptions={{"surfaceContacts",pairs},
        {"pulleys",A{O{{"plane","ZY"},{"elementId",cable},{"radius",.012},{"side",1}}}}};
    return task;
}
