// tests/run_solid_modeling_integration_tests.py --source tests/SurfaceMigrationTests.cpp
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/ModelContactOptions.h"
#include "io/ProjectFileService.h"
#include "model/FaceSelection.h"
#include "model/SurfaceMigration.h"

#include <QCoreApplication>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <iostream>
#include <source_location>
#include <stdexcept>

namespace {
using O=QJsonObject;
using A=QJsonArray;
using Files=gt::io::ProjectFileService;
using Workspace=gt::io::ProjectWorkspace;
using Model=gt::model::GuiModel;

void check(bool ok,const char* what,std::source_location at=std::source_location::current()) {
    if (!ok) throw std::runtime_error("line "+std::to_string(at.line())+": "+what);
}

struct Fixture {
    Model model;
    int base,slider,site;
    explicit Fixture(float offset=0.f) {
        base=model.addCuboidNode("fixed",{0,0,-.015625f},.25,.25,.03125,1.);
        slider=model.addCuboidNode("moving",{offset,0,.03125f},.125,.125,.03125,1.);
        check(base>0 && slider>0,"create two solids");
        site=model.findGeneralizedNode(slider)->subnodes.front().id;
    }
    A siteCenter() const {
        const auto& v=model.findSubnode(site)->preciseLocalCoord;
        return A{v.x(),v.y(),v.z()};
    }
    O section() const {
        return {{"rail",base},{"roller",slider},{"rollerSite",site},{"plane","ZY"},
                {"points",A{A{-.125,0.},A{0.,.015625},A{.125,0.}}},{"side",-1},
                {"radius",.0078125},{"stiffness",2.e5},{"mu",.125},{"dampingRatio",.25}};
    }
    O asLegacy(O row) const {
        row["rail"]=row.take("masterBody");
        row["roller"]=row.take("slaveBody");
        row["rollerSite"]=site;
        return row;
    }
    O encoded(const O& settings) const {
        auto obj=Files::modelObject(model);
        obj["modelContact"]=settings;
        return obj;
    }
};

O oldRows(const A& rows) {return {{"profileContacts",rows}};}
O drive(const O& settings) {
    return {{"id",1},{"typeKey","drivensimulation"},
            {"drivenOptions",O{{"driverMode","support"},{"contactOptions",settings}}}};
}
O dynamicTask(const O& settings) {
    return {{"id",2},{"typeKey","dynamic"},{"dynamicOptions",O{{"robotDynamics",settings}}}};
}
O project(const O& model,const A& tasks) {
    return {{"format","general-tensegrity-native"},{"version",6},{"modellingModel",model},
            {"analysis",O{{"tasks",tasks}}}};
}

Workspace load(const O& root) {
    Workspace ws;
    QString error;
    if (!Files::loadProjectWorkspaceObject(root,ws,&error)) throw std::runtime_error(error.toStdString());
    return ws;
}

Workspace roundTrip(const Workspace& ws) {
    QTemporaryDir temp;
    check(temp.isValid(),"temporary directory");
    const QString path=temp.filePath("migration.cgcs");
    QString error;
    if (!Files::saveProjectWorkspace(path,ws,&error)) throw std::runtime_error(error.toStdString());
    QFile file(path);
    check(file.open(QIODevice::ReadOnly),"open saved archive");
    auto bytes=file.readAll();
    if (bytes.startsWith("CGCSQZ1\n")) bytes=qUncompress(bytes.mid(8));
    check(QJsonDocument::fromJson(bytes).isObject(),"saved project payload");
    check(!bytes.contains("\"profileContacts\"") && !bytes.contains("\"rollerSite\"") &&
          !bytes.contains("\"roller\"") && !bytes.contains("\"rail\""),"obsolete fields saved again");
    file.close();
    Workspace reopened;
    if (!Files::loadProjectWorkspace(path,reopened,&error)) throw std::runtime_error(error.toStdString());
    return reopened;
}

O at(const O& settings,int i=0) {
    check(!settings.contains("profileContacts"),"old key survived conversion");
    const auto rows=settings.value("surfaceContacts").toArray();
    check(i<rows.size(),"missing pair");
    return rows.at(i).toObject();
}

void ordinary() {
    Fixture f;
    auto section=f.section();
    const A center{.0625,.03125,.015625};
    section["center"]=center; // an explicit eccentricity overrides the site
    section.remove("plane");
    section.remove("side");
    const O planar=gt::model::planarFromFaces(f.model,f.base,2,f.slider,0,7.e5,.25);
    const O surface=gt::model::surfaceFromFaces(f.model,f.base,0,f.slider,2,8.e5,.5);
    auto oldPlane=f.asLegacy(planar);
    oldPlane["plane"]="ZY";
    O modelSettings=oldRows(A{section,oldPlane,f.asLegacy(surface),f.section()});
    modelSettings["pulleys"]=A{};
    modelSettings["rigidBodyContact"]=true;
    auto model=f.encoded(modelSettings);
    auto nodes=model["generalizedNodes"].toArray();
    auto body=nodes.first().toObject();
    const O face{{"kind","profile"},{"points",section["points"]}};
    body["meshParts"]=A{O{{"contactFaces",A{face}}}};
    nodes[0]=body;
    model["generalizedNodes"]=nodes;
    auto dyn=oldRows(A{f.section(),section});
    dyn["tensionOnly"]=A{};
    const auto ws=load(project(model,A{drive(oldRows(A{oldPlane})),dynamicTask(dyn)}));
    const auto verify=[&](const Workspace& current) {
        const auto& settings=current.modellingModel.modelContactOptions();
        check(settings["surfaceContacts"].toArray().size()==4,"preserve order and number");
        check(settings["pulleys"].isArray() && settings["rigidBodyContact"].toBool(),"model options");
        const auto& parts=current.modellingModel.findGeneralizedNode(f.base)->meshParts;
        const auto faces=parts.at(0).toObject()["contactFaces"].toArray();
        check(faces.at(0).toObject()["kind"]=="extrusion" &&
              faces.at(0).toObject()["points"]==section["points"],"named working face");
        const auto row=at(settings);
        const auto pair=row["surfacePair"].toObject();
        const auto a=pair["master"].toObject(),b=pair["slave"].toObject();
        check(row["masterBody"]==f.base && row["slaveBody"]==f.slider,"body identities");
        check(a["kind"]=="extrusion" && a["plane"]=="XY" && a["side"]==1 &&
              a["points"]==section["points"],"default plane and orientation");
        check(b["kind"]=="cylinder" && b["center"].toArray()==center &&
              b["axis"].toArray()==A{0.,0.,1.} && b["radius"]==section["radius"],"eccentric cylinder");
        check(a["range"].toArray()==A{.0078125,.0234375} && a["range"]==b["range"],"finite width");
        for (const auto key:{"mu","stiffness","dampingRatio"}) check(row[key]==section[key],"contact law");
        check(at(settings,1)==planar && at(settings,2)==surface,"picked finite plane and 3D geometry");
        check(gt::model::checkFaceReferences(current.modellingModel,settings).isEmpty(),"valid picked faces");
        const auto bySite=at(settings,3)["surfacePair"].toObject();
        check(bySite["slave"].toObject()["center"].toArray()==f.siteCenter(),"site coordinates");
        check(bySite["slave"].toObject()["axis"].toArray()==A{1.,0.,0.} &&
              bySite["master"].toObject()["side"]==-1,"ordered ZY plane");
        const auto& tasks=current.analysisTaskState.tasks;
        check(tasks.size()==2 && at(tasks.at(0).drivenOptions.contactOptions)==planar,"drive task settings");
        const auto& robot=tasks.at(1).dynamicOptions.robotDynamics;
        check(robot["tensionOnly"].isArray() && at(robot)==at(settings,3) &&
              at(robot,1)==row,"dynamic task settings");
    };
    verify(ws);
    verify(roundTrip(ws));
}

void emptyAndStale() {
    Fixture f;
    const auto marker=oldRows(A{});
    const auto ws=roundTrip(load(project(f.encoded(marker),A{drive(marker),dynamicTask(marker)})));
    const auto& model=ws.modellingModel.modelContactOptions();
    const O empty{{"surfaceContacts",A{}}};
    const auto& tasks=ws.analysisTaskState.tasks;
    check(model==empty && tasks.size()==2 && tasks.at(0).drivenOptions.contactOptions==empty &&
          tasks.at(1).dynamicOptions.robotDynamics==empty,"explicit empty arrays lost");
    auto inherited=empty;
    inherited["surfaceContacts"]=A{O{{"masterBody",1},{"slaveBody",2}}};
    check(gt::analysis::mergeModelContactOptions(model,inherited)==empty,"empty override ignored");
    auto stale=f.section();
    auto pick=gt::model::planarFromFaces(f.model,f.base,2,f.slider,0,2.e5,.1)["pick"].toObject();
    pick["masterMesh"]="outdated";
    pick["planar"]=false;
    stale["pick"]=pick;
    const auto archived=roundTrip(load(project(f.encoded(oldRows(A{stale})),A{})));
    const auto& m=archived.modellingModel;
    check(!gt::model::checkFaceReferences(m,m.modelContactOptions()).isEmpty(),"stale signature discarded");
    bool refused=false;
    try { (void)gt::analysis::FormFindingModelBuilder::build(m); }
    catch (const std::invalid_argument&) {refused=true;}
    check(refused,"stale pick reached the solver");
}

void solvedFaceReferences() {
    Fixture f;
    const auto picked=[&](const Model& model) {
        auto plane=gt::model::planarFromFaces(model,f.base,2,f.slider,0,7.e5,.25,true);
        auto surface=gt::model::surfaceFromFaces(model,f.slider,2,f.base,0,8.e5,.5,true);
        surface["dampingRatio"]=.125;
        return O{{"surfaceContacts",A{plane,surface}},{"unifiedContact",true}};
    };
    const auto original=picked(f.model);
    check(gt::model::setModelContactOptions(f.model,original),"install selected contacts");
    std::unordered_map<int,gt::math::Vector3> solved;
    for (const auto& s:f.model.findGeneralizedNode(f.slider)->subnodes) {
        // Rotate 90 degrees about Y and translate. The slider occurs on both sides.
        const auto& p=s.preciseLocalCoord;
        solved.emplace(s.id,gt::math::Vector3(.125+p.z(),p.y(),.25-p.x()));
    }
    const auto verify=[&](const Model& model) {
        const auto expected=picked(model);
        check(expected!=original,"slider pose did not change");
        check(gt::model::checkFaceReferences(model,model.modelContactOptions()).isEmpty(),
              "rigid motion invalidated picked faces");
        check(model.modelContactOptions()==expected,"working faces or contact law differ from fresh picks");
        const auto tables=gt::analysis::FormFindingModelBuilder::build(model);
        check(tables.surfaceContacts==expected["surfaceContacts"].toArray(),"stale faces in next analysis");
    };
    for (bool sync:{false,true}) {
        auto moved=f.model;
        check(moved.applySolvedSubnodeCoords(solved,sync),"apply solved pose");
        verify(moved);
        check(moved.applySolvedSubnodeCoords(solved,sync),"reapply same solved pose");
        verify(moved);
        if (sync) {
            Workspace ws;
            ws.modellingModel=moved;
            verify(roundTrip(ws).modellingModel);

            // A pre-fix file stores the equilibrium pose but has the source picks.
            ws.modellingModel=f.model;
            ws.designedModel=moved;
            ws.hasDesignedModel=true;
            ws.designedModelStageKey="equilibrium";
            ws.designedModelWorkflowKey="parameter";
            check(gt::model::setModelContactOptions(ws.designedModel,original),"seed old equilibrium");
            auto restored=roundTrip(ws);
            verify(restored.designedModel);
            verify(roundTrip(restored).designedModel);
            check(restored.modellingModel.modelContactOptions()==original,"repair changed design input");

            // An edited equilibrium cannot be reproduced by moving the source mesh.
            ws.designedModel.findGeneralizedNodeMutable(f.slider)->meshFaces.front()[0]=4;
            const auto edited=roundTrip(ws);
            check(!gt::model::checkFaceReferences(edited.designedModel,
                    edited.designedModel.modelContactOptions()).isEmpty(),"accepted edited topology");
        }
    }
    check(f.model.modelContactOptions()==original,"preview modified original contact definitions");

    // A pre-existing edit must not be silently accepted when applying results.
    f.model.findGeneralizedNodeMutable(f.slider)->meshVertices.front().setX(-.2f);
    check(!gt::model::checkFaceReferences(f.model,original).isEmpty(),"undetected mesh edit");
    check(f.model.applySolvedSubnodeCoords(solved,true),"apply pose to edited model");
    check(!gt::model::checkFaceReferences(f.model,f.model.modelContactOptions()).isEmpty(),
          "solved pose silently accepted stale face references");
}

void solvedAnalyticSurfaces() {
    Fixture f;
    auto settings=oldRows(A{f.section()});
    check(gt::model::upgradeSurfaceContacts(f.model,settings,nullptr),"create analytic working faces");
    check(gt::model::setModelContactOptions(f.model,settings),"install analytic contacts");
    const auto before=at(settings)["surfacePair"].toObject();
    const gt::math::Vector3 shift(.125,.25,.5);
    std::unordered_map<int,gt::math::Vector3> coords;
    for (const auto& body:f.model.generalizedNodes())
        for (const auto& s:body.subnodes) coords.emplace(s.id,s.preciseLocalCoord+shift);
    check(f.model.applySolvedSubnodeCoords(coords),"translate analytic contacts");
    const auto after=at(f.model.modelContactOptions())["surfacePair"].toObject();
    for (auto key:{"master","slave"}) {
        const auto original=before[key].toObject(),moved=after[key].toObject();
        check(original["kind"]==moved["kind"],"analytic working face lost");
        for (int i:{0,1})
            check(moved["range"].toArray().at(i).toDouble()==original["range"].toArray().at(i).toDouble()+shift.x(),
                  "wrong world range");
    }
    const auto path=after["master"].toObject()["points"].toArray();
    check(path.first().toArray()==A{.375,.25},"extrusion path did not follow body in ZY");
    const auto center=after["slave"].toObject()["center"].toArray();
    for (int i:{0,1,2})
        check(center.at(i).toDouble()==before["slave"].toObject()["center"].toArray().at(i).toDouble()+shift[i],
              "cylinder center did not follow body");
    check(gt::analysis::FormFindingModelBuilder::build(f.model).surfaceContacts.size()==1,
          "analytic contact dropped after motion");
}

void resultSnapshots() {
    const Fixture current,previous(.125f);
    const auto model=Files::modelObject(current.model);
    const auto history=previous.encoded(oldRows(A{previous.section()}));
    const O contacts=oldRows(A{previous.section(),previous.section()});
    auto driven=drive(contacts),dyn=dynamicTask(contacts);
    driven["hasResult"]=true;
    dyn["hasResult"]=true;
    const A force{1,previous.slider,previous.base,1,0.,25.,0.,25.};
    A frameForces;
    frameForces.append(force);
    const O frame{{"format","compact-result-frame-v1"},{"frameForces",frameForces}};
    const O step{{"index",1},{"success",true},{"exitFlag",1},{"compactFrame",frame}};
    driven["drivenResult"]=O{{"baseModel",history},{"steps",A{step}}};
    dyn["staticResult"]=O{{"referenceModel",history}};
    const auto ws=load(project(model,A{driven,dyn}));
    const auto& tasks=ws.analysisTaskState.tasks;
    check(tasks.size()==2 && current.siteCenter()!=previous.siteCenter(),"distinct saved baselines");
    for (const auto& settings:{tasks.at(0).drivenOptions.contactOptions,tasks.at(1).dynamicOptions.robotDynamics,
                               tasks.at(0).drivenResult.baseModel.modelContactOptions(),
                               tasks.at(1).staticResult.referenceModel.modelContactOptions()}) {
        const auto pair=at(settings)["surfacePair"].toObject();
        check(pair["slave"].toObject()["center"].toArray()==previous.siteCenter(),"wrong task baseline");
    }
    check(tasks.at(0).drivenResult.options.contactOptions==tasks.at(0).drivenOptions.contactOptions,
          "unmigrated contact copy in drive result");
    const auto checkFrame=[](const Workspace& archive,const char* stage) {
        const auto& steps=archive.analysisTaskState.tasks.at(0).drivenResult.steps;
        check(steps.size()==1,"missing stored drive step");
        const auto& rows=steps.front().formFindingResult.frameForces;
        check(rows.size()==1,stage);
        check(rows.front().pairIndex==1,"saved reaction pair index");
        check(rows.front().normal==25. && rows.front().value.y()==25.,"saved reaction force");
    };
    checkFrame(ws,"reading the old frame lost the reaction");
    checkFrame(roundTrip(ws),"reopening the converted frame lost the reaction");
}

void malformed() {
    Fixture f;
    const auto bad=[](const O& root) {
        Workspace ws;
        QString error;
        check(!Files::loadProjectWorkspaceObject(root,ws,&error) && !error.isEmpty(),"invalid project accepted");
    };
    const auto model=Files::modelObject(f.model);
    const O mixed{{"profileContacts",A{}},{"surfaceContacts",A{}}};
    bad(project(f.encoded(mixed),A{}));
    bad(project(model,A{drive(mixed)}));
    bad(project(model,A{dynamicTask(mixed)}));
    for (const auto& invalid:A{O{{"radius",0.}},O{{"center",A{0.,1.}}},O{{"plane","XX"}},
                               O{{"rollerSite",f.model.findGeneralizedNode(f.base)->subnodes.front().id}},
                               O{{"points",A{A{0.,0.}}}},O{{"facePair",O{}}}}) {
        auto row=f.section();
        const auto fields=invalid.toObject();
        for (auto it=fields.begin();it!=fields.end();++it) row[it.key()]=it.value();
        auto settings=oldRows(A{f.section(),row});
        const auto before=settings;
        QString error;
        check(!gt::model::upgradeSurfaceContacts(f.model,settings,&error) && !error.isEmpty() &&
              settings==before,"failed conversion was not atomic");
        bad(project(f.encoded(before),A{}));
        bad(project(model,A{dynamicTask(before)}));
    }
    auto archived=drive(O{});
    archived["hasResult"]=true;
    archived["drivenResult"]=O{{"baseModel",f.encoded(mixed)}};
    bad(project(model,A{archived}));
}
} // namespace

int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        ordinary();
        emptyAndStale();
        solvedFaceReferences();
        solvedAnalyticSurfaces();
        resultSnapshots();
        malformed();
        std::cout<<"Surface migration regressions passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr<<e.what()<<'\n';
        return 1;
    }
}
