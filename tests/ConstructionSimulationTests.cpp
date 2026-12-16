#include "construction/ConstructionSimulationService.h"
#include "construction/ConstructionSimulationStorage.h"
#include "construction/ConstructionStageLoads.h"
#include "io/ProjectFileService.h"

#include <QCoreApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::construction;
using gt::math::Vector3;
using gt::model::GuiModel;
using gt::io::ProjectFileService;
int checks = 0;

void check(bool ok, const char* message) {
    ++checks;
    std::cerr << (ok ? "OK " : "FAIL ") << message << std::endl;
    if (!ok) throw std::runtime_error(message);
}

bool near(double a, double b, double tolerance = 1.0e-5) {
    return std::abs(a - b) <= tolerance * std::max({1.0, std::abs(a), std::abs(b)});
}

QJsonObject stage(const char* name, int substeps = 1) {
    return {{"id", name}, {"name", name}, {"substeps", substeps},
        {"activation", QJsonArray{}}, {"lineChanges", QJsonArray{}}, {"supportChanges", QJsonArray{}}};
}

QJsonObject settings(const QJsonArray& stages) {
    return {{"name", "Construction regression"}, {"initialInactive", QJsonArray{}},
        {"considerSelfWeight", false}, {"stages", stages},
        {"solver", QJsonObject{{"maxIterations", 1000}, {"autoResidualTolerance", false}, {"residualTolerance", 1.0e-8}}}};
}

QJsonObject lengthStage(const char* name, int element, const char* mode, double value, int substeps = 1) {
    auto s = stage(name, substeps);
    s.insert("lineChanges", QJsonArray{QJsonObject{{"elementId", element}, {"mode", mode}, {"value", value}}});
    return s;
}

QJsonObject activationStage(const char* name, int element, bool active, const char* installation = "preserve") {
    auto s = stage(name);
    s.insert("activation", QJsonArray{QJsonObject{{"key", QStringLiteral("element:%1").arg(element)},
        {"active", active}, {"installation", installation}}});
    return s;
}

struct Rod {
    GuiModel model;
    int a = 0, b = 0, element = 0, supportA = 0, supportB = 0;
    Rod() {
        const int na = model.addSingleNodePrecise("A", Vector3(0, 0, 0));
        const int nb = model.addSingleNodePrecise("B", Vector3(1, 0, 0));
        a = model.findGeneralizedNode(na)->subnodes.front().id;
        b = model.findGeneralizedNode(nb)->subnodes.front().id;
        element = model.addElement("Rod", a, b, 1, "strut", 1000.0, 1.0);
        supportA = model.addSupportConstraint("A fixed", a, {true, true, true}, QVector3D(0, 0, 0));
        supportB = model.addSupportConstraint("B fixed", b, {true, true, true}, QVector3D(1, 0, 0));
    }
};

double force(const ConstructionFrame& frame, int element) {
    const auto& ids = frame.result.tables.modelElementIds;
    const auto it = std::find(ids.begin(), ids.end(), element);
    if (it == ids.end()) throw std::runtime_error("Expected result element absent");
    return frame.result.elementForces.at(static_cast<std::size_t>(it - ids.begin()));
}

void requireSuccess(const ConstructionRunResult& run, const char* name) {
    if (!run.success) std::cerr << run.message.toUtf8().constData() << std::endl;
    check(run.success && !run.cancelled, name);
}

QJsonObject loadState(const QJsonArray& groups = {}, const QJsonArray& custom = {}, bool selfWeight = false) {
    return {{"groupFactors", groups}, {"customLoads", custom}, {"considerSelfWeight", selfWeight}};
}

QJsonObject loadStage(const char* name, const QJsonObject& loads, int substeps = 1) {
    auto value = stage(name, substeps);
    value.insert("loads", loads);
    return value;
}

double supportMultiplier(const ConstructionFrame& frame, int subnode = 0, int axis = 2) {
    double total = 0;
    const auto& tables = frame.result.tables;
    for (int row = 0; row < tables.constraintTable.rows(); ++row) {
        if (!near(tables.constraintTable(row, 1), 1) || !near(tables.constraintTable(row, 3), axis + 1)) continue;
        const int solverId = static_cast<int>(std::llround(tables.constraintTable(row, 2)));
        if (subnode > 0 && tables.solverNodeToSubnodeId.at(static_cast<std::size_t>(solverId - 1)) != subnode) continue;
        total += frame.result.solution(frame.result.dofNumber + row);
    }
    return total;
}

double groupFactor(const QJsonObject& state, int group) {
    for (const auto& value : state.value("groupFactors").toArray())
        if (value.toObject().value("groupId").toInt() == group) return value.toObject().value("factor").toDouble();
    return 0;
}

double customFactor(const QJsonObject& state, const QString& id) {
    for (const auto& value : state.value("customLoads").toArray())
        if (value.toObject().value("id").toString() == id) return value.toObject().value("factor").toDouble(1);
    return 0;
}

double displayedPointForceZ(const GuiModel& model) {
    double total = 0;
    for (const auto& load : model.loads()) {
        const auto* group = model.findLoadGroup(load.groupId);
        if (!group || !group->autoGenerated) total += load.preciseForce.z();
    }
    return total;
}

void automaticRigidPresence() {
    GuiModel model;
    const int body=model.addTriangleNode("Construction rigid",QVector3D(0,0,0),QVector3D(1,0,0),QVector3D(0,1,0),2);
    const auto rigid=*model.findGeneralizedNode(body);
    const int a=rigid.subnodes[0].id,b=rigid.subnodes[1].id,c=rigid.subnodes[2].id;
    const int dOwner=model.addSingleNodePrecise("D",Vector3(0,0,1));
    const int eOwner=model.addSingleNodePrecise("E",Vector3(1,0,1));
    const int d=model.findGeneralizedNode(dOwner)->subnodes.front().id;
    const int e=model.findGeneralizedNode(eOwner)->subnodes.front().id;
    const int supportA=model.addSupportConstraint("Rigid A",a,{true,true,true},QVector3D(0,0,0));
    const int supportB=model.addSupportConstraint("Rigid B",b,{false,true,true},QVector3D(1,0,0));
    const int supportC=model.addSupportConstraint("Rigid C",c,{false,false,true},QVector3D(0,1,0));
    model.addSupportConstraint("D fixed",d,{true,true,true},QVector3D(0,0,1));
    model.addSupportConstraint("E fixed",e,{true,true,true},QVector3D(1,0,1));
    const int first=model.addElement("First connection",a,d,1,"strut",1000,1);
    const int second=model.addElement("Second connection",b,e,1,"strut",1000,1);
    const int group=model.addLoadGroup("Rigid load");
    model.addPointLoad("Rigid point force",a,group,QVector3D(0,0,-5));
    auto lift=stage("Lift rigid",2);
    lift["supportChanges"]=QJsonArray{
        QJsonObject{{"constraintId",supportA},{"dz",.2}},QJsonObject{{"constraintId",supportB},{"dz",.2}},
        QJsonObject{{"constraintId",supportC},{"dz",.2}}};
    auto config=settings({activationStage("First connection",first,true,"stress_free"),
        activationStage("Second connection",second,true),lift,activationStage("Remove first",first,false),
        activationStage("Remove last",second,false),activationStage("Reconnect",first,true,"stress_free")});
    config["initialInactive"]=QJsonArray{QStringLiteral("element:%1").arg(first),QStringLiteral("element:%1").arg(second)};
    config["initialLoads"]=loadState(QJsonArray{QJsonObject{{"groupId",group},{"factor",1}}},{},true);
    const auto original=ProjectFileService::modelObject(model);
    const auto run=ConstructionSimulationService::run(model,config);
    requireSuccess(run,"rigid presence follows the currently installed connecting members");
    check(run.frames.size()==8,"rigid activation/removal adds no independent construction steps");
    for(int frame=0;frame<8;++frame) {
        const bool present=frame!=0 && frame!=6;
        const auto& state=run.frames[frame];
        check((state.inputModel->findGeneralizedNode(body)!=nullptr)==present,
              "rigid exists exactly while at least one installed element references it");
        check((state.result.solvedSubnodeCoords.contains(a))==present,
              "absent rigid anchors have no solved coordinates or displacement results");
        check((state.inputModel->findConstraint(supportA)!=nullptr)==present,
              "rigid constraints leave and return with the rigid body");
        check(near(std::abs(supportMultiplier(state)),present?24.62:0),
              "rigid selfweight and point load contribute only while the rigid is present");
        const auto preview=ConstructionSimulationService::preview(state);
        check((preview.findGeneralizedNode(body)!=nullptr)==present,
              "computed geometry does not resurrect an absent rigid body");
    }
    check(run.frames[6].supportTargets.empty(),"absent rigid keeps no transient constraints in the stored frame");
    check(near(run.frames[7].lineRestLengths.at(first),.8) && near(force(run.frames[7],first),0)
          && near(run.frames[7].result.solvedSubnodeCoords.at(a).z(),.2),
          "reconnecting retains the previous rigid pose and stress-free installation geometry");
    ConstructionSimulationState archive,restored; QString error;
    archive.hasBaseline=true; archive.baseline=model; archive.settings=config; archive.result=run;
    check(ConstructionSimulationStorage::decode(ConstructionSimulationStorage::encode(archive),restored,&error),
          "archive accepts changing rigid and constraint membership");
    check(!restored.result.frames[6].inputModel->findGeneralizedNode(body)
          && restored.result.frames.back().inputModel->findGeneralizedNode(body),"saved rigid presence restores per construction frame");
    check(ProjectFileService::modelObject(model)==original,"automatic rigid activation does not change the main model");
}

void rigidBeamAndMembraneConnections() {
    GuiModel model;
    const int body=model.addTriangleNode("Rigid beam membrane",QVector3D(0,0,0),QVector3D(1,0,0),QVector3D(0,1,0),1);
    const auto rigid=*model.findGeneralizedNode(body);
    const int a=rigid.subnodes[0].id,b=rigid.subnodes[1].id,c=rigid.subnodes[2].id;
    const int dOwner=model.addSingleNodePrecise("D",Vector3(0,0,1));
    const int eOwner=model.addSingleNodePrecise("E",Vector3(1,0,1));
    const int d=model.findGeneralizedNode(dOwner)->subnodes.front().id;
    const int e=model.findGeneralizedNode(eOwner)->subnodes.front().id;
    model.addSupportConstraint("A fixed",a,{true,true,true},QVector3D(0,0,0));
    model.addSupportConstraint("B fixed",b,{false,true,true},QVector3D(1,0,0));
    model.addSupportConstraint("C fixed",c,{false,false,true},QVector3D(0,1,0));
    model.addSupportConstraint("D fixed",d,{true,true,true},QVector3D(0,0,1),{true,true,true});
    model.addSupportConstraint("E fixed",e,{true,true,true},QVector3D(1,0,1));
    const int beam=model.addBeamElement("Rigid beam connection",a,d,1000,1,.1,.1,.1,0,.3,true);
    const int membrane=model.addMembraneElement("Rigid membrane connection",{a,d,e},1,1000,0);
    check(beam>0 && membrane>0,"beam and membrane rigid fixtures have valid geometry");
    const QString beamKey=QStringLiteral("beam:%1").arg(beam),membraneKey=QStringLiteral("element:%1").arg(membrane);
    auto activation=[&](const char* name,const QString& key,bool active) {
        auto value=stage(name);
        value["activation"]=QJsonArray{QJsonObject{{"key",key},{"active",active},{"installation","preserve"}}};
        return value;
    };
    auto config=settings({activation("Install beam",beamKey,true),activation("Install membrane",membraneKey,true),
                          activation("Remove beam",beamKey,false),activation("Remove membrane",membraneKey,false)});
    config["initialInactive"]=QJsonArray{beamKey,membraneKey};
    config["initialLoads"]=loadState({}, {},true);
    const auto run=ConstructionSimulationService::run(model,config);
    requireSuccess(run,"beam and membrane installation share automatic rigid activation");
    check(run.frames.size()==5,"beam and membrane operations have one equilibrium per stage");
    for(int frame=0;frame<5;++frame) {
        const bool present=frame>0 && frame<4;
        check((run.frames[frame].inputModel->findGeneralizedNode(body)!=nullptr)==present,
              "either beam or membrane connection keeps the same rigid body present");
        check(near(std::abs(supportMultiplier(run.frames[frame])),present?9.81:0),
              "beam and membrane activation preserve the exact rigid selfweight");
    }
    const auto schematic=ConstructionSimulationService::schematic(model,{beamKey,membraneKey});
    check(schematic.findBeamElement(beam) && schematic.findElement(membrane) && schematic.findGeneralizedNode(body),
          "schematic keeps future beam and membrane geometry for installation selection");
    check(schematic.constraints().size()==2 && schematic.loads().empty(),
          "schematic excludes absent body constraints and weight");
}

void emptyRigidInitialState() {
    GuiModel model;
    auto addBody=[&](const char* name,float x) {
        const int owner=model.addTriangleNode(name,QVector3D(x,0,0),QVector3D(x+1,0,0),QVector3D(x,1,0),1);
        const auto body=*model.findGeneralizedNode(owner);
        model.addSupportConstraint("A fixed",body.subnodes[0].id,{true,true,true},body.subnodes[0].localCoord);
        model.addSupportConstraint("B fixed",body.subnodes[1].id,{false,true,true},body.subnodes[1].localCoord);
        model.addSupportConstraint("C fixed",body.subnodes[2].id,{false,false,true},body.subnodes[2].localCoord);
        return body.subnodes.front().id;
    };
    const int a=addBody("First rigid",0),b=addBody("Second rigid",2);
    const int line=model.addElement("Connecting rod",a,b,1,"strut",1000,2);
    auto config=settings({activationStage("Connect rigids",line,true,"stress_free"),activationStage("Disconnect",line,false)});
    config["initialInactive"]=QJsonArray{QStringLiteral("element:%1").arg(line)};
    config["initialLoads"]=loadState({}, {}, true);
    const auto run=ConstructionSimulationService::run(model,config);
    requireSuccess(run,"all-rigid model supports a completely empty initial construction state");
    check(run.frames.size()==3 && run.frames.front().inputModel->generalizedNodes().empty()
          && run.frames.back().inputModel->generalizedNodes().empty(),"no connected units leaves no rigid bodies in the construction model");
    check(run.frames.front().result.unknownNumber==0 && run.frames.front().residualNorm==0,
          "empty construction frame records zero equilibrium unknowns and residual");
    ConstructionSimulationState saved,restored;QString error;
    saved.hasBaseline=true;saved.baseline=model;saved.settings=config;saved.result=run;
    check(ConstructionSimulationStorage::decode(ConstructionSimulationStorage::encode(saved),restored,&error)
          && restored.result.frames.front().inputModel->generalizedNodes().empty(),"empty construction frames survive project save and reopening");
}

void fixedRodAndStages() {
    Rod rod;
    const auto original = ProjectFileService::modelObject(rod.model);
    auto run = ConstructionSimulationService::run(rod.model, settings({lengthStage("Tension", rod.element, "rest_length", 0.9, 4)}));
    requireSuccess(run, "fixed rod incremental tension converges");
    check(run.frames.size() == 5, "baseline plus N converged substeps are retained");
    check(ProjectFileService::modelObject(rod.model) == original, "simulation leaves caller baseline unchanged");
    for (int step = 1; step <= 4; ++step) {
        const auto& f = run.frames[static_cast<std::size_t>(step)];
        const double rest = 1.0 - 0.1 * step / 4;
        const double expected = 1000.0 * (1.0 - rest) / rest;
        check(near(force(f, rod.element), expected), "rod axial force matches EA*(L-L0)/L0");
        check(near(f.result.solution.tail(f.result.constraintNumber).cwiseAbs().maxCoeff(), expected), "fixed support reaction matches axial force");
        check(near(f.lineRestLengths.at(rod.element), rest), "frame retains its actual construction L0");
        check(near(f.result.solvedSubnodeCoords.at(rod.b).x(), 1.0), "fixed end coordinates remain constrained");
    }
    auto sequence = settings({lengthStage("First", rod.element, "length_delta", -0.05, 2),
        lengthStage("Second", rod.element, "length_delta", -0.05, 2),
        activationStage("Remove", rod.element, false), activationStage("Reinstall", rod.element, true)});
    run = ConstructionSimulationService::run(rod.model, sequence);
    requireSuccess(run, "serial stages with activation and deactivation converge");
    check(near(run.frames[4].lineRestLengths.at(rod.element), 0.9), "second stage inherits prior final L0");
    check(!run.frames[5].inputModel->findElement(rod.element), "deactivated member is absent from that frame topology");
    check(run.frames[6].inputModel->findElement(rod.element) && near(force(run.frames[6], rod.element), 1000.0 / 9.0), "reactivation preserves construction rest length");
    run = ConstructionSimulationService::run(rod.model, settings({lengthStage("Strain", rod.element, "initial_strain", 0.1, 3)}));
    requireSuccess(run, "initial strain tension converges");
    check(near(force(run.frames.back(), rod.element), 100), "initial strain target converts to L/(1+strain)");
    auto coupled = lengthStage("Strain and support movement", rod.element, "initial_strain", 0.1, 4);
    coupled.insert("supportChanges", QJsonArray{QJsonObject{{"constraintId", rod.supportB}, {"dx", 0.1}, {"dy", 0.0}, {"dz", 0.0}}});
    run = ConstructionSimulationService::run(rod.model, settings({coupled}));
    requireSuccess(run, "same-stage strain and support movement converge");
    check(near(run.frames.back().lineRestLengths.at(rod.element), 1.0 / 1.1) && near(force(run.frames.back(), rod.element), 210), "initial strain target freezes stage-start geometry before support movement");
}

void stressFreeAndSupports() {
    Rod rod;
    const int newRod = rod.model.addElement("New installed rod", rod.a, rod.b, 1, "strut", 500.0, 0.5);
    auto s = settings({activationStage("Install", newRod, true, "stress_free")});
    s.insert("initialInactive", QJsonArray{QStringLiteral("element:%1").arg(newRod)});
    const auto installed = ConstructionSimulationService::run(rod.model, s);
    requireSuccess(installed, "new elastic member installs stress free");
    check(near(force(installed.frames.back(), newRod), 0) && near(installed.frames.back().lineRestLengths.at(newRod), 1), "stress-free installation adopts current length with zero force");
    auto move = stage("Move support", 4);
    move.insert("supportChanges", QJsonArray{QJsonObject{{"constraintId", rod.supportB}, {"dx", 0.08}, {"dy", 0.0}, {"dz", 0.0}}});
    auto run = ConstructionSimulationService::run(rod.model, settings({move}));
    requireSuccess(run, "prescribed support movement converges");
    for (int i = 1; i <= 4; ++i) {
        const auto& f = run.frames[static_cast<std::size_t>(i)];
        const auto preview = ConstructionSimulationService::preview(f);
        check(near(f.result.solvedSubnodeCoords.at(rod.b).x(), 1 + 0.08 * i / 4), "support target follows stage substep increment");
        check(near(preview.findConstraint(rod.supportB)->precisePrescribedTranslation.x(), 1 + 0.08 * i / 4), "preview restores actual displaced support target");
        check(near(f.result.solvedSubnodeCoords.at(rod.b).y(), 0) && near(f.result.solvedSubnodeCoords.at(rod.b).z(), 0), "other constrained support axes stay fixed");
    }
    rod.model.updateSupportConstraint(rod.supportB, rod.b, {false, true, true}, Vector3(1, 0, 0), {false, false, false}, Vector3::Zero());
    run = ConstructionSimulationService::run(rod.model, settings({move}));
    check(!run.success && run.frames.size() == 1, "movement of a free support axis is rejected after baseline");
}

void customInstallationLength() {
    Rod rod;
    const int added = rod.model.addElement("Custom installed rod", rod.a, rod.b, 1, "strut", 500, .5);
    const QString addedKey = QStringLiteral("element:%1").arg(added);
    const auto original = ProjectFileService::modelObject(rod.model);
    auto install = [&](double delta) {
        auto result = activationStage("Custom installation", added, true, "custom_length");
        auto acts = result["activation"].toArray(); auto operation = acts[0].toObject();
        operation["installationLengthDelta"] = delta; acts[0] = operation; result["activation"] = acts;
        return result;
    };
    auto configuration = [&](QJsonArray stages) {
        auto result = settings(stages); result["initialInactive"] = QJsonArray{addedKey};
        return result;
    };
    auto move = stage("Move before installation", 2);
    move["supportChanges"] = QJsonArray{QJsonObject{{"constraintId", rod.supportB}, {"dx", .2}, {"dy", 0}, {"dz", 0}}};
    auto config = configuration({move, install(-.12)});
    auto run = ConstructionSimulationService::run(rod.model, config);
    requireSuccess(run, "custom installation uses the preceding solved construction geometry");
    check(run.frames.size()==4 && run.frames.back().substepCount==1
          && near(run.frames.back().lineRestLengths.at(added), 1.08)
          && near(force(run.frames.back(), added), 500.0/9),
          "negative installation delta creates predicted prestress in one installation equilibrium");
    auto zero = ConstructionSimulationService::run(rod.model, configuration({install(0)}));
    requireSuccess(zero, "zero custom installation delta matches stress-free installation");
    check(near(zero.frames.back().lineRestLengths.at(added), 1) && near(force(zero.frames.back(), added), 0),
          "custom installation references actual length instead of the stored half-length");
    auto longer = ConstructionSimulationService::run(rod.model, configuration({install(.1)}));
    requireSuccess(longer, "positive installation delta can lengthen an elastic rod");
    check(near(longer.frames.back().lineRestLengths.at(added), 1.1) && near(force(longer.frames.back(), added), -500.0/11),
          "rod installation delta preserves the existing compression law");
    auto tension = install(-.02);
    tension["substeps"] = 2;
    tension["lineChanges"] = QJsonArray{QJsonObject{{"elementId", added}, {"mode", "length_delta"}, {"value", -.03}}};
    auto coupled = ConstructionSimulationService::run(rod.model, configuration({tension}));
    requireSuccess(coupled, "custom installation and subsequent same-stage tension coexist");
    check(coupled.frames.size()==3 && near(coupled.frames[1].lineRestLengths.at(added), .965)
          && near(coupled.frames[2].lineRestLengths.at(added), .95),
          "tension substeps start from the custom installed length");
    auto reinstalled = ConstructionSimulationService::run(rod.model, configuration({install(-.1),
        activationStage("Remove", added, false), move, install(-.1)}));
    requireSuccess(reinstalled, "reinstallation recomputes actual stage-start installation length");
    check(near(reinstalled.frames.back().lineRestLengths.at(added), 1.1), "custom delta does not accumulate across separate installations");
    for (double invalid : {-1.0, -2.0}) {
        auto failed = ConstructionSimulationService::run(rod.model, configuration({install(invalid)}));
        check(!failed.success && failed.frames.size()==1 && failed.message.contains(QStringLiteral("长度增量")),
              "non-positive custom length is rejected before publishing an installation frame");
    }
    auto bad = install(0); auto badActs=bad["activation"].toArray(); auto badOperation=badActs[0].toObject();
    badOperation["installationLengthDelta"]="invalid"; badActs[0]=badOperation; bad["activation"]=badActs;
    auto failed = ConstructionSimulationService::run(rod.model, configuration({bad}));
    check(!failed.success && failed.frames.size()==1, "non-numeric installation delta is rejected");
    auto repeated=configuration({install(0), install(-.1)});
    failed=ConstructionSimulationService::run(rod.model, repeated);
    check(!failed.success && failed.frames.size()==2 && failed.message.contains(QStringLiteral("已安装")),
          "custom installation cannot reset an already installed member");
    Rod unsupportedRod;
    const int density = unsupportedRod.model.addElement("Force density cable", unsupportedRod.a, unsupportedRod.b, 0, "cable", 100, 1, 1);
    auto unsupported=activationStage("Invalid type", density, true, "custom_length");
    auto unsupportedConfig=settings({unsupported}); unsupportedConfig["initialInactive"]=QJsonArray{QStringLiteral("element:%1").arg(density)};
    failed=ConstructionSimulationService::run(unsupportedRod.model, unsupportedConfig);
    check(!failed.success && failed.frames.size()==1, "force-density members cannot use custom elastic installation length");
    ConstructionSimulationState saved, restored; QString error;
    saved.hasBaseline=true; saved.baseline=rod.model;
    saved.settings=config; saved.result=run;
    check(ConstructionSimulationStorage::decode(ConstructionSimulationStorage::encode(saved),restored,&error)
          && restored.settings==config && near(restored.result.frames.back().lineRestLengths.at(added),1.08),
          "custom installation settings and actual lengths survive saved result archives");
    check(ProjectFileService::modelObject(rod.model)==original,
          "custom installation never changes the source member's original length");
}

void customContinuousCableInstallation() {
    GuiModel model;
    auto node=[&](const char* name,double x) { const int id=model.addSingleNodePrecise(name,Vector3(x,0,0));
        return model.findGeneralizedNode(id)->subnodes.front().id; };
    const int a=node("A",0), m=node("Free internal point",1), b=node("B",2);
    model.addSupportConstraint("A fixed",a,{true,true,true},QVector3D(0,0,0));
    model.addSupportConstraint("B fixed",b,{true,true,true},QVector3D(2,0,0));
    model.addSupportConstraint("Middle fixed",m,{true,true,true},QVector3D(1,0,0));
    const int cable=model.addElement("Continuous cable",std::vector<int>{a,m,b},1,"cable",1000,2);
    auto install=activationStage("Install longer cable",cable,true,"custom_length");
    auto acts=install["activation"].toArray(); auto operation=acts[0].toObject();
    operation["installationLengthDelta"]=.2; acts[0]=operation; install["activation"]=acts;
    auto config=settings({install}); config["initialInactive"]=QJsonArray{QStringLiteral("element:%1").arg(cable)};
    config["initialLoads"]=loadState();
    const auto run=ConstructionSimulationService::run(model,config);
    requireSuccess(run,"custom installation length works with existing polyline elements");
    const auto& frame=run.frames.back();
    check(run.frames.size()==2 && near(frame.lineRestLengths.at(cable),2.2),
          "continuous cable delta applies once to the entire polyline length");
}

void rejectRedundantActivation() {
    Rod rod;
    const QString key=QStringLiteral("element:%1").arg(rod.element);
    auto run=ConstructionSimulationService::run(rod.model, settings({activationStage("Repeat initial install",rod.element,true)}));
    check(!run.success && run.frames.size()==1 && run.message.contains(QStringLiteral("已安装")),
          "initially installed members reject redundant preserve installation");
    run=ConstructionSimulationService::run(rod.model,settings({activationStage("Remove",rod.element,false),activationStage("Remove again",rod.element,false)}));
    check(!run.success && run.frames.size()==2 && run.message.contains(QStringLiteral("重复拆除")),
          "removed members reject removal in later construction stages");
    auto config=settings({activationStage("Install",rod.element,true),activationStage("Install again",rod.element,true)});
    config["initialInactive"]=QJsonArray{key};
    run=ConstructionSimulationService::run(rod.model,config);
    check(!run.success && run.frames.size()==2 && run.message.contains(QStringLiteral("重复安装")),
          "members installed by earlier stages reject subsequent preserve installation");
    config=settings({activationStage("Remove uninstalled",rod.element,false)}); config["initialInactive"]=QJsonArray{key};
    run=ConstructionSimulationService::run(rod.model,config);
    check(!run.success && run.frames.size()==1 && run.message.contains(QStringLiteral("尚未安装")),
          "initially uninstalled members cannot be removed");
    config=settings({activationStage("Install",rod.element,true),activationStage("Remove",rod.element,false),activationStage("Reinstall",rod.element,true)});
    config["initialInactive"]=QJsonArray{key};
    run=ConstructionSimulationService::run(rod.model,config);
    requireSuccess(run,"installation removal and reinstallation remain valid transitions");
    check(run.frames.size()==4,"valid transitions publish one actual equilibrium per installation or removal stage");
}

void failureAndCancellation() {
    Rod rod;
    auto s = settings({lengthStage("First", rod.element, "rest_length", 0.9, 4), stage("Must not run")});
    s.insert("solver", QJsonObject{{"maxIterations", 1}, {"autoResidualTolerance", false}, {"residualTolerance", 1.0e-12}});
    const auto failed = ConstructionSimulationService::run(rod.model, s);
    check(!failed.success && !failed.cancelled && failed.frames.size() == 1 && !failed.message.isEmpty(), "nonconvergence stops at failing step and retains baseline prefix");
    int published = 0;
    s = settings({lengthStage("Cancel", rod.element, "rest_length", 0.9, 8)});
    const auto cancelled = ConstructionSimulationService::run(rod.model, s,
        [&](const ConstructionProgress&) { return published >= 3; },
        [&](const ConstructionFrame&) { ++published; });
    check(!cancelled.success && cancelled.cancelled && cancelled.frames.size() == 3 && published == 3, "cancel preserves exactly published converged prefix");
    ConstructionSimulationState saved;
    saved.hasBaseline = true; saved.baseline = rod.model; saved.baselineName = "Original"; saved.settings = s;
    for (const auto& partial : {failed, cancelled}) {
        saved.result = partial;
        ConstructionSimulationState reopened;
        QString error;
        check(ConstructionSimulationStorage::decode(ConstructionSimulationStorage::encode(saved), reopened, &error), "partial run archive reopens");
        check(reopened.result.frames.size() == partial.frames.size() && reopened.result.cancelled == partial.cancelled && !reopened.result.success, "partial run archive retains status and prefix");
    }
}

void changingRestLengthSelfWeight() {
    Rod rod;
    // addElement normalizes E/A into an explicit material, after which the
    // legacy updateElement(EA, rho/E) arguments intentionally cannot replace it.
    check(rod.model.updateElementMaterial(rod.element, 1000, 1, 1)
        && near(rod.model.findElement(rod.element)->rhoOverE, 0.001), "selfweight fixture explicitly assigns density and section");
    const auto original = ProjectFileService::modelObject(rod.model);
    auto s = settings({lengthStage("Weight with L0", rod.element, "rest_length", 0.9, 2)});
    s.insert("considerSelfWeight", true);
    const auto run = ConstructionSimulationService::run(rod.model, s);
    requireSuccess(run, "selfweight is refreshed while construction L0 changes");
    auto verticalReaction = [](const ConstructionFrame& frame) {
        double total = 0;
        const auto& table = frame.result.tables.constraintTable;
        for (int row = 0; row < table.rows(); ++row)
            if (near(table(row, 1), 1) && near(table(row, 3), 3)) total += frame.result.solution(frame.result.dofNumber + row);
        return std::abs(total);
    };
    check(near(verticalReaction(run.frames.front()), 9.81), "initial selfweight reaction equals rho*A*L0*g");
    check(near(verticalReaction(run.frames.back()), 8.829), "final selfweight reaction uses updated rest length");
    check(ProjectFileService::modelObject(rod.model) == original, "selfweight updates do not mutate original model");
}

void surfaceLoadInstallationOwnership() {
    GuiModel model;
    std::vector<int> ids;
    for (const auto& position : {Vector3(0, 0, 0), Vector3(1, 0, 0), Vector3(1, 1, 0), Vector3(0, 1, 0)}) {
        const int owner = model.addSingleNodePrecise("Skin corner", position);
        const int id = model.findGeneralizedNode(owner)->subnodes.front().id;
        ids.push_back(id);
        model.addSupportConstraint("Fixed skin corner", id, {true, true, true}, QVector3D(static_cast<float>(position.x()), static_cast<float>(position.y()), 0));
    }
    const int first = model.addMembraneElement("Triangle A", {ids[0], ids[1], ids[2]}, 1, 1000, 0, 0.3, {0, 0, 0}, 0, 1000, 1, 0);
    const int second = model.addMembraneElement("Triangle B", {ids[0], ids[2], ids[3]}, 1, 1000, 0, 0.3, {0, 0, 0}, 0, 1000, 1, 0);
    const int group = model.addLoadGroup("Skin load");
    const int load = model.addFittedSurfaceLoad("Whole square pressure", ids, group, QVector3D(0, 0, -10));
    check(first > 0 && second > 0 && load > 0, "surface-load construction fixture created");
    const auto active = ConstructionSimulationService::run(model, settings({}));
    requireSuccess(active, "fully installed skin receives its surface load");
    const auto& f = active.frames.back();
    double reaction = 0;
    for (int row = 0; row < f.result.tables.constraintTable.rows(); ++row)
        if (near(f.result.tables.constraintTable(row, 3), 3)) reaction += f.result.solution(f.result.dofNumber + row);
    check(near(std::abs(reaction), 10), "complete square surface load sums to pressure times area");
    auto inactiveSettings = settings({});
    inactiveSettings.insert("initialInactive", QJsonArray{QStringLiteral("element:%1").arg(first), QStringLiteral("element:%1").arg(second)});
    const auto inactive = ConstructionSimulationService::run(model, inactiveSettings);
    requireSuccess(inactive, "fully uninstalled skin filters attached surface load");
    check(inactive.frames.back().inputModel->surfaceLoads().empty()
        && inactive.frames.back().result.solution.tail(inactive.frames.back().result.constraintNumber).norm() < 1e-7,
        "absent skin carries neither load nor spurious reactions");
    const auto mixed = ConstructionSimulationService::run(model, settings({activationStage("Remove half", second, false)}));
    check(!mixed.success && mixed.frames.size() == 1 && !mixed.message.isEmpty(), "ambiguous partly installed surface load stops before producing an invalid frame");

    auto unselected = settings({});
    unselected.insert("initialLoads", loadState());
    unselected.insert("initialInactive", QJsonArray{QStringLiteral("element:%1").arg(second)});
    const auto noLoad = ConstructionSimulationService::run(model, unselected);
    requireSuccess(noLoad, "unselected surface load does not falsely reject a partly installed region");
    check(near(supportMultiplier(noLoad.frames.back()), 0), "unselected surface load produces no reaction");

    const QJsonObject surface{{"id", "052f4329-683a-451d-b9b8-38587bdfcbe4"}, {"name", "Custom surface traction"},
        {"type", "surface"}, {"factor", 1.0}, {"subnodeIds", QJsonArray{ids[0], ids[1], ids[2], ids[3]}},
        {"value", QJsonArray{0, 0, -20}}};
    auto removeSkin = stage("Remove loaded skin");
    removeSkin.insert("activation", QJsonArray{
        QJsonObject{{"key", QStringLiteral("element:%1").arg(first)}, {"active", false}},
        QJsonObject{{"key", QStringLiteral("element:%1").arg(second)}, {"active", false}}});
    auto customSettings = settings({loadStage("Apply custom surface traction", loadState({}, {surface}), 2), removeSkin});
    customSettings.insert("initialLoads", loadState());
    const auto custom = ConstructionSimulationService::run(model, customSettings);
    requireSuccess(custom, "custom surface traction scales and disappears with its skin");
    check(custom.frames.size() == 3 && near(std::abs(supportMultiplier(custom.frames[1])), 20),
          "standalone custom surface load applies its complete q*area target in one step");
    check(near(supportMultiplier(custom.frames.back()), 0)
          && ConstructionSimulationService::preview(custom.frames.back()).surfaceLoads().empty(), "removed skin carries no custom surface load");

    auto unloadAndRemove = activationStage("Unload and remove half", second, false);
    unloadAndRemove.insert("loads", loadState());
    const auto simultaneous = ConstructionSimulationService::run(model, settings({unloadAndRemove}));
    requireSuccess(simultaneous, "single-step surface-load withdrawal permits simultaneous partial skin removal");
    check(simultaneous.frames.size() == 2 && near(supportMultiplier(simultaneous.frames.back()), 0), "only actual zero-load endpoint is solved after single-step unloading");
    unloadAndRemove.insert("substeps", 4);
    const auto directRemoval = ConstructionSimulationService::run(model, settings({unloadAndRemove}));
    requireSuccess(directRemoval, "legacy substep count cannot turn pure removal and unloading into a load ramp");
    check(directRemoval.frames.size() == 2, "pure removal retains only one stage equilibrium frame");
    unloadAndRemove.insert("supportChanges", QJsonArray{QJsonObject{{"constraintId", model.constraints().front().id},
        {"dx", .01}, {"dy", 0}, {"dz", 0}}});
    const auto unsafeRamp = ConstructionSimulationService::run(model, settings({unloadAndRemove}));
    check(!unsafeRamp.success && unsafeRamp.frames.size() == 1, "partial skin removal rejects a remaining nonzero surface-load ramp");
}

void selectedGroupsAndCustomPointStages() {
    Rod rod;
    const int group = rod.model.addLoadGroup("Selected construction load");
    rod.model.addPointLoad("Existing point force", rod.b, group, QVector3D(0, 0, -10));
    const auto whole = loadState({QJsonObject{{"groupId", group}, {"factor", 1.0}}});
    const auto half = loadState({QJsonObject{{"groupId", group}, {"factor", 0.5}}});
    auto s = settings({loadStage("Add selected group", whole, 4), stage("Inherit selected group", 2),
                      loadStage("Half group", half, 2), loadStage("Withdraw group", loadState(), 2)});
    s.insert("initialLoads", loadState());
    const auto original = ProjectFileService::modelObject(rod.model);
    const auto run = ConstructionSimulationService::run(rod.model, s);
    requireSuccess(run, "selected load conditions add inherit scale and withdraw in single stage equilibria");
    const std::vector<double> factors{0, 1, 1, .5, 0};
    check(run.frames.size() == factors.size(), "standalone load conditions publish one target equilibrium per stage");
    for (std::size_t i = 0; i < factors.size(); ++i) {
        check(near(std::abs(supportMultiplier(run.frames[i])), 10 * factors[i]), "group load factor matches analytic support reaction per substep");
        check(near(groupFactor(run.frames[i].loadState, group), factors[i]), "frame records actual interpolated selected-group factor");
        check(near(displayedPointForceZ(ConstructionSimulationService::preview(run.frames[i])), -10 * factors[i]), "preview reconstructs actual point-force magnitude for this frame");
    }
    check(ProjectFileService::modelObject(rod.model) == original, "stage load scaling leaves original project loads unchanged");
    check(near(groupFactor(ConstructionStageLoads::stateBeforeStage(rod.model, s, 2), group), 1), "load editor inherits previous complete stage state");
    check(near(groupFactor(ConstructionStageLoads::initialState(rod.model, settings({})), group), 1), "legacy settings initially select ordinary groups");

    const QString id = "e503b401-a32a-46e7-af97-8bb4d2678a81";
    const QJsonObject point{{"id", id}, {"name", "Custom point force"}, {"type", "point"}, {"factor", 1.0},
        {"subnodeIds", QJsonArray{rod.b}}, {"value", QJsonArray{0, 0, -12}}};
    s = settings({loadStage("Add custom point", loadState({}, {point}), 4), stage("Inherit custom point"),
                  loadStage("Remove custom point", loadState(), 2)});
    s.insert("initialLoads", loadState());
    const auto custom = ConstructionSimulationService::run(rod.model, s);
    requireSuccess(custom, "custom point force applies inherits and withdraws at stage endpoints");
    const std::vector<double> customFactors{0, 1, 1, 0};
    check(custom.frames.size() == customFactors.size(), "custom point load has expected frame count");
    for (std::size_t i = 0; i < customFactors.size(); ++i) {
        check(near(std::abs(supportMultiplier(custom.frames[i])), 12 * customFactors[i]), "custom point reaction follows each interpolated factor");
        check(near(customFactor(custom.frames[i].loadState, id), customFactors[i]), "custom point frame retains actual factor including withdrawal");
    }
}

void constructionSubstepScope() {
    Rod rod;
    const int installed = rod.model.addElement("Installed rod", rod.a, rod.b, 1, "strut", 500, 1);
    const int group = rod.model.addLoadGroup("Stage conditions");
    rod.model.addPointLoad("Stage force", rod.b, group, QVector3D(0, 0, -10));
    const auto whole = loadState({QJsonObject{{"groupId", group}, {"factor", 1.0}}});
    const auto half = loadState({QJsonObject{{"groupId", group}, {"factor", .5}}});
    auto install = activationStage("Install", installed, true);
    install["substeps"] = 17;
    auto remove = activationStage("Remove", rod.element, false);
    remove["substeps"] = 23;
    auto tension = lengthStage("Tension and reduce load", installed, "rest_length", .9, 4);
    tension["loads"] = half;
    auto lift = stage("Lift and withdraw load", 2);
    lift["supportChanges"] = QJsonArray{QJsonObject{{"constraintId", rod.supportB}, {"dx", 0}, {"dy", 0}, {"dz", .2}}};
    lift["loads"] = loadState();
    auto config = settings({install, remove, loadStage("Load condition", whole, 99), tension, lift});
    config["initialInactive"] = QJsonArray{QStringLiteral("element:%1").arg(installed)};
    config["initialLoads"] = loadState();
    int total = 0;
    bool directProgress = true;
    const auto run = ConstructionSimulationService::run(rod.model, config, [&](const ConstructionProgress& progress) {
        total = progress.totalSteps;
        if (progress.stageIndex >= 0 && progress.stageIndex <= 2)
            directProgress &= !progress.message.contains(QStringLiteral("子步"));
        return false;
    });
    requireSuccess(run, "installation removal loads tension and support lifting coexist with correct step scopes");
    check(run.frames.size() == 10 && total == 10,
          "progress and frames count one install one removal one load step plus four tension and two lifting substeps");
    check(directProgress, "non-motion progress never advertises a construction substep");
    check(run.frames[1].substepCount == 1 && run.frames[2].substepCount == 1 && run.frames[3].substepCount == 1,
          "legacy substep values on non-motion stages never cause duplicate equilibrium solves");
    check(run.frames[1].inputModel->findElement(installed) && !run.frames[2].inputModel->findElement(rod.element),
          "one-step installation and removal keep their intended topology");
    for (int i = 1; i <= 4; ++i) {
        const auto& frame = run.frames[3 + i];
        check(frame.substepCount == 4 && near(frame.lineRestLengths.at(installed), 1 - .1 * i / 4)
              && near(groupFactor(frame.loadState, group), 1 - .5 * i / 4),
              "only tension substeps interpolate both construction length and accompanying load conditions");
    }
    check(run.frames[8].substepCount == 2 && near(run.frames[8].result.solvedSubnodeCoords.at(rod.b).z(), .1)
          && near(run.frames[9].result.solvedSubnodeCoords.at(rod.b).z(), .2)
          && near(groupFactor(run.frames[8].loadState, group), .25) && near(groupFactor(run.frames[9].loadState, group), 0),
          "lifting substeps interpolate prescribed movement and accompanying load withdrawal");
    ConstructionSimulationState saved, restored;
    saved.hasBaseline = true; saved.baseline = rod.model; saved.settings = config; saved.result = run;
    QString error;
    check(ConstructionSimulationStorage::decode(ConstructionSimulationStorage::encode(saved), restored, &error)
          && restored.settings == config && restored.result.frames.size() == 10,
          "legacy configured counts and actual one-step result metadata coexist in saved archives");
}

void customLineTemperatureAndSelfWeightStages() {
    Rod rod;
    const QJsonObject line{{"id", "98957c91-a64f-4cf0-a760-5c2b1ef78837"}, {"name", "Distributed line load"},
        {"type", "line"}, {"factor", 1.0}, {"memberKeys", QJsonArray{QStringLiteral("element:%1").arg(rod.element)}},
        {"value", QJsonArray{0, 0, -12}}};
    auto s = settings({loadStage("Install line load", loadState({}, {line}), 4), activationStage("Remove loaded member", rod.element, false)});
    s.insert("initialLoads", loadState());
    auto run = ConstructionSimulationService::run(rod.model, s);
    requireSuccess(run, "custom distributed load scales and follows installed member");
    check(run.frames.size() == 3 && near(std::abs(supportMultiplier(run.frames[1])), 12),
          "standalone line load reaches q*referenceLength in one equilibrium step");
    check(near(supportMultiplier(run.frames.back()), 0)
          && ConstructionSimulationService::preview(run.frames.back()).lineLoads().empty(), "removed member no longer carries its attached line load");

    const QJsonObject temperature{{"id", "db3dfeb3-fcbe-475a-913e-017e9e067193"}, {"name", "Custom heat"},
        {"type", "temperature"}, {"factor", 1.0}, {"memberKeys", QJsonArray{QStringLiteral("element:%1").arg(rod.element)}},
        {"deltaTemperature", 100.0}, {"thermalExpansionCoefficient", .001}};
    s = settings({loadStage("Heat member", loadState({}, {temperature}), 4), loadStage("Cool member", loadState(), 2)});
    s.insert("initialLoads", loadState());
    run = ConstructionSimulationService::run(rod.model, s);
    requireSuccess(run, "custom temperature applies its target and withdraws in single equilibria");
    const std::vector<double> temperatureFactors{0, 1, 0};
    for (std::size_t i = 0; i < temperatureFactors.size(); ++i) {
        const double strain = .1 * temperatureFactors[i];
        check(near(force(run.frames[i], rod.element), -1000 * strain / (1 + strain)), "thermal axial force matches heated rest-length law");
        const auto preview = ConstructionSimulationService::preview(run.frames[i]);
        double delta = 0;
        for (const auto& t : preview.temperatureLoads()) delta += t.deltaTemperature;
        check(near(delta, 100 * temperatureFactors[i]) && near(preview.findElement(rod.element)->restLength, 1), "preview preserves actual heat and unheated construction rest length");
    }
    ConstructionSimulationState thermalState;
    thermalState.hasBaseline = true; thermalState.baseline = rod.model; thermalState.settings = s; thermalState.result = run;
    ConstructionSimulationState reopenedThermal;
    QString thermalError;
    check(ConstructionSimulationStorage::decode(ConstructionSimulationStorage::encode(thermalState), reopenedThermal, &thermalError), "temperature frame archive reopens with load definitions");
    const auto restoredThermalPreview = ConstructionSimulationService::preview(reopenedThermal.result.frames[1]);
    check(restoredThermalPreview.temperatureLoads().size() == 1
        && near(restoredThermalPreview.temperatureLoads().front().deltaTemperature, 100)
        && near(restoredThermalPreview.findElement(rod.element)->restLength, 1), "temperature archive reconstructs the complete target heat without heating L0 twice");

    const int newRod = rod.model.addElement("Uninstalled heated member", rod.a, rod.b, 1, "strut", 500, .5);
    const int heatGroup = rod.model.addLoadGroup("Unselected heat");
    rod.model.addTemperatureLoad("Original heat", {{gt::model::TemperatureLoadTargetKind::LineElement, newRod}}, heatGroup, 100, .001);
    s = settings({activationStage("Stress-free install without heat", newRod, true, "stress_free")});
    s.insert("initialInactive", QJsonArray{QStringLiteral("element:%1").arg(newRod)});
    s.insert("initialLoads", loadState());
    run = ConstructionSimulationService::run(rod.model, s);
    requireSuccess(run, "unselected baseline temperature does not falsely reject stress-free installation");
    check(near(force(run.frames.back(), newRod), 0), "unselected heat adds no installation stress");
    s.insert("initialLoads", loadState({QJsonObject{{"groupId", heatGroup}, {"factor", 0.0}}}));
    run = ConstructionSimulationService::run(rod.model, s);
    requireSuccess(run, "zero-factor temperature does not falsely reject stress-free installation");
    auto installAndHeat = activationStage("Install then apply heat", newRod, true, "stress_free");
    installAndHeat.insert("substeps", 4);
    installAndHeat.insert("loads", loadState({QJsonObject{{"groupId", heatGroup}, {"factor", 1.0}}}));
    s = settings({installAndHeat});
    s.insert("initialLoads", loadState());
    s.insert("initialInactive", QJsonArray{QStringLiteral("element:%1").arg(newRod)});
    run = ConstructionSimulationService::run(rod.model, s);
    requireSuccess(run, "stress-free installation uses stage-start load state before applying target heat");
    check(run.frames.size() == 2 && near(run.frames[1].lineRestLengths.at(newRod), 1)
          && near(force(run.frames[1], newRod), -500 * .1 / 1.1),
          "one-step installation preserves installed L0 while its complete target heat generates force");

    Rod weighted;
    weighted.model.updateElementMaterial(weighted.element, 1000, 1, 1);
    s = settings({loadStage("Selfweight on", loadState({}, {}, true), 3), stage("Inherit selfweight", 2),
                  loadStage("Selfweight off", loadState(), 2)});
    s.insert("initialLoads", loadState());
    run = ConstructionSimulationService::run(weighted.model, s);
    requireSuccess(run, "selfweight switches at stage starts and is inherited");
    for (std::size_t i = 0; i < run.frames.size(); ++i) {
        const bool active = i >= 1 && i <= 2;
        check(near(std::abs(supportMultiplier(run.frames[i])), active ? 9.81 : 0), "selfweight changes immediately at boundary rather than ramping");
        check(run.frames[i].loadState.value("considerSelfWeight").toBool() == active, "frame records actual selfweight selection");
    }
}

void customConstantPressureStages() {
    GuiModel model;
    std::vector<int> nodes;
    for (const auto& p : {Vector3(0, 0, 0), Vector3(1, 0, 0), Vector3(0, 1, 0), Vector3(0, 0, 1)}) {
        const int owner = model.addSingleNodePrecise("Closed cavity node", p);
        const int id = model.findGeneralizedNode(owner)->subnodes.front().id;
        nodes.push_back(id);
        model.addSupportConstraint("Cavity support", id, {true, true, true}, QVector3D(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())));
    }
    QJsonArray members;
    for (const auto& face : {std::array<int, 3>{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}}) {
        const int id = model.addMembraneElement("Cavity face", {nodes[face[0]], nodes[face[1]], nodes[face[2]]}, 1, 1000, 0, .3, {0, 0, 0}, 0, 1000, 1, 0);
        members.append(QStringLiteral("element:%1").arg(id));
    }
    const QJsonObject pressure{{"id", "3e1854a1-79a4-48d7-9ff6-5c9125e0253f"}, {"name", "Construction cavity pressure"},
        {"type", "pressure"}, {"factor", 1.0}, {"memberKeys", members}, {"pressure", 120.0},
        {"closure", "closed"}, {"reverseDirection", false}};
    auto s = settings({loadStage("Inflate", loadState({}, {pressure}), 4), loadStage("Vent", loadState(), 2)});
    s.insert("initialLoads", loadState());
    const auto run = ConstructionSimulationService::run(model, s);
    requireSuccess(run, "custom constant pressure applies its target and vents in single equilibria");
    const std::vector<double> factors{0, 1, 0};
    check(run.frames.size() == factors.size(), "pressure ramp retains every equilibrium frame");
    for (std::size_t i = 0; i < factors.size(); ++i) {
        check(near(std::abs(supportMultiplier(run.frames[i], nodes[1], 0)), 120 * factors[i] / 6), "tetrahedron pressure reaction equals p*dV/dx");
        const auto preview = ConstructionSimulationService::preview(run.frames[i]);
        double pressureValue = 0;
        for (const auto& load : preview.inflationLoads()) pressureValue += load.initialGaugePressure;
        check(near(pressureValue, 120 * factors[i]), "preview retains actual constant pressure per frame");
    }
    ConstructionSimulationState saved;
    saved.hasBaseline = true; saved.baseline = model; saved.settings = s; saved.result = run;
    ConstructionSimulationState restored;
    QString error;
    const bool ok = ConstructionSimulationStorage::decode(ConstructionSimulationStorage::encode(saved), restored, &error);
    if (!ok) std::cerr << error.toUtf8().constData() << std::endl;
    check(ok, "constant-pressure archive preserves cavity and custom load records");
    const auto restoredPreview = ConstructionSimulationService::preview(restored.result.frames[1]);
    check(restoredPreview.inflationLoads().size() == 1 && near(restoredPreview.inflationLoads().front().initialGaugePressure, 120), "constant-pressure archive restores the complete target pressure");
}

double bodyAngle(const ConstructionFrame& frame, int nodeId, int axis) {
    for (const auto& body : frame.result.tables.bodyRecords)
        if (body.nodeId == nodeId) return frame.result.solution(body.baseIndex + 3 + axis);
    throw std::runtime_error("Missing body record");
}

void beamReferencesAndNodeMapping() {
    GuiModel model;
    const int spare = model.addSingleNodePrecise("Earlier ID", Vector3(2, 0, 0));
    const int root = model.addSingleNodePrecise("Beam root", Vector3(0, 0, 0));
    const int tip = model.addSingleNodePrecise("Beam tip", Vector3(1, 0, 0));
    const int spareSub = model.findGeneralizedNode(spare)->subnodes.front().id;
    const int rootSub = model.findGeneralizedNode(root)->subnodes.front().id;
    const int tipSub = model.findGeneralizedNode(tip)->subnodes.front().id;
    const int beam = model.addBeamElement("Beam", rootSub, tipSub, 1000, 1, 0.1, 0.1, 0.1, 0, 0.3);
    model.addSupportConstraint("Clamp", rootSub, {true, true, true}, QVector3D(0, 0, 0), {true, true, true}, QVector3D(-0.15f, 0, 0));
    const int group = model.addLoadGroup("Transverse load");
    model.addPointLoad("Tip load", tipSub, group, QVector3D(0, -1, 0));
    const int line = model.addElement("New line", spareSub, tipSub, 1, "strut", 20, 1);
    auto s = settings({activationStage("Install line", line, true, "stress_free"), activationStage("Remove line", line, false), stage("Continue", 2)});
    s.insert("initialInactive", QJsonArray{QStringLiteral("element:%1").arg(line)});
    const auto run = ConstructionSimulationService::run(model, s);
    requireSuccess(run, "loaded beam survives member topology changes");
    check(run.frames.front().result.solvedSubnodeCoords.at(tipSub).y() < -1.0e-5, "ordinary load groups participate in construction equilibrium");
    const auto& first = run.frames.front();
    const double initialRx = bodyAngle(first, root, 0);
    check(near(initialRx, -0.15), "negative prescribed beam rotation solved without equivalent pi branch");
    for (const auto& f : run.frames) {
        check(near(bodyAngle(f, root, 0), initialRx), "existing beam rotation stays on its original branch across stages");
        const auto& mapping = f.result.tables.solverNodeToSubnodeId;
        check(f.result.tables.subnodeIdToSolverId.at(rootSub) > 0
              && mapping.at(static_cast<std::size_t>(f.result.tables.subnodeIdToSolverId.at(rootSub) - 1)) == rootSub
              && mapping.at(static_cast<std::size_t>(f.result.tables.subnodeIdToSolverId.at(tipSub) - 1)) == tipSub,
              "solver-node remapping remains keyed to physical subnode IDs");
        const auto* b = f.inputModel->findBeamElement(beam);
        check(b && (b->referenceStart - Vector3(0, 0, 0)).norm() < 1e-12 && (b->referenceEnd - Vector3(1, 0, 0)).norm() < 1e-12,
              "existing beam keeps undeformed reference configuration");
    }
    ConstructionSimulationState state;
    state.hasBaseline = true; state.baseline = model; state.settings = s; state.result = run;
    ConstructionSimulationState restored;
    QString error;
    const bool ok = ConstructionSimulationStorage::decode(ConstructionSimulationStorage::encode(state), restored, &error);
    if (!ok) std::cerr << error.toUtf8().constData() << std::endl;
    check(ok, "beam animation archive reopens");
    check(near(bodyAngle(restored.result.frames.back(), root, 0), initialRx), "beam archive retains generalized rotations");
    check((restored.result.frames.back().result.tables.beamElementRecords.front().referenceStart
        - run.frames.back().result.tables.beamElementRecords.front().referenceStart).norm() < 1e-12, "beam solver reference survives serialization");
}

void archiveRoundTripAndValidation() {
    Rod rod;
    ConstructionSimulationState state;
    state.hasBaseline = true; state.baseline = rod.model; state.baselineName = QStringLiteral("Original independent baseline");
    auto move = stage("Displace", 2);
    move.insert("supportChanges", QJsonArray{QJsonObject{{"constraintId", rod.supportB}, {"dx", 0.02}, {"dy", 0.0}, {"dz", 0.0}}});
    state.settings = settings({lengthStage("Tension", rod.element, "rest_length", 0.9, 4), move});
    state.ui = {{"frameIndex", 4}, {"playbackSpeed", 2.0}, {"visualMode", "force"}};
    state.result = ConstructionSimulationService::run(state.baseline, state.settings);
    requireSuccess(state.result, "archive fixture converges");
    const auto encoded = ConstructionSimulationStorage::encode(state);
    const auto wire = QJsonDocument::fromJson(QJsonDocument(encoded).toJson(QJsonDocument::Compact)).object();
    ConstructionSimulationState decoded;
    QString error;
    const bool ok = ConstructionSimulationStorage::decode(wire, decoded, &error);
    if (!ok) std::cerr << error.toUtf8().constData() << std::endl;
    check(ok, "JSON bytes reopen into complete APP state");
    check(decoded.settings == state.settings && decoded.ui == state.ui && decoded.baselineName == state.baselineName, "settings and playback state round trip");
    check(decoded.result.frames.size() == state.result.frames.size() && decoded.result.success, "successful result and all animation frames round trip");
    check(ProjectFileService::modelObject(decoded.baseline) == ProjectFileService::modelObject(state.baseline), "independent baseline geometry round trips");
    for (std::size_t i = 0; i < state.result.frames.size(); ++i) {
        const auto actual = ConstructionSimulationService::preview(decoded.result.frames[i]);
        const auto expected = ConstructionSimulationService::preview(state.result.frames[i]);
        check((actual.findSubnode(rod.b)->preciseLocalCoord - expected.findSubnode(rod.b)->preciseLocalCoord).norm() < 1e-12
              && near(actual.findElement(rod.element)->restLength, expected.findElement(rod.element)->restLength)
              && near(force(decoded.result.frames[i], rod.element), force(state.result.frames[i], rod.element)), "frame geometry, L0 and internal force reopen without solving");
    }
    check(wire.value("models").toArray().size() < static_cast<int>(state.result.frames.size()), "shared stage input models are not saved per substep");
    const auto frames = wire.value("result").toObject().value("frames").toArray();
    check(frames[1].toObject().value("tableRefs").toObject().value("elementTable")
        == frames[4].toObject().value("tableRefs").toObject().value("elementTable"), "changing L0 does not duplicate topology/material tables");
    check(decoded.result.frames[1].inputModel == decoded.result.frames[4].inputModel, "reopened same-stage frames share immutable input model");
    decoded.baseline.updateSubnode(rod.b, "B edited copy", Vector3(7, 0, 0), true);
    check(near(decoded.result.frames[1].inputModel->findSubnode(rod.b)->preciseLocalCoord.x(), 1), "baseline copy and frame snapshots own independent geometry");

    auto reject = [&](QJsonObject damaged, const char* message) {
        ConstructionSimulationState untouched = state;
        check(!ConstructionSimulationStorage::decode(damaged, untouched, &error) && !error.isEmpty(), message);
        check(untouched.baselineName == state.baselineName && untouched.result.frames.size() == state.result.frames.size(), "invalid archive fails atomically");
    };
    auto damaged = wire; damaged.insert("version", 999); reject(damaged, "unknown archive version rejected");
    damaged = wire; damaged.remove("settings"); reject(damaged, "missing required settings rejected");
    auto damageFrame = [&](const std::function<void(QJsonObject&)>& mutate) {
        auto broken = wire; auto run = broken.value("result").toObject(); auto list = run.value("frames").toArray();
        auto frame = list[1].toObject(); mutate(frame); list[1] = frame; run.insert("frames", list); broken.insert("result", run); return broken;
    };
    reject(damageFrame([](QJsonObject& f) { f.insert("model", 100000); }), "invalid frame model reference rejected");
    reject(damageFrame([](QJsonObject& f) { auto r = f.value("result").toObject(); r.insert("solution", QJsonArray{}); f.insert("result", r); }), "truncated generalized solution rejected");
    reject(damageFrame([](QJsonObject& f) { auto r = f.value("result").toObject(); r.insert("solvedSubnodeCoords", QJsonArray{}); f.insert("result", r); }), "missing solved frame coordinates rejected");
    reject(damageFrame([](QJsonObject& f) { f.insert("elementParameters", QJsonArray{}); }), "truncated construction parameters rejected");

    QTemporaryDir temp;
    gt::io::ProjectWorkspace workspace;
    workspace.modellingModel.addSingleNodePrecise("Unrelated main model", Vector3(99, 2, 3));
    workspace.constructionSimulationState = wire;
    const QString path = temp.filePath("construction.cgcs");
    check(ProjectFileService::saveProjectWorkspace(path, workspace, &error), "CGCS writes complete construction APP state");
    gt::io::ProjectWorkspace reopened;
    check(ProjectFileService::loadProjectWorkspace(path, reopened, &error), "CGCS reopens complete construction APP state");
    check(reopened.constructionSimulationState == wire && reopened.modellingModel.totalSubnodeCount() == 1, "CGCS retains APP state independently of main model");
    check(ConstructionSimulationStorage::decode(reopened.constructionSimulationState, decoded, &error) && decoded.result.frames.size() == state.result.frames.size(), "CGCS animation can be reconstructed after reopening");
    const QJsonObject legacy{{"format", "general-tensegrity-native"}, {"version", 5}, {"modellingModel", ProjectFileService::modelObject(rod.model)}};
    check(ProjectFileService::loadProjectWorkspaceObject(legacy, reopened, &error) && reopened.constructionSimulationState.isEmpty(), "older project without APP key starts with empty construction state");
    check(ConstructionSimulationStorage::decode({}, decoded, &error) && !decoded.hasBaseline && decoded.result.frames.empty(), "empty APP state is accepted without inventing a baseline");
}

void dormantRotationSnapshot() {
    // A removed beam can leave an otherwise unloaded physical node with six
    // retained DOFs. Build that exact saved-frame boundary without a new solve.
    ConstructionSimulationState state;
    state.hasBaseline = true;
    state.baselineName = "Retained rotations after beam removal";
    const int owner = state.baseline.addSingleNodePrecise("Dormant beam node", Vector3::Zero());
    auto* node = state.baseline.findGeneralizedNodeMutable(owner);
    node->rotationalDofsEnabled = true;
    const int subnode = node->subnodes.front().id;
    ConstructionFrame frame;
    frame.stageName = "Saved equilibrium";
    frame.inputModel = std::make_shared<const GuiModel>(state.baseline);
    frame.result.exitFlag = 1;
    frame.result.dofNumber = frame.result.unknownNumber = 6;
    frame.result.solution = gt::math::Vector::Zero(6);
    frame.result.solution(3) = -0.125;
    frame.result.residual = gt::math::Vector::Zero(6);
    frame.result.tables.nodeTable = gt::math::Matrix::Zero(1, 4);
    frame.result.tables.nodeTable(0, 0) = 1;
    frame.result.solvedNodeTable = frame.result.tables.nodeTable;
    frame.result.tables.solverNodeToSubnodeId = {subnode};
    frame.result.tables.subnodeIdToSolverId = {{subnode, 1}};
    frame.result.tables.referencedSubnodeIds = {subnode};
    frame.result.solvedSubnodeCoords = {{subnode, Vector3::Zero()}};
    gt::analysis::BodyRecord body;
    body.nodeId = owner;
    body.kind = node->kind;
    body.solverType = 6;
    body.baseIndex = 0;
    body.ownedSubnodeIds = body.activeSubnodeIds = {subnode};
    body.solverNodeIds = {1};
    body.initialOwnedCoords = body.initialActiveCoords = {Vector3::Zero()};
    frame.result.tables.bodyRecords = {body};
    state.result.success = true;
    state.result.frames = {frame};
    ConstructionSimulationState restored;
    QString error;
    check(ConstructionSimulationStorage::decode(ConstructionSimulationStorage::encode(state), restored, &error), "dormant rotational snapshot archive is readable");
    check(restored.baseline.findGeneralizedNode(owner)->rotationalDofsEnabled
        && restored.result.frames.front().inputModel->findGeneralizedNode(owner)->rotationalDofsEnabled,
        "baseline and frame retain rotation DOFs even when all neighboring beams are absent");
    check(restored.result.frames.front().result.tables.bodyRecords.front().solverType == 6
        && near(restored.result.frames.front().result.solution(3), -0.125), "dormant snapshot preserves solver type and its original generalized angle");
    auto damaged = ConstructionSimulationStorage::encode(state);
    auto models = damaged.value("models").toArray();
    auto model = models[0].toObject();
    auto nodes = model.value("generalizedNodes").toArray();
    auto wrongMode = nodes[0].toObject();
    wrongMode.insert("rotationalDofsEnabled", false);
    nodes[0] = wrongMode; model.insert("generalizedNodes", nodes); models[0] = model; damaged.insert("models", models);
    check(!ConstructionSimulationStorage::decode(damaged, restored, &error) && !error.isEmpty(), "archive rejects snapshot and solver rotational DOF mismatch");
}

void stagedLoadArchiveRoundTrip() {
    Rod rod;
    const int group = rod.model.addLoadGroup("Archived ordinary force");
    rod.model.addPointLoad("Archived baseline force", rod.b, group, QVector3D(0, 0, -8));
    const QJsonObject custom{{"id", "c5d473b2-22d6-4ee6-80b9-823205ad41eb"}, {"name", "Archived custom force"},
        {"type", "point"}, {"factor", .5}, {"subnodeIds", QJsonArray{rod.a}}, {"value", QJsonArray{0, 0, -4}}};
    const auto start = loadState({QJsonObject{{"groupId", group}, {"factor", .25}}});
    const auto target = loadState({QJsonObject{{"groupId", group}, {"factor", .75}}}, {custom});
    ConstructionSimulationState state;
    state.hasBaseline = true; state.baseline = rod.model; state.baselineName = "Load-state baseline";
    state.settings = settings({loadStage("Loads ramp", target, 4), loadStage("Loads removed", loadState(), 2)});
    state.settings.insert("initialLoads", start);
    state.ui = {{"frameIndex", 2}, {"visualMode", 2}, {"playbackSpeed", 1.0}};
    state.result = ConstructionSimulationService::run(state.baseline, state.settings);
    requireSuccess(state.result, "stage-load archive fixture converges");
    const auto archive = ConstructionSimulationStorage::encode(state);
    const auto wire = QJsonDocument::fromJson(QJsonDocument(archive).toJson(QJsonDocument::Compact)).object();
    ConstructionSimulationState restored;
    QString error;
    const bool read = ConstructionSimulationStorage::decode(wire, restored, &error);
    if (!read) std::cerr << error.toUtf8().constData() << std::endl;
    check(read, "staged loads survive JSON-byte serialization");
    check(restored.settings == state.settings && restored.result.frames.size() == state.result.frames.size(), "initial and final stage load selections survive serialization");
    for (std::size_t i = 0; i < state.result.frames.size(); ++i) {
        const auto& expected = state.result.frames[i];
        const auto& actual = restored.result.frames[i];
        check(actual.loadState == expected.loadState && actual.loadReferenceModel,
              "archive preserves exact actual-frame load state and source model");
        check(near(displayedPointForceZ(ConstructionSimulationService::preview(actual)), displayedPointForceZ(ConstructionSimulationService::preview(expected))),
              "reopened frame displays original scaled ordinary and custom loads");
        check(actual.loadReferenceModel == restored.result.frames.front().loadReferenceModel,
              "all reopened frames share one immutable load reference model");
    }
    const auto frames = wire.value("result").toObject().value("frames").toArray();
    check(frames[0].toObject().value("loadReferenceModel").toInt(-1) == wire.value("baselineModel").toInt(-2),
          "load reference reuses matching baseline model pool entry");

    QTemporaryDir temp;
    gt::io::ProjectWorkspace workspace;
    workspace.modellingModel = rod.model;
    workspace.constructionSimulationState = wire;
    const auto path = temp.filePath("stage-loads.cgcs");
    check(ProjectFileService::saveProjectWorkspace(path, workspace, &error), "CGCS saves staged load definitions and actual frames");
    gt::io::ProjectWorkspace reopened;
    check(ProjectFileService::loadProjectWorkspace(path, reopened, &error)
        && ConstructionSimulationStorage::decode(reopened.constructionSimulationState, restored, &error), "CGCS reopens staged load animation");
    check(restored.result.frames[2].loadState == state.result.frames[2].loadState, "CGCS retains intermediate stage load factors");

    auto damaged = wire;
    auto runObject = damaged.value("result").toObject();
    auto badFrames = runObject.value("frames").toArray();
    auto first = badFrames[0].toObject();
    first.remove("loadReferenceModel");
    badFrames[0] = first; runObject.insert("frames", badFrames); damaged.insert("result", runObject);
    check(!ConstructionSimulationStorage::decode(damaged, restored, &error) && !error.isEmpty(), "stage load state without its source model is rejected");
    damaged = wire; runObject = damaged.value("result").toObject(); badFrames = runObject.value("frames").toArray();
    first = badFrames[0].toObject();
    auto badState = first.value("loadState").toObject();
    badState.insert("groupFactors", QJsonArray{QJsonObject{{"groupId", group}, {"factor", "not a number"}}});
    first.insert("loadState", badState); badFrames[0] = first; runObject.insert("frames", badFrames); damaged.insert("result", runObject);
    check(!ConstructionSimulationStorage::decode(damaged, restored, &error), "invalid stored stage factor is rejected");

    ConstructionSimulationState legacy;
    legacy.hasBaseline = true; legacy.baseline = rod.model; legacy.settings = settings({stage("Legacy unchanged loads")});
    legacy.result = ConstructionSimulationService::run(legacy.baseline, legacy.settings);
    requireSuccess(legacy.result, "legacy load semantics remain usable");
    for (auto& frame : legacy.result.frames) { frame.loadState = {}; frame.loadReferenceModel.reset(); }
    const auto oldArchive = ConstructionSimulationStorage::encode(legacy);
    check(!oldArchive.value("result").toObject().value("frames").toArray()[0].toObject().contains("loadState"), "legacy frame encoding omits new optional fields");
    check(ConstructionSimulationStorage::decode(oldArchive, restored, &error), "old archive without per-frame load state remains readable");
    check(restored.result.frames.front().loadState.isEmpty() && !restored.result.frames.front().loadReferenceModel
        && near(displayedPointForceZ(ConstructionSimulationService::preview(restored.result.frames.front())), -8),
        "old frame preview retains its original stored model loads");
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        automaticRigidPresence();
        rigidBeamAndMembraneConnections();
        emptyRigidInitialState();
        fixedRodAndStages();
        stressFreeAndSupports();
        customInstallationLength();
        customContinuousCableInstallation();
        rejectRedundantActivation();
        failureAndCancellation();
        changingRestLengthSelfWeight();
        surfaceLoadInstallationOwnership();
        selectedGroupsAndCustomPointStages();
        constructionSubstepScope();
        customLineTemperatureAndSelfWeightStages();
        customConstantPressureStages();
        beamReferencesAndNodeMapping();
        archiveRoundTripAndValidation();
        dormantRotationSnapshot();
        stagedLoadArchiveRoundTrip();
        std::cerr << "PASS " << checks << " construction checks" << std::endl;
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL after " << checks << " checks: " << e.what() << std::endl;
        return 1;
    }
}
