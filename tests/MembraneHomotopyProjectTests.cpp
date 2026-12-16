#include "analysis/FormFindingService.h"
#include "io/ProjectFileService.h"
#include "model/DesignBaselineService.h"
#include "model/FormFindingResultApplier.h"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonArray>
#include <QTemporaryDir>
#include <QTextStream>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>

namespace {
using gt::model::GuiModel;
void require(bool value, const QString& message) {
    if (!value) throw std::runtime_error(message.toUtf8().constData());
}
void geometry(QTextStream& out, const char* phase, const GuiModel& model) {
    int membraneCount=0, degenerate=0, invalidMetric=0;
    double minArea=std::numeric_limits<double>::infinity();
    double minQuality=std::numeric_limits<double>::infinity();
    for(const auto& e:model.elements()) if(gt::model::isMembraneElement(e)) {
        ++membraneCount;
        if(e.subnodeIds.size()!=3) { ++degenerate; continue; }
        const auto* a=model.findSubnode(e.subnodeIds[0]);
        const auto* b=model.findSubnode(e.subnodeIds[1]);
        const auto* c=model.findSubnode(e.subnodeIds[2]);
        if(!a || !b || !c) { ++degenerate; continue; }
        const auto ab=b->preciseLocalCoord-a->preciseLocalCoord;
        const auto ac=c->preciseLocalCoord-a->preciseLocalCoord;
        const double area=0.5*ab.cross(ac).norm();
        const double edgeSquared=ab.squaredNorm()+ac.squaredNorm()+(ac-ab).squaredNorm();
        const double quality=edgeSquared>0 ? 4*std::sqrt(3.0)*area/edgeSquared : 0;
        std::array<double,3> metric;
        if(!model.membraneReferenceMetricPrecise(e.subnodeIds,&metric)) ++invalidMetric;
        minArea=std::min(minArea,area); minQuality=std::min(minQuality,quality);
        if(!std::isfinite(area) || area<=1e-12 || quality<=1e-12) ++degenerate;
    }
    out << "GEOMETRY " << phase << " nodes=" << model.generalizedNodes().size()
        << " elements=" << model.elements().size() << " membranes=" << membraneCount
        << " beams=" << model.beamElements().size() << " constraints=" << model.constraints().size()
        << " minArea=" << minArea << " minQuality=" << minQuality << " degenerate=" << degenerate
        << " invalidBaselineMetric=" << invalidMetric << Qt::endl;
    if(QString::fromLatin1(phase)=="final") {
        require(degenerate==0,"Final membrane mesh has degenerate triangles");
        require(invalidMetric==0,"Final mesh fails GuiModel baseline metric threshold");
    }
}

using Edge=std::pair<int,int>;
std::set<Edge> boundary(const GuiModel& model) {
    std::map<Edge,int> counts;
    for(const auto& e:model.elements()) if(gt::model::isMembraneElement(e))
        for(std::size_t i=0;i<e.subnodeIds.size();++i) {
            const int a=e.subnodeIds[i], b=e.subnodeIds[(i+1)%e.subnodeIds.size()];
            ++counts[std::minmax(a,b)];
        }
    std::set<Edge> result;
    for(const auto& [edge,count]:counts) if(count==1) result.insert(edge);
    return result;
}
std::set<QByteArray> membraneMaterials(const GuiModel& model) {
    std::set<QByteArray> result;
    const QStringList fields={"analysisType","forceValue","stiffness","rhoOverE","elasticModulus","density",
        "poissonRatio","thickness","membraneMaterialModel","membraneE1","membraneE2","membraneG12",
        "membraneNu12","membraneMaterialAngle","sectionLibraryKind","sectionName","sectionParameters"};
    for(const auto& value:gt::io::ProjectFileService::modelObject(model)["elements"].toArray()) {
        const auto e=value.toObject();
        if(e["family"].toString()!="membrane") continue;
        QJsonObject material;
        for(const auto& field:fields) material[field]=e[field];
        result.insert(QJsonDocument(material).toJson(QJsonDocument::Compact));
    }
    return result;
}
void preserveStructure(const GuiModel& before,const GuiModel& after) {
    std::set<int> originalLineIds, nextLineIds;
    for(const auto& e:before.elements()) if(!gt::model::isMembraneElement(e)) {
        originalLineIds.insert(e.id);
        const auto* next=after.findElement(e.id);
        require(next && next->family==e.family && next->subnodeIds==e.subnodeIds,
                QString("Structural element %1 changed identity/connectivity").arg(e.id));
        for(int id:e.subnodeIds) require(after.findSubnode(id),QString("Structural node %1 was removed").arg(id));
    }
    for(const auto& e:after.elements()) if(!gt::model::isMembraneElement(e)) nextLineIds.insert(e.id);
    require(originalLineIds==nextLineIds,"Structural element ID set changed");
    require(before.beamElements().size()==after.beamElements().size(),"Beam count changed");
    for(const auto& beam:before.beamElements()) {
        const auto* next=after.findBeamElement(beam.id);
        require(next && next->startSubnodeId==beam.startSubnodeId && next->endSubnodeId==beam.endSubnodeId
                && (next->referenceStart-beam.referenceStart).norm()==0 && (next->referenceEnd-beam.referenceEnd).norm()==0
                && (next->localYHint-beam.localYHint).norm()==0 && next->formulation==beam.formulation
                && next->elasticModulus==beam.elasticModulus && next->area==beam.area
                && next->inertiaY==beam.inertiaY && next->inertiaZ==beam.inertiaZ
                && next->torsionConstant==beam.torsionConstant && next->enabled==beam.enabled,
                QString("Beam %1 changed reference frame/material/connectivity").arg(beam.id));
    }
    require(before.constraints().size()==after.constraints().size(),"Constraint count changed");
    for(const auto& c:before.constraints()) {
        const auto* next=after.findConstraint(c.id);
        require(next && next->type==c.type && next->subnodeIds==c.subnodeIds
                && next->fixedTranslations==c.fixedTranslations && next->fixedRotations==c.fixedRotations
                && (next->precisePrescribedRotation-c.precisePrescribedRotation).norm()==0 && next->ratio==c.ratio,
                QString("Constraint %1 changed node identity or rotational condition").arg(c.id));
        for(int id:c.subnodeIds) require(after.findSubnode(id),QString("Constrained node %1 was removed").arg(id));
    }
    require(boundary(before)==boundary(after),"Membrane boundary node IDs/edges changed");
}
void sameTopologyAndCoordinates(const GuiModel& a,const GuiModel& b) {
    require(a.elements().size()==b.elements().size() && a.totalSubnodeCount()==b.totalSubnodeCount(),"Reload changed topology sizes");
    for(const auto& e:a.elements()) {
        const auto* next=b.findElement(e.id);
        require(next && e.subnodeIds==next->subnodeIds,"Reload changed element topology");
    }
    for(const auto& node:a.generalizedNodes()) for(const auto& sub:node.subnodes) {
        const auto* next=b.findSubnode(sub.id);
        require(next && (sub.preciseLocalCoord-next->preciseLocalCoord).norm()<1e-12,"Reload changed solved node coordinates");
    }
}
void syntheticRegression(QTextStream& out) {
    GuiModel model;
    auto addNode=[&](const QString& name,double x,double y) {
        const int owner=model.addSingleNodePrecise(name,gt::math::Vector3(x,y,0));
        return model.findGeneralizedNode(owner)->subnodes.front().id;
    };
    const int a=addNode("A",0,0), b=addNode("B",2,0), c=addNode("C",0,2), i=addNode("I",.6,.7);
    for(int id:{a,b,c}) model.addSupportConstraint(QString::number(id),id,{true,true,true},model.findSubnode(id)->localCoord);
    for(auto ids:{std::vector<int>{a,b,i},std::vector<int>{b,c,i},std::vector<int>{c,a,i}})
        require(model.addMembraneElement("panel",ids,0,1000,10)>0,"Create synthetic membrane");
    gt::analysis::FormFindingOptions options;
    require(!options.remeshMembranesBetweenHomotopyStages,"Remeshing must be disabled by default");
    options.solverAlgorithm="lm_membrane";
    options.maxIterations=100; options.autoResidualTolerance=false; options.residualTolerance=1e-6;
    options.membraneHomotopyFactors={1,0};
    const auto input=gt::io::ProjectFileService::modelObject(model);
    const auto disabled=gt::analysis::FormFindingService::run(model,options);
    require(disabled.exitFlag>0,"Synthetic disabled-gate solve did not converge");
    require(!disabled.remeshedModel && disabled.membraneRemeshingPasses==0,"Disabled gate returned remeshed topology");
    require(gt::io::ProjectFileService::modelObject(model)==input,"Solver modified its input model");
    out << "PASS default-disabled homotopy gate" << Qt::endl;

    auto cancelledOptions=options;
    cancelledOptions.remeshMembranesBetweenHomotopyStages=true;
    int cancellationChecks=0;
    cancelledOptions.iterationCallback=[&](const gt::analysis::FormFindingIteration&) {
        ++cancellationChecks;
        return true;
    };
    const auto cancelled=gt::analysis::FormFindingService::run(model,cancelledOptions);
    require(cancellationChecks>0 && cancelled.exitFlag==-2,"Enabled remeshing ignored immediate cancellation");
    require(gt::io::ProjectFileService::modelObject(model)==input,"Cancelled solver modified its input model");
    out << "PASS enabled homotopy immediate cancellation" << Qt::endl;

    GuiModel original;
    original.addSingleNodePrecise("retained A",gt::math::Vector3(-2,0,0));
    original.addSingleNodePrecise("retained B",gt::math::Vector3(-1,0,0));
    original.addBeamElement("retained beam",1,2,2e11,.003,2e-6,3e-6,4e-6,7850,.29,true,gt::math::Vector3(0,1,1));
    original.addSupportConstraint("retained rotations",1,{true,true,true},QVector3D(-2,0,0),
                                  {true,false,true},QVector3D(.1f,.2f,.3f));
    GuiModel remeshed=original;
    auto remeshNode=[&](double x,double y) {
        const int owner=remeshed.addSingleNodePrecise("new",gt::math::Vector3(x,y,0));
        return remeshed.findGeneralizedNode(owner)->subnodes.front().id;
    };
    const int u=remeshNode(0,0),v=remeshNode(2,0),w=remeshNode(0,2);
    const int triangle=remeshed.addMembraneElement("new topology",{u,v,w},0,1000,10);
    gt::analysis::FormFindingResult result;
    result.exitFlag=1; result.remeshedModel=std::make_shared<GuiModel>(remeshed); result.membraneRemeshingPasses=2;
    result.solvedSubnodeCoords[u]=gt::math::Vector3(0,0,.25);
    result.solvedSubnodeCoords[v]=gt::math::Vector3(2,0,.25);
    result.solvedSubnodeCoords[w]=gt::math::Vector3(0,2,.5);
    result.solvedSubnodeCoords[2]=gt::math::Vector3(-1,0,.1);
    QString error;
    auto applied=original;
    const bool appliedOk=gt::model::FormFindingResultApplier::apply(applied,result,&error);
    require(appliedOk,"Synthetic result application: "+error);
    require(applied.findElement(triangle) && applied.findSubnode(w),"Result applier ignored new topology/node IDs");
    require((applied.findSubnode(w)->preciseLocalCoord-result.solvedSubnodeCoords.at(w)).norm()==0,"New node solution was not applied");
    preserveStructure(remeshed,applied);
    const auto restored=gt::io::ProjectFileService::loadFormFindingResultObject(gt::io::ProjectFileService::formFindingResultObject(result));
    require(restored.remeshedModel && restored.membraneRemeshingPasses==2,"Result roundtrip lost remeshed payload");
    auto reloaded=original;
    const bool restoredOk=gt::model::FormFindingResultApplier::apply(reloaded,restored,&error);
    require(restoredOk,"Restored result application: "+error);
    sameTopologyAndCoordinates(applied,reloaded);
    preserveStructure(remeshed,reloaded);
    gt::model::DesignBaselineSummary summary;
    const bool baselineOk=gt::model::DesignBaselineService::applyType1Baseline(reloaded,&summary,&error);
    require(baselineOk,"Restored synthetic baseline: "+error);
    geometry(out,"final",reloaded);
    out << "PASS remeshed topology application and result serialization" << Qt::endl;

    QTemporaryDir archive;
    gt::io::ProjectWorkspace workspace;
    workspace.modellingModel=original;
    workspace.designedModel=reloaded;
    workspace.hasDesignedModel=true;
    workspace.designedModelWorkflowKey="parameter";
    workspace.designedModelStageKey="equilibrium";
    auto task=gt::design::makeParameterTask(21,"formfinding","equilibrium","Synthetic remeshed equilibrium");
    task.hasFormFindingResult=true; task.formFindingResult=result; task.runtimeStatus="completed";
    workspace.parameterDesignState.tasks.push_back(task);
    const QString archivePath=archive.filePath("synthetic-remeshed.cgcs");
    const bool saved=gt::io::ProjectFileService::saveProjectWorkspace(archivePath,workspace,&error);
    require(saved,"Synthetic project save: "+error);
    gt::io::ProjectWorkspace reopened;
    const bool opened=gt::io::ProjectFileService::loadProjectWorkspace(archivePath,reopened,&error);
    require(opened,"Synthetic project reopen: "+error);
    sameTopologyAndCoordinates(reloaded,reopened.designedModel);
    bool found=false;
    for(const auto& restoredTask:reopened.parameterDesignState.tasks) if(restoredTask.id==21) {
        require(restoredTask.hasFormFindingResult && restoredTask.formFindingResult.remeshedModel,
                "Synthetic project archive lost remeshed result payload");
        auto fromArchive=original;
        const bool appliedArchive=gt::model::FormFindingResultApplier::apply(fromArchive,restoredTask.formFindingResult,&error);
        require(appliedArchive,"Synthetic archive result apply: "+error);
        sameTopologyAndCoordinates(applied,fromArchive);
        preserveStructure(remeshed,fromArchive);
        found=true;
    }
    require(found,"Synthetic project task identity was lost");
    out << "PASS remeshed full-project archive and structural references" << Qt::endl;
}
}

int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    QTextStream out(stdout); out.setRealNumberPrecision(17);
    QElapsedTimer elapsed; elapsed.start();
    try {
        syntheticRegression(out);
        if(app.arguments().contains("--synthetic")) return 0;
        require(app.arguments().size()>=2,"usage: MembraneHomotopyProjectTests <project.cgcs> [timeLimitSeconds] [outputModel.json]");
        const int limitMs=(app.arguments().size()>2 ? app.arguments()[2].toInt() : 120)*1000;
        gt::io::ProjectWorkspace workspace; QString error;
        const bool loaded=gt::io::ProjectFileService::loadProjectWorkspace(app.arguments()[1],workspace,&error);
        require(loaded,error);
        const gt::design::ParameterDesignTask* equilibrium=nullptr;
        for(const auto& task:workspace.parameterDesignState.tasks) {
            out << "TASK id=" << task.id << " step=" << task.stepKey << " name=" << task.name
                << " algorithm=" << task.formFindingOptions.solverAlgorithm << Qt::endl;
            if(task.stepKey=="equilibrium") equilibrium=&task;
        }
        require(equilibrium,"Project has no parameter equilibrium task");
        auto model=workspace.modellingModel;
        auto options=equilibrium->formFindingOptions;
        options.considerLoads=!options.activeLoadGroupIds.empty();
        options.considerSelfWeight=false;
        options.remeshMembranesBetweenHomotopyStages=!app.arguments().contains("--disabled");
        if(app.arguments().contains("--type0-homotopy")) {
            // Exercise the remeshing path even when the saved sample has already
            // been written back as a type-1 design baseline. Only this memory copy changes.
            std::vector<gt::model::Element> membranes;
            for(auto element:model.elements()) if(gt::model::isMembraneElement(element)) {
                element.analysisType=0;
                membranes.push_back(element);
            }
            int failed=0;
            model.updateMembraneElementsBatch(membranes,&failed);
            require(failed==0,"Cannot prepare type-0 homotopy test copy");
            workspace.modellingModel=model;
            options.solverAlgorithm="lm_membrane";
        }
        out << "OPTIONS algorithm=" << options.solverAlgorithm << " maxIterations=" << options.maxIterations
            << " autoTolerance=" << options.autoResidualTolerance << " tolerance=" << options.residualTolerance
            << " loads=" << options.considerLoads << " remesh=" << options.remeshMembranesBetweenHomotopyStages << " factors=";
        for(double factor:options.membraneHomotopyFactors) out << factor << ',';
        out << Qt::endl;
        geometry(out,"initial",model);
        options.stageCallback=[&](const QString& phase,double ms) {
            out << "STAGE " << phase << " elapsedMs=" << ms << " totalMs=" << elapsed.elapsed() << Qt::endl;
        };
        options.iterationCallback=[&](const gt::analysis::FormFindingIteration& i) {
            out << "ITER " << i.iteration << " rms=" << i.residualNorm << " regularization=" << i.lmxGradientShift
                << " lambda=" << i.lambda << " step=" << i.stepNorm << " accepted=" << i.accepted
                << " totalMs=" << elapsed.elapsed() << Qt::endl;
            return elapsed.elapsed()>limitMs;
        };
        auto result=gt::analysis::FormFindingService::run(model,options);
        out << "RESULT flag=" << result.exitFlag << " rms=" << gt::analysis::residualRmsNorm(result.residual)
            << " iterations=" << result.output.iterations << " remeshingPasses=" << result.membraneRemeshingPasses
            << " returnedModel=" << bool(result.remeshedModel) << " totalMs=" << elapsed.elapsed() << Qt::endl;
        if(result.remeshedModel) {
            geometry(out,"returned",*result.remeshedModel);
            if(app.arguments().size()>3) {
                QFile snapshot(app.arguments()[3]+".returned.json");
                const bool opened=snapshot.open(QIODevice::WriteOnly);
                require(opened,snapshot.errorString());
                snapshot.write(QJsonDocument(gt::io::ProjectFileService::modelObject(*result.remeshedModel)).toJson());
            }
        }
        require(result.exitFlag>0,"Equilibrium did not converge");
        for(const auto& note:result.membraneRemeshingNotes) out << "REMESH " << note << Qt::endl;
        // Stage remeshing is quality-triggered: a project whose mesh stays
        // well-shaped may legitimately need no pass at all.
        if(options.remeshMembranesBetweenHomotopyStages)
            require(!result.remeshedModel || result.membraneRemeshingPasses>0,
                    "Returned topology without any stage remeshing pass");
        else require(!result.remeshedModel && result.membraneRemeshingPasses==0,"Disabled real-project gate returned topology");
        const bool applied=gt::model::FormFindingResultApplier::apply(model,result,&error);
        require(applied,"Apply result: "+error);
        geometry(out,"solved",model);
        preserveStructure(workspace.modellingModel,model);
        require(membraneMaterials(workspace.modellingModel)==membraneMaterials(model),"Remeshing changed membrane materials/prestress");
        const auto restored=gt::io::ProjectFileService::loadFormFindingResultObject(gt::io::ProjectFileService::formFindingResultObject(result));
        require(restored.membraneRemeshingPasses==result.membraneRemeshingPasses,"Result serialization lost pass count");
        auto restoredModel=workspace.modellingModel;
        const bool restoredApplied=gt::model::FormFindingResultApplier::apply(restoredModel,restored,&error);
        require(restoredApplied,"Reloaded result application: "+error);
        preserveStructure(workspace.modellingModel,restoredModel);
        sameTopologyAndCoordinates(model,restoredModel);
        out << "PASS real structural IDs/boundaries/material/beam frames/rotations and result roundtrip" << Qt::endl;
        gt::model::DesignBaselineSummary summary;
        const bool baselineApplied=gt::model::DesignBaselineService::applyType1Baseline(model,&summary,&error);
        require(baselineApplied,"Apply baseline: "+error);
        out << "BASELINE updated=" << summary.updatedCount << " convertedType0=" << summary.convertedType0Count << Qt::endl;
        geometry(out,"final",model);
        if(result.remeshedModel) result.remeshedModel=std::make_shared<const GuiModel>(model);
        QTemporaryDir archive;
        workspace.designedModel=model;
        workspace.hasDesignedModel=true;
        workspace.designedModelWorkflowKey="parameter";
        workspace.designedModelStageKey="equilibrium";
        for(auto& task:workspace.parameterDesignState.tasks) if(task.stepKey=="equilibrium") {
            task.formFindingResult=result; task.hasFormFindingResult=true; task.runtimeStatus="completed";
        }
        const QFileInfo outputInfo(app.arguments().size()>3 ? app.arguments()[3] : QString());
        const QString savedPath=app.arguments().size()>3
            ? outputInfo.absolutePath()+"/"+outputInfo.completeBaseName()+".cgcs"
            : archive.filePath("remeshed-result.cgcs");
        const bool saved=gt::io::ProjectFileService::saveProjectWorkspace(savedPath,workspace,&error);
        require(saved,"Save remeshed project: "+error);
        gt::io::ProjectWorkspace reopened;
        const bool reopenedOk=gt::io::ProjectFileService::loadProjectWorkspace(savedPath,reopened,&error);
        require(reopenedOk,"Reload remeshed project: "+error);
        require(reopened.hasDesignedModel && reopened.designedModelWorkflowKey=="parameter"
                && reopened.designedModelStageKey=="equilibrium","Project archive changed designed-model identity");
        sameTopologyAndCoordinates(model,reopened.designedModel);
        bool checkedResult=false;
        for(const auto& task:reopened.parameterDesignState.tasks) if(task.stepKey=="equilibrium") {
            require(task.hasFormFindingResult && task.formFindingResult.remeshedModel,"Project archive lost remeshed result");
            auto recovered=workspace.modellingModel;
            const bool recoveredOk=gt::model::FormFindingResultApplier::apply(recovered,task.formFindingResult,&error);
            require(recoveredOk,"Archived result apply: "+error);
            preserveStructure(workspace.modellingModel,recovered);
            const bool recoveredBaseline=gt::model::DesignBaselineService::applyType1Baseline(recovered,nullptr,&error);
            require(recoveredBaseline,"Archived result baseline: "+error);
            sameTopologyAndCoordinates(model,recovered); checkedResult=true;
        }
        require(checkedResult,"Reloaded project has no equilibrium task");
        out << "PASS complete project save/reopen and remeshed baseline path=" << savedPath << Qt::endl;
        if(app.arguments().size()>3) {
            QFile file(app.arguments()[3]); const bool open=file.open(QIODevice::WriteOnly); require(open,file.errorString());
            file.write(QJsonDocument(gt::io::ProjectFileService::modelObject(model)).toJson());
        }
        out << "PASS real project homotopy equilibrium and baseline" << Qt::endl;
        return 0;
    } catch(const std::exception& e) {
        out << "FAIL " << QString::fromUtf8(e.what()) << " totalMs=" << elapsed.elapsed() << Qt::endl;
        return 1;
    }
}
