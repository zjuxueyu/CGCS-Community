#include "model/MembraneRemeshingService.h"
#include "model/MembraneMesher.h"
#include "io/ProjectFileService.h"

#include <QCoreApplication>
#include <QJsonArray>
#include <QTextStream>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace {
using namespace gt::model;
using gt::math::Vector3;
int checks=0;
void require(bool ok,const char* message) { ++checks; if (!ok) throw std::runtime_error(message); }
MembraneRemeshingOptions recoveryOptions() {
    MembraneRemeshingOptions options;
    options.allowFreeInteriorRecovery=true;
    return options;
}
class FanMesher final:public IMembraneMesher {
public:
    int calls=0;
    bool omitProtected=false;
    bool build(const MembraneMesherInput& input,MembraneMesherOutput* output,QString*) override {
        ++calls; output->vertices=input.boundary;
        if (input.boundary.size()==3 && input.interiorHints.empty()) { output->triangles={{0,1,2}}; return true; }
        MembraneMesherPoint2 center{};
        for (const auto& p:input.boundary) { center.x+=p.x/input.boundary.size(); center.y+=p.y/input.boundary.size(); }
        if (!input.interiorHints.empty() && !omitProtected) center=input.interiorHints.front();
        const int n=static_cast<int>(output->vertices.size()); output->vertices.push_back(center);
        for (int i=0;i<n;++i) output->triangles.push_back({i,(i+1)%n,n});
        return true;
    }
};
int node(GuiModel& model,const Vector3& p) {
    const int owner=model.addSingleNodePrecise("mesh node",p);
    return model.findGeneralizedNode(owner)->subnodes.front().id;
}
int triangle(GuiModel& m,int a,int b,int c,int type=0) {
    return m.addMembraneElement("membrane",{a,b,c},type,1234,300,.3,{},0,2e9,.001,0);
}
GuiModel square(double height=0.0,int type=0,bool reverseWinding=false) {
    GuiModel m;
    for (const auto& p:std::vector<Vector3>{{0,0,0},{1,0,0},{1,1,0},{0,1,0},{.12,.18,height}}) node(m,p);
    std::vector<int> ids;
    for (int i=0;i<4;++i) ids.push_back(reverseWinding
        ? triangle(m,i+1,5,(i+1)%4+1,type) : triangle(m,i+1,(i+1)%4+1,5,type));
    m.setElementGroups({{9,"fabric","element",ids,{}}});
    m.setNodeGroups({{7,"free mesh","node",{5},{}}});
    m.addElement("boundary cable",{1,2},1,"Cable",2000,1.25,9,0);
    const int beam=m.addBeamElement("boundary beam",2,3,2e11,.001,1e-7,1e-7,1e-7,0,.3);
    m.setBeamElementGroups({{11,"beam group","beam",{beam},{}}});
    return m;
}
std::set<std::pair<int,int>> boundary(const GuiModel& m) {
    std::map<std::pair<int,int>,int> count;
    for (const auto& e:m.elements()) if (isMembraneElement(e)) for (int i=0;i<3;++i)
        ++count[std::minmax(e.subnodeIds[i],e.subnodeIds[(i+1)%3])];
    std::set<std::pair<int,int>> result;
    for (const auto& [edge,n]:count) if(n==1) result.insert(edge);
    return result;
}
void sameNonmembrane(const GuiModel& before,const GuiModel& after) {
    const auto a=gt::io::ProjectFileService::modelObject(before),b=gt::io::ProjectFileService::modelObject(after);
    for (const char* key: {"beamElements","constraints","superElements","lineLoads","surfaceLoads","temperatureLoads","inflationLoads"})
        require(a[key]==b[key],"nonmembrane metadata must be unchanged");
    QJsonArray linesA,linesB;
    for (const auto& e:a["elements"].toArray()) if (e.toObject()["family"]!="membrane") linesA.append(e);
    for (const auto& e:b["elements"].toArray()) if (e.toObject()["family"]!="membrane") linesB.append(e);
    require(linesA==linesB,"all line element reference lengths and forces must be unchanged");
    QJsonArray groupsA,groupsB;
    for (const auto& g:a["elementGroups"].toArray()) if (g.toObject()["objectType"]=="beam") groupsA.append(g);
    for (const auto& g:b["elementGroups"].toArray()) if (g.toObject()["objectType"]=="beam") groupsB.append(g);
    require(groupsA==groupsB,"beam groups retain IDs despite overlapping element-ID namespace");
}
void regeneratedInteriorAndSurface() {
    auto m=square(.12); const auto original=gt::io::ProjectFileService::modelObject(m);
    FanMesher mesher; MembraneRemeshingOptions options; options.maxSurfaceDeviationRatio=.4;
    auto result=MembraneRemeshingService::remesh(m,options,&mesher);
    require(result.changed && result.remeshedRegionCount==1,"whole square region remeshed");
    require(result.recoveredSubnodeIds.empty(),"normal curved surface does not invoke geometry recovery");
    require(result.removedSubnodeIds==std::vector<int>{5},"old free interior node removed");
    require(result.createdSubnodeIds.size()==1,"free interior node regenerated");
    require(boundary(result.model)==boundary(m),"boundary connectivity is exact");
    for (int id:{1,2,3,4}) require(result.model.findSubnode(id)->preciseLocalCoord==m.findSubnode(id)->preciseLocalCoord,"boundary node remains exact");
    for (const auto& [id,map]:result.newNodeInterpolation) {
        Vector3 expected=Vector3::Zero(); double weight=0;
        for (int i=0;i<3;++i) { expected+=map.weights[i]*m.findSubnode(map.sourceSubnodeIds[i])->preciseLocalCoord; weight+=map.weights[i]; }
        require((expected-result.model.findSubnode(id)->preciseLocalCoord).norm()<1e-12,"new node lies on original current PL surface");
        require(std::abs(weight-1)<1e-12,"interpolation partitions unity");
        require(expected.z()>0,"current curved surface is not reset to flat boundary fit");
    }
    require(result.model.findElementGroup(9)->memberIds.size()==4,"element group transferred");
    for (int id:result.createdElementIds) require(result.model.findElement(id)->forceValue==300,"prescribed tension retained");
    sameNonmembrane(m,result.model);
    require(gt::io::ProjectFileService::modelObject(m)==original,"input model unchanged");
}
void bulkLookupAfterEachInsertion() {
    GuiModel model;
    auto guard=model.beginBulkMutation();
    const int first=model.addSingleNodePrecise("first",Vector3::Zero());
    require(model.findGeneralizedNode(first)!=nullptr,"first bulk insertion resolves");
    const int second=model.addSingleNodePrecise("second",Vector3::UnitX());
    require(model.findGeneralizedNode(second)!=nullptr,"second bulk insertion invalidates warmed lookup cache");
    const int third=model.addSingleNodePrecise("third",Vector3::UnitY());
    require(model.findGeneralizedNode(third)!=nullptr,"third bulk insertion resolves");
    const int a=model.findGeneralizedNode(first)->subnodes.front().id;
    const int b=model.findGeneralizedNode(second)->subnodes.front().id;
    const int c=model.findGeneralizedNode(third)->subnodes.front().id;
    const int e1=triangle(model,a,b,c);
    require(model.findElement(e1)!=nullptr,"first bulk element insertion resolves");
    const int e2=triangle(model,a,c,b);
    require(model.findElement(e2)!=nullptr,"second bulk element insertion invalidates warmed lookup cache");
}
void curvedSurfaceRefinesWithoutRelaxingTolerance() {
    class RefiningMesher final:public IMembraneMesher {
    public:
        std::vector<double> spacings;
        bool build(const MembraneMesherInput& input,MembraneMesherOutput* output,QString*) override {
            spacings.push_back(input.targetSpacing); output->vertices=input.boundary;
            MembraneMesherPoint2 center{};
            const std::array<double,4> weights=spacings.size()==1?std::array<double,4>{.25,.25,.25,.25}
                :std::array<double,4>{.70,.12,0,.18};
            for(int i=0;i<4;++i) { center.x+=weights[i]*input.boundary[i].x; center.y+=weights[i]*input.boundary[i].y; }
            output->vertices.push_back(center);
            output->triangles={{0,1,4},{1,2,4},{2,3,4},{3,0,4}};
            return true;
        }
    } mesher;
    const auto model=square(.12);
    MembraneRemeshingOptions options; options.maxSurfaceDeviationRatio=.001;
    const auto result=MembraneRemeshingService::remesh(model,options,&mesher);
    require(result.changed && mesher.spacings.size()==2,"curved region retries mesher after coarse facets exceed tolerance");
    require(std::abs(mesher.spacings[1]/mesher.spacings[0]-.65)<1e-12,"retry reduces target spacing by fixed factor");
    require(result.diagnostics.join(" ").contains("细化 1 次"),"refinement is reported explicitly");
    require(boundary(model)==boundary(result.model),"refinement leaves structural boundary exact");
}
void protectedPointAndRollback() {
    auto m=square(); m.addSupportConstraint("interior support",5,{true,false,false},QVector3D(.12f,.18f,0));
    FanMesher mesher; auto result=MembraneRemeshingService::remesh(m,{},&mesher);
    require(result.changed && result.model.findSubnode(5),"interior support node preserved via mesher hint");
    sameNonmembrane(m,result.model);
    mesher.omitProtected=true;
    result=MembraneRemeshingService::remesh(m,{},&mesher);
    require(!result.changed && !result.diagnostics.empty(),"omitted attached point rejects transaction");
    require(gt::io::ProjectFileService::modelObject(result.model)==gt::io::ProjectFileService::modelObject(m),"rejected region unchanged");
    m=square(0,1); result=MembraneRemeshingService::remesh(m,{},&mesher);
    require(!result.changed,"type1 reference material is never remeshed");
}

Vector3 materialDirection(const GuiModel& model,const Element& element) {
    const auto a=model.findSubnode(element.subnodeIds[0])->preciseLocalCoord;
    const Vector3 first=model.findSubnode(element.subnodeIds[1])->preciseLocalCoord-a;
    const Vector3 second=model.findSubnode(element.subnodeIds[2])->preciseLocalCoord-a;
    const Vector3 u=first.normalized(),v=first.cross(second).normalized().cross(u);
    return std::cos(element.membraneMaterialAngle)*u+std::sin(element.membraneMaterialAngle)*v;
}
void assignOrthotropicDirection(GuiModel& model,const Vector3& direction) {
    const auto elements=model.elements();
    for (const auto& element:elements) if (isMembraneElement(element)) {
        const auto a=model.findSubnode(element.subnodeIds[0])->preciseLocalCoord;
        const Vector3 first=model.findSubnode(element.subnodeIds[1])->preciseLocalCoord-a;
        const Vector3 second=model.findSubnode(element.subnodeIds[2])->preciseLocalCoord-a;
        const Vector3 u=first.normalized(),v=first.cross(second).normalized().cross(u);
        const double angle=std::atan2(direction.dot(v),direction.dot(u));
        require(model.updateMembraneMaterialModel(element.id,"orthotropic",2e9,1e9,.4e9,.25,angle),
            "set orthotropic material and physical fiber direction");
    }
}
void requireOrthotropicTransfer(const GuiModel& model,const Vector3& expected) {
    for (const auto& element:model.elements()) if (isMembraneElement(element)) {
        require(element.analysisType==0 && isOrthotropicMembraneElement(element),"remeshing retains type0 orthotropic material");
        require(element.membraneE1==2e9 && element.membraneE2==1e9 && element.membraneG12==.4e9
            && element.membraneNu12==.25 && element.thickness==.001,
            "remeshing preserves warp/weft moduli, shear modulus, Poisson ratio and thickness");
        require(std::abs(materialDirection(model,element).dot(expected))>1.0-1e-12,
            "physical warp axis is unchanged by local edge-frame rotation");
    }
}
void orthotropicFramesAndRepeatedRemeshing() {
    class ReorderedMesher final:public IMembraneMesher {
    public:
        int calls=0;
        bool build(const MembraneMesherInput& input,MembraneMesherOutput* output,QString* error) override {
            FanMesher fan;
            if(!fan.build(input,output,error)) return false;
            ++calls;
            for(auto& t:output->triangles) {
                // Cycle the starting corner and alternate winding. Both alter
                // the angle's frame without changing the actual triangulation.
                t=calls%2 ? std::array<int,3>{t[1],t[0],t[2]} : std::array<int,3>{t[2],t[0],t[1]};
            }
            return true;
        }
    };
    const Vector3 planeU(.8,.6,0),planeV(-.3,.4,std::sqrt(.75));
    const Vector3 expected=(planeU+2.0*planeV).normalized();
    for(bool reverseWinding:{false,true}) {
        auto model=square(0,0,reverseWinding);
        for(int id:{1,2,3,4,5}) {
            const Vector3 p=model.findSubnode(id)->preciseLocalCoord;
            require(model.updateSubnode(id,"tilted plane",p.x()*planeU+p.y()*planeV,true),"tilt source plane");
        }
        assignOrthotropicDirection(model,expected);
        std::set<double> sourceAngles;
        for(const auto& element:model.elements()) if(isMembraneElement(element)) sourceAngles.insert(element.membraneMaterialAngle);
        require(sourceAngles.size()==4,"one physical direction has four different local angles");
        ReorderedMesher mesher;
        for(int pass=0;pass<6;++pass) {
            const auto original=gt::io::ProjectFileService::modelObject(model);
            const auto result=MembraneRemeshingService::remesh(model,{},&mesher);
            require(result.changed && result.remeshedRegionCount==1,"local angles do not fragment one orthotropic membrane region");
            require(mesher.calls==pass+1,"one mesh call per complete material region");
            require(result.replacedElementIds.size()==4 && result.createdElementIds.size()==4,"whole orthotropic region is replaced");
            require(boundary(model)==boundary(result.model),"orthotropic remeshing retains exact structural boundary");
            requireOrthotropicTransfer(result.model,expected);
            sameNonmembrane(model,result.model);
            require(gt::io::ProjectFileService::modelObject(model)==original,"orthotropic remeshing does not mutate its input");
            model=result.model;
        }
    }
}
void orthotropicMaterialAndGroupBoundaries() {
    for(int splitKind=0;splitKind<3;++splitKind) {
        GuiModel model;
        for(const auto& p:std::vector<Vector3>{{0,0,0},{1,0,0},{1,1,0},{0,1,0}}) node(model,p);
        const int first=triangle(model,1,2,3),second=triangle(model,1,3,4);
        assignOrthotropicDirection(model,Vector3::UnitX());
        if(splitKind==0) {
            const double angle=model.findElement(second)->membraneMaterialAngle;
            model.updateMembraneMaterialModel(second,"orthotropic",3e9,1e9,.4e9,.25,angle);
        } else if(splitKind==1) {
            model.setElementGroups({{1,"first panel","element",{first},{}},{2,"second panel","element",{second},{}}});
        } else model.addElement("internal structural cable",{1,3},1,"Cable",2000,1.4,0,0);
        FanMesher mesher;
        const auto result=MembraneRemeshingService::remesh(model,{},&mesher);
        require(result.changed && result.remeshedRegionCount==2 && mesher.calls==2,
            "real material, group and structural boundaries still split orthotropic regions");
        for(int id:result.createdElementIds) {
            const auto* created=result.model.findElement(id);
            const auto* source=model.findElement(result.newElementSourceId.at(id));
            require(created->membraneE1==source->membraneE1 && created->membraneE2==source->membraneE2,
                "material interfaces preserve each side's elastic constants");
            require(std::abs(materialDirection(result.model,*created).x())>1.0-1e-12,
                "material interfaces preserve physical direction");
        }
        sameNonmembrane(model,result.model);
    }
    auto type1=square(0,1);
    assignOrthotropicDirection(type1,Vector3::UnitX());
    FanMesher mesher;
    const auto result=MembraneRemeshingService::remesh(type1,{},&mesher);
    require(!result.changed && mesher.calls==0,"orthotropic type1 remains excluded from remeshing");
    require(gt::io::ProjectFileService::modelObject(result.model)==gt::io::ProjectFileService::modelObject(type1),
        "type1 material and reference geometry remain exact");
}
double verifyProjectedSourceDirections(const GuiModel& sourceModel,const MembraneRemeshingResult& result,
                                       int* checkedCount=nullptr) {
    double maximumError=0.0;
    if(checkedCount) *checkedCount=0;
    for(int id:result.createdElementIds) {
        const auto& created=*result.model.findElement(id);
        const auto& source=*sourceModel.findElement(result.newElementSourceId.at(id));
        if(!isOrthotropicMembraneElement(source)) continue;
        if(checkedCount) ++*checkedCount;
        const auto a=result.model.findSubnode(created.subnodeIds[0])->preciseLocalCoord;
        const Vector3 u=result.model.findSubnode(created.subnodeIds[1])->preciseLocalCoord-a;
        const Vector3 v=result.model.findSubnode(created.subnodeIds[2])->preciseLocalCoord-a;
        const Vector3 normal=u.cross(v).normalized();
        const Vector3 direction=materialDirection(sourceModel,source);
        const Vector3 expected=(direction-normal*direction.dot(normal)).normalized();
        const Vector3 actual=materialDirection(result.model,created);
        const double error=std::min((actual-expected).norm(),(actual+expected).norm());
        maximumError=std::max(maximumError,error);
        require(error<1e-10,"new material axis equals the source centroid face's projected physical direction");
        require(created.membraneE1==source.membraneE1 && created.membraneE2==source.membraneE2
            && created.membraneG12==source.membraneG12 && created.membraneNu12==source.membraneNu12,
            "source-attributed orthotropic elastic constants are exact");
    }
    return maximumError;
}
void curvedNonuniformOrthotropicDirectionField() {
    auto model=square(.12);
    double angle=.1;
    const auto elements=model.elements();
    for(const auto& element:elements) if(isMembraneElement(element)) {
        model.updateMembraneMaterialModel(element.id,"orthotropic",2e9,1e9,.4e9,.25,angle);
        angle+=.5;
    }
    MembraneRemeshingOptions options; options.maxSurfaceDeviationRatio=.4;
    FanMesher mesher;
    const auto result=MembraneRemeshingService::remesh(model,options,&mesher);
    require(result.changed && result.remeshedRegionCount==1,"curved nonuniform direction field remains one material region");
    verifyProjectedSourceDirections(model,result);
    sameNonmembrane(model,result.model);
}
void holesAndInternalEdges() {
    GuiModel m;
    for (const auto& p:std::vector<Vector3>{{0,0,0},{3,0,0},{3,3,0},{0,3,0},{1,1,0},{2,1,0},{2,2,0},{1,2,0}}) node(m,p);
    for(int i=0;i<4;++i) { const int j=(i+1)%4; triangle(m,i+1,j+1,j+5); triangle(m,i+1,j+5,i+5); }
    FanMesher mesher;
    MembraneRemeshingOptions noSplit; noSplit.splitAnnularRegions=false;
    auto result=MembraneRemeshingService::remesh(m,noSplit,&mesher);
    require(!result.changed && mesher.calls==0,"annulus is skipped before the single-loop mesher when splitting is off");
    require(result.diagnostics.join(" ").contains("边界环"),"multi-loop limitation is diagnosed");
    // Three loops remain unsupported and are retained explicitly.
    GuiModel twoHoles;
    for (const auto& p:std::vector<Vector3>{{0,0,0},{6,0,0},{6,3,0},{0,3,0},
                                            {1,1,0},{2,1,0},{2,2,0},{1,2,0},{4,1,0},{5,1,0},{5,2,0},{4,2,0}}) node(twoHoles,p);
    for (const auto& t:std::vector<std::array<int,3>>{{1,2,10},{1,10,9},{1,9,6},{1,6,5},{2,3,11},{2,11,10},
                                                      {3,4,8},{3,8,7},{3,7,12},{3,12,11},{4,1,5},{4,5,8},{6,9,12},{6,12,7}})
        triangle(twoHoles,t[0],t[1],t[2]);
    FanMesher unused;
    result=MembraneRemeshingService::remesh(twoHoles,{},&unused);
    require(!result.changed && unused.calls==0 && result.retainedRegionCount==1,"three boundary loops are retained");
    require(result.diagnostics.join(" ").contains("3 条边界环"),"three-loop limitation is diagnosed");
    GuiModel split;
    for (const auto& p:std::vector<Vector3>{{0,0,0},{1,0,0},{1,1,0},{0,1,0}}) node(split,p);
    triangle(split,1,2,3); triangle(split,1,3,4);
    split.addElement("internal cable",{1,3},1,"Cable",1000,1.6,0,0);
    result=MembraneRemeshingService::remesh(split,{},&mesher);
    require(result.changed && result.remeshedRegionCount==2,"internal cable separates two complete regions");
    int shared=0;
    for(const auto& e:result.model.elements()) if(isMembraneElement(e))
        for(int i=0;i<3;++i) if(std::min(e.subnodeIds[i],e.subnodeIds[(i+1)%3])==1
            && std::max(e.subnodeIds[i],e.subnodeIds[(i+1)%3])==3) ++shared;
    require(shared==2,"structural internal edge retained on both sides"); sameNonmembrane(split,result.model);
}
void foldedInteriorRecovers() {
    auto model=square();
    require(model.updateSubnode(5,"folded free node",Vector3(1.2,.5,0),true),"move free node across boundary");
    const auto original=gt::io::ProjectFileService::modelObject(model);
    FanMesher mesher;
    const auto unchanged=MembraneRemeshingService::remesh(model,{},&mesher);
    require(!unchanged.changed && unchanged.recoveredSubnodeIds.empty() && mesher.calls==0,
        "folded chart remains untouched unless recovery is explicitly enabled");
    require(gt::io::ProjectFileService::modelObject(unchanged.model)==original,"default recovery policy preserves exact input");
    const auto result=MembraneRemeshingService::remesh(model,recoveryOptions(),&mesher);
    require(result.changed,"folded free interior recovers before ordinary remeshing");
    require(mesher.calls==1,"recovered chart reaches existing mesher");
    require(result.recoveredSubnodeIds==result.createdSubnodeIds,"recovery marks only generated free interior nodes for re-anchoring");
    require(!result.recoveredSubnodeIds.empty(),"recovered free interior is reported explicitly");
    require(result.diagnostics.join(" ").contains("需重新求平衡"),"recovery is identified as a new initial surface");
    require(result.recoveredRegionCount==1,"recovered region is counted for the task summary");
    for (int id:result.recoveredSubnodeIds) {
        require((result.model.findSubnode(id)->preciseLocalCoord-Vector3(.5,.5,0)).norm()<1e-12,
            "positive-weight boundary-fixed recovery restores interior to square");
        const auto& interpolation=result.newNodeInterpolation.at(id);
        double sum=0.0;
        for (int i=0;i<3;++i) {
            require(model.findSubnode(interpolation.sourceSubnodeIds[i])!=nullptr,"recovery interpolation sources belong to original input");
            require(interpolation.weights[i]>=0.0,"recovery interpolation weights remain positive");
            sum+=interpolation.weights[i];
        }
        require(std::abs(sum-1.0)<1e-12,"recovery interpolation weights sum to one");
    }
    require(boundary(result.model)==boundary(model),"fold recovery preserves boundary connectivity");
    for(int id:{1,2,3,4}) require(result.model.findSubnode(id)->preciseLocalCoord==model.findSubnode(id)->preciseLocalCoord,
        "fold recovery keeps boundary coordinates exact");
    sameNonmembrane(model,result.model);
    require(gt::io::ProjectFileService::modelObject(model)==original,"fold recovery never changes input model");
    require(result.model.findElementGroup(9)->memberIds.size()==4,"recovery transfers membrane groups");
    require(result.model.findNodeGroup(7)->memberIds.size()==1,"recovery transfers free node group");
    for (const auto& element:result.model.elements()) if (isMembraneElement(element))
        require(element.forceValue==300 && element.elasticModulus==2e9 && element.thickness==.001,
            "recovery preserves membrane force and material");
    auto collapsed=square();
    collapsed.updateSubnode(5,"collapsed free node",Vector3(0,0,0),true);
    const auto recovered=MembraneRemeshingService::remesh(collapsed,recoveryOptions(),&mesher);
    require(recovered.changed && !recovered.recoveredSubnodeIds.empty(),"free-node numerical collapse recovers using unchanged graph topology");
    require(boundary(recovered.model)==boundary(collapsed),"collapse recovery does not merge coincident boundary and interior IDs");
}
void foldedProtectedNodesAndRejectedRecovery() {
    for(int attached=0;attached<4;++attached) {
        auto model=square();
        require(model.updateSubnode(5,"folded attached node",Vector3(1.2,.5,0),true),"prepare folded referenced node");
        if (attached==0) model.addSupportConstraint("interior support",5,{true,false,false},QVector3D(1.2f,.5f,0));
        if (attached==1) model.addElement("interior cable",{1,5},1,"Cable",1000,1.3,0,0);
        if (attached==2) {
            const int group=model.addLoadGroup("interior load",false);
            model.addPointLoad("interior load",5,group,QVector3D(0,0,1));
        }
        if (attached==3) {
            const int a=node(model,Vector3(1.2,.5,1)),b=node(model,Vector3(1.2,1.5,1));
            triangle(model,5,a,b,1);
        }
        FanMesher mesher;
        const auto result=MembraneRemeshingService::remesh(model,recoveryOptions(),&mesher);
        require(!result.changed && result.recoveredSubnodeIds.empty(),"attached folded interior is never relocated");
        require(mesher.calls==0,"unrecoverable protected fold never reaches mesher");
        require(gt::io::ProjectFileService::modelObject(result.model)==gt::io::ProjectFileService::modelObject(model),
            "protected fold retains exact input model");
    }
    class RejectMesher final:public IMembraneMesher {
    public:
        bool build(const MembraneMesherInput&,MembraneMesherOutput*,QString* error) override {
            *error="deliberate test mesher failure"; return false;
        }
    } reject;
    auto model=square();
    model.updateSubnode(5,"folded free node",Vector3(1.2,.5,0),true);
    auto result=MembraneRemeshingService::remesh(model,recoveryOptions(),&reject);
    require(!result.changed && result.recoveredSubnodeIds.empty(),"failed remesh never exposes recovered geometry");
    require(gt::io::ProjectFileService::modelObject(result.model)==gt::io::ProjectFileService::modelObject(model),
        "failed recovered meshing rolls back exact model");
}
void orthotropicRecoveryAndDirectionFailure() {
    auto model=square();
    model.updateSubnode(5,"folded free node",Vector3(1.2,.5,0),true);
    const Vector3 expected=Vector3(1,2,0).normalized();
    assignOrthotropicDirection(model,expected);
    FanMesher mesher;
    const auto result=MembraneRemeshingService::remesh(model,recoveryOptions(),&mesher);
    require(result.changed && !result.recoveredSubnodeIds.empty(),"nondegenerate folded orthotropic chart can recover");
    requireOrthotropicTransfer(result.model,expected);
    require(boundary(result.model)==boundary(model),"orthotropic recovery preserves boundary connectivity");
    for(int id:{1,2,3,4}) require(result.model.findSubnode(id)->preciseLocalCoord==model.findSubnode(id)->preciseLocalCoord,
        "orthotropic recovery keeps structural boundary coordinates exact");
    sameNonmembrane(model,result.model);

    auto collapsed=square();
    assignOrthotropicDirection(collapsed,expected);
    collapsed.updateSubnode(5,"collapsed free node",Vector3(0,0,0),true);
    const auto original=gt::io::ProjectFileService::modelObject(collapsed);
    FanMesher unused;
    const auto rejected=MembraneRemeshingService::remesh(collapsed,recoveryOptions(),&unused);
    require(!rejected.changed && rejected.recoveredSubnodeIds.empty() && unused.calls==0,
        "collapsed source material frame cannot silently reuse an old local angle after recovery");
    require(rejected.diagnostics.join(" ").contains("材料方向"),"unrecoverable material direction explains retained region");
    require(gt::io::ProjectFileService::modelObject(rejected.model)==original,"direction transfer failure retains exact original model");

    auto supported=square();
    assignOrthotropicDirection(supported,expected);
    supported.addSupportConstraint("interior support",5,{true,false,false},QVector3D(.12f,.18f,0));
    FanMesher omitted; omitted.omitProtected=true;
    const auto failed=MembraneRemeshingService::remesh(supported,{},&omitted);
    require(!failed.changed && gt::io::ProjectFileService::modelObject(failed.model)==gt::io::ProjectFileService::modelObject(supported),
        "orthotropic transfer does not bypass protected-node rollback");
}
void recoveryRetainsInteriorSupport() {
    GuiModel model;
    for (const auto& p:std::vector<Vector3>{{0,0,0},{1,0,0},{1,1,0},{0,1,0},{.25,.5,0},{.75,.5,0}}) node(model,p);
    for (const auto& t:std::vector<std::array<int,3>>{{1,2,5},{2,6,5},{2,3,6},{3,4,6},{4,5,6},{4,1,5}})
        triangle(model,t[0],t[1],t[2]);
    model.addSupportConstraint("fixed interior",6,{true,true,true},QVector3D(.75f,.5f,0));
    model.updateSubnode(5,"folded free node",Vector3(-.2,.5,0),true);
    class SupportedMesher final:public IMembraneMesher {
    public:
        bool build(const MembraneMesherInput& input,MembraneMesherOutput* output,QString*) override {
            require(input.interiorHints.size()==1,"recovery passes protected interior point to mesher");
            output->vertices=input.boundary;
            const auto& p=input.interiorHints.front();
            output->vertices.push_back({.25*input.boundary[0].x+.25*input.boundary[3].x+.5*p.x,
                .25*input.boundary[0].y+.25*input.boundary[3].y+.5*p.y});
            output->vertices.push_back(p);
            output->triangles={{0,1,4},{1,5,4},{1,2,5},{2,3,5},{3,4,5},{3,0,4}};
            return true;
        }
    } mesher;
    const auto result=MembraneRemeshingService::remesh(model,recoveryOptions(),&mesher);
    require(result.changed,"free interior recovers while a neighboring support remains fixed");
    require(result.model.findSubnode(6)->preciseLocalCoord==model.findSubnode(6)->preciseLocalCoord,
        "recovery preserves attached interior coordinates exactly");
    require(result.recoveredSubnodeIds.size()==1 && result.recoveredSubnodeIds.front()!=6,
        "only recovered free node is marked for re-anchoring");
    require(boundary(model)==boundary(result.model),"supported recovery preserves boundary edges");
    sameNonmembrane(model,result.model);
}
void recoveryIgnoresInactiveSelfWeightCache() {
    auto model=square();
    std::vector<Element> membranes;
    for (auto element:model.elements()) if (isMembraneElement(element)) {
        element.density=1000.0;
        element.rhoOverE=element.density/element.elasticModulus;
        membranes.push_back(element);
    }
    int failed=0;
    model.updateMembraneElementsBatch(membranes,&failed);
    require(failed==0,"prepare physical membrane density for automatic self-weight cache");
    model.updateSubnode(5,"folded free node",Vector3(1.2,.5,0),true);
    bool hasInteriorCache=false;
    for (const auto& load:model.loads()) {
        const auto* group=model.findLoadGroup(load.groupId);
        if (group && group->autoGenerated && load.targetSubnodeId==5) hasInteriorCache=true;
    }
    require(hasInteriorCache,"positive material density creates a real automatic cache at interior node");
    FanMesher mesher;
    const auto result=MembraneRemeshingService::remesh(model,recoveryOptions(),&mesher);
    require(result.changed && !result.recoveredSubnodeIds.empty(),"inactive automatic self-weight cache does not prevent free interior recovery");
    for (const auto& load:result.model.loads())
        require(result.model.findSubnode(load.targetSubnodeId)!=nullptr,"rebuilt automatic load cache only targets surviving nodes");
    bool newInteriorCache=false;
    for (const auto& load:result.model.loads())
        if (std::find(result.recoveredSubnodeIds.begin(),result.recoveredSubnodeIds.end(),load.targetSubnodeId)!=result.recoveredSubnodeIds.end())
            newInteriorCache=true;
    require(newInteriorCache,"automatic self-weight cache is regenerated for recovered interior nodes");
}
void qualityTriggerSkipsGoodRegions() {
    MembraneRemeshingOptions options; options.qualityTrigger=.2;
    auto good=square();
    require(good.updateSubnode(5,"centered free node",Vector3(.5,.5,0),true),"center free node");
    const auto original=gt::io::ProjectFileService::modelObject(good);
    FanMesher mesher;
    auto result=MembraneRemeshingService::remesh(good,options,&mesher);
    require(!result.changed && mesher.calls==0 && result.untriggeredRegionCount==1,"well-shaped region keeps its user mesh");
    require(gt::io::ProjectFileService::modelObject(result.model)==original,"untriggered region is exact");
    // A free node near a corner gives a worst triangle quality of about 0.09.
    auto poor=square();
    require(poor.updateSubnode(5,"corner free node",Vector3(.05,.08,0),true),"move free node near corner");
    result=MembraneRemeshingService::remesh(poor,options,&mesher);
    require(result.changed && mesher.calls==1 && result.untriggeredRegionCount==0,"poor region below the trigger is remeshed");
    // Hysteresis: a region already regenerated at quality 0.1 is not rebuilt
    // again until it degrades below 80% of that.
    MembraneRemeshingOptions hysteresis=options;
    for (const auto& e:poor.elements()) if (isMembraneElement(e)) hysteresis.elementQualityBaseline[e.id]=.1;
    result=MembraneRemeshingService::remesh(poor,hysteresis,&mesher);
    require(!result.changed && result.untriggeredRegionCount==1,"region at its generated quality is not rebuilt every pass");
    for (auto& [id,q]:hysteresis.elementQualityBaseline) q=.2;
    result=MembraneRemeshingService::remesh(poor,hysteresis,&mesher);
    require(result.changed,"region that degraded below its generated quality is rebuilt");
    for (int id:result.createdElementIds)
        require(result.createdElementRegionQuality.count(id)==1,"created elements report their region quality baseline");
    // Per-element desired spacing overrides the current (drifting) edge median.
    class SpacingMesher final:public IMembraneMesher {
    public:
        double spacing=0.0;
        bool build(const MembraneMesherInput& input,MembraneMesherOutput* output,QString* error) override {
            spacing=input.targetSpacing; FanMesher fan; return fan.build(input,output,error);
        }
    } spacingMesher;
    MembraneRemeshingOptions desired;
    for (const auto& e:poor.elements()) if (isMembraneElement(e)) desired.elementSpacing[e.id]=.37;
    result=MembraneRemeshingService::remesh(poor,desired,&spacingMesher);
    require(result.changed && std::abs(spacingMesher.spacing-.37)<1e-15,"region uses the median desired element spacing");
    // Worst quality about 0.44 is above the trigger, but the surface is folded.
    auto folded=square();
    folded.updateSubnode(5,"folded free node",Vector3(1.2,.5,0),true);
    options.allowFreeInteriorRecovery=true;
    result=MembraneRemeshingService::remesh(folded,options,&mesher);
    require(result.changed && !result.recoveredSubnodeIds.empty(),"folded region triggers even with acceptable triangle shapes");
}
void mixedWindingIsNotAFold() {
    GuiModel model;
    for (const auto& p:std::vector<Vector3>{{0,0,0},{1,0,0},{1,1,0},{0,1,0},{.4,.55,0}}) node(model,p);
    triangle(model,1,2,5); triangle(model,5,3,2); triangle(model,3,4,5); triangle(model,4,1,5);
    MembraneRemeshingOptions trigger; trigger.qualityTrigger=.2;
    FanMesher mesher;
    auto result=MembraneRemeshingService::remesh(model,trigger,&mesher);
    require(!result.changed && result.untriggeredRegionCount==1,"one reversed source winding is not mistaken for a fold");
    result=MembraneRemeshingService::remesh(model,{},&mesher);
    require(result.changed && result.remeshedRegionCount==1,"mixed source windings are consistently oriented before charting");
    require(boundary(result.model)==boundary(model),"mixed winding remesh keeps boundary exact");
}
void wrappedSurfaceUsesIntrinsicChart() {
    // Facet crease angles must stay below about 0.2 rad: a new edge of length s
    // across a crease deviates by about s*angle/4 from the PL surface, while the
    // accepted deviation is 5% of s.
    const double pi=std::acos(-1.0), sweep=4.0*pi/3.0;
    const int nx=8, nt=32;
    GuiModel model;
    std::vector<std::vector<int>> ids(nx+1,std::vector<int>(nt+1));
    for (int i=0;i<=nx;++i) for (int j=0;j<=nt;++j) {
        const double theta=-.5*sweep+sweep*j/nt;
        ids[i][j]=node(model,Vector3(double(i)/nx,std::sin(theta),std::cos(theta)));
    }
    for (int i=0;i<nx;++i) for (int j=0;j<nt;++j) {
        triangle(model,ids[i][j],ids[i+1][j],ids[i+1][j+1]); triangle(model,ids[i][j],ids[i+1][j+1],ids[i][j+1]);
    }
    auto mesher=createDefaultMembraneMesher();
    const auto result=MembraneRemeshingService::remesh(model,{},mesher.get());
    for (const auto& d:result.diagnostics) QTextStream(stderr) << "WRAPPED " << d << Qt::endl;
    require(result.changed && result.intrinsicChartRegionCount==1,
        "240-degree wrapped surface whose projection folds is remeshed on an intrinsic chart");
    require(result.diagnostics.join(" ").contains("参数化划分"),"intrinsic chart is reported");
    require(boundary(result.model)==boundary(model),"intrinsic chart keeps the boundary exact");
    const double inner=std::cos(.5*sweep/nt);
    for (int id:result.createdSubnodeIds) {
        const Vector3 p=result.model.findSubnode(id)->preciseLocalCoord;
        const double radius=std::hypot(p.y(),p.z());
        require(radius<=1.0+1e-12 && radius>=inner-1e-12,"new nodes lie on the current PL cylinder");
    }
    sameNonmembrane(model,result.model);
    MembraneRemeshingOptions projectionOnly; projectionOnly.allowIntrinsicChart=false;
    FanMesher unused;
    const auto retained=MembraneRemeshingService::remesh(model,projectionOnly,&unused);
    require(!retained.changed && unused.calls==0,"without the intrinsic chart a folding projection is retained");
}
void polarAnnulusSplitsIntoTwoDisks() {
    const double pi=std::acos(-1.0);
    const int nr=4, nt=24;
    GuiModel model;
    std::vector<std::vector<int>> ids(nr+1,std::vector<int>(nt));
    for (int i=0;i<=nr;++i) for (int j=0;j<nt;++j) {
        const double r=1.0+.5*i, theta=2.0*pi*j/nt;
        ids[i][j]=node(model,Vector3(r*std::cos(theta),r*std::sin(theta),0));
    }
    for (int i=0;i<nr;++i) for (int j=0;j<nt;++j) {
        const int k=(j+1)%nt;
        triangle(model,ids[i][j],ids[i+1][j],ids[i+1][k]); triangle(model,ids[i][j],ids[i+1][k],ids[i][k]);
    }
    auto mesher=createDefaultMembraneMesher();
    const auto result=MembraneRemeshingService::remesh(model,{},mesher.get());
    require(result.changed && result.splitAnnularRegionCount==1 && result.remeshedRegionCount==2,
        "annular region is cut into two remeshed disks");
    require(boundary(result.model)==boundary(model),"annulus outer and hole boundaries remain exact");
    double area=0.0;
    for (const auto& e:result.model.elements()) if (isMembraneElement(e)) {
        const Vector3 a=result.model.findSubnode(e.subnodeIds[0])->preciseLocalCoord;
        area+=.5*(result.model.findSubnode(e.subnodeIds[1])->preciseLocalCoord-a)
            .cross(result.model.findSubnode(e.subnodeIds[2])->preciseLocalCoord-a).norm();
    }
    double expected=0.0;
    for (const auto& e:model.elements()) if (isMembraneElement(e)) {
        const Vector3 a=model.findSubnode(e.subnodeIds[0])->preciseLocalCoord;
        expected+=.5*(model.findSubnode(e.subnodeIds[1])->preciseLocalCoord-a)
            .cross(model.findSubnode(e.subnodeIds[2])->preciseLocalCoord-a).norm();
    }
    require(std::abs(area-expected)<1e-9*expected,"split annulus covers exactly the source area");
    sameNonmembrane(model,result.model);
}
void project(const QString& path,QTextStream& out,bool orthotropicMemory=false) {
    GuiModel m; QString error;
    require(gt::io::ProjectFileService::loadGuiModel(path,m,&error),error.toUtf8().constData());
    int membraneCount=0,orthotropicCount=0;
    for(const auto& element:m.elements()) if(isMembraneElement(element)) {
        ++membraneCount;
        if(isOrthotropicMembraneElement(element)) ++orthotropicCount;
    }
    out << "PROJECT loaded path=" << path << " membranes=" << membraneCount
        << " orthotropic=" << orthotropicCount << Qt::endl;
    if(orthotropicMemory) {
        std::vector<Element> updated;
        int fallbackDirections=0;
        for(auto element:m.elements()) if(isMembraneElement(element)) {
            require(element.subnodeIds.size()==3,"in-memory material fixture needs triangular membranes");
            const Vector3 a=m.findSubnode(element.subnodeIds[0])->preciseLocalCoord;
            const Vector3 first=m.findSubnode(element.subnodeIds[1])->preciseLocalCoord-a;
            const Vector3 second=m.findSubnode(element.subnodeIds[2])->preciseLocalCoord-a;
            require(first.norm()>0 && second.norm()>0 && first.cross(second).norm()>0,
                "in-memory material fixture needs nondegenerate source frames");
            const Vector3 u=first.normalized(),normal=first.cross(second).normalized(),v=normal.cross(u);
            Vector3 direction=Vector3(1,.37,.19).normalized();
            if(std::hypot(direction.dot(u),direction.dot(v))<1e-6) {
                ++fallbackDirections;
                Eigen::Index axis=0;
                normal.cwiseAbs().minCoeff(&axis);
                direction=Vector3::Zero(); direction(axis)=1;
            }
            element.membraneMaterialModel="orthotropic";
            element.membraneE1=3e9; element.membraneE2=5e9;
            element.membraneG12=.384615e9; element.membraneNu12=.3;
            element.membraneMaterialAngle=std::atan2(direction.dot(v),direction.dot(u));
            updated.push_back(element);
        }
        int failed=0;
        m.updateMembraneElementsBatch(updated,&failed);
        require(failed==0,"in-memory orthotropic material fixture applied completely");
        out << "PROJECT orthotropic-memory fixture only; original file is not modified; orthotropic=" << updated.size()
            << " stableDirectionFallbacks=" << fallbackDirections << Qt::endl;
    }
    class TracingMesher final:public IMembraneMesher {
    public:
        std::unique_ptr<IMembraneMesher> inner=createDefaultMembraneMesher();
        bool build(const MembraneMesherInput& input,MembraneMesherOutput* output,QString* error) override {
            QTextStream trace(stderr); trace << "MESH start boundary=" << input.boundary.size() << " hints=" << input.interiorHints.size() << Qt::endl;
            bool ok=inner->build(input,output,error);
            trace << "MESH end ok=" << ok << " vertices=" << output->vertices.size() << " triangles=" << output->triangles.size() << Qt::endl;
            return ok;
        }
    } mesher;
    const auto result=MembraneRemeshingService::remesh(m,{},&mesher);
    for (const auto& d:result.diagnostics) out << d << Qt::endl;
    require(result.changed,"real project must remesh at least one complete region");
    sameNonmembrane(m,result.model);
    require(boundary(m)==boundary(result.model),"real project outer and hole boundaries remain exact");
    int checkedDirections=0;
    const double maximumDirectionError=verifyProjectedSourceDirections(m,result,&checkedDirections);
    if(orthotropicMemory) require(checkedDirections==static_cast<int>(result.createdElementIds.size()) && checkedDirections>0,
        "in-memory project fixture verifies every new orthotropic direction");
    out << "PROJECT regions=" << result.remeshedRegionCount << " removedNodes=" << result.removedSubnodeIds.size()
        << " createdNodes=" << result.createdSubnodeIds.size() << " oldTriangles=" << result.replacedElementIds.size()
        << " newTriangles=" << result.createdElementIds.size() << " checkedOrthotropicDirections=" << checkedDirections
        << " maximumProjectedDirectionError=" << (checkedDirections?QString::number(maximumDirectionError,'g',10):QStringLiteral("not_applicable")) << Qt::endl;
}
}
int main(int argc,char** argv) {
    QCoreApplication app(argc,argv); QTextStream out(stdout);
    try {
        bulkLookupAfterEachInsertion(); regeneratedInteriorAndSurface(); curvedSurfaceRefinesWithoutRelaxingTolerance();
        protectedPointAndRollback(); holesAndInternalEdges(); foldedInteriorRecovers(); foldedProtectedNodesAndRejectedRecovery();
        orthotropicFramesAndRepeatedRemeshing(); orthotropicMaterialAndGroupBoundaries(); orthotropicRecoveryAndDirectionFailure();
        curvedNonuniformOrthotropicDirectionField();
        recoveryRetainsInteriorSupport();
        recoveryIgnoresInactiveSelfWeightCache();
        qualityTriggerSkipsGoodRegions(); mixedWindingIsNotAFold();
        wrappedSurfaceUsesIntrinsicChart(); polarAnnulusSplitsIntoTwoDisks();
        const auto arguments=app.arguments();
        if(arguments.size()>1) {
            const bool orthotropicMemory=arguments.contains("--orthotropic-memory");
            const int pathIndex=arguments[1]=="--orthotropic-memory"?2:1;
            require(pathIndex<arguments.size(),"project test requires a path");
            project(arguments[pathIndex],out,orthotropicMemory);
        }
        out << "PASS " << checks << " remeshing service checks" << Qt::endl; return 0;
    } catch(const std::exception& e) { out << "FAIL " << e.what() << Qt::endl; return 1; }
}
