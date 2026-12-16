#include "model/GuiModel.h"
#include "model/MembranePatchBuilder.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <set>
#include <map>

using namespace gt::model;
using gt::math::Vector3;
namespace {
int failures = 0;
void check(bool ok, const char* name) {
    std::cout << (ok ? "PASS " : "FAIL ") << name << std::endl;
    if (!ok) ++failures;
}
int add(GuiModel& model, const Vector3& p) {
    const int owner = model.addSingleNode(QStringLiteral("Fixture"), QVector3D(float(p.x()),float(p.y()),float(p.z())));
    const auto* node = model.findGeneralizedNode(owner);
    const int id = node->subnodes.front().id;
    model.updateSubnode(id, QStringLiteral("P1"), p, true);
    return id;
}
std::vector<MembraneBoundaryEdgeInput> edges(const std::vector<int>& ids) {
    std::vector<MembraneBoundaryEdgeInput> result;
    for (size_t i=0; i<ids.size(); ++i) {
        MembraneBoundaryEdgeInput e;
        e.startSubnodeId=ids[i]; e.endSubnodeId=ids[(i+1)%ids.size()];
        result.push_back(e);
    }
    return result;
}
bool validBoundaryConnectivity(const MembranePatchMesh& mesh) {
    std::map<std::pair<int,int>,int> uses;
    for(const auto& triangle:mesh.triangles) {
        for(int i=0;i<3;++i) {
            const int a=triangle[i], b=triangle[(i+1)%3];
            if(a<0 || b<0 || a>=static_cast<int>(mesh.nodes.size()) || b>=static_cast<int>(mesh.nodes.size()) || a==b)return false;
            ++uses[std::minmax(a,b)];
        }
    }
    if(mesh.triangles.empty()) return false;
    for(const auto& line:mesh.boundaryPolylines) {
        for(std::size_t i=1;i<line.meshNodeIndices.size();++i)
            if(uses[std::minmax(line.meshNodeIndices[i-1],line.meshNodeIndices[i])]!=1)return false;
    }
    return true;
}

bool build(const GuiModel& model, const std::vector<int>& ids, int divisions, MembranePatchMesh* mesh) {
    QString error;
    const bool ok = MembranePatchBuilder::buildMesh(model, edges(ids), {divisions}, mesh, &error);
    if(!ok) std::cout << "BUILD ERROR " << error.toStdString() << std::endl;
    if(ok)check(validBoundaryConnectivity(*mesh),"all boundary segments are actual triangle edges");
    return ok;
}
bool reused(const MembranePatchMesh& mesh, int id) {
    for(const auto& triangle:mesh.triangles)
        for(int index:triangle)
            if(index>=0 && index<static_cast<int>(mesh.nodes.size()) && mesh.nodes[index].existingSubnodeId==id)return true;
    return false;
}
void irregular(const std::vector<double>& locations, const char* label) {
    GuiModel model;
    std::vector<int> loop{add(model,{0,0,0}),add(model,{10,0,0}),add(model,{10,10,0}),add(model,{0,10,0})};
    std::vector<int> existing;
    for(double x:locations) existing.push_back(add(model,{x,0,0}));
    MembranePatchMesh mesh;
    if(!build(model,loop,2,&mesh)){check(false,label);return;}
    bool all=true;
    for(size_t i=0;i<existing.size();++i) {
        const bool found=reused(mesh,existing[i]);
        std::cout << label << " x=" << locations[i] << " sourceId=" << existing[i] << " reused=" << found << std::endl;
        all=all&&found;
    }
    check(all,label);
}
void precisionAndAdjacent() {
    GuiModel model;
    const Vector3 a{1e6,1e6,0}, b{1e6+10,1e6+3,0}, offset{-3,10,0};
    std::vector<int> loop{add(model,a),add(model,b),add(model,b+offset),add(model,a+offset)};
    MembranePatchMesh first;
    if(!build(model,loop,3,&first)){check(false,"large-coordinate first build");return;}
    MembranePatchCreateResult created;
    QString error;
    const bool ok=MembranePatchBuilder::createPatch(model,first,1,1.0,0.0,0.3,true,0.0,1e9,0.001,1000.,QStringLiteral("Fixture membrane"),&created,&error);
    check(ok,"large-coordinate createPatch");
    if(!ok){std::cout<<error.toStdString()<<std::endl;return;}
    std::vector<int> ids;
    std::vector<int> shared;
    size_t cursor=0;
    double maxError=0;
    for(const auto& n:first.nodes) {
        int id=n.existingSubnodeId;
        if(id<=0) {
            const auto* owner=model.findGeneralizedNode(created.createdNodeIds.at(cursor++));
            id=owner->subnodes.front().id;
            maxError=std::max(maxError,(owner->subnodes.front().preciseLocalCoord-n.coord).norm());
        }
        ids.push_back(id);
    }
    for(int index:first.boundaryPolylines.front().meshNodeIndices) {
        const auto& n=first.nodes.at(index);
        if(n.existingSubnodeId<=0) shared.push_back(ids.at(index));
    }
    std::cout << "large-coordinate maxCreatedCoordError=" << maxError << " sharedGeneratedCount=" << shared.size() << std::endl;
    check(maxError<1e-10,"new membrane nodes retain double precision");
    std::vector<int> neighbor{loop[1],loop[0],add(model,a-offset),add(model,b-offset)};
    MembranePatchMesh second;
    if(!build(model,neighbor,3,&second)){check(false,"adjacent membrane build");return;}
    bool all=!shared.empty();
    for(int id:shared) {
        const bool found=reused(second,id);
        std::cout << "adjacent sharedId=" << id << " reused=" << found << std::endl;
        all=all&&found;
    }
    check(all,"adjacent membrane reuses all shared generated nodes");
}
// Include after the production probe helpers (add/edges/build/reused/check).
namespace {
int existingTriangle(GuiModel& model, int a, int b, int c) {
    const std::vector<int> ids{a,b,c};
    std::array<double,3> metric{};
    if(!model.membraneReferenceMetricFromCurrent(ids,&metric)) return 0;
    return model.addMembraneElement(QStringLiteral("Existing triangle"),ids,1,1.,0.,0.3,metric,0.,1e9,0.001,1000.);
}
std::vector<int> firstBoundaryIds(const MembranePatchMesh& mesh) {
    std::vector<int> ids;
    if(!mesh.boundaryPolylines.empty()) {
        for(int index:mesh.boundaryPolylines.front().meshNodeIndices) {
            ids.push_back(mesh.nodes.at(static_cast<size_t>(index)).existingSubnodeId);
        }
    }
    return ids;
}
}

void sharedBoundaryCases() {
    {
        GuiModel model;
        const int a=add(model,{0,0,0}), b=add(model,{10,0,0}), c=add(model,{0,10,0});
        check(existingTriangle(model,a,b,c)>0,"fixture existing unsegmented triangle");
        const int d=add(model,{10,-10,0}),e=add(model,{0,-10,0});
        MembranePatchMesh mesh;
        const bool ok=build(model,{a,b,d,e},4,&mesh);
        const auto ids=firstBoundaryIds(mesh);
        std::cout<<"unsegmented shared edge build="<<ok<<" boundaryNodeCount="<<ids.size()<<std::endl;
        check(ok&&ids==std::vector<int>({a,b}),"existing unsegmented membrane edge stays conforming");
    }
    {
        GuiModel model;
        const int a=add(model,{0,0,0}), b=add(model,{10,0,0}), c=add(model,{0,10,0});
        const int tri=existingTriangle(model,a,b,c);
        check(tri>0,"fixture triangle before explicit split conflict");
        const int n=add(model,{4,0,0}),d=add(model,{10,-10,0}),e=add(model,{0,-10,0});
        const auto initialNodes=model.generalizedNodes().size(),initialElements=model.elements().size();
        const auto initialTriangle=model.findElement(tri)->subnodeIds;
        const Vector3 initialPoint=model.findSubnode(n)->preciseLocalCoord;
        auto boundary=edges({a,b,d,e});
        boundary.front().chainSubnodeIds={a,n,b};
        MembranePatchMesh mesh; QString error;
        const bool ok=MembranePatchBuilder::buildMesh(model,boundary,{4},&mesh,&error);
        std::cout<<"explicit split conflict build="<<ok<<" error="<<error.toStdString()<<std::endl;
        check(!ok&&!error.isEmpty(),"explicit split conflicting with existing membrane edge is rejected");
        check(model.generalizedNodes().size()==initialNodes&&model.elements().size()==initialElements
              &&model.findElement(tri)->subnodeIds==initialTriangle
              &&(model.findSubnode(n)->preciseLocalCoord-initialPoint).norm()==0.,
              "explicit split conflict leaves source model unchanged");
    }
    {
        GuiModel model;
        const int a=add(model,{0,0,0}),b=add(model,{10,0,0}),c=add(model,{10,10,0}),d=add(model,{0,10,0});
        const int m=add(model,{5,0,0}),p=add(model,{3,0,0}),q=add(model,{7,0,0});
        const int u=add(model,{4,-2,0}),v=add(model,{6,-2,0});
        check(existingTriangle(model,m,u,v)>0,"fixture membrane only touches boundary at one vertex");
        MembranePatchMesh mesh;
        const bool ok=build(model,{a,b,c,d},2,&mesh);
        std::cout<<"unrelated membrane touch reused p="<<reused(mesh,p)<<" m="<<reused(mesh,m)<<" q="<<reused(mesh,q)<<std::endl;
        check(ok&&reused(mesh,p)&&reused(mesh,m)&&reused(mesh,q),"unrelated membrane attachment does not hide split points");
    }
    {
        GuiModel model;
        const int a=add(model,{0,0,0}),b=add(model,{10,0,0}),c=add(model,{10,10,0}),d=add(model,{0,10,0});
        const int p=add(model,{4,0,0}),q=add(model,{4,0,0});
        auto boundary=edges({a,b,c,d});
        MembranePatchMesh mesh; QString error;
        const bool ok=MembranePatchBuilder::buildMesh(model,boundary,{2},&mesh,&error);
        std::cout<<"duplicate coordinate build="<<ok<<" pickedFirst="<<reused(mesh,p)<<" pickedSecond="<<reused(mesh,q)<<" error="<<error.toStdString()<<std::endl;
        check(!ok&&!error.isEmpty(),"coincident independent node IDs require disambiguation");
        boundary.front().chainSubnodeIds={a,q,b};
        MembranePatchMesh chosen; error.clear();
        const bool chosenOk=MembranePatchBuilder::buildMesh(model,boundary,{2},&chosen,&error);
        std::cout<<"explicit duplicate choice build="<<chosenOk<<" pickedFirst="<<reused(chosen,p)<<" pickedSecond="<<reused(chosen,q)<<" error="<<error.toStdString()<<std::endl;
        check(chosenOk&&reused(chosen,q)&&!reused(chosen,p),"explicit chain retains chosen coincident node ID");
    }
}

void preservedChainCase() {
    GuiModel model;
    const int a=add(model,{0,0,0}), b=add(model,{10,0,0}), c=add(model,{10,10,0}), d=add(model,{0,10,0});
    const int p=add(model,{3,0,0}),q=add(model,{3.5,0,0});
    auto boundary=edges({a,b,c,d});
    boundary.front().chainSubnodeIds={a,p,q,b};
    boundary.front().preserveSourceElement=true;
    MembranePatchMesh mesh; QString error;
    const bool ok=MembranePatchBuilder::buildMesh(model,boundary,{5},&mesh,&error);
    check(ok&&firstBoundaryIds(mesh)==std::vector<int>({a,p,q,b}),"preserved explicit chain keeps all original IDs and no added boundary nodes");
    check(ok&&validBoundaryConnectivity(mesh),"preserved explicit chain is connected to membrane triangles");
}
} // namespace

namespace gt::model {
int runMembranePatchBuilderSelfTest() {
    failures=0;
    irregular({3.0,3.5},"two irregular split points");
    irregular({1.0},"split point far from uniform sample");
    irregular({3.0,3.0001,3.5},"closely spaced existing boundary points");
    precisionAndAdjacent();
    sharedBoundaryCases();
    preservedChainCase();
    std::cout << "FAILURES=" << failures << std::endl;
    return failures==0?0:1;
}
} // namespace gt::model
