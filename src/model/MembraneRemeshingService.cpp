#include "model/MembraneRemeshingService.h"

#include "model/MembraneMesher.h"

#include <Eigen/SparseCholesky>
#include <Eigen/SparseLU>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_set>

namespace gt::model {
namespace {
using gt::math::Vector3;
using Edge = std::pair<int, int>;
using Point = MembraneMesherPoint2;
using Triangle = std::array<int, 3>;
constexpr double kPi = 3.14159265358979323846;
Edge edge(int a, int b) { return std::minmax(a, b); }
double cross(const Point& a, const Point& b, const Point& c) {
    return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);
}
double distance2(const Point& a, const Point& b) {
    return (a.x-b.x)*(a.x-b.x)+(a.y-b.y)*(a.y-b.y);
}
double quality(const Vector3& a, const Vector3& b, const Vector3& c) {
    const double d = (b-a).squaredNorm()+(c-b).squaredNorm()+(a-c).squaredNorm();
    const double q = d > 0.0 ? 2.0*std::sqrt(3.0)*(b-a).cross(c-a).norm()/d : 0.0;
    return std::isfinite(q) ? q : 0.0;
}
std::array<double, 3> metric(const Vector3& a, const Vector3& b, const Vector3& c) {
    const Vector3 u=b-a, v=c-a;
    return {u.squaredNorm(), u.dot(v), v.squaredNorm()};
}
bool sameMaterial(const Element& a, const Element& b) {
    // The angle is expressed in each triangle's own edge frame. Different
    // numbers can describe the same physical fibers, so transfer the direction
    // field after remeshing instead of splitting the region at every angle.
    return std::tie(a.analysisType,a.forceValue,a.stiffness,a.rhoOverE,a.elasticModulus,
        a.density,a.poissonRatio,a.thickness,a.membraneMaterialModel,a.membraneE1,
        a.membraneE2,a.membraneG12,a.membraneNu12,
        a.sectionLibraryKind,a.sectionName)
        == std::tie(b.analysisType,b.forceValue,b.stiffness,b.rhoOverE,b.elasticModulus,
        b.density,b.poissonRatio,b.thickness,b.membraneMaterialModel,b.membraneE1,
        b.membraneE2,b.membraneG12,b.membraneNu12,
        b.sectionLibraryKind,b.sectionName) && a.sectionParameters == b.sectionParameters;
}

bool triangleFrame(const Vector3& a,const Vector3& b,const Vector3& c,
                   Vector3* u,Vector3* v) {
    const Vector3 first=b-a,second=c-a;
    const double firstLength=first.norm(),secondLength=second.norm();
    if (!first.allFinite() || !second.allFinite()
        || !(firstLength>0.0) || !(secondLength>0.0)
        || !std::isfinite(firstLength) || !std::isfinite(secondLength)) return false;
    const Vector3 normal=(first/firstLength).cross(second/secondLength);
    const double normalLength=normal.norm();
    if (!(normalLength>1e-12) || !std::isfinite(normalLength)) return false;
    *u=first/firstLength;
    *v=(normal/normalLength).cross(*u);
    return u->allFinite() && v->allFinite();
}

bool sourceMaterialDirection(const GuiModel& model,const Element& source,Vector3* direction) {
    if (source.subnodeIds.size()!=3 || !std::isfinite(source.membraneMaterialAngle)) return false;
    std::array<Vector3,3> points;
    for (int k=0;k<3;++k) {
        const auto* node=model.findSubnode(source.subnodeIds[k]);
        if (!node) return false;
        points[k]=node->preciseLocalCoord;
    }
    Vector3 u,v;
    if (!triangleFrame(points[0],points[1],points[2],&u,&v)) return false;
    *direction=std::cos(source.membraneMaterialAngle)*u+std::sin(source.membraneMaterialAngle)*v;
    return direction->allFinite();
}

bool materialAngleInNewFrame(const Vector3& direction,const Vector3& a,
                            const Vector3& b,const Vector3& c,double* angle) {
    Vector3 u,v;
    if (!direction.allFinite() || !triangleFrame(a,b,c,&u,&v)) return false;
    const double x=direction.dot(u),y=direction.dot(v);
    // A nearly normal source direction has no stable angle in the new face.
    // Never silently retain the old local angle when direction transfer fails.
    if (!(x*x+y*y>1e-12)) return false;
    *angle=std::atan2(y,x);
    return std::isfinite(*angle);
}

enum class ChartKind { Projection, Conformal, Convex };
// Control flow must never depend on the (translated) diagnostic text.
enum class RegionFailure { None, ChartCrossing, ChartFolded, ChartCoverage, SurfaceTolerance, Other };
bool isChartFailure(RegionFailure failure) {
    return failure==RegionFailure::ChartCrossing || failure==RegionFailure::ChartFolded
        || failure==RegionFailure::ChartCoverage;
}

struct RegionMesh {
    double targetSpacing = 0.0;
    double newMinimumQuality = 0.0;
    bool recoveredChart = false;
    bool intrinsicChart = false;
    bool conformalChart = false;
    std::vector<int> faces;
    std::set<int> nodes;
    std::vector<int> boundary;
    std::vector<int> retainedIds;
    std::vector<Vector3> positions;
    std::vector<MembraneNodeInterpolation> interpolation;
    std::vector<Triangle> triangles;
    std::vector<int> triangleSources;
    std::vector<double> materialAngles;
};

// Uniform grid over chart triangles; replaces the O(new x old) linear search.
class ChartLocator {
public:
    explicit ChartLocator(const std::vector<std::array<Point,3>>& triangles) {
        if (triangles.empty()) return;
        minX_=minY_=std::numeric_limits<double>::infinity();
        double maxX=-minX_, maxY=-minY_;
        for (const auto& t:triangles) for (const auto& p:t) {
            minX_=std::min(minX_,p.x); maxX=std::max(maxX,p.x);
            minY_=std::min(minY_,p.y); maxY=std::max(maxY,p.y);
        }
        const double extent=std::max({maxX-minX_,maxY-minY_,std::numeric_limits<double>::min()});
        cells_=std::max(1,static_cast<int>(std::ceil(std::sqrt(static_cast<double>(triangles.size())))));
        cellX_=std::max(maxX-minX_,extent*1e-12)/cells_;
        cellY_=std::max(maxY-minY_,extent*1e-12)/cells_;
        buckets_.assign(static_cast<std::size_t>(cells_)*cells_,{});
        for (int i=0;i<static_cast<int>(triangles.size());++i) {
            const auto& t=triangles[i];
            double x0=std::min({t[0].x,t[1].x,t[2].x}), x1=std::max({t[0].x,t[1].x,t[2].x});
            double y0=std::min({t[0].y,t[1].y,t[2].y}), y1=std::max({t[0].y,t[1].y,t[2].y});
            // Barycentric acceptance tolerates -1e-8; pad each box accordingly.
            const double pad=1e-7*std::max(x1-x0,y1-y0)+1e-12*extent;
            const int cx0=cellX(x0-pad), cx1=cellX(x1+pad), cy0=cellY(y0-pad), cy1=cellY(y1+pad);
            for (int cy=cy0;cy<=cy1;++cy) for (int cx=cx0;cx<=cx1;++cx) buckets_[cy*cells_+cx].push_back(i);
        }
    }
    const std::vector<int>& candidates(const Point& p) const {
        static const std::vector<int> none;
        return buckets_.empty() ? none : buckets_[cellY(p.y)*cells_+cellX(p.x)];
    }
private:
    int cellX(double x) const { return std::clamp(static_cast<int>(std::floor((x-minX_)/cellX_)),0,cells_-1); }
    int cellY(double y) const { return std::clamp(static_cast<int>(std::floor((y-minY_)/cellY_)),0,cells_-1); }
    double minX_=0.0, minY_=0.0, cellX_=1.0, cellY_=1.0;
    int cells_=0;
    std::vector<std::vector<int>> buckets_;
};

// Consistently orient region faces by propagation across shared edges, so
// source meshes with mixed windings are not misread as folded.
bool orientFaces(const GuiModel& model,const std::vector<int>& faces,std::vector<Triangle>* oriented) {
    const auto& elements=model.elements();
    oriented->clear();
    std::map<Edge,std::vector<int>> local;
    for (std::size_t i=0;i<faces.size();++i) {
        const auto& ids=elements[faces[i]].subnodeIds;
        oriented->push_back({ids[0],ids[1],ids[2]});
        for (int k=0;k<3;++k) local[edge(ids[k],ids[(k+1)%3])].push_back(static_cast<int>(i));
    }
    auto hasDirected=[](const Triangle& t,int a,int b) {
        for (int k=0;k<3;++k) if (t[k]==a && t[(k+1)%3]==b) return true;
        return false;
    };
    std::vector<bool> visited(faces.size(),false);
    for (std::size_t seed=0;seed<faces.size();++seed) {
        if (visited[seed]) continue;
        visited[seed]=true;
        std::vector<int> stack{static_cast<int>(seed)};
        while (!stack.empty()) {
            const int current=stack.back(); stack.pop_back();
            const Triangle t=(*oriented)[current];
            for (int k=0;k<3;++k) {
                const int a=t[k], b=t[(k+1)%3];
                for (int other:local.at(edge(a,b))) {
                    if (other==current) continue;
                    auto& o=(*oriented)[other];
                    if (!visited[other]) {
                        if (hasDirected(o,a,b)) std::swap(o[1],o[2]);
                        visited[other]=true; stack.push_back(other);
                    } else if (hasDirected(o,a,b)) {
                        return false;
                    }
                }
            }
        }
    }
    return true;
}

// A fold is an interior edge across which the oriented surface turns by more
// than 90 degrees, or any numerically degenerate face.
template <class Coord>
bool regionFolded(const std::vector<Triangle>& oriented,Coord coord) {
    std::map<Edge,std::vector<Vector3>> normals;
    for (const auto& t:oriented) {
        const Vector3 a=coord(t[0]), b=coord(t[1]), c=coord(t[2]);
        Vector3 n=(b-a).cross(c-a);
        const double scale=(b-a).squaredNorm()+(c-b).squaredNorm()+(a-c).squaredNorm();
        const double length=n.norm();
        if (!std::isfinite(length) || !(length>1e-12*scale)) return true;
        n/=length;
        for (int k=0;k<3;++k) normals[edge(t[k],t[(k+1)%3])].push_back(n);
    }
    for (const auto& [e,ns]:normals) if (ns.size()==2 && ns[0].dot(ns[1])<0.0) return true;
    return false;
}

// Boundary loops of a face set; false for branched boundaries (diagnosed later).
bool boundaryLoops(const GuiModel& model,const std::vector<int>& faces,std::vector<std::vector<int>>* loops) {
    std::map<Edge,int> incidence;
    for (int f:faces) {
        const auto& ids=model.elements()[f].subnodeIds;
        for (int k=0;k<3;++k) ++incidence[edge(ids[k],ids[(k+1)%3])];
    }
    std::map<int,std::vector<int>> adjacent;
    for (const auto& [e,count]:incidence) if (count==1) {
        adjacent[e.first].push_back(e.second); adjacent[e.second].push_back(e.first);
    }
    for (const auto& [id,next]:adjacent) if (next.size()!=2) return false;
    std::set<int> visited;
    for (const auto& [start,unused]:adjacent) {
        if (visited.contains(start)) continue;
        std::vector<int> loop;
        int previous=-1, current=start;
        do {
            if (loop.size()>adjacent.size()) return false;
            loop.push_back(current); visited.insert(current);
            const auto& next=adjacent.at(current);
            const int destination=next[0]==previous?next[1]:next[0];
            previous=current; current=destination;
        } while (current!=start);
        loops->push_back(std::move(loop));
    }
    return true;
}

// Cut a two-loop region into two disks with two vertex-disjoint shortest
// interior edge paths between the loops. The cut edges stay fixed afterwards.
template <class Coord>
bool splitAnnulus(const GuiModel& model,const std::vector<int>& faces,
                  const std::vector<std::vector<int>>& loops,Coord coord,
                  std::vector<std::vector<int>>* parts,QString* reason) {
    const auto& elements=model.elements();
    std::map<Edge,std::vector<int>> edgeFaces;
    for (std::size_t i=0;i<faces.size();++i) {
        const auto& ids=elements[faces[i]].subnodeIds;
        for (int k=0;k<3;++k) edgeFaces[edge(ids[k],ids[(k+1)%3])].push_back(static_cast<int>(i));
    }
    std::map<int,std::vector<std::pair<int,double>>> graph;
    for (const auto& [e,fs]:edgeFaces) if (fs.size()==2) {
        const double length=(coord(e.first)-coord(e.second)).norm();
        graph[e.first].push_back({e.second,length}); graph[e.second].push_back({e.first,length});
    }
    std::map<int,int> loopOf;
    for (int l=0;l<2;++l) for (int id:loops[l]) loopOf[id]=l;
    auto shortest=[&](const std::vector<int>& sources,const std::set<int>& banned,std::vector<int>* path) {
        std::map<int,double> dist; std::map<int,int> parent;
        using Item=std::pair<double,int>;
        std::priority_queue<Item,std::vector<Item>,std::greater<Item>> queue;
        for (int s:sources) if (!banned.contains(s)) { dist[s]=0.0; parent[s]=-1; queue.push({0.0,s}); }
        while (!queue.empty()) {
            const auto [d,u]=queue.top(); queue.pop();
            if (d>dist[u]) continue;
            const auto lu=loopOf.find(u);
            if (lu!=loopOf.end() && lu->second==1) {
                path->clear();
                for (int v=u;v!=-1;v=parent[v]) path->push_back(v);
                std::reverse(path->begin(),path->end());
                return true;
            }
            const auto g=graph.find(u);
            if (g==graph.end()) continue;
            for (const auto& [v,w]:g->second) {
                if (banned.contains(v)) continue;
                const auto lv=loopOf.find(v);
                if (lv!=loopOf.end() && lv->second==0) continue;
                const double next=d+w;
                const auto known=dist.find(v);
                if (known==dist.end() || next<known->second) { dist[v]=next; parent[v]=u; queue.push({next,v}); }
            }
        }
        return false;
    };
    std::vector<int> first,second;
    if (!shortest(loops[0],{},&first)) {
        *reason=QStringLiteral("环形区域的两条边界环之间没有内部连通路径"); return false;
    }
    const std::set<int> banned(first.begin(),first.end());
    // Start the second cut roughly opposite the first along the outer loop.
    const auto& a=loops[0];
    const std::size_t start=std::find(a.begin(),a.end(),first.front())-a.begin();
    std::vector<double> arc(a.size(),0.0);
    for (std::size_t i=1;i<a.size();++i)
        arc[i]=arc[i-1]+(coord(a[(start+i)%a.size()])-coord(a[(start+i-1)%a.size()])).norm();
    const double perimeter=arc.back()+(coord(a[start])-coord(a[(start+a.size()-1)%a.size()])).norm();
    int opposite=-1; double best=std::numeric_limits<double>::infinity();
    for (std::size_t i=0;i<a.size();++i) {
        const int id=a[(start+i)%a.size()];
        if (!banned.contains(id) && std::abs(arc[i]-.5*perimeter)<best) { best=std::abs(arc[i]-.5*perimeter); opposite=id; }
    }
    bool found=opposite>0 && shortest({opposite},banned,&second);
    if (!found) found=shortest(a,banned,&second);
    if (!found) { *reason=QStringLiteral("环形区域无法找到两条不相交的切割路径"); return false; }
    std::set<Edge> cuts;
    for (const auto* path:{&first,&second})
        for (std::size_t i=1;i<path->size();++i) cuts.insert(edge((*path)[i-1],(*path)[i]));
    std::vector<int> component(faces.size(),-1);
    int components=0;
    for (std::size_t seed=0;seed<faces.size();++seed) {
        if (component[seed]>=0) continue;
        component[seed]=components;
        std::vector<int> stack{static_cast<int>(seed)};
        while (!stack.empty()) {
            const int current=stack.back(); stack.pop_back();
            const auto& ids=elements[faces[current]].subnodeIds;
            for (int k=0;k<3;++k) {
                const Edge e=edge(ids[k],ids[(k+1)%3]);
                if (cuts.contains(e)) continue;
                for (int other:edgeFaces.at(e)) if (component[other]<0) { component[other]=components; stack.push_back(other); }
            }
        }
        ++components;
    }
    if (components!=2) { *reason=QStringLiteral("环形区域切割后未分成两块"); return false; }
    parts->assign(2,{});
    for (std::size_t i=0;i<faces.size();++i) (*parts)[component[i]].push_back(faces[i]);
    return true;
}

// Least-squares conformal map (Levy et al. 2002) with a free boundary and two
// pinned boundary vertices. Nearly isometric on developable or mildly curved
// surfaces; validity is not guaranteed, so buildRegion re-checks the chart.
template <class Coord>
bool conformalChart(const std::vector<Triangle>& oriented,const std::vector<int>& boundary,
                    const std::set<int>& nodes,Coord coord,std::map<int,Point>* uv,QString* reason) {
    const int pinA=boundary.front();
    int pinB=boundary.front(); double farthest=0.0;
    for (int id:boundary) {
        const double d=(coord(id)-coord(pinA)).norm();
        if (d>farthest) { farthest=d; pinB=id; }
    }
    if (!(farthest>0.0)) { *reason=QStringLiteral("保角参数化失败：边界退化"); return false; }
    const std::map<int,Point> pinned{{pinA,{0.0,0.0}},{pinB,{farthest,0.0}}};
    std::map<int,int> columns;
    for (int id:nodes) if (!pinned.contains(id)) columns.emplace(id,static_cast<int>(columns.size()));
    const int unknowns=2*static_cast<int>(columns.size());
    std::vector<Eigen::Triplet<double>> entries;
    std::vector<double> rhs;
    int row=0;
    for (const auto& t:oriented) {
        const Vector3 p1=coord(t[0]), e1=coord(t[1])-p1, e2=coord(t[2])-p1;
        const double l1=e1.norm();
        const Vector3 normal=e1.cross(e2);
        if (!(l1>0.0) || !(normal.norm()>0.0)) { *reason=QStringLiteral("保角参数化失败：源三角形退化"); return false; }
        const Vector3 x=e1/l1, y=normal.normalized().cross(x);
        const std::array<double,3> px={0.0,l1,e2.dot(x)}, py={0.0,0.0,e2.dot(y)};
        const double twiceArea=px[1]*py[2]-px[2]*py[1];
        if (!(twiceArea>0.0)) { *reason=QStringLiteral("保角参数化失败：源三角形退化"); return false; }
        const double weight=1.0/std::sqrt(twiceArea);
        double rhsReal=0.0, rhsImag=0.0;
        for (int j=0;j<3;++j) {
            // W_j = (x_{j+2}-x_{j+1}) + i(y_{j+2}-y_{j+1}); residual sum_j W_j (u_j + i v_j).
            const double a=(px[(j+2)%3]-px[(j+1)%3])*weight, b=(py[(j+2)%3]-py[(j+1)%3])*weight;
            const auto pin=pinned.find(t[j]);
            if (pin!=pinned.end()) {
                rhsReal-=a*pin->second.x-b*pin->second.y;
                rhsImag-=b*pin->second.x+a*pin->second.y;
                continue;
            }
            const int c=2*columns.at(t[j]);
            entries.emplace_back(row,c,a); entries.emplace_back(row,c+1,-b);
            entries.emplace_back(row+1,c,b); entries.emplace_back(row+1,c+1,a);
        }
        rhs.push_back(rhsReal); rhs.push_back(rhsImag);
        row+=2;
    }
    for (const auto& [id,p]:pinned) (*uv)[id]=p;
    if (unknowns==0) return true;
    Eigen::SparseMatrix<double> a(row,unknowns);
    a.setFromTriplets(entries.begin(),entries.end());
    const Eigen::VectorXd b=Eigen::Map<const Eigen::VectorXd>(rhs.data(),static_cast<Eigen::Index>(rhs.size()));
    const Eigen::SparseMatrix<double> normalMatrix=(a.transpose()*a).pruned();
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
    solver.compute(normalMatrix);
    if (solver.info()!=Eigen::Success) { *reason=QStringLiteral("保角参数化失败：线性系统奇异"); return false; }
    const Eigen::VectorXd solution=solver.solve(a.transpose()*b);
    if (solver.info()!=Eigen::Success || !solution.allFinite()) { *reason=QStringLiteral("保角参数化失败：求解失败"); return false; }
    for (const auto& [id,column]:columns) (*uv)[id]={solution(2*column),solution(2*column+1)};
    return true;
}

// Floater mean-value parameterization with the boundary on a circle of equal
// perimeter. Positive weights and a convex boundary give a bijective chart for
// any unfolded disk triangulation, including steep or wrapped surfaces, at the
// cost of more distortion than the conformal chart.
template <class Coord>
bool convexChart(const std::vector<Triangle>& oriented,const std::vector<int>& boundary,
                    const std::set<int>& nodes,Coord coord,std::map<int,Point>* uv,QString* reason) {
    std::vector<double> lengths(boundary.size());
    double perimeter=0.0;
    for (std::size_t i=0;i<boundary.size();++i) {
        lengths[i]=(coord(boundary[(i+1)%boundary.size()])-coord(boundary[i])).norm();
        if (!(lengths[i]>0.0) || !std::isfinite(lengths[i])) { *reason=QStringLiteral("凸参数化失败：边界边长度为零"); return false; }
        perimeter+=lengths[i];
    }
    const double radius=perimeter/(2.0*kPi);
    double walked=0.0;
    for (std::size_t i=0;i<boundary.size();++i) {
        const double angle=2.0*kPi*walked/perimeter;
        (*uv)[boundary[i]]={radius*std::cos(angle),radius*std::sin(angle)};
        walked+=lengths[i];
    }
    const std::set<int> onBoundary(boundary.begin(),boundary.end());
    std::map<int,int> rows;
    for (int id:nodes) if (!onBoundary.contains(id)) rows.emplace(id,static_cast<int>(rows.size()));
    if (rows.empty()) return true;
    std::map<std::pair<int,int>,double> weights;
    for (const auto& t:oriented) for (int k=0;k<3;++k) {
        const int i=t[k], j=t[(k+1)%3], l=t[(k+2)%3];
        const Vector3 e1=coord(j)-coord(i), e2=coord(l)-coord(i);
        const double n1=e1.norm(), n2=e2.norm();
        const double alpha=n1>0.0 && n2>0.0 ? std::acos(std::clamp(e1.dot(e2)/(n1*n2),-1.0,1.0)) : 0.0;
        if (!(alpha>1e-12) || !(alpha<kPi-1e-12)) { *reason=QStringLiteral("凸参数化失败：源三角形退化"); return false; }
        const double half=std::tan(.5*alpha);
        weights[{i,j}]+=half/n1; weights[{i,l}]+=half/n2;
    }
    const int size=static_cast<int>(rows.size());
    std::vector<Eigen::Triplet<double>> entries;
    Eigen::MatrixXd rhs=Eigen::MatrixXd::Zero(size,2);
    for (const auto& [key,w]:weights) {
        const auto row=rows.find(key.first);
        if (row==rows.end()) continue;
        entries.emplace_back(row->second,row->second,w);
        const auto column=rows.find(key.second);
        if (column!=rows.end()) entries.emplace_back(row->second,column->second,-w);
        else { const Point& p=uv->at(key.second); rhs(row->second,0)+=w*p.x; rhs(row->second,1)+=w*p.y; }
    }
    Eigen::SparseMatrix<double> matrix(size,size);
    matrix.setFromTriplets(entries.begin(),entries.end());
    Eigen::SparseLU<Eigen::SparseMatrix<double>> solver;
    solver.compute(matrix);
    if (solver.info()!=Eigen::Success) { *reason=QStringLiteral("凸参数化失败：线性系统奇异"); return false; }
    const Eigen::MatrixXd solution=solver.solve(rhs);
    if (solver.info()!=Eigen::Success || !solution.allFinite()
        || (matrix*solution-rhs).norm()>1e-9*std::max(1.0,rhs.norm())) {
        *reason=QStringLiteral("凸参数化失败：残差检查未通过"); return false;
    }
    for (const auto& [id,row]:rows) (*uv)[id]={solution(row,0),solution(row,1)};
    return true;
}

// Uniform positive edge weights avoid cotangent weights becoming negative on
// the very inverted/sliver triangles this recovery is intended to replace.
// This constructs a new initial surface, never an accepted equilibrium state.
bool recoverFreeInterior(const GuiModel& model,const std::vector<int>& faces,
                         const std::unordered_map<int,std::vector<int>>& nodeElements,
                         const RegionMesh& region,std::set<int>* protectedNodes,
                         std::map<int,Vector3>* recovered,QString* reason) {
    const std::set<int> regionFaces(faces.begin(),faces.end());
    // A region node used by any element outside the region is attached.
    for (int id:region.nodes) {
        const auto found=nodeElements.find(id);
        if (found==nodeElements.end()) continue;
        for (int f:found->second) if (!regionFaces.contains(f)) { protectedNodes->insert(id); break; }
    }
    std::set<int> fixed=*protectedNodes;
    fixed.insert(region.boundary.begin(),region.boundary.end());
    std::map<int,std::set<int>> neighbors;
    for (int f:faces) {
        const auto& ids=model.elements()[f].subnodeIds;
        for (int i=0;i<3;++i) {
            neighbors[ids[i]].insert(ids[(i+1)%3]);
            neighbors[ids[(i+1)%3]].insert(ids[i]);
        }
    }
    std::map<int,int> rows;
    for (int id:region.nodes) if (!fixed.contains(id)) rows.emplace(id,static_cast<int>(rows.size()));
    if (rows.empty()) { *reason=QStringLiteral("没有可重建的自由内点"); return false; }
    const Vector3 origin=model.findSubnode(region.boundary.front())->preciseLocalCoord;
    const int size=static_cast<int>(rows.size());
    Eigen::SparseMatrix<double> laplacian(size,size);
    std::vector<Eigen::Triplet<double>> entries;
    Eigen::MatrixXd rhs=Eigen::MatrixXd::Zero(size,3);
    for (const auto& [id,row]:rows) {
        const auto& adjacent=neighbors.at(id);
        entries.emplace_back(row,row,static_cast<double>(adjacent.size()));
        for (int other:adjacent) {
            const auto found=rows.find(other);
            if (found!=rows.end()) entries.emplace_back(row,found->second,-1.0);
            else rhs.row(row)+=(model.findSubnode(other)->preciseLocalCoord-origin).transpose();
        }
    }
    laplacian.setFromTriplets(entries.begin(),entries.end());
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
    solver.compute(laplacian);
    if (solver.info()!=Eigen::Success || (solver.vectorD().array()<=0.0).any()) {
        *reason=QStringLiteral("内点重建在固定边界下无稳定解"); return false;
    }
    const Eigen::MatrixXd solution=solver.solve(rhs);
    if (solver.info()!=Eigen::Success || !solution.allFinite()
        || (laplacian*solution-rhs).norm()>1e-10*std::max(1.0,rhs.norm())) {
        *reason=QStringLiteral("内点重建未通过线性残差检查"); return false;
    }
    for (const auto& [id,row]:rows) (*recovered)[id]=origin+solution.row(row).transpose();
    return true;
}

double regionSpacing(const MembraneRemeshingOptions& options,const GuiModel& model,
                     const std::vector<int>& faces,std::vector<double> lengths) {
    if (options.targetSpacing>0.0) return options.targetSpacing;
    std::vector<double> desired;
    for (int f:faces) {
        const auto found=options.elementSpacing.find(model.elements()[f].id);
        if (found!=options.elementSpacing.end() && found->second>0.0 && std::isfinite(found->second))
            desired.push_back(found->second);
    }
    if (!desired.empty()) {
        std::sort(desired.begin(),desired.end());
        return desired[desired.size()/2];
    }
    std::sort(lengths.begin(),lengths.end());
    double spacing=lengths[lengths.size()/2];
    // Keep a region's own size, but never let repeated passes drift far from
    // the caller's reference discretization.
    if (options.referenceSpacing>0.0)
        spacing=std::clamp(spacing,.5*options.referenceSpacing,2.0*options.referenceSpacing);
    return spacing;
}

bool buildRegion(const GuiModel& model, const std::vector<int>& faces,
                 const std::map<Edge,std::vector<int>>& allEdges,
                 const std::set<Edge>& structuralEdges, const std::set<int>& protectedNodes,
                 const MembraneRemeshingOptions& options, IMembraneMesher& mesher, ChartKind chart,
                 RegionMesh* out, QString* reason, RegionFailure* failure,
                 double surfaceToleranceSpacing = 0.0,
                 const std::map<int,Vector3>* recoveredCoords = nullptr) {
    *failure=RegionFailure::Other;
    const auto& elements=model.elements();
    std::map<Edge,int> incidence;
    Vector3 normal=Vector3::Zero(), origin=Vector3::Zero();
    double oldMinimum=1.0, surfaceArea=0.0;
    auto coord=[&](int id) -> Vector3 {
        if (recoveredCoords) {
            const auto found=recoveredCoords->find(id);
            if (found!=recoveredCoords->end()) return found->second;
        }
        return model.findSubnode(id)->preciseLocalCoord;
    };
    for (int f:faces) for (int id:elements[f].subnodeIds) {
        if (!model.findSubnode(id) || !coord(id).allFinite()) {
            *reason=QStringLiteral("源节点缺失或坐标非有限"); return false;
        }
        out->nodes.insert(id);
    }
    std::vector<Triangle> oriented;
    if (!orientFaces(model,faces,&oriented)) { *reason=QStringLiteral("膜区域不可定向"); return false; }
    for (const auto& ids:oriented) {
        const Vector3 n=(coord(ids[1])-coord(ids[0])).cross(coord(ids[2])-coord(ids[0]));
        normal+=n; surfaceArea+=n.norm();
        oldMinimum=std::min(oldMinimum,quality(coord(ids[0]),coord(ids[1]),coord(ids[2])));
        for (int i=0;i<3;++i) ++incidence[edge(ids[i],ids[(i+1)%3])];
    }
    std::map<int,std::vector<int>> adjacent;
    for (const auto& [e,count]:incidence) {
        if (count>2 || allEdges.at(e).size()>2) {
            *reason=QStringLiteral("非流形膜边"); return false;
        }
        if (count==2 && structuralEdges.contains(e)) {
            *reason=QStringLiteral("区域内部结构边未把区域分开"); return false;
        }
        if (count==1) { adjacent[e.first].push_back(e.second); adjacent[e.second].push_back(e.first); }
    }
    if (adjacent.size()<3) { *reason=QStringLiteral("封闭区域没有可展开的边界"); return false; }
    for (const auto& [id,neighbors]:adjacent) {
        if (neighbors.size()!=2) { *reason=QStringLiteral("区域边界分叉"); return false; }
    }
    int previous=-1, current=adjacent.begin()->first;
    const int first=current;
    do {
        if (out->boundary.size()>adjacent.size()) { *reason=QStringLiteral("边界环无效"); return false; }
        out->boundary.push_back(current);
        const auto& next=adjacent.at(current);
        const int destination=next[0]==previous?next[1]:next[0];
        previous=current; current=destination;
    } while (current!=first);
    if (out->boundary.size()!=adjacent.size()) {
        *reason=QStringLiteral("区域含孔洞或多条边界环"); return false;
    }
    for (int id:out->nodes) origin+=coord(id);
    origin/=static_cast<double>(out->nodes.size());
    double scale=0.0;
    for (int id:out->nodes) scale=std::max(scale,(coord(id)-origin).norm());
    if (!(scale>0.0) || (chart==ChartKind::Projection && normal.norm()<1e-12*scale*scale)) {
        *reason=QStringLiteral("当前曲面退化"); return false;
    }
    std::vector<double> lengths;
    for (const auto& [e,count]:incidence) lengths.push_back((coord(e.first)-coord(e.second)).norm());
    const double spacing=regionSpacing(options,model,faces,lengths);
    out->targetSpacing=spacing;
    std::map<int,Point> uv;
    if (chart==ChartKind::Projection) {
        normal.normalize();
        const Vector3 u=normal.unitOrthogonal(), v=normal.cross(u);
        for (int id:out->nodes) { const Vector3 d=coord(id)-origin; uv[id]=Point{d.dot(u),d.dot(v)}; }
    } else {
        const bool charted=chart==ChartKind::Conformal
            ? conformalChart(oriented,out->boundary,out->nodes,coord,&uv,reason)
            : convexChart(oriented,out->boundary,out->nodes,coord,&uv,reason);
        if (!charted) { *failure=RegionFailure::ChartFolded; return false; }
        double signedArea=0.0;
        for (const auto& t:oriented) signedArea+=cross(uv.at(t[0]),uv.at(t[1]),uv.at(t[2]));
        if (signedArea<0.0) for (auto& [id,p]:uv) p.y=-p.y;
        out->intrinsicChart=true;
        out->conformalChart=chart==ChartKind::Conformal;
    }
    double area=0.0;
    for (std::size_t i=0;i<out->boundary.size();++i) {
        const auto& a=uv.at(out->boundary[i]); const auto& b=uv.at(out->boundary[(i+1)%out->boundary.size()]);
        area+=a.x*b.y-a.y*b.x;
    }
    if (area<0.0) { std::reverse(out->boundary.begin(),out->boundary.end()); area=-area; }
    const double areaTolerance=scale*scale*1e-12;
    // A simple boundary and positive triangle Jacobians form a valid single-valued chart.
    for (std::size_t i=0;i<out->boundary.size();++i) {
        const std::size_t ni=(i+1)%out->boundary.size();
        for (std::size_t j=i+1;j<out->boundary.size();++j) {
            const std::size_t nj=(j+1)%out->boundary.size();
            if (j==ni || nj==i) continue;
            const auto& a=uv.at(out->boundary[i]); const auto& b=uv.at(out->boundary[ni]);
            const auto& c=uv.at(out->boundary[j]); const auto& d=uv.at(out->boundary[nj]);
            if (cross(a,b,c)*cross(a,b,d)<=0.0 && cross(c,d,a)*cross(c,d,b)<=0.0
                && std::max(std::min(a.x,b.x),std::min(c.x,d.x))<=std::min(std::max(a.x,b.x),std::max(c.x,d.x))
                && std::max(std::min(a.y,b.y),std::min(c.y,d.y))<=std::min(std::max(a.y,b.y),std::max(c.y,d.y))) {
                *reason=QStringLiteral("投影边界自交"); *failure=RegionFailure::ChartCrossing; return false;
            }
        }
    }
    double sourceArea=0.0;
    std::vector<std::array<Point,3>> chartTriangles;
    for (const auto& ids:oriented) {
        const double determinant=cross(uv.at(ids[0]),uv.at(ids[1]),uv.at(ids[2]));
        if (!(determinant>areaTolerance)) {
            *reason=QStringLiteral("源网格参数域翻折或退化"); *failure=RegionFailure::ChartFolded; return false;
        }
        sourceArea+=determinant;
        chartTriangles.push_back({uv.at(ids[0]),uv.at(ids[1]),uv.at(ids[2])});
    }
    if (std::abs(sourceArea-area)>std::max(areaTolerance,area*1e-8)) {
        *reason=QStringLiteral("源三角形未恰好覆盖参数域"); *failure=RegionFailure::ChartCoverage; return false;
    }
    const ChartLocator locator(chartTriangles);
    auto interpolate=[&](const Point& p,Vector3* position,MembraneNodeInterpolation* source,int* face) {
        for (int local:locator.candidates(p)) {
            const auto& ids=oriented[local];
            const auto& a=chartTriangles[local][0]; const auto& b=chartTriangles[local][1]; const auto& c=chartTriangles[local][2];
            const double determinant=cross(a,b,c);
            std::array<double,3> w={cross(p,b,c)/determinant,cross(a,p,c)/determinant,cross(a,b,p)/determinant};
            if (*std::min_element(w.begin(),w.end()) < -1e-8) continue;
            for (double& value:w) value=std::max(0.0,value);
            const double sum=w[0]+w[1]+w[2]; for (double& value:w) value/=sum;
            *position=w[0]*coord(ids[0])+w[1]*coord(ids[1])+w[2]*coord(ids[2]);
            if (source) *source={{ids[0],ids[1],ids[2]},w};
            if (face) *face=elements[faces[local]].id;
            return true;
        }
        return false;
    };
    std::map<int,Vector3> materialDirections;
    for (int f:faces) if (isOrthotropicMembraneElement(elements[f])) {
        Vector3 direction;
        // Even during free-node recovery the angle belongs to the original
        // input triangle, not the recovered chart's differently oriented edges.
        if (!sourceMaterialDirection(model,elements[f],&direction)) {
            *reason=QStringLiteral("源膜材料方向无法恢复"); return false;
        }
        materialDirections.emplace(elements[f].id,direction);
    }
    MembraneMesherInput input;
    input.parametricSurfaceExpressions={"u","v","0"};
    // The mesher works in chart units; an intrinsic chart rescales area.
    const double chartScale=chart==ChartKind::Projection || !(surfaceArea>0.0) ? 1.0 : std::sqrt(sourceArea/surfaceArea);
    input.targetSpacing=spacing*chartScale;
    const double surfaceTolerance=options.maxSurfaceDeviationRatio
        *(surfaceToleranceSpacing>0.0?surfaceToleranceSpacing:spacing);
    std::set<int> boundaryIds(out->boundary.begin(),out->boundary.end());
    std::vector<int> retained=out->boundary;
    for (int id:out->boundary) input.boundary.push_back(uv.at(id));
    for (int id:out->nodes) if (protectedNodes.contains(id) && !boundaryIds.contains(id)) {
        retained.push_back(id); input.interiorHints.push_back(uv.at(id));
    }
    MembraneMesherOutput generated;
    if (!mesher.build(input,&generated,reason)) return false;
    if (generated.triangles.empty() || generated.vertices.empty()) { *reason=QStringLiteral("网格器返回空区域"); return false; }
    out->positions.resize(generated.vertices.size());
    out->interpolation.resize(generated.vertices.size());
    out->retainedIds.assign(generated.vertices.size(),0);
    const double matchTolerance2=scale*scale*1e-16, matchTolerance=std::sqrt(matchTolerance2);
    std::vector<int> byX(generated.vertices.size());
    std::iota(byX.begin(),byX.end(),0);
    std::sort(byX.begin(),byX.end(),[&](int a,int b){return generated.vertices[a].x<generated.vertices[b].x;});
    for (int id:retained) {
        const Point p=uv.at(id);
        int nearest=-1; double best=matchTolerance2;
        auto it=std::lower_bound(byX.begin(),byX.end(),p.x-matchTolerance,
            [&](int j,double x){return generated.vertices[j].x<x;});
        for (;it!=byX.end() && generated.vertices[*it].x<=p.x+matchTolerance;++it) {
            const double d=distance2(p,generated.vertices[*it]);
            if (d<best || (d==best && *it>nearest)) { best=d; nearest=*it; }
        }
        if (nearest<0 || out->retainedIds[nearest]!=0) { *reason=QStringLiteral("网格器移动或遗漏了受保护节点"); return false; }
        out->retainedIds[nearest]=id;
    }
    for (std::size_t j=0;j<generated.vertices.size();++j) {
        if (!interpolate(generated.vertices[j],&out->positions[j],&out->interpolation[j],nullptr)) {
            *reason=QStringLiteral("生成点位于当前曲面之外"); return false;
        }
        if (out->retainedIds[j]) out->positions[j]=coord(out->retainedIds[j]);
    }
    std::map<Edge,int> newEdges;
    double newArea=0.0, newMinimum=1.0;
    for (auto t:generated.triangles) {
        if (*std::min_element(t.begin(),t.end())<0 || *std::max_element(t.begin(),t.end())>=static_cast<int>(generated.vertices.size())) {
            *reason=QStringLiteral("网格器返回无效连接"); return false;
        }
        double determinant=cross(generated.vertices[t[0]],generated.vertices[t[1]],generated.vertices[t[2]]);
        if (determinant<0.0) { std::swap(t[1],t[2]); determinant=-determinant; }
        if (!(determinant>areaTolerance)) { *reason=QStringLiteral("新网格含退化三角形"); return false; }
        newArea+=determinant;
        const double q=quality(out->positions[t[0]],out->positions[t[1]],out->positions[t[2]]);
        newMinimum=std::min(newMinimum,q);
        int sourceFace=0;
        // Check both edge midpoints and centroid against the source PL surface;
        // new vertices are exactly on that surface (the recovered initial
        // surface only when the original chart could not be used).
        for (int sample=0;sample<4;++sample) {
            const std::array<double,3> w=sample==3?std::array<double,3>{1./3,1./3,1./3}
                :sample==0?std::array<double,3>{.5,.5,0}:sample==1?std::array<double,3>{0,.5,.5}
                :std::array<double,3>{.5,0,.5};
            Point p{}; Vector3 actual=Vector3::Zero(),expected;
            for (int k=0;k<3;++k) { p.x+=w[k]*generated.vertices[t[k]].x; p.y+=w[k]*generated.vertices[t[k]].y; actual+=w[k]*out->positions[t[k]]; }
            if (!interpolate(p,&expected,nullptr,&sourceFace) || (actual-expected).norm()>surfaceTolerance) {
                *reason=QStringLiteral("新网格超出当前曲面插值容差"); *failure=RegionFailure::SurfaceTolerance; return false;
            }
        }
        double materialAngle=0.0;
        const auto direction=materialDirections.find(sourceFace);
        if (direction!=materialDirections.end()
            && !materialAngleInNewFrame(direction->second,out->positions[t[0]],
                                       out->positions[t[1]],out->positions[t[2]],&materialAngle)) {
            *reason=QStringLiteral("源膜材料方向无法传递到新单元"); return false;
        }
        for (int k=0;k<3;++k) ++newEdges[edge(t[k],t[(k+1)%3])];
        out->triangles.push_back(t); out->triangleSources.push_back(sourceFace);
        out->materialAngles.push_back(materialAngle);
    }
    std::set<Edge> expectedBoundary,actualBoundary;
    for (std::size_t i=0;i<out->boundary.size();++i) expectedBoundary.insert(edge(out->boundary[i],out->boundary[(i+1)%out->boundary.size()]));
    for (const auto& [e,count]:newEdges) {
        if (count>2) { *reason=QStringLiteral("新网格非流形"); return false; }
        if (count==1) {
            if (!out->retainedIds[e.first] || !out->retainedIds[e.second]) { *reason=QStringLiteral("网格器插入或移动了边界节点"); return false; }
            actualBoundary.insert(edge(out->retainedIds[e.first],out->retainedIds[e.second]));
        }
    }
    if (actualBoundary!=expectedBoundary || std::abs(newArea-area)>std::max(areaTolerance,area*1e-8)) {
        *reason=QStringLiteral("新网格改变了边界边或覆盖范围"); return false;
    }
    if (newMinimum<std::max(options.minimumQuality,oldMinimum*.8)) {
        *reason=QStringLiteral("新网格未达到几何质量下限"); return false;
    }
    out->faces=faces;
    out->newMinimumQuality=newMinimum;
    *failure=RegionFailure::None;
    return true;
}
} // namespace

MembraneRemeshingResult MembraneRemeshingService::remesh(
    const GuiModel& model,const MembraneRemeshingOptions& options,IMembraneMesher* suppliedMesher) {
    MembraneRemeshingResult result; result.model=model;
    if (!std::isfinite(options.targetSpacing) || options.targetSpacing<0.0
        || !std::isfinite(options.referenceSpacing) || options.referenceSpacing<0.0
        || !std::isfinite(options.maxSurfaceDeviationRatio) || options.maxSurfaceDeviationRatio<0.0
        || !std::isfinite(options.minimumQuality) || options.minimumQuality<0.0 || options.minimumQuality>1.0
        || !std::isfinite(options.qualityTrigger) || options.qualityTrigger<0.0) {
        result.diagnostics.append(QStringLiteral("重划参数无效。")); return result;
    }
    std::set<int> protectedNodes,excludedFaces;
    std::set<Edge> structuralEdges;
    std::map<Edge,std::vector<int>> edgeFaces;
    std::unordered_map<int,std::vector<int>> nodeElements;
    const auto& elements=model.elements();
    int retainedUnsupportedMaterial=0;
    for (std::size_t f=0;f<elements.size();++f) {
        const auto& e=elements[f];
        for (int id:e.subnodeIds) nodeElements[id].push_back(static_cast<int>(f));
        if (isMembraneElement(e) && e.subnodeIds.size()==3) {
            for (int k=0;k<3;++k) edgeFaces[edge(e.subnodeIds[k],e.subnodeIds[(k+1)%3])].push_back(static_cast<int>(f));
            if (e.analysisType!=0) protectedNodes.insert(e.subnodeIds.begin(),e.subnodeIds.end());
            const QString material=e.membraneMaterialModel.trimmed();
            if (e.analysisType==0 && !material.isEmpty()
                && material.compare(QStringLiteral("isotropic"),Qt::CaseInsensitive)!=0
                && material.compare(QStringLiteral("orthotropic"),Qt::CaseInsensitive)!=0) {
                excludedFaces.insert(e.id);
                protectedNodes.insert(e.subnodeIds.begin(),e.subnodeIds.end());
                ++retainedUnsupportedMaterial;
            }
        } else {
            protectedNodes.insert(e.subnodeIds.begin(),e.subnodeIds.end());
            for (std::size_t k=1;k<e.subnodeIds.size();++k) structuralEdges.insert(edge(e.subnodeIds[k-1],e.subnodeIds[k]));
        }
    }
    if (retainedUnsupportedMaterial>0) result.diagnostics.append(
        QStringLiteral("保留 %1 片材料模型不受支持的 type0 膜。").arg(retainedUnsupportedMaterial));
    for (const auto& e:model.beamElements()) {
        protectedNodes.insert(e.startSubnodeId); protectedNodes.insert(e.endSubnodeId);
        structuralEdges.insert(edge(e.startSubnodeId,e.endSubnodeId));
    }
    for (const auto& e:model.superElements()) protectedNodes.insert(e.subnodeIds.begin(),e.subnodeIds.end());
    for (const auto& c:model.constraints()) protectedNodes.insert(c.subnodeIds.begin(),c.subnodeIds.end());
    for (const auto& l:model.loads()) {
        const auto* g=model.findLoadGroup(l.groupId);
        if (!g || !g->autoGenerated) protectedNodes.insert(l.targetSubnodeId);
    }
    for (const auto& l:model.surfaceLoads()) {
        protectedNodes.insert(l.targetSubnodeIds.begin(),l.targetSubnodeIds.end());
        protectedNodes.insert(l.projectedHullSubnodeIds.begin(),l.projectedHullSubnodeIds.end());
    }
    // These face-targeted loads need their own conservative transfer; retain them.
    for (const auto& l:model.inflationLoads()) excludedFaces.insert(l.targetMembraneElementIds.begin(),l.targetMembraneElementIds.end());
    for (const auto& l:model.lineLoads()) if (l.targetKind==LineLoadTargetKind::LineElement) excludedFaces.insert(l.targetElementId);
    for (const auto& l:model.temperatureLoads()) for (const auto& t:l.targets) if (t.kind==TemperatureLoadTargetKind::LineElement) excludedFaces.insert(t.elementId);
    for (const auto& n:model.generalizedNodes()) if (n.subnodes.size()!=1 || n.mass!=0.0f || n.density!=0.0 || n.rotationalDofsEnabled)
        for (const auto& s:n.subnodes) protectedNodes.insert(s.id);
    std::unordered_map<int,std::vector<int>> groupsByElement;
    for (const auto& g:model.elementGroups()) if (g.objectType.compare(QStringLiteral("beam"),Qt::CaseInsensitive)!=0)
        for (int id:g.memberIds) groupsByElement[id].push_back(g.id);
    std::vector<std::vector<int>> groups(elements.size());
    for (std::size_t f=0;f<elements.size();++f) {
        const auto found=groupsByElement.find(elements[f].id);
        if (found==groupsByElement.end()) continue;
        groups[f]=found->second;
        std::sort(groups[f].begin(),groups[f].end());
        groups[f].erase(std::unique(groups[f].begin(),groups[f].end()),groups[f].end());
    }
    std::vector<std::vector<int>> neighbors(elements.size());
    for (const auto& [e,fs]:edgeFaces) {
        if (fs.size()!=2 || structuralEdges.contains(e)) continue;
        const int a=fs[0],b=fs[1];
        if (sameMaterial(elements[a],elements[b]) && groups[a]==groups[b]) { neighbors[a].push_back(b); neighbors[b].push_back(a); }
    }
    auto eligible=[&](int f) { const auto& e=elements[f]; return isMembraneElement(e) && e.analysisType==0 && e.subnodeIds.size()==3 && !excludedFaces.contains(e.id); };
    std::unique_ptr<IMembraneMesher> ownedMesher;
    if (!suppliedMesher) { ownedMesher=createDefaultMembraneMesher(); suppliedMesher=ownedMesher.get(); }
    if (!suppliedMesher) { result.diagnostics.append(QStringLiteral("没有可用的膜网格划分器。")); return result; }
    auto current=[&](int id) { return model.findSubnode(id)->preciseLocalCoord; };
    auto label=[&](const std::vector<int>& faces) { return elements[faces.front()].id; };

    // Build one disk region; charts fall back projection -> intrinsic -> recovery.
    auto attempt=[&](const std::vector<int>& faces,RegionMesh* region,QString* reason) {
        MembraneRemeshingOptions localOptions=options;
        double originalSpacing=0.0;
        int refinement=0;
        bool built=false, attemptedRecovery=false;
        std::map<int,Vector3> recoveredCoords;
        std::set<int> recoveryProtected=protectedNodes;
        ChartKind chart=ChartKind::Projection;
        RegionFailure failure=RegionFailure::None;
        auto tryBuild=[&](ChartKind kind) {
            *region=RegionMesh{}; reason->clear();
            return buildRegion(model,faces,edgeFaces,structuralEdges,
                               recoveredCoords.empty()?protectedNodes:recoveryProtected,localOptions,
                               *suppliedMesher,kind,region,reason,&failure,originalSpacing,
                               recoveredCoords.empty()?nullptr:&recoveredCoords);
        };
        auto coordNow=[&](int id) {
            const auto found=recoveredCoords.find(id);
            return found!=recoveredCoords.end() ? found->second : current(id);
        };
        // An intrinsic parameterization would faithfully keep a fold, so it is
        // only used for unfolded surfaces whose projection is not single-valued.
        // Conformal first (least distortion), convex as the bijective fallback.
        // Returns whether the region is built after the attempt.
        auto tryIntrinsic=[&]() {
            std::vector<Triangle> oriented;
            if (!options.allowIntrinsicChart || !isChartFailure(failure)
                || !orientFaces(model,faces,&oriented) || regionFolded(oriented,coordNow)) return false;
            QString reasons=*reason;
            const RegionMesh projectionRegion=*region;
            const RegionFailure projectionFailure=failure;
            for (ChartKind kind:{ChartKind::Conformal,ChartKind::Convex}) {
                if (tryBuild(kind)) { chart=kind; return true; }
                if (!isChartFailure(failure)) {
                    // The chart itself is valid; later checks (e.g. surface
                    // tolerance) may still succeed after refinement on it.
                    chart=kind; return false;
                }
                reasons+=QStringLiteral("；")+*reason;
            }
            *reason=reasons;
            *region=projectionRegion;
            failure=projectionFailure;
            return false;
        };
        for (;refinement<=2;++refinement) {
            built=tryBuild(chart);
            if (!built && chart==ChartKind::Projection) built=tryIntrinsic();
            // Ordinary applied loads remain protected by the original policy.
            // Automatic self-weight entries are a geometry-derived cache, rebuilt
            // after mutation. The caller must disable recovery when weight is active.
            if (!built && options.allowFreeInteriorRecovery && !attemptedRecovery && isChartFailure(failure)) {
                attemptedRecovery=true;
                QString recoveryReason;
                const RegionMesh failedRegion=*region;
                if (recoverFreeInterior(model,faces,nodeElements,failedRegion,&recoveryProtected,&recoveredCoords,&recoveryReason)) {
                    chart=ChartKind::Projection;
                    built=tryBuild(chart);
                    if (!built) built=tryIntrinsic();
                } else {
                    *reason+=QStringLiteral("；")+recoveryReason;
                }
            }
            if (!(originalSpacing>0.0)) originalSpacing=region->targetSpacing;
            if (built || refinement==2 || failure!=RegionFailure::SurfaceTolerance) break;
            // Keep the absolute surface-error budget from the first attempt.
            // Only refine discretization; never relax geometric acceptance.
            localOptions.targetSpacing=region->targetSpacing*.65;
        }
        if (!built) {
            if (refinement>0) *reason+=QStringLiteral("（细化重试 %1 次后）").arg(refinement);
            result.diagnostics.append(QStringLiteral("膜区域（起始单元 %1）保留原网格：%2").arg(label(faces)).arg(*reason));
            ++result.retainedRegionCount;
            return false;
        }
        if (refinement>0) result.diagnostics.append(
            QStringLiteral("膜区域（起始单元 %1）细化 %2 次至间距 %3 以贴合当前曲面。")
                .arg(label(faces)).arg(refinement).arg(region->targetSpacing,0,'g',6));
        region->recoveredChart=!recoveredCoords.empty();
        if (region->recoveredChart) {
            ++result.recoveredRegionCount;
            result.diagnostics.append(
                QStringLiteral("膜区域（起始单元 %1）以固定边界重建了 %2 个自由内点，初始曲面已重置，需重新求平衡。")
                    .arg(label(faces)).arg(recoveredCoords.size()));
        }
        if (region->intrinsicChart) {
            ++result.intrinsicChartRegionCount;
            result.diagnostics.append(QStringLiteral("膜区域（起始单元 %1）投影不单值，改用%2参数化划分。")
                .arg(label(faces)).arg(region->conformalChart?QStringLiteral("保角"):QStringLiteral("凸边界")));
        }
        return true;
    };

    std::vector<bool> visited(elements.size(),false);
    std::vector<RegionMesh> regions;
    int considered=0;
    for (std::size_t f=0;f<elements.size();++f) {
        if (visited[f] || !eligible(static_cast<int>(f))) continue;
        std::vector<int> faces{static_cast<int>(f)}; visited[f]=true;
        for (std::size_t i=0;i<faces.size();++i) for (int next:neighbors[faces[i]])
            if (!visited[next] && eligible(next)) { visited[next]=true; faces.push_back(next); }
        if (options.qualityTrigger>0.0) {
            double worst=1.0;
            for (int face:faces) {
                const auto& ids=elements[face].subnodeIds;
                if (!model.findSubnode(ids[0]) || !model.findSubnode(ids[1]) || !model.findSubnode(ids[2])) { worst=0.0; break; }
                worst=std::min(worst,quality(current(ids[0]),current(ids[1]),current(ids[2])));
            }
            double baseline=std::numeric_limits<double>::infinity();
            for (int face:faces) {
                const auto found=options.elementQualityBaseline.find(elements[face].id);
                if (found!=options.elementQualityBaseline.end()) baseline=std::min(baseline,found->second);
            }
            std::vector<Triangle> oriented;
            const bool folded=worst<=0.0 || !orientFaces(model,faces,&oriented) || regionFolded(oriented,current);
            const bool degraded=worst<options.qualityTrigger && worst<.8*baseline;
            if (!degraded && !folded) { ++result.untriggeredRegionCount; continue; }
        }
        if (++considered>options.maximumRegions) {
            result.diagnostics.append(QStringLiteral("已达区域数量上限 %1，其余区域保留原网格。").arg(options.maximumRegions));
            break;
        }
        std::vector<std::vector<int>> parts{faces};
        std::vector<std::vector<int>> loops;
        bool valid=true;
        for (int face:faces) for (int id:elements[face].subnodeIds) valid=valid && model.findSubnode(id)!=nullptr;
        if (valid && boundaryLoops(model,faces,&loops) && loops.size()>=2) {
            QString reason;
            if (loops.size()>2 || !options.splitAnnularRegions) {
                reason=QStringLiteral("区域含 %1 条边界环，暂只支持单环与双环（环形）区域").arg(loops.size());
            } else if (splitAnnulus(model,faces,loops,current,&parts,&reason)) {
                ++result.splitAnnularRegionCount;
                result.diagnostics.append(QStringLiteral("环形膜区域（起始单元 %1）沿两条切割线拆成两块划分。").arg(label(faces)));
                reason.clear();
            }
            if (!reason.isEmpty()) {
                result.diagnostics.append(QStringLiteral("膜区域（起始单元 %1）保留原网格：%2").arg(label(faces)).arg(reason));
                ++result.retainedRegionCount;
                continue;
            }
        }
        for (const auto& part:parts) {
            RegionMesh region; QString reason;
            if (attempt(part,&region,&reason)) regions.push_back(std::move(region));
        }
    }
    if (regions.empty()) return result;
    // Apply to a private copy only after geometric validation. Ordinary model APIs
    // retain nonmembrane material/reference data; replaceData would renormalize it.
    auto oldNodeGroups=model.nodeGroups(); auto oldElementGroups=model.elementGroups();
    // Beam IDs occupy a separate namespace; setElementGroups retains their
    // existing groups itself and must receive ordinary element groups only.
    std::erase_if(oldElementGroups,[](const ItemGroup& g){return g.objectType.compare(QStringLiteral("beam"),Qt::CaseInsensitive)==0;});
    std::set<int> candidateRemoval,keptIds;
    QVector<int> removedElements;
    std::vector<Element> attributedElements;
    std::map<int,std::vector<int>> sourceToNewElements;
    auto loads=model.loads();
    auto rollback=[&](const QString& why) {
        MembraneRemeshingResult failed; failed.model=model;
        failed.diagnostics=result.diagnostics;
        failed.diagnostics.append(QStringLiteral("重划事务已回滚：%1").arg(why));
        return failed;
    };
    {
        auto guard=result.model.beginBulkMutation();
        for (const auto& region:regions) {
            std::vector<int> ids=region.retainedIds;
            for (std::size_t i=0;i<ids.size();++i) {
                if (ids[i]) { keptIds.insert(ids[i]); continue; }
                const int owner=result.model.addSingleNodePrecise(QStringLiteral("Remesh node"),region.positions[i]);
                const auto* created=result.model.findGeneralizedNode(owner);
                if (!created || created->subnodes.size()!=1) return rollback(QStringLiteral("新节点无法解析"));
                ids[i]=created->subnodes.front().id;
                result.createdSubnodeIds.push_back(ids[i]); result.newNodeInterpolation[ids[i]]=region.interpolation[i];
                if (region.recoveredChart) result.recoveredSubnodeIds.push_back(ids[i]);
            }
            for (std::size_t i=0;i<region.triangles.size();++i) {
                const auto& t=region.triangles[i];
                const auto* source=model.findElement(region.triangleSources[i]);
                const auto g=metric(region.positions[t[0]],region.positions[t[1]],region.positions[t[2]]);
                QString error;
                const int id=result.model.addMembraneElement(source->name+QStringLiteral(" [remesh]"),
                    {ids[t[0]],ids[t[1]],ids[t[2]]},0,source->stiffness,source->forceValue,source->poissonRatio,
                    g,source->rhoOverE,source->elasticModulus,source->thickness,source->density,&error);
                if (id<=0) return rollback(error);
                Element copy=*source; copy.id=id; copy.referenceMetric=g;
                if (isOrthotropicMembraneElement(copy)) copy.membraneMaterialAngle=region.materialAngles[i];
                attributedElements.push_back(copy);
                result.createdElementIds.push_back(id); result.newElementSourceId[id]=source->id;
                result.createdElementRegionQuality[id]=region.newMinimumQuality;
                sourceToNewElements[source->id].push_back(id);
            }
            for (int f:region.faces) { removedElements.push_back(elements[f].id); result.replacedElementIds.push_back(elements[f].id); }
            candidateRemoval.insert(region.nodes.begin(),region.nodes.end());
            ++result.remeshedRegionCount;
        }
        int failed=0;
        result.model.updateMembraneElementsBatch(attributedElements,&failed);
        if (failed) return rollback(QStringLiteral("材料属性传递失败"));
        result.model.removeElements(removedElements);
        // Preserve nodes used by skipped regions and all new connectivity.
        for (const auto& e:result.model.elements()) keptIds.insert(e.subnodeIds.begin(),e.subnodeIds.end());
        QVector<int> removeOwners;
        for (int id:candidateRemoval) if (!keptIds.contains(id) && !protectedNodes.contains(id)) {
            const int owner=result.model.ownerNodeIdForSubnode(id);
            const auto* node=result.model.findGeneralizedNode(owner);
            if (node && node->subnodes.size()==1) { removeOwners.push_back(owner); result.removedSubnodeIds.push_back(id); }
        }
        result.model.removeGeneralizedNodes(removeOwners);
        // The generic node-removal API prunes unrelated unsupported inflation
        // targets; restore untouched load metadata after the constrained mutation.
        std::erase_if(loads,[&](const PointLoad& l){return !result.model.findSubnode(l.targetSubnodeId);});
        result.model.replaceLoadData(model.loadGroups(),loads,model.lineLoads(),model.surfaceLoads(),false,
                                     model.temperatureLoads(),model.inflationLoads());
        const std::set<int> replaced(result.replacedElementIds.begin(),result.replacedElementIds.end());
        for (auto& g:oldElementGroups) {
            std::vector<int> transferred;
            for (int id:g.memberIds) {
                if (!replaced.contains(id)) transferred.push_back(id);
                const auto it=sourceToNewElements.find(id);
                if (it!=sourceToNewElements.end()) transferred.insert(transferred.end(),it->second.begin(),it->second.end());
            }
            g.memberIds=std::move(transferred);
        }
        result.model.setElementGroups(std::move(oldElementGroups));
        for (auto& g:oldNodeGroups) {
            const std::set<int> oldOwners(g.memberIds.begin(),g.memberIds.end());
            std::erase_if(g.memberIds,[&](int id){return !result.model.findGeneralizedNode(id);});
            for (const auto& [id,interpolation]:result.newNodeInterpolation) {
                const auto strongest=std::max_element(interpolation.weights.begin(),interpolation.weights.end());
                const int source=interpolation.sourceSubnodeIds[std::distance(interpolation.weights.begin(),strongest)];
                if (oldOwners.contains(model.ownerNodeIdForSubnode(source))) g.memberIds.push_back(result.model.ownerNodeIdForSubnode(id));
            }
        }
        result.model.setNodeGroups(std::move(oldNodeGroups));
        result.model.clearSolutionGuess();
    }
    result.changed=true;
    result.diagnostics.append(QStringLiteral("已重划 %1 个 type0 膜区域：%2 片三角形替换为 %3 片，删除 %4 个自由节点，新建 %5 个。")
        .arg(result.remeshedRegionCount).arg(result.replacedElementIds.size()).arg(result.createdElementIds.size())
        .arg(result.removedSubnodeIds.size()).arg(result.createdSubnodeIds.size()));
    return result;
}
} // namespace gt::model
