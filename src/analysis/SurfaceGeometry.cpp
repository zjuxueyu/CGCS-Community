#include "analysis/SurfaceGeometry.h"
#include "analysis/MechanismPlane.h"

#include <Eigen/Geometry>
#include <QJsonArray>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <utility>

namespace gt::analysis::surface3d {
namespace {
using Tri = std::array<V,3>;
using Box = Eigen::AlignedBox3d;
using Pose = RigidContactPose;
using Shape = RigidContactShape;
using Contacts = std::vector<Hit>;
constexpr double infinity = std::numeric_limits<double>::infinity();

V xyz(const QJsonValue& value) {
    const auto p = value.toArray();
    if (p.size()!=3 || !p[0].isDouble() || !p[1].isDouble() || !p[2].isDouble())
        throw std::invalid_argument("Surface point must have three coordinates.");
    V v(p[0].toDouble(),p[1].toDouble(),p[2].toDouble());
    if (!v.allFinite()) throw std::invalid_argument("Non-finite contact geometry.");
    return v;
}

Box transform(const Box& box, const M& R, const V& t) {
    const V c = R*box.center()+t, h = .5*R.cwiseAbs()*box.sizes();
    return Box(c-h,c+h);
}

Box expanded(Box box, double margin) {
    box.min().array() -= margin;
    box.max().array() += margin;
    return box;
}

Tri moved(const Tri& tri, const Pose& pose) {
    return {pose.rotation*tri[0]+pose.center,pose.rotation*tri[1]+pose.center,pose.rotation*tri[2]+pose.center};
}

// Closest point with barycentric weights. A triangle can represent one
// point in the CCD code, but all geometric mesh facets have positive area.
V closest(const Tri& p, const V& q, V* weights = nullptr) {
    const V u = p[1]-p[0], v = p[2]-p[0], d = q-p[0], n = u.cross(v);
    const double det = n.squaredNorm();
    const double x = d.cross(v).dot(n), y = u.cross(d).dot(n);
    if (det>0. && x>=0. && y>=0. && x+y<=det) {
        if (weights) *weights = V(1.-(x+y)/det,x/det,y/det);
        return p[0]+(x*u+y*v)/det;
    }
    V result = p[0];
    double best = infinity;
    for (int i=0;i<3;++i) {
        const int j=(i+1)%3;
        const V edge=p[j]-p[i];
        const double t=edge.squaredNorm()>0. ? std::clamp(edge.dot(q-p[i])/edge.squaredNorm(),0.,1.) : 0.;
        const V at=p[i]+t*edge;
        const double dist=(at-q).squaredNorm();
        if (dist>=best) continue;
        best=dist; result=at;
        if (weights) { weights->setZero(); (*weights)[i]=1.-t; (*weights)[j]=t; }
    }
    return result;
}

struct Facet {
    Tri p;
    V n;
    std::array<int,3> vertex;
    Tri smooth;
    std::array<bool,3> boundary{};
    V normal(const V& bary) const {
        return (bary[0]*smooth[0]+bary[1]*smooth[1]+bary[2]*smooth[2]).normalized();
    }
};

struct Node {
    Box box;
    int first=0,last=0,left=-1,right=-1;
    bool leaf() const { return left<0; }
};

struct Edge {
    int i,j;
    std::vector<std::pair<int,int>> sides; // triangle, opposite vertex
};

struct Mesh {
    std::vector<V> points;
    std::vector<Facet> faces;
    std::vector<std::vector<int>> adjacent;
    std::vector<Edge> edges;
    std::vector<int> order;
    std::vector<Node> nodes;
    V centre=V::Zero();
    double radius=0., scale=0.;
    bool closed=true, planar=false;

    int build(int first,int last) {
        const int id=int(nodes.size());
        Node n;
        n.first=first; n.last=last;
        Box centres;
        for (int i=first;i<last;++i) {
            const auto& p=faces[order[i]].p;
            for (const auto& v:p) n.box.extend(v);
            centres.extend((p[0]+p[1]+p[2])/3.);
        }
        nodes.push_back(n);
        if (last-first>5) {
            int axis=0; centres.sizes().maxCoeff(&axis);
            const auto key=[&](int i) {
                const auto& p=faces[i].p;
                return p[0][axis]+p[1][axis]+p[2][axis];
            };
            const int mid=(first+last)/2;
            std::nth_element(order.begin()+first,order.begin()+mid,order.begin()+last,
                             [&](int i,int j){return key(i)<key(j);});
            const int left=build(first,mid),right=build(mid,last);
            nodes[id].left=left;nodes[id].right=right;
        }
        return id;
    }

    void init(const std::vector<Tri>& input) {
        std::map<std::array<double,3>,int> lookup;
        std::map<std::pair<int,int>,int> links;
        for (const auto& t:input) {
            const V cross=(t[1]-t[0]).cross(t[2]-t[0]);
            const double len=cross.norm();
            if (!std::isfinite(len)) throw std::invalid_argument("Invalid surface normal.");
            if (len<=1.e-22) continue;
            const int id=int(faces.size());
            Facet f; f.p=t; f.n=cross/len;
            for (int j=0;j<3;++j) {
                const auto& p=t[j];
                const auto [it,added]=lookup.emplace(std::array{p.x(),p.y(),p.z()},int(points.size()));
                if (added) { points.push_back(p); adjacent.emplace_back(); }
                f.vertex[j]=it->second;
                adjacent[it->second].push_back(id);
            }
            for (int j=0;j<3;++j) {
                const int a=f.vertex[j],b=f.vertex[(j+1)%3];
                const auto [it,added]=links.emplace(std::minmax(a,b),int(edges.size()));
                if (added) edges.push_back({a,b,{}});
                edges[it->second].sides.emplace_back(id,(j+2)%3);
            }
            faces.push_back(f);
        }
        if (faces.empty()) throw std::invalid_argument("No non-degenerate triangles in contact surface.");
        // Angle-weighted one-rings smooth tessellated curves independent of
        // triangulation density. Do not blend across a sharp fold.
        constexpr double cosine=.8660254037844386;
        for (auto& f:faces) for (int j=0;j<3;++j) {
            V n=V::Zero();
            for (int id:adjacent[f.vertex[j]]) {
                const auto& g=faces[id];
                if (f.n.dot(g.n)<cosine) continue;
                const int k=g.vertex[0]==f.vertex[j]?0:g.vertex[1]==f.vertex[j]?1:2;
                const V x=g.p[(k+1)%3]-g.p[k], y=g.p[(k+2)%3]-g.p[k];
                n+=std::atan2(x.cross(y).norm(),x.dot(y))*g.n;
            }
            f.smooth[j]=n.normalized();
        }
        std::erase_if(edges,[&](const Edge& e) {
            if (e.sides.size()!=2) {
                closed=false;
                for (auto [idx,k]:e.sides) faces[idx].boundary[k]=true;
                return false;
            }
            return faces[e.sides[0].first].n.dot(faces[e.sides[1].first].n)>cosine;
        });
        order.resize(faces.size());
        std::iota(order.begin(),order.end(),0);
        build(0,int(order.size()));
        scale=nodes[0].box.diagonal().norm();
        const auto& ref=faces.front();
        planar=std::all_of(faces.begin(),faces.end(),[&](const Facet& f) {
            return ref.n.dot(f.n)>1.-1.e-11 &&
                   std::abs(ref.n.dot(f.p[0]-ref.p[0]))<1.e-10*scale;
        });
    }

    void sphere(const V& c,double r) {
        if (!(r>0.) || !std::isfinite(r)) throw std::invalid_argument("Expected positive sphere radius.");
        centre=c;radius=r;scale=2*r;
        Node node;
        node.box=Box(c,c);
        node.last=1;
        nodes.push_back(node);
    }

    explicit Mesh(const QJsonObject& data) {
        const auto kind=data.value("kind").toString();
        if (kind!="plane" && kind!="mesh" && kind!="sphere" && kind!="cylinder" && kind!="extrusion")
            throw std::invalid_argument("Unknown or missing contact surface kind.");
        if (data.contains("triangles") && !data.value("triangles").isArray())
            throw std::invalid_argument("Contact triangles must be an array of 3-D coordinates.");
        const auto src=data.value("triangles").toArray();
        if (src.size()%3) throw std::invalid_argument("Incomplete contact triangle.");
        std::vector<Tri> triangles;
        triangles.reserve(src.size()/3);
        for (int i=0;i<src.size();i+=3) triangles.push_back({xyz(src[i]),xyz(src[i+1]),xyz(src[i+2])});
        if (kind=="sphere") { sphere(xyz(data.value("center")),data.value("radius").toDouble()); return; }
        // An attached tessellation does not make invalid analytic data safe:
        // other stages may use these same records for analytic evaluation.
        if (kind=="cylinder" || kind=="extrusion") {
            const bool generate=triangles.empty();
            const auto range=data.value("range").toArray();
            if (range.size()!=2 || !range[0].isDouble() || !range[1].isDouble())
                throw std::invalid_argument("Expected an axial range [lo,hi].");
            const double lo=range.at(0).toDouble(),hi=range.at(1).toDouble();
            if (!(hi>lo) || !std::isfinite(hi-lo)) throw std::invalid_argument("Invalid contact surface axial limits.");
            const auto quad=[&](V a,V b,const V& off,bool reverse) {
                if (reverse) std::swap(a,b);
                triangles.push_back({a,b,b+off}); triangles.push_back({a,b+off,a+off});
            };
            if (kind=="cylinder") {
                const V direction=xyz(data.value("axis"));
                if (std::abs(direction.norm()-1.)>1.e-7) throw std::invalid_argument("Expected a unit cylinder axis.");
                const V axis=direction.normalized();
                const V centre0=xyz(data.value("center"));
                const double r=data.value("radius").toDouble();
                if (!(r>0.) || !std::isfinite(r)) throw std::invalid_argument("Invalid cylinder radius.");
                const V u=axis.unitOrthogonal(),v=axis.cross(u),c=centre0+(lo-axis.dot(centre0))*axis;
                constexpr int count=128;
                auto point=[&](int i)->V {
                    const double a=2.*std::numbers::pi*(i%count)/count;
                    return c+r*(std::cos(a)*u+std::sin(a)*v);
                };
                if (generate) for (int i=0;i<count;++i) quad(point(i),point(i+1),(hi-lo)*axis,false);
            } else {
                if (!data.value("plane").isString()) throw std::invalid_argument("Missing extrusion plane.");
                const auto ax=mechanismAxes(data.value("plane"));
                const auto path=data.value("points").toArray();
                const V u=V::Unit(ax[0]),v=V::Unit(ax[1]),w=V::Unit(ax[2]);
                const int side=data.value("side").toInt();
                if (side!=1 && side!=-1) throw std::invalid_argument("Expected extrusion side +1 or -1.");
                if (path.size()<2) throw std::invalid_argument("Expected at least two extrusion points.");
                auto point=[&](int i)->V {
                    const auto xy=path.at(i).toArray();
                    if (xy.size()!=2 || !xy[0].isDouble() || !xy[1].isDouble() ||
                        !std::isfinite(xy[0].toDouble()) || !std::isfinite(xy[1].toDouble()))
                        throw std::invalid_argument("Invalid extrusion point.");
                    return xy[0].toDouble()*u+xy[1].toDouble()*v+lo*w;
                };
                const V first=point(0);
                V last=first;
                bool distinct=false;
                for (int i=1;i<path.size();++i) {
                    const V next=point(i);
                    distinct |= (next-first).norm()>1.e-12;
                    if (generate) quad(last,next,(hi-lo)*w,side*u.cross(v).dot(w)>0.);
                    last=next;
                }
                if (!distinct) throw std::invalid_argument("Coincident extrusion points.");
            }
        }
        init(triangles);
    }

    explicit Mesh(const Shape& shape) {
        if (shape.sphereRadius>0.) { sphere(shape.sphereCenter,shape.sphereRadius); return; }
        std::vector<Tri> tris;
        for (const auto& face:shape.faces) {
            const auto& a=face.vertices;
            for (size_t i=2;i<a.size();++i)
                tris.push_back({shape.vertices[a[0]],shape.vertices[a[i-1]],shape.vertices[a[i]]});
        }
        init(tris);
    }

    struct Nearest {
        int id=-1;
        double d2=infinity;
        V p, bary;
    };
    void nearest(const V& x, Nearest& best, int id=0) const {
        const auto& n=nodes[id];
        if (n.box.squaredExteriorDistance(x)>best.d2) return;
        if (!n.leaf()) {
            int i=n.left,j=n.right;
            if (nodes[i].box.squaredExteriorDistance(x)>nodes[j].box.squaredExteriorDistance(x)) std::swap(i,j);
            nearest(x,best,i);nearest(x,best,j);
            return;
        }
        for (int i=n.first;i<n.last;++i) {
            V bary;
            const auto p=closest(faces[order[i]].p,x,&bary);
            const double d=(x-p).squaredNorm();
            if (d<best.d2) best={order[i],d,p,bary};
        }
    }
    Tri primitive(int i) const { return radius>0. ? Tri{centre,centre,centre} : faces[order[i]].p; }
};

// Reverse a query in which the master was treated as a moving sample.
Hit reversed(const Hit& hit,const M& R,const V& t) {
    return {R*hit.b+t,R*hit.a+t,-R*hit.n,hit.gap,hit.weight};
}

Contacts reduce(Contacts raw, double eps) {
    if (raw.empty()) return {};
    // A contact on a seam has a single stiffness. Retain the deepest
    // witness, then farthest locations, including disconnected patches.
    std::stable_sort(raw.begin(),raw.end(),[](const Hit& a,const Hit& b){return a.gap<b.gap;});
    Contacts result{raw.front()};
    std::vector<double> distance(raw.size(),infinity);
    while (result.size()<8) {
        const auto& last=result.back();
        size_t take=0;
        double best=eps*eps;
        for (size_t i=0;i<raw.size();++i) {
            const auto& h=raw[i];
            const double d=(h.b-last.b).squaredNorm()+(h.a-last.a).squaredNorm();
            distance[i]=std::min(distance[i],d);
            if (distance[i]>best) { best=distance[i];take=i; }
        }
        if (best<=eps*eps) break;
        result.push_back(raw[take]);
    }
    for (auto& h:result) h.weight=1./double(result.size());
    return result;
}

void sphereMesh(Contacts& hits,const V& c,double radius,const Mesh& b,double margin,double eps) {
    const double reach=radius+margin+eps;
    auto check=[&](int index,const V& p,const V& bary,bool rim) {
        const auto& f=b.faces[index];
        const V delta=c-p;
        const double d=delta.norm();
        // Reject projections onto the extension of a triangle. Sharp edges
        // and the rim of the selected patch are handled by the nearest point.
        if (!rim && delta.cross(f.n).norm()>eps) return;
        V n=f.normal(bary);
        if (rim && d>eps && delta.cross(f.n).norm()>eps) n=delta/d;
        const double gap=n.dot(delta)-radius;
        if (gap<=margin+eps) hits.push_back({c-radius*n,p,n,gap,1.});
    };
    auto visit=[&](auto&& self,int i)->void {
        const auto& node=b.nodes[i];
        if (node.box.squaredExteriorDistance(c)>reach*reach) return;
        if (!node.leaf()) { self(self,node.left);self(self,node.right);return; }
        for (int j=node.first;j<node.last;++j) {
            const int id=b.order[j];
            V bary;
            const V p=closest(b.faces[id].p,c,&bary),d=c-p;
            if (d.squaredNorm()>reach*reach) continue;
            if (d.dot(b.faces[id].n)<-eps) continue;
            check(id,p,bary,false);
        }
    };
    visit(visit,0);
    if (hits.empty()) {
        Mesh::Nearest q;
        b.nearest(c,q);
        const auto& f=b.faces[q.id];
        if (!b.closed && f.n.dot(c-q.p)<-eps) return;
        if (q.d2>reach*reach && (b.closed && !b.nodes[0].box.contains(c))) return;
        check(q.id,q.p,q.bary,true);
    }
}

void vertexFaces(Contacts& hits,const Mesh& a,const Mesh& b,const M& R,const V& t,
                 double margin,double eps,bool inverse=false) {
    const auto box=expanded(b.nodes[0].box,margin+eps);
    for (size_t j=0;j<a.points.size();++j) {
        const V x=R*a.points[j]+t;
        if (b.closed && !box.contains(x)) continue;
        Mesh::Nearest q;
        b.nearest(x,q);
        const Facet& f=b.faces[q.id];
        const V n=f.normal(q.bary), delta=x-q.p;
        const double gap=n.dot(delta);
        if (gap>margin+eps) continue;
        if (delta.cross(f.n).norm()>eps) {
            bool outside=false;
            for (int k=0;k<3;++k)
                if (q.bary[k]<1.e-10 && f.boundary[k]) outside=true;
            if (outside || (gap>=0. && q.d2>(margin+eps)*(margin+eps))) continue;
        }
        // A rear vertex projecting through its own body is not a contact.
        const V local=R.transpose()*n;
        const auto& incident=a.adjacent[j];
        if (std::none_of(incident.begin(),incident.end(),[&](int id){return local.dot(a.faces[id].n)<-1.e-8;}))
            continue;
        Hit h{x,q.p,n,gap,1.};
        if (inverse) h=reversed(h,R.transpose(),-R.transpose()*t);
        hits.push_back(h);
    }
}

bool supportsEdge(const Mesh& m,const Edge& edge,const V& direction,double eps) {
    bool facing=false;
    for (auto [id,k]:edge.sides) {
        const auto& f=m.faces[id];
        if ((f.p[k]-m.points[edge.i]).dot(direction)>eps) return false;
        facing |= f.n.dot(direction)>1.e-6;
    }
    return facing;
}

// Include interior edge-edge witnesses, e.g. two narrow crossing strips
// where all vertices are outside the other strip. Exclude mesh diagonals.
void edgePairs(Contacts& hits,const Mesh& a,const Mesh& b,const M& R,const V& t,
               double margin,double eps) {
    if (a.edges.empty() || b.edges.empty()) return;
    const double range=std::max(.08*std::min(a.scale,b.scale),margin+eps);
    std::vector<Box> boxes;
    boxes.reserve(b.edges.size());
    for (const auto& e:b.edges) {
        Box box; box.extend(b.points[e.i]);box.extend(b.points[e.j]);
        boxes.push_back(box);
    }
    for (const auto& e:a.edges) {
        const V p=R*a.points[e.i]+t,u=R*(a.points[e.j]-a.points[e.i]);
        Box query;query.extend(p);query.extend(p+u);
        query=expanded(query,range);
        for (size_t j=0;j<b.edges.size();++j) {
            if (!query.intersects(boxes[j])) continue;
            const auto& f=b.edges[j];
            const V q=b.points[f.i],v=b.points[f.j]-q;
            V n=u.cross(v);
            const double det=n.squaredNorm();
            if (det<=1.e-20*u.squaredNorm()*v.squaredNorm()) continue;
            const double s=(q-p).cross(v).dot(n)/det, r=(q-p).cross(u).dot(n)/det;
            if (s<=0. || s>=1. || r<=0. || r>=1.) continue;
            n/=std::sqrt(det);
            if (!supportsEdge(b,f,n,eps)) n=-n;
            if (!supportsEdge(b,f,n,eps) || !supportsEdge(a,e,-R.transpose()*n,eps)) continue;
            const V x=p+s*u,y=q+r*v;
            const double gap=n.dot(x-y);
            if (gap<=margin+eps && gap>=-range) hits.push_back({x,y,n,gap,1.});
        }
    }
}

// Support of the transformed bounding box along the exact plane normal.
// A negative minimum can be a genuine indentation even for two zero-thickness
// sheets, so rejecting disjoint *3-D* bounding boxes here would be wrong.
bool separatedFromPlane(const Mesh& a,const Mesh& b,const M& R,const V& t,double margin) {
    if (!b.planar) return false;
    const auto& f=b.faces.front();
    const auto& box=a.nodes.front().box;
    const V axis=R.transpose()*f.n;
    return axis.dot(box.center())+f.n.dot(t-f.p[0])-.5*axis.cwiseAbs().dot(box.sizes())-a.radius
           > margin+1.e-10*b.scale;
}

Contacts findContacts(const Mesh& a,const Mesh& b,const M& R,const V& t,double margin) {
    const double eps=std::max(1.e-13,1.e-11*std::min(a.scale,b.scale));
    Contacts result;
    if (separatedFromPlane(a,b,R,t,margin) || separatedFromPlane(b,a,R.transpose(),-R.transpose()*t,margin))
        return result;
    if (a.radius>0. && b.radius>0.) {
        const V c=R*a.centre+t,d=c-b.centre;
        const double len=d.norm(),gap=len-a.radius-b.radius;
        V n=V::UnitZ();
        if (len>eps) n=d/len;
        if (gap<=margin+eps) result.push_back({c-a.radius*n,b.centre+b.radius*n,n,gap,1.});
    } else if (a.radius>0.) {
        sphereMesh(result,R*a.centre+t,a.radius,b,margin,eps);
    } else if (b.radius>0.) {
        sphereMesh(result,R.transpose()*(b.centre-t),b.radius,a,margin,eps);
        for (auto& hit:result) hit=reversed(hit,R,t);
    } else {
        if (a.closed && b.closed && !expanded(transform(a.nodes[0].box,R,t),margin+eps).intersects(b.nodes[0].box))
            return {};
        vertexFaces(result,a,b,R,t,margin,eps);
        vertexFaces(result,b,a,R.transpose(),-R.transpose()*t,margin,eps,true);
        edgePairs(result,a,b,R,t,margin,eps);
    }
    return reduce(std::move(result),eps*100.);
}

struct Motion {
    Pose start,end;
    Eigen::Quaterniond p,q;
    double angle;
    Motion(const Pose& x,const Pose& y):start(x),end(y),p(x.rotation),q(y.rotation),
        angle(p.angularDistance(q)) {}
    Pose at(double time) const {
        return {start.center+time*(end.center-start.center),
                angle>0. ? p.slerp(time,q).toRotationMatrix() : start.rotation};
    }
    // The maximum displacement from a chord of the rotational arc is
    // bounded by max|x''| dt²/8, including objects with an offset pivot.
    double pad(double radius,double dt=1.) const { return radius*angle*angle*dt*dt*.125; }
    Box swept(const Box& local,double radius) const {
        auto box=transform(local,start.rotation,start.center);
        box.extend(transform(local,end.rotation,end.center));
        return expanded(box,radius+pad(local.min().cwiseAbs().cwiseMax(local.max().cwiseAbs()).norm()));
    }
};

// Clip the time window to the portion where a linear lower bound on the
// separation is non-positive. Translation-only triangle SAT is exact.
struct Window {
    double lo=0.,hi=1.;
    bool limit(double a,double b) {
        if (a>0. && b>0.) return false;
        if (a>0.) lo=std::max(lo,a/(a-b));
        if (b>0.) hi=std::min(hi,a/(a-b));
        return lo<=hi;
    }
};

std::pair<double,double> projection(const Tri& p,const V& axis) {
    const double x=p[0].dot(axis),y=p[1].dot(axis),z=p[2].dot(axis);
    return {std::min({x,y,z}),std::max({x,y,z})};
}

// Bounds use the extrema of both endpoint triangles, not a frozen closest
// feature. A change of support vertex therefore cannot skip a crossing.
struct SweepPair {
    const Motion& a;
    const Motion& b;
    Tri x,y;
    double ra,rb,padA,padB,eps;

    double earliest(double begin,double end,int depth=0) const {
        const auto x0=moved(x,a.at(begin)),x1=moved(x,a.at(end));
        const auto y0=moved(y,b.at(begin)),y1=moved(y,b.at(end));
        const double mid=.5*(begin+end);
        const auto u=moved(x,a.at(mid)),v=moved(y,b.at(mid));
        const double span=end-begin;
        const double error=ra+rb+(padA+padB)*span*span+eps;
        Window w;
        auto axis=[&](const V& raw) {
            const double norm=raw.norm();
            if (!(norm>1.e-28)) return true;
            const V n=raw/norm;
            const auto [xl,xh]=projection(x0,n);
            const auto [yl,yh]=projection(y0,n);
            const auto [xl1,xh1]=projection(x1,n);
            const auto [yl1,yh1]=projection(y1,n);
            return w.limit(xl-yh-error,xl1-yh1-error) && w.limit(yl-xh-error,yl1-xh1-error);
        };
        if (!axis(V::UnitX()) || !axis(V::UnitY()) || !axis(V::UnitZ())) return 1.;
        const V nx=(u[1]-u[0]).cross(u[2]-u[0]),ny=(v[1]-v[0]).cross(v[2]-v[0]);
        if (!axis(nx) || !axis(ny)) return 1.;
        if (ra>0. || rb>0.) {
            if (ra>0. && rb>0.) {
                if (!axis(u[0]-v[0])) return 1.;
            } else if (ra>0.) {
                if (!axis(u[0]-closest(v,u[0]))) return 1.;
            } else if (!axis(v[0]-closest(u,v[0]))) return 1.;
        } else {
            for (int i=0;i<3;++i) {
                const V e=u[(i+1)%3]-u[i], f=v[(i+1)%3]-v[i];
                // In-plane axes are necessary for coplanar triangle pairs.
                if (!axis(nx.cross(e)) || !axis(ny.cross(f))) return 1.;
                for (int j=0;j<3;++j)
                    if (!axis(e.cross(v[(j+1)%3]-v[j]))) return 1.;
            }
        }
        const double lo=begin+w.lo*span,hi=begin+w.hi*span;
        if ((ra+rb==0. && padA+padB==0.) || hi-lo<=1.e-9 || depth>=38) return lo;
        const double split=.5*(lo+hi);
        const double first=earliest(lo,split,depth+1);
        return first < 1. ? first : earliest(split,hi,depth+1);
    }
};

double sweep(const Mesh& a,const Motion& ma,const Mesh& b,const Motion& mb) {
    const double eps=std::max(1.e-13,1.e-11*std::min(a.scale,b.scale));
    const auto bound=[](const Tri& p){return std::max({p[0].norm(),p[1].norm(),p[2].norm()});};
    double best=1.;
    const auto visit=[&](auto&& self,int i,int j)->void {
        const auto& x=a.nodes[i];
        const auto& y=b.nodes[j];
        if (best<=1.e-10 || !ma.swept(x.box,a.radius+eps).intersects(mb.swept(y.box,b.radius))) return;
        if (!x.leaf() && (y.leaf() || x.last-x.first>=y.last-y.first)) {
            self(self,x.left,j);self(self,x.right,j);return;
        }
        if (!y.leaf()) { self(self,i,y.left);self(self,i,y.right);return; }
        for (int l=x.first;l<x.last;++l) for (int k=y.first;k<y.last;++k) {
            const auto p=a.primitive(l),q=b.primitive(k);
            const SweepPair pair{ma,mb,p,q,a.radius,b.radius,ma.pad(bound(p)),mb.pad(bound(q)),eps};
            best=std::min(best,pair.earliest(0.,best));
            if (best<=1.e-10) return;
        }
    };
    visit(visit,0,0);
    if (best<=1.e-10 || best>=1.) return 1.;
    const M inverse=mb.start.rotation.transpose();
    if (!findContacts(a,b,inverse*ma.start.rotation,inverse*(ma.start.center-mb.start.center),0.).empty())
        return 1.;
    return best;
}

// A translating solid convex pair uses the complete 3-D SAT set once.
// The interval intersection gives the first impact even when both sampled
// endpoint configurations are entirely separated.
double translatingHulls(const Shape& a,const Motion& ma,const Shape& b,const Motion& mb) {
    const V d0=ma.start.center-mb.start.center,d1=ma.end.center-mb.end.center;
    const M &A=ma.start.rotation,&B=mb.start.rotation;
    Window window;
    const auto interval=[](const Shape& shape,const V& axis) {
        double lo=infinity,hi=-infinity;
        for (const V& p:shape.vertices) {
            const double s=p.dot(axis);
            lo=std::min(lo,s);hi=std::max(hi,s);
        }
        return std::pair(lo,hi);
    };
    auto check=[&](const V& v) {
        if (v.squaredNorm()<=1.e-28) return true;
        const V n=v.normalized();
        const auto [lo,hi]=interval(a,A.transpose()*n);
        const auto [left,right]=interval(b,B.transpose()*n);
        const double p=d0.dot(n),q=d1.dot(n);
        return window.limit(p+lo-right,q+lo-right) && window.limit(left-hi-p,left-hi-q);
    };
    for (const auto& f:a.faces) if (!check(A*f.normal)) return 1.;
    for (const auto& f:b.faces) if (!check(B*f.normal)) return 1.;
    for (const auto& e:a.edges) {
        const V u=A*(a.vertices[e.b]-a.vertices[e.a]);
        for (const auto& f:b.edges)
            if (!check(u.cross(B*(b.vertices[f.b]-b.vertices[f.a])))) return 1.;
    }
    return window.lo<=1.e-10 ? 1. : window.lo;
}
} // namespace

struct Geometry::Data {
    Mesh slave,master;
    explicit Data(const QJsonObject& pair)
        : slave(pair.value("slave").toObject()),master(pair.value("master").toObject()) {}
};

Geometry::Geometry(const QJsonObject& pair):data_(std::make_shared<Data>(pair)) {}

std::vector<Hit> Geometry::contacts(const M& R,const V& t,double margin) const {
    if (!R.allFinite() || !t.allFinite() || !std::isfinite(margin))
        throw std::invalid_argument("Non-finite contact transform or margin.");
    return findContacts(data_->slave,data_->master,R,t,margin);
}

double Geometry::impactFraction(const M& r0,const V& t0,const M& r1,const V& t1) const {
    if (!r0.allFinite() || !t0.allFinite() || !r1.allFinite() || !t1.allFinite())
        throw std::invalid_argument("Non-finite surface sweep transform.");
    if (r0==r1 && separatedFromPlane(data_->slave,data_->master,r0,t0,0.) &&
                  separatedFromPlane(data_->slave,data_->master,r1,t1,0.)) return 1.;
    return sweep(data_->slave,Motion({t0,r0},{t1,r1}),data_->master,Motion(Pose{},Pose{}));
}

double rigidImpactFraction(const Shape& a,const Pose& a0,const Pose& a1,
                           const Shape& b,const Pose& b0,const Pose& b1) {
    for (const auto* p:{&a0,&a1,&b0,&b1})
        if (!p->center.allFinite() || !p->rotation.allFinite())
            throw std::invalid_argument("Non-finite rigid sweep transform.");
    const Motion ma(a0,a1),mb(b0,b1);
    if ((a.sphereRadius<=0. && a.faces.empty()) || (b.sphereRadius<=0. && b.faces.empty())) return 1.;
    if (ma.angle+mb.angle==0. && (a1.center-a0.center)==(b1.center-b0.center)) return 1.;
    const auto bounds=[](const Shape& s,const Motion& motion)->Box {
        if (s.sphereRadius>0.) return motion.swept(Box(s.sphereCenter,s.sphereCenter),s.sphereRadius);
        return motion.swept(Box(s.boxCenter-s.boxHalfExtent,s.boxCenter+s.boxHalfExtent),0.);
    };
    if (!bounds(a,ma).intersects(bounds(b,mb))) return 1.;
    if (ma.angle+mb.angle==0. && a.sphereRadius<=0. && b.sphereRadius<=0.)
        return translatingHulls(a,ma,b,mb);
    return sweep(Mesh(a),ma,Mesh(b),mb);
}

} // namespace gt::analysis::surface3d
