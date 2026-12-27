#include "model/FaceSelection.h"
#include "model/ContactFaceGeometry.h"
#include "model/ContactPairPick.h"
#include "analysis/MechanismPlane.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

namespace gt::model {
namespace {
using V = Eigen::Vector3d;
using P = Eigen::Vector2d;
using Obj = QJsonObject;
using Arr = QJsonArray;

Arr xyz(const V& p) { return {p.x(),p.y(),p.z()}; }

} // namespace

QJsonObject namedContactFace(const GeneralizedNode& body, int triangle) {
    for (const auto& part : body.meshParts) {
        const auto data = part.toObject();
        for (const auto& item : data["contactFaces"].toArray()) {
            const auto face = item.toObject();
            if (face["triangles"].toArray().contains(triangle) &&
                data["referenceMesh"] == faceGeometryKey(body)) return face;
        }
    }
    return {};
}

namespace {
struct Patch {
    int first = -1;
    V mean = V::Zero();
    std::vector<V> points, normals;

    Patch(const GeneralizedNode& body, const Arr& ids, bool reverse) {
        points.reserve(ids.size()*3);
        normals.reserve(ids.size());
        for (const auto& value : ids) {
            const int i = value.toInt(-1);
            if (i < 0 || i >= int(body.meshFaces.size()))
                throw std::invalid_argument("工作面的网格已变化，请重新选择。");
            auto f = body.meshFaces[i];
            if (body.kind == "Cuboid") std::swap(f[1],f[2]);
            auto vertex = [&](int j) {
                const auto p = body.meshVertices.at(f[j]);
                return V(p.x(),p.y(),p.z());
            };
            const V a = vertex(0), b = vertex(1), c = vertex(2);
            const V normal = (b-a).cross(c-a);
            if (normal.isZero(0.)) continue;
            if (first < 0 || first > i) first = i;
            normals.push_back(normal.normalized()); // unflipped outward normal for recognition
            points.insert(points.end(),{a,reverse?c:b,reverse?b:c});
            mean += a+b+c;
        }
        if (first < 0) throw std::invalid_argument("请选择含有效三角形的实体表面。");
        mean /= double(points.size());
    }

    Arr range(const V& axis) const {
        double lo = 1.e100, hi = -lo;
        for (const auto& p : points) {
            const double q = p.dot(axis);
            lo = std::min(lo,q);
            hi = std::max(hi,q);
        }
        return {lo,hi};
    }

    bool planar() const {
        for (const auto& n : normals)
            if (n.dot(normals.front()) < 1.-1.e-8) return false;
        for (const auto& p : points)
            if (std::abs((p-mean).dot(normals.front())) > 1.e-8) return false;
        return true;
    }

    // A nearly complete arc may fit a full cylinder numerically. Only two
    // end rims may be open; a longitudinal cut or a hole must stay finite.
    // For a sphere there must be no open boundary at all.
    bool complete(const V& axis, const Arr& ends, double tolerance) const {
        using Key=std::array<double,3>;
        const auto key=[](const V& p)->Key { return {p.x(),p.y(),p.z()}; };
        std::map<std::pair<Key,Key>,int> counts;
        for (size_t i=0; i<points.size(); i+=3) for (int j=0; j<3; ++j) {
            auto a=key(points[i+j]), b=key(points[i+(j+1)%3]);
            if (b<a) std::swap(a,b);
            ++counts[{a,b}];
        }
        for (const auto& [edge,count] : counts) {
            if (count==2) continue;
            if (count!=1 || ends.isEmpty()) return false;
            const double a=axis.dot(Eigen::Map<const V>(edge.first.data()));
            const double b=axis.dot(Eigen::Map<const V>(edge.second.data()));
            const auto at=[&](double h) {
                return std::abs(a-h)<=tolerance && std::abs(b-h)<=tolerance;
            };
            if (!at(ends[0].toDouble()) && !at(ends[1].toDouble())) return false;
        }
        return true;
    }

    // Recover the cylinder axis from its side normals, also for rotated
    // bodies. Never extend a partial arc or a bore to a full solid roller.
    Obj cylinder(bool native) const {
        if (normals.size() < (native?6u:12u)) return {};
        V axis = V::Zero();
        for (const auto& n : normals) {
            const V a = normals.front().cross(n);
            if (a.squaredNorm() > axis.squaredNorm()) axis = a;
        }
        if (axis.squaredNorm() < .5) return {};
        axis.normalize();
        Eigen::Index major;
        axis.cwiseAbs().maxCoeff(&major);
        if (axis[major] < 0.) axis = -axis;
        for (const auto& n : normals) if (std::abs(n.dot(axis)) > 2.e-4) return {};
        const V u = axis.unitOrthogonal(), v = axis.cross(u);
        auto uv = [&](const V& d) { return P(d.dot(u),d.dot(v)); };
        Eigen::Matrix2d m = Eigen::Matrix2d::Zero();
        P rhs = P::Zero();
        for (const auto& p : points) {
            const P d = uv(p-mean);
            m += d*d.transpose();
            rhs += d*d.squaredNorm();
        }
        if (m.determinant() <= 1.e-10*m.trace()*m.trace()) return {};
        const P c = .5*(m.inverse()*rhs);
        const double r = std::sqrt(m.trace()/points.size()+c.squaredNorm());
        const double tol = std::max(9.e-7, r*2.e-4);
        if (r <= tol) return {};
        std::vector<double> angles;
        angles.reserve(points.size());
        for (size_t i=0; i<points.size(); ++i) {
            const P d = uv(points[i]-mean)-c;
            if (std::abs(d.norm()-r) > tol || d.dot(uv(normals[i/3])) <= 0.) return {};
            angles.push_back(std::atan2(d.y(),d.x()));
        }
        std::sort(angles.begin(),angles.end());
        double last = angles.back()-2.*std::acos(-1.);
        for (double angle : angles) {
            if (angle-last > (native?2.1:1.1)) return {};
            last = angle;
        }
        const auto ends = range(axis);
        if (!native && !complete(axis,ends,tol)) return {};
        const double mid = .5*(ends[0].toDouble()+ends[1].toDouble());
        const V center = mean+u*c.x()+v*c.y()+axis*(mid-axis.dot(mean));
        return {{"kind","cylinder"},{"axis",xyz(axis)},{"range",ends},{"center",xyz(center)},{"radius",r}};
    }

    Obj sphere(bool native) const {
        if (normals.size() < (native?6u:12u)) return {};
        Eigen::Matrix3d m = Eigen::Matrix3d::Zero();
        V rhs = V::Zero();
        for (const auto& p : points) {
            const V d = p-mean;
            m += d*d.transpose();
            rhs += d*d.squaredNorm();
        }
        if (m.determinant() <= 1.e-10*std::pow(m.trace(),3)) return {};
        const V c = mean+.5*(m.inverse()*rhs);
        const double r = std::sqrt(m.trace()/points.size()+(c-mean).squaredNorm());
        const double tol = std::max(9.e-7,r*2.e-4);
        if (r <= tol) return {};
        V lo = V::Zero(), hi = V::Zero();
        for (size_t i=0; i<points.size(); ++i) {
            const V d = points[i]-c;
            if (std::abs(d.norm()-r)>tol || d.dot(normals[i/3])<=0.) return {};
            lo = lo.cwiseMin(d);
            hi = hi.cwiseMax(d);
        }
        // A spherical cap is a bounded mesh, not a whole contact sphere.
        if (!native && (hi.minCoeff()<.90*r || lo.maxCoeff()>-.90*r || !complete(V::Zero(),{},tol))) return {};
        return {{"kind","sphere"},{"center",xyz(c)},{"radius",r}};
    }
};

Obj describe(const GeneralizedNode& body, int triangle, const Arr& ids, const Patch& patch,
             const Obj& named, bool reverse) {
    if (named["kind"]=="cylinder" || named["points"].toArray().size()>=2) {
        const int w = analysis::mechanismAxes(named["plane"])[2];
        const V axis = V::Unit(w);
        if (named["kind"]=="cylinder")
            return {{"kind","cylinder"},{"range",patch.range(axis)},{"axis",xyz(axis)},
                    {"center",named["center"]},{"radius",named["radius"]}};
        return {{"kind","extrusion"},{"range",patch.range(axis)},{"plane",named["plane"]},
                {"points",named["points"]},{"side",named["side"].toInt(1)*(reverse?-1:1)}};
    }
    if (patch.planar()) return {{"kind","plane"}};
    auto result = patch.cylinder(body.kind=="Cylinder");
    if (!result.isEmpty()) return result;
    result = patch.sphere(body.kind=="Sphere");
    if (!result.isEmpty()) return result;

    // Preserve an ordered section only when it spans the complete selected
    // patch with constant width. A slanted/trimmed boundary stays a mesh.
    static const QString sections[] = {"ZY","XZ","XY"};
    for (int w=0; w<3; ++w) {
        if (std::any_of(patch.normals.begin(),patch.normals.end(),
                        [w](const V& n){return std::abs(n[w])>1.e-5;})) continue;
        const auto ends = patch.range(V::Unit(w));
        const double lo = ends[0].toDouble(), hi = ends[1].toDouble();
        if (hi <= lo || std::any_of(patch.points.begin(),patch.points.end(),[&](const V& p){
            return p[w]>lo+1.e-8 && p[w]<hi-1.e-8;
        })) continue;
        auto f = contactFace(body,triangle,sections[w]);
        if (f["triangles"].toArray()!=ids || f["points"].toArray().size()<3) continue;
        return {{"kind","extrusion"},{"range",ends},{"plane",sections[w]},
                {"points",f["points"]},{"side",f["side"].toInt(1)*(reverse?-1:1)}};
    }
    return {{"kind","mesh"}};
}

struct Surface {
    Obj data;
    V center;
    int first;
    Surface(const GeneralizedNode& body, int triangle, bool reverse) {
        const auto named = namedContactFace(body,triangle);
        const auto ids = named.isEmpty()?contactSurfaceTriangles(body,triangle):named["triangles"].toArray();
        const Patch patch(body,ids,reverse);
        first = patch.first;
        data = describe(body,triangle,ids,patch,named,reverse);
        Arr vertices;
        for (const auto& p : patch.points) vertices.append(xyz(p));
        data["triangles"] = vertices;
        const auto c = data.value("center").toArray();
        center = c.size()==3 ? V(c[0].toDouble(),c[1].toDouble(),c[2].toDouble()) : patch.mean;
    }
};
} // namespace

QJsonObject surfaceDescription(const GeneralizedNode& body,int triangle) {
    auto face=Surface(body,triangle,false).data;
    face["triangleCount"]=face.take("triangles").toArray().size()/3;
    face["pointCount"]=face.take("points").toArray().size();
    return face;
}

QJsonArray contactHighlight(const GeneralizedNode& body,int triangle) {
    const auto named = namedContactFace(body,triangle);
    if (!named.isEmpty()) return named["triangles"].toArray();
    return contactSurfaceTriangles(body,triangle);
}

QJsonObject surfaceFromFaces(const GuiModel& m, int master, int first, int slave, int second,
                             double stiffness, double mu, bool reverse) {
    const auto* a = m.findGeneralizedNode(master);
    const auto* b = m.findGeneralizedNode(slave);
    if (!a || !b || master==slave) throw std::invalid_argument("请在两个不同刚体上各选择一个接触面。");
    if (!std::isfinite(stiffness) || stiffness<=0. || !std::isfinite(mu) || mu<0.)
        throw std::invalid_argument("请检查法向刚度和摩擦系数。");
    const Surface x(*a,first,reverse), y(*b,second,false);
    const Subnode* site = nullptr;
    double best = 1.e100;
    for (const auto& s : b->subnodes) if (s.active) {
        const double d = (s.preciseLocalCoord-y.center).squaredNorm();
        if (d<best) { site=&s; best=d; }
    }
    if (!site) throw std::invalid_argument("从面刚体需要至少一个有效子节点。");
    const Obj pick{{"master",first},{"slave",second},{"masterMesh",faceGeometryKey(*a)},
                   {"slaveMesh",faceGeometryKey(*b)},{"reverse",reverse},{"surface",true},
                   {"first",x.first},{"second",y.first}};
    return {{"rail",master},{"roller",slave},{"rollerSite",site->id},{"pick",pick},
            {"stiffness",stiffness},{"mu",mu},{"surfacePair",Obj{{"master",x.data},{"slave",y.data}}}};
}
} // namespace gt::model
