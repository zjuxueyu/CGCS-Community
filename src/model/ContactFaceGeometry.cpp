#include "model/ContactFaceGeometry.h"
#include "model/GuiModel.h"
#include "analysis/MechanismPlane.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>

namespace gt::model {
namespace {
using V = Eigen::Vector3d;
using P = Eigen::Vector2d;
using Indices = std::array<int, 3>;
using Patch = std::vector<int>;

QJsonArray xyz(const V& p) { return {p.x(), p.y(), p.z()}; }
QJsonArray ids(Patch faces) {
    std::sort(faces.begin(), faces.end());
    QJsonArray result;
    for (int i : faces) result.append(i);
    return result;
}

bool valid(const GeneralizedNode& b) {
    if (b.meshVertices.empty() || b.meshFaces.empty()) return false;
    for (const auto& p : b.meshVertices)
        if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) return false;
    for (const auto& face : b.meshFaces)
        for (int i : face)
            if (i < 0 || i >= int(b.meshVertices.size())) return false;
    return true;
}

// Mesh indices stay unchanged. Weld coincident corners only when establishing
// shared edges (STL and some CAD importers duplicate every triangle corner).
struct Hash {
    size_t operator()(const QVector3D& p) const {
        return qHashMulti(0, p.x(), p.y(), p.z());
    }
};

struct Mesh {
    const GeneralizedNode& body;
    const std::vector<Indices>& faces;
    int u, v, w;
    std::vector<Indices> neighbors;
    std::vector<V> vertices, normals;

    Mesh(const GeneralizedNode& b, Indices axes)
        : body(b), faces(b.meshFaces), u(axes[0]), v(axes[1]), w(axes[2]),
          neighbors(faces.size(), Indices{-1,-1,-1}) {
        std::unordered_map<QVector3D, int, Hash> weld;
        weld.reserve(b.meshVertices.size());
        std::vector<int> corner;
        for (const auto& p : b.meshVertices) {
            corner.push_back(weld.emplace(p, int(vertices.size())).first->second);
            vertices.emplace_back(p.x(), p.y(), p.z());
        }
        // Each edge has at most one traversable neighbor. Do not hop across
        // nonmanifold edges between coincident parts of an assembly.
        std::unordered_map<std::uint64_t, int> first;
        first.reserve(2 * faces.size());
        for (int i = 0; i < int(faces.size()); ++i) {
            const auto& f = faces[i];
            V n = (vertices[f[1]] - vertices[f[0]]).cross(vertices[f[2]] - vertices[f[0]]);
            // The built-in cuboid's triangles use inward winding.
            if (b.kind == "Cuboid") n = -n;
            normals.push_back(n.normalized());
            if (n.isZero(0.)) continue;
            for (int j = 0; j < 3; ++j) {
                const int a = corner[f[j]], c = corner[f[(j+1)%3]];
                const auto key = (std::uint64_t(std::min(a, c)) << 32) | std::uint32_t(std::max(a,c));
                auto [it, fresh] = first.emplace(key, 3*i+j);
                if (fresh) continue;
                int& edge = it->second;
                if (edge < 0) continue;
                int& other = neighbors[edge/3][edge%3];
                if (other >= 0) {
                    for (int& adj : neighbors[other]) if (adj == edge/3) adj = -1;
                    other = edge = -1;
                } else {
                    other = i;
                    neighbors[i][j] = edge/3;
                }
            }
        }
    }
    P project(const V& p) const { return {p[u],p[v]}; }
    bool wall(int i) const { return std::abs(normals[i][w]) < 1.e-5; }
    V centroid(int i) const {
        const auto& f = faces[i];
        return (vertices[f[0]] + vertices[f[1]] + vertices[f[2]]) / 3.;
    }
    Patch flood(int seed, auto accept) const {
        std::vector<char> used(faces.size());
        Patch queue{seed};
        used[seed] = 1;
        for (size_t k = 0; k < queue.size(); ++k) {
            const int i = queue[k];
            for (int j : neighbors[i]) if (j >= 0 && !used[j] && accept(i, j)) {
                queue.push_back(j);
                used[j] = 1;
            }
        }
        return queue;
    }

    // A closed cylindrical band has one radius at every axial station.
    // Fit in translated coordinates to retain accuracy on offset assemblies.
    // Require a complete revolution and outward normals to reject bores,
    // partial arcs, and the rounded ends of milled slots.
    bool cylinder(const Patch& band, const P& pick, V& center, double& radius) const {
        if (band.size() < 12) return false;
        double lo = std::numeric_limits<double>::infinity(), hi = -lo;
        P mean = P::Zero();
        for (int i : band) for (int j : faces[i]) {
            mean += project(vertices[j]);
            lo = std::min(lo, vertices[j][w]);
            hi = std::max(hi, vertices[j][w]);
        }
        mean /= 3. * band.size();
        Eigen::Matrix2d m = Eigen::Matrix2d::Zero();
        P rhs = P::Zero();
        for (int i : band) for (int j : faces[i]) {
            const P d = project(vertices[j]) - mean;
            m += d*d.transpose();
            rhs += d*d.squaredNorm();
        }
        if (hi <= lo || m.determinant() <= 1.e-10 * std::pow(m.trace(),2)) return false;
        const P c = mean + 0.5 * (m.inverse()*rhs);
        // Older projects quantized individual mesh coordinates to 1 µm.
        // Use the entire band, not a single triangle, for the fitted radius.
        const double r = std::sqrt(m.trace()/(3.*band.size()) + (c-mean).squaredNorm());
        const double tol = std::max(9.e-7, r*2.e-4);
        if (r <= tol || (pick-c).norm() > r+tol) return false;
        std::vector<double> angles;
        for (int i : band) {
            if ((project(centroid(i))-c).dot(project(normals[i])) <= 0.) return false;
            for (int j : faces[i]) {
                const P d = project(vertices[j])-c;
                if (std::abs(d.norm()-r) > tol) return false;
                angles.push_back(std::atan2(d.y(),d.x()));
            }
        }
        std::sort(angles.begin(), angles.end());
        double last = angles.back()-2.*std::acos(-1.);
        for (double a : angles) {
            if (a-last > 1.1) return false;
            last = a;
        }
        center[u] = c.x(); center[v] = c.y(); center[w] = .5*(lo+hi);
        radius = r;
        return true;
    }

    // If the user hits an end cap or a chamfer, find its outer rolling
    // surface through edge adjacency. Never search by proximity alone.
    QJsonObject wheel(int seed) const {
        const auto cap = flood(seed, [&](int, int j) { return !wall(seed) && !wall(j); });
        std::vector<char> tried(faces.size());
        QJsonObject best;
        const P pick = project(centroid(seed));
        auto tryBand = [&](int start) {
            if (start < 0 || tried[start] || !wall(start)) return;
            auto band = flood(start, [&](int i, int j) {
                return wall(j) && normals[i].dot(normals[j]) > .45;
            });
            for (int i : band) tried[i] = 1;
            V c;
            double r;
            if (!cylinder(band, pick, c, r) || r <= best["radius"].toDouble()) return;
            best = {{"kind","cylinder"}, {"center",xyz(c)}, {"radius",r}, {"triangles",ids(band)}};
        };
        if (wall(seed)) tryBand(seed);
        else for (int i : cap) for (int j : neighbors[i]) tryBand(j);
        return best;
    }

    Patch surface(int seed, bool planar = false) const {
        const auto& groups = body.meshFaceGroups;
        const bool grouped = groups.size() == faces.size() && groups[seed] >= 0;
        const auto& f = faces[seed];
        const double tol = std::max(1.e-8, 1.e-6*std::sqrt((vertices[f[1]]-vertices[f[0]])
                                             .cross(vertices[f[2]]-vertices[f[0]]).norm()));
        return flood(seed, [&](int i, int j) {
            if (grouped && groups[j] != groups[seed]) return false;
            if (planar || !wall(seed)) {
                if (normals[j].dot(normals[seed]) < 1.-1.e-8) return false;
                for (int k : faces[j])
                    if (std::abs((vertices[k]-vertices[f[0]]).dot(normals[seed])) > tol) return false;
                return true;
            }
            // Bound cumulative turning as well as the local crease angle:
            // a smooth end relief must not join opposite sides of a slot.
            return wall(j) && normals[i].dot(normals[j]) > .85 &&
                   normals[j].dot(normals[seed]) > .15;
        });
    }

    // Intersect the selected wall with a plane through the picked facet.
    // Following shared edges orders the samples even on a non-monotone path,
    // and avoids including a second disjoint stretch behind a bolt hole.
    QJsonArray profile(const Patch& patch, int& side) const {
        const int seed = patch.front();
        const auto& f = faces[seed];
        const double a = vertices[f[0]][w], b = vertices[f[1]][w], c = vertices[f[2]][w];
        const double cut = .5*(std::min({a,b,c}) + std::max({a,b,c}));
        std::vector<char> inside(faces.size());
        for (int i : patch) inside[i] = 1;
        auto crosses = [&](int i, int e) {
            return (vertices[faces[i][e]][w] < cut) != (vertices[faces[i][(e+1)%3]][w] < cut);
        };
        std::vector<P> path;
        for (int e = 0; e < 3; ++e) if (crosses(seed, e)) {
            std::reverse(path.begin(),path.end());
            int i = seed, edge = e;
            while (edge >= 0) {
                const auto& p = vertices[faces[i][edge]];
                const auto& q = vertices[faces[i][(edge+1)%3]];
                const P point = project(p + (q-p)*((cut-p[w])/(q[w]-p[w])));
                if (path.empty() || (path.back()-point).norm() > 1.e-12) path.push_back(point);
                const int next = neighbors[i][edge];
                if (next < 0 || !inside[next] || next == seed) break;
                inside[next] = 0;
                edge = -1;
                for (int k = 0; k < 3; ++k)
                    if (neighbors[next][k] != i && crosses(next,k)) edge = k;
                i = next;
            }
        }
        if (path.size() < 2) return {};
        if (path.front().x() > path.back().x() ||
            (path.front().x() == path.back().x() && path.front().y() > path.back().y()))
            std::reverse(path.begin(), path.end());
        const P d = path.back()-path.front();
        side = P(-d.y(),d.x()).dot(project(normals[seed])) >= 0. ? 1 : -1;
        QJsonArray points;
        for (size_t i = 0; i < path.size(); ++i) {
            if (i && i+1 < path.size()) {
                // Remove the artificial knot at the diagonal of a split quad.
                const P p = path[i]-path[i-1], q = path[i+1]-path[i];
                if (p.dot(q)>0. && std::abs(p.x()*q.y()-p.y()*q.x()) <= 1.e-12*(p+q).norm())
                    continue;
            }
            points.append(QJsonArray{path[i].x(),path[i].y()});
        }
        return points;
    }
};
} // namespace

QJsonObject contactMesh(const GeneralizedNode& body) {
    if (!valid(body)) return {};
    QJsonArray points, triangles;
    for (const auto& p : body.meshVertices) points.append(QJsonArray{p.x(),p.y(),p.z()});
    for (auto f : body.meshFaces) triangles.append(QJsonArray{f[0],f[1],f[2]});
    return {{"vertices",points},{"triangles",triangles}};
}

std::vector<int> contactSurfaceGroups(const GeneralizedNode& body) {
    if (!valid(body)) return {};
    const Mesh mesh(body, {0,1,2});
    const auto& group = body.meshFaceGroups;
    const bool grouped = group.size() == body.meshFaces.size();
    // A group is a CAD face, not a material. With a plain triangle soup
    // the dihedral angle separates a smooth strip from its end faces.
    const auto joined = [&](int i,int j) {
        if (grouped && (group[i]>=0 || group[j]>=0)) return group[j] == group[i];
        if (body.kind == "Sphere") return true;
        if (body.kind == "Cylinder") {
            // The native primitive has two axial vertices followed by its
            // rim pairs. Respect the designed band even at low display LOD.
            const auto band=[&](int f) {
                const auto& face=body.meshFaces[f];
                return face[0]>=2 && face[1]>=2 && face[2]>=2;
            };
            return band(i)==band(j);
        }
        return mesh.normals[i].dot(mesh.normals[j]) > .819152044; // 35 degrees
    };
    std::vector<int> result(body.meshFaces.size(),-1), queue;
    for (int seed=0; seed<int(result.size()); ++seed) {
        if (result[seed]>=0 || mesh.normals[seed].isZero(0.)) continue;
        result[seed]=seed;
        queue.clear();
        queue.push_back(seed);
        for (size_t k=0; k<queue.size(); ++k) {
            const int i=queue[k];
            for (int j : mesh.neighbors[i]) if (j>=0 && result[j]<0 && joined(i,j)) {
                result[j]=seed;
                queue.push_back(j);
            }
        }
    }
    return result;
}

QJsonArray contactSurfaceTriangles(const GeneralizedNode& body, int triangle) {
    if (triangle < 0 || triangle >= int(body.meshFaces.size())) return {};
    const auto groups=contactSurfaceGroups(body);
    if (groups.empty() || groups[triangle]<0) return {};
    QJsonArray result;
    for (int i=0; i<int(groups.size()); ++i)
        if (groups[i]==groups[triangle]) result.append(i);
    return result;
}

QJsonObject contactPlanarFace(const GeneralizedNode& body, int triangle, QString* error) {
    if (error) error->clear();
    if (triangle < 0 || triangle >= int(body.meshFaces.size()) || !valid(body)) {
        if (error) *error = QStringLiteral("刚体网格或拾取的面无效。");
        return {};
    }
    const Mesh mesh(body, {0,1,2});
    if (mesh.normals[triangle].isZero(0.)) {
        if (error) *error = QStringLiteral("拾取的三角面已退化，请重新点选。");
        return {};
    }
    return {{"kind","plane"}, {"normal",xyz(mesh.normals[triangle])}, {"points",QJsonArray{}},
            {"reversed",body.kind=="Cuboid"}, {"triangles",ids(mesh.surface(triangle,true))}};
}

QJsonObject contactFace(const GeneralizedNode& body, int triangle, const QString& plane, QString* error) {
    if (error) error->clear();
    auto fail = [error](const QString& message) {
        if (error) *error = message;
        return QJsonObject{};
    };
    if (triangle < 0 || triangle >= int(body.meshFaces.size()) || !valid(body))
        return fail(QStringLiteral("刚体网格或拾取的面无效。"));
    Indices axes;
    try { axes = analysis::mechanismAxes(plane); }
    catch (const std::invalid_argument&) { return fail(QStringLiteral("请选择有效的工作平面。")); }
    const Mesh mesh(body, axes);
    const V& n = mesh.normals[triangle];
    if (n.isZero(0.)) return fail(QStringLiteral("拾取的三角面已退化，请重新点选。"));
    auto result = mesh.wheel(triangle);
    result["normal"] = xyz(n);
    result["plane"] = plane.trimmed().toUpper();
    result["points"] = QJsonArray{};
    if (result.contains("center")) return result;
    const auto patch = mesh.surface(triangle);
    result["triangles"] = ids(patch);
    result["kind"] = "plane";
    if (mesh.wall(triangle)) {
        int side = 1;
        const auto points = mesh.profile(patch, side);
        result["points"] = points;
        result["side"] = side;
        if (points.size()>2) result["kind"] = "extrusion";
    }
    return result;
}

} // namespace gt::model
