#include "analysis/RigidContactGeometry.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <utility>

namespace gt::analysis {
namespace {
using Shape = RigidContactShape;
using Pose = RigidContactPose;
using Points = std::vector<Vec3>;
using Contacts = std::vector<SurfaceContact>;
using Triangle = std::array<int, 3>;
using Pair = std::pair<int, int>;

Vec3 world(const Pose& p, const Vec3& v) { return p.center + p.rotation * v; }

struct Bounds {
    Vec3 center, half;
    bool near(const Vec3& point, double margin) const {
        return ((point - center).cwiseAbs() - half).maxCoeff() <= margin;
    }
};

Bounds bounds(const Shape& s, const Pose& p) {
    return {world(p, s.boxCenter), p.rotation.cwiseAbs() * s.boxHalfExtent};
}

bool lexLess(const Vec3& a, const Vec3& b) {
    for (int i = 0; i < 3; ++i)
        if (a[i] != b[i]) return a[i] < b[i];
    return false;
}

// Start with four well-separated points. This also rejects sheets/lines and
// gives us a well-conditioned sphere fit, without assuming a centered mesh.
bool seed(const Points& v, Triangle& base, int& top, double eps) {
    auto farthest = [&](auto measure) {
        double best = eps;
        int hit = -1;
        for (int i = 0; i < int(v.size()); ++i) {
            const double x = measure(v[i] - v[0]);
            if (x > best) { best = x; hit = i; }
        }
        return hit;
    };
    base[0] = 0;
    base[1] = farthest([](const Vec3& d) { return d.norm(); });
    if (base[1] < 0) return false;
    const Vec3 edge = (v[base[1]] - v[0]).normalized();
    base[2] = farthest([&](const Vec3& d) { return d.cross(edge).norm(); });
    if (base[2] < 0) return false;
    const Vec3 normal = edge.cross(v[base[2]] - v[0]).normalized();
    top = farthest([&](const Vec3& d) { return std::abs(d.dot(normal)); });
    return top >= 0;
}

bool fitSphere(const Points& v, Triangle base, int top, const Points& source,
               const std::vector<Triangle>& triangles, Shape& s) {
    // Corners of boxes, drums, etc. may also be cospherical. Require a dense
    // shell with coverage on both sides of many directions, and no flat cap.
    if (v.size() < 24) return false;
    Eigen::Matrix3d m;
    m.row(0) = (v[base[1]] - v[0]).transpose();
    m.row(1) = (v[base[2]] - v[0]).transpose();
    m.row(2) = (v[top] - v[0]).transpose();
    const Vec3 c = v[0] + 0.5 * m.inverse() * m.rowwise().squaredNorm();
    const double r = (c - v[0]).norm();
    if (!(r > 0.) || !std::isfinite(r)) return false;
    for (const Vec3& p : v)
        if (std::abs((p - c).norm() - r) > 2.e-6 * r) return false;
    for (const Triangle& t : triangles) {
        const Vec3 a = source[t[0]], n = (source[t[1]] - a).cross(source[t[2]] - a);
        // Longitude seams and collapsed pole triangles carry no plane data.
        if (n.norm() <= 1.e-12*r*r) continue;
        if (std::abs(n.dot(a - c)) < .88 * r * n.norm()) return false;
    }
    for (int i = -1; i <= 1; ++i)
        for (int j = -1; j <= 1; ++j)
            for (int k = -1; k <= 1; ++k) {
                const Vec3 axis(i, j, k);
                const double threshold = .88 * r * axis.norm();
                if (std::none_of(v.begin(), v.end(), [&](const Vec3& p) {
                        return (p - c).dot(axis) >= threshold;
                    })) return false;
            }
    s.sphereCenter = s.boxCenter = c;
    s.sphereRadius = r;
    s.boxHalfExtent = Vec3::Constant(r);
    s.radius = c.norm() + r;
    s.minThickness = 2. * r;
    return true;
}

// Grow the convex hull by adding the most exposed point of an unfinished
// facet. The horizon is the set of edges belonging to just one visible face.
struct Facet {
    Triangle ids;
    Vec3 n;
    bool finished = false;
};

std::vector<Facet> hull(const Points& v, Triangle base, int top, double eps) {
    const Vec3 inside = (v[base[0]] + v[base[1]] + v[base[2]] + v[top]) * .25;
    std::vector<Facet> facets;
    auto append = [&](int a, int b, int c) {
        Vec3 n = (v[b]-v[a]).cross(v[c]-v[a]);
        if (n.norm() <= eps * (v[b]-v[a]).norm()) return;
        n.normalize();
        if (n.dot(inside-v[a]) > 0.) { std::swap(a, b); n = -n; }
        facets.push_back({{a,b,c}, n});
    };
    append(base[0], base[1], base[2]);
    for (int i = 0; i < 3; ++i) append(base[i], base[(i+1)%3], top);
    std::vector<bool> added(v.size());
    for (int i : base) added[i] = true;
    added[top] = true;
    for (;;) {
        auto face = std::find_if(facets.begin(), facets.end(), [](const auto& f) { return !f.finished; });
        if (face == facets.end()) break;
        int apex = -1;
        double best = eps;
        for (int i = 0; i < int(v.size()); ++i) {
            if (added[i]) continue;
            const double d = face->n.dot(v[i] - v[face->ids[0]]);
            if (d > best) { best = d; apex = i; }
        }
        if (apex < 0) {
            face->finished = true;
            continue;
        }
        added[apex] = true;
        std::map<Pair, int> horizon;
        std::erase_if(facets, [&](const Facet& f) {
            if (f.n.dot(v[apex] - v[f.ids[0]]) <= eps) return false;
            for (int i = 0; i < 3; ++i)
                ++horizon[std::minmax(f.ids[i], f.ids[(i+1)%3])];
            return true;
        });
        for (const auto& [edge, count] : horizon)
            if (count == 1) append(edge.first, edge.second, apex);
    }
    return facets;
}

// Monotone chain in a plane normal to n, discarding interior and collinear
// points (including internal edges of the input triangulation).
std::vector<int> polygon(const Points& v, const Facet& f, double eps) {
    const Vec3 u = f.n.unitOrthogonal(), w = f.n.cross(u);
    std::vector<int> ids;
    for (int i = 0; i < int(v.size()); ++i)
        if (std::abs(f.n.dot(v[i]-v[f.ids[0]])) <= eps) ids.push_back(i);
    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        const double x = v[a].dot(u), y = v[b].dot(u);
        return x != y ? x < y : v[a].dot(w) < v[b].dot(w);
    });
    std::vector<int> p;
    auto push = [&](int k, size_t start) {
        while (p.size() > start) {
            const Vec3 t = v[p.back()] - v[p[p.size()-2]];
            if (t.cross(v[k]-v[p.back()]).dot(f.n) > eps * t.norm()) break;
            p.pop_back();
        }
        p.push_back(k);
    };
    for (int i : ids) push(i, 1);
    const size_t lower = p.size();
    for (int j = int(ids.size()) - 2; j >= 0; --j) push(ids[j], lower);
    if (!p.empty()) p.pop_back();
    std::rotate(p.begin(), std::min_element(p.begin(), p.end()), p.end());
    return p;
}

bool finishHull(const Points& v, const std::vector<Facet>& facets, double eps, Shape& shape) {
    std::vector<int> lookup(v.size(), -1);
    for (const auto& f : facets) {
        if (std::any_of(shape.faces.begin(), shape.faces.end(), [&](const Shape::Face& g) {
                return (f.n - g.normal).squaredNorm() < 1.e-18;
            })) continue;
        auto ids = polygon(v, f, eps);
        if (ids.size() < 3) continue;
        for (int i : ids) lookup[i] = 0;
        if (std::any_of(shape.faces.begin(), shape.faces.end(), [&](const Shape::Face& g) {
                return ids == g.vertices;
            })) continue;
        // Imported CAD vertices are stored as floats. Use the area normal of
        // the complete face rather than the first, potentially sliver, triangle.
        Vec3 n = Vec3::Zero();
        const Vec3& p = v[ids.front()];
        for (size_t j = 2; j < ids.size(); ++j)
            n += (v[ids[j-1]]-p).cross(v[ids[j]]-p);
        if (n.norm() <= eps*eps) continue;
        shape.faces.push_back({n.normalized(), std::move(ids)});
    }
    if (shape.faces.size() < 4) return false;
    for (int i = 0; i < int(v.size()); ++i)
        if (lookup[i] == 0) {
            lookup[i] = int(shape.vertices.size());
            shape.vertices.push_back(v[i]);
        }
    std::map<Pair, Pair> adjacent;
    shape.minThickness = std::numeric_limits<double>::max();
    for (int i = 0; i < int(shape.faces.size()); ++i) {
        auto& f = shape.faces[i];
        for (int& j : f.vertices) j = lookup[j];
        int prev = f.vertices.back();
        for (int j : f.vertices) {
            const Pair key = std::minmax(prev, j);
            auto [it, inserted] = adjacent.try_emplace(key, i, -1);
            if (!inserted) {
                if (it->second.second != -1) return false;
                it->second.second = i;
            }
            prev = j;
        }
    }
    for (const auto& [edge, faces] : adjacent) {
        if (faces.second < 0) return false;
        shape.edges.push_back({edge.first, edge.second, faces.first, faces.second});
    }
    // The narrowest pair of parallel support planes can also touch opposing
    // edges. A centered inscribed ball gives a conservative lower bound for
    // the substep guard even in that case, and is exact for a box.
    Vec3 center = Vec3::Zero();
    for (const Vec3& p : shape.vertices) center += p;
    center /= double(shape.vertices.size());
    for (const auto& f : shape.faces) {
        const double inset = f.normal.dot(shape.vertices[f.vertices.front()]-center);
        shape.minThickness = std::min(shape.minThickness,2.*inset);
    }
    return shape.minThickness > eps;
}

// Compare the source triangles against supporting planes. Do not depend on
// input winding, UV seams, or coincident vertices in imported CAD meshes.
bool hasConcavity(const Points& source, const std::vector<Triangle>& triangles,
                  const Shape& s, double eps) {
    for (const auto& t : triangles) {
        const Vec3 p = source[t[0]];
        const Vec3 n = (source[t[1]]-p).cross(source[t[2]]-p);
        if (n.squaredNorm() <= eps*eps*eps*eps) continue;
        double dist = n.norm()*eps;
        bool left = false, right = false;
        for (const auto& v : s.vertices) {
            const double x = n.dot(v-p);
            left |= x < -dist;
            right |= x > dist;
            if (left && right) return true;
        }
    }
    return false;
}

Vec3 closestOnSegment(const Vec3& x, const Vec3& a, const Vec3& b) {
    const Vec3 d = b-a;
    return a + d * std::clamp(d.dot(x-a)/d.squaredNorm(), 0., 1.);
}

SurfaceContact pointPoly(const Vec3& x, const Shape& b) {
    double gap = -std::numeric_limits<double>::infinity();
    const Shape::Face* face = nullptr;
    for (const auto& f : b.faces) {
        const double g = f.normal.dot(x - b.vertices[f.vertices[0]]);
        if (g > gap) { gap = g; face = &f; }
    }
    const Vec3 projected = x - gap * face->normal;
    // The nearest face of an interior point always contains its projection.
    bool outside = false;
    Vec3 prev = b.vertices[face->vertices.back()];
    for (int i : face->vertices) {
        const auto& p = b.vertices[i];
        if ((p-prev).cross(projected-prev).dot(face->normal) < 0.) { outside = true; break; }
        prev = p;
    }
    if (gap <= 0. || !outside) return {x, projected, face->normal};

    // A point outside the polygon can be closest to an edge on another face.
    Vec3 nearest = b.vertices[0];
    double best = (x-nearest).squaredNorm();
    for (auto e : b.edges) {
        const Vec3 p = closestOnSegment(x, b.vertices[e.a], b.vertices[e.b]);
        const double d2 = (x-p).squaredNorm();
        if (d2 < best) { best = d2; nearest = p; }
    }
    return {x, nearest, (x-nearest).normalized()};
}

Contacts ballContact(const Vec3& center, double radius, const Shape& b, const Pose& pb, double margin) {
    SurfaceContact c;
    if (b.sphereRadius > 0.) {
        const Vec3 p = world(pb, b.sphereCenter);
        const Vec3 d = center-p;
        const double len = d.norm();
        if (len > margin + radius + b.sphereRadius) return {};
        c.normal = len > 0. ? Vec3(d/len) : Vec3(1.,0.,0.);
        c.pointB = p + b.sphereRadius * c.normal;
    } else {
        if (b.faces.empty()) return {};
        const auto near = pointPoly(pb.rotation.transpose() * (center-pb.center), b);
        c.normal = pb.rotation * near.normal;
        c.pointB = world(pb, near.pointB);
    }
    c.pointA = center - radius*c.normal;
    if ((c.pointA-c.pointB).dot(c.normal) > margin) return {};
    return {c};
}

// Reduce a polygon to the deepest point, the widest opposite point and one
// extreme on either side of that diagonal. Preserve the polygon's cyclic order.
Contacts reduce(const Contacts& in, double eps) {
    Contacts unique;
    for (const auto& c : in) {
        auto prev = std::find_if(unique.begin(), unique.end(), [&](const SurfaceContact& old) {
            return (old.pointA-c.pointA).squaredNorm() <= eps*eps &&
                   (old.pointB-c.pointB).squaredNorm() <= eps*eps;
        });
        if (prev == unique.end()) unique.push_back(c);
    }
    if (unique.size() <= 4) return unique;
    const Vec3 n = unique[0].normal;
    auto extreme = [&](auto score) {
        int index = 0;
        double best = score(unique[0]);
        for (int i = 1; i < int(unique.size()); ++i) {
            const double x = score(unique[i]);
            if (x > best + eps) { best = x; index = i; }
        }
        return index;
    };
    int a = extreme([&](const SurfaceContact& c) { return n.dot(c.pointB-c.pointA); });
    const double deepest = n.dot(unique[a].pointB-unique[a].pointA);
    int b = extreme([&](const SurfaceContact& c) { return n.cross(c.pointA-unique[a].pointA).norm(); });
    if (a == b) return {unique[a]};
    // A small yaw between two equal squares puts every other clip vertex
    // near an edge midpoint. Among equal-depth candidates, prefer the two
    // ends of a diameter instead of the first vertex produced by clipping.
    a = extreme([&](const SurfaceContact& c) {
        return n.dot(c.pointB-c.pointA) >= deepest-eps
            ? n.cross(c.pointA-unique[b].pointA).norm() : -2.*eps;
    });
    const Vec3 origin = unique[a].pointA;
    b = extreme([&](const SurfaceContact& c) { return n.cross(c.pointA-origin).norm(); });
    const Vec3 perp = n.cross(unique[b].pointA-origin).normalized();
    const int c = extreme([&](const SurfaceContact& p) { return perp.dot(p.pointA-origin); });
    const int d = extreme([&](const SurfaceContact& p) { return -perp.dot(p.pointA-origin); });
    Contacts out;
    for (int i = 0; i < int(unique.size()); ++i)
        if (i == a || i == b || i == c || i == d) out.push_back(unique[i]);
    return out;
}

struct WorldHull {
    const Shape& shape;
    Points v, n;
    WorldHull(const Shape& s, const Pose& p): shape(s) {
        v.reserve(s.vertices.size());
        n.reserve(s.faces.size());
        for (const auto& q : s.vertices) v.push_back(world(p, q));
        for (const auto& f : s.faces) n.push_back(p.rotation*f.normal);
    }
};

struct Axis {
    double gap = -std::numeric_limits<double>::infinity();
    Vec3 direction = Vec3::Zero(); // outward normal of the reference face or edge
    int face = -1;
    bool reverse = false;
    int edgeA = -1, edgeB = -1;
};

bool testFaces(const WorldHull& ref, const WorldHull& inc, bool reverse,
               double margin, double eps, Axis& hit) {
    for (int i = 0; i < int(ref.n.size()); ++i) {
        const auto& n = ref.n[i];
        const Vec3& p = ref.v[ref.shape.faces[i].vertices[0]];
        double gap = std::numeric_limits<double>::infinity();
        for (const auto& q : inc.v) gap = std::min(gap, n.dot(q-p));
        if (gap > margin) return false;
        if (gap > hit.gap + eps) hit = {gap, n, i, reverse};
    }
    return true;
}

// Edge normals must lie in the outward cone of each edge. This prunes
// non-supporting edge pairs without an extra vertex scan for every pair.
bool inCone(const WorldHull& body, const Shape::Edge& edge, const Vec3& x) {
    const auto& a = body.n[edge.faceA];
    const auto& b = body.n[edge.faceB];
    const double d = a.dot(b), u = a.dot(x), v = b.dot(x);
    return u >= d*v - 1.e-13 && v >= d*u - 1.e-13;
}

bool testEdges(const WorldHull& a, const WorldHull& b, double margin, double eps, Axis& hit) {
    for (int i = 0; i < int(a.shape.edges.size()); ++i) {
        const auto& e = a.shape.edges[i];
        const Vec3 da = (a.v[e.b] - a.v[e.a]).normalized();
        for (int j = 0; j < int(b.shape.edges.size()); ++j) {
            const auto& f = b.shape.edges[j];
            const Vec3 db = b.v[f.b] - b.v[f.a];
            Vec3 n = da.cross(db);
            const double len = n.norm();
            if (len <= 1.e-10*db.norm()) continue;
            n /= len;
            if (n.dot(a.n[e.faceA] + a.n[e.faceB]) < 0.) n = -n;
            if (!inCone(a,e,n) || !inCone(b,f,-n)) continue;
            const double gap = n.dot(b.v[f.a]-a.v[e.a]);
            if (gap > margin) return false;
            // A face manifold wins a numerical tie against a single edge.
            if (gap > hit.gap + eps) hit = {gap,n,-1,false,i,j};
        }
    }
    return true;
}

Contacts clipFace(const WorldHull& ref, const WorldHull& inc, const Axis& hit,
                  double margin, double eps) {
    const Vec3 n = hit.direction;
    const auto& face = ref.shape.faces[hit.face].vertices;
    const Vec3& origin = ref.v[face.front()];
    // Use an incident face that actually contains a support point. The most
    // anti-parallel plane alone need not do so on an irregular polyhedron.
    int incident = -1;
    double best = 2.;
    for (int i = 0; i < int(inc.n.size()); ++i) {
        const double alignment = inc.n[i].dot(n);
        if (alignment >= best) continue;
        for (int k : inc.shape.faces[i].vertices)
            if (n.dot(inc.v[k]-origin) <= hit.gap+eps) {
                incident = i;
                best = alignment;
                break;
            }
    }
    if (incident < 0) return {};
    Points poly, work;
    for (int i : inc.shape.faces[incident].vertices) poly.push_back(inc.v[i]);
    Vec3 start = ref.v[face.back()];
    for (int i : face) {
        if (poly.empty()) return {};
        const Vec3& end = ref.v[i];
        const Vec3 inward = n.cross(end-start).normalized();
        work.clear();
        Vec3 last = poly.back();
        double h = inward.dot(last-start);
        for (const Vec3& p : poly) {
            const double k = inward.dot(p-start);
            if ((h < -eps) != (k < -eps))
                work.push_back(last + std::clamp(h/(h-k),0.,1.) * (p-last));
            if (k >= -eps) work.push_back(p);
            last = p;
            h = k;
        }
        poly.swap(work);
        start = end;
    }
    Contacts contacts;
    for (const auto& x : poly) {
        const double gap = n.dot(x-origin);
        if (gap > margin) continue;
        const Vec3 y = x - gap*n;
        if (hit.reverse) contacts.push_back({x,y,n});
        else contacts.push_back({y,x,-n});
    }
    return reduce(contacts,eps);
}

// Closest points on nonparallel supporting lines, provided both witnesses
// lie on the finite segments. The two parameters use the same cross product.
bool edgeWitness(const Vec3& p, const Vec3& a, const Vec3& q, const Vec3& b, Vec3& x, Vec3& y) {
    const Vec3 u = a-p, v = b-q, c = u.cross(v);
    const double d = c.squaredNorm();
    if (d <= 1.e-20*u.squaredNorm()*v.squaredNorm()) return false;
    const double s = (q-p).cross(v).dot(c)/d;
    const double t = (q-p).cross(u).dot(c)/d;
    if (s < -1.e-9 || t < -1.e-9 || s > 1.+1.e-9 || t > 1.+1.e-9) return false;
    x = p + std::clamp(s,0.,1.)*u;
    y = q + std::clamp(t,0.,1.)*v;
    return true;
}

// A positive SAT separation is only a lower bound on Euclidean distance.
// Disjoint face projections within a skin need the nearest edge/vertex pair.
Contacts closestEdges(const WorldHull& a, const WorldHull& b, double margin, double eps) {
    double best = margin;
    Contacts contacts;
    auto accept = [&](const Vec3& x, const Vec3& y) {
        const double d = (x-y).norm();
        if (d > margin || d > best+eps || d == 0.) return;
        if (d < best-eps) contacts.clear();
        best = std::min(best,d);
        contacts.push_back({x,y,(x-y)/d});
    };
    for (const auto& e : a.shape.edges) {
        const auto& p = a.v[e.a];
        const auto& r = a.v[e.b];
        for (const auto& f : b.shape.edges) {
            const auto& q = b.v[f.a];
            const auto& s = b.v[f.b];
            Vec3 x,y;
            if (edgeWitness(p,r,q,s,x,y)) accept(x,y);
            accept(p,closestOnSegment(p,q,s));
            accept(r,closestOnSegment(r,q,s));
            accept(closestOnSegment(q,p,r),q);
            accept(closestOnSegment(s,p,r),s);
        }
    }
    return reduce(contacts,eps);
}
} // namespace

bool buildRigidContactShape(const std::vector<Vec3>& vertices, const std::vector<std::array<int,3>>& faces,
                            RigidContactShape& out) {
    out = {};
    if (vertices.size() < 4) return false;
    Shape s;
    Vec3 lo = vertices.front(), hi = lo;
    for (const auto& p : vertices) {
        if (!p.allFinite()) return false;
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
        s.radius = std::max(s.radius,p.norm());
    }
    for (Triangle t : faces)
        for (int i : t)
            if (i < 0 || i >= int(vertices.size())) return false;
    s.boxCenter = .5*(lo+hi);
    s.boxHalfExtent = .5*(hi-lo);
    const double eps = (hi-lo).norm()*1.e-10;
    Points unique = vertices;
    std::sort(unique.begin(), unique.end(), lexLess);
    unique.erase(std::unique(unique.begin(), unique.end(), [&](const Vec3& p, const Vec3& q) {
        return (p-q).squaredNorm() <= eps*eps;
    }),unique.end());
    Triangle base;
    int top;
    if (unique.size() < 4 || !seed(unique,base,top,eps)) return false;
    if (!fitSphere(unique,base,top,vertices,faces,s)) {
        const auto facets = hull(unique,base,top,eps);
        // Allow a few ulps of float roundoff on rotated CAD faces. Require
        // watertight adjacency, falling back to exact facets for thin features.
        const double planeTol = (hi-lo).norm()*2.e-7;
        const Shape boundsOnly = s;
        if (!finishHull(unique,facets,planeTol,s)) {
            s = boundsOnly;
            if (!finishHull(unique,facets,eps,s)) return false;
        }
        s.convexified = hasConcavity(vertices,faces,s,planeTol);
    }
    out = std::move(s);
    return true;
}

std::vector<SurfaceContact> nodeSurfaceContacts(const Vec3& pointA, const RigidContactShape& b,
                                               const RigidContactPose& pb, double margin) {
    if (!bounds(b,pb).near(pointA,margin)) return {};
    return ballContact(pointA,0.,b,pb,margin);
}

std::vector<SurfaceContact> groundSurfaceContacts(const RigidContactShape& a, const RigidContactPose& pa,
                                                 double groundZ, double margin) {
    const auto box = bounds(a,pa);
    if (box.center.z()-box.half.z() > groundZ+margin) return {};
    Contacts points;
    const auto add = [&](const Vec3& p) {
        if (p.z() <= groundZ+margin) points.push_back({p,{p.x(),p.y(),groundZ},{0.,0.,1.}});
    };
    if (a.sphereRadius > 0.) add(world(pa,a.sphereCenter)-Vec3(0.,0.,a.sphereRadius));
    else for (const auto& v : a.vertices) add(world(pa,v));
    return reduce(points,1.e-9*a.boxHalfExtent.norm());
}

std::vector<SurfaceContact> rigidSurfaceContacts(const RigidContactShape& a, const RigidContactPose& pa,
                                                const RigidContactShape& b, const RigidContactPose& pb,
                                                double margin) {
    const auto x = bounds(a,pa), y = bounds(b,pb);
    if (((x.center-y.center).cwiseAbs()-x.half-y.half).maxCoeff() > margin) return {};
    if (a.sphereRadius > 0.) return ballContact(world(pa,a.sphereCenter),a.sphereRadius,b,pb,margin);
    if (b.sphereRadius > 0.) {
        auto c = ballContact(world(pb,b.sphereCenter),b.sphereRadius,a,pa,margin);
        for (auto& hit : c) { std::swap(hit.pointA,hit.pointB); hit.normal = -hit.normal; }
        return c;
    }
    if (a.faces.empty() || b.faces.empty()) return {};
    const double eps = 1.e-9 * std::min(a.boxHalfExtent.norm(),b.boxHalfExtent.norm());
    const WorldHull A(a,pa), B(b,pb);
    Axis hit;
    if (!testFaces(A,B,false,margin,eps,hit) || !testFaces(B,A,true,margin,eps,hit) ||
        !testEdges(A,B,margin,eps,hit)) return {};
    if (hit.face >= 0) {
        auto contacts = hit.reverse ? clipFace(B,A,hit,margin,eps) : clipFace(A,B,hit,margin,eps);
        if (!contacts.empty()) return contacts;
    } else {
        const auto& e = a.edges[hit.edgeA];
        const auto& f = b.edges[hit.edgeB];
        Vec3 p,q;
        if (edgeWitness(A.v[e.a],A.v[e.b],B.v[f.a],B.v[f.b],p,q)) return {{p,q,-hit.direction}};
    }
    return closestEdges(A,B,margin,eps);
}

} // namespace gt::analysis
