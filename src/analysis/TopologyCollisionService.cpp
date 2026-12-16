#include "analysis/TopologyCollisionService.h"

#include <fcl/fcl.h>

#include <QVector3D>

#include "model/GeneralizedNodeMeshBuilder.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <unordered_map>
#include <vector>

namespace {

using gt::math::Vector3;
using gt::model::GeneralizedNode;

using FclVector3 = fcl::Vector3d;
using FclTransform3 = fcl::Transform3d;
using FclTriangle = fcl::Triangle;
using FclBvhModel = fcl::BVHModel<fcl::OBBRSSd>;

constexpr double kDirectionTolerance = 1.0e-12;
constexpr double kMeshTolerance = 1.0e-10;
// Share of a body's size, measured from an anchor: where a body has no inside a member may graze
// it this far along; on a solid it caps how far an anchor may sit off the tessellation.
constexpr double kOwnerTrimFraction = 0.02;
// Relative size of floating-point noise in the (single precision) body meshes.
constexpr double kMeshNoise = 1.0e-6;
// Barycentric slack for segment hits, so that a segment through a mesh edge is never missed.
constexpr double kEdgeSlack = 1.0e-9;
constexpr int kLeafTriangles = 4;
// Facets meeting at more than this turn are a sharp edge of the shape, not a tessellated curve
// (the geometry tab tessellates curves at 8°–20°, at most 45° for very large solids).
constexpr double kSharpTurn = 50.0 * std::numbers::pi / 180.0;

FclVector3 toFclVector(const Vector3& value) {
    return FclVector3(value(0), value(1), value(2));
}

FclTransform3 segmentTransform(const Vector3& a, const Vector3& b) {
    FclTransform3 transform = FclTransform3::Identity();
    const Vector3 delta = b - a;
    const double length = delta.norm();
    const Vector3 axisZ = length > kDirectionTolerance ? Vector3(delta / length) : Vector3(0.0, 0.0, 1.0);

    Vector3 helper = std::abs(axisZ.dot(Vector3::UnitX())) < 0.9 ? Vector3::UnitX() : Vector3::UnitY();
    Vector3 axisX = helper - helper.dot(axisZ) * axisZ;
    if (axisX.norm() <= kDirectionTolerance) {
        helper = Vector3::UnitZ();
        axisX = helper - helper.dot(axisZ) * axisZ;
    }
    axisX = axisX.norm() <= kDirectionTolerance ? Vector3(Vector3::UnitX()) : Vector3(axisX.normalized());
    const Vector3 axisY = axisZ.cross(axisX).normalized();

    fcl::Matrix3d rotation;
    rotation.col(0) = toFclVector(axisX);
    rotation.col(1) = toFclVector(axisY);
    rotation.col(2) = toFclVector(axisZ);
    transform.linear() = rotation;
    transform.translation() = 0.5 * (toFclVector(a) + toFclVector(b));
    return transform;
}

// The body's surface: its mesh, else the hull of its subnodes (fromSubnodes). Faces keep every
// valid index triple (degenerate ones included) so that the closedness count sees the whole
// surface.
bool meshOfNode(const GeneralizedNode& node,
                std::vector<Vector3>* points,
                std::vector<std::array<int, 3>>* faces,
                bool* fromSubnodes) {
    const std::vector<QVector3D>* meshVertices = &node.meshVertices;
    const std::vector<std::array<int, 3>>* meshFaces = &node.meshFaces;
    std::vector<QVector3D> fallbackVertices;
    std::vector<std::array<int, 3>> fallbackFaces;

    *fromSubnodes = meshVertices->empty() || meshFaces->empty();
    if (*fromSubnodes) {
        if (!gt::model::buildFallbackMeshFromSubnodes(node, &fallbackVertices, &fallbackFaces)) {
            return false;
        }
        meshVertices = &fallbackVertices;
        meshFaces = &fallbackFaces;
    }

    points->reserve(meshVertices->size());
    for (const QVector3D& vertex : *meshVertices) {
        points->push_back(Vector3(vertex.x(), vertex.y(), vertex.z()));
    }
    const int vertexCount = static_cast<int>(meshVertices->size());
    faces->reserve(meshFaces->size());
    for (const auto& face : *meshFaces) {
        if (std::all_of(face.begin(), face.end(), [&](int index) { return index >= 0 && index < vertexCount; })) {
            faces->push_back(face);
        }
    }
    return !faces->empty();
}

// One index per distinct position (STL meshes repeat the corners of every triangle).
std::vector<int> weldedIndices(const std::vector<Vector3>& points) {
    std::map<std::array<double, 3>, int> indexOf;
    std::vector<int> welded(points.size());
    for (std::size_t k = 0; k < points.size(); ++k) {
        welded[k] = indexOf.emplace(std::array<double, 3>{points[k](0), points[k](1), points[k](2)}, static_cast<int>(indexOf.size()))
                        .first->second;
    }
    return welded;
}

std::uint64_t edgeKey(int a, int b) {
    const auto [low, high] = std::minmax(a, b);
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(low)) << 32) | static_cast<std::uint32_t>(high);
}

// Closed when every welded edge is shared by an even number of faces. Only a closed mesh has
// an inside.
bool meshIsClosed(const std::vector<int>& welded, const std::vector<std::array<int, 3>>& faces) {
    std::unordered_map<std::uint64_t, int> edgeUses;
    for (const auto& face : faces) {
        for (int corner = 0; corner < 3; ++corner) {
            const int a = welded[static_cast<std::size_t>(face[static_cast<std::size_t>(corner)])];
            const int b = welded[static_cast<std::size_t>(face[static_cast<std::size_t>((corner + 1) % 3)])];
            if (a != b) {
                ++edgeUses[edgeKey(a, b)];
            }
        }
    }
    return faces.size() >= 4 && !edgeUses.empty()
        && std::all_of(edgeUses.begin(), edgeUses.end(), [](const auto& entry) { return entry.second % 2 == 0; });
}

// Per triangle, how far the smooth surface it stands for may lie off it: across an edge where
// the neighbour turns by φ (a curved edge, not a sharp one) a chord of width w misses the arc
// by about w·φ/8. Planar regions and sharp edges give zero.
std::vector<double> chordHeights(const std::vector<Vector3>& points,
                                 const std::vector<int>& welded,
                                 const std::vector<std::array<int, 3>>& triangles) {
    std::vector<Vector3> normals(triangles.size());
    std::vector<double> doubleAreas(triangles.size());
    struct EdgeTriangles {
        int first = -1;
        int second = -1;
        int count = 0;
        double length = 0.0;
    };
    std::unordered_map<std::uint64_t, EdgeTriangles> edges;
    for (std::size_t k = 0; k < triangles.size(); ++k) {
        const auto& triangle = triangles[k];
        const Vector3 normal = (points[static_cast<std::size_t>(triangle[1])] - points[static_cast<std::size_t>(triangle[0])])
                                   .cross(points[static_cast<std::size_t>(triangle[2])] - points[static_cast<std::size_t>(triangle[0])]);
        doubleAreas[k] = normal.norm();
        normals[k] = normal / doubleAreas[k];
        for (int corner = 0; corner < 3; ++corner) {
            const int a = triangle[static_cast<std::size_t>(corner)];
            const int b = triangle[static_cast<std::size_t>((corner + 1) % 3)];
            EdgeTriangles& edge = edges[edgeKey(welded[static_cast<std::size_t>(a)], welded[static_cast<std::size_t>(b)])];
            (edge.count == 0 ? edge.first : edge.second) = static_cast<int>(k);
            ++edge.count;
            edge.length = (points[static_cast<std::size_t>(a)] - points[static_cast<std::size_t>(b)]).norm();
        }
    }
    std::vector<double> heights(triangles.size(), 0.0);
    for (const auto& [key, edge] : edges) {
        if (edge.count != 2 || !(edge.length > 0.0)) {
            continue;
        }
        const std::size_t a = static_cast<std::size_t>(edge.first);
        const std::size_t b = static_cast<std::size_t>(edge.second);
        const double turn = std::atan2(normals[a].cross(normals[b]).norm(), normals[a].dot(normals[b]));
        if (!(turn < kSharpTurn)) {
            continue;
        }
        const double height = std::min(doubleAreas[a], doubleAreas[b]) / edge.length * turn / 8.0;
        heights[a] = std::max(heights[a], height);
        heights[b] = std::max(heights[b], height);
    }
    return heights;
}

bool segmentBoxOverlap(const Vector3& a, const Vector3& b, double pad, const Vector3& lo, const Vector3& hi) {
    const Vector3 segLo = a.cwiseMin(b).array() - pad;
    const Vector3 segHi = a.cwiseMax(b).array() + pad;
    return (segLo.array() <= hi.array()).all() && (segHi.array() >= lo.array()).all();
}

// Distance between the segments p1-q1 and p2-q2 (closest points clamped to both segments).
double segmentDistance(const Vector3& p1, const Vector3& q1, const Vector3& p2, const Vector3& q2) {
    const Vector3 d1 = q1 - p1;
    const Vector3 d2 = q2 - p2;
    const Vector3 r = p1 - p2;
    const double a = d1.squaredNorm();
    const double e = d2.squaredNorm();
    const double f = d2.dot(r);
    double s = 0.0;
    double t = 0.0;
    if (a <= kDirectionTolerance && e <= kDirectionTolerance) {
        return r.norm();
    }
    if (a <= kDirectionTolerance) {
        t = std::clamp(f / e, 0.0, 1.0);
    } else {
        const double c = d1.dot(r);
        if (e <= kDirectionTolerance) {
            s = std::clamp(-c / a, 0.0, 1.0);
        } else {
            const double b = d1.dot(d2);
            const double denominator = a * e - b * b;
            s = denominator > kDirectionTolerance * a * e ? std::clamp((b * f - c * e) / denominator, 0.0, 1.0) : 0.0;
            t = (b * s + f) / e;
            if (t < 0.0) {
                t = 0.0;
                s = std::clamp(-c / a, 0.0, 1.0);
            } else if (t > 1.0) {
                t = 1.0;
                s = std::clamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    return ((p1 + s * d1) - (p2 + t * d2)).norm();
}

// Whether the line origin + t·direction meets the box for some t in [tMin, tMax].
bool lineHitsBox(const Vector3& lo, const Vector3& hi, const Vector3& origin, const Vector3& direction, double tMin, double tMax) {
    for (int axis = 0; axis < 3; ++axis) {
        if (direction(axis) == 0.0) {
            if (origin(axis) < lo(axis) || origin(axis) > hi(axis)) {
                return false;
            }
            continue;
        }
        double t0 = (lo(axis) - origin(axis)) / direction(axis);
        double t1 = (hi(axis) - origin(axis)) / direction(axis);
        if (t0 > t1) {
            std::swap(t0, t1);
        }
        tMin = std::max(tMin, t0);
        tMax = std::min(tMax, t1);
        if (tMin > tMax) {
            return false;
        }
    }
    return true;
}

// Möller–Trumbore; lines parallel to the triangle never hit it.
bool lineHitsTriangle(const Vector3& origin,
                      const Vector3& direction,
                      const Vector3& p0,
                      const Vector3& p1,
                      const Vector3& p2,
                      double slack,
                      double* t) {
    const Vector3 e1 = p1 - p0;
    const Vector3 e2 = p2 - p0;
    const Vector3 p = direction.cross(e2);
    const double det = e1.dot(p);
    if (std::abs(det) <= kDirectionTolerance * e1.norm() * e2.norm() * direction.norm()) {
        return false;
    }
    const Vector3 s = origin - p0;
    const double u = s.dot(p) / det;
    if (u < -slack || u > 1.0 + slack) {
        return false;
    }
    const Vector3 q = s.cross(e1);
    const double v = direction.dot(q) / det;
    if (v < -slack || u + v > 1.0 + slack) {
        return false;
    }
    *t = e2.dot(q) / det;
    return true;
}

// Closest point of the triangle to p (Ericson, Real-Time Collision Detection 5.1.5).
Vector3 closestPointOnTriangle(const Vector3& p, const Vector3& a, const Vector3& b, const Vector3& c) {
    const Vector3 ab = b - a;
    const Vector3 ac = c - a;
    const Vector3 ap = p - a;
    const double d1 = ab.dot(ap);
    const double d2 = ac.dot(ap);
    if (d1 <= 0.0 && d2 <= 0.0) {
        return a;
    }
    const Vector3 bp = p - b;
    const double d3 = ab.dot(bp);
    const double d4 = ac.dot(bp);
    if (d3 >= 0.0 && d4 <= d3) {
        return b;
    }
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        return a + (d1 / (d1 - d3)) * ab;
    }
    const Vector3 cp = p - c;
    const double d5 = ab.dot(cp);
    const double d6 = ac.dot(cp);
    if (d6 >= 0.0 && d5 <= d6) {
        return c;
    }
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        return a + (d2 / (d2 - d6)) * ac;
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        return b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b);
    }
    const double denominator = 1.0 / (va + vb + vc);
    return a + ab * (vb * denominator) + ac * (vc * denominator);
}

double boxDistanceSquared(const Vector3& p, const Vector3& lo, const Vector3& hi) {
    return (lo - p).cwiseMax(p - hi).cwiseMax(0.0).squaredNorm();
}

// Bounding-box tree over a body's triangles: segment hits, ray parity, point distance and the
// largest chord height near a point.
class TriangleTree {
public:
    void build(std::vector<Vector3> points, std::vector<std::array<int, 3>> triangles, std::vector<double> heights, double pad) {
        points_ = std::move(points);
        triangles_ = std::move(triangles);
        heights_ = std::move(heights);
        pad_ = pad;
        order_.resize(triangles_.size());
        centroids_.resize(triangles_.size());
        for (std::size_t k = 0; k < triangles_.size(); ++k) {
            order_[k] = static_cast<int>(k);
            centroids_[k] = (point(k, 0) + point(k, 1) + point(k, 2)) / 3.0;
        }
        nodes_.clear();
        if (!triangles_.empty()) {
            buildNode(0, static_cast<int>(triangles_.size()));
        }
        centroids_.clear();
        centroids_.shrink_to_fit();
    }

    // Parameters s in [0, 1] at which a + s (b - a) meets a triangle.
    void segmentHits(const Vector3& a, const Vector3& b, std::vector<double>* hits) const {
        const Vector3 direction = b - a;
        visitLine(a, direction, -kEdgeSlack, 1.0 + kEdgeSlack, [&](int triangle) {
            double t = 0.0;
            if (lineHitsTriangle(a, direction, point(triangle, 0), point(triangle, 1), point(triangle, 2), kEdgeSlack, &t)
                && t >= -kEdgeSlack && t <= 1.0 + kEdgeSlack) {
                hits->push_back(std::clamp(t, 0.0, 1.0));
            }
        });
    }

    // Number of triangles crossed by the ray p + t·direction, t > 0.
    int rayHits(const Vector3& p, const Vector3& direction) const {
        int count = 0;
        visitLine(p, direction, 0.0, std::numeric_limits<double>::infinity(), [&](int triangle) {
            double t = 0.0;
            if (lineHitsTriangle(p, direction, point(triangle, 0), point(triangle, 1), point(triangle, 2), 0.0, &t) && t > 0.0) {
                ++count;
            }
        });
        return count;
    }

    double distance(const Vector3& p) const {
        double best = std::numeric_limits<double>::infinity();
        if (!nodes_.empty()) {
            nearest(0, p, &best);
        }
        return std::sqrt(best);
    }

    // Largest chord height of the triangles within radius of p.
    double chordHeightNear(const Vector3& p, double radius) const {
        double best = 0.0;
        if (nodes_.empty()) {
            return best;
        }
        const double radiusSquared = radius * radius;
        std::vector<int> stack{0};
        while (!stack.empty()) {
            const Node& node = nodes_[static_cast<std::size_t>(stack.back())];
            stack.pop_back();
            if (node.height <= best || boxDistanceSquared(p, node.lo, node.hi) > radiusSquared) {
                continue;
            }
            if (node.left >= 0) {
                stack.push_back(node.left);
                stack.push_back(node.right);
                continue;
            }
            for (int k = node.first; k < node.first + node.count; ++k) {
                const std::size_t triangle = static_cast<std::size_t>(order_[static_cast<std::size_t>(k)]);
                if (heights_[triangle] > best
                    && (closestPointOnTriangle(p, point(triangle, 0), point(triangle, 1), point(triangle, 2)) - p).squaredNorm() <= radiusSquared) {
                    best = heights_[triangle];
                }
            }
        }
        return best;
    }

private:
    struct Node {
        Vector3 lo = Vector3::Zero();
        Vector3 hi = Vector3::Zero();
        double height = 0.0;  // largest chord height below
        int left = -1;
        int right = -1;
        int first = 0;
        int count = 0;
    };

    const Vector3& point(std::size_t triangle, int corner) const {
        return points_[static_cast<std::size_t>(triangles_[triangle][static_cast<std::size_t>(corner)])];
    }

    int buildNode(int first, int count) {
        Node node;
        node.lo = Vector3::Constant(std::numeric_limits<double>::max());
        node.hi = Vector3::Constant(std::numeric_limits<double>::lowest());
        Vector3 centroidLo = node.lo;
        Vector3 centroidHi = node.hi;
        for (int k = first; k < first + count; ++k) {
            const std::size_t triangle = static_cast<std::size_t>(order_[static_cast<std::size_t>(k)]);
            for (int corner = 0; corner < 3; ++corner) {
                node.lo = node.lo.cwiseMin(point(triangle, corner));
                node.hi = node.hi.cwiseMax(point(triangle, corner));
            }
            centroidLo = centroidLo.cwiseMin(centroids_[triangle]);
            centroidHi = centroidHi.cwiseMax(centroids_[triangle]);
            node.height = std::max(node.height, heights_[triangle]);
        }
        node.lo.array() -= pad_;
        node.hi.array() += pad_;
        node.first = first;
        node.count = count;
        const int index = static_cast<int>(nodes_.size());
        nodes_.push_back(node);
        if (count <= kLeafTriangles) {
            return index;
        }
        int axis = 0;
        (centroidHi - centroidLo).maxCoeff(&axis);
        const int half = count / 2;
        std::nth_element(order_.begin() + first, order_.begin() + first + half, order_.begin() + first + count, [&](int lhs, int rhs) {
            return centroids_[static_cast<std::size_t>(lhs)](axis) < centroids_[static_cast<std::size_t>(rhs)](axis);
        });
        const int left = buildNode(first, half);
        const int right = buildNode(first + half, count - half);
        nodes_[static_cast<std::size_t>(index)].left = left;
        nodes_[static_cast<std::size_t>(index)].right = right;
        return index;
    }

    template <typename Visit>
    void visitLine(const Vector3& origin, const Vector3& direction, double tMin, double tMax, Visit&& visit) const {
        if (nodes_.empty()) {
            return;
        }
        std::vector<int> stack{0};
        while (!stack.empty()) {
            const Node& node = nodes_[static_cast<std::size_t>(stack.back())];
            stack.pop_back();
            if (!lineHitsBox(node.lo, node.hi, origin, direction, tMin, tMax)) {
                continue;
            }
            if (node.left < 0) {
                for (int k = node.first; k < node.first + node.count; ++k) {
                    visit(order_[static_cast<std::size_t>(k)]);
                }
                continue;
            }
            stack.push_back(node.left);
            stack.push_back(node.right);
        }
    }

    void nearest(int index, const Vector3& p, double* best) const {
        const Node& node = nodes_[static_cast<std::size_t>(index)];
        if (node.left < 0) {
            for (int k = node.first; k < node.first + node.count; ++k) {
                const std::size_t triangle = static_cast<std::size_t>(order_[static_cast<std::size_t>(k)]);
                *best = std::min(*best, (closestPointOnTriangle(p, point(triangle, 0), point(triangle, 1), point(triangle, 2)) - p).squaredNorm());
            }
            return;
        }
        const Node& left = nodes_[static_cast<std::size_t>(node.left)];
        const Node& right = nodes_[static_cast<std::size_t>(node.right)];
        const double leftDistance = boxDistanceSquared(p, left.lo, left.hi);
        const double rightDistance = boxDistanceSquared(p, right.lo, right.hi);
        const bool leftFirst = leftDistance <= rightDistance;
        const int first = leftFirst ? node.left : node.right;
        const int second = leftFirst ? node.right : node.left;
        if (std::min(leftDistance, rightDistance) < *best) {
            nearest(first, p, best);
        }
        if (std::max(leftDistance, rightDistance) < *best) {
            nearest(second, p, best);
        }
    }

    std::vector<Vector3> points_;
    std::vector<std::array<int, 3>> triangles_;
    std::vector<double> heights_;
    std::vector<Vector3> centroids_;
    std::vector<int> order_;
    std::vector<Node> nodes_;
    double pad_ = 0.0;
};

// Rays of the inside test, away from the coordinate axes so that they rarely run through a
// mesh edge or vertex; a majority of three decides.
const std::array<Vector3, 3>& insideRays() {
    static const std::array<Vector3, 3> rays = {Vector3(0.6131, 0.4382, 0.6573).normalized(),
                                                Vector3(-0.5379, 0.7286, -0.4241).normalized(),
                                                Vector3(0.2219, -0.6417, -0.7340).normalized()};
    return rays;
}

} // namespace

namespace gt::analysis {

struct TopologyCollisionChecker::BodyGeometry {
    int nodeId = 0;
    std::shared_ptr<FclBvhModel> mesh;
    TriangleTree tree;
    Vector3 lo = Vector3::Zero();
    Vector3 hi = Vector3::Zero();
    double size = 0.0;
    // Depth below which a point counts as on the surface (mesh noise).
    double noise = 0.0;
    // A closed mesh of the body itself has an inside. The hull of a body's subnodes does not
    // count: it only roughly wraps a plate with a mast or similar, and such hulls may overlap.
    bool solid = false;

    // Whether a surface lies within radius of the segment.
    bool touches(const Vector3& a, const Vector3& b, double radius) const {
        const double length = (b - a).norm();
        if (!(length > 1.0e-12)) {
            return false;
        }
        const fcl::Cylinderd cylinder(std::max(radius, 1.0e-9), length);
        fcl::CollisionRequestd request(1, false, 1, false, true, fcl::GST_LIBCCD, 1.0e-6);
        fcl::CollisionResultd result;
        fcl::collide(&cylinder, segmentTransform(a, b), mesh.get(), FclTransform3::Identity(), request, result);
        return result.isCollision();
    }

    bool contains(const Vector3& p) const {
        if (!solid || (p.array() < lo.array()).any() || (p.array() > hi.array()).any()) {
            return false;
        }
        int votes = 0;
        for (const Vector3& ray : insideRays()) {
            votes += tree.rayHits(p, ray) % 2;
        }
        return votes >= 2;
    }

    // How deep a member leaving this anchor may run inside the body within reach of it. Anchors
    // sit on the exact shape: off the mesh by up to a chord height on a curved edge or surface,
    // and next to a concave curve (the bore of a tube) the chords bulge out past the anchor. Not
    // more than a small share of the body, so an anchor deep inside is no excuse.
    double anchorAllowance(const Vector3& anchor, double reach) const {
        const double offMesh = std::max(tree.distance(anchor), 2.0 * tree.chordHeightNear(anchor, reach));
        return std::min(offMesh, kOwnerTrimFraction * size) + noise;
    }

    // A member attached to this solid at the flagged ends: blocked when some stretch of it
    // lies inside the body deeper than the mesh noise, or, for the stretch leaving one of those
    // anchors, deeper than that anchor's allowance. Only the attached ends get an allowance.
    bool penetratedBy(const Vector3& a, const Vector3& b, bool ownsA, bool ownsB) const {
        const double length = (b - a).norm();
        std::vector<double> hits{0.0, 1.0};
        tree.segmentHits(a, b, &hits);
        std::sort(hits.begin(), hits.end());
        // Hits closer than the noise (a vertex or edge met by several triangles) are one cut.
        const double merge = noise / length;
        std::vector<double> cuts{0.0};
        for (double hit : hits) {
            if (hit - cuts.back() > merge) {
                cuts.push_back(hit);
            }
        }
        if (cuts.back() < 1.0) {
            if (cuts.size() > 1) {
                cuts.back() = 1.0;
            } else {
                cuts.push_back(1.0);
            }
        }
        const Vector3 delta = b - a;
        for (std::size_t k = 0; k + 1 < cuts.size(); ++k) {
            const double s0 = cuts[k];
            const double s1 = cuts[k + 1];
            // No crossing in between: the stretch lies wholly inside or wholly outside.
            if (!contains(a + 0.5 * (s0 + s1) * delta)) {
                continue;
            }
            double depth = 0.0;
            for (double share : {0.25, 0.5, 0.75}) {
                depth = std::max(depth, tree.distance(a + (s0 + share * (s1 - s0)) * delta));
            }
            const double reach = (s1 - s0) * length + noise;
            double allowed = noise;
            if (ownsA && k == 0) {
                allowed = std::max(allowed, anchorAllowance(a, reach));
            }
            if (ownsB && k + 2 == cuts.size()) {
                allowed = std::max(allowed, anchorAllowance(b, reach));
            }
            if (depth > allowed) {
                return true;
            }
        }
        return false;
    }
};

TopologyCollisionChecker::TopologyCollisionChecker(const gt::model::GuiModel& guiModel,
                                                   double clearance,
                                                   bool enabled)
    : clearance_(std::max(clearance, 1.0e-9))
    , enabled_(enabled) {
    if (!enabled_) {
        return;
    }
    for (const auto& node : guiModel.generalizedNodes()) {
        std::vector<Vector3> points;
        std::vector<std::array<int, 3>> faces;
        bool fromSubnodes = false;
        if (!meshOfNode(node, &points, &faces, &fromSubnodes)) {
            continue;
        }
        auto geometry = std::make_unique<BodyGeometry>();
        geometry->nodeId = node.id;
        geometry->lo = Vector3::Constant(std::numeric_limits<double>::max());
        geometry->hi = Vector3::Constant(std::numeric_limits<double>::lowest());
        double extent = 0.0;
        for (const Vector3& point : points) {
            geometry->lo = geometry->lo.cwiseMin(point);
            geometry->hi = geometry->hi.cwiseMax(point);
            extent = std::max(extent, point.cwiseAbs().maxCoeff());
        }
        geometry->size = (geometry->hi - geometry->lo).norm();
        geometry->noise = kMeshNoise * (geometry->size + extent);
        const std::vector<int> welded = fromSubnodes ? std::vector<int>() : weldedIndices(points);
        geometry->solid = !fromSubnodes && meshIsClosed(welded, faces);

        std::vector<FclVector3> vertices;
        vertices.reserve(points.size());
        for (const Vector3& point : points) {
            vertices.push_back(toFclVector(point));
        }
        std::vector<FclTriangle> triangles;
        std::vector<std::array<int, 3>> treeTriangles;
        for (const auto& face : faces) {
            const Vector3& p0 = points[static_cast<std::size_t>(face[0])];
            const Vector3& p1 = points[static_cast<std::size_t>(face[1])];
            const Vector3& p2 = points[static_cast<std::size_t>(face[2])];
            if (((p1 - p0).cross(p2 - p0)).norm() <= kMeshTolerance) {
                continue;
            }
            triangles.push_back(FclTriangle(static_cast<std::size_t>(face[0]),
                                            static_cast<std::size_t>(face[1]),
                                            static_cast<std::size_t>(face[2])));
            treeTriangles.push_back(face);
        }
        if (triangles.empty()) {
            continue;
        }
        geometry->mesh = std::make_shared<FclBvhModel>();
        geometry->mesh->beginModel(static_cast<int>(triangles.size()), static_cast<int>(vertices.size()));
        geometry->mesh->addSubModel(vertices, triangles);
        geometry->mesh->endModel();
        if (geometry->solid) {
            std::vector<double> heights = chordHeights(points, welded, treeTriangles);
            geometry->tree.build(std::move(points), std::move(treeTriangles), std::move(heights), geometry->noise);
        }
        bodies_.push_back(std::move(geometry));
    }
}

TopologyCollisionChecker::~TopologyCollisionChecker() = default;

bool TopologyCollisionChecker::blocked(const Vector3& pointA,
                                       const Vector3& pointB,
                                       const std::array<int, 2>& ownerNodeIds) const {
    if (!enabled_) {
        return false;
    }
    const double length = (pointB - pointA).norm();
    if (!(length > 0.0) || !std::isfinite(length)) {
        return true;
    }
    const Vector3 direction = (pointB - pointA) / length;

    for (const auto& body : bodies_) {
        const bool ownsA = body->nodeId == ownerNodeIds[0];
        const bool ownsB = body->nodeId == ownerNodeIds[1];
        if (!ownsA && !ownsB) {
            if (!segmentBoxOverlap(pointA, pointB, clearance_, body->lo, body->hi)) {
                continue;
            }
            // Clear of the surface, the member is either outside the body or wholly inside it.
            if (body->touches(pointA, pointB, clearance_) || body->contains(0.5 * (pointA + pointB))) {
                return true;
            }
            continue;
        }
        if (body->solid) {
            if (body->penetratedBy(pointA, pointB, ownsA, ownsB)) {
                return true;
            }
            continue;
        }
        // No inside to measure (an open mesh or a subnode hull): skip the stretch next to each
        // anchor on this body; a member meeting the surface further along passes through it.
        const double trim = std::min(0.45 * length, std::max(kOwnerTrimFraction * body->size, 10.0 * clearance_));
        const Vector3 testA = ownsA ? Vector3(pointA + trim * direction) : pointA;
        const Vector3 testB = ownsB ? Vector3(pointB - trim * direction) : pointB;
        const double radius = std::min(clearance_, 0.25 * trim);
        if (segmentBoxOverlap(testA, testB, radius, body->lo, body->hi) && body->touches(testA, testB, radius)) {
            return true;
        }
    }
    for (const auto& segment : segments_) {
        const double obstacleLength = (segment.pointB - segment.pointA).norm();
        const double joint = 1.0e-9 * std::max({length, obstacleLength, 1.0});
        const auto atJoint = [&](const Vector3& point) {
            return (point - segment.pointA).norm() <= joint || (point - segment.pointB).norm() <= joint;
        };
        Vector3 testA = pointA;
        Vector3 testB = pointB;
        double radius = segment.radius + clearance_;
        if (atJoint(pointA) || atJoint(pointB)) {
            // A member leaving a joint of the obstacle touches it there; only running back
            // along or through it counts.
            const double trim = std::min(0.45 * length, std::max(kOwnerTrimFraction * obstacleLength, 10.0 * clearance_));
            testA = atJoint(pointA) ? Vector3(pointA + trim * direction) : pointA;
            testB = atJoint(pointB) ? Vector3(pointB - trim * direction) : pointB;
            radius = clearance_;
        }
        if (segmentDistance(testA, testB, segment.pointA, segment.pointB) < radius) {
            return true;
        }
    }
    return false;
}

void TopologyCollisionChecker::addSegmentObstacle(const Vector3& pointA, const Vector3& pointB, double radius) {
    if (!enabled_) {
        return;
    }
    segments_.push_back({pointA, pointB, std::max(0.0, radius)});
}

} // namespace gt::analysis
