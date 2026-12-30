#include "model/MembraneMeshArrangement.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <queue>
#include <set>
#include <tuple>
#include <unordered_map>

namespace gt::model {

namespace {

constexpr double kBaryEdgeTol = 1.0e-9;   // 重心分量低于此值视为落在对边上
constexpr double kParamTol = 1.0e-9;      // 2D 线段参数容差

// 2D 线段相交：p0+s*(p1-p0) = q0+r*(q1-q0)，s,r∈[0,1]。平行/共线返回 false。
bool segmentIntersect2d(const std::array<double, 2>& p0,
                        const std::array<double, 2>& p1,
                        const std::array<double, 2>& q0,
                        const std::array<double, 2>& q1,
                        double* sOut,
                        double* rOut) {
    const double d1x = p1[0] - p0[0];
    const double d1y = p1[1] - p0[1];
    const double d2x = q1[0] - q0[0];
    const double d2y = q1[1] - q0[1];
    const double denom = d1x * d2y - d1y * d2x;
    if (std::abs(denom) < 1.0e-300) {
        return false;
    }
    const double diffx = q0[0] - p0[0];
    const double diffy = q0[1] - p0[1];
    const double s = (diffx * d2y - diffy * d2x) / denom;
    const double r = (diffx * d1y - diffy * d1x) / denom;
    if (s < -kParamTol || s > 1.0 + kParamTol || r < -kParamTol || r > 1.0 + kParamTol) {
        return false;
    }
    *sOut = std::clamp(s, 0.0, 1.0);
    *rOut = std::clamp(r, 0.0, 1.0);
    return true;
}

std::array<double, 3> lerpBary(const std::array<double, 3>& a,
                               const std::array<double, 3>& b,
                               double s) {
    return {a[0] + (b[0] - a[0]) * s,
            a[1] + (b[1] - a[1]) * s,
            a[2] + (b[2] - a[2]) * s};
}

} // namespace

Vector3 evaluatePnTriangle(const std::array<Vector3, 3>& p,
                           const std::array<Vector3, 3>& n,
                           const std::array<bool, 3>& creaseEdge,
                           const std::array<bool, 3>& curvedEdge,
                           const std::array<std::array<Vector3, 2>, 3>& curveControl,
                           const std::array<double, 3>& w) {
    const auto linear = [&] { return p[0] * w[0] + p[1] * w[1] + p[2] * w[2]; };
    if ((creaseEdge[0] && !curvedEdge[0])
        && (creaseEdge[1] && !curvedEdge[1])
        && (creaseEdge[2] && !curvedEdge[2])) {
        return linear();
    }
    const auto edgeControl = [&](int a, int b, int edge) -> Vector3 {
        if (curvedEdge[static_cast<std::size_t>(edge)]) {
            return curveControl[static_cast<std::size_t>(edge)][a == edge ? 0 : 1];
        }
        const Vector3& normal = n[static_cast<std::size_t>(a)];
        if (creaseEdge[static_cast<std::size_t>(edge)] || normal.squaredNorm() < 0.5) {
            return (p[static_cast<std::size_t>(a)] * 2.0 + p[static_cast<std::size_t>(b)]) / 3.0;
        }
        const Vector3 chord = p[static_cast<std::size_t>(b)] - p[static_cast<std::size_t>(a)];
        return (p[static_cast<std::size_t>(a)] * 2.0 + p[static_cast<std::size_t>(b)]
                - normal * chord.dot(normal))
               / 3.0;
    };
    const Vector3 b210 = edgeControl(0, 1, 0);
    const Vector3 b120 = edgeControl(1, 0, 0);
    const Vector3 b021 = edgeControl(1, 2, 1);
    const Vector3 b012 = edgeControl(2, 1, 1);
    const Vector3 b102 = edgeControl(2, 0, 2);
    const Vector3 b201 = edgeControl(0, 2, 2);
    const Vector3 edgeMean = (b210 + b120 + b021 + b012 + b102 + b201) / 6.0;
    const Vector3 vertexMean = (p[0] + p[1] + p[2]) / 3.0;
    const Vector3 b111 = edgeMean + (edgeMean - vertexMean) * 0.5;
    const double w0 = w[0];
    const double w1 = w[1];
    const double w2 = w[2];
    return p[0] * (w0 * w0 * w0) + p[1] * (w1 * w1 * w1) + p[2] * (w2 * w2 * w2)
           + b210 * (3.0 * w0 * w0 * w1) + b120 * (3.0 * w0 * w1 * w1)
           + b021 * (3.0 * w1 * w1 * w2) + b012 * (3.0 * w1 * w2 * w2)
           + b201 * (3.0 * w0 * w0 * w2) + b102 * (3.0 * w0 * w2 * w2)
           + b111 * (6.0 * w0 * w1 * w2);
}

bool MembraneMesh::build(MembraneMeshBuildInput input, std::string* error) {
    const auto fail = [&](const char* message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };
    vertices_ = std::move(input.vertices);
    vertexUv_ = std::move(input.vertexUv);
    vertexSubnode_ = std::move(input.vertexSubnode);
    faces_ = std::move(input.faces);
    faceSourceElementId_ = std::move(input.faceSourceElementId);
    faceCornerNormals_ = std::move(input.faceCornerNormals);
    faceCreaseEdge_ = std::move(input.faceCreaseEdge);
    faceCurvedEdge_ = std::move(input.faceCurvedEdge);
    faceCurveControl_ = std::move(input.faceCurveControl);
    edgeFaces_.clear();
    vertexFaces_.clear();
    hasPn_ = false;
    scale_ = 1.0;
    if (vertices_.empty() || faces_.empty()) {
        return fail("empty mesh");
    }
    hasPn_ = faceCornerNormals_.size() == faces_.size()
             && faceCreaseEdge_.size() == faces_.size()
             && faceCurvedEdge_.size() == faces_.size()
             && faceCurveControl_.size() == faces_.size();
    hasUv_ = vertexUv_.size() == vertices_.size();

    vertexFaces_.assign(vertices_.size(), {});
    const int vertexCount = static_cast<int>(vertices_.size());
    for (std::size_t f = 0; f < faces_.size(); ++f) {
        const std::array<int, 3>& tri = faces_[f];
        for (int corner = 0; corner < 3; ++corner) {
            const int v = tri[static_cast<std::size_t>(corner)];
            if (v < 0 || v >= vertexCount) {
                return fail("face references out-of-range vertex");
            }
            vertexFaces_[static_cast<std::size_t>(v)].push_back(static_cast<int>(f));
            const int a = tri[static_cast<std::size_t>(corner)];
            const int b = tri[static_cast<std::size_t>((corner + 1) % 3)];
            edgeFaces_[edgeKey(a, b)].push_back(static_cast<int>(f));
        }
    }

    Vector3 lo = vertices_.front();
    Vector3 hi = vertices_.front();
    for (const Vector3& v : vertices_) {
        lo = lo.cwiseMin(v);
        hi = hi.cwiseMax(v);
    }
    scale_ = std::max((hi - lo).norm(), 1.0e-12);
    return true;
}

int MembraneMesh::localIndexOf(int face, int vertex) const {
    const std::array<int, 3>& tri = faces_[static_cast<std::size_t>(face)];
    for (int i = 0; i < 3; ++i) {
        if (tri[static_cast<std::size_t>(i)] == vertex) {
            return i;
        }
    }
    return -1;
}

std::vector<int> MembraneMesh::facesOfPoint(const MeshSurfacePoint& point) const {
    switch (point.kind) {
    case MeshSurfacePoint::Kind::Vertex:
        if (point.vertex < 0 || point.vertex >= vertexCount()) {
            return {};
        }
        return vertexFaces_[static_cast<std::size_t>(point.vertex)];
    case MeshSurfacePoint::Kind::Edge: {
        const auto found = edgeFaces_.find(edgeKey(point.edgeV0, point.edgeV1));
        return found == edgeFaces_.end() ? std::vector<int>{} : found->second;
    }
    case MeshSurfacePoint::Kind::Face:
        return {point.face};
    }
    return {};
}

bool MembraneMesh::baryOnFace(const MeshSurfacePoint& point,
                              int face,
                              std::array<double, 3>* out) const {
    if (face < 0 || face >= faceCount()) {
        return false;
    }
    switch (point.kind) {
    case MeshSurfacePoint::Kind::Face: {
        if (point.face != face) {
            return false;
        }
        *out = point.bary;
        return true;
    }
    case MeshSurfacePoint::Kind::Vertex: {
        const int local = localIndexOf(face, point.vertex);
        if (local < 0) {
            return false;
        }
        *out = {0.0, 0.0, 0.0};
        (*out)[static_cast<std::size_t>(local)] = 1.0;
        return true;
    }
    case MeshSurfacePoint::Kind::Edge: {
        const int la = localIndexOf(face, point.edgeV0);
        const int lb = localIndexOf(face, point.edgeV1);
        if (la < 0 || lb < 0) {
            return false;
        }
        *out = {0.0, 0.0, 0.0};
        (*out)[static_cast<std::size_t>(la)] = 1.0 - point.edgeT;
        (*out)[static_cast<std::size_t>(lb)] = point.edgeT;
        return true;
    }
    }
    return false;
}

MeshSurfacePoint MembraneMesh::canonicalize(int face, const std::array<double, 3>& bary) const {
    const std::array<int, 3>& tri = faces_[static_cast<std::size_t>(face)];
    std::array<bool, 3> nearZero = {bary[0] < kBaryEdgeTol,
                                    bary[1] < kBaryEdgeTol,
                                    bary[2] < kBaryEdgeTol};
    const int zeros = static_cast<int>(nearZero[0]) + static_cast<int>(nearZero[1])
                      + static_cast<int>(nearZero[2]);
    MeshSurfacePoint point;
    if (zeros >= 2) {
        // 收敛到顶点（非零分量所在角）。
        int corner = 0;
        for (int i = 0; i < 3; ++i) {
            if (!nearZero[static_cast<std::size_t>(i)]) {
                corner = i;
            }
        }
        if (zeros == 3) {
            corner = 0; // 退化保护
        }
        point.kind = MeshSurfacePoint::Kind::Vertex;
        point.vertex = tri[static_cast<std::size_t>(corner)];
        return point;
    }
    if (zeros == 1) {
        // 收敛到对边（两个非零分量所在边）。
        int j = -1;
        int k = -1;
        for (int i = 0; i < 3; ++i) {
            if (!nearZero[static_cast<std::size_t>(i)]) {
                (j < 0 ? j : k) = i;
            }
        }
        const int ga = tri[static_cast<std::size_t>(j)];
        const int gb = tri[static_cast<std::size_t>(k)];
        const double wa = bary[static_cast<std::size_t>(j)];
        const double wb = bary[static_cast<std::size_t>(k)];
        const double sum = wa + wb;
        const double tb = sum > 1.0e-300 ? wb / sum : 0.0; // 朝 gb 的比例
        point.kind = MeshSurfacePoint::Kind::Edge;
        if (ga < gb) {
            point.edgeV0 = ga;
            point.edgeV1 = gb;
            point.edgeT = tb;
        } else {
            point.edgeV0 = gb;
            point.edgeV1 = ga;
            point.edgeT = 1.0 - tb;
        }
        return point;
    }
    point.kind = MeshSurfacePoint::Kind::Face;
    point.face = face;
    point.bary = bary;
    return point;
}

Vector3 MembraneMesh::positionPl(const MeshSurfacePoint& point) const {
    switch (point.kind) {
    case MeshSurfacePoint::Kind::Vertex:
        return vertices_[static_cast<std::size_t>(point.vertex)];
    case MeshSurfacePoint::Kind::Edge: {
        const Vector3& a = vertices_[static_cast<std::size_t>(point.edgeV0)];
        const Vector3& b = vertices_[static_cast<std::size_t>(point.edgeV1)];
        return a + (b - a) * point.edgeT;
    }
    case MeshSurfacePoint::Kind::Face: {
        const std::array<int, 3>& tri = faces_[static_cast<std::size_t>(point.face)];
        return vertices_[static_cast<std::size_t>(tri[0])] * point.bary[0]
               + vertices_[static_cast<std::size_t>(tri[1])] * point.bary[1]
               + vertices_[static_cast<std::size_t>(tri[2])] * point.bary[2];
    }
    }
    return Vector3::Zero();
}

Vector3 MembraneMesh::positionPn(const MeshSurfacePoint& point) const {
    if (!hasPn_) {
        return positionPl(point);
    }
    // 顶点处 PN 退化为顶点本身。
    if (point.kind == MeshSurfacePoint::Kind::Vertex) {
        return vertices_[static_cast<std::size_t>(point.vertex)];
    }
    int face = point.face;
    std::array<double, 3> bary = point.bary;
    if (point.kind != MeshSurfacePoint::Kind::Face) {
        const std::vector<int> faces = facesOfPoint(point);
        if (faces.empty()) {
            return positionPl(point);
        }
        face = faces.front();
        if (!baryOnFace(point, face, &bary)) {
            return positionPl(point);
        }
    }
    const std::size_t f = static_cast<std::size_t>(face);
    const std::array<int, 3>& tri = faces_[f];
    const std::array<Vector3, 3> p = {vertices_[static_cast<std::size_t>(tri[0])],
                                      vertices_[static_cast<std::size_t>(tri[1])],
                                      vertices_[static_cast<std::size_t>(tri[2])]};
    return evaluatePnTriangle(p, faceCornerNormals_[f], faceCreaseEdge_[f],
                              faceCurvedEdge_[f], faceCurveControl_[f], bary);
}

bool MembraneMesh::uvOf(const MeshSurfacePoint& point, double* u, double* v) const {
    if (!hasUv_ || u == nullptr || v == nullptr) {
        return false;
    }
    switch (point.kind) {
    case MeshSurfacePoint::Kind::Vertex: {
        const std::array<double, 2>& uv = vertexUv_[static_cast<std::size_t>(point.vertex)];
        *u = uv[0];
        *v = uv[1];
        return true;
    }
    case MeshSurfacePoint::Kind::Edge: {
        const std::array<double, 2>& a = vertexUv_[static_cast<std::size_t>(point.edgeV0)];
        const std::array<double, 2>& b = vertexUv_[static_cast<std::size_t>(point.edgeV1)];
        *u = a[0] + (b[0] - a[0]) * point.edgeT;
        *v = a[1] + (b[1] - a[1]) * point.edgeT;
        return true;
    }
    case MeshSurfacePoint::Kind::Face: {
        const std::array<int, 3>& tri = faces_[static_cast<std::size_t>(point.face)];
        *u = 0.0;
        *v = 0.0;
        for (int i = 0; i < 3; ++i) {
            const std::array<double, 2>& uv = vertexUv_[static_cast<std::size_t>(tri[static_cast<std::size_t>(i)])];
            *u += uv[0] * point.bary[static_cast<std::size_t>(i)];
            *v += uv[1] * point.bary[static_cast<std::size_t>(i)];
        }
        return true;
    }
    }
    return false;
}

void MembraneMesh::faceLocalFrame(int face, std::array<std::array<double, 2>, 3>* uv2d) const {
    const std::array<int, 3>& tri = faces_[static_cast<std::size_t>(face)];
    const Vector3& a = vertices_[static_cast<std::size_t>(tri[0])];
    const Vector3& b = vertices_[static_cast<std::size_t>(tri[1])];
    const Vector3& c = vertices_[static_cast<std::size_t>(tri[2])];
    const Vector3 ab = b - a;
    const double lenAb = ab.norm();
    (*uv2d)[0] = {0.0, 0.0};
    if (lenAb < 1.0e-300) {
        (*uv2d)[1] = {0.0, 0.0};
        (*uv2d)[2] = {0.0, 0.0};
        return;
    }
    const Vector3 ex = ab / lenAb;
    const Vector3 ac = c - a;
    const double cx = ac.dot(ex);
    const Vector3 perp = ac - ex * cx;
    const double cy = perp.norm();
    (*uv2d)[1] = {lenAb, 0.0};
    (*uv2d)[2] = {cx, cy};
}

std::array<double, 2> MembraneMesh::baryToLocal2d(
    const std::array<std::array<double, 2>, 3>& uv2d,
    const std::array<double, 3>& bary) const {
    return {uv2d[0][0] * bary[0] + uv2d[1][0] * bary[1] + uv2d[2][0] * bary[2],
            uv2d[0][1] * bary[0] + uv2d[1][1] * bary[1] + uv2d[2][1] * bary[2]};
}

std::vector<MembraneMesh::InFaceSegment> MembraneMesh::curveInFaceSegments(
    const MeshCurve& curve) const {
    std::vector<InFaceSegment> segments;
    if (curve.nodes.size() < 2) {
        return segments;
    }
    for (std::size_t i = 0; i + 1 < curve.nodes.size(); ++i) {
        const std::vector<int> facesA = facesOfPoint(curve.nodes[i]);
        const std::vector<int> facesB = facesOfPoint(curve.nodes[i + 1]);
        int common = -1;
        for (const int fa : facesA) {
            if (std::find(facesB.begin(), facesB.end(), fa) != facesB.end()) {
                common = fa;
                break;
            }
        }
        if (common < 0) {
            continue; // 非法曲线段（两端不共面）：跳过而非崩溃
        }
        InFaceSegment segment;
        segment.face = common;
        if (!baryOnFace(curve.nodes[i], common, &segment.baryStart)
            || !baryOnFace(curve.nodes[i + 1], common, &segment.baryEnd)) {
            continue;
        }
        segment.paramStart = static_cast<double>(i);
        segment.paramEnd = static_cast<double>(i + 1);
        segments.push_back(segment);
    }
    return segments;
}

std::vector<CurveCrossing> MembraneMesh::intersectCurves(const MeshCurve& a,
                                                        const MeshCurve& b) const {
    std::vector<CurveCrossing> crossings;
    const std::vector<InFaceSegment> segsA = curveInFaceSegments(a);
    const std::vector<InFaceSegment> segsB = curveInFaceSegments(b);
    if (segsA.empty() || segsB.empty()) {
        return crossings;
    }
    std::map<int, std::vector<int>> segsByFaceB;
    for (std::size_t j = 0; j < segsB.size(); ++j) {
        segsByFaceB[segsB[j].face].push_back(static_cast<int>(j));
    }
    const double tol3d = std::max(1.0e-12, 1.0e-7 * scale_);
    std::vector<Vector3> seen;
    for (const InFaceSegment& sa : segsA) {
        const auto found = segsByFaceB.find(sa.face);
        if (found == segsByFaceB.end()) {
            continue;
        }
        std::array<std::array<double, 2>, 3> uv2d;
        faceLocalFrame(sa.face, &uv2d);
        const std::array<double, 2> pa0 = baryToLocal2d(uv2d, sa.baryStart);
        const std::array<double, 2> pa1 = baryToLocal2d(uv2d, sa.baryEnd);
        for (const int jb : found->second) {
            const InFaceSegment& sb = segsB[static_cast<std::size_t>(jb)];
            const std::array<double, 2> pb0 = baryToLocal2d(uv2d, sb.baryStart);
            const std::array<double, 2> pb1 = baryToLocal2d(uv2d, sb.baryEnd);
            double s = 0.0;
            double r = 0.0;
            if (!segmentIntersect2d(pa0, pa1, pb0, pb1, &s, &r)) {
                continue;
            }
            const std::array<double, 3> bary = lerpBary(sa.baryStart, sa.baryEnd, s);
            CurveCrossing crossing;
            crossing.at = canonicalize(sa.face, bary);
            crossing.paramA = sa.paramStart + (sa.paramEnd - sa.paramStart) * s;
            crossing.paramB = sb.paramStart + (sb.paramEnd - sb.paramStart) * r;
            const Vector3 pos = positionPl(crossing.at);
            bool duplicate = false;
            for (const Vector3& prev : seen) {
                if ((prev - pos).norm() <= tol3d) {
                    duplicate = true;
                    break;
                }
            }
            if (duplicate) {
                continue;
            }
            seen.push_back(pos);
            crossings.push_back(crossing);
        }
    }
    std::sort(crossings.begin(), crossings.end(),
              [](const CurveCrossing& lhs, const CurveCrossing& rhs) {
                  return lhs.paramA < rhs.paramA;
              });
    return crossings;
}

MeshCurve MembraneMesh::curveFromPlane(const Vector3& planePoint,
                                       const Vector3& planeNormal,
                                       std::vector<MeshCurve>* allChains) const {
    MeshCurve empty;
    const double normalLength = planeNormal.norm();
    if (normalLength < 1.0e-300) {
        return empty;
    }
    const Vector3 unitNormal = planeNormal / normalLength;
    const double epsD = 1.0e-9 * scale_;
    const auto signedDistance = [&](int vertex) {
        return (vertices_[static_cast<std::size_t>(vertex)] - planePoint).dot(unitNormal);
    };

    using PointKey = std::tuple<int, int, int>; // (0,v0,v1)=Edge; (1,vertex,-1)=Vertex
    std::map<PointKey, MeshSurfacePoint> pointByKey;
    std::map<PointKey, std::vector<int>> incident; // pointKey -> segment ids
    struct Segment {
        PointKey a;
        PointKey b;
    };
    std::vector<Segment> segments;
    std::set<std::pair<PointKey, PointKey>> segmentKeys;

    const auto keyOf = [](const MeshSurfacePoint& point) -> PointKey {
        if (point.kind == MeshSurfacePoint::Kind::Vertex) {
            return {1, point.vertex, -1};
        }
        return {0, point.edgeV0, point.edgeV1};
    };

    for (std::size_t f = 0; f < faces_.size(); ++f) {
        const std::array<int, 3>& tri = faces_[f];
        const std::array<double, 3> d = {signedDistance(tri[0]),
                                         signedDistance(tri[1]),
                                         signedDistance(tri[2])};
        std::vector<MeshSurfacePoint> pts;
        // 顶点落在平面上。
        for (int i = 0; i < 3; ++i) {
            if (std::abs(d[static_cast<std::size_t>(i)]) <= epsD) {
                MeshSurfacePoint vp;
                vp.kind = MeshSurfacePoint::Kind::Vertex;
                vp.vertex = tri[static_cast<std::size_t>(i)];
                pts.push_back(vp);
            }
        }
        // 边被严格穿越。
        for (int e = 0; e < 3; ++e) {
            const int i = e;
            const int j = (e + 1) % 3;
            const double di = d[static_cast<std::size_t>(i)];
            const double dj = d[static_cast<std::size_t>(j)];
            if (std::abs(di) <= epsD || std::abs(dj) <= epsD) {
                continue; // 端点在面上，已作为顶点处理
            }
            if (di * dj < 0.0) {
                const double t = di / (di - dj); // 沿 i->j
                std::array<double, 3> bary = {0.0, 0.0, 0.0};
                bary[static_cast<std::size_t>(i)] = 1.0 - t;
                bary[static_cast<std::size_t>(j)] = t;
                pts.push_back(canonicalize(static_cast<int>(f), bary));
            }
        }
        // 去重该面内的点（顶点可能被多条边重复加入）。
        std::vector<MeshSurfacePoint> unique;
        for (const MeshSurfacePoint& p : pts) {
            const PointKey key = keyOf(p);
            bool dup = false;
            for (const MeshSurfacePoint& q : unique) {
                if (keyOf(q) == key) {
                    dup = true;
                    break;
                }
            }
            if (!dup) {
                unique.push_back(p);
            }
        }
        if (unique.size() != 2) {
            continue; // 0/1 = 不穿越或仅擦顶点；3 = 整面共面，本阶段忽略
        }
        const PointKey ka = keyOf(unique[0]);
        const PointKey kb = keyOf(unique[1]);
        // 平面经过完整网格边时，两侧面会生成同一段。重复段会导致往返串链。
        if (!segmentKeys.emplace(std::min(ka, kb), std::max(ka, kb)).second) {
            continue;
        }
        pointByKey[ka] = unique[0];
        pointByKey[kb] = unique[1];
        const int segId = static_cast<int>(segments.size());
        segments.push_back({ka, kb});
        incident[ka].push_back(segId);
        incident[kb].push_back(segId);
    }

    if (segments.empty()) {
        return empty;
    }

    // 串链：沿未用段从端点（度=1）或任意点出发遍历。
    std::vector<bool> usedSegment(segments.size(), false);
    std::vector<MeshCurve> chains;
    const auto otherKey = [&](int segId, const PointKey& from) {
        return std::get<0>(segments[static_cast<std::size_t>(segId)].a) == std::get<0>(from)
                       && segments[static_cast<std::size_t>(segId)].a == from
                   ? segments[static_cast<std::size_t>(segId)].b
                   : segments[static_cast<std::size_t>(segId)].a;
    };
    const auto walkFrom = [&](const PointKey& start) {
        MeshCurve chain;
        PointKey current = start;
        chain.nodes.push_back(pointByKey[current]);
        while (true) {
            int nextSeg = -1;
            const auto it = incident.find(current);
            if (it != incident.end()) {
                for (const int segId : it->second) {
                    if (!usedSegment[static_cast<std::size_t>(segId)]) {
                        nextSeg = segId;
                        break;
                    }
                }
            }
            if (nextSeg < 0) {
                break;
            }
            usedSegment[static_cast<std::size_t>(nextSeg)] = true;
            current = otherKey(nextSeg, current);
            chain.nodes.push_back(pointByKey[current]);
        }
        return chain;
    };

    // 先从度为 1 的端点起（开放链），再处理残留的环。
    for (const auto& entry : incident) {
        if (entry.second.size() == 1 && !usedSegment[static_cast<std::size_t>(entry.second.front())]) {
            MeshCurve chain = walkFrom(entry.first);
            if (chain.nodes.size() >= 2) {
                chains.push_back(std::move(chain));
            }
        }
    }
    for (std::size_t segId = 0; segId < segments.size(); ++segId) {
        if (!usedSegment[segId]) {
            MeshCurve chain = walkFrom(segments[segId].a);
            if (chain.nodes.size() >= 2) {
                chains.push_back(std::move(chain));
            }
        }
    }

    if (allChains != nullptr) {
        *allChains = chains;
    }
    if (chains.empty()) {
        return empty;
    }
    std::size_t best = 0;
    for (std::size_t i = 1; i < chains.size(); ++i) {
        if (chains[i].nodes.size() > chains[best].nodes.size()) {
            best = i;
        }
    }
    return chains[best];
}

MeshCurve MembraneMesh::curveFromBoundaryEdges(
    const std::vector<std::pair<int, int>>& orderedVertexPairs) const {
    MeshCurve curve;
    if (orderedVertexPairs.empty()) {
        return curve;
    }
    const auto vertexNode = [](int v) {
        MeshSurfacePoint point;
        point.kind = MeshSurfacePoint::Kind::Vertex;
        point.vertex = v;
        return point;
    };
    curve.nodes.push_back(vertexNode(orderedVertexPairs.front().first));
    for (const std::pair<int, int>& pair : orderedVertexPairs) {
        curve.nodes.push_back(vertexNode(pair.second));
    }
    return curve;
}

double MembraneMesh::totalArea3d() const {
    double area = 0.0;
    for (const std::array<int, 3>& tri : faces_) {
        const Vector3& a = vertices_[static_cast<std::size_t>(tri[0])];
        const Vector3& b = vertices_[static_cast<std::size_t>(tri[1])];
        const Vector3& c = vertices_[static_cast<std::size_t>(tri[2])];
        area += 0.5 * (b - a).cross(c - a).norm();
    }
    return area;
}

std::vector<double> MembraneMesh::curveNodeArcLengths(const MeshCurve& curve) const {
    std::vector<double> cumulative(curve.nodes.size(), 0.0);
    for (std::size_t i = 1; i < curve.nodes.size(); ++i) {
        cumulative[i] = cumulative[i - 1]
                        + (positionPl(curve.nodes[i]) - positionPl(curve.nodes[i - 1])).norm();
    }
    return cumulative;
}

MeshSurfacePoint MembraneMesh::pointAtArcLength(const MeshCurve& curve,
                                                const std::vector<double>& cumulative,
                                                double s) const {
    const std::size_t n = curve.nodes.size();
    if (n == 0) {
        return MeshSurfacePoint{};
    }
    if (n == 1 || s <= cumulative.front()) {
        return curve.nodes.front();
    }
    if (s >= cumulative.back()) {
        return curve.nodes.back();
    }
    std::size_t seg = 0;
    while (seg + 1 < n && cumulative[seg + 1] < s) {
        ++seg;
    }
    const double segLen = cumulative[seg + 1] - cumulative[seg];
    const double f = segLen > 1.0e-12 ? (s - cumulative[seg]) / segLen : 0.0;
    // 段所在的公共面，把两端点表达成该面重心后插值。
    const std::vector<int> facesA = facesOfPoint(curve.nodes[seg]);
    const std::vector<int> facesB = facesOfPoint(curve.nodes[seg + 1]);
    int common = -1;
    for (const int fa : facesA) {
        if (std::find(facesB.begin(), facesB.end(), fa) != facesB.end()) {
            common = fa;
            break;
        }
    }
    if (common < 0) {
        return f < 0.5 ? curve.nodes[seg] : curve.nodes[seg + 1];
    }
    std::array<double, 3> ba;
    std::array<double, 3> bb;
    if (!baryOnFace(curve.nodes[seg], common, &ba) || !baryOnFace(curve.nodes[seg + 1], common, &bb)) {
        return f < 0.5 ? curve.nodes[seg] : curve.nodes[seg + 1];
    }
    return canonicalize(common, lerpBary(ba, bb, f));
}

MeshCurve MembraneMesh::trimCurveToEndpoints(const MeshCurve& curve,
                                              const Vector3& start,
                                              const Vector3& end) const {
    MeshCurve result;
    if (curve.nodes.size() < 2) {
        return result;
    }
    const std::vector<double> arc = curveNodeArcLengths(curve);
    const auto closestArc = [&](const Vector3& point) {
        double best = std::numeric_limits<double>::max();
        double s = 0.0;
        for (std::size_t i = 1; i < arc.size(); ++i) {
            const Vector3 a = positionPl(curve.nodes[i - 1]);
            const Vector3 segment = positionPl(curve.nodes[i]) - a;
            const double length2 = segment.squaredNorm();
            if (length2 <= 0.0) {
                continue;
            }
            const double t = std::clamp((point - a).dot(segment) / length2, 0.0, 1.0);
            const double d2 = (point - (a + t * segment)).squaredNorm();
            if (d2 < best) {
                best = d2;
                s = arc[i - 1] + t * (arc[i] - arc[i - 1]);
            }
        }
        return s;
    };
    const double first = closestArc(start);
    const double last = closestArc(end);
    const double lo = std::min(first, last);
    const double hi = std::max(first, last);
    const double tolerance = 1.0e-10 * scale_;
    if (hi - lo <= tolerance) {
        return result;
    }
    result.nodes.push_back(pointAtArcLength(curve, arc, lo));
    for (std::size_t i = 1; i + 1 < arc.size(); ++i) {
        if (arc[i] > lo + tolerance && arc[i] < hi - tolerance) {
            result.nodes.push_back(curve.nodes[i]);
        }
    }
    result.nodes.push_back(pointAtArcLength(curve, arc, hi));
    if (first > last) {
        std::reverse(result.nodes.begin(), result.nodes.end());
    }
    return result;
}

std::vector<std::pair<double, MeshSurfacePoint>> MembraneMesh::resampleCurveByArcLength(
    const MeshCurve& curve, double spacing, double cornerAngleRad) const {
    std::vector<std::pair<double, MeshSurfacePoint>> out;
    const std::size_t n = curve.nodes.size();
    if (n == 0) {
        return out;
    }
    if (n == 1) {
        out.push_back({0.0, curve.nodes.front()});
        return out;
    }
    std::vector<Vector3> pos(n);
    for (std::size_t i = 0; i < n; ++i) {
        pos[i] = positionPl(curve.nodes[i]);
    }
    const std::vector<double> cumulative = curveNodeArcLengths(curve);
    const double total = cumulative.back();
    // 必留：端点 + 转角节点。
    std::vector<char> keep(n, 0);
    keep[0] = 1;
    keep[n - 1] = 1;
    if (cornerAngleRad > 0.0) {
        for (std::size_t i = 1; i + 1 < n; ++i) {
            const Vector3 a = pos[i] - pos[i - 1];
            const Vector3 b = pos[i + 1] - pos[i];
            const double la = a.norm();
            const double lb = b.norm();
            if (la > 1.0e-12 && lb > 1.0e-12) {
                const double c = std::clamp(a.dot(b) / (la * lb), -1.0, 1.0);
                if (std::acos(c) >= cornerAngleRad) {
                    keep[i] = 1;
                }
            }
        }
    }
    if (!(total > 1.0e-12) || !(spacing > 1.0e-9)) {
        for (std::size_t i = 0; i < n; ++i) {
            if (keep[i] != 0) {
                out.push_back({cumulative[i], curve.nodes[i]});
            }
        }
        return out;
    }
    // 站点弧长：必留节点 + 均匀网格。
    std::vector<double> stations;
    for (std::size_t i = 0; i < n; ++i) {
        if (keep[i] != 0) {
            stations.push_back(cumulative[i]);
        }
    }
    const int segments = std::max(1, static_cast<int>(std::llround(total / spacing)));
    for (int k = 1; k < segments; ++k) {
        stations.push_back(total * static_cast<double>(k) / static_cast<double>(segments));
    }
    std::sort(stations.begin(), stations.end());
    const double mergeTol = std::max(1.0e-9, 0.25 * spacing);
    double last = -std::numeric_limits<double>::max();
    for (const double s : stations) {
        if (s - last <= mergeTol) {
            continue;
        }
        last = s;
        out.push_back({s, pointAtArcLength(curve, cumulative, s)});
    }
    return out;
}

std::vector<CutPanelMesh> MembraneMesh::cutMeshAlongCurves(
    const std::vector<MeshCurve>& cutCurves, double snapFraction, CutSnapDebug* debugOut,
    const std::set<int>& lockedSubnodes) const {
    std::vector<CutPanelMesh> result;
    if (faces_.empty()) {
        return result;
    }
    // 无裁剪线时整片网格作为一个面片返回（泛洪得 1 区）。
    const int vcount = vertexCount();
    const int fcount = faceCount();

    // 顶点邻接 + 边界顶点（由 edgeFaces_ 现导）。
    std::vector<std::vector<int>> vertexAdj(static_cast<std::size_t>(vcount));
    std::vector<char> isBoundaryVertex(static_cast<std::size_t>(vcount), 0);
    for (const auto& entry : edgeFaces_) {
        vertexAdj[static_cast<std::size_t>(entry.first.first)].push_back(entry.first.second);
        vertexAdj[static_cast<std::size_t>(entry.first.second)].push_back(entry.first.first);
        if (entry.second.size() == 1) {
            isBoundaryVertex[static_cast<std::size_t>(entry.first.first)] = 1;
            isBoundaryVertex[static_cast<std::size_t>(entry.first.second)] = 1;
        }
    }

    // 索梁共边路径已确定。先全部登记，让手工线无论排在列表何处都看到同一组缝。
    std::set<EdgeKey> exactEdges;
    std::vector<char> exactVertex(static_cast<std::size_t>(vcount), 0);
    std::vector<std::vector<Vector3>> cutPoly(cutCurves.size());
    for (std::size_t c = 0; c < cutCurves.size(); ++c) {
        if (cutCurves[c].exactEdgePath && cutCurves[c].nodes.size() < 2) return {};
        cutPoly[c].reserve(cutCurves[c].nodes.size());
        int previous = -1;
        for (const MeshSurfacePoint& node : cutCurves[c].nodes) {
            if (cutCurves[c].exactEdgePath) {
                if (node.kind != MeshSurfacePoint::Kind::Vertex || node.vertex < 0 || node.vertex >= vcount)
                    return {};
                if (previous >= 0) {
                    const EdgeKey edge = edgeKey(previous, node.vertex);
                    if (!edgeFaces_.contains(edge)) return {};
                    exactEdges.insert(edge);
                }
                exactVertex[node.vertex] = 1;
                previous = node.vertex;
            }
            cutPoly[c].push_back(positionPl(node));
        }
    }
    const auto distToPoly = [](const std::vector<Vector3>& poly, const Vector3& p, Vector3* nearest) {
        double best = std::numeric_limits<double>::max();
        Vector3 bestPt = p;
        if (poly.size() == 1) {
            best = (p - poly[0]).squaredNorm();
            bestPt = poly[0];
        }
        for (std::size_t i = 0; i + 1 < poly.size(); ++i) {
            const Vector3 ab = poly[i + 1] - poly[i];
            const double l2 = ab.squaredNorm();
            const double t = l2 > 1.0e-18 ? std::clamp((p - poly[i]).dot(ab) / l2, 0.0, 1.0) : 0.0;
            const Vector3 q = poly[i] + ab * t;
            const double d = (p - q).squaredNorm();
            if (d < best) {
                best = d;
                bestPt = q;
            }
        }
        if (nearest != nullptr) {
            *nearest = bestPt;
        }
        return std::sqrt(std::max(0.0, best));
    };
    const auto nearestVertex = [&](const Vector3& p, bool boundaryOnly) {
        int bv = -1;
        double bd = std::numeric_limits<double>::max();
        for (int v = 0; v < vcount; ++v) {
            if (boundaryOnly && isBoundaryVertex[static_cast<std::size_t>(v)] == 0) {
                continue;
            }
            const double d = (vertices_[static_cast<std::size_t>(v)] - p).squaredNorm();
            if (d < bd) {
                bd = d;
                bv = v;
            }
        }
        return bv;
    };

    // 途经点：两端边界节点 + 各 cut×cut 交叉处最近顶点（两线共用 → 交叉处分得开）。
    struct Waypoint {
        double param = 0.0;
        int vertex = -1;
    };
    std::vector<std::vector<Waypoint>> waypoints(cutCurves.size());
    // cut×cut 交叉处共用顶点 → 真实交点 X。吸附时该顶点拉到 X（X 同时在两条裁剪线
    // 上），保证两条缝都干净穿过交点、不在交点附近弯折。
    std::map<int, Vector3> crossingTarget;
    double edgeLengthSum = 0.0;
    int edgeLengthCount = 0;
    for (const auto& entry : edgeFaces_) {
        const Vector3& a = vertices_[static_cast<std::size_t>(entry.first.first)];
        const Vector3& b = vertices_[static_cast<std::size_t>(entry.first.second)];
        const double len = (b - a).norm();
        if (len > 1.0e-12) {
            edgeLengthSum += len;
            ++edgeLengthCount;
        }
    }
    const double representativeEdgeLength =
        edgeLengthCount > 0 ? edgeLengthSum / static_cast<double>(edgeLengthCount) : scale_;
    const double crossingMergeTolerance =
        std::max(std::max(1.0e-9, 1.0e-5 * scale_), 0.12 * representativeEdgeLength);
    const double crossingMergeTolerance2 = crossingMergeTolerance * crossingMergeTolerance;
    const auto registerCrossingVertex = [&](const Vector3& x, const std::vector<std::size_t>& cuts) {
        for (const auto& entry : crossingTarget) {
            if ((entry.second - x).squaredNorm() <= crossingMergeTolerance2) {
                return entry.first;
            }
        }
        const int nearestBoundary = nearestVertex(x, true);
        const bool targetNearBoundary =
            nearestBoundary >= 0
            && (vertices_[static_cast<std::size_t>(nearestBoundary)] - x).norm()
                   <= std::max(1.0e-8, 1.0e-4 * scale_);
        int vstar = -1;
        double best = std::numeric_limits<double>::max();
        for (int vtx = 0; vtx < vcount; ++vtx) {
            if (crossingTarget.count(vtx) > 0) {
                continue;
            }
            const Vector3& pv = vertices_[static_cast<std::size_t>(vtx)];
            double score = 0.5 * (pv - x).norm();
            for (std::size_t cut : cuts) {
                if (cut < cutPoly.size()) {
                    score += distToPoly(cutPoly[cut], pv, nullptr);
                }
            }
            if (!targetNearBoundary && isBoundaryVertex[static_cast<std::size_t>(vtx)] != 0) {
                score += scale_;
            }
            if (score < best) {
                best = score;
                vstar = vtx;
            }
        }
        if (vstar >= 0) {
            crossingTarget[vstar] = x;
        }
        return vstar;
    };
    // 与已有网格缝相交时只能选中该边的顶点，不能把邻近其他顶点吸到索梁上。
    const auto exactCrossing = [&](const EdgeKey& edge, const Vector3& x) {
        const int v = (vertices_[edge.first] - x).squaredNorm() <= (vertices_[edge.second] - x).squaredNorm()
                        ? edge.first : edge.second;
        crossingTarget[v] = vertices_[v];
        return v;
    };
    // 端点落点：意图由上游显式给定（MeshCurve::start/endOnBoundary），不靠几何猜
    // （避免球形/近闭合膜上「到对侧边界 3D 距离很近」误判）。
    //  · 边界端点 → 落到最近边界顶点；
    //  · T 形端点（终止在另一条裁剪线上）→ 落到「离它最近的另一条裁剪线」上最近顶点
    //    vstar，登记交叉点（吸到投影点 X），并把 vstar 作途经点插进 host 线（否则 T 形
    //    缝断头、泛洪分区漏过去不分片）。删除宿主后，支线的内端点留在原处。
    const auto endpointWaypoint = [&](const Vector3& p, std::size_t selfCut, bool onBoundary) {
        if (onBoundary) {
            return nearestVertex(p, true);
        }
        double dOther = std::numeric_limits<double>::max();
        std::size_t host = selfCut;
        for (std::size_t o = 0; o < cutPoly.size(); ++o) {
            if (o == selfCut || cutPoly[o].size() < 2) {
                continue;
            }
            const double d = distToPoly(cutPoly[o], p, nullptr);
            if (d < dOther) {
                dOther = d;
                host = o;
            }
        }
        if (host == selfCut || dOther > crossingMergeTolerance) {
            // Do not extend a detached branch to an unrelated cut or the rim.
            return nearestVertex(p, false);
        }
        Vector3 x = p;
        distToPoly(cutPoly[host], p, &x); // p 在 host 线上的投影
        // host 线也必须经过 vstar，否则 T 形缝会终止在不在 host 缝上的顶点、泛洪分区
        // 从这个「断头」漏过去导致不分片。按投影点在 host 折线上的参数插入 vstar。
        double hostParam = 0.0;
        double bestSeg = std::numeric_limits<double>::max();
        const std::vector<Vector3>& hp = cutPoly[host];
        for (std::size_t s = 0; s + 1 < hp.size(); ++s) {
            const Vector3 ab = hp[s + 1] - hp[s];
            const double l2 = ab.squaredNorm();
            const double t = l2 > 1.0e-18
                ? std::clamp((x - hp[s]).dot(ab) / l2, 0.0, 1.0) : 0.0;
            const double d = (x - (hp[s] + ab * t)).squaredNorm();
            if (d < bestSeg) {
                bestSeg = d;
                hostParam = static_cast<double>(s) + t;
            }
        }
        if (cutCurves[host].exactEdgePath) {
            const auto& nodes = cutCurves[host].nodes;
            const auto i = std::min(static_cast<std::size_t>(hostParam), nodes.size() - 2);
            return exactCrossing(edgeKey(nodes[i].vertex, nodes[i + 1].vertex), x);
        }
        const int vstar = registerCrossingVertex(x, {selfCut, host});
        if (vstar < 0) {
            return nearestVertex(p, true);
        }
        waypoints[host].push_back({hostParam, vstar});
        return vstar;
    };
    for (std::size_t c = 0; c < cutCurves.size(); ++c) {
        if (cutCurves[c].exactEdgePath || cutPoly[c].size() < 2) {
            continue;
        }
        waypoints[c].push_back({0.0, endpointWaypoint(cutPoly[c].front(), c,
                                                       cutCurves[c].startOnBoundary)});
        // 手工曲线保留了每次穿过网格边的点，直接用拓扑找真实交点，避免近邻膜面误交。
        for (std::size_t k = 1; k + 1 < cutCurves[c].nodes.size(); ++k) {
            const auto& node = cutCurves[c].nodes[k];
            if (node.kind == MeshSurfacePoint::Kind::Vertex && exactVertex[node.vertex]) {
                crossingTarget[node.vertex] = vertices_[node.vertex];
                waypoints[c].push_back({static_cast<double>(k), node.vertex});
            } else if (node.kind == MeshSurfacePoint::Kind::Edge) {
                const EdgeKey edge = edgeKey(node.edgeV0, node.edgeV1);
                if (exactEdges.contains(edge))
                    waypoints[c].push_back({static_cast<double>(k), exactCrossing(edge, cutPoly[c][k])});
            }
        }
        waypoints[c].push_back({static_cast<double>(cutCurves[c].nodes.size() - 1),
                                endpointWaypoint(cutPoly[c].back(), c,
                                                 cutCurves[c].endOnBoundary)});
    }
    // cut×cut 交叉检测：用两条裁剪线 3D 折线的线段两两求近交（投到二者公共切平面
    // 做 2D 相交 + 3D 间隙判定）。比按「同一个面」的 intersectCurves 更稳——交点落
    // 在网格边附近、两段分属相邻面时也能抓到，避免漏检导致两缝各自绕行成"沙漏"。
    for (std::size_t i = 0; i < cutCurves.size(); ++i) {
        if (cutCurves[i].exactEdgePath) continue;
        for (std::size_t j = i + 1; j < cutCurves.size(); ++j) {
            if (cutCurves[j].exactEdgePath) continue;
            const std::vector<Vector3>& A = cutPoly[i];
            const std::vector<Vector3>& B = cutPoly[j];
            std::vector<Vector3> found; // 本对裁剪线已记录的交点，避免相邻段重复
            for (std::size_t ia = 0; ia + 1 < A.size(); ++ia) {
                const Vector3 ad = A[ia + 1] - A[ia];
                const double al = ad.norm();
                if (al < 1.0e-12) {
                    continue;
                }
                for (std::size_t jb = 0; jb + 1 < B.size(); ++jb) {
                    const Vector3 bd = B[jb + 1] - B[jb];
                    const double bl = bd.norm();
                    if (bl < 1.0e-12) {
                        continue;
                    }
                    const Vector3 nrm = ad.cross(bd);
                    if (nrm.norm() < 1.0e-12 * al * bl) {
                        continue; // 近平行
                    }
                    const Vector3 ex = ad / al;
                    Vector3 ey = nrm.cross(ex);
                    const double eyl = ey.norm();
                    if (eyl < 1.0e-18) {
                        continue;
                    }
                    ey /= eyl;
                    const auto proj = [&](const Vector3& p) {
                        const Vector3 d = p - A[ia];
                        return std::array<double, 2>{d.dot(ex), d.dot(ey)};
                    };
                    double s = 0.0;
                    double r = 0.0;
                    if (!segmentIntersect2d(proj(A[ia]), proj(A[ia + 1]), proj(B[jb]),
                                            proj(B[jb + 1]), &s, &r)) {
                        continue;
                    }
                    const Vector3 pa = A[ia] + ad * s;
                    const Vector3 pb = B[jb] + bd * r;
                    if ((pa - pb).norm() > 0.5 * std::min(al, bl)) {
                        continue; // 投影相交但 3D 有间隙：不是真交点
                    }
                    const Vector3 x = (pa + pb) * 0.5;
                    bool dup = false;
                    for (const Vector3& f : found) {
                        if ((f - x).norm() <= std::max(1.0e-9, 1.0e-6 * scale_)) {
                            dup = true;
                            break;
                        }
                    }
                    if (dup) {
                        continue;
                    }
                    found.push_back(x);
                    // 交叉顶点选「同时落在两条裁剪线上、且靠近交点」的顶点——而不是
                    // 纯欧氏离 X 最近的那个（后者可能在交点的「没有裁剪线那一侧」，
                    // 逼两条缝都绕过去、在交点旁打折）。打分=到两线距离之和 + 小项·离X距离。
                    const int vstar = registerCrossingVertex(x, {i, j});
                    if (vstar >= 0) {
                        waypoints[i].push_back({static_cast<double>(ia) + s, vstar});
                        waypoints[j].push_back({static_cast<double>(jb) + r, vstar});
                    }
                }
            }
        }
    }

    // 已被前序裁剪线占用的网格边（顺序切割：把已成形的缝当「墙」）。后续裁剪线的
    // Dijkstra 对这些边加重罚 → 两条线不会沿同一条网格边并行，交叉处强制从交叉顶点
    // 的「不同边」进出 → 该顶点保持 4 度（十字），不会塌成 3 度（T 字）。
    std::set<EdgeKey> seamEdges = exactEdges;
    const double claimedPenalty = 5.0 * scale_;
    // 沿边 Dijkstra，边权=到该裁剪线的距离（贴线）+ 微小项 + 占用边重罚。
    const auto dijkstra = [&](int src, int dst, const std::vector<Vector3>& poly) {
        std::vector<int> path;
        if (src < 0 || dst < 0) {
            return path;
        }
        if (src == dst) {
            path.push_back(src);
            return path;
        }
        if (exactEdges.contains(edgeKey(src, dst))) {
            return std::vector<int>{src, dst}; // 重合段沿用原缝，不绕行切出碎片。
        }
        std::vector<double> dist(static_cast<std::size_t>(vcount), std::numeric_limits<double>::max());
        std::vector<int> prev(static_cast<std::size_t>(vcount), -1);
        using QN = std::pair<double, int>;
        std::priority_queue<QN, std::vector<QN>, std::greater<QN>> pq;
        dist[static_cast<std::size_t>(src)] = 0.0;
        pq.push({0.0, src});
        while (!pq.empty()) {
            const QN top = pq.top();
            pq.pop();
            const int u = top.second;
            if (top.first > dist[static_cast<std::size_t>(u)]) {
                continue;
            }
            if (u == dst) {
                break;
            }
            for (const int w : vertexAdj[static_cast<std::size_t>(u)]) {
                const double edgeLen = (vertices_[static_cast<std::size_t>(w)]
                                        - vertices_[static_cast<std::size_t>(u)]).norm();
                const std::pair<int, int> ekey = u < w ? std::make_pair(u, w)
                                                        : std::make_pair(w, u);
                const double claimed = seamEdges.contains(ekey) ? claimedPenalty : 0.0;
                // 中途避开边界顶点（除终点）：保证一条裁剪线路径每端「有且仅有一个」边界
                // 节点（= src/dst），路径一离开端点就走内部，不沿边界多挂一个节点——否则
                // 那个多出来的边界节点吸附时要么塌到端点、要么留原位让裁剪线在端部打折。
                const double boundaryPenalty =
                    (w != dst && isBoundaryVertex[static_cast<std::size_t>(w)] != 0) ? 2.0 * scale_
                                                                                    : 0.0;
                const double cost = distToPoly(poly, vertices_[static_cast<std::size_t>(w)], nullptr)
                                    + 1.0e-3 * scale_ + 1.0e-6 * edgeLen + claimed + boundaryPenalty;
                if (dist[static_cast<std::size_t>(u)] + cost < dist[static_cast<std::size_t>(w)]) {
                    dist[static_cast<std::size_t>(w)] = dist[static_cast<std::size_t>(u)] + cost;
                    prev[static_cast<std::size_t>(w)] = u;
                    pq.push({dist[static_cast<std::size_t>(w)], w});
                }
            }
        }
        if (dist[static_cast<std::size_t>(dst)] == std::numeric_limits<double>::max()) {
            return path;
        }
        for (int v = dst; v != -1; v = prev[static_cast<std::size_t>(v)]) {
            path.push_back(v);
            if (v == src) {
                break;
            }
        }
        std::reverse(path.begin(), path.end());
        if (path.empty() || path.front() != src) {
            path.clear();
        }
        return path;
    };

    // 缝边集合 + 缝节点集合 + 每个缝节点归属的裁剪线（吸附时拉到「自己那条」线，
    // 而不是全局最近的线——交叉附近两线很近，否则会把一条线的节点拉到另一条上、
    // 造成交点旁的弯折）。
    std::set<int> seamNodes;
    std::map<int, int> seamNodeCut;
    // 每条裁剪线「每一端唯一」可吸附到端点的边界节点 → 端点目标位置。只有路径首/末
    // 节点进此表；其余边界缝节点一律不吸附，避免两个边界点被拉到同一端点塌成零长。
    std::map<int, Vector3> endpointSnapTarget;
    std::vector<std::vector<int>> cutPaths(cutCurves.size()); // 每条裁剪线的有序节点路径
    for (std::size_t c = 0; c < cutCurves.size(); ++c) {
        if (waypoints[c].size() < 2) {
            continue;
        }
        std::sort(waypoints[c].begin(), waypoints[c].end(),
                  [](const Waypoint& a, const Waypoint& b) { return a.param < b.param; });
        std::vector<int> wps;
        for (const Waypoint& w : waypoints[c]) {
            if (w.vertex >= 0 && (wps.empty() || wps.back() != w.vertex)) {
                wps.push_back(w.vertex);
            }
        }
        if (wps.size() < 2) {
            continue;
        }
        std::vector<int> full;
        bool ok = true;
        for (std::size_t k = 0; k + 1 < wps.size(); ++k) {
            std::vector<int> seg = dijkstra(wps[k], wps[k + 1], cutPoly[c]);
            if (seg.size() < 2) {
                ok = false;
                break;
            }
            if (k > 0) {
                seg.erase(seg.begin());
            }
            full.insert(full.end(), seg.begin(), seg.end());
        }
        if (!ok || full.size() < 2) {
            continue;
        }
        for (std::size_t k = 0; k + 1 < full.size(); ++k) {
            seamEdges.insert(edgeKey(full[k], full[k + 1]));
        }
        for (const int v : full) {
            seamNodes.insert(v);
            seamNodeCut.emplace(v, static_cast<int>(c)); // 首条认领；交叉顶点另由 X 处理
        }
        // 路径首/末节点若在边界上，登记为该端「唯一」吸附到端点的边界节点。
        if (isBoundaryVertex[static_cast<std::size_t>(full.front())] != 0) {
            endpointSnapTarget[full.front()] = cutPoly[c].front();
        }
        if (isBoundaryVertex[static_cast<std::size_t>(full.back())] != 0) {
            endpointSnapTarget[full.back()] = cutPoly[c].back();
        }
        cutPaths[c] = std::move(full);
    }

    // 支座和其他膜区共用节点保持原几何。锁定节点也参与缝线拓扑和后面的单调化分段。
    const auto isLocked = [&](int v) { return exactVertex[v] || lockedSubnodes.contains(vertexSubnodeId(v)); };
    // 吸附：裁剪线（测地线）固定，把缝节点拉到它上面（线本身不动）。
    //  · 内部缝节点 → 直接移到最近测地线的最近点；
    //  · 边界缝节点 → 目标取「该缝最近的裁剪线端点（测地线与边界的真实交点）」，
    //    再沿边界边滑到最接近它的点（留在膜外轮廓上）。用「端点」而非「整条线的最近
    //    点」，避免测地线在端点附近内弯时把边界点投到内侧、带偏裁剪线在边界的落点。
    std::vector<Vector3> pos(vertices_);
    if (snapFraction > 0.0) {
        for (const int v : seamNodes) {
            if (isLocked(v)) {
                continue;
            }
            const Vector3 p0 = vertices_[static_cast<std::size_t>(v)];
            const auto crossIt = crossingTarget.find(v);
            if (crossIt != crossingTarget.end()) {
                // 交叉顶点 → 真实交点（同时在两条裁剪线上），消除交点处弯折。
                pos[static_cast<std::size_t>(v)] = crossIt->second;
                continue;
            }
            if (isBoundaryVertex[static_cast<std::size_t>(v)] != 0) {
                // 每条裁剪线每一端「只」由一个边界节点吸附到端点（= 该裁剪线路径首/末
                // 节点，见 endpointSnapTarget）。其余落在边界上的缝节点一律不吸附、留在
                // 原位——否则端点附近两个边界点会被同时拉到同一端点，塌成零长索/零面积膜。
                const auto epIt = endpointSnapTarget.find(v);
                if (epIt == endpointSnapTarget.end()) {
                    continue; // 非端点边界缝节点：保持原位
                }
                const Vector3 target = epIt->second;
                Vector3 best = p0;
                double bestDist = (p0 - target).squaredNorm();
                for (const int w : vertexAdj[static_cast<std::size_t>(v)]) {
                    if (edgeFaces_.at(edgeKey(v, w)).size() != 1) {
                        continue; // 仅沿边界边
                    }
                    const Vector3 dir = vertices_[static_cast<std::size_t>(w)] - p0;
                    const double l2 = dir.squaredNorm();
                    if (l2 < 1.0e-24) {
                        continue;
                    }
                    const double u = std::clamp((target - p0).dot(dir) / l2, 0.0, 1.0);
                    const Vector3 cand = p0 + dir * u;
                    const double d = (cand - target).squaredNorm();
                    if (d < bestDist) {
                        bestDist = d;
                        best = cand;
                    }
                }
                pos[static_cast<std::size_t>(v)] = best;
            } else {
                // 内部缝节点 → 拉到「它自己那条」裁剪线的最近点（不是全局最近线），
                // 避免交叉附近被拉到另一条线上造成弯折。
                const auto cutIt = seamNodeCut.find(v);
                Vector3 target = p0;
                if (cutIt != seamNodeCut.end()) {
                    distToPoly(cutPoly[static_cast<std::size_t>(cutIt->second)], p0, &target);
                } else {
                    double bd = std::numeric_limits<double>::max();
                    for (const std::vector<Vector3>& poly : cutPoly) {
                        Vector3 q;
                        const double d = distToPoly(poly, p0, &q);
                        if (d < bd) {
                            bd = d;
                            target = q;
                        }
                    }
                }
                pos[static_cast<std::size_t>(v)] = target;
            }
        }
    }

    // 单调化：沿每条裁剪线按路径顺序，强制吸附后的点弧长不回退——消除「为绕到
    // 交叉共用顶点而产生的回折」（拓扑不变、缝边仍是网格边；只把回折点压到不倒退
    // 的位置）。交叉点/边界端点不动（它们是必经锚点）。
    if (snapFraction > 0.0) {
        const auto arcLenOf = [](const std::vector<Vector3>& poly, const std::vector<double>& cum,
                                 const Vector3& p) {
            double best = std::numeric_limits<double>::max();
            double bestArc = 0.0;
            for (std::size_t i = 0; i + 1 < poly.size(); ++i) {
                const Vector3 d = poly[i + 1] - poly[i];
                const double l2 = d.squaredNorm();
                const double t = l2 > 1.0e-18 ? std::clamp((p - poly[i]).dot(d) / l2, 0.0, 1.0) : 0.0;
                const double dist = (p - (poly[i] + d * t)).squaredNorm();
                if (dist < best) {
                    best = dist;
                    bestArc = cum[i] + t * (cum[i + 1] - cum[i]);
                }
            }
            return bestArc;
        };
        const auto pointAtArc = [](const std::vector<Vector3>& poly, const std::vector<double>& cum,
                                   double s) {
            if (poly.empty()) {
                return Vector3(Vector3::Zero());
            }
            if (s <= 0.0 || poly.size() == 1) {
                return poly.front();
            }
            if (s >= cum.back()) {
                return poly.back();
            }
            std::size_t i = 0;
            while (i + 1 < cum.size() && cum[i + 1] < s) {
                ++i;
            }
            const double seg = cum[i + 1] - cum[i];
            const double t = seg > 1.0e-18 ? (s - cum[i]) / seg : 0.0;
            return Vector3(poly[i] + (poly[i + 1] - poly[i]) * t);
        };
        for (std::size_t c = 0; c < cutPaths.size(); ++c) {
            const std::vector<int>& path = cutPaths[c];
            if (path.size() < 3) {
                continue;
            }
            std::vector<double> cum(cutPoly[c].size(), 0.0);
            for (std::size_t i = 1; i < cutPoly[c].size(); ++i) {
                cum[i] = cum[i - 1] + (cutPoly[c][i] - cutPoly[c][i - 1]).norm();
            }
            if (cum.size() < 2 || cum.back() <= 1.0e-12) {
                continue;
            }
            const double minGap = 1.0e-3 * cum.back();
            std::vector<double> arcByPath(path.size(), 0.0);
            std::vector<char> anchor(path.size(), 0);
            std::vector<std::size_t> anchorIndex;
            anchorIndex.reserve(path.size());
            for (std::size_t i = 0; i < path.size(); ++i) {
                const int n = path[i];
                arcByPath[i] = arcLenOf(cutPoly[c], cum, pos[static_cast<std::size_t>(n)]);
                anchor[i] = (isLocked(n) || crossingTarget.count(n) > 0
                             || isBoundaryVertex[static_cast<std::size_t>(n)] != 0)
                                ? 1
                                : 0;
            }
            anchor.front() = 1;
            anchor.back() = 1;
            for (std::size_t i = 0; i < path.size(); ++i) {
                if (anchor[i] != 0) {
                    anchorIndex.push_back(i);
                }
            }
            for (std::size_t a = 0; a + 1 < anchorIndex.size(); ++a) {
                const std::size_t begin = anchorIndex[a];
                const std::size_t end = anchorIndex[a + 1];
                if (end <= begin + 1) {
                    continue;
                }
                const double beginArc = arcByPath[begin];
                const double endArc = arcByPath[end];
                const double span = endArc - beginArc;
                const std::size_t freeCount = end - begin - 1;
                if (!(span > 1.0e-12) || freeCount == 0) {
                    continue;
                }
                const double gap = std::min(minGap, 0.45 * span / static_cast<double>(freeCount + 1));
                if (!(gap > 1.0e-12)) {
                    continue;
                }
                double previousArc = beginArc;
                for (std::size_t i = begin + 1; i < end; ++i) {
                    const std::size_t remainingSteps = end - i;
                    const double lower = previousArc + gap;
                    const double upper = endArc - gap * static_cast<double>(remainingSteps);
                    double targetArc = arcByPath[i];
                    if (lower <= upper) {
                        targetArc = std::clamp(targetArc, lower, upper);
                    } else {
                        const double t = static_cast<double>(i - begin)
                                         / static_cast<double>(end - begin);
                        targetArc = beginArc + span * t;
                    }
                    pos[static_cast<std::size_t>(path[i])] = pointAtArc(cutPoly[c], cum, targetArc);
                    arcByPath[i] = targetArc;
                    previousArc = targetArc;
                }
            }
        }
    }

    if (snapFraction > 0.0) {
        std::vector<double> originalArea2(static_cast<std::size_t>(fcount), 0.0);
        for (int f = 0; f < fcount; ++f) {
            const std::array<int, 3>& tri = faces_[static_cast<std::size_t>(f)];
            const Vector3& a = vertices_[static_cast<std::size_t>(tri[0])];
            const Vector3& b = vertices_[static_cast<std::size_t>(tri[1])];
            const Vector3& c = vertices_[static_cast<std::size_t>(tri[2])];
            originalArea2[static_cast<std::size_t>(f)] = (b - a).cross(c - a).norm();
        }
        const double absoluteAreaFloor = 1.0e-12 * std::max(1.0, scale_ * scale_);
        const auto signedArea2WithCandidate = [&](int face, int vertex, const Vector3& candidate) {
            const std::array<int, 3>& tri = faces_[static_cast<std::size_t>(face)];
            std::array<Vector3, 3> p = {
                pos[static_cast<std::size_t>(tri[0])],
                pos[static_cast<std::size_t>(tri[1])],
                pos[static_cast<std::size_t>(tri[2])]
            };
            for (int k = 0; k < 3; ++k) {
                if (tri[static_cast<std::size_t>(k)] == vertex) {
                    p[static_cast<std::size_t>(k)] = candidate;
                    break;
                }
            }
            const Vector3& oa = vertices_[static_cast<std::size_t>(tri[0])];
            const Vector3& ob = vertices_[static_cast<std::size_t>(tri[1])];
            const Vector3& oc = vertices_[static_cast<std::size_t>(tri[2])];
            const Vector3 n0 = (ob - oa).cross(oc - oa);
            const double n0Len = n0.norm();
            if (n0Len <= 1.0e-18) {
                return 0.0;
            }
            return (p[1] - p[0]).cross(p[2] - p[0]).dot(n0 / n0Len);
        };
        const auto candidateKeepsIncidentFaces = [&](int vertex, const Vector3& candidate) {
            for (const int face : vertexFaces_[static_cast<std::size_t>(vertex)]) {
                const double floor = std::max(absoluteAreaFloor,
                                              1.0e-8 * originalArea2[static_cast<std::size_t>(face)]);
                if (signedArea2WithCandidate(face, vertex, candidate) <= floor) {
                    return false;
                }
            }
            return true;
        };
        std::vector<int> movable;
        movable.reserve(seamNodes.size());
        for (const int v : seamNodes) {
            if (crossingTarget.count(v) > 0) {
                continue;
            }
            if ((pos[static_cast<std::size_t>(v)] - vertices_[static_cast<std::size_t>(v)]).norm()
                > 1.0e-12 * std::max(1.0, scale_)) {
                movable.push_back(v);
            }
        }
        for (int pass = 0; pass < 4; ++pass) {
            bool adjusted = false;
            for (const int v : movable) {
                const Vector3 target = pos[static_cast<std::size_t>(v)];
                if (candidateKeepsIncidentFaces(v, target)) {
                    continue;
                }
                const Vector3 origin = vertices_[static_cast<std::size_t>(v)];
                if (!candidateKeepsIncidentFaces(v, origin)) {
                    continue;
                }
                double lo = 0.0;
                double hi = 1.0;
                for (int iter = 0; iter < 40; ++iter) {
                    const double mid = 0.5 * (lo + hi);
                    const Vector3 cand = origin + (target - origin) * mid;
                    if (candidateKeepsIncidentFaces(v, cand)) {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                const Vector3 backedOff = origin + (target - origin) * lo;
                if ((backedOff - target).norm() > 1.0e-12 * std::max(1.0, scale_)) {
                    adjusted = true;
                }
                pos[static_cast<std::size_t>(v)] = backedOff;
            }
            if (!adjusted) {
                break;
            }
        }

        // 交点只允许拓扑 vstar 精确占用。其它普通 seam 节点如果也被投影到同一个
        // 交点核心区，虽然局部三角形可能未翻转，但视觉/后续分片会出现多个点重合。
        // 对这类节点沿“原位置 -> 吸附目标”回退，同时继续满足局部面积约束。
        const double crossingClearance =
            std::max(1.0e-8 * std::max(1.0, scale_), 0.035 * representativeEdgeLength);
        const double crossingClearance2 = crossingClearance * crossingClearance;
        const auto nearestCrossingTarget = [&](const Vector3& p, Vector3* nearest) {
            double best = std::numeric_limits<double>::max();
            Vector3 bestPoint = p;
            for (const auto& entry : crossingTarget) {
                const double d2 = (p - entry.second).squaredNorm();
                if (d2 < best) {
                    best = d2;
                    bestPoint = entry.second;
                }
            }
            if (nearest != nullptr) {
                *nearest = bestPoint;
            }
            return best;
        };
        if (!crossingTarget.empty()) {
            for (int pass = 0; pass < 4; ++pass) {
                bool adjusted = false;
                for (const int v : movable) {
                    if (crossingTarget.count(v) > 0
                        || isBoundaryVertex[static_cast<std::size_t>(v)] != 0) {
                        continue;
                    }
                    Vector3 crossing = pos[static_cast<std::size_t>(v)];
                    if (nearestCrossingTarget(pos[static_cast<std::size_t>(v)], &crossing)
                        >= crossingClearance2) {
                        continue;
                    }

                    const Vector3 origin = vertices_[static_cast<std::size_t>(v)];
                    const Vector3 target = pos[static_cast<std::size_t>(v)];
                    if (!candidateKeepsIncidentFaces(v, origin)) {
                        continue;
                    }

                    const auto safeAwayFromCrossing = [&](const Vector3& candidate) {
                        return candidateKeepsIncidentFaces(v, candidate)
                               && (candidate - crossing).squaredNorm() >= crossingClearance2;
                    };

                    Vector3 backedOff = origin;
                    if (safeAwayFromCrossing(origin)) {
                        double lo = 0.0;
                        double hi = 1.0;
                        for (int iter = 0; iter < 40; ++iter) {
                            const double mid = 0.5 * (lo + hi);
                            const Vector3 cand = origin + (target - origin) * mid;
                            if (safeAwayFromCrossing(cand)) {
                                lo = mid;
                            } else {
                                hi = mid;
                            }
                        }
                        backedOff = origin + (target - origin) * lo;
                    }

                    if ((backedOff - target).norm() > 1.0e-12 * std::max(1.0, scale_)) {
                        adjusted = true;
                    }
                    pos[static_cast<std::size_t>(v)] = backedOff;
                }
                if (!adjusted) {
                    break;
                }
            }
        }
    }

    if (debugOut != nullptr) {
        debugOut->moves.clear();
        debugOut->crossings.clear();
        for (const int v : seamNodes) {
            debugOut->moves.push_back({vertices_[static_cast<std::size_t>(v)],
                                       pos[static_cast<std::size_t>(v)]});
        }
        for (const auto& entry : crossingTarget) {
            debugOut->crossings.push_back(entry.second);
        }
    }

    // 泛洪分区：跨非缝、非边界边连通。
    const auto edgeIsSeam = [&](int a, int b) {
        return seamEdges.count(a < b ? std::make_pair(a, b) : std::make_pair(b, a)) > 0;
    };
    std::vector<int> region(static_cast<std::size_t>(fcount), -1);
    int regionCount = 0;
    for (int f0 = 0; f0 < fcount; ++f0) {
        if (region[static_cast<std::size_t>(f0)] != -1) {
            continue;
        }
        const int rid = regionCount++;
        std::vector<int> stack{f0};
        region[static_cast<std::size_t>(f0)] = rid;
        while (!stack.empty()) {
            const int f = stack.back();
            stack.pop_back();
            const std::array<int, 3>& tri = faces_[static_cast<std::size_t>(f)];
            for (int e = 0; e < 3; ++e) {
                const int a = tri[static_cast<std::size_t>(e)];
                const int b = tri[static_cast<std::size_t>((e + 1) % 3)];
                if (edgeIsSeam(a, b)) {
                    continue;
                }
                const auto it = edgeFaces_.find(edgeKey(a, b));
                if (it == edgeFaces_.end()) {
                    continue;
                }
                for (const int nf : it->second) {
                    if (nf != f && region[static_cast<std::size_t>(nf)] == -1) {
                        region[static_cast<std::size_t>(nf)] = rid;
                        stack.push_back(nf);
                    }
                }
            }
        }
    }

    // 每区子网格 + 局部顶点映射 + 全局顶点表（供边界分类）。
    result.resize(static_cast<std::size_t>(regionCount));
    std::vector<std::unordered_map<int, int>> localOf(static_cast<std::size_t>(regionCount));
    std::vector<std::vector<int>> globalOf(static_cast<std::size_t>(regionCount));
    for (int f = 0; f < fcount; ++f) {
        const int rid = region[static_cast<std::size_t>(f)];
        if (rid < 0) {
            continue;
        }
        CutPanelMesh& pm = result[static_cast<std::size_t>(rid)];
        const std::array<int, 3>& tri = faces_[static_cast<std::size_t>(f)];
        std::array<int, 3> loc = {0, 0, 0};
        for (int k = 0; k < 3; ++k) {
            const int gv = tri[static_cast<std::size_t>(k)];
            auto it = localOf[static_cast<std::size_t>(rid)].find(gv);
            if (it == localOf[static_cast<std::size_t>(rid)].end()) {
                const int li = static_cast<int>(pm.vertices.size());
                localOf[static_cast<std::size_t>(rid)].emplace(gv, li);
                globalOf[static_cast<std::size_t>(rid)].push_back(gv);
                pm.vertices.push_back(pos[static_cast<std::size_t>(gv)]);
                pm.vertexUv.push_back(hasUv_ ? vertexUv_[static_cast<std::size_t>(gv)]
                                             : std::array<double, 2>{0.0, 0.0});
                pm.vertexSubnode.push_back(vertexSubnodeId(gv));
                loc[static_cast<std::size_t>(k)] = li;
            } else {
                loc[static_cast<std::size_t>(k)] = it->second;
            }
        }
        pm.triangles.push_back(loc);
        pm.sourceFace.push_back(f);
        pm.sourceElementId.push_back(faceSourceElementId(f));
    }

    // 边界边分类：区内只被一个三角形用到的边即区边界；缝边→seam，否则原膜边界。
    for (int rid = 0; rid < regionCount; ++rid) {
        CutPanelMesh& pm = result[static_cast<std::size_t>(rid)];
        const std::vector<int>& g = globalOf[static_cast<std::size_t>(rid)];
        std::map<std::pair<int, int>, int> count; // 局部边 -> 计数
        for (const std::array<int, 3>& tri : pm.triangles) {
            for (int e = 0; e < 3; ++e) {
                int a = tri[static_cast<std::size_t>(e)];
                int b = tri[static_cast<std::size_t>((e + 1) % 3)];
                if (a > b) {
                    std::swap(a, b);
                }
                ++count[{a, b}];
            }
        }
        for (const auto& entry : count) {
            if (entry.second != 1) {
                continue;
            }
            const int la = entry.first.first;
            const int lb = entry.first.second;
            const int ga = g[static_cast<std::size_t>(la)];
            const int gb = g[static_cast<std::size_t>(lb)];
            CutPanelMesh::BoundaryEdge be;
            be.a = la;
            be.b = lb;
            be.seam = edgeIsSeam(ga, gb);
            const std::uint32_t lo = static_cast<std::uint32_t>(std::min(ga, gb));
            const std::uint32_t hi = static_cast<std::uint32_t>(std::max(ga, gb));
            be.seamKey = (static_cast<std::uint64_t>(lo) << 32) | hi;
            pm.boundaryEdges.push_back(be);
        }
    }
    return result;
}

std::vector<std::vector<int>> MembraneMesh::boundaryLoops() const {
    // 收集边界边（仅一个邻接面）的顶点邻接关系。
    std::map<int, std::vector<int>> boundaryAdj;
    for (const auto& entry : edgeFaces_) {
        if (entry.second.size() == 1) {
            boundaryAdj[entry.first.first].push_back(entry.first.second);
            boundaryAdj[entry.first.second].push_back(entry.first.first);
        }
    }
    const auto edgeId = [](int a, int b) {
        return a < b ? std::pair<int, int>{a, b} : std::pair<int, int>{b, a};
    };
    std::vector<std::vector<int>> loops;
    std::set<std::pair<int, int>> usedEdges;
    for (const auto& start : boundaryAdj) {
        for (const int firstNext : start.second) {
            if (usedEdges.count(edgeId(start.first, firstNext)) > 0) {
                continue;
            }
            std::vector<int> loop;
            int prev = start.first;
            int cur = firstNext;
            loop.push_back(prev);
            usedEdges.insert(edgeId(prev, cur));
            bool ok = true;
            while (cur != start.first) {
                loop.push_back(cur);
                const auto it = boundaryAdj.find(cur);
                if (it == boundaryAdj.end()) {
                    ok = false;
                    break;
                }
                int nxt = -1;
                for (const int cand : it->second) {
                    if (cand == prev) {
                        continue;
                    }
                    if (usedEdges.count(edgeId(cur, cand)) > 0) {
                        continue;
                    }
                    nxt = cand;
                    break;
                }
                if (nxt < 0) {
                    ok = false;
                    break;
                }
                usedEdges.insert(edgeId(cur, nxt));
                prev = cur;
                cur = nxt;
                if (loop.size() > vertices_.size() + 1) {
                    ok = false;
                    break;
                }
            }
            if (ok && loop.size() >= 3) {
                loops.push_back(std::move(loop));
            }
        }
    }
    return loops;
}

MeshCurve MembraneMesh::closedBoundaryCurve(const std::vector<int>& loop) const {
    MeshCurve curve;
    if (loop.size() < 3) {
        return curve;
    }
    curve.nodes.reserve(loop.size() + 1);
    for (const int v : loop) {
        MeshSurfacePoint point;
        point.kind = MeshSurfacePoint::Kind::Vertex;
        point.vertex = v;
        curve.nodes.push_back(point);
    }
    // 闭合：末节点回到首顶点，使排布中边界成环。
    MeshSurfacePoint closing;
    closing.kind = MeshSurfacePoint::Kind::Vertex;
    closing.vertex = loop.front();
    curve.nodes.push_back(closing);
    return curve;
}

} // namespace gt::model
