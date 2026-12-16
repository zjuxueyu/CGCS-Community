#include "model/MembraneMeshArrangement.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <limits>
#include <map>
#include <set>

namespace {
constexpr double kPi = 3.14159265358979323846;
}

// 网格曲线网络（mesh arrangement）核心的解析/一致性自测。无需工程文件，
// 由 `cgcs --selftest-mesh-arrangement` 触发。全部用例通过返回 0。

namespace gt::model {

namespace {

int g_failures = 0;

void check(bool condition, const char* name, double observed = 0.0) {
    if (condition) {
        std::printf("  [ok]   %s\n", name);
    } else {
        std::printf("  [FAIL] %s (observed=%.3e)\n", name, observed);
        ++g_failures;
    }
}

// 在参数方格 [0,1]^2 上按 func 采样生成三角网格（无 PN 数据）。
MembraneMeshBuildInput buildGrid(int n, const std::function<Vector3(double, double)>& func) {
    MembraneMeshBuildInput input;
    const int side = n + 1;
    input.vertices.reserve(static_cast<std::size_t>(side) * side);
    for (int j = 0; j < side; ++j) {
        for (int i = 0; i < side; ++i) {
            const double gx = static_cast<double>(i) / static_cast<double>(n);
            const double gy = static_cast<double>(j) / static_cast<double>(n);
            input.vertices.push_back(func(gx, gy));
        }
    }
    const auto idx = [side](int i, int j) { return j * side + i; };
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            input.faces.push_back({idx(i, j), idx(i + 1, j), idx(i + 1, j + 1)});
            input.faces.push_back({idx(i, j), idx(i + 1, j + 1), idx(i, j + 1)});
        }
    }
    return input;
}

double planeDistance(const Vector3& p, const Vector3& point, const Vector3& normal) {
    return (p - point).dot(normal) / normal.norm();
}

// 用例 1：平面网格上两条正交直线割线交于解析点。
void testFlatCross() {
    std::printf("[test] flat orthogonal cuts\n");
    MembraneMesh mesh;
    std::string error;
    if (!mesh.build(buildGrid(8, [](double gx, double gy) { return Vector3(gx, gy, 0.0); }), &error)) {
        check(false, "build flat mesh");
        return;
    }
    const Vector3 p1(0.37, 0.0, 0.0);
    const Vector3 n1(1.0, 0.0, 0.0);
    const Vector3 p2(0.0, 0.51, 0.0);
    const Vector3 n2(0.0, 1.0, 0.0);
    const MeshCurve curveA = mesh.curveFromPlane(p1, n1);
    const MeshCurve curveB = mesh.curveFromPlane(p2, n2);
    check(curveA.nodes.size() >= 2, "curve A spans mesh");
    check(curveB.nodes.size() >= 2, "curve B spans mesh");
    const std::vector<CurveCrossing> crossings = mesh.intersectCurves(curveA, curveB);
    check(crossings.size() == 1, "exactly one crossing", static_cast<double>(crossings.size()));
    if (crossings.size() == 1) {
        const Vector3 pos = mesh.positionPl(crossings.front().at);
        const double err = (pos - Vector3(0.37, 0.51, 0.0)).norm();
        check(err < 1.0e-12, "crossing at analytic point", err);
    }
}

// 用例 2：圆柱上 z=const 平面割线所有交点 z 精确等于常数（轴对齐线性插值）。
void testCylinderPlane() {
    std::printf("[test] cylinder z-plane cut\n");
    MembraneMesh mesh;
    std::string error;
    const auto cyl = [](double gx, double gy) {
        const double theta = gx * kPi;
        const double z = gy * 2.0;
        return Vector3(std::cos(theta), std::sin(theta), z);
    };
    if (!mesh.build(buildGrid(10, cyl), &error)) {
        check(false, "build cylinder mesh");
        return;
    }
    const Vector3 point(0.0, 0.0, 1.3);
    const Vector3 normal(0.0, 0.0, 1.0);
    const MeshCurve curve = mesh.curveFromPlane(point, normal);
    check(curve.nodes.size() >= 2, "cut curve spans mesh");
    double maxZErr = 0.0;
    for (const MeshSurfacePoint& node : curve.nodes) {
        maxZErr = std::max(maxZErr, std::abs(mesh.positionPl(node).z() - 1.3));
    }
    check(maxZErr < 1.0e-12, "all crossings on z=1.3", maxZErr);
}

// 用例 3（核心）：弯曲网格上两条平面割线的交点严格落在两个平面上。
void testCurvedIntersectionOnPlanes() {
    std::printf("[test] curved-surface intersection lies on both planes\n");
    MembraneMesh mesh;
    std::string error;
    const auto paraboloid = [](double gx, double gy) {
        const double x = 2.0 * gx - 1.0;
        const double y = 2.0 * gy - 1.0;
        return Vector3(x, y, 0.3 * (x * x + y * y));
    };
    if (!mesh.build(buildGrid(16, paraboloid), &error)) {
        check(false, "build paraboloid mesh");
        return;
    }
    const Vector3 p1(0.0, 0.0, 0.0);
    const Vector3 n1(1.0, 0.0, 0.2);
    const Vector3 p2(0.0, 0.0, 0.0);
    const Vector3 n2(0.0, 1.0, -0.15);
    const MeshCurve curveA = mesh.curveFromPlane(p1, n1);
    const MeshCurve curveB = mesh.curveFromPlane(p2, n2);
    const std::vector<CurveCrossing> crossings = mesh.intersectCurves(curveA, curveB);
    check(!crossings.empty(), "at least one crossing", static_cast<double>(crossings.size()));
    const double tol = 1.0e-9 * mesh.scale();
    double maxErr = 0.0;
    double prevParam = -std::numeric_limits<double>::max();
    bool sorted = true;
    for (const CurveCrossing& crossing : crossings) {
        const Vector3 pos = mesh.positionPl(crossing.at);
        maxErr = std::max(maxErr, std::abs(planeDistance(pos, p1, n1)));
        maxErr = std::max(maxErr, std::abs(planeDistance(pos, p2, n2)));
        if (crossing.paramA < prevParam) {
            sorted = false;
        }
        prevParam = crossing.paramA;
    }
    check(maxErr < tol, "crossings lie on both planes", maxErr);
    check(sorted, "crossings sorted by paramA");
}

// 用例 4：PN 求值在平面网格上等于线性，且顶点处 PN = 顶点。
void testPnConsistency() {
    std::printf("[test] PN evaluation consistency\n");
    MembraneMeshBuildInput input =
        buildGrid(4, [](double gx, double gy) { return Vector3(gx, gy, 0.0); });
    input.faceCornerNormals.assign(input.faces.size(),
                                   {Vector3(0, 0, 1), Vector3(0, 0, 1), Vector3(0, 0, 1)});
    input.faceCreaseEdge.assign(input.faces.size(), {false, false, false});
    input.faceCurvedEdge.assign(input.faces.size(), {false, false, false});
    input.faceCurveControl.assign(input.faces.size(), {});
    MembraneMesh mesh;
    std::string error;
    if (!mesh.build(std::move(input), &error)) {
        check(false, "build flat PN mesh");
        return;
    }
    MeshSurfacePoint facePoint;
    facePoint.kind = MeshSurfacePoint::Kind::Face;
    facePoint.face = 0;
    facePoint.bary = {0.3, 0.45, 0.25};
    const double err = (mesh.positionPn(facePoint) - mesh.positionPl(facePoint)).norm();
    check(err < 1.0e-12, "PN == PL on planar face", err);

    MeshSurfacePoint vertexPoint;
    vertexPoint.kind = MeshSurfacePoint::Kind::Vertex;
    vertexPoint.vertex = 5;
    const double vErr = (mesh.positionPn(vertexPoint) - mesh.vertexPosition(5)).norm();
    check(vErr < 1.0e-12, "PN at vertex == vertex", vErr);
}

// 用例 5：平面网格两交叉割线切分 → 4 片、三角形数守恒、面积和守恒、缝键共享。
void testMeshCut() {
    std::printf("[test] cut mesh into panels (edge-path)\n");
    MembraneMesh mesh;
    std::string error;
    if (!mesh.build(buildGrid(8, [](double gx, double gy) { return Vector3(gx, gy, 0.0); }), &error)) {
        check(false, "build flat mesh");
        return;
    }
    const MeshCurve cutA = mesh.curveFromPlane(Vector3(0.37, 0.0, 0.0), Vector3(1.0, 0.0, 0.0));
    const MeshCurve cutB = mesh.curveFromPlane(Vector3(0.0, 0.51, 0.0), Vector3(0.0, 1.0, 0.0));
    check(cutA.nodes.size() >= 2 && cutB.nodes.size() >= 2, "plane cuts built");
    // snap=0：精确分区，面积/计数严格守恒。
    const std::vector<CutPanelMesh> panels = mesh.cutMeshAlongCurves({cutA, cutB}, 0.0);
    check(panels.size() == 4, "two crossing cuts -> 4 panels", static_cast<double>(panels.size()));

    int totalTris = 0;
    double totalArea = 0.0;
    std::map<std::uint64_t, int> seamKeyPanels; // 缝键 -> 出现的面片数
    for (const CutPanelMesh& pm : panels) {
        totalTris += static_cast<int>(pm.triangles.size());
        for (const std::array<int, 3>& tri : pm.triangles) {
            const Vector3& a = pm.vertices[static_cast<std::size_t>(tri[0])];
            const Vector3& b = pm.vertices[static_cast<std::size_t>(tri[1])];
            const Vector3& c = pm.vertices[static_cast<std::size_t>(tri[2])];
            totalArea += 0.5 * (b - a).cross(c - a).norm();
        }
        std::set<std::uint64_t> keys;
        for (const CutPanelMesh::BoundaryEdge& be : pm.boundaryEdges) {
            if (be.seam) {
                keys.insert(be.seamKey);
            }
        }
        for (const std::uint64_t k : keys) {
            ++seamKeyPanels[k];
        }
    }
    check(totalTris == mesh.faceCount(), "triangle count preserved (partition)",
          static_cast<double>(totalTris - mesh.faceCount()));
    check(std::abs(totalArea - 1.0) < 1.0e-9, "panel area sum == mesh area", std::abs(totalArea - 1.0));

    bool sharedSeams = !seamKeyPanels.empty();
    for (const auto& entry : seamKeyPanels) {
        if (entry.second != 2) {
            sharedSeams = false;
        }
    }
    check(sharedSeams, "every seam edge shared by exactly 2 panels");

    // snap>0：检查不产生反向三角形（法线 z 同号）。
    MembraneMesh::CutSnapDebug snapDebug;
    const std::vector<CutPanelMesh> snapped = mesh.cutMeshAlongCurves({cutA, cutB}, 0.45, &snapDebug);
    check(snapDebug.crossings.size() == 1,
          "cross snap has one topological crossing target",
          static_cast<double>(snapDebug.crossings.size()));
    bool noFlip = !snapped.empty();
    for (const CutPanelMesh& pm : snapped) {
        for (const std::array<int, 3>& tri : pm.triangles) {
            const Vector3& a = pm.vertices[static_cast<std::size_t>(tri[0])];
            const Vector3& b = pm.vertices[static_cast<std::size_t>(tri[1])];
            const Vector3& c = pm.vertices[static_cast<std::size_t>(tri[2])];
            if ((b - a).cross(c - a).z() <= 0.0) {
                noFlip = false;
            }
        }
    }
    check(noFlip, "bounded snap produces no flipped triangles");
}

// T 形交点：一条整割线（边界到边界）+ 一条半割线（边界终止在前一条割线上）。
// 半割线不应被「拉通」到对面边界，且 T 形缝要真正把一侧分成两片 → 共 3 片。
void testMeshCutTJunction() {
    std::printf("[test] T-junction cut (terminate on existing cut)\n");
    MembraneMesh mesh;
    std::string error;
    if (!mesh.build(buildGrid(8, [](double gx, double gy) { return Vector3(gx, gy, 0.0); }), &error)) {
        check(false, "build flat mesh");
        return;
    }
    const MeshCurve cutA = mesh.curveFromPlane(Vector3(0.49, 0.0, 0.0), Vector3(1.0, 0.0, 0.0));
    MeshCurve fullB = mesh.curveFromPlane(Vector3(0.0, 0.51, 0.0), Vector3(0.0, 1.0, 0.0));
    if (cutA.nodes.size() < 2 || fullB.nodes.size() < 2) {
        check(false, "plane cuts built");
        return;
    }
    if (mesh.positionPl(fullB.nodes.front()).x() > mesh.positionPl(fullB.nodes.back()).x()) {
        std::reverse(fullB.nodes.begin(), fullB.nodes.end());
    }
    MeshCurve halfB; // 左边界 → cutA（x≈0.49）处终止
    for (const MeshSurfacePoint& node : fullB.nodes) {
        halfB.nodes.push_back(node);
        if (mesh.positionPl(node).x() >= 0.49) {
            break;
        }
    }
    halfB.startOnBoundary = true;   // 起点在左边界
    halfB.endOnBoundary = false;    // 终点终止在 cutA 上（T 形分支，显式意图）
    check(halfB.nodes.size() >= 2
              && mesh.positionPl(halfB.nodes.back()).x() < 0.95,
          "half cut terminates in interior (not pulled to far boundary)",
          mesh.positionPl(halfB.nodes.back()).x());

    const std::vector<CutPanelMesh> panels = mesh.cutMeshAlongCurves({cutA, halfB}, 0.0);
    check(panels.size() == 3, "boundary cut + T-junction half cut -> 3 panels",
          static_cast<double>(panels.size()));

    int totalTris = 0;
    double totalArea = 0.0;
    std::map<std::uint64_t, int> seamKeyPanels;
    for (const CutPanelMesh& pm : panels) {
        totalTris += static_cast<int>(pm.triangles.size());
        for (const std::array<int, 3>& tri : pm.triangles) {
            const Vector3& a = pm.vertices[static_cast<std::size_t>(tri[0])];
            const Vector3& b = pm.vertices[static_cast<std::size_t>(tri[1])];
            const Vector3& c = pm.vertices[static_cast<std::size_t>(tri[2])];
            totalArea += 0.5 * (b - a).cross(c - a).norm();
        }
        std::set<std::uint64_t> keys;
        for (const CutPanelMesh::BoundaryEdge& be : pm.boundaryEdges) {
            if (be.seam) {
                keys.insert(be.seamKey);
            }
        }
        for (const std::uint64_t k : keys) {
            ++seamKeyPanels[k];
        }
    }
    check(totalTris == mesh.faceCount(), "triangle count preserved (T partition)",
          static_cast<double>(totalTris - mesh.faceCount()));
    check(std::abs(totalArea - 1.0) < 1.0e-9, "T panel area sum == mesh area",
          std::abs(totalArea - 1.0));
    bool sharedSeams = !seamKeyPanels.empty();
    for (const auto& entry : seamKeyPanels) {
        if (entry.second != 2) {
            sharedSeams = false;
        }
    }
    check(sharedSeams, "every T seam edge shared by exactly 2 panels");

    MembraneMesh::CutSnapDebug snapDebug;
    const std::vector<CutPanelMesh> snapped = mesh.cutMeshAlongCurves({cutA, halfB}, 0.45, &snapDebug);
    check(snapDebug.crossings.size() == 1,
          "T snap has one topological crossing target",
          static_cast<double>(snapDebug.crossings.size()));
    bool snappedNoDegenerate = !snapped.empty();
    for (const CutPanelMesh& pm : snapped) {
        for (const std::array<int, 3>& tri : pm.triangles) {
            const Vector3& a = pm.vertices[static_cast<std::size_t>(tri[0])];
            const Vector3& b = pm.vertices[static_cast<std::size_t>(tri[1])];
            const Vector3& c = pm.vertices[static_cast<std::size_t>(tri[2])];
            if ((b - a).cross(c - a).z() <= 1.0e-12) {
                snappedNoDegenerate = false;
            }
        }
    }
    check(snappedNoDegenerate, "T snap produces no degenerate or flipped triangles");
}

void testMeshCutMultiJunction() {
    std::printf("[test] multi-line junction snap\n");
    MembraneMesh mesh;
    std::string error;
    if (!mesh.build(buildGrid(8, [](double gx, double gy) { return Vector3(gx, gy, 0.0); }), &error)) {
        check(false, "build flat mesh");
        return;
    }
    const MeshCurve host = mesh.curveFromPlane(Vector3(0.49, 0.0, 0.0), Vector3(1.0, 0.0, 0.0));
    MeshCurve horizontal = mesh.curveFromPlane(Vector3(0.0, 0.51, 0.0), Vector3(0.0, 1.0, 0.0));
    MeshCurve diagonal = mesh.curveFromPlane(Vector3(0.0, 1.00, 0.0), Vector3(1.0, 1.0, 0.0));
    if (host.nodes.size() < 2 || horizontal.nodes.size() < 2 || diagonal.nodes.size() < 2) {
        check(false, "multi-junction curves built");
        return;
    }
    if (mesh.positionPl(horizontal.nodes.front()).x() > mesh.positionPl(horizontal.nodes.back()).x()) {
        std::reverse(horizontal.nodes.begin(), horizontal.nodes.end());
    }
    MeshCurve leftHalf;
    for (const MeshSurfacePoint& node : horizontal.nodes) {
        leftHalf.nodes.push_back(node);
        if (mesh.positionPl(node).x() >= 0.49) {
            break;
        }
    }
    leftHalf.startOnBoundary = true;
    leftHalf.endOnBoundary = false;

    if (mesh.positionPl(diagonal.nodes.front()).x() > mesh.positionPl(diagonal.nodes.back()).x()) {
        std::reverse(diagonal.nodes.begin(), diagonal.nodes.end());
    }
    MeshCurve diagHalf;
    for (const MeshSurfacePoint& node : diagonal.nodes) {
        diagHalf.nodes.push_back(node);
        if (mesh.positionPl(node).x() >= 0.49) {
            break;
        }
    }
    diagHalf.startOnBoundary = true;
    diagHalf.endOnBoundary = false;

    MembraneMesh::CutSnapDebug snapDebug;
    const std::vector<CutPanelMesh> snapped =
        mesh.cutMeshAlongCurves({host, leftHalf, diagHalf}, 0.45, &snapDebug);
    check(snapDebug.crossings.size() == 1,
          "multi-junction has one topological crossing target",
          static_cast<double>(snapDebug.crossings.size()));
    if (snapDebug.crossings.size() == 1) {
        int crossingOccupants = 0;
        const Vector3 crossing = snapDebug.crossings.front();
        const double crossingCore = 0.02 / 8.0;
        for (const std::array<Vector3, 2>& move : snapDebug.moves) {
            if ((move[1] - crossing).norm() < crossingCore) {
                ++crossingOccupants;
            }
        }
        check(crossingOccupants == 1,
              "only vstar occupies multi-junction crossing",
              static_cast<double>(crossingOccupants));
    }

    bool snappedNoDegenerate = !snapped.empty();
    double minArea2 = std::numeric_limits<double>::max();
    for (const CutPanelMesh& pm : snapped) {
        for (const std::array<int, 3>& tri : pm.triangles) {
            const Vector3& a = pm.vertices[static_cast<std::size_t>(tri[0])];
            const Vector3& b = pm.vertices[static_cast<std::size_t>(tri[1])];
            const Vector3& c = pm.vertices[static_cast<std::size_t>(tri[2])];
            const double area2 = (b - a).cross(c - a).z();
            minArea2 = std::min(minArea2, area2);
            if (area2 <= 1.0e-12) {
                snappedNoDegenerate = false;
            }
        }
    }
    check(snappedNoDegenerate, "multi-junction snap produces no degenerate triangles", minArea2);
}

void testUncutWholePanel() {
    std::printf("[test] uncut mesh becomes one whole panel\n");
    MembraneMesh mesh;
    std::string error;
    if (!mesh.build(buildGrid(5, [](double gx, double gy) { return Vector3(gx, gy, 0.0); }), &error)) {
        check(false, "build uncut flat mesh");
        return;
    }

    const std::vector<CutPanelMesh> panels = mesh.cutMeshAlongCurves({}, 0.45);
    check(panels.size() == 1, "empty cut list returns one panel", static_cast<double>(panels.size()));
    if (panels.empty()) {
        return;
    }
    check(panels.front().triangles.size() == static_cast<std::size_t>(mesh.faceCount()),
          "uncut panel preserves all triangles",
          static_cast<double>(panels.front().triangles.size()));
    bool hasSeamBoundary = false;
    for (const CutPanelMesh::BoundaryEdge& edge : panels.front().boundaryEdges) {
        hasSeamBoundary = hasSeamBoundary || edge.seam;
    }
    check(!hasSeamBoundary, "uncut panel has only source boundary edges");
}

} // namespace

int runMeshArrangementSelfTest() {
    g_failures = 0;
    std::printf("=== MembraneMeshArrangement self-test ===\n");
    testFlatCross();
    testCylinderPlane();
    testCurvedIntersectionOnPlanes();
    testPnConsistency();
    testMeshCut();
    testMeshCutTJunction();
    testMeshCutMultiJunction();
    testUncutWholePanel();
    std::printf("=== %s (%d failure(s)) ===\n", g_failures == 0 ? "PASSED" : "FAILED", g_failures);
    return g_failures == 0 ? 0 : 1;
}

} // namespace gt::model
