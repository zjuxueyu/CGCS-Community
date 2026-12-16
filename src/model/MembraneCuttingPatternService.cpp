#include "analysis/MembraneMaterial.h"
#include "model/MembraneCuttingPatternService.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
#include <QTextStream>

#include <Eigen/Cholesky>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#include <geodesic/geodesic_algorithm_exact.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <locale>
#include <map>
#include <numeric>
#include <queue>
#include <set>
#include <sstream>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "model/GuiModel.h"
#include "model/MembraneMeshArrangement.h"
#include "model/MembranePatternGeometry.h"

namespace {

using gt::math::Matrix;
using gt::math::Vector;
using gt::math::Vector3;
using gt::model::Element;
using gt::model::BeamElement;
using gt::model::Constraint;
using gt::model::GuiModel;
using gt::model::GeneralizedNode;
using gt::model::MembraneCuttingPatternOptions;
using gt::model::MembraneCuttingInteractiveLine;
using gt::model::MembraneCuttingInteractiveLineCacheEntry;
using gt::model::MembraneCuttingInteractiveOptions;
using gt::model::MembraneCuttingInteractivePreview;
using gt::model::MembraneCuttingInteractivePreviewCache;
using gt::model::MembraneCuttingControlPoint;
using gt::model::MembraneCuttingManualLineSeed;
using gt::model::MembraneCuttingPatternPreview;
using gt::model::MembraneCuttingPatternResult;
using gt::model::MembraneCuttingProgress;
using gt::model::MembraneCuttingProgressCallback;
using gt::model::MembraneCuttingPreviewPlane;
using gt::model::MembraneCuttingLineMode;
using gt::model::CurveCrossing;
using gt::model::CutPanelMesh;
using gt::model::MembraneMesh;
using gt::model::MembraneMeshBuildInput;
using gt::model::MeshCurve;
using gt::model::MeshSurfacePoint;
using gt::model::MembranePatternPanel;
using gt::model::MembranePatternTriangle;
using gt::model::MembranePatternVertex;
using gt::model::Subnode;

constexpr double kEps = 1.0e-9;
constexpr double kPi = 3.141592653589793238462643383279502884;

// 在少量工作线程上执行 count 个相互独立的任务（任务不得抛异常、只能写各自的
// 输出槽）。裁剪线的精确测地线（MMP）每条独立、只读共享网格，密网格下单条
// 就要秒级，按线并行即可线性提速且结果与顺序计算一致。线程数封顶以限制内存
// （每个 MMP 实例自带一份网格副本和波前区间）。
template <typename Task>
void parallelFor(std::size_t count, const Task& task) {
    constexpr std::size_t kMaxThreads = 6;
    // CGCS_CUTTING_SERIAL=1 强制顺序执行（排查或内存紧张时用）。
    static const bool forceSerial = std::getenv("CGCS_CUTTING_SERIAL") != nullptr;
    const std::size_t hardware = std::max<std::size_t>(1, std::thread::hardware_concurrency());
    const std::size_t threadCount = forceSerial ? 1 : std::min({count, hardware, kMaxThreads});
    if (threadCount <= 1) {
        for (std::size_t index = 0; index < count; ++index) {
            task(index);
        }
        return;
    }
    std::atomic<std::size_t> next{0};
    const auto worker = [&]() {
        for (std::size_t index = next.fetch_add(1); index < count; index = next.fetch_add(1)) {
            task(index);
        }
    };
    std::vector<std::thread> threads;
    threads.reserve(threadCount - 1);
    for (std::size_t t = 0; t + 1 < threadCount; ++t) {
        threads.emplace_back(worker);
    }
    worker();
    for (std::thread& thread : threads) {
        thread.join();
    }
}

bool nearlyEqual(double a, double b, double tolerance = 1.0e-10) {
    return std::abs(a - b) <= tolerance * std::max({1.0, std::abs(a), std::abs(b)});
}

bool sameManualLineSeed(const MembraneCuttingManualLineSeed& a,
                        const MembraneCuttingManualLineSeed& b) {
    return a.startPointId == b.startPointId
           && a.endPointId == b.endPointId
           && a.lineMode == b.lineMode
           && a.hasUv == b.hasUv
           && a.startOnBoundary == b.startOnBoundary
           && a.endOnBoundary == b.endOnBoundary
           && nearlyEqual(a.startU, b.startU)
           && nearlyEqual(a.startV, b.startV)
           && nearlyEqual(a.endU, b.endU)
           && nearlyEqual(a.endV, b.endV);
}

struct ParamPoint {
    double u = 0.0;
    double v = 0.0;
};

struct BoundaryHit {
    ParamPoint point;
    int edgeIndex = 0;
    double t = 0.0;
};

struct ParamCurve {
    std::vector<ParamPoint> points;
    // 端点意图：true=膜边界端点；false=终止在另一条裁剪线上（T 形分支）。默认两端
    // 都在边界（自动 strip / 整条横贯割线）。手动 T 形线由种子端点是否在边界设定。
    bool startOnBoundary = true;
    bool endOnBoundary = true;
    // 该行自己的线型（逐种子，不是全局）。生成/划分时必须按它实现 MeshCurve，否则
    // 全局线型会把测地线 T 形分支当成平面整切→竖直整切拉通。
    MembraneCuttingLineMode lineMode = MembraneCuttingLineMode::Geodesic;
    // 该行是膜外边界弧（strip 路径在 rows 首/末放边界，供草稿用），不是裁剪线。
    // 继承切分时必须跳过——否则会按其两端点求一条「穿过内部」的测地弦，凭空多切出
    // 一堆碎块（间距很大/整块裁剪时尤甚）。
    bool isMembraneBoundary = false;

    double vAt(double u) const {
        if (points.empty()) {
            return 0.0;
        }
        if (points.size() == 1 || u <= points.front().u) {
            return points.front().v;
        }
        if (u >= points.back().u) {
            return points.back().v;
        }
        auto upper = std::lower_bound(points.begin(),
                                      points.end(),
                                      u,
                                      [](const ParamPoint& point, double target) {
                                          return point.u < target;
                                      });
        if (upper == points.begin()) {
            return upper->v;
        }
        const auto lower = std::prev(upper);
        const double span = upper->u - lower->u;
        if (std::abs(span) <= kEps) {
            return lower->v;
        }
        const double t = std::clamp((u - lower->u) / span, 0.0, 1.0);
        return lower->v + (upper->v - lower->v) * t;
    }
};

struct SourceTriangle {
    int elementId = 0;
    std::array<int, 3> subnodeIds = {0, 0, 0};
    std::array<Vector3, 3> xyz = {
        Vector3::Zero(),
        Vector3::Zero(),
        Vector3::Zero()
    };
    std::array<ParamPoint, 3> uv = {};
    // PN 局部光滑插值用（见 evaluatePnTriangle）：逐角单位法线（折痕两侧分开
    // 平均，零向量表示不可用、求值时回退线性）；creaseEdge[k] 标记角 k 与角
    // (k+1)%3 之间的边是折痕/边界边。
    std::array<Vector3, 3> cornerNormals = {Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
    std::array<bool, 3> creaseEdge = {true, true, true};
    // 膜边界曲线化：边界（索）的物理形状是光滑曲线，折线只是网格离散。
    // curvedBoundaryEdge[k] 为真时边 k 用 boundaryCurveControl[k] 里的两个
    // Bézier 内控制点（[0] 靠角 k，[1] 靠角 (k+1)%3），优先级高于 creaseEdge
    // 的直线化。锚点之间的边界曲线与回代索链基准按构造是同一条曲线。
    std::array<bool, 3> curvedBoundaryEdge = {false, false, false};
    std::array<std::array<Vector3, 2>, 3> boundaryCurveControl = {};
    double forceValue = 0.0;
    double membraneE1 = 0.0;
    double membraneE2 = 0.0;
    double membraneG12 = 0.0;
    double elasticModulus = 0.0;
    double stiffness = 0.0;
    double thickness = 0.0;
    double poissonRatio = 0.3;
    double membraneNu12 = 0.3;
    double materialAngle = 0.0;
    int analysisType = 0;
    bool orthotropic = false;
    bool hasReferenceMetric = false;
    std::array<double, 3> referenceMetric = {0.0, 0.0, 0.0};
    double targetN1 = 0.0;
    double targetN2 = 0.0;
    double targetN12 = 0.0;
};

struct SourceData {
    std::vector<SourceTriangle> triangles;
    std::vector<int> elementIds;
    std::unordered_map<int, Vector3> xyzBySubnode;
    std::unordered_map<int, ParamPoint> uvBySubnode;
    // 结构锚点（structuralAnchorSubnodes，结构度≠2 的 subnode）：边界曲线化
    // 在这些顶点保持硬角点，与回代索链端点按构造一致。
    std::set<int> boundaryCornerSubnodes;
    // 被索（线单元）覆盖的边界边 subnode 对（归一化 a<b）。边界曲线化只对
    // 这些边生效：自由边没有物理曲线可言，梁在回代链里恒为两点直线段，
    // 曲线化它们只会让膜边界偏离回代基准。
    std::set<std::pair<int, int>> cableBoundaryEdges;
};

// ---- 边界折线 → 三次曲线的共享规则 -------------------------------------
// 膜边界 PN 光滑（computeSourceCornerNormals）和回代索链基准
// 必须拟合同一条曲线，否则回代几何会把边界节点
// 拉离展平参考度量、注入强迫应变。两边共用下面的切向规则与控制点构造：
// 顶点切向 = 相邻两段单位方向的平均；结构锚点、分叉点、转角 ≥ 0.35 rad
// （与重采样 isSharpCorner 同阈值）视为角点，角点侧切向退化为弦向，两侧
// 皆角点时 span 精确退化为直线段（直线索/梁因此不受影响）。
constexpr double kBoundaryCornerTurnAngle = 0.35;

// 顶点切向：prev→self→next 的两段单位方向平均。转角超阈值或近退化时返回
// false（角点）。对邻居顺序对称：交换 prev/next 只翻转切向符号，符号在
// cubicBoundaryControls 里按弦向对齐。
bool smoothVertexTangent(const Vector3& prev,
                         const Vector3& self,
                         const Vector3& next,
                         Vector3* tangentOut) {
    const Vector3 inbound = self - prev;
    const Vector3 outbound = next - self;
    const double inLength = inbound.norm();
    const double outLength = outbound.norm();
    if (!(inLength > 1.0e-12) || !(outLength > 1.0e-12)) {
        return false;
    }
    const Vector3 inDir = inbound / inLength;
    const Vector3 outDir = outbound / outLength;
    const double cosTurn = std::clamp(inDir.dot(outDir), -1.0, 1.0);
    if (std::acos(cosTurn) >= kBoundaryCornerTurnAngle) {
        return false;
    }
    const Vector3 sum = inDir + outDir;
    const double sumLength = sum.norm();
    if (!(sumLength > 1.0e-12)) {
        return false;
    }
    *tangentOut = sum / sumLength;
    return true;
}

// span 的三次 Hermite（弦长参数化）写成 Bézier 内控制点：c = 端点 ± (L/3)·切向。
// 切向为空（角点）的一侧用弦向；切向符号按弦向对齐，调用方无需关心方向。
void cubicBoundaryControls(const Vector3& a,
                           const Vector3& b,
                           const Vector3* tangentA,
                           const Vector3* tangentB,
                           Vector3* controlA,
                           Vector3* controlB) {
    const Vector3 chord = b - a;
    const double length = chord.norm();
    if (!(length > 1.0e-12)) {
        *controlA = a;
        *controlB = b;
        return;
    }
    const Vector3 chordDir = chord / length;
    Vector3 dirA = tangentA != nullptr ? *tangentA : chordDir;
    Vector3 dirB = tangentB != nullptr ? *tangentB : chordDir;
    if (dirA.dot(chordDir) < 0.0) {
        dirA = -dirA;
    }
    if (dirB.dot(chordDir) < 0.0) {
        dirB = -dirB;
    }
    *controlA = a + dirA * (length / 3.0);
    *controlB = b - dirB * (length / 3.0);
}

Vector3 cubicSpanPoint(const Vector3& a,
                       const Vector3& controlA,
                       const Vector3& controlB,
                       const Vector3& b,
                       double t) {
    const double s = 1.0 - t;
    return a * (s * s * s) + controlA * (3.0 * s * s * t) + controlB * (3.0 * s * t * t)
           + b * (t * t * t);
}

// PN（point-normal）三角形求值：用顶点坐标 + 逐角法线构造三次 Bézier 面片，
// 把源网格的分片线性插值升级为跨边水密、视觉 G1 的局部 C1 近似——折面网格
// 把曲率全部集中在顶点/边上，裁剪片回代后应力尖峰正好钉在这些原网格点处，
// 摊开曲率即可缓解。约束：
// - 内部折痕边（脊谷索、裁剪线）两侧都退化为直线边控制点，相邻面片共享
//   同一条直线边——既保留折痕又不裂缝；三边全直时整片精确退化为线性插值。
// - 边界边带显式曲线控制点时（curvedEdge，锚点之间的索边界）用之，优先于
//   折痕直线化；该曲线与回代索链基准是同一条（见 cubicBoundaryControls）。
// - 逐角法线缺失（零向量）时该边退化直线，行为与升级前一致。
// - 边曲线只依赖该边两端的顶点和法线/控制点，跨折痕扇区的法线按边自身归属，
//   故共享缝两侧采样仍按构造一致。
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
    // 边 k 上靠近角 a 的控制点；光滑边把弦向量在角法线方向的分量压掉。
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

// 计算 PN 插值所需的逐角法线与折痕标记。折痕判定：边界边、非流形边，或两侧
// 面法线夹角超过 30°——粗网格上光滑曲面的相邻面法线偏差约为单元尺寸×曲率
//（实测 10–15° 量级），脊谷索/裁剪线折痕远超此值；误判为折痕只是局部退回
// 线性（即原行为），方向安全。逐角法线在不跨折痕的三角形扇区内做面积加权
// 平均；源单元绕向可能不一致，遍历时按共享边的顶点顺序传播符号修正，求值
// 对法线整体取反不敏感（投影项 (d·n)n 为偶函数）。
void computeSourceCornerNormals(SourceData* source) {
    if (source == nullptr || source->triangles.empty()) {
        return;
    }
    std::vector<SourceTriangle>& triangles = source->triangles;
    const std::size_t count = triangles.size();
    std::vector<Vector3> faceNormal(count, Vector3::Zero()); // 叉积原值，模长 = 2×面积
    std::vector<Vector3> faceUnit(count, Vector3::Zero());
    for (std::size_t index = 0; index < count; ++index) {
        const std::array<Vector3, 3>& xyz = triangles[index].xyz;
        const Vector3 cross = (xyz[1] - xyz[0]).cross(xyz[2] - xyz[0]);
        faceNormal[index] = cross;
        const double length = cross.norm();
        if (length > 1.0e-14 && std::isfinite(length)) {
            faceUnit[index] = cross / length;
        }
    }

    const auto subEdgeKey = [](int a, int b) {
        return a < b ? std::pair<int, int>{a, b} : std::pair<int, int>{b, a};
    };
    // 边 -> (三角形序号, 局部边号)；局部边 e 的方向是 subnodeIds[e] -> subnodeIds[(e+1)%3]。
    std::map<std::pair<int, int>, std::vector<std::pair<int, int>>> trianglesByEdge;
    for (std::size_t index = 0; index < count; ++index) {
        triangles[index].creaseEdge = {true, true, true};
        triangles[index].cornerNormals = {Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
        for (int edge = 0; edge < 3; ++edge) {
            const int a = triangles[index].subnodeIds[static_cast<std::size_t>(edge)];
            const int b = triangles[index].subnodeIds[static_cast<std::size_t>((edge + 1) % 3)];
            trianglesByEdge[subEdgeKey(a, b)].push_back({static_cast<int>(index), edge});
        }
    }

    constexpr double kSmoothDihedralCos = 0.86602540378443865; // cos(30°)
    for (const auto& entry : trianglesByEdge) {
        const auto& adjacency = entry.second;
        if (adjacency.size() != 2) {
            continue;
        }
        const int t0 = adjacency[0].first;
        const int t1 = adjacency[1].first;
        if (faceUnit[static_cast<std::size_t>(t0)].squaredNorm() < 0.5
            || faceUnit[static_cast<std::size_t>(t1)].squaredNorm() < 0.5) {
            continue;
        }
        // 两侧按相同方向存这条边 => 绕向不一致 => 比较时翻转一侧法线。
        const bool sameOrder =
            triangles[static_cast<std::size_t>(t0)]
                .subnodeIds[static_cast<std::size_t>(adjacency[0].second)]
            == triangles[static_cast<std::size_t>(t1)]
                   .subnodeIds[static_cast<std::size_t>(adjacency[1].second)];
        double alignment = faceUnit[static_cast<std::size_t>(t0)]
                               .dot(faceUnit[static_cast<std::size_t>(t1)]);
        if (sameOrder) {
            alignment = -alignment;
        }
        if (alignment >= kSmoothDihedralCos) {
            triangles[static_cast<std::size_t>(t0)]
                .creaseEdge[static_cast<std::size_t>(adjacency[0].second)] = false;
            triangles[static_cast<std::size_t>(t1)]
                .creaseEdge[static_cast<std::size_t>(adjacency[1].second)] = false;
        }
    }

    for (std::size_t index = 0; index < count; ++index) {
        for (int corner = 0; corner < 3; ++corner) {
            const int vertexId = triangles[index].subnodeIds[static_cast<std::size_t>(corner)];
            // 绕该顶点、不跨折痕的扇区内做带符号 BFS 平均。
            std::map<int, double> signByTriangle{{static_cast<int>(index), 1.0}};
            std::vector<int> stack{static_cast<int>(index)};
            Vector3 accumulated = Vector3::Zero();
            while (!stack.empty()) {
                const int current = stack.back();
                stack.pop_back();
                const double sign = signByTriangle[current];
                accumulated += faceNormal[static_cast<std::size_t>(current)] * sign;
                int localCorner = -1;
                for (int k = 0; k < 3; ++k) {
                    if (triangles[static_cast<std::size_t>(current)]
                            .subnodeIds[static_cast<std::size_t>(k)] == vertexId) {
                        localCorner = k;
                        break;
                    }
                }
                if (localCorner < 0) {
                    continue;
                }
                for (const int edge : {localCorner, (localCorner + 2) % 3}) {
                    if (triangles[static_cast<std::size_t>(current)]
                            .creaseEdge[static_cast<std::size_t>(edge)]) {
                        continue;
                    }
                    const int a = triangles[static_cast<std::size_t>(current)]
                                      .subnodeIds[static_cast<std::size_t>(edge)];
                    const int b = triangles[static_cast<std::size_t>(current)]
                                      .subnodeIds[static_cast<std::size_t>((edge + 1) % 3)];
                    for (const auto& adjacent : trianglesByEdge[subEdgeKey(a, b)]) {
                        if (adjacent.first == current
                            || signByTriangle.count(adjacent.first) != 0) {
                            continue;
                        }
                        const bool sameOrder =
                            triangles[static_cast<std::size_t>(current)]
                                .subnodeIds[static_cast<std::size_t>(edge)]
                            == triangles[static_cast<std::size_t>(adjacent.first)]
                                   .subnodeIds[static_cast<std::size_t>(adjacent.second)];
                        signByTriangle[adjacent.first] = sameOrder ? -sign : sign;
                        stack.push_back(adjacent.first);
                    }
                }
            }
            const double length = accumulated.norm();
            if (length > 1.0e-14 && std::isfinite(length)) {
                triangles[index].cornerNormals[static_cast<std::size_t>(corner)] =
                    accumulated / length;
            } else {
                triangles[index].cornerNormals[static_cast<std::size_t>(corner)] =
                    faceUnit[index];
            }
        }
    }

    // —— 边界曲线化：锚点之间把折线边界升级为三次 Hermite 曲线 ——
    // 物理边界（索）是光滑曲线，折线只是找形网格的离散；回代索链用同一套
    // 切向规则拟合同一条曲线，膜边界采样点与索
    // 贴合基准按构造重合。角点 = 结构锚点（boundaryCornerSubnodes）、边界
    // 分叉点、转角 ≥ 阈值；两端皆角点的边保持直线（不设曲线标记）。
    // 只有被索覆盖的边界边才曲线化（cableBoundaryEdges）：自由边没有索链
    // 基准，曲线化只是无依据的补丁，直接保持原折线。
    const auto isCableEdge = [&](int a, int b) {
        return source->cableBoundaryEdges.count(subEdgeKey(a, b)) != 0;
    };
    std::unordered_map<int, std::vector<int>> boundaryNeighbors;
    for (const auto& entry : trianglesByEdge) {
        if (entry.second.size() != 1) {
            continue;
        }
        boundaryNeighbors[entry.first.first].push_back(entry.first.second);
        boundaryNeighbors[entry.first.second].push_back(entry.first.first);
    }
    std::unordered_map<int, Vector3> tangentByVertex;
    for (const auto& [vertexId, neighbors] : boundaryNeighbors) {
        if (neighbors.size() != 2 || source->boundaryCornerSubnodes.count(vertexId) != 0) {
            continue;
        }
        // 两侧边界边必须都有索才允许光滑切向：索-自由边交界处按角点处理，
        // 与回代索链端点恒为角点的规则一致。
        if (!isCableEdge(vertexId, neighbors[0]) || !isCableEdge(vertexId, neighbors[1])) {
            continue;
        }
        const auto selfIt = source->xyzBySubnode.find(vertexId);
        const auto prevIt = source->xyzBySubnode.find(neighbors[0]);
        const auto nextIt = source->xyzBySubnode.find(neighbors[1]);
        if (selfIt == source->xyzBySubnode.end()
            || prevIt == source->xyzBySubnode.end()
            || nextIt == source->xyzBySubnode.end()) {
            continue;
        }
        Vector3 tangent = Vector3::Zero();
        if (smoothVertexTangent(prevIt->second, selfIt->second, nextIt->second, &tangent)) {
            tangentByVertex.emplace(vertexId, tangent);
        }
    }
    for (const auto& entry : trianglesByEdge) {
        if (entry.second.size() != 1) {
            continue;
        }
        const int triangleIndex = entry.second.front().first;
        const int edge = entry.second.front().second;
        SourceTriangle& triangle = triangles[static_cast<std::size_t>(triangleIndex)];
        const int aId = triangle.subnodeIds[static_cast<std::size_t>(edge)];
        const int bId = triangle.subnodeIds[static_cast<std::size_t>((edge + 1) % 3)];
        if (!isCableEdge(aId, bId)) {
            continue;
        }
        const auto tangentAIt = tangentByVertex.find(aId);
        const auto tangentBIt = tangentByVertex.find(bId);
        if (tangentAIt == tangentByVertex.end() && tangentBIt == tangentByVertex.end()) {
            continue;
        }
        const Vector3& a = triangle.xyz[static_cast<std::size_t>(edge)];
        const Vector3& b = triangle.xyz[static_cast<std::size_t>((edge + 1) % 3)];
        Vector3 controlA = Vector3::Zero();
        Vector3 controlB = Vector3::Zero();
        cubicBoundaryControls(a,
                              b,
                              tangentAIt != tangentByVertex.end() ? &tangentAIt->second : nullptr,
                              tangentBIt != tangentByVertex.end() ? &tangentBIt->second : nullptr,
                              &controlA,
                              &controlB);
        triangle.curvedBoundaryEdge[static_cast<std::size_t>(edge)] = true;
        triangle.boundaryCurveControl[static_cast<std::size_t>(edge)] = {controlA, controlB};
    }
}

// 源膜网格的 uv 空间索引：把 (u,v) 常数时间映射到真实膜面 3D 坐标。
// 二次拟合面在接近竖直的侧壁处严重失真（抛物线贴不住圆弧/直壁），凡是经过
// surface.point() 的弧长、重采样、warp、控制点显示都会跟着错；有了索引，
// point() 在源网格覆盖范围内直接走真实膜面插值，拟合面只作范围外回退。
class SourceUvGrid {
public:
    void build(const SourceData& source, int resolution = 64) {
        triangles_.clear();
        cells_.clear();
        minU_ = std::numeric_limits<double>::max();
        minV_ = std::numeric_limits<double>::max();
        double maxU = -std::numeric_limits<double>::max();
        double maxV = -std::numeric_limits<double>::max();
        triangles_.reserve(source.triangles.size());
        for (const SourceTriangle& triangle : source.triangles) {
            GridTriangle entry;
            entry.uv = triangle.uv;
            entry.xyz = triangle.xyz;
            entry.cornerNormals = triangle.cornerNormals;
            entry.creaseEdge = triangle.creaseEdge;
            entry.curvedBoundaryEdge = triangle.curvedBoundaryEdge;
            entry.boundaryCurveControl = triangle.boundaryCurveControl;
            entry.subnodeIds = triangle.subnodeIds;
            entry.elementId = triangle.elementId;
            triangles_.push_back(entry);
            for (const ParamPoint& point : triangle.uv) {
                minU_ = std::min(minU_, point.u);
                minV_ = std::min(minV_, point.v);
                maxU = std::max(maxU, point.u);
                maxV = std::max(maxV, point.v);
            }
        }
        if (triangles_.empty() || !(maxU > minU_) || !(maxV > minV_)) {
            triangles_.clear();
            return;
        }
        resolution_ = std::clamp(resolution, 4, 256);
        cellSizeU_ = (maxU - minU_) / static_cast<double>(resolution_);
        cellSizeV_ = (maxV - minV_) / static_cast<double>(resolution_);
        cellSizeU_ = std::max(cellSizeU_, 1.0e-12);
        cellSizeV_ = std::max(cellSizeV_, 1.0e-12);
        cells_.resize(static_cast<std::size_t>(resolution_) * static_cast<std::size_t>(resolution_));
        for (std::size_t index = 0; index < triangles_.size(); ++index) {
            const GridTriangle& triangle = triangles_[index];
            double triMinU = std::numeric_limits<double>::max();
            double triMinV = std::numeric_limits<double>::max();
            double triMaxU = -std::numeric_limits<double>::max();
            double triMaxV = -std::numeric_limits<double>::max();
            for (const ParamPoint& point : triangle.uv) {
                triMinU = std::min(triMinU, point.u);
                triMinV = std::min(triMinV, point.v);
                triMaxU = std::max(triMaxU, point.u);
                triMaxV = std::max(triMaxV, point.v);
            }
            const int loU = cellIndexU(triMinU);
            const int hiU = cellIndexU(triMaxU);
            const int loV = cellIndexV(triMinV);
            const int hiV = cellIndexV(triMaxV);
            for (int iu = loU; iu <= hiU; ++iu) {
                for (int iv = loV; iv <= hiV; ++iv) {
                    cells_[cellOffset(iu, iv)].push_back(static_cast<int>(index));
                }
            }
        }
        buildGeodesicMesh(maxU, maxV);
    }

    bool empty() const { return triangles_.empty(); }
    // 测地网格不可用的原因（empty 表示可用或尚未构建）。
    const QString& geodesicFailureReason() const { return geodesicFailureReason_; }

    // 严格包含测试：(u,v) 落在某个源三角形内才算域内，不做 lift 的近邻钳位。
    // 测地线求解用它约束割线不出膜域（出域点会被 lift 投影到网格边缘，3D
    // 显示成贴边折叠的褶皱）。
    bool contains(double u, double v) const {
        if (triangles_.empty()) {
            return false;
        }
        const int centerU = cellIndexU(u);
        const int centerV = cellIndexV(v);
        if (centerU < 0 || centerV < 0 || centerU >= resolution_ || centerV >= resolution_) {
            return false;
        }
        for (const int index : cells_[cellOffset(centerU, centerV)]) {
            const GridTriangle& triangle = triangles_[static_cast<std::size_t>(index)];
            std::array<double, 3> weights = {0.0, 0.0, 0.0};
            if (!triangleBarycentric(triangle, u, v, &weights)) {
                continue;
            }
            constexpr double kContainmentTolerance = 1.0e-5;
            if (weights[0] >= -kContainmentTolerance
                && weights[1] >= -kContainmentTolerance
                && weights[2] >= -kContainmentTolerance) {
                return true;
            }
        }
        return false;
    }

    // 用 Kirsanov MMP 精确算法在源膜网格上求两 uv 点间的测地线（最短路径），
    // 输出 uv 折线。路径必在网格上，天然满足膜域约束；失败（网格非流形、
    // 端点定位失败、不可达）时返回 false，由调用方退回松弛求解。
    bool geodesicPath(const ParamPoint& from,
                      const ParamPoint& to,
                      std::vector<ParamPoint>* pathOut) const {
        if (pathOut == nullptr || !geodesicReady_ || meshFaces_.size() < 3) {
            return false;
        }
        unsigned faceFrom = 0;
        unsigned faceTo = 0;
        std::array<double, 3> weightsFrom = {0.0, 0.0, 0.0};
        std::array<double, 3> weightsTo = {0.0, 0.0, 0.0};
        if (!locateForGeodesic(from.u, from.v, &faceFrom, &weightsFrom)
            || !locateForGeodesic(to.u, to.v, &faceTo, &weightsTo)) {
            return false;
        }
        try {
            geodesic::Mesh mesh;
            mesh.initialize_mesh_data(meshPoints_, meshFaces_);

            const auto surfacePointOnFace = [&mesh](unsigned faceId,
                                                    const std::array<double, 3>& weights) {
                geodesic::face_pointer face = &mesh.faces()[faceId];
                geodesic::SurfacePoint point(face);
                double x = 0.0;
                double y = 0.0;
                double z = 0.0;
                for (int corner = 0; corner < 3; ++corner) {
                    const geodesic::vertex_pointer vertex =
                        face->adjacent_vertices()[static_cast<std::size_t>(corner)];
                    x += weights[static_cast<std::size_t>(corner)] * vertex->x();
                    y += weights[static_cast<std::size_t>(corner)] * vertex->y();
                    z += weights[static_cast<std::size_t>(corner)] * vertex->z();
                }
                point.set(x, y, z);
                return point;
            };
            const geodesic::SurfacePoint source = surfacePointOnFace(faceFrom, weightsFrom);
            const geodesic::SurfacePoint target = surfacePointOnFace(faceTo, weightsTo);

            geodesic::GeodesicAlgorithmExact algorithm(&mesh);
            std::vector<geodesic::SurfacePoint> sources{source};
            std::vector<geodesic::SurfacePoint> stops{target};
            algorithm.propagate(sources, geodesic::GEODESIC_INF, &stops);
            double distance = geodesic::GEODESIC_INF;
            algorithm.best_source(target, distance);
            if (!(distance < 0.1 * geodesic::GEODESIC_INF)) {
                return false;
            }
            std::vector<geodesic::SurfacePoint> path;
            algorithm.trace_back(target, path);
            if (path.size() < 2) {
                return false;
            }

            pathOut->clear();
            pathOut->reserve(path.size());
            for (const geodesic::SurfacePoint& point : path) {
                ParamPoint uv;
                if (!surfacePointUv(point, &uv)) {
                    return false;
                }
                pathOut->push_back(uv);
            }
            // trace_back 给出 target→source 顺序；端点 uv 用查询点本身
            //（定位可能带钳位）。
            std::reverse(pathOut->begin(), pathOut->end());
            pathOut->front() = from;
            pathOut->back() = to;
            return true;
        } catch (...) {
            return false;
        }
    }

    // 与 geodesicPath 同样用 MMP 求测地线，但直接产出真实网格上的 MeshCurve
    // （顶点/边交点/面内重心），不经 uv 拍扁——交点求解与下游排布据此在真实
    // 网格上进行，消除 uv 往返误差。索引（顶点 id / 面 id）与 exportArrangementMesh
    // 导出的 MembraneMesh 完全对齐。
    bool geodesicPathMesh(const ParamPoint& from,
                          const ParamPoint& to,
                          MeshCurve* curveOut) const {
        if (curveOut == nullptr || !geodesicReady_ || meshFaces_.size() < 3) {
            return false;
        }
        unsigned faceFrom = 0;
        unsigned faceTo = 0;
        std::array<double, 3> weightsFrom = {0.0, 0.0, 0.0};
        std::array<double, 3> weightsTo = {0.0, 0.0, 0.0};
        if (!locateForGeodesic(from.u, from.v, &faceFrom, &weightsFrom)
            || !locateForGeodesic(to.u, to.v, &faceTo, &weightsTo)) {
            return false;
        }
        try {
            geodesic::Mesh mesh;
            mesh.initialize_mesh_data(meshPoints_, meshFaces_);
            const auto surfacePointOnFace = [&mesh](unsigned faceId,
                                                    const std::array<double, 3>& weights) {
                geodesic::face_pointer face = &mesh.faces()[faceId];
                geodesic::SurfacePoint point(face);
                double x = 0.0;
                double y = 0.0;
                double z = 0.0;
                for (int corner = 0; corner < 3; ++corner) {
                    const geodesic::vertex_pointer vertex =
                        face->adjacent_vertices()[static_cast<std::size_t>(corner)];
                    x += weights[static_cast<std::size_t>(corner)] * vertex->x();
                    y += weights[static_cast<std::size_t>(corner)] * vertex->y();
                    z += weights[static_cast<std::size_t>(corner)] * vertex->z();
                }
                point.set(x, y, z);
                return point;
            };
            const geodesic::SurfacePoint source = surfacePointOnFace(faceFrom, weightsFrom);
            const geodesic::SurfacePoint target = surfacePointOnFace(faceTo, weightsTo);
            geodesic::GeodesicAlgorithmExact algorithm(&mesh);
            std::vector<geodesic::SurfacePoint> sources{source};
            std::vector<geodesic::SurfacePoint> stops{target};
            algorithm.propagate(sources, geodesic::GEODESIC_INF, &stops);
            double distance = geodesic::GEODESIC_INF;
            algorithm.best_source(target, distance);
            if (!(distance < 0.1 * geodesic::GEODESIC_INF)) {
                return false;
            }
            std::vector<geodesic::SurfacePoint> path;
            algorithm.trace_back(target, path);
            if (path.size() < 2) {
                return false;
            }
            curveOut->nodes.clear();
            curveOut->nodes.reserve(path.size());
            for (const geodesic::SurfacePoint& point : path) {
                MeshSurfacePoint meshPoint;
                if (!surfacePointToMesh(point, &meshPoint)) {
                    return false;
                }
                curveOut->nodes.push_back(meshPoint);
            }
            // trace_back 给出 target→source，翻转成 source→target。
            std::reverse(curveOut->nodes.begin(), curveOut->nodes.end());
            return true;
        } catch (...) {
            return false;
        }
    }

    // 导出与测地网格同索引的 MembraneMesh 构建输入（顶点/面/逐顶点 uv/逐面 PN）。
    bool exportArrangementMesh(MembraneMeshBuildInput* out) const {
        if (out == nullptr || !geodesicReady_ || meshFaces_.size() < 3) {
            return false;
        }
        const std::size_t vertexCount = meshVertexUv_.size();
        if (meshPoints_.size() != vertexCount * 3) {
            return false;
        }
        out->vertices.resize(vertexCount);
        out->vertexUv.resize(vertexCount);
        out->vertexSubnode.assign(vertexCount, 0);
        for (std::size_t i = 0; i < vertexCount; ++i) {
            out->vertices[i] = Vector3(meshPoints_[3 * i], meshPoints_[3 * i + 1], meshPoints_[3 * i + 2]);
            out->vertexUv[i] = {meshVertexUv_[i].u, meshVertexUv_[i].v};
            if (i < meshVertexSubnode_.size()) {
                out->vertexSubnode[i] = meshVertexSubnode_[i];
            }
        }
        const std::size_t faceCount = meshFaces_.size() / 3;
        out->faces.resize(faceCount);
        out->faceSourceElementId.assign(faceCount, 0);
        out->faceCornerNormals.resize(faceCount);
        out->faceCreaseEdge.resize(faceCount);
        out->faceCurvedEdge.resize(faceCount);
        out->faceCurveControl.resize(faceCount);
        std::vector<int> faceToTriangle(faceCount, -1);
        for (std::size_t ti = 0; ti < faceIdByTriangle_.size(); ++ti) {
            const int fid = faceIdByTriangle_[ti];
            if (fid >= 0 && static_cast<std::size_t>(fid) < faceCount) {
                faceToTriangle[static_cast<std::size_t>(fid)] = static_cast<int>(ti);
            }
        }
        for (std::size_t f = 0; f < faceCount; ++f) {
            out->faces[f] = {static_cast<int>(meshFaces_[3 * f]),
                             static_cast<int>(meshFaces_[3 * f + 1]),
                             static_cast<int>(meshFaces_[3 * f + 2])};
            const int ti = faceToTriangle[f];
            if (ti >= 0) {
                const GridTriangle& tri = triangles_[static_cast<std::size_t>(ti)];
                out->faceCornerNormals[f] = tri.cornerNormals;
                out->faceCreaseEdge[f] = tri.creaseEdge;
                out->faceCurvedEdge[f] = tri.curvedBoundaryEdge;
                out->faceCurveControl[f] = tri.boundaryCurveControl;
                out->faceSourceElementId[f] = tri.elementId;
            } else {
                out->faceCornerNormals[f] = {Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
                out->faceCreaseEdge[f] = {true, true, true};
                out->faceCurvedEdge[f] = {false, false, false};
                out->faceCurveControl[f] = {};
            }
        }
        return true;
    }

    bool lift(double u, double v, Vector3* xyzOut) const {
        if (xyzOut == nullptr || triangles_.empty()) {
            return false;
        }
        const int centerU = cellIndexU(u);
        const int centerV = cellIndexV(v);
        double bestDistance2 = std::numeric_limits<double>::max();
        Vector3 bestXyz = Vector3::Zero();
        // 由近及远逐圈搜索：圈内找到包含三角形立即返回；否则记录钳位最近点。
        for (int ring = 0; ring <= 2; ++ring) {
            bool visitedAny = false;
            for (int iu = centerU - ring; iu <= centerU + ring; ++iu) {
                for (int iv = centerV - ring; iv <= centerV + ring; ++iv) {
                    if (ring > 0
                        && iu != centerU - ring && iu != centerU + ring
                        && iv != centerV - ring && iv != centerV + ring) {
                        continue;
                    }
                    if (iu < 0 || iv < 0 || iu >= resolution_ || iv >= resolution_) {
                        continue;
                    }
                    visitedAny = true;
                    for (const int index : cells_[cellOffset(iu, iv)]) {
                        const GridTriangle& triangle = triangles_[static_cast<std::size_t>(index)];
                        std::array<double, 3> weights = {0.0, 0.0, 0.0};
                        if (!triangleBarycentric(triangle, u, v, &weights)) {
                            continue;
                        }
                        constexpr double kContainmentTolerance = 1.0e-5;
                        if (weights[0] >= -kContainmentTolerance
                            && weights[1] >= -kContainmentTolerance
                            && weights[2] >= -kContainmentTolerance) {
                            *xyzOut = evaluatePnTriangle(triangle.xyz,
                                                         triangle.cornerNormals,
                                                         triangle.creaseEdge,
                                                         triangle.curvedBoundaryEdge,
                                                         triangle.boundaryCurveControl,
                                                         weights);
                            return true;
                        }
                        std::array<double, 3> clamped = {std::max(weights[0], 0.0),
                                                         std::max(weights[1], 0.0),
                                                         std::max(weights[2], 0.0)};
                        const double weightSum = clamped[0] + clamped[1] + clamped[2];
                        if (!(weightSum > 1.0e-12)) {
                            continue;
                        }
                        for (double& weight : clamped) {
                            weight /= weightSum;
                        }
                        double pu = 0.0;
                        double pv = 0.0;
                        for (int corner = 0; corner < 3; ++corner) {
                            pu += clamped[static_cast<std::size_t>(corner)]
                                  * triangle.uv[static_cast<std::size_t>(corner)].u;
                            pv += clamped[static_cast<std::size_t>(corner)]
                                  * triangle.uv[static_cast<std::size_t>(corner)].v;
                        }
                        const double distance2 = (pu - u) * (pu - u) + (pv - v) * (pv - v);
                        if (distance2 < bestDistance2) {
                            bestDistance2 = distance2;
                            // 钳位点落在三角形边上；PN 求值在边上即边曲线本身，
                            // 与相邻三角形的域内求值保持水密。
                            bestXyz = evaluatePnTriangle(triangle.xyz,
                                                         triangle.cornerNormals,
                                                         triangle.creaseEdge,
                                                         triangle.curvedBoundaryEdge,
                                                         triangle.boundaryCurveControl,
                                                         clamped);
                        }
                    }
                }
            }
            if (bestDistance2 < std::numeric_limits<double>::max() && ring >= 1) {
                break;
            }
            if (!visitedAny && ring > 0) {
                break;
            }
        }
        // 钳位点离查询点太远说明在覆盖范围外，交还拟合面处理。
        const double nearTolerance = 2.0 * std::max(cellSizeU_, cellSizeV_);
        if (bestDistance2 <= nearTolerance * nearTolerance) {
            *xyzOut = bestXyz;
            return true;
        }
        return false;
    }

private:
    struct GridTriangle {
        std::array<ParamPoint, 3> uv = {};
        std::array<Vector3, 3> xyz = {Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
        std::array<Vector3, 3> cornerNormals = {Vector3::Zero(), Vector3::Zero(), Vector3::Zero()};
        std::array<bool, 3> creaseEdge = {true, true, true};
        std::array<bool, 3> curvedBoundaryEdge = {false, false, false};
        std::array<std::array<Vector3, 2>, 3> boundaryCurveControl = {};
        std::array<int, 3> subnodeIds = {0, 0, 0}; // 角点原 subnode id（继承网格回代用）
        int elementId = 0;                          // 原膜单元 id（材料/应力目标）
    };

    static bool triangleBarycentric(const GridTriangle& triangle,
                                    double u,
                                    double v,
                                    std::array<double, 3>* weightsOut) {
        const double x0 = triangle.uv[0].u;
        const double y0 = triangle.uv[0].v;
        const double x1 = triangle.uv[1].u;
        const double y1 = triangle.uv[1].v;
        const double x2 = triangle.uv[2].u;
        const double y2 = triangle.uv[2].v;
        const double det = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
        if (!(std::abs(det) > 1.0e-14) || !std::isfinite(det)) {
            return false;
        }
        const double w0 = ((y1 - y2) * (u - x2) + (x2 - x1) * (v - y2)) / det;
        const double w1 = ((y2 - y0) * (u - x2) + (x0 - x2) * (v - y2)) / det;
        const double w2 = 1.0 - w0 - w1;
        *weightsOut = {w0, w1, w2};
        return std::isfinite(w0) && std::isfinite(w1) && std::isfinite(w2);
    }

    int cellIndexU(double u) const {
        return std::clamp(static_cast<int>((u - minU_) / cellSizeU_), 0, resolution_ - 1);
    }
    int cellIndexV(double v) const {
        return std::clamp(static_cast<int>((v - minV_) / cellSizeV_), 0, resolution_ - 1);
    }
    std::size_t cellOffset(int iu, int iv) const {
        return static_cast<std::size_t>(iv) * static_cast<std::size_t>(resolution_)
               + static_cast<std::size_t>(iu);
    }

    // 把三角形汤焊接成索引网格并校验流形性，供 MMP 测地线使用。按 subnode id
    // 焊接（拓扑），只有缺 subnode 的角点才按量化 uv：投影不单值的膜面（气枕上下
    // 层、悬挑、管状）上不同节点可能投影到同一 uv，按 uv 焊会把它们捏成一点。
    void buildGeodesicMesh(double maxU, double maxV) {
        meshPoints_.clear();
        meshFaces_.clear();
        meshVertexUv_.clear();
        meshVertexSubnode_.clear();
        faceIdByTriangle_.assign(triangles_.size(), -1);
        geodesicReady_ = false;
        geodesicFailureReason_.clear();
        const double weldStep = std::max(maxU - minU_, maxV - minV_) * 1.0e-9;
        if (!(weldStep > 0.0) || triangles_.empty()) {
            geodesicFailureReason_ = QStringLiteral("膜网格为空或在拟合平面上的投影退化");
            return;
        }
        std::map<std::pair<long long, long long>, unsigned> indexByKey;
        std::unordered_map<int, unsigned> indexBySubnode;
        const auto weldIndex = [&](const ParamPoint& uv, const Vector3& xyz, int subnodeId) {
            if (subnodeId > 0) {
                const auto found = indexBySubnode.find(subnodeId);
                if (found != indexBySubnode.end()) {
                    return found->second;
                }
            } else {
                const std::pair<long long, long long> key{
                    static_cast<long long>(std::llround(uv.u / weldStep)),
                    static_cast<long long>(std::llround(uv.v / weldStep))};
                const auto found = indexByKey.find(key);
                if (found != indexByKey.end()) {
                    return found->second;
                }
            }
            const unsigned index = static_cast<unsigned>(meshVertexUv_.size());
            if (subnodeId > 0) {
                indexBySubnode.emplace(subnodeId, index);
            } else {
                indexByKey.emplace(std::pair<long long, long long>{
                                       static_cast<long long>(std::llround(uv.u / weldStep)),
                                       static_cast<long long>(std::llround(uv.v / weldStep))},
                                   index);
            }
            meshVertexUv_.push_back(uv);
            meshVertexSubnode_.push_back(subnodeId);
            meshPoints_.push_back(xyz.x());
            meshPoints_.push_back(xyz.y());
            meshPoints_.push_back(xyz.z());
            return index;
        };
        for (std::size_t index = 0; index < triangles_.size(); ++index) {
            const GridTriangle& triangle = triangles_[index];
            const unsigned a = weldIndex(triangle.uv[0], triangle.xyz[0], triangle.subnodeIds[0]);
            const unsigned b = weldIndex(triangle.uv[1], triangle.xyz[1], triangle.subnodeIds[1]);
            const unsigned c = weldIndex(triangle.uv[2], triangle.xyz[2], triangle.subnodeIds[2]);
            if (a == b || b == c || c == a) {
                continue;
            }
            faceIdByTriangle_[index] = static_cast<int>(meshFaces_.size() / 3);
            meshFaces_.push_back(a);
            meshFaces_.push_back(b);
            meshFaces_.push_back(c);
        }
        if (meshFaces_.empty()) {
            geodesicFailureReason_ = QStringLiteral("膜三角形全部退化（角点重合）");
            return;
        }
        // 流形校验：任一无向边最多两个邻接面，否则 Kirsanov 网格结构不可用。
        std::map<std::pair<unsigned, unsigned>, int> edgeUse;
        for (std::size_t idx = 0; idx + 2 < meshFaces_.size(); idx += 3) {
            for (int corner = 0; corner < 3; ++corner) {
                unsigned va = meshFaces_[idx + static_cast<std::size_t>(corner)];
                unsigned vb = meshFaces_[idx + static_cast<std::size_t>((corner + 1) % 3)];
                if (va > vb) {
                    std::swap(va, vb);
                }
                if (++edgeUse[{va, vb}] > 2) {
                    geodesicFailureReason_ =
                        QStringLiteral("膜网格非流形：有边被 3 个以上三角形共用（重复单元或 T 形连接），请先检查膜单元");
                    return;
                }
            }
        }
        geodesicReady_ = true;
    }

    // 在网格里定位 (u,v)：优先严格包含，否则取近邻三角形的钳位重心坐标。
    bool locateForGeodesic(double u,
                           double v,
                           unsigned* faceOut,
                           std::array<double, 3>* weightsOut) const {
        if (faceOut == nullptr || weightsOut == nullptr || triangles_.empty()) {
            return false;
        }
        const int centerU = cellIndexU(u);
        const int centerV = cellIndexV(v);
        double bestDistance2 = std::numeric_limits<double>::max();
        int bestFace = -1;
        std::array<double, 3> bestWeights = {0.0, 0.0, 0.0};
        for (int ring = 0; ring <= 2; ++ring) {
            for (int iu = centerU - ring; iu <= centerU + ring; ++iu) {
                for (int iv = centerV - ring; iv <= centerV + ring; ++iv) {
                    if (ring > 0
                        && iu != centerU - ring && iu != centerU + ring
                        && iv != centerV - ring && iv != centerV + ring) {
                        continue;
                    }
                    if (iu < 0 || iv < 0 || iu >= resolution_ || iv >= resolution_) {
                        continue;
                    }
                    for (const int index : cells_[cellOffset(iu, iv)]) {
                        if (faceIdByTriangle_[static_cast<std::size_t>(index)] < 0) {
                            continue;
                        }
                        const GridTriangle& triangle = triangles_[static_cast<std::size_t>(index)];
                        std::array<double, 3> weights = {0.0, 0.0, 0.0};
                        if (!triangleBarycentric(triangle, u, v, &weights)) {
                            continue;
                        }
                        constexpr double kContainmentTolerance = 1.0e-5;
                        if (weights[0] >= -kContainmentTolerance
                            && weights[1] >= -kContainmentTolerance
                            && weights[2] >= -kContainmentTolerance) {
                            *faceOut = static_cast<unsigned>(
                                faceIdByTriangle_[static_cast<std::size_t>(index)]);
                            for (int corner = 0; corner < 3; ++corner) {
                                weights[static_cast<std::size_t>(corner)] =
                                    std::max(weights[static_cast<std::size_t>(corner)], 0.0);
                            }
                            const double weightSum = weights[0] + weights[1] + weights[2];
                            if (weightSum > 1.0e-12) {
                                for (double& weight : weights) {
                                    weight /= weightSum;
                                }
                            }
                            *weightsOut = weights;
                            return true;
                        }
                        std::array<double, 3> clamped = {std::max(weights[0], 0.0),
                                                         std::max(weights[1], 0.0),
                                                         std::max(weights[2], 0.0)};
                        const double weightSum = clamped[0] + clamped[1] + clamped[2];
                        if (!(weightSum > 1.0e-12)) {
                            continue;
                        }
                        for (double& weight : clamped) {
                            weight /= weightSum;
                        }
                        double pu = 0.0;
                        double pv = 0.0;
                        for (int corner = 0; corner < 3; ++corner) {
                            pu += clamped[static_cast<std::size_t>(corner)]
                                  * triangle.uv[static_cast<std::size_t>(corner)].u;
                            pv += clamped[static_cast<std::size_t>(corner)]
                                  * triangle.uv[static_cast<std::size_t>(corner)].v;
                        }
                        const double distance2 = (pu - u) * (pu - u) + (pv - v) * (pv - v);
                        if (distance2 < bestDistance2) {
                            bestDistance2 = distance2;
                            bestFace = faceIdByTriangle_[static_cast<std::size_t>(index)];
                            bestWeights = clamped;
                        }
                    }
                }
            }
            if (bestFace >= 0 && ring >= 1) {
                break;
            }
        }
        const double nearTolerance = 2.0 * std::max(cellSizeU_, cellSizeV_);
        if (bestFace >= 0 && bestDistance2 <= nearTolerance * nearTolerance) {
            *faceOut = static_cast<unsigned>(bestFace);
            *weightsOut = bestWeights;
            return true;
        }
        return false;
    }

    // MMP 路径点（顶点/边/面元素）拉回 uv：顶点直接查表，边按三维距离比
    // 插值，面用三维重心坐标。
    bool surfacePointUv(const geodesic::SurfacePoint& point, ParamPoint* uvOut) const {
        if (uvOut == nullptr || point.base_element() == nullptr) {
            return false;
        }
        switch (point.type()) {
        case geodesic::VERTEX: {
            const auto vertex = static_cast<geodesic::vertex_pointer>(point.base_element());
            if (vertex->id() >= meshVertexUv_.size()) {
                return false;
            }
            *uvOut = meshVertexUv_[vertex->id()];
            return true;
        }
        case geodesic::EDGE: {
            const auto edge = static_cast<geodesic::edge_pointer>(point.base_element());
            const geodesic::vertex_pointer v0 = edge->adjacent_vertices()[0];
            const geodesic::vertex_pointer v1 = edge->adjacent_vertices()[1];
            if (v0->id() >= meshVertexUv_.size() || v1->id() >= meshVertexUv_.size()) {
                return false;
            }
            const double length = v0->distance(*v1);
            const double t = length > 1.0e-300
                                 ? std::clamp(point.distance(*v0) / length, 0.0, 1.0)
                                 : 0.0;
            const ParamPoint& uv0 = meshVertexUv_[v0->id()];
            const ParamPoint& uv1 = meshVertexUv_[v1->id()];
            *uvOut = ParamPoint{uv0.u + (uv1.u - uv0.u) * t, uv0.v + (uv1.v - uv0.v) * t};
            return true;
        }
        case geodesic::FACE: {
            const auto face = static_cast<geodesic::face_pointer>(point.base_element());
            const geodesic::vertex_pointer a = face->adjacent_vertices()[0];
            const geodesic::vertex_pointer b = face->adjacent_vertices()[1];
            const geodesic::vertex_pointer c = face->adjacent_vertices()[2];
            if (a->id() >= meshVertexUv_.size()
                || b->id() >= meshVertexUv_.size()
                || c->id() >= meshVertexUv_.size()) {
                return false;
            }
            const Vector3 pa(a->x(), a->y(), a->z());
            const Vector3 edge0(b->x() - a->x(), b->y() - a->y(), b->z() - a->z());
            const Vector3 edge1(c->x() - a->x(), c->y() - a->y(), c->z() - a->z());
            const Vector3 delta(point.x() - a->x(), point.y() - a->y(), point.z() - a->z());
            const double d00 = edge0.dot(edge0);
            const double d01 = edge0.dot(edge1);
            const double d11 = edge1.dot(edge1);
            const double dp0 = delta.dot(edge0);
            const double dp1 = delta.dot(edge1);
            const double det = d00 * d11 - d01 * d01;
            if (!(std::abs(det) > 1.0e-300)) {
                return false;
            }
            double w1 = (d11 * dp0 - d01 * dp1) / det;
            double w2 = (d00 * dp1 - d01 * dp0) / det;
            w1 = std::clamp(w1, 0.0, 1.0);
            w2 = std::clamp(w2, 0.0, 1.0 - w1);
            const double w0 = 1.0 - w1 - w2;
            const ParamPoint& uvA = meshVertexUv_[a->id()];
            const ParamPoint& uvB = meshVertexUv_[b->id()];
            const ParamPoint& uvC = meshVertexUv_[c->id()];
            *uvOut = ParamPoint{uvA.u * w0 + uvB.u * w1 + uvC.u * w2,
                                uvA.v * w0 + uvB.v * w1 + uvC.v * w2};
            return true;
        }
        default:
            return false;
        }
    }

    // MMP 路径点 → MeshSurfacePoint（顶点 id / 规范边 + 参数 / 面 id + 三维重心）。
    bool surfacePointToMesh(const geodesic::SurfacePoint& point, MeshSurfacePoint* out) const {
        if (out == nullptr || point.base_element() == nullptr) {
            return false;
        }
        switch (point.type()) {
        case geodesic::VERTEX: {
            const auto vertex = static_cast<geodesic::vertex_pointer>(point.base_element());
            out->kind = MeshSurfacePoint::Kind::Vertex;
            out->vertex = static_cast<int>(vertex->id());
            return true;
        }
        case geodesic::EDGE: {
            const auto edge = static_cast<geodesic::edge_pointer>(point.base_element());
            const geodesic::vertex_pointer v0 = edge->adjacent_vertices()[0];
            const geodesic::vertex_pointer v1 = edge->adjacent_vertices()[1];
            const double length = v0->distance(*v1);
            const double t = length > 1.0e-300
                                 ? std::clamp(point.distance(*v0) / length, 0.0, 1.0)
                                 : 0.0;
            const int a = static_cast<int>(v0->id());
            const int b = static_cast<int>(v1->id());
            out->kind = MeshSurfacePoint::Kind::Edge;
            if (a < b) {
                out->edgeV0 = a;
                out->edgeV1 = b;
                out->edgeT = t;
            } else {
                out->edgeV0 = b;
                out->edgeV1 = a;
                out->edgeT = 1.0 - t;
            }
            return true;
        }
        case geodesic::FACE: {
            const auto face = static_cast<geodesic::face_pointer>(point.base_element());
            const geodesic::vertex_pointer a = face->adjacent_vertices()[0];
            const geodesic::vertex_pointer b = face->adjacent_vertices()[1];
            const geodesic::vertex_pointer c = face->adjacent_vertices()[2];
            const Vector3 edge0(b->x() - a->x(), b->y() - a->y(), b->z() - a->z());
            const Vector3 edge1(c->x() - a->x(), c->y() - a->y(), c->z() - a->z());
            const Vector3 delta(point.x() - a->x(), point.y() - a->y(), point.z() - a->z());
            const double d00 = edge0.dot(edge0);
            const double d01 = edge0.dot(edge1);
            const double d11 = edge1.dot(edge1);
            const double dp0 = delta.dot(edge0);
            const double dp1 = delta.dot(edge1);
            const double det = d00 * d11 - d01 * d01;
            if (!(std::abs(det) > 1.0e-300)) {
                return false;
            }
            double w1 = (d11 * dp0 - d01 * dp1) / det;
            double w2 = (d00 * dp1 - d01 * dp0) / det;
            w1 = std::clamp(w1, 0.0, 1.0);
            w2 = std::clamp(w2, 0.0, 1.0 - w1);
            const double w0 = 1.0 - w1 - w2;
            out->kind = MeshSurfacePoint::Kind::Face;
            out->face = static_cast<int>(face->id());
            out->bary = {w0, w1, w2};
            return true;
        }
        default:
            return false;
        }
    }

    std::vector<GridTriangle> triangles_;
    std::vector<std::vector<int>> cells_;
    int resolution_ = 0;
    double minU_ = 0.0;
    double minV_ = 0.0;
    double cellSizeU_ = 1.0;
    double cellSizeV_ = 1.0;
    std::vector<double> meshPoints_;
    std::vector<unsigned> meshFaces_;
    std::vector<ParamPoint> meshVertexUv_;
    std::vector<int> meshVertexSubnode_;
    std::vector<int> faceIdByTriangle_;
    bool geodesicReady_ = false;
    QString geodesicFailureReason_;
};

struct FittedSurface {
    Vector3 origin = Vector3::Zero();
    Vector3 axisU = Vector3::UnitX();
    Vector3 axisV = Vector3::UnitY();
    Vector3 axisN = Vector3::UnitZ();
    std::array<double, 6> coeff = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    bool valid = false;
    // 源膜网格索引；非空时 point() 优先返回真实膜面插值。
    std::shared_ptr<const SourceUvGrid> sourceGrid;

    double height(double u, double v) const {
        return coeff[0]
               + coeff[1] * u
               + coeff[2] * v
               + coeff[3] * u * u
               + coeff[4] * u * v
               + coeff[5] * v * v;
    }

    Vector3 point(double u, double v) const {
        if (sourceGrid && !sourceGrid->empty()) {
            Vector3 lifted = Vector3::Zero();
            if (sourceGrid->lift(u, v, &lifted)) {
                return lifted;
            }
        }
        return origin + axisU * u + axisV * v + axisN * height(u, v);
    }
};


void uvBounds(const std::vector<ParamPoint>& points,
              double* minU,
              double* maxU,
              double* minV,
              double* maxV);

struct SurfaceFrame {
    Vector3 origin = Vector3::Zero();
    Vector3 axisU = Vector3::UnitX();
    Vector3 axisV = Vector3::UnitY();
    Vector3 axisN = Vector3::UnitZ();
    bool valid = false;
};

struct PanelDraft {
    int index = 0;
    double bandMin = 0.0;
    double bandMax = 0.0;
    ParamCurve lower;
    ParamCurve upper;
    ParamCurve left;
    ParamCurve right;
    std::vector<ParamPoint> boundaryOverride;
    std::vector<std::uint64_t> boundaryEdgeKeys;
    std::vector<std::uint64_t> boundaryVertexKeys;
    std::vector<unsigned char> boundarySourceBoundaryEdges;
    bool forceBoundaryTriangulation = false;
    std::vector<int> sourceElementIds;
};

struct SharedBoundarySamplingStats {
    int totalEdges = 0;
    int directedSharedEdges = 0;
    int resampledVertices = 0;
    int keyedResampledVertices = 0;
    int skippedMismatchedEdges = 0;
    int skippedDegenerateResampled = 0;
    int skippedSelfIntersectingResampled = 0;
    // 采样基底成功换回原始边界折线的源边界语义边数（3D 曲线重采样）。
    int sourceBoundarySubstitutedEdges = 0;
};

struct SourceBoundary {
    std::vector<ParamPoint> points;
    std::vector<int> subnodeIds;
    std::vector<std::uint64_t> edgeKeys;
    std::vector<std::uint64_t> vertexKeys;
};

struct SourceBoundaries {
    SourceBoundary outer;
    std::vector<SourceBoundary> loops;
};

struct KeyedBoundaryCurve {
    std::vector<ParamPoint> points;
    std::vector<std::uint64_t> edgeKeys;
    std::vector<std::uint64_t> vertexKeys;
};

struct BuildStages {
    SourceData source;
    FittedSurface surface;
    SourceBoundary sourceBoundary;
    SourceBoundaries sourceBoundaries;
    std::vector<ParamPoint> boundary;
    std::vector<double> offsets;
    std::vector<ParamCurve> rows;
    std::vector<PanelDraft> drafts;
    MembraneCuttingPatternResult parametric;
    MembraneCuttingPatternResult flattened;
    MembraneCuttingPatternResult compensated;
    double targetSpacing = 0.4;
    QString panelTopologyNote;
    SharedBoundarySamplingStats sharedBoundaryStats;
    int sourceBoundaryStructuralEdges = 0;
    int sourceBoundaryAnchors = 0;
    // 需要用户注意的情况，最终写入结果的 warnings。
    QStringList warnings;
};

struct PlanarGraphFace {
    std::vector<ParamPoint> points;
    std::vector<std::uint64_t> edgeKeys;
    std::vector<std::uint64_t> vertexKeys;
    std::vector<unsigned char> sourceBoundaryEdges;
};

struct BoundaryEdgeSample {
    std::vector<ParamPoint> points;
    std::vector<std::uint64_t> vertexKeys;
};

QString formatPanelName(int index) {
    return QStringLiteral("P%1").arg(index, 3, 10, QLatin1Char('0'));
}

std::vector<int> sortedUnique(std::vector<int> ids) {
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    return ids;
}

double sqr(double value) {
    return value * value;
}

double distance2(const ParamPoint& a, const ParamPoint& b) {
    return sqr(a.u - b.u) + sqr(a.v - b.v);
}

ParamPoint lerp(const ParamPoint& a, const ParamPoint& b, double t) {
    return {a.u + (b.u - a.u) * t, a.v + (b.v - a.v) * t};
}

double polygonArea(const std::vector<ParamPoint>& polygon) {
    if (polygon.size() < 3) {
        return 0.0;
    }
    double area = 0.0;
    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        const ParamPoint& a = polygon[idx];
        const ParamPoint& b = polygon[(idx + 1) % polygon.size()];
        area += a.u * b.v - b.u * a.v;
    }
    return 0.5 * area;
}

std::vector<ParamPoint> compactPolyline(std::vector<ParamPoint> points,
                                        double tolerance = 1.0e-8) {
    std::vector<ParamPoint> compacted;
    compacted.reserve(points.size());
    const double tol2 = tolerance * tolerance;
    for (const ParamPoint& point : points) {
        if (!compacted.empty() && distance2(compacted.back(), point) <= tol2) {
            continue;
        }
        compacted.push_back(point);
    }
    return compacted;
}

std::vector<ParamPoint> compactPolygon(std::vector<ParamPoint> polygon,
                                       double tolerance = 1.0e-8) {
    polygon = compactPolyline(std::move(polygon), tolerance);
    while (polygon.size() > 1 && distance2(polygon.front(), polygon.back()) <= tolerance * tolerance) {
        polygon.pop_back();
    }
    return polygon;
}

bool polygonSelfIntersects(const std::vector<ParamPoint>& polygon);

std::uint64_t anchorKey(int category, std::uint64_t id) {
    return (static_cast<std::uint64_t>(static_cast<std::uint16_t>(category)) << 48)
           | (id & 0x0000ffffffffffffull);
}

std::uint64_t graphNodeAnchorKey(int nodeIndex) {
    return anchorKey(1, static_cast<std::uint64_t>(static_cast<std::uint32_t>(nodeIndex)) + 1ull);
}

std::uint64_t sourceSubnodeAnchorKey(int subnodeId) {
    return subnodeId > 0 ? anchorKey(2, static_cast<std::uint64_t>(static_cast<std::uint32_t>(subnodeId))) : 0;
}

// sourceSubnodeAnchorKey 的逆：从锚点键还原原 subnode id（仅 category 2），否则 0。
// 回代按 subnode 精确对应（拓扑不变）复用原结构节点/索/支座时用。
int subnodeIdFromSourceAnchorKey(std::uint64_t key) {
    return (key >> 48) == 2
               ? static_cast<int>(static_cast<std::uint32_t>(key & 0x0000ffffffffffffull))
               : 0;
}

std::uint64_t inheritedCutLineSampleAnchorKey(std::uint64_t edgeKey,
                                              const ParamPoint& point,
                                              double targetSpacing) {
    if (edgeKey == 0) {
        return 0;
    }
    const double grid = std::max(1.0e-7, 1.0e-6 * std::max(1.0, targetSpacing));
    const std::int64_t qu = static_cast<std::int64_t>(std::llround(point.u / grid));
    const std::int64_t qv = static_cast<std::int64_t>(std::llround(point.v / grid));
    std::uint64_t hash = 1469598103934665603ull;
    const auto mix = [&hash](std::uint64_t value) {
        hash ^= value;
        hash *= 1099511628211ull;
    };
    mix(edgeKey);
    mix(static_cast<std::uint64_t>(qu));
    mix(static_cast<std::uint64_t>(qv));
    return anchorKey(6, hash);
}

std::uint64_t stripRowEdgeKey(int rowIndex) {
    return anchorKey(3, static_cast<std::uint64_t>(static_cast<std::uint32_t>(std::max(0, rowIndex))) + 1ull);
}

std::uint64_t structuralBoundaryEdgeKey(int category, int elementId, int segmentIndex) {
    const std::uint64_t packed =
        (static_cast<std::uint64_t>(static_cast<std::uint32_t>(std::max(0, elementId))) << 16)
        | static_cast<std::uint64_t>(static_cast<std::uint16_t>(std::max(0, segmentIndex)));
    return anchorKey(category, packed);
}

template <typename EdgeValue>
void reversePolygonEdgeValues(std::vector<EdgeValue>* edgeValues) {
    if (edgeValues != nullptr && !edgeValues->empty()) {
        std::reverse(edgeValues->begin(), edgeValues->end());
        std::rotate(edgeValues->begin(), edgeValues->begin() + 1, edgeValues->end());
    }
}

void reversePolygonKeys(std::vector<std::uint64_t>* vertexKeys,
                        std::vector<std::uint64_t>* edgeKeys = nullptr,
                        std::vector<unsigned char>* sourceBoundaryEdges = nullptr) {
    if (vertexKeys != nullptr) {
        std::reverse(vertexKeys->begin(), vertexKeys->end());
    }
    reversePolygonEdgeValues(edgeKeys);
    reversePolygonEdgeValues(sourceBoundaryEdges);
}

void appendBoundaryPolyline(std::vector<ParamPoint>* boundary,
                            std::vector<std::uint64_t>* edgeKeys,
                            std::vector<unsigned char>* sourceBoundaryEdges,
                            const std::vector<ParamPoint>& polyline,
                            std::uint64_t edgeKey,
                            bool sourceBoundaryEdge,
                            std::vector<std::uint64_t>* vertexKeys = nullptr,
                            const std::vector<std::uint64_t>* polylineVertexKeys = nullptr,
                            const std::vector<std::uint64_t>* polylineEdgeKeys = nullptr,
                            double tolerance = 1.0e-8) {
    if (boundary == nullptr || edgeKeys == nullptr || sourceBoundaryEdges == nullptr || polyline.empty()) {
        return;
    }
    if (boundary->empty()) {
        boundary->push_back(polyline.front());
        edgeKeys->push_back(0);
        sourceBoundaryEdges->push_back(sourceBoundaryEdge ? 1 : 0);
        if (vertexKeys != nullptr) {
            const std::uint64_t key =
                polylineVertexKeys != nullptr && !polylineVertexKeys->empty() ? (*polylineVertexKeys)[0] : 0;
            vertexKeys->push_back(key);
        }
    }
    const double tolerance2 = tolerance * tolerance;
    for (std::size_t idx = 1; idx < polyline.size(); ++idx) {
        if (distance2(boundary->back(), polyline[idx]) <= tolerance2) {
            if (vertexKeys != nullptr
                && polylineVertexKeys != nullptr
                && idx < polylineVertexKeys->size()
                && !vertexKeys->empty()
                && vertexKeys->back() == 0) {
                vertexKeys->back() = (*polylineVertexKeys)[idx];
            }
            continue;
        }
        const std::uint64_t segmentKey =
            polylineEdgeKeys != nullptr && idx - 1 < polylineEdgeKeys->size()
                ? (*polylineEdgeKeys)[idx - 1]
                : edgeKey;
        if (!edgeKeys->empty()) {
            edgeKeys->back() = segmentKey;
        }
        if (!sourceBoundaryEdges->empty()) {
            sourceBoundaryEdges->back() = sourceBoundaryEdge ? 1 : 0;
        }
        boundary->push_back(polyline[idx]);
        edgeKeys->push_back(0);
        sourceBoundaryEdges->push_back(sourceBoundaryEdge ? 1 : 0);
        if (vertexKeys != nullptr) {
            const std::uint64_t key =
                polylineVertexKeys != nullptr && idx < polylineVertexKeys->size()
                    ? (*polylineVertexKeys)[idx]
                    : 0;
            vertexKeys->push_back(key);
        }
    }
}

void setDraftBoundaryOverride(PanelDraft* draft,
                              std::vector<ParamPoint> boundary,
                              std::vector<std::uint64_t> edgeKeys = {},
                              std::vector<unsigned char> sourceBoundaryEdges = {},
                              std::vector<std::uint64_t> vertexKeys = {}) {
    if (draft == nullptr) {
        return;
    }
    constexpr double tolerance = 1.0e-8;
    const double tolerance2 = tolerance * tolerance;
    while (boundary.size() > 1 && distance2(boundary.front(), boundary.back()) <= tolerance2) {
        if (edgeKeys.size() == boundary.size()) {
            edgeKeys.pop_back();
        }
        if (sourceBoundaryEdges.size() == boundary.size()) {
            sourceBoundaryEdges.pop_back();
        }
        if (vertexKeys.size() == boundary.size()) {
            if (!vertexKeys.empty() && vertexKeys.front() == 0) {
                vertexKeys.front() = vertexKeys.back();
            }
            vertexKeys.pop_back();
        }
        boundary.pop_back();
    }
    if (edgeKeys.size() != boundary.size()) {
        edgeKeys.assign(boundary.size(), 0);
    }
    if (sourceBoundaryEdges.size() != boundary.size()) {
        sourceBoundaryEdges.assign(boundary.size(), 0);
    }
    if (vertexKeys.size() != boundary.size()) {
        vertexKeys.assign(boundary.size(), 0);
    }
    if (boundary.size() < 3 || std::abs(polygonArea(boundary)) <= 1.0e-10 || polygonSelfIntersects(boundary)) {
        return;
    }
    if (polygonArea(boundary) < 0.0) {
        std::reverse(boundary.begin(), boundary.end());
        reversePolygonKeys(&vertexKeys, &edgeKeys, &sourceBoundaryEdges);
    }
    draft->boundaryOverride = std::move(boundary);
    draft->boundaryEdgeKeys = std::move(edgeKeys);
    draft->boundaryVertexKeys = std::move(vertexKeys);
    draft->boundarySourceBoundaryEdges = std::move(sourceBoundaryEdges);
}

void setStripDraftBoundaryOverride(PanelDraft* draft,
                                   int lowerRowIndex,
                                   int lastRowIndex,
                                   const KeyedBoundaryCurve* lowerBoundary = nullptr,
                                   const KeyedBoundaryCurve* upperBoundary = nullptr,
                                   const KeyedBoundaryCurve* left = nullptr,
                                   const KeyedBoundaryCurve* right = nullptr) {
    if (draft == nullptr
        || draft->lower.points.size() < 2
        || draft->upper.points.size() < 2
        || draft->left.points.size() < 2
        || draft->right.points.size() < 2) {
        return;
    }

    std::vector<ParamPoint> boundary;
    std::vector<std::uint64_t> edgeKeys;
    std::vector<std::uint64_t> vertexKeys;
    std::vector<unsigned char> sourceBoundaryEdges;
    boundary.reserve(draft->lower.points.size()
                     + draft->upper.points.size()
                     + draft->left.points.size()
                     + draft->right.points.size());
    edgeKeys.reserve(boundary.capacity());
    vertexKeys.reserve(boundary.capacity());
    sourceBoundaryEdges.reserve(boundary.capacity());

    const bool lowerIsSourceBoundary = lowerRowIndex == 0;
    const bool upperIsSourceBoundary = lowerRowIndex + 1 == lastRowIndex;

    if (lowerBoundary != nullptr && lowerBoundary->points.size() >= 2) {
        appendBoundaryPolyline(&boundary,
                               &edgeKeys,
                               &sourceBoundaryEdges,
                               lowerBoundary->points,
                               0,
                               true,
                               &vertexKeys,
                               &lowerBoundary->vertexKeys,
                               &lowerBoundary->edgeKeys);
    } else {
        appendBoundaryPolyline(&boundary,
                               &edgeKeys,
                               &sourceBoundaryEdges,
                               draft->lower.points,
                               stripRowEdgeKey(lowerRowIndex),
                               lowerIsSourceBoundary,
                               &vertexKeys);
    }
    if (right != nullptr && right->points.size() >= 2) {
        appendBoundaryPolyline(&boundary,
                               &edgeKeys,
                               &sourceBoundaryEdges,
                               right->points,
                               0,
                               true,
                               &vertexKeys,
                               &right->vertexKeys,
                               &right->edgeKeys);
    } else {
        appendBoundaryPolyline(&boundary,
                               &edgeKeys,
                               &sourceBoundaryEdges,
                               draft->right.points,
                               0,
                               true,
                               &vertexKeys);
    }

    if (upperBoundary != nullptr && upperBoundary->points.size() >= 2) {
        KeyedBoundaryCurve reversedUpper;
        reversedUpper.points.assign(upperBoundary->points.rbegin(), upperBoundary->points.rend());
        reversedUpper.vertexKeys.assign(upperBoundary->vertexKeys.rbegin(), upperBoundary->vertexKeys.rend());
        reversedUpper.edgeKeys.assign(reversedUpper.points.size(), 0);
        for (std::size_t idx = 0; idx + 1 < reversedUpper.points.size(); ++idx) {
            const std::size_t sourceIndex = upperBoundary->points.size() - 2 - idx;
            if (sourceIndex < upperBoundary->edgeKeys.size()) {
                reversedUpper.edgeKeys[idx] = upperBoundary->edgeKeys[sourceIndex];
            }
        }
        appendBoundaryPolyline(&boundary,
                               &edgeKeys,
                               &sourceBoundaryEdges,
                               reversedUpper.points,
                               0,
                               true,
                               &vertexKeys,
                               &reversedUpper.vertexKeys,
                               &reversedUpper.edgeKeys);
    } else {
        std::vector<ParamPoint> upperReversed(draft->upper.points.rbegin(), draft->upper.points.rend());
        appendBoundaryPolyline(&boundary,
                               &edgeKeys,
                               &sourceBoundaryEdges,
                               upperReversed,
                               stripRowEdgeKey(lowerRowIndex + 1),
                               upperIsSourceBoundary,
                               &vertexKeys);
    }

    if (left != nullptr && left->points.size() >= 2) {
        KeyedBoundaryCurve reversedLeft;
        reversedLeft.points.assign(left->points.rbegin(), left->points.rend());
        reversedLeft.vertexKeys.assign(left->vertexKeys.rbegin(), left->vertexKeys.rend());
        reversedLeft.edgeKeys.assign(reversedLeft.points.size(), 0);
        for (std::size_t idx = 0; idx + 1 < reversedLeft.points.size(); ++idx) {
            const std::size_t sourceIndex = left->points.size() - 2 - idx;
            if (sourceIndex < left->edgeKeys.size()) {
                reversedLeft.edgeKeys[idx] = left->edgeKeys[sourceIndex];
            }
        }
        appendBoundaryPolyline(&boundary,
                               &edgeKeys,
                               &sourceBoundaryEdges,
                               reversedLeft.points,
                               0,
                               true,
                               &vertexKeys,
                               &reversedLeft.vertexKeys,
                               &reversedLeft.edgeKeys);
    } else {
        std::vector<ParamPoint> leftReversed(draft->left.points.rbegin(), draft->left.points.rend());
        appendBoundaryPolyline(&boundary,
                               &edgeKeys,
                               &sourceBoundaryEdges,
                               leftReversed,
                               0,
                               true,
                               &vertexKeys);
    }
    setDraftBoundaryOverride(draft,
                             std::move(boundary),
                             std::move(edgeKeys),
                             std::move(sourceBoundaryEdges),
                             std::move(vertexKeys));
}

double triangleArea3d(const Vector3& a, const Vector3& b, const Vector3& c) {
    return 0.5 * (b - a).cross(c - a).norm();
}

double triangleArea2d(const MembranePatternVertex& a,
                      const MembranePatternVertex& b,
                      const MembranePatternVertex& c) {
    return 0.5 * ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x));
}

double surfaceSegmentLength(const FittedSurface& surface,
                            const ParamPoint& a,
                            const ParamPoint& b,
                            int subdivisions = 3) {
    if (subdivisions <= 1) {
        return (surface.point(b.u, b.v) - surface.point(a.u, a.v)).norm();
    }
    double length = 0.0;
    Vector3 previous = surface.point(a.u, a.v);
    for (int idx = 1; idx <= subdivisions; ++idx) {
        const double t = static_cast<double>(idx) / static_cast<double>(subdivisions);
        const ParamPoint p = lerp(a, b, t);
        const Vector3 current = surface.point(p.u, p.v);
        length += (current - previous).norm();
        previous = current;
    }
    return length;
}

double curveLength(const FittedSurface& surface, const std::vector<ParamPoint>& curve) {
    if (curve.size() < 2) {
        return 0.0;
    }
    double length = 0.0;
    for (std::size_t idx = 1; idx < curve.size(); ++idx) {
        length += surfaceSegmentLength(surface, curve[idx - 1], curve[idx]);
    }
    return length;
}

double resolveTargetSpacing(const MembraneCuttingPatternOptions& options,
                            double referenceWidth) {
    if (options.meshTargetSpacing > 1.0e-6) {
        return std::clamp(options.meshTargetSpacing, 0.03, 10.0);
    }
    return std::clamp(std::max(referenceWidth, 1.0e-6) / 5.0, 0.18, 0.65);
}

double averageV(const ParamCurve& curve) {
    if (curve.points.empty()) {
        return 0.0;
    }
    double value = 0.0;
    for (const ParamPoint& point : curve.points) {
        value += point.v;
    }
    return value / static_cast<double>(curve.points.size());
}

std::vector<double> curveCumulativeLengths(const FittedSurface& surface, const std::vector<ParamPoint>& curve) {
    std::vector<double> cumulative(curve.size(), 0.0);
    for (std::size_t idx = 1; idx < curve.size(); ++idx) {
        cumulative[idx] = cumulative[idx - 1] + surfaceSegmentLength(surface, curve[idx - 1], curve[idx]);
    }
    return cumulative;
}

double nearestCurveStation2d(const std::vector<ParamPoint>& curve,
                             const std::vector<double>& cumulative,
                             const ParamPoint& point) {
    if (curve.empty() || cumulative.empty()) {
        return 0.0;
    }
    if (curve.size() == 1) {
        return cumulative.front();
    }

    double bestDistance2 = std::numeric_limits<double>::max();
    double bestStation = 0.0;
    for (std::size_t idx = 1; idx < curve.size(); ++idx) {
        const ParamPoint& a = curve[idx - 1];
        const ParamPoint& b = curve[idx];
        const double du = b.u - a.u;
        const double dv = b.v - a.v;
        const double segmentLength2 = du * du + dv * dv;
        const double t = segmentLength2 > kEps
                             ? std::clamp(((point.u - a.u) * du + (point.v - a.v) * dv) / segmentLength2, 0.0, 1.0)
                             : 0.0;
        const ParamPoint projected = lerp(a, b, t);
        const double d2 = distance2(projected, point);
        if (d2 < bestDistance2) {
            bestDistance2 = d2;
            bestStation = cumulative[idx - 1] + (cumulative[idx] - cumulative[idx - 1]) * t;
        }
    }
    return bestStation;
}

ParamCurve resampleCurveByCount(const FittedSurface& surface,
                                std::vector<ParamPoint> points,
                                int segmentCount) {
    ParamCurve curve;
    points = compactPolyline(std::move(points));
    if (points.empty()) {
        return curve;
    }
    if (points.size() == 1 || segmentCount <= 0) {
        curve.points = points;
        return curve;
    }

    std::vector<double> cumulative(points.size(), 0.0);
    for (std::size_t idx = 1; idx < points.size(); ++idx) {
        cumulative[idx] = cumulative[idx - 1] + surfaceSegmentLength(surface, points[idx - 1], points[idx]);
    }
    const double total = cumulative.back();
    if (total <= kEps) {
        curve.points = {points.front(), points.back()};
        return curve;
    }

    curve.points.reserve(static_cast<std::size_t>(segmentCount) + 1);
    curve.points.push_back(points.front());
    std::size_t sourceSegment = 1;
    for (int sample = 1; sample < segmentCount; ++sample) {
        const double target = total * static_cast<double>(sample) / static_cast<double>(segmentCount);
        while (sourceSegment + 1 < cumulative.size() && cumulative[sourceSegment] < target) {
            ++sourceSegment;
        }
        const double a = cumulative[sourceSegment - 1];
        const double b = cumulative[sourceSegment];
        const double t = b > a ? (target - a) / (b - a) : 0.0;
        curve.points.push_back(lerp(points[sourceSegment - 1], points[sourceSegment], t));
    }
    curve.points.push_back(points.back());
    curve.points = compactPolyline(std::move(curve.points));
    return curve;
}

ParamPoint curvePointAtLength(const std::vector<ParamPoint>& points,
                              const std::vector<double>& cumulative,
                              double station) {
    if (points.empty()) {
        return {};
    }
    if (points.size() == 1 || cumulative.empty()) {
        return points.front();
    }
    const double clamped = std::clamp(station, 0.0, cumulative.back());
    auto upper = std::lower_bound(cumulative.begin(), cumulative.end(), clamped);
    if (upper == cumulative.begin()) {
        return points.front();
    }
    if (upper == cumulative.end()) {
        return points.back();
    }
    const std::size_t idx = static_cast<std::size_t>(std::distance(cumulative.begin(), upper));
    const double a = cumulative[idx - 1];
    const double b = cumulative[idx];
    const double t = b > a ? (clamped - a) / (b - a) : 0.0;
    return lerp(points[idx - 1], points[idx], t);
}

// 沿折线从 index 向两侧各走出 ~window 的 3D 弧长，用窗口弦向量量转角。
// 源网格比目标间距细得多时，顶点的单段腿长会低于 minLeg 门槛，真实尖角
// （边界锚固点的 V 形齿、墙脚角点）被直接漏判；窗口化后转角对折线采样密度
// 不敏感。腿长本来就 ≥ window 时窗口弦退化为单段方向，与旧判定一致。
double windowTurnAngle3d(const FittedSurface& surface,
                         const std::vector<ParamPoint>& points,
                         std::size_t index,
                         bool closed,
                         double window) {
    const std::size_t count = points.size();
    if (count < 3 || index >= count) {
        return 0.0;
    }
    const Vector3 center = surface.point(points[index].u, points[index].v);
    const auto windowChord = [&](int step) {
        Vector3 previous = center;
        double accumulated = 0.0;
        std::size_t idx = index;
        for (std::size_t guard = 0; guard + 1 < count; ++guard) {
            if (!closed) {
                if (step > 0 && idx + 1 >= count) {
                    break;
                }
                if (step < 0 && idx == 0) {
                    break;
                }
            }
            idx = closed ? (idx + count + static_cast<std::size_t>(step > 0 ? 1 : count - 1)) % count
                         : (step > 0 ? idx + 1 : idx - 1);
            const Vector3 current = surface.point(points[idx].u, points[idx].v);
            accumulated += (current - previous).norm();
            previous = current;
            if (accumulated >= window) {
                return Vector3(current - center);
            }
        }
        return Vector3(previous - center);
    };
    const Vector3 toPrevious = windowChord(-1);
    const Vector3 toNext = windowChord(+1);
    const double previousLength = toPrevious.norm();
    const double nextLength = toNext.norm();
    if (previousLength <= 1.0e-7 || nextLength <= 1.0e-7) {
        return 0.0;
    }
    const double cosTurn =
        std::clamp((-toPrevious).dot(toNext) / (previousLength * nextLength), -1.0, 1.0);
    return std::acos(cosTurn);
}

bool sharpTurnAtVertex3d(const FittedSurface& surface,
                         const std::vector<ParamPoint>& points,
                         std::size_t index,
                         bool closed,
                         double window,
                         double angleThreshold) {
    return windowTurnAngle3d(surface, points, index, closed, window) >= angleThreshold;
}

// 开链角点拖影抑制：窗口弦判定会把尖角附近一个窗口弧长内的相邻顶点全量出
// 大转角（拖影），导致紧贴的重复角点。按 3D 弧长聚簇，每簇只保留转角最大
// 的一个；离链端点不足一个窗口的并入端点（端点本身是硬钉点）。
void suppressCornerSmear(const std::vector<std::size_t>& flagged,
                         const std::vector<double>& angles,
                         const std::vector<double>& cumulative,
                         double totalLength,
                         double window,
                         std::vector<std::size_t>* keptOut) {
    if (keptOut == nullptr || flagged.empty() || flagged.size() != angles.size()) {
        return;
    }
    std::size_t clusterStart = 0;
    for (std::size_t idx = 1; idx <= flagged.size(); ++idx) {
        const bool closeCluster =
            idx == flagged.size()
            || cumulative[flagged[idx]] - cumulative[flagged[idx - 1]] >= window;
        if (!closeCluster) {
            continue;
        }
        std::size_t best = clusterStart;
        for (std::size_t member = clusterStart + 1; member < idx; ++member) {
            if (angles[member] > angles[best]) {
                best = member;
            }
        }
        const std::size_t vertex = flagged[best];
        if (cumulative[vertex] >= window && totalLength - cumulative[vertex] >= window) {
            keptOut->push_back(vertex);
        }
        clusterStart = idx;
    }
}

bool isSharpCorner(const std::vector<ParamPoint>& points,
                   std::size_t index,
                   double targetSpacing,
                   const FittedSurface* surface = nullptr) {
    if (index == 0 || index + 1 >= points.size()) {
        return false;
    }
    const ParamPoint& a = points[index - 1];
    const ParamPoint& b = points[index];
    const ParamPoint& c = points[index + 1];
    if (surface != nullptr) {
        // 3D 转角判定，与下方 uv 判定取并集：任一命中即为角点。窗口化（弧长
        // ~0.1×间距的弦）让判定不受源网格密度影响——细网格上单段腿长不足
        // 的真实尖角（边界锚固 V 齿）也能命中；uv 误报的假角点只是多钉点，
        // 漏掉真角点才丢锚点，所以 3D 不替换 uv。
        const double window = std::max(1.0e-7, 0.10 * std::max(targetSpacing, 1.0e-6));
        if (sharpTurnAtVertex3d(*surface, points, index, false, window, 0.35)) {
            return true;
        }
    }
    const double ux = b.u - a.u;
    const double uy = b.v - a.v;
    const double vx = c.u - b.u;
    const double vy = c.v - b.v;
    const double uLen = std::hypot(ux, uy);
    const double vLen = std::hypot(vx, vy);
    const double minLeg = std::max(1.0e-7, 0.10 * std::max(targetSpacing, 1.0e-6));
    if (uLen <= minLeg || vLen <= minLeg) {
        return false;
    }
    const double cosAngle = std::clamp((ux * vx + uy * vy) / (uLen * vLen), -1.0, 1.0);
    const double turnAngle = std::acos(cosAngle);
    return turnAngle >= 0.35; // About 20 degrees: keep real corners, not ordinary boundary samples.
}

ParamCurve resampleCurveBySpacingPreserveCorners(const FittedSurface& surface,
                                                 std::vector<ParamPoint> points,
                                                 double targetSpacing) {
    ParamCurve curve;
    points = compactPolyline(std::move(points));
    if (points.empty()) {
        return curve;
    }
    if (points.size() == 1) {
        curve.points = points;
        return curve;
    }

    const double spacing = std::max(targetSpacing, 1.0e-6);
    std::vector<double> cumulative(points.size(), 0.0);
    for (std::size_t idx = 1; idx < points.size(); ++idx) {
        cumulative[idx] = cumulative[idx - 1] + surfaceSegmentLength(surface, points[idx - 1], points[idx]);
    }
    const double total = cumulative.back();
    if (total <= kEps) {
        curve.points = {points.front(), points.back()};
        return curve;
    }

    std::vector<std::size_t> cornerIndices;
    cornerIndices.reserve(points.size());
    cornerIndices.push_back(0);
    {
        const double cornerWindow = std::max(1.0e-7, 0.10 * spacing);
        std::vector<std::size_t> flagged;
        std::vector<double> flaggedAngles;
        for (std::size_t idx = 1; idx + 1 < points.size(); ++idx) {
            if (isSharpCorner(points, idx, targetSpacing, &surface)) {
                flagged.push_back(idx);
                flaggedAngles.push_back(
                    windowTurnAngle3d(surface, points, idx, false, cornerWindow));
            }
        }
        suppressCornerSmear(flagged, flaggedAngles, cumulative, total, cornerWindow, &cornerIndices);
    }
    cornerIndices.push_back(points.size() - 1);
    std::sort(cornerIndices.begin(), cornerIndices.end());
    cornerIndices.erase(std::unique(cornerIndices.begin(), cornerIndices.end()), cornerIndices.end());

    curve.points.reserve(cornerIndices.size() + static_cast<std::size_t>(std::ceil(total / spacing)) + 1);
    curve.points.push_back(points.front());
    for (std::size_t corner = 1; corner < cornerIndices.size(); ++corner) {
        const std::size_t startIndex = cornerIndices[corner - 1];
        const std::size_t endIndex = cornerIndices[corner];
        if (endIndex <= startIndex) {
            continue;
        }
        const double startStation = cumulative[startIndex];
        const double endStation = cumulative[endIndex];
        const double edgeLength = endStation - startStation;
        if (edgeLength <= kEps) {
            if (distance2(curve.points.back(), points[endIndex]) > 1.0e-16) {
                curve.points.push_back(points[endIndex]);
            }
            continue;
        }
        const int segments = std::max(1, static_cast<int>(std::round(edgeLength / spacing)));
        for (int sample = 1; sample <= segments; ++sample) {
            if (sample == segments) {
                curve.points.push_back(points[endIndex]);
            } else {
                const double station = startStation
                                       + edgeLength * static_cast<double>(sample) / static_cast<double>(segments);
                curve.points.push_back(curvePointAtLength(points, cumulative, station));
            }
        }
    }
    curve.points = compactPolyline(std::move(curve.points));
    return curve;
}

std::vector<ParamPoint> resampleClosedPolygonBySpacing(const FittedSurface& surface,
                                                       std::vector<ParamPoint> polygon,
                                                       double targetSpacing) {
    polygon = compactPolygon(std::move(polygon));
    if (polygon.size() < 3) {
        return polygon;
    }
    polygon.push_back(polygon.front());
    ParamCurve sampled = resampleCurveBySpacingPreserveCorners(surface,
                                                               std::move(polygon),
                                                               targetSpacing);
    if (sampled.points.size() > 1
        && distance2(sampled.points.front(), sampled.points.back()) <= 1.0e-16) {
        sampled.points.pop_back();
    }
    std::vector<ParamPoint> result = compactPolygon(std::move(sampled.points));
    if (polygonArea(result) < 0.0) {
        std::reverse(result.begin(), result.end());
    }
    return result;
}

std::vector<ParamPoint> resampleClosedPolygonByCountPreserveCorners(const FittedSurface& surface,
                                                                    std::vector<ParamPoint> polygon,
                                                                    int requestedCount) {
    polygon = compactPolygon(std::move(polygon));
    if (polygon.size() < 3) {
        return polygon;
    }

    double perimeter = 0.0;
    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        perimeter += surfaceSegmentLength(surface, polygon[idx], polygon[(idx + 1) % polygon.size()]);
    }
    if (perimeter <= kEps) {
        return polygon;
    }

    const int clampedCount = std::clamp(requestedCount, 8, 240);
    const double targetSpacing = perimeter / static_cast<double>(clampedCount);
    return resampleClosedPolygonBySpacing(surface, std::move(polygon), targetSpacing);
}

ParamPoint curvePointAtStation(const ParamCurve& curve, double t) {
    if (curve.points.empty()) {
        return {};
    }
    if (curve.points.size() == 1) {
        return curve.points.front();
    }
    const double position = std::clamp(t, 0.0, 1.0) * static_cast<double>(curve.points.size() - 1);
    const int index = std::clamp(static_cast<int>(std::floor(position)), 0, static_cast<int>(curve.points.size()) - 2);
    const double local = position - static_cast<double>(index);
    return lerp(curve.points[static_cast<std::size_t>(index)],
                curve.points[static_cast<std::size_t>(index + 1)],
                local);
}

ParamCurve orientCurveEndpoints(ParamCurve curve, const ParamPoint& start, const ParamPoint& end) {
    if (curve.points.empty()) {
        curve.points = {start, end};
        return curve;
    }
    if (curve.points.size() == 1) {
        curve.points = {start, end};
        return curve;
    }
    const double currentScore = distance2(curve.points.front(), start) + distance2(curve.points.back(), end);
    const double reversedScore = distance2(curve.points.front(), end) + distance2(curve.points.back(), start);
    if (reversedScore < currentScore) {
        std::reverse(curve.points.begin(), curve.points.end());
    }
    curve.points.front() = start;
    curve.points.back() = end;
    curve.points = compactPolyline(std::move(curve.points));
    return curve;
}

void orientCurveLeftToRight(ParamCurve* curve) {
    if (curve == nullptr || curve->points.size() < 2) {
        return;
    }
    if (curve->points.front().u > curve->points.back().u) {
        std::reverse(curve->points.begin(), curve->points.end());
        std::swap(curve->startOnBoundary, curve->endOnBoundary); // 端点意图随之交换
    }
}

double equivalentMembraneRigidity(const SourceTriangle& triangle, bool warp) {
    const double orthotropic = (warp ? triangle.membraneE1 : triangle.membraneE2) * triangle.thickness;
    if (std::isfinite(orthotropic) && orthotropic > 1.0e-9) {
        return orthotropic;
    }
    const double isotropic = triangle.elasticModulus * triangle.thickness;
    if (std::isfinite(isotropic) && isotropic > 1.0e-9) {
        return isotropic;
    }
    return 0.0;
}

bool hasExplicitMembranePrincipalDirection(const SourceTriangle& triangle) {
    const bool orthotropicModel = triangle.membraneE1 > 0.0
                                  && triangle.membraneE2 > 0.0
                                  && std::isfinite(triangle.membraneE1)
                                  && std::isfinite(triangle.membraneE2)
                                  && std::abs(triangle.membraneE1 - triangle.membraneE2)
                                         > 1.0e-6 * std::max({1.0, std::abs(triangle.membraneE1), std::abs(triangle.membraneE2)});
    return orthotropicModel || std::abs(triangle.materialAngle) > 1.0e-8;
}

bool membranePrincipalDirection3d(const SourceTriangle& triangle, Vector3* directionOut) {
    if (directionOut == nullptr) {
        return false;
    }
    const Vector3 e1 = triangle.xyz[1] - triangle.xyz[0];
    const Vector3 e2 = triangle.xyz[2] - triangle.xyz[0];
    const Vector3 normalRaw = e1.cross(e2);
    if (e1.squaredNorm() <= 1.0e-14 || normalRaw.squaredNorm() <= 1.0e-14) {
        return false;
    }
    const Vector3 localU = e1.normalized();
    const Vector3 normal = normalRaw.normalized();
    const Vector3 localV = normal.cross(localU).normalized();
    *directionOut = (localU * std::cos(triangle.materialAngle)
                     + localV * std::sin(triangle.materialAngle)).normalized();
    return directionOut->allFinite();
}

// 把源单元的材料角换算到任意三角形 (a,b,c) 的边框架。材料方向是随膜面固定
// 的物理方向（相对源三角形第一条边量 materialAngle），而本构求值的角度约定
// 是"相对当前三角形第一条边、在其平面内"。重划分面板/回代膜元的第一条边方
// 向由网格器决定，直接沿用源角度会让各向异性材料轴随网格乱转。换算：源材
// 料方向投影到本三角形平面后用 atan2 重新量角；局部坐标 (localU, localV)
// 与 materialBasisFromMetric 的 2D 基严格对应（u = 第一条边方向，v 朝第三
// 顶点一侧），与绕向无关。各向同性且无显式角时原样返回（角度无效，且等应
// 力状态下张量为 p·I 本就框架无关——旧行为在该工况下无误）。
double materialAngleInTriangleFrame(const SourceTriangle& material,
                                    const Vector3& a,
                                    const Vector3& b,
                                    const Vector3& c) {
    if (!hasExplicitMembranePrincipalDirection(material)) {
        return material.materialAngle;
    }
    Vector3 direction = Vector3::Zero();
    if (!membranePrincipalDirection3d(material, &direction)) {
        return material.materialAngle;
    }
    const Vector3 edge1 = b - a;
    const Vector3 normalRaw = edge1.cross(c - a);
    if (edge1.squaredNorm() <= 1.0e-14 || normalRaw.squaredNorm() <= 1.0e-14) {
        return material.materialAngle;
    }
    const Vector3 localU = edge1.normalized();
    const Vector3 normal = normalRaw.normalized();
    const Vector3 localV = normal.cross(localU);
    const Vector3 inPlane = direction - normal * direction.dot(normal);
    if (inPlane.squaredNorm() <= 1.0e-12 || !inPlane.allFinite()) {
        return material.materialAngle;
    }
    return std::atan2(inPlane.dot(localV), inPlane.dot(localU));
}

// 裁剪求值用：把源单元的材料框架连同其下的目标应力换算到三角形 (a,b,c)。
// 与 materialAngleInTriangleFrame 不同，各向同性材料也要换算——目标 N1/N2/N12
// 是相对源单元"第一条边转 materialAngle"的轴给的，非等双轴状态（type-1 分析
// 应力）随框架而变；面片三角形被 orientTrianglesToParamDomain 换过绕向时第一
// 条边就不同了。各向同性本构对旋转/反射不变，只需换框架角（computeCuttingStress
// 各向同性分支按该角输出分量）。绕向与源单元相反时第二轴反向，N12 变号。
SourceTriangle materialInTriangleFrame(const SourceTriangle& material,
                                       const Vector3& a,
                                       const Vector3& b,
                                       const Vector3& c) {
    SourceTriangle adjusted = material;
    Vector3 direction = Vector3::Zero();
    if (!membranePrincipalDirection3d(material, &direction)) {
        return adjusted;
    }
    const Vector3 edge1 = b - a;
    const Vector3 normalRaw = edge1.cross(c - a);
    if (edge1.squaredNorm() <= 1.0e-14 || normalRaw.squaredNorm() <= 1.0e-14) {
        return adjusted;
    }
    const Vector3 localU = edge1.normalized();
    const Vector3 normal = normalRaw.normalized();
    const Vector3 localV = normal.cross(localU);
    const Vector3 inPlane = direction - normal * direction.dot(normal);
    if (inPlane.squaredNorm() <= 1.0e-12 || !inPlane.allFinite()) {
        return adjusted;
    }
    adjusted.materialAngle = std::atan2(inPlane.dot(localV), inPlane.dot(localU));
    const Vector3 sourceNormal =
        (material.xyz[1] - material.xyz[0]).cross(material.xyz[2] - material.xyz[0]);
    if (sourceNormal.dot(normal) < 0.0) {
        adjusted.targetN12 = -material.targetN12;
    }
    return adjusted;
}

double pointAreaWeight(const SourceTriangle& triangle) {
    return std::max(0.0, triangleArea3d(triangle.xyz[0], triangle.xyz[1], triangle.xyz[2]));
}

bool isValidMetric(const std::array<double, 3>& metric) {
    const double det = metric[0] * metric[2] - metric[1] * metric[1];
    return metric[0] > 1.0e-12
           && metric[2] > 1.0e-12
           && det > 1.0e-12
           && std::isfinite(metric[0])
           && std::isfinite(metric[1])
           && std::isfinite(metric[2]);
}

std::array<double, 3> metricFrom3d(const Vector3& a, const Vector3& b, const Vector3& c) {
    const Vector3 e1 = b - a;
    const Vector3 e2 = c - a;
    return {e1.dot(e1), e1.dot(e2), e2.dot(e2)};
}

std::array<double, 3> metricFrom2d(double ax,
                                   double ay,
                                   double bx,
                                   double by,
                                   double cx,
                                   double cy) {
    const double e1x = bx - ax;
    const double e1y = by - ay;
    const double e2x = cx - ax;
    const double e2y = cy - ay;
    return {e1x * e1x + e1y * e1y, e1x * e2x + e1y * e2y, e2x * e2x + e2y * e2y};
}

bool materialBasisFromMetric(const std::array<double, 3>& metric,
                             double angle,
                             double* a1,
                             double* a2,
                             double* b1,
                             double* b2) {
    if (a1 == nullptr || a2 == nullptr || b1 == nullptr || b2 == nullptr || !isValidMetric(metric)) {
        return false;
    }
    const double g11 = metric[0];
    const double g12 = metric[1];
    const double det = metric[0] * metric[2] - metric[1] * metric[1];
    const double sqrtG11 = std::sqrt(g11);
    const double l22 = std::sqrt(det / g11);
    if (!(sqrtG11 > 1.0e-12) || !(l22 > 1.0e-12)) {
        return false;
    }
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    const double u1 = 1.0 / sqrtG11;
    const double u2 = 0.0;
    const double v1 = -g12 / (g11 * l22);
    const double v2 = 1.0 / l22;
    *a1 = c * u1 + s * v1;
    *a2 = c * u2 + s * v2;
    *b1 = -s * u1 + c * v1;
    *b2 = -s * u2 + c * v2;
    return std::isfinite(*a1) && std::isfinite(*a2) && std::isfinite(*b1) && std::isfinite(*b2);
}

bool validOrthotropicStiffness(double E1h,
                               double E2h,
                               double G12h,
                               double nu12,
                               double* denomOut) {
    if (!(E1h > 0.0) || !(E2h > 0.0) || !(G12h > 0.0)
        || !std::isfinite(E1h)
        || !std::isfinite(E2h)
        || !std::isfinite(G12h)) {
        return false;
    }
    const double nu21 = nu12 * E2h / E1h;
    const double denom = 1.0 - nu12 * nu21;
    if (!(denom > 1.0e-12) || !std::isfinite(denom)) {
        return false;
    }
    if (denomOut != nullptr) {
        *denomOut = denom;
    }
    return true;
}

struct CuttingStress {
    double N1 = 0.0;
    double N2 = 0.0;
    double N12 = 0.0;
};

bool computeCuttingStress(const std::array<double, 3>& currentMetric,
                          const std::array<double, 3>& referenceMetric,
                          const SourceTriangle& material,
                          CuttingStress* stressOut) {
    if (stressOut == nullptr || !isValidMetric(currentMetric) || !isValidMetric(referenceMetric)) {
        return false;
    }
    gt::analysis::MembraneStressResult stress;
    bool ok = false;
    if (material.orthotropic) {
        ok = gt::analysis::computeOrthotropicMembraneStress(currentMetric, referenceMetric,
            material.membraneE1 * material.thickness, material.membraneE2 * material.thickness,
            material.membraneG12 * material.thickness, material.membraneNu12,
            material.materialAngle, &stress);
    } else {
        // 各向同性：刚度对框架不变，但输出分量按 materialAngle 指定的框架给出，
        // 与 materialInTriangleFrame 换算后的目标应力同框架。
        const double stiffness = material.stiffness > 0.0 && std::isfinite(material.stiffness)
            ? material.stiffness : material.elasticModulus * material.thickness;
        const double nu = std::clamp(material.poissonRatio, -0.49, 0.49);
        ok = gt::analysis::computeOrthotropicMembraneStress(currentMetric, referenceMetric,
            stiffness, stiffness, stiffness / (2.0 * (1.0 + nu)), nu, material.materialAngle, &stress);
    }
    if (ok) {
        stressOut->N1 = stress.N1;
        stressOut->N2 = stress.N2;
        stressOut->N12 = stress.N12;
    }
    return ok;
}

double stressCloudValuePa(const CuttingStress& stress, const SourceTriangle& material) {
    const double thickness = std::max(std::abs(material.thickness), 1.0e-12);
    return std::max({std::abs(stress.N1), std::abs(stress.N2), std::abs(stress.N12)}) / thickness;
}

double targetStressCloudValuePa(const SourceTriangle& material) {
    const double thickness = std::max(std::abs(material.thickness), 1.0e-12);
    return std::max({std::abs(material.targetN1),
                     std::abs(material.targetN2),
                     std::abs(material.targetN12)}) / thickness;
}

// 膜面应力张量（2×2 对称）的 Frobenius 范数。
double stressTensorNorm(double n1, double n2, double n12) {
    return std::sqrt(n1 * n1 + n2 * n2 + 2.0 * n12 * n12);
}

// 目标应力范数低于此值（N/m）视为无预张力目标。
constexpr double kNoStressTargetThreshold = 1.0e-3;

double stressShrinkTargetArea(double stressedArea, const SourceTriangle& material) {
    if (!(stressedArea > 1.0e-12) || !std::isfinite(stressedArea)) {
        return stressedArea;
    }

    double strain1 = 0.0;
    double strain2 = 0.0;
    const double E1h = material.membraneE1 * material.thickness;
    const double E2h = material.membraneE2 * material.thickness;
    const double G12h = material.membraneG12 * material.thickness;
    const double nu12 = std::clamp(material.membraneNu12, -0.49, 0.49);
    if (material.orthotropic
        && validOrthotropicStiffness(E1h, E2h, G12h, nu12, nullptr)) {
        const double nu21 = nu12 * E2h / E1h;
        strain1 = (material.targetN1 - nu12 * material.targetN2) / E1h;
        strain2 = (material.targetN2 - nu21 * material.targetN1) / E2h;
    } else {
        double surfaceStiffness = material.stiffness;
        if (!(surfaceStiffness > 0.0) || !std::isfinite(surfaceStiffness)) {
            surfaceStiffness = material.elasticModulus * material.thickness;
        }
        if (!(surfaceStiffness > 0.0) || !std::isfinite(surfaceStiffness)) {
            return stressedArea;
        }
        const double nu = std::clamp(material.poissonRatio, -0.49, 0.49);
        strain1 = (material.targetN1 - nu * material.targetN2) / surfaceStiffness;
        strain2 = (material.targetN2 - nu * material.targetN1) / surfaceStiffness;
    }

    const double areaScale = 1.0 - strain1 - strain2;
    if (!(areaScale > 0.0) || !std::isfinite(areaScale)) {
        return stressedArea;
    }
    return stressedArea * std::clamp(areaScale, 0.05, 4.0);
}

bool choleskyFromMetric(const std::array<double, 3>& metric,
                        double* l00,
                        double* l10,
                        double* l11) {
    if (l00 == nullptr || l10 == nullptr || l11 == nullptr || !isValidMetric(metric)) {
        return false;
    }
    *l00 = std::sqrt(metric[0]);
    if (!(*l00 > 1.0e-12)) {
        return false;
    }
    *l10 = metric[1] / *l00;
    const double remaining = metric[2] - (*l10) * (*l10);
    if (!(remaining > 1.0e-12)) {
        return false;
    }
    *l11 = std::sqrt(remaining);
    return std::isfinite(*l00) && std::isfinite(*l10) && std::isfinite(*l11);
}

std::array<double, 3> metricFromRelativeCholesky(const std::array<double, 3>& baseMetric,
                                                 const Eigen::Vector3d& variables) {
    double baseL00 = 0.0;
    double baseL10 = 0.0;
    double baseL11 = 0.0;
    if (!choleskyFromMetric(baseMetric, &baseL00, &baseL10, &baseL11)) {
        return baseMetric;
    }

    const double l00 = baseL00 * std::exp(std::clamp(variables[0], -0.70, 0.70));
    const double l10 = baseL10 + baseL11 * std::clamp(variables[1], -0.85, 0.85);
    const double l11 = baseL11 * std::exp(std::clamp(variables[2], -0.70, 0.70));
    return {l00 * l00, l00 * l10, l10 * l10 + l11 * l11};
}

bool targetReferenceMetricForStress(const std::array<double, 3>& currentMetric,
                                    const SourceTriangle& material,
                                    std::array<double, 3>* referenceMetricOut) {
    if (referenceMetricOut == nullptr || !isValidMetric(currentMetric)) {
        return false;
    }

    const double residualScale = std::max({std::abs(material.targetN1),
                                           std::abs(material.targetN2),
                                           std::abs(material.targetN12),
                                           std::abs(material.forceValue),
                                           1.0});
    std::array<double, 3> baseMetric = currentMetric;
    auto residual = [&](const Eigen::Vector3d& variables, Eigen::Vector3d* residualOut) {
        if (residualOut == nullptr) {
            return false;
        }
        const std::array<double, 3> referenceMetric = metricFromRelativeCholesky(baseMetric, variables);
        CuttingStress stress;
        if (!computeCuttingStress(currentMetric, referenceMetric, material, &stress)) {
            return false;
        }
        (*residualOut)[0] = (stress.N1 - material.targetN1) / residualScale;
        (*residualOut)[1] = (stress.N2 - material.targetN2) / residualScale;
        (*residualOut)[2] = (stress.N12 - material.targetN12) / residualScale;
        return residualOut->allFinite();
    };

    Eigen::Vector3d variables = Eigen::Vector3d::Zero();
    Eigen::Vector3d residuals = Eigen::Vector3d::Zero();
    if (!residual(variables, &residuals)) {
        return false;
    }
    // 钳位限制单轮可达的度量改变量；高预张力/低刚度时解会贴在钳位上，
    // 导致目标度量系统性偏小。撞到钳位就把当前结果合成进基准再求解一轮。
    constexpr int kMaxRecenterRounds = 3;
    for (int round = 0; round < kMaxRecenterRounds; ++round) {
        double energy = 0.5 * residuals.squaredNorm();
        double damping = 1.0e-3;
        for (int iter = 0; iter < 36; ++iter) {
            Eigen::Matrix3d jacobian = Eigen::Matrix3d::Zero();
            for (int column = 0; column < 3; ++column) {
                const double step = 1.0e-5 * std::max(1.0, std::abs(variables[column]));
                Eigen::Vector3d perturbed = variables;
                perturbed[column] += step;
                Eigen::Vector3d perturbedResidual = residuals;
                bool validPerturbed = residual(perturbed, &perturbedResidual);
                double actualStep = step;
                if (!validPerturbed) {
                    perturbed = variables;
                    perturbed[column] -= step;
                    actualStep = -step;
                    validPerturbed = residual(perturbed, &perturbedResidual);
                }
                if (!validPerturbed || std::abs(actualStep) <= 1.0e-18) {
                    continue;
                }
                jacobian.col(column) = (perturbedResidual - residuals) / actualStep;
            }

            Eigen::Matrix3d system = jacobian.transpose() * jacobian;
            for (int idx = 0; idx < 3; ++idx) {
                system(idx, idx) += damping * std::max(system(idx, idx), 1.0e-9) + 1.0e-12;
            }
            const Eigen::Vector3d rhs = -jacobian.transpose() * residuals;
            const Eigen::Vector3d step = system.ldlt().solve(rhs);
            if (!step.allFinite()) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }

            Eigen::Vector3d candidate = variables + step;
            candidate[0] = std::clamp(candidate[0], -0.70, 0.70);
            candidate[1] = std::clamp(candidate[1], -0.85, 0.85);
            candidate[2] = std::clamp(candidate[2], -0.70, 0.70);
            Eigen::Vector3d candidateResiduals = residuals;
            if (!residual(candidate, &candidateResiduals)) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }
            const double candidateEnergy = 0.5 * candidateResiduals.squaredNorm();
            if (candidateEnergy < energy) {
                const double previousEnergy = energy;
                variables = candidate;
                residuals = candidateResiduals;
                energy = candidateEnergy;
                damping = std::max(1.0e-9, damping * 0.35);
                if (std::abs(previousEnergy - energy) <= 1.0e-12 * std::max(1.0, previousEnergy)
                    || step.norm() <= 1.0e-10 * std::max(1.0, variables.norm())) {
                    break;
                }
            } else {
                damping = std::min(1.0e12, damping * 8.0);
            }
        }

        const bool saturated = std::abs(variables[0]) >= 0.695
                               || std::abs(variables[1]) >= 0.845
                               || std::abs(variables[2]) >= 0.695;
        if (!saturated || round + 1 == kMaxRecenterRounds) {
            break;
        }
        const std::array<double, 3> recentered = metricFromRelativeCholesky(baseMetric, variables);
        if (!isValidMetric(recentered)) {
            break;
        }
        baseMetric = recentered;
        variables.setZero();
        if (!residual(variables, &residuals)) {
            break;
        }
    }

    const std::array<double, 3> metric = metricFromRelativeCholesky(baseMetric, variables);
    if (!isValidMetric(metric)) {
        return false;
    }
    *referenceMetricOut = metric;
    return true;
}

void setSourceTargetStress(SourceTriangle* triangle) {
    if (triangle == nullptr) {
        return;
    }
    const double fallbackForce = std::isfinite(triangle->forceValue) ? std::abs(triangle->forceValue) : 0.0;
    triangle->targetN1 = fallbackForce;
    triangle->targetN2 = fallbackForce;
    triangle->targetN12 = 0.0;
    if (triangle->analysisType != 1 || !triangle->hasReferenceMetric) {
        return;
    }
    CuttingStress stress;
    if (computeCuttingStress(metricFrom3d(triangle->xyz[0], triangle->xyz[1], triangle->xyz[2]),
                             triangle->referenceMetric,
                             *triangle,
                             &stress)) {
        const double fallbackMagnitude = std::max(1.0, std::abs(fallbackForce));
        const bool usableTensionState =
            stress.N1 > 0.0
            && stress.N2 > 0.0
            && std::abs(stress.N1) <= 20.0 * fallbackMagnitude
            && std::abs(stress.N2) <= 20.0 * fallbackMagnitude
            && std::abs(stress.N12) <= 5.0 * fallbackMagnitude;
        if (usableTensionState) {
            triangle->targetN1 = stress.N1;
            triangle->targetN2 = stress.N2;
            triangle->targetN12 = stress.N12;
        }
    }
}

std::set<int> structuralAnchorSubnodes(const GuiModel& model);

bool collectSource(const GuiModel& guiModel,
                   const std::vector<int>& membraneElementIds,
                   SourceData* source,
                   QString* errorMessage) {
    if (source == nullptr) {
        return false;
    }
    *source = SourceData{};
    source->boundaryCornerSubnodes = structuralAnchorSubnodes(guiModel);
    for (const Element& element : guiModel.elements()) {
        if (gt::model::isMembraneElement(element) || element.subnodeIds.size() < 2) {
            continue;
        }
        for (std::size_t idx = 0; idx + 1 < element.subnodeIds.size(); ++idx) {
            const int a = element.subnodeIds[idx];
            const int b = element.subnodeIds[idx + 1];
            if (a <= 0 || b <= 0 || a == b) {
                continue;
            }
            source->cableBoundaryEdges.insert(a < b ? std::pair<int, int>{a, b}
                                                    : std::pair<int, int>{b, a});
        }
    }

    std::vector<int> ids = sortedUnique(membraneElementIds);
    if (ids.empty()) {
        for (const Element& element : guiModel.elements()) {
            if (gt::model::isMembraneElement(element)) {
                ids.push_back(element.id);
            }
        }
    }

    for (int id : ids) {
        const Element* element = guiModel.findElement(id);
        if (element == nullptr || !gt::model::isMembraneElement(*element) || element->subnodeIds.size() != 3) {
            continue;
        }

        SourceTriangle triangle;
        triangle.elementId = element->id;
        triangle.forceValue = guiModel.membraneStressValue(*element);
        if (!std::isfinite(triangle.forceValue)) {
            triangle.forceValue = element->forceValue;
        }
        triangle.analysisType = element->analysisType;
        triangle.orthotropic = gt::model::isOrthotropicMembraneElement(*element);
        triangle.membraneE1 = element->membraneE1;
        triangle.membraneE2 = element->membraneE2;
        triangle.membraneG12 = element->membraneG12;
        triangle.elasticModulus = element->elasticModulus;
        triangle.stiffness = element->stiffness;
        triangle.thickness = element->thickness;
        triangle.poissonRatio = element->poissonRatio;
        triangle.membraneNu12 = element->membraneNu12;
        triangle.materialAngle = element->membraneMaterialAngle;
        triangle.referenceMetric = element->referenceMetric;
        triangle.hasReferenceMetric = isValidMetric(triangle.referenceMetric);

        bool valid = true;
        for (int corner = 0; corner < 3; ++corner) {
            const int subnodeId = element->subnodeIds[static_cast<std::size_t>(corner)];
            const auto* subnode = guiModel.findSubnode(subnodeId);
            if (subnode == nullptr) {
                valid = false;
                break;
            }
            triangle.subnodeIds[static_cast<std::size_t>(corner)] = subnodeId;
            triangle.xyz[static_cast<std::size_t>(corner)] = subnode->preciseLocalCoord;
            source->xyzBySubnode[subnodeId] = subnode->preciseLocalCoord;
        }
        if (!valid || pointAreaWeight(triangle) <= 1.0e-12) {
            continue;
        }
        setSourceTargetStress(&triangle);
        source->elementIds.push_back(triangle.elementId);
        source->triangles.push_back(triangle);
    }

    source->elementIds = sortedUnique(std::move(source->elementIds));
    if (source->triangles.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("No valid triangular membrane elements were found.");
        }
        return false;
    }
    return true;
}

SurfaceFrame baseSurfaceFrame(const SourceData& source) {
    SurfaceFrame frame;
    if (source.xyzBySubnode.size() < 3) {
        return frame;
    }

    std::vector<Vector3> points;
    points.reserve(source.xyzBySubnode.size());
    for (const auto& entry : source.xyzBySubnode) {
        points.push_back(entry.second);
    }

    Vector3 centroid = Vector3::Zero();
    for (const Vector3& point : points) {
        centroid += point;
    }
    centroid /= static_cast<double>(points.size());

    gt::math::Matrix3 covariance = gt::math::Matrix3::Zero();
    for (const Vector3& point : points) {
        const Vector3 d = point - centroid;
        covariance += d * d.transpose();
    }

    gt::math::DenseEigenSolver solver(covariance);
    Vector3 axisN = Vector3::UnitZ();
    Vector3 axisU = Vector3::UnitX();
    if (solver.info() == Eigen::Success) {
        axisN = solver.eigenvectors().col(0).normalized();
        axisU = solver.eigenvectors().col(2).normalized();
    }

    Vector3 normalSum = Vector3::Zero();
    for (const SourceTriangle& triangle : source.triangles) {
        normalSum += (triangle.xyz[1] - triangle.xyz[0]).cross(triangle.xyz[2] - triangle.xyz[0]);
    }
    if (normalSum.norm() > kEps && axisN.dot(normalSum) < 0.0) {
        axisN = -axisN;
    }
    Vector3 axisV = axisN.cross(axisU);
    if (axisV.norm() <= kEps) {
        axisU = Vector3::UnitX();
        axisV = axisN.cross(axisU);
        if (axisV.norm() <= kEps) {
            axisU = Vector3::UnitY();
            axisV = axisN.cross(axisU);
        }
    }
    axisV.normalize();
    axisU = axisV.cross(axisN).normalized();

    frame.origin = centroid;
    frame.axisU = axisU;
    frame.axisV = axisV;
    frame.axisN = axisN;
    frame.valid = true;
    return frame;
}

FittedSurface fitSurface(SourceData* source, double directionAngle) {
    FittedSurface surface;
    if (source == nullptr || source->xyzBySubnode.size() < 3) {
        return surface;
    }

    const SurfaceFrame baseFrame = baseSurfaceFrame(*source);
    if (!baseFrame.valid) {
        return surface;
    }

    const Vector3 centroid = baseFrame.origin;
    Vector3 axisU = baseFrame.axisU;
    Vector3 axisV = baseFrame.axisV;
    const Vector3 axisN = baseFrame.axisN;

    std::vector<Vector3> points;
    points.reserve(source->xyzBySubnode.size());
    for (const auto& entry : source->xyzBySubnode) {
        points.push_back(entry.second);
    }

    const double c = std::cos(directionAngle);
    const double s = std::sin(directionAngle);
    const Vector3 rotatedU = (axisU * c + axisV * s).normalized();
    const Vector3 rotatedV = axisN.cross(rotatedU).normalized();
    axisU = rotatedU;
    axisV = rotatedV;

    surface.origin = centroid;
    surface.axisU = axisU;
    surface.axisV = axisV;
    surface.axisN = axisN;

    std::vector<std::array<double, 3>> samples;
    samples.reserve(points.size());
    for (const Vector3& point : points) {
        const Vector3 d = point - centroid;
        samples.push_back({d.dot(axisU), d.dot(axisV), d.dot(axisN)});
    }

    Matrix a(static_cast<int>(samples.size()), 6);
    Vector b(static_cast<int>(samples.size()));
    for (int row = 0; row < static_cast<int>(samples.size()); ++row) {
        const double u = samples[static_cast<std::size_t>(row)][0];
        const double v = samples[static_cast<std::size_t>(row)][1];
        a(row, 0) = 1.0;
        a(row, 1) = u;
        a(row, 2) = v;
        a(row, 3) = u * u;
        a(row, 4) = u * v;
        a(row, 5) = v * v;
        b(row) = samples[static_cast<std::size_t>(row)][2];
    }
    const Matrix normal = a.transpose() * a;
    const Vector rhs = a.transpose() * b;
    const Vector coeff = normal.ldlt().solve(rhs);
    if (coeff.size() == 6 && coeff.allFinite()) {
        for (int idx = 0; idx < 6; ++idx) {
            surface.coeff[static_cast<std::size_t>(idx)] = coeff(idx);
        }
        surface.valid = true;
    }

    source->uvBySubnode.clear();
    for (auto& entry : source->xyzBySubnode) {
        const Vector3 d = entry.second - centroid;
        source->uvBySubnode[entry.first] = {d.dot(axisU), d.dot(axisV)};
    }
    for (SourceTriangle& triangle : source->triangles) {
        for (int corner = 0; corner < 3; ++corner) {
            triangle.uv[static_cast<std::size_t>(corner)] =
                source->uvBySubnode[triangle.subnodeIds[static_cast<std::size_t>(corner)]];
        }
    }

    computeSourceCornerNormals(source);
    auto grid = std::make_shared<SourceUvGrid>();
    grid->build(*source);
    if (!grid->empty()) {
        surface.sourceGrid = std::move(grid);
    }
    return surface;
}

std::pair<int, int> edgeKey(int a, int b) {
    return a < b ? std::pair<int, int>{a, b} : std::pair<int, int>{b, a};
}

std::vector<ParamPoint> convexHull(std::vector<ParamPoint> points) {
    points = compactPolyline(std::move(points));
    std::sort(points.begin(), points.end(), [](const ParamPoint& a, const ParamPoint& b) {
        if (std::abs(a.u - b.u) > 1.0e-9) {
            return a.u < b.u;
        }
        return a.v < b.v;
    });
    points.erase(std::unique(points.begin(),
                             points.end(),
                             [](const ParamPoint& a, const ParamPoint& b) {
                                 return distance2(a, b) <= 1.0e-14;
                             }),
                 points.end());
    if (points.size() < 3) {
        return points;
    }
    auto cross = [](const ParamPoint& o, const ParamPoint& a, const ParamPoint& b) {
        return (a.u - o.u) * (b.v - o.v) - (a.v - o.v) * (b.u - o.u);
    };

    std::vector<ParamPoint> hull;
    for (const ParamPoint& point : points) {
        while (hull.size() >= 2 && cross(hull[hull.size() - 2], hull.back(), point) <= 0.0) {
            hull.pop_back();
        }
        hull.push_back(point);
    }
    const std::size_t lowerSize = hull.size();
    for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
        while (hull.size() > lowerSize && cross(hull[hull.size() - 2], hull.back(), *it) <= 0.0) {
            hull.pop_back();
        }
        hull.push_back(*it);
    }
    if (!hull.empty()) {
        hull.pop_back();
    }
    return hull;
}

SourceBoundary compactSourceBoundary(SourceBoundary boundary, double tolerance = 1.0e-8) {
    if (boundary.points.empty()) {
        return boundary;
    }

    SourceBoundary compacted;
    compacted.points.reserve(boundary.points.size());
    compacted.subnodeIds.reserve(boundary.subnodeIds.size());
    const double tolerance2 = tolerance * tolerance;
    for (std::size_t idx = 0; idx < boundary.points.size(); ++idx) {
        const ParamPoint& point = boundary.points[idx];
        if (!compacted.points.empty() && distance2(compacted.points.back(), point) <= tolerance2) {
            continue;
        }
        compacted.points.push_back(point);
        compacted.subnodeIds.push_back(idx < boundary.subnodeIds.size() ? boundary.subnodeIds[idx] : 0);
    }
    while (compacted.points.size() > 1
           && distance2(compacted.points.front(), compacted.points.back()) <= tolerance2) {
        compacted.points.pop_back();
        if (!compacted.subnodeIds.empty()) {
            compacted.subnodeIds.pop_back();
        }
    }
    return compacted;
}

SourceBoundaries extractBoundaries(const SourceData& source) {
    std::map<std::pair<int, int>, int> counts;
    for (const SourceTriangle& triangle : source.triangles) {
        for (int edge = 0; edge < 3; ++edge) {
            const int a = triangle.subnodeIds[static_cast<std::size_t>(edge)];
            const int b = triangle.subnodeIds[static_cast<std::size_t>((edge + 1) % 3)];
            ++counts[edgeKey(a, b)];
        }
    }

    std::unordered_map<int, std::vector<int>> adjacency;
    std::set<std::pair<int, int>> unused;
    for (const auto& entry : counts) {
        if (entry.second != 1) {
            continue;
        }
        const auto [a, b] = entry.first;
        adjacency[a].push_back(b);
        adjacency[b].push_back(a);
        unused.insert(entry.first);
    }

    std::vector<std::vector<int>> loops;
    while (!unused.empty()) {
        const auto first = *unused.begin();
        const int start = first.first;
        int previous = start;
        int current = first.second;
        unused.erase(first);
        std::vector<int> loop{start};

        for (int guard = 0; guard < 200000; ++guard) {
            loop.push_back(current);
            if (current == start) {
                break;
            }
            int next = 0;
            const auto adjIt = adjacency.find(current);
            if (adjIt != adjacency.end()) {
                for (int candidate : adjIt->second) {
                    const auto key = edgeKey(current, candidate);
                    if (unused.find(key) == unused.end()) {
                        continue;
                    }
                    if (candidate != previous || next == 0) {
                        next = candidate;
                    }
                }
            }
            if (next == 0) {
                break;
            }
            unused.erase(edgeKey(current, next));
            previous = current;
            current = next;
        }
        if (loop.size() > 3 && loop.front() == loop.back()) {
            loop.pop_back();
            loops.push_back(std::move(loop));
        }
    }

    std::vector<std::pair<double, SourceBoundary>> candidates;
    for (const std::vector<int>& loop : loops) {
        SourceBoundary candidate;
        candidate.points.reserve(loop.size());
        candidate.subnodeIds.reserve(loop.size());
        bool valid = true;
        for (int subnodeId : loop) {
            const auto it = source.uvBySubnode.find(subnodeId);
            if (it == source.uvBySubnode.end()) {
                valid = false;
                break;
            }
            candidate.points.push_back(it->second);
            candidate.subnodeIds.push_back(subnodeId);
        }
        candidate = compactSourceBoundary(std::move(candidate));
        const double area = std::abs(polygonArea(candidate.points));
        if (valid && candidate.points.size() >= 3 && area > 1.0e-12) {
            if (polygonArea(candidate.points) < 0.0) {
                std::reverse(candidate.points.begin(), candidate.points.end());
                std::reverse(candidate.subnodeIds.begin(), candidate.subnodeIds.end());
            }
            candidate = compactSourceBoundary(std::move(candidate));
            candidate.vertexKeys.assign(candidate.points.size(), 0);
            candidate.edgeKeys.assign(candidate.points.size(), 0);
            candidates.push_back({area, std::move(candidate)});
        }
    }

    SourceBoundaries result;
    if (candidates.empty()) {
        SourceBoundary fallback;
        std::vector<ParamPoint> points;
        points.reserve(source.uvBySubnode.size());
        for (const auto& entry : source.uvBySubnode) {
            points.push_back(entry.second);
        }
        fallback.points = convexHull(std::move(points));
        fallback.subnodeIds.assign(fallback.points.size(), 0);
        candidates.push_back({std::abs(polygonArea(fallback.points)), std::move(fallback)});
    }

    std::sort(candidates.begin(),
              candidates.end(),
              [](const auto& a, const auto& b) {
                  return a.first > b.first;
              });
    result.loops.reserve(candidates.size());
    for (auto& candidate : candidates) {
        SourceBoundary boundary = compactSourceBoundary(std::move(candidate.second));
        if (polygonArea(boundary.points) < 0.0) {
            std::reverse(boundary.points.begin(), boundary.points.end());
            std::reverse(boundary.subnodeIds.begin(), boundary.subnodeIds.end());
        }
        boundary.vertexKeys.assign(boundary.points.size(), 0);
        boundary.edgeKeys.assign(boundary.points.size(), 0);
        if (boundary.points.size() >= 3) {
            result.loops.push_back(std::move(boundary));
        }
    }
    if (!result.loops.empty()) {
        result.outer = result.loops.front();
    }
    return result;
}

SourceBoundary extractBoundary(const SourceData& source) {
    return extractBoundaries(source).outer;
}

std::map<std::pair<int, int>, std::uint64_t> structuralBoundaryEdgeKeysBySubnodePair(const GuiModel& model) {
    std::map<std::pair<int, int>, std::uint64_t> keys;
    for (const Element& element : model.elements()) {
        if (gt::model::isMembraneElement(element) || element.subnodeIds.size() < 2) {
            continue;
        }
        for (std::size_t idx = 0; idx + 1 < element.subnodeIds.size(); ++idx) {
            const int a = element.subnodeIds[idx];
            const int b = element.subnodeIds[idx + 1];
            if (a <= 0 || b <= 0 || a == b) {
                continue;
            }
            keys[edgeKey(a, b)] = structuralBoundaryEdgeKey(4, element.id, static_cast<int>(idx) + 1);
        }
    }
    for (const BeamElement& beam : model.beamElements()) {
        if (beam.startSubnodeId <= 0 || beam.endSubnodeId <= 0 || beam.startSubnodeId == beam.endSubnodeId) {
            continue;
        }
        keys[edgeKey(beam.startSubnodeId, beam.endSubnodeId)] = structuralBoundaryEdgeKey(5, beam.id, 1);
    }
    return keys;
}

std::set<int> structuralAnchorSubnodes(const GuiModel& model) {
    std::unordered_map<int, int> structuralDegree;
    auto addSegment = [&structuralDegree](int a, int b) {
        if (a <= 0 || b <= 0 || a == b) {
            return;
        }
        ++structuralDegree[a];
        ++structuralDegree[b];
    };

    for (const Element& element : model.elements()) {
        if (gt::model::isMembraneElement(element) || element.subnodeIds.size() < 2) {
            continue;
        }
        for (std::size_t idx = 0; idx + 1 < element.subnodeIds.size(); ++idx) {
            addSegment(element.subnodeIds[idx], element.subnodeIds[idx + 1]);
        }
    }
    for (const BeamElement& beam : model.beamElements()) {
        addSegment(beam.startSubnodeId, beam.endSubnodeId);
    }

    std::set<int> anchors;
    for (const auto& [subnodeId, degree] : structuralDegree) {
        if (degree != 2) {
            anchors.insert(subnodeId);
        }
    }
    return anchors;
}

void annotateSourceBoundaryStructuralEdges(const GuiModel& model, SourceBoundary* boundary) {
    if (boundary == nullptr || boundary->points.size() < 2) {
        return;
    }
    boundary->vertexKeys.assign(boundary->points.size(), 0);
    boundary->edgeKeys.assign(boundary->points.size(), 0);

    const std::map<std::pair<int, int>, std::uint64_t> structuralKeys =
        structuralBoundaryEdgeKeysBySubnodePair(model);
    const std::set<int> anchorSubnodes = structuralAnchorSubnodes(model);
    for (std::size_t idx = 0; idx < boundary->points.size(); ++idx) {
        const std::size_t next = (idx + 1) % boundary->points.size();
        const int a = idx < boundary->subnodeIds.size() ? boundary->subnodeIds[idx] : 0;
        const int b = next < boundary->subnodeIds.size() ? boundary->subnodeIds[next] : 0;
        const auto keyIt = structuralKeys.find(edgeKey(a, b));
        if (keyIt != structuralKeys.end()) {
            boundary->edgeKeys[idx] = keyIt->second;
        }
        if (anchorSubnodes.find(a) != anchorSubnodes.end()) {
            boundary->vertexKeys[idx] = sourceSubnodeAnchorKey(a);
        }
        if (anchorSubnodes.find(b) != anchorSubnodes.end()) {
            boundary->vertexKeys[next] = sourceSubnodeAnchorKey(b);
        }
    }
}

void annotateSourceBoundariesStructuralEdges(const GuiModel& model, SourceBoundaries* boundaries) {
    if (boundaries == nullptr) {
        return;
    }
    for (SourceBoundary& loop : boundaries->loops) {
        annotateSourceBoundaryStructuralEdges(model, &loop);
    }
    boundaries->outer = boundaries->loops.empty() ? SourceBoundary{} : boundaries->loops.front();
}

double pointSegmentDistance2(const ParamPoint& point,
                             const ParamPoint& a,
                             const ParamPoint& b,
                             double* tOut) {
    const double du = b.u - a.u;
    const double dv = b.v - a.v;
    const double length2 = du * du + dv * dv;
    const double t = length2 > kEps
                         ? std::clamp(((point.u - a.u) * du + (point.v - a.v) * dv) / length2, 0.0, 1.0)
                         : 0.0;
    if (tOut != nullptr) {
        *tOut = t;
    }
    return distance2(lerp(a, b, t), point);
}

BoundaryHit locateOnPolylineBoundary(const std::vector<ParamPoint>& boundary,
                                     const ParamPoint& point,
                                     double* distance2Out = nullptr) {
    BoundaryHit best;
    best.point = point;
    double bestDistance = std::numeric_limits<double>::max();
    if (boundary.size() < 2) {
        if (distance2Out != nullptr) {
            *distance2Out = bestDistance;
        }
        return best;
    }
    for (std::size_t idx = 0; idx < boundary.size(); ++idx) {
        const ParamPoint& a = boundary[idx];
        const ParamPoint& b = boundary[(idx + 1) % boundary.size()];
        double t = 0.0;
        const double d2 = pointSegmentDistance2(point, a, b, &t);
        const ParamPoint projected = lerp(a, b, t);
        if (d2 < bestDistance) {
            bestDistance = d2;
            best.point = projected;
            best.edgeIndex = static_cast<int>(idx);
            best.t = t;
        }
    }
    if (distance2Out != nullptr) {
        *distance2Out = bestDistance;
    }
    return best;
}

BoundaryHit locateOnBoundary(const std::vector<ParamPoint>& boundary, const ParamPoint& point) {
    return locateOnPolylineBoundary(boundary, point);
}

std::vector<BoundaryHit> intersectionsAtV(const std::vector<ParamPoint>& boundary, double v) {
    std::vector<BoundaryHit> hits;
    if (boundary.size() < 2) {
        return hits;
    }
    for (std::size_t idx = 0; idx < boundary.size(); ++idx) {
        const ParamPoint& a = boundary[idx];
        const ParamPoint& b = boundary[(idx + 1) % boundary.size()];
        const double va = a.v - v;
        const double vb = b.v - v;
        if (std::abs(va) <= 1.0e-9 && std::abs(vb) <= 1.0e-9) {
            hits.push_back({a, static_cast<int>(idx), 0.0});
            hits.push_back({b, static_cast<int>(idx), 1.0});
            continue;
        }
        if ((va < -1.0e-9 && vb < -1.0e-9) || (va > 1.0e-9 && vb > 1.0e-9)) {
            continue;
        }
        if (std::abs(b.v - a.v) <= 1.0e-12) {
            continue;
        }
        const double t = std::clamp((v - a.v) / (b.v - a.v), 0.0, 1.0);
        hits.push_back({lerp(a, b, t), static_cast<int>(idx), t});
    }
    std::sort(hits.begin(), hits.end(), [](const BoundaryHit& a, const BoundaryHit& b) {
        if (std::abs(a.point.u - b.point.u) > 1.0e-8) {
            return a.point.u < b.point.u;
        }
        return a.point.v < b.point.v;
    });
    std::vector<BoundaryHit> compacted;
    for (const BoundaryHit& hit : hits) {
        if (!compacted.empty() && distance2(compacted.back().point, hit.point) <= 1.0e-12) {
            continue;
        }
        compacted.push_back(hit);
    }
    return compacted;
}

std::pair<BoundaryHit, BoundaryHit> spanHitsAtV(const std::vector<ParamPoint>& boundary, double v) {
    std::vector<BoundaryHit> hits = intersectionsAtV(boundary, v);
    if (hits.size() >= 2) {
        return {hits.front(), hits.back()};
    }

    auto [minIt, maxIt] = std::minmax_element(boundary.begin(),
                                              boundary.end(),
                                              [](const ParamPoint& a, const ParamPoint& b) {
                                                  return a.u < b.u;
                                              });
    const ParamPoint left = minIt != boundary.end() ? ParamPoint{minIt->u, v} : ParamPoint{0.0, v};
    const ParamPoint right = maxIt != boundary.end() ? ParamPoint{maxIt->u, v} : ParamPoint{1.0, v};
    return {locateOnBoundary(boundary, left), locateOnBoundary(boundary, right)};
}

std::vector<ParamPoint> boundaryChainForward(const std::vector<ParamPoint>& boundary,
                                             const BoundaryHit& start,
                                             const BoundaryHit& end) {
    std::vector<ParamPoint> chain;
    if (boundary.empty()) {
        return chain;
    }
    chain.push_back(start.point);
    const int n = static_cast<int>(boundary.size());
    if (start.edgeIndex == end.edgeIndex && end.t >= start.t - 1.0e-9) {
        chain.push_back(end.point);
        return compactPolyline(std::move(chain));
    }

    int edge = start.edgeIndex;
    for (int guard = 0; guard <= n + 2; ++guard) {
        const int vertexIndex = (edge + 1) % n;
        chain.push_back(boundary[static_cast<std::size_t>(vertexIndex)]);
        edge = (edge + 1) % n;
        if (edge == end.edgeIndex) {
            chain.push_back(end.point);
            break;
        }
    }
    return compactPolyline(std::move(chain));
}

std::vector<ParamPoint> boundaryChain(const std::vector<ParamPoint>& boundary,
                                      const BoundaryHit& start,
                                      const BoundaryHit& end,
                                      bool forward) {
    if (forward) {
        return boundaryChainForward(boundary, start, end);
    }
    std::vector<ParamPoint> chain = boundaryChainForward(boundary, end, start);
    std::reverse(chain.begin(), chain.end());
    return compactPolyline(std::move(chain));
}

bool polygonSelfIntersects(const std::vector<ParamPoint>& polygon);

std::vector<ParamPoint> reversedInterior(const std::vector<ParamPoint>& points) {
    std::vector<ParamPoint> result;
    if (points.size() <= 2) {
        return result;
    }
    result.reserve(points.size() - 2);
    for (auto it = points.rbegin() + 1; it != points.rend() - 1; ++it) {
        result.push_back(*it);
    }
    return result;
}

std::vector<ParamPoint> forwardInterior(const std::vector<ParamPoint>& points) {
    std::vector<ParamPoint> result;
    if (points.size() <= 2) {
        return result;
    }
    result.reserve(points.size() - 2);
    for (auto it = points.begin() + 1; it != points.end() - 1; ++it) {
        result.push_back(*it);
    }
    return result;
}

std::vector<ParamPoint> makeSplitPolygon(std::vector<ParamPoint> boundaryChainPoints,
                                         const std::vector<ParamPoint>& cutPoints,
                                         bool cutForward) {
    std::vector<ParamPoint> polygon = std::move(boundaryChainPoints);
    if (cutForward) {
        std::vector<ParamPoint> cutInterior = forwardInterior(cutPoints);
        polygon.insert(polygon.end(), cutInterior.begin(), cutInterior.end());
    } else {
        std::vector<ParamPoint> cutInterior = reversedInterior(cutPoints);
        polygon.insert(polygon.end(), cutInterior.begin(), cutInterior.end());
    }
    polygon = compactPolygon(std::move(polygon));
    if (polygonArea(polygon) < 0.0) {
        std::reverse(polygon.begin(), polygon.end());
    }
    return compactPolygon(std::move(polygon));
}

bool splitPolygonByCurve(const FittedSurface& surface,
                         const std::vector<ParamPoint>& polygon,
                         const ParamCurve& curve,
                         double targetSpacing,
                         std::array<std::vector<ParamPoint>, 2>* piecesOut) {
    if (piecesOut == nullptr || polygon.size() < 3 || curve.points.size() < 2) {
        return false;
    }

    ParamCurve sampledCurve =
        resampleCurveBySpacingPreserveCorners(surface, curve.points, std::max(targetSpacing, 1.0e-6));
    sampledCurve.points = compactPolyline(std::move(sampledCurve.points));
    if (sampledCurve.points.size() < 2) {
        return false;
    }

    const ParamPoint startPoint = sampledCurve.points.front();
    const ParamPoint endPoint = sampledCurve.points.back();
    double startDistance2 = 0.0;
    double endDistance2 = 0.0;
    const BoundaryHit start = locateOnPolylineBoundary(polygon, startPoint, &startDistance2);
    const BoundaryHit end = locateOnPolylineBoundary(polygon, endPoint, &endDistance2);
    const double tolerance = std::max(1.0e-8, sqr(0.25 * std::max(targetSpacing, 1.0e-6)));
    if (startDistance2 > tolerance || endDistance2 > tolerance) {
        return false;
    }
    if (start.edgeIndex == end.edgeIndex && std::abs(start.t - end.t) <= 1.0e-6) {
        return false;
    }

    sampledCurve.points.front() = start.point;
    sampledCurve.points.back() = end.point;
    const std::vector<ParamPoint> forwardChain = boundaryChain(polygon, start, end, true);
    const std::vector<ParamPoint> backwardChain = boundaryChain(polygon, start, end, false);
    std::vector<ParamPoint> first = makeSplitPolygon(forwardChain, sampledCurve.points, false);
    std::vector<ParamPoint> second = makeSplitPolygon(backwardChain, sampledCurve.points, true);

    const double sourceArea = std::abs(polygonArea(polygon));
    const double minArea = std::max(1.0e-10, 0.002 * sourceArea);
    if (first.size() < 3 || second.size() < 3
        || std::abs(polygonArea(first)) <= minArea
        || std::abs(polygonArea(second)) <= minArea
        || polygonSelfIntersects(first)
        || polygonSelfIntersects(second)) {
        return false;
    }

    (*piecesOut)[0] = std::move(first);
    (*piecesOut)[1] = std::move(second);
    return true;
}

bool pointInPolygon(const std::vector<ParamPoint>& polygon, const ParamPoint& point) {
    if (polygon.size() < 3) {
        return false;
    }
    bool inside = false;
    for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        const ParamPoint& a = polygon[i];
        const ParamPoint& b = polygon[j];
        bool crosses = false;
        if ((a.v > point.v) != (b.v > point.v)) {
            const double denom = b.v - a.v;
            if (std::abs(denom) > 1.0e-30) {
                crosses = point.u < (b.u - a.u) * (point.v - a.v) / denom + a.u;
            }
        }
        if (crosses) {
            inside = !inside;
        }
    }
    return inside;
}

std::vector<int> sourceIdsForPolygon(const SourceData& source, const std::vector<ParamPoint>& polygon) {
    std::vector<int> ids;
    ids.reserve(source.triangles.size());
    for (const SourceTriangle& triangle : source.triangles) {
        const ParamPoint centroid{
            (triangle.uv[0].u + triangle.uv[1].u + triangle.uv[2].u) / 3.0,
            (triangle.uv[0].v + triangle.uv[1].v + triangle.uv[2].v) / 3.0
        };
        if (pointInPolygon(polygon, centroid)) {
            ids.push_back(triangle.elementId);
        }
    }
    if (ids.empty()) {
        ids = source.elementIds;
    }
    return sortedUnique(std::move(ids));
}

double cross2(double ax, double ay, double bx, double by) {
    return ax * by - ay * bx;
}

bool segmentIntersection(const ParamPoint& a,
                         const ParamPoint& b,
                         const ParamPoint& c,
                         const ParamPoint& d,
                         double* tOnAb,
                         double* tOnCd,
                         ParamPoint* pointOut) {
    const double rx = b.u - a.u;
    const double ry = b.v - a.v;
    const double sx = d.u - c.u;
    const double sy = d.v - c.v;
    const double denom = cross2(rx, ry, sx, sy);
    if (std::abs(denom) <= 1.0e-12) {
        return false;
    }
    const double qpx = c.u - a.u;
    const double qpy = c.v - a.v;
    const double t = cross2(qpx, qpy, sx, sy) / denom;
    const double u = cross2(qpx, qpy, rx, ry) / denom;
    constexpr double tol = 1.0e-9;
    if (t < -tol || t > 1.0 + tol || u < -tol || u > 1.0 + tol) {
        return false;
    }
    const double tc = std::clamp(t, 0.0, 1.0);
    const double uc = std::clamp(u, 0.0, 1.0);
    if (tOnAb != nullptr) {
        *tOnAb = tc;
    }
    if (tOnCd != nullptr) {
        *tOnCd = uc;
    }
    if (pointOut != nullptr) {
        *pointOut = lerp(a, b, tc);
    }
    return true;
}

bool polygonSelfIntersects(const std::vector<ParamPoint>& polygon) {
    const std::size_t n = polygon.size();
    if (n < 4) {
        return false;
    }
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t iNext = (i + 1) % n;
        for (std::size_t j = i + 1; j < n; ++j) {
            const std::size_t jNext = (j + 1) % n;
            const bool adjacent = i == j
                                  || iNext == j
                                  || jNext == i
                                  || (i == 0 && jNext == 0)
                                  || (j == 0 && iNext == 0);
            if (adjacent) {
                continue;
            }
            if (segmentIntersection(polygon[i],
                                    polygon[iNext],
                                    polygon[j],
                                    polygon[jNext],
                                    nullptr,
                                    nullptr,
                                    nullptr)) {
                return true;
            }
        }
    }
    return false;
}

bool polygonHasMesherRisk(const std::vector<ParamPoint>& polygon, double targetSpacing) {
    if (polygon.size() < 3) {
        return true;
    }
    const double minEdge = std::max(1.0e-5, 0.18 * std::max(targetSpacing, 1.0e-6));
    const double minEdge2 = minEdge * minEdge;
    const double minSin = std::sin(7.0 * kPi / 180.0);
    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        const ParamPoint& previous = polygon[(idx + polygon.size() - 1) % polygon.size()];
        const ParamPoint& current = polygon[idx];
        const ParamPoint& next = polygon[(idx + 1) % polygon.size()];
        if (distance2(previous, current) <= minEdge2 || distance2(current, next) <= minEdge2) {
            return true;
        }
        const double ax = previous.u - current.u;
        const double ay = previous.v - current.v;
        const double bx = next.u - current.u;
        const double by = next.v - current.v;
        const double la = std::hypot(ax, ay);
        const double lb = std::hypot(bx, by);
        if (la <= 1.0e-12 || lb <= 1.0e-12) {
            return true;
        }
        const double sinAngle = std::abs(cross2(ax, ay, bx, by)) / (la * lb);
        const double dot = (ax * bx + ay * by) / (la * lb);
        if (sinAngle < minSin && dot > 0.0) {
            return true;
        }
    }
    return false;
}

QString polygonMesherRiskSummary(const std::vector<ParamPoint>& polygon,
                                 double targetSpacing,
                                 std::size_t polygonIndex) {
    if (polygon.size() < 3) {
        return QStringLiteral("face=%1 reason=too_few_vertices vertices=%2")
            .arg(static_cast<int>(polygonIndex) + 1)
            .arg(polygon.size());
    }
    const double minEdge = std::max(1.0e-5, 0.18 * std::max(targetSpacing, 1.0e-6));
    const double minEdge2 = minEdge * minEdge;
    const double minSin = std::sin(7.0 * kPi / 180.0);
    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        const ParamPoint& previous = polygon[(idx + polygon.size() - 1) % polygon.size()];
        const ParamPoint& current = polygon[idx];
        const ParamPoint& next = polygon[(idx + 1) % polygon.size()];
        const double previousLength = std::sqrt(distance2(previous, current));
        const double nextLength = std::sqrt(distance2(current, next));
        if (previousLength * previousLength <= minEdge2) {
            return QStringLiteral("face=%1 reason=short_previous_edge vertex=%2 length=%3 threshold=%4 vertices=%5")
                .arg(static_cast<int>(polygonIndex) + 1)
                .arg(static_cast<int>(idx) + 1)
                .arg(previousLength, 0, 'g', 12)
                .arg(minEdge, 0, 'g', 12)
                .arg(polygon.size());
        }
        if (nextLength * nextLength <= minEdge2) {
            return QStringLiteral("face=%1 reason=short_next_edge vertex=%2 length=%3 threshold=%4 vertices=%5")
                .arg(static_cast<int>(polygonIndex) + 1)
                .arg(static_cast<int>(idx) + 1)
                .arg(nextLength, 0, 'g', 12)
                .arg(minEdge, 0, 'g', 12)
                .arg(polygon.size());
        }
        const double ax = previous.u - current.u;
        const double ay = previous.v - current.v;
        const double bx = next.u - current.u;
        const double by = next.v - current.v;
        const double la = std::hypot(ax, ay);
        const double lb = std::hypot(bx, by);
        if (la <= 1.0e-12 || lb <= 1.0e-12) {
            return QStringLiteral("face=%1 reason=degenerate_corner vertex=%2 la=%3 lb=%4 vertices=%5")
                .arg(static_cast<int>(polygonIndex) + 1)
                .arg(static_cast<int>(idx) + 1)
                .arg(la, 0, 'g', 12)
                .arg(lb, 0, 'g', 12)
                .arg(polygon.size());
        }
        const double sinAngle = std::abs(cross2(ax, ay, bx, by)) / (la * lb);
        const double dot = (ax * bx + ay * by) / (la * lb);
        if (sinAngle < minSin && dot > 0.0) {
            const double clampedCos = std::clamp(dot, -1.0, 1.0);
            return QStringLiteral("face=%1 reason=sharp_corner vertex=%2 angle_deg=%3 sin=%4 threshold_sin=%5 vertices=%6")
                .arg(static_cast<int>(polygonIndex) + 1)
                .arg(static_cast<int>(idx) + 1)
                .arg(std::acos(clampedCos) * 180.0 / kPi, 0, 'g', 12)
                .arg(sinAngle, 0, 'g', 12)
                .arg(minSin, 0, 'g', 12)
                .arg(polygon.size());
        }
    }
    return QStringLiteral("face=%1 reason=none vertices=%2")
        .arg(static_cast<int>(polygonIndex) + 1)
        .arg(polygon.size());
}

QString polygonsMesherRiskSummary(const std::vector<std::vector<ParamPoint>>& polygons,
                                  double targetSpacing) {
    if (polygons.empty()) {
        return QStringLiteral("empty_polygons");
    }
    for (std::size_t idx = 0; idx < polygons.size(); ++idx) {
        if (polygonHasMesherRisk(polygons[idx], targetSpacing)) {
            return polygonMesherRiskSummary(polygons[idx], targetSpacing, idx);
        }
    }
    return QStringLiteral("none");
}

double polygonCornerImportance(const std::vector<ParamPoint>& polygon, std::size_t idx) {
    if (polygon.size() < 3) {
        return 0.0;
    }
    const ParamPoint& previous = polygon[(idx + polygon.size() - 1) % polygon.size()];
    const ParamPoint& current = polygon[idx];
    const ParamPoint& next = polygon[(idx + 1) % polygon.size()];
    const double ax = previous.u - current.u;
    const double ay = previous.v - current.v;
    const double bx = next.u - current.u;
    const double by = next.v - current.v;
    const double la = std::hypot(ax, ay);
    const double lb = std::hypot(bx, by);
    if (la <= 1.0e-12 || lb <= 1.0e-12) {
        return 0.0;
    }
    const double dot = std::clamp((ax * bx + ay * by) / (la * lb), -1.0, 1.0);
    const double sinAngle = std::abs(cross2(ax, ay, bx, by)) / (la * lb);
    return (1.0 + dot) + 0.15 * sinAngle;
}

bool polygonCandidateIsUsable(const std::vector<ParamPoint>& polygon,
                              double referenceSignedArea) {
    if (polygon.size() < 3) {
        return false;
    }
    const double area = polygonArea(polygon);
    if (std::abs(area) <= std::max(1.0e-10, std::abs(referenceSignedArea) * 1.0e-6)) {
        return false;
    }
    if (referenceSignedArea * area < 0.0) {
        return false;
    }
    return !polygonSelfIntersects(polygon);
}

bool erasePolygonVertexIfUsable(std::vector<ParamPoint>* polygon,
                                std::size_t idx,
                                double referenceSignedArea) {
    if (polygon == nullptr || polygon->size() <= 3 || idx >= polygon->size()) {
        return false;
    }
    std::vector<ParamPoint> candidate = *polygon;
    candidate.erase(candidate.begin() + static_cast<std::ptrdiff_t>(idx));
    candidate = compactPolygon(std::move(candidate));
    if (!polygonCandidateIsUsable(candidate, referenceSignedArea)) {
        return false;
    }
    *polygon = std::move(candidate);
    return true;
}

std::vector<ParamPoint> simplifyGraphFaceForMeshing(std::vector<ParamPoint> polygon,
                                                    double targetSpacing) {
    polygon = compactPolygon(std::move(polygon));
    if (polygon.size() < 4) {
        return polygon;
    }
    double referenceSignedArea = polygonArea(polygon);
    if (std::abs(referenceSignedArea) <= 1.0e-10 || polygonSelfIntersects(polygon)) {
        return polygon;
    }

    const double spacing = std::max(targetSpacing, 1.0e-6);
    const double shortEdge = std::max(1.0e-5, 0.16 * spacing);
    const double shortEdge2 = shortEdge * shortEdge;
    const double nearStraightSin = std::sin(3.0 * kPi / 180.0);
    const double tinySpikeSin = std::sin(5.0 * kPi / 180.0);

    bool changed = true;
    int guard = 0;
    while (changed && polygon.size() >= 4 && guard++ < 256) {
        changed = false;

        std::size_t shortestIndex = polygon.size();
        double shortestDistance2 = std::numeric_limits<double>::max();
        for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
            const double edgeDistance2 = distance2(polygon[idx], polygon[(idx + 1) % polygon.size()]);
            if (edgeDistance2 < shortestDistance2) {
                shortestDistance2 = edgeDistance2;
                shortestIndex = idx;
            }
        }
        if (shortestIndex < polygon.size() && shortestDistance2 <= shortEdge2) {
            const std::size_t a = shortestIndex;
            const std::size_t b = (shortestIndex + 1) % polygon.size();
            const double importanceA = polygonCornerImportance(polygon, a);
            const double importanceB = polygonCornerImportance(polygon, b);
            const std::size_t first = importanceA <= importanceB ? a : b;
            const std::size_t second = importanceA <= importanceB ? b : a;
            if (erasePolygonVertexIfUsable(&polygon, first, referenceSignedArea)
                || erasePolygonVertexIfUsable(&polygon, second, referenceSignedArea)) {
                referenceSignedArea = polygonArea(polygon);
                changed = true;
                continue;
            }
        }

        for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
            const ParamPoint& previous = polygon[(idx + polygon.size() - 1) % polygon.size()];
            const ParamPoint& current = polygon[idx];
            const ParamPoint& next = polygon[(idx + 1) % polygon.size()];
            const double ax = previous.u - current.u;
            const double ay = previous.v - current.v;
            const double bx = next.u - current.u;
            const double by = next.v - current.v;
            const double la = std::hypot(ax, ay);
            const double lb = std::hypot(bx, by);
            if (la <= 1.0e-12 || lb <= 1.0e-12) {
                if (erasePolygonVertexIfUsable(&polygon, idx, referenceSignedArea)) {
                    referenceSignedArea = polygonArea(polygon);
                    changed = true;
                }
                break;
            }
            const double sinAngle = std::abs(cross2(ax, ay, bx, by)) / (la * lb);
            const double dot = std::clamp((ax * bx + ay * by) / (la * lb), -1.0, 1.0);
            const bool nearlyStraight = sinAngle < nearStraightSin && dot < -0.985;
            const bool tinyPseudoSpike = sinAngle < tinySpikeSin
                                         && dot > 0.0
                                         && std::min(la, lb) < 0.35 * spacing;
            if ((nearlyStraight || tinyPseudoSpike)
                && erasePolygonVertexIfUsable(&polygon, idx, referenceSignedArea)) {
                referenceSignedArea = polygonArea(polygon);
                changed = true;
                break;
            }
        }
    }

    return compactPolygon(std::move(polygon));
}

std::vector<std::vector<ParamPoint>> simplifyGraphFacesForMeshing(
    std::vector<std::vector<ParamPoint>> polygons,
    double targetSpacing) {
    std::vector<std::vector<ParamPoint>> simplified;
    simplified.reserve(polygons.size());
    for (std::vector<ParamPoint>& polygon : polygons) {
        polygon = simplifyGraphFaceForMeshing(std::move(polygon), targetSpacing);
        if (polygon.size() >= 3 && std::abs(polygonArea(polygon)) > 1.0e-10) {
            simplified.push_back(std::move(polygon));
        }
    }
    return simplified;
}

bool graphFaceVertexCanBeRemoved(const PlanarGraphFace& face,
                                 std::size_t vertexIndex,
                                 const std::unordered_set<std::uint64_t>& sharedEdgeKeys) {
    if (face.points.size() <= 3
        || face.edgeKeys.size() != face.points.size()
        || (!face.sourceBoundaryEdges.empty() && face.sourceBoundaryEdges.size() != face.points.size())
        || (!face.vertexKeys.empty() && face.vertexKeys.size() != face.points.size())) {
        return false;
    }
    const std::size_t previousEdge = (vertexIndex + face.points.size() - 1) % face.points.size();
    const std::size_t nextEdge = vertexIndex;
    return !sharedEdgeKeys.contains(face.edgeKeys[previousEdge])
           && !sharedEdgeKeys.contains(face.edgeKeys[nextEdge]);
}

bool eraseGraphFaceVertexIfUsable(PlanarGraphFace* face,
                                  std::size_t vertexIndex,
                                  double referenceSignedArea,
                                  const std::unordered_set<std::uint64_t>& sharedEdgeKeys) {
    if (face == nullptr
        || face->points.size() <= 3
        || face->points.size() != face->edgeKeys.size()
        || (!face->sourceBoundaryEdges.empty() && face->sourceBoundaryEdges.size() != face->points.size())
        || (!face->vertexKeys.empty() && face->vertexKeys.size() != face->points.size())
        || vertexIndex >= face->points.size()
        || !graphFaceVertexCanBeRemoved(*face, vertexIndex, sharedEdgeKeys)) {
        return false;
    }

    PlanarGraphFace candidate = *face;
    const std::size_t previousEdge = (vertexIndex + candidate.points.size() - 1) % candidate.points.size();
    const bool mergedSourceBoundary =
        !candidate.sourceBoundaryEdges.empty()
        && (candidate.sourceBoundaryEdges[previousEdge] != 0
            || candidate.sourceBoundaryEdges[vertexIndex] != 0);
    candidate.edgeKeys[previousEdge] = 0;
    if (!candidate.sourceBoundaryEdges.empty()) {
        candidate.sourceBoundaryEdges[previousEdge] = mergedSourceBoundary ? 1 : 0;
    }
    candidate.points.erase(candidate.points.begin() + static_cast<std::ptrdiff_t>(vertexIndex));
    candidate.edgeKeys.erase(candidate.edgeKeys.begin() + static_cast<std::ptrdiff_t>(vertexIndex));
    if (!candidate.sourceBoundaryEdges.empty()) {
        candidate.sourceBoundaryEdges.erase(candidate.sourceBoundaryEdges.begin()
                                            + static_cast<std::ptrdiff_t>(vertexIndex));
    }
    if (!candidate.vertexKeys.empty()) {
        candidate.vertexKeys.erase(candidate.vertexKeys.begin() + static_cast<std::ptrdiff_t>(vertexIndex));
    }
    if (!polygonCandidateIsUsable(candidate.points, referenceSignedArea)
        || candidate.points.size() != candidate.edgeKeys.size()
        || (!candidate.sourceBoundaryEdges.empty() && candidate.sourceBoundaryEdges.size() != candidate.points.size())
        || (!candidate.vertexKeys.empty() && candidate.vertexKeys.size() != candidate.points.size())) {
        return false;
    }
    *face = std::move(candidate);
    return true;
}

std::vector<PlanarGraphFace> simplifyGraphFacesPreservingSharedEdges(std::vector<PlanarGraphFace> faces,
                                                                     double targetSpacing) {
    std::unordered_map<std::uint64_t, int> edgeUseCount;
    for (const PlanarGraphFace& face : faces) {
        for (std::uint64_t key : face.edgeKeys) {
            if (key != 0) {
                ++edgeUseCount[key];
            }
        }
    }
    std::unordered_set<std::uint64_t> sharedEdgeKeys;
    for (const auto& [key, count] : edgeUseCount) {
        if (count > 1) {
            sharedEdgeKeys.insert(key);
        }
    }

    const double spacing = std::max(targetSpacing, 1.0e-6);
    const double shortEdge = std::max(1.0e-5, 0.16 * spacing);
    const double shortEdge2 = shortEdge * shortEdge;
    const double nearStraightSin = std::sin(3.0 * kPi / 180.0);
    const double tinySpikeSin = std::sin(5.0 * kPi / 180.0);

    std::vector<PlanarGraphFace> simplified;
    simplified.reserve(faces.size());
    for (PlanarGraphFace& face : faces) {
        if (face.points.size() < 4
            || face.points.size() != face.edgeKeys.size()
            || (!face.sourceBoundaryEdges.empty() && face.points.size() != face.sourceBoundaryEdges.size())) {
            if (face.points.size() >= 3 && std::abs(polygonArea(face.points)) > 1.0e-10) {
                simplified.push_back(std::move(face));
            }
            continue;
        }
        double referenceSignedArea = polygonArea(face.points);
        if (std::abs(referenceSignedArea) <= 1.0e-10 || polygonSelfIntersects(face.points)) {
            continue;
        }

        bool changed = true;
        int guard = 0;
        while (changed && face.points.size() >= 4 && guard++ < 256) {
            changed = false;

            std::size_t shortestIndex = face.points.size();
            double shortestDistance2 = std::numeric_limits<double>::max();
            for (std::size_t idx = 0; idx < face.points.size(); ++idx) {
                const double edgeDistance2 = distance2(face.points[idx], face.points[(idx + 1) % face.points.size()]);
                if (edgeDistance2 < shortestDistance2) {
                    shortestDistance2 = edgeDistance2;
                    shortestIndex = idx;
                }
            }
            if (shortestIndex < face.points.size() && shortestDistance2 <= shortEdge2) {
                const std::size_t a = shortestIndex;
                const std::size_t b = (shortestIndex + 1) % face.points.size();
                const double importanceA = polygonCornerImportance(face.points, a);
                const double importanceB = polygonCornerImportance(face.points, b);
                const std::size_t first = importanceA <= importanceB ? a : b;
                const std::size_t second = importanceA <= importanceB ? b : a;
                if (eraseGraphFaceVertexIfUsable(&face, first, referenceSignedArea, sharedEdgeKeys)
                    || eraseGraphFaceVertexIfUsable(&face, second, referenceSignedArea, sharedEdgeKeys)) {
                    referenceSignedArea = polygonArea(face.points);
                    changed = true;
                    continue;
                }
            }

            for (std::size_t idx = 0; idx < face.points.size(); ++idx) {
                if (!graphFaceVertexCanBeRemoved(face, idx, sharedEdgeKeys)) {
                    continue;
                }
                const ParamPoint& previous = face.points[(idx + face.points.size() - 1) % face.points.size()];
                const ParamPoint& current = face.points[idx];
                const ParamPoint& next = face.points[(idx + 1) % face.points.size()];
                const double ax = previous.u - current.u;
                const double ay = previous.v - current.v;
                const double bx = next.u - current.u;
                const double by = next.v - current.v;
                const double la = std::hypot(ax, ay);
                const double lb = std::hypot(bx, by);
                if (la <= 1.0e-12 || lb <= 1.0e-12) {
                    if (eraseGraphFaceVertexIfUsable(&face, idx, referenceSignedArea, sharedEdgeKeys)) {
                        referenceSignedArea = polygonArea(face.points);
                        changed = true;
                    }
                    break;
                }
                const double sinAngle = std::abs(cross2(ax, ay, bx, by)) / (la * lb);
                const double dot = std::clamp((ax * bx + ay * by) / (la * lb), -1.0, 1.0);
                const bool nearlyStraight = sinAngle < nearStraightSin && dot < -0.985;
                const bool tinyPseudoSpike = sinAngle < tinySpikeSin
                                             && dot > 0.0
                                             && std::min(la, lb) < 0.35 * spacing;
                if ((nearlyStraight || tinyPseudoSpike)
                    && eraseGraphFaceVertexIfUsable(&face, idx, referenceSignedArea, sharedEdgeKeys)) {
                    referenceSignedArea = polygonArea(face.points);
                    changed = true;
                    break;
                }
            }
        }

        if (face.points.size() >= 3
            && face.points.size() == face.edgeKeys.size()
            && (face.sourceBoundaryEdges.empty() || face.points.size() == face.sourceBoundaryEdges.size())
            && (face.vertexKeys.empty() || face.points.size() == face.vertexKeys.size())
            && std::abs(polygonArea(face.points)) > 1.0e-10
            && !polygonSelfIntersects(face.points)) {
            simplified.push_back(std::move(face));
        }
    }
    return simplified;
}

bool polygonsHaveMesherRisk(const std::vector<std::vector<ParamPoint>>& polygons, double targetSpacing) {
    if (polygons.empty()) {
        return true;
    }
    for (const std::vector<ParamPoint>& polygon : polygons) {
        if (polygonHasMesherRisk(polygon, targetSpacing)) {
            return true;
        }
    }
    return false;
}

std::size_t maxPolygonVertexCount(const std::vector<std::vector<ParamPoint>>& polygons) {
    std::size_t count = 0;
    for (const std::vector<ParamPoint>& polygon : polygons) {
        count = std::max(count, polygon.size());
    }
    return count;
}

struct CurveBoundaryMark {
    double station = 0.0;
    ParamPoint point;
};

std::vector<CurveBoundaryMark> curveBoundaryMarks(const std::vector<ParamPoint>& polygon,
                                                  const std::vector<ParamPoint>& curvePoints,
                                                  const std::vector<double>& cumulative) {
    std::vector<CurveBoundaryMark> marks;
    if (polygon.size() < 3 || curvePoints.size() < 2 || cumulative.size() != curvePoints.size()) {
        return marks;
    }
    marks.push_back({0.0, curvePoints.front()});
    marks.push_back({cumulative.back(), curvePoints.back()});

    for (std::size_t curveIndex = 0; curveIndex + 1 < curvePoints.size(); ++curveIndex) {
        const ParamPoint& a = curvePoints[curveIndex];
        const ParamPoint& b = curvePoints[curveIndex + 1];
        const double segmentLength = cumulative[curveIndex + 1] - cumulative[curveIndex];
        if (segmentLength <= 1.0e-12) {
            continue;
        }
        for (std::size_t edgeIndex = 0; edgeIndex < polygon.size(); ++edgeIndex) {
            const ParamPoint& c = polygon[edgeIndex];
            const ParamPoint& d = polygon[(edgeIndex + 1) % polygon.size()];
            double t = 0.0;
            ParamPoint intersection;
            if (!segmentIntersection(a, b, c, d, &t, nullptr, &intersection)) {
                continue;
            }
            marks.push_back({cumulative[curveIndex] + t * segmentLength, intersection});
        }
    }

    std::sort(marks.begin(), marks.end(), [](const CurveBoundaryMark& a, const CurveBoundaryMark& b) {
        return a.station < b.station;
    });
    std::vector<CurveBoundaryMark> compacted;
    compacted.reserve(marks.size());
    for (const CurveBoundaryMark& mark : marks) {
        if (!compacted.empty()
            && std::abs(compacted.back().station - mark.station) <= 1.0e-8
            && distance2(compacted.back().point, mark.point) <= 1.0e-12) {
            continue;
        }
        compacted.push_back(mark);
    }
    return compacted;
}

std::vector<ParamPoint> curveSubPointsByStation(const std::vector<ParamPoint>& curvePoints,
                                                const std::vector<double>& cumulative,
                                                double startStation,
                                                double endStation,
                                                const ParamPoint& startPoint,
                                                const ParamPoint& endPoint) {
    std::vector<ParamPoint> points;
    if (curvePoints.size() < 2 || cumulative.size() != curvePoints.size()) {
        return points;
    }
    points.push_back(startPoint);
    for (std::size_t idx = 1; idx + 1 < curvePoints.size(); ++idx) {
        if (cumulative[idx] > startStation + 1.0e-8 && cumulative[idx] < endStation - 1.0e-8) {
            points.push_back(curvePoints[idx]);
        }
    }
    points.push_back(endPoint);
    return compactPolyline(std::move(points));
}

// 端部修脚：只裁掉伸出边界多边形的首尾尾巴（裁到最外侧的边界交点），中间
// 一概保留、整条线永不丢弃。自定义线的脚取自原始边界顶点，在弯曲段位于
// 重采样边界弦的外侧；不修脚的话界外尾巴会在平面图里与真边界弧夹出第二条
// 路径，膜片边界在落脚点处走上尾巴，表现为边界缺口/锯齿。
ParamCurve trimCurveTailsToPolygon(const std::vector<ParamPoint>& polygon, ParamCurve curve) {
    if (polygon.size() < 3 || curve.points.size() < 2) {
        return curve;
    }
    std::vector<double> cumulative(curve.points.size(), 0.0);
    for (std::size_t idx = 1; idx < curve.points.size(); ++idx) {
        cumulative[idx] = cumulative[idx - 1]
                          + std::hypot(curve.points[idx].u - curve.points[idx - 1].u,
                                       curve.points[idx].v - curve.points[idx - 1].v);
    }
    if (cumulative.back() <= 1.0e-12) {
        return curve;
    }
    const std::vector<CurveBoundaryMark> marks =
        curveBoundaryMarks(polygon, curve.points, cumulative);
    if (marks.size() <= 2) {
        // 没有边界交点：整条线在内（或在外），无尾巴可修。
        return curve;
    }
    double startStation = 0.0;
    ParamPoint startPoint = curve.points.front();
    if (!pointInPolygon(polygon, curve.points.front())) {
        for (const CurveBoundaryMark& mark : marks) {
            if (mark.station > 1.0e-8) {
                startStation = mark.station;
                startPoint = mark.point;
                break;
            }
        }
    }
    double endStation = cumulative.back();
    ParamPoint endPoint = curve.points.back();
    if (!pointInPolygon(polygon, curve.points.back())) {
        for (auto it = marks.rbegin(); it != marks.rend(); ++it) {
            if (it->station < cumulative.back() - 1.0e-8) {
                endStation = it->station;
                endPoint = it->point;
                break;
            }
        }
    }
    if (endStation - startStation <= 1.0e-8) {
        return curve;
    }
    ParamCurve trimmed;
    trimmed.points = curveSubPointsByStation(curve.points,
                                             cumulative,
                                             startStation,
                                             endStation,
                                             startPoint,
                                             endPoint);
    if (trimmed.points.size() < 2) {
        return curve;
    }
    return trimmed;
}

std::vector<ParamCurve> curvePiecesInsidePolygon(const FittedSurface& surface,
                                                 const std::vector<ParamPoint>& polygon,
                                                 const ParamCurve& curve,
                                                 double targetSpacing) {
    ParamCurve sampled =
        resampleCurveBySpacingPreserveCorners(surface, curve.points, std::max(targetSpacing, 1.0e-6));
    sampled.points = compactPolyline(std::move(sampled.points));
    if (polygon.size() < 3 || sampled.points.size() < 2) {
        return {};
    }

    std::vector<double> cumulative(sampled.points.size(), 0.0);
    for (std::size_t idx = 1; idx < sampled.points.size(); ++idx) {
        cumulative[idx] = cumulative[idx - 1]
                          + std::hypot(sampled.points[idx].u - sampled.points[idx - 1].u,
                                       sampled.points[idx].v - sampled.points[idx - 1].v);
    }
    if (cumulative.back() <= 1.0e-12) {
        return {};
    }

    const std::vector<CurveBoundaryMark> marks =
        curveBoundaryMarks(polygon, sampled.points, cumulative);
    if (marks.size() < 2) {
        return {};
    }

    std::vector<ParamCurve> pieces;
    for (std::size_t idx = 0; idx + 1 < marks.size(); ++idx) {
        const CurveBoundaryMark& a = marks[idx];
        const CurveBoundaryMark& b = marks[idx + 1];
        if (b.station - a.station <= 1.0e-8 || distance2(a.point, b.point) <= 1.0e-12) {
            continue;
        }
        // 不按"段中点是否在多边形内"丢段：裁剪线一律整段保留。界外段在下游
        // 自然失效——splitPolygonByCurve 有端点贴边与最小面积校验，平面图路径
        // 有面级质心判内过滤。
        ParamCurve piece;
        piece.points =
            curveSubPointsByStation(sampled.points, cumulative, a.station, b.station, a.point, b.point);
        if (piece.points.size() >= 2) {
            pieces.push_back(std::move(piece));
        }
    }
    return pieces;
}

struct PlanarGraphNode {
    ParamPoint point;
    std::vector<int> neighbors;
    Vector3 pos3d = Vector3::Zero(); // mesh 排布用：节点 3D 位置（uv 路径保持零、不用）
};

struct PlanarGraphEdgeKey {
    int a = 0;
    int b = 0;

    bool operator==(const PlanarGraphEdgeKey& other) const {
        return a == other.a && b == other.b;
    }
};

struct PlanarGraphEdgeKeyHash {
    std::size_t operator()(const PlanarGraphEdgeKey& key) const {
        return (static_cast<std::size_t>(key.a) << 32) ^ static_cast<std::size_t>(key.b);
    }
};

struct PlanarGraphSegmentMark {
    double t = 0.0;
    ParamPoint point;
};

struct PlanarGraphPolyline {
    std::vector<ParamPoint> points;
    bool closed = false;
};

int graphNodeIndex(std::vector<PlanarGraphNode>* nodes, const ParamPoint& point, double mergeTolerance) {
    if (nodes == nullptr) {
        return -1;
    }
    const double tolerance2 = mergeTolerance * mergeTolerance;
    for (std::size_t idx = 0; idx < nodes->size(); ++idx) {
        if (distance2((*nodes)[idx].point, point) <= tolerance2) {
            return static_cast<int>(idx);
        }
    }
    nodes->push_back({point, {}});
    return static_cast<int>(nodes->size() - 1);
}

void addGraphEdge(std::vector<PlanarGraphNode>* nodes,
                  std::unordered_set<PlanarGraphEdgeKey, PlanarGraphEdgeKeyHash>* edgeKeys,
                  int a,
                  int b) {
    if (nodes == nullptr || edgeKeys == nullptr || a == b || a < 0 || b < 0) {
        return;
    }
    const PlanarGraphEdgeKey key{std::min(a, b), std::max(a, b)};
    if (!edgeKeys->insert(key).second) {
        return;
    }
    (*nodes)[static_cast<std::size_t>(a)].neighbors.push_back(b);
    (*nodes)[static_cast<std::size_t>(b)].neighbors.push_back(a);
}

void compactSegmentMarks(std::vector<PlanarGraphSegmentMark>* marks) {
    if (marks == nullptr) {
        return;
    }
    std::sort(marks->begin(), marks->end(), [](const PlanarGraphSegmentMark& a,
                                               const PlanarGraphSegmentMark& b) {
        return a.t < b.t;
    });
    std::vector<PlanarGraphSegmentMark> compacted;
    compacted.reserve(marks->size());
    for (const PlanarGraphSegmentMark& mark : *marks) {
        if (!std::isfinite(mark.t)) {
            continue;
        }
        const double t = std::clamp(mark.t, 0.0, 1.0);
        if (!compacted.empty()
            && std::abs(compacted.back().t - t) <= 1.0e-8
            && distance2(compacted.back().point, mark.point) <= 1.0e-12) {
            continue;
        }
        compacted.push_back({t, mark.point});
    }
    *marks = std::move(compacted);
}

std::uint64_t undirectedGraphEdgeKey(int a, int b) {
    const std::uint32_t lo = static_cast<std::uint32_t>(std::min(a, b));
    const std::uint32_t hi = static_cast<std::uint32_t>(std::max(a, b));
    return (static_cast<std::uint64_t>(lo) << 32) | hi;
}

// 平面图面行走（共享后半段）：按 uv 角度排序邻居、CCW 走出每个面，并生成
// 面顶点/边键、源边界标记。uv 排布与网格排布两条前半段都喂这里，保证回代
// 用的 edgeKeys/vertexKeys/sourceBoundaryEdge 语义完全一致。nodes 的邻居会被
// 原地排序。
std::vector<PlanarGraphFace> walkPlanarGraphFaces(
    std::vector<PlanarGraphNode>& nodes,
    const std::unordered_set<std::uint64_t>& sourceGraphEdgeKeys,
    const std::vector<ParamPoint>& sourceBoundary,
    double minFaceArea3d = -1.0) {
    for (PlanarGraphNode& node : nodes) {
        std::sort(node.neighbors.begin(), node.neighbors.end(), [&](int a, int b) {
            const ParamPoint& pa = nodes[static_cast<std::size_t>(a)].point;
            const ParamPoint& pb = nodes[static_cast<std::size_t>(b)].point;
            const double aa = std::atan2(pa.v - node.point.v, pa.u - node.point.u);
            const double ab = std::atan2(pb.v - node.point.v, pb.u - node.point.u);
            return aa < ab;
        });
        node.neighbors.erase(std::unique(node.neighbors.begin(), node.neighbors.end()), node.neighbors.end());
    }

    std::unordered_set<std::uint64_t> visitedDirectedEdges;
    auto directedKey = [](int a, int b) {
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(a)) << 32)
               | static_cast<std::uint32_t>(b);
    };

    std::vector<PlanarGraphFace> faces;
    const double sourceArea = std::abs(polygonArea(sourceBoundary));
    const double minFaceArea = std::max(1.0e-8, 0.001 * sourceArea);
    for (std::size_t startNode = 0; startNode < nodes.size(); ++startNode) {
        for (int startNeighbor : nodes[startNode].neighbors) {
            const std::uint64_t startKey = directedKey(static_cast<int>(startNode), startNeighbor);
            if (visitedDirectedEdges.contains(startKey)) {
                continue;
            }

            std::vector<int> faceNodeIndices;
            int previous = static_cast<int>(startNode);
            int current = startNeighbor;
            bool closed = false;
            for (int guard = 0; guard < static_cast<int>(nodes.size() * 4 + 16); ++guard) {
                visitedDirectedEdges.insert(directedKey(previous, current));
                faceNodeIndices.push_back(previous);

                const std::vector<int>& neighbors = nodes[static_cast<std::size_t>(current)].neighbors;
                const auto reverseIt = std::find(neighbors.begin(), neighbors.end(), previous);
                if (reverseIt == neighbors.end() || neighbors.empty()) {
                    break;
                }
                const int reverseIndex = static_cast<int>(std::distance(neighbors.begin(), reverseIt));
                const int nextIndex = (reverseIndex - 1 + static_cast<int>(neighbors.size()))
                                      % static_cast<int>(neighbors.size());
                const int next = neighbors[static_cast<std::size_t>(nextIndex)];
                previous = current;
                current = next;
                if (previous == static_cast<int>(startNode) && current == startNeighbor) {
                    closed = true;
                    break;
                }
            }
            if (!closed || faceNodeIndices.size() < 3) {
                continue;
            }

            std::vector<ParamPoint> face;
            std::vector<Vector3> face3d; // 与 face 平行：节点 3D 位置（mesh 路径用于 3D 面积过滤）
            std::vector<std::uint64_t> faceEdgeKeys;
            std::vector<std::uint64_t> faceVertexKeys;
            std::vector<unsigned char> faceSourceBoundaryEdges;
            face.reserve(faceNodeIndices.size());
            face3d.reserve(faceNodeIndices.size());
            faceEdgeKeys.reserve(faceNodeIndices.size());
            faceVertexKeys.reserve(faceNodeIndices.size());
            faceSourceBoundaryEdges.reserve(faceNodeIndices.size());
            for (std::size_t faceIndex = 0; faceIndex < faceNodeIndices.size(); ++faceIndex) {
                const int nodeIndex = faceNodeIndices[faceIndex];
                const int nextNodeIndex = faceNodeIndices[(faceIndex + 1) % faceNodeIndices.size()];
                const ParamPoint& nodePoint = nodes[static_cast<std::size_t>(nodeIndex)].point;
                const bool sourceBoundaryEdge =
                    sourceGraphEdgeKeys.contains(undirectedGraphEdgeKey(nodeIndex, nextNodeIndex));
                if (!face.empty() && distance2(face.back(), nodePoint) <= 1.0e-16) {
                    if (!faceEdgeKeys.empty()) {
                        faceEdgeKeys.back() = undirectedGraphEdgeKey(nodeIndex, nextNodeIndex);
                        faceSourceBoundaryEdges.back() = sourceBoundaryEdge ? 1 : 0;
                    }
                    continue;
                }
                face.push_back(nodePoint);
                face3d.push_back(nodes[static_cast<std::size_t>(nodeIndex)].pos3d);
                faceEdgeKeys.push_back(undirectedGraphEdgeKey(nodeIndex, nextNodeIndex));
                const bool graphJunction =
                    static_cast<std::size_t>(nodeIndex) < nodes.size()
                    && nodes[static_cast<std::size_t>(nodeIndex)].neighbors.size() != 2;
                faceVertexKeys.push_back(graphJunction ? graphNodeAnchorKey(nodeIndex) : 0);
                faceSourceBoundaryEdges.push_back(sourceBoundaryEdge ? 1 : 0);
            }
            while (face.size() > 1 && distance2(face.front(), face.back()) <= 1.0e-16) {
                face.pop_back();
                face3d.pop_back();
                faceEdgeKeys.pop_back();
                faceVertexKeys.pop_back();
                faceSourceBoundaryEdges.pop_back();
            }
            if (face.size() != faceEdgeKeys.size()
                || face.size() != faceVertexKeys.size()
                || face.size() != faceSourceBoundaryEdges.size()) {
                continue;
            }
            if (minFaceArea3d > 0.0) {
                // 用 3D 面积过滤：陡壁处 uv 被压缩，真实面片的 uv 面积极小会被误杀。
                Vector3 areaVec = Vector3::Zero();
                for (std::size_t fi = 1; fi + 1 < face3d.size(); ++fi) {
                    areaVec += (face3d[fi] - face3d[0]).cross(face3d[fi + 1] - face3d[0]);
                }
                if (0.5 * areaVec.norm() <= minFaceArea3d) {
                    continue;
                }
            } else if (polygonArea(face) <= minFaceArea) {
                continue;
            }
            if (polygonSelfIntersects(face)) {
                continue;
            }
            ParamPoint centroid{0.0, 0.0};
            for (const ParamPoint& point : face) {
                centroid.u += point.u;
                centroid.v += point.v;
            }
            centroid.u /= static_cast<double>(face.size());
            centroid.v /= static_cast<double>(face.size());
            if (!pointInPolygon(sourceBoundary, centroid)) {
                continue;
            }
            faces.push_back({std::move(face),
                             std::move(faceEdgeKeys),
                             std::move(faceVertexKeys),
                             std::move(faceSourceBoundaryEdges)});
        }
    }

    return faces;
}

std::vector<PlanarGraphFace> extractFacesFromPlanarGraph(
    const std::vector<ParamPoint>& sourceBoundary,
    const std::vector<PlanarGraphPolyline>& polylines,
    double targetSpacing) {
    if (sourceBoundary.size() < 3 || polylines.empty()) {
        return {};
    }

    std::vector<PlanarGraphPolyline> graphPolylines = polylines;
    const double endpointSnapTolerance = std::max(1.0e-6, 0.12 * std::max(targetSpacing, 1.0e-6));
    const double endpointSnapTolerance2 = endpointSnapTolerance * endpointSnapTolerance;
    for (PlanarGraphPolyline& polyline : graphPolylines) {
        if (polyline.closed || polyline.points.size() < 2) {
            continue;
        }
        double frontDistance2 = 0.0;
        const BoundaryHit frontHit =
            locateOnPolylineBoundary(sourceBoundary, polyline.points.front(), &frontDistance2);
        if (frontDistance2 <= endpointSnapTolerance2) {
            polyline.points.front() = frontHit.point;
        }
        double backDistance2 = 0.0;
        const BoundaryHit backHit =
            locateOnPolylineBoundary(sourceBoundary, polyline.points.back(), &backDistance2);
        if (backDistance2 <= endpointSnapTolerance2) {
            polyline.points.back() = backHit.point;
        }
    }

    struct SegmentRef {
        int polyline = 0;
        int segment = 0;
        ParamPoint a;
        ParamPoint b;
    };

    std::vector<SegmentRef> segments;
    std::vector<std::vector<PlanarGraphSegmentMark>> segmentMarks;
    for (std::size_t polylineIndex = 0; polylineIndex < graphPolylines.size(); ++polylineIndex) {
        const PlanarGraphPolyline& polyline = graphPolylines[polylineIndex];
        if (polyline.points.size() < 2) {
            continue;
        }
        const int edgeCount = static_cast<int>(polyline.closed ? polyline.points.size()
                                                               : polyline.points.size() - 1);
        for (int segmentIndex = 0; segmentIndex < edgeCount; ++segmentIndex) {
            const ParamPoint a = polyline.points[static_cast<std::size_t>(segmentIndex)];
            const ParamPoint b = polyline.points[static_cast<std::size_t>((segmentIndex + 1)
                                                                           % polyline.points.size())];
            if (distance2(a, b) <= 1.0e-16) {
                continue;
            }
            segments.push_back({static_cast<int>(polylineIndex), segmentIndex, a, b});
            segmentMarks.push_back({{0.0, a}, {1.0, b}});
        }
    }
    if (segments.empty()) {
        return {};
    }

    for (std::size_t i = 0; i < segments.size(); ++i) {
        for (std::size_t j = i + 1; j < segments.size(); ++j) {
            const SegmentRef& first = segments[i];
            const SegmentRef& second = segments[j];
            if (first.polyline == second.polyline
                && std::abs(first.segment - second.segment) <= 1) {
                continue;
            }
            double tFirst = 0.0;
            double tSecond = 0.0;
            ParamPoint intersection;
            if (!segmentIntersection(first.a,
                                     first.b,
                                     second.a,
                                     second.b,
                                     &tFirst,
                                     &tSecond,
                                     &intersection)) {
                continue;
            }
            segmentMarks[i].push_back({tFirst, intersection});
            segmentMarks[j].push_back({tSecond, intersection});
        }
    }

    std::vector<PlanarGraphNode> nodes;
    std::unordered_set<PlanarGraphEdgeKey, PlanarGraphEdgeKeyHash> edgeKeys;
    std::unordered_set<std::uint64_t> sourceGraphEdgeKeys;
    const double mergeTolerance = std::max(1.0e-7, 1.0e-4 * std::max(targetSpacing, 1.0e-6));
    for (std::size_t segmentIndex = 0; segmentIndex < segments.size(); ++segmentIndex) {
        std::vector<PlanarGraphSegmentMark>& marks = segmentMarks[segmentIndex];
        compactSegmentMarks(&marks);
        for (std::size_t markIndex = 0; markIndex + 1 < marks.size(); ++markIndex) {
            if (distance2(marks[markIndex].point, marks[markIndex + 1].point) <= 1.0e-14) {
                continue;
            }
            const int a = graphNodeIndex(&nodes, marks[markIndex].point, mergeTolerance);
            const int b = graphNodeIndex(&nodes, marks[markIndex + 1].point, mergeTolerance);
            addGraphEdge(&nodes, &edgeKeys, a, b);
            if (segments[segmentIndex].polyline == 0) {
                sourceGraphEdgeKeys.insert(undirectedGraphEdgeKey(a, b));
            }
        }
    }

    return walkPlanarGraphFaces(nodes, sourceGraphEdgeKeys, sourceBoundary);
}

// 网格排布：直接在真实三角网格上求所有曲线两两交点（重心坐标），节点 uv 用
// 角点 uv 的重心组合精确换回，避免 uv 平面内求交+lift 往返误差。曲线 [0,
// boundaryCurveCount) 为边界（闭合环），其后为裁剪线。复用 walkPlanarGraphFaces，
// 保证 edgeKeys/vertexKeys/sourceBoundaryEdge 语义与 uv 路径一致。
std::vector<PlanarGraphFace> extractFacesFromMeshArrangement(
    const MembraneMesh& mesh,
    const std::vector<MeshCurve>& curves,
    int boundaryCurveCount,
    const std::vector<ParamPoint>& sourceBoundary,
    double targetSpacing) {
    if (curves.size() < 2 || mesh.empty() || !mesh.hasUv() || sourceBoundary.size() < 3) {
        return {};
    }
    std::vector<PlanarGraphNode> nodes;
    std::unordered_set<PlanarGraphEdgeKey, PlanarGraphEdgeKeyHash> edgeKeys;
    std::unordered_set<std::uint64_t> sourceGraphEdgeKeys;
    std::vector<Vector3> nodePos3d;
    const double tol3d = std::max(1.0e-9, 1.0e-6 * mesh.scale());
    const double tol3d2 = tol3d * tol3d;
    const auto nodeIndexFor = [&](const MeshSurfacePoint& point) -> int {
        const Vector3 pos = mesh.positionPl(point);
        for (std::size_t i = 0; i < nodePos3d.size(); ++i) {
            if ((nodePos3d[i] - pos).squaredNorm() <= tol3d2) {
                return static_cast<int>(i);
            }
        }
        double u = 0.0;
        double v = 0.0;
        mesh.uvOf(point, &u, &v);
        PlanarGraphNode newNode;
        newNode.point = ParamPoint{u, v};
        newNode.pos3d = pos;
        nodes.push_back(std::move(newNode));
        nodePos3d.push_back(pos);
        return static_cast<int>(nodes.size() - 1);
    };

    (void)targetSpacing;
    struct Station {
        double param = 0.0; // 沿曲线的节点序号（含交点的小数位）
        int node = -1;
    };
    // 基点：曲线的全部网格节点（保留完整拓扑，交点连接才准确）。降密留到面提取
    // 之后按需做，避免在这里改拓扑误伤可用面（曾把张拉膜 4 面打成 2 面）。
    std::vector<std::vector<Station>> stations(curves.size());
    for (std::size_t c = 0; c < curves.size(); ++c) {
        for (std::size_t k = 0; k < curves[c].nodes.size(); ++k) {
            stations[c].push_back({static_cast<double>(k), nodeIndexFor(curves[c].nodes[k])});
        }
    }
    // 交点：原始曲线两两求交（精确），按节点序号参数插入。
    for (std::size_t i = 0; i < curves.size(); ++i) {
        for (std::size_t j = i + 1; j < curves.size(); ++j) {
            const std::vector<CurveCrossing> crossings = mesh.intersectCurves(curves[i], curves[j]);
            for (const CurveCrossing& crossing : crossings) {
                const int node = nodeIndexFor(crossing.at);
                stations[i].push_back({crossing.paramA, node});
                stations[j].push_back({crossing.paramB, node});
            }
        }
    }
    for (std::size_t c = 0; c < curves.size(); ++c) {
        std::vector<Station>& station = stations[c];
        std::sort(station.begin(), station.end(),
                  [](const Station& a, const Station& b) { return a.param < b.param; });
        int prev = -1;
        for (const Station& s : station) {
            if (s.node == prev) {
                continue;
            }
            if (prev >= 0) {
                addGraphEdge(&nodes, &edgeKeys, prev, s.node);
                if (static_cast<int>(c) < boundaryCurveCount) {
                    sourceGraphEdgeKeys.insert(undirectedGraphEdgeKey(prev, s.node));
                }
            }
            prev = s.node;
        }
    }
    const double minFaceArea3d = 0.001 * mesh.totalArea3d();
    return walkPlanarGraphFaces(nodes, sourceGraphEdgeKeys, sourceBoundary, minFaceArea3d);
}

double bandViolation(const ParamPoint& point,
                     const ParamCurve* lower,
                     const ParamCurve* upper,
                     double tolerance) {
    double violation = 0.0;
    if (lower != nullptr) {
        violation = std::max(violation, lower->vAt(point.u) - point.v - tolerance);
    }
    if (upper != nullptr) {
        violation = std::max(violation, point.v - upper->vAt(point.u) - tolerance);
    }
    return std::max(0.0, violation);
}

double bandArcCost(const FittedSurface& surface,
                   const std::vector<ParamPoint>& chain,
                   const ParamCurve* lower,
                   const ParamCurve* upper) {
    if (chain.empty()) {
        return std::numeric_limits<double>::max();
    }
    if (chain.size() == 1) {
        return 1.0e3 * bandViolation(chain.front(), lower, upper, 1.0e-5);
    }

    double cost = 0.0;
    for (std::size_t idx = 1; idx < chain.size(); ++idx) {
        const ParamPoint& a = chain[idx - 1];
        const ParamPoint& b = chain[idx];
        const ParamPoint midpoint{0.5 * (a.u + b.u), 0.5 * (a.v + b.v)};
        const double length = surfaceSegmentLength(surface, a, b, 4);
        const double violation =
            (bandViolation(a, lower, upper, 1.0e-5)
             + 4.0 * bandViolation(midpoint, lower, upper, 1.0e-5)
             + bandViolation(b, lower, upper, 1.0e-5)) / 6.0;
        cost += length * (1.0 + 40.0 * violation);
    }
    return cost;
}

std::vector<ParamPoint> chooseBoundaryArc(const FittedSurface& surface,
                                          const std::vector<ParamPoint>& boundary,
                                          const ParamPoint& from,
                                          const ParamPoint& to,
                                          const ParamCurve* lower,
                                          const ParamCurve* upper) {
    const BoundaryHit start = locateOnBoundary(boundary, from);
    const BoundaryHit end = locateOnBoundary(boundary, to);
    std::vector<ParamPoint> forward = boundaryChain(boundary, start, end, true);
    std::vector<ParamPoint> backward = boundaryChain(boundary, start, end, false);
    return bandArcCost(surface, forward, lower, upper) <= bandArcCost(surface, backward, lower, upper)
               ? compactPolyline(std::move(forward))
               : compactPolyline(std::move(backward));
}

KeyedBoundaryCurve boundaryChainForward(const SourceBoundary& boundary,
                                        const BoundaryHit& start,
                                        const BoundaryHit& end) {
    KeyedBoundaryCurve chain;
    if (boundary.points.empty()) {
        return chain;
    }
    chain.points.push_back(start.point);
    chain.vertexKeys.push_back(start.t <= 1.0e-8 && start.edgeIndex >= 0
                                   && static_cast<std::size_t>(start.edgeIndex) < boundary.vertexKeys.size()
                               ? boundary.vertexKeys[static_cast<std::size_t>(start.edgeIndex)]
                               : 0);

    const int n = static_cast<int>(boundary.points.size());
    if (start.edgeIndex == end.edgeIndex && end.t >= start.t - 1.0e-9) {
        chain.points.push_back(end.point);
        chain.vertexKeys.push_back(end.t >= 1.0 - 1.0e-8 && end.edgeIndex >= 0
                                       && static_cast<std::size_t>((end.edgeIndex + 1) % n) < boundary.vertexKeys.size()
                                   ? boundary.vertexKeys[static_cast<std::size_t>((end.edgeIndex + 1) % n)]
                                   : 0);
        chain.edgeKeys.push_back(start.edgeIndex >= 0
                                     && static_cast<std::size_t>(start.edgeIndex) < boundary.edgeKeys.size()
                                 ? boundary.edgeKeys[static_cast<std::size_t>(start.edgeIndex)]
                                 : 0);
        return chain;
    }

    int edge = start.edgeIndex;
    for (int guard = 0; guard <= n + 2; ++guard) {
        const int vertexIndex = (edge + 1) % n;
        chain.edgeKeys.push_back(edge >= 0 && static_cast<std::size_t>(edge) < boundary.edgeKeys.size()
                                     ? boundary.edgeKeys[static_cast<std::size_t>(edge)]
                                     : 0);
        chain.points.push_back(boundary.points[static_cast<std::size_t>(vertexIndex)]);
        chain.vertexKeys.push_back(static_cast<std::size_t>(vertexIndex) < boundary.vertexKeys.size()
                                       ? boundary.vertexKeys[static_cast<std::size_t>(vertexIndex)]
                                       : 0);
        edge = (edge + 1) % n;
        if (edge == end.edgeIndex) {
            chain.edgeKeys.push_back(edge >= 0 && static_cast<std::size_t>(edge) < boundary.edgeKeys.size()
                                         ? boundary.edgeKeys[static_cast<std::size_t>(edge)]
                                         : 0);
            chain.points.push_back(end.point);
            chain.vertexKeys.push_back(end.t >= 1.0 - 1.0e-8
                                           && static_cast<std::size_t>((end.edgeIndex + 1) % n)
                                                  < boundary.vertexKeys.size()
                                       ? boundary.vertexKeys[static_cast<std::size_t>((end.edgeIndex + 1) % n)]
                                       : 0);
            break;
        }
    }
    return chain;
}

KeyedBoundaryCurve compactKeyedBoundaryCurve(KeyedBoundaryCurve curve, double tolerance = 1.0e-8) {
    KeyedBoundaryCurve compacted;
    compacted.points.reserve(curve.points.size());
    compacted.vertexKeys.reserve(curve.vertexKeys.size());
    compacted.edgeKeys.reserve(curve.edgeKeys.size());
    const double tolerance2 = tolerance * tolerance;
    for (std::size_t idx = 0; idx < curve.points.size(); ++idx) {
        if (!compacted.points.empty() && distance2(compacted.points.back(), curve.points[idx]) <= tolerance2) {
            if (!compacted.vertexKeys.empty()
                && compacted.vertexKeys.back() == 0
                && idx < curve.vertexKeys.size()) {
                compacted.vertexKeys.back() = curve.vertexKeys[idx];
            }
            continue;
        }
        if (!compacted.points.empty()) {
            compacted.edgeKeys.push_back(idx > 0 && idx - 1 < curve.edgeKeys.size() ? curve.edgeKeys[idx - 1] : 0);
        }
        compacted.points.push_back(curve.points[idx]);
        compacted.vertexKeys.push_back(idx < curve.vertexKeys.size() ? curve.vertexKeys[idx] : 0);
    }
    return compacted;
}

KeyedBoundaryCurve boundaryChain(const SourceBoundary& boundary,
                                 const BoundaryHit& start,
                                 const BoundaryHit& end,
                                 bool forward) {
    KeyedBoundaryCurve chain = forward
                                   ? boundaryChainForward(boundary, start, end)
                                   : boundaryChainForward(boundary, end, start);
    if (!forward) {
        std::reverse(chain.points.begin(), chain.points.end());
        std::reverse(chain.vertexKeys.begin(), chain.vertexKeys.end());
        std::reverse(chain.edgeKeys.begin(), chain.edgeKeys.end());
    }
    return compactKeyedBoundaryCurve(std::move(chain));
}

KeyedBoundaryCurve chooseBoundaryArc(const FittedSurface& surface,
                                     const SourceBoundary& boundary,
                                     const ParamPoint& from,
                                     const ParamPoint& to,
                                     const ParamCurve* lower,
                                     const ParamCurve* upper) {
    const BoundaryHit start = locateOnBoundary(boundary.points, from);
    const BoundaryHit end = locateOnBoundary(boundary.points, to);
    KeyedBoundaryCurve forward = boundaryChain(boundary, start, end, true);
    KeyedBoundaryCurve backward = boundaryChain(boundary, start, end, false);
    const double forwardCost = bandArcCost(surface, forward.points, lower, upper);
    const double backwardCost = bandArcCost(surface, backward.points, lower, upper);
    return forwardCost <= backwardCost
               ? std::move(forward)
               : std::move(backward);
}

// 真测地线求解：把割线离散成 uv 折线（端点固定），内部节点在 (u,v) 全自由度
// 上用带回退线搜索的投影梯度下降最小化三维弦长总和，并周期性按弧长重采样保
// 持节点均匀。收敛后的折线是离散测地线（局部最短路径）；v 始终钳制在
// [minV, maxV] 内，与旧实现的域约束一致。
ParamCurve makeGeodesicCutCurve(const FittedSurface& surface,
                                const ParamPoint& start,
                                const ParamPoint& end,
                                double minV,
                                double maxV) {
    constexpr int kSamples = 65;

    // 优先用 Kirsanov MMP 在源膜网格上求精确测地线（多面体曲面上的全局
    // 最短路径，参数无关、必在膜域内）；源网格不可用或求解失败时退回
    // 下面的离散松弛求解（拟合面是光滑二次面，松弛法在其上表现良好）。
    if (surface.sourceGrid && !surface.sourceGrid->empty()) {
        std::vector<ParamPoint> meshPath;
        if (surface.sourceGrid->geodesicPath(start, end, &meshPath) && meshPath.size() >= 2) {
            ParamCurve curve = resampleCurveByCount(surface, meshPath, kSamples - 1);
            if (curve.points.size() >= 2) {
                curve.points.front() = start;
                curve.points.back() = end;
                return curve;
            }
        }
    }

    std::vector<ParamPoint> points;
    points.reserve(kSamples);
    for (int idx = 0; idx < kSamples; ++idx) {
        const double t = static_cast<double>(idx) / static_cast<double>(kSamples - 1);
        ParamPoint point = lerp(start, end, t);
        point.v = std::clamp(point.v, minV, maxV);
        points.push_back(point);
    }
    points.front() = start;
    points.back() = end;

    const auto chordLength = [&surface](const std::vector<ParamPoint>& polyline) {
        double length = 0.0;
        Vector3 previous = surface.point(polyline.front().u, polyline.front().v);
        for (std::size_t idx = 1; idx < polyline.size(); ++idx) {
            const Vector3 current = surface.point(polyline[idx].u, polyline[idx].v);
            length += (current - previous).norm();
            previous = current;
        }
        return length;
    };

    std::vector<Vector3> positions(points.size());
    const auto refreshPositions = [&]() {
        for (std::size_t idx = 0; idx < points.size(); ++idx) {
            positions[idx] = surface.point(points[idx].u, points[idx].v);
        }
    };
    refreshPositions();

    const double uvScale = std::max({std::abs(end.u - start.u),
                                     std::abs(end.v - start.v),
                                     maxV - minV,
                                     1.0e-3});
    const double fdStep = 1.0e-5 * uvScale;
    const double initialLength = chordLength(points);

    // 膜域约束：源网格覆盖范围就是膜域。测地线在边界外凸处会想抄域外近路，
    // 出域点被 lift 钳位到网格边缘后，3D 割线就贴边折叠出褶皱；这里禁止
    // 域内点迈出域外（初始就在域外的点不受限，便于其回到域内）。
    const auto insideDomain = [&surface](double u, double v) {
        return !surface.sourceGrid
               || surface.sourceGrid->empty()
               || surface.sourceGrid->contains(u, v);
    };

    // Gauss–Seidel + 逐点 2×2 牛顿：最小化链式 Dirichlet 能量 Σ|ΔX|²。其
    // 极小点满足二阶差分与曲面法向平行（离散测地线条件），且弦长自动均匀
    // 化，无需中途重采样；该能量在局部严格凸，收敛远快于直接最小化总长。
    constexpr int kMaxSweeps = 240;
    // 源网格抬升的曲面是 C0 分片线性的，面片边缘处的点会有微小抖动，
    // 阈值放得太紧会永远跑满迭代。
    const double moveTolerance = 1.0e-7 * uvScale;
    int sweepsUsed = 0;
    for (int sweep = 0; sweep < kMaxSweeps; ++sweep) {
        sweepsUsed = sweep + 1;
        double maxMove = 0.0;
        for (std::size_t idx = 1; idx + 1 < points.size(); ++idx) {
            const Vector3& prev = positions[idx - 1];
            const Vector3& next = positions[idx + 1];
            const auto energyAt = [&](double u, double v) {
                const Vector3 x = surface.point(u, v);
                return (x - prev).squaredNorm() + (next - x).squaredNorm();
            };
            const double u0 = points[idx].u;
            const double v0 = points[idx].v;
            const double e0 = energyAt(u0, v0);
            const double eUp = energyAt(u0 + fdStep, v0);
            const double eUm = energyAt(u0 - fdStep, v0);
            const double eVp = energyAt(u0, v0 + fdStep);
            const double eVm = energyAt(u0, v0 - fdStep);
            const double gradU = (eUp - eUm) / (2.0 * fdStep);
            const double gradV = (eVp - eVm) / (2.0 * fdStep);
            const double gradNorm = std::sqrt(gradU * gradU + gradV * gradV);
            if (gradNorm <= 1.0e-14) {
                continue;
            }
            const double hUU = (eUp - 2.0 * e0 + eUm) / (fdStep * fdStep);
            const double hVV = (eVp - 2.0 * e0 + eVm) / (fdStep * fdStep);
            const double hUV = (energyAt(u0 + fdStep, v0 + fdStep)
                                - energyAt(u0 + fdStep, v0 - fdStep)
                                - energyAt(u0 - fdStep, v0 + fdStep)
                                + energyAt(u0 - fdStep, v0 - fdStep))
                               / (4.0 * fdStep * fdStep);
            const double det = hUU * hVV - hUV * hUV;
            double stepU = 0.0;
            double stepV = 0.0;
            if (hUU > 0.0 && det > 1.0e-12 * std::abs(hUU * hVV)) {
                stepU = -(hVV * gradU - hUV * gradV) / det;
                stepV = -(hUU * gradV - hUV * gradU) / det;
            } else {
                const double fallback = 0.05 * uvScale / gradNorm;
                stepU = -fallback * gradU;
                stepV = -fallback * gradV;
            }
            // 限制单步位移，配合能量下降回退保证稳定。
            const double stepNorm = std::sqrt(stepU * stepU + stepV * stepV);
            const double stepCap = 0.10 * uvScale;
            if (stepNorm > stepCap) {
                stepU *= stepCap / stepNorm;
                stepV *= stepCap / stepNorm;
            }
            const bool startedInside = insideDomain(u0, v0);
            double scale = 1.0;
            for (int trial = 0; trial < 6; ++trial) {
                const double newU = u0 + scale * stepU;
                const double newV = std::clamp(v0 + scale * stepV, minV, maxV);
                if ((!startedInside || insideDomain(newU, newV)) && energyAt(newU, newV) < e0) {
                    points[idx].u = newU;
                    points[idx].v = newV;
                    positions[idx] = surface.point(newU, newV);
                    const double moveU = newU - u0;
                    const double moveV = newV - v0;
                    maxMove = std::max(maxMove, std::sqrt(moveU * moveU + moveV * moveV));
                    break;
                }
                scale *= 0.5;
            }
        }
        if (maxMove <= moveTolerance) {
            break;
        }
    }
    const double length = chordLength(points);

    ParamCurve curve = resampleCurveByCount(surface, points, kSamples - 1);
    if (curve.points.size() < 2) {
        curve.points = points;
    }
    curve.points.front() = start;
    curve.points.back() = end;

    return curve;
}

ParamCurve makeGeodesicBandCurve(const FittedSurface& surface,
                                 const std::vector<ParamPoint>& boundary,
                                 double nominalV,
                                 double minV,
                                 double maxV) {
    const auto [leftHit, rightHit] = spanHitsAtV(boundary, nominalV);
    const ParamPoint start = leftHit.point.u <= rightHit.point.u ? leftHit.point : rightHit.point;
    const ParamPoint end = leftHit.point.u <= rightHit.point.u ? rightHit.point : leftHit.point;
    return makeGeodesicCutCurve(surface, start, end, minV, maxV);
}

ParamCurve makePlanarCutCurve(const std::vector<ParamPoint>& boundary,
                              double nominalV) {
    const auto [leftHit, rightHit] = spanHitsAtV(boundary, nominalV);
    const ParamPoint start = leftHit.point.u <= rightHit.point.u ? leftHit.point : rightHit.point;
    const ParamPoint end = leftHit.point.u <= rightHit.point.u ? rightHit.point : leftHit.point;

    constexpr int kSamples = 65;
    ParamCurve curve;
    curve.points.reserve(kSamples);
    for (int idx = 0; idx < kSamples; ++idx) {
        const double t = static_cast<double>(idx) / static_cast<double>(kSamples - 1);
        curve.points.push_back(lerp(start, end, t));
    }
    curve.points.front() = start;
    curve.points.back() = end;
    return curve;
}

ParamCurve makeCutCurve(const FittedSurface& surface,
                        const std::vector<ParamPoint>& boundary,
                        double nominalV,
                        double minV,
                        double maxV,
                        MembraneCuttingLineMode lineMode) {
    if (lineMode == MembraneCuttingLineMode::Planar) {
        return makePlanarCutCurve(boundary, nominalV);
    }
    return makeGeodesicBandCurve(surface, boundary, nominalV, minV, maxV);
}

ParamCurve makeManualCutCurve(const FittedSurface& surface,
                              const ParamPoint& start,
                              const ParamPoint& end,
                              double minV,
                              double maxV,
                              MembraneCuttingLineMode lineMode) {
    constexpr int kSamples = 65;
    if (lineMode == MembraneCuttingLineMode::Planar) {
        ParamCurve curve;
        curve.points.reserve(kSamples);
        for (int idx = 0; idx < kSamples; ++idx) {
            const double t = static_cast<double>(idx) / static_cast<double>(kSamples - 1);
            curve.points.push_back(lerp(start, end, t));
        }
        curve.points.front() = start;
        curve.points.back() = end;
        return curve;
    }

    return makeGeodesicCutCurve(surface, start, end, minV, maxV);
}

void uvBounds(const std::vector<ParamPoint>& points,
              double* minU,
              double* maxU,
              double* minV,
              double* maxV) {
    double u0 = std::numeric_limits<double>::max();
    double u1 = -std::numeric_limits<double>::max();
    double v0 = std::numeric_limits<double>::max();
    double v1 = -std::numeric_limits<double>::max();
    for (const ParamPoint& point : points) {
        u0 = std::min(u0, point.u);
        u1 = std::max(u1, point.u);
        v0 = std::min(v0, point.v);
        v1 = std::max(v1, point.v);
    }
    if (minU != nullptr) {
        *minU = u0;
    }
    if (maxU != nullptr) {
        *maxU = u1;
    }
    if (minV != nullptr) {
        *minV = v0;
    }
    if (maxV != nullptr) {
        *maxV = v1;
    }
}

std::vector<int> sourceIdsForBand(const SourceData& source, double bandMin, double bandMax, bool lastBand) {
    std::vector<int> ids;
    for (const SourceTriangle& triangle : source.triangles) {
        const double centroidV = (triangle.uv[0].v + triangle.uv[1].v + triangle.uv[2].v) / 3.0;
        const bool inside = lastBand
                                ? centroidV >= bandMin - 1.0e-7 && centroidV <= bandMax + 1.0e-7
                                : centroidV >= bandMin - 1.0e-7 && centroidV < bandMax + 1.0e-7;
        if (inside) {
            ids.push_back(triangle.elementId);
        }
    }
    return sortedUnique(std::move(ids));
}

Vector3 sourceBoundaryDisplayPoint(const SourceData& source,
                                   const SourceBoundary& boundary,
                                   const ParamPoint& point,
                                   const FittedSurface& fallbackSurface) {
    if (boundary.points.size() < 2 || boundary.subnodeIds.size() != boundary.points.size()) {
        return fallbackSurface.point(point.u, point.v);
    }

    const BoundaryHit hit = locateOnPolylineBoundary(boundary.points, point);
    const std::size_t edgeIndex = hit.edgeIndex >= 0 ? static_cast<std::size_t>(hit.edgeIndex) : 0;
    if (edgeIndex >= boundary.subnodeIds.size()) {
        return fallbackSurface.point(point.u, point.v);
    }

    const int aId = boundary.subnodeIds[edgeIndex];
    const int bId = boundary.subnodeIds[(edgeIndex + 1) % boundary.subnodeIds.size()];
    const auto aIt = source.xyzBySubnode.find(aId);
    const auto bIt = source.xyzBySubnode.find(bId);
    if (aIt == source.xyzBySubnode.end() || bIt == source.xyzBySubnode.end()) {
        return fallbackSurface.point(point.u, point.v);
    }
    return aIt->second + (bIt->second - aIt->second) * std::clamp(hit.t, 0.0, 1.0);
}

std::vector<MembraneCuttingControlPoint> sampledBoundaryControls(const FittedSurface& surface,
                                                                 const std::vector<ParamPoint>& boundary,
                                                                 int requestedCount,
                                                                 const SourceData* source = nullptr,
                                                                 const SourceBoundary* sourceBoundary = nullptr) {
    Q_UNUSED(requestedCount);

    std::vector<MembraneCuttingControlPoint> controls;
    controls.reserve(boundary.size());
    int nextPointId = 1;
    for (std::size_t index = 0; index < boundary.size(); ++index) {
        const ParamPoint& point = boundary[index];
        MembraneCuttingControlPoint control;
        control.id = nextPointId++;
        control.label = QStringLiteral("B%1").arg(control.id, 3, 10, QLatin1Char('0'));
        control.onBoundary = true;
        control.ownerLineId = 0;
        control.u = point.u;
        control.v = point.v;
        if (source != nullptr
            && sourceBoundary != nullptr
            && index < sourceBoundary->subnodeIds.size()) {
            const auto xyzIt = source->xyzBySubnode.find(sourceBoundary->subnodeIds[index]);
            control.xyz = xyzIt != source->xyzBySubnode.end()
                              ? xyzIt->second
                              : sourceBoundaryDisplayPoint(*source, *sourceBoundary, point, surface);
        } else {
            control.xyz = surface.point(point.u, point.v);
        }
        controls.push_back(std::move(control));
    }
    return controls;
}

std::vector<MembraneCuttingControlPoint> sampledBoundaryControls(const FittedSurface& surface,
                                                                 const SourceBoundaries& boundaries,
                                                                 int requestedCount,
                                                                 const SourceData* source = nullptr) {
    Q_UNUSED(requestedCount);

    std::size_t total = 0;
    for (const SourceBoundary& loop : boundaries.loops) {
        total += loop.points.size();
    }

    std::vector<MembraneCuttingControlPoint> controls;
    controls.reserve(total);
    int nextPointId = 1;
    for (const SourceBoundary& loop : boundaries.loops) {
        for (std::size_t index = 0; index < loop.points.size(); ++index) {
            const ParamPoint& point = loop.points[index];
            MembraneCuttingControlPoint control;
            control.id = nextPointId++;
            control.label = QStringLiteral("B%1").arg(control.id, 3, 10, QLatin1Char('0'));
            control.onBoundary = true;
            control.ownerLineId = 0;
            control.u = point.u;
            control.v = point.v;
            if (source != nullptr && index < loop.subnodeIds.size()) {
                const auto xyzIt = source->xyzBySubnode.find(loop.subnodeIds[index]);
                control.xyz = xyzIt != source->xyzBySubnode.end()
                                  ? xyzIt->second
                                  : sourceBoundaryDisplayPoint(*source, loop, point, surface);
            } else {
                control.xyz = surface.point(point.u, point.v);
            }
            controls.push_back(std::move(control));
        }
    }
    return controls;
}

// 种子端点解析：显式 uv 种子直接取坐标；点 id 种子查 pointById（边界控制点
// 加已生成线上的锚点）。两种种子可在同一列表混用。
bool resolveManualSeedEndpoints(const std::unordered_map<int, ParamPoint>& pointById,
                                const MembraneCuttingManualLineSeed& seed,
                                ParamPoint* startOut,
                                ParamPoint* endOut) {
    if (startOut == nullptr || endOut == nullptr) {
        return false;
    }
    if (seed.hasUv) {
        *startOut = ParamPoint{seed.startU, seed.startV};
        *endOut = ParamPoint{seed.endU, seed.endV};
        return distance2(*startOut, *endOut) > 1.0e-16;
    }
    const auto startIt = pointById.find(seed.startPointId);
    const auto endIt = pointById.find(seed.endPointId);
    if (startIt == pointById.end()
        || endIt == pointById.end()
        || seed.startPointId == seed.endPointId) {
        return false;
    }
    *startOut = startIt->second;
    *endOut = endIt->second;
    return true;
}

// 把 (a,b) 所在的无穷直线与边界多边形求交，取包含原线段中点的那段弦作为新
// 端点；平移/旋转后用它保证裁剪线始终横贯膜面。交点不足时保持原端点不动。
bool clipChordToBoundary(const std::vector<ParamPoint>& boundary,
                         ParamPoint* a,
                         ParamPoint* b) {
    if (a == nullptr || b == nullptr || boundary.size() < 3) {
        return false;
    }
    const double dirU = b->u - a->u;
    const double dirV = b->v - a->v;
    const double dirLength2 = dirU * dirU + dirV * dirV;
    if (!(dirLength2 > 1.0e-16)) {
        return false;
    }

    std::vector<double> stations;
    stations.reserve(8);
    for (std::size_t idx = 0; idx < boundary.size(); ++idx) {
        const ParamPoint& p = boundary[idx];
        const ParamPoint& q = boundary[(idx + 1) % boundary.size()];
        const double edgeU = q.u - p.u;
        const double edgeV = q.v - p.v;
        const double denom = dirU * edgeV - dirV * edgeU;
        if (std::abs(denom) <= 1.0e-14) {
            continue;
        }
        const double relU = p.u - a->u;
        const double relV = p.v - a->v;
        const double t = (relU * edgeV - relV * edgeU) / denom;
        const double s = (relU * dirV - relV * dirU) / denom;
        if (s >= -1.0e-9 && s <= 1.0 + 1.0e-9) {
            stations.push_back(t);
        }
    }
    if (stations.size() < 2) {
        return false;
    }
    std::sort(stations.begin(), stations.end());

    // 原线段中点在 t=0.5；取夹住它的相邻交点对，落在边界外时取最近的弦。
    constexpr double kMidStation = 0.5;
    double bestLo = stations.front();
    double bestHi = stations.back();
    bool found = false;
    for (std::size_t idx = 0; idx + 1 < stations.size(); ++idx) {
        if (stations[idx] <= kMidStation && kMidStation <= stations[idx + 1]) {
            bestLo = stations[idx];
            bestHi = stations[idx + 1];
            found = true;
            break;
        }
    }
    if (!found) {
        double bestDistance = std::numeric_limits<double>::max();
        for (std::size_t idx = 0; idx + 1 < stations.size(); ++idx) {
            const double mid = 0.5 * (stations[idx] + stations[idx + 1]);
            const double distance = std::abs(mid - kMidStation);
            if (distance < bestDistance) {
                bestDistance = distance;
                bestLo = stations[idx];
                bestHi = stations[idx + 1];
            }
        }
    }
    if (!(bestHi - bestLo > 1.0e-9)) {
        return false;
    }
    const ParamPoint origin = *a;
    a->u = origin.u + bestLo * dirU;
    a->v = origin.v + bestLo * dirV;
    b->u = origin.u + bestHi * dirU;
    b->v = origin.v + bestHi * dirV;
    return true;
}

std::vector<ParamCurve> manualCutRowsFromSeeds(const FittedSurface& surface,
                                               const std::vector<ParamPoint>& boundary,
                                               const MembraneCuttingInteractiveOptions& options,
                                               const std::vector<MembraneCuttingControlPoint>* boundaryControlsIn = nullptr) {
    if (options.manualLines.empty()) {
        return {};
    }
    double minU = 0.0;
    double maxU = 0.0;
    double minV = 0.0;
    double maxV = 0.0;
    uvBounds(boundary, &minU, &maxU, &minV, &maxV);

    const std::vector<MembraneCuttingControlPoint> fallbackBoundaryControls =
        boundaryControlsIn == nullptr
            ? sampledBoundaryControls(surface, boundary, options.boundaryPointCount)
            : std::vector<MembraneCuttingControlPoint>{};
    const std::vector<MembraneCuttingControlPoint>& boundaryControls =
        boundaryControlsIn != nullptr ? *boundaryControlsIn : fallbackBoundaryControls;
    std::unordered_map<int, ParamPoint> pointById;
    pointById.reserve(boundaryControls.size());
    for (const MembraneCuttingControlPoint& point : boundaryControls) {
        pointById.emplace(point.id, ParamPoint{point.u, point.v});
    }
    int nextPointId = static_cast<int>(boundaryControls.size()) + 1;

    std::vector<ParamCurve> rows;
    rows.reserve(options.manualLines.size());
    for (const MembraneCuttingManualLineSeed& seed : options.manualLines) {
        ParamPoint seedStart;
        ParamPoint seedEnd;
        if (!resolveManualSeedEndpoints(pointById, seed, &seedStart, &seedEnd)) {
            continue;
        }
        ParamCurve curve = makeManualCutCurve(surface,
                                              seedStart,
                                              seedEnd,
                                              minV,
                                              maxV,
                                              seed.lineMode);
        curve = resampleCurveByCount(surface,
                                     std::move(curve.points),
                                     std::clamp(options.linePointCount, 2, 240));
        curve.startOnBoundary = seed.startOnBoundary; // 端点意图（重采样会重置，需复位）
        curve.endOnBoundary = seed.endOnBoundary;
        curve.lineMode = seed.lineMode; // 逐种子线型，生成时按它而非全局
        orientCurveLeftToRight(&curve);
        if (curve.points.size() >= 2) {
            for (const ParamPoint& point : curve.points) {
                pointById.emplace(nextPointId++, point);
            }
            rows.push_back(std::move(curve));
        }
    }

    std::sort(rows.begin(), rows.end(), [](const ParamCurve& a, const ParamCurve& b) {
        return averageV(a) < averageV(b);
    });
    rows.erase(std::unique(rows.begin(),
                           rows.end(),
                           [](const ParamCurve& a, const ParamCurve& b) {
                               if (a.points.empty() || b.points.empty()) {
                                   return false;
                               }
                               return distance2(a.points.front(), b.points.front()) <= 1.0e-8
                                      && distance2(a.points.back(), b.points.back()) <= 1.0e-8;
                           }),
               rows.end());
    return rows;
}

std::vector<ParamCurve> manualCutCurvesInInputOrder(const FittedSurface& surface,
                                                    const std::vector<ParamPoint>& boundary,
                                                    const MembraneCuttingInteractiveOptions& options,
                                                    const std::vector<MembraneCuttingControlPoint>* boundaryControlsIn = nullptr) {
    if (options.manualLines.empty()) {
        return {};
    }

    double minU = 0.0;
    double maxU = 0.0;
    double minV = 0.0;
    double maxV = 0.0;
    uvBounds(boundary, &minU, &maxU, &minV, &maxV);

    const std::vector<MembraneCuttingControlPoint> fallbackBoundaryControls =
        boundaryControlsIn == nullptr
            ? sampledBoundaryControls(surface, boundary, options.boundaryPointCount)
            : std::vector<MembraneCuttingControlPoint>{};
    const std::vector<MembraneCuttingControlPoint>& boundaryControls =
        boundaryControlsIn != nullptr ? *boundaryControlsIn : fallbackBoundaryControls;
    std::unordered_map<int, ParamPoint> pointById;
    pointById.reserve(boundaryControls.size()
                      + options.manualLines.size()
                            * static_cast<std::size_t>(std::max(2, options.linePointCount)));
    for (const MembraneCuttingControlPoint& point : boundaryControls) {
        pointById.emplace(point.id, ParamPoint{point.u, point.v});
    }
    int nextPointId = static_cast<int>(boundaryControls.size()) + 1;

    // 端点可直接解析的种子先并行生成曲线（测地线逐条独立）；依赖前面线上控制点
    // 的 T 形分支在下面按原顺序生成。
    const auto makeSeedCurve = [&](const ParamPoint& start, const ParamPoint& end,
                                   MembraneCuttingLineMode lineMode) {
        ParamCurve curve = makeManualCutCurve(surface, start, end, minV, maxV, lineMode);
        return resampleCurveByCount(surface,
                                    std::move(curve.points),
                                    std::clamp(options.linePointCount, 2, 240));
    };
    std::vector<char> precomputed(options.manualLines.size(), 0);
    std::vector<ParamCurve> precomputedCurves(options.manualLines.size());
    {
        std::vector<std::size_t> jobs;
        std::vector<std::pair<ParamPoint, ParamPoint>> jobEndpoints;
        for (std::size_t seedIndex = 0; seedIndex < options.manualLines.size(); ++seedIndex) {
            ParamPoint start;
            ParamPoint end;
            if (resolveManualSeedEndpoints(pointById, options.manualLines[seedIndex], &start, &end)) {
                jobs.push_back(seedIndex);
                jobEndpoints.push_back({start, end});
            }
        }
        parallelFor(jobs.size(), [&](std::size_t job) {
            const std::size_t seedIndex = jobs[job];
            precomputedCurves[seedIndex] = makeSeedCurve(jobEndpoints[job].first,
                                                         jobEndpoints[job].second,
                                                         options.manualLines[seedIndex].lineMode);
            precomputed[seedIndex] = 1;
        });
    }

    std::vector<ParamCurve> curves;
    curves.reserve(options.manualLines.size());
    for (std::size_t seedIndex = 0; seedIndex < options.manualLines.size(); ++seedIndex) {
        const MembraneCuttingManualLineSeed& seed = options.manualLines[seedIndex];
        ParamPoint seedStart;
        ParamPoint seedEnd;
        if (!resolveManualSeedEndpoints(pointById, seed, &seedStart, &seedEnd)) {
            continue;
        }

        ParamCurve curve = precomputed[seedIndex] != 0 ? std::move(precomputedCurves[seedIndex])
                                                       : makeSeedCurve(seedStart, seedEnd, seed.lineMode);
        if (curve.points.size() < 2) {
            continue;
        }
        curve.startOnBoundary = seed.startOnBoundary; // 端点意图（重采样会重置，需复位）
        curve.endOnBoundary = seed.endOnBoundary;
        curve.lineMode = seed.lineMode; // 逐种子线型，生成时按它而非全局
        for (const ParamPoint& point : curve.points) {
            pointById.emplace(nextPointId++, point);
        }
        curves.push_back(std::move(curve));
    }
    return curves;
}

std::vector<PanelDraft> makeManualNetworkPanelDrafts(const SourceData& source,
                                                     const FittedSurface& surface,
                                                     const std::vector<ParamPoint>& boundary,
                                                     const MembraneCuttingPatternOptions& patternOptions,
                                                     const MembraneCuttingInteractiveOptions& interactiveOptions,
                                                     const std::vector<MembraneCuttingControlPoint>* boundaryControlsIn,
                                                     std::vector<double>* offsetsOut,
                                                     std::vector<ParamCurve>* rowsOut,
                                                     double* targetSpacingOut,
                                                     QString* topologyNoteOut) {
    std::vector<ParamCurve> cutCurves =
        manualCutCurvesInInputOrder(surface, boundary, interactiveOptions, boundaryControlsIn);
    if (cutCurves.empty()) {
        if (topologyNoteOut != nullptr) {
            *topologyNoteOut = QStringLiteral("manual_network_failed:no_cut_curves");
        }
        return {};
    }

    double minU = 0.0;
    double maxU = 0.0;
    double minV = 0.0;
    double maxV = 0.0;
    uvBounds(boundary, &minU, &maxU, &minV, &maxV);
    const double vSpan = std::max(maxV - minV, 1.0e-6);
    const double nominalWidth =
        patternOptions.stripWidth > 1.0e-6
            ? patternOptions.stripWidth
            : vSpan / static_cast<double>(cutCurves.size() + 1);
    const double targetSpacing = resolveTargetSpacing(patternOptions, nominalWidth);

    auto makeDraftsFromPolygons = [&](std::vector<std::vector<ParamPoint>> polygons,
                                      std::vector<double>* offsets) {
        std::sort(polygons.begin(), polygons.end(), [](const std::vector<ParamPoint>& a,
                                                       const std::vector<ParamPoint>& b) {
            const double av = std::accumulate(a.begin(), a.end(), 0.0, [](double sum, const ParamPoint& point) {
                return sum + point.v;
            }) / std::max<std::size_t>(1, a.size());
            const double bv = std::accumulate(b.begin(), b.end(), 0.0, [](double sum, const ParamPoint& point) {
                return sum + point.v;
            }) / std::max<std::size_t>(1, b.size());
            if (std::abs(av - bv) > 1.0e-8) {
                return av < bv;
            }
            const double au = std::accumulate(a.begin(), a.end(), 0.0, [](double sum, const ParamPoint& point) {
                return sum + point.u;
            }) / std::max<std::size_t>(1, a.size());
            const double bu = std::accumulate(b.begin(), b.end(), 0.0, [](double sum, const ParamPoint& point) {
                return sum + point.u;
            }) / std::max<std::size_t>(1, b.size());
            return au < bu;
        });

        std::vector<PanelDraft> drafts;
        drafts.reserve(polygons.size());
        if (offsets != nullptr) {
            offsets->clear();
            offsets->reserve(polygons.size() + 2);
            offsets->push_back(minV);
        }
        for (std::size_t idx = 0; idx < polygons.size(); ++idx) {
            std::vector<ParamPoint> polygon = compactPolygon(std::move(polygons[idx]));
            if (polygon.size() < 3 || std::abs(polygonArea(polygon)) <= 1.0e-10) {
                continue;
            }
            if (polygonArea(polygon) < 0.0) {
                std::reverse(polygon.begin(), polygon.end());
            }
            if (polygonSelfIntersects(polygon)) {
                continue;
            }

            double panelMinV = std::numeric_limits<double>::max();
            double panelMaxV = std::numeric_limits<double>::lowest();
            for (const ParamPoint& point : polygon) {
                panelMinV = std::min(panelMinV, point.v);
                panelMaxV = std::max(panelMaxV, point.v);
            }

            PanelDraft draft;
            draft.index = static_cast<int>(drafts.size()) + 1;
            draft.bandMin = std::isfinite(panelMinV) ? panelMinV : minV;
            draft.bandMax = std::isfinite(panelMaxV) ? panelMaxV : maxV;
            draft.boundaryOverride = std::move(polygon);
            draft.sourceElementIds = sourceIdsForPolygon(source, draft.boundaryOverride);
            if (offsets != nullptr) {
                offsets->push_back(0.5 * (draft.bandMin + draft.bandMax));
            }
            drafts.push_back(std::move(draft));
        }
        if (offsets != nullptr) {
            offsets->push_back(maxV);
        }
        return drafts;
    };

    auto makeDraftsFromGraphFaces = [&](std::vector<PlanarGraphFace> faces,
                                        std::vector<double>* offsets,
                                        bool forceBoundaryTriangulation = false) {
        std::sort(faces.begin(), faces.end(), [](const PlanarGraphFace& a,
                                                 const PlanarGraphFace& b) {
            const double av = std::accumulate(a.points.begin(), a.points.end(), 0.0, [](double sum, const ParamPoint& point) {
                return sum + point.v;
            }) / std::max<std::size_t>(1, a.points.size());
            const double bv = std::accumulate(b.points.begin(), b.points.end(), 0.0, [](double sum, const ParamPoint& point) {
                return sum + point.v;
            }) / std::max<std::size_t>(1, b.points.size());
            if (std::abs(av - bv) > 1.0e-8) {
                return av < bv;
            }
            const double au = std::accumulate(a.points.begin(), a.points.end(), 0.0, [](double sum, const ParamPoint& point) {
                return sum + point.u;
            }) / std::max<std::size_t>(1, a.points.size());
            const double bu = std::accumulate(b.points.begin(), b.points.end(), 0.0, [](double sum, const ParamPoint& point) {
                return sum + point.u;
            }) / std::max<std::size_t>(1, b.points.size());
            return au < bu;
        });

        std::vector<PanelDraft> drafts;
        drafts.reserve(faces.size());
        if (offsets != nullptr) {
            offsets->clear();
            offsets->reserve(faces.size() + 2);
            offsets->push_back(minV);
        }
        for (PlanarGraphFace& face : faces) {
            std::vector<ParamPoint> polygon = std::move(face.points);
            std::vector<std::uint64_t> edgeKeys = std::move(face.edgeKeys);
            std::vector<std::uint64_t> vertexKeys = std::move(face.vertexKeys);
            std::vector<unsigned char> sourceBoundaryEdges = std::move(face.sourceBoundaryEdges);
            if (polygon.size() < 3
                || polygon.size() != edgeKeys.size()
                || (!sourceBoundaryEdges.empty() && polygon.size() != sourceBoundaryEdges.size())
                || (!vertexKeys.empty() && polygon.size() != vertexKeys.size())) {
                continue;
            }
            if (std::abs(polygonArea(polygon)) <= 1.0e-10 || polygonSelfIntersects(polygon)) {
                continue;
            }
            if (polygonArea(polygon) < 0.0) {
                std::reverse(polygon.begin(), polygon.end());
                reversePolygonKeys(&vertexKeys, &edgeKeys, &sourceBoundaryEdges);
            }

            double panelMinV = std::numeric_limits<double>::max();
            double panelMaxV = std::numeric_limits<double>::lowest();
            for (const ParamPoint& point : polygon) {
                panelMinV = std::min(panelMinV, point.v);
                panelMaxV = std::max(panelMaxV, point.v);
            }

            PanelDraft draft;
            draft.index = static_cast<int>(drafts.size()) + 1;
            draft.bandMin = std::isfinite(panelMinV) ? panelMinV : minV;
            draft.bandMax = std::isfinite(panelMaxV) ? panelMaxV : maxV;
            draft.boundaryOverride = std::move(polygon);
            draft.boundaryEdgeKeys = std::move(edgeKeys);
            draft.boundaryVertexKeys = std::move(vertexKeys);
            draft.boundarySourceBoundaryEdges = std::move(sourceBoundaryEdges);
            draft.forceBoundaryTriangulation = forceBoundaryTriangulation;
            draft.sourceElementIds = sourceIdsForPolygon(source, draft.boundaryOverride);
            if (offsets != nullptr) {
                offsets->push_back(0.5 * (draft.bandMin + draft.bandMax));
            }
            drafts.push_back(std::move(draft));
        }
        if (offsets != nullptr) {
            offsets->push_back(maxV);
        }
        return drafts;
    };

    const std::vector<ParamPoint> graphBoundary =
        resampleClosedPolygonBySpacing(surface, boundary, targetSpacing);
    std::vector<PlanarGraphPolyline> graphPolylines;
    graphPolylines.push_back({graphBoundary, true});
    std::vector<ParamCurve> graphAcceptedCurves;
    graphAcceptedCurves.reserve(cutCurves.size());
    std::vector<int> graphPieceCounts(cutCurves.size(), 0);
    for (std::size_t curveIndex = 0; curveIndex < cutCurves.size(); ++curveIndex) {
        const ParamCurve& curve = cutCurves[curveIndex];
        // 自定义裁剪线不做判内裁剪：整条线直接进平面图，避免贴边/采样误差
        // 把线杀掉。只裁首尾伸出边界的尾巴（trimCurveTailsToPolygon），其余
        // 界外部分由 extractFacesFromPlanarGraph 的面级过滤（质心判内、最小
        // 面积、自交）兜底。
        ParamCurve piece =
            resampleCurveBySpacingPreserveCorners(surface, curve.points, std::max(targetSpacing, 1.0e-6));
        piece.points = compactPolyline(std::move(piece.points));
        if (piece.points.size() < 2) {
            continue;
        }
        piece = trimCurveTailsToPolygon(graphBoundary, std::move(piece));
        piece.points = compactPolyline(std::move(piece.points));
        if (piece.points.size() < 2) {
            continue;
        }
        // 端点意图随原始裁剪线（重采样/裁尾会重置，需复位）——否则 T 形分支线端点
        // 的「终止在另一条线上」意图丢失，引擎按边界端点处理就被拉通到边界。
        piece.startOnBoundary = curve.startOnBoundary;
        piece.endOnBoundary = curve.endOnBoundary;
        piece.lineMode = curve.lineMode;
        graphPolylines.push_back({piece.points, false});
        graphAcceptedCurves.push_back(std::move(piece));
        ++graphPieceCounts[curveIndex];
    }
    auto graphUsageNote = [&]() {
        QStringList unused;
        for (std::size_t idx = 0; idx < graphPieceCounts.size(); ++idx) {
            if (graphPieceCounts[idx] <= 0) {
                unused.push_back(QString::number(static_cast<int>(idx) + 1));
            }
        }
        return QStringLiteral(" input=%1 resolved=%2 graph_pieces=%3 graph_curves_with_pieces=%4 graph_unused=[%5]")
            .arg(interactiveOptions.manualLines.size())
            .arg(cutCurves.size())
            .arg(graphAcceptedCurves.size())
            .arg(graphPieceCounts.size() - static_cast<std::size_t>(unused.size()))
            .arg(unused.join(QLatin1Char(',')));
    };
    // 优先在真实三角网格上求排布（重心坐标求交，无 uv 往返误差）；仅全测地线
    // 模式启用，构建失败或面数不足时回退到下面的 uv 平面排布。faces 的键语义
    // 与 uv 路径共享（walkPlanarGraphFaces），不影响回代。
    std::vector<PlanarGraphFace> meshGraphFaces;
    bool meshArrangementUsed = false;
    {
        bool allGeodesic = !interactiveOptions.manualLines.empty();
        for (const auto& seed : interactiveOptions.manualLines) {
            if (seed.lineMode != MembraneCuttingLineMode::Geodesic) {
                allGeodesic = false;
                break;
            }
        }
        if (allGeodesic && surface.sourceGrid && !surface.sourceGrid->empty()
            && !graphAcceptedCurves.empty()) {
            MembraneMeshBuildInput meshInput;
            MembraneMesh arrangementMesh;
            std::string meshError;
            if (surface.sourceGrid->exportArrangementMesh(&meshInput)
                && arrangementMesh.build(std::move(meshInput), &meshError)
                && arrangementMesh.hasUv()) {
                std::vector<MeshCurve> meshCurves;
                for (const std::vector<int>& loop : arrangementMesh.boundaryLoops()) {
                    MeshCurve boundaryCurve = arrangementMesh.closedBoundaryCurve(loop);
                    if (boundaryCurve.nodes.size() >= 4) {
                        meshCurves.push_back(std::move(boundaryCurve));
                    }
                }
                const int boundaryCurveCount = static_cast<int>(meshCurves.size());
                bool cutsOk = boundaryCurveCount > 0;
                for (std::size_t curveIndex = 0; cutsOk && curveIndex < cutCurves.size(); ++curveIndex) {
                    if (graphPieceCounts[curveIndex] <= 0) {
                        continue;
                    }
                    const ParamCurve& full = cutCurves[curveIndex];
                    MeshCurve cutMesh;
                    if (full.points.size() < 2
                        || !surface.sourceGrid->geodesicPathMesh(full.points.front(),
                                                                 full.points.back(), &cutMesh)
                        || cutMesh.nodes.size() < 2) {
                        cutsOk = false;
                        break;
                    }
                    meshCurves.push_back(std::move(cutMesh));
                }
                if (cutsOk && static_cast<int>(meshCurves.size()) > boundaryCurveCount) {
                    meshGraphFaces = extractFacesFromMeshArrangement(
                        arrangementMesh, meshCurves, boundaryCurveCount, graphBoundary, targetSpacing);
                    if (meshGraphFaces.size() >= 2) {
                        meshArrangementUsed = true;
                    }
                }
            }
        }
    }

    const int graphPolylineCount = static_cast<int>(graphPolylines.size());
    if (graphPolylines.size() > 1) {
        std::vector<PlanarGraphFace> graphFaces =
            meshArrangementUsed
                ? std::move(meshGraphFaces)
                : extractFacesFromPlanarGraph(graphBoundary, graphPolylines, targetSpacing);
        const int rawGraphFaceCount = static_cast<int>(graphFaces.size());
        std::vector<std::vector<ParamPoint>> graphFacePolygons;
        graphFacePolygons.reserve(graphFaces.size());
        for (const PlanarGraphFace& face : graphFaces) {
            graphFacePolygons.push_back(face.points);
        }
        const QString rawGraphRiskSummary =
            polygonsMesherRiskSummary(graphFacePolygons, targetSpacing);
        const bool allowGraphFaces = graphAcceptedCurves.size() <= 1
                                     || !polygonsHaveMesherRisk(graphFacePolygons, targetSpacing);
        if (allowGraphFaces) {
            std::vector<double> graphOffsets;
            std::vector<PanelDraft> graphDrafts = makeDraftsFromGraphFaces(std::move(graphFaces), &graphOffsets);
            if (graphDrafts.size() >= 2) {
                if (offsetsOut != nullptr) {
                    *offsetsOut = std::move(graphOffsets);
                }
                if (rowsOut != nullptr) {
                    *rowsOut = std::move(graphAcceptedCurves);
                }
                if (targetSpacingOut != nullptr) {
                    *targetSpacingOut = targetSpacing;
                }
                if (topologyNoteOut != nullptr) {
                    *topologyNoteOut =
                        QStringLiteral("manual_planar_graph faces=%1 drafts=%2 arrangement=%3%4")
                            .arg(rawGraphFaceCount)
                            .arg(graphDrafts.size())
                            .arg(meshArrangementUsed ? QStringLiteral("mesh") : QStringLiteral("uv"))
                            .arg(graphUsageNote());
                }
                return graphDrafts;
            }
        } else {
            std::vector<PlanarGraphFace> sharedSimplifiedFaces =
                simplifyGraphFacesPreservingSharedEdges(graphFaces, targetSpacing);
            const int sharedSimplifiedFaceCount = static_cast<int>(sharedSimplifiedFaces.size());
            int sharedRiskyDraftCount = -1;
            std::vector<std::vector<ParamPoint>> sharedSimplifiedPolygons;
            sharedSimplifiedPolygons.reserve(sharedSimplifiedFaces.size());
            for (const PlanarGraphFace& face : sharedSimplifiedFaces) {
                sharedSimplifiedPolygons.push_back(face.points);
            }
            const std::size_t sharedMaxVertexCount = maxPolygonVertexCount(sharedSimplifiedPolygons);
            const QString sharedGraphRiskSummary =
                polygonsMesherRiskSummary(sharedSimplifiedPolygons, targetSpacing);
            if (!polygonsHaveMesherRisk(sharedSimplifiedPolygons, targetSpacing)) {
                std::vector<double> graphOffsets;
                std::vector<PanelDraft> graphDrafts =
                    makeDraftsFromGraphFaces(std::move(sharedSimplifiedFaces), &graphOffsets);
                if (graphDrafts.size() >= 2) {
                    if (offsetsOut != nullptr) {
                        *offsetsOut = std::move(graphOffsets);
                    }
                    if (rowsOut != nullptr) {
                        *rowsOut = std::move(graphAcceptedCurves);
                    }
                    if (targetSpacingOut != nullptr) {
                        *targetSpacingOut = targetSpacing;
                    }
                    if (topologyNoteOut != nullptr) {
                        *topologyNoteOut =
                            QStringLiteral("manual_planar_graph_shared_simplified faces=%1 drafts=%2%3")
                                .arg(sharedSimplifiedFaceCount)
                                .arg(graphDrafts.size())
                                .arg(graphUsageNote());
                    }
                    return graphDrafts;
                }
            }
            constexpr std::size_t kMaxRiskyGraphFaceVertices = 2400;
            if (!sharedSimplifiedFaces.empty()
                && sharedMaxVertexCount <= kMaxRiskyGraphFaceVertices) {
                std::vector<double> graphOffsets;
                std::vector<PanelDraft> graphDrafts =
                    makeDraftsFromGraphFaces(std::move(sharedSimplifiedFaces), &graphOffsets, true);
                sharedRiskyDraftCount = static_cast<int>(graphDrafts.size());
                if (graphDrafts.size() >= 2) {
                    if (offsetsOut != nullptr) {
                        *offsetsOut = std::move(graphOffsets);
                    }
                    if (rowsOut != nullptr) {
                        *rowsOut = std::move(graphAcceptedCurves);
                    }
                    if (targetSpacingOut != nullptr) {
                        *targetSpacingOut = targetSpacing;
                    }
                    if (topologyNoteOut != nullptr) {
                        *topologyNoteOut =
                            QStringLiteral("manual_planar_graph_shared_simplified_risky faces=%1 drafts=%2%3")
                                .arg(sharedSimplifiedFaceCount)
                                .arg(graphDrafts.size())
                                .arg(graphUsageNote());
                    }
                    return graphDrafts;
                }
            }

            std::vector<std::vector<ParamPoint>> simplifiedGraphFaces =
                simplifyGraphFacesForMeshing(std::move(graphFacePolygons), targetSpacing);
            const int simplifiedGraphFaceCount = static_cast<int>(simplifiedGraphFaces.size());
            const std::size_t simplifiedMaxVertexCount = maxPolygonVertexCount(simplifiedGraphFaces);
            const QString simplifiedGraphRiskSummary =
                polygonsMesherRiskSummary(simplifiedGraphFaces, targetSpacing);
            if (!polygonsHaveMesherRisk(simplifiedGraphFaces, targetSpacing)) {
                std::vector<double> graphOffsets;
                std::vector<PanelDraft> graphDrafts =
                    makeDraftsFromPolygons(std::move(simplifiedGraphFaces), &graphOffsets);
                if (graphDrafts.size() >= 2) {
                    if (offsetsOut != nullptr) {
                        *offsetsOut = std::move(graphOffsets);
                    }
                    if (rowsOut != nullptr) {
                        *rowsOut = std::move(graphAcceptedCurves);
                    }
                    if (targetSpacingOut != nullptr) {
                        *targetSpacingOut = targetSpacing;
                    }
                    if (topologyNoteOut != nullptr) {
                        *topologyNoteOut =
                            QStringLiteral("manual_planar_graph_simplified faces=%1 drafts=%2%3")
                                .arg(simplifiedGraphFaceCount)
                                .arg(graphDrafts.size())
                                .arg(graphUsageNote());
                    }
                    return graphDrafts;
                }
            }
            if (topologyNoteOut != nullptr) {
                *topologyNoteOut =
                    QStringLiteral("manual_network_failed:risky_graph_faces polylines=%1 raw_faces=%2 shared_faces=%3 shared_max_vertices=%4 shared_risky_drafts=%5 simplified_faces=%6 simplified_max_vertices=%7 raw_risk=\"%8\" shared_risk=\"%9\" simplified_risk=\"%10\"%11")
                        .arg(graphPolylineCount)
                        .arg(rawGraphFaceCount)
                        .arg(sharedSimplifiedFaceCount)
                        .arg(sharedMaxVertexCount)
                        .arg(sharedRiskyDraftCount)
                        .arg(simplifiedGraphFaceCount)
                        .arg(simplifiedMaxVertexCount)
                        .arg(rawGraphRiskSummary)
                        .arg(sharedGraphRiskSummary)
                        .arg(simplifiedGraphRiskSummary)
                        .arg(graphUsageNote());
            }
        }
        if (rawGraphFaceCount <= 0 && topologyNoteOut != nullptr) {
            *topologyNoteOut =
                QStringLiteral("manual_network_failed:no_graph_faces polylines=%1 raw_faces=%2%3")
                    .arg(graphPolylineCount)
                    .arg(rawGraphFaceCount)
                    .arg(graphUsageNote());
        }
    } else if (topologyNoteOut != nullptr) {
        *topologyNoteOut =
            QStringLiteral("manual_network_failed:no_graph_pieces polylines=%1%2")
                .arg(graphPolylineCount)
                .arg(graphUsageNote());
    }
    const QString graphAttemptNote = topologyNoteOut != nullptr ? *topologyNoteOut : QString();

    std::vector<std::vector<ParamPoint>> polygons;
    polygons.push_back(graphBoundary);

    std::vector<ParamCurve> acceptedCurves;
    std::vector<int> acceptedCurveIndices;
    acceptedCurves.reserve(cutCurves.size());
    for (std::size_t curveIndex = 0; curveIndex < cutCurves.size(); ++curveIndex) {
        const ParamCurve& curve = cutCurves[curveIndex];
        const std::size_t polygonCountBeforeCurve = polygons.size();
        for (std::size_t polygonIndex = 0; polygonIndex < polygonCountBeforeCurve; ++polygonIndex) {
            if (polygonIndex >= polygons.size()) {
                continue;
            }
            const std::vector<ParamCurve> localPieces =
                curvePiecesInsidePolygon(surface, polygons[polygonIndex], curve, targetSpacing);
            for (const ParamCurve& localPiece : localPieces) {
                std::array<std::vector<ParamPoint>, 2> pieces;
                if (!splitPolygonByCurve(surface, polygons[polygonIndex], localPiece, targetSpacing, &pieces)) {
                    continue;
                }
                polygons[polygonIndex] = std::move(pieces[0]);
                polygons.push_back(std::move(pieces[1]));
                ParamCurve acceptedPiece = localPiece;
                acceptedPiece.startOnBoundary = curve.startOnBoundary; // 端点意图随原线
                acceptedPiece.endOnBoundary = curve.endOnBoundary;
                acceptedPiece.lineMode = curve.lineMode;
                acceptedCurves.push_back(std::move(acceptedPiece));
                acceptedCurveIndices.push_back(static_cast<int>(curveIndex) + 1);
                break;
            }
        }
    }

    if (polygons.size() < 2) {
        if (topologyNoteOut != nullptr && topologyNoteOut->isEmpty()) {
            *topologyNoteOut = QStringLiteral("manual_network_failed:recursive_split_single_polygon");
        }
        return {};
    }

    std::vector<double> offsets;
    std::vector<PanelDraft> drafts = makeDraftsFromPolygons(std::move(polygons), &offsets);

    if (drafts.empty()) {
        if (topologyNoteOut != nullptr && topologyNoteOut->isEmpty()) {
            *topologyNoteOut = QStringLiteral("manual_network_failed:recursive_split_empty_drafts");
        }
        return {};
    }
    if (offsetsOut != nullptr) {
        *offsetsOut = std::move(offsets);
    }
    const std::size_t acceptedCurveCount = acceptedCurves.size();
    if (rowsOut != nullptr) {
        *rowsOut = std::move(acceptedCurves);
    }
    if (targetSpacingOut != nullptr) {
        *targetSpacingOut = targetSpacing;
    }
    if (topologyNoteOut != nullptr) {
        QStringList acceptedIndexStrings;
        acceptedIndexStrings.reserve(static_cast<qsizetype>(acceptedCurveIndices.size()));
        for (int index : acceptedCurveIndices) {
            acceptedIndexStrings.push_back(QString::number(index));
        }
        *topologyNoteOut =
            QStringLiteral("manual_recursive_split_fallback input=%1 resolved=%2 accepted=%3 accepted_indices=[%4] graph_attempt=\"%5\"")
                .arg(interactiveOptions.manualLines.size())
                .arg(cutCurves.size())
                .arg(acceptedCurveCount)
                .arg(acceptedIndexStrings.join(QLatin1Char(',')))
                .arg(graphAttemptNote);
    }
    return drafts;
}

std::vector<PanelDraft> makePanelDrafts(const SourceData& source,
                                        const FittedSurface& surface,
                                        const SourceBoundary& sourceBoundary,
                                        const MembraneCuttingPatternOptions& options,
                                        std::vector<double>* offsetsOut,
                                        std::vector<ParamCurve>* rowsOut,
                                        double* targetSpacingOut,
                                        int* sourceBoundaryStructuralEdgesOut = nullptr,
                                        int* sourceBoundaryAnchorsOut = nullptr) {
    const std::vector<ParamPoint>& boundary = sourceBoundary.points;
    double minU = 0.0;
    double maxU = 0.0;
    double minV = 0.0;
    double maxV = 0.0;
    uvBounds(boundary, &minU, &maxU, &minV, &maxV);
    const double vSpan = std::max(maxV - minV, 1.0e-6);
    const double requestedWidth = options.stripWidth > 1.0e-6 ? options.stripWidth : vSpan;
    const int bandCount = std::max(1, static_cast<int>(std::ceil(vSpan / requestedWidth)));
    const double bandWidth = vSpan / static_cast<double>(bandCount);
    const double targetSpacing = resolveTargetSpacing(options, requestedWidth);
    if (sourceBoundaryStructuralEdgesOut != nullptr) {
        *sourceBoundaryStructuralEdgesOut =
            static_cast<int>(std::count_if(sourceBoundary.edgeKeys.begin(),
                                           sourceBoundary.edgeKeys.end(),
                                           [](std::uint64_t key) {
                                               return key != 0;
                                           }));
    }
    if (sourceBoundaryAnchorsOut != nullptr) {
        *sourceBoundaryAnchorsOut =
            static_cast<int>(std::count_if(sourceBoundary.vertexKeys.begin(),
                                           sourceBoundary.vertexKeys.end(),
                                           [](std::uint64_t key) {
                                               return key != 0;
                                           }));
    }

    std::vector<double> offsets(static_cast<std::size_t>(bandCount) + 1);
    for (int idx = 0; idx <= bandCount; ++idx) {
        offsets[static_cast<std::size_t>(idx)] = minV + bandWidth * static_cast<double>(idx);
    }
    offsets.front() = minV;
    offsets.back() = maxV;

    std::vector<ParamCurve> rows(static_cast<std::size_t>(bandCount) + 1);
    if (bandCount == 1) {
        ParamCurve whole;
        whole.points = boundary;
        rows.front() = whole;
        rows.back() = whole;
    } else {
        for (int idx = 1; idx < bandCount; ++idx) {
            rows[static_cast<std::size_t>(idx)] =
                makeCutCurve(surface,
                             boundary,
                             offsets[static_cast<std::size_t>(idx)],
                             minV,
                             maxV,
                             options.lineMode);
        }

        const ParamCurve& firstCut = rows[1];
        const ParamCurve& lastCut = rows[static_cast<std::size_t>(bandCount - 1)];
        ParamCurve bottom;
        bottom.points = chooseBoundaryArc(surface,
                                          sourceBoundary,
                                          firstCut.points.front(),
                                          firstCut.points.back(),
                                          nullptr,
                                          &firstCut).points;
        ParamCurve top;
        top.points = chooseBoundaryArc(surface,
                                       sourceBoundary,
                                       lastCut.points.front(),
                                       lastCut.points.back(),
                                       &lastCut,
                                       nullptr).points;
        rows.front() = bottom;
        rows.back() = top;
    }

    for (ParamCurve& row : rows) {
        row = resampleCurveBySpacingPreserveCorners(surface, row.points, targetSpacing);
        orientCurveLeftToRight(&row);
    }

    std::vector<PanelDraft> drafts;
    drafts.reserve(static_cast<std::size_t>(bandCount));
    for (int band = 0; band < bandCount; ++band) {
        PanelDraft draft;
        draft.index = band + 1;
        draft.bandMin = offsets[static_cast<std::size_t>(band)];
        draft.bandMax = offsets[static_cast<std::size_t>(band + 1)];
        draft.lower = rows[static_cast<std::size_t>(band)];
        draft.upper = rows[static_cast<std::size_t>(band + 1)];
        draft.sourceElementIds = sourceIdsForBand(source, draft.bandMin, draft.bandMax, band + 1 == bandCount);

        const ParamCurve* lower = band == 0 ? nullptr : &draft.lower;
        const ParamCurve* upper = band + 1 == bandCount ? nullptr : &draft.upper;
        KeyedBoundaryCurve lowerBoundary;
        KeyedBoundaryCurve upperBoundary;
        KeyedBoundaryCurve leftBoundary;
        KeyedBoundaryCurve rightBoundary;
        if (band == 0 && draft.lower.points.size() >= 2) {
            lowerBoundary = chooseBoundaryArc(surface,
                                              sourceBoundary,
                                              draft.lower.points.front(),
                                              draft.lower.points.back(),
                                              nullptr,
                                              upper);
        }
        if (band + 1 == bandCount && draft.upper.points.size() >= 2) {
            upperBoundary = chooseBoundaryArc(surface,
                                              sourceBoundary,
                                              draft.upper.points.front(),
                                              draft.upper.points.back(),
                                              lower,
                                              nullptr);
        }
        if (!draft.lower.points.empty() && !draft.upper.points.empty()) {
            leftBoundary = chooseBoundaryArc(surface,
                                             sourceBoundary,
                                             draft.lower.points.front(),
                                             draft.upper.points.front(),
                                             lower,
                                             upper);
            rightBoundary = chooseBoundaryArc(surface,
                                              sourceBoundary,
                                              draft.lower.points.back(),
                                              draft.upper.points.back(),
                                              lower,
                                              upper);
            draft.left.points = leftBoundary.points;
            draft.right.points = rightBoundary.points;
        }
        if (draft.left.points.size() < 2) {
            draft.left.points = {draft.lower.points.front(), draft.upper.points.front()};
            leftBoundary = {};
        }
        if (draft.right.points.size() < 2) {
            draft.right.points = {draft.lower.points.back(), draft.upper.points.back()};
            rightBoundary = {};
        }
        draft.left = orientCurveEndpoints(std::move(draft.left),
                                          draft.lower.points.front(),
                                          draft.upper.points.front());
        draft.right = orientCurveEndpoints(std::move(draft.right),
                                           draft.lower.points.back(),
                                           draft.upper.points.back());
        draft.left = orientCurveEndpoints(
            resampleCurveBySpacingPreserveCorners(surface, draft.left.points, targetSpacing),
            draft.lower.points.front(),
            draft.upper.points.front());
        draft.right = orientCurveEndpoints(
            resampleCurveBySpacingPreserveCorners(surface, draft.right.points, targetSpacing),
            draft.lower.points.back(),
            draft.upper.points.back());
        if (bandCount == 1) {
            setDraftBoundaryOverride(&draft,
                                     boundary,
                                     sourceBoundary.edgeKeys,
                                     std::vector<unsigned char>(boundary.size(), 1),
                                     sourceBoundary.vertexKeys);
        } else {
            setStripDraftBoundaryOverride(&draft,
                                          band,
                                          bandCount,
                                          lowerBoundary.points.size() >= 2 ? &lowerBoundary : nullptr,
                                          upperBoundary.points.size() >= 2 ? &upperBoundary : nullptr,
                                          leftBoundary.points.size() >= 2 ? &leftBoundary : nullptr,
                                          rightBoundary.points.size() >= 2 ? &rightBoundary : nullptr);
        }
        drafts.push_back(std::move(draft));
    }

    if (offsetsOut != nullptr) {
        *offsetsOut = offsets;
    }
    if (rowsOut != nullptr) {
        for (ParamCurve& row : rows) {
            row.lineMode = options.lineMode; // 自动 strip 行用全局线型
        }
        // rows 首/末是膜外边界弧（band 上下边界），不是裁剪线 → 标记，继承切分时跳过。
        if (!rows.empty()) {
            rows.front().isMembraneBoundary = true;
            rows.back().isMembraneBoundary = true;
        }
        *rowsOut = rows;
    }
    if (targetSpacingOut != nullptr) {
        *targetSpacingOut = targetSpacing;
    }
    return drafts;
}

std::vector<PanelDraft> makeManualPanelDrafts(const SourceData& source,
                                              const FittedSurface& surface,
                                              const std::vector<ParamPoint>& boundary,
                                              const MembraneCuttingPatternOptions& patternOptions,
                                              const MembraneCuttingInteractiveOptions& interactiveOptions,
                                              const std::vector<MembraneCuttingControlPoint>* boundaryControlsIn,
                                              std::vector<double>* offsetsOut,
                                              std::vector<ParamCurve>* rowsOut,
                                              double* targetSpacingOut) {
    std::vector<ParamCurve> internalRows =
        manualCutRowsFromSeeds(surface, boundary, interactiveOptions, boundaryControlsIn);
    if (internalRows.empty()) {
        return {};
    }

    double minU = 0.0;
    double maxU = 0.0;
    double minV = 0.0;
    double maxV = 0.0;
    uvBounds(boundary, &minU, &maxU, &minV, &maxV);
    const double vSpan = std::max(maxV - minV, 1.0e-6);
    const double nominalWidth =
        patternOptions.stripWidth > 1.0e-6
            ? patternOptions.stripWidth
            : vSpan / static_cast<double>(internalRows.size() + 1);
    const double targetSpacing = resolveTargetSpacing(patternOptions, nominalWidth);

    std::vector<ParamCurve> rows(internalRows.size() + 2);
    const ParamCurve& firstCut = internalRows.front();
    const ParamCurve& lastCut = internalRows.back();
    rows.front().points = chooseBoundaryArc(surface,
                                            boundary,
                                            firstCut.points.front(),
                                            firstCut.points.back(),
                                            nullptr,
                                            &firstCut);
    rows.back().points = chooseBoundaryArc(surface,
                                           boundary,
                                           lastCut.points.front(),
                                           lastCut.points.back(),
                                           &lastCut,
                                           nullptr);
    for (std::size_t idx = 0; idx < internalRows.size(); ++idx) {
        rows[idx + 1] = std::move(internalRows[idx]);
    }

    for (ParamCurve& row : rows) {
        row = resampleCurveBySpacingPreserveCorners(surface, row.points, targetSpacing);
        orientCurveLeftToRight(&row);
    }

    std::vector<double> offsets(rows.size(), 0.0);
    offsets.front() = minV;
    offsets.back() = maxV;
    for (std::size_t idx = 1; idx + 1 < rows.size(); ++idx) {
        offsets[idx] = averageV(rows[idx]);
    }

    std::vector<PanelDraft> drafts;
    drafts.reserve(rows.size() - 1);
    for (std::size_t band = 0; band + 1 < rows.size(); ++band) {
        PanelDraft draft;
        draft.index = static_cast<int>(band) + 1;
        draft.bandMin = offsets[band];
        draft.bandMax = offsets[band + 1];
        if (draft.bandMin > draft.bandMax) {
            std::swap(draft.bandMin, draft.bandMax);
        }
        draft.lower = rows[band];
        draft.upper = rows[band + 1];
        draft.sourceElementIds = sourceIdsForBand(source,
                                                  draft.bandMin,
                                                  draft.bandMax,
                                                  band + 2 == rows.size());

        const ParamCurve* lower = band == 0 ? nullptr : &draft.lower;
        const ParamCurve* upper = band + 2 == rows.size() ? nullptr : &draft.upper;
        if (!draft.lower.points.empty() && !draft.upper.points.empty()) {
            draft.left.points = chooseBoundaryArc(surface,
                                                  boundary,
                                                  draft.lower.points.front(),
                                                  draft.upper.points.front(),
                                                  lower,
                                                  upper);
            draft.right.points = chooseBoundaryArc(surface,
                                                   boundary,
                                                   draft.lower.points.back(),
                                                   draft.upper.points.back(),
                                                   lower,
                                                   upper);
        }
        if (draft.left.points.size() < 2) {
            draft.left.points = {draft.lower.points.front(), draft.upper.points.front()};
        }
        if (draft.right.points.size() < 2) {
            draft.right.points = {draft.lower.points.back(), draft.upper.points.back()};
        }
        draft.left = orientCurveEndpoints(
            resampleCurveBySpacingPreserveCorners(surface, draft.left.points, targetSpacing),
            draft.lower.points.front(),
            draft.upper.points.front());
        draft.right = orientCurveEndpoints(
            resampleCurveBySpacingPreserveCorners(surface, draft.right.points, targetSpacing),
            draft.lower.points.back(),
            draft.upper.points.back());
        setStripDraftBoundaryOverride(&draft,
                                      static_cast<int>(band),
                                      static_cast<int>(rows.size()) - 1);
        drafts.push_back(std::move(draft));
    }

    if (offsetsOut != nullptr) {
        *offsetsOut = std::move(offsets);
    }
    if (rowsOut != nullptr) {
        for (ParamCurve& row : rows) {
            row.lineMode = patternOptions.lineMode; // strip 回退行用全局线型
        }
        // rows 首/末是膜外边界弧，不是裁剪线 → 标记，继承切分时跳过。
        if (!rows.empty()) {
            rows.front().isMembraneBoundary = true;
            rows.back().isMembraneBoundary = true;
        }
        *rowsOut = std::move(rows);
    }
    if (targetSpacingOut != nullptr) {
        *targetSpacingOut = targetSpacing;
    }
    return drafts;
}

ParamPoint coonsPoint(const ParamPoint& lower,
                      const ParamPoint& upper,
                      const ParamPoint& left,
                      const ParamPoint& right,
                      const ParamPoint& lowerLeft,
                      const ParamPoint& lowerRight,
                      const ParamPoint& upperLeft,
                      const ParamPoint& upperRight,
                      double s,
                      double t) {
    ParamPoint p;
    p.u = (1.0 - s) * lower.u + s * upper.u
          + (1.0 - t) * left.u + t * right.u
          - ((1.0 - s) * (1.0 - t) * lowerLeft.u
             + (1.0 - s) * t * lowerRight.u
             + s * (1.0 - t) * upperLeft.u
             + s * t * upperRight.u);
    p.v = (1.0 - s) * lower.v + s * upper.v
          + (1.0 - t) * left.v + t * right.v
          - ((1.0 - s) * (1.0 - t) * lowerLeft.v
             + (1.0 - s) * t * lowerRight.v
             + s * (1.0 - t) * upperLeft.v
             + s * t * upperRight.v);
    return p;
}

std::vector<int> panelOutlineIndices(int rowCount, int columnCount) {
    std::vector<int> indices;
    for (int col = 0; col <= columnCount; ++col) {
        indices.push_back(col);
    }
    for (int row = 1; row <= rowCount; ++row) {
        indices.push_back(row * (columnCount + 1) + columnCount);
    }
    for (int col = columnCount - 1; col >= 0; --col) {
        indices.push_back(rowCount * (columnCount + 1) + col);
    }
    for (int row = rowCount - 1; row >= 1; --row) {
        indices.push_back(row * (columnCount + 1));
    }
    return indices;
}

void rebuildOutline(MembranePatternPanel* panel, const std::vector<int>& outlineIndices) {
    if (panel == nullptr) {
        return;
    }
    panel->outline.clear();
    panel->outline.reserve(outlineIndices.size());
    constexpr double duplicateTolerance = 1.0e-10;
    const auto samePoint = [duplicateTolerance](const MembranePatternVertex& a, const MembranePatternVertex& b) {
        return std::hypot(a.u - b.u, a.v - b.v) <= duplicateTolerance;
    };
    for (int index : outlineIndices) {
        if (index >= 0 && static_cast<std::size_t>(index) < panel->vertices.size()) {
            const MembranePatternVertex& vertex = panel->vertices[static_cast<std::size_t>(index)];
            if (!panel->outline.empty() && samePoint(panel->outline.back(), vertex)) {
                continue;
            }
            panel->outline.push_back(vertex);
        }
    }
    while (panel->outline.size() > 1 && samePoint(panel->outline.front(), panel->outline.back())) {
        panel->outline.pop_back();
    }
}

std::vector<ParamPoint> sampleBoundaryEdge(const FittedSurface& surface,
                                           const ParamPoint& a,
                                           const ParamPoint& b,
                                           double targetSpacing);
bool barycentric2d(const ParamPoint& p,
                   const std::array<ParamPoint, 3>& triangle,
                   std::array<double, 3>* weightsOut);
void initializePanelByPcaProjection(MembranePatternPanel* panel);
void initializePanelByTriangleUnfolding(MembranePatternPanel* panel);
void initializePanelByEdgeLengthFlattening(MembranePatternPanel* panel, int iterations = 80);
void initializePanelByTargetMetricFlattening(MembranePatternPanel* panel,
                                             const std::unordered_map<int, SourceTriangle>& sourceById,
                                             int iterations = 80);
void alignPanelRigidToReference(MembranePatternPanel* panel,
                                const std::vector<std::pair<double, double>>& reference);
void orientTrianglesToParamDomain(MembranePatternPanel* panel);
void updateMetrics(MembranePatternPanel* panel);

// rowToMeshCurve 的诊断，用于把被替换的裁剪线报告给用户。
struct RowCurveReport {
    // 端点间最短测地线抄近路，已改为沿两端点 uv 弦的分段测地线。
    bool geodesicShortcut = false;
    double shortcutDeviation = 0.0; // 原测地线偏离弦路径的最大距离（m）
    // 平面与膜面交出多段，取了离计划线最近的一段（不是最长的一段）。
    bool planarChainReselected = false;
};

std::vector<Vector3> meshCurvePositions(const MembraneMesh& mesh, const MeshCurve& curve) {
    std::vector<Vector3> points;
    points.reserve(curve.nodes.size());
    for (const MeshSurfacePoint& node : curve.nodes) {
        points.push_back(mesh.positionPl(node));
    }
    return points;
}

double polylineLength3d(const std::vector<Vector3>& points) {
    double length = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        length += (points[i] - points[i - 1]).norm();
    }
    return length;
}

double distanceToPolyline3d(const Vector3& point, const std::vector<Vector3>& polyline) {
    if (polyline.size() == 1) {
        return (point - polyline.front()).norm();
    }
    double best = std::numeric_limits<double>::max();
    for (std::size_t i = 1; i < polyline.size(); ++i) {
        const Vector3 segment = polyline[i] - polyline[i - 1];
        const double length2 = segment.squaredNorm();
        const double t =
            length2 > 0.0 ? std::clamp((point - polyline[i - 1]).dot(segment) / length2, 0.0, 1.0) : 0.0;
        best = std::min(best, (point - (polyline[i - 1] + segment * t)).norm());
    }
    return best;
}

// uv 点抬到真实网格上；落在网格覆盖范围外时退回拟合面。
Vector3 liftToMesh(const SourceUvGrid& grid, const FittedSurface& surface, const ParamPoint& point) {
    Vector3 xyz = Vector3::Zero();
    return grid.lift(point.u, point.v, &xyz) ? xyz : surface.point(point.u, point.v);
}

std::vector<ParamPoint> downsampleControls(const std::vector<ParamPoint>& points, int maxCount) {
    const int n = static_cast<int>(points.size());
    const int want = std::min(n, std::max(2, maxCount));
    std::vector<ParamPoint> controls;
    int lastIndex = -1;
    for (int i = 0; i < want; ++i) {
        const int index = want <= 1 ? 0
                                    : static_cast<int>(std::llround(static_cast<double>(i) * (n - 1)
                                                                    / static_cast<double>(want - 1)));
        if (index != lastIndex) {
            lastIndex = index;
            controls.push_back(points[static_cast<std::size_t>(index)]);
        }
    }
    return controls;
}

// 依次经过控制点的分段测地线。任一段求解失败返回空曲线——拼出带缺口的
// 折线会让切分跳过一截。
MeshCurve piecewiseGeodesicMeshCurve(const SourceUvGrid& grid, const std::vector<ParamPoint>& controls) {
    MeshCurve curve;
    for (std::size_t k = 0; k + 1 < controls.size(); ++k) {
        MeshCurve segment;
        if (!grid.geodesicPathMesh(controls[k], controls[k + 1], &segment) || segment.nodes.size() < 2) {
            return MeshCurve{};
        }
        if (!curve.nodes.empty()) {
            segment.nodes.erase(segment.nodes.begin());
        }
        curve.nodes.insert(curve.nodes.end(), segment.nodes.begin(), segment.nodes.end());
    }
    return curve;
}

// 端点测地线比两端点 uv 弦抬到网格上的路径短（低于该比例）、且偏离弦路径
// 超过给定上限（通常半个条宽：再远就穿进相邻条带）时，判为抄近路。
constexpr double kShortcutLengthRatio = 0.99;

// 把一条裁剪线（uv 行）按模式实现成网格上的 MeshCurve（纯 3D，供 cutMeshAlongCurves
// 切分）：测地线=端点间 MMP；平面=拟合平面×网格；自定义=途经控制点的分段测地线。
// uv 仅用于定位端点/控制点，不再作几何中间量。
MeshCurve rowToMeshCurve(const SourceUvGrid& grid,
                         const MembraneMesh& mesh,
                         const FittedSurface& surface,
                         const ParamCurve& row,
                         MembraneCuttingLineMode mode,
                         double maxDeviation = 0.0,
                         RowCurveReport* report = nullptr) {
    MeshCurve curve;
    if (row.points.size() < 2) {
        return curve;
    }
    if (mode == MembraneCuttingLineMode::Planar) {
        std::vector<Vector3> pts;
        pts.reserve(row.points.size());
        Vector3 centroid = Vector3::Zero();
        for (const ParamPoint& p : row.points) {
            const Vector3 x = surface.point(p.u, p.v);
            pts.push_back(x);
            centroid += x;
        }
        centroid /= static_cast<double>(pts.size());
        gt::math::Matrix3 cov = gt::math::Matrix3::Zero();
        for (const Vector3& x : pts) {
            const Vector3 d = x - centroid;
            cov += d * d.transpose();
        }
        Eigen::SelfAdjointEigenSolver<gt::math::Matrix3> solver(cov);
        if (solver.info() == Eigen::Success) {
            const Vector3 normal = solver.eigenvectors().col(0); // 最小特征值=平面法向
            std::vector<MeshCurve> chains;
            curve = mesh.curveFromPlane(centroid, normal, &chains);
            if (chains.size() > 1) {
                // 平面与膜面可能交出多段（马鞍、伞面），取离计划线最近的一段，
                // 而不是节点最多的一段。
                std::vector<Vector3> reference;
                for (const ParamPoint& p : downsampleControls(row.points, 17)) {
                    reference.push_back(liftToMesh(grid, surface, p));
                }
                std::size_t nearest = 0;
                std::size_t longest = 0;
                double nearestDistance = std::numeric_limits<double>::max();
                for (std::size_t c = 0; c < chains.size(); ++c) {
                    if (chains[c].nodes.size() > chains[longest].nodes.size()) {
                        longest = c;
                    }
                    if (chains[c].nodes.size() < 2) {
                        continue;
                    }
                    const std::vector<Vector3> chain = meshCurvePositions(mesh, chains[c]);
                    double sum = 0.0;
                    for (const Vector3& point : reference) {
                        sum += distanceToPolyline3d(point, chain);
                    }
                    if (sum < nearestDistance) {
                        nearestDistance = sum;
                        nearest = c;
                    }
                }
                curve = chains[nearest];
                if (report != nullptr && nearest != longest) {
                    report->planarChainReselected = true;
                }
            }
            if (curve.nodes.size() >= 2) {
                return curve;
            }
        }
        // 退化时落到端点测地线。
        curve = MeshCurve{};
        grid.geodesicPathMesh(row.points.front(), row.points.back(), &curve);
        curve.startOnBoundary = row.startOnBoundary;
        curve.endOnBoundary = row.endOnBoundary;
        return curve;
    }
    if (mode == MembraneCuttingLineMode::Custom) {
        // 控制点下采样（限 MMP 次数），分段测地线拼接。
        curve = piecewiseGeodesicMeshCurve(grid, downsampleControls(row.points, 8));
        curve.startOnBoundary = row.startOnBoundary;
        curve.endOnBoundary = row.endOnBoundary;
        return curve;
    }
    // Geodesic（默认）。
    grid.geodesicPathMesh(row.points.front(), row.points.back(), &curve);
    if (curve.nodes.size() >= 2 && maxDeviation > 0.0) {
        // 端点间无约束最短测地线可能抄近路——沿膜边或穿到别的条带上（例如半
        // 胶囊两端落地点之间，贴地走比翻过顶部近得多）。参照两端点 uv 直线弦
        // 抬到网格上的路径：测地线明显更短且远离它时，改为沿弦的分段测地线。
        // 弦出了膜域（开孔、凹边界）时不判——那时绕行是正当的。
        constexpr int kChordSamples = 33;
        std::vector<ParamPoint> chord;
        bool chordInside = true;
        for (int i = 0; i < kChordSamples; ++i) {
            const ParamPoint point = lerp(row.points.front(), row.points.back(),
                                          static_cast<double>(i) / (kChordSamples - 1));
            if (i > 0 && i + 1 < kChordSamples && !grid.contains(point.u, point.v)) {
                chordInside = false;
                break;
            }
            chord.push_back(point);
        }
        if (chordInside) {
            std::vector<Vector3> lifted;
            lifted.reserve(chord.size());
            for (const ParamPoint& point : chord) {
                lifted.push_back(liftToMesh(grid, surface, point));
            }
            const double chordLength = polylineLength3d(lifted);
            const std::vector<Vector3> geodesicPoints = meshCurvePositions(mesh, curve);
            const double geodesicLength = polylineLength3d(geodesicPoints);
            double deviation = 0.0;
            for (const Vector3& point : lifted) {
                deviation = std::max(deviation, distanceToPolyline3d(point, geodesicPoints));
            }
            if (chordLength > 1.0e-9
                && geodesicLength < kShortcutLengthRatio * chordLength
                && deviation > maxDeviation) {
                MeshCurve constrained = piecewiseGeodesicMeshCurve(grid, downsampleControls(chord, 12));
                if (constrained.nodes.size() >= 2) {
                    curve = std::move(constrained);
                    if (report != nullptr) {
                        report->geodesicShortcut = true;
                        report->shortcutDeviation = deviation;
                    }
                }
            }
        }
    }
    curve.startOnBoundary = row.startOnBoundary;
    curve.endOnBoundary = row.endOnBoundary;
    return curve;
}

// 把 cutMeshAlongCurves 切出的子网格灌进 MembranePatternPanel：继承原三角形与
// 节点，顶点 anchorKey=源 subnode 锚点键（回代按 subnode 精确缝合，不依赖 uv），
// 三角形带原膜单元 id（材料/应力目标）。展平坐标 x,y 由后续 PCA+relax 填。
MembranePatternPanel buildSplitInheritedPanel(const CutPanelMesh& cut, int index) {
    MembranePatternPanel panel;
    panel.index = index;
    panel.name = formatPanelName(index);
    panel.vertices.reserve(cut.vertices.size());
    double minV = std::numeric_limits<double>::max();
    double maxV = -std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < cut.vertices.size(); ++i) {
        MembranePatternVertex vertex;
        vertex.xyz = cut.vertices[i];
        if (i < cut.vertexUv.size()) {
            vertex.u = cut.vertexUv[i][0];
            vertex.v = cut.vertexUv[i][1];
        }
        const int subnode = i < cut.vertexSubnode.size() ? cut.vertexSubnode[i] : 0;
        vertex.anchorKey = sourceSubnodeAnchorKey(subnode);
        minV = std::min(minV, vertex.v);
        maxV = std::max(maxV, vertex.v);
        panel.vertices.push_back(vertex);
    }
    std::set<int> elementIds;
    panel.triangles.reserve(cut.triangles.size());
    for (std::size_t t = 0; t < cut.triangles.size(); ++t) {
        MembranePatternTriangle tri;
        tri.vertexIndices = cut.triangles[t];
        tri.sourceElementId = t < cut.sourceElementId.size() ? cut.sourceElementId[t] : 0;
        if (tri.sourceElementId != 0) {
            elementIds.insert(tri.sourceElementId);
        }
        panel.triangles.push_back(tri);
    }
    panel.sourceElementIds.assign(elementIds.begin(), elementIds.end());
    panel.bandMin = std::isfinite(minV) ? minV : 0.0;
    panel.bandMax = std::isfinite(maxV) ? maxV : 0.0;
    return panel;
}


bool barycentric2d(const ParamPoint& p,
                   const std::array<ParamPoint, 3>& triangle,
                   std::array<double, 3>* weightsOut) {
    if (weightsOut == nullptr) {
        return false;
    }
    const double x0 = triangle[0].u;
    const double y0 = triangle[0].v;
    const double x1 = triangle[1].u;
    const double y1 = triangle[1].v;
    const double x2 = triangle[2].u;
    const double y2 = triangle[2].v;
    const double det = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
    if (!(std::abs(det) > 1.0e-14) || !std::isfinite(det)) {
        return false;
    }
    const double w0 = ((y1 - y2) * (p.u - x2) + (x2 - x1) * (p.v - y2)) / det;
    const double w1 = ((y2 - y0) * (p.u - x2) + (x0 - x2) * (p.v - y2)) / det;
    const double w2 = 1.0 - w0 - w1;
    *weightsOut = {w0, w1, w2};
    return std::isfinite(w0) && std::isfinite(w1) && std::isfinite(w2);
}

std::unordered_map<int, SourceTriangle> sourceTriangleLookup(const SourceData& source) {
    std::unordered_map<int, SourceTriangle> lookup;
    lookup.reserve(source.triangles.size());
    for (const SourceTriangle& triangle : source.triangles) {
        lookup.emplace(triangle.elementId, triangle);
    }
    return lookup;
}

std::vector<bool> boundaryVertexMask(const MembranePatternPanel& panel);

// 网格形状是在拟合面/uv 域里建立的，抬升到真实膜面后，拟合偏差大的区域
// （圆柱柱脚、锥面根部等强斜率处）三角形被单向拉长。这里在真实膜面上做
// 保边界的切向优化：内部顶点沿 uv 域向邻居重心做阻尼移动，质量按真实膜面
// 3D 度量评估，仅当局部最差三角形质量改善且参数域三角形不翻转时才接受。
// 边界顶点一律不动，共享缝两侧节点一致性不受影响。
std::vector<std::pair<int, int>> uniqueEdges(const MembranePatternPanel& panel) {
    std::set<std::pair<int, int>> edges;
    for (const MembranePatternTriangle& triangle : panel.triangles) {
        for (int local = 0; local < 3; ++local) {
            int a = triangle.vertexIndices[static_cast<std::size_t>(local)];
            int b = triangle.vertexIndices[static_cast<std::size_t>((local + 1) % 3)];
            if (a > b) {
                std::swap(a, b);
            }
            edges.insert({a, b});
        }
    }
    return {edges.begin(), edges.end()};
}

bool panelHasCollapsedFlatTriangle(const MembranePatternPanel& panel,
                                   const Eigen::VectorXd& coords,
                                   double areaTolerance) {
    for (const MembranePatternTriangle& triangle : panel.triangles) {
        const int ia = triangle.vertexIndices[0];
        const int ib = triangle.vertexIndices[1];
        const int ic = triangle.vertexIndices[2];
        if (ia < 0 || ib < 0 || ic < 0
            || 2 * ia + 1 >= coords.size()
            || 2 * ib + 1 >= coords.size()
            || 2 * ic + 1 >= coords.size()) {
            return true;
        }
        const double ax = coords[2 * ia];
        const double ay = coords[2 * ia + 1];
        const double bx = coords[2 * ib];
        const double by = coords[2 * ib + 1];
        const double cx = coords[2 * ic];
        const double cy = coords[2 * ic + 1];
        const double area = 0.5 * ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax));
        if (!(area > areaTolerance) || !std::isfinite(area)) {
            return true;
        }
    }
    return false;
}

int panelCollapsedFlatTriangleCount(const MembranePatternPanel& panel,
                                    const Eigen::VectorXd& coords,
                                    double areaTolerance) {
    int collapsed = 0;
    for (const MembranePatternTriangle& triangle : panel.triangles) {
        const int ia = triangle.vertexIndices[0];
        const int ib = triangle.vertexIndices[1];
        const int ic = triangle.vertexIndices[2];
        if (ia < 0 || ib < 0 || ic < 0
            || 2 * ia + 1 >= coords.size()
            || 2 * ib + 1 >= coords.size()
            || 2 * ic + 1 >= coords.size()) {
            ++collapsed;
            continue;
        }
        const double ax = coords[2 * ia];
        const double ay = coords[2 * ia + 1];
        const double bx = coords[2 * ib];
        const double by = coords[2 * ib + 1];
        const double cx = coords[2 * ic];
        const double cy = coords[2 * ic + 1];
        const double area = 0.5 * ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax));
        if (!(area > areaTolerance) || !std::isfinite(area)) {
            ++collapsed;
        }
    }
    return collapsed;
}

void initializePanelByEdgeLengthFlattening(MembranePatternPanel* panel,
                                           int iterations) {
    if (panel == nullptr || panel->vertices.size() < 3 || panel->triangles.empty()) {
        return;
    }

    orientTrianglesToParamDomain(panel);
    updateMetrics(panel);
    const std::vector<std::pair<int, int>> edges = uniqueEdges(*panel);
    if (edges.empty()) {
        return;
    }

    struct EdgeTarget {
        int a = 0;
        int b = 0;
        double length3d = 0.0;
        double weight = 1.0;
    };

    std::vector<EdgeTarget> targets;
    targets.reserve(edges.size());
    double meanEdgeLength = 0.0;
    for (const auto& edge : edges) {
        const int ia = edge.first;
        const int ib = edge.second;
        if (ia < 0 || ib < 0
            || static_cast<std::size_t>(ia) >= panel->vertices.size()
            || static_cast<std::size_t>(ib) >= panel->vertices.size()) {
            continue;
        }
        const double length = (panel->vertices[static_cast<std::size_t>(ib)].xyz
                               - panel->vertices[static_cast<std::size_t>(ia)].xyz).norm();
        if (!(length > 1.0e-10) || !std::isfinite(length)) {
            continue;
        }
        targets.push_back({ia, ib, length, 1.0});
        meanEdgeLength += length;
    }
    if (targets.empty()) {
        return;
    }
    meanEdgeLength /= static_cast<double>(targets.size());
    meanEdgeLength = std::max(meanEdgeLength, 1.0e-8);
    for (EdgeTarget& target : targets) {
        target.weight = std::sqrt(meanEdgeLength / std::max(target.length3d, 1.0e-8));
    }

    const int vertexCount = static_cast<int>(panel->vertices.size());
    const int variableCount = 2 * vertexCount;
    Eigen::VectorXd x(variableCount);
    Eigen::VectorXd reference(variableCount);
    for (int idx = 0; idx < vertexCount; ++idx) {
        const MembranePatternVertex& vertex = panel->vertices[static_cast<std::size_t>(idx)];
        x[2 * idx] = vertex.x;
        x[2 * idx + 1] = vertex.y;
        reference[2 * idx] = vertex.x;
        reference[2 * idx + 1] = vertex.y;
    }

    // 初始解有塌缩/翻转三角形时不放弃：迭代中只要求塌缩数不增加，
    // 让边长目标逐步把折叠区域拉开（之前直接 return 会整级跳过，
    // 留下 PCA 投影的折叠布局）。
    const double areaTolerance = std::max(1.0e-12, 1.0e-8 * std::max(panel->area3d, 1.0e-12));
    int currentCollapsed = panelCollapsedFlatTriangleCount(*panel, x, areaTolerance);

    const int edgeResidualCount = static_cast<int>(targets.size());
    const int supportResidualCount = variableCount;
    const int residualCount = edgeResidualCount + supportResidualCount;
    auto evaluate = [&](const Eigen::VectorXd& coords,
                        double supportWeight,
                        Eigen::VectorXd* residuals,
                        Eigen::SparseMatrix<double>* jacobian) {
        if (residuals != nullptr) {
            residuals->setZero(residualCount);
        }
        std::vector<Eigen::Triplet<double>> triplets;
        if (jacobian != nullptr) {
            triplets.reserve(targets.size() * 4 + static_cast<std::size_t>(supportResidualCount));
        }

        int row = 0;
        for (const EdgeTarget& target : targets) {
            const int ax = 2 * target.a;
            const int ay = ax + 1;
            const int bx = 2 * target.b;
            const int by = bx + 1;
            const double dx = coords[bx] - coords[ax];
            const double dy = coords[by] - coords[ay];
            const double length2d = std::max(std::hypot(dx, dy), 1.0e-12);
            const double factor = target.weight / meanEdgeLength;
            if (residuals != nullptr) {
                (*residuals)[row] = factor * (length2d - target.length3d);
            }
            if (jacobian != nullptr) {
                const double gx = factor * dx / length2d;
                const double gy = factor * dy / length2d;
                triplets.emplace_back(row, ax, -gx);
                triplets.emplace_back(row, ay, -gy);
                triplets.emplace_back(row, bx, gx);
                triplets.emplace_back(row, by, gy);
            }
            ++row;
        }

        const double supportFactor = supportWeight / meanEdgeLength;
        for (int column = 0; column < variableCount; ++column) {
            if (residuals != nullptr) {
                (*residuals)[row] = supportFactor * (coords[column] - reference[column]);
            }
            if (jacobian != nullptr) {
                triplets.emplace_back(row, column, supportFactor);
            }
            ++row;
        }

        if (jacobian != nullptr) {
            jacobian->resize(residualCount, variableCount);
            jacobian->setFromTriplets(triplets.begin(), triplets.end());
            jacobian->makeCompressed();
        }
    };

    const int count = std::clamp(iterations, 0, 240);
    if (count <= 0) {
        return;
    }

    const std::array<double, 3> supportSchedule = {0.15, 0.04, 0.01};
    int remainingIterations = count;
    for (std::size_t phase = 0; phase < supportSchedule.size() && remainingIterations > 0; ++phase) {
        const int phaseIterations =
            phase + 1 == supportSchedule.size()
                ? remainingIterations
                : std::max(1, remainingIterations / static_cast<int>(supportSchedule.size() - phase));
        remainingIterations -= phaseIterations;

        Eigen::VectorXd residuals(residualCount);
        Eigen::SparseMatrix<double> jacobian(residualCount, variableCount);
        evaluate(x, supportSchedule[phase], &residuals, &jacobian);
        double energy = 0.5 * residuals.squaredNorm();
        double damping = 1.0e-3;
        for (int iter = 0; iter < phaseIterations; ++iter) {
            const Eigen::SparseMatrix<double> normal = jacobian.transpose() * jacobian;
            Eigen::SparseMatrix<double> system = normal;
            for (int idx = 0; idx < variableCount; ++idx) {
                system.coeffRef(idx, idx) += damping * std::max(normal.coeff(idx, idx), 1.0e-9) + 1.0e-12;
            }
            system.makeCompressed();
            const Eigen::VectorXd rhs = -jacobian.transpose() * residuals;
            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
            solver.compute(system);
            if (solver.info() != Eigen::Success) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }
            const Eigen::VectorXd step = solver.solve(rhs);
            if (solver.info() != Eigen::Success || !step.allFinite()) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }

            const Eigen::VectorXd candidate = x + step;
            const int candidateCollapsed =
                panelCollapsedFlatTriangleCount(*panel, candidate, areaTolerance);
            if (candidateCollapsed > currentCollapsed) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }
            Eigen::VectorXd candidateResiduals(residualCount);
            evaluate(candidate, supportSchedule[phase], &candidateResiduals, nullptr);
            const double candidateEnergy = 0.5 * candidateResiduals.squaredNorm();
            if (std::isfinite(candidateEnergy)
                && (candidateEnergy < energy || candidateCollapsed < currentCollapsed)) {
                x = candidate;
                currentCollapsed = candidateCollapsed;
                residuals = candidateResiduals;
                evaluate(x, supportSchedule[phase], &residuals, &jacobian);
                const double previousEnergy = energy;
                energy = candidateEnergy;
                damping = std::max(1.0e-9, damping * 0.35);
                if (currentCollapsed == 0
                    && (std::abs(previousEnergy - energy) <= 1.0e-11 * std::max(1.0, previousEnergy)
                        || step.norm() <= 1.0e-9 * std::max(1.0, x.norm()))) {
                    break;
                }
            } else {
                damping = std::min(1.0e12, damping * 8.0);
            }
        }
    }

    for (int idx = 0; idx < vertexCount; ++idx) {
        MembranePatternVertex& vertex = panel->vertices[static_cast<std::size_t>(idx)];
        vertex.x = x[2 * idx];
        vertex.y = x[2 * idx + 1];
    }
    updateMetrics(panel);
}

void initializePanelByTargetMetricFlattening(MembranePatternPanel* panel,
                                             const std::unordered_map<int, SourceTriangle>& sourceById,
                                             int iterations) {
    if (panel == nullptr || panel->vertices.size() < 3 || panel->triangles.empty()) {
        return;
    }

    orientTrianglesToParamDomain(panel);
    updateMetrics(panel);

    struct TriangleMetricTarget {
        int a = 0;
        int b = 0;
        int c = 0;
        std::array<double, 3> targetMetric = {0.0, 0.0, 0.0};
        std::array<double, 3> residualScale = {1.0, 1.0, 1.0};
        double area3d = 0.0;
        double residualWeight = 1.0;
        double minSignedArea = 0.0;
    };

    std::vector<TriangleMetricTarget> targets;
    targets.reserve(panel->triangles.size());
    double meanArea = 0.0;
    for (const MembranePatternTriangle& triangle : panel->triangles) {
        const int ia = triangle.vertexIndices[0];
        const int ib = triangle.vertexIndices[1];
        const int ic = triangle.vertexIndices[2];
        if (ia < 0 || ib < 0 || ic < 0
            || static_cast<std::size_t>(ia) >= panel->vertices.size()
            || static_cast<std::size_t>(ib) >= panel->vertices.size()
            || static_cast<std::size_t>(ic) >= panel->vertices.size()) {
            continue;
        }
        const auto materialIt = sourceById.find(triangle.sourceElementId);
        if (materialIt == sourceById.end()) {
            continue;
        }
        const MembranePatternVertex& a = panel->vertices[static_cast<std::size_t>(ia)];
        const MembranePatternVertex& b = panel->vertices[static_cast<std::size_t>(ib)];
        const MembranePatternVertex& c = panel->vertices[static_cast<std::size_t>(ic)];
        const std::array<double, 3> currentMetric = metricFrom3d(a.xyz, b.xyz, c.xyz);
        if (!isValidMetric(currentMetric)) {
            continue;
        }
        const SourceTriangle material =
            materialInTriangleFrame(materialIt->second, a.xyz, b.xyz, c.xyz);
        std::array<double, 3> targetMetric = currentMetric;
        if (!targetReferenceMetricForStress(currentMetric, material, &targetMetric)
            || !isValidMetric(targetMetric)) {
            continue;
        }
        const double area = triangleArea3d(a.xyz, b.xyz, c.xyz);
        if (!(area > 1.0e-12) || !std::isfinite(area)) {
            continue;
        }

        const double shearScale = std::max({std::sqrt(std::max(targetMetric[0] * targetMetric[2], 1.0e-20)),
                                            std::abs(targetMetric[1]),
                                            1.0e-10});
        TriangleMetricTarget target;
        target.a = ia;
        target.b = ib;
        target.c = ic;
        target.targetMetric = targetMetric;
        target.residualScale = {std::max(std::abs(targetMetric[0]), 1.0e-10),
                                shearScale,
                                std::max(std::abs(targetMetric[2]), 1.0e-10)};
        target.area3d = area;
        target.minSignedArea = std::max(1.0e-12, 1.0e-5 * area);
        targets.push_back(target);
        meanArea += area;
    }

    if (targets.empty()) {
        return;
    }
    meanArea /= static_cast<double>(targets.size());
    meanArea = std::max(meanArea, 1.0e-12);
    for (TriangleMetricTarget& target : targets) {
        target.residualWeight = std::sqrt(std::max(target.area3d, 1.0e-12) / meanArea);
    }

    const int vertexCount = static_cast<int>(panel->vertices.size());
    const int variableCount = 2 * vertexCount;
    Eigen::VectorXd x(variableCount);
    Eigen::VectorXd reference(variableCount);
    for (int idx = 0; idx < vertexCount; ++idx) {
        const MembranePatternVertex& vertex = panel->vertices[static_cast<std::size_t>(idx)];
        x[2 * idx] = vertex.x;
        x[2 * idx + 1] = vertex.y;
        reference[2 * idx] = vertex.x;
        reference[2 * idx + 1] = vertex.y;
    }

    auto triangleSignedArea = [](const Eigen::VectorXd& coords, const TriangleMetricTarget& target) {
        const double ax = coords[2 * target.a];
        const double ay = coords[2 * target.a + 1];
        const double bx = coords[2 * target.b];
        const double by = coords[2 * target.b + 1];
        const double cx = coords[2 * target.c];
        const double cy = coords[2 * target.c + 1];
        return 0.5 * ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax));
    };

    auto hasCollapsedTriangle = [&](const Eigen::VectorXd& coords) {
        for (const TriangleMetricTarget& target : targets) {
            if (triangleSignedArea(coords, target) <= target.minSignedArea) {
                return true;
            }
        }
        return false;
    };
    if (hasCollapsedTriangle(x)) {
        return;
    }

    const int metricResidualCount = static_cast<int>(3 * targets.size());
    const int supportResidualCount = variableCount;
    const int residualCount = metricResidualCount + supportResidualCount;
    const double supportLength =
        std::sqrt(std::max(meanArea * static_cast<double>(targets.size()) / std::max(1, vertexCount), 1.0e-12));

    auto evaluate = [&](const Eigen::VectorXd& coords,
                        double supportWeight,
                        Eigen::VectorXd* residuals,
                        Eigen::SparseMatrix<double>* jacobian) {
        if (residuals != nullptr) {
            residuals->setZero(residualCount);
        }
        std::vector<Eigen::Triplet<double>> triplets;
        if (jacobian != nullptr) {
            triplets.reserve(targets.size() * 18 + static_cast<std::size_t>(supportResidualCount));
        }

        int row = 0;
        for (const TriangleMetricTarget& target : targets) {
            const int axCol = 2 * target.a;
            const int ayCol = axCol + 1;
            const int bxCol = 2 * target.b;
            const int byCol = bxCol + 1;
            const int cxCol = 2 * target.c;
            const int cyCol = cxCol + 1;

            const double e1x = coords[bxCol] - coords[axCol];
            const double e1y = coords[byCol] - coords[ayCol];
            const double e2x = coords[cxCol] - coords[axCol];
            const double e2y = coords[cyCol] - coords[ayCol];
            const std::array<double, 3> metric = {e1x * e1x + e1y * e1y,
                                                  e1x * e2x + e1y * e2y,
                                                  e2x * e2x + e2y * e2y};
            for (int component = 0; component < 3; ++component) {
                if (residuals != nullptr) {
                    (*residuals)[row + component] =
                        target.residualWeight
                        * (metric[static_cast<std::size_t>(component)]
                           - target.targetMetric[static_cast<std::size_t>(component)])
                        / target.residualScale[static_cast<std::size_t>(component)];
                }
            }

            if (jacobian != nullptr) {
                const double w0 = target.residualWeight / target.residualScale[0];
                triplets.emplace_back(row, axCol, -2.0 * w0 * e1x);
                triplets.emplace_back(row, ayCol, -2.0 * w0 * e1y);
                triplets.emplace_back(row, bxCol, 2.0 * w0 * e1x);
                triplets.emplace_back(row, byCol, 2.0 * w0 * e1y);

                const double w1 = target.residualWeight / target.residualScale[1];
                triplets.emplace_back(row + 1, axCol, -w1 * (e1x + e2x));
                triplets.emplace_back(row + 1, ayCol, -w1 * (e1y + e2y));
                triplets.emplace_back(row + 1, bxCol, w1 * e2x);
                triplets.emplace_back(row + 1, byCol, w1 * e2y);
                triplets.emplace_back(row + 1, cxCol, w1 * e1x);
                triplets.emplace_back(row + 1, cyCol, w1 * e1y);

                const double w2 = target.residualWeight / target.residualScale[2];
                triplets.emplace_back(row + 2, axCol, -2.0 * w2 * e2x);
                triplets.emplace_back(row + 2, ayCol, -2.0 * w2 * e2y);
                triplets.emplace_back(row + 2, cxCol, 2.0 * w2 * e2x);
                triplets.emplace_back(row + 2, cyCol, 2.0 * w2 * e2y);
            }
            row += 3;
        }

        const double supportFactor = supportWeight / supportLength;
        for (int column = 0; column < variableCount; ++column) {
            if (residuals != nullptr) {
                (*residuals)[row] = supportFactor * (coords[column] - reference[column]);
            }
            if (jacobian != nullptr) {
                triplets.emplace_back(row, column, supportFactor);
            }
            ++row;
        }

        if (jacobian != nullptr) {
            jacobian->resize(residualCount, variableCount);
            jacobian->setFromTriplets(triplets.begin(), triplets.end());
            jacobian->makeCompressed();
        }
    };

    const int count = std::clamp(iterations, 0, 240);
    if (count <= 0) {
        return;
    }

    const std::array<double, 3> supportSchedule = {0.10, 0.025, 0.004};
    int remainingIterations = count;
    for (std::size_t phase = 0; phase < supportSchedule.size() && remainingIterations > 0; ++phase) {
        const int phaseIterations =
            phase + 1 == supportSchedule.size()
                ? remainingIterations
                : std::max(1, remainingIterations / static_cast<int>(supportSchedule.size() - phase));
        remainingIterations -= phaseIterations;

        Eigen::VectorXd residuals(residualCount);
        Eigen::SparseMatrix<double> jacobian(residualCount, variableCount);
        evaluate(x, supportSchedule[phase], &residuals, &jacobian);
        double energy = 0.5 * residuals.squaredNorm();
        double damping = 1.0e-3;
        for (int iter = 0; iter < phaseIterations; ++iter) {
            const Eigen::SparseMatrix<double> normal = jacobian.transpose() * jacobian;
            Eigen::SparseMatrix<double> system = normal;
            for (int idx = 0; idx < variableCount; ++idx) {
                system.coeffRef(idx, idx) += damping * std::max(normal.coeff(idx, idx), 1.0e-9) + 1.0e-12;
            }
            system.makeCompressed();
            const Eigen::VectorXd rhs = -jacobian.transpose() * residuals;
            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
            solver.compute(system);
            if (solver.info() != Eigen::Success) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }
            const Eigen::VectorXd step = solver.solve(rhs);
            if (solver.info() != Eigen::Success || !step.allFinite()) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }

            const Eigen::VectorXd candidate = x + step;
            if (hasCollapsedTriangle(candidate)) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }
            Eigen::VectorXd candidateResiduals(residualCount);
            evaluate(candidate, supportSchedule[phase], &candidateResiduals, nullptr);
            const double candidateEnergy = 0.5 * candidateResiduals.squaredNorm();
            if (std::isfinite(candidateEnergy) && candidateEnergy < energy) {
                x = candidate;
                residuals = candidateResiduals;
                evaluate(x, supportSchedule[phase], &residuals, &jacobian);
                const double previousEnergy = energy;
                energy = candidateEnergy;
                damping = std::max(1.0e-9, damping * 0.35);
                if (std::abs(previousEnergy - energy) <= 1.0e-11 * std::max(1.0, previousEnergy)
                    || step.norm() <= 1.0e-9 * std::max(1.0, x.norm())) {
                    break;
                }
            } else {
                damping = std::min(1.0e12, damping * 8.0);
            }
        }
    }

    for (int idx = 0; idx < vertexCount; ++idx) {
        MembranePatternVertex& vertex = panel->vertices[static_cast<std::size_t>(idx)];
        vertex.x = x[2 * idx];
        vertex.y = x[2 * idx + 1];
    }
    orientTrianglesToParamDomain(panel);
    updateMetrics(panel);
}

std::vector<bool> boundaryVertexMask(const MembranePatternPanel& panel) {
    std::map<std::pair<int, int>, int> edgeUseCount;
    for (const MembranePatternTriangle& triangle : panel.triangles) {
        for (int local = 0; local < 3; ++local) {
            int a = triangle.vertexIndices[static_cast<std::size_t>(local)];
            int b = triangle.vertexIndices[static_cast<std::size_t>((local + 1) % 3)];
            if (a > b) {
                std::swap(a, b);
            }
            ++edgeUseCount[{a, b}];
        }
    }

    std::vector<bool> mask(panel.vertices.size(), false);
    for (const auto& [edge, count] : edgeUseCount) {
        if (count != 1) {
            continue;
        }
        const auto [a, b] = edge;
        if (a >= 0 && static_cast<std::size_t>(a) < mask.size()) {
            mask[static_cast<std::size_t>(a)] = true;
        }
        if (b >= 0 && static_cast<std::size_t>(b) < mask.size()) {
            mask[static_cast<std::size_t>(b)] = true;
        }
    }
    return mask;
}

std::vector<std::pair<int, int>> panelBoundaryEdges(const MembranePatternPanel& panel) {
    std::map<std::pair<int, int>, int> edgeUseCount;
    for (const MembranePatternTriangle& triangle : panel.triangles) {
        for (int local = 0; local < 3; ++local) {
            int a = triangle.vertexIndices[static_cast<std::size_t>(local)];
            int b = triangle.vertexIndices[static_cast<std::size_t>((local + 1) % 3)];
            if (a > b) {
                std::swap(a, b);
            }
            ++edgeUseCount[{a, b}];
        }
    }
    std::vector<std::pair<int, int>> boundaryEdges;
    for (const auto& [edge, count] : edgeUseCount) {
        if (count == 1
            && edge.first >= 0
            && edge.second >= 0
            && static_cast<std::size_t>(edge.first) < panel.vertices.size()
            && static_cast<std::size_t>(edge.second) < panel.vertices.size()) {
            boundaryEdges.push_back(edge);
        }
    }
    return boundaryEdges;
}

// 统计 2D 布局中边界边之间的真穿越交点数。布局自交意味着裁剪片落料后
// 会重叠，逐三角形的有向面积检查发现不了这种情况。
int countBoundarySelfIntersections(const std::vector<std::pair<int, int>>& boundaryEdges,
                                   const std::function<std::pair<double, double>(int)>& position) {
    const auto orientation = [](const std::pair<double, double>& p,
                                const std::pair<double, double>& q,
                                const std::pair<double, double>& r) {
        return (q.first - p.first) * (r.second - p.second)
               - (q.second - p.second) * (r.first - p.first);
    };
    int intersections = 0;
    for (std::size_t i = 0; i < boundaryEdges.size(); ++i) {
        const auto [a1, b1] = boundaryEdges[i];
        const std::pair<double, double> p1 = position(a1);
        const std::pair<double, double> p2 = position(b1);
        for (std::size_t j = i + 1; j < boundaryEdges.size(); ++j) {
            const auto [a2, b2] = boundaryEdges[j];
            if (a1 == a2 || a1 == b2 || b1 == a2 || b1 == b2) {
                continue;
            }
            const std::pair<double, double> q1 = position(a2);
            const std::pair<double, double> q2 = position(b2);
            const double o1 = orientation(p1, p2, q1);
            const double o2 = orientation(p1, p2, q2);
            const double o3 = orientation(q1, q2, p1);
            const double o4 = orientation(q1, q2, p2);
            if (((o1 > 0.0 && o2 < 0.0) || (o1 < 0.0 && o2 > 0.0))
                && ((o3 > 0.0 && o4 < 0.0) || (o3 < 0.0 && o4 > 0.0))) {
                ++intersections;
            }
        }
    }
    return intersections;
}

int panelBoundarySelfIntersections(const MembranePatternPanel& panel) {
    const std::vector<std::pair<int, int>> boundaryEdges = panelBoundaryEdges(panel);
    return countBoundarySelfIntersections(boundaryEdges, [&panel](int index) {
        const MembranePatternVertex& vertex = panel.vertices[static_cast<std::size_t>(index)];
        return std::pair<double, double>{vertex.x, vertex.y};
    });
}

void updateMetrics(MembranePatternPanel* panel) {
    if (panel == nullptr) {
        return;
    }
    double area3d = 0.0;
    double area2dSigned = 0.0;
    int flipped = 0;
    for (const MembranePatternTriangle& triangle : panel->triangles) {
        const auto& a = panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[0])];
        const auto& b = panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[1])];
        const auto& c = panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[2])];
        area3d += triangleArea3d(a.xyz, b.xyz, c.xyz);
        const double signedArea = triangleArea2d(a, b, c);
        area2dSigned += signedArea;
        if (signedArea < -1.0e-10) {
            ++flipped;
        }
    }

    double sum = 0.0;
    double maxError = 0.0;
    int count = 0;
    for (const auto& edge : uniqueEdges(*panel)) {
        const auto& a = panel->vertices[static_cast<std::size_t>(edge.first)];
        const auto& b = panel->vertices[static_cast<std::size_t>(edge.second)];
        const double l3 = (b.xyz - a.xyz).norm();
        const double l2 = std::hypot(b.x - a.x, b.y - a.y);
        if (l3 <= 1.0e-9) {
            continue;
        }
        const double rel = (l2 - l3) / l3;
        sum += rel * rel;
        maxError = std::max(maxError, std::abs(rel));
        ++count;
    }

    panel->area3d = area3d;
    panel->area2d = std::abs(area2dSigned);
    panel->areaRatio = panel->area3d > 1.0e-12 ? panel->area2d / panel->area3d : 1.0;
    if (!(panel->targetArea2d > 0.0)) {
        panel->targetArea2d = panel->area3d;
    }
    panel->areaError =
        panel->targetArea2d > 1.0e-12 ? (panel->area2d - panel->targetArea2d) / panel->targetArea2d : 0.0;
    panel->edgeErrorRms = count > 0 ? std::sqrt(sum / static_cast<double>(count)) : 0.0;
    panel->edgeErrorMax = maxError;
    panel->flippedTriangleCount = flipped;
    panel->boundarySelfIntersectionCount = panelBoundarySelfIntersections(*panel);
}

void updatePanelQualityDiagnostics(MembranePatternPanel* panel) {
    if (panel == nullptr) {
        return;
    }

    const bool finiteShape = std::isfinite(panel->areaRatio)
                             && std::isfinite(panel->edgeErrorMax)
                             && std::isfinite(panel->stressErrorRms)
                             && std::isfinite(panel->stressErrorMax);
    const bool geometryBad = !finiteShape
                             || panel->flippedTriangleCount > 0
                             || panel->boundarySelfIntersectionCount > 0
                             || panel->areaRatio < 0.72
                             || panel->areaRatio > 1.38
                             || panel->edgeErrorMax > 0.55;
    // 应力误差为张量相对误差（见 updatePanelStressMetrics）。面积比/边长误差反映
    // 的是补偿量本身，不作为好坏判据，只在上面的几何失效里做粗筛。
    constexpr double kOkRms = 0.10;
    constexpr double kOkMax = 0.30;
    constexpr double kWarningRms = 0.20;
    constexpr double kWarningMax = 0.60;
    constexpr double kConflictRms = 0.50;
    constexpr double kConflictMax = 1.50;
    const bool stressConflict = panel->stressErrorRms > kConflictRms || panel->stressErrorMax > kConflictMax;
    const bool stressWarning = panel->stressErrorRms > kWarningRms || panel->stressErrorMax > kWarningMax;
    const bool good = panel->stressErrorRms <= kOkRms && panel->stressErrorMax <= kOkMax;

    panel->qualityScore = std::sqrt(panel->stressErrorRms * panel->stressErrorRms
                                    + panel->edgeErrorRms * panel->edgeErrorRms
                                    + panel->areaError * panel->areaError);
    if (geometryBad) {
        panel->qualityStatus = QStringLiteral("GEOMETRY_LIMITED");
        if (panel->flippedTriangleCount > 0 || panel->boundarySelfIntersectionCount > 0) {
            panel->qualityNote =
                QStringLiteral("Flat pattern overlaps itself (%1 flipped triangles, %2 boundary self-intersections); do not fabricate, subdivide the panel or adjust cut lines.")
                    .arg(panel->flippedTriangleCount)
                    .arg(panel->boundarySelfIntersectionCount);
        } else {
            panel->qualityNote = stressConflict
                                     ? QStringLiteral("Flat pattern geometry exceeds recommended limits and the stress target remains incompatible; subdivide the panel or review cut lines/material stress.")
                                     : QStringLiteral("Flat pattern geometry exceeds recommended limits; check cut lines, mesh quality, or panel subdivision.");
        }
    } else if (!panel->hasStressTarget) {
        panel->qualityStatus = QStringLiteral("NO_STRESS_TARGET");
        panel->qualityNote =
            QStringLiteral("No prestress target on this panel (e.g. inflatable membrane before inflation analysis); flattened without stress compensation, stress error not evaluated.");
    } else if (stressConflict) {
        panel->qualityStatus = QStringLiteral("STRESS_CONFLICT");
        panel->qualityNote =
            QStringLiteral("Stress target remains incompatible within guarded flat-pattern geometry; subdivide panel or review material/design stress.");
    } else if (stressWarning) {
        panel->qualityStatus = QStringLiteral("STRESS_WARNING");
        panel->qualityNote =
            QStringLiteral("Stress error is reduced but still above the recommended range.");
    } else if (good) {
        panel->qualityStatus = QStringLiteral("OK");
        panel->qualityNote = QStringLiteral("Stress target satisfied within geometric guard limits.");
    } else {
        panel->qualityStatus = QStringLiteral("ACCEPTABLE");
        panel->qualityNote = QStringLiteral("Usable guarded flattening result; inspect stress and edge error before fabrication.");
    }
}

void updatePanelStressMetrics(MembranePatternPanel* panel,
                              const std::unordered_map<int, SourceTriangle>& sourceById) {
    if (panel == nullptr) {
        return;
    }

    double weightedSquared = 0.0;
    double areaWeight = 0.0;
    double maxError = 0.0;
    double minStress = std::numeric_limits<double>::max();
    double maxStress = -std::numeric_limits<double>::max();
    double minStressCloud = std::numeric_limits<double>::max();
    double maxStressCloud = -std::numeric_limits<double>::max();
    double targetArea2d = 0.0;
    double targetAreaFallback = 0.0;
    struct StressSample {
        MembranePatternTriangle* triangle = nullptr;
        double area = 0.0;
        double errorNorm = 0.0;
        double targetNorm = 0.0;
    };
    std::vector<StressSample> samples;
    samples.reserve(panel->triangles.size());

    for (MembranePatternTriangle& triangle : panel->triangles) {
        triangle.actualN1 = 0.0;
        triangle.actualN2 = 0.0;
        triangle.actualN12 = 0.0;
        triangle.targetN1 = 0.0;
        triangle.targetN2 = 0.0;
        triangle.targetN12 = 0.0;
        triangle.stressMagnitude = 0.0;
        triangle.stressCloudValue = 0.0;
        triangle.stressError = 0.0;

        const int ia = triangle.vertexIndices[0];
        const int ib = triangle.vertexIndices[1];
        const int ic = triangle.vertexIndices[2];
        if (ia < 0 || ib < 0 || ic < 0
            || static_cast<std::size_t>(ia) >= panel->vertices.size()
            || static_cast<std::size_t>(ib) >= panel->vertices.size()
            || static_cast<std::size_t>(ic) >= panel->vertices.size()) {
            continue;
        }
        const MembranePatternVertex& a = panel->vertices[static_cast<std::size_t>(ia)];
        const MembranePatternVertex& b = panel->vertices[static_cast<std::size_t>(ib)];
        const MembranePatternVertex& c = panel->vertices[static_cast<std::size_t>(ic)];
        const double area = triangleArea3d(a.xyz, b.xyz, c.xyz);
        if (!(area > 1.0e-12)) {
            continue;
        }
        targetAreaFallback += area;

        const auto materialIt = sourceById.find(triangle.sourceElementId);
        if (materialIt == sourceById.end()) {
            targetArea2d += area;
            continue;
        }

        const SourceTriangle material =
            materialInTriangleFrame(materialIt->second, a.xyz, b.xyz, c.xyz);
        const std::array<double, 3> currentMetric = metricFrom3d(a.xyz, b.xyz, c.xyz);
        targetArea2d += stressShrinkTargetArea(area, material);

        CuttingStress stress;
        if (!computeCuttingStress(currentMetric,
                                  metricFrom2d(a.x, a.y, b.x, b.y, c.x, c.y),
                                  material,
                                  &stress)) {
            continue;
        }

        triangle.actualN1 = stress.N1;
        triangle.actualN2 = stress.N2;
        triangle.actualN12 = stress.N12;
        triangle.targetN1 = material.targetN1;
        triangle.targetN2 = material.targetN2;
        triangle.targetN12 = material.targetN12;
        triangle.stressMagnitude = std::max(std::abs(stress.N1), std::abs(stress.N2));
        triangle.stressCloudValue = stressCloudValuePa(stress, material);
        minStress = std::min(minStress, triangle.stressMagnitude);
        maxStress = std::max(maxStress, triangle.stressMagnitude);
        minStressCloud = std::min(minStressCloud, triangle.stressCloudValue);
        maxStressCloud = std::max(maxStressCloud, triangle.stressCloudValue);

        const double dN1 = stress.N1 - material.targetN1;
        const double dN2 = stress.N2 - material.targetN2;
        const double dN12 = stress.N12 - material.targetN12;
        samples.push_back({&triangle,
                           area,
                           std::sqrt(dN1 * dN1 + dN2 * dN2 + 2.0 * dN12 * dN12),
                           stressTensorNorm(material.targetN1, material.targetN2, material.targetN12)});
    }

    // 应力误差 = 全张量相对误差 |N - N_target| / |N_target|（Frobenius）。只比最大
    // 分量会漏掉纬向/剪切分量的偏差。低应力点的分母取片内平均目标的 1/4 兜底，
    // 避免除以近零目标放大成天文数字；片内目标全为 0 则应力误差不可评。
    double meanTargetNorm = 0.0;
    double sampleArea = 0.0;
    for (const StressSample& sample : samples) {
        meanTargetNorm += sample.area * sample.targetNorm;
        sampleArea += sample.area;
    }
    meanTargetNorm = sampleArea > 1.0e-12 ? meanTargetNorm / sampleArea : 0.0;
    panel->hasStressTarget = meanTargetNorm > kNoStressTargetThreshold;
    const double scaleFloor = std::max(0.25 * meanTargetNorm, kNoStressTargetThreshold);
    for (const StressSample& sample : samples) {
        sample.triangle->stressError =
            panel->hasStressTarget ? sample.errorNorm / std::max(sample.targetNorm, scaleFloor) : 0.0;
        weightedSquared += sample.area * sample.triangle->stressError * sample.triangle->stressError;
        areaWeight += sample.area;
        maxError = std::max(maxError, sample.triangle->stressError);
    }

    const double resolvedTargetArea = targetArea2d > 1.0e-12 ? targetArea2d : targetAreaFallback;
    if (resolvedTargetArea > 1.0e-12) {
        panel->targetArea2d = resolvedTargetArea;
    }
    panel->areaError =
        panel->targetArea2d > 1.0e-12 ? (panel->area2d - panel->targetArea2d) / panel->targetArea2d : 0.0;
    panel->stressErrorRms = areaWeight > 1.0e-12 ? std::sqrt(weightedSquared / areaWeight) : 0.0;
    panel->stressErrorMax = maxError;
    if (minStress <= maxStress && std::isfinite(minStress) && std::isfinite(maxStress)) {
        panel->stressMin = minStress;
        panel->stressMax = maxStress;
    } else {
        panel->stressMin = 0.0;
        panel->stressMax = 0.0;
    }
    if (minStressCloud <= maxStressCloud
        && std::isfinite(minStressCloud)
        && std::isfinite(maxStressCloud)) {
        panel->stressCloudMin = minStressCloud;
        panel->stressCloudMax = maxStressCloud;
    } else {
        panel->stressCloudMin = 0.0;
        panel->stressCloudMax = 0.0;
    }
    updatePanelQualityDiagnostics(panel);
}

struct GlobalCutNode {
    Vector3 xyz = Vector3::Zero();
    ParamPoint uv;
    // 该焊接节点对应的原结构 subnode id（由顶点 anchorKey 还原；0=无对应，按 uv 焊接）。
    // 回代按它精确复用原结构节点/索/支座（拓扑不变）。
    int sourceSubnodeId = 0;
};

struct GlobalCutTriangle {
    std::array<int, 3> nodeIndices = {0, 0, 0};
    std::array<double, 3> referenceMetric = {0.0, 0.0, 0.0};
    std::array<std::array<double, 2>, 3> flatCorners = {{{0.0, 0.0}, {0.0, 0.0}, {0.0, 0.0}}};
    int sourceElementId = 0;
    const SourceTriangle* material = nullptr;
    std::size_t panelIndex = 0;
    std::size_t triangleIndex = 0;
};

struct QuantizedUvKey {
    long long u = 0;
    long long v = 0;

    bool operator==(const QuantizedUvKey& other) const {
        return u == other.u && v == other.v;
    }
};

struct QuantizedUvHash {
    std::size_t operator()(const QuantizedUvKey& key) const {
        const std::size_t a = std::hash<long long>{}(key.u);
        const std::size_t b = std::hash<long long>{}(key.v);
        return a ^ (b + 0x9e3779b97f4a7c15ull + (a << 6) + (a >> 2));
    }
};

QuantizedUvKey quantizedUvKey(const MembranePatternVertex& vertex, double tolerance) {
    const double inv = 1.0 / std::max(tolerance, 1.0e-12);
    return {static_cast<long long>(std::llround(vertex.u * inv)),
            static_cast<long long>(std::llround(vertex.v * inv))};
}

bool buildGlobalCutMesh(const std::vector<MembranePatternPanel>& panels,
                        const std::unordered_map<int, SourceTriangle>& sourceById,
                        std::vector<GlobalCutNode>* nodesOut,
                        std::vector<GlobalCutTriangle>* trianglesOut,
                        int* droppedTrianglesOut = nullptr) {
    if (droppedTrianglesOut != nullptr) {
        *droppedTrianglesOut = 0;
    }
    if (nodesOut == nullptr || trianglesOut == nullptr) {
        return false;
    }
    nodesOut->clear();
    trianglesOut->clear();

    std::unordered_map<QuantizedUvKey, int, QuantizedUvHash> nodeByUv;
    std::unordered_map<std::uint64_t, int> nodeByAnchor;
    constexpr double kMergeTolerance = 1.0e-6;
    std::vector<std::vector<int>> localToGlobal(panels.size());
    for (std::size_t panelIndex = 0; panelIndex < panels.size(); ++panelIndex) {
        const MembranePatternPanel& panel = panels[panelIndex];
        localToGlobal[panelIndex].resize(panel.vertices.size(), -1);
        for (std::size_t vertexIndex = 0; vertexIndex < panel.vertices.size(); ++vertexIndex) {
            const MembranePatternVertex& vertex = panel.vertices[vertexIndex];
            const QuantizedUvKey key = quantizedUvKey(vertex, kMergeTolerance);
            int globalNodeIndex = -1;
            bool inserted = false;
            if (vertex.anchorKey != 0) {
                const auto anchorIt = nodeByAnchor.find(vertex.anchorKey);
                if (anchorIt != nodeByAnchor.end()) {
                    globalNodeIndex = anchorIt->second;
                    inserted = false;
                } else {
                    // 该锚点键首次出现：先看同一位置是否已有节点。裁剪线与边界的交点
                    // (连接点)在相邻两片可能被赋了不一致的键——一片是源节点锚点键、
                    // 另一片当作缝点键（因该点在两片 draft 的 boundaryVertexKey 一零一非零），
                    // 但位置一致，按 UV 焊成一个点，避免该交点裂成两个点。
                    // 源 subnode 锚点不参与：不同 subnode 就是不同节点，投影不单值的
                    // 膜面上它们可能 uv 重合。
                    const bool sourceSubnodeAnchor = subnodeIdFromSourceAnchorKey(vertex.anchorKey) > 0;
                    const auto uvIt = sourceSubnodeAnchor ? nodeByUv.end() : nodeByUv.find(key);
                    if (uvIt != nodeByUv.end()) {
                        globalNodeIndex = uvIt->second;
                        inserted = false;
                    } else {
                        globalNodeIndex = static_cast<int>(nodesOut->size());
                        inserted = true;
                        nodeByUv.emplace(key, globalNodeIndex);
                    }
                    nodeByAnchor.emplace(vertex.anchorKey, globalNodeIndex);
                }
            } else {
                auto [uvIt, uvInserted] = nodeByUv.emplace(key, static_cast<int>(nodesOut->size()));
                globalNodeIndex = uvIt->second;
                inserted = uvInserted;
            }
            if (inserted) {
                GlobalCutNode node;
                node.xyz = vertex.xyz;
                node.uv = {vertex.u, vertex.v};
                node.sourceSubnodeId = subnodeIdFromSourceAnchorKey(vertex.anchorKey);
                nodesOut->push_back(node);
            } else {
                GlobalCutNode& node = (*nodesOut)[static_cast<std::size_t>(globalNodeIndex)];
                node.xyz = 0.5 * (node.xyz + vertex.xyz);
                node.uv.u = 0.5 * (node.uv.u + vertex.u);
                node.uv.v = 0.5 * (node.uv.v + vertex.v);
                if (node.sourceSubnodeId == 0) {
                    node.sourceSubnodeId = subnodeIdFromSourceAnchorKey(vertex.anchorKey);
                }
            }
            localToGlobal[panelIndex][vertexIndex] = globalNodeIndex;
        }
    }

    // 丢弃的三角形在集成回代里意味着「原膜单元参考度量不更新但节点已移动」=
    // 静默应变错误，必须计数上报，不能只 continue。
    const auto dropTriangle = [&] {
        if (droppedTrianglesOut != nullptr) {
            ++*droppedTrianglesOut;
        }
    };
    for (std::size_t panelIndex = 0; panelIndex < panels.size(); ++panelIndex) {
        const MembranePatternPanel& panel = panels[panelIndex];
        for (std::size_t triangleIndex = 0; triangleIndex < panel.triangles.size(); ++triangleIndex) {
            const MembranePatternTriangle& triangle = panel.triangles[triangleIndex];
            const auto materialIt = sourceById.find(triangle.sourceElementId);
            if (materialIt == sourceById.end()) {
                dropTriangle();
                continue;
            }
            const int ia = triangle.vertexIndices[0];
            const int ib = triangle.vertexIndices[1];
            const int ic = triangle.vertexIndices[2];
            if (ia < 0 || ib < 0 || ic < 0
                || static_cast<std::size_t>(ia) >= panel.vertices.size()
                || static_cast<std::size_t>(ib) >= panel.vertices.size()
                || static_cast<std::size_t>(ic) >= panel.vertices.size()) {
                dropTriangle();
                continue;
            }
            const std::array<int, 3> global = {
                localToGlobal[panelIndex][static_cast<std::size_t>(ia)],
                localToGlobal[panelIndex][static_cast<std::size_t>(ib)],
                localToGlobal[panelIndex][static_cast<std::size_t>(ic)]
            };
            if (global[0] == global[1] || global[1] == global[2] || global[2] == global[0]) {
                dropTriangle();
                continue;
            }
            const MembranePatternVertex& a = panel.vertices[static_cast<std::size_t>(ia)];
            const MembranePatternVertex& b = panel.vertices[static_cast<std::size_t>(ib)];
            const MembranePatternVertex& c = panel.vertices[static_cast<std::size_t>(ic)];
            const std::array<std::array<double, 2>, 3> flatCorners = {
                {{a.x, a.y}, {b.x, b.y}, {c.x, c.y}}
            };
            const std::array<double, 3> referenceMetric = metricFrom2d(a.x, a.y, b.x, b.y, c.x, c.y);
            if (!isValidMetric(referenceMetric)) {
                dropTriangle();
                continue;
            }
            trianglesOut->push_back({global,
                                     referenceMetric,
                                     flatCorners,
                                     triangle.sourceElementId,
                                     &materialIt->second,
                                     panelIndex,
                                     triangleIndex});
        }
    }

    return !nodesOut->empty() && !trianglesOut->empty();
}

QVector3D toQVector3D(const Vector3& value) {
    return QVector3D(static_cast<float>(value.x()),
                     static_cast<float>(value.y()),
                     static_cast<float>(value.z()));
}

double solverMembraneStiffness(const SourceTriangle& material) {
    double stiffness = material.stiffness;
    if (!(stiffness > 0.0) || !std::isfinite(stiffness)) {
        stiffness = material.elasticModulus * material.thickness;
    }
    if ((!(stiffness > 0.0) || !std::isfinite(stiffness)) && material.orthotropic) {
        stiffness = std::max({material.membraneE1 * material.thickness,
                              material.membraneE2 * material.thickness,
                              material.membraneG12 * material.thickness});
    }
    if (!(stiffness > 0.0) || !std::isfinite(stiffness)) {
        stiffness = std::max({std::abs(material.targetN1),
                              std::abs(material.targetN2),
                              std::abs(material.targetN12),
                              std::abs(material.forceValue),
                              1.0});
    }
    return stiffness;
}

// 绕序由参数域 (u,v) 的有向面积唯一确定，与当前 2D 布局 (x,y) 无关。
// 参数化在整张膜上是统一的，因此各裁剪片之间、展平前后绕序一致，
// flippedTriangleCount 才能真正反映布局翻面/折叠，而不是被逐三角形翻面抹掉。
void orientTrianglesToParamDomain(MembranePatternPanel* panel) {
    if (panel == nullptr) {
        return;
    }
    for (MembranePatternTriangle& triangle : panel->triangles) {
        const auto& a = panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[0])];
        const auto& b = panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[1])];
        const auto& c = panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[2])];
        const double paramArea =
            0.5 * ((b.u - a.u) * (c.v - a.v) - (b.v - a.v) * (c.u - a.u));
        if (paramArea < 0.0) {
            std::swap(triangle.vertexIndices[1], triangle.vertexIndices[2]);
        }
    }
}

std::pair<double, double> centroid2d(const MembranePatternPanel& panel) {
    double x = 0.0;
    double y = 0.0;
    if (panel.vertices.empty()) {
        return {0.0, 0.0};
    }
    for (const MembranePatternVertex& vertex : panel.vertices) {
        x += vertex.x;
        y += vertex.y;
    }
    return {x / static_cast<double>(panel.vertices.size()), y / static_cast<double>(panel.vertices.size())};
}

void normalizePanelArea(MembranePatternPanel* panel) {
    if (panel == nullptr) {
        return;
    }
    orientTrianglesToParamDomain(panel);
    updateMetrics(panel);
    if (!(panel->area3d > 1.0e-12) || !(panel->area2d > 1.0e-12)) {
        return;
    }
    const double scale = std::sqrt(panel->area3d / panel->area2d);
    const auto [cx, cy] = centroid2d(*panel);
    for (MembranePatternVertex& vertex : panel->vertices) {
        vertex.x = cx + (vertex.x - cx) * scale;
        vertex.y = cy + (vertex.y - cy) * scale;
    }
    orientTrianglesToParamDomain(panel);
    updateMetrics(panel);
}

std::vector<std::pair<double, double>> flatReferencePositions(const MembranePatternPanel& panel) {
    std::vector<std::pair<double, double>> reference;
    reference.reserve(panel.vertices.size());
    for (const MembranePatternVertex& vertex : panel.vertices) {
        reference.push_back({vertex.x, vertex.y});
    }
    return reference;
}

struct FlatReferenceDeviation {
    double rms = std::numeric_limits<double>::max();
    double max = std::numeric_limits<double>::max();
};

struct FlatReferenceScale {
    double diagonal = 1.0;
    double meanEdgeLength = 1.0;
};

FlatReferenceScale flatReferenceScale(const MembranePatternPanel& panel,
                                      const std::vector<std::pair<double, double>>& reference) {
    FlatReferenceScale scale;
    if (reference.empty()) {
        return scale;
    }

    double minX = std::numeric_limits<double>::max();
    double minY = std::numeric_limits<double>::max();
    double maxX = -std::numeric_limits<double>::max();
    double maxY = -std::numeric_limits<double>::max();
    for (const auto& point : reference) {
        minX = std::min(minX, point.first);
        minY = std::min(minY, point.second);
        maxX = std::max(maxX, point.first);
        maxY = std::max(maxY, point.second);
    }
    scale.diagonal = std::max(std::hypot(maxX - minX, maxY - minY), 1.0e-8);

    double edgeSum = 0.0;
    int edgeCount = 0;
    for (const auto& edge : uniqueEdges(panel)) {
        const int ia = edge.first;
        const int ib = edge.second;
        if (ia < 0 || ib < 0
            || static_cast<std::size_t>(ia) >= reference.size()
            || static_cast<std::size_t>(ib) >= reference.size()) {
            continue;
        }
        const auto& a = reference[static_cast<std::size_t>(ia)];
        const auto& b = reference[static_cast<std::size_t>(ib)];
        const double length = std::hypot(b.first - a.first, b.second - a.second);
        if (length > 1.0e-10 && std::isfinite(length)) {
            edgeSum += length;
            ++edgeCount;
        }
    }
    scale.meanEdgeLength = edgeCount > 0 ? edgeSum / static_cast<double>(edgeCount) : scale.diagonal;
    scale.meanEdgeLength = std::max(scale.meanEdgeLength, 1.0e-8);
    return scale;
}

FlatReferenceDeviation flatReferenceDeviation(const MembranePatternPanel& panel,
                                              const std::vector<std::pair<double, double>>& reference) {
    FlatReferenceDeviation deviation;
    const int vertexCount = static_cast<int>(panel.vertices.size());
    if (vertexCount <= 0 || reference.size() != panel.vertices.size()) {
        return deviation;
    }

    double cx = 0.0;
    double cy = 0.0;
    double rx = 0.0;
    double ry = 0.0;
    const double invCount = 1.0 / static_cast<double>(vertexCount);
    for (int idx = 0; idx < vertexCount; ++idx) {
        const MembranePatternVertex& vertex = panel.vertices[static_cast<std::size_t>(idx)];
        cx += vertex.x;
        cy += vertex.y;
        rx += reference[static_cast<std::size_t>(idx)].first;
        ry += reference[static_cast<std::size_t>(idx)].second;
    }
    cx *= invCount;
    cy *= invCount;
    rx *= invCount;
    ry *= invCount;

    double dot = 0.0;
    double cross = 0.0;
    for (int idx = 0; idx < vertexCount; ++idx) {
        const MembranePatternVertex& vertex = panel.vertices[static_cast<std::size_t>(idx)];
        const double x = vertex.x - cx;
        const double y = vertex.y - cy;
        const double u = reference[static_cast<std::size_t>(idx)].first - rx;
        const double v = reference[static_cast<std::size_t>(idx)].second - ry;
        dot += x * u + y * v;
        cross += x * v - y * u;
    }
    const double norm = std::hypot(dot, cross);
    const double cosTheta = norm > 1.0e-14 ? dot / norm : 1.0;
    const double sinTheta = norm > 1.0e-14 ? cross / norm : 0.0;

    double sumSquared = 0.0;
    deviation.max = 0.0;
    for (int idx = 0; idx < vertexCount; ++idx) {
        const MembranePatternVertex& vertex = panel.vertices[static_cast<std::size_t>(idx)];
        const double x = vertex.x - cx;
        const double y = vertex.y - cy;
        const double alignedX = rx + cosTheta * x - sinTheta * y;
        const double alignedY = ry + sinTheta * x + cosTheta * y;
        const double dx = alignedX - reference[static_cast<std::size_t>(idx)].first;
        const double dy = alignedY - reference[static_cast<std::size_t>(idx)].second;
        const double distance = std::hypot(dx, dy);
        sumSquared += distance * distance;
        deviation.max = std::max(deviation.max, distance);
    }
    deviation.rms = std::sqrt(sumSquared / static_cast<double>(vertexCount));
    return deviation;
}

bool staysNearFlatReference(const MembranePatternPanel& panel,
                            const std::vector<std::pair<double, double>>& reference,
                            double rmsDiagonalFraction,
                            double maxDiagonalFraction,
                            double rmsMeanEdgeFactor,
                            double maxMeanEdgeFactor) {
    const FlatReferenceDeviation deviation = flatReferenceDeviation(panel, reference);
    if (!std::isfinite(deviation.rms) || !std::isfinite(deviation.max)) {
        return false;
    }
    const FlatReferenceScale scale = flatReferenceScale(panel, reference);
    const double rmsLimit =
        std::min(rmsDiagonalFraction * scale.diagonal, rmsMeanEdgeFactor * scale.meanEdgeLength);
    const double maxLimit =
        std::min(maxDiagonalFraction * scale.diagonal, maxMeanEdgeFactor * scale.meanEdgeLength);
    return deviation.rms <= std::max(rmsLimit, 1.0e-8)
           && deviation.max <= std::max(maxLimit, 1.0e-8);
}

void initializePanelByPcaProjection(MembranePatternPanel* panel) {
    if (panel == nullptr || panel->vertices.size() < 3) {
        return;
    }

    Vector3 centroid = Vector3::Zero();
    for (const MembranePatternVertex& vertex : panel->vertices) {
        centroid += vertex.xyz;
    }
    centroid /= static_cast<double>(panel->vertices.size());

    gt::math::Matrix3 covariance = gt::math::Matrix3::Zero();
    for (const MembranePatternVertex& vertex : panel->vertices) {
        const Vector3 d = vertex.xyz - centroid;
        covariance += d * d.transpose();
    }
    gt::math::DenseEigenSolver solver(covariance);
    if (solver.info() != Eigen::Success) {
        return;
    }
    Vector3 axisX = solver.eigenvectors().col(2);
    Vector3 axisY = solver.eigenvectors().col(1);
    if (axisX.squaredNorm() <= 1.0e-14 || axisY.squaredNorm() <= 1.0e-14) {
        return;
    }
    axisX.normalize();
    axisY = (axisY - axisX * axisY.dot(axisX));
    if (axisY.squaredNorm() <= 1.0e-14) {
        return;
    }
    axisY.normalize();

    for (MembranePatternVertex& vertex : panel->vertices) {
        const Vector3 d = vertex.xyz - centroid;
        vertex.x = d.dot(axisX);
        vertex.y = d.dot(axisY);
    }
    orientTrianglesToParamDomain(panel);
    // PCA 特征向量符号任意，投影可能整体镜像；定向与参数域相反时翻转 y，
    // 保证所有裁剪片同面朝上（膜材正反面一致）。
    double totalSignedArea = 0.0;
    for (const MembranePatternTriangle& triangle : panel->triangles) {
        totalSignedArea += triangleArea2d(panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[0])],
                                          panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[1])],
                                          panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[2])]);
    }
    if (totalSignedArea < 0.0) {
        for (MembranePatternVertex& vertex : panel->vertices) {
            vertex.y = -vertex.y;
        }
    }
    updateMetrics(panel);
    normalizePanelArea(panel);
}

void initializePanelByTriangleUnfolding(MembranePatternPanel* panel) {
    if (panel == nullptr || panel->vertices.size() < 3 || panel->triangles.empty()) {
        return;
    }

    orientTrianglesToParamDomain(panel);
    updateMetrics(panel);
    const double baselineEdgeError = panel->edgeErrorRms;
    const double baselineAreaRatio = panel->areaRatio;
    const int baselineFlipped = panel->flippedTriangleCount;
    const std::vector<MembranePatternVertex> baselineVertices = panel->vertices;
    std::vector<std::pair<double, double>> baselineReference;
    baselineReference.reserve(baselineVertices.size());
    for (const MembranePatternVertex& vertex : baselineVertices) {
        baselineReference.push_back({vertex.x, vertex.y});
    }

    struct TriangleRef {
        int triangleIndex = -1;
        int localEdge = 0;
    };
    std::map<std::pair<int, int>, std::vector<TriangleRef>> edgeToTriangles;
    for (std::size_t triangleIndex = 0; triangleIndex < panel->triangles.size(); ++triangleIndex) {
        const MembranePatternTriangle& triangle = panel->triangles[triangleIndex];
        for (int local = 0; local < 3; ++local) {
            int a = triangle.vertexIndices[static_cast<std::size_t>(local)];
            int b = triangle.vertexIndices[static_cast<std::size_t>((local + 1) % 3)];
            if (a < 0 || b < 0
                || static_cast<std::size_t>(a) >= panel->vertices.size()
                || static_cast<std::size_t>(b) >= panel->vertices.size()) {
                continue;
            }
            if (a > b) {
                std::swap(a, b);
            }
            edgeToTriangles[{a, b}].push_back({static_cast<int>(triangleIndex), local});
        }
    }

    int seedTriangle = -1;
    double seedArea = 0.0;
    for (std::size_t triangleIndex = 0; triangleIndex < panel->triangles.size(); ++triangleIndex) {
        const MembranePatternTriangle& triangle = panel->triangles[triangleIndex];
        const int ia = triangle.vertexIndices[0];
        const int ib = triangle.vertexIndices[1];
        const int ic = triangle.vertexIndices[2];
        if (ia < 0 || ib < 0 || ic < 0
            || static_cast<std::size_t>(ia) >= panel->vertices.size()
            || static_cast<std::size_t>(ib) >= panel->vertices.size()
            || static_cast<std::size_t>(ic) >= panel->vertices.size()) {
            continue;
        }
        const double area = triangleArea3d(panel->vertices[static_cast<std::size_t>(ia)].xyz,
                                           panel->vertices[static_cast<std::size_t>(ib)].xyz,
                                           panel->vertices[static_cast<std::size_t>(ic)].xyz);
        if (area > seedArea && std::isfinite(area)) {
            seedArea = area;
            seedTriangle = static_cast<int>(triangleIndex);
        }
    }
    if (seedTriangle < 0 || !(seedArea > 1.0e-12)) {
        return;
    }

    std::vector<bool> placedVertices(panel->vertices.size(), false);
    std::vector<bool> placedTriangles(panel->triangles.size(), false);
    std::queue<int> queue;

    auto edgeLength3d = [&](int a, int b) {
        if (a < 0 || b < 0
            || static_cast<std::size_t>(a) >= panel->vertices.size()
            || static_cast<std::size_t>(b) >= panel->vertices.size()) {
            return 0.0;
        }
        return (panel->vertices[static_cast<std::size_t>(b)].xyz
                - panel->vertices[static_cast<std::size_t>(a)].xyz).norm();
    };

    // (a,b) 是三角形绕序中的正向边时返回 +1，反向边返回 -1，不属于该三角形返回 0。
    auto windingParity = [](const MembranePatternTriangle& triangle, int a, int b) {
        for (int local = 0; local < 3; ++local) {
            const int from = triangle.vertexIndices[static_cast<std::size_t>(local)];
            const int to = triangle.vertexIndices[static_cast<std::size_t>((local + 1) % 3)];
            if (from == a && to == b) {
                return 1;
            }
            if (from == b && to == a) {
                return -1;
            }
        }
        return 0;
    };

    // 新顶点放在使三角形按固定绕序保持正有向面积的一侧；取向只由绕序决定，
    // 不参照 PCA 投影布局（投影折叠时基线取向不可信）。
    auto placeOppositeVertex = [&](int a, int b, int c, bool wantPositive) {
        const double lab = edgeLength3d(a, b);
        const double lac = edgeLength3d(a, c);
        const double lbc = edgeLength3d(b, c);
        if (!(lab > 1.0e-10) || !(lac > 1.0e-10) || !(lbc > 1.0e-10)) {
            return false;
        }
        const MembranePatternVertex& va = panel->vertices[static_cast<std::size_t>(a)];
        const MembranePatternVertex& vb = panel->vertices[static_cast<std::size_t>(b)];
        const double dx = vb.x - va.x;
        const double dy = vb.y - va.y;
        const double flatLength = std::hypot(dx, dy);
        if (!(flatLength > 1.0e-10) || !std::isfinite(flatLength)) {
            return false;
        }

        const double along = std::clamp((lac * lac + flatLength * flatLength - lbc * lbc)
                                            / (2.0 * flatLength),
                                        -lac,
                                        lac);
        const double height2 = lac * lac - along * along;
        if (!(height2 > 1.0e-14) || !std::isfinite(height2)) {
            return false;
        }
        const double height = std::sqrt(height2);
        const double ux = dx / flatLength;
        const double uy = dy / flatLength;
        const double leftX = va.x + along * ux - height * uy;
        const double leftY = va.y + along * uy + height * ux;
        const double rightX = va.x + along * ux + height * uy;
        const double rightY = va.y + along * uy - height * ux;

        const double candidateAreaLeft = 0.5 * ((vb.x - va.x) * (leftY - va.y)
                                                - (vb.y - va.y) * (leftX - va.x));
        const bool useLeft = wantPositive ? candidateAreaLeft >= 0.0 : candidateAreaLeft < 0.0;

        MembranePatternVertex& vc = panel->vertices[static_cast<std::size_t>(c)];
        vc.x = useLeft ? leftX : rightX;
        vc.y = useLeft ? leftY : rightY;
        return std::isfinite(vc.x) && std::isfinite(vc.y);
    };

    const MembranePatternTriangle& seed = panel->triangles[static_cast<std::size_t>(seedTriangle)];
    const int sa = seed.vertexIndices[0];
    const int sb = seed.vertexIndices[1];
    const int sc = seed.vertexIndices[2];
    const double lab = edgeLength3d(sa, sb);
    const double lac = edgeLength3d(sa, sc);
    const double lbc = edgeLength3d(sb, sc);
    if (!(lab > 1.0e-10) || !(lac > 1.0e-10) || !(lbc > 1.0e-10)) {
        return;
    }
    panel->vertices[static_cast<std::size_t>(sa)].x = 0.0;
    panel->vertices[static_cast<std::size_t>(sa)].y = 0.0;
    panel->vertices[static_cast<std::size_t>(sb)].x = lab;
    panel->vertices[static_cast<std::size_t>(sb)].y = 0.0;
    if (!placeOppositeVertex(sa, sb, sc, true)) {
        panel->vertices = baselineVertices;
        return;
    }
    placedVertices[static_cast<std::size_t>(sa)] = true;
    placedVertices[static_cast<std::size_t>(sb)] = true;
    placedVertices[static_cast<std::size_t>(sc)] = true;
    placedTriangles[static_cast<std::size_t>(seedTriangle)] = true;
    queue.push(seedTriangle);

    auto pushNeighborTriangles = [&](const MembranePatternTriangle& triangle) {
        for (int local = 0; local < 3; ++local) {
            int a = triangle.vertexIndices[static_cast<std::size_t>(local)];
            int b = triangle.vertexIndices[static_cast<std::size_t>((local + 1) % 3)];
            if (a > b) {
                std::swap(a, b);
            }
            const auto edgeIt = edgeToTriangles.find({a, b});
            if (edgeIt == edgeToTriangles.end()) {
                continue;
            }
            for (const TriangleRef& ref : edgeIt->second) {
                if (ref.triangleIndex >= 0
                    && static_cast<std::size_t>(ref.triangleIndex) < placedTriangles.size()
                    && !placedTriangles[static_cast<std::size_t>(ref.triangleIndex)]) {
                    queue.push(ref.triangleIndex);
                }
            }
        }
    };
    pushNeighborTriangles(seed);

    int placedTriangleCount = 1;
    while (!queue.empty()) {
        const int triangleIndex = queue.front();
        queue.pop();
        if (triangleIndex < 0
            || static_cast<std::size_t>(triangleIndex) >= panel->triangles.size()
            || placedTriangles[static_cast<std::size_t>(triangleIndex)]) {
            continue;
        }
        const MembranePatternTriangle& triangle = panel->triangles[static_cast<std::size_t>(triangleIndex)];
        int known[2] = {-1, -1};
        int unknown = -1;
        int knownCount = 0;
        for (int vertexIndex : triangle.vertexIndices) {
            if (vertexIndex < 0 || static_cast<std::size_t>(vertexIndex) >= placedVertices.size()) {
                knownCount = -1;
                break;
            }
            if (placedVertices[static_cast<std::size_t>(vertexIndex)]) {
                if (knownCount < 2) {
                    known[knownCount] = vertexIndex;
                }
                ++knownCount;
            } else {
                unknown = vertexIndex;
            }
        }
        if (knownCount == 3) {
            placedTriangles[static_cast<std::size_t>(triangleIndex)] = true;
            ++placedTriangleCount;
            pushNeighborTriangles(triangle);
            continue;
        }
        if (knownCount != 2 || unknown < 0) {
            continue;
        }
        const int parity = windingParity(triangle, known[0], known[1]);
        if (parity == 0) {
            continue;
        }
        if (!placeOppositeVertex(known[0], known[1], unknown, parity > 0)) {
            continue;
        }
        placedVertices[static_cast<std::size_t>(unknown)] = true;
        placedTriangles[static_cast<std::size_t>(triangleIndex)] = true;
        ++placedTriangleCount;
        pushNeighborTriangles(triangle);
    }

    if (placedTriangleCount != static_cast<int>(panel->triangles.size())) {
        panel->vertices = baselineVertices;
        updateMetrics(panel);
        return;
    }

    alignPanelRigidToReference(panel, baselineReference);
    updateMetrics(panel);
    // 基线（PCA 投影）本身有翻面时优先采用无翻面的展开结果，即使边长误差
    // 略有退步；基线干净时仍要求展开带来实际改善。
    const bool unfoldClean = std::isfinite(panel->edgeErrorRms)
                             && panel->flippedTriangleCount == 0
                             && panel->boundarySelfIntersectionCount == 0;
    const bool edgeImproved =
        baselineFlipped > 0
        || panel->edgeErrorRms <= 0.98 * std::max(baselineEdgeError, 1.0e-12);
    const bool improved = unfoldClean
                          && edgeImproved
                          && std::abs(panel->areaRatio - 1.0)
                                 <= std::max(0.25, 1.5 * std::abs(baselineAreaRatio - 1.0) + 0.02);
    if (!improved) {
        panel->vertices = baselineVertices;
        updateMetrics(panel);
    }
}

void alignPanelRigidToReference(MembranePatternPanel* panel,
                                const std::vector<std::pair<double, double>>& reference) {
    if (panel == nullptr || panel->vertices.empty() || reference.size() != panel->vertices.size()) {
        return;
    }

    double cx = 0.0;
    double cy = 0.0;
    double rx = 0.0;
    double ry = 0.0;
    const double invCount = 1.0 / static_cast<double>(panel->vertices.size());
    for (std::size_t idx = 0; idx < panel->vertices.size(); ++idx) {
        cx += panel->vertices[idx].x;
        cy += panel->vertices[idx].y;
        rx += reference[idx].first;
        ry += reference[idx].second;
    }
    cx *= invCount;
    cy *= invCount;
    rx *= invCount;
    ry *= invCount;

    double dot = 0.0;
    double cross = 0.0;
    for (std::size_t idx = 0; idx < panel->vertices.size(); ++idx) {
        const double x = panel->vertices[idx].x - cx;
        const double y = panel->vertices[idx].y - cy;
        const double u = reference[idx].first - rx;
        const double v = reference[idx].second - ry;
        dot += x * u + y * v;
        cross += x * v - y * u;
    }
    const double norm = std::hypot(dot, cross);
    if (norm <= 1.0e-14) {
        for (MembranePatternVertex& vertex : panel->vertices) {
            vertex.x += rx - cx;
            vertex.y += ry - cy;
        }
        return;
    }

    const double cosTheta = dot / norm;
    const double sinTheta = cross / norm;
    for (MembranePatternVertex& vertex : panel->vertices) {
        const double x = vertex.x - cx;
        const double y = vertex.y - cy;
        vertex.x = rx + cosTheta * x - sinTheta * y;
        vertex.y = ry + sinTheta * x + cosTheta * y;
    }
}

// 展平布局做仅旋转的 Procrustes 对齐到参数域 (u,v)：u 轴即裁剪方向/织物经向，
// 各裁剪片在版面上的取向也随之一致。
void alignPanelToParamFrame(MembranePatternPanel* panel) {
    if (panel == nullptr || panel->vertices.empty()) {
        return;
    }
    std::vector<std::pair<double, double>> reference;
    reference.reserve(panel->vertices.size());
    for (const MembranePatternVertex& vertex : panel->vertices) {
        reference.push_back({vertex.u, vertex.v});
    }
    alignPanelRigidToReference(panel, reference);
}

// 织物经向在展平图中的方向：逐三角形把源单元的 3D 材料主方向经该三角形
// 3D→2D 的仿射映射搬到展平坐标，按面积加权做轴向平均（倍角，方向无正负）。
// 材料无显式主方向时取 u 轴（alignPanelToParamFrame 之后即 +x）。
void updatePanelWarpDirection(MembranePatternPanel* panel,
                              const std::unordered_map<int, SourceTriangle>& sourceById) {
    if (panel == nullptr) {
        return;
    }
    double sumCos = 0.0;
    double sumSin = 0.0;
    double totalWeight = 0.0;
    for (const MembranePatternTriangle& triangle : panel->triangles) {
        const auto sourceIt = sourceById.find(triangle.sourceElementId);
        if (sourceIt == sourceById.end() || !hasExplicitMembranePrincipalDirection(sourceIt->second)) {
            continue;
        }
        Vector3 direction = Vector3::Zero();
        if (!membranePrincipalDirection3d(sourceIt->second, &direction)) {
            continue;
        }
        const MembranePatternVertex& a = panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[0])];
        const MembranePatternVertex& b = panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[1])];
        const MembranePatternVertex& c = panel->vertices[static_cast<std::size_t>(triangle.vertexIndices[2])];
        const Vector3 e1 = b.xyz - a.xyz;
        const Vector3 e2 = c.xyz - a.xyz;
        const double g11 = e1.dot(e1);
        const double g12 = e1.dot(e2);
        const double g22 = e2.dot(e2);
        const double det = g11 * g22 - g12 * g12;
        if (!(det > 1.0e-12 * std::max(1.0e-30, g11 * g22))) {
            continue;
        }
        // direction ≈ alpha·e1 + beta·e2（三角形平面内最小二乘）。
        const double r1 = direction.dot(e1);
        const double r2 = direction.dot(e2);
        const double alpha = (g22 * r1 - g12 * r2) / det;
        const double beta = (g11 * r2 - g12 * r1) / det;
        const double fx = alpha * (b.x - a.x) + beta * (c.x - a.x);
        const double fy = alpha * (b.y - a.y) + beta * (c.y - a.y);
        if (!(std::hypot(fx, fy) > 1.0e-12) || !std::isfinite(fx) || !std::isfinite(fy)) {
            continue;
        }
        const double angle = std::atan2(fy, fx);
        const double weight = 0.5 * std::sqrt(det);
        sumCos += weight * std::cos(2.0 * angle);
        sumSin += weight * std::sin(2.0 * angle);
        totalWeight += weight;
    }
    if (totalWeight > 0.0 && std::hypot(sumCos, sumSin) > 1.0e-6 * totalWeight) {
        panel->warpAngle = 0.5 * std::atan2(sumSin, sumCos);
        panel->warpFromMaterial = true;
    } else {
        panel->warpAngle = 0.0;
        panel->warpFromMaterial = false;
    }
}

void relaxPanel(MembranePatternPanel* panel,
                const std::unordered_map<int, SourceTriangle>& sourceById,
                int iterations,
                const MembraneCuttingProgressCallback& progressCallback = {},
                const QString& panelName = QString(),
                int currentPanel = 0,
                int totalPanels = 0) {
    if (panel == nullptr || panel->vertices.empty() || panel->triangles.empty()) {
        return;
    }
    initializePanelByPcaProjection(panel);
    initializePanelByTriangleUnfolding(panel);
    initializePanelByEdgeLengthFlattening(panel, std::clamp(iterations / 2, 20, 240));

    updateMetrics(panel);
    updatePanelStressMetrics(panel, sourceById);
    const std::vector<MembranePatternVertex> beforeTargetMetricVertices = panel->vertices;
    const std::vector<std::pair<double, double>> beforeTargetMetricReference = flatReferencePositions(*panel);
    const double beforeTargetMetricStressError = panel->stressErrorRms;
    const double beforeTargetMetricEdgeErrorMax = panel->edgeErrorMax;
    const double beforeTargetMetricAreaRatio =
        panel->area3d > 1.0e-12 ? panel->area2d / panel->area3d : 1.0;

    initializePanelByTargetMetricFlattening(panel, sourceById, std::clamp(iterations / 2, 20, 240));
    updateMetrics(panel);
    updatePanelStressMetrics(panel, sourceById);
    const double targetMetricAreaRatio =
        panel->area3d > 1.0e-12 ? panel->area2d / panel->area3d : 1.0;
    const bool targetMetricShapeOk =
        panel->flippedTriangleCount == 0
        && panel->boundarySelfIntersectionCount == 0
        && std::isfinite(targetMetricAreaRatio)
        && targetMetricAreaRatio >= 0.72
        && targetMetricAreaRatio <= 1.38
        && panel->edgeErrorMax <= std::max(0.35, 2.5 * std::max(beforeTargetMetricEdgeErrorMax, 1.0e-6));
    const bool targetMetricStressOk =
        std::isfinite(panel->stressErrorRms)
        && (panel->stressErrorRms <= 0.985 * std::max(beforeTargetMetricStressError, 1.0e-12)
            || (beforeTargetMetricStressError <= 1.0e-8
                && panel->stressErrorRms <= 5.0e-8));
    const bool targetMetricAreaImprovedOrStable =
        std::abs(targetMetricAreaRatio - 1.0)
        <= std::max(0.18, 1.35 * std::abs(beforeTargetMetricAreaRatio - 1.0) + 0.02);
    const bool targetMetricStaysNearReference =
        staysNearFlatReference(*panel, beforeTargetMetricReference, 0.080, 0.260, 2.50, 7.00);
    if (!targetMetricShapeOk
        || !targetMetricStressOk
        || !targetMetricAreaImprovedOrStable
        || !targetMetricStaysNearReference) {
        panel->vertices = beforeTargetMetricVertices;
        orientTrianglesToParamDomain(panel);
        updateMetrics(panel);
        updatePanelStressMetrics(panel, sourceById);
    }

    const std::vector<MembranePatternVertex> beforeFinalLmVertices = panel->vertices;
    const double beforeFinalLmStressError = panel->stressErrorRms;
    const double beforeFinalLmEdgeErrorMax = panel->edgeErrorMax;
    const double beforeFinalLmAreaRatio =
        panel->area3d > 1.0e-12 ? panel->area2d / panel->area3d : 1.0;
    const std::vector<std::pair<double, double>> reference = flatReferencePositions(*panel);

    struct TriangleTarget {
        int a = 0;
        int b = 0;
        int c = 0;
        std::array<double, 3> currentMetric = {0.0, 0.0, 0.0};
        double area3d = 0.0;
        double minSignedArea = 0.0;
        double targetN1 = 0.0;
        double targetN2 = 0.0;
        double targetN12 = 0.0;
        double residualScale = 1.0;
        double residualWeight = 1.0;
        SourceTriangle material;
    };

    std::vector<TriangleTarget> triangleTargets;
    triangleTargets.reserve(panel->triangles.size());
    double meanArea = 0.0;
    for (const MembranePatternTriangle& triangle : panel->triangles) {
        const int ia = triangle.vertexIndices[0];
        const int ib = triangle.vertexIndices[1];
        const int ic = triangle.vertexIndices[2];
        if (ia < 0 || ib < 0 || ic < 0
            || static_cast<std::size_t>(ia) >= panel->vertices.size()
            || static_cast<std::size_t>(ib) >= panel->vertices.size()
            || static_cast<std::size_t>(ic) >= panel->vertices.size()) {
            continue;
        }
        const MembranePatternVertex& a = panel->vertices[static_cast<std::size_t>(ia)];
        const MembranePatternVertex& b = panel->vertices[static_cast<std::size_t>(ib)];
        const MembranePatternVertex& c = panel->vertices[static_cast<std::size_t>(ic)];
        const double area = triangleArea3d(a.xyz, b.xyz, c.xyz);
        const auto materialIt = sourceById.find(triangle.sourceElementId);
        if (area <= 1.0e-12 || materialIt == sourceById.end()) {
            continue;
        }
        const SourceTriangle material =
            materialInTriangleFrame(materialIt->second, a.xyz, b.xyz, c.xyz);
        const double targetScale = std::max({std::abs(material.targetN1),
                                             std::abs(material.targetN2),
                                             std::abs(material.targetN12),
                                             std::abs(material.forceValue),
                                             1.0});
        triangleTargets.push_back({ia,
                                   ib,
                                   ic,
                                   metricFrom3d(a.xyz, b.xyz, c.xyz),
                                   area,
                                   std::max(1.0e-12, 1.0e-5 * area),
                                   material.targetN1,
                                   material.targetN2,
                                   material.targetN12,
                                   targetScale,
                                   1.0,
                                   material});
        meanArea += area;
    }

    if (triangleTargets.empty()) {
        updateMetrics(panel);
        return;
    }
    meanArea /= static_cast<double>(triangleTargets.size());
    meanArea = std::max(meanArea, 1.0e-12);
    for (TriangleTarget& target : triangleTargets) {
        target.residualWeight = std::sqrt(std::max(target.area3d, 1.0e-12) / meanArea);
    }

    const int vertexCount = static_cast<int>(panel->vertices.size());
    const int variableCount = 2 * vertexCount;
    const int stressResidualCount = static_cast<int>(3 * triangleTargets.size());
    const int supportResidualCount = 2 * vertexCount;
    const int residualCount = stressResidualCount + supportResidualCount;
    const double supportLength =
        std::sqrt(std::max(meanArea * static_cast<double>(triangleTargets.size())
                               / std::max(1, vertexCount),
                           1.0e-12));
    double referenceMinX = std::numeric_limits<double>::max();
    double referenceMinY = std::numeric_limits<double>::max();
    double referenceMaxX = -std::numeric_limits<double>::max();
    double referenceMaxY = -std::numeric_limits<double>::max();
    for (const auto& point : reference) {
        referenceMinX = std::min(referenceMinX, point.first);
        referenceMinY = std::min(referenceMinY, point.second);
        referenceMaxX = std::max(referenceMaxX, point.first);
        referenceMaxY = std::max(referenceMaxY, point.second);
    }
    const double referenceDiagonal =
        std::max(std::hypot(referenceMaxX - referenceMinX, referenceMaxY - referenceMinY), supportLength);
    Eigen::VectorXd x(variableCount);
    for (int idx = 0; idx < vertexCount; ++idx) {
        const MembranePatternVertex& vertex = panel->vertices[static_cast<std::size_t>(idx)];
        x[2 * idx] = vertex.x;
        x[2 * idx + 1] = vertex.y;
    }

    struct FlatShapeStats {
        double area2d = 0.0;
        double areaRatio = 1.0;
        double edgeErrorMax = 0.0;
        int collapsedTriangles = 0;
    };
    struct EdgeLengthTarget {
        int a = 0;
        int b = 0;
        double length3d = 0.0;
    };
    std::vector<EdgeLengthTarget> edgeLengthTargets;
    edgeLengthTargets.reserve(uniqueEdges(*panel).size());
    for (const auto& edge : uniqueEdges(*panel)) {
        const int ia = edge.first;
        const int ib = edge.second;
        if (ia < 0 || ib < 0
            || static_cast<std::size_t>(ia) >= panel->vertices.size()
            || static_cast<std::size_t>(ib) >= panel->vertices.size()) {
            continue;
        }
        const double length = (panel->vertices[static_cast<std::size_t>(ib)].xyz
                               - panel->vertices[static_cast<std::size_t>(ia)].xyz).norm();
        if (length > 1.0e-10 && std::isfinite(length)) {
            edgeLengthTargets.push_back({ia, ib, length});
        }
    }
    const double totalArea3d = std::accumulate(triangleTargets.begin(),
                                               triangleTargets.end(),
                                               0.0,
                                               [](double sum, const TriangleTarget& target) {
                                                   return sum + target.area3d;
                                               });
    auto flatShapeStats = [&](const Eigen::VectorXd& coords) {
        FlatShapeStats stats;
        for (const TriangleTarget& target : triangleTargets) {
            const double ax = coords[2 * target.a];
            const double ay = coords[2 * target.a + 1];
            const double bx = coords[2 * target.b];
            const double by = coords[2 * target.b + 1];
            const double cx = coords[2 * target.c];
            const double cy = coords[2 * target.c + 1];
            const double area = 0.5 * ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax));
            if (!(area > target.minSignedArea) || !std::isfinite(area)) {
                ++stats.collapsedTriangles;
            }
            stats.area2d += std::max(0.0, area);
        }
        stats.areaRatio = totalArea3d > 1.0e-12 ? stats.area2d / totalArea3d : 1.0;
        for (const EdgeLengthTarget& edge : edgeLengthTargets) {
            const double ax = coords[2 * edge.a];
            const double ay = coords[2 * edge.a + 1];
            const double bx = coords[2 * edge.b];
            const double by = coords[2 * edge.b + 1];
            const double length2d = std::hypot(bx - ax, by - ay);
            stats.edgeErrorMax = std::max(stats.edgeErrorMax, std::abs(length2d - edge.length3d) / edge.length3d);
        }
        return stats;
    };
    const FlatShapeStats initialShapeStats = flatShapeStats(x);

    auto triangleSignedArea = [](const Eigen::VectorXd& coords, const TriangleTarget& target) {
        const double ax = coords[2 * target.a];
        const double ay = coords[2 * target.a + 1];
        const double bx = coords[2 * target.b];
        const double by = coords[2 * target.b + 1];
        const double cx = coords[2 * target.c];
        const double cy = coords[2 * target.c + 1];
        return 0.5 * ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax));
    };

    auto stressResidual = [&](const Eigen::VectorXd& coords,
                              const TriangleTarget& target,
                              std::array<double, 3>* residualOut) {
        if (residualOut == nullptr) {
            return false;
        }
        const double ax = coords[2 * target.a];
        const double ay = coords[2 * target.a + 1];
        const double bx = coords[2 * target.b];
        const double by = coords[2 * target.b + 1];
        const double cx = coords[2 * target.c];
        const double cy = coords[2 * target.c + 1];
        const double signedArea = 0.5 * ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax));
        if (!(signedArea > target.minSignedArea)) {
            return false;
        }

        CuttingStress stress;
        if (!computeCuttingStress(target.currentMetric,
                                  metricFrom2d(ax, ay, bx, by, cx, cy),
                                  target.material,
                                  &stress)) {
            return false;
        }
        const double factor = target.residualWeight / target.residualScale;
        *residualOut = {factor * (stress.N1 - target.targetN1),
                        factor * (stress.N2 - target.targetN2),
                        factor * (stress.N12 - target.targetN12)};
        return std::isfinite((*residualOut)[0])
               && std::isfinite((*residualOut)[1])
               && std::isfinite((*residualOut)[2]);
    };

    auto hasCollapsedTriangle = [&](const Eigen::VectorXd& coords) {
        for (const TriangleTarget& target : triangleTargets) {
            if (triangleSignedArea(coords, target) <= target.minSignedArea) {
                return true;
            }
        }
        return false;
    };

    auto evaluate = [&](const Eigen::VectorXd& coords,
                        double supportWeight,
                        Eigen::VectorXd* residuals,
                        Eigen::SparseMatrix<double>* jacobian) {
        if (residuals != nullptr) {
            residuals->setZero(residualCount);
        }
        std::vector<Eigen::Triplet<double>> triplets;
        if (jacobian != nullptr) {
            triplets.reserve(triangleTargets.size() * 18 + static_cast<std::size_t>(supportResidualCount));
        }

        int row = 0;
        for (const TriangleTarget& target : triangleTargets) {
            std::array<double, 3> baseResidual = {1.0e6, 1.0e6, 1.0e6};
            const bool validBase = stressResidual(coords, target, &baseResidual);
            if (residuals != nullptr) {
                (*residuals)[row] = baseResidual[0];
                (*residuals)[row + 1] = baseResidual[1];
                (*residuals)[row + 2] = baseResidual[2];
            }
            if (jacobian != nullptr && validBase) {
                const std::array<int, 6> columns = {
                    2 * target.a,
                    2 * target.a + 1,
                    2 * target.b,
                    2 * target.b + 1,
                    2 * target.c,
                    2 * target.c + 1
                };
                for (int column : columns) {
                    Eigen::VectorXd perturbed = coords;
                    const double step = 1.0e-6 * std::max(1.0, std::abs(coords[column]));
                    perturbed[column] += step;
                    std::array<double, 3> perturbedResidual = baseResidual;
                    bool validPerturbed = stressResidual(perturbed, target, &perturbedResidual);
                    double actualStep = step;
                    if (!validPerturbed) {
                        perturbed = coords;
                        perturbed[column] -= step;
                        actualStep = -step;
                        validPerturbed = stressResidual(perturbed, target, &perturbedResidual);
                    }
                    if (!validPerturbed || std::abs(actualStep) <= 1.0e-18) {
                        continue;
                    }
                    for (int component = 0; component < 3; ++component) {
                        triplets.emplace_back(row + component,
                                              column,
                                              (perturbedResidual[static_cast<std::size_t>(component)]
                                               - baseResidual[static_cast<std::size_t>(component)])
                                                  / actualStep);
                    }
                }
            }
            row += 3;
        }
        const double supportFactor = supportWeight / supportLength;
        for (int idx = 0; idx < vertexCount; ++idx) {
            const int xColumn = 2 * idx;
            const int yColumn = xColumn + 1;
            if (residuals != nullptr && supportWeight > 0.0) {
                (*residuals)[row] = supportFactor * (coords[xColumn] - reference[static_cast<std::size_t>(idx)].first);
                (*residuals)[row + 1] =
                    supportFactor * (coords[yColumn] - reference[static_cast<std::size_t>(idx)].second);
            }
            if (jacobian != nullptr && supportWeight > 0.0) {
                triplets.emplace_back(row, xColumn, supportFactor);
                triplets.emplace_back(row + 1, yColumn, supportFactor);
            }
            row += 2;
        }
        if (jacobian != nullptr) {
            jacobian->resize(residualCount, variableCount);
            jacobian->setFromTriplets(triplets.begin(), triplets.end());
            jacobian->makeCompressed();
        }
    };

    auto acceptableFlatShape = [&](const Eigen::VectorXd& coords) {
        const FlatShapeStats stats = flatShapeStats(coords);
        if (stats.collapsedTriangles > 0 || !std::isfinite(stats.areaRatio)) {
            return false;
        }
        const double baseAreaDeviation = std::abs(initialShapeStats.areaRatio - 1.0);
        const double maxAreaDeviation = std::max(0.22, 1.80 * baseAreaDeviation + 0.08);
        const double maxEdgeError =
            std::max(0.55, 3.0 * std::max(initialShapeStats.edgeErrorMax, 1.0e-6) + 0.04);
        return std::abs(stats.areaRatio - 1.0) <= maxAreaDeviation
               && stats.edgeErrorMax <= maxEdgeError;
    };
    struct ReferenceDeviation {
        double rms = 0.0;
        double max = 0.0;
    };
    auto referenceDeviation = [&](const Eigen::VectorXd& coords) {
        ReferenceDeviation deviation;
        if (coords.size() != variableCount || reference.size() != static_cast<std::size_t>(vertexCount)) {
            deviation.rms = std::numeric_limits<double>::max();
            deviation.max = std::numeric_limits<double>::max();
            return deviation;
        }

        double cx = 0.0;
        double cy = 0.0;
        double rx = 0.0;
        double ry = 0.0;
        const double invCount = 1.0 / static_cast<double>(std::max(1, vertexCount));
        for (int idx = 0; idx < vertexCount; ++idx) {
            cx += coords[2 * idx];
            cy += coords[2 * idx + 1];
            rx += reference[static_cast<std::size_t>(idx)].first;
            ry += reference[static_cast<std::size_t>(idx)].second;
        }
        cx *= invCount;
        cy *= invCount;
        rx *= invCount;
        ry *= invCount;

        double dot = 0.0;
        double cross = 0.0;
        for (int idx = 0; idx < vertexCount; ++idx) {
            const double xCoord = coords[2 * idx] - cx;
            const double yCoord = coords[2 * idx + 1] - cy;
            const double u = reference[static_cast<std::size_t>(idx)].first - rx;
            const double v = reference[static_cast<std::size_t>(idx)].second - ry;
            dot += xCoord * u + yCoord * v;
            cross += xCoord * v - yCoord * u;
        }
        const double norm = std::hypot(dot, cross);
        const double cosTheta = norm > 1.0e-14 ? dot / norm : 1.0;
        const double sinTheta = norm > 1.0e-14 ? cross / norm : 0.0;

        double sumSquared = 0.0;
        for (int idx = 0; idx < vertexCount; ++idx) {
            const double xCoord = coords[2 * idx] - cx;
            const double yCoord = coords[2 * idx + 1] - cy;
            const double alignedX = rx + cosTheta * xCoord - sinTheta * yCoord;
            const double alignedY = ry + sinTheta * xCoord + cosTheta * yCoord;
            const double dx = alignedX - reference[static_cast<std::size_t>(idx)].first;
            const double dy = alignedY - reference[static_cast<std::size_t>(idx)].second;
            const double distance = std::hypot(dx, dy);
            sumSquared += distance * distance;
            deviation.max = std::max(deviation.max, distance);
        }
        deviation.rms = std::sqrt(sumSquared / static_cast<double>(std::max(1, vertexCount)));
        return deviation;
    };
    auto staysNearReference = [&](const Eigen::VectorXd& coords, bool finalGuard) {
        const ReferenceDeviation deviation = referenceDeviation(coords);
        if (!std::isfinite(deviation.rms) || !std::isfinite(deviation.max)) {
            return false;
        }
        const double rmsLimit = finalGuard
                                    ? std::min(0.040 * referenceDiagonal, 1.10 * supportLength)
                                    : std::min(0.120 * referenceDiagonal, 3.00 * supportLength);
        const double maxLimit = finalGuard
                                    ? std::min(0.140 * referenceDiagonal, 4.00 * supportLength)
                                    : std::min(0.350 * referenceDiagonal, 8.00 * supportLength);
        return deviation.rms <= std::max(rmsLimit, 1.0e-8)
               && deviation.max <= std::max(maxLimit, 1.0e-8);
    };
    const std::vector<std::pair<int, int>> panelBoundary = panelBoundaryEdges(*panel);
    auto coordsBoundarySelfIntersects = [&](const Eigen::VectorXd& coords) {
        return countBoundarySelfIntersections(panelBoundary, [&coords](int index) {
                   return std::pair<double, double>{coords[2 * index], coords[2 * index + 1]};
               }) > 0;
    };
    auto adoptableFlatShape = [&](const Eigen::VectorXd& coords) {
        const FlatShapeStats stats = flatShapeStats(coords);
        return stats.collapsedTriangles == 0
               && std::isfinite(stats.areaRatio)
               && std::abs(stats.areaRatio - 1.0) <= 0.055
               && stats.edgeErrorMax <= 0.075
               && staysNearReference(coords, true)
               && !coordsBoundarySelfIntersects(coords);
    };
    auto stressOnlyEnergy = [&](const Eigen::VectorXd& coords) {
        Eigen::VectorXd stressResiduals(residualCount);
        evaluate(coords, 0.0, &stressResiduals, nullptr);
        return 0.5 * stressResiduals.squaredNorm();
    };

    const int count = std::clamp(iterations, 0, 1200);
    const std::array<double, 5> supportSchedule = {1.0, 0.35, 0.08, 0.012, 0.0};
    const int totalPhaseCount = static_cast<int>(supportSchedule.size());
    int globalIteration = 0;
    Eigen::VectorXd bestStressX = x;
    double bestStressEnergy = adoptableFlatShape(x) ? stressOnlyEnergy(x) : std::numeric_limits<double>::max();
    auto publishLmProgress = [&](int phase,
                                 int phaseIteration,
                                 int phaseIterations,
                                 double supportWeight,
                                 double energy,
                                 double stepNorm,
                                 double damping) {
        if (!progressCallback) {
            return;
        }
        MembraneCuttingProgress progress;
        progress.stage = QStringLiteral("应力目标 LM 展平");
        progress.panelName = panelName;
        progress.currentPanel = currentPanel;
        progress.totalPanels = totalPanels;
        progress.phase = phase;
        progress.totalPhases = totalPhaseCount;
        progress.iteration = globalIteration;
        progress.totalIterations = count;
        progress.supportWeight = supportWeight;
        progress.energy = energy;
        progress.stepNorm = stepNorm;
        progress.damping = damping;
        progressCallback(progress);
        (void) phaseIteration;
        (void) phaseIterations;
    };
    auto runLmPhase = [&](double supportWeight, int phaseIterations, int phaseNumber) {
        if (phaseIterations <= 0) {
            return;
        }
        Eigen::VectorXd residuals(residualCount);
        Eigen::SparseMatrix<double> jacobian(residualCount, variableCount);
        evaluate(x, supportWeight, &residuals, &jacobian);
        double energy = 0.5 * residuals.squaredNorm();
        double damping = 1.0e-3;
        publishLmProgress(phaseNumber, 0, phaseIterations, supportWeight, energy, 0.0, damping);
        for (int iter = 0; iter < phaseIterations; ++iter) {
            const Eigen::SparseMatrix<double> normal = jacobian.transpose() * jacobian;
            Eigen::SparseMatrix<double> system = normal;
            for (int idx = 0; idx < variableCount; ++idx) {
                system.coeffRef(idx, idx) += damping * std::max(normal.coeff(idx, idx), 1.0e-9) + 1.0e-12;
            }
            system.makeCompressed();
            const Eigen::VectorXd rhs = -jacobian.transpose() * residuals;
            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
            solver.compute(system);
            if (solver.info() != Eigen::Success) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }
            const Eigen::VectorXd step = solver.solve(rhs);
            if (solver.info() != Eigen::Success) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }
            if (!step.allFinite()) {
                break;
            }
            ++globalIteration;

            const Eigen::VectorXd candidate = x + step;
            Eigen::VectorXd candidateResiduals(residualCount);
            evaluate(candidate, supportWeight, &candidateResiduals, nullptr);
            const double candidateEnergy = 0.5 * candidateResiduals.squaredNorm();
            if (!hasCollapsedTriangle(candidate)
                && acceptableFlatShape(candidate)
                && staysNearReference(candidate, false)
                && std::isfinite(candidateEnergy)
                && candidateEnergy < energy) {
                x = candidate;
                residuals = candidateResiduals;
                evaluate(x, supportWeight, &residuals, &jacobian);
                const double previousEnergy = energy;
                energy = candidateEnergy;
                if (adoptableFlatShape(x)) {
                    const double candidateStressEnergy = supportWeight == 0.0 ? energy : stressOnlyEnergy(x);
                    if (std::isfinite(candidateStressEnergy)
                        && candidateStressEnergy < bestStressEnergy) {
                        bestStressEnergy = candidateStressEnergy;
                        bestStressX = x;
                    }
                }
                damping = std::max(1.0e-9, damping * 0.35);
                if (iter == 0 || iter + 1 == phaseIterations || (iter + 1) % 5 == 0) {
                    publishLmProgress(phaseNumber,
                                      iter + 1,
                                      phaseIterations,
                                      supportWeight,
                                      energy,
                                      step.norm(),
                                      damping);
                }
                if (std::abs(previousEnergy - energy) <= 1.0e-10 * std::max(1.0, previousEnergy)
                    || step.norm() <= 1.0e-8 * std::max(1.0, x.norm())) {
                    break;
                }
            } else {
                damping = std::min(1.0e12, damping * 8.0);
                if (iter == 0 || iter + 1 == phaseIterations || (iter + 1) % 5 == 0) {
                    publishLmProgress(phaseNumber,
                                      iter + 1,
                                      phaseIterations,
                                      supportWeight,
                                      energy,
                                      step.norm(),
                                      damping);
                }
            }
        }
    };

    if (count > 0) {
        const int phaseCount = static_cast<int>(supportSchedule.size());
        if (count < phaseCount) {
            runLmPhase(supportSchedule.back(), count, 1);
        } else {
            int remainingIterations = count;
            for (int phase = 0; phase < phaseCount; ++phase) {
                const int remainingPhases = phaseCount - phase;
                const int phaseIterations =
                    phase + 1 == phaseCount
                        ? remainingIterations
                        : std::max(1, remainingIterations / remainingPhases);
                runLmPhase(supportSchedule[static_cast<std::size_t>(phase)], phaseIterations, phase + 1);
                remainingIterations -= phaseIterations;
                if (remainingIterations <= 0) {
                    break;
                }
            }
        }
    }
    if (std::isfinite(bestStressEnergy)) {
        x = bestStressX;
    }

    for (int idx = 0; idx < vertexCount; ++idx) {
        MembranePatternVertex& vertex = panel->vertices[static_cast<std::size_t>(idx)];
        vertex.x = x[2 * idx];
        vertex.y = x[2 * idx + 1];
    }
    alignPanelRigidToReference(panel, reference);
    orientTrianglesToParamDomain(panel);
    updateMetrics(panel);
    updatePanelStressMetrics(panel, sourceById);
    const double finalLmAreaRatio = panel->area3d > 1.0e-12 ? panel->area2d / panel->area3d : 1.0;
    const bool finalLmShapeOk =
        panel->flippedTriangleCount == 0
        && panel->boundarySelfIntersectionCount == 0
        && std::isfinite(finalLmAreaRatio)
        && std::abs(finalLmAreaRatio - 1.0)
               <= std::max(0.060, 1.25 * std::abs(beforeFinalLmAreaRatio - 1.0) + 0.015)
        && panel->edgeErrorMax <= std::max(0.085, 1.75 * std::max(beforeFinalLmEdgeErrorMax, 1.0e-6) + 0.010)
        && staysNearFlatReference(*panel, reference, 0.045, 0.160, 1.25, 4.50);
    const bool finalLmStressOk =
        std::isfinite(panel->stressErrorRms)
        && panel->stressErrorRms <= std::max(beforeFinalLmStressError, 1.0e-12) * 1.002;
    if (!finalLmShapeOk || !finalLmStressOk) {
        panel->vertices = beforeFinalLmVertices;
        orientTrianglesToParamDomain(panel);
        updateMetrics(panel);
        updatePanelStressMetrics(panel, sourceById);
    }
}

// 跨片缝长-应力耦合精修：把组件内所有裁剪片放进同一个 LM。残差由三部分组成：
// 各片自己的应力目标残差（与 relaxPanel 末级一致）、每对配对缝边段"两侧 2D
// 长度相等"的残差（权重 options.seamCouplingWeight）、以及把解固定在各片已有
// 展平结果附近的支撑项。各片独立展平后参考度量在缝上不相容，缝合时强迫应变
// 会集中在缝边一层单元；耦合求解让两侧按"对应力目标伤害最小"的方式在整个面
// 内分摊缝长差。只在所有片均无塌缩、无边界自交时采纳质量能量更低的解。
void coupledSeamStressRefinement(std::vector<MembranePatternPanel>* panelsInOut,
                                 const std::unordered_map<int, SourceTriangle>& sourceById,
                                 const MembraneCuttingPatternOptions& options,
                                 const MembraneCuttingProgressCallback& progressCallback,
                                 QString* noteOut = nullptr) {
    const auto setNote = [noteOut](const QString& note) {
        if (noteOut != nullptr) {
            *noteOut = note;
        }
    };
    if (panelsInOut == nullptr || panelsInOut->empty()) {
        setNote(QStringLiteral("skipped: no panels"));
        return;
    }
    if (!options.enableSeamCouplingRefinement) {
        setNote(QStringLiteral("disabled by option"));
        return;
    }
    const double seamWeight = options.seamCouplingWeight;
    if (!(seamWeight > 0.0) || !std::isfinite(seamWeight)) {
        setNote(QStringLiteral("disabled: seamCouplingWeight=0"));
        return;
    }
    std::vector<MembranePatternPanel>& panels = *panelsInOut;

    std::vector<int> panelOffset(panels.size(), 0);
    int variableCount = 0;
    for (std::size_t panelIndex = 0; panelIndex < panels.size(); ++panelIndex) {
        panelOffset[panelIndex] = variableCount;
        variableCount += 2 * static_cast<int>(panels[panelIndex].vertices.size());
    }
    if (variableCount <= 0) {
        return;
    }
    const auto columnX = [&](int panelIndex, int vertexIndex) {
        return panelOffset[static_cast<std::size_t>(panelIndex)] + 2 * vertexIndex;
    };

    // 缝边配对：与 updateSeamLengthMismatchStats 相同的 3D 端点量化判据。
    struct SeamSide {
        int panel = -1;
        int a = 0;
        int b = 0;
    };
    struct SeamPair {
        SeamSide first;
        SeamSide second;
    };
    using PointKey = std::tuple<long long, long long, long long>;
    const auto pointKey = [](const Vector3& point) {
        constexpr double kQuantum = 1.0e-7;
        return PointKey{static_cast<long long>(std::llround(point.x() / kQuantum)),
                        static_cast<long long>(std::llround(point.y() / kQuantum)),
                        static_cast<long long>(std::llround(point.z() / kQuantum))};
    };
    std::vector<std::vector<std::pair<int, int>>> boundaryEdgesByPanel(panels.size());
    std::map<std::pair<PointKey, PointKey>, std::vector<SeamSide>> sidesByKey;
    for (std::size_t panelIndex = 0; panelIndex < panels.size(); ++panelIndex) {
        boundaryEdgesByPanel[panelIndex] = panelBoundaryEdges(panels[panelIndex]);
        for (const auto& [ia, ib] : boundaryEdgesByPanel[panelIndex]) {
            const MembranePatternVertex& a = panels[panelIndex].vertices[static_cast<std::size_t>(ia)];
            const MembranePatternVertex& b = panels[panelIndex].vertices[static_cast<std::size_t>(ib)];
            PointKey keyA = pointKey(a.xyz);
            PointKey keyB = pointKey(b.xyz);
            if (keyA == keyB) {
                continue;
            }
            if (keyB < keyA) {
                std::swap(keyA, keyB);
            }
            sidesByKey[{keyA, keyB}].push_back({static_cast<int>(panelIndex), ia, ib});
        }
    }
    std::vector<SeamPair> seamPairs;
    for (const auto& [key, sides] : sidesByKey) {
        if (sides.size() == 2) {
            seamPairs.push_back({sides[0], sides[1]});
        }
    }
    if (seamPairs.empty()) {
        setNote(QStringLiteral("skipped: no matched seam edge pairs"));
        return;
    }

    // 应力目标三角形（缺材料映射的三角形只参加塌缩守卫，不参加应力残差）。
    struct CoupledTarget {
        int panel = -1;
        int a = 0;
        int b = 0;
        int c = 0;
        std::array<double, 3> currentMetric = {0.0, 0.0, 0.0};
        double residualScale = 1.0;
        double residualWeight = 1.0;
        double targetN1 = 0.0;
        double targetN2 = 0.0;
        double targetN12 = 0.0;
        SourceTriangle material;
    };
    struct GuardTriangle {
        int panel = -1;
        int a = 0;
        int b = 0;
        int c = 0;
        double minSignedArea = 0.0;
    };
    std::vector<CoupledTarget> targets;
    std::vector<GuardTriangle> guardTriangles;
    double meanArea = 0.0;
    for (std::size_t panelIndex = 0; panelIndex < panels.size(); ++panelIndex) {
        const MembranePatternPanel& panel = panels[panelIndex];
        for (const MembranePatternTriangle& triangle : panel.triangles) {
            const int ia = triangle.vertexIndices[0];
            const int ib = triangle.vertexIndices[1];
            const int ic = triangle.vertexIndices[2];
            if (ia < 0 || ib < 0 || ic < 0
                || static_cast<std::size_t>(ia) >= panel.vertices.size()
                || static_cast<std::size_t>(ib) >= panel.vertices.size()
                || static_cast<std::size_t>(ic) >= panel.vertices.size()) {
                continue;
            }
            const MembranePatternVertex& a = panel.vertices[static_cast<std::size_t>(ia)];
            const MembranePatternVertex& b = panel.vertices[static_cast<std::size_t>(ib)];
            const MembranePatternVertex& c = panel.vertices[static_cast<std::size_t>(ic)];
            const double area = triangleArea3d(a.xyz, b.xyz, c.xyz);
            if (!(area > 1.0e-12) || !std::isfinite(area)) {
                continue;
            }
            guardTriangles.push_back({static_cast<int>(panelIndex),
                                      ia,
                                      ib,
                                      ic,
                                      std::max(1.0e-12, 1.0e-5 * area)});
            const auto materialIt = sourceById.find(triangle.sourceElementId);
            if (materialIt == sourceById.end()) {
                continue;
            }
            const SourceTriangle material =
                materialInTriangleFrame(materialIt->second, a.xyz, b.xyz, c.xyz);
            CoupledTarget target;
            target.panel = static_cast<int>(panelIndex);
            target.a = ia;
            target.b = ib;
            target.c = ic;
            target.currentMetric = metricFrom3d(a.xyz, b.xyz, c.xyz);
            target.residualScale = std::max({std::abs(material.targetN1),
                                             std::abs(material.targetN2),
                                             std::abs(material.targetN12),
                                             std::abs(material.forceValue),
                                             1.0});
            target.residualWeight = area;
            target.targetN1 = material.targetN1;
            target.targetN2 = material.targetN2;
            target.targetN12 = material.targetN12;
            target.material = material;
            targets.push_back(target);
            meanArea += area;
        }
    }
    if (targets.empty()) {
        setNote(QStringLiteral("skipped: no stress-target triangles"));
        return;
    }
    meanArea /= static_cast<double>(targets.size());
    meanArea = std::max(meanArea, 1.0e-12);
    for (CoupledTarget& target : targets) {
        target.residualWeight = std::sqrt(std::max(target.residualWeight, 1.0e-12) / meanArea);
    }

    Eigen::VectorXd x(variableCount);
    Eigen::VectorXd reference(variableCount);
    for (std::size_t panelIndex = 0; panelIndex < panels.size(); ++panelIndex) {
        const MembranePatternPanel& panel = panels[panelIndex];
        for (std::size_t vertexIndex = 0; vertexIndex < panel.vertices.size(); ++vertexIndex) {
            const int column = columnX(static_cast<int>(panelIndex), static_cast<int>(vertexIndex));
            x[column] = panel.vertices[vertexIndex].x;
            x[column + 1] = panel.vertices[vertexIndex].y;
            reference[column] = panel.vertices[vertexIndex].x;
            reference[column + 1] = panel.vertices[vertexIndex].y;
        }
    }

    const auto seamSideLength = [&](const Eigen::VectorXd& coords, const SeamSide& side) {
        const int ax = columnX(side.panel, side.a);
        const int bx = columnX(side.panel, side.b);
        return std::hypot(coords[bx] - coords[ax], coords[bx + 1] - coords[ax + 1]);
    };
    double meanSeamLength = 0.0;
    for (const SeamPair& pair : seamPairs) {
        meanSeamLength += 0.5 * (seamSideLength(x, pair.first) + seamSideLength(x, pair.second));
    }
    meanSeamLength /= static_cast<double>(seamPairs.size());
    if (!(meanSeamLength > 1.0e-10) || !std::isfinite(meanSeamLength)) {
        setNote(QStringLiteral("skipped: degenerate seam lengths"));
        return;
    }

    const int stressResidualCount = static_cast<int>(3 * targets.size());
    const int seamResidualCount = static_cast<int>(seamPairs.size());
    const int supportResidualCount = variableCount;
    const int residualCount = stressResidualCount + seamResidualCount + supportResidualCount;
    const double supportLength =
        std::sqrt(std::max(meanArea * static_cast<double>(targets.size())
                               / std::max(1, variableCount / 2),
                           1.0e-12));

    auto stressResidual = [&](const Eigen::VectorXd& coords,
                              const CoupledTarget& target,
                              std::array<double, 3>* residualOut) {
        if (residualOut == nullptr) {
            return false;
        }
        const int axCol = columnX(target.panel, target.a);
        const int bxCol = columnX(target.panel, target.b);
        const int cxCol = columnX(target.panel, target.c);
        const double ax = coords[axCol];
        const double ay = coords[axCol + 1];
        const double bx = coords[bxCol];
        const double by = coords[bxCol + 1];
        const double cx = coords[cxCol];
        const double cy = coords[cxCol + 1];
        const double signedArea = 0.5 * ((bx - ax) * (cy - ay) - (by - ay) * (cx - ax));
        if (!(signedArea > 1.0e-12)) {
            return false;
        }
        CuttingStress stress;
        if (!computeCuttingStress(target.currentMetric,
                                  metricFrom2d(ax, ay, bx, by, cx, cy),
                                  target.material,
                                  &stress)) {
            return false;
        }
        const double factor = target.residualWeight / target.residualScale;
        *residualOut = {factor * (stress.N1 - target.targetN1),
                        factor * (stress.N2 - target.targetN2),
                        factor * (stress.N12 - target.targetN12)};
        return std::isfinite((*residualOut)[0])
               && std::isfinite((*residualOut)[1])
               && std::isfinite((*residualOut)[2]);
    };

    // 能量配平：缝残差行数远少于应力残差行数且初始失配只有千分之几，固定小
    // 权重会被应力项完全淹没。以初始能量为基准配平：seamCouplingWeight 表示
    // 缝项初始能量是应力项初始能量的多少倍。
    double initialStressEnergy = 0.0;
    for (const CoupledTarget& target : targets) {
        std::array<double, 3> residual = {0.0, 0.0, 0.0};
        if (stressResidual(x, target, &residual)) {
            initialStressEnergy += 0.5
                                   * (residual[0] * residual[0]
                                      + residual[1] * residual[1]
                                      + residual[2] * residual[2]);
        }
    }
    double initialSeamEnergyUnit = 0.0;
    for (const SeamPair& pair : seamPairs) {
        const double normalizedDiff =
            (seamSideLength(x, pair.first) - seamSideLength(x, pair.second)) / meanSeamLength;
        initialSeamEnergyUnit += 0.5 * normalizedDiff * normalizedDiff;
    }
    if (initialSeamEnergyUnit <= 1.0e-18) {
        setNote(QStringLiteral("skipped: seams already matched"));
        return;
    }
    const double seamFactor =
        std::sqrt(seamWeight * std::max(initialStressEnergy, 1.0e-12) / initialSeamEnergyUnit)
        / meanSeamLength;

    auto hasCollapsedTriangle = [&](const Eigen::VectorXd& coords) {
        for (const GuardTriangle& triangle : guardTriangles) {
            const int axCol = columnX(triangle.panel, triangle.a);
            const int bxCol = columnX(triangle.panel, triangle.b);
            const int cxCol = columnX(triangle.panel, triangle.c);
            const double area = 0.5
                                * ((coords[bxCol] - coords[axCol]) * (coords[cxCol + 1] - coords[axCol + 1])
                                   - (coords[bxCol + 1] - coords[axCol + 1]) * (coords[cxCol] - coords[axCol]));
            if (!(area > triangle.minSignedArea) || !std::isfinite(area)) {
                return true;
            }
        }
        return false;
    };

    auto anyBoundarySelfIntersection = [&](const Eigen::VectorXd& coords) {
        for (std::size_t panelIndex = 0; panelIndex < panels.size(); ++panelIndex) {
            const int basePanel = static_cast<int>(panelIndex);
            const int hits = countBoundarySelfIntersections(
                boundaryEdgesByPanel[panelIndex],
                [&coords, &columnX, basePanel](int index) {
                    const int column = columnX(basePanel, index);
                    return std::pair<double, double>{coords[column], coords[column + 1]};
                });
            if (hits > 0) {
                return true;
            }
        }
        return false;
    };

    auto evaluate = [&](const Eigen::VectorXd& coords,
                        double supportWeight,
                        Eigen::VectorXd* residuals,
                        Eigen::SparseMatrix<double>* jacobian) {
        if (residuals != nullptr) {
            residuals->setZero(residualCount);
        }
        std::vector<Eigen::Triplet<double>> triplets;
        if (jacobian != nullptr) {
            triplets.reserve(targets.size() * 18 + seamPairs.size() * 8
                             + static_cast<std::size_t>(supportResidualCount));
        }

        int row = 0;
        for (const CoupledTarget& target : targets) {
            std::array<double, 3> baseResidual = {1.0e6, 1.0e6, 1.0e6};
            const bool validBase = stressResidual(coords, target, &baseResidual);
            if (residuals != nullptr) {
                (*residuals)[row] = baseResidual[0];
                (*residuals)[row + 1] = baseResidual[1];
                (*residuals)[row + 2] = baseResidual[2];
            }
            if (jacobian != nullptr && validBase) {
                const std::array<int, 6> columns = {
                    columnX(target.panel, target.a),
                    columnX(target.panel, target.a) + 1,
                    columnX(target.panel, target.b),
                    columnX(target.panel, target.b) + 1,
                    columnX(target.panel, target.c),
                    columnX(target.panel, target.c) + 1
                };
                for (int column : columns) {
                    Eigen::VectorXd perturbed = coords;
                    const double step = 1.0e-6 * std::max(1.0, std::abs(coords[column]));
                    perturbed[column] += step;
                    std::array<double, 3> perturbedResidual = baseResidual;
                    bool validPerturbed = stressResidual(perturbed, target, &perturbedResidual);
                    double actualStep = step;
                    if (!validPerturbed) {
                        perturbed = coords;
                        perturbed[column] -= step;
                        actualStep = -step;
                        validPerturbed = stressResidual(perturbed, target, &perturbedResidual);
                    }
                    if (!validPerturbed || std::abs(actualStep) <= 1.0e-18) {
                        continue;
                    }
                    for (int component = 0; component < 3; ++component) {
                        triplets.emplace_back(row + component,
                                              column,
                                              (perturbedResidual[static_cast<std::size_t>(component)]
                                               - baseResidual[static_cast<std::size_t>(component)])
                                                  / actualStep);
                    }
                }
            }
            row += 3;
        }

        for (const SeamPair& pair : seamPairs) {
            const double lengthFirst = seamSideLength(coords, pair.first);
            const double lengthSecond = seamSideLength(coords, pair.second);
            if (residuals != nullptr) {
                (*residuals)[row] = seamFactor * (lengthFirst - lengthSecond);
            }
            if (jacobian != nullptr) {
                const auto appendSideGradient = [&](const SeamSide& side, double sign, double length) {
                    if (!(length > 1.0e-12)) {
                        return;
                    }
                    const int axCol = columnX(side.panel, side.a);
                    const int bxCol = columnX(side.panel, side.b);
                    const double ux = (coords[bxCol] - coords[axCol]) / length;
                    const double uy = (coords[bxCol + 1] - coords[axCol + 1]) / length;
                    triplets.emplace_back(row, axCol, -sign * seamFactor * ux);
                    triplets.emplace_back(row, axCol + 1, -sign * seamFactor * uy);
                    triplets.emplace_back(row, bxCol, sign * seamFactor * ux);
                    triplets.emplace_back(row, bxCol + 1, sign * seamFactor * uy);
                };
                appendSideGradient(pair.first, 1.0, lengthFirst);
                appendSideGradient(pair.second, -1.0, lengthSecond);
            }
            ++row;
        }

        const double supportFactor = supportWeight / supportLength;
        for (int column = 0; column < variableCount; ++column) {
            if (residuals != nullptr && supportWeight > 0.0) {
                (*residuals)[row] = supportFactor * (coords[column] - reference[column]);
            }
            if (jacobian != nullptr && supportWeight > 0.0) {
                triplets.emplace_back(row, column, supportFactor);
            }
            ++row;
        }

        if (jacobian != nullptr) {
            jacobian->resize(residualCount, variableCount);
            jacobian->setFromTriplets(triplets.begin(), triplets.end());
            jacobian->makeCompressed();
        }
    };

    auto qualityEnergy = [&](const Eigen::VectorXd& coords) {
        Eigen::VectorXd residuals(residualCount);
        evaluate(coords, 0.0, &residuals, nullptr);
        return 0.5 * residuals.squaredNorm();
    };
    auto adoptable = [&](const Eigen::VectorXd& coords) {
        return !hasCollapsedTriangle(coords) && !anyBoundarySelfIntersection(coords);
    };

    const int count = std::clamp(options.relaxationIterations / 2, 20, 150);
    Eigen::VectorXd bestX = x;
    double bestEnergy = adoptable(x) ? qualityEnergy(x) : std::numeric_limits<double>::max();
    const double initialEnergy = bestEnergy;

    const std::array<double, 3> supportSchedule = {0.35, 0.08, 0.012};
    int remainingIterations = count;
    int globalIteration = 0;
    for (std::size_t phase = 0; phase < supportSchedule.size() && remainingIterations > 0; ++phase) {
        const int phaseIterations =
            phase + 1 == supportSchedule.size()
                ? remainingIterations
                : std::max(1, remainingIterations / static_cast<int>(supportSchedule.size() - phase));
        remainingIterations -= phaseIterations;

        Eigen::VectorXd residuals(residualCount);
        Eigen::SparseMatrix<double> jacobian(residualCount, variableCount);
        evaluate(x, supportSchedule[phase], &residuals, &jacobian);
        double energy = 0.5 * residuals.squaredNorm();
        double damping = 1.0e-3;
        for (int iter = 0; iter < phaseIterations; ++iter) {
            const Eigen::SparseMatrix<double> normal = jacobian.transpose() * jacobian;
            Eigen::SparseMatrix<double> system = normal;
            for (int idx = 0; idx < variableCount; ++idx) {
                system.coeffRef(idx, idx) += damping * std::max(normal.coeff(idx, idx), 1.0e-9) + 1.0e-12;
            }
            system.makeCompressed();
            const Eigen::VectorXd rhs = -jacobian.transpose() * residuals;
            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
            solver.compute(system);
            if (solver.info() != Eigen::Success) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }
            const Eigen::VectorXd step = solver.solve(rhs);
            if (solver.info() != Eigen::Success || !step.allFinite()) {
                damping = std::min(1.0e12, damping * 8.0);
                continue;
            }
            ++globalIteration;

            const Eigen::VectorXd candidate = x + step;
            Eigen::VectorXd candidateResiduals(residualCount);
            evaluate(candidate, supportSchedule[phase], &candidateResiduals, nullptr);
            const double candidateEnergy = 0.5 * candidateResiduals.squaredNorm();
            if (!hasCollapsedTriangle(candidate)
                && std::isfinite(candidateEnergy)
                && candidateEnergy < energy) {
                x = candidate;
                residuals = candidateResiduals;
                evaluate(x, supportSchedule[phase], &residuals, &jacobian);
                const double previousEnergy = energy;
                energy = candidateEnergy;
                if (adoptable(x)) {
                    const double candidateQuality = qualityEnergy(x);
                    if (std::isfinite(candidateQuality) && candidateQuality < bestEnergy) {
                        bestEnergy = candidateQuality;
                        bestX = x;
                    }
                }
                damping = std::max(1.0e-9, damping * 0.35);
                if (progressCallback
                    && (iter == 0 || iter + 1 == phaseIterations || (iter + 1) % 5 == 0)) {
                    MembraneCuttingProgress progress;
                    progress.stage = QStringLiteral("跨片缝长耦合 LM");
                    progress.phase = static_cast<int>(phase) + 1;
                    progress.totalPhases = static_cast<int>(supportSchedule.size());
                    progress.iteration = globalIteration;
                    progress.totalIterations = count;
                    progress.supportWeight = supportSchedule[phase];
                    progress.energy = energy;
                    progress.stepNorm = step.norm();
                    progress.damping = damping;
                    progressCallback(progress);
                }
                if (std::abs(previousEnergy - energy) <= 1.0e-10 * std::max(1.0, previousEnergy)
                    || step.norm() <= 1.0e-8 * std::max(1.0, x.norm())) {
                    break;
                }
            } else {
                damping = std::min(1.0e12, damping * 8.0);
            }
        }
    }

    auto seamMismatchRms = [&](const Eigen::VectorXd& coords) {
        double sumSquared = 0.0;
        for (const SeamPair& pair : seamPairs) {
            const double lengthFirst = seamSideLength(coords, pair.first);
            const double lengthSecond = seamSideLength(coords, pair.second);
            const double mean = std::max(0.5 * (lengthFirst + lengthSecond), 1.0e-12);
            const double relative = std::abs(lengthFirst - lengthSecond) / mean;
            sumSquared += relative * relative;
        }
        return std::sqrt(sumSquared / static_cast<double>(seamPairs.size()));
    };

    if (!(bestEnergy < initialEnergy)) {
        setNote(QStringLiteral("rejected: no adoptable improvement (pairs=%1, mismatch_rms=%2)")
                    .arg(seamPairs.size())
                    .arg(seamMismatchRms(reference), 0, 'g', 4));
        return;
    }
    for (std::size_t panelIndex = 0; panelIndex < panels.size(); ++panelIndex) {
        MembranePatternPanel& panel = panels[panelIndex];
        for (std::size_t vertexIndex = 0; vertexIndex < panel.vertices.size(); ++vertexIndex) {
            const int column = columnX(static_cast<int>(panelIndex), static_cast<int>(vertexIndex));
            panel.vertices[vertexIndex].x = bestX[column];
            panel.vertices[vertexIndex].y = bestX[column + 1];
        }
        updateMetrics(&panel);
    }
    setNote(QStringLiteral("accepted: pairs=%1, mismatch_rms %2 -> %3, quality_energy %4 -> %5")
                .arg(seamPairs.size())
                .arg(seamMismatchRms(reference), 0, 'g', 4)
                .arg(seamMismatchRms(bestX), 0, 'g', 4)
                .arg(initialEnergy, 0, 'g', 5)
                .arg(bestEnergy, 0, 'g', 5));
}

void finalizeResultTotals(MembraneCuttingPatternResult* result) {
    if (result == nullptr) {
        return;
    }
    result->totalArea3d = 0.0;
    result->totalArea2d = 0.0;
    for (const MembranePatternPanel& panel : result->panels) {
        result->totalArea3d += panel.area3d;
        result->totalArea2d += panel.area2d;
    }
}

// 统计相邻裁剪片公共缝在 2D 展开图中的长度差。各片独立展平后同一条缝在
// 两侧的展开长度通常不相等，差值越大缝合时引入的强迫应变越大；这是各片
// 单独优化的固有残差，超限时应细分裁剪片或调整裁剪线。
void updateSeamLengthMismatchStats(MembraneCuttingPatternResult* result) {
    if (result == nullptr) {
        return;
    }
    // 共享缝两侧的边界采样点来自同一次重采样，3D 坐标按构造一致，
    // 量化 3D 端点坐标即可跨片配对同一条缝边。
    using PointKey = std::tuple<long long, long long, long long>;
    const auto pointKey = [](const gt::math::Vector3& point) {
        constexpr double kQuantum = 1.0e-7;
        return PointKey{static_cast<long long>(std::llround(point.x() / kQuantum)),
                        static_cast<long long>(std::llround(point.y() / kQuantum)),
                        static_cast<long long>(std::llround(point.z() / kQuantum))};
    };
    std::map<std::pair<PointKey, PointKey>, std::vector<double>> lengthsByKey;
    for (const MembranePatternPanel& panel : result->panels) {
        for (const auto& [ia, ib] : panelBoundaryEdges(panel)) {
            const MembranePatternVertex& a = panel.vertices[static_cast<std::size_t>(ia)];
            const MembranePatternVertex& b = panel.vertices[static_cast<std::size_t>(ib)];
            PointKey keyA = pointKey(a.xyz);
            PointKey keyB = pointKey(b.xyz);
            if (keyA == keyB) {
                continue;
            }
            if (keyB < keyA) {
                std::swap(keyA, keyB);
            }
            lengthsByKey[{keyA, keyB}].push_back(std::hypot(b.x - a.x, b.y - a.y));
        }
    }

    int matchedEdges = 0;
    double sumSquared = 0.0;
    double maxRelative = 0.0;
    for (const auto& [key, lengths] : lengthsByKey) {
        if (lengths.size() != 2) {
            continue;
        }
        const double mean = 0.5 * (lengths[0] + lengths[1]);
        if (!(mean > 1.0e-12)) {
            continue;
        }
        const double relative = std::abs(lengths[0] - lengths[1]) / mean;
        sumSquared += relative * relative;
        maxRelative = std::max(maxRelative, relative);
        ++matchedEdges;
    }
    result->seamMatchedEdges = matchedEdges;
    result->seamLengthMismatchRms =
        matchedEdges > 0 ? std::sqrt(sumSquared / static_cast<double>(matchedEdges)) : 0.0;
    result->seamLengthMismatchMax = maxRelative;
}

void applySharedBoundaryStats(const SharedBoundarySamplingStats& stats,
                              MembraneCuttingPatternResult* result) {
    if (result == nullptr) {
        return;
    }
    result->sharedBoundaryTotalEdges = stats.totalEdges;
    result->sharedBoundaryDirectedEdges = stats.directedSharedEdges;
    result->sharedBoundaryUndirectedEdges = stats.directedSharedEdges / 2;
}

void reportProgress(const MembraneCuttingProgressCallback& callback,
                    const QString& stage,
                    const QString& panelName = QString(),
                    int currentPanel = 0,
                    int totalPanels = 0) {
    if (!callback) {
        return;
    }
    MembraneCuttingProgress progress;
    progress.stage = stage;
    progress.panelName = panelName;
    progress.currentPanel = currentPanel;
    progress.totalPanels = totalPanels;
    callback(progress);
}

MembraneCuttingPatternResult makeBaseResult(const SourceData& source,
                                            const FittedSurface& surface,
                                            const MembraneCuttingPatternOptions& options,
                                            const std::vector<double>& offsets) {
    MembraneCuttingPatternResult result;
    result.sourceMembraneElementIds = source.elementIds;
    result.origin = surface.origin;
    result.axisU = surface.axisU;
    result.axisV = surface.axisV;
    result.axisN = surface.axisN;
    result.stripWidth = options.stripWidth;
    result.seamAllowance = options.seamAllowance;
    result.cutOffsets = offsets;
    result.surfaceDescription = QStringLiteral("PCA plane + quadratic fitted membrane surface");
    QString lineModeText = QStringLiteral("geodesic strip lines on the fitted surface");
    if (options.lineMode == MembraneCuttingLineMode::Planar) {
        lineModeText = QStringLiteral("planar strip lines on the fitted surface");
    } else if (options.lineMode == MembraneCuttingLineMode::Custom) {
        lineModeText = QStringLiteral("custom fitted-surface cut lines");
    }
    result.parameterNote =
        QStringLiteral("Clean cutting: fitted surface, %1, shared boundary controls, target-size triangular panel mesh, stress-target LM flattening.")
            .arg(lineModeText);
    return result;
}

int countFreeEdges(const SourceData& source) {
    std::map<std::pair<int, int>, int> edgeUse;
    for (const SourceTriangle& triangle : source.triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            ++edgeUse[edgeKey(triangle.subnodeIds[k], triangle.subnodeIds[(k + 1) % 3])];
        }
    }
    int freeEdges = 0;
    for (const auto& entry : edgeUse) {
        if (entry.second == 1) {
            ++freeEdges;
        }
    }
    return freeEdges;
}

// 闭合曲面（没有自由边）不能裁剪：extractBoundaries 在找不到边界环时会退回
// uv 凸包，对闭合曲面那是把上下两层投影叠在一起切，结果无意义。
bool isClosedSurface(const SourceData& source) {
    return !source.triangles.empty() && countFreeEdges(source) == 0;
}

// 无可用外边界时给出可操作的原因：闭合曲面（无自由边）单独提示。
QString boundaryFailureMessage(const SourceData& source) {
    const int freeEdges = countFreeEdges(source);
    if (freeEdges == 0) {
        return QStringLiteral("所选膜面是闭合曲面（没有自由边界，如整体气枕、气囊），裁剪线需要从膜边界出发。"
                              "请只选中其中一层膜单元（如气枕上层或下层）后再打开膜裁剪。");
    }
    return QStringLiteral("未能把膜面的 %1 条自由边连成可用的边界环，请检查是否有重复、悬挂或非流形的膜单元。")
        .arg(freeEdges);
}

struct ProjectionDiagnostics {
    double foldedAreaFraction = 0.0; // 投影翻折的 3D 面积占比
    int coincidentNodes = 0;         // 与其他节点 uv 重合的节点数
};

// 拟合平面投影（uv）是否单值。先按网格拓扑统一三角形绕向（输入绕向可能混乱），
// 再统计 uv 有向面积与所在连通块多数方向相反的 3D 面积占比——陡峭、悬挑、
// 双层处投影翻折，基于 uv 的裁剪线定位在这些地方不可靠。
ProjectionDiagnostics projectionDiagnostics(const SourceData& source) {
    ProjectionDiagnostics diagnostics;
    const std::size_t count = source.triangles.size();
    if (count == 0) {
        return diagnostics;
    }
    std::map<std::pair<int, int>, std::vector<int>> trianglesByEdge;
    for (std::size_t t = 0; t < count; ++t) {
        const auto& ids = source.triangles[t].subnodeIds;
        for (std::size_t k = 0; k < 3; ++k) {
            trianglesByEdge[edgeKey(ids[k], ids[(k + 1) % 3])].push_back(static_cast<int>(t));
        }
    }
    const auto hasDirectedEdge = [&](int t, int a, int b) {
        const auto& ids = source.triangles[static_cast<std::size_t>(t)].subnodeIds;
        for (std::size_t k = 0; k < 3; ++k) {
            if (ids[k] == a && ids[(k + 1) % 3] == b) {
                return true;
            }
        }
        return false;
    };
    std::vector<int> flip(count, -1);
    double foldedArea = 0.0;
    double totalArea = 0.0;
    for (std::size_t start = 0; start < count; ++start) {
        if (flip[start] != -1) {
            continue;
        }
        flip[start] = 0;
        std::vector<int> component{static_cast<int>(start)};
        std::queue<int> queue;
        queue.push(static_cast<int>(start));
        while (!queue.empty()) {
            const int t = queue.front();
            queue.pop();
            const auto& ids = source.triangles[static_cast<std::size_t>(t)].subnodeIds;
            for (std::size_t k = 0; k < 3; ++k) {
                // t 统一后的走向是 a→b；相容的邻居应走 b→a。
                int a = ids[k];
                int b = ids[(k + 1) % 3];
                if (flip[static_cast<std::size_t>(t)] == 1) {
                    std::swap(a, b);
                }
                for (int neighbour : trianglesByEdge[edgeKey(a, b)]) {
                    if (neighbour == t || flip[static_cast<std::size_t>(neighbour)] != -1) {
                        continue;
                    }
                    flip[static_cast<std::size_t>(neighbour)] = hasDirectedEdge(neighbour, a, b) ? 1 : 0;
                    component.push_back(neighbour);
                    queue.push(neighbour);
                }
            }
        }
        double positive = 0.0;
        double negative = 0.0;
        for (int t : component) {
            const SourceTriangle& triangle = source.triangles[static_cast<std::size_t>(t)];
            const double uvArea = (triangle.uv[1].u - triangle.uv[0].u) * (triangle.uv[2].v - triangle.uv[0].v)
                                  - (triangle.uv[1].v - triangle.uv[0].v) * (triangle.uv[2].u - triangle.uv[0].u);
            const double area = pointAreaWeight(triangle);
            const double oriented = flip[static_cast<std::size_t>(t)] == 1 ? -uvArea : uvArea;
            (oriented >= 0.0 ? positive : negative) += area;
        }
        foldedArea += std::min(positive, negative);
        totalArea += positive + negative;
    }
    diagnostics.foldedAreaFraction = totalArea > 1.0e-12 ? foldedArea / totalArea : 0.0;

    double minU = std::numeric_limits<double>::max();
    double maxU = -std::numeric_limits<double>::max();
    double minV = std::numeric_limits<double>::max();
    double maxV = -std::numeric_limits<double>::max();
    for (const auto& entry : source.uvBySubnode) {
        minU = std::min(minU, entry.second.u);
        maxU = std::max(maxU, entry.second.u);
        minV = std::min(minV, entry.second.v);
        maxV = std::max(maxV, entry.second.v);
    }
    const double quantum = std::max({maxU - minU, maxV - minV, 1.0e-9}) * 1.0e-7;
    std::map<std::pair<long long, long long>, int> nodesAtUv;
    for (const auto& entry : source.uvBySubnode) {
        ++nodesAtUv[{std::llround(entry.second.u / quantum), std::llround(entry.second.v / quantum)}];
    }
    for (const auto& entry : nodesAtUv) {
        if (entry.second > 1) {
            diagnostics.coincidentNodes += entry.second;
        }
    }
    return diagnostics;
}

// 源膜网格平均边长（3D）。裁剪线只能沿网格边切开，条宽要明显大于它。
double meanSourceEdgeLength(const SourceData& source) {
    std::set<std::pair<int, int>> seen;
    double sum = 0.0;
    int edges = 0;
    for (const SourceTriangle& triangle : source.triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            const std::size_t next = (k + 1) % 3;
            if (!seen.insert(edgeKey(triangle.subnodeIds[k], triangle.subnodeIds[next])).second) {
                continue;
            }
            sum += (triangle.xyz[next] - triangle.xyz[k]).norm();
            ++edges;
        }
    }
    return edges > 0 ? sum / edges : 0.0;
}

// 自动条带的条宽下限：小于 2 倍网格边长会把膜面切成碎片。
constexpr double kMinStripWidthPerEdge = 2.0;
// 低于该倍数给警告（裁剪线锯齿明显、窄片单元太少）。
constexpr double kRecommendedStripWidthPerEdge = 3.0;

QString stripWidthTooNarrowMessage(double stripWidth, double meanEdge) {
    return QStringLiteral("条宽 %1 m 小于膜网格平均边长 %2 m 的 %3 倍：裁剪线只能沿网格边切开，"
                          "会把膜面切成碎片。请把条宽增大到 %4 m 以上，或先细化膜网格。")
        .arg(stripWidth, 0, 'f', 2)
        .arg(meanEdge, 0, 'f', 2)
        .arg(kMinStripWidthPerEdge, 0, 'f', 0)
        .arg(kRecommendedStripWidthPerEdge * meanEdge, 0, 'f', 2);
}

QString debugStepTitle(gt::model::MembraneCuttingDebugStep step) {
    switch (step) {
    case gt::model::MembraneCuttingDebugStep::PanelMeshing:
        return QStringLiteral("\u7f51\u683c\u5212\u5206");
    }
    return QStringLiteral("\u819c\u88c1\u526a\u8c03\u8bd5");
}
bool prepareDebugSourceStages(const GuiModel& guiModel,
                              const std::vector<int>& membraneElementIds,
                              const MembraneCuttingPatternOptions& options,
                              BuildStages* stages,
                              QString* errorMessage) {
    if (stages == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Internal membrane cutting debug stage output is null.");
        }
        return false;
    }
    *stages = BuildStages{};
    if (!collectSource(guiModel, membraneElementIds, &stages->source, errorMessage)) {
        return false;
    }
    stages->surface = fitSurface(&stages->source, options.directionAngle);
    if (!stages->surface.valid) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to fit a continuous membrane surface.");
        }
        return false;
    }
    stages->sourceBoundaries = extractBoundaries(stages->source);
    annotateSourceBoundariesStructuralEdges(guiModel, &stages->sourceBoundaries);
    stages->sourceBoundary = stages->sourceBoundaries.outer;
    stages->boundary = stages->sourceBoundary.points;
    if (stages->boundary.size() < 3 || isClosedSurface(stages->source)) {
        if (errorMessage != nullptr) {
            *errorMessage = boundaryFailureMessage(stages->source);
        }
        return false;
    }

    return true;
}

bool prepareDebugDraftStages(const GuiModel& guiModel,
                             const std::vector<int>& membraneElementIds,
                             const MembraneCuttingPatternOptions& options,
                             const MembraneCuttingInteractiveOptions* interactiveOptions,
                             BuildStages* stages,
                             QString* errorMessage) {
    if (!prepareDebugSourceStages(guiModel, membraneElementIds, options, stages, errorMessage)) {
        return false;
    }

    const bool customMode = options.lineMode == MembraneCuttingLineMode::Custom;
    const bool interactiveUncut =
        interactiveOptions != nullptr && interactiveOptions->manualLines.empty();
    if (interactiveOptions != nullptr && !interactiveOptions->manualLines.empty()) {
        const std::vector<MembraneCuttingControlPoint> boundaryControls =
            sampledBoundaryControls(stages->surface,
                                    stages->sourceBoundaries,
                                    interactiveOptions->boundaryPointCount,
                                    &stages->source);
        stages->drafts = makeManualNetworkPanelDrafts(stages->source,
                                                       stages->surface,
                                                       stages->boundary,
                                                       options,
                                                       *interactiveOptions,
                                                       &boundaryControls,
                                                       &stages->offsets,
                                                       &stages->rows,
                                                       &stages->targetSpacing,
                                                       &stages->panelTopologyNote);
        if (stages->drafts.empty()) {
            stages->drafts = makeManualPanelDrafts(stages->source,
                                                   stages->surface,
                                                   stages->boundary,
                                                   options,
                                                   *interactiveOptions,
                                                   &boundaryControls,
                                                   &stages->offsets,
                                                   &stages->rows,
                                                   &stages->targetSpacing);
            stages->panelTopologyNote =
                stages->panelTopologyNote.isEmpty()
                    ? QStringLiteral("manual_strip_fallback")
                    : stages->panelTopologyNote + QStringLiteral(" -> manual_strip_fallback");
        }
    }
    if (customMode && stages->drafts.empty() && !interactiveUncut) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("自定义裁剪线模式下，请先在预览中选择边界点生成裁剪线。");
        }
        return false;
    }
    if (stages->drafts.empty()
        && options.lineMode != MembraneCuttingLineMode::Custom
        && !interactiveUncut) {
        stages->drafts = makePanelDrafts(stages->source,
                                         stages->surface,
                                         stages->sourceBoundary,
                                         options,
                                         &stages->offsets,
                                         &stages->rows,
                                         &stages->targetSpacing,
                                         &stages->sourceBoundaryStructuralEdges,
                                         &stages->sourceBoundaryAnchors);
        stages->panelTopologyNote = QStringLiteral("automatic_strips");
    }
    if (stages->drafts.empty()) {
        if (interactiveUncut) {
            stages->targetSpacing = resolveTargetSpacing(options, options.stripWidth);
            stages->panelTopologyNote = QStringLiteral("uncut_whole_panel");
            return true;
        }
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("No membrane cutting panels were generated.");
        }
        return false;
    }
    return true;
}

// 全程基于 3D 网格的面片生成（无 uv 中间量、无 gmsh 重剖）：割线(uv 行)按模式→
// MeshCurve→沿网格边路径切开继承原网格→面片=原三角形子集（节点 anchorKey=源
// subnode）。buildCleanStages 与 buildDebugStep 共用。
bool buildInheritedSplitPanels(const FittedSurface& surface,
                               const std::vector<ParamCurve>& rows,
                               MembraneCuttingLineMode lineMode,
                               const std::unordered_map<int, SourceTriangle>& sourceById,
                               std::vector<MembranePatternPanel>* panelsOut,
                               std::vector<std::vector<int>>* outlineIndicesOut,
                               const MembraneCuttingProgressCallback& progressCallback,
                               QString* errorMessage,
                               MembraneMesh::CutSnapDebug* snapDebug = nullptr,
                               QStringList* warningsOut = nullptr,
                               double maxCutLineDeviation = 0.0) {
    if (panelsOut == nullptr || outlineIndicesOut == nullptr) {
        return false;
    }
    if (!surface.sourceGrid || surface.sourceGrid->empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("继承网格不可用（源网格为空）。");
        }
        return false;
    }
    MembraneMeshBuildInput meshInput;
    MembraneMesh arrMesh;
    std::string meshErr;
    if (!surface.sourceGrid->exportArrangementMesh(&meshInput)) {
        if (errorMessage != nullptr) {
            const QString reason = surface.sourceGrid->geodesicFailureReason();
            *errorMessage = QStringLiteral("继承网格构建失败：%1")
                                .arg(reason.isEmpty() ? QStringLiteral("测地网格不可用") : reason);
        }
        return false;
    }
    if (!arrMesh.build(std::move(meshInput), &meshErr)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("继承网格构建失败：%1")
                                .arg(meshErr.empty() ? QStringLiteral("网格拓扑无效")
                                                     : QString::fromStdString(meshErr));
        }
        return false;
    }
    std::vector<MeshCurve> cutCurves;
    int droppedRows = 0;
    int shortcutRows = 0;
    double worstShortcutDeviation = 0.0;
    int reselectedPlanarRows = 0;
    // 各行互相独立（只读网格），并行求网格曲线，再按原顺序汇总。
    std::vector<MeshCurve> rowCurves(rows.size());
    std::vector<RowCurveReport> rowReports(rows.size());
    parallelFor(rows.size(), [&](std::size_t index) {
        const ParamCurve& row = rows[index];
        if (row.isMembraneBoundary) {
            return; // 膜外边界弧不是裁剪线；当成裁剪线会按端点求内部测地弦切出碎块。
        }
        // 用逐行线型（不是全局 lineMode）——否则全局「垂直线」会把测地线 T 形分支
        // 当成平面整切，竖直整切贯穿全膜（拉通）。
        rowCurves[index] = rowToMeshCurve(*surface.sourceGrid, arrMesh, surface, row, row.lineMode,
                                          maxCutLineDeviation, &rowReports[index]);
    });
    for (std::size_t index = 0; index < rows.size(); ++index) {
        const ParamCurve& row = rows[index];
        if (row.isMembraneBoundary) {
            continue;
        }
        const RowCurveReport& report = rowReports[index];
        MeshCurve meshCurve = std::move(rowCurves[index]);
        if (report.geodesicShortcut) {
            ++shortcutRows;
            worstShortcutDeviation = std::max(worstShortcutDeviation, report.shortcutDeviation);
        }
        if (report.planarChainReselected) {
            ++reselectedPlanarRows;
        }
        if (meshCurve.nodes.size() >= 2) {
            cutCurves.push_back(std::move(meshCurve));
        } else if (row.points.size() >= 2) {
            ++droppedRows;
        }
    }
    (void)lineMode;
    if (warningsOut != nullptr) {
        if (shortcutRows > 0) {
            warningsOut->push_back(
                QStringLiteral("%1 条测地裁剪线的端点最短路径抄了近路（偏离两端点连线最多 %2 m，"
                               "超过半个条宽，会穿进相邻条带或贴着膜边走），已改为沿两端点连线走的分段测地线。"
                               "请检查这些裁剪线是否符合预期，必要时改用平面裁剪线。")
                    .arg(shortcutRows)
                    .arg(worstShortcutDeviation, 0, 'f', 2));
        }
        if (reselectedPlanarRows > 0) {
            warningsOut->push_back(
                QStringLiteral("%1 条平面裁剪线与膜面交出多段，已取离计划位置最近的一段。")
                    .arg(reselectedPlanarRows));
        }
        if (droppedRows > 0) {
            warningsOut->push_back(
                QStringLiteral("%1 条裁剪线未能落到膜网格上（测地线求解失败），已跳过，"
                               "生成的裁剪片会比计划的少。").arg(droppedRows));
        }
    }
    const std::vector<CutPanelMesh> cutPanels = arrMesh.cutMeshAlongCurves(cutCurves, 0.45, snapDebug);
    if (cutPanels.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("继承网格切分未产生面片。");
        }
        return false;
    }
    int splitIndex = 1;
    for (const CutPanelMesh& cutPanel : cutPanels) {
        reportProgress(progressCallback,
                       QStringLiteral("继承原网格切分裁剪片"),
                       formatPanelName(splitIndex),
                       splitIndex,
                       static_cast<int>(cutPanels.size()));
        MembranePatternPanel panel = buildSplitInheritedPanel(cutPanel, splitIndex++);
        orientTrianglesToParamDomain(&panel);
        initializePanelByPcaProjection(&panel);
        updateMetrics(&panel);
        updatePanelStressMetrics(&panel, sourceById);
        panelsOut->push_back(std::move(panel));
        outlineIndicesOut->push_back({});
    }
    return true;
}

QString panelNameList(const QStringList& names) {
    constexpr int kMaxNames = 8;
    QString text = names.mid(0, kMaxNames).join(QStringLiteral("、"));
    if (names.size() > kMaxNames) {
        text += QStringLiteral(" 等 %1 片").arg(names.size());
    }
    return text;
}

// 碎片（三角形过少或面积远小于同批其他片）与质量不合格的片汇总成警告。
void appendPanelResultWarnings(const std::vector<MembranePatternPanel>& panels, QStringList* warnings) {
    if (warnings == nullptr || panels.empty()) {
        return;
    }
    std::vector<double> areas;
    for (const MembranePatternPanel& panel : panels) {
        areas.push_back(panel.area3d);
    }
    std::nth_element(areas.begin(), areas.begin() + static_cast<std::ptrdiff_t>(areas.size() / 2), areas.end());
    const double medianArea = areas[areas.size() / 2];
    constexpr std::size_t kMinPanelTriangles = 6;
    constexpr double kSliverAreaFraction = 0.03;
    QStringList slivers;
    QStringList stressWarnings;
    QStringList rejected;
    for (const MembranePatternPanel& panel : panels) {
        if (panel.triangles.size() < kMinPanelTriangles
            || (panels.size() >= 3 && panel.area3d < kSliverAreaFraction * medianArea)) {
            slivers << panel.name;
        }
        if (panel.qualityStatus == QStringLiteral("STRESS_WARNING")) {
            stressWarnings << panel.name;
        } else if (panel.qualityStatus == QStringLiteral("STRESS_CONFLICT")
                   || panel.qualityStatus == QStringLiteral("GEOMETRY_LIMITED")) {
            rejected << panel.name;
        }
    }
    if (!slivers.isEmpty()) {
        warnings->push_back(QStringLiteral("有 %1 片是碎片（三角形少于 %2 个或面积不到中位片的 %3%）：%4。"
                                           "通常是条宽相对网格过细或裁剪线贴边，请调整裁剪线或细化网格。")
                                .arg(slivers.size())
                                .arg(kMinPanelTriangles)
                                .arg(kSliverAreaFraction * 100.0, 0, 'f', 0)
                                .arg(panelNameList(slivers)));
    }
    if (!rejected.isEmpty()) {
        warnings->push_back(QStringLiteral("%1 片应力或几何不合格（STRESS_CONFLICT / GEOMETRY_LIMITED）：%2。"
                                           "不要直接下料，请减小条宽或调整裁剪线后重算。")
                                .arg(rejected.size())
                                .arg(panelNameList(rejected)));
    }
    if (!stressWarnings.isEmpty()) {
        warnings->push_back(QStringLiteral("%1 片应力误差偏大（STRESS_WARNING）：%2。减小条宽可降低误差。")
                                .arg(stressWarnings.size())
                                .arg(panelNameList(stressWarnings)));
    }
}

bool buildCleanStages(const GuiModel& guiModel,
                      const std::vector<int>& membraneElementIds,
                      const MembraneCuttingPatternOptions& options,
                      const MembraneCuttingInteractiveOptions* interactiveOptions,
                      BuildStages* stages,
                      const MembraneCuttingProgressCallback& progressCallback,
                      QString* errorMessage) {
    if (stages == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Internal membrane cutting stage output is null.");
        }
        return false;
    }
    *stages = BuildStages{};
    if (!collectSource(guiModel, membraneElementIds, &stages->source, errorMessage)) {
        return false;
    }
    reportProgress(progressCallback, QStringLiteral("拟合连续母面"));
    stages->surface = fitSurface(&stages->source, options.directionAngle);
    if (!stages->surface.valid) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to fit a continuous membrane surface.");
        }
        return false;
    }
    stages->sourceBoundaries = extractBoundaries(stages->source);
    annotateSourceBoundariesStructuralEdges(guiModel, &stages->sourceBoundaries);
    stages->sourceBoundary = stages->sourceBoundaries.outer;
    stages->boundary = stages->sourceBoundary.points;
    if (stages->boundary.size() < 3 || isClosedSurface(stages->source)) {
        if (errorMessage != nullptr) {
            *errorMessage = boundaryFailureMessage(stages->source);
        }
        return false;
    }
    const ProjectionDiagnostics projection = projectionDiagnostics(stages->source);
    if (projection.foldedAreaFraction > 0.005) {
        stages->warnings.push_back(
            QStringLiteral("膜面在拟合平面上的投影有 %1% 的面积翻折（陡峭、悬挑或双层区域），"
                           "这些区域的裁剪线定位可能不准，建议改用平面裁剪线或分区裁剪。")
                .arg(projection.foldedAreaFraction * 100.0, 0, 'f', 1));
    }
    if (projection.coincidentNodes > 0) {
        stages->warnings.push_back(
            QStringLiteral("有 %1 个膜节点在拟合平面上的投影互相重合（上下重叠的膜面），"
                           "经过这些位置的裁剪线可能落在错误的一层，建议分层裁剪。")
                .arg(projection.coincidentNodes));
    }
    {
        double totalTarget = 0.0;
        for (const SourceTriangle& triangle : stages->source.triangles) {
            totalTarget += stressTensorNorm(triangle.targetN1, triangle.targetN2, triangle.targetN12);
        }
        if (!(totalTarget > kNoStressTargetThreshold)) {
            stages->warnings.push_back(
                QStringLiteral("膜面没有预张力目标（应力全为 0）：裁剪片按无应力几何展平，没有做应力补偿。"
                               "充气膜请先完成充气分析，再基于分析应力裁剪。"));
        }
    }

    reportProgress(progressCallback, QStringLiteral("生成测地线分割"));
    const bool interactiveUncut =
        interactiveOptions != nullptr && interactiveOptions->manualLines.empty();
    if (interactiveOptions != nullptr && !interactiveOptions->manualLines.empty()) {
        const std::vector<MembraneCuttingControlPoint> boundaryControls =
            sampledBoundaryControls(stages->surface,
                                    stages->sourceBoundaries,
                                    interactiveOptions->boundaryPointCount,
                                    &stages->source);
        stages->drafts = makeManualNetworkPanelDrafts(stages->source,
                                                       stages->surface,
                                                       stages->boundary,
                                                       options,
                                                       *interactiveOptions,
                                                       &boundaryControls,
                                                       &stages->offsets,
                                                       &stages->rows,
                                                       &stages->targetSpacing,
                                                       &stages->panelTopologyNote);
        if (stages->drafts.empty()) {
            stages->drafts = makeManualPanelDrafts(stages->source,
                                                   stages->surface,
                                                   stages->boundary,
                                                   options,
                                                   *interactiveOptions,
                                                   &boundaryControls,
                                                   &stages->offsets,
                                                   &stages->rows,
                                                   &stages->targetSpacing);
            stages->panelTopologyNote =
                stages->panelTopologyNote.isEmpty()
                    ? QStringLiteral("manual_strip_fallback")
                    : stages->panelTopologyNote + QStringLiteral(" -> manual_strip_fallback");
        }
    }
    if (stages->drafts.empty()
        && options.lineMode != MembraneCuttingLineMode::Custom
        && !interactiveUncut) {
        const double meanEdge = meanSourceEdgeLength(stages->source);
        if (meanEdge > 0.0 && options.stripWidth < kMinStripWidthPerEdge * meanEdge) {
            if (errorMessage != nullptr) {
                *errorMessage = stripWidthTooNarrowMessage(options.stripWidth, meanEdge);
            }
            return false;
        }
        if (meanEdge > 0.0 && options.stripWidth < kRecommendedStripWidthPerEdge * meanEdge) {
            stages->warnings.push_back(
                QStringLiteral("条宽 %1 m 只有膜网格平均边长 %2 m 的 %3 倍，裁剪线锯齿会比较明显，建议细化膜网格。")
                    .arg(options.stripWidth, 0, 'f', 2)
                    .arg(meanEdge, 0, 'f', 2)
                    .arg(options.stripWidth / meanEdge, 0, 'f', 1));
        }
        stages->drafts = makePanelDrafts(stages->source,
                                         stages->surface,
                                         stages->sourceBoundary,
                                         options,
                                         &stages->offsets,
                                         &stages->rows,
                                         &stages->targetSpacing,
                                         &stages->sourceBoundaryStructuralEdges,
                                         &stages->sourceBoundaryAnchors);
        stages->panelTopologyNote = QStringLiteral("automatic_strips");
    }
    if (stages->drafts.empty()) {
        if (interactiveUncut) {
            stages->targetSpacing = resolveTargetSpacing(options, options.stripWidth);
            stages->panelTopologyNote = QStringLiteral("uncut_whole_panel");
        } else {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("No membrane cutting panels were generated.");
            }
            return false;
        }
    }
    stages->sharedBoundaryStats = SharedBoundarySamplingStats{};

    stages->parametric = makeBaseResult(stages->source, stages->surface, options, stages->offsets);
    stages->parametric.stressEvaluationMode = QStringLiteral("parametric_source_surface");
    const std::unordered_map<int, SourceTriangle> sourceById = sourceTriangleLookup(stages->source);
    std::vector<std::vector<int>> outlineIndices;
    if (!buildInheritedSplitPanels(stages->surface, stages->rows, options.lineMode, sourceById,
                                   &stages->parametric.panels, &outlineIndices,
                                   progressCallback, errorMessage, nullptr, &stages->warnings,
                                   0.5 * options.stripWidth)) {
        return false;
    }
    finalizeResultTotals(&stages->parametric);
    applySharedBoundaryStats(stages->sharedBoundaryStats, &stages->parametric);

    stages->flattened = stages->parametric;
    for (std::size_t idx = 0; idx < stages->flattened.panels.size(); ++idx) {
        reportProgress(progressCallback,
                       QStringLiteral("应力目标展平"),
                       stages->flattened.panels[idx].name,
                       static_cast<int>(idx) + 1,
                       static_cast<int>(stages->flattened.panels.size()));
        relaxPanel(&stages->flattened.panels[idx],
                   sourceById,
                   options.relaxationIterations,
                   progressCallback,
                   stages->flattened.panels[idx].name,
                   static_cast<int>(idx) + 1,
                   static_cast<int>(stages->flattened.panels.size()));
    }
    if (options.enableSeamCouplingRefinement) {
        reportProgress(progressCallback, QStringLiteral("跨片缝长耦合精修"));
        coupledSeamStressRefinement(&stages->flattened.panels,
                                    sourceById,
                                    options,
                                    progressCallback,
                                    &stages->flattened.seamCouplingNote);
    } else {
        stages->flattened.seamCouplingNote = QStringLiteral("disabled by option");
    }
    for (std::size_t idx = 0; idx < stages->flattened.panels.size(); ++idx) {
        MembranePatternPanel& panel = stages->flattened.panels[idx];
        alignPanelToParamFrame(&panel);
        // 继承网格切分不产出结构化外轮廓下标，按展平网格边界重建外轮廓与孔。
        if (outlineIndices[idx].empty()) {
            gt::model::rebuildMembranePatternOutline(&panel);
        } else {
            rebuildOutline(&panel, outlineIndices[idx]);
        }
        updatePanelWarpDirection(&panel, sourceById);
        updatePanelStressMetrics(&panel, sourceById);
    }
    finalizeResultTotals(&stages->flattened);
    applySharedBoundaryStats(stages->sharedBoundaryStats, &stages->flattened);
    updateSeamLengthMismatchStats(&stages->flattened);
    stages->flattened.stressEvaluationMode = QStringLiteral("single_panel_pullback");

    appendPanelResultWarnings(stages->flattened.panels, &stages->warnings);
    stages->parametric.warnings = stages->warnings;
    stages->flattened.warnings = stages->warnings;

    stages->compensated = stages->flattened;
    finalizeResultTotals(&stages->compensated);
    applySharedBoundaryStats(stages->sharedBoundaryStats, &stages->compensated);
    updateSeamLengthMismatchStats(&stages->compensated);
    stages->compensated.stressEvaluationMode = QStringLiteral("single_panel_pullback");
    reportProgress(progressCallback, QStringLiteral("完成裁剪分析"));
    return true;
}

QString panelQualityStatusOrDefault(const MembranePatternPanel& panel) {
    return panel.qualityStatus.isEmpty() ? QStringLiteral("ACCEPTABLE") : panel.qualityStatus;
}

QString csvQuote(QString value) {
    value.replace('"', QStringLiteral("\"\""));
    return QStringLiteral("\"") + value + QStringLiteral("\"");
}

std::vector<ParamPoint> sampleBoundaryEdge(const FittedSurface& surface,
                                           const ParamPoint& a,
                                           const ParamPoint& b,
                                           double targetSpacing) {
    const double length = surfaceSegmentLength(surface, a, b, 4);
    const int segmentCount = std::max(1, static_cast<int>(std::round(length / std::max(targetSpacing, 1.0e-6))));
    std::vector<ParamPoint> points;
    points.reserve(static_cast<std::size_t>(segmentCount) + 1);
    for (int idx = 0; idx <= segmentCount; ++idx) {
        points.push_back(lerp(a, b, static_cast<double>(idx) / static_cast<double>(segmentCount)));
    }
    return points;
}

BoundaryEdgeSample sampleBoundaryCurve(const FittedSurface& surface,
                                       const std::vector<ParamPoint>& curve,
                                       std::uint64_t aKey,
                                       std::uint64_t bKey,
                                       double targetSpacing) {
    BoundaryEdgeSample sample;
    if (curve.size() < 2) {
        return sample;
    }
    const double spacing = std::max(targetSpacing, 1.0e-6);
    std::vector<double> cumulative(curve.size(), 0.0);
    for (std::size_t idx = 1; idx < curve.size(); ++idx) {
        cumulative[idx] = cumulative[idx - 1] + surfaceSegmentLength(surface, curve[idx - 1], curve[idx], 4);
    }
    const double length = cumulative.back();
    if (length <= 1.0e-12) {
        return sample;
    }
    // 链内尖角必须钉成采样点：均匀重采样会把边界锚固 V 齿等真实角部削平
    //（即便采样基底已换成原始折线）。角点用 3D 窗口转角判定，对源网格密度
    // 鲁棒；无链内角点时退化为原来的整段均匀采样，逐点一致。
    const double cornerWindow = std::max(1.0e-7, 0.10 * spacing);
    std::vector<std::size_t> pinned;
    pinned.push_back(0);
    {
        // 链内角点同样要做拖影抑制：窗口内只留最尖的一个，避免紧贴的重复钉点。
        std::vector<std::size_t> flagged;
        std::vector<double> flaggedAngles;
        for (std::size_t idx = 1; idx + 1 < curve.size(); ++idx) {
            const double angle = windowTurnAngle3d(surface, curve, idx, false, cornerWindow);
            if (angle >= 0.35) {
                flagged.push_back(idx);
                flaggedAngles.push_back(angle);
            }
        }
        suppressCornerSmear(flagged, flaggedAngles, cumulative, length, cornerWindow, &pinned);
    }
    pinned.push_back(curve.size() - 1);
    std::sort(pinned.begin(), pinned.end());
    pinned.erase(std::unique(pinned.begin(), pinned.end()), pinned.end());

    sample.points.push_back(curve.front());
    sample.vertexKeys.push_back(aKey);
    for (std::size_t pin = 1; pin < pinned.size(); ++pin) {
        const std::size_t fromIndex = pinned[pin - 1];
        const std::size_t toIndex = pinned[pin];
        if (toIndex <= fromIndex) {
            continue;
        }
        const double fromStation = cumulative[fromIndex];
        const double toStation = cumulative[toIndex];
        const double pieceLength = toStation - fromStation;
        if (pieceLength <= 1.0e-12) {
            if (distance2(sample.points.back(), curve[toIndex]) > 1.0e-16) {
                sample.points.push_back(curve[toIndex]);
                sample.vertexKeys.push_back(0);
            }
            continue;
        }
        const int segmentCount = std::max(1, static_cast<int>(std::round(pieceLength / spacing)));
        for (int idx = 1; idx <= segmentCount; ++idx) {
            const double station =
                fromStation + pieceLength * static_cast<double>(idx) / static_cast<double>(segmentCount);
            const ParamPoint point = idx == segmentCount
                                         ? curve[toIndex]
                                         : curvePointAtLength(curve, cumulative, station);
            if (distance2(sample.points.back(), point) <= 1.0e-16) {
                continue;
            }
            sample.points.push_back(point);
            sample.vertexKeys.push_back(0);
        }
    }
    if (sample.points.size() < 2) {
        sample.points.clear();
        sample.vertexKeys.clear();
        return sample;
    }
    sample.points.front() = curve.front();
    sample.points.back() = curve.back();
    sample.vertexKeys.front() = aKey;
    sample.vertexKeys.back() = bKey;
    return sample;
}

// 源边界语义边的采样基底替换：把面多边形上的弦链换回原始网格边界折线的对应
// 弧段。弦链是 graphBoundary 按间距重采样的产物，跳过了中间的原始边界顶点；
// 在陡峭侧壁处 uv 弦上的采样点 lift 后会横向偏离真实边界（uv 度量被投影压
// 缩，微小 uv 偏差放大成 3D 锯齿）。原始折线顶点是真实网格节点，段内插值
// lift 后精确落在网格边界边上。端点保持弦链端点不动（跨膜片与缝的焊接锚
// 点）。stations 是原始边界各顶点的 3D 弧长（size = 顶点数 + 1，末项为周
// 长）。定位失败或弧段方向歧义时返回空，调用方退回弦链。
std::vector<ParamPoint> sourceBoundaryChainForEdge(const std::vector<ParamPoint>& loop,
                                                   const std::vector<double>& stations,
                                                   const std::vector<ParamPoint>& chordChain,
                                                   double targetSpacing) {
    const std::size_t count = loop.size();
    if (count < 3 || chordChain.size() < 2 || stations.size() != count + 1) {
        return {};
    }
    const double perimeter = stations.back();
    if (perimeter <= 1.0e-12) {
        return {};
    }
    // 端点/中点离原始边界太远说明这条边并不真在源边界上（标志错位），放弃。
    const double guard = 0.75 * std::max(targetSpacing, 1.0e-6);
    const double guard2 = guard * guard;
    const auto stationOf = [&](const ParamPoint& point, double* distance2Out, int* edgeIndexOut) {
        const BoundaryHit hit = locateOnPolylineBoundary(loop, point, distance2Out);
        if (edgeIndexOut != nullptr) {
            *edgeIndexOut = hit.edgeIndex;
        }
        const std::size_t edge = static_cast<std::size_t>(hit.edgeIndex);
        return stations[edge] + hit.t * (stations[edge + 1] - stations[edge]);
    };
    double distanceA2 = 0.0;
    double distanceB2 = 0.0;
    double distanceM2 = 0.0;
    int edgeIndexA = 0;
    const double stationA = stationOf(chordChain.front(), &distanceA2, &edgeIndexA);
    const double stationB = stationOf(chordChain.back(), &distanceB2, nullptr);
    const double stationM = stationOf(chordChain[chordChain.size() / 2], &distanceM2, nullptr);
    if (distanceA2 > guard2 || distanceB2 > guard2 || distanceM2 > guard2) {
        return {};
    }
    const auto forwardSpan = [&](double from, double to) {
        double span = to - from;
        if (span < 0.0) {
            span += perimeter;
        }
        return span;
    };
    const double forwardLength = forwardSpan(stationA, stationB);
    if (forwardLength <= 1.0e-12 || perimeter - forwardLength <= 1.0e-12) {
        return {};
    }
    // 弦链中点决定走向：正向弧包含中点则沿边界正向走，否则反向。
    const bool forward = forwardSpan(stationA, stationM) <= forwardLength + 1.0e-9;
    const double arcLength = forward ? forwardLength : perimeter - forwardLength;

    std::vector<ParamPoint> chain;
    chain.reserve(count / 2 + 2);
    chain.push_back(chordChain.front());
    for (std::size_t step = 1; step <= count; ++step) {
        const std::size_t vertexIndex =
            forward ? (static_cast<std::size_t>(edgeIndexA) + step) % count
                    : (static_cast<std::size_t>(edgeIndexA) + count - (step - 1)) % count;
        const double vertexStation = stations[vertexIndex];
        const double along = forward ? forwardSpan(stationA, vertexStation)
                                     : forwardSpan(vertexStation, stationA);
        if (along <= 1.0e-12) {
            continue;
        }
        if (along >= arcLength - 1.0e-12) {
            break;
        }
        chain.push_back(loop[vertexIndex]);
    }
    chain.push_back(chordChain.back());
    return compactPolyline(std::move(chain));
}

bool sameParamPoint(const ParamPoint& a, const ParamPoint& b, double tolerance2) {
    return distance2(a, b) <= tolerance2;
}


// 回代组装诊断计数（供 summary 回填）。
struct CutBackDiagnosticStats {
    int draftGuiNodes = 0;
    int draftGuiMembraneElements = 0;
    int draftGuiLineElements = 0;
    int draftGuiBeamElements = 0;
    int draftGuiSupportConstraints = 0;
    int removedOrphanNodes = 0;
    // 全局缝合网格里被丢弃的三角形（材料缺失/下标越界/焊接塌角/展平度量退化）。
    int droppedGlobalTriangles = 0;
    // 集成模式：待替换的原膜单元里「参考度量没被更新」的个数——这些单元节点已移
    // 动到 as-cut 位置但仍持有旧度量，装配应变是错的，必须提示用户。
    int staleSourceMembranes = 0;
    // standalone 模式：addMembraneElement 失败被跳过的三角形数。
    int skippedDraftMembranes = 0;
};

// 拓扑不变（继承原网格）的回代组装：集成模式直接复用原 subnode/膜单元 id，仅改节点
// 坐标与膜单元参考度量，原索/梁/支座自然保留；standalone 模式按 subnode 精确重建。
bool buildCutBackDraftGuiModel(const GuiModel& sourceModel,
                               const std::vector<int>& membraneElementIdsToReplace,
                               const std::vector<GlobalCutNode>& originalNodes,
                               const std::vector<GlobalCutNode>& solvedNodes,
                               const std::vector<GlobalCutTriangle>& triangles,
                               bool solved,
                               bool integrateWithSourceModel,
                               GuiModel* draftModel,
                               CutBackDiagnosticStats* stats) {
    if (draftModel == nullptr || originalNodes.empty()) {
        return false;
    }
    if (integrateWithSourceModel) {
        *draftModel = sourceModel;
    } else {
        draftModel->clear();
    }

    // 拓扑不变（继承原网格）：集成模式直接复用原 subnode / 原膜单元 id，仅更新节点坐标
    // 与膜单元参考度量；原索/梁/支座自然保留。standalone 模式按 subnode 精确对应重建。
    std::unordered_map<int, std::vector<const Constraint*>> supportsBySourceSubnode;
    for (const Constraint& constraint : sourceModel.constraints()) {
        if (constraint.type.compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
            || constraint.subnodeIds.empty()) {
            continue;
        }
        supportsBySourceSubnode[constraint.subnodeIds.front()].push_back(&constraint);
    }

    // standalone 模式没有原结构节点可复用：为链上的原结构顶点创建草稿节点，
    // 并把支座拷贝过去。integrate 模式直接用原 subnode。
    std::unordered_map<int, int> draftSubnodeBySource;
    std::set<std::pair<int, int>> copiedSupportTargets;
    auto draftSubnodeForSource = [&](int sourceSubnodeId, const Vector3& position) -> int {
        if (integrateWithSourceModel) {
            return sourceSubnodeId;
        }
        const auto existing = draftSubnodeBySource.find(sourceSubnodeId);
        if (existing != draftSubnodeBySource.end()) {
            return existing->second;
        }
        const int nodeId = draftModel->addSingleNode(
            QStringLiteral("CutBack Source Node %1").arg(sourceSubnodeId),
            toQVector3D(position));
        const GeneralizedNode* node = draftModel->findGeneralizedNode(nodeId);
        if (node == nullptr || node->subnodes.empty()) {
            return 0;
        }
        const int draftSubnodeId = node->subnodes.front().id;
        draftSubnodeBySource.emplace(sourceSubnodeId, draftSubnodeId);
        const auto supportIt = supportsBySourceSubnode.find(sourceSubnodeId);
        if (supportIt != supportsBySourceSubnode.end()) {
            for (const Constraint* support : supportIt->second) {
                if (support == nullptr
                    || !copiedSupportTargets.insert({support->id, draftSubnodeId}).second) {
                    continue;
                }
                draftModel->addSupportConstraint(QStringLiteral("%1 CutBack").arg(support->name),
                                                 draftSubnodeId,
                                                 support->fixedTranslations,
                                                 support->prescribedTranslation,
                                                 support->fixedRotations,
                                                 support->prescribedRotation);
            }
        }
        return draftSubnodeId;
    };

    // 裁剪节点 → 草稿 subnode：按 sourceSubnodeId 精确对应（拓扑不变）。
    //  · 集成模式：直接复用原 subnode（原索/梁/支座本就挂着，原样保留）。
    //  · standalone：每个 subnode 建一个草稿节点，并把支座拷过去；供线单元重建用。
    std::vector<int> cutSubnodeIds(originalNodes.size(), 0);
    for (std::size_t idx = 0; idx < originalNodes.size(); ++idx) {
        const int srcSubnode = originalNodes[idx].sourceSubnodeId;
        Vector3 coord = originalNodes[idx].xyz;
        if (solved && idx < solvedNodes.size()) {
            coord = solvedNodes[idx].xyz;
        }
        if (integrateWithSourceModel) {
            if (srcSubnode > 0) {
                if (draftModel->findSubnode(srcSubnode) == nullptr) {
                    return false;
                }
                cutSubnodeIds[idx] = srcSubnode; // 复用原结构 subnode
                continue;
            }
            return false;
        } else {
            const int draftSubnode = srcSubnode > 0
                                         ? draftSubnodeForSource(srcSubnode, coord)
                                         : 0;
            if (draftSubnode > 0) {
                cutSubnodeIds[idx] = draftSubnode;
                continue;
            }
            const int nodeId =
                draftModel->addSingleNode(QStringLiteral("CutBack Node %1").arg(idx + 1),
                                          toQVector3D(coord));
            const GeneralizedNode* node = draftModel->findGeneralizedNode(nodeId);
            if (node == nullptr || node->subnodes.empty()) {
                return false;
            }
            cutSubnodeIds[idx] = node->subnodes.front().id;
        }
    }

    int membraneCount = 0;
    std::set<int> updatedSourceElementIds; // 集成模式：参考度量已更新的原膜单元
    for (std::size_t triangleIndex = 0; triangleIndex < triangles.size(); ++triangleIndex) {
        const GlobalCutTriangle& triangle = triangles[triangleIndex];
        if (triangle.material == nullptr) {
            continue;
        }
        const int ia = triangle.nodeIndices[0];
        const int ib = triangle.nodeIndices[1];
        const int ic = triangle.nodeIndices[2];
        if (ia < 0 || ib < 0 || ic < 0
            || static_cast<std::size_t>(ia) >= cutSubnodeIds.size()
            || static_cast<std::size_t>(ib) >= cutSubnodeIds.size()
            || static_cast<std::size_t>(ic) >= cutSubnodeIds.size()) {
            continue;
        }
        if (integrateWithSourceModel) {
            const Element* existing = draftModel->findElement(triangle.sourceElementId);
            if (existing == nullptr || !isMembraneElement(*existing) || existing->subnodeIds.size() != 3) {
                return false;
            }
            std::array<int, 3> orderedNodes = {-1, -1, -1};
            std::array<int, 3> orderedCorners = {-1, -1, -1};
            const std::array<int, 3> triangleNodes = {ia, ib, ic};
            for (int corner = 0; corner < 3; ++corner) {
                const int wantedSubnode = existing->subnodeIds[static_cast<std::size_t>(corner)];
                for (int localCorner = 0; localCorner < 3; ++localCorner) {
                    const int nodeIndex = triangleNodes[static_cast<std::size_t>(localCorner)];
                    if (nodeIndex < 0 || static_cast<std::size_t>(nodeIndex) >= originalNodes.size()) {
                        continue;
                    }
                    if (originalNodes[static_cast<std::size_t>(nodeIndex)].sourceSubnodeId == wantedSubnode) {
                        orderedNodes[static_cast<std::size_t>(corner)] = nodeIndex;
                        orderedCorners[static_cast<std::size_t>(corner)] = localCorner;
                        break;
                    }
                }
                if (orderedNodes[static_cast<std::size_t>(corner)] < 0
                    || orderedCorners[static_cast<std::size_t>(corner)] < 0) {
                    return false;
                }
            }
            const auto& flatA = triangle.flatCorners[static_cast<std::size_t>(orderedCorners[0])];
            const auto& flatB = triangle.flatCorners[static_cast<std::size_t>(orderedCorners[1])];
            const auto& flatC = triangle.flatCorners[static_cast<std::size_t>(orderedCorners[2])];
            const std::array<double, 3> referenceMetric =
                metricFrom2d(flatA[0], flatA[1], flatB[0], flatB[1], flatC[0], flatC[1]);
            if (!isValidMetric(referenceMetric)) {
                return false;
            }

            const GlobalCutNode& a = originalNodes[static_cast<std::size_t>(orderedNodes[0])];
            const GlobalCutNode& b = originalNodes[static_cast<std::size_t>(orderedNodes[1])];
            const GlobalCutNode& c = originalNodes[static_cast<std::size_t>(orderedNodes[2])];
            const Element sourceElement = *existing;
            if (!draftModel->updateMembraneElement(sourceElement.id,
                                                   sourceElement.analysisType,
                                                   sourceElement.stiffness,
                                                   sourceElement.forceValue,
                                                   sourceElement.poissonRatio,
                                                   referenceMetric,
                                                   sourceElement.rhoOverE,
                                                   sourceElement.elasticModulus,
                                                   sourceElement.thickness,
                                                   sourceElement.density)) {
                return false;
            }
            if (triangle.material->orthotropic) {
                const double frameAngle = materialAngleInTriangleFrame(*triangle.material,
                                                                       a.xyz,
                                                                       b.xyz,
                                                                       c.xyz);
                draftModel->updateMembraneMaterialModel(sourceElement.id,
                                                        QStringLiteral("orthotropic"),
                                                        triangle.material->membraneE1,
                                                        triangle.material->membraneE2,
                                                        triangle.material->membraneG12,
                                                        triangle.material->membraneNu12,
                                                        frameAngle);
            }
            updatedSourceElementIds.insert(sourceElement.id);
        } else {
            QString error;
            const int elementId =
                draftModel->addMembraneElement(QStringLiteral("CutBack Membrane %1").arg(triangleIndex + 1),
                                               {cutSubnodeIds[static_cast<std::size_t>(ia)],
                                                cutSubnodeIds[static_cast<std::size_t>(ib)],
                                                cutSubnodeIds[static_cast<std::size_t>(ic)]},
                                               1,
                                               solverMembraneStiffness(*triangle.material),
                                               0.0,
                                               triangle.material->poissonRatio,
                                               triangle.referenceMetric,
                                               0.0,
                                               triangle.material->elasticModulus,
                                               triangle.material->thickness,
                                               0.0,
                                               &error);
            if (elementId <= 0) {
                if (stats != nullptr) {
                    ++stats->skippedDraftMembranes;
                }
                continue;
            }
            if (triangle.material->orthotropic) {
                // 材料角换算到回代膜元自己的边框架（节点顺序 = 这里的 ia,ib,ic），
                // 求解器按"相对第一条边"解释该角。
                const double frameAngle = materialAngleInTriangleFrame(
                    *triangle.material,
                    originalNodes[static_cast<std::size_t>(ia)].xyz,
                    originalNodes[static_cast<std::size_t>(ib)].xyz,
                    originalNodes[static_cast<std::size_t>(ic)].xyz);
                draftModel->updateMembraneMaterialModel(elementId,
                                                        QStringLiteral("orthotropic"),
                                                        triangle.material->membraneE1,
                                                        triangle.material->membraneE2,
                                                        triangle.material->membraneG12,
                                                        triangle.material->membraneNu12,
                                                        frameAngle);
            }
        }
        ++membraneCount;
    }

    // 集成模式：待替换的原膜单元若没被任何裁剪三角形更新参考度量（三角形在缝合/
    // 组装环节被丢），其节点已移到 as-cut 位置而度量还是旧的——装配应变错误。计数
    // 上报给摘要，让用户看到而不是静默错下去。
    if (integrateWithSourceModel && stats != nullptr) {
        for (int elementId : membraneElementIdsToReplace) {
            const Element* element = sourceModel.findElement(elementId);
            if (element == nullptr || !isMembraneElement(*element)
                || element->subnodeIds.size() != 3) {
                continue;
            }
            if (updatedSourceElementIds.count(elementId) == 0) {
                ++stats->staleSourceMembranes;
            }
        }
    }

    int lineCount = 0;
    int beamCount = 0;
    // 集成模式：原索/梁本就挂在复用的原 subnode 上，原样保留（初应变完全不变），
    // 无需重建。standalone 模式：按 subnode 精确对应重建「所有 subnode 都落在膜上」
    // 的线单元（边界索 + 内部脊/谷索）与梁；支座已在建节点时随 draftSubnodeForSource
    // 拷贝。
    if (!integrateWithSourceModel) {
        const auto mapSubnode = [&](int srcSub) -> int {
            const auto it = draftSubnodeBySource.find(srcSub);
            return it != draftSubnodeBySource.end() ? it->second : 0;
        };
        for (const Element& element : sourceModel.elements()) {
            if (isMembraneElement(element) || element.subnodeIds.size() < 2) {
                continue;
            }
            std::vector<int> mapped;
            mapped.reserve(element.subnodeIds.size());
            bool allOnMembrane = true;
            for (int srcSub : element.subnodeIds) {
                const int draftSub = mapSubnode(srcSub);
                if (draftSub <= 0) {
                    allOnMembrane = false;
                    break;
                }
                mapped.push_back(draftSub);
            }
            if (!allOnMembrane || mapped.size() < 2) {
                continue;
            }
            // 初应变一致：直接继承源 restLength。standalone 节点在原几何位置，弦长
            // 与设计一致 → 装配应变完全一致。
            QString error;
            const int lineId = draftModel->addElement(QStringLiteral("%1 CutBack").arg(element.name),
                                                      mapped,
                                                      element.analysisType,
                                                      element.role,
                                                      element.stiffness,
                                                      element.restLength,
                                                      element.forceValue,
                                                      element.rhoOverE,
                                                      &error);
            if (lineId > 0) {
                draftModel->updateElementMaterial(lineId,
                                                  element.elasticModulus,
                                                  element.area,
                                                  element.density);
                draftModel->setLineElementSection(lineId,
                                                  element.sectionLibraryKind,
                                                  element.sectionName,
                                                  element.sectionParameters);
                ++lineCount;
            }
        }
        for (const BeamElement& beam : sourceModel.beamElements()) {
            const int fromSub = mapSubnode(beam.startSubnodeId);
            const int toSub = mapSubnode(beam.endSubnodeId);
            if (fromSub <= 0 || toSub <= 0 || fromSub == toSub) {
                continue;
            }
            const int beamId = draftModel->addBeamElement(QStringLiteral("%1 CutBack").arg(beam.name),
                                                          fromSub,
                                                          toSub,
                                                          beam.elasticModulus,
                                                          beam.area,
                                                          beam.inertiaY,
                                                          beam.inertiaZ,
                                                          beam.torsionConstant,
                                                          beam.density,
                                                          beam.poissonRatio,
                                                          beam.enabled,
                                                          beam.localYHint);
            if (beamId > 0) {
                draftModel->setBeamElementSection(beamId,
                                                  beam.sectionLibraryKind,
                                                  beam.sectionName,
                                                  beam.sectionParameters);
                ++beamCount;
            }
        }
    }

    // 集成模式：把复用的原 subnode 移到 as-cut 几何（cutMeshAlongCurves 产出的位置，
    // 边界点已吸附到裁剪线），作为回代可视化与求解初值。只移动「确实变了位置」的节点
    // （边界/缝点），内部点保留原双精度位置不动。索/梁端点随之移动 → 线元原长按比例
    // 重算保初应变（restLength ×= 新长/旧长）；梁无初应变，直接采用 as-cut 几何。
    if (integrateWithSourceModel) {
        std::unordered_map<int, Vector3> movedTarget; // subnodeId -> as-cut xyz
        for (std::size_t idx = 0; idx < originalNodes.size(); ++idx) {
            const int sub = cutSubnodeIds[idx];
            if (sub <= 0) {
                continue;
            }
            const Subnode* sn = draftModel->findSubnode(sub);
            if (sn == nullptr) {
                continue;
            }
            const Vector3 target = solved && idx < solvedNodes.size() ? solvedNodes[idx].xyz
                                                                      : originalNodes[idx].xyz;
            if ((target - sn->preciseLocalCoord).norm() <= 1.0e-9) {
                continue; // 内部点未动，保留原位置
            }
            movedTarget[sub] = target;
        }
        if (!movedTarget.empty()) {
            std::unordered_map<int, double> oldLen; // 受影响线元移动前长度
            std::vector<BeamElement> beamsToRefresh;
            std::vector<Constraint> supportsToRefresh;
            for (const Element& element : draftModel->elements()) {
                if (isMembraneElement(element) || element.restLength <= 0.0) {
                    continue;
                }
                bool touches = false;
                for (int s : element.subnodeIds) {
                    if (movedTarget.count(s) > 0) {
                        touches = true;
                        break;
                    }
                }
                if (touches) {
                    oldLen[element.id] = draftModel->sequenceLengthPrecise(element.subnodeIds);
                }
            }
            for (const BeamElement& beam : draftModel->beamElements()) {
                if (movedTarget.count(beam.startSubnodeId) > 0
                    || movedTarget.count(beam.endSubnodeId) > 0) {
                    beamsToRefresh.push_back(beam);
                }
            }
            for (const Constraint& constraint : draftModel->constraints()) {
                if (constraint.type.compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
                    || constraint.subnodeIds.empty()
                    || movedTarget.count(constraint.subnodeIds.front()) == 0) {
                    continue;
                }
                supportsToRefresh.push_back(constraint);
            }
            for (const auto& [sub, target] : movedTarget) {
                const Subnode* sn = draftModel->findSubnode(sub);
                if (sn != nullptr) {
                    // 双精度重载：as-cut 坐标不经 QVector3D 截断，膜参考度量(double)
                    // 与节点坐标同精度，否则大坐标模型装配应变误差可达预应力量级。
                    draftModel->updateSubnode(sub, sn->name, target, sn->active);
                }
            }
            for (const BeamElement& beam : beamsToRefresh) {
                // The cut-back model keeps beam ids/properties, but its corotational
                // reference geometry must follow the moved as-cut endpoints.
                if (!draftModel->updateBeamElement(beam.id,
                                                   beam.name,
                                                   beam.startSubnodeId,
                                                   beam.endSubnodeId,
                                                   beam.elasticModulus,
                                                   beam.area,
                                                   beam.inertiaY,
                                                   beam.inertiaZ,
                                                   beam.torsionConstant,
                                                   beam.density,
                                                   beam.poissonRatio,
                                                   beam.enabled,
                                                   beam.localYHint,
                                                   true)) {
                    return false;
                }
                draftModel->setBeamElementSection(beam.id,
                                                  beam.sectionLibraryKind,
                                                  beam.sectionName,
                                                  beam.sectionParameters);
            }
            for (const Constraint& support : supportsToRefresh) {
                const int subnodeId = support.subnodeIds.empty() ? 0 : support.subnodeIds.front();
                const Subnode* sn = draftModel->findSubnode(subnodeId);
                // 双精度重载：float 截断的支座位置在大坐标下超出 snap 容差，会把
                // 节点压回 float 位置、抵消 as-cut 双精度几何。
                if (sn == nullptr
                    || !draftModel->updateSupportConstraint(support.id,
                                                            subnodeId,
                                                            support.fixedTranslations,
                                                            sn->preciseLocalCoord,
                                                            support.fixedRotations,
                                                            support.precisePrescribedRotation)) {
                    return false;
                }
            }
            std::vector<int> ids;
            std::vector<double> rests;
            ids.reserve(oldLen.size());
            rests.reserve(oldLen.size());
            for (const auto& [elementId, lold] : oldLen) {
                const Element* element = draftModel->findElement(elementId);
                if (element == nullptr || lold <= 1.0e-12) {
                    continue;
                }
                const double lnew = draftModel->sequenceLengthPrecise(element->subnodeIds);
                ids.push_back(elementId);
                rests.push_back(element->restLength * lnew / lold);
            }
            if (!ids.empty()) {
                draftModel->applyLineElementRestLengths(ids, rests);
            }
        }
    }

    if (integrateWithSourceModel) {
        std::set<int> liveSubnodes;
        for (const Element& element : draftModel->elements()) {
            liveSubnodes.insert(element.subnodeIds.begin(), element.subnodeIds.end());
        }
        for (const BeamElement& beam : draftModel->beamElements()) {
            liveSubnodes.insert(beam.startSubnodeId);
            liveSubnodes.insert(beam.endSubnodeId);
        }
        for (const Constraint& constraint : draftModel->constraints()) {
            liveSubnodes.insert(constraint.subnodeIds.begin(), constraint.subnodeIds.end());
        }
        for (const auto& superElement : draftModel->superElements()) {
            liveSubnodes.insert(superElement.subnodeIds.begin(), superElement.subnodeIds.end());
        }
        for (const auto& load : draftModel->loads()) {
            liveSubnodes.insert(load.targetSubnodeId);
        }
        for (const auto& load : draftModel->surfaceLoads()) {
            liveSubnodes.insert(load.targetSubnodeIds.begin(), load.targetSubnodeIds.end());
            liveSubnodes.insert(load.projectedHullSubnodeIds.begin(),
                                load.projectedHullSubnodeIds.end());
        }

        // 复用原 subnode 后，被替换的原膜单元节点几乎都被新膜元重新引用；仅当某膜
        // 顶点无 subnode 锚点（按 uv 焊接、另建了新节点）时原节点才可能成为孤立零刚度
        // 自由节点 → 作为清理候选。
        std::set<int> replacedSourceSubnodes;
        for (int elementId : membraneElementIdsToReplace) {
            const Element* element = sourceModel.findElement(elementId);
            if (element != nullptr && isMembraneElement(*element)) {
                replacedSourceSubnodes.insert(element->subnodeIds.begin(),
                                              element->subnodeIds.end());
            }
        }
        std::vector<int> orphanSubnodes;
        for (int subnodeId : replacedSourceSubnodes) {
            if (!liveSubnodes.contains(subnodeId)) {
                orphanSubnodes.push_back(subnodeId);
            }
        }
        for (int subnodeId : orphanSubnodes) {
            if (draftModel->removeSubnode(subnodeId) && stats != nullptr) {
                ++stats->removedOrphanNodes;
            }
        }
    }

    if (stats != nullptr) {
        // 报告草稿模型里的「实际」构件数（集成模式索/梁是保留的原构件，lineCount/
        // beamCount 这种「新建计数」为 0，会误导），而不是新建计数。
        int actualLineElements = 0;
        for (const Element& element : draftModel->elements()) {
            if (isLineElement(element)) {
                ++actualLineElements;
            }
        }
        (void)lineCount;
        (void)beamCount;
        stats->draftGuiNodes = static_cast<int>(draftModel->generalizedNodes().size());
        stats->draftGuiMembraneElements = membraneCount;
        stats->draftGuiLineElements = actualLineElements;
        stats->draftGuiBeamElements = static_cast<int>(draftModel->beamElements().size());
        stats->draftGuiSupportConstraints = static_cast<int>(draftModel->constraints().size());
    }
    return !draftModel->generalizedNodes().empty() && membraneCount > 0;
}

bool assembleCutBackDraftModelFromResult(
    const GuiModel& guiModel,
    const std::vector<int>& membraneElementIds,
    const SourceData& source,
    const MembraneCuttingPatternResult& cuttingResult,
    GuiModel* draftModelOut,
    gt::model::MembraneCuttingCutBackModelSummary* summaryOut,
    QString* errorMessage,
    MembraneCuttingProgressCallback progressCallback) {
    if (draftModelOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cut-back draft model output is null.");
        }
        return false;
    }
    if (cuttingResult.panels.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("No membrane cutting panels are available for the cut-back draft model.");
        }
        return false;
    }

    const std::unordered_map<int, SourceTriangle> sourceById = sourceTriangleLookup(source);
    std::vector<GlobalCutNode> nodes;
    std::vector<GlobalCutTriangle> triangles;
    int droppedTriangles = 0;
    if (!buildGlobalCutMesh(cuttingResult.panels, sourceById, &nodes, &triangles, &droppedTriangles)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to build the global cut-back membrane mesh.");
        }
        return false;
    }

    CutBackDiagnosticStats stats;
    stats.droppedGlobalTriangles = droppedTriangles;

    // 拓扑不变 → 按 subnode 精确对应复用原结构（集成模式直接复用原 subnode、保留索/
    // 梁/支座）。不再做几何边界链匹配，省掉脆弱且耗时的匹配。
    reportProgress(progressCallback, QStringLiteral("组装裁剪回代 GuiModel"));
    GuiModel nextModel;
    if (!buildCutBackDraftGuiModel(guiModel,
                                   membraneElementIds,
                                   nodes,
                                   nodes,
                                   triangles,
                                   false,
                                   true,
                                   &nextModel,
                                   &stats)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to assemble the cut-back draft GuiModel.");
        }
        return false;
    }

    *draftModelOut = std::move(nextModel);
    if (summaryOut != nullptr) {
        summaryOut->nodes = stats.draftGuiNodes;
        summaryOut->membraneElements = stats.draftGuiMembraneElements;
        summaryOut->lineElements = stats.draftGuiLineElements;
        summaryOut->beamElements = stats.draftGuiBeamElements;
        summaryOut->supportConstraints = stats.draftGuiSupportConstraints;
        summaryOut->removedOrphanNodes = stats.removedOrphanNodes;
        summaryOut->droppedTriangles = stats.droppedGlobalTriangles + stats.skippedDraftMembranes;
        summaryOut->staleSourceMembranes = stats.staleSourceMembranes;
    }
    reportProgress(progressCallback, QStringLiteral("完成裁剪回代模型"));
    return true;
}

} // namespace

namespace gt::model {

MembraneCuttingPatternEstimate MembraneCuttingPatternService::estimateDefaultOptions(
    const GuiModel& guiModel,
    const std::vector<int>& membraneElementIds,
    double fallbackStripWidth) {
    MembraneCuttingPatternEstimate estimate;
    estimate.options.stripWidth = fallbackStripWidth > 1.0e-6 ? fallbackStripWidth : 2.0;
    estimate.options.seamAllowance = 0.02;
    estimate.options.relaxationIterations = 1200;

    SourceData source;
    QString ignored;
    if (!collectSource(guiModel, membraneElementIds, &source, &ignored)) {
        estimate.note = QStringLiteral("No membrane elements available for automatic cutting estimates.");
        return estimate;
    }

    double areaWeight = 0.0;
    double principalWeight = 0.0;
    double principalCos2 = 0.0;
    double principalSin2 = 0.0;
    double forceWeighted = 0.0;
    double maxForce = 0.0;
    const SurfaceFrame frame = baseSurfaceFrame(source);
    for (const SourceTriangle& triangle : source.triangles) {
        const double area = pointAreaWeight(triangle);
        const double force = std::isfinite(triangle.forceValue) ? triangle.forceValue : 0.0;
        const double absForce = std::abs(force);
        areaWeight += area;
        forceWeighted += area * force;
        maxForce = std::max(maxForce, absForce);
        Vector3 principalDirection;
        if (frame.valid
            && hasExplicitMembranePrincipalDirection(triangle)
            && membranePrincipalDirection3d(triangle, &principalDirection)) {
            Vector3 projected = principalDirection - frame.axisN * principalDirection.dot(frame.axisN);
            if (projected.squaredNorm() > 1.0e-14) {
                projected.normalize();
                const double theta = std::atan2(projected.dot(frame.axisV), projected.dot(frame.axisU));
                principalCos2 += area * std::cos(2.0 * theta);
                principalSin2 += area * std::sin(2.0 * theta);
                principalWeight += area;
            }
        }
    }
    if (areaWeight > 1.0e-12) {
        if (principalWeight > 1.0e-12
            && std::hypot(principalCos2, principalSin2) > 1.0e-10 * principalWeight) {
            estimate.options.directionAngle = 0.5 * std::atan2(principalSin2, principalCos2);
        } else {
            estimate.options.directionAngle = 0.0;
        }
        estimate.averageMembraneForce = forceWeighted / areaWeight;
        estimate.maxMembraneForce = maxForce;
    }
    estimate.note =
        QStringLiteral("Clean default: direction from membrane principal direction on the fitted surface; stress is handled by the flattening solver.");
    // 默认条宽按卷材幅宽给（fallback，通常 2 m），但裁剪线只能沿网格边走，条宽
    // 至少要有几倍网格边长；网格粗时抬高条宽并提示细化网格。
    const double meanEdge = meanSourceEdgeLength(source);
    estimate.meanEdgeLength = meanEdge;
    if (meanEdge > 0.0 && estimate.options.stripWidth < kRecommendedStripWidthPerEdge * meanEdge) {
        estimate.options.stripWidth = kRecommendedStripWidthPerEdge * meanEdge;
        estimate.note += QStringLiteral(" Mesh is coarse (mean edge %1 m): strip width raised to %2 m; refine the membrane mesh for fabric-width strips.")
                             .arg(meanEdge, 0, 'f', 2)
                             .arg(estimate.options.stripWidth, 0, 'f', 2);
    }
    return estimate;
}

bool MembraneCuttingPatternService::buildPreview(const GuiModel& guiModel,
                                                 const std::vector<int>& membraneElementIds,
                                                 const MembraneCuttingPatternOptions& options,
                                                 MembraneCuttingPatternPreview* previewOut,
                                                 QString* errorMessage) {
    if (previewOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Preview output is null.");
        }
        return false;
    }
    SourceData source;
    if (!collectSource(guiModel, membraneElementIds, &source, errorMessage)) {
        return false;
    }
    FittedSurface surface = fitSurface(&source, options.directionAngle);
    SourceBoundaries sourceBoundaries = extractBoundaries(source);
    annotateSourceBoundariesStructuralEdges(guiModel, &sourceBoundaries);
    const SourceBoundary& sourceBoundary = sourceBoundaries.outer;
    const std::vector<ParamPoint>& boundary = sourceBoundary.points;
    if (!surface.valid || boundary.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to prepare membrane cutting preview.");
        }
        return false;
    }

    double minU = 0.0;
    double maxU = 0.0;
    double minV = 0.0;
    double maxV = 0.0;
    uvBounds(boundary, &minU, &maxU, &minV, &maxV);
    const double vSpan = std::max(maxV - minV, 1.0e-6);
    const double width = options.stripWidth > 1.0e-6 ? options.stripWidth : vSpan;
    const int bandCount = std::max(1, static_cast<int>(std::ceil(vSpan / width)));

    *previewOut = MembraneCuttingPatternPreview{};
    previewOut->sourceMembraneElementIds = source.elementIds;
    previewOut->origin = surface.origin;
    previewOut->axisU = surface.axisU;
    previewOut->axisV = surface.axisV;
    previewOut->axisN = surface.axisN;
    if (options.lineMode == MembraneCuttingLineMode::Custom) {
        previewOut->note =
            QStringLiteral("Preview uses custom cut lines only; automatic split lines are hidden.");
        return true;
    }
    previewOut->note = options.lineMode == MembraneCuttingLineMode::Planar
                           ? QStringLiteral("Preview uses equal-distance split lines on the fitted surface; meshing runs only after Divide.")
                           : QStringLiteral("Preview uses geodesic strip lines on the fitted surface; meshing runs only after Divide.");

    const double uPad = std::max(0.25, 0.05 * (maxU - minU));
    const double nPad = std::max(0.50, 0.20 * vSpan);
    for (int idx = 1; idx < bandCount; ++idx) {
        const double offset = minV + vSpan * static_cast<double>(idx) / static_cast<double>(bandCount);
        previewOut->cutOffsets.push_back(offset);
        MembraneCuttingPreviewPlane plane;
        plane.offset = offset;
        plane.showPlane = false;
        plane.corners = {
            surface.point(minU - uPad, offset) - surface.axisN * nPad,
            surface.point(maxU + uPad, offset) - surface.axisN * nPad,
            surface.point(maxU + uPad, offset) + surface.axisN * nPad,
            surface.point(minU - uPad, offset) + surface.axisN * nPad
        };
        if (options.lineMode == MembraneCuttingLineMode::Planar) {
            for (const SourceTriangle& triangle : source.triangles) {
                std::vector<Vector3> hits;
                for (int edge = 0; edge < 3; ++edge) {
                    const ParamPoint aUv = triangle.uv[static_cast<std::size_t>(edge)];
                    const ParamPoint bUv = triangle.uv[static_cast<std::size_t>((edge + 1) % 3)];
                    const double a = aUv.v - offset;
                    const double b = bUv.v - offset;
                    if ((a < -1.0e-9 && b < -1.0e-9) || (a > 1.0e-9 && b > 1.0e-9)
                        || std::abs(bUv.v - aUv.v) <= 1.0e-12) {
                        continue;
                    }
                    const double t = std::clamp((offset - aUv.v) / (bUv.v - aUv.v), 0.0, 1.0);
                    hits.push_back(triangle.xyz[static_cast<std::size_t>(edge)]
                                   + (triangle.xyz[static_cast<std::size_t>((edge + 1) % 3)]
                                      - triangle.xyz[static_cast<std::size_t>(edge)]) * t);
                }
                if (hits.size() >= 2) {
                    plane.intersectionSegments.push_back({hits[0], hits[1]});
                }
            }
        } else {
            ParamCurve cutCurve = makeCutCurve(surface, boundary, offset, minV, maxV, options.lineMode);
            cutCurve = resampleCurveBySpacingPreserveCorners(surface,
                                                             std::move(cutCurve.points),
                                                             resolveTargetSpacing(options, width));
            for (std::size_t pointIndex = 1; pointIndex < cutCurve.points.size(); ++pointIndex) {
                const ParamPoint& a = cutCurve.points[pointIndex - 1];
                const ParamPoint& b = cutCurve.points[pointIndex];
                plane.intersectionSegments.push_back({surface.point(a.u, a.v),
                                                      surface.point(b.u, b.v)});
            }
        }
        previewOut->planes.push_back(std::move(plane));
    }
    return true;
}

bool MembraneCuttingPatternService::buildInteractivePreview(
    const GuiModel& guiModel,
    const std::vector<int>& membraneElementIds,
    const MembraneCuttingInteractiveOptions& options,
    MembraneCuttingInteractivePreview* previewOut,
    QString* errorMessage,
    bool lightweightLines,
    int lightweightLineStartIndex,
    MembraneCuttingInteractivePreviewCache* previewCache) {
    if (previewOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Interactive membrane cutting preview output is null.");
        }
        return false;
    }

    SourceData source;
    if (!collectSource(guiModel, membraneElementIds, &source, errorMessage)) {
        return false;
    }
    FittedSurface surface = fitSurface(&source, options.directionAngle);
    SourceBoundaries sourceBoundaries = extractBoundaries(source);
    annotateSourceBoundariesStructuralEdges(guiModel, &sourceBoundaries);
    const SourceBoundary& sourceBoundary = sourceBoundaries.outer;
    const std::vector<ParamPoint>& boundary = sourceBoundary.points;
    if (!surface.valid || boundary.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to prepare interactive membrane cutting preview.");
        }
        return false;
    }

    double minU = 0.0;
    double maxU = 0.0;
    double minV = 0.0;
    double maxV = 0.0;
    uvBounds(boundary, &minU, &maxU, &minV, &maxV);

    *previewOut = MembraneCuttingInteractivePreview{};
    previewOut->sourceMembraneElementIds = source.elementIds;
    previewOut->origin = surface.origin;
    previewOut->axisU = surface.axisU;
    previewOut->axisV = surface.axisV;
    previewOut->axisN = surface.axisN;
    previewOut->note =
        QStringLiteral("Interactive preview: selectable boundary points plus manual fitted-surface geodesic cut lines.");

    const std::vector<MembraneCuttingControlPoint> boundaryControls =
        sampledBoundaryControls(surface, sourceBoundaries, options.boundaryPointCount, &source);
    previewOut->boundaryPoints.reserve(boundaryControls.size());
    int nextPointId = 1;
    for (MembraneCuttingControlPoint control : boundaryControls) {
        nextPointId = std::max(nextPointId, control.id + 1);
        previewOut->boundaryPoints.push_back(std::move(control));
    }

    std::unordered_map<int, ParamPoint> pointById;
    std::unordered_map<int, Vector3> boundaryDisplayPointById;
    pointById.reserve(previewOut->boundaryPoints.size()
                      + options.manualLines.size()
                            * static_cast<std::size_t>(std::max(2, options.linePointCount)));
    boundaryDisplayPointById.reserve(previewOut->boundaryPoints.size());
    for (const MembraneCuttingControlPoint& point : previewOut->boundaryPoints) {
        pointById.emplace(point.id, ParamPoint{point.u, point.v});
        boundaryDisplayPointById.emplace(point.id, point.xyz);
    }

    // 预览割线与最终分片对齐：测地线模式下用真实网格上的 MeshCurve（每个网格
    // 边交点都保留）作展示折线，避免 uv 重采样+lift 在曲率处与最终面片边界不
    // 一致。构建失败时下面按需回退到 uv 路径。
    const std::size_t lightweightStartIndex =
        lightweightLines
            ? static_cast<std::size_t>(std::clamp(lightweightLineStartIndex,
                                                  0,
                                                  static_cast<int>(options.manualLines.size())))
            : options.manualLines.size();
    const bool cacheMatchesContext =
        previewCache != nullptr
        && previewCache->sourceMembraneElementIds == source.elementIds
        && nearlyEqual(previewCache->directionAngle, options.directionAngle)
        && previewCache->boundaryPointCount == options.boundaryPointCount
        && previewCache->linePointCount == options.linePointCount;
    const auto cachedLineForSeed =
        [&](std::size_t seedIndex) -> const MembraneCuttingInteractiveLineCacheEntry* {
        if (!cacheMatchesContext || seedIndex >= previewCache->lines.size()) {
            return nullptr;
        }
        const MembraneCuttingInteractiveLineCacheEntry& entry = previewCache->lines[seedIndex];
        if (!entry.valid
            || entry.linePointCount != options.linePointCount
            || !sameManualLineSeed(entry.seed, options.manualLines[seedIndex])
            || entry.line.polyline.size() < 2
            || entry.line.controlPoints.size() < 2) {
            return nullptr;
        }
        return &entry;
    };
    bool needsPreviewMesh = false;
    for (std::size_t seedIndex = 0;
         seedIndex < lightweightStartIndex && seedIndex < options.manualLines.size();
         ++seedIndex) {
        const MembraneCuttingManualLineSeed& seed = options.manualLines[seedIndex];
        if (seed.lineMode == MembraneCuttingLineMode::Geodesic
            && cachedLineForSeed(seedIndex) == nullptr) {
            needsPreviewMesh = true;
            break;
        }
    }

    MembraneMesh previewMesh;
    bool previewMeshReady = false;
    if (needsPreviewMesh
        && std::getenv("CGCS_DISABLE_MESH_PREVIEW") == nullptr
        && surface.sourceGrid && !surface.sourceGrid->empty()) {
        MembraneMeshBuildInput previewMeshInput;
        std::string previewMeshError;
        if (surface.sourceGrid->exportArrangementMesh(&previewMeshInput)) {
            previewMeshReady = previewMesh.build(std::move(previewMeshInput), &previewMeshError)
                               && previewMesh.hasUv();
        }
    }

    MembraneCuttingInteractivePreviewCache nextCache;
    if (previewCache != nullptr) {
        nextCache.sourceMembraneElementIds = source.elementIds;
        nextCache.directionAngle = options.directionAngle;
        nextCache.boundaryPointCount = options.boundaryPointCount;
        nextCache.linePointCount = options.linePointCount;
        nextCache.lines.resize(options.manualLines.size());
    }

    const auto updateLineLength = [](MembraneCuttingInteractiveLine* line) {
        line->length3d = 0.0;
        for (std::size_t k = 1; k < line->polyline.size(); ++k) {
            line->length3d += (line->polyline[k] - line->polyline[k - 1]).norm();
        }
    };
    const auto rememberControlPoints = [&pointById](const MembraneCuttingInteractiveLine& line) {
        for (const MembraneCuttingControlPoint& control : line.controlPoints) {
            pointById.emplace(control.id, ParamPoint{control.u, control.v});
        }
    };
    const auto populateCachedLine =
        [&](const MembraneCuttingInteractiveLineCacheEntry& entry,
            const MembraneCuttingManualLineSeed& seed,
            std::size_t seedIndex,
            int lineId,
            int* nextPointIdInOut,
            MembraneCuttingInteractiveLine* lineOut) {
        *lineOut = MembraneCuttingInteractiveLine{};
        lineOut->id = lineId;
        lineOut->startPointId = seed.startPointId;
        lineOut->endPointId = seed.endPointId;
        lineOut->seedIndex = static_cast<int>(seedIndex);
        lineOut->polyline = entry.line.polyline;
        if (!lineOut->polyline.empty()) {
            const auto startDisplayIt = boundaryDisplayPointById.find(seed.startPointId);
            if (startDisplayIt != boundaryDisplayPointById.end()) {
                lineOut->polyline.front() = startDisplayIt->second;
            }
            const auto endDisplayIt = boundaryDisplayPointById.find(seed.endPointId);
            if (endDisplayIt != boundaryDisplayPointById.end()) {
                lineOut->polyline.back() = endDisplayIt->second;
            }
        }
        lineOut->controlPoints.reserve(entry.line.controlPoints.size());
        int localPointIndex = 1;
        for (std::size_t idx = 0; idx < entry.line.controlPoints.size(); ++idx) {
            MembraneCuttingControlPoint control = entry.line.controlPoints[idx];
            control.id = (*nextPointIdInOut)++;
            control.label = QStringLiteral("L%1-%2")
                                .arg(lineId, 3, 10, QLatin1Char('0'))
                                .arg(localPointIndex++, 2, 10, QLatin1Char('0'));
            control.onBoundary = false;
            control.ownerLineId = lineId;
            if (idx == 0) {
                const auto startDisplayIt = boundaryDisplayPointById.find(seed.startPointId);
                if (startDisplayIt != boundaryDisplayPointById.end()) {
                    control.xyz = startDisplayIt->second;
                }
            } else if (idx + 1 == entry.line.controlPoints.size()) {
                const auto endDisplayIt = boundaryDisplayPointById.find(seed.endPointId);
                if (endDisplayIt != boundaryDisplayPointById.end()) {
                    control.xyz = endDisplayIt->second;
                }
            }
            lineOut->controlPoints.push_back(std::move(control));
        }
        updateLineLength(lineOut);
        rememberControlPoints(*lineOut);
    };

    // 端点可直接解析（uv 种子或边界点）的测地线先并行求出；端点挂在前面线上
    // 控制点（T 形分支按点 id）的线仍在下面的循环里顺序求，语义与原来一致。
    enum class PrecomputedCut : char { None, Ready, Failed };
    std::vector<PrecomputedCut> precomputedState(options.manualLines.size(), PrecomputedCut::None);
    std::vector<MeshCurve> precomputedCuts(options.manualLines.size());
    if (previewMeshReady) {
        std::vector<std::size_t> jobs;
        std::vector<std::pair<ParamPoint, ParamPoint>> jobEndpoints;
        for (std::size_t seedIndex = 0;
             seedIndex < lightweightStartIndex && seedIndex < options.manualLines.size();
             ++seedIndex) {
            const MembraneCuttingManualLineSeed& seed = options.manualLines[seedIndex];
            ParamPoint start;
            ParamPoint end;
            if (seed.lineMode == MembraneCuttingLineMode::Geodesic
                && cachedLineForSeed(seedIndex) == nullptr
                && resolveManualSeedEndpoints(pointById, seed, &start, &end)) {
                jobs.push_back(seedIndex);
                jobEndpoints.push_back({start, end});
            }
        }
        parallelFor(jobs.size(), [&](std::size_t job) {
            const std::size_t seedIndex = jobs[job];
            MeshCurve curve;
            const bool ok = surface.sourceGrid->geodesicPathMesh(jobEndpoints[job].first, jobEndpoints[job].second, &curve)
                            && curve.nodes.size() >= 2;
            precomputedState[seedIndex] = ok ? PrecomputedCut::Ready : PrecomputedCut::Failed;
            if (ok) {
                precomputedCuts[seedIndex] = std::move(curve);
            }
        });
    }

    int nextLineId = 1;
    for (std::size_t seedIndex = 0; seedIndex < options.manualLines.size(); ++seedIndex) {
        const MembraneCuttingManualLineSeed& seed = options.manualLines[seedIndex];
        ParamPoint seedStart;
        ParamPoint seedEnd;
        if (!resolveManualSeedEndpoints(pointById, seed, &seedStart, &seedEnd)) {
            continue;
        }

        const bool lightweightLine = seedIndex >= lightweightStartIndex;
        MeshCurve meshCut;
        bool usedMesh = false;
        if (!lightweightLine
            && cachedLineForSeed(seedIndex) == nullptr
            && seed.lineMode == MembraneCuttingLineMode::Geodesic && previewMeshReady) {
            if (precomputedState[seedIndex] == PrecomputedCut::Ready) {
                meshCut = std::move(precomputedCuts[seedIndex]);
                usedMesh = true;
            } else if (precomputedState[seedIndex] == PrecomputedCut::None
                       && surface.sourceGrid->geodesicPathMesh(seedStart, seedEnd, &meshCut)
                       && meshCut.nodes.size() >= 2) {
                usedMesh = true;
            }
        }

        MembraneCuttingInteractiveLine line;
        line.id = nextLineId++;
        line.startPointId = seed.startPointId;
        line.endPointId = seed.endPointId;
        line.seedIndex = static_cast<int>(seedIndex);
        const auto startDisplayIt = boundaryDisplayPointById.find(seed.startPointId);
        const auto endDisplayIt = boundaryDisplayPointById.find(seed.endPointId);

        if (!lightweightLine) {
            if (const MembraneCuttingInteractiveLineCacheEntry* cached =
                    cachedLineForSeed(seedIndex)) {
                populateCachedLine(*cached, seed, seedIndex, line.id, &nextPointId, &line);
                if (previewCache != nullptr && seedIndex < nextCache.lines.size()) {
                    nextCache.lines[seedIndex] = *cached;
                }
                previewOut->manualLines.push_back(std::move(line));
                continue;
            }
        }
        if (lightweightLine) {
            const int want = std::clamp(options.linePointCount, 2, 240);
            line.controlPoints.reserve(static_cast<std::size_t>(want));
            line.polyline.reserve(static_cast<std::size_t>(want));
            int localPointIndex = 1;
            for (int s = 0; s < want; ++s) {
                const double t = want <= 1
                                     ? 0.0
                                     : static_cast<double>(s) / static_cast<double>(want - 1);
                ParamPoint point;
                point.u = (1.0 - t) * seedStart.u + t * seedEnd.u;
                point.v = (1.0 - t) * seedStart.v + t * seedEnd.v;

                MembraneCuttingControlPoint control;
                control.id = nextPointId++;
                control.label = QStringLiteral("L%1-%2")
                                    .arg(line.id, 3, 10, QLatin1Char('0'))
                                    .arg(localPointIndex++, 2, 10, QLatin1Char('0'));
                control.onBoundary = false;
                control.ownerLineId = line.id;
                control.u = point.u;
                control.v = point.v;
                if (s == 0 && startDisplayIt != boundaryDisplayPointById.end()) {
                    control.xyz = startDisplayIt->second;
                } else if (s + 1 == want && endDisplayIt != boundaryDisplayPointById.end()) {
                    control.xyz = endDisplayIt->second;
                } else {
                    control.xyz = surface.point(point.u, point.v);
                }
                line.polyline.push_back(control.xyz);
                pointById.emplace(control.id, ParamPoint{control.u, control.v});
                line.controlPoints.push_back(std::move(control));
            }
            line.length3d = 0.0;
            for (std::size_t k = 1; k < line.polyline.size(); ++k) {
                line.length3d += (line.polyline[k] - line.polyline[k - 1]).norm();
            }
        } else if (usedMesh) {
            // 关键：割线落在与预览网格同一张「平三角形」面上（positionPl），而不是
            // PN 光滑面——预览的膜网格是按 subnode 平三角形画的，PN 会在曲率大处
            // （如竖直边界）鼓出离开网格，导致割线/边界交点看起来不在边界线上。
            const int nodeCount = static_cast<int>(meshCut.nodes.size());
            const auto nodeXyz = [&](int idx) {
                Vector3 xyz = previewMesh.positionPl(meshCut.nodes[static_cast<std::size_t>(idx)]);
                if (idx == 0 && startDisplayIt != boundaryDisplayPointById.end()) {
                    xyz = startDisplayIt->second;
                } else if (idx == nodeCount - 1 && endDisplayIt != boundaryDisplayPointById.end()) {
                    xyz = endDisplayIt->second;
                }
                return xyz;
            };
            // 展示折线：全部节点（每个网格边交点）。
            line.polyline.reserve(static_cast<std::size_t>(nodeCount));
            for (int k = 0; k < nodeCount; ++k) {
                line.polyline.push_back(nodeXyz(k));
            }
            line.length3d = 0.0;
            for (std::size_t k = 1; k < line.polyline.size(); ++k) {
                line.length3d += (line.polyline[k] - line.polyline[k - 1]).norm();
            }
            // 控制点（可选中/拖拽的点）：沿节点等步长稀疏取样，xyz 同样用 positionPl，
            // 确保拖拽点恰好落在展示折线上。
            const int want = std::clamp(options.linePointCount, 2, std::min(240, nodeCount));
            int lastIdx = -1;
            int localPointIndex = 1;
            for (int s = 0; s < want; ++s) {
                const int idx = want <= 1
                                    ? 0
                                    : static_cast<int>(std::llround(
                                          static_cast<double>(s) * (nodeCount - 1)
                                          / static_cast<double>(want - 1)));
                if (idx == lastIdx) {
                    continue;
                }
                lastIdx = idx;
                double u = 0.0;
                double v = 0.0;
                previewMesh.uvOf(meshCut.nodes[static_cast<std::size_t>(idx)], &u, &v);
                MembraneCuttingControlPoint control;
                control.id = nextPointId++;
                control.label = QStringLiteral("L%1-%2")
                                    .arg(line.id, 3, 10, QLatin1Char('0'))
                                    .arg(localPointIndex++, 2, 10, QLatin1Char('0'));
                control.onBoundary = false;
                control.ownerLineId = line.id;
                control.u = u;
                control.v = v;
                control.xyz = nodeXyz(idx);
                pointById.emplace(control.id, ParamPoint{u, v});
                line.controlPoints.push_back(std::move(control));
            }
        } else {
            ParamCurve curve = makeManualCutCurve(surface, seedStart, seedEnd, minV, maxV, seed.lineMode);
            curve = resampleCurveByCount(surface,
                                         std::move(curve.points),
                                         std::clamp(options.linePointCount, 2, 240));
            if (curve.points.size() < 2) {
                continue;
            }
            line.length3d = curveLength(surface, curve.points);
            line.controlPoints.reserve(curve.points.size());
            line.polyline.reserve(curve.points.size());
            int localPointIndex = 1;
            for (std::size_t pointIndex = 0; pointIndex < curve.points.size(); ++pointIndex) {
                const ParamPoint& point = curve.points[pointIndex];
                MembraneCuttingControlPoint control;
                control.id = nextPointId++;
                control.label = QStringLiteral("L%1-%2")
                                    .arg(line.id, 3, 10, QLatin1Char('0'))
                                    .arg(localPointIndex++, 2, 10, QLatin1Char('0'));
                control.onBoundary = false;
                control.ownerLineId = line.id;
                control.u = point.u;
                control.v = point.v;
                if (pointIndex == 0 && startDisplayIt != boundaryDisplayPointById.end()) {
                    control.xyz = startDisplayIt->second;
                } else if (pointIndex + 1 == curve.points.size()
                           && endDisplayIt != boundaryDisplayPointById.end()) {
                    control.xyz = endDisplayIt->second;
                } else {
                    control.xyz = surface.point(point.u, point.v);
                }
                line.polyline.push_back(control.xyz);
                pointById.emplace(control.id, ParamPoint{control.u, control.v});
                line.controlPoints.push_back(std::move(control));
            }
        }
        if (line.polyline.size() < 2) {
            continue;
        }
        if (previewCache != nullptr && !lightweightLine && seedIndex < nextCache.lines.size()) {
            MembraneCuttingInteractiveLineCacheEntry& entry = nextCache.lines[seedIndex];
            entry.valid = true;
            entry.seed = seed;
            entry.linePointCount = options.linePointCount;
            entry.line = line;
        }
        previewOut->manualLines.push_back(std::move(line));
    }

    if (previewCache != nullptr) {
        *previewCache = std::move(nextCache);
    }
    return true;
}

bool MembraneCuttingPatternService::materializeAutoCutLineSeeds(
    const GuiModel& guiModel,
    const std::vector<int>& membraneElementIds,
    const MembraneCuttingPatternOptions& options,
    std::vector<MembraneCuttingManualLineSeed>* seedsOut,
    QString* errorMessage) {
    if (seedsOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cut line seed output is null.");
        }
        return false;
    }
    seedsOut->clear();
    if (options.lineMode == MembraneCuttingLineMode::Custom) {
        return true;
    }

    SourceData source;
    if (!collectSource(guiModel, membraneElementIds, &source, errorMessage)) {
        return false;
    }
    FittedSurface surface = fitSurface(&source, options.directionAngle);
    const SourceBoundary sourceBoundary = extractBoundary(source);
    if (!surface.valid || sourceBoundary.points.size() < 3 || isClosedSurface(source)) {
        if (errorMessage != nullptr) {
            *errorMessage = surface.valid ? boundaryFailureMessage(source)
                                          : QStringLiteral("Failed to prepare the membrane surface for cut line generation.");
        }
        return false;
    }
    const double meanEdge = meanSourceEdgeLength(source);
    if (meanEdge > 0.0 && options.stripWidth < kMinStripWidthPerEdge * meanEdge) {
        if (errorMessage != nullptr) {
            *errorMessage = stripWidthTooNarrowMessage(options.stripWidth, meanEdge);
        }
        return false;
    }

    std::vector<double> offsets;
    std::vector<ParamCurve> rows;
    double targetSpacing = 0.0;
    // 这里只取每条割线的两个端点（种子），端点由 v=常数 与边界的交点决定，与
    // 线型无关；测地线的内部路径（精确 MMP，密网格下每条要秒级）在这里会被直接
    // 丢掉，所以按平面线型生成行，种子仍记录用户选的线型。
    MembraneCuttingPatternOptions endpointOptions = options;
    endpointOptions.lineMode = MembraneCuttingLineMode::Planar;
    makePanelDrafts(source, surface, sourceBoundary, endpointOptions, &offsets, &rows, &targetSpacing);

    // rows 首尾是边界弧，内部行才是真正的割线；物化成显式 uv 种子。
    for (std::size_t idx = 1; idx + 1 < rows.size(); ++idx) {
        const ParamCurve& row = rows[idx];
        if (row.points.size() < 2) {
            continue;
        }
        MembraneCuttingManualLineSeed seed;
        seed.lineMode = options.lineMode;
        seed.hasUv = true;
        seed.startU = row.points.front().u;
        seed.startV = row.points.front().v;
        seed.endU = row.points.back().u;
        seed.endV = row.points.back().v;
        seedsOut->push_back(seed);
    }
    return true;
}

bool MembraneCuttingPatternService::transformCutLineSeed(
    const GuiModel& guiModel,
    const std::vector<int>& membraneElementIds,
    const MembraneCuttingInteractiveOptions& interactiveOptions,
    int seedIndex,
    double offsetDistance,
    double rotateDegrees,
    MembraneCuttingManualLineSeed* seedOut,
    QString* errorMessage) {
    if (seedOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cut line seed output is null.");
        }
        return false;
    }
    if (seedIndex < 0
        || static_cast<std::size_t>(seedIndex) >= interactiveOptions.manualLines.size()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cut line index is out of range.");
        }
        return false;
    }

    SourceData source;
    if (!collectSource(guiModel, membraneElementIds, &source, errorMessage)) {
        return false;
    }
    FittedSurface surface = fitSurface(&source, interactiveOptions.directionAngle);
    SourceBoundaries sourceBoundaries = extractBoundaries(source);
    annotateSourceBoundariesStructuralEdges(guiModel, &sourceBoundaries);
    const SourceBoundary& sourceBoundary = sourceBoundaries.outer;
    const std::vector<ParamPoint>& boundary = sourceBoundary.points;
    if (!surface.valid || boundary.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to prepare the membrane surface for the cut line edit.");
        }
        return false;
    }

    double minU = 0.0;
    double maxU = 0.0;
    double minV = 0.0;
    double maxV = 0.0;
    uvBounds(boundary, &minU, &maxU, &minV, &maxV);

    // 按与种子解析一致的次序重建 pointById，使锚定在前序线上的点 id 种子也
    // 能解析出 uv 端点。
    const std::vector<MembraneCuttingControlPoint> boundaryControls =
        sampledBoundaryControls(surface, sourceBoundaries, interactiveOptions.boundaryPointCount, &source);
    std::unordered_map<int, ParamPoint> pointById;
    pointById.reserve(boundaryControls.size());
    for (const MembraneCuttingControlPoint& point : boundaryControls) {
        pointById.emplace(point.id, ParamPoint{point.u, point.v});
    }
    int nextPointId = static_cast<int>(boundaryControls.size()) + 1;

    ParamPoint start;
    ParamPoint end;
    bool resolved = false;
    for (std::size_t idx = 0; idx < interactiveOptions.manualLines.size(); ++idx) {
        const MembraneCuttingManualLineSeed& seed = interactiveOptions.manualLines[idx];
        ParamPoint seedStart;
        ParamPoint seedEnd;
        if (!resolveManualSeedEndpoints(pointById, seed, &seedStart, &seedEnd)) {
            if (idx == static_cast<std::size_t>(seedIndex)) {
                break;
            }
            continue;
        }
        if (idx == static_cast<std::size_t>(seedIndex)) {
            start = seedStart;
            end = seedEnd;
            resolved = true;
            break;
        }
        ParamCurve curve = makeManualCutCurve(surface, seedStart, seedEnd, minV, maxV, seed.lineMode);
        curve = resampleCurveByCount(surface,
                                     std::move(curve.points),
                                     std::clamp(interactiveOptions.linePointCount, 2, 240));
        for (const ParamPoint& point : curve.points) {
            pointById.emplace(nextPointId++, point);
        }
    }
    if (!resolved) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The selected cut line could not be resolved.");
        }
        return false;
    }

    double dirU = end.u - start.u;
    double dirV = end.v - start.v;
    const double dirLength = std::sqrt(dirU * dirU + dirV * dirV);
    if (!(dirLength > 1.0e-9)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The selected cut line is degenerate.");
        }
        return false;
    }

    // 先绕 uv 中点旋转，再沿旋转后的法向平移；最后把弦延伸裁剪回边界，
    // 保证编辑后的线仍横贯膜面（失败时保留变换后的端点）。
    const double midU = 0.5 * (start.u + end.u);
    const double midV = 0.5 * (start.v + end.v);
    if (std::abs(rotateDegrees) > 1.0e-12) {
        const double angle = rotateDegrees * kPi / 180.0;
        const double cosA = std::cos(angle);
        const double sinA = std::sin(angle);
        const auto rotate = [&](ParamPoint* point) {
            const double relU = point->u - midU;
            const double relV = point->v - midV;
            point->u = midU + cosA * relU - sinA * relV;
            point->v = midV + sinA * relU + cosA * relV;
        };
        rotate(&start);
        rotate(&end);
        dirU = end.u - start.u;
        dirV = end.v - start.v;
    }
    if (std::abs(offsetDistance) > 1.0e-12) {
        const double length = std::max(std::sqrt(dirU * dirU + dirV * dirV), 1.0e-12);
        const double normalU = -dirV / length;
        const double normalV = dirU / length;
        start.u += offsetDistance * normalU;
        start.v += offsetDistance * normalV;
        end.u += offsetDistance * normalU;
        end.v += offsetDistance * normalV;
    }
    clipChordToBoundary(boundary, &start, &end);

    MembraneCuttingManualLineSeed result;
    result.lineMode = interactiveOptions.manualLines[static_cast<std::size_t>(seedIndex)].lineMode;
    result.hasUv = true;
    result.startU = start.u;
    result.startV = start.v;
    result.endU = end.u;
    result.endV = end.v;
    *seedOut = result;
    return true;
}

bool MembraneCuttingPatternService::build(const GuiModel& guiModel,
                                          const std::vector<int>& membraneElementIds,
                                          const MembraneCuttingPatternOptions& options,
                                          MembraneCuttingPatternResult* resultOut,
                                          QString* errorMessage,
                                          MembraneCuttingProgressCallback progressCallback) {
    if (resultOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Membrane cutting result output is null.");
        }
        return false;
    }
    BuildStages stages;
    if (!buildCleanStages(guiModel,
                          membraneElementIds,
                          options,
                          nullptr,
                          &stages,
                          progressCallback,
                          errorMessage)) {
        return false;
    }
    *resultOut = stages.compensated;
    return true;
}

bool MembraneCuttingPatternService::buildInteractive(
    const GuiModel& guiModel,
    const std::vector<int>& membraneElementIds,
    const MembraneCuttingPatternOptions& patternOptions,
    const MembraneCuttingInteractiveOptions& interactiveOptions,
    MembraneCuttingPatternResult* resultOut,
    QString* errorMessage,
    MembraneCuttingProgressCallback progressCallback) {
    if (resultOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Membrane cutting result output is null.");
        }
        return false;
    }
    BuildStages stages;
    if (!buildCleanStages(guiModel,
                          membraneElementIds,
                          patternOptions,
                          &interactiveOptions,
                          &stages,
                          progressCallback,
                          errorMessage)) {
        return false;
    }
    *resultOut = stages.compensated;
    return true;
}

bool MembraneCuttingPatternService::buildDebugStep(
    const GuiModel& guiModel,
    const std::vector<int>& membraneElementIds,
    const MembraneCuttingPatternOptions& patternOptions,
    const MembraneCuttingInteractiveOptions* interactiveOptions,
    MembraneCuttingDebugStep step,
    MembraneCuttingDebugStepResult* resultOut,
    QString* errorMessage) {
    if (resultOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Membrane cutting debug step output is null.");
        }
        return false;
    }
    *resultOut = MembraneCuttingDebugStepResult{};
    resultOut->step = step;
    resultOut->title = debugStepTitle(step);

    BuildStages stages;

    if (!prepareDebugDraftStages(guiModel,
                                 membraneElementIds,
                                 patternOptions,
                                 interactiveOptions,
                                 &stages,
                                 errorMessage)) {
        return false;
    }

    stages.sharedBoundaryStats = SharedBoundarySamplingStats{};

    MembraneCuttingPatternResult meshResult =
        makeBaseResult(stages.source, stages.surface, patternOptions, stages.offsets);
    meshResult.stressEvaluationMode = QStringLiteral("debug_panel_meshing");
    meshResult.parameterNote =
        QStringLiteral("Debug step: panels inherit source mesh triangles split along cut lines; no flattening yet.");
    const std::unordered_map<int, SourceTriangle> sourceById = sourceTriangleLookup(stages.source);
    std::vector<std::vector<int>> outlineIndices;
    MembraneMesh::CutSnapDebug snapDebug;
    if (!buildInheritedSplitPanels(stages.surface, stages.rows, patternOptions.lineMode, sourceById,
                                   &meshResult.panels, &outlineIndices,
                                   MembraneCuttingProgressCallback{}, errorMessage, &snapDebug)) {
        return false;
    }
    meshResult.debugSnapMoves = std::move(snapDebug.moves);
    meshResult.debugSnapCrossings = std::move(snapDebug.crossings);
    int totalVertices = 0;
    int totalTriangles = 0;
    int totalFlipped = 0;
    int totalMeshingControlPoints = 0;
    for (const MembranePatternPanel& panel : meshResult.panels) {
        totalVertices += static_cast<int>(panel.vertices.size());
        totalTriangles += static_cast<int>(panel.triangles.size());
        totalFlipped += panel.flippedTriangleCount;
    }
    finalizeResultTotals(&meshResult);
    applySharedBoundaryStats(stages.sharedBoundaryStats, &meshResult);
    resultOut->previewResult = std::move(meshResult);
    resultOut->summary =
        QStringLiteral("%1\n"
                       "裁剪片：%2\n"
                       "网格节点：%3\n"
                       "三角形：%4\n"
                       "翻面三角形：%5\n"
                       "3D 面积：%6\n"
                       "参数域面积：%7\n"
                       "目标网格间距：%8 m\n"
                       "共用无向边：%9，共用方向边：%10，候选语义边：%11\n"
                       "说明：网格划分使用边缘同步重采样后的边界；这里只到参数域/拟合曲面网格，还没有 2D 展平和应力目标 LM。")
            .arg(resultOut->title)
            .arg(resultOut->previewResult.panels.size())
            .arg(totalVertices)
            .arg(totalTriangles)
            .arg(totalFlipped)
            .arg(resultOut->previewResult.totalArea3d, 0, 'f', 6)
            .arg(resultOut->previewResult.totalArea2d, 0, 'f', 6)
            .arg(stages.targetSpacing, 0, 'f', 6)
            .arg(totalMeshingControlPoints)
            .arg(resultOut->previewResult.sharedBoundaryUndirectedEdges)
            .arg(resultOut->previewResult.sharedBoundaryDirectedEdges)
            .arg(resultOut->previewResult.sharedBoundaryTotalEdges);
    resultOut->summary =
        QStringLiteral("%1\n"
                       "裁剪片：%2\n"
                       "网格节点：%3\n"
                       "三角形：%4\n"
                       "翻面三角形：%5\n"
                       "3D 面积：%6\n"
                       "参数域面积：%7\n"
                       "目标网格间距：%8 m\n"
                       "网格划分控制点：%9\n"
                       "共享无向边：%10，共享方向边：%11，候选语义边：%12\n"
                       "说明：红点是每片膜实际送进网格器的同步重采样边界控制点；这些点只用于网格预览显示，不参与三角形和面积统计。")
            .arg(resultOut->title)
            .arg(resultOut->previewResult.panels.size())
            .arg(totalVertices)
            .arg(totalTriangles)
            .arg(totalFlipped)
            .arg(resultOut->previewResult.totalArea3d, 0, 'f', 6)
            .arg(resultOut->previewResult.totalArea2d, 0, 'f', 6)
            .arg(stages.targetSpacing, 0, 'f', 6)
            .arg(totalMeshingControlPoints)
            .arg(resultOut->previewResult.sharedBoundaryUndirectedEdges)
            .arg(resultOut->previewResult.sharedBoundaryDirectedEdges)
            .arg(resultOut->previewResult.sharedBoundaryTotalEdges);
    return true;
}

bool MembraneCuttingPatternService::buildCutBackDraftModel(
    const GuiModel& guiModel,
    const std::vector<int>& membraneElementIds,
    const MembraneCuttingPatternResult& cuttingResult,
    GuiModel* draftModelOut,
    MembraneCuttingCutBackModelSummary* summaryOut,
    QString* errorMessage,
    MembraneCuttingProgressCallback progressCallback) {
    reportProgress(progressCallback, QStringLiteral("\u751f\u6210\u88c1\u526a\u56de\u4ee3\u6a21\u578b"));
    SourceData source;
    const std::vector<int>& sourceIds =
        cuttingResult.sourceMembraneElementIds.empty()
            ? membraneElementIds
            : cuttingResult.sourceMembraneElementIds;
    if (!collectSource(guiModel, sourceIds, &source, errorMessage)) {
        return false;
    }
    return assembleCutBackDraftModelFromResult(guiModel,
                                               membraneElementIds,
                                               source,
                                               cuttingResult,
                                               draftModelOut,
                                               summaryOut,
                                               errorMessage,
                                               progressCallback);
}

bool MembraneCuttingPatternService::exportCsv(const MembraneCuttingPatternResult& result,
                                              const QString& filePath,
                                              QString* errorMessage) {
    QFile file(filePath);
    QDir().mkpath(QFileInfo(filePath).absolutePath());
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to open CSV export file.");
        }
        return false;
    }
    QTextStream stream(&file);
    std::map<QString, int> qualityCounts;
    for (const MembranePatternPanel& panel : result.panels) {
        ++qualityCounts[panelQualityStatusOrDefault(panel)];
    }
    stream << "metadata,key,value\n"
           << "metadata,stress_evaluation_mode," << csvQuote(result.stressEvaluationMode) << '\n'
           << "metadata,shared_boundary_total_edges," << result.sharedBoundaryTotalEdges << '\n'
           << "metadata,shared_boundary_directed_edges," << result.sharedBoundaryDirectedEdges << '\n'
           << "metadata,shared_boundary_undirected_edges," << result.sharedBoundaryUndirectedEdges << "\n\n";
    for (const auto& [status, count] : qualityCounts) {
        stream << "metadata,quality_" << status << ',' << count << '\n';
    }
    for (const QString& warning : result.warnings) {
        stream << "metadata,warning," << csvQuote(warning) << '\n';
    }
    stream << '\n';
    // loop: 0 = 外轮廓，1.. = 开孔内轮廓。
    stream << "panel,index,x,y,u,v,z,loop\n";
    const auto writeLoop = [&stream](const MembranePatternPanel& panel,
                                     const std::vector<MembranePatternVertex>& loop,
                                     std::size_t loopIndex) {
        for (std::size_t idx = 0; idx < loop.size(); ++idx) {
            const MembranePatternVertex& vertex = loop[idx];
            stream << csvQuote(panel.name) << ','
                   << idx << ','
                   << vertex.x << ','
                   << vertex.y << ','
                   << vertex.u << ','
                   << vertex.v << ','
                   << vertex.xyz.z() << ','
                   << loopIndex << '\n';
        }
    };
    for (const MembranePatternPanel& panel : result.panels) {
        writeLoop(panel, panel.outline, 0);
        for (std::size_t hole = 0; hole < panel.holes.size(); ++hole) {
            writeLoop(panel, panel.holes[hole], hole + 1);
        }
    }
    stream << "\nsummary,panel,area3d,area2d,areaRatio,targetArea2d,areaError,edgeErrorRms,"
              "edgeErrorMax,stressErrorRms,stressErrorMax,stressMin,stressMax,"
              "stressCloudMinPa,stressCloudMaxPa,stressCloudMinMPa,stressCloudMaxMPa,flipped,"
              "qualityScore,qualityStatus,qualityNote\n";
    for (const MembranePatternPanel& panel : result.panels) {
        stream << "summary,"
               << csvQuote(panel.name) << ','
               << panel.area3d << ','
               << panel.area2d << ','
               << panel.areaRatio << ','
               << panel.targetArea2d << ','
               << panel.areaError << ','
               << panel.edgeErrorRms << ','
               << panel.edgeErrorMax << ','
               << panel.stressErrorRms << ','
               << panel.stressErrorMax << ','
               << panel.stressMin << ','
               << panel.stressMax << ','
               << panel.stressCloudMin << ','
               << panel.stressCloudMax << ','
               << panel.stressCloudMin * 1.0e-6 << ','
               << panel.stressCloudMax * 1.0e-6 << ','
               << panel.flippedTriangleCount << ','
               << panel.qualityScore << ','
               << csvQuote(panelQualityStatusOrDefault(panel)) << ','
               << csvQuote(panel.qualityNote) << '\n';
    }
    return true;
}

} // namespace gt::model
