#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "math/LinearAlgebra.h"

namespace gt::model {

using gt::math::Vector3;

// ---------------------------------------------------------------------------
// 网格曲线网络（mesh arrangement）的纯几何核心。
//
// 设计动机：膜裁剪原本把测地线/平面割线/边界都拍扁到拟合面 uv 平面里求交，
// 再用 lift(u,v) 升回 3D，曲率大处误差显著（见 plan）。本模块改为：所有曲线都
// 表达成「真实三角网格上的点序列」——交点用三角形重心坐标 / 边参数表示——并由
// intersectCurves 统一在「每个三角形自身的平面」里做 2D 相交，从根上消除 uv
// 往返误差。求交基准面是 PL（分片线性，平三角形）网格，与 Kirsanov MMP 同一张
// 面，水密可精确求交；PN 光滑只用于最终 lift（positionPn）。
// ---------------------------------------------------------------------------

// 网格上一点：顶点 / 边上 / 面内重心。边点用规范无向边 (v0<v1) + 参数 t 表示，
// 保证同一条边从两个相邻面看到的同一点完全一致（去重的基础）。
struct MeshSurfacePoint {
    enum class Kind { Vertex, Edge, Face };
    Kind kind = Kind::Face;
    int vertex = -1;                      // Kind::Vertex：全局顶点 id
    int edgeV0 = -1;                      // Kind::Edge：规范 v0 < v1
    int edgeV1 = -1;
    double edgeT = 0.0;                   // Kind::Edge：沿 v0->v1 的参数 [0,1]
    int face = -1;                        // Kind::Face：面 id
    std::array<double, 3> bary = {0.0, 0.0, 0.0}; // Kind::Face：该面内重心
};

// 网格上一条曲线：相邻 node 必共面，段 i 落在 node[i]、node[i+1] 的公共面内。
// 内部 node 多为 Edge（穿过网格边），端点可为 Face/Vertex/Edge。
struct MeshCurve {
    std::vector<MeshSurfacePoint> nodes;
    // 端点意图（由上游显式给定，不靠几何猜）：true=膜边界端点（吸到最近边界顶点）；
    // false=终止在另一条裁剪线上（T 形分支，吸到宿主线上交点，不延伸到边界）。默认
    // 两端都在边界（整条横贯割线、自动 strip）。用显式意图避免球形/近闭合膜上「到对
    // 侧边界 3D 距离很近」导致的误判。
    bool startOnBoundary = true;
    bool endOnBoundary = true;
    // 已沿网格共边的有序 Vertex 链，可首尾闭合。直接作为缝边并保持原节点位置。
    bool exactEdgePath = false;
};

// 建网格的输入。faces 用 vertices 的下标；PN 数组可留空（空则 positionPn 退回
// 线性）。顶点采用「焊接后」的全局编号，与测地网格一致，便于 SurfacePoint 直接
// 转 MeshSurfacePoint。
struct MembraneMeshBuildInput {
    std::vector<Vector3> vertices;
    std::vector<std::array<int, 3>> faces;
    // 逐顶点拟合面参数坐标 (u,v)；可为空。非空时 MembraneMesh::uvOf 可把任意
    // MeshSurfacePoint 按三角形角点 uv 的重心组合精确换回 uv（仅在单个三角形内
    // 插值，无 uv 平面往返误差），供下游 uv 接口使用。
    std::vector<std::array<double, 2>> vertexUv;
    // 逐顶点原 subnode id、逐面原膜单元 id（继承网格回代/材料用）；可为空。
    std::vector<int> vertexSubnode;
    std::vector<int> faceSourceElementId;
    // PN 光滑数据（逐面、逐角/逐边），与 evaluatePnTriangle 同义；可为空。
    std::vector<std::array<Vector3, 3>> faceCornerNormals;
    std::vector<std::array<bool, 3>> faceCreaseEdge;
    std::vector<std::array<bool, 3>> faceCurvedEdge;
    std::vector<std::array<std::array<Vector3, 2>, 3>> faceCurveControl;
};

// 一处曲线交点：交点本身 + 沿两曲线的参数（整数 = node 序号，小数 = 段内比例），
// 供排序与切分。
struct CurveCrossing {
    MeshSurfacePoint at;
    double paramA = 0.0;
    double paramB = 0.0;
};

// 切分得到的一个面片子网格（继承原网格三角形；沿裁剪线的边路径分区，拓扑不变）。
struct CutPanelMesh {
    std::vector<Vector3> vertices;                // 3D 节点（原网格节点，限幅吸附后位置）
    std::vector<std::array<double, 2>> vertexUv;  // 对应 uv（无 uv 数据时全 0）
    std::vector<int> vertexSubnode;               // 对应原 subnode id（回代缝合用，无则 0）
    std::vector<std::array<int, 3>> triangles;    // 区内原三角形（vertices 局部下标）
    std::vector<int> sourceFace;                  // 每个三角形来自的原网格面 id
    std::vector<int> sourceElementId;             // 每个三角形的原膜单元 id（材料）
    // 面片边界边（局部下标）。seam=true 为裁剪缝（与相邻片共享，seamKey 一致）；
    // false 为原膜边界。seamKey 用全局切分网格的规范端点对，保证相邻片缝键相同。
    struct BoundaryEdge {
        int a = -1;
        int b = -1;
        bool seam = false;
        std::uint64_t seamKey = 0;
    };
    std::vector<BoundaryEdge> boundaryEdges;
};

// PN 三角形求值（Vlachos PN-triangle），语义与 MembraneCuttingPatternService.cpp
// 的 evaluatePnTriangle 一致。Stage 1 在本模块独立保留一份；Stage 2/3 统一后再
// 合并去重。
Vector3 evaluatePnTriangle(const std::array<Vector3, 3>& p,
                           const std::array<Vector3, 3>& n,
                           const std::array<bool, 3>& creaseEdge,
                           const std::array<bool, 3>& curvedEdge,
                           const std::array<std::array<Vector3, 2>, 3>& curveControl,
                           const std::array<double, 3>& w);

class MembraneMesh {
public:
    // 接管 input（move）。失败（空、下标越界）返回 false 并写 error。
    bool build(MembraneMeshBuildInput input, std::string* error = nullptr);

    bool empty() const { return faces_.empty(); }
    int faceCount() const { return static_cast<int>(faces_.size()); }
    int vertexCount() const { return static_cast<int>(vertices_.size()); }
    double scale() const { return scale_; }
    double totalArea3d() const; // 所有三角形 3D 面积之和

    const std::array<int, 3>& faceVertices(int face) const { return faces_[static_cast<std::size_t>(face)]; }
    const Vector3& vertexPosition(int v) const { return vertices_[static_cast<std::size_t>(v)]; }
    int vertexSubnodeId(int v) const {
        return v >= 0 && v < static_cast<int>(vertexSubnode_.size()) ? vertexSubnode_[static_cast<std::size_t>(v)] : 0;
    }
    int faceSourceElementId(int face) const {
        return face >= 0 && face < static_cast<int>(faceSourceElementId_.size())
                   ? faceSourceElementId_[static_cast<std::size_t>(face)]
                   : 0;
    }

    // 求 3D 位置：PL = 平三角形线性；PN = 光滑（无 PN 数据时等于 PL）。
    Vector3 positionPl(const MeshSurfacePoint& point) const;
    Vector3 positionPn(const MeshSurfacePoint& point) const;

    // 按三角形角点 uv 的重心组合换回拟合面参数 (u,v)。无 uv 数据返回 false。
    bool hasUv() const { return hasUv_; }
    bool uvOf(const MeshSurfacePoint& point, double* u, double* v) const;

    // 把任意 MeshSurfacePoint 表达成指定 face 上的重心；点不在该面返回 false。
    bool baryOnFace(const MeshSurfacePoint& point, int face, std::array<double, 3>* out) const;

    // 规范化：把「面 + 重心」按落在边/顶点上的情况收敛成 Edge/Vertex 表示。
    MeshSurfacePoint canonicalize(int face, const std::array<double, 3>& bary) const;

    // 统一求交：返回 A、B 的所有交点（共享边上的重复点已按 3D 距离去重），按
    // paramA 升序。割线×网格边的交点即各曲线自身的 Edge node，无需在此求。
    std::vector<CurveCrossing> intersectCurves(const MeshCurve& a, const MeshCurve& b) const;

    // 3D 平面 × 网格：行进求所有边交点并串成折线，返回最长一条连通链（割线/等距
    // 线用）。allChains 非空时同时输出全部链。
    MeshCurve curveFromPlane(const Vector3& planePoint,
                             const Vector3& planeNormal,
                             std::vector<MeshCurve>* allChains = nullptr) const;

    // 沿网格边把有序顶点对串成边界曲线（每个顶点一个 Vertex node）。
    MeshCurve curveFromBoundaryEdges(const std::vector<std::pair<int, int>>& orderedVertexPairs) const;

    // 曲线各节点的累计 3D 弧长（按 PL 位置）。
    std::vector<double> curveNodeArcLengths(const MeshCurve& curve) const;

    // 从一条平面交线截取两点间的子链。端点投影到交线上，保留原有网格交点。
    MeshCurve trimCurveToEndpoints(const MeshCurve& curve,
                                   const Vector3& start, const Vector3& end) const;

    // 沿曲线按 3D 弧长重采样：返回 (弧长, 网格点)，含端点、转角(>cornerAngleRad，
    // <=0 关闭)与约每 spacing 一个样点；所有样点都落在真实网格上（段内 Face 点 /
    // 边 / 顶点），uvOf/positionPl 精确不离面。用于把稠密网格折线降密又不引入 uv
    // 往返误差。
    std::vector<std::pair<double, MeshSurfacePoint>> resampleCurveByArcLength(
        const MeshCurve& curve, double spacing, double cornerAngleRad) const;

    // 切分吸附的可视化调试数据：每个缝节点「原网格位置→吸附目标」一对，外加交叉点。
    struct CutSnapDebug {
        std::vector<std::array<Vector3, 2>> moves; // {原路边网格点, 拽到裁剪线上的目标点}
        std::vector<Vector3> crossings;            // 交叉点 X（高亮）
    };

    // 沿裁剪线（测地线）把网格按「边路径+限幅吸附」切成若干面片子网格（拓扑不变，
    // 继承原三角形）。cutCurves 端点应在网格边界附近。snapFraction 限制节点吸附位移
    // （占最小邻边长比例，0 关闭吸附）。失败/无缝返回空。
    std::vector<CutPanelMesh> cutMeshAlongCurves(const std::vector<MeshCurve>& cutCurves,
                                                 double snapFraction = 0.45,
                                                 CutSnapDebug* debugOut = nullptr,
                                                 const std::set<int>& lockedSubnodes = {}) const;

    // 提取网格边界环（仅一个邻接面的边）。每个环是有序顶点序列（不重复首尾）。
    std::vector<std::vector<int>> boundaryLoops() const;

    // 把一个边界环（有序顶点，不重复首尾）建成闭合 MeshCurve（末节点回到首顶点）。
    MeshCurve closedBoundaryCurve(const std::vector<int>& loop) const;

private:
    using EdgeKey = std::pair<int, int>; // 规范 v0 < v1

    static EdgeKey edgeKey(int a, int b) { return a < b ? EdgeKey{a, b} : EdgeKey{b, a}; }
    int localIndexOf(int face, int vertex) const;
    // 该面内 3 顶点的等距 2D 嵌入（保长，A 在原点）。
    void faceLocalFrame(int face, std::array<std::array<double, 2>, 3>* uv2d) const;
    std::array<double, 2> baryToLocal2d(const std::array<std::array<double, 2>, 3>& uv2d,
                                        const std::array<double, 3>& bary) const;
    // 收集一条曲线在各面内的直线段（face -> {baryStart, baryEnd, paramStart, paramEnd}）。
    struct InFaceSegment {
        int face = -1;
        std::array<double, 3> baryStart = {0, 0, 0};
        std::array<double, 3> baryEnd = {0, 0, 0};
        double paramStart = 0.0;
        double paramEnd = 0.0;
    };
    std::vector<InFaceSegment> curveInFaceSegments(const MeshCurve& curve) const;
    std::vector<int> facesOfPoint(const MeshSurfacePoint& point) const;
    // 曲线在弧长 s 处的网格点（落在对应段所在面内）。
    MeshSurfacePoint pointAtArcLength(const MeshCurve& curve,
                                      const std::vector<double>& cumulative,
                                      double s) const;

    std::vector<Vector3> vertices_;
    std::vector<std::array<double, 2>> vertexUv_;
    std::vector<int> vertexSubnode_;
    bool hasUv_ = false;
    std::vector<std::array<int, 3>> faces_;
    std::vector<int> faceSourceElementId_;
    std::vector<std::array<Vector3, 3>> faceCornerNormals_;
    std::vector<std::array<bool, 3>> faceCreaseEdge_;
    std::vector<std::array<bool, 3>> faceCurvedEdge_;
    std::vector<std::array<std::array<Vector3, 2>, 3>> faceCurveControl_;
    bool hasPn_ = false;
    std::map<EdgeKey, std::vector<int>> edgeFaces_;     // 边 -> 邻接面
    std::vector<std::vector<int>> vertexFaces_;          // 顶点 -> 邻接面
    double scale_ = 1.0;                                 // 包围盒尺度，用于容差
};

// CLI 自测入口（--selftest-mesh-arrangement）。全部解析/一致性用例通过返回 0。
int runMeshArrangementSelfTest();

} // namespace gt::model
