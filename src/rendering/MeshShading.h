#pragma once

#include <QVector3D>
#include <array>
#include <cmath>
#include <vector>

namespace gt::rendering {

// 单位化（零向量、非有限值返回零向量）。QVector3D::normalized() 在长度 ≤ 1e-5 时直接返回零向量，
// 米制模型里厘米级小零件的三角形叉积常在这个量级，零法向进着色器 normalize 成 NaN，整块画成黑色。
inline QVector3D unitVector(const QVector3D& v) {
    const double x = v.x();
    const double y = v.y();
    const double z = v.z();
    const double length = std::sqrt(x * x + y * y + z * z);
    if (!(length > 0.0) || !std::isfinite(length)) {
        return QVector3D();
    }
    return QVector3D(static_cast<float>(x / length), static_cast<float>(y / length), static_cast<float>(z / length));
}

// 三角网格实体的显示法向与棱线（建模预览与主绘图区共用）。
// faceGroups 为空或与 faces 等长，记录每个三角形所属的 B-rep 面：
//  - 同一面内的相邻三角形总是平滑过渡（曲面上看不到三角形）；
//  - 不同面之间只在相邻三角形法向夹角小于 groupCreaseAngleDeg 时平滑（相切过渡），棱线照画；
//  - 没有分组时（STL、形状库、旧项目）按 creaseAngleDeg 判断折边，绕序不一致也能处理。
struct MeshShadingOptions {
    double creaseAngleDeg = 35.0;
    double groupCreaseAngleDeg = 15.0;
};

// 只取决于网格拓扑与形状、刚体运动下不变的平滑结构，可跨动画帧复用。
struct MeshSmoothing {
    // faces.size()*3 个角点：所属平滑组（-1 为退化三角形）、相对组的朝向（±1）与内角权重。
    std::vector<int> cornerGroup;
    std::vector<signed char> cornerSign;
    std::vector<float> cornerWeight;
    int groupCount = 0;
    // 棱线：分组边界、开口边、非流形边与折边；顶点下标指向输入 vertices（重合顶点取第一个）。
    std::vector<std::array<int, 2>> edges;
    // 其余（两侧平滑相连）的边与两侧三角形；faceB 取反（~faceB）表示两侧绕序相反。选中高亮时从中挑轮廓线。
    struct SmoothEdge {
        int a = 0;
        int b = 0;
        int faceA = 0;
        int faceB = 0;
    };
    std::vector<SmoothEdge> smoothEdges;
};

MeshSmoothing buildMeshSmoothing(const std::vector<QVector3D>& vertices,
                                 const std::vector<std::array<int, 3>>& faces,
                                 const std::vector<int>& faceGroups = {},
                                 const MeshShadingOptions& options = {});

// 按当前顶点坐标求与 faces 一一对应的三个角点法向（单位向量，与该三角形绕序同侧）。
std::vector<std::array<QVector3D, 3>> evaluateCornerNormals(const MeshSmoothing& smoothing,
                                                            const std::vector<QVector3D>& vertices,
                                                            const std::vector<std::array<int, 3>>& faces);

// 平行投影下沿 viewDirection（指向场景内）看去的轮廓线：两侧三角形一个朝前、一个朝后的平滑边。
// 棱线（smoothing.edges）不在其中——它们本来就画；球面这类没有棱的实体靠它画出外轮廓。
std::vector<std::array<int, 2>> silhouetteEdges(const MeshSmoothing& smoothing,
                                                const std::vector<QVector3D>& vertices,
                                                const std::vector<std::array<int, 3>>& faces,
                                                const QVector3D& viewDirection);

struct MeshShading {
    std::vector<std::array<QVector3D, 3>> cornerNormals;
    std::vector<std::array<int, 2>> edges;
};

MeshShading computeMeshShading(const std::vector<QVector3D>& vertices,
                               const std::vector<std::array<int, 3>>& faces,
                               const std::vector<int>& faceGroups = {},
                               const MeshShadingOptions& options = {});

} // namespace gt::rendering
