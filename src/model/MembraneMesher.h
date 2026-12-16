#pragma once

#include <QString>

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace gt::model {

struct MembraneMesherPoint2 {
    double x = 0.0;
    double y = 0.0;
};

struct MembraneMesherInput {
    std::vector<MembraneMesherPoint2> boundary;
    std::vector<MembraneMesherPoint2> interiorHints;
    std::vector<std::string> parametricSurfaceExpressions;
    double targetSpacing = 1.0;
};

struct MembraneMesherOutput {
    std::vector<MembraneMesherPoint2> vertices;
    std::vector<bool> boundaryVertexMask;
    std::vector<std::array<int, 2>> boundaryEdges;
    std::vector<std::array<int, 3>> triangles;
    // 与 input.boundary 一一对应的网格顶点下标（gmsh 几何点→节点按构造对应，
    // 无需坐标容差匹配）。条目 -1 或整组为空表示该网格器不提供，调用方退回
    // 最近邻匹配。
    std::vector<int> boundaryPointVertexIndices;
    // Name of the mesh generator used for diagnostics.
    QString mesherName;
};

class IMembraneMesher {
public:
    virtual ~IMembraneMesher() = default;

    virtual bool build(const MembraneMesherInput& input,
                       MembraneMesherOutput* output,
                       QString* errorMessage = nullptr) = 0;
};

std::unique_ptr<IMembraneMesher> createTQMeshMembraneMesher();
std::unique_ptr<IMembraneMesher> createGmshMembraneMesher();
std::unique_ptr<IMembraneMesher> createDefaultMembraneMesher();

} // namespace gt::model
