#pragma once

#include <QString>
#include <QVector3D>
#include <array>
#include <vector>

#include "model/GuiModel.h"

namespace gt::modelling {

// 网格实体：闭合三角网格（法向朝外）+ 子节点候选点。形状库扩充形体与三维实体建模的结果
// 都以这种形式交给 GuiModel::addMeshSolidNode。
struct MeshSolidAnchor {
    QString name;
    QVector3D point = QVector3D(0.0f, 0.0f, 0.0f);
    bool active = true;
};

struct MeshSolid {
    QString kind;
    std::vector<QVector3D> vertices;
    std::vector<std::array<int, 3>> faces;
    std::vector<MeshSolidAnchor> anchors;

    bool isValid() const noexcept { return vertices.size() >= 3 && !faces.empty() && !anchors.empty(); }
};

// —— 形状库（以 Z 轴为形体轴，定位点见各函数说明）——
// 圆环体：center 为环心；majorRadius 为环心到管截面中心的距离，minorRadius 为管半径。
MeshSolid buildTorus(const QVector3D& center,
                     double majorRadius,
                     double minorRadius,
                     int majorSegments,
                     int minorSegments);
// 圆管（空心圆柱）：baseCenter 为底面中心；innerRadius<=0 时退化为实心圆柱。
MeshSolid buildTube(const QVector3D& baseCenter,
                    double outerRadius,
                    double innerRadius,
                    double height,
                    int segments);
// 楔体（AutoCAD WEDGE）：底面 length×width，-X 端竖直面高 height，向 +X 端斜降到底面。
MeshSolid buildWedge(const QVector3D& baseCenter, double length, double width, double height);
MeshSolid buildEllipsoid(const QVector3D& center,
                         double semiAxisX,
                         double semiAxisY,
                         double semiAxisZ,
                         int latitudeSegments,
                         int longitudeSegments);
// 半球：baseCenter 为平底面中心，球面朝 +Z。
MeshSolid buildHemisphere(const QVector3D& baseCenter, double radius, int latitudeSegments, int longitudeSegments);
// 胶囊体：bottomPole 为下端顶点；两端半球（每个半球 hemisphereSegments 个纬向分段）夹一段圆柱。
MeshSolid buildCapsule(const QVector3D& bottomPole,
                       double radius,
                       double cylinderLength,
                       int hemisphereSegments,
                       int longitudeSegments);
// 正多面体：faceCount 取 4/6/8/12/20（其他值取最接近者），顶点在外接球上。
MeshSolid buildRegularPolyhedron(const QVector3D& center, int faceCount, double circumradius);

// 创建节点对话框的形状库类型（torus/tube/wedge/ellipsoid/hemisphere/capsule/polyhedron）。
bool isLibraryShapeKey(const QString& typeKey);
// 按创建节点对话框的参数表生成形体；参数 0..2 为定位点坐标，由 anchor 覆盖。
bool buildLibraryShape(const QString& typeKey,
                       const std::vector<double>& parameters,
                       const QVector3D& anchor,
                       MeshSolid* solidOut,
                       QString* errorMessage = nullptr);

// 统一面片朝向：有符号体积为负时整体翻转。
void orientFacesOutward(MeshSolid& solid);
std::vector<gt::model::Subnode> anchorsAsSubnodes(const MeshSolid& solid);

} // namespace gt::modelling
