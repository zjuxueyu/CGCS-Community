#pragma once

#include "modelling/SolidModelingKernel.h"

namespace gt::modelling::solid {

// 将单个封闭的三角网格恢复为可编辑的多面体。顶点使用模型坐标，面索引从 0 开始。
Result solidFromMesh(const std::vector<QVector3D>& vertices,
                     const std::vector<std::array<int, 3>>& faces);

// 同一几何对象只做了位置、镜像或等比缩放变换时，返回从 from 到 to 的行优先 3×4 矩阵。
// 改变拓扑或从文件重新读入会建立新的参考系。
bool placementChange(const Shape& from, const Shape& to, std::array<double, 12>* affine);

} // namespace gt::modelling::solid
