#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"

namespace gt::templates {

// 通用几何构造工具的返回结果。
//
// GeometryKitService 提供一组"参数化图元 + 网格划分 + 单元角色映射 + 节点焊接"的
// 能力：AI 只需给出紧凑的图元描述（形状 + 尺寸 + 网格密度 + 变换 + 单元类型），
// C++ 端负责生成全部节点/子节点和索/杆/梁/膜单元。多个图元共享同一个全局节点集，
// 落在公差范围内的重合顶点自动焊接成同一个节点，从而可以拼装组合结构。
struct GeometryKitResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> membraneElementIds;
    std::vector<int> lineElementIds;
    std::vector<int> beamElementIds;
};

// 依据 JSON 描述构建几何。parameters 结构见 docs/ai/tool_contracts/geometry_kit.md。
// 顶层字段：name（可选前缀）、mergeTolerance（可选，缺省按包围盒自动推断）、
// primitives（图元数组，必填）。
GeometryKitResult buildGeometry(gt::model::GuiModel& model, const QJsonObject& parameters);

} // namespace gt::templates
