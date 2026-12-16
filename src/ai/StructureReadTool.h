#pragma once

#include "ai/AiToolRegistry.h"

#include <QJsonObject>
#include <QSet>
#include <QString>

namespace gt::model {
class GuiModel;
}

// 几何区建模 AI 读取结构模型（只读）：节点与索、杆、梁、膜单元的坐标、长度、方向与截面尺寸，
// 供“沿这根梁做个套筒”“在索端做锚头”之类依附构件的建模使用。不提供任何修改结构模型的途径。
namespace gt::ai {

// 结构模型的只读视图（由主窗口提供）：模型本身与结构页签中的当前选择。
struct StructureView {
    const gt::model::GuiModel* model = nullptr;
    QSet<int> selectedSubnodeIds;
    QSet<int> selectedLineElementIds;
    QSet<int> selectedBeamElementIds;
};

// solid.read_structure 的参数 schema 与说明。
QJsonObject structureReadSchema();
QString structureReadDescription();
// 按 items / types / names / ids / selected / near / box 筛选，返回节点与单元（单位 m）。
ToolResult readStructure(const StructureView& view, const QJsonObject& parameters);
// 每轮请求末尾附带的一两行结构模型摘要（数量、范围、结构页签中已选的对象）。
QString structureContextSummary(const StructureView& view);

} // namespace gt::ai
