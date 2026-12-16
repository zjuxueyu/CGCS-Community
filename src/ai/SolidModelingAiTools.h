#pragma once

#include "ai/AiToolRegistry.h"

#include <QHash>
#include <QString>

namespace gt::geometry {
class GeometryWorkbench;
}

// 三维建模 AI 的工具：只修改几何模块的工作区；结构模型只读（solid.read_structure），不能修改。
namespace gt::ai {

// solid.run（批量执行建模命令）、solid.list_objects、solid.read_structure、solid.select、solid.undo、
// solid.redo、solid.view。
void registerSolidModelingTools(ToolRegistry& registry, gt::geometry::GeometryWorkbench* dialog);
// 每轮请求末尾附带的工作区现状（对象、尺寸、选择）与结构模型摘要。
QString solidWorkspaceContext(const gt::geometry::GeometryWorkbench& dialog, int maxObjects = 80);
// 系统提示中的命令参考，由几何模块的命令表生成（与交互命令保持一致）。
QString solidCommandReference();
// 命令 key → 名称（cylinder → 圆柱），进度显示用。
QHash<QString, QString> solidCommandTitles();

} // namespace gt::ai
