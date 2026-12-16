# Structural Optimization Workflow

工程结构优化（`structure.optimize`）将节点形状变量与 type1 线单元预应力分组联合优化。用户要求预应力/索力/形状/几何/矢高/节点高度优化时均用本工具，不要手动循环 `model.update_nodes`、`model.update_line_elements` 和分析工具，也不要用 `section.optimize_full_stress` 代替（type0 的 `forceValue` 不是优化变量）。详细参数契约、目标定义、窗口行为与写回规则见 `tool_contracts/optimizations.md`。

## 执行前准备
1. 用 `query.model_items` 读取节点、线单元、梁、支座和荷载组；用户提到“选中的节点/构件”时先用 `query.selection`（或上下文选择集）取显式 ID。
2. 若用户未说明优化目标，先用 `agent.ask_user` 确认目标，不直接运行。
3. 用户给出调整范围时按用户值填上下限；未说明且无法按模型尺寸判断时，先请求确认。

## 执行与后处理
1. 用户要求优化模型时显式传 `applyBest=true`（省略时默认 `false`，只存结果不改模型）。
2. 总结最优变量值、目标改善情况及 `maxDisplacementSubnodeId`：
   - 若结果 `feasible=false`，必须说明超限或索受压原因；
   - 若变量给出 `activeBound` 与 `boundGradient`，向用户说明哪些变量卡在边界以及放宽对应边界可继续改善。
3. 优先用 `view.highlight_items` 和 `view.add_annotations` 标注主要移动节点和最大位移位置。
4. 写回后不会自动在主界面建分析任务（优化前后云图在工程结构优化窗口中对比显示）；用户要在主界面看分析结果时再按常规建静力任务。
