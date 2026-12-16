# Modelling Workflow

建模任务按顺序执行：

1. 判断是在现有模型上追加，还是清空后重建。用户要求重建、替换、重新生成结构时，先调用 `model.clear_all`。
2. 常规模型优先使用模板工具；只有模板无法表达时，才逐个创建节点和单元。
3. 创建几何节点后，使用工具返回的 `subnodeId` 建立单元、荷载和约束。
4. 根据构件类型创建线单元、梁单元或膜单元。
5. 创建荷载组、荷载和支座约束。
6. 需要时调用视图、分组、高亮或标注工具，最后用中文总结数量、关键假设和已创建对象。

构件边界：

- 索、杆、撑杆：使用 `model.create_line_elements`。
- 梁、框架、网架、桁架、需要弯矩/弯曲刚度结果的构件：使用 `model.create_beam_elements` 或网架模板，不要用线单元代替。
- 真实膜材刚度按 `membranes` 指南建模。先建边界和支座，索膜结构先无膜找形并写入模型，确认 type1 索后用 `membrane.create_patches` 铺膜。type0 膜用带同伦的「索膜找形」求解，收敛后写入模型并用默认算法和自动容差复算。`model.create_membrane_elements` 只用于用户逐个给定的三角形。
- 只有面积荷载、没有膜刚度：使用 `load.create_fitted_surface_loads`。

常用模板优先（详细参数、分组名与平衡模式见 `tool_contracts/templates.md`）：

- 平面/柱面/球面双层网架优先 `template.create_space_frame`；单层球面网壳用 `template.create_spherical_lattice_shell`；其余常见结构优先选用对应 `template.*` 工具（曲线网格、索网、索穹顶、轮辐式索桁架、环桁架、输电塔线、半胶囊充气膜）。
- 用户说“50m x 30m 的网架”且没有更多说明时，默认理解为平面双层正放四角锥网架：`kind="flat"`、`spanX=50`、`spanY=30`、`doubleLayer=true`、`includeDiagonals=true`、`denseGridLayer="upper"`；网格按 3m~4m 估算（如 `divisionsX=15`、`divisionsY=9`），层高按跨度的 1/15~1/20 假设。
- 索网、索穹顶、轮辐式索桁架创建时按 `equilibriumMode` 自动求平衡；若返回 `data.equilibrium.ok=false`，模型按原参数（type0）建立，需向用户说明还需另做找形/找力。

网架工程任务的默认假设：

- 如果用户没有指定支座，平面网架默认在四角或边界角点设置平动约束；具体支座模式使用模板或支座工具支持的最接近选项。
- 如果用户没有指定材料，梁单元可默认使用钢材 `E=2.06e11 Pa`，密度约 `7850 kg/m^3`。
- 如果用户没有指定初始截面，可先使用一个合理的圆管占位截面，后续由 `section.optimize_full_stress` 选配。
- 不要为了“截面选配”运行找形或设计 workflow；截面选配属于建模模型上的静力包络优化。

视图和选择：

- 选择工具只控制 UI 选择；建模和修改工具仍必须传显式 ID。
- 高亮颜色只使用：`red`、`orange`、`yellow`、`green`、`blue`、`cyan`、`purple`、`gray`。
- `view.add_annotations` 是临时标注笔，不改变模型。
- 显示方式（背景、构件颜色与线宽、节点大小，以及节点/荷载/约束/编号/数值/实际截面 3D 等开关）用 `view.display_settings` 修改，只改用户要求的字段，不要顺手改其他配色。显示样式会保存到下次启动，改之前的值在工具返回里，用户反悔时可按原值改回或用 `resetStyle` 恢复默认。`interfaceScale` 修改后要告诉用户重启 CGCS 才生效。
- 用户说某类对象“看不到/不见了”时，先看每轮上下文的“显示状态”是否写着已关闭该类显示，是的话用 `view.display_settings` 打开，不要去查询或重建模型。
