# Tool Index

参数 schema 以工具定义为准；本表仅作按功能分类的快速索引与关键区分提示。

## 计划与指南
- `agent.plan`：维护任务计划与笔记（`set`/`update`/`add`/`note`/`finish`/`get`），不改模型。
- `agent.ask_user`：向用户提问并暂停执行（同一批不放其他调用）。
- `guide.load_packs`：按包名加载模块指南（包名见任务路由规则）。
- `guide.query`：按关键词查询详细领域规则摘录。

## 查询、诊断与缓存
- `query.model_summary`：查询模型统计、荷载组与分析任务概况。
- `query.model_items`：按类型/ID 查询节点、单元、荷载、约束明细。
- `query.find_items`：按空间范围/属性/方向/分组/拓扑条件服务端筛选对象，只返回命中 ID、数量和包围盒；条件选择优先用它，不要全量拉取后过滤。
- `query.section_assignments`：查询梁/线单元截面分配汇总。
- `query.selection`：读取当前 UI 选择对象 ID。
- `diagnose.model_health`：只读检查模型几何、材料、约束、荷载与质量。
- `diagnose.solve_failure`：诊断指定分析任务的不收敛原因。
- `cache.list` / `cache.read` / `cache.clear`：列出、分批读取或清空 AI 临时内存缓存。

## 项目与视图
- `project.open` / `project.save`：打开或保存工程。`project.open` 也支持 TXT/MGT/IGES/ANSYS APDL（作为只含结构模型的新工程）；工程仅保存为 `.cgcs`。
- `project.import_model` / `project.export_model`：导入或导出模型（TXT 导出不含完整设计/分析任务，不改变当前工程路径）。
- `view.fit` / `view.focus_items`：适配整体模型 / 相机平滑聚焦到指定对象或视角方向。
- `view.describe`：读取当前视图信息；给 `region` 时返回该屏幕区域内可见对象 ID，用于解析“左边/上面那几根”。
- `view.highlight_items` / `view.highlight_groups` / `view.clear_highlights`：高亮（支持 `blink` 闪烁）、分组着色带图例、清除高亮与标注。
- `view.isolate_items` / `view.show_all`：聚光灯/隐藏式隔离显示指定对象与恢复完整显示。
- `view.add_annotations` / `view.clear_annotations`：临时文字/方向箭头/尺寸线标注。
- `view.annotate_values` / `post.annotate_result`：批量标自定义数值 / 由程序直接读取静力或驱动结果标注（分析结果优先后者）。
- `query.assets` 和 `model.set_assets` 可查改构件材质、颜色、显示直径、刚体密度与碰撞外形。
- `geometry.read_turned_part` 和 `geometry.set_turned_part` 可读取、创建和修改轴与套筒截面，几何与结构自动关联。
- `ground.get` 和 `ground.set` 管理模型地面。用 `analysis.read_contact_settings` 和 `analysis.update_contact_settings` 查改动力或关节驱动任务的碰撞、摩擦及自动子步。
- `view.render_settings` 控制线框、工程、真实、展示模式和渲染参数。`view.animation` 控制动画和同步曲线，`curve` 可选 `overview`、`forceDisplacement` 或 `off`，`selection` 沿用 `post.read_result_steps`。`view.export` 导出同屏图片或视频。
- `view.display_settings`：读取或修改显示设置（背景、颜色、线宽、节点大小、缩放等样式会持久化；节点/荷载/约束/编号/数值/实际截面 3D 等显示开关仅影响当前会话）。
- `selection.set` / `selection.clear`：设置或清空 UI 选择。

## 建模与分组
- `model.clear_all`：清空当前建模模型。
- `model.create_single_nodes` / `model.update_nodes` / `model.merge_nodes`：创建（返回 `nodeId` 和 `subnodeId`）、修改、合并节点。
- `node.create_real_joint`：把理想点节点转为真实刚体节点。
- 用 `model.list_springs` 查弹簧和轴向阻尼器，用 `model.set_spring` 创建或编辑。两者均用 SI 单位。
- `model.create_line_elements` / `model.update_line_elements`：创建或修改索/杆线单元。
- `model.create_beam_elements` / `model.update_beam_elements`：创建或修改梁单元。
- `membrane.create_patches` 由闭合边界自动铺三角网格。索膜结构优先在无膜平衡态写入、索已为 type1 后铺膜。
- `model.create_membrane_elements`：逐个创建三角形膜单元，仅用于用户给定的具体三角形。
- `model.create_super_element`：创建超单元。
- `model.divide_cable` / `model.merge_cables` / `model.delete_items`：分割/合并索、删除指定对象。
- `group.query` / `group.auto_group` / `group.create` / `group.rename`：查询、自动聚类、新建（会清除已有设计/分析结果）或重命名（不清除结果）分组。

## 模板与参数化几何
- `template.create_space_frame`：平面/柱面/球面双层网架（用户说“网架”优先）。
- `template.create_curve_grid_frame`：曲线/折线沿直线平移的双层曲线网格结构。
- `template.create_spherical_lattice_shell`：单层球面网壳（不用于双层网架）。
- `template.create_cable_net` / `template.create_cable_dome` / `template.create_cable_truss`：索网 / 索穹顶 / 轮辐式索桁架屋盖。
- `template.create_ring_truss`：圆/椭圆空间管桁架环梁（三角形或菱形截面）。
- `template.create_string_truss`：空间张弦桁架（倒三角/矩形/正三角上弦管桁架 + 二力杆撑杆 + 下弦预应力拉索，支持多榀并列与屋面支撑）。
- `template.create_transmission_line`：多基输电铁塔（酒杯/猫头/鼓型）+ 导线/地线。
- `template.create_inflatable_capsule`：建筑用半胶囊型充气膜结构。
- `geometry.build`：通用参数化几何构造器（球/穹顶/圆柱/圆盘/圆锥/环/平面/曲线等图元 + 网格 + 单元角色 + 节点焊接），用于无专用模板的新颖或组合形状。

## 荷载、约束与截面库
- `load.query_groups` / `load.create_group`：查询或创建荷载组。
- `load.create_point_loads` / `load.create_line_loads` / `load.create_fitted_surface_loads` / `load.create_temperature_loads` / `load.create_inflation_loads` / `load.update`：创建或修改点、线/梁均布、拟合面、温度、充气压力荷载。
- `constraint.create_supports` / `constraint.create_kinematic` / `constraint.update` / `ground.set`：支座、运动学约束、地面接触。
- `section.query_tube_library` / `section.select_tube` / `section.apply_tube_to_beams` / `section.apply_tube_to_line_elements`：圆管截面查询、选型与应用。
- `section.query_cable_library` / `section.select_cable` / `section.apply_cable_to_line_elements`：索截面查询、选型与应用。

## 分析、后处理、优化、设计与施工
- `analysis.query_tasks` / `analysis.create_static_task` / `analysis.create_modal_task` / `analysis.create_dynamic_task` / `analysis.create_driven_task` / `analysis.run_task`：查询、创建并运行静力/模态/动力时程/驱动任务（`run_task` 返回 `data.resultSummary`）。
- `analysis.optimize_cable_jump` 对内置跳跃算例或当前工程的索驱动任务求解或优化，结果保存为独立的 `.cgcs` 工程。
- 关节、索组、充气、支座可混合，用 `analysis.read_drives` 查询，`analysis.create_dynamic_task` 的 `analysisType="driven"` 创建，`analysis.update_drives` 更新。动力提供 `totalTime` 和 `timeStep`，逐步静力用 `includeDynamics=false` 和 `driveStepCount`。关节幅值试算用 `analysis.optimize_drives`。
- `post.read_cable_friction` 按帧或导向点读取连续索两侧张力、包角、粘滑、滑移与累计耗能。
- `post.read_drive_results` 读取已求解任务的关节目标、实际值、力矩或推力、功率和做功。
- `geometry.create_roller_guide` 从两份 IGES 生成带面面接触的滚轮导轨工程。`analysis.contact_faces` 查询工作面，`model.read_contacts` 和 `model.set_contacts` 读取和设置 `surfaceContacts`、`pulleys`、动力统一接触 `unifiedContact` 和可选恢复系数 `contactRestitution`。新增接触对使用主从刚体编号和 `pick` 中的三角形编号。
- 旧版分步任务的专有设置用 `analysis.get_driven_task` 和 `analysis.update_driven_task`。
- 荷载–位移曲线使用 post.read_result_steps。先用 taskId、forceDisplacement="catalog" 读取 nodes、forces、defaults，再用 forceDisplacement="curve" 和 selection 对象。nodeId 为位移子节点，referenceId 为可选参考子节点，component 选 x/y/z/norm，forceKey 及 forceComponent 从清单选择，xSign 和 ySign 可取 1 或 -1。查询施加的外力时选择对应的外力项。按 nextOffset 翻页，保留 rows 原有顺序以呈现卸载和滞回。单位见 columns。
- `post.query_results` / `post.summarize_result` / `post.read_result_steps` / `post.read_modal_results` / `post.read_dynamic_results` / `post.show_result` / `post.export_image`：查询可用结果、摘要/前 N 名、明细读取、云图/动画显示、导出图片。
- `section.optimize_full_stress`：满应力截面选配（内部运行静力分析并写回截面）。
- `structure.optimize`：工程结构优化（节点形状变量与 type1 预应力分组联合优化）。
- `design.query_tasks` / `design.run_task` / `design.run_workflow`：查询或运行找形、找力、拓扑、稳定性等设计任务/workflow。
- `design.apply_designed_model` 对应「写入模型」，仅接受 `{"workflow":"parameter"}`。将收敛的找形设计模型写回建模模型并清除旧结果。
- `construction.query_plan` / `construction.update_plan` / `construction.open`：查询、编辑施工过程模拟方案并打开施工窗口（只改方案，不运行计算）。
