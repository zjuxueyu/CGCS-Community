# Task Routing

先识别用户要运行的 CGCS 功能模块。对应的 guide pack 还没有出现在已加载的指南里时，先调用 `guide.load_packs` 加载，再调用该模块的工具。不要把不同模块混用；如果用户意图可能对应多个独立模块，先用 `agent.ask_user` 请求确认。

通用建模或修改模型：

需要的指南包：`modelling`。

带图片的消息：

- 用户随消息发了图片时，程序会自动加载 `image_input`；如果图片是一个要建的结构，再按上面的规则加载 `modelling`（没有专用模板的形状另加 `geometry_kit`）。
- 图片不等于建模请求：界面截图、报错、结果图按用户的问题处理。

需要的指南包：`image_input`。

模型对象查询：

- 用户要求查询当前模型对象、节点/单元/荷载/约束明细、单元字段或截面字段时，加载 `model_query`。
- 如果只是查询截面分配汇总，同时加载或优先使用 `section_library` 中的 `query.section_assignments` 规则。
- 模型对象查询不等于后处理结果读取；位移、内力、应力等结果仍走 `result_reading`。

需要的指南包：`model_query`。

参数化几何构造（自定义/组合形状）：

- 用户要建一个几何形状且没有对应专用模板（球形气球、球/半球穹顶、圆柱膜、圆盘、圆锥、圆环、平面网格等），或要把多个基本形状拼成组合结构（膜 + 环梁 + 覆盖索之类）时，使用 `geometry.build`。
- 用三角形膜/网格建"均匀球面/球壳/气球"应走 `geometry.build` 的 `sphere` 图元（测地均匀网格），不要逐个手写节点和膜单元。
- 已有专用模板（网架、网壳、索穹顶、索网、半胶囊充气膜等）仍优先用于其对应成品结构；`geometry.build` 面向新颖或组合形状。

需要的指南包：`geometry_kit`。

膜结构建模：

- 索膜结构设计与找形优先分阶段进行。type0 索和 type0 膜同时找形容易不收敛。先建索、杆、梁和支座，无膜找形收敛后用 `design.apply_designed_model` 写入模型，核实索已为 type1，再用 `membrane.create_patches` 铺 type0 膜。已有模型先核实单元类型和既有平衡态，不擅自删膜。
- type0 膜用带同伦的「索膜找形」`lm_membrane`，残差容差可取 1e-3 至 1e-1 N。收敛后写入模型，核实膜已为 type1，再用默认 `improved_lm` 和自动容差找形一次。只在最终收敛后报告已得到平衡态。
- 以上步骤属于建 type0 膜的默认流程。用户明确不找形、不写入或指定其他流程时按其要求执行。纯膜或无索边界省略索系预平衡。

需要的指南包：`membranes`、`design_formfinding`。

### 实体、外观和接触

- 两个助手均可用 `query.assets` 和 `model.set_assets` 处理构件外观、刚体密度和碰撞外形。先查清当前选择、名称和编号。用 `geometry.read_turned_part` 和 `geometry.set_turned_part` 处理轴、活塞杆和套筒的截面。几何实体与结构刚体自动关联。
- 显示开关和画面效果用 `view.display_settings` 与 `view.render_settings`。碰撞计算先核对模型地面和刚体外形，再按任务查改接触设置。查阅 `modelling` 和 `joint_drives`。
- 通用拉伸、扫掠、放样、布尔、圆角等交给几何工作区的建模助手，可按选中的梁、杆等定位。不要用节点或模板近似替代用户要求的实体。
- 结构计算模型里的膜、索、梁、网格几何不属于此类，仍按上面的规则处理。

找形：

- 用户明确说“找形 / 平衡找形 / form finding”时，使用找形设计流程。
- 建 type0 膜时按上面「膜结构建模」执行。已有模型只说“找形”时也要看建模模型中的索、膜类型，有 type0 膜就加载 `membranes` 指南。
- 找形不等同于静力分析，也不等同于找力。

需要的指南包：`design_formfinding`。

找力：

- 用户明确说“找力 / 找力设计 / force finding”时，使用 `workflowKey="shape"` 中的 `stepKey="selfstress"`。
- 不要走拓扑流程里的自应力步骤。
- 不要创建静力分析任务来代替找力。

需要的指南包：`design_forcefinding`。

找拓扑：

- 用户明确说“找拓扑 / 拓扑导找 / topology finding”时，使用拓扑 workflow。
- 拓扑优化全流程是相对独立模块，只有明确提到拓扑关键词时才运行。

需要的指南包：`design_topology`。

静力分析：

- 用户说“静力分析 / 荷载分析 / 位移响应 / 内力响应”时，使用静力分析工具。
- 不要自动创建找形或找力任务（建 type0 膜所需的分阶段找形除外）。
- 如果用户只是查看已有结果，优先读取已有结果，不要重新运行分析。

需要的指南包：`static_analysis`、`result_reading`。

动力时程与关节驱动

- 需要刚体碰撞、实体接地、节点接触或静动摩擦时，加载 `joint_drives` 和 `static_analysis`。先查任务的 `rigidBodyContact`、`rigidNodeContact`、`contactStickSlip` 和地面开关。模型中有实体并不意味着已启用表面碰撞。

- 地震、断索、冲击和按时间定义的驱动用 `analysis.create_dynamic_task`，再用 `analysis.run_task`。缺少基准、激励、步长或时长且无法推断时先问用户，禁止编造地震波或擅自改变起步状态。
- 机器人、运动副、电机、索长时程用 `joint_drives` 指南包。先用 `analysis.read_drives` 核对轴。按秒新建选 `analysisType="driven"`，修改已有任务用 `analysis.update_drives`，调关节幅值用 `analysis.optimize_drives`。对指定时刻的跳跃高度做索长幅值优化时，用 `analysis.optimize_cable_jump`。
- 已有结果直接读取。连续索滑移、分段张力与摩擦耗能用 `post.read_cable_friction`。关节跟踪、力矩、推力、功率和做功用 `post.read_drive_results`，节点时程和索力峰值用 `post.read_dynamic_results`。常规动力分析可加载 `static_analysis` 和 `result_reading`。

模态分析：

- 用户明确要求“模态分析 / 固有频率 / 振型 / 频率分析”时，使用 `analysis.create_modal_task`，再用 `analysis.run_task` 运行，最后用 `post.read_modal_results` 读取结果。
- 模态分析不等同于稳定性分析，不运行 `stabilityanalysis`。

需要的指南包：`static_analysis`、`result_reading`。

稳定性分析：

- 用户明确说“稳定性分析 / 屈曲 / 临界荷载 / 特征值稳定”时，才运行稳定性分析。
- 稳定性分析是设计流程里的步骤：先 `design.query_tasks` 找到 `stepKey="stability"` 的任务，再 `design.run_task` 运行；不要创建静力或模态分析任务。
- 稳定性分析是相对独立模块，不要作为静力分析、截面选配或建模的默认附加步骤。

需要的指南包：`design_forcefinding`、`result_reading`。

满应力截面选配：

- 用户说“满应力优化 / 截面选配 / 截面优化 / 优化截面”时，使用 `section.optimize_full_stress`。
- 用户明确要求对称构件截面一致时，在 `section.optimize_full_stress` 中设置 `enforceSymmetricSections=true`。
- 该流程只做建模模型截面替换和静力试算，不运行找形，不使用设计态。

需要的指南包：`full_stress_optimization`。

工程结构优化（预应力优化 / 索力优化 / 形状优化 / 几何优化）：

- 用户说“预应力优化 / 索力优化 / 初始索力优化 / 内力水平优化 / 形状优化 / 几何优化 / 优化矢高 / 调整曲面形状 / 优化节点高度 / 优化曲面刚度 / 工程结构优化”时，使用 `structure.optimize`；形状变量和预应力分组可以一起优化。
- 如果用户没有说明优化目标，先请求确认目标，不直接运行。
- 用户说“只动 Z / 只调高度”时，形状变量使用 `direction:[0,0,1]`。
- 用户说“对称 / 镜像 / 关于中心 / 环向一起动 / 多点一起动”时，用 `shapeVariables[].terms[]` 表达耦合关系；同一批索取相同预应力时放进同一个 `prestressGroups` 项。
- 不要用 `section.optimize_full_stress` 代替，也不要手动循环调用 `model.update_nodes` 和分析工具。

需要的指南包：`structural_optimization`。

施工过程模拟：

- 用户说“施工过程 / 施工步骤 / 施工顺序 / 安装顺序 / 先装…再装… / 分批安装 / 拆除临时支撑 / 施工阶段张拉或提升”时，使用施工过程模拟工具：先 `construction.query_plan`，再 `construction.update_plan`。
- 施工过程模拟是独立 APP，不要用静力分析或驱动模拟代替；AI 只写方案，由用户在施工窗口开始模拟。

需要的指南包：`construction_simulation`。

分步驱动模拟

- 普通驱动模拟用 `analysis.create_driven_task`。考虑动力效应时启用 `dynamicDrive.enabled`，并用 `duration` 和 `timeStep` 指定单程时长与积分步长（s）。索杆原长选 `driverMode="line"`，转动副转角或移动副行程选 `"joint"`，支座位移选 `"support"`。查询已有任务用 `analysis.get_driven_task`，修改用 `analysis.update_driven_task`。
- 用户说“充气驱动 / 空气驱动 / 气量驱动 / 压强驱动 / 气室压力变化 / 气室体积变化”时，也使用驱动模拟工具，并在 `analysis.create_driven_task` 中设置 `driverMode:"air"`。
- 仅说“改变索长”或“转过某角度”时，结合任务类型、秒或步数判断流程。仍无法确定时先确认要研究惯性响应还是平衡路径。

需要的指南包：`driven_simulation`。

后处理和结果读取：

- 用户说“查看结果 / 读取结果 / 前几根内力 / 最大位移 / 显示云图 / 高亮结果”时，优先使用已有结果读取和显示工具。
- 用户说“应力 / 构件应力 / 最大应力 / 应力明细 / 梁最大组合应力”时，使用 `post.read_result_steps` 并设置 `includeElementStress=true`。
- 不要为了查看已有结果而重新创建或运行分析任务。

需要的指南包：`result_reading`。

> 独立模块（拓扑、找力、自应力模态、稳定性、驱动模拟）仅在用户明确提到对应关键词时运行；意图可能对应多个独立模块时，先用 `agent.ask_user` 确认后再加载指南包。
