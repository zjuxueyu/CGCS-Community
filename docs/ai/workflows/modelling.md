# Modelling Workflow

## 构件与画面

仅修改已有构件或画面时直接局部更新，保留其他设置，不清空模型。

- `query.assets` 支持 `selectedOnly`、`kind`、`nameContains` 和编号列表。区分刚体 `bodyIds`、几何实体 `objectIds`、索杆膜 `elementIds` 与梁 `beamIds`。核对 `total`、`hasMore` 并用 `offset` 翻页。`model.set_assets` 用同样的选择条件，按整个类别修改须加 `all:true`。
- 例 `model.set_assets {"kind":"cable","all":true,"color":"#28D4AC","diameter":0.004}`。材质 `material`、金属度 `metalness`、粗糙度 `roughness` 和索杆梁显示直径只影响外观。材质选钢不会改变密度。刚体 `density` 以 kg/m³ 计，单独按需修改。密度和碰撞外形改变会使旧结果失效。
- 例 `geometry.set_turned_part {"action":"create","preset":"sleeve","origin":[0,0,0],"axis":[1,0,0]}`。预设还有活塞杆 piston 和轴套 bushing。改形前用 `geometry.read_turned_part {"bodyId":1}` 读取，用 `action:"update"`、原编号和完整 `profileMm` 更新。截面点依次为轴向位置与直径，单位均为毫米，保留内孔轮廓。起点及其他长度默认用米。
- 先用 `view.display_settings` 查改编号、荷载等开关。`view.render_settings {}` 可读全部渲染设置。切换模式用 `mode` 的 wireframe、engineering、realistic、presentation。例 `view.render_settings {"mode":"presentation","shadows":true,"grid":false}`。这里的 ground 只控制画面中的虚拟地面。
- 在主助手里用 `post.show_result` 打开动力时程 static_animation 或准静态驱动 driven_animation。`view.animation` 支持帧号（从 1 开始）、速度、倒放和播放开关。同屏曲线用 `curve=overview` 或 `curve=forceDisplacement`，后者的 `selection` 与 `post.read_result_steps` 一致。`curveAxis=time` 切换到时间或步数。当前帧数值见 `curveState`。导出时保留可见曲线，用 `curve=off` 关闭。`view.export {}` 查询当前导出能力，提供 path、width、height 导出 PNG、JPG 或 MP4。未经要求不要覆盖已有文件。


建模任务按顺序执行：

1. 判断是在现有模型上追加，还是清空后重建。用户要求重建、替换、重新生成结构时，先调用 `model.clear_all`。
2. 常规模型优先使用模板工具；只有模板无法表达时，才逐个创建节点和单元。
3. 创建几何节点后，使用工具返回的 `subnodeId` 建立单元、荷载和约束。
4. 根据构件类型创建线单元、梁单元或膜单元。
5. 创建荷载组、荷载和支座约束。
6. 需要时调用视图、分组、高亮或标注工具，最后用中文总结数量、关键假设和已创建对象。

构件边界：

- 索、杆、撑杆：使用 `model.create_line_elements`。
- 两个节点间的弹簧、轴向阻尼器使用 `model.set_spring`。先查子节点编号，再按实际构造分别创建。`model.list_springs` 返回弹簧编号、设置、安装长度、初伸长、静止轴力和弹性势能。
- 例如，安装长度 0.12 m 的压簧预压 5 mm，可调用 `model.set_spring {"name":"左压簧","subnodeIds":[1,2],"mode":"compression","initialExtension":-0.005,"stiffness":2000,"damping":1}`。核对 `freeLength` 为 0.125 m，`initialForce` 为 −10 N。该力代表静止安装状态，运动中另有阻尼力。
- 编辑时传 `elementId` 和改动字段。不得拿 `model.update_line_elements` 改弹簧。曲线、限位、外形规格见 `line_elements`。通过支座或关节驱动端点运动，不把弹簧放入索原长驱动或断索列表。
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
