# 轴向弹簧与连续索

## 建模

结构工具栏的“弹簧”命令接受两个子节点，节点可以属于不同刚体。双击弹簧编辑，同一入口可设置双向弹簧、拉簧、压簧和纯阻尼器。初伸长按安装长减自由长定义，输入 −5 mm 表示预压 5 mm。预压仅定义安装状态，端点未被约束时仍会在求平衡时移动。驱动支座或运动副即可加载弹簧。

内置智能体使用 [model.set_spring 和 model.list_springs](ai/tool_contracts/line_elements.md)。模型沿用线单元的编号、拓扑和工程保存机制。角色为 `Spring`，`sectionParameters` 保存本构和外形，`restLength` 为自由长度的权威值。普通线单元表中 EA 位置的值仅用于兼容，不能用它反算非线性弹簧力。刚度输入 N/m，阻尼输入 N·s/m，单元质量输入 kg。丝径、圈数和外径只控制绘图，压并行程另设。

## 求解与结果

- 令 x = L − L₀。线性弹簧的势能为 kx²/2。拉簧仅取 x 的正部，压簧仅取负部。力正拉负压。额外的压并限位将 max(0, Ls − L) 的平方乘以限位刚度的一半加入势能。
- 输入分段线性力曲线时要求横坐标严格递增且含原点。各段从原点积分，首尾线性外推，单向弹簧在松弛侧关闭。共用的势能表达式在 CasADi 中求梯度和切线，后处理按同一组曲线读取轴力和能量。折点不宜用作光滑灵敏度的验证点。
- 单元质量各半分配给两个随动端点。动力计算使用耗散函数 c·(dL/dt)²/2，单侧弹簧仅在作用区激活。对广义速度求导得到阻尼项。纯阻尼器没有弹性刚度，不能单靠它维持静态平衡。
- 结果曲线支持长度、伸长、压缩、总力、弹性力和势能。含相应动力记录时还能查看伸长速度、阻尼力和累计耗散。热应变改变自由长度时，结果按各帧的实际自由长度读取。

## 导轨试验复现

1. 选择移动端与固定端 IGES 装配。三折线按 400 N 的中点预拉力，双稳态按 500 N。保持导轨工作面采样 1,001 点。上下翻转通过驱动方向和相应的轮廓次序实现。
2. 采用 D–A–C–B–E 五节点连续索，D 和 E 是两端压盘连接点。A、B 为导索孔，C 为滑轮中心。长度由两段直线端段、两段切线与圆弧组成。索只受拉，全长共用一份 EA 和原长。该模型不考虑导索孔摩擦及绕轮滑移摩擦。仍可在其它工程使用 A–C–B 三点路径。
3. 用钢索原长 Lc 和组件刚度 Ks 按 1/Ks = Lc/EA + 1/kA + 1/kB 定标。示例采用 EA = 10⁸ N、Ks = 19,931 N/m 和左右相同的压簧。该关系只用于创建初始模型。实际压簧变形由各自导向副、接触和力平衡求得。调整两端刚度后，各自的压力和变形仍可单独查看。
4. 从普通支座位移驱动施加 −0.14 m 的 Z 位移，单程 1,001 点并返回，按四组接触面设置接触摩擦。在荷载位移曲线导出 Z 位移与驱动支座 Z 反力。动力选项会调用通用时程求解器，时程动画和 MP4 采用实际时间。播放倍率支持 0.05 到 20，输入框还接受分数。
5. 用 `python tools/validate_sliding_interface.py "<投稿包的 data and code 文件夹>" "<输出目录>" --trilinear "<三折线.csv>" --bistable "<双稳态.csv>"` 与试验曲线比较。输入是软件导出的支座荷载位移曲线，横轴为 m 或 mm，纵轴为 N 或 kN。加载和卸载按帧顺序拆分。

## 回归检查

完成 Release 构建后，使用 `python tests/run_solid_modeling_integration_tests.py --source tests/AxialSpringTests.cpp`。同一脚本还可运行 AxialSpringDynamicsTests、AxialSpringDialogTests、AxialSpringDisplayTests、DrivenTimeHistoryTests、JointMotorTests、PulleyCableTests 和 ForceDisplacementTests。

运行 AiGuideProjectsTests 时以 `CGCS_GUIDE_DRAWINGS` 指向图纸目录，`CGCS_LAB_DIR` 指向空白工作目录，`CGCS_STEPS=1001`。双稳态另设 `CGCS_BISTABLE=1`。动力示例设 `CGCS_DYNAMIC_DT=0.00005` 和 `CGCS_STRIDE=5`。使用独立目录运行 `CGCS_INTERACTIVE=1` 可复测选面、编辑、AI 调用和保存重开。使用 `CGCS_REPLAY` 指向已求解的 0.5 s 动力工程可复测播放速度和倒放。
