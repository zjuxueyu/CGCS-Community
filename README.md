# CGCS · 非线性分析与优化

[中文](index.html) · [English](index.html?lang=en)

面向结构工程、机械工程与机器人领域。用索（含连续索）、杆、梁、膜和刚体构建结构体系，开展非线性静力与动力分析及结构优化。

## 使用和维护

[下载全部 12 个演示工程 · Download all 12 demo projects](CGCS-Projects.zip)

- 双击解压后的 `index.html` 或单文件版 `CGCS-offline.html` 即可离线浏览。部署网站时保留本目录的相对路径。点击视频封面直接播放，放大后可下载 MP4 和配套工程。播放器提供中英文字幕轨道。书签可将算例加入“已选”并导出清单。
- 站点有 8 段主题视频。更多算例含 6 段视频、4 个三维模型和 6 张图片。封面上的弦支穹顶也可以旋转。
- `gallery.js` 管理标题、分区、顺序与工程编号，`features.js` 管理播放器，`experiments.js` 管理点查与对比。`cases.js` 包含视频时长和交互数据。媒体位于 `media/`，工程和膜面应力表位于 `projects/`。
- 在此目录运行 `python pack.py`，用 Python 3 标准库重建 `media.js` 和上一级目录中的 `CGCS-offline.html`。可传入另一个输出文件名。打包前请确认两个资源目录内的内容均适合公开，脚本会收录其中所有支持的文件。

## 更新记录

- **v0.12.1**　[软件内检查更新](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/UPDATES.md)、连续索分段驱动及充气平衡态模态分析。[从 v0.12.0 增量更新](https://github.com/zjuxueyu/CGCS-Community/releases/download/v0.12.1/CGCS-Update-0.12.0-to-0.12.1.exe)。
- **v0.12.0**　[膜结构裁剪与裁剪后反算](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/docs/MEMBRANE_CUTTING.md)支持沿索梁共边编辑裁剪线、展平裁片并导出 DXF。可在相同荷载下比较原设计与裁片回代后的平衡结果。
- **v0.11.0**　[接触与碰撞](index.html#impact)、索与弹簧、关节驱动、同步回放和约束反力计算。详见[主页更新记录](index.html#updates)。

## 接触与碰撞

[双稳态落锤碰撞](index.html#impact)采用 [Drop-510_200.cgcs](projects/Drop-510_200.cgcs) 中保存的 63 帧求解结果。1.5 kg 落锤沿双导杆下落，初始间隙 510 mm，初始索力 200 N。0.325 s 是首次记录到锤头与滑座接触的输出帧。可慢放或拖动时间轴，同时查看台架全景、滑座特写与索力曲线，也可下载工程和 CSV。

`impact_data.py` 从工程读取每帧的时间、落锤位移、张紧索轴力和锤座接触状态。`media/impact-0.webp` 至 `impact-20.webp` 是 CGCS 原生视图导出的画面。每张从上到下包含三个连续时刻，每帧 1080 × 900，左侧 420 像素为全景，右侧 660 像素为特写。替换算例时须同步导出画面并更新工程校验值。

## 形态设计

### 找形 · 伞状膜

指定膜力 2 kN/m，膜厚 1 mm。找形采用 0.05 N 容差，均方根残差约 0.04983 N。更严格的 0.001 N 试算未达到容差。封面及视频来自 CGCS 视窗。片尾先显示边索与膜面的应力，再仅显示膜单元并标注五处读数。标注值按工程中对应单元的膜力除以厚度计算。网页中的交互点查单独读取结果数据。1,674 个膜单元的换算应力保留六位小数均为 2.000000 MPa。该值仅对应指定膜力找形态。

### 找力 · 厚板折纸带索

[打开结果工程](projects/findforce.cgcs) · [观看录屏](media/findforce.mp4)

取自 `厚板折纸-带索.cgcs`。保留原有建模数据，在副本中移除已有的驱动分析任务，再运行找力。打开结果工程，进入形态模块的找力任务，选择“模态 1”。重新求解时，CGCS 会要求确认清除当前设计及下游结果。

- 4 个刚体、4 个转动副、3 个支座。33 个约束方程，约束矩阵秩为 23。
- 1 号索按 11 → 1 → 51 → 61 连续穿过四点，2 号索连接 32 和 111。两个有效索力变量对应的平衡矩阵秩为 1，自应力空间维数为 1。
- 按最大绝对值归一化后，两个分量分别为 1 和 0.31771566。模态残差范数约 3.48 × 10⁻¹⁵。该比例只表示自平衡时两根索的相对索力，实际预张力大小仍需另行指定。片尾的比例条根据工程结果绘制。

### 找拓扑 · 张拉整体雕塑

启用刚体和实际截面三维显示。视频依次展示基结构、稀疏线性规划、剪枝和最终优化。稀疏和剪枝阶段显示方案数，最终阶段显示保留索数。混合整数规划采用限时搜索，未证明全局最优。

## 机器人跌落

[动力工程](projects/drop.cgcs)来自 `6杆机器人.cgcs`，包括 5 秒时程的 501 个保存时刻。仿真到 0.50 秒时切断 25 号吊索，在 0.79 秒首次记录到地面接触。机器人随后回弹、翻滚并趋于静止。视频取自 CGCS 后处理窗口，保留地面、总位移色标和时间滑块。断索和触地片段放慢播放，仿真时间以滑块为准。

## AI 全栈辅助

对话由脚本编排，右键菜单与选区引用来自 CGCS 原生界面，建模、分析和优化由本地 CGCS 工具执行。录屏经过剪辑，页面没有在线模型调用。播放时长与实际计算时间不同。录屏脚本通过 CGCS 工具注册表执行调用，使用软件自带的命令状态显示与求解监视器。保留完整建模视图，局部放大输入框和工具记录。求解时将原生监视器移到右侧，放大残差读数。找形采用分阶段降低辅助刚度的方法，监视器会在阶段切换时重绘曲线。

在放大播放器中下载“工具记录”，可按视频时间查找调用名称、参数、状态和返回结果。CSV 只记录工具调用，镜头转动、面板切换等录制操作另行处理。工程保存路径只保留文件名。

| 算例 | 工具调用次数 | 指定膜力找形 RMS 残差 | 弹性平衡复算 RMS 残差 | 自重分析 RMS 残差 |
| --- | ---: | ---: | ---: | ---: |
| [花汀](projects/hall-tools.csv) | 45 | 3.275 × 10⁻⁴ N | 8.046 × 10⁻⁷ N | 1.062 × 10⁻⁷ N |
| [风帆](projects/park-tools.csv) | 17 | 8.197 × 10⁻⁴ N | 5.409 × 10⁻⁷ N | 3.561 × 10⁻⁹ N |

两项找形均使用 0.001 N 的 RMS 容差。弹性复算采用自动容差。

- 小网架先选中 10、11、12 号索，右键选择“问 AI”，初始索力由每段 349.47 kN 调至 384.42 kN。第二段恢复原始预应力后选择 17 段索和 6 根撑杆，固定上部网架，调整三对撑杆底端高程。相同自重与上弦 2 kN/m² 荷载下，最大位移从 42.417 mm 降至 32.043 mm。网页点选会换算初始索力，形态对比读取已有求解结果。
- [花汀廊亭](media/hall.mp4)由六根分叉钢柱托起两圈鞍形膜。外圈上挑，内圈错转 30°，中央形成星形天井。6 个支座、42 个梁单元、6 根斜杆、239 段边索和 747 个膜单元共同构成结构模型。
- [结构工程](projects/hall.cgcs)保留找形和自重计算结果。初始边索拉力 18 kN，指定膜力 1.5 kN/m。释放膜角点临时约束后找形，写回模型并复核弹性平衡。自重下 27 号节点的位移最大，约 16.23 mm。概念方案仅计算自重工况，未检查风、雪、积水和整体稳定性。
- [庭园工程](projects/hallScene.cgcs)在同一结构上布置三级圆台、三组环形座椅、三棵树和五位行人，共 126 个景观几何体。几何编辑会清除已有计算结果，因此结构工程单独保存。景观物件未参与上述自重计算。
- 全片录制自 CGCS。片尾从几何模块回到三维结构视图，镜头由斜视转为俯视，再回到全景。若本机的默认显示与视频不同，可在软件的显示设置中启用刚体三维和实际截面，关闭节点、约束和荷载标记。视频使用渐变背景、刚体色 `#82948E`、梁色 `#B39165`、杆色 `#CFA66C` 和索色 `#717781`。

### 花汀的单次提示词

> 在公园设计一座“花汀”索膜廊亭。以六根树状钢柱和斜杆托起两圈共十二片鞍形膜，外檐旋转上挑，内圈围出星形天井。外径约 21 米，边索初拉 18 kN，膜力 1.5 kN/m。请一次完成建模、找形和自重分析，再去几何模块画三级圆台、三棵树、环形长椅和五位行人。最后展示俯视和三维全景。

## English

Model structures, machines and robots with cables (including continuous cables), bars, beams, membranes and rigid bodies. Run nonlinear static and dynamic analyses and optimize the design.

Open `index.html?lang=en` for the English site or use the language switch in the offline file. Play any of the eight featured videos in place. Expand the player to download an MP4 or a project. There are 16 additional examples. To deploy, keep all asset paths intact. Run `python pack.py` in this folder to rebuild the media index and portable HTML.

- **Form-finding** shows 1,674 umbrella membrane elements at 2.000000 MPa under a prescribed 2 kN/m force and 1 mm thickness. The RMS residual was about 0.04983 N for a 0.05 N tolerance. A stricter 0.001 N trial did not converge.
- **Force-finding** uses the original thick-panel origami geometry with four rigid bodies, four revolute joints and three supports. The sliding cable runs through points 11, 1, 51 and 61. The second cable joins points 32 and 111. The 33 constraint equations have rank 23. The two-member equilibrium matrix has rank one. The single mode has normalized components 1 and 0.31771566, with a residual norm of about 3.48 × 10⁻¹⁵. These values give the ratio only. The included copy replaces the original drive analysis with the saved mode.
- **Topology optimization** follows the sculpture through the ground structure, sparse LP, pruning and the final design. A time-limited search does not establish global optimality.
- **Drop test** uses all 501 saved states of a 5 s CGCS simulation. The robot swings until cable 25 breaks at 0.50 s. Ground contact is first recorded at 0.79 s, followed by rebound and rolling. The CGCS time slider indicates simulated time during slow motion.
- **AI demonstrations** use scripted dialogue, the CGCS selection menu and native tools. The site runs offline. Both pavilion videos keep the full viewport visible. Insets enlarge the native command log and residuals on the right. Expand a video to download its time-indexed tool log. The monitor starts a new curve for each continuation stage. The frame returns to its initial prestress before shape optimization. Hua Ting uses a single brief. Six branching supports carry twelve saddle panels around a star-shaped oculus. The structural project contains 42 beam elements, six struts, 239 cable segments and 747 membrane triangles. Peak displacement under self-weight is about 16.23 mm at node 27. The umbrella cover and footage are native CGCS captures. The stress probe on the web reads the saved data. The study excludes wind, snow, ponding and stability checks. The separate garden model adds a stepped terrace, circular benches, three trees and five pedestrians. All views, including the final overhead shot, come from CGCS.
