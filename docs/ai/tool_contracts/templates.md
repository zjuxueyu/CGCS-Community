# Template Tool Contracts

模板工具用于常见结构自动建模；优先使用模板，不要手工逐个创建大量节点和构件。网格尺寸与划分数按 `00_core_rules.md` 经验原则确定并说明假设。

## 平面/柱面/球面网架

常规网架使用 `template.create_space_frame`。

```json
{
  "tool": "template.create_space_frame",
  "parameters": {
    "name": "50m x 30m space frame",
    "kind": "flat",
    "spanX": 50,
    "spanY": 30,
    "divisionsX": 10,
    "divisionsY": 6,
    "depth": 2.5,
    "doubleLayer": true,
    "denseGridLayer": "upper",
    "includeDiagonals": true,
    "includeSupports": true,
    "supportMode": "corners",
    "E": 206000000000,
    "A": 0.001,
    "Iy": 1e-6,
    "Iz": 1e-6,
    "J": 2e-6,
    "density": 7850,
    "poissonRatio": 0.3
  }
}
```

规则：

- 用户说“平面网架/网架”且没有更多说明时，默认 `kind="flat"`。
- 用户说“柱面网架”时，使用 `kind="cylindrical"`，`spanX` 是圆弧弦向跨度，`spanY` 是柱面轴向长度，`rise` 是跨中矢高。
- 用户说“球面网架”时，使用 `kind="spherical"`、`doubleLayer=true`、`includeDiagonals=true`。
- 双层网架通常设置 `doubleLayer=true`、`includeDiagonals=true`。不要把双层网架交给 `template.create_spherical_lattice_shell`。
- 没有指定网格尺寸时，可按 3m 到 4m 网格作为网架初始经验范围，再结合跨度、支承条件、层高和后续截面选配需求调整划分数，并向用户说明。
- 没有指定初始截面时，可以先给合理占位截面；后续截面选配由 `section.optimize_full_stress` 完成。
- `supportMode`：`corners` 四角；`edges`、`four_edges`、`all` 周边所有节点；`none` 不设支座。其他值会被拒绝。

## 曲线网格结构

使用 `template.create_curve_grid_frame` 创建由一条曲线或折线沿直线方向平移得到的双层曲线网格结构，例如波浪形、起拱型、斜面型和折线型网架。

AI 负责根据用户需求生成 `curvePoints`、`width`、`widthDivisions`、`depth`、`widthDirection`，以及可选的 `targetCurveGridLength` 或 `curveDivisions`。

## 单层球面网壳

`template.create_spherical_lattice_shell` 只用于单层球面网壳。它没有下弦节点，也不会生成斜腹杆；不要用于双层网架。

## 其他模板

- 索网使用 `template.create_cable_net`。
- 索穹顶使用 `template.create_cable_dome`。
- 轮辐式/车辐式索桁架屋盖（椭圆边界、中部开口）使用 `template.create_cable_truss`：双层内环式立面，上下径向索外端汇于外环同一点、内端分别锚上/下内环，中间竖向撑杆；`sectorCount` 是径向榀数，`radialDivisions` 是每榀径向分段数，`innerRingDepth` 是内环上下环间距，`saddleHeight` 可生成马鞍形外环。
- 所有结构模板创建时按构件类型分好组（中文组名，圈号由内向外），结果 `data.groups` 列出 `{name, targetType, memberCount}`：网架/曲面网架 上弦、下弦、腹杆（单层网架为网格杆）；环桁架 弦杆、横隔、腹杆；球面网壳 Kiewitt/Schwedler 为 环向杆k、径/斜杆k（第 k−1 圈到第 k 圈），三向/测地为 杆件k（按杆件中点平面半径分带）；索网 承重索、稳定索；索穹顶 脊索k、斜索k、环索k、撑杆k、中心撑杆；轮辐式索桁架 上径向索、下径向索、上内环索、下内环索、撑杆；边界环梁 环梁弦杆、环梁横隔、环梁腹杆；充气膜 膜面和各类覆盖索；输电塔 铁塔k、导线、地线、绝缘子串。同类分组重名时自动改为「名称 (2)」…，按组设截面或施加荷载时直接用这些组名。
- 索网、索穹顶、轮辐式索桁架创建时即求预应力平衡，`equilibriumMode`：`form_finding` 找形（按各类索初始力求平衡形状）、`force_finding` 找力（按给定形状求对称自应力，最大索力取 `maxCableForce`，单位 N）、`none` 不求平衡（索按 type0 初始力建模）。默认索网找形、索穹顶和索桁架找力。求得平衡后模板索与撑杆全部为 type1（按平衡内力反算原长），可直接做静力/动力分析；未能求得平衡时模型按原参数建立（索为 type0），返回 `data.equilibrium.ok=false` 和原因，需另建找形/找力任务。椭圆边界规则网格索网一般无自应力（找力会失败）；索桁架找形要求内环索力约为径向索水平分力的 1/(2·sin(π/sectorCount)) 倍，各索同力时不收敛。
- 环桁架（体育场外压环、圆/椭圆管桁架环梁）使用 `template.create_ring_truss`：`sectionShape=triangle`（3 主梁，尖朝内）或 `rhombus`（4 主梁），全部梁单元，含横隔框与 Warren 交替斜腹杆；`width`/`height` 是截面径向宽度与竖向高度。与轮辐式索桁架配合时，把 `semiAxisX/semiAxisY` 取为索桁架的外环半轴。
- 张弦桁架（大跨度空间管桁架 + 撑杆 + 下弦预应力拉索屋盖）使用 `template.create_string_truss`：沿 X 方向跨越（`span`、`divisions`），`sectionShape` 支持 `inverted_triangle`（倒三角形 2 上弦 + 1 下弦，默认）、`rectangle`（矩形 2 上弦 + 2 下弦）、`upright_triangle`（正三角形 1 上弦 + 2 下弦）；双下弦截面支持 `cableLayout=single`（单索 + V 形双撑杆）或 `double`（双索 + 竖向双撑杆）。`archRise` 为上弦起拱矢高，`trussDepth`/`endTrussDepth` 为跨中/端部桁架高度，`cableSag` 为下弦索垂度，`strutInterval` 为撑杆节间步距；`strutStyle` 支持 `vertical`（竖向直撑杆，默认）或 `v_shape`（面内 V 字型斜撑，上端张开 `vStrutSpanPanels` 个节间，默认 2）。下弦索支持 `continuousSlidingCable=false`（默认分段普通索）或 `true`（多节点滑动连续索，建议与 `strutStyle=v_shape` 配合使用），默认 `cableAnalysisType=1`（按预拉力 `cablePrestress` 反算弹性原长），撑杆为 type1 二力杆。支持单榀或多榀沿 Y 并列（`trussCount`、`trussSpacing`、`includeLongitudinalTies`、`includeLowerTies`、`roofBracingMode=end_bays|all_bays|none`）；支座 `supportMode` 默认 `pinned_roller`（一端固定铰 + 一端滑动铰形成自平衡体系）；分组为 `上弦`、`下弦`、`横隔`、`腹杆`、`纵向系杆`、`屋面支撑`（梁）与 `下弦索`、`撑杆`（索杆）。
- 边界环梁：`template.create_cable_net`（仅椭圆边界）、`template.create_cable_dome`、`template.create_cable_truss` 都支持 `includeRingBeam=true`。选中后边界/外环节点成为环梁内弦，模板生成管桁架环梁并把支座从边界移到环梁下弦；索网鞍形边界的环梁为空间曲面。环梁参数：`ringBeamShape` triangle|rhombus、`ringBeamWidth`、`ringBeamHeight`、`ringBeamDiagonals`、`ringBeamSectionSpacing`（横隔框目标平面间距；>0 时在相邻索节点弦上按 round(弦长/间距) 等分插入中间截面，索节点始终落在截面上、环梁比索节点更密；0=每个索节点一道截面），或嵌套 `ringBeam` 对象。矩形索网不支持环梁（忽略该设置）。
- 输电塔、输电线路、铁塔+导线使用 `template.create_transmission_line`：塔沿 +X 等档距布置（`towerCount`、`spanLength`，`elevationStep` 为相邻塔基高差），塔身/曲臂/横担/地线支架为梁单元（主材 `leg*`、辅材 `brace*` 两套材料，默认 L125x10 / L63x5 角钢等效参数），导线与地线为索单元，中间塔用 V 型悬垂串、首末塔用水平耐张串（二力杆 type1）。`towerType`：`cup` 酒杯型（单回路三相水平，`headHeight` 为曲臂高度，`nominalHeight` 即横担下平面标高）、`cat_head` 猫头型（单回路三角排列，`crossarmLength` 为下横担半长，`headHeight` 为塔头高度）、`drum` 鼓型（双回路每侧三相，`crossarmLength` 为中横担半长，`headHeight` 为导线层间距）。`conductorTension`/`groundWireTension` 未给定时按标准档悬链线由 `conductorSag`/`groundWireSag` 与自重反算；索节点取离散悬链线，初始即与自重平衡；`cableSegmentLength` 为索单元目标长度（默认 5 m，300 m 档约 60 段；`cableSegments>0` 可强制每档段数）。`cableAnalysisType` 默认 `1`（按张力反算原长的弹性索，可直接做静力/动力分析），`0` 为恒力初始力（仅用于找形，需 `lm_membrane`）。塔与长索刚度相差悬殊，为该模型建静力/动力分析任务时设 `solverAlgorithm=damped_newton`（界面“快速”），默认 improved_lm 收敛很慢。用户只说“输电塔/输电线路”时，可默认酒杯型 3 基、档距 300 m、呼高 30 m。
- 建筑用半胶囊型充气膜结构使用 `template.create_inflatable_capsule`；只有识别到充气膜/半胶囊建模意图时才加载详细参数包。
