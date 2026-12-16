# 通用几何构造器 geometry.build

`geometry.build` 用"参数化图元 + 网格划分 + 单元角色映射 + 节点焊接"一次性生成节点和索/杆/梁/膜单元。适合搭建各种单体或组合结构，避免逐个手写节点/三角形。

## 何时使用

- 用户要建一个几何形状（球、穹顶、圆柱、圆盘、环、平面、网壳、索网等）且没有对应的专用模板。
- 需要把多个基本形状拼成组合结构（如球 + 底部环梁 + 覆盖索）。
- 关键词：球形气球 / 充气球 / 穹顶 / 网壳 / 索网 / 圆柱膜 / 圆环 / 自定义形状 / 组合结构。

已有专用模板（网架 `template.create_space_frame`、网壳 `template.create_spherical_lattice_shell`、索穹顶、索网、半胶囊充气膜等）仍优先用于其对应的成品结构；`geometry.build` 面向新颖或组合形状。

## 顶层参数

```json
{
  "tool": "geometry.build",
  "parameters": {
    "name": "气球",
    "mergeTolerance": 0.0,
    "primitives": [ /* 一个或多个图元 */ ]
  }
}
```

- `name`：节点/单元命名前缀，可选。
- `mergeTolerance`：重合顶点焊接公差（m）。缺省或 0 时按整体包围盒自动取 `1e-6 × 最大尺寸`。组合结构靠它把不同图元的公共节点合并成同一个节点。
- `primitives`：图元数组，必填。

## 图元通用结构

```json
{
  "shape": "sphere",
  "transform": { "origin": [0,0,5], "rotate": [0,0,0], "scale": 1 },
  "element": "membrane",
  "edgeElement": "cable",
  "E": 1e9, "thickness": 0.001, "density": 1200, "poissonRatio": 0.3
}
```

- `transform.origin`：平移。`rotate`：欧拉角 XYZ（度）。`scale`：标量或 `[sx,sy,sz]`。
- `element`：该图元主单元类型 `membrane | cable | bar | beam`。
  - 曲面 + `membrane`：每个三角面成膜单元。
  - 曲面 + `cable/bar/beam`：用网格边成网壳杆件（无膜）。
  - 曲线 + `cable/bar/beam`：沿曲线成线/梁单元。
- `edgeElement`（仅曲面，可选）：在膜之外，额外沿网格边叠加 `cable/bar/beam`（膜面加边索/加劲肋）。

## 图元形状与参数

曲面：

- `sphere`：`radius`，`targetCount`（目标三角数，推断测地细分级）或 `subdivisions`(0–6)。测地均匀网格。
- `plane` / `rectangle`：`sizeX,sizeY`（或 `size`），`divisionsX,divisionsY`（或 `divisions`）。XY 平面矩形。
- `disk`：`radius`，`radialDivisions`，`circumferentialDivisions`。
- `cylinder`：`radius`，`height`，`axialDivisions`，`circumferentialDivisions`。侧面开口（不封顶底）。
- `cone`：`bottomRadius`（或 `radius`），`topRadius`(默认0)，`height`，`axialDivisions`，`circumferentialDivisions`。
- `dome` / `hemisphere`：`radius`，`sweepDeg`(默认90=半球)，`latDivisions`，`lonDivisions`。底面落在 z=0，顶点在 +Z。
- `torus`：`majorRadius`，`minorRadius`，`majorDivisions`，`minorDivisions`。

曲线：

- `segment` / `line`：`start[3]`，`end[3]`，`divisions`。
- `polyline`：`points[[x,y,z]...]`，`closed`(bool)，`divisions`(每段细分)。
- `circle`：`radius`，`divisions`（XY 平面闭合环）。
- `arc`：`radius`，`startDeg`，`endDeg`，`divisions`。
- `helix`：`radius`，`pitch`，`turns`，`divisionsPerTurn`。

## 材料参数

- 膜：`E`(Pa)、`thickness`(m)、`density`(kg/m³)、`poissonRatio`、`analysisType`（缺省 1 = 以生成时的形状为参考形状 + Eh；0 = 指定膜力 `forceValue`，N/m，建好后需要找形，见 membranes 指南）、`forceValue`。
- 索/杆：`cableE`/`E`、`cableA`/`A`、`density`、`analysisType`(1=初应变/0=已知力)、`initialStrain`、`forceValue`。
- 梁：`beamE`/`E`、`beamA`/`A`、`Iy`、`Iz`、`J`、`density`、`poissonRatio`。

## 示例

### 球形充气气球（三角膜均匀网格）

```json
{
  "tool": "geometry.build",
  "parameters": {
    "name": "气球",
    "primitives": [
      {
        "shape": "sphere", "radius": 4,
        "transform": { "origin": [0,0,4] },
        "element": "membrane",
        "E": 1e9, "thickness": 0.0005, "density": 1200, "poissonRatio": 0.3, "analysisType": 1
      }
    ]
  }
}
```

创建后如需充气内压，用 `load.create_inflation_load`（或对应工具）对生成的膜单元加内压。

### 组合：球膜 + 底部加劲环梁 + 覆盖索

```json
{
  "tool": "geometry.build",
  "parameters": {
    "name": "组合",
    "primitives": [
      { "shape": "sphere", "radius": 4, "transform": {"origin":[0,0,4]},
        "element": "membrane", "edgeElement": "cable",
        "E": 1e9, "thickness": 0.0005, "cableA": 8e-5, "initialStrain": 0.001 },
      { "shape": "circle", "radius": 4, "transform": {"origin":[0,0,0]},
        "element": "beam", "beamA": 2e-3, "Iy": 1e-6, "Iz": 1e-6, "J": 2e-6 }
    ]
  }
}
```

球面赤道节点与底环节点若坐标一致会被 `mergeTolerance` 焊接共享。

### 单层测地网壳（杆件）

```json
{
  "tool": "geometry.build",
  "parameters": {
    "name": "网壳",
    "primitives": [
      { "shape": "dome", "radius": 10, "sweepDeg": 60, "latDivisions": 8, "lonDivisions": 36,
        "element": "beam", "beamA": 3e-3, "Iy": 5e-6, "Iz": 5e-6, "J": 1e-5, "density": 7850 }
    ]
  }
}
```
