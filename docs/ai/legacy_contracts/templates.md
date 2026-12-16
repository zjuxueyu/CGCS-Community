### Templates

Use templates for common structures instead of manually creating every node and member.

```json
{
  "tool": "template.create_space_frame",
  "parameters": {
    "kind": "flat",
    "name": "Flat space frame",
    "spanX": 10,
    "spanY": 10,
    "divisionsX": 10,
    "divisionsY": 10,
    "depth": 0.8,
    "doubleLayer": true,
    "denseGridLayer": "upper",
    "includeDiagonals": true,
    "includeSupports": true,
    "supportMode": "corners",
    "E": 206000000000,
    "A": 0.0001,
    "Iy": 1e-8,
    "Iz": 1e-8,
    "J": 1e-8,
    "density": 7850,
    "poissonRatio": 0.3
  }
}
```

柱面网架使用同一个工具，把 `kind` 设为 `cylindrical`。`spanX` 是圆弧弦向水平跨度，`spanY` 是柱面轴向长度，`rise` 是跨中矢高；弦向节点沿圆弧等分。通常只传 `rise`，程序自动计算圆柱半径。双层柱面网架的下弦按同心内圆柱面生成，`depth` 表示径向厚度，不是简单竖向平移。

```json
{
  "tool": "template.create_space_frame",
  "parameters": {
    "kind": "cylindrical",
    "name": "Cylindrical space frame",
    "spanX": 30,
    "spanY": 60,
    "divisionsX": 12,
    "divisionsY": 20,
    "depth": 1.2,
    "rise": 6,
    "doubleLayer": true,
    "denseGridLayer": "upper",
    "includeDiagonals": true,
    "includeSupports": true,
    "supportMode": "edges",
    "E": 206000000000,
    "A": 0.0001,
    "Iy": 1e-8,
    "Iz": 1e-8,
    "J": 1e-8,
    "density": 7850,
    "poissonRatio": 0.3
  }
}
```

球面网架必须使用 `template.create_space_frame`，把 `kind` 设为 `spherical`，并设置 `doubleLayer=true`、`includeDiagonals=true`。`spanX` 和 `spanY` 是水平投影尺寸，`rise` 是中心矢高；节点在两个方向按球面角度分布，减小直接平面投影带来的边部网格挤压。双层球面网架的下弦按同心内球面生成，`depth` 表示径向厚度，不是简单竖向平移；程序会按每个网格单元生成斜腹杆。

不要用 `template.create_spherical_lattice_shell` 创建球面网架。它只用于单层球面网壳，没有下弦节点，也不会生成斜腹杆。

```json
{
  "tool": "template.create_space_frame",
  "parameters": {
    "kind": "spherical",
    "name": "Spherical space frame",
    "spanX": 30,
    "spanY": 30,
    "divisionsX": 12,
    "divisionsY": 12,
    "depth": 1.2,
    "rise": 6,
    "doubleLayer": true,
    "denseGridLayer": "upper",
    "includeDiagonals": true,
    "includeSupports": true,
    "supportMode": "edges",
    "E": 206000000000,
    "A": 0.0001,
    "Iy": 1e-8,
    "Iz": 1e-8,
    "J": 1e-8,
    "density": 7850,
    "poissonRatio": 0.3
  }
}
```

曲线网格网架使用 `template.create_curve_grid_frame`。它适用于波浪形、起拱型、斜面型、折线型等由一条曲线或折线沿直线方向平移得到的网架。AI 先根据用户需求生成 `curvePoints`，工具再按曲线弧长重采样、沿 `widthDirection` 建上弦直线网格。该工具默认且只生成双层正放四角锥网架：下弦节点位于上弦网格单元中心，并沿当前曲线分段切线与宽度方向确定的局部法向下偏 `depth`；`layerOffsetDirection` 只用于选择下偏一侧和退化兜底。每个下弦中心节点连接上弦四角。上下弦内部不要生成平面内斜杆。

```json
{
  "tool": "template.create_curve_grid_frame",
  "parameters": {
    "name": "Wave curve grid frame",
    "curvePoints": [
      [0, 0, 0],
      [5, 0, 1.5],
      [10, 0, 0],
      [15, 0, -1.5],
      [20, 0, 0]
    ],
    "width": 8,
    "widthDivisions": 4,
    "targetCurveGridLength": 2,
    "depth": 1.2,
    "widthDirection": [0, 1, 0],
    "layerOffsetDirection": [0, 0, -1],
    "centerWidth": true,
    "includeSupports": true,
    "supportMode": "curve_ends",
    "E": 206000000000,
    "A": 0.0001,
    "Iy": 1e-8,
    "Iz": 1e-8,
    "J": 1e-8,
    "density": 7850,
    "poissonRatio": 0.3
  }
}
```

```json
{
  "tool": "template.create_spherical_lattice_shell",
  "parameters": {
    "type": "kiewitt",
    "name": "Kiewitt shell",
    "span": 30,
    "rise": 5,
    "radialDivisions": 6,
    "circumferentialDivisions": 24,
    "frequency": 2,
    "includeSupports": true,
    "supportMode": "boundary",
    "E": 206000000000,
    "A": 0.0001,
    "Iy": 1e-8,
    "Iz": 1e-8,
    "J": 1e-8,
    "density": 7850,
    "poissonRatio": 0.3
  }
}
```

```json
{
  "tool": "template.create_cable_net",
  "parameters": {
    "type": "saddle",
    "name": "Saddle cable net",
    "boundaryShape": "ellipse",
    "spanX": 30,
    "spanY": 20,
    "divisionsX": 12,
    "divisionsY": 12,
    "riseX": 2,
    "sagY": 2,
    "carryingForce": 100000,
    "stabilizingForce": 100000,
    "carryingE": 160000000000,
    "carryingA": 0.0001,
    "stabilizingE": 160000000000,
    "stabilizingA": 0.0001,
    "includeSupports": true,
    "supportMode": "boundary"
  }
}
```

```json
{
  "tool": "template.create_cable_dome",
  "parameters": {
    "type": "sunflower",
    "name": "Sunflower cable dome",
    "span": 30,
    "rise": 3,
    "ringCount": 4,
    "sectorCount": 24,
    "initialForce": 100000,
    "cableE": 160000000000,
    "cableA": 0.0001,
    "strutE": 206000000000,
    "strutA": 0.001,
    "includeSupports": true,
    "supportMode": "boundary"
  }
}
```

Use `type="sunflower"` or `type="levy"` for Levy/葵花型索穹顶 and `type="rib_ring"` for rib-ring cable domes. Levy/sunflower rings are staggered circumferentially and include a short Geiger-style center strut.
