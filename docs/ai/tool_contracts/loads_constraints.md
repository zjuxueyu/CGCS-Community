# Loads And Constraints Tool Contracts

## 荷载组

查询或创建荷载组：

```json
{"tool":"load.query_groups","parameters":{}}
```

```json
{"tool":"load.create_group","parameters":{"name":"恒荷载"}}
```

分析任务和截面选配必须使用明确的荷载组 ID。用户只给出工况名或荷载组名时，先调用 `load.query_groups`。

## 点荷载

```json
{
  "tool": "load.create_point_loads",
  "parameters": {
    "loads": [
      {"name": "P1", "targetSubnodeId": 1, "groupName": "活荷载", "fx": 0, "fy": 0, "fz": -1000}
    ]
  }
}
```

## 线/梁均布荷载

```json
{
  "tool": "load.create_line_loads",
  "parameters": {
    "loads": [
      {"name": "q1", "targetKind": "beam", "targetElementId": 1, "groupName": "风荷载", "px": 0, "py": 0, "pz": -2000}
    ]
  }
}
```

`targetKind` 为 `"line"` 或 `"beam"`。

## 拟合面荷载

```json
{
  "tool": "load.create_fitted_surface_loads",
  "parameters": {
    "loads": [
      {"name": "snow", "targetSubnodeIds": [1, 2, 3, 4], "groupName": "雪荷载", "px": 0, "py": 0, "pz": -1000}
    ]
  }
}
```

`SurfaceLoad` 是荷载，不是膜刚度；真实膜材刚度优先用 `membrane.create_patches`（`model.create_membrane_elements` 仅用于逐个给定三角形）。

## 温度荷载

`load.create_temperature_loads` 的目标字段写死为类型化编号数组/范围：
- 梁单元：`beamElementIds`、`beamElementIdRanges`
- 线单元：`lineElementIds`、`lineElementIdRanges`
- 范围必须写成闭区间数组 `[[start,end], ...]`，例如 `[[1,1000]]`。
- 不要使用旧字段 `targets`、`targetKind`、`targetElementId`、`targetElementIds`。

```json
{
  "tool": "load.create_temperature_loads",
  "parameters": {
    "loads": [
      {
        "name": "temperature",
        "groupName": "温度荷载",
        "deltaTemperature": 30,
        "thermalExpansionCoefficient": 1.2e-5,
        "beamElementIds": [2, 3],
        "lineElementIds": [10, 11],
        "beamElementIdRanges": [[100, 1000]],
        "lineElementIdRanges": [[2000, 2500]]
      }
    ]
  }
}
```

温度荷载是荷载组对象，不永久修改构件初应变或原长。`deltaTemperature > 0` 表示升温，等效自由原长增加；受约束升温倾向产生压力，降温倾向产生拉力。同一目标有多个激活温度荷载时，按模型存储顺序后者覆盖前者。

## 充气压力荷载

恒定压差荷载：

```json
{
  "tool": "load.create_inflation_loads",
  "parameters": {
    "loads": [
      {
        "name": "air pressure",
        "groupName": "充气荷载",
        "targetGasChamberSeedElementId": 101,
        "pressureMode": "constant_pressure",
        "initialGaugePressure": 2.5,
        "pressureUnit": "kPa",
        "closureMode": "closed_surface",
        "reverseDirection": false
      }
    ]
  }
}
```

规则：

- 充气荷载只支持 type1 膜。
- `targetGasChamberSeedElementId` 会自动扩展到公共边连通的整个 type1 膜气室。
- 压力通过体积势能参与求解，不是固定节点力。

## 支座和运动学约束

```json
{
  "tool": "constraint.create_supports",
  "parameters": {
    "supports": [
      {"targetSubnodeId": 1, "fixX": true, "fixY": true, "fixZ": true}
    ]
  }
}
```

```json
{
  "tool": "constraint.create_kinematic",
  "parameters": {
    "constraints": [
      {"type": "spherical", "subnodeIds": [1, 2]}
    ]
  }
}
```

约束引用 `subnodeId`，不是广义 `nodeId`。

运动副可选填非负刚度，默认值为 0。移动副使用 `slidingStiffness`（N/m），转动副使用 `rotationalStiffness`（N·m/rad），圆柱副可以同时使用两者。球副的 `rotationalStiffness` 对三个转动方向相同，两端须有转动自由度。弹簧以初始构型为零位。`constraint.update` 只改刚度时可省略锚点，未指定的刚度保持原值。

```json
{
  "tool": "constraint.update",
  "parameters": {
    "constraints": [
      {"id": 3, "slidingStiffness": 200, "rotationalStiffness": 40}
    ]
  }
}
```
