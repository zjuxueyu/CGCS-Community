# Model Query Tool Contract

本文件说明 `query.model_items` 和 `query.find_items` 的精确输入和返回字段。需要查询截面汇总时优先使用 `query.section_assignments`；需要查询后处理位移、内力或应力时使用 `post.read_result_steps`。

按条件筛选对象（“z 大于 10 的节点”“所有 Cable 索”“跨中的梁”“没有支座的子节点”）时，优先使用 `query.find_items` 在服务端过滤拿 id，再把 id 传给 `query.model_items` 或更新/截面/荷载工具；不要先全量拉取再自行过滤。

## `query.model_items`

用途：读取当前建模模型中的节点、子节点、线/膜单元、梁单元、荷载、约束和超单元明细。

固定 JSON：

```json
{
  "tool": "query.model_items",
  "parameters": {
    "limit": 5000,
    "itemTypes": ["nodes", "subnodes", "elements", "beamElements"],
    "nodeIds": [1],
    "subnodeIds": [101],
    "lineElementIds": [1],
    "beamElementIds": [1],
    "pointLoadIds": [1],
    "lineLoadIds": [1],
    "surfaceLoadIds": [1],
    "constraintIds": [1],
    "superElementIds": [1],
    "includeSections": true
  }
}
```

输入规则：

- `limit` 默认 `200`，最大 `5000`，按每一种返回数组分别限制，不是总数限制。
- 不传 `itemTypes` 时返回所有对象类型。
- 传具体 ID 数组时，只返回这些 ID；ID 数组为空表示该类型不过滤 ID。
- 传了具体 ID 数组时，即使 `itemTypes` 没包含该类型，也会返回对应对象。
- `includeSections` 默认 `true`；设为 `false` 时，线/膜单元和梁单元不返回截面库字段。

`itemTypes` 可用值：

```text
nodes
subnodes
elements
beamElements
pointLoads
lineLoads
surfaceLoads
constraints
superElements
```

规则：

- `itemTypes` 必须使用上面列出的精确字符串。
- 不支持别名、大小写变体、横线变体、下划线变体或复数简写。
- 错误示例：`lineElements`、`lines`、`beams`、`beam_elements`、`point_loads`。
- 线单元在返回里属于 `elements`；梁单元才属于 `beamElements`。

## 返回根对象

```json
{
  "limit": 5000,
  "limitAppliesPerItemType": true,
  "includeSections": true,
  "nodes": [],
  "subnodes": [],
  "elements": [],
  "beamElements": [],
  "pointLoads": [],
  "lineLoads": [],
  "surfaceLoads": [],
  "constraints": [],
  "superElements": []
}
```

## `nodes[]`

```json
{
  "id": 1,
  "name": "Node 1",
  "kind": "single",
  "mass": 0.0
}
```

规则：

- `nodeId` 是广义节点 ID，只用于节点更新、节点删除、节点合并等节点级操作。
- 单元、荷载、约束和超单元使用 `subnodeId`。

## `subnodes[]`

```json
{
  "id": 101,
  "ownerNodeId": 1,
  "x": 0.0,
  "y": 0.0,
  "z": 0.0,
  "active": true
}
```

规则：

- `ownerNodeId` 是所属广义节点。
- `x/y/z` 是当前建模子节点坐标。

## `elements[]`

`elements` 是普通单元数组，可能包含索、杆、膜等，不等于“杆单元”。判断类型时结合 `family`、`role`、`analysisType` 和节点数量。

```json
{
  "id": 1,
  "name": "Element 1",
  "family": "Line",
  "role": "Cable",
  "analysisType": 1,
  "subnodeIds": [101, 102],
  "stiffness": 1000000.0,
  "activeInput": {},
  "initialStrain": 0.001,
  "elasticModulus": 200000000000.0,
  "area": 0.0001,
  "density": 7850.0,
  "sectionLibraryKind": "tube",
  "sectionName": "O-100",
  "sectionParameters": {}
}
```

字段规则：

- 线单元 `role` 只允许 `"Cable"` 或 `"Strut"`。
- 非膜单元返回 `activeInput`。
- 非膜单元 `analysisType == 0` 时返回 `forceValue`。
- 非膜单元 `analysisType != 0` 时返回 `initialStrain`。
- `initialStrain` 是由当前几何长度和内部 `restLength` 反算得到；`query.model_items` 不返回 `restLength`。
- 膜单元返回 `forceValue`，不按线单元初应变逻辑解释。
- `elasticModulus`、`area`、`density` 是当前写入模型的物理参数。
- `includeSections=true` 时返回 `sectionLibraryKind`、`sectionName`、`sectionParameters`。

## `beamElements[]`

```json
{
  "id": 1,
  "name": "Beam 1",
  "startSubnodeId": 101,
  "endSubnodeId": 102,
  "E": 200000000000.0,
  "A": 0.001,
  "Iy": 0.000001,
  "Iz": 0.000001,
  "J": 0.000001,
  "density": 7850.0,
  "sectionLibraryKind": "h",
  "sectionName": "H-300",
  "sectionParameters": {},
  "enabled": true
}
```

字段规则：

- 梁端点字段是 `startSubnodeId` 和 `endSubnodeId`。
- 梁刚度字段名是 `E`、`A`、`Iy`、`Iz`、`J`，不要写成 `elasticModulus`、`area`、`inertiaY`、`inertiaZ`。
- `includeSections=true` 时返回 `sectionLibraryKind`、`sectionName`、`sectionParameters`。

## `pointLoads[]`

```json
{
  "id": 1,
  "name": "Point Load 1",
  "targetSubnodeId": 101,
  "groupId": 1,
  "force": {"x": 0.0, "y": 0.0, "z": -1000.0}
}
```

## `lineLoads[]`

```json
{
  "id": 1,
  "name": "Line Load 1",
  "groupId": 1,
  "targetKind": "beam",
  "targetElementId": 1,
  "load": {"x": 0.0, "y": 0.0, "z": -1000.0},
  "referenceLength": 2.5
}
```

规则：

- `targetKind` 为 `"beam"` 或 `"line"`。

## `surfaceLoads[]`

```json
{
  "id": 1,
  "name": "Surface Load 1",
  "groupId": 1,
  "targetSubnodeIds": [101, 102, 103],
  "load": {"x": 0.0, "y": 0.0, "z": -1000.0},
  "referenceArea": 10.0,
  "projectedHullSubnodeIds": [101, 102, 103]
}
```

## `constraints[]`

```json
{
  "id": 1,
  "name": "Support 1",
  "type": "support",
  "subnodeIds": [101],
  "fixX": true,
  "fixY": true,
  "fixZ": true
}
```

限制：

- `query.model_items` 只返回约束基础信息和三向固定状态。
- 复杂约束的全部内部参数不在此工具中完整展开。

## `superElements[]`

```json
{
  "id": 1,
  "name": "Super Element 1",
  "subnodeIds": [101, 102],
  "enabled": true,
  "matrixRows": 6,
  "matrixCols": 6,
  "referenceCoords": [
    {"x": 0.0, "y": 0.0, "z": 0.0}
  ]
}
```

## 常见用法

只核对少量线/梁单元截面：

```json
{
  "tool": "query.model_items",
  "parameters": {
    "itemTypes": ["elements", "beamElements"],
    "lineElementIds": [10, 11],
    "beamElementIds": [1, 2],
    "includeSections": true,
    "limit": 100
  }
}
```

只查约束：

```json
{
  "tool": "query.model_items",
  "parameters": {
    "itemTypes": ["constraints"],
    "limit": 5000
  }
}
```

只查节点坐标：

```json
{
  "tool": "query.model_items",
  "parameters": {
    "itemTypes": ["subnodes"],
    "subnodeIds": [101, 102],
    "limit": 100
  }
}
```

## 禁止误用

- 不要用 `query.model_items` 读取位移、内力、应力、模态、稳定性特征值等后处理结果。
- 用户问“应力 / 最大应力 / 构件应力 / 梁最大组合应力”时，使用 `post.read_result_steps` 并设置 `includeElementStress=true`。
- 用户只问截面分配汇总时，优先使用 `query.section_assignments`。
- 不要把 `elements[]` 直接当作杆件列表；必须检查 `role`、`family` 或其他上下文字段。

## `query.find_items`

用途：按空间范围、属性和拓扑条件在服务端筛选模型对象，只返回命中 id、数量和包围盒。适合“z>10 的节点”“所有 Cable”“靠近某点的构件”“最长的 10 根索”“未被引用的悬空子节点”这类任务。

固定 JSON（所有筛选参数都可选，只传需要的）：

```json
{
  "tool": "query.find_items",
  "parameters": {
    "itemType": "subnodes",
    "xMin": 0.0, "xMax": 10.0,
    "yMin": 0.0, "yMax": 10.0,
    "zMin": 5.0, "zMax": 20.0,
    "nearPoint": [0.0, 0.0, 10.0],
    "nearRadius": 2.5,
    "spatialMode": "midpoint",
    "role": "Cable",
    "analysisType": 1,
    "sectionName": "O-100",
    "sectionNameContains": "O-",
    "enabled": true,
    "lengthMin": 0.5, "lengthMax": 12.0,
    "touchesSubnodeIds": [101, 102],
    "onlyFree": false,
    "hasConstraint": false,
    "direction": [0.0, 0.0, 1.0],
    "maxAngleDeg": 10,
    "groupNames": ["网架"],
    "groupIds": [3],
    "sortBy": "z",
    "order": "desc",
    "take": 10,
    "limit": 1000,
    "includeDetails": false
  }
}
```

输入规则：

- `itemType` 必填，只允许 `subnodes`、`nodes`、`lineElements`、`beamElements`、`membraneElements`。注意这里与 `query.model_items` 的 `itemTypes` 值不同：本工具用 `lineElements` 表示线单元、`membraneElements` 表示膜单元。
- 空间条件：`xMin/xMax/yMin/yMax/zMin/zMax` 单边可省；`nearPoint`（`[x,y,z]`）与 `nearRadius` 必须成对出现。单位 SI（m）。
- `spatialMode` 只对线/梁/膜生效：`midpoint`（默认，取形心）、`anyEndpoint`（任一端点命中即算）、`allEndpoints`（全部端点都要命中）。子节点/节点忽略此参数。
- 属性条件按对象类型生效：`role`（`Cable`/`Strut`）仅线单元；`analysisType` 仅线/膜单元；`sectionName`（精确，忽略大小写）与 `sectionNameContains`（包含，忽略大小写）用于线单元和梁；`enabled` 仅梁；`lengthMin`/`lengthMax` 仅线/梁。
- 拓扑条件：`touchesSubnodeIds` 命中任一端点/角点的线、梁、膜；`onlyFree=true` 只返回未被任何线/梁/膜/超单元引用的子节点；`hasConstraint`（true/false）按子节点是否被约束引用过滤。
- 方向条件（仅线/梁）：`direction`（`[x,y,z]`）配 `maxAngleDeg`（默认 10），构件首末端点连线与该方向的夹角不超过此角即命中，正反方向同等看待。竖直的柱用 `direction:[0,0,1]`；沿 x 的构件用 `[1,0,0]`。
- 分组条件：`groupNames`（名称，忽略大小写）/ `groupIds`，多个取并集。线/膜单元按单元组、梁按梁组、`nodes` 按节点组过滤；`subnodes` 不支持。名称找不到时返回失败并在 `availableGroups` 中列出可用分组。
- `sortBy`（`x`/`y`/`z`/`length`）+ `order`（`asc` 默认 / `desc`）+ `take` 组合可以做“z 最高的 N 个节点”“最长的 N 根索”。`length` 对子节点/节点/膜无意义。
- `limit` 默认 1000，最大 20000，超出时 `truncated=true`。
- `includeDetails=true` 时额外返回前 200 项的 `id/position/length`；需要完整字段时把返回的 id 传给 `query.model_items`。

返回：

```json
{
  "itemType": "subnodes",
  "matchedCount": 42,
  "returnedCount": 42,
  "truncated": false,
  "subnodeIds": [101, 102],
  "bounds": {"min": [0.0, 0.0, 5.0], "max": [9.5, 10.0, 18.2]},
  "details": []
}
```

- id 数组的 key 随 `itemType` 变化：`subnodeIds` / `nodeIds` / `lineElementIds` / `beamElementIds` / `membraneElementIds`，可直接传给对应的更新、截面、荷载、约束或选择工具。
- `bounds` 是命中对象代表点的包围盒，可用来先探明模型范围再细化条件（例如先无条件查一次拿 `bounds`，再用 `zMin=bounds.max.z-0.01` 找顶层节点）。

常见用法：

```json
{"tool": "query.find_items", "parameters": {"itemType": "subnodes", "zMin": 10.0}}
```

```json
{"tool": "query.find_items", "parameters": {"itemType": "lineElements", "role": "Cable", "sortBy": "length", "order": "desc", "take": 10, "includeDetails": true}}
```

```json
{"tool": "query.find_items", "parameters": {"itemType": "subnodes", "hasConstraint": false, "zMax": 0.001}}
```

禁止误用：

- 不要用它读取截面参数、荷载值等完整字段；它只做筛选，明细用 `query.model_items`。
- 不要在需要后处理结果（位移/内力/应力）过滤时使用；它只按建模几何与属性过滤。
