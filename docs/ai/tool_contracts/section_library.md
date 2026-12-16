# Section Library Tool Contracts

## 查询圆管库

```json
{
  "tool": "section.query_tube_library",
  "parameters": {
    "keyword": "space_frame",
    "limit": 50
  }
}
```

## 选择圆管截面

```json
{
  "tool": "section.select_tube",
  "parameters": {
    "memberRole": "beam",
    "memberLength": 6.0,
    "axialForce": 100000,
    "bendingMoment": 20000,
    "allowableStress": 160000000,
    "safetyFactor": 1.0,
    "keyword": "space_frame",
    "limit": 10
  }
}
```

## 应用梁圆管截面

```json
{
  "tool": "section.apply_tube_to_beams",
  "parameters": {
    "beamElementIds": [1, 2],
    "sectionName": "CHS 100x4.0"
  }
}
```

## 应用线单元圆管截面

```json
{
  "tool": "section.apply_tube_to_line_elements",
  "parameters": {
    "lineElementIds": [1, 2],
    "sectionName": "CHS 80x4.0",
    "role": "Strut"
  }
}
```

## 查询索库

```json
{
  "tool": "section.query_cable_library",
  "parameters": {
    "keyword": "cable",
    "limit": 50
  }
}
```

## 选择索截面

```json
{
  "tool": "section.select_cable",
  "parameters": {
    "memberRole": "cable",
    "axialForce": 100000,
    "allowableStress": 160000000,
    "safetyFactor": 2.0,
    "keyword": "cable",
    "limit": 10
  }
}
```

## 应用索截面

```json
{
  "tool": "section.apply_cable_to_line_elements",
  "parameters": {
    "lineElementIds": [1, 2],
    "sectionName": "Cable-15.2",
    "role": "Cable"
  }
}
```

## 查询当前截面分配

优先使用专用汇总工具：

```json
{
  "tool": "query.section_assignments",
  "parameters": {
    "targetTypes": ["beam", "line"],
    "includeMembers": true,
    "includeParameters": true,
    "limit": 5000
  }
}
```

只核对少量构件时使用精准模型查询：

```json
{
  "tool": "query.model_items",
  "parameters": {
    "itemTypes": ["beamElements", "elements"],
    "beamElementIds": [1, 2],
    "lineElementIds": [10, 11],
    "includeSections": true,
    "limit": 100
  }
}
```

规则：

- 截面应用工具只接收目标 ID、截面名和可选 `role`。
- 不要向截面应用工具传 `analysisType`、`forceValue`、`initialStrain` 或 `restLength`。
- 索截面替换写入建模模型。Type0 保持当前 `forceValue`；Type1 自动更新 `initialStrain`，尽量保持 `E*A*initialStrain` 不变。
