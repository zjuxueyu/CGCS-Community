# Beam Element Tool Contracts

创建梁单元：

```json
{
  "tool": "model.create_beam_elements",
  "parameters": {
    "beams": [
      {
        "startSubnodeId": 1,
        "endSubnodeId": 2,
        "E": 206000000000,
        "A": 0.003,
        "Iy": 0.000001,
        "Iz": 0.000001,
        "J": 0.000002,
        "density": 7850
      }
    ]
  }
}
```

修改梁单元：

```json
{
  "tool": "model.update_beam_elements",
  "parameters": {
    "beamElementIds": [1, 2],
    "E": 206000000000,
    "A": 0.003,
    "Iy": 0.000001,
    "Iz": 0.000001,
    "J": 0.000002,
    "density": 7850
  }
}
```

规则：

- 梁、框架、需要弯矩/弯曲刚度/梁端弯矩结果的构件必须使用梁单元。
- 梁端点用 `startSubnodeId` / `endSubnodeId`（子节点 ID），不是 `subnodeIds` 数组。
- `beamElementIds` 只能传梁单元 ID，不要混入线单元 ID。
- 如果使用截面库或截面选择弹窗生成梁截面，写入单元的截面信息应与手动建模截面格式一致，便于三维渲染和后续截面选配。
