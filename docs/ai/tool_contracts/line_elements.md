# Line Element Tool Contracts

创建 type1 索/杆线单元。type1 只输入 `initialStrain`，不要输入 `restLength`；程序按当前几何长度自动换算原长。

```json
{
  "tool": "model.create_line_elements",
  "parameters": {
    "elements": [
      {
        "role": "Cable",
        "analysisType": 1,
        "subnodeIds": [1, 2],
        "E": 160000000000,
        "A": 0.0001,
        "initialStrain": 0.0,
        "density": 7850
      }
    ]
  }
}
```

创建 type0 线单元。type0 只输入 `forceValue`，不要输入 `initialStrain` 或 `restLength`。

```json
{
  "tool": "model.create_line_elements",
  "parameters": {
    "elements": [
      {
        "role": "Cable",
        "analysisType": 0,
        "subnodeIds": [1, 2],
        "E": 160000000000,
        "A": 0.0001,
        "forceValue": 100000,
        "density": 7850
      }
    ]
  }
}
```

线单元 `role` 只允许：

- `"Cable"`：索。
- `"Strut"`：杆/撑杆。

修改线单元：

```json
{
  "tool": "model.update_line_elements",
  "parameters": {
    "lineElementIds": [1, 2],
    "analysisType": 1,
    "initialStrain": 0.001
  }
}
```

`model.update_line_elements` 必须传顶层非空数组 `lineElementIds`。不要传 `elementId`、`elementIds`、`ids`、`selected` 或 `selection`；如果用户说当前选择，先调用 `query.selection` 并使用返回的 `lineElementIds`。

连续索：

- 普通拉索合并成连续索前，目标必须都是 `role="Cable"` 的线单元。
- 不要把杆、梁或其他线单元混入连续索合并。
- 普通单元 `segmentIndex` 使用 `0`。
