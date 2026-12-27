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

## 轴向弹簧与阻尼器

用 `model.set_spring` 创建或编辑一个两点弹簧。创建须传 `subnodeIds` 数组（两端子节点编号），省略 `elementId`。编辑时传已有弹簧的 `elementId` 和待改字段，可重选两端。参数均在顶层，单位为 m、N、kg、s。

- `mode` 可选 `bilateral` 双向弹簧、`compression` 压簧、`tension` 拉簧或 `damper` 纯阻尼器。`name` 可选。
- `stiffness` 为 N/m，默认 1000。`freeLength` 为自由长度，默认安装长度。也可改填 `initialExtension`，数值为安装长度减自由长度，压缩时取负。
- `curve` 是按伸长严格递增的 [伸长 m, 拉力 N] 数对数组，含 [0,0]。压簧取负伸长和负力，拉簧取正值。分段线性插值，端段线性外推。曲线优先。恢复线性时传 `curve:[]` 和 `stiffness`。
- `damping` 用 N·s/m，`mass` 用 kg。纯阻尼器需要正阻尼，省略刚度、初伸长、自由长度、限位和曲线。切换到纯阻尼器会清除原弹性和限位设置。
- `solidLength` 是压并长度，零关闭。启用时须小于自由长度并设置正 `stopStiffness`，单位 N/m。
- `coilDiameter` 为线圈外径，`wireDiameter` 为圆丝直径或矩形丝轴向厚度，`wireWidth` 为矩形丝径向宽度（零为圆丝），`turns` 为 1 到 500 的整数。
- `model.list_springs` 可按 `elementId` 查询单根，或用 `offset`、`limit` 分页。核对 `springs` 中的 `installedLength`、`initialExtension`、`initialForce` 和 `energy`。`initialForce` 以拉为正，在零轴向速度下计算。
- 用支座或关节驱动弹簧端点。弹簧与阻尼器不参与索原长驱动或断索。

例如，先建立带压并限位的非线性压簧。以下节点号和单元号仅作示例，按当前工程查询结果替换。

```json
{"tool":"model.set_spring","parameters":{"subnodeIds":[3,4],"mode":"compression","freeLength":0.15,"curve":[[-0.02,-70],[-0.01,-25],[0,0]],"solidLength":0.06,"stopStiffness":200000}}
```

然后用返回的单元号修改阻尼并复核。

```json
{"tool":"model.set_spring","parameters":{"elementId":7,"damping":2.5}}
```
```json
{"tool":"model.list_springs","parameters":{"elementId":7}}
```
