# 准静态分步驱动

每一步对当前驱动量求平衡，适合研究索杆原长、气室、关节或支座变化引起的平衡路径。研究速度、力矩、功率、跳跃等惯性响应时，用 `joint_drives` 指南中的 `analysis.create_dynamic_task`，时间单位为秒。

- `analysis.create_driven_task` 创建任务。`driverMode` 每次选一种，分别为 `line`、`air`、`joint`、`support`。
- `analysis.get_driven_task` 传 `taskId` 查询已有任务的驱动范围、求解设置与结果状态。读出值使用 SI 单位。
- `analysis.update_driven_task` 传 `taskId` 和要修改的创建字段。未给字段保留，范围数组整组替换。切换模式时提供相应的新数组。更新成功会清除旧结果。
- 新建或改完后，按用户要求用 `analysis.run_task` 求解，`post.read_result_steps` 读取分步数值。`stepCount` 支座模式取 2 到 10001 的整数，其他模式取 2 到 1000 的整数，默认 5。新建 `joint`、`support` 时若只给出 `endStep`，程序按最大的结束步推断步数，至少 2 步。`startStep` 默认 1，`endStep` 默认 `stepCount`，满足 `1 ≤ startStep ≤ endStep ≤ stepCount`。

## 关节与支座

先用 `query.model_items` 确认约束编号、类型和锚点。`constraintId` 是约束编号。以下示例中的编号需换成实际值，数组中同一约束只写一次。

```json
{
  "tool": "analysis.create_driven_task",
  "parameters": {
    "name": "转动与伸缩",
    "driverMode": "joint",
    "stepCount": 20,
    "drivenJointRanges": [
      {"constraintId":3,"endValue":30,"unit":"deg","startStep":1,"endStep":10},
      {"constraintId":4,"endValue":0.02,"unit":"m","startStep":11,"endStep":20}
    ]
  }
}
```

转动副自动取 `angle`，默认 rad，也可填 `unit="deg"`，角度范围为 [−π, π] rad。移动副自动取 `translation`，单位 m。`startValue` 默认为零，`endValue` 必填，两端不可同时为零。圆柱副和球副的多轴驱动请用动力时程。

```json
{"tool":"analysis.create_driven_task","parameters":{"driverMode":"support","stepCount":10,"drivenSupportRanges":[{"constraintId":6,"displacement":[0,0,-0.01]}]}}
```

`displacement` 给出支座在全局 X、Y、Z 方向的位移向量，单位 m。支座至少有一个固定平动方向，仅固定方向可施加非零位移。

## 线驱动

```json
{
  "tool": "analysis.create_driven_task",
  "parameters": {
    "name": "Line driven check",
    "driverMode": "line",
    "stepCount": 20,
    "drivenElementRanges": [
      {
        "elementId": 101,
        "segmentIndex": 0,
        "startDelta": 0,
        "endDelta": -0.1,
        "startStep": 1,
        "endStep": 20
      }
    ],
    "activeLoadGroupIds": [],
    "considerGroundContact": false,
    "frictionMode": "disabled",
    "globalFrictionMu": 0,
    "residualTolerance": 0.000001,
    "stepTolerance": 0.0000001,
    "maxIterations": 10000,
    "solverAlgorithm": "improved_lm",
    "autoResidualTolerance": true
  }
}
```

规则：

- `drivenElementRanges` 必须是非空数组。
- `startDelta` 和 `endDelta` 是相对该单元基准原长的变化量。
- `startStep` 和 `endStep` 定义生效步区间；普通线单元 `segmentIndex=0`。
- 摩擦模式（`frictionMode:"enabled"`）下连续索（type1、≥3 个子节点）**必须**用 `segmentIndex=k`（1..段数）指定驱动段，传 0 会被拒绝；其它单元的 `segmentIndex` 一律按 0 处理。ΔL 只作用在第 k 段，材料经接触点从相邻段滑进/滑出，所以 |ΔL| 可以超过这一段的初始原长；只要求滑移后每段实际原长为正，否则该步报"原长不为正"并跳过，应加密步数或减小 ΔL。不开摩擦时 `segmentIndex` 被忽略，ΔL 作用在整根索。

## 空气驱动：气量驱动

气量驱动用于封闭气体思想：每一步改变气室的参考体积差值 `ΔV`。AI 创建任务时不需要先创建充气荷载，直接选择气室即可。

```json
{
  "tool": "analysis.create_driven_task",
  "parameters": {
    "name": "Air volume driven",
    "driverMode": "air",
    "airDriveMode": "volume_delta",
    "stepCount": 20,
    "drivenInflationRanges": [
      {
        "chamberId": 1,
        "targetGasChamberSeedElementId": 101,
        "closureMode": "closed_surface",
        "startVolumeDelta": 0,
        "endVolumeDelta": 0.02,
        "startStep": 1,
        "endStep": 20,
        "externalPressure": 101325,
        "gasTemperature": 293.15,
        "volumeRegularization": 0,
        "reverseDirection": false
      }
    ],
    "solverAlgorithm": "improved_lm",
    "maxIterations": 10000
  }
}
```

## 空气驱动：压强驱动

压强驱动用于恒定压差思想：每一步改变气室的恒定压差。

```json
{
  "tool": "analysis.create_driven_task",
  "parameters": {
    "name": "Air pressure driven",
    "driverMode": "air",
    "airDriveMode": "pressure",
    "stepCount": 20,
    "drivenInflationRanges": [
      {
        "chamberId": 1,
        "targetGasChamberSeedElementId": 101,
        "closureMode": "closed_surface",
        "startGaugePressure": 0,
        "endGaugePressure": 5,
        "pressureUnit": "kPa",
        "startStep": 1,
        "endStep": 20,
        "reverseDirection": false
      }
    ],
    "solverAlgorithm": "improved_lm",
    "maxIterations": 10000
  }
}
```

规则：

- `driverMode:"air"` 使用 `drivenInflationRanges`，不要使用 `drivenElementRanges`。
- `targetGasChamberSeedElementId` 会自动扩展到公共边连通的 type1 膜气室。
- 也可以传 `targetMembraneElementIds` 显式指定气室膜单元。
- `airDriveMode:"volume_delta"` 使用 `startVolumeDelta/endVolumeDelta`。
- `airDriveMode:"pressure"` 使用 `startGaugePressure/endGaugePressure`，压力默认 Pa，可用 `pressureUnit:"kPa"`。
- 空气驱动任务内部按步生成临时充气荷载，不依赖现有荷载组工况。

## 运行和读取结果

创建任务后：

```json
{"tool":"analysis.run_task","parameters":{"taskId":1}}
```

查看每一步结果：

```json
{
  "tool": "post.read_result_steps",
  "parameters": {
    "taskId": 1,
    "includeNodes": true,
    "includeLineForces": true,
    "includeBeamForces": true,
    "maxItems": 100
  }
}
```

分析失败或不收敛时，先调用：

```json
{"tool":"diagnose.solve_failure","parameters":{"taskId":1,"includeResidualRanking":true}}
```

## 支座往返、滚轮接触和连续索

在驱动模拟选择支座位移，通过 analysis.create_driven_task 或 analysis.update_driven_task 传 driverMode=support。drivenSupportRanges 中的 constraintId 为已有支座编号，displacement 为世界坐标 X、Y、Z 三个分量，单位 m。只有支座约束的方向参与加载，其他方向保持自由。stepCount 是单程点数，returnToStart=true 时返回原路，含两个换向极限共 2×stepCount 帧。驱动步是路径顺序，不代表物理时间。

contactOptions 是同一任务的可选字段。profileContacts 和 pulleys 可单独或共同设置，含轮廓或滑轮时将分段索摩擦 frictionMode 设为 disabled。plane 是有序平面 XY、YZ、ZX、YX、ZY 或 XZ，默认 XY。轮廓 points 每行为基准构形下该平面的两个世界坐标，单位 m，随 rail 刚体运动。side=1 为沿点序的左侧，-1 为右侧。roller、rail 是刚体编号，rollerSite 是 roller 上已有的轮心子节点编号。radius 为半径 m，stiffness 为该处的法向罚刚度 N/m，mu 为该接触处的滑动摩擦系数。并联接触各自给定刚度。pulleys 关联 A–C–B 三子节点连续索，radius 为有效半径，side 相对 A→B 定向，三节点必须在同一指定平面。沿 Z 运动、向 Y 偏移的轮廓可用 ZY。

例如在已经具备相应节点、支座和索的模型中可调用以下工具。对象编号需先通过查询确定。
```json
{"tool":"analysis.create_driven_task","parameters":{"driverMode":"support","stepCount":101,"returnToStart":true,"drivenSupportRanges":[{"constraintId":2,"displacement":[0,0,0.14]}],"contactOptions":{"profileContacts":[{"rail":1,"roller":2,"rollerSite":9,"plane":"ZY","radius":0.0065,"stiffness":10000000,"mu":0.01806,"side":1,"points":[[-0.16,0.0735],[0,0.0735],[0.16,0.0735]]}],"pulleys":[{"elementId":1,"radius":0.012,"side":1,"plane":"ZY"}]}}}
```

使用 analysis.get_driven_task 的 pointOffset、pointLimit 和 nextPointOffset 读取完整轮廓，修改其他设置时省略 contactOptions 可保留原轮廓。使用 analysis.run_task 求解，再用 post.read_result_steps 读取 forceDisplacement=catalog 和 curve。支座位移默认选被驱动子节点的主位移分量和同轴支座对结构的反力。
