# 驱动模拟与动力效应

普通驱动默认逐步求静力平衡。需要考虑惯性和阻尼时，可在同一个驱动任务启用 `dynamicDrive.enabled`。对现有运动副使用电机反馈、力矩或功率时程控制，请参考 `joint_drives` 指南。

- `analysis.create_driven_task` 创建任务。`driverMode` 每次选一种，分别为 `line`、`air`、`joint`、`support`。
- `analysis.get_driven_task` 传 `taskId` 查询已有任务的驱动范围、求解设置与结果状态。读出值使用 SI 单位。
- `analysis.update_driven_task` 传 `taskId` 和要修改的创建字段。未给字段保留，范围数组整组替换。切换模式时提供相应的新数组。更新成功会清除旧结果。
- 新建或改完后，按用户要求用 `analysis.run_task` 求解，`post.read_result_steps` 读取分步数值。`stepCount` 支座模式取 2 到 10001 的整数，其他模式取 2 到 1000 的整数，默认 5。新建 `joint`、`support` 时若只给出 `endStep`，程序按最大的结束步推断步数，至少 2 步。`startStep` 默认 1，`endStep` 默认 `stepCount`，满足 `1 ≤ startStep ≤ endStep ≤ stepCount`。

## 考虑动力效应

`line`、`air`、`joint` 和 `support` 均可启用。用户要求为现有驱动加入动力效应时，先用 `analysis.get_driven_task` 查任务，保留原驱动对象和行程，更新 `dynamicDrive` 即可。例如让已有支座任务在 0.5 s 内完成单程，再花 0.5 s 返回。

```json
{"tool":"analysis.update_driven_task","parameters":{"taskId":1,"returnToStart":true,"dynamicDrive":{"enabled":true,"duration":0.5,"timeStep":0.001,"outputEveryNSteps":5,"massDamping":0.2,"smooth":true}}}
```

- `enabled` 默认 false。仅更新 `{"dynamicDrive":{"enabled":false}}` 可关闭动力效应，其余子字段会保留。
- `duration` 为单程时长，单位 s，默认 1。`returnToStart` 仅用于支座驱动，往返总时长为单程的两倍。
- `stepCount`、`startStep` 及 `endStep` 定义驱动路径的区间。启用动力效应时须满足起始步小于结束步。时间积分步长由 `timeStep` 指定，单位 s，默认 0.001，须为正且不超过单程时长。求解器向上取整积分步数并调小实际步长以准确到达单程末端。每程最多 1,000,000 个积分步。
- `outputEveryNSteps` 为正整数，默认 1。按该间隔保存积分结果，保留起点、换向点和终点，合计最多 100,000 帧。分析和导出按保存帧的实际秒数取值。
- `massDamping` 为质量比例阻尼系数，单位 1/s，非负，默认 0。`smooth` 默认为 true，采用五次平滑过渡。
- 启用动力效应时，分段滑索摩擦 `frictionMode` 须为 `disabled`。支座驱动可继续设置轮廓接触、轮廓摩擦系数和有限半径滑轮。
- 调用 `analysis.run_task` 运行，`post.read_result_steps` 读取保存帧。动力驱动每帧的 `time` 为秒，`kineticEnergy` 为 J。重开工程后仍可读取。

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

在驱动模拟选择支座位移，通过 analysis.create_driven_task 或 analysis.update_driven_task 传 driverMode=support。drivenSupportRanges 中的 constraintId 为已有支座编号，displacement 为世界坐标 X、Y、Z 三个分量，单位 m。只有支座约束的方向参与加载，其他方向保持自由。准静态时 stepCount 是单程点数，returnToStart=true 时返回原路，含两个换向极限共 2×stepCount 帧。启用 dynamicDrive 时按实际积分时间保存结果。

用 model.read_contacts 读取结构页的面接触与滑轮。用 model.set_contacts 设置，找形、静力、驱动与动力从同一模型继承。模型中显式保存的数组优先于旧任务同名数组，传 [] 主动清空，省略则不修改。旧工程可从任务提取至模型。profileContacts 和 pulleys 可单独或共同设置，含轮廓或滑轮时将分段索摩擦 frictionMode 设为 disabled。plane 是有序平面 XY、YZ、ZX、YX、ZY 或 XZ，默认 XY。轮廓 points 每行为基准构形下该平面的两个世界坐标，单位 m，随 rail 刚体运动。side=1 为沿点序的左侧，-1 为右侧。roller、rail 是刚体编号，rollerSite 是 roller 上已有的轮心子节点编号。radius 为半径 m，stiffness 为该处的法向罚刚度 N/m，mu 为该接触处的滑动摩擦系数。并联接触各自给定刚度。pulleys 关联 A–C–B 或 D–A–C–B–E 连续索。C 为轮心，五点索的 D–A 和 B–E 是直线段，全索共用一份原长和 EA。滑轮的 radius 为有效半径，side 相对 A→B 定向，A、C、B 必须在同一指定平面。沿 Z 运动、向 Y 偏移的轮廓可用 ZY。

例如在已经具备相应节点、支座和索的模型中可调用以下工具。对象编号需先通过查询确定。
```json
[{"tool":"model.set_contacts","parameters":{"profileContacts":[{"rail":1,"roller":2,"rollerSite":9,"plane":"ZY","radius":0.0065,"stiffness":10000000,"mu":0.01806,"side":1,"points":[[-0.16,0.0735],[0,0.0735],[0.16,0.0735]]}],"pulleys":[{"elementId":1,"radius":0.012,"side":1,"plane":"ZY"}]}},{"tool":"analysis.create_driven_task","parameters":{"driverMode":"support","stepCount":101,"returnToStart":true,"drivenSupportRanges":[{"constraintId":2,"displacement":[0,0,0.14]}]}}]
```

使用 model.read_contacts 的 pointOffset、pointLimit 和 nextPointOffset 读取完整轮廓。不可将带 pointCount 或 pointOffset 的预览片段写回。使用 analysis.run_task 求解，再用 post.read_result_steps 读取 forceDisplacement=catalog 和 curve。支座位移默认选被驱动子节点的主位移分量和同轴支座对结构的反力。

## 从图纸装配和点选接触面

用 geometry.create_roller_guide 从 upperFile（1010 移动件）、lowerFile（1215 固定件）两份 IGES 生成新工程 path，再用 project.open 打开。默认 downward=true，从上向下加载，Z 位移为负。两个支座的 fixedDofs 和 driveDofs 按 X、Y、Z、Rx、Ry、Rz 排列，true 表示约束，驱动端 Z 必须约束。可选 bistable、points（行程 mm 与力 N、能量 J 或轮心高度 mm）、input（force、energy、center）、mu、contactK、stepCount、autoContacts、contactMode（默认 surface，复现旧轮廓时设 analytic）、initialTravelMm（起始行程，默认 0）。

对现有模型先用 analysis.contact_faces 获取 bodyId 和工作面的 triangle（从 0 开始），也可用 bodyId、triangle、plane 查询单面。用 model.set_contacts 设置 profileContacts。每行给 rail、roller、plane、stiffness、mu 和 pick 对象，pick.master 是主刚体的三角形编号，pick.slave 是从刚体的三角形编号。pick.mode 默认 auto，自动判断主从面。要用三维面面接触时指定 surface，有限平面面积积分用 planar，复现旧滚轮轮廓用 analytic。有阻尼的平面撞击选 surface。旧 pick.planar 为 true 对应 planar。pick.reverse 反转主面法线。使用模型中的实际编号，选择几何面时省略 points、radius 和 rollerSite。profileContacts 整组替换时应同时保留其他接触对。改动网格后必须重新核对所选面。

三维面接触的操作顺序

1. 用 analysis.contact_faces 读取刚体，再给出 bodyId 和 triangle 查询某个面。省略 plane 时返回 kind、triangleCount 及可识别的半径、轴线或有效宽度。三角形编号从 0 开始。
2. 用 model.read_contacts 读取已有接触。model.set_contacts 的 profileContacts 整组替换，保留旧行，新增行示例如下。编号须取自当前模型。返回的 surfacePair 摘要不含网格坐标，保留 pick 即可从原网格重建。解析轮廓的分页 points 必须读全再提交。
```json
{"rail":1,"roller":2,"pick":{"master":28,"slave":15,"mode":"surface"},"stiffness":10000000,"mu":0.018,"dampingRatio":0.12}
```
3. 复查两面的种类、方向及范围，检查旧网格引用。刚度单位 N/m，按整个接触对计算，阻尼比仅对时间积分生效。显式接触独立于自动凸包开关，不能重复添加同一对面。用 analysis.run_task 运行。结果接触力作用在从体上，contact:从体ID:主体ID:行号 对应世界分量，末尾加 :normal 为法向力之和，行号从 0 开始。

导轨装配生成两个独立压簧与两个沿轴向运动的压盘。cableEA 以 N 输入，springKA、springKB 以 N/m 输入，0 表示由串联设计刚度 stiffness 和钢索柔度按左右等分反算。endMass 和 springMass 分别为单端压盘含螺杆、单只压簧的质量，单位 kg。弹簧为被动单元，请用支座或关节驱动端点。

含时间戳的驱动动画使用结果时间，view.animation 的 speed 可用 0.05 到 20 之间的任意数字。无时间戳的拟静力结果仍按帧播放。


## 滑轮索的预紧与接触动力

弹性索初应变 ε₀ = L / L₀ − 1，L 由两段切线、包角弧长和五点索可选的两段端直线组成。给定拉力 T 时取 ε₀ = T / EA。修改滑轮默认保持初应变，保留原长时传 preserveStrain=false。旧任务迁移时应保留原长。受压松弛的索不输出负拉力。

动力的自动刚体碰撞由 rigidBodyContact 开启。显式轮廓独立生效。静力和找形按显式接触对计算，单次平衡使用法向作用，多步静力按相邻收敛构形计算相对滑移。纯重力落锤用 analysis.create_dynamic_task 设置 analysisType=impact、startFromCurrentState=true、considerSelfWeight=true，保留初始间隙，无需附加冲击脉冲。
