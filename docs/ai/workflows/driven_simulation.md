# 旧版分步任务兼容接口

关节、同步索组、充气和支座统一按 `joint_drives` 工作流操作。用 `analysis.read_drives` 查可选对象及现有任务，`analysis.create_dynamic_task` 的 `analysisType="driven"` 创建，`analysis.update_drives` 修改。动力用 `totalTime`、`timeStep`，逐步静力用 `includeDynamics=false` 和 `driveStepCount`。可同时设置四类曲线。以下旧接口仅用于分步专有设置和已有脚本。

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
- `stepCount`、`startStep` 及 `endStep` 定义驱动路径的区间。启用动力效应时须满足起始步小于结束步。时间积分步长由 `timeStep` 指定，单位 s，默认 0.001，须为正且不超过单程时长。求解器向上取整积分步数并调小实际步长以准确到达单程末端。每程最多 1,000,000 个基础积分步。
- `autoContactTimeStep` 对应步长旁的“自动细分”，默认 true。罚函数接触根据刚度和有效质量细分时间步，输出间隔不变。动力统一接触不按刚度预先细分。仅更新 `{"dynamicDrive":{"autoContactTimeStep":false}}` 可关闭自动细分，仍计算接触力。此时应选用足够小的时间步长以捕捉冲击峰值。
- `dynamicDrive.frictionMu` 是时间轴中的“接触 μ”，默认 0，允许 0 到 10。用于地面和自动刚体碰撞，显式接触对的 `mu` 优先。已有驱动使用 `analysis.update_driven_task` 传 `{"taskId":1,"dynamicDrive":{"frictionMu":0.4}}`。此设置独立于索段摩擦 `globalFrictionMu`，也不会开启碰撞检测。
- `outputEveryNSteps` 为正整数，默认 1。按该间隔保存基础积分步的结果，保留起点、换向点和终点，合计最多 100,000 帧。分析和导出按保存帧的实际秒数取值。
- `massDamping` 为质量比例阻尼系数，单位 1/s，非负，默认 0。`smooth` 默认为 true，采用五次平滑过渡。
- 线驱动与支座驱动均可设置 `frictionMode:"enabled"` 和非负 `globalFrictionMu`，适用于拟静力和开启 `dynamicDrive.enabled` 后的动力。可并用面接触、自动刚体碰撞和有限半径滑轮。模型中须有经过至少 3 个子节点的 type1 连续索。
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
- 连续索的 `segmentIndex` 沿子节点顺序从 1 起算。开启索摩擦时，在指定段收放，省略或 0 表示第 1 段。滑移会重新分配相邻段的材料长度。关闭索摩擦时，保留所选段号，增量作用在整根索上，每根索只允许一条指令。
- 例如已有双索驱动任务 3，要保留动作并打开动力和连续索滑移，可调用 `analysis.update_driven_task {"taskId":3,"frictionMode":"enabled","globalFrictionMu":0.1,"dynamicDrive":{"enabled":true,"duration":1,"timeStep":0.001}}`。系数和步长应按实际模型核对。重新求解后用 `post.read_cable_friction`。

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

## 支座往返、面面接触和连续索

在驱动模拟选择支座位移，通过 analysis.create_driven_task 或 analysis.update_driven_task 传 driverMode=support。drivenSupportRanges 中的 constraintId 为已有支座编号，displacement 为世界坐标 X、Y、Z 三个分量，单位 m。只有支座约束的方向参与加载，其他方向保持自由。准静态时 stepCount 是单程点数，returnToStart=true 时返回原路，含两个换向极限共 2×stepCount 帧。启用 dynamicDrive 时按实际积分时间保存结果。

用 `model.read_contacts` 读取结构页的全部面接触和滑轮，调用 `model.set_contacts` 更新。找形、静力、驱动与动力共用模型定义。`surfaceContacts` 和 `pulleys` 分别整组替换，传 `[]` 主动清空，省略保留。模型已定义的数组优先于各任务的同名数组，包括空数组。未在模型定义时，线驱动、支座驱动可用 `analysis.get_driven_task` 读取该任务的 `contactOptions`，用 `analysis.update_driven_task` 写入完整的 `contactOptions`，传 `{}` 清空本任务的接触与滑轮。连续索摩擦系数 `globalFrictionMu` 与每对接触面的 `mu` 独立。

「结构 → 接触」左侧「静力接触」下方的「动力接触（全模型）」下拉框对应 `model.set_contacts` 顶层字段 `unifiedContact`。默认「沿用静力设置」为 false。选择「统一接触（摩擦锥）」即设为 true，动力分析和勾选“考虑动力效应”的驱动对已启用的面接触、刚体碰撞及地面接触统一求解法向力和切向摩擦。找形、静力、拟静力和初始平衡始终使用各接触对的设置。单独切换时只提交 `{"unifiedContact":true}` 或 `{"unifiedContact":false}`，保留接触对、碰撞开关与滑轮。在「碰撞体」页勾选「启用碰撞」后，点列表行或图中的刚体即可切换参与状态。

统一模式下，「恢复系数」对应 `contactRestitution`，取值 0 到 1，全局覆盖逐对法向阻尼比换算的恢复系数，清空后恢复自动换算。`model.read_contacts` 返回中省略此值表示按阻尼比换算。传 `{"clearContactRestitution":true}` 恢复自动换算，不能同时传 `contactRestitution`。这些字段只写在模型级，驱动任务的 `contactOptions` 与 `dynamicDrive` 保持原样。

在左侧上方列表选中接触对，右侧显示结构预览。在列表下方编辑「摩擦系数」和「法向阻尼比」。「静力接触」组中的「求解方法」和「刚度」分别对应 `surfaceContacts` 每行的 `contactMethod` 和 `stiffness`。旧工程缺省使用 `penalty`（罚函数法）。选择 `augmented_lagrangian`（增广拉格朗日法）时，求解器会更新法向乘子以减小穿透。两种方法的 `stiffness` 单位均为 N/m。切换时先读全组，仅替换目标行的 `contactMethod`，保留其余选面信息和参数，再整组写回。切换方法保留用户指定的时间步和自动细分开关。

- 增广法用 `stiffness` 作为初始增广系数，按法向间隙更新非负乘子。自动细分时只由罚函数接触贡献接触弹簧周期，仍需为冲击和结构振动设置足够小的步长。每对可单独选法，刚性导轨和可压缩的冲击垫可以分别选择。
- 增广法的法向间隙目标为 1 μm。硬接触初撞采用阻尼比对应的等效恢复系数，并用约束质量矩阵校正法向速度。曲面持续接触按当前法向作局部近似。「动力接触」选择「沿用静力设置」时，自动凸包碰撞和地面接触沿用原算法。
- 增广法的目标是减小几何穿透。与试验对照时分别检查位移、回弹和能量。冲击反力峰值与时间步和采样间隔有关，不能凭穿透减小断言力更准确。

## 从图纸装配和点选接触面

`geometry.create_roller_guide` 根据两份 IGES 图纸生成通用面面接触装配。`upperFile` 对应 1010 移动件，`lowerFile` 对应 1215 固定件。写入新工程 `path` 后再用 `project.open` 打开。默认 `downward=true`，从上向下加载，Z 位移为负。两个支座的 `fixedDofs` 和 `driveDofs` 按 X、Y、Z、Rx、Ry、Rz 排列，true 表示约束，驱动端 Z 必须约束。可选 `bistable`、`points`（设计行程 mm 与力 N、能量 J 或轮心高度 mm）、`input`（force、energy、center）、`mu`、`contactK`、`stepCount`、`autoContacts`、`initialTravelMm`（起始行程，默认 0）。

1. 用 `analysis.contact_faces` 查询刚体和命名面，再传 `bodyId` 与从 0 开始的 `triangle` 识别单个面。核对 `kind`、`triangleCount` 和可识别的半径、轴线、宽度等。改动网格后重新核对工作面。
2. 用 `model.read_contacts` 一次读全接触对。新增接触时，`masterBody`、`slaveBody` 是两个不同的刚体编号，`pick.master`、`pick.slave` 是各自的三角形编号。`pick.mode` 默认 `auto`，`surface` 使用通用三维面面接触，`planar` 仅用于两平面。`pick.reverse` 翻转主面方向。`stiffness` 是每对面的法向刚度 N/m，`mu` 为摩擦系数，`dampingRatio` 是动力法向阻尼比，有阻尼时选 `surface`。显式接触独立于自动凸包开关，不重复添加同一对面。
3. 保留其他接触对及 `pick` 中的网格标识。无选面编号的行通过 `existingPair` 引用同一组原始记录，序号从 1 开始。该行只可修改力学参数，调整顺序或删除其他行后应重新读取。提交时不附几何数据。

例如，模型已有对应的刚体、索和支座，且当前没有需保留的其他接触对或滑轮时，可使用以下调用。编号以当前工程查询为准。

```json
[{"tool":"model.set_contacts","parameters":{"surfaceContacts":[{"masterBody":1,"slaveBody":2,"pick":{"master":28,"slave":15,"mode":"surface"},"contactMethod":"augmented_lagrangian","stiffness":10000000,"mu":0.018,"dampingRatio":0.12}],"pulleys":[{"elementId":1,"radius":0.012,"side":1,"plane":"ZY"}]}},{"tool":"analysis.create_driven_task","parameters":{"driverMode":"support","stepCount":101,"returnToStart":true,"drivenSupportRanges":[{"constraintId":2,"displacement":[0,0,0.14]}]}}]
```

滑轮 `pulleys` 关联 A–C–B 或 D–A–C–B–E 连续索。C 为轮心，五点索的 D–A 和 B–E 是直线段，全索共用一份原长和 EA。滑轮的 `radius` 为有效半径，单位 m。`side` 相对 A→B 定向，A、C、B 必须在同一指定平面。`plane` 为有序平面 XY、YZ、ZX、YX、ZY 或 XZ，默认 XY。

用 `analysis.run_task` 求解。`post.read_result_steps` 先以 `forceDisplacement=catalog` 读取力和位移目录，再用 `forceDisplacement=curve`、`selection` 读取曲线。支座位移默认选被驱动子节点的主位移分量和同轴支座对结构的反力。接触力作用在从体上，`contact:从体ID:主体ID:行号` 对应世界分量，末尾加 `:normal` 为法向力之和，行号从 0 开始。以目录返回的 `forceKey` 为准。

导轨装配生成两个独立压簧与两个沿轴向运动的压盘。cableEA 以 N 输入，springKA、springKB 以 N/m 输入，0 表示由串联设计刚度 stiffness 和钢索柔度按左右等分反算。endMass 和 springMass 分别为单端压盘含螺杆、单只压簧的质量，单位 kg。弹簧为被动单元，请用支座或关节驱动端点。

含时间戳的驱动动画使用结果时间，view.animation 的 speed 可用 0.05 到 20 之间的任意数字。无时间戳的拟静力结果仍按帧播放。


## 动画与曲线同屏

1. 用 `post.show_result` 显示当前任务的 `driven_animation`，静力或动力时程用 `static_animation`。用 `post.read_result_steps` 传 `taskId` 和 `forceDisplacement=catalog`，核对可用的位移节点和力源。
2. 调用 `view.animation`，传 `curve=forceDisplacement` 和 `selection`。参数与 `post.read_result_steps` 的曲线选择一致，可选支座反力、接触力、外荷载、弹簧等。省略 `selection` 使用目录中的 `defaults`。默认横轴为位移，`curveAxis=time` 改用该结果的时间、驱动步或荷载系数。可用 `curveTitle` 指定标题。
3. 只传 `frame`、`playing`、`speed` 或 `reverse` 时会沿用当前曲线。空参数查询的 `curveState` 含 `visible`、`title`、`xLabel`、`yLabel`、`frame`、`fraction` 和 `sampleValid`。有效点另含 `x` 和 `y`，单位以轴标签为准。曲线帧号取原始结果顺序，从 1 开始，动画滑块会跳过部分无效帧，两者不一定相同。即便同一位移多次经过，也按当前帧区分加载与卸载。
4. 用 `view.export` 同屏导出图片或 MP4。`curve=overview` 显示任务概览，`curve=off` 隐藏曲线。要导出无曲线版本，先在 `view.animation` 关闭曲线。

以下示例假定当前已打开支座驱动动画，目录中有子节点 5 和 `support:5`，需要把负 Z 方向显示为正。

```json
[{"tool":"view.animation","parameters":{"frame":2,"playing":false,"curve":"forceDisplacement","curveTitle":"支座反力与位移","selection":{"nodeId":5,"component":"z","forceKey":"support:5","forceComponent":"z","xSign":-1,"ySign":-1}}},{"tool":"view.export","parameters":{"path":"Support.png","width":1600,"height":900}}]
```

## 滑轮索的预紧与接触动力

弹性索初应变 ε₀ = L / L₀ − 1，L 由两段切线、包角弧长和五点索可选的两段端直线组成。给定拉力 T 时取 ε₀ = T / EA。修改滑轮默认保持初应变，保留原长时传 preserveStrain=false。旧任务迁移时应保留原长。受压松弛的索不输出负拉力。

动力的自动刚体碰撞由 rigidBodyContact 开启。显式面面接触独立生效。静力和找形按显式接触对计算，单次平衡使用法向作用，多步静力按相邻收敛构形计算相对滑移。纯重力落锤用 analysis.create_dynamic_task 设置 analysisType=impact、startFromCurrentState=true、considerSelfWeight=true，保留初始间隙，无需附加冲击脉冲。
