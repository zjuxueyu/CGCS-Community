# 原生关节与索的动力时程

先确认用户正在操作的入口。含索杆梁、运动副约束编号和分析任务的结构工程用下文的 `analysis.read_drives`。用户明确说的是 Ctrl+Alt+R 机器人工作台、URDF 或 MJCF 场景时，使用本页末尾的工作台工具。两者的数据独立。

按秒给出运动副目标、电机指令或索原长增量时，使用 `analysis.create_dynamic_task` 的 `analysisType="driven"`。按步数求平衡路径时，用 `driven_simulation` 指南的 `analysis.create_driven_task`。已有任务先用 `analysis.query_tasks` 确认编号和类型。以下示例中的编号和数值仅用于说明参数，须换成当前模型和用户要求的值。

## 查清轴与任务

1. `analysis.read_drives` 传 `{}` 列出模型可用的 `jointDrives`，每行给出运动副约束编号 `jointId`、类型、名称、锚点 `subnodeIds`、轴名和单位。`jointId` 与节点号、线单元号是不同编号。建模时用 `constraint.create_kinematic`，子节点顺序见 `loads_constraints`。转动副用 `rotation`，移动副用 `translation`，圆柱副可分别用这两轴，球副用 `x`、`y`、`z`。B 相对 A 运动，正轴沿 A1 指向 A2，转动按右手定则。球副按 A 侧初始局部轴取角。
2. 传 `taskId` 读任务设置和时程。`configured` 表示保存了设置，`active` 表示开关生效。`jointId`、`axis` 可筛选关节，`elementId` 单独筛选索计划。`atTime` 以秒采样目标指令，`command` 和 `commandDeltaLength` 不能当作实际响应。
3. 轴、索、旧式电机、惯量和仅受拉列表共用分页。`offset` 从 0 开始，`limit` 默认 12、最大 32，继续用 `nextOffset`。每条时程另用 `pointOffset` 和 `pointLimit`，默认 8 点、最大 100 点，继续用对应行的 `nextPointOffset`。偏移为 `null` 表示读完。要改一条长曲线的单点，先取完该轴全部点。

```json
{"tool":"analysis.read_drives","parameters":{"taskId":7,"jointId":3,"axis":"rotation","atTime":0.2}}
```

## 创建与运行

示例让转动副在 0.4 s 内转过 30°，再回零，同步收索 10 mm 后放回。只做关节驱动可省略 `cableDrives`。仅给索计划时可省略 `jointDrives`。

```json
{
  "tool":"analysis.create_dynamic_task",
  "parameters":{
    "name":"转动与收索",
    "analysisType":"driven",
    "startFromCurrentState":true,
    "timeStep":0.001,
    "totalTime":0.8,
    "outputEveryNSteps":1,
    "useJointMotors":true,
    "jointDrives":[
      {"jointId":3,"axis":"rotation","mode":"ideal","angleUnit":"deg","points":[[0,0],[0.4,30],[0.8,0]]}
    ],
    "cableDrives":[
      {"elementId":8,"timeDeltaTable":[[0,0],[0.4,-0.01],[0.8,0]]}
    ]
  }
}
```

- 新建关节驱动默认从当前构形起步并考虑自重。时间用 s，`totalTime` 是 `timeStep` 的整数倍。核对刚体质量、支座、轴向、初始平衡和零位。当前构形起步可传 `considerSelfWeight`、`activeLoadGroupIds`，初始不平衡会产生加速度。需继承静力平衡时给已收敛的 `baseStaticTaskId`，省略直接起步开关和荷载设置。
- 新建关节驱动默认沿用首个驱动动力任务的惯量和摩擦设置。新建对照任务可用 `inheritDriveTaskId` 从指定驱动任务复制惯量、仅受拉列表、摩擦和接地设置。新动作只启用显式指定的轴，需单独提供指令和索计划。`useJointMotors` 控制所有关节驱动，`enabled` 控制单轴。未驱动的坐标保留运动副本身的被动刚度。
- `bodies` 每项形如 `{"id":1,"com":[0,0,0],"inertia":[0.1,0.1,0.08,0,0,0]}`。刚体质量来自模型。质心偏移由初始有效点的形心量起，单位 m。惯量绕质心，分量为 xx、yy、zz、xy、xz、yz，单位 kg·m²，均按初始全局轴表示。`tensionOnly` 填仅受拉的弹性线单元编号数组。
- 需要地面时先核对模型已启用接触，再设置 `considerGroundContact`、`frictionMu`、`frictionRegularizationVelocity` 和 `autoContactTimeStep`。自动细分可设置每周期步数 `contactStepsPerPeriod`（10 至 1000）和每步内部子步上限 `maxAutomaticContactSubsteps`（1 至 100000）。检查接触或冲击峰值时缩小步长并增密保存帧，核对收敛和步长敏感性。
- `cableDrives` 每个 type1 弹性线单元只给一条。单段可填 `{"elementId":8,"startTime":0,"duration":0.2,"deltaLength":-0.01}`。多点改用 `timeDeltaTable`，至少两行 `[时间,原长增量]`，分段线性插值，区间外保持端值。两种格式互斥。增量单位 m，负值收索，正值放长，目标原长须大于原始原长的 10⁻⁶ 倍。
- 创建仅保存任务。求解时使用返回的任务号，下一轮传给 `analysis.run_task`。检查 `resultSummary`、完成状态、末帧时刻与警告。仅查询已有结果时不要重算。

## 轴指令与单位

每个 `jointId`、`axis` 组合只出现一次。`points` 时间非负且严格递增。两列为 `[时间,主指令]`。四列为 `[时间,位置,速度,前馈力矩或推力]`，功率控制的第四列改为有符号指令功率。

| `mode` | 两列时的主指令 | 控制含义 |
| --- | --- | --- |
| `ideal` 默认 | 位置 | 首点必须 `[0,0]`，分段五次平滑插值，约束求解驱动力矩或推力。只填位置，省略增益与限幅。只驱动独立坐标，避免与支座、闭环重复约束 |
| `position` | 位置 | `kp` 位置反馈、`kd` 速度反馈加前馈。速度列独立给出，省略即零 |
| `velocity` | 速度 | `kd` 速度反馈加前馈 |
| `effort` | 力矩或推力 | 直接给 N·m 或 N |
| `power` | 有符号功率 W | 正负选择驱动方向。零速按输出上限起步，与运动方向相反时先制动。实际功率取实际输出乘速度 |

有限输出电机按列线性插值，两端保持。`limit` 为正的力矩或推力上限。`speed` 是速度上限，`power` 是独立功率上限，均可用零表示不限。速度接近上限时只衰减加速方向的输出，惯性和外力仍可导致超速。启用弹性限位 `limitsEnabled=true` 时，`lowerLimit < upperLimit`，转角界限严格位于 (−π, π) rad 内，`limitStiffness` 为正、`limitDamping` 非负。限位允许短暂越界。

**创建和修改都按本次请求的单位解释。** 转角默认 rad，角速度 rad/s。某个轴传 `angleUnit="deg"` 时，此次提供的 `points` 中的角度、角速度以及 `speed`、`lowerLimit`、`upperLimit` 按 ° 或 °/s 换算，未传的旧值保留。`kp`、`kd` 仍以弧度为基准，力矩和功率不变。平移轴用 m 和 m/s，省略 `angleUnit`。读回一律是 SI，直接复用读出的点时勿再标为度。

## 局部修改与优化

```json
{"tool":"analysis.update_drives","parameters":{"taskId":7,"jointDrives":[{"jointId":3,"axis":"rotation","mode":"position","kp":40,"kd":3,"limit":12,"power":50,"angleUnit":"deg","speed":120,"points":[[0,0],[0.4,30],[0.8,0]]}]}}
```

- `analysis.update_drives` 按轴合并字段，`points` 替换该轴整条曲线。在原来关闭关节驱动的任务中启用电机时，显式给 `useJointMotors=true`。仅停用某轴传 `jointId`、`axis`、`enabled:false`。切换指令物理量需重新给 `points`。`ideal` 与 `position` 之间可沿用位置列，恢复理想时核对零时刻零位置，移除电机设置。
- 仅在明确要替换全部轴时使用 `replaceJointDrives=true` 并给全量 `jointDrives`。`cableDrives`、`bodies`、`tensionOnly` 传入时各自整组替换。省略不改的数组，勿回传分页片段或查询元数据。修改实际驱动参数会清除旧结果。仅改名或重复写入相同设置时保留已有结果。需保留对照结果时请另建任务。
- `analysis.optimize_drives` 对当前构形起步的关节任务做有界幅值搜索。`target` 是目标时刻（从一个时间步至总时长）。`objective="joint"` 取主轴位置，`"height"` 取刚体参考点质量加权高度，存在质心偏置时与整机质心高度可能不同。给 `goal` 时匹配目标值（rad 或 m），省略时最大化。`linkedJoints` 只列同轴名的其他关节编号，共用一个倍率。
- 搜索区间 `lower`、`upper` 默认 0.5、1.5，须包含 1。`budget` 默认 7，范围 3 到 1000。每个候选均需动力试算，不能保证全局最优。只评估时显式设 `apply=false`。默认应用，确有修改时清除旧结果。检查 `scale`、`report`、`applied`、`changed`、`needsSolve`，应用后按需重新求解。

```json
{"tool":"analysis.optimize_drives","parameters":{"taskId":7,"jointId":3,"axis":"rotation","objective":"joint","target":0.4,"goal":0.523599,"budget":7,"apply":false}}
```

## 读实际结果

```json
{"tool":"post.read_drive_results","parameters":{"taskId":7,"jointId":3,"axis":"rotation","offset":0,"limit":20}}
```

- 只传 `taskId` 时读 `axes` 摘要，默认 8 轴、最多 20 轴。再同时给 `jointId`、`axis` 读该轴 `summary`、`columns`、`samples`，默认 20 行、最多 100 行。实际页长可能更短，按 `nextOffset` 翻页直到 `null`。
- 七列依次为时间、目标位置、实际位置、目标速度、实际速度、输出力矩或推力、实际功率。功率控制时第二列改为有符号功率指令。单位依次采用 s、rad 或 m、rad/s 或 m/s、N·m 或 N、W。
- 统计覆盖该轴全部已保存帧。`peakAbsEffort` 和 `peakAbsPower` 是绝对峰值。`positiveWork`、`negativeWork` 按相邻功率线性过零分段积分，净机械功 `netWork` 为两者之和，单位 J。负功表示机械能被吸收，无法由此推断电池回收量。理想驱动没有输出上限。报告限制和峰值时说明采样间隔及实际完成区间。
- 节点位移、索力峰值读 `post.read_dynamic_results`，线单元内力时程读 `post.read_result_steps`。目标预览和优化试算不能代替任务的已保存结果。

## 独立机器人工作台的驱动

仅在用户指定 Ctrl+Alt+R 机器人工作台或相应的 URDF / MJCF 场景时使用。本节操作与主分析任务分开。请勿用它替代索杆梁、柔性结构或运动副编号的任务。

1. `analysis.read_robot_drives` 读取指定 `scenario`，省略时为工程活动场景，空工程默认 `biped`。读取模板不改工程。关节名及类型查 `jointTypes`，初始坐标与速度向量索引查 `qposIndices`、`qvelIndices`（从 0 起）。浮动基座位置先给 X Y Z 和四元数 w x y z，速度先给三维线速度和角速度，随后为关节值。全部采用 SI 单位。
2. `analysis.update_robot_drives` 需要 `scenario`。指定的 `qpos`、`qvel`、`parameters` 向量各自整组替换。可设置 `duration`、`dt`（均为秒）、`floor`、`floating`、`friction`、`selfCollision`、`closedLoop` 等。修改后只清除该场景的结果。先检查基座和关节顺序。
3. `analysis.run_robot_drives` 指定 `scenario` 后运行，成功后将指标、回放和时程写回工程。保存工程后可继续回放。若设置了优化试算数 `iterations`（0 至 32），结果里的参数 `resultParameters` 可通过更新工具传回 `parameters`，并将 `iterations` 设为 0。工作台的索场景 `cables` 只设 `targetTime` 和 `iterations`（0 至 12），运行后返回独立工程路径 `resultProject`。
4. 自定义伺服适用于 `passive`（机械臂或导入模型）、`biped` 和 `humanoid`。查询结果中 `config.servos` 是按关节名索引的对象，写入时按下例提交数组，按 `joint` 合并字段。`points` 替换此轴全部时程，每行是秒、位置、速度、前馈力矩或推力。速度伺服令 kp=0，直接给力矩或推力令 kp=kd=0。力或力矩上限 `limit`、功率和速度上限均为正。`enabled=false` 单独用于移除伺服。自定义 `parameters` 依次是 Kp、Kd 和时间倍率。
5. 预设四足 `quad`、后空翻 `quadFlip`、弹簧腿 `hopper` 先读取 `effectiveParameters` 后编辑整组 `parameters`。跳跃三项是膝前馈、伸腿时间和前后分配。后翻十项是后腿延迟、前膝前馈、后膝前馈、后腿和前腿蹬伸时间、前髋和后髋目标、蓄力髋偏角、收腿时间、展开时刻。弹簧腿三项是行程、伸展时间、弹簧刚度。四足落地阻尼用 `recoveryDamping`，翻滚反馈用 `delayGain`、`thighGain`。双摆 `pendulum` 可设初态。外部场景 `go2`、`flip` 必须已有嵌入工程的模型。

```json
{"tool":"analysis.update_robot_drives","parameters":{"scenario":"passive","servos":[{"joint":"hinge","kp":30,"kd":2,"limit":6,"power":20,"speed":9,"points":[[0,0,0,0],[0.4,0.3,0,0],[0.8,0,0,0]]}]}}
```
