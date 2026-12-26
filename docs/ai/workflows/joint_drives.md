# 原生关节与索的动力时程

机器人和其他结构共用当前工程的运动副、索单元和动力时程任务。对已打开的四足和后空翻算例，先用 `analysis.query_tasks` 查预置任务，再用 `analysis.read_drives` 读取驱动。用户只要求运行时，直接将任务编号传给 `analysis.run_task`。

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
- `cableDrives` 每个 type1 弹性线单元只给一条。单段可填 `{"elementId":8,"startTime":0,"duration":0.2,"deltaLength":-0.01}`。多点改用 `timeDeltaTable`，至少两行 `[时间,原长增量]`，分段线性插值，区间外保持端值。两种格式互斥。增量单位 m，负值收索，正值放长，目标原长须大于原始原长的 10⁻⁶ 倍。
- 创建仅保存任务。求解时使用返回的任务号，下一轮传给 `analysis.run_task`。检查 `resultSummary`、完成状态、末帧时刻与警告。仅查询已有结果时不要重算。

## 接触与摩擦

先用 `analysis.query_tasks` 查任务，再用 `analysis.read_contact_settings` 传 `taskId` 读取当前接触和步长设置。`analysis.update_contact_settings` 按需局部更新，保留驱动曲线。实际修改后旧结果失效，需要求解时再用 `analysis.run_task`。

- `ground.get {}` 读取物理地面，`ground.set {"enabled":true,"groundZ":0,"stiffness":100000,"dampingRatio":0.25}` 设置模型地面，还可给 activationDistance、smoothWidth、planeSize。需要接地的任务开启 considerGroundContact。渲染中的 ground 开关只影响画面。
- `query.assets` 核对刚体后，可调用 `model.set_assets {"bodyIds":[13],"collision":{"shape":"box","size":[0.2,0.2,0.2]}}`。box 用全长，sphere 用 radius，单位米。automatic 恢复自动外形，disabled 停用该刚体的碰撞代理。还要核对任务中是否开启碰撞。
- 两个指定子节点间的显式接触可用 `model.create_line_elements {"elements":[{"subnodeIds":[1,4],"contact":{"mode":"repulsion","distance":0.02,"stiffness":100000,"smoothWidth":0.001,"dampingRatio":0.3}}]}`。吸附用 adhesion。单独成批创建，`model.update_line_elements` 和 `query.model_items` 可改查。

关节驱动和动力分析共用「接触设置」。以下示例给已有驱动任务启用刚体间碰撞和静动摩擦，保留驱动曲线，不启用地面。

```json
{"tool":"analysis.update_contact_settings","parameters":{"taskId":3,"considerGroundContact":false,"rigidBodyContact":true,"rigidNodeContact":false,"excludeJointContacts":true,"contactStiffness":100000,"contactDampingRatio":0.45,"frictionMu":0.4,"contactStickSlip":true,"staticFrictionMu":0.55,"autoContactTimeStep":true}}
```

- `rigidBodyContact` 默认关闭。几何实体自动关联结构刚体，核对有效表面网格、至少三个不共线的活动子节点、转动自由度、质量与惯量。自动外形按凸包近似，孔洞和凹腔会被填平。旧工程保留原有节点接触方式。
- `excludeJointContacts` 默认排除运动副直接连接的刚体对，需要检测相连构件间干涉时可显式关闭。若同一对对象之间已有显式接触单元，优先采用该单元，避免重复计算。
- `rigidNodeContact` 默认关闭，依赖 `rigidBodyContact`。开启后检测实体与独立结构单节点。索、杆、梁只检测符合条件的端点，构件中段不会自动参与检测。
- `contactStiffness` 为正，单位 N/m。`contactDampingRatio` 在 0 至 5 之间。两项仅适用于自动刚体间、刚体与节点的接触。需要接地时核对建模地面已启用，再传 `considerGroundContact:true`。刚体碰撞开启时，带碰撞网格的刚体以表面替代子节点接地，地面位置、刚度与阻尼仍由建模地面设置决定。
- `frictionMu` 是非负动摩擦系数，适用于地面、排斥接触单元和刚体碰撞。`contactStickSlip:false` 默认用正则化库仑摩擦。`contactStickSlip:true` 采用切向锚点记录粘着位移，超过摩擦限值后滑移。`staticFrictionMu` 填 0 沿用 `frictionMu`，非零时不小于它。`frictionRegularizationVelocity` 以 m/s 计且须为正，控制低速正则化或静动摩擦过渡。连续索过节点滑移由 `considerCableFriction` 单独控制。
- 无地面时也可为刚体接触或显式点对接触开启 `autoContactTimeStep`。每周期最少步数 `contactStepsPerPeriod` 取 10 至 1000，内部子步上限 `maxAutomaticContactSubsteps` 取 1 至 100000。求解后检查 `post.read_dynamic_results` 的实际步长、子步和警告。碰撞峰值要缩小步长并加密输出复核。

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

## 索驱动跳跃优化

`analysis.optimize_cable_jump` 使用内置六杆张拉整体算例（`example:true`）或当前工程的驱动任务（`taskId`），二选一。自建任务先用 `analysis.read_drives` 核对索原长增量时程和 `tensionOnly`。每根驱动索只设置一条曲线，初始增量为零。索长梯度优化暂不支持启用理想位置轴的任务。

```json
{"tool":"analysis.optimize_cable_jump","parameters":{"example":true,"targetTime":0.355,"iterations":2}}
```

- `iterations>0` 的索长轨迹梯度暂不支持刚体碰撞特征切换和静动摩擦的切向历史。要求优化时，先核对 `rigidBodyContact` 和 `contactStickSlip`。需要保留表面碰撞或锚点摩擦时可做正向求解，不要擅自关掉接触来报告优化成功。
- `targetTime` 是目标时刻，单位 s，默认 0.355。目标为该时刻有质量刚体参考点的质量加权平均竖向位移。报告时区分此值与最高离地间隙。
- `iterations` 可取 0 到 12 的整数，默认 0，只复算原始时程。正值表示最多优化的轮数，每根索按独立倍率缩放原长增量曲线。
- 检查返回状态，成功后向用户提供 `resultProject`。结果保存在新的 `.cgcs` 文件，当前工程的任务和结果保持原样。

## 自定义轮廓接触与滑轮索

使用 `analysis.create_dynamic_task` 创建动力任务时，可以在顶层增加 `profileContacts` 和 `pulleys`。可分别使用，也可一起使用。以下示例假设模型已有轨道刚体 1、滚子刚体 2、棱柱副 3 和连续索 4。先按实际模型核对编号、初始坐标和预紧力。

```json
{
  "analysisType":"driven", "startFromCurrentState":true,
  "totalTime":0.5, "timeStep":0.0001, "rigidBodyContact":true,
  "jointDrives":[{"jointId":3,"axis":"translation","mode":"ideal",
                  "points":[[0,0],[0.25,0.02],[0.5,0]]}],
  "profileContacts":[{"rail":1,"roller":2,"center":[0,0.0065,0],"radius":0.0065,
    "points":[[-0.07,0.002],[0,0],[0.07,0.002]],"side":1,
    "mu":0.00903,"stiffness":40000000,"dampingRatio":0.65}],
  "pulleys":[{"elementId":4,"radius":0.012,"side":1}]
}
```

- 轮廓的 `points` 是按顺序排列的实际工作面初始全局 XY 坐标。相邻点不能重合，闭合时重复首点。曲面沿初始 Z 轴延伸并随轨道刚体运动。`center` 是滚子的初始全局 XYZ 中心，`radius` 是滚子半径，均使用 m。沿点序左法向为 `side=1`，右法向为 `-1`。
- 轨道和滚子是不同刚体，各需至少三个不共线的有效子节点。同对刚体可配置多条工作面，自动凸包碰撞会对该对排除。提交非空轮廓会开启刚体接触，不可同时传 `rigidBodyContact=false`。省略 `mu`、`stiffness`、`dampingRatio` 时沿用任务的摩擦、刚度和阻尼。单面 `mu` 同时覆盖静、动摩擦系数。
- 滑轮索的 `elementId` 指同一根 A、轮心 C、B 三节点连续索。三点需始终共用同一 XY 平面，两锚点必须在滑轮之外。滑轮 `radius` 用 m，沿 A 到 B 左侧绕行用 `side=1`，右侧用 `-1`。同一索不能同时使用分段滑移摩擦。索原长须按两段切线和包络圆弧的总长度核算。
- `analysis.read_drives` 加 `taskId` 后，按 `nextOffset` 逐页读取全部对象。每条轮廓按 `pointOffset`、`pointLimit` 和返回的 `nextPointOffset` 取全轨面点。用 `elementId` 可筛选滑轮索。
- `analysis.update_drives` 传 `taskId` 和需修改的完整数组。省略保留，空数组清除。先合并所有分页并移除只读的 `pointCount` 和 `nextPointOffset`，避免将部分轮廓写回。冲击等非驱动动力任务也可在这里更新这两组参数，其他碰撞选项用 `analysis.update_contact_settings`。修改后用 `analysis.run_task` 重算。
- `slidingInterface` 由专用入口维护。不要通过高级 JSON 或工具参数写入此字段。

## 滑动界面机构

在分析页点“滑动界面”打开参数、机构预览和结果页。程序按参数新建独立工程。建模页的连续索连接点为 A、轮心 C、B。论文装配的主视口和对话框均按切线和滑轮弧段绘制钢索。曲线中的输入行程沿 +X，0 为左端。竖直落锤试验等效旋转至 +X，仅对锤施加沿导向的重力。

论文预设默认 assembly=paper，含上下两块开槽滑板、对称滚轮组、中心滑轮、张紧螺杆和双端弹簧。assembly=simple 保留单轨模型。offsetXMm 为两根滚轮轴间距的一半，offsetYMm 为滚轮相对滑轮的横向偏距，默认 82、45 mm 均为估算。外壳、螺栓等外形尺寸须用实测值复核。两端弹簧按串联等效刚度 stiffness 判定索力，分别回算压缩量。检查 warning、maxSpringCompressionMm 和 cableSlack，论文单侧压缩上限为 27.5 mm。四处接触共同分配总刚度，准静态循环下按无转动、等位移合并平衡，动力时程逐处计算。同一刚体内的紧固件、轴和滚轮不单独求转动或应力。

1. 调用 `analysis.sliding_interface`，传 action=defaults 和 preset。三折线用 trilinear，图 2 双稳态用 bistable，图 4 两种吸能机构用 drop_bistable 或 multistable，任意曲线用 custom。
2. 用 action=preview 检查 centerMm、surfaceMm、target、wells、barriers。points 是行程与纵坐标的二维数组，行程须从 0 mm 开始严格递增。input=force 输入 N，energy 输入 J，center 输入轮心高度 mm。interpolation 选 linear、pchip、spline。半跨 halfSpanMm、基准高度 referenceMm、滚轮半径 rollerMm、滑轮半径 pulleyMm 均用 mm。stiffness 为 N/m。designTension 在力输入下控制设计，tension 只改变初始索长，图 4 的 tension 参考第一能谷，其余参考中点。
3. action=create 使用和 preview 相同的顶层字段。mode=cycle 计算准静态加载和卸载，duration 为伪时间，samples 为单程采样点数。drive 用理想位移时程往返，drop 用落锤初速度和自重，时间及步长以秒计。正值 speed 为 m/s，覆盖 heightMm。startMm 为初始行程。carriageMass 和 hammerMass 用 kg。contactStiffness、impactStiffness 用 N/m，contactDamping、impactDamping 为阻尼比。mu 是单界面摩擦系数。等效质量、接触刚度和阻尼是试算参数。仅经用户确认切换且工程已保存时使用 replace=true。
4. 调用 analysis.run_task，然后 action=read 并传 taskId。offset 从 0 开始，limit 默认为 16，每页至多 500 行。按 columns 解释 rows。压缩取首次冲击，回弹按首个顶点相对末段中位数计算。若 settled=false 或 apexObserved=false，需延长时程或检查接触。摩擦功由输出帧的法向弹力和切向行程估算，能量余项包含振动、冲击损失和离散误差。

示例请求顺序

```json
[
  {"tool":"analysis.sliding_interface","parameters":{"action":"preview","preset":"drop_bistable","tension":200,"heightMm":510,"speed":3.10860547}},
  {"tool":"analysis.sliding_interface","parameters":{"action":"create","preset":"drop_bistable","tension":200,"heightMm":510,"speed":3.10860547}},
  {"tool":"analysis.run_task","parameters":{"taskId":1}},
  {"tool":"analysis.sliding_interface","parameters":{"action":"read","taskId":1,"limit":8}}
]
```

## 荷载–位移曲线

在静力、驱动模拟或动力任务求解后，打开任务树下的“荷载–位移曲线”。调用 post.read_result_steps 并传 taskId、forceDisplacement=catalog，从 nodes 和 forces 读取节点、力源及各自可用的分量。再传 forceDisplacement=curve 与 selection。按 nextOffset 翻页，保留原始帧序和同一位移处的多个点。位移单位为 m，力为 N，力矩为 N·m。

selection 中 nodeId 为位移子节点，referenceId 为可选参考子节点，0 表示直接取相对初始构形的位移。component 选 x、y、z 或 norm，forceKey 和 forceComponent 从目录复制。xSign 和 ySign 可分别设为 1 或 -1。外力与位移可以取不同对象。只有一帧的静力结果只能给出一个点。旧工程缺少反力记录或加载映射时，请重新求解。
