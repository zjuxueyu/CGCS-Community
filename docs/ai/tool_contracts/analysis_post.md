# Analysis And Post Tool Contracts

## 只读诊断

分析前检查模型健康状态，或用户要求检查模型时：

```json
{
  "tool": "diagnose.model_health",
  "parameters": {
    "includeGeometry": true,
    "includeMaterials": true,
    "includeConstraints": true,
    "includeLoads": true,
    "limit": 100
  }
}
```

分析任务失败或不收敛后：

```json
{
  "tool": "diagnose.solve_failure",
  "parameters": {
    "taskId": 1,
    "includeResidualRanking": true,
    "topN": 20,
    "includeHistoryTail": true
  }
}
```

诊断工具只读，不修改模型、不重新求解、不写回结果。`diagnose.solve_failure` 必须传明确的 `taskId`。

## 静力分析

```json
{
  "tool": "analysis.create_static_task",
  "parameters": {
    "name": "LC1 static",
    "activeLoadGroupIds": [1],
    "steppedLoadGroupIds": [],
    "considerLoads": true,
    "considerSelfWeight": false,
    "considerGroundContact": false,
    "frictionMode": "disabled",
    "globalFrictionMu": 0,
    "loadSteppingEnabled": false,
    "stepCount": 1,
    "solverAlgorithm": "improved_lm",
    "autoResidualTolerance": true,
    "residualTolerance": 0.000001,
    "stepTolerance": 0.00000001,
    "maxIterations": 10000
  }
}
```

`solverAlgorithm` 只能取 `improved_lm`（默认）、`damped_newton`、`lm_unit_damping`、`lm_membrane`、`lm`、`lm_x`、`lm_qr`、`broyden`，其他值会被拒绝。

`considerSelfWeight=true` 按系数 1 计入结构自重。自重是自动生成的 `self-weight` 荷载组，要带系数时把它的 id 写进 `loadFactors`，例如 `[{"loadGroupId":1,"factor":1.3},{"loadGroupId":2,"factor":1.5}]`。

运行任务：

```json
{"tool":"analysis.run_task","parameters":{"taskId":1}}
```

成功时 `data.resultSummary` 给出控制值，保留 4 位有效数字，单位 m、N、N·m，`maxStressMpa` 为 MPa：

```json
{"units":"m, N, N·m","maxDisplacement":{"subnodeId":12,"value":0.08123,"vector":[0.0012,-0.0023,-0.0811]},"maxTension":{"family":"line","id":30,"value":123500},"maxCompression":{"family":"beam","id":8,"value":-234600},"maxMoment":{"beamElementId":8,"value":12350},"maxStressMpa":{"family":"beam","id":8,"value":-182.4}}
```

`family` 为 `line`（索/杆）或 `beam`（梁），轴力和应力拉正压负；没有对应内力的项不出现。多步任务取最后一步。模态任务返回 `{"modeCount":10,"firstFrequenciesHz":[...]}`（最多 5 阶）。之后要再取这组值用 `post.summarize_result` 传 `compact=true`。

## 动力分析

```json
{"tool":"analysis.create_dynamic_task","parameters":{"analysisType":"cable_rupture","baseStaticTaskId":1,"timeStep":0.001,"totalTime":1,"dampingRatio":0.02,"cableRuptures":[{"elementId":8,"ruptureTime":0.1}]}}
```

AI 单次最多 100 万个外部时间步，常规输出最多 2 万步，输出间隔 outputEveryNSteps 默认为约每秒最多 100 帧，重要峰值应增密复核。时间用秒，总时长、事件起点取步长整数倍，事件早于终点。直接起步可传 activeLoadGroupIds 和 considerSelfWeight，静力起步不另传。质量 lumped 或 consistent，积分 newmark 或 hht_alpha。阻尼比用小数。仅按用户给定的真实数据选用下列一种类型。

- seismic 用 groundMotions 数组，每方向一条，格式 `{"direction":"x","scale":1,"accelTable":[[时间,加速度],...]}`，时间非负严格递增，单位 m/s²。已有长记录可由用户在动力对话框导入并保存任务后再运行。
- impact 用 velocityImpacts 数组，元素 `{"nodeId":3,"direction":[0,0,-1],"speed":1,"applicationTime":0}`，广义节点整体平动增量，m/s。可单独或同时用 impactLoad 对象 `{"loadGroupId":2,"shape":"half_sine","amplitude":1,"startTime":0,"duration":0.05}`，仅节点力，幅值为倍率，也可用 rectangular。
- cable_rupture 用 cableRuptures 数组，用户明确要求自动断索时传 ruptureStressMPa。
- 地震、断索、冲击和驱动任务均可显式设置 `rigidBodyContact`、`rigidNodeContact`、`excludeJointContacts`、`contactStiffness`、`contactDampingRatio`、`contactStickSlip`、`staticFrictionMu`、`frictionMu` 和 `autoContactTimeStep`。用 `analysis.query_tasks` 核对设置。刚体表面碰撞及静动摩擦默认关闭。刚体须有有效网格、活动子节点、转动自由度、质量与惯量。单体采用单一凸包近似，显式接触单元优先，运动副直接连接的刚体对默认排除。实体对独立结构节点检测需同时启用两个刚体接触开关，索杆梁只检测符合条件的端点。接地单独用 `considerGroundContact`，地面参数来自建模。摩擦、自动细分和适用范围见 `joint_drives` 指南。
- `driven` 可同时给出 `jointDrives`、`cableDrives`、`inflationDrives` 和 `supportDrives`。用 `analysis.read_drives` 查轴及已有任务设置，`analysis.update_drives` 按轴修改，`analysis.optimize_drives` 同步缩放指定轴的目标。详细参数和单位见 `joint_drives` 指南包。
- 已保存的轴结果用 `post.read_drive_results`。只给 `taskId` 查看各轴摘要，再给 `jointId` 和 `axis` 读单轴时程。按 `nextOffset` 分页。`analysis.read_drives` 的 `atTime` 只采样指令。

以下示例中，刚体 3 在零时刻获得 X 向速度增量，检测刚体间碰撞，不启用地面。请用实际模型编号和已确认的速度、接触参数替换示例值。

```json
{"tool":"analysis.create_dynamic_task","parameters":{"analysisType":"impact","startFromCurrentState":true,"considerGroundContact":false,"timeStep":0.001,"totalTime":0.5,"velocityImpacts":[{"nodeId":3,"direction":[1,0,0],"speed":1.0,"applicationTime":0}],"rigidBodyContact":true,"contactStiffness":100000,"contactDampingRatio":0.45,"frictionMu":0.3,"contactStickSlip":true,"staticFrictionMu":0.4,"autoContactTimeStep":true}}
```
- 关节、索组、充气、支座可混合，用 `analysis.read_drives` 查询，`analysis.create_dynamic_task` 的 `analysisType="driven"` 创建，`analysis.update_drives` 更新。动力提供 `totalTime` 和 `timeStep`，逐步静力用 `includeDynamics=false` 和 `driveStepCount`。详见 `joint_drives`。旧分步任务见 `driven_simulation`。

`post.read_dynamic_results` 传 taskId 得到保存帧位移峰值和线单元绝对轴力峰值 peakAbsLineForce（signedForceN 保留正负号）。指定 subnodeId 可读该子节点峰值及 XYZ 时程，offset 从 0 开始，limit 最大 200。位移相对起步参考几何，单位 m。速度和加速度为广义节点平动量，地震工况相对地面，工程重开后不可读。solverMetadataAvailable=false 时无求解警告与实际断索记录，不能推断未断索。内力用 post.read_result_steps，stepIndices 为保存帧号，从 1 开始，timeS 为秒。动画、包络和末态取 post.query_results 的 previews。

## 模态分析

```json
{
  "tool": "analysis.create_modal_task",
  "parameters": {
    "name": "Modal 1",
    "modeCount": 10,
    "massModel": "consistent",
    "activeLoadGroupIds": [],
    "considerSelfWeight": false,
    "eigenSolver": "auto",
    "eigenvalueTolerance": 1e-8,
    "maxEigenIterations": 300
  }
}
```

`eigenSolver`：`auto`（默认，投影自由度 ≤ 1500 用稠密全谱，否则稀疏移位求逆 Lanczos，只求所需阶数）、`sparse`、`dense`（超过 4000 自由度时自动改用稀疏）。数千以上自由度的模型不要指定 `dense`。

## 查询和读取结果

```json
{"tool":"post.query_results","parameters":{}}
```

读取静力或驱动步骤数值：

```json
{
  "tool": "post.read_result_steps",
  "parameters": {
    "taskId": 1,
    "stepIndices": [1],
    "subnodeIds": [],
    "lineElementIds": [],
    "beamElementIds": [],
    "includeNodes": true,
    "includeLineForces": true,
    "includeBeamForces": true,
    "includeBeamMoments": true,
    "includeElementStress": true,
    "maxItems": 200
  }
}
```

`post.read_result_steps` 返回规则：

- `steps[].nodes[]` 返回节点坐标、参考坐标、位移和位移模长。
- `steps[].lineElementResults[]` 返回线单元轴力；设置 `includeElementStress=true` 时同时返回 `stressMpa`、`signedStressMpa`、`maxAbsStressMpa`。
- 连续索或多段线单元如果有分段内力，返回 `segmentStressResults[]`，其中包含 `segmentIndex`、起止子节点、分段轴力和分段应力；单元级 `stressMpa` 取绝对值最大的控制分段。
- `steps[].beamResults[]` 返回梁轴力和梁端弯矩；设置 `includeElementStress=true` 时返回 `signedMaxStressMpa`、`maxAbsStressMpa` 和同义字段 `stressMpa`。
- 梁应力口径与应力云图一致：轴力 `N/A` 加两端 `My/Mz` 弯矩引起的截面极纤维应力，取绝对值最大的有符号值。
- 应力单位为 MPa，正值代表拉应力，负值代表压应力。排序最大应力时使用 `maxAbsStressMpa`。
- `maxItems` 默认 25、最大 5000，节点和构件按结果顺序返回，不按大小排序；找最大值用 `post.summarize_result`。如果返回 `...Truncated=true`，用更明确的 ID 或分步读取。

读取模态结果：

```json
{
  "tool": "post.read_modal_results",
  "parameters": {
    "taskId": 1,
    "modeCount": 10
  }
}
```

显示结果：

```json
{"tool":"post.show_result","parameters":{"taskId":1,"previewKind":"displacement:total"}}
```

导出图片：

```json
{"tool":"post.export_image","parameters":{"path":"D:/temp/cgcs_result.png","width":1920,"height":1080}}
```

规则：

- 静力任务固定可用的 `previewKind`：`finalshape`、`displacement:total`、`displacement:x`、`displacement:y`、`displacement:z`、`internalforce:axial`、`internalforce:stress`，有梁时还有 `internalforce:moment_y`、`internalforce:moment_z`。分步、驱动和其他结果的值用 `post.query_results` 查询。
- 读取节点位移明细用 `subnodeIds`，不要用 `nodeIds`。
- 读取线内力或线应力明细用 `lineElementIds`；留空表示按 `maxItems` 返回全部可用项。
- 读取梁轴力、梁端弯矩或梁最大组合应力明细用 `beamElementIds`；留空表示按 `maxItems` 返回全部可用项。
- 用户问“应力、构件应力、最大应力、梁应力、索杆应力”时，必须设置 `includeElementStress=true`。
- `post.summarize_result` 用于已有分析结果摘要、前 N 名、最大应力 `maxStressMpa` 和可高亮对象；需要指定对象的编号-数值明细时使用 `post.read_result_steps`。
