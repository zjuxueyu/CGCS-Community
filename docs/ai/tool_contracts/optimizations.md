# Optimization Tool Contracts

## 满应力截面选配

```json
{
  "tool": "section.optimize_full_stress",
  "parameters": {
    "targetScope": "all",
    "loadCases": [
      {
        "name": "LC1",
        "loadFactors": [
          {"loadGroupId": 1, "factor": 1.0}
        ]
      }
    ],
    "targetUtilization": 0.85,
    "decreaseTargetUtilizationOffset": 0.2,
    "maxIterations": 20,
    "detectSectionOscillation": true,
    "oscillationDetectionWindow": 6,
    "enforceSymmetricSections": false,
    "beamAllowableStress": 160000000.0,
    "lineAllowableStress": 160000000.0,
    "cableSafetyFactor": 2.0,
    "designCode": "none",
    "effectiveLengthFactor": 1.0,
    "stabilityCurve": "b",
    "lineLibraryKind": "auto",
    "applyFinalSections": true
  }
}
```

- `loadFactors` 是该工况的全部荷载（不含自动自重，要计入须写进 `self-weight` 组 ID）。
- `targetScope`：`"all"`（全部梁和线单元）、`"beam"`（全部梁）、`"line"`（全部线单元）、`"explicit"`（配合 `beamElementIds` / `lineElementIds`）。
- 增减缓冲区：利用率 `> targetUtilization` 进入增大候选；`< targetUtilization - decreaseTargetUtilizationOffset` 进入减小候选（以 `targetUtilization` 为硬保护上限）；中间区间不变。
- 禁止传 `forceValue`、`initialStrain`、`restLength`、`alternateIncreaseDecreaseUpdates`。

`designCode` 控制利用率（应力比）的计算依据：

- `"none"`（默认）：名义应力比 `(N/A + M/W)/[σ]`，与历史行为一致。
- `"gb50017"`：中国规范。杆/梁按《钢结构设计标准》GB 50017（受压构件计入稳定系数 φ、压弯/拉弯相关公式），并按《空间网格结构技术规程》JGJ 7 控制容许长细比（压杆 180、拉杆 300，选型时同步过滤）；索按《索结构技术规程》JGJ 257 的破断力/安全系数（即 `cableSafetyFactor`，与默认模式相同）。

用户提到“按规范/规范应力比/考虑稳定/GB 50017/JGJ 7/网格规程/索结构规程”时设 `"designCode": "gb50017"`。启用后可选传：`effectiveLengthFactor`（压杆计算长度系数 μ，默认 1.0，用户按节点形式给出时填写，如焊接空心球 0.9）、`stabilityCurve`（GB 50017 柱曲线 `"a"/"b"/"c"/"d"`，默认 `"b"`=焊接圆管，热轧无缝管用 `"a"`）。`designCode="none"` 时不要传这两个参数。

用户明确要求对称位置构件截面一致时，设置 `"enforceSymmetricSections": true`。工具按全模型几何自动识别 X/Y 镜像对称的梁组和线单元组，开始优化前先把已有对称组统一为当前较保守截面，并在每轮写入前继续保持同组截面一致。只有用户给出坐标容差时才传 `"symmetryTolerance"`，否则省略。

## 工程结构优化

预应力优化、索力优化、形状优化、几何优化都使用 `structure.optimize`（工程结构优化）：形状变量和预应力分组可以单独使用，也可以一起优化。如果用户没有说明优化目标，先请求确认目标。

```json
{
  "tool": "structure.optimize",
  "parameters": {
    "shapeVariables": [
      {
        "name": "upper_ring_z",
        "lowerBound": -0.5,
        "upperBound": 0.5,
        "terms": [
          {"subnodeId": 101, "direction": [0, 0, 1], "coefficient": 1.0},
          {"subnodeId": 102, "direction": [0, 0, 1], "coefficient": 1.0}
        ]
      }
    ],
    "prestressGroups": [
      {"name": "上环索", "lineElementIds": [1, 2], "initialPrestress": 200000, "lowerBound": 50000, "upperBound": 400000}
    ],
    "loadCases": [
      {"name": "恒+活", "loadFactors": [{"loadGroupId": 1, "factor": 1.3}, {"loadGroupId": 2, "factor": 1.5}]},
      {"name": "恒+风", "loadFactors": [{"loadGroupId": 1, "factor": 1.0}, {"loadGroupId": 3, "factor": 1.5}]}
    ],
    "objectives": {
      "displacementNorm": {"weight": 1.0},
      "maxDisplacement": {"weight": 1.0, "limit": 0.05},
      "forceUniformity": {"weight": 1.0, "limit": 0.05}
    },
    "lineElementIdsForUniformity": [1, 2, 3],
    "keepCableTension": true,
    "maxIterations": 20,
    "convergenceTolerance": 0.0001,
    "applyBest": true
  }
}
```

变量：
- `shapeVariables`：每个变量是一组耦合节点运动，值是相对当前几何的偏移（m），`lowerBound <= 0 <= upperBound`。只动高度用 `direction:[0,0,1]`；多点一起动放在同一个变量的 `terms`；对称或镜像用相反方向或相反 `coefficient`。支座节点可以作为变量，支座随节点一起移动（带强制位移的支座除外）；相连 type1 线单元保持初应变，相连梁的参考端点平移同样的增量。刚体（非单节点的广义节点）只能整体平移：term 写 `{"nodeId": 刚体编号, "direction": [...]}`，所有子节点、外形网格和刚体上的支座一起平移；刚体的单个子节点不能单独作为 `subnodeId` 项。
- `prestressGroups`：只传 type1 线单元。同组单元保持相同预应力（EA·初应变，N），从 `initialPrestress` 开始，省略时取组内当前平均值；初应变为 0 的单元也可以参与。省略上下限时取 `[0, 2·max(|起点|, 各组 |起点| 平均值)]`（受压组镜像为负）。只传 `lineElementIds` 时每个单元自成一组。

每个变量按上下限范围归一化；上下限用有效集和投影严格满足；步长由信赖域自动调整，不再有 `lineSearchAlphaMax` 或 `maxStep`。用户给出调整范围时按用户值填上下限；用户未说明且不能按结构尺度判断时，先请求确认。

优化目标只有三项，每项 `{weight, limit}`：
- `displacementNorm`（整体变形）：全部工况、全部节点位移的平方和开方，m，从找形前的设计几何量起。不传 `objectives` 时默认最小化这一项。
- `maxDisplacement`（最大位移）：全部工况中节点位移的最大值，m。
- `forceUniformity`（索力均匀性）：不加荷载的找形平衡态下，`lineElementIdsForUniformity`（省略时为模型中全部索单元）轴力绝对值的变异系数（标准差/平均值），`limit: 0.05` 即 5%。

应力比、轴力 norm 等其他目标已取消，传入会被拒绝。`loadCases` 与 `section.optimize_full_stress` 相同：每个工况是一个荷载组合，`loadFactors` 是该工况的总荷载；工况按列表顺序依次施加，每个工况从上一工况的平衡状态继续求解（与施工阶段相同）；不接受 `activeLoadGroupIds`、`factor`、`loadFactor`（顶层或工况级）；只在用到位移目标或 `keepCableTension` 时计算，不传时每个荷载组单独作为一个系数为 1 的工况。各目标按初始值归一化后加权；`limit` 是约束，超限或 `keepCableTension` 下任一索单元在任一工况受压时结果 `feasible=false`，必须向用户说明。`convergenceTolerance` 是目标值的相对下降量。不传 `scaleFactors`、`forceValue`、`restLength` 或截面库参数。

结果 `variables` 给出每个变量的 `start`、`value`、上下限；停在边界上且目标还想越过时给出 `activeBound`（`lower`/`upper`）和 `boundGradient`（dScore/dValue），向用户说明放宽哪个边界还能改善。工具打开“工程结构优化”窗口并按其“运行”按钮的方式计算（迭代过程窗口显示进度，用户可停止，此时 `stopReason=user_cancelled`；结束后窗口显示优化前后对比）。窗口原有的基准、设置和结果被当前建模模型和本次运行替换，存入工程的模块（随工程保存），用户可在窗口中查看和应用；窗口正在计算时工具拒绝运行。

参数省略时 `applyBest=false`，只存结果不改模型；用户要求优化模型时显式传 `applyBest=true`（等同于窗口中的“应用到模型”）。写回只改模型，不建立分析任务；优化前后的位移、轴力云图在工程结构优化窗口中分幅对比显示。用户要在主界面查看分析结果时，再按常规建立并运行静力任务。

满应力截面选配和工程结构优化不能互相替代。
