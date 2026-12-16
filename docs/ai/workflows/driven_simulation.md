# Driven Simulation Workflow

驱动模拟用于模拟某个驱动量随步数连续变化的过程。它不是建模时的初应变输入，也不是普通静力分析。

当前支持两类驱动：

- `driverMode:"line"`：线驱动，按步改变索/杆的目标原长增量。
- `driverMode:"air"`：空气驱动，按步改变气室气量或恒定压差。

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
