# Membrane Tool Contracts

## 建膜与分阶段找形

**索膜结构先平衡索杆梁系，再铺膜。** type0 索给定轴力，type0 膜给定膜力，两者同时找形容易不收敛。用户只说「建一个膜结构」「在索之间铺膜」时，建 type0 膜默认包含以下流程。用户明确不找形、不写入或要求其他流程时遵从其要求，说明对后续步骤的影响。

每次找形都用 `design.run_workflow {"workflow":"parameter","includeStability":false}`。等工具成功、`steps` 中 `equilibrium` 为 `completed` 且 `hasDesignedModel=true`，记录实际算法 `actualAlgorithm` 和残差 `rmsResidual` 后才能写入。**找形成功只生成设计模型。**「写入模型」须单独调用，覆盖建模模型并清除旧设计与分析结果。每次写入后检查 `applied=true` 和单元数量，再继续下一步。

### 1. 无膜找形，写入 type1 索

1. 先建索、杆、梁和支座，暂不铺膜。按实际材料和截面给索设置 E、A。索可用 type0 指定初始索力（N）。纯膜或无索边界只建角点、边界构件和支座，跳到第 2 阶段。
2. 无膜索杆梁系先做找形。含 type0 索时可用 `design.update_task_options {"workflow":"parameter","stepKey":"equilibrium","solverAlgorithm":"lm_membrane","autoResidualTolerance":true}`。此阶段未收敛就检查支座、几何和初始索力，先不要铺膜。
3. 收敛后调用 `design.apply_designed_model {"workflow":"parameter"}`。核实 `type1CableCount` 与预期一致。CGCS 按平衡几何、轴力和 EA 恢复弹性原长，保留预张力。不要在原始几何上直接改类型或把初应变清零。

如果建模模型已经是确认平衡的 type1 索系（如模板求平衡成功后未改动），可直接铺膜。如只有已收敛的无膜设计模型，先写入。仅凭 type1 不能认定已经平衡。

### 2. 加 type0 膜，用带同伦的「索膜找形」

用 `membrane.create_patches` 沿平衡后的闭合边界铺膜，设 `analysisType=0`，膜力单位 N/m。只有用户逐个给定三角形时才用 `model.create_membrane_elements`。核实 `needsFormFinding`、`type0CableCount` 和切分后边界。已有膜不重复铺设。

先设置 `equilibrium` 步为界面「索膜找形」`lm_membrane`，由程序执行同伦，不需要手动分级加荷载。此阶段可用较宽的 RMS 残差容差 1e-3 至 1e-1 N，通常先取 1e-3 N。

```json
{"tool":"design.update_task_options","parameters":{"workflow":"parameter","stepKey":"equilibrium","solverAlgorithm":"lm_membrane","autoResidualTolerance":false,"residualTolerance":0.001}}
```

再运行找形。只有收敛后才调用 `design.apply_designed_model {"workflow":"parameter"}` 写入模型，核实 `type1MembraneCount` 和 `type1CableCount`。此时膜已转为 type1，保留恢复的参考度量。

### 3. 恢复默认算法和自动容差，再找形一次

写入后上次的求解设置可能仍然有效。显式恢复「默认(均衡)」与自动容差，不沿用第 2 阶段的宽容差。

```json
{"tool":"design.update_task_options","parameters":{"workflow":"parameter","stepKey":"equilibrium","solverAlgorithm":"improved_lm","autoResidualTolerance":true}}
```

再运行一次 `design.run_workflow {"workflow":"parameter","includeStability":false}`。最终收敛后才报告已得到结构平衡态，后续分析使用这个设计结果，无需再写入。说明各阶段的算法、容差及实际残差。由于第 2 阶段容差较宽，复算后的膜力可能与指定膜力略有偏差，可接受小幅差异。没有实测结果时不报具体偏差，不把明显偏差当作微小误差。

## 已有模型与找形不收敛

- 先看建模模型摘要，必要时用 `query.model_items` 核对 `family`、`role`、`analysisType` 和连接关系。若同一体系的索、膜均为 type0，先提示风险，优先从无膜模型按上述流程做。不要擅自删膜、清空模型或重复铺膜。需拆改现有模型时先确认。已平衡的 type1 索上已有 type0 膜时直接做第 2 阶段的求解与写入，再做第 3 阶段。
- 任何阶段失败、取消或未收敛，都不要写入该结果或继续依赖它的步骤。读取 `steps` 中失败步的 `message`，报告阶段和可用的 RMS 残差。核查约束、边界闭合、单元类型和索力与膜力量级，不要修改指定力来凑收敛。
- 只有第 2 阶段可考虑 1e-2 或 1e-1 N，先检查模型和残差量级，不通过反复放宽容差掩盖问题。第 3 阶段未收敛，应说明仅完成了初步找形和写入，最终平衡尚未确认。
- 最终找形后再改几何、单元或支座会清除找形结果，需要重新找形。加荷载、建分析任务不会清除。

## 两个创建工具共用的规则

- 指定膜力用 `analysisType=0`，`forceValue` 是正的 N/m。弹性膜用 `analysisType=1`，必须完全省略 `forceValue`，不要传 0 或 null。密度单位 kg/m³，默认 0，计自重或质量前须核实。
- 默认各向同性，E 默认 1e9 Pa。正交膜显式给 `materialModel="orthotropic"`、E1、E2、G12（Pa，均为正），材料角以弧度计。泊松比须在 [-0.49, 0.49]，nu12 绝对值不超过 0.95 且 nu12²×E2/E1 < 1。
- 批次内任一项无效，整批不写入。成功后读取三角形的 `created` 或膜片的 `material` 核对实际参数和 `needsFormFinding`。禁止重复铺膜。响应中断时先查询模型，避免重发成功的操作。

## 按闭合边界建膜片

由边界线单元（索/杆）或边界梁找闭合框，每个最小闭合框生成一片膜：

```json
{
  "tool": "membrane.create_patches",
  "parameters": {
    "boundaryElementIds": [1, 2, 3, 4],
    "divisionCount": 6,
    "forceValue": 3000,
    "E": 1000000000,
    "thickness": 0.001,
    "density": 1200
  }
}
```

由角点子节点环给出（按环向顺序，首点不重复；相邻两点之间已有索/杆/梁时，沿用该构件作为边界并被切分，没有构件的边为自由直边）：

```json
{
  "tool": "membrane.create_patches",
  "parameters": {
    "loops": [[1, 2, 3, 4]],
    "divisionCount": 6
  }
}
```

规则：

- 三种边界给法可以混用；全部省略时用当前选择集里的线/梁单元（用户说「选中的索之间铺膜」）。
- 一次给很多根边界（如整张索网）时，会把其中所有最小网格都铺上膜，每格一片。
- `divisionCount` 是每条边界的分割数，默认 4；边长较大时按 1–2 m 一段估算。
- 默认 `analysisType=0`（指定膜力，供找形）。`forceValue` 是膜预张力 N/m，用户没给时默认 2000 N/m（2 kN/m），在回复里作为假设说明。`analysisType=1` 只在用户要按当前形状直接作弹性膜、不找形时用。
- 膜片默认厚度 0.001 m。边界索/梁在膜边节点处切分成多段后，原 ID 失效；边界线荷载与温度荷载随新段迁移；结果的 `boundarySegment*` 是新段的 ID，引用边界前按这些 ID 或重新查询。
- 结果给的是 ID 区间（如 `"120-151"`），传给其他工具时展开成具体 ID。

## 逐个创建三角形膜单元

只在用户明确给出每个三角形的三个子节点时用；建膜面走上面的 `membrane.create_patches`，规则曲面（球、穹顶、圆柱等）走 `geometry.build`。

每项使用三个互异、不共线的子节点。默认 Type 1，必须给出正厚度（m）或旧版正刚度 stiffness。只给 forceValue 未写类型时按 Type 0 处理。Type 0 必须给正膜力，未给厚度时采用 0.001 m。

各向同性膜：

```json
{
  "tool": "model.create_membrane_elements",
  "parameters": {
    "membranes": [
      {
        "subnodeIds": [1, 2, 3],
        "materialModel": "isotropic",
        "thickness": 0.001,
        "E": 1000000000,
        "poissonRatio": 0.3,
        "density": 1200
      }
    ]
  }
}
```

正交各向异性膜：

```json
{
  "tool": "model.create_membrane_elements",
  "parameters": {
    "membranes": [
      {
        "subnodeIds": [1, 2, 3],
        "materialModel": "orthotropic",
        "E1": 1500000000,
        "E2": 800000000,
        "G12": 250000000,
        "nu12": 0.25,
        "thickness": 0.001,
        "density": 1200,
        "materialAngle": 0
      }
    ]
  }
}
```

规则：

- 膜单元引用 `subnodeId`，不是广义 `nodeId`。
- type0 找形膜本身仍使用找形能量；各向异性主要影响恢复后的 type1 膜和后续静力/模态/荷载分析。
- 只有面积荷载而没有膜刚度时，使用 `load.create_fitted_surface_loads`。

## 批量修改膜材料

```json
{
  "tool": "membrane.update_materials",
  "parameters": {
    "targetElementIds": [101, 102, 103],
    "materialModel": "orthotropic",
    "E1": 1500000000,
    "E2": 800000000,
    "G12": 250000000,
    "nu12": 0.25,
    "thickness": 0.001,
    "density": 1200
  }
}
```

若把膜改回各向同性：

```json
{
  "tool": "membrane.update_materials",
  "parameters": {
    "targetElementIds": [101, 102, 103],
    "materialModel": "isotropic",
    "E": 1000000000,
    "poissonRatio": 0.3,
    "thickness": 0.001,
    "density": 1200
  }
}
```

## 批量铺设各向异性主方向

全局方向投影：

```json
{
  "tool": "membrane.assign_orthotropic_directions",
  "parameters": {
    "targetElementIds": [101, 102, 103],
    "directionMode": "global_direction",
    "direction": [1, 0, 0],
    "smoothingIterations": 30
  }
}
```

边界切向锚定：

```json
{
  "tool": "membrane.assign_orthotropic_directions",
  "parameters": {
    "targetElementIds": [101, 102, 103],
    "directionMode": "boundary_tangent",
    "boundarySubnodeIds": [1, 2, 3, 4],
    "smoothingIterations": 40
  }
}
```

规则：

- `global_direction` 会把 3D 方向投影到每个三角形参考面，再在三角网格邻接上光顺。
- `boundary_tangent` / `boundary_normal` 从边界锚定方向向内部传播。
- 方向最终保存为每个膜单元的 `materialAngle`，后续分析中固定，不随迭代动态重铺。

## 超单元

```json
{
  "tool": "model.create_super_element",
  "parameters": {
    "subnodeIds": [1, 2, 3, 4],
    "diagonalStiffness": 10000
  }
}
```

超单元是独立对象，不等同于膜单元：刚度用 `diagonalStiffness`（对角刚度）或完整的 `stiffnessMatrixRows`（3n×3n 行数组）给出，不接受膜材料参数。
