# Design Workflows

设计工作流在用户明确提到对应关键词时运行，建 type0 膜默认包含的分阶段找形除外。静力分析、截面选配、预应力优化、形状优化和结果读取都不是设计工作流。

## 找形

```json
{"tool":"design.run_workflow","parameters":{"workflow":"parameter","includeStability":false}}
```

## 索膜结构与 type0 膜找形

先核对建模模型的索和膜类型。type0 索与 type0 膜一起找形容易不收敛。索膜结构优先在无膜索杆梁系上运行上面的找形，收敛后单独调用「写入模型」，确认 type1 索再铺膜。已有 type0 膜时先看 `membranes` 指南，避免重复铺膜。

```json
{"tool":"design.apply_designed_model","parameters":{"workflow":"parameter"}}
```

type0 膜先用带同伦的「索膜找形」`lm_membrane`（可用 1e-3 至 1e-1 N 残差容差）找形，收敛后再次写入模型。膜已转为 type1 后，把 `equilibrium` 步恢复为默认 `improved_lm` 和 `autoResidualTolerance=true`，再找形一次。具体调用见 `membranes` 指南。每一步都检查结果，未收敛不写入。最终平衡态的膜力允许与指定值略有偏差。

写入会用设计模型覆盖建模模型，清除原有设计和分析结果。普通找形不自动写入。用户明确不写入时保留设计结果，说明后续步骤的限制。

## 找力

先查询 shape 工作流中的 `selfstress` 任务：

```json
{"tool":"design.query_tasks","parameters":{}}
```

再运行返回的 `workflowKey="shape"` 且 `stepKey="selfstress"` 的任务：

```json
{"tool":"design.run_task","parameters":{"workflowKey":"shape","taskId":1}}
```

## 找拓扑

```json
{"tool":"design.run_workflow","parameters":{"workflow":"topology","includeStability":false}}
```

## 稳定性分析

- 只有用户明确说“稳定性分析 / 屈曲 / 临界荷载 / 特征值稳定”时运行。
- 先调用 `design.query_tasks` 找到对应 `stepKey="stability"` 的任务，再调用 `design.run_task`。

## 规则

- 不要把 `formfinding`、`forcefinding`、`topologyfinding` 当作 AI 输入 key。
- 找力只走 shape 工作流里的 `selfstress`，不要走 topology 工作流里的自应力步骤。
- 静力分析使用 `analysis.create_static_task` 和 `analysis.run_task`。
