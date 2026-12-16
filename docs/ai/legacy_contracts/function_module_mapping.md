### Function Module Mapping

Select the tool path from this table before running tools. Internal solver names are only implementation labels.

| User intent | Module | Tool path | Exact keys |
| --- | --- | --- | --- |
| 找形, 平衡找形, form finding | Design | `design.run_workflow` | `workflow="parameter"` |
| 找力, 找力设计, force finding | Design | `design.query_tasks` then `design.run_task` | query `workflowKey="shape"` and `stepKey="selfstress"`, then run by returned `taskId` |
| 预应力优化, 索力优化, 初始索力优化, 内力水平优化, 形状优化, 几何优化, 工程结构优化 | Integrated optimization | `structure.optimize` | `shapeVariables`, `prestressGroups`, `loadCases`, `objectives` |
| 满应力优化, 截面选配, 截面优化, 选截面 | Integrated optimization | `section.optimize_full_stress` | `targetScope`, `loadCases[].loadFactors[]` |
| 设计工作流 forceopt, Design force optimization step | Design | `design.query_tasks` then `design.run_task` | `stepKey="forceopt"` |
| 找拓扑, 拓扑寻找, topology finding | Design | `design.run_workflow` | `workflow="topology"` |
| 稳定性分析 | Design | `design.query_tasks` then `design.run_task` | `stepKey="stability"` |
| 静力分析, 荷载分析, 位移/内力响应 | Analysis | `analysis.create_static_task` then `analysis.run_task` | `typeKey="static"` |
| 驱动模拟 | Analysis | `analysis.create_driven_task` then `analysis.run_task` | `stepCount`, `drivenElementRanges[]` |

Canonical JSON for common Chinese design requests:

```json
{"tool": "design.run_workflow", "parameters": {"workflow": "parameter", "includeStability": false}}
```

Use the JSON above when the user says `找形`, `平衡找形`, or `form finding`.

```json
{"tool": "design.query_tasks", "parameters": {}}
```

Then run the returned task whose workflow is `shape` and stepKey is `selfstress`:

```json
{"tool": "design.run_task", "parameters": {"workflowKey": "shape", "taskId": 2}}
```

Use the two JSON calls above when the user says `找力`, `找力设计`, or `force finding`.

```json
{"tool": "design.run_workflow", "parameters": {"workflow": "topology", "includeStability": false}}
```

Use the JSON above when the user says `找拓扑`, `拓扑寻找`, or `topology finding`.

Module boundaries:

- 找形, 找力, 自应力, 拓扑寻找, and 稳定性分析 use Design tools.
- 预应力优化/索力优化/形状优化 use `structure.optimize`.
- 满应力优化/截面选配 use `section.optimize_full_stress`.
- 静力分析 and load response results use Analysis tools.
- `formfinding` is an internal design task type. For AI calls, use the canonical keys shown above.
- `forcefinding` is an internal design task type for self-stress / force finding. It is not static internal-force post-processing.
- `applyprestress` is an internal design task type for Design force optimization. Use `stepKey="forceopt"` only when the user explicitly asks for the Design workflow step.
- `topologyfinding` is an internal design task type. For AI calls, use `workflow="topology"` or `stepKey="topology"` as shown above.
- `parameter`, `shape`, and `topology` are workflow keys, not user-facing module names.
- If user wording could reasonably mean multiple independent CGCS modules, ask one concise confirmation question before executing any design/analysis/optimization workflow.

Independent module trigger rules:

- Run the full topology workflow only when the user says 拓扑优化, 拓扑寻找, topology optimization, topology finding, or explicitly asks to run the topology workflow.
- Run the full force-design workflow only when the user says 找力设计, 找力, force design, force finding, or explicitly asks to run the force-design workflow.
- Run the Design `forceopt` step only when the user explicitly asks for the Design workflow force optimization step.
- Run self-stress modal analysis only when the user says 自应力模态, 自应力模态分析, self-stress mode, or self-stress modal analysis.
- Run stability analysis only when the user says 稳定性分析, 稳定验算, stability analysis, or stability check.
- Ordinary modelling, section selection, load creation, static analysis, result viewing, parameter editing, `structure.optimize`, and `section.optimize_full_stress` finish without appended topology finding, Design force optimization, self-stress modal analysis, or stability analysis.
