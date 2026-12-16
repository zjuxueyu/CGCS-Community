## 6. Design Task Options

Design workflow routing is defined in the Function Module Mapping table. This section only gives option-update schemas for already selected Design tasks.

- `workflow="parameter"`: 找形 / form finding / equilibrium shape search.
- `workflow="shape"`: 找力 / self-stress, Design force optimization, equilibrium, stability.
- `workflow="topology"`: 拓扑寻找 / topology finding, then self-stress, Design force optimization, equilibrium, stability.
- Valid design `stepKey` values: `initiallagrange`, `topology`, `selfstress`, `forceopt`, `equilibrium`, `stability`.

```json
{"tool": "design.query_tasks", "parameters": {}}
```

```json
{"tool": "design.run_workflow", "parameters": {"workflow": "parameter", "includeStability": false}}
```

```json
{
  "tool": "design.update_task_options",
  "parameters": {
    "workflow": "parameter",
    "stepKey": "equilibrium",
    "residualTolerance": 0.000001,
    "stepTolerance": 0.00000001,
    "maxIterations": 10000,
    "solverAlgorithm": "improved_lm",
    "autoResidualTolerance": true
  }
}
```

Self-stress / force finding options:

```json
{
  "tool": "design.update_task_options",
  "parameters": {
    "workflow": "shape",
    "stepKey": "selfstress",
    "forceFindingSingularTolerance": 0.000001,
    "forceFindingPrecisionDigits": 8,
    "forceFindingModeNormalization": "max_abs",
    "forceFindingUseElementGroups": false
  }
}
```

Design force optimization step options:

```json
{
  "tool": "design.update_task_options",
  "parameters": {
    "workflow": "shape",
    "stepKey": "forceopt",
    "targetElementForce": 100000
  }
}
```

```json
{"tool": "design.run_task", "parameters": {"workflowKey": "parameter", "taskId": 1}}
```
