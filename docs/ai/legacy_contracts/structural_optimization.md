### Structural Optimization

Use `structure.optimize` (工程结构优化) for prestress optimization, shape optimization or both together. Node shape variables and type1 prestress groups share one sensitivity Gauss-Newton loop: the tool runs form finding and the selected static load cases, builds response sensitivities to every variable in one solve, scales each variable by its bound range, keeps the bounds by active set and projection, adapts the step by a trust region, and optionally writes the best design back to the modelling model.

```json
{
  "tool": "structure.optimize",
  "parameters": {
    "shapeVariables": [
      {"name": "crown_z", "lowerBound": -0.5, "upperBound": 0.5,
       "terms": [{"subnodeId": 12, "direction": [0, 0, 1], "coefficient": 1.0}]}
    ],
    "prestressGroups": [
      {"name": "ring", "lineElementIds": [101, 102, 103], "lowerBound": 50000, "upperBound": 400000}
    ],
    "loadCases": [
      {"name": "dead", "loadFactors": [{"loadGroupId": 1, "factor": 1.0}]},
      {"name": "dead+wind", "loadFactors": [{"loadGroupId": 1, "factor": 1.0}, {"loadGroupId": 2, "factor": 1.4}]}
    ],
    "objectives": {
      "displacementNorm": {"weight": 1.0},
      "maxDisplacement": {"weight": 1.0, "limit": 0.05},
      "forceUniformity": {"weight": 0.5, "limit": 0.05}
    },
    "keepCableTension": true,
    "maxIterations": 20,
    "applyBest": true,
    "formFinding": {"solverAlgorithm": "improved_lm", "maxIterations": 300, "residualTolerance": 0.000001},
    "staticAnalysis": {"solverAlgorithm": "improved_lm", "maxIterations": 300, "residualTolerance": 0.000001}
  }
}
```

Pass explicit subnode and type1 line-element ids; if the user refers to selected/current nodes or cables, call `query.selection` first. `lineElementIds` without `prestressGroups` makes one group per element.

The only objectives are `displacementNorm` (root of the summed squared node displacements over every load case, measured from the design geometry, m), `maxDisplacement` (m) and `forceUniformity` (coefficient of variation of |force| over `lineElementIdsForUniformity`, default every cable element, in the no-load form-found state; `limit: 0.05` = 5%). Stress-ratio and axial-force objectives, `lineAllowableStress` and `beamAllowableStress` were removed and are refused. `lineSearchAlphaMax` and per-variable `maxStep` no longer exist.

The run is stored in the project's 工程结构优化 module; the tool refuses while that window is open.

Do not pass `scaleFactors`, `forceValue`, `restLength`, section library parameters, or type0 line elements to this tool.
