### Full-Stress Section Optimization

Use `section.optimize_full_stress` for full-stress section sizing and section replacement. It chooses beam and line-element section/material parameters from libraries, evaluates static-analysis envelopes on the current modelling model, and writes final sections back to the modelling model when `applyFinalSections=true`.

Use `targetScope` to choose the target set:

- `"all"`: all enabled beam elements and all line elements in the current modelling model.
- `"beam"`: all enabled beam elements.
- `"line"`: all line elements.
- `"explicit"`: only the ids listed in typed arrays.

For all-structure section optimization, use `"targetScope": "all"`. For selected/current objects, call `query.selection` first and use `"targetScope": "explicit"` with typed arrays:

- `beamElementIds`: beam ids from `query.selection.beamElementIds` or `query.model_items.beams[].id`.
- `lineElementIds`: line-element ids from `query.selection.lineElementIds` or `query.model_items.elements[].id`.

Use broad filters by default. Add diameter/thickness bounds only when the user explicitly gives section bounds.

`targetUtilization` is the upper utilization threshold and the target utilization for section increases. For section decreases, use `decreaseTargetUtilizationOffset: 0.2` by default, so the lower threshold and decrease target is `targetUtilization - 0.2`. The tool first computes each target's current utilization from the current force envelope and current section. If current utilization is greater than `targetUtilization`, it selects a larger section. If current utilization is less than `targetUtilization - decreaseTargetUtilizationOffset`, it selects a smaller section. Targets inside the buffer band are kept unchanged. A smaller-section candidate is also guarded against the current force envelope and is skipped if its utilization would exceed `targetUtilization`.

`maxIterations` controls section-optimization rounds. `detectSectionOscillation` enables repeated section-state detection. `oscillationDetectionWindow` controls how many recent rounds are checked for repeated section choices; use `6` by default. Each round may apply both section increases and section decreases when their utilization criteria are met. Optional solver fields such as `solverMaxIterations`, `solverAlgorithm`, and `autoResidualTolerance` control the internal static solver.

Full-stress section sizing uses `useSensitivityGuard: true` by default. Keep `sensitivityGuardUseSparseSolve: true` by default. Set `useSensitivityGuard: false` only when the user explicitly asks for ordinary/no-sensitivity trial section sizing. The guard predicts axial-force redistribution from candidate section changes, rejects dangerous decreases, adds or strengthens protective increases, and can continue moving candidates toward the target utilization band before the next static analysis. By default it activates only when the current iteration's candidate change count is no more than 5% of the optimization targets, so early broad section changes use the ordinary envelope update. It does not replace the ordinary section-library selection loop.

When the user explicitly asks symmetric members to keep identical sections, set `enforceSymmetricSections: true`. The tool detects X/Y mirror-symmetric beam and line-member groups from all model geometry, first normalizes existing symmetric groups to the most conservative current section, then assigns the most conservative section in each group before writing each iteration update. Omit `symmetryTolerance` unless the user gives a coordinate tolerance.

For `section.optimize_full_stress`, each load case uses this schema:

```json
{"name": "case name", "loadFactors": [{"loadGroupId": 1, "factor": 1.0}]}
```

Accepted load-case fields: `name`, `loadFactors`. Accepted load-factor fields: `loadGroupId`, `factor`. Multiple load groups normally become separate load cases. A named load combination such as `1.2D+1.4L` uses one load case with multiple `loadFactors`.

After `section.optimize_full_stress` succeeds, summarize `data.optimizationSummary` in the final Chinese answer. Treat `changedTargets`, `increasedSections`, and `decreasedSections` as cumulative counts across the whole optimization process. Also report `everChangedTargets` when available; it is the de-duplicated number of targets that changed at least once. Include at least: iteration count, `stopReason`, `oscillationDetected`, `increaseTargetUtilization`, `decreaseTargetUtilization`, cumulative changed action count, de-duplicated changed target count, changed beam count, changed line-element count, cumulative increased/decreased section counts, final-iteration changed count, max/mean utilization, and the main selected section counts. If `oscillationDetected=true`, explain that repeated section choices were detected and the tool stopped early instead of running to the maximum iteration count.

If the next user message asks for the result/summary of the just-finished full-stress section optimization, answer from the latest `section.optimize_full_stress` result already in conversation memory.

For an explicit request to re-check final saved section names, call `query.model_items` and read `elements[].sectionName` and `beamElements[].sectionName`:

```json
{"tool": "query.model_items", "parameters": {"limit": 5000}}
```

All modelling-model targets:

```json
{
  "tool": "section.optimize_full_stress",
  "parameters": {
    "targetScope": "all",
    "loadCases": [
      {"name": "self weight", "loadFactors": [{"loadGroupId": 1, "factor": 1.0}]}
    ],
    "conservatism": 1.05,
    "targetUtilization": 0.85,
    "decreaseTargetUtilizationOffset": 0.2,
    "maxIterations": 20,
    "detectSectionOscillation": true,
    "oscillationDetectionWindow": 6,
    "useSensitivityGuard": true,
    "sensitivityGuardUseSparseSolve": true,
    "sensitivityGuardMaxIterations": 3,
    "sensitivityGuardUtilizationLimit": 0.95,
    "sensitivityGuardActivationChangeRatio": 0.05,
    "beamAllowableStress": 160000000,
    "lineAllowableStress": 160000000,
    "cableSafetyFactor": 2.0,
    "includeBeamBending": true,
    "applyFinalSections": true,
    "beamLibraryKeyword": "space_frame",
    "lineLibraryKind": "auto",
    "lineLibraryKeyword": "cable",
    "tubeFilters": {"limit": 200},
    "cableFilters": {"limit": 200},
    "solverAlgorithm": "improved_lm",
    "autoResidualTolerance": true
  }
}
```

Explicit mixed target form:

```json
{
  "tool": "section.optimize_full_stress",
  "parameters": {
    "targetScope": "explicit",
    "beamElementIds": [12, 13, 14],
    "lineElementIds": [101, 102, 103],
    "loadCases": [
      {"name": "self weight", "loadFactors": [{"loadGroupId": 1, "factor": 1.0}]},
      {"name": "wind", "loadFactors": [{"loadGroupId": 2, "factor": 1.0}]},
      {"name": "snow", "loadFactors": [{"loadGroupId": 3, "factor": 1.0}]},
      {
        "name": "wind + snow",
        "loadFactors": [
          {"loadGroupId": 2, "factor": 1.0},
          {"loadGroupId": 3, "factor": 1.0}
        ]
      }
    ],
    "conservatism": 1.05,
    "targetUtilization": 0.85,
    "decreaseTargetUtilizationOffset": 0.2,
    "maxIterations": 20,
    "detectSectionOscillation": true,
    "oscillationDetectionWindow": 6,
    "useSensitivityGuard": true,
    "sensitivityGuardUseSparseSolve": true,
    "sensitivityGuardMaxIterations": 3,
    "sensitivityGuardUtilizationLimit": 0.95,
    "beamAllowableStress": 160000000,
    "lineAllowableStress": 160000000,
    "cableSafetyFactor": 2.0,
    "includeBeamBending": true,
    "optimizeBeams": true,
    "optimizeLineElements": true,
    "applyFinalSections": true,
    "beamLibraryKeyword": "space_frame",
    "lineLibraryKind": "auto",
    "lineLibraryKeyword": "cable",
    "tubeFilters": {"limit": 200},
    "cableFilters": {"limit": 200},
    "solverAlgorithm": "improved_lm",
    "autoResidualTolerance": true
  }
}
```

If explicit ids are not known, query first:

```json
{"tool": "query.selection", "parameters": {}}
```

Beam-only target form:

```json
{
  "tool": "section.optimize_full_stress",
  "parameters": {
    "targetScope": "beam",
    "loadCases": [
      {"name": "self weight", "loadFactors": [{"loadGroupId": 1, "factor": 1.0}]}
    ],
    "includeBeamBending": true,
    "detectSectionOscillation": true,
    "oscillationDetectionWindow": 6,
    "applyFinalSections": true,
    "tubeFilters": {"limit": 200},
    "solverAlgorithm": "improved_lm",
    "autoResidualTolerance": true
  }
}
```

Line-only target form:

```json
{
  "tool": "section.optimize_full_stress",
  "parameters": {
    "targetScope": "line",
    "loadCases": [
      {"name": "self weight", "loadFactors": [{"loadGroupId": 1, "factor": 1.0}]}
    ],
    "lineLibraryKind": "auto",
    "lineLibraryKeyword": "cable",
    "detectSectionOscillation": true,
    "oscillationDetectionWindow": 6,
    "applyFinalSections": true,
    "cableFilters": {"limit": 200},
    "solverAlgorithm": "improved_lm",
    "autoResidualTolerance": true
  }
}
```
