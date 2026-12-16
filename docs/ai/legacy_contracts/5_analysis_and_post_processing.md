## 5. Analysis And Post-Processing

Use `load.query_groups` before analysis when the user names load cases. Analysis task creation receives explicit `activeLoadGroupIds`.

Static analysis is an Analysis module task. Use it for loads, displacements, internal force response, result previews, static animation, and response curves.

```json
{"tool": "analysis.query_tasks", "parameters": {}}
```

```json
{
  "tool": "analysis.create_static_task",
  "parameters": {
    "name": "Static check",
    "considerLoads": true,
    "activeLoadGroupIds": [2],
    "loadSteppingEnabled": false,
    "steppedLoadGroupIds": [],
    "considerGroundContact": false,
    "considerSelfWeight": false,
    "frictionMode": "disabled",
    "globalFrictionMu": 0,
    "residualTolerance": 0.000001,
    "stepTolerance": 0.00000001,
    "maxIterations": 10000,
    "solverAlgorithm": "improved_lm",
    "autoResidualTolerance": true
  }
}
```

```json
{
  "tool": "analysis.create_driven_task",
  "parameters": {
    "name": "Driven check",
    "stepCount": 20,
    "drivenElementRanges": [
      {
        "elementId": 101,
        "segmentIndex": 0,
        "startDelta": 0,
        "endDelta": -0.1,
        "startStep": 1,
        "endStep": 20
      },
      {
        "elementId": 102,
        "segmentIndex": 0,
        "startDelta": 0,
        "endDelta": 0.05,
        "startStep": 5,
        "endStep": 15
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

`drivenElementRanges` defines each driven line element. `startDelta` and `endDelta` are relative rest-length changes from that element's base length. `startStep` and `endStep` define the active step interval inside `stepCount`; values before `startStep` keep `startDelta`, values after `endStep` keep `endDelta`. Use `segmentIndex: 0` for ordinary line elements.

```json
{"tool": "analysis.run_task", "parameters": {"taskId": 1}}
```

Always call `post.query_results` before showing a result, then use an exact `previewKind` returned by that tool.

```json
{"tool": "post.query_results", "parameters": {}}
```

```json
{
  "tool": "post.summarize_result",
  "parameters": {
    "taskId": 1,
    "topN": 5,
    "includeMaxDisplacement": true,
    "includeMaxLineForce": true,
    "includeMaxBeamForce": true,
    "includeMaxBeamMoment": true
  }
}
```

Use `post.summarize_result` after analysis when you want the AI to identify the dominant response items and reuse the returned `highlightCandidates` for viewport highlighting.

Use this tool to read numeric results for static or driven steps. Use `subnodeIds` for node displacement details. Use `lineElementIds` for line element axial-force details. Use `beamElementIds` for beam axial-force and beam end-moment details. Filter ids and step indices whenever possible.

```json
{
  "tool": "post.read_result_steps",
  "parameters": {
    "taskId": 1,
    "stepIndices": [1, 2, 3],
    "subnodeIds": [10, 11],
    "lineElementIds": [20],
    "beamElementIds": [30],
    "includeNodes": true,
    "includeLineForces": true,
    "includeBeamForces": true,
    "includeBeamMoments": false,
    "maxItems": 50
  }
}
```

`post.read_result_steps` returns this structure:

```json
{
  "taskId": 1,
  "taskName": "静力分析1",
  "typeKey": "static",
  "status": "completed",
  "hasResult": true,
  "maxItems": 50,
  "maxItemsLimit": 5000,
  "stepCount": 1,
  "loadSteppingEnabled": false,
  "completedStepCount": 1,
  "steps": [
    {
      "index": 1,
      "loadFactor": 1.0,
      "success": true,
      "message": "Static step 1/1",
      "residualNorm": 0.000001,
      "exitFlag": 1,
      "maxDisplacement": 0.012,
      "maxAbsLineForce": 140305.15,
      "maxAbsBeamForce": 151816.89,
      "nodes": [
        {
          "subnodeId": 10,
          "coord": [0.0, 0.0, 1.0],
          "referenceCoord": [0.0, 0.0, 0.99],
          "displacement": [0.0, 0.0, 0.01],
          "displacementMagnitude": 0.01
        }
      ],
      "nodesReturned": 1,
      "nodesTotal": 1,
      "nodesTruncated": false,
      "lineElementResults": [
        {
          "lineElementId": 20,
          "name": "索20",
          "family": "line",
          "axialForce": 140305.15
        }
      ],
      "lineElementResultsReturned": 1,
      "lineElementResultsTotal": 1,
      "lineElementResultsTruncated": false,
      "beamResults": [
        {
          "beamElementId": 30,
          "name": "梁30",
          "axialForce": 151816.89,
          "startMy": 100.0,
          "endMy": 120.0,
          "startMz": 80.0,
          "endMz": 90.0
        }
      ],
      "beamResultsReturned": 1,
      "beamResultsTotal": 1,
      "beamResultsTruncated": false
    }
  ]
}
```

For driven simulation steps, each step uses `targetLength` instead of `loadFactor`. If any `...Truncated` field is `true`, continue with a narrower request by specifying `stepIndices`, `subnodeIds`, `lineElementIds`, or `beamElementIds`. For line element axial-force details, read `steps[].lineElementResults[].axialForce`. For beam axial-force details, read `steps[].beamResults[].axialForce`. For beam end moments, set `includeBeamMoments: true` and read `startMy`, `endMy`, `startMz`, and `endMz`.

```json
{"tool": "post.show_result", "parameters": {"taskId": 1, "previewKind": "displacement:total"}}
```

Valid preview examples:

```json
{"tool": "post.show_result", "parameters": {"taskId": 1, "previewKind": "finalshape"}}
{"tool": "post.show_result", "parameters": {"taskId": 1, "previewKind": "displacement:x"}}
{"tool": "post.show_result", "parameters": {"taskId": 1, "previewKind": "internalforce:axial"}}
{"tool": "post.show_result", "parameters": {"taskId": 1, "previewKind": "internalforce:moment_y"}}
{"tool": "post.show_result", "parameters": {"taskId": 1, "previewKind": "static_animation"}}
{"tool": "post.show_result", "parameters": {"taskId": 2, "previewKind": "driven_animation"}}
```

```json
{"tool": "post.export_image", "parameters": {"path": "D:/temp/cgcs_result.png", "width": 1920, "height": 1080}}
```
