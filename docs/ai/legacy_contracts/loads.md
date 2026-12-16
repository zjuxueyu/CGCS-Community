### Loads

Create loads with `groupName`. Use `load.query_groups` to resolve explicit group ids for analysis tasks and load updates.

```json
{"tool": "load.query_groups", "parameters": {}}
```

```json
{"tool": "load.create_group", "parameters": {"name": "Vertical load"}}
```

```json
{
  "tool": "load.create_point_loads",
  "parameters": {
    "loads": [
      {"name": "P1", "targetSubnodeId": 2, "groupName": "Vertical load", "fx": 0, "fy": 0, "fz": -1000}
    ]
  }
}
```

```json
{
  "tool": "load.create_line_loads",
  "parameters": {
    "loads": [
      {"name": "q1", "targetKind": "beam", "targetElementId": 12, "groupName": "Vertical load", "px": 0, "py": 0, "pz": -1000}
    ]
  }
}
```

```json
{
  "tool": "load.create_fitted_surface_loads",
  "parameters": {
    "loads": [
      {"name": "Roof pressure", "targetSubnodeIds": [1, 2, 3, 4], "groupName": "Wind load", "px": 0, "py": 0, "pz": -1000}
    ]
  }
}
```

```json
{
  "tool": "load.create_temperature_loads",
  "parameters": {
    "loads": [
      {
        "name": "Temperature",
        "groupName": "Temperature load",
        "deltaTemperature": 30,
        "thermalExpansionCoefficient": 1.2e-5,
        "targets": [
          {"targetKind": "line", "targetElementId": 1},
          {"targetKind": "beam", "targetElementId": 12}
        ]
      }
    ]
  }
}
```

Temperature loads are load-group objects. They support `analysisType=1` line elements and beam elements. They do not permanently change element initial strain.

```json
{
  "tool": "load.update",
  "parameters": {
    "pointLoads": [
      {"id": 1, "targetSubnodeId": 10, "groupId": 2, "load": [0, 0, -1000]}
    ],
    "lineLoads": [
      {"id": 2, "groupId": 2, "load": [0, 0, -1000]}
    ],
    "surfaceLoads": [
      {"id": 3, "groupId": 2, "load": [0, 0, -1000]}
    ]
  }
}
```
