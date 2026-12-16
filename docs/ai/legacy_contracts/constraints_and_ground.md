### Constraints And Ground

```json
{
  "tool": "constraint.create_supports",
  "parameters": {
    "supports": [
      {"name": "S1", "targetSubnodeId": 1, "fixX": true, "fixY": true, "fixZ": true}
    ]
  }
}
```

```json
{
  "tool": "constraint.create_kinematic",
  "parameters": {
    "constraints": [
      {"type": "spherical", "name": "K1", "subnodeIds": [1, 2]}
    ]
  }
}
```

```json
{
  "tool": "constraint.update",
  "parameters": {
    "constraints": [
      {
        "id": 1,
        "type": "Support",
        "targetSubnodeId": 10,
        "fixedTranslations": [true, true, true],
        "fixedRotations": [false, false, false],
        "prescribedTranslation": [0, 0, 0],
        "prescribedRotation": [0, 0, 0]
      }
    ]
  }
}
```

```json
{
  "tool": "ground.set",
  "parameters": {
    "enabled": true,
    "groundZ": 0,
    "stiffness": 100000,
    "activationDistance": 0,
    "smoothWidth": 0.001,
    "planeSize": 20
  }
}
```
