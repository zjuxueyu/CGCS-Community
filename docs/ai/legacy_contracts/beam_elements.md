### Beam Elements

For AI-created beam elements, omit `name` unless the user explicitly asks for a specific custom name. The program will assign compact tree names automatically: `梁1`, `梁2`, ...

```json
{
  "tool": "model.create_beam_elements",
  "parameters": {
    "beams": [
      {
        "startSubnodeId": 1,
        "endSubnodeId": 2,
        "E": 206000000000,
        "A": 0.0001,
        "Iy": 1e-8,
        "Iz": 1e-8,
        "J": 1e-8,
        "density": 7850,
        "poissonRatio": 0.3,
        "enabled": true
      }
    ]
  }
}
```

```json
{
  "tool": "model.update_beam_elements",
  "parameters": {
    "beamElementIds": [12],
    "E": 206000000000,
    "A": 0.0001,
    "Iy": 1e-8,
    "Iz": 1e-8,
    "J": 1e-8,
    "density": 7850,
    "poissonRatio": 0.3,
    "enabled": true
  }
}
```
