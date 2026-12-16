### Membranes And Super Elements

```json
{
  "tool": "model.create_membrane_elements",
  "parameters": {
    "membranes": [
      {"name": "M1", "subnodeIds": [1, 2, 3], "analysisType": 1, "stiffness": 1000000, "forceValue": 0, "poissonRatio": 0.3, "rhoOverE": 0}
    ]
  }
}
```

```json
{
  "tool": "model.create_super_element",
  "parameters": {
    "name": "SE1",
    "subnodeIds": [1, 2],
    "diagonalStiffness": 10000,
    "referenceCoords": [[0, 0, 0], [1, 0, 0]],
    "enabled": true
  }
}
```
