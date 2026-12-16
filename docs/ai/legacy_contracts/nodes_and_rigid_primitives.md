### Nodes And Rigid Primitives

`model.create_single_nodes` returns both `nodeId` and `subnodeId`. Use returned `subnodeId` for elements, loads, constraints, and super elements.

```json
{
  "tool": "model.create_single_nodes",
  "parameters": {
    "nodes": [
      {"name": "N1", "x": 0, "y": 0, "z": 0, "mass": 0},
      {"name": "N2", "x": 10, "y": 0, "z": 0, "mass": 0}
    ]
  }
}
```

```json
{
  "tool": "model.update_nodes",
  "parameters": {
    "nodes": [
      {
        "nodeId": 1,
        "mass": 0,
        "subnodes": [
          {"subnodeId": 1, "coord": [0, 0, 0], "active": true}
        ]
      }
    ]
  }
}
```

```json
{
  "tool": "model.create_rigid_primitives",
  "parameters": {
    "primitives": [
      {"type": "sphere", "name": "Rigid 1", "x": 0, "y": 0, "z": 0, "radius": 1, "latitudeSegments": 12, "longitudeSegments": 24, "mass": 0}
    ]
  }
}
```
