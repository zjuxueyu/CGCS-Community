### Grouping, Merge, Delete

```json
{"tool": "group.auto_group", "parameters": {"targetType": "beams", "ids": [1, 2, 3], "candidateIndex": 0}}
```

```json
{"tool": "model.merge_nodes", "parameters": {"nodeIds": [1, 2]}}
```

For selected subnodes that should be deleted as nodes, map each selected `subnodeId` to `ownerNodeId` via `query.model_items`, then pass those owner ids as `nodeIds`.

```json
{
  "tool": "model.delete_items",
  "parameters": {
    "nodeIds": [],
    "lineElementIds": [],
    "beamElementIds": [],
    "pointLoadIds": [],
    "lineLoadIds": [],
    "surfaceLoadIds": [],
    "constraintIds": [],
    "superElementIds": []
  }
}
```
