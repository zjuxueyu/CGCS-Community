### Line Elements

`model.create_line_elements` uses top-level `elements`. `model.update_line_elements` and section tools use top-level `lineElementIds`. Selected/current line-element requests first call `query.selection`, then pass the returned `lineElementIds`.

Line-element `role` is optional and uses exactly `"Cable"` or `"Strut"` when classification is needed. `name` is optional; the program auto-names AI-created line elements as `索1`, `索2`, ... or `杆1`, `杆2`, ... from `role`.

Type1 creation:

```json
{
  "tool": "model.create_line_elements",
  "parameters": {
    "elements": [
      {
        "subnodeIds": [1, 2],
        "analysisType": 1,
        "role": "Cable",
        "stiffness": 1000000,
        "initialStrain": 0,
        "rhoOverE": 0
      }
    ]
  }
}
```

Type0 creation:

```json
{
  "tool": "model.create_line_elements",
  "parameters": {
    "elements": [
      {
        "subnodeIds": [1, 2],
        "analysisType": 0,
        "role": "Cable",
        "stiffness": 1000000,
        "forceValue": 100000,
        "rhoOverE": 0
      }
    ]
  }
}
```

Type1 update:

```json
{
  "tool": "model.update_line_elements",
  "parameters": {
    "lineElementIds": [1, 2],
    "initialStrain": 0.001
  }
}
```

Type0 update:

```json
{
  "tool": "model.update_line_elements",
  "parameters": {
    "lineElementIds": [3, 4],
    "forceValue": 100000
  }
}
```

Material/property update without force/strain control:

```json
{
  "tool": "model.update_line_elements",
  "parameters": {
    "lineElementIds": [1, 2],
    "role": "Cable",
    "stiffness": 1000000,
    "rhoOverE": 0,
    "elasticModulus": 160000000000,
    "area": 0.0001,
    "density": 7850,
    "frictionEnabled": false,
    "frictionWrapAngles": []
  }
}
```

```json
{"tool": "model.divide_cable", "parameters": {"elementId": 10, "segmentCount": 4}}
```

Selected/current cable merge requests use this selection-filter-merge flow.

```json
{"tool": "query.selection", "parameters": {}}
```

```json
{"tool": "query.model_items", "parameters": {"limit": 1000}}
```

Filter returned `elements` to ids that are also in `query.selection.lineElementIds` and match all conditions below. If fewer than two remain, ask the user to select the short cable segments to merge.

```json
{"family": "line", "role": "Cable", "subnodeIds": [1, 2]}
```

`model.merge_cables` fixed schema:

```json
{
  "tool": "model.merge_cables",
  "parameters": {
    "elementIds": [1, 2, 3]
  }
}
```

Accepted parameter: `elementIds` only. The array contains at least two existing ordinary two-node cable line elements.
