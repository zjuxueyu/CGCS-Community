### View And Selection

Use selection tools only to control UI selection. Mutation tools still require explicit ids.

```json
{"tool": "view.fit", "parameters": {}}
```

```json
{
  "tool": "view.highlight_groups",
  "parameters": {
    "fitView": true,
    "groups": [
      {
        "label": "超限构件",
        "color": "red",
        "lineElementIds": [101, 102],
        "beamElementIds": [35]
      },
      {
        "label": "重点观察",
        "color": "orange",
        "subnodeIds": [58, 59]
      },
      {
        "label": "驱动单元",
        "color": "purple",
        "lineElementIds": [88]
      }
    ]
  }
}
```

```json
{"tool": "view.clear_highlights", "parameters": {}}
```

Use viewport annotations as a temporary annotation pen when text on the drawing area helps the user understand highlighted items. Annotations do not change the model.
When showing important results, warnings, maximum-response items, selected members, or design suggestions, prefer combining `view.highlight_groups` or `view.highlight_items` with `view.add_annotations` so the viewport contains both visual focus and a short Chinese explanation.
Viewport annotations are temporary and may be cleared automatically when the user switches result previews or returns to another model view.

```json
{
  "tool": "view.add_annotations",
  "parameters": {
    "clearExisting": true,
    "annotations": [
      {
        "text": "最大应力比 1.08",
        "color": "red",
        "placement": "auto",
        "target": {"kind": "beamElement", "id": 35}
      },
      {
        "text": "位移控制节点",
        "color": "blue",
        "placement": "topRight",
        "target": {"kind": "subnode", "id": 58}
      },
      {
        "text": "结构中心区域",
        "color": "gray",
        "placement": "bottomRight",
        "target": {"kind": "point", "x": 0, "y": 0, "z": 0}
      }
    ]
  }
}
```

```json
{"tool": "view.clear_annotations", "parameters": {}}
```

```json
{
  "tool": "view.highlight_items",
  "parameters": {
    "ownerNodeIds": [],
    "subnodeIds": [],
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

Allowed `color` values for `view.highlight_groups` and `view.add_annotations` are fixed to: `red`, `orange`, `yellow`, `green`, `blue`, `cyan`, `purple`, `gray`. Use one of these strings exactly. `segmentIndex` is `0` for ordinary line elements. `fitView` recenters the viewport after applying the highlight groups.

Allowed annotation `target.kind` values are fixed to: `subnode`, `ownerNode`, `lineElement`, `beamElement`, `constraint`, `pointLoad`, `lineLoad`, `surfaceLoad`, `point`.

```json
{
  "tool": "selection.set",
  "parameters": {
    "ownerNodeIds": [],
    "subnodeIds": [],
    "lineElementIds": [],
    "beamElementIds": [],
    "pointLoadIds": [],
    "lineLoadIds": [],
    "surfaceLoadIds": [],
    "constraintIds": []
  }
}
```

```json
{"tool": "selection.clear", "parameters": {}}
```
