### Query And Guide

```json
{"tool": "query.model_summary", "parameters": {}}
```

```json
{"tool": "query.model_items", "parameters": {"limit": 200}}
```

```json
{"tool": "query.selection", "parameters": {}}
```

```json
{"tool": "guide.query", "parameters": {"query": "line element type", "maxChars": 6000}}
```

Section names are returned directly by `query.model_items` in `elements[].sectionName` and `beamElements[].sectionName`.
