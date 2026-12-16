### Section Libraries

Use section tools for circular steel tube and cable section selection. Copy `sectionName` exactly from query/select results.

```json
{
  "tool": "section.query_tube_library",
  "parameters": {
    "keyword": "space_frame",
    "minOuterDiameter": 48,
    "maxOuterDiameter": 219,
    "minThickness": 3,
    "maxThickness": 8,
    "limit": 20
  }
}
```

```json
{
  "tool": "section.select_tube",
  "parameters": {
    "memberRole": "space frame beam",
    "memberLength": 3,
    "axialForce": 80000,
    "bendingMoment": 3000,
    "allowableStress": 160000000,
    "safetyFactor": 1.2,
    "maxSlenderness": 180,
    "limit": 5
  }
}
```

```json
{
  "tool": "section.apply_tube_to_beams",
  "parameters": {
    "beamElementIds": [12],
    "sectionName": "CHS 114x4.0",
    "E": 206000000000,
    "density": 7850,
    "poissonRatio": 0.3
  }
}
```

```json
{
  "tool": "section.apply_tube_to_line_elements",
  "parameters": {
    "lineElementIds": [101],
    "sectionName": "CHS 76x3.5",
    "E": 206000000000,
    "density": 7850,
    "role": "Strut",
    "analysisType": 1,
    "initialStrain": 0
  }
}
```

Type0 line-element tube replacement uses `forceValue`:

```json
{
  "tool": "section.apply_tube_to_line_elements",
  "parameters": {
    "lineElementIds": [102],
    "sectionName": "CHS 76x3.5",
    "E": 206000000000,
    "density": 7850,
    "role": "Strut",
    "analysisType": 0,
    "forceValue": 100000
  }
}
```

```json
{
  "tool": "section.query_cable_library",
  "parameters": {
    "keyword": "prestress",
    "minDiameter": 12,
    "maxDiameter": 36,
    "limit": 20
  }
}
```

```json
{
  "tool": "section.select_cable",
  "parameters": {
    "memberRole": "prestress cable",
    "axialForce": 200000,
    "safetyFactor": 2,
    "minBreakingForce": 400000,
    "limit": 5
  }
}
```

```json
{
  "tool": "section.apply_cable_to_line_elements",
  "parameters": {
    "lineElementIds": [101],
    "sectionName": "Cable 15.2mm",
    "role": "Cable"
  }
}
```

Cable section replacement preserves each target element's existing control type: type0 keeps its current `forceValue`, and type1 receives a derived `initialStrain` so `E*A*initialStrain` remains unchanged after the new cable section is applied.

Optimization tool split:

- Prestress control: use `structure.optimize` (prestressGroups) for type1 prestress sensitivity optimization.
- Section sizing/replacement: use `section.optimize_full_stress` for beam and line-element section selection from libraries.
