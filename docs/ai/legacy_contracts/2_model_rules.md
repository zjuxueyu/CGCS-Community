## 2. Model Rules

- `GeneralizedNode` owns one or more `Subnode`s.
- `LineElement` references ordered `subnodeIds`. Multi-subnode line elements are continuous cables.
- `BeamElement` is for axial plus bending stiffness.
- `MembraneElement` is for physical membrane stiffness.
- `SurfaceLoad` is load only; it is not membrane stiffness.
- Imported CAD/STL solids are generalized rigid nodes unless the user asks for meshing.
