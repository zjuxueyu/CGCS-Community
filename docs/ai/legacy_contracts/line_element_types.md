### Line Element Types

- `analysisType=0` is the specified-force line-element form. Use `forceValue` in N.
- `analysisType=1` is the elastic line-element form. Use `initialStrain`.
- For line-element `role`, map user words `索`/`拉索`/`钢索`/`cable`/`tendon` to `"Cable"` and `杆`/`压杆`/`撑杆`/`rod`/`strut` to `"Strut"`.
- Type1 uses the engineering-strain relation `restLength = currentPathLength / (1 + initialStrain)`.
- `initialStrain <= -1` is invalid. Positive `initialStrain` means the current geometry is longer than the original length.
- Default ordinary cable/rod/strut input: `analysisType=1`, `initialStrain=0`.
- `query.model_items` returns line-element `activeInput`; use that field as the active control for edits.
- `stiffness = E * A` when `E` and `A` are known, and `rhoOverE = density / E` when density and `E` are known.
- `model.create_beam_elements` is the correct tool when bending stiffness or moment results are required.
