# CGCS

**[Project homepage](https://zjuxueyu.github.io/CGCS-Community/?lang=en)**

[简体中文](../README.md) · [Windows installer](https://github.com/zjuxueyu/CGCS-Community/releases/download/v0.12.1/CGCS_Setup.exe) · [Portable ZIP](https://github.com/zjuxueyu/CGCS-Community/releases/download/v0.12.1/CGCS-portable.zip) · [Examples](https://github.com/zjuxueyu/CGCS-Community/releases/download/v0.12.1/CGCS-Examples.zip) · [Source](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/SOURCE.md)

**CGCS** (Constrained General Cable Structures) is a desktop application for nonlinear analysis and optimization in structural engineering, mechanical engineering and robotics. You can combine cables, including continuous cables, with bars, beams, membranes and rigid bodies in a single 3D model, solve for static equilibrium and dynamic response, and replay the results.

<details>
<summary><strong>v0.12.1 · What’s new</strong>　2027-01-01</summary>

**v0.12.1 · Software updates and drive controls**

- Open **F1 → Check for updates** or press **Ctrl+Alt+U**. CGCS checks GitHub Releases on startup and offers a matching incremental download when available. [Update guide](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/UPDATES.md)
- **Upgrading from v0.12.0** requires a one-time manual upgrade. Use the [incremental installer](https://github.com/zjuxueyu/CGCS-Community/releases/download/v0.12.1/CGCS-Update-0.12.0-to-0.12.1.exe) for a standard installation or extract the new portable ZIP to a fresh directory.
- Edit cable, joint, support and inflation histories together. Select [sliding cable segments](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/SLIDING_CABLES.md) to control reel-in or payout. [Sealed-gas modal analysis](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/SEALED_GAS.md) includes the effect of gas compression on stiffness.

**v0.12.0 · Membrane patterning**

- [Generate cut lines](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/MEMBRANE_CUTTING.md#english) along cables and beams, edit individual lines and save them in the project. Compare shared seam lengths on flattened panels and export DXF drawings.
- Reconstruct the model from net panel dimensions. Compare shape, membrane forces, cable tensions and support reactions under the same loads. Export CSV results before deciding whether to apply the model.

**v0.11.0 · Contact, impact and drives**

- Select [contact surfaces](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/SURFACE_CONTACT_PLAYBACK.md), preview collision shapes or detect rigid-body collisions automatically. Follow the carriage and cable tension in the [bistable drop test](#bistable-drop-test).
- Combine [sliding cables](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/SLIDING_CABLES.md) and finite-radius pulleys with [axial springs and dampers](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/AXIAL_SPRINGS.md).
- Compare prescribed joint motion with motor limits. Press **Ctrl+Alt+R** to open the [rigid–flexible quadruped](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/ROBOTICS.md).
- Follow response curves during [playback](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/VIEWPORT_RENDERING.md). Reaction calculations now account for [redundant constraints](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/docs/REDUNDANT_CONSTRAINTS.md) during impact, equilibrium and stability analysis.

[Version source](https://github.com/zjuxueyu/CGCS-Community/tree/v0.12.1) · [Previous versions](https://github.com/zjuxueyu/CGCS-Community/releases)

</details>

CGCS uses **generalized degrees of freedom** to describe nodal translations, rotations of beam cross-sections and rigid-body motion. A **single energy functional** combines element strain energies, the potential of external loads and constraint terms. **Automatic differentiation** yields the equilibrium and constraint equations and their Jacobian. Depending on the analysis or optimization task, CGCS uses general-purpose nonlinear solution strategies such as trust-region methods and homotopy continuation.

**Rigid–flexible modeling**　CGCS solves for rigid-body motion, joint drives and flexible deformation together by enforcing compatibility and equilibrium at their connections. As a continuous cable slides through a guide, unstressed length transfers between adjacent segments. The friction coefficient and wrap angle bound the ratio of tensions on either side.

**Nonlinear analysis**　The static solver updates internal forces and tangent stiffness at the current configuration and iterates to equilibrium. Variable scaling and adaptive damping help improve convergence in highly nonlinear or ill-conditioned problems. For dynamics, CGCS discretizes the equations of motion with the Newmark or HHT-α method and iterates to dynamic equilibrium within each time step. The friction-cone solver handles surface contact, rigid-body collisions and ground contact together.

**Form design and optimization**　Form-finding determines the equilibrium geometry for prescribed internal forces and boundary conditions. For a given geometry, force-finding projects out constraint reactions and extracts self-stress modes from the null space of the projected equilibrium matrix. Implicit differentiation of the equilibrium equations yields the response sensitivities needed to optimize node positions, prestress and cross-sectional properties together.

**Built-in AI agent**　Once connected to an AI service, the agent interprets natural language instructions in the context of the current model and selection. It breaks design goals into modeling, analysis and optimization steps and calls CGCS tools to carry them out. The agent uses the updated model state, analysis results and solver logs to check design requirements, diagnose convergence issues and adjust subsequent steps.

## Getting started

Press **F1** to open a bundled example and inspect its saved results. No AI service is required.

| [Six-strut robot](../examples/01-Robot.cgcs) | [Space frame](../examples/02-Frame.cgcs) | [Umbrella membrane](../examples/03-Membrane.cgcs) |
|:---:|:---:|:---:|
| ![Robot drop](images/drop.jpg) | ![Prestressed frame](images/frameAI.jpg) | ![Membrane form-finding](images/umbrella.jpg) |
| First recorded contact at 0.79 s | Peak displacement of 42.96 mm at node 54 | Uniform stress of about 2 MPa |

To try the agent, select several lower cables in the space frame, right-click and choose **Ask AI**.

> Keep the geometry, cross-sections and loads fixed. Vary each selected cable’s initial tension within 20% of its current value to minimize peak displacement. Compare the peak values before and after optimization and mark the node with the largest displacement on the model.

[Example walkthrough](QUICKSTART.md#english) · [Download the examples](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-Examples.zip)

### Bistable drop test

A 1.5 kg hammer falls 510 mm along twin guides and strikes the carriage. The initial cable tension is 200 N. The two views show the test rig and the carriage alongside hammer travel Δz and cable tension T.

![Hammer impact and cable response](images/drop-510-200.gif)

[Interactive replay](https://zjuxueyu.github.io/CGCS-Community/?lang=en#impact) · [Download Drop-510_200.cgcs](https://github.com/zjuxueyu/CGCS-Community/raw/refs/heads/gh-pages/projects/Drop-510_200.cgcs)

Under **Modeling**, select **Go to impact** to view the first saved frame with hammer–carriage contact (0.325 s). Drag the timeline to inspect individual frames or export the data as CSV.

## Installation

**Windows x64**　Run the [installer](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe) or extract the entire [portable ZIP](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-portable.zip) and open `cgcs.exe`.

**Building from source**　Extract the [source ZIP](https://github.com/zjuxueyu/CGCS-Community/archive/refs/tags/v0.12.1.zip) and double-click `build.bat`. The first build needs internet access. See the [build and test guide](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/BUILDING.md).

## Contributing

If CGCS helps with your research or design work, consider starring the project or sharing an example you can make public.

[Report an issue](https://github.com/zjuxueyu/CGCS-Community/issues) · [Contribution guide](CONTRIBUTING.md) · [Security and privacy](SECURITY.md)

## License and contact

CGCS Community v0.12.1 is available in source form under the [CGCS Community terms](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/LICENSE.md). Commercial redistribution requires separate written permission. [Third-party components](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.1/THIRD_PARTY_NOTICES.md) retain their own licenses.

For research collaborations, engineering questions or commercial licensing, contact [xueyu@bjut.edu.cn](mailto:xueyu@bjut.edu.cn).

## Key publications

If you use these methods for form-finding or stability analysis in your research, please cite the relevant papers.

**[A unified energy-based framework for form-finding of general tensegrity structures with sliding cables and rigid bodies](https://doi.org/10.1016/j.engstruct.2025.120259)**<br>
Yu Xue, Yafeng Wang, Wei Wang, Guojun Sun, Jinzhi Wu, Yaozhi Luo. *Engineering Structures* **334**, 120259 (2025).

<details>
<summary>BibTeX</summary>

```bibtex
@article{Xue2025SlidingCables,
  author  = {Xue, Yu and Wang, Yafeng and Wang, Wei and
             Sun, Guojun and Wu, Jinzhi and Luo, Yaozhi},
  title   = {A unified energy-based framework for form-finding of general tensegrity structures
             with sliding cables and rigid bodies},
  journal = {Engineering Structures},
  year    = {2025},
  volume  = {334},
  pages   = {120259},
  doi     = {10.1016/j.engstruct.2025.120259}
}
```

</details>

**[Form-finding and stability analysis of tensegrity with interconnected rigid bodies](https://doi.org/10.1016/j.ijmecsci.2025.110890)**<br>
Yu Xue, Guojun Sun, Yafeng Wang, Ziheng Li, Jinzhi Wu, Yaozhi Luo. *International Journal of Mechanical Sciences* **307**, 110890 (2025).

<details>
<summary>BibTeX</summary>

```bibtex
@article{Xue2025InterconnectedRigidBodies,
  author  = {Xue, Yu and Sun, Guojun and Wang, Yafeng and
             Li, Ziheng and Wu, Jinzhi and Luo, Yaozhi},
  title   = {Form-finding and stability analysis of tensegrity
             with interconnected rigid bodies},
  journal = {International Journal of Mechanical Sciences},
  year    = {2025},
  volume  = {307},
  pages   = {110890},
  doi     = {10.1016/j.ijmecsci.2025.110890}
}
```

</details>
