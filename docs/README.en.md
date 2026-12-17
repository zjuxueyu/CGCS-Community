# CGCS

[简体中文](../README.md) · [Website and demos](https://zjuxueyu.github.io/CGCS-Community/?lang=en) · [Download for Windows](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe) · [Source guide](SOURCE.md)

**CGCS** (Constrained General Cable Structures) is a desktop application for nonlinear analysis and optimization in structural engineering, mechanical engineering and robotics. You can combine cables, including continuous cables, with bars, beams, membranes and rigid bodies in a single 3D model, solve for static equilibrium and dynamic response, and replay the results.

CGCS uses **generalized degrees of freedom** to describe nodal translations, rotations of beam cross-sections and rigid-body motion. A **single energy functional** combines element strain energies, the potential of external loads and constraint terms. **Automatic differentiation** yields the equilibrium and constraint equations and their Jacobian. Depending on the analysis or optimization task, CGCS uses general-purpose nonlinear solution strategies such as trust-region methods and homotopy continuation.

**[Rigid–flexible modeling](https://zjuxueyu.github.io/CGCS-Community/?lang=en#coupled)**　CGCS solves rigid-body motion and cable sliding together. In a cable-driven arm, for example, you can study how joint rotation and friction at guides affect tension in each segment.

**[Nonlinear analysis](https://zjuxueyu.github.io/CGCS-Community/?lang=en#solver)**　Lifting and tensioning a cable dome in stages can produce large displacements and abrupt changes in stiffness as slack cables become taut. CGCS uses variable scaling and adaptive damping to improve convergence in such highly nonlinear problems. When simulating a robot falling and rebounding, the solver automatically halves the time step and retries if Newton iterations fail to converge at impact.

**[Form design and optimization](https://zjuxueyu.github.io/CGCS-Community/?lang=en#design)**　Find an equilibrium surface for a prescribed membrane tension, compute self-stress modes for a given geometry and constraints, or select a cable and strut layout from a ground structure. Response gradients let you optimize node positions and prestress together.

**[Built-in AI agent](https://zjuxueyu.github.io/CGCS-Community/?lang=en#ai)**　Connect an AI service and describe your design goals in plain language. The agent can design a structure from scratch using CGCS tools to build the model, apply loads and constraints, find equilibrium shapes, run static and dynamic analyses, and interpret the results. In an existing model, it can edit selected members, optimize prestress and cross-sections, and investigate convergence failures using solver logs.

## Getting started

Press **F1** to open a bundled example and inspect its saved results. No AI service is required.

| [Six-strut robot](../examples/01-Robot.cgcs) | [Space frame](../examples/02-Frame.cgcs) | [Umbrella membrane](../examples/03-Membrane.cgcs) |
|:---:|:---:|:---:|
| ![Robot drop](images/drop.jpg) | ![Prestressed frame](images/frameAI.jpg) | ![Membrane form-finding](images/umbrella.jpg) |
| First recorded contact at 0.79 s | Peak displacement of 42.96 mm at node 54 | Uniform stress of about 2 MPa |

To try the agent, select several lower cables in the space frame, right-click and choose **Ask AI**.

> Keep the geometry, cross-sections and loads fixed. Vary each selected cable’s initial tension within 20% of its current value to minimize peak displacement. Compare the peak values before and after optimization and mark the node with the largest displacement on the model.

[Example walkthrough](QUICKSTART.md#english) · [Download the examples](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-Examples.zip)

## Installation

**Windows x64**　Run the [installer](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe) or extract the entire [portable ZIP](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-portable.zip) and open `cgcs.exe`.

**Building from source**　Extract the [source ZIP](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip) and double-click `build.bat`. The first build needs internet access. See the [build and test guide](../BUILDING.md).

## Contributing

If CGCS helps with your research or design work, consider starring the project or sharing an example you can make public.

[Report an issue](https://github.com/zjuxueyu/CGCS-Community/issues) · [Contribution guide](CONTRIBUTING.md) · [Security and privacy](SECURITY.md)

## License and contact

The [CGCS Community terms](../LICENSE.md) apply to official releases that explicitly adopt them with the rights holder’s approval. Under these terms, commercial redistribution requires separate written permission. [Third-party components](../THIRD_PARTY_NOTICES.md) retain their own licenses.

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
