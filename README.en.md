# CGCS

**Structural engineering · Mechanical engineering · Robotics**　|　[简体中文](README.md)

Build systems from cables (including continuous cables), bars, beams, membranes and rigid bodies. Run nonlinear static and dynamic analyses and optimize the design.

**[Website](https://zjuxueyu.github.io/CGCS-Community/)** · **[Windows installer](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe)** · **[Portable ZIP](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-portable.zip)** · **[Starter projects](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-Examples.zip)**

On first launch or with **F1**, open a personal copy of a bundled project.

**Build from source on Windows x64**　Extract the [source ZIP](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip) and double-click `build.bat`. The first build downloads dependencies and asks before installing missing Microsoft C++ tools. Run `build\Release\cgcs.exe` when it finishes. [Build guide and troubleshooting](BUILDING.md)

[Getting started](docs/QUICKSTART.md#english) · [Explore the source](docs/SOURCE.md) · [Examples](examples/)

Both Windows packages include **Intel oneMKL / PARDISO** and the standalone **Gmsh 4.15.2** program.

## First run

When does a six-strut robot hit the ground after its suspension cable breaks? Open `01-Robot.cgcs` and replay the saved dynamic analysis. The cable breaks at 0.50 s. Step through the results near 0.79 s to see the first recorded ground contact.

| [Six-strut robot](examples/01-Robot.cgcs) | [Space frame](examples/02-Frame.cgcs) | [Umbrella membrane](examples/03-Membrane.cgcs) |
|---|---|---|
| ![Robot](docs/images/drop.jpg) | ![Frame](docs/images/frameAI.jpg) | ![Membrane](docs/images/umbrella.jpg) |
| Release and rebound | Peak displacement | Uniform-stress form-finding |

## What you can explore

- **Rigid–flexible modeling**　Connect cables to rigid bodies and study sliding and friction at multiple guides.
- **Nonlinear analysis**　Use automatic differentiation to formulate equilibrium equations. Follow cable dome erection, mechanism motion and robot drops.
- **Form design**　Explore membrane form-finding, self-stress modes and topology optimization.
- **AI assistance**　Select cables, right-click to ask the assistant to change their initial tension, then compare displacements. The starter projects already include saved results.

For issue reports, include the version, a minimal reproducible model, the steps and the expected result. Remove private data and credentials before sharing.

---

[Build and test](BUILDING.md) · [Contribute](CONTRIBUTING.md) · [Security](SECURITY.md) · [Third-party notices](THIRD_PARTY_NOTICES.md)

**Source availability**　[CGCS Community terms](LICENSE.md) restrict commercial redistribution and apply only to explicitly approved official releases.
