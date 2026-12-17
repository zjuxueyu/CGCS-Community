# CGCS

[简体中文](../README.md) · [Website](https://zjuxueyu.github.io/CGCS-Community/?lang=en) · [Quick start](QUICKSTART.md#english) · [Source guide](SOURCE.md)

Model structures, machines and robots with cables (including continuous cables), bars, beams, membranes and rigid bodies. Run nonlinear static and dynamic analyses and optimize the design.

**Windows x64**　[Installer](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe) · [Portable ZIP](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-portable.zip)　|　To build from source, [download the ZIP](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip), extract it and double-click [`build.bat`](../BUILDING.md).

| [Six-strut robot](../examples/01-Robot.cgcs) | [Space frame](../examples/02-Frame.cgcs) | [Umbrella membrane](../examples/03-Membrane.cgcs) |
|:---:|:---:|:---:|
| ![Robot after release](images/drop.jpg) | ![Cable-supported frame](images/frameAI.jpg) | ![Membrane stress](images/umbrella.jpg) |
| First recorded contact at 0.79 s | Peak displacement of 42.96 mm | Uniform stress of about 2 MPa |

Press **F1** to view the saved results or [download the examples separately](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-Examples.zip).

- **Rigid–flexible modeling**　Study sliding and friction as continuous cables pass through guides on rigid bodies.
- **Nonlinear analysis**　Use automatic differentiation to simulate cable dome lifting and tensioning, mechanism motion and contact.
- **Form design**　Find equilibrium shapes and self-stress modes, and optimize cable and strut layouts.
- **AI assistance**　Select cables, right-click **Ask AI** and type “Double the initial tension in the selected cables.”

The [draft terms](../LICENSE.md) restrict commercial redistribution only for releases that explicitly adopt them with the rights holder’s approval.

[Third-party notices](../THIRD_PARTY_NOTICES.md) · [Contribute](CONTRIBUTING.md) · [Security](SECURITY.md)
