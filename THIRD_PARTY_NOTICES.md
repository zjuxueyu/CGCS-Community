# 第三方组件与源代码 / Third-party software

CGCS Community 0.12.0 for Windows x64 uses the following third-party works. Their own terms apply independently of the CGCS license. Copyright notices and license texts are in [licenses](licenses/) and the document reader's licenses directory. See [the linked source versions](licenses/vcpkg-sources.json).

| Component | Distribution and license |
|---|---|
| Qt 6.8.3 | Qt Core, GUI, Widgets, Network, XML, OpenGL, OpenGLWidgets, SVG, deployed plugins and translations. Dynamic libraries under LGPL v3. See [LGPL](licenses/Qt-LGPL-3.0.txt), [GPL](licenses/Qt-GPL-3.0.txt) and [component notices](licenses/qt-components/). |
| CasADi 3.7.2 | Dynamic libraries, plugins, import library and headers. [LGPL](licenses/CasADi-LGPL.txt). |
| Open CASCADE Technology 7.9.3 | Dynamic libraries. [LGPL 2.1](licenses/opencascade.txt) with [OCCT exception](licenses/OCCT-exception.txt). |
| Eigen 5.0.1 and Spectra 1.0.1 | Header-based mathematics libraries. See [Eigen](licenses/eigen3.txt) and [Spectra](licenses/spectra.txt) for MPL 2.0 and individual file terms. |
| Intel oneMKL 2025.2 | Unmodified x64 CPU runtimes and Intel OpenMP. See the [Intel Simplified Software License](licenses/oneMKL/license.rtf), [Intel notices](licenses/oneMKL/) and the [oneMKL licensing FAQ](https://www.intel.com/content/www/us/en/developer/articles/tool/onemkl-license-faq.html). Intel copyright and restrictions apply only to those components. |
| Gmsh 4.15.2 | Independent [Gmsh](https://gmsh.info/) command-line program under GPL v2 or later with the Gmsh exception. See tools/gmsh/LICENSE.txt and CREDITS.txt in the package. [Corresponding source](https://github.com/zjuxueyu/CGCS-Community/releases/download/v0.12.0/gmsh-4.15.2-source.tgz) is offered alongside the Windows downloads. The Gmsh program may be used, modified and redistributed under its own license, including independently of CGCS. |
| Geodesic and TQMesh | MIT, see [Geodesic](licenses/geodesic.txt) and [TQMesh](licenses/TQMesh.txt). |
| HiGHS, FCL, libccd, OctoMap | Optimization, collision and geometry dependencies. See [HiGHS](licenses/highs.txt), [FCL](licenses/fcl.txt), [libccd](licenses/ccd.txt) and [OctoMap](licenses/octomap.txt). |
| FreeType, libpng, zlib, bzip2, Brotli | Runtime dependencies of the Windows build. Individual notices are included in licenses. |
| Document reader | CPython, pypdf, defusedxml and the PyInstaller bootloader. See tools/import-reader/licenses inside the Windows package. The reader sources and build requirements are in tools/import_reader in the source tree. |
| Microsoft runtime | The Windows packages include selected Visual C++ runtime binaries from the MSVC redistributable directory. Microsoft terms apply. Building and distributing these files requires an appropriately licensed toolchain. The installer uses the system .NET Framework. |

For the official Windows package, matching upstream sources are provided with the [versioned release](https://github.com/zjuxueyu/CGCS-Community/releases/tag/v0.12.0) in **CGCS-Qt-Sources.zip** (qtbase, qtsvg, qttranslations) and **CGCS-Libraries-Sources.zip** (CasADi, OCCT with vcpkg port files, Eigen). Archive checksums are included. The source tree contains the CGCS build and packaging scripts. Rebuild against compatible libraries with the MSVC x64 ABI as described in [BUILDING.md](BUILDING.md). Use a separate copy of the portable directory to replace the corresponding DLLs and plugins.

Users may modify, replace or relink LGPL components and reverse engineer the combined work for debugging those modifications. Nothing in the CGCS terms restricts rights granted by third-party licenses. Keep the notices and provide corresponding source when redistributing as required by the applicable licenses. The distributed CGCS program exchanges GEO and MSH files with the separate, unmodified Gmsh executable. It can operate without Gmsh. The in-process Gmsh SDK is disabled for these packages. Retain corresponding source access and the applicable notices when redistributing Gmsh. External AI service accounts and credentials are not included.

Intel oneMKL 运行库按随附的 Intel 简化软件许可原样分发。Gmsh 可执行程序独立运行，采用 GPL v2 或更高版本并附原例外条款，CGCS 对商业分发的限制不适用于 Gmsh。随附的第三方组件分别适用其原许可。允许替换、重新链接 LGPL 组件及为调试这些修改所需的逆向工程。正式发布页同步提供对应的第三方源码包。再分发前请逐项复核所使用的版本、原许可、标注及源码提供义务。
