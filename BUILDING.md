# Windows x64 · 从源码构建 / Build from source

只想使用软件的用户请下载[安装版或免安装版](https://github.com/zjuxueyu/CGCS-Community/releases/latest)。本页供开发和复现实验使用。

## Toolchain

Use an x64 Visual Studio 2022 Developer Command Prompt with the C++ desktop workload, Windows SDK, Git, CMake 3.25+, Ninja and Python 3.10+ on PATH. Install Qt 6.8.3 for MSVC 2022 x64 with Qt SVG. Use a full checkout of [vcpkg](https://github.com/microsoft/vcpkg) with bootstrap-vcpkg.bat completed. Set VCPKG_ROOT to that checkout and QT_ROOT_DIR to the Qt kit containing bin, lib and plugins. Use a short writable path. The initial vcpkg build includes OCCT and can take substantial disk space and time.

```bat
git clone https://github.com/zjuxueyu/CGCS-Community.git
cd CGCS-Community
set "QT_PLUGINS=%QT_ROOT_DIR%\plugins"
set "VCVARS64=%VCINSTALLDIR%Auxiliary\Build\vcvars64.bat"
python -m venv build\py
build\py\Scripts\python -m pip install -r tools\import_reader\requirements.txt
build\py\Scripts\python tools\import_reader\package.py
cmake --preset msvc-release
cmake --build --preset msvc-release --parallel 4
python tools\prepare_gmsh.py --dist dist
build\Release\cgcs.exe --verify-backends
build\Release\cgcs.exe --verify-examples
build\py\Scripts\python tools\check_examples.py
build\py\Scripts\python tests\run_native_dynamic_ground_contact_tests.py --build-dir build/Release --vcvars "%VCVARS64%" --qt-plugins "%QT_PLUGINS%"
```

The application is `build\Release\cgcs.exe`. F1 opens the example picker. The independent Python reader enables offline extraction for document import. If you omit its build the GUI can still compile, but the Windows packaging step needs the reader. AI services require separate configuration. Do not submit private documents to a remote provider without authorization.

## Native dependencies

The vcpkg manifest selects Eigen, FCL, Spectra, HiGHS and Open CASCADE. The Release preset enables the vcpkg mkl feature, Eigen with oneMKL, and PARDISO (dynamic Intel threading, ILP64). Small dynamic systems may select Eigen SparseLU to avoid overhead. For an Eigen-only developer build configure with `-DCGCS_ENABLE_MKL=OFF` in a clean build directory. The release packaging tests require oneMKL. CasADi 3.7.2 MSVC x64 headers, import library and DLLs are under `external/include`, `external/lib` and `external/bin`. To relink a local rebuild, replace those three sets consistently, then rebuild in a clean directory. The third-party source archives and notices are described in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

### Gmsh and TQMesh

`tools/prepare_gmsh.py` downloads the official Windows x64 Gmsh 4.15.2 program archive and matching source from gmsh.info, verifies SHA-256, stages the independent executable with its notices in `build/Release/tools/gmsh` and puts source in `dist`. You may pass `--cache DIR` containing the two original archives. Distribute that source beside the two Windows packages. Use `cgcs.exe --verify-backends` to run a real PARDISO solve and a Gmsh mesh with a concave boundary and two interior points.

CGCS invokes the standalone program for supported membrane charts using standard GEO and MSH 2.2 files. TQMesh is the fallback if Gmsh is unavailable or its mesh is rejected. Keep `CGCS_USE_GMSH_DLL=OFF` in the distribution preset. This switch selects the optional **in-process DLL**, independent of CLI use. Do not ship a linked build under these terms without separate authorization.

## Build and check both packages

```bat
build\py\Scripts\python tools\package_windows.py --dist dist
```

Run from the same developer shell. The packaging script needs the Visual C++ x64 redistributable directory (`--crt` can override the default), the .NET Framework 4.8 C# compiler and a clean Release build. It tests extraction, file integrity, preservation of changed files on removal and loading the sample projects from the portable tree. It does not install into the developer's profile. The installer is per-user. It writes versioned shortcuts and a Windows uninstall entry, keeps modified files, and leaves a small removal helper in the application parent directory. A fresh Windows machine, graphical smoke testing, release licensing and Authenticode signing are separate release checks.

更多计算测试见 [源码导览](docs/SOURCE.md)。部分研究测试需自备外部数据或第三方软件。`--verify-examples` 验证文件可读性，`check_examples.py` 复核保存结果，两者都不代替重新求解与工程校核。
