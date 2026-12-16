# Windows x64 · 从源码构建 / Build from source

只想使用软件的用户请下载[安装版或免安装版](https://github.com/zjuxueyu/CGCS-Community/releases/latest)。本页供开发和复现实验使用。

## 双击编译 · Windows x64

1. 下载 [源码 ZIP](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip) 并全部解压。建议使用空间充足的本地磁盘和短目录，如 `D:\CGCS`。不要在压缩包中直接运行。也可以使用克隆的仓库。
2. 双击根目录的 **`build.bat`**。无需打开开发者命令行或手动设置环境变量。若找不到 Visual Studio 2022 C++ 工具，阅读微软条款后输入 `y`，在 Windows 管理员窗口确认安装。遇到重启提示，重启后再双击一次。
3. 等待最后显示 **构建完成 / Build succeeded**，打开 `build\Release\cgcs.exe`。按 F1 试用示例。修改 C++ 后再次双击同一脚本可增量编译。AI 服务需另行配置。

首次构建需要网络，耗时和磁盘空间主要取决于本机缓存。Open CASCADE 等库首次从源码编译时可能耗时数小时，建议预留数十 GB。已安装的兼容工具会优先复用。未找到的 Python、Git、Qt、CMake、Ninja 与 vcpkg 会自动准备。项目内生成文件集中在 `build` 和 `dist`，pip 和 vcpkg 也可能使用当前用户的缓存。脚本只在当前进程中设置环境变量。微软编译工具属于系统安装。

- **失败后**　查看 `build\build.log` 末尾的错误，排除问题后再次双击。Python 启动前的报错直接显示在窗口中。下载中断时保留 `build` 可以复用已有文件。网络需要能访问 GitHub、NuGet、PyPI、Qt、微软和 gmsh.info 等站点。
- **缺少 SDK**　在 Visual Studio Installer 的“修改”里勾选“使用 C++ 的桌面开发”、MSVC v143 x64/x86 和 Windows 10 或 11 SDK。
- **路径过长、目录移动或切换工具链**　关闭 CGCS，把旧 `build` 目录重命名留存，再从短路径构建。不要把旧目录里的 CMake 缓存复制到新路径。
- **内存不足**　在源码目录的命令提示符运行 `build.bat --jobs 2`。磁盘紧张时可将整个源码目录解压到其他盘。

## Double-click build · Windows x64

Extract the entire [source ZIP](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip) to a short, writable directory. Double-click **`build.bat`**. Review the Microsoft terms and confirm installation and elevation if VS 2022 C++ Build Tools are missing. Restart and rerun if requested. After **Build succeeded**, open `build\Release\cgcs.exe`. The build includes the offline reader, oneMKL/PARDISO and standalone Gmsh. It checks both backends and the bundled examples.

The first build needs internet access. Allow tens of GB and potentially several hours for uncached native dependencies. Rerun after edits or interrupted downloads. See `build\build.log` or the console for setup errors. For a missing SDK, add Desktop development with C++, MSVC v143 and the Windows SDK in Visual Studio Installer. If relocating the source tree, keep your old build directory separate. AI access requires your own configuration.

| Command (cmd.exe) | 用途 / Purpose |
|---|---|
| `build.bat --check` | 仅检测，不下载或编译 / Detect the toolchain without installing or building |
| `build.bat --no-pause` | 脚本调用 / Build without waiting for a key |
| `build.bat --jobs 2` | 限制并行数 / Limit parallel jobs |
| `build.bat --tests` | 加测文档导入、动力接触与共旋梁 / Additional reader, ground contact and beam tests |
| `build.bat --package` | 另生成安装版和免安装包 / Also create both packages under `dist` |

Optional overrides include `QT_ROOT_DIR` (Qt 6.8.3 MSVC x64), `VCPKG_ROOT` (bootstrapped checkout at the manifest baseline), `CGCS_TOOLS_DIR` (a short local directory for shared tools), and `CGCS_PORTABLE_PYTHON=1` (use the private Python 3.12 runtime). Existing vcpkg checkouts at other commits are left untouched. Only share the tools directory with trusted builds. Qt is downloaded with aqtinstall when missing. The compiler installer is checked for a valid Microsoft signature. Private Python and MinGit archives are checked against pinned SHA-256 hashes. The launcher applies PowerShell settings to the build process only. Package creation also requires the CRT and .NET tools described below.

## 手动构建 / Manual toolchain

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
