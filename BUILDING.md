# Windows x64 · 从源码编译

1. [下载源码](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip)，完整解压到较短的可写路径，如 `D:\CGCS`。
2. 双击 **`build.bat`**。若缺少微软 C++ 工具，阅读许可条款后输入 `y` 并确认安装。若提示重启，重启后再运行一次。
3. 看到 **Build succeeded** 后，打开 `build\Release\cgcs.exe`。修改代码后再次双击即可增量编译。

首次构建需要联网，建议预留数十 GB。脚本会复用已有工具，按需下载依赖。没有缓存时可能需要数小时。

**English**　Extract the [source ZIP](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip) to a short, writable path. Double-click **`build.bat`**. If prompted, review the Microsoft terms and approve installation. Restart and rerun if needed. The first build may take several hours and tens of GB. After **Build succeeded**, open `build\Release\cgcs.exe`.

| 命令 / Command | 用途 / Purpose |
|---|---|
| `build.bat --check` | 仅检查环境 / Detect tools without installing |
| `build.bat --jobs 2` | 限制并行编译任务数 / Limit parallel jobs |
| `build.bat --tests` | 加测文档导入、地面接触和共旋梁 / Reader, contact and beam tests |
| `build.bat --package` | 在 `dist` 生成安装包和免安装版 / Create both packages |
| `build.bat --no-pause` | 脚本调用 / Skip the final keypress |

<details>
<summary>遇到问题 / Troubleshooting</summary>

- 查看窗口或 `build\build.log` 末尾的错误。网络中断后保留 `build` 并重试。<br>
  Check the console or the end of `build\build.log`. Keep `build` when retrying downloads.
- 缺少 SDK 时，在 Visual Studio Installer 中添加“使用 C++ 的桌面开发”、MSVC v143 和 Windows SDK。<br>
  In Visual Studio Installer, add Desktop development with C++, MSVC v143 and the Windows SDK.
- 移动源码或更换工具链后，保留旧构建目录的备份，在新路径重新构建。<br>
  After moving the project or switching toolchains, set the old `build` directory aside and rebuild.

</details>

<details>
<summary>自定义环境与手动编译 / Advanced setup</summary>

Optional overrides for `build.bat` include `QT_ROOT_DIR` (Qt 6.8.3 MSVC x64), `VCPKG_ROOT` (bootstrapped checkout at the manifest baseline), `CGCS_TOOLS_DIR` (trusted tool cache) and `CGCS_PORTABLE_PYTHON=1` (private Python 3.12).

For a manual build, use the VS 2022 x64 developer prompt with MSVC, Windows SDK, Git, CMake 3.25+, Ninja and Python 3.10–3.14. Set `QT_ROOT_DIR` to the kit with Qt SVG and `VCPKG_ROOT` to a bootstrapped [vcpkg](https://github.com/microsoft/vcpkg) checkout. Run from the repository root.

```bat
set "PATH=%QT_ROOT_DIR%\bin;%PATH%"
python -m venv build\py
build\py\Scripts\python -m pip install -r tools\import_reader\requirements.txt
build\py\Scripts\python tools\import_reader\package.py
cmake --preset msvc-release
cmake --build --preset msvc-release --parallel 4
python tools\prepare_gmsh.py --dist dist
build\Release\cgcs.exe --verify-backends
build\Release\cgcs.exe --verify-examples
build\py\Scripts\python tools\check_examples.py
```

The Release preset enables Intel oneMKL / PARDISO. To use Eigen alone, configure a clean build with `-DCGCS_ENABLE_MKL=OFF`. The package tests require MKL. To relink CasADi, replace its headers, import library and DLLs together under `external/include`, `external/lib` and `external/bin`, then rebuild.

</details>

<details>
<summary>分发与验证 / Packaging and verification</summary>

Packaging needs the offline reader, Visual C++ x64 redistributable files and the .NET Framework 4.8 C# compiler. See `tools/package_windows.py --help` for the CRT override.

Keep `CGCS_USE_GMSH_DLL=OFF`. The standalone Gmsh 4.15.2 program exchanges GEO and MSH files with CGCS. TQMesh is the fallback. Ship the matching Gmsh source from `dist` alongside the packages. See [third-party notices](THIRD_PARTY_NOTICES.md).

`--verify-examples` checks file loading. `check_examples.py` checks saved results. For solver tests see the [source guide](docs/SOURCE.md).

</details>
