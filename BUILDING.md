# 在 Windows x64 上从源码编译 CGCS

首次编译需要联网，建议预留数十 GB 磁盘空间。脚本会优先使用已有工具，按需下载依赖。没有缓存时，整个过程可能需要数小时。

1. [下载源码](https://github.com/zjuxueyu/CGCS-Community/archive/refs/tags/v0.12.1.zip)，完整解压到路径较短、可写的目录，例如 `D:\CGCS`。
2. 双击 **`build.bat`**。如果缺少微软 C++ 编译工具，请阅读许可条款，确认同意后输入 `y`，按提示完成安装。若系统要求重启，请在重启后再次运行脚本。
3. 看到 **构建完成** 后，打开 `build\Release\cgcs.exe`。修改源码后，再次双击 `build.bat` 即可增量编译。

## 常用命令

在源码根目录打开命令提示符，按需运行以下命令。

| 命令 | 用途 |
|---|---|
| `build.bat --check` | 只检查环境，不安装工具或编译程序 |
| `build.bat --jobs 2` | 最多同时运行两个编译任务，适合内存有限的电脑 |
| `build.bat --tests` | 编译后额外测试版本更新、增量包、文档导入、地面接触和共旋梁 |
| `build.bat --package` | 编译后在 `dist` 目录生成安装包和免安装压缩包 |
| `build.bat --no-pause` | 结束时不等待按键，适合从其他脚本调用 |

<details>
<summary>常见问题</summary>

- **编译失败**　查看命令窗口或 `build\build.log` 末尾的错误信息。
- **下载中断**　保留 `build` 目录，网络恢复后重新运行 `build.bat`。
- **缺少编译器或 Windows SDK**　打开 Visual Studio 安装程序，勾选“使用 C++ 的桌面开发”，确认已选择 MSVC v143 和 Windows SDK。
- **移动了源码或更换了编译工具**　将原来的 `build` 目录改名备份，再运行 `build.bat` 重新编译。

</details>

<details>
<summary>自定义环境与手动编译</summary>

使用 `build.bat` 时，以下环境变量均为可选项。

| 环境变量 | 用途 |
|---|---|
| `QT_ROOT_DIR` | 指向含 Qt SVG 的 Qt 6.8.3 安装目录，选择 MSVC 2022 x64 版本 |
| `VCPKG_ROOT` | 指向已初始化的 [vcpkg](https://github.com/microsoft/vcpkg) 目录，当前提交须与 `vcpkg.json` 中的 `builtin-baseline` 一致 |
| `CGCS_TOOLS_DIR` | 指定可信的工具缓存目录，默认使用 `build\tools` |
| `CGCS_PORTABLE_PYTHON=1` | 强制使用构建脚本管理的独立 Python 3.12 环境 |

如需手动编译，请打开 Visual Studio 2022 的 x64 开发人员命令提示符，确认已安装 MSVC、Windows SDK、Git、CMake 3.25 或更高版本、Ninja 和 64 位 Python 3.10 至 3.14。按上表设置 `QT_ROOT_DIR` 和 `VCPKG_ROOT`，然后在源码根目录依次执行以下命令。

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

- **计算后端**　`msvc-release` 预设默认启用 Intel oneMKL 和 PARDISO。若只使用 Eigen，请在全新的构建目录中配置 CMake，并添加 `-DCGCS_ENABLE_MKL=OFF`。打包验证需要启用 MKL。
- **更换 CasADi 版本**　请同时替换 `external/include` 中的头文件、`external/lib` 中的导入库和 `external/bin` 中的动态链接库，确保版本一致，然后重新编译。

</details>

<details>
<summary>打包与验证</summary>

打包前需准备好离线文档读取器、Visual C++ x64 可再发行组件和 .NET Framework 4.8 的 C# 编译器。如需指定运行库目录，请运行 `python tools\package_windows.py --help` 查看 `--crt` 参数。

请保留 `CGCS_USE_GMSH_DLL=OFF`。CGCS 通过 GEO 和 MSH 文件与独立运行的 Gmsh 4.15.2 交换数据，备用网格划分工具为 TQMesh。分发安装包和免安装版时，请一并提供 `dist` 目录中对应版本的 Gmsh 源码包，详见[第三方组件说明](THIRD_PARTY_NOTICES.md)。

### 文件级增量包

v0.12.1 是首个支持软件内更新提醒的版本。发布后续版本时，先更新目标版本号并完成构建，再使用已发布的完整免安装 ZIP 作为基准。请先核对基准包的 SHA-256，并把它保存在输出目录之外。以下示例适用于目标版本高于 v0.12.1 的情况。

```bat
python tools\package_windows.py --dist dist --base-archive "D:\releases\v0.12.1\CGCS-portable.zip" --base-version 0.12.1
```

脚本会额外生成从 v0.12.1 升级到目标版本的增量包，并在临时目录中测试。把增量包和完整安装包一起上传到官方仓库的 GitHub Release，保留生成的文件名。使用 `v主版本.次版本.修订号` 标签并设为最新正式版。客户端只检查正式版，只有 GitHub 提供有效 SHA-256 的附件才能在客户端内下载。[升级方式](docs/UPDATES.md)

### 测试

默认构建会执行以下检查。求解器测试见[源码导览](docs/SOURCE.md)。

- `cgcs.exe --verify-backends` 检查计算后端和 Gmsh 是否可用。
- `cgcs.exe --verify-examples` 检查内置算例能否正常打开。
- `tools\check_examples.py` 核对算例中保存的计算结果。

</details>
