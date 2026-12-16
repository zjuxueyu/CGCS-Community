# CGCS

**结构工程 · 机械工程 · 机器人**　|　[English](README.en.md)

CGCS 用索（含连续索）、杆、梁、膜和刚体构建结构体系，开展非线性静力与动力分析及结构优化。

**[项目主页](https://zjuxueyu.github.io/CGCS-Community/)** · **[Windows 安装版](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe)** · **[免安装版](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-portable.zip)** · **[入门算例](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-Examples.zip)**

首次启动或按 **F1** 可直接打开自带算例的个人副本。

**从源码编译**　Windows x64 上下载 [源码 ZIP](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip)，全部解压后双击 `build.bat`。首次构建会联网准备依赖，缺少微软 C++ 工具时请确认安装。成功后运行 `build\Release\cgcs.exe`。[构建说明与常见问题](BUILDING.md)

[第一次使用](docs/QUICKSTART.md)　·　[从算例读源码](docs/SOURCE.md)　·　[入门工程](examples/)

两个 Windows 包均内置 **Intel oneMKL / PARDISO** 和可独立运行的 **Gmsh 4.15.2**，无需另装。

## 第一次打开 CGCS

六杆机器人从空中掉下来，什么时候第一次触地？打开 `01-Robot.cgcs`，进入“分析 / 后处理”，选中“动力时程 1”并回放。先看 0.50 秒吊索断开，再在 0.79 秒附近逐帧查看杆件与地面的接触。工程里已有计算结果。

| [六杆机器人](examples/01-Robot.cgcs) | [小网架](examples/02-Frame.cgcs) | [伞状膜](examples/03-Membrane.cgcs) |
|---|---|---|
| ![机器人跌落时程](docs/images/drop.jpg) | ![小网架](docs/images/frameAI.jpg) | ![伞状膜](docs/images/umbrella.jpg) |
| 断索、触地、回弹 | 找出最大位移的节点 | 检查等应力找形 |

## 你可以用它做什么

- **刚柔耦合建模**　在刚体上设置连接点，研究连续索经过多个转向点时的滑移与摩擦。
- **非线性分析**　用自动微分建立平衡方程，跟踪索穹顶提升张拉、机构运动和机器人跌落。
- **形态设计**　从膜面找形、自应力模态到索杆拓扑优化，检查每一步的计算结果。
- **AI 辅助**　选中几段索，右键“问 AI”，要求调整初始索力，再对比位移。三个入门算例都可以直接查看已保存的结果。

研究者可从[计算模块与测试对应表](docs/SOURCE.md)开始。提交问题时请提供软件版本、最小复现工程、操作步骤和预期结果，移除敏感工程数据和密钥。

---

[构建与测试](BUILDING.md) · [贡献指南](CONTRIBUTING.md) · [安全反馈](SECURITY.md) · [第三方声明](THIRD_PARTY_NOTICES.md)

**授权范围**　[CGCS Community 条款](LICENSE.md)限制商业分发。须经权利人批准并在正式版本说明中明确采用后生效。
