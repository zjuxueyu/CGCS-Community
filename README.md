# CGCS

[English](docs/README.en.md) · [项目主页与演示](https://zjuxueyu.github.io/CGCS-Community/) · [下载 Windows 版](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe) · [源码导览](docs/SOURCE.md)

**CGCS**（Constrained General Cable Structures）是一款面向结构工程、机械工程与机器人领域的非线性分析与优化软件。用户可以在同一模型中组合索（含连续索）、杆、梁、膜和刚体，求解结构的静力平衡与动力响应。

工程师可以在三维视图中建模、修改设计并回放结果。研究者可以从同一算例追溯到 C++ 实现和数值测试。

**[刚柔耦合建模](https://zjuxueyu.github.io/CGCS-Community/#coupled)**　以索驱动机械臂为例，CGCS 能同时求解刚体运动与连续索滑移，分析关节转动和导向点摩擦对各段索力的影响。

**[非线性分析](https://zjuxueyu.github.io/CGCS-Community/#solver)**　基于自动微分的求解器可处理大位移、索松弛与接触问题，例如索穹顶的分阶段提升与张拉、机器人跌落时的触地与回弹。

**[形态设计与优化](https://zjuxueyu.github.io/CGCS-Community/#design)**　给定膜力求平衡曲面，在复杂约束下求自应力模态，从基结构中筛选索杆拓扑。利用响应梯度，还能联合优化节点位置与预应力。

**[内置 AI 智能体](https://zjuxueyu.github.io/CGCS-Community/#ai)**　配置 AI 服务后，你可以用自然语言描述设计目标，让智能体从零开始设计结构。它能直接调用 CGCS 工具建模、设置荷载与约束、进行找形和静动力分析，并解读计算结果。对于已有模型，它还能修改选中构件的参数、优化预应力与截面，或根据求解记录排查不收敛的原因。

## 快速上手

按 **F1** 打开任一内置算例，直接查看保存的结果。无需配置 AI。

| [六杆机器人跌落](examples/01-Robot.cgcs) | [小网架](examples/02-Frame.cgcs) | [伞状膜找形](examples/03-Membrane.cgcs) |
|:---:|:---:|:---:|
| ![六杆机器人跌落时程](docs/images/drop.jpg) | ![预应力索杆网架](docs/images/frameAI.jpg) | ![伞状膜找形结果](docs/images/umbrella.jpg) |
| 0.79 s 首次记录到触地 | 54 号节点位移最大，约 42.96 mm | 膜面应力均匀，约 2 MPa |

想试试智能体？在小网架中选中几根下弦索，右键选择 **问 AI**。

> 保持几何、截面和荷载不变，只允许选中索的初始索力在各自当前值的 ±20% 内调整。让网架的最大位移尽可能小，比较优化前后的数值，并在模型上标出最大位移节点。

[算例操作指南](docs/QUICKSTART.md) · [单独下载算例](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-Examples.zip)

## 安装与编译

**Windows x64**　运行[安装程序](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe)，或完整解压[免安装版](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-portable.zip) 后运行 `cgcs.exe`。两者均包含 Intel oneMKL / PARDISO 和 Gmsh。

**从源码编译**　解压[源码 ZIP](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip)，双击 `build.bat`。首次构建需要联网。详见[构建与测试](BUILDING.md)。

## 参与项目

[问题反馈](https://github.com/zjuxueyu/CGCS-Community/issues) · [贡献指南](docs/CONTRIBUTING.md) · [安全与隐私](docs/SECURITY.md)

[授权草案](LICENSE.md) 拟限制商业分发，须经权利人批准并在正式版本中明确采用。[第三方组件](THIRD_PARTY_NOTICES.md) 遵循各自的许可。
