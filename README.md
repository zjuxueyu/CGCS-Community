# CGCS

[English](docs/README.en.md) · [项目主页与演示](https://zjuxueyu.github.io/CGCS-Community/) · [下载 Windows 版](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe) · [源码导览](docs/SOURCE.md)

**CGCS**（Constrained General Cable Structures）是一款面向结构工程、机械工程与机器人领域的非线性分析与优化软件。用户可以在三维视图中组合索（含连续索）、杆、梁、膜和刚体，求解结构的静力平衡与动力响应，并回放分析结果。

CGCS 用**广义自由度**描述节点平移、梁截面转动和刚体运动，将单元应变能、外力势能和约束项写成**统一的能量表达式**。求解器通过**自动微分**建立平衡方程和约束方程，并计算相应的雅可比矩阵。针对不同的分析与优化任务，CGCS 采用信赖域法、同伦法等通用的非线性数值求解策略。

**[刚柔耦合建模](https://zjuxueyu.github.io/CGCS-Community/#coupled)**　以索驱动机械臂为例，CGCS 能同时求解刚体运动与连续索滑移，分析关节转动和导向点摩擦对各段索力的影响。

**[非线性分析](https://zjuxueyu.github.io/CGCS-Community/#solver)**　索穹顶在分阶段提升与张拉中会发生大位移。松弛的索一旦张紧，结构刚度就可能突变。CGCS 通过变量缩放和自适应阻尼改善这类强非线性问题的收敛性。模拟机器人跌落与回弹时，若触地时的牛顿迭代不收敛，求解器会自动将时间步减半后重试。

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

**Windows x64**　运行[安装程序](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe)，或完整解压[免安装版](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-portable.zip) 后运行 `cgcs.exe`。

**从源码编译**　解压[源码 ZIP](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip)，双击 `build.bat`。首次构建需要联网。详见[构建与测试](BUILDING.md)。

## 参与项目

如果 CGCS 对你的研究或设计有帮助，欢迎给项目点个 Star，也欢迎分享可以公开的算例。

[问题反馈](https://github.com/zjuxueyu/CGCS-Community/issues) · [贡献指南](docs/CONTRIBUTING.md) · [安全与隐私](docs/SECURITY.md)

## 许可与联系

[CGCS Community 使用与分发条款](LICENSE.md) 经权利人批准并由正式版本明确采用后生效。按该条款，商业分发须另行获得书面授权。[第三方组件](THIRD_PARTY_NOTICES.md) 遵循各自的许可。

科研合作、工程交流或商业授权咨询，欢迎联系 [xueyu@bjut.edu.cn](mailto:xueyu@bjut.edu.cn)。

## 核心论文

如果你的研究采用了下面的找形或稳定性分析方法，欢迎引用相应的论文。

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
