# CGCS

[English](docs/README.en.md) · [项目主页](https://zjuxueyu.github.io/CGCS-Community/) · [入门指南](docs/QUICKSTART.md) · [源码导览](docs/SOURCE.md)

CGCS 面向结构工程、机械工程与机器人领域。将索（含连续索）、杆、梁、膜和刚体组合建模，开展非线性静力与动力分析及结构优化。

**Windows x64**　[下载安装版](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS_Setup.exe) · [免安装版](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-portable.zip)　｜　[下载源码](https://github.com/zjuxueyu/CGCS-Community/archive/refs/heads/main.zip) 后解压，双击 [`build.bat`](BUILDING.md) 编译。

| [六杆机器人跌落](examples/01-Robot.cgcs) | [小网架](examples/02-Frame.cgcs) | [伞状膜找形](examples/03-Membrane.cgcs) |
|:---:|:---:|:---:|
| ![断索后的机器人](docs/images/drop.jpg) | ![索杆网架](docs/images/frameAI.jpg) | ![伞状膜的应力分布](docs/images/umbrella.jpg) |
| 0.79 s 首次记录到触地 | 最大位移 42.96 mm | 膜面应力约 2 MPa |

按 **F1** 查看内置算例及结果，也可[单独下载算例](https://github.com/zjuxueyu/CGCS-Community/releases/latest/download/CGCS-Examples.zip)。

- **刚柔耦合**　模拟连续索在刚体导向点上的滑移与摩擦。
- **非线性分析**　用自动微分求解索穹顶提升张拉、机构运动和接触问题。
- **形态设计**　找形、求自应力模态、优化索杆拓扑。
- **AI 辅助**　选中几段索，右键“问 AI”，输入“把选中索的初始索力加倍”。

[授权草案](LICENSE.md) 拟限制商业分发，须经权利人批准并在正式版本中明确采用。

[第三方声明](THIRD_PARTY_NOTICES.md) · [参与贡献](docs/CONTRIBUTING.md) · [安全反馈](docs/SECURITY.md)
