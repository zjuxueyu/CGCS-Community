# 第一次使用 CGCS

[项目首页](../README.md)　·　[English](#english)

## 先打开一个有结果的工程

1. Windows 64 位用户在发布页的 **Assets** 里选择 `CGCS_Setup.exe`。如果希望免安装，下载 `CGCS-portable.zip` 后完整解压，从解压目录启动 `cgcs.exe`。GitHub 自动生成的 `Source code` 压缩包供开发者使用。
2. 首次启动或按 **F1**，选择“六杆机器人跌落”。CGCS 会在“文档 / CGCS / Examples”中创建个人副本。也可解压独立的 `CGCS-Examples.zip`，使用“打开”选择 `01-Robot.cgcs`。
3. 以下三项练习都使用保存的结果。第一次查看时，先不要更改模型或重新求解。修改前先另存工程副本。

## 01　六杆机器人什么时候触地？

![六杆机器人时程](images/drop.jpg)

打开 [01-Robot.cgcs](../examples/01-Robot.cgcs)，进入“分析 / 后处理”，选中“动力时程 1”，播放时程。暂停后拖动时间滑块，以软件上的仿真时间为准。

| 时刻 | 观察什么 |
|---|---|
| 0.00 s | 吊索连接机器人，机器人悬在地面上方 |
| 0.50 s | 25 号吊索按设置断开，随后机器人下落 |
| 0.79 s | 第一个记录到触地的保存时刻，随后出现回弹 |
| 1.12 s | 再次触地，随后翻滚 |
| 5.00 s | 观察最终姿态 |

时程保存间隔为 0.01 s，首个触地记录不代表连续时间下的精确碰撞时刻。总位移色标反映移动量，不能用作接触力读数。

## 02　网架哪个位置移动最多？

![网架示意](images/frameAI.jpg)

打开 [02-Frame.cgcs](../examples/02-Frame.cgcs)。在“分析 / 后处理”选择“自重 + 上弦 2 kN/m²”，查看总位移。若显示单位是米，0.04296 m 即 42.96 mm。最大值出现在 54 号节点。这个工程已调整过三段索的初始索力，请勿重复增加。

## 03　如何检查找形后的膜面？

![伞状膜](images/umbrella.jpg)

打开 [03-Membrane.cgcs](../examples/03-Membrane.cgcs)，在“形态”模块查看已有的平衡找形结果。只显示膜单元再查看应力，避免边索改变色标范围。此例指定膜力为 2 kN/m，膜厚为 1 mm。1,674 个膜单元的膜力除以厚度，换算应力均约为 2.000 MPa。该读数只对应指定膜力找形态。

## English

Download `CGCS_Setup.exe` from the Windows x64 release, or extract the entire `CGCS-portable.zip` and run `cgcs.exe`. Select a project at first launch or press **F1**. The app opens a copy in Documents / CGCS / Examples. You can also extract the example archive and use **Open**. View the stored results before making changes.

| File | View | Check |
|---|---|---|
| `01-Robot.cgcs` | Analysis / post-processing, task `动力时程 1` | Cable 25 breaks at 0.50 s. First recorded contact is at 0.79 s, then another at 1.12 s. The results are sampled every 0.01 s. |
| `02-Frame.cgcs` | Total displacement for `自重 + 上弦 2 kN/m²` | The peak is approximately 42.96 mm at node 54. Cable tension has already been adjusted. |
| `03-Membrane.cgcs` | Equilibrium form in the form design workspace | Isolate the membrane. Its prescribed 2 kN/m force per unit width divided by 1 mm thickness gives 2 MPa. |

The interface screenshots and saved results are illustrative examples. Check loads, units and assumptions before using results for a new design.
