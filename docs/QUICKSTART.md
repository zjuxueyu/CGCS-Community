# 第一次使用 CGCS

[English](#english)

Windows x64 用户可运行 `CGCS_Setup.exe`，或完整解压 `CGCS-portable.zip` 后启动 `cgcs.exe`。两种版本都内置算例，无需另装 Python。

点击左下角设置按钮下方的 **中/EN**，确认后重启即可切换语言。也可在程序目录中双击 `CGCS-English.cmd`，仅本次使用英文界面。英文界面暂不提供计算书和报告导出。

按 **F1** 选择工程。软件会在“文档 / CGCS / Examples”下创建副本。以下结果已保存，无需重新求解或配置 AI。

### 01　六杆机器人跌落

打开 [01-Robot.cgcs](../examples/01-Robot.cgcs)，在“分析 / 后处理”回放“动力时程 1”。暂停后拖动时间滑块。

| 仿真时间 | 观察结果 |
|---|---|
| 0.50 s | 25 号吊索断开，机器人下落 |
| 0.79 s | 首次记录到触地，随后回弹 |
| 1.12 s | 再次触地，随后翻滚 |

结果每 0.01 s 保存一次。总位移色标表示移动量，接触力需单独查看。

### 02　小网架

打开 [02-Frame.cgcs](../examples/02-Frame.cgcs)，在“分析 / 后处理”切换至“自重 + 上弦 2 kN/m²”，查看总位移。54 号节点的位移最大，约 42.96 mm。三段索的初始索力已经调整。

**APDL 导出提示**　此例导出时曾跳过一项温度荷载。与 ANSYS 对比前请核对荷载和初始状态。

### 03　伞状膜找形

打开 [03-Membrane.cgcs](../examples/03-Membrane.cgcs)，在“形态”中查看平衡找形结果。只显示膜单元，避免边索影响色标。指定膜力 2 kN/m 除以膜厚 1 mm，得到约 2 MPa 的均匀应力。这是找形状态下的结果。

### 04　碰撞和机器人

从程序目录或算例包打开 `examples/contact/01-Collision.cgcs` 和 `05-Offset.cgcs`，回放时比较两组方块的转动。按 **Ctrl+Alt+R** 打开刚柔四足算例，编辑关节驱动后求解。

## English

Run the installer or extract the portable ZIP and open `cgcs.exe`. For a single session in English, open `CGCS-English.cmd` in the application folder or run `cgcs.exe --lang=en`. To save your preference, click **中/EN** below the settings icon in the lower-left corner, confirm and restart CGCS. Calculation books and report exports are available in Chinese only.

Press **F1** to open a copy in Documents / CGCS / Examples. All three projects include saved results.

| Project | What to check |
|---|---|
| `01-Robot.cgcs` | Replay `动力时程 1`. Cable 25 breaks at 0.50 s. Contact is first recorded at 0.79 s and again at 1.12 s. The sampling interval is 0.01 s. |
| `02-Frame.cgcs` | Under `自重 + 上弦 2 kN/m²`, node 54 moves about 42.96 mm. Cable tensions are already adjusted. Check APDL loads before comparing with ANSYS. One temperature load was skipped during export. |
| `03-Membrane.cgcs` | Isolate the membrane in the form-finding result. The prescribed 2 kN/m tension and 1 mm thickness give about 2 MPa. |

### Collisions and robotics

Open `01-Collision.cgcs` and `05-Offset.cgcs` under `examples/contact` and compare the spin after impact. Press **Ctrl+Alt+R** to open the flexible quadruped, edit joint commands and run the solver.
