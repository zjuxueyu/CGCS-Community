# 面接触、同步回放与悬臂回归

## 接触数据

在结构页选择两个刚体上的工作面，模型、支座驱动和动力任务使用同一组主从面字段。刚体可以带多个独立接触对。按顺序保存接触对，以便反力曲线和旧结果保持一一对应。面接触与连续索绕滑轮相互独立。

* 模型中缺少 `surfaceContacts` 时继承旧任务中的设置。模型中的空数组会停用任务的接触列表。
* 每对包含 `masterBody` 和 `slaveBody`，以及三维 `surfacePair` 或有限平面 `facePair`。选面生成的 `pick` 保存几何指纹和两块工作面的三角形索引。几何轴向范围、圆心、点列、半径均存储在对应面内，采用初始构型和 SI 单位。
* 旧工程打开时优先保留完整几何。若仅有旧截面数据，优先验证选面记录并恢复实体宽度。无可靠选面时，按原截面法向挤出，以旧圆心为中点、直径为宽度构造有限挤出面和圆柱面。该宽度是补全假设。可在接触编辑窗口重选实体面。几何指纹失效时仍需复核后才能重新求解。
* 转换在读入时进行，不重写原文件，也不重算旧结果。若要用新的求解器复核，需要重新运行任务。兼容读取保留旧结果中的接触对序号。混用新旧数组或无法恢复几何时报告错误。
* 内置智能体可直接回传 `model.read_contacts` 的 `surfaceContacts` 行。无选面记录的行用一基 `existingPair` 对应原几何。只有已存储的面可使用此引用。

## 回放

在驱动或动力结果的动画播放栏打开「曲线」。用「切换」选择数据，或在响应、荷载–位移窗口点击「同步到动画」。拖动曲线浮窗可避开模型。游标绑定原始帧序号，动力动画有子帧时在相邻有效帧内插。缺失帧不跨越插值。PNG 和 MP4 可带上同一曲线。智能体用 `view.animation` 的 `curve`、`selection` 和 `curveAxis` 控制，读取 `curveState` 核对当前点。

## 图 3 悬臂复测

测试装配器只构造普通工程，求解和曲线读取均复用 CGCS。生成的工程可编辑、保存、重算。

完成 Release 构建后，为各配重分别指定空输出目录和图纸目录。图纸目录包含 1010加工_上部.igs 和 1215下半部分结构.igs。默认钢索 EA 为 1e8 N，默认每程 1001 个输出点，单程 80 mm。使用较大位移增量有可能跳至另一平衡构型或脱离导轮。除残差外，测试还核对配重轨迹连续性、往返闭合和两根索的正张力。

```powershell
$env:CGCS_GUIDE_DRAWINGS = 'D:\工作\2026\nc_revise\图纸'
$env:CGCS_LAB_DIR = (New-Item -ItemType Directory -Path 'build/arm-2kg' -Force).FullName
$env:CGCS_MASS = '2.0'
$env:CGCS_STEPS = '1001'
$env:CGCS_INTERACTIVE = '1'
python tests/run_solid_modeling_integration_tests.py --source tests/CantileverCompensationTests.cpp --work-dir build/arm-check
```

载荷 1.5、2.0、2.5 kg 对应 90、135、235 N，取 35.5 mm 为预张力参考位置。中点设计张力取 260 N，以 0、41、130、140 mm 处的 −200、31、84、150 N 反算工作面。按照片和平衡力关系估计定滑轮中心距、短臂和长臂分别为 88、104、292 mm，外滑轮半径为 4 mm。配重用端点集中重力表示，不计其他构件自重。该算例做拟静力往返，不能据此直接判断动态释放后的稳定性。

独立回归包括 `SurfaceMigrationTests`、`SurfaceContactAnalysisTests`、`SurfaceContactTangentTests`、`ModelContactPropagationTests`、`PlaybackCurveTests` 和 `DrivenCurveEntryTests`。给 `SurfaceContactProjectsTests` 指定 `CGCS_SOURCE` 可读入旧导轨工程，`CGCS_CHECK_ONLY=1` 仅检查转换和编辑。
