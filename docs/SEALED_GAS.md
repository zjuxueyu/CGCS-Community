# 定量气体的稀疏求解

## 胶囊模板的初始表压

新建定量气室时，完整胶囊和球形胶囊使用初始三角网格围成的体积，半胶囊还计入自动补盖。模板将这一体积保存为气体参考体积。使用默认体积正则化时，粗、中、细三档网格在初始几何下均能复现输入表压。随后气量保持不变，气压随变形更新，平衡后的表压可以与输入值不同。

已有工程沿用保存的参考体积。用不同网格分别新建模型时，匹配相同初始表压所需的气量会随离散体积略有变化。

## 适用范围

定量气体载荷（`SealedGas`）随气室体积更新内压。默认 LM 和阻尼牛顿、使用这些求解器的静力驱动，以及支持的动力时间积分都会自动识别此类载荷。没有定量气室的模型仍调用原来的矩阵组装和线性求解流程。恒压与定量气室并存时，只把定量气室从原方程构建器中分离出来。

每个受压三角面和补盖的顶点必须能直接取出三个世界坐标分量。目前支持独立的 3 自由度节点与 6 自由度节点的平移量。气室顶点随刚体转动、关闭单元级自动微分、需要完整切线的动力灵敏度、统一面接触和按模态阻尼比标定等情形会沿用原方程。模型中的其他刚体不妨碍使用该算法。若需要同一模型的原始算法作对照，在启动进程前设置环境变量 `GT_DISABLE_SEALED_GAS_LOW_RANK=1`。清除它后重新启动恢复默认行为。

## 方程和接口

[SealedGas.cpp](../src/analysis/SealedGas.cpp) 将膜面和补盖的体积、梯度及局部二阶导数一起计入。设有向体积为 V，梯度为 g，二阶导数矩阵为 H，方向为 σ。开启体积正则化时 s = hypot(V, ε)，关闭时 s = V。每个气室贡献

```text
A = (初始表压 + 外压) × 参考体积
p = A / s − 外压
r = −σ p g
J = −σ p H + σ A V / s³ g gᵀ
```

每次试算都更新压力。第一项切线只涉及三角面的三个顶点，第二项用一列向量和一个符号保存。对一般方程构建器的调用仍返回完整切线。仅当调用者显式使用 `buildSplitSystem` 或 `SealedGas::attach` 时，稀疏回调只返回局部矩阵 B，调用者须同时使用气室列。稠密回调和物理残差保持完整。

考虑行列缩放后记 J = B + U Vᵀ，这里的 V 为右因子矩阵。牛顿法增广每个气室一行一列，LM 增广两行两列。[LevenbergMarquardtSolver.cpp](../src/analysis/LevenbergMarquardtSolver.cpp) 用以下恒等式计算 LM 正规方程。

```text
Q = [ BᵀU  V ]
C = [ 0  I  ]
    [ I  UᵀU ]
JᵀJ = BᵀB + Q C Qᵀ
Jᵀr = Bᵀr + V (Uᵀr)
```

保留 UᵀU 的非对角项以支持共用节点的气室。阻尼取完整正规方程的对角线，只加到物理变量上。计算力的行缩放、变量尺度、冗余支座反力和收敛判据时也保留气体项。辅助量仅在线性方程内部存在，不写入项目或计算结果。

同一次体积驱动中，若仅改变定量气室参数，则复用结构方程。气室编号、类型、三角面或坐标索引改变时需重建。其他单元、约束或接触的变化仍由相应驱动入口管理。动力计算中 Rayleigh 刚度阻尼保存当时的气室梯度，当前气体刚度使用试算状态的梯度。

## 充气平衡态的模态分析

在模态任务的“平衡态荷载组”中选中气室，需要时再选自重和外荷载。前台和后台都先求静力平衡。有活动气室时，直接使用这次求解的模型表和解向量组装模态方程，保留荷载系数、材料参考构形、气室参考体积和约束反力。未选中的气室不会自动加入。旧工程保存的频率和振型应重新计算。

恒压气室保留膜面压力随构形变化的切线。定量气室还包含等温压缩项。对可分拆的气室，用约束切空间基底 Z 分别投影局部刚度和气体列。模态结果的完整投影刚度为

```text
B = projectedStiffnessMatrix
U = projectedStiffnessColumns
s = projectedStiffnessSigns
Kp = B + U diag(s) Uᵀ
```

每个可分拆的定量气室对应一列。计算刚度作用请调用 `applyProjectedStiffness`。只有小模型的稠密求解和诊断才需要 `denseProjectedStiffness()`。稀疏移位求逆在每次分解时计算小矩阵 `diag(s) + Uᵀ(B − σM)⁻¹U`，用于修正回代和惯性计数。振型精修及残差检查也使用完整刚度。无低秩列时只使用原稀疏矩阵。

这里的气室是压力均匀的等温模型，未增加气体惯性或声学自由度。气室顶点随刚体转动等无法分拆的情形沿用完整自动微分，可能需要更多内存。可用 `cgcs.exe --diagnose-modal 算例.cgcs sparse 12` 查看气室数、低秩列数和各阶残差。命令行优先使用模态任务，没有时用首个静力任务。

## 复测

先生成 Release，再在工程根目录运行下面的命令。需让 `vcvars64.bat` 可访问，也可通过 `VCVARS64` 和 `QT_ROOT_DIR` 指定开发环境位置。

```powershell
$env:MKL_NUM_THREADS = '4'
$env:OMP_NUM_THREADS = '4'
foreach ($case in 'SealedGasTangent','SealedGasDrive','SealedGasDynamics','SealedGasPerformance','SealedGasModal','ModalSparseEigen') {
    python tests/run_solid_modeling_integration_tests.py --source "tests/${case}Tests.cpp" --work-dir "build/$case"
    if ($LASTEXITCODE -ne 0) { throw "Failed $case" }
}
$env:PATH = "$PWD\build\Release;$env:PATH"
& .\build\SealedGasPerformance\solid-modeling-integration-tests.exe --benchmark
```

默认小算例包含普通索、恒压膜、定量气体膜和共用节点的双气室。`--benchmark` 比较 450 个膜单元的两种静力算法，`--dump` 导出全部结果分量。可用 `--baseline` 和 `--optimized` 分进程重复测量。`--fine` 只测新版默认细网格，避免旧算法展开整腔矩阵。计时范围为 `FormFindingService::run`，不含建立模板和渲染界面。
