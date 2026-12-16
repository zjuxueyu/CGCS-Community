# 从算例读源码 · Explore the source

[首页](../README.md) · [入门工程](QUICKSTART.md)

以下路径相对于 CGCS 源码仓库根目录。独立的新手资料包不含 CGCS 程序源码。建议查看与安装包版本标签一致的提交。

Paths refer to the CGCS source tree. Use the same release tag as your binary.

| 想研究的内容 | 先读哪个实现 | 可以怎样验证 |
|---|---|---|
| 动力时程与地面接触 / Dynamics | `src/analysis/DynamicAnalysisService.cpp` | `tests/DynamicGroundContactTests.cpp` · 入门示例 01 |
| 非线性平衡与自动微分 / Equilibrium | `src/analysis/CasadiEquilibriumSystemBuilder.cpp` | 入门示例 02，比较节点坐标与位移 |
| 共旋梁与剪切变形 / Beams | `src/analysis/CorotationalBeamEnergy.h` | `tests/CorotationalBeamEnergyTests.cpp` |
| 膜材料与找形 / Membranes | `src/analysis/MembraneConstitutive.h` | 入门示例 03，区分膜力和应力 |
| 连续索摩擦 / Friction | `src/analysis/FrictionalCasadiEquilibriumSystemBuilder.cpp` | 分别设置零摩擦和有摩擦，对比转向点两侧索力 |
| 自应力 / Self-stress | `src/analysis/ForceFindingService.cpp` | 检查自应力模态的平衡残差 |
| 优化 / Optimization | `src/analysis/StructuralOptimizationService.cpp` · `src/analysis/TopologyFindingService.cpp` | 比较初始形态、约束违反量与最终目标值 |
| AI 交互 / AI | `src/ai/MainWindowAiChatPanel.cpp` | 从选区出发跟踪工具调用与返回值 |

## 跑一次地面接触测试

先完成 Windows x64 Release 的 Ninja 构建。测试脚本复用已有的编译对象，修改 C++ 源码后应先重建程序。按本机配置传入 MSVC 环境脚本和 Qt 插件目录。PowerShell 环境变量 `VCVARS64` 和 `QT_PLUGINS` 需要预先设置为实际路径。

```powershell
python tests/run_native_dynamic_ground_contact_tests.py --build-dir build/Release --vcvars "$env:VCVARS64" --qt-plugins "$env:QT_PLUGINS"
```

末行 `RESULT,PASS` 表示此组测试通过。它只验证地面接触等局部行为，不能替代从干净环境构建和完整安装测试。

After a Windows x64 Ninja Release build, set the two environment variables to the local MSVC environment script and Qt plugin directory. Run the command above from the repository root. Rebuild first after modifying the solver.
