# 源码导览 · Source guide

[一键编译 / Build](../BUILDING.md) · [算例 / Examples](QUICKSTART.md)

| 模块 / Module | 核心实现 / Implementation | 验证 / Check |
|---|---|---|
| [运动副驱动 / Joint drives](ROBOTICS.md) | [JointMotor](../src/model/JointMotor.h) · [DynamicAnalysisService](../src/analysis/DynamicAnalysisService.cpp) | [电机与索](../tests/JointMotorTests.cpp) · [编辑与保存](../tests/JointMotorUiTests.cpp) |
| [机器人 / Robotics](ROBOTICS.md) | [MotorQuadruped](../src/templates/MotorQuadruped.cpp) · [CableJumpProject](../src/analysis/CableJumpProject.cpp) | [刚柔四足与索长灵敏度](../tests/RobotDynamicsTests.cpp) · [桌面工作流](../tests/RobotUiTests.cpp) |
| [接触与碰撞 / Contact](SURFACE_CONTACT_PLAYBACK.md) | [DynamicAnalysisService](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/analysis/DynamicAnalysisService.cpp) | [碰撞](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/tests/RigidContactDynamicsTests.cpp) · [统一接触](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/tests/UnifiedContactTests.cpp) |
| 平衡与自动微分 / Equilibrium & AD | [CasadiEquilibriumSystemBuilder](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/analysis/CasadiEquilibriumSystemBuilder.cpp) | 节点位移 · 02 |
| 共旋梁 / Beams | [CorotationalBeamEnergy](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/analysis/CorotationalBeamEnergy.h) | [梁单元测试](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/tests/CorotationalBeamEnergyTests.cpp) |
| [膜裁剪与回代 / Patterning](MEMBRANE_CUTTING.md) | [分区与展平](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/model/MembraneCuttingPatternService.cpp) · [回代平衡](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/analysis/MembraneCutBackAnalysis.cpp) | [裁剪工作流](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/tests/MembraneCuttingWorkflowTests.cpp) · [DXF](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/tests/MembraneCuttingDxfExportTests.cpp) |
| 膜找形 / Membranes | [MembraneConstitutive](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/analysis/MembraneConstitutive.h) | 膜力与应力 · 03 |
| [定量气体 / Sealed gas](SEALED_GAS.md) | [SealedGas](../src/analysis/SealedGas.cpp) · [LowRankSystem](../src/analysis/LowRankSystem.cpp) | [切线](../tests/SealedGasTangentTests.cpp) · [静力](../tests/SealedGasPerformanceTests.cpp) · [驱动](../tests/SealedGasDriveTests.cpp) · [动力](../tests/SealedGasDynamicsTests.cpp) |
| 连续索 / Friction | [FrictionalCasadiEquilibriumSystemBuilder](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/analysis/FrictionalCasadiEquilibriumSystemBuilder.cpp) | 转向点两侧索力 |
| 自应力 / Self-stress | [ForceFindingService](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/analysis/ForceFindingService.cpp) | 平衡残差 |
| 优化 / Optimization | [StructuralOptimizationService](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/analysis/StructuralOptimizationService.cpp) · [TopologyFindingService](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/analysis/TopologyFindingService.cpp) | 目标值与约束 |
| AI 交互 / AI | [MainWindowAiChatPanel](https://github.com/zjuxueyu/CGCS-Community/blob/v0.12.0/src/ai/MainWindowAiChatPanel.cpp) | 选区与工具调用 |

在源码根目录运行 `build.bat --tests`，编译并检查文档导入、地面接触和共旋梁。<br>
Run `build.bat --tests` from the source root to build and test the reader, ground contact and beams.
