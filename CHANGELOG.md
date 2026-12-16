# CGCS Community 0.10.0

首个社区发布候选版本。Windows x64 安装版与免安装版均包含三个已求解的工程、离线图文教程和文档读取器。使用 F1 创建示例副本。

- 支持索、连续索、杆、共旋 Timoshenko 梁、膜及刚体的耦合建模。可研究非线性平衡、动态接触、找形、找力与拓扑优化。
- 支持从选中对象发起 AI 交互。远程服务需独立配置。
- 本版本包含 Intel oneMKL 及 PARDISO，保留 Eigen 回退。膜面划网优先调用独立的 Gmsh 4.15.2，保留 TQMesh 回退。不同网格或线性代数后端可能影响计算轨迹，请单独核对结果。
- 已观察到小网架导出 APDL 时跳过一项温度荷载。对照分析前应核对荷载、初始状态与求解设置。

This Windows x64 candidate includes three solved projects, an offline guide and a local document reader. Press F1 to work on a personal copy. The Windows packages include Intel oneMKL with PARDISO and a standalone Gmsh 4.15.2 executable. Eigen and TQMesh remain available as fallbacks. A temperature load was skipped during APDL export of the frame example. Review the generated input before comparing results.
