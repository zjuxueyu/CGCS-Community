#pragma once

#include <unordered_set>

#include "analysis/DynamicAnalysisTypes.h"
#include "analysis/FormFindingTypes.h"

namespace gt::analysis {
struct DriveTimePath;
using FrameCoordinates = decltype(CasadiEquilibriumSystem::coordinateFunction);

// 非线性动力时程分析。
//
// 物理模型（半离散运动方程，自由度向量 x = [q; λ]，λ 为约束 Lagrange 乘子）：
//     M(q) q̈ + h(q,q̇) + C q̇ + r_q(q, λ) = F_ext(t)        （dof 行）
//     g(q) = 0                                  （约束行）
// 其中 r_q、g 直接取自 CasadiEquilibriumSystemBuilder 构造的能量法残差（含几何非线性、
// 索松弛/膜皱、充气随动等），M 取自 ModalMassMatrixBuilder（一致/集总）。
//
// 时间积分：Newmark-β 族（可选 HHT-α 数值阻尼）。每个时间步内用 Newton-Raphson 求解
// 非线性代数方程组，有效雅可比 J_eff = K_T(x) + a0·M(q) + a1·C + ∂(M·a+h)/∂q + a1·∂h/∂v（在 dof 块上叠加质量/阻尼项，
// a0=1/(βΔt²)），线性求解用稀疏 LU。不使用 Levenberg-Marquardt。
class DynamicAnalysisService {
public:
    // Optional coordinate map for playback. It owns only the coordinate
    // evaluator, so callers need not build a second equilibrium system.
    static DynamicAnalysisResult analyze(const SolverTables& tables,
                                         const gt::math::Vector& equilibriumState,
                                         const DynamicAnalysisOptions& options = DynamicAnalysisOptions(),
                                         const std::unordered_set<int>* stressRuptureCableIds = nullptr,
                                         FrameCoordinates* frameCoordinates = nullptr);

    static DynamicAnalysisResult analyze(const SolverTables& tables,
                                         const gt::math::Vector& equilibriumState,
                                         const DynamicAnalysisOptions& options,
                                         const DriveTimePath& path);

    // Build the invariant mapping from friction-segment ids to element-table rows once per
    // post-processing run. The returned rows align with result.frictionSegmentElementIds.
    static bool buildFrictionFrameRowMap(const DynamicAnalysisResult& result,
                                         const SolverTables& tables,
                                         std::vector<int>* elementTableRows,
                                         QString* errorMessage = nullptr);

    // Apply one saved dynamic frame's effective segment rest lengths before force recovery.
    static bool applyFrictionFrameRestLengths(const std::vector<int>& elementTableRows,
                                              const DynamicStepState& step,
                                              SolverTables* frameTables,
                                              QString* errorMessage = nullptr);
};

} // namespace gt::analysis
