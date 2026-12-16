#pragma once

#include <functional>
#include <limits>
#include <vector>

#include <QString>
#include <QStringList>
#include <cmath>

#include "analysis/FormFindingTypes.h"
#include "math/LinearAlgebra.h"
#include "model/GuiModel.h"

namespace gt::analysis {

// 整体稳定系数分析：一次计算同时给出
//   1) 线性稳定系数（特征值屈曲）：K0·φ = −λ·ΔK·φ，K0 为无外荷载（仅预应力）平衡态的切线刚度，
//      ΔK = K1 − K0，K1 为设计荷载平衡态的切线刚度。λ1 即一阶线性稳定系数，φ1 为一阶屈曲模态。
//      用设计荷载态刚度差代替严格的线性几何刚度，等价于“在设计荷载态线性化的屈曲分析”，
//      对刚性结构与经典线性屈曲一致，对柔性结构包含设计荷载下的大位移影响。
//   2) 非线性稳定系数：以一阶屈曲模态为初始缺陷（默认幅值 跨度/300，可正负两向），
//      以无荷载平衡态和很小的一级荷载为起点，直接用弧长法跟踪平衡路径，
//      越过荷载峰值或上升分支失去正定即停止。峰值（或最后稳定点）的荷载系数
//      即非线性稳定系数 K（取各缺陷方向的最小值）。
//      仅为几何非线性（弹性）全过程，对应 JGJ 7 的“弹性全过程分析”。

struct GlobalStabilityProgress {
    QString stageKey;
    QString message;
    int step = 0;
    int totalSteps = 0;
    // 非线性路径上新接受的平衡点（hasPathPoint=true 时有效），供监控曲线绘制荷载-位移曲线。
    bool hasPathPoint = false;
    int runIndex = 0;
    int runCount = 0;
    double loadFactor = 0.0;
    double maxDisplacement = 0.0;
};

// 返回 true 表示请求停止。
using GlobalStabilityProgressCallback = std::function<bool(const GlobalStabilityProgress&)>;

// 按求解节点表（行序与 FormFindingModelBuilder 的求解节点一致，列 1..3 为坐标）生成节点坐标
// 更新后的模型，用于施加初始几何缺陷。应用层传入 mainwindow_post::buildStabilityPreviewModel。
using GlobalStabilityGeometryUpdater =
    std::function<bool(const gt::model::GuiModel& source,
                       const gt::math::Matrix& nodeTable,
                       gt::model::GuiModel* out)>;

struct GlobalStabilityOptions {
    // ---- 线性屈曲 ----
    int bucklingModeCount = 6;
    // "auto"：投影自由度 ≤ kGlobalStabilityAutoDenseDofLimit 用稠密广义特征分解，否则稀疏 Lanczos；
    // "dense"/"sparse" 强制。
    QString eigenSolver = QStringLiteral("auto");
    double eigenvalueTolerance = 1.0e-8;
    int maxEigenIterations = 500;

    // ---- 非线性全过程 ----
    bool computeNonlinear = true;
    // "first_mode"：一阶线性屈曲模态；"none"：不施加缺陷（完善结构）。
    QString imperfectionMode = QStringLiteral("first_mode");
    // 缺陷幅值 = 跨度 / imperfectionSpanDivisor（JGJ 7：网壳跨度的 1/300）；
    // imperfectionAmplitude > 0 时直接取该值（m）。
    double imperfectionSpanDivisor = 300.0;
    double imperfectionAmplitude = 0.0;
    // 正、负两个缺陷方向都算，取较小的稳定系数。
    bool imperfectionBothSigns = true;
    // <=0 时自动：按线性稳定系数估计。
    double maxLoadFactor = 0.0;
    double initialLoadIncrement = 0.0;
    // 荷载系数分辨率（相对值）：稳定点与失稳点的区间小于 λ·该值时停止（K 偏安全地取稳定点）。
    double loadFactorTolerance = 0.01;
    // 每个缺陷方向最多做多少次静力求解。
    int maxNonlinearSolves = 80;
    // 单步位移增量速率超过上一步的该倍数时视为突跳（跳到另一平衡分支）；超过 2 倍时另做卸载返回检查。
    double snapThroughRatio = 10.0;

    // 规范要求的稳定系数（仅用于判定显示）：JGJ 7 弹性全过程 4.2。
    double requiredFactor = 4.2;

    GlobalStabilityGeometryUpdater geometryUpdater;
    GlobalStabilityProgressCallback progressCallback;
    // 每次静力求解的迭代回调（返回 true 停止），供监控窗口显示残差。
    std::function<bool(const FormFindingIteration&)> iterationCallback;
};

inline constexpr int kGlobalStabilityAutoDenseDofLimit = 1500;

struct GlobalStabilityPathPoint {
    double loadFactor = 0.0;
    double maxDisplacement = 0.0;   // 相对本方向 λ=0 平衡态的最大节点位移，m
    bool converged = false;
    bool stiffnessPositive = false;
    bool accepted = false;
    int negativePivotCount = 0;
    double minPivotRatio = 0.0;     // 投影切线刚度 LDLᵀ 最小主元 / 最大主元，趋于 0 表示接近失稳
    QString note;
};

struct GlobalStabilityNonlinearRun {
    double imperfectionSign = 1.0;
    double imperfectionAmplitude = 0.0;
    double criticalFactor = std::numeric_limits<double>::quiet_NaN();
    // 达到最大荷载系数仍未失稳：criticalFactor 只是下限。
    bool reachedMaxFactor = false;
    // "stiffness_loss" / "no_convergence" / "snap_through" / "max_factor" / "max_solves"
    QString terminationReason;
    int solveCount = 0;
    std::vector<GlobalStabilityPathPoint> path;         // 全部尝试过的点（含被拒绝的）
    std::vector<gt::math::Matrix> acceptedNodeTables;   // 每个被接受点的节点坐标表（真实比例）
    std::vector<double> acceptedLoadFactors;
};

struct GlobalStabilityResult {
    // ---- 线性 ----
    bool linearOk = false;
    QString linearMessage;
    gt::math::Vector bucklingFactors;                   // 升序的正线性稳定系数 λ1 ≤ λ2 ≤ …
    std::vector<gt::math::Matrix> bucklingModeNodeTables;  // 各阶屈曲模态（放大显示，节点表）
    QString eigenSolverUsed;
    bool designLoadStiffnessPositive = true;            // 设计荷载态切线刚度是否正定
    double linearFactor = std::numeric_limits<double>::quiet_NaN();  // = bucklingFactors(0)

    // ---- 非线性 ----
    bool nonlinearComputed = false;
    std::vector<GlobalStabilityNonlinearRun> nonlinearRuns;
    int governingRunIndex = -1;
    double nonlinearFactor = std::numeric_limits<double>::quiet_NaN();
    bool nonlinearIsLowerBound = false;
    QString nonlinearTerminationReason;
    QString imperfectionDescription;

    // ---- 通用 ----
    double referenceSpan = 0.0;
    double designMaxDisplacement = 0.0;
    double requiredFactor = 4.2;
    int dofNumber = 0;
    int constraintNumber = 0;
    int projectedDofNumber = 0;
    std::vector<QString> warnings;
};

struct LinearBucklingEigenResult {
    bool ok = false;
    QString message;
    QString solverUsed;
    gt::math::Vector factors;   // 升序正 λ
    gt::math::Matrix modes;     // 每列对应 factors 的投影空间模态
};

// 投影后的 K0（须正定）与 ΔK 上求 K0·φ = −λ·ΔK·φ 的最小若干个正 λ。
// 内部改写为 ΔK·φ = μ·K0·φ（μ = −1/λ），取代数最小（最负）的 μ。
LinearBucklingEigenResult solveLinearBucklingEigenproblem(const gt::math::SparseMatrix& k0,
                                                          const gt::math::SparseMatrix& deltaK,
                                                          int count,
                                                          const QString& eigenSolver,
                                                          double tolerance,
                                                          int maxIterations);

// 投影切线刚度的惯性检查：LDLᵀ 负主元个数与最小主元比值。分解失败视为奇异（不正定）。
struct StiffnessInertia {
    bool factorized = false;
    bool positiveDefinite = false;
    int negativeCount = 0;
    double minPivotRatio = 0.0;
};
StiffnessInertia projectedStiffnessInertia(const gt::math::SparseMatrix& projectedStiffness);

// 非线性稳定系数的逐级加载 + 二分搜索（与求解器解耦，便于测试）：
// trialSolve(λ) 返回该荷载系数下是否得到稳定平衡（并负责记录状态）；
// 返回最后一个稳定的荷载系数。
struct LoadFactorSearchOptions {
    double initialIncrement = 0.5;
    double maxLoadFactor = 10.0;
    double relativeTolerance = 0.01;
    int maxSolves = 80;
};
struct LoadFactorSearchResult {
    double criticalFactor = 0.0;
    bool reachedMaxFactor = false;
    bool exhaustedSolves = false;
    int solveCount = 0;
    QString lastFailureReason;
};
LoadFactorSearchResult searchCriticalLoadFactor(
    const LoadFactorSearchOptions& options,
    const std::function<bool(double loadFactor, QString* failureReason)>& trialSolve);

class GlobalStabilityAnalysisService {
public:
    // baselineModel：分析基准模型；designLoadOptions：设计荷载工况（activeLoadGroupIds、自重、求解器参数）；
    // referenceInitialGuess：可选的无荷载平衡态初值（已对齐到 baselineModel 的求解布置），可为空；
    // 不收敛或不匹配时自动退回几何默认初值。referenceStateOut 返回无荷载平衡态（结果显示的参考构形）。
    static GlobalStabilityResult analyze(const gt::model::GuiModel& baselineModel,
                                         const FormFindingOptions& designLoadOptions,
                                         const gt::math::Vector& referenceInitialGuess,
                                         const GlobalStabilityOptions& options,
                                         FormFindingResult* referenceStateOut = nullptr);
};

inline QString globalStabilityTerminationText(const QString& reason) {
    if (reason == QStringLiteral("arc_peak")) return QStringLiteral("弧长法已追踪首个荷载峰值");
    if (reason == QStringLiteral("stiffness_loss")) {
        return QStringLiteral("切线刚度失去正定");
    }
    if (reason == QStringLiteral("no_convergence")) {
        return QStringLiteral("平衡迭代不收敛");
    }
    if (reason == QStringLiteral("snap_through")) {
        return QStringLiteral("位移突跳");
    }
    if (reason == QStringLiteral("max_factor")) {
        return QStringLiteral("达到最大荷载系数仍未失稳");
    }
    if (reason == QStringLiteral("max_solves")) {
        return QStringLiteral("达到最大求解次数");
    }
    return reason;
}

// 结果一句话摘要（任务状态栏、任务树）。
inline QString globalStabilitySummaryText(const GlobalStabilityResult& result) {
    QStringList parts;
    parts << (std::isfinite(result.linearFactor)
                  ? QStringLiteral("线性 λ1 = %1").arg(result.linearFactor, 0, 'g', 4)
                  : QStringLiteral("线性 λ1：未得到"));
    if (result.nonlinearComputed && std::isfinite(result.nonlinearFactor)) {
        parts << QStringLiteral("非线性 K %1 %2")
                     .arg(result.nonlinearIsLowerBound ? QStringLiteral("≥") : QStringLiteral("="))
                     .arg(result.nonlinearFactor, 0, 'g', 4);
        if (result.requiredFactor > 0.0) {
            if (result.nonlinearFactor >= result.requiredFactor) {
                parts << QStringLiteral("满足 K ≥ %1").arg(result.requiredFactor, 0, 'g', 3);
            } else if (result.nonlinearIsLowerBound) {
                parts << QStringLiteral("未判定（请增大最大荷载系数）");
            } else {
                parts << QStringLiteral("不满足 K ≥ %1").arg(result.requiredFactor, 0, 'g', 3);
            }
        }
    }
    return parts.join(QStringLiteral(" | "));
}

} // namespace gt::analysis
