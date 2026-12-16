// 整体稳定系数的纯数学部分（屈曲特征问题、刚度惯性、荷载系数搜索）：只依赖 Eigen/Spectra，
// 与求解器解耦，便于单独测试。
#include "analysis/GlobalStabilityAnalysisService.h"

#include <Spectra/MatOp/SparseCholesky.h>
#include <Spectra/MatOp/SparseSymMatProd.h>
#include <Spectra/SymGEigsSolver.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace {

constexpr double kMaxReportedBucklingFactor = 1.0e9;

} // namespace

namespace gt::analysis {

using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;

LinearBucklingEigenResult solveLinearBucklingEigenproblem(const SparseMatrix& k0,
                                                          const SparseMatrix& deltaK,
                                                          int count,
                                                          const QString& eigenSolver,
                                                          double tolerance,
                                                          int maxIterations) {
    LinearBucklingEigenResult result;
    const int n = static_cast<int>(k0.rows());
    if (n <= 0 || k0.cols() != n || deltaK.rows() != n || deltaK.cols() != n) {
        result.message = QStringLiteral("屈曲特征问题的矩阵维数不一致。");
        return result;
    }
    const int wanted = std::max(1, count);
    const QString key = eigenSolver.trimmed().toLower();
    const bool forceDense = key == QStringLiteral("dense");
    const bool forceSparse = key == QStringLiteral("sparse");
    // 稀疏 Lanczos 要求 nev < ncv ≤ n；问题过小时一律走稠密。
    const bool useDense = forceDense
                          || n <= wanted + 2
                          || (!forceSparse && n <= kGlobalStabilityAutoDenseDofLimit);

    Vector mu;
    Matrix vectors;
    if (useDense) {
        Matrix a(k0);
        Matrix b(deltaK);
        a = 0.5 * (a + a.transpose());
        b = 0.5 * (b + b.transpose());
        Eigen::LLT<Matrix> llt(a);
        if (llt.info() != Eigen::Success) {
            result.message = QStringLiteral("无外荷载状态的切线刚度不正定（结构在预应力态即为机构或已失稳），无法进行线性屈曲分析。");
            return result;
        }
        Eigen::GeneralizedSelfAdjointEigenSolver<Matrix> solver(b, a);
        if (solver.info() != Eigen::Success) {
            result.message = QStringLiteral("稠密广义特征值求解失败。");
            return result;
        }
        mu = solver.eigenvalues();
        vectors = solver.eigenvectors();
        result.solverUsed = QStringLiteral("dense");
    } else {
        SparseMatrix a = k0;
        SparseMatrix b = deltaK;
        a.makeCompressed();
        b.makeCompressed();
        Spectra::SparseCholesky<double> bOp(a);
        if (bOp.info() != Spectra::CompInfo::Successful) {
            result.message = QStringLiteral("无外荷载状态的切线刚度不正定（结构在预应力态即为机构或已失稳），无法进行线性屈曲分析。");
            return result;
        }
        Spectra::SparseSymMatProd<double> op(b);
        const int nev = std::min(wanted, n - 2);
        const int ncv = std::min(n, std::max(2 * nev + 1, nev + 20));
        Spectra::SymGEigsSolver<Spectra::SparseSymMatProd<double>,
                                Spectra::SparseCholesky<double>,
                                Spectra::GEigsMode::Cholesky>
            solver(op, bOp, nev, ncv);
        solver.init();
        const int converged = static_cast<int>(
            solver.compute(Spectra::SortRule::SmallestAlge,
                           std::max(1, maxIterations),
                           tolerance > 0.0 ? tolerance : 1.0e-8,
                           Spectra::SortRule::SmallestAlge));
        if (converged <= 0) {
            result.message = QStringLiteral("稀疏屈曲特征值迭代未收敛，可改用稠密求解器或增加最大迭代次数。");
            return result;
        }
        mu = solver.eigenvalues();
        vectors = solver.eigenvectors(mu.size());
        result.solverUsed = solver.info() == Spectra::CompInfo::Successful
                                ? QStringLiteral("sparse")
                                : QStringLiteral("sparse_partial");
    }

    // μ = −1/λ：只有负 μ 对应正的屈曲荷载系数；正 μ 是反向加载才会屈曲的方向。
    double muScale = 0.0;
    for (int idx = 0; idx < mu.size(); ++idx) {
        if (std::isfinite(mu(idx))) {
            muScale = std::max(muScale, std::abs(mu(idx)));
        }
    }
    const double muThreshold = std::max(1.0 / kMaxReportedBucklingFactor, 1.0e-12 * muScale);
    std::vector<std::pair<double, int>> candidates;
    for (int idx = 0; idx < mu.size(); ++idx) {
        if (std::isfinite(mu(idx)) && mu(idx) < -muThreshold) {
            candidates.emplace_back(-1.0 / mu(idx), idx);
        }
    }
    std::sort(candidates.begin(), candidates.end());
    if (static_cast<int>(candidates.size()) > wanted) {
        candidates.resize(static_cast<std::size_t>(wanted));
    }
    result.factors = Vector::Zero(static_cast<int>(candidates.size()));
    result.modes = Matrix::Zero(n, static_cast<int>(candidates.size()));
    for (std::size_t idx = 0; idx < candidates.size(); ++idx) {
        result.factors(static_cast<int>(idx)) = candidates[idx].first;
        result.modes.col(static_cast<int>(idx)) = vectors.col(candidates[idx].second);
    }
    result.ok = true;
    if (candidates.empty()) {
        result.message = QStringLiteral("设计荷载方向上未发现屈曲（荷载未使结构产生可导致失稳的压应力）。");
    }
    return result;
}

StiffnessInertia projectedStiffnessInertia(const SparseMatrix& projectedStiffness) {
    StiffnessInertia inertia;
    if (projectedStiffness.rows() <= 0) {
        inertia.factorized = true;
        inertia.positiveDefinite = true;
        inertia.minPivotRatio = 1.0;
        return inertia;
    }
    Eigen::SimplicialLDLT<SparseMatrix> ldlt;
    ldlt.compute(projectedStiffness);
    if (ldlt.info() != Eigen::Success) {
        return inertia;
    }
    const Vector d = ldlt.vectorD();
    if (d.size() <= 0 || !d.allFinite()) {
        return inertia;
    }
    inertia.factorized = true;
    const double maxAbs = d.cwiseAbs().maxCoeff();
    for (int idx = 0; idx < d.size(); ++idx) {
        if (d(idx) <= 0.0) {
            ++inertia.negativeCount;
        }
    }
    inertia.minPivotRatio = maxAbs > 0.0 ? d.minCoeff() / maxAbs : 0.0;
    inertia.positiveDefinite = inertia.negativeCount == 0 && maxAbs > 0.0;
    return inertia;
}

LoadFactorSearchResult searchCriticalLoadFactor(
    const LoadFactorSearchOptions& options,
    const std::function<bool(double loadFactor, QString* failureReason)>& trialSolve) {
    LoadFactorSearchResult result;
    const double maxFactor = options.maxLoadFactor > 0.0 ? options.maxLoadFactor : 10.0;
    const double initialIncrement =
        std::clamp(options.initialIncrement > 0.0 ? options.initialIncrement : maxFactor / 15.0,
                   1.0e-9 * maxFactor,
                   maxFactor);
    const double relativeTolerance = options.relativeTolerance > 0.0 ? options.relativeTolerance : 0.01;
    double increment = initialIncrement;
    double accepted = 0.0;
    while (true) {
        if (result.solveCount >= std::max(1, options.maxSolves)) {
            result.exhaustedSolves = true;
            break;
        }
        const double trial = std::min(accepted + increment, maxFactor);
        QString reason;
        ++result.solveCount;
        if (trialSolve(trial, &reason)) {
            accepted = trial;
            if (accepted >= maxFactor * (1.0 - 1.0e-12)) {
                result.reachedMaxFactor = true;
                break;
            }
        } else {
            result.lastFailureReason = reason;
            // 稳定点 accepted 与失败点 trial 构成的区间已小于分辨率即停止，否则对半缩小步长。
            const double bracket = trial - accepted;
            const double resolution = relativeTolerance * std::max(accepted, initialIncrement);
            if (bracket <= resolution) {
                break;
            }
            increment = 0.5 * bracket;
        }
    }
    result.criticalFactor = accepted;
    return result;
}

} // namespace gt::analysis
