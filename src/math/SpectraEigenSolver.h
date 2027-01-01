#pragma once

#include <functional>

#include <QString>

#include "math/LinearAlgebra.h"

namespace gt::math {

struct SpectraEigenOptions {
    int eigenvalueCount = 10;
    int subspaceDimension = 0;
    int maxIterations = 200;
    double residualTolerance = 1.0e-8;
};

struct SpectraEigenResult {
    Vector eigenvalues;
    Matrix eigenvectors;
    Vector residualNorms;
    int iterations = 0;
    int convergedCount = 0;
    bool converged = false;
    QString status;
};

SpectraEigenResult solveSmallestEigenpairsSpectra(const SparseMatrix& matrix,
                                                  const SpectraEigenOptions& options);

// 广义对称特征问题 K φ = λ M φ（M 正定）的最小若干阶：稀疏 LDLᵀ 移位求逆 + Spectra
// 隐式重启 Lanczos。移位 σ 取在谱下方（LDLᵀ 惯性数为 0 才接受），因此“离 σ 最近”
// 即“代数最小”；求完后在 λ_k 上方做一次 Sturm 序列计数，发现漏掉的重根（对称索穹顶
// 常见的成对频率）时以已收敛振型做 M-正交收缩后补算。
struct SpectraGeneralizedEigenOptions {
    int eigenvalueCount = 10;
    int subspaceDimension = 0;
    int maxIterations = 300;
    double tolerance = 1.0e-8;
    bool verifyWithSturmSequence = true;
};

struct SpectraGeneralizedEigenProgress {
    QString stage;
    int factorizations = 0;
    int operatorApplications = 0;
    int convergedCount = 0;
    int targetCount = 0;
    double shift = 0.0;
};

// 返回 true 表示请求停止（结果 status 为 "stopped"）。
using SpectraGeneralizedProgressCallback =
    std::function<bool(const SpectraGeneralizedEigenProgress&)>;

struct SpectraGeneralizedEigenResult {
    Vector eigenvalues;
    Matrix eigenvectors;
    Vector residualNorms;
    double shift = 0.0;
    int factorizations = 0;
    int iterations = 0;
    int operatorApplications = 0;
    int convergedCount = 0;
    int sturmCount = -1;
    bool sturmCheckPassed = false;
    bool converged = false;
    QString status;
};

// K = stiffness + columns * diag(signs) * columnsᵀ，signs 每项为 ±1 或 0。
// 低秩项同时参与移位回代、惯性计数、Ritz 精修和残差，不显式展开。
SpectraGeneralizedEigenResult solveSmallestGeneralizedEigenpairsSpectra(
    const SparseMatrix& stiffness,
    const SparseMatrix& mass,
    const SpectraGeneralizedEigenOptions& options,
    const SpectraGeneralizedProgressCallback& progressCallback = {},
    const Matrix& columns = {},
    const Vector& signs = {});

} // namespace gt::math
