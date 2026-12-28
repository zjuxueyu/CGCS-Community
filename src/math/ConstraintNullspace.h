#pragma once

#include "math/LinearAlgebra.h"

namespace gt::math {

// 约束矩阵 C（m×n，列为自由度）按“经由共享列耦合的行”拆成互不相交的块：
// 不同块的行、列都不重叠，C 经行列置换后是块对角的。对每块做小规模稠密 SVD，
// 其结果与对整个 C 做一次稠密 SVD 完全等价（奇异值是各块奇异值的并集），
// 但代价从 O(n³) 降到各块规模的立方和——支座只约束单个自由度时块大小为 1。

// 返回 null(C) 的正交归一基 T（n×k，稀疏，列两两正交）。奇异值 > singularValueTolerance
// 计入秩（绝对阈值，与模态/稳定分析原有稠密 SVD 一致）。未被任何约束触及的自由度
// 直接对应单位列；largestBlockColumns 可选输出最大耦合块的列数，便于诊断。
SparseMatrix constraintNullspaceBasis(const SparseMatrix& constraintMatrix,
                                      double singularValueTolerance,
                                      int* largestBlockColumns = nullptr);

// 求 Cᵀ x ≈ rhs 的最小范数最小二乘解（等价于 pinv(Cᵀ)·rhs）。截断阈值与
// Eigen 稠密伪逆约定一致：max(n, m)·eps·σ_max，σ_max 取全局（所有块）最大奇异值。
Vector constraintTransposeMinimumNormSolve(const SparseMatrix& constraintMatrix,
                                           const Vector& rhs);

// 稳定、模态分析以单位行范数判定每个耦合块的相对秩，避免方程量纲影响自由度数。
SparseMatrix constraintTangentBasis(const SparseMatrix& constraintMatrix);

// 与 constraintTangentBasis 采用同一秩判据。最小化的是原始约束乘子的欧氏范数。
Vector minimumNormConstraintReactions(const SparseMatrix& constraintMatrix, const Vector& rhs);

} // namespace gt::math
