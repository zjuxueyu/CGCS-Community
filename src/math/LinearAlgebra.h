#pragma once

#include <vector>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/IterativeLinearSolvers>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <Eigen/SparseLU>

namespace gt::math {

using Scalar = double;

using Vector = Eigen::VectorXd;
using Matrix = Eigen::MatrixXd;
using Index = Eigen::Index;

using Vector3 = Eigen::Matrix<Scalar, 3, 1, Eigen::DontAlign>;
using Matrix3 = Eigen::Matrix<Scalar, 3, 3>;

using SparseMatrix = Eigen::SparseMatrix<Scalar>;
using Triplet = Eigen::Triplet<Scalar>;

using DenseEigenSolver = Eigen::SelfAdjointEigenSolver<Matrix>;
using SparseLLTSolver = Eigen::SimplicialLLT<SparseMatrix>;
using SparseLUSolver = Eigen::SparseLU<SparseMatrix>;
using ConjugateGradientSolver = Eigen::ConjugateGradient<SparseMatrix, Eigen::Lower | Eigen::Upper>;

SparseMatrix buildSparseMatrix(Index rows,
                               Index cols,
                               const std::vector<Triplet>& triplets);

Vector buildZeroVector(Index size);

Matrix buildZeroMatrix(Index rows, Index cols);

bool denseSelfAdjointEigenSolve(const Matrix& matrix,
                                Vector* eigenvaluesOut,
                                Matrix* eigenvectorsOut = nullptr);

} // namespace gt::math
