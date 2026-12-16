#include "math/LinearAlgebra.h"

namespace gt::math {

SparseMatrix buildSparseMatrix(Index rows,
                               Index cols,
                               const std::vector<Triplet>& triplets) {
    SparseMatrix matrix(rows, cols);
    matrix.setFromTriplets(triplets.begin(), triplets.end());
    matrix.makeCompressed();
    return matrix;
}

Vector buildZeroVector(Index size) {
    return Vector::Zero(size);
}

Matrix buildZeroMatrix(Index rows, Index cols) {
    return Matrix::Zero(rows, cols);
}

bool denseSelfAdjointEigenSolve(const Matrix& matrix,
                                Vector* eigenvaluesOut,
                                Matrix* eigenvectorsOut) {
    DenseEigenSolver solver(matrix);
    if (solver.info() != Eigen::Success) {
        return false;
    }

    if (eigenvaluesOut != nullptr) {
        *eigenvaluesOut = solver.eigenvalues();
    }
    if (eigenvectorsOut != nullptr) {
        *eigenvectorsOut = solver.eigenvectors();
    }
    return true;
}

} // namespace gt::math
