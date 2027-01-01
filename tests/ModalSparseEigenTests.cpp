// 模态稀疏求解回归测试：约束零空间分块 SVD 与全局稠密 SVD 等价、最小范数解与稠密伪逆一致、
// 稀疏移位求逆 Lanczos 与稠密广义特征分解一致（含正方形网格的精确重根、自由-自由零模态、
// 负刚度方向）。只依赖 math 层：ConstraintNullspace / SpectraEigenSolver。
#include "math/ConstraintNullspace.h"
#include "math/SpectraEigenSolver.h"

#include <QTextStream>

#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Triplet;
using gt::math::Vector;

int checks = 0;

void require(bool ok, const std::string& message) {
    ++checks;
    if (!ok) {
        throw std::runtime_error(message);
    }
}

Matrix denseNullspace(const Matrix& constraint, double tolerance) {
    Eigen::JacobiSVD<Matrix> svd(constraint, Eigen::ComputeFullV);
    int rank = 0;
    for (int idx = 0; idx < svd.singularValues().size(); ++idx) {
        if (svd.singularValues()(idx) > tolerance) {
            ++rank;
        }
    }
    return svd.matrixV().rightCols(constraint.cols() - rank);
}

// 单自由度支座、多自由度耦合约束、冗余行、近零行混合的约束矩阵。
SparseMatrix mixedConstraintMatrix(int dofCount, std::mt19937& rng) {
    std::uniform_int_distribution<int> dof(0, dofCount - 1);
    std::uniform_real_distribution<double> value(-2.0, 2.0);
    std::vector<Triplet> triplets;
    int row = 0;
    for (int idx = 0; idx < 25; ++idx) {
        triplets.emplace_back(row++, dof(rng), 1.0);
    }
    for (int idx = 0; idx < 15; ++idx) {
        const int width = 2 + idx % 4;
        for (int k = 0; k < width; ++k) {
            triplets.emplace_back(row, dof(rng), value(rng));
        }
        ++row;
    }
    // 冗余：两行之和再出现一次（秩不增加）。
    std::vector<Triplet> redundant;
    for (const Triplet& t : triplets) {
        if (t.row() == 30 || t.row() == 31) {
            redundant.emplace_back(row, t.col(), t.value());
        }
    }
    triplets.insert(triplets.end(), redundant.begin(), redundant.end());
    ++row;
    // 低于秩阈值的“软”约束不应消去自由度。
    triplets.emplace_back(row++, dof(rng), 1.0e-9);
    SparseMatrix constraint(row, dofCount);
    constraint.setFromTriplets(triplets.begin(), triplets.end());
    constraint.makeCompressed();
    return constraint;
}

void testConstraintNullspace() {
    std::mt19937 rng(20261003);
    const int dofCount = 160;
    const SparseMatrix constraint = mixedConstraintMatrix(dofCount, rng);
    const Matrix dense(constraint);
    const double tolerance = 1.0e-6;

    const SparseMatrix basis = gt::math::constraintNullspaceBasis(constraint, tolerance);
    const Matrix sparseBasis(basis);
    const Matrix reference = denseNullspace(dense, tolerance);
    require(sparseBasis.rows() == dofCount, "nullspace basis row count");
    require(sparseBasis.cols() == reference.cols(), "nullspace dimension matches dense SVD");
    require((sparseBasis.transpose() * sparseBasis - Matrix::Identity(sparseBasis.cols(), sparseBasis.cols()))
                    .norm() < 1.0e-12,
            "nullspace basis is orthonormal");
    require((dense * sparseBasis).norm() < 1.0e-6 * std::max(1.0, dense.norm()), "basis lies in null(C)");
    const Matrix projector = sparseBasis * sparseBasis.transpose();
    const Matrix referenceProjector = reference * reference.transpose();
    require((projector - referenceProjector).norm() < 1.0e-10, "nullspace projector equals dense SVD projector");

    Vector rhs = Vector::Zero(dofCount);
    std::uniform_real_distribution<double> value(-1.0, 1.0);
    for (int idx = 0; idx < dofCount; ++idx) {
        rhs(idx) = value(rng);
    }
    const Vector solution = gt::math::constraintTransposeMinimumNormSolve(constraint, rhs);
    const Matrix transposed = dense.transpose();
    Eigen::JacobiSVD<Matrix> svd(transposed, Eigen::ComputeThinU | Eigen::ComputeThinV);
    const double pinvTolerance = std::max(transposed.rows(), transposed.cols())
                                 * std::numeric_limits<double>::epsilon() * svd.singularValues().maxCoeff();
    Vector inverseSingular = Vector::Zero(svd.singularValues().size());
    for (int idx = 0; idx < inverseSingular.size(); ++idx) {
        if (svd.singularValues()(idx) > pinvTolerance) {
            inverseSingular(idx) = 1.0 / svd.singularValues()(idx);
        }
    }
    const Vector referenceSolution =
        svd.matrixV() * inverseSingular.asDiagonal() * svd.matrixU().transpose() * rhs;
    require((solution - referenceSolution).norm() < 1.0e-8 * std::max(1.0, referenceSolution.norm()),
            "minimum-norm solve equals dense pseudo-inverse");

    const SparseMatrix unconstrained(0, dofCount);
    require(gt::math::constraintNullspaceBasis(SparseMatrix(5, dofCount), tolerance).cols() == dofCount,
            "empty constraint rows keep every DOF");
    (void)unconstrained;
}

void testScaledRedundantConstraints() {
    // 同一几何约束改变尺度、符号并重复出现；列 4 保持真实机构，最后一行恒为零。
    Matrix c = Matrix::Zero(6, 5);
    c(0, 0) = 2.;
    c(1, 0) = -6.;
    c(2, 1) = c(2, 2) = 2.e-12;
    c(3, 1) = c(3, 2) = 3.e-12;
    c(4, 3) = 1.e5;
    const SparseMatrix constraints = c.sparseView();
    const Matrix basis(gt::math::constraintTangentBasis(constraints));
    require(basis.cols() == 2, "scaled duplicate equations leave two physical DOFs");
    Matrix projector = Matrix::Zero(5, 5);
    projector(1, 1) = projector(2, 2) = .5;
    projector(1, 2) = projector(2, 1) = -.5;
    projector(4, 4) = 1.;
    require((basis * basis.transpose() - projector).norm() < 1.e-11, "physical nullspace after row rescaling");
    Vector rhs(5);
    rhs << 20., 13., 13., 4., 3.;
    const Vector lambda = gt::math::minimumNormConstraintReactions(constraints, rhs);
    require(std::abs(lambda(0) - 1.) < 1.e-11 && std::abs(lambda(1) + 3.) < 1.e-11,
            "minimum norm uses original, not unit-normalized, reactions");
    require(std::abs(lambda(2) * 1.e-12 - 2.) < 1.e-11 && std::abs(lambda(3) * 1.e-12 - 3.) < 1.e-11,
            "small independent row block still carries its load");
    require(std::abs(lambda(4) - 4.e-5) < 1.e-11 && lambda(5) == 0., "zero equation has zero reaction");
    require((c.transpose() * lambda + projector * rhs - rhs).norm() < 1.e-9,
            "reaction recovery leaves the unsupported component untouched");

    Matrix near = Matrix::Zero(2, 3);
    near(0, 0) = near(1, 0) = 1.;
    near(1, 1) = 1.e-8;
    require(gt::math::constraintTangentBasis(near.sparseView()).cols() == 1, "weak independent direction retained");
    near(1, 1) = 1.e-13;
    require(gt::math::constraintTangentBasis(near.sparseView()).cols() == 2, "near duplicate at rank tolerance");
    const Vector load = Vector::Ones(3);
    const Vector reaction = gt::math::minimumNormConstraintReactions(near.sparseView(), load);
    require(std::abs(reaction(0) - .5) + std::abs(reaction(1) - .5) < 1.e-10,
            "reaction solve uses the same rank as the tangent projection");
}

// 一维线性单元（长度 h）刚度/一致质量，节点数 count；fixEnds 时去掉两端节点。
void oneDimensional(int count, bool fixEnds, SparseMatrix* stiffness, SparseMatrix* mass) {
    const double h = 1.0 / static_cast<double>(count - 1);
    std::vector<Triplet> k;
    std::vector<Triplet> m;
    auto index = [count, fixEnds](int node) { return fixEnds ? (node == 0 || node == count - 1 ? -1 : node - 1) : node; };
    for (int element = 0; element + 1 < count; ++element) {
        const int a = index(element);
        const int b = index(element + 1);
        const int nodes[2] = {a, b};
        const double ke[2][2] = {{1.0 / h, -1.0 / h}, {-1.0 / h, 1.0 / h}};
        const double me[2][2] = {{h / 3.0, h / 6.0}, {h / 6.0, h / 3.0}};
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 2; ++j) {
                if (nodes[i] >= 0 && nodes[j] >= 0) {
                    k.emplace_back(nodes[i], nodes[j], ke[i][j]);
                    m.emplace_back(nodes[i], nodes[j], me[i][j]);
                }
            }
        }
    }
    const int size = fixEnds ? count - 2 : count;
    stiffness->resize(size, size);
    mass->resize(size, size);
    stiffness->setFromTriplets(k.begin(), k.end());
    mass->setFromTriplets(m.begin(), m.end());
}

SparseMatrix kron(const SparseMatrix& a, const SparseMatrix& b) {
    std::vector<Triplet> triplets;
    for (int ca = 0; ca < a.outerSize(); ++ca) {
        for (SparseMatrix::InnerIterator ia(a, ca); ia; ++ia) {
            for (int cb = 0; cb < b.outerSize(); ++cb) {
                for (SparseMatrix::InnerIterator ib(b, cb); ib; ++ib) {
                    triplets.emplace_back(static_cast<int>(ia.row() * b.rows() + ib.row()),
                                          static_cast<int>(ia.col() * b.cols() + ib.col()),
                                          ia.value() * ib.value());
                }
            }
        }
    }
    SparseMatrix result(a.rows() * b.rows(), a.cols() * b.cols());
    result.setFromTriplets(triplets.begin(), triplets.end());
    result.makeCompressed();
    return result;
}

// 正方形网格上的标量“膜”：K = K1⊗M1 + M1⊗K1，M = M1⊗M1。x/y 对称 ⇒ λ_{ij} = λ_{ji} 精确重根。
void squareMembrane(int count, bool fixEnds, SparseMatrix* stiffness, SparseMatrix* mass) {
    SparseMatrix k1;
    SparseMatrix m1;
    oneDimensional(count, fixEnds, &k1, &m1);
    *stiffness = kron(k1, m1) + kron(m1, k1);
    *mass = kron(m1, m1);
    stiffness->makeCompressed();
    mass->makeCompressed();
}

void compareWithDense(const SparseMatrix& stiffness,
                      const SparseMatrix& mass,
                      int count,
                      double absoluteFloor,
                      const std::string& label,
                      const Matrix& columns = {},
                      const Vector& signs = {}) {
    Matrix full(stiffness);
    if (columns.cols()) {
        full.noalias() += columns * signs.asDiagonal() * columns.transpose();
    }
    Eigen::GeneralizedSelfAdjointEigenSolver<Matrix> dense{full, Matrix(mass)};
    require(dense.info() == Eigen::Success, label + ": dense reference solve");
    gt::math::SpectraGeneralizedEigenOptions options;
    options.eigenvalueCount = count;
    const gt::math::SpectraGeneralizedEigenResult sparse =
        gt::math::solveSmallestGeneralizedEigenpairsSpectra(stiffness, mass, options, {}, columns, signs);
    require(sparse.converged, label + ": sparse solve converged (" + sparse.status.toStdString() + ")");
    require(sparse.sturmCheckPassed, label + ": Sturm count matches");
    require(sparse.eigenvalues.size() == count, label + ": eigenvalue count");
    for (int idx = 0; idx < count; ++idx) {
        const double reference = dense.eigenvalues()(idx);
        const double value = sparse.eigenvalues(idx);
        const double scale = std::max(std::abs(reference), absoluteFloor);
        require(std::abs(value - reference) <= 1.0e-8 * scale,
                label + ": eigenvalue " + std::to_string(idx + 1) + " " + std::to_string(value) + " vs "
                    + std::to_string(reference));
        const Vector phi = sparse.eigenvectors.col(idx);
        require(std::abs(phi.dot(mass * phi) - 1.0) < 1.0e-8, label + ": mode is mass-normalised");
        require(sparse.residualNorms(idx) <= 1.0e-7 * std::max(1.0, full.norm()),
                label + ": residual of mode " + std::to_string(idx + 1));
        if (columns.cols()) {
            const double direct = (full * phi - value * (mass * phi)).norm();
            require(std::abs(direct - sparse.residualNorms(idx)) < 1.e-10 * full.norm(),
                    label + ": residual includes all low-rank columns");
        }
    }
}

void testSquareMembraneRepeatedRoots() {
    SparseMatrix stiffness;
    SparseMatrix mass;
    squareMembrane(32, true, &stiffness, &mass);
    // 前 12 阶里含 (1,2)/(2,1)、(1,3)/(3,1)、(2,3)/(3,2) 等精确重根。
    compareWithDense(stiffness, mass, 12, 1.0, "fixed square membrane");
}

void testFreeFreeZeroMode() {
    SparseMatrix stiffness;
    SparseMatrix mass;
    squareMembrane(24, false, &stiffness, &mass);
    compareWithDense(stiffness, mass, 6, 1.0, "free square membrane");
}

void testNegativeStiffnessDirections() {
    SparseMatrix stiffness;
    SparseMatrix mass;
    squareMembrane(28, true, &stiffness, &mass);
    // 整体下移使前几阶变为负值（失稳方向），初始负移位上方出现负特征值，需逐级下移 σ。
    const SparseMatrix shifted = stiffness - 80.0 * mass;
    compareWithDense(shifted, mass, 8, 1.0, "indefinite square membrane");
}

void testLowRankStiffness() {
    // The positive term stabilizes an indefinite base and creates a double
    // eigenvalue at 4. The negative term moves another mode below the Sturm cut.
    constexpr int n = 64;
    SparseMatrix base(n, n), mass(n, n);
    mass.setIdentity();
    for (int i = 0; i < n; ++i) {
        base.insert(i, i) = i == 0 ? -2.0 : i + 1.0;
    }
    Matrix columns = Matrix::Zero(n, 3);
    columns(0, 0) = std::sqrt(6.0);
    columns(39, 1) = std::sqrt(34.5);
    columns.col(2).setOnes();
    Vector signs(3);
    signs << 1., -1., 0.;
    compareWithDense(base, mass, 8, 1., "indefinite base with signed update", columns, signs);

    // Coupled columns and non-diagonal M. A destabilizing update must move
    // the shift below the smallest eigenvalue of the updated pencil.
    oneDimensional(n + 2, true, &base, &mass);
    columns.col(0) = Vector::LinSpaced(n, -.1, .15);
    columns.col(1).setConstant(.1);
    columns.col(2) = .5 * columns.col(0);
    signs(2) = 1.;
    compareWithDense(base, mass, 9, 1., "coupled low-rank columns", columns, signs);
    const auto invalid = gt::math::solveSmallestGeneralizedEigenpairsSpectra(
        base, mass, {}, {}, columns, signs.head(2));
    require(!invalid.converged && invalid.status == QStringLiteral("invalid_low_rank_update"),
            "mismatched low-rank input rejected");
}

} // namespace

int main() {
    QTextStream out(stdout);
    try {
        testConstraintNullspace();
        testScaledRedundantConstraints();
        testSquareMembraneRepeatedRoots();
        testFreeFreeZeroMode();
        testNegativeStiffnessDirections();
        testLowRankStiffness();
    } catch (const std::exception& ex) {
        out << "FAILED after " << checks << " checks: " << ex.what() << "\n";
        return 1;
    }
    out << "ModalSparseEigenTests passed (" << checks << " checks)\n";
    return 0;
}
