#include "math/SpectraEigenSolver.h"

#include "util/ExceptionText.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <vector>

#include <Spectra/SymEigsShiftSolver.h>
#include <Spectra/MatOp/SparseSymMatProd.h>
#include <Spectra/SymEigsSolver.h>
#include <Spectra/SymGEigsShiftSolver.h>

namespace {

using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::SpectraEigenOptions;
using gt::math::SpectraEigenResult;
using gt::math::Vector;

void sortEigenpairs(Vector* eigenvalues, Matrix* eigenvectors) {
    if (eigenvalues == nullptr || eigenvectors == nullptr || eigenvalues->size() <= 1) {
        return;
    }
    std::vector<int> order(static_cast<std::size_t>(eigenvalues->size()));
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [eigenvalues](int lhs, int rhs) {
        return (*eigenvalues)(lhs) < (*eigenvalues)(rhs);
    });

    Vector sortedValues(eigenvalues->size());
    Matrix sortedVectors(eigenvectors->rows(), eigenvectors->cols());
    for (int idx = 0; idx < static_cast<int>(order.size()); ++idx) {
        const int source = order[static_cast<std::size_t>(idx)];
        sortedValues(idx) = (*eigenvalues)(source);
        sortedVectors.col(idx) = eigenvectors->col(source);
    }
    *eigenvalues = sortedValues;
    *eigenvectors = sortedVectors;
}

Vector residualNormsFor(const SparseMatrix& matrix,
                        const Vector& eigenvalues,
                        const Matrix& eigenvectors) {
    Vector residuals = Vector::Zero(eigenvalues.size());
    for (int col = 0; col < eigenvalues.size(); ++col) {
        const Vector residual =
            matrix * eigenvectors.col(col) - eigenvalues(col) * eigenvectors.col(col);
        residuals(col) = residual.norm();
    }
    return residuals;
}

int countResidualsBelow(const Vector& residualNorms, double tolerance) {
    int count = 0;
    for (int idx = 0; idx < residualNorms.size(); ++idx) {
        if (std::isfinite(residualNorms(idx)) && residualNorms(idx) <= tolerance) {
            ++count;
        }
    }
    return count;
}

int autoSubspaceDimension(int n, int targetCount, int requested) {
    if (n <= 1 || targetCount <= 0) {
        return 0;
    }
    if (requested > targetCount && requested <= n) {
        return requested;
    }
    int ncv = std::max(2 * targetCount + 1, std::min(n, std::max(4 * targetCount + 20, 60)));
    ncv = std::min(n, ncv);
    if (ncv <= targetCount) {
        ncv = std::min(n, targetCount + 1);
    }
    return ncv;
}

class EigenSymmetricShiftSolve {
public:
    using Scalar = double;

    explicit EigenSymmetricShiftSolve(const SparseMatrix& matrix)
        : matrix_(matrix),
          n_(static_cast<int>(matrix.rows())) {}

    int rows() const { return n_; }
    int cols() const { return n_; }

    void set_shift(const double& sigma) {
        SparseMatrix shifted = matrix_;
        shifted.makeCompressed();
        for (int idx = 0; idx < n_; ++idx) {
            shifted.coeffRef(idx, idx) -= sigma;
        }
        shifted.makeCompressed();
        solver_.compute(shifted);
        if (solver_.info() != Eigen::Success) {
            throw std::runtime_error("SimplicialLDLT factorization failed.");
        }
    }

    void perform_op(const double* xIn, double* yOut) const {
        Eigen::Map<const Vector> x(xIn, n_);
        Eigen::Map<Vector> y(yOut, n_);
        y.noalias() = solver_.solve(x);
    }

private:
    SparseMatrix matrix_;
    int n_ = 0;
    Eigen::SimplicialLDLT<SparseMatrix> solver_;
};

double lowerGershgorinBound(const SparseMatrix& matrix) {
    double lowerBound = std::numeric_limits<double>::infinity();
    Vector diagonal = Vector::Zero(matrix.rows());
    Vector offDiagonalRadius = Vector::Zero(matrix.rows());
    for (int outer = 0; outer < matrix.outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(matrix, outer); it; ++it) {
            const int row = static_cast<int>(it.row());
            const int col = static_cast<int>(it.col());
            const double value = it.value();
            if (row == col) {
                diagonal(row) += value;
            } else {
                offDiagonalRadius(row) += std::abs(value);
            }
        }
    }
    for (int row = 0; row < matrix.rows(); ++row) {
        lowerBound = std::min(lowerBound, diagonal(row) - offDiagonalRadius(row));
    }
    if (!std::isfinite(lowerBound)) {
        return -1.0;
    }
    const double scale = std::max(1.0, std::abs(lowerBound));
    return lowerBound - 1.0e-6 * scale - 1.0;
}

// ---- 广义问题：K φ = λ M φ ----

using gt::math::SpectraGeneralizedEigenOptions;
using gt::math::SpectraGeneralizedEigenProgress;
using gt::math::SpectraGeneralizedEigenResult;
using gt::math::SpectraGeneralizedProgressCallback;

// 初始移位相对 diag(K)/diag(M) 中位数的比例：足够小，使 σ 贴近谱底（收敛比
// ≈ λ_{k+1}/λ_k）；又不为 0，使含刚体/机构零模态时 K−σM 仍正定可分解。
constexpr double kInitialShiftRatio = 1.0e-8;
// σ 下方仍有特征值（负刚度方向）时每次下移的倍数与尝试次数。
constexpr double kShiftDescentFactor = 100.0;
constexpr int kMaxShiftAttempts = 10;
// LDLᵀ 主元相对最大主元小于该值视为奇异（σ 恰好落在特征值上）。
constexpr double kSingularPivotRatio = 1.0e-15;
// Sturm 计数点 σc = λ_k + kSturmRelativeGap·(λ_k − σ)，落在 λ_k 的重根簇之上；按到移位的
// 距离取间隙，λ_k≈0（全是刚体模态）时 K − σc M 也不会近奇异。σc 下方若有未求的
// 相邻特征值，只会多触发一次收缩补算，最终仍取前 k 阶。
constexpr double kSturmRelativeGap = 1.0e-4;
constexpr int kMaxDeflationRounds = 3;
constexpr double kMaxLanczosTolerance = 1.0e-10;
// 新振型与已有振型 M-内积超过该值视为重复。
constexpr double kDuplicateOverlap = 0.5;

struct GeneralizedSolveStopped {};

class ShiftedLdlt {
public:
    ShiftedLdlt(const Matrix& columns, const Vector& signs)
        : columns_(columns), signs_(signs) {}

    // 分解 K − σM；奇异或主元非有限时返回 false。
    bool factorize(const SparseMatrix& stiffness, const SparseMatrix& mass, double sigma) {
        SparseMatrix shifted = stiffness - sigma * mass;
        shifted.makeCompressed();
        if (!analyzed_ || shifted.nonZeros() != patternNonZeros_) {
            ldlt_.analyzePattern(shifted);
            analyzed_ = true;
            patternNonZeros_ = shifted.nonZeros();
        }
        ldlt_.factorize(shifted);
        negativeCount_ = -1;
        if (ldlt_.info() != Eigen::Success) {
            return false;
        }
        const Vector& pivots = ldlt_.vectorD();
        if (pivots.size() <= 0 || !pivots.allFinite()) {
            return false;
        }
        const double maxAbs = pivots.cwiseAbs().maxCoeff();
        if (!(pivots.cwiseAbs().minCoeff() > kSingularPivotRatio * maxAbs)) {
            return false;
        }
        negativeCount_ = static_cast<int>((pivots.array() < 0.0).count());
        if (columns_.cols() == 0) {
            return true;
        }

        // B = stiffness − σM, Z = B⁻¹U, C = S + UᵀZ, S = diag(±1).
        // 对 [B U; Uᵀ −S] 分别消去两个对角块，得到
        // neg(B + USUᵀ) = neg(B) + pos(C) − pos(S)。允许 B 本身不定。
        Matrix z = ldlt_.solve(columns_);
        if (!z.allFinite()) {
            return false;
        }
        Matrix schur = columns_.transpose() * z;
        schur = (0.5 * (schur + schur.transpose())).eval();
        schur.diagonal() += signs_;
        if (!schur.allFinite()) {
            return false;
        }
        Eigen::SelfAdjointEigenSolver<Matrix> eig(schur);
        if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite()) {
            return false;
        }
        const Vector& d = eig.eigenvalues();
        const double scale = std::max(1.0, d.cwiseAbs().maxCoeff());
        if (d.cwiseAbs().minCoeff() <= kSingularPivotRatio * scale) {
            return false;
        }
        negativeCount_ += static_cast<int>((d.array() > 0.0).count() - (signs_.array() > 0.0).count());

        // Woodbury: (B + USUᵀ)⁻¹ = B⁻¹ − Z C⁻¹ Zᵀ。
        // 预先将 C 的特征向量和尺度合入 Z，每次回代只需两次瘦矩阵乘法。
        correction_.noalias() = z * eig.eigenvectors();
        correction_ *= d.cwiseAbs().cwiseSqrt().cwiseInverse().asDiagonal();
        correctionSigns_ = d.cwiseSign();
        return correction_.allFinite() && negativeCount_ >= 0 && negativeCount_ <= shifted.rows();
    }

    // Sylvester 惯性定理：负主元个数 = 小于 σ 的广义特征值个数。
    int negativeCount() const { return negativeCount_; }

    void solve(const Eigen::Map<const Vector>& rhs, Eigen::Map<Vector>& out) const {
        out.noalias() = ldlt_.solve(rhs);
        if (correction_.cols()) {
            const Vector weights = correctionSigns_.cwiseProduct(correction_.transpose() * rhs);
            out.noalias() -= correction_ * weights;
        }
    }

    Matrix solve(const Matrix& rhs) const {
        Matrix out = ldlt_.solve(rhs);
        if (correction_.cols()) {
            const Matrix weights = correctionSigns_.asDiagonal() * (correction_.transpose() * rhs);
            out.noalias() -= correction_ * weights;
        }
        return out;
    }

private:
    const Matrix& columns_;
    const Vector& signs_;
    Matrix correction_;
    Vector correctionSigns_;
    Eigen::SimplicialLDLT<SparseMatrix, Eigen::Lower> ldlt_;
    bool analyzed_ = false;
    Eigen::Index patternNonZeros_ = -1;
    int negativeCount_ = -1;
};

class GeneralizedSolveMonitor {
public:
    GeneralizedSolveMonitor(const SpectraGeneralizedProgressCallback& callback, int targetCount)
        : callback_(callback) {
        progress_.targetCount = targetCount;
    }

    void report(const QString& stage, double shift, int factorizations, int convergedCount) {
        progress_.stage = stage;
        progress_.shift = shift;
        progress_.factorizations = factorizations;
        progress_.convergedCount = convergedCount;
        notify();
    }

    void tick() {
        ++operatorApplications_;
        if (!callback_) {
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now - lastReport_ < std::chrono::milliseconds(200)) {
            return;
        }
        notify();
    }

    int operatorApplications() const { return operatorApplications_; }

private:
    void notify() {
        if (!callback_) {
            return;
        }
        lastReport_ = std::chrono::steady_clock::now();
        progress_.operatorApplications = operatorApplications_;
        if (callback_(progress_)) {
            throw GeneralizedSolveStopped{};
        }
    }

    const SpectraGeneralizedProgressCallback& callback_;
    SpectraGeneralizedEigenProgress progress_;
    std::chrono::steady_clock::time_point lastReport_{};
    int operatorApplications_ = 0;
};

// Spectra 的 ShiftInvert 模式先算 x' = M x 再调用本算子，本算子返回
// (K − σM)⁻¹ x' − Σ φ_i (φ_iᵀ x') / (λ_i − σ)：后一项把已收敛振型的变换特征值
// 1/(λ_i − σ) 收缩为 0（M-内积下的 Wielandt 收缩），使 Lanczos 转向尚未找到的振型。
class DeflatedShiftInvertOp {
public:
    using Scalar = double;

    DeflatedShiftInvertOp(const ShiftedLdlt& factor,
                          int size,
                          const Matrix& deflationVectors,
                          const Vector& deflationScales,
                          GeneralizedSolveMonitor& monitor)
        : factor_(factor),
          size_(size),
          deflationVectors_(deflationVectors),
          deflationScales_(deflationScales),
          monitor_(monitor) {}

    Eigen::Index rows() const { return size_; }
    Eigen::Index cols() const { return size_; }

    // 分解已按 σ 完成，Spectra 构造时的 set_shift 调用无需再做事。
    void set_shift(const Scalar&) {}

    void perform_op(const Scalar* xIn, Scalar* yOut) const {
        const Eigen::Map<const Vector> x(xIn, size_);
        Eigen::Map<Vector> y(yOut, size_);
        factor_.solve(x, y);
        if (deflationVectors_.cols() > 0) {
            const Vector coefficients =
                (deflationVectors_.transpose() * x).cwiseProduct(deflationScales_);
            y.noalias() -= deflationVectors_ * coefficients;
        }
        monitor_.tick();
    }

private:
    const ShiftedLdlt& factor_;
    int size_ = 0;
    const Matrix& deflationVectors_;
    const Vector& deflationScales_;
    GeneralizedSolveMonitor& monitor_;
};

double medianDiagonalRatio(const SparseMatrix& stiffness, const SparseMatrix& mass,
                           const Matrix& columns, const Vector& signs) {
    Vector stiffnessDiagonal = stiffness.diagonal();
    for (Eigen::Index i = 0; i < signs.size(); ++i) {
        stiffnessDiagonal.array() += signs(i) * columns.col(i).array().square();
    }
    const Vector massDiagonal = mass.diagonal();
    std::vector<double> ratios;
    ratios.reserve(static_cast<std::size_t>(stiffnessDiagonal.size()));
    for (int idx = 0; idx < stiffnessDiagonal.size() && idx < massDiagonal.size(); ++idx) {
        const double ratio = stiffnessDiagonal(idx) / massDiagonal(idx);
        if (stiffnessDiagonal(idx) > 0.0 && massDiagonal(idx) > 0.0 && std::isfinite(ratio)) {
            ratios.push_back(ratio);
        }
    }
    if (ratios.empty()) {
        return 1.0;
    }
    const auto middle = ratios.begin() + static_cast<std::ptrdiff_t>(ratios.size() / 2);
    std::nth_element(ratios.begin(), middle, ratios.end());
    return *middle;
}

// 已找到的特征对（M-归一、彼此 M-正交），按特征值升序保存。
struct GeneralizedEigenpairSet {
    std::vector<double> values;
    std::vector<Vector> vectors;

    int countBelow(double threshold) const {
        return static_cast<int>(std::count_if(values.begin(), values.end(),
                                              [threshold](double value) { return value < threshold; }));
    }

    Matrix vectorMatrix(int rows) const {
        Matrix result(rows, static_cast<int>(vectors.size()));
        for (int col = 0; col < static_cast<int>(vectors.size()); ++col) {
            result.col(col) = vectors[static_cast<std::size_t>(col)];
        }
        return result;
    }

    // 新向量先对已有振型做 M-正交化；与已有振型重合（收缩不彻底时的重复解）则丢弃。
    void add(const SparseMatrix& mass, double value, Vector vector) {
        Vector massVector = mass * vector;
        const double originalNorm = std::sqrt(std::max(0.0, vector.dot(massVector)));
        for (int pass = 0; pass < 2; ++pass) {
            for (const Vector& existing : vectors) {
                const double overlap = existing.dot(massVector);
                if (pass == 0 && std::abs(overlap) > kDuplicateOverlap * originalNorm) {
                    return;
                }
                vector -= overlap * existing;
            }
            massVector = mass * vector;
        }
        const double norm = std::sqrt(std::max(0.0, vector.dot(massVector)));
        if (!(norm > 0.0) || !std::isfinite(norm)) {
            return;
        }
        const auto position =
            std::upper_bound(values.begin(), values.end(), value) - values.begin();
        values.insert(values.begin() + position, value);
        vectors.insert(vectors.begin() + position, vector / norm);
    }
};

struct LanczosPassOutcome {
    int iterations = 0;
    int converged = 0;
};

int generalizedSubspaceDimension(int n, int nev, int requested) {
    if (requested > nev && requested <= n) {
        return requested;
    }
    return std::min(n, std::max(2 * nev + 1, nev + 30));
}

LanczosPassOutcome runShiftInvertLanczos(const ShiftedLdlt& factor,
                                         const SparseMatrix& mass,
                                         double sigma,
                                         int requestedCount,
                                         int requestedSubspace,
                                         int maxIterations,
                                         double tolerance,
                                         GeneralizedSolveMonitor& monitor,
                                         GeneralizedEigenpairSet* found) {
    LanczosPassOutcome outcome;
    const int n = static_cast<int>(mass.rows());
    const int deflated = static_cast<int>(found->values.size());
    const int nev = std::min(requestedCount, n - deflated - 1);
    if (nev <= 0) {
        return outcome;
    }
    const int ncv = generalizedSubspaceDimension(n - deflated, nev, requestedSubspace);
    if (ncv <= nev) {
        return outcome;
    }

    const Matrix deflationVectors = found->vectorMatrix(n);
    Vector deflationScales(deflated);
    for (int idx = 0; idx < deflated; ++idx) {
        deflationScales(idx) = 1.0 / (found->values[static_cast<std::size_t>(idx)] - sigma);
    }

    DeflatedShiftInvertOp op(factor, n, deflationVectors, deflationScales, monitor);
    Spectra::SparseSymMatProd<double> massOp(mass);
    Spectra::SymGEigsShiftSolver<DeflatedShiftInvertOp,
                                 Spectra::SparseSymMatProd<double>,
                                 Spectra::GEigsMode::ShiftInvert>
        eigs(op, massOp, nev, ncv, sigma);
    eigs.init();
    eigs.compute(Spectra::SortRule::LargestMagn,
                 maxIterations,
                 tolerance,
                 Spectra::SortRule::SmallestAlge);
    outcome.iterations = static_cast<int>(eigs.num_iterations());

    const Vector values = eigs.eigenvalues();
    if (values.size() <= 0) {
        return outcome;
    }
    const Matrix vectors = eigs.eigenvectors(values.size());
    for (int idx = 0; idx < values.size() && idx < vectors.cols(); ++idx) {
        if (!std::isfinite(values(idx)) || !vectors.col(idx).allFinite()) {
            continue;
        }
        const std::size_t before = found->values.size();
        found->add(mass, values(idx), vectors.col(idx));
        if (found->values.size() > before) {
            ++outcome.converged;
        }
    }
    return outcome;
}

} // namespace

namespace gt::math {

SpectraEigenResult solveSmallestEigenpairsSpectra(const SparseMatrix& matrix,
                                                  const SpectraEigenOptions& options) {
    SpectraEigenResult result;
    const int n = static_cast<int>(matrix.rows());
    if (n <= 1 || matrix.cols() != matrix.rows()) {
        result.status = QStringLiteral("invalid_matrix");
        return result;
    }

    const int targetCount = std::clamp(options.eigenvalueCount, 1, n - 1);
    const int subspaceDimension = autoSubspaceDimension(n,
                                                        targetCount,
                                                        options.subspaceDimension);
    if (subspaceDimension <= targetCount || subspaceDimension > n) {
        result.status = QStringLiteral("invalid_subspace");
        return result;
    }

    const int maxIterations = std::max(1, options.maxIterations);
    const double tolerance = options.residualTolerance > 0.0
                                 ? options.residualTolerance
                                 : 1.0e-8;

    try {
        SparseMatrix symmetricMatrix = matrix;
        symmetricMatrix.makeCompressed();

        const double shift = lowerGershgorinBound(symmetricMatrix);
        EigenSymmetricShiftSolve op(symmetricMatrix);
        Spectra::SymEigsShiftSolver<EigenSymmetricShiftSolve> eigs(op,
                                                                   targetCount,
                                                                   subspaceDimension,
                                                                   shift);
        eigs.init();
        const int nconv = static_cast<int>(
            eigs.compute(Spectra::SortRule::LargestAlge,
                         maxIterations,
                         tolerance,
                         Spectra::SortRule::SmallestAlge));

        result.iterations = static_cast<int>(eigs.num_iterations());
        result.convergedCount = std::max(0, nconv);
        if (result.convergedCount > 0) {
            result.eigenvalues = eigs.eigenvalues();
            result.eigenvectors = eigs.eigenvectors(result.eigenvalues.size());
            sortEigenpairs(&result.eigenvalues, &result.eigenvectors);
            result.residualNorms = residualNormsFor(symmetricMatrix,
                                                    result.eigenvalues,
                                                    result.eigenvectors);
            result.convergedCount = countResidualsBelow(result.residualNorms, tolerance);
        }

        result.converged = eigs.info() == Spectra::CompInfo::Successful
                           && result.eigenvalues.size() >= targetCount
                           && result.convergedCount >= targetCount;
        result.status = result.converged ? QStringLiteral("converged")
                                         : QStringLiteral("not_converged");
    } catch (const std::exception& e) {
        result.status = QStringLiteral("exception: %1").arg(gt::util::decodeExceptionText(e.what()));
    } catch (...) {
        result.status = QStringLiteral("unknown_exception");
    }

    return result;
}

SpectraGeneralizedEigenResult solveSmallestGeneralizedEigenpairsSpectra(
    const SparseMatrix& stiffness,
    const SparseMatrix& mass,
    const SpectraGeneralizedEigenOptions& options,
    const SpectraGeneralizedProgressCallback& progressCallback,
    const Matrix& columns,
    const Vector& signs) {
    SpectraGeneralizedEigenResult result;
    const int n = static_cast<int>(stiffness.rows());
    if (n <= 2 || stiffness.cols() != n || mass.rows() != n || mass.cols() != n) {
        result.status = QStringLiteral("invalid_matrix");
        return result;
    }
    if (columns.cols() != signs.size() || (columns.cols() && columns.rows() != n)
        || !columns.allFinite() || !signs.allFinite()
        || ((signs.array() != 0.0) && (signs.array().abs() != 1.0)).any()) {
        result.status = QStringLiteral("invalid_low_rank_update");
        return result;
    }
    // 零系数列不参与运算，保证 Woodbury 中 S 可逆。
    const Eigen::Index active = (signs.array() != 0.0).count();
    if (active < signs.size()) {
        Matrix u(n, active);
        Vector s(active);
        Eigen::Index j = 0;
        for (Eigen::Index i = 0; i < signs.size(); ++i) {
            if (signs(i) != 0.0) {
                u.col(j) = columns.col(i);
                s(j++) = signs(i);
            }
        }
        return solveSmallestGeneralizedEigenpairsSpectra(stiffness, mass, options, progressCallback, u, s);
    }
    const int targetCount = std::clamp(options.eigenvalueCount, 1, n - 2);
    const int maxIterations = std::max(1, options.maxIterations);
    // Spectra 在变换谱上按 tol·|ν| 判收敛，换回原问题残差约为 tol·‖K − σM‖，故内部收紧到
    // kMaxLanczosTolerance（仍高于其可达下限 eps^(2/3)）。
    const double tolerance =
        std::min(options.tolerance > 0.0 ? options.tolerance : 1.0e-8, kMaxLanczosTolerance);
    GeneralizedSolveMonitor monitor(progressCallback, targetCount);

    try {
        // 1) 选移位：从谱底附近的负移位起步，惯性数 > 0（σ 下方还有特征值）或
        //    分解奇异时继续下移，直到 K − σM 正定。
        const double scale = medianDiagonalRatio(stiffness, mass, columns, signs);
        double sigma = -kInitialShiftRatio * scale;
        ShiftedLdlt factor(columns, signs);
        bool shiftAccepted = false;
        for (int attempt = 0; attempt < kMaxShiftAttempts; ++attempt) {
            monitor.report(QStringLiteral("factorize"), sigma, result.factorizations, 0);
            ++result.factorizations;
            result.shift = sigma;
            const bool factored = factor.factorize(stiffness, mass, sigma);
            if (factored && factor.negativeCount() == 0) {
                shiftAccepted = true;
                break;
            }
            sigma *= factored ? kShiftDescentFactor : 4.0;
        }
        if (!shiftAccepted) {
            result.status = QStringLiteral("shift_not_found");
            return result;
        }

        // 2) 移位求逆 Lanczos；σ 在全部特征值下方，故“离 σ 最近”即代数最小。
        GeneralizedEigenpairSet found;
        monitor.report(QStringLiteral("lanczos"), sigma, result.factorizations, 0);
        LanczosPassOutcome pass = runShiftInvertLanczos(factor, mass, sigma, targetCount,
                                                        options.subspaceDimension, maxIterations,
                                                        tolerance, monitor, &found);
        result.iterations += pass.iterations;

        // 3) 未收敛够数时收缩已得振型补算；随后用 Sturm 计数核对 λ_k 以下没有漏根。
        ShiftedLdlt sturmFactor(columns, signs);
        double sturmShift = std::numeric_limits<double>::quiet_NaN();
        for (int round = 0; round < kMaxDeflationRounds; ++round) {
            const int foundCount = static_cast<int>(found.values.size());
            int missing = 0;
            if (foundCount < targetCount) {
                missing = targetCount - foundCount;
            } else if (options.verifyWithSturmSequence) {
                if (!std::isfinite(sturmShift)) {
                    const double lambdaK = found.values[static_cast<std::size_t>(targetCount - 1)];
                    const double gap = kSturmRelativeGap * (lambdaK - sigma);
                    for (int attempt = 0; attempt < 4; ++attempt) {
                        const double candidate = lambdaK + gap * static_cast<double>(1 << attempt);
                        monitor.report(QStringLiteral("sturm_check"), candidate, result.factorizations, foundCount);
                        ++result.factorizations;
                        if (sturmFactor.factorize(stiffness, mass, candidate)) {
                            sturmShift = candidate;
                            result.sturmCount = sturmFactor.negativeCount();
                            break;
                        }
                    }
                    if (!std::isfinite(sturmShift)) {
                        break;
                    }
                }
                missing = std::max(0, result.sturmCount - found.countBelow(sturmShift));
                result.sturmCheckPassed = missing == 0;
            }
            if (missing <= 0) {
                break;
            }
            monitor.report(QStringLiteral("deflation"), sigma, result.factorizations, foundCount);
            pass = runShiftInvertLanczos(factor, mass, sigma, missing, 0, maxIterations,
                                         tolerance, monitor, &found);
            result.iterations += pass.iterations;
            if (pass.converged <= 0) {
                break;
            }
        }

        // 4) 振型精修：Spectra 在变换谱 ν = 1/(λ−σ) 上判收敛，ν 最小的高阶振型换回原问题后
        //    残差会被 ‖K‖ 放大；近重根分属不同 Lanczos 轮次时 Ritz 向量也可能互相混杂。
        //    以 [Φ, (K−σM)⁻¹MΦ] 做一步块逆迭代 + Rayleigh–Ritz，只多 k 次回代即可统一精度。
        Vector values;
        Matrix vectors;
        const int foundCount = static_cast<int>(found.values.size());
        if (foundCount > 0) {
            monitor.report(QStringLiteral("refine"), sigma, result.factorizations, foundCount);
            const Matrix basis = found.vectorMatrix(n);
            const Matrix massBasis = mass * basis;
            Matrix correction = factor.solve(massBasis);
            for (int pass = 0; pass < 2; ++pass) {
                correction -= basis * (massBasis.transpose() * correction);
            }
            // 修正块按 Gram 阵特征分解做 M-正交归一，丢弃与 Φ 几乎线性相关的方向。
            Matrix gram = correction.transpose() * (mass * correction);
            gram = 0.5 * (gram + gram.transpose());
            Eigen::SelfAdjointEigenSolver<Matrix> gramEigen(gram);
            Matrix extra = Matrix::Zero(n, 0);
            if (gramEigen.info() == Eigen::Success && gramEigen.eigenvalues().allFinite()) {
                const Vector gramValues = gramEigen.eigenvalues();
                const double gramMax = gramValues.size() > 0 ? gramValues.maxCoeff() : 0.0;
                std::vector<int> kept;
                for (int idx = 0; idx < gramValues.size(); ++idx) {
                    if (gramMax > 0.0 && gramValues(idx) > 1.0e-14 * gramMax) {
                        kept.push_back(idx);
                    }
                }
                extra.resize(n, static_cast<int>(kept.size()));
                for (int col = 0; col < static_cast<int>(kept.size()); ++col) {
                    const int idx = kept[static_cast<std::size_t>(col)];
                    extra.col(col) = correction * gramEigen.eigenvectors().col(idx) / std::sqrt(gramValues(idx));
                }
            }
            Matrix subspace(n, foundCount + static_cast<int>(extra.cols()));
            subspace.leftCols(foundCount) = basis;
            subspace.rightCols(extra.cols()) = extra;
            Matrix reducedStiffness = subspace.transpose() * (stiffness * subspace);
            if (columns.cols()) {
                const Matrix projected = columns.transpose() * subspace;
                reducedStiffness.noalias() += projected.transpose() * (signs.asDiagonal() * projected);
            }
            Matrix reducedMass = subspace.transpose() * (mass * subspace);
            reducedStiffness = 0.5 * (reducedStiffness + reducedStiffness.transpose());
            reducedMass = 0.5 * (reducedMass + reducedMass.transpose());
            Eigen::GeneralizedSelfAdjointEigenSolver<Matrix> rayleighRitz(reducedStiffness, reducedMass);
            if (rayleighRitz.info() == Eigen::Success && rayleighRitz.eigenvalues().allFinite()) {
                values = rayleighRitz.eigenvalues();
                vectors = subspace * rayleighRitz.eigenvectors();
            } else {
                values = Eigen::Map<const Vector>(found.values.data(), foundCount);
                vectors = basis;
            }
        }

        const int keptCount = std::min(targetCount, static_cast<int>(values.size()));
        result.eigenvalues = values.head(keptCount);
        result.eigenvectors = vectors.leftCols(keptCount);
        result.residualNorms = Vector(keptCount);
        for (int idx = 0; idx < keptCount; ++idx) {
            const Vector phi = result.eigenvectors.col(idx);
            Vector residual = stiffness * phi - result.eigenvalues(idx) * (mass * phi);
            if (columns.cols()) {
                const Vector weights = signs.cwiseProduct(columns.transpose() * phi);
                residual.noalias() += columns * weights;
            }
            result.residualNorms(idx) = residual.norm();
        }
        result.convergedCount = keptCount;
        result.operatorApplications = monitor.operatorApplications();
        result.converged = keptCount >= targetCount
                           && (!options.verifyWithSturmSequence || result.sturmCheckPassed);
        result.status = result.converged ? QStringLiteral("converged")
                                         : (keptCount >= targetCount ? QStringLiteral("sturm_mismatch")
                                                                     : QStringLiteral("not_converged"));
    } catch (const GeneralizedSolveStopped&) {
        result.operatorApplications = monitor.operatorApplications();
        result.converged = false;
        result.status = QStringLiteral("stopped");
    } catch (const std::exception& e) {
        result.status = QStringLiteral("exception: %1").arg(gt::util::decodeExceptionText(e.what()));
    } catch (...) {
        result.status = QStringLiteral("unknown_exception");
    }
    return result;
}

} // namespace gt::math
