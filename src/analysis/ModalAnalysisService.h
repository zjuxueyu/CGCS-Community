#pragma once

#include <functional>
#include <vector>

#include <QString>

#include "analysis/FormFindingTypes.h"
#include "analysis/ModalMassMatrixBuilder.h"
#include "math/LinearAlgebra.h"

namespace gt::analysis {

struct ModalAnalysisProgress {
    QString stageKey;
    QString message;
    int step = 0;
    int totalSteps = 0;
    double progress = 0.0;
};

using ModalProgressCallback = std::function<bool(const ModalAnalysisProgress&)>;

// eigenSolver 取值：
//   "auto"   投影自由度不超过 kModalAutoDenseDofLimit 时用稠密广义特征分解（全谱、最稳），
//            否则用稀疏移位求逆 Lanczos 只求所需的前几阶；
//   "sparse" 总是稀疏 Lanczos（阶数接近自由度数时自动退回稠密）；
//   "dense"  稠密广义特征分解；投影自由度超过 kModalDenseDofHardLimit 时内存/耗时不可承受，
//            自动改用稀疏 Lanczos 并给出警告。
inline constexpr int kModalAutoDenseDofLimit = 1500;
inline constexpr int kModalDenseDofHardLimit = 4000;

struct ModalAnalysisOptions {
    int modeCount = 10;
    QString massModel = QStringLiteral("consistent");
    QString eigenSolver = QStringLiteral("auto");
    double eigenvalueTolerance = 1.0e-8;
    int maxEigenIterations = 300;
    bool forceZeroLagrangeMultipliers = false;
    ModalProgressCallback progressCallback;
};

// 质量/刚度/约束零空间矩阵以稀疏形式保存：数万自由度时稠密存储即达数十 GB。
struct ModalAnalysisResult {
    gt::math::Matrix nodeTable;
    gt::math::SparseMatrix massMatrix;
    gt::math::SparseMatrix projectedMassMatrix;
    // Kp = B + U diag(s) U^T. Keep the local tangent B sparse even for a
    // closed chamber spanning every node. Without a split, B alone is Kp.
    gt::math::SparseMatrix projectedStiffnessMatrix;
    gt::math::Matrix projectedStiffnessColumns;
    gt::math::Vector projectedStiffnessSigns;
    gt::math::Vector applyProjectedStiffness(const gt::math::Vector& x) const;
    gt::math::Matrix denseProjectedStiffness() const;
    gt::math::SparseMatrix constraintSpace;
    gt::math::Vector equilibriumState;
    gt::math::Vector omegaSquared;
    gt::math::Vector omegaRadPerSec;
    gt::math::Vector frequencyHz;
    gt::math::Vector periodSec;
    gt::math::Vector modalResidualNorms;
    gt::math::Matrix modeVectorsReduced;
    gt::math::Matrix modeVectors;
    std::vector<gt::math::Matrix> deformedNodeTables;
    std::vector<QString> warnings;
    QString massModelUsed = QStringLiteral("consistent");
    QString eigenSolverUsed = QStringLiteral("dense");
    bool converged = false;
    int modeCount = 0;
    int dofNumber = 0;
    int constraintNumber = 0;
    int unknownNumber = 0;
    int projectedDofNumber = 0;
    // 稀疏 Lanczos 诊断：移位、分解次数、重启迭代次数、Sturm 计数（-1 表示未做）。
    double eigenShift = 0.0;
    int eigenFactorizations = 0;
    int eigenIterations = 0;
    int eigenSturmCount = -1;
};

class ModalAnalysisService {
public:
    static ModalAnalysisResult analyze(const SolverTables& inputTables,
                                       const gt::math::Vector& equilibriumState,
                                       const ModalAnalysisOptions& options = ModalAnalysisOptions());
};

} // namespace gt::analysis
