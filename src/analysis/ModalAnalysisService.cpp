#include "analysis/ModalAnalysisService.h"

#include "util/ExceptionText.h"

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "math/ConstraintNullspace.h"
#include "math/SpectraEigenSolver.h"

#include <QStringList>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>

namespace {

using gt::analysis::CasadiEquilibriumSystem;
using gt::analysis::ModalAnalysisOptions;
using gt::analysis::ModalAnalysisProgress;
using gt::analysis::ModalAnalysisResult;
using gt::analysis::SolverTables;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;
using gt::math::Vector3;

// 约束零空间的秩判定阈值（绝对奇异值），与原稠密 SVD 实现一致。
constexpr double kConstraintRankTolerance = 1.0e-6;

Vector solveLeastSquares(const Matrix& A, const Vector& b) {
    if (A.rows() <= 0 || A.cols() <= 0) {
        return Vector::Zero(0);
    }
    Eigen::JacobiSVD<Matrix> svd(A, Eigen::ComputeThinU | Eigen::ComputeThinV);
    if (svd.singularValues().size() <= 0) {
        return Vector::Zero(A.cols());
    }
    const double maxSingular = svd.singularValues().maxCoeff();
    const double tol = std::max(A.rows(), A.cols()) * std::numeric_limits<double>::epsilon() * maxSingular;
    Vector invValues = Vector::Zero(svd.singularValues().size());
    for (int idx = 0; idx < svd.singularValues().size(); ++idx) {
        if (svd.singularValues()(idx) > tol) {
            invValues(idx) = 1.0 / svd.singularValues()(idx);
        }
    }
    return svd.matrixV() * invValues.asDiagonal() * svd.matrixU().transpose() * b;
}

SparseMatrix sparseConstraintRows(const SparseMatrix& jacobian, int dofNumber, int constraintNumber) {
    if (dofNumber <= 0 || constraintNumber <= 0
        || jacobian.rows() < dofNumber + constraintNumber || jacobian.cols() < dofNumber) {
        return SparseMatrix(std::max(0, constraintNumber), std::max(0, dofNumber));
    }
    SparseMatrix block = jacobian.block(dofNumber, 0, constraintNumber, dofNumber);
    block.makeCompressed();
    return block;
}

Vector recoverLagrangeMultipliers(const CasadiEquilibriumSystem& system, const Vector& q) {
    if (system.constraintNumber <= 0) {
        return Vector::Zero(0);
    }
    Vector state = Vector::Zero(system.unknownNumber);
    state.head(system.dofNumber) = q;
    const Vector residual = system.residualFunction(state);
    if (residual.size() < system.dofNumber) {
        return Vector::Zero(system.constraintNumber);
    }
    if (system.sparseJacobianFunction) {
        const SparseMatrix sparseJacobian = system.sparseJacobianFunction(state);
        if (sparseJacobian.rows() >= system.dofNumber + system.constraintNumber
            && sparseJacobian.cols() >= system.dofNumber) {
            return gt::math::constraintTransposeMinimumNormSolve(
                sparseConstraintRows(sparseJacobian, system.dofNumber, system.constraintNumber),
                -residual.head(system.dofNumber));
        }
    }
    const Matrix jacobian = system.jacobianFunction(state);
    if (jacobian.rows() < system.dofNumber + system.constraintNumber
        || jacobian.cols() < system.dofNumber) {
        return Vector::Zero(system.constraintNumber);
    }
    const Matrix Jc = jacobian.block(system.dofNumber, 0, system.constraintNumber, system.dofNumber);
    return solveLeastSquares(Jc.transpose(), -residual.head(system.dofNumber));
}

Vector buildConsistentState(const CasadiEquilibriumSystem& system,
                            const Vector& inputState,
                            const ModalAnalysisOptions& options) {
    Vector state = inputState;
    if (state.size() <= 0) {
        state = system.initialGuess;
    }
    if (state.size() < system.dofNumber) {
        throw std::runtime_error("Modal analysis state vector is smaller than the DOF count.");
    }
    if (state.size() < system.unknownNumber) {
        Vector padded = Vector::Zero(system.unknownNumber);
        padded.head(state.size()) = state;
        state = padded;
    } else if (state.size() > system.unknownNumber) {
        state = state.head(system.unknownNumber);
    }

    if (system.constraintNumber > 0) {
        if (options.forceZeroLagrangeMultipliers) {
            state.tail(system.constraintNumber).setZero();
        } else {
            bool hasLambda = inputState.size() >= system.unknownNumber;
            if (hasLambda) {
                for (int idx = 0; idx < system.constraintNumber; ++idx) {
                    if (!std::isfinite(state(system.dofNumber + idx))) {
                        hasLambda = false;
                        break;
                    }
                }
            }
            if (!hasLambda) {
                state.tail(system.constraintNumber) =
                    recoverLagrangeMultipliers(system, state.head(system.dofNumber));
            }
        }
    }
    return state;
}

SparseMatrix computeConstraintSpace(const SparseMatrix& constraintMatrix, int dofNumber) {
    if (dofNumber <= 0) {
        return SparseMatrix(0, 0);
    }
    if (constraintMatrix.rows() <= 0) {
        SparseMatrix identity(dofNumber, dofNumber);
        identity.setIdentity();
        return identity;
    }
    if (constraintMatrix.cols() != dofNumber) {
        return SparseMatrix(dofNumber, 0);
    }
    return gt::math::constraintNullspaceBasis(constraintMatrix, kConstraintRankTolerance);
}

SparseMatrix symmetrized(const SparseMatrix& matrix) {
    SparseMatrix result = 0.5 * (matrix + SparseMatrix(matrix.transpose()));
    result.makeCompressed();
    return result;
}

SparseMatrix symmetrizedSparseDofBlock(const SparseMatrix& jacobian, int dofNumber) {
    if (dofNumber <= 0 || jacobian.rows() < dofNumber || jacobian.cols() < dofNumber) {
        return SparseMatrix(0, 0);
    }
    return symmetrized(jacobian.block(0, 0, dofNumber, dofNumber));
}

SparseMatrix symmetrizedDenseDofBlock(const Matrix& jacobian, int dofNumber) {
    if (dofNumber <= 0 || jacobian.rows() < dofNumber || jacobian.cols() < dofNumber) {
        return SparseMatrix(0, 0);
    }
    return symmetrized(Matrix(jacobian.block(0, 0, dofNumber, dofNumber)).sparseView());
}

// Tᵀ A T：T 为约束零空间的正交基（稀疏，多为单位列），乘积保持稀疏。
SparseMatrix projectOntoConstraintSpace(const SparseMatrix& matrix, const SparseMatrix& basis) {
    const SparseMatrix basisTranspose = basis.transpose();
    return symmetrized(basisTranspose * (matrix * basis));
}

// 投影质量阵非正定时定位原因：未被约束消去、且对角质量为零的自由度（最常见是密度为 0 的
// 梁单元留下的梁节点转动自由度）。返回空串表示不是这种情形。
QString describeMasslessDofs(const SolverTables& tables,
                             const SparseMatrix& mass,
                             const SparseMatrix& constraintSpace) {
    const int dofNumber = static_cast<int>(mass.rows());
    if (dofNumber <= 0 || constraintSpace.rows() != dofNumber) {
        return QString();
    }
    const Vector diagonal = mass.diagonal();
    const double maxDiagonal = diagonal.cwiseAbs().maxCoeff();
    std::vector<char> free(static_cast<std::size_t>(dofNumber), 0);
    for (int col = 0; col < constraintSpace.outerSize(); ++col) {
        for (SparseMatrix::InnerIterator it(constraintSpace, col); it; ++it) {
            if (it.value() != 0.0) {
                free[static_cast<std::size_t>(it.row())] = 1;
            }
        }
    }
    int translational = 0;
    int rotational = 0;
    QStringList nodes;
    for (const auto& record : tables.bodyRecords) {
        const int width = record.solverType == 3 || record.solverType == 6 ? 6
                          : record.solverType == 2                          ? 5
                          : record.solverType == 4                          ? 3
                                                                            : 0;
        bool recordListed = false;
        for (int offset = 0; offset < width && record.baseIndex >= 0; ++offset) {
            const int dof = record.baseIndex + offset;
            if (dof >= dofNumber || free[static_cast<std::size_t>(dof)] == 0
                || diagonal(dof) > 1.0e-12 * maxDiagonal) {
                continue;
            }
            (offset >= 3 ? rotational : translational) += 1;
            if (!recordListed && nodes.size() < 6) {
                nodes.push_back(record.name.isEmpty() ? QString::number(record.nodeId) : record.name);
                recordListed = true;
            }
        }
    }
    if (translational + rotational <= 0) {
        return QString();
    }
    return QStringLiteral("模态质量矩阵奇异：%1 个未约束自由度的质量为零（平动 %2 个、转动 %3 个，涉及节点：%4%5）。"
                          "常见原因是膜、索、梁等单元的密度为 0（梁密度为 0 时梁节点转动自由度无质量），"
                          "或节点未连接任何有质量的单元；请为相关构件设置密度或附加节点质量后重试。")
        .arg(translational + rotational)
        .arg(translational)
        .arg(rotational)
        .arg(nodes.join(QStringLiteral("、")))
        .arg(nodes.size() >= 6 ? QStringLiteral(" 等") : QString());
}

[[noreturn]] void throwMassNotPositiveDefinite(const SolverTables& tables,
                                               const SparseMatrix& mass,
                                               const SparseMatrix& constraintSpace) {
    const QString detail = describeMasslessDofs(tables, mass, constraintSpace);
    if (!detail.isEmpty()) {
        throw std::runtime_error(detail.toStdString());
    }
    throw std::runtime_error("Modal projected mass matrix is not positive definite.");
}

QString sparseEigenStageLabel(const QString& stage) {
    if (stage == QStringLiteral("factorize")) {
        return QStringLiteral("移位 LDLᵀ 分解");
    }
    if (stage == QStringLiteral("lanczos")) {
        return QStringLiteral("Lanczos 迭代");
    }
    if (stage == QStringLiteral("sturm_check")) {
        return QStringLiteral("Sturm 序列校核");
    }
    if (stage == QStringLiteral("deflation")) {
        return QStringLiteral("重频补算");
    }
    if (stage == QStringLiteral("refine")) {
        return QStringLiteral("振型精修");
    }
    return stage;
}

QString normalizedEigenSolverKey(const QString& value) {
    const QString key = value.trimmed().toLower();
    if (key == QStringLiteral("dense")) {
        return key;
    }
    if (key == QStringLiteral("sparse")
        || key == QStringLiteral("spectra")
        || key == QStringLiteral("lanczos")) {
        return QStringLiteral("sparse");
    }
    return QStringLiteral("auto");
}

std::vector<Matrix> buildDeformedNodeTables(const SolverTables& tables,
                                            const CasadiEquilibriumSystem& system,
                                            const Vector& q,
                                            const Matrix& fullModeVectors) {
    std::vector<Matrix> tablesOut;
    if (!system.coordinateFunction || fullModeVectors.cols() <= 0) {
        return tablesOut;
    }
    const Matrix baseCoords = system.coordinateFunction(q);
    if (baseCoords.rows() <= 0 || baseCoords.cols() != 3) {
        return tablesOut;
    }
    Vector3 minCoord(baseCoords(0, 0), baseCoords(0, 1), baseCoords(0, 2));
    Vector3 maxCoord = minCoord;
    for (int row = 1; row < baseCoords.rows(); ++row) {
        minCoord = minCoord.cwiseMin(Vector3(baseCoords(row, 0), baseCoords(row, 1), baseCoords(row, 2)));
        maxCoord = maxCoord.cwiseMax(Vector3(baseCoords(row, 0), baseCoords(row, 1), baseCoords(row, 2)));
    }
    const double refLength = std::max(1.0, (maxCoord - minCoord).norm());
    constexpr double fdStep = 1.0e-6;
    const double targetAmplitude = 0.04 * refLength;
    for (int modeIdx = 0; modeIdx < fullModeVectors.cols(); ++modeIdx) {
        Vector dq = fullModeVectors.col(modeIdx);
        const double dqNorm = dq.norm();
        Matrix deformedTable = tables.nodeTable;
        if (dqNorm <= 1.0e-12) {
            deformedTable.block(0, 1, baseCoords.rows(), 3) = baseCoords;
            tablesOut.push_back(deformedTable);
            continue;
        }
        dq /= dqNorm;
        const Matrix perturbedCoords = system.coordinateFunction(q + fdStep * dq);
        Matrix dispField = (perturbedCoords - baseCoords) / fdStep;
        double maxDisp = 0.0;
        for (int row = 0; row < dispField.rows(); ++row) {
            maxDisp = std::max(maxDisp, dispField.row(row).norm());
        }
        if (maxDisp > 1.0e-12) {
            dispField *= targetAmplitude / maxDisp;
        } else {
            dispField.setZero();
        }
        deformedTable.block(0, 1, baseCoords.rows(), 3) = baseCoords + dispField;
        tablesOut.push_back(deformedTable);
    }
    return tablesOut;
}

void reportProgress(const ModalAnalysisOptions& options,
                    const QString& key,
                    const QString& message,
                    int step,
                    int total) {
    if (!options.progressCallback) {
        return;
    }
    ModalAnalysisProgress progress;
    progress.stageKey = key;
    progress.message = message;
    progress.step = std::clamp(step, 0, total);
    progress.totalSteps = total;
    progress.progress = total > 0 ? static_cast<double>(progress.step) / static_cast<double>(total) : 0.0;
    if (options.progressCallback(progress)) {
        throw std::runtime_error("Modal analysis stopped by user.");
    }
}

struct ModalDenseEigenResult {
    bool ok = false;
    QString errorMessage;
    Vector eigenvalues;
    Matrix eigenvectors;
};

ModalDenseEigenResult solveModalDenseEigenInBackground(const Matrix& stiffnessMatrix,
                                                       const Matrix& massMatrix,
                                                       const ModalAnalysisOptions& options,
                                                       int step,
                                                       int totalSteps) {
    auto future = std::async(std::launch::async,
                             [stiffness = Matrix(stiffnessMatrix),
                              mass = Matrix(massMatrix)]() mutable {
                                 ModalDenseEigenResult result;
                                 try {
                                     Eigen::GeneralizedSelfAdjointEigenSolver<Matrix> eig(stiffness, mass);
                                     if (eig.info() != Eigen::Success) {
                                         result.errorMessage =
                                             QStringLiteral("Modal generalized eigenvalue solve failed. Check mass density and constraints.");
                                         return result;
                                     }
                                     result.eigenvalues = eig.eigenvalues();
                                     result.eigenvectors = eig.eigenvectors();
                                     result.ok = true;
                                 } catch (const std::exception& ex) {
                                     result.errorMessage = gt::util::decodeExceptionText(ex.what());
                                 } catch (...) {
                                     result.errorMessage =
                                         QStringLiteral("Unknown modal generalized eigenvalue solve error.");
                                 }
                                 return result;
                             });

    bool stopRequested = false;
    int tick = 0;
    while (future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
        if (options.progressCallback) {
            ModalAnalysisProgress progress;
            progress.stageKey = QStringLiteral("eigen");
            progress.message = stopRequested
                                   ? QStringLiteral("已请求停止，正在等待当前特征值求解返回...")
                                   : QStringLiteral("正在后台求解模态广义特征值...");
            progress.step = std::clamp(step, 0, totalSteps);
            progress.totalSteps = totalSteps;
            progress.progress = totalSteps > 0
                                    ? static_cast<double>(progress.step) / static_cast<double>(totalSteps)
                                    : 0.0;
            if ((tick++ % 10) == 0 && !stopRequested) {
                progress.message += QStringLiteral(" 请稍候");
            }
            if (options.progressCallback(progress)) {
                stopRequested = true;
            }
        }
    }

    ModalDenseEigenResult result = future.get();
    if (stopRequested) {
        throw std::runtime_error("Modal analysis stopped by user.");
    }
    return result;
}
} // namespace

namespace gt::analysis {

ModalAnalysisResult ModalAnalysisService::analyze(const SolverTables& inputTables,
                                                  const Vector& equilibriumState,
                                                  const ModalAnalysisOptions& options) {
    constexpr int kTotalSteps = 8;
    ModalAnalysisResult result;
    result.nodeTable = inputTables.nodeTable;
    result.massModelUsed = options.massModel.trimmed().toLower() == QStringLiteral("lumped")
                               ? QStringLiteral("lumped")
                               : QStringLiteral("consistent");

    reportProgress(options, QStringLiteral("build_system"), QStringLiteral("正在建立模态分析方程..."), 1, kTotalSteps);
    const CasadiEquilibriumSystem system = CasadiEquilibriumSystemBuilder::build(inputTables);
    result.dofNumber = system.dofNumber;
    result.constraintNumber = system.constraintNumber;
    result.unknownNumber = system.unknownNumber;

    reportProgress(options, QStringLiteral("state"), QStringLiteral("正在整理平衡状态..."), 2, kTotalSteps);
    const Vector state = buildConsistentState(system, equilibriumState, options);
    result.equilibriumState = state;

    reportProgress(options, QStringLiteral("jacobian"), QStringLiteral("正在计算切线刚度和约束矩阵..."), 3, kTotalSteps);
    SparseMatrix sparseJacobian;
    bool hasSparseJacobian = false;
    if (system.sparseJacobianFunction) {
        sparseJacobian = system.sparseJacobianFunction(state);
        hasSparseJacobian = sparseJacobian.rows() >= system.dofNumber
                            && sparseJacobian.cols() >= system.dofNumber;
    }
    const SparseMatrix constraintMatrix =
        hasSparseJacobian
            ? sparseConstraintRows(sparseJacobian, system.dofNumber, system.constraintNumber)
            : SparseMatrix();
    const Matrix jacobian = hasSparseJacobian ? Matrix() : system.jacobianFunction(state);
    result.constraintSpace = computeConstraintSpace(
        hasSparseJacobian || system.constraintNumber <= 0
            ? constraintMatrix
            : SparseMatrix(Matrix(jacobian.block(system.dofNumber, 0, system.constraintNumber, system.dofNumber))
                               .sparseView()),
        system.dofNumber);
    if (result.constraintSpace.cols() <= 0) {
        throw std::runtime_error("Modal analysis has no unconstrained DOF after projection.");
    }
    result.projectedDofNumber = static_cast<int>(result.constraintSpace.cols());

    const SparseMatrix stiffness =
        hasSparseJacobian
            ? symmetrizedSparseDofBlock(sparseJacobian, system.dofNumber)
            : symmetrizedDenseDofBlock(jacobian, system.dofNumber);
    result.projectedStiffnessMatrix = projectOntoConstraintSpace(stiffness, result.constraintSpace);

    reportProgress(options, QStringLiteral("mass"), QStringLiteral("正在通过动能自动微分生成质量矩阵..."), 4, kTotalSteps);
    ModalMassOptions massOptions;
    massOptions.massModel = result.massModelUsed;
    const ModalMassSystem massSystem = ModalMassMatrixBuilder::build(inputTables, massOptions);
    if (!massSystem.massMatrixFunction || massSystem.dofNumber != system.dofNumber) {
        throw std::runtime_error("Modal mass system is incompatible with the equilibrium DOF layout.");
    }
    const Vector qState = state.head(system.dofNumber);
    result.massMatrix = massSystem.sparseMassMatrixFunction
                            ? symmetrized(massSystem.sparseMassMatrixFunction(qState))
                            : symmetrized(massSystem.massMatrixFunction(qState).sparseView());
    result.warnings = massSystem.warnings;
    result.projectedMassMatrix = projectOntoConstraintSpace(result.massMatrix, result.constraintSpace);

    const int projectedDof = result.projectedDofNumber;
    const int targetCount = std::max(1, std::min(options.modeCount, projectedDof));
    const QString solverKey = normalizedEigenSolverKey(options.eigenSolver);
    // 阶数接近自由度数时 Lanczos 无从截断，直接全谱稠密分解。
    const bool tooManyModesForLanczos = targetCount > projectedDof - 3;
    bool useDense = tooManyModesForLanczos
                    || (solverKey == QStringLiteral("auto") && projectedDof <= kModalAutoDenseDofLimit)
                    || (solverKey == QStringLiteral("dense") && projectedDof <= kModalDenseDofHardLimit);
    if (solverKey == QStringLiteral("dense") && !useDense) {
        result.warnings.push_back(
            QStringLiteral("投影自由度 %1 超过稠密特征分解上限 %2，已自动改用稀疏移位求逆 Lanczos。")
                .arg(projectedDof)
                .arg(kModalDenseDofHardLimit));
    }

    reportProgress(options, QStringLiteral("eigen"), QStringLiteral("正在求解模态广义特征值..."), 5, kTotalSteps);
    Vector modeValues;
    Matrix modeVectorsReduced;
    if (!useDense) {
        Eigen::SimplicialLLT<SparseMatrix> massCheck(result.projectedMassMatrix);
        if (massCheck.info() != Eigen::Success) {
            throwMassNotPositiveDefinite(inputTables, result.massMatrix, result.constraintSpace);
        }
        gt::math::SpectraGeneralizedEigenOptions sparseOptions;
        sparseOptions.eigenvalueCount = targetCount;
        sparseOptions.maxIterations = std::max(1, options.maxEigenIterations);
        sparseOptions.tolerance = options.eigenvalueTolerance > 0.0 ? options.eigenvalueTolerance : 1.0e-8;
        const gt::math::SpectraGeneralizedEigenResult sparseResult =
            gt::math::solveSmallestGeneralizedEigenpairsSpectra(
                result.projectedStiffnessMatrix,
                result.projectedMassMatrix,
                sparseOptions,
                [&options, targetCount](const gt::math::SpectraGeneralizedEigenProgress& progress) {
                    if (!options.progressCallback) {
                        return false;
                    }
                    ModalAnalysisProgress snapshot;
                    snapshot.stageKey = QStringLiteral("eigen");
                    snapshot.message =
                        QStringLiteral("稀疏移位求逆 Lanczos 求解前 %1 阶模态（%2，分解 %3 次，算子作用 %4 次）...")
                            .arg(targetCount)
                            .arg(sparseEigenStageLabel(progress.stage))
                            .arg(progress.factorizations)
                            .arg(progress.operatorApplications);
                    snapshot.step = 5;
                    snapshot.totalSteps = kTotalSteps;
                    snapshot.progress = 5.0 / static_cast<double>(kTotalSteps);
                    return options.progressCallback(snapshot);
                });
        if (sparseResult.status == QStringLiteral("stopped")) {
            throw std::runtime_error("Modal analysis stopped by user.");
        }
        result.eigenShift = sparseResult.shift;
        result.eigenFactorizations = sparseResult.factorizations;
        result.eigenIterations = sparseResult.iterations;
        result.eigenSturmCount = sparseResult.sturmCount;
        if (sparseResult.converged) {
            modeValues = sparseResult.eigenvalues;
            modeVectorsReduced = sparseResult.eigenvectors;
            result.eigenSolverUsed = QStringLiteral("sparse_shift_invert_lanczos");
            result.converged = true;
        } else if (projectedDof <= kModalDenseDofHardLimit) {
            result.warnings.push_back(
                QStringLiteral("稀疏 Lanczos 未能确认前 %1 阶模态（%2），已改用稠密广义特征分解。")
                    .arg(targetCount)
                    .arg(sparseResult.status));
            useDense = true;
        } else if (sparseResult.eigenvalues.size() > 0) {
            modeValues = sparseResult.eigenvalues;
            modeVectorsReduced = sparseResult.eigenvectors;
            result.eigenSolverUsed = QStringLiteral("sparse_shift_invert_lanczos");
            result.converged = false;
            result.warnings.push_back(
                QStringLiteral("稀疏 Lanczos 仅得到 %1 / %2 阶可确认模态（%3），结果可能遗漏重频。")
                    .arg(sparseResult.eigenvalues.size())
                    .arg(targetCount)
                    .arg(sparseResult.status));
        } else {
            throw std::runtime_error(
                QStringLiteral("Modal sparse eigenvalue solve failed: %1").arg(sparseResult.status).toStdString());
        }
    }
    if (useDense) {
        const Matrix projectedStiffness(result.projectedStiffnessMatrix);
        const Matrix projectedMass(result.projectedMassMatrix);
        Eigen::LLT<Matrix> massCheck(projectedMass);
        if (massCheck.info() != Eigen::Success) {
            throwMassNotPositiveDefinite(inputTables, result.massMatrix, result.constraintSpace);
        }
        const ModalDenseEigenResult eigenResult =
            solveModalDenseEigenInBackground(projectedStiffness,
                                             projectedMass,
                                             options,
                                             5,
                                             kTotalSteps);
        if (!eigenResult.ok) {
            const QString error = eigenResult.errorMessage.isEmpty()
                                      ? QStringLiteral("Modal generalized eigenvalue solve failed. Check mass density and constraints.")
                                      : eigenResult.errorMessage;
            throw std::runtime_error(error.toStdString());
        }
        const int denseCount = std::min(targetCount, static_cast<int>(eigenResult.eigenvalues.size()));
        modeValues = eigenResult.eigenvalues.head(denseCount);
        modeVectorsReduced = eigenResult.eigenvectors.leftCols(denseCount);
        result.eigenSolverUsed = QStringLiteral("dense");
        result.converged = true;
    }

    const int modeCount = static_cast<int>(modeValues.size());
    result.omegaSquared = modeValues;
    result.modeVectorsReduced = modeVectorsReduced;
    result.modeVectors = result.constraintSpace * result.modeVectorsReduced;
    result.modeCount = modeCount;

    result.omegaRadPerSec = Vector::Zero(modeCount);
    result.frequencyHz = Vector::Zero(modeCount);
    result.periodSec = Vector::Zero(modeCount);
    result.modalResidualNorms = Vector::Zero(modeCount);
    for (int idx = 0; idx < modeCount; ++idx) {
        const double lambda = result.omegaSquared(idx);
        if (lambda >= 0.0) {
            result.omegaRadPerSec(idx) = std::sqrt(lambda);
            result.frequencyHz(idx) = result.omegaRadPerSec(idx) / (2.0 * M_PI);
            result.periodSec(idx) = result.frequencyHz(idx) > 0.0
                                        ? 1.0 / result.frequencyHz(idx)
                                        : std::numeric_limits<double>::infinity();
        } else {
            result.omegaRadPerSec(idx) = -std::sqrt(-lambda);
            result.frequencyHz(idx) = std::numeric_limits<double>::quiet_NaN();
            result.periodSec(idx) = std::numeric_limits<double>::quiet_NaN();
        }
        const Vector phi = result.modeVectorsReduced.col(idx);
        result.modalResidualNorms(idx) =
            (result.projectedStiffnessMatrix * phi
             - lambda * result.projectedMassMatrix * phi).norm();
    }

    reportProgress(options, QStringLiteral("modes"), QStringLiteral("正在生成振型显示数据..."), 6, kTotalSteps);
    result.deformedNodeTables = buildDeformedNodeTables(inputTables,
                                                        system,
                                                        state.head(system.dofNumber),
                                                        result.modeVectors);
    reportProgress(options, QStringLiteral("finished"), QStringLiteral("模态分析完成。"), kTotalSteps, kTotalSteps);
    return result;
}

} // namespace gt::analysis
