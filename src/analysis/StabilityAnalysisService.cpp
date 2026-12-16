#include "analysis/StabilityAnalysisService.h"

#include "util/ExceptionText.h"

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "math/LobpcgEigenSolver.h"
#include "math/SpectraEigenSolver.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <future>
#include <limits>
#include <stdexcept>

namespace {

using gt::analysis::CasadiEquilibriumSystem;
using gt::analysis::SolverTables;
using gt::analysis::StabilityAnalysisProgress;
using gt::analysis::StabilityAnalysisOptions;
using gt::analysis::StabilityAnalysisResult;
using gt::analysis::StabilityReferenceConstraintInfo;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;
using gt::math::Vector3;

constexpr int kConstraintTableMinCols = 10;

Matrix ensureMinColumns(const Matrix& input, int minCols) {
    if (input.rows() <= 0) {
        return Matrix::Zero(0, minCols);
    }
    if (input.cols() >= minCols) {
        return input;
    }
    Matrix result = Matrix::Zero(input.rows(), minCols);
    result.block(0, 0, input.rows(), input.cols()) = input;
    return result;
}

Matrix createStabilityElementTable(const Matrix& input) {
    Matrix elementTable = input;
    for (int row = 0; row < elementTable.rows(); ++row) {
        const int type = static_cast<int>(std::llround(elementTable(row, 1)));
        if (type != 0) {
            continue;
        }
        const double stiffnessValue = elementTable(row, 2);
        const double initialLength = elementTable(row, 4);
        if (!(stiffnessValue > 0.0) || !(initialLength > 0.0)) {
            throw std::runtime_error(
                "Type 0 element is missing valid EA or initial length for stability analysis.");
        }
        elementTable(row, 1) = 1.0;
        elementTable(row, 3) = 0.0;
    }
    return elementTable;
}

std::vector<int> readElementNodeSequence(const Matrix& elementTable, int row) {
    std::vector<int> nodeIds;
    if (row < 0 || row >= elementTable.rows() || elementTable.cols() < 6) {
        return nodeIds;
    }
    const int nodeCount = std::max(0, static_cast<int>(std::llround(elementTable(row, 5))));
    nodeIds.reserve(static_cast<std::size_t>(nodeCount));
    for (int idx = 0; idx < nodeCount && (6 + idx) < elementTable.cols(); ++idx) {
        const int nodeId = static_cast<int>(std::llround(elementTable(row, 6 + idx)));
        if (nodeId > 0) {
            nodeIds.push_back(nodeId);
        }
    }
    return nodeIds;
}

bool nodeRowById(const Matrix& nodeTable, int nodeId, int* rowOut) {
    if (rowOut == nullptr) {
        return false;
    }
    for (int row = 0; row < nodeTable.rows(); ++row) {
        if (static_cast<int>(std::llround(nodeTable(row, 0))) == nodeId) {
            *rowOut = row;
            return true;
        }
    }
    return false;
}

gt::math::Vector3 nodeCoordById(const Matrix& nodeTable, int nodeId, bool* okOut = nullptr) {
    int row = -1;
    const bool ok = nodeRowById(nodeTable, nodeId, &row);
    if (okOut != nullptr) {
        *okOut = ok;
    }
    if (!ok) {
        return gt::math::Vector3::Zero();
    }
    return gt::math::Vector3(nodeTable(row, 1), nodeTable(row, 2), nodeTable(row, 3));
}

std::vector<int> uniqueStablePositive(const std::vector<int>& values) {
    std::vector<int> result;
    result.reserve(values.size());
    for (int value : values) {
        if (value <= 0) {
            continue;
        }
        if (std::find(result.begin(), result.end(), value) == result.end()) {
            result.push_back(value);
        }
    }
    return result;
}

std::vector<int> findNonCollinearTriple(const Matrix& nodeTable,
                                        const std::vector<int>& rawNodeIds) {
    const std::vector<int> nodeIds = uniqueStablePositive(rawNodeIds);
    if (nodeIds.size() < 3) {
        return {};
    }

    std::vector<gt::math::Vector3> coords;
    coords.reserve(nodeIds.size());
    for (int nodeId : nodeIds) {
        bool ok = false;
        const gt::math::Vector3 coord = nodeCoordById(nodeTable, nodeId, &ok);
        if (!ok) {
            return {};
        }
        coords.push_back(coord);
    }

    gt::math::Vector3 minCoord = coords.front();
    gt::math::Vector3 maxCoord = coords.front();
    for (const auto& coord : coords) {
        minCoord = minCoord.cwiseMin(coord);
        maxCoord = maxCoord.cwiseMax(coord);
    }
    const double bboxDiag = (maxCoord - minCoord).norm();
    const double tol = std::max(1.0e-9, 1.0e-8 * std::max(1.0, bboxDiag));

    for (int i = 0; i <= static_cast<int>(nodeIds.size()) - 3; ++i) {
        const gt::math::Vector3 p1 = coords[static_cast<std::size_t>(i)];
        for (int j = i + 1; j <= static_cast<int>(nodeIds.size()) - 2; ++j) {
            const gt::math::Vector3 p2 = coords[static_cast<std::size_t>(j)];
            if ((p2 - p1).norm() <= tol) {
                continue;
            }
            for (int k = j + 1; k < static_cast<int>(nodeIds.size()); ++k) {
                const gt::math::Vector3 p3 = coords[static_cast<std::size_t>(k)];
                const double areaNorm = (p2 - p1).cross(p3 - p1).norm();
                if (areaNorm > tol) {
                    return {nodeIds[static_cast<std::size_t>(i)],
                            nodeIds[static_cast<std::size_t>(j)],
                            nodeIds[static_cast<std::size_t>(k)]};
                }
            }
        }
    }

    return {};
}

int dominantAxis(const gt::math::Vector3& value) {
    Eigen::Index idx = 0;
    value.cwiseAbs().maxCoeff(&idx);
    return static_cast<int>(idx) + 1;
}

std::array<std::vector<int>, 3> buildAdaptiveDofPlan(const Matrix& nodeTable,
                                                     const std::vector<int>& selectedNodeIds) {
    if (selectedNodeIds.size() != 3) {
        throw std::runtime_error("Failed to build adaptive reference support plan.");
    }

    std::array<gt::math::Vector3, 3> coords;
    for (int idx = 0; idx < 3; ++idx) {
        bool ok = false;
        coords[static_cast<std::size_t>(idx)] = nodeCoordById(nodeTable, selectedNodeIds[static_cast<std::size_t>(idx)], &ok);
        if (!ok) {
            throw std::runtime_error("Reference node id was not found in NodeTable.");
        }
    }

    const gt::math::Vector3 vec12 = coords[1] - coords[0];
    const gt::math::Vector3 vec13 = coords[2] - coords[0];
    const int axisToRelease = dominantAxis(vec12);

    std::vector<int> secondPointDofs;
    for (int axis = 1; axis <= 3; ++axis) {
        if (axis != axisToRelease) {
            secondPointDofs.push_back(axis);
        }
    }
    if (secondPointDofs.size() != 2) {
        secondPointDofs = {1, 2};
    }

    const gt::math::Vector3 remainingResponse = vec12.cross(vec13);
    const int thirdPointDof = dominantAxis(remainingResponse);

    return {std::vector<int>{1, 2, 3}, secondPointDofs, std::vector<int>{thirdPointDof}};
}

StabilityReferenceConstraintInfo augmentReferenceConstraints(const Matrix& nodeTable,
                                                             const Matrix& elementTable,
                                                             const Matrix& rawConstraintTable,
                                                             Matrix* augmentedConstraintTableOut) {
    if (augmentedConstraintTableOut == nullptr) {
        throw std::runtime_error("Constraint output buffer is required.");
    }

    Matrix constraintTable = ensureMinColumns(rawConstraintTable, kConstraintTableMinCols);
    StabilityReferenceConstraintInfo info;

    if (nodeTable.rows() <= 0) {
        *augmentedConstraintTableOut = constraintTable;
        return info;
    }

    for (int row = 0; row < constraintTable.rows(); ++row) {
        if (static_cast<int>(std::llround(constraintTable(row, 1))) == 1) {
            info.mode = QStringLiteral("existing_support");
            *augmentedConstraintTableOut = constraintTable;
            return info;
        }
    }

    std::vector<int> selectedNodeIds;
    int selectedElementRow = 0;
    QString modeName;
    for (int row = 0; row < elementTable.rows(); ++row) {
        if (static_cast<int>(std::llround(elementTable(row, 1))) != 3) {
            continue;
        }
        const std::vector<int> nodeIds = readElementNodeSequence(elementTable, row);
        selectedNodeIds = findNonCollinearTriple(nodeTable, nodeIds);
        if (selectedNodeIds.size() == 3) {
            selectedElementRow = row + 1;
            modeName = QStringLiteral("rigid_body_reference");
            break;
        }
    }

    if (selectedNodeIds.size() != 3) {
        std::vector<int> allNodeIds;
        allNodeIds.reserve(nodeTable.rows());
        for (int row = 0; row < nodeTable.rows(); ++row) {
            allNodeIds.push_back(static_cast<int>(std::llround(nodeTable(row, 0))));
        }
        selectedNodeIds = findNonCollinearTriple(nodeTable, allNodeIds);
        if (selectedNodeIds.size() == 3) {
            modeName = QStringLiteral("point_reference");
        }
    }

    if (selectedNodeIds.size() != 3) {
        throw std::runtime_error(
            "Unable to build temporary reference constraints for an unsupported self-equilibrated system.");
    }

    const auto dofPlan = buildAdaptiveDofPlan(nodeTable, selectedNodeIds);
    const int nextIdBase = constraintTable.rows() > 0
                               ? static_cast<int>(std::llround(constraintTable.col(0).maxCoeff())) + 1
                               : 1;

    int nextId = nextIdBase;
    Matrix addedRows = Matrix::Zero(6, constraintTable.cols());
    int addedCount = 0;
    for (int nodeIdx = 0; nodeIdx < 3; ++nodeIdx) {
        int nodeRow = -1;
        if (!nodeRowById(nodeTable, selectedNodeIds[static_cast<std::size_t>(nodeIdx)], &nodeRow)) {
            throw std::runtime_error("Reference node id was not found in NodeTable.");
        }
        for (int dofIdx : dofPlan[static_cast<std::size_t>(nodeIdx)]) {
            Matrix row = Matrix::Zero(1, constraintTable.cols());
            row(0, 0) = static_cast<double>(nextId++);
            row(0, 1) = 1.0;
            row(0, 2) = static_cast<double>(selectedNodeIds[static_cast<std::size_t>(nodeIdx)]);
            row(0, 3) = static_cast<double>(dofIdx);
            row(0, 4) = nodeTable(nodeRow, dofIdx);
            addedRows.row(addedCount++) = row;
        }
    }
    addedRows.conservativeResize(addedCount, constraintTable.cols());

    Matrix augmented = Matrix::Zero(constraintTable.rows() + addedRows.rows(), constraintTable.cols());
    if (constraintTable.rows() > 0) {
        augmented.block(0, 0, constraintTable.rows(), constraintTable.cols()) = constraintTable;
    }
    if (addedRows.rows() > 0) {
        augmented.block(constraintTable.rows(), 0, addedRows.rows(), constraintTable.cols()) = addedRows;
    }

    info.applied = true;
    info.mode = modeName;
    info.selectedNodeIds = selectedNodeIds;
    info.selectedElementRow = selectedElementRow;
    info.addedRows = addedRows;
    *augmentedConstraintTableOut = augmented;
    return info;
}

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

Vector recoverLagrangeMultipliers(const CasadiEquilibriumSystem& system,
                                  const Vector& q,
                                  const StabilityAnalysisOptions& options) {
    if (system.constraintNumber <= 0) {
        return Vector::Zero(0);
    }
    Vector lambdaZero = Vector::Zero(system.constraintNumber);
    Vector state(system.unknownNumber);
    state.head(system.dofNumber) = q;
    state.tail(system.constraintNumber) = lambdaZero;

    const Vector residual = system.residualFunction(state);
    if (residual.size() < system.dofNumber) {
        return Vector::Zero(system.constraintNumber);
    }
    const Vector g0 = residual.head(system.dofNumber);
    const Matrix jacobian = system.jacobianFunction(state);
    if (jacobian.rows() < system.dofNumber + system.constraintNumber
        || jacobian.cols() < system.dofNumber) {
        return Vector::Zero(system.constraintNumber);
    }
    const Matrix Jc = jacobian.block(system.dofNumber, 0, system.constraintNumber, system.dofNumber);
    return solveLeastSquares(Jc.transpose(), -g0);
}

Vector buildConsistentState(const CasadiEquilibriumSystem& system,
                            const Vector& inputState,
                            const StabilityAnalysisOptions& options) {
    Vector state = inputState;
    if (state.size() <= 0) {
        state = system.initialGuess;
    } else {
        const int originalCount = state.size();
        if (state.size() < system.dofNumber) {
            throw std::runtime_error("State vector length is smaller than the DOF count.");
        }
        if (state.size() < system.unknownNumber) {
            Vector padded = Vector::Zero(system.unknownNumber);
            padded.head(state.size()) = state;
            state = padded;
        } else if (state.size() > system.unknownNumber) {
            state = state.head(system.unknownNumber);
        }

        const int lambdaCount = system.constraintNumber;
        if (lambdaCount > 0) {
            if (options.forceZeroLagrangeMultipliers) {
                state.tail(lambdaCount).setZero();
            } else {
                bool hasProvidedLambda = originalCount >= system.unknownNumber;
                if (hasProvidedLambda) {
                    for (int idx = 0; idx < lambdaCount; ++idx) {
                        if (!std::isfinite(state(system.dofNumber + idx))) {
                            hasProvidedLambda = false;
                            break;
                        }
                    }
                }
                if (!hasProvidedLambda) {
                    state.tail(lambdaCount) =
                        recoverLagrangeMultipliers(system, state.head(system.dofNumber), options);
                }
            }
        }
    }
    return state;
}

Matrix computeConstraintSpace(const Matrix& jacobian, int dofNumber, int constraintNumber) {
    if (dofNumber <= 0) {
        return Matrix::Zero(0, 0);
    }
    if (constraintNumber <= 0) {
        return Matrix::Identity(dofNumber, dofNumber);
    }

    const Matrix constraintMatrix = jacobian.block(dofNumber, 0, constraintNumber, dofNumber);
    if (constraintMatrix.rows() <= 0 || constraintMatrix.cols() <= 0) {
        return Matrix::Identity(dofNumber, dofNumber);
    }

    Eigen::JacobiSVD<Matrix> svd(constraintMatrix, Eigen::ComputeFullV);
    const Vector singularValues = svd.singularValues();
    int rankValue = 0;
    for (int idx = 0; idx < singularValues.size(); ++idx) {
        if (singularValues(idx) > 1.0e-6) {
            ++rankValue;
        }
    }
    const int nullity = dofNumber - rankValue;
    if (nullity <= 0) {
        return Matrix::Zero(dofNumber, 0);
    }
    return svd.matrixV().rightCols(nullity);
}

Matrix computeConstraintSpaceFromConstraintMatrix(const Matrix& constraintMatrix, int dofNumber) {
    if (dofNumber <= 0) {
        return Matrix::Zero(0, 0);
    }
    if (constraintMatrix.rows() <= 0) {
        return Matrix::Identity(dofNumber, dofNumber);
    }
    if (constraintMatrix.cols() != dofNumber) {
        return Matrix::Zero(dofNumber, 0);
    }

    Eigen::JacobiSVD<Matrix> svd(constraintMatrix, Eigen::ComputeFullV);
    const Vector singularValues = svd.singularValues();
    int rankValue = 0;
    for (int idx = 0; idx < singularValues.size(); ++idx) {
        if (singularValues(idx) > 1.0e-6) {
            ++rankValue;
        }
    }
    const int nullity = dofNumber - rankValue;
    if (nullity <= 0) {
        return Matrix::Zero(dofNumber, 0);
    }
    return svd.matrixV().rightCols(nullity);
}

QString classifyStability(const Vector& eigenvalues, double tolerance) {
    if (eigenvalues.size() <= 0) {
        return QStringLiteral("undetermined");
    }
    const double minValue = eigenvalues.minCoeff();
    if (minValue > tolerance) {
        return QStringLiteral("stable");
    }
    if (minValue < -tolerance) {
        return QStringLiteral("unstable");
    }
    return QStringLiteral("critical");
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

    tablesOut.reserve(static_cast<std::size_t>(fullModeVectors.cols()));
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

SparseMatrix symmetrizedSparseDofBlock(const SparseMatrix& jacobian, int dofNumber) {
    if (dofNumber <= 0 || jacobian.rows() < dofNumber || jacobian.cols() < dofNumber) {
        return SparseMatrix(0, 0);
    }
    SparseMatrix energy = jacobian.block(0, 0, dofNumber, dofNumber);
    energy = 0.5 * (energy + SparseMatrix(energy.transpose()));
    energy.makeCompressed();
    return energy;
}

Matrix denseBlock(const SparseMatrix& jacobian, int rowOffset, int rows, int cols) {
    if (rows <= 0 || cols <= 0
        || rowOffset < 0
        || jacobian.rows() < rowOffset + rows
        || jacobian.cols() < cols) {
        return Matrix::Zero(std::max(0, rows), std::max(0, cols));
    }
    return Matrix(jacobian.block(rowOffset, 0, rows, cols));
}

Matrix projectedStiffnessSparse(const SparseMatrix& energyMatrix,
                                const Matrix& constraintSpace) {
    if (constraintSpace.cols() <= 0 || energyMatrix.rows() <= 0) {
        return Matrix::Zero(0, 0);
    }
    const Matrix projected = constraintSpace.transpose() * (energyMatrix * constraintSpace);
    return 0.5 * (projected + projected.transpose());
}

SparseMatrix sparseFromDenseSymmetric(const Matrix& matrix) {
    if (matrix.rows() <= 0 || matrix.cols() <= 0) {
        return SparseMatrix(0, 0);
    }
    SparseMatrix sparse = matrix.sparseView();
    sparse = 0.5 * (sparse + SparseMatrix(sparse.transpose()));
    sparse.makeCompressed();
    return sparse;
}

Matrix symmetrizedDenseDofBlock(const Matrix& jacobian, int dofNumber) {
    if (dofNumber <= 0 || jacobian.rows() < dofNumber || jacobian.cols() < dofNumber) {
        return Matrix::Zero(0, 0);
    }
    Matrix energy = jacobian.block(0, 0, dofNumber, dofNumber);
    return 0.5 * (energy + energy.transpose());
}

struct StabilityDenseEigenResult {
    bool ok = false;
    QString errorMessage;
    Vector eigenvalues;
    Matrix eigenvectors;
};

StabilityDenseEigenResult solveStabilityDenseEigenInBackground(
    const Matrix& matrix,
    const StabilityAnalysisOptions& options,
    int step,
    int totalSteps) {
    auto future = std::async(std::launch::async,
                             [projected = Matrix(matrix)]() mutable {
                                 StabilityDenseEigenResult result;
                                 try {
                                     if (!gt::math::denseSelfAdjointEigenSolve(projected,
                                                                               &result.eigenvalues,
                                                                               &result.eigenvectors)) {
                                         result.errorMessage =
                                             QStringLiteral("Projected stiffness eigenvalue solve failed.");
                                         return result;
                                     }
                                     result.ok = true;
                                 } catch (const std::exception& ex) {
                                     result.errorMessage = gt::util::decodeExceptionText(ex.what());
                                 } catch (...) {
                                     result.errorMessage =
                                         QStringLiteral("Unknown projected stiffness eigenvalue solve error.");
                                 }
                                 return result;
                             });

    bool stopRequested = false;
    int tick = 0;
    while (future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
        if (options.progressCallback) {
            StabilityAnalysisProgress progress;
            progress.stageKey = QStringLiteral("eigen_solve");
            progress.message = stopRequested
                                   ? QStringLiteral("已请求停止，正在等待当前特征值求解返回...")
                                   : QStringLiteral("正在后台求解稳定性特征值...");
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

    StabilityDenseEigenResult result = future.get();
    if (stopRequested) {
        throw std::runtime_error("Stability analysis stopped by user.");
    }
    return result;
}

} // namespace

namespace gt::analysis {

StabilityAnalysisResult StabilityAnalysisService::analyze(const SolverTables& inputTables,
                                                          const Vector& equilibriumState,
                                                          const StabilityAnalysisOptions& options) {
    constexpr int kTotalProgressSteps = 11;
    auto reportProgress = [&options](const QString& stageKey,
                                     const QString& message,
                                     int step) {
        if (!options.progressCallback) {
            return;
        }
        StabilityAnalysisProgress progress;
        progress.stageKey = stageKey;
        progress.message = message;
        progress.step = std::clamp(step, 0, kTotalProgressSteps);
        progress.totalSteps = kTotalProgressSteps;
        progress.progress = static_cast<double>(progress.step)
                            / static_cast<double>(kTotalProgressSteps);
        if (options.progressCallback(progress)) {
            throw std::runtime_error("Stability analysis stopped by user.");
        }
    };

    reportProgress(QStringLiteral("prepare"),
                   QStringLiteral("正在准备稳定性分析数据..."),
                   0);

    StabilityAnalysisResult result;
    result.nodeTable = inputTables.nodeTable;
    result.loadTable = inputTables.loadTable;
    result.momentLoadTable = inputTables.momentLoadTable;

    reportProgress(QStringLiteral("element_table"),
                   QStringLiteral("正在整理稳定性分析单元表..."),
                   1);
    result.elementTable = createStabilityElementTable(inputTables.elementTable);

    reportProgress(QStringLiteral("constraints"),
                   QStringLiteral("正在整理约束和参考约束..."),
                   2);
    result.referenceConstraintInfo = augmentReferenceConstraints(inputTables.nodeTable,
                                                                 result.elementTable,
                                                                 inputTables.constraintTable,
                                                                 &result.constraintTable);

    SolverTables stabilityTables = inputTables;
    stabilityTables.elementTable = result.elementTable;
    stabilityTables.constraintTable = result.constraintTable;

    reportProgress(QStringLiteral("build_system"),
                   QStringLiteral("正在建立平衡方程和稳定性矩阵接口..."),
                   3);
    const CasadiEquilibriumSystem system = CasadiEquilibriumSystemBuilder::build(stabilityTables);

    reportProgress(QStringLiteral("state"),
                   QStringLiteral("正在整理平衡态和拉格朗日乘子..."),
                   4);
    const Vector state = buildConsistentState(system, equilibriumState, options);

    reportProgress(QStringLiteral("jacobian"),
                   QStringLiteral("正在计算稳定性 Jacobian..."),
                   5);
    SparseMatrix sparseJacobian;
    bool hasSparseJacobian = false;
    if (system.sparseJacobianFunction) {
        sparseJacobian = system.sparseJacobianFunction(state);
        hasSparseJacobian = sparseJacobian.rows() >= system.dofNumber
                            && sparseJacobian.cols() >= system.dofNumber;
    }
    const Matrix jacobian = hasSparseJacobian ? Matrix() : system.jacobianFunction(state);

    result.equilibriumState = state;
    result.dofNumber = system.dofNumber;
    result.constraintNumber = system.constraintNumber;
    result.unknownNumber = system.unknownNumber;
    if (state.size() >= system.dofNumber + system.constraintNumber && system.constraintNumber > 0) {
        result.lagrangeMultipliers = state.segment(system.dofNumber, system.constraintNumber);
    } else {
        result.lagrangeMultipliers = Vector::Zero(0);
    }

    const bool jacobianHasDofBlock =
        hasSparseJacobian
            ? (sparseJacobian.rows() >= system.dofNumber
               && sparseJacobian.cols() >= system.dofNumber)
            : (jacobian.rows() >= system.dofNumber && jacobian.cols() >= system.dofNumber);
    if (!jacobianHasDofBlock) {
        throw std::runtime_error("Stability Jacobian is smaller than the DOF block.");
    }

    reportProgress(QStringLiteral("constraint_matrix"),
                   QStringLiteral("正在提取约束矩阵..."),
                   6);
    Matrix constraintMatrix;
    if (hasSparseJacobian) {
        constraintMatrix = denseBlock(sparseJacobian,
                                      system.dofNumber,
                                      system.constraintNumber,
                                      system.dofNumber);
    } else if (system.constraintNumber > 0) {
        constraintMatrix = jacobian.block(system.dofNumber,
                                          0,
                                          system.constraintNumber,
                                          system.dofNumber);
    } else {
        constraintMatrix = Matrix::Zero(0, system.dofNumber);
    }

    reportProgress(QStringLiteral("constraint_space"),
                   QStringLiteral("正在计算约束零空间..."),
                   7);
    const Matrix constraintSpace =
        computeConstraintSpaceFromConstraintMatrix(constraintMatrix, system.dofNumber);
    result.constraintSpace = options.storeDenseDiagnosticMatrices
                                 ? constraintSpace
                                 : Matrix::Zero(system.dofNumber, 0);

    reportProgress(QStringLiteral("energy_matrix"),
                   QStringLiteral("正在组装投影刚度矩阵..."),
                   8);
    const SparseMatrix sparseEnergyMatrix =
        hasSparseJacobian
            ? symmetrizedSparseDofBlock(sparseJacobian, system.dofNumber)
            : SparseMatrix();
    Matrix denseEnergyMatrix;
    if (!hasSparseJacobian || options.storeDenseDiagnosticMatrices) {
        denseEnergyMatrix =
            hasSparseJacobian
                ? Matrix(sparseEnergyMatrix)
                : symmetrizedDenseDofBlock(jacobian, system.dofNumber);
    }

    if (options.storeDenseDiagnosticMatrices) {
        result.energyMatrix = denseEnergyMatrix;
        result.lagrangianHessian = result.energyMatrix;
    } else {
        result.energyMatrix = Matrix::Zero(0, 0);
        result.lagrangianHessian = Matrix::Zero(0, 0);
    }

    Matrix projectedEnergyMatrix;
    if (constraintSpace.cols() > 0) {
        if (hasSparseJacobian) {
            projectedEnergyMatrix =
                projectedStiffnessSparse(sparseEnergyMatrix, constraintSpace);
        } else {
            projectedEnergyMatrix =
                constraintSpace.transpose() * denseEnergyMatrix * constraintSpace;
            projectedEnergyMatrix =
                0.5 * (projectedEnergyMatrix + projectedEnergyMatrix.transpose());
        }
    } else {
        projectedEnergyMatrix = Matrix::Zero(0, 0);
    }
    result.projectedEnergyMatrix =
        options.storeDenseDiagnosticMatrices ? projectedEnergyMatrix : Matrix::Zero(0, 0);

    if (projectedEnergyMatrix.rows() > 0) {
        reportProgress(QStringLiteral("eigen_solve"),
                       QStringLiteral("正在求解稳定性特征值..."),
                       9);
        const QString eigenSolverKey = options.eigenSolver.trimmed().toLower();
        const bool useLobpcg = eigenSolverKey == QStringLiteral("lobpcg");
        const bool useSpectra = eigenSolverKey == QStringLiteral("spectra");
        const int targetCount =
            std::max(1, std::min(options.eigenvalueCount, static_cast<int>(projectedEnergyMatrix.rows())));

        Vector eigenvalues;
        Matrix eigenvectors;
        bool usedDense = true;
        if (useLobpcg) {
            const SparseMatrix sparseProjectedEnergyMatrix =
                sparseFromDenseSymmetric(projectedEnergyMatrix);
            gt::math::LobpcgOptions lobpcgOptions;
            lobpcgOptions.eigenvalueCount = targetCount;
            lobpcgOptions.maxIterations = std::max(1, options.maxEigenIterations);
            lobpcgOptions.residualTolerance = options.eigenResidualTolerance > 0.0
                                                  ? options.eigenResidualTolerance
                                                  : options.eigenvalueTolerance;
            lobpcgOptions.useJacobiPreconditioner = options.useEigenJacobiPreconditioner;
            const gt::math::LobpcgResult lobpcgResult =
                gt::math::solveSmallestEigenpairsLobpcg(
                    sparseProjectedEnergyMatrix,
                    lobpcgOptions,
                    [&options](const gt::math::LobpcgProgress& progress) {
                        if (!options.progressCallback) {
                            return false;
                        }
                        StabilityAnalysisProgress callbackProgress;
                        callbackProgress.stageKey = QStringLiteral("lobpcg");
                        callbackProgress.message =
                            QStringLiteral("LOBPCG 特征值迭代 %1 / %2，已收敛 %3 / %4，残差 %5")
                                .arg(progress.iteration)
                                .arg(progress.maxIterations)
                                .arg(progress.convergedCount)
                                .arg(progress.targetCount)
                                .arg(progress.maxResidualNorm, 0, 'e', 3);
                        callbackProgress.step = 9;
                        callbackProgress.totalSteps = kTotalProgressSteps;
                        callbackProgress.progress =
                            9.0 / static_cast<double>(kTotalProgressSteps);
                        return options.progressCallback(callbackProgress);
                    });
            if (lobpcgResult.status == QStringLiteral("stopped")) {
                throw std::runtime_error("Stability analysis stopped by user.");
            }
            if (lobpcgResult.eigenvalues.size() >= targetCount
                && (lobpcgResult.converged || !options.fallbackToDenseEigenSolver)) {
                usedDense = false;
                eigenvalues = lobpcgResult.eigenvalues;
                eigenvectors = lobpcgResult.eigenvectors;
                result.eigenResidualNorms = lobpcgResult.residualNorms;
                result.eigenSolverUsed = QStringLiteral("lobpcg");
                result.hasCompleteEigenSpectrum = false;
                result.eigenSolveConverged = lobpcgResult.converged;
                result.eigenIterations = lobpcgResult.iterations;
                result.convergedEigenvalueCount = lobpcgResult.convergedCount;
                result.allStabilityEigenvalues = Vector::Zero(0);
            }
        } else if (useSpectra) {
            const SparseMatrix sparseProjectedEnergyMatrix =
                sparseFromDenseSymmetric(projectedEnergyMatrix);
            gt::math::SpectraEigenOptions spectraOptions;
            spectraOptions.eigenvalueCount = targetCount;
            spectraOptions.maxIterations = std::max(1, options.maxEigenIterations);
            spectraOptions.residualTolerance = options.eigenResidualTolerance > 0.0
                                                   ? options.eigenResidualTolerance
                                                   : options.eigenvalueTolerance;
            const gt::math::SpectraEigenResult spectraResult =
                gt::math::solveSmallestEigenpairsSpectra(sparseProjectedEnergyMatrix,
                                                         spectraOptions);
            if (spectraResult.eigenvalues.size() >= targetCount
                && (spectraResult.converged || !options.fallbackToDenseEigenSolver)) {
                usedDense = false;
                eigenvalues = spectraResult.eigenvalues;
                eigenvectors = spectraResult.eigenvectors;
                result.eigenResidualNorms = spectraResult.residualNorms;
                result.eigenSolverUsed = QStringLiteral("spectra");
                result.hasCompleteEigenSpectrum = false;
                result.eigenSolveConverged = spectraResult.converged;
                result.eigenIterations = spectraResult.iterations;
                result.convergedEigenvalueCount = spectraResult.convergedCount;
                result.allStabilityEigenvalues = Vector::Zero(0);
            }
        }

        if (usedDense) {
            const StabilityDenseEigenResult denseResult =
                solveStabilityDenseEigenInBackground(projectedEnergyMatrix,
                                                     options,
                                                     9,
                                                     kTotalProgressSteps);
            if (!denseResult.ok) {
                const QString error = denseResult.errorMessage.isEmpty()
                                          ? QStringLiteral("Projected stiffness eigenvalue solve failed.")
                                          : denseResult.errorMessage;
                throw std::runtime_error(error.toStdString());
            }
            eigenvalues = denseResult.eigenvalues;
            eigenvectors = denseResult.eigenvectors;
            result.allStabilityEigenvalues = eigenvalues;
            result.eigenResidualNorms = Vector::Zero(std::min(targetCount, static_cast<int>(eigenvalues.size())));
            if (useLobpcg) {
                result.eigenSolverUsed = QStringLiteral("lobpcg_fallback_dense");
            } else if (useSpectra) {
                result.eigenSolverUsed = QStringLiteral("spectra_fallback_dense");
            } else {
                result.eigenSolverUsed = QStringLiteral("dense");
            }
            result.hasCompleteEigenSpectrum = true;
            result.eigenSolveConverged = true;
            result.eigenIterations = 0;
            result.convergedEigenvalueCount = static_cast<int>(eigenvalues.size());
        }

        const int keptCount =
            std::max(1, std::min(targetCount, static_cast<int>(eigenvalues.size())));
        result.stabilityEigenvalues = eigenvalues.head(keptCount);
        result.modeVectorsReduced = eigenvectors.leftCols(keptCount);
        result.modeVectors = constraintSpace * result.modeVectorsReduced;
        reportProgress(QStringLiteral("modes"),
                       QStringLiteral("正在生成失稳模态显示数据..."),
                       10);
        result.deformedNodeTables = buildDeformedNodeTables(stabilityTables,
                                                            system,
                                                            state.head(system.dofNumber),
                                                            result.modeVectors);
        result.minStabilityEigenvalue = eigenvalues.minCoeff();
        result.nullity = static_cast<int>(
            (result.stabilityEigenvalues.array().abs() <= std::max(0.0, options.eigenvalueTolerance)).count());
        result.classification = classifyStability(eigenvalues, options.eigenvalueTolerance);
    } else {
        result.allStabilityEigenvalues = Vector::Zero(0);
        result.stabilityEigenvalues = Vector::Zero(0);
        result.eigenResidualNorms = Vector::Zero(0);
        result.modeVectorsReduced = Matrix::Zero(0, 0);
        result.modeVectors = Matrix::Zero(system.dofNumber, 0);
        result.deformedNodeTables.clear();
        result.minStabilityEigenvalue = std::numeric_limits<double>::quiet_NaN();
        result.nullity = 0;
        result.classification = QStringLiteral("undetermined");
        result.eigenSolverUsed = QStringLiteral("none");
        result.hasCompleteEigenSpectrum = false;
        result.eigenSolveConverged = false;
        result.eigenIterations = 0;
        result.convergedEigenvalueCount = 0;
    }

    reportProgress(QStringLiteral("finished"),
                   QStringLiteral("稳定性分析完成。"),
                   kTotalProgressSteps);
    return result;
}

} // namespace gt::analysis
