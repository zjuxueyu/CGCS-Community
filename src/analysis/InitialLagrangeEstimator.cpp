#include "model/AxialSpring.h"
#include "model/LineElementLength.h"
#include "analysis/InitialLagrangeEstimator.h"

#include <Eigen/SVD>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/SealedGasSystem.h"
#include "analysis/FormFindingModelBuilder.h"
#include "model/GuiModel.h"

namespace {

using gt::analysis::FormFindingOptions;
using gt::analysis::BodyRecord;
using gt::analysis::InitialLagrangeEstimateOptions;
using gt::analysis::SolverTables;
using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Vector;
using gt::math::Vector3;

using Clock = std::chrono::steady_clock;

double elapsedMs(const Clock::time_point& start, const Clock::time_point& end) {
    return std::chrono::duration<double, std::milli>(end - start).count();
}

Vector buildElementResponseVector(const gt::model::GuiModel& guiModel, const SolverTables& tables) {
    const QJsonObject resolved{{"pulleys", tables.pulleys}};
    Vector values = Vector::Zero(static_cast<int>(guiModel.elements().size()));
    for (int idx = 0; idx < static_cast<int>(guiModel.elements().size()); ++idx) {
        const gt::model::Element& element = guiModel.elements()[static_cast<std::size_t>(idx)];
        if (gt::model::isMembraneElement(element)) {
            values(idx) = guiModel.membraneStressValue(element);
            continue;
        }

        if (element.analysisType == 0) {
            values(idx) = element.forceValue;
            continue;
        }

        if (gt::model::isAxialSpring(element)) {
            values(idx)=gt::model::springForce(gt::model::springSettings(element),guiModel.sequenceLengthPrecise(element.subnodeIds));
            continue;
        }
        if (element.analysisType == 1 && element.stiffness > 0.0 && element.restLength > 0.0) {
            const auto pulley = gt::model::linePulleySettings(resolved, element);
            const double currentLength = gt::model::cableLengthForSettings(guiModel, element, pulley);
            if (std::isfinite(currentLength) && currentLength > 0.) {
                values(idx) = element.stiffness / element.restLength * (currentLength - element.restLength);
                if (!pulley.isEmpty()) values(idx) = std::max(0., values(idx));
            }
        }
    }
    return values;
}

Vector3 meanPoint(const std::vector<Vector3>& coords) {
    if (coords.empty()) {
        return Vector3::Zero();
    }
    Vector3 mean = Vector3::Zero();
    for (const Vector3& coord : coords) {
        mean += coord;
    }
    return mean / static_cast<double>(coords.size());
}

Vector3 axisUnit(const std::vector<Vector3>& coords) {
    if (coords.size() < 2) {
        return Vector3(1.0, 0.0, 0.0);
    }
    const Vector3 axis = coords.back() - coords.front();
    if (axis.squaredNorm() <= 1.0e-12) {
        return Vector3(1.0, 0.0, 0.0);
    }
    return axis.normalized();
}

std::vector<Vector3> nodalLoadVectors(const SolverTables& tables) {
    const int solverNodeCount = static_cast<int>(tables.nodeTable.rows());
    std::vector<Vector3> loads(static_cast<std::size_t>(std::max(0, solverNodeCount)),
                               Vector3::Zero());
    for (int row = 0; row < tables.loadTable.rows(); ++row) {
        const int solverNodeId = static_cast<int>(std::llround(tables.loadTable(row, 0)));
        if (solverNodeId <= 0 || solverNodeId > solverNodeCount) {
            continue;
        }
        loads[static_cast<std::size_t>(solverNodeId - 1)] +=
            Vector3(tables.loadTable(row, 1),
                    tables.loadTable(row, 2),
                    tables.loadTable(row, 3));
    }
    return loads;
}

std::vector<Vector3> nodalMomentVectors(const SolverTables& tables) {
    const int solverNodeCount = static_cast<int>(tables.nodeTable.rows());
    std::vector<Vector3> moments(static_cast<std::size_t>(std::max(0, solverNodeCount)),
                                 Vector3::Zero());
    for (int row = 0; row < tables.momentLoadTable.rows(); ++row) {
        if (tables.momentLoadTable.cols() < 4) {
            continue;
        }
        const int solverNodeId = static_cast<int>(std::llround(tables.momentLoadTable(row, 0)));
        if (solverNodeId <= 0 || solverNodeId > solverNodeCount) {
            continue;
        }
        moments[static_cast<std::size_t>(solverNodeId - 1)] +=
            Vector3(tables.momentLoadTable(row, 1),
                    tables.momentLoadTable(row, 2),
                    tables.momentLoadTable(row, 3));
    }
    return moments;
}

Vector buildGeneralizedExternalForce(const SolverTables& tables,
                                     const Vector& q0) {
    const int dofNumber = static_cast<int>(q0.size());
    if (dofNumber <= 0 || (tables.loadTable.rows() <= 0 && tables.momentLoadTable.rows() <= 0)) {
        return Vector::Zero(dofNumber);
    }

    const std::vector<Vector3> nodeLoads = nodalLoadVectors(tables);
    const std::vector<Vector3> nodeMoments = nodalMomentVectors(tables);
    Vector generalized = Vector::Zero(dofNumber);

    for (const BodyRecord& record : tables.bodyRecords) {
        if (record.baseIndex < 0 || record.solverNodeIds.empty()) {
            continue;
        }
        if (record.baseIndex >= dofNumber) {
            continue;
        }

        if (record.solverType == 3) {
            if (record.baseIndex + 5 >= dofNumber) {
                continue;
            }
            const Vector3 center = meanPoint(record.initialActiveCoords);
            for (int idx = 0; idx < static_cast<int>(record.solverNodeIds.size()); ++idx) {
                const int solverNodeId = record.solverNodeIds[static_cast<std::size_t>(idx)];
                if (solverNodeId <= 0 || solverNodeId > static_cast<int>(nodeLoads.size())
                    || idx >= static_cast<int>(record.initialActiveCoords.size())) {
                    continue;
                }
                const Vector3& force = nodeLoads[static_cast<std::size_t>(solverNodeId - 1)];
                if (force.squaredNorm() <= 0.0) {
                    continue;
                }
                const Vector3 local = record.initialActiveCoords[static_cast<std::size_t>(idx)] - center;
                generalized.segment(record.baseIndex, 3) += force;
                generalized(record.baseIndex + 3) += Vector3(0.0, -local(2), local(1)).dot(force);
                generalized(record.baseIndex + 4) += Vector3(local(2), 0.0, -local(0)).dot(force);
                generalized(record.baseIndex + 5) += Vector3(-local(1), local(0), 0.0).dot(force);
            }
        } else if (record.solverType == 2) {
            if (record.baseIndex + 4 >= dofNumber) {
                continue;
            }
            const Vector3 center = meanPoint(record.initialActiveCoords);
            const Vector3 axis = axisUnit(record.initialActiveCoords);
            const double axisX = std::clamp(axis(0), -1.0, 1.0);
            const double phi = std::asin(axisX);
            const double cosPhi = std::max(1.0e-12,
                                           std::sqrt(std::max(0.0, 1.0 - axisX * axisX)));
            const double theta = cosPhi < 1.0e-12 ? 0.0 : std::atan2(-axis(1), axis(2));
            const Vector3 dAxisDTheta(0.0,
                                      -cosPhi * std::cos(theta),
                                      -cosPhi * std::sin(theta));
            const Vector3 dAxisDPhi(std::cos(phi),
                                    std::sin(phi) * std::sin(theta),
                                    -std::sin(phi) * std::cos(theta));
            for (int idx = 0; idx < static_cast<int>(record.solverNodeIds.size()); ++idx) {
                const int solverNodeId = record.solverNodeIds[static_cast<std::size_t>(idx)];
                if (solverNodeId <= 0 || solverNodeId > static_cast<int>(nodeLoads.size())
                    || idx >= static_cast<int>(record.initialActiveCoords.size())) {
                    continue;
                }
                const Vector3& force = nodeLoads[static_cast<std::size_t>(solverNodeId - 1)];
                if (force.squaredNorm() <= 0.0) {
                    continue;
                }
                const Vector3 delta = record.initialActiveCoords[static_cast<std::size_t>(idx)] - center;
                const double scalarCoord = delta.dot(axis);
                generalized.segment(record.baseIndex, 3) += force;
                generalized(record.baseIndex + 3) += scalarCoord * dAxisDTheta.dot(force);
                generalized(record.baseIndex + 4) += scalarCoord * dAxisDPhi.dot(force);
            }
        } else if (record.solverType == 4) {
            if (record.baseIndex + 2 >= dofNumber) {
                continue;
            }
            const int solverNodeId = record.solverNodeIds.front();
            if (solverNodeId <= 0 || solverNodeId > static_cast<int>(nodeLoads.size())) {
                continue;
            }
            generalized.segment(record.baseIndex, 3) +=
                nodeLoads[static_cast<std::size_t>(solverNodeId - 1)];
        } else if (record.solverType == 6) {
            if (record.baseIndex + 5 >= dofNumber) {
                continue;
            }
            const int solverNodeId = record.solverNodeIds.front();
            if (solverNodeId <= 0 || solverNodeId > static_cast<int>(nodeLoads.size())
                || solverNodeId > static_cast<int>(nodeMoments.size())) {
                continue;
            }
            generalized.segment(record.baseIndex, 3) +=
                nodeLoads[static_cast<std::size_t>(solverNodeId - 1)];
            generalized.segment(record.baseIndex + 3, 3) +=
                nodeMoments[static_cast<std::size_t>(solverNodeId - 1)];
        }
    }
    return generalized;
}

// Apply the truncated SVD directly to the force imbalance. In a redundant
// support or joint layout the reaction is not unique. Omitting the right
// nullspace gives its minimum-norm representative without forming G^+.
Vector minimumNormReaction(const Matrix& matrix, const Vector& rhs,
                           double requestedTolerance, int& rank) {
    const Eigen::JacobiSVD<Matrix> svd(matrix, Eigen::ComputeThinU | Eigen::ComputeThinV);
    if (svd.info() != Eigen::Success)
        throw std::runtime_error("Initial reaction SVD failed.");
    const Vector& values = svd.singularValues();
    const double cutoff = requestedTolerance * std::max(1.0, values(0));
    rank = static_cast<int>((values.array() > cutoff).count());
    if (!rank) return Vector::Zero(matrix.cols());
    Vector projected = svd.matrixU().leftCols(rank).transpose() * rhs;
    projected.array() /= values.head(rank).array();
    return svd.matrixV().leftCols(rank) * projected;
}

Matrix extractConstraintLambdaBlock(const SparseMatrix& jacobian,
                                    int dofNumber,
                                    int constraintNumber,
                                    int unknownNumber) {
    if (dofNumber <= 0 || constraintNumber <= 0) {
        return Matrix::Zero(std::max(0, dofNumber), std::max(0, constraintNumber));
    }
    if (jacobian.rows() != unknownNumber || jacobian.cols() != unknownNumber) {
        throw std::runtime_error("Sparse Jacobian matrix size does not match the equilibrium system.");
    }

    Matrix block = Matrix::Zero(dofNumber, constraintNumber);
    const int lambdaColOffset = dofNumber;
    for (int outer = 0; outer < jacobian.outerSize(); ++outer) {
        for (SparseMatrix::InnerIterator it(jacobian, outer); it; ++it) {
            const int row = static_cast<int>(it.row());
            const int col = static_cast<int>(it.col());
            if (row >= 0
                && row < dofNumber
                && col >= lambdaColOffset
                && col < lambdaColOffset + constraintNumber) {
                block(row, col - lambdaColOffset) = it.value();
            }
        }
    }
    return block;
}

} // namespace

namespace gt::analysis {

InitialLagrangeEstimateResult InitialLagrangeEstimator::estimate(
    const gt::model::GuiModel& guiModel,
    const FormFindingOptions& formFindingOptions,
    const InitialLagrangeEstimateOptions& options) {
    InitialLagrangeEstimateResult result;
    const auto totalStart = Clock::now();

    result.dofNumber = 0;
    result.constraintNumber = 0;
    result.unknownNumber = 0;

    const auto buildTablesStart = Clock::now();
    const SolverTables tables = FormFindingModelBuilder::build(guiModel, formFindingOptions);
    const auto buildTablesEnd = Clock::now();
    result.buildTablesTimeMs = elapsedMs(buildTablesStart, buildTablesEnd);
    if (options.stageCallback) {
        options.stageCallback(QStringLiteral("build_tables"), result.buildTablesTimeMs);
    }

    const auto buildSystemStart = Clock::now();
    // The gas correction has no multiplier columns. Only that constraint block
    // and the complete residual are used to estimate the initial reactions.
    std::shared_ptr<SealedGas> gas;
    const CasadiEquilibriumSystem system = buildSplitSystem(tables, gas);
    const auto buildSystemEnd = Clock::now();
    result.buildSystemTimeMs = elapsedMs(buildSystemStart, buildSystemEnd);
    if (options.stageCallback) {
        options.stageCallback(QStringLiteral("build_casadi_system"), result.buildSystemTimeMs);
    }
    result.dofNumber = system.dofNumber;
    result.constraintNumber = system.constraintNumber;
    result.unknownNumber = system.unknownNumber;
    result.initialState = system.initialGuess;

    if (system.unknownNumber <= 0 || system.dofNumber <= 0) {
        result.message = QStringLiteral("No active degrees of freedom.");
        result.totalTimeMs = elapsedMs(totalStart, Clock::now());
        return result;
    }
    if (system.constraintNumber <= 0) {
        result.success = true;
        result.lambda = Vector::Zero(0);
        result.memberForces = Vector::Zero(0);
        result.generalizedInternalForce = Vector::Zero(system.dofNumber);
        result.generalizedExternalForce = Vector::Zero(system.dofNumber);
        result.residual = Vector::Zero(system.dofNumber);
        result.message = QStringLiteral("No constraints; Lagrange multipliers are not required.");
        result.totalTimeMs = elapsedMs(totalStart, Clock::now());
        return result;
    }
    if (!system.coordinateFunction) {
        result.message = QStringLiteral("Coordinate function is unavailable.");
        result.totalTimeMs = elapsedMs(totalStart, Clock::now());
        return result;
    }

    const Vector q0 = system.initialGuess.head(system.dofNumber);
    Vector x0 = system.initialGuess;
    if (x0.size() != system.unknownNumber) {
        result.message = QStringLiteral("Initial state size does not match the equilibrium system.");
        result.totalTimeMs = elapsedMs(totalStart, Clock::now());
        return result;
    }
    if (system.constraintNumber > 0) {
        x0.tail(system.constraintNumber).setZero();
    }

    const auto residualStart = Clock::now();
    const Vector residualAtZero = system.residualFunction(x0);
    const auto residualEnd = Clock::now();
    result.residualEvalTimeMs = elapsedMs(residualStart, residualEnd);
    if (options.stageCallback) {
        options.stageCallback(QStringLiteral("residual_eval"), result.residualEvalTimeMs);
    }
    if (residualAtZero.size() != system.unknownNumber) {
        result.message = QStringLiteral("Residual vector size does not match the equilibrium system.");
        result.totalTimeMs = elapsedMs(totalStart, Clock::now());
        return result;
    }

    Matrix constraintMatrix;
    const auto jacobianStart = Clock::now();
    if (system.sparseJacobianFunction) {
        const SparseMatrix jacobianAtZero = system.sparseJacobianFunction(x0);
        constraintMatrix = extractConstraintLambdaBlock(jacobianAtZero,
                                                        system.dofNumber,
                                                        system.constraintNumber,
                                                        system.unknownNumber);
    } else {
        const Matrix jacobianAtZero = system.jacobianFunction(x0);
        if (jacobianAtZero.rows() != system.unknownNumber || jacobianAtZero.cols() != system.unknownNumber) {
            result.message = QStringLiteral("Jacobian matrix size does not match the equilibrium system.");
            result.totalTimeMs = elapsedMs(totalStart, Clock::now());
            return result;
        }
        constraintMatrix = jacobianAtZero.block(0,
                                                system.dofNumber,
                                                system.dofNumber,
                                                system.constraintNumber);
    }
    const auto jacobianEnd = Clock::now();
    result.jacobianEvalTimeMs = elapsedMs(jacobianStart, jacobianEnd);
    if (options.stageCallback) {
        options.stageCallback(QStringLiteral("jacobian_eval"), result.jacobianEvalTimeMs);
    }

    const auto elementResponseStart = Clock::now();
    result.memberForces = buildElementResponseVector(guiModel, tables);
    const auto elementResponseEnd = Clock::now();
    result.elementResponseTimeMs = elapsedMs(elementResponseStart, elementResponseEnd);
    if (options.stageCallback) {
        options.stageCallback(QStringLiteral("element_response"), result.elementResponseTimeMs);
    }

    const auto externalForceStart = Clock::now();
    result.generalizedExternalForce =
        buildGeneralizedExternalForce(tables,
                                      q0);
    const auto externalForceEnd = Clock::now();
    result.externalForceTimeMs = elapsedMs(externalForceStart, externalForceEnd);
    if (options.stageCallback) {
        options.stageCallback(QStringLiteral("external_force"), result.externalForceTimeMs);
    }
    if (result.generalizedExternalForce.size() != system.dofNumber) {
        result.message = QStringLiteral("Generalized external force size does not match the equilibrium system.");
        result.totalTimeMs = elapsedMs(totalStart, Clock::now());
        return result;
    }

    const Vector generalizedResidual = residualAtZero.head(system.dofNumber);
    result.generalizedInternalForce = generalizedResidual + result.generalizedExternalForce;

    if (!constraintMatrix.allFinite() || !residualAtZero.allFinite()) {
        result.message = QStringLiteral("无法估算初始反力，约束雅可比或平衡残差包含非有限值。");
        result.totalTimeMs = elapsedMs(totalStart, Clock::now());
        return result;
    }
    const auto pinvStart = Clock::now();
    result.lambda = minimumNormReaction(constraintMatrix, -generalizedResidual,
                                        std::max(1.0e-14, options.singularTolerance),
                                        result.constraintRank);
    const auto pinvEnd = Clock::now();
    result.pseudoinverseTimeMs = elapsedMs(pinvStart, pinvEnd);
    if (options.stageCallback) {
        options.stageCallback(QStringLiteral("pseudoinverse_svd"), result.pseudoinverseTimeMs);
    }
    result.constraintNullity = std::max(0, system.constraintNumber - result.constraintRank);
    result.lambdaNorm = result.lambda.norm();

    result.residual = generalizedResidual + constraintMatrix * result.lambda;
    result.residualNorm = result.residual.norm();
    const double referenceNorm = std::max(1.0, generalizedResidual.norm());
    result.relativeResidual = result.residualNorm / referenceNorm;

    result.initialState = x0;
    result.initialState.tail(system.constraintNumber) = result.lambda;

    result.totalTimeMs = elapsedMs(totalStart, Clock::now());
    if (!result.lambda.allFinite() || !result.residual.allFinite()) {
        result.message = QStringLiteral("无法得到有限的初始约束反力。");
        return result;
    }
    result.success = true;
    result.message = QStringLiteral("Rank %1/%2 | rel residual %3 | lambda norm %4")
                         .arg(result.constraintRank)
                         .arg(result.constraintNumber)
                         .arg(result.relativeResidual, 0, 'e', 3)
                         .arg(result.lambdaNorm, 0, 'e', 3);
    if (result.constraintNullity > 0)
        result.message += QStringLiteral(" | %1 个冗余反力分量，采用最小范数初值").arg(result.constraintNullity);
    // This is a force estimate at fixed q, not a geometric feasibility test.
    const double gap = residualAtZero.tail(system.constraintNumber).lpNorm<Eigen::Infinity>();
    if (gap > 1.e-8)
        result.message += QStringLiteral(" | 初始几何约束残差 %1，需继续平衡求解").arg(gap, 0, 'e', 3);
    return result;
}

} // namespace gt::analysis
