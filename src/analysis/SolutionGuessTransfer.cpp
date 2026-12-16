#include "analysis/SolutionGuessTransfer.h"

#include <Eigen/SparseCholesky>

#include <algorithm>
#include <cmath>
#include <vector>

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"

namespace gt::analysis {

namespace {

using gt::math::SparseMatrix;
using gt::math::Vector;

// 单梁节点（solverType 6）的转角分量：几何里没有，只存在于求解状态。
constexpr int kSingleBeamNodeSolverType = 6;

// 只用来搭方程组：初值、回调之类的求解控制项清掉。
FormFindingOptions transferOptions(const FormFindingOptions& solveOptions) {
    FormFindingOptions options = solveOptions;
    options.initialGuess = gt::math::Vector::Zero(0);
    options.estimateInitialLagrangeMultipliers = false;
    options.iterationCallback = nullptr;
    return options;
}

} // namespace

bool transferSolutionGuessAfterTopologyChange(const gt::model::GuiModel& before,
                                              gt::model::GuiModel* after,
                                              const FormFindingOptions& solveOptions,
                                              QString* note) {
    const auto setNote = [note](const QString& text) {
        if (note != nullptr) {
            *note = text;
        }
    };
    if (after == nullptr) {
        return false;
    }
    const gt::model::SolutionGuess& stored = before.solutionGuess();
    if (stored.values.empty()) {
        setNote(QStringLiteral("原模型没有求解初值，无可迁移的平衡信息。"));
        return false;
    }
    try {
        const FormFindingOptions options = transferOptions(solveOptions);
        const SolverTables oldTables = FormFindingModelBuilder::build(before, options);
        const CasadiEquilibriumSystem oldSystem = CasadiEquilibriumSystemBuilder::build(oldTables);
        if (static_cast<int>(stored.values.size()) != oldSystem.unknownNumber
            || stored.dofNumber != oldSystem.dofNumber
            || stored.constraintNumber != oldSystem.constraintNumber) {
            setNote(QStringLiteral("原模型的求解初值与当前模型不匹配，未迁移。"));
            return false;
        }
        const Vector oldGuess = Eigen::Map<const Eigen::VectorXd>(stored.values.data(), oldSystem.unknownNumber);

        // 与求解器选初值相同的判据：初值的位置分量要与模型几何一致，才算已求解状态。
        Vector geometryDifference = oldGuess.head(oldSystem.dofNumber) - oldSystem.initialGuess.head(oldSystem.dofNumber);
        for (const auto& body : oldTables.bodyRecords) {
            if (body.solverType == kSingleBeamNodeSolverType && body.baseIndex >= 0
                && body.baseIndex + 6 <= oldSystem.dofNumber) {
                geometryDifference.segment(body.baseIndex + 3, 3).setZero();
            }
        }
        const double geometryScale = std::max(1.0, oldSystem.initialGuess.head(oldSystem.dofNumber).norm());
        if (geometryDifference.norm() / geometryScale > 1.0e-6) {
            setNote(QStringLiteral("原模型的求解初值与几何不一致（不是已求解状态），未迁移。"));
            return false;
        }

        const SolverTables newTables = FormFindingModelBuilder::build(*after, options);
        const CasadiEquilibriumSystem newSystem = CasadiEquilibriumSystemBuilder::build(newTables);
        const int dof = newSystem.dofNumber;
        const int constraints = newSystem.constraintNumber;
        Vector guess = newSystem.initialGuess;
        if (guess.size() != newSystem.unknownNumber || !newSystem.residualFunction) {
            setNote(QStringLiteral("新模型的方程组无效，未迁移。"));
            return false;
        }

        int carriedRotations = 0;
        for (const auto& body : newTables.bodyRecords) {
            if (body.solverType != kSingleBeamNodeSolverType || body.baseIndex < 0 || body.baseIndex + 6 > dof) {
                continue;
            }
            for (const auto& oldBody : oldTables.bodyRecords) {
                if (oldBody.nodeId == body.nodeId && oldBody.solverType == kSingleBeamNodeSolverType
                    && oldBody.baseIndex >= 0 && oldBody.baseIndex + 6 <= oldSystem.dofNumber) {
                    guess.segment(body.baseIndex + 3, 3) = oldGuess.segment(oldBody.baseIndex + 3, 3);
                    ++carriedRotations;
                    break;
                }
            }
        }

        if (constraints > 0) {
            // 力平衡行对乘子线性：r_f(q, λ) = r_f(q, 0) + A λ，A = ∂r_f/∂λ。
            // 最小二乘 (AᵀA + εI) λ = −Aᵀ r_f(q, 0)；冗余约束靠 ε 取小范数解。
            guess.tail(constraints).setZero();
            const Vector residualAtZero = newSystem.residualFunction(guess);
            SparseMatrix jacobian;
            if (newSystem.sparseJacobianFunction) {
                jacobian = newSystem.sparseJacobianFunction(guess);
            } else {
                jacobian = newSystem.jacobianFunction(guess).sparseView();
            }
            std::vector<Eigen::Triplet<double>> triplets;
            for (int column = dof; column < dof + constraints && column < jacobian.outerSize(); ++column) {
                for (SparseMatrix::InnerIterator it(jacobian, column); it; ++it) {
                    if (it.row() < dof) {
                        triplets.emplace_back(static_cast<int>(it.row()), column - dof, it.value());
                    }
                }
            }
            SparseMatrix lambdaBlock(dof, constraints);
            lambdaBlock.setFromTriplets(triplets.begin(), triplets.end());
            SparseMatrix normal = lambdaBlock.transpose() * lambdaBlock;
            double maxDiagonal = 0.0;
            for (int i = 0; i < constraints; ++i) {
                maxDiagonal = std::max(maxDiagonal, normal.coeff(i, i));
            }
            const double regularization = std::max(1.0e-30, 1.0e-12 * maxDiagonal);
            for (int i = 0; i < constraints; ++i) {
                normal.coeffRef(i, i) += regularization;
            }
            normal.makeCompressed();
            Eigen::SimplicialLDLT<SparseMatrix> solver(normal);
            if (solver.info() == Eigen::Success) {
                const Vector rhs = -(lambdaBlock.transpose() * residualAtZero.head(dof));
                const Vector lambda = solver.solve(rhs);
                if (solver.info() == Eigen::Success && lambda.allFinite()) {
                    guess.tail(constraints) = lambda;
                }
            }
        }

        std::vector<double> values(guess.data(), guess.data() + guess.size());
        after->setSolutionGuess(values, dof, constraints, newSystem.unknownNumber,
                                QStringLiteral("membrane_refinement"));
        const double residual = residualRmsNorm(newSystem.residualFunction(guess));
        setNote(QStringLiteral("已迁移求解初值：重估 %1 个约束乘子%2，初始残差 RMS %3。")
                    .arg(constraints)
                    .arg(carriedRotations > 0 ? QStringLiteral("、继承 %1 个梁节点转角").arg(carriedRotations) : QString())
                    .arg(residual, 0, 'e', 2));
        return true;
    } catch (const std::exception& error) {
        setNote(QStringLiteral("求解初值迁移失败：%1").arg(QString::fromLocal8Bit(error.what())));
        return false;
    } catch (...) {
        setNote(QStringLiteral("求解初值迁移失败。"));
        return false;
    }
}

} // namespace gt::analysis
