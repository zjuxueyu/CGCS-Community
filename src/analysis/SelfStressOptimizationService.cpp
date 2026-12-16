#include "analysis/SelfStressOptimizationService.h"

#include "util/ExceptionText.h"

#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <unordered_map>

namespace {

using gt::analysis::ForceFindingResult;
using gt::analysis::SelfStressOptimizationMetrics;
using gt::analysis::SelfStressOptimizationOptions;
using gt::analysis::SelfStressOptimizationResult;
using gt::math::Matrix;
using gt::math::Vector;

std::vector<QString> memberRolesForIds(const gt::model::GuiModel& guiModel,
                                       const std::vector<int>& memberElementIds) {
    std::vector<QString> roles;
    roles.reserve(memberElementIds.size());
    for (int elementId : memberElementIds) {
        const gt::model::Element* element = guiModel.findElement(elementId);
        roles.push_back(element != nullptr ? element->role.trimmed().toLower() : QString());
    }
    return roles;
}

std::vector<int> memberTypesForIds(const gt::model::GuiModel& guiModel,
                                   const std::vector<int>& memberElementIds) {
    std::vector<int> types;
    types.reserve(memberElementIds.size());
    for (int elementId : memberElementIds) {
        const gt::model::Element* element = guiModel.findElement(elementId);
        types.push_back(element != nullptr ? element->analysisType : -1);
    }
    return types;
}

std::vector<int> cableIdsForRoles(const std::vector<int>& memberElementIds,
                                  const std::vector<QString>& memberRoles) {
    std::vector<int> cableElementIds;
    cableElementIds.reserve(memberElementIds.size());
    for (int idx = 0; idx < static_cast<int>(memberElementIds.size()) && idx < static_cast<int>(memberRoles.size()); ++idx) {
        if (!memberRoles[static_cast<std::size_t>(idx)].compare(QStringLiteral("strut"), Qt::CaseInsensitive) == 0) {
            cableElementIds.push_back(memberElementIds[static_cast<std::size_t>(idx)]);
        }
    }
    return cableElementIds;
}

double currentLengthForElement(const gt::model::GuiModel& guiModel,
                               const gt::model::Element& element) {
    return guiModel.sequenceLength(element.subnodeIds);
}

double initialLengthFromForce(double currentLength,
                              double axialRigidity,
                              double forceValue) {
    const double denominator = axialRigidity + forceValue;
    if (!std::isfinite(currentLength) || !std::isfinite(axialRigidity) || !std::isfinite(forceValue)
        || currentLength <= 0.0 || axialRigidity <= 0.0 || denominator <= 0.0) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return axialRigidity * currentLength / denominator;
}

Vector normalizedMode(const Vector& input) {
    const double normValue = input.norm();
    if (!std::isfinite(normValue) || normValue <= 1.0e-12) {
        return input;
    }
    return input / normValue;
}

double directionObjective(const Vector& alphaValue,
                          const Matrix& forceModes,
                          const Matrix& lambdaModes,
                          const SelfStressOptimizationOptions& options) {
    if (alphaValue.size() <= 0) {
        return 1.0e12;
    }

    Vector alpha = normalizedMode(alphaValue);
    if (alpha.norm() <= 1.0e-12) {
        return 1.0e12;
    }

    const Vector memberForce = forceModes * alpha;
    if (memberForce.size() <= 0) {
        return 1.0e12;
    }

    const double maxAbsForce = memberForce.cwiseAbs().maxCoeff();
    if (!std::isfinite(maxAbsForce) || maxAbsForce <= 1.0e-12) {
        return 1.0e12;
    }

    const Vector normalizedForce = memberForce / maxAbsForce;
    const Vector centeredForce = normalizedForce.array() - normalizedForce.mean();
    const Vector negativePart = (-normalizedForce.array()).max(0.0);
    const double lambdaNormValue =
        lambdaModes.size() > 0 ? (lambdaModes * alpha).squaredNorm() : 0.0;

    return centeredForce.squaredNorm()
           + std::max(0.0, options.positiveForceBiasWeight) * negativePart.squaredNorm()
           + std::max(0.0, options.constraintForceWeight) * lambdaNormValue
           + std::max(0.0, options.regularizationWeight) * alpha.squaredNorm();
}

Vector chooseDirection(const Matrix& forceModes,
                       const Matrix& lambdaModes,
                       const SelfStressOptimizationOptions& options) {
    const int modeCount = static_cast<int>(forceModes.cols());
    if (modeCount <= 0) {
        return Vector::Zero(0);
    }
    if (modeCount == 1) {
        return Vector::Ones(1);
    }

    const Matrix centeredModes = forceModes.rowwise() - forceModes.colwise().mean();
    Matrix gramMatrix = centeredModes.transpose() * centeredModes;
    gramMatrix += std::max(options.regularizationWeight, 1.0e-12) * Matrix::Identity(modeCount, modeCount);
    gramMatrix = 0.5 * (gramMatrix + gramMatrix.transpose());

    Eigen::SelfAdjointEigenSolver<Matrix> eigSolver(gramMatrix);
    if (eigSolver.info() != Eigen::Success || eigSolver.eigenvectors().cols() <= 0) {
        return Vector::Ones(modeCount);
    }

    Vector bestAlpha = eigSolver.eigenvectors().col(0);
    if (bestAlpha.norm() <= 1.0e-12) {
        bestAlpha = Vector::Ones(modeCount);
    }
    bestAlpha = normalizedMode(bestAlpha);

    double bestObjective = directionObjective(bestAlpha, forceModes, lambdaModes, options);
    for (int idx = 0; idx < modeCount; ++idx) {
        const Vector candidate = normalizedMode(eigSolver.eigenvectors().col(idx));
        const double objective = directionObjective(candidate, forceModes, lambdaModes, options);
        if (objective < bestObjective) {
            bestObjective = objective;
            bestAlpha = candidate;
        }
    }

    const double mirroredObjective = directionObjective(-bestAlpha, forceModes, lambdaModes, options);
    if (mirroredObjective < bestObjective) {
        bestAlpha = -bestAlpha;
    }

    return bestAlpha;
}

SelfStressOptimizationMetrics buildMetrics(const Vector& memberForce,
                                           const Vector& lambdaVector,
                                           const Vector& alpha) {
    SelfStressOptimizationMetrics metrics;
    if (memberForce.size() <= 0) {
        return metrics;
    }

    const Vector absForce = memberForce.cwiseAbs();
    const Vector centeredForce = memberForce.array() - memberForce.mean();
    const Vector negativePart = (-memberForce.array()).max(0.0);

    metrics.meanElementForce = memberForce.mean();
    metrics.meanAbsElementForce = absForce.mean();
    metrics.stdElementForce = std::sqrt(centeredForce.squaredNorm() / static_cast<double>(memberForce.size()));
    metrics.maxAbsElementForce = absForce.maxCoeff();
    metrics.constraintForceNorm = lambdaVector.norm();
    metrics.modeCoefficientNorm = alpha.norm();
    metrics.uniformityResidualNorm = centeredForce.norm();
    metrics.positiveForceRatio =
        static_cast<double>((memberForce.array() > 0.0).count()) / static_cast<double>(memberForce.size());
    metrics.negativeForceNorm = negativePart.norm();
    return metrics;
}

Vector reorderLambdaForFormFinding(const Matrix& constraintTable,
                                   const Vector& lambdaVector) {
    if (lambdaVector.size() <= 0 || constraintTable.rows() <= 0) {
        return lambdaVector;
    }

    auto equationCountForType = [](int type) {
        switch (type) {
        case 1: return 1;
        case 2: return 6;
        case 3: return 3;
        case 4: return 5;
        case 5: return 7;
        default: return 0;
        }
    };

    std::vector<std::vector<int>> rowRanges(static_cast<std::size_t>(constraintTable.rows()));
    int rawCursor = 0;
    for (int row = 0; row < constraintTable.rows(); ++row) {
        const int count = equationCountForType(static_cast<int>(std::llround(constraintTable(row, 1))));
        rowRanges[static_cast<std::size_t>(row)].reserve(count);
        for (int idx = 0; idx < count; ++idx) {
            rowRanges[static_cast<std::size_t>(row)].push_back(rawCursor++);
        }
    }

    if (rawCursor != lambdaVector.size()) {
        return lambdaVector;
    }

    std::vector<int> groupedOrder;
    groupedOrder.reserve(static_cast<std::size_t>(rawCursor));
    const std::array<int, 5> typeOrder = {1, 2, 3, 4, 5};
    for (int targetType : typeOrder) {
        for (int row = 0; row < constraintTable.rows(); ++row) {
            if (static_cast<int>(std::llround(constraintTable(row, 1))) == targetType) {
                const auto& range = rowRanges[static_cast<std::size_t>(row)];
                groupedOrder.insert(groupedOrder.end(), range.begin(), range.end());
            }
        }
    }
    if (static_cast<int>(groupedOrder.size()) != lambdaVector.size()) {
        return lambdaVector;
    }

    std::vector<int> rawPositionByEquation(static_cast<std::size_t>(rawCursor), -1);
    for (int idx = 0; idx < rawCursor; ++idx) {
        rawPositionByEquation[static_cast<std::size_t>(idx)] = idx;
    }

    Vector reordered = Vector::Zero(lambdaVector.size());
    for (int idx = 0; idx < static_cast<int>(groupedOrder.size()); ++idx) {
        const int rawIdx = rawPositionByEquation[static_cast<std::size_t>(groupedOrder[static_cast<std::size_t>(idx)])];
        if (rawIdx >= 0 && rawIdx < lambdaVector.size()) {
            reordered(idx) = lambdaVector(rawIdx);
        }
    }
    return reordered;
}

QString roleFromForceSign(double forceValue, const gt::model::Element& element) {
    if (forceValue < 0.0 && element.subnodeIds.size() == 2) {
        return QStringLiteral("Strut");
    }
    return QStringLiteral("Cable");
}

} // namespace

namespace gt::analysis {

SelfStressOptimizationResult SelfStressOptimizationService::optimize(
    const gt::model::GuiModel& guiModel,
    const ForceFindingResult& forceFindingResult,
    const SelfStressOptimizationOptions& options) {
    Q_UNUSED(guiModel);

    SelfStressOptimizationResult result;
    result.options = options;
    result.memberElementIds = forceFindingResult.memberElementIds;
    result.memberRoles = memberRolesForIds(guiModel, result.memberElementIds);
    result.memberTypes = memberTypesForIds(guiModel, result.memberElementIds);
    result.cableElementIds = cableIdsForRoles(result.memberElementIds, result.memberRoles);

    if (!forceFindingResult.hasSelfStress
        || forceFindingResult.forceModes.rows() <= 0
        || forceFindingResult.forceModes.cols() <= 0) {
        result.designUpdateMessage = QStringLiteral("No physical self-stress mode is available.");
        return result;
    }

    const Vector directionAlpha = chooseDirection(forceFindingResult.forceModes,
                                                  forceFindingResult.lambdaModes,
                                                  options);
    if (directionAlpha.size() <= 0) {
        result.designUpdateMessage = QStringLiteral("Unable to determine a self-stress direction.");
        return result;
    }

    Vector directionMemberForce = forceFindingResult.forceModes * directionAlpha;
    double maxAbsForce = directionMemberForce.cwiseAbs().maxCoeff();
    if (!std::isfinite(maxAbsForce) || maxAbsForce <= 1.0e-12) {
        result.designUpdateMessage = QStringLiteral("The self-stress direction is not scalable.");
        return result;
    }

    double dominantSign = directionMemberForce.sum();
    if (std::abs(dominantSign) <= 1.0e-12) {
        Eigen::Index maxIdx = 0;
        directionMemberForce.cwiseAbs().maxCoeff(&maxIdx);
        dominantSign = directionMemberForce(maxIdx);
    }
    if (dominantSign < 0.0) {
        directionMemberForce = -directionMemberForce;
    }

    maxAbsForce = directionMemberForce.cwiseAbs().maxCoeff();
    const double scaleFactor = options.targetElementForce / maxAbsForce;

    result.alpha = scaleFactor * (dominantSign < 0.0 ? -directionAlpha : directionAlpha);
    result.memberForceVector = scaleFactor * directionMemberForce;
    if (forceFindingResult.lambdaModes.cols() == result.alpha.size()) {
        result.lambdaVector = forceFindingResult.lambdaModes * result.alpha;
    } else {
        result.lambdaVector = Vector::Zero(0);
    }
    result.metrics = buildMetrics(result.memberForceVector, result.lambdaVector, result.alpha);
    result.designUpdateMessage = QStringLiteral("Optimization result computed.");
    return result;
}

bool SelfStressOptimizationService::applyToModel(gt::model::GuiModel& guiModel,
                                                 SelfStressOptimizationResult& result,
                                                 QString* errorMessage) {
    const SelfStressOptimizationOptions& options = result.options;

    if (result.memberElementIds.empty()
        || result.memberForceVector.size() != static_cast<int>(result.memberElementIds.size())) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Force optimization result is incomplete.");
        }
        return false;
    }

    int updatedCount = 0;
    int convertedType0Count = 0;

    for (int memberIdx = 0; memberIdx < static_cast<int>(result.memberElementIds.size()); ++memberIdx) {
        const int elementId = result.memberElementIds[static_cast<std::size_t>(memberIdx)];
        const gt::model::Element* element = guiModel.findElement(elementId);
        if (element == nullptr) {
            continue;
        }

        const double targetForce = result.memberForceVector(memberIdx);
        const double currentLength = currentLengthForElement(guiModel, *element);
        if (!std::isfinite(currentLength) || currentLength <= 0.0) {
            continue;
        }

        int targetAnalysisType = element->analysisType;
        double targetRestLength = element->restLength;
        double targetForceValue = element->forceValue;
        QString targetRole = element->role;

        if (options.updateInitialLengths && element->stiffness > 0.0) {
            const double computedRestLength =
                initialLengthFromForce(currentLength, element->stiffness, targetForce);
            if (!std::isfinite(computedRestLength) || computedRestLength <= 0.0) {
                continue;
            }
            targetRestLength = computedRestLength;
            targetForceValue = targetForce;
            if (element->analysisType == 0) {
                targetAnalysisType = 1;
                ++convertedType0Count;
            }
        } else if (options.updateType0ForceValues && element->analysisType == 0) {
            targetForceValue = targetForce;
        }

        if (options.updateDisplayRoleFromForceSign) {
            targetRole = roleFromForceSign(targetForce, *element);
        }

        if (!guiModel.updateElement(elementId,
                                    targetAnalysisType,
                                    targetRole,
                                    element->stiffness,
                                    targetRestLength,
                                    targetForceValue,
                                    element->rhoOverE)) {
            continue;
        }
        ++updatedCount;
    }

    if (options.writeSolutionGuess) {
        try {
            const gt::analysis::SolverTables tables =
                gt::analysis::FormFindingModelBuilder::build(guiModel, gt::analysis::FormFindingOptions());
            const gt::analysis::CasadiEquilibriumSystem system =
                gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);

            if (system.unknownNumber >= system.constraintNumber
                && result.lambdaVector.size() == system.constraintNumber) {
                std::vector<double> guessValues(static_cast<std::size_t>(system.unknownNumber), 0.0);
                for (int idx = 0; idx < system.initialGuess.size() && idx < system.unknownNumber; ++idx) {
                    guessValues[static_cast<std::size_t>(idx)] = system.initialGuess(idx);
                }
                const Vector reorderedLambda = reorderLambdaForFormFinding(tables.constraintTable, result.lambdaVector);
                for (int idx = 0; idx < system.constraintNumber; ++idx) {
                    guessValues[static_cast<std::size_t>(system.dofNumber + idx)] =
                        idx < reorderedLambda.size() ? reorderedLambda(idx) : 0.0;
                }
                guiModel.setSolutionGuess(guessValues,
                                          system.dofNumber,
                                          system.constraintNumber,
                                          system.unknownNumber,
                                          QStringLiteral("force_optimization"));
                result.solutionGuess = guiModel.solutionGuess();
            }
        } catch (const std::exception& ex) {
            result.designUpdateMessage +=
                QStringLiteral(" Solution guess update skipped: %1")
                    .arg(gt::util::decodeExceptionText(ex.what()));
        } catch (...) {
            result.designUpdateMessage +=
                QStringLiteral(" Solution guess update skipped: unknown exception.");
        }
    }

    result.updatedElementCount = updatedCount;
    result.convertedType0Count = convertedType0Count;
    result.designUpdateApplied = true;
    result.designUpdateMessage =
        QStringLiteral("Model updated to design values. Updated elements: %1. Converted type0 to type1: %2.")
            .arg(updatedCount)
            .arg(convertedType0Count);
    return true;
}

} // namespace gt::analysis
