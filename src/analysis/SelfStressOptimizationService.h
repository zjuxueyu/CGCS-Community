#pragma once

#include <QString>

#include "analysis/ForceFindingTypes.h"
#include "model/GuiModel.h"

namespace gt::analysis {

struct SelfStressOptimizationOptions {
    double targetElementForce = 100.0;
    double constraintForceWeight = 0.0;
    double regularizationWeight = 1.0e-8;
    double positiveForceBiasWeight = 1.0;
    bool updateInitialLengths = true;
    bool updateType0ForceValues = true;
    bool updateDisplayRoleFromForceSign = false;
    bool writeSolutionGuess = true;
};

struct SelfStressOptimizationMetrics {
    double meanElementForce = 0.0;
    double meanAbsElementForce = 0.0;
    double stdElementForce = 0.0;
    double maxAbsElementForce = 0.0;
    double constraintForceNorm = 0.0;
    double modeCoefficientNorm = 0.0;
    double uniformityResidualNorm = 0.0;
    double positiveForceRatio = 0.0;
    double negativeForceNorm = 0.0;
};

struct SelfStressOptimizationResult {
    SelfStressOptimizationOptions options;
    gt::math::Vector alpha;
    gt::math::Vector memberForceVector;
    gt::math::Vector lambdaVector;
    SelfStressOptimizationMetrics metrics;
    std::vector<int> memberElementIds;
    std::vector<int> cableElementIds;
    std::vector<QString> memberRoles;
    std::vector<int> memberTypes;
    int updatedElementCount = 0;
    int convertedType0Count = 0;
    gt::model::SolutionGuess solutionGuess;
    bool designUpdateApplied = false;
    QString designUpdateMessage;
};

class SelfStressOptimizationService {
public:
    static SelfStressOptimizationResult optimize(const gt::model::GuiModel& guiModel,
                                                 const ForceFindingResult& forceFindingResult,
                                                 const SelfStressOptimizationOptions& options = SelfStressOptimizationOptions());

    static bool applyToModel(gt::model::GuiModel& guiModel,
                             SelfStressOptimizationResult& result,
                             QString* errorMessage = nullptr);
};

} // namespace gt::analysis
