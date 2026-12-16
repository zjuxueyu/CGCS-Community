#pragma once

#include <functional>

#include "analysis/ForceFindingTypes.h"

namespace gt::model {
class GuiModel;
}

namespace gt::analysis {

struct InitialLagrangeEstimateOptions {
    double singularTolerance = 1.0e-8;
    std::function<void(const QString& stage, double elapsedMs)> stageCallback;
};

struct InitialLagrangeEstimateResult {
    bool success = false;
    QString message;
    gt::math::Vector initialState;
    gt::math::Vector lambda;
    gt::math::Vector memberForces;
    gt::math::Vector generalizedInternalForce;
    gt::math::Vector generalizedExternalForce;
    gt::math::Vector residual;
    int dofNumber = 0;
    int constraintNumber = 0;
    int unknownNumber = 0;
    int constraintRank = 0;
    int constraintNullity = 0;
    double residualNorm = 0.0;
    double relativeResidual = 0.0;
    double lambdaNorm = 0.0;
    double buildTablesTimeMs = 0.0;
    double buildSystemTimeMs = 0.0;
    double residualEvalTimeMs = 0.0;
    double jacobianEvalTimeMs = 0.0;
    double elementResponseTimeMs = 0.0;
    double externalForceTimeMs = 0.0;
    double pseudoinverseTimeMs = 0.0;
    double totalTimeMs = 0.0;
};

class InitialLagrangeEstimator {
public:
    static InitialLagrangeEstimateResult estimate(const gt::model::GuiModel& guiModel,
                                                  const FormFindingOptions& formFindingOptions,
                                                  const InitialLagrangeEstimateOptions& options = InitialLagrangeEstimateOptions());
};

} // namespace gt::analysis
