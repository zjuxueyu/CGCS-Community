#pragma once

#include <limits>
#include <memory>
#include <vector>

#include <QString>

#include "analysis/FormFindingTypes.h"
#include "math/LinearAlgebra.h"

namespace gt::analysis {

struct SensitivitySparseSolveCache {
    Eigen::SparseLU<gt::math::SparseMatrix> lu;
    int rows = 0;
    int cols = 0;
    int nonZeros = 0;
    bool factorized = false;
};

struct SensitivityParameter {
    QString kind;
    int targetId = 0;
    QString component;
    double baseValue = std::numeric_limits<double>::quiet_NaN();
};

struct SensitivityResponse {
    QString kind;
    int targetId = 0;
    QString component;
};

struct SensitivityOptions {
    QString linearSolveMethod = QStringLiteral("cod");
    double rankTolerance = 1.0e-10;
    double residualWarningTolerance = 1.0e-5;
    double sparseSolveResidualTolerance = 1.0e-8;
    bool useSparseSolve = false;
    std::shared_ptr<SensitivitySparseSolveCache> sparseSolveCache;
};

struct SensitivityResult {
    std::vector<SensitivityParameter> parameters;
    std::vector<SensitivityResponse> responses;
    gt::math::Vector parameterValues;
    gt::math::Vector baseResponses;
    gt::math::Matrix responseSensitivity;
    gt::math::Matrix responseStateSensitivity;
    gt::math::Matrix responseExplicitSensitivity;
    gt::math::Matrix stateSensitivity;
    gt::math::Vector baseResidual;
    double baseResidualNorm = 0.0;
    double jacobianConditionEstimate = 0.0;
    double parametricBuildTimeMs = 0.0;
    double derivativeEvalTimeMs = 0.0;
    double sparseJacobianBuildTimeMs = 0.0;
    double linearSolveTimeMs = 0.0;
    QString linearSolveMethod;
    int dofNumber = 0;
    int constraintNumber = 0;
    int unknownNumber = 0;
    bool success = false;
    std::vector<QString> warnings;
};

class SensitivityAnalysisService {
public:
    static SensitivityResult analyze(const FormFindingResult& baseResult,
                                     const std::vector<SensitivityParameter>& parameters,
                                     const std::vector<SensitivityResponse>& responses,
                                     const SensitivityOptions& options = SensitivityOptions());
};

} // namespace gt::analysis
