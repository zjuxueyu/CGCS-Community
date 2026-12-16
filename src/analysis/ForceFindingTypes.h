#pragma once

#include <QString>

#include <functional>
#include <vector>

#include "analysis/FormFindingTypes.h"

namespace gt::analysis {

struct ForceFindingOptions {
    int precisionDigits = 8;
    double singularTolerance = 1.0e-6;
    QString modeNormalization = QStringLiteral("max_abs");
    bool useElementGroups = false;
    std::function<bool(const QString& stage, const QString& message)> statusCallback;
};

struct ForceFindingMatrixData {
    gt::math::Matrix A;
    gt::math::Matrix AEffective;
    gt::math::Matrix C;
    gt::math::Matrix equilibriumMatrix;
    gt::math::Matrix groupMap;
    std::vector<int> memberElementIds;
    std::vector<int> memberTypes;
    int memberCount = 0;
    int effectiveMemberCount = 0;
    int constraintEquationCount = 0;
};

struct ForceFindingNullspaceResult {
    gt::math::Vector singularValues;
    int rank = 0;
    int nullity = 0;
    gt::math::Matrix nullspaceBasis;
    gt::math::Matrix forceModes;
    gt::math::Matrix lambdaModes;
    gt::math::Vector modeResidualNorms;
    int constraintRank = 0;
    gt::math::Matrix projectedMatrix;
    gt::math::Matrix pseudoinverseC;
};

struct ForceFindingResult {
    SolverTables tables;
    gt::math::Matrix A;
    gt::math::Matrix AEffective;
    gt::math::Matrix C;
    gt::math::Matrix equilibriumMatrix;
    gt::math::Vector singularValues;
    int rank = 0;
    int nullity = 0;
    gt::math::Matrix nullspaceBasis;
    gt::math::Matrix forceModes;
    gt::math::Matrix lambdaModes;
    gt::math::Vector modeResidualNorms;
    int constraintRank = 0;
    std::vector<int> memberElementIds;
    std::vector<int> memberTypes;
    int memberCount = 0;
    int effectiveMemberCount = 0;
    int constraintEquationCount = 0;
    bool hasSelfStress = false;
    QString derivativeBackend = QStringLiteral("casadi_native");
    ForceFindingOptions options;
};

} // namespace gt::analysis
