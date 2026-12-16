#pragma once

#include <functional>

#include <QString>

#include "analysis/FormFindingTypes.h"
#include "math/LinearAlgebra.h"

namespace gt::analysis {

struct StabilityReferenceConstraintInfo {
    bool applied = false;
    QString mode;
    std::vector<int> selectedNodeIds;
    int selectedElementRow = 0;
    gt::math::Matrix addedRows;
};

struct StabilityAnalysisProgress {
    QString stageKey;
    QString message;
    int step = 0;
    int totalSteps = 0;
    double progress = 0.0;
};

using StabilityProgressCallback = std::function<bool(const StabilityAnalysisProgress&)>;

struct StabilityAnalysisOptions {
    double stabilityDifferenceStep = 1.0e-7;
    double eigenvalueTolerance = 1.0e-6;
    int eigenvalueCount = 10;
    QString eigenSolver = QStringLiteral("spectra");
    int maxEigenIterations = 200;
    double eigenResidualTolerance = 1.0e-8;
    bool useEigenJacobiPreconditioner = true;
    bool fallbackToDenseEigenSolver = true;
    bool forceZeroLagrangeMultipliers = false;
    bool storeDenseDiagnosticMatrices = false;
    StabilityProgressCallback progressCallback;
};

struct StabilityAnalysisResult {
    gt::math::Matrix nodeTable;
    gt::math::Matrix elementTable;
    gt::math::Matrix loadTable;
    gt::math::Matrix momentLoadTable;
    gt::math::Matrix constraintTable;
    StabilityReferenceConstraintInfo referenceConstraintInfo;
    gt::math::Vector equilibriumState;
    gt::math::Vector lagrangeMultipliers;
    gt::math::Matrix constraintSpace;
    gt::math::Matrix energyMatrix;
    gt::math::Matrix lagrangianHessian;
    gt::math::Matrix projectedEnergyMatrix;
    gt::math::Vector stabilityEigenvalues;
    gt::math::Vector allStabilityEigenvalues;
    gt::math::Vector eigenResidualNorms;
    gt::math::Matrix modeVectorsReduced;
    gt::math::Matrix modeVectors;
    std::vector<gt::math::Matrix> deformedNodeTables;
    double minStabilityEigenvalue = std::numeric_limits<double>::quiet_NaN();
    int nullity = 0;
    QString classification = QStringLiteral("undetermined");
    QString eigenSolverUsed = QStringLiteral("dense");
    bool hasCompleteEigenSpectrum = false;
    bool eigenSolveConverged = false;
    int eigenIterations = 0;
    int convergedEigenvalueCount = 0;
    int dofNumber = 0;
    int constraintNumber = 0;
    int unknownNumber = 0;
};

class StabilityAnalysisService {
public:
    static StabilityAnalysisResult analyze(const SolverTables& inputTables,
                                           const gt::math::Vector& equilibriumState = gt::math::Vector::Zero(0),
                                           const StabilityAnalysisOptions& options = StabilityAnalysisOptions());
};

} // namespace gt::analysis
