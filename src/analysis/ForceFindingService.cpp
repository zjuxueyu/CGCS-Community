#include "analysis/ForceFindingService.h"

namespace {

bool emitStatus(const gt::analysis::ForceFindingOptions& options,
                const QString& stage,
                const QString& message) {
    if (!options.statusCallback) {
        return false;
    }
    try {
        return options.statusCallback(stage, message);
    } catch (...) {
        return false;
    }
}

} // namespace

namespace gt::analysis {

ForceFindingResult ForceFindingService::run(const gt::model::GuiModel& guiModel,
                                            const FormFindingOptions& formFindingOptions,
                                            const ForceFindingOptions& options) {
    const SolverTables tables = FormFindingModelBuilder::build(guiModel, formFindingOptions);
    return runInternal(tables, &guiModel, options);
}

ForceFindingResult ForceFindingService::run(const SolverTables& tables,
                                            const ForceFindingOptions& options) {
    return runInternal(tables, nullptr, options);
}

ForceFindingResult ForceFindingService::runInternal(const SolverTables& tables,
                                                    const gt::model::GuiModel* guiModel,
                                                    const ForceFindingOptions& options) {
    if (emitStatus(options,
                   QStringLiteral("building_equilibrium_matrix"),
                   QStringLiteral("Building equilibrium matrix..."))) {
        return ForceFindingResult();
    }
    const ForceFindingMatrixData matrixData = ForceFindingMatrixBuilder::build(tables, guiModel, options);

    if (emitStatus(options,
                   QStringLiteral("computing_svd"),
                   QStringLiteral("Computing singular value decomposition..."))) {
        return ForceFindingResult();
    }
    const ForceFindingNullspaceResult nullspaceResult =
        ForceFindingNullspaceSolver::solve(matrixData.AEffective, matrixData.C, options);

    ForceFindingResult result;
    result.tables = tables;
    result.A = matrixData.A;
    result.AEffective = nullspaceResult.projectedMatrix;
    result.C = matrixData.C;
    result.equilibriumMatrix = matrixData.equilibriumMatrix;
    result.singularValues = nullspaceResult.singularValues;
    result.rank = nullspaceResult.rank;
    result.nullity = nullspaceResult.nullity;
    result.nullspaceBasis = nullspaceResult.nullspaceBasis;
    if (matrixData.groupMap.rows() > 0
        && matrixData.groupMap.cols() == nullspaceResult.forceModes.rows()) {
        result.forceModes = matrixData.groupMap * nullspaceResult.forceModes;
    } else {
        result.forceModes = nullspaceResult.forceModes;
    }
    result.lambdaModes = nullspaceResult.lambdaModes;
    result.modeResidualNorms = nullspaceResult.modeResidualNorms;
    result.constraintRank = nullspaceResult.constraintRank;
    result.memberElementIds = matrixData.memberElementIds;
    result.memberTypes = matrixData.memberTypes;
    result.memberCount = matrixData.memberCount;
    result.effectiveMemberCount = matrixData.effectiveMemberCount;
    result.constraintEquationCount = matrixData.constraintEquationCount;
    result.hasSelfStress = result.nullity > 0;
    result.derivativeBackend = QStringLiteral("fixed_geometry_linearized");
    result.options = options;
    emitStatus(options,
               QStringLiteral("completed"),
               QStringLiteral("Force-finding completed."));
    return result;
}

} // namespace gt::analysis
