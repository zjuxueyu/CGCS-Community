#pragma once

#include <functional>
#include <vector>

#include <QString>

#include "analysis/FormFindingTypes.h"
#include "math/LinearAlgebra.h"

namespace gt::analysis {

struct ModalMassOptions {
    QString massModel = QStringLiteral("consistent");
};

struct ModalMassSystem {
    int dofNumber = 0;
    int solverNodeCount = 0;
    QString derivativeBackend = QStringLiteral("casadi_modal_mass");
    std::vector<QString> warnings;
    std::function<gt::math::Matrix(const gt::math::Vector&)> massMatrixFunction;
    std::function<gt::math::SparseMatrix(const gt::math::Vector&)> sparseMassMatrixFunction;
};

class ModalMassMatrixBuilder {
public:
    static ModalMassSystem build(const SolverTables& tables,
                                 const ModalMassOptions& options = ModalMassOptions());
};

} // namespace gt::analysis
