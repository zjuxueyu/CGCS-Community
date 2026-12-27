#pragma once

#include <functional>
#include <vector>

#include <QString>

#include "analysis/FormFindingTypes.h"
#include "math/LinearAlgebra.h"

namespace gt::analysis {

struct ModalMassOptions {
    QString massModel = QStringLiteral("consistent");
    bool buildDynamics = false;
    bool enableJointMotors = false;
    QJsonObject robotDynamics;
};

struct ModalMassSystem {
    int dofNumber = 0;
    int solverNodeCount = 0;
    // h = d(T_v)/dq v - T_q - Qmotor. Tangent excludes M(q)*da/dq.
    std::function<gt::math::Vector(const gt::math::Vector&, const gt::math::Vector&,
        const gt::math::Vector&, double time, double dvDq, gt::math::SparseMatrix*)> velocityBias;
    std::function<gt::math::Matrix(const gt::math::Vector&, const gt::math::Vector&, double)> motorResponse;
    // Row 0 is current spring length, row 1 its rate. Columns follow ascending line row.
    std::function<gt::math::Matrix(const gt::math::Vector&, const gt::math::Vector&)> springResponse;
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
