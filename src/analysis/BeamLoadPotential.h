#pragma once

#include "analysis/FormFindingTypes.h"
#include <casadi/casadi.hpp>
#include <cmath>
#include <map>
#include <unordered_map>

namespace gt::analysis {

inline casadi::SX beamMomentLoadPotential(
    const SolverTables& tables, const casadi::SX& state,
    casadi::SX (*rotationIncrement)(const casadi::SX&, int)) {
    struct NodalLoad {
        gt::math::Vector3 referenceMoment = gt::math::Vector3::Zero();
        gt::math::Matrix3 weight = gt::math::Matrix3::Zero();
    };
    std::map<int, NodalLoad> loads;
    const auto& moments = tables.momentLoadTable;
    if (moments.rows() > 0 && moments.cols() >= 4) {
        std::unordered_map<int, int> bases;
        for (const auto& body : tables.bodyRecords) {
            if ((body.solverType != 3 && body.solverType != 6) || body.baseIndex < 0) continue;
            for (int id : body.solverNodeIds) bases.emplace(id, body.baseIndex);
        }
        for (int i = 0; i < moments.rows(); ++i) {
            const auto it = bases.find(static_cast<int>(std::llround(moments(i, 0))));
            if (it != bases.end()) loads[it->second].referenceMoment += moments.block<1, 3>(i, 1).transpose();
        }
    }
    // A uniform dead load contributes -q L²/12 · (Ri - Rj) ex to the potential.
    // Accumulate by rotational DOFs, including ends carried by a common rigid body.
    for (const auto& beam : tables.beamElementRecords) {
        if (beam.distributedLoadWeight.isZero(0.0) || beam.startBaseIndex < 0 || beam.endBaseIndex < 0) continue;
        const gt::math::Vector3 axis = (beam.referenceEnd - beam.referenceStart).normalized();
        const gt::math::Matrix3 weight = beam.distributedLoadWeight * axis.transpose();
        loads[beam.startBaseIndex].weight += weight;
        loads[beam.endBaseIndex].weight -= weight;
    }
    casadi::SX energy = 0.0;
    for (const auto& [base, load] : loads) {
        const auto& weight = load.weight;
        // The reference table already includes ex × (q L²/12). Only independent
        // nodal moments retain the linear work term.
        const gt::math::Vector3 distributed(weight(2, 1) - weight(1, 2),
                                            weight(0, 2) - weight(2, 0),
                                            weight(1, 0) - weight(0, 1));
        const gt::math::Vector3 independent = load.referenceMoment - distributed;
        for (int d = 0; d < 3; ++d) {
            if (independent(d) != 0.0) energy -= state(base + 3 + d) * independent(d);
        }
        if (weight.isZero(0.0)) continue;
        const casadi::SX rotation = rotationIncrement(state, base);
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                if (weight(row, col) != 0.0) {
                    energy -= weight(row, col) * (rotation(row, col) - (row == col ? 1.0 : 0.0));
                }
            }
        }
    }
    return energy;
}

}
