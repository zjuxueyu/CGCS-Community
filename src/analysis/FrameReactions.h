#pragma once

#include "analysis/FormFindingTypes.h"
#include <map>

namespace gt::analysis {

// Same order as CasadiEquilibriumSystemBuilder. A prescribed coordinate
// contributes +lambda * (q-target) to the potential, so -lambda is the
// actuator or support force on the structure. Never infer it from residuals.
inline std::vector<FrameForce> frameReactions(const SolverTables& tables,
                                              const gt::math::Vector& solution, int dofs) {
    const auto& rows = tables.constraintTable;
    if (dofs <= 0 || solution.size() <= dofs || rows.cols() < 4) return {};
    using Kind = FrameForce::Kind;
    std::vector<FrameForce> out;
    std::map<std::pair<int,Kind>, std::size_t> supports;
    auto site = [&](int solverId) {
        return solverId > 0 && solverId <= int(tables.solverNodeToSubnodeId.size())
             ? tables.solverNodeToSubnodeId[solverId-1] : 0;
    };
    int offset = dofs;
    for (int i = 0; i < rows.rows(); ++i) {
        const int type = int(rows(i,1));
        constexpr int sizes[] = {0,1,6,3,5,7,1,1};
        if (type < 1 || type > 7 || offset + sizes[type] > solution.size()) return {};
        const int node = site(int(rows(i,2)));
        if (type == 1 && node > 0) {
            const int axis = int(rows(i,3)) - 1;
            if (axis < 0 || axis > 5) return {};
            const auto kind = axis < 3 ? Kind::Support : Kind::SupportMoment;
            auto [pos, inserted] = supports.emplace(std::make_pair(node,kind), out.size());
            if (inserted) out.push_back({kind,node});
            out[pos->second].value[axis%3] -= solution[offset];
        } else if (type == 6 || type == 7) {
            // Transient prescribed joint coordinate. Store its row number
            // because the solver constraint rows need not equal GUI ids.
            FrameForce force{type == 6 ? Kind::JointTorque : Kind::JointForce,node,i+1};
            force.value.x() = -solution[offset];
            out.push_back(force);
        }
        offset += sizes[type];
    }
    return out;
}

} // namespace gt::analysis
