#pragma once
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DynamicAnalysisTypes.h"

namespace gt::analysis {
// First variations of prescribed rest lengths. Each column specifies one independent
// displacement-time perturbation, in metres, using the normal cable schedule format.
// The callback is invoked only at accepted substeps (fixed active set/time grid).
struct CableTrajectoryDerivative {
    std::vector<std::vector<DrivenCableSchedule>> directions;
    std::function<void(double, const gt::math::Vector &, const gt::math::Matrix &)> sample;
};

DynamicAnalysisResult differentiateCableTrajectory(const SolverTables &tables,
                                                   const gt::math::Vector &initial,
                                                   const DynamicAnalysisOptions &options,
                                                   const CableTrajectoryDerivative &derivative);

namespace detail {
struct LengthPartials {
    std::unordered_map<int, int> columnByRow;
    std::function<gt::math::SparseMatrix(const gt::math::Vector &)> evaluate;
};
CasadiEquilibriumSystem buildParametric(const SolverTables &tables,
                                        const std::unordered_set<int> &tensionOnlyIds,
                                        LengthPartials *partials);
} // namespace detail
} // namespace gt::analysis
