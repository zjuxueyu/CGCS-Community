#pragma once
#include "analysis/FormFindingTypes.h"
#include <functional>

namespace gt::analysis {
// Optional runtime data for the existing Newmark integrator. Constraint rows
// are indexed within the multiplier block, relative to the starting pose.
struct DriveTimePath {
    std::function<math::Vector(double time,int derivative)> constraintOffset;
    std::function<void(SolverTables&,double)> updatePotential;
    std::vector<int> restLengthRows;
    double turnaround = -1.;
    // Only this callback contract permits reusing the mechanical graph
    // after an updatePotential() that has no driven cable rows.
    bool inflationOnly = false;
};
} // namespace gt::analysis
