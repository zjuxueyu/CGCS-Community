#pragma once

#include "analysis/CasadiEquilibriumSystemBuilder.h"

namespace gt::analysis {

// Opt-in split tangent for solvers that consume the low-rank part explicitly.
// prepare() inspects the original tables. Build the ordinary system from a
// stripped copy and attach() once. The sparse callback then returns B where
// the complete Jacobian is B + columns(x) * diag(signs(x)) * columns(x)^T.
// The residual and dense callback remain complete, with no extra unknowns.
class SealedGas : public std::enable_shared_from_this<SealedGas> {
public:
    static std::shared_ptr<SealedGas> prepare(const SolverTables& tables);
    static void strip(SolverTables& tables);
    void attach(CasadiEquilibriumSystem& system) const;

    math::Matrix columns(const math::Vector& x) const;
    math::Vector signs(const math::Vector& x) const;

    // Update the attached system between steps. False requests a full rebuild.
    // The caller must invalidate any cached tangents after a parameter change.
    bool update(const SolverTables& tables);

private:
    SealedGas() = default;
    std::vector<int> baseByNode_;
    std::vector<InflationLoadRecord> loads_;
    int chamberCount_ = 0;
    int requiredDofs_ = 0;
    std::size_t triangleCount_ = 0;

    void addResidual(const math::Vector& x, math::Vector& residual) const;
    math::SparseMatrix localTangent(const math::Vector& x) const;
};

} // namespace gt::analysis
