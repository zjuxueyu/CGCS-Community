#pragma once
#include "analysis/DynamicAnalysisTypes.h"
#include "analysis/FormFindingTypes.h"
#include <functional>
#include <memory>

namespace gt::analysis {

// A run-local set of contact patches. The structural solver owns the state,
// Newton iteration and acceptance. Impact response uses the constrained mass.
class DynamicSurfaceContact {
public:
    DynamicSurfaceContact(SolverTables& tables, const DynamicAnalysisOptions& options,
                          std::vector<QString>& warnings);
    ~DynamicSurfaceContact();
    double initialize(const gt::math::SparseMatrix& mass, const gt::math::SparseMatrix& projection,
                      std::vector<QString>& warnings);
    // Penalty contact in a static load step. Tangential slip is measured from
    // the last accepted configuration. There is no impact or velocity damping.
    void initializeStatic(int dofNumber);
    math::Vector staticForce(const math::Vector& x, const math::Vector& previous,
                             math::SparseMatrix* tangent = nullptr, bool commit = false);
    gt::math::Vector force(const gt::math::Vector& x, const gt::math::Vector& v,
                           double h, double velocitySlope, gt::math::SparseMatrix* tangent = nullptr,
                           bool commit = false);
    // Each Newmark piece is a transaction. Only force(...,commit=true)
    // publishes multiplier/slip history to the next accepted piece.
    // Unified contacts publish only after both projections have converged.
    // The callback avoids building a mass KKT system during free flight.
    bool solveUnified(math::Vector& x, math::Vector& v, const math::Vector& priorVelocity, double h,
                      const std::function<math::SparseMatrix(bool)>& projection, QString& reason);
    void finishFrame();
    const math::Vector& contactRate() const;
    void beginPiece();
    bool augment();
    bool hasAugmentedPairs() const;
    bool hasClosingImpact(const math::Vector& previousVelocity) const;
    void resolveImpact(const math::SparseMatrix& projection, const math::Vector& previousVelocity,
                       math::Vector& velocity, math::Vector& acceleration);
    const std::vector<FrameForce>& lastReactions() const;
    double impactFraction(const gt::math::Vector& start,const gt::math::Vector& end) const;
    bool needsSubdivision(const gt::math::Vector& v, double h) const;
    void summarize(std::vector<QString>& warnings) const;
private:
    struct Impl;
    std::unique_ptr<Impl> p;
};
} // namespace gt::analysis
