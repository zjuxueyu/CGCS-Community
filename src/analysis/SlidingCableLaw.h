#pragma once
#include "analysis/DrivenSimulationTypes.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FrictionalCasadiEquilibriumSystemBuilder.h"

namespace gt::analysis {
// Path-dependent material transfer. The nonlinear solver only ever sees trial
// responses; history is advanced once after accepting a quasi-static or Newmark step.
class SlidingCableLaw {
    struct Data;
    std::shared_ptr<Data> data;
public:
    SlidingCableLaw(const SolverTables&,const model::GuiModel*, double mu,
                    const std::vector<FrictionalCableDefinition>& segmented = {});
    bool empty() const;
    bool contains(int id) const;
    void prescribe(int id, int segment, double delta);
    void trialFrictionFraction(double fraction);
    void restore(const QJsonArray& savedGuides);
    void strip(SolverTables&) const;
    void attach(CasadiEquilibriumSystem&,const SolverTables&);
    void commit(const math::Vector&);
    const std::vector<DrivenFrictionContactStepResult>& records() const;
    void applyForces(FormFindingResult&) const;
    std::vector<double> segmentRestLengths() const;
};
} // namespace gt::analysis
