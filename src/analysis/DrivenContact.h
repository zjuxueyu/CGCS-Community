#pragma once
#include <QJsonObject>
#include <functional>
#include "analysis/FormFindingTypes.h"

namespace gt::analysis {
struct CasadiEquilibriumSystem;
void validateDrivenContactOptions(const QJsonObject& options);
void setDrivenContactReference(QJsonObject& options, const SolverTables& tables, const math::Vector& previous);
// Returns an empty callback for penalty-only models. The callback commits a
// projected multiplier update only when the gap has not yet converged.
using ContactAugmentation = std::function<bool(const math::Vector&,SolverTables&)>;
ContactAugmentation addDrivenContact(CasadiEquilibriumSystem& system, const SolverTables& tables);
std::vector<FrameForce> surfaceReactions(const SolverTables& tables, const math::Vector& q);
}
