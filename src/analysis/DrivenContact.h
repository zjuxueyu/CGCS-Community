#pragma once
#include <QJsonObject>
#include "analysis/FormFindingTypes.h"

namespace gt::analysis {
struct CasadiEquilibriumSystem;
void validateDrivenContactOptions(const QJsonObject& options);
void setDrivenContactReference(QJsonObject& options, const SolverTables& tables, const math::Vector& previous);
void addDrivenContact(CasadiEquilibriumSystem& system, const SolverTables& tables);
std::vector<FrameForce> profileReactions(const SolverTables& tables, const math::Vector& q);
}
