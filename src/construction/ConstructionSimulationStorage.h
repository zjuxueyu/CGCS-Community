#pragma once

#include <QJsonObject>
#include <QString>

#include "construction/ConstructionSimulationTypes.h"

namespace gt::construction {

// The APP owns its baseline and frames independently from the editable project model.
struct ConstructionSimulationState {
    bool hasBaseline = false;
    gt::model::GuiModel baseline;
    QString baselineName;
    QJsonObject settings;
    ConstructionRunResult result;
    QJsonObject ui;
};

class ConstructionSimulationStorage {
public:
    // Models and invariant solver tables are interned once; frames hold references
    // plus changing coordinates, lengths, forces, solution and convergence data.
    static QJsonObject encode(const ConstructionSimulationState& state);

    // Empty JSON denotes an APP which has not been opened yet. Invalid archives
    // fail atomically, without changing state or silently dropping bad frames.
    static bool decode(const QJsonObject& object,
                       ConstructionSimulationState& state,
                       QString* error = nullptr);
};

} // namespace gt::construction
