#pragma once

#include <QJsonObject>
#include "model/GuiModel.h"

namespace gt::construction {

class ConstructionStageLoads {
public:
    // All methods report invalid settings with a descriptive std::exception.
    // The returned state always contains groupFactors, considerSelfWeight,
    // and customLoads. Missing initialLoads retains legacy load selection.
    static QJsonObject initialState(const gt::model::GuiModel& baseline, const QJsonObject& settings);
    static QJsonObject stateBeforeStage(const gt::model::GuiModel& baseline, const QJsonObject& settings, int stageIndex);
    static QJsonObject normalizedState(const gt::model::GuiModel& baseline, const QJsonObject& state);
    static QJsonObject interpolate(const QJsonObject& start, const QJsonObject& target, double fraction);

    // Produce an independent full-topology source with only the selected
    // ordinary/custom loads, already scaled. The construction service then
    // filters these loads with the actual installed member set.
    static gt::model::GuiModel modelWithLoads(const gt::model::GuiModel& baseline, const QJsonObject& state);
};

} // namespace gt::construction
