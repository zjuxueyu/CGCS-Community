#pragma once

#include <QJsonObject>
#include <QString>

#include "analysis/StructuralOptimizationService.h"
#include "model/GuiModel.h"

namespace gt::optimization {

// The 工程结构优化 module owns its baseline, settings and last result
// independently from the editable project model, like the construction APP.
struct StructuralOptimizationState {
    bool hasBaseline = false;
    gt::model::GuiModel baseline;
    QString baselineName;
    // StructuralOptimizationStorage::optionsToJson (no solver settings).
    QJsonObject settings;
    bool hasResult = false;
    gt::analysis::StructuralOptimizationService::Result result;
    // The settings the result was computed with.
    QJsonObject resultSettings;
    // The result has been written into the project model.
    bool applied = false;
};

class StructuralOptimizationStorage {
public:
    using Options = gt::analysis::StructuralOptimizationService::Options;
    using Result = gt::analysis::StructuralOptimizationService::Result;

    // Empty JSON denotes a module that has not been opened yet.
    static QJsonObject encode(const StructuralOptimizationState& state);
    static bool decode(const QJsonObject& object, StructuralOptimizationState& state, QString* error = nullptr);

    // Variables, groups, load cases, objectives and run settings; the
    // structure.optimize parameter layout.
    static QJsonObject optionsToJson(const Options& options);
    // Objectives may be {weight, limit}, a number (weight) or true (weight 1).
    static Options optionsFromJson(const QJsonObject& object);
    static Result resultFromJson(const QJsonObject& object);
};

} // namespace gt::optimization
