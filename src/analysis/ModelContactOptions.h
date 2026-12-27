#pragma once

#include "model/LineElementLength.h"
#include "model/ModelContact.h"
#include <QJsonArray>
#include <QJsonObject>
#include <QSet>

namespace gt::analysis {

inline QJsonArray mergedPulleyRows(QJsonArray overrides, const QJsonArray& defaults) {
    QSet<int> ids;
    for (const auto& row : overrides)
        ids.insert(row.toObject().value("elementId").toInt());
    for (const auto& row : defaults)
        if (!ids.contains(row.toObject().value("elementId").toInt()))
            overrides.append(row);
    return overrides;
}

// Model arrays represent the complete, ordered contact definition. An
// explicitly empty array is a removal, not a request for inherited defaults.
inline QJsonObject mergeModelContactOptions(const QJsonObject& modelOptions, const QJsonObject& taskOptions) {
    auto result = taskOptions;
    if (modelOptions.contains("surfaceContacts"))
        result.insert("surfaceContacts", modelOptions.value("surfaceContacts"));
    if (modelOptions.value("rigidBodyContact").toBool())
        result.insert("rigidBodyContact", true);
    if (modelOptions.contains("pulleys"))
        result.insert("pulleys", modelOptions.value("pulleys"));
    return result;
}

inline QJsonObject resolvedModelContactOptions(const model::GuiModel& model, const QJsonObject& taskOptions = {}) {
    const auto& saved = model::modelContactOptions(model);
    auto result = mergeModelContactOptions(saved, taskOptions);
    if (saved.contains("pulleys")) return result;
    return model::withElementPulleys(model, result);
}

} // namespace gt::analysis
