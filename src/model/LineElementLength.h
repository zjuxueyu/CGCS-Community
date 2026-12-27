#pragma once

#include "analysis/PulleyCableTables.h"
#include "model/GuiModel.h"

#include <QSet>

namespace gt::model {

// Original roller-guide projects store the pulley on the cable section.
// A material/section edit must not silently straighten that cable.
inline QJsonObject retainPulleyParameters(const QJsonObject& previous, QJsonObject next) {
    if (previous.contains("pulleyRadius") && !next.contains("pulleyRadius")) {
        for (const auto* key : {"pulleyRadius", "pulleyPlane", "pulleySide"})
            if (previous.contains(key) && !next.contains(key)) next.insert(key, previous.value(key));
    }
    return next;
}

inline QJsonObject elementPulleyDefaults(const Element& e) {
    const auto& section = e.sectionParameters;
    if (!section.contains("pulleyRadius") || !isLineElement(e) || !isCableRole(e.role)) return {};
    QJsonObject spec{{"elementId", e.id}, {"radius", section.value("pulleyRadius")}};
    if (section.contains("pulleySide")) spec.insert("side", section.value("pulleySide"));
    if (section.contains("pulleyPlane")) spec.insert("plane", section.value("pulleyPlane"));
    return spec;
}

// The model editor supplies a complete list, including an explicit empty
// list. Older task-only projects inherit missing IDs from the sections.
inline QJsonObject withElementPulleys(const GuiModel& model, QJsonObject options) {
    if (model.modelContactOptions().contains("pulleys")) {
        options.insert("pulleys", model.modelContactOptions().value("pulleys"));
        return options;
    }
    const auto specified = options.value("pulleys");
    if (!specified.isUndefined() && !specified.isArray()) return options; // validation reports the bad input
    auto rows = specified.toArray();
    QSet<int> ids;
    for (const auto& row : rows) ids.insert(row.toObject().value("elementId").toInt());
    for (const auto& e : model.elements()) {
        if (e.sectionParameters.isEmpty() || ids.contains(e.id)) continue;
        const auto spec = elementPulleyDefaults(e);
        if (!spec.isEmpty()) rows.append(spec);
    }
    if (rows.size() != specified.toArray().size()) options.insert("pulleys", rows);
    return options;
}

inline QJsonObject linePulleySettings(const QJsonObject& options, const Element& e) {
    if (e.subnodeIds.size() < 3 || !isCableRole(e.role) || !isLineElement(e)) return {};
    if (!options.contains("pulleys")) return elementPulleyDefaults(e);
    const auto rows = options.value("pulleys").toArray();
    for (const auto& row : rows) {
        const auto spec = row.toObject();
        if (spec.value("elementId").toInt() == e.id) return spec;
    }
    return {};
}

inline QJsonObject linePulleySettings(const GuiModel& model, const Element& e) {
    return linePulleySettings(model.modelContactOptions(), e);
}

// Same row expression as the AD residual and solved-frame postprocessor.
// Here the point accessor receives subnode IDs instead of solver indices.
template<class Coordinate>
double routedCableLength(const Element& e, const QJsonObject& spec, Coordinate coordinate) {
    const auto& ids = e.subnodeIds;
    const bool tails = ids.size() == 5;
    if (!tails && ids.size() != 3) throw std::invalid_argument("Expected A-C-B or D-A-C-B-E pulley cable.");
    const int i = tails ? 1 : 0;
    analysis::PulleyCableRow row{e.id, spec.value("radius").toDouble(),
        spec.contains("side") ? spec.value("side").toInt() : 1,
        {ids[i], ids[i + 1], ids[i + 2]}, analysis::mechanismAxes(spec.value("plane"))};
    if (tails) row.ends = {ids.front(), ids.back()};
    return row.length([&](int id) {
        const auto xyz = coordinate(id);
        return std::array<double, 3>{xyz[0], xyz[1], xyz[2]};
    });
}

inline double cableLengthForSettings(const GuiModel& model, const Element& e, const QJsonObject& spec) {
    if (spec.isEmpty()) return model.sequenceLengthPrecise(e.subnodeIds);
    return routedCableLength(e, spec, [&](int id) {
        const auto* site = model.findSubnode(id);
        if (!site) throw std::invalid_argument("Missing pulley cable site.");
        return site->preciseLocalCoord;
    });
}

// Only interactive edits alter the natural length. Loading a saved project
// must preserve its already specified L0, including legacy task-only routes.
inline bool retensionForPulleyEdit(GuiModel& model, const QJsonObject& nextOptions, QString* error = nullptr) {
    if (error) error->clear();
    if (model.modelContactOptions().value("pulleys") == nextOptions.value("pulleys")) return true;
    std::vector<int> ids;
    std::vector<double> lengths;
    for (const auto& e : model.elements()) {
        if (e.analysisType != 1 || e.subnodeIds.size() < 3) continue;
        const auto before = linePulleySettings(model, e);
        const auto after = linePulleySettings(nextOptions, e);
        if (before == after) continue;
        try {
            const double current = cableLengthForSettings(model, e, before);
            const double target = cableLengthForSettings(model, e, after);
            if (!(current > 0. && target > 0. && e.restLength > 0.))
                throw std::invalid_argument("Nonpositive initial or routed cable length.");
            const double rest = e.restLength * (target / current);
            if (!std::isfinite(rest) || !(rest > 0.))
                throw std::invalid_argument("Invalid natural length.");
            ids.push_back(e.id);
            lengths.push_back(rest);
        } catch (const std::invalid_argument& ex) {
            if (error) *error = QStringLiteral("索 #%1 无法保持初应变。%2").arg(e.id).arg(QString::fromUtf8(ex.what()));
            return false;
        }
    }
    model.applyLineElementRestLengths(ids, lengths);
    return true;
}

} // namespace gt::model
