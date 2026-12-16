#pragma once

#include "model/GuiModel.h"

#include <algorithm>
#include <cmath>

namespace gt::analysis {

struct BeamShearFactors {
    double alongY = 1.0;
    double alongZ = 1.0;
    bool operator==(const BeamShearFactors&) const = default;
};

inline BeamShearFactors sectionShearFactors(const gt::model::BeamElement& beam) {
    const auto& section = beam.sectionParameters;
    const auto value = [&](const char* key) {
        return section.value(QLatin1String(key)).toDouble();
    };
    const auto shape = section.value(QStringLiteral("shape")).toString(beam.sectionLibraryKind).trimmed().toLower();
    if (shape == "circular" || shape == "circle" || shape == "tube" || shape == "pipe") {
        const double factor = value("innerDiameter") > 0.0 ? 0.5 : 0.9;
        return {factor, factor};
    }
    const double height = std::max(value("outerHeight"), value("height"));
    const double width = std::max(value("outerWidth"), value("width"));
    const auto wallFractions = [](double horizontal, double vertical) -> BeamShearFactors {
        if (!(horizontal > 0.0 && vertical > 0.0)) return {};
        return {horizontal / (horizontal + vertical), vertical / (horizontal + vertical)};
    };
    if (shape == "rectangular" || shape == "rectangle") {
        if (value("innerWidth") > 0.0 && value("innerHeight") > 0.0) {
            return wallFractions(width * (height - value("innerHeight")),
                                 value("innerHeight") * (width - value("innerWidth")));
        }
        return {5.0 / 6.0, 5.0 / 6.0};
    }
    if (shape == "box" || shape == "h" || shape == "i" || shape == "channel" || shape == "mono_i") {
        double web = std::max(value("webThickness"), value("thickness"));
        double flange = std::max(value("flangeThickness"), value("thickness"));
        if (shape == "box") {
            if (web <= 0.0 && value("innerWidth") > 0.0) web = 0.5 * (width - value("innerWidth"));
            if (flange <= 0.0 && value("innerHeight") > 0.0) flange = 0.5 * (height - value("innerHeight"));
        }
        if (shape == "mono_i") {
            return wallFractions(value("topFlangeWidth") * value("topFlangeThickness")
                                 + value("bottomFlangeWidth") * value("bottomFlangeThickness"),
                                 web * (height - value("topFlangeThickness") - value("bottomFlangeThickness")));
        }
        const double flangeWidth = shape == "box" || value("flangeWidth") <= 0.0 ? width : value("flangeWidth");
        return wallFractions(2.0 * flangeWidth * flange, (shape == "box" ? 2.0 : 1.0) * web * (height - 2.0 * flange));
    }
    const auto valid = [](double factor) {
        return std::isfinite(factor) && factor > 0.0 ? factor : 1.0;
    };
    return {valid(value("shearFactorY")), valid(value("shearFactorZ"))};
}

inline BeamShearFactors beamShearFactors(const gt::model::BeamElement& beam) {
    auto factors = sectionShearFactors(beam);
    const double scale = beam.sectionParameters.value(QStringLiteral("shearModulusScale")).toDouble(1.0);
    if (scale > 0.0 && std::isfinite(scale)) {
        factors.alongY *= scale;
        factors.alongZ *= scale;
    }
    return factors;
}

template <typename Scalar>
inline Scalar beamBendingFactor(const Scalar& bending, const Scalar& length, const Scalar& transverseCompliance) {
    return length / (length + 12.0 * bending * transverseCompliance);
}

inline double beamEndMoment(double bending, double factor, double nearAngle, double farAngle) {
    return bending * ((nearAngle - farAngle) + 3.0 * factor * (nearAngle + farAngle));
}

}
