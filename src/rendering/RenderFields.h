#pragma once
#include "rendering/RenderSettings.h"

namespace gt::rendering {

// The dialog, persistent settings and agent use one set of bounds and units.
struct RenderNumericField {
    const char* key;
    double RenderSettings::*member;
    double low;
    double high;
    double step;
};

inline constexpr RenderNumericField renderNumericFields[] = {
    {"sunAzimuth", &RenderSettings::sunAzimuth, -180., 180., 1.},
    {"sunElevation", &RenderSettings::sunElevation, 1., 90., 1.},
    {"sunIntensity", &RenderSettings::sunIntensity, 0., 3., .01},
    {"environmentIntensity", &RenderSettings::environmentIntensity, 0., 3., .01},
    {"exposure", &RenderSettings::exposure, -3., 3., .01},
    {"shadowStrength", &RenderSettings::shadowStrength, 0., 1., .01},
    {"occlusionStrength", &RenderSettings::occlusionStrength, 0., 1., .01},
    {"focus", &RenderSettings::focus, -1., 1., .01},
    {"blur", &RenderSettings::blur, 0., 12., .1},
    {"minDiameter", &RenderSettings::minDiameter, 0., 12., .1},
    {"edgeRadius", &RenderSettings::edgeRadius, 0., .08, .001},
};

} // namespace gt::rendering
