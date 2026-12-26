#pragma once

#include "analysis/DynamicAnalysisTypes.h"
#include <numbers>

namespace gt::analysis {

inline double dynamicLoadScale(const DynamicLoadCase& loadCase, double t) {
    switch (loadCase.timeFunction) {
    case DynamicLoadTimeFunction::Constant:
        return loadCase.amplitude;
    case DynamicLoadTimeFunction::Ramp: {
        if (t < loadCase.startTime) {
            return 0.0;
        }
        if (!(loadCase.duration > 0.0)) {
            return loadCase.amplitude;
        }
        const double frac = (t - loadCase.startTime) / loadCase.duration;
        return loadCase.amplitude * std::clamp(frac, 0.0, 1.0);
    }
    case DynamicLoadTimeFunction::HalfSinePulse: {
        if (!(loadCase.duration > 0.0) || t < loadCase.startTime
            || t > loadCase.startTime + loadCase.duration) {
            return 0.0;
        }
        const double phase = std::numbers::pi * (t - loadCase.startTime) / loadCase.duration;
        return loadCase.amplitude * std::sin(phase);
    }
    case DynamicLoadTimeFunction::Rectangular: {
        if (t < loadCase.startTime) {
            return 0.0;
        }
        if (!(loadCase.duration > 0.0)) {
            return loadCase.amplitude;
        }
        return t <= loadCase.startTime + loadCase.duration ? loadCase.amplitude : 0.0;
    }
    case DynamicLoadTimeFunction::Table: {
        const auto& tbl = loadCase.timeAmplitudeTable;
        if (tbl.empty()) {
            return 0.0;
        }
        if (t <= tbl.front()[0]) {
            return loadCase.amplitude * tbl.front()[1];
        }
        if (t >= tbl.back()[0]) {
            return loadCase.amplitude * tbl.back()[1];
        }
        for (std::size_t idx = 0; idx + 1 < tbl.size(); ++idx) {
            const double t0 = tbl[idx][0];
            const double t1 = tbl[idx + 1][0];
            if (t >= t0 && t <= t1 && t1 > t0) {
                const double w = (t - t0) / (t1 - t0);
                return loadCase.amplitude * (tbl[idx][1] * (1.0 - w) + tbl[idx + 1][1] * w);
            }
        }
        return loadCase.amplitude * tbl.back()[1];
    }
    }
    return 0.0;
}

} // namespace gt::analysis
