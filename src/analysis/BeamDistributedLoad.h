#pragma once

#include "model/GuiModel.h"

#include <cmath>

namespace gt::analysis {

inline constexpr double gravityAcceleration = 9.81;

inline gt::math::Vector3 beamWeightPerLength(const gt::model::BeamElement& beam) {
    if (!beam.enabled || !(beam.area > 0.0) || !(beam.density > 0.0)
        || !std::isfinite(beam.area) || !std::isfinite(beam.density)) {
        return gt::math::Vector3::Zero();
    }
    return {0.0, 0.0, -gravityAcceleration * beam.area * beam.density};
}

inline gt::math::Vector3 distributedLoadWeight(const gt::math::Vector3& forcePerLength, double length) {
    return forcePerLength * (length * length / 12.0);
}

inline gt::math::Vector3 beamStartLoadMoment(const gt::math::Vector3& referenceAxis,
                                            const gt::math::Vector3& loadWeight) {
    if (!(referenceAxis.norm() > 1.0e-12)) return gt::math::Vector3::Zero();
    return referenceAxis.normalized().cross(loadWeight);
}

}
