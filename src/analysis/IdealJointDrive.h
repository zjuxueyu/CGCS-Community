#pragma once

#include "model/JointMotor.h"
#include <algorithm>

namespace gt::analysis {

struct IdealJointState {
    double position = 0., velocity = 0., acceleration = 0.;
};

// The joint comes to rest at every knot. Outside the schedule it holds its
// endpoint, with zero derivatives. Position is in radians or metres.
inline IdealJointState idealJointStateAt(const gt::model::JointMotor &motor, double t) {
    const auto &points = motor.points;
    if (points.empty())
        return {};
    if (t <= points.front()[0])
        return {points.front()[1]};
    if (t >= points.back()[0])
        return {points.back()[1]};
    const auto next = std::upper_bound(points.begin(), points.end(), t,
                                       [](double time, const auto &row) { return time < row[0]; });
    const auto &a = *(next - 1);
    const auto &b = *next;
    const double duration = b[0] - a[0], delta = b[1] - a[1];
    const double u = (t - a[0]) / duration, w = 1. - u;
    return {a[1] + delta * u * u * u * (10. + u * (6. * u - 15.)),
            delta * 30. * u * u * w * w / duration,
            delta * 60. * u * w * (1. - 2. * u) / (duration * duration)};
}

inline double idealPositionAt(const gt::model::JointMotor &motor, double t) {
    return idealJointStateAt(motor, t).position;
}

} // namespace gt::analysis
