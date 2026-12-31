#pragma once

#include "model/JointMotor.h"
#include <algorithm>
#include <cmath>

namespace gt::analysis {

struct IdealJointState {
    double position = 0., velocity = 0., acceleration = 0.;
};

// Positions are relative to the reference pose, in radians or metres.
inline IdealJointState integratedSpeedAt(const std::vector<std::array<double, 4>>& points, double t) {
    if (points.empty())
        return {};
    // Integrate the same piecewise-linear speed that is plotted. Hold
    // the first/last speed outside the schedule. At a slope change use
    // the outgoing acceleration, including at the start of a ramp.
    const auto &first = points.front();
    if (t < first[0])
        return {t * first[2], first[2], 0.};
    double position = first[0] * first[2];
    for (std::size_t i = 1; i < points.size(); ++i) {
        const auto &a = points[i-1], &b = points[i];
        const double duration = b[0] - a[0];
        if (t < b[0]) {
            const double dt = t - a[0];
            const double speed = std::lerp(a[2], b[2], dt / duration);
            return {position + dt * (.5 * a[2] + .5 * speed), speed, (b[2] - a[2]) / duration};
        }
        position += duration * (.5 * a[2] + .5 * b[2]);
    }
    const auto &last = points.back();
    return {position + (t - last[0]) * last[2], last[2], 0.};
}

inline IdealJointState idealJointStateAt(const gt::model::JointMotor &motor, double t) {
    const auto &points = motor.points;
    if (points.empty())
        return {};
    if (motor.idealVelocity)
        return integratedSpeedAt(points, t);
    // A position command is linear between knots. At an interior knot
    // report the outgoing slope. The last position is held at rest.
    // Instantaneous speed changes are not finite accelerations.
    if (t < points.front()[0])
        return {points.front()[1]};
    if (t >= points.back()[0])
        return {points.back()[1]};
    const auto next = std::upper_bound(points.begin(), points.end(), t,
                                       [](double time, const auto &row) { return time < row[0]; });
    const auto &a = *(next - 1);
    const auto &b = *next;
    const double duration = b[0] - a[0];
    return {std::lerp(a[1], b[1], (t - a[0]) / duration), (b[1] - a[1]) / duration, 0.};
}

inline double idealPositionAt(const gt::model::JointMotor &motor, double t) {
    return idealJointStateAt(motor, t).position;
}

// Total variation includes reversals that a net angle change would miss.
inline double idealJointTravel(const gt::model::JointMotor &motor, double t0, double t1) {
    if (t1 <= t0 || motor.points.empty())
        return 0.;
    auto knot = std::upper_bound(motor.points.begin(), motor.points.end(), t0,
                                 [](double time, const auto &row) { return time < row[0]; });
    const auto start = idealJointStateAt(motor, t0), end = idealJointStateAt(motor, t1);
    double travel = 0.;
    if (!motor.idealVelocity) {
        double previous = start.position;
        for (; knot != motor.points.end() && (*knot)[0] < t1; ++knot) {
            travel += std::abs((*knot)[1] - previous);
            previous = (*knot)[1];
        }
        return travel + std::abs(end.position - previous);
    }
    double previous = start.velocity;
    auto addSegment = [&](double time, double speed) {
        const double a = std::abs(previous), b = std::abs(speed);
        // For opposite signs the two triangles meet at the zero crossing.
        const bool reversed = (previous < 0.) != (speed < 0.);
        const double twiceMean = reversed ? std::lerp(b, a, a / (a + b)) : a + b;
        travel += .5 * (time - t0) * twiceMean;
        previous = speed;
        t0 = time;
    };
    for (; knot != motor.points.end() && (*knot)[0] < t1; ++knot)
        addSegment((*knot)[0], (*knot)[2]);
    addSegment(t1, end.velocity);
    return travel;
}

} // namespace gt::analysis
