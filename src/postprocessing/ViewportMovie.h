#pragma once

#include "model/GuiModel.h"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>

namespace gt::movie {

struct Frame {
    int index;  // zero based
    double fraction;
};

// The solver can output a shortened final step. Sample its actual timestamps,
// including when the controller substeps, rather than assuming a fixed stride.
template<class Steps>
Frame frameAt(const Steps& steps, double seconds) {
    if (steps.size() < 2 || seconds <= steps.front().loadFactor) return {0, 0.};
    if (seconds >= steps.back().loadFactor) return {int(steps.size()) - 1, 0.};
    auto next = std::upper_bound(steps.begin(), steps.end(), seconds,
        [](double t, const auto& step) { return t < step.loadFactor; });
    const double start = (next - 1)->loadFactor;
    const double interval = next->loadFactor - start;
    return {int(next - steps.begin()) - 1, interval > 0. ? (seconds - start) / interval : 0.};
}

template<class Steps>
double timeAt(const Steps& steps, int index, double fraction) {
    const double t = steps[index].loadFactor;
    return index + 1 < int(steps.size())
        ? std::lerp(t, steps[index + 1].loadFactor, fraction) : t;
}

using Coordinates = std::unordered_map<int, math::Vector3>;

inline void interpolate(const std::vector<model::GeneralizedNode>& nodes,
                        const Coordinates& a, const Coordinates& b,
                        double t, Coordinates& out) {
    out.clear();
    out.reserve(a.size());
    for (const auto& [id, p] : a) {
        const auto q = b.find(id);
        out.emplace(id, q == b.end() ? p : math::Vector3(p + t * (q->second - p)));
    }
    // Subnodes on the same rigid link share one pose. Construct two orthonormal
    // frames from the longest and most independent lever arms, then SLERP once
    // for the whole link. Collinear markers determine only the axis direction.
    using Vec = Eigen::Vector3d;
    using Quat = Eigen::Quaterniond;
    for (const auto& node : nodes) {
        if (node.subnodes.size() < 2) continue;
        Vec ca = Vec::Zero(), cb = Vec::Zero();
        int count = 0;
        for (const auto& sub : node.subnodes) {
            if (!sub.active || !a.contains(sub.id) || !b.contains(sub.id)) continue;
            ca += a.at(sub.id);
            cb += b.at(sub.id);
            ++count;
        }
        if (count < 2) continue;
        ca /= count;
        cb /= count;
        Vec x = Vec::Zero(), y = Vec::Zero();
        for (const auto& sub : node.subnodes) {
            if (!sub.active || !a.contains(sub.id) || !b.contains(sub.id)) continue;
            const Vec v = a.at(sub.id) - ca;
            if (v.squaredNorm() > x.squaredNorm()) {
                x = v;
                y = b.at(sub.id) - cb;
            }
        }
        const double r2 = x.squaredNorm();
        if (r2 < 1.e-24 || y.squaredNorm() < 1.e-24) continue;
        x.normalize();
        y.normalize();
        Vec n = Vec::Zero(), m = Vec::Zero();
        for (const auto& sub : node.subnodes) {
            if (!sub.active || !a.contains(sub.id) || !b.contains(sub.id)) continue;
            const Vec v = x.cross(a.at(sub.id) - ca);
            if (v.squaredNorm() > n.squaredNorm()) {
                n = v;
                m = y.cross(b.at(sub.id) - cb);
            }
        }
        Quat delta;
        if (std::min(n.squaredNorm(), m.squaredNorm()) > r2 * 1.e-16) {
            n.normalize();
            m.normalize();
            Eigen::Matrix3d A, B;
            A << x, n.cross(x), n;
            B << y, m.cross(y), m;
            delta = Quat(B * A.transpose()).normalized();
        } else {
            const Vec axis = x.cross(y);
            delta = x.dot(y) < -1. + 1.e-12
                ? Quat(Eigen::AngleAxisd(std::acos(-1.), x.unitOrthogonal()))
                : Quat(1. + x.dot(y), axis.x(), axis.y(), axis.z()).normalized();
        }
        const Eigen::Matrix3d R = Quat::Identity().slerp(t, delta).toRotationMatrix();
        const Vec center = ca + t * (cb - ca);
        for (const auto& sub : node.subnodes) {
            if (a.contains(sub.id) && b.contains(sub.id)) {
                out.at(sub.id) = center + R * (a.at(sub.id) - ca);
            }
        }
    }
}

} // namespace gt::movie
