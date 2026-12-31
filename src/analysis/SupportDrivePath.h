#pragma once

#include "analysis/FormFindingTypes.h"

#include <QJsonArray>
#include <QJsonObject>
#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

namespace gt::analysis {

// A support target is a displacement from its prescribed position. Keep
// the support equation, its Jacobian and every free direction unchanged.
class SupportDrivePath {
    struct Channel {
        int row;
        std::vector<std::pair<double, double>> points;

        double at(double t, int derivative) const {
            // Same linear interpolant as the editor. At a knot prescribe
            // the outgoing velocity. Before/after the curve hold position.
            if (derivative == 2) return 0.;
            const auto next = std::upper_bound(points.begin(), points.end(), t,
                [](double time, const auto& p) { return time < p.first; });
            if (next == points.begin()) return derivative ? 0. : points.front().second;
            if (next == points.end()) return derivative ? 0. : points.back().second;
            const auto& prev = *(next - 1);
            const double dt = next->first - prev.first;
            if (derivative) return (next->second - prev.second) / dt;
            return std::lerp(prev.second, next->second, (t - prev.first) / dt);
        }
    };
    std::vector<Channel> channels_;
    int equations_ = 0;

public:
    static int axis(const QJsonObject& spec) {
        const auto name = spec.value("axis").toString();
        const int index = name.size() == 1 ? int(QStringLiteral("XYZ").indexOf(name)) : -1;
        if (index < 0) throw std::invalid_argument("支座位移方向应为 X、Y 或 Z。");
        return index;
    }

    SupportDrivePath(const SolverTables& tables, const QJsonValue& definitions, bool dynamic) {
        if (definitions.isUndefined()) return;
        if (!definitions.isArray()) throw std::invalid_argument("支座位移时程应为数组。");
        if (definitions.toArray().isEmpty()) return;

        // Offsets in the multiplier block, not indices into constraintTable.
        // Joint equations can occupy several rows. Native ideal motor rows
        // follow this entire block and must retain their own targets.
        const auto& c = tables.constraintTable;
        constexpr int width[] = {0, 1, 6, 3, 5, 7, 1, 1};
        std::map<std::pair<int, int>, int> rows;
        for (int j = 0; j < c.rows(); ++j) {
            const int type = int(c(j, 1));
            if (type < 1 || type > 7) throw std::invalid_argument("未知的支座或运动副约束类型。");
            if (type == 1 && c(j, 3) >= 1 && c(j, 3) <= 3) {
                const int node = tables.solverNodeToSubnodeId.at(int(c(j, 2)) - 1);
                const auto key = std::make_pair(node, int(c(j, 3)) - 1);
                const auto [it, inserted] = rows.emplace(key, equations_);
                if (!inserted) it->second = -1;
            }
            equations_ += width[type];
        }
        for (const auto& value : definitions.toArray()) {
            const auto spec = value.toObject();
            if (spec.contains("enabled") && !spec.value("enabled").isBool())
                throw std::invalid_argument("支座驱动开关无效。");
            if (!spec.value("enabled").toBool(true)) continue;
            const int id = spec.value("constraintId").toInt();
            const int node = spec.value("subnodeId").toInt();
            const auto it = rows.find({node, axis(spec)});
            if (id <= 0 || node <= 0 || it == rows.end() || it->second < 0)
                throw std::invalid_argument(QString("支座 #%1 的驱动方向未约束或重复。").arg(id).toStdString());
            Channel channel{it->second, {}};
            rows.erase(it);
            for (const auto& point : spec.value("points").toArray()) {
                const auto pair = point.toArray();
                if (pair.size() != 2 || !pair[0].isDouble() || !pair[1].isDouble())
                    throw std::invalid_argument("支座位移时程应为时间和位移两列。");
                const double t = pair[0].toDouble(), x = pair[1].toDouble();
                if (!std::isfinite(t) || t < 0. || !std::isfinite(x))
                    throw std::invalid_argument("支座位移时程需要非负时间和有限位移。");
                if (!channel.points.empty()) {
                    const auto& prev = channel.points.back();
                    if (t <= prev.first || !std::isfinite((x - prev.second) / (t - prev.first)))
                        throw std::invalid_argument("支座位移时间须严格递增且速度有限。");
                }
                channel.points.emplace_back(t, x);
            }
            if (channel.points.empty()) throw std::invalid_argument("缺少支座位移时程。");
            if (dynamic && channel.points.front().second != 0.)
                throw std::invalid_argument("动力分析的支座位移时程须从零位移开始。");
            channels_.push_back(std::move(channel));
        }
    }

    bool empty() const { return channels_.empty(); }

    math::Vector offset(double t, int derivative, int multiplierCount, int idealCount) const {
        if (empty()) return {};
        if (equations_ + idealCount != multiplierCount)
            throw std::invalid_argument("支座驱动与求解约束行不匹配。");
        math::Vector result = math::Vector::Zero(multiplierCount);
        for (const auto& channel : channels_) result[channel.row] = channel.at(t, derivative);
        return result;
    }
};
} // namespace gt::analysis
