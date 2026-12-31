#pragma once

#include "analysis/FormFindingTypes.h"

#include <QJsonArray>
#include <QJsonObject>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>
#include <utility>
#include <vector>

namespace gt::analysis {

// The input table contains the selected load groups and their factors. Keep a
// fixed baseline so retries and reversals never accumulate the previous offset.
class DynamicInflationDrives {
    struct Channel {
        int id;
        std::size_t row;
        bool volume;
        double baseline;
        std::vector<std::pair<double,double>> knots;

        double target(double t) const {
            const auto next = std::lower_bound(knots.begin(), knots.end(), t,
                [](const auto& point, double time) { return point.first < time; });
            if (next == knots.begin()) return baseline + next->second;
            if (next == knots.end()) return baseline + knots.back().second;
            const auto& prev = *(next - 1);
            const double u = (t - prev.first) / (next->first - prev.first);
            return baseline + std::lerp(prev.second, next->second, u);
        }
    };
    std::vector<Channel> channels_;

public:
    DynamicInflationDrives(const SolverTables& base, const QJsonValue& definitions) {
        if (definitions.isUndefined()) return;
        if (!definitions.isArray()) throw std::invalid_argument("inflationDrives must be an array.");
        std::unordered_set<int> seen;
        const auto& loads = base.inflationLoadRecords;
        for (const auto& item : definitions.toArray()) {
            const auto spec = item.toObject();
            if (spec.contains("enabled") && !spec.value("enabled").isBool())
                throw std::invalid_argument("Invalid inflation drive switch.");
            if (!spec.value("enabled").toBool(true)) continue;
            const int id = spec.value("loadId").toInt();
            if (id <= 0 || !seen.insert(id).second)
                throw std::invalid_argument("充气驱动的荷载编号无效或重复。");
            const auto it = std::find_if(loads.begin(), loads.end(),
                [id](const auto& load) { return load.id == id; });
            if (it == loads.end() || it->membraneTriangles.empty())
                throw std::invalid_argument(QString("充气荷载 #%1 未激活，请检查荷载组和气室膜面。").arg(id).toStdString());
            const bool volume = it->pressureMode == InflationPressureMode::SealedGas;
            if (spec.value("mode").toString() != (volume ? "volume_delta" : "pressure"))
                throw std::invalid_argument("充气驱动须与荷载类型一致，恒压输入压强增量，封闭气体输入参考体积增量。");
            if (volume && !(it->initialGaugePressure + it->externalPressure > 0.))
                throw std::invalid_argument("封闭气体的初始绝对压强必须大于零。");
            Channel channel{id, std::size_t(it - loads.begin()), volume,
                            volume ? it->referenceVolume : it->initialGaugePressure, {}};
            double last = -1.;
            for (const auto& point : spec.value("points").toArray()) {
                const auto row = point.toArray();
                if (row.size() != 2 || !row[0].isDouble() || !row[1].isDouble())
                    throw std::invalid_argument("充气驱动时程应为时间和增量两列。");
                const double time = row[0].toDouble(), value = row[1].toDouble();
                const double target = channel.baseline + value;
                if (!std::isfinite(time) || time < 0. || time <= last || !std::isfinite(target))
                    throw std::invalid_argument("充气驱动时间应非负且严格递增，增量必须为有限值。");
                if (volume && target <= 1.e-12)
                    throw std::invalid_argument("充气驱动后的参考体积必须大于零。");
                if (!volume && !(it->externalPressure + target > 0.))
                    throw std::invalid_argument("充气驱动后的绝对压强必须大于零。");
                channel.knots.emplace_back(time, value);
                last = time;
            }
            if (channel.knots.empty()) throw std::invalid_argument("缺少充气驱动时程。");
            channels_.push_back(std::move(channel));
        }
    }

    bool empty() const { return channels_.empty(); }

    bool apply(SolverTables& state, double time) const {
        bool changed = false;
        for (const auto& channel : channels_) {
            auto& load = state.inflationLoadRecords.at(channel.row);
            if (load.id != channel.id) throw std::invalid_argument("充气荷载与驱动时程不匹配。");
            double& field = channel.volume ? load.referenceVolume : load.initialGaugePressure;
            const double target = channel.target(time);
            changed |= field != target;
            field = target;
        }
        return changed;
    }
};

} // namespace gt::analysis
