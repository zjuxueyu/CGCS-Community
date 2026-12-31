#pragma once
#include "analysis/DynamicAnalysisTypes.h"
#include "analysis/SlidingCableLaw.h"
#include <QJsonArray>
#include <QSet>
#include <stdexcept>

namespace gt::analysis {

// The editor stores line and span commands in exactly the same order.
// A span changes the material supplied to that span, not the whole line's
// reference length. The slip law alone computes its accepted rest length.
inline std::vector<int> cableDriveSegments(const DynamicAnalysisOptions& options, const SlidingCableLaw* law) {
    const auto raw=options.robotDynamics.value("cableDriveSegments");
    std::vector<int> result(options.cableDrives.size());
    if (raw.isUndefined()) return result;
    const auto spans=raw.toArray();
    if (!raw.isArray() || spans.size()!=int(result.size()))
        throw std::invalid_argument("索段与驱动曲线数量不匹配。");
    QSet<QPair<int,int>> assigned;
    QSet<int> whole, split;
    for (int i=0; i<int(result.size()); ++i) {
        const int id=options.cableDrives[i].elementId;
        const int span=spans[i].toInt(-1);
        if (span<0 || assigned.contains({id,span}) || (span ? whole.contains(id) : split.contains(id)))
            throw std::invalid_argument("驱动索段重复或同时指定了整索与索段。");
        if (span && (!law || !law->contains(id)))
            throw std::invalid_argument("索段驱动需要启用连续索摩擦，并选取有效的连续索。");
        assigned.insert({id,span});
        (span ? split : whole).insert(id);
        result[i]=span;
    }
    return result;
}
} // namespace gt::analysis
