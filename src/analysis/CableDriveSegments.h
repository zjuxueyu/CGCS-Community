#pragma once
#include "analysis/DynamicAnalysisTypes.h"
#include "analysis/SlidingCableLaw.h"
#include <QJsonArray>
#include <QSet>
#include <algorithm>
#include <stdexcept>

namespace gt::analysis {

// Preserve the selected inlet in the task. Without a sliding law the cable
// has a single rest length, so only the solver's copy resolves to span zero.
inline std::vector<int> cableDriveSegments(const DynamicAnalysisOptions& options, const SlidingCableLaw* law,
                                           const SolverTables& tables) {
    const auto raw=options.robotDynamics.value("cableDriveSegments");
    std::vector<int> result(options.cableDrives.size());
    const auto spans=raw.toArray();
    if (!raw.isUndefined() && (!raw.isArray() || spans.size()!=int(result.size())))
        throw std::invalid_argument("索段与驱动曲线数量不匹配。");
    QSet<QPair<int,int>> assigned;
    QSet<int> whole, split;
    for (int i=0; i<int(result.size()); ++i) {
        const int id=options.cableDrives[i].elementId;
        int span=raw.isUndefined() ? 0 : spans[i].toInt(-1);
        if (span>0 && !law && !options.considerCableFriction) {
            const auto& ids=tables.lineElementIds;
            const auto it=std::find(ids.begin(),ids.end(),id);
            const auto& elements=tables.elementTable;
            const auto row=elements.rows()-(ids.end()-it);
            if (it==ids.end() || row<0 || elements.cols()<6 || tables.axialSprings.contains(int(it-ids.begin()))
                || elements(row,1)!=1. || !(elements(row,5)>=3. && span<elements(row,5)))
                throw std::invalid_argument("驱动索段不存在，请检查连续索和段号。");
            span=0;
        }
        if (!law && whole.contains(id))
            throw std::invalid_argument("关闭连续索摩擦时，同一根索只能设置一条驱动曲线。");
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
