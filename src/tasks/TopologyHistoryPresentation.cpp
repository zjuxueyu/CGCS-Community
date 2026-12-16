#include "tasks/TopologyHistoryPresentation.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <iterator>
#include <map>
#include <tuple>

namespace gt::mainwindow_tasks {

namespace {

using gt::analysis::TopologyFindingResult;
using gt::analysis::TopologyHistoryRecord;

QString phaseOf(const TopologyHistoryRecord& record) {
    return record.phase.trimmed().toLower();
}

bool isSparseRecord(const TopologyHistoryRecord& record) {
    const QString phase = phaseOf(record);
    return phase == QStringLiteral("sparse_lp") || phase == QStringLiteral("stable_layout");
}

bool isPruneRecord(const TopologyHistoryRecord& record) {
    return phaseOf(record).startsWith(QStringLiteral("prune")) && record.groupKind != QStringLiteral("prune_milp");
}

bool isMilpPruneRecord(const TopologyHistoryRecord& record) {
    return phaseOf(record).startsWith(QStringLiteral("prune")) && record.groupKind == QStringLiteral("prune_milp");
}

bool isMilpRecord(const TopologyHistoryRecord& record) {
    return phaseOf(record) == QStringLiteral("milp");
}

QString valueText(double value) {
    return QString::number(value, 'f', 2);
}

TopologyGalleryPanel layoutPanel(const std::vector<TopologyHistoryRecord>& history, int index) {
    const TopologyHistoryRecord& record = history[static_cast<std::size_t>(index)];
    TopologyGalleryPanel panel;
    panel.historyIndex = index;
    panel.dimmed = !record.stable;
    panel.memberCandidateIndices = record.activeCandidateIndices;
    panel.compressedCandidateIndices = record.compressedCandidateIndices;
    return panel;
}

std::vector<int> setDifference(std::vector<int> lhs, std::vector<int> rhs) {
    std::sort(lhs.begin(), lhs.end());
    std::sort(rhs.begin(), rhs.end());
    std::vector<int> difference;
    std::set_difference(lhs.begin(), lhs.end(), rhs.begin(), rhs.end(), std::back_inserter(difference));
    return difference;
}

// Runs of consecutive pruning records, one per pruned layout: [start, end) into the history.
std::vector<std::pair<int, int>> pruneRuns(const std::vector<TopologyHistoryRecord>& history,
                                           bool (*belongs)(const TopologyHistoryRecord&)) {
    std::vector<std::pair<int, int>> runs;
    const int count = static_cast<int>(history.size());
    for (int i = 0; i < count; ++i) {
        const TopologyHistoryRecord& record = history[static_cast<std::size_t>(i)];
        if (!belongs(record)) {
            continue;
        }
        const bool continues = !runs.empty() && runs.back().second == i
                               && phaseOf(record) != QStringLiteral("prune_start")
                               && history[static_cast<std::size_t>(runs.back().first)].group == record.group;
        if (continues) {
            runs.back().second = i + 1;
        } else {
            runs.push_back({i, i + 1});
        }
    }
    return runs;
}

int finalRecordIndex(const std::vector<TopologyHistoryRecord>& history) {
    for (int i = static_cast<int>(history.size()) - 1; i >= 0; --i) {
        if (phaseOf(history[static_cast<std::size_t>(i)]) == QStringLiteral("final")) {
            return i;
        }
    }
    return -1;
}

bool milpRan(const TopologyFindingResult& result) {
    return result.searchMethod.startsWith(QStringLiteral("milp"))
           || std::any_of(result.history.begin(), result.history.end(), isMilpRecord);
}

TopologyGallerySection groundStructureSection(const TopologyFindingResult& result) {
    TopologyGallerySection section;
    section.stage = TopologyGalleryStage::GroundStructure;
    const int count = static_cast<int>(result.candidateEdgeTable.size());
    section.title = QStringLiteral("① 基结构：%1 根候选构件").arg(count);
    TopologyGalleryPanel panel;
    panel.groundStructure = true;
    panel.title = QStringLiteral("%1 根候选构件").arg(count);
    if (result.fixedStrutCount + result.fixedCableCount > 0) {
        panel.title += QStringLiteral(" · 保留撑杆 %1、索 %2").arg(result.fixedStrutCount).arg(result.fixedCableCount);
    }
    for (const auto& candidate : result.candidateEdgeTable) {
        panel.memberCandidateIndices.push_back(candidate.candidateIndex);
    }
    section.panels.push_back(std::move(panel));
    return section;
}

TopologyGallerySection sparseLpSection(const TopologyFindingResult& result) {
    const auto& history = result.history;
    TopologyGallerySection section;
    section.stage = TopologyGalleryStage::SparseLp;

    std::vector<int> indices;
    bool haveRanks = false;
    for (int i = 0; i < static_cast<int>(history.size()); ++i) {
        if (isSparseRecord(history[static_cast<std::size_t>(i)])) {
            indices.push_back(i);
            haveRanks = haveRanks || history[static_cast<std::size_t>(i)].candidateRank > 0;
        }
    }
    // Projects saved before the hand-overs were recorded: a pruned layout is the start of a
    // pruning run.
    std::map<std::vector<int>, int> prunedGroupOfLayout;
    if (!haveRanks) {
        int ordinal = 0;
        for (const auto& run : pruneRuns(history, isPruneRecord)) {
            const TopologyHistoryRecord& start = history[static_cast<std::size_t>(run.first)];
            ++ordinal;
            prunedGroupOfLayout.emplace(start.activeCandidateIndices, start.group > 0 ? start.group : ordinal);
        }
    }

    struct Entry {
        int index = 0;
        int number = 0;
        int rank = 0;
        int prunedGroup = 0;
    };
    std::vector<Entry> entries;
    int stableCount = 0;
    for (std::size_t k = 0; k < indices.size(); ++k) {
        const TopologyHistoryRecord& record = history[static_cast<std::size_t>(indices[k])];
        Entry entry;
        entry.index = indices[k];
        entry.number = static_cast<int>(k) + 1;
        if (record.stable) {
            ++stableCount;
            if (haveRanks) {
                entry.rank = record.candidateRank;
                entry.prunedGroup = record.adopted ? record.candidateRank : 0;
            } else {
                const auto found = prunedGroupOfLayout.find(record.activeCandidateIndices);
                entry.prunedGroup = found != prunedGroupOfLayout.end() ? found->second : 0;
            }
        }
        entries.push_back(entry);
    }
    const auto orderKey = [&history](const Entry& entry) {
        const bool stable = history[static_cast<std::size_t>(entry.index)].stable;
        const int tier = entry.prunedGroup > 0 ? 0 : (stable ? 1 : 2);
        const int within = entry.prunedGroup > 0 ? entry.prunedGroup : (entry.rank > 0 ? entry.rank : INT_MAX);
        return std::make_tuple(tier, within, entry.number);
    };
    std::sort(entries.begin(), entries.end(), [&orderKey](const Entry& lhs, const Entry& rhs) {
        return orderKey(lhs) < orderKey(rhs);
    });

    for (const Entry& entry : entries) {
        const TopologyHistoryRecord& record = history[static_cast<std::size_t>(entry.index)];
        TopologyGalleryPanel panel = layoutPanel(history, entry.index);
        if (record.stable) {
            panel.title = QStringLiteral("解 %1 · %2 根 · 代价 %3")
                              .arg(entry.number)
                              .arg(record.elementCount)
                              .arg(valueText(record.pruneObjectiveValue));
            if (entry.rank > 0 && entry.prunedGroup == 0) {
                panel.title += QStringLiteral(" · 排名 %1").arg(entry.rank);
            }
        } else {
            panel.title = QStringLiteral("解 %1 · %2 根 · 不稳定").arg(entry.number).arg(record.elementCount);
        }
        if (entry.prunedGroup > 0) {
            panel.adopted = true;
            panel.badge = QStringLiteral("→ 剪枝 %1").arg(entry.prunedGroup);
        }
        section.panels.push_back(std::move(panel));
    }
    section.title = QStringLiteral("② 稀疏 LP：%1 个解，%2 个稳定").arg(entries.size()).arg(stableCount);
    return section;
}

TopologyGallerySection pruneSection(const TopologyFindingResult& result) {
    const auto& history = result.history;
    TopologyGallerySection section;
    section.stage = TopologyGalleryStage::Prune;
    const auto runs = pruneRuns(history, isPruneRecord);

    int adoptedRun = -1;
    for (std::size_t r = 0; r < runs.size(); ++r) {
        if (history[static_cast<std::size_t>(runs[r].second - 1)].adopted) {
            adoptedRun = static_cast<int>(r);
        }
    }
    if (adoptedRun < 0 && !runs.empty()) {
        // Older projects: the result itself (no MILP), else the smallest pruned layout.
        const int finalIndex = finalRecordIndex(history);
        for (std::size_t r = 0; r < runs.size() && finalIndex >= 0; ++r) {
            if (history[static_cast<std::size_t>(runs[r].second - 1)].activeCandidateIndices
                == history[static_cast<std::size_t>(finalIndex)].activeCandidateIndices) {
                adoptedRun = static_cast<int>(r);
                break;
            }
        }
        if (adoptedRun < 0) {
            const auto key = [&history, &runs](std::size_t r) {
                const TopologyHistoryRecord& last = history[static_cast<std::size_t>(runs[r].second - 1)];
                return std::make_tuple(last.elementCount, last.pruneObjectiveValue, r);
            };
            std::size_t best = 0;
            for (std::size_t r = 1; r < runs.size(); ++r) {
                if (key(r) < key(best)) {
                    best = r;
                }
            }
            adoptedRun = static_cast<int>(best);
        }
    }

    std::vector<int> order(runs.size());
    for (std::size_t r = 0; r < runs.size(); ++r) {
        order[r] = static_cast<int>(r);
    }
    std::stable_partition(order.begin(), order.end(), [adoptedRun](int r) { return r == adoptedRun; });

    const QString adoptedBadge = milpRan(result) ? QStringLiteral("→ MILP") : QStringLiteral("最终采用");
    for (int r : order) {
        const TopologyHistoryRecord& first = history[static_cast<std::size_t>(runs[static_cast<std::size_t>(r)].first)];
        const int lastIndex = runs[static_cast<std::size_t>(r)].second - 1;
        const TopologyHistoryRecord& last = history[static_cast<std::size_t>(lastIndex)];
        TopologyGalleryPanel panel = layoutPanel(history, lastIndex);
        panel.removedCandidateIndices = setDifference(first.activeCandidateIndices, last.activeCandidateIndices);
        const int number = first.group > 0 ? first.group : r + 1;
        panel.title = panel.removedCandidateIndices.empty()
                          ? QStringLiteral("候选 %1 · %2 根 · 无可删构件").arg(number).arg(last.elementCount)
                          : QStringLiteral("候选 %1 · %2 → %3 根").arg(number).arg(first.elementCount).arg(last.elementCount);
        panel.title += QStringLiteral(" · 代价 %1").arg(valueText(last.pruneObjectiveValue));
        if (r == adoptedRun) {
            panel.adopted = true;
            panel.badge = adoptedBadge;
        }
        section.panels.push_back(std::move(panel));
    }
    section.title = adoptedRun >= 0
                        ? QStringLiteral("③ 剪枝：%1 个候选，采用 %2 根")
                              .arg(runs.size())
                              .arg(history[static_cast<std::size_t>(runs[static_cast<std::size_t>(adoptedRun)].second - 1)].elementCount)
                        : QStringLiteral("③ 剪枝：%1 个候选").arg(runs.size());
    return section;
}

TopologyGallerySection milpSection(const TopologyFindingResult& result) {
    const auto& history = result.history;
    TopologyGallerySection section;
    section.stage = TopologyGalleryStage::Milp;
    const int finalIndex = finalRecordIndex(history);
    const std::vector<int> finalLayout =
        finalIndex >= 0 ? history[static_cast<std::size_t>(finalIndex)].activeCandidateIndices : std::vector<int>();

    std::vector<int> milpIndices;
    for (int i = 0; i < static_cast<int>(history.size()); ++i) {
        if (isMilpRecord(history[static_cast<std::size_t>(i)])) {
            milpIndices.push_back(i);
        }
    }
    const auto pruneRunsOfMilp = pruneRuns(history, isMilpPruneRecord);

    std::vector<TopologyGalleryPanel> stable;
    std::vector<TopologyGalleryPanel> unstable;
    std::vector<TopologyGalleryPanel> adopted;
    for (int index : milpIndices) {
        const TopologyHistoryRecord& record = history[static_cast<std::size_t>(index)];
        TopologyGalleryPanel panel = layoutPanel(history, index);
        const QString round = record.group > 0 ? QStringLiteral("第 %1 轮 · ").arg(record.group) : QString();
        panel.title = record.stable ? QStringLiteral("%1%2 根 · 目标值 %3")
                                          .arg(round)
                                          .arg(record.elementCount)
                                          .arg(valueText(record.pruneObjectiveValue))
                                    : QStringLiteral("%1%2 根 · 不稳定，排除").arg(round).arg(record.elementCount);
        if (record.stable) {
            stable.push_back(std::move(panel));
        } else {
            unstable.push_back(std::move(panel));
        }
    }
    for (const auto& run : pruneRunsOfMilp) {
        const TopologyHistoryRecord& first = history[static_cast<std::size_t>(run.first)];
        const TopologyHistoryRecord& last = history[static_cast<std::size_t>(run.second - 1)];
        TopologyGalleryPanel panel = layoutPanel(history, run.second - 1);
        panel.removedCandidateIndices = setDifference(first.activeCandidateIndices, last.activeCandidateIndices);
        panel.title = QStringLiteral("MILP 结果剪枝 · %1 → %2 根").arg(first.elementCount).arg(last.elementCount);
        stable.push_back(std::move(panel));
    }

    // The adopted layout: the last MILP layout equal to the result, else the result itself
    // (the pruned heuristic layout kept, or no MILP).
    if (finalIndex >= 0) {
        for (auto it = stable.rbegin(); it != stable.rend(); ++it) {
            if (it->memberCandidateIndices == finalLayout) {
                adopted.push_back(std::move(*it));
                stable.erase(std::next(it).base());
                break;
            }
        }
        if (adopted.empty()) {
            const TopologyHistoryRecord& record = history[static_cast<std::size_t>(finalIndex)];
            TopologyGalleryPanel panel = layoutPanel(history, finalIndex);
            panel.title = QStringLiteral("剪枝结果 · %1 根").arg(record.elementCount);
            adopted.push_back(std::move(panel));
        }
        const TopologyHistoryRecord& record = history[static_cast<std::size_t>(finalIndex)];
        adopted.front().adopted = true;
        adopted.front().dimmed = !record.stable;
        adopted.front().badge = QStringLiteral("最终采用");
        if (std::isfinite(result.finalForceRatio)) {
            adopted.front().title += QStringLiteral(" · 内力比 %1").arg(valueText(result.finalForceRatio));
        }
    }
    for (auto* group : {&adopted, &stable, &unstable}) {
        for (auto& panel : *group) {
            section.panels.push_back(std::move(panel));
        }
    }

    if (!milpRan(result)) {
        section.title = QStringLiteral("④ MILP：未运行，采用剪枝结果");
    } else {
        section.title = QStringLiteral("④ MILP：检查 %1 个布置，%2")
                            .arg(milpIndices.size())
                            .arg(result.searchMethod == QStringLiteral("milp_optimal") ? QStringLiteral("已证明最优")
                                                                                       : QStringLiteral("未证明最优"));
    }
    return section;
}

} // namespace

TopologyGallerySection topologyGallerySection(const TopologyFindingResult& result, TopologyGalleryStage stage) {
    switch (stage) {
    case TopologyGalleryStage::GroundStructure:
        return groundStructureSection(result);
    case TopologyGalleryStage::SparseLp:
        return sparseLpSection(result);
    case TopologyGalleryStage::Prune:
        return pruneSection(result);
    case TopologyGalleryStage::Milp:
        return milpSection(result);
    }
    return {};
}

} // namespace gt::mainwindow_tasks
