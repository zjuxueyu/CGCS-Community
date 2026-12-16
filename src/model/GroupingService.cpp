#include "model/GroupingService.h"

#include <QSet>

#include <QVector3D>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {

using FeatureMatrix = std::vector<std::vector<double>>;

constexpr double kEpsilon = 1.0e-12;

// 候选方案总数上限（下拉框里可浏览的方案条数）。
constexpr int kMaxGroupingCandidates = 48;
// 组数阶梯的稠密段上限：真实构件族数量几乎都落在这个区间内，逐个覆盖。
constexpr int kDenseGroupCountLimit = 32;
// 某一维的极差相对于该维量级低于这个比值时视作“常量列 + 浮点噪声”，整列置零。
// 坐标/长度由 float 的 localCoord 算出（FLT_EPSILON ≈ 1.2e-7），直接归一化会把这点
// 抖动拉伸到满量程，等长索被噪声劈开。取 1e-6：比 float 噪声高约一个数量级，
// 又远低于任何有工程意义的差异（1e-4 相对量级已是 5 m 索差 0.5 mm）。
constexpr double kDegenerateSpanRatio = 1.0e-6;

struct NodeFeatureSummary {
    int subnodeCount = 0;
    QVector3D size = QVector3D(0.0f, 0.0f, 0.0f);
    QVector3D center = QVector3D(0.0f, 0.0f, 0.0f);
};

struct ElementFeatureSummary {
    QString displayRole;
    QString parameterMode;
    QVector3D center = QVector3D(0.0f, 0.0f, 0.0f);
    double length = 0.0;
    int subnodeCount = 0;
    double parameterPrimary = 0.0;
};

// 特征列布局：末尾的 radius 让回转对称结构（弦支穹顶 / 轮辐式索桁架 / 环桁架）
// 同一环的构件天然聚到一起——它们半径相同、方位角不同，而 cx/cy 恰恰只编码方位角。
// radius 权重与 cz 取齐（归一化后两者量程一致，等权是中性选择），cx/cy 权重相应减半。
constexpr int kNodeCenterXIndex = 4;
constexpr int kNodeCenterYIndex = 5;
constexpr int kNodeRadiusIndex = 7;

constexpr int kElementCenterXIndex = 7;
constexpr int kElementCenterYIndex = 8;
constexpr int kElementRadiusIndex = 10;

constexpr int kBeamCenterXIndex = 1;
constexpr int kBeamCenterYIndex = 2;
constexpr int kBeamRadiusIndex = 5;

struct NodeFeatureData {
    FeatureMatrix features;
    std::vector<NodeFeatureSummary> summaries;
    std::vector<int> memberIds;
    // [subnodeCount, sizeX, sizeY, sizeZ, cx, cy, cz, radius]
    std::vector<double> weights = {5.0, 2.0, 2.0, 2.0, 0.15, 0.15, 1.0, 1.0};
};

struct ElementFeatureData {
    FeatureMatrix features;
    std::vector<ElementFeatureSummary> summaries;
    std::vector<int> memberIds;
    // [role0, role1, mode0, mode1, parameterPrimary, length, subnodeCount, cx, cy, cz, radius]
    std::vector<double> weights = {5.0, 5.0, 5.0, 5.0, 2.5, 2.0, 1.0, 0.1, 0.1, 1.0, 1.0};
};

struct GroupingQuality {
    double rawScore = 0.0;
    double score = 0.0;
    double withinScore = std::numeric_limits<double>::infinity();
    double betweenScore = 0.0;
    double complexityPenalty = 0.0;
};

struct InternalCandidate {
    int groupCount = 0;
    double tolerance = 0.0;
    std::vector<gt::model::ItemGroup> groups;
    GroupingQuality quality;
};

struct PairDistance {
    int lhs = 0;
    int rhs = 0;
    double distance = 0.0;
};

// 一次 O(N) 分桶得到的分组成员表，按首次出现顺序排列（保证分组编号稳定）。
struct LabelBuckets {
    std::vector<std::vector<int>> members;
};

struct LadderEntry {
    int groupCount = 0;
    double tolerance = 0.0;
    LabelBuckets buckets;
};

struct DisjointSet {
    explicit DisjointSet(int count)
        : parent(static_cast<std::size_t>(count)),
          rank(static_cast<std::size_t>(count), 0) {
        std::iota(parent.begin(), parent.end(), 0);
    }

    int find(int value) {
        int root = value;
        while (parent[static_cast<std::size_t>(root)] != root) {
            root = parent[static_cast<std::size_t>(root)];
        }
        while (parent[static_cast<std::size_t>(value)] != value) {
            const int next = parent[static_cast<std::size_t>(value)];
            parent[static_cast<std::size_t>(value)] = root;
            value = next;
        }
        return root;
    }

    void unite(int lhs, int rhs) {
        int lhsRoot = find(lhs);
        int rhsRoot = find(rhs);
        if (lhsRoot == rhsRoot) {
            return;
        }
        if (rank[static_cast<std::size_t>(lhsRoot)] < rank[static_cast<std::size_t>(rhsRoot)]) {
            std::swap(lhsRoot, rhsRoot);
        }
        parent[static_cast<std::size_t>(rhsRoot)] = lhsRoot;
        if (rank[static_cast<std::size_t>(lhsRoot)] == rank[static_cast<std::size_t>(rhsRoot)]) {
            ++rank[static_cast<std::size_t>(lhsRoot)];
        }
    }

    std::vector<int> parent;
    std::vector<unsigned char> rank;
};

QString formatScalar(double value, int precision = 4) {
    if (!std::isfinite(value) || std::abs(value) < 1.0e-14) {
        value = 0.0;
    }
    return QString::number(value, 'g', precision);
}

QString formatFixed(double value, int precision = 3) {
    if (!std::isfinite(value) || std::abs(value) < 1.0e-14) {
        value = 0.0;
    }
    return QString::number(value, 'f', precision);
}

QString formatVector(const QVector3D& value, int precision = 4) {
    return QStringLiteral("[%1, %2, %3]")
        .arg(formatScalar(value.x(), precision),
             formatScalar(value.y(), precision),
             formatScalar(value.z(), precision));
}

int featureDimension(const FeatureMatrix& features) {
    return features.empty() ? 0 : static_cast<int>(features.front().size());
}

QVector3D meanVector(const std::vector<QVector3D>& vectors) {
    if (vectors.empty()) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }

    QVector3D mean(0.0f, 0.0f, 0.0f);
    for (const QVector3D& value : vectors) {
        mean += value;
    }
    return mean / static_cast<float>(vectors.size());
}

// 以选集在 XY 平面的形心为原点计算半径，避免结构不在世界原点时半径特征失效。
void fillRadiusColumn(FeatureMatrix& features, int centerXIndex, int centerYIndex, int radiusIndex) {
    if (features.empty()) {
        return;
    }
    const int dim = featureDimension(features);
    if (radiusIndex >= dim || centerXIndex >= dim || centerYIndex >= dim) {
        return;
    }

    double sumX = 0.0;
    double sumY = 0.0;
    for (const auto& row : features) {
        sumX += row[static_cast<std::size_t>(centerXIndex)];
        sumY += row[static_cast<std::size_t>(centerYIndex)];
    }
    const double axisX = sumX / static_cast<double>(features.size());
    const double axisY = sumY / static_cast<double>(features.size());

    for (auto& row : features) {
        const double deltaX = row[static_cast<std::size_t>(centerXIndex)] - axisX;
        const double deltaY = row[static_cast<std::size_t>(centerYIndex)] - axisY;
        row[static_cast<std::size_t>(radiusIndex)] = std::sqrt(deltaX * deltaX + deltaY * deltaY);
    }
}

FeatureMatrix normalizeFeatures(const FeatureMatrix& features) {
    FeatureMatrix normalized = features;
    if (features.empty()) {
        return normalized;
    }

    const int dim = featureDimension(features);
    std::vector<double> mins(static_cast<std::size_t>(dim), std::numeric_limits<double>::infinity());
    std::vector<double> maxs(static_cast<std::size_t>(dim), -std::numeric_limits<double>::infinity());
    for (const auto& row : features) {
        for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
            mins[static_cast<std::size_t>(dimIdx)] = std::min(mins[static_cast<std::size_t>(dimIdx)], row[static_cast<std::size_t>(dimIdx)]);
            maxs[static_cast<std::size_t>(dimIdx)] = std::max(maxs[static_cast<std::size_t>(dimIdx)], row[static_cast<std::size_t>(dimIdx)]);
        }
    }

    // 退化列直接置零：只用 max(span, eps) 防除零会把纯浮点噪声拉伸成满量程的一等特征，
    // 等长索会被 1e-7 量级的长度抖动劈开。
    std::vector<double> inverseSpans(static_cast<std::size_t>(dim), 0.0);
    for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
        const double minValue = mins[static_cast<std::size_t>(dimIdx)];
        const double maxValue = maxs[static_cast<std::size_t>(dimIdx)];
        const double span = maxValue - minValue;
        const double magnitude = std::max({std::abs(minValue), std::abs(maxValue), 1.0});
        inverseSpans[static_cast<std::size_t>(dimIdx)] =
            span > kDegenerateSpanRatio * magnitude ? 1.0 / span : 0.0;
    }

    for (auto& row : normalized) {
        for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
            row[static_cast<std::size_t>(dimIdx)] =
                (row[static_cast<std::size_t>(dimIdx)] - mins[static_cast<std::size_t>(dimIdx)])
                * inverseSpans[static_cast<std::size_t>(dimIdx)];
        }
    }
    return normalized;
}

FeatureMatrix transformFeatures(const FeatureMatrix& features, const std::vector<double>& weights) {
    FeatureMatrix transformed = normalizeFeatures(features);
    if (transformed.empty() || weights.empty()) {
        return transformed;
    }

    const int dim = featureDimension(transformed);
    if (static_cast<int>(weights.size()) != dim) {
        return transformed;
    }

    for (auto& row : transformed) {
        for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
            row[static_cast<std::size_t>(dimIdx)] *= weights[static_cast<std::size_t>(dimIdx)];
        }
    }
    return transformed;
}

// 单链接聚类在任一阈值下的连通分量，与最小生成树在该阈值下的连通分量完全等价
// （MST 保持所有点对的 minimax 距离）。因此只需 N-1 条 MST 边，不必物化 N(N-1)/2 个点对：
// 内存 O(N^2) → O(N)，也不再需要对 N^2 个元素排序。
// Prim 稠密版：O(N^2 * dim) 时间、零额外分配。
std::vector<PairDistance> computeMinimumSpanningTree(const FeatureMatrix& transformed) {
    const int itemCount = static_cast<int>(transformed.size());
    std::vector<PairDistance> edges;
    if (itemCount <= 1) {
        return edges;
    }

    const int dim = featureDimension(transformed);
    const double scaleValue = std::max(std::sqrt(static_cast<double>(dim)), 1.0);
    const double inverseScaleSquared = 1.0 / (scaleValue * scaleValue);

    edges.reserve(static_cast<std::size_t>(itemCount - 1));
    std::vector<char> inTree(static_cast<std::size_t>(itemCount), 0);
    std::vector<double> bestSquared(static_cast<std::size_t>(itemCount), std::numeric_limits<double>::infinity());
    std::vector<int> bestFrom(static_cast<std::size_t>(itemCount), -1);

    int current = 0;
    inTree[0] = 1;
    for (int added = 1; added < itemCount; ++added) {
        const double* currentRow = transformed[static_cast<std::size_t>(current)].data();
        double frontierBest = std::numeric_limits<double>::infinity();
        int frontierIndex = -1;
        for (int other = 0; other < itemCount; ++other) {
            if (inTree[static_cast<std::size_t>(other)] != 0) {
                continue;
            }
            const double* otherRow = transformed[static_cast<std::size_t>(other)].data();
            double squaredDistance = 0.0;
            for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
                const double delta = currentRow[dimIdx] - otherRow[dimIdx];
                squaredDistance += delta * delta;
            }
            squaredDistance *= inverseScaleSquared;
            if (squaredDistance < bestSquared[static_cast<std::size_t>(other)]) {
                bestSquared[static_cast<std::size_t>(other)] = squaredDistance;
                bestFrom[static_cast<std::size_t>(other)] = current;
            }
            if (bestSquared[static_cast<std::size_t>(other)] < frontierBest) {
                frontierBest = bestSquared[static_cast<std::size_t>(other)];
                frontierIndex = other;
            }
        }
        if (frontierIndex < 0) {
            break;
        }
        inTree[static_cast<std::size_t>(frontierIndex)] = 1;
        edges.push_back(PairDistance{bestFrom[static_cast<std::size_t>(frontierIndex)],
                                     frontierIndex,
                                     std::sqrt(frontierBest)});
        current = frontierIndex;
    }

    std::sort(edges.begin(), edges.end(), [](const PairDistance& lhs, const PairDistance& rhs) {
        return lhs.distance < rhs.distance;
    });
    return edges;
}

// 一次 O(N) 遍历同时得到组数与各组成员，替代此前“每个标签再全表扫一遍”的三处 O(G*N)。
LabelBuckets bucketsFromDisjointSet(DisjointSet& disjointSet, int itemCount) {
    LabelBuckets buckets;
    if (itemCount <= 0) {
        return buckets;
    }

    std::unordered_map<int, int> slotByRoot;
    slotByRoot.reserve(static_cast<std::size_t>(itemCount) * 2);
    for (int itemIdx = 0; itemIdx < itemCount; ++itemIdx) {
        const int root = disjointSet.find(itemIdx);
        auto it = slotByRoot.find(root);
        if (it == slotByRoot.end()) {
            it = slotByRoot.emplace(root, static_cast<int>(buckets.members.size())).first;
            buckets.members.emplace_back();
        }
        buckets.members[static_cast<std::size_t>(it->second)].push_back(itemIdx);
    }
    return buckets;
}

// MST 边升序合并前 (itemCount - g) 条，恰好得到 g 个簇——组数可以被精确命中。
// 此前按“距离数组下标”均匀采样阈值，48 个采样点常常只落在 8 种分区上，
// 且具体是哪 8 种完全取决于距离分布，用户想要的组数可能根本不在列表里。
std::vector<LadderEntry> buildGroupCountLadder(int itemCount,
                                               const std::vector<PairDistance>& mstAscending) {
    std::vector<LadderEntry> ladder;
    if (itemCount <= 0) {
        return ladder;
    }

    std::vector<int> targets;
    targets.reserve(static_cast<std::size_t>(kMaxGroupingCandidates));
    const int denseLimit = std::min(itemCount, kDenseGroupCountLimit);
    for (int groupCount = 1; groupCount <= denseLimit; ++groupCount) {
        targets.push_back(groupCount);
    }
    // 剩余预算按几何间距铺到 itemCount，保证极细分区也仍然可选。
    if (denseLimit < itemCount) {
        const int tailCount = kMaxGroupingCandidates - denseLimit;
        for (int tailIdx = 1; tailIdx <= tailCount; ++tailIdx) {
            const double ratio = static_cast<double>(tailIdx) / static_cast<double>(tailCount);
            const double value = static_cast<double>(denseLimit)
                                 * std::pow(static_cast<double>(itemCount) / static_cast<double>(denseLimit), ratio);
            targets.push_back(std::clamp(static_cast<int>(std::llround(value)), 1, itemCount));
        }
    }
    std::sort(targets.begin(), targets.end());
    targets.erase(std::unique(targets.begin(), targets.end()), targets.end());

    // 组数从大到小走，边指针单向前进，整体 O(N α(N)) 而不是每个阈值重来一次。
    DisjointSet disjointSet(itemCount);
    int clusterCount = itemCount;
    double lastMergedDistance = 0.0;
    std::size_t edgeIndex = 0;
    ladder.reserve(targets.size());
    for (auto targetIt = targets.rbegin(); targetIt != targets.rend(); ++targetIt) {
        const int target = *targetIt;
        while (clusterCount > target && edgeIndex < mstAscending.size()) {
            const PairDistance& edge = mstAscending[edgeIndex++];
            if (disjointSet.find(edge.lhs) == disjointSet.find(edge.rhs)) {
                continue;
            }
            disjointSet.unite(edge.lhs, edge.rhs);
            lastMergedDistance = edge.distance;
            --clusterCount;
        }

        // 与当前高度等距的边一并合并。回转对称结构里大量距离完全相等，
        // 若停在并列中间，6 根对称索会被随意劈成 4+2；宁可组数落到最近的可达值，
        // 也不做任意的并列切分。这样每个方案都是某个容差下的完整单链接分区。
        while (edgeIndex < mstAscending.size()
               && mstAscending[edgeIndex].distance <= lastMergedDistance + kEpsilon) {
            const PairDistance& edge = mstAscending[edgeIndex++];
            if (disjointSet.find(edge.lhs) == disjointSet.find(edge.rhs)) {
                continue;
            }
            disjointSet.unite(edge.lhs, edge.rhs);
            --clusterCount;
        }

        // 组数严格递减，重复的目标只会紧邻出现，一次比较即可去重。
        if (!ladder.empty() && ladder.back().groupCount == clusterCount) {
            continue;
        }

        LadderEntry entry;
        entry.groupCount = clusterCount;
        entry.tolerance = lastMergedDistance;
        entry.buckets = bucketsFromDisjointSet(disjointSet, itemCount);
        ladder.push_back(std::move(entry));
        if (clusterCount <= 1) {
            break;
        }
    }

    std::reverse(ladder.begin(), ladder.end());
    return ladder;
}

GroupingQuality evaluateGroupingQuality(const FeatureMatrix& transformedFeatures,
                                        const LabelBuckets& buckets) {
    GroupingQuality quality;
    const int itemCount = static_cast<int>(transformedFeatures.size());
    const int groupCount = static_cast<int>(buckets.members.size());
    if (itemCount == 0 || groupCount <= 0) {
        return quality;
    }
    if (groupCount >= itemCount) {
        quality.withinScore = 0.0;
        return quality;
    }

    const int dim = featureDimension(transformedFeatures);
    std::vector<double> overallCentroid(static_cast<std::size_t>(dim), 0.0);
    for (const auto& row : transformedFeatures) {
        for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
            overallCentroid[static_cast<std::size_t>(dimIdx)] += row[static_cast<std::size_t>(dimIdx)];
        }
    }
    for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
        overallCentroid[static_cast<std::size_t>(dimIdx)] /= static_cast<double>(itemCount);
    }

    std::vector<double> centroid(static_cast<std::size_t>(dim), 0.0);
    double withinScatter = 0.0;
    double betweenScatter = 0.0;
    for (const auto& memberIndices : buckets.members) {
        if (memberIndices.empty()) {
            continue;
        }

        std::fill(centroid.begin(), centroid.end(), 0.0);
        for (int memberIdx : memberIndices) {
            const auto& row = transformedFeatures[static_cast<std::size_t>(memberIdx)];
            for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
                centroid[static_cast<std::size_t>(dimIdx)] += row[static_cast<std::size_t>(dimIdx)];
            }
        }
        for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
            centroid[static_cast<std::size_t>(dimIdx)] /= static_cast<double>(memberIndices.size());
        }

        for (int memberIdx : memberIndices) {
            const auto& row = transformedFeatures[static_cast<std::size_t>(memberIdx)];
            double squaredDistance = 0.0;
            for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
                const double delta = row[static_cast<std::size_t>(dimIdx)] - centroid[static_cast<std::size_t>(dimIdx)];
                squaredDistance += delta * delta;
            }
            withinScatter += squaredDistance;
        }

        double centroidOffset = 0.0;
        for (int dimIdx = 0; dimIdx < dim; ++dimIdx) {
            const double delta = centroid[static_cast<std::size_t>(dimIdx)] - overallCentroid[static_cast<std::size_t>(dimIdx)];
            centroidOffset += delta * delta;
        }
        betweenScatter += static_cast<double>(memberIndices.size()) * centroidOffset;
    }

    const double withinScore = withinScatter / std::max(itemCount, 1);
    const double betweenScore = betweenScatter / std::max(itemCount, 1);

    double rawScore = 0.0;
    if (groupCount > 1 && itemCount > groupCount) {
        const double numerator = betweenScatter / std::max(groupCount - 1, 1);
        const double denominator = withinScatter / std::max(itemCount - groupCount, 1);
        if (denominator <= kEpsilon) {
            rawScore = numerator <= kEpsilon ? 0.0 : numerator / kEpsilon;
        } else {
            rawScore = numerator / denominator;
        }
    }

    const double complexityPenalty = std::pow(static_cast<double>(itemCount - groupCount)
                                                  / std::max(itemCount - 1, 1),
                                              2.5);

    quality.rawScore = rawScore;
    quality.score = rawScore * complexityPenalty;
    quality.withinScore = withinScore;
    quality.betweenScore = betweenScore;
    quality.complexityPenalty = complexityPenalty;
    return quality;
}

std::vector<double> normalizeCandidateScores(const std::vector<double>& scoreValues) {
    if (scoreValues.empty()) {
        return {};
    }

    const auto [minIt, maxIt] = std::minmax_element(scoreValues.begin(), scoreValues.end());
    const double minScore = *minIt;
    const double maxScore = *maxIt;
    std::vector<double> normalized(scoreValues.size(), 0.0);
    if (!std::isfinite(minScore) || !std::isfinite(maxScore)) {
        return normalized;
    }
    if (std::abs(maxScore - minScore) <= kEpsilon) {
        if (maxScore > kEpsilon) {
            std::fill(normalized.begin(), normalized.end(), 1.0);
        }
        return normalized;
    }
    for (std::size_t idx = 0; idx < scoreValues.size(); ++idx) {
        normalized[idx] = (scoreValues[idx] - minScore) / (maxScore - minScore);
    }
    return normalized;
}

void appendNodeFeature(const gt::model::GeneralizedNode& node, NodeFeatureData& data) {
    QVector3D center(0.0f, 0.0f, 0.0f);
    QVector3D span(0.0f, 0.0f, 0.0f);
    const int subnodeCount = static_cast<int>(node.subnodes.size());
    if (!node.subnodes.empty()) {
        QVector3D minPoint = node.subnodes.front().localCoord;
        QVector3D maxPoint = node.subnodes.front().localCoord;
        for (const auto& subnode : node.subnodes) {
            center += subnode.localCoord;
            minPoint.setX(std::min(minPoint.x(), subnode.localCoord.x()));
            minPoint.setY(std::min(minPoint.y(), subnode.localCoord.y()));
            minPoint.setZ(std::min(minPoint.z(), subnode.localCoord.z()));
            maxPoint.setX(std::max(maxPoint.x(), subnode.localCoord.x()));
            maxPoint.setY(std::max(maxPoint.y(), subnode.localCoord.y()));
            maxPoint.setZ(std::max(maxPoint.z(), subnode.localCoord.z()));
        }
        center /= static_cast<float>(node.subnodes.size());
        span = maxPoint - minPoint;
    }

    data.memberIds.push_back(node.id);
    data.features.push_back({
        static_cast<double>(subnodeCount),
        static_cast<double>(span.x()),
        static_cast<double>(span.y()),
        static_cast<double>(span.z()),
        static_cast<double>(center.x()),
        static_cast<double>(center.y()),
        static_cast<double>(center.z()),
        0.0 // radius，全部特征建完后统一回填
    });
    data.summaries.push_back(NodeFeatureSummary{subnodeCount, span, center});
}

// selectedMemberIds 为 nullptr 表示全模型。用哈希集合过滤并按模型顺序遍历，
// 既避免了此前“先建全模型特征、再对每个选中 id 做 std::find”的 O(S*N)，
// 也让分组结果与用户的点选顺序无关。
NodeFeatureData buildNodeFeatureData(const gt::model::GuiModel& guiModel,
                                     const std::vector<int>* selectedMemberIds) {
    NodeFeatureData data;
    std::unordered_set<int> selectedIdSet;
    if (selectedMemberIds != nullptr) {
        if (selectedMemberIds->empty()) {
            return data;
        }
        selectedIdSet.reserve(selectedMemberIds->size() * 2);
        selectedIdSet.insert(selectedMemberIds->begin(), selectedMemberIds->end());
    }

    const auto& nodes = guiModel.generalizedNodes();
    const std::size_t expected = selectedMemberIds != nullptr ? selectedMemberIds->size() : nodes.size();
    data.features.reserve(expected);
    data.summaries.reserve(expected);
    data.memberIds.reserve(expected);

    for (const auto& node : nodes) {
        if (selectedMemberIds != nullptr && selectedIdSet.count(node.id) == 0) {
            continue;
        }
        appendNodeFeature(node, data);
    }

    fillRadiusColumn(data.features, kNodeCenterXIndex, kNodeCenterYIndex, kNodeRadiusIndex);
    return data;
}

std::vector<double> encodeRole(const QString& role) {
    if (gt::model::isStrutRole(role)) {
        return {0.0, 1.0};
    }
    return {1.0, 0.0};
}

std::vector<double> encodeControlMode(int analysisType) {
    switch (analysisType) {
    case 0:
        return {1.0, 0.0};
    case 1:
        return {0.0, 1.0};
    default:
        return {0.0, 0.0};
    }
}

double extractElementPrimaryParameter(const gt::model::Element& element) {
    return element.analysisType == 0 ? element.forceValue : element.stiffness;
}

QString controlModeName(int analysisType) {
    switch (analysisType) {
    case 0:
        return QStringLiteral("force control");
    case 1:
        return QStringLiteral("length control");
    default:
        return QStringLiteral("type %1").arg(analysisType);
    }
}

void appendElementFeature(const gt::model::GuiModel& guiModel,
                          const gt::model::Element& element,
                          ElementFeatureData& data) {
    QVector3D center(0.0f, 0.0f, 0.0f);
    int validPointCount = 0;
    for (int subnodeId : element.subnodeIds) {
        const gt::model::Subnode* subnode = guiModel.findSubnode(subnodeId);
        if (subnode == nullptr) {
            continue;
        }
        center += subnode->localCoord;
        ++validPointCount;
    }
    if (validPointCount > 0) {
        center /= static_cast<float>(validPointCount);
    }

    const double currentLength = guiModel.sequenceLength(element.subnodeIds);
    const double parameterPrimary = extractElementPrimaryParameter(element);
    const std::vector<double> roleOneHot = encodeRole(element.role);
    const std::vector<double> modeOneHot = encodeControlMode(element.analysisType);
    const int subnodeCount = static_cast<int>(element.subnodeIds.size());

    data.memberIds.push_back(element.id);
    data.features.push_back({
        roleOneHot[0],
        roleOneHot[1],
        modeOneHot[0],
        modeOneHot[1],
        parameterPrimary,
        currentLength,
        static_cast<double>(subnodeCount),
        static_cast<double>(center.x()),
        static_cast<double>(center.y()),
        static_cast<double>(center.z()),
        0.0 // radius，全部特征建完后统一回填
    });
    data.summaries.push_back(ElementFeatureSummary{
        element.role.trimmed().isEmpty() ? QStringLiteral("Cable") : element.role.trimmed(),
        controlModeName(element.analysisType),
        center,
        currentLength,
        subnodeCount,
        parameterPrimary
    });
}

ElementFeatureData buildElementFeatureData(const gt::model::GuiModel& guiModel,
                                           const std::vector<int>* selectedMemberIds) {
    ElementFeatureData data;
    std::unordered_set<int> selectedIdSet;
    if (selectedMemberIds != nullptr) {
        if (selectedMemberIds->empty()) {
            return data;
        }
        selectedIdSet.reserve(selectedMemberIds->size() * 2);
        selectedIdSet.insert(selectedMemberIds->begin(), selectedMemberIds->end());
    }

    const auto& elements = guiModel.elements();
    const std::size_t expected = selectedMemberIds != nullptr ? selectedMemberIds->size() : elements.size();
    data.features.reserve(expected);
    data.summaries.reserve(expected);
    data.memberIds.reserve(expected);

    for (const auto& element : elements) {
        // 膜单元的角色 one-hot 与索相同会导致混组，索杆分组里直接排除。
        if (gt::model::isMembraneElement(element)) {
            continue;
        }
        if (selectedMemberIds != nullptr && selectedIdSet.count(element.id) == 0) {
            continue;
        }
        appendElementFeature(guiModel, element, data);
    }

    fillRadiusColumn(data.features, kElementCenterXIndex, kElementCenterYIndex, kElementRadiusIndex);
    return data;
}

ElementFeatureData buildBeamFeatureData(const gt::model::GuiModel& guiModel,
                                        const std::vector<int>* selectedMemberIds) {
    ElementFeatureData data;
    // 梁特征 6 维：[长度, cx, cy, cz, 截面积, radius]，权重按“截面 > 长度 > 位置”配置。
    data.weights = {2.0, 0.1, 0.1, 0.5, 5.0, 0.5};

    std::unordered_set<int> selectedIdSet;
    if (selectedMemberIds != nullptr) {
        if (selectedMemberIds->empty()) {
            return data;
        }
        selectedIdSet.reserve(selectedMemberIds->size() * 2);
        selectedIdSet.insert(selectedMemberIds->begin(), selectedMemberIds->end());
    }

    const auto& beams = guiModel.beamElements();
    const std::size_t expected = selectedMemberIds != nullptr ? selectedMemberIds->size() : beams.size();
    data.features.reserve(expected);
    data.summaries.reserve(expected);
    data.memberIds.reserve(expected);

    for (const auto& beam : beams) {
        if (!beam.enabled) {
            continue;
        }
        if (selectedMemberIds != nullptr && selectedIdSet.count(beam.id) == 0) {
            continue;
        }

        const gt::model::Subnode* start = guiModel.findSubnode(beam.startSubnodeId);
        const gt::model::Subnode* end = guiModel.findSubnode(beam.endSubnodeId);
        QVector3D center(0.0f, 0.0f, 0.0f);
        double length = 0.0;
        if (start != nullptr && end != nullptr) {
            center = 0.5f * (start->localCoord + end->localCoord);
            length = static_cast<double>((end->localCoord - start->localCoord).length());
        } else {
            const gt::math::Vector3 delta = beam.referenceEnd - beam.referenceStart;
            center = QVector3D(static_cast<float>(0.5 * (beam.referenceStart.x() + beam.referenceEnd.x())),
                               static_cast<float>(0.5 * (beam.referenceStart.y() + beam.referenceEnd.y())),
                               static_cast<float>(0.5 * (beam.referenceStart.z() + beam.referenceEnd.z())));
            length = delta.norm();
        }

        data.memberIds.push_back(beam.id);
        data.features.push_back({
            length,
            static_cast<double>(center.x()),
            static_cast<double>(center.y()),
            static_cast<double>(center.z()),
            beam.area,
            0.0 // radius，全部特征建完后统一回填
        });
        data.summaries.push_back(ElementFeatureSummary{
            QStringLiteral("梁"),
            QStringLiteral("共旋梁"),
            center,
            length,
            2,
            beam.area
        });
    }

    fillRadiusColumn(data.features, kBeamCenterXIndex, kBeamCenterYIndex, kBeamRadiusIndex);
    return data;
}

QString makeNodeGroupSummary(const std::vector<NodeFeatureSummary>& summaries,
                             const std::vector<int>& memberIndices) {
    if (memberIndices.empty()) {
        return {};
    }

    std::vector<QVector3D> sizes;
    std::vector<QVector3D> centers;
    sizes.reserve(memberIndices.size());
    centers.reserve(memberIndices.size());
    double subnodeCountSum = 0.0;
    for (int memberIdx : memberIndices) {
        const NodeFeatureSummary& summary = summaries[static_cast<std::size_t>(memberIdx)];
        sizes.push_back(summary.size);
        centers.push_back(summary.center);
        subnodeCountSum += static_cast<double>(summary.subnodeCount);
    }

    return QStringLiteral("memberCount: %1 | subnodeCountMean: %2 | sizeMean: %3 | centerMean: %4")
        .arg(memberIndices.size())
        .arg(formatScalar(subnodeCountSum / static_cast<double>(memberIndices.size())))
        .arg(formatVector(meanVector(sizes)))
        .arg(formatVector(meanVector(centers)));
}

QString makeElementGroupSummary(const std::vector<ElementFeatureSummary>& summaries,
                                const std::vector<int>& memberIndices) {
    if (memberIndices.empty()) {
        return {};
    }

    std::vector<QVector3D> centers;
    centers.reserve(memberIndices.size());
    double lengthSum = 0.0;
    double subnodeCountSum = 0.0;
    double parameterSum = 0.0;
    for (int memberIdx : memberIndices) {
        const ElementFeatureSummary& summary = summaries[static_cast<std::size_t>(memberIdx)];
        centers.push_back(summary.center);
        lengthSum += summary.length;
        subnodeCountSum += static_cast<double>(summary.subnodeCount);
        parameterSum += summary.parameterPrimary;
    }

    const ElementFeatureSummary& first = summaries[static_cast<std::size_t>(memberIndices.front())];
    return QStringLiteral("memberCount: %1 | lengthMean: %2 | subnodeCountMean: %3 | centerMean: %4 | parameterPrimaryMean: %5 | displayRole: %6 | parameterMode: %7")
        .arg(memberIndices.size())
        .arg(formatScalar(lengthSum / static_cast<double>(memberIndices.size())))
        .arg(formatScalar(subnodeCountSum / static_cast<double>(memberIndices.size())))
        .arg(formatVector(meanVector(centers)))
        .arg(formatScalar(parameterSum / static_cast<double>(memberIndices.size())))
        .arg(first.displayRole)
        .arg(first.parameterMode);
}

// objectType / namePrefix 由调用方显式给出。此前靠 displayRole 是否等于 "梁" 来判断，
// 一旦该字符串被翻译就会静默把梁组标成 element 组。
template <typename SummaryFn>
std::vector<gt::model::ItemGroup> buildGroupsFromBuckets(const LabelBuckets& buckets,
                                                         const std::vector<int>& memberIds,
                                                         const QString& objectType,
                                                         const QString& namePrefix,
                                                         SummaryFn&& makeSummary) {
    std::vector<gt::model::ItemGroup> groups;
    groups.reserve(buckets.members.size());
    int nextId = 1;
    for (const auto& memberIndices : buckets.members) {
        if (memberIndices.empty()) {
            continue;
        }

        std::vector<int> groupMemberIds;
        groupMemberIds.reserve(memberIndices.size());
        for (int memberIdx : memberIndices) {
            groupMemberIds.push_back(memberIds[static_cast<std::size_t>(memberIdx)]);
        }

        gt::model::ItemGroup group;
        group.id = nextId++;
        group.name = QStringLiteral("%1 %2").arg(namePrefix).arg(group.id);
        group.objectType = objectType;
        group.memberIds = std::move(groupMemberIds);
        group.summary = makeSummary(memberIndices);
        groups.push_back(std::move(group));
    }
    return groups;
}

gt::model::GroupingCandidate makePublicCandidate(const QString& targetType,
                                                 InternalCandidate&& candidate,
                                                 double normalizedScore,
                                                 int candidateId) {
    gt::model::GroupingCandidate publicCandidate;
    publicCandidate.id = candidateId;
    publicCandidate.targetType = targetType;
    publicCandidate.groupCount = candidate.groupCount;
    publicCandidate.tolerance = candidate.tolerance;
    publicCandidate.rawScore = candidate.quality.rawScore;
    publicCandidate.score = normalizedScore;
    publicCandidate.withinScore = candidate.quality.withinScore;
    publicCandidate.betweenScore = candidate.quality.betweenScore;
    publicCandidate.complexityPenalty = candidate.quality.complexityPenalty;
    publicCandidate.label = QStringLiteral("%1 groups | score %2")
                                .arg(candidate.groupCount)
                                .arg(formatFixed(normalizedScore, 3));
    publicCandidate.previewText =
        QStringLiteral("Tolerance: %1\nScore: %2\nRaw score: %3\nWithin-group spread: %4\nBetween-group separation: %5\nComplexity penalty: %6")
            .arg(formatScalar(candidate.tolerance))
            .arg(formatFixed(normalizedScore, 3))
            .arg(formatScalar(candidate.quality.rawScore))
            .arg(formatScalar(candidate.quality.withinScore))
            .arg(formatScalar(candidate.quality.betweenScore))
            .arg(formatScalar(candidate.quality.complexityPenalty));
    publicCandidate.groups = std::move(candidate.groups);
    return publicCandidate;
}

// 节点/单元/梁共用的候选生成管线：变换 → MST → 组数阶梯 → 排序 → 归一化打分。
template <typename GroupBuilder>
std::vector<gt::model::GroupingCandidate> buildCandidatesPipeline(const QString& targetType,
                                                                  const FeatureMatrix& features,
                                                                  const std::vector<double>& weights,
                                                                  GroupBuilder&& buildGroups) {
    if (features.empty()) {
        return {};
    }
    const FeatureMatrix transformed = transformFeatures(features, weights);
    const int itemCount = static_cast<int>(transformed.size());
    const std::vector<PairDistance> mstEdges = computeMinimumSpanningTree(transformed);
    const std::vector<LadderEntry> ladder = buildGroupCountLadder(itemCount, mstEdges);

    std::vector<InternalCandidate> internalCandidates;
    internalCandidates.reserve(ladder.size());
    for (const LadderEntry& entry : ladder) {
        InternalCandidate candidate;
        candidate.tolerance = entry.tolerance;
        candidate.groups = buildGroups(entry.buckets);
        candidate.groupCount = static_cast<int>(candidate.groups.size());
        candidate.quality = evaluateGroupingQuality(transformed, entry.buckets);
        internalCandidates.push_back(std::move(candidate));
    }

    // 阶梯保证组数两两不同，因此 score 降序 + 组数升序已是全序，无需再去重。
    std::sort(internalCandidates.begin(),
              internalCandidates.end(),
              [](const InternalCandidate& lhs, const InternalCandidate& rhs) {
                  if (lhs.quality.score > rhs.quality.score + kEpsilon) {
                      return true;
                  }
                  if (rhs.quality.score > lhs.quality.score + kEpsilon) {
                      return false;
                  }
                  return lhs.groupCount < rhs.groupCount;
              });

    std::vector<double> rawScores;
    rawScores.reserve(internalCandidates.size());
    for (const auto& candidate : internalCandidates) {
        rawScores.push_back(candidate.quality.score);
    }
    const std::vector<double> normalizedScores = normalizeCandidateScores(rawScores);

    std::vector<gt::model::GroupingCandidate> candidates;
    candidates.reserve(internalCandidates.size());
    for (std::size_t idx = 0; idx < internalCandidates.size(); ++idx) {
        candidates.push_back(makePublicCandidate(targetType,
                                                 std::move(internalCandidates[idx]),
                                                 normalizedScores[idx],
                                                 static_cast<int>(idx) + 1));
    }
    return candidates;
}

std::vector<gt::model::GroupingCandidate> buildNodeCandidates(const gt::model::GuiModel& guiModel,
                                                              const std::vector<int>* selectedMemberIds) {
    const NodeFeatureData data = buildNodeFeatureData(guiModel, selectedMemberIds);
    return buildCandidatesPipeline(QStringLiteral("nodes"),
                                   data.features,
                                   data.weights,
                                   [&data](const LabelBuckets& buckets) {
                                       return buildGroupsFromBuckets(
                                           buckets,
                                           data.memberIds,
                                           QStringLiteral("node"),
                                           QStringLiteral("节点组"),
                                           [&data](const std::vector<int>& memberIndices) {
                                               return makeNodeGroupSummary(data.summaries, memberIndices);
                                           });
                                   });
}

std::vector<gt::model::GroupingCandidate> buildElementCandidates(const gt::model::GuiModel& guiModel,
                                                                 const std::vector<int>* selectedMemberIds) {
    const ElementFeatureData data = buildElementFeatureData(guiModel, selectedMemberIds);
    return buildCandidatesPipeline(QStringLiteral("elements"),
                                   data.features,
                                   data.weights,
                                   [&data](const LabelBuckets& buckets) {
                                       return buildGroupsFromBuckets(
                                           buckets,
                                           data.memberIds,
                                           QStringLiteral("element"),
                                           QStringLiteral("单元组"),
                                           [&data](const std::vector<int>& memberIndices) {
                                               return makeElementGroupSummary(data.summaries, memberIndices);
                                           });
                                   });
}

std::vector<gt::model::GroupingCandidate> buildBeamCandidatesInternal(const gt::model::GuiModel& guiModel,
                                                                      const std::vector<int>* selectedMemberIds) {
    const ElementFeatureData data = buildBeamFeatureData(guiModel, selectedMemberIds);
    return buildCandidatesPipeline(QStringLiteral("beams"),
                                   data.features,
                                   data.weights,
                                   [&data](const LabelBuckets& buckets) {
                                       return buildGroupsFromBuckets(
                                           buckets,
                                           data.memberIds,
                                           QStringLiteral("beam"),
                                           QStringLiteral("梁单元组"),
                                           [&data](const std::vector<int>& memberIndices) {
                                               return makeElementGroupSummary(data.summaries, memberIndices);
                                           });
                                   });
}

} // namespace

namespace gt::model {

std::vector<GroupingCandidate> GroupingService::buildCandidates(const GuiModel& guiModel,
                                                                const QString& targetType) {
    const QString normalized = targetType.trimmed().toLower();
    if (normalized == QStringLiteral("elements") || normalized == QStringLiteral("element")) {
        return buildElementCandidates(guiModel, nullptr);
    }
    if (normalized == QStringLiteral("nodes") || normalized == QStringLiteral("node")) {
        return buildNodeCandidates(guiModel, nullptr);
    }
    if (normalized == QStringLiteral("beams") || normalized == QStringLiteral("beam")) {
        return buildBeamCandidatesInternal(guiModel, nullptr);
    }
    return {};
}

std::vector<GroupingCandidate> GroupingService::buildCandidates(const GuiModel& guiModel,
                                                                const QString& targetType,
                                                                const std::vector<int>& memberIds) {
    const QString normalized = targetType.trimmed().toLower();
    if (normalized == QStringLiteral("elements") || normalized == QStringLiteral("element")) {
        return buildElementCandidates(guiModel, &memberIds);
    }
    if (normalized == QStringLiteral("nodes") || normalized == QStringLiteral("node")) {
        return buildNodeCandidates(guiModel, &memberIds);
    }
    if (normalized == QStringLiteral("beams") || normalized == QStringLiteral("beam")) {
        return buildBeamCandidatesInternal(guiModel, &memberIds);
    }
    return {};
}

std::vector<GroupingCandidate> GroupingService::buildBeamCandidates(const GuiModel& guiModel,
                                                                    const std::vector<int>& memberIds) {
    return buildBeamCandidatesInternal(guiModel, &memberIds);
}

namespace {

QString normalizedGroupTarget(const QString& targetType) {
    const QString normalized = targetType.trimmed().toLower();
    if (normalized == QStringLiteral("node") || normalized == QStringLiteral("nodes")) return QStringLiteral("nodes");
    if (normalized == QStringLiteral("beam") || normalized == QStringLiteral("beams")) return QStringLiteral("beams");
    if (normalized == QStringLiteral("element") || normalized == QStringLiteral("elements")
        || normalized == QStringLiteral("line")) {
        return QStringLiteral("elements");
    }
    return QString();
}

bool isBeamItemGroup(const ItemGroup& group) {
    return group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0;
}

// 同一类的现有分组（节点组 / 单元组 / 梁单元组）。
std::vector<ItemGroup> groupsOfTarget(const GuiModel& model, const QString& target) {
    if (target == QStringLiteral("nodes")) {
        return model.nodeGroups();
    }
    std::vector<ItemGroup> groups;
    for (const ItemGroup& group : model.elementGroups()) {
        if (isBeamItemGroup(group) == (target == QStringLiteral("beams"))) {
            groups.push_back(group);
        }
    }
    return groups;
}

void storeGroups(GuiModel& model, const QString& target, std::vector<ItemGroup> groups) {
    if (target == QStringLiteral("nodes")) {
        model.setNodeGroups(std::move(groups));
    } else if (target == QStringLiteral("beams")) {
        model.setBeamElementGroups(std::move(groups));
    } else {
        model.setElementGroups(std::move(groups));
    }
}

// 同类既有分组去掉 moved 中的成员（移空的分组删除）。
std::vector<ItemGroup> groupsWithoutMembers(const GuiModel& model, const QString& target, const QSet<int>& moved) {
    std::vector<ItemGroup> remainingGroups;
    for (ItemGroup group : groupsOfTarget(model, target)) {
        std::vector<int> remaining;
        for (int memberId : group.memberIds) {
            if (!moved.contains(memberId)) {
                remaining.push_back(memberId);
            }
        }
        if (!remaining.empty()) {
            group.memberIds = std::move(remaining);
            remainingGroups.push_back(std::move(group));
        }
    }
    return remainingGroups;
}

// 单元组和梁组共用一个编号空间：新编号避开两者，存回后不会被重新编号。
int nextFreeGroupId(const GuiModel& model, const QString& target) {
    int nextId = 1;
    const std::vector<ItemGroup>& allGroups = target == QStringLiteral("nodes") ? model.nodeGroups() : model.elementGroups();
    for (const ItemGroup& group : allGroups) {
        nextId = std::max(nextId, group.id + 1);
    }
    return nextId;
}

QString groupObjectType(const QString& target) {
    return target == QStringLiteral("nodes") ? QStringLiteral("node")
           : target == QStringLiteral("beams") ? QStringLiteral("beam")
                                               : QStringLiteral("element");
}

bool failWith(QString* error, const QString& message) {
    if (error != nullptr) {
        *error = message;
    }
    return false;
}

} // namespace

QString GroupingService::defaultGroupPrefix(const QString& targetType) {
    const QString target = normalizedGroupTarget(targetType);
    if (target == QStringLiteral("nodes")) return QStringLiteral("节点组");
    if (target == QStringLiteral("beams")) return QStringLiteral("梁单元组");
    return QStringLiteral("单元组");
}

std::vector<int> GroupingService::applyGroups(GuiModel& model,
                                              const QString& targetType,
                                              const std::vector<int>& memberIds,
                                              const std::vector<ItemGroup>& groups,
                                              const QString& name,
                                              QString* error) {
    const QString target = normalizedGroupTarget(targetType);
    if (target.isEmpty()) {
        failWith(error, QStringLiteral("分组对象类型无效：%1（应为 nodes / elements / beams）。").arg(targetType));
        return {};
    }
    if (groups.empty()) {
        failWith(error, QStringLiteral("没有要创建的分组。"));
        return {};
    }
    QSet<int> moved(memberIds.begin(), memberIds.end());
    for (const ItemGroup& group : groups) {
        moved.unite(QSet<int>(group.memberIds.begin(), group.memberIds.end()));
    }
    std::vector<ItemGroup> merged = groupsWithoutMembers(model, target, moved);
    int nextId = nextFreeGroupId(model, target);
    const QString trimmedName = name.trimmed();
    const QString prefix = defaultGroupPrefix(target);
    std::vector<int> createdIds;
    for (std::size_t index = 0; index < groups.size(); ++index) {
        ItemGroup group = groups[index];
        group.id = nextId++;
        group.objectType = groupObjectType(target);
        group.name = trimmedName.isEmpty() ? QStringLiteral("%1 %2").arg(prefix).arg(group.id)
                     : groups.size() == 1 ? trimmedName
                                          : QStringLiteral("%1 %2").arg(trimmedName).arg(index + 1);
        for (const ItemGroup& existing : merged) {
            if (existing.name.trimmed().compare(group.name, Qt::CaseInsensitive) == 0) {
                failWith(error, QStringLiteral("已有名为「%1」的%2，请换一个名称。").arg(group.name, prefix));
                return {};
            }
        }
        createdIds.push_back(group.id);
        merged.push_back(std::move(group));
    }
    storeGroups(model, target, std::move(merged));
    return createdIds;
}

std::vector<QString> GroupingService::addNamedGroups(GuiModel& model,
                                                     const QString& targetType,
                                                     const std::vector<ItemGroup>& groups) {
    std::vector<QString> names(groups.size());
    const QString target = normalizedGroupTarget(targetType);
    QSet<int> moved;
    for (const ItemGroup& group : groups) {
        moved.unite(QSet<int>(group.memberIds.begin(), group.memberIds.end()));
    }
    if (target.isEmpty() || moved.isEmpty()) {
        return names;
    }
    std::vector<ItemGroup> merged = groupsWithoutMembers(model, target, moved);
    QSet<QString> usedNames;
    for (const ItemGroup& group : merged) {
        usedNames.insert(group.name.trimmed().toLower());
    }
    int nextId = nextFreeGroupId(model, target);
    const QString prefix = defaultGroupPrefix(target);
    for (std::size_t index = 0; index < groups.size(); ++index) {
        if (groups[index].memberIds.empty()) {
            continue;
        }
        ItemGroup group = groups[index];
        group.id = nextId++;
        group.objectType = groupObjectType(target);
        const QString base = group.name.trimmed().isEmpty() ? QStringLiteral("%1 %2").arg(prefix).arg(group.id)
                                                            : group.name.trimmed();
        group.name = base;
        for (int copy = 2; usedNames.contains(group.name.toLower()); ++copy) {
            group.name = QStringLiteral("%1 (%2)").arg(base).arg(copy);
        }
        usedNames.insert(group.name.toLower());
        names[index] = group.name;
        merged.push_back(std::move(group));
    }
    storeGroups(model, target, std::move(merged));
    return names;
}

bool GroupingService::renameGroup(GuiModel& model,
                                  const QString& targetType,
                                  int groupId,
                                  const QString& name,
                                  QString* error) {
    const QString target = normalizedGroupTarget(targetType);
    if (target.isEmpty()) {
        return failWith(error, QStringLiteral("分组对象类型无效：%1（应为 nodes / elements / beams）。").arg(targetType));
    }
    const QString trimmed = name.trimmed();
    if (trimmed.isEmpty()) {
        return failWith(error, QStringLiteral("分组名称不能为空。"));
    }
    std::vector<ItemGroup> groups = groupsOfTarget(model, target);
    auto found = std::find_if(groups.begin(), groups.end(), [groupId](const ItemGroup& group) { return group.id == groupId; });
    if (found == groups.end()) {
        return failWith(error, QStringLiteral("%1 #%2 不存在。").arg(defaultGroupPrefix(target)).arg(groupId));
    }
    for (const ItemGroup& group : groups) {
        if (group.id != groupId && group.name.trimmed().compare(trimmed, Qt::CaseInsensitive) == 0) {
            return failWith(error, QStringLiteral("已有名为「%1」的%2，请换一个名称。").arg(trimmed, defaultGroupPrefix(target)));
        }
    }
    found->name = trimmed;
    storeGroups(model, target, std::move(groups));
    return true;
}

} // namespace gt::model
