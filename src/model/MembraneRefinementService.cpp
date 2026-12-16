#include "model/MembraneRefinementService.h"

#include <QJsonArray>
#include <QJsonObject>

#include <algorithm>
#include <cmath>
#include <map>
#include <queue>
#include <set>
#include <unordered_map>
#include <utility>

namespace gt::model {

namespace {

using gt::math::Vector3;
using EdgeKey = std::pair<int, int>;

constexpr double kPi = 3.14159265358979323846;

EdgeKey edgeKey(int a, int b) {
    return a < b ? EdgeKey{a, b} : EdgeKey{b, a};
}

bool isRefinableMembrane(const Element& element) {
    return isMembraneElement(element) && element.subnodeIds.size() == 3;
}

bool validMetric(const std::array<double, 3>& metric) {
    return std::isfinite(metric[0]) && std::isfinite(metric[1]) && std::isfinite(metric[2]) && metric[0] > 0.0
           && metric[2] > 0.0 && metric[0] * metric[2] - metric[1] * metric[1] > 0.0;
}

bool hasExplicitMaterialDirection(const Element& element) {
    return isOrthotropicMembraneElement(element) || std::abs(element.membraneMaterialAngle) > 1.0e-12;
}

QVector3D toDisplay(const Vector3& p) {
    return QVector3D(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
}

template <typename T>
int maxId(const std::vector<T>& items) {
    int value = 0;
    for (const T& item : items) {
        value = std::max(value, item.id);
    }
    return value;
}

double meanEdgeLength(const GuiModel& model, const std::vector<int>& elementIds) {
    std::set<EdgeKey> seen;
    double sum = 0.0;
    int count = 0;
    for (int id : elementIds) {
        const Element* element = model.findElement(id);
        if (element == nullptr || !isRefinableMembrane(*element)) {
            continue;
        }
        for (std::size_t k = 0; k < 3; ++k) {
            const int a = element->subnodeIds[k];
            const int b = element->subnodeIds[(k + 1) % 3];
            if (!seen.insert(edgeKey(a, b)).second) {
                continue;
            }
            const Subnode* sa = model.findSubnode(a);
            const Subnode* sb = model.findSubnode(b);
            if (sa != nullptr && sb != nullptr) {
                sum += (sb->preciseLocalCoord - sa->preciseLocalCoord).norm();
                ++count;
            }
        }
    }
    return count > 0 ? sum / count : 0.0;
}

struct PassStats {
    int createdNodes = 0;
    int splitLines = 0;
    int extendedCables = 0;
    int splitBeams = 0;
    int addedSupports = 0;
};

// 一次一分四。region 必须是整块膜面（connectedMembraneRegion），保证区域外没有
// 膜单元与区域共边，不会产生悬挂节点。
bool refineOnce(const GuiModel& in,
                const std::vector<int>& regionIds,
                GuiModel* out,
                std::vector<int>* childIdsOut,
                PassStats* stats) {
    const std::set<int> region(regionIds.begin(), regionIds.end());
    const auto position = [&in](int subnodeId) -> Vector3 {
        const Subnode* subnode = in.findSubnode(subnodeId);
        return subnode != nullptr ? subnode->preciseLocalCoord : Vector3::Zero();
    };

    int nextNodeId = maxId(in.generalizedNodes()) + 1;
    int nextSubnodeId = 1;
    for (const GeneralizedNode& node : in.generalizedNodes()) {
        for (const Subnode& subnode : node.subnodes) {
            nextSubnodeId = std::max(nextSubnodeId, subnode.id + 1);
        }
    }
    int nextElementId = maxId(in.elements()) + 1;
    int nextBeamId = maxId(in.beamElements()) + 1;
    int nextConstraintId = maxId(in.constraints()) + 1;
    int nextLineLoadId = maxId(in.lineLoads()) + 1;

    // 1. 区域内每条边一个中点（取在原三角形平面上，即直边中点）。
    std::map<EdgeKey, int> edgeUse;
    for (const Element& element : in.elements()) {
        if (region.count(element.id) == 0 || !isRefinableMembrane(element)) {
            continue;
        }
        for (std::size_t k = 0; k < 3; ++k) {
            ++edgeUse[edgeKey(element.subnodeIds[k], element.subnodeIds[(k + 1) % 3])];
        }
    }
    if (edgeUse.empty()) {
        return false;
    }
    std::set<EdgeKey> coveredEdges; // 有线单元或梁沿着的膜边
    std::set<EdgeKey> beamEdges;
    for (const Element& element : in.elements()) {
        if (!isLineElement(element)) {
            continue;
        }
        for (std::size_t i = 0; i + 1 < element.subnodeIds.size(); ++i) {
            const EdgeKey key = edgeKey(element.subnodeIds[i], element.subnodeIds[i + 1]);
            if (edgeUse.count(key) != 0) {
                coveredEdges.insert(key);
            }
        }
    }
    for (const BeamElement& beam : in.beamElements()) {
        const EdgeKey key = edgeKey(beam.startSubnodeId, beam.endSubnodeId);
        if (edgeUse.count(key) != 0) {
            coveredEdges.insert(key);
            beamEdges.insert(key);
        }
    }

    std::vector<GeneralizedNode> nodes = in.generalizedNodes();
    std::map<EdgeKey, int> midpoint;
    std::map<int, int> ownerOfNewSubnode;
    for (const auto& entry : edgeUse) {
        const EdgeKey& edge = entry.first;
        const Vector3 p = 0.5 * (position(edge.first) + position(edge.second));
        GeneralizedNode node;
        node.id = nextNodeId++;
        node.name = QStringLiteral("膜加密节点 %1").arg(node.id);
        node.kind = QStringLiteral("Single node");
        if (beamEdges.count(edge) != 0) {
            // 挂在梁上的新节点需要转动自由度，与梁端节点一致。
            const GeneralizedNode* a = in.findGeneralizedNode(in.ownerNodeIdForSubnode(edge.first));
            const GeneralizedNode* b = in.findGeneralizedNode(in.ownerNodeIdForSubnode(edge.second));
            node.rotationalDofsEnabled = (a != nullptr && a->rotationalDofsEnabled)
                                         || (b != nullptr && b->rotationalDofsEnabled);
        }
        const int subnodeId = nextSubnodeId++;
        node.subnodes.push_back(Subnode{subnodeId, QStringLiteral("P1"), toDisplay(p), p, true});
        midpoint.emplace(edge, subnodeId);
        ownerOfNewSubnode.emplace(subnodeId, node.id);
        nodes.push_back(std::move(node));
        ++stats->createdNodes;
    }
    const auto mid = [&midpoint](int a, int b) { return midpoint.at(edgeKey(a, b)); };

    // 2. 膜一分四；膜边上的两节点线单元拆两段，连续索插经过点。
    std::vector<Element> elements;
    std::map<int, std::vector<int>> elementReplacement;
    std::map<EdgeKey, int> halfEdgeOwner;
    childIdsOut->clear();
    for (const Element& element : in.elements()) {
        if (region.count(element.id) != 0 && isRefinableMembrane(element)) {
            const int a = element.subnodeIds[0];
            const int b = element.subnodeIds[1];
            const int c = element.subnodeIds[2];
            const int ab = mid(a, b);
            const int bc = mid(b, c);
            const int ca = mid(c, a);
            const std::array<std::array<int, 3>, 4> children = {{{a, ab, ca}, {ab, b, bc}, {ca, bc, c}, {ab, bc, ca}}};
            std::array<double, 3> parentMetric = element.referenceMetric;
            if (!validMetric(parentMetric)) {
                const Vector3 e1 = position(b) - position(a);
                const Vector3 e2 = position(c) - position(a);
                parentMetric = {e1.dot(e1), e1.dot(e2), e2.dot(e2)};
            }
            const bool explicitDirection = hasExplicitMaterialDirection(element);
            std::vector<int> ids;
            for (int k = 0; k < 4; ++k) {
                Element child = element;
                child.id = nextElementId++;
                child.subnodeIds = {children[static_cast<std::size_t>(k)][0],
                                    children[static_cast<std::size_t>(k)][1],
                                    children[static_cast<std::size_t>(k)][2]};
                child.referenceMetric = MembraneRefinementService::childReferenceMetric(parentMetric, k);
                if (explicitDirection) {
                    child.membraneMaterialAngle =
                        MembraneRefinementService::childMaterialAngle(parentMetric, element.membraneMaterialAngle, k);
                }
                for (std::size_t e = 0; e < 3; ++e) {
                    halfEdgeOwner[edgeKey(child.subnodeIds[e], child.subnodeIds[(e + 1) % 3])] = child.id;
                }
                ids.push_back(child.id);
                childIdsOut->push_back(child.id);
                elements.push_back(std::move(child));
            }
            elementReplacement.emplace(element.id, std::move(ids));
            continue;
        }
        if (isLineElement(element) && element.subnodeIds.size() == 2
            && midpoint.count(edgeKey(element.subnodeIds[0], element.subnodeIds[1])) != 0) {
            const int s0 = element.subnodeIds[0];
            const int s1 = element.subnodeIds[1];
            const int m = mid(s0, s1);
            Element head = element;
            head.subnodeIds = {s0, m};
            Element tail = element;
            tail.id = nextElementId++;
            tail.subnodeIds = {m, s1};
            if (element.restLength > 0.0) {
                head.restLength = 0.5 * element.restLength;
                tail.restLength = 0.5 * element.restLength;
            }
            elementReplacement.emplace(element.id, std::vector<int>{head.id, tail.id});
            elements.push_back(std::move(head));
            elements.push_back(std::move(tail));
            ++stats->splitLines;
            continue;
        }
        if (isLineElement(element) && element.subnodeIds.size() > 2) {
            // 连续索：新节点作为经过点插入（包角 0），原长与滑移语义不变。
            const std::size_t count = element.subnodeIds.size();
            const bool hasWraps = element.frictionWrapAngles.size() + 2 == count;
            std::vector<int> sequence{element.subnodeIds.front()};
            std::vector<double> wraps;
            bool inserted = false;
            for (std::size_t i = 0; i + 1 < count; ++i) {
                const auto it = midpoint.find(edgeKey(element.subnodeIds[i], element.subnodeIds[i + 1]));
                if (it != midpoint.end()) {
                    sequence.push_back(it->second);
                    wraps.push_back(0.0);
                    inserted = true;
                }
                sequence.push_back(element.subnodeIds[i + 1]);
                if (i + 2 < count) {
                    wraps.push_back(hasWraps ? element.frictionWrapAngles[i] : 0.0);
                }
            }
            if (inserted) {
                Element extended = element;
                extended.subnodeIds = std::move(sequence);
                if (hasWraps) {
                    extended.frictionWrapAngles = std::move(wraps);
                }
                elements.push_back(std::move(extended));
                ++stats->extendedCables;
                continue;
            }
        }
        elements.push_back(element);
    }
    // 膜边界段元数据：半边归属到对应子单元。
    for (Element& element : elements) {
        if (!isLineElement(element) || !element.membraneBoundarySegment || element.subnodeIds.size() != 2) {
            continue;
        }
        const auto owner = halfEdgeOwner.find(edgeKey(element.subnodeIds[0], element.subnodeIds[1]));
        if (owner == halfEdgeOwner.end()) {
            continue;
        }
        element.membraneBoundarySourceElementId = owner->second;
        element.membraneBoundarySourceStartSubnodeId = element.subnodeIds[0];
        element.membraneBoundarySourceEndSubnodeId = element.subnodeIds[1];
    }

    // 3. 膜边上的梁在中点拆两段（无应力参考几何同样取中点）。
    std::vector<BeamElement> beams;
    std::map<int, std::vector<int>> beamReplacement;
    for (const BeamElement& beam : in.beamElements()) {
        const auto it = midpoint.find(edgeKey(beam.startSubnodeId, beam.endSubnodeId));
        if (it == midpoint.end()) {
            beams.push_back(beam);
            continue;
        }
        BeamElement head = beam;
        BeamElement tail = beam;
        tail.id = nextBeamId++;
        head.endSubnodeId = it->second;
        tail.startSubnodeId = it->second;
        if ((beam.referenceEnd - beam.referenceStart).norm() > 0.0) {
            const Vector3 referenceMid = 0.5 * (beam.referenceStart + beam.referenceEnd);
            head.referenceEnd = referenceMid;
            tail.referenceStart = referenceMid;
        }
        beamReplacement.emplace(beam.id, std::vector<int>{head.id, tail.id});
        beams.push_back(std::move(head));
        beams.push_back(std::move(tail));
        ++stats->splitBeams;
    }

    // 4. 两端都固定、又没有索/梁的自由膜边：原粗网格里这条边是直的，中点补支座。
    std::vector<Constraint> constraints = in.constraints();
    std::map<int, const Constraint*> supportBySubnode;
    for (const Constraint& constraint : in.constraints()) {
        if (constraint.type.compare(QStringLiteral("Support"), Qt::CaseInsensitive) == 0
            && constraint.subnodeIds.size() == 1) {
            supportBySubnode.emplace(constraint.subnodeIds.front(), &constraint);
        }
    }
    for (const auto& [edge, use] : edgeUse) {
        if (use != 1 || coveredEdges.count(edge) != 0) {
            continue;
        }
        const auto supportA = supportBySubnode.find(edge.first);
        const auto supportB = supportBySubnode.find(edge.second);
        if (supportA == supportBySubnode.end() || supportB == supportBySubnode.end()) {
            continue;
        }
        Constraint support;
        bool anyFixed = false;
        for (std::size_t axis = 0; axis < 3; ++axis) {
            support.fixedTranslations[axis] =
                supportA->second->fixedTranslations[axis] && supportB->second->fixedTranslations[axis];
            anyFixed = anyFixed || support.fixedTranslations[axis];
        }
        if (!anyFixed) {
            continue;
        }
        support.id = nextConstraintId++;
        support.name = QStringLiteral("%1 (加密)").arg(supportA->second->name);
        support.type = QStringLiteral("Support");
        support.subnodeIds = {midpoint.at(edge)};
        support.precisePrescribedTranslation =
            0.5 * (supportA->second->precisePrescribedTranslation + supportB->second->precisePrescribedTranslation);
        support.prescribedTranslation = toDisplay(support.precisePrescribedTranslation);
        constraints.push_back(std::move(support));
        ++stats->addedSupports;
    }

    // 5. 荷载。
    std::vector<LineLoad> lineLoads;
    for (const LineLoad& load : in.lineLoads()) {
        lineLoads.push_back(load);
        const auto& replacement =
            load.targetKind == LineLoadTargetKind::BeamElement ? beamReplacement : elementReplacement;
        const auto it = replacement.find(load.targetElementId);
        if (it == replacement.end() || it->second.size() != 2) {
            continue;
        }
        LineLoad tail = load;
        tail.id = nextLineLoadId++;
        tail.targetElementId = it->second[1];
        if (load.referenceLength > 0.0) {
            lineLoads.back().referenceLength = 0.5 * load.referenceLength;
            tail.referenceLength = 0.5 * load.referenceLength;
        }
        lineLoads.push_back(std::move(tail));
    }
    std::vector<TemperatureLoad> temperatureLoads = in.temperatureLoads();
    for (TemperatureLoad& load : temperatureLoads) {
        std::vector<TemperatureLoadTarget> targets;
        for (const TemperatureLoadTarget& target : load.targets) {
            targets.push_back(target);
            const auto& replacement =
                target.kind == TemperatureLoadTargetKind::BeamElement ? beamReplacement : elementReplacement;
            const auto it = replacement.find(target.elementId);
            if (it != replacement.end() && it->second.size() == 2) {
                TemperatureLoadTarget tail = target;
                tail.elementId = it->second[1];
                targets.push_back(tail);
            }
        }
        load.targets = std::move(targets);
    }
    std::vector<InflationLoad> inflationLoads = in.inflationLoads();
    for (InflationLoad& load : inflationLoads) {
        std::vector<int> targets;
        for (int id : load.targetMembraneElementIds) {
            const auto it = elementReplacement.find(id);
            if (it == elementReplacement.end()) {
                targets.push_back(id);
            } else {
                targets.insert(targets.end(), it->second.begin(), it->second.end());
            }
        }
        load.targetMembraneElementIds = std::move(targets);
    }
    std::vector<SurfaceLoad> surfaceLoads = in.surfaceLoads();
    for (SurfaceLoad& load : surfaceLoads) {
        const std::set<int> targets(load.targetSubnodeIds.begin(), load.targetSubnodeIds.end());
        for (const auto& [edge, subnodeId] : midpoint) {
            if (targets.count(edge.first) != 0 && targets.count(edge.second) != 0) {
                load.targetSubnodeIds.push_back(subnodeId);
            }
        }
    }

    // 6. 分组。
    std::vector<ItemGroup> elementGroups;
    std::vector<ItemGroup> beamGroups;
    for (ItemGroup group : in.elementGroups()) {
        const bool beamGroup = group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0;
        const auto& replacement = beamGroup ? beamReplacement : elementReplacement;
        std::vector<int> members;
        for (int id : group.memberIds) {
            const auto it = replacement.find(id);
            if (it == replacement.end()) {
                members.push_back(id);
            } else {
                members.insert(members.end(), it->second.begin(), it->second.end());
            }
        }
        group.memberIds = std::move(members);
        (beamGroup ? beamGroups : elementGroups).push_back(std::move(group));
    }
    std::vector<ItemGroup> nodeGroups = in.nodeGroups();
    for (ItemGroup& group : nodeGroups) {
        const std::set<int> owners(group.memberIds.begin(), group.memberIds.end());
        for (const auto& [edge, subnodeId] : midpoint) {
            if (owners.count(in.ownerNodeIdForSubnode(edge.first)) != 0
                && owners.count(in.ownerNodeIdForSubnode(edge.second)) != 0) {
                group.memberIds.push_back(ownerOfNewSubnode.at(subnodeId));
            }
        }
    }

    *out = in;
    out->replaceData(std::move(nodes),
                     std::move(elements),
                     std::vector<LoadGroup>(in.loadGroups()),
                     std::vector<PointLoad>(in.loads()),
                     std::move(lineLoads),
                     std::move(surfaceLoads),
                     std::move(constraints),
                     std::vector<SuperElement>(in.superElements()),
                     std::move(nodeGroups),
                     std::move(elementGroups),
                     std::move(beams),
                     std::move(temperatureLoads),
                     std::move(inflationLoads));
    out->setBeamElementGroups(std::move(beamGroups));

    // 已暂存的裁剪设置按母单元 -> 子单元换号（裁剪线在曲面参数域上，几何不变）。
    QJsonObject cutting = in.membraneCuttingSettings();
    if (cutting.contains(QStringLiteral("targetMembraneElementIds"))) {
        QJsonArray ids;
        for (const auto& value : cutting.value(QStringLiteral("targetMembraneElementIds")).toArray()) {
            const auto it = elementReplacement.find(value.toInt());
            if (it == elementReplacement.end()) {
                ids.append(value);
            } else {
                for (int id : it->second) {
                    ids.append(id);
                }
            }
        }
        cutting.insert(QStringLiteral("targetMembraneElementIds"), ids);
        out->setMembraneCuttingSettings(cutting);
    }
    return true;
}

} // namespace

std::vector<int> MembraneRefinementService::connectedMembraneRegion(const GuiModel& model,
                                                                    const std::vector<int>& seedElementIds) {
    std::map<EdgeKey, std::vector<int>> membranesByEdge;
    std::unordered_map<int, const Element*> membranes;
    for (const Element& element : model.elements()) {
        if (!isRefinableMembrane(element)) {
            continue;
        }
        membranes.emplace(element.id, &element);
        for (std::size_t k = 0; k < 3; ++k) {
            membranesByEdge[edgeKey(element.subnodeIds[k], element.subnodeIds[(k + 1) % 3])].push_back(element.id);
        }
    }
    std::set<int> visited;
    std::queue<int> queue;
    for (int seed : seedElementIds) {
        if (membranes.count(seed) != 0 && visited.insert(seed).second) {
            queue.push(seed);
        }
    }
    while (!queue.empty()) {
        const Element* element = membranes.at(queue.front());
        queue.pop();
        for (std::size_t k = 0; k < 3; ++k) {
            for (int neighbour :
                 membranesByEdge[edgeKey(element->subnodeIds[k], element->subnodeIds[(k + 1) % 3])]) {
                if (visited.insert(neighbour).second) {
                    queue.push(neighbour);
                }
            }
        }
    }
    return {visited.begin(), visited.end()};
}

double MembraneRefinementService::meanEdgeLength(const GuiModel& model, const std::vector<int>& elementIds) {
    return gt::model::meanEdgeLength(model, elementIds);
}

MembraneRefinementResult MembraneRefinementService::refine(const GuiModel& model,
                                                           const std::vector<int>& seedElementIds,
                                                           int passes) {
    MembraneRefinementResult result;
    std::vector<int> region = connectedMembraneRegion(model, seedElementIds);
    if (region.empty() || passes < 1) {
        result.model = model;
        result.notes << QStringLiteral("没有可细分的三角形膜单元。");
        return result;
    }
    result.sourceMembraneCount = static_cast<int>(region.size());
    result.meanEdgeLengthBefore = gt::model::meanEdgeLength(model, region);
    GuiModel current = model;
    for (int pass = 0; pass < passes; ++pass) {
        GuiModel next;
        std::vector<int> children;
        PassStats stats;
        if (!refineOnce(current, region, &next, &children, &stats)) {
            break;
        }
        result.createdNodeCount += stats.createdNodes;
        result.splitLineElementCount += stats.splitLines;
        result.extendedContinuousCableCount += stats.extendedCables;
        result.splitBeamElementCount += stats.splitBeams;
        result.addedSupportCount += stats.addedSupports;
        current = std::move(next);
        region = std::move(children);
        ++result.passes;
    }
    result.changed = result.passes > 0;
    result.model = std::move(current);
    result.membraneCount = static_cast<int>(region.size());
    result.refinedMembraneElementIds = region;
    result.meanEdgeLengthAfter = gt::model::meanEdgeLength(result.model, region);
    return result;
}

std::array<double, 3> MembraneRefinementService::childReferenceMetric(const std::array<double, 3>& parentMetric,
                                                                       int child) {
    // 子单元两边是母单元两边 (E1, E2) 的线性组合 e = M·E，参考度量 G' = M G Mᵀ。
    // 子单元 0/1/2：e1 = E1/2, e2 = E2/2；子单元 3（中心）：e1 = E2/2, e2 = (E2 - E1)/2。
    const double g11 = parentMetric[0];
    const double g12 = parentMetric[1];
    const double g22 = parentMetric[2];
    if (child == 3) {
        return {0.25 * g22, 0.25 * (g22 - g12), 0.25 * (g11 - 2.0 * g12 + g22)};
    }
    return {0.25 * g11, 0.25 * g12, 0.25 * g22};
}

double MembraneRefinementService::childMaterialAngle(const std::array<double, 3>& parentMetric,
                                                     double parentAngle,
                                                     int child) {
    // 材料角在参考构形里相对第一条边量取（membraneMaterialStrain 由参考度量建正交
    // 基）。子单元 0/1/2 的第一条边与母单元同向；中心子单元第一条边沿 E2，绕向相同，
    // 角度减去 E2 相对 E1 的夹角 φ 即保持纤维物理方向不变。
    if (child != 3) {
        return parentAngle;
    }
    const double g11 = parentMetric[0];
    const double g12 = parentMetric[1];
    const double det = g11 * parentMetric[2] - g12 * g12;
    if (!(g11 > 0.0) || !(det > 0.0)) {
        return parentAngle;
    }
    const double phi = std::atan2(std::sqrt(det / g11), g12 / std::sqrt(g11));
    double angle = parentAngle - phi;
    while (angle <= -kPi) {
        angle += 2.0 * kPi;
    }
    while (angle > kPi) {
        angle -= 2.0 * kPi;
    }
    return angle;
}

} // namespace gt::model
