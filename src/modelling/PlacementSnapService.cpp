#include "modelling/PlacementSnapService.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <unordered_map>

#include "model/GuiModel.h"

namespace gt::modelling {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct QuantizedKey {
    long long x = 0;
    long long y = 0;
    long long z = 0;

    bool operator==(const QuantizedKey& other) const noexcept {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct QuantizedKeyHash {
    std::size_t operator()(const QuantizedKey& key) const noexcept {
        std::size_t h = std::hash<long long>{}(key.x);
        h ^= std::hash<long long>{}(key.y) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        h ^= std::hash<long long>{}(key.z) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        return h;
    }
};

QuantizedKey quantize(const QVector3D& point, double tol) {
    return QuantizedKey{static_cast<long long>(std::llround(static_cast<double>(point.x()) / tol)),
                        static_cast<long long>(std::llround(static_cast<double>(point.y()) / tol)),
                        static_cast<long long>(std::llround(static_cast<double>(point.z()) / tol))};
}

long long edgeKey(int a, int b) {
    const int lo = std::min(a, b);
    const int hi = std::max(a, b);
    return (static_cast<long long>(lo) << 32) | static_cast<unsigned int>(hi);
}

struct EdgeRecord {
    int a = 0;
    int b = 0;
    int faceCount = 0;
    std::array<int, 2> faces = {-1, -1};
};

int findRoot(std::vector<int>& parent, int index) {
    while (parent[static_cast<std::size_t>(index)] != index) {
        parent[static_cast<std::size_t>(index)] =
            parent[static_cast<std::size_t>(parent[static_cast<std::size_t>(index)])];
        index = parent[static_cast<std::size_t>(index)];
    }
    return index;
}

// 平面最小二乘圆拟合（Kasa）。points 需大致共面；成功时返回圆心与半径。
bool fitPlanarCircle(const std::vector<QVector3D>& points,
                     double planeTol,
                     QVector3D* centerOut,
                     double* radiusOut) {
    if (points.size() < 5) {
        return false;
    }
    QVector3D mean(0.0f, 0.0f, 0.0f);
    for (const QVector3D& point : points) {
        mean += point;
    }
    mean /= static_cast<float>(points.size());

    // Newell 法向：点按环序排列时稳健。
    QVector3D normal(0.0f, 0.0f, 0.0f);
    for (std::size_t idx = 0; idx < points.size(); ++idx) {
        const QVector3D& current = points[idx];
        const QVector3D& next = points[(idx + 1) % points.size()];
        normal += QVector3D((current.y() - next.y()) * (current.z() + next.z()),
                            (current.z() - next.z()) * (current.x() + next.x()),
                            (current.x() - next.x()) * (current.y() + next.y()));
    }
    if (normal.lengthSquared() <= 1.0e-24f) {
        return false;
    }
    normal.normalize();
    for (const QVector3D& point : points) {
        if (std::abs(static_cast<double>(QVector3D::dotProduct(point - mean, normal))) > planeTol) {
            return false;
        }
    }

    QVector3D axisU = QVector3D::crossProduct(normal, std::abs(normal.z()) < 0.9f ? QVector3D(0.0f, 0.0f, 1.0f)
                                                                                    : QVector3D(1.0f, 0.0f, 0.0f));
    axisU.normalize();
    const QVector3D axisV = QVector3D::crossProduct(normal, axisU).normalized();

    // 求解 [2u 2v 1]·[a b c]^T = u²+v² 的正规方程。
    double m[3][3] = {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    double rhs[3] = {0.0, 0.0, 0.0};
    std::vector<std::array<double, 2>> planar;
    planar.reserve(points.size());
    for (const QVector3D& point : points) {
        const QVector3D relative = point - mean;
        const double u = QVector3D::dotProduct(relative, axisU);
        const double v = QVector3D::dotProduct(relative, axisV);
        planar.push_back({u, v});
        const double row[3] = {2.0 * u, 2.0 * v, 1.0};
        const double target = u * u + v * v;
        for (int i = 0; i < 3; ++i) {
            rhs[i] += row[i] * target;
            for (int j = 0; j < 3; ++j) {
                m[i][j] += row[i] * row[j];
            }
        }
    }
    const double det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                       - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                       + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (std::abs(det) <= 1.0e-18) {
        return false;
    }
    auto solveColumn = [&](int column) {
        double copy[3][3];
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                copy[i][j] = j == column ? rhs[i] : m[i][j];
            }
        }
        return (copy[0][0] * (copy[1][1] * copy[2][2] - copy[1][2] * copy[2][1])
                - copy[0][1] * (copy[1][0] * copy[2][2] - copy[1][2] * copy[2][0])
                + copy[0][2] * (copy[1][0] * copy[2][1] - copy[1][1] * copy[2][0]))
               / det;
    };
    const double a = solveColumn(0);
    const double b = solveColumn(1);
    const double c = solveColumn(2);
    const double radiusSquared = c + a * a + b * b;
    if (!(radiusSquared > 0.0) || !std::isfinite(radiusSquared)) {
        return false;
    }
    const double radius = std::sqrt(radiusSquared);
    double maxDeviation = 0.0;
    for (const auto& uv : planar) {
        maxDeviation = std::max(maxDeviation, std::abs(std::hypot(uv[0] - a, uv[1] - b) - radius));
    }
    if (maxDeviation > 0.03 * radius) {
        return false;
    }
    *centerOut = mean + static_cast<float>(a) * axisU + static_cast<float>(b) * axisV;
    *radiusOut = radius;
    return true;
}

} // namespace

bool SnapFilter::accepts(SnapKind kind) const noexcept {
    switch (kind) {
    case SnapKind::Node:
        return node;
    case SnapKind::Corner:
        return corner;
    case SnapKind::EdgeMidpoint:
        return edgeMidpoint;
    case SnapKind::CircleCenter:
        return circleCenter;
    case SnapKind::MemberMidpoint:
        return memberMidpoint;
    case SnapKind::FaceCenter:
        return faceCenter;
    case SnapKind::MeshVertex:
        return meshVertex;
    case SnapKind::SurfacePoint:
        return surfacePoint;
    case SnapKind::None:
        break;
    }
    return false;
}

bool SnapFilter::anyEnabled() const noexcept {
    return node || corner || edgeMidpoint || circleCenter || memberMidpoint || faceCenter || meshVertex;
}

QString snapKindLabel(SnapKind kind) {
    switch (kind) {
    case SnapKind::Node:
        return QStringLiteral("节点");
    case SnapKind::Corner:
        return QStringLiteral("角点");
    case SnapKind::EdgeMidpoint:
        return QStringLiteral("边中点");
    case SnapKind::CircleCenter:
        return QStringLiteral("圆心");
    case SnapKind::MemberMidpoint:
        return QStringLiteral("构件中点");
    case SnapKind::FaceCenter:
        return QStringLiteral("面心");
    case SnapKind::MeshVertex:
        return QStringLiteral("网格顶点");
    case SnapKind::SurfacePoint:
        return QStringLiteral("表面点");
    case SnapKind::None:
        break;
    }
    return QString();
}

SolidFeatures analyzeSolidFeatures(const std::vector<QVector3D>& vertices,
                                   const std::vector<std::array<int, 3>>& faces) {
    SolidFeatures features;
    const int vertexCount = static_cast<int>(vertices.size());
    if (vertexCount < 3 || faces.empty()) {
        return features;
    }

    QVector3D minPoint = vertices.front();
    QVector3D maxPoint = vertices.front();
    for (const QVector3D& vertex : vertices) {
        minPoint = QVector3D(std::min(minPoint.x(), vertex.x()),
                             std::min(minPoint.y(), vertex.y()),
                             std::min(minPoint.z(), vertex.z()));
        maxPoint = QVector3D(std::max(maxPoint.x(), vertex.x()),
                             std::max(maxPoint.y(), vertex.y()),
                             std::max(maxPoint.z(), vertex.z()));
    }
    const double diag = std::max(1.0e-9, static_cast<double>((maxPoint - minPoint).length()));
    const double weldTol = std::max(1.0e-9, diag * 1.0e-6);

    // 焊接重合顶点（STL 常为三角形各自独立顶点），拓扑在规范下标上建立。
    std::vector<int> canonical(static_cast<std::size_t>(vertexCount), 0);
    {
        std::unordered_map<QuantizedKey, int, QuantizedKeyHash> firstByKey;
        firstByKey.reserve(static_cast<std::size_t>(vertexCount));
        for (int idx = 0; idx < vertexCount; ++idx) {
            const auto [it, inserted] = firstByKey.emplace(quantize(vertices[static_cast<std::size_t>(idx)], weldTol), idx);
            canonical[static_cast<std::size_t>(idx)] = inserted ? idx : it->second;
        }
    }

    struct FaceRecord {
        std::array<int, 3> ids = {0, 0, 0};
        QVector3D normal;
        QVector3D centroid;
        double area = 0.0;
    };
    std::vector<FaceRecord> faceRecords;
    faceRecords.reserve(faces.size());
    for (const auto& face : faces) {
        bool valid = true;
        std::array<int, 3> ids = {0, 0, 0};
        for (int corner = 0; corner < 3; ++corner) {
            const int index = face[static_cast<std::size_t>(corner)];
            if (index < 0 || index >= vertexCount) {
                valid = false;
                break;
            }
            ids[static_cast<std::size_t>(corner)] = canonical[static_cast<std::size_t>(index)];
        }
        if (!valid || ids[0] == ids[1] || ids[1] == ids[2] || ids[0] == ids[2]) {
            continue;
        }
        const QVector3D& a = vertices[static_cast<std::size_t>(ids[0])];
        const QVector3D& b = vertices[static_cast<std::size_t>(ids[1])];
        const QVector3D& c = vertices[static_cast<std::size_t>(ids[2])];
        const QVector3D cross = QVector3D::crossProduct(b - a, c - a);
        FaceRecord record;
        record.ids = ids;
        record.area = 0.5 * static_cast<double>(cross.length());
        record.normal = record.area > 0.0 ? cross.normalized() : QVector3D(0.0f, 0.0f, 0.0f);
        record.centroid = (a + b + c) / 3.0f;
        faceRecords.push_back(record);
    }
    if (faceRecords.empty()) {
        return features;
    }

    std::unordered_map<long long, EdgeRecord> edgeMap;
    edgeMap.reserve(faceRecords.size() * 2);
    for (int faceIndex = 0; faceIndex < static_cast<int>(faceRecords.size()); ++faceIndex) {
        const auto& ids = faceRecords[static_cast<std::size_t>(faceIndex)].ids;
        for (int corner = 0; corner < 3; ++corner) {
            const int a = ids[static_cast<std::size_t>(corner)];
            const int b = ids[static_cast<std::size_t>((corner + 1) % 3)];
            EdgeRecord& edge = edgeMap[edgeKey(a, b)];
            edge.a = std::min(a, b);
            edge.b = std::max(a, b);
            if (edge.faceCount < 2) {
                edge.faces[static_cast<std::size_t>(edge.faceCount)] = faceIndex;
            }
            ++edge.faceCount;
        }
    }

    // 法向用绝对值比较：兼容绕序不一致的 STL。
    const double featureCos = std::cos(35.0 * kPi / 180.0);
    const double displayCos = std::cos(10.0 * kPi / 180.0);
    const double coplanarCos = std::cos(2.0 * kPi / 180.0);
    const double planeTol = std::max(weldTol * 10.0, diag * 1.0e-4);
    std::vector<int> faceParent(faceRecords.size());
    std::iota(faceParent.begin(), faceParent.end(), 0);

    for (const auto& [key, edge] : edgeMap) {
        Q_UNUSED(key);
        bool isFeature = edge.faceCount != 2;
        bool isDisplay = isFeature;
        if (edge.faceCount == 2) {
            const FaceRecord& faceA = faceRecords[static_cast<std::size_t>(edge.faces[0])];
            const FaceRecord& faceB = faceRecords[static_cast<std::size_t>(edge.faces[1])];
            if (faceA.area > 0.0 && faceB.area > 0.0) {
                const double cosine = std::abs(static_cast<double>(QVector3D::dotProduct(faceA.normal, faceB.normal)));
                isFeature = cosine < featureCos;
                isDisplay = cosine < displayCos;
                if (cosine >= coplanarCos
                    && std::abs(static_cast<double>(QVector3D::dotProduct(faceB.centroid - faceA.centroid, faceA.normal)))
                           <= planeTol) {
                    const int rootA = findRoot(faceParent, edge.faces[0]);
                    const int rootB = findRoot(faceParent, edge.faces[1]);
                    if (rootA != rootB) {
                        faceParent[static_cast<std::size_t>(rootB)] = rootA;
                    }
                }
            }
        }
        if (isFeature) {
            features.featureEdges.push_back({edge.a, edge.b});
        }
        if (isDisplay) {
            features.displayEdges.push_back({edge.a, edge.b});
        }
    }
    std::sort(features.featureEdges.begin(), features.featureEdges.end());
    std::sort(features.displayEdges.begin(), features.displayEdges.end());

    // —— 平面面心：共面相连三角形合并为面片，取面积加权形心；过滤曲面上的细碎面片 ——
    {
        double totalArea = 0.0;
        for (const FaceRecord& face : faceRecords) {
            totalArea += face.area;
        }
        std::unordered_map<int, std::pair<double, QVector3D>> patches;
        for (int faceIndex = 0; faceIndex < static_cast<int>(faceRecords.size()); ++faceIndex) {
            const FaceRecord& face = faceRecords[static_cast<std::size_t>(faceIndex)];
            auto& patch = patches[findRoot(faceParent, faceIndex)];
            patch.first += face.area;
            patch.second += face.centroid * static_cast<float>(face.area);
        }
        const double minPatchArea = std::max(totalArea * 2.0e-3, diag * diag * 1.0e-9);
        for (const auto& [root, patch] : patches) {
            Q_UNUSED(root);
            if (patch.first >= minPatchArea) {
                features.faceCenters.push_back(patch.second / static_cast<float>(patch.first));
            }
        }
    }

    if (features.featureEdges.empty()) {
        return features;
    }

    // —— 棱边图：邻接表（规范顶点 → 相邻顶点）——
    std::unordered_map<int, std::vector<int>> adjacency;
    adjacency.reserve(features.featureEdges.size() * 2);
    for (const auto& edge : features.featureEdges) {
        adjacency[edge[0]].push_back(edge[1]);
        adjacency[edge[1]].push_back(edge[0]);
    }
    const double turnCos = std::cos(20.0 * kPi / 180.0);
    auto isCorner = [&](int vertex) {
        const auto it = adjacency.find(vertex);
        if (it == adjacency.end()) {
            return false;
        }
        const std::vector<int>& neighbors = it->second;
        if (neighbors.size() != 2) {
            return true;
        }
        const QVector3D& point = vertices[static_cast<std::size_t>(vertex)];
        const QVector3D incoming = point - vertices[static_cast<std::size_t>(neighbors[0])];
        const QVector3D outgoing = vertices[static_cast<std::size_t>(neighbors[1])] - point;
        const double lengths = static_cast<double>(incoming.length()) * static_cast<double>(outgoing.length());
        if (lengths <= 0.0) {
            return true;
        }
        return static_cast<double>(QVector3D::dotProduct(incoming, outgoing)) / lengths < turnCos;
    };
    std::unordered_map<int, bool> cornerFlags;
    cornerFlags.reserve(adjacency.size());
    for (const auto& [vertex, neighbors] : adjacency) {
        Q_UNUSED(neighbors);
        const bool corner = isCorner(vertex);
        cornerFlags[vertex] = corner;
        if (corner) {
            features.corners.push_back(vertices[static_cast<std::size_t>(vertex)]);
        }
    }

    // —— 边中点：棱边在角点处断开成折线链，取各链弧长中点（共线细分边只算一条边）——
    std::unordered_map<long long, bool> visited;
    visited.reserve(features.featureEdges.size());
    auto walk = [&](int from, int to, std::vector<int>& chain) {
        // 从 from→to 方向延伸，直到遇到角点、链端或回到起点。
        int previous = from;
        int current = to;
        while (!cornerFlags[current]) {
            const std::vector<int>& neighbors = adjacency.at(current);
            const int next = neighbors[0] == previous ? neighbors[1] : neighbors[0];
            const long long key = edgeKey(current, next);
            if (visited[key]) {
                break;
            }
            visited[key] = true;
            chain.push_back(next);
            previous = current;
            current = next;
        }
    };
    for (const auto& edge : features.featureEdges) {
        const long long key = edgeKey(edge[0], edge[1]);
        if (visited[key]) {
            continue;
        }
        visited[key] = true;
        std::vector<int> forward = {edge[0], edge[1]};
        walk(edge[0], edge[1], forward);
        std::vector<int> backward;
        if (forward.back() != edge[0] || forward.size() <= 2) {
            backward.push_back(edge[0]);
            walk(edge[1], edge[0], backward);
        }
        std::vector<int> chain(backward.rbegin(), backward.rend());
        if (!chain.empty()) {
            chain.pop_back(); // edge[0] 已在 forward 首位
        }
        chain.insert(chain.end(), forward.begin(), forward.end());
        const bool closed = chain.size() > 2 && chain.front() == chain.back();
        bool hasCorner = false;
        for (int vertex : chain) {
            hasCorner = hasCorner || cornerFlags[vertex];
        }
        if (closed && !hasCorner) {
            continue; // 光滑闭环（圆）没有边中点，圆心另行检测
        }
        double length = 0.0;
        for (std::size_t idx = 1; idx < chain.size(); ++idx) {
            length += static_cast<double>((vertices[static_cast<std::size_t>(chain[idx])]
                                           - vertices[static_cast<std::size_t>(chain[idx - 1])]).length());
        }
        if (length <= weldTol) {
            continue;
        }
        double remaining = 0.5 * length;
        for (std::size_t idx = 1; idx < chain.size(); ++idx) {
            const QVector3D& a = vertices[static_cast<std::size_t>(chain[idx - 1])];
            const QVector3D& b = vertices[static_cast<std::size_t>(chain[idx])];
            const double segment = static_cast<double>((b - a).length());
            if (remaining <= segment || idx + 1 == chain.size()) {
                const double t = segment > 0.0 ? std::clamp(remaining / segment, 0.0, 1.0) : 0.0;
                features.edgeMidpoints.push_back(a + static_cast<float>(t) * (b - a));
                break;
            }
            remaining -= segment;
        }
    }

    // —— 圆心：棱边图中各顶点度均为 2 的连通分量即简单闭环，按序取点做平面圆拟合 ——
    {
        std::unordered_map<int, bool> seen;
        seen.reserve(adjacency.size());
        const double circlePlaneTol = std::max(weldTol * 10.0, diag * 1.0e-3);
        for (const auto& [start, startNeighbors] : adjacency) {
            if (seen[start]) {
                continue;
            }
            // 先收集整个连通分量并检查度数。
            std::vector<int> component;
            std::vector<int> stack = {start};
            seen[start] = true;
            bool simpleCycle = true;
            while (!stack.empty()) {
                const int vertex = stack.back();
                stack.pop_back();
                component.push_back(vertex);
                const std::vector<int>& neighbors = adjacency.at(vertex);
                simpleCycle = simpleCycle && neighbors.size() == 2;
                for (int neighbor : neighbors) {
                    if (!seen[neighbor]) {
                        seen[neighbor] = true;
                        stack.push_back(neighbor);
                    }
                }
            }
            Q_UNUSED(startNeighbors);
            if (!simpleCycle || component.size() < 5) {
                continue;
            }
            std::vector<QVector3D> loop;
            loop.reserve(component.size());
            int previous = -1;
            int current = start;
            for (std::size_t step = 0; step < component.size(); ++step) {
                loop.push_back(vertices[static_cast<std::size_t>(current)]);
                const std::vector<int>& neighbors = adjacency.at(current);
                const int next = neighbors[0] != previous ? neighbors[0] : neighbors[1];
                previous = current;
                current = next;
            }
            QVector3D center;
            double radius = 0.0;
            if (fitPlanarCircle(loop, circlePlaneTol, &center, &radius) && radius > weldTol * 10.0) {
                features.circleCenters.push_back(center);
            }
        }
    }

    return features;
}

std::vector<SnapCandidate> collectModelSnapCandidates(const gt::model::GuiModel& model) {
    std::vector<SnapCandidate> candidates;
    std::unordered_map<int, QVector3D> coords;
    std::size_t subnodeCount = 0;
    for (const auto& node : model.generalizedNodes()) {
        subnodeCount += node.subnodes.size();
    }
    coords.reserve(subnodeCount);
    candidates.reserve(subnodeCount + model.elements().size() + model.beamElements().size());

    for (const auto& node : model.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            coords[subnode.id] = subnode.localCoord;
            if (model.isInteractiveSubnode(subnode.id)) {
                candidates.push_back({subnode.localCoord, SnapKind::Node});
            }
        }
        if (node.meshVertices.size() < 3 || node.meshFaces.empty()) {
            continue;
        }
        const SolidFeatures features = analyzeSolidFeatures(node.meshVertices, node.meshFaces);
        for (const QVector3D& point : features.corners) {
            candidates.push_back({point, SnapKind::Corner});
        }
        for (const QVector3D& point : features.edgeMidpoints) {
            candidates.push_back({point, SnapKind::EdgeMidpoint});
        }
        for (const QVector3D& point : features.circleCenters) {
            candidates.push_back({point, SnapKind::CircleCenter});
        }
        for (const QVector3D& point : features.faceCenters) {
            candidates.push_back({point, SnapKind::FaceCenter});
        }
    }

    auto appendMidpoint = [&](int startId, int endId) {
        const auto start = coords.find(startId);
        const auto end = coords.find(endId);
        if (start != coords.end() && end != coords.end() && startId != endId) {
            candidates.push_back({0.5f * (start->second + end->second), SnapKind::MemberMidpoint});
        }
    };
    for (const auto& element : model.elements()) {
        if (!gt::model::isLineElement(element)) {
            continue;
        }
        for (std::size_t idx = 1; idx < element.subnodeIds.size(); ++idx) {
            appendMidpoint(element.subnodeIds[idx - 1], element.subnodeIds[idx]);
        }
    }
    for (const auto& beam : model.beamElements()) {
        if (beam.enabled) {
            appendMidpoint(beam.startSubnodeId, beam.endSubnodeId);
        }
    }
    return candidates;
}

} // namespace gt::modelling
