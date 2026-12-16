#include "rendering/MeshShading.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <unordered_map>

namespace gt::rendering {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct WeldKey {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    bool operator==(const WeldKey& other) const noexcept {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct WeldKeyHash {
    std::size_t operator()(const WeldKey& key) const noexcept {
        std::uint64_t hash = 1469598103934665603ULL;
        for (const std::int64_t value : {key.x, key.y, key.z}) {
            hash = (hash ^ static_cast<std::uint64_t>(value)) * 1099511628211ULL;
        }
        return static_cast<std::size_t>(hash);
    }
};

// 角点并查集：同组角点共用一个法向；sign 记录相对根的朝向（绕序不一致时为 -1）。
struct CornerSets {
    std::vector<int> parent;
    std::vector<int> rank;
    std::vector<int> sign;

    explicit CornerSets(std::size_t count)
        : parent(count), rank(count, 0), sign(count, 1) {
        std::iota(parent.begin(), parent.end(), 0);
    }

    int root(int index) {
        if (parent[static_cast<std::size_t>(index)] != index) {
            const int up = parent[static_cast<std::size_t>(index)];
            parent[static_cast<std::size_t>(index)] = root(up);
            sign[static_cast<std::size_t>(index)] *= sign[static_cast<std::size_t>(up)];
        }
        return parent[static_cast<std::size_t>(index)];
    }

    void join(int a, int b, int orientation) {
        int rootA = root(a);
        int rootB = root(b);
        if (rootA == rootB) {
            return;
        }
        const int relative = orientation * sign[static_cast<std::size_t>(a)] * sign[static_cast<std::size_t>(b)];
        if (rank[static_cast<std::size_t>(rootA)] < rank[static_cast<std::size_t>(rootB)]) {
            std::swap(rootA, rootB);
        }
        parent[static_cast<std::size_t>(rootB)] = rootA;
        sign[static_cast<std::size_t>(rootB)] = relative;
        if (rank[static_cast<std::size_t>(rootA)] == rank[static_cast<std::size_t>(rootB)]) {
            ++rank[static_cast<std::size_t>(rootA)];
        }
    }
};

struct EdgeUse {
    int a = 0;
    int b = 0;
    int firstFace = -1;
    int secondFace = -1;
    int count = 0;
    // 两侧三角形是否按 a→b 方向走这条边（绕序一致时两侧方向相反）。
    bool firstForward = true;
    bool secondForward = true;
};

bool faceInRange(const std::array<int, 3>& face, std::size_t vertexCount) {
    for (const int index : face) {
        if (index < 0 || static_cast<std::size_t>(index) >= vertexCount) {
            return false;
        }
    }
    return true;
}

} // namespace

MeshSmoothing buildMeshSmoothing(const std::vector<QVector3D>& vertices,
                                 const std::vector<std::array<int, 3>>& faces,
                                 const std::vector<int>& faceGroups,
                                 const MeshShadingOptions& options) {
    MeshSmoothing result;
    const std::size_t faceCount = faces.size();
    result.cornerGroup.assign(faceCount * 3, -1);
    result.cornerSign.assign(faceCount * 3, 1);
    result.cornerWeight.assign(faceCount * 3, 0.0f);
    const int vertexCount = static_cast<int>(vertices.size());
    if (faceCount == 0 || vertexCount < 3) {
        return result;
    }

    // 焊接重合顶点（STL 常为每个三角形各自的顶点），相邻关系建立在代表下标上。
    QVector3D minPoint = vertices.front();
    QVector3D maxPoint = vertices.front();
    for (const QVector3D& vertex : vertices) {
        for (int axis = 0; axis < 3; ++axis) {
            minPoint[axis] = std::min(minPoint[axis], vertex[axis]);
            maxPoint[axis] = std::max(maxPoint[axis], vertex[axis]);
        }
    }
    const double cell = std::max(1.0e-12, std::max(1.0e-9, static_cast<double>((maxPoint - minPoint).length())) * 1.0e-6);
    std::vector<int> canonical(static_cast<std::size_t>(vertexCount), 0);
    {
        std::unordered_map<WeldKey, int, WeldKeyHash> firstByKey;
        firstByKey.reserve(static_cast<std::size_t>(vertexCount));
        for (int index = 0; index < vertexCount; ++index) {
            const QVector3D& vertex = vertices[static_cast<std::size_t>(index)];
            const WeldKey key{std::llround(vertex.x() / cell), std::llround(vertex.y() / cell), std::llround(vertex.z() / cell)};
            const auto [it, inserted] = firstByKey.emplace(key, index);
            canonical[static_cast<std::size_t>(index)] = inserted ? index : it->second;
        }
    }

    const bool grouped = faceGroups.size() == faceCount;
    std::vector<std::array<int, 3>> ids(faceCount, {0, 0, 0});
    std::vector<QVector3D> normals(faceCount, QVector3D(0.0f, 0.0f, 1.0f));
    std::vector<char> valid(faceCount, 0);
    for (std::size_t faceIndex = 0; faceIndex < faceCount; ++faceIndex) {
        const auto& face = faces[faceIndex];
        if (!faceInRange(face, vertices.size())) {
            continue;
        }
        auto& corners = ids[faceIndex];
        for (int corner = 0; corner < 3; ++corner) {
            corners[static_cast<std::size_t>(corner)] = canonical[static_cast<std::size_t>(face[static_cast<std::size_t>(corner)])];
        }
        if (corners[0] == corners[1] || corners[1] == corners[2] || corners[2] == corners[0]) {
            continue;
        }
        const std::array<QVector3D, 3> points = {vertices[static_cast<std::size_t>(corners[0])],
                                                 vertices[static_cast<std::size_t>(corners[1])],
                                                 vertices[static_cast<std::size_t>(corners[2])]};
        const QVector3D cross = QVector3D::crossProduct(points[1] - points[0], points[2] - points[0]);
        if (!(cross.lengthSquared() > 0.0f)) {
            continue;
        }
        normals[faceIndex] = unitVector(cross);
        // 角点按内角加权：狭长三角形（扫掠曲面上常见）不会主导顶点法向。
        for (int corner = 0; corner < 3; ++corner) {
            const QVector3D& origin = points[static_cast<std::size_t>(corner)];
            const QVector3D toNext = unitVector(points[static_cast<std::size_t>((corner + 1) % 3)] - origin);
            const QVector3D toPrev = unitVector(points[static_cast<std::size_t>((corner + 2) % 3)] - origin);
            const double cosine = std::clamp(static_cast<double>(QVector3D::dotProduct(toNext, toPrev)), -1.0, 1.0);
            result.cornerWeight[faceIndex * 3 + static_cast<std::size_t>(corner)] = static_cast<float>(std::acos(cosine));
        }
        valid[faceIndex] = 1;
    }

    std::unordered_map<std::uint64_t, EdgeUse> edges;
    edges.reserve(faceCount * 2);
    for (std::size_t faceIndex = 0; faceIndex < faceCount; ++faceIndex) {
        if (!valid[faceIndex]) {
            continue;
        }
        for (int corner = 0; corner < 3; ++corner) {
            const int a = ids[faceIndex][static_cast<std::size_t>(corner)];
            const int b = ids[faceIndex][static_cast<std::size_t>((corner + 1) % 3)];
            const int low = std::min(a, b);
            const int high = std::max(a, b);
            EdgeUse& edge = edges[(static_cast<std::uint64_t>(static_cast<std::uint32_t>(low)) << 32)
                                  | static_cast<std::uint32_t>(high)];
            edge.a = low;
            edge.b = high;
            if (edge.count == 0) {
                edge.firstFace = static_cast<int>(faceIndex);
                edge.firstForward = a == low;
            } else if (edge.count == 1) {
                edge.secondFace = static_cast<int>(faceIndex);
                edge.secondForward = a == low;
            }
            ++edge.count;
        }
    }

    const float creaseCos = static_cast<float>(std::cos(std::clamp(options.creaseAngleDeg, 0.0, 180.0) * kPi / 180.0));
    const float groupCos = static_cast<float>(std::cos(std::clamp(options.groupCreaseAngleDeg, 0.0, 180.0) * kPi / 180.0));
    const auto cornerOf = [&ids](int face, int vertex) {
        for (int corner = 0; corner < 3; ++corner) {
            if (ids[static_cast<std::size_t>(face)][static_cast<std::size_t>(corner)] == vertex) {
                return face * 3 + corner;
            }
        }
        return -1;
    };
    CornerSets sets(faceCount * 3);
    for (const auto& [key, edge] : edges) {
        Q_UNUSED(key);
        bool hard = edge.count != 2;
        if (!hard) {
            const float dot = QVector3D::dotProduct(normals[static_cast<std::size_t>(edge.firstFace)],
                                                    normals[static_cast<std::size_t>(edge.secondFace)]);
            bool smooth = false;
            int orientation = 1;
            if (grouped) {
                const bool sameFace = faceGroups[static_cast<std::size_t>(edge.firstFace)]
                                      == faceGroups[static_cast<std::size_t>(edge.secondFace)];
                smooth = sameFace || dot >= groupCos;
                hard = !sameFace;
            } else {
                smooth = std::abs(dot) >= creaseCos;
                orientation = dot < 0.0f ? -1 : 1;
                hard = !smooth;
            }
            if (smooth) {
                for (const int vertex : {edge.a, edge.b}) {
                    const int a = cornerOf(edge.firstFace, vertex);
                    const int b = cornerOf(edge.secondFace, vertex);
                    if (a >= 0 && b >= 0) {
                        sets.join(a, b, orientation);
                    }
                }
            }
        }
        if (hard) {
            result.edges.push_back({edge.a, edge.b});
        } else {
            result.smoothEdges.push_back({edge.a, edge.b, edge.firstFace,
                                          edge.firstForward != edge.secondForward ? edge.secondFace : ~edge.secondFace});
        }
    }
    std::sort(result.edges.begin(), result.edges.end());

    // 并查集的根映射成紧凑的组号，求法向时只需一次线性累加。
    std::vector<int> groupOfRoot(faceCount * 3, -1);
    for (std::size_t faceIndex = 0; faceIndex < faceCount; ++faceIndex) {
        if (!valid[faceIndex]) {
            continue;
        }
        for (int corner = 0; corner < 3; ++corner) {
            const int index = static_cast<int>(faceIndex) * 3 + corner;
            const int root = sets.root(index);
            int& group = groupOfRoot[static_cast<std::size_t>(root)];
            if (group < 0) {
                group = result.groupCount++;
            }
            result.cornerGroup[static_cast<std::size_t>(index)] = group;
            result.cornerSign[static_cast<std::size_t>(index)] = static_cast<signed char>(sets.sign[static_cast<std::size_t>(index)]);
        }
    }
    return result;
}

std::vector<std::array<QVector3D, 3>> evaluateCornerNormals(const MeshSmoothing& smoothing,
                                                            const std::vector<QVector3D>& vertices,
                                                            const std::vector<std::array<int, 3>>& faces) {
    const std::size_t faceCount = faces.size();
    const QVector3D up(0.0f, 0.0f, 1.0f);
    std::vector<std::array<QVector3D, 3>> result(faceCount, {up, up, up});
    if (smoothing.cornerGroup.size() != faceCount * 3) {
        return result;
    }
    std::vector<QVector3D> faceNormals(faceCount, up);
    std::vector<QVector3D> sums(static_cast<std::size_t>(smoothing.groupCount), QVector3D(0.0f, 0.0f, 0.0f));
    for (std::size_t faceIndex = 0; faceIndex < faceCount; ++faceIndex) {
        const auto& face = faces[faceIndex];
        if (!faceInRange(face, vertices.size())) {
            continue;
        }
        const QVector3D cross = QVector3D::crossProduct(vertices[static_cast<std::size_t>(face[1])] - vertices[static_cast<std::size_t>(face[0])],
                                                        vertices[static_cast<std::size_t>(face[2])] - vertices[static_cast<std::size_t>(face[0])]);
        if (!(cross.lengthSquared() > 0.0f)) {
            continue;
        }
        faceNormals[faceIndex] = unitVector(cross);
        result[faceIndex] = {faceNormals[faceIndex], faceNormals[faceIndex], faceNormals[faceIndex]};
        for (std::size_t corner = 0; corner < 3; ++corner) {
            const std::size_t index = faceIndex * 3 + corner;
            const int group = smoothing.cornerGroup[index];
            if (group >= 0) {
                sums[static_cast<std::size_t>(group)] +=
                    faceNormals[faceIndex] * (smoothing.cornerWeight[index] * static_cast<float>(smoothing.cornerSign[index]));
            }
        }
    }
    for (std::size_t faceIndex = 0; faceIndex < faceCount; ++faceIndex) {
        for (std::size_t corner = 0; corner < 3; ++corner) {
            const std::size_t index = faceIndex * 3 + corner;
            const int group = smoothing.cornerGroup[index];
            if (group < 0) {
                continue;
            }
            const QVector3D& sum = sums[static_cast<std::size_t>(group)];
            if (sum.lengthSquared() > 1.0e-24f) {
                result[faceIndex][corner] = unitVector(sum) * static_cast<float>(smoothing.cornerSign[index]);
            }
        }
    }
    return result;
}

std::vector<std::array<int, 2>> silhouetteEdges(const MeshSmoothing& smoothing,
                                                const std::vector<QVector3D>& vertices,
                                                const std::vector<std::array<int, 3>>& faces,
                                                const QVector3D& viewDirection) {
    std::vector<std::array<int, 2>> result;
    if (smoothing.smoothEdges.empty() || !(viewDirection.lengthSquared() > 0.0f)) {
        return result;
    }
    // 三角形朝前（法向迎着视线）记 1；正好侧对视线的算朝后，这样侧对的一圈三角形也有轮廓。
    std::vector<signed char> front(faces.size(), 0);
    for (std::size_t faceIndex = 0; faceIndex < faces.size(); ++faceIndex) {
        const auto& face = faces[faceIndex];
        if (!faceInRange(face, vertices.size())) {
            continue;
        }
        const QVector3D cross = QVector3D::crossProduct(vertices[static_cast<std::size_t>(face[1])] - vertices[static_cast<std::size_t>(face[0])],
                                                        vertices[static_cast<std::size_t>(face[2])] - vertices[static_cast<std::size_t>(face[0])]);
        front[faceIndex] = QVector3D::dotProduct(cross, viewDirection) < 0.0f ? 1 : 0;
    }
    for (const MeshSmoothing::SmoothEdge& edge : smoothing.smoothEdges) {
        const bool flipped = edge.faceB < 0;
        const int faceB = flipped ? ~edge.faceB : edge.faceB;
        if (edge.faceA < 0 || faceB < 0 || static_cast<std::size_t>(edge.faceA) >= faces.size()
            || static_cast<std::size_t>(faceB) >= faces.size()) {
            continue;
        }
        // 绕序相反的一侧法向是反的，朝向也要反过来看。
        const bool frontA = front[static_cast<std::size_t>(edge.faceA)] != 0;
        const bool frontB = (front[static_cast<std::size_t>(faceB)] != 0) != flipped;
        if (frontA != frontB) {
            result.push_back({edge.a, edge.b});
        }
    }
    return result;
}

MeshShading computeMeshShading(const std::vector<QVector3D>& vertices,
                               const std::vector<std::array<int, 3>>& faces,
                               const std::vector<int>& faceGroups,
                               const MeshShadingOptions& options) {
    MeshSmoothing smoothing = buildMeshSmoothing(vertices, faces, faceGroups, options);
    MeshShading result;
    result.cornerNormals = evaluateCornerNormals(smoothing, vertices, faces);
    result.edges = std::move(smoothing.edges);
    return result;
}

} // namespace gt::rendering
