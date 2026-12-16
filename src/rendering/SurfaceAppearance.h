#pragma once

#include "rendering/MeshShading.h"

#include <QVector3D>
#include <QtGlobal>
#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace gt::rendering {
inline quint64 surfaceEdgeKey(int a, int b) {
    if (a > b) std::swap(a, b);
    return (quint64(quint32(a)) << 32) | quint32(b);
}

struct SurfaceTriangle {
    std::array<int, 3> nodes;
    std::array<QVector3D, 3> points;
    quint64 material = 0;
};

// Corner groups join only across a shared manifold edge, with compatible
// material and a dihedral angle below 50 degrees. Signs handle mixed winding.
inline std::vector<std::array<QVector3D, 3>> smoothSurfaceNormals(
    const std::vector<SurfaceTriangle>& triangles,
    const std::unordered_set<quint64>& hardEdges) {
    struct Groups {
        std::vector<int> parent, rank, sign;
        explicit Groups(int n) : parent(n), rank(n), sign(n, 1) {
            std::iota(parent.begin(), parent.end(), 0);
        }
        int root(int i) {
            if (parent[i] != i) {
                const int p = parent[i]; parent[i] = root(p); sign[i] *= sign[p];
            }
            return parent[i];
        }
        void join(int a, int b, int orientation) {
            int ra = root(a), rb = root(b);
            if (ra == rb) return;
            const int relative = orientation * sign[a] * sign[b];
            if (rank[ra] < rank[rb]) std::swap(ra, rb);
            parent[rb] = ra; sign[rb] = relative;
            if (rank[ra] == rank[rb]) ++rank[ra];
        }
    } groups(static_cast<int>(triangles.size()) * 3);
    struct Edge { int first = -1, second = -1, count = 0; };
    std::unordered_map<quint64, Edge> edges;
    edges.reserve(triangles.size() * 2);
    std::vector<QVector3D> areaNormals(triangles.size()), faceNormals(triangles.size());
    for (int f = 0; f < static_cast<int>(triangles.size()); ++f) {
        const auto& t = triangles[f];
        const auto n = QVector3D::crossProduct(t.points[1] - t.points[0], t.points[2] - t.points[0]);
        areaNormals[f] = n;
        faceNormals[f] = n.lengthSquared() > 1e-20f ? unitVector(n) : QVector3D(0, 0, 1);
        for (int k = 0; k < 3; ++k) {
            auto& e = edges[surfaceEdgeKey(t.nodes[k], t.nodes[(k + 1) % 3])];
            if (e.count == 0) e.first = f;
            if (e.count == 1) e.second = f;
            ++e.count;
        }
    }
    for (const auto& [key, edge] : edges) {
        if (edge.count != 2 || hardEdges.count(key)) continue;
        const int a = edge.first, b = edge.second;
        if (triangles[a].material != triangles[b].material
            || areaNormals[a].lengthSquared() <= 1e-20f || areaNormals[b].lengthSquared() <= 1e-20f) continue;
        const float dot = QVector3D::dotProduct(faceNormals[a], faceNormals[b]);
        if (std::abs(dot) < 0.64278761f) continue;
        const int orientation = dot < 0 ? -1 : 1;
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j)
            if (triangles[a].nodes[i] == triangles[b].nodes[j]) groups.join(a * 3 + i, b * 3 + j, orientation);
    }
    std::vector<QVector3D> sums(triangles.size() * 3);
    for (int i = 0; i < static_cast<int>(sums.size()); ++i) {
        const int r = groups.root(i); sums[r] += areaNormals[i / 3] * float(groups.sign[i]);
    }
    std::vector<std::array<QVector3D, 3>> normals(triangles.size());
    for (int i = 0; i < static_cast<int>(sums.size()); ++i) {
        const int r = groups.root(i);
        normals[i / 3][i % 3] = sums[r].lengthSquared() > 1e-20f
            ? unitVector(sums[r]) * float(groups.sign[i]) : faceNormals[i / 3];
    }
    return normals;
}

// 钢绞线外观：外层钢丝根数和捻距（外层钢丝绕索轴一圈的长度）。
// 根数按 1×7、1×19、1×37、1×61、1×91、1×127 的外层 6/12/18/24/30/36 根取，
// 选钢丝直径不超过约 6 mm 的最少层数；1×7 捻距取 14 倍直径，多层的取 10 倍。
struct StrandLay {
    int outerWires = 12;
    double layLength = 0.16;
};
inline StrandLay strandLayForDiameter(double diameter) {
    StrandLay lay;
    if (!(diameter > 0.0)) return lay;
    int layers = 1;
    while (layers < 6 && diameter / (2 * layers + 1) > 0.006) ++layers;
    lay.outerWires = 6 * layers;
    lay.layLength = std::max(0.05, diameter * (layers == 1 ? 14.0 : 10.0));
    return lay;
}

struct CableSurfaceSegment {
    int start = 0, end = 0;
    QVector3D a, b;
    quint64 section = 0;
    double pitch = 1.0;
};
struct CableSurfaceFrame {
    bool forward = true;
    QVector3D localY;
    double phase = 0.0;
    // 与同一根索的相邻段相接的一端：两段轴线夹角的平分面法向（沿行进方向）。零向量 = 平头端。
    // 两段的圆柱都切到这个平面上，折角处表面、钢丝纹理和法线才对得上。
    QVector3D startMiter, endMiter;
};
inline std::vector<CableSurfaceFrame> continuousCableFrames(const std::vector<CableSurfaceSegment>& segments) {
    std::unordered_map<int, std::vector<int>> incident;
    incident.reserve(segments.size() * 2);
    for (int i = 0; i < static_cast<int>(segments.size()); ++i) {
        incident[segments[i].start].push_back(i); incident[segments[i].end].push_back(i);
    }
    auto nextAt = [&](int i, int node) {
        const auto& edges = incident.at(node);
        if (edges.size() != 2) return -1;
        const int j = edges[0] == i ? edges[1] : edges[0];
        const auto& s = segments[i]; const auto& t = segments[j];
        if (s.section != t.section) return -1;
        const QVector3D incoming = node == s.end ? s.b - s.a : s.a - s.b;
        const QVector3D outgoing = node == t.start ? t.b - t.a : t.a - t.b;
        if (incoming.lengthSquared() < 1e-16f || outgoing.lengthSquared() < 1e-16f
            || QVector3D::dotProduct(incoming.normalized(), outgoing.normalized()) < .5f) return -1;
        return j;
    };
    std::vector<CableSurfaceFrame> result(segments.size());
    std::vector<bool> visited(segments.size());
    auto walk = [&](int first, int start) {
        int i = first, node = start;
        double cycles = 0; QVector3D previousY;
        while (i >= 0 && !visited[i]) {
            visited[i] = true;
            const auto& s = segments[i]; auto& frame = result[i];
            frame.forward = node == s.start;
            const QVector3D axis = frame.forward ? s.b - s.a : s.a - s.b;
            const QVector3D tangent = axis.normalized();
            QVector3D y = previousY - tangent * QVector3D::dotProduct(previousY, tangent);
            if (y.lengthSquared() < 1e-12f) {
                const QVector3D hint = std::abs(tangent.z()) < .9f ? QVector3D(0, 0, 1) : QVector3D(0, 1, 0);
                y = hint - tangent * QVector3D::dotProduct(hint, tangent);
            }
            frame.localY = y.normalized(); previousY = frame.localY;
            frame.phase = std::fmod(cycles, 2.0); // both existing strand harmonics repeat every two turns
            cycles += axis.length() / std::max(s.pitch, 1e-12);
            node = frame.forward ? s.end : s.start;
            const int next = nextAt(i, node);
            if (next >= 0) {
                const auto& t = segments[next];
                const bool nextForward = node == t.start;
                // A closed loop comes back to its first piece through that piece's start node.
                if (!visited[next] || result[next].forward == nextForward) {
                    const QVector3D miter = unitVector(tangent + unitVector(nextForward ? t.b - t.a : t.a - t.b));
                    frame.endMiter = miter;
                    result[next].startMiter = miter;
                }
            }
            i = next;
        }
    };
    // Prefer open-chain endpoints so phase/orientation do not restart at each element.
    for (int i = 0; i < static_cast<int>(segments.size()); ++i) if (!visited[i]) {
        if (nextAt(i, segments[i].start) < 0) walk(i, segments[i].start);
        else if (nextAt(i, segments[i].end) < 0) walk(i, segments[i].end);
    }
    for (int i = 0; i < static_cast<int>(segments.size()); ++i) if (!visited[i]) walk(i, segments[i].start);
    return result;
}
} // namespace gt::rendering
