#include <QCoreApplication>
#include "templates/GeometryKitService.h"

#include <QJsonArray>
#include <QMatrix4x4>
#include <QVector3D>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <unordered_map>
#include <utility>
#include <vector>

namespace gt::templates {
namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr int kMaxVertices = 250000;
constexpr int kMaxElements = 400000;

// ---------------------------------------------------------------------------
// 中间网格表示：局部坐标下的顶点 + 三角面 + 折线段。
// 曲面图元填充 triangles，曲线图元填充 segments。
// ---------------------------------------------------------------------------
struct PrimitiveMesh {
    std::vector<QVector3D> vertices;
    std::vector<std::array<int, 3>> triangles;
    std::vector<std::array<int, 2>> segments;
};

double jsonNumber(const QJsonObject& object,
                  const QString& key,
                  double fallback,
                  std::initializer_list<QString> aliases = {}) {
    if (object.contains(key)) {
        return object.value(key).toDouble(fallback);
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return object.value(alias).toDouble(fallback);
        }
    }
    return fallback;
}

int jsonInt(const QJsonObject& object,
            const QString& key,
            int fallback,
            std::initializer_list<QString> aliases = {}) {
    if (object.contains(key)) {
        return object.value(key).toInt(fallback);
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return object.value(alias).toInt(fallback);
        }
    }
    return fallback;
}

bool jsonBool(const QJsonObject& object, const QString& key, bool fallback) {
    return object.contains(key) ? object.value(key).toBool(fallback) : fallback;
}

QVector3D jsonVec3(const QJsonObject& object, const QString& key, const QVector3D& fallback) {
    const QJsonArray array = object.value(key).toArray();
    if (array.size() >= 3) {
        return QVector3D(static_cast<float>(array[0].toDouble(fallback.x())),
                         static_cast<float>(array[1].toDouble(fallback.y())),
                         static_cast<float>(array[2].toDouble(fallback.z())));
    }
    return fallback;
}

// 从三角面集合派生去重的无向边（网壳/索网用）。
std::vector<std::array<int, 2>> edgesFromTriangles(const std::vector<std::array<int, 3>>& triangles) {
    std::map<std::pair<int, int>, std::array<int, 2>> unique;
    auto addEdge = [&unique](int a, int b) {
        if (a == b) {
            return;
        }
        const std::pair<int, int> key = a < b ? std::make_pair(a, b) : std::make_pair(b, a);
        unique.emplace(key, std::array<int, 2>{key.first, key.second});
    };
    for (const std::array<int, 3>& tri : triangles) {
        addEdge(tri[0], tri[1]);
        addEdge(tri[1], tri[2]);
        addEdge(tri[2], tri[0]);
    }
    std::vector<std::array<int, 2>> edges;
    edges.reserve(unique.size());
    for (const auto& entry : unique) {
        edges.push_back(entry.second);
    }
    return edges;
}

// ------------------------------- 曲面图元 ---------------------------------

// 平面矩形（XY），中心在原点，sizeX×sizeY，divX×divY 网格 → 三角面。
void buildPlane(const QJsonObject& p, PrimitiveMesh* mesh) {
    const double sizeX = jsonNumber(p, QStringLiteral("sizeX"), jsonNumber(p, QStringLiteral("size"), 1.0));
    const double sizeY = jsonNumber(p, QStringLiteral("sizeY"), jsonNumber(p, QStringLiteral("size"), 1.0));
    const int divX = std::max(1, jsonInt(p, QStringLiteral("divisionsX"), jsonInt(p, QStringLiteral("divisions"), 4)));
    const int divY = std::max(1, jsonInt(p, QStringLiteral("divisionsY"), jsonInt(p, QStringLiteral("divisions"), 4)));
    const int cols = divX + 1;
    for (int j = 0; j <= divY; ++j) {
        const double v = static_cast<double>(j) / divY;
        for (int i = 0; i <= divX; ++i) {
            const double u = static_cast<double>(i) / divX;
            mesh->vertices.emplace_back(static_cast<float>((u - 0.5) * sizeX),
                                        static_cast<float>((v - 0.5) * sizeY),
                                        0.0f);
        }
    }
    for (int j = 0; j < divY; ++j) {
        for (int i = 0; i < divX; ++i) {
            const int a = j * cols + i;
            const int b = a + 1;
            const int c = a + cols;
            const int d = c + 1;
            mesh->triangles.push_back({a, b, d});
            mesh->triangles.push_back({a, d, c});
        }
    }
}

// 圆盘（XY），半径 radius，radialDivisions 环 + circumferentialDivisions 分段。
void buildDisk(const QJsonObject& p, PrimitiveMesh* mesh) {
    const double radius = jsonNumber(p, QStringLiteral("radius"), 1.0);
    const int rings = std::max(1, jsonInt(p, QStringLiteral("radialDivisions"), jsonInt(p, QStringLiteral("divisions"), 4)));
    const int seg = std::max(3, jsonInt(p, QStringLiteral("circumferentialDivisions"), 16));
    mesh->vertices.emplace_back(0.0f, 0.0f, 0.0f); // center = index 0
    for (int r = 1; r <= rings; ++r) {
        const double rad = radius * static_cast<double>(r) / rings;
        for (int s = 0; s < seg; ++s) {
            const double a = 2.0 * kPi * s / seg;
            mesh->vertices.emplace_back(static_cast<float>(rad * std::cos(a)),
                                        static_cast<float>(rad * std::sin(a)),
                                        0.0f);
        }
    }
    auto ringVertex = [seg](int ring, int s) { return 1 + (ring - 1) * seg + (s % seg); };
    for (int s = 0; s < seg; ++s) { // inner fan
        mesh->triangles.push_back({0, ringVertex(1, s), ringVertex(1, s + 1)});
    }
    for (int r = 1; r < rings; ++r) {
        for (int s = 0; s < seg; ++s) {
            const int a = ringVertex(r, s);
            const int b = ringVertex(r, s + 1);
            const int c = ringVertex(r + 1, s);
            const int d = ringVertex(r + 1, s + 1);
            mesh->triangles.push_back({a, b, d});
            mesh->triangles.push_back({a, d, c});
        }
    }
}

// 圆柱侧面（轴 Z），半径 radius，高 height（中心在原点），开口（不封顶底）。
void buildCylinder(const QJsonObject& p, PrimitiveMesh* mesh) {
    const double radius = jsonNumber(p, QStringLiteral("radius"), 1.0);
    const double height = jsonNumber(p, QStringLiteral("height"), 2.0);
    const int axial = std::max(1, jsonInt(p, QStringLiteral("axialDivisions"), jsonInt(p, QStringLiteral("divisions"), 6)));
    const int seg = std::max(3, jsonInt(p, QStringLiteral("circumferentialDivisions"), 24));
    for (int j = 0; j <= axial; ++j) {
        const double z = -0.5 * height + height * j / axial;
        for (int s = 0; s < seg; ++s) {
            const double a = 2.0 * kPi * s / seg;
            mesh->vertices.emplace_back(static_cast<float>(radius * std::cos(a)),
                                        static_cast<float>(radius * std::sin(a)),
                                        static_cast<float>(z));
        }
    }
    auto vertex = [seg](int ring, int s) { return ring * seg + (s % seg); };
    for (int j = 0; j < axial; ++j) {
        for (int s = 0; s < seg; ++s) {
            const int a = vertex(j, s);
            const int b = vertex(j, s + 1);
            const int c = vertex(j + 1, s);
            const int d = vertex(j + 1, s + 1);
            mesh->triangles.push_back({a, b, d});
            mesh->triangles.push_back({a, d, c});
        }
    }
}

// 圆锥/圆台（轴 Z），底半径 bottomRadius，顶半径 topRadius（默认 0），高 height。
void buildCone(const QJsonObject& p, PrimitiveMesh* mesh) {
    const double bottomRadius = jsonNumber(p, QStringLiteral("bottomRadius"), jsonNumber(p, QStringLiteral("radius"), 1.0));
    const double topRadius = jsonNumber(p, QStringLiteral("topRadius"), 0.0);
    const double height = jsonNumber(p, QStringLiteral("height"), 2.0);
    const int axial = std::max(1, jsonInt(p, QStringLiteral("axialDivisions"), jsonInt(p, QStringLiteral("divisions"), 6)));
    const int seg = std::max(3, jsonInt(p, QStringLiteral("circumferentialDivisions"), 24));
    for (int j = 0; j <= axial; ++j) {
        const double t = static_cast<double>(j) / axial;
        const double z = -0.5 * height + height * t;
        const double rad = bottomRadius + (topRadius - bottomRadius) * t;
        for (int s = 0; s < seg; ++s) {
            const double a = 2.0 * kPi * s / seg;
            mesh->vertices.emplace_back(static_cast<float>(rad * std::cos(a)),
                                        static_cast<float>(rad * std::sin(a)),
                                        static_cast<float>(z));
        }
    }
    auto vertex = [seg](int ring, int s) { return ring * seg + (s % seg); };
    for (int j = 0; j < axial; ++j) {
        for (int s = 0; s < seg; ++s) {
            const int a = vertex(j, s);
            const int b = vertex(j, s + 1);
            const int c = vertex(j + 1, s);
            const int d = vertex(j + 1, s + 1);
            mesh->triangles.push_back({a, b, d});
            mesh->triangles.push_back({a, d, c});
        }
    }
}

// 球冠/穹顶：半径 radius，从顶点向下张开 sweepDeg（默认 90=半球），apex 在 +Z，底在 z=0。
void buildDome(const QJsonObject& p, PrimitiveMesh* mesh) {
    const double radius = jsonNumber(p, QStringLiteral("radius"), 1.0);
    const double sweep = kPi / 180.0 * jsonNumber(p, QStringLiteral("sweepDeg"), 90.0);
    const int latDiv = std::max(1, jsonInt(p, QStringLiteral("latDivisions"), jsonInt(p, QStringLiteral("divisions"), 8)));
    const int lonDiv = std::max(3, jsonInt(p, QStringLiteral("lonDivisions"), 24));
    const double baseZ = radius * std::cos(sweep);
    mesh->vertices.emplace_back(0.0f, 0.0f, static_cast<float>(radius - baseZ)); // apex = index 0, base sits at z=0
    for (int i = 1; i <= latDiv; ++i) {
        const double phi = sweep * i / latDiv; // polar angle from apex
        const double z = radius * std::cos(phi) - baseZ;
        const double rad = radius * std::sin(phi);
        for (int s = 0; s < lonDiv; ++s) {
            const double a = 2.0 * kPi * s / lonDiv;
            mesh->vertices.emplace_back(static_cast<float>(rad * std::cos(a)),
                                        static_cast<float>(rad * std::sin(a)),
                                        static_cast<float>(z));
        }
    }
    auto vertex = [lonDiv](int ring, int s) { return 1 + (ring - 1) * lonDiv + (s % lonDiv); };
    for (int s = 0; s < lonDiv; ++s) { // apex fan
        mesh->triangles.push_back({0, vertex(1, s), vertex(1, s + 1)});
    }
    for (int r = 1; r < latDiv; ++r) {
        for (int s = 0; s < lonDiv; ++s) {
            const int a = vertex(r, s);
            const int b = vertex(r, s + 1);
            const int c = vertex(r + 1, s);
            const int d = vertex(r + 1, s + 1);
            mesh->triangles.push_back({a, b, d});
            mesh->triangles.push_back({a, d, c});
        }
    }
}

// 圆环面：majorRadius（环心半径），minorRadius（管半径），majorDiv×minorDiv。
void buildTorus(const QJsonObject& p, PrimitiveMesh* mesh) {
    const double major = jsonNumber(p, QStringLiteral("majorRadius"), 2.0);
    const double minor = jsonNumber(p, QStringLiteral("minorRadius"), 0.5);
    const int majorDiv = std::max(3, jsonInt(p, QStringLiteral("majorDivisions"), 32));
    const int minorDiv = std::max(3, jsonInt(p, QStringLiteral("minorDivisions"), 16));
    for (int i = 0; i < majorDiv; ++i) {
        const double u = 2.0 * kPi * i / majorDiv;
        for (int j = 0; j < minorDiv; ++j) {
            const double v = 2.0 * kPi * j / minorDiv;
            const double r = major + minor * std::cos(v);
            mesh->vertices.emplace_back(static_cast<float>(r * std::cos(u)),
                                        static_cast<float>(r * std::sin(u)),
                                        static_cast<float>(minor * std::sin(v)));
        }
    }
    auto vertex = [majorDiv, minorDiv](int i, int j) {
        return (i % majorDiv) * minorDiv + (j % minorDiv);
    };
    for (int i = 0; i < majorDiv; ++i) {
        for (int j = 0; j < minorDiv; ++j) {
            const int a = vertex(i, j);
            const int b = vertex(i + 1, j);
            const int c = vertex(i, j + 1);
            const int d = vertex(i + 1, j + 1);
            mesh->triangles.push_back({a, b, d});
            mesh->triangles.push_back({a, d, c});
        }
    }
}

// 测地球（icosphere）：单位二十面体递归细分，得到近似均匀的三角网格。
void buildSphere(const QJsonObject& p, PrimitiveMesh* mesh) {
    const double radius = jsonNumber(p, QStringLiteral("radius"), 1.0);
    int level = jsonInt(p, QStringLiteral("subdivisions"), -1, {QStringLiteral("frequency")});
    if (level < 0) {
        // 由目标三角单元数推断细分级：faces = 20 * 4^level。
        const int target = jsonInt(p, QStringLiteral("targetCount"),
                                   jsonInt(p, QStringLiteral("targetMembraneElementCount"), 320));
        level = 0;
        int faces = 20;
        while (faces * 4 <= std::max(20, target) && level < 6) {
            faces *= 4;
            ++level;
        }
    }
    level = std::clamp(level, 0, 6);

    const float t = static_cast<float>((1.0 + std::sqrt(5.0)) / 2.0);
    std::vector<QVector3D> verts = {
        {-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0},
        {0, -1, t}, {0, 1, t}, {0, -1, -t}, {0, 1, -t},
        {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
    std::vector<std::array<int, 3>> faces = {
        {0, 11, 5}, {0, 5, 1}, {0, 1, 7}, {0, 7, 10}, {0, 10, 11},
        {1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
        {3, 9, 4}, {3, 4, 2}, {3, 2, 6}, {3, 6, 8}, {3, 8, 9},
        {4, 9, 5}, {2, 4, 11}, {6, 2, 10}, {8, 6, 7}, {9, 8, 1}};

    std::unordered_map<std::int64_t, int> midpointCache;
    auto midpoint = [&](int a, int b) {
        const std::int64_t key = a < b ? (static_cast<std::int64_t>(a) << 32) | static_cast<std::uint32_t>(b)
                                       : (static_cast<std::int64_t>(b) << 32) | static_cast<std::uint32_t>(a);
        auto it = midpointCache.find(key);
        if (it != midpointCache.end()) {
            return it->second;
        }
        const QVector3D mid = (verts[a] + verts[b]).normalized();
        const int index = static_cast<int>(verts.size());
        verts.push_back(mid);
        midpointCache.emplace(key, index);
        return index;
    };

    for (QVector3D& v : verts) {
        v.normalize();
    }
    for (int iter = 0; iter < level; ++iter) {
        std::vector<std::array<int, 3>> next;
        next.reserve(faces.size() * 4);
        for (const std::array<int, 3>& f : faces) {
            const int a = midpoint(f[0], f[1]);
            const int b = midpoint(f[1], f[2]);
            const int c = midpoint(f[2], f[0]);
            next.push_back({f[0], a, c});
            next.push_back({f[1], b, a});
            next.push_back({f[2], c, b});
            next.push_back({a, b, c});
        }
        faces.swap(next);
    }

    mesh->vertices.reserve(verts.size());
    for (const QVector3D& v : verts) {
        mesh->vertices.push_back(v * static_cast<float>(radius));
    }
    mesh->triangles = std::move(faces);
}

// ------------------------------- 曲线图元 ---------------------------------

void appendPolyline(const std::vector<QVector3D>& points, bool closed, PrimitiveMesh* mesh) {
    const int base = static_cast<int>(mesh->vertices.size());
    for (const QVector3D& pt : points) {
        mesh->vertices.push_back(pt);
    }
    const int count = static_cast<int>(points.size());
    for (int i = 0; i + 1 < count; ++i) {
        mesh->segments.push_back({base + i, base + i + 1});
    }
    if (closed && count > 2) {
        mesh->segments.push_back({base + count - 1, base});
    }
}

void buildSegment(const QJsonObject& p, PrimitiveMesh* mesh) {
    const QVector3D start = jsonVec3(p, QStringLiteral("start"), QVector3D(0, 0, 0));
    const QVector3D end = jsonVec3(p, QStringLiteral("end"), QVector3D(1, 0, 0));
    const int divisions = std::max(1, jsonInt(p, QStringLiteral("divisions"), 1));
    std::vector<QVector3D> points;
    for (int i = 0; i <= divisions; ++i) {
        const float t = static_cast<float>(i) / divisions;
        points.push_back(start * (1.0f - t) + end * t);
    }
    appendPolyline(points, false, mesh);
}

void buildPolyline(const QJsonObject& p, PrimitiveMesh* mesh) {
    const QJsonArray raw = p.value(QStringLiteral("points")).toArray();
    const bool closed = jsonBool(p, QStringLiteral("closed"), false);
    const int divisions = std::max(1, jsonInt(p, QStringLiteral("divisions"), 1));
    std::vector<QVector3D> controls;
    for (const QJsonValue& value : raw) {
        const QJsonArray coord = value.toArray();
        if (coord.size() >= 3) {
            controls.emplace_back(static_cast<float>(coord[0].toDouble()),
                                  static_cast<float>(coord[1].toDouble()),
                                  static_cast<float>(coord[2].toDouble()));
        }
    }
    if (controls.size() < 2) {
        return;
    }
    std::vector<QVector3D> points;
    const int segCount = closed ? static_cast<int>(controls.size()) : static_cast<int>(controls.size()) - 1;
    for (int s = 0; s < segCount; ++s) {
        const QVector3D& a = controls[s];
        const QVector3D& b = controls[(s + 1) % controls.size()];
        for (int i = 0; i < divisions; ++i) {
            const float t = static_cast<float>(i) / divisions;
            points.push_back(a * (1.0f - t) + b * t);
        }
    }
    if (!closed) {
        points.push_back(controls.back());
    }
    appendPolyline(points, closed, mesh);
}

void buildCircleOrArc(const QJsonObject& p, bool fullCircle, PrimitiveMesh* mesh) {
    const double radius = jsonNumber(p, QStringLiteral("radius"), 1.0);
    const int divisions = std::max(3, jsonInt(p, QStringLiteral("divisions"), 24));
    const double startDeg = fullCircle ? 0.0 : jsonNumber(p, QStringLiteral("startDeg"), 0.0);
    const double endDeg = fullCircle ? 360.0 : jsonNumber(p, QStringLiteral("endDeg"), 180.0);
    const double a0 = kPi / 180.0 * startDeg;
    const double a1 = kPi / 180.0 * endDeg;
    std::vector<QVector3D> points;
    for (int i = 0; i <= divisions; ++i) {
        const double a = a0 + (a1 - a0) * i / divisions;
        points.emplace_back(static_cast<float>(radius * std::cos(a)),
                            static_cast<float>(radius * std::sin(a)),
                            0.0f);
    }
    if (fullCircle) {
        points.pop_back();
        appendPolyline(points, true, mesh);
    } else {
        appendPolyline(points, false, mesh);
    }
}

void buildHelix(const QJsonObject& p, PrimitiveMesh* mesh) {
    const double radius = jsonNumber(p, QStringLiteral("radius"), 1.0);
    const double pitch = jsonNumber(p, QStringLiteral("pitch"), 1.0);
    const double turns = jsonNumber(p, QStringLiteral("turns"), 3.0);
    const int perTurn = std::max(4, jsonInt(p, QStringLiteral("divisionsPerTurn"), jsonInt(p, QStringLiteral("divisions"), 24)));
    const int total = std::max(1, static_cast<int>(std::lround(turns * perTurn)));
    std::vector<QVector3D> points;
    for (int i = 0; i <= total; ++i) {
        const double a = 2.0 * kPi * turns * i / total;
        const double z = pitch * turns * i / total;
        points.emplace_back(static_cast<float>(radius * std::cos(a)),
                            static_cast<float>(radius * std::sin(a)),
                            static_cast<float>(z));
    }
    appendPolyline(points, false, mesh);
}

// ---------------------------------------------------------------------------
// 变换：scale → rotate(欧拉 XYZ，度) → translate(origin)。
// ---------------------------------------------------------------------------
void applyTransform(const QJsonObject& primitive, PrimitiveMesh* mesh) {
    const QJsonObject transform = primitive.value(QStringLiteral("transform")).toObject();
    if (transform.isEmpty()) {
        return;
    }
    const QVector3D origin = jsonVec3(transform, QStringLiteral("origin"), QVector3D(0, 0, 0));
    const QVector3D rotate = jsonVec3(transform, QStringLiteral("rotate"), QVector3D(0, 0, 0));
    QVector3D scale = jsonVec3(transform, QStringLiteral("scale"), QVector3D(1, 1, 1));
    if (transform.value(QStringLiteral("scale")).isDouble()) {
        const float uniform = static_cast<float>(transform.value(QStringLiteral("scale")).toDouble(1.0));
        scale = QVector3D(uniform, uniform, uniform);
    }
    QMatrix4x4 matrix;
    matrix.translate(origin);
    matrix.rotate(rotate.z(), 0.0f, 0.0f, 1.0f);
    matrix.rotate(rotate.y(), 0.0f, 1.0f, 0.0f);
    matrix.rotate(rotate.x(), 1.0f, 0.0f, 0.0f);
    matrix.scale(scale);
    for (QVector3D& v : mesh->vertices) {
        v = matrix.map(v);
    }
}

bool buildPrimitiveMesh(const QString& shape, const QJsonObject& primitive, PrimitiveMesh* mesh) {
    if (shape == QStringLiteral("plane") || shape == QStringLiteral("rectangle")) {
        buildPlane(primitive, mesh);
    } else if (shape == QStringLiteral("disk")) {
        buildDisk(primitive, mesh);
    } else if (shape == QStringLiteral("cylinder")) {
        buildCylinder(primitive, mesh);
    } else if (shape == QStringLiteral("cone")) {
        buildCone(primitive, mesh);
    } else if (shape == QStringLiteral("dome") || shape == QStringLiteral("hemisphere")) {
        buildDome(primitive, mesh);
    } else if (shape == QStringLiteral("torus")) {
        buildTorus(primitive, mesh);
    } else if (shape == QStringLiteral("sphere")) {
        buildSphere(primitive, mesh);
    } else if (shape == QStringLiteral("segment") || shape == QStringLiteral("line")) {
        buildSegment(primitive, mesh);
    } else if (shape == QStringLiteral("polyline")) {
        buildPolyline(primitive, mesh);
    } else if (shape == QStringLiteral("circle")) {
        buildCircleOrArc(primitive, true, mesh);
    } else if (shape == QStringLiteral("arc")) {
        buildCircleOrArc(primitive, false, mesh);
    } else if (shape == QStringLiteral("helix")) {
        buildHelix(primitive, mesh);
    } else {
        return false;
    }
    applyTransform(primitive, mesh);
    return true;
}

// ---------------------------------------------------------------------------
// 全局节点焊接：落在公差内的重合顶点合并为同一个子节点。
// ---------------------------------------------------------------------------
class VertexWelder {
public:
    VertexWelder(gt::model::GuiModel& model, double tolerance, const QString& namePrefix)
        : model_(model), tolerance_(std::max(tolerance, 1.0e-9)), namePrefix_(namePrefix) {}

    // 返回焊接后的子节点 id（复用已存在的或新建）。newlyCreated 累加新建节点数。
    int weld(const QVector3D& world, GeometryKitResult* result) {
        const std::array<std::int64_t, 3> cell = cellOf(world);
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    const std::array<std::int64_t, 3> neighbor = {cell[0] + dx, cell[1] + dy, cell[2] + dz};
                    auto it = grid_.find(neighbor);
                    if (it == grid_.end()) {
                        continue;
                    }
                    for (int index : it->second) {
                        if ((positions_[index] - world).lengthSquared()
                            <= static_cast<float>(tolerance_ * tolerance_)) {
                            return subnodeIds_[index];
                        }
                    }
                }
            }
        }
        const int subnodeId = createNode(world, result);
        if (subnodeId <= 0) {
            return 0;
        }
        const int index = static_cast<int>(positions_.size());
        positions_.push_back(world);
        subnodeIds_.push_back(subnodeId);
        grid_[cell].push_back(index);
        return subnodeId;
    }

private:
    std::array<std::int64_t, 3> cellOf(const QVector3D& p) const {
        return {static_cast<std::int64_t>(std::llround(p.x() / tolerance_)),
                static_cast<std::int64_t>(std::llround(p.y() / tolerance_)),
                static_cast<std::int64_t>(std::llround(p.z() / tolerance_))};
    }

    int createNode(const QVector3D& world, GeometryKitResult* result) {
        const int nodeId = model_.addSingleNode(
            QStringLiteral("%1 N%2").arg(namePrefix_).arg(subnodeIds_.size() + 1), world, 0.0f);
        if (nodeId <= 0) {
            return 0;
        }
        result->nodeIds.push_back(nodeId);
        const auto& nodes = model_.generalizedNodes();
        if (nodes.empty() || nodes.back().id != nodeId || nodes.back().subnodes.empty()) {
            return 0;
        }
        const int subnodeId = nodes.back().subnodes.front().id;
        result->subnodeIds.push_back(subnodeId);
        return subnodeId;
    }

    struct CellHash {
        std::size_t operator()(const std::array<std::int64_t, 3>& c) const noexcept {
            std::size_t h = 1469598103934665603ULL;
            for (std::int64_t v : c) {
                h = (h ^ static_cast<std::size_t>(v)) * 1099511628211ULL;
            }
            return h;
        }
    };

    gt::model::GuiModel& model_;
    double tolerance_;
    QString namePrefix_;
    std::vector<QVector3D> positions_;
    std::vector<int> subnodeIds_;
    std::unordered_map<std::array<std::int64_t, 3>, std::vector<int>, CellHash> grid_;
};

} // namespace

GeometryKitResult buildGeometry(gt::model::GuiModel& model, const QJsonObject& parameters) {
    GeometryKitResult result;
    const QString namePrefix = parameters.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                   ? QStringLiteral("Geometry")
                                   : parameters.value(QStringLiteral("name")).toString().trimmed();
    const QJsonArray primitives = parameters.value(QStringLiteral("primitives")).toArray();
    if (primitives.isEmpty()) {
        result.message = QStringLiteral("未提供 primitives 图元数组。");
        return result;
    }

    // 第一遍：生成每个图元的世界坐标网格，统计包围盒用于自动公差。
    struct BakedPrimitive {
        QJsonObject spec;
        PrimitiveMesh mesh;
    };
    std::vector<BakedPrimitive> baked;
    baked.reserve(static_cast<std::size_t>(primitives.size()));
    QVector3D bboxMin(1e30f, 1e30f, 1e30f);
    QVector3D bboxMax(-1e30f, -1e30f, -1e30f);
    int totalVertices = 0;
    int totalTriangles = 0;
    int totalSegments = 0;
    for (const QJsonValue& value : primitives) {
        const QJsonObject spec = value.toObject();
        const QString shape = spec.value(QStringLiteral("shape")).toString().trimmed().toLower();
        BakedPrimitive item;
        item.spec = spec;
        if (!buildPrimitiveMesh(shape, spec, &item.mesh)) {
            result.message = QCoreApplication::translate("CGCS", "未知图元 shape：%1。").arg(shape);
            return result;
        }
        if (item.mesh.vertices.empty()) {
            result.message = QCoreApplication::translate("CGCS", "图元 %1 未生成任何顶点，请检查参数。").arg(shape);
            return result;
        }
        for (const QVector3D& v : item.mesh.vertices) {
            bboxMin = QVector3D(std::min(bboxMin.x(), v.x()), std::min(bboxMin.y(), v.y()), std::min(bboxMin.z(), v.z()));
            bboxMax = QVector3D(std::max(bboxMax.x(), v.x()), std::max(bboxMax.y(), v.y()), std::max(bboxMax.z(), v.z()));
        }
        totalVertices += static_cast<int>(item.mesh.vertices.size());
        totalTriangles += static_cast<int>(item.mesh.triangles.size());
        totalSegments += static_cast<int>(item.mesh.segments.size());
        baked.push_back(std::move(item));
    }
    if (totalVertices > kMaxVertices || (totalTriangles + totalSegments) > kMaxElements) {
        result.message = QCoreApplication::translate("CGCS", "几何规模超出上限（顶点 %1，单元 %2）。请减小网格密度。")
                             .arg(totalVertices)
                             .arg(totalTriangles + totalSegments);
        return result;
    }

    double tolerance = parameters.value(QStringLiteral("mergeTolerance")).toDouble(0.0);
    if (tolerance <= 0.0) {
        const QVector3D diag = bboxMax - bboxMin;
        const double extent = std::max({std::abs(diag.x()), std::abs(diag.y()), std::abs(diag.z()), 1.0f});
        tolerance = 1.0e-6 * extent;
    }

    {
        auto bulkMutation = model.beginBulkMutation();
        VertexWelder welder(model, tolerance, namePrefix);

        auto membraneRhoOverE = [](double density, double E) { return E > 0.0 ? density / E : 0.0; };

        for (const BakedPrimitive& item : baked) {
            // 焊接本图元顶点 → 全局子节点 id。
            std::vector<int> subnodeIds(item.mesh.vertices.size(), 0);
            for (std::size_t i = 0; i < item.mesh.vertices.size(); ++i) {
                subnodeIds[i] = welder.weld(item.mesh.vertices[i], &result);
                if (subnodeIds[i] <= 0) {
                    result.message = QStringLiteral("节点创建失败。");
                    return result;
                }
            }

            const QString element = item.spec.value(QStringLiteral("element")).toString().trimmed().toLower();
            const QString edgeElement = item.spec.value(QStringLiteral("edgeElement")).toString().trimmed().toLower();
            const bool hasTriangles = !item.mesh.triangles.empty();

            // ---- 面 → 膜单元 ----
            if (hasTriangles && (element == QStringLiteral("membrane") || element.isEmpty())) {
                const double E = jsonNumber(item.spec, QStringLiteral("E"), 1.0e9, {QStringLiteral("membraneE")});
                const double thickness = jsonNumber(item.spec, QStringLiteral("thickness"), 1.0e-3);
                const double density = jsonNumber(item.spec, QStringLiteral("density"), 0.0);
                const double poisson = jsonNumber(item.spec, QStringLiteral("poissonRatio"), 0.3);
                const int analysisType = jsonInt(item.spec, QStringLiteral("analysisType"), 1);
                const double forceValue = jsonNumber(item.spec, QStringLiteral("forceValue"), 0.0);
                for (const std::array<int, 3>& tri : item.mesh.triangles) {
                    const std::vector<int> ids = {subnodeIds[tri[0]], subnodeIds[tri[1]], subnodeIds[tri[2]]};
                    if (ids[0] == ids[1] || ids[1] == ids[2] || ids[0] == ids[2]) {
                        continue; // 焊接后退化的三角形跳过
                    }
                    QString error;
                    const int id = model.addMembraneElement(
                        QCoreApplication::translate("CGCS", "%1 膜%2").arg(namePrefix).arg(result.membraneElementIds.size() + 1),
                        ids, analysisType, E * thickness, forceValue, poisson, {0.0, 0.0, 0.0},
                        membraneRhoOverE(density, E), E, thickness, density, &error);
                    if (id > 0) {
                        result.membraneElementIds.push_back(id);
                    }
                }
            }

            // ---- 面 → 网壳杆件（element 为 cable/bar/beam 时用网格边；或 edgeElement 叠加）----
            const bool facesAsFrame = hasTriangles && !element.isEmpty() && element != QStringLiteral("membrane");
            const QString frameRole = facesAsFrame ? element : edgeElement;
            std::vector<std::array<int, 2>> frameEdges;
            if (!frameRole.isEmpty() && hasTriangles) {
                frameEdges = edgesFromTriangles(item.mesh.triangles);
            }

            // ---- 曲线段 → 索/杆/梁 ----
            std::vector<std::array<int, 2>> lineSegments = item.mesh.segments;
            const QString curveRole = !element.isEmpty() ? element : QStringLiteral("cable");

            auto createFrame = [&](const std::vector<std::array<int, 2>>& segs, const QString& role) {
                if (segs.empty() || role.isEmpty()) {
                    return;
                }
                if (role == QStringLiteral("beam")) {
                    const double E = jsonNumber(item.spec, QStringLiteral("beamE"), jsonNumber(item.spec, QStringLiteral("E"), 2.06e11));
                    const double A = jsonNumber(item.spec, QStringLiteral("beamA"), jsonNumber(item.spec, QStringLiteral("A"), 1.0e-3));
                    const double Iy = jsonNumber(item.spec, QStringLiteral("Iy"), 1.0e-6);
                    const double Iz = jsonNumber(item.spec, QStringLiteral("Iz"), 1.0e-6);
                    const double J = jsonNumber(item.spec, QStringLiteral("J"), 2.0e-6);
                    const double density = jsonNumber(item.spec, QStringLiteral("density"), 7850.0);
                    const double poisson = jsonNumber(item.spec, QStringLiteral("poissonRatio"), 0.3);
                    for (const std::array<int, 2>& e : segs) {
                        if (subnodeIds[e[0]] == subnodeIds[e[1]]) {
                            continue;
                        }
                        const int id = model.addBeamElement(
                            QCoreApplication::translate("CGCS", "%1 梁%2").arg(namePrefix).arg(result.beamElementIds.size() + 1),
                            subnodeIds[e[0]], subnodeIds[e[1]], E, A, Iy, Iz, J, density, poisson, true);
                        if (id > 0) {
                            result.beamElementIds.push_back(id);
                        }
                    }
                } else {
                    const double E = jsonNumber(item.spec, QStringLiteral("cableE"), jsonNumber(item.spec, QStringLiteral("E"), 1.6e11));
                    const double A = jsonNumber(item.spec, QStringLiteral("cableA"), jsonNumber(item.spec, QStringLiteral("A"), 8.0e-5));
                    const double density = jsonNumber(item.spec, QStringLiteral("density"), 7850.0);
                    const int analysisType = jsonInt(item.spec, QStringLiteral("analysisType"), 1);
                    const double initialStrain = jsonNumber(item.spec, QStringLiteral("initialStrain"), 0.0);
                    const double forceValue = jsonNumber(item.spec, QStringLiteral("forceValue"), 0.0);
                    const double rhoOverE = E > 0.0 ? density / E : 0.0;
                    const QString normalizedRole = gt::model::normalizedLineElementRole(role);
                    for (const std::array<int, 2>& e : segs) {
                        const std::vector<int> ids = {subnodeIds[e[0]], subnodeIds[e[1]]};
                        if (ids[0] == ids[1]) {
                            continue;
                        }
                        double restLength = 0.0;
                        if (analysisType == 1) {
                            restLength = gt::model::restLengthFromInitialStrain(
                                model.sequenceLengthPrecise(ids), initialStrain);
                            if (restLength <= 0.0) {
                                continue;
                            }
                        }
                        QString error;
                        const int id = model.addElement(
                            QStringLiteral("%1 %2%3").arg(namePrefix, normalizedRole).arg(result.lineElementIds.size() + 1),
                            ids, analysisType, normalizedRole, E * A, restLength, forceValue, rhoOverE, &error);
                        if (id > 0) {
                            result.lineElementIds.push_back(id);
                        }
                    }
                }
            };

            if (!frameEdges.empty()) {
                createFrame(frameEdges, frameRole);
            }
            if (!lineSegments.empty()) {
                createFrame(lineSegments, curveRole);
            }
        }
    }

    const int elementCount = static_cast<int>(result.membraneElementIds.size()
                                              + result.lineElementIds.size()
                                              + result.beamElementIds.size());
    if (result.subnodeIds.empty() || elementCount == 0) {
        result.message = QStringLiteral("几何已解析，但未生成任何单元。请检查每个图元的 element 角色是否与形状匹配。");
        return result;
    }

    result.ok = true;
    result.message = QCoreApplication::translate("CGCS", "几何已创建：节点 %1，膜 %2，索/杆 %3，梁 %4。")
                         .arg(result.subnodeIds.size())
                         .arg(result.membraneElementIds.size())
                         .arg(result.lineElementIds.size())
                         .arg(result.beamElementIds.size());
    QJsonObject data;
    data.insert(QStringLiteral("nodeCount"), static_cast<int>(result.subnodeIds.size()));
    data.insert(QStringLiteral("membraneElementCount"), static_cast<int>(result.membraneElementIds.size()));
    data.insert(QStringLiteral("lineElementCount"), static_cast<int>(result.lineElementIds.size()));
    data.insert(QStringLiteral("beamElementCount"), static_cast<int>(result.beamElementIds.size()));
    data.insert(QStringLiteral("mergeTolerance"), tolerance);
    result.data = data;
    return result;
}

} // namespace gt::templates
