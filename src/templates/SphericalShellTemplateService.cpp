#include <QCoreApplication>
#include "templates/SphericalShellTemplateService.h"

#include "templates/TemplateMemberGroups.h"

#include <QJsonArray>
#include <QVector3D>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <set>
#include <tuple>
#include <vector>

namespace gt::templates {
namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kMinPositive = 1.0e-9;

QJsonArray idsToJson(const std::vector<int>& ids) {
    QJsonArray array;
    for (int id : ids) {
        array.push_back(id);
    }
    return array;
}

QString normalizedShellType(const QString& value) {
    const QString type = value.trimmed().toLower();
    if (type == QStringLiteral("schwedler") ||
        type == QStringLiteral("ribbed_ring") ||
        type == QStringLiteral("ribbed-ring") ||
        type == QStringLiteral("rib_ring_diagonal")) {
        return QStringLiteral("schwedler");
    }
    if (type == QStringLiteral("three_way") ||
        type == QStringLiteral("three-way") ||
        type == QStringLiteral("triangular") ||
        type == QStringLiteral("3way")) {
        return QStringLiteral("three_way");
    }
    if (type == QStringLiteral("geodesic") ||
        type == QStringLiteral("short_geodesic") ||
        type == QStringLiteral("short_line") ||
        type == QStringLiteral("short-thread")) {
        return QStringLiteral("geodesic");
    }
    return QStringLiteral("kiewitt");
}

double jsonDouble(const QJsonObject& object,
                  const QString& primaryKey,
                  double fallback,
                  std::initializer_list<QString> aliases = {}) {
    if (object.contains(primaryKey)) {
        return object.value(primaryKey).toDouble(fallback);
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return object.value(alias).toDouble(fallback);
        }
    }
    return fallback;
}

int jsonInt(const QJsonObject& object,
            const QString& primaryKey,
            int fallback,
            std::initializer_list<QString> aliases = {}) {
    if (object.contains(primaryKey)) {
        return object.value(primaryKey).toInt(fallback);
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return object.value(alias).toInt(fallback);
        }
    }
    return fallback;
}

bool jsonBool(const QJsonObject& object,
              const QString& primaryKey,
              bool fallback,
              std::initializer_list<QString> aliases = {}) {
    if (object.contains(primaryKey)) {
        return object.value(primaryKey).toBool(fallback);
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return object.value(alias).toBool(fallback);
        }
    }
    return fallback;
}

struct ShellGeometry {
    double radius = 0.0;
    double capRadius = 0.0;
    double centerZ = 0.0;
};

ShellGeometry makeGeometry(double span, double rise) {
    ShellGeometry geometry;
    geometry.capRadius = 0.5 * span;
    geometry.radius = (geometry.capRadius * geometry.capRadius + rise * rise) / (2.0 * rise);
    geometry.centerZ = rise - geometry.radius;
    return geometry;
}

QVector3D capPoint(const ShellGeometry& geometry, double x, double y) {
    const double r2 = x * x + y * y;
    const double z = geometry.centerZ + std::sqrt(std::max(0.0, geometry.radius * geometry.radius - r2));
    return QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
}

struct GeneratedShell {
    std::vector<QVector3D> points;
    std::vector<std::pair<int, int>> edges;
    std::vector<int> boundaryPointIndices;
    // Schwedler / Kiewitt：每个点所在的纬度圈（顶点为 0，向外递增），分组用；其余类型为空。
    std::vector<int> pointRing;
    // 三向 / 测地：节点不在纬度圈上，分组按杆件中点的平面半径等分成频率个环带。
    int radialBandCount = 0;
};

void addEdge(GeneratedShell& shell, std::set<std::pair<int, int>>& edgeSet, int a, int b) {
    if (a < 0 || b < 0 || a == b) {
        return;
    }
    const auto edge = std::minmax(a, b);
    if (edgeSet.insert(edge).second) {
        shell.edges.push_back(edge);
    }
}

GeneratedShell generateSchwedlerShell(const SphericalShellTemplateOptions& options, const ShellGeometry& geometry) {
    GeneratedShell shell;
    std::set<std::pair<int, int>> edgeSet;

    const int radialDivisions = std::clamp(options.radialDivisions, 1, 80);
    const int circumferentialDivisions = std::clamp(options.circumferentialDivisions, 6, 360);
    std::vector<std::vector<int>> rings(static_cast<std::size_t>(radialDivisions + 1));

    rings[0].push_back(static_cast<int>(shell.points.size()));
    shell.points.push_back(capPoint(geometry, 0.0, 0.0));
    shell.pointRing.push_back(0);

    for (int r = 1; r <= radialDivisions; ++r) {
        const double planeRadius = geometry.capRadius * static_cast<double>(r) / radialDivisions;
        rings[static_cast<std::size_t>(r)].resize(static_cast<std::size_t>(circumferentialDivisions));
        for (int j = 0; j < circumferentialDivisions; ++j) {
            const double theta = 2.0 * kPi * static_cast<double>(j) / circumferentialDivisions;
            const double x = planeRadius * std::cos(theta);
            const double y = planeRadius * std::sin(theta);
            rings[static_cast<std::size_t>(r)][static_cast<std::size_t>(j)] = static_cast<int>(shell.points.size());
            shell.points.push_back(capPoint(geometry, x, y));
            shell.pointRing.push_back(r);
        }
    }

    for (int j = 0; j < circumferentialDivisions; ++j) {
        addEdge(shell, edgeSet, rings[0][0], rings[1][static_cast<std::size_t>(j)]);
    }

    for (int r = 1; r <= radialDivisions; ++r) {
        for (int j = 0; j < circumferentialDivisions; ++j) {
            const int next = (j + 1) % circumferentialDivisions;
            addEdge(shell, edgeSet,
                    rings[static_cast<std::size_t>(r)][static_cast<std::size_t>(j)],
                    rings[static_cast<std::size_t>(r)][static_cast<std::size_t>(next)]);
            if (r < radialDivisions) {
                addEdge(shell, edgeSet,
                        rings[static_cast<std::size_t>(r)][static_cast<std::size_t>(j)],
                        rings[static_cast<std::size_t>(r + 1)][static_cast<std::size_t>(j)]);
                if ((r + j) % 2 == 0) {
                    addEdge(shell, edgeSet,
                            rings[static_cast<std::size_t>(r)][static_cast<std::size_t>(j)],
                            rings[static_cast<std::size_t>(r + 1)][static_cast<std::size_t>(next)]);
                } else {
                    addEdge(shell, edgeSet,
                            rings[static_cast<std::size_t>(r)][static_cast<std::size_t>(next)],
                            rings[static_cast<std::size_t>(r + 1)][static_cast<std::size_t>(j)]);
                }
            }
        }
    }

    shell.boundaryPointIndices = rings[static_cast<std::size_t>(radialDivisions)];
    return shell;
}

GeneratedShell generateKiewittShell(const SphericalShellTemplateOptions& options, const ShellGeometry& geometry) {
    GeneratedShell shell;
    std::set<std::pair<int, int>> edgeSet;
    std::map<std::pair<long long, long long>, int> pointIndexByPlanCoord;

    const int sectors = std::clamp(options.radialDivisions, 3, 120);
    const int subdivisions = std::clamp(
        options.frequency > 0
            ? options.frequency
            : std::max(1, options.circumferentialDivisions / std::max(1, sectors)),
        1,
        80);
    const double quantization = 1.0e9;

    auto addPlanPoint = [&](double x, double y, int ring) {
        const auto key = std::make_pair(static_cast<long long>(std::llround(x * quantization)),
                                        static_cast<long long>(std::llround(y * quantization)));
        auto it = pointIndexByPlanCoord.find(key);
        if (it != pointIndexByPlanCoord.end()) {
            return it->second;
        }
        const int id = static_cast<int>(shell.points.size());
        pointIndexByPlanCoord.insert({key, id});
        shell.points.push_back(capPoint(geometry, x, y));
        shell.pointRing.push_back(ring);
        if (std::abs(std::hypot(x, y) - geometry.capRadius) <= geometry.capRadius * 1.0e-7) {
            shell.boundaryPointIndices.push_back(id);
        }
        return id;
    };

    for (int sector = 0; sector < sectors; ++sector) {
        const double a0 = 2.0 * kPi * static_cast<double>(sector) / sectors;
        const double a1 = 2.0 * kPi * static_cast<double>(sector + 1) / sectors;

        std::vector<std::vector<int>> local(static_cast<std::size_t>(subdivisions + 1));
        for (int row = 0; row <= subdivisions; ++row) {
            local[static_cast<std::size_t>(row)].resize(static_cast<std::size_t>(row + 1), -1);
            const double ringRadius = geometry.capRadius * static_cast<double>(row) / subdivisions;
            for (int col = 0; col <= row; ++col) {
                const double theta = row > 0
                    ? a0 + (a1 - a0) * static_cast<double>(col) / row
                    : a0;
                const double x = ringRadius * std::cos(theta);
                const double y = ringRadius * std::sin(theta);
                local[static_cast<std::size_t>(row)][static_cast<std::size_t>(col)] = addPlanPoint(x, y, row);
            }
        }

        for (int row = 0; row <= subdivisions; ++row) {
            for (int col = 0; col <= row; ++col) {
                const int current = local[static_cast<std::size_t>(row)][static_cast<std::size_t>(col)];
                if (col + 1 <= row) {
                    addEdge(shell, edgeSet,
                            current,
                            local[static_cast<std::size_t>(row)][static_cast<std::size_t>(col + 1)]);
                }
                if (row + 1 <= subdivisions) {
                    addEdge(shell, edgeSet,
                            current,
                            local[static_cast<std::size_t>(row + 1)][static_cast<std::size_t>(col)]);
                    addEdge(shell, edgeSet,
                            current,
                            local[static_cast<std::size_t>(row + 1)][static_cast<std::size_t>(col + 1)]);
                }
            }
        }
    }

    if (shell.boundaryPointIndices.empty()) {
        for (const auto& [key, id] : pointIndexByPlanCoord) {
            Q_UNUSED(key);
            const QVector3D& point = shell.points[static_cast<std::size_t>(id)];
            const double r = std::hypot(static_cast<double>(point.x()), static_cast<double>(point.y()));
            if (r >= geometry.capRadius * 0.999) {
                shell.boundaryPointIndices.push_back(id);
            }
        }
    }

    return shell;
}

GeneratedShell generateThreeWayShell(const SphericalShellTemplateOptions& options, const ShellGeometry& geometry) {
    GeneratedShell shell;
    std::set<std::pair<int, int>> edgeSet;
    std::map<std::pair<int, int>, int> indexByCoord;

    const int frequency = std::clamp(options.frequency > 0 ? options.frequency : options.radialDivisions, 2, 80);
    shell.radialBandCount = frequency;
    const double step = geometry.capRadius / frequency;
    const double rowHeight = step * std::sqrt(3.0) * 0.5;
    const int qMax = static_cast<int>(std::ceil(geometry.capRadius / rowHeight)) + 2;
    const double tolerance = step * 0.55;

    auto addPoint = [&](int i, int j) {
        const double x = step * (static_cast<double>(i) + 0.5 * static_cast<double>(j));
        const double y = rowHeight * static_cast<double>(j);
        if (x * x + y * y > geometry.capRadius * geometry.capRadius + tolerance * tolerance) {
            return 0;
        }
        const auto key = std::make_pair(i, j);
        auto it = indexByCoord.find(key);
        if (it != indexByCoord.end()) {
            return it->second;
        }
        const int id = static_cast<int>(shell.points.size());
        indexByCoord.insert({key, id});
        shell.points.push_back(capPoint(geometry, x, y));
        if (std::abs(std::sqrt(x * x + y * y) - geometry.capRadius) <= tolerance) {
            shell.boundaryPointIndices.push_back(id);
        }
        return id;
    };

    for (int j = -qMax; j <= qMax; ++j) {
        for (int i = -2 * frequency; i <= 2 * frequency; ++i) {
            addPoint(i, j);
        }
    }

    const std::array<std::pair<int, int>, 3> directions = {
        std::make_pair(1, 0),
        std::make_pair(0, 1),
        std::make_pair(1, -1)
    };
    for (const auto& [key, id] : indexByCoord) {
        for (const auto& direction : directions) {
            const auto neighborKey = std::make_pair(key.first + direction.first, key.second + direction.second);
            auto neighborIt = indexByCoord.find(neighborKey);
            if (neighborIt != indexByCoord.end()) {
                addEdge(shell, edgeSet, id, neighborIt->second);
            }
        }
    }

    if (shell.boundaryPointIndices.empty()) {
        for (const auto& [key, id] : indexByCoord) {
            const QVector3D& point = shell.points[static_cast<std::size_t>(id)];
            const double r = std::hypot(static_cast<double>(point.x()), static_cast<double>(point.y()));
            if (r > geometry.capRadius - step * 1.2) {
                shell.boundaryPointIndices.push_back(id);
            }
        }
    }
    return shell;
}

QVector3D normalized(const QVector3D& v) {
    const double length = std::sqrt(static_cast<double>(v.x()) * v.x() +
                                    static_cast<double>(v.y()) * v.y() +
                                    static_cast<double>(v.z()) * v.z());
    if (length < kMinPositive) {
        return QVector3D(0.0f, 0.0f, 1.0f);
    }
    return QVector3D(static_cast<float>(v.x() / length),
                     static_cast<float>(v.y() / length),
                     static_cast<float>(v.z() / length));
}

GeneratedShell generateGeodesicShell(const SphericalShellTemplateOptions& options, const ShellGeometry& geometry) {
    GeneratedShell shell;
    std::set<std::pair<int, int>> edgeSet;
    std::map<std::tuple<int, int, int>, int> indexByQuantizedDirection;

    const int frequency = std::clamp(options.frequency > 0 ? options.frequency : 3, 1, 10);
    shell.radialBandCount = frequency;
    const double phi = (1.0 + std::sqrt(5.0)) * 0.5;
    std::vector<QVector3D> baseVertices = {
        {-1.0f, static_cast<float>(phi), 0.0f},
        {1.0f, static_cast<float>(phi), 0.0f},
        {-1.0f, static_cast<float>(-phi), 0.0f},
        {1.0f, static_cast<float>(-phi), 0.0f},
        {0.0f, -1.0f, static_cast<float>(phi)},
        {0.0f, 1.0f, static_cast<float>(phi)},
        {0.0f, -1.0f, static_cast<float>(-phi)},
        {0.0f, 1.0f, static_cast<float>(-phi)},
        {static_cast<float>(phi), 0.0f, -1.0f},
        {static_cast<float>(phi), 0.0f, 1.0f},
        {static_cast<float>(-phi), 0.0f, -1.0f},
        {static_cast<float>(-phi), 0.0f, 1.0f}
    };
    for (QVector3D& vertex : baseVertices) {
        vertex = normalized(vertex);
    }

    const std::vector<std::array<int, 3>> faces = {
        {0, 11, 5}, {0, 5, 1}, {0, 1, 7}, {0, 7, 10}, {0, 10, 11},
        {1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
        {3, 9, 4}, {3, 4, 2}, {3, 2, 6}, {3, 6, 8}, {3, 8, 9},
        {4, 9, 5}, {2, 4, 11}, {6, 2, 10}, {8, 6, 7}, {9, 8, 1}
    };

    const double minUnitZ = geometry.centerZ / geometry.radius;
    auto addProjectedDirection = [&](const QVector3D& direction) {
        const QVector3D unit = normalized(direction);
        if (unit.z() < minUnitZ - 1.0e-8) {
            return -1;
        }
        const int qx = static_cast<int>(std::llround(unit.x() * 1000000.0));
        const int qy = static_cast<int>(std::llround(unit.y() * 1000000.0));
        const int qz = static_cast<int>(std::llround(unit.z() * 1000000.0));
        const auto key = std::make_tuple(qx, qy, qz);
        auto it = indexByQuantizedDirection.find(key);
        if (it != indexByQuantizedDirection.end()) {
            return it->second;
        }
        const double x = geometry.radius * unit.x();
        const double y = geometry.radius * unit.y();
        const double z = geometry.centerZ + geometry.radius * unit.z();
        if (x * x + y * y > geometry.capRadius * geometry.capRadius + 1.0e-6) {
            return -1;
        }
        const int id = static_cast<int>(shell.points.size());
        indexByQuantizedDirection.insert({key, id});
        shell.points.push_back(QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)));
        if (std::abs(std::hypot(x, y) - geometry.capRadius) <= geometry.capRadius / std::max(6, frequency * 4)) {
            shell.boundaryPointIndices.push_back(id);
        }
        return id;
    };

    for (const auto& face : faces) {
        std::vector<std::vector<int>> local(static_cast<std::size_t>(frequency + 1));
        for (int i = 0; i <= frequency; ++i) {
            local[static_cast<std::size_t>(i)].resize(static_cast<std::size_t>(frequency - i + 1), -1);
            for (int j = 0; j <= frequency - i; ++j) {
                const int k = frequency - i - j;
                const QVector3D direction =
                    (static_cast<float>(i) * baseVertices[static_cast<std::size_t>(face[0])] +
                     static_cast<float>(j) * baseVertices[static_cast<std::size_t>(face[1])] +
                     static_cast<float>(k) * baseVertices[static_cast<std::size_t>(face[2])]) /
                    static_cast<float>(frequency);
                local[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = addProjectedDirection(direction);
            }
        }
        for (int i = 0; i <= frequency; ++i) {
            for (int j = 0; j <= frequency - i; ++j) {
                const int current = local[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)];
                if (current < 0) {
                    continue;
                }
                if (i + 1 <= frequency && j <= frequency - i - 1) {
                    addEdge(shell, edgeSet, current, local[static_cast<std::size_t>(i + 1)][static_cast<std::size_t>(j)]);
                }
                if (j + 1 <= frequency - i) {
                    addEdge(shell, edgeSet, current, local[static_cast<std::size_t>(i)][static_cast<std::size_t>(j + 1)]);
                }
                if (i + 1 <= frequency && j > 0) {
                    addEdge(shell, edgeSet, current, local[static_cast<std::size_t>(i + 1)][static_cast<std::size_t>(j - 1)]);
                }
            }
        }
    }

    if (shell.boundaryPointIndices.empty()) {
        const double tolerance = geometry.capRadius / std::max(4, frequency * 3);
        for (int i = 0; i < static_cast<int>(shell.points.size()); ++i) {
            const QVector3D& point = shell.points[static_cast<std::size_t>(i)];
            const double r = std::hypot(static_cast<double>(point.x()), static_cast<double>(point.y()));
            if (r >= geometry.capRadius - tolerance) {
                shell.boundaryPointIndices.push_back(i);
            }
        }
    }
    return shell;
}

void forceCircularBoundary(GeneratedShell& shell, const ShellGeometry& geometry) {
    if (shell.points.empty()) {
        return;
    }
    if (shell.boundaryPointIndices.empty()) {
        double maxRadius = 0.0;
        for (const QVector3D& point : shell.points) {
            maxRadius = std::max(maxRadius,
                                 std::hypot(static_cast<double>(point.x()), static_cast<double>(point.y())));
        }
        const double tolerance = std::max(geometry.capRadius * 1.0e-6,
                                          std::max(geometry.capRadius - maxRadius, geometry.capRadius * 0.05));
        for (int i = 0; i < static_cast<int>(shell.points.size()); ++i) {
            const QVector3D& point = shell.points[static_cast<std::size_t>(i)];
            const double radius = std::hypot(static_cast<double>(point.x()), static_cast<double>(point.y()));
            if (radius >= maxRadius - tolerance) {
                shell.boundaryPointIndices.push_back(i);
            }
        }
    }

    std::set<int> uniqueBoundary;
    std::vector<int> circularBoundary;
    circularBoundary.reserve(shell.boundaryPointIndices.size());
    for (int pointIndex : shell.boundaryPointIndices) {
        if (pointIndex < 0
            || pointIndex >= static_cast<int>(shell.points.size())
            || !uniqueBoundary.insert(pointIndex).second) {
            continue;
        }
        QVector3D& point = shell.points[static_cast<std::size_t>(pointIndex)];
        const double radius = std::hypot(static_cast<double>(point.x()), static_cast<double>(point.y()));
        if (radius <= kMinPositive) {
            continue;
        }
        const double theta = std::atan2(static_cast<double>(point.y()), static_cast<double>(point.x()));
        point = capPoint(geometry,
                         geometry.capRadius * std::cos(theta),
                         geometry.capRadius * std::sin(theta));
        circularBoundary.push_back(pointIndex);
    }
    std::sort(circularBoundary.begin(), circularBoundary.end(), [&shell](int lhs, int rhs) {
        const QVector3D& a = shell.points[static_cast<std::size_t>(lhs)];
        const QVector3D& b = shell.points[static_cast<std::size_t>(rhs)];
        double angleA = std::atan2(static_cast<double>(a.y()), static_cast<double>(a.x()));
        double angleB = std::atan2(static_cast<double>(b.y()), static_cast<double>(b.x()));
        if (angleA < 0.0) {
            angleA += 2.0 * kPi;
        }
        if (angleB < 0.0) {
            angleB += 2.0 * kPi;
        }
        return angleA < angleB;
    });

    if (circularBoundary.size() >= 3) {
        std::set<std::pair<int, int>> edgeSet;
        for (const auto& edge : shell.edges) {
            edgeSet.insert(std::minmax(edge.first, edge.second));
        }
        for (std::size_t i = 0; i < circularBoundary.size(); ++i) {
            const int a = circularBoundary[i];
            const int b = circularBoundary[(i + 1) % circularBoundary.size()];
            addEdge(shell, edgeSet, a, b);
        }
    }
    shell.boundaryPointIndices = std::move(circularBoundary);
}

std::vector<int> selectSupportPointIndices(const GeneratedShell& shell, const QString& supportMode) {
    const QString mode = supportMode.trimmed().toLower();
    if (mode == QStringLiteral("none") || shell.boundaryPointIndices.empty()) {
        return {};
    }
    if (mode == QStringLiteral("corners") || mode == QStringLiteral("four") || mode == QStringLiteral("four_points")) {
        std::array<int, 4> selected = {-1, -1, -1, -1};
        std::array<double, 4> best = {1.0e100, 1.0e100, 1.0e100, 1.0e100};
        const std::array<double, 4> targetAngles = {0.0, 0.5 * kPi, kPi, 1.5 * kPi};
        for (int pointIndex : shell.boundaryPointIndices) {
            const QVector3D& point = shell.points[static_cast<std::size_t>(pointIndex)];
            double angle = std::atan2(static_cast<double>(point.y()), static_cast<double>(point.x()));
            if (angle < 0.0) {
                angle += 2.0 * kPi;
            }
            for (int i = 0; i < 4; ++i) {
                double diff = std::abs(angle - targetAngles[static_cast<std::size_t>(i)]);
                diff = std::min(diff, 2.0 * kPi - diff);
                if (diff < best[static_cast<std::size_t>(i)]) {
                    best[static_cast<std::size_t>(i)] = diff;
                    selected[static_cast<std::size_t>(i)] = pointIndex;
                }
            }
        }
        std::set<int> unique;
        for (int pointIndex : selected) {
            if (pointIndex >= 0) {
                unique.insert(pointIndex);
            }
        }
        return {unique.begin(), unique.end()};
    }
    std::set<int> unique(shell.boundaryPointIndices.begin(), shell.boundaryPointIndices.end());
    return {unique.begin(), unique.end()};
}

} // namespace

SphericalShellTemplateOptions sphericalShellTemplateOptionsFromJson(const QJsonObject& parameters) {
    SphericalShellTemplateOptions options;
    options.type = normalizedShellType(parameters.value(QStringLiteral("type")).toString(options.type));
    options.name = parameters.value(QStringLiteral("name")).toString(options.name).trimmed();
    if (options.name.isEmpty()) {
        options.name = QStringLiteral("Spherical Shell");
    }
    options.span = jsonDouble(parameters, QStringLiteral("span"), options.span, {QStringLiteral("diameter")});
    options.rise = jsonDouble(parameters, QStringLiteral("rise"), options.rise, {QStringLiteral("height")});
    options.radialDivisions = jsonInt(parameters, QStringLiteral("radialDivisions"), options.radialDivisions, {QStringLiteral("rings")});
    options.circumferentialDivisions = jsonInt(parameters, QStringLiteral("circumferentialDivisions"), options.circumferentialDivisions, {QStringLiteral("sectors")});
    options.frequency = jsonInt(parameters, QStringLiteral("frequency"), options.frequency, {QStringLiteral("subdivision")});
    options.includeSupports = jsonBool(parameters, QStringLiteral("includeSupports"), options.includeSupports, {QStringLiteral("supports")});
    options.supportMode = parameters.value(QStringLiteral("supportMode")).toString(options.supportMode);
    options.elasticModulus = jsonDouble(parameters, QStringLiteral("E"), options.elasticModulus, {QStringLiteral("elasticModulus")});
    options.area = jsonDouble(parameters, QStringLiteral("A"), options.area, {QStringLiteral("area")});
    options.inertiaY = jsonDouble(parameters, QStringLiteral("Iy"), options.inertiaY, {QStringLiteral("inertiaY")});
    options.inertiaZ = jsonDouble(parameters, QStringLiteral("Iz"), options.inertiaZ, {QStringLiteral("inertiaZ")});
    options.torsionConstant = jsonDouble(parameters, QStringLiteral("J"), options.torsionConstant, {QStringLiteral("torsionConstant")});
    options.density = jsonDouble(parameters, QStringLiteral("density"), options.density);
    options.poissonRatio = jsonDouble(parameters, QStringLiteral("poissonRatio"), options.poissonRatio);
    options.sectionLibraryKind =
        parameters.value(QStringLiteral("sectionLibraryKind"))
            .toString(parameters.value(QStringLiteral("sectionKind")).toString()).trimmed().toLower();
    options.sectionName = parameters.value(QStringLiteral("sectionName")).toString().trimmed();
    options.sectionParameters = parameters.value(QStringLiteral("sectionParameters")).toObject();
    return options;
}

SphericalShellTemplateResult createSphericalShell(gt::model::GuiModel& model,
                                                  const SphericalShellTemplateOptions& inputOptions) {
    SphericalShellTemplateOptions options = inputOptions;
    options.type = normalizedShellType(options.type);
    options.span = std::max(options.span, kMinPositive);
    options.rise = std::clamp(options.rise, kMinPositive, 0.5 * options.span);
    options.radialDivisions = std::clamp(options.radialDivisions, 1, 80);
    options.circumferentialDivisions = std::clamp(options.circumferentialDivisions, 6, 360);
    options.frequency = std::clamp(options.frequency, 0, 80);
    options.area = std::max(options.area, kMinPositive);
    options.inertiaY = std::max(options.inertiaY, kMinPositive);
    options.inertiaZ = std::max(options.inertiaZ, kMinPositive);
    options.torsionConstant = std::max(options.torsionConstant, kMinPositive);

    SphericalShellTemplateResult result;
    const ShellGeometry geometry = makeGeometry(options.span, options.rise);
    GeneratedShell shell;
    if (options.type == QStringLiteral("three_way")) {
        if (options.frequency <= 0) {
            options.frequency = 8;
        }
        shell = generateThreeWayShell(options, geometry);
    } else if (options.type == QStringLiteral("geodesic")) {
        if (options.frequency <= 0) {
            options.frequency = 3;
        }
        shell = generateGeodesicShell(options, geometry);
    } else if (options.type == QStringLiteral("schwedler")) {
        shell = generateSchwedlerShell(options, geometry);
    } else {
        shell = generateKiewittShell(options, geometry);
    }
    forceCircularBoundary(shell, geometry);

    if (shell.points.empty() || shell.edges.empty() || shell.points.size() > 100000 || shell.edges.size() > 300000) {
        result.message = QStringLiteral("Spherical shell template size is out of supported range.");
        return result;
    }

    // 批量模式：否则每加一个节点/梁都会全量重算 ID、自重荷载和查找缓存，整体 O(n^2)。
    auto bulkMutation = model.beginBulkMutation();

    std::vector<int> pointToSubnode(shell.points.size(), 0);
    for (int i = 0; i < static_cast<int>(shell.points.size()); ++i) {
        const QString nodeName = QStringLiteral("%1 Node %2").arg(options.name).arg(i + 1);
        const int nodeId = model.addSingleNode(nodeName, shell.points[static_cast<std::size_t>(i)], 0.0f);
        if (nodeId <= 0) {
            continue;
        }
        result.nodeIds.push_back(nodeId);
        const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
        if (node == nullptr || node->subnodes.empty()) {
            continue;
        }
        pointToSubnode[static_cast<std::size_t>(i)] = node->subnodes.front().id;
        result.subnodeIds.push_back(node->subnodes.front().id);
    }

    // 分组：有纬度圈时同圈杆件为「环向杆k」、第 k−1 圈到第 k 圈之间为「径/斜杆k」（顶点为第 0 圈）；
    // 否则按杆件中点平面半径分带为「杆件k」。圈号、带号都由内向外。
    const bool ringed = shell.pointRing.size() == shell.points.size();
    const int ringCount = ringed ? *std::max_element(shell.pointRing.begin(), shell.pointRing.end()) : 0;
    const int bandCount = std::max(1, shell.radialBandCount);
    std::vector<std::vector<int>> hoopMembers(static_cast<std::size_t>(ringCount + 1));
    std::vector<std::vector<int>> crossMembers(static_cast<std::size_t>(ringCount + 1));
    std::vector<std::vector<int>> bandMembers(static_cast<std::size_t>(bandCount + 1));
    auto recordGroup = [&](const std::pair<int, int>& edge, int beamId) {
        if (ringed) {
            const int ringA = shell.pointRing[static_cast<std::size_t>(edge.first)];
            const int ringB = shell.pointRing[static_cast<std::size_t>(edge.second)];
            (ringA == ringB ? hoopMembers : crossMembers)[static_cast<std::size_t>(std::max(ringA, ringB))].push_back(beamId);
            return;
        }
        const QVector3D mid = 0.5f * (shell.points[static_cast<std::size_t>(edge.first)]
                                      + shell.points[static_cast<std::size_t>(edge.second)]);
        const double planeRadius = std::hypot(static_cast<double>(mid.x()), static_cast<double>(mid.y()));
        const int band = std::clamp(static_cast<int>(std::ceil(planeRadius / geometry.capRadius * bandCount)), 1, bandCount);
        bandMembers[static_cast<std::size_t>(band)].push_back(beamId);
    };

    int beamSerial = 1;
    for (const auto& edge : shell.edges) {
        const int a = pointToSubnode[static_cast<std::size_t>(edge.first)];
        const int b = pointToSubnode[static_cast<std::size_t>(edge.second)];
        if (a <= 0 || b <= 0 || a == b) {
            continue;
        }
        const QString beamName = QStringLiteral("%1 Beam %2").arg(options.name).arg(beamSerial++);
        const int id = model.addBeamElement(beamName,
                                            a,
                                            b,
                                            options.elasticModulus,
                                            options.area,
                                            options.inertiaY,
                                            options.inertiaZ,
                                            options.torsionConstant,
                                            options.density,
                                            options.poissonRatio,
                                            true);
        if (id > 0) {
            if (!options.sectionLibraryKind.trimmed().isEmpty()
                || !options.sectionName.trimmed().isEmpty()
                || !options.sectionParameters.isEmpty()) {
                model.setBeamElementSection(id,
                                            options.sectionLibraryKind,
                                            options.sectionName,
                                            options.sectionParameters);
            }
            result.beamElementIds.push_back(id);
            recordGroup(edge, id);
        }
    }
    TemplateMemberGroups beamGroups(QStringLiteral("beams"));
    for (int ring = 1; ring <= ringCount; ++ring) {
        beamGroups.add(QCoreApplication::translate("CGCS", "环向杆%1").arg(ring), hoopMembers[static_cast<std::size_t>(ring)]);
    }
    for (int ring = 1; ring <= ringCount; ++ring) {
        beamGroups.add(QCoreApplication::translate("CGCS", "径/斜杆%1").arg(ring), crossMembers[static_cast<std::size_t>(ring)]);
    }
    if (!ringed) {
        for (int band = 1; band <= bandCount; ++band) {
            beamGroups.add(QCoreApplication::translate("CGCS", "杆件%1").arg(band), bandMembers[static_cast<std::size_t>(band)]);
        }
    }
    QJsonArray groupSummary;
    beamGroups.apply(model, &groupSummary);

    if (options.includeSupports) {
        const std::vector<int> supportPointIndices = selectSupportPointIndices(shell, options.supportMode);
        for (int pointIndex : supportPointIndices) {
            if (pointIndex < 0 || pointIndex >= static_cast<int>(pointToSubnode.size())) {
                continue;
            }
            const int subnodeId = pointToSubnode[static_cast<std::size_t>(pointIndex)];
            if (subnodeId <= 0) {
                continue;
            }
            const int constraintId = model.addSupportConstraint(
                QStringLiteral("%1 Support %2").arg(options.name).arg(pointIndex + 1),
                subnodeId,
                {true, true, true},
                QVector3D(0.0f, 0.0f, 0.0f));
            if (constraintId > 0) {
                result.supportConstraintIds.push_back(constraintId);
            }
        }
    }

    result.ok = !result.subnodeIds.empty() && !result.beamElementIds.empty();
    result.message = result.ok
                         ? QStringLiteral("Spherical shell template created.")
                         : QStringLiteral("No valid spherical shell members were created.");
    result.data.insert(QStringLiteral("template"), QStringLiteral("spherical_lattice_shell"));
    result.data.insert(QStringLiteral("groups"), groupSummary);
    result.data.insert(QStringLiteral("type"), options.type);
    result.data.insert(QStringLiteral("name"), options.name);
    result.data.insert(QStringLiteral("span"), options.span);
    result.data.insert(QStringLiteral("rise"), options.rise);
    result.data.insert(QStringLiteral("radialDivisions"), options.radialDivisions);
    result.data.insert(QStringLiteral("circumferentialDivisions"), options.circumferentialDivisions);
    result.data.insert(QStringLiteral("frequency"), options.frequency);
    result.data.insert(QStringLiteral("nodeCount"), static_cast<int>(result.nodeIds.size()));
    result.data.insert(QStringLiteral("subnodeCount"), static_cast<int>(result.subnodeIds.size()));
    result.data.insert(QStringLiteral("beamElementCount"), static_cast<int>(result.beamElementIds.size()));
    result.data.insert(QStringLiteral("supportCount"), static_cast<int>(result.supportConstraintIds.size()));
    result.data.insert(QStringLiteral("sectionLibraryKind"), options.sectionLibraryKind);
    result.data.insert(QStringLiteral("sectionName"), options.sectionName);
    result.data.insert(QStringLiteral("sectionParameters"), options.sectionParameters);
    result.data.insert(QStringLiteral("createdNodeIds"), idsToJson(result.nodeIds));
    result.data.insert(QStringLiteral("createdSubnodeIds"), idsToJson(result.subnodeIds));
    result.data.insert(QStringLiteral("createdBeamElementIds"), idsToJson(result.beamElementIds));
    result.data.insert(QStringLiteral("createdSupportConstraintIds"), idsToJson(result.supportConstraintIds));
    return result;
}

} // namespace gt::templates
