#include <QCoreApplication>
#include "modelling/ShapeLibraryService.h"

#include <QStringList>
#include <algorithm>
#include <cmath>
#include <numbers>
#include <set>

namespace gt::modelling {

namespace {

constexpr double kPi = std::numbers::pi;

QVector3D vec(double x, double y, double z) {
    return QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
}

double signedVolume(const MeshSolid& solid) {
    double volume = 0.0;
    for (const auto& face : solid.faces) {
        const QVector3D& a = solid.vertices[static_cast<std::size_t>(face[0])];
        const QVector3D& b = solid.vertices[static_cast<std::size_t>(face[1])];
        const QVector3D& c = solid.vertices[static_cast<std::size_t>(face[2])];
        volume += static_cast<double>(QVector3D::dotProduct(a, QVector3D::crossProduct(b, c))) / 6.0;
    }
    return volume;
}

// 网格顶点全部作为子节点（与圆柱、球等基本形体一致），可另加中心类子节点。
void appendVertexAnchors(MeshSolid& solid, const std::vector<QString>& names) {
    for (std::size_t idx = 0; idx < solid.vertices.size(); ++idx) {
        solid.anchors.push_back({idx < names.size() ? names[idx] : QStringLiteral("P%1").arg(idx + 1),
                                 solid.vertices[idx],
                                 true});
    }
}

// 纬线环网格（椭球/半球/胶囊共用）：rings[k] 为第 k 个纬线环的顶点下标（同一经向分段数），
// 相邻环之间铺四边形；环序须自上而下。
void stitchRings(std::vector<std::array<int, 3>>& faces, const std::vector<int>& upper, const std::vector<int>& lower) {
    const std::size_t count = upper.size();
    for (std::size_t k = 0; k < count; ++k) {
        const std::size_t next = (k + 1) % count;
        faces.push_back({upper[k], lower[k], upper[next]});
        faces.push_back({lower[k], lower[next], upper[next]});
    }
}

void capRing(std::vector<std::array<int, 3>>& faces, int pole, const std::vector<int>& ring, bool top) {
    const std::size_t count = ring.size();
    for (std::size_t k = 0; k < count; ++k) {
        const std::size_t next = (k + 1) % count;
        if (top) {
            faces.push_back({pole, ring[k], ring[next]});
        } else {
            faces.push_back({pole, ring[next], ring[k]});
        }
    }
}

std::vector<int> addRing(MeshSolid& solid,
                         const QVector3D& center,
                         double radiusX,
                         double radiusY,
                         double z,
                         int segments,
                         std::vector<QString>* names,
                         const QString& namePrefix) {
    std::vector<int> ring;
    ring.reserve(static_cast<std::size_t>(segments));
    for (int k = 0; k < segments; ++k) {
        const double theta = 2.0 * kPi * static_cast<double>(k) / static_cast<double>(segments);
        ring.push_back(static_cast<int>(solid.vertices.size()));
        solid.vertices.push_back(center + vec(radiusX * std::cos(theta), radiusY * std::sin(theta), z));
        if (names != nullptr) {
            names->push_back(QStringLiteral("%1%2").arg(namePrefix).arg(k + 1));
        }
    }
    return ring;
}

int nearestPolyhedronFaceCount(int faceCount) {
    static const int kValid[] = {4, 6, 8, 12, 20};
    int best = kValid[0];
    for (int value : kValid) {
        if (std::abs(value - faceCount) < std::abs(best - faceCount)) {
            best = value;
        }
    }
    return best;
}

// 凸多面体（顶点均在外接球上）：枚举支撑平面得到各面，面内顶点按角度排序后扇形三角化。
void buildConvexHullFaces(MeshSolid& solid) {
    const std::size_t count = solid.vertices.size();
    double scale = 0.0;
    for (const QVector3D& vertex : solid.vertices) {
        scale = std::max(scale, static_cast<double>(vertex.length()));
    }
    const double tol = std::max(1.0e-9, scale * 1.0e-6);
    std::set<std::vector<int>> seen;
    for (std::size_t i = 0; i < count; ++i) {
        for (std::size_t j = i + 1; j < count; ++j) {
            for (std::size_t k = j + 1; k < count; ++k) {
                const QVector3D& a = solid.vertices[i];
                QVector3D normal = QVector3D::crossProduct(solid.vertices[j] - a, solid.vertices[k] - a);
                if (normal.length() <= static_cast<float>(tol * scale)) {
                    continue;
                }
                normal.normalize();
                const double offset = static_cast<double>(QVector3D::dotProduct(normal, a));
                bool positive = false;
                bool negative = false;
                std::vector<int> onPlane;
                for (std::size_t m = 0; m < count; ++m) {
                    const double distance = static_cast<double>(QVector3D::dotProduct(normal, solid.vertices[m])) - offset;
                    if (distance > tol) {
                        positive = true;
                    } else if (distance < -tol) {
                        negative = true;
                    } else {
                        onPlane.push_back(static_cast<int>(m));
                    }
                }
                if (positive && negative) {
                    continue;
                }
                if (!seen.insert(onPlane).second) {
                    continue;
                }
                if (positive) {
                    normal = -normal; // 指向外侧（其余顶点在反侧）
                }
                QVector3D centroid(0.0f, 0.0f, 0.0f);
                for (int index : onPlane) {
                    centroid += solid.vertices[static_cast<std::size_t>(index)];
                }
                centroid /= static_cast<float>(onPlane.size());
                const QVector3D u = (solid.vertices[static_cast<std::size_t>(onPlane.front())] - centroid).normalized();
                const QVector3D v = QVector3D::crossProduct(normal, u);
                std::vector<std::pair<double, int>> ordered;
                for (int index : onPlane) {
                    const QVector3D d = solid.vertices[static_cast<std::size_t>(index)] - centroid;
                    ordered.emplace_back(std::atan2(static_cast<double>(QVector3D::dotProduct(d, v)),
                                                    static_cast<double>(QVector3D::dotProduct(d, u))),
                                         index);
                }
                std::sort(ordered.begin(), ordered.end());
                for (std::size_t m = 1; m + 1 < ordered.size(); ++m) {
                    solid.faces.push_back({ordered[0].second, ordered[m].second, ordered[m + 1].second});
                }
            }
        }
    }
}

} // namespace

void orientFacesOutward(MeshSolid& solid) {
    if (signedVolume(solid) < 0.0) {
        for (auto& face : solid.faces) {
            std::swap(face[1], face[2]);
        }
    }
}

std::vector<gt::model::Subnode> anchorsAsSubnodes(const MeshSolid& solid) {
    std::vector<gt::model::Subnode> subnodes;
    subnodes.reserve(solid.anchors.size());
    for (const MeshSolidAnchor& anchor : solid.anchors) {
        gt::model::Subnode subnode;
        subnode.name = anchor.name;
        subnode.localCoord = anchor.point;
        subnode.preciseLocalCoord = gt::math::Vector3(static_cast<double>(anchor.point.x()),
                                                      static_cast<double>(anchor.point.y()),
                                                      static_cast<double>(anchor.point.z()));
        subnode.active = anchor.active;
        subnodes.push_back(subnode);
    }
    return subnodes;
}

MeshSolid buildTorus(const QVector3D& center,
                     double majorRadius,
                     double minorRadius,
                     int majorSegments,
                     int minorSegments) {
    MeshSolid solid;
    solid.kind = QStringLiteral("Torus");
    const int m = std::max(3, majorSegments);
    const int n = std::max(3, minorSegments);
    const double r = std::max(minorRadius, 1.0e-9);
    const double big = std::max(majorRadius, r * 1.0001);
    std::vector<QString> names;
    for (int i = 0; i < m; ++i) {
        const double theta = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(m);
        for (int j = 0; j < n; ++j) {
            const double phi = 2.0 * kPi * static_cast<double>(j) / static_cast<double>(n);
            const double radial = big + r * std::cos(phi);
            solid.vertices.push_back(center + vec(radial * std::cos(theta), radial * std::sin(theta), r * std::sin(phi)));
            names.push_back(QStringLiteral("P%1-%2").arg(i + 1).arg(j + 1));
        }
    }
    const auto index = [n, m](int i, int j) { return ((i + m) % m) * n + ((j + n) % n); };
    for (int i = 0; i < m; ++i) {
        for (int j = 0; j < n; ++j) {
            const int a = index(i, j);
            const int b = index(i + 1, j);
            const int c = index(i + 1, j + 1);
            const int d = index(i, j + 1);
            solid.faces.push_back({a, b, c});
            solid.faces.push_back({a, c, d});
        }
    }
    orientFacesOutward(solid);
    solid.anchors.push_back({QStringLiteral("C"), center, true});
    appendVertexAnchors(solid, names);
    return solid;
}

MeshSolid buildTube(const QVector3D& baseCenter,
                    double outerRadius,
                    double innerRadius,
                    double height,
                    int segments) {
    MeshSolid solid;
    solid.kind = QStringLiteral("Tube");
    const int n = std::max(3, segments);
    const double ro = std::max(outerRadius, 1.0e-9);
    const double ri = innerRadius > 1.0e-9 && innerRadius < ro ? innerRadius : 0.0;
    const double h = std::abs(height) > 1.0e-12 ? height : 1.0e-9;
    std::vector<QString> names;
    const std::vector<int> bottomOuter = addRing(solid, baseCenter, ro, ro, 0.0, n, &names, QStringLiteral("BO"));
    const std::vector<int> topOuter = addRing(solid, baseCenter, ro, ro, h, n, &names, QStringLiteral("TO"));
    const QVector3D topCenter = baseCenter + vec(0.0, 0.0, h);
    for (int k = 0; k < n; ++k) {
        const int k1 = (k + 1) % n;
        solid.faces.push_back({bottomOuter[k], bottomOuter[k1], topOuter[k1]});
        solid.faces.push_back({bottomOuter[k], topOuter[k1], topOuter[k]});
    }
    if (ri > 0.0) {
        const std::vector<int> bottomInner = addRing(solid, baseCenter, ri, ri, 0.0, n, &names, QStringLiteral("BI"));
        const std::vector<int> topInner = addRing(solid, baseCenter, ri, ri, h, n, &names, QStringLiteral("TI"));
        for (int k = 0; k < n; ++k) {
            const int k1 = (k + 1) % n;
            solid.faces.push_back({bottomInner[k], topInner[k1], bottomInner[k1]});
            solid.faces.push_back({bottomInner[k], topInner[k], topInner[k1]});
            solid.faces.push_back({bottomOuter[k], bottomInner[k], bottomOuter[k1]});
            solid.faces.push_back({bottomInner[k], bottomInner[k1], bottomOuter[k1]});
            solid.faces.push_back({topOuter[k], topOuter[k1], topInner[k]});
            solid.faces.push_back({topInner[k], topOuter[k1], topInner[k1]});
        }
        orientFacesOutward(solid);
        solid.anchors.push_back({QStringLiteral("B"), baseCenter, true});
        solid.anchors.push_back({QStringLiteral("T"), topCenter, true});
        appendVertexAnchors(solid, names);
        return solid;
    }
    const int bottom = static_cast<int>(solid.vertices.size());
    solid.vertices.push_back(baseCenter);
    names.push_back(QStringLiteral("B"));
    const int top = static_cast<int>(solid.vertices.size());
    solid.vertices.push_back(topCenter);
    names.push_back(QStringLiteral("T"));
    capRing(solid.faces, bottom, bottomOuter, false);
    capRing(solid.faces, top, topOuter, true);
    orientFacesOutward(solid);
    appendVertexAnchors(solid, names);
    return solid;
}

MeshSolid buildWedge(const QVector3D& baseCenter, double length, double width, double height) {
    MeshSolid solid;
    solid.kind = QStringLiteral("Wedge");
    const double hx = 0.5 * std::max(length, 1.0e-9);
    const double hy = 0.5 * std::max(width, 1.0e-9);
    const double h = std::max(height, 1.0e-9);
    solid.vertices = {baseCenter + vec(-hx, -hy, 0.0), baseCenter + vec(hx, -hy, 0.0),
                      baseCenter + vec(hx, hy, 0.0),   baseCenter + vec(-hx, hy, 0.0),
                      baseCenter + vec(-hx, -hy, h),   baseCenter + vec(-hx, hy, h)};
    solid.faces = {{0, 3, 2}, {0, 2, 1},   // 底面
                   {0, 4, 5}, {0, 5, 3},   // -X 竖直面
                   {1, 2, 5}, {1, 5, 4},   // 斜面
                   {0, 1, 4}, {3, 5, 2}};  // 两侧三角面
    orientFacesOutward(solid);
    appendVertexAnchors(solid, {});
    for (std::size_t idx = 0; idx < solid.anchors.size(); ++idx) {
        solid.anchors[idx].name = QStringLiteral("S%1").arg(idx + 1);
    }
    return solid;
}

MeshSolid buildEllipsoid(const QVector3D& center,
                         double semiAxisX,
                         double semiAxisY,
                         double semiAxisZ,
                         int latitudeSegments,
                         int longitudeSegments) {
    MeshSolid solid;
    solid.kind = QStringLiteral("Ellipsoid");
    const int lat = std::max(2, latitudeSegments);
    const int lon = std::max(3, longitudeSegments);
    const double a = std::max(semiAxisX, 1.0e-9);
    const double b = std::max(semiAxisY, 1.0e-9);
    const double c = std::max(semiAxisZ, 1.0e-9);
    std::vector<QString> names;
    const int north = 0;
    solid.vertices.push_back(center + vec(0.0, 0.0, c));
    names.push_back(QStringLiteral("North"));
    const int south = 1;
    solid.vertices.push_back(center + vec(0.0, 0.0, -c));
    names.push_back(QStringLiteral("South"));
    std::vector<std::vector<int>> rings;
    for (int i = 1; i < lat; ++i) {
        const double phi = kPi * static_cast<double>(i) / static_cast<double>(lat);
        rings.push_back(addRing(solid, center, a * std::sin(phi), b * std::sin(phi), c * std::cos(phi), lon, &names,
                                QStringLiteral("L%1-").arg(i)));
    }
    capRing(solid.faces, north, rings.front(), true);
    for (std::size_t k = 0; k + 1 < rings.size(); ++k) {
        stitchRings(solid.faces, rings[k], rings[k + 1]);
    }
    capRing(solid.faces, south, rings.back(), false);
    orientFacesOutward(solid);
    solid.anchors.push_back({QStringLiteral("C"), center, true});
    appendVertexAnchors(solid, names);
    return solid;
}

MeshSolid buildHemisphere(const QVector3D& baseCenter, double radius, int latitudeSegments, int longitudeSegments) {
    MeshSolid solid;
    solid.kind = QStringLiteral("Hemisphere");
    const int lat = std::max(1, latitudeSegments);
    const int lon = std::max(3, longitudeSegments);
    const double r = std::max(radius, 1.0e-9);
    std::vector<QString> names;
    const int apex = 0;
    solid.vertices.push_back(baseCenter + vec(0.0, 0.0, r));
    names.push_back(QStringLiteral("Apex"));
    const int base = 1;
    solid.vertices.push_back(baseCenter);
    names.push_back(QStringLiteral("B"));
    std::vector<std::vector<int>> rings;
    for (int i = 1; i <= lat; ++i) {
        const double phi = 0.5 * kPi * static_cast<double>(i) / static_cast<double>(lat);
        rings.push_back(addRing(solid, baseCenter, r * std::sin(phi), r * std::sin(phi), r * std::cos(phi), lon, &names,
                                i == lat ? QStringLiteral("R") : QStringLiteral("L%1-").arg(i)));
    }
    capRing(solid.faces, apex, rings.front(), true);
    for (std::size_t k = 0; k + 1 < rings.size(); ++k) {
        stitchRings(solid.faces, rings[k], rings[k + 1]);
    }
    capRing(solid.faces, base, rings.back(), false);
    orientFacesOutward(solid);
    appendVertexAnchors(solid, names);
    return solid;
}

MeshSolid buildCapsule(const QVector3D& bottomPole,
                       double radius,
                       double cylinderLength,
                       int hemisphereSegments,
                       int longitudeSegments) {
    MeshSolid solid;
    solid.kind = QStringLiteral("Capsule");
    const int lat = std::max(1, hemisphereSegments);
    const int lon = std::max(3, longitudeSegments);
    const double r = std::max(radius, 1.0e-9);
    const double length = std::max(cylinderLength, 0.0);
    const QVector3D lowerCenter = bottomPole + vec(0.0, 0.0, r);
    const QVector3D upperCenter = lowerCenter + vec(0.0, 0.0, length);
    std::vector<QString> names;
    const int top = 0;
    solid.vertices.push_back(upperCenter + vec(0.0, 0.0, r));
    names.push_back(QStringLiteral("Top"));
    const int bottom = 1;
    solid.vertices.push_back(bottomPole);
    names.push_back(QStringLiteral("Bottom"));
    std::vector<std::vector<int>> rings;
    for (int i = 1; i <= lat; ++i) {
        const double phi = 0.5 * kPi * static_cast<double>(i) / static_cast<double>(lat);
        rings.push_back(addRing(solid, upperCenter, r * std::sin(phi), r * std::sin(phi), r * std::cos(phi), lon, &names,
                                QStringLiteral("U%1-").arg(i)));
    }
    // 圆柱段长度为 0 时上下赤道环重合，只保留一个。
    const int lowerStart = length > 1.0e-9 ? lat : lat - 1;
    for (int i = lowerStart; i >= 1; --i) {
        const double phi = 0.5 * kPi * static_cast<double>(i) / static_cast<double>(lat);
        rings.push_back(addRing(solid, lowerCenter, r * std::sin(phi), r * std::sin(phi), -r * std::cos(phi), lon, &names,
                                QStringLiteral("D%1-").arg(i)));
    }
    capRing(solid.faces, top, rings.front(), true);
    for (std::size_t k = 0; k + 1 < rings.size(); ++k) {
        stitchRings(solid.faces, rings[k], rings[k + 1]);
    }
    capRing(solid.faces, bottom, rings.back(), false);
    orientFacesOutward(solid);
    appendVertexAnchors(solid, names);
    return solid;
}

MeshSolid buildRegularPolyhedron(const QVector3D& center, int faceCount, double circumradius) {
    MeshSolid solid;
    solid.kind = QStringLiteral("Polyhedron");
    const int faces = nearestPolyhedronFaceCount(faceCount);
    const double phi = (1.0 + std::sqrt(5.0)) / 2.0;
    std::vector<QVector3D> unit;
    switch (faces) {
    case 4:
        unit = {vec(1, 1, 1), vec(1, -1, -1), vec(-1, 1, -1), vec(-1, -1, 1)};
        break;
    case 6:
        for (int sx : {-1, 1}) {
            for (int sy : {-1, 1}) {
                for (int sz : {-1, 1}) {
                    unit.push_back(vec(sx, sy, sz));
                }
            }
        }
        break;
    case 8:
        unit = {vec(1, 0, 0), vec(-1, 0, 0), vec(0, 1, 0), vec(0, -1, 0), vec(0, 0, 1), vec(0, 0, -1)};
        break;
    case 12:
        for (int sx : {-1, 1}) {
            for (int sy : {-1, 1}) {
                for (int sz : {-1, 1}) {
                    unit.push_back(vec(sx, sy, sz));
                }
            }
        }
        for (int s1 : {-1, 1}) {
            for (int s2 : {-1, 1}) {
                unit.push_back(vec(0.0, s1 / phi, s2 * phi));
                unit.push_back(vec(s1 / phi, s2 * phi, 0.0));
                unit.push_back(vec(s1 * phi, 0.0, s2 / phi));
            }
        }
        break;
    default:
        for (int s1 : {-1, 1}) {
            for (int s2 : {-1, 1}) {
                unit.push_back(vec(0.0, s1, s2 * phi));
                unit.push_back(vec(s1, s2 * phi, 0.0));
                unit.push_back(vec(s1 * phi, 0.0, s2));
            }
        }
        break;
    }
    const double r = std::max(circumradius, 1.0e-9);
    for (const QVector3D& direction : unit) {
        solid.vertices.push_back(direction.normalized() * static_cast<float>(r));
    }
    buildConvexHullFaces(solid);
    for (QVector3D& vertex : solid.vertices) {
        vertex += center;
    }
    orientFacesOutward(solid);
    solid.anchors.push_back({QStringLiteral("C"), center, true});
    std::vector<QString> names;
    for (std::size_t idx = 0; idx < solid.vertices.size(); ++idx) {
        names.push_back(QStringLiteral("V%1").arg(idx + 1));
    }
    appendVertexAnchors(solid, names);
    return solid;
}

bool isLibraryShapeKey(const QString& typeKey) {
    static const QStringList keys = {QStringLiteral("torus"),     QStringLiteral("tube"),
                                     QStringLiteral("wedge"),     QStringLiteral("ellipsoid"),
                                     QStringLiteral("hemisphere"), QStringLiteral("capsule"),
                                     QStringLiteral("polyhedron")};
    return keys.contains(typeKey);
}

bool buildLibraryShape(const QString& typeKey,
                       const std::vector<double>& parameters,
                       const QVector3D& anchor,
                       MeshSolid* solidOut,
                       QString* errorMessage) {
    if (solidOut == nullptr) {
        return false;
    }
    const auto param = [&parameters](std::size_t index, double fallback) {
        return index < parameters.size() && std::isfinite(parameters[index]) ? parameters[index] : fallback;
    };
    const auto count = [&param](std::size_t index, double fallback) {
        return static_cast<int>(std::lround(param(index, fallback)));
    };
    const auto fail = [errorMessage](const QString& message) {
        if (errorMessage != nullptr) {
            *errorMessage = message;
        }
        return false;
    };
    if (typeKey == QStringLiteral("torus")) {
        const double major = param(3, 3.0);
        const double minor = param(4, 0.5);
        if (!(minor > 0.0) || !(major > minor)) {
            return fail(QStringLiteral("圆环体要求 0 < 管半径 < 主半径。"));
        }
        *solidOut = buildTorus(anchor, major, minor, count(5, 24.0), count(6, 8.0));
    } else if (typeKey == QStringLiteral("tube")) {
        const double outer = param(3, 1.0);
        const double inner = param(4, 0.8);
        if (!(outer > 0.0) || inner < 0.0 || !(inner < outer) || !(param(5, 3.0) > 0.0)) {
            return fail(QStringLiteral("圆管要求 0 ≤ 内半径 < 外半径，且高度大于 0。"));
        }
        *solidOut = buildTube(anchor, outer, inner, param(5, 3.0), count(6, 16.0));
    } else if (typeKey == QStringLiteral("wedge")) {
        if (!(param(3, 2.0) > 0.0) || !(param(4, 1.5) > 0.0) || !(param(5, 1.0) > 0.0)) {
            return fail(QStringLiteral("楔体的长、宽、高必须大于 0。"));
        }
        *solidOut = buildWedge(anchor, param(3, 2.0), param(4, 1.5), param(5, 1.0));
    } else if (typeKey == QStringLiteral("ellipsoid")) {
        if (!(param(3, 2.0) > 0.0) || !(param(4, 1.5) > 0.0) || !(param(5, 1.0) > 0.0)) {
            return fail(QStringLiteral("椭球的三个半轴必须大于 0。"));
        }
        *solidOut = buildEllipsoid(anchor, param(3, 2.0), param(4, 1.5), param(5, 1.0), count(6, 8.0), count(7, 16.0));
    } else if (typeKey == QStringLiteral("hemisphere")) {
        if (!(param(3, 2.0) > 0.0)) {
            return fail(QStringLiteral("半球半径必须大于 0。"));
        }
        *solidOut = buildHemisphere(anchor, param(3, 2.0), count(4, 4.0), count(5, 16.0));
    } else if (typeKey == QStringLiteral("capsule")) {
        if (!(param(3, 0.5) > 0.0) || param(4, 2.0) < 0.0) {
            return fail(QStringLiteral("胶囊体要求半径大于 0、圆柱段长度不小于 0。"));
        }
        *solidOut = buildCapsule(anchor, param(3, 0.5), param(4, 2.0), count(5, 4.0), count(6, 16.0));
    } else if (typeKey == QStringLiteral("polyhedron")) {
        if (!(param(4, 1.0) > 0.0)) {
            return fail(QStringLiteral("正多面体外接球半径必须大于 0。"));
        }
        *solidOut = buildRegularPolyhedron(anchor, count(3, 20.0), param(4, 1.0));
    } else {
        return fail(QCoreApplication::translate("CGCS", "未知的形状类型：%1").arg(typeKey));
    }
    return solidOut->isValid();
}

} // namespace gt::modelling
