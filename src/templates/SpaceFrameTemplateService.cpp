#include "templates/SpaceFrameTemplateService.h"

#include "templates/TemplateMemberGroups.h"

#include <QJsonArray>
#include <QVector3D>

#include <algorithm>
#include <cmath>

namespace gt::templates {
namespace {

constexpr double kMinPositive = 1.0e-9;

QJsonArray idsToJson(const std::vector<int>& ids) {
    QJsonArray array;
    for (int id : ids) {
        array.push_back(id);
    }
    return array;
}

QString normalizedKind(const QString& value) {
    const QString kind = value.trimmed().toLower();
    if (kind == QStringLiteral("cylinder") || kind == QStringLiteral("cylindrical")) {
        return QStringLiteral("cylindrical");
    }
    if (kind == QStringLiteral("sphere") || kind == QStringLiteral("spherical")) {
        return QStringLiteral("spherical");
    }
    return QStringLiteral("flat");
}

QString normalizedDenseGridLayer(const QString& value) {
    const QString layer = value.trimmed().toLower();
    if (layer == QStringLiteral("lower") ||
        layer == QStringLiteral("bottom") ||
        layer == QStringLiteral("lower_grid") ||
        layer == QStringLiteral("bottom_grid")) {
        return QStringLiteral("lower");
    }
    return QStringLiteral("upper");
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

double circularCylinderRadius(double span, double rise, double radius) {
    const double halfSpan = std::max(std::abs(span) * 0.5, kMinPositive);
    const double positiveRise = std::max(rise, 0.0);
    if (positiveRise > kMinPositive) {
        return std::max((halfSpan * halfSpan + positiveRise * positiveRise) / (2.0 * positiveRise),
                        halfSpan + kMinPositive);
    }
    return std::max(radius, halfSpan + kMinPositive);
}

double circularCylinderZ(double x, double span, double rise, double radius) {
    const double halfSpan = std::max(std::abs(span) * 0.5, kMinPositive);
    const double cylinderRadius = circularCylinderRadius(span, rise, radius);
    const double edgeBase = std::sqrt(std::max(0.0, cylinderRadius * cylinderRadius - halfSpan * halfSpan));
    const double clampedX = std::clamp(x, -halfSpan, halfSpan);
    const double arch = std::sqrt(std::max(0.0, cylinderRadius * cylinderRadius - clampedX * clampedX)) - edgeBase;
    return std::max(0.0, arch);
}

QVector3D circularCylinderPointByFraction(const SpaceFrameTemplateOptions& options,
                                          double gx,
                                          double y,
                                          double inwardOffset = 0.0) {
    const double halfSpan = std::max(std::abs(options.spanX) * 0.5, kMinPositive);
    const double cylinderRadius = circularCylinderRadius(options.spanX, options.rise, options.radius);
    const double layerRadius = std::max(cylinderRadius - std::max(0.0, inwardOffset), kMinPositive);
    const double thetaMax = std::asin(std::clamp(halfSpan / cylinderRadius, 0.0, 1.0));
    const double denominator = std::max(1, options.divisionsX);
    const double fraction = std::clamp(gx / denominator, 0.0, 1.0);
    const double theta = -thetaMax + 2.0 * thetaMax * fraction;
    const double edgeBase = cylinderRadius * std::cos(thetaMax);
    const double x = layerRadius * std::sin(theta);
    const double z = layerRadius * std::cos(theta) - edgeBase;
    return QVector3D(static_cast<float>(x),
                     static_cast<float>(y),
                     static_cast<float>(inwardOffset > 0.0 ? z : std::max(0.0, z)));
}

double sphericalCapRadius(double spanX, double spanY, double rise, double radius) {
    const double halfX = std::max(std::abs(spanX) * 0.5, kMinPositive);
    const double halfY = std::max(std::abs(spanY) * 0.5, kMinPositive);
    const double halfDiagonal = std::max(std::sqrt(halfX * halfX + halfY * halfY), kMinPositive);
    const double positiveRise = std::max(rise, 0.0);
    if (positiveRise > kMinPositive) {
        return std::max((halfDiagonal * halfDiagonal + positiveRise * positiveRise) / (2.0 * positiveRise),
                        halfDiagonal + kMinPositive);
    }
    return std::max(radius, halfDiagonal + kMinPositive);
}

double sphericalCapZ(double x, double y, double spanX, double spanY, double rise, double radius) {
    const double halfX = std::max(std::abs(spanX) * 0.5, kMinPositive);
    const double halfY = std::max(std::abs(spanY) * 0.5, kMinPositive);
    const double sphereRadius = sphericalCapRadius(spanX, spanY, rise, radius);
    const double cornerBase = std::sqrt(std::max(0.0, sphereRadius * sphereRadius - halfX * halfX - halfY * halfY));
    const double clampedX = std::clamp(x, -halfX, halfX);
    const double clampedY = std::clamp(y, -halfY, halfY);
    const double z = std::sqrt(std::max(0.0,
                                        sphereRadius * sphereRadius - clampedX * clampedX - clampedY * clampedY))
                     - cornerBase;
    return std::max(0.0, z);
}

QVector3D sphericalCapPointByFractions(const SpaceFrameTemplateOptions& options,
                                       double gx,
                                       double gy,
                                       double inwardOffset = 0.0) {
    const double halfX = std::max(std::abs(options.spanX) * 0.5, kMinPositive);
    const double halfY = std::max(std::abs(options.spanY) * 0.5, kMinPositive);
    const double sphereRadius = sphericalCapRadius(options.spanX, options.spanY, options.rise, options.radius);
    const double layerRadius = std::max(sphereRadius - std::max(0.0, inwardOffset), kMinPositive);
    const double thetaXMax = std::asin(std::clamp(halfX / sphereRadius, 0.0, 1.0));
    const double thetaYMax = std::asin(std::clamp(halfY / sphereRadius, 0.0, 1.0));
    const double fractionX = std::clamp(gx / std::max(1, options.divisionsX), 0.0, 1.0);
    const double fractionY = std::clamp(gy / std::max(1, options.divisionsY), 0.0, 1.0);
    const double thetaX = -thetaXMax + 2.0 * thetaXMax * fractionX;
    const double thetaY = -thetaYMax + 2.0 * thetaYMax * fractionY;
    const double unitX = std::sin(thetaX);
    const double unitY = std::sin(thetaY);
    const double unitZ = std::sqrt(std::max(0.0, 1.0 - unitX * unitX - unitY * unitY));
    const double cornerBase = std::sqrt(std::max(0.0, sphereRadius * sphereRadius - halfX * halfX - halfY * halfY));
    const double x = layerRadius * unitX;
    const double y = layerRadius * unitY;
    const double z = layerRadius * unitZ - cornerBase;
    return QVector3D(static_cast<float>(x),
                     static_cast<float>(y),
                     static_cast<float>(inwardOffset > 0.0 ? z : std::max(0.0, z)));
}

QVector3D surfacePoint(const SpaceFrameTemplateOptions& options, double x, double y) {
    if (options.kind == QStringLiteral("cylindrical")) {
        const double z = circularCylinderZ(x, options.spanX, options.rise, options.radius);
        return QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
    }

    if (options.kind == QStringLiteral("spherical")) {
        const double z = sphericalCapZ(x, y, options.spanX, options.spanY, options.rise, options.radius);
        return QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
    }

    return QVector3D(static_cast<float>(x), static_cast<float>(y), 0.0f);
}

QVector3D gridSurfacePoint(const SpaceFrameTemplateOptions& options, double gx, double gy) {
    const double y = -0.5 * options.spanY + options.spanY * gy / std::max(1, options.divisionsY);
    if (options.kind == QStringLiteral("cylindrical")) {
        return circularCylinderPointByFraction(options, gx, y);
    }
    if (options.kind == QStringLiteral("spherical")) {
        return sphericalCapPointByFractions(options, gx, gy);
    }
    const double x = -0.5 * options.spanX + options.spanX * gx / std::max(1, options.divisionsX);
    return surfacePoint(options, x, y);
}

QVector3D lowerLayerSurfacePoint(const SpaceFrameTemplateOptions& options, double gx, double gy) {
    const double y = -0.5 * options.spanY + options.spanY * gy / std::max(1, options.divisionsY);
    if (options.kind == QStringLiteral("cylindrical")) {
        return circularCylinderPointByFraction(options, gx, y, options.depth);
    }
    if (options.kind == QStringLiteral("spherical")) {
        return sphericalCapPointByFractions(options, gx, gy, options.depth);
    }
    QVector3D point = gridSurfacePoint(options, gx, gy);
    point.setZ(point.z() - static_cast<float>(options.depth));
    return point;
}

bool isSupportLocation(const SpaceFrameTemplateOptions& options, int ix, int iy) {
    const QString mode = options.supportMode.trimmed().toLower();
    const bool onXEdge = ix == 0 || ix == options.divisionsX;
    const bool onYEdge = iy == 0 || iy == options.divisionsY;
    if (mode == QStringLiteral("all") ||
        mode == QStringLiteral("edges") ||
        mode == QStringLiteral("four_edges")) {
        return onXEdge || onYEdge;
    }
    if (mode == QStringLiteral("none")) {
        return false;
    }
    return onXEdge && onYEdge;
}

} // namespace

SpaceFrameTemplateOptions spaceFrameTemplateOptionsFromJson(const QJsonObject& parameters) {
    SpaceFrameTemplateOptions options;
    options.kind = normalizedKind(parameters.value(QStringLiteral("kind")).toString(QStringLiteral("flat")));
    options.topology = QStringLiteral("upright_square_pyramid");
    options.denseGridLayer = normalizedDenseGridLayer(
        parameters.value(QStringLiteral("denseGridLayer"))
            .toString(parameters.value(QStringLiteral("denseLayer"))
                          .toString(parameters.value(QStringLiteral("gridLayer"))
                                        .toString(options.denseGridLayer))));
    options.name = parameters.value(QStringLiteral("name")).toString(QStringLiteral("Space Frame")).trimmed();
    if (options.name.isEmpty()) {
        options.name = QStringLiteral("Space Frame");
    }

    const double size = jsonDouble(parameters, QStringLiteral("size"), 0.0, {QStringLiteral("span")});
    options.spanX = jsonDouble(parameters, QStringLiteral("spanX"), size > 0.0 ? size : options.spanX, {QStringLiteral("length")});
    options.spanY = jsonDouble(parameters, QStringLiteral("spanY"), size > 0.0 ? size : options.spanY, {QStringLiteral("width")});
    const int divisions = jsonInt(parameters, QStringLiteral("divisions"), 0, {QStringLiteral("gridCount")});
    options.divisionsX = jsonInt(parameters, QStringLiteral("divisionsX"), divisions > 0 ? divisions : options.divisionsX, {QStringLiteral("nx"), QStringLiteral("gridX")});
    options.divisionsY = jsonInt(parameters, QStringLiteral("divisionsY"), divisions > 0 ? divisions : options.divisionsY, {QStringLiteral("ny"), QStringLiteral("gridY")});
    options.depth = jsonDouble(parameters, QStringLiteral("depth"), options.depth, {QStringLiteral("height")});
    options.rise = jsonDouble(parameters, QStringLiteral("rise"), options.rise, {QStringLiteral("sagitta"), QStringLiteral("archRise")});
    options.radius = jsonDouble(parameters, QStringLiteral("radius"), options.radius);
    options.doubleLayer = jsonBool(parameters, QStringLiteral("doubleLayer"), options.doubleLayer);
    options.includeDiagonals = jsonBool(parameters, QStringLiteral("includeDiagonals"), options.includeDiagonals, {QStringLiteral("diagonals")});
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

SpaceFrameTemplateResult createSpaceFrame(gt::model::GuiModel& model,
                                          const SpaceFrameTemplateOptions& inputOptions) {
    SpaceFrameTemplateOptions options = inputOptions;
    options.kind = normalizedKind(options.kind);
    options.topology = QStringLiteral("upright_square_pyramid");
    options.denseGridLayer = normalizedDenseGridLayer(options.denseGridLayer);
    options.spanX = std::max(options.spanX, kMinPositive);
    options.spanY = std::max(options.spanY, kMinPositive);
    options.divisionsX = std::clamp(options.divisionsX, 1, 200);
    options.divisionsY = std::clamp(options.divisionsY, 1, 200);
    options.depth = std::max(options.depth, 0.0);
    options.rise = std::max(options.rise, 0.0);
    options.area = std::max(options.area, kMinPositive);
    options.inertiaY = std::max(options.inertiaY, kMinPositive);
    options.inertiaZ = std::max(options.inertiaZ, kMinPositive);
    options.torsionConstant = std::max(options.torsionConstant, kMinPositive);

    SpaceFrameTemplateResult result;
    const int nx = options.divisionsX + 1;
    const int ny = options.divisionsY + 1;
    const int nodeCount = options.doubleLayer
                              ? nx * ny + options.divisionsX * options.divisionsY
                              : nx * ny;
    if (nodeCount <= 0 || nodeCount > 100000) {
        result.message = QStringLiteral("Template node count is out of supported range.");
        return result;
    }

    // 批量模式：否则每加一个节点/梁都会全量重算 ID、自重荷载和查找缓存，整体 O(n^2)。
    auto bulkMutation = model.beginBulkMutation();

    const bool upperDense = !options.doubleLayer || options.denseGridLayer == QStringLiteral("upper");
    std::vector<int> upperGridSubnodes(static_cast<std::size_t>(nx * ny), 0);
    std::vector<int> lowerGridSubnodes(static_cast<std::size_t>(nx * ny), 0);
    std::vector<int> upperCenterSubnodes(static_cast<std::size_t>(options.divisionsX * options.divisionsY), 0);
    std::vector<int> lowerCenterSubnodes(static_cast<std::size_t>(options.divisionsX * options.divisionsY), 0);
    auto gridIndex = [ny](int ix, int iy) {
        return ix * ny + iy;
    };
    auto cellIndex = [dy = options.divisionsY](int ix, int iy) {
        return ix * dy + iy;
    };

    auto addNode = [&](const QString& layerName, int ix, int iy, const QVector3D& point) {
        const QString nodeName = QStringLiteral("%1 %2 %3-%4").arg(options.name, layerName).arg(ix).arg(iy);
        const int nodeId = model.addSingleNode(nodeName, point, 0.0f);
        if (nodeId <= 0) {
            return 0;
        }
        result.nodeIds.push_back(nodeId);
        const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
        if (node == nullptr || node->subnodes.empty()) {
            return 0;
        }
        const int subnodeId = node->subnodes.front().id;
        result.subnodeIds.push_back(subnodeId);
        return subnodeId;
    };

    if (options.doubleLayer) {
        if (upperDense) {
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    const QVector3D upperPoint = gridSurfacePoint(options, ix, iy);
                    upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))] =
                        addNode(QStringLiteral("Upper"), ix, iy, upperPoint);
                }
            }
            for (int ix = 0; ix < options.divisionsX; ++ix) {
                for (int iy = 0; iy < options.divisionsY; ++iy) {
                    const QVector3D lowerPoint = lowerLayerSurfacePoint(options, ix + 0.5, iy + 0.5);
                    lowerCenterSubnodes[static_cast<std::size_t>(cellIndex(ix, iy))] =
                        addNode(QStringLiteral("Lower"), ix, iy, lowerPoint);
                }
            }
        } else {
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    const QVector3D lowerPoint = lowerLayerSurfacePoint(options, ix, iy);
                    lowerGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))] =
                        addNode(QStringLiteral("Lower"), ix, iy, lowerPoint);
                }
            }
            for (int ix = 0; ix < options.divisionsX; ++ix) {
                for (int iy = 0; iy < options.divisionsY; ++iy) {
                    const QVector3D upperPoint = gridSurfacePoint(options, ix + 0.5, iy + 0.5);
                    upperCenterSubnodes[static_cast<std::size_t>(cellIndex(ix, iy))] =
                        addNode(QStringLiteral("Upper"), ix, iy, upperPoint);
                }
            }
        }
    } else {
        for (int ix = 0; ix < nx; ++ix) {
            for (int iy = 0; iy < ny; ++iy) {
                const QVector3D point = gridSurfacePoint(options, ix, iy);
                upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))] =
                    addNode(QStringLiteral("Grid"), ix, iy, point);
            }
        }
    }

    int webMemberCount = 0;
    TemplateMemberGroups beamGroups(QStringLiteral("beams"));
    auto addBeam = [&](const QString& groupName, int a, int b, int serial) {
        if (a <= 0 || b <= 0 || a == b) {
            return 0;
        }
        const QString beamName = QStringLiteral("%1 %2 %3").arg(options.name, groupName).arg(serial);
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
            if (groupName == QStringLiteral("Web")) {
                ++webMemberCount;
            }
            beamGroups.add(groupName.startsWith(QStringLiteral("Upper"))   ? QStringLiteral("上弦")
                           : groupName.startsWith(QStringLiteral("Lower")) ? QStringLiteral("下弦")
                           : groupName.startsWith(QStringLiteral("Grid"))  ? QStringLiteral("网格杆")
                                                                           : QStringLiteral("腹杆"),
                           id);
        }
        return id;
    };

    int beamSerial = 1;
    if (options.doubleLayer) {
        if (upperDense) {
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    const int upper = upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))];
                    if (ix + 1 < nx) {
                        addBeam(QStringLiteral("Upper-X"),
                                upper,
                                upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix + 1, iy))],
                                beamSerial++);
                    }
                    if (iy + 1 < ny) {
                        addBeam(QStringLiteral("Upper-Y"),
                                upper,
                                upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy + 1))],
                                beamSerial++);
                    }
                }
            }

            for (int ix = 0; ix < options.divisionsX; ++ix) {
                for (int iy = 0; iy < options.divisionsY; ++iy) {
                    const int apex = lowerCenterSubnodes[static_cast<std::size_t>(cellIndex(ix, iy))];
                    if (ix + 1 < options.divisionsX) {
                        addBeam(QStringLiteral("Lower-X"),
                                apex,
                                lowerCenterSubnodes[static_cast<std::size_t>(cellIndex(ix + 1, iy))],
                                beamSerial++);
                    }
                    if (iy + 1 < options.divisionsY) {
                        addBeam(QStringLiteral("Lower-Y"),
                                apex,
                                lowerCenterSubnodes[static_cast<std::size_t>(cellIndex(ix, iy + 1))],
                                beamSerial++);
                    }
                    if (options.includeDiagonals) {
                        addBeam(QStringLiteral("Web"), apex, upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))], beamSerial++);
                        addBeam(QStringLiteral("Web"), apex, upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix + 1, iy))], beamSerial++);
                        addBeam(QStringLiteral("Web"), apex, upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy + 1))], beamSerial++);
                        addBeam(QStringLiteral("Web"), apex, upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix + 1, iy + 1))], beamSerial++);
                    }
                }
            }
        } else {
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    const int lower = lowerGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))];
                    if (ix + 1 < nx) {
                        addBeam(QStringLiteral("Lower-X"),
                                lower,
                                lowerGridSubnodes[static_cast<std::size_t>(gridIndex(ix + 1, iy))],
                                beamSerial++);
                    }
                    if (iy + 1 < ny) {
                        addBeam(QStringLiteral("Lower-Y"),
                                lower,
                                lowerGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy + 1))],
                                beamSerial++);
                    }
                }
            }

            for (int ix = 0; ix < options.divisionsX; ++ix) {
                for (int iy = 0; iy < options.divisionsY; ++iy) {
                    const int apex = upperCenterSubnodes[static_cast<std::size_t>(cellIndex(ix, iy))];
                    if (ix + 1 < options.divisionsX) {
                        addBeam(QStringLiteral("Upper-X"),
                                apex,
                                upperCenterSubnodes[static_cast<std::size_t>(cellIndex(ix + 1, iy))],
                                beamSerial++);
                    }
                    if (iy + 1 < options.divisionsY) {
                        addBeam(QStringLiteral("Upper-Y"),
                                apex,
                                upperCenterSubnodes[static_cast<std::size_t>(cellIndex(ix, iy + 1))],
                                beamSerial++);
                    }
                    if (options.includeDiagonals) {
                        addBeam(QStringLiteral("Web"), apex, lowerGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))], beamSerial++);
                        addBeam(QStringLiteral("Web"), apex, lowerGridSubnodes[static_cast<std::size_t>(gridIndex(ix + 1, iy))], beamSerial++);
                        addBeam(QStringLiteral("Web"), apex, lowerGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy + 1))], beamSerial++);
                        addBeam(QStringLiteral("Web"), apex, lowerGridSubnodes[static_cast<std::size_t>(gridIndex(ix + 1, iy + 1))], beamSerial++);
                    }
                }
            }
        }
    } else {
        for (int ix = 0; ix < nx; ++ix) {
            for (int iy = 0; iy < ny; ++iy) {
                const int grid = upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))];
                if (ix + 1 < nx) {
                    addBeam(QStringLiteral("Grid-X"),
                            grid,
                            upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix + 1, iy))],
                            beamSerial++);
                }
                if (iy + 1 < ny) {
                    addBeam(QStringLiteral("Grid-Y"),
                            grid,
                            upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy + 1))],
                            beamSerial++);
                }
            }
        }
    }

    if (options.includeSupports) {
        for (int ix = 0; ix < nx; ++ix) {
            for (int iy = 0; iy < ny; ++iy) {
                if (!isSupportLocation(options, ix, iy)) {
                    continue;
                }
                const int subnodeId = options.doubleLayer
                                          ? (upperDense
                                                 ? upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))]
                                                 : lowerGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))])
                                          : upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))];
                const int constraintId = model.addSupportConstraint(
                    QStringLiteral("%1 Support %2-%3").arg(options.name).arg(ix).arg(iy),
                    subnodeId,
                    {true, true, true},
                    QVector3D(0.0f, 0.0f, 0.0f));
                if (constraintId > 0) {
                    result.supportConstraintIds.push_back(constraintId);
                }
            }
        }
    }

    QJsonArray groupSummary;
    beamGroups.apply(model, &groupSummary);
    result.ok = !result.subnodeIds.empty() && !result.beamElementIds.empty();
    result.message = result.ok
                         ? QStringLiteral("Space frame template created.")
                         : QStringLiteral("No valid space frame members were created.");
    result.data.insert(QStringLiteral("groups"), groupSummary);
    result.data.insert(QStringLiteral("template"), QStringLiteral("space_frame"));
    result.data.insert(QStringLiteral("kind"), options.kind);
    result.data.insert(QStringLiteral("topology"), options.topology);
    result.data.insert(QStringLiteral("denseGridLayer"), options.denseGridLayer);
    result.data.insert(QStringLiteral("name"), options.name);
    result.data.insert(QStringLiteral("spanX"), options.spanX);
    result.data.insert(QStringLiteral("spanY"), options.spanY);
    result.data.insert(QStringLiteral("rise"), options.rise);
    result.data.insert(QStringLiteral("radius"), options.radius);
    result.data.insert(QStringLiteral("depth"), options.depth);
    result.data.insert(QStringLiteral("layerOffsetMode"),
                       options.kind == QStringLiteral("cylindrical")
                           ? QStringLiteral("concentric_cylinder")
                           : (options.kind == QStringLiteral("spherical")
                                  ? QStringLiteral("concentric_sphere")
                                  : QStringLiteral("vertical")));
    result.data.insert(QStringLiteral("divisionsX"), options.divisionsX);
    result.data.insert(QStringLiteral("divisionsY"), options.divisionsY);
    result.data.insert(QStringLiteral("doubleLayer"), options.doubleLayer);
    result.data.insert(QStringLiteral("includeDiagonals"), options.includeDiagonals);
    result.data.insert(QStringLiteral("sectionLibraryKind"), options.sectionLibraryKind);
    result.data.insert(QStringLiteral("sectionName"), options.sectionName);
    result.data.insert(QStringLiteral("sectionParameters"), options.sectionParameters);
    result.data.insert(QStringLiteral("webMemberCount"), webMemberCount);
    result.data.insert(QStringLiteral("nodeCount"), static_cast<int>(result.nodeIds.size()));
    result.data.insert(QStringLiteral("subnodeCount"), static_cast<int>(result.subnodeIds.size()));
    result.data.insert(QStringLiteral("beamElementCount"), static_cast<int>(result.beamElementIds.size()));
    result.data.insert(QStringLiteral("supportCount"), static_cast<int>(result.supportConstraintIds.size()));
    result.data.insert(QStringLiteral("createdNodeIds"), idsToJson(result.nodeIds));
    result.data.insert(QStringLiteral("createdSubnodeIds"), idsToJson(result.subnodeIds));
    result.data.insert(QStringLiteral("createdBeamElementIds"), idsToJson(result.beamElementIds));
    result.data.insert(QStringLiteral("createdSupportConstraintIds"), idsToJson(result.supportConstraintIds));
    return result;
}

} // namespace gt::templates
