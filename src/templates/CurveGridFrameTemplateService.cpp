#include "templates/CurveGridFrameTemplateService.h"

#include "templates/TemplateMemberGroups.h"

#include <QJsonArray>

#include <algorithm>
#include <cmath>
#include <limits>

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

double positiveOr(double value, double fallback) {
    return value > 0.0 && std::isfinite(value) ? value : fallback;
}

QVector3D vectorFromJsonArray(const QJsonArray& array, const QVector3D& fallback) {
    if (array.size() < 3) {
        return fallback;
    }
    const double x = array.at(0).toDouble(std::numeric_limits<double>::quiet_NaN());
    const double y = array.at(1).toDouble(std::numeric_limits<double>::quiet_NaN());
    const double z = array.at(2).toDouble(std::numeric_limits<double>::quiet_NaN());
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        return fallback;
    }
    return QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
}

std::vector<QVector3D> curvePointsFromJson(const QJsonValue& value) {
    std::vector<QVector3D> points;
    const QJsonArray array = value.toArray();
    points.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& item : array) {
        QVector3D point;
        bool valid = false;
        if (item.isArray()) {
            const QJsonArray coords = item.toArray();
            if (coords.size() >= 3) {
                const double x = coords.at(0).toDouble(std::numeric_limits<double>::quiet_NaN());
                const double y = coords.at(1).toDouble(std::numeric_limits<double>::quiet_NaN());
                const double z = coords.at(2).toDouble(std::numeric_limits<double>::quiet_NaN());
                if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
                    point = QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
                    valid = true;
                }
            }
        } else if (item.isObject()) {
            const QJsonObject object = item.toObject();
            const double x = object.value(QStringLiteral("x")).toDouble(std::numeric_limits<double>::quiet_NaN());
            const double y = object.value(QStringLiteral("y")).toDouble(std::numeric_limits<double>::quiet_NaN());
            const double z = object.value(QStringLiteral("z")).toDouble(std::numeric_limits<double>::quiet_NaN());
            if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
                point = QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
                valid = true;
            }
        }
        if (valid && std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z())) {
            if (points.empty() || (point - points.back()).length() > static_cast<float>(kMinPositive)) {
                points.push_back(point);
            }
        }
    }
    return points;
}

bool isSupportLocation(const CurveGridFrameTemplateOptions& options, int ix, int iy, int nx, int ny) {
    const QString mode = options.supportMode.trimmed().toLower();
    if (mode == QStringLiteral("none")) {
        return false;
    }
    const bool onCurveEnd = ix == 0 || ix == nx - 1;
    const bool onWidthEdge = iy == 0 || iy == ny - 1;
    if (mode == QStringLiteral("corners") || mode == QStringLiteral("corner")) {
        return onCurveEnd && onWidthEdge;
    }
    if (mode == QStringLiteral("edges") || mode == QStringLiteral("boundary") || mode == QStringLiteral("all_edges")) {
        return onCurveEnd || onWidthEdge;
    }
    if (mode == QStringLiteral("width_edges") || mode == QStringLiteral("width")) {
        return onWidthEdge;
    }
    return onCurveEnd;
}

double polylineLength(const std::vector<QVector3D>& points) {
    double length = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        length += static_cast<double>((points[i] - points[i - 1]).length());
    }
    return length;
}

std::vector<QVector3D> resamplePolylineByArcLength(const std::vector<QVector3D>& points, int divisions) {
    std::vector<QVector3D> sampled;
    if (points.size() < 2 || divisions < 1) {
        return sampled;
    }

    std::vector<double> cumulative(points.size(), 0.0);
    for (std::size_t i = 1; i < points.size(); ++i) {
        cumulative[i] = cumulative[i - 1] + static_cast<double>((points[i] - points[i - 1]).length());
    }
    const double totalLength = cumulative.back();
    if (totalLength <= kMinPositive) {
        return sampled;
    }

    sampled.reserve(static_cast<std::size_t>(divisions + 1));
    std::size_t segment = 1;
    for (int i = 0; i <= divisions; ++i) {
        const double target = totalLength * static_cast<double>(i) / static_cast<double>(divisions);
        while (segment + 1 < cumulative.size() && cumulative[segment] < target) {
            ++segment;
        }
        const double startLength = cumulative[segment - 1];
        const double endLength = cumulative[segment];
        const double denom = std::max(endLength - startLength, kMinPositive);
        const double localT = std::clamp((target - startLength) / denom, 0.0, 1.0);
        sampled.push_back(points[segment - 1] * static_cast<float>(1.0 - localT)
                          + points[segment] * static_cast<float>(localT));
    }
    return sampled;
}

} // namespace

CurveGridFrameTemplateOptions curveGridFrameTemplateOptionsFromJson(const QJsonObject& parameters) {
    CurveGridFrameTemplateOptions options;
    options.name = parameters.value(QStringLiteral("name")).toString(options.name).trimmed();
    if (options.name.isEmpty()) {
        options.name = QStringLiteral("Curve Grid Frame");
    }
    options.curvePoints = curvePointsFromJson(parameters.value(QStringLiteral("curvePoints")));
    if (options.curvePoints.empty()) {
        options.curvePoints = curvePointsFromJson(parameters.value(QStringLiteral("points")));
    }
    if (options.curvePoints.empty()) {
        options.curvePoints = curvePointsFromJson(parameters.value(QStringLiteral("polyline")));
    }

    options.width = jsonDouble(parameters, QStringLiteral("width"), options.width, {QStringLiteral("spanY")});
    options.widthDivisions = jsonInt(parameters, QStringLiteral("widthDivisions"), options.widthDivisions, {QStringLiteral("divisionsY"), QStringLiteral("ny")});
    options.curveDivisions = jsonInt(parameters, QStringLiteral("curveDivisions"), options.curveDivisions, {QStringLiteral("divisionsX"), QStringLiteral("nx")});
    options.targetCurveGridLength = jsonDouble(parameters, QStringLiteral("targetCurveGridLength"), options.targetCurveGridLength, {QStringLiteral("targetGridLength"), QStringLiteral("gridLength")});
    options.depth = jsonDouble(parameters, QStringLiteral("depth"), options.depth, {QStringLiteral("height")});
    options.widthDirection = vectorFromJsonArray(parameters.value(QStringLiteral("widthDirection")).toArray(), options.widthDirection);
    options.layerOffsetDirection = vectorFromJsonArray(parameters.value(QStringLiteral("layerOffsetDirection")).toArray(), options.layerOffsetDirection);
    options.centerWidth = jsonBool(parameters, QStringLiteral("centerWidth"), options.centerWidth, {QStringLiteral("centered")});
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

CurveGridFrameTemplateResult createCurveGridFrame(gt::model::GuiModel& model,
                                                  const CurveGridFrameTemplateOptions& inputOptions) {
    CurveGridFrameTemplateOptions options = inputOptions;
    CurveGridFrameTemplateResult result;
    if (options.curvePoints.size() < 2) {
        result.message = QStringLiteral("At least two curvePoints are required.");
        return result;
    }

    options.width = std::max(options.width, kMinPositive);
    options.widthDivisions = std::clamp(options.widthDivisions, 1, 300);
    options.curveDivisions = std::clamp(options.curveDivisions, 0, 500);
    options.targetCurveGridLength = std::max(0.0, options.targetCurveGridLength);
    options.depth = std::max(options.depth, kMinPositive);
    options.elasticModulus = positiveOr(options.elasticModulus, 2.06e11);
    options.area = positiveOr(options.area, 1.0e-4);
    options.inertiaY = positiveOr(options.inertiaY, 1.0e-8);
    options.inertiaZ = positiveOr(options.inertiaZ, 1.0e-8);
    options.torsionConstant = positiveOr(options.torsionConstant, 1.0e-8);
    options.density = std::max(0.0, options.density);

    const double totalLength = polylineLength(options.curvePoints);
    if (totalLength <= kMinPositive) {
        result.message = QStringLiteral("Curve length is too small.");
        return result;
    }
    if (options.curveDivisions <= 0) {
        if (options.targetCurveGridLength > kMinPositive) {
            options.curveDivisions = std::clamp(static_cast<int>(std::round(totalLength / options.targetCurveGridLength)), 1, 500);
        } else {
            options.curveDivisions = std::clamp(static_cast<int>(options.curvePoints.size()) - 1, 1, 500);
        }
    }

    const std::vector<QVector3D> curve = resamplePolylineByArcLength(options.curvePoints, options.curveDivisions);
    if (curve.size() < 2) {
        result.message = QStringLiteral("Curve resampling failed.");
        return result;
    }
    const int nx = static_cast<int>(curve.size());
    const int ny = options.widthDivisions + 1;
    const int nodeCount = nx * ny;
    if (nodeCount <= 0 || nodeCount > 120000) {
        result.message = QStringLiteral("Template node count is out of supported range.");
        return result;
    }

    QVector3D widthDirection = options.widthDirection;
    if (!std::isfinite(widthDirection.x()) || !std::isfinite(widthDirection.y()) || !std::isfinite(widthDirection.z())
        || widthDirection.length() <= static_cast<float>(kMinPositive)) {
        widthDirection = QVector3D(0.0f, 1.0f, 0.0f);
    }
    widthDirection.normalize();

    QVector3D layerOffsetDirection = options.layerOffsetDirection;
    if (!std::isfinite(layerOffsetDirection.x()) || !std::isfinite(layerOffsetDirection.y()) || !std::isfinite(layerOffsetDirection.z())
        || layerOffsetDirection.length() <= static_cast<float>(kMinPositive)) {
        layerOffsetDirection = QVector3D(0.0f, 0.0f, -1.0f);
    }
    layerOffsetDirection.normalize();

    const int lowerNx = std::max(0, nx - 1);
    const int lowerNy = std::max(0, ny - 1);
    const int lowerNodeCount = lowerNx * lowerNy;
    if (lowerNodeCount <= 0 || nodeCount + lowerNodeCount > 120000) {
        result.message = QStringLiteral("Template node count is out of supported range.");
        return result;
    }

    // 批量模式：否则每加一个节点/梁都会全量重算 ID、自重荷载和查找缓存，整体 O(n^2)。
    auto bulkMutation = model.beginBulkMutation();

    std::vector<int> upperGridSubnodes(static_cast<std::size_t>(nodeCount), 0);
    std::vector<int> lowerCenterSubnodes(static_cast<std::size_t>(lowerNodeCount), 0);
    auto gridIndex = [ny](int ix, int iy) {
        return ix * ny + iy;
    };
    auto cellIndex = [lowerNy](int ix, int iy) {
        return ix * lowerNy + iy;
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

    auto widthOffset = [&](int iy) {
        const double fraction = static_cast<double>(iy) / static_cast<double>(std::max(1, options.widthDivisions));
        return options.centerWidth ? (fraction - 0.5) * options.width : fraction * options.width;
    };
    auto upperPoint = [&](int ix, int iy) {
        return curve[static_cast<std::size_t>(ix)]
               + widthDirection * static_cast<float>(widthOffset(iy));
    };
    auto lowerOffsetDirectionForCell = [&](int ix) {
        QVector3D tangent = curve[static_cast<std::size_t>(ix + 1)] - curve[static_cast<std::size_t>(ix)];
        if (tangent.length() <= static_cast<float>(kMinPositive)) {
            tangent = QVector3D(1.0f, 0.0f, 0.0f);
        }
        tangent.normalize();

        QVector3D normal = QVector3D::crossProduct(widthDirection, tangent);
        if (normal.length() <= static_cast<float>(kMinPositive)) {
            normal = layerOffsetDirection;
        }
        normal.normalize();
        if (QVector3D::dotProduct(normal, layerOffsetDirection) < 0.0f) {
            normal = -normal;
        }
        return normal;
    };

    for (int ix = 0; ix < nx; ++ix) {
        for (int iy = 0; iy < ny; ++iy) {
            upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))] =
                addNode(QStringLiteral("Upper"), ix, iy, upperPoint(ix, iy));
        }
    }

    for (int ix = 0; ix < lowerNx; ++ix) {
        for (int iy = 0; iy < lowerNy; ++iy) {
            const QVector3D p00 = upperPoint(ix, iy);
            const QVector3D p10 = upperPoint(ix + 1, iy);
            const QVector3D p01 = upperPoint(ix, iy + 1);
            const QVector3D p11 = upperPoint(ix + 1, iy + 1);
            const QVector3D center = (p00 + p10 + p01 + p11) * 0.25f
                                     + lowerOffsetDirectionForCell(ix) * static_cast<float>(options.depth);
            lowerCenterSubnodes[static_cast<std::size_t>(cellIndex(ix, iy))] =
                addNode(QStringLiteral("Lower"), ix, iy, center);
        }
    }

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
            beamGroups.add(groupName.startsWith(QStringLiteral("Upper"))   ? QStringLiteral("上弦")
                           : groupName.startsWith(QStringLiteral("Lower")) ? QStringLiteral("下弦")
                                                                           : QStringLiteral("腹杆"),
                           id);
        }
        return id;
    };

    int beamSerial = 1;
    for (int ix = 0; ix < nx; ++ix) {
        for (int iy = 0; iy < ny; ++iy) {
            const int current = upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))];
            if (ix + 1 < nx) {
                addBeam(QStringLiteral("Upper-Curve"),
                        current,
                        upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix + 1, iy))],
                        beamSerial++);
            }
            if (iy + 1 < ny) {
                addBeam(QStringLiteral("Upper-Width"),
                        current,
                        upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy + 1))],
                        beamSerial++);
            }
        }
    }

    int webMemberCount = 0;
    for (int ix = 0; ix < lowerNx; ++ix) {
        for (int iy = 0; iy < lowerNy; ++iy) {
            const int lower = lowerCenterSubnodes[static_cast<std::size_t>(cellIndex(ix, iy))];
            if (ix + 1 < lowerNx) {
                addBeam(QStringLiteral("Lower-Curve"),
                        lower,
                        lowerCenterSubnodes[static_cast<std::size_t>(cellIndex(ix + 1, iy))],
                        beamSerial++);
            }
            if (iy + 1 < lowerNy) {
                addBeam(QStringLiteral("Lower-Width"),
                        lower,
                        lowerCenterSubnodes[static_cast<std::size_t>(cellIndex(ix, iy + 1))],
                        beamSerial++);
            }
            if (addBeam(QStringLiteral("Web"), lower, upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))], beamSerial++) > 0) ++webMemberCount;
            if (addBeam(QStringLiteral("Web"), lower, upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix + 1, iy))], beamSerial++) > 0) ++webMemberCount;
            if (addBeam(QStringLiteral("Web"), lower, upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy + 1))], beamSerial++) > 0) ++webMemberCount;
            if (addBeam(QStringLiteral("Web"), lower, upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix + 1, iy + 1))], beamSerial++) > 0) ++webMemberCount;
        }
    }

    if (options.includeSupports) {
        for (int ix = 0; ix < nx; ++ix) {
            for (int iy = 0; iy < ny; ++iy) {
                if (!isSupportLocation(options, ix, iy, nx, ny)) {
                    continue;
                }
                const int subnodeId = upperGridSubnodes[static_cast<std::size_t>(gridIndex(ix, iy))];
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
                         ? QStringLiteral("Double-layer curve grid frame template created.")
                         : QStringLiteral("No valid curve grid frame members were created.");
    result.data.insert(QStringLiteral("groups"), groupSummary);
    result.data.insert(QStringLiteral("template"), QStringLiteral("curve_grid_frame"));
    result.data.insert(QStringLiteral("topology"), QStringLiteral("upright_square_pyramid"));
    result.data.insert(QStringLiteral("name"), options.name);
    result.data.insert(QStringLiteral("inputCurvePointCount"), static_cast<int>(options.curvePoints.size()));
    result.data.insert(QStringLiteral("curvePointCount"), nx);
    result.data.insert(QStringLiteral("curveDivisions"), options.curveDivisions);
    result.data.insert(QStringLiteral("totalCurveLength"), totalLength);
    result.data.insert(QStringLiteral("actualCurveGridLength"), totalLength / static_cast<double>(std::max(1, options.curveDivisions)));
    result.data.insert(QStringLiteral("width"), options.width);
    result.data.insert(QStringLiteral("widthDivisions"), options.widthDivisions);
    result.data.insert(QStringLiteral("actualWidthGridLength"), options.width / static_cast<double>(std::max(1, options.widthDivisions)));
    result.data.insert(QStringLiteral("doubleLayer"), true);
    result.data.insert(QStringLiteral("depth"), options.depth);
    result.data.insert(QStringLiteral("layerOffsetMode"), QStringLiteral("curve_normal"));
    result.data.insert(QStringLiteral("centerWidth"), options.centerWidth);
    result.data.insert(QStringLiteral("sectionLibraryKind"), options.sectionLibraryKind);
    result.data.insert(QStringLiteral("sectionName"), options.sectionName);
    result.data.insert(QStringLiteral("sectionParameters"), options.sectionParameters);
    result.data.insert(QStringLiteral("webMemberCount"), webMemberCount);
    result.data.insert(QStringLiteral("upperNodeCount"), nodeCount);
    result.data.insert(QStringLiteral("lowerNodeCount"), lowerNodeCount);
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
