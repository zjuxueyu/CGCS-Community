#include "templates/CableNetTemplateService.h"

#include "templates/TemplateMemberGroups.h"

#include <QJsonArray>
#include <QVector3D>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <tuple>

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

double saddleZ(const CableNetTemplateOptions& options, double x, double y) {
    const double halfX = std::max(0.5 * options.spanX, kMinPositive);
    const double halfY = std::max(0.5 * options.spanY, kMinPositive);
    const double xi = x / halfX;
    const double eta = y / halfY;
    return options.riseX * xi * xi - options.sagY * eta * eta;
}

double ellipseRadiusRatio(const CableNetTemplateOptions& options, double x, double y) {
    const double halfX = std::max(0.5 * options.spanX, kMinPositive);
    const double halfY = std::max(0.5 * options.spanY, kMinPositive);
    const double xi = x / halfX;
    const double eta = y / halfY;
    return xi * xi + eta * eta;
}

bool isRectangleSupportLocation(const CableNetTemplateOptions& options, int ix, int iy) {
    const QString mode = options.supportMode.trimmed().toLower();
    if (mode == QStringLiteral("none")) {
        return false;
    }
    const bool onXEdge = ix == 0 || ix == options.divisionsX;
    const bool onYEdge = iy == 0 || iy == options.divisionsY;
    if (mode == QStringLiteral("corners") || mode == QStringLiteral("corner")) {
        return onXEdge && onYEdge;
    }
    if (mode == QStringLiteral("x_edges") || mode == QStringLiteral("xedges")) {
        return onXEdge;
    }
    if (mode == QStringLiteral("y_edges") || mode == QStringLiteral("yedges")) {
        return onYEdge;
    }
    return onXEdge || onYEdge;
}

} // namespace

CableNetTemplateOptions cableNetTemplateOptionsFromJson(const QJsonObject& parameters) {
    CableNetTemplateOptions options;
    options.type = parameters.value(QStringLiteral("type")).toString(options.type).trimmed().toLower();
    if (options.type.isEmpty()) {
        options.type = QStringLiteral("saddle");
    }
    options.boundaryShape = parameters.value(QStringLiteral("boundaryShape"))
                                .toString(parameters.value(QStringLiteral("shape")).toString(options.boundaryShape))
                                .trimmed()
                                .toLower();
    if (options.boundaryShape != QStringLiteral("rectangle")
        && options.boundaryShape != QStringLiteral("rectangular")) {
        options.boundaryShape = QStringLiteral("ellipse");
    } else {
        options.boundaryShape = QStringLiteral("rectangle");
    }
    options.name = parameters.value(QStringLiteral("name")).toString(options.name).trimmed();
    if (options.name.isEmpty()) {
        options.name = QStringLiteral("Cable Net");
    }

    const double size = jsonDouble(parameters, QStringLiteral("size"), 0.0, {QStringLiteral("span")});
    options.spanX = jsonDouble(parameters, QStringLiteral("spanX"), size > 0.0 ? size : options.spanX, {QStringLiteral("length")});
    options.spanY = jsonDouble(parameters, QStringLiteral("spanY"), size > 0.0 ? size : options.spanY, {QStringLiteral("width")});
    const int divisions = jsonInt(parameters, QStringLiteral("divisions"), 0, {QStringLiteral("gridCount")});
    options.divisionsX = jsonInt(parameters, QStringLiteral("divisionsX"), divisions > 0 ? divisions : options.divisionsX, {QStringLiteral("nx"), QStringLiteral("countX")});
    options.divisionsY = jsonInt(parameters, QStringLiteral("divisionsY"), divisions > 0 ? divisions : options.divisionsY, {QStringLiteral("ny"), QStringLiteral("countY")});
    options.riseX = jsonDouble(parameters, QStringLiteral("riseX"), options.riseX, {QStringLiteral("rise"), QStringLiteral("positiveRise")});
    options.sagY = jsonDouble(parameters, QStringLiteral("sagY"), options.sagY, {QStringLiteral("sag"), QStringLiteral("negativeRise")});
    options.initialForce = jsonDouble(parameters, QStringLiteral("initialForce"), options.initialForce, {QStringLiteral("prestress"), QStringLiteral("forceValue")});
    options.carryingForce = jsonDouble(parameters, QStringLiteral("carryingForce"), options.carryingForce, {QStringLiteral("bearingForce"), QStringLiteral("mainCableForce")});
    options.stabilizingForce = jsonDouble(parameters, QStringLiteral("stabilizingForce"), options.stabilizingForce, {QStringLiteral("stableForce"), QStringLiteral("secondaryCableForce")});

    options.carryingElasticModulus = jsonDouble(parameters, QStringLiteral("carryingE"), options.carryingElasticModulus, {QStringLiteral("carryingElasticModulus"), QStringLiteral("E"), QStringLiteral("elasticModulus")});
    options.carryingArea = jsonDouble(parameters, QStringLiteral("carryingA"), options.carryingArea, {QStringLiteral("carryingArea"), QStringLiteral("A"), QStringLiteral("area")});
    options.carryingDensity = jsonDouble(parameters, QStringLiteral("carryingDensity"), options.carryingDensity, {QStringLiteral("density")});
    options.carryingSectionLibraryKind =
        parameters.value(QStringLiteral("carryingSectionLibraryKind"))
            .toString(parameters.value(QStringLiteral("carryingSectionKind")).toString()).trimmed().toLower();
    options.carryingSectionName = parameters.value(QStringLiteral("carryingSectionName")).toString().trimmed();
    options.carryingSectionParameters = parameters.value(QStringLiteral("carryingSectionParameters")).toObject();
    options.stabilizingElasticModulus = jsonDouble(parameters, QStringLiteral("stabilizingE"), options.stabilizingElasticModulus, {QStringLiteral("stabilizingElasticModulus"), QStringLiteral("E"), QStringLiteral("elasticModulus")});
    options.stabilizingArea = jsonDouble(parameters, QStringLiteral("stabilizingA"), options.stabilizingArea, {QStringLiteral("stabilizingArea"), QStringLiteral("A"), QStringLiteral("area")});
    options.stabilizingDensity = jsonDouble(parameters, QStringLiteral("stabilizingDensity"), options.stabilizingDensity, {QStringLiteral("density")});
    options.stabilizingSectionLibraryKind =
        parameters.value(QStringLiteral("stabilizingSectionLibraryKind"))
            .toString(parameters.value(QStringLiteral("stabilizingSectionKind")).toString()).trimmed().toLower();
    options.stabilizingSectionName = parameters.value(QStringLiteral("stabilizingSectionName")).toString().trimmed();
    options.stabilizingSectionParameters = parameters.value(QStringLiteral("stabilizingSectionParameters")).toObject();
    options.includeSupports = jsonBool(parameters, QStringLiteral("includeSupports"), options.includeSupports, {QStringLiteral("supports")});
    options.supportMode = parameters.value(QStringLiteral("supportMode")).toString(options.supportMode);
    options.includeRingBeam = jsonBool(parameters, QStringLiteral("includeRingBeam"), options.includeRingBeam,
                                       {QStringLiteral("boundaryRingBeam"), QStringLiteral("addRingBeam")});
    options.ringBeam = ringBeamProfileFromJson(parameters, options.ringBeam);
    options.equilibriumMode = cableEquilibriumModeFromJson(parameters, options.equilibriumMode);
    options.maxCableForce = jsonDouble(parameters, QStringLiteral("maxCableForce"), options.maxCableForce,
                                       {QStringLiteral("prestressLevel")});
    return options;
}

CableNetTemplateResult createCableNet(gt::model::GuiModel& model,
                                      const CableNetTemplateOptions& inputOptions) {
    CableNetTemplateOptions options = inputOptions;
    options.type = options.type.trimmed().toLower();
    if (options.type != QStringLiteral("saddle") && options.type != QStringLiteral("hypar")) {
        options.type = QStringLiteral("saddle");
    }
    if (options.boundaryShape != QStringLiteral("rectangle")) {
        options.boundaryShape = QStringLiteral("ellipse");
    }
    options.spanX = std::max(options.spanX, kMinPositive);
    options.spanY = std::max(options.spanY, kMinPositive);
    options.divisionsX = std::clamp(options.divisionsX, 1, 300);
    options.divisionsY = std::clamp(options.divisionsY, 1, 300);
    options.riseX = std::max(0.0, options.riseX);
    options.sagY = std::max(0.0, options.sagY);
    options.initialForce = positiveOr(options.initialForce, 10000.0);
    options.carryingForce = positiveOr(options.carryingForce, options.initialForce);
    options.stabilizingForce = positiveOr(options.stabilizingForce, options.initialForce);
    options.carryingElasticModulus = positiveOr(options.carryingElasticModulus, 1.95e11);
    options.carryingArea = positiveOr(options.carryingArea, 1.0e-4);
    options.carryingDensity = std::max(0.0, options.carryingDensity);
    options.stabilizingElasticModulus = positiveOr(options.stabilizingElasticModulus, 1.95e11);
    options.stabilizingArea = positiveOr(options.stabilizingArea, 1.0e-4);
    options.stabilizingDensity = std::max(0.0, options.stabilizingDensity);

    CableNetTemplateResult result;
    const int nx = options.divisionsX + 1;
    const int ny = options.divisionsY + 1;
    const int estimatedNodeCount = options.boundaryShape == QStringLiteral("ellipse")
                                       ? nx * ny + 2 * nx + 2 * ny
                                       : nx * ny;
    if (estimatedNodeCount <= 0 || estimatedNodeCount > 120000) {
        result.message = QStringLiteral("Template node count is out of supported range.");
        return result;
    }

    // 批量模式：否则每加一个节点/索都会全量重算 ID、自重荷载和查找缓存，
    // 整体 O(n^2)，100×100 划分要近 3 分钟（批量模式约 0.1 s）。
    auto bulkMutation = model.beginBulkMutation();

    std::vector<int> subnodeGrid(static_cast<std::size_t>(nx * ny), 0);
    std::vector<int> carryingLeftBoundary(static_cast<std::size_t>(ny), 0);
    std::vector<int> carryingRightBoundary(static_cast<std::size_t>(ny), 0);
    std::vector<int> stabilizingBottomBoundary(static_cast<std::size_t>(nx), 0);
    std::vector<int> stabilizingTopBoundary(static_cast<std::size_t>(nx), 0);
    auto gridIndex = [ny](int ix, int iy) {
        return ix * ny + iy;
    };

    const double coordMergeTolerance =
        std::max(std::max(options.spanX, options.spanY),
                 std::max(std::max(options.riseX, options.sagY), 1.0)) * 1.0e-9;
    std::map<std::tuple<long long, long long, long long>, int> subnodeByCoordinate;
    auto coordinateKey = [coordMergeTolerance](double x, double y, double z) {
        const auto quantize = [coordMergeTolerance](double value) {
            return static_cast<long long>(std::llround(value / coordMergeTolerance));
        };
        return std::make_tuple(quantize(x), quantize(y), quantize(z));
    };

    auto addNodeAt = [&](const QString& pointKind, int ix, int iy, double x, double y) {
        const double z = saddleZ(options, x, y);
        const auto key = coordinateKey(x, y, z);
        const auto existingIt = subnodeByCoordinate.find(key);
        if (existingIt != subnodeByCoordinate.end()) {
            return existingIt->second;
        }
        const QVector3D point(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        const QString nodeName = QStringLiteral("%1 %2 %3-%4").arg(options.name, pointKind).arg(ix).arg(iy);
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
        subnodeByCoordinate.emplace(key, subnodeId);
        return subnodeId;
    };

    if (options.boundaryShape == QStringLiteral("ellipse")) {
        const double halfX = 0.5 * options.spanX;
        const double halfY = 0.5 * options.spanY;
        for (int ix = 0; ix < nx; ++ix) {
            const double x = -halfX + options.spanX * static_cast<double>(ix) / options.divisionsX;
            const double etaSquared = 1.0 - (x * x) / std::max(halfX * halfX, kMinPositive);
            if (etaSquared < -1.0e-10) {
                continue;
            }
            const double yBoundary = halfY * std::sqrt(std::max(0.0, etaSquared));
            stabilizingBottomBoundary[static_cast<std::size_t>(ix)] =
                addNodeAt(QStringLiteral("Boundary-Y-"), ix, 0, x, -yBoundary);
            stabilizingTopBoundary[static_cast<std::size_t>(ix)] =
                addNodeAt(QStringLiteral("Boundary-Y+"), ix, options.divisionsY, x, yBoundary);
        }
        for (int iy = 0; iy < ny; ++iy) {
            const double y = -halfY + options.spanY * static_cast<double>(iy) / options.divisionsY;
            const double xiSquared = 1.0 - (y * y) / std::max(halfY * halfY, kMinPositive);
            if (xiSquared < -1.0e-10) {
                continue;
            }
            const double xBoundary = halfX * std::sqrt(std::max(0.0, xiSquared));
            carryingLeftBoundary[static_cast<std::size_t>(iy)] =
                addNodeAt(QStringLiteral("Boundary-X-"), 0, iy, -xBoundary, y);
            carryingRightBoundary[static_cast<std::size_t>(iy)] =
                addNodeAt(QStringLiteral("Boundary-X+"), options.divisionsX, iy, xBoundary, y);
        }
        for (int ix = 0; ix < nx; ++ix) {
            for (int iy = 0; iy < ny; ++iy) {
                const double x = -halfX + options.spanX * static_cast<double>(ix) / options.divisionsX;
                const double y = -halfY + options.spanY * static_cast<double>(iy) / options.divisionsY;
                if (ellipseRadiusRatio(options, x, y) >= 1.0 - 1.0e-10) {
                    continue;
                }
                subnodeGrid[static_cast<std::size_t>(gridIndex(ix, iy))] =
                    addNodeAt(QStringLiteral("Node"), ix, iy, x, y);
            }
        }
    } else {
        for (int ix = 0; ix < nx; ++ix) {
            for (int iy = 0; iy < ny; ++iy) {
                const double x = -0.5 * options.spanX + options.spanX * static_cast<double>(ix) / options.divisionsX;
                const double y = -0.5 * options.spanY + options.spanY * static_cast<double>(iy) / options.divisionsY;
                subnodeGrid[static_cast<std::size_t>(gridIndex(ix, iy))] =
                    addNodeAt(QStringLiteral("Node"), ix, iy, x, y);
            }
        }
    }

    auto addCable = [&](const QString& roleName,
                        int a,
                        int b,
                        double force,
                        double elasticModulus,
                        double area,
                        double density,
                        int serial,
                        std::vector<int>* ids) {
        if (a <= 0 || b <= 0 || a == b || ids == nullptr) {
            return 0;
        }
        const gt::model::Subnode* subnodeA = model.findSubnode(a);
        const gt::model::Subnode* subnodeB = model.findSubnode(b);
        if (subnodeA == nullptr
            || subnodeB == nullptr
            || (subnodeA->preciseLocalCoord - subnodeB->preciseLocalCoord).norm() <= 1.0e-9) {
            return 0;
        }
        const double stiffness = elasticModulus * area;
        const double rhoOverE = elasticModulus > 0.0 ? density / elasticModulus : 0.0;
        const QString elementName = QStringLiteral("%1 %2 %3").arg(options.name, roleName).arg(serial);
        const int id = model.addElement(elementName,
                                        a,
                                        b,
                                        0,
                                        roleName,
                                        stiffness,
                                        0.0,
                                        force,
                                        rhoOverE);
        if (id > 0) {
            ids->push_back(id);
        }
        return id;
    };

    int carryingSerial = 1;
    for (int iy = 0; iy < ny; ++iy) {
        std::vector<int> path;
        if (options.boundaryShape == QStringLiteral("ellipse")) {
            path.push_back(carryingLeftBoundary[static_cast<std::size_t>(iy)]);
        }
        for (int ix = 0; ix < nx; ++ix) {
            const int subnodeId = subnodeGrid[static_cast<std::size_t>(gridIndex(ix, iy))];
            if (subnodeId > 0) {
                path.push_back(subnodeId);
            }
        }
        if (options.boundaryShape == QStringLiteral("ellipse")) {
            path.push_back(carryingRightBoundary[static_cast<std::size_t>(iy)]);
        }
        for (std::size_t idx = 1; idx < path.size(); ++idx) {
            addCable(QStringLiteral("Carrying Cable"),
                     path[idx - 1],
                     path[idx],
                     options.carryingForce,
                     options.carryingElasticModulus,
                     options.carryingArea,
                     options.carryingDensity,
                     carryingSerial++,
                     &result.carryingCableElementIds);
        }
    }

    int stabilizingSerial = 1;
    for (int ix = 0; ix < nx; ++ix) {
        std::vector<int> path;
        if (options.boundaryShape == QStringLiteral("ellipse")) {
            path.push_back(stabilizingBottomBoundary[static_cast<std::size_t>(ix)]);
        }
        for (int iy = 0; iy < ny; ++iy) {
            const int subnodeId = subnodeGrid[static_cast<std::size_t>(gridIndex(ix, iy))];
            if (subnodeId > 0) {
                path.push_back(subnodeId);
            }
        }
        if (options.boundaryShape == QStringLiteral("ellipse")) {
            path.push_back(stabilizingTopBoundary[static_cast<std::size_t>(ix)]);
        }
        for (std::size_t idx = 1; idx < path.size(); ++idx) {
            addCable(QStringLiteral("Stabilizing Cable"),
                     path[idx - 1],
                     path[idx],
                     options.stabilizingForce,
                     options.stabilizingElasticModulus,
                     options.stabilizingArea,
                     options.stabilizingDensity,
                     stabilizingSerial++,
                     &result.stabilizingCableElementIds);
        }
    }

    // 边界环梁（仅椭圆边界）：把四条边界数组汇成一圈内弦节点，交给共享环梁函数；
    // attachRingBeam 会去重并按极角排序成闭环，鞍形 z 使环梁呈空间曲面。
    const bool ringBeamActive =
        options.includeRingBeam && options.boundaryShape == QStringLiteral("ellipse");
    std::vector<int> boundaryLoop;
    if (options.boundaryShape == QStringLiteral("ellipse")) {
        boundaryLoop.reserve(static_cast<std::size_t>(2 * nx + 2 * ny));
        for (int iy = 0; iy < ny; ++iy) {
            boundaryLoop.push_back(carryingLeftBoundary[static_cast<std::size_t>(iy)]);
            boundaryLoop.push_back(carryingRightBoundary[static_cast<std::size_t>(iy)]);
        }
        for (int ix = 0; ix < nx; ++ix) {
            boundaryLoop.push_back(stabilizingBottomBoundary[static_cast<std::size_t>(ix)]);
            boundaryLoop.push_back(stabilizingTopBoundary[static_cast<std::size_t>(ix)]);
        }
    } else {
        for (int ix = 0; ix < nx; ++ix) {
            for (int iy = 0; iy < ny; ++iy) {
                if (ix == 0 || iy == 0 || ix == options.divisionsX || iy == options.divisionsY) {
                    boundaryLoop.push_back(subnodeGrid[static_cast<std::size_t>(gridIndex(ix, iy))]);
                }
            }
        }
    }
    std::set<int> supportedSubnodes;
    TemplateMemberGroups beamGroups(QStringLiteral("beams"));
    if (ringBeamActive) {
        RingBeamProfile profile = options.ringBeam;
        if (profile.name.trimmed().isEmpty()) {
            profile.name = QStringLiteral("%1 Ring Beam").arg(options.name);
        }
        profile.includeSupports =
            options.includeSupports && options.supportMode.trimmed().toLower() != QStringLiteral("none");
        if (profile.supportMode.trimmed().isEmpty()
            || profile.supportMode.trimmed().toLower() == QStringLiteral("none")) {
            profile.supportMode = QStringLiteral("bottom_chord");
        }
        const RingBeamAttachResult attach = attachRingBeam(model, boundaryLoop, profile);
        if (attach.ok) {
            result.ringBeamNodeIds = attach.nodeIds;
            result.nodeIds.insert(result.nodeIds.end(), attach.nodeIds.begin(), attach.nodeIds.end());
            result.subnodeIds.insert(result.subnodeIds.end(), attach.subnodeIds.begin(), attach.subnodeIds.end());
            result.ringBeamBeamElementIds.insert(result.ringBeamBeamElementIds.end(),
                                                 attach.chordBeamElementIds.begin(), attach.chordBeamElementIds.end());
            result.ringBeamBeamElementIds.insert(result.ringBeamBeamElementIds.end(),
                                                 attach.frameBeamElementIds.begin(), attach.frameBeamElementIds.end());
            result.ringBeamBeamElementIds.insert(result.ringBeamBeamElementIds.end(),
                                                 attach.webBeamElementIds.begin(), attach.webBeamElementIds.end());
            result.supportConstraintIds.insert(result.supportConstraintIds.end(),
                                               attach.supportConstraintIds.begin(), attach.supportConstraintIds.end());
            beamGroups.add(QStringLiteral("环梁弦杆"), attach.chordBeamElementIds);
            beamGroups.add(QStringLiteral("环梁横隔"), attach.frameBeamElementIds);
            beamGroups.add(QStringLiteral("环梁腹杆"), attach.webBeamElementIds);
        }
    }

    if (options.includeSupports && !ringBeamActive) {
        auto addSupport = [&](int subnodeId, int ix, int iy) {
            if (subnodeId <= 0 || !supportedSubnodes.insert(subnodeId).second) {
                return;
            }
            const int constraintId = model.addSupportConstraint(
                QStringLiteral("%1 Support %2-%3").arg(options.name).arg(ix).arg(iy),
                subnodeId,
                {true, true, true},
                QVector3D(0.0f, 0.0f, 0.0f));
            if (constraintId > 0) {
                result.supportConstraintIds.push_back(constraintId);
            }
        };

        if (options.boundaryShape == QStringLiteral("ellipse")) {
            const QString mode = options.supportMode.trimmed().toLower();
            if (mode != QStringLiteral("none")) {
                const bool useXEnds = mode != QStringLiteral("y_edges") && mode != QStringLiteral("yedges");
                const bool useYEnds = mode != QStringLiteral("x_edges") && mode != QStringLiteral("xedges");
                if (useXEnds) {
                    for (int iy = 0; iy < ny; ++iy) {
                        addSupport(carryingLeftBoundary[static_cast<std::size_t>(iy)], 0, iy);
                        addSupport(carryingRightBoundary[static_cast<std::size_t>(iy)], options.divisionsX, iy);
                    }
                }
                if (useYEnds) {
                    for (int ix = 0; ix < nx; ++ix) {
                        addSupport(stabilizingBottomBoundary[static_cast<std::size_t>(ix)], ix, 0);
                        addSupport(stabilizingTopBoundary[static_cast<std::size_t>(ix)], ix, options.divisionsY);
                    }
                }
            }
        } else {
            for (int ix = 0; ix < nx; ++ix) {
                for (int iy = 0; iy < ny; ++iy) {
                    const double x = -0.5 * options.spanX + options.spanX * static_cast<double>(ix) / options.divisionsX;
                    const double y = -0.5 * options.spanY + options.spanY * static_cast<double>(iy) / options.divisionsY;
                    if (!isRectangleSupportLocation(options, ix, iy)) {
                        continue;
                    }
                    const int subnodeId = subnodeGrid[static_cast<std::size_t>(gridIndex(ix, iy))];
                    addSupport(subnodeId, ix, iy);
                }
            }
        }
    }

    auto applyLineSection = [&model](const std::vector<int>& ids,
                                     const QString& sectionLibraryKind,
                                     const QString& sectionName,
                                     const QJsonObject& sectionParameters) {
        if (sectionLibraryKind.trimmed().isEmpty()
            && sectionName.trimmed().isEmpty()
            && sectionParameters.isEmpty()) {
            return;
        }
        for (int id : ids) {
            model.setLineElementSection(id, sectionLibraryKind, sectionName, sectionParameters);
        }
    };
    applyLineSection(result.carryingCableElementIds,
                     options.carryingSectionLibraryKind,
                     options.carryingSectionName,
                     options.carryingSectionParameters);
    applyLineSection(result.stabilizingCableElementIds,
                     options.stabilizingSectionLibraryKind,
                     options.stabilizingSectionName,
                     options.stabilizingSectionParameters);

    result.ok = !result.subnodeIds.empty()
                && !result.carryingCableElementIds.empty()
                && !result.stabilizingCableElementIds.empty();
    result.message = result.ok
                         ? QStringLiteral("Cable net template created.")
                         : QStringLiteral("No valid cable net members were created.");
    TemplateMemberGroups elementGroups(QStringLiteral("elements"));
    elementGroups.add(QStringLiteral("承重索"), result.carryingCableElementIds);
    elementGroups.add(QStringLiteral("稳定索"), result.stabilizingCableElementIds);
    QJsonArray groupSummary;
    elementGroups.apply(model, &groupSummary);
    beamGroups.apply(model, &groupSummary);
    result.data.insert(QStringLiteral("groups"), groupSummary);
    if (result.ok && options.equilibriumMode != CableEquilibriumMode::None) {
        // 锚固点跟随支座设置（角点/单向边支承时其余边界索端是自由边）；接环梁时为环梁内弦节点；
        // 未生成支座时按刚性边界处理。
        CableTemplateEquilibriumRequest request;
        request.mode = options.equilibriumMode;
        request.families = {{QStringLiteral("carrying"), result.carryingCableElementIds},
                            {QStringLiteral("stabilizing"), result.stabilizingCableElementIds}};
        request.anchorSubnodeIds = !ringBeamActive && !supportedSubnodes.empty()
                                       ? std::vector<int>(supportedSubnodes.begin(), supportedSubnodes.end())
                                       : boundaryLoop;
        request.symmetry = CableTemplateSymmetry::MirrorXY;
        request.maxCableForce = options.maxCableForce;
        result.equilibrium = solveCableTemplateEquilibrium(model, request);
    }
    result.data.insert(QStringLiteral("template"), QStringLiteral("cable_net"));
    result.data.insert(QStringLiteral("type"), options.type);
    result.data.insert(QStringLiteral("boundaryShape"), options.boundaryShape);
    result.data.insert(QStringLiteral("name"), options.name);
    result.data.insert(QStringLiteral("spanX"), options.spanX);
    result.data.insert(QStringLiteral("spanY"), options.spanY);
    result.data.insert(QStringLiteral("divisionsX"), options.divisionsX);
    result.data.insert(QStringLiteral("divisionsY"), options.divisionsY);
    result.data.insert(QStringLiteral("riseX"), options.riseX);
    result.data.insert(QStringLiteral("sagY"), options.sagY);
    result.data.insert(QStringLiteral("initialForce"), options.initialForce);
    result.data.insert(QStringLiteral("carryingForce"), options.carryingForce);
    result.data.insert(QStringLiteral("stabilizingForce"), options.stabilizingForce);
    result.data.insert(QStringLiteral("carryingSectionLibraryKind"), options.carryingSectionLibraryKind);
    result.data.insert(QStringLiteral("carryingSectionName"), options.carryingSectionName);
    result.data.insert(QStringLiteral("carryingSectionParameters"), options.carryingSectionParameters);
    result.data.insert(QStringLiteral("stabilizingSectionLibraryKind"), options.stabilizingSectionLibraryKind);
    result.data.insert(QStringLiteral("stabilizingSectionName"), options.stabilizingSectionName);
    result.data.insert(QStringLiteral("stabilizingSectionParameters"), options.stabilizingSectionParameters);
    result.data.insert(QStringLiteral("equilibriumMode"), cableEquilibriumModeKey(options.equilibriumMode));
    result.data.insert(QStringLiteral("maxCableForce"), options.maxCableForce);
    if (result.equilibrium.attempted()) {
        result.data.insert(QStringLiteral("equilibrium"), result.equilibrium.toJson());
    }
    result.data.insert(QStringLiteral("nodeCount"), static_cast<int>(result.nodeIds.size()));
    result.data.insert(QStringLiteral("subnodeCount"), static_cast<int>(result.subnodeIds.size()));
    result.data.insert(QStringLiteral("carryingCableCount"), static_cast<int>(result.carryingCableElementIds.size()));
    result.data.insert(QStringLiteral("stabilizingCableCount"), static_cast<int>(result.stabilizingCableElementIds.size()));
    result.data.insert(QStringLiteral("supportCount"), static_cast<int>(result.supportConstraintIds.size()));
    result.data.insert(QStringLiteral("includeRingBeam"), ringBeamActive);
    result.data.insert(QStringLiteral("ringBeamNodeCount"), static_cast<int>(result.ringBeamNodeIds.size()));
    result.data.insert(QStringLiteral("ringBeamBeamElementCount"), static_cast<int>(result.ringBeamBeamElementIds.size()));
    result.data.insert(QStringLiteral("createdRingBeamNodeIds"), idsToJson(result.ringBeamNodeIds));
    result.data.insert(QStringLiteral("createdRingBeamBeamElementIds"), idsToJson(result.ringBeamBeamElementIds));
    result.data.insert(QStringLiteral("createdNodeIds"), idsToJson(result.nodeIds));
    result.data.insert(QStringLiteral("createdSubnodeIds"), idsToJson(result.subnodeIds));
    result.data.insert(QStringLiteral("createdCarryingCableElementIds"), idsToJson(result.carryingCableElementIds));
    result.data.insert(QStringLiteral("createdStabilizingCableElementIds"), idsToJson(result.stabilizingCableElementIds));
    result.data.insert(QStringLiteral("createdSupportConstraintIds"), idsToJson(result.supportConstraintIds));
    return result;
}

} // namespace gt::templates
