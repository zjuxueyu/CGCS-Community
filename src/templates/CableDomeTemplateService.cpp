#include "templates/CableDomeTemplateService.h"

#include "templates/TemplateMemberGroups.h"

#include <QJsonArray>
#include <QStringList>
#include <QVector3D>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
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

QString normalizedDomeType(const QString& value) {
    const QString type = value.trimmed().toLower();
    if (type == QStringLiteral("sunflower") ||
        type == QStringLiteral("sun_flower") ||
        type == QStringLiteral("sun-flower") ||
        type == QStringLiteral("spiral") ||
        type == QStringLiteral("levy") ||
        type == QStringLiteral("levy_type") ||
        type == QStringLiteral("levy-type") ||
        type == QStringLiteral("葵花") ||
        type == QStringLiteral("葵花型") ||
        type == QStringLiteral("葵花型索穹顶")) {
        return QStringLiteral("sunflower");
    }
    if (type == QStringLiteral("geiger") ||
        type == QStringLiteral("geiger_type") ||
        type == QStringLiteral("geiger-type")) {
        return QStringLiteral("rib_ring");
    }
    return QStringLiteral("rib_ring");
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

std::vector<double> jsonDoubleVector(const QJsonValue& value) {
    std::vector<double> values;
    if (!value.isArray()) {
        return values;
    }
    const QJsonArray array = value.toArray();
    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& item : array) {
        values.push_back(item.toDouble(0.0));
    }
    return values;
}

double positiveOr(double value, double fallback) {
    return value > 0.0 && std::isfinite(value) ? value : fallback;
}

double defaultRingStrutDrop(double span, int ring, int ringCount) {
    if (ring <= 0) {
        return span / 24.0;
    }
    const int inwardIndex = std::max(0, ringCount - ring);
    return span / static_cast<double>(12 + 2 * inwardIndex);
}

QVector3D domePoint(double span,
                    double rise,
                    int ring,
                    int ringCount,
                    int sector,
                    int sectorCount,
                    double sectorOffset = 0.0) {
    const double radius = 0.5 * span * static_cast<double>(ring) / ringCount;
    const double eta = static_cast<double>(ring) / ringCount;
    const double z = rise * (1.0 - eta * eta);
    const double theta = 2.0 * kPi * (static_cast<double>(sector) + sectorOffset) / sectorCount;
    return QVector3D(static_cast<float>(radius * std::cos(theta)),
                     static_cast<float>(radius * std::sin(theta)),
                     static_cast<float>(z));
}

QVector3D lowerChordPoint(double span,
                          double rise,
                          int ring,
                          int ringCount,
                          int sector,
                          int sectorCount,
                          double strutDrop,
                          double sectorOffset = 0.0) {
    QVector3D point = domePoint(span, rise, ring, ringCount, sector, sectorCount, sectorOffset);
    point.setZ(point.z() - static_cast<float>(strutDrop));
    return point;
}

double sunflowerRingOffset(int ring) {
    return (ring % 2 == 0) ? 0.0 : 0.5;
}

int wrapSector(int sector, int sectorCount) {
    return (sector % sectorCount + sectorCount) % sectorCount;
}

std::pair<int, int> staggeredOuterSectors(int sector, double innerOffset, double outerOffset, int sectorCount) {
    const int lower = wrapSector(static_cast<int>(std::floor(static_cast<double>(sector) + innerOffset - outerOffset)),
                                 sectorCount);
    return {lower, wrapSector(lower + 1, sectorCount)};
}

bool sameCoordinate(const gt::model::GuiModel& model, int a, int b) {
    const gt::model::Subnode* subnodeA = model.findSubnode(a);
    const gt::model::Subnode* subnodeB = model.findSubnode(b);
    if (subnodeA == nullptr || subnodeB == nullptr) {
        return true;
    }
    return (subnodeA->preciseLocalCoord - subnodeB->preciseLocalCoord).norm() <= 1.0e-9;
}

} // namespace

CableDomeTemplateOptions cableDomeTemplateOptionsFromJson(const QJsonObject& parameters) {
    CableDomeTemplateOptions options;
    options.type = normalizedDomeType(parameters.value(QStringLiteral("type")).toString(options.type));
    options.name = parameters.value(QStringLiteral("name")).toString(options.name).trimmed();
    if (options.name.isEmpty()) {
        options.name = QStringLiteral("Cable Dome");
    }

    const double size = jsonDouble(parameters, QStringLiteral("size"), 0.0, {QStringLiteral("diameter")});
    options.span = jsonDouble(parameters, QStringLiteral("span"), size > 0.0 ? size : options.span);
    options.rise = jsonDouble(parameters, QStringLiteral("rise"), options.rise, {QStringLiteral("height")});
    const int divisions = jsonInt(parameters, QStringLiteral("radialDivisions"), 0, {QStringLiteral("divisions")});
    options.ringCount = jsonInt(parameters, QStringLiteral("ringCount"), divisions > 0 ? divisions : options.ringCount, {QStringLiteral("rings")});
    options.sectorCount = jsonInt(parameters, QStringLiteral("sectorCount"), options.sectorCount, {QStringLiteral("sectors"), QStringLiteral("circumferentialDivisions")});
    options.strutDrop = jsonDouble(parameters, QStringLiteral("strutDrop"), options.strutDrop, {QStringLiteral("strutHeight"), QStringLiteral("drop")});
    options.centerStrutDrop = jsonDouble(parameters, QStringLiteral("centerStrutDrop"), options.centerStrutDrop, {QStringLiteral("centerStrutHeight"), QStringLiteral("crownStrutDrop")});
    options.ringStrutDrops = jsonDoubleVector(parameters.value(QStringLiteral("ringStrutDrops")));
    if (options.ringStrutDrops.empty()) {
        options.ringStrutDrops = jsonDoubleVector(parameters.value(QStringLiteral("ringStrutHeights")));
    }
    options.strutDrops = jsonDoubleVector(parameters.value(QStringLiteral("strutDrops")));
    if (options.strutDrops.empty()) {
        options.strutDrops = jsonDoubleVector(parameters.value(QStringLiteral("strutHeights")));
    }

    options.initialForce = jsonDouble(parameters, QStringLiteral("initialForce"), options.initialForce, {QStringLiteral("prestress"), QStringLiteral("forceValue")});
    options.ridgeCableForce = jsonDouble(parameters, QStringLiteral("ridgeCableForce"), options.ridgeCableForce, {QStringLiteral("radialCableForce")});
    options.hoopCableForce = jsonDouble(parameters, QStringLiteral("hoopCableForce"), options.hoopCableForce, {QStringLiteral("ringCableForce")});
    options.diagonalCableForce = jsonDouble(parameters, QStringLiteral("diagonalCableForce"), options.diagonalCableForce, {QStringLiteral("spiralCableForce"), QStringLiteral("sunflowerCableForce")});

    options.cableElasticModulus = jsonDouble(parameters, QStringLiteral("cableE"), options.cableElasticModulus, {QStringLiteral("E"), QStringLiteral("cableElasticModulus")});
    options.cableArea = jsonDouble(parameters, QStringLiteral("cableA"), options.cableArea, {QStringLiteral("A"), QStringLiteral("cableArea")});
    options.cableDensity = jsonDouble(parameters, QStringLiteral("cableDensity"), options.cableDensity, {QStringLiteral("density")});
    options.cableSectionLibraryKind =
        parameters.value(QStringLiteral("cableSectionLibraryKind"))
            .toString(parameters.value(QStringLiteral("cableSectionKind")).toString()).trimmed().toLower();
    options.cableSectionName = parameters.value(QStringLiteral("cableSectionName")).toString().trimmed();
    options.cableSectionParameters = parameters.value(QStringLiteral("cableSectionParameters")).toObject();
    options.strutElasticModulus = jsonDouble(parameters, QStringLiteral("strutE"), options.strutElasticModulus, {QStringLiteral("strutElasticModulus")});
    options.strutArea = jsonDouble(parameters, QStringLiteral("strutA"), options.strutArea, {QStringLiteral("strutArea")});
    options.strutDensity = jsonDouble(parameters, QStringLiteral("strutDensity"), options.strutDensity, {QStringLiteral("density")});
    options.strutSectionLibraryKind =
        parameters.value(QStringLiteral("strutSectionLibraryKind"))
            .toString(parameters.value(QStringLiteral("strutSectionKind")).toString()).trimmed().toLower();
    options.strutSectionName = parameters.value(QStringLiteral("strutSectionName")).toString().trimmed();
    options.strutSectionParameters = parameters.value(QStringLiteral("strutSectionParameters")).toObject();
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

CableDomeTemplateResult createCableDome(gt::model::GuiModel& model,
                                        const CableDomeTemplateOptions& inputOptions) {
    CableDomeTemplateOptions options = inputOptions;
    options.type = normalizedDomeType(options.type);
    options.span = positiveOr(options.span, 30.0);
    options.rise = positiveOr(options.rise, options.span / 12.0);
    options.ringCount = std::clamp(options.ringCount, 2, 80);
    options.sectorCount = std::clamp(options.sectorCount, 6, 360);
    const bool hasUniformStrutDrop = options.strutDrop > 0.0 && std::isfinite(options.strutDrop);
    options.strutDrop = positiveOr(options.strutDrop, defaultRingStrutDrop(options.span, options.ringCount, options.ringCount));
    options.centerStrutDrop = positiveOr(options.centerStrutDrop, options.span / 24.0);
    auto positiveVectorOrEmpty = [](std::vector<double> values) {
        values.erase(std::remove_if(values.begin(),
                                    values.end(),
                                    [](double value) { return value <= 0.0 || !std::isfinite(value); }),
                     values.end());
        return values;
    };
    options.ringStrutDrops = positiveVectorOrEmpty(std::move(options.ringStrutDrops));
    options.strutDrops = positiveVectorOrEmpty(std::move(options.strutDrops));
    options.initialForce = positiveOr(options.initialForce, 10000.0);
    options.ridgeCableForce = positiveOr(options.ridgeCableForce, options.initialForce);
    options.hoopCableForce = positiveOr(options.hoopCableForce, options.initialForce);
    options.diagonalCableForce = positiveOr(options.diagonalCableForce, options.initialForce);
    options.cableElasticModulus = positiveOr(options.cableElasticModulus, 1.95e11);
    options.cableArea = positiveOr(options.cableArea, 1.0e-4);
    options.cableDensity = std::max(0.0, options.cableDensity);
    options.strutElasticModulus = positiveOr(options.strutElasticModulus, 2.06e11);
    options.strutArea = positiveOr(options.strutArea, 2.0e-4);
    options.strutDensity = std::max(0.0, options.strutDensity);

    CableDomeTemplateResult result;
    QStringList creationErrors;
    auto appendCreationError = [&creationErrors](const QString& message) {
        if (creationErrors.size() < 20) {
            creationErrors.push_back(message);
        }
    };
    const bool isSunflower = options.type == QStringLiteral("sunflower");
    const int lowerRingCount = isSunflower ? options.ringCount : std::max(0, options.ringCount - 1);
    const int estimatedNodes = isSunflower
                                   ? 2 + options.sectorCount + 2 * options.ringCount * options.sectorCount
                                   : 2 + options.ringCount * options.sectorCount
                                         + lowerRingCount * options.sectorCount;
    if (estimatedNodes <= 0 || estimatedNodes > 120000) {
        result.message = QStringLiteral("Template node count is out of supported range.");
        return result;
    }

    // 批量模式：否则每加一个节点/索都会全量重算 ID、自重荷载和查找缓存，整体 O(n^2)。
    auto bulkMutation = model.beginBulkMutation();

    std::vector<std::vector<int>> upper(static_cast<std::size_t>(options.ringCount + 1));
    std::vector<std::vector<int>> lower(static_cast<std::size_t>(options.ringCount + 1));
    std::vector<int> boundary;
    auto strutDropFor = [&](int ring, int sector) {
        if (ring <= 0) {
            return options.centerStrutDrop;
        }
        const int normalizedSector = std::clamp(sector, 0, options.sectorCount - 1);
        const std::size_t flatIndex =
            static_cast<std::size_t>((ring - 1) * options.sectorCount + normalizedSector);
        if (flatIndex < options.strutDrops.size()) {
            return options.strutDrops[flatIndex];
        }
        const std::size_t ringIndex = static_cast<std::size_t>(ring - 1);
        if (ringIndex < options.ringStrutDrops.size()) {
            return options.ringStrutDrops[ringIndex];
        }
        return hasUniformStrutDrop ? options.strutDrop : defaultRingStrutDrop(options.span, ring, options.ringCount);
    };

    auto addNode = [&](const QString& kind, int ring, int sector, const QVector3D& point) {
        const QString nodeName = sector >= 0
                                     ? QStringLiteral("%1 %2 R%3-S%4").arg(options.name, kind).arg(ring).arg(sector)
                                     : QStringLiteral("%1 %2 R%3").arg(options.name, kind).arg(ring);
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

    if (isSunflower) {
        const int boundaryRing = options.ringCount + 1;
        const double boundaryOffset = sunflowerRingOffset(boundaryRing);
        upper[0].push_back(addNode(QStringLiteral("Upper Crown"),
                                   0,
                                   -1,
                                   domePoint(options.span, options.rise, 0, boundaryRing, 0, options.sectorCount)));
        lower[0].push_back(addNode(QStringLiteral("Lower Crown"),
                                   0,
                                   -1,
                                   lowerChordPoint(options.span, options.rise, 0, boundaryRing, 0, options.sectorCount, strutDropFor(0, 0))));
        boundary.resize(static_cast<std::size_t>(options.sectorCount), 0);
        for (int sector = 0; sector < options.sectorCount; ++sector) {
            boundary[static_cast<std::size_t>(sector)] =
                addNode(QStringLiteral("Boundary"),
                        boundaryRing,
                        sector,
                        domePoint(options.span, options.rise, boundaryRing, boundaryRing, sector, options.sectorCount, boundaryOffset));
        }
        for (int ring = 1; ring <= options.ringCount; ++ring) {
            const double sectorOffset = sunflowerRingOffset(ring);
            upper[static_cast<std::size_t>(ring)].resize(static_cast<std::size_t>(options.sectorCount), 0);
            lower[static_cast<std::size_t>(ring)].resize(static_cast<std::size_t>(options.sectorCount), 0);
            for (int sector = 0; sector < options.sectorCount; ++sector) {
                upper[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)] =
                    addNode(QStringLiteral("Upper"),
                            ring,
                            sector,
                            domePoint(options.span, options.rise, ring, boundaryRing, sector, options.sectorCount, sectorOffset));
                lower[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)] =
                    addNode(QStringLiteral("Lower"),
                            ring,
                            sector,
                            lowerChordPoint(options.span, options.rise, ring, boundaryRing, sector, options.sectorCount, strutDropFor(ring, sector), sectorOffset));
            }
        }
    } else {
        upper[0].push_back(addNode(QStringLiteral("Upper Crown"),
                                   0,
                                   -1,
                                   domePoint(options.span, options.rise, 0, options.ringCount, 0, options.sectorCount)));
        lower[0].push_back(addNode(QStringLiteral("Lower Crown"),
                                   0,
                                   -1,
                                   lowerChordPoint(options.span, options.rise, 0, options.ringCount, 0, options.sectorCount, strutDropFor(0, 0))));
        for (int ring = 1; ring <= options.ringCount; ++ring) {
            upper[static_cast<std::size_t>(ring)].resize(static_cast<std::size_t>(options.sectorCount), 0);
            for (int sector = 0; sector < options.sectorCount; ++sector) {
                upper[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)] =
                    addNode(QStringLiteral("Upper"), ring, sector, domePoint(options.span, options.rise, ring, options.ringCount, sector, options.sectorCount));
            }
        }
        for (int ring = 1; ring <= lowerRingCount; ++ring) {
            lower[static_cast<std::size_t>(ring)].resize(static_cast<std::size_t>(options.sectorCount), 0);
            for (int sector = 0; sector < options.sectorCount; ++sector) {
                lower[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)] =
                    addNode(QStringLiteral("Lower"),
                            ring,
                            sector,
                            lowerChordPoint(options.span, options.rise, ring, options.ringCount, sector, options.sectorCount, strutDropFor(ring, sector)));
            }
        }
    }

    std::set<std::pair<int, int>> usedEdges;
    auto addLine = [&](const QString& roleName,
                       int a,
                       int b,
                       int analysisType,
                       double stiffness,
                       double restLength,
                       double force,
                       double rhoOverE,
                       int serial,
                       std::vector<int>* ids) {
        if (ids == nullptr) {
            appendCreationError(QStringLiteral("Cannot create %1 %2: internal target id list is missing.")
                                    .arg(roleName)
                                    .arg(serial));
            return 0;
        }
        if (a <= 0 || b <= 0 || model.findSubnode(a) == nullptr || model.findSubnode(b) == nullptr) {
            appendCreationError(QStringLiteral("Cannot create %1 %2: subnode ids [%3, %4] do not exist.")
                                    .arg(roleName)
                                    .arg(serial)
                                    .arg(a)
                                    .arg(b));
            return 0;
        }
        if (a == b || sameCoordinate(model, a, b)) {
            return 0;
        }
        const auto edge = std::minmax(a, b);
        if (!usedEdges.insert(edge).second) {
            return 0;
        }
        const QString elementName = QStringLiteral("%1 %2 %3").arg(options.name, roleName).arg(serial);
        QString addError;
        const int id = model.addElement(elementName,
                                        a,
                                        b,
                                        analysisType,
                                        roleName,
                                        stiffness,
                                        restLength,
                                        force,
                                        rhoOverE,
                                        &addError);
        if (id > 0) {
            ids->push_back(id);
        } else {
            appendCreationError(addError.isEmpty()
                                    ? QStringLiteral("Cannot create %1 %2: invalid element parameters.")
                                          .arg(roleName)
                                          .arg(serial)
                                    : addError);
        }
        return id;
    };

    const double cableStiffness = options.cableElasticModulus * options.cableArea;
    const double cableRhoOverE = options.cableElasticModulus > 0.0 ? options.cableDensity / options.cableElasticModulus : 0.0;
    const double strutStiffness = options.strutElasticModulus * options.strutArea;
    const double strutRhoOverE = options.strutElasticModulus > 0.0 ? options.strutDensity / options.strutElasticModulus : 0.0;

    // 分组按圈由内向外编号，冠顶为第 0 圈：脊索、斜索取外端所在圈，环索、撑杆取本圈，冠顶撑杆单列。
    std::map<int, std::vector<int>> ridgeByRing;
    std::map<int, std::vector<int>> diagonalByRing;
    std::map<int, std::vector<int>> hoopByRing;
    std::map<int, std::vector<int>> strutByRing;
    int centerStrutId = 0;

    int ridgeSerial = 1;
    if (isSunflower) {
        for (int sector = 0; sector < options.sectorCount; ++sector) {
            ridgeByRing[1].push_back(addLine(QStringLiteral("Ridge Cable"),
                    upper[0][0],
                    upper[1][static_cast<std::size_t>(sector)],
                    0,
                    cableStiffness,
                    0.0,
                    options.ridgeCableForce,
                    cableRhoOverE,
                    ridgeSerial++,
                    &result.ridgeCableElementIds));
        }
        for (int ring = 1; ring < options.ringCount; ++ring) {
            const double innerOffset = sunflowerRingOffset(ring);
            const double outerOffset = sunflowerRingOffset(ring + 1);
            for (int sector = 0; sector < options.sectorCount; ++sector) {
                const auto [firstOuter, secondOuter] =
                    staggeredOuterSectors(sector, innerOffset, outerOffset, options.sectorCount);
                ridgeByRing[ring + 1].push_back(addLine(QStringLiteral("Ridge Cable"),
                        upper[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)],
                        upper[static_cast<std::size_t>(ring + 1)][static_cast<std::size_t>(firstOuter)],
                        0,
                        cableStiffness,
                        0.0,
                        options.ridgeCableForce,
                        cableRhoOverE,
                        ridgeSerial++,
                        &result.ridgeCableElementIds));
                ridgeByRing[ring + 1].push_back(addLine(QStringLiteral("Ridge Cable"),
                        upper[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)],
                        upper[static_cast<std::size_t>(ring + 1)][static_cast<std::size_t>(secondOuter)],
                        0,
                        cableStiffness,
                        0.0,
                        options.ridgeCableForce,
                        cableRhoOverE,
                        ridgeSerial++,
                        &result.ridgeCableElementIds));
            }
        }
        const double lastUpperOffset = sunflowerRingOffset(options.ringCount);
        const double boundaryOffset = sunflowerRingOffset(options.ringCount + 1);
        for (int sector = 0; sector < options.sectorCount; ++sector) {
            const auto [firstBoundary, secondBoundary] =
                staggeredOuterSectors(sector, lastUpperOffset, boundaryOffset, options.sectorCount);
            ridgeByRing[options.ringCount + 1].push_back(addLine(QStringLiteral("Ridge Cable"),
                    upper[static_cast<std::size_t>(options.ringCount)][static_cast<std::size_t>(sector)],
                    boundary[static_cast<std::size_t>(firstBoundary)],
                    0,
                    cableStiffness,
                    0.0,
                    options.ridgeCableForce,
                    cableRhoOverE,
                    ridgeSerial++,
                    &result.ridgeCableElementIds));
            ridgeByRing[options.ringCount + 1].push_back(addLine(QStringLiteral("Ridge Cable"),
                    upper[static_cast<std::size_t>(options.ringCount)][static_cast<std::size_t>(sector)],
                    boundary[static_cast<std::size_t>(secondBoundary)],
                    0,
                    cableStiffness,
                    0.0,
                    options.ridgeCableForce,
                    cableRhoOverE,
                    ridgeSerial++,
                    &result.ridgeCableElementIds));
        }
    } else {
        for (int sector = 0; sector < options.sectorCount; ++sector) {
            ridgeByRing[1].push_back(addLine(QStringLiteral("Ridge Cable"),
                    upper[0][0],
                    upper[1][static_cast<std::size_t>(sector)],
                    0,
                    cableStiffness,
                    0.0,
                    options.ridgeCableForce,
                    cableRhoOverE,
                    ridgeSerial++,
                    &result.ridgeCableElementIds));
            for (int ring = 1; ring < options.ringCount; ++ring) {
                ridgeByRing[ring + 1].push_back(addLine(QStringLiteral("Ridge Cable"),
                        upper[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)],
                        upper[static_cast<std::size_t>(ring + 1)][static_cast<std::size_t>(sector)],
                        0,
                        cableStiffness,
                        0.0,
                        options.ridgeCableForce,
                        cableRhoOverE,
                        ridgeSerial++,
                        &result.ridgeCableElementIds));
            }
        }
    }

    int hoopSerial = 1;
    const int maxHoopRing = isSunflower ? options.ringCount : lowerRingCount;
    for (int ring = 1; ring <= maxHoopRing; ++ring) {
        for (int sector = 0; sector < options.sectorCount; ++sector) {
            const int next = (sector + 1) % options.sectorCount;
            hoopByRing[ring].push_back(addLine(QStringLiteral("Hoop Cable"),
                    lower[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)],
                    lower[static_cast<std::size_t>(ring)][static_cast<std::size_t>(next)],
                    0,
                    cableStiffness,
                    0.0,
                    options.hoopCableForce,
                    cableRhoOverE,
                    hoopSerial++,
                    &result.hoopCableElementIds));
        }
    }

    int strutSerial = 1;
    if (isSunflower) {
        centerStrutId = addLine(QStringLiteral("Strut"),
                upper[0][0],
                lower[0][0],
                1,
                strutStiffness,
                0.0,
                0.0,
                strutRhoOverE,
                strutSerial++,
                &result.strutElementIds);
    } else {
        centerStrutId = addLine(QStringLiteral("Strut"),
                upper[0][0],
                lower[0][0],
                1,
                strutStiffness,
                0.0,
                0.0,
                strutRhoOverE,
                strutSerial++,
                &result.strutElementIds);
    }
    const int maxStrutRing = isSunflower ? options.ringCount : options.ringCount - 1;
    for (int ring = 1; ring <= maxStrutRing; ++ring) {
        for (int sector = 0; sector < options.sectorCount; ++sector) {
            strutByRing[ring].push_back(addLine(QStringLiteral("Strut"),
                    upper[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)],
                    lower[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)],
                    1,
                    strutStiffness,
                    0.0,
                    0.0,
                    strutRhoOverE,
                    strutSerial++,
                    &result.strutElementIds));
        }
    }

    int diagonalSerial = 1;
    if (isSunflower) {
        for (int sector = 0; sector < options.sectorCount; ++sector) {
            const auto [firstOuter, secondOuter] = staggeredOuterSectors(
                sector,
                0.0,
                sunflowerRingOffset(1),
                options.sectorCount);
            diagonalByRing[1].push_back(addLine(QStringLiteral("Oblique Cable"),
                    lower[0][0],
                    upper[1][static_cast<std::size_t>(firstOuter)],
                    0,
                    cableStiffness,
                    0.0,
                    options.diagonalCableForce,
                    cableRhoOverE,
                    diagonalSerial++,
                    &result.diagonalCableElementIds));
            diagonalByRing[1].push_back(addLine(QStringLiteral("Oblique Cable"),
                    lower[0][0],
                    upper[1][static_cast<std::size_t>(secondOuter)],
                    0,
                    cableStiffness,
                    0.0,
                    options.diagonalCableForce,
                    cableRhoOverE,
                    diagonalSerial++,
                    &result.diagonalCableElementIds));
        }
        for (int ring = 1; ring <= options.ringCount; ++ring) {
            const double innerOffset = sunflowerRingOffset(ring);
            const double outerOffset = ring < options.ringCount
                                           ? sunflowerRingOffset(ring + 1)
                                           : sunflowerRingOffset(options.ringCount + 1);
            for (int sector = 0; sector < options.sectorCount; ++sector) {
                const auto [firstOuter, secondOuter] = staggeredOuterSectors(
                    sector,
                    innerOffset,
                    outerOffset,
                    options.sectorCount);
                const int firstTarget = ring < options.ringCount
                                            ? upper[static_cast<std::size_t>(ring + 1)][static_cast<std::size_t>(firstOuter)]
                                            : boundary[static_cast<std::size_t>(firstOuter)];
                const int secondTarget = ring < options.ringCount
                                             ? upper[static_cast<std::size_t>(ring + 1)][static_cast<std::size_t>(secondOuter)]
                                             : boundary[static_cast<std::size_t>(secondOuter)];
                diagonalByRing[ring + 1].push_back(addLine(QStringLiteral("Oblique Cable"),
                        lower[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)],
                        firstTarget,
                        0,
                        cableStiffness,
                        0.0,
                        options.diagonalCableForce,
                        cableRhoOverE,
                        diagonalSerial++,
                        &result.diagonalCableElementIds));
                diagonalByRing[ring + 1].push_back(addLine(QStringLiteral("Oblique Cable"),
                        lower[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)],
                        secondTarget,
                        0,
                        cableStiffness,
                        0.0,
                        options.diagonalCableForce,
                        cableRhoOverE,
                        diagonalSerial++,
                        &result.diagonalCableElementIds));
            }
        }
    } else {
        for (int sector = 0; sector < options.sectorCount; ++sector) {
            diagonalByRing[1].push_back(addLine(QStringLiteral("Diagonal Cable"),
                    lower[0][0],
                    upper[1][static_cast<std::size_t>(sector)],
                    0,
                    cableStiffness,
                    0.0,
                    options.diagonalCableForce,
                    cableRhoOverE,
                    diagonalSerial++,
                    &result.diagonalCableElementIds));
        }
        const int maxDiagonalInnerRing = std::min(lowerRingCount, options.ringCount - 1);
        for (int ring = 1; ring <= maxDiagonalInnerRing; ++ring) {
            for (int sector = 0; sector < options.sectorCount; ++sector) {
                const int outer = ring + 1;
                const int outerTarget = upper[static_cast<std::size_t>(outer)][static_cast<std::size_t>(sector)];
                diagonalByRing[outer].push_back(addLine(QStringLiteral("Diagonal Cable"),
                        lower[static_cast<std::size_t>(ring)][static_cast<std::size_t>(sector)],
                        outerTarget,
                        0,
                        cableStiffness,
                        0.0,
                        options.diagonalCableForce,
                        cableRhoOverE,
                        diagonalSerial++,
                        &result.diagonalCableElementIds));
            }
        }
    }

    std::vector<int> boundaryLoop;
    boundaryLoop.reserve(static_cast<std::size_t>(options.sectorCount));
    for (int sector = 0; sector < options.sectorCount; ++sector) {
        const int subnodeId = isSunflower
                                  ? boundary[static_cast<std::size_t>(sector)]
                                  : upper[static_cast<std::size_t>(options.ringCount)][static_cast<std::size_t>(sector)];
        if (subnodeId > 0) {
            boundaryLoop.push_back(subnodeId);
        }
    }

    const bool wantSupports =
        options.includeSupports && options.supportMode.trimmed().toLower() != QStringLiteral("none");
    TemplateMemberGroups beamGroups(QStringLiteral("beams"));
    if (options.includeRingBeam) {
        // 边界环节点作为环梁内弦；支座（如需要）移到环梁下弦。
        RingBeamProfile profile = options.ringBeam;
        if (profile.name.trimmed().isEmpty()) {
            profile.name = QStringLiteral("%1 Ring Beam").arg(options.name);
        }
        profile.includeSupports = wantSupports;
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
        } else {
            appendCreationError(attach.message);
        }
    } else if (wantSupports) {
        std::set<int> supportedSubnodes;
        for (int subnodeId : boundaryLoop) {
            if (subnodeId <= 0 || !supportedSubnodes.insert(subnodeId).second) {
                continue;
            }
            const int constraintId = model.addSupportConstraint(
                QStringLiteral("%1 Boundary Support %2").arg(options.name).arg(subnodeId),
                subnodeId,
                {true, true, true},
                QVector3D(0.0f, 0.0f, 0.0f));
            if (constraintId > 0) {
                result.supportConstraintIds.push_back(constraintId);
            }
        }
    }

    const int cableCount = static_cast<int>(result.ridgeCableElementIds.size()
                                           + result.hoopCableElementIds.size()
                                           + result.diagonalCableElementIds.size());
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
    applyLineSection(result.ridgeCableElementIds,
                     options.cableSectionLibraryKind,
                     options.cableSectionName,
                     options.cableSectionParameters);
    applyLineSection(result.hoopCableElementIds,
                     options.cableSectionLibraryKind,
                     options.cableSectionName,
                     options.cableSectionParameters);
    applyLineSection(result.diagonalCableElementIds,
                     options.cableSectionLibraryKind,
                     options.cableSectionName,
                     options.cableSectionParameters);
    applyLineSection(result.strutElementIds,
                     options.strutSectionLibraryKind,
                     options.strutSectionName,
                     options.strutSectionParameters);
    result.ok = creationErrors.empty()
                && !result.subnodeIds.empty()
                && cableCount > 0
                && !result.strutElementIds.empty();
    result.message = result.ok
                         ? QStringLiteral("Cable dome template created.")
                         : (creationErrors.empty()
                                ? QStringLiteral("No valid cable dome members were created.")
                                : creationErrors.front());
    TemplateMemberGroups elementGroups(QStringLiteral("elements"));
    for (const auto& [family, byRing] : {std::pair{QStringLiteral("脊索"), &ridgeByRing},
                                         std::pair{QStringLiteral("斜索"), &diagonalByRing},
                                         std::pair{QStringLiteral("环索"), &hoopByRing},
                                         std::pair{QStringLiteral("撑杆"), &strutByRing}}) {
        for (const auto& [ring, ids] : *byRing) {
            elementGroups.add(QStringLiteral("%1%2").arg(family).arg(ring), ids);
        }
    }
    elementGroups.add(QStringLiteral("中心撑杆"), centerStrutId);
    QJsonArray groupSummary;
    elementGroups.apply(model, &groupSummary);
    beamGroups.apply(model, &groupSummary);
    result.data.insert(QStringLiteral("groups"), groupSummary);
    if (result.ok && options.equilibriumMode != CableEquilibriumMode::None) {
        // 边界环节点按刚性边界锚固（支座或环梁内弦都在这里）。
        CableTemplateEquilibriumRequest request;
        request.mode = options.equilibriumMode;
        request.families = {{QStringLiteral("ridge"), result.ridgeCableElementIds},
                            {QStringLiteral("hoop"), result.hoopCableElementIds},
                            {QStringLiteral("diagonal"), result.diagonalCableElementIds},
                            {QStringLiteral("strut"), result.strutElementIds}};
        request.anchorSubnodeIds = boundaryLoop;
        request.symmetry = CableTemplateSymmetry::Rotational;
        request.maxCableForce = options.maxCableForce;
        result.equilibrium = solveCableTemplateEquilibrium(model, request);
    }
    result.data.insert(QStringLiteral("template"), QStringLiteral("cable_dome"));
    result.data.insert(QStringLiteral("type"), options.type);
    result.data.insert(QStringLiteral("name"), options.name);
    result.data.insert(QStringLiteral("span"), options.span);
    result.data.insert(QStringLiteral("rise"), options.rise);
    result.data.insert(QStringLiteral("ringCount"), options.ringCount);
    result.data.insert(QStringLiteral("sectorCount"), options.sectorCount);
    result.data.insert(QStringLiteral("strutDrop"), options.strutDrop);
    result.data.insert(QStringLiteral("centerStrutDrop"), options.centerStrutDrop);
    QJsonArray ringStrutDropsJson;
    for (double value : options.ringStrutDrops) {
        ringStrutDropsJson.push_back(value);
    }
    result.data.insert(QStringLiteral("ringStrutDrops"), ringStrutDropsJson);
    QJsonArray strutDropsJson;
    for (double value : options.strutDrops) {
        strutDropsJson.push_back(value);
    }
    result.data.insert(QStringLiteral("strutDrops"), strutDropsJson);
    result.data.insert(QStringLiteral("initialForce"), options.initialForce);
    result.data.insert(QStringLiteral("ridgeCableForce"), options.ridgeCableForce);
    result.data.insert(QStringLiteral("hoopCableForce"), options.hoopCableForce);
    result.data.insert(QStringLiteral("diagonalCableForce"), options.diagonalCableForce);
    result.data.insert(QStringLiteral("cableSectionLibraryKind"), options.cableSectionLibraryKind);
    result.data.insert(QStringLiteral("cableSectionName"), options.cableSectionName);
    result.data.insert(QStringLiteral("cableSectionParameters"), options.cableSectionParameters);
    result.data.insert(QStringLiteral("strutSectionLibraryKind"), options.strutSectionLibraryKind);
    result.data.insert(QStringLiteral("strutSectionName"), options.strutSectionName);
    result.data.insert(QStringLiteral("strutSectionParameters"), options.strutSectionParameters);
    result.data.insert(QStringLiteral("equilibriumMode"), cableEquilibriumModeKey(options.equilibriumMode));
    result.data.insert(QStringLiteral("maxCableForce"), options.maxCableForce);
    if (result.equilibrium.attempted()) {
        result.data.insert(QStringLiteral("equilibrium"), result.equilibrium.toJson());
    }
    result.data.insert(QStringLiteral("nodeCount"), static_cast<int>(result.nodeIds.size()));
    result.data.insert(QStringLiteral("subnodeCount"), static_cast<int>(result.subnodeIds.size()));
    result.data.insert(QStringLiteral("cableElementCount"), cableCount);
    result.data.insert(QStringLiteral("ridgeCableCount"), static_cast<int>(result.ridgeCableElementIds.size()));
    result.data.insert(QStringLiteral("hoopCableCount"), static_cast<int>(result.hoopCableElementIds.size()));
    result.data.insert(QStringLiteral("diagonalCableCount"), static_cast<int>(result.diagonalCableElementIds.size()));
    result.data.insert(QStringLiteral("strutElementCount"), static_cast<int>(result.strutElementIds.size()));
    result.data.insert(QStringLiteral("supportCount"), static_cast<int>(result.supportConstraintIds.size()));
    result.data.insert(QStringLiteral("includeRingBeam"), options.includeRingBeam);
    result.data.insert(QStringLiteral("ringBeamNodeCount"), static_cast<int>(result.ringBeamNodeIds.size()));
    result.data.insert(QStringLiteral("ringBeamBeamElementCount"), static_cast<int>(result.ringBeamBeamElementIds.size()));
    result.data.insert(QStringLiteral("createdRingBeamNodeIds"), idsToJson(result.ringBeamNodeIds));
    result.data.insert(QStringLiteral("createdRingBeamBeamElementIds"), idsToJson(result.ringBeamBeamElementIds));
    result.data.insert(QStringLiteral("createdNodeIds"), idsToJson(result.nodeIds));
    result.data.insert(QStringLiteral("createdSubnodeIds"), idsToJson(result.subnodeIds));
    result.data.insert(QStringLiteral("createdRidgeCableElementIds"), idsToJson(result.ridgeCableElementIds));
    result.data.insert(QStringLiteral("createdHoopCableElementIds"), idsToJson(result.hoopCableElementIds));
    result.data.insert(QStringLiteral("createdDiagonalCableElementIds"), idsToJson(result.diagonalCableElementIds));
    result.data.insert(QStringLiteral("createdStrutElementIds"), idsToJson(result.strutElementIds));
    result.data.insert(QStringLiteral("createdSupportConstraintIds"), idsToJson(result.supportConstraintIds));
    if (!creationErrors.empty()) {
        QJsonArray errors;
        for (const QString& error : creationErrors) {
            errors.push_back(error);
        }
        result.data.insert(QStringLiteral("errors"), errors);
    }
    return result;
}

} // namespace gt::templates
