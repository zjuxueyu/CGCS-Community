#include <QCoreApplication>
#include "templates/InflatableCapsuleTemplateService.h"

#include "templates/TemplateMemberGroups.h"

#include <QJsonArray>
#include <QVector3D>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <set>
#include <vector>

namespace gt::templates {
namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kMinPositive = 1.0e-9;
constexpr int kHalfCapsuleK6SegmentsPerCapDivision = 3;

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

bool containsAny(const QJsonObject& object,
                 const QString& primaryKey,
                 std::initializer_list<QString> aliases = {}) {
    if (object.contains(primaryKey)) {
        return true;
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return true;
        }
    }
    return false;
}

double positiveOr(double value, double fallback) {
    return value > 0.0 && std::isfinite(value) ? value : fallback;
}

struct CapsuleRing {
    double x = 0.0;
    double radius = 0.0;
    double surfaceS = 0.0;
    int segments = 0;
    std::vector<int> subnodeIds;
};

QVector3D capsulePoint(double x, double radius, int j, int circumferentialDivisions) {
    const double theta = 2.0 * kPi * static_cast<double>(j) / circumferentialDivisions;
    return QVector3D(static_cast<float>(x),
                     static_cast<float>(radius * std::cos(theta)),
                     static_cast<float>(radius * std::sin(theta)));
}

QVector3D halfCapsulePoint(double x, double radius, int j, int circumferentialDivisions) {
    const double theta = kPi * static_cast<double>(j) / circumferentialDivisions;
    return QVector3D(static_cast<float>(x),
                     static_cast<float>(radius * std::cos(theta)),
                     static_cast<float>(radius * std::sin(theta)));
}

bool isPoleRing(const CapsuleRing& ring) {
    return ring.subnodeIds.size() == 1;
}

int halfCapsuleRingSegments(double ringRadius, double capsuleRadius, int maxSegments) {
    if (!(ringRadius > 0.0) || !(capsuleRadius > 0.0) || maxSegments <= 0) {
        return 0;
    }
    const double ratio = std::clamp(ringRadius / capsuleRadius, 0.0, 1.0);
    return std::clamp(static_cast<int>(std::ceil(static_cast<double>(maxSegments) * ratio)), 2, maxSegments);
}

int cutAwareCapRingSegments(int capRingIndex,
                            int capDivisions,
                            int sectorCount,
                            int circumferentialDivisions) {
    const int sectors = std::max(2, sectorCount);
    const int maxSegments = std::max(sectors, circumferentialDivisions);
    const int sectorMultipleCount = std::max(1, maxSegments / sectors);
    const int ring = std::clamp(capRingIndex, 1, std::max(1, capDivisions));
    const int multiple = std::clamp(
        static_cast<int>(std::ceil(static_cast<double>(sectorMultipleCount) * static_cast<double>(ring)
                                   / static_cast<double>(std::max(1, capDivisions)))),
        1,
        sectorMultipleCount);
    return sectors * multiple;
}

// Segment count of the left/right cap ring capRingIndex (1 = next to the pole).
int capRingSegments(const InflatableCapsuleTemplateOptions& options, int capRingIndex) {
    if (!options.halfCapsule) {
        return options.circumferentialDivisions;
    }
    if (!options.cutAwareCapMesh) {
        return kHalfCapsuleK6SegmentsPerCapDivision * capRingIndex;
    }
    return cutAwareCapRingSegments(capRingIndex,
                                   options.capDivisions,
                                   options.capSectorCount,
                                   options.circumferentialDivisions);
}

void appendUnique(std::vector<int>* values, int id) {
    if (values == nullptr || id <= 0) {
        return;
    }
    if (std::find(values->begin(), values->end(), id) == values->end()) {
        values->push_back(id);
    }
}

std::vector<int> closedRingPath(const CapsuleRing& ring) {
    std::vector<int> path = ring.subnodeIds;
    if (path.size() >= 2) {
        path.push_back(path.front());
    }
    return path;
}

double capsuleVolume(double cylinderLength, double radius) {
    return kPi * radius * radius * cylinderLength + 4.0 * kPi * radius * radius * radius / 3.0;
}

double halfCapsuleVolume(double cylinderLength, double radius) {
    return 0.5 * capsuleVolume(cylinderLength, radius);
}

int gcdInt(int a, int b) {
    a = std::abs(a);
    b = std::abs(b);
    while (b != 0) {
        const int r = a % b;
        a = b;
        b = r;
    }
    return a == 0 ? 1 : a;
}

int lcmCapped(int a, int b, int cap) {
    if (a <= 0 || b <= 0) {
        return std::max(1, std::max(a, b));
    }
    const int gcd = gcdInt(a, b);
    const long long value = static_cast<long long>(a / gcd) * static_cast<long long>(b);
    return value > cap ? cap + 1 : static_cast<int>(value);
}

int nextMultipleAtLeast(int value, int divisor, int cap) {
    if (divisor <= 1) {
        return value;
    }
    const int adjusted = ((value + divisor - 1) / divisor) * divisor;
    return adjusted <= cap ? adjusted : value;
}

int reflectedIndex(int value, int maxIndex) {
    if (maxIndex <= 0) {
        return 0;
    }
    const int period = 2 * maxIndex;
    int wrapped = value % period;
    if (wrapped < 0) {
        wrapped += period;
    }
    return wrapped <= maxIndex ? wrapped : period - wrapped;
}

int divisionsFromTargetLength(double spanLength, double targetLength, int minDivisions, int maxDivisions) {
    if (!(spanLength > 0.0) || !(targetLength > 0.0) || !std::isfinite(targetLength)) {
        return minDivisions;
    }
    return std::clamp(static_cast<int>(std::ceil(spanLength / targetLength)), minDivisions, maxDivisions);
}

int targetElementCountFromMeshDensity(const QString& density) {
    const QString normalized = density.trimmed().toLower();
    if (normalized == QStringLiteral("coarse") || normalized == QStringLiteral("粗")) {
        return 2500;
    }
    if (normalized == QStringLiteral("fine") || normalized == QStringLiteral("细")) {
        return 10000;
    }
    if (normalized == QStringLiteral("very_fine") || normalized == QStringLiteral("veryfine")
        || normalized == QStringLiteral("extra_fine") || normalized == QStringLiteral("很细")
        || normalized == QStringLiteral("超细")) {
        return 20000;
    }
    if (normalized == QStringLiteral("normal") || normalized == QStringLiteral("medium")
        || normalized == QStringLiteral("中等") || normalized == QStringLiteral("默认")) {
        return 5000;
    }
    return 0;
}

void applyTargetElementCountDivisions(InflatableCapsuleTemplateOptions* options, int targetElementCount) {
    if (options == nullptr || targetElementCount <= 0) {
        return;
    }
    const double capMeridianLength = 0.5 * kPi * options->radius;
    const double totalMeridianLength = 2.0 * capMeridianLength + options->cylinderLength;
    const double circumferentialSpan = (options->halfCapsule ? kPi : 2.0 * kPi) * options->radius;
    if (!(totalMeridianLength > 0.0) || !(circumferentialSpan > 0.0)) {
        return;
    }

    const int target = std::clamp(targetElementCount, 500, 100000);
    if (options->halfCapsule) {
        int bestCapDivisions = options->capDivisions;
        int bestAxialDivisions = options->axialDivisions;
        int bestCircumferentialDivisions = options->circumferentialDivisions;
        int bestError = std::numeric_limits<int>::max();
        for (int capDivisions = 2; capDivisions <= 60; ++capDivisions) {
            const int circumferentialDivisions = kHalfCapsuleK6SegmentsPerCapDivision * capDivisions;
            if (circumferentialDivisions > 360) {
                break;
            }
            const int axialDivisions = std::clamp(
                static_cast<int>(std::ceil(options->cylinderLength * static_cast<double>(capDivisions)
                                           / std::max(capMeridianLength, kMinPositive))),
                1,
                240);
            const int estimatedElements = 2 * kHalfCapsuleK6SegmentsPerCapDivision * capDivisions * capDivisions
                                          + 2 * axialDivisions * circumferentialDivisions;
            const int error = std::abs(estimatedElements - target);
            if (error < bestError) {
                bestError = error;
                bestCapDivisions = capDivisions;
                bestAxialDivisions = axialDivisions;
                bestCircumferentialDivisions = circumferentialDivisions;
            }
        }
        if (!options->explicitCapDivisions) {
            options->capDivisions = bestCapDivisions;
        }
        if (!options->explicitAxialDivisions) {
            options->axialDivisions = bestAxialDivisions;
        }
        if (!options->explicitCircumferentialDivisions) {
            options->circumferentialDivisions =
                kHalfCapsuleK6SegmentsPerCapDivision * options->capDivisions;
        }
        return;
    }

    const int autoMeridianDivisions =
        std::clamp(static_cast<int>(std::ceil(std::sqrt(static_cast<double>(target) * totalMeridianLength
                                                        / (2.0 * circumferentialSpan)))),
                   4,
                   480);
    const int autoCircumferentialDivisions =
        std::clamp(static_cast<int>(std::ceil(std::sqrt(static_cast<double>(target) * circumferentialSpan
                                                        / (2.0 * totalMeridianLength)))),
                   options->halfCapsule ? 8 : 12,
                   360);
    const int autoCapDivisions =
        std::clamp(static_cast<int>(std::ceil(static_cast<double>(autoMeridianDivisions)
                                             * capMeridianLength / totalMeridianLength)),
                   2,
                   120);
    const int autoAxialDivisions =
        std::clamp(static_cast<int>(std::ceil(static_cast<double>(autoMeridianDivisions)
                                             * std::max(options->cylinderLength, options->targetMeridianMeshLength)
                                             / totalMeridianLength)),
                   1,
                   240);

    if (!options->explicitCapDivisions) {
        options->capDivisions = autoCapDivisions;
    }
    if (!options->explicitAxialDivisions) {
        options->axialDivisions = autoAxialDivisions;
    }
    if (!options->explicitCircumferentialDivisions) {
        options->circumferentialDivisions = autoCircumferentialDivisions;
    }
}

} // namespace

InflatableCapsuleTemplateOptions inflatableCapsuleTemplateOptionsFromJson(const QJsonObject& parameters) {
    InflatableCapsuleTemplateOptions options;
    options.name = parameters.value(QStringLiteral("name")).toString(options.name).trimmed();
    if (options.name.isEmpty()) {
        options.name = QStringLiteral("半胶囊型充气膜");
    }

    options.halfCapsule = jsonBool(parameters, QStringLiteral("halfCapsule"), options.halfCapsule, {QStringLiteral("buildingHalfCapsule"), QStringLiteral("semiCapsule")});
    options.length = jsonDouble(parameters, QStringLiteral("length"), options.length, {QStringLiteral("totalLength"), QStringLiteral("span")});
    options.radius = jsonDouble(parameters, QStringLiteral("radius"), options.radius, {QStringLiteral("r")});
    options.cylinderLength = jsonDouble(parameters, QStringLiteral("cylinderLength"), options.cylinderLength, {QStringLiteral("straightLength")});
    options.meshDensity = parameters.value(QStringLiteral("meshDensity")).toString(options.meshDensity).trimmed();
    options.targetMeshLength = jsonDouble(parameters, QStringLiteral("targetMeshLength"), options.targetMeshLength, {QStringLiteral("meshSize"), QStringLiteral("membraneMeshSize"), QStringLiteral("targetEdgeLength")});
    options.targetMeridianMeshLength = jsonDouble(parameters, QStringLiteral("targetMeridianMeshLength"), options.targetMeridianMeshLength, {QStringLiteral("targetAxialMeshLength"), QStringLiteral("meridianMeshSize"), QStringLiteral("axialMeshSize")});
    options.targetCircumferentialMeshLength = jsonDouble(parameters, QStringLiteral("targetCircumferentialMeshLength"), options.targetCircumferentialMeshLength, {QStringLiteral("circumferentialMeshSize"), QStringLiteral("hoopMeshSize")});
    options.targetMembraneElementCount = jsonInt(parameters, QStringLiteral("targetMembraneElementCount"), options.targetMembraneElementCount, {QStringLiteral("targetElementCount"), QStringLiteral("targetMembraneElements"), QStringLiteral("membraneElementTarget")});
    options.explicitAxialDivisions = containsAny(parameters, QStringLiteral("axialDivisions"), {QStringLiteral("cylinderDivisions"), QStringLiteral("lengthDivisions")});
    options.explicitCapDivisions = containsAny(parameters, QStringLiteral("capDivisions"), {QStringLiteral("hemisphereDivisions")});
    options.explicitCircumferentialDivisions = containsAny(parameters, QStringLiteral("circumferentialDivisions"), {QStringLiteral("circumDivisions"), QStringLiteral("segments")});
    options.axialDivisions = jsonInt(parameters, QStringLiteral("axialDivisions"), options.axialDivisions, {QStringLiteral("cylinderDivisions"), QStringLiteral("lengthDivisions")});
    options.capDivisions = jsonInt(parameters, QStringLiteral("capDivisions"), options.capDivisions, {QStringLiteral("hemisphereDivisions")});
    options.circumferentialDivisions = jsonInt(parameters, QStringLiteral("circumferentialDivisions"), options.circumferentialDivisions, {QStringLiteral("circumDivisions"), QStringLiteral("segments")});
    options.cutAwareCapMesh = jsonBool(parameters,
                                       QStringLiteral("cutAwareCapMesh"),
                                       options.cutAwareCapMesh,
                                       {QStringLiteral("cutFriendlyCapMesh"), QStringLiteral("cuttingAwareCapMesh")});
    options.capSectorCount = jsonInt(parameters,
                                     QStringLiteral("capSectorCount"),
                                     options.capSectorCount,
                                     {QStringLiteral("capCutSectorCount"), QStringLiteral("hemisphereSectorCount")});

    options.membraneE = jsonDouble(parameters, QStringLiteral("membraneE"), options.membraneE, {QStringLiteral("E"), QStringLiteral("elasticModulus")});
    options.membraneThickness = jsonDouble(parameters, QStringLiteral("membraneThickness"), options.membraneThickness, {QStringLiteral("thickness")});
    options.membranePoissonRatio = jsonDouble(parameters, QStringLiteral("membranePoissonRatio"), options.membranePoissonRatio, {QStringLiteral("poissonRatio")});
    options.membraneDensity = jsonDouble(parameters, QStringLiteral("membraneDensity"), options.membraneDensity, {QStringLiteral("density")});

    options.createInflationLoad = jsonBool(parameters, QStringLiteral("createInflationLoad"), options.createInflationLoad, {QStringLiteral("includeInflationLoad")});
    options.pressureMode = parameters.value(QStringLiteral("pressureMode")).toString(options.pressureMode).trimmed().toLower();
    options.initialGaugePressure = jsonDouble(parameters, QStringLiteral("initialGaugePressure"), options.initialGaugePressure, {QStringLiteral("pressure"), QStringLiteral("gaugePressure")});
    const QString pressureUnit = parameters.value(QStringLiteral("pressureUnit")).toString().trimmed().toLower();
    if (pressureUnit == QStringLiteral("kpa")) {
        options.initialGaugePressure *= 1000.0;
    }
    options.externalPressure = jsonDouble(parameters, QStringLiteral("externalPressure"), options.externalPressure);
    options.gasTemperature = jsonDouble(parameters, QStringLiteral("gasTemperature"), options.gasTemperature);
    options.volumeRegularization = jsonDouble(parameters, QStringLiteral("volumeRegularization"), options.volumeRegularization);
    options.reversePressureDirection = jsonBool(parameters, QStringLiteral("reversePressureDirection"), options.reversePressureDirection, {QStringLiteral("reverseDirection")});

    options.includeSupports = jsonBool(parameters, QStringLiteral("includeSupports"), options.includeSupports);
    options.supportMode = parameters.value(QStringLiteral("supportMode")).toString(options.supportMode).trimmed().toLower();

    options.includeHoopCables = jsonBool(parameters, QStringLiteral("includeHoopCables"), options.includeHoopCables, {QStringLiteral("hoopCables")});
    options.includeLongitudinalCables = jsonBool(parameters, QStringLiteral("includeLongitudinalCables"), options.includeLongitudinalCables, {QStringLiteral("longitudinalCables"), QStringLiteral("meridianCables")});
    options.includeHelicalCables = jsonBool(parameters, QStringLiteral("includeHelicalCables"), options.includeHelicalCables, {QStringLiteral("helicalCables"), QStringLiteral("crossHelicalCables")});
    options.continuousCables = jsonBool(parameters, QStringLiteral("continuousCables"), options.continuousCables, {QStringLiteral("useContinuousCables"), QStringLiteral("coverCablesContinuous")});
    options.geodesicCables = jsonBool(parameters, QStringLiteral("geodesicCables"), options.geodesicCables, {QStringLiteral("useGeodesicCables"), QStringLiteral("cablesFollowGeodesics")});
    options.alignMeshToCables = jsonBool(parameters, QStringLiteral("alignMeshToCables"), options.alignMeshToCables, {QStringLiteral("meshAlignedToCables"), QStringLiteral("alignCableMesh")});
    options.hoopCableEvery = jsonInt(parameters, QStringLiteral("hoopCableEvery"), options.hoopCableEvery, {QStringLiteral("hoopEvery")});
    options.longitudinalCableCount = jsonInt(parameters, QStringLiteral("longitudinalCableCount"), options.longitudinalCableCount, {QStringLiteral("meridianCableCount")});
    options.helicalCableCount = jsonInt(parameters, QStringLiteral("helicalCableCount"), options.helicalCableCount);
    options.helicalPitchRings = jsonInt(parameters, QStringLiteral("helicalPitchRings"), options.helicalPitchRings, {QStringLiteral("helicalPitch")});
    options.cableForce = jsonDouble(parameters, QStringLiteral("cableForce"), options.cableForce, {QStringLiteral("initialCableForce"), QStringLiteral("prestress")});
    options.hoopCableForce = jsonDouble(parameters, QStringLiteral("hoopCableForce"), options.hoopCableForce);
    options.longitudinalCableForce = jsonDouble(parameters, QStringLiteral("longitudinalCableForce"), options.longitudinalCableForce);
    options.helicalCableForce = jsonDouble(parameters, QStringLiteral("helicalCableForce"), options.helicalCableForce);
    options.cableE = jsonDouble(parameters, QStringLiteral("cableE"), options.cableE, {QStringLiteral("cableElasticModulus")});
    options.cableA = jsonDouble(parameters, QStringLiteral("cableA"), options.cableA, {QStringLiteral("cableArea")});
    options.cableDensity = jsonDouble(parameters, QStringLiteral("cableDensity"), options.cableDensity);
    options.cableSectionLibraryKind =
        parameters.value(QStringLiteral("cableSectionLibraryKind"))
            .toString(parameters.value(QStringLiteral("cableSectionKind")).toString()).trimmed().toLower();
    options.cableSectionName = parameters.value(QStringLiteral("cableSectionName")).toString().trimmed();
    options.cableSectionParameters = parameters.value(QStringLiteral("cableSectionParameters")).toObject();
    return options;
}

InflatableCapsuleTemplateOptions resolvedInflatableCapsuleOptions(const InflatableCapsuleTemplateOptions& inputOptions) {
    InflatableCapsuleTemplateOptions options = inputOptions;
    options.radius = positiveOr(options.radius, 3.0);
    options.length = positiveOr(options.length, 2.0 * options.radius + 1.0);
    if (!(options.cylinderLength > 0.0)) {
        options.cylinderLength = std::max(0.0, options.length - 2.0 * options.radius);
    }
    options.length = options.cylinderLength + 2.0 * options.radius;
    const bool hasTargetMeshLength = options.targetMeshLength > 0.0
                                     || options.targetMeridianMeshLength > 0.0
                                     || options.targetCircumferentialMeshLength > 0.0;
    if (!hasTargetMeshLength) {
        const int densityTargetElementCount = targetElementCountFromMeshDensity(options.meshDensity);
        if (densityTargetElementCount > 0) {
            options.targetMembraneElementCount = densityTargetElementCount;
        }
        applyTargetElementCountDivisions(&options, options.targetMembraneElementCount);
    }
    if (!(options.targetMeridianMeshLength > 0.0)) {
        options.targetMeridianMeshLength = options.targetMeshLength;
    }
    if (!(options.targetCircumferentialMeshLength > 0.0)) {
        options.targetCircumferentialMeshLength = options.targetMeshLength;
    }
    if (options.targetMeridianMeshLength > 0.0) {
        if (!options.explicitAxialDivisions) {
            options.axialDivisions = divisionsFromTargetLength(std::max(options.cylinderLength, options.targetMeridianMeshLength),
                                                               options.targetMeridianMeshLength,
                                                               1,
                                                               240);
        }
        if (!options.explicitCapDivisions) {
            options.capDivisions = divisionsFromTargetLength(0.5 * kPi * options.radius,
                                                             options.targetMeridianMeshLength,
                                                             2,
                                                             120);
        }
    }
    if (options.targetCircumferentialMeshLength > 0.0 && !options.explicitCircumferentialDivisions) {
        options.circumferentialDivisions = divisionsFromTargetLength((options.halfCapsule ? kPi : 2.0 * kPi) * options.radius,
                                                                     options.targetCircumferentialMeshLength,
                                                                     8,
                                                                     360);
    }
    options.axialDivisions = std::clamp(options.axialDivisions, 1, 240);
    options.capDivisions = std::clamp(options.capDivisions, 2, 120);
    if (options.halfCapsule && !options.explicitCircumferentialDivisions) {
        options.circumferentialDivisions =
            kHalfCapsuleK6SegmentsPerCapDivision * options.capDivisions;
    }
    options.circumferentialDivisions = std::clamp(options.circumferentialDivisions, 8, 360);
    options.capSectorCount = std::clamp(options.capSectorCount, 2, 72);
    if (options.halfCapsule && options.cutAwareCapMesh) {
        options.circumferentialDivisions =
            nextMultipleAtLeast(std::max(options.circumferentialDivisions, options.capSectorCount),
                                options.capSectorCount,
                                360);
    }
    options.membraneE = positiveOr(options.membraneE, 5.0e8);
    options.membraneThickness = positiveOr(options.membraneThickness, 1.0e-3);
    options.membranePoissonRatio = std::clamp(options.membranePoissonRatio, -0.49, 0.49);
    options.membraneDensity = std::max(0.0, options.membraneDensity);
    options.initialGaugePressure = std::max(0.0, options.initialGaugePressure);
    options.externalPressure = positiveOr(options.externalPressure, 101325.0);
    options.gasTemperature = positiveOr(options.gasTemperature, 293.15);
    options.volumeRegularization = std::max(0.0, options.volumeRegularization);
    options.hoopCableEvery = std::clamp(options.hoopCableEvery, 1, 1000);
    options.longitudinalCableCount = std::clamp(options.longitudinalCableCount, 0, options.circumferentialDivisions);
    options.helicalCableCount = std::clamp(options.helicalCableCount, 0, options.circumferentialDivisions);
    options.helicalPitchRings = std::clamp(options.helicalPitchRings, 1, 10000);
    if (options.alignMeshToCables) {
        int requiredDivisor = 1;
        if (options.halfCapsule && options.cutAwareCapMesh) {
            requiredDivisor = lcmCapped(requiredDivisor, options.capSectorCount, 360);
        }
        if (options.includeLongitudinalCables && options.longitudinalCableCount > 0) {
            requiredDivisor = lcmCapped(requiredDivisor, options.longitudinalCableCount, 360);
        }
        if (options.includeHelicalCables && options.helicalCableCount > 0) {
            requiredDivisor = lcmCapped(requiredDivisor, options.helicalCableCount, 360);
            requiredDivisor = lcmCapped(requiredDivisor, options.helicalPitchRings, 360);
        }
        if (requiredDivisor > 1 && requiredDivisor <= 360) {
            options.circumferentialDivisions = nextMultipleAtLeast(options.circumferentialDivisions,
                                                                   requiredDivisor,
                                                                   360);
        }
    }
    options.longitudinalCableCount = std::clamp(options.longitudinalCableCount, 0, options.circumferentialDivisions);
    options.helicalCableCount = std::clamp(options.helicalCableCount, 0, options.circumferentialDivisions);
    options.cableForce = positiveOr(options.cableForce, 5000.0);
    options.hoopCableForce = positiveOr(options.hoopCableForce, options.cableForce);
    options.longitudinalCableForce = positiveOr(options.longitudinalCableForce, options.cableForce);
    options.helicalCableForce = positiveOr(options.helicalCableForce, options.cableForce);
    options.cableE = positiveOr(options.cableE, 1.60e11);
    options.cableA = positiveOr(options.cableA, 8.0e-5);
    options.cableDensity = std::max(0.0, options.cableDensity);
    return options;
}

int estimatedInflatableCapsuleNodeCount(const InflatableCapsuleTemplateOptions& inputOptions) {
    const InflatableCapsuleTemplateOptions options = resolvedInflatableCapsuleOptions(inputOptions);
    const auto ringNodeCount = [&options](int segments) {
        return options.halfCapsule ? segments + 1 : segments;
    };
    // Mirrors the rings createInflatableCapsule() adds: two poles, both caps,
    // the inner cylinder rings and the right equator ring.
    long long count = 2;
    for (int i = 1; i <= options.capDivisions; ++i) {
        count += ringNodeCount(capRingSegments(options, i));
    }
    for (int i = 1; i < options.capDivisions; ++i) {
        count += ringNodeCount(capRingSegments(options, i));
    }
    const int cylinderRingCount = std::max(0, options.axialDivisions - 1)
                                  + (options.cylinderLength > kMinPositive ? 1 : 0);
    count += static_cast<long long>(cylinderRingCount) * ringNodeCount(options.circumferentialDivisions);
    return static_cast<int>(std::min<long long>(count, std::numeric_limits<int>::max()));
}

InflatableCapsuleTemplateResult createInflatableCapsule(gt::model::GuiModel& model,
                                                        const InflatableCapsuleTemplateOptions& inputOptions) {
    const InflatableCapsuleTemplateOptions options = resolvedInflatableCapsuleOptions(inputOptions);

    InflatableCapsuleTemplateResult result;
    const int fullRingCount =
        2 * options.capDivisions + std::max(0, options.axialDivisions - 1);
    const int maxRingNodeCount = options.halfCapsule ? options.circumferentialDivisions + 1 : options.circumferentialDivisions;
    const int estimatedNodes = 2 + fullRingCount * maxRingNodeCount;
    if (estimatedNodes <= 0 || estimatedNodes > 150000) {
        result.message = QStringLiteral("胶囊模板节点数量超出支持范围。");
        return result;
    }

    const double halfCylinder = 0.5 * options.cylinderLength;
    const double leftCenterX = -halfCylinder;
    const double rightCenterX = halfCylinder;

    {
    auto bulkMutation = model.beginBulkMutation();

    std::vector<CapsuleRing> rings;
    rings.reserve(static_cast<std::size_t>(fullRingCount + 2));

    auto addRing = [&](double x, double ringRadius, double surfaceS, const QString& label, int segmentOverride) {
        CapsuleRing ring;
        ring.x = x;
        ring.radius = ringRadius;
        ring.surfaceS = surfaceS;
        ring.segments = segmentOverride > 0
                            ? segmentOverride
                            : (options.halfCapsule
                                   ? halfCapsuleRingSegments(ringRadius, options.radius, options.circumferentialDivisions)
                                   : (ringRadius > options.radius * 1.0e-8 ? options.circumferentialDivisions : 0));
        if (ringRadius <= options.radius * 1.0e-8) {
            const QString nodeName = QStringLiteral("%1 %2").arg(options.name, label);
            const int nodeId = model.addSingleNode(nodeName, QVector3D(static_cast<float>(x), 0.0f, 0.0f), 0.0f);
            if (nodeId > 0) {
                result.nodeIds.push_back(nodeId);
                const auto& nodes = model.generalizedNodes();
                if (!nodes.empty() && nodes.back().id == nodeId && !nodes.back().subnodes.empty()) {
                    ring.subnodeIds.push_back(nodes.back().subnodes.front().id);
                    result.subnodeIds.push_back(nodes.back().subnodes.front().id);
                }
            }
        } else {
            const int ringNodeCount = options.halfCapsule ? ring.segments + 1 : ring.segments;
            ring.subnodeIds.reserve(static_cast<std::size_t>(ringNodeCount));
            for (int j = 0; j < ringNodeCount; ++j) {
                const QString nodeName = QStringLiteral("%1 %2-%3").arg(options.name, label).arg(j + 1);
                const int nodeId = model.addSingleNode(nodeName,
                                                       options.halfCapsule
                                                           ? halfCapsulePoint(x, ringRadius, j, ring.segments)
                                                           : capsulePoint(x, ringRadius, j, ring.segments),
                                                       0.0f);
                if (nodeId > 0) {
                    result.nodeIds.push_back(nodeId);
                    const auto& nodes = model.generalizedNodes();
                    if (!nodes.empty() && nodes.back().id == nodeId && !nodes.back().subnodes.empty()) {
                        ring.subnodeIds.push_back(nodes.back().subnodes.front().id);
                        result.subnodeIds.push_back(nodes.back().subnodes.front().id);
                    }
                }
            }
        }
        rings.push_back(std::move(ring));
    };

    addRing(leftCenterX - options.radius, 0.0, 0.0, QStringLiteral("左端点"), 0);
    for (int i = 1; i <= options.capDivisions; ++i) {
        const double phi = 0.5 * kPi * static_cast<double>(i) / options.capDivisions;
        addRing(leftCenterX - options.radius * std::cos(phi),
                options.radius * std::sin(phi),
                options.radius * phi,
                QCoreApplication::translate("CGCS", "左帽环%1").arg(i),
                capRingSegments(options, i));
    }
    for (int i = 1; i < options.axialDivisions; ++i) {
        const double t = static_cast<double>(i) / options.axialDivisions;
        addRing(leftCenterX + options.cylinderLength * t,
                options.radius,
                0.5 * kPi * options.radius + options.cylinderLength * t,
                QCoreApplication::translate("CGCS", "筒身环%1").arg(i),
                options.circumferentialDivisions);
    }
    if (options.cylinderLength > kMinPositive) {
        addRing(rightCenterX,
                options.radius,
                0.5 * kPi * options.radius + options.cylinderLength,
                QStringLiteral("右赤道环"),
                options.circumferentialDivisions);
    }
    for (int i = options.capDivisions - 1; i >= 1; --i) {
        const double phi = 0.5 * kPi * static_cast<double>(i) / options.capDivisions;
        addRing(rightCenterX + options.radius * std::cos(phi),
                options.radius * std::sin(phi),
                0.5 * kPi * options.radius + options.cylinderLength + options.radius * (0.5 * kPi - phi),
                QCoreApplication::translate("CGCS", "右帽环%1").arg(options.capDivisions - i),
                capRingSegments(options, i));
    }
    const double totalMeridianLength = kPi * options.radius + options.cylinderLength;
    addRing(rightCenterX + options.radius, 0.0, totalMeridianLength, QStringLiteral("右端点"), 0);

    if (rings.size() < 3 || rings.front().subnodeIds.empty() || rings.back().subnodeIds.empty()) {
        result.message = QStringLiteral("胶囊模板节点生成失败。");
        return result;
    }

    auto addMembrane = [&](const std::vector<int>& ids, const QString& name) {
        QString error;
        const int elementId = model.addMembraneElement(name,
                                                       ids,
                                                       1,
                                                       options.membraneE * options.membraneThickness,
                                                       0.0,
                                                       options.membranePoissonRatio,
                                                       {0.0, 0.0, 0.0},
                                                       0.0,
                                                       options.membraneE,
                                                       options.membraneThickness,
                                                       options.membraneDensity,
                                                       &error);
        if (elementId > 0) {
            result.membraneElementIds.push_back(elementId);
        } else if (result.message.isEmpty()) {
            result.message = error.isEmpty() ? QStringLiteral("膜单元创建失败。") : error;
        }
    };

    auto addHalfCapsuleStrip = [&](const CapsuleRing& a, const CapsuleRing& b) {
        if (a.segments <= 0 || b.segments <= 0 || a.subnodeIds.empty() || b.subnodeIds.empty()) {
            return;
        }
        int i = 0;
        int j = 0;
        while (i < a.segments || j < b.segments) {
            if (i >= a.segments) {
                addMembrane({a.subnodeIds.back(),
                             b.subnodeIds[static_cast<std::size_t>(j + 1)],
                             b.subnodeIds[static_cast<std::size_t>(j)]},
                            QCoreApplication::translate("CGCS", "%1 膜%2").arg(options.name).arg(result.membraneElementIds.size() + 1));
                ++j;
                continue;
            }
            if (j >= b.segments) {
                addMembrane({a.subnodeIds[static_cast<std::size_t>(i)],
                             a.subnodeIds[static_cast<std::size_t>(i + 1)],
                             b.subnodeIds.back()},
                            QCoreApplication::translate("CGCS", "%1 膜%2").arg(options.name).arg(result.membraneElementIds.size() + 1));
                ++i;
                continue;
            }

            const double nextA = static_cast<double>(i + 1) / static_cast<double>(a.segments);
            const double nextB = static_cast<double>(j + 1) / static_cast<double>(b.segments);
            if (std::abs(nextA - nextB) < 1.0e-9) {
                const int a0 = a.subnodeIds[static_cast<std::size_t>(i)];
                const int a1 = a.subnodeIds[static_cast<std::size_t>(i + 1)];
                const int b0 = b.subnodeIds[static_cast<std::size_t>(j)];
                const int b1 = b.subnodeIds[static_cast<std::size_t>(j + 1)];
                addMembrane({a0, a1, b0}, QCoreApplication::translate("CGCS", "%1 膜%2").arg(options.name).arg(result.membraneElementIds.size() + 1));
                addMembrane({a1, b1, b0}, QCoreApplication::translate("CGCS", "%1 膜%2").arg(options.name).arg(result.membraneElementIds.size() + 1));
                ++i;
                ++j;
            } else if (nextA < nextB) {
                addMembrane({a.subnodeIds[static_cast<std::size_t>(i)],
                             a.subnodeIds[static_cast<std::size_t>(i + 1)],
                             b.subnodeIds[static_cast<std::size_t>(j)]},
                            QCoreApplication::translate("CGCS", "%1 膜%2").arg(options.name).arg(result.membraneElementIds.size() + 1));
                ++i;
            } else {
                addMembrane({a.subnodeIds[static_cast<std::size_t>(i)],
                             b.subnodeIds[static_cast<std::size_t>(j + 1)],
                             b.subnodeIds[static_cast<std::size_t>(j)]},
                            QCoreApplication::translate("CGCS", "%1 膜%2").arg(options.name).arg(result.membraneElementIds.size() + 1));
                ++j;
            }
        }
    };

    for (std::size_t r = 0; r + 1 < rings.size(); ++r) {
        const CapsuleRing& a = rings[r];
        const CapsuleRing& b = rings[r + 1];
        if (isPoleRing(a) && !isPoleRing(b)) {
            const int pole = a.subnodeIds.front();
            const int segmentCount = b.segments;
            for (int j = 0; j < segmentCount; ++j) {
                const int next = options.halfCapsule ? j + 1 : (j + 1) % b.segments;
                addMembrane({pole, b.subnodeIds[static_cast<std::size_t>(next)], b.subnodeIds[static_cast<std::size_t>(j)]},
                            QCoreApplication::translate("CGCS", "%1 膜%2").arg(options.name).arg(result.membraneElementIds.size() + 1));
            }
        } else if (!isPoleRing(a) && isPoleRing(b)) {
            const int pole = b.subnodeIds.front();
            const int segmentCount = a.segments;
            for (int j = 0; j < segmentCount; ++j) {
                const int next = options.halfCapsule ? j + 1 : (j + 1) % a.segments;
                addMembrane({a.subnodeIds[static_cast<std::size_t>(j)], a.subnodeIds[static_cast<std::size_t>(next)], pole},
                            QCoreApplication::translate("CGCS", "%1 膜%2").arg(options.name).arg(result.membraneElementIds.size() + 1));
            }
        } else if (!isPoleRing(a) && !isPoleRing(b)) {
            if (options.halfCapsule) {
                addHalfCapsuleStrip(a, b);
                continue;
            }
            const int segmentCount = a.segments;
            for (int j = 0; j < segmentCount; ++j) {
                const int next = (j + 1) % a.segments;
                const int a0 = a.subnodeIds[static_cast<std::size_t>(j)];
                const int a1 = a.subnodeIds[static_cast<std::size_t>(next)];
                const int b0 = b.subnodeIds[static_cast<std::size_t>(j)];
                const int b1 = b.subnodeIds[static_cast<std::size_t>(next)];
                addMembrane({a0, a1, b0}, QCoreApplication::translate("CGCS", "%1 膜%2").arg(options.name).arg(result.membraneElementIds.size() + 1));
                addMembrane({a1, b1, b0}, QCoreApplication::translate("CGCS", "%1 膜%2").arg(options.name).arg(result.membraneElementIds.size() + 1));
            }
        }
    }

    if (result.membraneElementIds.empty()) {
        if (result.message.isEmpty()) {
            result.message = QStringLiteral("没有创建有效膜单元。");
        }
        return result;
    }

    auto addCoverCable = [&](const QString& name,
                             const std::vector<int>& path,
                             double force,
                             std::vector<int>* target) {
        if (path.size() < 2) {
            return;
        }
        QString error;
        const double stiffness = options.cableE * options.cableA;
        const double initialStrain = stiffness > kMinPositive ? force / stiffness : 0.0;
        if (options.continuousCables) {
            const double currentLength = model.sequenceLengthPrecise(path);
            const double restLength = gt::model::restLengthFromInitialStrain(currentLength, initialStrain);
            const int elementId = model.addElement(name,
                                                   path,
                                                   1,
                                                   QStringLiteral("Cable"),
                                                   stiffness,
                                                   restLength,
                                                   0.0,
                                                   options.cableDensity / options.cableE,
                                                   &error);
            appendUnique(target, elementId);
            return;
        }
        for (std::size_t i = 0; i + 1 < path.size(); ++i) {
            if (path[i] == path[i + 1]) {
                continue;
            }
            const int elementId = model.addElement(QCoreApplication::translate("CGCS", "%1 段%2").arg(name).arg(i + 1),
                                                   path[i],
                                                   path[i + 1],
                                                   1,
                                                   QStringLiteral("Cable"),
                                                   stiffness,
                                                   gt::model::restLengthFromInitialStrain(model.sequenceLengthPrecise({path[i], path[i + 1]}),
                                                                                         initialStrain),
                                                   0.0,
                                                   options.cableDensity / options.cableE,
                                                   &error);
            appendUnique(target, elementId);
        }
    };

    if (options.includeHoopCables) {
        for (std::size_t r = 0; r < rings.size(); ++r) {
            if (isPoleRing(rings[r]) || rings[r].subnodeIds.empty()) {
                continue;
            }
            if (!options.halfCapsule && options.geodesicCables && rings[r].radius < options.radius * (1.0 - 1.0e-8)) {
                continue;
            }
            if (static_cast<int>(r) % options.hoopCableEvery != 0
                && r + 1 != rings.size() - 1) {
                continue;
            }
            addCoverCable(QStringLiteral("%1 %2%3")
                              .arg(options.name,
                                   options.halfCapsule ? QStringLiteral("跨向覆盖索") : QStringLiteral("环向覆盖索"))
                              .arg(result.hoopCableElementIds.size() + 1),
                          options.halfCapsule ? rings[r].subnodeIds : closedRingPath(rings[r]),
                          options.hoopCableForce,
                          &result.hoopCableElementIds);
        }
    }

    std::vector<int> fullRingIndices;
    for (std::size_t r = 0; r < rings.size(); ++r) {
        if (!isPoleRing(rings[r]) && rings[r].subnodeIds.size() == static_cast<std::size_t>(maxRingNodeCount)) {
            fullRingIndices.push_back(static_cast<int>(r));
        }
    }

    if (!options.halfCapsule && options.includeLongitudinalCables && options.longitudinalCableCount > 0 && !fullRingIndices.empty()) {
        for (int c = 0; c < options.longitudinalCableCount; ++c) {
            const int j = options.halfCapsule
                              ? static_cast<int>(std::llround(static_cast<double>(c + 1) * options.circumferentialDivisions / (options.longitudinalCableCount + 1)))
                              : static_cast<int>(std::llround(static_cast<double>(c) * options.circumferentialDivisions / options.longitudinalCableCount))
                                    % options.circumferentialDivisions;
            std::vector<int> path;
            path.reserve(rings.size());
            path.push_back(rings.front().subnodeIds.front());
            for (int ringIndex : fullRingIndices) {
                path.push_back(rings[static_cast<std::size_t>(ringIndex)].subnodeIds[static_cast<std::size_t>(j)]);
            }
            path.push_back(rings.back().subnodeIds.front());
            addCoverCable(QCoreApplication::translate("CGCS", "%1 纵向覆盖索%2").arg(options.name).arg(result.longitudinalCableElementIds.size() + 1),
                          path,
                          options.longitudinalCableForce,
                          &result.longitudinalCableElementIds);
        }
    }

    if (!options.halfCapsule && options.includeHelicalCables && options.helicalCableCount > 0 && !fullRingIndices.empty()) {
        const double averageRingSpacing = rings.size() > 1
                                              ? totalMeridianLength / static_cast<double>(rings.size() - 1)
                                              : totalMeridianLength;
        const double geodesicPitchLength = std::max(kMinPositive,
                                                    averageRingSpacing * static_cast<double>(options.helicalPitchRings));
        for (int direction : {-1, 1}) {
            for (int c = 0; c < options.helicalCableCount; ++c) {
                std::vector<int> path;
                path.reserve(rings.size());
                path.push_back(rings.front().subnodeIds.front());
                const double offset = static_cast<double>(c) * options.circumferentialDivisions / options.helicalCableCount;
                for (std::size_t k = 0; k < fullRingIndices.size(); ++k) {
                    const CapsuleRing& ring = rings[static_cast<std::size_t>(fullRingIndices[k])];
                    const double pathCoordinate = options.geodesicCables
                                                      ? ring.surfaceS / geodesicPitchLength
                                                      : static_cast<double>(k) / static_cast<double>(options.helicalPitchRings);
                    const int rawIndex = static_cast<int>(std::llround(offset + direction * pathCoordinate * options.circumferentialDivisions));
                    const int j = options.halfCapsule
                                      ? reflectedIndex(rawIndex, options.circumferentialDivisions)
                                      : ((rawIndex % options.circumferentialDivisions) + options.circumferentialDivisions) % options.circumferentialDivisions;
                    path.push_back(ring.subnodeIds[static_cast<std::size_t>(j)]);
                }
                path.push_back(rings.back().subnodeIds.front());
                addCoverCable(QCoreApplication::translate("CGCS", "%1 %2螺旋覆盖索%3")
                                  .arg(options.name,
                                       direction > 0 ? QStringLiteral("右旋") : QStringLiteral("左旋"))
                                  .arg(result.helicalCableElementIds.size() + 1),
                              path,
                              options.helicalCableForce,
                              &result.helicalCableElementIds);
            }
        }
    }

    auto applyCableSection = [&model, &options](const std::vector<int>& ids) {
        if (options.cableSectionLibraryKind.trimmed().isEmpty()
            && options.cableSectionName.trimmed().isEmpty()
            && options.cableSectionParameters.isEmpty()) {
            return;
        }
        for (int id : ids) {
            model.setLineElementSection(id,
                                        options.cableSectionLibraryKind,
                                        options.cableSectionName,
                                        options.cableSectionParameters);
        }
    };
    applyCableSection(result.hoopCableElementIds);
    applyCableSection(result.longitudinalCableElementIds);
    applyCableSection(result.helicalCableElementIds);

    if (options.includeSupports && options.supportMode != QStringLiteral("none")) {
        if (options.halfCapsule && (options.supportMode == QStringLiteral("boundary") || options.supportMode == QStringLiteral("minimal"))) {
            std::set<int> boundarySubnodes;
            boundarySubnodes.insert(rings.front().subnodeIds.front());
            boundarySubnodes.insert(rings.back().subnodeIds.front());
            for (const CapsuleRing& ring : rings) {
                if (!isPoleRing(ring) && ring.subnodeIds.size() >= 2) {
                    boundarySubnodes.insert(ring.subnodeIds.front());
                    boundarySubnodes.insert(ring.subnodeIds.back());
                }
            }
            for (int id : boundarySubnodes) {
                const int supportId = model.addSupportConstraint(QCoreApplication::translate("CGCS", "%1 边界锚固%2").arg(options.name).arg(result.supportConstraintIds.size() + 1),
                                                                 id,
                                                                 {true, true, true},
                                                                 QVector3D());
                appendUnique(&result.supportConstraintIds, supportId);
            }
        } else {
        const int leftPole = rings.front().subnodeIds.front();
        const int rightPole = rings.back().subnodeIds.front();
        const int c0 = model.addSupportConstraint(QCoreApplication::translate("CGCS", "%1 左端支座").arg(options.name),
                                                  leftPole,
                                                  {true, true, true},
                                                  QVector3D(static_cast<float>(leftCenterX - options.radius), 0.0f, 0.0f));
        appendUnique(&result.supportConstraintIds, c0);
        const int c1 = model.addSupportConstraint(QCoreApplication::translate("CGCS", "%1 右端轴向稳定").arg(options.name),
                                                  rightPole,
                                                  {false, true, true},
                                                  QVector3D(static_cast<float>(rightCenterX + options.radius), 0.0f, 0.0f));
        appendUnique(&result.supportConstraintIds, c1);
        if (options.supportMode == QStringLiteral("end_rings") || options.supportMode == QStringLiteral("endrings")) {
            for (std::size_t idx : {std::size_t(1), rings.size() - 2}) {
                if (idx >= rings.size() || isPoleRing(rings[idx])) {
                    continue;
                }
                for (int id : rings[idx].subnodeIds) {
                    const int supportId = model.addSupportConstraint(QCoreApplication::translate("CGCS", "%1 端环支座%2").arg(options.name).arg(result.supportConstraintIds.size() + 1),
                                                                     id,
                                                                     {false, true, true},
                                                                     QVector3D());
                    appendUnique(&result.supportConstraintIds, supportId);
                }
            }
        }
        }
    }
    }

    // 组名沿用单元名里的构件名。
    TemplateMemberGroups elementGroups(QStringLiteral("elements"));
    elementGroups.add(QStringLiteral("膜面"), result.membraneElementIds);
    elementGroups.add(options.halfCapsule ? QStringLiteral("跨向覆盖索") : QStringLiteral("环向覆盖索"),
                      result.hoopCableElementIds);
    elementGroups.add(QStringLiteral("纵向覆盖索"), result.longitudinalCableElementIds);
    elementGroups.add(QStringLiteral("螺旋覆盖索"), result.helicalCableElementIds);
    QJsonArray groupSummary;
    elementGroups.apply(model, &groupSummary);

    if (options.createInflationLoad) {
        const int groupId = model.addLoadGroup(QCoreApplication::translate("CGCS", "%1 内压").arg(options.name), false);
        result.loadGroupId = groupId;
        QString error;
        const gt::model::InflationPressureMode pressureMode =
            options.pressureMode == QStringLiteral("sealed_gas") || options.pressureMode == QStringLiteral("sealedgas")
                ? gt::model::InflationPressureMode::SealedGas
                : gt::model::InflationPressureMode::ConstantPressure;
        const double referenceVolume = pressureMode == gt::model::InflationPressureMode::SealedGas
                                           ? (options.halfCapsule ? halfCapsuleVolume(options.cylinderLength, options.radius)
                                                                  : capsuleVolume(options.cylinderLength, options.radius))
                                           : 0.0;
        const int loadId = model.addInflationLoad(QCoreApplication::translate("CGCS", "%1 充气内压").arg(options.name),
                                                  result.membraneElementIds,
                                                  groupId,
                                                  pressureMode,
                                                  options.initialGaugePressure,
                                                  options.externalPressure,
                                                  referenceVolume,
                                                  options.gasTemperature,
                                                  options.volumeRegularization,
                                                  options.halfCapsule ? gt::model::InflationClosureMode::AutoPlanarCap
                                                                      : gt::model::InflationClosureMode::ClosedSurface,
                                                  options.reversePressureDirection,
                                                  &error);
        if (loadId <= 0 && result.message.isEmpty()) {
            result.message = error.isEmpty() ? QStringLiteral("充气荷载创建失败。") : error;
        }
        result.inflationLoadId = loadId;
    }

    QJsonObject data;
    data.insert(QStringLiteral("name"), options.name);
    data.insert(QStringLiteral("groups"), groupSummary);
    data.insert(QStringLiteral("halfCapsule"), options.halfCapsule);
    data.insert(QStringLiteral("length"), options.length);
    data.insert(QStringLiteral("cylinderLength"), options.cylinderLength);
    data.insert(QStringLiteral("radius"), options.radius);
    data.insert(QStringLiteral("meshDensity"), options.meshDensity);
    data.insert(QStringLiteral("targetMeshLength"), options.targetMeshLength);
    data.insert(QStringLiteral("targetMeridianMeshLength"), options.targetMeridianMeshLength);
    data.insert(QStringLiteral("targetCircumferentialMeshLength"), options.targetCircumferentialMeshLength);
    data.insert(QStringLiteral("targetMembraneElementCount"), options.targetMembraneElementCount);
    data.insert(QStringLiteral("axialDivisions"), options.axialDivisions);
    data.insert(QStringLiteral("capDivisions"), options.capDivisions);
    data.insert(QStringLiteral("cutAwareCapMesh"), options.cutAwareCapMesh);
    data.insert(QStringLiteral("capSectorCount"), options.capSectorCount);
    data.insert(QStringLiteral("nodeCount"), static_cast<int>(result.nodeIds.size()));
    data.insert(QStringLiteral("membraneElementCount"), static_cast<int>(result.membraneElementIds.size()));
    data.insert(QStringLiteral("hoopCableCount"), static_cast<int>(result.hoopCableElementIds.size()));
    data.insert(QStringLiteral("longitudinalCableCount"), static_cast<int>(result.longitudinalCableElementIds.size()));
    data.insert(QStringLiteral("helicalCableCount"), static_cast<int>(result.helicalCableElementIds.size()));
    data.insert(QStringLiteral("continuousCables"), options.continuousCables);
    data.insert(QStringLiteral("geodesicCables"), options.geodesicCables);
    data.insert(QStringLiteral("alignMeshToCables"), options.alignMeshToCables);
    data.insert(QStringLiteral("circumferentialDivisions"), options.circumferentialDivisions);
    data.insert(QStringLiteral("supportCount"), static_cast<int>(result.supportConstraintIds.size()));
    data.insert(QStringLiteral("pressureMode"), options.pressureMode);
    data.insert(QStringLiteral("initialGaugePressure"), options.initialGaugePressure);
    data.insert(QStringLiteral("hoopCableEvery"), options.hoopCableEvery);
    data.insert(QStringLiteral("cableSectionLibraryKind"), options.cableSectionLibraryKind);
    data.insert(QStringLiteral("cableSectionName"), options.cableSectionName);
    data.insert(QStringLiteral("cableSectionParameters"), options.cableSectionParameters);
    data.insert(QStringLiteral("inflationLoadId"), result.inflationLoadId);
    data.insert(QStringLiteral("loadGroupId"), result.loadGroupId);
    data.insert(QStringLiteral("nodeIds"), idsToJson(result.nodeIds));
    data.insert(QStringLiteral("membraneElementIds"), idsToJson(result.membraneElementIds));
    data.insert(QStringLiteral("hoopCableElementIds"), idsToJson(result.hoopCableElementIds));
    data.insert(QStringLiteral("longitudinalCableElementIds"), idsToJson(result.longitudinalCableElementIds));
    data.insert(QStringLiteral("helicalCableElementIds"), idsToJson(result.helicalCableElementIds));
    data.insert(QStringLiteral("supportConstraintIds"), idsToJson(result.supportConstraintIds));
    result.data = data;
    result.ok = result.inflationLoadId > 0 || !options.createInflationLoad;
    if (result.ok) {
        result.message = options.halfCapsule ? QStringLiteral("半胶囊型充气膜结构已创建。")
                                             : QStringLiteral("胶囊型充气膜结构已创建。");
    } else if (result.message.isEmpty()) {
        result.message = options.halfCapsule ? QStringLiteral("半胶囊型充气膜结构创建失败。")
                                             : QStringLiteral("胶囊型充气膜结构创建失败。");
    }
    return result;
}

} // namespace gt::templates
