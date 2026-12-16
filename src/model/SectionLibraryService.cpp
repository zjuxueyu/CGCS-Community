#include "SectionLibraryService.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSet>
#include <QtGlobal>

#include <algorithm>
#include <cmath>
#include <limits>

namespace gt::sections {

namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kEpsilon = 1.0e-12;

struct TubeRecord {
    QString name;
    double outerDiameterMm = 0.0;
    double thicknessMm = 0.0;
    QStringList tags;
};

struct CableRecord {
    QString name;
    double nominalDiameterMm = 0.0;
    double areaMm2 = 0.0;
    double elasticModulusPa = 1.95e11;
    double densityKgM3 = 7850.0;
    double breakingForceN = 0.0;
    QStringList tags;
};

QVector<TubeRecord> defaultTubeRecords() {
    return {
        {QStringLiteral("CHS 48x3.0"), 48.0, 3.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("light")}},
        {QStringLiteral("CHS 60x3.0"), 60.0, 3.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("light")}},
        {QStringLiteral("CHS 60x3.5"), 60.0, 3.5, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("light")}},
        {QStringLiteral("CHS 76x3.0"), 76.0, 3.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("light")}},
        {QStringLiteral("CHS 76x3.5"), 76.0, 3.5, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("light")}},
        {QStringLiteral("CHS 89x3.5"), 89.0, 3.5, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("medium")}},
        {QStringLiteral("CHS 102x4.0"), 102.0, 4.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("medium")}},
        {QStringLiteral("CHS 114x4.0"), 114.0, 4.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("medium")}},
        {QStringLiteral("CHS 133x4.0"), 133.0, 4.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("medium")}},
        {QStringLiteral("CHS 159x5.0"), 159.0, 5.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("medium")}},
        {QStringLiteral("CHS 168x6.0"), 168.0, 6.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("medium")}},
        {QStringLiteral("CHS 219x6.0"), 219.0, 6.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("heavy")}},
        {QStringLiteral("CHS 273x8.0"), 273.0, 8.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("heavy")}},
        {QStringLiteral("CHS 299x10.0"), 299.0, 10.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("heavy")}},
        {QStringLiteral("CHS 325x10.0"), 325.0, 10.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("heavy")}},
        {QStringLiteral("CHS 377x12.0"), 377.0, 12.0, {QStringLiteral("beam"), QStringLiteral("space_frame"), QStringLiteral("heavy")}}
    };
}

QVector<CableRecord> defaultCableRecords() {
    return {
        {QStringLiteral("Cable 12.7mm"), 12.7, 98.7, 1.95e11, 7850.0, 186000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("light")}},
        {QStringLiteral("Cable 15.2mm"), 15.2, 140.0, 1.95e11, 7850.0, 260000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("light")}},
        {QStringLiteral("Cable 17.8mm"), 17.8, 199.0, 1.95e11, 7850.0, 370000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("medium")}},
        {QStringLiteral("Cable 21.6mm"), 21.6, 300.0, 1.95e11, 7850.0, 560000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("medium")}},
        {QStringLiteral("Cable 24.0mm"), 24.0, 350.0, 1.95e11, 7850.0, 650000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("medium")}},
        {QStringLiteral("Cable 28.0mm"), 28.0, 500.0, 1.95e11, 7850.0, 930000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 32.0mm"), 32.0, 650.0, 1.95e11, 7850.0, 1210000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 36.0mm"), 36.0, 820.0, 1.95e11, 7850.0, 1520000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 40.0mm"), 40.0, 1200.0, 1.95e11, 7850.0, 2230000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 45.0mm"), 45.0, 1600.0, 1.95e11, 7850.0, 3000000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 50.0mm"), 50.0, 2000.0, 1.95e11, 7850.0, 3750000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 60.0mm"), 60.0, 2800.0, 1.95e11, 7850.0, 5250000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 70.0mm"), 70.0, 3800.0, 1.95e11, 7850.0, 7100000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 80.0mm"), 80.0, 4900.0, 1.95e11, 7850.0, 9150000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 90.0mm"), 90.0, 6300.0, 1.95e11, 7850.0, 11750000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 100.0mm"), 100.0, 7800.0, 1.95e11, 7850.0, 14550000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 120.0mm"), 120.0, 11300.0, 1.95e11, 7850.0, 21100000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 140.0mm"), 140.0, 15300.0, 1.95e11, 7850.0, 28500000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 160.0mm"), 160.0, 19700.0, 1.95e11, 7850.0, 36800000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 180.0mm"), 180.0, 25300.0, 1.95e11, 7850.0, 47300000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}},
        {QStringLiteral("Cable 200.0mm"), 200.0, 31400.0, 1.95e11, 7850.0, 58700000.0, {QStringLiteral("cable"), QStringLiteral("prestress"), QStringLiteral("heavy")}}
    };
}

QString libraryRootDir() {
    return QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("sections"));
}

QString libraryFilePath(const QString& fileName) {
    return QDir(libraryRootDir()).filePath(fileName);
}

QJsonObject tubeRecordToJson(const TubeRecord& record) {
    const double outerDiameter = std::max(0.0, record.outerDiameterMm) * 1.0e-3;
    const double thickness = std::max(0.0, record.thicknessMm) * 1.0e-3;
    const double innerDiameter = std::max(0.0, outerDiameter - 2.0 * thickness);
    const double area = 0.25 * kPi * (outerDiameter * outerDiameter - innerDiameter * innerDiameter);
    const double inertia = (kPi / 64.0) * (std::pow(outerDiameter, 4) - std::pow(innerDiameter, 4));
    const double torsion = 2.0 * inertia;
    const double sectionModulus = outerDiameter > kEpsilon ? 2.0 * inertia / outerDiameter : 0.0;
    const double radiusOfGyration = area > kEpsilon ? std::sqrt(inertia / area) : 0.0;
    const double density = 7850.0;
    const double massPerLength = density * area;

    QJsonObject item;
    item.insert(QStringLiteral("name"), record.name);
    item.insert(QStringLiteral("outerDiameterMm"), record.outerDiameterMm);
    item.insert(QStringLiteral("thicknessMm"), record.thicknessMm);
    item.insert(QStringLiteral("outerDiameter_m"), outerDiameter);
    item.insert(QStringLiteral("thickness_m"), thickness);
    item.insert(QStringLiteral("innerDiameter_m"), innerDiameter);
    item.insert(QStringLiteral("area_m2"), area);
    item.insert(QStringLiteral("Iy_m4"), inertia);
    item.insert(QStringLiteral("Iz_m4"), inertia);
    item.insert(QStringLiteral("J_m4"), torsion);
    item.insert(QStringLiteral("sectionModulus_m3"), sectionModulus);
    item.insert(QStringLiteral("radiusOfGyration_m"), radiusOfGyration);
    item.insert(QStringLiteral("massPerLength_kg_per_m"), massPerLength);
    item.insert(QStringLiteral("tags"), QJsonArray::fromStringList(record.tags));
    return item;
}

QJsonObject cableRecordToJson(const CableRecord& record) {
    const double diameter = std::max(0.0, record.nominalDiameterMm) * 1.0e-3;
    const double area = std::max(0.0, record.areaMm2) * 1.0e-6;
    const double massPerLength = record.densityKgM3 * area;
    const double equivalentDiameter = area > kEpsilon ? std::sqrt(4.0 * area / kPi) : 0.0;
    const double breakingStress = area > kEpsilon ? record.breakingForceN / area : 0.0;

    QJsonObject item;
    item.insert(QStringLiteral("name"), record.name);
    item.insert(QStringLiteral("nominalDiameterMm"), record.nominalDiameterMm);
    item.insert(QStringLiteral("nominalDiameter_m"), diameter);
    item.insert(QStringLiteral("areaMm2"), record.areaMm2);
    item.insert(QStringLiteral("area_m2"), area);
    item.insert(QStringLiteral("elasticModulus_Pa"), record.elasticModulusPa);
    item.insert(QStringLiteral("density_kg_per_m3"), record.densityKgM3);
    item.insert(QStringLiteral("breakingForce_N"), record.breakingForceN);
    item.insert(QStringLiteral("breakingStress_Pa"), breakingStress);
    item.insert(QStringLiteral("equivalentDiameter_m"), equivalentDiameter);
    item.insert(QStringLiteral("massPerLength_kg_per_m"), massPerLength);
    item.insert(QStringLiteral("tags"), QJsonArray::fromStringList(record.tags));
    return item;
}

double jsonDouble(const QJsonObject& object, const QString& key, double fallback) {
    const QJsonValue value = object.value(key);
    if (value.isDouble()) {
        return value.toDouble(fallback);
    }
    if (value.isString()) {
        bool ok = false;
        const double parsed = value.toString().toDouble(&ok);
        if (ok) {
            return parsed;
        }
    }
    return fallback;
}

QString jsonString(const QJsonObject& object, const QString& key, const QString& fallback = QString()) {
    return object.value(key).toString(fallback);
}

QStringList jsonStringList(const QJsonObject& object, const QString& key) {
    QStringList values;
    const QJsonArray array = object.value(key).toArray();
    values.reserve(array.size());
    for (const QJsonValue& value : array) {
        values.push_back(value.toString());
    }
    return values;
}

QVector<TubeRecord> loadTubeRecords(QString* errorMessage) {
    const QString path = libraryFilePath(QStringLiteral("circular_tube_library.json"));
    QFile file(path);
    if (file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
        if (document.isObject()) {
            const QJsonArray items = document.object().value(QStringLiteral("items")).toArray();
            QVector<TubeRecord> records;
            records.reserve(items.size());
            for (const QJsonValue& value : items) {
                const QJsonObject object = value.toObject();
                TubeRecord record;
                record.name = jsonString(object, QStringLiteral("name"));
                record.outerDiameterMm = jsonDouble(object, QStringLiteral("outerDiameterMm"),
                                                    jsonDouble(object, QStringLiteral("outerDiameter"), 0.0));
                record.thicknessMm = jsonDouble(object, QStringLiteral("thicknessMm"),
                                                jsonDouble(object, QStringLiteral("thickness"), 0.0));
                record.tags = jsonStringList(object, QStringLiteral("tags"));
                if (!record.name.trimmed().isEmpty() && record.outerDiameterMm > 0.0 && record.thicknessMm > 0.0) {
                    records.push_back(std::move(record));
                }
            }
            if (!records.isEmpty()) {
                return records;
            }
        }
    }

    if (errorMessage != nullptr) {
        *errorMessage = QStringLiteral("Circular tube library file was not found or is invalid: %1").arg(path);
    }
    QVector<TubeRecord> records = defaultTubeRecords();
    return records;
}

QVector<CableRecord> loadCableRecords(QString* errorMessage) {
    const QString path = libraryFilePath(QStringLiteral("cable_library.json"));
    QFile file(path);
    if (file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        const QJsonDocument document = QJsonDocument::fromJson(file.readAll());
        if (document.isObject()) {
            const QJsonArray items = document.object().value(QStringLiteral("items")).toArray();
            QVector<CableRecord> records;
            records.reserve(items.size());
            for (const QJsonValue& value : items) {
                const QJsonObject object = value.toObject();
                CableRecord record;
                record.name = jsonString(object, QStringLiteral("name"));
                record.nominalDiameterMm = jsonDouble(object,
                                                      QStringLiteral("nominalDiameterMm"),
                                                      jsonDouble(object, QStringLiteral("diameterMm"), 0.0));
                record.areaMm2 = jsonDouble(object, QStringLiteral("areaMm2"),
                                            jsonDouble(object, QStringLiteral("area"), 0.0));
                record.elasticModulusPa = jsonDouble(object, QStringLiteral("elasticModulusPa"),
                                                     jsonDouble(object, QStringLiteral("E"), 1.95e11));
                record.densityKgM3 = jsonDouble(object, QStringLiteral("densityKgM3"),
                                                jsonDouble(object, QStringLiteral("density"), 7850.0));
                record.breakingForceN = jsonDouble(object, QStringLiteral("breakingForceN"),
                                                   jsonDouble(object, QStringLiteral("breakingForce"), 0.0));
                record.tags = jsonStringList(object, QStringLiteral("tags"));
                if (!record.name.trimmed().isEmpty() && record.nominalDiameterMm > 0.0 && record.areaMm2 > 0.0) {
                    records.push_back(std::move(record));
                }
            }
            if (!records.isEmpty()) {
                return records;
            }
        }
    }

    if (errorMessage != nullptr) {
        *errorMessage = QStringLiteral("Cable library file was not found or is invalid: %1").arg(path);
    }
    return defaultCableRecords();
}

bool containsTag(const QStringList& tags, const QString& needle) {
    if (needle.trimmed().isEmpty()) {
        return true;
    }
    const QString normalizedNeedle = needle.trimmed().toLower();
    for (const QString& tag : tags) {
        if (tag.trimmed().toLower().contains(normalizedNeedle)) {
            return true;
        }
    }
    return false;
}

QJsonArray tubesToJson(const QVector<TubeRecord>& records) {
    QJsonArray items;
    for (const TubeRecord& record : records) {
        items.push_back(tubeRecordToJson(record));
    }
    return items;
}

QJsonArray cablesToJson(const QVector<CableRecord>& records) {
    QJsonArray items;
    for (const CableRecord& record : records) {
        items.push_back(cableRecordToJson(record));
    }
    return items;
}

double parsePreferredRolePenalty(const QString& role, const QStringList& tags) {
    if (role.trimmed().isEmpty()) {
        return 0.0;
    }
    const QString normalized = role.trimmed().toLower();
    double penalty = 0.0;
    if (normalized.contains(QStringLiteral("beam"))) {
        penalty += tags.contains(QStringLiteral("beam")) ? 0.0 : 25.0;
    }
    if (normalized.contains(QStringLiteral("strut"))) {
        penalty += tags.contains(QStringLiteral("heavy")) ? 0.0 : 10.0;
    }
    if (normalized.contains(QStringLiteral("cable"))) {
        penalty += tags.contains(QStringLiteral("cable")) ? 0.0 : 25.0;
    }
    if (normalized.contains(QStringLiteral("prestress"))) {
        penalty += tags.contains(QStringLiteral("prestress")) ? 0.0 : 10.0;
    }
    return penalty;
}

QJsonObject selectionEcho(const QJsonObject& parameters) {
    QJsonObject echo;
    for (auto it = parameters.begin(); it != parameters.end(); ++it) {
        echo.insert(it.key(), it.value());
    }
    return echo;
}

} // namespace

QJsonArray circularTubeLibraryItems(QString* errorMessage) {
    return tubesToJson(loadTubeRecords(errorMessage));
}

QJsonArray cableLibraryItems(QString* errorMessage) {
    return cablesToJson(loadCableRecords(errorMessage));
}

QJsonObject queryCircularTubeLibrary(const QJsonObject& parameters, QString* errorMessage) {
    const QVector<TubeRecord> allRecords = loadTubeRecords(errorMessage);
    const QString keyword = jsonString(parameters, QStringLiteral("keyword"));
    const double minOuterDiameter = jsonDouble(parameters, QStringLiteral("minOuterDiameter"), 0.0);
    const double maxOuterDiameter = jsonDouble(parameters, QStringLiteral("maxOuterDiameter"), std::numeric_limits<double>::infinity());
    const double minThickness = jsonDouble(parameters, QStringLiteral("minThickness"), 0.0);
    const double maxThickness = jsonDouble(parameters, QStringLiteral("maxThickness"), std::numeric_limits<double>::infinity());
    const int limit = std::clamp(parameters.value(QStringLiteral("limit")).toInt(50), 1, 200);

    QVector<TubeRecord> filtered;
    filtered.reserve(allRecords.size());
    for (const TubeRecord& record : allRecords) {
        if (!keyword.trimmed().isEmpty()) {
            const QString candidate = record.name + QStringLiteral(" ") + record.tags.join(QStringLiteral(" "));
            if (!candidate.contains(keyword, Qt::CaseInsensitive)) {
                continue;
            }
        }
        if (record.outerDiameterMm < minOuterDiameter || record.outerDiameterMm > maxOuterDiameter) {
            continue;
        }
        if (record.thicknessMm < minThickness || record.thicknessMm > maxThickness) {
            continue;
        }
        filtered.push_back(record);
    }

    if (filtered.isEmpty()) {
        filtered = allRecords;
    }
    if (filtered.size() > limit) {
        filtered.resize(limit);
    }

    QJsonObject data;
    data.insert(QStringLiteral("library"), QStringLiteral("circular_tube"));
    data.insert(QStringLiteral("count"), filtered.size());
    data.insert(QStringLiteral("items"), tubesToJson(filtered));
    data.insert(QStringLiteral("query"), selectionEcho(parameters));
    return data;
}

QJsonObject queryCableLibrary(const QJsonObject& parameters, QString* errorMessage) {
    const QVector<CableRecord> allRecords = loadCableRecords(errorMessage);
    const QString keyword = jsonString(parameters, QStringLiteral("keyword"));
    const double minDiameter = jsonDouble(parameters, QStringLiteral("minDiameter"), 0.0);
    const double maxDiameter = jsonDouble(parameters, QStringLiteral("maxDiameter"), std::numeric_limits<double>::infinity());
    const double minArea = jsonDouble(parameters, QStringLiteral("minArea"), 0.0);
    const double maxArea = jsonDouble(parameters, QStringLiteral("maxArea"), std::numeric_limits<double>::infinity());
    const int limit = std::clamp(parameters.value(QStringLiteral("limit")).toInt(50), 1, 200);

    QVector<CableRecord> filtered;
    filtered.reserve(allRecords.size());
    for (const CableRecord& record : allRecords) {
        if (!keyword.trimmed().isEmpty()) {
            const QString candidate = record.name + QStringLiteral(" ") + record.tags.join(QStringLiteral(" "));
            if (!candidate.contains(keyword, Qt::CaseInsensitive)) {
                continue;
            }
        }
        if (record.nominalDiameterMm < minDiameter || record.nominalDiameterMm > maxDiameter) {
            continue;
        }
        if (record.areaMm2 < minArea || record.areaMm2 > maxArea) {
            continue;
        }
        filtered.push_back(record);
    }

    if (filtered.isEmpty()) {
        filtered = allRecords;
    }
    if (filtered.size() > limit) {
        filtered.resize(limit);
    }

    QJsonObject data;
    data.insert(QStringLiteral("library"), QStringLiteral("cable"));
    data.insert(QStringLiteral("count"), filtered.size());
    data.insert(QStringLiteral("items"), cablesToJson(filtered));
    data.insert(QStringLiteral("query"), selectionEcho(parameters));
    return data;
}

static QJsonObject tubeSelectionToJson(const TubeRecord& record) {
    const QJsonObject tube = tubeRecordToJson(record);
    QJsonObject selected;
    selected.insert(QStringLiteral("name"), tube.value(QStringLiteral("name")));
    selected.insert(QStringLiteral("outerDiameterMm"), tube.value(QStringLiteral("outerDiameterMm")));
    selected.insert(QStringLiteral("thicknessMm"), tube.value(QStringLiteral("thicknessMm")));
    selected.insert(QStringLiteral("area_m2"), tube.value(QStringLiteral("area_m2")));
    selected.insert(QStringLiteral("Iy_m4"), tube.value(QStringLiteral("Iy_m4")));
    selected.insert(QStringLiteral("Iz_m4"), tube.value(QStringLiteral("Iz_m4")));
    selected.insert(QStringLiteral("J_m4"), tube.value(QStringLiteral("J_m4")));
    selected.insert(QStringLiteral("sectionModulus_m3"), tube.value(QStringLiteral("sectionModulus_m3")));
    selected.insert(QStringLiteral("radiusOfGyration_m"), tube.value(QStringLiteral("radiusOfGyration_m")));
    selected.insert(QStringLiteral("massPerLength_kg_per_m"), tube.value(QStringLiteral("massPerLength_kg_per_m")));
    selected.insert(QStringLiteral("tags"), tube.value(QStringLiteral("tags")));
    return selected;
}

static QJsonObject cableSelectionToJson(const CableRecord& record) {
    const QJsonObject cable = cableRecordToJson(record);
    QJsonObject selected;
    selected.insert(QStringLiteral("name"), cable.value(QStringLiteral("name")));
    selected.insert(QStringLiteral("nominalDiameterMm"), cable.value(QStringLiteral("nominalDiameterMm")));
    selected.insert(QStringLiteral("areaMm2"), cable.value(QStringLiteral("areaMm2")));
    selected.insert(QStringLiteral("area_m2"), cable.value(QStringLiteral("area_m2")));
    selected.insert(QStringLiteral("elasticModulus_Pa"), cable.value(QStringLiteral("elasticModulus_Pa")));
    selected.insert(QStringLiteral("density_kg_per_m3"), cable.value(QStringLiteral("density_kg_per_m3")));
    selected.insert(QStringLiteral("breakingForce_N"), cable.value(QStringLiteral("breakingForce_N")));
    selected.insert(QStringLiteral("breakingStress_Pa"), cable.value(QStringLiteral("breakingStress_Pa")));
    selected.insert(QStringLiteral("equivalentDiameter_m"), cable.value(QStringLiteral("equivalentDiameter_m")));
    selected.insert(QStringLiteral("massPerLength_kg_per_m"), cable.value(QStringLiteral("massPerLength_kg_per_m")));
    selected.insert(QStringLiteral("tags"), cable.value(QStringLiteral("tags")));
    return selected;
}

QJsonObject selectCircularTubeSection(const QJsonObject& parameters, QString* errorMessage) {
    const QVector<TubeRecord> allRecords = loadTubeRecords(errorMessage);
    const QString keyword = jsonString(parameters, QStringLiteral("keyword"));
    const QString preferredRole = jsonString(parameters, QStringLiteral("memberRole"), jsonString(parameters, QStringLiteral("role")));
    const double memberLength = jsonDouble(parameters, QStringLiteral("memberLength"), 0.0);
    const double axialForce = std::abs(jsonDouble(parameters, QStringLiteral("axialForce"), 0.0));
    const double bendingMoment = std::abs(jsonDouble(parameters, QStringLiteral("bendingMoment"), 0.0));
    const double allowableStress = jsonDouble(parameters, QStringLiteral("allowableStress"), 0.0);
    const double safetyFactor = std::max(1.0, jsonDouble(parameters, QStringLiteral("safetyFactor"), 1.0));
    const double minArea = jsonDouble(parameters, QStringLiteral("minArea"), 0.0);
    const double minSectionModulus = jsonDouble(parameters, QStringLiteral("minSectionModulus"), 0.0);
    const double maxSlenderness = jsonDouble(parameters, QStringLiteral("maxSlenderness"), 0.0);
    const double minOuterDiameter = jsonDouble(parameters, QStringLiteral("minOuterDiameter"), 0.0);
    const double maxOuterDiameter = jsonDouble(parameters, QStringLiteral("maxOuterDiameter"), std::numeric_limits<double>::infinity());
    const double minThickness = jsonDouble(parameters, QStringLiteral("minThickness"), 0.0);
    const double maxThickness = jsonDouble(parameters, QStringLiteral("maxThickness"), std::numeric_limits<double>::infinity());
    const int limit = std::clamp(parameters.value(QStringLiteral("limit")).toInt(5), 1, 20);

    struct RankedTube {
        TubeRecord record;
        double deficit = 0.0;
        double score = 0.0;
        bool meetsRequirements = false;
    };

    QVector<RankedTube> ranked;
    ranked.reserve(allRecords.size());
    for (const TubeRecord& record : allRecords) {
        if (!keyword.trimmed().isEmpty()) {
            const QString candidate = record.name + QStringLiteral(" ") + record.tags.join(QStringLiteral(" "));
            if (!candidate.contains(keyword, Qt::CaseInsensitive)) {
                continue;
            }
        }
        if (record.outerDiameterMm < minOuterDiameter || record.outerDiameterMm > maxOuterDiameter) {
            continue;
        }
        if (record.thicknessMm < minThickness || record.thicknessMm > maxThickness) {
            continue;
        }

        const QJsonObject json = tubeRecordToJson(record);
        const double area = json.value(QStringLiteral("area_m2")).toDouble();
        const double sectionModulus = json.value(QStringLiteral("sectionModulus_m3")).toDouble();
        const double radiusOfGyration = json.value(QStringLiteral("radiusOfGyration_m")).toDouble();
        const double massPerLength = json.value(QStringLiteral("massPerLength_kg_per_m")).toDouble();
        const double slenderness = radiusOfGyration > kEpsilon ? memberLength / radiusOfGyration : std::numeric_limits<double>::infinity();

        double deficit = 0.0;
        double combinedUtilization = 0.0;
        if (allowableStress > 0.0) {
            if (area > kEpsilon) {
                combinedUtilization += axialForce * safetyFactor / area / allowableStress;
            } else if (axialForce > 0.0) {
                combinedUtilization = std::numeric_limits<double>::infinity();
            }
            if (sectionModulus > kEpsilon) {
                combinedUtilization += bendingMoment * safetyFactor / sectionModulus / allowableStress;
            } else if (bendingMoment > 0.0) {
                combinedUtilization = std::numeric_limits<double>::infinity();
            }
            if (std::isfinite(combinedUtilization) && combinedUtilization > 1.0) {
                deficit += combinedUtilization - 1.0;
            } else if (!std::isfinite(combinedUtilization)) {
                deficit += 1.0e9;
            }
        }
        if (minArea > 0.0 && area < minArea) {
            deficit += minArea / std::max(area, kEpsilon) - 1.0;
        }
        if (minSectionModulus > 0.0 && sectionModulus < minSectionModulus) {
            deficit += minSectionModulus / std::max(sectionModulus, kEpsilon) - 1.0;
        }
        if (maxSlenderness > 0.0 && std::isfinite(slenderness) && slenderness > maxSlenderness) {
            deficit += slenderness / maxSlenderness - 1.0;
        }
        deficit = std::max(0.0, deficit);
        const bool meetsRequirements = deficit <= 1.0e-9;
        const double rolePenalty = parsePreferredRolePenalty(preferredRole, record.tags);
        const double score = deficit * 1.0e9 + rolePenalty * 1.0e6 + massPerLength;

        ranked.push_back({record, deficit, score, meetsRequirements});
    }

    if (ranked.isEmpty()) {
        QJsonObject data;
        data.insert(QStringLiteral("library"), QStringLiteral("circular_tube"));
        data.insert(QStringLiteral("candidates"), QJsonArray{});
        data.insert(QStringLiteral("selectedSection"), QJsonObject{});
        data.insert(QStringLiteral("meetsRequirements"), false);
        data.insert(QStringLiteral("message"), QStringLiteral("No tube section satisfied the requested filters."));
        return data;
    }

    std::sort(ranked.begin(), ranked.end(), [](const RankedTube& a, const RankedTube& b) {
        if (!qFuzzyCompare(a.score + 1.0, b.score + 1.0)) {
            return a.score < b.score;
        }
        return a.record.outerDiameterMm < b.record.outerDiameterMm;
    });

    const int selectedIndex = 0;
    const int outputCount = std::min(limit, static_cast<int>(ranked.size()));
    QJsonArray candidates;
    for (int index = 0; index < outputCount; ++index) {
        const RankedTube& rankedTube = ranked[static_cast<std::size_t>(index)];
        QJsonObject item = tubeSelectionToJson(rankedTube.record);
        const double area = item.value(QStringLiteral("area_m2")).toDouble();
        const double sectionModulus = item.value(QStringLiteral("sectionModulus_m3")).toDouble();
        double combinedUtilization = 0.0;
        if (allowableStress > 0.0) {
            if (area > kEpsilon) {
                combinedUtilization += axialForce * safetyFactor / area / allowableStress;
            }
            if (sectionModulus > kEpsilon) {
                combinedUtilization += bendingMoment * safetyFactor / sectionModulus / allowableStress;
            }
        }
        item.insert(QStringLiteral("combinedUtilization"), combinedUtilization);
        item.insert(QStringLiteral("deficit"), rankedTube.deficit);
        item.insert(QStringLiteral("score"), rankedTube.score);
        item.insert(QStringLiteral("meetsRequirements"), rankedTube.meetsRequirements);
        candidates.push_back(item);
    }

    const RankedTube& selected = ranked.front();
    QJsonObject data;
    data.insert(QStringLiteral("library"), QStringLiteral("circular_tube"));
    data.insert(QStringLiteral("selectedIndex"), selectedIndex);
    data.insert(QStringLiteral("candidateCount"), static_cast<int>(ranked.size()));
    data.insert(QStringLiteral("selectedSection"), tubeSelectionToJson(selected.record));
    data.insert(QStringLiteral("selectedScore"), selected.score);
    data.insert(QStringLiteral("meetsRequirements"), selected.meetsRequirements);
    data.insert(QStringLiteral("candidates"), candidates);
    data.insert(QStringLiteral("requirements"), selectionEcho(parameters));
    return data;
}

QJsonObject selectCableSection(const QJsonObject& parameters, QString* errorMessage) {
    const QVector<CableRecord> allRecords = loadCableRecords(errorMessage);
    const QString keyword = jsonString(parameters, QStringLiteral("keyword"));
    const QString preferredRole = jsonString(parameters, QStringLiteral("memberRole"), jsonString(parameters, QStringLiteral("role")));
    const double axialForce = std::abs(jsonDouble(parameters, QStringLiteral("axialForce"), 0.0));
    const double allowableStress = jsonDouble(parameters, QStringLiteral("allowableStress"), 0.0);
    const double safetyFactor = std::max(1.0, jsonDouble(parameters, QStringLiteral("safetyFactor"), 1.0));
    const double minArea = jsonDouble(parameters, QStringLiteral("minArea"), 0.0);
    const double minBreakingForce = jsonDouble(parameters, QStringLiteral("minBreakingForce"), 0.0);
    const double minDiameter = jsonDouble(parameters, QStringLiteral("minDiameter"), 0.0);
    const double maxDiameter = jsonDouble(parameters, QStringLiteral("maxDiameter"), std::numeric_limits<double>::infinity());
    const int limit = std::clamp(parameters.value(QStringLiteral("limit")).toInt(5), 1, 20);

    struct RankedCable {
        CableRecord record;
        double deficit = 0.0;
        double score = 0.0;
        bool meetsRequirements = false;
    };

    QVector<RankedCable> ranked;
    ranked.reserve(allRecords.size());
    for (const CableRecord& record : allRecords) {
        if (!keyword.trimmed().isEmpty()) {
            const QString candidate = record.name + QStringLiteral(" ") + record.tags.join(QStringLiteral(" "));
            if (!candidate.contains(keyword, Qt::CaseInsensitive)) {
                continue;
            }
        }
        if (record.nominalDiameterMm < minDiameter || record.nominalDiameterMm > maxDiameter) {
            continue;
        }

        const QJsonObject json = cableSelectionToJson(record);
        const double area = json.value(QStringLiteral("area_m2")).toDouble();
        const double breakingForce = json.value(QStringLiteral("breakingForce_N")).toDouble();
        const double massPerLength = json.value(QStringLiteral("massPerLength_kg_per_m")).toDouble();

        double requiredArea = minArea;
        if (allowableStress > 0.0 && axialForce > 0.0) {
            requiredArea = std::max(requiredArea, axialForce * safetyFactor / allowableStress);
        }
        double requiredBreakingForce = minBreakingForce;
        if (axialForce > 0.0) {
            requiredBreakingForce = std::max(requiredBreakingForce, axialForce * safetyFactor);
        }

        double deficit = 0.0;
        if (requiredArea > 0.0 && area < requiredArea) {
            deficit += requiredArea / std::max(area, kEpsilon) - 1.0;
        }
        if (requiredBreakingForce > 0.0 && breakingForce < requiredBreakingForce) {
            deficit += requiredBreakingForce / std::max(breakingForce, kEpsilon) - 1.0;
        }
        deficit = std::max(0.0, deficit);
        const bool meetsRequirements = deficit <= 1.0e-9;
        const double rolePenalty = parsePreferredRolePenalty(preferredRole, record.tags);
        const double score = deficit * 1.0e9 + rolePenalty * 1.0e6 + massPerLength;

        ranked.push_back({record, deficit, score, meetsRequirements});
    }

    if (ranked.isEmpty()) {
        QJsonObject data;
        data.insert(QStringLiteral("library"), QStringLiteral("cable"));
        data.insert(QStringLiteral("candidates"), QJsonArray{});
        data.insert(QStringLiteral("selectedSection"), QJsonObject{});
        data.insert(QStringLiteral("meetsRequirements"), false);
        data.insert(QStringLiteral("message"), QStringLiteral("No cable section satisfied the requested filters."));
        return data;
    }

    std::sort(ranked.begin(), ranked.end(), [](const RankedCable& a, const RankedCable& b) {
        if (!qFuzzyCompare(a.score + 1.0, b.score + 1.0)) {
            return a.score < b.score;
        }
        return a.record.nominalDiameterMm < b.record.nominalDiameterMm;
    });

    const int selectedIndex = 0;
    const int outputCount = std::min(limit, static_cast<int>(ranked.size()));
    QJsonArray candidates;
    for (int index = 0; index < outputCount; ++index) {
        const RankedCable& rankedCable = ranked[static_cast<std::size_t>(index)];
        QJsonObject item = cableSelectionToJson(rankedCable.record);
        item.insert(QStringLiteral("deficit"), rankedCable.deficit);
        item.insert(QStringLiteral("score"), rankedCable.score);
        item.insert(QStringLiteral("meetsRequirements"), rankedCable.meetsRequirements);
        candidates.push_back(item);
    }

    const RankedCable& selected = ranked.front();
    QJsonObject data;
    data.insert(QStringLiteral("library"), QStringLiteral("cable"));
    data.insert(QStringLiteral("selectedIndex"), selectedIndex);
    data.insert(QStringLiteral("candidateCount"), static_cast<int>(ranked.size()));
    data.insert(QStringLiteral("selectedSection"), cableSelectionToJson(selected.record));
    data.insert(QStringLiteral("selectedScore"), selected.score);
    data.insert(QStringLiteral("meetsRequirements"), selected.meetsRequirements);
    data.insert(QStringLiteral("candidates"), candidates);
    data.insert(QStringLiteral("requirements"), selectionEcho(parameters));
    return data;
}

QVector<SteelProfileRecord> steelProfileLibrary(QString* errorMessage) {
    QVector<SteelProfileRecord> records;
    const QString path = libraryFilePath(QStringLiteral("steel_profile_library.json"));
    QFile file(path);
    const QJsonDocument document = file.open(QIODevice::ReadOnly | QIODevice::Text)
                                       ? QJsonDocument::fromJson(file.readAll())
                                       : QJsonDocument();
    const QJsonArray seriesArray = document.object().value(QStringLiteral("series")).toArray();
    if (seriesArray.isEmpty() && errorMessage != nullptr) {
        *errorMessage = QStringLiteral("Steel profile library file was not found or is invalid: %1").arg(path);
    }
    for (const QJsonValue& seriesValue : seriesArray) {
        const QJsonObject series = seriesValue.toObject();
        const QString shape = jsonString(series, QStringLiteral("shape")).trimmed().toLower();
        const QStringList fields = jsonStringList(series, QStringLiteral("fields"));
        const QJsonObject constants = series.value(QStringLiteral("constants")).toObject();
        if (shape.isEmpty() || fields.isEmpty()) {
            continue;
        }
        for (const QJsonValue& itemValue : series.value(QStringLiteral("items")).toArray()) {
            const QJsonArray row = itemValue.toArray();
            if (row.size() != fields.size() + 1 || row.at(0).toString().trimmed().isEmpty()) {
                continue;
            }
            SteelProfileRecord record;
            record.name = row.at(0).toString().trimmed();
            record.series = jsonString(series, QStringLiteral("key"));
            record.seriesLabel = jsonString(series, QStringLiteral("label"), record.series);
            record.standard = jsonString(series, QStringLiteral("standard"));
            record.shape = shape;
            QJsonObject parameters = constants;
            bool dimensionsValid = true;
            for (int index = 0; index < fields.size(); ++index) {
                const double valueMm = row.at(index + 1).toDouble(-1.0);
                dimensionsValid = dimensionsValid && std::isfinite(valueMm) && valueMm >= 0.0;
                parameters.insert(fields.at(index), valueMm * 1.0e-3);
            }
            if (!dimensionsValid) {
                continue;
            }
            parameters.insert(QStringLiteral("shape"), shape);
            parameters.insert(QStringLiteral("designation"), record.name);
            if (!record.standard.isEmpty()) {
                parameters.insert(QStringLiteral("standard"), record.standard);
            }
            record.sectionParameters = parameters;
            records.push_back(std::move(record));
        }
    }

    for (const TubeRecord& tube : loadTubeRecords(nullptr)) {
        const double outerDiameter = tube.outerDiameterMm * 1.0e-3;
        const double innerDiameter = std::max(0.0, outerDiameter - 2.0 * tube.thicknessMm * 1.0e-3);
        SteelProfileRecord record;
        record.name = tube.name;
        record.series = QStringLiteral("CHS");
        record.seriesLabel = QStringLiteral("圆钢管");
        record.shape = QStringLiteral("circular");
        record.sectionParameters = QJsonObject{
            {QStringLiteral("shape"), record.shape},
            {QStringLiteral("outerDiameter"), outerDiameter},
            {QStringLiteral("innerDiameter"), innerDiameter},
            {QStringLiteral("designation"), record.name},
        };
        records.push_back(std::move(record));
    }
    return records;
}

bool findCircularTubeSection(const QString& sectionName, QJsonObject* sectionOut, QString* errorMessage) {
    const QVector<TubeRecord> records = loadTubeRecords(errorMessage);
    for (const TubeRecord& record : records) {
        if (record.name.trimmed().compare(sectionName.trimmed(), Qt::CaseInsensitive) == 0) {
            if (sectionOut != nullptr) {
                *sectionOut = tubeSelectionToJson(record);
            }
            return true;
        }
    }
    if (errorMessage != nullptr) {
        *errorMessage = QStringLiteral("Circular tube section not found: %1").arg(sectionName);
    }
    return false;
}

bool findCableSection(const QString& sectionName, QJsonObject* sectionOut, QString* errorMessage) {
    const QVector<CableRecord> records = loadCableRecords(errorMessage);
    for (const CableRecord& record : records) {
        if (record.name.trimmed().compare(sectionName.trimmed(), Qt::CaseInsensitive) == 0) {
            if (sectionOut != nullptr) {
                *sectionOut = cableSelectionToJson(record);
            }
            return true;
        }
    }
    if (errorMessage != nullptr) {
        *errorMessage = QStringLiteral("Cable section not found: %1").arg(sectionName);
    }
    return false;
}

} // namespace gt::sections
