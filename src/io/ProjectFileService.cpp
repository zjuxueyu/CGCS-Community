#include "io/ProjectFileService.h"
#include "model/ModelContact.h"
#include "model/FaceSelection.h"
#include "model/SurfaceMigration.h"

#include <QByteArray>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QStringList>
#include <QVector3D>

#include <algorithm>
#include <cmath>
#include <memory>
#include <new>

#include "analysis/FormFindingResultFrame.h"
#include "model/AxialSpring.h"
#include "math/LinearAlgebra.h"

namespace {

const QByteArray kCompressedProjectMagic = QByteArrayLiteral("CGCSQZ1\n");
constexpr double kMeshVertexCoordinatePrecision = 1.0e-6;
constexpr int kDynamicFrictionForceRecoveryVersion = 2;

const gt::model::GuiModel* nonEmptyModel(const gt::model::GuiModel* model) {
    return model != nullptr && !model->generalizedNodes().empty() ? model : nullptr;
}

// Older equilibria stored moved meshes alongside a byte-for-byte copy of
// the original face picks. Replay only that known transition. Both the
// original and the replayed picks must validate against their own meshes.
void restoreSolvedContacts(const gt::model::GuiModel& original, gt::model::GuiModel& solved) {
    const auto rows = solved.modelContactOptions().value("surfaceContacts").toArray();
    if (rows.isEmpty() || rows != original.modelContactOptions().value("surfaceContacts").toArray()
        || gt::model::checkFaceReferences(solved, solved.modelContactOptions()).isEmpty()
        || !gt::model::checkFaceReferences(original, original.modelContactOptions()).isEmpty()) return;

    QSet<int> bodies;
    for (const auto& item : rows) {
        const auto row = item.toObject();
        for (const auto key : {"masterBody","slaveBody"}) bodies.insert(row.value(key).toInt());
    }
    std::unordered_map<int, gt::math::Vector3> coords;
    for (int id : bodies) {
        const auto* before = original.findGeneralizedNode(id);
        const auto* after = solved.findGeneralizedNode(id);
        if (!before || !after || before->kind != after->kind || before->meshFaces != after->meshFaces
            || before->meshFaceGroups != after->meshFaceGroups || before->meshParts != after->meshParts
            || before->subnodes.size() != after->subnodes.size()) return;
        for (size_t i=0; i<after->subnodes.size(); ++i) {
            const auto& s = after->subnodes[i];
            if (before->subnodes[i].id != s.id) return;
            coords.emplace(s.id, s.preciseLocalCoord);
        }
    }
    auto replay = original;
    if (!replay.applySolvedSubnodeCoords(coords, false)) return;
    for (int id : bodies)
        if (gt::model::faceGeometryKey(*replay.findGeneralizedNode(id))
            != gt::model::faceGeometryKey(*solved.findGeneralizedNode(id))) return;
    auto options = solved.modelContactOptions();
    options.insert("surfaceContacts", replay.modelContactOptions().value("surfaceContacts"));
    if (!gt::model::checkFaceReferences(solved, options).isEmpty()) return;
    const auto guess = solved.solutionGuess();
    if (!gt::model::setModelContactOptions(solved, options, nullptr, false)) return;
    solved.setSolutionGuess(guess);
    for (int id : bodies)
        solved.findGeneralizedNodeMutable(id)->meshParts = replay.findGeneralizedNode(id)->meshParts;
}

double roundedMeshCoordinate(double value) {
    if (!std::isfinite(value)) {
        return value;
    }
    return std::round(value / kMeshVertexCoordinatePrecision) * kMeshVertexCoordinatePrecision;
}

void reportProgress(const gt::io::ProjectLoadProgressCallback& callback,
                    int value,
                    int maximum,
                    const QString& message) {
    if (callback) {
        callback(value, maximum, message);
    }
}

QString ownedQString(const QString& value) {
    const QByteArray utf8 = value.toUtf8();
    return QString::fromUtf8(utf8.constData(), utf8.size());
}

QString inflationPressureModeToString(gt::model::InflationPressureMode mode) {
    return mode == gt::model::InflationPressureMode::SealedGas
               ? QStringLiteral("sealed_gas")
               : QStringLiteral("constant_pressure");
}

gt::model::InflationPressureMode inflationPressureModeFromString(const QString& value) {
    return value.trimmed().compare(QStringLiteral("sealed_gas"), Qt::CaseInsensitive) == 0
                   || value.trimmed().compare(QStringLiteral("sealedGas"), Qt::CaseInsensitive) == 0
               ? gt::model::InflationPressureMode::SealedGas
               : gt::model::InflationPressureMode::ConstantPressure;
}

QString inflationClosureModeToString(gt::model::InflationClosureMode mode) {
    return mode == gt::model::InflationClosureMode::AutoPlanarCap
               ? QStringLiteral("auto_planar_cap")
               : QStringLiteral("closed_surface");
}

gt::model::InflationClosureMode inflationClosureModeFromString(const QString& value) {
    return value.trimmed().compare(QStringLiteral("auto_planar_cap"), Qt::CaseInsensitive) == 0
                   || value.trimmed().compare(QStringLiteral("autoPlanarCap"), Qt::CaseInsensitive) == 0
               ? gt::model::InflationClosureMode::AutoPlanarCap
               : gt::model::InflationClosureMode::ClosedSurface;
}

bool writeProjectJsonFile(const QString& filePath,
                          const QJsonDocument& document,
                          QString* errorMessage) {
    QSaveFile file(filePath);
    if (!file.open(QIODevice::WriteOnly)) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }

    QByteArray payload;
    try {
        const QByteArray json = document.toJson(QJsonDocument::Compact);
        const QByteArray compressed = qCompress(json, 9);
        payload = kCompressedProjectMagic + compressed;
    } catch (const std::bad_alloc&) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Not enough memory to serialize and compress the project.");
        }
        return false;
    }

    if (file.write(payload) != payload.size()) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }
    if (!file.commit()) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }
    return true;
}

bool readProjectJsonFile(const QString& filePath,
                         QJsonDocument* document,
                         QString* errorMessage,
                         const gt::io::ProjectLoadProgressCallback& progressCallback = {}) {
    if (document == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Invalid project document target.");
        }
        return false;
    }

    reportProgress(progressCallback, 2, 100, QStringLiteral("Opening project file..."));
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }

    reportProgress(progressCallback, 8, 100, QStringLiteral("Reading project data..."));
    QByteArray data = file.readAll();
    if (data.startsWith(kCompressedProjectMagic)) {
        reportProgress(progressCallback, 18, 100, QStringLiteral("Decompressing project data..."));
        data = qUncompress(data.mid(kCompressedProjectMagic.size()));
        if (data.isEmpty()) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Compressed CGCS project data is invalid.");
            }
            return false;
        }
    }

    reportProgress(progressCallback, 32, 100, QStringLiteral("Parsing project JSON..."));
    QJsonParseError parseError;
    *document = QJsonDocument::fromJson(data, &parseError);
    if (parseError.error != QJsonParseError::NoError || !document->isObject()) {
        if (errorMessage != nullptr) {
            *errorMessage = parseError.errorString();
        }
        return false;
    }
    return true;
}

QJsonArray vec3ToJson(const QVector3D& value) {
    return QJsonArray{value.x(), value.y(), value.z()};
}

QJsonArray vec3PreciseToJson(const gt::math::Vector3& value) {
    return QJsonArray{value(0), value(1), value(2)};
}

QJsonArray vec3ListToJson(const std::vector<QVector3D>& values) {
    QJsonArray array;
    for (const QVector3D& value : values) {
        array.append(vec3ToJson(value));
    }
    return array;
}

QJsonArray meshVec3ListToJson(const std::vector<QVector3D>& values) {
    QJsonArray array;
    for (const QVector3D& value : values) {
        array.append(roundedMeshCoordinate(value.x()));
        array.append(roundedMeshCoordinate(value.y()));
        array.append(roundedMeshCoordinate(value.z()));
    }
    return array;
}

QVector3D vec3FromJson(const QJsonValue& value) {
    const QJsonArray array = value.toArray();
    if (array.size() < 3) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }
    return QVector3D(static_cast<float>(array.at(0).toDouble()),
                     static_cast<float>(array.at(1).toDouble()),
                     static_cast<float>(array.at(2).toDouble()));
}

gt::math::Vector3 vec3PreciseFromJson(const QJsonValue& value) {
    const QJsonArray array = value.toArray();
    if (array.size() < 3) {
        return gt::math::Vector3::Zero();
    }
    return gt::math::Vector3(array.at(0).toDouble(),
                             array.at(1).toDouble(),
                             array.at(2).toDouble());
}

std::vector<QVector3D> vec3ListFromJson(const QJsonValue& value) {
    std::vector<QVector3D> values;
    const QJsonArray array = value.toArray();
    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        values.push_back(vec3FromJson(entry));
    }
    return values;
}

std::vector<QVector3D> meshVec3ListFromJson(const QJsonValue& value) {
    const QJsonArray array = value.toArray();
    if (array.isEmpty()) {
        return {};
    }
    if (array.at(0).isArray()) {
        return vec3ListFromJson(value);
    }

    std::vector<QVector3D> values;
    values.reserve(static_cast<std::size_t>(array.size() / 3));
    for (int idx = 0; idx + 2 < array.size(); idx += 3) {
        values.push_back(QVector3D(static_cast<float>(array.at(idx).toDouble()),
                                   static_cast<float>(array.at(idx + 1).toDouble()),
                                   static_cast<float>(array.at(idx + 2).toDouble())));
    }
    return values;
}

QJsonArray intVectorToJson(const std::vector<int>& values) {
    QJsonArray array;
    for (int value : values) {
        array.append(value);
    }
    return array;
}

std::vector<int> intVectorFromJson(const QJsonValue& value) {
    std::vector<int> values;
    const QJsonArray array = value.toArray();
    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        values.push_back(entry.toInt());
    }
    return values;
}

QJsonArray faceListToJson(const std::vector<std::array<int, 3>>& values) {
    QJsonArray array;
    for (const auto& face : values) {
        array.append(face[0]);
        array.append(face[1]);
        array.append(face[2]);
    }
    return array;
}

std::vector<std::array<int, 3>> faceListFromJson(const QJsonValue& value) {
    std::vector<std::array<int, 3>> values;
    const QJsonArray array = value.toArray();
    if (array.isEmpty()) {
        return values;
    }
    if (!array.at(0).isArray()) {
        values.reserve(static_cast<std::size_t>(array.size() / 3));
        for (int idx = 0; idx + 2 < array.size(); idx += 3) {
            values.push_back({
                array.at(idx).toInt(),
                array.at(idx + 1).toInt(),
                array.at(idx + 2).toInt()
            });
        }
        return values;
    }

    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        const QJsonArray faceArray = entry.toArray();
        if (faceArray.size() < 3) {
            continue;
        }
        values.push_back({
            faceArray.at(0).toInt(),
            faceArray.at(1).toInt(),
            faceArray.at(2).toInt()
        });
    }
    return values;
}

QJsonArray boolVectorToJson(const std::vector<bool>& values) {
    QJsonArray array;
    for (bool value : values) {
        array.append(value);
    }
    return array;
}

std::vector<bool> boolVectorFromJson(const QJsonValue& value) {
    std::vector<bool> values;
    const QJsonArray array = value.toArray();
    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        values.push_back(entry.toBool(false));
    }
    return values;
}

QJsonArray doubleVectorToJson(const std::vector<double>& values) {
    QJsonArray array;
    for (double value : values) {
        array.append(value);
    }
    return array;
}

std::vector<double> doubleVectorFromJson(const QJsonValue& value) {
    std::vector<double> values;
    const QJsonArray array = value.toArray();
    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        values.push_back(entry.toDouble());
    }
    return values;
}

QJsonObject unitInputMetadataToJson(const QHash<QString, gt::model::UnitInputRecord>& metadata) {
    QJsonObject object;
    for (auto it = metadata.constBegin(); it != metadata.constEnd(); ++it) {
        if (it.key().trimmed().isEmpty()) {
            continue;
        }
        QJsonObject recordObject;
        recordObject.insert(QStringLiteral("quantity"), it.value().quantity);
        recordObject.insert(QStringLiteral("value"), it.value().value);
        recordObject.insert(QStringLiteral("unit"), it.value().unit);
        object.insert(it.key(), recordObject);
    }
    return object;
}

QHash<QString, gt::model::UnitInputRecord> unitInputMetadataFromJson(const QJsonValue& value) {
    QHash<QString, gt::model::UnitInputRecord> metadata;
    const QJsonObject object = value.toObject();
    for (auto it = object.constBegin(); it != object.constEnd(); ++it) {
        const QString key = it.key().trimmed();
        if (key.isEmpty()) {
            continue;
        }
        const QJsonObject recordObject = it.value().toObject();
        gt::model::UnitInputRecord record;
        record.quantity = ownedQString(recordObject.value(QStringLiteral("quantity")).toString());
        record.value = recordObject.value(QStringLiteral("value")).toDouble();
        record.unit = ownedQString(recordObject.value(QStringLiteral("unit")).toString());
        metadata.insert(key, record);
    }
    return metadata;
}

QJsonArray vec3PreciseListToJson(const std::vector<gt::math::Vector3>& values) {
    QJsonArray array;
    for (const gt::math::Vector3& value : values) {
        array.append(vec3PreciseToJson(value));
    }
    return array;
}

std::vector<gt::math::Vector3> vec3PreciseListFromJson(const QJsonValue& value) {
    std::vector<gt::math::Vector3> values;
    const QJsonArray array = value.toArray();
    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        values.push_back(vec3PreciseFromJson(entry));
    }
    return values;
}

QJsonArray drivenElementRangesToJson(const std::vector<gt::analysis::DrivenElementDriveRange>& ranges) {
    QJsonArray array;
    for (const gt::analysis::DrivenElementDriveRange& range : ranges) {
        if (range.elementId <= 0) {
            continue;
        }
        QJsonObject object;
        object.insert(QStringLiteral("elementId"), range.elementId);
        object.insert(QStringLiteral("segmentIndex"), range.segmentIndex);
        object.insert(QStringLiteral("startDelta"), range.startDelta);
        object.insert(QStringLiteral("endDelta"), range.endDelta);
        object.insert(QStringLiteral("startStep"), range.startStep);
        object.insert(QStringLiteral("endStep"), range.endStep);
        array.append(object);
    }
    return array;
}

std::vector<gt::analysis::DrivenElementDriveRange> drivenElementRangesFromJson(const QJsonValue& value) {
    std::vector<gt::analysis::DrivenElementDriveRange> ranges;
    const QJsonArray array = value.toArray();
    ranges.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        const QJsonObject object = entry.toObject();
        gt::analysis::DrivenElementDriveRange range;
        range.elementId = object.value(QStringLiteral("elementId")).toInt();
        range.segmentIndex = object.value(QStringLiteral("segmentIndex")).toInt(0);
        range.startDelta = object.value(QStringLiteral("startDelta")).toDouble(0.0);
        range.endDelta = object.value(QStringLiteral("endDelta")).toDouble(0.0);
        range.startStep = object.value(QStringLiteral("startStep")).toInt(1);
        range.endStep = object.value(QStringLiteral("endStep")).toInt(0);
        if (range.elementId > 0) {
            ranges.push_back(range);
        }
    }
    return ranges;
}

QJsonArray drivenJointRangesToJson(const std::vector<gt::analysis::DrivenJointDriveRange>& ranges) {
    QJsonArray array;
    for (const gt::analysis::DrivenJointDriveRange& range : ranges) {
        if (range.constraintId <= 0) {
            continue;
        }
        QJsonObject object;
        object.insert(QStringLiteral("constraintId"), range.constraintId);
        object.insert(QStringLiteral("jointType"), range.jointType);
        object.insert(QStringLiteral("coordinate"), range.coordinate);
        object.insert(QStringLiteral("startValue"), range.startValue);
        object.insert(QStringLiteral("endValue"), range.endValue);
        object.insert(QStringLiteral("startStep"), range.startStep);
        object.insert(QStringLiteral("endStep"), range.endStep);
        array.append(object);
    }
    return array;
}

std::vector<gt::analysis::DrivenJointDriveRange> drivenJointRangesFromJson(const QJsonValue& value) {
    std::vector<gt::analysis::DrivenJointDriveRange> ranges;
    const QJsonArray array = value.toArray();
    ranges.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        const QJsonObject object = entry.toObject();
        gt::analysis::DrivenJointDriveRange range;
        range.constraintId = object.value(QStringLiteral("constraintId")).toInt();
        range.jointType = object.value(QStringLiteral("jointType")).toString();
        range.coordinate = object.value(QStringLiteral("coordinate")).toString();
        range.startValue = object.value(QStringLiteral("startValue")).toDouble(0.0);
        range.endValue = object.value(QStringLiteral("endValue")).toDouble(0.0);
        range.startStep = object.value(QStringLiteral("startStep")).toInt(1);
        range.endStep = object.value(QStringLiteral("endStep")).toInt(0);
        if (range.constraintId > 0) {
            ranges.push_back(range);
        }
    }
    return ranges;
}

QJsonArray drivenSupportRangesToJson(const std::vector<gt::analysis::DrivenSupportDriveRange>& ranges) {
    QJsonArray array;
    for (const gt::analysis::DrivenSupportDriveRange& range : ranges) {
        if (range.constraintId <= 0) {
            continue;
        }
        QJsonObject object;
        object.insert(QStringLiteral("constraintId"), range.constraintId);
        object.insert(QStringLiteral("displacementX"), range.displacement.x());
        object.insert(QStringLiteral("displacementY"), range.displacement.y());
        object.insert(QStringLiteral("displacementZ"), range.displacement.z());
        object.insert(QStringLiteral("startStep"), range.startStep);
        object.insert(QStringLiteral("endStep"), range.endStep);
        array.append(object);
    }
    return array;
}

std::vector<gt::analysis::DrivenSupportDriveRange> drivenSupportRangesFromJson(const QJsonValue& value) {
    std::vector<gt::analysis::DrivenSupportDriveRange> ranges;
    const QJsonArray array = value.toArray();
    ranges.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        const QJsonObject object = entry.toObject();
        gt::analysis::DrivenSupportDriveRange range;
        range.constraintId = object.value(QStringLiteral("constraintId")).toInt();
        range.displacement = gt::math::Vector3(object.value(QStringLiteral("displacementX")).toDouble(0.0),
                                               object.value(QStringLiteral("displacementY")).toDouble(0.0),
                                               object.value(QStringLiteral("displacementZ")).toDouble(0.0));
        // 兼容早期"方向向量 + 位移标量"的写法：折算成等效的位移向量。
        if (range.displacement.isZero(0.0) && object.contains(QStringLiteral("endDisplacement"))) {
            const gt::math::Vector3 legacyDirection(
                object.value(QStringLiteral("directionX")).toDouble(0.0),
                object.value(QStringLiteral("directionY")).toDouble(0.0),
                object.value(QStringLiteral("directionZ")).toDouble(1.0));
            const double legacyNorm = legacyDirection.norm();
            if (legacyNorm > 1.0e-12) {
                range.displacement = legacyDirection / legacyNorm
                                     * object.value(QStringLiteral("endDisplacement")).toDouble(0.0);
            }
        }
        range.startStep = object.value(QStringLiteral("startStep")).toInt(1);
        range.endStep = object.value(QStringLiteral("endStep")).toInt(0);
        if (range.constraintId > 0) {
            ranges.push_back(range);
        }
    }
    return ranges;
}

QJsonArray drivenInflationRangesToJson(const std::vector<gt::analysis::DrivenInflationDriveRange>& ranges) {
    QJsonArray array;
    for (const gt::analysis::DrivenInflationDriveRange& range : ranges) {
        const int chamberId = range.chamberId > 0 ? range.chamberId : range.loadId;
        if (chamberId <= 0) {
            continue;
        }
        QJsonObject object;
        object.insert(QStringLiteral("loadId"), range.loadId);
        object.insert(QStringLiteral("chamberId"), chamberId);
        object.insert(QStringLiteral("targetMembraneElementIds"), intVectorToJson(range.targetMembraneElementIds));
        object.insert(QStringLiteral("closureMode"),
                      range.closureMode == gt::model::InflationClosureMode::AutoPlanarCap
                          ? QStringLiteral("auto_planar_cap")
                          : QStringLiteral("closed_surface"));
        object.insert(QStringLiteral("externalPressure"), range.externalPressure);
        object.insert(QStringLiteral("gasTemperature"), range.gasTemperature);
        object.insert(QStringLiteral("volumeRegularization"), range.volumeRegularization);
        object.insert(QStringLiteral("reverseDirection"), range.reverseDirection);
        object.insert(QStringLiteral("startVolumeDelta"), range.startVolumeDelta);
        object.insert(QStringLiteral("endVolumeDelta"), range.endVolumeDelta);
        object.insert(QStringLiteral("startGaugePressure"), range.startGaugePressure);
        object.insert(QStringLiteral("endGaugePressure"), range.endGaugePressure);
        object.insert(QStringLiteral("startStep"), range.startStep);
        object.insert(QStringLiteral("endStep"), range.endStep);
        array.append(object);
    }
    return array;
}

std::vector<gt::analysis::DrivenInflationDriveRange> drivenInflationRangesFromJson(const QJsonValue& value) {
    std::vector<gt::analysis::DrivenInflationDriveRange> ranges;
    const QJsonArray array = value.toArray();
    ranges.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        const QJsonObject object = entry.toObject();
        gt::analysis::DrivenInflationDriveRange range;
        range.loadId = object.value(QStringLiteral("loadId")).toInt();
        range.chamberId = object.value(QStringLiteral("chamberId")).toInt(range.loadId);
        range.targetMembraneElementIds = intVectorFromJson(object.value(QStringLiteral("targetMembraneElementIds")));
        const QString closureMode =
            object.value(QStringLiteral("closureMode")).toString(QStringLiteral("closed_surface")).trimmed().toLower();
        range.closureMode =
            closureMode == QStringLiteral("auto_planar_cap")
                ? gt::model::InflationClosureMode::AutoPlanarCap
                : gt::model::InflationClosureMode::ClosedSurface;
        range.externalPressure = object.value(QStringLiteral("externalPressure")).toDouble(101325.0);
        range.gasTemperature = object.value(QStringLiteral("gasTemperature")).toDouble(293.15);
        range.volumeRegularization = object.value(QStringLiteral("volumeRegularization")).toDouble(0.0);
        range.reverseDirection = object.value(QStringLiteral("reverseDirection")).toBool(false);
        range.startVolumeDelta = object.value(QStringLiteral("startVolumeDelta")).toDouble(0.0);
        range.endVolumeDelta = object.value(QStringLiteral("endVolumeDelta")).toDouble(0.0);
        range.startGaugePressure = object.value(QStringLiteral("startGaugePressure")).toDouble(0.0);
        range.endGaugePressure = object.value(QStringLiteral("endGaugePressure")).toDouble(0.0);
        range.startStep = object.value(QStringLiteral("startStep")).toInt(1);
        range.endStep = object.value(QStringLiteral("endStep")).toInt(0);
        if (range.chamberId > 0) {
            ranges.push_back(range);
        }
    }
    return ranges;
}

QJsonObject groundContactOptionsToJson(const gt::model::GroundContactOptions& options) {
    QJsonObject object;
    object.insert(QStringLiteral("enabled"), options.enabled);
    object.insert(QStringLiteral("groundZ"), options.groundZ);
    object.insert(QStringLiteral("stiffness"), options.stiffness);
    object.insert(QStringLiteral("activationDistance"), options.activationDistance);
    object.insert(QStringLiteral("smoothWidth"), options.smoothWidth);
    object.insert(QStringLiteral("dampingRatio"), options.dampingRatio);
    object.insert(QStringLiteral("planeSize"), options.planeSize);
    return object;
}

gt::model::GroundContactOptions groundContactOptionsFromJson(const QJsonValue& value) {
    gt::model::GroundContactOptions options;
    const QJsonObject object = value.toObject();
    options.enabled = object.value(QStringLiteral("enabled")).toBool(options.enabled);
    options.groundZ = object.value(QStringLiteral("groundZ")).toDouble(options.groundZ);
    options.stiffness = object.contains(QStringLiteral("stiffness"))
                            ? object.value(QStringLiteral("stiffness")).toDouble(options.stiffness)
                            : object.value(QStringLiteral("penaltyStiffness")).toDouble(options.stiffness);
    options.activationDistance =
        object.value(QStringLiteral("activationDistance")).toDouble(options.activationDistance);
    options.smoothWidth = object.value(QStringLiteral("smoothWidth")).toDouble(options.smoothWidth);
    options.dampingRatio =
        object.value(QStringLiteral("dampingRatio")).toDouble(options.dampingRatio);
    options.planeSize = object.value(QStringLiteral("planeSize")).toDouble(options.planeSize);
    options.stiffness = std::max(0.0, options.stiffness);
    options.smoothWidth = std::max(1.0e-12, options.smoothWidth);
    options.dampingRatio = std::clamp(options.dampingRatio, 0.0, 5.0);
    options.planeSize = std::max(1.0, options.planeSize);
    return options;
}

void applyLegacyModellingGroundContact(const QJsonObject& root, gt::model::GuiModel& guiModel) {
    if (guiModel.groundContactOptions().enabled) {
        return;
    }
    const QString legacyKey = root.contains(QStringLiteral("modellingGroundContact"))
                                  ? QStringLiteral("modellingGroundContact")
                                  : QStringLiteral("groundContact");
    if (!root.contains(legacyKey)) {
        return;
    }
    guiModel.setGroundContactOptions(groundContactOptionsFromJson(root.value(legacyKey)), false);
}

QJsonArray stringVectorToJson(const std::vector<QString>& values) {
    QJsonArray array;
    for (const auto& value : values) {
        array.append(value);
    }
    return array;
}

std::vector<QString> stringVectorFromJson(const QJsonValue& value) {
    std::vector<QString> values;
    const QJsonArray array = value.toArray();
    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        values.push_back(entry.toString());
    }
    return values;
}

QJsonArray denseVectorToJson(const gt::math::Vector& values) {
    QJsonArray array;
    for (int idx = 0; idx < values.size(); ++idx) {
        array.append(values(idx));
    }
    return array;
}

gt::math::Vector denseVectorFromJson(const QJsonValue& value) {
    const QJsonArray array = value.toArray();
    gt::math::Vector values = gt::math::Vector::Zero(array.size());
    for (int idx = 0; idx < array.size(); ++idx) {
        values(idx) = array.at(idx).toDouble();
    }
    return values;
}

QJsonArray dynamicNodalInitialValuesToJson(
    const std::vector<std::array<double, 4>>& values) {
    QJsonArray array;
    for (const std::array<double, 4>& value : values) {
        array.append(value[0]);
        array.append(value[1]);
        array.append(value[2]);
        array.append(value[3]);
    }
    return array;
}

std::vector<std::array<double, 4>> dynamicNodalInitialValuesFromJson(
    const QJsonValue& value) {
    const QJsonArray array = value.toArray();
    std::vector<std::array<double, 4>> values;
    if (array.isEmpty()) {
        return values;
    }

    // The persisted form is a compact flat array. Also accept arrays of four-value rows so
    // programmatically generated projects remain easy to author and forward-compatible.
    if (array.at(0).isArray()) {
        values.reserve(static_cast<std::size_t>(array.size()));
        for (const QJsonValue& entry : array) {
            const QJsonArray row = entry.toArray();
            if (row.size() < 4) {
                continue;
            }
            values.push_back({row.at(0).toDouble(),
                              row.at(1).toDouble(),
                              row.at(2).toDouble(),
                              row.at(3).toDouble()});
        }
        return values;
    }

    values.reserve(static_cast<std::size_t>(array.size() / 4));
    for (int idx = 0; idx + 3 < array.size(); idx += 4) {
        values.push_back({array.at(idx).toDouble(),
                          array.at(idx + 1).toDouble(),
                          array.at(idx + 2).toDouble(),
                          array.at(idx + 3).toDouble()});
    }
    return values;
}

QJsonArray denseMatrixToJson(const gt::math::Matrix& values) {
    QJsonArray rows;
    for (int row = 0; row < values.rows(); ++row) {
        QJsonArray rowArray;
        for (int col = 0; col < values.cols(); ++col) {
            rowArray.append(values(row, col));
        }
        rows.append(rowArray);
    }
    return rows;
}

gt::math::Matrix denseMatrixFromJson(const QJsonValue& value) {
    const QJsonArray rows = value.toArray();
    if (rows.isEmpty()) {
        return gt::math::Matrix::Zero(0, 0);
    }
    const int rowCount = rows.size();
    int colCount = 0;
    for (const QJsonValue& rowValue : rows) {
        colCount = std::max(colCount, static_cast<int>(rowValue.toArray().size()));
    }
    gt::math::Matrix matrix = gt::math::Matrix::Zero(rowCount, colCount);
    for (int row = 0; row < rowCount; ++row) {
        const QJsonArray rowArray = rows.at(row).toArray();
        for (int col = 0; col < rowArray.size(); ++col) {
            matrix(row, col) = rowArray.at(col).toDouble();
        }
    }
    return matrix;
}

// Keep legacy projects byte-compatible when no visual override was requested.
void writeAppearance(QJsonObject& object, const gt::rendering::AssetAppearance& a) {
    if (a == gt::rendering::AssetAppearance{}) return;
    QJsonObject style;
    if (!a.material.isEmpty()) style.insert("material", a.material);
    if (a.color.isValid()) style.insert("color", a.color.name(QColor::HexArgb));
    if (a.diameter > 0.) style.insert("diameter", a.diameter);
    if (a.metalness >= 0.) style.insert("metalness", a.metalness);
    if (a.roughness >= 0.) style.insert("roughness", a.roughness);
    object.insert("appearance", style);
}

gt::rendering::AssetAppearance readAppearance(const QJsonObject& object) {
    gt::rendering::AssetAppearance a;
    const auto style = object.value("appearance").toObject();
    if (style.isEmpty()) return a;
    a.material = ownedQString(style.value("material").toString()).trimmed().toLower();
    if (style.contains("color")) a.color = QColor(style.value("color").toString());
    a.diameter = std::clamp(style.value("diameter").toDouble(), 0., 1.e6);
    const auto channel = [&](const QString& key) {
        const double value = style.value(key).toDouble(-1.);
        return value >= 0. ? std::min(1., value) : -1.;
    };
    a.metalness = channel("metalness");
    a.roughness = channel("roughness");
    return a;
}

void writeCollisionProxy(QJsonObject& object, const gt::model::CollisionProxy& proxy) {
    using Shape = gt::model::CollisionProxy::Shape;
    if (proxy.shape == Shape::Automatic) return;
    QJsonObject settings;
    if (proxy.shape == Shape::Sphere) {
        settings.insert("shape", "sphere");
        settings.insert("radius", proxy.radius);
    } else if (proxy.shape == Shape::Box) {
        settings.insert("shape", "box");
        settings.insert("size", QJsonArray{proxy.boxSize[0], proxy.boxSize[1], proxy.boxSize[2]});
    } else {
        settings.insert("shape", "disabled");
    }
    object.insert("collisionProxy", settings);
}

gt::model::CollisionProxy readCollisionProxy(const QJsonObject& object) {
    gt::model::CollisionProxy proxy;
    using Shape = gt::model::CollisionProxy::Shape;
    const auto settings = object.value("collisionProxy").toObject();
    const auto shape = settings.value("shape").toString();
    if (shape == "disabled") {
        proxy.shape = Shape::Disabled;
    } else if (shape == "sphere") {
        proxy.shape = Shape::Sphere;
        proxy.radius = std::clamp(settings.value("radius").toDouble(), 0., 1.e6);
    } else if (shape == "box") {
        proxy.shape = Shape::Box;
        const auto size = settings.value("size").toArray();
        for (int i = 0; i < 3 && i < size.size(); ++i)
            proxy.boxSize[i] = std::clamp(size.at(i).toDouble(), 0., 1.e6);
    }
    return proxy;
}

QJsonObject serializeGuiModelObject(const gt::model::GuiModel& guiModel) {
    QJsonObject root;

    QJsonArray nodes;
    for (const auto& node : guiModel.generalizedNodes()) {
        QJsonObject nodeObject;
        nodeObject.insert(QStringLiteral("id"), node.id);
        writeAppearance(nodeObject, node.appearance);
        writeCollisionProxy(nodeObject, node.collision);
        nodeObject.insert(QStringLiteral("name"), node.name);
        nodeObject.insert(QStringLiteral("kind"), node.kind);
        nodeObject.insert(QStringLiteral("mass"), node.mass);
        nodeObject.insert(QStringLiteral("density"), node.density);
        nodeObject.insert(QStringLiteral("rotationalDofsEnabled"), node.rotationalDofsEnabled);
        nodeObject.insert(QStringLiteral("sourceFile"), node.sourceFile);
        nodeObject.insert(QStringLiteral("meshVertices"), meshVec3ListToJson(node.meshVertices));
        nodeObject.insert(QStringLiteral("meshFaces"), faceListToJson(node.meshFaces));
        if (!node.meshParts.isEmpty()) nodeObject["meshParts"] = node.meshParts;
        if (!node.meshFaceGroups.empty() && node.meshFaceGroups.size() == node.meshFaces.size()) {
            nodeObject.insert(QStringLiteral("meshFaceGroups"), intVectorToJson(node.meshFaceGroups));
        }
        nodeObject.insert(QStringLiteral("candidatePoints"), vec3ListToJson(node.candidatePoints));
        nodeObject.insert(QStringLiteral("selectedAnchorMask"), boolVectorToJson(node.selectedAnchorMask));
        if (!node.realJoint.isEmpty()) nodeObject.insert(QStringLiteral("realJoint"), node.realJoint);
        if (!node.geometryLink.isEmpty()) nodeObject.insert(QStringLiteral("geometryLink"), node.geometryLink);

        QJsonArray subnodes;
        for (const auto& subnode : node.subnodes) {
            QJsonObject subnodeObject;
            subnodeObject.insert(QStringLiteral("id"), subnode.id);
            subnodeObject.insert(QStringLiteral("name"), subnode.name);
            subnodeObject.insert(QStringLiteral("localCoord"), vec3PreciseToJson(subnode.preciseLocalCoord));
            subnodeObject.insert(QStringLiteral("active"), subnode.active);
            subnodes.append(subnodeObject);
        }
        nodeObject.insert(QStringLiteral("subnodes"), subnodes);
        nodes.append(nodeObject);
    }
    root.insert(QStringLiteral("generalizedNodes"), nodes);

    QJsonArray elements;
    for (const auto& element : guiModel.elements()) {
        QJsonObject elementObject;
        elementObject.insert(QStringLiteral("id"), element.id);
        writeAppearance(elementObject, element.appearance);
        elementObject.insert(QStringLiteral("name"), element.name);
        elementObject.insert(QStringLiteral("family"), element.family);
        elementObject.insert(QStringLiteral("analysisType"), element.analysisType);
        elementObject.insert(QStringLiteral("role"), element.role);
        elementObject.insert(QStringLiteral("subnodeIds"), intVectorToJson(element.subnodeIds));
        elementObject.insert(QStringLiteral("forceValue"), element.forceValue);
        elementObject.insert(QStringLiteral("stiffness"), element.stiffness);
        elementObject.insert(QStringLiteral("restLength"), element.restLength);
        elementObject.insert(QStringLiteral("rhoOverE"), element.rhoOverE);
        elementObject.insert(QStringLiteral("elasticModulus"), element.elasticModulus);
        elementObject.insert(QStringLiteral("area"), element.area);
        elementObject.insert(QStringLiteral("density"), element.density);
        elementObject.insert(QStringLiteral("poissonRatio"), element.poissonRatio);
        elementObject.insert(QStringLiteral("thickness"), element.thickness);
        elementObject.insert(QStringLiteral("membraneMaterialModel"), element.membraneMaterialModel);
        elementObject.insert(QStringLiteral("membraneE1"), element.membraneE1);
        elementObject.insert(QStringLiteral("membraneE2"), element.membraneE2);
        elementObject.insert(QStringLiteral("membraneG12"), element.membraneG12);
        elementObject.insert(QStringLiteral("membraneNu12"), element.membraneNu12);
        elementObject.insert(QStringLiteral("membraneMaterialAngle"), element.membraneMaterialAngle);
        elementObject.insert(QStringLiteral("sectionLibraryKind"), element.sectionLibraryKind);
        elementObject.insert(QStringLiteral("sectionName"), element.sectionName);
        elementObject.insert(QStringLiteral("sectionParameters"), element.sectionParameters);
        elementObject.insert(QStringLiteral("frictionEnabled"), element.frictionEnabled);
        elementObject.insert(QStringLiteral("frictionWrapAngles"),
                             doubleVectorToJson(element.frictionWrapAngles));
        elementObject.insert(QStringLiteral("contactDistance"), element.contactDistance);
        elementObject.insert(QStringLiteral("contactActivationDistance"),
                             element.contactActivationDistance);
        elementObject.insert(QStringLiteral("contactSmoothWidth"), element.contactSmoothWidth);
        elementObject.insert(QStringLiteral("contactDampingRatio"), element.contactDampingRatio);
        elementObject.insert(QStringLiteral("contactMode"), element.contactMode);
        elementObject.insert(QStringLiteral("referenceMetric"),
                             QJsonArray{element.referenceMetric[0],
                                        element.referenceMetric[1],
                                        element.referenceMetric[2]});
        elementObject.insert(QStringLiteral("membraneBoundarySegment"), element.membraneBoundarySegment);
        elementObject.insert(QStringLiteral("membraneBoundarySourceElementId"),
                             element.membraneBoundarySourceElementId);
        elementObject.insert(QStringLiteral("membraneBoundarySourceStartSubnodeId"),
                             element.membraneBoundarySourceStartSubnodeId);
        elementObject.insert(QStringLiteral("membraneBoundarySourceEndSubnodeId"),
                             element.membraneBoundarySourceEndSubnodeId);
        elements.append(elementObject);
    }
    root.insert(QStringLiteral("elements"), elements);

    QJsonArray loadGroups;
    for (const auto& group : guiModel.loadGroups()) {
        QJsonObject groupObject;
        groupObject.insert(QStringLiteral("id"), group.id);
        groupObject.insert(QStringLiteral("name"), group.name);
        groupObject.insert(QStringLiteral("autoGenerated"), group.autoGenerated);
        loadGroups.append(groupObject);
    }
    root.insert(QStringLiteral("loadGroups"), loadGroups);

    QJsonArray loads;
    for (const auto& load : guiModel.loads()) {
        QJsonObject loadObject;
        loadObject.insert(QStringLiteral("id"), load.id);
        loadObject.insert(QStringLiteral("name"), load.name);
        loadObject.insert(QStringLiteral("targetSubnodeId"), load.targetSubnodeId);
        loadObject.insert(QStringLiteral("groupId"), load.groupId);
        loadObject.insert(QStringLiteral("force"), vec3PreciseToJson(load.preciseForce));
        loads.append(loadObject);
    }
    root.insert(QStringLiteral("loads"), loads);

    QJsonArray lineLoads;
    for (const auto& load : guiModel.lineLoads()) {
        QJsonObject loadObject;
        loadObject.insert(QStringLiteral("id"), load.id);
        loadObject.insert(QStringLiteral("name"), load.name);
        loadObject.insert(QStringLiteral("groupId"), load.groupId);
        loadObject.insert(QStringLiteral("targetKind"),
                          load.targetKind == gt::model::LineLoadTargetKind::BeamElement
                              ? QStringLiteral("BeamElement")
                              : QStringLiteral("LineElement"));
        loadObject.insert(QStringLiteral("targetElementId"), load.targetElementId);
        loadObject.insert(QStringLiteral("load"), vec3PreciseToJson(load.preciseLoad));
        loadObject.insert(QStringLiteral("referenceLength"), load.referenceLength);
        lineLoads.append(loadObject);
    }
    root.insert(QStringLiteral("lineLoads"), lineLoads);

    QJsonArray surfaceLoads;
    for (const auto& load : guiModel.surfaceLoads()) {
        QJsonObject loadObject;
        loadObject.insert(QStringLiteral("id"), load.id);
        loadObject.insert(QStringLiteral("name"), load.name);
        loadObject.insert(QStringLiteral("groupId"), load.groupId);
        loadObject.insert(QStringLiteral("targetSubnodeIds"), intVectorToJson(load.targetSubnodeIds));
        loadObject.insert(QStringLiteral("load"), vec3PreciseToJson(load.preciseLoad));
        loadObject.insert(QStringLiteral("referenceArea"), load.referenceArea);
        surfaceLoads.append(loadObject);
    }
    root.insert(QStringLiteral("surfaceLoads"), surfaceLoads);

    QJsonArray temperatureLoads;
    for (const auto& load : guiModel.temperatureLoads()) {
        QJsonObject loadObject;
        loadObject.insert(QStringLiteral("id"), load.id);
        loadObject.insert(QStringLiteral("name"), load.name);
        loadObject.insert(QStringLiteral("groupId"), load.groupId);
        loadObject.insert(QStringLiteral("deltaTemperature"), load.deltaTemperature);
        loadObject.insert(QStringLiteral("thermalExpansionCoefficient"), load.thermalExpansionCoefficient);
        QJsonArray targets;
        for (const auto& target : load.targets) {
            QJsonObject targetObject;
            targetObject.insert(QStringLiteral("targetKind"),
                                target.kind == gt::model::TemperatureLoadTargetKind::BeamElement
                                    ? QStringLiteral("BeamElement")
                                    : QStringLiteral("LineElement"));
            targetObject.insert(QStringLiteral("targetElementId"), target.elementId);
            targets.append(targetObject);
        }
        loadObject.insert(QStringLiteral("targets"), targets);
        temperatureLoads.append(loadObject);
    }
    root.insert(QStringLiteral("temperatureLoads"), temperatureLoads);

    QJsonArray inflationLoads;
    for (const auto& load : guiModel.inflationLoads()) {
        QJsonObject loadObject;
        loadObject.insert(QStringLiteral("id"), load.id);
        loadObject.insert(QStringLiteral("name"), load.name);
        loadObject.insert(QStringLiteral("groupId"), load.groupId);
        loadObject.insert(QStringLiteral("targetMembraneElementIds"),
                          intVectorToJson(load.targetMembraneElementIds));
        loadObject.insert(QStringLiteral("pressureMode"), inflationPressureModeToString(load.pressureMode));
        loadObject.insert(QStringLiteral("initialGaugePressure"), load.initialGaugePressure);
        loadObject.insert(QStringLiteral("externalPressure"), load.externalPressure);
        loadObject.insert(QStringLiteral("referenceVolume"), load.referenceVolume);
        loadObject.insert(QStringLiteral("gasTemperature"), load.gasTemperature);
        loadObject.insert(QStringLiteral("volumeRegularization"), load.volumeRegularization);
        loadObject.insert(QStringLiteral("closureMode"), inflationClosureModeToString(load.closureMode));
        loadObject.insert(QStringLiteral("reverseDirection"), load.reverseDirection);
        inflationLoads.append(loadObject);
    }
    root.insert(QStringLiteral("inflationLoads"), inflationLoads);

    QJsonArray constraints;
    for (const auto& constraint : guiModel.constraints()) {
        QJsonObject constraintObject;
        constraintObject.insert(QStringLiteral("id"), constraint.id);
        constraintObject.insert(QStringLiteral("name"), constraint.name);
        constraintObject.insert(QStringLiteral("type"), constraint.type);
        constraintObject.insert(QStringLiteral("subnodeIds"), intVectorToJson(constraint.subnodeIds));
        constraintObject.insert(QStringLiteral("fixedTranslations"),
                                QJsonArray{constraint.fixedTranslations[0],
                                           constraint.fixedTranslations[1],
                                           constraint.fixedTranslations[2]});
        if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) == 0) {
            constraintObject.insert(QStringLiteral("supportPosition"),
                                    vec3PreciseToJson(constraint.precisePrescribedTranslation));
        }
        constraintObject.insert(QStringLiteral("prescribedTranslation"),
                                vec3PreciseToJson(constraint.precisePrescribedTranslation));
        constraintObject.insert(QStringLiteral("fixedRotations"),
                                QJsonArray{constraint.fixedRotations[0],
                                           constraint.fixedRotations[1],
                                           constraint.fixedRotations[2]});
        constraintObject.insert(QStringLiteral("prescribedRotation"),
                                vec3PreciseToJson(constraint.precisePrescribedRotation));
        constraintObject.insert(QStringLiteral("ratio"), constraint.ratio);
        if (!constraint.motors.empty())
            constraintObject["motors"] = gt::model::jointMotorsToJson(constraint.motors);
        if (constraint.stiffness.sliding > 0.0) {
            constraintObject.insert(QStringLiteral("slidingStiffness"), constraint.stiffness.sliding);
        }
        if (constraint.stiffness.rotational > 0.0) {
            constraintObject.insert(QStringLiteral("rotationalStiffness"), constraint.stiffness.rotational);
        }
        constraints.append(constraintObject);
    }
    root.insert(QStringLiteral("constraints"), constraints);

    QJsonArray superElements;
    for (const auto& superElement : guiModel.superElements()) {
        QJsonObject superObject;
        superObject.insert(QStringLiteral("id"), superElement.id);
        superObject.insert(QStringLiteral("name"), superElement.name);
        superObject.insert(QStringLiteral("subnodeIds"), intVectorToJson(superElement.subnodeIds));
        superObject.insert(QStringLiteral("referenceCoords"),
                           vec3PreciseListToJson(superElement.referenceCoords));
        superObject.insert(QStringLiteral("stiffnessMatrix"),
                           denseMatrixToJson(superElement.stiffnessMatrix));
        superObject.insert(QStringLiteral("enabled"), superElement.enabled);
        superElements.append(superObject);
    }
    root.insert(QStringLiteral("superElements"), superElements);

    QJsonArray beamElements;
    for (const auto& beamElement : guiModel.beamElements()) {
        QJsonObject beamObject;
        beamObject.insert(QStringLiteral("id"), beamElement.id);
        writeAppearance(beamObject, beamElement.appearance);
        beamObject.insert(QStringLiteral("name"), beamElement.name);
        beamObject.insert(QStringLiteral("startSubnodeId"), beamElement.startSubnodeId);
        beamObject.insert(QStringLiteral("endSubnodeId"), beamElement.endSubnodeId);
        beamObject.insert(QStringLiteral("referenceStart"), vec3PreciseToJson(beamElement.referenceStart));
        beamObject.insert(QStringLiteral("referenceEnd"), vec3PreciseToJson(beamElement.referenceEnd));
        beamObject.insert(QStringLiteral("localYHint"), vec3PreciseToJson(beamElement.localYHint));
        beamObject.insert(QStringLiteral("elasticModulus"), beamElement.elasticModulus);
        beamObject.insert(QStringLiteral("area"), beamElement.area);
        beamObject.insert(QStringLiteral("inertiaY"), beamElement.inertiaY);
        beamObject.insert(QStringLiteral("inertiaZ"), beamElement.inertiaZ);
        beamObject.insert(QStringLiteral("torsionConstant"), beamElement.torsionConstant);
        beamObject.insert(QStringLiteral("density"), beamElement.density);
        beamObject.insert(QStringLiteral("poissonRatio"), beamElement.poissonRatio);
        beamObject.insert(QStringLiteral("sectionLibraryKind"), beamElement.sectionLibraryKind);
        beamObject.insert(QStringLiteral("sectionName"), beamElement.sectionName);
        beamObject.insert(QStringLiteral("sectionParameters"), beamElement.sectionParameters);
        beamObject.insert(QStringLiteral("formulation"), beamElement.formulation);
        beamObject.insert(QStringLiteral("enabled"), beamElement.enabled);
        beamElements.append(beamObject);
    }
    root.insert(QStringLiteral("beamElements"), beamElements);

    auto groupArrayToJson = [](const std::vector<gt::model::ItemGroup>& groups) {
        QJsonArray array;
        for (const auto& group : groups) {
            QJsonObject object;
            object.insert(QStringLiteral("id"), group.id);
            object.insert(QStringLiteral("name"), group.name);
            object.insert(QStringLiteral("objectType"), group.objectType);
            object.insert(QStringLiteral("memberIds"), intVectorToJson(group.memberIds));
            object.insert(QStringLiteral("summary"), group.summary);
            array.append(object);
        }
        return array;
    };
    root.insert(QStringLiteral("nodeGroups"), groupArrayToJson(guiModel.nodeGroups()));
    root.insert(QStringLiteral("elementGroups"), groupArrayToJson(guiModel.elementGroups()));
    root.insert(QStringLiteral("groundContact"), groundContactOptionsToJson(guiModel.groundContactOptions()));
    if (!guiModel.modelContactOptions().isEmpty())
        root.insert(QStringLiteral("modelContact"), guiModel.modelContactOptions());

    QJsonObject solutionGuessObject;
    const gt::model::SolutionGuess& solutionGuess = guiModel.solutionGuess();
    solutionGuessObject.insert(QStringLiteral("values"), doubleVectorToJson(solutionGuess.values));
    solutionGuessObject.insert(QStringLiteral("dofNumber"), solutionGuess.dofNumber);
    solutionGuessObject.insert(QStringLiteral("constraintNumber"), solutionGuess.constraintNumber);
    solutionGuessObject.insert(QStringLiteral("unknownNumber"), solutionGuess.unknownNumber);
    solutionGuessObject.insert(QStringLiteral("source"), solutionGuess.source);
    root.insert(QStringLiteral("solutionGuess"), solutionGuessObject);
    root.insert(QStringLiteral("unitInputMetadata"),
                unitInputMetadataToJson(guiModel.unitInputMetadata()));
    if (!guiModel.importAudit().isEmpty()) root.insert(QStringLiteral("importAudit"),guiModel.importAudit());
    if (!guiModel.membraneCuttingSettings().isEmpty()) {
        root.insert(QStringLiteral("membraneCuttingSettings"), guiModel.membraneCuttingSettings());
    }
    if (!guiModel.gradientAnalysisState().isEmpty()) {
        root.insert(QStringLiteral("gradientAnalysisState"), guiModel.gradientAnalysisState());
    }
    return root;
}

bool deserializeGuiModelObject(const QJsonObject& root,
                               gt::model::GuiModel& guiModel,
                               QString* errorMessage) {
      std::vector<gt::model::GeneralizedNode> nodes;
    for (const QJsonValue& nodeValue : root.value(QStringLiteral("generalizedNodes")).toArray()) {
        const QJsonObject nodeObject = nodeValue.toObject();
        gt::model::GeneralizedNode node;
        node.id = nodeObject.value(QStringLiteral("id")).toInt();
        node.appearance = readAppearance(nodeObject);
        node.collision = readCollisionProxy(nodeObject);
        node.name = ownedQString(nodeObject.value(QStringLiteral("name")).toString());
        node.kind = ownedQString(nodeObject.value(QStringLiteral("kind")).toString());
        node.mass = static_cast<float>(nodeObject.value(QStringLiteral("mass")).toDouble());
        node.density = nodeObject.value(QStringLiteral("density")).toDouble(0.0);
        node.rotationalDofsEnabled =
            nodeObject.value(QStringLiteral("rotationalDofsEnabled")).toBool(false);
        node.sourceFile = ownedQString(nodeObject.value(QStringLiteral("sourceFile")).toString());
        node.meshVertices = meshVec3ListFromJson(nodeObject.value(QStringLiteral("meshVertices")));
        node.meshFaces = faceListFromJson(nodeObject.value(QStringLiteral("meshFaces")));
        node.meshParts = gt::model::upgradeContactFaceKinds(nodeObject["meshParts"].toArray());
        node.meshFaceGroups = intVectorFromJson(nodeObject.value(QStringLiteral("meshFaceGroups")));
        if (node.meshFaceGroups.size() != node.meshFaces.size()) {
            node.meshFaceGroups.clear();
        }
        node.candidatePoints = vec3ListFromJson(nodeObject.value(QStringLiteral("candidatePoints")));
        node.selectedAnchorMask = boolVectorFromJson(nodeObject.value(QStringLiteral("selectedAnchorMask")));
        node.realJoint = nodeObject.value(QStringLiteral("realJoint")).toObject();
        node.geometryLink = nodeObject.value(QStringLiteral("geometryLink")).toObject();
        for (const QJsonValue& subnodeValue : nodeObject.value(QStringLiteral("subnodes")).toArray()) {
            const QJsonObject subnodeObject = subnodeValue.toObject();
            gt::model::Subnode subnode;
            subnode.id = subnodeObject.value(QStringLiteral("id")).toInt();
            subnode.name = ownedQString(subnodeObject.value(QStringLiteral("name")).toString());
            subnode.preciseLocalCoord = vec3PreciseFromJson(subnodeObject.value(QStringLiteral("localCoord")));
            subnode.localCoord = vec3FromJson(subnodeObject.value(QStringLiteral("localCoord")));
            subnode.active = subnodeObject.value(QStringLiteral("active")).toBool(true);
            node.subnodes.push_back(subnode);
        }
        nodes.push_back(node);
    }
      std::vector<gt::model::Element> elements;
    for (const QJsonValue& elementValue : root.value(QStringLiteral("elements")).toArray()) {
        const QJsonObject elementObject = elementValue.toObject();
        gt::model::Element element;
        element.id = elementObject.value(QStringLiteral("id")).toInt();
        element.appearance = readAppearance(elementObject);
        element.name = ownedQString(elementObject.value(QStringLiteral("name")).toString());
        element.family = ownedQString(elementObject.value(QStringLiteral("family")).toString(QStringLiteral("line")));
        element.analysisType = elementObject.value(QStringLiteral("analysisType")).toInt(1);
        element.role = ownedQString(elementObject.value(QStringLiteral("role")).toString());
        element.subnodeIds = intVectorFromJson(elementObject.value(QStringLiteral("subnodeIds")));
        element.forceValue = elementObject.value(QStringLiteral("forceValue")).toDouble();
        element.stiffness = elementObject.value(QStringLiteral("stiffness")).toDouble();
        element.restLength = elementObject.value(QStringLiteral("restLength")).toDouble();
        element.rhoOverE = elementObject.value(QStringLiteral("rhoOverE")).toDouble();
        element.elasticModulus = elementObject.value(QStringLiteral("elasticModulus")).toDouble(2.06e11);
        element.area = elementObject.value(QStringLiteral("area")).toDouble(0.0);
        element.density = elementObject.value(QStringLiteral("density")).toDouble(0.0);
        element.poissonRatio = elementObject.value(QStringLiteral("poissonRatio")).toDouble(0.3);
        element.thickness = elementObject.value(QStringLiteral("thickness")).toDouble(0.0);
        element.membraneMaterialModel =
            ownedQString(elementObject.value(QStringLiteral("membraneMaterialModel")).toString(QStringLiteral("isotropic")));
        element.membraneE1 = elementObject.value(QStringLiteral("membraneE1")).toDouble(element.elasticModulus);
        element.membraneE2 = elementObject.value(QStringLiteral("membraneE2")).toDouble(element.elasticModulus);
        const double defaultMembraneG12 =
            element.elasticModulus > 0.0
                ? element.elasticModulus / (2.0 * (1.0 + std::clamp(element.poissonRatio, -0.49, 0.49)))
                : 0.0;
        element.membraneG12 = elementObject.value(QStringLiteral("membraneG12")).toDouble(defaultMembraneG12);
        element.membraneNu12 = elementObject.value(QStringLiteral("membraneNu12")).toDouble(element.poissonRatio);
        element.membraneMaterialAngle =
            elementObject.value(QStringLiteral("membraneMaterialAngle")).toDouble(0.0);
        element.sectionLibraryKind =
            ownedQString(elementObject.value(QStringLiteral("sectionLibraryKind")).toString()).trimmed().toLower();
        element.sectionName = ownedQString(elementObject.value(QStringLiteral("sectionName")).toString()).trimmed();
        element.sectionParameters = elementObject.value(QStringLiteral("sectionParameters")).toObject();
        element.frictionEnabled =
            elementObject.value(QStringLiteral("frictionEnabled")).toBool(false);
        element.frictionWrapAngles =
            doubleVectorFromJson(elementObject.value(QStringLiteral("frictionWrapAngles")));
        element.contactDistance =
            elementObject.value(QStringLiteral("contactDistance")).toDouble(0.0);
        element.contactActivationDistance =
            elementObject.value(QStringLiteral("contactActivationDistance")).toDouble(0.0);
        element.contactSmoothWidth =
            elementObject.value(QStringLiteral("contactSmoothWidth")).toDouble(1.0e-3);
        element.contactDampingRatio =
            elementObject.value(QStringLiteral("contactDampingRatio")).toDouble(0.0);
        element.contactMode = gt::model::normalizedContactMode(ownedQString(
            elementObject.value(QStringLiteral("contactMode")).toString(QStringLiteral("repulsion"))));
        const QJsonArray referenceMetric = elementObject.value(QStringLiteral("referenceMetric")).toArray();
        element.referenceMetric = {
            referenceMetric.size() > 0 ? referenceMetric.at(0).toDouble() : 0.0,
            referenceMetric.size() > 1 ? referenceMetric.at(1).toDouble() : 0.0,
            referenceMetric.size() > 2 ? referenceMetric.at(2).toDouble() : 0.0
        };
        element.membraneBoundarySegment =
            elementObject.value(QStringLiteral("membraneBoundarySegment")).toBool(false);
        element.membraneBoundarySourceElementId =
            elementObject.value(QStringLiteral("membraneBoundarySourceElementId")).toInt(0);
        element.membraneBoundarySourceStartSubnodeId =
            elementObject.value(QStringLiteral("membraneBoundarySourceStartSubnodeId")).toInt(0);
        element.membraneBoundarySourceEndSubnodeId =
            elementObject.value(QStringLiteral("membraneBoundarySourceEndSubnodeId")).toInt(0);
            elements.push_back(element);
        }
      std::vector<gt::model::LoadGroup> loadGroups;
    for (const QJsonValue& groupValue : root.value(QStringLiteral("loadGroups")).toArray()) {
        const QJsonObject groupObject = groupValue.toObject();
        gt::model::LoadGroup group;
        group.id = groupObject.value(QStringLiteral("id")).toInt();
        group.name = ownedQString(groupObject.value(QStringLiteral("name")).toString());
        group.autoGenerated = groupObject.value(QStringLiteral("autoGenerated")).toBool(false);
        loadGroups.push_back(group);
    }
      std::vector<gt::model::PointLoad> loads;
    for (const QJsonValue& loadValue : root.value(QStringLiteral("loads")).toArray()) {
        const QJsonObject loadObject = loadValue.toObject();
        gt::model::PointLoad load;
        load.id = loadObject.value(QStringLiteral("id")).toInt();
        load.name = ownedQString(loadObject.value(QStringLiteral("name")).toString());
        load.targetSubnodeId = loadObject.value(QStringLiteral("targetSubnodeId")).toInt();
        load.groupId = loadObject.value(QStringLiteral("groupId")).toInt();
        load.preciseForce = vec3PreciseFromJson(loadObject.value(QStringLiteral("force")));
        load.force = vec3FromJson(loadObject.value(QStringLiteral("force")));
        loads.push_back(load);
    }
      std::vector<gt::model::LineLoad> lineLoads;
    for (const QJsonValue& loadValue : root.value(QStringLiteral("lineLoads")).toArray()) {
        const QJsonObject loadObject = loadValue.toObject();
        gt::model::LineLoad load;
        load.id = loadObject.value(QStringLiteral("id")).toInt();
        load.name = ownedQString(loadObject.value(QStringLiteral("name")).toString());
        load.groupId = loadObject.value(QStringLiteral("groupId")).toInt();
        const QString targetKind =
            loadObject.value(QStringLiteral("targetKind")).toString(QStringLiteral("LineElement"));
        load.targetKind =
            targetKind.compare(QStringLiteral("BeamElement"), Qt::CaseInsensitive) == 0
                ? gt::model::LineLoadTargetKind::BeamElement
                : gt::model::LineLoadTargetKind::LineElement;
        load.targetElementId = loadObject.value(QStringLiteral("targetElementId")).toInt();
        load.preciseLoad = vec3PreciseFromJson(loadObject.value(QStringLiteral("load")));
        load.load = vec3FromJson(loadObject.value(QStringLiteral("load")));
        load.referenceLength = loadObject.value(QStringLiteral("referenceLength")).toDouble(0.0);
        lineLoads.push_back(load);
    }
      std::vector<gt::model::SurfaceLoad> surfaceLoads;
    for (const QJsonValue& loadValue : root.value(QStringLiteral("surfaceLoads")).toArray()) {
        const QJsonObject loadObject = loadValue.toObject();
        gt::model::SurfaceLoad load;
        load.id = loadObject.value(QStringLiteral("id")).toInt();
        load.name = ownedQString(loadObject.value(QStringLiteral("name")).toString());
        load.groupId = loadObject.value(QStringLiteral("groupId")).toInt();
        load.targetSubnodeIds = intVectorFromJson(loadObject.value(QStringLiteral("targetSubnodeIds")));
        load.preciseLoad = vec3PreciseFromJson(loadObject.value(QStringLiteral("load")));
        load.load = vec3FromJson(loadObject.value(QStringLiteral("load")));
        load.fittedPlaneOrigin = vec3PreciseFromJson(loadObject.value(QStringLiteral("fittedPlaneOrigin")));
        load.fittedPlaneNormal = vec3PreciseFromJson(loadObject.value(QStringLiteral("fittedPlaneNormal")));
        load.fittedPlaneAxisU = vec3PreciseFromJson(loadObject.value(QStringLiteral("fittedPlaneAxisU")));
        load.fittedPlaneAxisV = vec3PreciseFromJson(loadObject.value(QStringLiteral("fittedPlaneAxisV")));
        load.projectedHullSubnodeIds =
            intVectorFromJson(loadObject.value(QStringLiteral("projectedHullSubnodeIds")));
        load.referenceArea = loadObject.value(QStringLiteral("referenceArea")).toDouble(0.0);
        load.fitRms = loadObject.value(QStringLiteral("fitRms")).toDouble(0.0);
        surfaceLoads.push_back(load);
    }
      std::vector<gt::model::TemperatureLoad> temperatureLoads;
    for (const QJsonValue& loadValue : root.value(QStringLiteral("temperatureLoads")).toArray()) {
        const QJsonObject loadObject = loadValue.toObject();
        gt::model::TemperatureLoad load;
        load.id = loadObject.value(QStringLiteral("id")).toInt();
        load.name = ownedQString(loadObject.value(QStringLiteral("name")).toString());
        load.groupId = loadObject.value(QStringLiteral("groupId")).toInt();
        load.deltaTemperature = loadObject.value(QStringLiteral("deltaTemperature")).toDouble(0.0);
        load.thermalExpansionCoefficient =
            loadObject.value(QStringLiteral("thermalExpansionCoefficient")).toDouble(1.2e-5);
        for (const QJsonValue& targetValue : loadObject.value(QStringLiteral("targets")).toArray()) {
            const QJsonObject targetObject = targetValue.toObject();
            gt::model::TemperatureLoadTarget target;
            const QString targetKind =
                targetObject.value(QStringLiteral("targetKind")).toString(QStringLiteral("LineElement"));
            target.kind =
                targetKind.compare(QStringLiteral("BeamElement"), Qt::CaseInsensitive) == 0
                    || targetKind.compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0
                    ? gt::model::TemperatureLoadTargetKind::BeamElement
                    : gt::model::TemperatureLoadTargetKind::LineElement;
            target.elementId = targetObject.value(QStringLiteral("targetElementId")).toInt();
            if (target.elementId > 0) {
                load.targets.push_back(target);
            }
        }
        if (load.targets.empty()) {
            const int targetElementId = loadObject.value(QStringLiteral("targetElementId")).toInt(0);
            if (targetElementId > 0) {
                gt::model::TemperatureLoadTarget target;
                const QString targetKind =
                    loadObject.value(QStringLiteral("targetKind")).toString(QStringLiteral("LineElement"));
                target.kind =
                    targetKind.compare(QStringLiteral("BeamElement"), Qt::CaseInsensitive) == 0
                        || targetKind.compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0
                        ? gt::model::TemperatureLoadTargetKind::BeamElement
                        : gt::model::TemperatureLoadTargetKind::LineElement;
                target.elementId = targetElementId;
                load.targets.push_back(target);
            }
        }
        if (!load.targets.empty()) {
            temperatureLoads.push_back(load);
        }
    }
      std::vector<gt::model::InflationLoad> inflationLoads;
    for (const QJsonValue& loadValue : root.value(QStringLiteral("inflationLoads")).toArray()) {
        const QJsonObject loadObject = loadValue.toObject();
        gt::model::InflationLoad load;
        load.id = loadObject.value(QStringLiteral("id")).toInt();
        load.name = ownedQString(loadObject.value(QStringLiteral("name")).toString());
        load.groupId = loadObject.value(QStringLiteral("groupId")).toInt();
        load.targetMembraneElementIds =
            intVectorFromJson(loadObject.value(QStringLiteral("targetMembraneElementIds")));
        load.pressureMode =
            inflationPressureModeFromString(loadObject.value(QStringLiteral("pressureMode"))
                                                .toString(QStringLiteral("constant_pressure")));
        load.initialGaugePressure =
            loadObject.value(QStringLiteral("initialGaugePressure")).toDouble(0.0);
        load.externalPressure =
            loadObject.value(QStringLiteral("externalPressure")).toDouble(101325.0);
        load.referenceVolume =
            loadObject.value(QStringLiteral("referenceVolume")).toDouble(0.0);
        load.gasTemperature =
            loadObject.value(QStringLiteral("gasTemperature")).toDouble(293.15);
        load.volumeRegularization =
            loadObject.value(QStringLiteral("volumeRegularization")).toDouble(0.0);
        load.closureMode =
            inflationClosureModeFromString(loadObject.value(QStringLiteral("closureMode"))
                                               .toString(QStringLiteral("closed_surface")));
        load.reverseDirection = loadObject.value(QStringLiteral("reverseDirection")).toBool(false);
        if (!load.targetMembraneElementIds.empty()) {
            inflationLoads.push_back(std::move(load));
        }
    }
      std::vector<gt::model::Constraint> constraints;
    for (const QJsonValue& constraintValue : root.value(QStringLiteral("constraints")).toArray()) {
        const QJsonObject constraintObject = constraintValue.toObject();
        gt::model::Constraint constraint;
        constraint.id = constraintObject.value(QStringLiteral("id")).toInt();
        constraint.name = ownedQString(constraintObject.value(QStringLiteral("name")).toString());
        constraint.type = ownedQString(constraintObject.value(QStringLiteral("type")).toString());
        constraint.subnodeIds = intVectorFromJson(constraintObject.value(QStringLiteral("subnodeIds")));
        const QJsonArray fixed = constraintObject.value(QStringLiteral("fixedTranslations")).toArray();
        constraint.fixedTranslations = {
            fixed.size() > 0 ? fixed.at(0).toBool(false) : false,
            fixed.size() > 1 ? fixed.at(1).toBool(false) : false,
            fixed.size() > 2 ? fixed.at(2).toBool(false) : false
        };
        const QJsonValue supportPositionValue = constraintObject.value(QStringLiteral("supportPosition"));
        const QJsonValue translationValue = supportPositionValue.isUndefined()
                                                ? constraintObject.value(QStringLiteral("prescribedTranslation"))
                                                : supportPositionValue;
        constraint.precisePrescribedTranslation = vec3PreciseFromJson(translationValue);
        constraint.prescribedTranslation = vec3FromJson(translationValue);
        const QJsonArray fixedRotations = constraintObject.value(QStringLiteral("fixedRotations")).toArray();
        constraint.fixedRotations = {
            fixedRotations.size() > 0 ? fixedRotations.at(0).toBool(false) : false,
            fixedRotations.size() > 1 ? fixedRotations.at(1).toBool(false) : false,
            fixedRotations.size() > 2 ? fixedRotations.at(2).toBool(false) : false
        };
        constraint.precisePrescribedRotation =
            vec3PreciseFromJson(constraintObject.value(QStringLiteral("prescribedRotation")));
        constraint.prescribedRotation =
            vec3FromJson(constraintObject.value(QStringLiteral("prescribedRotation")));
        constraint.ratio = constraintObject.value(QStringLiteral("ratio")).toDouble(0.0);
        constraint.stiffness = gt::model::JointStiffness{
            constraintObject.value(QStringLiteral("slidingStiffness")).toDouble(),
            constraintObject.value(QStringLiteral("rotationalStiffness")).toDouble()
        }.forType(constraint.type);
        try {
            if (constraintObject.contains("motors") && !constraintObject["motors"].isArray())
                throw std::invalid_argument("Expected joint motors array.");
            constraint.motors =
                gt::model::jointMotorsFromJson(constraintObject["motors"].toArray(), constraint.type);
        } catch (const std::exception& err) {
            if (errorMessage)
                *errorMessage = QString::fromUtf8(err.what());
            return false;
        }
        constraints.push_back(constraint);
    }
      std::vector<gt::model::SuperElement> superElements;
    for (const QJsonValue& superValue : root.value(QStringLiteral("superElements")).toArray()) {
        const QJsonObject superObject = superValue.toObject();
        gt::model::SuperElement superElement;
        superElement.id = superObject.value(QStringLiteral("id")).toInt();
        superElement.name = ownedQString(superObject.value(QStringLiteral("name")).toString());
        superElement.subnodeIds = intVectorFromJson(superObject.value(QStringLiteral("subnodeIds")));
        superElement.referenceCoords =
            vec3PreciseListFromJson(superObject.value(QStringLiteral("referenceCoords")));
        superElement.stiffnessMatrix =
            denseMatrixFromJson(superObject.value(QStringLiteral("stiffnessMatrix")));
        superElement.enabled = superObject.value(QStringLiteral("enabled")).toBool(true);
        superElements.push_back(std::move(superElement));
    }
      std::vector<gt::model::BeamElement> beamElements;
    for (const QJsonValue& beamValue : root.value(QStringLiteral("beamElements")).toArray()) {
        const QJsonObject beamObject = beamValue.toObject();
        gt::model::BeamElement beamElement;
        beamElement.id = beamObject.value(QStringLiteral("id")).toInt();
        beamElement.appearance = readAppearance(beamObject);
        beamElement.name = ownedQString(beamObject.value(QStringLiteral("name")).toString());
        beamElement.startSubnodeId = beamObject.value(QStringLiteral("startSubnodeId")).toInt();
        beamElement.endSubnodeId = beamObject.value(QStringLiteral("endSubnodeId")).toInt();
        beamElement.referenceStart = vec3PreciseFromJson(beamObject.value(QStringLiteral("referenceStart")));
        beamElement.referenceEnd = vec3PreciseFromJson(beamObject.value(QStringLiteral("referenceEnd")));
        beamElement.localYHint = vec3PreciseFromJson(beamObject.value(QStringLiteral("localYHint")));
        beamElement.elasticModulus = beamObject.value(QStringLiteral("elasticModulus")).toDouble(2.06e11);
        beamElement.area = beamObject.value(QStringLiteral("area")).toDouble(1.0e-4);
        beamElement.inertiaY = beamObject.value(QStringLiteral("inertiaY")).toDouble(1.0e-8);
        beamElement.inertiaZ = beamObject.value(QStringLiteral("inertiaZ")).toDouble(1.0e-8);
        beamElement.torsionConstant = beamObject.value(QStringLiteral("torsionConstant")).toDouble(1.0e-8);
        beamElement.density = beamObject.value(QStringLiteral("density")).toDouble(0.0);
        beamElement.poissonRatio = beamObject.value(QStringLiteral("poissonRatio")).toDouble(0.3);
        beamElement.sectionLibraryKind =
            ownedQString(beamObject.value(QStringLiteral("sectionLibraryKind")).toString()).trimmed().toLower();
        beamElement.sectionName = ownedQString(beamObject.value(QStringLiteral("sectionName")).toString()).trimmed();
        beamElement.sectionParameters = beamObject.value(QStringLiteral("sectionParameters")).toObject();
        beamElement.enabled = beamObject.value(QStringLiteral("enabled")).toBool(true);
        beamElements.push_back(std::move(beamElement));
    }
      auto groupsFromJson = [](const QJsonValue& value) {
        std::vector<gt::model::ItemGroup> groups;
        const QJsonArray array = value.toArray();
        groups.reserve(static_cast<std::size_t>(array.size()));
        for (const QJsonValue& groupValue : array) {
            const QJsonObject groupObject = groupValue.toObject();
            gt::model::ItemGroup group;
            group.id = groupObject.value(QStringLiteral("id")).toInt();
            group.name = ownedQString(groupObject.value(QStringLiteral("name")).toString());
            group.objectType = ownedQString(groupObject.value(QStringLiteral("objectType")).toString());
            group.memberIds = intVectorFromJson(groupObject.value(QStringLiteral("memberIds")));
            group.summary = ownedQString(groupObject.value(QStringLiteral("summary")).toString());
            groups.push_back(group);
        }
        return groups;
    };

      guiModel.replaceData(std::move(nodes),
                         std::move(elements),
                         std::move(loadGroups),
                         std::move(loads),
                         std::move(lineLoads),
                         std::move(surfaceLoads),
                         std::move(constraints),
                         std::move(superElements),
                         groupsFromJson(root.value(QStringLiteral("nodeGroups"))),
                         groupsFromJson(root.value(QStringLiteral("elementGroups"))),
                         std::move(beamElements),
                         std::move(temperatureLoads),
                         std::move(inflationLoads));
    if (root.contains("modelContact") && !root.value("modelContact").isObject()) {
        if (errorMessage) *errorMessage = QStringLiteral("模型接触定义应为对象。");
        return false;
    }
    auto contacts = root.value("modelContact").toObject();
    if (!gt::model::upgradeSurfaceContacts(guiModel, contacts, errorMessage) ||
        !gt::model::setModelContactOptions(guiModel, contacts, errorMessage, false))
        return false;
    const QJsonObject solutionGuessObject = root.value(QStringLiteral("solutionGuess")).toObject();
    gt::model::SolutionGuess solutionGuess;
    solutionGuess.values = doubleVectorFromJson(solutionGuessObject.value(QStringLiteral("values")));
    solutionGuess.dofNumber = solutionGuessObject.value(QStringLiteral("dofNumber")).toInt();
    solutionGuess.constraintNumber = solutionGuessObject.value(QStringLiteral("constraintNumber")).toInt();
    solutionGuess.unknownNumber = solutionGuessObject.value(QStringLiteral("unknownNumber")).toInt();
    solutionGuess.source = solutionGuessObject.value(QStringLiteral("source")).toString();
    guiModel.setSolutionGuess(solutionGuess);
    guiModel.setUnitInputMetadata(unitInputMetadataFromJson(root.value(QStringLiteral("unitInputMetadata"))));
    guiModel.setImportAudit(root.value(QStringLiteral("importAudit")).toObject());
    guiModel.setMembraneCuttingSettings(root.value(QStringLiteral("membraneCuttingSettings")).toObject());
    guiModel.setGradientAnalysisState(root.value(QStringLiteral("gradientAnalysisState")).toObject());
    if (root.contains(QStringLiteral("groundContact"))) {
        guiModel.setGroundContactOptions(groundContactOptionsFromJson(root.value(QStringLiteral("groundContact"))),
                                         false);
    }
  
    Q_UNUSED(errorMessage);
    return true;
}

QJsonArray intQVectorToJson(const QVector<int>& values) {
    QJsonArray array;
    for (int value : values) {
        array.append(value);
    }
    return array;
}

QVector<int> intQVectorFromJson(const QJsonValue& value) {
    QVector<int> values;
    const QJsonArray array = value.toArray();
    values.reserve(array.size());
    for (const QJsonValue& entry : array) {
        values.push_back(entry.toInt());
    }
    return values;
}

QJsonArray loadGroupFactorsToJson(
    const std::vector<gt::analysis::FormFindingOptions::LoadGroupFactor>& factors) {
    QJsonArray array;
    for (const auto& factor : factors) {
        if (factor.loadGroupId <= 0) {
            continue;
        }
        QJsonObject object;
        object.insert(QStringLiteral("loadGroupId"), factor.loadGroupId);
        object.insert(QStringLiteral("factor"), factor.factor);
        array.append(object);
    }
    return array;
}

std::vector<gt::analysis::FormFindingOptions::LoadGroupFactor> loadGroupFactorsFromJson(
    const QJsonValue& value) {
    std::vector<gt::analysis::FormFindingOptions::LoadGroupFactor> factors;
    const QJsonArray array = value.toArray();
    factors.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        const QJsonObject object = entry.toObject();
        gt::analysis::FormFindingOptions::LoadGroupFactor factor;
        factor.loadGroupId = object.value(QStringLiteral("loadGroupId")).toInt();
        factor.factor = object.value(QStringLiteral("factor")).toDouble(1.0);
        if (factor.loadGroupId > 0) {
            factors.push_back(factor);
        }
    }
    return factors;
}

QJsonObject serializeFormFindingOptions(const gt::analysis::FormFindingOptions& options) {
    QJsonObject object;
    object.insert(QStringLiteral("solverAlgorithm"), options.solverAlgorithm);
    object.insert(QStringLiteral("remeshMembranesBetweenHomotopyStages"),
                  options.remeshMembranesBetweenHomotopyStages);
    object.insert(QStringLiteral("considerLoads"), options.considerLoads);
    object.insert(QStringLiteral("considerSelfWeight"), options.considerSelfWeight);
    object.insert(QStringLiteral("considerGroundContact"), options.considerGroundContact);
    object.insert(QStringLiteral("estimateInitialLagrangeMultipliers"),
                  options.estimateInitialLagrangeMultipliers);
    object.insert(QStringLiteral("activeLoadGroupIds"), intQVectorToJson(intQVectorFromJson(intVectorToJson(options.activeLoadGroupIds))));
    object.insert(QStringLiteral("loadGroupFactors"), loadGroupFactorsToJson(options.loadGroupFactors));
    object.insert(QStringLiteral("maxIterations"), options.maxIterations);
    object.insert(QStringLiteral("autoResidualTolerance"), options.autoResidualTolerance);
    object.insert(QStringLiteral("residualTolerance"), options.residualTolerance);
    object.insert(QStringLiteral("stepTolerance"), options.stepTolerance);
    object.insert(QStringLiteral("initialLambda"), options.initialLambda);
    object.insert(QStringLiteral("lambdaFactor"), options.lambdaFactor);
    object.insert(QStringLiteral("maxLambda"), options.maxLambda);
    object.insert(QStringLiteral("minLambda"), options.minLambda);
    object.insert(QStringLiteral("finiteDifferenceStep"), options.finiteDifferenceStep);
    return object;
}

gt::analysis::FormFindingOptions deserializeFormFindingOptions(const QJsonObject& object) {
    gt::analysis::FormFindingOptions options;
    options.solverAlgorithm = gt::analysis::normalizedFormFindingAlgorithm(
        object.value(QStringLiteral("solverAlgorithm")).toString(options.solverAlgorithm));
    // Existing projects have no explicit opt-in and must retain their mesh.
    options.remeshMembranesBetweenHomotopyStages =
        object.value(QStringLiteral("remeshMembranesBetweenHomotopyStages")).toBool(false);
    options.considerLoads = object.value(QStringLiteral("considerLoads")).toBool(options.considerLoads);
    options.considerSelfWeight = object.value(QStringLiteral("considerSelfWeight")).toBool(options.considerSelfWeight);
    options.considerGroundContact =
        object.value(QStringLiteral("considerGroundContact")).toBool(options.considerGroundContact);
    options.estimateInitialLagrangeMultipliers =
        object.value(QStringLiteral("estimateInitialLagrangeMultipliers"))
            .toBool(options.estimateInitialLagrangeMultipliers);
    const QVector<int> activeGroupIds = intQVectorFromJson(object.value(QStringLiteral("activeLoadGroupIds")));
    options.activeLoadGroupIds.assign(activeGroupIds.begin(), activeGroupIds.end());
    options.loadGroupFactors = loadGroupFactorsFromJson(object.value(QStringLiteral("loadGroupFactors")));
    options.maxIterations = object.value(QStringLiteral("maxIterations")).toInt(options.maxIterations);
    options.autoResidualTolerance =
        object.value(QStringLiteral("autoResidualTolerance")).toBool(options.autoResidualTolerance);
    options.residualTolerance = object.value(QStringLiteral("residualTolerance")).toDouble(options.residualTolerance);
    options.stepTolerance = object.value(QStringLiteral("stepTolerance")).toDouble(options.stepTolerance);
    options.initialLambda = object.value(QStringLiteral("initialLambda")).toDouble(options.initialLambda);
    options.lambdaFactor = object.value(QStringLiteral("lambdaFactor")).toDouble(options.lambdaFactor);
    options.maxLambda = object.value(QStringLiteral("maxLambda")).toDouble(options.maxLambda);
    options.minLambda = gt::analysis::normalizedLmMinLambda(
        object.value(QStringLiteral("minLambda")).toDouble(options.minLambda));
    options.finiteDifferenceStep = object.value(QStringLiteral("finiteDifferenceStep")).toDouble(options.finiteDifferenceStep);
    return options;
}

QJsonObject serializeSelfStressOptimizationOptions(const gt::analysis::SelfStressOptimizationOptions& options) {
    QJsonObject object;
    object.insert(QStringLiteral("targetElementForce"), options.targetElementForce);
    object.insert(QStringLiteral("constraintForceWeight"), options.constraintForceWeight);
    object.insert(QStringLiteral("regularizationWeight"), options.regularizationWeight);
    object.insert(QStringLiteral("positiveForceBiasWeight"), options.positiveForceBiasWeight);
    object.insert(QStringLiteral("updateInitialLengths"), options.updateInitialLengths);
    object.insert(QStringLiteral("updateType0ForceValues"), options.updateType0ForceValues);
    object.insert(QStringLiteral("updateDisplayRoleFromForceSign"), options.updateDisplayRoleFromForceSign);
    object.insert(QStringLiteral("writeSolutionGuess"), options.writeSolutionGuess);
    return object;
}

gt::analysis::SelfStressOptimizationOptions deserializeSelfStressOptimizationOptions(const QJsonObject& object) {
    gt::analysis::SelfStressOptimizationOptions options =
        gt::design::defaultSelfStressOptimizationOptions();
    options.targetElementForce =
        object.value(QStringLiteral("targetElementForce")).toDouble(options.targetElementForce);
    options.constraintForceWeight =
        object.value(QStringLiteral("constraintForceWeight")).toDouble(options.constraintForceWeight);
    options.regularizationWeight =
        object.value(QStringLiteral("regularizationWeight")).toDouble(options.regularizationWeight);
    options.positiveForceBiasWeight =
        object.value(QStringLiteral("positiveForceBiasWeight")).toDouble(options.positiveForceBiasWeight);
    options.updateInitialLengths =
        object.value(QStringLiteral("updateInitialLengths")).toBool(options.updateInitialLengths);
    options.updateType0ForceValues =
        object.value(QStringLiteral("updateType0ForceValues")).toBool(options.updateType0ForceValues);
    options.updateDisplayRoleFromForceSign =
        object.value(QStringLiteral("updateDisplayRoleFromForceSign")).toBool(options.updateDisplayRoleFromForceSign);
    options.writeSolutionGuess =
        object.value(QStringLiteral("writeSolutionGuess")).toBool(options.writeSolutionGuess);
    return options;
}

QJsonObject serializeStabilityAnalysisOptions(const gt::analysis::StabilityAnalysisOptions& options) {
    QJsonObject object;
    object.insert(QStringLiteral("stabilityDifferenceStep"), options.stabilityDifferenceStep);
    object.insert(QStringLiteral("eigenvalueTolerance"), options.eigenvalueTolerance);
    object.insert(QStringLiteral("eigenvalueCount"), options.eigenvalueCount);
    object.insert(QStringLiteral("eigenSolver"), options.eigenSolver);
    object.insert(QStringLiteral("maxEigenIterations"), options.maxEigenIterations);
    object.insert(QStringLiteral("eigenResidualTolerance"), options.eigenResidualTolerance);
    object.insert(QStringLiteral("useEigenJacobiPreconditioner"), options.useEigenJacobiPreconditioner);
    object.insert(QStringLiteral("fallbackToDenseEigenSolver"), options.fallbackToDenseEigenSolver);
    object.insert(QStringLiteral("forceZeroLagrangeMultipliers"), options.forceZeroLagrangeMultipliers);
    return object;
}

gt::analysis::StabilityAnalysisOptions deserializeStabilityAnalysisOptions(const QJsonObject& object) {
    gt::analysis::StabilityAnalysisOptions options =
        gt::design::defaultStabilityAnalysisOptions();
    options.stabilityDifferenceStep =
        object.value(QStringLiteral("stabilityDifferenceStep")).toDouble(options.stabilityDifferenceStep);
    options.eigenvalueTolerance =
        object.value(QStringLiteral("eigenvalueTolerance")).toDouble(options.eigenvalueTolerance);
    options.eigenvalueCount =
        object.value(QStringLiteral("eigenvalueCount")).toInt(options.eigenvalueCount);
    options.eigenSolver =
        object.value(QStringLiteral("eigenSolver")).toString(options.eigenSolver).trimmed().toLower();
    if (options.eigenSolver != QStringLiteral("lobpcg")
        && options.eigenSolver != QStringLiteral("spectra")) {
        options.eigenSolver = QStringLiteral("spectra");
    }
    options.maxEigenIterations =
        object.value(QStringLiteral("maxEigenIterations")).toInt(options.maxEigenIterations);
    options.eigenResidualTolerance =
        object.value(QStringLiteral("eigenResidualTolerance")).toDouble(options.eigenResidualTolerance);
    options.useEigenJacobiPreconditioner =
        object.value(QStringLiteral("useEigenJacobiPreconditioner")).toBool(options.useEigenJacobiPreconditioner);
    options.fallbackToDenseEigenSolver =
        object.value(QStringLiteral("fallbackToDenseEigenSolver")).toBool(options.fallbackToDenseEigenSolver);
    options.forceZeroLagrangeMultipliers =
        object.value(QStringLiteral("forceZeroLagrangeMultipliers")).toBool(options.forceZeroLagrangeMultipliers);
    return options;
}

QJsonObject serializeFormFindingIteration(const gt::analysis::FormFindingIteration& iteration) {
    QJsonObject object;
    object.insert(QStringLiteral("iteration"), iteration.iteration);
    object.insert(QStringLiteral("residualNorm"), iteration.residualNorm);
    object.insert(QStringLiteral("lambda"), iteration.lambda);
    object.insert(QStringLiteral("stepNorm"), iteration.stepNorm);
    object.insert(QStringLiteral("accepted"), iteration.accepted);
    object.insert(QStringLiteral("timestampUtc"),
                  iteration.timestamp.isValid()
                      ? iteration.timestamp.toUTC().toString(Qt::ISODateWithMs)
                      : QString());
    return object;
}

gt::analysis::FormFindingIteration deserializeFormFindingIteration(const QJsonObject& object) {
    gt::analysis::FormFindingIteration iteration;
    iteration.iteration = object.value(QStringLiteral("iteration")).toInt(iteration.iteration);
    iteration.residualNorm = object.value(QStringLiteral("residualNorm")).toDouble(iteration.residualNorm);
    iteration.lambda = object.value(QStringLiteral("lambda")).toDouble(iteration.lambda);
    iteration.stepNorm = object.value(QStringLiteral("stepNorm")).toDouble(iteration.stepNorm);
    iteration.accepted = object.value(QStringLiteral("accepted")).toBool(iteration.accepted);
    const QString timestampText = object.value(QStringLiteral("timestampUtc")).toString();
    if (!timestampText.trimmed().isEmpty()) {
        const QDateTime timestamp = QDateTime::fromString(timestampText, Qt::ISODateWithMs);
        if (timestamp.isValid()) {
            iteration.timestamp = timestamp.toUTC();
        }
    }
    return iteration;
}

QJsonObject serializeBodyRecord(const gt::analysis::BodyRecord& record) {
    QJsonObject object;
    object.insert(QStringLiteral("nodeId"), record.nodeId);
    object.insert(QStringLiteral("kind"), record.kind);
    object.insert(QStringLiteral("name"), record.name);
    object.insert(QStringLiteral("solverType"), record.solverType);
    object.insert(QStringLiteral("baseIndex"), record.baseIndex);
    object.insert(QStringLiteral("ownedSubnodeIds"), intVectorToJson(record.ownedSubnodeIds));
    object.insert(QStringLiteral("activeSubnodeIds"), intVectorToJson(record.activeSubnodeIds));
    object.insert(QStringLiteral("solverNodeIds"), intVectorToJson(record.solverNodeIds));
    object.insert(QStringLiteral("mass"), record.mass);

    QJsonArray initialOwnedCoords;
    for (const auto& coord : record.initialOwnedCoords) {
        initialOwnedCoords.append(vec3PreciseToJson(coord));
    }
    object.insert(QStringLiteral("initialOwnedCoords"), initialOwnedCoords);

    QJsonArray initialActiveCoords;
    for (const auto& coord : record.initialActiveCoords) {
        initialActiveCoords.append(vec3PreciseToJson(coord));
    }
    object.insert(QStringLiteral("initialActiveCoords"), initialActiveCoords);
    return object;
}

QJsonObject serializeSuperElementRecord(const gt::analysis::SuperElementRecord& record) {
    QJsonObject object;
    object.insert(QStringLiteral("id"), record.id);
    object.insert(QStringLiteral("solverNodeIds"), intVectorToJson(record.solverNodeIds));
    object.insert(QStringLiteral("referenceCoords"), vec3PreciseListToJson(record.referenceCoords));
    object.insert(QStringLiteral("stiffnessMatrix"), denseMatrixToJson(record.stiffnessMatrix));
    return object;
}

QJsonObject serializeBeamElementRecord(const gt::analysis::BeamElementRecord& record) {
    QJsonObject object;
    object.insert(QStringLiteral("id"), record.id);
    object.insert(QStringLiteral("startSolverNodeId"), record.startSolverNodeId);
    object.insert(QStringLiteral("endSolverNodeId"), record.endSolverNodeId);
    object.insert(QStringLiteral("startBaseIndex"), record.startBaseIndex);
    object.insert(QStringLiteral("endBaseIndex"), record.endBaseIndex);
    object.insert(QStringLiteral("referenceStart"), vec3PreciseToJson(record.referenceStart));
    object.insert(QStringLiteral("referenceEnd"), vec3PreciseToJson(record.referenceEnd));
    object.insert(QStringLiteral("referenceAxisY"), vec3PreciseToJson(record.referenceAxisY));
    object.insert(QStringLiteral("referenceAxisZ"), vec3PreciseToJson(record.referenceAxisZ));
    object.insert(QStringLiteral("referenceLength"), record.referenceLength);
    object.insert(QStringLiteral("elasticModulus"), record.elasticModulus);
    object.insert(QStringLiteral("inertiaY"), record.inertiaY);
    object.insert(QStringLiteral("inertiaZ"), record.inertiaZ);
    object.insert(QStringLiteral("axialRigidity"), record.axialRigidity);
    object.insert(QStringLiteral("torsionalRigidity"), record.torsionalRigidity);
    object.insert(QStringLiteral("shearComplianceY"), record.shearComplianceY);
    object.insert(QStringLiteral("shearComplianceZ"), record.shearComplianceZ);
    if (!record.distributedLoadWeight.isZero(0.0)) {
        object.insert(QStringLiteral("distributedLoadWeight"), vec3PreciseToJson(record.distributedLoadWeight));
    }
    return object;
}

gt::analysis::SuperElementRecord deserializeSuperElementRecord(const QJsonObject& object) {
    gt::analysis::SuperElementRecord record;
    record.id = object.value(QStringLiteral("id")).toInt(record.id);
    record.solverNodeIds = intVectorFromJson(object.value(QStringLiteral("solverNodeIds")));
    record.referenceCoords = vec3PreciseListFromJson(object.value(QStringLiteral("referenceCoords")));
    record.stiffnessMatrix = denseMatrixFromJson(object.value(QStringLiteral("stiffnessMatrix")));
    return record;
}

gt::analysis::BeamElementRecord deserializeBeamElementRecord(const QJsonObject& object) {
    gt::analysis::BeamElementRecord record;
    record.id = object.value(QStringLiteral("id")).toInt(record.id);
    record.startSolverNodeId = object.value(QStringLiteral("startSolverNodeId")).toInt(record.startSolverNodeId);
    record.endSolverNodeId = object.value(QStringLiteral("endSolverNodeId")).toInt(record.endSolverNodeId);
    record.startBaseIndex = object.value(QStringLiteral("startBaseIndex")).toInt(record.startBaseIndex);
    record.endBaseIndex = object.value(QStringLiteral("endBaseIndex")).toInt(record.endBaseIndex);
    record.referenceStart = vec3PreciseFromJson(object.value(QStringLiteral("referenceStart")));
    record.referenceEnd = vec3PreciseFromJson(object.value(QStringLiteral("referenceEnd")));
    record.referenceAxisY = vec3PreciseFromJson(object.value(QStringLiteral("referenceAxisY")));
    record.referenceAxisZ = vec3PreciseFromJson(object.value(QStringLiteral("referenceAxisZ")));
    record.referenceLength = object.value(QStringLiteral("referenceLength")).toDouble(record.referenceLength);
    record.elasticModulus = object.value(QStringLiteral("elasticModulus")).toDouble(record.elasticModulus);
    record.inertiaY = object.value(QStringLiteral("inertiaY")).toDouble(record.inertiaY);
    record.inertiaZ = object.value(QStringLiteral("inertiaZ")).toDouble(record.inertiaZ);
    record.axialRigidity = object.value(QStringLiteral("axialRigidity")).toDouble(record.axialRigidity);
    record.torsionalRigidity =
        object.value(QStringLiteral("torsionalRigidity")).toDouble(record.torsionalRigidity);
    record.shearComplianceY = object.value(QStringLiteral("shearComplianceY")).toDouble();
    record.shearComplianceZ = object.value(QStringLiteral("shearComplianceZ")).toDouble();
    if (object.contains(QStringLiteral("distributedLoadWeight"))) {
        record.distributedLoadWeight = vec3PreciseFromJson(object.value(QStringLiteral("distributedLoadWeight")));
    }
    return record;
}

QJsonObject serializeBeamEndMomentRecord(const gt::analysis::BeamEndMomentRecord& record) {
    QJsonObject object;
    object.insert(QStringLiteral("id"), record.id);
    object.insert(QStringLiteral("startMy"), record.startMy);
    object.insert(QStringLiteral("endMy"), record.endMy);
    object.insert(QStringLiteral("startMz"), record.startMz);
    object.insert(QStringLiteral("endMz"), record.endMz);
    return object;
}

gt::analysis::BeamEndMomentRecord deserializeBeamEndMomentRecord(const QJsonObject& object) {
    gt::analysis::BeamEndMomentRecord record;
    record.id = object.value(QStringLiteral("id")).toInt(record.id);
    record.startMy = object.value(QStringLiteral("startMy")).toDouble(record.startMy);
    record.endMy = object.value(QStringLiteral("endMy")).toDouble(record.endMy);
    record.startMz = object.value(QStringLiteral("startMz")).toDouble(record.startMz);
    record.endMz = object.value(QStringLiteral("endMz")).toDouble(record.endMz);
    return record;
}

QJsonArray beamEndMomentsToJson(const std::vector<gt::analysis::BeamEndMomentRecord>& records) {
    QJsonArray array;
    for (const auto& record : records) {
        array.append(serializeBeamEndMomentRecord(record));
    }
    return array;
}

std::vector<gt::analysis::BeamEndMomentRecord> beamEndMomentsFromJson(const QJsonValue& value) {
    std::vector<gt::analysis::BeamEndMomentRecord> records;
    const QJsonArray array = value.toArray();
    records.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        records.push_back(deserializeBeamEndMomentRecord(entry.toObject()));
    }
    return records;
}

gt::analysis::BodyRecord deserializeBodyRecord(const QJsonObject& object) {
    gt::analysis::BodyRecord record;
    record.nodeId = object.value(QStringLiteral("nodeId")).toInt(record.nodeId);
    record.kind = object.value(QStringLiteral("kind")).toString(record.kind);
    record.name = object.value(QStringLiteral("name")).toString(record.name);
    record.solverType = object.value(QStringLiteral("solverType")).toInt(record.solverType);
    record.baseIndex = object.value(QStringLiteral("baseIndex")).toInt(record.baseIndex);
    record.ownedSubnodeIds = intVectorFromJson(object.value(QStringLiteral("ownedSubnodeIds")));
    record.activeSubnodeIds = intVectorFromJson(object.value(QStringLiteral("activeSubnodeIds")));
    record.solverNodeIds = intVectorFromJson(object.value(QStringLiteral("solverNodeIds")));
    record.mass = object.value(QStringLiteral("mass")).toDouble(record.mass);

    for (const QJsonValue& value : object.value(QStringLiteral("initialOwnedCoords")).toArray()) {
        record.initialOwnedCoords.push_back(vec3PreciseFromJson(value));
    }
    for (const QJsonValue& value : object.value(QStringLiteral("initialActiveCoords")).toArray()) {
        record.initialActiveCoords.push_back(vec3PreciseFromJson(value));
    }
    return record;
}

QJsonObject serializeSolverTables(const gt::analysis::SolverTables& tables) {
    QJsonObject object;
    if (!tables.pulleys.isEmpty()) object.insert(QStringLiteral("pulleys"), tables.pulleys);
    if (!tables.axialSprings.isEmpty()) {
        QJsonObject springs;
        for (auto it = tables.axialSprings.cbegin(); it != tables.axialSprings.cend(); ++it)
            springs.insert(QString::number(it.key()), it.value());
        object.insert("axialSprings", springs);
        object.insert("lineElementMasses", doubleVectorToJson(tables.lineElementMasses));
        object.insert("lineElementAreas", doubleVectorToJson(tables.lineElementAreas));
    }
    object.insert(QStringLiteral("nodeTable"), denseMatrixToJson(tables.nodeTable));
    object.insert(QStringLiteral("elementTable"), denseMatrixToJson(tables.elementTable));
    object.insert(QStringLiteral("membraneTable"), denseMatrixToJson(tables.membraneTable));
    object.insert(QStringLiteral("loadTable"), denseMatrixToJson(tables.loadTable));
    object.insert(QStringLiteral("momentLoadTable"), denseMatrixToJson(tables.momentLoadTable));
    object.insert(QStringLiteral("constraintTable"), denseMatrixToJson(tables.constraintTable));
    object.insert(QStringLiteral("groundContactTable"), denseMatrixToJson(tables.groundContactTable));
    object.insert(QStringLiteral("contactPairTable"), denseMatrixToJson(tables.contactPairTable));
    object.insert(QStringLiteral("solverNodeToSubnodeId"), intVectorToJson(tables.solverNodeToSubnodeId));
    object.insert(QStringLiteral("referencedSubnodeIds"), intVectorToJson(tables.referencedSubnodeIds));
    object.insert(QStringLiteral("modelElementIds"), intVectorToJson(tables.modelElementIds));
    object.insert(QStringLiteral("lineElementIds"), intVectorToJson(tables.lineElementIds));
    object.insert(QStringLiteral("membraneElementIds"), intVectorToJson(tables.membraneElementIds));

    QJsonArray subnodeIdToSolverId;
    for (const auto& entry : tables.subnodeIdToSolverId) {
        QJsonObject mapEntry;
        mapEntry.insert(QStringLiteral("subnodeId"), entry.first);
        mapEntry.insert(QStringLiteral("solverId"), entry.second);
        subnodeIdToSolverId.append(mapEntry);
    }
    object.insert(QStringLiteral("subnodeIdToSolverId"), subnodeIdToSolverId);

    QJsonArray bodyRecords;
    for (const auto& record : tables.bodyRecords) {
        bodyRecords.append(serializeBodyRecord(record));
    }
    object.insert(QStringLiteral("bodyRecords"), bodyRecords);

    QJsonArray superElementRecords;
    for (const auto& record : tables.superElementRecords) {
        superElementRecords.append(serializeSuperElementRecord(record));
    }
    object.insert(QStringLiteral("superElementRecords"), superElementRecords);

    QJsonArray beamElementRecords;
    for (const auto& record : tables.beamElementRecords) {
        beamElementRecords.append(serializeBeamElementRecord(record));
    }
    object.insert(QStringLiteral("beamElementRecords"), beamElementRecords);
    return object;
}

gt::analysis::SolverTables deserializeSolverTables(const QJsonObject& object) {
    gt::analysis::SolverTables tables;
    tables.pulleys = object.value(QStringLiteral("pulleys")).toArray();
    tables.nodeTable = denseMatrixFromJson(object.value(QStringLiteral("nodeTable")));
    tables.elementTable = denseMatrixFromJson(object.value(QStringLiteral("elementTable")));
    tables.membraneTable = denseMatrixFromJson(object.value(QStringLiteral("membraneTable")));
    tables.loadTable = denseMatrixFromJson(object.value(QStringLiteral("loadTable")));
    tables.momentLoadTable = denseMatrixFromJson(object.value(QStringLiteral("momentLoadTable")));
    tables.constraintTable = denseMatrixFromJson(object.value(QStringLiteral("constraintTable")));
    tables.groundContactTable = denseMatrixFromJson(object.value(QStringLiteral("groundContactTable")));
    tables.contactPairTable = denseMatrixFromJson(object.value(QStringLiteral("contactPairTable")));
    tables.solverNodeToSubnodeId = intVectorFromJson(object.value(QStringLiteral("solverNodeToSubnodeId")));
    tables.referencedSubnodeIds = intVectorFromJson(object.value(QStringLiteral("referencedSubnodeIds")));
    tables.modelElementIds = intVectorFromJson(object.value(QStringLiteral("modelElementIds")));
    tables.lineElementIds = intVectorFromJson(object.value(QStringLiteral("lineElementIds")));
    const auto springs = object.value("axialSprings").toObject();
    for (auto it = springs.begin(); it != springs.end(); ++it) {
        bool ok = false;
        const int index = it.key().toInt(&ok);
        if (ok && index >= 0 && index < int(tables.lineElementIds.size()) && it.value().isObject())
            tables.axialSprings.insert(index, it.value().toObject());
    }
    tables.lineElementMasses = doubleVectorFromJson(object.value("lineElementMasses"));
    tables.lineElementAreas = doubleVectorFromJson(object.value("lineElementAreas"));
    tables.membraneElementIds = intVectorFromJson(object.value(QStringLiteral("membraneElementIds")));

    for (const QJsonValue& value : object.value(QStringLiteral("subnodeIdToSolverId")).toArray()) {
        const QJsonObject mapEntry = value.toObject();
        const int subnodeId = mapEntry.value(QStringLiteral("subnodeId")).toInt();
        const int solverId = mapEntry.value(QStringLiteral("solverId")).toInt();
        if (subnodeId > 0 && solverId > 0) {
            tables.subnodeIdToSolverId[subnodeId] = solverId;
        }
    }

    for (const QJsonValue& value : object.value(QStringLiteral("bodyRecords")).toArray()) {
        tables.bodyRecords.push_back(deserializeBodyRecord(value.toObject()));
    }
    for (const QJsonValue& value : object.value(QStringLiteral("superElementRecords")).toArray()) {
        tables.superElementRecords.push_back(deserializeSuperElementRecord(value.toObject()));
    }
    for (const QJsonValue& value : object.value(QStringLiteral("beamElementRecords")).toArray()) {
        tables.beamElementRecords.push_back(deserializeBeamElementRecord(value.toObject()));
    }
    return tables;
}

QJsonObject serializeLevenbergMarquardtOutput(const gt::analysis::LevenbergMarquardtOutput& output) {
    QJsonObject object;
    object.insert(QStringLiteral("iterations"), output.iterations);
    object.insert(QStringLiteral("functionEvaluations"), output.functionEvaluations);
    object.insert(QStringLiteral("lambda"), output.lambda);
    object.insert(QStringLiteral("algorithm"), output.algorithm);
    object.insert(QStringLiteral("linearSolveMethod"), output.linearSolveMethod);
    object.insert(QStringLiteral("linearSolveCholCount"), output.linearSolveCholCount);
    object.insert(QStringLiteral("linearSolveLdltCount"), output.linearSolveLdltCount);
    object.insert(QStringLiteral("linearSolveSvdCount"), output.linearSolveSvdCount);
    object.insert(QStringLiteral("linearSolveLltCount"), output.linearSolveLltCount);
    object.insert(QStringLiteral("residualEvalTimeMs"), output.residualEvalTimeMs);
    object.insert(QStringLiteral("jacobianEvalTimeMs"), output.jacobianEvalTimeMs);
    object.insert(QStringLiteral("normalEquationTimeMs"), output.normalEquationTimeMs);
    object.insert(QStringLiteral("linearSolveTimeMs"), output.linearSolveTimeMs);

    QJsonArray history;
    for (const auto& iteration : output.history) {
        history.append(serializeFormFindingIteration(iteration));
    }
    object.insert(QStringLiteral("history"), history);
    return object;
}

gt::analysis::LevenbergMarquardtOutput deserializeLevenbergMarquardtOutput(const QJsonObject& object) {
    gt::analysis::LevenbergMarquardtOutput output;
    output.iterations = object.value(QStringLiteral("iterations")).toInt(output.iterations);
    output.functionEvaluations =
        object.value(QStringLiteral("functionEvaluations")).toInt(output.functionEvaluations);
    output.lambda = object.value(QStringLiteral("lambda")).toDouble(output.lambda);
    output.algorithm = object.value(QStringLiteral("algorithm")).toString(output.algorithm);
    output.linearSolveMethod =
        object.value(QStringLiteral("linearSolveMethod")).toString(output.linearSolveMethod);
    output.linearSolveCholCount =
        object.value(QStringLiteral("linearSolveCholCount")).toInt(output.linearSolveCholCount);
    output.linearSolveLdltCount =
        object.value(QStringLiteral("linearSolveLdltCount")).toInt(output.linearSolveLdltCount);
    output.linearSolveSvdCount =
        object.value(QStringLiteral("linearSolveSvdCount")).toInt(output.linearSolveSvdCount);
    output.linearSolveLltCount =
        object.value(QStringLiteral("linearSolveLltCount")).toInt(output.linearSolveLltCount);
    output.residualEvalTimeMs =
        object.value(QStringLiteral("residualEvalTimeMs")).toDouble(output.residualEvalTimeMs);
    output.jacobianEvalTimeMs =
        object.value(QStringLiteral("jacobianEvalTimeMs")).toDouble(output.jacobianEvalTimeMs);
    output.normalEquationTimeMs =
        object.value(QStringLiteral("normalEquationTimeMs")).toDouble(output.normalEquationTimeMs);
    output.linearSolveTimeMs =
        object.value(QStringLiteral("linearSolveTimeMs")).toDouble(output.linearSolveTimeMs);

    for (const QJsonValue& value : object.value(QStringLiteral("history")).toArray()) {
        output.history.push_back(deserializeFormFindingIteration(value.toObject()));
    }
    return output;
}

std::vector<double> recoverBeamElementForces(
    const gt::analysis::SolverTables& tables,
    const std::unordered_map<int, gt::math::Vector3>& solvedSubnodeCoords);

QJsonArray solvedSubnodeCoordsToJson(
    const std::unordered_map<int, gt::math::Vector3>& coords);

std::unordered_map<int, gt::math::Vector3> solvedSubnodeCoordsFromJson(const QJsonValue& value);

std::shared_ptr<const gt::model::GuiModel> deserializeRemeshedResultModel(const QJsonObject& object) {
    const QJsonValue value = object.value(QStringLiteral("remeshedModel"));
    if (!value.isObject()) {
        return {};
    }
    auto model = std::make_shared<gt::model::GuiModel>();
    if (!deserializeGuiModelObject(value.toObject(), *model, nullptr)) {
        return {};
    }
    return model;
}

// A compact frame omits the solver state. Keep the accepted reactions and
// the nodal mapping needed to interpret the applied load table after reload.
void saveFrameForces(QJsonObject& object, const gt::analysis::FormFindingResult& result) {
    if (result.frameForces.empty()) return;
    QJsonArray rows;
    for (const auto& row : result.frameForces)
        rows.append(QJsonArray{int(row.kind),row.a,row.b,row.pairIndex,
                               row.value.x(),row.value.y(),row.value.z(),row.normal});
    object.insert("frameForces",rows);
}

void readFrameForces(const QJsonObject& object, gt::analysis::FormFindingResult& result) {
    using Force = gt::analysis::FrameForce;
    result.frameForces.clear();
    for (const auto& item : object.value("frameForces").toArray()) {
        const auto row = item.toArray();
        if (row.size()!=8 || !std::all_of(row.begin(),row.end(),[](auto v){return v.isDouble();}))
            continue;
        const int type=row[0].toInt(-1);
        if (type<0 || type>int(Force::Kind::Spring)) continue;
        result.frameForces.push_back({Force::Kind(type),row[1].toInt(),row[2].toInt(),row[3].toInt(),
            gt::math::Vector3(row[4].toDouble(),row[5].toDouble(),row[6].toDouble()),row[7].toDouble()});
    }
}

QJsonObject serializeFormFindingResult(const gt::analysis::FormFindingResult& result) {
    QJsonObject object;
    if (result.remeshedModel) {
        object.insert(QStringLiteral("remeshedModel"), serializeGuiModelObject(*result.remeshedModel));
    }
    object.insert(QStringLiteral("membraneRemeshingPasses"), result.membraneRemeshingPasses);
    saveFrameForces(object,result);
    object.insert(QStringLiteral("tables"), serializeSolverTables(result.tables));
    object.insert(QStringLiteral("solution"), denseVectorToJson(result.solution));
    object.insert(QStringLiteral("residual"), denseVectorToJson(result.residual));
    if (std::isfinite(result.convergenceResidualNorm)) {
        object.insert(QStringLiteral("convergenceResidualNorm"), result.convergenceResidualNorm);
    }
    object.insert(QStringLiteral("solvedNodeTable"), denseMatrixToJson(result.solvedNodeTable));
    object.insert(QStringLiteral("elementForces"), doubleVectorToJson(result.elementForces));
    if (!result.elementSegmentForces.empty()) {
        QJsonObject segmentForceObject;
        for (const auto& [elementId, forces] : result.elementSegmentForces) {
            segmentForceObject.insert(QString::number(elementId), doubleVectorToJson(forces));
        }
        object.insert(QStringLiteral("elementSegmentForces"), segmentForceObject);
    }
    object.insert(QStringLiteral("beamElementForces"), doubleVectorToJson(result.beamElementForces));
    const std::vector<gt::analysis::BeamEndMomentRecord> beamEndMoments =
        !result.beamEndMoments.empty() ? result.beamEndMoments : gt::analysis::computeBeamEndMoments(result);
    if (!beamEndMoments.empty()) {
        object.insert(QStringLiteral("beamEndMoments"), beamEndMomentsToJson(beamEndMoments));
    }
    object.insert(QStringLiteral("exitFlag"), result.exitFlag);
    object.insert(QStringLiteral("dofNumber"), result.dofNumber);
    object.insert(QStringLiteral("constraintNumber"), result.constraintNumber);
    object.insert(QStringLiteral("unknownNumber"), result.unknownNumber);
    object.insert(QStringLiteral("derivativeBackend"), result.derivativeBackend);
    object.insert(QStringLiteral("initialGuessSource"), result.initialGuessSource);
    object.insert(QStringLiteral("output"), serializeLevenbergMarquardtOutput(result.output));

    object.insert(QStringLiteral("solvedSubnodeCoords"),
                  solvedSubnodeCoordsToJson(result.solvedSubnodeCoords));
    return object;
}

QJsonObject serializeSlimFormFindingResult(const gt::analysis::FormFindingResult& result) {
    return serializeFormFindingResult(result);
}

gt::analysis::FormFindingResult deserializeFormFindingResult(const QJsonObject& object) {
    gt::analysis::FormFindingResult result;
    result.remeshedModel = deserializeRemeshedResultModel(object);
    result.membraneRemeshingPasses =
        std::max(0, object.value(QStringLiteral("membraneRemeshingPasses")).toInt());
    result.tables = deserializeSolverTables(object.value(QStringLiteral("tables")).toObject());
    readFrameForces(object,result);
    result.solution = denseVectorFromJson(object.value(QStringLiteral("solution")));
    result.residual = denseVectorFromJson(object.value(QStringLiteral("residual")));
    result.convergenceResidualNorm =
        object.value(QStringLiteral("convergenceResidualNorm")).toDouble(result.convergenceResidualNorm);
    result.solvedNodeTable = denseMatrixFromJson(object.value(QStringLiteral("solvedNodeTable")));
    result.elementForces = doubleVectorFromJson(object.value(QStringLiteral("elementForces")));
    const QJsonObject segmentForceObject =
        object.value(QStringLiteral("elementSegmentForces")).toObject();
    for (auto it = segmentForceObject.constBegin(); it != segmentForceObject.constEnd(); ++it) {
        bool ok = false;
        const int elementId = it.key().toInt(&ok);
        if (ok && elementId > 0) {
            result.elementSegmentForces[elementId] = doubleVectorFromJson(it.value());
        }
    }
    result.beamElementForces =
        doubleVectorFromJson(object.value(QStringLiteral("beamElementForces")));
    result.beamEndMoments = beamEndMomentsFromJson(object.value(QStringLiteral("beamEndMoments")));
    result.exitFlag = object.value(QStringLiteral("exitFlag")).toInt(result.exitFlag);
    result.dofNumber = object.value(QStringLiteral("dofNumber")).toInt(result.dofNumber);
    result.constraintNumber =
        object.value(QStringLiteral("constraintNumber")).toInt(result.constraintNumber);
    result.unknownNumber = object.value(QStringLiteral("unknownNumber")).toInt(result.unknownNumber);
    result.derivativeBackend =
        object.value(QStringLiteral("derivativeBackend")).toString(result.derivativeBackend);
    result.initialGuessSource =
        object.value(QStringLiteral("initialGuessSource")).toString(result.initialGuessSource);
    result.output =
        deserializeLevenbergMarquardtOutput(object.value(QStringLiteral("output")).toObject());

    result.solvedSubnodeCoords =
        solvedSubnodeCoordsFromJson(object.value(QStringLiteral("solvedSubnodeCoords")));
    if (result.beamElementForces.empty() && !result.tables.beamElementRecords.empty()) {
        result.beamElementForces =
            recoverBeamElementForces(result.tables, result.solvedSubnodeCoords);
    }
    if (result.beamEndMoments.empty() && !result.tables.beamElementRecords.empty()) {
        result.beamEndMoments = gt::analysis::computeBeamEndMoments(result);
    }
    return result;
}

QJsonArray solvedSubnodeCoordsToJson(
    const std::unordered_map<int, gt::math::Vector3>& coords) {
    QJsonArray solvedSubnodeCoords;
    for (const auto& entry : coords) {
        solvedSubnodeCoords.append(
            QJsonArray{entry.first, entry.second(0), entry.second(1), entry.second(2)});
    }
    return solvedSubnodeCoords;
}

std::unordered_map<int, gt::math::Vector3> solvedSubnodeCoordsFromJson(const QJsonValue& value) {
    std::unordered_map<int, gt::math::Vector3> coords;
    const QJsonArray array = value.toArray();
    coords.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        if (entry.isArray()) {
            const QJsonArray row = entry.toArray();
            if (row.size() >= 4) {
                const int subnodeId = row.at(0).toInt();
                if (subnodeId > 0) {
                    coords[subnodeId] =
                        gt::math::Vector3(row.at(1).toDouble(),
                                          row.at(2).toDouble(),
                                          row.at(3).toDouble());
                }
            }
            continue;
        }
        if (entry.isObject()) {
            const QJsonObject coordObject = entry.toObject();
            const int subnodeId = coordObject.value(QStringLiteral("subnodeId")).toInt();
            if (subnodeId > 0) {
                coords[subnodeId] = vec3PreciseFromJson(coordObject.value(QStringLiteral("coord")));
            }
        }
    }
    return coords;
}

void applySolvedSubnodeCoordsToModel(
    const std::unordered_map<int, gt::math::Vector3>& coords,
    gt::model::GuiModel* model) {
    if (model == nullptr || coords.empty()) {
        return;
    }
    model->applySolvedSubnodeCoords(coords);
}

std::vector<int> modelElementIdsFor(const gt::model::GuiModel& model) {
    std::vector<int> ids;
    ids.reserve(model.elements().size());
    for (const auto& element : model.elements()) {
        ids.push_back(element.id);
    }
    return ids;
}

void applyElementForcesToModel(const std::vector<int>& elementIds,
                               const std::vector<double>& elementForces,
                               gt::model::GuiModel* model) {
    if (model == nullptr || elementForces.empty()) {
        return;
    }
    model->applyElementForceValues(elementIds, elementForces);
}

void applyDrivenStepTargetLengthsToModel(
    const std::vector<int>& targetElementIds,
    const std::vector<double>& targetLengths,
    gt::model::GuiModel* model) {
    if (model == nullptr || targetElementIds.empty() || targetLengths.empty()) {
        return;
    }
    model->applyLineElementRestLengths(targetElementIds, targetLengths);
}

void applyStaticLoadFactorToModel(gt::model::GuiModel* model,
                                  const std::vector<int>& activeLoadGroupIds,
                                  const std::vector<int>& steppedLoadGroupIds,
                                  double loadFactor) {
    if (model == nullptr || steppedLoadGroupIds.empty() || activeLoadGroupIds.empty()) {
        return;
    }
    for (int steppedLoadGroupId : steppedLoadGroupIds) {
        if (steppedLoadGroupId <= 0) {
            continue;
        }
        if (std::find(activeLoadGroupIds.begin(),
                      activeLoadGroupIds.end(),
                      steppedLoadGroupId) == activeLoadGroupIds.end()) {
            continue;
        }
        model->scaleLoadGroupForPreview(steppedLoadGroupId, loadFactor);
    }
}

gt::math::Vector residualVectorFromNorm(double residualNorm) {
    gt::math::Vector residual = gt::math::Vector::Zero(1);
    residual(0) = std::isfinite(residualNorm) ? residualNorm : 0.0;
    return residual;
}

std::vector<double> recoverBeamElementForces(
    const gt::analysis::SolverTables& tables,
    const std::unordered_map<int, gt::math::Vector3>& solvedSubnodeCoords) {
    std::vector<double> forces;
    forces.reserve(tables.beamElementRecords.size());
    for (const auto& beamElement : tables.beamElementRecords) {
        const int startSubnodeId =
            beamElement.startSolverNodeId > 0
                    && beamElement.startSolverNodeId <= static_cast<int>(tables.solverNodeToSubnodeId.size())
                ? tables.solverNodeToSubnodeId[static_cast<std::size_t>(beamElement.startSolverNodeId - 1)]
                : 0;
        const int endSubnodeId =
            beamElement.endSolverNodeId > 0
                    && beamElement.endSolverNodeId <= static_cast<int>(tables.solverNodeToSubnodeId.size())
                ? tables.solverNodeToSubnodeId[static_cast<std::size_t>(beamElement.endSolverNodeId - 1)]
                : 0;
        const auto startIt = solvedSubnodeCoords.find(startSubnodeId);
        const auto endIt = solvedSubnodeCoords.find(endSubnodeId);
        if (startIt == solvedSubnodeCoords.end() || endIt == solvedSubnodeCoords.end()) {
            forces.push_back(0.0);
            continue;
        }
        const double referenceLength = beamElement.referenceLength > 1.0e-12
            ? beamElement.referenceLength
            : (beamElement.referenceEnd - beamElement.referenceStart).norm();
        const double currentLength = (endIt->second - startIt->second).norm();
        if (!(referenceLength > 1.0e-12)
            || !(beamElement.axialRigidity > 0.0)
            || !std::isfinite(currentLength)) {
            forces.push_back(0.0);
            continue;
        }
        forces.push_back(beamElement.axialRigidity / referenceLength * (currentLength - referenceLength));
    }
    return forces;
}

void populateBeamSolverSubnodeFallback(gt::analysis::SolverTables* tables,
                                       const gt::model::GuiModel& referenceModel) {
    if (tables == nullptr || tables->beamElementRecords.empty()) {
        return;
    }
    int maxSolverNodeId = 0;
    for (const auto& record : tables->beamElementRecords) {
        maxSolverNodeId = std::max(maxSolverNodeId, record.startSolverNodeId);
        maxSolverNodeId = std::max(maxSolverNodeId, record.endSolverNodeId);
    }
    if (maxSolverNodeId <= 0) {
        return;
    }
    if (static_cast<int>(tables->solverNodeToSubnodeId.size()) < maxSolverNodeId) {
        tables->solverNodeToSubnodeId.resize(static_cast<std::size_t>(maxSolverNodeId), 0);
    }

    std::unordered_map<int, const gt::model::BeamElement*> beamsById;
    beamsById.reserve(referenceModel.beamElements().size());
    for (const auto& beamElement : referenceModel.beamElements()) {
        if (beamElement.id > 0) {
            beamsById.emplace(beamElement.id, &beamElement);
        }
    }
    if (beamsById.empty()) {
        return;
    }

    for (const auto& record : tables->beamElementRecords) {
        const auto beamIt = beamsById.find(record.id);
        if (beamIt == beamsById.end() || beamIt->second == nullptr) {
            continue;
        }
        if (record.startSolverNodeId > 0
            && record.startSolverNodeId <= static_cast<int>(tables->solverNodeToSubnodeId.size())) {
            tables->solverNodeToSubnodeId[static_cast<std::size_t>(record.startSolverNodeId - 1)] =
                beamIt->second->startSubnodeId;
        }
        if (record.endSolverNodeId > 0
            && record.endSolverNodeId <= static_cast<int>(tables->solverNodeToSubnodeId.size())) {
            tables->solverNodeToSubnodeId[static_cast<std::size_t>(record.endSolverNodeId - 1)] =
                beamIt->second->endSubnodeId;
        }
    }
}

void populateCompactResultMetadata(gt::analysis::FormFindingResult* result,
                                   const QJsonObject& object,
                                   const gt::model::GuiModel& referenceModel) {
    if (result == nullptr) {
        return;
    }
    result->remeshedModel = deserializeRemeshedResultModel(object);
    result->membraneRemeshingPasses =
        std::max(0, object.value(QStringLiteral("membraneRemeshingPasses")).toInt());
    const gt::model::GuiModel& topologyModel =
        result->remeshedModel ? *result->remeshedModel : referenceModel;
    result->dofNumber = object.value(QStringLiteral("dofNumber")).toInt(result->dofNumber);
    result->constraintNumber =
        object.value(QStringLiteral("constraintNumber")).toInt(result->constraintNumber);
    result->unknownNumber =
        object.value(QStringLiteral("unknownNumber")).toInt(result->unknownNumber);
    result->exitFlag = object.value(QStringLiteral("exitFlag")).toInt(result->exitFlag);
    result->convergenceResidualNorm =
        object.value(QStringLiteral("convergenceResidualNorm")).toDouble(result->convergenceResidualNorm);
    result->derivativeBackend =
        object.value(QStringLiteral("derivativeBackend")).toString(result->derivativeBackend);
    result->initialGuessSource =
        object.value(QStringLiteral("initialGuessSource")).toString(result->initialGuessSource);
    result->elementForces = doubleVectorFromJson(object.value(QStringLiteral("elementForces")));
    result->elementSegmentForces.clear();
    const QJsonObject segmentForceObject =
        object.value(QStringLiteral("elementSegmentForces")).toObject();
    for (auto it = segmentForceObject.constBegin(); it != segmentForceObject.constEnd(); ++it) {
        bool ok = false;
        const int elementId = it.key().toInt(&ok);
        if (ok && elementId > 0) {
            result->elementSegmentForces[elementId] = doubleVectorFromJson(it.value());
        }
    }
    result->beamElementForces =
        doubleVectorFromJson(object.value(QStringLiteral("beamElementForces")));
    result->beamEndMoments = beamEndMomentsFromJson(object.value(QStringLiteral("beamEndMoments")));
    result->tables.modelElementIds = intVectorFromJson(object.value(QStringLiteral("modelElementIds")));
    if (result->tables.modelElementIds.empty()) {
        result->tables.modelElementIds = modelElementIdsFor(topologyModel);
    }
    result->tables.lineElementIds = intVectorFromJson(object.value(QStringLiteral("lineElementIds")));
    const auto lengths = object.value("springFreeLengths").toObject();
    for (auto it = lengths.begin(); it != lengths.end(); ++it) {
        bool ok = false;
        const int index = it.key().toInt(&ok);
        if (!ok || index < 0 || index >= int(result->tables.lineElementIds.size())) continue;
        const auto* element = topologyModel.findElement(result->tables.lineElementIds[index]);
        const double length = it.value().toDouble();
        if (element && gt::model::isAxialSpring(*element) && length > 0. && std::isfinite(length)) {
            auto settings = gt::model::springSettings(*element);
            settings["freeLength"] = length;
            result->tables.axialSprings.insert(index, settings);
        }
    }
    result->tables.membraneElementIds = intVectorFromJson(object.value(QStringLiteral("membraneElementIds")));
    readFrameForces(object,*result);
    result->tables.solverNodeToSubnodeId = intVectorFromJson(object.value("solverNodeToSubnodeId"));
    result->tables.loadTable = denseMatrixFromJson(object.value(QStringLiteral("loadTable")));
    result->tables.momentLoadTable = denseMatrixFromJson(object.value(QStringLiteral("momentLoadTable")));
    result->tables.beamElementRecords.clear();
    for (const QJsonValue& value : object.value(QStringLiteral("beamElementRecords")).toArray()) {
        result->tables.beamElementRecords.push_back(deserializeBeamElementRecord(value.toObject()));
    }
    populateBeamSolverSubnodeFallback(&result->tables, topologyModel);
    if (object.contains(QStringLiteral("residual"))) {
        result->residual = denseVectorFromJson(object.value(QStringLiteral("residual")));
    } else {
        result->residual =
            residualVectorFromNorm(object.value(QStringLiteral("residualNorm")).toDouble(0.0));
    }
    result->solvedSubnodeCoords =
        solvedSubnodeCoordsFromJson(object.value(QStringLiteral("solvedSubnodeCoords")));
    if (result->solvedSubnodeCoords.empty()) {
        for (const auto& node : topologyModel.generalizedNodes()) {
            for (const auto& subnode : node.subnodes) {
                result->solvedSubnodeCoords[subnode.id] = subnode.preciseLocalCoord;
            }
        }
    }
    if (result->beamElementForces.empty() && !result->tables.beamElementRecords.empty()) {
        result->beamElementForces =
            recoverBeamElementForces(result->tables, result->solvedSubnodeCoords);
    }
    if (result->beamEndMoments.empty() && !result->tables.beamElementRecords.empty()) {
        result->beamEndMoments = gt::analysis::computeBeamEndMoments(*result);
    }
}

// 动力/断索及静力加载步的逐帧结果里，拓扑/截面/荷载等字段在整个时程中通常不变，却被
// 每帧重复写盘。下面把与首帧字节相同的重字段从各帧移除、抽到 task 级共享块只存一份，
// 载入时缺字段的帧再从共享块回填。策略仅为“与共享块相同则省略”，故静力加载步里真正
// 逐帧变化的字段（如按荷载因子缩放的 loadTable）仍会照常逐帧写，不做任何语义假设。
const QStringList& sharedFrameTableKeys() {
    static const QStringList keys = {
        QStringLiteral("modelElementIds"),
        QStringLiteral("lineElementIds"),
        QStringLiteral("springFreeLengths"),
        QStringLiteral("membraneElementIds"),
        QStringLiteral("loadTable"),
        QStringLiteral("solverNodeToSubnodeId"),
        QStringLiteral("momentLoadTable"),
        QStringLiteral("beamElementRecords"),
    };
    return keys;
}

// 从 stepsArray（每元素含 "compactFrame"）抽取共享帧表并就地去重，返回共享块。
// 不足两帧时不去重（无收益），返回空对象。
QJsonObject extractSharedFrameTables(QJsonArray& stepsArray) {
    QJsonObject shared;
    if (stepsArray.size() < 2) {
        return shared;
    }
    const QJsonObject firstFrame =
        stepsArray.at(0).toObject().value(QStringLiteral("compactFrame")).toObject();
    for (const QString& key : sharedFrameTableKeys()) {
        if (firstFrame.contains(key)) {
            shared.insert(key, firstFrame.value(key));
        }
    }
    if (shared.isEmpty()) {
        return shared;
    }
    for (int i = 0; i < stepsArray.size(); ++i) {
        QJsonObject stepObject = stepsArray.at(i).toObject();
        if (!stepObject.contains(QStringLiteral("compactFrame"))) {
            continue;
        }
        QJsonObject frame = stepObject.value(QStringLiteral("compactFrame")).toObject();
        bool changed = false;
        for (const QString& key : sharedFrameTableKeys()) {
            if (frame.contains(key) && frame.value(key) == shared.value(key)) {
                frame.remove(key);
                changed = true;
            }
        }
        if (changed) {
            stepObject.insert(QStringLiteral("compactFrame"), frame);
            stepsArray.replace(i, stepObject);
        }
    }
    return shared;
}

// 载入时把共享块里、帧中缺失的字段回填进 compactFrame。
QJsonObject mergeSharedFrameTables(const QJsonObject& compactFrame,
                                   const QJsonObject& sharedFrameTables) {
    if (sharedFrameTables.isEmpty()) {
        return compactFrame;
    }
    QJsonObject merged = compactFrame;
    for (auto it = sharedFrameTables.constBegin(); it != sharedFrameTables.constEnd(); ++it) {
        if (!merged.contains(it.key())) {
            merged.insert(it.key(), it.value());
        }
    }
    return merged;
}

QJsonObject serializeCompactStepResult(const gt::analysis::FormFindingResult& result,
                                       const gt::model::GuiModel& previewModel,
                                       double residualNorm,
                                       int exitFlag) {
    QJsonObject object;
    object.insert(QStringLiteral("format"), QStringLiteral("compact-result-frame-v1"));
    saveFrameForces(object,result);
    if (result.tables.loadTable.rows() || result.tables.momentLoadTable.rows())
        object.insert("solverNodeToSubnodeId",intVectorToJson(result.tables.solverNodeToSubnodeId));
    if (result.remeshedModel) {
        object.insert(QStringLiteral("remeshedModel"), serializeGuiModelObject(*result.remeshedModel));
    }
    object.insert(QStringLiteral("membraneRemeshingPasses"), result.membraneRemeshingPasses);
    object.insert(QStringLiteral("dofNumber"), result.dofNumber);
    object.insert(QStringLiteral("constraintNumber"), result.constraintNumber);
    object.insert(QStringLiteral("unknownNumber"), result.unknownNumber);
    object.insert(QStringLiteral("exitFlag"), exitFlag);
    object.insert(QStringLiteral("residualNorm"), residualNorm);
    if (std::isfinite(result.convergenceResidualNorm)) {
        object.insert(QStringLiteral("convergenceResidualNorm"), result.convergenceResidualNorm);
    }
    object.insert(QStringLiteral("elementForces"), doubleVectorToJson(result.elementForces));
    if (!result.elementSegmentForces.empty()) {
        QJsonObject segmentForceObject;
        for (const auto& [elementId, forces] : result.elementSegmentForces) {
            segmentForceObject.insert(QString::number(elementId), doubleVectorToJson(forces));
        }
        object.insert(QStringLiteral("elementSegmentForces"), segmentForceObject);
    }
    object.insert(QStringLiteral("beamElementForces"), doubleVectorToJson(result.beamElementForces));
    const std::vector<gt::analysis::BeamEndMomentRecord> beamEndMoments =
        !result.beamEndMoments.empty() ? result.beamEndMoments : gt::analysis::computeBeamEndMoments(result);
    if (!beamEndMoments.empty()) {
        object.insert(QStringLiteral("beamEndMoments"), beamEndMomentsToJson(beamEndMoments));
    }
    object.insert(QStringLiteral("modelElementIds"),
                  intVectorToJson(result.tables.modelElementIds.empty()
                                      ? modelElementIdsFor(previewModel)
                                      : result.tables.modelElementIds));
    object.insert(QStringLiteral("lineElementIds"), intVectorToJson(result.tables.lineElementIds));
    // The compact format omits elementTable. Preserve just the effective
    // free lengths (e.g. after thermal expansion), keyed by relative line row.
    const auto& tables = result.tables;
    if (!tables.axialSprings.isEmpty()) {
        QJsonObject lengths;
        const int offset = int(tables.elementTable.rows()) - int(tables.lineElementIds.size());
        for (auto it = tables.axialSprings.cbegin(); it != tables.axialSprings.cend(); ++it) {
            const int i = it.key();
            if (i < 0 || i >= int(tables.lineElementIds.size())) continue;
            const double length = offset >= 0 && tables.elementTable.cols() > 4
                ? tables.elementTable(offset + i, 4) : it.value().value("freeLength").toDouble();
            if (length > 0. && std::isfinite(length)) lengths.insert(QString::number(i), length);
        }
        object.insert("springFreeLengths", lengths);
    }
    object.insert(QStringLiteral("membraneElementIds"), intVectorToJson(result.tables.membraneElementIds));
    object.insert(QStringLiteral("loadTable"), denseMatrixToJson(result.tables.loadTable));
    object.insert(QStringLiteral("momentLoadTable"), denseMatrixToJson(result.tables.momentLoadTable));
    QJsonArray beamElementRecords;
    for (const auto& record : result.tables.beamElementRecords) {
        beamElementRecords.append(serializeBeamElementRecord(record));
    }
    object.insert(QStringLiteral("beamElementRecords"), beamElementRecords);
    if (!result.solvedSubnodeCoords.empty()) {
        object.insert(QStringLiteral("solvedSubnodeCoords"),
                      solvedSubnodeCoordsToJson(result.solvedSubnodeCoords));
    } else {
        std::unordered_map<int, gt::math::Vector3> coords;
        for (const auto& node : previewModel.generalizedNodes()) {
            for (const auto& subnode : node.subnodes) {
                coords[subnode.id] = subnode.preciseLocalCoord;
            }
        }
        object.insert(QStringLiteral("solvedSubnodeCoords"),
                      solvedSubnodeCoordsToJson(coords));
    }
    object.insert(QStringLiteral("derivativeBackend"), result.derivativeBackend);
    object.insert(QStringLiteral("initialGuessSource"), result.initialGuessSource);
    return object;
}

QJsonObject serializeCompactDrivenStepFrame(
    const gt::analysis::DrivenSimulationStepResult& step,
    const gt::analysis::DrivenSimulationResult& result) {
    const gt::model::GuiModel& frameReferenceModel =
        !step.previewModel.generalizedNodes().empty() ? step.previewModel : result.baseModel;
    QJsonObject object = serializeCompactStepResult(step.formFindingResult,
                                                    frameReferenceModel,
                                                    step.residualNorm,
                                                    step.exitFlag);
    object.insert(QStringLiteral("targetElementIds"), intVectorToJson(result.targetElementIds));
    return object;
}

QJsonObject drivenFrictionContactToJson(const gt::analysis::DrivenFrictionContactStepResult& contact) {
    QJsonObject object;
    object.insert(QStringLiteral("elementId"), contact.elementId);
    object.insert(QStringLiteral("subnodeId"), contact.subnodeId);
    object.insert(QStringLiteral("contactIndex"), contact.contactIndex);
    object.insert(QStringLiteral("leftSegmentElementId"), contact.leftSegmentElementId);
    object.insert(QStringLiteral("rightSegmentElementId"), contact.rightSegmentElementId);
    object.insert(QStringLiteral("state"), contact.state);
    object.insert(QStringLiteral("previousState"), contact.previousState);
    object.insert(QStringLiteral("stateChanged"), contact.stateChanged);
    object.insert(QStringLiteral("slip"), contact.slip);
    object.insert(QStringLiteral("wrapAngle"), contact.wrapAngle);
    object.insert(QStringLiteral("leftLength"), contact.leftLength);
    object.insert(QStringLiteral("rightLength"), contact.rightLength);
    object.insert(QStringLiteral("leftRestLength"), contact.leftRestLength);
    object.insert(QStringLiteral("rightRestLength"), contact.rightRestLength);
    object.insert(QStringLiteral("leftForce"), contact.leftForce);
    object.insert(QStringLiteral("rightForce"), contact.rightForce);
    object.insert(QStringLiteral("logForceRatio"), contact.logForceRatio);
    if (std::isfinite(contact.dissipatedEnergy))
        object.insert(QStringLiteral("dissipatedEnergy"), contact.dissipatedEnergy);
    object.insert(QStringLiteral("capstanLimit"), contact.capstanLimit);
    object.insert(QStringLiteral("utilization"), contact.utilization);
    object.insert(QStringLiteral("capstanLogResidual"), contact.capstanLogResidual);
    object.insert(QStringLiteral("capstanForceResidual"), contact.capstanForceResidual);
    return object;
}

gt::analysis::DrivenFrictionContactStepResult drivenFrictionContactFromJson(const QJsonValue& value) {
    const QJsonObject object = value.toObject();
    gt::analysis::DrivenFrictionContactStepResult contact;
    contact.elementId = object.value(QStringLiteral("elementId")).toInt();
    contact.subnodeId = object.value(QStringLiteral("subnodeId")).toInt();
    contact.contactIndex = object.value(QStringLiteral("contactIndex")).toInt();
    contact.leftSegmentElementId = object.value(QStringLiteral("leftSegmentElementId")).toInt();
    contact.rightSegmentElementId = object.value(QStringLiteral("rightSegmentElementId")).toInt();
    contact.state = object.value(QStringLiteral("state")).toString(QStringLiteral("stick"));
    contact.previousState = object.value(QStringLiteral("previousState")).toString(contact.state);
    contact.stateChanged = object.value(QStringLiteral("stateChanged")).toBool(false);
    contact.slip = object.value(QStringLiteral("slip")).toDouble(0.0);
    contact.wrapAngle = object.value(QStringLiteral("wrapAngle")).toDouble(0.0);
    contact.leftLength = object.value(QStringLiteral("leftLength")).toDouble(0.0);
    contact.rightLength = object.value(QStringLiteral("rightLength")).toDouble(0.0);
    contact.leftRestLength = object.value(QStringLiteral("leftRestLength")).toDouble(0.0);
    contact.rightRestLength = object.value(QStringLiteral("rightRestLength")).toDouble(0.0);
    contact.leftForce = object.value(QStringLiteral("leftForce")).toDouble(0.0);
    contact.rightForce = object.value(QStringLiteral("rightForce")).toDouble(0.0);
    contact.logForceRatio = object.value(QStringLiteral("logForceRatio")).toDouble(0.0);
    contact.dissipatedEnergy = object.value(QStringLiteral("dissipatedEnergy"))
                                    .toDouble(std::numeric_limits<double>::quiet_NaN());
    contact.capstanLimit = object.value(QStringLiteral("capstanLimit")).toDouble(0.0);
    contact.utilization = object.value(QStringLiteral("utilization")).toDouble(0.0);
    contact.capstanLogResidual =
        object.value(QStringLiteral("capstanLogResidual")).toDouble(std::numeric_limits<double>::quiet_NaN());
    contact.capstanForceResidual =
        object.value(QStringLiteral("capstanForceResidual")).toDouble(std::numeric_limits<double>::quiet_NaN());
    return contact;
}

QJsonArray drivenFrictionContactsToJson(
    const std::vector<gt::analysis::DrivenFrictionContactStepResult>& contacts) {
    QJsonArray array;
    for (const auto& contact : contacts) {
        array.append(drivenFrictionContactToJson(contact));
    }
    return array;
}

std::vector<gt::analysis::DrivenFrictionContactStepResult> drivenFrictionContactsFromJson(
    const QJsonValue& value) {
    std::vector<gt::analysis::DrivenFrictionContactStepResult> contacts;
    const QJsonArray array = value.toArray();
    contacts.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& contactValue : array) {
        contacts.push_back(drivenFrictionContactFromJson(contactValue));
    }
    return contacts;
}

void hydrateCompactDrivenStep(const QJsonObject& compactFrame,
                              const gt::model::GuiModel& baseModel,
                              gt::analysis::DrivenSimulationStepResult* step) {
    if (step == nullptr) {
        return;
    }
    populateCompactResultMetadata(&step->formFindingResult, compactFrame, baseModel);
    if (step->formFindingResult.remeshedModel) {
        step->previewModel = *step->formFindingResult.remeshedModel;
    } else if (step->previewModel.generalizedNodes().empty()) {
        step->previewModel = baseModel;
    }
    if (step->previewModel.generalizedNodes().empty()) {
        return;
    }
    applyDrivenStepTargetLengthsToModel(
        intVectorFromJson(compactFrame.value(QStringLiteral("targetElementIds"))),
        step->targetLengths,
        &step->previewModel);
    if (!step->formFindingResult.solvedSubnodeCoords.empty()) {
        applySolvedSubnodeCoordsToModel(step->formFindingResult.solvedSubnodeCoords,
                                        &step->previewModel);
    }
    applyElementForcesToModel(step->formFindingResult.tables.modelElementIds,
                              step->formFindingResult.elementForces,
                              &step->previewModel);
}

void hydrateCompactStaticStep(const QJsonObject& compactFrame,
                              const gt::model::GuiModel& referenceModel,
                              const std::vector<int>& activeLoadGroupIds,
                              const std::vector<int>& steppedLoadGroupIds,
                              gt::analysis::AnalysisTask::StaticStepResult* step) {
    if (step == nullptr) {
        return;
    }
    populateCompactResultMetadata(&step->formFindingResult, compactFrame, referenceModel);
    if (step->formFindingResult.remeshedModel) {
        step->previewModel = *step->formFindingResult.remeshedModel;
    } else if (step->previewModel.generalizedNodes().empty()) {
        step->previewModel = referenceModel;
    }
    if (step->previewModel.generalizedNodes().empty()) {
        return;
    }
    applyStaticLoadFactorToModel(&step->previewModel,
                                 activeLoadGroupIds,
                                 steppedLoadGroupIds,
                                 step->loadFactor);
    if (!step->formFindingResult.solvedSubnodeCoords.empty()) {
        applySolvedSubnodeCoordsToModel(step->formFindingResult.solvedSubnodeCoords,
                                        &step->previewModel);
    }
    applyElementForcesToModel(step->formFindingResult.tables.modelElementIds,
                              step->formFindingResult.elementForces,
                              &step->previewModel);
}

QJsonObject serializeGlobalStabilityOptions(const gt::analysis::GlobalStabilityOptions& options) {
    QJsonObject object;
    object.insert(QStringLiteral("bucklingModeCount"), options.bucklingModeCount);
    object.insert(QStringLiteral("eigenSolver"), options.eigenSolver);
    object.insert(QStringLiteral("eigenvalueTolerance"), options.eigenvalueTolerance);
    object.insert(QStringLiteral("maxEigenIterations"), options.maxEigenIterations);
    object.insert(QStringLiteral("computeNonlinear"), options.computeNonlinear);
    object.insert(QStringLiteral("imperfectionMode"), options.imperfectionMode);
    object.insert(QStringLiteral("imperfectionSpanDivisor"), options.imperfectionSpanDivisor);
    object.insert(QStringLiteral("imperfectionAmplitude"), options.imperfectionAmplitude);
    object.insert(QStringLiteral("imperfectionBothSigns"), options.imperfectionBothSigns);
    object.insert(QStringLiteral("maxLoadFactor"), options.maxLoadFactor);
    object.insert(QStringLiteral("initialLoadIncrement"), options.initialLoadIncrement);
    object.insert(QStringLiteral("loadFactorTolerance"), options.loadFactorTolerance);
    object.insert(QStringLiteral("maxNonlinearSolves"), options.maxNonlinearSolves);
    object.insert(QStringLiteral("snapThroughRatio"), options.snapThroughRatio);
    object.insert(QStringLiteral("requiredFactor"), options.requiredFactor);
    return object;
}

gt::analysis::GlobalStabilityOptions deserializeGlobalStabilityOptions(const QJsonObject& object) {
    gt::analysis::GlobalStabilityOptions options;
    options.bucklingModeCount = object.value(QStringLiteral("bucklingModeCount")).toInt(options.bucklingModeCount);
    options.eigenSolver = object.value(QStringLiteral("eigenSolver")).toString(options.eigenSolver);
    options.eigenvalueTolerance =
        object.value(QStringLiteral("eigenvalueTolerance")).toDouble(options.eigenvalueTolerance);
    options.maxEigenIterations = object.value(QStringLiteral("maxEigenIterations")).toInt(options.maxEigenIterations);
    options.computeNonlinear = object.value(QStringLiteral("computeNonlinear")).toBool(options.computeNonlinear);
    options.imperfectionMode = object.value(QStringLiteral("imperfectionMode")).toString(options.imperfectionMode);
    options.imperfectionSpanDivisor =
        object.value(QStringLiteral("imperfectionSpanDivisor")).toDouble(options.imperfectionSpanDivisor);
    options.imperfectionAmplitude =
        object.value(QStringLiteral("imperfectionAmplitude")).toDouble(options.imperfectionAmplitude);
    options.imperfectionBothSigns =
        object.value(QStringLiteral("imperfectionBothSigns")).toBool(options.imperfectionBothSigns);
    options.maxLoadFactor = object.value(QStringLiteral("maxLoadFactor")).toDouble(options.maxLoadFactor);
    options.initialLoadIncrement =
        object.value(QStringLiteral("initialLoadIncrement")).toDouble(options.initialLoadIncrement);
    options.loadFactorTolerance =
        object.value(QStringLiteral("loadFactorTolerance")).toDouble(options.loadFactorTolerance);
    options.maxNonlinearSolves = object.value(QStringLiteral("maxNonlinearSolves")).toInt(options.maxNonlinearSolves);
    options.snapThroughRatio = object.value(QStringLiteral("snapThroughRatio")).toDouble(options.snapThroughRatio);
    options.requiredFactor = object.value(QStringLiteral("requiredFactor")).toDouble(options.requiredFactor);
    return options;
}

// NaN/Inf 不能写入 JSON：用 null 表示，读回时恢复为 NaN。
QJsonValue finiteOrNull(double value) {
    return std::isfinite(value) ? QJsonValue(value) : QJsonValue();
}

double finiteOrNaN(const QJsonValue& value) {
    return value.isDouble() ? value.toDouble() : std::numeric_limits<double>::quiet_NaN();
}

QJsonObject serializeGlobalStabilityResult(const gt::analysis::GlobalStabilityResult& result) {
    QJsonObject object;
    object.insert(QStringLiteral("linearOk"), result.linearOk);
    object.insert(QStringLiteral("linearMessage"), result.linearMessage);
    object.insert(QStringLiteral("bucklingFactors"), denseVectorToJson(result.bucklingFactors));
    QJsonArray modeTables;
    for (const auto& table : result.bucklingModeNodeTables) {
        modeTables.append(denseMatrixToJson(table));
    }
    object.insert(QStringLiteral("bucklingModeNodeTables"), modeTables);
    object.insert(QStringLiteral("eigenSolverUsed"), result.eigenSolverUsed);
    object.insert(QStringLiteral("designLoadStiffnessPositive"), result.designLoadStiffnessPositive);
    object.insert(QStringLiteral("linearFactor"), finiteOrNull(result.linearFactor));
    object.insert(QStringLiteral("nonlinearComputed"), result.nonlinearComputed);
    QJsonArray runs;
    for (const auto& run : result.nonlinearRuns) {
        QJsonObject runObject;
        runObject.insert(QStringLiteral("imperfectionSign"), run.imperfectionSign);
        runObject.insert(QStringLiteral("imperfectionAmplitude"), run.imperfectionAmplitude);
        runObject.insert(QStringLiteral("criticalFactor"), finiteOrNull(run.criticalFactor));
        runObject.insert(QStringLiteral("reachedMaxFactor"), run.reachedMaxFactor);
        runObject.insert(QStringLiteral("terminationReason"), run.terminationReason);
        runObject.insert(QStringLiteral("solveCount"), run.solveCount);
        QJsonArray path;
        for (const auto& point : run.path) {
            QJsonObject pointObject;
            pointObject.insert(QStringLiteral("loadFactor"), point.loadFactor);
            pointObject.insert(QStringLiteral("maxDisplacement"), point.maxDisplacement);
            pointObject.insert(QStringLiteral("converged"), point.converged);
            pointObject.insert(QStringLiteral("stiffnessPositive"), point.stiffnessPositive);
            pointObject.insert(QStringLiteral("accepted"), point.accepted);
            pointObject.insert(QStringLiteral("negativePivotCount"), point.negativePivotCount);
            pointObject.insert(QStringLiteral("minPivotRatio"), finiteOrNull(point.minPivotRatio));
            pointObject.insert(QStringLiteral("note"), point.note);
            path.append(pointObject);
        }
        runObject.insert(QStringLiteral("path"), path);
        QJsonArray tables;
        for (const auto& table : run.acceptedNodeTables) {
            tables.append(denseMatrixToJson(table));
        }
        runObject.insert(QStringLiteral("acceptedNodeTables"), tables);
        runObject.insert(QStringLiteral("acceptedLoadFactors"), doubleVectorToJson(run.acceptedLoadFactors));
        runs.append(runObject);
    }
    object.insert(QStringLiteral("nonlinearRuns"), runs);
    object.insert(QStringLiteral("governingRunIndex"), result.governingRunIndex);
    object.insert(QStringLiteral("nonlinearFactor"), finiteOrNull(result.nonlinearFactor));
    object.insert(QStringLiteral("nonlinearIsLowerBound"), result.nonlinearIsLowerBound);
    object.insert(QStringLiteral("nonlinearTerminationReason"), result.nonlinearTerminationReason);
    object.insert(QStringLiteral("imperfectionDescription"), result.imperfectionDescription);
    object.insert(QStringLiteral("referenceSpan"), result.referenceSpan);
    object.insert(QStringLiteral("designMaxDisplacement"), result.designMaxDisplacement);
    object.insert(QStringLiteral("requiredFactor"), result.requiredFactor);
    object.insert(QStringLiteral("dofNumber"), result.dofNumber);
    object.insert(QStringLiteral("constraintNumber"), result.constraintNumber);
    object.insert(QStringLiteral("projectedDofNumber"), result.projectedDofNumber);
    QJsonArray warnings;
    for (const QString& warning : result.warnings) {
        warnings.append(warning);
    }
    object.insert(QStringLiteral("warnings"), warnings);
    return object;
}

gt::analysis::GlobalStabilityResult deserializeGlobalStabilityResult(const QJsonObject& object) {
    gt::analysis::GlobalStabilityResult result;
    result.linearOk = object.value(QStringLiteral("linearOk")).toBool(false);
    result.linearMessage = object.value(QStringLiteral("linearMessage")).toString();
    result.bucklingFactors = denseVectorFromJson(object.value(QStringLiteral("bucklingFactors")));
    for (const QJsonValue& table : object.value(QStringLiteral("bucklingModeNodeTables")).toArray()) {
        result.bucklingModeNodeTables.push_back(denseMatrixFromJson(table));
    }
    result.eigenSolverUsed = object.value(QStringLiteral("eigenSolverUsed")).toString();
    result.designLoadStiffnessPositive = object.value(QStringLiteral("designLoadStiffnessPositive")).toBool(true);
    result.linearFactor = finiteOrNaN(object.value(QStringLiteral("linearFactor")));
    result.nonlinearComputed = object.value(QStringLiteral("nonlinearComputed")).toBool(false);
    for (const QJsonValue& runValue : object.value(QStringLiteral("nonlinearRuns")).toArray()) {
        const QJsonObject runObject = runValue.toObject();
        gt::analysis::GlobalStabilityNonlinearRun run;
        run.imperfectionSign = runObject.value(QStringLiteral("imperfectionSign")).toDouble(1.0);
        run.imperfectionAmplitude = runObject.value(QStringLiteral("imperfectionAmplitude")).toDouble(0.0);
        run.criticalFactor = finiteOrNaN(runObject.value(QStringLiteral("criticalFactor")));
        run.reachedMaxFactor = runObject.value(QStringLiteral("reachedMaxFactor")).toBool(false);
        run.terminationReason = runObject.value(QStringLiteral("terminationReason")).toString();
        run.solveCount = runObject.value(QStringLiteral("solveCount")).toInt(0);
        for (const QJsonValue& pointValue : runObject.value(QStringLiteral("path")).toArray()) {
            const QJsonObject pointObject = pointValue.toObject();
            gt::analysis::GlobalStabilityPathPoint point;
            point.loadFactor = pointObject.value(QStringLiteral("loadFactor")).toDouble();
            point.maxDisplacement = pointObject.value(QStringLiteral("maxDisplacement")).toDouble();
            point.converged = pointObject.value(QStringLiteral("converged")).toBool(false);
            point.stiffnessPositive = pointObject.value(QStringLiteral("stiffnessPositive")).toBool(false);
            point.accepted = pointObject.value(QStringLiteral("accepted")).toBool(false);
            point.negativePivotCount = pointObject.value(QStringLiteral("negativePivotCount")).toInt(0);
            point.minPivotRatio = finiteOrNaN(pointObject.value(QStringLiteral("minPivotRatio")));
            point.note = pointObject.value(QStringLiteral("note")).toString();
            run.path.push_back(point);
        }
        for (const QJsonValue& table : runObject.value(QStringLiteral("acceptedNodeTables")).toArray()) {
            run.acceptedNodeTables.push_back(denseMatrixFromJson(table));
        }
        run.acceptedLoadFactors = doubleVectorFromJson(runObject.value(QStringLiteral("acceptedLoadFactors")));
        result.nonlinearRuns.push_back(std::move(run));
    }
    result.governingRunIndex = object.value(QStringLiteral("governingRunIndex")).toInt(-1);
    result.nonlinearFactor = finiteOrNaN(object.value(QStringLiteral("nonlinearFactor")));
    result.nonlinearIsLowerBound = object.value(QStringLiteral("nonlinearIsLowerBound")).toBool(false);
    result.nonlinearTerminationReason = object.value(QStringLiteral("nonlinearTerminationReason")).toString();
    result.imperfectionDescription = object.value(QStringLiteral("imperfectionDescription")).toString();
    result.referenceSpan = object.value(QStringLiteral("referenceSpan")).toDouble();
    result.designMaxDisplacement = object.value(QStringLiteral("designMaxDisplacement")).toDouble();
    result.requiredFactor = object.value(QStringLiteral("requiredFactor")).toDouble(result.requiredFactor);
    result.dofNumber = object.value(QStringLiteral("dofNumber")).toInt();
    result.constraintNumber = object.value(QStringLiteral("constraintNumber")).toInt();
    result.projectedDofNumber = object.value(QStringLiteral("projectedDofNumber")).toInt();
    for (const QJsonValue& warning : object.value(QStringLiteral("warnings")).toArray()) {
        result.warnings.push_back(warning.toString());
    }
    return result;
}

QJsonObject serializeAnalysisTask(const gt::analysis::AnalysisTask& task) {
    QJsonObject object;
    object.insert(QStringLiteral("id"), task.id);
    object.insert(QStringLiteral("typeKey"), task.typeKey);
    object.insert(QStringLiteral("name"), task.name);
    if (task.typeKey == QStringLiteral("drivensimulation")) {
        QJsonObject drivenOptions;
        drivenOptions.insert(QStringLiteral("driverMode"), task.drivenOptions.driverMode);
        drivenOptions.insert(QStringLiteral("airDriveMode"), task.drivenOptions.airDriveMode);
        drivenOptions.insert(QStringLiteral("baseTaskSourceKey"), task.drivenOptions.baseTaskSourceKey);
        drivenOptions.insert(QStringLiteral("baseTaskId"), task.drivenOptions.baseTaskId);
        drivenOptions.insert(QStringLiteral("baseTaskName"), task.drivenOptions.baseTaskName);
        drivenOptions.insert(QStringLiteral("targetElementId"), task.drivenOptions.targetElementId);
        drivenOptions.insert(QStringLiteral("targetElementIds"), intVectorToJson(task.drivenOptions.targetElementIds));
        drivenOptions.insert(QStringLiteral("drivenElementRanges"),
                             drivenElementRangesToJson(task.drivenOptions.drivenElementRanges));
        drivenOptions.insert(QStringLiteral("drivenInflationRanges"),
                             drivenInflationRangesToJson(task.drivenOptions.drivenInflationRanges));
        drivenOptions.insert(QStringLiteral("drivenJointRanges"),
                             drivenJointRangesToJson(task.drivenOptions.drivenJointRanges));
        drivenOptions.insert(QStringLiteral("drivenSupportRanges"),
                             drivenSupportRangesToJson(task.drivenOptions.drivenSupportRanges));
        drivenOptions.insert(QStringLiteral("returnToStart"), task.drivenOptions.returnToStart);
        if (!task.drivenOptions.dynamicDrive.isEmpty())
            drivenOptions.insert(QStringLiteral("dynamicDrive"), task.drivenOptions.dynamicDrive);
        if (!task.drivenOptions.contactOptions.isEmpty())
            drivenOptions.insert(QStringLiteral("contactOptions"), task.drivenOptions.contactOptions);
        drivenOptions.insert(QStringLiteral("activeLoadGroupIds"),
                             intVectorToJson(task.drivenOptions.activeLoadGroupIds));
        drivenOptions.insert(QStringLiteral("startLength"), task.drivenOptions.startLength);
        drivenOptions.insert(QStringLiteral("endLength"), task.drivenOptions.endLength);
        drivenOptions.insert(QStringLiteral("stepCount"), task.drivenOptions.stepCount);
        drivenOptions.insert(QStringLiteral("solverAlgorithm"), task.drivenOptions.solverAlgorithm);
        drivenOptions.insert(QStringLiteral("autoResidualTolerance"), task.drivenOptions.autoResidualTolerance);
        drivenOptions.insert(QStringLiteral("residualTolerance"), task.drivenOptions.residualTolerance);
        drivenOptions.insert(QStringLiteral("stepTolerance"), task.drivenOptions.stepTolerance);
        drivenOptions.insert(QStringLiteral("maxIterations"), task.drivenOptions.maxIterations);
        drivenOptions.insert(QStringLiteral("initialLambda"), task.drivenOptions.initialLambda);
        drivenOptions.insert(QStringLiteral("lambdaFactor"), task.drivenOptions.lambdaFactor);
        drivenOptions.insert(QStringLiteral("maxLambda"), task.drivenOptions.maxLambda);
        drivenOptions.insert(QStringLiteral("minLambda"), task.drivenOptions.minLambda);
        drivenOptions.insert(QStringLiteral("finiteDifferenceStep"), task.drivenOptions.finiteDifferenceStep);
        drivenOptions.insert(QStringLiteral("useCasadi"), task.drivenOptions.useCasadi);
        drivenOptions.insert(QStringLiteral("considerSelfWeight"), task.drivenOptions.considerSelfWeight);
        drivenOptions.insert(QStringLiteral("considerGroundContact"), task.drivenOptions.considerGroundContact);
        drivenOptions.insert(QStringLiteral("frictionMode"), task.drivenOptions.frictionMode);
        drivenOptions.insert(QStringLiteral("globalFrictionMu"), task.drivenOptions.globalFrictionMu);
        object.insert(QStringLiteral("drivenOptions"), drivenOptions);
    } else {
        object.insert(QStringLiteral("options"), serializeFormFindingOptions(task.options));
        if (task.typeKey == QStringLiteral("modal")) {
            QJsonObject modalOptions;
            modalOptions.insert(QStringLiteral("modeCount"), task.modalOptions.modeCount);
            modalOptions.insert(QStringLiteral("massModel"), task.modalOptions.massModel);
            modalOptions.insert(QStringLiteral("eigenSolver"), task.modalOptions.eigenSolver);
            modalOptions.insert(QStringLiteral("eigenvalueTolerance"), task.modalOptions.eigenvalueTolerance);
            modalOptions.insert(QStringLiteral("maxEigenIterations"), task.modalOptions.maxEigenIterations);
            object.insert(QStringLiteral("modalOptions"), modalOptions);
        }
        if (task.typeKey == QStringLiteral("globalstability")) {
            object.insert(QStringLiteral("globalStabilityOptions"),
                          serializeGlobalStabilityOptions(task.globalStabilityOptions));
        }
        if (task.typeKey == QStringLiteral("dynamic")) {
            const gt::analysis::DynamicAnalysisOptions& dyn = task.dynamicOptions;
            QJsonObject dynamicOptions;
            dynamicOptions.insert(QStringLiteral("analysisType"), dyn.analysisType);
            dynamicOptions.insert(QStringLiteral("totalTime"), dyn.totalTime);
            dynamicOptions.insert(QStringLiteral("timeStep"), dyn.timeStep);
            dynamicOptions.insert(QStringLiteral("autoContactTimeStep"), dyn.autoContactTimeStep);
            dynamicOptions.insert(QStringLiteral("contactStepsPerPeriod"), dyn.contactStepsPerPeriod);
            dynamicOptions.insert(QStringLiteral("maxAutomaticContactSubsteps"),
                                  dyn.maxAutomaticContactSubsteps);
            dynamicOptions.insert(QStringLiteral("considerCableFriction"), dyn.considerCableFriction);
            dynamicOptions.insert(QStringLiteral("cableFrictionMu"), dyn.cableFrictionMu);
            dynamicOptions.insert(QStringLiteral("cableFrictionSlipRelaxation"),
                                  dyn.cableFrictionSlipRelaxation);
            dynamicOptions.insert(QStringLiteral("baseStaticTaskId"), dyn.baseStaticTaskId);
            dynamicOptions.insert(QStringLiteral("integrator"),
                                  dyn.integrator == gt::analysis::DynamicIntegrator::HHTAlpha
                                      ? QStringLiteral("hht")
                                      : QStringLiteral("newmark"));
            dynamicOptions.insert(QStringLiteral("newmarkGamma"), dyn.newmarkGamma);
            dynamicOptions.insert(QStringLiteral("newmarkBeta"), dyn.newmarkBeta);
            dynamicOptions.insert(QStringLiteral("hhtAlpha"), dyn.hhtAlpha);
            dynamicOptions.insert(QStringLiteral("massModel"), dyn.massModel);
            dynamicOptions.insert(QStringLiteral("rayleighAlphaM"), dyn.rayleighAlphaM);
            dynamicOptions.insert(QStringLiteral("rayleighBetaK"), dyn.rayleighBetaK);
            dynamicOptions.insert(QStringLiteral("dampingRatio"), dyn.dampingRatio);
            dynamicOptions.insert(QStringLiteral("dampingModel"), dyn.dampingModel);
            dynamicOptions.insert(QStringLiteral("linearSolver"), dyn.linearSolver);
            dynamicOptions.insert(QStringLiteral("maxNewtonIterations"), dyn.maxNewtonIterations);
            dynamicOptions.insert(QStringLiteral("residualTolerance"), dyn.residualTolerance);
            dynamicOptions.insert(QStringLiteral("autoResidualTolerance"), dyn.autoResidualTolerance);
            dynamicOptions.insert(QStringLiteral("stepTolerance"), dyn.stepTolerance);
            dynamicOptions.insert(QStringLiteral("considerStaticLoads"), dyn.considerStaticLoads);
            dynamicOptions.insert(QStringLiteral("considerGroundContact"), dyn.considerGroundContact);
            dynamicOptions.insert(QStringLiteral("rigidBodyContact"), dyn.rigidBodyContact);
            dynamicOptions.insert(QStringLiteral("rigidNodeContact"), dyn.rigidNodeContact);
            dynamicOptions.insert(QStringLiteral("excludeJointContacts"), dyn.excludeJointContacts);
            dynamicOptions.insert(QStringLiteral("contactStiffness"), dyn.contactStiffness);
            dynamicOptions.insert(QStringLiteral("contactDampingRatio"), dyn.contactDampingRatio);
            dynamicOptions.insert(QStringLiteral("contactStickSlip"), dyn.contactStickSlip);
            dynamicOptions.insert(QStringLiteral("staticFrictionMu"), dyn.staticFrictionMu);
            dynamicOptions.insert(QStringLiteral("startFromCurrentState"), dyn.startFromCurrentState);
            dynamicOptions.insert(QStringLiteral("frictionMu"), dyn.frictionMu);
            dynamicOptions.insert(QStringLiteral("frictionRegularizationVelocity"),
                                  dyn.frictionRegularizationVelocity);
            dynamicOptions.insert(QStringLiteral("outputEveryNSteps"), dyn.outputEveryNSteps);
            QJsonArray groundMotions;
            for (const gt::analysis::DynamicGroundMotion& gm : dyn.groundMotions) {
                QJsonObject gmObj;
                gmObj.insert(QStringLiteral("name"), gm.name);
                gmObj.insert(QStringLiteral("direction"), gm.direction);
                gmObj.insert(QStringLiteral("scale"), gm.scale);
                QJsonArray accel;
                for (const std::array<double, 2>& p : gm.accelTable) {
                    accel.append(p[0]);
                    accel.append(p[1]);
                }
                gmObj.insert(QStringLiteral("accel"), accel);
                groundMotions.append(gmObj);
            }
            dynamicOptions.insert(QStringLiteral("groundMotions"), groundMotions);

            QJsonArray velocityImpacts;
            for (const gt::analysis::DynamicVelocityImpact& impact : dyn.velocityImpacts) {
                QJsonObject impactObject;
                QString targetKind = QStringLiteral("node");
                if (impact.targetKind == gt::analysis::DynamicVelocityTargetKind::Element) {
                    targetKind = QStringLiteral("element");
                } else if (impact.targetKind
                           == gt::analysis::DynamicVelocityTargetKind::BeamElement) {
                    targetKind = QStringLiteral("beam_element");
                }
                impactObject.insert(QStringLiteral("targetKind"), targetKind);
                impactObject.insert(QStringLiteral("targetId"), impact.targetId);
                impactObject.insert(QStringLiteral("applicationTime"), impact.applicationTime);
                impactObject.insert(QStringLiteral("direction"),
                                    QJsonArray{impact.direction[0],
                                               impact.direction[1],
                                               impact.direction[2]});
                impactObject.insert(QStringLiteral("speed"), impact.speed);
                velocityImpacts.append(impactObject);
            }
            dynamicOptions.insert(QStringLiteral("velocityImpacts"), velocityImpacts);

            const gt::analysis::DynamicInitialCondition& initial = dyn.initialCondition;
            QJsonObject initialCondition;
            initialCondition.insert(
                QStringLiteral("nodalVelocities"),
                dynamicNodalInitialValuesToJson(initial.nodalVelocities));
            initialCondition.insert(
                QStringLiteral("nodalDisplacements"),
                dynamicNodalInitialValuesToJson(initial.nodalDisplacements));
            initialCondition.insert(QStringLiteral("rawVelocity"),
                                    denseVectorToJson(initial.rawVelocity));
            initialCondition.insert(QStringLiteral("rawDisplacement"),
                                    denseVectorToJson(initial.rawDisplacement));
            dynamicOptions.insert(QStringLiteral("initialCondition"), initialCondition);

            QJsonArray cableRuptures;
            for (const gt::analysis::CableRuptureEvent& ev : dyn.cableRuptures) {
                QJsonObject evObj;
                evObj.insert(QStringLiteral("elementId"), ev.elementId);
                evObj.insert(QStringLiteral("ruptureTime"), ev.ruptureTime);
                cableRuptures.append(evObj);
            }
            dynamicOptions.insert(QStringLiteral("cableRuptures"), cableRuptures);
            dynamicOptions.insert(QStringLiteral("autoRuptureByStress"), dyn.autoRuptureByStress);
            dynamicOptions.insert(QStringLiteral("ruptureStressThreshold"), dyn.ruptureStressThreshold);
            dynamicOptions["useJointMotors"] = dyn.useJointMotors;
            if (!dyn.robotDynamics.isEmpty())
                dynamicOptions.insert(QStringLiteral("robotDynamics"), dyn.robotDynamics);
            QJsonArray cableDrives;
            for (const gt::analysis::DrivenCableSchedule& drive : dyn.cableDrives) {
                QJsonObject driveObj;
                driveObj.insert(QStringLiteral("elementId"), drive.elementId);
                driveObj.insert(QStringLiteral("startTime"), drive.startTime);
                driveObj.insert(QStringLiteral("duration"), drive.duration);
                driveObj.insert(QStringLiteral("deltaLength"), drive.deltaLength);
                QJsonArray deltaTable;
                for (const std::array<double, 2>& p : drive.timeDeltaTable) {
                    deltaTable.append(p[0]);
                    deltaTable.append(p[1]);
                }
                driveObj.insert(QStringLiteral("timeDeltaTable"), deltaTable);
                cableDrives.append(driveObj);
            }
            dynamicOptions.insert(QStringLiteral("cableDrives"), cableDrives);
            // 冲击荷载工况：主要存工况引用（sourceLoadGroupIds）+ 时间函数；nodalForces 运行期
            // 由模型解析，不持久化。仍写出已解析的 nodalForces 以兼容程序化生成的工况。
            QJsonArray loadCases;
            for (const gt::analysis::DynamicLoadCase& lc : dyn.loadCases) {
                QJsonObject lcObj;
                lcObj.insert(QStringLiteral("name"), lc.name);
                lcObj.insert(QStringLiteral("timeFunction"), static_cast<int>(lc.timeFunction));
                lcObj.insert(QStringLiteral("amplitude"), lc.amplitude);
                lcObj.insert(QStringLiteral("startTime"), lc.startTime);
                lcObj.insert(QStringLiteral("duration"), lc.duration);
                QJsonArray sourceGroups;
                for (int groupId : lc.sourceLoadGroupIds) {
                    sourceGroups.append(groupId);
                }
                lcObj.insert(QStringLiteral("sourceLoadGroupIds"), sourceGroups);
                QJsonArray nodalForces;
                for (const std::array<double, 4>& f : lc.nodalForces) {
                    nodalForces.append(f[0]);
                    nodalForces.append(f[1]);
                    nodalForces.append(f[2]);
                    nodalForces.append(f[3]);
                }
                lcObj.insert(QStringLiteral("nodalForces"), nodalForces);
                loadCases.append(lcObj);
            }
            dynamicOptions.insert(QStringLiteral("loadCases"), loadCases);
            object.insert(QStringLiteral("dynamicOptions"), dynamicOptions);
        }
        QJsonObject staticOptions;
        staticOptions.insert(QStringLiteral("loadSteppingEnabled"), task.staticResult.loadSteppingEnabled);
        staticOptions.insert(QStringLiteral("stepCount"), task.staticResult.stepCount);
        staticOptions.insert(QStringLiteral("steppedLoadGroupId"), task.staticResult.steppedLoadGroupId);
        staticOptions.insert(QStringLiteral("steppedLoadGroupIds"),
                             intVectorToJson(task.staticResult.steppedLoadGroupIds));
        staticOptions.insert(QStringLiteral("frictionMode"), task.staticResult.frictionMode);
        staticOptions.insert(QStringLiteral("globalFrictionMu"), task.staticResult.globalFrictionMu);
        staticOptions.insert(QStringLiteral("autoFrictionSubsteppingEnabled"),
                             task.staticResult.autoFrictionSubsteppingEnabled);
        staticOptions.insert(QStringLiteral("inheritFrictionStateAcrossLoadSteps"),
                             task.staticResult.inheritFrictionStateAcrossLoadSteps);
        QJsonObject responseCurveConfig;
        responseCurveConfig.insert(QStringLiteral("responseType"),
                                   task.staticResult.responseCurveConfig.responseType);
        responseCurveConfig.insert(QStringLiteral("targetId"),
                                   task.staticResult.responseCurveConfig.targetId);
        responseCurveConfig.insert(QStringLiteral("component"),
                                   task.staticResult.responseCurveConfig.component);
        staticOptions.insert(QStringLiteral("responseCurveConfig"), responseCurveConfig);
        object.insert(QStringLiteral("staticOptions"), staticOptions);
    }
    object.insert(QStringLiteral("runtimeStatus"), task.runtimeStatus);
    object.insert(QStringLiteral("runtimeMessage"), task.runtimeMessage);
    object.insert(QStringLiteral("hasResult"), task.hasResult);
    if (task.hasResult) {
        if (task.typeKey == QStringLiteral("dynamic")) {
            QJsonObject dynamicResult;
            const auto& history = task.dynamicResult;
            if (history.totalSteps > 0) {
                dynamicResult.insert("totalSteps", history.totalSteps);
                dynamicResult.insert("completedSteps", history.completedSteps);
                dynamicResult.insert("completed", history.completed);
                dynamicResult.insert("integratorUsed", history.integratorUsed);
                QJsonArray notes;
                for (const auto& note : history.warnings) notes.append(note);
                dynamicResult.insert("warnings", notes);
                QJsonArray ruptures;
                for (const auto& event : history.triggeredRuptures) {
                    ruptures.append(QJsonObject{{"elementId", event.elementId}, {"ruptureTime", event.ruptureTime}});
                }
                dynamicResult.insert("triggeredRuptures", ruptures);
            }
            dynamicResult.insert(QStringLiteral("requestedTimeStep"),
                                 task.dynamicResult.requestedTimeStep);
            dynamicResult.insert(QStringLiteral("timeStepUsed"),
                                 task.dynamicResult.timeStepUsed);
            dynamicResult.insert(QStringLiteral("recommendedContactTimeStep"),
                                 task.dynamicResult.recommendedContactTimeStep);
            dynamicResult.insert(QStringLiteral("contactSubsteps"),
                                 task.dynamicResult.contactSubsteps);
            dynamicResult.insert(QStringLiteral("frictionForceRecoveryVersion"),
                                 kDynamicFrictionForceRecoveryVersion);
            QJsonArray histories;
            for (const auto& history : task.dynamicResult.motorHistory) {
                QJsonArray rows;
                for (const auto& p : history.samples)
                    rows.append(QJsonArray{p[0], p[1], p[2], p[3], p[4], p[5], p[6]});
                histories.append(QJsonObject{{"joint", history.jointId},
                                             {"name", history.name},
                                             {"axis", history.axis},
                                             {"mode", history.mode},
                                             {"effortLimit", history.effortLimit},
                                             {"speedLimit", history.speedLimit},
                                             {"powerLimit", history.powerLimit},
                                             {"samples", rows}});
            }
            if (!histories.isEmpty())
                dynamicResult["motorHistory"] = histories;
            object.insert(QStringLiteral("dynamicResult"), dynamicResult);
        }
        if (task.typeKey == QStringLiteral("drivensimulation")) {
            object.insert(QStringLiteral("resultStorage"), QStringLiteral("baseline_delta_v1"));
            object.insert(QStringLiteral("result"), serializeSlimFormFindingResult(task.result));
            QJsonObject drivenResult;
            drivenResult.insert(QStringLiteral("driverMode"), task.drivenResult.driverMode);
            drivenResult.insert(QStringLiteral("airDriveMode"), task.drivenResult.airDriveMode);
            drivenResult.insert(QStringLiteral("baseTaskSourceKey"), task.drivenResult.baseTaskSourceKey);
            drivenResult.insert(QStringLiteral("baseTaskId"), task.drivenResult.baseTaskId);
            drivenResult.insert(QStringLiteral("baseTaskName"), task.drivenResult.baseTaskName);
            drivenResult.insert(QStringLiteral("targetElementId"), task.drivenResult.targetElementId);
            drivenResult.insert(QStringLiteral("targetElementRow"), task.drivenResult.targetElementRow);
            drivenResult.insert(QStringLiteral("targetElementIds"), intVectorToJson(task.drivenResult.targetElementIds));
            drivenResult.insert(QStringLiteral("targetElementRows"), intVectorToJson(task.drivenResult.targetElementRows));
            drivenResult.insert(QStringLiteral("drivenElementRanges"),
                                drivenElementRangesToJson(task.drivenResult.drivenElementRanges));
            drivenResult.insert(QStringLiteral("drivenInflationRanges"),
                                drivenInflationRangesToJson(task.drivenResult.drivenInflationRanges));
            drivenResult.insert(QStringLiteral("drivenJointRanges"),
                                drivenJointRangesToJson(task.drivenResult.drivenJointRanges));
            drivenResult.insert(QStringLiteral("drivenSupportRanges"),
                                drivenSupportRangesToJson(task.drivenResult.drivenSupportRanges));
            drivenResult.insert(QStringLiteral("targetInflationLoadIds"),
                                intVectorToJson(task.drivenResult.targetInflationLoadIds));
            drivenResult.insert(QStringLiteral("completedStepCount"), task.drivenResult.completedStepCount);
            drivenResult.insert(QStringLiteral("stepCount"), task.drivenResult.stepCount);
            drivenResult.insert(QStringLiteral("stoppedByUser"), task.drivenResult.stoppedByUser);
            drivenResult.insert(QStringLiteral("responseXAxisLabel"), task.drivenResult.responseXAxisLabel);
            drivenResult.insert(QStringLiteral("lengthValues"), doubleVectorToJson(task.drivenResult.lengthValues));
            drivenResult.insert(QStringLiteral("targetLengthValues"), doubleVectorToJson(task.drivenResult.targetLengthValues));
            drivenResult.insert(QStringLiteral("deltaValues"), doubleVectorToJson(task.drivenResult.deltaValues));
            drivenResult.insert(QStringLiteral("stepResiduals"), doubleVectorToJson(task.drivenResult.stepResiduals));
            QJsonObject responseCurveConfig;
            responseCurveConfig.insert(QStringLiteral("responseType"), task.drivenResult.responseCurveConfig.responseType);
            responseCurveConfig.insert(QStringLiteral("targetId"), task.drivenResult.responseCurveConfig.targetId);
            responseCurveConfig.insert(QStringLiteral("component"), task.drivenResult.responseCurveConfig.component);
            drivenResult.insert(QStringLiteral("responseCurveConfig"), responseCurveConfig);
            QJsonArray stepsArray;
            for (const auto& step : task.drivenResult.steps) {
                if (!step.success && step.exitFlag <= 0) {
                    continue;
                }
                QJsonObject stepObject;
                stepObject.insert(QStringLiteral("index"), step.index);
                if (std::isfinite(step.time) && step.time >= 0.) {
                    stepObject.insert(QStringLiteral("time"), step.time);
                    stepObject.insert(QStringLiteral("kineticEnergy"), step.kineticEnergy);
                }
                stepObject.insert(QStringLiteral("targetLength"), step.targetLength);
                stepObject.insert(QStringLiteral("targetDelta"), step.targetDelta);
                stepObject.insert(QStringLiteral("targetLengths"), doubleVectorToJson(step.targetLengths));
                stepObject.insert(QStringLiteral("targetDeltas"), doubleVectorToJson(step.targetDeltas));
                stepObject.insert(QStringLiteral("targetInflationLoadIds"),
                                  intVectorToJson(step.targetInflationLoadIds));
                stepObject.insert(QStringLiteral("success"), step.success);
                stepObject.insert(QStringLiteral("message"), step.message);
                stepObject.insert(QStringLiteral("residualNorm"), step.residualNorm);
                stepObject.insert(QStringLiteral("exitFlag"), step.exitFlag);
                stepObject.insert(QStringLiteral("compactFrame"),
                                  serializeCompactDrivenStepFrame(step, task.drivenResult));
                if (!step.frictionContacts.empty()) {
                    stepObject.insert(QStringLiteral("frictionContacts"),
                                      drivenFrictionContactsToJson(step.frictionContacts));
                }
                stepsArray.append(stepObject);
            }
            drivenResult.insert(QStringLiteral("steps"), stepsArray);
            object.insert(QStringLiteral("drivenResult"), drivenResult);
        } else if (task.typeKey == QStringLiteral("modal")) {
            object.insert(QStringLiteral("resultStorage"), QStringLiteral("baseline_delta_v1"));
            object.insert(QStringLiteral("result"), serializeSlimFormFindingResult(task.result));
            QJsonObject modalResult;
            modalResult.insert(QStringLiteral("massModelUsed"), task.modalResult.massModelUsed);
            modalResult.insert(QStringLiteral("eigenSolverUsed"), task.modalResult.eigenSolverUsed);
            modalResult.insert(QStringLiteral("converged"), task.modalResult.converged);
            modalResult.insert(QStringLiteral("modeCount"), task.modalResult.modeCount);
            modalResult.insert(QStringLiteral("dofNumber"), task.modalResult.dofNumber);
            modalResult.insert(QStringLiteral("constraintNumber"), task.modalResult.constraintNumber);
            modalResult.insert(QStringLiteral("unknownNumber"), task.modalResult.unknownNumber);
            modalResult.insert(QStringLiteral("omegaSquared"), denseVectorToJson(task.modalResult.omegaSquared));
            modalResult.insert(QStringLiteral("omegaRadPerSec"), denseVectorToJson(task.modalResult.omegaRadPerSec));
            modalResult.insert(QStringLiteral("frequencyHz"), denseVectorToJson(task.modalResult.frequencyHz));
            modalResult.insert(QStringLiteral("periodSec"), denseVectorToJson(task.modalResult.periodSec));
            modalResult.insert(QStringLiteral("modalResidualNorms"), denseVectorToJson(task.modalResult.modalResidualNorms));
            modalResult.insert(QStringLiteral("modeVectors"), denseMatrixToJson(task.modalResult.modeVectors));
            QJsonArray warnings;
            for (const QString& warning : task.modalResult.warnings) {
                warnings.append(warning);
            }
            modalResult.insert(QStringLiteral("warnings"), warnings);
            QJsonArray deformedTables;
            for (const auto& table : task.modalResult.deformedNodeTables) {
                deformedTables.append(denseMatrixToJson(table));
            }
            modalResult.insert(QStringLiteral("deformedNodeTables"), deformedTables);
            object.insert(QStringLiteral("modalResult"), modalResult);
        } else if (task.typeKey == QStringLiteral("globalstability")) {
            object.insert(QStringLiteral("resultStorage"), QStringLiteral("baseline_delta_v1"));
            object.insert(QStringLiteral("result"), serializeSlimFormFindingResult(task.result));
            object.insert(QStringLiteral("globalStabilityResult"),
                          serializeGlobalStabilityResult(task.globalStabilityResult));
        } else {
            object.insert(QStringLiteral("resultStorage"), QStringLiteral("baseline_delta_v1"));
            object.insert(QStringLiteral("result"), serializeSlimFormFindingResult(task.result));
            QJsonObject staticResult;
            // 动力参考几何是加载后的静力平衡态，摩擦模型还可能已拆索，不能用建模几何替代。
            if (task.typeKey == "dynamic" && !task.staticResult.referenceModel.generalizedNodes().empty()) {
                staticResult.insert("referenceModel", serializeGuiModelObject(task.staticResult.referenceModel));
            }
            staticResult.insert(QStringLiteral("loadSteppingEnabled"), task.staticResult.loadSteppingEnabled);
            staticResult.insert(QStringLiteral("stepCount"), task.staticResult.stepCount);
            staticResult.insert(QStringLiteral("completedStepCount"), task.staticResult.completedStepCount);
            staticResult.insert(QStringLiteral("steppedLoadGroupId"), task.staticResult.steppedLoadGroupId);
            staticResult.insert(QStringLiteral("steppedLoadGroupIds"),
                                intVectorToJson(task.staticResult.steppedLoadGroupIds));
            staticResult.insert(QStringLiteral("frictionMode"), task.staticResult.frictionMode);
            staticResult.insert(QStringLiteral("globalFrictionMu"), task.staticResult.globalFrictionMu);
            staticResult.insert(QStringLiteral("autoFrictionSubsteppingEnabled"),
                                task.staticResult.autoFrictionSubsteppingEnabled);
            staticResult.insert(QStringLiteral("inheritFrictionStateAcrossLoadSteps"),
                                task.staticResult.inheritFrictionStateAcrossLoadSteps);
            staticResult.insert(QStringLiteral("loadFactors"), doubleVectorToJson(task.staticResult.loadFactors));
            staticResult.insert(QStringLiteral("responseXAxisLabel"), task.staticResult.responseXAxisLabel);
            staticResult.insert(QStringLiteral("responseXAxisValues"),
                                doubleVectorToJson(task.staticResult.responseXAxisValues));
            staticResult.insert(QStringLiteral("baseResult"),
                                serializeSlimFormFindingResult(task.staticResult.baseResult));
            staticResult.insert(QStringLiteral("finalStepIndex"), task.staticResult.finalStep.index);
            QJsonObject responseCurveConfig;
            responseCurveConfig.insert(QStringLiteral("responseType"),
                                       task.staticResult.responseCurveConfig.responseType);
            responseCurveConfig.insert(QStringLiteral("targetId"),
                                       task.staticResult.responseCurveConfig.targetId);
            responseCurveConfig.insert(QStringLiteral("component"),
                                       task.staticResult.responseCurveConfig.component);
            staticResult.insert(QStringLiteral("responseCurveConfig"), responseCurveConfig);
            QJsonArray stepsArray;
            for (const auto& step : task.staticResult.steps) {
                QJsonObject stepObject;
                stepObject.insert(QStringLiteral("index"), step.index);
                stepObject.insert(QStringLiteral("loadFactor"), step.loadFactor);
                stepObject.insert(QStringLiteral("success"), step.success);
                stepObject.insert(QStringLiteral("message"), step.message);
                stepObject.insert(QStringLiteral("residualNorm"), step.residualNorm);
                stepObject.insert(QStringLiteral("exitFlag"), step.exitFlag);
                stepObject.insert(QStringLiteral("compactFrame"),
                                  serializeCompactStepResult(step.formFindingResult,
                                                             !step.previewModel.generalizedNodes().empty()
                                                                 ? step.previewModel
                                                                 : task.staticResult.referenceModel,
                                                             step.residualNorm,
                                                             step.exitFlag));
                stepsArray.append(stepObject);
            }
            const QJsonObject sharedFrameTables = extractSharedFrameTables(stepsArray);
            if (!sharedFrameTables.isEmpty()) {
                staticResult.insert(QStringLiteral("sharedFrameTables"), sharedFrameTables);
            }
            staticResult.insert(QStringLiteral("steps"), stepsArray);
            QJsonArray frictionStepsArray;
            for (const auto& step : task.staticResult.frictionSteps) {
                QJsonObject stepObject;
                stepObject.insert(QStringLiteral("parentStepIndex"), step.parentStepIndex);
                stepObject.insert(QStringLiteral("acceptedSubstepIndex"), step.acceptedSubstepIndex);
                stepObject.insert(QStringLiteral("autoSubdivided"), step.autoSubdivided);
                stepObject.insert(QStringLiteral("stepStartFactor"), step.stepStartFactor);
                stepObject.insert(QStringLiteral("stepEndFactor"), step.stepEndFactor);
                QJsonArray contactsArray;
                for (const auto& contact : step.contacts) {
                    QJsonObject contactObject;
                    contactObject.insert(QStringLiteral("elementId"), contact.elementId);
                    contactObject.insert(QStringLiteral("subnodeId"), contact.subnodeId);
                    contactObject.insert(QStringLiteral("contactIndex"), contact.contactIndex);
                    contactObject.insert(QStringLiteral("leftSegmentElementId"),
                                         contact.leftSegmentElementId);
                    contactObject.insert(QStringLiteral("rightSegmentElementId"),
                                         contact.rightSegmentElementId);
                    contactObject.insert(QStringLiteral("wrapAngle"), contact.wrapAngle);
                    contactObject.insert(QStringLiteral("state"), contact.state);
                    contactObject.insert(QStringLiteral("slip"), contact.slip);
                    contactObject.insert(QStringLiteral("leftForce"), contact.leftForce);
                    contactObject.insert(QStringLiteral("rightForce"), contact.rightForce);
                    contactObject.insert(QStringLiteral("logForceRatio"), contact.logForceRatio);
                    contactObject.insert(QStringLiteral("utilization"), contact.utilization);
                    if (std::isfinite(contact.dissipatedEnergy))
                        contactObject.insert(QStringLiteral("dissipatedEnergy"), contact.dissipatedEnergy);
                    contactsArray.append(contactObject);
                }
                stepObject.insert(QStringLiteral("contacts"), contactsArray);
                frictionStepsArray.append(stepObject);
            }
            staticResult.insert(QStringLiteral("frictionSteps"), frictionStepsArray);
            object.insert(QStringLiteral("staticResult"), staticResult);
        }
    }
    return object;
}

gt::analysis::AnalysisTask deserializeAnalysisTask(const QJsonObject& object,
                                                   const gt::model::GuiModel* analysisBaselineModel, QString& readError) {
      const auto readModel = [&readError](const QJsonObject& data, gt::model::GuiModel& model) {
          if (readError.isEmpty() && !deserializeGuiModelObject(data, model, &readError) && readError.isEmpty())
              readError = QStringLiteral("无法读取分析结果中的模型。");
      };
      gt::analysis::AnalysisTask task;
    int dynamicFrictionForceRecoveryVersion = 0;
    analysisBaselineModel = nonEmptyModel(analysisBaselineModel);
    task.id = object.value(QStringLiteral("id")).toInt();
    task.typeKey = object.value(QStringLiteral("typeKey")).toString(task.typeKey);
    task.name = object.value(QStringLiteral("name")).toString(task.name);
    if (task.typeKey == QStringLiteral("drivensimulation")) {
        task.drivenOptions = gt::analysis::defaultDrivenSimulationOptions();
        const QJsonObject drivenOptions = object.value(QStringLiteral("drivenOptions")).toObject();
        task.drivenOptions.driverMode =
            drivenOptions.value(QStringLiteral("driverMode")).toString(task.drivenOptions.driverMode);
        task.drivenOptions.airDriveMode =
            drivenOptions.value(QStringLiteral("airDriveMode")).toString(task.drivenOptions.airDriveMode);
        task.drivenOptions.baseTaskSourceKey =
            drivenOptions.value(QStringLiteral("baseTaskSourceKey")).toString(task.drivenOptions.baseTaskSourceKey);
        task.drivenOptions.baseTaskId =
            drivenOptions.value(QStringLiteral("baseTaskId")).toInt(task.drivenOptions.baseTaskId);
        task.drivenOptions.baseTaskName =
            drivenOptions.value(QStringLiteral("baseTaskName")).toString(task.drivenOptions.baseTaskName);
        task.drivenOptions.targetElementId =
            drivenOptions.value(QStringLiteral("targetElementId")).toInt(task.drivenOptions.targetElementId);
        task.drivenOptions.targetElementIds =
            intVectorFromJson(drivenOptions.value(QStringLiteral("targetElementIds")));
        task.drivenOptions.drivenElementRanges =
            drivenElementRangesFromJson(drivenOptions.value(QStringLiteral("drivenElementRanges")));
        task.drivenOptions.drivenInflationRanges =
            drivenInflationRangesFromJson(drivenOptions.value(QStringLiteral("drivenInflationRanges")));
        task.drivenOptions.drivenJointRanges =
            drivenJointRangesFromJson(drivenOptions.value(QStringLiteral("drivenJointRanges")));
        task.drivenOptions.drivenSupportRanges =
            drivenSupportRangesFromJson(drivenOptions.value(QStringLiteral("drivenSupportRanges")));
        task.drivenOptions.returnToStart = drivenOptions.value(QStringLiteral("returnToStart")).toBool();
        task.drivenOptions.dynamicDrive = drivenOptions.value(QStringLiteral("dynamicDrive")).toObject();
        task.drivenOptions.contactOptions = drivenOptions.value(QStringLiteral("contactOptions")).toObject();
        task.drivenOptions.activeLoadGroupIds =
            intVectorFromJson(drivenOptions.value(QStringLiteral("activeLoadGroupIds")));
        if (task.drivenOptions.targetElementIds.empty() && task.drivenOptions.targetElementId > 0) {
            task.drivenOptions.targetElementIds.push_back(task.drivenOptions.targetElementId);
        }
        if (task.drivenOptions.drivenElementRanges.empty()
            && !(drivenOptions.contains(QStringLiteral("startLength"))
                 && drivenOptions.contains(QStringLiteral("endLength")))) {
            for (int elementId : task.drivenOptions.targetElementIds) {
                gt::analysis::DrivenElementDriveRange range;
                range.elementId = elementId;
                task.drivenOptions.drivenElementRanges.push_back(range);
            }
        }
        if (!task.drivenOptions.targetElementIds.empty()) {
            task.drivenOptions.targetElementId = task.drivenOptions.targetElementIds.front();
        }
        task.drivenOptions.startLength =
            drivenOptions.value(QStringLiteral("startLength")).toDouble(task.drivenOptions.startLength);
        task.drivenOptions.endLength =
            drivenOptions.value(QStringLiteral("endLength")).toDouble(task.drivenOptions.endLength);
        task.drivenOptions.stepCount =
            drivenOptions.value(QStringLiteral("stepCount")).toInt(task.drivenOptions.stepCount);
        task.drivenOptions.solverAlgorithm = gt::analysis::normalizedFormFindingAlgorithm(
            drivenOptions.value(QStringLiteral("solverAlgorithm"))
                .toString(task.drivenOptions.solverAlgorithm));
        task.drivenOptions.autoResidualTolerance =
            drivenOptions.value(QStringLiteral("autoResidualTolerance"))
                .toBool(task.drivenOptions.autoResidualTolerance);
        task.drivenOptions.residualTolerance =
            drivenOptions.value(QStringLiteral("residualTolerance"))
                .toDouble(task.drivenOptions.residualTolerance);
        task.drivenOptions.stepTolerance =
            drivenOptions.value(QStringLiteral("stepTolerance"))
                .toDouble(task.drivenOptions.stepTolerance);
        task.drivenOptions.maxIterations =
            drivenOptions.value(QStringLiteral("maxIterations")).toInt(task.drivenOptions.maxIterations);
        task.drivenOptions.initialLambda =
            drivenOptions.value(QStringLiteral("initialLambda")).toDouble(task.drivenOptions.initialLambda);
        task.drivenOptions.lambdaFactor =
            drivenOptions.value(QStringLiteral("lambdaFactor")).toDouble(task.drivenOptions.lambdaFactor);
        task.drivenOptions.maxLambda =
            drivenOptions.value(QStringLiteral("maxLambda")).toDouble(task.drivenOptions.maxLambda);
        task.drivenOptions.minLambda = gt::analysis::normalizedLmMinLambda(
            drivenOptions.value(QStringLiteral("minLambda")).toDouble(task.drivenOptions.minLambda));
        task.drivenOptions.finiteDifferenceStep =
            drivenOptions.value(QStringLiteral("finiteDifferenceStep"))
                .toDouble(task.drivenOptions.finiteDifferenceStep);
        task.drivenOptions.useCasadi =
            drivenOptions.value(QStringLiteral("useCasadi")).toBool(task.drivenOptions.useCasadi);
        task.drivenOptions.considerSelfWeight =
            drivenOptions.value(QStringLiteral("considerSelfWeight")).toBool(task.drivenOptions.considerSelfWeight);
        task.drivenOptions.considerGroundContact =
            drivenOptions.value(QStringLiteral("considerGroundContact")).toBool(task.drivenOptions.considerGroundContact);
        task.drivenOptions.frictionMode =
            gt::analysis::normalizedStaticFrictionMode(
                drivenOptions.value(QStringLiteral("frictionMode")).toString(task.drivenOptions.frictionMode));
        task.drivenOptions.globalFrictionMu =
            drivenOptions.value(QStringLiteral("globalFrictionMu")).toDouble(task.drivenOptions.globalFrictionMu);
    } else {
        task.options = deserializeFormFindingOptions(object.value(QStringLiteral("options")).toObject());
        if (task.typeKey == QStringLiteral("modal")) {
            const QJsonObject modalOptions = object.value(QStringLiteral("modalOptions")).toObject();
            task.modalOptions.modeCount =
                modalOptions.value(QStringLiteral("modeCount")).toInt(task.modalOptions.modeCount);
            task.modalOptions.massModel =
                modalOptions.value(QStringLiteral("massModel")).toString(task.modalOptions.massModel);
            task.modalOptions.eigenSolver =
                modalOptions.value(QStringLiteral("eigenSolver")).toString(task.modalOptions.eigenSolver);
            task.modalOptions.eigenvalueTolerance =
                modalOptions.value(QStringLiteral("eigenvalueTolerance")).toDouble(task.modalOptions.eigenvalueTolerance);
            task.modalOptions.maxEigenIterations =
                modalOptions.value(QStringLiteral("maxEigenIterations")).toInt(task.modalOptions.maxEigenIterations);
        }
        if (task.typeKey == QStringLiteral("globalstability")) {
            task.globalStabilityOptions = deserializeGlobalStabilityOptions(
                object.value(QStringLiteral("globalStabilityOptions")).toObject());
        }
        if (task.typeKey == QStringLiteral("dynamic")) {
            // 以地震友好默认起步，再用 JSON 覆盖（旧工程缺失字段时不会落到不稳定的裸默认值）。
            task.dynamicOptions = gt::analysis::defaultDynamicAnalysisOptions();
            const QJsonObject dyn = object.value(QStringLiteral("dynamicOptions")).toObject();
            gt::analysis::DynamicAnalysisOptions& d = task.dynamicOptions;
            d.analysisType = dyn.value(QStringLiteral("analysisType")).toString(d.analysisType);
            d.totalTime = dyn.value(QStringLiteral("totalTime")).toDouble(d.totalTime);
            d.timeStep = dyn.value(QStringLiteral("timeStep")).toDouble(d.timeStep);
            d.autoContactTimeStep =
                dyn.value(QStringLiteral("autoContactTimeStep")).toBool(d.autoContactTimeStep);
            d.considerCableFriction =
                dyn.value(QStringLiteral("considerCableFriction")).toBool(d.considerCableFriction);
            d.cableFrictionMu =
                dyn.value(QStringLiteral("cableFrictionMu")).toDouble(d.cableFrictionMu);
            d.cableFrictionSlipRelaxation =
                dyn.value(QStringLiteral("cableFrictionSlipRelaxation"))
                    .toDouble(d.cableFrictionSlipRelaxation);
            d.baseStaticTaskId =
                dyn.value(QStringLiteral("baseStaticTaskId")).toInt(d.baseStaticTaskId);
            d.contactStepsPerPeriod =
                dyn.value(QStringLiteral("contactStepsPerPeriod")).toInt(d.contactStepsPerPeriod);
            d.maxAutomaticContactSubsteps =
                dyn.value(QStringLiteral("maxAutomaticContactSubsteps"))
                    .toInt(d.maxAutomaticContactSubsteps);
            d.integrator = dyn.value(QStringLiteral("integrator")).toString(QStringLiteral("newmark"))
                                   == QStringLiteral("hht")
                               ? gt::analysis::DynamicIntegrator::HHTAlpha
                               : gt::analysis::DynamicIntegrator::Newmark;
            d.newmarkGamma = dyn.value(QStringLiteral("newmarkGamma")).toDouble(d.newmarkGamma);
            d.newmarkBeta = dyn.value(QStringLiteral("newmarkBeta")).toDouble(d.newmarkBeta);
            d.hhtAlpha = dyn.value(QStringLiteral("hhtAlpha")).toDouble(d.hhtAlpha);
            d.massModel = dyn.value(QStringLiteral("massModel")).toString(d.massModel);
            d.rayleighAlphaM = dyn.value(QStringLiteral("rayleighAlphaM")).toDouble(d.rayleighAlphaM);
            d.rayleighBetaK = dyn.value(QStringLiteral("rayleighBetaK")).toDouble(d.rayleighBetaK);
            d.dampingRatio = dyn.value(QStringLiteral("dampingRatio")).toDouble(d.dampingRatio);
            d.dampingModel = dyn.value(QStringLiteral("dampingModel")).toString(d.dampingModel);
            d.linearSolver = dyn.value(QStringLiteral("linearSolver")).toString(d.linearSolver);
            d.maxNewtonIterations =
                dyn.value(QStringLiteral("maxNewtonIterations")).toInt(d.maxNewtonIterations);
            d.residualTolerance =
                dyn.value(QStringLiteral("residualTolerance")).toDouble(d.residualTolerance);
            d.autoResidualTolerance =
                dyn.value(QStringLiteral("autoResidualTolerance")).toBool(d.autoResidualTolerance);
            d.stepTolerance = dyn.value(QStringLiteral("stepTolerance")).toDouble(d.stepTolerance);
            d.considerStaticLoads =
                dyn.value(QStringLiteral("considerStaticLoads")).toBool(d.considerStaticLoads);
            d.considerGroundContact = dyn.value(QStringLiteral("considerGroundContact"))
                                          .toBool(d.considerGroundContact);
            d.rigidBodyContact = dyn.value(QStringLiteral("rigidBodyContact")).toBool(d.rigidBodyContact);
            d.rigidNodeContact = dyn.value(QStringLiteral("rigidNodeContact")).toBool(d.rigidNodeContact);
            d.excludeJointContacts = dyn.value(QStringLiteral("excludeJointContacts")).toBool(d.excludeJointContacts);
            d.contactStiffness = dyn.value(QStringLiteral("contactStiffness")).toDouble(d.contactStiffness);
            d.contactDampingRatio = dyn.value(QStringLiteral("contactDampingRatio")).toDouble(d.contactDampingRatio);
            d.contactStickSlip = dyn.value(QStringLiteral("contactStickSlip")).toBool(d.contactStickSlip);
            d.staticFrictionMu = dyn.value(QStringLiteral("staticFrictionMu")).toDouble(d.staticFrictionMu);
            task.options.includeRigidContact = d.rigidBodyContact;
            d.startFromCurrentState = dyn.value(QStringLiteral("startFromCurrentState"))
                                          .toBool(d.startFromCurrentState);
            d.frictionMu = dyn.value(QStringLiteral("frictionMu")).toDouble(d.frictionMu);
            d.frictionRegularizationVelocity =
                dyn.value(QStringLiteral("frictionRegularizationVelocity"))
                    .toDouble(d.frictionRegularizationVelocity);
            // Projects created before this field was persisted used the historical solver default
            // of one frame per step. Keep that behavior when loading old files; the 100 Hz-derived
            // default is intentionally limited to newly created interactive tasks.
            d.outputEveryNSteps = dyn.contains(QStringLiteral("outputEveryNSteps"))
                                      ? std::max(1,
                                                 dyn.value(QStringLiteral("outputEveryNSteps"))
                                                     .toInt(1))
                                      : 1;
            d.groundMotions.clear();
            for (const QJsonValue& gmVal : dyn.value(QStringLiteral("groundMotions")).toArray()) {
                const QJsonObject gmObj = gmVal.toObject();
                gt::analysis::DynamicGroundMotion gm;
                gm.name = gmObj.value(QStringLiteral("name")).toString();
                gm.direction = gmObj.value(QStringLiteral("direction")).toInt(0);
                gm.scale = gmObj.value(QStringLiteral("scale")).toDouble(1.0);
                const QJsonArray accel = gmObj.value(QStringLiteral("accel")).toArray();
                gm.accelTable.reserve(static_cast<std::size_t>(accel.size() / 2));
                for (int i = 0; i + 1 < accel.size(); i += 2) {
                    gm.accelTable.push_back({accel.at(i).toDouble(), accel.at(i + 1).toDouble()});
                }
                if (gm.accelTable.size() >= 2) {
                    d.groundMotions.push_back(std::move(gm));
                }
            }

            d.velocityImpacts.clear();
            for (const QJsonValue& impactValue :
                 dyn.value(QStringLiteral("velocityImpacts")).toArray()) {
                if (!impactValue.isObject()) {
                    continue;
                }
                const QJsonObject impactObject = impactValue.toObject();
                gt::analysis::DynamicVelocityImpact impact;
                const QJsonValue targetKindValue =
                    impactObject.value(QStringLiteral("targetKind"));
                if (targetKindValue.isDouble()) {
                    // Accept the enum's numeric representation for programmatically authored files.
                    const int kindValue = targetKindValue.toInt(0);
                    impact.targetKind =
                        kindValue == 2
                            ? gt::analysis::DynamicVelocityTargetKind::BeamElement
                            : (kindValue == 1
                                   ? gt::analysis::DynamicVelocityTargetKind::Element
                                   : gt::analysis::DynamicVelocityTargetKind::Node);
                } else {
                    const QString kind = targetKindValue.toString().trimmed().toLower();
                    impact.targetKind =
                        kind == QStringLiteral("beam_element")
                            || kind == QStringLiteral("beam")
                            ? gt::analysis::DynamicVelocityTargetKind::BeamElement
                            : (kind == QStringLiteral("element")
                                   ? gt::analysis::DynamicVelocityTargetKind::Element
                                   : gt::analysis::DynamicVelocityTargetKind::Node);
                }
                impact.targetId = impactObject.value(QStringLiteral("targetId")).toInt(0);
                impact.applicationTime =
                    impactObject.value(QStringLiteral("applicationTime")).toDouble(0.0);
                const QJsonArray direction =
                    impactObject.value(QStringLiteral("direction")).toArray();
                if (direction.size() >= 3) {
                    impact.direction = {direction.at(0).toDouble(),
                                        direction.at(1).toDouble(),
                                        direction.at(2).toDouble()};
                }
                impact.speed = impactObject.value(QStringLiteral("speed")).toDouble(0.0);
                d.velocityImpacts.push_back(std::move(impact));
            }

            d.initialCondition = gt::analysis::DynamicInitialCondition();
            const QJsonObject initialCondition =
                dyn.value(QStringLiteral("initialCondition")).toObject();
            d.initialCondition.nodalVelocities = dynamicNodalInitialValuesFromJson(
                initialCondition.value(QStringLiteral("nodalVelocities")));
            d.initialCondition.nodalDisplacements = dynamicNodalInitialValuesFromJson(
                initialCondition.value(QStringLiteral("nodalDisplacements")));
            d.initialCondition.rawVelocity =
                denseVectorFromJson(initialCondition.value(QStringLiteral("rawVelocity")));
            d.initialCondition.rawDisplacement =
                denseVectorFromJson(initialCondition.value(QStringLiteral("rawDisplacement")));

            d.cableRuptures.clear();
            for (const QJsonValue& evVal : dyn.value(QStringLiteral("cableRuptures")).toArray()) {
                const QJsonObject evObj = evVal.toObject();
                gt::analysis::CableRuptureEvent ev;
                ev.elementId = evObj.value(QStringLiteral("elementId")).toInt(0);
                ev.ruptureTime = evObj.value(QStringLiteral("ruptureTime")).toDouble(0.0);
                if (ev.elementId > 0) {
                    d.cableRuptures.push_back(ev);
                }
            }
            d.autoRuptureByStress =
                dyn.value(QStringLiteral("autoRuptureByStress")).toBool(d.autoRuptureByStress);
            d.ruptureStressThreshold =
                dyn.value(QStringLiteral("ruptureStressThreshold")).toDouble(d.ruptureStressThreshold);
            d.useJointMotors = dyn["useJointMotors"].toBool(true);
            d.robotDynamics = dyn.value(QStringLiteral("robotDynamics")).toObject();
            d.cableDrives.clear();
            for (const QJsonValue& driveVal : dyn.value(QStringLiteral("cableDrives")).toArray()) {
                const QJsonObject driveObj = driveVal.toObject();
                gt::analysis::DrivenCableSchedule drive;
                drive.elementId = driveObj.value(QStringLiteral("elementId")).toInt(0);
                drive.startTime = driveObj.value(QStringLiteral("startTime")).toDouble(0.0);
                drive.duration = driveObj.value(QStringLiteral("duration")).toDouble(1.0);
                drive.deltaLength = driveObj.value(QStringLiteral("deltaLength")).toDouble(0.0);
                const QJsonArray deltaTable =
                    driveObj.value(QStringLiteral("timeDeltaTable")).toArray();
                drive.timeDeltaTable.reserve(static_cast<std::size_t>(deltaTable.size() / 2));
                for (int i = 0; i + 1 < deltaTable.size(); i += 2) {
                    drive.timeDeltaTable.push_back(
                        {deltaTable.at(i).toDouble(), deltaTable.at(i + 1).toDouble()});
                }
                if (drive.elementId > 0) {
                    d.cableDrives.push_back(std::move(drive));
                }
            }
            d.loadCases.clear();
            for (const QJsonValue& lcVal : dyn.value(QStringLiteral("loadCases")).toArray()) {
                const QJsonObject lcObj = lcVal.toObject();
                gt::analysis::DynamicLoadCase lc;
                lc.name = lcObj.value(QStringLiteral("name")).toString();
                lc.timeFunction = static_cast<gt::analysis::DynamicLoadTimeFunction>(
                    lcObj.value(QStringLiteral("timeFunction"))
                        .toInt(static_cast<int>(gt::analysis::DynamicLoadTimeFunction::Rectangular)));
                lc.amplitude = lcObj.value(QStringLiteral("amplitude")).toDouble(1.0);
                lc.startTime = lcObj.value(QStringLiteral("startTime")).toDouble(0.0);
                lc.duration = lcObj.value(QStringLiteral("duration")).toDouble(0.0);
                for (const QJsonValue& gVal :
                     lcObj.value(QStringLiteral("sourceLoadGroupIds")).toArray()) {
                    lc.sourceLoadGroupIds.push_back(gVal.toInt(0));
                }
                const QJsonArray nodalForces =
                    lcObj.value(QStringLiteral("nodalForces")).toArray();
                for (int i = 0; i + 3 < nodalForces.size(); i += 4) {
                    lc.nodalForces.push_back({nodalForces.at(i).toDouble(),
                                              nodalForces.at(i + 1).toDouble(),
                                              nodalForces.at(i + 2).toDouble(),
                                              nodalForces.at(i + 3).toDouble()});
                }
                d.loadCases.push_back(std::move(lc));
            }
        }
        const QJsonObject staticOptions = object.value(QStringLiteral("staticOptions")).toObject();
        task.staticResult.loadSteppingEnabled =
            staticOptions.value(QStringLiteral("loadSteppingEnabled")).toBool(task.staticResult.loadSteppingEnabled);
        task.staticResult.stepCount =
            staticOptions.value(QStringLiteral("stepCount")).toInt(task.staticResult.stepCount);
        task.staticResult.steppedLoadGroupId =
            staticOptions.value(QStringLiteral("steppedLoadGroupId")).toInt(task.staticResult.steppedLoadGroupId);
        task.staticResult.steppedLoadGroupIds =
            intVectorFromJson(staticOptions.value(QStringLiteral("steppedLoadGroupIds")));
        if (task.staticResult.steppedLoadGroupIds.empty()
            && task.staticResult.steppedLoadGroupId > 0) {
            task.staticResult.steppedLoadGroupIds.push_back(task.staticResult.steppedLoadGroupId);
        }
        if (!task.staticResult.steppedLoadGroupIds.empty()) {
            task.staticResult.steppedLoadGroupId = task.staticResult.steppedLoadGroupIds.front();
        }
        task.staticResult.frictionMode =
            gt::analysis::normalizedStaticFrictionMode(
                staticOptions.value(QStringLiteral("frictionMode")).toString(task.staticResult.frictionMode));
        task.staticResult.globalFrictionMu =
            staticOptions.value(QStringLiteral("globalFrictionMu")).toDouble(task.staticResult.globalFrictionMu);
        task.staticResult.autoFrictionSubsteppingEnabled =
            staticOptions.value(QStringLiteral("autoFrictionSubsteppingEnabled"))
                .toBool(task.staticResult.autoFrictionSubsteppingEnabled);
        task.staticResult.inheritFrictionStateAcrossLoadSteps =
            staticOptions.value(QStringLiteral("inheritFrictionStateAcrossLoadSteps"))
                .toBool(task.staticResult.inheritFrictionStateAcrossLoadSteps);
        const QJsonObject responseCurveConfig =
            staticOptions.value(QStringLiteral("responseCurveConfig")).toObject();
        task.staticResult.responseCurveConfig.responseType =
            gt::analysis::normalizedDrivenResponseType(
                responseCurveConfig.value(QStringLiteral("responseType"))
                    .toString(task.staticResult.responseCurveConfig.responseType));
        task.staticResult.responseCurveConfig.targetId =
            responseCurveConfig.value(QStringLiteral("targetId"))
                .toInt(task.staticResult.responseCurveConfig.targetId);
        task.staticResult.responseCurveConfig.component =
            gt::analysis::normalizedDrivenResponseComponent(
                responseCurveConfig.value(QStringLiteral("component"))
                    .toString(task.staticResult.responseCurveConfig.component),
                task.staticResult.responseCurveConfig.responseType);
    }
    task.runtimeStatus = object.value(QStringLiteral("runtimeStatus")).toString(QStringLiteral("pending"));
    task.runtimeMessage = object.value(QStringLiteral("runtimeMessage")).toString();
    task.hasResult = object.value(QStringLiteral("hasResult")).toBool(false);
    if (task.hasResult) {
        const bool serializedResultModel = object.contains(QStringLiteral("resultModel"));
        if (serializedResultModel) {
            readModel(object.value(QStringLiteral("resultModel")).toObject(), task.resultModel);
        } else if (analysisBaselineModel != nullptr) {
            task.resultModel = *analysisBaselineModel;
        }
        if (task.typeKey == QStringLiteral("dynamic")) {
            const QJsonObject dynamicResult =
                object.value(QStringLiteral("dynamicResult")).toObject();
            auto& history = task.dynamicResult;
            for (const auto& value : dynamicResult["motorHistory"].toArray()) {
                const auto obj = value.toObject();
                gt::model::MotorHistory motor{
                    obj["joint"].toInt(), obj["name"].toString(), obj["axis"].toString(), {}};
                motor.mode = obj["mode"].toString();
                motor.effortLimit = obj["effortLimit"].toDouble();
                motor.speedLimit = obj["speedLimit"].toDouble();
                motor.powerLimit = obj["powerLimit"].toDouble();
                for (auto row : obj["samples"].toArray()) {
                    const auto a = row.toArray();
                    if (a.size() == 7)
                        motor.samples.push_back({a[0].toDouble(), a[1].toDouble(), a[2].toDouble(),
                                                 a[3].toDouble(), a[4].toDouble(), a[5].toDouble(),
                                                 a[6].toDouble()});
                }
                if (!motor.samples.empty())
                    history.motorHistory.push_back(std::move(motor));
            }
            history.integratorUsed = dynamicResult.value("integratorUsed").toString(
                gt::analysis::dynamicIntegratorKey(task.dynamicOptions.integrator));
            history.totalSteps = dynamicResult.value("totalSteps").toInt();
            history.completedSteps = dynamicResult.value("completedSteps").toInt();
            history.completed = dynamicResult.value("completed").toBool();
            for (const auto& note : dynamicResult.value("warnings").toArray()) {
                history.warnings.push_back(note.toString());
            }
            for (const auto& item : dynamicResult.value("triggeredRuptures").toArray()) {
                const auto event = item.toObject();
                history.triggeredRuptures.push_back({event.value("elementId").toInt(),
                                                     event.value("ruptureTime").toDouble()});
            }
            task.dynamicResult.requestedTimeStep =
                dynamicResult.value(QStringLiteral("requestedTimeStep"))
                    .toDouble(task.dynamicResult.requestedTimeStep);
            task.dynamicResult.timeStepUsed =
                dynamicResult.value(QStringLiteral("timeStepUsed"))
                    .toDouble(task.dynamicResult.timeStepUsed);
            task.dynamicResult.recommendedContactTimeStep =
                dynamicResult.value(QStringLiteral("recommendedContactTimeStep"))
                    .toDouble(task.dynamicResult.recommendedContactTimeStep);
            task.dynamicResult.contactSubsteps = std::max(
                1,
                dynamicResult.value(QStringLiteral("contactSubsteps"))
                    .toInt(task.dynamicResult.contactSubsteps));
            dynamicFrictionForceRecoveryVersion =
                dynamicResult.value(QStringLiteral("frictionForceRecoveryVersion")).toInt(0);
        }
        if (task.typeKey == QStringLiteral("drivensimulation")) {
            if (object.contains(QStringLiteral("result"))) {
                task.result =
                    deserializeFormFindingResult(object.value(QStringLiteral("result")).toObject());
            }
            task.drivenResult.responseCurveConfig = gt::analysis::defaultDrivenResponseCurveConfig();
            const QJsonObject drivenResult = object.value(QStringLiteral("drivenResult")).toObject();
            task.drivenResult.options = task.drivenOptions;
            task.drivenResult.driverMode =
                drivenResult.value(QStringLiteral("driverMode")).toString(task.drivenResult.driverMode);
            task.drivenResult.airDriveMode =
                drivenResult.value(QStringLiteral("airDriveMode")).toString(task.drivenResult.airDriveMode);
            task.drivenResult.baseTaskSourceKey =
                drivenResult.value(QStringLiteral("baseTaskSourceKey")).toString(task.drivenResult.baseTaskSourceKey);
            task.drivenResult.baseTaskId =
                drivenResult.value(QStringLiteral("baseTaskId")).toInt(task.drivenResult.baseTaskId);
            task.drivenResult.baseTaskName =
                drivenResult.value(QStringLiteral("baseTaskName")).toString(task.drivenResult.baseTaskName);
            task.drivenResult.targetElementId =
                drivenResult.value(QStringLiteral("targetElementId")).toInt(task.drivenResult.targetElementId);
            task.drivenResult.targetElementRow =
                drivenResult.value(QStringLiteral("targetElementRow")).toInt(task.drivenResult.targetElementRow);
            task.drivenResult.targetElementIds =
                intVectorFromJson(drivenResult.value(QStringLiteral("targetElementIds")));
            task.drivenResult.targetElementRows =
                intVectorFromJson(drivenResult.value(QStringLiteral("targetElementRows")));
            task.drivenResult.drivenElementRanges =
                drivenElementRangesFromJson(drivenResult.value(QStringLiteral("drivenElementRanges")));
            task.drivenResult.drivenInflationRanges =
                drivenInflationRangesFromJson(drivenResult.value(QStringLiteral("drivenInflationRanges")));
            task.drivenResult.drivenJointRanges =
                drivenJointRangesFromJson(drivenResult.value(QStringLiteral("drivenJointRanges")));
            task.drivenResult.drivenSupportRanges =
                drivenSupportRangesFromJson(drivenResult.value(QStringLiteral("drivenSupportRanges")));
            task.drivenResult.targetInflationLoadIds =
                intVectorFromJson(drivenResult.value(QStringLiteral("targetInflationLoadIds")));
            if (task.drivenResult.targetElementIds.empty() && task.drivenResult.targetElementId > 0) {
                task.drivenResult.targetElementIds.push_back(task.drivenResult.targetElementId);
            }
            if (!task.drivenResult.targetElementIds.empty()) {
                task.drivenResult.targetElementId = task.drivenResult.targetElementIds.front();
            }
            if (task.drivenResult.targetElementRows.empty() && task.drivenResult.targetElementRow >= 0) {
                task.drivenResult.targetElementRows.push_back(task.drivenResult.targetElementRow);
            }
            task.drivenResult.completedStepCount =
                drivenResult.value(QStringLiteral("completedStepCount")).toInt(task.drivenResult.completedStepCount);
            task.drivenResult.stepCount =
                drivenResult.value(QStringLiteral("stepCount")).toInt(task.drivenResult.stepCount);
            task.drivenResult.stoppedByUser =
                drivenResult.value(QStringLiteral("stoppedByUser")).toBool(task.drivenResult.stoppedByUser);
            task.drivenResult.responseXAxisLabel =
                drivenResult.value(QStringLiteral("responseXAxisLabel")).toString(task.drivenResult.responseXAxisLabel);
            task.drivenResult.lengthValues =
                doubleVectorFromJson(drivenResult.value(QStringLiteral("lengthValues")));
            task.drivenResult.targetLengthValues =
                doubleVectorFromJson(drivenResult.value(QStringLiteral("targetLengthValues")));
            if (task.drivenResult.targetLengthValues.empty()) {
                task.drivenResult.targetLengthValues = task.drivenResult.lengthValues;
            }
            task.drivenResult.deltaValues =
                doubleVectorFromJson(drivenResult.value(QStringLiteral("deltaValues")));
            task.drivenResult.stepResiduals =
                doubleVectorFromJson(drivenResult.value(QStringLiteral("stepResiduals")));
            const QJsonObject responseCurveConfig =
                drivenResult.value(QStringLiteral("responseCurveConfig")).toObject();
            task.drivenResult.responseCurveConfig.responseType =
                gt::analysis::normalizedDrivenResponseType(
                    responseCurveConfig.value(QStringLiteral("responseType"))
                        .toString(task.drivenResult.responseCurveConfig.responseType));
            task.drivenResult.responseCurveConfig.targetId =
                responseCurveConfig.value(QStringLiteral("targetId"))
                    .toInt(task.drivenResult.responseCurveConfig.targetId);
            task.drivenResult.responseCurveConfig.component =
                gt::analysis::normalizedDrivenResponseComponent(
                    responseCurveConfig.value(QStringLiteral("component"))
                        .toString(task.drivenResult.responseCurveConfig.component),
                    task.drivenResult.responseCurveConfig.responseType);
            if (drivenResult.contains(QStringLiteral("baseModel"))) {
                readModel(drivenResult.value(QStringLiteral("baseModel")).toObject(), task.drivenResult.baseModel);
            } else if (analysisBaselineModel != nullptr) {
                task.drivenResult.baseModel = *analysisBaselineModel;
            }
            for (const QJsonValue& stepValue : drivenResult.value(QStringLiteral("steps")).toArray()) {
                const QJsonObject stepObject = stepValue.toObject();
                gt::analysis::DrivenSimulationStepResult step;
                step.index = stepObject.value(QStringLiteral("index")).toInt();
                step.time = stepObject.value(QStringLiteral("time")).toDouble(-1.);
                step.kineticEnergy = stepObject.value(QStringLiteral("kineticEnergy")).toDouble();
                step.targetLength = stepObject.value(QStringLiteral("targetLength")).toDouble();
                step.targetDelta = stepObject.value(QStringLiteral("targetDelta")).toDouble();
                step.targetLengths = doubleVectorFromJson(stepObject.value(QStringLiteral("targetLengths")));
                step.targetDeltas = doubleVectorFromJson(stepObject.value(QStringLiteral("targetDeltas")));
                step.targetInflationLoadIds =
                    intVectorFromJson(stepObject.value(QStringLiteral("targetInflationLoadIds")));
                step.success = stepObject.value(QStringLiteral("success")).toBool(false);
                step.message = stepObject.value(QStringLiteral("message")).toString();
                step.residualNorm = stepObject.value(QStringLiteral("residualNorm")).toDouble();
                step.exitFlag = stepObject.value(QStringLiteral("exitFlag")).toInt();
                if (stepObject.contains(QStringLiteral("previewModel"))) {
                    readModel(stepObject.value(QStringLiteral("previewModel")).toObject(), step.previewModel);
                }
                if (stepObject.contains(QStringLiteral("compactFrame"))) {
                    const gt::model::GuiModel* referenceModel =
                        !task.drivenResult.baseModel.generalizedNodes().empty()
                            ? &task.drivenResult.baseModel
                            : nonEmptyModel(&task.resultModel);
                    if (referenceModel == nullptr) {
                        referenceModel = analysisBaselineModel;
                    }
                    hydrateCompactDrivenStep(stepObject.value(QStringLiteral("compactFrame")).toObject(),
                                             referenceModel != nullptr ? *referenceModel : gt::model::GuiModel(),
                                             &step);
                } else if (stepObject.contains(QStringLiteral("formFindingResult"))) {
                    step.formFindingResult =
                        deserializeFormFindingResult(stepObject.value(QStringLiteral("formFindingResult")).toObject());
                } else {
                    step.formFindingResult.dofNumber = stepObject.value(QStringLiteral("dofNumber")).toInt();
                    step.formFindingResult.unknownNumber = stepObject.value(QStringLiteral("unknownNumber")).toInt();
                    step.formFindingResult.elementForces =
                        doubleVectorFromJson(stepObject.value(QStringLiteral("elementForces")));
                    step.formFindingResult.residual =
                        denseVectorFromJson(stepObject.value(QStringLiteral("residualNormVector")));
                }
                step.frictionContacts =
                    drivenFrictionContactsFromJson(stepObject.value(QStringLiteral("frictionContacts")));
                if (!step.success && step.exitFlag <= 0) {
                    continue;
                }
                task.drivenResult.steps.push_back(step);
            }
            if (task.drivenResult.completedStepCount < static_cast<int>(task.drivenResult.steps.size())) {
                task.drivenResult.completedStepCount = static_cast<int>(task.drivenResult.steps.size());
            }
            if (task.drivenResult.stepCount <= 0) {
                task.drivenResult.stepCount =
                    !task.drivenResult.lengthValues.empty()
                        ? static_cast<int>(task.drivenResult.lengthValues.size())
                        : task.drivenResult.completedStepCount;
            }
            if (!task.drivenResult.stoppedByUser
                && task.drivenResult.stepCount > 0
                && task.drivenResult.completedStepCount < task.drivenResult.stepCount
                && task.runtimeStatus.trimmed().compare(QStringLiteral("completed"), Qt::CaseInsensitive) == 0) {
                task.runtimeStatus = QStringLiteral("failed");
                if (task.runtimeMessage.trimmed().isEmpty()) {
                    task.runtimeMessage =
                        QStringLiteral("Driven simulation partially converged: %1/%2 steps.")
                            .arg(task.drivenResult.completedStepCount)
                            .arg(task.drivenResult.stepCount);
                }
            }
            if (task.drivenResult.steps.empty()) {
                task.hasResult = false;
            }
            if (!task.drivenResult.steps.empty()) {
                task.result = task.drivenResult.steps.back().formFindingResult;
                if (!serializedResultModel
                    && !task.drivenResult.steps.back().previewModel.generalizedNodes().empty()) {
                    task.resultModel = task.drivenResult.steps.back().previewModel;
                }
            }
        } else if (task.typeKey == QStringLiteral("modal")) {
            if (object.contains(QStringLiteral("result"))) {
                task.result = deserializeFormFindingResult(object.value(QStringLiteral("result")).toObject());
            }
            const QJsonObject modalResult = object.value(QStringLiteral("modalResult")).toObject();
            task.modalResult.massModelUsed =
                modalResult.value(QStringLiteral("massModelUsed")).toString(task.modalResult.massModelUsed);
            task.modalResult.eigenSolverUsed =
                modalResult.value(QStringLiteral("eigenSolverUsed")).toString(task.modalResult.eigenSolverUsed);
            task.modalResult.converged =
                modalResult.value(QStringLiteral("converged")).toBool(task.modalResult.converged);
            task.modalResult.modeCount =
                modalResult.value(QStringLiteral("modeCount")).toInt(task.modalResult.modeCount);
            task.modalResult.dofNumber =
                modalResult.value(QStringLiteral("dofNumber")).toInt(task.modalResult.dofNumber);
            task.modalResult.constraintNumber =
                modalResult.value(QStringLiteral("constraintNumber")).toInt(task.modalResult.constraintNumber);
            task.modalResult.unknownNumber =
                modalResult.value(QStringLiteral("unknownNumber")).toInt(task.modalResult.unknownNumber);
            task.modalResult.omegaSquared =
                denseVectorFromJson(modalResult.value(QStringLiteral("omegaSquared")));
            task.modalResult.omegaRadPerSec =
                denseVectorFromJson(modalResult.value(QStringLiteral("omegaRadPerSec")));
            task.modalResult.frequencyHz =
                denseVectorFromJson(modalResult.value(QStringLiteral("frequencyHz")));
            task.modalResult.periodSec =
                denseVectorFromJson(modalResult.value(QStringLiteral("periodSec")));
            task.modalResult.modalResidualNorms =
                denseVectorFromJson(modalResult.value(QStringLiteral("modalResidualNorms")));
            task.modalResult.modeVectors =
                denseMatrixFromJson(modalResult.value(QStringLiteral("modeVectors")));
            task.modalResult.warnings.clear();
            const QJsonArray warnings = modalResult.value(QStringLiteral("warnings")).toArray();
            for (const QJsonValue& warning : warnings) {
                task.modalResult.warnings.push_back(warning.toString());
            }
            task.modalResult.deformedNodeTables.clear();
            const QJsonArray deformedTables = modalResult.value(QStringLiteral("deformedNodeTables")).toArray();
            for (const QJsonValue& table : deformedTables) {
                task.modalResult.deformedNodeTables.push_back(denseMatrixFromJson(table));
            }
            if (!serializedResultModel && analysisBaselineModel != nullptr) {
                QString ignoredError;
                gt::model::GuiModel restoredModel;
                if (gt::analysis::buildPreviewModelFromResultFrame(*analysisBaselineModel,
                                                                    task.result,
                                                                    &restoredModel,
                                                                    &ignoredError)) {
                    task.resultModel = std::move(restoredModel);
                }
            }
        } else if (task.typeKey == QStringLiteral("globalstability")) {
            if (object.contains(QStringLiteral("result"))) {
                task.result = deserializeFormFindingResult(object.value(QStringLiteral("result")).toObject());
            }
            task.globalStabilityResult = deserializeGlobalStabilityResult(
                object.value(QStringLiteral("globalStabilityResult")).toObject());
            if (!serializedResultModel && analysisBaselineModel != nullptr) {
                QString ignoredError;
                gt::model::GuiModel restoredModel;
                if (gt::analysis::buildPreviewModelFromResultFrame(*analysisBaselineModel,
                                                                    task.result,
                                                                    &restoredModel,
                                                                    &ignoredError)) {
                    task.resultModel = std::move(restoredModel);
                }
            }
        } else {
            if (object.contains(QStringLiteral("result"))) {
                task.result = deserializeFormFindingResult(object.value(QStringLiteral("result")).toObject());
            } else {
                task.result.dofNumber = object.value(QStringLiteral("dofNumber")).toInt();
                task.result.unknownNumber = object.value(QStringLiteral("unknownNumber")).toInt();
                const QJsonArray elementForceArray = object.value(QStringLiteral("elementForces")).toArray();
                task.result.elementForces.reserve(static_cast<std::size_t>(elementForceArray.size()));
                for (const QJsonValue& value : elementForceArray) {
                    task.result.elementForces.push_back(value.toDouble());
                }
                task.result.residual = gt::math::buildZeroVector(1);
                if (task.result.residual.size() > 0) {
                    task.result.residual(0) = object.value(QStringLiteral("residualNorm")).toDouble(0.0);
                }
            }
            task.staticResult.responseCurveConfig.responseType = QStringLiteral("node_displacement");
            task.staticResult.responseCurveConfig.component = QStringLiteral("umag");
            const QJsonObject staticResult = object.value(QStringLiteral("staticResult")).toObject();
            task.staticResult.loadSteppingEnabled =
                staticResult.value(QStringLiteral("loadSteppingEnabled")).toBool(false);
            task.staticResult.stepCount =
                staticResult.value(QStringLiteral("stepCount")).toInt(task.staticResult.stepCount);
            task.staticResult.completedStepCount =
                staticResult.value(QStringLiteral("completedStepCount")).toInt(task.staticResult.completedStepCount);
            task.staticResult.steppedLoadGroupId =
                staticResult.value(QStringLiteral("steppedLoadGroupId")).toInt(task.staticResult.steppedLoadGroupId);
            task.staticResult.steppedLoadGroupIds =
                intVectorFromJson(staticResult.value(QStringLiteral("steppedLoadGroupIds")));
            if (task.staticResult.steppedLoadGroupIds.empty()
                && task.staticResult.steppedLoadGroupId > 0) {
                task.staticResult.steppedLoadGroupIds.push_back(task.staticResult.steppedLoadGroupId);
            }
            if (!task.staticResult.steppedLoadGroupIds.empty()) {
                task.staticResult.steppedLoadGroupId = task.staticResult.steppedLoadGroupIds.front();
            }
            task.staticResult.frictionMode =
                gt::analysis::normalizedStaticFrictionMode(
                    staticResult.value(QStringLiteral("frictionMode")).toString(task.staticResult.frictionMode));
            task.staticResult.globalFrictionMu =
                staticResult.value(QStringLiteral("globalFrictionMu")).toDouble(0.0);
            task.staticResult.autoFrictionSubsteppingEnabled =
                staticResult.value(QStringLiteral("autoFrictionSubsteppingEnabled")).toBool(false);
            task.staticResult.inheritFrictionStateAcrossLoadSteps =
                staticResult.value(QStringLiteral("inheritFrictionStateAcrossLoadSteps")).toBool(true);
            task.staticResult.loadFactors =
                doubleVectorFromJson(staticResult.value(QStringLiteral("loadFactors")));
            task.staticResult.responseXAxisLabel =
                staticResult.value(QStringLiteral("responseXAxisLabel"))
                    .toString(task.staticResult.responseXAxisLabel);
            task.staticResult.responseXAxisValues =
                doubleVectorFromJson(staticResult.value(QStringLiteral("responseXAxisValues")));
            const QJsonObject responseCurveConfig =
                staticResult.value(QStringLiteral("responseCurveConfig")).toObject();
            task.staticResult.responseCurveConfig.responseType =
                gt::analysis::normalizedDrivenResponseType(
                    responseCurveConfig.value(QStringLiteral("responseType"))
                        .toString(task.staticResult.responseCurveConfig.responseType));
            task.staticResult.responseCurveConfig.targetId =
                responseCurveConfig.value(QStringLiteral("targetId"))
                    .toInt(task.staticResult.responseCurveConfig.targetId);
            task.staticResult.responseCurveConfig.component =
                gt::analysis::normalizedDrivenResponseComponent(
                    responseCurveConfig.value(QStringLiteral("component"))
                        .toString(task.staticResult.responseCurveConfig.component),
                    task.staticResult.responseCurveConfig.responseType);
            if (staticResult.contains(QStringLiteral("referenceModel"))) {
                readModel(staticResult.value(QStringLiteral("referenceModel")).toObject(), task.staticResult.referenceModel);
            } else if (analysisBaselineModel != nullptr) {
                task.staticResult.referenceModel = *analysisBaselineModel;
                // 旧工程未存动力参考模型。静力起步且无位移扰动时，零时刻即平衡构型。
                if (task.typeKey == "dynamic" && !task.dynamicOptions.startFromCurrentState
                    && task.dynamicOptions.baseStaticTaskId > 0
                    && task.dynamicOptions.initialCondition.nodalDisplacements.empty()
                    && task.dynamicOptions.initialCondition.rawDisplacement.size() == 0) {
                    const auto steps = staticResult.value("steps").toArray();
                    if (!steps.isEmpty()) {
                        const auto first = steps.first().toObject();
                        if (first.value("loadFactor").toDouble(-1.0) == 0.0) {
                            const auto coords = first.value("compactFrame").toObject().value("solvedSubnodeCoords");
                            task.staticResult.referenceModel.applySolvedSubnodeCoords(solvedSubnodeCoordsFromJson(coords));
                        }
                    }
                }
            }
            if (staticResult.contains(QStringLiteral("baseResult"))) {
                task.staticResult.baseResult =
                    deserializeFormFindingResult(staticResult.value(QStringLiteral("baseResult")).toObject());
            }
            const int savedFinalStepIndex =
                staticResult.value(QStringLiteral("finalStepIndex")).toInt(0);
            const QJsonObject sharedFrameTables =
                staticResult.value(QStringLiteral("sharedFrameTables")).toObject();
            for (const QJsonValue& stepValue : staticResult.value(QStringLiteral("steps")).toArray()) {
                const QJsonObject stepObject = stepValue.toObject();
                gt::analysis::AnalysisTask::StaticStepResult step;
                step.index = stepObject.value(QStringLiteral("index")).toInt();
                step.loadFactor = stepObject.value(QStringLiteral("loadFactor")).toDouble();
                step.success = stepObject.value(QStringLiteral("success")).toBool(false);
                step.message = stepObject.value(QStringLiteral("message")).toString();
                step.residualNorm = stepObject.value(QStringLiteral("residualNorm")).toDouble();
                step.exitFlag = stepObject.value(QStringLiteral("exitFlag")).toInt();
                if (stepObject.contains(QStringLiteral("previewModel"))) {
                    readModel(stepObject.value(QStringLiteral("previewModel")).toObject(), step.previewModel);
                }
                if (stepObject.contains(QStringLiteral("compactFrame"))) {
                    const gt::model::GuiModel* referenceModel =
                        !task.staticResult.referenceModel.generalizedNodes().empty()
                            ? &task.staticResult.referenceModel
                            : nonEmptyModel(&task.resultModel);
                    if (referenceModel == nullptr) {
                        referenceModel = analysisBaselineModel;
                    }
                    hydrateCompactStaticStep(
                        mergeSharedFrameTables(
                            stepObject.value(QStringLiteral("compactFrame")).toObject(),
                            sharedFrameTables),
                        referenceModel != nullptr ? *referenceModel : gt::model::GuiModel(),
                        task.options.activeLoadGroupIds,
                        task.staticResult.steppedLoadGroupIds,
                        &step);
                } else if (stepObject.contains(QStringLiteral("formFindingResult"))) {
                    step.formFindingResult =
                        deserializeFormFindingResult(stepObject.value(QStringLiteral("formFindingResult")).toObject());
                } else {
                    step.formFindingResult.dofNumber = stepObject.value(QStringLiteral("dofNumber")).toInt();
                    step.formFindingResult.unknownNumber = stepObject.value(QStringLiteral("unknownNumber")).toInt();
                    step.formFindingResult.elementForces =
                        doubleVectorFromJson(stepObject.value(QStringLiteral("elementForces")));
                    step.formFindingResult.residual =
                        denseVectorFromJson(stepObject.value(QStringLiteral("residualNormVector")));
                }
                task.staticResult.steps.push_back(step);
            }
            for (const QJsonValue& stepValue : staticResult.value(QStringLiteral("frictionSteps")).toArray()) {
                const QJsonObject stepObject = stepValue.toObject();
                gt::analysis::AnalysisTask::StaticFrictionStepResult step;
                step.parentStepIndex = stepObject.value(QStringLiteral("parentStepIndex")).toInt();
                step.acceptedSubstepIndex = stepObject.value(QStringLiteral("acceptedSubstepIndex")).toInt();
                step.autoSubdivided = stepObject.value(QStringLiteral("autoSubdivided")).toBool(false);
                step.stepStartFactor = stepObject.value(QStringLiteral("stepStartFactor")).toDouble(0.0);
                step.stepEndFactor = stepObject.value(QStringLiteral("stepEndFactor")).toDouble(0.0);
                for (const QJsonValue& contactValue : stepObject.value(QStringLiteral("contacts")).toArray()) {
                    const QJsonObject contactObject = contactValue.toObject();
                    gt::analysis::AnalysisTask::StaticFrictionContactResult contact;
                    contact.elementId = contactObject.value(QStringLiteral("elementId")).toInt();
                    contact.subnodeId = contactObject.value(QStringLiteral("subnodeId")).toInt();
                    contact.contactIndex = contactObject.value(QStringLiteral("contactIndex")).toInt();
                    contact.leftSegmentElementId =
                        contactObject.value(QStringLiteral("leftSegmentElementId")).toInt();
                    contact.rightSegmentElementId =
                        contactObject.value(QStringLiteral("rightSegmentElementId")).toInt();
                    contact.wrapAngle = contactObject.value(QStringLiteral("wrapAngle")).toDouble(0.0);
                    contact.state = contactObject.value(QStringLiteral("state")).toString(QStringLiteral("stick"));
                    contact.slip = contactObject.value(QStringLiteral("slip")).toDouble(0.0);
                    contact.leftForce = contactObject.value(QStringLiteral("leftForce")).toDouble(0.0);
                    contact.rightForce = contactObject.value(QStringLiteral("rightForce")).toDouble(0.0);
                    contact.logForceRatio = contactObject.value(QStringLiteral("logForceRatio")).toDouble(0.0);
                    contact.utilization = contactObject.value(QStringLiteral("utilization")).toDouble(0.0);
                    contact.dissipatedEnergy = contactObject.value(QStringLiteral("dissipatedEnergy"))
                                                    .toDouble(std::numeric_limits<double>::quiet_NaN());
                    step.contacts.push_back(std::move(contact));
                }
                task.staticResult.frictionSteps.push_back(std::move(step));
            }
            if (!task.staticResult.steps.empty()) {
                if (savedFinalStepIndex > 0) {
                    task.staticResult.finalStep.index = savedFinalStepIndex;
                } else {
                    task.staticResult.finalStep.index = task.staticResult.steps.back().index;
                }
                if (task.result.solution.size() <= 0) {
                    const int finalIndex = task.staticResult.finalStep.index;
                    const auto finalIt =
                        std::find_if(task.staticResult.steps.begin(),
                                     task.staticResult.steps.end(),
                                     [finalIndex](const gt::analysis::AnalysisTask::StaticStepResult& step) {
                                         return step.index == finalIndex;
                                     });
                    task.result = finalIt != task.staticResult.steps.end()
                                      ? finalIt->formFindingResult
                                      : task.staticResult.steps.back().formFindingResult;
                }
                if (!serializedResultModel) {
                    const int finalIndex = task.staticResult.finalStep.index;
                    const auto modelIt =
                        std::find_if(task.staticResult.steps.begin(),
                                     task.staticResult.steps.end(),
                                     [finalIndex](const gt::analysis::AnalysisTask::StaticStepResult& step) {
                                         return step.index == finalIndex;
                                     });
                    const gt::analysis::AnalysisTask::StaticStepResult& finalStep =
                        modelIt != task.staticResult.steps.end()
                            ? *modelIt
                            : task.staticResult.steps.back();
                    if (!finalStep.previewModel.generalizedNodes().empty()) {
                        task.resultModel = finalStep.previewModel;
                    }
                }
                if (task.staticResult.baseResult.solution.size() <= 0) {
                    task.staticResult.baseResult = task.staticResult.steps.front().formFindingResult;
                }
            } else if (!serializedResultModel) {
                const gt::model::GuiModel* referenceModel =
                    !task.staticResult.referenceModel.generalizedNodes().empty()
                        ? &task.staticResult.referenceModel
                        : analysisBaselineModel;
                if (referenceModel != nullptr) {
                    QString ignoredError;
                    gt::model::GuiModel restoredModel;
                    if (gt::analysis::buildPreviewModelFromResultFrame(*referenceModel,
                                                                        task.result,
                                                                        &restoredModel,
                                                                        &ignoredError)) {
                        task.resultModel = std::move(restoredModel);
                    }
                }
            }
        }
    }
    if (task.typeKey == "dynamic" && task.hasResult) {
        for (const auto& event : task.dynamicResult.triggeredRuptures) {
            if (event.elementId > 0) task.resultModel.removeElement(event.elementId);
        }
    }
    if (task.typeKey == QStringLiteral("dynamic") && task.hasResult
        && task.dynamicOptions.considerCableFriction
        && dynamicFrictionForceRecoveryVersion < kDynamicFrictionForceRecoveryVersion) {
        // Old friction-dynamic frames recovered force with the model's fixed segment L0 and
        // cannot be repaired after reload because their per-frame slip state was not persisted.
        task.hasResult = false;
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage =
            QStringLiteral("该连续索摩擦动力结果使用旧版固定原长后处理，需重新运行任务。");
        task.dynamicResult = gt::analysis::DynamicAnalysisResult();
        task.staticResult = gt::analysis::AnalysisTask::StaticResult();
        task.result = gt::analysis::FormFindingResult();
        task.resultModel.clear();
    }
      return task;
}

QJsonObject serializeParameterDesignTask(const gt::design::ParameterDesignTask& task) {
    QJsonObject object;
    object.insert(QStringLiteral("id"), task.id);
    object.insert(QStringLiteral("typeKey"), task.typeKey);
    object.insert(QStringLiteral("stepKey"), task.stepKey);
    object.insert(QStringLiteral("name"), task.name);
    object.insert(QStringLiteral("formFindingOptions"), serializeFormFindingOptions(task.formFindingOptions));
    object.insert(QStringLiteral("selfStressOptimizationOptions"),
                  serializeSelfStressOptimizationOptions(task.selfStressOptimizationOptions));
    object.insert(QStringLiteral("stabilityOptions"),
                  serializeStabilityAnalysisOptions(task.stabilityOptions));
    QJsonObject topologyOptions;
    const gt::analysis::TopologyFindingOptions& topology = task.topologyFindingOptions;
    topologyOptions.insert(QStringLiteral("candidateElementEA"), topology.candidateElementEA);
    topologyOptions.insert(QStringLiteral("targetElementForce"), topology.targetElementForce);
    topologyOptions.insert(QStringLiteral("maxForceRatio"), topology.maxForceRatio);
    topologyOptions.insert(QStringLiteral("lengthPenaltyWeight"), topology.lengthPenaltyWeight);
    topologyOptions.insert(QStringLiteral("allowStrutMembers"), topology.allowStrutMembers);
    topologyOptions.insert(QStringLiteral("strutCostFactor"), topology.strutCostFactor);
    topologyOptions.insert(QStringLiteral("useSupportReactions"), topology.useSupportReactions);
    topologyOptions.insert(QStringLiteral("keepExistingStruts"), topology.keepExistingStruts);
    topologyOptions.insert(QStringLiteral("keepExistingCables"), topology.keepExistingCables);
    topologyOptions.insert(QStringLiteral("symmetry"), topology.symmetry);
    topologyOptions.insert(QStringLiteral("symmetryTolerance"), topology.symmetryTolerance);
    topologyOptions.insert(QStringLiteral("maxCandidatesPerAnchor"), topology.maxCandidatesPerAnchor);
    topologyOptions.insert(QStringLiteral("mipTimeLimitSeconds"), topology.mipTimeLimitSeconds);
    topologyOptions.insert(QStringLiteral("objectiveCost"), topology.objectiveCost);
    topologyOptions.insert(QStringLiteral("objectiveForceUniformity"), topology.objectiveForceUniformity);
    topologyOptions.insert(QStringLiteral("objectiveDirectionUniformity"), topology.objectiveDirectionUniformity);
    topologyOptions.insert(QStringLiteral("objectiveCostWeight"), topology.objectiveCostWeight);
    topologyOptions.insert(QStringLiteral("objectiveForceUniformityWeight"), topology.objectiveForceUniformityWeight);
    topologyOptions.insert(QStringLiteral("objectiveDirectionUniformityWeight"), topology.objectiveDirectionUniformityWeight);
    topologyOptions.insert(QStringLiteral("stabilityMargin"), topology.stabilityMargin);
    topologyOptions.insert(QStringLiteral("forceFindingSingularTolerance"), topology.forceFindingSingularTolerance);
    topologyOptions.insert(QStringLiteral("nonzeroForceTolerance"), topology.nonzeroForceTolerance);
    topologyOptions.insert(QStringLiteral("stabilityEigenvalueTolerance"), topology.stabilityEigenvalueTolerance);
    topologyOptions.insert(QStringLiteral("collisionTolerance"), topology.collisionTolerance);
    topologyOptions.insert(QStringLiteral("enableCollisionFilter"), topology.enableCollisionFilter);
    object.insert(QStringLiteral("topologyFindingOptions"), topologyOptions);
    object.insert(QStringLiteral("forceFindingSingularTolerance"), task.forceFindingOptions.singularTolerance);
    object.insert(QStringLiteral("forceFindingPrecisionDigits"), task.forceFindingOptions.precisionDigits);
    object.insert(QStringLiteral("forceFindingModeNormalization"), task.forceFindingOptions.modeNormalization);
    object.insert(QStringLiteral("forceFindingUseElementGroups"), task.forceFindingOptions.useElementGroups);
    object.insert(QStringLiteral("convertType0AfterSolve"), task.convertType0AfterSolve);
    object.insert(QStringLiteral("useCasadi"), task.useCasadi);
    object.insert(QStringLiteral("runtimeStatus"), task.runtimeStatus);
    object.insert(QStringLiteral("runtimeMessage"), task.runtimeMessage);
    object.insert(QStringLiteral("hasInitialLagrangeResult"), task.hasInitialLagrangeResult);
    if (task.hasInitialLagrangeResult) {
        object.insert(QStringLiteral("initialLagrangeState"),
                      denseVectorToJson(task.initialLagrangeState));
        object.insert(QStringLiteral("initialLagrangeMultipliers"),
                      denseVectorToJson(task.initialLagrangeMultipliers));
        object.insert(QStringLiteral("initialLagrangeConstraintRank"),
                      task.initialLagrangeConstraintRank);
        object.insert(QStringLiteral("initialLagrangeConstraintCount"),
                      task.initialLagrangeConstraintCount);
        object.insert(QStringLiteral("initialLagrangeRelativeResidual"),
                      task.initialLagrangeRelativeResidual);
        object.insert(QStringLiteral("initialLagrangeNorm"),
                      task.initialLagrangeNorm);
    }
    object.insert(QStringLiteral("hasForceFindingResult"), task.hasForceFindingResult);
    if (task.hasForceFindingResult) {
        object.insert(QStringLiteral("forceFindingNullity"), task.forceFindingResult.nullity);
        object.insert(QStringLiteral("forceFindingHasSelfStress"), task.forceFindingResult.hasSelfStress);
        object.insert(QStringLiteral("forceFindingMemberCount"), task.forceFindingResult.memberCount);
        object.insert(QStringLiteral("forceFindingEffectiveMemberCount"), task.forceFindingResult.effectiveMemberCount);
        object.insert(QStringLiteral("forceFindingRank"), task.forceFindingResult.rank);
        object.insert(QStringLiteral("forceFindingConstraintRank"), task.forceFindingResult.constraintRank);
        object.insert(QStringLiteral("forceFindingConstraintEquationCount"), task.forceFindingResult.constraintEquationCount);
        object.insert(QStringLiteral("forceFindingMemberElementIds"), intVectorToJson(task.forceFindingResult.memberElementIds));
        object.insert(QStringLiteral("forceFindingMemberTypes"), intVectorToJson(task.forceFindingResult.memberTypes));
        object.insert(QStringLiteral("forceFindingForceModes"), denseMatrixToJson(task.forceFindingResult.forceModes));
        object.insert(QStringLiteral("forceFindingLambdaModes"), denseMatrixToJson(task.forceFindingResult.lambdaModes));
        object.insert(QStringLiteral("forceFindingModeResidualNorms"),
                      denseVectorToJson(task.forceFindingResult.modeResidualNorms));
    }
    object.insert(QStringLiteral("hasFormFindingResult"), task.hasFormFindingResult);
    if (task.hasFormFindingResult) {
        object.insert(QStringLiteral("formFindingResult"),
                      serializeFormFindingResult(task.formFindingResult));
    }
    object.insert(QStringLiteral("hasSelfStressOptimizationResult"), task.hasSelfStressOptimizationResult);
    if (task.hasSelfStressOptimizationResult) {
        object.insert(QStringLiteral("optimizedElementCount"), task.selfStressOptimizationResult.updatedElementCount);
        object.insert(QStringLiteral("convertedType0Count"), task.selfStressOptimizationResult.convertedType0Count);
        object.insert(QStringLiteral("constraintForceNorm"),
                      task.selfStressOptimizationResult.metrics.constraintForceNorm);
        object.insert(QStringLiteral("meanElementForce"),
                      task.selfStressOptimizationResult.metrics.meanElementForce);
        object.insert(QStringLiteral("meanAbsElementForce"),
                      task.selfStressOptimizationResult.metrics.meanAbsElementForce);
        object.insert(QStringLiteral("stdElementForce"),
                      task.selfStressOptimizationResult.metrics.stdElementForce);
        object.insert(QStringLiteral("maxAbsElementForce"),
                      task.selfStressOptimizationResult.metrics.maxAbsElementForce);
        object.insert(QStringLiteral("modeCoefficientNorm"),
                      task.selfStressOptimizationResult.metrics.modeCoefficientNorm);
        object.insert(QStringLiteral("uniformityResidualNorm"),
                      task.selfStressOptimizationResult.metrics.uniformityResidualNorm);
        object.insert(QStringLiteral("positiveForceRatio"),
                      task.selfStressOptimizationResult.metrics.positiveForceRatio);
        object.insert(QStringLiteral("negativeForceNorm"),
                      task.selfStressOptimizationResult.metrics.negativeForceNorm);
        object.insert(QStringLiteral("optimizedMemberElementIds"),
                      intVectorToJson(task.selfStressOptimizationResult.memberElementIds));
        object.insert(QStringLiteral("optimizedCableElementIds"),
                      intVectorToJson(task.selfStressOptimizationResult.cableElementIds));
        object.insert(QStringLiteral("optimizedMemberRoles"),
                      stringVectorToJson(task.selfStressOptimizationResult.memberRoles));
        object.insert(QStringLiteral("optimizedMemberTypes"),
                      intVectorToJson(task.selfStressOptimizationResult.memberTypes));
        object.insert(QStringLiteral("optimizedAlpha"),
                      denseVectorToJson(task.selfStressOptimizationResult.alpha));
        object.insert(QStringLiteral("optimizedMemberForceVector"),
                      denseVectorToJson(task.selfStressOptimizationResult.memberForceVector));
        object.insert(QStringLiteral("optimizedLambdaVector"),
                      denseVectorToJson(task.selfStressOptimizationResult.lambdaVector));
        object.insert(QStringLiteral("designUpdateApplied"),
                      task.selfStressOptimizationResult.designUpdateApplied);
        object.insert(QStringLiteral("designUpdateMessage"),
                      task.selfStressOptimizationResult.designUpdateMessage);
    }
    object.insert(QStringLiteral("hasStabilityResult"), task.hasStabilityResult);
    if (task.hasStabilityResult) {
        object.insert(QStringLiteral("stabilityClassification"), task.stabilityResult.classification);
        object.insert(QStringLiteral("stabilityNullity"), task.stabilityResult.nullity);
        object.insert(QStringLiteral("stabilityMinEigenvalue"), task.stabilityResult.minStabilityEigenvalue);
        object.insert(QStringLiteral("stabilityDofNumber"), task.stabilityResult.dofNumber);
        object.insert(QStringLiteral("stabilityConstraintNumber"), task.stabilityResult.constraintNumber);
        object.insert(QStringLiteral("stabilityUnknownNumber"), task.stabilityResult.unknownNumber);
        object.insert(QStringLiteral("stabilityEigenvalues"), denseVectorToJson(task.stabilityResult.stabilityEigenvalues));
        object.insert(QStringLiteral("stabilityAllEigenvalues"), denseVectorToJson(task.stabilityResult.allStabilityEigenvalues));
        object.insert(QStringLiteral("stabilityEigenResidualNorms"),
                      denseVectorToJson(task.stabilityResult.eigenResidualNorms));
        object.insert(QStringLiteral("stabilityEigenSolverUsed"), task.stabilityResult.eigenSolverUsed);
        object.insert(QStringLiteral("stabilityHasCompleteEigenSpectrum"),
                      task.stabilityResult.hasCompleteEigenSpectrum);
        object.insert(QStringLiteral("stabilityEigenSolveConverged"),
                      task.stabilityResult.eigenSolveConverged);
        object.insert(QStringLiteral("stabilityEigenIterations"), task.stabilityResult.eigenIterations);
        object.insert(QStringLiteral("stabilityConvergedEigenvalueCount"),
                      task.stabilityResult.convergedEigenvalueCount);
        object.insert(QStringLiteral("stabilityModeVectorsReduced"),
                      denseMatrixToJson(task.stabilityResult.modeVectorsReduced));
        object.insert(QStringLiteral("stabilityModeVectors"), denseMatrixToJson(task.stabilityResult.modeVectors));
        object.insert(QStringLiteral("stabilityLagrangeMultipliers"),
                      denseVectorToJson(task.stabilityResult.lagrangeMultipliers));
        object.insert(QStringLiteral("stabilityEquilibriumState"),
                      denseVectorToJson(task.stabilityResult.equilibriumState));
        object.insert(QStringLiteral("stabilityConstraintSpace"),
                      denseMatrixToJson(task.stabilityResult.constraintSpace));
        object.insert(QStringLiteral("stabilityEnergyMatrix"),
                      denseMatrixToJson(task.stabilityResult.energyMatrix));
        object.insert(QStringLiteral("stabilityLagrangianHessian"),
                      denseMatrixToJson(task.stabilityResult.lagrangianHessian));
        object.insert(QStringLiteral("stabilityProjectedEnergyMatrix"),
                      denseMatrixToJson(task.stabilityResult.projectedEnergyMatrix));
        QJsonArray deformedTables;
        for (const auto& table : task.stabilityResult.deformedNodeTables) {
            deformedTables.append(denseMatrixToJson(table));
        }
        object.insert(QStringLiteral("stabilityDeformedNodeTables"), deformedTables);
    }
    object.insert(QStringLiteral("hasTopologyFindingResult"), task.hasTopologyFindingResult);
    if (task.hasTopologyFindingResult) {
        object.insert(QStringLiteral("topologyInitialCandidateCount"), task.topologyFindingResult.initialCandidateCount);
        object.insert(QStringLiteral("topologyGrowthStepCount"), task.topologyFindingResult.growthStepCount);
        object.insert(QStringLiteral("topologyPruneStepCount"), task.topologyFindingResult.pruneStepCount);
        object.insert(QStringLiteral("topologyBaseFullRankElementCount"), task.topologyFindingResult.baseFullRankElementCount);
        object.insert(QStringLiteral("topologyPostFullRankGrowthCount"), task.topologyFindingResult.postFullRankGrowthCount);
        object.insert(QStringLiteral("topologyFinalElementCount"), task.topologyFindingResult.finalElementCount);
        object.insert(QStringLiteral("topologyRoundCount"), task.topologyFindingResult.roundCount);
        object.insert(QStringLiteral("topologyFinalNullity"), task.topologyFindingResult.finalNullity);
        object.insert(QStringLiteral("topologyFinalEigenvalueSum"), task.topologyFindingResult.finalEigenvalueSum);
        object.insert(QStringLiteral("topologyFinalMinEigenvalue"), task.topologyFindingResult.finalMinEigenvalue);
        object.insert(QStringLiteral("topologyFinalPositiveForceRatio"), task.topologyFindingResult.finalPositiveForceRatio);
        object.insert(QStringLiteral("topologyFinalHasSelfStress"), task.topologyFindingResult.finalHasSelfStress);
        object.insert(QStringLiteral("topologyFinalAllMemberForcesNonzero"), task.topologyFindingResult.finalAllMemberForcesNonzero);
        object.insert(QStringLiteral("topologyRuntimeMessage"), task.topologyFindingResult.runtimeMessage);
        object.insert(QStringLiteral("topologyFinalSelfStressCount"), task.topologyFindingResult.finalSelfStressCount);
        object.insert(QStringLiteral("topologyFinalMechanismCount"), task.topologyFindingResult.finalMechanismCount);
        object.insert(QStringLiteral("topologyFinalMinPrestressStiffness"), task.topologyFindingResult.finalMinPrestressStiffness);
        object.insert(QStringLiteral("topologyFinalForceRatio"), task.topologyFindingResult.finalForceRatio);
        object.insert(QStringLiteral("topologyFinalDirectionCoverage"), task.topologyFindingResult.finalDirectionCoverage);
        object.insert(QStringLiteral("topologyFinalDirectionUniformity"), task.topologyFindingResult.finalDirectionUniformity);
        object.insert(QStringLiteral("topologyFinalTotalLength"), task.topologyFindingResult.finalTotalLength);
        object.insert(QStringLiteral("topologyStabilityCutCount"), task.topologyFindingResult.stabilityCutCount);
        object.insert(QStringLiteral("topologySearchMethod"), task.topologyFindingResult.searchMethod);
        object.insert(QStringLiteral("topologyElapsedSeconds"), task.topologyFindingResult.elapsedSeconds);
        object.insert(QStringLiteral("topologySymmetryOrder"), task.topologyFindingResult.symmetryOrder);
        object.insert(QStringLiteral("topologySymmetryDescription"), task.topologyFindingResult.symmetryDescription);
        object.insert(QStringLiteral("topologyDesignGroupCount"), task.topologyFindingResult.designGroupCount);
        object.insert(QStringLiteral("topologyFixedStrutCount"), task.topologyFindingResult.fixedStrutCount);
        object.insert(QStringLiteral("topologyFixedCableCount"), task.topologyFindingResult.fixedCableCount);

        QJsonArray candidates;
        for (const auto& entry : task.topologyFindingResult.candidateEdgeTable) {
            QJsonObject candidateObject;
            candidateObject.insert(QStringLiteral("candidateIndex"), entry.candidateIndex);
            candidateObject.insert(QStringLiteral("elementId"), entry.elementId);
            candidateObject.insert(QStringLiteral("selected"), entry.selected);
            QJsonArray subnodeIds;
            subnodeIds.append(entry.subnodeIds[0]);
            subnodeIds.append(entry.subnodeIds[1]);
            candidateObject.insert(QStringLiteral("subnodeIds"), subnodeIds);
            QJsonArray ownerNodeIds;
            ownerNodeIds.append(entry.ownerNodeIds[0]);
            ownerNodeIds.append(entry.ownerNodeIds[1]);
            candidateObject.insert(QStringLiteral("ownerNodeIds"), ownerNodeIds);
            QJsonArray points;
            for (const auto& point : entry.points) {
                QJsonArray pointArray;
                pointArray.append(point(0));
                pointArray.append(point(1));
                pointArray.append(point(2));
                points.append(pointArray);
            }
            candidateObject.insert(QStringLiteral("points"), points);
            candidates.append(candidateObject);
        }
        object.insert(QStringLiteral("topologyCandidateEdgeTable"), candidates);

        auto serializeHistory = [](const std::vector<gt::analysis::TopologyHistoryRecord>& history) {
            QJsonArray array;
            for (const auto& record : history) {
                QJsonObject item;
                item.insert(QStringLiteral("phase"), record.phase);
                item.insert(QStringLiteral("groupKind"), record.groupKind);
                item.insert(QStringLiteral("group"), record.group);
                item.insert(QStringLiteral("stepIndex"), record.stepIndex);
                item.insert(QStringLiteral("addedCandidateIndex"), record.addedCandidateIndex);
                item.insert(QStringLiteral("addedElementId"), record.addedElementId);
                item.insert(QStringLiteral("removedCandidateIndex"), record.removedCandidateIndex);
                item.insert(QStringLiteral("removedElementId"), record.removedElementId);
                item.insert(QStringLiteral("elementCount"), record.elementCount);
                item.insert(QStringLiteral("allMemberForcesNonzero"), record.allMemberForcesNonzero);
                item.insert(QStringLiteral("hasSelfStress"), record.hasSelfStress);
                item.insert(QStringLiteral("stable"), record.stable);
                item.insert(QStringLiteral("nullity"), record.nullity);
                item.insert(QStringLiteral("eigenvalueSum"), record.eigenvalueSum);
                item.insert(QStringLiteral("minEigenvalue"), record.minEigenvalue);
                item.insert(QStringLiteral("minPositiveEigenvalue"), record.minPositiveEigenvalue);
                item.insert(QStringLiteral("totalElementEnergy"), record.totalElementEnergy);
                item.insert(QStringLiteral("pruneObjectiveValue"), record.pruneObjectiveValue);
                item.insert(QStringLiteral("forceUniformityMetric"), record.forceUniformityMetric);
                item.insert(QStringLiteral("maxForceDeviation"), record.maxForceDeviation);
                item.insert(QStringLiteral("positiveForceRatio"), record.positiveForceRatio);
                item.insert(QStringLiteral("activeCandidateIndices"), intVectorToJson(record.activeCandidateIndices));
                item.insert(QStringLiteral("compressedCandidateIndices"), intVectorToJson(record.compressedCandidateIndices));
                item.insert(QStringLiteral("candidateRank"), record.candidateRank);
                item.insert(QStringLiteral("adopted"), record.adopted);
                array.append(item);
            }
            return array;
        };
        object.insert(QStringLiteral("topologyHistory"), serializeHistory(task.topologyFindingResult.history));
        object.insert(QStringLiteral("topologyGrowthHistory"), serializeHistory(task.topologyFindingResult.growthHistory));
        object.insert(QStringLiteral("topologyPruneHistory"), serializeHistory(task.topologyFindingResult.pruneHistory));

        QJsonObject forceSummary;
        forceSummary.insert(QStringLiteral("nullity"), task.topologyFindingResult.finalForceFinding.nullity);
        forceSummary.insert(QStringLiteral("rank"), task.topologyFindingResult.finalForceFinding.rank);
        forceSummary.insert(QStringLiteral("hasSelfStress"), task.topologyFindingResult.finalForceFinding.hasSelfStress);
        object.insert(QStringLiteral("topologyFinalForceFinding"), forceSummary);

        QJsonObject optSummary;
        optSummary.insert(QStringLiteral("updatedElementCount"), task.topologyFindingResult.finalForceOptimization.updatedElementCount);
        optSummary.insert(QStringLiteral("convertedType0Count"), task.topologyFindingResult.finalForceOptimization.convertedType0Count);
        optSummary.insert(QStringLiteral("positiveForceRatio"), task.topologyFindingResult.finalForceOptimization.positiveForceRatio);
        optSummary.insert(QStringLiteral("maxAbsElementForce"), task.topologyFindingResult.finalForceOptimization.maxAbsElementForce);
        optSummary.insert(QStringLiteral("constraintForceNorm"), task.topologyFindingResult.finalForceOptimization.constraintForceNorm);
        object.insert(QStringLiteral("topologyFinalForceOptimization"), optSummary);

        QJsonObject stabilitySummary;
        stabilitySummary.insert(QStringLiteral("eigenvalueSum"), task.topologyFindingResult.finalStability.eigenvalueSum);
        stabilitySummary.insert(QStringLiteral("minEigenvalue"), task.topologyFindingResult.finalStability.minEigenvalue);
        stabilitySummary.insert(QStringLiteral("classification"), task.topologyFindingResult.finalStability.classification);
        object.insert(QStringLiteral("topologyFinalStability"), stabilitySummary);
    }
    return object;
}

gt::design::ParameterDesignTask deserializeParameterDesignTask(const QJsonObject& object) {
      gt::design::ParameterDesignTask task;
    task.id = object.value(QStringLiteral("id")).toInt();
    task.typeKey = object.value(QStringLiteral("typeKey")).toString(task.typeKey);
    task.stepKey = object.value(QStringLiteral("stepKey")).toString(task.stepKey);
    task.name = object.value(QStringLiteral("name")).toString(task.name);
    task.formFindingOptions = deserializeFormFindingOptions(object.value(QStringLiteral("formFindingOptions")).toObject());
    task.selfStressOptimizationOptions =
        deserializeSelfStressOptimizationOptions(object.value(QStringLiteral("selfStressOptimizationOptions")).toObject());
    task.stabilityOptions =
        deserializeStabilityAnalysisOptions(object.value(QStringLiteral("stabilityOptions")).toObject());
    task.topologyFindingOptions = gt::design::defaultTopologyFindingTaskOptions();
    const QJsonObject topologyOptions = object.value(QStringLiteral("topologyFindingOptions")).toObject();
    if (!topologyOptions.isEmpty()) {
        // Options of the former growth/prune search (weights, form-finding settings, replacement
        // rounds) no longer exist and are ignored.
        gt::analysis::TopologyFindingOptions& topology = task.topologyFindingOptions;
        const auto readDouble = [&topologyOptions](const char* key, double fallback) {
            return topologyOptions.value(QLatin1String(key)).toDouble(fallback);
        };
        topology.candidateElementEA = readDouble("candidateElementEA", topology.candidateElementEA);
        topology.targetElementForce = readDouble("targetElementForce", topology.targetElementForce);
        topology.maxForceRatio = readDouble("maxForceRatio", topology.maxForceRatio);
        topology.lengthPenaltyWeight = readDouble("lengthPenaltyWeight", topology.lengthPenaltyWeight);
        topology.allowStrutMembers =
            topologyOptions.value(QStringLiteral("allowStrutMembers")).toBool(topology.allowStrutMembers);
        topology.strutCostFactor = readDouble("strutCostFactor", topology.strutCostFactor);
        topology.useSupportReactions =
            topologyOptions.value(QStringLiteral("useSupportReactions")).toBool(topology.useSupportReactions);
        topology.keepExistingStruts =
            topologyOptions.value(QStringLiteral("keepExistingStruts")).toBool(topology.keepExistingStruts);
        topology.keepExistingCables =
            topologyOptions.value(QStringLiteral("keepExistingCables")).toBool(topology.keepExistingCables);
        topology.maxCandidatesPerAnchor =
            topologyOptions.value(QStringLiteral("maxCandidatesPerAnchor")).toInt(topology.maxCandidatesPerAnchor);
        topology.symmetry = topologyOptions.value(QStringLiteral("symmetry")).toString(topology.symmetry);
        topology.symmetryTolerance = readDouble("symmetryTolerance", topology.symmetryTolerance);
        topology.mipTimeLimitSeconds = readDouble("mipTimeLimitSeconds", topology.mipTimeLimitSeconds);
        topology.objectiveCost = topologyOptions.value(QStringLiteral("objectiveCost")).toBool(topology.objectiveCost);
        topology.objectiveForceUniformity =
            topologyOptions.value(QStringLiteral("objectiveForceUniformity")).toBool(topology.objectiveForceUniformity);
        topology.objectiveDirectionUniformity = topologyOptions.value(QStringLiteral("objectiveDirectionUniformity")).toBool(topology.objectiveDirectionUniformity);
        topology.objectiveCostWeight = readDouble("objectiveCostWeight", topology.objectiveCostWeight);
        topology.objectiveForceUniformityWeight = readDouble("objectiveForceUniformityWeight", topology.objectiveForceUniformityWeight);
        topology.objectiveDirectionUniformityWeight = readDouble("objectiveDirectionUniformityWeight", topology.objectiveDirectionUniformityWeight);
        topology.stabilityMargin = readDouble("stabilityMargin", topology.stabilityMargin);
        topology.forceFindingSingularTolerance =
            readDouble("forceFindingSingularTolerance", topology.forceFindingSingularTolerance);
        topology.nonzeroForceTolerance = readDouble("nonzeroForceTolerance", topology.nonzeroForceTolerance);
        topology.stabilityEigenvalueTolerance =
            readDouble("stabilityEigenvalueTolerance", topology.stabilityEigenvalueTolerance);
        topology.collisionTolerance = readDouble("collisionTolerance", topology.collisionTolerance);
        topology.enableCollisionFilter =
            topologyOptions.value(QStringLiteral("enableCollisionFilter")).toBool(topology.enableCollisionFilter);
    }
    task.forceFindingOptions = gt::design::defaultForceFindingOptions();
    task.forceFindingOptions.singularTolerance =
        object.value(QStringLiteral("forceFindingSingularTolerance")).toDouble(task.forceFindingOptions.singularTolerance);
    task.forceFindingOptions.precisionDigits =
        object.value(QStringLiteral("forceFindingPrecisionDigits")).toInt(task.forceFindingOptions.precisionDigits);
    task.forceFindingOptions.modeNormalization =
        object.value(QStringLiteral("forceFindingModeNormalization")).toString(task.forceFindingOptions.modeNormalization);
    task.forceFindingOptions.useElementGroups =
        object.value(QStringLiteral("forceFindingUseElementGroups")).toBool(task.forceFindingOptions.useElementGroups);
    task.convertType0AfterSolve = object.value(QStringLiteral("convertType0AfterSolve")).toBool(task.convertType0AfterSolve);
    task.useCasadi = object.value(QStringLiteral("useCasadi")).toBool(task.useCasadi);
    task.runtimeStatus = object.value(QStringLiteral("runtimeStatus")).toString(QStringLiteral("pending"));
    task.runtimeMessage = object.value(QStringLiteral("runtimeMessage")).toString();
    task.hasInitialLagrangeResult =
        object.value(QStringLiteral("hasInitialLagrangeResult")).toBool(false);
    if (task.hasInitialLagrangeResult) {
        task.initialLagrangeState =
            denseVectorFromJson(object.value(QStringLiteral("initialLagrangeState")));
        task.initialLagrangeMultipliers =
            denseVectorFromJson(object.value(QStringLiteral("initialLagrangeMultipliers")));
        task.initialLagrangeConstraintRank =
            object.value(QStringLiteral("initialLagrangeConstraintRank")).toInt();
        task.initialLagrangeConstraintCount =
            object.value(QStringLiteral("initialLagrangeConstraintCount")).toInt();
        task.initialLagrangeRelativeResidual =
            object.value(QStringLiteral("initialLagrangeRelativeResidual")).toDouble(0.0);
        task.initialLagrangeNorm =
            object.value(QStringLiteral("initialLagrangeNorm")).toDouble(0.0);
    }
    task.hasForceFindingResult = object.value(QStringLiteral("hasForceFindingResult")).toBool(false);
    if (task.hasForceFindingResult) {
        task.forceFindingResult.nullity = object.value(QStringLiteral("forceFindingNullity")).toInt();
        task.forceFindingResult.hasSelfStress =
            object.value(QStringLiteral("forceFindingHasSelfStress")).toBool(false);
        task.forceFindingResult.memberCount =
            object.value(QStringLiteral("forceFindingMemberCount")).toInt();
        task.forceFindingResult.effectiveMemberCount =
            object.value(QStringLiteral("forceFindingEffectiveMemberCount")).toInt();
        task.forceFindingResult.rank =
            object.value(QStringLiteral("forceFindingRank")).toInt();
        task.forceFindingResult.constraintRank =
            object.value(QStringLiteral("forceFindingConstraintRank")).toInt();
        task.forceFindingResult.constraintEquationCount =
            object.value(QStringLiteral("forceFindingConstraintEquationCount")).toInt();
        task.forceFindingResult.memberElementIds =
            intVectorFromJson(object.value(QStringLiteral("forceFindingMemberElementIds")));
        task.forceFindingResult.memberTypes =
            intVectorFromJson(object.value(QStringLiteral("forceFindingMemberTypes")));
        task.forceFindingResult.forceModes =
            denseMatrixFromJson(object.value(QStringLiteral("forceFindingForceModes")));
        task.forceFindingResult.lambdaModes =
            denseMatrixFromJson(object.value(QStringLiteral("forceFindingLambdaModes")));
        task.forceFindingResult.modeResidualNorms =
            denseVectorFromJson(object.value(QStringLiteral("forceFindingModeResidualNorms")));
    }
    task.hasFormFindingResult = object.value(QStringLiteral("hasFormFindingResult")).toBool(false);
    if (task.hasFormFindingResult) {
        if (object.contains(QStringLiteral("formFindingResult"))) {
            task.formFindingResult =
                deserializeFormFindingResult(object.value(QStringLiteral("formFindingResult")).toObject());
        } else {
            task.formFindingResult.dofNumber = object.value(QStringLiteral("dofNumber")).toInt();
            task.formFindingResult.constraintNumber = object.value(QStringLiteral("constraintNumber")).toInt();
            task.formFindingResult.unknownNumber = object.value(QStringLiteral("unknownNumber")).toInt();
            task.formFindingResult.elementForces =
                doubleVectorFromJson(object.value(QStringLiteral("elementForces")));
            task.formFindingResult.residual = gt::math::buildZeroVector(1);
            if (task.formFindingResult.residual.size() > 0) {
                task.formFindingResult.residual(0) = object.value(QStringLiteral("residualNorm")).toDouble(0.0);
            }
        }
    }
    task.hasSelfStressOptimizationResult =
        object.value(QStringLiteral("hasSelfStressOptimizationResult")).toBool(false);
    if (task.hasSelfStressOptimizationResult) {
        task.selfStressOptimizationResult.updatedElementCount =
            object.value(QStringLiteral("optimizedElementCount")).toInt();
        task.selfStressOptimizationResult.convertedType0Count =
            object.value(QStringLiteral("convertedType0Count")).toInt();
        task.selfStressOptimizationResult.metrics.constraintForceNorm =
            object.value(QStringLiteral("constraintForceNorm")).toDouble(0.0);
        task.selfStressOptimizationResult.metrics.meanElementForce =
            object.value(QStringLiteral("meanElementForce")).toDouble(0.0);
        task.selfStressOptimizationResult.metrics.meanAbsElementForce =
            object.value(QStringLiteral("meanAbsElementForce")).toDouble(0.0);
        task.selfStressOptimizationResult.metrics.stdElementForce =
            object.value(QStringLiteral("stdElementForce")).toDouble(0.0);
        task.selfStressOptimizationResult.metrics.maxAbsElementForce =
            object.value(QStringLiteral("maxAbsElementForce")).toDouble(0.0);
        task.selfStressOptimizationResult.metrics.modeCoefficientNorm =
            object.value(QStringLiteral("modeCoefficientNorm")).toDouble(0.0);
        task.selfStressOptimizationResult.metrics.uniformityResidualNorm =
            object.value(QStringLiteral("uniformityResidualNorm")).toDouble(0.0);
        task.selfStressOptimizationResult.metrics.positiveForceRatio =
            object.value(QStringLiteral("positiveForceRatio")).toDouble(0.0);
        task.selfStressOptimizationResult.metrics.negativeForceNorm =
            object.value(QStringLiteral("negativeForceNorm")).toDouble(0.0);
        task.selfStressOptimizationResult.memberElementIds =
            intVectorFromJson(object.value(QStringLiteral("optimizedMemberElementIds")));
        task.selfStressOptimizationResult.cableElementIds =
            intVectorFromJson(object.value(QStringLiteral("optimizedCableElementIds")));
        task.selfStressOptimizationResult.memberRoles =
            stringVectorFromJson(object.value(QStringLiteral("optimizedMemberRoles")));
        task.selfStressOptimizationResult.memberTypes =
            intVectorFromJson(object.value(QStringLiteral("optimizedMemberTypes")));
        task.selfStressOptimizationResult.alpha =
            denseVectorFromJson(object.value(QStringLiteral("optimizedAlpha")));
        task.selfStressOptimizationResult.memberForceVector =
            denseVectorFromJson(object.value(QStringLiteral("optimizedMemberForceVector")));
        task.selfStressOptimizationResult.lambdaVector =
            denseVectorFromJson(object.value(QStringLiteral("optimizedLambdaVector")));
        task.selfStressOptimizationResult.designUpdateApplied =
            object.value(QStringLiteral("designUpdateApplied")).toBool(false);
        task.selfStressOptimizationResult.designUpdateMessage =
            object.value(QStringLiteral("designUpdateMessage")).toString();
    }
    task.hasStabilityResult = object.value(QStringLiteral("hasStabilityResult")).toBool(false);
    if (task.hasStabilityResult) {
        task.stabilityResult.classification =
            object.value(QStringLiteral("stabilityClassification")).toString(task.stabilityResult.classification);
        task.stabilityResult.nullity = object.value(QStringLiteral("stabilityNullity")).toInt();
        task.stabilityResult.minStabilityEigenvalue =
            object.value(QStringLiteral("stabilityMinEigenvalue")).toDouble(
                task.stabilityResult.minStabilityEigenvalue);
        task.stabilityResult.dofNumber =
            object.value(QStringLiteral("stabilityDofNumber")).toInt();
        task.stabilityResult.constraintNumber =
            object.value(QStringLiteral("stabilityConstraintNumber")).toInt();
        task.stabilityResult.unknownNumber =
            object.value(QStringLiteral("stabilityUnknownNumber")).toInt();
        task.stabilityResult.stabilityEigenvalues =
            denseVectorFromJson(object.value(QStringLiteral("stabilityEigenvalues")));
        task.stabilityResult.allStabilityEigenvalues =
            denseVectorFromJson(object.value(QStringLiteral("stabilityAllEigenvalues")));
        task.stabilityResult.eigenResidualNorms =
            denseVectorFromJson(object.value(QStringLiteral("stabilityEigenResidualNorms")));
        task.stabilityResult.eigenSolverUsed =
            object.value(QStringLiteral("stabilityEigenSolverUsed")).toString(task.stabilityResult.eigenSolverUsed);
        task.stabilityResult.hasCompleteEigenSpectrum =
            object.value(QStringLiteral("stabilityHasCompleteEigenSpectrum"))
                .toBool(task.stabilityResult.allStabilityEigenvalues.size() > 0);
        task.stabilityResult.eigenSolveConverged =
            object.value(QStringLiteral("stabilityEigenSolveConverged")).toBool(task.stabilityResult.hasCompleteEigenSpectrum);
        task.stabilityResult.eigenIterations =
            object.value(QStringLiteral("stabilityEigenIterations")).toInt(task.stabilityResult.eigenIterations);
        task.stabilityResult.convergedEigenvalueCount =
            object.value(QStringLiteral("stabilityConvergedEigenvalueCount")).toInt(task.stabilityResult.convergedEigenvalueCount);
        task.stabilityResult.modeVectorsReduced =
            denseMatrixFromJson(object.value(QStringLiteral("stabilityModeVectorsReduced")));
        task.stabilityResult.modeVectors =
            denseMatrixFromJson(object.value(QStringLiteral("stabilityModeVectors")));
        task.stabilityResult.lagrangeMultipliers =
            denseVectorFromJson(object.value(QStringLiteral("stabilityLagrangeMultipliers")));
        task.stabilityResult.equilibriumState =
            denseVectorFromJson(object.value(QStringLiteral("stabilityEquilibriumState")));
        task.stabilityResult.constraintSpace =
            denseMatrixFromJson(object.value(QStringLiteral("stabilityConstraintSpace")));
        task.stabilityResult.energyMatrix =
            denseMatrixFromJson(object.value(QStringLiteral("stabilityEnergyMatrix")));
        task.stabilityResult.lagrangianHessian =
            denseMatrixFromJson(object.value(QStringLiteral("stabilityLagrangianHessian")));
        task.stabilityResult.projectedEnergyMatrix =
            denseMatrixFromJson(object.value(QStringLiteral("stabilityProjectedEnergyMatrix")));
        const QJsonArray deformedTables = object.value(QStringLiteral("stabilityDeformedNodeTables")).toArray();
        task.stabilityResult.deformedNodeTables.clear();
        task.stabilityResult.deformedNodeTables.reserve(static_cast<std::size_t>(deformedTables.size()));
        for (const QJsonValue& entry : deformedTables) {
            task.stabilityResult.deformedNodeTables.push_back(denseMatrixFromJson(entry));
        }
    }
    task.hasTopologyFindingResult = object.value(QStringLiteral("hasTopologyFindingResult")).toBool(false);
    if (task.hasTopologyFindingResult) {
        task.topologyFindingResult.options = task.topologyFindingOptions;
        task.topologyFindingResult.initialCandidateCount = object.value(QStringLiteral("topologyInitialCandidateCount")).toInt();
        task.topologyFindingResult.growthStepCount = object.value(QStringLiteral("topologyGrowthStepCount")).toInt();
        task.topologyFindingResult.pruneStepCount = object.value(QStringLiteral("topologyPruneStepCount")).toInt();
        task.topologyFindingResult.baseFullRankElementCount = object.value(QStringLiteral("topologyBaseFullRankElementCount")).toInt();
        task.topologyFindingResult.postFullRankGrowthCount = object.value(QStringLiteral("topologyPostFullRankGrowthCount")).toInt();
        task.topologyFindingResult.finalElementCount = object.value(QStringLiteral("topologyFinalElementCount")).toInt();
        task.topologyFindingResult.roundCount = object.value(QStringLiteral("topologyRoundCount")).toInt();
        task.topologyFindingResult.finalNullity = object.value(QStringLiteral("topologyFinalNullity")).toInt();
        task.topologyFindingResult.finalEigenvalueSum = object.value(QStringLiteral("topologyFinalEigenvalueSum")).toDouble();
        task.topologyFindingResult.finalMinEigenvalue = object.value(QStringLiteral("topologyFinalMinEigenvalue")).toDouble();
        task.topologyFindingResult.finalPositiveForceRatio = object.value(QStringLiteral("topologyFinalPositiveForceRatio")).toDouble();
        task.topologyFindingResult.finalHasSelfStress = object.value(QStringLiteral("topologyFinalHasSelfStress")).toBool(false);
        task.topologyFindingResult.finalAllMemberForcesNonzero = object.value(QStringLiteral("topologyFinalAllMemberForcesNonzero")).toBool(false);
        task.topologyFindingResult.runtimeMessage = object.value(QStringLiteral("topologyRuntimeMessage")).toString();
        const double nan = std::numeric_limits<double>::quiet_NaN();
        task.topologyFindingResult.finalSelfStressCount = object.value(QStringLiteral("topologyFinalSelfStressCount")).toInt();
        task.topologyFindingResult.finalMechanismCount = object.value(QStringLiteral("topologyFinalMechanismCount")).toInt();
        task.topologyFindingResult.finalMinPrestressStiffness =
            object.value(QStringLiteral("topologyFinalMinPrestressStiffness")).toDouble(nan);
        task.topologyFindingResult.finalForceRatio = object.value(QStringLiteral("topologyFinalForceRatio")).toDouble(nan);
        task.topologyFindingResult.finalDirectionCoverage =
            object.value(QStringLiteral("topologyFinalDirectionCoverage")).toDouble(nan);
        task.topologyFindingResult.finalDirectionUniformity =
            object.value(QStringLiteral("topologyFinalDirectionUniformity")).toDouble(nan);
        task.topologyFindingResult.finalTotalLength = object.value(QStringLiteral("topologyFinalTotalLength")).toDouble(nan);
        task.topologyFindingResult.stabilityCutCount = object.value(QStringLiteral("topologyStabilityCutCount")).toInt();
        task.topologyFindingResult.searchMethod = object.value(QStringLiteral("topologySearchMethod")).toString();
        task.topologyFindingResult.elapsedSeconds = object.value(QStringLiteral("topologyElapsedSeconds")).toDouble();
        task.topologyFindingResult.symmetryOrder = object.value(QStringLiteral("topologySymmetryOrder")).toInt(1);
        task.topologyFindingResult.symmetryDescription =
            object.value(QStringLiteral("topologySymmetryDescription")).toString();
        task.topologyFindingResult.designGroupCount = object.value(QStringLiteral("topologyDesignGroupCount")).toInt();
        task.topologyFindingResult.fixedStrutCount = object.value(QStringLiteral("topologyFixedStrutCount")).toInt();
        task.topologyFindingResult.fixedCableCount = object.value(QStringLiteral("topologyFixedCableCount")).toInt();

        const QJsonArray candidates = object.value(QStringLiteral("topologyCandidateEdgeTable")).toArray();
        task.topologyFindingResult.candidateEdgeTable.reserve(static_cast<std::size_t>(candidates.size()));
        for (const QJsonValue& value : candidates) {
            const QJsonObject candidateObject = value.toObject();
            gt::analysis::TopologyCandidateEdge entry;
            entry.candidateIndex = candidateObject.value(QStringLiteral("candidateIndex")).toInt();
            entry.elementId = candidateObject.value(QStringLiteral("elementId")).toInt();
            entry.selected = candidateObject.value(QStringLiteral("selected")).toBool(false);
            const QJsonArray subnodeIds = candidateObject.value(QStringLiteral("subnodeIds")).toArray();
            if (subnodeIds.size() >= 2) {
                entry.subnodeIds[0] = subnodeIds.at(0).toInt();
                entry.subnodeIds[1] = subnodeIds.at(1).toInt();
            }
            const QJsonArray ownerNodeIds = candidateObject.value(QStringLiteral("ownerNodeIds")).toArray();
            if (ownerNodeIds.size() >= 2) {
                entry.ownerNodeIds[0] = ownerNodeIds.at(0).toInt();
                entry.ownerNodeIds[1] = ownerNodeIds.at(1).toInt();
            }
            const QJsonArray points = candidateObject.value(QStringLiteral("points")).toArray();
            for (int idx = 0; idx < points.size() && idx < 2; ++idx) {
                const QJsonArray pointArray = points.at(idx).toArray();
                if (pointArray.size() >= 3) {
                    entry.points[static_cast<std::size_t>(idx)] =
                        gt::math::Vector3(pointArray.at(0).toDouble(),
                                          pointArray.at(1).toDouble(),
                                          pointArray.at(2).toDouble());
                }
            }
            task.topologyFindingResult.candidateEdgeTable.push_back(entry);
        }

        auto deserializeHistory =
            [](const QJsonArray& array) {
                std::vector<gt::analysis::TopologyHistoryRecord> history;
                history.reserve(static_cast<std::size_t>(array.size()));
                for (const QJsonValue& value : array) {
                    const QJsonObject item = value.toObject();
                    gt::analysis::TopologyHistoryRecord record;
                    record.phase = item.value(QStringLiteral("phase")).toString();
                    record.groupKind = item.value(QStringLiteral("groupKind")).toString();
                    record.group = item.value(QStringLiteral("group")).toInt();
                    record.stepIndex = item.value(QStringLiteral("stepIndex")).toInt();
                    record.addedCandidateIndex = item.value(QStringLiteral("addedCandidateIndex")).toInt();
                    record.addedElementId = item.value(QStringLiteral("addedElementId")).toInt();
                    record.removedCandidateIndex = item.value(QStringLiteral("removedCandidateIndex")).toInt();
                    record.removedElementId = item.value(QStringLiteral("removedElementId")).toInt();
                    record.elementCount = item.value(QStringLiteral("elementCount")).toInt();
                    record.allMemberForcesNonzero = item.value(QStringLiteral("allMemberForcesNonzero")).toBool(false);
                    record.hasSelfStress = item.value(QStringLiteral("hasSelfStress")).toBool(false);
                    record.stable = item.value(QStringLiteral("stable")).toBool(false);
                    record.nullity = item.value(QStringLiteral("nullity")).toInt();
                    record.eigenvalueSum = item.value(QStringLiteral("eigenvalueSum")).toDouble();
                    record.minEigenvalue = item.value(QStringLiteral("minEigenvalue")).toDouble();
                    record.minPositiveEigenvalue = item.value(QStringLiteral("minPositiveEigenvalue")).toDouble();
                    record.totalElementEnergy = item.value(QStringLiteral("totalElementEnergy")).toDouble();
                    record.pruneObjectiveValue = item.value(QStringLiteral("pruneObjectiveValue")).toDouble();
                    record.forceUniformityMetric = item.value(QStringLiteral("forceUniformityMetric")).toDouble();
                    record.maxForceDeviation = item.value(QStringLiteral("maxForceDeviation")).toDouble();
                    record.positiveForceRatio = item.value(QStringLiteral("positiveForceRatio")).toDouble();
                    record.activeCandidateIndices =
                        intVectorFromJson(item.value(QStringLiteral("activeCandidateIndices")));
                    record.compressedCandidateIndices =
                        intVectorFromJson(item.value(QStringLiteral("compressedCandidateIndices")));
                    record.candidateRank = item.value(QStringLiteral("candidateRank")).toInt();
                    record.adopted = item.value(QStringLiteral("adopted")).toBool(false);
                    history.push_back(record);
                }
                return history;
            };
        task.topologyFindingResult.history =
            deserializeHistory(object.value(QStringLiteral("topologyHistory")).toArray());
        task.topologyFindingResult.growthHistory =
            deserializeHistory(object.value(QStringLiteral("topologyGrowthHistory")).toArray());
        task.topologyFindingResult.pruneHistory =
            deserializeHistory(object.value(QStringLiteral("topologyPruneHistory")).toArray());

        const QJsonObject forceSummary = object.value(QStringLiteral("topologyFinalForceFinding")).toObject();
        task.topologyFindingResult.finalForceFinding.nullity = forceSummary.value(QStringLiteral("nullity")).toInt();
        task.topologyFindingResult.finalForceFinding.rank = forceSummary.value(QStringLiteral("rank")).toInt();
        task.topologyFindingResult.finalForceFinding.hasSelfStress =
            forceSummary.value(QStringLiteral("hasSelfStress")).toBool(false);

        const QJsonObject optSummary = object.value(QStringLiteral("topologyFinalForceOptimization")).toObject();
        task.topologyFindingResult.finalForceOptimization.updatedElementCount =
            optSummary.value(QStringLiteral("updatedElementCount")).toInt();
        task.topologyFindingResult.finalForceOptimization.convertedType0Count =
            optSummary.value(QStringLiteral("convertedType0Count")).toInt();
        task.topologyFindingResult.finalForceOptimization.positiveForceRatio =
            optSummary.value(QStringLiteral("positiveForceRatio")).toDouble();
        task.topologyFindingResult.finalForceOptimization.maxAbsElementForce =
            optSummary.value(QStringLiteral("maxAbsElementForce")).toDouble();
        task.topologyFindingResult.finalForceOptimization.constraintForceNorm =
            optSummary.value(QStringLiteral("constraintForceNorm")).toDouble();

        const QJsonObject stabilitySummary = object.value(QStringLiteral("topologyFinalStability")).toObject();
        task.topologyFindingResult.finalStability.eigenvalueSum =
            stabilitySummary.value(QStringLiteral("eigenvalueSum")).toDouble();
        task.topologyFindingResult.finalStability.minEigenvalue =
            stabilitySummary.value(QStringLiteral("minEigenvalue")).toDouble();
        task.topologyFindingResult.finalStability.classification =
            stabilitySummary.value(QStringLiteral("classification")).toString();
    }
      return task;
}

} // namespace

namespace gt::io {

QJsonObject ProjectFileService::modelObject(const gt::model::GuiModel& model) { return serializeGuiModelObject(model); }

QJsonObject ProjectFileService::formFindingResultObject(const gt::analysis::FormFindingResult& result) {
    return serializeFormFindingResult(result);
}

gt::analysis::FormFindingResult ProjectFileService::loadFormFindingResultObject(const QJsonObject& object) {
    return deserializeFormFindingResult(object);
}
bool ProjectFileService::loadModelObject(const QJsonObject& object, gt::model::GuiModel& model, QString* error) { return deserializeGuiModelObject(object,model,error); }

bool ProjectFileService::saveGuiModel(const QString& filePath,
                                      const gt::model::GuiModel& guiModel,
                                      QString* errorMessage) {
    QJsonObject root;
    root.insert(QStringLiteral("format"), QStringLiteral("general-tensegrity-native"));
    root.insert(QStringLiteral("version"), 1);
    const QJsonObject modelObject = serializeGuiModelObject(guiModel);
    for (auto it = modelObject.begin(); it != modelObject.end(); ++it) {
        root.insert(it.key(), it.value());
    }
    root.insert(QStringLiteral("modellingGroundContact"),
                groundContactOptionsToJson(guiModel.groundContactOptions()));

    return writeProjectJsonFile(filePath, QJsonDocument(root), errorMessage);
}

bool ProjectFileService::loadGuiModel(const QString& filePath,
                                      gt::model::GuiModel& guiModel,
                                      QString* errorMessage) {
    return loadGuiModel(filePath, guiModel, errorMessage, {});
}

bool ProjectFileService::loadGuiModel(const QString& filePath,
                                      gt::model::GuiModel& guiModel,
                                      QString* errorMessage,
                                      ProjectLoadProgressCallback progressCallback) {
    QJsonDocument document;
    if (!readProjectJsonFile(filePath, &document, errorMessage, progressCallback)) {
        return false;
    }

    reportProgress(progressCallback, 45, 100, QStringLiteral("Restoring model data..."));
    const QJsonObject root = document.object();
    if (root.value(QStringLiteral("format")).toString() != QStringLiteral("general-tensegrity-native")) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Unsupported project format.");
        }
        return false;
    }

    // A `.cgcs` file can be either a standalone model export or a full project workspace.
    // When a workspace file is imported as a model, prefer the modelling model and fall back
    // to the designed model only if the modelling branch is absent.
    const QJsonObject modellingObject = root.value(QStringLiteral("modellingModel")).toObject();
    if (!modellingObject.isEmpty()) {
        const bool ok = deserializeGuiModelObject(modellingObject, guiModel, errorMessage);
        if (ok) {
            applyLegacyModellingGroundContact(root, guiModel);
            reportProgress(progressCallback, 100, 100, QStringLiteral("Model loaded."));
        }
        return ok;
    }

    const QJsonObject designedObject = root.value(QStringLiteral("designedModel")).toObject();
    if (designedObject.value(QStringLiteral("hasDesignModel")).toBool(false)) {
        const QJsonObject designModelObject = designedObject.value(QStringLiteral("designModel")).toObject();
        if (!designModelObject.isEmpty()) {
            const bool ok = deserializeGuiModelObject(designModelObject, guiModel, errorMessage);
            if (ok) {
                applyLegacyModellingGroundContact(root, guiModel);
                reportProgress(progressCallback, 100, 100, QStringLiteral("Model loaded."));
            }
            return ok;
        }
    }

    const bool ok = deserializeGuiModelObject(root, guiModel, errorMessage);
    if (ok) {
        applyLegacyModellingGroundContact(root, guiModel);
        reportProgress(progressCallback, 100, 100, QStringLiteral("Model loaded."));
    }
    return ok;
}

bool ProjectFileService::saveProjectWorkspace(const QString& filePath,
                                              const ProjectWorkspace& workspace,
                                              QString* errorMessage) {
    QJsonObject root;
    root.insert(QStringLiteral("format"), QStringLiteral("general-tensegrity-native"));
    root.insert(QStringLiteral("version"), 6);
    root.insert(QStringLiteral("modellingModel"), serializeGuiModelObject(workspace.modellingModel));
    root.insert(QStringLiteral("modellingGroundContact"),
                groundContactOptionsToJson(workspace.modellingModel.groundContactOptions()));

    QJsonObject designedObject;
    designedObject.insert(QStringLiteral("hasDesignModel"), workspace.hasDesignedModel);
    designedObject.insert(QStringLiteral("workflowKey"), workspace.designedModelWorkflowKey);
    designedObject.insert(QStringLiteral("stageKey"), workspace.designedModelStageKey);
    if (workspace.hasDesignedModel) {
        designedObject.insert(QStringLiteral("designModel"), serializeGuiModelObject(workspace.designedModel));
    }
    root.insert(QStringLiteral("designedModel"), designedObject);

    QJsonObject designObject;
    QJsonArray designTasks;
    for (const auto& task : workspace.parameterDesignState.tasks) {
        designTasks.append(serializeParameterDesignTask(task));
    }
    designObject.insert(QStringLiteral("tasks"), designTasks);
    root.insert(QStringLiteral("parameterDesign"), designObject);

    QJsonObject shapeObject;
    QJsonArray shapeTasks;
    for (const auto& task : workspace.shapeDesignState.tasks) {
        shapeTasks.append(serializeParameterDesignTask(task));
    }
    shapeObject.insert(QStringLiteral("tasks"), shapeTasks);
    root.insert(QStringLiteral("shapeDesign"), shapeObject);

    QJsonObject topologyObject;
    QJsonArray topologyTasks;
    for (const auto& task : workspace.topologyDesignState.tasks) {
        topologyTasks.append(serializeParameterDesignTask(task));
    }
    topologyObject.insert(QStringLiteral("tasks"), topologyTasks);
    root.insert(QStringLiteral("topologyDesign"), topologyObject);

    QJsonObject analysisObject;
    QJsonArray analysisTasks;
    for (const auto& task : workspace.analysisTaskState.tasks) {
        analysisTasks.append(serializeAnalysisTask(task));
    }
    analysisObject.insert(QStringLiteral("tasks"), analysisTasks);
    root.insert(QStringLiteral("analysis"), analysisObject);
    if (!workspace.constructionSimulationState.isEmpty()) {
        root.insert(QStringLiteral("constructionSimulation"), workspace.constructionSimulationState);
    }
    if (!workspace.legacyRobotWorkspace.isEmpty())
        root.insert(QStringLiteral("robotDynamicsWorkspace"), workspace.legacyRobotWorkspace);
    if (!workspace.structuralOptimizationState.isEmpty()) {
        root.insert(QStringLiteral("structuralOptimization"), workspace.structuralOptimizationState);
    }
    if (!workspace.geometryState.value(QStringLiteral("objects")).toArray().isEmpty()) {
        root.insert(QStringLiteral("geometry"), workspace.geometryState);
    }

    return writeProjectJsonFile(filePath, QJsonDocument(root), errorMessage);
}

bool ProjectFileService::loadProjectWorkspace(const QString& filePath,
                                              ProjectWorkspace& workspace,
                                              QString* errorMessage) {
    return loadProjectWorkspace(filePath, workspace, errorMessage, {});
}

bool ProjectFileService::loadProjectWorkspace(const QString& filePath,
                                              ProjectWorkspace& workspace,
                                              QString* errorMessage,
                                              ProjectLoadProgressCallback progressCallback) {
    QJsonDocument document;
    if (!readProjectJsonFile(filePath, &document, errorMessage, progressCallback)) {
        return false;
    }

    return loadProjectWorkspaceObject(document.object(), workspace, errorMessage, progressCallback);
}

bool ProjectFileService::loadProjectWorkspaceObject(const QJsonObject& root,
                                                    ProjectWorkspace& workspace,
                                                    QString* errorMessage,
                                                    ProjectLoadProgressCallback progressCallback) {
    reportProgress(progressCallback, 42, 100, QStringLiteral("Validating project format..."));
    if (root.value(QStringLiteral("format")).toString() != QStringLiteral("general-tensegrity-native")) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Unsupported project format.");
        }
        return false;
    }

    const int version = root.value(QStringLiteral("version")).toInt(1);
    workspace = ProjectWorkspace();
    if (root.contains(QStringLiteral("constructionSimulation"))) {
        if (!root.value(QStringLiteral("constructionSimulation")).isObject()) {
            if (errorMessage) *errorMessage = QStringLiteral("施工过程 APP 数据格式无效。");
            return false;
        }
        workspace.constructionSimulationState = root.value(QStringLiteral("constructionSimulation")).toObject();
    }
    workspace.structuralOptimizationState = root.value(QStringLiteral("structuralOptimization")).toObject();
    workspace.legacyRobotWorkspace = root.value(QStringLiteral("robotDynamicsWorkspace")).toObject();
    workspace.geometryState = root.value(QStringLiteral("geometry")).toObject();
  
    if (version <= 1 || !root.contains(QStringLiteral("modellingModel"))) {
            reportProgress(progressCallback, 55, 100, QStringLiteral("Restoring modelling model..."));
            if (!deserializeGuiModelObject(root, workspace.modellingModel, errorMessage)) {
            return false;
        }
            applyLegacyModellingGroundContact(root, workspace.modellingModel);
            workspace.designedModel = workspace.modellingModel;
            workspace.hasDesignedModel = true;
            workspace.designedModelWorkflowKey.clear();
            workspace.designedModelStageKey = QStringLiteral("modelling_baseline");
            reportProgress(progressCallback, 100, 100, QStringLiteral("Project loaded."));
            return true;
    }

      reportProgress(progressCallback, 50, 100, QStringLiteral("Restoring modelling model..."));
      if (!deserializeGuiModelObject(root.value(QStringLiteral("modellingModel")).toObject(),
                                   workspace.modellingModel,
                                   errorMessage)) {
        return false;
    }
    applyLegacyModellingGroundContact(root, workspace.modellingModel);
  
    if (version >= 3) {
            reportProgress(progressCallback, 58, 100, QStringLiteral("Restoring designed model..."));
            const QJsonObject designedObject = root.value(QStringLiteral("designedModel")).toObject();
        workspace.hasDesignedModel = designedObject.value(QStringLiteral("hasDesignModel")).toBool(false);
        workspace.designedModelWorkflowKey = designedObject.value(QStringLiteral("workflowKey")).toString();
        workspace.designedModelStageKey = designedObject.value(QStringLiteral("stageKey")).toString();
        if (workspace.hasDesignedModel) {
            if (!deserializeGuiModelObject(designedObject.value(QStringLiteral("designModel")).toObject(),
                                           workspace.designedModel, errorMessage)) return false;
        }
        }

      reportProgress(progressCallback, 66, 100, QStringLiteral("Restoring parameter design tasks..."));
      const QJsonObject designObject = root.value(QStringLiteral("parameterDesign")).toObject();
    for (const QJsonValue& taskValue : designObject.value(QStringLiteral("tasks")).toArray()) {
        workspace.parameterDesignState.tasks.push_back(deserializeParameterDesignTask(taskValue.toObject()));
    }
  
      reportProgress(progressCallback, 74, 100, QStringLiteral("Restoring shape design tasks..."));
      const QJsonObject shapeObject = root.value(QStringLiteral("shapeDesign")).toObject();
    for (const QJsonValue& taskValue : shapeObject.value(QStringLiteral("tasks")).toArray()) {
        workspace.shapeDesignState.tasks.push_back(deserializeParameterDesignTask(taskValue.toObject()));
    }
  
      reportProgress(progressCallback, 82, 100, QStringLiteral("Restoring topology design tasks..."));
      const QJsonObject topologyObject = root.value(QStringLiteral("topologyDesign")).toObject();
    for (const QJsonValue& taskValue : topologyObject.value(QStringLiteral("tasks")).toArray()) {
        workspace.topologyDesignState.tasks.push_back(deserializeParameterDesignTask(taskValue.toObject()));
    }
  
    if (version <= 2 && !workspace.hasDesignedModel) {
        const bool shapeHasLegacyModel = shapeObject.value(QStringLiteral("hasDesignModel")).toBool(false);
        if (shapeHasLegacyModel) {
            if (!deserializeGuiModelObject(shapeObject.value(QStringLiteral("designModel")).toObject(),
                                           workspace.designedModel, errorMessage)) return false;
            workspace.hasDesignedModel = true;
            workspace.designedModelWorkflowKey = QStringLiteral("shape");
            workspace.designedModelStageKey = QStringLiteral("legacy");
        } else {
            const bool parameterHasLegacyModel = designObject.value(QStringLiteral("hasDesignModel")).toBool(false);
            if (parameterHasLegacyModel) {
                if (!deserializeGuiModelObject(designObject.value(QStringLiteral("designModel")).toObject(),
                                               workspace.designedModel, errorMessage)) return false;
                workspace.hasDesignedModel = true;
                workspace.designedModelWorkflowKey = QStringLiteral("parameter");
                workspace.designedModelStageKey = QStringLiteral("legacy");
            }
        }
    }

    if (!workspace.hasDesignedModel || workspace.designedModel.generalizedNodes().empty()) {
        workspace.designedModel = workspace.modellingModel;
        workspace.hasDesignedModel = true;
        workspace.designedModelWorkflowKey.clear();
        workspace.designedModelStageKey = QStringLiteral("modelling_baseline");
    }
    if (workspace.designedModelStageKey == QStringLiteral("equilibrium"))
        restoreSolvedContacts(workspace.modellingModel, workspace.designedModel);
    workspace.designedModel.setGroundContactOptions(workspace.modellingModel.groundContactOptions(), false);

      reportProgress(progressCallback, 92, 100, QStringLiteral("Restoring analysis results..."));
      const QJsonObject analysisObject = root.value(QStringLiteral("analysis")).toObject();
    const gt::model::GuiModel* analysisBaselineModel =
        workspace.hasDesignedModel && !workspace.designedModel.generalizedNodes().empty()
            ? &workspace.designedModel
            : !workspace.modellingModel.generalizedNodes().empty()
                ? &workspace.modellingModel
                : nullptr;
    const QJsonArray analysisTasks = analysisObject.value(QStringLiteral("tasks")).toArray();
    for (qsizetype index = 0; index < analysisTasks.size(); ++index) {
        // Result sets dominate big projects: one step per task.
        reportProgress(progressCallback,
                       92 + static_cast<int>(8 * index / analysisTasks.size()),
                       100,
                       QStringLiteral("Restoring analysis results..."));
        QString migrationError;
        auto task = deserializeAnalysisTask(analysisTasks.at(index).toObject(), analysisBaselineModel, migrationError);
        const auto& baseline = analysisBaselineModel ? *analysisBaselineModel : workspace.modellingModel;
        const auto& driven = task.drivenResult.baseModel;
        const auto& dynamic = task.staticResult.referenceModel;
        if (!migrationError.isEmpty() ||
            !gt::model::upgradeSurfaceContacts(driven.generalizedNodes().empty() ? baseline : driven,
                                               task.drivenOptions.contactOptions, &migrationError) ||
            !gt::model::upgradeSurfaceContacts(dynamic.generalizedNodes().empty() ? baseline : dynamic,
                                               task.dynamicOptions.robotDynamics, &migrationError)) {
            if (errorMessage) *errorMessage = QStringLiteral("分析任务 %1 · %2").arg(index + 1).arg(migrationError);
            return false;
        }
        task.drivenResult.options.contactOptions = task.drivenOptions.contactOptions;
        workspace.analysisTaskState.tasks.push_back(std::move(task));
    }

    reportProgress(progressCallback, 100, 100, QStringLiteral("Project loaded."));
    return true;
}

} // namespace gt::io
