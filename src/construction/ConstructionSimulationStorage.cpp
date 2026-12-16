#include "construction/ConstructionSimulationStorage.h"

#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSet>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "io/ProjectFileService.h"

namespace gt::construction {
namespace {
using gt::io::ProjectFileService;

void require(bool condition, const QString& message) {
    if (!condition) throw std::runtime_error(message.toUtf8().constData());
}

bool number(const QJsonValue& value) {
    return value.isDouble() && std::isfinite(value.toDouble());
}

bool integer(const QJsonValue& value, int minimum = 0) {
    return number(value) && value.toDouble() >= minimum
        && value.toDouble() <= std::numeric_limits<int>::max()
        && value.toDouble() == std::floor(value.toDouble());
}

void vector(const QJsonValue& value, int length = -1) {
    require(value.isArray(), QStringLiteral("Expected numeric array"));
    const auto array = value.toArray();
    require(length < 0 || array.size() == length, QStringLiteral("Numeric array has wrong length"));
    for (const auto& entry : array) require(number(entry), QStringLiteral("Non-finite or missing numeric value"));
}

void finiteResultTree(const QJsonValue& value) {
    require(!value.isNull() && !value.isUndefined(), QStringLiteral("Missing or non-finite result value"));
    if (value.isDouble()) require(number(value), QStringLiteral("Non-finite result value"));
    if (value.isArray()) for (const auto& child : value.toArray()) finiteResultTree(child);
    if (value.isObject()) {
        const auto object = value.toObject();
        for (auto it = object.begin(); it != object.end(); ++it) finiteResultTree(it.value());
    }
}

void matrix(const QJsonValue& value, int minimumColumns = 0) {
    require(value.isArray(), QStringLiteral("Expected matrix"));
    const auto rows = value.toArray();
    const int cols = rows.isEmpty() ? 0 : rows.first().toArray().size();
    require(rows.isEmpty() || cols >= minimumColumns, QStringLiteral("Matrix has too few columns"));
    for (const auto& row : rows) vector(row, cols);
}

template <typename Values> QJsonArray numbers(const Values& values) {
    QJsonArray result;
    for (const auto value : values) result.append(value);
    return result;
}

class Pool {
public:
    int add(const QJsonValue& value) {
        const QByteArray key = QJsonDocument(QJsonArray{value}).toJson(QJsonDocument::Compact);
        const auto it = indexes.constFind(key);
        if (it != indexes.cend()) return it.value();
        const int index = values.size();
        values.append(value);
        indexes.insert(key, index);
        return index;
    }
    QJsonArray values;
private:
    QHash<QByteArray, int> indexes;
};

const QStringList& matrixKeys() {
    static const QStringList keys = {"nodeTable", "elementTable", "membraneTable", "loadTable",
        "momentLoadTable", "constraintTable", "groundContactTable", "contactPairTable"};
    return keys;
}

const QStringList& idKeys() {
    static const QStringList keys = {"solverNodeToSubnodeId", "referencedSubnodeIds",
        "modelElementIds", "lineElementIds", "membraneElementIds"};
    return keys;
}

void validateModel(const QJsonObject& object) {
    require(object.value("generalizedNodes").isArray() && object.value("elements").isArray()
            && object.value("constraints").isArray() && object.value("beamElements").isArray(),
            QStringLiteral("Model snapshot is missing required arrays"));
    QSet<int> nodeIds, subnodeIds;
    for (const auto& value : object.value("generalizedNodes").toArray()) {
        require(value.isObject(), QStringLiteral("Invalid generalized node"));
        const auto node = value.toObject();
        require(node.value("kind").isString() && node.value("rotationalDofsEnabled").isBool(), QStringLiteral("Missing generalized node kind/DOF mode"));
        require(integer(node.value("id"), 1) && !nodeIds.contains(node.value("id").toInt()),
                QStringLiteral("Duplicate or invalid node id"));
        nodeIds.insert(node.value("id").toInt());
        require(node.value("subnodes").isArray(), QStringLiteral("Missing subnodes"));
        for (const auto& subvalue : node.value("subnodes").toArray()) {
            require(subvalue.isObject(), QStringLiteral("Invalid subnode"));
            const auto sub = subvalue.toObject();
            require(integer(sub.value("id"), 1) && !subnodeIds.contains(sub.value("id").toInt()),
                    QStringLiteral("Duplicate or invalid subnode id"));
            subnodeIds.insert(sub.value("id").toInt());
            vector(sub.value("localCoord"), 3);
            require(sub.value("active").isBool(), QStringLiteral("Missing subnode active state"));
        }
    }
    for (const QString& key : {QStringLiteral("elements"), QStringLiteral("constraints"),
                               QStringLiteral("beamElements"), QStringLiteral("superElements")}) {
        require(object.value(key).isArray(), QStringLiteral("Missing model member array: ") + key);
        QSet<int> ids;
        for (const auto& value : object.value(key).toArray()) {
            require(value.isObject(), QStringLiteral("Invalid model member"));
            const auto member = value.toObject();
            require(integer(member.value("id"), 1) && !ids.contains(member.value("id").toInt()),
                    QStringLiteral("Duplicate or invalid member id"));
            ids.insert(member.value("id").toInt());
            if (key == QStringLiteral("elements")) {
                require(member.value("family").isString() && integer(member.value("analysisType")), QStringLiteral("Missing element family/type"));
                for (const QString& numericKey : {QStringLiteral("stiffness"), QStringLiteral("restLength"),
                        QStringLiteral("forceValue"), QStringLiteral("elasticModulus"), QStringLiteral("area"), QStringLiteral("rhoOverE")})
                    require(number(member.value(numericKey)), QStringLiteral("Invalid element parameter: ") + numericKey);
            }
            if (key == QStringLiteral("constraints")) {
                require(member.value("type").isString(), QStringLiteral("Missing constraint type"));
                for (const QString& axes : {QStringLiteral("fixedTranslations"), QStringLiteral("fixedRotations")}) {
                    require(member.value(axes).isArray() && member.value(axes).toArray().size() == 3, QStringLiteral("Invalid constraint axes"));
                    for (const auto& axis : member.value(axes).toArray()) require(axis.isBool(), QStringLiteral("Invalid constraint axis flag"));
                }
                vector(member.value("prescribedTranslation"), 3);
                vector(member.value("prescribedRotation"), 3);
            }
            if (key == QStringLiteral("beamElements")) {
                vector(member.value("referenceStart"), 3);
                vector(member.value("referenceEnd"), 3);
                vector(member.value("localYHint"), 3);
                require(member.value("enabled").isBool(), QStringLiteral("Missing beam active flag"));
            }
            const QJsonArray references = key == QStringLiteral("beamElements")
                ? QJsonArray{member.value("startSubnodeId"), member.value("endSubnodeId")}
                : member.value("subnodeIds").toArray();
            require(!references.isEmpty(), QStringLiteral("Member has no subnodes"));
            for (const auto& id : references)
                require(integer(id, 1) && subnodeIds.contains(id.toInt()), QStringLiteral("Member references missing subnode"));
        }
    }
}

void validateLoadState(const QJsonObject& state, const gt::model::GuiModel& reference) {
    require(state.value("groupFactors").isArray() && state.value("considerSelfWeight").isBool()
            && state.value("customLoads").isArray(), QStringLiteral("Missing stage load state"));
    QSet<int> groupIds;
    for (const auto& value : state.value("groupFactors").toArray()) {
        require(value.isObject(), QStringLiteral("Invalid load-group factor"));
        const auto factor = value.toObject();
        require(integer(factor.value("groupId"), 1) && number(factor.value("factor"))
                && reference.findLoadGroup(factor.value("groupId").toInt())
                && !groupIds.contains(factor.value("groupId").toInt()), QStringLiteral("Invalid or duplicate stage load group"));
        groupIds.insert(factor.value("groupId").toInt());
    }
    QSet<QString> customIds;
    for (const auto& value : state.value("customLoads").toArray()) {
        require(value.isObject(), QStringLiteral("Invalid custom stage load"));
        const auto load = value.toObject();
        const QString id = load.value("id").toString();
        const QString type = load.value("type").toString();
        require(!id.isEmpty() && !customIds.contains(id)
                && (!load.contains("factor") || number(load.value("factor"))), QStringLiteral("Invalid custom load identity/factor"));
        customIds.insert(id);
        require(type == "point" || type == "line" || type == "surface" || type == "temperature" || type == "pressure", QStringLiteral("Unknown custom load type"));
        if (type == "point" || type == "line" || type == "surface") vector(load.value("value"), 3);
        if (type == "point" || type == "surface") {
            require(load.value("subnodeIds").isArray(), QStringLiteral("Missing custom load nodes"));
            const auto ids = load.value("subnodeIds").toArray();
            require(ids.size() >= (type == "surface" ? 3 : 1), QStringLiteral("Custom load has too few nodes"));
            QSet<int> unique;
            for (const auto& node : ids) {
                require(integer(node, 1) && reference.findSubnode(node.toInt()) && !unique.contains(node.toInt()), QStringLiteral("Invalid or duplicate custom load node"));
                unique.insert(node.toInt());
            }
        } else {
            require(load.value("memberKeys").isArray() && !load.value("memberKeys").toArray().isEmpty(), QStringLiteral("Missing custom load members"));
            QSet<QString> unique;
            for (const auto& member : load.value("memberKeys").toArray()) {
                const QString key = member.toString();
                const auto parts = key.split(':');
                bool validId = false;
                const int memberId = parts.size() == 2 ? parts[1].toInt(&validId) : 0;
                require(validId && memberId > 0 && !unique.contains(key)
                        && ((parts[0] == "element" && reference.findElement(memberId))
                            || (parts[0] == "beam" && reference.findBeamElement(memberId))), QStringLiteral("Invalid or duplicate custom load member"));
                unique.insert(key);
            }
        }
        if (type == "temperature")
            require(number(load.value("deltaTemperature")) && number(load.value("thermalExpansionCoefficient")), QStringLiteral("Invalid custom temperature load"));
        if (type == "pressure")
            require(number(load.value("pressure")) && load.value("reverseDirection").isBool()
                    && (load.value("closure").toString() == "closed" || load.value("closure").toString() == "planar_cap"), QStringLiteral("Invalid custom pressure load"));
    }
}

// ProjectFileService's result format intentionally omits several runtime-only
// properties. Keep them in an interned extension so beam references, rotations
// and material parameters survive an APP save/load without rebuilding a solve.
QJsonObject extendedResult(const gt::analysis::FormFindingResult& result) {
    auto object = ProjectFileService::formFindingResultObject(result);
    auto tables = object.value("tables").toObject();
    QJsonArray beams;
    for (const auto& b : result.tables.beamElementRecords) {
        // The two matrix keys stay as empty arrays: earlier builds require them when reading an archive.
        beams.append(QJsonObject{{"id", b.id}, {"startUsesRigidBodyKinematics", b.startUsesRigidBodyKinematics},
            {"endUsesRigidBodyKinematics", b.endUsesRigidBodyKinematics}, {"area", b.area},
            {"density", b.density}, {"poissonRatio", b.poissonRatio}, {"torsionConstant", b.torsionConstant},
            {"thermalStrain", b.thermalStrain}, {"localStiffnessMatrix", QJsonArray()},
            {"stiffnessMatrix", QJsonArray()}});
    }
    tables.insert("beamExtensions", beams);
    tables.insert("lineElementMasses", numbers(result.tables.lineElementMasses));
    tables.insert("lineElementAreas", numbers(result.tables.lineElementAreas));
    tables.insert("membraneElementMasses", numbers(result.tables.membraneElementMasses));
    tables.insert("membraneAreaSmoothing", result.tables.membraneAreaSmoothing);
    QJsonArray regularization, inflation;
    for (const auto& r : result.tables.nodePositionRegularizations)
        regularization.append(QJsonArray{r.solverNodeId, r.referenceCoord.x(), r.referenceCoord.y(), r.referenceCoord.z(), r.stiffness});
    for (const auto& p : result.tables.inflationLoadRecords) {
        QJsonArray membrane, caps;
        for (const auto& tri : p.membraneTriangles) membrane.append(numbers(tri));
        for (const auto& tri : p.capTriangles) caps.append(numbers(tri));
        inflation.append(QJsonObject{{"id", p.id}, {"pressureMode", static_cast<int>(p.pressureMode)},
            {"initialGaugePressure", p.initialGaugePressure}, {"externalPressure", p.externalPressure},
            {"referenceVolume", p.referenceVolume}, {"gasTemperature", p.gasTemperature},
            {"volumeRegularization", p.volumeRegularization}, {"directionSign", p.directionSign},
            {"membraneTriangles", membrane}, {"capTriangles", caps}});
    }
    tables.insert("nodePositionRegularizations", regularization);
    tables.insert("inflationLoadRecords", inflation);
    object.insert("tables", tables);
    QJsonArray gradientShifts;
    for (int i = 0; i < static_cast<int>(result.output.history.size()); ++i)
        if (std::isfinite(result.output.history[static_cast<std::size_t>(i)].lmxGradientShift))
            gradientShifts.append(QJsonArray{i, result.output.history[static_cast<std::size_t>(i)].lmxGradientShift});
    object.insert("historyGradientShifts", gradientShifts);
    return object;
}

void validateResult(const QJsonObject& object, const gt::model::GuiModel& model) {
    finiteResultTree(object);
    require(integer(object.value("dofNumber")) && integer(object.value("constraintNumber"))
            && integer(object.value("unknownNumber")) && integer(object.value("exitFlag"), 1),
            QStringLiteral("Invalid result dimensions/status"));
    const int dof = object.value("dofNumber").toInt();
    const int unknown = object.value("unknownNumber").toInt();
    require(unknown == dof + object.value("constraintNumber").toInt(), QStringLiteral("Inconsistent unknown count"));
    vector(object.value("solution"), unknown);
    vector(object.value("residual"), unknown);
    matrix(object.value("solvedNodeTable"), 3);
    require(object.value("tables").isObject() && object.value("output").isObject(), QStringLiteral("Missing result tables/output"));
    const auto tables = object.value("tables").toObject();
    for (const QString& key : {QStringLiteral("bodyRecords"), QStringLiteral("subnodeIdToSolverId"),
            QStringLiteral("superElementRecords"), QStringLiteral("beamElementRecords")})
        require(tables.value(key).isArray(), QStringLiteral("Missing solver metadata: ") + key);
    for (const auto& key : matrixKeys()) matrix(tables.value(key), key == "elementTable" ? 6 : 0);
    for (const auto& key : idKeys()) {
        require(tables.value(key).isArray(), QStringLiteral("Missing solver id mapping: ") + key);
        QSet<int> unique;
        for (const auto& value : tables.value(key).toArray()) {
            require(integer(value, 1) && !unique.contains(value.toInt()), QStringLiteral("Invalid or duplicate solver id"));
            unique.insert(value.toInt());
        }
    }
    const auto solverIds = tables.value("solverNodeToSubnodeId").toArray();
    const auto modelIds = tables.value("modelElementIds").toArray();
    require(tables.value("nodeTable").toArray().size() == solverIds.size()
            && object.value("solvedNodeTable").toArray().size() == solverIds.size(), QStringLiteral("Node table and solver mapping sizes differ"));
    matrix(tables.value("nodeTable"), 4);
    matrix(object.value("solvedNodeTable"), 4);
    for (const auto& id : solverIds) require(model.findSubnode(id.toInt()) != nullptr, QStringLiteral("Solver mapping references missing subnode"));
    const auto reverseIds = tables.value("subnodeIdToSolverId").toArray();
    require(reverseIds.size() == solverIds.size(), QStringLiteral("Incomplete reverse solver mapping"));
    QSet<int> mappedIds;
    for (const auto& entry : reverseIds) {
        const auto map = entry.toObject();
        require(integer(map.value("subnodeId"), 1) && integer(map.value("solverId"), 1)
                && map.value("solverId").toInt() <= solverIds.size()
                && solverIds[map.value("solverId").toInt() - 1].toInt() == map.value("subnodeId").toInt()
                && !mappedIds.contains(map.value("subnodeId").toInt()), QStringLiteral("Inconsistent reverse solver mapping"));
        mappedIds.insert(map.value("subnodeId").toInt());
    }
    for (const auto& id : modelIds) require(model.findElement(id.toInt()) != nullptr, QStringLiteral("Solver mapping references missing element"));
    vector(object.value("elementForces"), modelIds.size());
    vector(object.value("beamElementForces"), tables.value("beamElementRecords").toArray().size());
    if (object.contains("elementSegmentForces")) {
        require(object.value("elementSegmentForces").isObject(), QStringLiteral("Invalid segment-force collection"));
        const auto forces = object.value("elementSegmentForces").toObject();
        for (auto it = forces.begin(); it != forces.end(); ++it) {
            bool validId = false;
            const int id = it.key().toInt(&validId);
            require(validId && model.findElement(id), QStringLiteral("Segment forces reference unknown element"));
            vector(it.value());
        }
    }
    if (object.contains("beamEndMoments")) {
        require(object.value("beamEndMoments").isArray(), QStringLiteral("Invalid beam-moment collection"));
        for (const auto& value : object.value("beamEndMoments").toArray()) {
            require(value.isObject(), QStringLiteral("Invalid beam moment"));
            const auto moment = value.toObject();
            require(integer(moment.value("id"), 1) && model.findBeamElement(moment.value("id").toInt()), QStringLiteral("Beam moment references unknown beam"));
            for (const QString& key : {QStringLiteral("startMy"), QStringLiteral("endMy"), QStringLiteral("startMz"), QStringLiteral("endMz")})
                require(number(moment.value(key)), QStringLiteral("Invalid beam moment value"));
        }
    }
    require(object.value("solvedSubnodeCoords").isArray(), QStringLiteral("Missing solved coordinates"));
    QSet<int> coordinateIds;
    for (const auto& value : object.value("solvedSubnodeCoords").toArray()) {
        vector(value, 4);
        const auto row = value.toArray();
        require(integer(row[0], 1) && model.findSubnode(row[0].toInt()) != nullptr
                && !coordinateIds.contains(row[0].toInt()), QStringLiteral("Invalid/duplicate solved subnode"));
        coordinateIds.insert(row[0].toInt());
    }
    for (const auto& id : solverIds)
        require(coordinateIds.contains(id.toInt()), QStringLiteral("A solved subnode coordinate is missing"));
    for (const auto& value : tables.value("bodyRecords").toArray()) {
        require(value.isObject(), QStringLiteral("Invalid body record"));
        const auto b = value.toObject();
        const auto* node = model.findGeneralizedNode(b.value("nodeId").toInt());
        require(integer(b.value("nodeId"), 1) && node
                && integer(b.value("baseIndex"), -1)
                && (b.value("solverType").toInt() == 0 || (b.value("baseIndex").toInt() >= 0 && b.value("baseIndex").toInt() < dof)),
                QStringLiteral("Invalid body node or DOF mapping"));
        const int type = b.value("solverType").toInt(-1);
        const int count = type == 0 ? 0 : type == 2 ? 5 : (type == 3 || type == 6) ? 6 : type == 4 ? 3 : -1;
        require(integer(b.value("solverType")) && count >= 0
                && (count == 0 || count <= dof - b.value("baseIndex").toInt()), QStringLiteral("Invalid body DOF extent"));
        if (node->kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0 && node->subnodes.size() == 1)
            require(type == (node->rotationalDofsEnabled ? 6 : 4), QStringLiteral("Snapshot and solver rotational DOF modes disagree"));
    }
    require(tables.value("beamElementRecords").isArray(), QStringLiteral("Missing beam records"));
    for (const auto& value : tables.value("beamElementRecords").toArray()) {
        const auto beam = value.toObject();
        require(integer(beam.value("id"), 1) && model.findBeamElement(beam.value("id").toInt()), QStringLiteral("Invalid beam id"));
        for (const QString& key : {QStringLiteral("referenceStart"), QStringLiteral("referenceEnd"),
                                  QStringLiteral("referenceAxisY"), QStringLiteral("referenceAxisZ")}) vector(beam.value(key), 3);
        require(number(beam.value("referenceLength")) && beam.value("referenceLength").toDouble() > 0,
                QStringLiteral("Invalid beam reference length"));
        for (const QString& key : {QStringLiteral("startSolverNodeId"), QStringLiteral("endSolverNodeId")})
            require(integer(beam.value(key), 1) && beam.value(key).toInt() <= solverIds.size(), QStringLiteral("Invalid beam solver node"));
    }
    for (const auto& rowValue : tables.value("elementTable").toArray()) {
        const auto row = rowValue.toArray();
        require(integer(row[5]) && row[5].toInt() <= row.size() - 6, QStringLiteral("Invalid element node count"));
        for (int i = 0; i < row[5].toInt(); ++i)
            require(integer(row[6 + i], 1) && row[6 + i].toInt() <= solverIds.size(), QStringLiteral("Invalid element solver node"));
    }
}

gt::analysis::FormFindingResult restoreResult(const QJsonObject& object) {
    auto result = ProjectFileService::loadFormFindingResultObject(object);
    const auto tables = object.value("tables").toObject();
    const auto extensions = tables.value("beamExtensions").toArray();
    require(extensions.size() == static_cast<int>(result.tables.beamElementRecords.size()), QStringLiteral("Missing beam extensions"));
    for (int i = 0; i < extensions.size(); ++i) {
        auto& b = result.tables.beamElementRecords[static_cast<std::size_t>(i)];
        const auto ext = extensions[i].toObject();
        require(ext.value("id").toInt() == b.id, QStringLiteral("Mismatched beam extension"));
        require(ext.value("startUsesRigidBodyKinematics").isBool() && ext.value("endUsesRigidBodyKinematics").isBool(), QStringLiteral("Missing beam kinematics"));
        b.startUsesRigidBodyKinematics = ext.value("startUsesRigidBodyKinematics").toBool();
        b.endUsesRigidBodyKinematics = ext.value("endUsesRigidBodyKinematics").toBool();
        for (const QString& key : {QStringLiteral("area"), QStringLiteral("density"), QStringLiteral("poissonRatio"),
                                  QStringLiteral("torsionConstant"), QStringLiteral("thermalStrain")})
            require(number(ext.value(key)), QStringLiteral("Invalid beam parameter"));
        b.area = ext.value("area").toDouble();
        b.density = ext.value("density").toDouble();
        b.poissonRatio = ext.value("poissonRatio").toDouble();
        b.torsionConstant = ext.value("torsionConstant").toDouble();
        b.thermalStrain = ext.value("thermalStrain").toDouble();
    }
    auto restoreNumbers = [&](const QString& key, std::vector<double>& values) {
        vector(tables.value(key));
        for (const auto& value : tables.value(key).toArray()) values.push_back(value.toDouble());
    };
    restoreNumbers("lineElementMasses", result.tables.lineElementMasses);
    restoreNumbers("lineElementAreas", result.tables.lineElementAreas);
    restoreNumbers("membraneElementMasses", result.tables.membraneElementMasses);
    require(number(tables.value("membraneAreaSmoothing")), QStringLiteral("Invalid membrane smoothing"));
    result.tables.membraneAreaSmoothing = tables.value("membraneAreaSmoothing").toDouble();
    require(tables.value("nodePositionRegularizations").isArray() && tables.value("inflationLoadRecords").isArray(), QStringLiteral("Missing solver extensions"));
    for (const auto& value : tables.value("nodePositionRegularizations").toArray()) {
        vector(value, 5);
        const auto row = value.toArray();
        require(integer(row[0], 1) && row[0].toInt() <= static_cast<int>(result.tables.solverNodeToSubnodeId.size()), QStringLiteral("Invalid regularization node"));
        result.tables.nodePositionRegularizations.push_back({row[0].toInt(), gt::math::Vector3(row[1].toDouble(), row[2].toDouble(), row[3].toDouble()), row[4].toDouble()});
    }
    for (const auto& value : tables.value("inflationLoadRecords").toArray()) {
        require(value.isObject(), QStringLiteral("Invalid inflation record"));
        const auto obj = value.toObject();
        require(integer(obj.value("id"), 1) && integer(obj.value("pressureMode")) && obj.value("pressureMode").toInt() <= 1, QStringLiteral("Invalid inflation identity/mode"));
        gt::analysis::InflationLoadRecord p;
        p.id = obj.value("id").toInt();
        p.pressureMode = static_cast<gt::analysis::InflationPressureMode>(obj.value("pressureMode").toInt());
        for (const QString& key : {QStringLiteral("initialGaugePressure"), QStringLiteral("externalPressure"),
                QStringLiteral("referenceVolume"), QStringLiteral("gasTemperature"), QStringLiteral("volumeRegularization"), QStringLiteral("directionSign")})
            require(number(obj.value(key)), QStringLiteral("Invalid inflation parameter"));
        p.initialGaugePressure = obj.value("initialGaugePressure").toDouble();
        p.externalPressure = obj.value("externalPressure").toDouble();
        p.referenceVolume = obj.value("referenceVolume").toDouble();
        p.gasTemperature = obj.value("gasTemperature").toDouble();
        p.volumeRegularization = obj.value("volumeRegularization").toDouble();
        p.directionSign = obj.value("directionSign").toDouble();
        auto triangles = [&](const QString& key, std::vector<std::array<int, 3>>& output) {
            require(obj.value(key).isArray(), QStringLiteral("Missing inflation triangles"));
            for (const auto& triValue : obj.value(key).toArray()) {
                vector(triValue, 3);
                const auto tri = triValue.toArray();
                for (const auto& id : tri) require(integer(id, 1) && id.toInt() <= static_cast<int>(result.tables.solverNodeToSubnodeId.size()), QStringLiteral("Invalid inflation triangle node"));
                output.push_back({tri[0].toInt(), tri[1].toInt(), tri[2].toInt()});
            }
        };
        triangles("membraneTriangles", p.membraneTriangles);
        triangles("capTriangles", p.capTriangles);
        result.tables.inflationLoadRecords.push_back(std::move(p));
    }
    require(object.value("historyGradientShifts").isArray(), QStringLiteral("Missing iteration extensions"));
    for (const auto& value : object.value("historyGradientShifts").toArray()) {
        vector(value, 2);
        const auto row = value.toArray();
        require(integer(row[0]) && row[0].toInt() < static_cast<int>(result.output.history.size()), QStringLiteral("Invalid iteration index"));
        result.output.history[static_cast<std::size_t>(row[0].toInt())].lmxGradientShift = row[1].toDouble();
    }
    return result;
}
} // namespace

QJsonObject ConstructionSimulationStorage::encode(const ConstructionSimulationState& state) {
    Pool models, tableValues;
    QHash<const gt::model::GuiModel*, int> modelPointers;
    const int baselineId = state.hasBaseline ? models.add(ProjectFileService::modelObject(state.baseline)) : -1;
    auto modelReference = [&](const std::shared_ptr<const gt::model::GuiModel>& model) {
        if (!model) return -1;
        const auto found = modelPointers.constFind(model.get());
        if (found != modelPointers.cend()) return found.value();
        const int id = models.add(ProjectFileService::modelObject(*model));
        modelPointers.insert(model.get(), id);
        return id;
    };
    QJsonArray frames;
    for (const auto& frame : state.result.frames) {
        const int modelId = modelReference(frame.inputModel);
        auto result = extendedResult(frame.result);
        auto tables = result.take("tables").toObject();
        auto elementTable = tables.value("elementTable").toArray();
        QJsonArray parameters;
        for (int i = 0; i < elementTable.size(); ++i) {
            auto row = elementTable[i].toArray();
            if (row.size() >= 5) {
                parameters.append(QJsonArray{row[2], row[3], row[4]});
                row[2] = 0; row[3] = 0; row[4] = 0;
                elementTable[i] = row;
            }
        }
        tables.insert("elementTable", elementTable);
        QJsonObject refs;
        for (auto it = tables.begin(); it != tables.end(); ++it) refs.insert(it.key(), tableValues.add(it.value()));
        QJsonArray lengths, targets;
        std::vector<int> ids;
        for (const auto& item : frame.lineRestLengths) ids.push_back(item.first);
        std::sort(ids.begin(), ids.end());
        for (const int id : ids) lengths.append(QJsonArray{id, frame.lineRestLengths.at(id)});
        for (const auto& t : frame.supportTargets) targets.append(QJsonArray{t.constraintId, t.dof, t.targetCoordinate});
        QJsonObject encodedFrame{{"stageIndex", frame.stageIndex}, {"substepIndex", frame.substepIndex},
            {"substepCount", frame.substepCount}, {"stageName", frame.stageName}, {"residualNorm", frame.residualNorm},
            {"model", modelId}, {"result", result}, {"tableRefs", refs}, {"elementParameters", parameters},
            {"lineRestLengths", lengths}, {"supportTargets", targets}};
        if (!frame.loadState.isEmpty() || frame.loadReferenceModel) {
            encodedFrame.insert("loadState", frame.loadState);
            encodedFrame.insert("loadReferenceModel", modelReference(frame.loadReferenceModel));
        }
        frames.append(encodedFrame);
    }
    return {{"schema", "cgcs.construction-simulation"}, {"version", 1}, {"hasBaseline", state.hasBaseline},
        {"baselineModel", baselineId}, {"baselineName", state.baselineName}, {"settings", state.settings},
        {"ui", state.ui}, {"models", models.values}, {"tableValues", tableValues.values},
        {"result", QJsonObject{{"success", state.result.success}, {"cancelled", state.result.cancelled},
            {"message", state.result.message}, {"frames", frames}}}};
}

bool ConstructionSimulationStorage::decode(const QJsonObject& object, ConstructionSimulationState& state, QString* error) {
    if (error) error->clear();
    ConstructionSimulationState restored;
    if (object.isEmpty()) { state = std::move(restored); return true; }
    QString context = QStringLiteral("Construction APP");
    try {
        require(object.value("schema").toString() == "cgcs.construction-simulation", QStringLiteral("Unknown schema"));
        require(integer(object.value("version"), 1) && object.value("version").toInt() == 1, QStringLiteral("Unsupported archive version"));
        require(object.value("hasBaseline").isBool() && object.value("baselineName").isString()
                && object.value("settings").isObject() && object.value("ui").isObject()
                && object.value("models").isArray() && object.value("tableValues").isArray()
                && object.value("result").isObject(), QStringLiteral("Missing required APP state"));
        restored.hasBaseline = object.value("hasBaseline").toBool();
        restored.baselineName = object.value("baselineName").toString();
        restored.settings = object.value("settings").toObject();
        restored.ui = object.value("ui").toObject();
        std::vector<std::shared_ptr<const gt::model::GuiModel>> models;
        for (const auto& value : object.value("models").toArray()) {
            context = QStringLiteral("Construction model %1").arg(models.size());
            require(value.isObject(), QStringLiteral("Invalid model snapshot"));
            validateModel(value.toObject());
            auto model = std::make_shared<gt::model::GuiModel>();
            QString modelError;
            require(ProjectFileService::loadModelObject(value.toObject(), *model, &modelError), modelError);
            // Generic model loading reconciles DOFs from currently enabled
            // beams. A construction snapshot deliberately retains rotations
            // when those beams are temporarily absent; restore its exact mode.
            for (const auto& nodeValue : value.toObject().value("generalizedNodes").toArray()) {
                const auto savedNode = nodeValue.toObject();
                auto* node = model->findGeneralizedNodeMutable(savedNode.value("id").toInt());
                require(node != nullptr, QStringLiteral("Snapshot node was lost during model loading"));
                node->rotationalDofsEnabled = savedNode.value("rotationalDofsEnabled").toBool();
            }
            models.push_back(std::move(model));
        }
        auto modelAt = [&](const QJsonValue& value) {
            require(integer(value) && value.toDouble() < models.size(), QStringLiteral("Invalid model reference"));
            return models.at(static_cast<std::size_t>(value.toInt()));
        };
        if (restored.hasBaseline) restored.baseline = *modelAt(object.value("baselineModel"));
        else require(object.value("baselineModel").toInt(-2) == -1, QStringLiteral("Unexpected baseline reference"));
        const auto run = object.value("result").toObject();
        require(run.value("success").isBool() && run.value("cancelled").isBool()
                && run.value("message").isString() && run.value("frames").isArray(), QStringLiteral("Missing run status/frames"));
        restored.result.success = run.value("success").toBool();
        restored.result.cancelled = run.value("cancelled").toBool();
        restored.result.message = run.value("message").toString();
        require(!(restored.result.success && restored.result.cancelled), QStringLiteral("Contradictory run status"));
        const auto values = object.value("tableValues").toArray();
        for (const auto& value : run.value("frames").toArray()) {
            context = QStringLiteral("Construction frame %1").arg(restored.result.frames.size());
            require(restored.hasBaseline && value.isObject(), QStringLiteral("Invalid frame or missing baseline"));
            const auto obj = value.toObject();
            require(integer(obj.value("stageIndex"), -1) && integer(obj.value("substepIndex"))
                    && integer(obj.value("substepCount"), 1) && number(obj.value("residualNorm"))
                    && obj.value("stageName").isString() && obj.value("tableRefs").isObject()
                    && obj.value("result").isObject(), QStringLiteral("Missing/invalid frame metadata"));
            ConstructionFrame frame;
            frame.stageIndex = obj.value("stageIndex").toInt();
            frame.substepIndex = obj.value("substepIndex").toInt();
            frame.substepCount = obj.value("substepCount").toInt();
            require(frame.substepIndex <= frame.substepCount, QStringLiteral("Substep exceeds stage count"));
            if (restored.result.frames.empty()) {
                require(frame.stageIndex == -1 && frame.substepIndex == 0, QStringLiteral("Animation must start with its initial equilibrium"));
            } else {
                const auto& previous = restored.result.frames.back();
                const bool sameStage = frame.stageIndex == previous.stageIndex
                    && frame.substepCount == previous.substepCount && frame.substepIndex == previous.substepIndex + 1;
                const bool nextStage = frame.stageIndex == previous.stageIndex + 1 && frame.substepIndex == 1
                    && (previous.stageIndex == -1 || previous.substepIndex == previous.substepCount);
                require(sameStage || nextStage, QStringLiteral("Animation has missing or out-of-order substeps"));
            }
            frame.stageName = obj.value("stageName").toString();
            frame.residualNorm = obj.value("residualNorm").toDouble();
            require(frame.residualNorm >= 0, QStringLiteral("Negative residual norm"));
            frame.inputModel = modelAt(obj.value("model"));
            // Optional in version 1: archives written before stage loads carry
            // the complete legacy loads directly in their inputModel instead.
            if (obj.contains("loadState") || obj.contains("loadReferenceModel")) {
                require(obj.value("loadState").isObject() && !obj.value("loadState").toObject().isEmpty(), QStringLiteral("Missing frame stage loads"));
                frame.loadReferenceModel = modelAt(obj.value("loadReferenceModel"));
                frame.loadState = obj.value("loadState").toObject();
                validateLoadState(frame.loadState, *frame.loadReferenceModel);
            }
            QJsonObject tables;
            const auto refs = obj.value("tableRefs").toObject();
            for (auto it = refs.begin(); it != refs.end(); ++it) {
                require(integer(it.value()) && it.value().toInt() < values.size(), QStringLiteral("Invalid solver-table reference"));
                tables.insert(it.key(), values[it.value().toInt()]);
            }
            auto elementTable = tables.value("elementTable").toArray();
            require(obj.value("elementParameters").isArray(), QStringLiteral("Missing element parameters"));
            const auto params = obj.value("elementParameters").toArray();
            require(params.size() == elementTable.size(), QStringLiteral("Element parameter count mismatch"));
            for (int i = 0; i < params.size(); ++i) {
                vector(params[i], 3);
                auto row = elementTable[i].toArray();
                require(row.size() >= 6, QStringLiteral("Malformed element topology"));
                for (int k = 0; k < 3; ++k) row[2 + k] = params[i].toArray()[k];
                elementTable[i] = row;
            }
            tables.insert("elementTable", elementTable);
            auto result = obj.value("result").toObject();
            result.insert("tables", tables);
            validateResult(result, *frame.inputModel);
            frame.result = restoreResult(result);
            require(obj.value("lineRestLengths").isArray() && obj.value("supportTargets").isArray(), QStringLiteral("Missing construction parameters"));
            for (const auto& length : obj.value("lineRestLengths").toArray()) {
                vector(length, 2);
                const auto pair = length.toArray();
                const auto* element = frame.inputModel->findElement(pair[0].toInt());
                require(integer(pair[0], 1) && element && gt::model::isLineElement(*element)
                        && (element->analysisType != 1 || pair[1].toDouble() > 0)
                        && frame.lineRestLengths.emplace(pair[0].toInt(), pair[1].toDouble()).second,
                        QStringLiteral("Invalid or duplicate construction rest length"));
            }
            QSet<QString> supportKeys;
            for (const auto& target : obj.value("supportTargets").toArray()) {
                vector(target, 3);
                const auto row = target.toArray();
                require(integer(row[0], 1) && integer(row[1]) && row[1].toInt() <= 2, QStringLiteral("Invalid support target"));
                const auto* support = frame.inputModel->findConstraint(row[0].toInt());
                const QString key = QString::number(row[0].toInt()) + ':' + QString::number(row[1].toInt());
                require(support && support->fixedTranslations[static_cast<std::size_t>(row[1].toInt())]
                        && !supportKeys.contains(key), QStringLiteral("Missing, free or duplicate support target"));
                supportKeys.insert(key);
                frame.supportTargets.push_back({row[0].toInt(), row[1].toInt(), row[2].toDouble()});
            }
            restored.result.frames.push_back(std::move(frame));
        }
        require(!restored.result.success || !restored.result.frames.empty(), QStringLiteral("Successful run has no frames"));
        state = std::move(restored);
        return true;
    } catch (const std::exception& e) {
        if (error) *error = context + QStringLiteral(": ") + QString::fromUtf8(e.what());
        return false;
    }
}
} // namespace gt::construction
