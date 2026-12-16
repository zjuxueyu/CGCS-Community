#include "optimization/StructuralOptimizationStorage.h"

#include <QJsonArray>

#include <cmath>
#include <limits>

#include "io/ProjectFileService.h"

namespace gt::optimization {
namespace {

using Service = gt::analysis::StructuralOptimizationService;

constexpr int kVersion = 1;

QJsonArray idsToJson(const std::vector<int>& ids) {
    QJsonArray array;
    for (int id : ids) {
        array.push_back(id);
    }
    return array;
}

std::vector<int> idsFromJson(const QJsonValue& value) {
    std::vector<int> ids;
    for (const QJsonValue& item : value.toArray()) {
        const int id = item.toInt();
        if (id > 0) {
            ids.push_back(id);
        }
    }
    return ids;
}

// NaN (no explicit value) is left out; JSON has no NaN.
void insertFinite(QJsonObject* object, const QString& key, double value) {
    if (std::isfinite(value)) {
        object->insert(key, value);
    }
}

double finiteOrNan(const QJsonObject& object, const QString& key) {
    const QJsonValue value = object.value(key);
    return value.isDouble() ? value.toDouble() : std::numeric_limits<double>::quiet_NaN();
}

QJsonObject objectiveToJson(const Service::ObjectiveConfig& config) {
    QJsonObject object{{QStringLiteral("weight"), config.weight}};
    if (config.hasLimit) {
        object.insert(QStringLiteral("limit"), config.limit);
    }
    return object;
}

Service::ObjectiveConfig objectiveFromJson(const QJsonValue& value) {
    Service::ObjectiveConfig config;
    if (value.isObject()) {
        const QJsonObject object = value.toObject();
        config.weight = object.value(QStringLiteral("weight")).toDouble(0.0);
        if (object.contains(QStringLiteral("limit"))) {
            config.limit = object.value(QStringLiteral("limit")).toDouble();
            config.hasLimit = std::isfinite(config.limit) && config.limit > 0.0;
        }
    } else if (value.isDouble()) {
        config.weight = value.toDouble();
    } else if (value.isBool() && value.toBool()) {
        config.weight = 1.0;
    }
    return config;
}

QJsonObject objectiveValuesToJson(const Service::ObjectiveValues& values) {
    return {{QStringLiteral("displacementNorm"), values.displacementNorm},
            {QStringLiteral("maxDisplacement"), values.maxDisplacement},
            {QStringLiteral("forceUniformity"), values.forceUniformity}};
}

Service::ObjectiveValues objectiveValuesFromJson(const QJsonObject& object) {
    Service::ObjectiveValues values;
    values.displacementNorm = object.value(QStringLiteral("displacementNorm")).toDouble();
    values.maxDisplacement = object.value(QStringLiteral("maxDisplacement")).toDouble();
    values.forceUniformity = object.value(QStringLiteral("forceUniformity")).toDouble();
    return values;
}

} // namespace

QJsonObject StructuralOptimizationStorage::optionsToJson(const Options& options) {
    QJsonArray variables;
    for (const Service::ShapeVariable& variable : options.shapeVariables) {
        QJsonArray terms;
        for (const Service::VariableTerm& term : variable.terms) {
            QJsonObject item{{QStringLiteral("direction"), QJsonArray{term.direction(0), term.direction(1), term.direction(2)}},
                             {QStringLiteral("coefficient"), term.coefficient}};
            // A term moves one subnode or a whole rigid body.
            item.insert(term.nodeId > 0 ? QStringLiteral("nodeId") : QStringLiteral("subnodeId"),
                        term.nodeId > 0 ? term.nodeId : term.subnodeId);
            terms.push_back(item);
        }
        variables.push_back(QJsonObject{{QStringLiteral("name"), variable.name},
                                        {QStringLiteral("lowerBound"), variable.lowerBound},
                                        {QStringLiteral("upperBound"), variable.upperBound},
                                        {QStringLiteral("terms"), terms}});
    }
    QJsonArray groups;
    for (const Service::PrestressGroup& group : options.prestressGroups) {
        QJsonObject item{{QStringLiteral("name"), group.name},
                         {QStringLiteral("lineElementIds"), idsToJson(group.lineElementIds)}};
        insertFinite(&item, QStringLiteral("initialPrestress"), group.initialPrestress);
        insertFinite(&item, QStringLiteral("lowerBound"), group.lowerBound);
        insertFinite(&item, QStringLiteral("upperBound"), group.upperBound);
        groups.push_back(item);
    }
    QJsonArray loadCases;
    for (const Service::LoadCase& loadCase : options.loadCases) {
        QJsonArray factors;
        for (const auto& factor : loadCase.loadFactors) {
            factors.push_back(QJsonObject{{QStringLiteral("loadGroupId"), factor.loadGroupId},
                                          {QStringLiteral("factor"), factor.factor}});
        }
        loadCases.push_back(QJsonObject{{QStringLiteral("name"), loadCase.name},
                                        {QStringLiteral("loadFactors"), factors}});
    }
    return {{QStringLiteral("shapeVariables"), variables},
            {QStringLiteral("prestressGroups"), groups},
            {QStringLiteral("loadCases"), loadCases},
            {QStringLiteral("objectives"),
             QJsonObject{{QStringLiteral("displacementNorm"), objectiveToJson(options.displacementNorm)},
                         {QStringLiteral("maxDisplacement"), objectiveToJson(options.maxDisplacement)},
                         {QStringLiteral("forceUniformity"), objectiveToJson(options.forceUniformity)}}},
            {QStringLiteral("lineElementIdsForUniformity"), idsToJson(options.lineElementIdsForUniformity)},
            {QStringLiteral("keepCableTension"), options.keepCableTension},
            {QStringLiteral("maxIterations"), options.maxIterations}};
}

StructuralOptimizationStorage::Options StructuralOptimizationStorage::optionsFromJson(const QJsonObject& object) {
    Options options;
    for (const QJsonValue& value : object.value(QStringLiteral("shapeVariables")).toArray()) {
        const QJsonObject item = value.toObject();
        Service::ShapeVariable variable;
        variable.name = item.value(QStringLiteral("name")).toString();
        variable.lowerBound = item.value(QStringLiteral("lowerBound")).toDouble(variable.lowerBound);
        variable.upperBound = item.value(QStringLiteral("upperBound")).toDouble(variable.upperBound);
        for (const QJsonValue& termValue : item.value(QStringLiteral("terms")).toArray()) {
            const QJsonObject termObject = termValue.toObject();
            const QJsonArray direction = termObject.value(QStringLiteral("direction")).toArray();
            Service::VariableTerm term;
            term.subnodeId = termObject.value(QStringLiteral("subnodeId")).toInt();
            term.nodeId = termObject.value(QStringLiteral("nodeId")).toInt();
            if (direction.size() >= 3) {
                term.direction = gt::math::Vector3(direction.at(0).toDouble(),
                                                   direction.at(1).toDouble(),
                                                   direction.at(2).toDouble());
            }
            term.coefficient = termObject.value(QStringLiteral("coefficient")).toDouble(1.0);
            if (term.subnodeId > 0 || term.nodeId > 0) {
                variable.terms.push_back(term);
            }
        }
        options.shapeVariables.push_back(std::move(variable));
    }
    for (const QJsonValue& value : object.value(QStringLiteral("prestressGroups")).toArray()) {
        const QJsonObject item = value.toObject();
        Service::PrestressGroup group;
        group.name = item.value(QStringLiteral("name")).toString();
        group.lineElementIds = idsFromJson(item.value(QStringLiteral("lineElementIds")));
        group.initialPrestress = finiteOrNan(item, QStringLiteral("initialPrestress"));
        group.lowerBound = finiteOrNan(item, QStringLiteral("lowerBound"));
        group.upperBound = finiteOrNan(item, QStringLiteral("upperBound"));
        options.prestressGroups.push_back(std::move(group));
    }
    for (const QJsonValue& value : object.value(QStringLiteral("loadCases")).toArray()) {
        const QJsonObject item = value.toObject();
        Service::LoadCase loadCase;
        loadCase.name = item.value(QStringLiteral("name")).toString();
        for (const QJsonValue& factorValue : item.value(QStringLiteral("loadFactors")).toArray()) {
            const QJsonObject factor = factorValue.toObject();
            loadCase.loadFactors.push_back({factor.value(QStringLiteral("loadGroupId")).toInt(),
                                            factor.value(QStringLiteral("factor")).toDouble(1.0)});
        }
        options.loadCases.push_back(std::move(loadCase));
    }
    const QJsonObject objectives = object.value(QStringLiteral("objectives")).toObject();
    options.displacementNorm = objectiveFromJson(objectives.value(QStringLiteral("displacementNorm")));
    options.maxDisplacement = objectiveFromJson(objectives.value(QStringLiteral("maxDisplacement")));
    options.forceUniformity = objectiveFromJson(objectives.value(QStringLiteral("forceUniformity")));
    options.lineElementIdsForUniformity = idsFromJson(object.value(QStringLiteral("lineElementIdsForUniformity")));
    options.keepCableTension = object.value(QStringLiteral("keepCableTension")).toBool(false);
    options.maxIterations = object.value(QStringLiteral("maxIterations")).toInt(options.maxIterations);
    return options;
}

StructuralOptimizationStorage::Result StructuralOptimizationStorage::resultFromJson(const QJsonObject& object) {
    Result result;
    result.ok = object.value(QStringLiteral("ok")).toBool();
    result.applied = object.value(QStringLiteral("applied")).toBool();
    result.stopped = object.value(QStringLiteral("stopped")).toBool();
    result.feasible = object.value(QStringLiteral("feasible")).toBool();
    result.message = object.value(QStringLiteral("message")).toString();
    result.iterationCount = object.value(QStringLiteral("iterationCount")).toInt();
    result.bestScore = object.value(QStringLiteral("bestScore")).toDouble();
    result.objectives = objectiveValuesFromJson(object.value(QStringLiteral("objectives")).toObject());
    result.maxDisplacementSubnodeId = object.value(QStringLiteral("maxDisplacementSubnodeId")).toInt();
    for (const QJsonValue& value : object.value(QStringLiteral("variables")).toArray()) {
        const QJsonObject item = value.toObject();
        Service::VariableValue variable;
        variable.name = item.value(QStringLiteral("name")).toString();
        variable.prestress = item.value(QStringLiteral("kind")).toString() == QStringLiteral("prestress");
        variable.start = item.value(QStringLiteral("start")).toDouble();
        variable.value = item.value(QStringLiteral("value")).toDouble();
        variable.lowerBound = item.value(QStringLiteral("lowerBound")).toDouble();
        variable.upperBound = item.value(QStringLiteral("upperBound")).toDouble();
        variable.activeBound = item.value(QStringLiteral("activeBound")).toString();
        variable.boundGradient = item.value(QStringLiteral("boundGradient")).toDouble();
        result.variables.push_back(std::move(variable));
    }
    for (const QJsonValue& value : object.value(QStringLiteral("nodeUpdates")).toArray()) {
        const QJsonObject item = value.toObject();
        result.nodeUpdates.push_back({item.value(QStringLiteral("subnodeId")).toInt(),
                                      gt::math::Vector3(item.value(QStringLiteral("x")).toDouble(),
                                                        item.value(QStringLiteral("y")).toDouble(),
                                                        item.value(QStringLiteral("z")).toDouble())});
    }
    for (const QJsonValue& value : object.value(QStringLiteral("iterations")).toArray()) {
        const QJsonObject item = value.toObject();
        Service::Iteration iteration;
        iteration.index = item.value(QStringLiteral("index")).toInt();
        iteration.score = item.value(QStringLiteral("score")).toDouble();
        iteration.stepScale = item.value(QStringLiteral("stepScale")).toDouble();
        iteration.maxVariableStep = item.value(QStringLiteral("maxVariableStep")).toDouble();
        iteration.feasible = item.value(QStringLiteral("feasible")).toBool(true);
        iteration.compressedCableCount = item.value(QStringLiteral("compressedCableCount")).toInt();
        iteration.objectives = objectiveValuesFromJson(item.value(QStringLiteral("objectives")).toObject());
        result.iterations.push_back(iteration);
    }
    for (const QJsonValue& value : object.value(QStringLiteral("warnings")).toArray()) {
        result.warnings.push_back(value.toString());
    }
    return result;
}

QJsonObject StructuralOptimizationStorage::encode(const StructuralOptimizationState& state) {
    QJsonObject object{{QStringLiteral("version"), kVersion},
                       {QStringLiteral("settings"), state.settings},
                       {QStringLiteral("applied"), state.applied}};
    if (state.hasBaseline) {
        object.insert(QStringLiteral("baseline"), gt::io::ProjectFileService::modelObject(state.baseline));
        object.insert(QStringLiteral("baselineName"), state.baselineName);
    }
    if (state.hasResult) {
        object.insert(QStringLiteral("result"), state.result.toJson());
        object.insert(QStringLiteral("resultSettings"), state.resultSettings);
    }
    return object;
}

bool StructuralOptimizationStorage::decode(const QJsonObject& object,
                                           StructuralOptimizationState& state,
                                           QString* error) {
    StructuralOptimizationState decoded;
    if (object.isEmpty()) {
        state = std::move(decoded);
        return true;
    }
    if (object.value(QStringLiteral("version")).toInt() != kVersion) {
        if (error != nullptr) {
            *error = QStringLiteral("unsupported archive version %1").arg(object.value(QStringLiteral("version")).toInt());
        }
        return false;
    }
    if (object.contains(QStringLiteral("baseline"))) {
        QString modelError;
        if (!gt::io::ProjectFileService::loadModelObject(object.value(QStringLiteral("baseline")).toObject(),
                                                         decoded.baseline,
                                                         &modelError)) {
            if (error != nullptr) {
                *error = modelError;
            }
            return false;
        }
        decoded.hasBaseline = true;
        decoded.baselineName = object.value(QStringLiteral("baselineName")).toString();
    }
    decoded.settings = object.value(QStringLiteral("settings")).toObject();
    if (object.contains(QStringLiteral("result"))) {
        decoded.hasResult = true;
        decoded.result = resultFromJson(object.value(QStringLiteral("result")).toObject());
        decoded.resultSettings = object.value(QStringLiteral("resultSettings")).toObject();
    }
    decoded.applied = object.value(QStringLiteral("applied")).toBool(false);
    state = std::move(decoded);
    return true;
}

} // namespace gt::optimization
