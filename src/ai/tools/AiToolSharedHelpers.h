#pragma once

#include "analysis/FormFindingTypes.h"
#include "model/GuiModel.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QString>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <vector>

namespace gt::ai::tools {

struct FormFindingCounts {
    int type0Cables = 0;
    int type1Cables = 0;
    int type0Membranes = 0;
    int type1Membranes = 0;
};

inline FormFindingCounts formFindingCounts(const gt::model::GuiModel& model) {
    FormFindingCounts counts;
    for (const auto& e : model.elements()) {
        if (gt::model::isMembraneElement(e)) {
            if (e.analysisType == 0) ++counts.type0Membranes;
            if (e.analysisType == 1) ++counts.type1Membranes;
        } else if (gt::model::isLineElement(e) && gt::model::isCableRole(e.role)) {
            if (e.analysisType == 0) ++counts.type0Cables;
            if (e.analysisType == 1) ++counts.type1Cables;
        }
    }
    return counts;
}

inline int intFromJsonValue(const QJsonValue& value) {
    if (value.isDouble()) {
        return value.toInt();
    }
    if (value.isString()) {
        bool ok = false;
        const int id = value.toString().trimmed().toInt(&ok);
        return ok ? id : 0;
    }
    return 0;
}

inline std::vector<int> intVectorFromJsonArray(const QJsonArray& array) {
    std::vector<int> values;
    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& value : array) {
        const int id = intFromJsonValue(value);
        if (id > 0 && std::find(values.begin(), values.end(), id) == values.end()) {
            values.push_back(id);
        }
    }
    return values;
}

template <typename Container>
QJsonArray intContainerToJson(const Container& values) {
    QJsonArray array;
    for (int value : values) {
        array.push_back(value);
    }
    return array;
}

inline QJsonValue firstJsonValue(const QJsonObject& object, std::initializer_list<QString> keys) {
    for (const QString& key : keys) {
        if (object.contains(key)) {
            return object.value(key);
        }
    }
    return QJsonValue();
}

inline bool hasAnyJsonKey(const QJsonObject& object, std::initializer_list<QString> keys) {
    return !firstJsonValue(object, keys).isUndefined();
}

template <typename SolverOptions>
void applySolverOptionsFromJson(SolverOptions& options, const QJsonObject& object) {
    const QJsonValue solverAlgorithmValue =
        firstJsonValue(object,
                       {QStringLiteral("solverAlgorithm"),
                        QStringLiteral("formFindingSolverAlgorithm"),
                        QStringLiteral("algorithm")});
    const QString solverAlgorithm = solverAlgorithmValue.toString().trimmed();
    if (!solverAlgorithm.isEmpty()) {
        options.solverAlgorithm = gt::analysis::normalizedFormFindingAlgorithm(solverAlgorithm);
    }

    auto applyPositiveDouble = [&object](double& target,
                                         std::initializer_list<QString> keys,
                                         bool allowZero = false) {
        const QJsonValue value = firstJsonValue(object, keys);
        if (value.isUndefined()) {
            return;
        }
        const double number = value.toDouble(target);
        if (std::isfinite(number) && (allowZero ? number >= 0.0 : number > 0.0)) {
            target = number;
        }
    };
    auto applyPositiveInt = [&object](int& target, std::initializer_list<QString> keys) {
        const QJsonValue value = firstJsonValue(object, keys);
        if (value.isUndefined()) {
            return;
        }
        const int number = value.toInt(target);
        if (number > 0) {
            target = number;
        }
    };
    auto applyBool = [&object](bool& target, std::initializer_list<QString> keys) {
        const QJsonValue value = firstJsonValue(object, keys);
        if (!value.isUndefined() && value.isBool()) {
            target = value.toBool(target);
        }
    };

    applyPositiveInt(options.maxIterations,
                     {QStringLiteral("maxIterations"),
                      QStringLiteral("solverMaxIterations"),
                      QStringLiteral("staticMaxIterations"),
                      QStringLiteral("formFindingMaxIterations"),
                      QStringLiteral("maximumIterations")});
    applyBool(options.autoResidualTolerance,
              {QStringLiteral("autoResidualTolerance"),
               QStringLiteral("adaptiveResidualTolerance"),
               QStringLiteral("useAdaptiveResidualTolerance")});
    applyPositiveDouble(options.residualTolerance,
                        {QStringLiteral("residualTolerance"),
                         QStringLiteral("formFindingResidualTolerance"),
                         QStringLiteral("solverResidualTolerance")});
    applyPositiveDouble(options.stepTolerance,
                        {QStringLiteral("stepTolerance"),
                         QStringLiteral("formFindingStepTolerance"),
                         QStringLiteral("solverStepTolerance")});
    applyPositiveDouble(options.initialLambda,
                        {QStringLiteral("initialLambda"),
                         QStringLiteral("lmInitialLambda")});
    applyPositiveDouble(options.lambdaFactor,
                        {QStringLiteral("lambdaFactor"),
                         QStringLiteral("lmLambdaFactor")});
    applyPositiveDouble(options.maxLambda,
                        {QStringLiteral("maxLambda"),
                         QStringLiteral("lmMaxLambda")});
    applyPositiveDouble(options.minLambda,
                        {QStringLiteral("minLambda"),
                         QStringLiteral("lmMinLambda")});
    applyPositiveDouble(options.finiteDifferenceStep,
                        {QStringLiteral("finiteDifferenceStep"),
                         QStringLiteral("fdStep")});
}

template <typename SolverOptions>
QJsonObject solverOptionsToJson(const SolverOptions& options) {
    QJsonObject object;
    object.insert(QStringLiteral("solverAlgorithm"), options.solverAlgorithm);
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

QJsonArray loadGroupCandidatesJson(const gt::model::GuiModel& model);

} // namespace gt::ai::tools
