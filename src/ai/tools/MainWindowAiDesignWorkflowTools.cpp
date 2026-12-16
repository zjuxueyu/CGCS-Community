#include "MainWindow.h"

#include "ai/tools/AiToolSharedHelpers.h"

#include "ai/AiToolHelpers.h"
#include "analysis/SectionOptimizationService.h"
#include "dialogs/SectionOptimizationMonitorDialog.h"
#include "model/FormFindingResultApplier.h"
#include "model/MembraneDirectionFieldService.h"
#include "model/RealJointBuilder.h"
#include "model/SectionLibraryService.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QPointer>
#include <QRegularExpression>
#include <QSet>

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace {

QJsonObject circularTubeSectionParameters(const QJsonObject& section) {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
    double outerDiameter = section.value(QStringLiteral("outerDiameter_m")).toDouble(0.0);
    if (!(outerDiameter > 0.0)) {
        outerDiameter = section.value(QStringLiteral("outerDiameterMm")).toDouble(0.0) * 1.0e-3;
    }
    double thickness = section.value(QStringLiteral("thickness_m")).toDouble(0.0);
    if (!(thickness > 0.0)) {
        thickness = section.value(QStringLiteral("thicknessMm")).toDouble(0.0) * 1.0e-3;
    }
    double innerDiameter = section.value(QStringLiteral("innerDiameter_m")).toDouble(-1.0);
    if (!(innerDiameter >= 0.0)) {
        innerDiameter = std::max(0.0, outerDiameter - 2.0 * thickness);
    }
    parameters.insert(QStringLiteral("outerDiameter"), std::max(0.0, outerDiameter));
    parameters.insert(QStringLiteral("innerDiameter"), std::clamp(innerDiameter, 0.0, std::max(0.0, outerDiameter)));
    return parameters;
}

QJsonObject circularSolidSectionParametersFromArea(double area) {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
    const double diameter = area > 0.0 && std::isfinite(area)
                                ? std::sqrt(4.0 * area / 3.14159265358979323846)
                                : 0.0;
    parameters.insert(QStringLiteral("outerDiameter"), diameter);
    parameters.insert(QStringLiteral("innerDiameter"), 0.0);
    return parameters;
}

gt::math::Matrix diagonalMatrix(int size, double diagonalValue) {
    if (size <= 0) {
        return gt::math::Matrix();
    }
    gt::math::Matrix matrix = gt::math::Matrix::Zero(size, size);
    for (int i = 0; i < size; ++i) {
        matrix(i, i) = diagonalValue;
    }
    return matrix;
}

} // namespace

void MainWindow::registerAiDesignWorkflowTools() {
    auto toJsonArray = [](const auto& values) {
        return gt::ai::tools::intContainerToJson(values);
    };
    auto intFromJsonValue = [](const QJsonValue& value) {
        return gt::ai::tools::intFromJsonValue(value);
    };
    auto toIntVector = [](const QJsonArray& array) {
        return gt::ai::tools::intVectorFromJsonArray(array);
    };
    auto toQVector = [intFromJsonValue](const QJsonArray& array) {
        QVector<int> values;
        QSet<int> seen;
        for (const QJsonValue& value : array) {
            const int id = intFromJsonValue(value);
            if (id > 0 && !seen.contains(id)) {
                seen.insert(id);
                values.push_back(id);
            }
        }
        return values;
    };
    auto compactAiLineElementName = [this](const QString& role) {
        const QString normalizedRole = gt::model::normalizedLineElementRole(role);
        const bool isStrut = gt::model::isStrutRole(normalizedRole);
        const QString prefix = isStrut ? QStringLiteral("杆") : QStringLiteral("索");
        int nextIndex = 1;
        for (const gt::model::Element& element : guiModel_.elements()) {
            if (!gt::model::isLineElement(element)) {
                continue;
            }
            const QString name = element.name.trimmed();
            if (!name.startsWith(prefix)) {
                continue;
            }
            bool ok = false;
            const int index = name.mid(prefix.size()).toInt(&ok);
            if (ok) {
                nextIndex = std::max(nextIndex, index + 1);
            }
        }
        return QStringLiteral("%1%2").arg(prefix).arg(nextIndex);
    };
    auto compactAiBeamElementName = [this]() {
        int nextIndex = 1;
        for (const gt::model::BeamElement& beam : guiModel_.beamElements()) {
            const QString name = beam.name.trimmed();
            if (!name.startsWith(QStringLiteral("梁"))) {
                continue;
            }
            bool ok = false;
            const int index = name.mid(QStringLiteral("梁").size()).toInt(&ok);
            if (ok) {
                nextIndex = std::max(nextIndex, index + 1);
            }
        }
        return QStringLiteral("梁%1").arg(nextIndex);
    };
    auto vec3 = [](const QJsonObject& object, const char* xKey, const char* yKey, const char* zKey) {
        return QVector3D(static_cast<float>(object.value(QLatin1String(xKey)).toDouble()),
                         static_cast<float>(object.value(QLatin1String(yKey)).toDouble()),
                         static_cast<float>(object.value(QLatin1String(zKey)).toDouble()));
    };
    auto toVector3 = [](const QJsonObject& object, const char* xKey, const char* yKey, const char* zKey) {
        return gt::math::Vector3(object.value(QLatin1String(xKey)).toDouble(),
                                 object.value(QLatin1String(yKey)).toDouble(),
                                 object.value(QLatin1String(zKey)).toDouble());
    };
    auto vector3ToJson = [](const gt::math::Vector3& value) {
        QJsonArray array;
        array.push_back(value.x());
        array.push_back(value.y());
        array.push_back(value.z());
        return array;
    };
    auto qVector3ToJson = [](const QVector3D& value) {
        QJsonArray array;
        array.push_back(value.x());
        array.push_back(value.y());
        array.push_back(value.z());
        return array;
    };
    auto finishStructuralMutation = [this]() {
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
    };
    auto finishAnalysisInputMutation = [this]() {
        refreshModelTreeView();
        markProjectDirty();
    };
    auto toIdJsonArray = [](const std::vector<int>& values) {
        return gt::ai::tools::intContainerToJson(values);
    };
    auto jsonVector = [](const QVector3D& value) {
        QJsonArray array;
        array.push_back(value.x());
        array.push_back(value.y());
        array.push_back(value.z());
        return array;
    };
    auto jsonVectorPrecise = [](const gt::math::Vector3& value) {
        QJsonArray array;
        array.push_back(value.x());
        array.push_back(value.y());
        array.push_back(value.z());
        return array;
    };
    auto jsonVecFromObject = [](const QJsonObject& object,
                                const QString& arrayKey,
                                const char* xKey,
                                const char* yKey,
                                const char* zKey,
                                const QVector3D& fallback) {
        const QJsonArray array = object.value(arrayKey).toArray();
        if (array.size() >= 3) {
            return QVector3D(static_cast<float>(array[0].toDouble(fallback.x())),
                             static_cast<float>(array[1].toDouble(fallback.y())),
                             static_cast<float>(array[2].toDouble(fallback.z())));
        }
        return QVector3D(static_cast<float>(object.value(QLatin1String(xKey)).toDouble(fallback.x())),
                         static_cast<float>(object.value(QLatin1String(yKey)).toDouble(fallback.y())),
                         static_cast<float>(object.value(QLatin1String(zKey)).toDouble(fallback.z())));
    };
    auto readBool3 = [](const QJsonObject& object,
                        const QString& arrayKey,
                        const char* xKey,
                        const char* yKey,
                        const char* zKey,
                        const std::array<bool, 3>& fallback) {
        std::array<bool, 3> values = fallback;
        const QJsonArray array = object.value(arrayKey).toArray();
        if (array.size() >= 3) {
            values[0] = array[0].toBool(values[0]);
            values[1] = array[1].toBool(values[1]);
            values[2] = array[2].toBool(values[2]);
            return values;
        }
        if (object.contains(QLatin1String(xKey))) {
            values[0] = object.value(QLatin1String(xKey)).toBool(values[0]);
        }
        if (object.contains(QLatin1String(yKey))) {
            values[1] = object.value(QLatin1String(yKey)).toBool(values[1]);
        }
        if (object.contains(QLatin1String(zKey))) {
            values[2] = object.value(QLatin1String(zKey)).toBool(values[2]);
        }
        return values;
    };
    auto loadGroupCandidatesJson = [this]() {
        return gt::ai::tools::loadGroupCandidatesJson(guiModel_);
    };
    auto workflowSemanticJson = [](const QString& workflowKey) {
        const QString key = workflowKey.trimmed().toLower();
        QJsonObject item;
        item.insert(QStringLiteral("module"), QStringLiteral("design"));
        item.insert(QStringLiteral("notStaticAnalysis"), true);
        if (key == QStringLiteral("parameter")) {
            item.insert(QStringLiteral("workflowCn"), QStringLiteral("参数找形"));
            item.insert(QStringLiteral("workflowEn"), QStringLiteral("parameter form finding"));
            item.insert(QStringLiteral("workflowIntent"), QStringLiteral("form_finding"));
            item.insert(QStringLiteral("canonicalUserIntent"), QStringLiteral("找形"));
            item.insert(QStringLiteral("canonicalTool"), QStringLiteral("design.run_workflow"));
            item.insert(QStringLiteral("canonicalWorkflow"), QStringLiteral("parameter"));
            item.insert(QStringLiteral("canonicalStepKey"), QStringLiteral("equilibrium"));
            item.insert(QStringLiteral("usage"),
                        QStringLiteral("Use for user requests such as 找形, 平衡找形, equilibrium shape search. Do not use for 静力分析."));
        } else if (key == QStringLiteral("shape")) {
            item.insert(QStringLiteral("functionCn"), QStringLiteral("驱动模拟"));
            item.insert(QStringLiteral("workflowEn"), QStringLiteral("force-finding design workflow"));
            item.insert(QStringLiteral("workflowIntent"), QStringLiteral("force_finding_design"));
            item.insert(QStringLiteral("canonicalUserIntent"), QStringLiteral("找力"));
            item.insert(QStringLiteral("canonicalTool"), QStringLiteral("design.run_task"));
            item.insert(QStringLiteral("canonicalWorkflow"), QStringLiteral("shape"));
            item.insert(QStringLiteral("canonicalStepKey"), QStringLiteral("selfstress"));
            item.insert(QStringLiteral("usage"),
                        QStringLiteral("Use only when the user explicitly asks for the Design workflow forceopt step. 预应力优化/索力优化/形状优化 uses structure.optimize."));
        } else if (key == QStringLiteral("topology")) {
            item.insert(QStringLiteral("workflowCn"), QStringLiteral("拓扑寻找"));
            item.insert(QStringLiteral("workflowEn"), QStringLiteral("topology finding"));
            item.insert(QStringLiteral("workflowIntent"), QStringLiteral("topology_finding"));
            item.insert(QStringLiteral("canonicalUserIntent"), QStringLiteral("找拓扑"));
            item.insert(QStringLiteral("canonicalTool"), QStringLiteral("design.run_workflow"));
            item.insert(QStringLiteral("canonicalWorkflow"), QStringLiteral("topology"));
            item.insert(QStringLiteral("canonicalStepKey"), QStringLiteral("topology"));
            item.insert(QStringLiteral("usage"),
                        QStringLiteral("Use only when the user explicitly asks for the Design workflow forceopt step. 预应力优化/索力优化/形状优化 uses structure.optimize."));
        }
        return item;
    };
    auto designIntentMappingsJson = []() {
        auto runWorkflowParams = [](const QString& workflow, bool includeStability = false) {
            QJsonObject parameters;
            parameters.insert(QStringLiteral("workflow"), workflow);
            parameters.insert(QStringLiteral("includeStability"), includeStability);
            return parameters;
        };
        auto selector = [](const QString& workflowKey, const QString& stepKey) {
            QJsonObject object;
            object.insert(QStringLiteral("workflowKey"), workflowKey);
            object.insert(QStringLiteral("stepKey"), stepKey);
            return object;
        };
        QJsonArray mappings;
        QJsonObject form;
        form.insert(QStringLiteral("userSays"), QStringLiteral("找形 / 平衡找形 / form finding"));
        form.insert(QStringLiteral("meaning"), QStringLiteral("Design form finding, not static analysis."));
        form.insert(QStringLiteral("tool"), QStringLiteral("design.run_workflow"));
        form.insert(QStringLiteral("parameters"), runWorkflowParams(QStringLiteral("parameter")));
        form.insert(QStringLiteral("doNotUse"), QStringLiteral("workflow='shape', workflow='topology', typeKey='formfinding'"));
        mappings.push_back(form);

        QJsonObject force;
        force.insert(QStringLiteral("doNotUse"), QStringLiteral("workflowKey='topology', typeKey='forcefinding', analysis.create_static_task"));
        force.insert(QStringLiteral("meaning"), QStringLiteral("Shape workflow self-stress / force finding, not topology workflow and not static analysis."));
        force.insert(QStringLiteral("queryFirst"), QStringLiteral("design.query_tasks"));
        force.insert(QStringLiteral("runTool"), QStringLiteral("design.run_task"));
        force.insert(QStringLiteral("selector"), selector(QStringLiteral("shape"), QStringLiteral("selfstress")));
        force.insert(QStringLiteral("doNotUse"), QStringLiteral("workflowKey='topology', typeKey='forcefinding', analysis.create_static_task"));
        mappings.push_back(force);

        QJsonObject topology;
        topology.insert(QStringLiteral("doNotUse"), QStringLiteral("workflow='shape', stepKey='selfstress', typeKey='topologyfinding'"));
        topology.insert(QStringLiteral("meaning"), QStringLiteral("Topology finding workflow."));
        topology.insert(QStringLiteral("tool"), QStringLiteral("design.run_workflow"));
        topology.insert(QStringLiteral("parameters"), runWorkflowParams(QStringLiteral("topology")));
        topology.insert(QStringLiteral("doNotUse"), QStringLiteral("workflow='shape', stepKey='selfstress', typeKey='topologyfinding'"));
        mappings.push_back(topology);

        QJsonObject staticAnalysis;
        staticAnalysis.insert(QStringLiteral("userSays"), QStringLiteral("静力分析 / 荷载分析 / 位移内力响应"));
        staticAnalysis.insert(QStringLiteral("meaning"), QStringLiteral("Static load-response analysis, not a design workflow."));
        staticAnalysis.insert(QStringLiteral("tool"), QStringLiteral("analysis.create_static_task"));
        staticAnalysis.insert(QStringLiteral("doNotUse"), QStringLiteral("design.run_workflow, design.run_task"));
        mappings.push_back(staticAnalysis);
        return mappings;
    };
    auto designTaskSemanticJson = [](const gt::design::ParameterDesignTask& task, const QString& workflowKey) {
        QJsonObject item;
        item.insert(QStringLiteral("module"), QStringLiteral("design"));
        item.insert(QStringLiteral("notStaticAnalysis"), true);
        const QString workflow = workflowKey.trimmed().toLower();
        item.insert(QStringLiteral("workflowKey"), workflow);
        QJsonObject canonicalSelector;
        canonicalSelector.insert(QStringLiteral("workflowKey"), workflow);
        item.insert(QStringLiteral("aiInputWarning"),
                    QStringLiteral("Do not pass typeKey as an AI input key. Use workflow/workflowKey plus stepKey or taskId."));
        const QString stepKey = task.stepKey.trimmed().toLower();
        const QString typeKey = task.typeKey.trimmed().toLower();
        if (stepKey == QStringLiteral("initiallagrange") || typeKey == QStringLiteral("initiallagrange")) {
            item.insert(QStringLiteral("intentKey"), QStringLiteral("analysis_task"));
            item.insert(QStringLiteral("functionEn"), QStringLiteral("estimate initial Lagrange multipliers"));
            item.insert(QStringLiteral("intentKey"), QStringLiteral("initial_guess_estimation"));
            canonicalSelector.insert(QStringLiteral("stepKey"), QStringLiteral("initiallagrange"));
        } else if (stepKey == QStringLiteral("topology") || typeKey == QStringLiteral("topologyfinding")) {
            item.insert(QStringLiteral("functionCn"), QStringLiteral("拓扑寻找"));
            item.insert(QStringLiteral("functionEn"), QStringLiteral("topology finding"));
            item.insert(QStringLiteral("intentKey"), QStringLiteral("topology_finding"));
            canonicalSelector.insert(QStringLiteral("workflowKey"), QStringLiteral("topology"));
            canonicalSelector.insert(QStringLiteral("stepKey"), QStringLiteral("topology"));
        } else if (stepKey == QStringLiteral("selfstress") || typeKey == QStringLiteral("forcefinding")) {
            if (workflow == QStringLiteral("topology")) {
                item.insert(QStringLiteral("functionCn"), QStringLiteral("拓扑流程自应力步骤"));
                item.insert(QStringLiteral("intentKey"), QStringLiteral("topology_selfstress_step"));
                item.insert(QStringLiteral("usage"),
                        QStringLiteral("Use only when the user explicitly asks for the Design workflow forceopt step. 预应力优化/索力优化/形状优化 uses structure.optimize."));
            } else {
                item.insert(QStringLiteral("functionCn"), QStringLiteral("找力 / 自应力模态"));
                item.insert(QStringLiteral("intentKey"), QStringLiteral("force_finding"));
                item.insert(QStringLiteral("usage"),
                        QStringLiteral("Use only when the user explicitly asks for the Design workflow forceopt step. 预应力优化/索力优化/形状优化 uses structure.optimize."));
            }
            item.insert(QStringLiteral("functionEn"), QStringLiteral("self-stress / force finding"));
            canonicalSelector.insert(QStringLiteral("stepKey"), QStringLiteral("selfstress"));
        } else if (stepKey == QStringLiteral("forceopt") || typeKey == QStringLiteral("applyprestress")) {
            item.insert(QStringLiteral("intentKey"), QStringLiteral("analysis_task"));
            item.insert(QStringLiteral("functionEn"), QStringLiteral("Design force optimization step"));
            item.insert(QStringLiteral("intentKey"), QStringLiteral("design_force_optimization"));
            item.insert(QStringLiteral("usage"),
                        QStringLiteral("Use only when the user explicitly asks for the Design workflow forceopt step. 预应力优化/索力优化/形状优化 uses structure.optimize."));
            canonicalSelector.insert(QStringLiteral("stepKey"), QStringLiteral("forceopt"));
        } else if (stepKey == QStringLiteral("equilibrium") || typeKey == QStringLiteral("formfinding")) {
            item.insert(QStringLiteral("functionCn"), QStringLiteral("找形 / 平衡求解"));
            item.insert(QStringLiteral("functionEn"), QStringLiteral("form finding / equilibrium solve"));
            item.insert(QStringLiteral("intentKey"), QStringLiteral("form_finding"));
            canonicalSelector.insert(QStringLiteral("stepKey"), QStringLiteral("equilibrium"));
        } else if (stepKey == QStringLiteral("stability") || typeKey == QStringLiteral("stabilityanalysis")) {
            item.insert(QStringLiteral("functionCn"), QStringLiteral("稳定性分析"));
            item.insert(QStringLiteral("functionEn"), QStringLiteral("stability analysis"));
            item.insert(QStringLiteral("intentKey"), QStringLiteral("stability_analysis"));
            canonicalSelector.insert(QStringLiteral("stepKey"), QStringLiteral("stability"));
        } else {
            item.insert(QStringLiteral("functionCn"), task.name);
            item.insert(QStringLiteral("functionEn"), task.name);
            item.insert(QStringLiteral("intentKey"), QStringLiteral("design_task"));
            canonicalSelector.insert(QStringLiteral("stepKey"), stepKey);
        }
        item.insert(QStringLiteral("canonicalSelector"), canonicalSelector);
        item.insert(QStringLiteral("recommendedTool"), QStringLiteral("design.run_task"));
        return item;
    };
    auto analysisTaskSemanticJson = [](const gt::analysis::AnalysisTask& task) {
        QJsonObject item;
        item.insert(QStringLiteral("module"), QStringLiteral("analysis"));
        item.insert(QStringLiteral("notDesignWorkflow"), true);
        const QString typeKey = task.typeKey.trimmed().toLower();
        if (typeKey == QStringLiteral("static")) {
            item.insert(QStringLiteral("functionCn"), QStringLiteral("静力分析"));
            item.insert(QStringLiteral("functionEn"), QStringLiteral("static analysis"));
            item.insert(QStringLiteral("intentKey"), QStringLiteral("static_analysis"));
            item.insert(QStringLiteral("recommendedTool"), QStringLiteral("analysis.run_task"));
        } else if (typeKey == QStringLiteral("drivensimulation")) {
            item.insert(QStringLiteral("functionCn"), QStringLiteral("驱动模拟"));
            item.insert(QStringLiteral("functionEn"), QStringLiteral("driven simulation"));
            item.insert(QStringLiteral("intentKey"), QStringLiteral("driven_simulation"));
            item.insert(QStringLiteral("recommendedTool"), QStringLiteral("analysis.run_task"));
        } else {
            item.insert(QStringLiteral("functionCn"), task.name);
            item.insert(QStringLiteral("functionEn"), task.name);
            item.insert(QStringLiteral("intentKey"), QStringLiteral("analysis_task"));
        }
        return item;
    };
    auto activeLineInputJson = [this](const gt::model::Element& element) {
        QJsonObject activeInput;
        if (element.analysisType == 0) {
            activeInput.insert(QStringLiteral("kind"), QStringLiteral("forceValue"));
            activeInput.insert(QStringLiteral("forceValue"), element.forceValue);
            return activeInput;
        }
        activeInput.insert(QStringLiteral("kind"), QStringLiteral("initialStrain"));
        activeInput.insert(QStringLiteral("initialStrain"),
                           gt::model::initialStrainFromRestLength(guiModel_.sequenceLengthPrecise(element.subnodeIds),
                                                                  element.restLength));
        return activeInput;
    };
    auto validateLineElementCreateInput = [](const QJsonObject& object) {
        if (object.contains(QStringLiteral("restLength"))) {
            return QStringLiteral("restLength is not accepted for AI line-element creation. Use initialStrain for type1 line elements.");
        }
        const int analysisType = object.value(QStringLiteral("analysisType")).toInt(1) == 0 ? 0 : 1;
        const bool hasForceValue = object.contains(QStringLiteral("forceValue"));
        const bool hasInitialStrain = object.contains(QStringLiteral("initialStrain"));
        if (hasForceValue && hasInitialStrain) {
            return QStringLiteral("Do not pass both initialStrain and forceValue. Type1 uses initialStrain; type0 uses forceValue.");
        }
        if (analysisType == 1 && hasForceValue) {
            return QStringLiteral("forceValue is not accepted for type1 line elements. Use initialStrain, or explicitly create analysisType 0.");
        }
        if (analysisType == 0 && hasInitialStrain) {
            return QStringLiteral("initialStrain is not accepted for type0 line elements. Use forceValue, or explicitly create analysisType 1.");
        }
        return QString();
    };
    auto validateLineElementMutationInput =
        [this](const std::vector<int>& ids, const QJsonObject& parameters, const QString& operationName) {
            if (parameters.contains(QStringLiteral("restLength"))) {
                return QStringLiteral("restLength is not accepted for AI line-element %1. Use initialStrain for type1 line elements.")
                    .arg(operationName);
            }
            const bool hasForceValue = parameters.contains(QStringLiteral("forceValue"));
            const bool hasInitialStrain = parameters.contains(QStringLiteral("initialStrain"));
            if (hasForceValue && hasInitialStrain) {
                return QStringLiteral("Do not pass both initialStrain and forceValue. Type1 uses initialStrain; type0 uses forceValue.");
            }
            if (!hasForceValue && !hasInitialStrain) {
                return QString();
            }

            const bool switchesType = parameters.contains(QStringLiteral("analysisType"));
            const int targetType = parameters.value(QStringLiteral("analysisType")).toInt(1) == 0 ? 0 : 1;
            if (switchesType) {
                if (targetType == 1 && hasForceValue) {
                    return QStringLiteral("forceValue is not accepted when switching line elements to type1. Use initialStrain.");
                }
                if (targetType == 0 && hasInitialStrain) {
                    return QStringLiteral("initialStrain is not accepted when switching line elements to type0. Use forceValue.");
                }
                return QString();
            }

            bool hasType0 = false;
            bool hasType1 = false;
            for (int id : ids) {
                const gt::model::Element* element = guiModel_.findElement(id);
                if (element == nullptr || gt::model::isMembraneElement(*element)) {
                    continue;
                }
                if (element->analysisType == 0) {
                    hasType0 = true;
                } else {
                    hasType1 = true;
                }
            }
            if (hasForceValue && hasType1) {
                return QStringLiteral("forceValue is not accepted for type1 line elements. Use initialStrain, or explicitly switch analysisType to 0.");
            }
            if (hasInitialStrain && hasType0) {
                return QStringLiteral("initialStrain is not accepted for type0 line elements. Use forceValue, or explicitly switch analysisType to 1.");
            }
            if ((hasForceValue || hasInitialStrain) && hasType0 && hasType1) {
                return QStringLiteral("Line-element force/strain updates must be grouped by analysisType, or explicitly set analysisType in the same call.");
            }
            return QString();
        };
    auto initialStrainPreservingLineAxialRigidity =
        [this](const gt::model::Element& element, double newElasticModulus, double newArea) -> std::optional<double> {
            if (element.analysisType != 1
                || !std::isfinite(newElasticModulus)
                || !std::isfinite(newArea)
                || newElasticModulus <= 0.0
                || newArea <= 0.0) {
                return std::nullopt;
            }
            const double currentLength = guiModel_.sequenceLengthPrecise(element.subnodeIds);
            const double currentInitialStrain =
                gt::model::initialStrainFromRestLength(currentLength, element.restLength);
            if (!std::isfinite(currentInitialStrain)) {
                return std::nullopt;
            }
            const double oldElasticModulus =
                (std::isfinite(element.elasticModulus) && element.elasticModulus > 0.0)
                    ? element.elasticModulus
                    : 0.0;
            const double oldArea =
                (std::isfinite(element.area) && element.area > 0.0)
                    ? element.area
                    : 0.0;
            const double oldAxialRigidity =
                (oldElasticModulus > 0.0 && oldArea > 0.0)
                    ? oldElasticModulus * oldArea
                    : ((std::isfinite(element.stiffness) && element.stiffness > 0.0)
                           ? element.stiffness
                           : 0.0);
            const double newAxialRigidity = newElasticModulus * newArea;
            if (!std::isfinite(oldAxialRigidity)
                || !std::isfinite(newAxialRigidity)
                || oldAxialRigidity <= 0.0
                || newAxialRigidity <= 0.0) {
                return std::nullopt;
            }
            const double preservedValue = oldAxialRigidity * currentInitialStrain;
            const double newInitialStrain = preservedValue / newAxialRigidity;
            if (!std::isfinite(newInitialStrain) || newInitialStrain <= -1.0) {
                return std::nullopt;
            }
            return newInitialStrain;
        };
    auto hasAnyJsonKey = [](const QJsonObject& object, std::initializer_list<QString> keys) {
        return gt::ai::tools::hasAnyJsonKey(object, keys);
    };
    auto applySolverOptionsFromJson = [](auto& options, const QJsonObject& object) {
        gt::ai::tools::applySolverOptionsFromJson(options, object);
    };
    auto solverOptionsToJson = [](const auto& options) {
        return gt::ai::tools::solverOptionsToJson(options);
    };
    auto loadCasesFromJson = [](const QJsonObject& parameters) {
        auto applyLoadFactors =
            [](gt::analysis::SectionOptimizationService::LoadCase* loadCase,
               const QJsonObject& object) {
                if (loadCase == nullptr) {
                    return;
                }
                const QJsonArray factorArray = object.value(QStringLiteral("loadFactors")).toArray();
                QSet<int> ids;
                for (const QJsonValue& factorValue : factorArray) {
                    const QJsonObject factorObject = factorValue.toObject();
                    const int loadGroupId = factorObject.value(QStringLiteral("loadGroupId")).toInt(0);
                    const double factor = factorObject.value(QStringLiteral("factor")).toDouble(1.0);
                    if (loadGroupId <= 0 || ids.contains(loadGroupId)) {
                        continue;
                    }
                    ids.insert(loadGroupId);
                    loadCase->loadFactors.push_back({loadGroupId, factor});
                }
            };
        std::vector<gt::analysis::SectionOptimizationService::LoadCase> loadCases;
        const QJsonArray array = parameters.value(QStringLiteral("loadCases")).toArray();
        loadCases.reserve(static_cast<std::size_t>(array.size()));
        for (const QJsonValue& value : array) {
            const QJsonObject object = value.toObject();
            gt::analysis::SectionOptimizationService::LoadCase loadCase;
            loadCase.name = object.value(QStringLiteral("name")).toString();
            applyLoadFactors(&loadCase, object);
            if (!loadCase.loadFactors.empty()) {
                loadCases.push_back(std::move(loadCase));
            }
        }
        return loadCases;
    };
    auto ensureEquilibriumDesignedModelForSectionOptimization = [this]() -> bool {
        if (designedModel() != nullptr
            && !isDesignedModelModellingBaseline()
            && hasAnalysisReadyDesignedModel()) {
            return true;
        }

        ensureParameterWorkflow();
        const int equilibriumIdx = gt::design::findStepIndex(parameterDesignState_, QStringLiteral("equilibrium"));
        if (equilibriumIdx >= 0
            && parameterDesignState_.tasks[equilibriumIdx].hasFormFindingResult
            && gt::design::normalizedTaskStatus(parameterDesignState_.tasks[equilibriumIdx].runtimeStatus)
                   == QStringLiteral("completed")
            && hasDesignedModelForWorkflow(QStringLiteral("parameter"))
            && designedModel() != nullptr
            && !isDesignedModelModellingBaseline()) {
            return true;
        }
        gt::design::ParameterDesignTask* equilibriumTask = nullptr;
        if (equilibriumIdx >= 0) {
            equilibriumTask = &parameterDesignState_.tasks[equilibriumIdx];
        }
        if (equilibriumTask == nullptr) {
            return false;
        }
        return executeParameterFormFindingTask(*equilibriumTask);
    };
    auto applyOptimizedSectionsToModellingModel =
        [this, initialStrainPreservingLineAxialRigidity](
            const gt::model::GuiModel& optimizedModel,
            const gt::analysis::SectionOptimizationService::Result& result) {
            int updatedBeamCount = 0;
            int updatedLineCount = 0;
            QSet<int> changedBeamIds;
            QSet<int> changedLineIds;
            QHash<int, QString> beamSectionNames;
            QHash<int, QString> lineSectionNames;
            QHash<int, QJsonObject> beamSectionParameters;
            QHash<int, QJsonObject> lineSectionParameters;
            const auto collectAssignment = [&beamSectionNames, &lineSectionNames](
                                               const gt::analysis::SectionOptimizationService::ApplyAction& action) {
                if (action.targetId <= 0 || action.sectionName.trimmed().isEmpty()) {
                    return;
                }
                if (action.targetKind == QStringLiteral("beam")) {
                    beamSectionNames.insert(action.targetId, action.sectionName.trimmed());
                } else if (action.targetKind == QStringLiteral("line")) {
                    lineSectionNames.insert(action.targetId, action.sectionName.trimmed());
                }
            };
            const auto collectSectionParameters = [&beamSectionParameters, &lineSectionParameters](
                                                      const gt::analysis::SectionOptimizationService::ApplyAction& action) {
                if (action.targetId <= 0 || action.section.isEmpty()) {
                    return;
                }
                if (action.targetKind == QStringLiteral("beam")) {
                    beamSectionParameters.insert(action.targetId, circularTubeSectionParameters(action.section));
                } else if (action.targetKind == QStringLiteral("line")) {
                    const bool cableSection = action.section.contains(QStringLiteral("breakingForce_N"))
                                              || action.section.contains(QStringLiteral("equivalentDiameter_m"));
                    lineSectionParameters.insert(action.targetId,
                                                 cableSection
                                                     ? circularSolidSectionParametersFromArea(
                                                           action.section.value(QStringLiteral("area_m2")).toDouble())
                                                     : circularTubeSectionParameters(action.section));
                }
            };
            if (!result.finalActions.empty()) {
                for (const gt::analysis::SectionOptimizationService::ApplyAction& action : result.finalActions) {
                    collectAssignment(action);
                    collectSectionParameters(action);
                }
            } else if (!result.iterations.empty()) {
                for (const gt::analysis::SectionOptimizationService::ApplyAction& action : result.iterations.back().actions) {
                    collectAssignment(action);
                    collectSectionParameters(action);
                }
            }
            for (const gt::analysis::SectionOptimizationService::Iteration& iteration : result.iterations) {
                for (const gt::analysis::SectionOptimizationService::ApplyAction& action : iteration.actions) {
                    if (!action.changed || action.targetId <= 0) {
                        continue;
                    }
                    if (action.targetKind == QStringLiteral("beam")) {
                        changedBeamIds.insert(action.targetId);
                    } else if (action.targetKind == QStringLiteral("line")) {
                        changedLineIds.insert(action.targetId);
                    }
                }
            }

            for (int beamId : changedBeamIds) {
                const gt::model::BeamElement* optimizedBeam = optimizedModel.findBeamElement(beamId);
                if (optimizedBeam == nullptr || guiModel_.findBeamElement(beamId) == nullptr) {
                    continue;
                }
                gt::model::BeamElementBatchUpdate update;
                update.overwriteElasticModulus = true;
                update.elasticModulus = optimizedBeam->elasticModulus;
                update.overwriteArea = true;
                update.area = optimizedBeam->area;
                update.overwriteInertiaY = true;
                update.inertiaY = optimizedBeam->inertiaY;
                update.overwriteInertiaZ = true;
                update.inertiaZ = optimizedBeam->inertiaZ;
                update.overwriteTorsionConstant = true;
                update.torsionConstant = optimizedBeam->torsionConstant;
                update.overwriteDensity = true;
                update.density = optimizedBeam->density;
                update.overwriteSection = beamSectionNames.contains(beamId);
                update.sectionLibraryKind = QStringLiteral("circular");
                update.sectionName = beamSectionNames.value(beamId, optimizedBeam->sectionName);
                update.sectionParameters = beamSectionParameters.value(beamId, optimizedBeam->sectionParameters);
                int failed = 0;
                const int updated = guiModel_.updateBeamElementsBatch({beamId}, update, &failed);
                updatedBeamCount += updated;
                if (updated > 0 && beamSectionNames.contains(beamId)) {
                    guiModel_.setBeamElementSection(beamId,
                                                    QStringLiteral("circular"),
                                                    beamSectionNames.value(beamId, optimizedBeam->sectionName),
                                                    beamSectionParameters.value(beamId, optimizedBeam->sectionParameters));
                }
            }
            for (auto it = beamSectionNames.constBegin(); it != beamSectionNames.constEnd(); ++it) {
                if (!changedBeamIds.contains(it.key())) {
                    const gt::model::BeamElement* optimizedBeam = optimizedModel.findBeamElement(it.key());
                    guiModel_.setBeamElementSection(it.key(),
                                                    QStringLiteral("circular"),
                                                    it.value(),
                                                    beamSectionParameters.value(
                                                        it.key(),
                                                        optimizedBeam != nullptr
                                                            ? optimizedBeam->sectionParameters
                                                            : QJsonObject()));
                }
            }

            for (int elementId : changedLineIds) {
                const gt::model::Element* optimizedElement = optimizedModel.findElement(elementId);
                const gt::model::Element* modellingElement = guiModel_.findElement(elementId);
                if (optimizedElement == nullptr || !gt::model::isLineElement(*optimizedElement)
                    || modellingElement == nullptr) {
                    continue;
                }
                gt::model::LineElementBatchUpdate update;
                update.overwriteElasticModulus = true;
                update.elasticModulus = optimizedElement->elasticModulus;
                update.overwriteArea = true;
                update.area = optimizedElement->area;
                update.overwriteDensity = true;
                update.density = optimizedElement->density;
                update.overwriteSection = lineSectionNames.contains(elementId);
                update.sectionLibraryKind = QStringLiteral("circular");
                update.sectionName = lineSectionNames.value(elementId, optimizedElement->sectionName);
                update.sectionParameters = lineSectionParameters.value(elementId, optimizedElement->sectionParameters);
                if (modellingElement->analysisType == 1) {
                    const std::optional<double> newInitialStrain =
                        initialStrainPreservingLineAxialRigidity(*modellingElement,
                                                                 update.elasticModulus,
                                                                 update.area);
                    if (!newInitialStrain.has_value()) {
                        continue;
                    }
                    update.overwriteInitialStrain = true;
                    update.initialStrain = *newInitialStrain;
                }
                int failed = 0;
                const int updated = guiModel_.updateLineElementsBatch({elementId}, update, &failed);
                updatedLineCount += updated;
                if (updated > 0 && lineSectionNames.contains(elementId)) {
                    guiModel_.setLineElementSection(elementId,
                                                    QStringLiteral("circular"),
                                                    lineSectionNames.value(elementId, optimizedElement->sectionName),
                                                    lineSectionParameters.value(elementId, optimizedElement->sectionParameters));
                }
            }
            for (auto it = lineSectionNames.constBegin(); it != lineSectionNames.constEnd(); ++it) {
                if (!changedLineIds.contains(it.key())) {
                    const gt::model::Element* optimizedElement = optimizedModel.findElement(it.key());
                    guiModel_.setLineElementSection(it.key(),
                                                    QStringLiteral("circular"),
                                                    it.value(),
                                                    lineSectionParameters.value(
                                                        it.key(),
                                                        optimizedElement != nullptr
                                                            ? optimizedElement->sectionParameters
                                                            : QJsonObject()));
                }
            }

            return QPair<int, int>(updatedBeamCount, updatedLineCount);
        };
    auto sectionOptimizationSummaryToJson =
        [](const gt::analysis::SectionOptimizationService::Result& result) {
            QJsonObject summary;
            summary.insert(QStringLiteral("ok"), result.ok);
            summary.insert(QStringLiteral("message"), result.message);
            summary.insert(QStringLiteral("stopReason"), result.stopReason);
            summary.insert(QStringLiteral("oscillationDetected"), result.oscillationDetected);
            summary.insert(QStringLiteral("oscillationDetectedAtIteration"), result.oscillationDetectedAtIteration);
            summary.insert(QStringLiteral("oscillationRepeatedIteration"), result.oscillationRepeatedIteration);
            summary.insert(QStringLiteral("oscillationDetectionWindow"), result.oscillationDetectionWindow);
            summary.insert(QStringLiteral("alternateIncreaseDecreaseUpdates"),
                           result.alternateIncreaseDecreaseUpdates);
            summary.insert(QStringLiteral("increaseTargetUtilization"), result.increaseTargetUtilization);
            summary.insert(QStringLiteral("decreaseTargetUtilization"), result.decreaseTargetUtilization);
            summary.insert(QStringLiteral("iterationCount"), static_cast<int>(result.iterations.size()));

            const std::vector<gt::analysis::SectionOptimizationService::ApplyAction>* actions = nullptr;
            if (!result.finalActions.empty()) {
                actions = &result.finalActions;
            } else if (!result.iterations.empty()) {
                actions = &result.iterations.back().actions;
            }

            QJsonArray changedActions;
            QJsonObject sectionCounts;
            int totalCount = 0;
            int finalChangedCount = 0;
            int finalBeamChangedCount = 0;
            int finalLineChangedCount = 0;
            int finalIncreasedSectionCount = 0;
            int finalDecreasedSectionCount = 0;
            int changedCount = 0;
            int beamCount = 0;
            int lineCount = 0;
            int increasedSectionCount = 0;
            int decreasedSectionCount = 0;
            double maxUtilization = 0.0;
            double utilizationSum = 0.0;
            int utilizationCount = 0;
            int omittedChangedActionCount = 0;
            int everChangedBeamCount = 0;
            int everChangedLineCount = 0;
            std::set<QPair<QString, int>> everChangedTargets;
            constexpr int kMaxChangedActionsInSummary = 200;
            if (actions != nullptr) {
                totalCount = static_cast<int>(actions->size());
                for (const gt::analysis::SectionOptimizationService::ApplyAction& action : *actions) {
                    const bool isBeam = action.targetKind == QStringLiteral("beam");
                    const bool isLine = action.targetKind == QStringLiteral("line");
                    if (isBeam) {
                        ++beamCount;
                    } else if (isLine) {
                        ++lineCount;
                    }
                    if (action.changed) {
                        ++finalChangedCount;
                        if (isBeam) {
                            ++finalBeamChangedCount;
                        } else if (isLine) {
                            ++finalLineChangedCount;
                        }
                        if (action.sectionAreaChange > 0) {
                            ++finalIncreasedSectionCount;
                        } else if (action.sectionAreaChange < 0) {
                            ++finalDecreasedSectionCount;
                        }
                    }
                    if (!action.sectionName.trimmed().isEmpty()) {
                        const QString key = QStringLiteral("%1:%2")
                                                .arg(action.targetKind, action.sectionName.trimmed());
                        sectionCounts.insert(key, sectionCounts.value(key).toInt(0) + 1);
                    }
                    if (std::isfinite(action.utilization)) {
                        maxUtilization = std::max(maxUtilization, action.utilization);
                        utilizationSum += action.utilization;
                        ++utilizationCount;
                    }
                }
            }
            for (const gt::analysis::SectionOptimizationService::Iteration& iteration : result.iterations) {
                for (const gt::analysis::SectionOptimizationService::ApplyAction& action : iteration.actions) {
                    if (!action.changed) {
                        continue;
                    }
                    const bool isBeam = action.targetKind == QStringLiteral("beam");
                    const bool isLine = action.targetKind == QStringLiteral("line");
                    ++changedCount;
                    if (action.sectionAreaChange > 0) {
                        ++increasedSectionCount;
                    } else if (action.sectionAreaChange < 0) {
                        ++decreasedSectionCount;
                    }
                    const QPair<QString, int> targetKey(action.targetKind, action.targetId);
                    const bool firstChangeForTarget = everChangedTargets.insert(targetKey).second;
                    if (firstChangeForTarget) {
                        if (isBeam) {
                            ++everChangedBeamCount;
                        } else if (isLine) {
                            ++everChangedLineCount;
                        }
                    }
                    if (changedActions.size() < kMaxChangedActionsInSummary) {
                        QJsonObject item;
                        item.insert(QStringLiteral("iteration"), iteration.index);
                        item.insert(QStringLiteral("targetKind"), action.targetKind);
                        item.insert(QStringLiteral("targetId"), action.targetId);
                        item.insert(QStringLiteral("sectionName"), action.sectionName);
                        item.insert(QStringLiteral("utilization"), action.utilization);
                        item.insert(QStringLiteral("demandForce"), action.demandForce);
                        item.insert(QStringLiteral("demandMoment"), action.demandMoment);
                        item.insert(QStringLiteral("sectionAreaChange"), action.sectionAreaChange);
                        changedActions.push_back(item);
                    } else {
                        ++omittedChangedActionCount;
                    }
                }
            }

            summary.insert(QStringLiteral("totalTargets"), totalCount);
            summary.insert(QStringLiteral("changedTargets"), changedCount);
            summary.insert(QStringLiteral("unchangedTargets"), std::max(0, totalCount - static_cast<int>(everChangedTargets.size())));
            summary.insert(QStringLiteral("beamTargets"), beamCount);
            summary.insert(QStringLiteral("lineTargets"), lineCount);
            summary.insert(QStringLiteral("changedBeams"), everChangedBeamCount);
            summary.insert(QStringLiteral("changedLineElements"), everChangedLineCount);
            summary.insert(QStringLiteral("increasedSections"), increasedSectionCount);
            summary.insert(QStringLiteral("decreasedSections"), decreasedSectionCount);
            summary.insert(QStringLiteral("everChangedTargets"), static_cast<int>(everChangedTargets.size()));
            summary.insert(QStringLiteral("everChangedBeams"), everChangedBeamCount);
            summary.insert(QStringLiteral("everChangedLineElements"), everChangedLineCount);
            summary.insert(QStringLiteral("totalChangeActions"), changedCount);
            summary.insert(QStringLiteral("finalIterationChangedTargets"), finalChangedCount);
            summary.insert(QStringLiteral("finalIterationUnchangedTargets"), totalCount - finalChangedCount);
            summary.insert(QStringLiteral("finalIterationChangedBeams"), finalBeamChangedCount);
            summary.insert(QStringLiteral("finalIterationChangedLineElements"), finalLineChangedCount);
            summary.insert(QStringLiteral("finalIterationIncreasedSections"), finalIncreasedSectionCount);
            summary.insert(QStringLiteral("finalIterationDecreasedSections"), finalDecreasedSectionCount);
            summary.insert(QStringLiteral("maxUtilization"), maxUtilization);
            summary.insert(QStringLiteral("meanUtilization"),
                           utilizationCount > 0 ? utilizationSum / static_cast<double>(utilizationCount) : 0.0);
            summary.insert(QStringLiteral("sectionCounts"), sectionCounts);
            summary.insert(QStringLiteral("changedActions"), changedActions);
            summary.insert(QStringLiteral("omittedChangedActions"), omittedChangedActionCount);
            return summary;
        };

    aiToolRegistry_.registerTool(
        {QStringLiteral("design.run_workflow"),
         QStringLiteral("Design workflow only, not static analysis. Fixed schema: workflow='parameter' for 找形, workflow='shape' only for explicit 找力/找力设计 full workflow, workflow='topology' for 找拓扑/拓扑寻找. Never pass formfinding/forcefinding/topologyfinding as workflow."),
         gt::ai::toolSchema(R"JSON({"required":["workflow"],"properties":{"workflow":{"type":"string","enum":["parameter","shape","topology"],"description":"parameter=找形，shape=找力，topology=找拓扑"},"includeStability":{"type":"boolean"}},"type":"object"})JSON")},
        [this, hasAnyJsonKey, applySolverOptionsFromJson, solverOptionsToJson, workflowSemanticJson, designTaskSemanticJson, designIntentMappingsJson](const QJsonObject& parameters) {
            const QString workflow = parameters.value(QStringLiteral("workflow")).toString().trimmed().toLower();

            const bool includeStability = parameters.value(QStringLiteral("includeStability")).toBool(true);
            int mode = ParameterMode;
            gt::design::ParameterDesignState* state = nullptr;
            if (workflow == QStringLiteral("topology")) {
                mode = TopologyMode;
                ensureTopologyWorkflow();
                state = &topologyDesignState_;
            } else if (workflow == QStringLiteral("shape")) {
                mode = ShapeMode;
                ensureShapeWorkflow();
                state = &shapeDesignState_;
            } else if (workflow == QStringLiteral("parameter")) {
                mode = ParameterMode;
                ensureParameterWorkflow();
                state = &parameterDesignState_;
            } else {
                QJsonObject data;
                data.insert(QStringLiteral("supportedWorkflows"), QJsonArray{QStringLiteral("topology"), QStringLiteral("parameter"), QStringLiteral("shape")});
                data.insert(QStringLiteral("intentMappings"), designIntentMappingsJson());
                data.insert(QStringLiteral("workflowRules"),
                            QStringLiteral("Use exactly workflow='parameter' for 找形, workflow='shape' for 找力/找力设计, workflow='topology' for 找拓扑/拓扑寻找. Use analysis.create_static_task for 静力分析."));
                return gt::ai::ToolResult{false, QStringLiteral("Unsupported design workflow."), data};
            }

            if (state == nullptr || state->tasks.empty()) {
                return gt::ai::ToolResult{false, QStringLiteral("No design workflow tasks are available."), {}};
            }

            currentWorkspaceTab_ = DesignTab;
            currentDesignMode_ = mode;
            currentDesignTreeMode_ = DesignTaskMode;
            gt::design::resetRuntime(*state, true);
            clearDesignedModelOwnedBy(workflow);
            resetDesignedModelToModellingBaseline();
            clearAnalysisResultsAfterDesignMutation();
            clearModellingUndoHistory();
            refreshTaskTreeView();
            updateDesignModeUi();
            updateDesignTreeUi();

            QJsonArray steps;
            bool allOk = true;
            QString failedStep;
            QString failedMessage;
            for (int idx = 0; idx < state->tasks.size(); ++idx) {
                gt::design::ParameterDesignTask& task = state->tasks[idx];
                if (!includeStability && task.stepKey == QStringLiteral("stability")) {
                    task.runtimeStatus = QStringLiteral("skipped");
                    task.runtimeMessage = QStringLiteral("Skipped by AI workflow option.");
                    QJsonObject step;
                    step.insert(QStringLiteral("taskId"), task.id);
                    step.insert(QStringLiteral("name"), task.name);
                    step.insert(QStringLiteral("typeKey"), task.typeKey);
                    step.insert(QStringLiteral("stepKey"), task.stepKey);
                    step.insert(QStringLiteral("semantic"), designTaskSemanticJson(task, workflow));
                    step.insert(QStringLiteral("status"), task.runtimeStatus);
                    step.insert(QStringLiteral("message"), task.runtimeMessage);
                    steps.push_back(step);
                    continue;
                }

                bool ok = false;
                if (mode == TopologyMode) {
                    if (task.typeKey == QStringLiteral("topologyfinding")) {
                        ok = executeTopologyFindingTask(task);
                    } else if (task.typeKey == QStringLiteral("forcefinding")) {
                        ok = executeTopologyForceFindingTask(task);
                    } else if (task.typeKey == QStringLiteral("applyprestress")) {
                        ok = executeTopologyForceOptimizationTask(task);
                    } else if (task.typeKey == QStringLiteral("formfinding")) {
                        ok = executeTopologyFormFindingTask(task);
                    } else if (task.typeKey == QStringLiteral("stabilityanalysis")) {
                        ok = executeTopologyStabilityTask(task);
                    }
                } else if (mode == ParameterMode) {
                    if (task.typeKey == QStringLiteral("initiallagrange")) {
                        ok = executeParameterInitialLagrangeTask(task);
                    } else if (task.typeKey == QStringLiteral("formfinding")) {
                        ok = executeParameterFormFindingTask(task);
                    } else if (task.typeKey == QStringLiteral("stabilityanalysis")) {
                        ok = executeParameterStabilityTask(task);
                    }
                } else if (mode == ShapeMode) {
                    if (task.typeKey == QStringLiteral("forcefinding")) {
                        ok = executeShapeForceFindingTask(task);
                    } else if (task.typeKey == QStringLiteral("applyprestress")) {
                        ok = executeShapeForceOptimizationTask(task);
                    } else if (task.typeKey == QStringLiteral("formfinding")) {
                        ok = executeShapeFormFindingTask(task);
                    } else if (task.typeKey == QStringLiteral("stabilityanalysis")) {
                        ok = executeShapeStabilityTask(task);
                    }
                }

                QJsonObject step;
                step.insert(QStringLiteral("taskId"), task.id);
                step.insert(QStringLiteral("name"), task.name);
                step.insert(QStringLiteral("typeKey"), task.typeKey);
                step.insert(QStringLiteral("stepKey"), task.stepKey);
                step.insert(QStringLiteral("semantic"), designTaskSemanticJson(task, workflow));
                step.insert(QStringLiteral("status"), task.runtimeStatus);
                step.insert(QStringLiteral("message"), task.runtimeMessage);
                if (mode == ParameterMode && task.stepKey == QStringLiteral("equilibrium")) {
                    const auto& options = task.formFindingOptions;
                    step.insert("solverAlgorithm", options.solverAlgorithm);
                    step.insert("autoResidualTolerance", options.autoResidualTolerance);
                    if (!options.autoResidualTolerance) step.insert("residualTolerance", options.residualTolerance);
                    if (task.hasFormFindingResult) {
                        const auto& result = task.formFindingResult;
                        step.insert("rmsResidual", gt::analysis::convergenceResidualRmsNorm(result));
                        step.insert("actualAlgorithm", result.output.algorithm);
                    }
                }
                steps.push_back(step);

                if (!ok || gt::design::normalizedTaskStatus(task.runtimeStatus) == QStringLiteral("failed")) {
                    allOk = false;
                    failedStep = task.stepKey;
                    failedMessage = task.runtimeMessage;
                    break;
                }
            }

            refreshTaskTreeView();
            refreshSceneModelBindings();
            updateDesignTreeUi();
            markProjectDirty();

            QJsonObject data;
            data.insert(QStringLiteral("workflow"), workflow);
            data.insert(QStringLiteral("semantic"), workflowSemanticJson(workflow));
            data.insert(QStringLiteral("includeStability"), includeStability);
            data.insert(QStringLiteral("steps"), steps);
            data.insert(QStringLiteral("hasDesignedModel"), hasDesignedModelForWorkflow(workflow));
            data.insert(QStringLiteral("designedModelNodeCount"), hasDesignedModelForWorkflow(workflow) ? static_cast<int>(designedModel_.generalizedNodes().size()) : 0);
            data.insert(QStringLiteral("designedModelLineElementCount"), hasDesignedModelForWorkflow(workflow) ? static_cast<int>(designedModel_.elements().size()) : 0);
            data.insert(QStringLiteral("designedModelBeamElementCount"), hasDesignedModelForWorkflow(workflow) ? static_cast<int>(designedModel_.beamElements().size()) : 0);
            if (!allOk) {
                data.insert(QStringLiteral("failedStep"), failedStep);
                data.insert(QStringLiteral("nonConverged"), true);
                data.insert(QStringLiteral("stopReason"), QStringLiteral("calculation_failed_or_not_converged"));
                return gt::ai::ToolResult{false,
                                          failedMessage.trimmed().isEmpty()
                                              ? QStringLiteral("Design workflow stopped before completion.")
                                              : failedMessage,
                                          data};
            }
            if (mode == ParameterMode && hasDesignedModelForWorkflow(workflow)) {
                const auto counts = gt::ai::tools::formFindingCounts(guiModel_);
                if (counts.type0Membranes > 0) {
                    data.insert("nextStep", QStringLiteral("type0 膜找形已收敛。用 design.apply_designed_model 写入模型，核对 type1 膜，恢复 improved_lm 和自动容差后再找形一次以确认平衡。"));
                } else if (counts.type0Cables + counts.type1Cables > 0 && counts.type1Membranes == 0) {
                    data.insert("nextStep", QStringLiteral("如下一步要铺膜，先用 design.apply_designed_model 写入无膜平衡态，核实索已为 type1。仅做索系找形时无需自动写入。"));
                }
            }
            return gt::ai::ToolResult{true, QStringLiteral("Design workflow completed."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("design.apply_designed_model"),
         QStringLiteral("写入模型。将当前已收敛的 parameter 找形设计模型（平衡几何及恢复的 type1 单元）覆盖到建模模型，清除旧设计与分析结果。仅用于索膜分阶段找形、type0 膜找形后复算，或用户明确要求写入。"),
         gt::ai::toolSchema(R"JSON({"type":"object","required":["workflow"],"properties":{"workflow":{"type":"string","enum":["parameter"]}}})JSON")},
        [this](const QJsonObject& parameters) {
            if (parameters.size() != 1 || parameters.value("workflow").toString() != QStringLiteral("parameter"))
                return gt::ai::toolError(QStringLiteral("写入模型只接受 workflow=parameter。"), QStringLiteral("invalid_parameters"), true);
            if (!hasDesignedModelForWorkflow(QStringLiteral("parameter"))
                || designedModelStageKey_ != QStringLiteral("equilibrium")
                || !gt::design::hasCompletedEquilibrium(parameterDesignState_)) {
                return gt::ai::toolError(QStringLiteral("当前没有已收敛的 parameter 找形设计模型，未写入。"),
                                         QStringLiteral("no_converged_equilibrium"), false);
            }
            const auto before = gt::ai::tools::formFindingCounts(guiModel_);
            const auto after = gt::ai::tools::formFindingCounts(designedModel_);
            if (after.type0Cables || after.type0Membranes) {
                return gt::ai::toolError(QStringLiteral("设计模型中仍有 type0 索或膜，未写入。"),
                                         QStringLiteral("incomplete_type1_baseline"), false);
            }
            if (!applyDesignedModelToModelling()) {
                return gt::ai::toolError(QStringLiteral("当前无法写入设计模型。"), QStringLiteral("model_write_failed"), false);
            }
            QJsonObject data{{"applied", true}, {"type1CableCount", after.type1Cables},
                             {"type1MembraneCount", after.type1Membranes}};
            if (before.type0Membranes > 0) {
                data.insert("nextStep", QStringLiteral("用 design.update_task_options 恢复 parameter 的 equilibrium 步 solverAlgorithm=improved_lm、autoResidualTolerance=true，再运行一次 design.run_workflow (parameter, includeStability=false)。核实最终收敛，膜力允许与指定值有小幅偏差。"));
            } else if (after.type1Cables > 0 && after.type1Membranes == 0) {
                data.insert("nextStep", QStringLiteral("无膜平衡态和 type1 索已写入。若要建索膜结构，现在可铺设 type0 膜。"));
            }
            return gt::ai::ToolResult{true, QStringLiteral("已将找形平衡态写入建模模型。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("design.update_task_options"),
         QStringLiteral("Update design task options only. Fixed schema: workflow parameter|shape|topology, optional taskId or stepKey initiallagrange|topology|selfstress|forceopt|equilibrium|stability. Use workflow='parameter' for 找形 options, workflow='shape' for 找力 options, workflow='topology' for 找拓扑 options. Not static analysis."),
         gt::ai::toolSchema(R"JSON({"required":["workflow"],"properties":{"workflow":{"type":"string","enum":["parameter","shape","topology"]},"taskId":{"type":"integer"},"stepKey":{"type":"string","enum":["initiallagrange","topology","selfstress","forceopt","equilibrium","stability"]},"singularTolerance":{"type":"number"},"maxElementForce":{"type":"number"},"forceFindingPrecisionDigits":{"type":"integer"},"forceFindingModeNormalization":{"type":"string"},"forceFindingUseElementGroups":{"type":"boolean"},"targetElementForce":{"type":"number"},"forceOptimizationTargetForce":{"type":"number"},"solverAlgorithm":{"type":"string","enum":["improved_lm","damped_newton","lm_unit_damping","lm_membrane","lm","lm_x","lm_qr","broyden"]},"autoResidualTolerance":{"type":"boolean"},"residualTolerance":{"type":"number"},"stepTolerance":{"type":"number"},"maxIterations":{"type":"integer"},"initialLambda":{"type":"number"},"lambdaFactor":{"type":"number"},"maxLambda":{"type":"number"},"minLambda":{"type":"number"},"finiteDifferenceStep":{"type":"number"},"topologyAllowStruts":{"type":"boolean","description":"topology: allow struts between bodies"},"topologyUseSupportReactions":{"type":"boolean","description":"topology: let supports react instead of requiring self-equilibrium"},"topologyKeepStruts":{"type":"boolean","description":"topology: keep the model's existing two-node struts as rigid, compressed fixed members"},"topologyKeepCables":{"type":"boolean","description":"topology: keep the model's existing two-node cables as tensioned fixed members"},"topologyMaxForceRatio":{"type":"number","description":"topology: max/min member force ratio"},"topologyMipTimeLimit":{"type":"number","description":"topology: seconds for the exact MILP search, 0 = heuristic only"},"topologyObjectives":{"type":"array","items":{"type":"string","enum":["cost","force_uniformity","direction_uniformity"]},"description":"topology: objectives of the exact MILP search, one or more: cost = weighted member count and length (default), force_uniformity = max/min member force, direction_uniformity = how evenly the member forces on each node/body spread over directions (2 opposite, 3 at 120 degrees, 4 tetrahedral are ideal); the member count never exceeds the heuristic result"},"topologyObjectiveWeights":{"type":"object","properties":{"cost":{"type":"number"},"force_uniformity":{"type":"number"},"direction_uniformity":{"type":"number"}},"description":"topology: weights of the selected objectives, used when several are selected (each objective is normalized by the heuristic result)"},"topologySymmetry":{"type":"string","enum":["none","rotation","mirror","all"],"description":"topology: symmetry imposed on the layout"}},"type":"object"})JSON")},
        [this, hasAnyJsonKey, applySolverOptionsFromJson, solverOptionsToJson, workflowSemanticJson, designTaskSemanticJson, designIntentMappingsJson](const QJsonObject& parameters) {
            const QString workflow = parameters.value(QStringLiteral("workflow")).toString().trimmed().toLower();

            gt::design::ParameterDesignState* state = nullptr;
            if (workflow == QStringLiteral("topology")) {
                ensureTopologyWorkflow();
                state = &topologyDesignState_;
            } else if (workflow == QStringLiteral("shape")) {
                ensureShapeWorkflow();
                state = &shapeDesignState_;
            } else if (workflow == QStringLiteral("parameter")) {
                ensureParameterWorkflow();
                state = &parameterDesignState_;
            } else {
                QJsonObject data;
                data.insert(QStringLiteral("supportedWorkflows"), QJsonArray{QStringLiteral("topology"), QStringLiteral("parameter"), QStringLiteral("shape")});
                data.insert(QStringLiteral("intentMappings"), designIntentMappingsJson());
                data.insert(QStringLiteral("workflowRules"),
                            QStringLiteral("Use exactly stepKey='equilibrium' for 找形/平衡求解, 'selfstress' for 找力/自应力模态, 'forceopt' only for an explicitly requested Design forceopt step, 'topology' for 找拓扑/拓扑寻找. 预应力优化/索力优化/形状优化 uses structure.optimize. Static analysis is not a design step. Do not pass typeKey values as stepKey."));
                return gt::ai::ToolResult{false, QStringLiteral("Unsupported design workflow."), data};
            }

            if (state == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("Design workflow state is unavailable."), {}};
            }

            const int taskId = parameters.value(QStringLiteral("taskId")).toInt(0);
            QString stepKey = parameters.value(QStringLiteral("stepKey")).toString().trimmed().toLower();
            const QSet<QString> allowedStepKeys{
                QStringLiteral("initiallagrange"),
                QStringLiteral("topology"),
                QStringLiteral("selfstress"),
                QStringLiteral("forceopt"),
                QStringLiteral("equilibrium"),
                QStringLiteral("stability")};
            if (!stepKey.isEmpty() && !allowedStepKeys.contains(stepKey)) {
                QJsonObject data;
                data.insert(QStringLiteral("supportedStepKeys"),
                            QJsonArray{QStringLiteral("initiallagrange"),
                                       QStringLiteral("topology"),
                                       QStringLiteral("selfstress"),
                                       QStringLiteral("forceopt"),
                                       QStringLiteral("equilibrium"),
                                       QStringLiteral("stability")});
                data.insert(QStringLiteral("stepRules"),
                            QStringLiteral("Use exactly stepKey='equilibrium' for 找形/平衡求解, 'selfstress' for 找力/自应力模态, 'forceopt' only for an explicitly requested Design forceopt step, 'topology' for 找拓扑/拓扑寻找. 预应力优化/索力优化/形状优化 uses structure.optimize. Static analysis is not a design step. Do not pass typeKey values as stepKey."));
                data.insert(QStringLiteral("intentMappings"), designIntentMappingsJson());
                return gt::ai::ToolResult{false, QStringLiteral("Unsupported design stepKey."), data};
            }

            const bool hasSolverOptions =
                hasAnyJsonKey(parameters,
                              {QStringLiteral("solverAlgorithm"),
                               QStringLiteral("autoResidualTolerance"),
                               QStringLiteral("formFindingSolverAlgorithm"),
                               QStringLiteral("algorithm"),
                               QStringLiteral("residualTolerance"),
                               QStringLiteral("formFindingResidualTolerance"),
                               QStringLiteral("solverResidualTolerance"),
                               QStringLiteral("stepTolerance"),
                               QStringLiteral("formFindingStepTolerance"),
                               QStringLiteral("solverStepTolerance"),
                               QStringLiteral("maxIterations"),
                               QStringLiteral("formFindingMaxIterations"),
                               QStringLiteral("maximumIterations"),
                               QStringLiteral("initialLambda"),
                               QStringLiteral("lambdaFactor"),
                               QStringLiteral("maxLambda"),
                               QStringLiteral("minLambda"),
                               QStringLiteral("finiteDifferenceStep"),
                               QStringLiteral("fdStep")});
            const bool hasTopologyOptions =
                hasAnyJsonKey(parameters,
                              {QStringLiteral("topologyAllowStruts"),
                               QStringLiteral("topologyUseSupportReactions"),
                               QStringLiteral("topologyKeepStruts"),
                               QStringLiteral("topologyKeepCables"),
                               QStringLiteral("topologyMaxForceRatio"),
                               QStringLiteral("topologyMipTimeLimit"),
                               QStringLiteral("topologyObjectives"),
                               QStringLiteral("topologyObjectiveWeights"),
                               QStringLiteral("topologySymmetry")});

            std::vector<int> targetIndexes;
            if (taskId > 0) {
                const int idx = gt::design::findTaskIndex(*state, taskId);
                if (idx >= 0) {
                    targetIndexes.push_back(idx);
                }
            } else if (!stepKey.isEmpty()) {
                const int idx = gt::design::findStepIndex(*state, stepKey);
                if (idx >= 0) {
                    targetIndexes.push_back(idx);
                }
            } else {
                for (int idx = 0; idx < state->tasks.size(); ++idx) {
                    const gt::design::ParameterDesignTask& task = state->tasks[idx];
                    const bool solverTask = task.typeKey == QStringLiteral("formfinding")
                                            || task.stepKey == QStringLiteral("equilibrium")
                                            || task.typeKey == QStringLiteral("topologyfinding")
                                            || task.stepKey == QStringLiteral("topology");
                    const bool forceTask = task.typeKey == QStringLiteral("forcefinding")
                                           || task.stepKey == QStringLiteral("selfstress");
                    const bool topologyTask = task.typeKey == QStringLiteral("topologyfinding")
                                              || task.stepKey == QStringLiteral("topology");
                    if ((hasSolverOptions && solverTask) || (hasTopologyOptions && topologyTask)
                        || (!hasSolverOptions && !hasTopologyOptions && forceTask)) {
                        targetIndexes.push_back(idx);
                    }
                }
            }

            if (targetIndexes.empty()) {
                return gt::ai::ToolResult{false, QStringLiteral("No matching design task was found."), {}};
            }

            const bool hasSingularTolerance =
                parameters.contains(QStringLiteral("forceFindingSingularTolerance"))
                || parameters.contains(QStringLiteral("singularTolerance"));
            const double singularTolerance =
                parameters.contains(QStringLiteral("forceFindingSingularTolerance"))
                        ? parameters.value(QStringLiteral("forceFindingSingularTolerance")).toDouble()
                    : parameters.value(QStringLiteral("singularTolerance")).toDouble();
            const bool hasPrecisionDigits = parameters.contains(QStringLiteral("forceFindingPrecisionDigits"));
            const int precisionDigits = parameters.value(QStringLiteral("forceFindingPrecisionDigits")).toInt();
            const bool hasModeNormalization = parameters.contains(QStringLiteral("forceFindingModeNormalization"));
            const QString modeNormalization =
                parameters.value(QStringLiteral("forceFindingModeNormalization")).toString().trimmed().toLower();
            const bool hasUseElementGroups = parameters.contains(QStringLiteral("forceFindingUseElementGroups"));
            const bool useElementGroups = parameters.value(QStringLiteral("forceFindingUseElementGroups")).toBool(false);
            const bool hasTargetElementForce =
                parameters.contains(QStringLiteral("targetElementForce"))
                || parameters.contains(QStringLiteral("maxElementForce"))
                || parameters.contains(QStringLiteral("forceOptimizationTargetForce"));
            const double targetElementForce =
                parameters.contains(QStringLiteral("targetElementForce"))
                        ? parameters.value(QStringLiteral("targetElementForce")).toDouble()
                    : parameters.contains(QStringLiteral("maxElementForce"))
                        ? parameters.value(QStringLiteral("maxElementForce")).toDouble()
                        : parameters.value(QStringLiteral("forceOptimizationTargetForce")).toDouble();

            QJsonArray updated;
            for (int idx : targetIndexes) {
                gt::design::ParameterDesignTask& task = state->tasks[idx];
                if (hasSingularTolerance && singularTolerance > 0.0 && std::isfinite(singularTolerance)) {
                    task.forceFindingOptions.singularTolerance = singularTolerance;
                    task.topologyFindingOptions.forceFindingSingularTolerance = singularTolerance;
                }
                if (hasPrecisionDigits) {
                    task.forceFindingOptions.precisionDigits = std::clamp(precisionDigits, 1, 16);
                }
                if (hasModeNormalization
                    && (modeNormalization == QStringLiteral("max_abs") || modeNormalization == QStringLiteral("norm2"))) {
                    task.forceFindingOptions.modeNormalization = modeNormalization;
                }
                if (hasUseElementGroups) {
                    task.forceFindingOptions.useElementGroups = useElementGroups;
                }
                if (hasTargetElementForce && targetElementForce > 0.0 && std::isfinite(targetElementForce)) {
                    task.selfStressOptimizationOptions.targetElementForce = targetElementForce;
                    task.topologyFindingOptions.targetElementForce = targetElementForce;
                }
                if (hasSolverOptions) {
                    applySolverOptionsFromJson(task.formFindingOptions, parameters);
                }
                gt::analysis::TopologyFindingOptions& topology = task.topologyFindingOptions;
                if (parameters.contains(QStringLiteral("topologyAllowStruts"))) {
                    topology.allowStrutMembers = parameters.value(QStringLiteral("topologyAllowStruts")).toBool();
                }
                if (parameters.contains(QStringLiteral("topologyUseSupportReactions"))) {
                    topology.useSupportReactions = parameters.value(QStringLiteral("topologyUseSupportReactions")).toBool();
                }
                if (parameters.contains(QStringLiteral("topologyKeepStruts"))) {
                    topology.keepExistingStruts = parameters.value(QStringLiteral("topologyKeepStruts")).toBool();
                }
                if (parameters.contains(QStringLiteral("topologyKeepCables"))) {
                    topology.keepExistingCables = parameters.value(QStringLiteral("topologyKeepCables")).toBool();
                }
                const double maxForceRatio = parameters.value(QStringLiteral("topologyMaxForceRatio")).toDouble(0.0);
                if (maxForceRatio >= 1.0 && std::isfinite(maxForceRatio)) {
                    topology.maxForceRatio = maxForceRatio;
                }
                const QString symmetry = parameters.value(QStringLiteral("topologySymmetry")).toString().trimmed().toLower();
                if (symmetry == QStringLiteral("none") || symmetry == QStringLiteral("rotation")
                    || symmetry == QStringLiteral("mirror") || symmetry == QStringLiteral("all")) {
                    topology.symmetry = symmetry;
                }
                const double mipTimeLimit = parameters.value(QStringLiteral("topologyMipTimeLimit")).toDouble(-1.0);
                if (mipTimeLimit >= 0.0 && std::isfinite(mipTimeLimit)) {
                    topology.mipTimeLimitSeconds = mipTimeLimit;
                }
                if (parameters.value(QStringLiteral("topologyObjectives")).isArray()) {
                    bool cost = false;
                    bool uniformity = false;
                    bool direction = false;
                    for (const QJsonValue& value : parameters.value(QStringLiteral("topologyObjectives")).toArray()) {
                        const QString objective = value.toString().trimmed().toLower();
                        cost = cost || objective == QStringLiteral("cost");
                        uniformity = uniformity || objective == QStringLiteral("force_uniformity");
                        direction = direction || objective == QStringLiteral("direction_uniformity");
                    }
                    if (cost || uniformity || direction) {
                        topology.objectiveCost = cost;
                        topology.objectiveForceUniformity = uniformity;
                        topology.objectiveDirectionUniformity = direction;
                    }
                }
                const QJsonObject objectiveWeights = parameters.value(QStringLiteral("topologyObjectiveWeights")).toObject();
                const auto readObjectiveWeight = [&objectiveWeights](const QString& key, double& weight) {
                    const double value = objectiveWeights.value(key).toDouble(-1.0);
                    if (value >= 0.0 && std::isfinite(value)) {
                        weight = value;
                    }
                };
                readObjectiveWeight(QStringLiteral("cost"), topology.objectiveCostWeight);
                readObjectiveWeight(QStringLiteral("force_uniformity"), topology.objectiveForceUniformityWeight);
                readObjectiveWeight(QStringLiteral("direction_uniformity"), topology.objectiveDirectionUniformityWeight);

                QJsonObject item;
                item.insert(QStringLiteral("taskId"), task.id);
                item.insert(QStringLiteral("name"), task.name);
                item.insert(QStringLiteral("typeKey"), task.typeKey);
                item.insert(QStringLiteral("stepKey"), task.stepKey);
                item.insert(QStringLiteral("semantic"), designTaskSemanticJson(task, workflow));
                item.insert(QStringLiteral("forceFindingSingularTolerance"), task.forceFindingOptions.singularTolerance);
                item.insert(QStringLiteral("topologyForceFindingSingularTolerance"), task.topologyFindingOptions.forceFindingSingularTolerance);
                item.insert(QStringLiteral("forceFindingPrecisionDigits"), task.forceFindingOptions.precisionDigits);
                item.insert(QStringLiteral("forceFindingModeNormalization"), task.forceFindingOptions.modeNormalization);
                item.insert(QStringLiteral("forceFindingUseElementGroups"), task.forceFindingOptions.useElementGroups);
                item.insert(QStringLiteral("targetElementForce"), task.selfStressOptimizationOptions.targetElementForce);
                item.insert(QStringLiteral("topologyTargetElementForce"), task.topologyFindingOptions.targetElementForce);
                item.insert(QStringLiteral("formFindingSolverOptions"), solverOptionsToJson(task.formFindingOptions));
                item.insert(QStringLiteral("topologyAllowStruts"), topology.allowStrutMembers);
                item.insert(QStringLiteral("topologyUseSupportReactions"), topology.useSupportReactions);
                item.insert(QStringLiteral("topologyKeepStruts"), topology.keepExistingStruts);
                item.insert(QStringLiteral("topologyKeepCables"), topology.keepExistingCables);
                item.insert(QStringLiteral("topologyMaxForceRatio"), topology.maxForceRatio);
                item.insert(QStringLiteral("topologyMipTimeLimit"), topology.mipTimeLimitSeconds);
                QJsonArray objectives;
                if (topology.objectiveCost) {
                    objectives.push_back(QStringLiteral("cost"));
                }
                if (topology.objectiveForceUniformity) {
                    objectives.push_back(QStringLiteral("force_uniformity"));
                }
                if (topology.objectiveDirectionUniformity) {
                    objectives.push_back(QStringLiteral("direction_uniformity"));
                }
                item.insert(QStringLiteral("topologyObjectives"), objectives);
                item.insert(QStringLiteral("topologyObjectiveWeights"),
                            QJsonObject{{QStringLiteral("cost"), topology.objectiveCostWeight},
                                        {QStringLiteral("force_uniformity"), topology.objectiveForceUniformityWeight},
                                        {QStringLiteral("direction_uniformity"), topology.objectiveDirectionUniformityWeight}});
                item.insert(QStringLiteral("topologySymmetry"), topology.symmetry);
                updated.push_back(item);
            }

            refreshTaskTreeView();
            updateDesignTreeUi();
            markProjectDirty();

            QJsonObject data;
            data.insert(QStringLiteral("workflow"), workflow);
            data.insert(QStringLiteral("semantic"), workflowSemanticJson(workflow));
            data.insert(QStringLiteral("updatedTasks"), updated);
            return gt::ai::ToolResult{true, QStringLiteral("Design task options updated."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("design.query_tasks"), QStringLiteral("Return design tasks plus canonical intentMappings for 找形, 找力, 找拓扑. Use intentMappings instead of guessing internal typeKey names. Not static analysis."), gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this, workflowSemanticJson, designTaskSemanticJson, designIntentMappingsJson](const QJsonObject&) {
            auto appendWorkflow = [workflowSemanticJson, designTaskSemanticJson](QJsonArray* workflows,
                                                                                 const QString& key,
                                                                                 const gt::design::ParameterDesignState& state) {
                QJsonArray tasks;
                for (const gt::design::ParameterDesignTask& task : state.tasks) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), task.id);
                    item.insert(QStringLiteral("typeKey"), task.typeKey);
                    item.insert(QStringLiteral("stepKey"), task.stepKey);
                    item.insert(QStringLiteral("name"), task.name);
                    item.insert(QStringLiteral("semantic"), designTaskSemanticJson(task, key));
                    item.insert(QStringLiteral("status"), task.runtimeStatus);
                    item.insert(QStringLiteral("message"), task.runtimeMessage);
                    item.insert(QStringLiteral("hasFormFindingResult"), task.hasFormFindingResult);
                    item.insert(QStringLiteral("hasForceFindingResult"), task.hasForceFindingResult);
                    item.insert(QStringLiteral("hasStabilityResult"), task.hasStabilityResult);
                    item.insert(QStringLiteral("hasTopologyFindingResult"), task.hasTopologyFindingResult);
                    tasks.push_back(item);
                }
                QJsonObject workflow;
                workflow.insert(QStringLiteral("workflowKey"), key);
                workflow.insert(QStringLiteral("semantic"), workflowSemanticJson(key));
                workflow.insert(QStringLiteral("hasDesignModel"), state.hasDesignModel);
                workflow.insert(QStringLiteral("tasks"), tasks);
                workflows->push_back(workflow);
            };
            QJsonArray workflows;
            appendWorkflow(&workflows, QStringLiteral("parameter"), parameterDesignState_);
            appendWorkflow(&workflows, QStringLiteral("shape"), shapeDesignState_);
            appendWorkflow(&workflows, QStringLiteral("topology"), topologyDesignState_);
            QJsonObject data;
            data.insert(QStringLiteral("workflows"), workflows);
            data.insert(QStringLiteral("intentMappings"), designIntentMappingsJson());
            return gt::ai::ToolResult{true, QStringLiteral("Design tasks returned."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("design.run_task"), QStringLiteral("Run existing design task only. Fixed schema: workflowKey parameter|shape|topology, taskId. If you only know 找力/找形/找拓扑, call design.query_tasks first and use returned canonicalSelector/taskId. Use analysis.run_task for 静力分析."), gt::ai::toolSchema(R"JSON({"required":["workflowKey","taskId"],"properties":{"workflowKey":{"type":"string","enum":["parameter","shape","topology"]},"taskId":{"type":"integer","description":"由 design.query_tasks 返回"}},"type":"object"})JSON")},
        [this, designTaskSemanticJson, designIntentMappingsJson](const QJsonObject& parameters) {
            const QString workflowKey = parameters.value(QStringLiteral("workflowKey")).toString(QStringLiteral("parameter")).trimmed().toLower();
            const int taskId = parameters.value(QStringLiteral("taskId")).toInt();
            gt::design::ParameterDesignState* state = designStateForWorkflow(workflowKey);
            if (state == nullptr) {
                QJsonObject data;
                data.insert(QStringLiteral("supportedWorkflowKeys"), QJsonArray{QStringLiteral("parameter"), QStringLiteral("shape"), QStringLiteral("topology")});
                data.insert(QStringLiteral("intentMappings"), designIntentMappingsJson());
                return gt::ai::ToolResult{false, QStringLiteral("Unknown workflowKey."), data};
            }
            const int taskIndex = gt::design::findTaskIndex(*state, taskId);
            if (taskIndex < 0) {
                QJsonObject data;
                data.insert(QStringLiteral("workflowKey"), workflowKey);
                data.insert(QStringLiteral("requestedTaskId"), taskId);
                data.insert(QStringLiteral("intentMappings"), designIntentMappingsJson());
                const QString requestedStepKey = parameters.value(QStringLiteral("stepKey")).toString().trimmed().toLower();
                if (!requestedStepKey.isEmpty()) {
                    const int stepIndex = gt::design::findStepIndex(*state, requestedStepKey);
                    if (stepIndex >= 0) {
                        const gt::design::ParameterDesignTask& task = state->tasks[stepIndex];
                        QJsonObject correctCall;
                        correctCall.insert(QStringLiteral("tool"), QStringLiteral("design.run_task"));
                        QJsonObject correctParameters;
                        correctParameters.insert(QStringLiteral("workflowKey"), workflowKey);
                        correctParameters.insert(QStringLiteral("taskId"), task.id);
                        correctCall.insert(QStringLiteral("parameters"), correctParameters);
                        data.insert(QStringLiteral("matchedStepKey"), requestedStepKey);
                        data.insert(QStringLiteral("matchedTaskId"), task.id);
                        data.insert(QStringLiteral("semantic"), designTaskSemanticJson(task, workflowKey));
                        data.insert(QStringLiteral("correctCall"), correctCall);
                        return gt::ai::ToolResult{false,
                                                  QStringLiteral("design.run_task requires taskId, not stepKey. Use correctCall."),
                                                  data};
                    }
                }
                return gt::ai::ToolResult{false, QStringLiteral("Design task not found. Call design.query_tasks and use taskId."), data};
            }
            const int previousMode = currentDesignMode_;
            if (workflowKey == QStringLiteral("topology")) {
                currentDesignMode_ = TopologyMode;
            } else if (workflowKey == QStringLiteral("shape")) {
                currentDesignMode_ = ShapeMode;
            } else {
                currentDesignMode_ = ParameterMode;
            }
            gt::design::ParameterDesignTask* task = &state->tasks[taskIndex];
            const bool shouldClearAnalysisResults = hasAnyAnalysisResultData();
            const bool resetDesignedModelToModelling =
                (currentDesignMode_ == TopologyMode && task->typeKey == QStringLiteral("topologyfinding"))
                || (currentDesignMode_ == ParameterMode && task->typeKey == QStringLiteral("initiallagrange"))
                || (currentDesignMode_ == ParameterMode && task->typeKey == QStringLiteral("formfinding"))
                || (currentDesignMode_ == ShapeMode && task->typeKey == QStringLiteral("forcefinding"));
            if (!prepareDesignTaskExecution(*task,
                                            workflowKey,
                                            resetDesignedModelToModelling,
                                            shouldClearAnalysisResults,
                                            QStringLiteral("AI Run Design"),
                                            QString())) {
                currentDesignMode_ = previousMode;
                updateDesignModeUi();
                return gt::ai::toolError(QStringLiteral("设计任务准备已取消。"), QStringLiteral("user_cancelled"), false);
            }
            state = designStateForWorkflow(workflowKey);
            if (state == nullptr) {
                currentDesignMode_ = previousMode;
                updateDesignModeUi();
                return gt::ai::ToolResult{false, QStringLiteral("Workflow became unavailable."), {}};
            }
            const int preparedTaskIndex = gt::design::findTaskIndex(*state, taskId);
            if (preparedTaskIndex < 0) {
                currentDesignMode_ = previousMode;
                updateDesignModeUi();
                return gt::ai::ToolResult{false, QStringLiteral("Prepared design task not found."), {}};
            }
            task = &state->tasks[preparedTaskIndex];
            clearModellingUndoHistory();
            bool ok = false;
            if (currentDesignMode_ == TopologyMode) {
                if (task->typeKey == QStringLiteral("topologyfinding")) {
                    ok = executeTopologyFindingTask(*task);
                } else if (task->typeKey == QStringLiteral("forcefinding")) {
                    ok = executeTopologyForceFindingTask(*task);
                } else if (task->typeKey == QStringLiteral("applyprestress")) {
                    ok = executeTopologyForceOptimizationTask(*task);
                } else if (task->typeKey == QStringLiteral("formfinding")) {
                    ok = executeTopologyFormFindingTask(*task);
                } else if (task->typeKey == QStringLiteral("stabilityanalysis")) {
                    ok = executeTopologyStabilityTask(*task);
                }
            } else if (currentDesignMode_ == ShapeMode) {
                if (task->typeKey == QStringLiteral("forcefinding")) {
                    ok = executeShapeForceFindingTask(*task);
                } else if (task->typeKey == QStringLiteral("applyprestress")) {
                    ok = executeShapeForceOptimizationTask(*task);
                } else if (task->typeKey == QStringLiteral("formfinding")) {
                    ok = executeShapeFormFindingTask(*task);
                } else if (task->typeKey == QStringLiteral("stabilityanalysis")) {
                    ok = executeShapeStabilityTask(*task);
                }
            } else {
                if (task->typeKey == QStringLiteral("initiallagrange")) {
                    ok = executeParameterInitialLagrangeTask(*task);
                } else if (task->typeKey == QStringLiteral("formfinding")) {
                    ok = executeParameterFormFindingTask(*task);
                } else if (task->typeKey == QStringLiteral("stabilityanalysis")) {
                    ok = executeParameterStabilityTask(*task);
                }
            }
            currentDesignMode_ = previousMode;
            updateDesignModeUi();
            refreshTaskTreeView();
            QJsonObject data;
            data.insert(QStringLiteral("workflowKey"), workflowKey);
            data.insert(QStringLiteral("taskId"), taskId);
            data.insert(QStringLiteral("status"), task->runtimeStatus);
            data.insert(QStringLiteral("message"), task->runtimeMessage);
            if (!ok) {
                data.insert(QStringLiteral("nonConverged"), true);
                data.insert(QStringLiteral("stopReason"), QStringLiteral("calculation_failed_or_not_converged"));
            }
            return gt::ai::ToolResult{ok, ok ? QStringLiteral("Design task completed.") : QStringLiteral("Design task did not complete successfully."), data};
        });


}
