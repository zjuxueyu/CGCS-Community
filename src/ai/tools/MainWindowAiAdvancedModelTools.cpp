#include "MainWindow.h"

#include "ai/tools/AiToolSharedHelpers.h"
#include "model/AxialSpring.h"
#include "model/ModelContact.h"
#include "model/LineElementLength.h"
#include "model/FaceSelection.h"

#include "ai/AiToolHelpers.h"
#include "analysis/SectionOptimizationService.h"
#include "dialogs/SectionOptimizationMonitorDialog.h"
#include "managers/MembraneCreationManager.h"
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

// Parse once for both AI entry points. Qt's toDouble(default) ignores numeric
// strings even though the registry accepts them. Reject any value that the
// model would silently clamp or replace.
using MembraneSettings = MembraneElementDialog::Result;

QString readMembraneSettings(const QJsonObject& input, bool patch, MembraneSettings& m) {
    static const QSet<QString> common{"analysisType", "forceValue", "materialModel", "E", "thickness", "density",
                                      "poissonRatio", "E1", "E2", "G12", "nu12", "materialAngle"};
    static const QSet<QString> triangleOnly{"subnodeIds", "name", "elasticModulus", "stiffness", "rhoOverE", "h"};
    static const QSet<QString> patchOnly{"boundaryElementIds", "boundaryBeamElementIds", "loops", "divisionCount"};
    QJsonObject values = input;
    for (auto it = values.begin(); it != values.end(); ++it) {
        const QString key = it.key();
        if (!common.contains(key) && !(patch ? patchOnly : triangleOnly).contains(key))
            return QStringLiteral("未知膜参数 %1，请按工具定义传入。").arg(key);
        if (key == "name" || key == "subnodeIds" || key == "materialModel"
            || key == "loops" || key == "boundaryElementIds" || key == "boundaryBeamElementIds") continue;
        const QJsonValue raw = it.value();
        bool ok = raw.isDouble();
        const double value = ok ? raw.toDouble() : raw.toString().toDouble(&ok);
        if (!ok || !std::isfinite(value)) return QStringLiteral("%1 必须是有限数值。").arg(key);
        it.value() = value;
    }
    auto positive = [](double x) { return std::isfinite(x) && x > 0; };
    m.divisionCount = values.value("divisionCount").toInt(4);
    if (m.divisionCount < 1 || m.divisionCount > 200)
        return QStringLiteral("divisionCount 必须在 1 到 200 之间。");
    m.analysisType = values.value("analysisType").toInt(patch || values.contains("forceValue") ? 0 : 1);
    if (m.analysisType == 1 && values.contains("forceValue"))
        return QStringLiteral("弹性膜 analysisType=1 须省略 forceValue。指定膜力时请用 analysisType=0。");
    m.forceValue = m.analysisType == 0 ? values.value("forceValue").toDouble(patch ? 2000.0 : 0.0) : 0.0;
    if (m.analysisType == 0 && !positive(m.forceValue))
        return QStringLiteral("指定膜力 forceValue 必须大于 0，单位 N/m。");

    m.materialModel = values.value("materialModel").toString("isotropic").trimmed().toLower();
    const bool ortho = m.materialModel == "orthotropic";
    if (!ortho && (values.contains("E1") || values.contains("E2") || values.contains("G12")
                   || values.contains("nu12") || values.contains("materialAngle")))
        return QStringLiteral("正交材料参数需要 materialModel=orthotropic。各向同性膜只用 E 和 poissonRatio。");
    if (ortho && (!values.contains("E1") || !values.contains("E2") || !values.contains("G12")))
        return QStringLiteral("正交膜请同时给出 E1、E2、G12（Pa）。");
    m.elasticModulus = values.value("E").toDouble(values.value("elasticModulus").toDouble(
        values.value("E1").toDouble(1e9)));
    if (!positive(m.elasticModulus)) return QStringLiteral("E 必须为正，单位 Pa。");
    m.poissonRatio = values.value("poissonRatio").toDouble(0.3);
    if (std::abs(m.poissonRatio) > 0.49) return QStringLiteral("poissonRatio 须在 [-0.49, 0.49] 内。");
    if (values.contains("stiffness") && (values.contains("thickness") || values.contains("h")))
        return QStringLiteral("thickness 与旧参数 stiffness 只能给一个。");
    if (values.contains("density") && values.contains("rhoOverE"))
        return QStringLiteral("density 与旧参数 rhoOverE 只能给一个。");
    if ((values.contains("h") && values.contains("thickness"))
        || (values.contains("E") && values.contains("elasticModulus")))
        return QStringLiteral("不要同时提供同一材料量的两个字段名。");
    m.thickness = values.contains("stiffness") ? values.value("stiffness").toDouble() / m.elasticModulus
        : values.value("thickness").toDouble(values.value("h").toDouble(patch || m.analysisType == 0 ? 0.001 : 0.0));
    m.stiffness = m.elasticModulus * m.thickness;
    if (!positive(m.thickness) || !positive(m.stiffness))
        return QStringLiteral("thickness（m）和膜刚度 E×thickness 须为有限正数。逐个创建弹性膜必须给出厚度。");
    m.density = values.value("density").toDouble(values.value("rhoOverE").toDouble() * m.elasticModulus);
    m.rhoOverE = m.density / m.elasticModulus;
    if (!std::isfinite(m.density) || m.density < 0 || !std::isfinite(m.rhoOverE)
        || !std::isfinite(m.density * m.thickness))
        return QStringLiteral("density（kg/m³）须为非负有限数值。");
    m.membraneE1 = values.value("E1").toDouble(m.elasticModulus);
    m.membraneE2 = values.value("E2").toDouble(m.elasticModulus);
    m.membraneG12 = values.value("G12").toDouble(m.elasticModulus / (2 * (1 + m.poissonRatio)));
    m.membraneNu12 = values.value("nu12").toDouble(m.poissonRatio);
    m.membraneMaterialAngle = values.value("materialAngle").toDouble();
    if (!positive(m.membraneE1 * m.thickness) || !positive(m.membraneE2 * m.thickness)
        || !positive(m.membraneG12 * m.thickness))
        return QStringLiteral("E1、E2、G12 和相应面内刚度必须为有限正数。");
    const double denom = 1 - m.membraneNu12 * (m.membraneNu12 * m.membraneE2 / m.membraneE1);
    if (std::abs(m.membraneNu12) > 0.95 || !(denom > 1e-12) || !std::isfinite(denom))
        return QStringLiteral("nu12 须在 [-0.95, 0.95] 内，且 1−nu12²×E2/E1 必须大于 1e-12。");
    return {};
}

QJsonObject membraneProperties(const gt::model::Element& e) {
    QJsonObject result{{"analysisType", e.analysisType}, {"materialModel", e.membraneMaterialModel},
                       {"E", e.elasticModulus}, {"thickness", e.thickness}, {"stiffness", e.stiffness},
                       {"density", e.density}, {"poissonRatio", e.poissonRatio},
                       {"forceValue", e.analysisType == 0 ? QJsonValue(e.forceValue) : QJsonValue(QJsonValue::Null)}};
    if (gt::model::isOrthotropicMembraneElement(e)) {
        result.insert("E1", e.membraneE1);
        result.insert("E2", e.membraneE2);
        result.insert("G12", e.membraneG12);
        result.insert("nu12", e.membraneNu12);
        result.insert("materialAngle", e.membraneMaterialAngle);
    }
    return result;
}

// ID lists in this tool describe topology. Never silently drop a vertex.
bool membraneIds(const QJsonArray& input, std::vector<int>& ids, bool ring = false) {
    std::set<int> seen;
    for (qsizetype i = 0; i < input.size(); ++i) {
        const auto v = input.at(i);
        const double n = v.isString() ? v.toString().toDouble() : v.toDouble();
        if (!(n >= 1 && n <= std::numeric_limits<int>::max()) || n != std::floor(n)) return false;
        const int id = static_cast<int>(n);
        if (ring && i == input.size()-1 && !ids.empty() && ids.front() == id) break;
        if (!seen.insert(id).second) return false;
        ids.push_back(id);
    }
    return true;
}

gt::ai::ToolResult membraneInputError(const QString& message) {
    return gt::ai::toolError(QStringLiteral("整批未创建。") + message, QStringLiteral("invalid_parameters"), true);
}

void addMembraneGuidance(QJsonObject& data, const gt::model::GuiModel& model,
                         bool needsFormFinding) {
    data.insert("needsFormFinding", needsFormFinding);
    if (!needsFormFinding) return;

    const int type0Cables = gt::ai::tools::formFindingCounts(model).type0Cables;
    data.insert("type0CableCount", type0Cables);
    data.insert("nextStep", type0Cables > 0
        ? QStringLiteral("存在 type0 索和 type0 膜，同时找形易不收敛。先检查是否属于同一体系。若是，建议先做无膜索杆梁系平衡，再用 type1 索和 type0 膜找形。不要擅自删膜或直接放宽容差。")
        : QStringLiteral("除非用户明确不找形，确认支座后设置带同伦的「索膜找形」lm_membrane、autoResidualTolerance=false、residualTolerance=0.001，运行 design.run_workflow (parameter)。收敛后用 design.apply_designed_model 写入模型，再用 improved_lm 和自动容差找形一次。"));
}

} // namespace

void MainWindow::registerAiAdvancedModelTools() {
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
                           gt::model::initialStrainFromRestLength(guiModel_.lineElementLengthPrecise(element),
                                                                  element.restLength));
        return activeInput;
    };
    auto validateLineElementCreateInput = [](const QJsonObject& object) {
        if (object.contains(QStringLiteral("restLength"))) {
            return QStringLiteral("restLength is not accepted for AI line-element creation. Use initialStrain for type1 line elements.");
        }
        const int analysisType = object.value(QStringLiteral("analysisType")).toInt(1);
        if (analysisType == 1 && object.contains(QStringLiteral("forceValue"))) {
            return QStringLiteral("analysisType=1（默认）只接受 initialStrain。若为弹性单元，请删除 forceValue 键，即使值为 0。若指定轴力，请改用 analysisType=0 并删除 initialStrain。");
        }
        if (analysisType == 0 && object.contains(QStringLiteral("initialStrain"))) {
            return QStringLiteral("analysisType=0 只接受 forceValue（N）。若为指定轴力单元，请删除 initialStrain 键，即使值为 0。若指定初应变，请改用 analysisType=1 并删除 forceValue。");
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
            const double currentLength = guiModel_.lineElementLengthPrecise(element);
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

    // Apply a complete point-contact batch to a copy. Invalid pairs must not clear results
    // or leave previously accepted pairs in the model.
    const auto changeContacts = [this, finishStructuralMutation](const QJsonObject& parameters, bool create) {
        const auto invalid = [](const QString& reason) {
            return gt::ai::toolError(reason, "invalid_parameters", true);
        };
        const auto targets = parameters.value(create ? "elements" : "lineElementIds").toArray();
        if (targets.isEmpty() || (create && parameters.size() != 1))
            return invalid("接触单元需要非空 elements 或 lineElementIds。");
        if (!create && targets.size() != 1 && parameters.contains("subnodeIds"))
            return invalid("修改接触端点时一次只能选择一个接触单元。");

        auto working = guiModel_;
        auto count = std::count_if(working.elements().begin(), working.elements().end(), gt::model::isContactElement);
        QJsonArray created, updated;
        QSet<int> seen;
        for (const QJsonValue& target : targets) {
            auto item = create ? target.toObject() : parameters;
            if (!create) item.remove("lineElementIds");
            const auto endpoints = item.take("subnodeIds");
            const auto settings = item.take("contact");
            if (!item.isEmpty() || (!settings.isObject() && !(settings.isUndefined() && !create && endpoints.isArray())))
                return invalid("接触单元请单独提交，仅传 subnodeIds 和 contact 对象。");
            const int id = target.toInt();
            const auto* prev = create ? nullptr : working.findElement(id);
            if (!create && (id <= 0 || !prev || !gt::model::isContactElement(*prev) || seen.contains(id)))
                return invalid("lineElementIds 须为不重复的已有接触单元 ID。");
            if (!create) seen.insert(id);
            std::vector<int> ids;
            if (endpoints.isUndefined() && prev) {
                ids = prev->subnodeIds;
            } else {
                for (const auto& value : endpoints.toArray()) ids.push_back(value.toInt());
            }
            if (ids.size() != 2 || ids[0] <= 0 || ids[1] <= 0 || ids[0] == ids[1])
                return invalid("subnodeIds 须为两个不同的正整数。");

            auto args = settings.toObject();
            const auto mode = args.contains("mode") ? args.take("mode").toString()
                                                  : (prev ? prev->contactMode : QStringLiteral("repulsion"));
            if (mode != "repulsion" && mode != "adhesion") return invalid("contact.mode 仅支持 repulsion 或 adhesion。");
            const auto number = [&args](const QString& key, double fallback) {
                const auto value = args.take(key);
                return value.isUndefined() ? fallback : value.toDouble(std::numeric_limits<double>::quiet_NaN());
            };
            const auto k = number("stiffness", prev ? prev->stiffness : 1e5);
            const auto distance = number("distance", prev ? prev->contactDistance : .1);
            const auto activation = number("activationDistance", prev ? prev->contactActivationDistance : 0.);
            const auto width = number("smoothWidth", prev ? prev->contactSmoothWidth : .001);
            const auto damping = number("dampingRatio", prev ? prev->contactDampingRatio : 0.);
            if (!args.isEmpty()) return invalid(QStringLiteral("未知 contact 字段 %1。").arg(args.keys().first()));
            if (!(std::isfinite(k) && k > 0 && std::isfinite(distance) && distance >= 0 &&
                  std::isfinite(activation) && std::isfinite(width) && width >= 1e-12 &&
                  damping >= 0 && damping <= 5))
                return invalid("接触参数须为有限数值，刚度 > 0，距离 ≥ 0，光滑宽度 ≥ 1e-12，阻尼比范围 0 到 5。");

            QString error;
            if (prev) {
                if (prev->subnodeIds == ids && prev->contactMode == mode && prev->stiffness == k &&
                    prev->contactDistance == distance && prev->contactActivationDistance == activation &&
                    prev->contactSmoothWidth == width && prev->contactDampingRatio == damping) continue;
                if (!working.updateContactElement(id, ids[0], ids[1], k, distance, activation, width, damping, mode, &error))
                    return invalid(error);
                updated.append(id);
            } else {
                const auto name = QStringLiteral("接触单元 %1").arg(++count);
                const int newId = working.addContactElement(name, ids[0], ids[1], k, distance, activation, width, damping, mode, &error);
                if (newId <= 0) return invalid(error);
                created.append(QJsonObject{{"id", newId}, {"name", name}});
            }
        }
        if (!created.isEmpty() || !updated.isEmpty()) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 设置接触单元"), true))
                return gt::ai::toolError("操作已取消。", "user_cancelled", false);
            guiModel_ = std::move(working);
            finishStructuralMutation();
        }
        const auto data = create ? QJsonObject{{"created", created}, {"failed", QJsonArray{}}}
                                 : QJsonObject{{"updated", int(updated.size())}, {"updatedElementIds", updated}, {"failed", 0}};
        return gt::ai::ToolResult{true, QStringLiteral("接触单元设置完成。"), data};
    };

    const auto springInfo = [](const gt::model::GuiModel& model, const gt::model::Element& e) {
        const auto settings = gt::model::springSettings(e);
        const double length = model.sequenceLengthPrecise(e.subnodeIds);
        auto item = settings;
        item["elementId"] = e.id;
        item["name"] = e.name;
        item["subnodeIds"] = gt::ai::tools::intContainerToJson(e.subnodeIds);
        item["installedLength"] = length;
        item["initialExtension"] = length - e.restLength;
        const auto error = gt::model::validateSpringSettings(settings);
        if (error.isEmpty()) {
            item["initialForce"] = gt::model::springForce(settings, length);
            item["energy"] = gt::model::springEnergy(settings, length);
        } else item["error"] = error;
        return item;
    };

    const auto contactSummary = [](const gt::model::GuiModel& source,int offset,int limit) {
        auto data=gt::model::withElementPulleys(source,source.modelContactOptions());
        auto rows=data.value("profileContacts").toArray();
        bool more=false;
        for(int i=0;i<rows.size();++i) {
            auto row=rows.at(i).toObject();
            const auto points=row.value("points").toArray();
            if(!points.isEmpty() && (points.size()>limit || offset)) {
                QJsonArray preview;
                for(int j=offset;j<points.size() && preview.size()<limit;++j) preview.append(points.at(j));
                row["points"]=preview;row["pointCount"]=points.size();row["pointOffset"]=offset;
                more=more || offset+preview.size()<points.size();
                rows[i]=row;
            }
        }
        data["modelProfilesDefined"]=source.modelContactOptions().contains("profileContacts");
        data["profileContacts"]=rows;
        data["profileCount"]=rows.size();
        data["pulleyCount"]=data.value("pulleys").toArray().size();
        if(more) data["nextPointOffset"]=offset+limit;
        return data;
    };
    aiToolRegistry_.registerTool(
        {"model.read_contacts","读取结构级接触面、滑轮索和自动刚体碰撞。轮廓点可分页，单位 m。",
         gt::ai::toolSchema(R"JSON({"type":"object","properties":{"pointOffset":{"type":"integer","minimum":0},
          "pointLimit":{"type":"integer","minimum":1,"maximum":2000}}})JSON")},
        [this,contactSummary](const QJsonObject& p){
            return gt::ai::ToolResult{true,"模型接触",contactSummary(guiModel_,
                std::clamp(p.value("pointOffset").toInt(),0,10000000),std::clamp(p.value("pointLimit").toInt(24),1,2000))};
        });
    aiToolRegistry_.registerTool(
        {"model.set_contacts","设置结构级接触。按字段替换整组，保留未传字段。profileContacts 传 [] 清除旧任务接触。选择面索引先查 analysis.contact_faces。修改滑轮默认保持初应变，迁移旧任务时可选保留原长。",
         gt::ai::toolSchema(R"JSON({"type":"object","additionalProperties":false,"properties":{
          "preserveStrain":{"type":"boolean"},"rigidBodyContact":{"type":"boolean","description":"动力中启用自动凸包接触"},
          "profileContacts":{"type":"array","items":{"type":"object","required":["rail","roller"],"properties":{
           "rail":{"type":"integer"},"roller":{"type":"integer"},"rollerSite":{"type":"integer"},"plane":{"type":"string"},
           "center":{"type":"array","items":{"type":"number"}},"radius":{"type":"number"},"side":{"type":"integer"},
           "points":{"type":"array","items":{"type":"array","items":{"type":"number"}}},
           "pick":{"type":"object","properties":{"master":{"type":"integer"},"slave":{"type":"integer"},"reverse":{"type":"boolean"},"planar":{"type":"boolean"}}},
           "stiffness":{"type":"number"},"mu":{"type":"number"},"dampingRatio":{"type":"number"}}}},
          "pulleys":{"type":"array","items":{"type":"object","required":["elementId","radius"],"properties":{
           "elementId":{"type":"integer"},"radius":{"type":"number"},"side":{"type":"integer"},"plane":{"type":"string"}}}}
         }})JSON")},
        [this,contactSummary,finishStructuralMutation](const QJsonObject& p) {
            auto invalid=[](const QString& msg){return gt::ai::toolError(msg,"invalid_model_contact",true);};
            auto opts=guiModel_.modelContactOptions();
            if (p.contains("preserveStrain") && !p.value("preserveStrain").isBool())
                return invalid("preserveStrain 必须为布尔值。");
            for (auto it=p.begin();it!=p.end();++it) {
                if (it.key()=="preserveStrain") continue;
                opts[it.key()]=it.value();
            }
            if(p.value("profileContacts").isArray()) {
                auto rows=p.value("profileContacts").toArray();
                for(int i=0;i<rows.size();++i) {
                    const auto row=rows.at(i).toObject();
                    if(row.contains("pointCount") || row.contains("pointOffset"))
                        return invalid("不可保存分页预览。请提交完整记录或仅提供 pick 选面编号。");
                    if(!row.contains("pick")) continue;
                    const auto pick=row.value("pick").toObject();
                    try {
                        auto spec=gt::model::contactFromFaces(guiModel_,row["rail"].toInt(),pick["master"].toInt(-1),
                            row["roller"].toInt(),pick["slave"].toInt(-1),row["plane"].toString("ZY"),
                            pick["planar"].toBool(row.contains("facePair")),row["stiffness"].toDouble(1.e5),
                            row["mu"].toDouble(),pick["reverse"].toBool());
                        if(row.contains("dampingRatio")) spec["dampingRatio"]=row["dampingRatio"];
                        rows[i]=spec;
                    } catch(const std::exception& ex) {return invalid(QString::fromUtf8(ex.what()));}
                }
                opts["profileContacts"]=rows;
            }
            auto draft=guiModel_;
            QString error=gt::model::checkFaceReferences(draft,opts);
            if(!error.isEmpty() || !gt::model::setModelContactOptions(draft,opts,&error,p.value("preserveStrain").toBool(true)))
                return invalid(error);
            const bool changed=guiModel_.modelContactOptions()!=opts;
            if(changed) {
                if(!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                              QStringLiteral("AI 设置接触面和滑轮"),true))
                    return gt::ai::toolError("操作已取消。","user_cancelled",false);
                guiModel_=std::move(draft);
                finishStructuralMutation();
            }
            auto data=contactSummary(guiModel_,0,8);data["changed"]=changed;
            return gt::ai::ToolResult{true,"模型接触已检查",data};
        });
    aiToolRegistry_.registerTool(
        {QStringLiteral("model.list_springs"),
         QStringLiteral("读取当前建模模型中的轴向弹簧和阻尼器。返回设置、安装长度、初伸长、静止时轴力和弹性势能，均用 SI 单位。可按 elementId 查一根。"),
         gt::ai::toolSchema(R"JSON({"type":"object","additionalProperties":false,"properties":{
             "elementId":{"type":"integer","minimum":1},"offset":{"type":"integer","minimum":0},
             "limit":{"type":"integer","minimum":1,"maximum":100}}})JSON")},
        [this, springInfo, intFromJsonValue](const QJsonObject& p) {
            for (const auto& key : p.keys())
                if (key != "elementId" && key != "offset" && key != "limit")
                    return gt::ai::toolError("未知查询字段 " + key, "invalid_parameters", false);
            const int id = intFromJsonValue(p["elementId"]);
            const int start = p.contains("offset") ? intFromJsonValue(p["offset"]) : 0;
            const int limit = p.contains("limit") ? intFromJsonValue(p["limit"]) : 25;
            if ((p.contains("elementId") && id <= 0) || start < 0 || limit <= 0 || limit > 100)
                return gt::ai::toolError("请核对 elementId、offset 和 limit。", "invalid_parameters", false);
            QJsonArray items;
            int count = 0;
            for (const auto& e : guiModel_.elements()) {
                if (!gt::model::isAxialSpring(e) || (id && e.id != id)) continue;
                if (count++ >= start && items.size() < limit) items.append(springInfo(guiModel_, e));
            }
            return gt::ai::ToolResult{true, QStringLiteral("共 %1 个弹簧或阻尼器。").arg(count),
                {{"total", count}, {"offset", start}, {"hasMore", count > start + items.size()}, {"springs", items}}};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.set_spring"),
         QStringLiteral("新建或编辑一根轴向弹簧/阻尼器。新建须给 subnodeIds 两端，编辑传 elementId 和要改的字段。"
                        "SI 单位。自由长度默认取安装长度，或指定初伸长（压缩为负）。非线性曲线传 [伸长 m,拉力 N] 各行，含原点。"),
         gt::ai::toolSchema(R"JSON({"type":"object","additionalProperties":false,"properties":{
             "elementId":{"type":"integer","minimum":1,"description":"仅编辑已有弹簧时传入。"},
             "subnodeIds":{"type":"array","minItems":2,"maxItems":2,"items":{"type":"integer","minimum":1}},
             "name":{"type":"string"},"mode":{"type":"string","enum":["bilateral","tension","compression","damper"]},
             "stiffness":{"type":"number","description":"线性刚度 N/m，默认 1000。"},
             "freeLength":{"type":"number","description":"自由长度 m，与 initialExtension 二选一。"},
             "initialExtension":{"type":"number","description":"安装长度减自由长度，m。"},
             "damping":{"type":"number","description":"N·s/m，纯阻尼器须为正。"},
             "mass":{"type":"number","description":"kg"},
             "solidLength":{"type":"number","description":"压并长度 m，零关闭。"},
             "stopStiffness":{"type":"number","description":"压并限位刚度 N/m。"},
             "coilDiameter":{"type":"number","description":"外径 m。"},
             "wireDiameter":{"type":"number","description":"丝径或轴向厚度 m。"},
             "wireWidth":{"type":"number","description":"矩形丝径向宽度 m，零为圆丝。"},
             "turns":{"type":"integer","minimum":1,"maximum":500},
             "curve":{"type":"array","description":"按伸长递增的分段线性曲线，清空传 []。",
                      "items":{"type":"array","minItems":2,"maxItems":2,"items":{"type":"number"}}}
         }})JSON")},
        [this, springInfo, intFromJsonValue, finishStructuralMutation](const QJsonObject& p) {
            auto invalid = [](const QString& message) {
                return gt::ai::toolError(message, "invalid_spring", false);
            };
            const int id = intFromJsonValue(p["elementId"]);
            const auto* old = id > 0 ? guiModel_.findElement(id) : nullptr;
            if (p.contains("elementId") && (!old || !gt::model::isAxialSpring(*old)))
                return invalid("elementId 必须指向已有弹簧或阻尼器。新建时请省略 elementId。");
            auto args = p;
            args.remove("elementId");
            const auto name = args.take("name").toString(old ? old->name : QString());
            auto ids = old ? old->subnodeIds : std::vector<int>{};
            if (args.contains("subnodeIds")) {
                ids.clear();
                for (const auto& v : args.take("subnodeIds").toArray()) ids.push_back(intFromJsonValue(v));
            }
            if (ids.size() != 2 || ids[0] == ids[1] || !guiModel_.isInteractiveSubnode(ids[0])
                || !guiModel_.isInteractiveSubnode(ids[1]))
                return invalid("subnodeIds 需要两个不同的有效子节点编号。");
            if (args.contains("freeLength") && args.contains("initialExtension"))
                return invalid("freeLength 与 initialExtension 只传一个。");

            // Numeric strings are legal at the tool registry boundary. Never coerce a malformed
            // value to zero, which would silently switch off a stop or change the preload.
            const auto number = [](QJsonValue raw) {
                if (raw.isDouble()) return raw.toDouble();
                bool ok = false;
                const double x = raw.toString().toDouble(&ok);
                return ok ? x : std::numeric_limits<double>::quiet_NaN();
            };
            for (auto it = args.begin(); it != args.end(); ++it) {
                if (it.key() == "mode" || it.key() == "curve") continue;
                const double value = number(it.value());
                if (!std::isfinite(value)) return invalid(it.key() + " 需要有限数值。");
                it.value() = value;
            }
            if (args.contains("curve")) {
                if (!args["curve"].isArray()) return invalid("curve 需要两列数值。");
                QJsonArray points;
                for (auto row : args["curve"].toArray()) {
                    const auto pair = row.toArray();
                    if (pair.size() != 2 || !std::isfinite(number(pair.at(0))) || !std::isfinite(number(pair.at(1))))
                        return invalid("curve 每行需要有限的伸长和拉力。");
                    points.append(QJsonArray{number(pair.at(0)), number(pair.at(1))});
                }
                args["curve"] = points;
            }
            const double length = guiModel_.sequenceLengthPrecise(ids);
            if (args.contains("initialExtension")) {
                const double extension = args.take("initialExtension").toDouble();
                args["freeLength"] = length - extension;
            }
            auto data = old ? gt::model::springSettings(*old) : gt::model::defaultSpringSettings(length);
            if (args.value("mode") == "damper") {
                // Conversion mirrors the dialog: discard prior elastic settings, reject conflicts
                // explicitly requested by the caller in the same patch.
                data["stiffness"] = 0.;
                data["solidLength"] = 0.;
                data["stopStiffness"] = 0.;
                data["curve"] = QJsonArray{};
                data["freeLength"] = length;
            }
            for (auto it = args.constBegin(); it != args.constEnd(); ++it) data[it.key()] = it.value();
            if (data["mode"] == "damper" && (data["stiffness"].toDouble() != 0.
                || data["stopStiffness"].toDouble() != 0. || args.contains("freeLength")))
                return invalid("纯阻尼器不能设置弹性刚度、限位刚度、初伸长或自由长度。");
            auto working = guiModel_;
            QString error;
            const int savedId = gt::model::setAxialSpring(working, id, name, ids[0], ids[1], data, &error);
            if (savedId <= 0) return invalid(error);
            const auto* saved = working.findElement(savedId);
            const auto info = springInfo(working, *saved);
            if (!old || old->name != saved->name || old->subnodeIds != saved->subnodeIds ||
                gt::model::springSettings(*old) != gt::model::springSettings(*saved)) {
                if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                               QStringLiteral("AI 设置弹簧或阻尼器"), true))
                    return gt::ai::toolError("操作已取消。", "user_cancelled", false);
                guiModel_ = std::move(working);
                finishStructuralMutation();
            }
            return gt::ai::ToolResult{true, QStringLiteral("已设置单元 %1。").arg(savedId),
                                       {{"elementId", savedId}, {"created", id == 0}, {"spring", info}}};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.create_line_elements"),
         QStringLiteral("按 elements 逐项创建索或杆，允许混批。每项最多传一个控制字段，另一键必须省略，不能用 0 或 null 占位。例：analysisType=1 传 initialStrain=0.001，analysisType=0 传 forceValue=10000。禁传 restLength。接触单元单独一批，每项只传 subnodeIds 两端和 contact（distance、activationDistance、smoothWidth 用 m，stiffness 用 N/m，mode 为 repulsion 或 adhesion）。"),
         gt::ai::toolSchema(R"JSON({"required":["elements"],"properties":{"elements":{"type":"array","items":{"type":"object","required":["subnodeIds"],"properties":{"contact":{"type":"object","additionalProperties":false,"properties":{"mode":{"type":"string","enum":["repulsion","adhesion"]},"distance":{"type":"number","minimum":0},"stiffness":{"type":"number","exclusiveMinimum":0},"activationDistance":{"type":"number"},"smoothWidth":{"type":"number","minimum":1e-12},"dampingRatio":{"type":"number","minimum":0,"maximum":5}}},"subnodeIds":{"type":"array","items":{"type":"integer"},"description":"两个或更多子节点（连续索）"},"role":{"type":"string","enum":["Cable","Strut"],"description":"Cable 为索，Strut 为杆。角色不决定 analysisType。"},"analysisType":{"type":"integer","enum":[0,1],"description":"1（默认）用 initialStrain，0 用 forceValue。"},"E":{"type":"number","description":"Pa"},"A":{"type":"number","description":"m2"},"density":{"type":"number","description":"kg/m3"},"initialStrain":{"type":"number","description":"仅 analysisType=1，初应变（无量纲），必须省略 forceValue。"},"forceValue":{"type":"number","description":"仅 analysisType=0，指定轴力（N），必须省略 initialStrain。"}}}}},"type":"object"})JSON")},
        [this, toJsonArray, toIntVector, compactAiLineElementName, finishStructuralMutation, validateLineElementCreateInput, changeContacts](const QJsonObject& parameters) {
            const QJsonArray elements = parameters.value(QStringLiteral("elements")).toArray();
            for (const QJsonValue& item : elements)
                if (item.toObject().contains("contact")) return changeContacts(parameters, true);
            if (elements.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("No elements provided."), {}};
            }
            QStringList violations;
            for (qsizetype i = 0; i < elements.size() && violations.size() < 8; ++i) {
                const QString error = validateLineElementCreateInput(elements.at(i).toObject());
                if (!error.isEmpty()) {
                    violations.append(QStringLiteral("elements[%1] %2").arg(i).arg(error));
                }
            }
            if (!violations.isEmpty()) {
                return gt::ai::toolError(
                    QStringLiteral("整批未创建。请检查所有单元后重新提交。%1").arg(violations.join(QStringLiteral("；"))),
                    QStringLiteral("invalid_parameters"), true,
                    {{QStringLiteral("violations"), QJsonArray::fromStringList(violations)}});
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Create Elements"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray created;
            QJsonArray failedItems;
            auto appendFailed = [&failedItems, &toJsonArray](const QString& name,
                                                             const std::vector<int>& subnodeIds,
                                                             const QString& reason) {
                QJsonObject failed;
                failed.insert(QStringLiteral("name"), name);
                failed.insert(QStringLiteral("subnodeIds"), toJsonArray(subnodeIds));
                failed.insert(QStringLiteral("reason"), reason);
                failedItems.push_back(failed);
            };
            for (const QJsonValue& value : elements) {
                const QJsonObject object = value.toObject();
                const std::vector<int> subnodeIds = toIntVector(object.value(QStringLiteral("subnodeIds")).toArray());
                const int analysisType = object.value(QStringLiteral("analysisType")).toInt(1) == 0 ? 0 : 1;
                const QString role = object.value(QStringLiteral("role")).toString(QStringLiteral("Cable"));
                const QString name = compactAiLineElementName(role);
                std::vector<int> missingSubnodeIds;
                missingSubnodeIds.reserve(subnodeIds.size());
                for (int subnodeId : subnodeIds) {
                    if (subnodeId <= 0 || guiModel_.findSubnode(subnodeId) == nullptr) {
                        missingSubnodeIds.push_back(subnodeId);
                    }
                }
                if (!missingSubnodeIds.empty()) {
                    appendFailed(name,
                                 subnodeIds,
                                 QStringLiteral("Cannot create line element: subnodeIds contain nonexistent ids %1.")
                                     .arg(QString::fromUtf8(QJsonDocument(toJsonArray(missingSubnodeIds))
                                                                .toJson(QJsonDocument::Compact))));
                    continue;
                }
                double restLength = 0.0;
                if (analysisType == 1) {
                    restLength =
                        gt::model::restLengthFromInitialStrain(guiModel_.sequenceLengthPrecise(subnodeIds),
                                                               object.value(QStringLiteral("initialStrain")).toDouble(0.0));
                    if (restLength <= 0.0) {
                        appendFailed(name,
                                     subnodeIds,
                                     QStringLiteral("Cannot create type1 line element: current geometry length or initialStrain is invalid."));
                        continue;
                    }
                }
                const QString normalizedRole = gt::model::normalizedLineElementRole(role);
                QString addError;
                const int id = guiModel_.addElement(name,
                                                    subnodeIds,
                                                    analysisType,
                                                    normalizedRole,
                                                    object.value(QStringLiteral("stiffness")).toDouble(),
                                                    restLength,
                                                    object.value(QStringLiteral("forceValue")).toDouble(0.0),
                                                    object.value(QStringLiteral("rhoOverE")).toDouble(0.0),
                                                    &addError);
                if (id > 0) {
                    // The documented contract gives the material as E, A and
                    // density; stiffness/rhoOverE remain for older calls.
                    gt::model::LineElementBatchUpdate material;
                    material.overwriteElasticModulus = object.value(QStringLiteral("E")).toDouble(0.0) > 0.0;
                    material.elasticModulus = object.value(QStringLiteral("E")).toDouble();
                    material.overwriteArea = object.value(QStringLiteral("A")).toDouble(0.0) > 0.0;
                    material.area = object.value(QStringLiteral("A")).toDouble();
                    material.overwriteDensity = object.value(QStringLiteral("density")).toDouble(-1.0) >= 0.0;
                    material.density = object.value(QStringLiteral("density")).toDouble();
                    if (material.overwriteElasticModulus || material.overwriteArea || material.overwriteDensity) {
                        guiModel_.updateLineElementsBatch({id}, material, nullptr, nullptr);
                    }
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), id);
                    item.insert(QStringLiteral("name"), name);
                    created.push_back(item);
                } else {
                    appendFailed(name,
                                 subnodeIds,
                                 addError.isEmpty()
                                      ? QStringLiteral("Cannot create membrane element: invalid subnodeIds or element parameters.")
                                     : addError);
                }
            }
            if (created.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                QJsonObject data;
                data.insert(QStringLiteral("failed"), failedItems);
                return gt::ai::ToolResult{false, QStringLiteral("No valid elements were created."), data};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            data.insert(QStringLiteral("failed"), failedItems);
            return gt::ai::ToolResult{true, QStringLiteral("Line elements created."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.create_beam_elements"), QStringLiteral("Create beam elements. Parameter: beams [{name,startSubnodeId,endSubnodeId,E,A,Iy,Iz,J,density,poissonRatio,enabled}]."), gt::ai::toolSchema(R"JSON({"required":["beams"],"properties":{"beams":{"type":"array","items":{"type":"object","required":["startSubnodeId","endSubnodeId"],"properties":{"startSubnodeId":{"type":"integer"},"endSubnodeId":{"type":"integer"},"E":{"type":"number"},"A":{"type":"number"},"Iy":{"type":"number"},"Iz":{"type":"number"},"J":{"type":"number"},"density":{"type":"number"},"poissonRatio":{"type":"number"},"enabled":{"type":"boolean"}}}}},"type":"object"})JSON")},
        [this, compactAiBeamElementName, finishStructuralMutation](const QJsonObject& parameters) {
            auto endpointSubnodeId = [this](const QJsonObject& object,
                                            const QString& subnodeKey) {
                int id = object.value(subnodeKey).toInt(0);
                if (id > 0 && guiModel_.findSubnode(id) != nullptr) {
                    return id;
                }
                return 0;
            };
            const QJsonArray beams = parameters.value(QStringLiteral("beams")).toArray();
            if (beams.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("No beams provided."), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Create Beams"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray created;
            QJsonArray failedItems;
            for (const QJsonValue& value : beams) {
                const QJsonObject object = value.toObject();
                const QString name = compactAiBeamElementName();
                const int startSubnodeId = endpointSubnodeId(object,
                                                             QStringLiteral("startSubnodeId"));
                const int endSubnodeId = endpointSubnodeId(object,
                                                           QStringLiteral("endSubnodeId"));
                const int id = guiModel_.addBeamElement(name,
                                                        startSubnodeId,
                                                        endSubnodeId,
                                                        object.value(QStringLiteral("E")).toDouble(2.06e11),
                                                        object.value(QStringLiteral("A")).toDouble(1.0e-4),
                                                        object.value(QStringLiteral("Iy")).toDouble(1.0e-8),
                                                        object.value(QStringLiteral("Iz")).toDouble(1.0e-8),
                                                        object.value(QStringLiteral("J")).toDouble(1.0e-8),
                                                        object.value(QStringLiteral("density")).toDouble(0.0),
                                                        object.value(QStringLiteral("poissonRatio")).toDouble(0.3),
                                                        object.value(QStringLiteral("enabled")).toBool(true));
                if (id > 0) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), id);
                    item.insert(QStringLiteral("name"), name);
                    item.insert(QStringLiteral("startSubnodeId"), startSubnodeId);
                    item.insert(QStringLiteral("endSubnodeId"), endSubnodeId);
                    created.push_back(item);
                } else {
                    QJsonObject failed;
                    failed.insert(QStringLiteral("name"), name);
                    failed.insert(QStringLiteral("startSubnodeId"), startSubnodeId);
                    failed.insert(QStringLiteral("endSubnodeId"), endSubnodeId);
                    failed.insert(QStringLiteral("reason"), QStringLiteral("Invalid beam endpoints. Beam endpoints must be two distinct single-node subnodes."));
                    failedItems.push_back(failed);
                }
            }
            if (created.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                QJsonObject data;
                data.insert(QStringLiteral("failed"), failedItems);
                return gt::ai::ToolResult{false, QStringLiteral("No valid beams were created."), data};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            data.insert(QStringLiteral("failed"), failedItems);
            return gt::ai::ToolResult{true, QStringLiteral("Beam elements created."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("node.create_real_joint"),
         QStringLiteral(
             "Create or update parametric real joints at nodeIds/subnodeIds. jointType: ear_plate, "
             "orthogonal_cable_clamp, angled_cable_clamp, fork_pin, spherical_hub, bolt_ball, gusset_plate, "
             "star_plate, anchor_base, flange, cable_saddle. bolt_ball (螺栓球, round tubes only) sizes bolts, sleeves, "
             "cones/sealing plates and the ball per JGJ 7-2010 5.3 from boltBallForceRatio x area x "
             "boltBallMemberStrength (MPa, default 215); boltBallAutoDiameter false uses bodyDiameter and fails if "
             "below the code minimum; sizes are returned in boltBall. Original node and center IDs, loads and mass survive. Dimensions in "
             "meters: bodyDiameter, bodyWallThickness (0 solid), plateThickness, connectionLength, stubLength, "
             "forkClearance, minimumClearance, boltDiameter, boltCircleDiameter, flangeGap, saddleRadius. boltCount "
             "3-64, saddleSegments 4-64, localAxis [x,y,z]. cableConnection fixed/sliding/friction (saddle requires "
             "sliding or friction), beamConnection rigid/spherical/revolute for existing beams, supportMode "
             "none/pinned/fixed/roller. Ear and clamp diameter ratios remain supported. Updates use the same call on "
             "an existing real joint. Entire batch fails without mutation on invalid geometry."),
         gt::ai::toolSchema(R"JSON({"properties":{"nodeIds":{"type":"array","items":{"type":"integer"}},"subnodeIds":{"type":"array","items":{"type":"integer"},"description":"都省略时使用当前选择"},"jointType":{"type":"string","enum":["ear_plate","orthogonal_cable_clamp","angled_cable_clamp","fork_pin","spherical_hub","bolt_ball","gusset_plate","star_plate","anchor_base","flange","cable_saddle"]},"boltBallAutoDiameter":{"type":"boolean"},"boltBallMemberStrength":{"type":"number"},"boltBallForceRatio":{"type":"number"},"cableConnection":{"type":"string","enum":["fixed","sliding","friction"]},"beamConnection":{"type":"string","enum":["rigid","spherical","revolute"]},"supportMode":{"type":"string","enum":["none","pinned","fixed","roller"]},"bodyDiameter":{"type":"number"},"bodyWallThickness":{"type":"number"},"plateThickness":{"type":"number"},"connectionLength":{"type":"number"},"stubLength":{"type":"number"},"forkClearance":{"type":"number"},"minimumClearance":{"type":"number"},"boltDiameter":{"type":"number"},"boltCircleDiameter":{"type":"number"},"flangeGap":{"type":"number"},"saddleRadius":{"type":"number"},"boltCount":{"type":"integer"},"saddleSegments":{"type":"integer"},"localAxis":{"type":"array","items":{"type":"number"}}},"type":"object"})JSON")},
        [this, toIntVector, finishStructuralMutation](const QJsonObject &parameters) {
            std::vector<int> nodeIds = toIntVector(parameters.value(QStringLiteral("nodeIds")).toArray());
            std::vector<int> subnodeIds = toIntVector(parameters.value(QStringLiteral("subnodeIds")).toArray());
            if (nodeIds.empty() && subnodeIds.empty()) {
                QVector<int> selectedSubnodes = selectedSubnodeIds_;
                if (selectedSubnodes.isEmpty()) {
                    selectedSubnodes = selectedTreeSubnodeIds();
                }
                for (int id : selectedSubnodes) {
                    if (id > 0) {
                        subnodeIds.push_back(id);
                    }
                }
                const QVector<int> selectedOwners = selectedOwnerNodeIds();
                for (int id : selectedOwners) {
                    if (id > 0) {
                        nodeIds.push_back(id);
                    }
                }
            }
            if (nodeIds.empty() && subnodeIds.empty()) {
                return gt::ai::ToolResult{false, QStringLiteral("No target nodes or subnodes provided."), {}};
            }
            QJsonObject optionJson = parameters;
            const QHash<QString, QString> aliases = {{"E", "beamElasticModulus"},
                                                     {"A", "beamArea"},
                                                     {"Iy", "beamInertiaY"},
                                                     {"Iz", "beamInertiaZ"},
                                                     {"J", "beamTorsionConstant"},
                                                     {"density", "beamDensity"},
                                                     {"poissonRatio", "beamPoissonRatio"},
                                                     {"earPlateHeight", "earPlateThickness"}};
            for (auto it = aliases.begin(); it != aliases.end(); ++it)
                if (parameters.contains(it.key()))
                    optionJson.insert(it.value(), parameters.value(it.key()));
            gt::model::RealJointOptions options = gt::model::realJointOptionsFromJson(optionJson);
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Create Real Joint"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            gt::model::RealJointBuildResult buildResult =
                gt::model::createBasicRealJoints(&guiModel_, nodeIds, subnodeIds, options);
            if (!buildResult.success) {
                discardLatestModellingUndoSnapshot();
                QJsonObject data;
                data.insert(QStringLiteral("warnings"), gt::model::warningsToJsonArray(buildResult.warnings));
                return gt::ai::ToolResult{false,
                                          buildResult.message.trimmed().isEmpty()
                                              ? QStringLiteral("No real joints were created.")
                                              : buildResult.message,
                                          data};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("createdNodeIds"), gt::model::idsToJsonArray(buildResult.createdNodeIds));
            data.insert(QStringLiteral("createdSubnodeIds"), gt::model::idsToJsonArray(buildResult.createdSubnodeIds));
            data.insert(QStringLiteral("updatedNodeIds"), gt::model::idsToJsonArray(buildResult.updatedNodeIds));
            data.insert(QStringLiteral("createdElementIds"), gt::model::idsToJsonArray(buildResult.createdElementIds));
            data.insert(QStringLiteral("createdConstraintIds"),
                        gt::model::idsToJsonArray(buildResult.createdConstraintIds));
            data.insert(QStringLiteral("updatedCableElementIds"), gt::model::idsToJsonArray(buildResult.updatedCableElementIds));
            data.insert(QStringLiteral("convertedStrutElementIds"), gt::model::idsToJsonArray(buildResult.convertedStrutElementIds));
            QJsonArray boltBalls;
            for (const auto &ids : {buildResult.createdNodeIds, buildResult.updatedNodeIds})
                for (int id : ids)
                    if (const auto *joint = guiModel_.findGeneralizedNode(id);
                        joint && joint->realJoint.contains(QStringLiteral("boltBall"))) {
                        QJsonObject ball = joint->realJoint.value(QStringLiteral("boltBall")).toObject();
                        ball.insert(QStringLiteral("nodeId"), id);
                        QJsonArray members;
                        for (const auto &port : joint->realJoint.value(QStringLiteral("ports")).toArray())
                            members.append(QJsonObject{{"elementId", port.toObject().value("elementId")},
                                                       {"kind", port.toObject().value("kind")},
                                                       {"sizes", port.toObject().value("dimensions")}});
                        ball.insert(QStringLiteral("members"), members);
                        boltBalls.append(ball);
                    }
            if (!boltBalls.isEmpty())
                data.insert(QStringLiteral("boltBall"), boltBalls);
            data.insert(QStringLiteral("createdBeamElementIds"), gt::model::idsToJsonArray(buildResult.createdBeamElementIds));
            data.insert(QStringLiteral("updatedBeamElementIds"), gt::model::idsToJsonArray(buildResult.updatedBeamElementIds));
            data.insert(QStringLiteral("migratedLoadIds"), gt::model::idsToJsonArray(buildResult.migratedLoadIds));
            data.insert(QStringLiteral("migratedConstraintIds"), gt::model::idsToJsonArray(buildResult.migratedConstraintIds));
            data.insert(QStringLiteral("warnings"), gt::model::warningsToJsonArray(buildResult.warnings));
            return gt::ai::ToolResult{true, buildResult.message, data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.create_membrane_elements"),
         QStringLiteral("仅用于用户明确给出三角形的情况，铺膜面用 membrane.create_patches。每项单独给参数。弹性膜传正厚度，不传 forceValue。指定膜力用 analysisType=0 并传正 forceValue，索膜结构先完成无膜平衡并写入 type1 索。E 单位 Pa，materialAngle 相对参考三角形 p1→p2。整批校验，禁止重复。"),
         gt::ai::toolSchema(R"JSON({"required":["membranes"],"properties":{"membranes":{"type":"array","items":{"type":"object","required":["subnodeIds"],"properties":{"subnodeIds":{"type":"array","items":{"type":"integer"},"description":"恰好三个不同的子节点 ID，不能共线，重复三角形禁止创建。"},"name":{"type":"string"},"analysisType":{"type":"integer","enum":[0,1],"description":"默认 1，仅给 forceValue 时推断为 0。0 指定膜力用于找形，1 当前形状为弹性参考。"},"materialModel":{"type":"string","enum":["isotropic","orthotropic"],"description":"默认 isotropic，正交膜须指定 orthotropic 并给 E1、E2、G12（Pa），材料角为弧度。"},"E":{"type":"number","description":"Pa，各向同性"},"poissonRatio":{"type":"number","description":"[-0.49,0.49]，默认 0.3。"},"thickness":{"type":"number","description":"厚度 m，正数。Type 1 必填，Type 0 默认 0.001。"},"density":{"type":"number","description":"kg/m³，非负，默认 0。"},"forceValue":{"type":"number","description":"仅 Type 0，膜力 N/m，须为正。Type 1 必须省略此键，不能传 0 或 null。"},"E1":{"type":"number"},"E2":{"type":"number"},"G12":{"type":"number"},"nu12":{"type":"number","description":"正交膜，绝对值不超过 0.95，nu12²×E2/E1 < 1。"},"materialAngle":{"type":"number","description":"弧度，相对参考三角形 p1->p2"}}}}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const auto items = parameters.value("membranes").toArray();
            if (parameters.size() != 1 || items.isEmpty())
                return membraneInputError(QStringLiteral("顶层仅传非空 membranes 数组，材料和分析类型写在每个三角形内。"));
            using Face = std::array<int, 3>;
            std::set<Face> faces;
            auto addFace = [&faces](const std::vector<int>& ids) {
                Face key{ids[0], ids[1], ids[2]};
                std::sort(key.begin(), key.end());
                return faces.insert(key).second;
            };
            for (const auto& e : guiModel_.elements()) {
                if (gt::model::isMembraneElement(e) && e.subnodeIds.size() == 3) addFace(e.subnodeIds);
            }
            gt::model::GuiModel working = guiModel_;
            QJsonArray created;
            bool needsFormFinding = false;
            {
                auto bulk = working.beginBulkMutation();
                for (qsizetype i = 0; i < items.size(); ++i) {
                    const QJsonObject item = items.at(i).toObject();
                    const QString path = QStringLiteral("membranes[%1] ").arg(i);
                    std::vector<int> ids;
                    if (!membraneIds(item.value("subnodeIds").toArray(), ids) || ids.size() != 3)
                        return membraneInputError(path + QStringLiteral("须给出恰好三个互不重复的正整数子节点 ID。"));
                    if (!addFace(ids))
                        return membraneInputError(path + QStringLiteral("该三角膜已存在或在本批重复，调换顶点顺序也不能重复创建。"));
                    MembraneSettings m;
                    const auto error = readMembraneSettings(item, false, m);
                    if (!error.isEmpty()) return membraneInputError(path + error);
                    QString name = item.value("name").toString().trimmed();
                    if (name.isEmpty()) name = QStringLiteral("AI Membrane %1").arg(working.elements().size()+1);
                    QString reason;
                    const int id = working.addMembraneElement(name, ids, m.analysisType, m.stiffness,
                        m.forceValue, m.poissonRatio, {0,0,0}, m.rhoOverE, m.elasticModulus, m.thickness, m.density, &reason);
                    if (id <= 0) return membraneInputError(path + reason);
                    if (!working.updateMembraneMaterialModel(id, m.materialModel, m.membraneE1, m.membraneE2,
                            m.membraneG12, m.membraneNu12, m.membraneMaterialAngle))
                        return membraneInputError(path + QStringLiteral("无法应用膜材料。"));
                    auto record = membraneProperties(*working.findElement(id));
                    record.insert("id", id);
                    record.insert("name", name);
                    created.append(record);
                    needsFormFinding |= m.analysisType == 0;
                }
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Create Membranes"), true))
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            guiModel_ = std::move(working);
            finishStructuralMutation();
            QJsonObject data{{"created", created}, {"failed", QJsonArray{}}};
            addMembraneGuidance(data, guiModel_, needsFormFinding);
            return gt::ai::ToolResult{true, QStringLiteral("已创建 %1 个膜单元。").arg(created.size()), data};
        });

    // 膜片：与界面「膜片创建」同一套逻辑——闭合边界（索/杆/梁或子节点环）围出膜面，按分割数自动铺三角网格，
    // 边界索/梁在膜边节点处切分。
    aiToolRegistry_.registerTool(
        {QStringLiteral("membrane.create_patches"),
         QStringLiteral("用闭合索杆、梁或角点环铺膜，每个最小闭合框一片。省略全部边界字段才使用当前选择集。可混用，禁止重复。沿用并切分已有边界，原构件 ID 会变化。整批校验。默认 type0 膜。索膜结构先做无膜找形，收敛后用 design.apply_designed_model 写入 type1 索，再铺膜找形。"),
         gt::ai::toolSchema(R"JSON({"properties":{"boundaryElementIds":{"type":"array","items":{"type":"integer"},"description":"边界索/杆线单元 id"},"boundaryBeamElementIds":{"type":"array","items":{"type":"integer"},"description":"边界梁单元 id"},"loops":{"type":"array","items":{"type":"array","items":{"type":"integer"}},"description":"每个闭合环的角点子节点 id，按环向顺序"},"divisionCount":{"type":"integer","description":"每条边界的分割数，1-200，默认 4"},"analysisType":{"type":"integer","enum":[0,1],"description":"默认 0，膜力默认 2000 N/m。0 指定膜力用于找形，1 当前形状为弹性参考。"},"forceValue":{"type":"number","description":"仅 Type 0，膜力 N/m，须为正。Type 1 必须省略此键，不能传 0 或 null。"},"materialModel":{"type":"string","enum":["isotropic","orthotropic"],"description":"默认 isotropic，正交膜须指定 orthotropic 并给 E1、E2、G12（Pa），材料角为弧度。"},"E":{"type":"number","description":"Pa，默认 1e9"},"thickness":{"type":"number","description":"厚度 m，正数。默认 0.001。"},"density":{"type":"number","description":"kg/m³，非负，默认 0。"},"poissonRatio":{"type":"number","description":"[-0.49,0.49]，默认 0.3。"},"E1":{"type":"number"},"E2":{"type":"number"},"G12":{"type":"number"},"nu12":{"type":"number","description":"正交膜，绝对值不超过 0.95，nu12²×E2/E1 < 1。"},"materialAngle":{"type":"number","description":"弧度"}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            using BoundaryTarget = MembraneCreationManager::BoundaryTarget;
            MembraneSettings settings;
            const auto settingsError = readMembraneSettings(parameters, true, settings);
            if (!settingsError.isEmpty()) return membraneInputError(settingsError);
            std::vector<int> elementIds, beamElementIds;
            if (!membraneIds(parameters.value("boundaryElementIds").toArray(), elementIds)
                || !membraneIds(parameters.value("boundaryBeamElementIds").toArray(), beamElementIds))
                return membraneInputError(QStringLiteral("边界 ID 必须是互不重复的正整数。"));
            std::vector<std::vector<int>> subnodeLoops;
            for (const auto& value : parameters.value("loops").toArray()) {
                std::vector<int> ring;
                if (!membraneIds(value.toArray(), ring, true) || ring.size() < 3)
                    return membraneInputError(QStringLiteral("loops[%1] 须有至少三个不同的正整数子节点 ID，环内不能重复。")
                                              .arg(subnodeLoops.size()));
                subnodeLoops.push_back(std::move(ring));
            }
            if (elementIds.empty() && beamElementIds.empty() && subnodeLoops.empty()
                && (parameters.contains("loops") || parameters.contains("boundaryElementIds")
                    || parameters.contains("boundaryBeamElementIds")))
                return membraneInputError(QStringLiteral("显式边界为空。使用当前选择集时请省略所有边界字段。"));
            bool fromSelection = false;
            if (elementIds.empty() && beamElementIds.empty() && subnodeLoops.empty()) {
                for (int id : aiSelectedLineElementIds()) elementIds.push_back(id);
                for (int id : aiSelectedBeamElementIds()) beamElementIds.push_back(id);
                fromSelection = true;
            }
            if (elementIds.empty() && beamElementIds.empty() && subnodeLoops.empty()) {
                return gt::ai::toolError(QStringLiteral("没有边界：给 boundaryElementIds / boundaryBeamElementIds / loops，或先选中边界索/梁。"),
                                         QStringLiteral("missing_boundary"), false);
            }

            std::vector<std::vector<BoundaryTarget>> loops;
            QJsonArray rejected;
            bool searchTruncated = false;
            if (!elementIds.empty() || !beamElementIds.empty()) {
                std::vector<BoundaryTarget> targets;
                for (int id : elementIds) {
                    BoundaryTarget target = MembraneCreationManager::elementTarget(guiModel_, id);
                    if (target.isValid()) {
                        targets.push_back(std::move(target));
                    } else {
                        rejected.push_back(QJsonObject{{QStringLiteral("lineElementId"), id},
                                                       {QStringLiteral("reason"), QStringLiteral("不是有效的索/杆线单元")}});
                    }
                }
                for (int id : beamElementIds) {
                    BoundaryTarget target = MembraneCreationManager::beamElementTarget(guiModel_, id);
                    if (target.isValid()) {
                        targets.push_back(std::move(target));
                    } else {
                        rejected.push_back(QJsonObject{{QStringLiteral("beamElementId"), id},
                                                       {QStringLiteral("reason"), QStringLiteral("不是有效的梁单元")}});
                    }
                }
                std::vector<std::vector<BoundaryTarget>> found =
                    MembraneCreationManager::findClosedLoops(guiModel_, targets, &searchTruncated);
                if (found.empty()) {
                    QJsonObject data;
                    data.insert(QStringLiteral("rejected"), rejected);
                    data.insert(QStringLiteral("searchTruncated"), searchTruncated);
                    return gt::ai::ToolResult{false,
                                              fromSelection
                                                  ? QStringLiteral("选中的线/梁单元没有围成闭合框。")
                                                  : QStringLiteral("给定的边界线/梁单元没有围成闭合框（每个框至少三段且首尾相连）。"),
                                              data};
                }
                std::set<int> usedLines, usedBeams;
                for (auto& loop : found) {
                    for (const auto& side : loop) {
                        usedLines.insert(side.sourceElementId);
                        usedBeams.insert(side.sourceBeamElementId);
                    }
                    loops.push_back(std::move(loop));
                }
                for (const auto& target : targets) {
                    if ((target.sourceElementId > 0 && !usedLines.contains(target.sourceElementId))
                        || (target.sourceBeamElementId > 0 && !usedBeams.contains(target.sourceBeamElementId)))
                        rejected.push_back(QJsonObject{{"id", target.id}, {"reason", QStringLiteral("边界未参与任何闭合环")}});
                }
            }

            if (!subnodeLoops.empty()) {
                // Existing two-end members between consecutive corners become boundary sources.
                std::map<std::pair<int, int>, int> lineByEnds;
                std::map<std::pair<int, int>, int> beamByEnds;
                for (const gt::model::Element& element : guiModel_.elements()) {
                    if (gt::model::isLineElement(element) && element.subnodeIds.size() >= 2) {
                        lineByEnds.emplace(std::minmax(element.subnodeIds.front(), element.subnodeIds.back()), element.id);
                    }
                }
                for (const gt::model::BeamElement& beam : guiModel_.beamElements()) {
                    if (beam.startSubnodeId > 0 && beam.endSubnodeId > 0) {
                        beamByEnds.emplace(std::minmax(beam.startSubnodeId, beam.endSubnodeId), beam.id);
                    }
                }
                for (int loopIndex = 0; loopIndex < static_cast<int>(subnodeLoops.size()); ++loopIndex) {
                    const auto& ring = subnodeLoops[static_cast<std::size_t>(loopIndex)];
                    QString reason;
                    for (int id : ring) {
                        if (guiModel_.findSubnode(id) == nullptr) {
                            reason = QStringLiteral("子节点 #%1 不存在").arg(id);
                            break;
                        }
                    }
                    if (!reason.isEmpty()) {
                        rejected.push_back(QJsonObject{{QStringLiteral("loopIndex"), loopIndex},
                                                       {QStringLiteral("reason"), reason}});
                        continue;
                    }
                    std::vector<BoundaryTarget> loop;
                    for (std::size_t i = 0; i < ring.size(); ++i) {
                        const int a = ring[i];
                        const int b = ring[(i + 1) % ring.size()];
                        BoundaryTarget target;
                        if (const auto line = lineByEnds.find(std::minmax(a, b)); line != lineByEnds.end()) {
                            target = MembraneCreationManager::elementTarget(guiModel_, line->second);
                        } else if (const auto beam = beamByEnds.find(std::minmax(a, b)); beam != beamByEnds.end()) {
                            target = MembraneCreationManager::beamElementTarget(guiModel_, beam->second);
                        }
                        if (target.isValid()) {
                            if (target.chainSubnodeIds.front() != a) {
                                std::reverse(target.chainSubnodeIds.begin(), target.chainSubnodeIds.end());
                            }
                        } else {
                            target = BoundaryTarget{};
                            target.kind = BoundaryTarget::Kind::Subnode;
                            target.id = a;
                            target.chainSubnodeIds = {a, b};
                        }
                        loop.push_back(std::move(target));
                    }
                    loops.push_back(std::move(loop));
                }
            }

            if (!rejected.isEmpty() || searchTruncated) {
                return gt::ai::toolError(QStringLiteral("整批未创建。存在无效边界或闭合环搜索被截断，请核对边界或缩小范围。"),
                    QStringLiteral("invalid_parameters"), true, {{"rejected", rejected}, {"searchTruncated", searchTruncated}});
            }
            std::set<std::set<std::pair<int,int>>> rims;
            for (const auto& loop : loops) {
                std::set<std::pair<int,int>> edges;
                for (const auto& side : loop) {
                    const auto& chain = side.chainSubnodeIds;
                    for (std::size_t i = 1; i < chain.size(); ++i) {
                        if (!edges.insert(std::minmax(chain[i-1], chain[i])).second)
                            return membraneInputError(QStringLiteral("同一闭合环重复经过一条边。"));
                    }
                }
                if (!rims.insert(std::move(edges)).second)
                    return membraneInputError(QStringLiteral("本批含重复膜片边界，反转或更换起点也算重复。"));
            }
            gt::model::GuiModel working = guiModel_;
            const MembraneCreationManager::BatchOutcome outcome =
                MembraneCreationManager::createPatches(working, loops, settings);
            if (!outcome.ok)
                return membraneInputError(outcome.failureText.isEmpty() ? QStringLiteral("膜片创建失败。") : outcome.failureText);
            const auto& ids = outcome.created.createdMembraneElementIds;
            const auto* first = ids.empty() ? nullptr : working.findElement(ids.front());
            if (!first) return membraneInputError(QStringLiteral("未能生成有效膜单元。"));
            const auto effective = membraneProperties(*first);
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 创建膜片"), true))
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            guiModel_ = std::move(working);
            finishStructuralMutation();

            // Compact id ranges: a batch can create thousands of triangles.
            const auto idRanges = [](std::vector<int> ids) {
                std::sort(ids.begin(), ids.end());
                QJsonArray ranges;
                for (std::size_t i = 0; i < ids.size();) {
                    std::size_t j = i;
                    while (j + 1 < ids.size() && ids[j + 1] == ids[j] + 1) ++j;
                    ranges.push_back(i == j ? QString::number(ids[i])
                                            : QStringLiteral("%1-%2").arg(ids[i]).arg(ids[j]));
                    i = j + 1;
                }
                return ranges;
            };
            const auto& created = outcome.created;
            QJsonObject data;
            data.insert(QStringLiteral("patchCount"), outcome.loopCount);
            data.insert(QStringLiteral("membraneCount"), static_cast<int>(created.createdMembraneElementIds.size()));
            data.insert(QStringLiteral("membraneElementIdRanges"), idRanges(created.createdMembraneElementIds));
            data.insert(QStringLiteral("createdNodeCount"), static_cast<int>(created.createdNodeIds.size()));
            data.insert(QStringLiteral("boundarySegmentElementIdRanges"), idRanges(created.createdBoundaryElementIds));
            data.insert(QStringLiteral("boundarySegmentBeamElementIdRanges"), idRanges(created.createdBoundaryBeamElementIds));
            data.insert(QStringLiteral("replacedLineElementIds"), gt::model::idsToJsonArray(created.replacedBoundaryElementIds));
            data.insert(QStringLiteral("replacedBeamElementIds"), gt::model::idsToJsonArray(created.replacedBoundaryBeamElementIds));
            data.insert("material", effective);
            addMembraneGuidance(data, guiModel_, settings.analysisType == 0);
            data.insert(QStringLiteral("analysisType"), settings.analysisType);
            data.insert(QStringLiteral("divisionCount"), settings.divisionCount);
            if (!created.replacedBoundaryElementIds.empty() || !created.replacedBoundaryBeamElementIds.empty()) {
                data.insert(QStringLiteral("note"),
                            QStringLiteral("边界索/梁已在膜边节点处切分成多段，原 id 不再存在；后续引用边界请用 boundarySegment* 或重新查询。"));
            }
            return gt::ai::ToolResult{true, MembraneCreationManager::batchSummary(outcome), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("membrane.update_materials"),
         QStringLiteral("Update membrane material parameters. Parameters: targetElementIds, materialModel isotropic|orthotropic, E, thickness, density, poissonRatio, E1, E2, G12, nu12, materialAngle radians. For isotropic use E/thickness/density/poissonRatio; for orthotropic use E1/E2/G12/nu12/thickness/density/materialAngle."),
         gt::ai::toolSchema(R"JSON({"required":["targetElementIds"],"properties":{"targetElementIds":{"type":"array","items":{"type":"integer"}},"materialModel":{"type":"string","enum":["isotropic","orthotropic"]},"E":{"type":"number"},"poissonRatio":{"type":"number"},"thickness":{"type":"number"},"density":{"type":"number"},"E1":{"type":"number"},"E2":{"type":"number"},"G12":{"type":"number"},"nu12":{"type":"number"},"materialAngle":{"type":"number"},"resetReferenceMetricToCurrent":{"type":"boolean"}},"type":"object"})JSON")},
        [this, toIntVector, toJsonArray, finishStructuralMutation](const QJsonObject& parameters) {
            std::vector<int> elementIds = toIntVector(parameters.value(QStringLiteral("targetElementIds")).toArray());
            if (elementIds.empty()) {
                for (const auto& element : guiModel_.elements()) {
                    if (gt::model::isMembraneElement(element)) {
                        elementIds.push_back(element.id);
                    }
                }
            }
            if (elementIds.empty()) {
                return gt::ai::ToolResult{false, QStringLiteral("No membrane elements selected."), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Update Membrane Materials"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const QString materialModel =
                parameters.value(QStringLiteral("materialModel")).toString(QStringLiteral("isotropic"));
            int updated = 0;
            QJsonArray failed;
            for (int elementId : elementIds) {
                const gt::model::Element* element = guiModel_.findElement(elementId);
                if (element == nullptr || !gt::model::isMembraneElement(*element)) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), elementId);
                    item.insert(QStringLiteral("reason"), QStringLiteral("Not a membrane element."));
                    failed.push_back(item);
                    continue;
                }
                const double E = parameters.value(QStringLiteral("E")).toDouble(element->elasticModulus);
                const double thickness = parameters.value(QStringLiteral("thickness")).toDouble(element->thickness);
                const double density = parameters.value(QStringLiteral("density")).toDouble(element->density);
                const double poissonRatio =
                    parameters.value(QStringLiteral("poissonRatio")).toDouble(element->poissonRatio);
                std::array<double, 3> referenceMetric = element->referenceMetric;
                if (parameters.value(QStringLiteral("resetReferenceMetricToCurrent")).toBool(false)
                    && !guiModel_.membraneReferenceMetricFromCurrent(element->subnodeIds, &referenceMetric)) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), elementId);
                    item.insert(QStringLiteral("reason"), QStringLiteral("Current membrane geometry is degenerate."));
                    failed.push_back(item);
                    continue;
                }
                if (!guiModel_.updateMembraneElement(elementId,
                                                     element->analysisType,
                                                     E * thickness,
                                                     element->forceValue,
                                                     poissonRatio,
                                                     referenceMetric,
                                                     E > 0.0 ? density / E : 0.0,
                                                     E,
                                                     thickness,
                                                     density)) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), elementId);
                    item.insert(QStringLiteral("reason"), QStringLiteral("Failed to update membrane base material."));
                    failed.push_back(item);
                    continue;
                }
                const double E1 = parameters.value(QStringLiteral("E1")).toDouble(element->membraneE1 > 0.0 ? element->membraneE1 : E);
                const double E2 = parameters.value(QStringLiteral("E2")).toDouble(element->membraneE2 > 0.0 ? element->membraneE2 : E);
                const double G12 = parameters.value(QStringLiteral("G12")).toDouble(element->membraneG12 > 0.0 ? element->membraneG12 : E / (2.0 * (1.0 + poissonRatio)));
                const double nu12 = parameters.value(QStringLiteral("nu12")).toDouble(element->membraneNu12);
                const double angle = parameters.value(QStringLiteral("materialAngle")).toDouble(element->membraneMaterialAngle);
                guiModel_.updateMembraneMaterialModel(elementId, materialModel, E1, E2, G12, nu12, angle);
                ++updated;
            }
            if (updated <= 0) {
                discardLatestModellingUndoSnapshot();
                QJsonObject data;
                data.insert(QStringLiteral("failed"), failed);
                return gt::ai::ToolResult{false, QStringLiteral("No membrane materials were updated."), data};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("updatedCount"), updated);
            data.insert(QStringLiteral("updatedElementIds"), toJsonArray(elementIds));
            data.insert(QStringLiteral("failed"), failed);
            return gt::ai::ToolResult{true, QStringLiteral("Membrane materials updated."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("membrane.assign_orthotropic_directions"),
         QStringLiteral("Assign orthotropic membrane material directions. Parameters: targetElementIds, directionMode global_direction|boundary_tangent|boundary_normal, direction [x,y,z], boundarySubnodeIds, boundaryElementIds, smoothingIterations, optional setMaterialModel=true."),
         gt::ai::toolSchema(R"JSON({"required":["targetElementIds"],"properties":{"targetElementIds":{"type":"array","items":{"type":"integer"}},"directionMode":{"type":"string","enum":["global_direction","boundary_tangent","boundary_normal"]},"direction":{"type":"array","items":{"type":"number"},"description":"[x,y,z]，global_direction 用"},"boundarySubnodeIds":{"type":"array","items":{"type":"integer"}},"boundaryElementIds":{"type":"array","items":{"type":"integer"}},"smoothingIterations":{"type":"integer"},"setMaterialModel":{"type":"boolean"}},"type":"object"})JSON")},
        [this, toIntVector, finishStructuralMutation](const QJsonObject& parameters) {
            gt::model::MembraneDirectionOptions options;
            options.elementIds = toIntVector(parameters.value(QStringLiteral("targetElementIds")).toArray());
            const QString mode = parameters.value(QStringLiteral("directionMode")).toString(QStringLiteral("global_direction"));
            if (mode == QStringLiteral("boundary_tangent")) {
                options.mode = gt::model::MembraneDirectionOptions::Mode::BoundaryTangent;
            } else if (mode == QStringLiteral("boundary_normal")) {
                options.mode = gt::model::MembraneDirectionOptions::Mode::BoundaryNormal;
            }
            if (parameters.contains(QStringLiteral("direction"))) {
                const QJsonArray direction = parameters.value(QStringLiteral("direction")).toArray();
                if (direction.size() >= 3) {
                    options.direction = gt::math::Vector3(direction.at(0).toDouble(),
                                                          direction.at(1).toDouble(),
                                                          direction.at(2).toDouble());
                }
            }
            options.boundarySubnodeIds = toIntVector(parameters.value(QStringLiteral("boundarySubnodeIds")).toArray());
            options.boundaryElementIds = toIntVector(parameters.value(QStringLiteral("boundaryElementIds")).toArray());
            options.smoothingIterations = parameters.value(QStringLiteral("smoothingIterations")).toInt(30);
            const gt::model::MembraneDirectionResult assignment =
                gt::model::MembraneDirectionFieldService::assign(guiModel_, options);
            if (!assignment.success) {
                return gt::ai::ToolResult{false, assignment.message, {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Assign Membrane Directions"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const bool setMaterialModel = parameters.value(QStringLiteral("setMaterialModel")).toBool(true);
            int updated = 0;
            for (const auto& [elementId, angle] : assignment.materialAngles) {
                const gt::model::Element* element = guiModel_.findElement(elementId);
                if (element == nullptr || !gt::model::isMembraneElement(*element)) {
                    continue;
                }
                guiModel_.updateMembraneMaterialModel(elementId,
                                                      setMaterialModel ? QStringLiteral("orthotropic") : element->membraneMaterialModel,
                                                      element->membraneE1,
                                                      element->membraneE2,
                                                      element->membraneG12,
                                                      element->membraneNu12,
                                                      angle);
                ++updated;
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("updatedCount"), updated);
            data.insert(QStringLiteral("lowProjectionCount"), assignment.lowProjectionCount);
            data.insert(QStringLiteral("maxNeighborAngleJumpRadians"), assignment.maxNeighborAngleJump);
            return gt::ai::ToolResult{updated > 0, QStringLiteral("Membrane directions assigned."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.create_super_element"), QStringLiteral("Create one super element. Parameters: name, subnodeIds, diagonalStiffness or stiffnessMatrixRows."), gt::ai::toolSchema(R"JSON({"required":["subnodeIds"],"properties":{"name":{"type":"string"},"subnodeIds":{"type":"array","items":{"type":"integer"}},"diagonalStiffness":{"type":"number","description":"对角刚度，默认 1e4"},"stiffnessMatrixRows":{"type":"array","items":{"type":"array","items":{"type":"number"}},"description":"3n×3n 刚度矩阵行，优先于 diagonalStiffness"},"referenceCoords":{"type":"array","items":{"type":"array","items":{"type":"number"}}},"enabled":{"type":"boolean"}},"type":"object"})JSON")},
        [this, toIntVector, toVector3, finishStructuralMutation](const QJsonObject& parameters) {
            const std::vector<int> subnodeIds = toIntVector(parameters.value(QStringLiteral("subnodeIds")).toArray());
            if (subnodeIds.empty()) {
                return gt::ai::ToolResult{false, QStringLiteral("No subnode ids provided."), {}};
            }
            const int dofCount = 3 * static_cast<int>(subnodeIds.size());
            gt::math::Matrix stiffness = gt::math::Matrix::Zero(dofCount, dofCount);
            const QJsonArray rows = parameters.value(QStringLiteral("stiffnessMatrixRows")).toArray();
            if (!rows.isEmpty()) {
                if (rows.size() != dofCount) {
                    return gt::ai::ToolResult{false, QStringLiteral("Invalid stiffness matrix row count."), {}};
                }
                for (int row = 0; row < dofCount; ++row) {
                    const QJsonArray cols = rows[row].toArray();
                    if (cols.size() != dofCount) {
                        return gt::ai::ToolResult{false, QStringLiteral("Invalid stiffness matrix column count."), {}};
                    }
                    for (int col = 0; col < dofCount; ++col) {
                        stiffness(row, col) = cols[col].toDouble();
                    }
                }
            } else {
                stiffness = diagonalMatrix(dofCount, parameters.value(QStringLiteral("diagonalStiffness")).toDouble(1.0e4));
            }
            std::vector<gt::math::Vector3> referenceCoords;
            const QJsonArray coords = parameters.value(QStringLiteral("referenceCoords")).toArray();
            if (coords.size() == static_cast<int>(subnodeIds.size())) {
                referenceCoords.reserve(static_cast<std::size_t>(coords.size()));
                for (const QJsonValue& value : coords) {
                    const QJsonArray coord = value.toArray();
                    if (coord.size() >= 3) {
                        referenceCoords.emplace_back(coord[0].toDouble(), coord[1].toDouble(), coord[2].toDouble());
                    }
                }
            }
            if (referenceCoords.size() != subnodeIds.size()) {
                referenceCoords.clear();
                referenceCoords.reserve(subnodeIds.size());
                for (int subnodeId : subnodeIds) {
                    const gt::model::Subnode* subnode = guiModel_.findSubnode(subnodeId);
                    referenceCoords.push_back(subnode == nullptr
                                                  ? gt::math::Vector3::Zero()
                                                  : gt::math::Vector3(subnode->preciseLocalCoord.x(),
                                                                      subnode->preciseLocalCoord.y(),
                                                                      subnode->preciseLocalCoord.z()));
                }
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Create Super Element"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const QString name = parameters.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                                      ? QStringLiteral("Prestress optimization failed without a detailed message.")
                                     : parameters.value(QStringLiteral("name")).toString().trimmed();
            const int id = guiModel_.addSuperElement(name,
                                                     subnodeIds,
                                                     referenceCoords,
                                                     stiffness,
                                                     parameters.value(QStringLiteral("enabled")).toBool(true));
            if (id <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("Super element creation failed."), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("id"), id);
            data.insert(QStringLiteral("name"), name);
            return gt::ai::ToolResult{true, QStringLiteral("Super element created."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.update_line_elements"),
         QStringLiteral("批量修改索或杆。顶层传非空 lineElementIds 数组，选中项先查 query.selection。初应变与轴力不可同传，按原类型分批修改，明确切换类型时按目标类型传参。只改材料或截面时省略 initialStrain 和 forceValue。禁用 0 或 null 占位，禁传 restLength。接触单元单独一批，传 lineElementIds 和 contact 局部字段（m、N/m），单个时可传 subnodeIds 改两端。"),
         gt::ai::toolSchema(R"JSON({"required":["lineElementIds"],"properties":{"contact":{"type":"object","additionalProperties":false,"properties":{"mode":{"type":"string","enum":["repulsion","adhesion"]},"distance":{"type":"number","minimum":0},"stiffness":{"type":"number","exclusiveMinimum":0},"activationDistance":{"type":"number"},"smoothWidth":{"type":"number","minimum":1e-12},"dampingRatio":{"type":"number","minimum":0,"maximum":5}}},"subnodeIds":{"type":"array","items":{"type":"integer"},"minItems":2,"maxItems":2},"lineElementIds":{"type":"array","items":{"type":"integer"},"description":"线单元 ID 数组，不用 elementId、elementIds、ids、selected 或 selection。"},"analysisType":{"type":"integer","enum":[0,1],"description":"省略则保持原类型。1 用 initialStrain，0 用 forceValue。"},"role":{"type":"string","enum":["Cable","Strut"]},"elasticModulus":{"type":"number","description":"Pa"},"area":{"type":"number","description":"m2"},"density":{"type":"number","description":"kg/m3"},"initialStrain":{"type":"number","description":"仅 analysisType=1，初应变（无量纲），必须省略 forceValue。"},"forceValue":{"type":"number","description":"仅 analysisType=0，指定轴力（N），必须省略 initialStrain。"},"frictionEnabled":{"type":"boolean"},"frictionWrapAngles":{"type":"array","items":{"type":"number"}}},"type":"object"})JSON")},
        [this, toIntVector, toIdJsonArray, finishStructuralMutation, validateLineElementMutationInput, changeContacts](const QJsonObject& parameters) {
            if (parameters.contains("contact") || parameters.contains("subnodeIds")) return changeContacts(parameters, false);
            auto lineElementUpdateSchema = []() {
                QJsonObject schema;
                schema.insert(QStringLiteral("required"), QJsonArray{QStringLiteral("lineElementIds")});
                schema.insert(QStringLiteral("lineElementIds"),
                              QStringLiteral("Top-level non-empty array of line element ids, for example [1363]. Do not use elementId, elementIds, ids, selected, or selection."));
                schema.insert(QStringLiteral("type1Example"),
                              QJsonObject{{QStringLiteral("lineElementIds"), QJsonArray{1363}},
                                          {QStringLiteral("analysisType"), 1},
                                          {QStringLiteral("initialStrain"), 0.001}});
                schema.insert(QStringLiteral("type0Example"),
                              QJsonObject{{QStringLiteral("lineElementIds"), QJsonArray{1363}},
                                          {QStringLiteral("analysisType"), 0},
                                          {QStringLiteral("forceValue"), 100000}});
                schema.insert(QStringLiteral("materialExample"),
                              QJsonObject{{QStringLiteral("lineElementIds"), QJsonArray{1363}},
                                          {QStringLiteral("stiffness"), 1000000},
                                          {QStringLiteral("elasticModulus"), 160000000000.0},
                                          {QStringLiteral("area"), 0.0001},
                                          {QStringLiteral("density"), 7850}});
                schema.insert(QStringLiteral("forbiddenFields"),
                              QJsonArray{QStringLiteral("elementId"),
                                         QStringLiteral("elementIds"),
                                         QStringLiteral("ids"),
                                         QStringLiteral("selected"),
                                         QStringLiteral("selection"),
                                         QStringLiteral("restLength"),
                                         QStringLiteral("prestress"),
                                         QStringLiteral("initialForce")});
                schema.insert(QStringLiteral("selectionRule"),
                              QStringLiteral("If the user says selected/current line elements, call query.selection first, then pass its lineElementIds array here."));
                return schema;
            };
            const std::vector<int> ids = toIntVector(parameters.value(QStringLiteral("lineElementIds")).toArray());
            if (ids.empty()) {
                QJsonObject data;
                data.insert(QStringLiteral("schema"), lineElementUpdateSchema());
                data.insert(QStringLiteral("receivedKeys"), QJsonArray::fromStringList(parameters.keys()));
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("model.update_line_elements requires top-level lineElementIds as a non-empty array. Do not use elementId, elementIds, ids, selected, or selection."),
                    data};
            }
            for (int id : ids) {
                const auto* e = guiModel_.findElement(id);
                if (e && gt::model::isAxialSpring(*e))
                    return gt::ai::toolError("弹簧和阻尼器请使用 model.set_spring 修改。", "invalid_element_type", false);
            }
            const QString validationError = validateLineElementMutationInput(ids, parameters, QStringLiteral("updates"));
            if (!validationError.isEmpty()) {
                QJsonObject data;
                data.insert(QStringLiteral("schema"), lineElementUpdateSchema());
                return gt::ai::ToolResult{
                    false,
                    validationError,
                    data};
            }
            gt::model::LineElementBatchUpdate update;
            update.overwriteAnalysisType = parameters.contains(QStringLiteral("analysisType"));
            update.analysisType = parameters.value(QStringLiteral("analysisType")).toInt(1) == 0 ? 0 : 1;
            update.overwriteRole = parameters.contains(QStringLiteral("role"));
            update.role = gt::model::normalizedLineElementRole(
                parameters.value(QStringLiteral("role")).toString(QStringLiteral("Cable")));
            update.overwriteForceValue = parameters.contains(QStringLiteral("forceValue"));
            update.forceValue = parameters.value(QStringLiteral("forceValue")).toDouble();
            update.overwriteStiffness = parameters.contains(QStringLiteral("stiffness"));
            update.stiffness = parameters.value(QStringLiteral("stiffness")).toDouble();
            update.overwriteInitialStrain = parameters.contains(QStringLiteral("initialStrain"));
            update.initialStrain = parameters.value(QStringLiteral("initialStrain")).toDouble();
            update.overwriteRhoOverE = parameters.contains(QStringLiteral("rhoOverE"));
            update.rhoOverE = parameters.value(QStringLiteral("rhoOverE")).toDouble();
            update.overwriteElasticModulus = parameters.contains(QStringLiteral("elasticModulus"));
            update.elasticModulus = parameters.value(QStringLiteral("elasticModulus")).toDouble(2.06e11);
            update.overwriteArea = parameters.contains(QStringLiteral("area"));
            update.area = parameters.value(QStringLiteral("area")).toDouble();
            update.overwriteDensity = parameters.contains(QStringLiteral("density"));
            update.density = parameters.value(QStringLiteral("density")).toDouble();
            update.overwriteFrictionEnabled = parameters.contains(QStringLiteral("frictionEnabled"));
            update.frictionEnabled = parameters.value(QStringLiteral("frictionEnabled")).toBool(false);
            if (parameters.contains(QStringLiteral("frictionWrapAngles"))) {
                update.overwriteFrictionWrapAngles = true;
                const QJsonArray angles = parameters.value(QStringLiteral("frictionWrapAngles")).toArray();
                update.frictionWrapAngles.reserve(static_cast<std::size_t>(angles.size()));
                for (const QJsonValue& value : angles) {
                    update.frictionWrapAngles.push_back(value.toDouble());
                }
            }
            if (!update.overwriteAnalysisType
                && !update.overwriteRole
                && !update.overwriteForceValue
                && !update.overwriteStiffness
                && !update.overwriteInitialStrain
                && !update.overwriteRhoOverE
                && !update.overwriteElasticModulus
                && !update.overwriteArea
                && !update.overwriteDensity
                && !update.overwriteFrictionEnabled
                && !update.overwriteFrictionWrapAngles) {
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("No line element update fields provided. Allowed fields: analysisType, role, stiffness, rhoOverE, elasticModulus, area, density, frictionEnabled, frictionWrapAngles, plus exactly one type-specific control field: type1 initialStrain or type0 forceValue."),
                    QJsonObject{{QStringLiteral("schema"), lineElementUpdateSchema()}}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Update Elements"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            int failed = 0;
            std::vector<int> updatedElementIds;
            const int updated = guiModel_.updateLineElementsBatch(ids, update, &failed, &updatedElementIds);
            if (updated <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("No elements updated."), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("updated"), updated);
            data.insert(QStringLiteral("failed"), failed);
            data.insert(QStringLiteral("updatedElementIds"), toIdJsonArray(updatedElementIds));
            data.insert(QStringLiteral("analysisType"), update.overwriteAnalysisType ? update.analysisType : QJsonValue());
            if (update.overwriteForceValue) {
                data.insert(QStringLiteral("forceValue"), update.forceValue);
            }
            return gt::ai::ToolResult{true, QStringLiteral("Line elements updated."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("model.update_beam_elements"), QStringLiteral("Batch update beam elements. Fixed schema: beamElementIds plus E, A, Iy, Iz, J, density, poissonRatio, enabled."), gt::ai::toolSchema(R"JSON({"required":["beamElementIds"],"properties":{"beamElementIds":{"type":"array","items":{"type":"integer"}},"E":{"type":"number"},"A":{"type":"number"},"Iy":{"type":"number"},"Iz":{"type":"number"},"J":{"type":"number"},"density":{"type":"number"},"poissonRatio":{"type":"number"},"enabled":{"type":"boolean"}},"type":"object"})JSON")},
        [this, toIntVector, finishStructuralMutation](const QJsonObject& parameters) {
            const std::vector<int> ids = toIntVector(parameters.value(QStringLiteral("beamElementIds")).toArray());
            if (ids.empty()) {
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("beamElementIds must be a non-empty array. Example: {\"beamElementIds\":[12],\"E\":206000000000,\"A\":0.0001}"),
                    {}};
            }
            gt::model::BeamElementBatchUpdate update;
            update.overwriteElasticModulus = parameters.contains(QStringLiteral("E"));
            update.elasticModulus = parameters.value(QStringLiteral("E")).toDouble(2.06e11);
            update.overwriteArea = parameters.contains(QStringLiteral("A"));
            update.area = parameters.value(QStringLiteral("A")).toDouble(1.0e-4);
            update.overwriteInertiaY = parameters.contains(QStringLiteral("Iy"));
            update.inertiaY = parameters.value(QStringLiteral("Iy")).toDouble(1.0e-8);
            update.overwriteInertiaZ = parameters.contains(QStringLiteral("Iz"));
            update.inertiaZ = parameters.value(QStringLiteral("Iz")).toDouble(1.0e-8);
            update.overwriteTorsionConstant = parameters.contains(QStringLiteral("J"));
            update.torsionConstant = parameters.value(QStringLiteral("J")).toDouble(1.0e-8);
            update.overwriteDensity = parameters.contains(QStringLiteral("density"));
            update.density = parameters.value(QStringLiteral("density")).toDouble(0.0);
            update.overwritePoissonRatio = parameters.contains(QStringLiteral("poissonRatio"));
            update.poissonRatio = parameters.value(QStringLiteral("poissonRatio")).toDouble(0.3);
            update.overwriteEnabled = parameters.contains(QStringLiteral("enabled"));
            update.enabled = parameters.value(QStringLiteral("enabled")).toBool(true);
            if (!update.overwriteElasticModulus
                && !update.overwriteArea
                && !update.overwriteInertiaY
                && !update.overwriteInertiaZ
                && !update.overwriteTorsionConstant
                && !update.overwriteDensity
                && !update.overwritePoissonRatio
                && !update.overwriteEnabled) {
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("No beam update fields provided. Allowed fields: E, A, Iy, Iz, J, density, poissonRatio, enabled."),
                    {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI Update Beams"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            int failed = 0;
            const int updated = guiModel_.updateBeamElementsBatch(ids, update, &failed);
            if (updated <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("No beams updated."), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("updated"), updated);
            data.insert(QStringLiteral("failed"), failed);
            return gt::ai::ToolResult{true, QStringLiteral("Beam elements updated."), data};
        });


}
