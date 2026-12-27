#include "ui/UiLanguage.h"
#include "MainWindow.h"
#include "analysis/ForceDisplacement.h"

#include "ai/AiToolHelpers.h"
#include "ai/tools/AiViewportRendering.h"
#include "construction/ConstructionSimulationStorage.h"
#include "export/CalculationReportGenerator.h"
#include "postprocessing/MainWindowPostProcessingHelpers.h"

#include <QDate>
#include <QDir>
#include <QFileInfo>
#include <QImage>
#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QSize>
#include <QStandardPaths>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QTreeWidgetItemIterator>

#include <algorithm>
#include <vector>
#include <limits>
#include <cmath>
#include <type_traits>
#include <utility>

namespace {

constexpr int kTaskItemKindRole = Qt::UserRole + 1;
constexpr int kTaskIdRole = Qt::UserRole + 2;
constexpr int kTaskPreviewKindRole = Qt::UserRole + 3;

template <typename Values>
QJsonArray toJsonArray(const Values& values) {
    QJsonArray array;
    for (int value : values) {
        array.push_back(value);
    }
    return array;
}

QString normalizePostPreviewKind(const QJsonObject& parameters) {
    QString previewKind = parameters.value(QStringLiteral("previewKind")).toString().trimmed().toLower();
    auto normalizeStepPreview = [](const QString& value) {
        if (value.contains(QLatin1Char(':'))) {
            return value;
        }
        if (value.startsWith(QStringLiteral("static_step_displacement_"))
            || value.startsWith(QStringLiteral("driven_step_shape_"))) {
            return value + QStringLiteral(":total");
        }
        if (value.startsWith(QStringLiteral("static_step_force_"))
            || value.startsWith(QStringLiteral("driven_step_force_"))) {
            return value + QStringLiteral(":axial");
        }
        return value;
    };
    previewKind = normalizeStepPreview(previewKind);
    if (!previewKind.isEmpty()
        && (previewKind.contains(QLatin1Char(':'))
            || previewKind == QStringLiteral("finalshape")
            || previewKind == QStringLiteral("static_animation")
            || previewKind == QStringLiteral("static_response_curve")
            || previewKind == QStringLiteral("static_friction_table")
            || previewKind == QStringLiteral("driven_animation")
            || previewKind == QStringLiteral("driven_response_curve"))) {
        return previewKind;
    }

    const QString kind = parameters.value(QStringLiteral("kind")).toString().trimmed().toLower();
    const QString field = parameters.value(QStringLiteral("field")).toString().trimmed().toLower();
    QString component = parameters.value(QStringLiteral("component")).toString().trimmed().toLower();
    if (component.isEmpty()) {
        component = QStringLiteral("total");
    }
    const int stepIndex = parameters.value(QStringLiteral("stepIndex")).toInt(0);
    const QString base = !previewKind.isEmpty() ? previewKind : (!kind.isEmpty() ? kind : field);
    if (base == QStringLiteral("shape") || base == QStringLiteral("finalshape")) {
        return QStringLiteral("finalshape");
    }
    if (base == QStringLiteral("static_animation")) {
        return QStringLiteral("static_animation");
    }
    if (base == QStringLiteral("driven_animation") || base == QStringLiteral("animation")) {
        return QStringLiteral("driven_animation");
    }
    if (base == QStringLiteral("static_response_curve")) {
        return QStringLiteral("static_response_curve");
    }
    if (base == QStringLiteral("driven_response_curve") || base == QStringLiteral("response_curve")) {
        return QStringLiteral("driven_response_curve");
    }
    if (base == QStringLiteral("static_friction_table") || base == QStringLiteral("friction")) {
        return QStringLiteral("static_friction_table");
    }
    if (base == QStringLiteral("force") || base == QStringLiteral("internalforce") || base == QStringLiteral("internal_force")) {
        if (component == QStringLiteral("momenty") || component == QStringLiteral("my")) {
            component = QStringLiteral("moment_y");
        } else if (component == QStringLiteral("momentz") || component == QStringLiteral("mz")) {
            component = QStringLiteral("moment_z");
        } else if (component == QStringLiteral("stress")
                   || component == QStringLiteral("sigma")
                   || component == QStringLiteral("应力")) {
            component = QStringLiteral("stress");
        } else if (component.isEmpty() || component == QStringLiteral("total")) {
            component = QStringLiteral("axial");
        }
        return QStringLiteral("internalforce:%1").arg(component);
    }
    if (base == QStringLiteral("displacement") || base == QStringLiteral("disp")) {
        return QStringLiteral("displacement:%1").arg(component);
    }
    if (base == QStringLiteral("static_step_displacement") && stepIndex > 0) {
        return QStringLiteral("static_step_displacement_%1:%2").arg(stepIndex).arg(component);
    }
    if (base == QStringLiteral("static_step_force") && stepIndex > 0) {
        if (component == QStringLiteral("stress")
            || component == QStringLiteral("sigma")
            || component == QStringLiteral("应力")) {
            component = QStringLiteral("stress");
        }
        if (component == QStringLiteral("total")) {
            component = QStringLiteral("axial");
        }
        return QStringLiteral("static_step_force_%1:%2").arg(stepIndex).arg(component);
    }
    if (base == QStringLiteral("driven_step_shape") && stepIndex > 0) {
        return QStringLiteral("driven_step_shape_%1:%2").arg(stepIndex).arg(component);
    }
    if (base == QStringLiteral("driven_step_force") && stepIndex > 0) {
        if (component == QStringLiteral("stress")
            || component == QStringLiteral("sigma")
            || component == QStringLiteral("应力")) {
            component = QStringLiteral("stress");
        }
        if (component == QStringLiteral("total")) {
            component = QStringLiteral("axial");
        }
        return QStringLiteral("driven_step_force_%1:%2").arg(stepIndex).arg(component);
    }
    return previewKind;
}

QTreeWidgetItem* findTaskTreePreviewItem(QTreeWidget* tree,
                                         int taskId,
                                         const QString& itemKind,
                                         const QString& previewKind) {
    if (tree == nullptr || taskId <= 0 || itemKind.isEmpty() || previewKind.isEmpty()) {
        return nullptr;
    }

    QTreeWidgetItemIterator iterator(tree);
    while (*iterator != nullptr) {
        QTreeWidgetItem* item = *iterator;
        if (item->data(0, kTaskItemKindRole).toString() == itemKind
            && item->data(0, kTaskIdRole).toInt() == taskId
            && item->data(0, kTaskPreviewKindRole).toString() == previewKind) {
            return item;
        }
        ++iterator;
    }
    return nullptr;
}

int intFromJsonValue(const QJsonValue& value) {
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

std::vector<int> toIntVector(const QJsonArray& array) {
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

void appendUniqueInt(QVector<int>& values, int value) {
    if (value > 0 && !values.contains(value)) {
        values.push_back(value);
    }
}

// 静力任务的分步结果不一定带模型（直接运行时只有 task.resultModel），这时按任务结果模型查构件。
const gt::model::GuiModel* stepPreviewModel(const gt::model::GuiModel& stepModel, const gt::analysis::AnalysisTask& task) {
    if (task.typeKey == "dynamic" && !task.staticResult.referenceModel.generalizedNodes().empty())
        return &task.staticResult.referenceModel; // 末态已移除断索，读早期帧仍需其截面与单元信息。
    return stepModel.generalizedNodes().empty() ? &task.resultModel : &stepModel;
}

struct ResultFrameRef {
    const gt::analysis::FormFindingResult* result = nullptr;
    const gt::model::GuiModel* referenceModel = nullptr;
    const gt::model::GuiModel* previewModel = nullptr;
    int stepIndex = 0;
};

// 静力/驱动任务的一步结果；requestedStepIndex<=0 取最后一步。返回错误说明，成功为空。
QString resolveResultFrame(const gt::analysis::AnalysisTask& task, int requestedStepIndex, ResultFrameRef* frame) {
    const auto pickStep = [requestedStepIndex](const auto& steps) {
        using Step = std::remove_reference_t<decltype(steps.back())>;
        const Step* step = &steps.back();
        if (requestedStepIndex > 0) {
            step = nullptr;
            for (const auto& candidate : steps) {
                if (candidate.index == requestedStepIndex) {
                    step = &candidate;
                    break;
                }
            }
        }
        return step;
    };
    if (gt::analysis::taskUsesStaticPostProcessing(task.typeKey)) {
        frame->referenceModel = task.staticResult.referenceModel.generalizedNodes().empty()
                                    ? &task.resultModel
                                    : &task.staticResult.referenceModel;
        if (task.staticResult.steps.empty()) {
            frame->result = &task.result;
            frame->previewModel = &task.resultModel;
            frame->stepIndex = 0;
            return QString();
        }
        const auto* step = pickStep(task.staticResult.steps);
        if (step == nullptr) {
            return QStringLiteral("该静力任务没有第 %1 步结果。").arg(requestedStepIndex);
        }
        frame->result = &step->formFindingResult;
        frame->previewModel = stepPreviewModel(step->previewModel, task);
        frame->stepIndex = step->index;
        return QString();
    }
    if (task.typeKey == QStringLiteral("drivensimulation")) {
        frame->referenceModel = task.drivenResult.baseModel.generalizedNodes().empty()
                                    ? &task.resultModel
                                    : &task.drivenResult.baseModel;
        if (task.drivenResult.steps.empty()) {
            return QStringLiteral("该驱动模拟任务没有分步结果。");
        }
        const auto* step = pickStep(task.drivenResult.steps);
        if (step == nullptr) {
            return QStringLiteral("该驱动模拟任务没有第 %1 步结果。").arg(requestedStepIndex);
        }
        frame->result = &step->formFindingResult;
        frame->previewModel = stepPreviewModel(step->previewModel, task);
        frame->stepIndex = step->index;
        return QString();
    }
    return QStringLiteral("只支持静力分析和驱动模拟任务的结果标注。");
}

} // namespace

using namespace gt::mainwindow_post;

namespace {

// 判断一次运行是否合理的几个控制值，保留 4 位有效数字。analysis.run_task 每次都返回它，
// 它又留在之后每一轮的历史里，所以大小不能随模型增长：不放列表、坐标和名称。
QJsonObject compactResultSummary(const gt::analysis::FormFindingResult& result,
                                 const gt::model::GuiModel& referenceModel,
                                 const gt::model::GuiModel& previewModel) {
    struct Extreme {
        QString family;
        int id = 0;
        double value = 0.0;
    };
    Extreme tension;
    Extreme compression;
    Extreme stress;
    const auto updateForce = [&tension, &compression](const QString& family, int id, double force) {
        if (force > tension.value) {
            tension = {family, id, force};
        }
        if (force < compression.value) {
            compression = {family, id, force};
        }
    };
    const auto updateStress = [&stress](const QString& family, int id, double value) {
        if (std::isfinite(value) && std::abs(value) > std::abs(stress.value)) {
            stress = {family, id, value};
        }
    };

    const std::vector<int>& elementIds = result.tables.modelElementIds;
    for (std::size_t idx = 0; idx < result.elementForces.size(); ++idx) {
        const int elementId = idx < elementIds.size() ? elementIds[idx] : static_cast<int>(idx + 1);
        const gt::model::Element* element = previewModel.findElement(elementId);
        if (element == nullptr || !gt::model::isLineElement(*element)) {
            continue;
        }
        // 连续索每段一个内力，控制值取各段。
        std::vector<double> forces{result.elementForces[idx]};
        const auto segments = result.elementSegmentForces.find(elementId);
        if (segments != result.elementSegmentForces.end() && element->subnodeIds.size() >= 2
            && segments->second.size() == element->subnodeIds.size() - 1) {
            forces = segments->second;
        }
        for (double force : forces) {
            if (!std::isfinite(force)) {
                continue;
            }
            updateForce(QStringLiteral("line"), elementId, force);
            double value = 0.0;
            if (signedLineStressMpa(*element, force, &value)) {
                updateStress(QStringLiteral("line"), elementId, value);
            }
        }
    }

    int maxMomentBeamId = 0;
    double maxMoment = 0.0;
    for (int beamId : beamElementIdsForResultFrame(result, &previewModel)) {
        double axialForce = 0.0;
        const bool hasAxialForce =
            tryResultBeamForceById(result, &previewModel, beamId, &axialForce) && std::isfinite(axialForce);
        double startMy = 0.0;
        double endMy = 0.0;
        double startMz = 0.0;
        double endMz = 0.0;
        if (tryBeamEndMomentsById(result, beamId, &startMy, &endMy, &startMz, &endMz)) {
            const double moment = std::max({std::abs(startMy), std::abs(endMy), std::abs(startMz), std::abs(endMz)});
            if (std::isfinite(moment) && moment > maxMoment) {
                maxMoment = moment;
                maxMomentBeamId = beamId;
            }
        }
        if (!hasAxialForce) {
            continue;
        }
        updateForce(QStringLiteral("beam"), beamId, axialForce);
        double value = 0.0;
        const gt::model::BeamElement* beam = previewModel.findBeamElement(beamId);
        if (beam != nullptr && signedBeamMaxStressMpa(*beam, axialForce, startMy, endMy, startMz, endMz, &value)) {
            updateStress(QStringLiteral("beam"), beamId, value);
        }
    }

    int maxDisplacementSubnodeId = 0;
    double maxDisplacement = 0.0;
    gt::math::Vector3 maxDisplacementVector = gt::math::Vector3::Zero();
    for (const auto& entry : result.solvedSubnodeCoords) {
        const gt::model::Subnode* reference = referenceModel.findSubnode(entry.first);
        if (reference == nullptr) {
            continue;
        }
        const gt::math::Vector3 displacement = entry.second - reference->preciseLocalCoord;
        const double magnitude = displacement.norm();
        if (std::isfinite(magnitude) && magnitude > maxDisplacement) {
            maxDisplacement = magnitude;
            maxDisplacementSubnodeId = entry.first;
            maxDisplacementVector = displacement;
        }
    }

    const auto rounded = [](double value) { return QString::number(value, 'g', 4).toDouble(); };
    // 与最大分量差许多个量级的分量只是数值噪声。
    const auto roundedComponent = [&rounded, maxDisplacement](double value) {
        return std::abs(value) < 1.0e-6 * maxDisplacement ? 0.0 : rounded(value);
    };
    const auto extremeJson = [&rounded](const Extreme& extreme) {
        return QJsonObject{{QStringLiteral("family"), extreme.family},
                           {QStringLiteral("id"), extreme.id},
                           {QStringLiteral("value"), rounded(extreme.value)}};
    };
    QJsonObject summary{{QStringLiteral("units"), QStringLiteral("m, N, N·m")}};
    if (maxDisplacementSubnodeId > 0) {
        summary.insert(QStringLiteral("maxDisplacement"),
                       QJsonObject{{QStringLiteral("subnodeId"), maxDisplacementSubnodeId},
                                   {QStringLiteral("value"), rounded(maxDisplacement)},
                                   {QStringLiteral("vector"), QJsonArray{roundedComponent(maxDisplacementVector.x()),
                                                                         roundedComponent(maxDisplacementVector.y()),
                                                                         roundedComponent(maxDisplacementVector.z())}}});
    }
    if (tension.id > 0) {
        summary.insert(QStringLiteral("maxTension"), extremeJson(tension));
    }
    if (compression.id > 0) {
        summary.insert(QStringLiteral("maxCompression"), extremeJson(compression));
    }
    if (maxMomentBeamId > 0) {
        summary.insert(QStringLiteral("maxMoment"),
                       QJsonObject{{QStringLiteral("beamElementId"), maxMomentBeamId},
                                   {QStringLiteral("value"), rounded(maxMoment)}});
    }
    if (stress.id > 0) {
        summary.insert(QStringLiteral("maxStressMpa"), extremeJson(stress));
    }
    return summary;
}

} // namespace

void MainWindow::registerAiPostTools() {
    aiToolRegistry_.registerTool(
        {QStringLiteral("post.show_result"), QStringLiteral("显示指定分析任务的后处理结果。参数: taskId，以及 previewKind 或 kind/field/component/stepIndex。"), gt::ai::toolSchema(R"JSON({"required":["taskId"],"properties":{"taskId":{"type":"integer"},"previewKind":{"type":"string","description":"使用 post.query_results 返回的精确值"},"kind":{"type":"string"},"field":{"type":"string"},"component":{"type":"string"},"stepIndex":{"type":"integer"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            const int taskId = parameters.value(QStringLiteral("taskId")).toInt();
            const QString previewKind = normalizePostPreviewKind(parameters);
            if (taskId <= 0 || previewKind.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("taskId 或 previewKind 无效。"), {}};
            }
            if (findAnalysisTask(taskId) == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("未找到指定分析任务。"), {}};
            }
            currentWorkspaceTab_ = AnalysisTab;
            updateWorkspaceUi();
            refreshTaskTreeView();
            QTreeWidgetItem* item = findTaskTreePreviewItem(taskTree_,
                                                            taskId,
                                                            QStringLiteral("analysis_preview"),
                                                            previewKind);
            if (item == nullptr) {
                item = findTaskTreePreviewItem(taskTree_,
                                               taskId,
                                               QStringLiteral("analysis_result_group"),
                                               previewKind);
            }
            if (item == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("未找到指定结果项。"), {}};
            }
            taskTree_->setCurrentItem(item);
            handleTaskTreeSelectionChanged();
            refreshSceneModelBindings();
            updateViewportDisplayOptions();
            QJsonObject data;
            data.insert(QStringLiteral("taskId"), taskId);
            data.insert(QStringLiteral("previewKind"), previewKind);
            return gt::ai::ToolResult{true, QStringLiteral("结果已显示。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("post.export_image"),
         QStringLiteral("导出当前绘图区 PNG 或 JPG。默认使用当前视口大小，覆盖须给 overwrite=true。动画用 view.export。"),
         gt::ai::renderingTools::exportSchema(true)},
        [this](const QJsonObject& parameters) {
            if (QFileInfo(parameters["path"].toString().trimmed()).suffix().toLower() == "mp4")
                return gt::ai::toolError(QStringLiteral("导出动画请用 view.export。"), "invalid_export_settings", true);
            auto p = parameters;
            if (viewport_ && viewport_->size().isValid()) {
                if (!p.contains("width")) p["width"] = std::clamp(viewport_->width(), 320, 7680);
                if (!p.contains("height")) p["height"] = std::clamp(viewport_->height(), 240, 4320);
            }
            return aiToolRegistry_.execute({"view.export", p});
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("post.query_results"), QStringLiteral("Return available post-processing results and preview kinds."), gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this](const QJsonObject&) {
            QJsonArray tasks;
            for (const gt::analysis::AnalysisTask& task : analysisTaskState_.tasks) {
                QJsonObject item;
                item.insert(QStringLiteral("id"), task.id);
                item.insert(QStringLiteral("name"), task.name);
                item.insert(QStringLiteral("typeKey"), task.typeKey);
                item.insert(QStringLiteral("status"), task.runtimeStatus);
                item.insert(QStringLiteral("hasResult"), task.hasResult);
                QJsonArray previews;
                if (task.hasResult && task.typeKey == "dynamic") {
                    previews = QJsonArray{"static_animation", "static_response_curve",
                                          "dynamic_envelope_force", "dynamic_final_force"};
                    if (!task.dynamicResult.steps.empty()) previews.append("dynamic_response_curve");
                    for (const QString& axis : QStringList{"total", "x", "y", "z"}) {
                        previews.append("dynamic_envelope_displacement:" + axis);
                        previews.append("dynamic_final_displacement:" + axis);
                    }
                    item.insert("frameCount", int(task.staticResult.steps.size()));
                    item.insert("analysisType", task.dynamicOptions.analysisType);
                } else if (task.hasResult && task.typeKey == QStringLiteral("static")) {
                    previews.push_back(QStringLiteral("finalshape"));
                    previews.push_back(QStringLiteral("displacement:total"));
                    previews.push_back(QStringLiteral("displacement:x"));
                    previews.push_back(QStringLiteral("displacement:y"));
                    previews.push_back(QStringLiteral("displacement:z"));
                    previews.push_back(QStringLiteral("internalforce:axial"));
                    previews.push_back(QStringLiteral("internalforce:stress"));
                    if (!task.resultModel.beamElements().empty()) {
                        previews.push_back(QStringLiteral("internalforce:moment_y"));
                        previews.push_back(QStringLiteral("internalforce:moment_z"));
                    }
                    if (!task.staticResult.frictionSteps.empty()) {
                        previews.push_back(QStringLiteral("static_friction_table"));
                    }
                    if (task.staticResult.loadSteppingEnabled && !task.staticResult.steps.empty()) {
                        previews.push_back(QStringLiteral("static_animation"));
                        previews.push_back(QStringLiteral("static_response_curve"));
                        for (const auto& step : task.staticResult.steps) {
                            previews.push_back(QStringLiteral("static_step_displacement_%1:total").arg(step.index));
                            previews.push_back(QStringLiteral("static_step_displacement_%1:x").arg(step.index));
                            previews.push_back(QStringLiteral("static_step_displacement_%1:y").arg(step.index));
                            previews.push_back(QStringLiteral("static_step_displacement_%1:z").arg(step.index));
                            previews.push_back(QStringLiteral("static_step_force_%1:axial").arg(step.index));
                            previews.push_back(QStringLiteral("static_step_force_%1:stress").arg(step.index));
                            if (!step.formFindingResult.tables.beamElementRecords.empty()
                                || !step.formFindingResult.beamEndMoments.empty()) {
                                previews.push_back(QStringLiteral("static_step_force_%1:moment_y").arg(step.index));
                                previews.push_back(QStringLiteral("static_step_force_%1:moment_z").arg(step.index));
                            }
                        }
                    }
                    item.insert(QStringLiteral("staticStepCount"), static_cast<int>(task.staticResult.steps.size()));
                    item.insert(QStringLiteral("frictionStepCount"), static_cast<int>(task.staticResult.frictionSteps.size()));
                    item.insert(QStringLiteral("loadSteppingEnabled"), task.staticResult.loadSteppingEnabled);
                    item.insert(QStringLiteral("steppedLoadGroupIds"), toJsonArray(task.staticResult.steppedLoadGroupIds));
                } else if (task.hasResult && task.typeKey == QStringLiteral("drivensimulation")) {
                    previews.push_back(QStringLiteral("driven_animation"));
                    previews.push_back(QStringLiteral("driven_response_curve"));
                    for (const auto& step : task.drivenResult.steps) {
                        previews.push_back(QStringLiteral("driven_step_shape_%1:total").arg(step.index));
                        previews.push_back(QStringLiteral("driven_step_shape_%1:x").arg(step.index));
                        previews.push_back(QStringLiteral("driven_step_shape_%1:y").arg(step.index));
                        previews.push_back(QStringLiteral("driven_step_shape_%1:z").arg(step.index));
                        previews.push_back(QStringLiteral("driven_step_force_%1:axial").arg(step.index));
                        previews.push_back(QStringLiteral("driven_step_force_%1:stress").arg(step.index));
                        if (!step.formFindingResult.tables.beamElementRecords.empty()
                            || !step.formFindingResult.beamEndMoments.empty()) {
                            previews.push_back(QStringLiteral("driven_step_force_%1:moment_y").arg(step.index));
                            previews.push_back(QStringLiteral("driven_step_force_%1:moment_z").arg(step.index));
                        }
                    }
                    item.insert(QStringLiteral("drivenStepCount"), static_cast<int>(task.drivenResult.steps.size()));
                    item.insert(QStringLiteral("completedStepCount"), task.drivenResult.completedStepCount);
                }
                item.insert(QStringLiteral("previews"), previews);
                tasks.push_back(item);
            }
            QJsonObject data;
            data.insert(QStringLiteral("tasks"), tasks);
            return gt::ai::ToolResult{true, QStringLiteral("Post results returned."), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("post.read_modal_results"), QStringLiteral("Read modal analysis frequencies and mode summaries. Fixed schema: {taskId, modeCount}."), gt::ai::toolSchema(R"JSON({"required":["taskId"],"properties":{"taskId":{"type":"integer"},"modeCount":{"type":"integer"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            const int taskId = parameters.value(QStringLiteral("taskId")).toInt();
            const gt::analysis::AnalysisTask* task = findAnalysisTask(taskId);
            if (task == nullptr || task->typeKey != QStringLiteral("modal")) {
                return gt::ai::ToolResult{false, QStringLiteral("未找到模态分析任务。"), {}};
            }
            if (!task->hasResult) {
                return gt::ai::ToolResult{false, QStringLiteral("模态分析任务没有结果。"), {}};
            }
            const int requested = parameters.value(QStringLiteral("modeCount")).toInt(task->modalResult.modeCount);
            const int count = std::max(0, std::min(requested, task->modalResult.modeCount));
            QJsonArray modes;
            for (int idx = 0; idx < count; ++idx) {
                QJsonObject mode;
                mode.insert(QStringLiteral("modeIndex"), idx + 1);
                mode.insert(QStringLiteral("omegaSquared"), task->modalResult.omegaSquared(idx));
                mode.insert(QStringLiteral("omegaRadPerSec"), task->modalResult.omegaRadPerSec(idx));
                mode.insert(QStringLiteral("frequencyHz"), task->modalResult.frequencyHz(idx));
                mode.insert(QStringLiteral("periodSec"), task->modalResult.periodSec(idx));
                mode.insert(QStringLiteral("residualNorm"), task->modalResult.modalResidualNorms(idx));
                modes.push_back(mode);
            }
            QJsonArray warnings;
            for (const QString& warning : task->modalResult.warnings) {
                warnings.push_back(warning);
            }
            QJsonObject data;
            data.insert(QStringLiteral("taskId"), task->id);
            data.insert(QStringLiteral("name"), task->name);
            data.insert(QStringLiteral("massModel"), task->modalResult.massModelUsed);
            data.insert(QStringLiteral("eigenSolver"), task->modalResult.eigenSolverUsed);
            data.insert(QStringLiteral("modeCount"), task->modalResult.modeCount);
            data.insert(QStringLiteral("modes"), modes);
            data.insert(QStringLiteral("warnings"), warnings);
            return gt::ai::ToolResult{true, QStringLiteral("已返回模态分析结果。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("post.summarize_result"), QStringLiteral("Summarize one analysis task result and return top ids for highlighting. Fixed schema: {taskId, optional stepIndex, topN, includeMaxDisplacement, includeMaxLineForce, includeMaxBeamForce, includeMaxBeamMoment, compact}."), gt::ai::toolSchema(R"JSON({"required":["taskId"],"properties":{"taskId":{"type":"integer"},"stepIndex":{"type":"integer"},"topN":{"type":"integer"},"includeMaxDisplacement":{"type":"boolean"},"includeMaxLineForce":{"type":"boolean"},"includeMaxBeamForce":{"type":"boolean"},"includeMaxBeamMoment":{"type":"boolean"},"compact":{"type":"boolean","description":"true 时只返回控制值（最大位移、最大拉力、最大压力、最大弯矩、最大应力），与 analysis.run_task 的 resultSummary 相同"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            const int taskId = parameters.value(QStringLiteral("taskId")).toInt();
            const gt::analysis::AnalysisTask* task = findAnalysisTask(taskId);
            if (taskId <= 0 || task == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("Analysis task not found."), {}};
            }
            if (!task->hasResult) {
                return gt::ai::ToolResult{false, QStringLiteral("Analysis task has no result."), {}};
            }

            const int topN = std::clamp(parameters.value(QStringLiteral("topN")).toInt(5), 1, 50);
            const bool includeMaxDisplacement = parameters.value(QStringLiteral("includeMaxDisplacement")).toBool(true);
            const bool includeMaxLineForce = parameters.value(QStringLiteral("includeMaxLineForce")).toBool(true);
            const bool includeMaxBeamForce = parameters.value(QStringLiteral("includeMaxBeamForce")).toBool(true);
            const bool includeMaxBeamMoment = parameters.value(QStringLiteral("includeMaxBeamMoment")).toBool(true);
            const int requestedStepIndex = parameters.value(QStringLiteral("stepIndex")).toInt(0);

            const gt::analysis::FormFindingResult* result = nullptr;
            const gt::model::GuiModel* referenceModel = nullptr;
            const gt::model::GuiModel* previewModel = nullptr;
            int selectedStepIndex = 0;
            QJsonObject stepInfo;
            if (gt::analysis::taskUsesStaticPostProcessing(task->typeKey)) {
                referenceModel = task->staticResult.referenceModel.generalizedNodes().empty()
                                     ? &task->resultModel
                                     : &task->staticResult.referenceModel;
                if (!task->staticResult.steps.empty()) {
                    const auto* selectedStep = &task->staticResult.steps.back();
                    if (requestedStepIndex > 0) {
                        for (const auto& step : task->staticResult.steps) {
                            if (step.index == requestedStepIndex) {
                                selectedStep = &step;
                                break;
                            }
                        }
                    }
                    result = &selectedStep->formFindingResult;
                    previewModel = stepPreviewModel(selectedStep->previewModel, *task);
                    selectedStepIndex = selectedStep->index;
                    if (requestedStepIndex > 0 && selectedStepIndex != requestedStepIndex)
                        return gt::ai::toolError(QStringLiteral("指定结果帧不存在。"), "invalid_frame", true);
                    stepInfo.insert(task->typeKey == "dynamic" ? "timeS" : "loadFactor", selectedStep->loadFactor);
                    stepInfo.insert(QStringLiteral("success"), selectedStep->success);
                    stepInfo.insert(QStringLiteral("residualNorm"), selectedStep->residualNorm);
                    stepInfo.insert(QStringLiteral("message"), selectedStep->message);
                } else {
                    result = &task->result;
                    previewModel = &task->resultModel;
                    selectedStepIndex = 0;
                    stepInfo.insert(QStringLiteral("residualNorm"), residualNormOf(task->result));
                    stepInfo.insert(QStringLiteral("message"), task->runtimeMessage);
                }
            } else if (task->typeKey == QStringLiteral("drivensimulation")) {
                referenceModel = task->drivenResult.baseModel.generalizedNodes().empty()
                                     ? &task->resultModel
                                     : &task->drivenResult.baseModel;
                if (task->drivenResult.steps.empty()) {
                    return gt::ai::ToolResult{false, QStringLiteral("Driven task has no step result."), {}};
                }
                const auto* selectedStep = &task->drivenResult.steps.back();
                if (requestedStepIndex > 0) {
                    for (const auto& step : task->drivenResult.steps) {
                        if (step.index == requestedStepIndex) {
                            selectedStep = &step;
                            break;
                        }
                    }
                }
                result = &selectedStep->formFindingResult;
                previewModel = stepPreviewModel(selectedStep->previewModel, *task);
                selectedStepIndex = selectedStep->index;
                stepInfo.insert(QStringLiteral("targetLength"), selectedStep->targetLength);
                stepInfo.insert(QStringLiteral("targetDelta"), selectedStep->targetDelta);
                if(selectedStep->time>=0.) {
                    stepInfo.insert("time",selectedStep->time);
                    stepInfo.insert("kineticEnergy",selectedStep->kineticEnergy);
                }
                stepInfo.insert(QStringLiteral("success"), selectedStep->success);
                stepInfo.insert(QStringLiteral("residualNorm"), selectedStep->residualNorm);
                stepInfo.insert(QStringLiteral("message"), selectedStep->message);
            } else {
                return gt::ai::ToolResult{false, QStringLiteral("Unsupported analysis task type."), {}};
            }
            if (result == nullptr || referenceModel == nullptr || previewModel == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("Result frame is unavailable."), {}};
            }
            QJsonObject controlValues = compactResultSummary(*result, *referenceModel, *previewModel);
            if (task->typeKey == "dynamic") {
                controlValues.insert("timeS", stepInfo.value("timeS"));
                controlValues.insert("frame", selectedStepIndex);
                controlValues.insert("status", task->runtimeStatus);
            }
            if (parameters.value(QStringLiteral("compact")).toBool(false)) {
                return gt::ai::ToolResult{true, QStringLiteral("Result control values returned."), controlValues};
            }

            auto vector3PreciseToJson = [](const gt::math::Vector3& value) {
                QJsonArray array;
                array.push_back(value.x());
                array.push_back(value.y());
                array.push_back(value.z());
                return array;
            };
            auto valueDescending = [](const QJsonObject& a, const QJsonObject& b) {
                return a.value(QStringLiteral("absValue")).toDouble() > b.value(QStringLiteral("absValue")).toDouble();
            };
            auto topObjectsToArray = [topN, valueDescending](std::vector<QJsonObject>& items) {
                std::sort(items.begin(), items.end(), valueDescending);
                QJsonArray array;
                const int count = std::min(topN, static_cast<int>(items.size()));
                for (int idx = 0; idx < count; ++idx) {
                    array.push_back(items[static_cast<std::size_t>(idx)]);
                }
                return array;
            };

            QVector<int> highlightSubnodeIds;
            QVector<int> highlightLineElementIds;
            QVector<int> highlightBeamElementIds;
            QJsonObject summary;
            summary.insert(QStringLiteral("taskId"), task->id);
            summary.insert(QStringLiteral("taskName"), task->name);
            summary.insert(QStringLiteral("typeKey"), task->typeKey);
            summary.insert(QStringLiteral("status"), task->runtimeStatus);
            summary.insert(QStringLiteral("selectedStepIndex"), selectedStepIndex);
            summary.insert(QStringLiteral("step"), stepInfo);
            summary.insert(QStringLiteral("topN"), topN);

            if (includeMaxDisplacement) {
                std::vector<QJsonObject> nodeItems;
                for (const auto& entry : result->solvedSubnodeCoords) {
                    const gt::model::Subnode* refSubnode = referenceModel->findSubnode(entry.first);
                    if (refSubnode == nullptr) {
                        continue;
                    }
                    const gt::math::Vector3 displacement = entry.second - refSubnode->preciseLocalCoord;
                    const double magnitude = displacement.norm();
                    if (!std::isfinite(magnitude)) {
                        continue;
                    }
                    QJsonObject item;
                    item.insert(QStringLiteral("subnodeId"), entry.first);
                    item.insert(QStringLiteral("absValue"), magnitude);
                    item.insert(QStringLiteral("displacementMagnitude"), magnitude);
                    item.insert(QStringLiteral("displacement"), vector3PreciseToJson(displacement));
                    item.insert(QStringLiteral("coord"), vector3PreciseToJson(entry.second));
                    nodeItems.push_back(item);
                }
                const QJsonArray nodes = topObjectsToArray(nodeItems);
                for (const QJsonValue& value : nodes) {
                    appendUniqueInt(highlightSubnodeIds, value.toObject().value(QStringLiteral("subnodeId")).toInt());
                }
                summary.insert(QStringLiteral("topDisplacementNodes"), nodes);
                if (!nodes.isEmpty()) {
                    summary.insert(QStringLiteral("maxDisplacement"), nodes.first().toObject());
                }
            }

            if (includeMaxLineForce) {
                std::vector<QJsonObject> lineItems;
                const std::vector<int>& ids = result->tables.modelElementIds;
                for (std::size_t idx = 0; idx < result->elementForces.size(); ++idx) {
                    const int elementId = idx < ids.size() ? ids[idx] : static_cast<int>(idx + 1);
                    const double force = result->elementForces[idx];
                    if (!std::isfinite(force)) {
                        continue;
                    }
                    QJsonObject item;
                    item.insert(QStringLiteral("lineElementId"), elementId);
                    item.insert(QStringLiteral("axialForce"), force);
                    item.insert(QStringLiteral("absValue"), std::abs(force));
                    if (const gt::model::Element* element = previewModel->findElement(elementId)) {
                        item.insert(QStringLiteral("name"), element->name);
                    }
                    lineItems.push_back(item);
                }
                const QJsonArray lines = topObjectsToArray(lineItems);
                for (const QJsonValue& value : lines) {
                    appendUniqueInt(highlightLineElementIds, value.toObject().value(QStringLiteral("lineElementId")).toInt());
                }
                summary.insert(QStringLiteral("topLineForces"), lines);
                if (!lines.isEmpty()) {
                    summary.insert(QStringLiteral("maxAbsLineForce"), lines.first().toObject());
                }
            }

            if (includeMaxBeamForce) {
                std::vector<QJsonObject> beamItems;
                const QVector<int> beamIds = beamElementIdsForResultFrame(*result, previewModel);
                for (std::size_t idx = 0;
                     idx < beamIds.size() && idx < result->beamElementForces.size();
                     ++idx) {
                    const int beamId = beamIds[static_cast<int>(idx)];
                    const double force = result->beamElementForces[idx];
                    if (!std::isfinite(force)) {
                        continue;
                    }
                    QJsonObject item;
                    item.insert(QStringLiteral("beamElementId"), beamId);
                    item.insert(QStringLiteral("axialForce"), force);
                    item.insert(QStringLiteral("absValue"), std::abs(force));
                    if (const gt::model::BeamElement* beam = previewModel->findBeamElement(beamId)) {
                        item.insert(QStringLiteral("name"), beam->name);
                    }
                    beamItems.push_back(item);
                }
                const QJsonArray beams = topObjectsToArray(beamItems);
                for (const QJsonValue& value : beams) {
                    appendUniqueInt(highlightBeamElementIds, value.toObject().value(QStringLiteral("beamElementId")).toInt());
                }
                summary.insert(QStringLiteral("topBeamAxialForces"), beams);
                if (!beams.isEmpty()) {
                    summary.insert(QStringLiteral("maxAbsBeamAxialForce"), beams.first().toObject());
                }
            }

            if (includeMaxBeamMoment) {
                std::vector<QJsonObject> momentItems;
                for (const auto& record : result->tables.beamElementRecords) {
                    double startMy = 0.0;
                    double endMy = 0.0;
                    double startMz = 0.0;
                    double endMz = 0.0;
                    if (!tryBeamEndMomentsById(*result, record.id, &startMy, &endMy, &startMz, &endMz)) {
                        continue;
                    }
                    const double maxMoment = std::max({std::abs(startMy), std::abs(endMy), std::abs(startMz), std::abs(endMz)});
                    if (!std::isfinite(maxMoment)) {
                        continue;
                    }
                    QJsonObject item;
                    item.insert(QStringLiteral("beamElementId"), record.id);
                    item.insert(QStringLiteral("startMy"), startMy);
                    item.insert(QStringLiteral("endMy"), endMy);
                    item.insert(QStringLiteral("startMz"), startMz);
                    item.insert(QStringLiteral("endMz"), endMz);
                    item.insert(QStringLiteral("absValue"), maxMoment);
                    if (const gt::model::BeamElement* beam = previewModel->findBeamElement(record.id)) {
                        item.insert(QStringLiteral("name"), beam->name);
                    }
                    momentItems.push_back(item);
                }
                const QJsonArray moments = topObjectsToArray(momentItems);
                for (const QJsonValue& value : moments) {
                    appendUniqueInt(highlightBeamElementIds, value.toObject().value(QStringLiteral("beamElementId")).toInt());
                }
                summary.insert(QStringLiteral("topBeamMoments"), moments);
                if (!moments.isEmpty()) {
                    summary.insert(QStringLiteral("maxAbsBeamMoment"), moments.first().toObject());
                }
            }

            if (controlValues.contains(QStringLiteral("maxStressMpa"))) {
                summary.insert(QStringLiteral("maxStressMpa"), controlValues.value(QStringLiteral("maxStressMpa")));
            }

            QJsonObject highlightCandidates;
            highlightCandidates.insert(QStringLiteral("subnodeIds"), toJsonArray(highlightSubnodeIds));
            highlightCandidates.insert(QStringLiteral("lineElementIds"), toJsonArray(highlightLineElementIds));
            highlightCandidates.insert(QStringLiteral("beamElementIds"), toJsonArray(highlightBeamElementIds));
            summary.insert(QStringLiteral("highlightCandidates"), highlightCandidates);
            return gt::ai::ToolResult{true, QStringLiteral("Result summary returned."), summary};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("post.annotate_result"),
         QStringLiteral("由程序直接读取分析结果并在绘图区标注数值（紧凑签条、互相避让、按数值着色），AI 不需要先读数再转抄。"
                        "quantity: displacement(子节点位移, component=total|x|y|z, 默认 mm)、lineForce(线单元轴力, 拉为正, 默认 kN)、"
                        "beamAxialForce(梁轴力, kN)、beamMoment(梁端最大弯矩, kN·m)。"
                        "mode: top(默认, 按 sign 取前 topN 个, 默认 10)、ids(只标 ids 给出的对象)、threshold(按 unit 的阈值筛选)、all(全部, 最多 200)。"
                        "sign: abs(默认, 按绝对值)、max(最大正值, 如最大拉力)、min(最负值, 如最大压力)。"
                        "默认 colorByValue=true、highlight=true、clearExisting=true（替换旧标注）。stepIndex 省略取最后一步。"
                        "返回被标对象及数值，回复里直接引用这些数值。标注锚在当前显示的模型上，要在变形图上看先 post.show_result。"),
         gt::ai::toolSchema(R"JSON({"required":["taskId","quantity"],"properties":{"taskId":{"type":"integer"},"stepIndex":{"type":"integer"},"quantity":{"type":"string","enum":["displacement","lineForce","beamAxialForce","beamMoment"]},"component":{"type":"string","enum":["total","x","y","z"]},"mode":{"type":"string","enum":["top","ids","threshold","all"]},"topN":{"type":"integer","description":"1~200，默认 10"},"ids":{"type":"array","items":{"type":"integer"}},"threshold":{"type":"number","description":"按 unit 的数值"},"sign":{"type":"string","enum":["abs","max","min"]},"unit":{"type":"string","description":"位移 mm|cm|m，力 kN|N|MN，弯矩 kN·m|N·m"},"decimals":{"type":"integer","description":"0~6，默认 2"},"prefix":{"type":"string"},"colorByValue":{"type":"boolean"},"color":{"type":"string","enum":["red","orange","yellow","green","blue","cyan","purple","gray"]},"highlight":{"type":"boolean"},"clearExisting":{"type":"boolean"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            const gt::model::GuiModel* sceneModel = activeSceneModel();
            if (sceneModel == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("当前没有激活的场景模型。"), {}};
            }
            const int taskId = parameters.value(QStringLiteral("taskId")).toInt();
            const gt::analysis::AnalysisTask* task = findAnalysisTask(taskId);
            if (taskId <= 0 || task == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("找不到分析任务 %1；先用 analysis.query_tasks 查任务号。").arg(taskId), {}};
            }
            if (!task->hasResult) {
                return gt::ai::ToolResult{false, QStringLiteral("分析任务 %1 还没有结果。").arg(taskId), {}};
            }
            ResultFrameRef frame;
            const QString frameError = resolveResultFrame(*task, parameters.value(QStringLiteral("stepIndex")).toInt(0), &frame);
            if (!frameError.isEmpty()) {
                return gt::ai::ToolResult{false, frameError, {}};
            }
            if (frame.result == nullptr || frame.referenceModel == nullptr || frame.previewModel == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("结果帧不可用。"), {}};
            }
            const gt::analysis::FormFindingResult& result = *frame.result;

            const QString quantity = parameters.value(QStringLiteral("quantity")).toString().trimmed();
            const QString component = parameters.value(QStringLiteral("component")).toString(QStringLiteral("total")).trimmed().toLower();
            struct Entry {
                int id = 0;
                double value = 0.0;
            };
            std::vector<Entry> entries;
            QString kind;
            QString label;
            QString unit = parameters.value(QStringLiteral("unit")).toString().trimmed();
            double scale = 1.0;
            const auto unitScale = [&unit](const std::vector<std::pair<QString, double>>& table) {
                QString normalized = unit;
                normalized.replace(QStringLiteral("*"), QStringLiteral("·"));
                normalized.replace(QStringLiteral("."), QStringLiteral("·"));
                for (const auto& item : table) {
                    if (normalized.compare(item.first, Qt::CaseInsensitive) == 0
                        || QString(normalized).remove(QStringLiteral("·")).compare(QString(item.first).remove(QStringLiteral("·")), Qt::CaseInsensitive) == 0) {
                        unit = item.first;
                        return item.second;
                    }
                }
                return -1.0;
            };
            if (quantity == QStringLiteral("displacement")) {
                if (component != QStringLiteral("total") && component != QStringLiteral("x")
                    && component != QStringLiteral("y") && component != QStringLiteral("z")) {
                    return gt::ai::ToolResult{false, QStringLiteral("component 只允许 total, x, y, z。"), {}};
                }
                kind = QStringLiteral("subnode");
                label = component == QStringLiteral("total") ? QStringLiteral("位移") : QStringLiteral("位移 %1").arg(component.toUpper());
                if (unit.isEmpty()) unit = QStringLiteral("mm");
                scale = unitScale({{QStringLiteral("mm"), 1.0e3}, {QStringLiteral("cm"), 1.0e2}, {QStringLiteral("m"), 1.0}});
                for (const auto& solved : result.solvedSubnodeCoords) {
                    const gt::model::Subnode* reference = frame.referenceModel->findSubnode(solved.first);
                    if (reference == nullptr) {
                        continue;
                    }
                    const gt::math::Vector3 displacement = solved.second - reference->preciseLocalCoord;
                    const double value = component == QStringLiteral("x")   ? displacement.x()
                                         : component == QStringLiteral("y") ? displacement.y()
                                         : component == QStringLiteral("z") ? displacement.z()
                                                                            : displacement.norm();
                    if (std::isfinite(value)) {
                        entries.push_back({solved.first, value});
                    }
                }
            } else if (quantity == QStringLiteral("lineForce")) {
                kind = QStringLiteral("lineElement");
                label = QStringLiteral("轴力");
                if (unit.isEmpty()) unit = QStringLiteral("kN");
                scale = unitScale({{QStringLiteral("kN"), 1.0e-3}, {QStringLiteral("N"), 1.0}, {QStringLiteral("MN"), 1.0e-6}});
                const std::vector<int>& ids = result.tables.modelElementIds;
                for (std::size_t index = 0; index < result.elementForces.size(); ++index) {
                    const double force = result.elementForces[index];
                    if (std::isfinite(force)) {
                        entries.push_back({index < ids.size() ? ids[index] : static_cast<int>(index + 1), force});
                    }
                }
            } else if (quantity == QStringLiteral("beamAxialForce")) {
                kind = QStringLiteral("beamElement");
                label = QStringLiteral("梁轴力");
                if (unit.isEmpty()) unit = QStringLiteral("kN");
                scale = unitScale({{QStringLiteral("kN"), 1.0e-3}, {QStringLiteral("N"), 1.0}, {QStringLiteral("MN"), 1.0e-6}});
                const QVector<int> beamIds = beamElementIdsForResultFrame(result, frame.previewModel);
                for (std::size_t index = 0; index < static_cast<std::size_t>(beamIds.size()) && index < result.beamElementForces.size(); ++index) {
                    const double force = result.beamElementForces[index];
                    if (std::isfinite(force)) {
                        entries.push_back({beamIds[static_cast<int>(index)], force});
                    }
                }
            } else if (quantity == QStringLiteral("beamMoment")) {
                kind = QStringLiteral("beamElement");
                label = QStringLiteral("梁端弯矩");
                if (unit.isEmpty()) unit = QStringLiteral("kN·m");
                scale = unitScale({{QStringLiteral("kN·m"), 1.0e-3}, {QStringLiteral("N·m"), 1.0}});
                for (const auto& record : result.tables.beamElementRecords) {
                    double moments[4] = {0.0, 0.0, 0.0, 0.0};
                    if (!tryBeamEndMomentsById(result, record.id, &moments[0], &moments[1], &moments[2], &moments[3])) {
                        continue;
                    }
                    double extreme = 0.0;
                    for (double moment : moments) {
                        if (std::abs(moment) > std::abs(extreme)) {
                            extreme = moment;
                        }
                    }
                    if (std::isfinite(extreme)) {
                        entries.push_back({record.id, extreme});
                    }
                }
            } else {
                return gt::ai::ToolResult{false,
                                          QStringLiteral("quantity 无效，只允许 displacement, lineForce, beamAxialForce, beamMoment。"),
                                          {}};
            }
            if (scale < 0.0) {
                return gt::ai::ToolResult{false, QStringLiteral("unit「%1」不适用于 %2。").arg(unit, quantity), {}};
            }
            for (Entry& entry : entries) {
                entry.value *= scale;
            }

            const QString sign = parameters.value(QStringLiteral("sign")).toString(QStringLiteral("abs")).trimmed().toLower();
            if (sign != QStringLiteral("abs") && sign != QStringLiteral("max") && sign != QStringLiteral("min")) {
                return gt::ai::ToolResult{false, QStringLiteral("sign 只允许 abs, max, min。"), {}};
            }
            const auto key = [&sign](double value) {
                return sign == QStringLiteral("max") ? value : sign == QStringLiteral("min") ? -value : std::abs(value);
            };
            if (sign != QStringLiteral("abs")) {
                entries.erase(std::remove_if(entries.begin(), entries.end(), [&sign](const Entry& entry) {
                                  return sign == QStringLiteral("max") ? !(entry.value > 0.0) : !(entry.value < 0.0);
                              }),
                              entries.end());
            }
            std::stable_sort(entries.begin(), entries.end(), [&key](const Entry& a, const Entry& b) {
                return key(a.value) > key(b.value);
            });

            const QString mode = parameters.value(QStringLiteral("mode")).toString(QStringLiteral("top")).trimmed().toLower();
            constexpr int kMaxResultAnnotations = 200;
            QJsonArray missingIds;
            bool truncated = false;
            if (mode == QStringLiteral("top")) {
                const int topN = std::clamp(parameters.value(QStringLiteral("topN")).toInt(10), 1, kMaxResultAnnotations);
                if (static_cast<int>(entries.size()) > topN) {
                    entries.resize(static_cast<std::size_t>(topN));
                }
            } else if (mode == QStringLiteral("ids")) {
                const std::vector<int> ids = toIntVector(parameters.value(QStringLiteral("ids")).toArray());
                if (ids.empty()) {
                    return gt::ai::ToolResult{false, QStringLiteral("mode=ids 需要非空 ids。"), {}};
                }
                std::vector<Entry> picked;
                for (int id : ids) {
                    const auto found = std::find_if(entries.begin(), entries.end(), [id](const Entry& entry) { return entry.id == id; });
                    if (found == entries.end()) {
                        missingIds.push_back(id);
                    } else {
                        picked.push_back(*found);
                    }
                }
                entries = picked;
            } else if (mode == QStringLiteral("threshold")) {
                if (!parameters.contains(QStringLiteral("threshold"))) {
                    return gt::ai::ToolResult{false, QStringLiteral("mode=threshold 需要 threshold（按 unit 的数值）。"), {}};
                }
                const double threshold = parameters.value(QStringLiteral("threshold")).toDouble();
                entries.erase(std::remove_if(entries.begin(), entries.end(),
                                             [&key, threshold](const Entry& entry) { return key(entry.value) < threshold; }),
                              entries.end());
            } else if (mode != QStringLiteral("all")) {
                return gt::ai::ToolResult{false, QStringLiteral("mode 只允许 top, ids, threshold, all。"), {}};
            }
            if (static_cast<int>(entries.size()) > kMaxResultAnnotations) {
                entries.resize(kMaxResultAnnotations);
                truncated = true;
            }

            bool colorOk = false;
            const QColor flatColor = gt::ai::highlightColor(parameters.value(QStringLiteral("color")).toString(QStringLiteral("blue")), &colorOk);
            if (!colorOk) {
                return gt::ai::ToolResult{false, QStringLiteral("标注颜色无效。"), {{QStringLiteral("allowedColors"), gt::ai::highlightColorNamesJson()}}};
            }
            const bool colorByValue = parameters.value(QStringLiteral("colorByValue")).toBool(true);
            const int decimals = std::clamp(parameters.value(QStringLiteral("decimals")).toInt(2), 0, 6);
            const QString prefix = parameters.value(QStringLiteral("prefix")).toString();
            double maxAbs = 0.0;
            bool hasNegative = false;
            bool hasPositive = false;
            for (const Entry& entry : entries) {
                maxAbs = std::max(maxAbs, std::abs(entry.value));
                hasNegative = hasNegative || entry.value < 0.0;
                hasPositive = hasPositive || entry.value > 0.0;
            }

            QVector<SceneViewportWidget::AiAnnotation> annotations;
            QVector<int> ownerIds;
            QVector<int> subnodeIds;
            QVector<int> lineElementIds;
            QVector<int> beamElementIds;
            QJsonArray items;
            int notInView = 0;
            const double rounding = std::pow(10.0, decimals);
            for (const Entry& entry : entries) {
                bool exists = false;
                if (kind == QStringLiteral("subnode")) {
                    exists = sceneModel->findSubnode(entry.id) != nullptr;
                    if (exists) {
                        appendUniqueInt(subnodeIds, entry.id);
                        appendUniqueInt(ownerIds, sceneModel->ownerNodeIdForSubnode(entry.id));
                    }
                } else if (kind == QStringLiteral("lineElement")) {
                    exists = sceneModel->findElement(entry.id) != nullptr;
                    if (exists) appendUniqueInt(lineElementIds, entry.id);
                } else {
                    exists = sceneModel->findBeamElement(entry.id) != nullptr;
                    if (exists) appendUniqueInt(beamElementIds, entry.id);
                }
                if (!exists) {
                    ++notInView;
                    continue;
                }
                SceneViewportWidget::AiAnnotation annotation;
                annotation.targetKind = kind.toLower();
                annotation.targetId = entry.id;
                annotation.compact = true;
                annotation.color = colorByValue ? gt::ai::valueRampColor(entry.value, maxAbs, hasNegative && hasPositive) : flatColor;
                annotation.text = prefix + QString::number(entry.value, 'f', decimals) + QStringLiteral(" ") + unit;
                annotations.push_back(annotation);
                if (items.size() < 50) {
                    items.push_back(QJsonObject{{QStringLiteral("kind"), kind},
                                                {QStringLiteral("id"), entry.id},
                                                {QStringLiteral("value"), std::round(entry.value * rounding) / rounding}});
                }
            }
            if (annotations.isEmpty()) {
                QJsonObject data;
                data.insert(QStringLiteral("candidates"), static_cast<int>(entries.size()));
                data.insert(QStringLiteral("notInDisplayedModel"), notInView);
                if (!missingIds.isEmpty()) {
                    data.insert(QStringLiteral("missingIds"), missingIds);
                }
                return gt::ai::ToolResult{false, QStringLiteral("没有满足条件且在当前显示模型中的结果对象。"), data};
            }
            if (parameters.value(QStringLiteral("clearExisting")).toBool(true)) {
                viewport_->setAiAnnotations(annotations);
            } else {
                viewport_->addAiAnnotations(annotations);
            }
            if (parameters.value(QStringLiteral("highlight")).toBool(true)) {
                viewport_->setDisplaySelection(ownerIds, lineElementIds, subnodeIds, {}, {}, beamElementIds);
            }
            viewport_->update();

            const SceneViewportWidget::AiAnnotationLayoutStats stats = viewport_->describeView().annotations;
            QJsonObject data;
            data.insert(QStringLiteral("taskId"), task->id);
            data.insert(QStringLiteral("taskName"), task->name);
            data.insert(QStringLiteral("stepIndex"), frame.stepIndex);
            data.insert(QStringLiteral("quantity"), quantity);
            data.insert(QStringLiteral("label"), label);
            data.insert(QStringLiteral("unit"), unit);
            data.insert(QStringLiteral("count"), annotations.size());
            data.insert(QStringLiteral("items"), items);
            data.insert(QStringLiteral("maxAbs"), std::round(maxAbs * rounding) / rounding);
            data.insert(QStringLiteral("truncated"), truncated);
            data.insert(QStringLiteral("layout"),
                        QJsonObject{{QStringLiteral("total"), stats.total},
                                    {QStringLiteral("shown"), stats.placed},
                                    {QStringLiteral("hiddenCrowded"), stats.hiddenCrowded},
                                    {QStringLiteral("offscreen"), stats.offscreen}});
            if (notInView > 0) {
                data.insert(QStringLiteral("notInDisplayedModel"), notInView);
            }
            if (!missingIds.isEmpty()) {
                data.insert(QStringLiteral("missingIds"), missingIds);
            }
            QString message = QStringLiteral("已标注 %1 个对象的%2（%3）。").arg(annotations.size()).arg(label, unit);
            if (stats.hiddenCrowded > 0 || stats.offscreen > 0) {
                message += QStringLiteral("当前视图中拥挤只留圆点 %1 个、在视野外 %2 个。").arg(stats.hiddenCrowded).arg(stats.offscreen);
            }
            return gt::ai::ToolResult{true, message, data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("post.read_result_steps"), QStringLiteral("Read steps. For load vs displacement use forceDisplacement=catalog then forceDisplacement=curve with selection, offset, maxItems. For springs use springId and springMeasure on X, forceKey from catalog on Y. Otherwise: {taskId, optional stepIndices, subnodeIds, lineElementIds, beamElementIds, includeNodes, includeLineForces, includeBeamForces, includeBeamMoments, includeElementStress, maxItems}. Use after post.query_results."), gt::ai::toolSchema(R"JSON({"required":["taskId"],"properties":{"forceDisplacement":{"type":"string","enum":["catalog","curve"]},"offset":{"type":"integer"},"selection":{"type":"object","properties":{"springId":{"type":"integer"},"springMeasure":{"type":"string","enum":["extension","length","compression"]},"nodeId":{"type":"integer"},"referenceId":{"type":"integer"},"component":{"type":"string","enum":["x","y","z","norm"]},"forceKey":{"type":"string"},"forceKeys":{"type":"array","items":{"type":"string"},"description":"Instead of forceKey, sum distinct individual sources of one kind with the same units and components before taking a component or norm."},"forceComponent":{"type":"string"},"xSign":{"type":"integer"},"ySign":{"type":"integer"}}},"taskId":{"type":"integer"},"stepIndices":{"type":"array","items":{"type":"integer"}},"subnodeIds":{"type":"array","items":{"type":"integer"}},"lineElementIds":{"type":"array","items":{"type":"integer"}},"beamElementIds":{"type":"array","items":{"type":"integer"}},"includeNodes":{"type":"boolean"},"includeLineForces":{"type":"boolean"},"includeBeamForces":{"type":"boolean"},"includeBeamMoments":{"type":"boolean"},"includeElementStress":{"type":"boolean"},"maxItems":{"type":"integer","description":"最大 5000"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            const int taskId = parameters.value(QStringLiteral("taskId")).toInt();
            const gt::analysis::AnalysisTask* task = findAnalysisTask(taskId);
            if (taskId <= 0 || task == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("Analysis task not found."), {}};
            }
            if (!task->hasResult) {
                return gt::ai::ToolResult{false, QStringLiteral("Analysis task has no result."), {}};
            }
            if(parameters.contains("forceDisplacement")) {
                try {
                    const auto* base=analysisBaselineModel();
                    if(!base) return gt::ai::toolError("当前工程缺少分析基准构形。","missing_model",false);
                    const auto action=parameters["forceDisplacement"].toString();
                    if(action!="curve" && action!="catalog")
                        return gt::ai::toolError("需要 catalog 或 curve。","invalid_arguments",true);
                    if(parameters.contains("selection") && !parameters["selection"].isObject())
                        return gt::ai::toolError("selection 需要对象。","invalid_arguments",true);
                    const int offset=parameters.value("offset").toInt(0);
                    const int limit=std::clamp(parameters.value("maxItems").toInt(60),1,500);
                    if(offset<0) return gt::ai::toolError("offset 不得为负。","invalid_arguments",true);
                    QJsonObject data=action=="catalog" ? gt::analysis::fd::catalog(*task,*base) :
                        gt::analysis::fd::curve(*task,*base,parameters.value("selection").toObject());
                    bool more=false;
                    for(const auto key:{"nodes","forces","springs","rows"}) if(data.contains(key)) {
                        auto entries=data[key].toArray();
                        QJsonArray page;
                        for(int i=offset;i<entries.size() && page.size()<limit;++i) page.append(entries.at(i));
                        data[QString(key)+"Count"]=entries.size();data[key]=page;
                        more=more || (offset<entries.size() && page.size()<entries.size()-offset);
                    }
                    if(more) data["nextOffset"]=offset+limit;
                    data["taskId"]=taskId;
                    return gt::ai::ToolResult{true,action=="catalog" ? QString("位移与力源清单") :
                                              QString("荷载–位移曲线，依求解帧排序"),data};
                } catch(const std::exception& e) {
                    return gt::ai::toolError(QString::fromUtf8(e.what()),"force_displacement",true);
                }
            }
            if (parameters.contains(QStringLiteral("nodeIds"))) {
                QJsonObject data;
                data.insert(QStringLiteral("expectedField"), QStringLiteral("subnodeIds"));
                data.insert(QStringLiteral("example"),
                            QJsonObject{{QStringLiteral("taskId"), taskId},
                                        {QStringLiteral("subnodeIds"), QJsonArray{10, 11}},
                                        {QStringLiteral("includeNodes"), true}});
                return gt::ai::ToolResult{false, QStringLiteral("Use subnodeIds instead of nodeIds."), data};
            }

            const bool includeNodes = parameters.value(QStringLiteral("includeNodes")).toBool(true);
            const bool includeLineForces = parameters.value(QStringLiteral("includeLineForces")).toBool(true);
            const bool includeBeamForces = parameters.value(QStringLiteral("includeBeamForces")).toBool(true);
            const bool includeBeamMoments = parameters.value(QStringLiteral("includeBeamMoments")).toBool(false);
            const bool includeElementStress = parameters.value(QStringLiteral("includeElementStress")).toBool(false);
            constexpr int kMaxResultReadItems = 5000;
            const int maxItems = std::clamp(parameters.value(QStringLiteral("maxItems")).toInt(25), 1, kMaxResultReadItems);
            const std::vector<int> requestedStepIndices =
                toIntVector(parameters.value(QStringLiteral("stepIndices")).toArray());
            const std::vector<int> requestedSubnodeIds =
                toIntVector(parameters.value(QStringLiteral("subnodeIds")).toArray());
            const std::vector<int> requestedLineElementIds =
                toIntVector(parameters.value(QStringLiteral("lineElementIds")).toArray());
            const std::vector<int> requestedBeamElementIds =
                toIntVector(parameters.value(QStringLiteral("beamElementIds")).toArray());

            const auto vector3PreciseToJson = [](const gt::math::Vector3& value) {
                QJsonArray array;
                array.push_back(value.x());
                array.push_back(value.y());
                array.push_back(value.z());
                return array;
            };
            const auto containsId = [](const std::vector<int>& ids, int id) {
                return ids.empty()
                       || std::find(ids.begin(), ids.end(), id) != ids.end();
            };
            const auto stepSelected = [&requestedStepIndices](int index) {
                return requestedStepIndices.empty()
                       || std::find(requestedStepIndices.begin(), requestedStepIndices.end(), index) != requestedStepIndices.end();
            };
            const auto rowLimited = [maxItems](int& count) {
                if (count >= maxItems) {
                    return false;
                }
                ++count;
                return true;
            };
            const auto isLineElementResult = [](const gt::model::GuiModel* model, int elementId) {
                if (model == nullptr) {
                    return true;
                }
                const gt::model::Element* element = model->findElement(elementId);
                return element != nullptr && gt::model::isLineElement(*element);
            };
            const auto maxAbsLineElementForce = [isLineElementResult](const gt::analysis::FormFindingResult& result,
                                                                      const gt::model::GuiModel* previewModel) {
                double maxAbsValue = 0.0;
                const std::vector<int>& ids = result.tables.modelElementIds;
                for (std::size_t idx = 0; idx < result.elementForces.size(); ++idx) {
                    const int elementId = idx < ids.size() ? ids[idx] : static_cast<int>(idx + 1);
                    if (!isLineElementResult(previewModel, elementId)) {
                        continue;
                    }
                    maxAbsValue = std::max(maxAbsValue, std::abs(result.elementForces[idx]));
                }
                return maxAbsValue;
            };

            auto appendStepResult =
                [&](QJsonArray& steps,
                    int index,
                    double factorOrTarget,
                    const QString& factorKey,
                    bool success,
                    const QString& message,
                    double residualNorm,
                    int exitFlag,
                    const gt::analysis::FormFindingResult& result,
                    const gt::model::GuiModel* referenceModel,
                    const gt::model::GuiModel* previewModel) {
                    if (!stepSelected(index)) {
                        return;
                    }
                    QJsonObject step;
                    step.insert(QStringLiteral("index"), index);
                    step.insert(factorKey, factorOrTarget);
                    step.insert(QStringLiteral("success"), success);
                    step.insert(QStringLiteral("message"), message);
                    step.insert(QStringLiteral("residualNorm"), residualNorm);
                    step.insert(QStringLiteral("exitFlag"), exitFlag);
                    step.insert(QStringLiteral("maxDisplacement"), maxDisplacementForResultFrame(result, referenceModel));
                    step.insert(QStringLiteral("maxAbsLineForce"), maxAbsLineElementForce(result, previewModel));
                    double maxAbsBeamForce = 0.0;
                    for (double value : result.beamElementForces) {
                        maxAbsBeamForce = std::max(maxAbsBeamForce, std::abs(value));
                    }
                    step.insert(QStringLiteral("maxAbsBeamForce"), maxAbsBeamForce);
                    double maxAbsLineStressMpa = 0.0;
                    double maxAbsBeamStressMpa = 0.0;
                    bool hasLineStress = false;
                    bool hasBeamStress = false;

                    const auto updateStressSummary = [](double stressMpaValue,
                                                        double& maxAbsStress,
                                                        bool& hasStress) {
                        if (!std::isfinite(stressMpaValue)) {
                            return;
                        }
                        maxAbsStress = std::max(maxAbsStress, std::abs(stressMpaValue));
                        hasStress = true;
                    };

                    const auto insertLineStressFields =
                        [&](QJsonObject& item,
                            const gt::model::Element& element,
                            double fallbackAxialForce,
                            const gt::analysis::FormFindingResult& frameResult,
                            double* controllingStressOut = nullptr) {
                            double controllingStress = std::numeric_limits<double>::quiet_NaN();
                            bool hasStress = false;
                            const auto segmentIt = frameResult.elementSegmentForces.find(element.id);
                            if (segmentIt != frameResult.elementSegmentForces.end()
                                && element.subnodeIds.size() >= 2
                                && segmentIt->second.size() == element.subnodeIds.size() - 1) {
                                QJsonArray segments;
                                for (std::size_t segIdx = 0; segIdx < segmentIt->second.size(); ++segIdx) {
                                    double stress = 0.0;
                                    if (!signedLineStressMpa(element, segmentIt->second[segIdx], &stress)) {
                                        continue;
                                    }
                                    QJsonObject segment;
                                    segment.insert(QStringLiteral("segmentIndex"), static_cast<int>(segIdx));
                                    segment.insert(QStringLiteral("startSubnodeId"), element.subnodeIds[segIdx]);
                                    segment.insert(QStringLiteral("endSubnodeId"), element.subnodeIds[segIdx + 1]);
                                    segment.insert(QStringLiteral("axialForce"), segmentIt->second[segIdx]);
                                    segment.insert(QStringLiteral("stressMpa"), stress);
                                    segment.insert(QStringLiteral("signedStressMpa"), stress);
                                    segment.insert(QStringLiteral("maxAbsStressMpa"), std::abs(stress));
                                    segments.push_back(segment);
                                    if (!hasStress || std::abs(stress) > std::abs(controllingStress)) {
                                        controllingStress = stress;
                                        item.insert(QStringLiteral("controllingSegmentIndex"), static_cast<int>(segIdx));
                                        item.insert(QStringLiteral("controllingAxialForce"), segmentIt->second[segIdx]);
                                    }
                                    hasStress = true;
                                }
                                if (hasStress) {
                                    item.insert(QStringLiteral("segmentStressResults"), segments);
                                    item.insert(QStringLiteral("stressBasis"), QStringLiteral("segmentAxialMax"));
                                }
                            } else {
                                double stress = 0.0;
                                if (signedLineStressMpa(element, fallbackAxialForce, &stress)) {
                                    controllingStress = stress;
                                    hasStress = true;
                                    item.insert(QStringLiteral("stressBasis"), QStringLiteral("axial"));
                                }
                            }
                            if (!hasStress) {
                                return false;
                            }
                            item.insert(QStringLiteral("stressMpa"), controllingStress);
                            item.insert(QStringLiteral("signedStressMpa"), controllingStress);
                            item.insert(QStringLiteral("maxAbsStressMpa"), std::abs(controllingStress));
                            item.insert(QStringLiteral("stressUnit"), QStringLiteral("MPa"));
                            item.insert(QStringLiteral("stressSignConvention"), QStringLiteral("positive=tension, negative=compression"));
                            if (controllingStressOut != nullptr) {
                                *controllingStressOut = controllingStress;
                            }
                            return true;
                        };

                    const auto insertBeamStressFields =
                        [&](QJsonObject& item,
                            const gt::model::BeamElement& beam,
                            double axialForce,
                            double startMy,
                            double endMy,
                            double startMz,
                            double endMz,
                            double* stressOut = nullptr) {
                            double stress = 0.0;
                            if (!signedBeamMaxStressMpa(beam,
                                                        axialForce,
                                                        startMy,
                                                        endMy,
                                                        startMz,
                                                        endMz,
                                                        &stress)) {
                                return false;
                            }
                            item.insert(QStringLiteral("stressMpa"), stress);
                            item.insert(QStringLiteral("signedMaxStressMpa"), stress);
                            item.insert(QStringLiteral("maxAbsStressMpa"), std::abs(stress));
                            item.insert(QStringLiteral("stressUnit"), QStringLiteral("MPa"));
                            item.insert(QStringLiteral("stressBasis"), QStringLiteral("axialPlusEndBendingMax"));
                            item.insert(QStringLiteral("stressMomentSource"), QStringLiteral("beamEndMoments"));
                            item.insert(QStringLiteral("stressSignConvention"), QStringLiteral("positive=tension, negative=compression"));
                            if (stressOut != nullptr) {
                                *stressOut = stress;
                            }
                            return true;
                        };

                    if (includeNodes) {
                        QJsonArray nodes;
                        int returnedCount = 0;
                        int totalCount = 0;
                        for (const auto& entry : result.solvedSubnodeCoords) {
                            const int subnodeId = entry.first;
                            if (!containsId(requestedSubnodeIds, subnodeId)) {
                                continue;
                            }
                            ++totalCount;
                            if (!rowLimited(returnedCount)) {
                                continue;
                            }
                            QJsonObject node;
                            node.insert(QStringLiteral("subnodeId"), subnodeId);
                            node.insert(QStringLiteral("coord"), vector3PreciseToJson(entry.second));
                            if (const gt::model::Subnode* ref = referenceModel != nullptr ? referenceModel->findSubnode(subnodeId) : nullptr) {
                                node.insert(QStringLiteral("referenceCoord"), vector3PreciseToJson(ref->preciseLocalCoord));
                                node.insert(QStringLiteral("displacement"), vector3PreciseToJson(entry.second - ref->preciseLocalCoord));
                                node.insert(QStringLiteral("displacementMagnitude"), (entry.second - ref->preciseLocalCoord).norm());
                            }
                            nodes.push_back(node);
                        }
                        step.insert(QStringLiteral("nodes"), nodes);
                        step.insert(QStringLiteral("nodesReturned"), returnedCount);
                        step.insert(QStringLiteral("nodesTotal"), totalCount);
                        step.insert(QStringLiteral("nodesTruncated"), totalCount > returnedCount);
                    }

                    if (includeLineForces || includeElementStress) {
                        QJsonArray lineElementResults;
                        int returnedCount = 0;
                        int totalCount = 0;
                        const std::vector<int>& ids = result.tables.modelElementIds;
                        for (std::size_t idx = 0; idx < result.elementForces.size(); ++idx) {
                            const int elementId = idx < ids.size() ? ids[idx] : static_cast<int>(idx + 1);
                            if (!containsId(requestedLineElementIds, elementId)
                                || !isLineElementResult(previewModel, elementId)) {
                                continue;
                            }
                            ++totalCount;
                            if (!rowLimited(returnedCount)) {
                                continue;
                            }
                            QJsonObject item;
                            item.insert(QStringLiteral("lineElementId"), elementId);
                            item.insert(QStringLiteral("axialForce"), result.elementForces[idx]);
                            item.insert(QStringLiteral("family"), QStringLiteral("line"));
                            if (previewModel != nullptr) {
                                if (const gt::model::Element* element = previewModel->findElement(elementId)) {
                                    item.insert(QStringLiteral("name"), element->name);
                                    if (includeElementStress) {
                                        double stress = 0.0;
                                        if (insertLineStressFields(item, *element, result.elementForces[idx], result, &stress)) {
                                            updateStressSummary(stress, maxAbsLineStressMpa, hasLineStress);
                                        }
                                    }
                                }
                            }
                            lineElementResults.push_back(item);
                        }
                        step.insert(QStringLiteral("lineElementResults"), lineElementResults);
                        step.insert(QStringLiteral("lineElementResultsReturned"), returnedCount);
                        step.insert(QStringLiteral("lineElementResultsTotal"), totalCount);
                        step.insert(QStringLiteral("lineElementResultsTruncated"), totalCount > returnedCount);
                    }

                    if (includeBeamForces || includeBeamMoments || includeElementStress) {
                        QJsonArray beamResults;
                        int returnedCount = 0;
                        int totalCount = 0;
                        const QVector<int> beamIds = beamElementIdsForResultFrame(result, previewModel);
                        for (std::size_t idx = 0;
                             idx < beamIds.size()
                             && (idx < result.beamElementForces.size() || includeBeamMoments || includeElementStress);
                             ++idx) {
                            const int beamId = beamIds[static_cast<int>(idx)];
                            if (!containsId(requestedBeamElementIds, beamId)) {
                                continue;
                            }
                            ++totalCount;
                            if (!rowLimited(returnedCount)) {
                                continue;
                            }
                            QJsonObject item;
                            item.insert(QStringLiteral("beamElementId"), beamId);
                            double axialForce = 0.0;
                            const bool hasAxialForce =
                                tryResultBeamForceById(result, previewModel, beamId, &axialForce);
                            if (hasAxialForce && includeBeamForces) {
                                item.insert(QStringLiteral("axialForce"), axialForce);
                            }
                            double startMy = 0.0;
                            double endMy = 0.0;
                            double startMz = 0.0;
                            double endMz = 0.0;
                            const bool hasMoments =
                                tryBeamEndMomentsById(result, beamId, &startMy, &endMy, &startMz, &endMz);
                            if (includeBeamMoments) {
                                if (hasMoments) {
                                    item.insert(QStringLiteral("startMy"), startMy);
                                    item.insert(QStringLiteral("endMy"), endMy);
                                    item.insert(QStringLiteral("startMz"), startMz);
                                    item.insert(QStringLiteral("endMz"), endMz);
                                }
                            }
                            if (previewModel != nullptr) {
                                if (const gt::model::BeamElement* beam = previewModel->findBeamElement(beamId)) {
                                    item.insert(QStringLiteral("name"), beam->name);
                                    if (includeElementStress && hasAxialForce) {
                                        double stress = 0.0;
                                        if (insertBeamStressFields(item,
                                                                   *beam,
                                                                   axialForce,
                                                                   startMy,
                                                                   endMy,
                                                                   startMz,
                                                                   endMz,
                                                                   &stress)) {
                                            updateStressSummary(stress, maxAbsBeamStressMpa, hasBeamStress);
                                        }
                                        if (hasAxialForce && !item.contains(QStringLiteral("axialForce"))) {
                                            item.insert(QStringLiteral("axialForce"), axialForce);
                                        }
                                        if (!hasMoments) {
                                            item.insert(QStringLiteral("stressMomentWarning"), QStringLiteral("No beam end moments were available; bending moments were treated as zero."));
                                        }
                                    }
                                }
                            }
                            beamResults.push_back(item);
                        }
                        step.insert(QStringLiteral("beamResults"), beamResults);
                        step.insert(QStringLiteral("beamResultsReturned"), returnedCount);
                        step.insert(QStringLiteral("beamResultsTotal"), totalCount);
                        step.insert(QStringLiteral("beamResultsTruncated"), totalCount > returnedCount);
                    }
                    if (includeElementStress) {
                        if (hasLineStress) {
                            step.insert(QStringLiteral("maxAbsLineStressMpa"), maxAbsLineStressMpa);
                        }
                        if (hasBeamStress) {
                            step.insert(QStringLiteral("maxAbsBeamStressMpa"), maxAbsBeamStressMpa);
                        }
                        if (hasLineStress || hasBeamStress) {
                            step.insert(QStringLiteral("maxAbsElementStressMpa"),
                                        std::max(maxAbsLineStressMpa, maxAbsBeamStressMpa));
                        }
                    }
                    steps.push_back(step);
                };

            QJsonArray steps;
            QJsonObject data;
            data.insert(QStringLiteral("taskId"), task->id);
            data.insert(QStringLiteral("taskName"), task->name);
            data.insert(QStringLiteral("typeKey"), task->typeKey);
            data.insert(QStringLiteral("status"), task->runtimeStatus);
            data.insert(QStringLiteral("hasResult"), task->hasResult);
            data.insert(QStringLiteral("maxItems"), maxItems);
            data.insert(QStringLiteral("maxItemsLimit"), kMaxResultReadItems);
            data.insert(QStringLiteral("includeElementStress"), includeElementStress);
            if (includeElementStress) {
                data.insert(QStringLiteral("elementStressUnit"), QStringLiteral("MPa"));
                data.insert(QStringLiteral("elementStressSignConvention"), QStringLiteral("positive=tension, negative=compression"));
            }

            if (gt::analysis::taskUsesStaticPostProcessing(task->typeKey)) {
                data.insert(QStringLiteral("stepCount"), static_cast<int>(task->staticResult.steps.size()));
                data.insert(QStringLiteral("loadSteppingEnabled"), task->staticResult.loadSteppingEnabled);
                data.insert(QStringLiteral("completedStepCount"), task->staticResult.completedStepCount);
                const gt::model::GuiModel* referenceModel = task->staticResult.referenceModel.generalizedNodes().empty()
                                                                ? &task->resultModel
                                                                : &task->staticResult.referenceModel;
                if (!task->staticResult.steps.empty()) {
                    for (const auto& step : task->staticResult.steps) {
                        appendStepResult(steps,
                                         step.index,
                                         step.loadFactor,
                                         task->typeKey == "dynamic" ? QStringLiteral("timeS") : QStringLiteral("loadFactor"),
                                         step.success,
                                         step.message,
                                         step.residualNorm,
                                         step.exitFlag,
                                         step.formFindingResult,
                                         referenceModel,
                                         stepPreviewModel(step.previewModel, *task));
                    }
                } else {
                    appendStepResult(steps,
                                     0,
                                     1.0,
                                     QStringLiteral("loadFactor"),
                                     task->hasResult,
                                     task->runtimeMessage,
                                     residualNormOf(task->result),
                                     task->result.exitFlag,
                                     task->result,
                                     &task->resultModel,
                                     &task->resultModel);
                }
            } else if (task->typeKey == QStringLiteral("drivensimulation")) {
                data.insert(QStringLiteral("stepCount"), task->drivenResult.stepCount);
                data.insert(QStringLiteral("completedStepCount"), task->drivenResult.completedStepCount);
                const gt::model::GuiModel* referenceModel = task->drivenResult.baseModel.generalizedNodes().empty()
                                                                ? &task->resultModel
                                                                : &task->drivenResult.baseModel;
                for (const auto& step : task->drivenResult.steps) {
                    const auto before=steps.size();
                    appendStepResult(steps,
                                     step.index,
                                     step.targetLength,
                                     QStringLiteral("targetLength"),
                                     step.success,
                                     step.message,
                                     step.residualNorm,
                                     step.exitFlag,
                                     step.formFindingResult,
                                     referenceModel,
                                     stepPreviewModel(step.previewModel, *task));
                    if(steps.size()>before && step.time>=0.) {
                        auto frame=steps.last().toObject();
                        frame["time"]=step.time;
                        frame["kineticEnergy"]=step.kineticEnergy;
                        steps[before]=frame;
                    }
                }
            } else {
                return gt::ai::ToolResult{false, QStringLiteral("Unsupported analysis task type."), {}};
            }

            data.insert(QStringLiteral("steps"), steps);
            return gt::ai::ToolResult{true, QStringLiteral("Result steps returned."), data};
        });

    // The calculation report template is currently available only in Chinese.
    if (gt::ui::isEnglish()) return;
    aiToolRegistry_.registerTool(
        gt::ai::ToolSpec{
            QStringLiteral("post.export_calculation_report"),
            QStringLiteral(
                "Export a deliverable Word (.docx) structural calculation report (大型空间钢结构/索杆结构计算书) "
                "with cover page, auto TOC, engineering tables, 2D charts, 3D white-background model/contour/mode figures, "
                "and GB 50017 / JGJ 7 / JGJ 257 code check. Optional analysis modules default to auto-included when results exist."),
            gt::ai::toolSchema(R"JSON({
                "type": "object",
                "properties": {
                    "outputPath": {"type": "string", "description": "Output .docx file path. Defaults to <projectDir>/<projectName>_结构计算书.docx."},
                    "projectName": {"type": "string"},
                    "projectCode": {"type": "string"},
                    "structureType": {"type": "string"},
                    "designStage": {"type": "string"},
                    "designUnit": {"type": "string"},
                    "designer": {"type": "string"},
                    "checker": {"type": "string"},
                    "approver": {"type": "string"},
                    "steelGrade": {"type": "string", "enum": ["Q235", "Q345", "Q355", "Q390", "Q420", "Q460"]},
                    "effectiveLengthFactor": {"type": "number"},
                    "compressionSlendernessLimit": {"type": "number"},
                    "tensionSlendernessLimit": {"type": "number"},
                    "cableBreakingStrengthMpa": {"type": "number"},
                    "cableSafetyFactor": {"type": "number"},
                    "deflectionSpanDivisor": {"type": "number"},
                    "requiredStabilityFactor": {"type": "number"},
                    "includeOverview": {"type": "boolean"},
                    "includeModelInfo": {"type": "boolean"},
                    "includeLoads": {"type": "boolean"},
                    "includeFormForceFinding": {"type": "boolean"},
                    "includeStaticAnalysis": {"type": "boolean"},
                    "includeModalAnalysis": {"type": "boolean"},
                    "includeStabilityAnalysis": {"type": "boolean"},
                    "includeDynamicAnalysis": {"type": "boolean"},
                    "includeConstructionSimulation": {"type": "boolean"},
                    "includeDesignCodeCheck": {"type": "boolean"},
                    "includeConclusion": {"type": "boolean"},
                    "staticTaskIds": {"type": "array", "items": {"type": "integer"}},
                    "modalTaskIds": {"type": "array", "items": {"type": "integer"}},
                    "stabilityTaskIds": {"type": "array", "items": {"type": "integer"}},
                    "dynamicTaskIds": {"type": "array", "items": {"type": "integer"}},
                    "include3DFigures": {"type": "boolean"},
                    "whiteBackground": {"type": "boolean"},
                    "imageWidth": {"type": "integer"},
                    "imageHeight": {"type": "integer"},
                    "modalFigureCount": {"type": "integer"},
                    "topMemberTableLimit": {"type": "integer"}
                }
            })JSON")
        },
        [this](const QJsonObject& parameters) -> gt::ai::ToolResult {
            const gt::model::GuiModel* activeModel =
                (hasDesignedModel_ && !designedModel_.generalizedNodes().empty()) ? &designedModel_ : &guiModel_;
            if (activeModel == nullptr || activeModel->generalizedNodes().empty()) {
                return gt::ai::toolError(
                    QStringLiteral("当前工程尚无结构模型，无法导出计算书。"),
                    QStringLiteral("empty_model"),
                    false);
            }

            gt::exporting::CalculationReportConfig cfg;
            const QString defaultName = currentProjectPath_.trimmed().isEmpty()
                                            ? QStringLiteral("大型空间结构工程")
                                            : QFileInfo(currentProjectPath_).completeBaseName();
            cfg.projectName = parameters.value(QStringLiteral("projectName")).toString(defaultName).trimmed();
            if (cfg.projectName.isEmpty()) cfg.projectName = defaultName;
            cfg.projectCode = parameters.value(QStringLiteral("projectCode")).toString().trimmed();
            if (parameters.contains(QStringLiteral("structureType"))) {
                cfg.structureType = parameters.value(QStringLiteral("structureType")).toString(cfg.structureType).trimmed();
            }
            if (parameters.contains(QStringLiteral("designStage"))) {
                cfg.designStage = parameters.value(QStringLiteral("designStage")).toString(cfg.designStage).trimmed();
            }
            cfg.designUnit = parameters.value(QStringLiteral("designUnit")).toString().trimmed();
            cfg.designer = parameters.value(QStringLiteral("designer")).toString().trimmed();
            cfg.checker = parameters.value(QStringLiteral("checker")).toString().trimmed();
            cfg.approver = parameters.value(QStringLiteral("approver")).toString().trimmed();
            cfg.dateText = QDate::currentDate().toString(QStringLiteral("yyyy 年 MM 月 dd 日"));

            if (parameters.contains(QStringLiteral("steelGrade"))) {
                cfg.designCode.steelGrade = parameters.value(QStringLiteral("steelGrade")).toString(QStringLiteral("Q355")).trimmed();
            }
            if (parameters.contains(QStringLiteral("effectiveLengthFactor"))) {
                cfg.designCode.effectiveLengthFactor = parameters.value(QStringLiteral("effectiveLengthFactor")).toDouble(1.0);
            }
            if (parameters.contains(QStringLiteral("compressionSlendernessLimit"))) {
                cfg.designCode.compressionSlendernessLimit = parameters.value(QStringLiteral("compressionSlendernessLimit")).toDouble(180.0);
            }
            if (parameters.contains(QStringLiteral("tensionSlendernessLimit"))) {
                cfg.designCode.tensionSlendernessLimit = parameters.value(QStringLiteral("tensionSlendernessLimit")).toDouble(300.0);
            }
            if (parameters.contains(QStringLiteral("cableBreakingStrengthMpa"))) {
                cfg.cableBreakingStrengthMpa = parameters.value(QStringLiteral("cableBreakingStrengthMpa")).toDouble(1670.0);
            }
            if (parameters.contains(QStringLiteral("cableSafetyFactor"))) {
                cfg.cableSafetyFactor = parameters.value(QStringLiteral("cableSafetyFactor")).toDouble(2.0);
            }
            if (parameters.contains(QStringLiteral("deflectionSpanDivisor"))) {
                cfg.deflectionSpanDivisor = parameters.value(QStringLiteral("deflectionSpanDivisor")).toDouble(250.0);
            }
            if (parameters.contains(QStringLiteral("requiredStabilityFactor"))) {
                cfg.requiredStabilityFactor = parameters.value(QStringLiteral("requiredStabilityFactor")).toDouble(4.2);
            }

            // 未显式指定的动力/施工可选模块：若当前工程已有结果则自动纳入
            bool hasDynamic = false;
            for (const auto& t : analysisTaskState_.tasks) {
                if (t.hasResult && t.typeKey.trimmed().toLower() == QStringLiteral("dynamic")) {
                    hasDynamic = true;
                    break;
                }
            }
            bool hasConstruction = false;
            if (!constructionSimulationState_.isEmpty()) {
                gt::construction::ConstructionSimulationState cs;
                hasConstruction = gt::construction::ConstructionSimulationStorage::decode(constructionSimulationState_, cs)
                                  && !cs.result.frames.empty();
            }

            cfg.includeOverview = parameters.value(QStringLiteral("includeOverview")).toBool(true);
            cfg.includeModelInfo = parameters.value(QStringLiteral("includeModelInfo")).toBool(true);
            cfg.includeLoads = parameters.value(QStringLiteral("includeLoads")).toBool(true);
            cfg.includeFormForceFinding = parameters.value(QStringLiteral("includeFormForceFinding")).toBool(true);
            cfg.includeStaticAnalysis = parameters.value(QStringLiteral("includeStaticAnalysis")).toBool(true);
            cfg.includeModalAnalysis = parameters.value(QStringLiteral("includeModalAnalysis")).toBool(true);
            cfg.includeStabilityAnalysis = parameters.value(QStringLiteral("includeStabilityAnalysis")).toBool(true);
            cfg.includeDynamicAnalysis = parameters.value(QStringLiteral("includeDynamicAnalysis")).toBool(hasDynamic);
            cfg.includeConstructionSimulation = parameters.value(QStringLiteral("includeConstructionSimulation")).toBool(hasConstruction);
            cfg.includeDesignCodeCheck = parameters.value(QStringLiteral("includeDesignCodeCheck")).toBool(true);
            cfg.includeConclusion = parameters.value(QStringLiteral("includeConclusion")).toBool(true);

            auto readIdArray = [&](const QString& key) -> QVector<int> {
                QVector<int> out;
                const QJsonArray arr = parameters.value(key).toArray();
                for (const QJsonValue& v : arr) {
                    const int id = v.toInt(0);
                    if (id > 0) out.push_back(id);
                }
                return out;
            };
            cfg.selectedStaticTaskIds = readIdArray(QStringLiteral("staticTaskIds"));
            cfg.selectedModalTaskIds = readIdArray(QStringLiteral("modalTaskIds"));
            cfg.selectedStabilityTaskIds = readIdArray(QStringLiteral("stabilityTaskIds"));
            cfg.selectedDynamicTaskIds = readIdArray(QStringLiteral("dynamicTaskIds"));

            cfg.include3DFigures = parameters.value(QStringLiteral("include3DFigures")).toBool(true);
            cfg.whiteBackground = parameters.value(QStringLiteral("whiteBackground")).toBool(true);
            cfg.imageWidth = std::clamp(parameters.value(QStringLiteral("imageWidth")).toInt(1440), 640, 3840);
            cfg.imageHeight = std::clamp(parameters.value(QStringLiteral("imageHeight")).toInt(900), 480, 2160);
            cfg.modalFigureCount = std::clamp(parameters.value(QStringLiteral("modalFigureCount")).toInt(4), 1, 12);
            cfg.topMemberTableLimit = std::clamp(parameters.value(QStringLiteral("topMemberTableLimit")).toInt(20), 5, 100);

            QString outputPath = parameters.value(QStringLiteral("outputPath")).toString().trimmed();
            if (outputPath.isEmpty()) {
                QString baseDir = currentProjectPath_.trimmed().isEmpty()
                                      ? QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)
                                      : QFileInfo(currentProjectPath_).absolutePath();
                if (baseDir.isEmpty()) baseDir = QDir::homePath();
                outputPath = QDir(baseDir).filePath(QStringLiteral("%1_结构计算书.docx").arg(cfg.projectName));
            } else if (!outputPath.endsWith(QStringLiteral(".docx"), Qt::CaseInsensitive)) {
                outputPath += QStringLiteral(".docx");
            }

            QString errorMessage;
            const bool ok = exportCalculationReportWithConfig(outputPath, cfg, false, &errorMessage);
            if (!ok) {
                return gt::ai::toolError(
                    errorMessage.isEmpty() ? QStringLiteral("Word 计算书生成失败。") : errorMessage,
                    QStringLiteral("report_export_failed"),
                    false);
            }

            QJsonObject outData;
            outData.insert(QStringLiteral("outputPath"), QDir::toNativeSeparators(outputPath));
            outData.insert(QStringLiteral("fileSizeBytes"), static_cast<qint64>(QFileInfo(outputPath).size()));
            outData.insert(QStringLiteral("projectName"), cfg.projectName);
            outData.insert(QStringLiteral("steelGrade"), cfg.designCode.steelGrade);
            outData.insert(QStringLiteral("include3DFigures"), cfg.include3DFigures);
            return gt::ai::ToolResult{
                true,
                QStringLiteral("已成功生成 Word 结构计算书：%1").arg(QDir::toNativeSeparators(outputPath)),
                outData};
        });
}
