#include "MainWindow.h"
#include "analysis/ModelContactOptions.h"
#include "AiDynamicAnalysis.h"
#include "dialogs/SteppedDriveAdapter.h"
#include "AiCableFrictionResults.h"
#include "analysis/CableJumpProject.h"
#include "analysis/JointDriveTasks.h"
#include "io/ProjectFileService.h"
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QProcess>
#include <QTemporaryDir>
#include <QStandardPaths>
#include <exception>
#include <QJsonDocument>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>

#include <QEventLoop>
#include <QProgressDialog>
#include <QTimer>

#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>

#include <algorithm>
#include <vector>

namespace {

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

std::vector<int> intVectorFromJsonArray(const QJsonArray& array) {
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

QJsonArray idJsonArray(const std::vector<int>& values) {
    QJsonArray array;
    for (int value : values) {
        array.push_back(value);
    }
    return array;
}

QJsonObject analysisTaskSemanticJson(const gt::analysis::AnalysisTask& task) {
    QJsonObject item;
    item.insert(QStringLiteral("module"), QStringLiteral("analysis"));
    item.insert(QStringLiteral("notDesignWorkflow"), true);
    const QString typeKey = task.typeKey.trimmed().toLower();
    if (typeKey == QStringLiteral("static")) {
        item.insert(QStringLiteral("functionCn"), QStringLiteral("静力分析"));
        item.insert(QStringLiteral("functionEn"), QStringLiteral("static analysis"));
        item.insert(QStringLiteral("intentKey"), QStringLiteral("static_analysis"));
        item.insert(QStringLiteral("recommendedTool"), QStringLiteral("analysis.run_task"));
    } else if (typeKey == QStringLiteral("dynamic")) {
        item.insert("functionCn", QStringLiteral("动力时程分析"));
        item.insert("functionEn", "dynamic analysis");
        item.insert("intentKey", "dynamic_analysis");
        item.insert("recommendedTool", task.hasResult ? "post.read_dynamic_results" : "analysis.run_task");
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
}

QJsonObject modalResultSummary(const gt::analysis::AnalysisTask& task) {
    constexpr int kListedModes = 5;
    QJsonArray frequencies;
    const int listed = std::min(task.modalResult.modeCount, kListedModes);
    for (int idx = 0; idx < listed; ++idx) {
        frequencies.push_back(QString::number(task.modalResult.frequencyHz(idx), 'g', 4).toDouble());
    }
    QJsonObject summary{{QStringLiteral("modeCount"), task.modalResult.modeCount},
                        {QStringLiteral("firstFrequenciesHz"), frequencies}};
    if (!task.modalResult.warnings.empty()) {
        summary.insert(QStringLiteral("warningCount"), static_cast<int>(task.modalResult.warnings.size()));
    }
    return summary;
}

} // namespace

void MainWindow::registerAiAnalysisTools() {
    aiToolRegistry_.registerTool(
        {QStringLiteral("analysis.query_tasks"), QStringLiteral("返回分析任务及其语义模块标签。静力分析属于分析模块，不属于设计工作流。"), gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this](const QJsonObject&) {
            QJsonArray tasks;
            for (const gt::analysis::AnalysisTask& task : analysisTaskState_.tasks) {
                QJsonObject item;
                item.insert(QStringLiteral("id"), task.id);
                item.insert(QStringLiteral("name"), task.name);
                item.insert(QStringLiteral("typeKey"), task.typeKey);
                item.insert(QStringLiteral("semantic"), analysisTaskSemanticJson(task));
                item.insert(QStringLiteral("status"), task.runtimeStatus);
                item.insert(QStringLiteral("message"), task.runtimeMessage);
                item.insert(QStringLiteral("hasResult"), task.hasResult);
                item.insert(QStringLiteral("activeLoadGroupIds"), idJsonArray(task.options.activeLoadGroupIds));
                if (task.typeKey == "static") {
                    item.insert("usableAsDynamicBase", gt::ai::dynamic::usableBase(&task));
                } else if (task.typeKey == "dynamic") {
                    const auto& o = task.dynamicOptions;
                    item.insert("analysisType", o.analysisType);
                    if(o.analysisType=="driven") item.insert("drives",gt::ai::drives::counts(task));
                    item.insert("startFromCurrentState", o.startFromCurrentState);
                    item.insert("baseStaticTaskId", o.baseStaticTaskId);
                    gt::ai::dynamic::describeContact(item, o);
                    item.insert("timeStep", o.timeStep);
                    item.insert("totalTime", o.totalTime);
                    item.insert("frameCount", int(task.staticResult.steps.size()));
                }
                tasks.push_back(item);
            }
            QJsonObject data;
            data.insert(QStringLiteral("tasks"), tasks);
            return gt::ai::ToolResult{true, QStringLiteral("分析任务已返回。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("analysis.create_modal_task"), QStringLiteral("创建模态分析任务。该任务总是先求解基础平衡态，再计算模态。固定 schema: {name, modeCount, massModel consistent|lumped, activeLoadGroupIds, considerSelfWeight, eigenSolver auto|sparse|dense（默认 auto：大模型用稀疏 Lanczos，小模型用稠密全谱）, eigenvalueTolerance, maxEigenIterations}。"), gt::ai::toolSchema(R"JSON({"properties":{"name":{"type":"string"},"modeCount":{"type":"integer"},"massModel":{"type":"string","enum":["consistent","lumped"]},"activeLoadGroupIds":{"type":"array","items":{"type":"integer"}},"considerSelfWeight":{"type":"boolean"},"eigenSolver":{"type":"string","enum":["auto","sparse","dense"]},"eigenvalueTolerance":{"type":"number"},"maxEigenIterations":{"type":"integer"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            const int id = gt::analysis::nextTaskId(analysisTaskState_);
            gt::analysis::AnalysisTask task =
                gt::analysis::makeModalTask(id,
                                            parameters.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                                ? QStringLiteral("AI 模态分析 %1").arg(id)
                                                : parameters.value(QStringLiteral("name")).toString().trimmed());
            task.modalOptions.modeCount = std::max(1, parameters.value(QStringLiteral("modeCount")).toInt(10));
            const QString massModel = parameters.value(QStringLiteral("massModel")).toString(QStringLiteral("consistent")).trimmed().toLower();
            task.modalOptions.massModel = massModel == QStringLiteral("lumped")
                                              ? QStringLiteral("lumped")
                                              : QStringLiteral("consistent");
            const QString eigenSolver =
                parameters.value(QStringLiteral("eigenSolver")).toString(QStringLiteral("auto")).trimmed().toLower();
            task.modalOptions.eigenSolver =
                eigenSolver == QStringLiteral("sparse") || eigenSolver == QStringLiteral("dense")
                    ? eigenSolver
                    : QStringLiteral("auto");
            task.modalOptions.eigenvalueTolerance =
                parameters.value(QStringLiteral("eigenvalueTolerance")).toDouble(1.0e-8);
            task.modalOptions.maxEigenIterations =
                std::max(1, parameters.value(QStringLiteral("maxEigenIterations")).toInt(300));
            task.options = gt::analysis::defaultStaticOptions();
            task.options.activeLoadGroupIds =
                intVectorFromJsonArray(parameters.value(QStringLiteral("activeLoadGroupIds")).toArray());
            task.options.considerLoads = !task.options.activeLoadGroupIds.empty();
            task.options.considerSelfWeight =
                parameters.value(QStringLiteral("considerSelfWeight")).toBool(false);
            analysisTaskState_.tasks.push_back(task);
            refreshTaskTreeView();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("taskId"), id);
            data.insert(QStringLiteral("name"), task.name);
            data.insert(QStringLiteral("modeCount"), task.modalOptions.modeCount);
            data.insert(QStringLiteral("massModel"), task.modalOptions.massModel);
            data.insert(QStringLiteral("activeLoadGroupIds"), idJsonArray(task.options.activeLoadGroupIds));
            return gt::ai::ToolResult{true, QStringLiteral("模态分析任务已创建。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("analysis.create_dynamic_task"),
         QStringLiteral("统一创建驱动时程用 analysisType=driven，可同时设置 jointDrives、cableDrives（groupId 同步）、inflationDrives、supportDrives。先用 analysis.read_drives 查目标。includeDynamics=false 用 driveStepCount 做逐步静力，动力用 totalTime、timeStep。关节默认理想位置，电机限制关闭，单位 SI。地震 groundMotions，冲击 velocityImpacts/impactLoad，断索 cableRuptures。"),
         gt::ai::dynamic::creationSchema()},
        [this](const QJsonObject& p) {
            const auto* model = analysisBaselineModel();
            if (!model) return gt::ai::toolError(QStringLiteral("当前没有分析模型。"), "no_model", false);
            const int id = gt::analysis::nextTaskId(analysisTaskState_);
            auto name = p.value("name").toString().trimmed();
            const bool drive = p.value("analysisType") == "driven";
            if (name.isEmpty()) name = (drive ? QStringLiteral("AI 驱动时程 %1") : QStringLiteral("AI 动力时程 %1")).arg(id);
            auto task = gt::analysis::makeDynamicTask(id, name);
            const auto* base = findAnalysisTask(p.value("baseStaticTaskId").toInt());
            const auto error = drive
                ? gt::ai::drives::configure(p,*model,analysisTaskState_,task,false)
                : gt::ai::dynamic::configure(p, *model, base, task);
            if (!error.isEmpty()) return gt::ai::toolError(error, "invalid_parameters", true);
            if (task.dynamicOptions.considerGroundContact && !guiModel_.groundContactOptions().enabled)
                return gt::ai::toolError(QStringLiteral("请先在模型中启用地面接触。"), "ground_disabled", false);
            QJsonObject data = gt::ai::dynamic::summary(task);
            data.insert("name", name);
            analysisTaskState_.tasks.push_back(std::move(task));
            refreshTaskTreeView();
            markProjectDirty();
            return gt::ai::ToolResult{true, drive ? QStringLiteral("已创建驱动时程任务，尚未求解。")
                                                  : QStringLiteral("已创建动力时程任务，尚未求解。"), data};
        });

#include "AiDriveResults.inl"
    aiToolRegistry_.registerTool(
        {"post.read_cable_friction",
         QStringLiteral("读取静力、驱动模拟或动力任务的连续索摩擦。按帧读各导向点两侧索段张力、包角、滑移、粘滑状态和累计耗能。"
                        "给 elementId 与 contactIndex 且不传 frame 可读该点历史。offset 从 0 起，按 nextOffset 翻页。"),
         gt::ai::sliding::readSchema()},
        [this](const QJsonObject& p) {
            return gt::ai::sliding::read(p, findAnalysisTask(p.value("taskId").toInt()));
        });
#include "AiCableJump.inl"

    const auto contactData = [this](const gt::analysis::AnalysisTask& task) {
        const auto& o = task.dynamicOptions;
        const auto* base = o.startFromCurrentState ? nullptr : findAnalysisTask(o.baseStaticTaskId);
        const bool groundEnabled = guiModel_.groundContactOptions().enabled;
        QJsonObject data{{"taskId", task.id}, {"name", task.name}, {"analysisType", o.analysisType},
                         {"modelGroundEnabled", groundEnabled},
                         {"groundInherited", groundEnabled && base && base->typeKey == "static" && base->options.considerGroundContact},
                         {"effectiveStaticFrictionMu", o.staticFrictionMu > 0. ? o.staticFrictionMu : o.frictionMu},
                         {"hasResult", task.hasResult}, {"needsSolve", !task.hasResult || !task.dynamicResult.completed}};
        gt::ai::dynamic::describeContact(data, o);
        const auto* activeModel=analysisBaselineModel();
        if (!activeModel) activeModel=&guiModel_;
        const auto resolved=gt::analysis::resolvedModelContactOptions(*activeModel,o.robotDynamics);
        data["modelSurfacesDefined"]=activeModel->modelContactOptions().contains("surfaceContacts");
        data["effectiveAutomaticRigidContact"]=o.rigidBodyContact || resolved.value("rigidBodyContact").toBool();
        data["effectiveSurfaceContactCount"]=resolved.value("surfaceContacts").toArray().size();
        data["effectivePulleyCount"]=resolved.value("pulleys").toArray().size();
        if (task.hasResult) {
            data["timeStepUsed"] = task.dynamicResult.timeStepUsed;
            data["recommendedContactTimeStep"] = task.dynamicResult.recommendedContactTimeStep;
            data["contactSubsteps"] = task.dynamicResult.contactSubsteps;
        }
        return data;
    };
    aiToolRegistry_.registerTool(
        {"analysis.read_contact_settings",
         QStringLiteral("读取任意动力任务（含关节驱动）的接触、面摩擦、连续索摩擦、自动子步和模型地面开关。地面参数用 ground.get。"),
         gt::ai::dynamic::contactSchema(false)},
        [this, contactData](const QJsonObject& p) {
            const auto error = gt::ai::dynamic::checkFields(p, gt::ai::dynamic::contactSchema(false));
            if (!error.isEmpty()) return gt::ai::toolError(error, "invalid_parameters", true);
            const auto* task = findAnalysisTask(p["taskId"].toInt());
            if (!task || task->typeKey != "dynamic")
                return gt::ai::toolError("请指定有效的动力任务 ID。", "invalid_dynamic_task", true);
            return gt::ai::ToolResult{true, "已读取动力接触设置。", contactData(*task)};
        });
    aiToolRegistry_.registerTool(
        {"analysis.update_contact_settings",
         QStringLiteral("局部修改任意动力任务（含关节驱动）的碰撞、地面、面摩擦、连续索摩擦和自动子步。先用 ground.set 启用模型地面。设置变化时清除此任务旧结果，求解用 analysis.run_task。"),
         gt::ai::dynamic::contactSchema(true)},
        [this, contactData, commitDriveTask](const QJsonObject& p) {
            const auto error = gt::ai::dynamic::checkFields(p, gt::ai::dynamic::contactSchema(true));
            if (!error.isEmpty()) return gt::ai::toolError(error, "invalid_parameters", true);
            if (p.size() <= 1) return gt::ai::toolError("请提供至少一个接触参数。", "invalid_parameters", true);
            auto* task = findAnalysisTask(p["taskId"].toInt());
            if (!task || task->typeKey != "dynamic")
                return gt::ai::toolError("请指定有效的动力任务 ID。", "invalid_dynamic_task", true);
            if (task->runtimeStatus == "running" || assetEditingBusy())
                return gt::ai::toolError("请在当前任务完成后修改接触设置。", "task_running", false);
            const auto* model = analysisBaselineModel();
            if (!model) return gt::ai::toolError("当前没有分析模型。", "no_model", false);
            auto next = gt::analysis::makeDynamicTask(task->id, task->name);
            next.options = task->options;
            next.drivenOptions = task->drivenOptions;
            next.dynamicOptions = task->dynamicOptions;
            const auto* base = findAnalysisTask(next.dynamicOptions.baseStaticTaskId);
            if (auto message = gt::ai::dynamic::inheritGround(p, *model, base, next); !message.isEmpty())
                return gt::ai::toolError(message, "invalid_parameters", true);
            if (auto message = gt::ai::dynamic::configureContact(p, *model, next); !message.isEmpty())
                return gt::ai::toolError(message, "invalid_parameters", true);
            if (next.dynamicOptions.considerGroundContact && !guiModel_.groundContactOptions().enabled)
                return gt::ai::toolError("请先通过 ground.set 启用模型地面。", "ground_disabled", false);
            QJsonObject before, after;
            gt::ai::dynamic::describeContact(before, task->dynamicOptions);
            gt::ai::dynamic::describeContact(after, next.dynamicOptions);
            const bool changed = before != after;
            if (changed) commitDriveTask(*task, std::move(next));
            auto data = contactData(*task);
            data["changed"] = changed;
            return gt::ai::ToolResult{true, changed ? QStringLiteral("动力接触设置已更新，请重新求解。")
                                                    : QStringLiteral("接触设置未变化，保留已有结果。"), data};
        });

    aiToolRegistry_.registerTool(
        {"analysis.read_drives",
         QStringLiteral("查询模型可驱动关节、气室、支座，索编号查 query.model_items。传 taskId 读取统一驱动时程、旧分步任务和动力设置。曲线可分页，atTime 预览指令，SI 单位。"),
         gt::ai::drives::readSchema()},
        [this](const QJsonObject& p) {
            const auto* model = analysisBaselineModel();
            if(!model) return gt::ai::toolError("请先打开模型。","no_model",false);
            const auto* task = findAnalysisTask(p.value("taskId").toInt());
            if (!task || task->typeKey != "drivensimulation")
                return gt::ai::drives::read(p, *model, task);
            auto draft = gt::analysis::makeDynamicTask(task->id, task->name);
            draft.drivenOptions = task->drivenOptions;
            draft.hasResult = task->hasResult;
            draft.runtimeStatus = task->runtimeStatus;
            if (auto message = gt::ui::importSteppedDrive(*model, draft); !message.isEmpty())
                return gt::ai::toolError(message, "invalid_drive_task", true);
            auto result = gt::ai::drives::read(p, *model, &draft);
            if (result.ok) result.data["storageType"] = task->typeKey;
            return result;
        });

    aiToolRegistry_.registerTool(
        {"analysis.update_drives",
         QStringLiteral("统一编辑驱动时程和旧分步任务。关节按 jointId 和 axis 合并字段，points 替换整条曲线。索、充气、支座、物性分别按提供的数组整类替换，[] 清空，未提供的保留。其他动力任务可整组更新 surfaceContacts 和 pulleys，也可单独设置 considerCableFriction 和 cableFrictionMu。设置成功后清除旧结果，重新运行 analysis.run_task。"),
         gt::ai::drives::editSchema()},
        [this,commitDriveTask](const QJsonObject& p) {
            auto* current=findAnalysisTask(p.value("taskId").toInt());
            const auto* model=analysisBaselineModel();
            const bool stepped = current && current->typeKey == "drivensimulation";
            if (!model || !current || (!stepped && current->typeKey != "dynamic"))
                return gt::ai::toolError("请指定驱动或动力任务。","invalid_drive_task",true);
            for (const auto key : {"surfaceContacts","pulleys"})
                if (model->modelContactOptions().contains(key) && p.contains(key))
                    return gt::ai::toolError("请用 model.set_contacts 修改模型接触和滑轮。","model_contact_override",true);
            if(current->runtimeStatus=="running" || constructionSimulationRunning())
                return gt::ai::toolError("请在计算结束后修改驱动。","task_running",false);
            auto revised=gt::analysis::makeDynamicTask(current->id,current->name);
            revised.options=current->options;
            revised.drivenOptions=current->drivenOptions;
            revised.dynamicOptions=current->dynamicOptions;
            // Work on parameters only. Never copy a full time history just to validate an edit.
            gt::analysis::AnalysisTask original;
            if (stepped) {
                if (auto message = gt::ui::importSteppedDrive(*model, revised); !message.isEmpty())
                    return gt::ai::toolError(message, "invalid_drive_task", true);
                original = revised;
            }
            const auto error=gt::ai::drives::configure(p,*model,analysisTaskState_,revised,true);
            if(!error.isEmpty()) return gt::ai::toolError(error,"invalid_parameters",true);
            if(revised.dynamicOptions.considerGroundContact && !guiModel_.groundContactOptions().enabled)
                return gt::ai::toolError("请先在模型中启用地面接触。","ground_disabled",false);
            if (gt::ai::drives::sameSettings(stepped ? original : *current, revised)) {
                if (current->name != revised.name) {
                    current->name = revised.name;
                    refreshTaskTreeView();
                    markProjectDirty();
                }
                auto data = gt::ai::dynamic::summary(stepped ? revised : *current);
                data["name"] = current->name;
                data["needsSolve"] = !current->hasResult || (!stepped && !current->dynamicResult.completed);
                if (stepped) {
                    data["storageType"] = current->typeKey;
                    data["status"] = current->runtimeStatus;
                    data["completed"] = current->hasResult && current->runtimeStatus == "completed";
                    data["frameCount"] = int(current->drivenResult.steps.size());
                }
                return gt::ai::ToolResult{true, "驱动参数没有变化，保留已有结果。", data};
            }
            auto data=gt::ai::dynamic::summary(revised);
            data["name"]=revised.name;
            data["needsSolve"]=true;
            if (stepped) {
                const auto& legacy = current->drivenOptions;
                const auto reason = gt::ui::exportSteppedDrive(*model, revised);
                if (!reason.isEmpty() && (legacy.returnToStart || legacy.baseTaskId > 0 ||
                    !legacy.contactOptions.isEmpty() || revised.dynamicOptions.robotDynamics.contains("extraChambers")))
                    return gt::ai::toolError(reason, "incompatible_drive", true);
                data["storageType"] = revised.typeKey;
            }
            commitDriveTask(*current,std::move(revised));
            return gt::ai::ToolResult{true,"已更新驱动。原时程结果已清除，请重新求解。",data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("post.read_dynamic_results"),
         QStringLiteral("读取已有动力任务的状态、警告、实际断索和已保存帧位移峰值。给 subnodeId 可分页读位移及运行期广义节点平动速度、加速度 XYZ。"),
         gt::ai::toolSchema(R"JSON({"type":"object","required":["taskId"],"properties":{
            "taskId":{"type":"integer"},"subnodeId":{"type":"integer"},
            "offset":{"type":"integer"},"limit":{"type":"integer","description":"1..200，默认 20"}
         }})JSON")},
        [this](const QJsonObject& p) {
            const auto* task = findAnalysisTask(p.value("taskId").toInt());
            if (!task || task->typeKey != "dynamic" || !task->hasResult || task->staticResult.steps.empty())
                return gt::ai::toolError(QStringLiteral("没有可读的动力时程结果。"), "no_dynamic_result", false);
            const int node = p.value("subnodeId").toInt();
            const int start = p.contains("offset") ? p.value("offset").toInt(-1) : 0;
            const int limit = p.contains("limit") ? p.value("limit").toInt() : 20;
            if ((p.contains("subnodeId") && node <= 0) || start < 0 || start >= int(task->staticResult.steps.size())
                || limit < 1 || limit > 200)
                return gt::ai::toolError(QStringLiteral("请核对子节点编号和分页范围。"), "invalid_parameters", true);
            const auto data = gt::ai::dynamic::summary(*task, node, start, limit);
            if (node && data.value("samples").toArray().isEmpty())
                return gt::ai::toolError(QStringLiteral("该页没有目标子节点结果。"), "missing_subnode", true);
            return gt::ai::ToolResult{true, data.value("completed").toBool()
                ? QStringLiteral("已读取动力结果，峰值仅统计保存帧。")
                : QStringLiteral("仅部分结果，未成功完成动力时程。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("analysis.run_task"), QStringLiteral("运行分析任务。参数: taskId。成功时 data.resultSummary 给出控制值（静力/驱动：最大位移、最大拉力、最大压力、最大弯矩、最大应力及其对象；模态：前几阶频率；动力：已保存帧位移峰值、实际断索及告警），够用时不必再查询，明细用 post.*。"), gt::ai::toolSchema(R"JSON({"required":["taskId"],"properties":{"taskId":{"type":"integer"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (constructionSimulationRunning()) {
                return gt::ai::ToolResult{false, QStringLiteral("施工过程正在计算，请先停止施工模拟再运行主分析。"), {}};
            }
            const int taskId = parameters.value(QStringLiteral("taskId")).toInt();
            gt::analysis::AnalysisTask* task = findAnalysisTask(taskId);
            if (task == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("未找到任务。"), {}};
            }
            bool ok = false;
            if (task->typeKey == QStringLiteral("static")) {
                ok = executeStaticAnalysisTask(*task);
            } else if (task->typeKey == QStringLiteral("drivensimulation")) {
                ok = executeDrivenSimulationTask(*task);
            } else if (task->typeKey == QStringLiteral("modal")) {
                ok = executeModalAnalysisTask(*task);
            } else if (task->typeKey == "dynamic") {
                const auto& options = task->dynamicOptions;
                if (options.analysisType == "driven") {
                    const auto* model = analysisBaselineModel();
                    if (!model || !gt::ai::drives::hasCommands(*model, options))
                        return gt::ai::toolError(QStringLiteral("请先启用至少一条关节、索、充气或支座驱动。"), "missing_drive", true);
                }
                if (options.analysisType == "seismic" && options.groundMotions.empty())
                    return gt::ai::toolError(QStringLiteral("该地震任务没有地震记录，请先在动力分析中选择地震波。"), "missing_record", false);
                const QString gridError = gt::ai::dynamic::checkTimeGrid(options);
                if (!gridError.isEmpty()) return gt::ai::toolError(gridError, "invalid_time_grid", false);
                QString error;
                if (!startBackgroundDynamicAnalysisTask(*task, &error)) {
                    return gt::ai::toolError(error.isEmpty() ? QStringLiteral("无法启动动力任务。") : error,
                                             "dynamic_launch_failed", false, {{"taskId", taskId}});
                }
                // Keep the normal worker, progress and writeback path. The agent must not
                // continue its next model edit until this exact job has finished.
                const int jobId = backgroundSolveJobs_.back().jobId;
                const auto stop = backgroundSolveJobs_.back().stopRequested;
                QProgressDialog progress(QStringLiteral("正在计算动力时程…"), QStringLiteral("停止"), 0, 0, this);
                progress.setWindowModality(Qt::WindowModal);
                progress.setMinimumDuration(0);
                QEventLoop loop;
                QTimer timer;
                connect(&progress, &QProgressDialog::canceled, &loop, [stop]() { stop->store(true); });
                connect(&timer, &QTimer::timeout, &loop, [&]() {
                    if (aiStopRequested_) stop->store(true);
                    for (const auto& job : backgroundSolveJobs_) {
                        if (job.jobId != jobId) continue;
                        if (job.running) {
                            progress.setLabelText(job.statusText);
                            return;
                        }
                        break;
                    }
                    loop.quit();
                });
                timer.start(60);
                progress.show();
                loop.exec();
                progress.hide();
                task = findAnalysisTask(taskId);
                if (stop->load() || aiStopRequested_)
                    return gt::ai::toolError(QStringLiteral("动力计算已取消。"), "cancelled", false, {{"taskId",taskId}});
                ok = task && task->typeKey == "dynamic" && task->runtimeStatus == "completed"
                    && task->hasResult && task->dynamicResult.completed;
            } else {
                return gt::ai::ToolResult{false, QStringLiteral("不支持的任务类型。"), {}};
            }
            task = findAnalysisTask(taskId);
            if (task == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("任务执行后已不存在。"), {}};
            }
            QJsonObject data;
            data.insert(QStringLiteral("taskId"), task->id);
            data.insert(QStringLiteral("status"), task->runtimeStatus);
            data.insert(QStringLiteral("message"), task->runtimeMessage);
            data.insert(QStringLiteral("hasResult"), task->hasResult);
            if (task->typeKey == "dynamic") {
                data.insert("typeKey", task->typeKey);
                data.insert("resultSummary", gt::ai::dynamic::summary(*task));
                if (!ok) {
                    data.insert("nonConverged", task->hasResult);
                    return gt::ai::toolError(QStringLiteral("动力分析未完成。") + task->runtimeMessage,
                                             "dynamic_solve_failed", task->hasResult, data);
                }
            } else if (!ok) {
                data.insert(QStringLiteral("nonConverged"), true);
                data.insert(QStringLiteral("stopReason"), QStringLiteral("calculation_failed_or_not_converged"));
            } else if (task->hasResult && task->typeKey == QStringLiteral("modal")) {
                data.insert(QStringLiteral("resultSummary"), modalResultSummary(*task));
            } else if (task->hasResult) {
                const gt::ai::ToolResult summary = aiToolRegistry_.execute(
                    {QStringLiteral("post.summarize_result"),
                     QJsonObject{{QStringLiteral("taskId"), task->id}, {QStringLiteral("compact"), true}}});
                if (summary.ok) {
                    data.insert(QStringLiteral("resultSummary"), summary.data);
                }
            }
            return gt::ai::ToolResult{ok, ok ? QStringLiteral("分析任务已完成。") : QStringLiteral("分析任务未成功完成。"), data};
        });
}
