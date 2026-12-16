#include "MainWindow.h"
#include "AiDynamicAnalysis.h"

#include <QJsonArray>
#include <QJsonObject>

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

double residualNormOf(const gt::analysis::FormFindingResult& result) {
    return result.residual.size() > 0 || std::isfinite(result.convergenceResidualNorm)
               ? gt::analysis::convergenceResidualRmsNorm(result)
               : 0.0;
}

} // namespace

void MainWindow::registerAiDiagnosticTools() {
    aiToolRegistry_.registerTool(
        {QStringLiteral("diagnose.model_health"), QStringLiteral("检查当前模型的几何、材料、约束和荷载健康状态。参数: includeGeometry, includeMaterials, includeConstraints, includeLoads, limit?"), gt::ai::toolSchema(R"JSON({"properties":{"includeGeometry":{"type":"boolean"},"includeMaterials":{"type":"boolean"},"includeConstraints":{"type":"boolean"},"includeLoads":{"type":"boolean"},"limit":{"type":"integer"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            const bool includeGeometry = parameters.contains(QStringLiteral("includeGeometry"))
                                             ? parameters.value(QStringLiteral("includeGeometry")).toBool(true)
                                             : true;
            const bool includeMaterials = parameters.contains(QStringLiteral("includeMaterials"))
                                              ? parameters.value(QStringLiteral("includeMaterials")).toBool(true)
                                              : true;
            const bool includeConstraints = parameters.contains(QStringLiteral("includeConstraints"))
                                                ? parameters.value(QStringLiteral("includeConstraints")).toBool(true)
                                                : true;
            const bool includeLoads = parameters.contains(QStringLiteral("includeLoads"))
                                          ? parameters.value(QStringLiteral("includeLoads")).toBool(true)
                                          : true;
            const int limit = std::clamp(parameters.value(QStringLiteral("limit")).toInt(100), 1, 5000);
            QJsonArray issues;
            QJsonObject issueCounts;
            issueCounts.insert(QStringLiteral("error"), 0);
            issueCounts.insert(QStringLiteral("warning"), 0);
            int omitted = 0;
            auto addIssue = [&](const QString& severity,
                                const QString& kind,
                                const QString& objectType,
                                int objectId,
                                const QString& message) {
                issueCounts.insert(severity, issueCounts.value(severity).toInt() + 1);
                if (issues.size() >= limit) {
                    ++omitted;
                    return;
                }
                QJsonObject issue;
                issue.insert(QStringLiteral("severity"), severity);
                issue.insert(QStringLiteral("kind"), kind);
                issue.insert(QStringLiteral("objectType"), objectType);
                if (objectId > 0) {
                    issue.insert(QStringLiteral("objectId"), objectId);
                }
                issue.insert(QStringLiteral("message"), message);
                issues.push_back(issue);
            };
            auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };

            int subnodeCount = 0;
            for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
                subnodeCount += static_cast<int>(node.subnodes.size());
                if (includeGeometry && node.subnodes.empty()) {
                    addIssue(QStringLiteral("error"), QStringLiteral("empty_node"), QStringLiteral("generalizedNode"), node.id,
                             QStringLiteral("节点没有子节点。"));
                }
            }
            int lineCount = 0;
            int membraneCount = 0;
            if (includeGeometry || includeMaterials) {
                for (const gt::model::Element& element : guiModel_.elements()) {
                    const bool membrane = gt::model::isMembraneElement(element);
                    membrane ? ++membraneCount : ++lineCount;
                    const QString objectType = membrane ? QStringLiteral("membraneElement") : QStringLiteral("lineElement");
                    const int minSubnodes = membrane ? 3 : 2;
                    if (includeGeometry && static_cast<int>(element.subnodeIds.size()) < minSubnodes) {
                        addIssue(QStringLiteral("error"), QStringLiteral("insufficient_subnodes"), objectType, element.id,
                                 QStringLiteral("构件引用的子节点数量不足。"));
                    }
                    for (int subnodeId : element.subnodeIds) {
                        if (includeGeometry && guiModel_.findSubnode(subnodeId) == nullptr) {
                            addIssue(QStringLiteral("error"), QStringLiteral("missing_subnode"), objectType, element.id,
                                     QStringLiteral("构件引用了不存在的子节点 %1。").arg(subnodeId));
                        }
                    }
                    if (includeGeometry && membrane && !(guiModel_.membraneAreaPrecise(element.subnodeIds) > 0.0)) {
                        addIssue(QStringLiteral("error"), QStringLiteral("degenerate_membrane_area"), objectType, element.id,
                                 QStringLiteral("膜单元当前面积无效或接近 0。"));
                    }
                    if (includeGeometry && !membrane && !(guiModel_.sequenceLengthPrecise(element.subnodeIds) > 0.0)) {
                        addIssue(QStringLiteral("error"), QStringLiteral("degenerate_line_length"), objectType, element.id,
                                 QStringLiteral("索/杆当前长度无效或接近 0。"));
                    }
                    if (includeMaterials && membrane) {
                        if (!positive(element.elasticModulus) || !positive(element.thickness)) {
                            addIssue(QStringLiteral("error"), QStringLiteral("invalid_membrane_material"), objectType, element.id,
                                     QStringLiteral("膜弹性模量 E 和厚度 h 必须大于 0。"));
                        }
                    } else if (includeMaterials && element.analysisType == 1
                               && (!positive(element.stiffness) || !positive(element.restLength))) {
                        addIssue(QStringLiteral("error"), QStringLiteral("invalid_line_material"), objectType, element.id,
                                 QStringLiteral("type1 索/杆轴向刚度和原长必须大于 0。"));
                    }
                }
            }
            if (includeGeometry || includeMaterials) {
                for (const gt::model::BeamElement& beam : guiModel_.beamElements()) {
                    if (includeGeometry
                        && (guiModel_.findSubnode(beam.startSubnodeId) == nullptr
                            || guiModel_.findSubnode(beam.endSubnodeId) == nullptr)) {
                        addIssue(QStringLiteral("error"), QStringLiteral("missing_beam_endpoint"), QStringLiteral("beamElement"), beam.id,
                                 QStringLiteral("梁端点子节点引用无效。"));
                    }
                    if (includeMaterials && (!positive(beam.elasticModulus) || !positive(beam.area))) {
                        addIssue(QStringLiteral("error"), QStringLiteral("invalid_beam_material"), QStringLiteral("beamElement"), beam.id,
                                 QStringLiteral("梁弹性模量 E 和截面面积 A 必须大于 0。"));
                    }
                }
            }
            if (includeLoads) {
                auto loadGroupOk = [this](int groupId) { return groupId > 0 && guiModel_.findLoadGroup(groupId) != nullptr; };
                for (const gt::model::PointLoad& load : guiModel_.loads()) {
                    if (!loadGroupOk(load.groupId) || guiModel_.findSubnode(load.targetSubnodeId) == nullptr) {
                        addIssue(QStringLiteral("error"), QStringLiteral("invalid_point_load_target"), QStringLiteral("pointLoad"), load.id,
                                 QStringLiteral("点荷载荷载组或目标子节点无效。"));
                    }
                }
                for (const gt::model::InflationLoad& load : guiModel_.inflationLoads()) {
                    double volume = 0.0;
                    QString error;
                    if (!loadGroupOk(load.groupId)
                        || !guiModel_.inflationCavityVolume(load.targetMembraneElementIds, load.closureMode, &volume, &error)) {
                        addIssue(QStringLiteral("error"), QStringLiteral("invalid_inflation_cavity"), QStringLiteral("inflationLoad"), load.id,
                                 error.isEmpty() ? QStringLiteral("充气荷载气室无效。") : error);
                    }
                }
            }
            if (includeConstraints) {
                for (const gt::model::Constraint& constraint : guiModel_.constraints()) {
                    for (int subnodeId : constraint.subnodeIds) {
                        if (guiModel_.findSubnode(subnodeId) == nullptr) {
                            addIssue(QStringLiteral("error"), QStringLiteral("missing_constraint_subnode"), QStringLiteral("constraint"), constraint.id,
                                     QStringLiteral("约束引用了不存在的子节点 %1。").arg(subnodeId));
                        }
                    }
                }
            }

            QJsonObject counts;
            counts.insert(QStringLiteral("generalizedNodes"), static_cast<int>(guiModel_.generalizedNodes().size()));
            counts.insert(QStringLiteral("subnodes"), subnodeCount);
            counts.insert(QStringLiteral("lineElements"), lineCount);
            counts.insert(QStringLiteral("membraneElements"), membraneCount);
            counts.insert(QStringLiteral("beamElements"), static_cast<int>(guiModel_.beamElements().size()));
            counts.insert(QStringLiteral("inflationLoads"), static_cast<int>(guiModel_.inflationLoads().size()));
            const int errors = issueCounts.value(QStringLiteral("error")).toInt();
            const int warnings = issueCounts.value(QStringLiteral("warning")).toInt();
            QJsonObject data;
            data.insert(QStringLiteral("readOnly"), true);
            data.insert(QStringLiteral("healthy"), errors == 0);
            data.insert(QStringLiteral("status"), errors > 0 ? QStringLiteral("error") : (warnings > 0 ? QStringLiteral("warning") : QStringLiteral("ok")));
            data.insert(QStringLiteral("summary"), errors > 0
                                                ? QStringLiteral("模型健康检查发现 %1 个错误、%2 个警告。").arg(errors).arg(warnings)
                                                : QStringLiteral("模型健康检查未发现明显错误。"));
            data.insert(QStringLiteral("counts"), counts);
            data.insert(QStringLiteral("issueCounts"), issueCounts);
            data.insert(QStringLiteral("issues"), issues);
            data.insert(QStringLiteral("omittedIssueCount"), omitted);
            return gt::ai::ToolResult{true, QStringLiteral("模型健康检查已完成。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("diagnose.solve_failure"), QStringLiteral("诊断指定分析任务的求解失败或不收敛原因。参数: taskId，stepIndex 可选，includeResidualRanking, topN, includeHistoryTail?"), gt::ai::toolSchema(R"JSON({"required":["taskId"],"properties":{"taskId":{"type":"integer"},"stepIndex":{"type":"integer"},"includeResidualRanking":{"type":"boolean"},"topN":{"type":"integer"},"includeHistoryTail":{"type":"boolean"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            const int taskId = parameters.value(QStringLiteral("taskId")).toInt();
            const gt::analysis::AnalysisTask* task = findAnalysisTask(taskId);
            if (taskId <= 0 || task == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("未找到指定分析任务。"), {}};
            }

            if (task->typeKey == "dynamic") {
                auto data = gt::ai::dynamic::summary(*task);
                data.insert("residualRankingAvailable", false);
                if (!task->staticResult.steps.empty()) {
                    data.insert("lastSavedResidual", task->staticResult.steps.back().residualNorm);
                }
                return gt::ai::ToolResult{true, QStringLiteral("请核对积分进度、末帧时间与求解警告。动力任务不保存失败迭代的残差排名。"), data};
            }

            const bool includeResidualRanking = parameters.contains(QStringLiteral("includeResidualRanking"))
                                                    ? parameters.value(QStringLiteral("includeResidualRanking")).toBool(true)
                                                    : true;
            const int topN = std::clamp(parameters.value(QStringLiteral("topN")).toInt(20), 1, 200);
            const int historyTail = std::clamp(parameters.value(QStringLiteral("includeHistoryTail")).toInt(30), 0, 500);
            const int requestedStepIndex = parameters.value(QStringLiteral("stepIndex")).toInt(0);

            const gt::analysis::FormFindingResult* result = nullptr;
            QJsonObject step;
            if (task->typeKey == QStringLiteral("static")) {
                if (!task->staticResult.steps.empty()) {
                    const gt::analysis::AnalysisTask::StaticStepResult* selected = nullptr;
                    if (requestedStepIndex > 0) {
                        for (const auto& candidate : task->staticResult.steps) {
                            if (candidate.index == requestedStepIndex) {
                                selected = &candidate;
                                break;
                            }
                        }
                    }
                    if (selected == nullptr) {
                        selected = &task->staticResult.steps.back();
                        for (const auto& candidate : task->staticResult.steps) {
                            if (!candidate.success) {
                                selected = &candidate;
                                break;
                            }
                        }
                    }
                    result = &selected->formFindingResult;
                    step.insert(QStringLiteral("stepIndex"), selected->index);
                    step.insert(QStringLiteral("loadFactor"), selected->loadFactor);
                    step.insert(QStringLiteral("success"), selected->success);
                    step.insert(QStringLiteral("message"), selected->message);
                    step.insert(QStringLiteral("residualNorm"), selected->residualNorm);
                    step.insert(QStringLiteral("exitFlag"), selected->exitFlag);
                } else if (task->hasResult) {
                    result = &task->result;
                    step.insert(QStringLiteral("stepIndex"), 0);
                    step.insert(QStringLiteral("success"), task->runtimeStatus == QStringLiteral("completed"));
                    step.insert(QStringLiteral("message"), task->runtimeMessage);
                    step.insert(QStringLiteral("residualNorm"), residualNormOf(task->result));
                    step.insert(QStringLiteral("exitFlag"), task->result.exitFlag);
                }
            } else if (task->typeKey == QStringLiteral("drivensimulation")) {
                if (!task->drivenResult.steps.empty()) {
                    const gt::analysis::DrivenSimulationStepResult* selected = nullptr;
                    if (requestedStepIndex > 0) {
                        for (const auto& candidate : task->drivenResult.steps) {
                            if (candidate.index == requestedStepIndex) {
                                selected = &candidate;
                                break;
                            }
                        }
                    }
                    if (selected == nullptr) {
                        selected = &task->drivenResult.steps.back();
                        for (const auto& candidate : task->drivenResult.steps) {
                            if (!candidate.success) {
                                selected = &candidate;
                                break;
                            }
                        }
                    }
                    result = &selected->formFindingResult;
                    step.insert(QStringLiteral("stepIndex"), selected->index);
                    step.insert(QStringLiteral("targetLength"), selected->targetLength);
                    step.insert(QStringLiteral("targetDelta"), selected->targetDelta);
                    step.insert(QStringLiteral("success"), selected->success);
                    step.insert(QStringLiteral("message"), selected->message);
                    step.insert(QStringLiteral("residualNorm"), selected->residualNorm);
                    step.insert(QStringLiteral("exitFlag"), selected->exitFlag);
                }
            } else if (task->typeKey == QStringLiteral("modal")) {
                QJsonObject data;
                data.insert(QStringLiteral("taskId"), task->id);
                data.insert(QStringLiteral("taskName"), task->name);
                data.insert(QStringLiteral("typeKey"), task->typeKey);
                data.insert(QStringLiteral("runtimeStatus"), task->runtimeStatus);
                data.insert(QStringLiteral("runtimeMessage"), task->runtimeMessage);
                data.insert(QStringLiteral("hasResult"), task->hasResult);
                data.insert(QStringLiteral("converged"), task->modalResult.converged);
                data.insert(QStringLiteral("modeCount"), task->modalResult.modeCount);
                data.insert(QStringLiteral("dofNumber"), task->modalResult.dofNumber);
                data.insert(QStringLiteral("constraintNumber"), task->modalResult.constraintNumber);
                QJsonArray warnings;
                for (const QString& warning : task->modalResult.warnings) {
                    warnings.push_back(warning);
                }
                data.insert(QStringLiteral("warnings"), warnings);
                data.insert(QStringLiteral("recommendedNextTool"), QStringLiteral("diagnose.model_health"));
                return gt::ai::ToolResult{true, QStringLiteral("模态任务诊断信息已返回。"), data};
            }

            if (result == nullptr) {
                QJsonObject data;
                data.insert(QStringLiteral("taskId"), task->id);
                data.insert(QStringLiteral("taskName"), task->name);
                data.insert(QStringLiteral("typeKey"), task->typeKey);
                data.insert(QStringLiteral("runtimeStatus"), task->runtimeStatus);
                data.insert(QStringLiteral("runtimeMessage"), task->runtimeMessage);
                data.insert(QStringLiteral("hasResult"), task->hasResult);
                data.insert(QStringLiteral("recommendedNextTool"), QStringLiteral("diagnose.model_health"));
                return gt::ai::ToolResult{false, QStringLiteral("该任务没有可诊断的求解结果。"), data};
            }

            QJsonObject solverOutput;
            solverOutput.insert(QStringLiteral("iterations"), result->output.iterations);
            solverOutput.insert(QStringLiteral("functionEvaluations"), result->output.functionEvaluations);
            solverOutput.insert(QStringLiteral("lambda"), result->output.lambda);
            solverOutput.insert(QStringLiteral("algorithm"), result->output.algorithm);
            solverOutput.insert(QStringLiteral("linearSolveMethod"), result->output.linearSolveMethod);
            solverOutput.insert(QStringLiteral("linearSolveCholCount"), result->output.linearSolveCholCount);
            solverOutput.insert(QStringLiteral("linearSolveLdltCount"), result->output.linearSolveLdltCount);
            solverOutput.insert(QStringLiteral("linearSolveSvdCount"), result->output.linearSolveSvdCount);
            solverOutput.insert(QStringLiteral("linearSolveLltCount"), result->output.linearSolveLltCount);
            solverOutput.insert(QStringLiteral("residualEvalTimeMs"), result->output.residualEvalTimeMs);
            solverOutput.insert(QStringLiteral("jacobianEvalTimeMs"), result->output.jacobianEvalTimeMs);
            solverOutput.insert(QStringLiteral("normalEquationTimeMs"), result->output.normalEquationTimeMs);
            solverOutput.insert(QStringLiteral("linearSolveTimeMs"), result->output.linearSolveTimeMs);

            QJsonArray history;
            const int historyBegin = std::max(0, static_cast<int>(result->output.history.size()) - historyTail);
            for (int idx = historyBegin; idx < static_cast<int>(result->output.history.size()); ++idx) {
                const gt::analysis::FormFindingIteration& iteration =
                    result->output.history[static_cast<std::size_t>(idx)];
                QJsonObject item;
                item.insert(QStringLiteral("iteration"), iteration.iteration);
                item.insert(QStringLiteral("residualNorm"), iteration.residualNorm);
                item.insert(QStringLiteral("lambda"), iteration.lambda);
                item.insert(QStringLiteral("stepNorm"), iteration.stepNorm);
                item.insert(QStringLiteral("accepted"), iteration.accepted);
                if (std::isfinite(iteration.lmxGradientShift)) {
                    item.insert(QStringLiteral("lmxGradientShift"), iteration.lmxGradientShift);
                }
                history.push_back(item);
            }

            QJsonArray residualRanking;
            if (includeResidualRanking && result->residual.size() > 0) {
                std::vector<std::pair<double, int>> ranked;
                ranked.reserve(static_cast<std::size_t>(result->residual.size()));
                for (int row = 0; row < result->residual.size(); ++row) {
                    const double value = result->residual(row);
                    if (std::isfinite(value)) {
                        ranked.emplace_back(std::abs(value), row);
                    }
                }
                std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) {
                    return a.first > b.first;
                });
                const int count = std::min(topN, static_cast<int>(ranked.size()));
                for (int idx = 0; idx < count; ++idx) {
                    const int row = ranked[static_cast<std::size_t>(idx)].second;
                    QJsonObject item;
                    item.insert(QStringLiteral("row"), row);
                    item.insert(QStringLiteral("value"), result->residual(row));
                    item.insert(QStringLiteral("absValue"), ranked[static_cast<std::size_t>(idx)].first);
                    if (row < result->dofNumber) {
                        const int solverNodeId = row / 3;
                        const int componentIndex = row % 3;
                        item.insert(QStringLiteral("rowKind"), QStringLiteral("equilibrium"));
                        item.insert(QStringLiteral("solverNodeId"), solverNodeId);
                        item.insert(QStringLiteral("component"),
                                    componentIndex == 0 ? QStringLiteral("x")
                                                        : (componentIndex == 1 ? QStringLiteral("y") : QStringLiteral("z")));
                        if (solverNodeId >= 0
                            && solverNodeId < static_cast<int>(result->tables.solverNodeToSubnodeId.size())) {
                            item.insert(QStringLiteral("subnodeId"),
                                        result->tables.solverNodeToSubnodeId[static_cast<std::size_t>(solverNodeId)]);
                        }
                    } else if (row < result->dofNumber + result->constraintNumber) {
                        item.insert(QStringLiteral("rowKind"), QStringLiteral("constraint"));
                        item.insert(QStringLiteral("constraintRow"), row - result->dofNumber);
                    } else {
                        item.insert(QStringLiteral("rowKind"), QStringLiteral("extra"));
                    }
                    residualRanking.push_back(item);
                }
            }

            const double finalResidualNorm = residualNormOf(*result);
            QJsonObject data;
            data.insert(QStringLiteral("taskId"), task->id);
            data.insert(QStringLiteral("taskName"), task->name);
            data.insert(QStringLiteral("typeKey"), task->typeKey);
            data.insert(QStringLiteral("runtimeStatus"), task->runtimeStatus);
            data.insert(QStringLiteral("runtimeMessage"), task->runtimeMessage);
            data.insert(QStringLiteral("hasResult"), task->hasResult);
            data.insert(QStringLiteral("selectedStep"), step);
            data.insert(QStringLiteral("exitFlag"), result->exitFlag);
            data.insert(QStringLiteral("residualNorm"), finalResidualNorm);
            data.insert(QStringLiteral("dofNumber"), result->dofNumber);
            data.insert(QStringLiteral("constraintNumber"), result->constraintNumber);
            data.insert(QStringLiteral("unknownNumber"), result->unknownNumber);
            data.insert(QStringLiteral("derivativeBackend"), result->derivativeBackend);
            data.insert(QStringLiteral("initialGuessSource"), result->initialGuessSource);
            data.insert(QStringLiteral("solverOutput"), solverOutput);
            data.insert(QStringLiteral("residualHistory"), history);
            data.insert(QStringLiteral("residualRanking"), residualRanking);
            data.insert(QStringLiteral("nonConverged"),
                        task->runtimeStatus == QStringLiteral("failed")
                            || result->exitFlag <= 0
                            || !std::isfinite(finalResidualNorm));
            data.insert(QStringLiteral("recommendedNextTool"), QStringLiteral("diagnose.model_health"));
            return gt::ai::ToolResult{true, QStringLiteral("求解诊断信息已返回。"), data};
        });

}
