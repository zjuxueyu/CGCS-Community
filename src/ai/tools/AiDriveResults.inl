// Included inside MainWindow::registerAiAnalysisTools. Both editors publish
// a complete task only after validation. Never retain frames or viewport
// caches that correspond to a different command.
const auto commitDriveTask = [this](gt::analysis::AnalysisTask& current,
                                    gt::analysis::AnalysisTask&& revised) {
    revised.runtimeStatus = "pending";
    revised.runtimeMessage.clear();
    revised.hasResult = false;
    revised.result = {};
    revised.resultModel.clear();
    revised.staticResult = {};
    revised.dynamicResult = {};
    revised.drivenResult = {};
    revised.modalResult = {};
    revised.globalStabilityResult = {};
    revised.staticResult.responseCurveConfig = current.staticResult.responseCurveConfig;
    revised.drivenResult.responseCurveConfig = current.drivenResult.responseCurveConfig;
    if (selectedAnalysisTask() == &current) {
        stopDrivenAnimation();
        drivenAnimationStepIndex_ = staticAnimationStepIndex_ = -1;
    }
    clearAnalysisPreviewCache();
    current = std::move(revised);
    refreshTaskTreeView();
    refreshSceneModelBindings();
    updateTopSolverControls();
    markProjectDirty();
};

const auto driveResultsSchema = gt::ai::toolSchema(R"JSON({"type":"object","required":["taskId"],"properties":{
       "taskId":{"type":"integer","minimum":1},"jointId":{"type":"integer","minimum":1},
       "axis":{"type":"string","enum":["rotation","translation","x","y","z"]},
       "offset":{"type":"integer","minimum":0,"description":"从 0 起的轴或样本序号"},
       "limit":{"type":"integer","minimum":1,"maximum":100,"description":"轴默认 8、最多 20，样本默认 20、最多 100"}
     }})JSON");
aiToolRegistry_.registerTool(
    {"post.read_drive_results",
     QStringLiteral("读取动力任务已保存的关节时程。只给 taskId 分页读各轴统计，同时给 jointId 和 axis 分页读该轴七列 SI 样本。"
                    "统计覆盖该轴全部保存帧，正负机械功按线性功率过零分段积分。nextOffset 为空表示末页。"),
     driveResultsSchema},
    [this, driveResultsSchema](const QJsonObject& p) {
        const auto fieldError = gt::ai::dynamic::checkFields(p, driveResultsSchema);
        if (!fieldError.isEmpty())
            return gt::ai::toolError(fieldError, "invalid_parameters", true);
        const auto* task = findAnalysisTask(p.value("taskId").toInt());
        if (!task || task->typeKey != "dynamic" || !task->hasResult || task->dynamicResult.motorHistory.empty())
            return gt::ai::toolError(QStringLiteral("任务没有已保存的关节时程。请先启用驱动并求解。"),
                                     "no_drive_result", false);
        const auto& result = task->dynamicResult;
        const auto& histories = result.motorHistory;
        const bool detail = p.contains("jointId") || p.contains("axis");
        const int jointId = p.value("jointId").toInt();
        const QString axis = p.value("axis").toString();
        const int offset = p.contains("offset") ? p.value("offset").toInt(-1) : 0;
        const int limit = p.contains("limit") ? p.value("limit").toInt() : (detail ? 20 : 8);
        if ((detail && (jointId <= 0 || axis.isEmpty())) || offset < 0 || limit < 1 || limit > (detail ? 100 : 20))
            return gt::ai::toolError(QStringLiteral("请同时指定 jointId 与 axis，并检查 offset 和 limit。"),
                                     "invalid_parameters", true);
        const auto found = std::find_if(histories.begin(), histories.end(), [&](const auto& h) {
            return h.jointId == jointId && h.axis == axis;
        });
        if (detail && found == histories.end())
            return gt::ai::toolError(QStringLiteral("结果中没有该关节轴。只给 taskId 可查看已保存的轴。"),
                                     "missing_drive_axis", true);
        const int total = int(detail ? found->samples.size() : histories.size());
        if (offset >= total)
            return gt::ai::toolError(QStringLiteral("分页起点超出已保存的数据范围。"), "invalid_parameters", true,
                                     {{"total", total}});

        // Use the saved motor snapshot, never the current editable model.
        const auto summary = [&](const gt::model::MotorHistory& h) {
            QString mode = h.mode;
            if (mode.isEmpty()) {
                if (const auto* joint = task->staticResult.referenceModel.findConstraint(h.jointId))
                    for (const auto& m : joint->motors)
                        if (m.axis == h.axis)
                            mode = m.mode;
            }
            const bool linear = h.axis == "translation";
            QJsonObject item{{"jointId", h.jointId}, {"name", h.name.left(80)}, {"axis", h.axis},
                             {"mode", mode}, {"sampleCount", int(h.samples.size())},
                             {"positionUnit", linear ? "m" : "rad"}, {"speedUnit", linear ? "m/s" : "rad/s"},
                             {"effortUnit", linear ? "N" : "N*m"}, {"powerUnit", "W"}, {"workUnit", "J"}};
            if (h.samples.empty())
                return item;
            double positive = 0., negative = 0., maxPosition = 0., maxSpeed = 0., maxEffort = 0., maxPower = 0.;
            double positionError = 0., speedError = 0., powerDifference = 0.;
            int effortHits = 0, powerHits = 0, speedHits = 0;
            const auto atLimit = [](double value, double cap) {
                return cap > 0. && std::abs(value) >= (1. - 1.e-8) * cap;
            };
            // Match DynamicResponseCurveDialog. Split at the zero of the
            // piecewise-linear power curve so braking is counted separately.
            for (size_t i = 0; i < h.samples.size(); ++i) {
                const auto& r = h.samples[i];
                if (i > 0 && r[0] > h.samples[i - 1][0]) {
                    const auto& prev = h.samples[i - 1];
                    const double half = .5 * (r[0] - prev[0]);
                    const double lo = std::min(prev[6], r[6]), hi = std::max(prev[6], r[6]);
                    if (lo >= 0.)
                        positive += half * (lo + hi);
                    else if (hi <= 0.)
                        negative += half * (lo + hi);
                    else {
                        positive += half * hi * (hi / (hi - lo));
                        negative += half * lo * (-lo / (hi - lo));
                    }
                }
                maxPosition = std::max(maxPosition, std::abs(r[2]));
                maxSpeed = std::max(maxSpeed, std::abs(r[4]));
                maxEffort = std::max(maxEffort, std::abs(r[5]));
                maxPower = std::max(maxPower, std::abs(r[6]));
                effortHits += atLimit(r[5], h.effortLimit);
                powerHits += atLimit(r[6], h.powerLimit);
                speedHits += atLimit(r[4], h.speedLimit);
                if (mode == "ideal" || mode == "position")
                    positionError = std::max(positionError, std::abs(r[1] - r[2]));
                if (mode == "ideal" || mode == "position" || mode == "velocity")
                    speedError = std::max(speedError, std::abs(r[3] - r[4]));
                if (mode == "power")
                    powerDifference = std::max(powerDifference, std::abs(r[1] - r[6]));
            }
            item["firstTime"] = h.samples.front()[0];
            item["lastTime"] = h.samples.back()[0];
            item["finalPosition"] = h.samples.back()[2];
            item["finalSpeed"] = h.samples.back()[4];
            item["peakAbsPosition"] = maxPosition;
            item["peakAbsSpeed"] = maxSpeed;
            item["peakAbsEffort"] = maxEffort;
            item["peakAbsPower"] = maxPower;
            item["effortLimit"] = h.effortLimit;
            item["powerLimit"] = h.powerLimit;
            item["speedLimit"] = h.speedLimit;
            item["effortLimitHits"] = effortHits;
            item["powerLimitHits"] = powerHits;
            item["speedLimitHits"] = speedHits;
            item["positiveWork"] = positive;
            item["negativeWork"] = negative;
            item["netWork"] = positive + negative;
            if (mode == "ideal" || mode == "position") {
                item["maxAbsPositionError"] = positionError;
                item["finalTargetPosition"] = h.samples.back()[1];
            }
            if (mode == "ideal" || mode == "position" || mode == "velocity") {
                item["maxAbsSpeedError"] = speedError;
                item["finalTargetSpeed"] = h.samples.back()[3];
            }
            if (mode == "power") {
                item["finalSignedPowerCommand"] = h.samples.back()[1];
                item["maxAbsPowerDifference"] = powerDifference;
            }
            return item;
        };

        QJsonObject data{{"taskId", task->id}, {"completed", result.completed}, {"axisCount", int(histories.size())},
                         {"offset", offset}, {"total", total}, {"timeUnit", "s"},
                         {"statisticsBasis", "all stored samples per axis; zero limits are not enforced"}};
        QJsonArray page;
        const int count = std::min(total - offset, limit);
        if (detail) {
            const auto stats = summary(*found);
            const auto mode = stats.value("mode").toString();
            const bool motion = mode == "ideal" || mode == "position";
            data["summary"] = stats;
            data["columns"] = QJsonArray{"time", mode == "power" ? "signedPowerCommand" :
                                                   motion ? "targetPosition" : "unusedPosition",
                                         "position", motion || mode == "velocity" ? "targetSpeed" : "unusedSpeed",
                                         "speed", "effort", "power"};
            for (int i = 0; i < count; ++i) {
                QJsonArray sample;
                for (double value : found->samples[offset + i])
                    sample.append(value);
                page.append(sample);
            }
            data["samples"] = page;
        } else {
            qsizetype bytes = 0;
            for (int i = 0; i < count; ++i) {
                const auto stats = summary(histories[offset + i]);
                bytes += QJsonDocument(stats).toJson(QJsonDocument::Compact).size();
                if (bytes > 20000 && !page.isEmpty())
                    break;
                page.append(stats);
            }
            data["axes"] = page;
        }
        const int next = offset + int(page.size());
        data["nextOffset"] = next < total ? QJsonValue(next) : QJsonValue(QJsonValue::Null);
        return gt::ai::ToolResult{true, result.completed ? QStringLiteral("已读取保存帧的关节驱动结果。")
                                                        : QStringLiteral("动力时程未完成，返回已保存部分。"), data};
    });

const auto optimizeDriveSchema = gt::ai::toolSchema(R"JSON({
    "type":"object","required":["taskId","jointId","axis","objective","target"],
    "properties":{
        "taskId":{"type":"integer","minimum":1},
        "jointId":{"type":"integer","minimum":1,"description":"主轴的运动副编号"},
        "axis":{"type":"string","enum":["rotation","translation","x","y","z"]},
        "linkedJoints":{"type":"array","items":{"type":"integer","minimum":1},
            "description":"同步缩放的其他关节编号，轴名相同，不重复主轴"},
        "objective":{"type":"string","enum":["joint","height"],"description":"主轴位置或刚体参考点质量加权高度"},
        "target":{"type":"number","description":"目标时刻，单位 s，位于一个时间步至总时长之间"},
        "goal":{"type":"number","description":"指定则匹配目标值（rad 或 m），省略则最大化"},
        "lower":{"type":"number","minimum":-10000,"maximum":1,"default":0.5},
        "upper":{"type":"number","minimum":1,"maximum":10000,"default":1.5},
        "budget":{"type":"integer","minimum":3,"maximum":1000,"default":7},
        "apply":{"type":"boolean","default":true,"description":"false 只试算，默认应用并在指令改变后清除旧结果"}
    }
})JSON");
aiToolRegistry_.registerTool(
    {"analysis.optimize_drives",
     QStringLiteral("使用原生动力时程同步优化一组关节指令的幅值。使用当前构形起步。apply=false 只试算。"
                    "应用后若 needsSolve=true，调用 analysis.run_task 生成新的时程。"),
     optimizeDriveSchema},
    [this, commitDriveTask, optimizeDriveSchema](const QJsonObject& p) {
        const auto invalid = [](const QString& reason) {
            return gt::ai::toolError(reason, "invalid_parameters", true);
        };
        const auto fieldError = gt::ai::dynamic::checkFields(p, optimizeDriveSchema);
        if (!fieldError.isEmpty())
            return invalid(fieldError);
        const int id = p.value("taskId").toInt();
        const auto* source = findAnalysisTask(id);
        if (!source || source->typeKey != "dynamic" || source->dynamicOptions.analysisType != "driven" ||
            !source->dynamicOptions.useJointMotors)
            return invalid(QStringLiteral("请指定已启用关节驱动的动力时程任务。"));
        if (source->runtimeStatus == "running" || constructionSimulationRunning())
            return gt::ai::toolError(QStringLiteral("正在计算，请等待任务完成。"), "task_busy", false);
        const auto gridError = gt::ai::dynamic::checkTimeGrid(source->dynamicOptions);
        if (!gridError.isEmpty())
            return invalid(gridError);
        const auto* baseline = analysisBaselineModel();
        if (!baseline)
            return gt::ai::toolError(QStringLiteral("当前没有分析模型。"), "no_model", false);
        auto request = p;
        if (!request.contains("budget")) request.insert("budget", 7);
        if (!request.contains("lower")) request.insert("lower", .5);
        if (!request.contains("upper")) request.insert("upper", 1.5);
        const int budget = request.value("budget").toInt();
        const auto lower = request.value("lower").toDouble(), upper = request.value("upper").toDouble();
        if (budget < 3 || budget > 1000 || lower < -1.e4 || lower > 1. || upper < 1. || upper > 1.e4)
            return invalid(QStringLiteral("试算次数为 3 到 1000，倍率范围须包含 1 且位于 ±10000 以内。"));
        if ((p.contains("apply") && !p.value("apply").isBool()) ||
            (p.contains("linkedJoints") && !p.value("linkedJoints").isArray()))
            return invalid(QStringLiteral("apply 须为布尔值，linkedJoints 须为关节编号数组。"));
        std::vector<int> selectedIds{p.value("jointId").toInt()};
        if (selectedIds.front() <= 0)
            return invalid(QStringLiteral("请指定主轴的运动副编号。"));
        for (const auto& entry : p.value("linkedJoints").toArray()) {
            const int linked = entry.toInt();
            if (linked <= 0 || std::find(selectedIds.begin(), selectedIds.end(), linked) != selectedIds.end())
                return invalid(QStringLiteral("同步关节编号必须为正，且不能与主轴或其他编号重复。"));
            selectedIds.push_back(linked);
        }
        const bool apply = p.value("apply").toBool(true);
        const auto cancelled = [id] {
            return gt::ai::toolError(QStringLiteral("已取消关节驱动优化，任务保持原样。"), "cancelled", false,
                                     {{"taskId", id}});
        };
        if (aiStopRequested_)
            return cancelled();

        // Keep the live model, result frames and GUI entirely out of the
        // search. Do not reuse pointers into a task list across the event loop.
        const auto project = currentProjectPath_;
        const auto modelVersion = modellingModelVersion_;
        const auto designVersion = designedModelSourceVersion_;
        const auto originalConfig = source->dynamicOptions.robotDynamics;
        const auto originalStatus = source->runtimeStatus;
        const bool hadResult = source->hasResult;
        auto trial = gt::analysis::makeDynamicTask(id, source->name);
        trial.options = source->options;
        trial.drivenOptions = source->drivenOptions;
        trial.modalOptions = source->modalOptions;
        trial.globalStabilityOptions = source->globalStabilityOptions;
        trial.dynamicOptions = source->dynamicOptions;
        double scale = 1.;
        QString report;
        std::atomic_bool stop{false};
        try {
            QProgressDialog progress(QStringLiteral("正在优化关节驱动…"), QStringLiteral("停止"), 0, 0, this);
            progress.setWindowModality(Qt::WindowModal);
            progress.setMinimumDuration(0);
            QEventLoop loop;
            QTimer timer;
            auto worker = std::async(std::launch::async, [model = *baseline, &trial, &request, &scale, &stop] {
                return gt::analysis::optimizeMotorDrive(model, trial, request, scale, &stop);
            });
            connect(&progress, &QProgressDialog::canceled, &loop, [&] { stop.store(true); });
            connect(&timer, &QTimer::timeout, &loop, [&] {
                if (aiStopRequested_ || progress.wasCanceled())
                    stop.store(true);
                if (worker.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
                    loop.quit();
            });
            timer.start(50);
            progress.show();
            loop.exec();
            timer.stop();
            if (worker.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready ||
                aiStopRequested_ || progress.wasCanceled())
                stop.store(true);
            progress.hide();
            report = worker.get();
        } catch (const std::exception& e) {
            if (stop.load() || aiStopRequested_)
                return cancelled();
            return gt::ai::toolError(QStringLiteral("驱动优化未应用。") + QString::fromUtf8(e.what()).left(1000),
                                     "optimization_failed", true, {{"taskId", id}});
        }
        if (stop.load() || aiStopRequested_)
            return cancelled();
        auto* current = findAnalysisTask(id);
        if (!current || current->typeKey != "dynamic" || current->runtimeStatus != originalStatus ||
            current->hasResult != hadResult || current->name != trial.name ||
            current->dynamicOptions.analysisType != "driven" || !current->dynamicOptions.useJointMotors ||
            current->dynamicOptions.robotDynamics != originalConfig ||
            current->dynamicOptions.timeStep != trial.dynamicOptions.timeStep ||
            current->dynamicOptions.totalTime != trial.dynamicOptions.totalTime ||
            currentProjectPath_ != project || analysisBaselineModel() != baseline ||
            modellingModelVersion_ != modelVersion || designedModelSourceVersion_ != designVersion)
            return gt::ai::toolError(QStringLiteral("试算期间模型或任务发生变化，未写入结果。"),
                                     "task_changed", false, {{"taskId", id}});
        const bool needsSolve = !hadResult || !current->dynamicResult.completed;
        const bool changed = apply && originalConfig != trial.dynamicOptions.robotDynamics;
        if (changed)
            commitDriveTask(*current, std::move(trial));
        const bool truncated = report.size() > 6000;
        const auto excerpt = truncated ? report.left(5500) + "\n…\n" + report.right(450) : report;
        QJsonObject data{{"taskId", id}, {"scale", scale}, {"applied", apply}, {"changed", changed},
                         {"needsSolve", changed || needsSolve},
                         {"trialCount", int(report.count("Trial "))}, {"report", excerpt},
                         {"reportTruncated", truncated}};
        return gt::ai::ToolResult{true,
            !apply ? QStringLiteral("试算完成，未修改任务。") :
            changed ? QStringLiteral("已更新关节指令并清除旧结果，请重新求解任务。") :
                      QStringLiteral("最优候选保留原指令，已有结果未改变。"), data};
    });
