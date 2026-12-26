// Included by MainWindow::registerAiAnalysisTools. The command line operates
// on a snapshot. No source path or output path is accepted from the agent.
const auto cableJumpSchema = gt::ai::toolSchema(R"JSON({
    "type":"object","properties":{
        "taskId":{"type":"integer","minimum":1,"description":"当前工程中从当前构形起步的索长驱动动力任务"},
        "example":{"type":"boolean","description":"true 使用内置 Jump.cgcs，与 taskId 二选一"},
        "targetTime":{"type":"number","default":0.355,"description":"目标时刻，单位 s，位于一个时间步至总时长之间"},
        "iterations":{"type":"integer","minimum":0,"maximum":12,"default":0,"description":"0 只求解，1 至 12 优化各索收放幅值"}
    }
})JSON");
aiToolRegistry_.registerTool(
    {"analysis.optimize_cable_jump",
     QStringLiteral("用原生动力时程求解索长驱动跳跃，或优化目标时刻刚体参考点的质量加权竖向位移。"
                    "指定 taskId 或 example=true。结果另存为独立工程 resultProject，不更改当前工程。"),
     cableJumpSchema},
    [this, cableJumpSchema](const QJsonObject& p) {
        const auto invalid = [](const QString& message) {
            return gt::ai::toolError(message, "invalid_parameters", true);
        };
        const auto error = gt::ai::dynamic::checkFields(p, cableJumpSchema);
        if (!error.isEmpty())
            return invalid(error);
        const bool example = p.value("example").toBool();
        const int id = p.value("taskId").toInt();
        const int iterations = p.value("iterations").toInt();
        const double target = p.value("targetTime").toDouble(.355);
        if (example == p.contains("taskId") || (!example && id <= 0))
            return invalid(QStringLiteral("请指定有效 taskId 或 example=true，不能同时指定两种来源。"));
        if (target <= 0. || iterations < 0 || iterations > 12)
            return invalid(QStringLiteral("目标时刻须为正，优化迭代数为 0 至 12。"));
        const auto cancelled = [] {
            return gt::ai::toolError(QStringLiteral("已停止索驱动求解，未保存结果。"), "cancelled", false);
        };
        if (aiStopRequested_)
            return cancelled();

        QTemporaryDir temp;
        const QDir bin(QCoreApplication::applicationDirPath());
        const auto executable = bin.filePath("cgcs.exe");
        if (!temp.isValid() || !QFileInfo(executable).isFile())
            return gt::ai::toolError(QStringLiteral("无法创建临时目录或缺少 cgcs.exe。"), "solver_unavailable", false);
        QString input = bin.filePath("tools/robotics/Jump.cgcs");
        if (!example) {
            const auto* task = findAnalysisTask(id);
            if (!task || task->typeKey != "dynamic" || task->dynamicOptions.analysisType != "driven" ||
                task->dynamicOptions.cableDrives.empty() || !task->dynamicOptions.startFromCurrentState)
                return invalid(QStringLiteral("请指定从当前构形起步、包含索长驱动的动力任务。"));
            if (task->runtimeStatus == "running" || constructionSimulationRunning())
                return gt::ai::toolError(QStringLiteral("正在计算，请等待任务完成。"), "task_busy", false);
            const auto& options = task->dynamicOptions;
            if (iterations > 0 && (options.rigidBodyContact ||
                    (options.contactStickSlip && (options.frictionMu > 0. || options.staticFrictionMu > 0.))))
                return invalid(QStringLiteral("索长梯度暂不支持刚体表面碰撞及静动摩擦历史。如需保留这些接触设置，可传 iterations=0 仅复算。"));
            const auto gridError = gt::ai::dynamic::checkTimeGrid(options);
            if (!gridError.isEmpty())
                return invalid(gridError);
            if (target < options.timeStep || target > options.totalTime)
                return invalid(QStringLiteral("目标时刻必须在任务步长和总时长之间。"));
            const auto* model = analysisBaselineModel();
            if (!model)
                return gt::ai::toolError(QStringLiteral("当前没有分析模型。"), "no_model", false);

            // --cable-jump selects the first driven task. Export only the
            // requested inputs, including unsaved edits, without old results.
            gt::io::ProjectWorkspace snapshot;
            snapshot.modellingModel = *model;
            auto selected = gt::analysis::makeDynamicTask(id, task->name);
            selected.options = task->options;
            selected.dynamicOptions = options;
            snapshot.analysisTaskState.tasks.push_back(std::move(selected));
            input = temp.filePath("input.cgcs");
            QString reason;
            if (!gt::io::ProjectFileService::saveProjectWorkspace(input, snapshot, &reason))
                return gt::ai::toolError(reason, "snapshot_failed", false);
        } else if (!QFileInfo(input).isFile()) {
            return gt::ai::toolError(QStringLiteral("缺少内置示例 Jump.cgcs。"), "example_unavailable", false);
        }

        QProgressDialog progress(QStringLiteral("正在求解索长驱动跳跃…"), QStringLiteral("停止"), 0, 0, this);
        progress.setWindowModality(Qt::WindowModal);
        progress.setMinimumDuration(0);
        QProcess worker;
        worker.setWorkingDirectory(temp.path());
        worker.setProcessChannelMode(QProcess::MergedChannels);
        const auto result = temp.filePath("CableJump.cgcs");
        QEventLoop loop;
        QTimer poll;
        bool stopped = false;
        connect(&progress, &QProgressDialog::canceled, &loop, [&] { stopped = true; });
        connect(&poll, &QTimer::timeout, &loop, [&] {
            stopped = stopped || aiStopRequested_ || progress.wasCanceled();
            if (worker.state() == QProcess::NotRunning)
                loop.quit();
            else if (stopped)
                worker.kill();
        });
        worker.start(executable, {"--cable-jump", input, result, QString::number(target, 'g', 17),
                                  QString::number(iterations)});
        poll.start(50);
        progress.show();
        loop.exec();
        poll.stop();
        progress.hide();
        if (worker.state() != QProcess::NotRunning) {
            worker.kill();
            worker.waitForFinished();
            return cancelled();
        }
        if (stopped || aiStopRequested_)
            return cancelled();
        const auto log = QString::fromUtf8(worker.readAllStandardOutput().right(4000)).trimmed();
        if (worker.error() == QProcess::FailedToStart || worker.exitStatus() != QProcess::NormalExit ||
            worker.exitCode() != 0 || !QFileInfo(result).isFile())
            return gt::ai::toolError(QStringLiteral("索长驱动求解失败，未保存结果。") + log.right(1200),
                                     "cable_solve_failed", true);

        const auto docs = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
        const auto folder = QDir(docs).filePath("CGCS/Analysis");
        if (docs.isEmpty() || !QDir().mkpath(folder))
            return gt::ai::toolError(QStringLiteral("无法创建分析结果目录。"), "save_failed", false);
        QTemporaryDir dest(QDir(folder).filePath("CableJump-XXXXXX"));
        if (!dest.isValid() || !QFile::copy(result, dest.filePath("CableJump.cgcs")))
            return gt::ai::toolError(QStringLiteral("无法保存索驱动结果工程。"), "save_failed", false);
        dest.setAutoRemove(false);
        QJsonObject data{{"completed", true}, {"resultProject", dest.filePath("CableJump.cgcs")},
                         {"example", example}, {"targetTime", target}, {"iterations", iterations}, {"log", log}};
        if (!example)
            data["taskId"] = id;
        return gt::ai::ToolResult{true, QStringLiteral("索长驱动已求解，结果另存为独立工程。"), data};
    });
