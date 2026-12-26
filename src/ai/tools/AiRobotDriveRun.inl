// Run the same isolated solver as the robot workbench. The record supplies
// model bytes and settings only. Neither the command nor paths are user inputs.
aiToolRegistry_.registerTool(
    {"analysis.run_robot_drives",
     QStringLiteral("运行机器人工作台已保存的姿态与驱动，省略 scenario 时使用当前场景。"
                    "关节树结果写回场景并保留回放，cables 输出独立 CGCS 工程。"),
     gt::ai::toolSchema(R"JSON({"type":"object","properties":{"scenario":{"type":"string",
       "enum":["biped","humanoid","quad","quadFlip","passive","hopper","pendulum","go2","flip","cables"]}}})JSON")},
    [this, robotRecord, storeRobotRecord](const QJsonObject& p) {
        const QString scenario = p.contains("scenario") ? p.value("scenario").toString()
                                                        : robotDynamicsState_.value("active").toString("biped");
        if (scenario.isEmpty() || p.size() > int(p.contains("scenario")))
            return gt::ai::toolError(QStringLiteral("仅可指定工作台场景 scenario。"), "invalid_parameters", true);
        const auto cancelled = [] {
            return gt::ai::toolError(QStringLiteral("已停止机器人驱动计算，原结果保持不变。"), "cancelled", false);
        };
        if (aiStopRequested_)
            return cancelled();
        try {
            const auto state = robotDynamicsState_;
            const auto project = currentProjectPath_;
            auto record = robotRecord(scenario);
            auto cfg = record.value("config").toObject();
            cfg.remove("model");
            const bool cable = scenario == "cables";
            const QString exe = QDir(QCoreApplication::applicationDirPath()).filePath("cgcs.exe");
            QTemporaryDir dir;
            if (!dir.isValid() || !QFileInfo(exe).isFile())
                throw std::runtime_error("Missing cgcs.exe or temporary workspace.");
            const auto write = [](const QString& path, const QByteArray& bytes) {
                QFile f(path);
                if (!f.open(QIODevice::WriteOnly | QIODevice::NewOnly) || f.write(bytes) != bytes.size() || !f.flush())
                    throw std::runtime_error("Cannot write temporary robot inputs.");
            };
            if (scenario == "hopper" || scenario == "pendulum") {
                cfg["model"] = scenario;
            } else {
                const auto encoded = record.value("source").toString();
                const qint64 bound = cable ? 100000000 : 8000000;
                if (encoded.isEmpty() || encoded.size() > 4 * ((bound + 2) / 3))
                    throw std::runtime_error("Missing or oversized embedded workbench model.");
                const auto source = QByteArray::fromBase64(encoded.toLatin1(), QByteArray::AbortOnBase64DecodingErrors);
                if (source.isEmpty() || source.size() > bound)
                    throw std::runtime_error("Invalid embedded workbench model.");
                const auto path = dir.filePath(cable ? "source.cgcs" : source.contains("<robot") ? "model.urdf" : "model.xml");
                write(path, source);
                cfg["model"] = path;
            }
            QStringList args;
            if (cable) {
                const double target = cfg.value("targetTime").toDouble(.355);
                const int iterations = cfg.value("iterations").toInt();
                if (!std::isfinite(target) || target <= 0. || iterations < 0 || iterations > 12)
                    throw std::runtime_error("Invalid cable target time or iteration count.");
                args = {"--cable-jump", dir.filePath("source.cgcs"), dir.filePath("Robot.cgcs"),
                        QString::number(target, 'g', 12), QString::number(iterations)};
            } else {
                const auto bytes = QJsonDocument(cfg).toJson(QJsonDocument::Compact);
                if (bytes.size() >= 4000000)
                    throw std::runtime_error("Robot configuration too large.");
                write(dir.filePath("config.json"), bytes);
                args = {"--robot-dynamics", dir.filePath("config.json"), dir.filePath("run")};
            }

            QProgressDialog progress(QStringLiteral("正在运行机器人工作台驱动…"), QStringLiteral("停止"), 0, 0, this);
            progress.setWindowModality(Qt::WindowModal);
            progress.setMinimumDuration(0);
            QProcess worker;
            worker.setWorkingDirectory(dir.path());
            worker.setProcessChannelMode(QProcess::MergedChannels);
            QEventLoop loop;
            QTimer poll;
            bool stopped = false;
            QByteArray output;
            auto drain = [&] { output = (output + worker.readAllStandardOutput()).right(4000); };
            connect(&worker, &QProcess::readyReadStandardOutput, &loop, drain);
            connect(&progress, &QProgressDialog::canceled, &loop, [&] { stopped = true; });
            connect(&poll, &QTimer::timeout, &loop, [&] {
                stopped = stopped || aiStopRequested_ || progress.wasCanceled();
                if (worker.state() == QProcess::NotRunning)
                    loop.quit();
                else if (stopped)
                    worker.kill();
            });
            worker.start(exe, args);
            poll.start(50);
            progress.show();
            loop.exec();
            poll.stop();
            progress.hide();
            if (worker.state() != QProcess::NotRunning) {
                worker.kill();
                worker.waitForFinished();
                stopped = true;
            }
            if (stopped || aiStopRequested_)
                return cancelled();
            drain();
            const QString log = QString::fromUtf8(output).trimmed();
            if (worker.error() == QProcess::FailedToStart || worker.exitStatus() != QProcess::NormalExit ||
                worker.exitCode() != 0)
                return gt::ai::toolError(QStringLiteral("机器人求解失败，未写入结果。") + log.right(1200),
                                         "robot_solve_failed", true);
            if (robotDynamicsState_ != state || currentProjectPath_ != project)
                return gt::ai::toolError(QStringLiteral("工程或工作台场景已改变，未写入结果。"), "task_changed", false);

            QJsonObject data{{"scenario", scenario}, {"completed", true}, {"stored", true}, {"log", log}};
            if (cable) {
                // The workbench opens this separate result project. Retain
                // the original input in the current project for a repeat run.
                const auto root = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
                const auto folder = QDir(root).filePath("CGCS/Robots");
                if (root.isEmpty() || !QDir().mkpath(folder))
                    throw std::runtime_error("Cannot create workbench result directory.");
                QTemporaryDir dest(QDir(folder).filePath("AI-XXXXXX"));
                if (!dest.isValid() || !QFile::copy(dir.filePath("Robot.cgcs"), dest.filePath("Robot.cgcs")))
                    throw std::runtime_error("Cannot save cable result project.");
                data["resultProject"] = dest.filePath("Robot.cgcs");
                storeRobotRecord(scenario, record);
                dest.setAutoRemove(false);
            } else {
                const auto read = [&](const QString& file, qint64 bound) {
                    QFile f(dir.filePath("run/" + file));
                    if (!f.open(QIODevice::ReadOnly) || f.size() <= 0 || f.size() > bound)
                        throw std::runtime_error("Missing or oversized workbench output.");
                    const auto bytes = f.readAll();
                    if (bytes.size() != f.size())
                        throw std::runtime_error("Incomplete workbench output.");
                    return bytes;
                };
                const auto summary = QJsonDocument::fromJson(read("result.json", 8000000)).object();
                const auto playback = QJsonDocument::fromJson(read("frames.json", 256000000)).object();
                const auto csv = read("history.csv", 64000000);
                const auto count = playback.value("frames").toArray().size();
                const auto metrics = summary.value("metrics").toObject();
                if (metrics.isEmpty() || !count)
                    throw std::runtime_error("Incomplete robot metrics or playback.");
                record["result"] = QJsonObject{{"summary", summary}, {"playback", playback},
                                               {"csv", QString::fromUtf8(csv)}};
                data["frameCount"] = int(count);
                data["dof"] = summary.value("dof");
                data["dt"] = summary.value("dt");
                data["internalStep"] = summary.value("internalStep");
                QJsonObject scalars;
                for (auto it = metrics.begin(); it != metrics.end(); ++it)
                    if (it.value().isDouble() || it.value().isBool())
                        scalars.insert(it.key(), it.value());
                data["metrics"] = scalars;
                storeRobotRecord(scenario, record);
            }
            return gt::ai::ToolResult{true, cable ? QStringLiteral("已生成独立的索驱动结果工程。")
                                                : QStringLiteral("机器人结果与回放已写入工作台，请保存工程。"), data};
        } catch (const std::exception& e) {
            return gt::ai::toolError(QString::fromUtf8(e.what()).left(1000), "robot_drive_error", true);
        }
    });
