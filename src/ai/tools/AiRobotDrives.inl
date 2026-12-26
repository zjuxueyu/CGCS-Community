// Registered inside MainWindow::registerAiAnalysisTools. These records belong to
// the optional Ctrl+Alt+R workbench. Structural tasks never pass through here.
const auto robotRecord = [this](const QString& scenario) {
    return gt::ui::robots::driveRecord(robotDynamicsState_, scenario);
};
const auto storeRobotRecord = [this](const QString& scenario, const QJsonObject& record) {
    auto scenarios = robotDynamicsState_.value("scenarios").toObject();
    scenarios[scenario] = record;
    robotDynamicsState_["scenarios"] = scenarios;
    robotDynamicsState_["active"] = scenario;
    robotDynamicsState_["version"] = 1;
    projectDirty_ = true;
    invalidateAiToolCache("robot_dynamics");
    updateProjectFileLabel();
};
const auto robotQuerySchema = gt::ai::toolSchema(R"JSON({"type":"object","properties":{
    "scenario":{"type":"string","description":"默认当前工作台场景。可选 biped, humanoid, quad, quadFlip, passive, hopper, pendulum, cables。go2 和 flip 需已有模型。"}
}})JSON");
auto robotEditSchema = gt::ai::toolSchema(R"JSON({"type":"object","required":["scenario"],"properties":{
    "scenario":{"type":"string"},"duration":{"type":"number"},"dt":{"type":"number"},
    "iterations":{"type":"integer"},"targetTime":{"type":"number"},
    "qpos":{"type":"array","items":{"type":"number"}},"qvel":{"type":"array","items":{"type":"number"}},
    "parameters":{"type":"array","items":{"type":"number"},"description":"动作参数向量或自定义伺服的 Kp、Kd、时间倍率"},
    "closedLoop":{"type":"boolean"},"thighGain":{"type":"number"},"delayGain":{"type":"number"},"recoveryDamping":{"type":"number"},
    "floor":{"type":"boolean"},"floating":{"type":"boolean"},"selfCollision":{"type":"boolean"},
    "gravity":{"type":"number"},"friction":{"type":"number"},"groundStiffness":{"type":"number"},"groundDamping":{"type":"number"},
    "footTangentialCompliance":{"type":"number"},"contactIterations":{"type":"integer"},
    "impulseTolerance":{"type":"number"},"maxInternalStep":{"type":"number"},
    "footLinks":{"type":"array","items":{"type":"string"}},
    "servos":{"type":"array","description":"按关节名合并，enabled=false 移除此伺服","items":{"type":"object","required":["joint"],"properties":{
       "joint":{"type":"string"},"enabled":{"type":"boolean"},"kp":{"type":"number"},"kd":{"type":"number"},
       "speed":{"type":"number"},"limit":{"type":"number"},"power":{"type":"number"},
       "points":{"type":"array","description":"[秒,位置,速度,前馈力矩或推力]。SI 单位","items":{"type":"array","items":{"type":"number"}}}
    }}}
}})JSON");
const auto configureRobot = [this, robotRecord, storeRobotRecord, robotQuerySchema,
                             robotEditSchema](const QJsonObject& p, bool edit) -> gt::ai::ToolResult {
    try {
        auto require = [](bool ok, const QString& message) {
            if (!ok)
                throw std::invalid_argument(message.toStdString());
        };
        auto error = gt::ai::dynamic::checkFields(p, edit ? robotEditSchema : robotQuerySchema);
        require(error.isEmpty(), error);
        const auto key = p.value("scenario").toString(robotDynamicsState_.value("active").toString("biped"));
        require(gt::ui::robots::driveScenarios().contains(key), "请指定工作台场景。");
        if (edit)
            require(p.size() > 1 && !constructionSimulationRunning(), "请提供新的设置，并在施工模拟结束后编辑。");
        auto record = robotRecord(key);
        const auto orig = record.value("config").toObject();
        auto cfg = orig;
        const bool cable = key == "cables";
        auto profile = cfg.value("profile").toString();
        for (auto it = p.begin(); it != p.end(); ++it) {
            auto k = it.key();
            if (k == "scenario")
                continue;
            require(k == "iterations" || (cable ? k == "targetTime" : k != "targetTime"),
                    "索场景仅设置 targetTime 和 iterations。");
            if (k != "servos")
                cfg[k] = it.value();
        }
        QJsonObject data{{"scenario", key},
                         {"scenarios", QJsonArray::fromStringList(gt::ui::robots::driveScenarios())}};
        if (cable) {
            double time = cfg.value("targetTime").toDouble();
            int budget = cfg.value("iterations").toInt();
            require(time >= .0001 && time <= 300. && budget >= 0 && budget <= 12,
                    "请核对索驱动目标时刻和迭代数。");
        } else {
            if (p.contains("floating")) {
                require(profile != "hopper" && profile != "pendulum", "内置模型不支持切换基座。");
                if (cfg["floating"] != orig["floating"]) {
                    for (auto field : {"qpos", "qvel"})
                        if (!p.contains(field))
                            cfg.remove(field);
                }
            }
            for (auto field : {"delayGain", "thighGain"})
                require(!p.contains(field) || profile == "flip", "该反馈参数仅适用于后空翻。");
            require(!p.contains("recoveryDamping") || profile == "go2" || profile == "flip",
                    "落地阻尼倍率仅适用于四足预设。");
            if (p.contains("servos")) {
                require(profile == "passive", "预设动作请编辑 parameters。自定义伺服适用于机械臂、双足和人形。");
                auto servos = cfg.value("servos").toObject();
                QSet<QString> seen;
                for (auto item : p.value("servos").toArray()) {
                    auto patch = item.toObject();
                    auto name = patch.take("joint").toString();
                    require(!name.isEmpty() && !seen.contains(name), "请提供有效且不重复的关节名。");
                    seen.insert(name);
                    if (!patch.take("enabled").toBool(true)) {
                        require(patch.isEmpty() && servos.contains(name),
                                "停用时请只提供已启用的 joint 和 enabled=false。");
                        servos.remove(name);
                        continue;
                    }
                    auto servo = servos.value(name).toObject();
                    if (servo.isEmpty())
                        servo = {{"kp", 40.}, {"kd", 3.}, {"limit", 12.}, {"power", 120.}, {"speed", 12.}};
                    for (auto i = patch.begin(); i != patch.end(); ++i)
                        servo[i.key()] = i.value();
                    servos[name] = servo;
                }
                cfg["servos"] = servos;
                if (servos.isEmpty() && !p.contains("parameters"))
                    cfg.remove("parameters");
            }
            // Use the same model and controller validation as a real run.
            // Never read a caller-supplied path, even from a saved scenario.
            QTemporaryDir dir;
            require(dir.isValid(), "无法创建模型临时目录。");
            auto spec = cfg;
            if (key == "hopper" || key == "pendulum")
                spec["model"] = key;
            else {
                auto xml = QByteArray::fromBase64(record.value("source").toString().toLatin1());
                QFile f(dir.filePath("robot.xml"));
                require(!xml.isEmpty() && f.open(QIODevice::WriteOnly) && f.write(xml) == xml.size(),
                        "无法读取工作台模型。");
                f.close();
                spec["model"] = f.fileName();
            }
            auto info = gt::analysis::inspectArticulatedDrives(spec);
            data["jointTypes"] = info["jointTypes"];
            data["jointLimits"] = info["jointLimits"];
            data["qposIndices"] = info["qpos"];
            data["qvelIndices"] = info["qvel"];
            data["dof"] = info["dof"];
            data["base"] = info["base"];
            data["effectiveParameters"] = info["parameters"];
        }
        const bool changed = edit && cfg != orig;
        if (changed) {
            record["config"] = cfg;
            record.remove("result");
            storeRobotRecord(key, record);
        }
        const auto result = record.value("result").toObject();
        data["hasResult"] = !result.isEmpty();
        data["changed"] = changed;
        data["config"] = cfg;
        if (!result.isEmpty()) {
            const auto summary = result["summary"].toObject();
            data["metrics"] = summary["metrics"];
            data["resultParameters"] = summary["parameters"];
        }
        return {true, changed ? "已更新旧工作台场景，已清除此场景的旧结果。" : "已读取工作台场景。", data};
    } catch (const std::exception& ex) {
        return gt::ai::toolError(QString::fromUtf8(ex.what()), "invalid_robot_settings", true);
    }
};
aiToolRegistry_.registerTool({"analysis.read_robot_drives",
                              QStringLiteral("仅用于 Ctrl+Alt+R "
                                             "独立机器人工作台。读取内置或已保存的场景、关节名、初始状态、动作参数"
                                             "和结果。结构模型请用 analysis.read_drives。"),
                              robotQuerySchema},
                             [configureRobot](const QJsonObject& p) { return configureRobot(p, false); });
aiToolRegistry_.registerTool(
    {"analysis.update_robot_drives",
     QStringLiteral("更新独立机器人工作台姿态、预设、闭环和伺服曲线。原生结构任务请用 analysis.update_drives。"),
     robotEditSchema},
    [configureRobot](const QJsonObject& p) { return configureRobot(p, true); });
