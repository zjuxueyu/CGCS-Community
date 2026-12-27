// Included inside MainWindow::registerAiViewTools. Use the same controls and
// export paths as the window so settings, menu state and playback stay in sync.
    aiToolRegistry_.registerTool(
        {"view.render_settings",
         QStringLiteral("读取或设置 3D 模式及持久化渲染参数。mode 线框 wireframe、工程 engineering、真实 realistic、展示 presentation。"
                        "光照角度用度，阴影浓度、遮蔽强度及方体圆角用比例，焦距偏移用视宽，模糊半径和最小直径用像素。"
                        "ground 控制虚拟地面，不改变碰撞。真实/展示且关闭云图时可见渲染效果。空参数只读。"),
         renderTools::renderSchema()},
        [this](const QJsonObject& p) {
            if (!viewport_ || !viewportActualSectionButton_)
                return gt::ai::toolError(QStringLiteral("绘图区不可用。"), "viewport_unavailable", false);
            auto settings = viewport_->renderSettings();
            const auto issue = renderTools::patch(settings, p);
            if (!issue.isEmpty()) return gt::ai::toolError(issue, "invalid_render_settings", true);
            if (settings != viewport_->renderSettings()) applyViewportRenderSettings(settings, true);
            return gt::ai::ToolResult{true, p.isEmpty() ? QStringLiteral("已读取渲染设置。") : QStringLiteral("已应用渲染设置。"),
                                      renderTools::describe(viewport_->renderSettings())};
        });

    const auto animationAvailable = [this] {
        return currentWorkspaceTab_ == AnalysisTab && selectedAnalysisTask() && viewportAnimationPanel_
            && !viewportAnimationPanel_->isHidden() && viewportAnimationSlider_
            && viewportAnimationSlider_->maximum() > viewportAnimationSlider_->minimum();
    };
    aiToolRegistry_.registerTool(
        {"view.animation",
         QStringLiteral("读取或控制当前分析结果动画。先用 post.show_result 打开 static_animation 或 driven_animation。"
                        "动力时程 result 可选原色 appearance、位移 displacement、内力 force，scale 为位移放大倍数。"
                        "curve=overview 显示概览，forceDisplacement 显示同步荷载–位移曲线，off 关闭。"
                        "selection 沿用 post.read_result_steps 的力和位移参数，默认使用目录 defaults。view.export 可同屏导出。"
                        "speed 为播放倍率 0.05–20，带时间的驱动按真实时长播放，reverse 倒放，frame 从 1 开始。空参数只读。"),
         renderTools::animationSchema()},
        [this, animationAvailable](const QJsonObject& p) {
            if (!animationAvailable()) {
                if (p.isEmpty()) return gt::ai::ToolResult{true, QStringLiteral("当前没有显示结果动画。"), {{"available", false}}};
                return gt::ai::toolError(QStringLiteral("请先用 post.show_result 显示分析结果动画。"), "animation_unavailable", true);
            }
            const auto issue = renderTools::validate(p, renderTools::animationSchema());
            if (!issue.isEmpty()) return gt::ai::toolError(issue, "invalid_animation", true);
            const auto* task = selectedAnalysisTask();
            const int taskId = task->id;
            const bool dynamic = task->typeKey == "dynamic";
            const bool showResult = dynamic && !viewportAnimationResultCombo_->isHidden();
            if ((!dynamic && p.contains("scale")) || (!showResult && p.contains("result")))
                return gt::ai::toolError(QStringLiteral("当前动画不支持所选的动力显示参数。"), "invalid_animation", true);
            const double frame = p.contains("frame") ? p["frame"].toVariant().toDouble() : viewportAnimationSlider_->value();
            if (frame < viewportAnimationSlider_->minimum() || frame > viewportAnimationSlider_->maximum())
                return gt::ai::toolError(QStringLiteral("帧号应在 1 到 %1 之间。").arg(viewportAnimationSlider_->maximum()),
                                         "invalid_animation", true);
            // Build and validate before changing the playback position, timer or existing pinned curve.
            const QString curveMode = p["curve"].toString(p.contains("selection") ? "forceDisplacement" : "").trimmed().toLower();
            const bool forceCurve = curveMode == "forcedisplacement";
            const QString axis = p["curveAxis"].toString("displacement").trimmed().toLower();
            const QString title = p["curveTitle"].toString().trimmed();
            const auto invalidCurve = [](const QString& message) {
                return gt::ai::toolError(message, "invalid_animation_curve", true);
            };
            if ((p.contains("selection") || p.contains("curveAxis")) && !forceCurve)
                return invalidCurve(QStringLiteral("selection 和 curveAxis 仅适用于 curve=forceDisplacement。"));
            if (p.contains("curveTitle") && (curveMode.isEmpty() || curveMode == "off"))
                return invalidCurve(QStringLiteral("请在显示曲线时指定 curveTitle。"));
            gt::ui::PlaybackCurve curve;
            QJsonObject selection;
            if (forceCurve) {
                const auto* base = analysisBaselineModel();
                if (!base) return invalidCurve(QStringLiteral("当前工程缺少分析基准构形。"));
                try {
                    const auto data = gt::analysis::fd::curve(*task, *base, p.value("selection").toObject());
                    selection = data.value("selection").toObject();
                    curve = gt::ui::forcePlaybackCurve(*task, data, title);
                } catch (const std::exception& e) {
                    return invalidCurve(QString::fromUtf8(e.what()));
                }
                if (axis == "time" && !gt::ui::swapPlaybackAxis(curve))
                    return invalidCurve(QStringLiteral("该结果没有可用的时间或步数横轴。"));
            } else if (curveMode == "overview") {
                curve = gt::ui::overviewCurve(*task);
                if (!title.isEmpty()) curve.title = title;
            }
            if (!curveMode.isEmpty() && curveMode != "off" &&
                std::none_of(curve.points.cbegin(), curve.points.cend(), gt::ui::PlaybackCurve::valid))
                return invalidCurve(QStringLiteral("当前任务没有可同步的曲线数据。"));
            if (!p.isEmpty()) {
                const bool play = p["playing"].toBool(!p.contains("frame") && viewportAnimationTimer_->isActive());
                if (!play || p.contains("frame")) stopDrivenAnimation();
                if (p.contains("speed")) setPlaybackSpeed(p["speed"].toVariant().toDouble());
                if (p.contains("scale")) viewportAnimationScaleCombo_->setCurrentIndex(
                    viewportAnimationScaleCombo_->findData(p["scale"].toVariant().toDouble()));
                if (p.contains("result")) viewportAnimationResultCombo_->setCurrentIndex(
                    viewportAnimationResultCombo_->findData(p["result"].toString().trimmed().toLower()));
                if (p.contains("reverse")) viewportAnimationReverseButton_->setChecked(p["reverse"].toBool());
                if (p.contains("frame")) {
                    if (dynamic && showResult) displayDynamicFrame(int(frame), 0.);
                    else viewportAnimationSlider_->setValue(int(frame));
                }
                if (curveMode == "off") gt::ui::hidePlaybackCurve(viewportAnimationPanel_);
                else if (!curveMode.isEmpty())
                    gt::ui::pinPlaybackCurve(viewportAnimationPanel_, nullptr, taskId, std::move(curve));
                if (play && !viewportAnimationTimer_->isActive()) handleDrivenAnimationPlayPause();
            }
            QJsonObject data{{"available", true}, {"taskId", taskId},
                             {"frame", viewportAnimationSlider_->value()}, {"frameCount", viewportAnimationSlider_->maximum()},
                             {"speed", viewportAnimationSpeedMultiplier()}, {"reverse", viewportAnimationReverseEnabled()},
                             {"playing", viewportAnimationTimer_->isActive()}};
            if (showResult) data["result"] = viewportAnimationResultCombo_->currentData().toString();
            if (dynamic) data["scale"] = dynamicAnimationScale_;
            data["curveState"] = gt::ui::playbackCurveState(viewportAnimationPanel_);
            if (!selection.isEmpty()) data["selection"] = selection;
            return gt::ai::ToolResult{true, QStringLiteral("已返回当前播放状态。"), data};
        });

    aiToolRegistry_.registerTool(
        {"view.export",
         QStringLiteral("按 path 后缀导出当前绘图区 PNG/JPG 或当前结果动画 MP4。不给 path 时返回可用选项与默认值，不写文件。"
                        "当前动画的同屏曲线也会导出，可用 view.animation 设置或关闭。"
                        "默认 1920×1080，MP4 宽高为偶数，帧率 1~60。高画质和透明背景需无云图的真实/展示模式。"
                        "跟踪和相机关键帧仅用于 MP4，progress 按 0~1 递增。已有文件仅 overwrite=true 时替换。"),
         renderTools::exportSchema()},
        [this, animationAvailable](const QJsonObject& p) {
            if (!viewport_) return gt::ai::toolError(QStringLiteral("绘图区不可用。"), "viewport_unavailable", false);
            const auto invalid = [](const QString& why) { return gt::ai::toolError(why, "invalid_export_settings", true); };
            if (const auto issue = renderTools::validate(p, renderTools::exportSchema()); !issue.isEmpty()) return invalid(issue);
            const auto path = p["path"].toString().trimmed();
            const auto view = viewport_->describeView();
            const auto& render = viewport_->renderSettings();
            const bool studio = render.studio() && !view.elementScalar && !view.nodalScalar;
            const bool canAnimate = animationAvailable();
            const bool dynamic = canAnimate && selectedAnalysisTask()->typeKey == "dynamic";
            const bool timed = dynamic || (canAnimate && selectedAnalysisTask()->typeKey=="drivensimulation"
                && !selectedAnalysisTask()->drivenResult.steps.empty() && selectedAnalysisTask()->drivenResult.steps.back().time>0.);
            ViewportExportSettings settings;
            settings.camera = viewport_->cameraState();
            settings.displayStyle = viewport_->displayStyle();
            auto& style = settings.displayStyle;
            using Background = SceneViewportWidget::BackgroundMode;
            if (studio) {
                style.backgroundColor = render.background;
                style.backgroundMode = render.gradient ? Background::DefaultGradient : Background::SolidColor;
            }
            if (!p.contains("path")) {
                const auto& c = settings.camera;
                return gt::ai::ToolResult{true, QStringLiteral("导出选项仅本次有效，未写入文件。"),
                    {{"mode", renderTools::modeName(render.mode)}, {"canExportMp4", canAnimate},
                     {"canUseTransparentPng", studio}, {"canUseHighQuality", studio}, {"canUseMotionBlur", dynamic},
                     {"cameraControl", aiAllowCameraControl_}, {"width", 1920}, {"height", 1080},
                     {"viewportWidth", viewport_->width()}, {"viewportHeight", viewport_->height()},
                     {"fps", timed ? 60 : 8}, {"background", style.backgroundColor.name().toUpper()},
                     {"gradient", style.backgroundMode == Background::DefaultGradient},
                     {"camera", QJsonObject{{"yawDeg", c.yawDeg}, {"pitchDeg", c.pitchDeg}, {"zoomScale", c.zoomScale},
                                            {"panX", c.panOffset.x()}, {"panY", c.panOffset.y()}}}}};
            }
            if (path.isEmpty()) return invalid(QStringLiteral("导出路径为空。"));
            const QFileInfo info(path);
            const auto format = info.suffix().toLower();
            const bool movie = format == "mp4";
            if (!movie && format != "png" && format != "jpg" && format != "jpeg")
                return invalid(QStringLiteral("文件名应以 .png、.jpg、.jpeg 或 .mp4 结尾。"));
            if (movie && !canAnimate)
                return gt::ai::toolError(QStringLiteral("请先用 post.show_result 显示分析结果动画。"), "animation_unavailable", true);
            if (!movie && (p.contains("fps") || p.contains("motionBlur") || p.contains("follow") || p.contains("cameraKeys")))
                return invalid(QStringLiteral("帧率、运动模糊、跟踪与相机关键帧仅用于 MP4。"));

            const auto number = [&p](const char* key, double fallback) {
                return p.contains(key) ? p[key].toVariant().toDouble() : fallback;
            };
            settings.outputSize = QSize(int(number("width", 1920)), int(number("height", 1080)));
            if (movie && (settings.outputSize.width() % 2 || settings.outputSize.height() % 2))
                return invalid(QStringLiteral("MP4 宽高必须是偶数。"));
            settings.fps = int(number("fps", timed ? 60 : 8));
            settings.highQuality = p["highQuality"].toBool(studio && !movie);
            settings.transparent = p["transparent"].toBool();
            settings.motionBlur = p["motionBlur"].toBool();
            if (settings.transparent && format != "png") return invalid(QStringLiteral("仅 PNG 支持透明背景。"));
            if (!studio && (settings.highQuality || settings.transparent))
                return invalid(QStringLiteral("请切换为真实或展示模式，并关闭云图。"));
            if (settings.motionBlur && !dynamic) return invalid(QStringLiteral("运动模糊仅用于动力时程动画。"));
            if (p.contains("background")) {
                style.backgroundColor = renderTools::rgb(p["background"]);
                if (!style.backgroundColor.isValid()) return invalid(QStringLiteral("背景颜色应为 #RRGGBB。"));
                style.backgroundMode = Background::SolidColor;
            }
            if (p.contains("gradient"))
                style.backgroundMode = p["gradient"].toBool() ? Background::DefaultGradient : Background::SolidColor;
            const double scale = number("widthScale", 1.);
            if (studio && scale != 1.) return invalid(QStringLiteral("真实和展示模式请用 view.render_settings 的 minDiameter 调整最小直径。"));
            style.cableWidth = std::max(.1, style.cableWidth * scale);
            style.rodWidth = std::max(.1, style.rodWidth * scale);
            style.beamWidth = std::max(.1, style.beamWidth * scale);
            style.nodeSize = std::max(1., style.nodeSize * scale);

            settings.follow = int(number("follow", 0));
            if (settings.follow > 0) {
                const auto* m = viewport_->displayedModel();
                const auto* body = m ? m->findGeneralizedNode(settings.follow) : nullptr;
                if (!body || (body->subnodes.size() < 2 && body->meshVertices.empty()))
                    return invalid(QStringLiteral("当前视图中没有可跟踪的刚体 #%1。").arg(settings.follow));
            }
            for (const auto& entry : p["cameraKeys"].toArray()) {
                const auto key = entry.toObject();
                const auto read = [&key](const char* name, double fallback) {
                    return key.contains(name) ? key[name].toVariant().toDouble() : fallback;
                };
                const double progress = read("progress", -1.);
                if (!settings.keys.isEmpty() && progress <= settings.keys.back().progress)
                    return invalid(QStringLiteral("相机关键帧 progress 必须严格递增。"));
                auto pose = settings.camera;
                pose.yawDeg = float(read("yawDeg", pose.yawDeg));
                pose.pitchDeg = float(read("pitchDeg", pose.pitchDeg));
                pose.zoomScale = float(read("zoomScale", pose.zoomScale));
                pose.panOffset = QPointF(read("panX", pose.panOffset.x()), read("panY", pose.panOffset.y()));
                settings.keys.push_back({progress, pose});
            }
            if (!aiAllowCameraControl_ && (settings.follow != 0 || !settings.keys.empty()))
                return invalid(QStringLiteral("用户已锁定视角，不能设置跟踪或相机关键帧。"));

            const bool overwrite = p["overwrite"].toBool();
            if (info.isDir() || info.isSymLink() || (info.exists() && !overwrite))
                return gt::ai::toolError(QStringLiteral("目标已存在，请更换路径；经用户同意可指定 overwrite=true 替换普通文件。"),
                                         "file_exists", true);
            const auto dir = info.absoluteDir();
            if (!dir.exists() && !dir.mkpath(".")) return gt::ai::toolError(QStringLiteral("无法创建输出目录。"), "file_access_failed", true);
            // Stage in the destination directory. QFile::rename refuses to replace a file
            // created by another process while a long movie is being rendered.
            QTemporaryDir staging(dir.filePath(".cgcs-export-XXXXXX"));
            if (!staging.isValid()) return gt::ai::toolError(staging.errorString(), "file_access_failed", true);
            const QString output = overwrite ? info.absoluteFilePath() : staging.filePath(info.fileName());
            const bool playing = viewportAnimationTimer_ && viewportAnimationTimer_->isActive();
            const int previous = movie ? viewportAnimationSlider_->value() : 0;
            const double fraction = dynamicFrameFraction_;
            const double drivenFraction=drivenPlaybackFraction_;
            stopDrivenAnimation();
            const auto restore = qScopeGuard([&] {
                if (movie) {
                    if (dynamic) displayDynamicFrame(previous, fraction);
                    else { viewportAnimationSlider_->setValue(previous); drivenPlaybackFraction_=drivenFraction; }
                    viewport_->setCameraState(settings.camera);
                }
                if (playing) handleDrivenAnimationPlayPause();
            });
            if (movie) {
                QString error;
                if (!exportViewportAnimationMp4(output, settings, &error, false))
                    return gt::ai::toolError(error.isEmpty() ? QStringLiteral("MP4 导出未完成。") : error, "video_export_failed", true);
            } else {
                const auto image = captureViewportImageForExport(style, settings.outputSize, &settings);
                if (image.isNull()) return gt::ai::toolError(QStringLiteral("渲染失败，请检查显卡支持或降低分辨率。"), "image_render_failed", true);
                QSaveFile file(output);
                if (!file.open(QIODevice::WriteOnly) || !image.save(&file, format == "png" ? "PNG" : "JPEG", format == "png" ? -1 : 96)
                    || !file.commit()) return gt::ai::toolError(file.errorString(), "file_access_failed", true);
            }
            if (!overwrite && !QFile::rename(output, info.absoluteFilePath()))
                return gt::ai::toolError(QStringLiteral("写入失败，请检查路径和同名文件。"), "file_access_failed", true);
            QJsonObject result{{"path", info.absoluteFilePath()}, {"width", settings.outputSize.width()}, {"height", settings.outputSize.height()},
                               {"highQuality", settings.highQuality}, {"transparent", settings.transparent}};
            if (movie) {
                result["fps"] = settings.fps;
                result["follow"] = settings.follow;
                result["motionBlur"] = settings.motionBlur;
                result["cameraKeys"] = int(settings.keys.size());
            }
            return gt::ai::ToolResult{true, QStringLiteral("已导出 %1。").arg(info.fileName()), result};
        });
