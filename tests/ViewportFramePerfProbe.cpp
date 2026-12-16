// 视口帧耗时探针：合成索网模型，转动相机逐帧计时（grabFramebuffer = 一次完整 paintGL + 读回）。
// 运行：python tests/run_solid_modeling_integration_tests.py --source tests/ViewportFramePerfProbe.cpp
//           --work-dir build/viewport-frame-perf [--shots DIR]
// 给出 DIR 时保存各场景固定视角的截图，供改动前后逐像素对比。
#include "SceneViewportWidget.h"

#include <QApplication>
#include <QElapsedTimer>
#include <QImage>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>

#include <algorithm>
#include <cstdio>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

struct Grid {
    gt::model::GuiModel model;
    std::vector<int> subnodeIds;
    std::vector<int> elementIds;
};

void buildGrid(Grid& grid, int n) {
    auto guard = grid.model.beginBulkMutation();
    grid.subnodeIds.reserve(static_cast<std::size_t>(n) * n);
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            const double x = i - 0.5 * (n - 1);
            const double y = j - 0.5 * (n - 1);
            const double z = 0.004 * (x * x - y * y);
            const int owner = grid.model.addSingleNodePrecise(QStringLiteral("n"), gt::math::Vector3(x, y, z));
            grid.subnodeIds.push_back(grid.model.findGeneralizedNode(owner)->subnodes.front().id);
        }
    }
    const auto at = [&](int i, int j) { return grid.subnodeIds[static_cast<std::size_t>(i) * n + j]; };
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            if (i + 1 < n) {
                grid.elementIds.push_back(
                    grid.model.addElement(QStringLiteral("e"), at(i, j), at(i + 1, j), 1, QStringLiteral("cable"), 100.0, 1.0));
            }
            if (j + 1 < n) {
                grid.elementIds.push_back(
                    grid.model.addElement(QStringLiteral("e"), at(i, j), at(i, j + 1), 1, QStringLiteral("cable"), 100.0, 1.0));
            }
        }
    }
}

#ifndef PROBE_BASELINE
// 批量投影与每帧共用的屏幕点表必须和逐点 projectPoint 逐位一致；返回不一致的点数（没有点时返回 -1）。
int projectionMismatches(SceneViewportWidget& viewport);
template<auto Rect, auto Frame, auto Points, auto Project, auto Map> struct ProjectionAccess {
    friend int projectionMismatches(SceneViewportWidget& viewport) {
        const auto rect = (viewport.*Rect)();
        const auto frame = (viewport.*Frame)(rect);
        const auto points = (viewport.*Points)(rect, frame);
        const auto& map = (viewport.*Map)(points);
        int mismatches = 0;
        for (const auto& point : points) {
            const QPointF expected = (viewport.*Project)(point.modelPoint, rect, frame.scale, frame.center);
            const auto found = map.find(point.id);
            const bool same = point.screenPoint.x() == expected.x() && point.screenPoint.y() == expected.y()
                              && found != map.end() && found->second.x() == expected.x()
                              && found->second.y() == expected.y();
            if (!same) {
                ++mismatches;
            }
        }
        return points.empty() ? -1 : mismatches;
    }
};
template struct ProjectionAccess<&SceneViewportWidget::currentSafeRect,
    &SceneViewportWidget::computeProjectionFrame, &SceneViewportWidget::projectedSubnodes,
    &SceneViewportWidget::projectPoint, &SceneViewportWidget::framePointMap>;

#endif

// 直接调一次 paintGL（不经 grabFramebuffer 的读回），计时时配合 glFinish。
void paintOnce(SceneViewportWidget& viewport);
template<auto Paint> struct PaintAccess {
    friend void paintOnce(SceneViewportWidget& viewport) { (viewport.*Paint)(); }
};
template struct PaintAccess<&SceneViewportWidget::paintGL>;

struct Timing {
    double paint = 0.0; // paintGL + glFinish 的中位数，毫秒
    double grab = 0.0;  // grabFramebuffer（绘制 + 多重采样解析 + 读回）的中位数，毫秒
};

double medianOf(std::vector<double> samples) {
    std::sort(samples.begin(), samples.end());
    return samples[samples.size() / 2];
}

Timing timeFrames(SceneViewportWidget& view, int warmup, int frames) {
    SceneViewportWidget::CameraState camera = view.cameraState();
    std::vector<double> paintSamples;
    std::vector<double> grabSamples;
    for (int frame = 0; frame < warmup + frames; ++frame) {
        camera.yawDeg += 1.0f;
        view.setCameraState(camera);
        QElapsedTimer timer;
        view.makeCurrent();
        timer.start();
        paintOnce(view);
        QOpenGLContext::currentContext()->functions()->glFinish();
        const double paintMs = static_cast<double>(timer.nsecsElapsed()) / 1.0e6;
        view.doneCurrent();

        camera.yawDeg += 1.0f;
        view.setCameraState(camera);
        timer.start();
        const QImage image = view.grabFramebuffer();
        const double grabMs = static_cast<double>(timer.nsecsElapsed()) / 1.0e6;
        if (image.isNull()) {
            throw std::runtime_error("grabFramebuffer returned a null image");
        }
        if (frame >= warmup) {
            paintSamples.push_back(paintMs);
            grabSamples.push_back(grabMs);
        }
    }
    return Timing{medianOf(paintSamples), medianOf(grabSamples)};
}

} // namespace

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IONBF, 0);
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    format.setStencilBufferSize(8);
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc, argv);
    QTemporaryDir settings;
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settings.path());
    app.setOrganizationName("CGCS-viewport-perf");
    app.setApplicationName("isolated-settings");
    const QString shots = argc > 1 ? QString::fromLocal8Bit(argv[1]) : QString();
    bool failed = false;

    try {
        SceneViewportWidget view;
        view.resize(1280, 800);
        view.show();
        QApplication::processEvents();

        gt::model::GuiModel empty;
        view.setGuiModel(&empty);
        const Timing emptyTiming = timeFrames(view, 5, 30);
        std::printf("%-36s paint %7.2f ms   grab %7.2f ms\n", "empty view", emptyTiming.paint, emptyTiming.grab);

        for (int n : {60, 150}) {
            Grid grid;
            QElapsedTimer buildTimer;
            buildTimer.start();
            buildGrid(grid, n);
            std::printf("\ngrid %dx%d: %d nodes, %d elements (built in %lld ms)\n", n, n,
                        static_cast<int>(grid.subnodeIds.size()), static_cast<int>(grid.elementIds.size()),
                        static_cast<long long>(buildTimer.elapsed()));
            view.setGuiModel(&grid.model);
            view.setDisplaySelection({}, {});
            SceneViewportWidget::DisplayOptions options = view.displayOptions();
            options.showIds = false;
            options.showNodes = true;
            view.setDisplayOptions(options);
            view.setViewAngles(35.0f, 28.0f);
            QApplication::processEvents();
            const SceneViewportWidget::CameraState home = view.cameraState();

#ifndef PROBE_BASELINE
            int mismatches = 0;
            for (int step = 0; step < 8; ++step) {
                SceneViewportWidget::CameraState camera = home;
                camera.yawDeg += 47.0f * step;
                camera.pitchDeg = -80.0f + 23.0f * step;
                camera.zoomScale = 0.4f + 0.9f * step;
                camera.panOffset = QPointF(13.5 * step, -7.25 * step);
                view.setCameraState(camera);
                const int count = projectionMismatches(view);
                if (count != 0) {
                    mismatches += count < 0 ? 1 : count;
                }
            }
            std::printf("  projection check: %s (%d mismatches over 8 cameras)\n",
                        mismatches == 0 ? "PASS" : "FAIL", mismatches);
            if (mismatches != 0) {
                failed = true;
            }
#endif

            const auto scenario = [&](const char* name, int frames, const std::function<void()>& setup) {
                view.setCameraState(home);
                setup();
                QApplication::processEvents();
                if (!shots.isEmpty()) {
                    view.setCameraState(home);
                    const QString base = QStringLiteral("%1/n%2_%3").arg(shots).arg(n).arg(QString::fromLatin1(name));
                    view.grabFramebuffer().save(base + QStringLiteral(".png"));
                    view.renderToImage(QSize(1280, 800)).save(base + QStringLiteral("_export.png"));
                }
                const Timing timing = timeFrames(view, 3, frames);
                std::printf("  %-34s paint %7.2f ms   grab %7.2f ms\n", name, timing.paint, timing.grab);
            };

            scenario("rotate_nothing_selected", 40, [] {});
            scenario("rotate_200_elements_selected", 40, [&] {
                QVector<int> selected;
                const std::size_t stride = std::max<std::size_t>(1, grid.elementIds.size() / 200);
                for (std::size_t i = 0; i < grid.elementIds.size() && selected.size() < 200; i += stride) {
                    selected.push_back(grid.elementIds[i]);
                }
                view.setDisplaySelection({}, selected);
            });
            scenario("rotate_show_ids", 6, [&] {
                view.setDisplaySelection({}, {});
                options.showIds = true;
                view.setDisplayOptions(options);
            });
            options.showIds = false;
            view.setDisplayOptions(options);
            view.setGuiModel(&empty);
            QApplication::processEvents();
        }
    } catch (const std::exception& error) {
        std::printf("FAILED: %s\n", error.what());
        return 1;
    }
    return failed ? 1 : 0;
}
