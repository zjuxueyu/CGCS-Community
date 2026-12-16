// 外观探针：四点帆（双曲抛物面膜 + 边索 + 桅杆 + 拉索），保存线框模式/实际截面模式的截图。
// 运行：python tests/run_solid_modeling_integration_tests.py --source tests/CableMembraneLookProbe.cpp
//           --work-dir build/cable-membrane-look --shots DIR
// 改光照/材质前后各跑一次，对比 DIR 里的图（俯视、索近景、桅杆近景、仰视、背面）。
#include "SceneViewportWidget.h"

#include <QApplication>
#include <QImage>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>

#include <cmath>
#include <cstdio>
#include <vector>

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
    app.setOrganizationName("CGCS-look-probe");
    app.setApplicationName("isolated-settings");
    if (argc < 2) {
        std::printf("usage: probe SHOT_DIR\n");
        return 2;
    }
    const QString shots = QString::fromLocal8Bit(argv[1]);

    gt::model::GuiModel model;
    const int n = 21;
    std::vector<int> ids(static_cast<std::size_t>(n) * n);
    const auto addNode = [&](double x, double y, double z) {
        const int owner = model.addSingleNodePrecise(QStringLiteral("n"), gt::math::Vector3(x, y, z));
        return model.findGeneralizedNode(owner)->subnodes.front().id;
    };
    {
        auto guard = model.beginBulkMutation();
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                const double u = -1.0 + 2.0 * i / (n - 1);
                const double v = -1.0 + 2.0 * j / (n - 1);
                const double x = 12.0 * u * (1.0 - 0.14 * (1.0 - v * v));
                const double y = 12.0 * v * (1.0 - 0.14 * (1.0 - u * u));
                const double z = 5.0 + 3.0 * u * v;
                ids[static_cast<std::size_t>(i) * n + j] = addNode(x, y, z);
            }
        }
        const auto at = [&](int i, int j) { return ids[static_cast<std::size_t>(i) * n + j]; };
        for (int i = 0; i + 1 < n; ++i) {
            for (int j = 0; j + 1 < n; ++j) {
                model.addMembraneElement(QStringLiteral("m"), {at(i, j), at(i + 1, j), at(i + 1, j + 1)}, 1,
                                         1.0e6, 2.0e3, 0.3, {0.0, 0.0, 0.0}, 0.0, 1.0e9, 0.001);
                model.addMembraneElement(QStringLiteral("m"), {at(i, j), at(i + 1, j + 1), at(i, j + 1)}, 1,
                                         1.0e6, 2.0e3, 0.3, {0.0, 0.0, 0.0}, 0.0, 1.0e9, 0.001);
            }
        }
        const double cableArea = 3.14159265358979 * 0.25 * 0.05 * 0.05;
        const double mastArea = 3.14159265358979 * 0.25 * 0.30 * 0.30;
        const auto cable = [&](int a, int b, double area) {
            const int id = model.addElement(QStringLiteral("c"), a, b, 1, QStringLiteral("cable"), 1.0e8, 1.0);
            model.updateElementMaterial(id, 1.6e11, area, 7850.0);
        };
        for (int k = 0; k + 1 < n; ++k) {
            cable(at(k, 0), at(k + 1, 0), cableArea);
            cable(at(k, n - 1), at(k + 1, n - 1), cableArea);
            cable(at(0, k), at(0, k + 1), cableArea);
            cable(at(n - 1, k), at(n - 1, k + 1), cableArea);
        }
        // 高点：桅杆 + 两根背索；低点：一根地锚索。
        const int corners[4][2] = {{0, 0}, {n - 1, n - 1}, {0, n - 1}, {n - 1, 0}};
        for (int c = 0; c < 4; ++c) {
            const double sx = corners[c][0] == 0 ? -1.0 : 1.0;
            const double sy = corners[c][1] == 0 ? -1.0 : 1.0;
            const int top = at(corners[c][0], corners[c][1]);
            if (c < 2) {
                const int foot = addNode(sx * 11.2, sy * 11.2, 0.0);
                const int strut = model.addElement(QStringLiteral("mast"), foot, top, 1, QStringLiteral("Strut"), 1.0e9, 1.0);
                model.updateElementMaterial(strut, 2.06e11, mastArea, 7850.0);
                cable(top, addNode(sx * 17.0, sy * 12.0, 0.0), cableArea);
                cable(top, addNode(sx * 12.0, sy * 17.0, 0.0), cableArea);
            } else {
                cable(top, addNode(sx * 15.0, sy * 15.0, 0.0), cableArea);
            }
        }
    }

    SceneViewportWidget view;
    view.resize(1280, 800);
    view.show();
    QApplication::processEvents();
    view.setGuiModel(&model);
    view.setDisplaySelection({}, {});
    view.setViewAngles(38.0f, 24.0f);
    QApplication::processEvents();
    SceneViewportWidget::CameraState home = view.cameraState();

    const auto shot = [&](const QString& name, bool sections, bool nodes, float zoom, QPointF pan) {
        SceneViewportWidget::DisplayOptions options = view.displayOptions();
        options.showActualSections = sections;
        options.showNodes = nodes;
        view.setDisplayOptions(options);
        SceneViewportWidget::CameraState camera = home;
        camera.zoomScale = home.zoomScale * zoom;
        camera.panOffset = pan;
        view.setCameraState(camera);
        QApplication::processEvents();
        view.grabFramebuffer();
        const QImage image = view.grabFramebuffer();
        const bool ok = image.save(QStringLiteral("%1/%2.png").arg(shots, name));
        std::printf("%s %s\n", qPrintable(name), ok ? "saved" : "FAILED");
    };
    shot(QStringLiteral("1_default_overall"), false, true, 1.0f, QPointF());
    shot(QStringLiteral("2_section_overall"), true, false, 1.0f, QPointF());
    shot(QStringLiteral("5_section_closeup2"), true, false, 7.0f, QPointF(-2100.0, 600.0));
    shot(QStringLiteral("6_mast_closeup"), true, false, 4.0f, QPointF(280.0, -700.0));
    view.setViewAngles(38.0f, -18.0f);
    QApplication::processEvents();
    {
        SceneViewportWidget::CameraState below = view.cameraState();
        below.zoomScale = home.zoomScale;
        below.panOffset = QPointF();
        home = below;
    }
    shot(QStringLiteral("7_section_below"), true, false, 1.0f, QPointF());
    view.setViewAngles(215.0f, 24.0f);
    QApplication::processEvents();
    {
        SceneViewportWidget::CameraState back = view.cameraState();
        back.zoomScale = home.zoomScale;
        back.panOffset = QPointF();
        home = back;
    }
    shot(QStringLiteral("8_section_back"), true, false, 1.0f, QPointF());
    return 0;
}
