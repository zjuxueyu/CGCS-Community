// 外观探针：不同直径的拉索（1×7、1×19、1×37、1×61、1×91 各一根，带垂度的多段折线）和一根钢杆，
// 保存实际截面模式下远、中、近三档截图，用来看钢绞线纹理、分段处是否连续、远看是否闪烁。
// 运行：python tests/run_solid_modeling_integration_tests.py --source tests/CableStrandLookProbe.cpp
//           --work-dir build/cable-strand-look --shots DIR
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
    const auto addNode = [&](double x, double y, double z) {
        const int owner = model.addSingleNodePrecise(QStringLiteral("n"), gt::math::Vector3(x, y, z));
        return model.findGeneralizedNode(owner)->subnodes.front().id;
    };
    const double pi = 3.14159265358979;
    QVector<int> selectedCable;
    {
        auto guard = model.beginBulkMutation();
        const double diameters[] = {0.015, 0.028, 0.040, 0.052, 0.064};
        const int pieces = 10;
        double y = 0.0;
        for (double diameter : diameters) {
            int previous = -1;
            for (int k = 0; k <= pieces; ++k) {
                const double t = static_cast<double>(k) / pieces;
                const int node = addNode(-1.0 + 2.0 * t, y, 0.5 - 0.25 * 4.0 * t * (1.0 - t));
                if (previous >= 0) {
                    const int id = model.addElement(QStringLiteral("c"), previous, node, 1,
                                                    QStringLiteral("cable"), 1.0e8, 1.0);
                    model.updateElementMaterial(id, 1.6e11, pi * 0.25 * diameter * diameter, 7850.0);
                    if (diameter == diameters[3]) {
                        selectedCable.push_back(id);
                    }
                }
                previous = node;
            }
            y += 0.16;
        }
        const int strut = model.addElement(QStringLiteral("s"), addNode(-1.0, y, 0.5), addNode(1.0, y, 0.5), 1,
                                           QStringLiteral("Strut"), 1.0e9, 1.0);
        model.updateElementMaterial(strut, 2.06e11, pi * 0.25 * 0.06 * 0.06, 7850.0);
    }

    SceneViewportWidget view;
    view.resize(1280, 800);
    view.show();
    QApplication::processEvents();
    view.setGuiModel(&model);
    view.setDisplaySelection({}, {});
    SceneViewportWidget::DisplayOptions options = view.displayOptions();
    options.showActualSections = true;
    options.showNodes = false;
    view.setDisplayOptions(options);

    const auto shot = [&](const QString& name, float yaw, float pitch, float zoom, QPointF pan) {
        view.setViewAngles(yaw, pitch);
        QApplication::processEvents();
        SceneViewportWidget::CameraState camera = view.cameraState();
        camera.zoomScale = zoom;
        camera.panOffset = pan;
        view.setCameraState(camera);
        QApplication::processEvents();
        view.grabFramebuffer();
        const QImage image = view.grabFramebuffer();
        const bool ok = image.save(QStringLiteral("%1/%2.png").arg(shots, name));
        std::printf("%s %s\n", qPrintable(name), ok ? "saved" : "FAILED");
    };
    shot(QStringLiteral("s1_far"), 38.0f, 24.0f, 1.0f, QPointF());
    shot(QStringLiteral("s2_mid"), 38.0f, 24.0f, 3.0f, QPointF());
    shot(QStringLiteral("s3_near"), 38.0f, 24.0f, 8.0f, QPointF());
    shot(QStringLiteral("s4_macro"), 38.0f, 24.0f, 20.0f, QPointF());
    shot(QStringLiteral("s5_side_near"), 80.0f, 8.0f, 8.0f, QPointF());
    shot(QStringLiteral("s6_top_near"), 20.0f, 70.0f, 8.0f, QPointF());
    shot(QStringLiteral("s7_back_near"), 215.0f, 24.0f, 8.0f, QPointF());
    view.setDisplaySelection({}, selectedCable);
    shot(QStringLiteral("s8_selected"), 38.0f, 24.0f, 5.0f, QPointF());
    return 0;
}
