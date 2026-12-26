// Exercise both the menu and the 3D master switch with a real desktop GL viewport.
#include "MainWindow.h"
#include "ui/UiScale.h"
#include <QAction>
#include <QApplication>
#include <QMenu>
#include <QSettings>
#include <QStandardPaths>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QToolButton>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}
}

int main(int argc, char** argv) try {
    using gt::rendering::RenderMode;
    QStandardPaths::setTestModeEnabled(true);
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    format.setStencilBufferSize(8);
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc, argv);
    QTemporaryDir prefs;
    check(prefs.isValid(), "settings directory");
    app.setOrganizationName("CGCS-tests");
    app.setApplicationName("Wireframe");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, prefs.path());
    app.setStyle("Fusion");
    gt::ui::UiScale::instance().initialize(app.primaryScreen());
    MainWindow window;
    window.setAttribute(Qt::WA_ShowWithoutActivating);
    window.resize(1536, 940);
    window.move(-12000, -12000);
    window.show();
    window.move(-12000, -12000);
    app.processEvents();
    auto* viewport = window.findChild<SceneViewportWidget*>();
    auto* menu = window.findChild<QMenu*>("viewportRenderModeMenu");
    auto* wire = window.findChild<QAction*>("renderModeWireframe");
    auto* master = menu ? qobject_cast<QToolButton*>(menu->parentWidget()) : nullptr;
    check(viewport && master && wire, "viewport menu");
    QAction* rigid = nullptr;
    QAction* sections = nullptr;
    for (auto* action : menu->actions()) {
        const auto kind = action->property("threeDimensionalMode").toString();
        if (kind == "rigidBody") rigid = action;
        if (kind == "actualSection") sections = action;
    }
    check(rigid && sections, "geometry switches");
    auto checkWire = [&] {
        const auto options = viewport->displayOptions();
        check(!master->isChecked() && wire->isChecked() && !options.showSolidEdges
              && !options.showActualSections && viewport->renderSettings().mode == RenderMode::Wireframe,
              "wireframe must turn off solid meshes and physical sections");
    };
    checkWire();
    rigid->trigger();
    checkWire();
    check(!rigid->isChecked() && sections->isChecked(), "remember disabled component");
    master->click();
    check(!viewport->displayOptions().showSolidEdges && viewport->displayOptions().showActualSections,
          "3D must remember which component to enable");
    master->click();
    checkWire();
    rigid->trigger();
    check(master->isChecked() && viewport->displayOptions().showSolidEdges, "explicitly enable rigid 3D");
    wire->trigger();
    checkWire();

    const auto args = app.arguments();
    QString error;
    const bool loaded = args.size() > 1 ? window.loadProjectFromPath(args[1], &error)
                                        : window.loadDriveExample("backflip", &error);
    if (!loaded) throw std::runtime_error(error.toStdString());
    app.processEvents();
    wire->trigger();
    checkWire();
    viewport->setViewAngles(-68, 24);
    app.processEvents();
    const auto render = [&] {
        auto image = viewport->renderToImage({1280, 720});
        check(!image.isNull() && !viewport->studioRendered(), "wireframe rendering");
        return image;
    };
    // Before rendering modes existed the ordinary renderer received both 3D flags off.
    // Changing only the mode label must not change any pixel in that view.
    auto compare = [&](const QString& suffix) {
        const auto actual = render();
        auto settings = viewport->renderSettings();
        settings.mode = RenderMode::Engineering;
        viewport->setRenderSettings(settings);
        const auto legacy = render();
        settings.mode = RenderMode::Wireframe;
        viewport->setRenderSettings(settings);
        check(actual == legacy, "wireframe differs from original 3D-off renderer");
        if (args.size() > 2) check(actual.save(args[2] + suffix + ".png"), "capture");
    };
    compare("");
    const auto& owners = viewport->displayedModel()->generalizedNodes();
    if (!owners.empty()) {
        viewport->setDisplaySelection({owners.front().id}, {});
        compare("-selected");
    }
    window.hide();
    std::cout << "PASS 3D-off drawing, selection and menu switches\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
