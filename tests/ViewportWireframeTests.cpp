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

// Two overlapping boxes check front-most picking, the third checks moving and
// clearing selection without touching the camera or the lighting cache.
void checkRigidSelection() {
    using gt::rendering::RenderMode;
    auto box = [](int id, float x, float y, const QString& kind) {
        gt::model::GeneralizedNode node;
        node.id = id;
        node.kind = kind;
        for (int i = 0; i < 8; ++i) {
            const QVector3D v(x + (i & 1 ? .3f : -.3f), y + (i & 2 ? .3f : -.3f), i & 4 ? .6f : 0.f);
            node.meshVertices.push_back(v);
            gt::model::Subnode marker;
            marker.id = 8 * id + i;
            marker.localCoord = v;
            marker.preciseLocalCoord = gt::math::Vector3(v.x(), v.y(), v.z());
            node.subnodes.push_back(marker);
        }
        node.meshFaces = {{0,2,3}, {0,3,1}, {4,5,7}, {4,7,6}, {0,1,5}, {0,5,4},
                          {2,6,7}, {2,7,3}, {0,4,6}, {0,6,2}, {1,3,7}, {1,7,5}};
        return node;
    };
    gt::model::GuiModel model;
    model.replaceData({box(1, -.5f, .85f, "Rigid body"), box(2, -.5f, 0.f, "Rigid body"),
                       box(3, .5f, 0.f, "STL")}, {}, {}, {}, {}, {}, {});
    SceneViewportWidget view;
    view.setAttribute(Qt::WA_ShowWithoutActivating);
    view.resize(900, 540);
    view.move(-12000, -12000);
    view.setGuiModel(&model);
    auto options = view.displayOptions();
    options.showActualSections = options.showSolidEdges = true;
    options.showNodes = options.showGround = false;
    view.setDisplayOptions(options);
    view.show();
    view.move(-12000, -12000);
    QApplication::processEvents();
    view.setViewAngles(0, 0);
    auto capture = [&] {
        view.repaint();
        const auto image = view.grabFramebuffer();
        check(!image.isNull(), "selected framebuffer");
        return image;
    };
    for (auto mode : {RenderMode::Engineering, RenderMode::Realistic, RenderMode::Presentation}) {
        auto settings = view.renderSettings();
        settings.mode = mode;
        settings.ground = false;
        view.setRenderSettings(settings);
        const auto original = capture();
        check(view.studioRendered() == settings.studio(), "rendering path");
        const auto pick = view.hitTestAt(view.layerProjectToScreen({-.43f, -.3f, .37f}));
        check(pick.ownerId == 2, "front box not picked");
        QImage clean;
        if (mode == RenderMode::Presentation) clean = view.renderToImage({900, 540});
        view.setDisplaySelection({2}, {});
        const auto selected = capture();
        check(selected != original, "missing highlight on a rigid body");
        if (mode == RenderMode::Presentation) {
            check(!clean.isNull() && view.renderToImage({900, 540}) == clean, "highlight leaked into presentation export");
        }
        view.setDisplaySelection({3}, {});
        const auto second = capture();
        check(second != original && second != selected, "moving selection left stale highlight");
        view.setDisplaySelection({2, 3}, {});
        const auto both = capture();
        check(both != selected && both != second, "missing multiple highlights");
        view.setDisplaySelection({}, {});
        check(capture() == original, "highlight remained after deselection");
    }
    view.hide();
    std::cout << "PASS front-most hit, rigid selection and clean presentation export\n";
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
    checkRigidSelection();
    std::cout << "PASS 3D-off drawing, selection and menu switches\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
