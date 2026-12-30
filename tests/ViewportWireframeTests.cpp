// Exercise both the menu and the 3D master switch with a real desktop GL viewport.
#include "MainWindow.h"
#include "ui/UiScale.h"
#include <QAction>
#include <QApplication>
#include <QMenu>
#include <QMouseEvent>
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

void sendMouse(SceneViewportWidget& view, QEvent::Type type, const QPointF& pos) {
    QMouseEvent event(type, pos, view.mapToGlobal(pos),
                      type == QEvent::MouseMove ? Qt::NoButton : Qt::LeftButton,
                      type == QEvent::MouseButtonRelease ? Qt::NoButton : Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(&view, &event);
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
    gt::model::Element cable;
    cable.id = 1;
    cable.role = "Cable";
    cable.subnodeIds = {12, 21, 29}; // endpoints and an intermediate guide on three different solids
    cable.area = .0001;
    model.replaceData({box(1, -.5f, .85f, "Rigid body"), box(2, -.5f, 0.f, "Rigid body"),
                       box(3, .5f, 0.f, "STL")}, {cable}, {}, {}, {}, {}, {});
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

    QVector<int> pickedOwners, pickedElements;
    QObject::connect(&view, &SceneViewportWidget::boxSelectionRequested, &view,
        [&](const QVector<int>& subnodes, const QVector<int>& elements) {
            pickedOwners = subnodes;
            pickedElements = elements;
        });
    auto visible = [&](const QString& kind) {
        return view.visibleItemsInRegion(QRectF(0., 0., 1., 1.), {kind}, 10);
    };
    auto isolate = [&](bool enabled) {
        auto display = view.displayOptions();
        display.showOnlySelection = enabled;
        view.setDisplayOptions(display);
        capture();
    };
    for (auto mode : {RenderMode::Wireframe, RenderMode::Engineering, RenderMode::Realistic, RenderMode::Presentation}) {
        auto settings = view.renderSettings();
        settings.mode = mode;
        view.setRenderSettings(settings);
        view.setDisplaySelection({}, {1});
        isolate(true);
        view.setDisplaySelection({}, {}); // the eye keeps the captured selection
        check(visible("ownerNode").isEmpty(), "isolating cable revealed its anchor or guide bodies");
        check(visible("lineElement").size() == 1, "isolated cable missing");
        const auto hit = view.hitTestAt(view.layerProjectToScreen({-.43f, -.3f, .37f}));
        check(hit.kind != "ownerNode", "hidden rigid body still pickable");
        const auto end = view.layerProjectToScreen({.8f, -.3f, .6f});
        pickedElements.clear();
        sendMouse(view, QEvent::MouseButtonPress, end);
        sendMouse(view, QEvent::MouseButtonRelease, end);
        check(pickedOwners.isEmpty() && pickedElements == QVector<int>{1}, "endpoint picked a hidden body");
        pickedElements.clear();
        sendMouse(view, QEvent::MouseButtonPress, end + QPointF(15, -15));
        sendMouse(view, QEvent::MouseMove, end - QPointF(15, -15));
        sendMouse(view, QEvent::MouseButtonRelease, end - QPointF(15, -15));
        check(pickedOwners.isEmpty() && pickedElements == QVector<int>{1}, "box picked a hidden body");
        isolate(false);
        check(visible("ownerNode").size() == 3, "eye did not restore all bodies");

        view.setDisplaySelection({2}, {1});
        isolate(true);
        const auto bodies = visible("ownerNode");
        check(bodies.size() == 1 && bodies.front().id == 2, "mixed isolation lost or added bodies");
        isolate(false);
    }
    view.hide();
    std::cout << "PASS cable isolation, front-most hit, rigid selection and clean presentation export\n";
}

void checkPresentationSelection() {
    using namespace gt::model;
    std::vector<GeneralizedNode> nodes;
    auto point = [&](float x, float z) {
        GeneralizedNode node;
        node.id = int(nodes.size()) + 1;
        node.kind = "Single node";
        Subnode marker;
        marker.id = node.id;
        marker.localCoord = QVector3D(x, 0, z);
        marker.preciseLocalCoord = gt::math::Vector3(x, 0, z);
        node.subnodes.push_back(marker);
        nodes.push_back(node);
    };
    for (float z : {.8f, .5f, .2f, -.1f, -.4f}) {
        point(-.85f, z);
        point(.85f, z);
    }
    point(0, -.8f);
    Element cable, rod, membrane;
    cable.id = 1;
    cable.role = "Cable";
    cable.subnodeIds = {1, 2};
    cable.area = .0001;
    rod.id = 2;
    rod.role = "Rod";
    rod.subnodeIds = {3, 4};
    rod.area = .003;
    membrane.id = 3;
    membrane.family = "membrane";
    membrane.subnodeIds = {9, 10, 11};
    BeamElement beam;
    beam.id = 4;
    beam.startSubnodeId = 5;
    beam.endSubnodeId = 6;
    beam.referenceStart = nodes[4].subnodes.front().preciseLocalCoord;
    beam.referenceEnd = nodes[5].subnodes.front().preciseLocalCoord;
    SuperElement super;
    super.id = 5;
    super.subnodeIds = {7, 8};
    super.stiffnessMatrix = gt::math::Matrix::Identity(6, 6);
    Constraint fixed;
    fixed.id = 1;
    fixed.type = "Fixed";
    fixed.subnodeIds = {1};
    fixed.fixedTranslations = {true, true, true};
    PointLoad load;
    load.id = 1;
    load.targetSubnodeId = 1;
    load.groupId = 1;
    load.force = {0, 0, -1};
    load.preciseForce = gt::math::Vector3(0, 0, -1);
    GuiModel model;
    model.replaceData(nodes, {cable, rod, membrane}, {{1, "Load"}}, {load}, {}, {}, {fixed}, {super}, {}, {}, {beam});
    check(model.beamElements().size() == 1 && model.superElements().size() == 1, "presentation fixture");
    SceneViewportWidget view;
    view.setAttribute(Qt::WA_ShowWithoutActivating);
    view.resize(900, 540);
    view.move(-12000, -12000);
    view.setGuiModel(&model);
    auto settings = view.renderSettings();
    settings.mode = gt::rendering::RenderMode::Presentation;
    settings.ground = false;
    view.setRenderSettings(settings);
    view.show();
    view.move(-12000, -12000);
    QApplication::processEvents();
    view.setViewAngles(0, 0);
    auto capture = [&] {
        view.repaint();
        return view.grabFramebuffer();
    };
    const auto original = capture();
    const auto clean = view.renderToImage(view.size());
    check(!original.isNull() && !clean.isNull() && view.studioRendered(), "presentation rendering");
    auto checkSelection = [&](QVector<int> elements, QVector<int> supers, QVector<int> beams, const char* label) {
        view.setDisplaySelection({}, elements, {}, {}, supers, beams);
        const auto selected = capture();
        check(selected != original, label);
        check(view.renderToImage(view.size()) == clean, "element highlight leaked into export");
        check(capture() == selected, "export invalidated presentation highlight");
        view.setDisplaySelection({}, {});
        check(capture() == original, "stale element highlight");
    };
    checkSelection({1}, {}, {}, "cable selection");
    checkSelection({2}, {}, {}, "rod selection");
    checkSelection({3}, {}, {}, "membrane selection");
    checkSelection({}, {}, {4}, "beam selection");
    checkSelection({}, {5}, {}, "super element selection");

    QVector<int> picked;
    bool pickedMarkers = false;
    QObject::connect(&view, &SceneViewportWidget::boxSelectionRequested, &view,
        [&](const QVector<int>& subnodes, const QVector<int>& elements, const QVector<int>& loads,
            const QVector<int>& constraints) {
            picked = elements;
            pickedMarkers = !subnodes.isEmpty() || !loads.isEmpty() || !constraints.isEmpty();
        });
    auto drag = [&](QPointF start, QPointF end) {
        picked.clear();
        sendMouse(view, QEvent::MouseButtonPress, start);
        sendMouse(view, QEvent::MouseMove, end);
        check(capture() != original, "missing selection box");
        check(view.renderToImage(view.size()) == clean, "selection box leaked into export");
        sendMouse(view, QEvent::MouseButtonRelease, end);
        check(capture() == original, "stale selection box");
        check(picked == QVector<int>{1} && !pickedMarkers, "box picked hidden markers or missed the cable");
    };
    const auto left = view.layerProjectToScreen({-.85f, 0, .8f});
    const auto right = view.layerProjectToScreen({.85f, 0, .8f});
    const auto middle = (left + right) / 2.;
    drag(left - QPointF(16, 16), right + QPointF(16, 16));
    drag(middle + QPointF(32, -12), middle + QPointF(-32, 12));
    picked.clear();
    sendMouse(view, QEvent::MouseButtonPress, left);
    sendMouse(view, QEvent::MouseButtonRelease, left);
    check(picked == QVector<int>{1} && !pickedMarkers, "point picked hidden markers or missed the cable");
    check(view.hitTestAt(left).kind == "lineElement", "hidden marker masked the cable endpoint");
    view.hide();
    std::cout << "PASS presentation element highlights, point/window/crossing picks and clean exports\n";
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
    checkPresentationSelection();
    std::cout << "PASS 3D-off drawing, selection and menu switches\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
