// 建单元时的光标预览（同几何模块画直线）：节点拾取期间光标下可拾取的节点画青色方框，
// 光标旁的提示框显示“指定起点/指定下一点”与节点坐标；已选节点到光标画虚线。
// 检查线单元、梁单元的提示与锚点随选择推进，以及悬停方框画在节点上。构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/ElementPickPreviewMainWindowTests.cpp
//          --work-dir build/element-pick-preview-tests [--shots DIR]
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "managers/ElementCreationManager.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDir>
#include <QEventLoop>
#include <QImage>
#include <QMouseEvent>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(WindowViewport, SceneViewportWidget* MainWindow::*, MainWindow::viewport_)
ACCESS(ElementManager, ElementCreationManager* MainWindow::*, MainWindow::elementCreationManager_)
ACCESS(TabChanged, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(RefreshScene, void (MainWindow::*)(bool), MainWindow::refreshSceneModelBindings)
ACCESS(AddElement, void (MainWindow::*)(), MainWindow::handleAddElement)
ACCESS(AddBeamElement, void (MainWindow::*)(), MainWindow::handleAddBeamElement)
ACCESS(StartBeamPick, void (MainWindow::*)(), MainWindow::startBeamElementSubnodePick)
ACCESS(BeamEndpoints,QVector<int> MainWindow::*, MainWindow::beamElementDialogSubnodeIds_)
ACCESS(GuidePrompt,QString SceneViewportWidget::*, SceneViewportWidget::subnodePickPrompt_)
ACCESS(GuideAnchor, int SceneViewportWidget::*, SceneViewportWidget::subnodePickAnchorId_)
ACCESS(CursorInside, bool SceneViewportWidget::*, SceneViewportWidget::pickCursorInside_)
#undef ACCESS

int previewChecks = 0;

void check(bool value, const std::string& message) {
    ++previewChecks;
    std::cout << "  [" << previewChecks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

void drainEvents(int ms) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

struct Fixture {
    int subnodeA = 0;
    int subnodeB = 0;
    int subnodeC = 0;
    QVector3D a;
    QVector3D b;
    QVector3D c;
};

int firstSubnode(const gt::model::GuiModel& model, int ownerId) {
    const auto* node = model.findGeneralizedNode(ownerId);
    if (node == nullptr || node->subnodes.empty()) {
        throw std::runtime_error("fixture node has no subnode");
    }
    return node->subnodes.front().id;
}

// 三个单节点 A(0,0,0)、B(4,0,0)、C(4,3,0)，没有单元。
Fixture installModel(MainWindow& window) {
    gt::model::GuiModel model;
    Fixture fixture;
    fixture.a = QVector3D(0.0f, 0.0f, 0.0f);
    fixture.b = QVector3D(4.0f, 0.0f, 0.0f);
    fixture.c = QVector3D(4.0f, 3.0f, 0.0f);
    fixture.subnodeA = firstSubnode(model, model.addSingleNode(QStringLiteral("A"), fixture.a));
    fixture.subnodeB = firstSubnode(model, model.addSingleNode(QStringLiteral("B"), fixture.b));
    fixture.subnodeC = firstSubnode(model, model.addSingleNode(QStringLiteral("C"), fixture.c));
    window.*member(WindowModel{}) = std::move(model);
    (window.*member(RefreshScene{}))(true);
    (window.*member(TabChanged{}))(0);  // ModellingTab
    drainEvents(150);
    return fixture;
}

QPointF screenOf(SceneViewportWidget* viewport, const QVector3D& point) {
    return static_cast<gt::geometry::GeometryViewLayer::Host*>(viewport)->layerProjectToScreen(point);
}

void hover(SceneViewportWidget* viewport, const QPointF& cursor) {
    QMouseEvent move(QEvent::MouseMove, cursor, viewport->mapToGlobal(cursor), Qt::NoButton, Qt::NoButton,
                     Qt::NoModifier);
    QApplication::sendEvent(viewport, &move);
    drainEvents(80);
}

// 以 center 为中心、半边长 halfSize 的方框边上，接近拾取方框颜色 (80,220,255) 的像素数。
int cyanBoxPixels(const QImage& image, const QPointF& center, double halfSize) {
    int count = 0;
    const int r = static_cast<int>(std::lround(halfSize));
    const int cx = static_cast<int>(std::lround(center.x() * image.devicePixelRatio()));
    const int cy = static_cast<int>(std::lround(center.y() * image.devicePixelRatio()));
    for (int dy = -r - 2; dy <= r + 2; ++dy) {
        for (int dx = -r - 2; dx <= r + 2; ++dx) {
            const bool onEdge = std::abs(std::abs(dx) - r) <= 2 || std::abs(std::abs(dy) - r) <= 2;
            const int x = cx + dx;
            const int y = cy + dy;
            if (!onEdge || x < 0 || y < 0 || x >= image.width() || y >= image.height()) {
                continue;
            }
            const QColor color = image.pixelColor(x, y);
            if (std::abs(color.red() - 80) < 40 && std::abs(color.green() - 220) < 40 && std::abs(color.blue() - 255) < 40) {
                ++count;
            }
        }
    }
    return count;
}

void save(SceneViewportWidget* viewport, const QString& shotsDir, const QString& name, QImage* imageOut = nullptr) {
    const QImage image = viewport->grabFramebuffer();
    if (imageOut != nullptr) {
        *imageOut = image;
    }
    if (!shotsDir.isEmpty()) {
        image.save(QDir(shotsDir).filePath(name));
    }
}

void run(MainWindow& window, const QString& shotsDir) {
    const Fixture fixture = installModel(window);
    SceneViewportWidget* viewport = window.*member(WindowViewport{});
    const double ui = gt::ui::UiScale::instance().scale();

    // —— 线单元 ——
    (window.*member(AddElement{}))();
    drainEvents(120);
    check(viewport->pickMode() == SceneViewportWidget::PickMode::Subnode, "line element creation starts a subnode pick");
    check(viewport->*member(GuidePrompt{}) == QStringLiteral("指定起点"), "first prompt is 指定起点");
    check(viewport->*member(GuideAnchor{}) == 0, "no rubber band before the first node");

    const QPointF screenA = screenOf(viewport, fixture.a);
    const QPointF screenB = screenOf(viewport, fixture.b);
    const QPointF screenC = screenOf(viewport, fixture.c);
    hover(viewport, screenA + QPointF(4.0, 3.0));
    check(viewport->*member(CursorInside{}), "the viewport tracks the cursor during the pick");
    QImage image;
    save(viewport, shotsDir, QStringLiteral("element-pick-hover-start.png"), &image);
    check(cyanBoxPixels(image, screenA, 6.0 * ui * image.devicePixelRatio()) >= 12,
          "hovering near A draws the pick box on A (before any click)");
    check(cyanBoxPixels(image, screenB, 6.0 * ui * image.devicePixelRatio()) == 0, "no pick box on B");

    emit viewport->subnodePicked(fixture.subnodeA);
    drainEvents(60);
    check(viewport->*member(GuidePrompt{}) == QStringLiteral("指定下一点"), "after A the cable asks for the next point");
    check(viewport->*member(GuideAnchor{}) == fixture.subnodeA, "rubber band starts at A");

    hover(viewport, (screenA + screenC) * 0.5 + QPointF(-30.0, 25.0));
    save(viewport, shotsDir, QStringLiteral("element-pick-rubber-free.png"), &image);
    check(cyanBoxPixels(image, screenB, 6.0 * ui * image.devicePixelRatio()) == 0, "no pick box away from nodes");

    hover(viewport, screenB + QPointF(-3.0, 4.0));
    save(viewport, shotsDir, QStringLiteral("element-pick-rubber-snapped.png"), &image);
    check(cyanBoxPixels(image, screenB, 6.0 * ui * image.devicePixelRatio()) >= 12, "hovering B draws the pick box on B");

    emit viewport->subnodePicked(fixture.subnodeB);
    drainEvents(60);
    check(viewport->*member(GuideAnchor{}) == fixture.subnodeB, "rubber band moves on to the last node B");

    QEvent leave(QEvent::Leave);
    QApplication::sendEvent(viewport, &leave);
    drainEvents(40);
    check(!(viewport->*member(CursorInside{})), "leaving the viewport hides the cursor preview");

    ElementCreationManager* manager = window.*member(ElementManager{});
    manager->close();
    drainEvents(60);
    check(viewport->pickMode() == SceneViewportWidget::PickMode::None, "closing the dialog ends the pick");
    check((viewport->*member(GuidePrompt{})).isEmpty() && viewport->*member(GuideAnchor{}) == 0,
          "ending the pick clears the guide");

    // —— 梁单元 ——新建时对话框按模型预填两个端点：此时只显示节点读数，不画虚线。
    (window.*member(AddBeamElement{}))();
    drainEvents(120);
    check(viewport->pickMode() == SceneViewportWidget::PickMode::Subnode, "beam element creation starts a subnode pick");
    if ((window.*member(BeamEndpoints{})).size() == 2) {
        check((viewport->*member(GuidePrompt{})).isEmpty() && viewport->*member(GuideAnchor{}) == 0,
              "beam: with both endpoints prefilled only the node readout remains");
    }
    window.*member(BeamEndpoints{}) = {};
    (window.*member(StartBeamPick{}))();
    drainEvents(60);
    check(viewport->*member(GuidePrompt{}) == QStringLiteral("指定起点"), "beam: no endpoint yet -> 指定起点");
    emit viewport->subnodePicked(fixture.subnodeA);
    drainEvents(60);
    check(viewport->*member(GuidePrompt{}) == QStringLiteral("指定终点") && viewport->*member(GuideAnchor{}) == fixture.subnodeA,
          "beam: after A it asks for the end point with a rubber band from A");
    hover(viewport, screenC + QPointF(3.0, -3.0));
    save(viewport, shotsDir, QStringLiteral("beam-pick-rubber-snapped.png"), &image);
    check(cyanBoxPixels(image, screenC, 6.0 * ui * image.devicePixelRatio()) >= 12, "beam: hovering C draws the pick box on C");
    emit viewport->subnodePicked(fixture.subnodeC);
    drainEvents(60);
    check((viewport->*member(GuidePrompt{})).isEmpty() && viewport->*member(GuideAnchor{}) == 0,
          "beam: both endpoints chosen, only the node readout remains");
}

} // namespace

int main(int argc, char** argv) {
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(format);
    std::cout << std::unitbuf;
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-ElementPickPreview"));
    QCoreApplication::setApplicationName(QStringLiteral("ElementPickPreview"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    const QString shotsDir = argc > 1 ? QString::fromLocal8Bit(argv[1]) : QString();
    if (!shotsDir.isEmpty()) {
        QDir().mkpath(shotsDir);
    }
    int code = 0;
    try {
        MainWindow window;
        window.resize(1600, 960);
        window.show();
        drainEvents(300);
        run(window, shotsDir);
        std::cout << "ElementPickPreviewMainWindowTests passed " << previewChecks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << previewChecks << " checks)\n";
        code = 1;
    }
    // Closing the window would ask to save the modified project.
    std::_Exit(code);
}
