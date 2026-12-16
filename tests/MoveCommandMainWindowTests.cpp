// 主界面“移动”命令（类似 AutoCAD MOVE）：选中广义节点后在绘图区先点基点、再点第二点即平移，
// 不弹对话框。检查虚影（移动部分随鼠标、与不动部分相连的单元画成一端固定的线）、键入
// @dx,dy,dz 相对基点、Esc/撤销取消、再次执行移动时取消上一次、移动可撤销。构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/MoveCommandMainWindowTests.cpp
//          --work-dir build/move-command-tests [--shots DIR]
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDir>
#include <QEventLoop>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>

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
ACCESS(SelectedSubnodes, QVector<int> MainWindow::*, MainWindow::selectedSubnodeIds_)
ACCESS(StatusOverride, QString MainWindow::*, MainWindow::statusOverrideText_)
ACCESS(TabChanged, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(RefreshScene, void (MainWindow::*)(bool), MainWindow::refreshSceneModelBindings)
ACCESS(MoveSelection, void (MainWindow::*)(), MainWindow::handleMoveSelection)
ACCESS(UndoModelling, void (MainWindow::*)(), MainWindow::handleUndoModelling)
ACCESS(SelectedOwners, QVector<int> (MainWindow::*)() const, MainWindow::selectedOwnerNodeIds)
ACCESS(ViewportPreview, SceneViewportWidget::PlacementPreview SceneViewportWidget::*,
       SceneViewportWidget::placementPreview_)
ACCESS(ViewportHighlight, QVector<int> SceneViewportWidget::*, SceneViewportWidget::highlightedOwnerIds_)
ACCESS(ViewportPlacementSettings, SceneViewportWidget::PlacementSettings SceneViewportWidget::*,
       SceneViewportWidget::placementSettings_)
#undef ACCESS

// The undo stack's element type (ModellingUndoEntry) is private: deduce it instead of naming it.
std::size_t undoStackSize(const MainWindow& window);
template<auto Stack> struct UndoStackAccess {
    friend std::size_t undoStackSize(const MainWindow& window) { return (window.*Stack).size(); }
};
template struct UndoStackAccess<&MainWindow::modellingUndoStack_>;

int moveChecks = 0;

void check(bool value, const std::string& message) {
    ++moveChecks;
    std::cout << "  [" << moveChecks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

void drainEvents(int ms) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

bool near(const QVector3D& a, const QVector3D& b) {
    return (a - b).length() < 1.0e-5f;
}

struct Fixture {
    int ownerA = 0;
    int ownerB = 0;
    int ownerC = 0;
    int subnodeA = 0;
    int subnodeB = 0;
    int subnodeC = 0;
};

int firstSubnode(const gt::model::GuiModel& model, int ownerId) {
    const auto* node = model.findGeneralizedNode(ownerId);
    if (node == nullptr || node->subnodes.empty()) {
        throw std::runtime_error("fixture node has no subnode");
    }
    return node->subnodes.front().id;
}

QVector3D position(MainWindow& window, int subnodeId) {
    const auto* subnode = (window.*member(WindowModel{})).findSubnode(subnodeId);
    if (subnode == nullptr) {
        throw std::runtime_error("subnode disappeared");
    }
    return subnode->localCoord;
}

// A(0,0,0) — B(1,0,0) — C(5,5,0)：两根索；另有一个立方体刚体放在远处。
Fixture installModel(MainWindow& window) {
    gt::model::GuiModel model;
    Fixture fixture;
    fixture.ownerA = model.addSingleNode(QStringLiteral("A"), QVector3D(0.0f, 0.0f, 0.0f));
    fixture.ownerB = model.addSingleNode(QStringLiteral("B"), QVector3D(1.0f, 0.0f, 0.0f));
    fixture.ownerC = model.addSingleNode(QStringLiteral("C"), QVector3D(5.0f, 5.0f, 0.0f));
    model.addCuboidNode(QStringLiteral("Box"), QVector3D(-4.0f, 3.0f, 0.0f), 1.0, 1.0, 1.0);
    fixture.subnodeA = firstSubnode(model, fixture.ownerA);
    fixture.subnodeB = firstSubnode(model, fixture.ownerB);
    fixture.subnodeC = firstSubnode(model, fixture.ownerC);
    QString error;
    if (model.addElement(QStringLiteral("AB"), fixture.subnodeA, fixture.subnodeB, 1, QStringLiteral("cable"),
                         1.0e5, 1.0, 0.0, 0.0, &error) <= 0
        || model.addElement(QStringLiteral("BC"), fixture.subnodeB, fixture.subnodeC, 1, QStringLiteral("cable"),
                            1.0e5, 6.4, 0.0, 0.0, &error) <= 0) {
        throw std::runtime_error(("fixture elements: " + error).toStdString());
    }
    window.*member(WindowModel{}) = std::move(model);
    (window.*member(RefreshScene{}))(true);
    (window.*member(TabChanged{}))(0);  // ModellingTab
    drainEvents(150);
    return fixture;
}

void selectSubnodes(MainWindow& window, const QVector<int>& subnodeIds) {
    window.*member(SelectedSubnodes{}) = subnodeIds;
}

void startMove(MainWindow& window) {
    (window.*member(MoveSelection{}))();
    drainEvents(30);
}

void click(SceneViewportWidget* viewport, const QVector3D& point) {
    emit viewport->placementClicked(point, 0, 2);
    drainEvents(60);
}

void type(SceneViewportWidget* viewport, const QString& text) {
    for (const QChar character : text) {
        const Qt::KeyboardModifiers modifiers =
            character == QLatin1Char('@') ? Qt::ShiftModifier : Qt::NoModifier;
        QKeyEvent event(QEvent::KeyPress, 0, modifiers, QString(character));
        viewport->handlePlacementKey(&event);
    }
    QKeyEvent enter(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier, QStringLiteral("\r"));
    viewport->handlePlacementKey(&enter);
    drainEvents(60);
}

void run(MainWindow& window, const QString& shotsDir) {
    SceneViewportWidget* viewport = window.*member(WindowViewport{});
    check(viewport != nullptr, "main window has a viewport");
    const auto undoDepth = [&window]() { return undoStackSize(window); };
    const auto status = [&window]() { return window.*member(StatusOverride{}); };
    const auto preview = [viewport]() -> const SceneViewportWidget::PlacementPreview& {
        return viewport->*member(ViewportPreview{});
    };

    // 1. 两点移动：A、B 平移，C 不动；第二点之前模型不变，命令结束后状态复原、可撤销。
    Fixture fixture = installModel(window);
    selectSubnodes(window, {fixture.subnodeA, fixture.subnodeB});
    const std::size_t undoBefore = undoDepth();
    startMove(window);
    check(viewport->pickMode() == SceneViewportWidget::PickMode::Placement, "move starts viewport point placement");
    check(QApplication::activeModalWidget() == nullptr, "move opens no dialog");
    check(status() == QStringLiteral("移动：指定基点"), "status asks for the base point");
    check((viewport->*member(ViewportHighlight{})).size() == 2, "the two moving nodes are highlighted");
    check(preview().vertices.empty(), "no ghost before the base point");
    const auto snapsFaceCentres = [viewport]() {
        return (viewport->*member(ViewportPlacementSettings{})).snapFilter.faceCenter;
    };
    check(snapsFaceCentres(), "base point can snap to face centres");

    click(viewport, QVector3D(1.0f, 0.0f, 0.0f));
    check(status() == QStringLiteral("移动：指定第二个点"), "status asks for the second point");
    check(snapsFaceCentres(), "second point can snap to face centres");
    check(viewport->pickMode() == SceneViewportWidget::PickMode::Placement, "still placing after the base point");
    check(near(position(window, fixture.subnodeA), QVector3D(0.0f, 0.0f, 0.0f)),
          "the model is unchanged after the base point");
    const SceneViewportWidget::PlacementPreview& ghost = preview();
    check(ghost.vertices.size() == 2 && ghost.markerPoints.size() == 2, "ghost carries the two moving subnodes");
    check(ghost.fixedPoints.size() == 1 && near(ghost.fixedPoints.front(), QVector3D(1.0f, 0.0f, 0.0f)),
          "rubber band starts at the base point");
    check(ghost.edges.size() == 1, "cable AB moves with the ghost");
    check(ghost.anchoredEdges.size() == 1 && near(ghost.anchoredEdges.front().first, QVector3D(5.0f, 5.0f, 0.0f)),
          "cable BC is drawn from the fixed node C to the moving ghost");
    bool offsetsRelativeToBase = false;
    for (const QVector3D& vertex : ghost.vertices) {
        offsetsRelativeToBase = offsetsRelativeToBase || near(vertex, QVector3D(-1.0f, 0.0f, 0.0f));
    }
    check(offsetsRelativeToBase, "ghost vertices are given relative to the base point");

    if (!shotsDir.isEmpty()) {
        const QPointF cursor(viewport->width() * 0.62, viewport->height() * 0.38);
        QMouseEvent move(QEvent::MouseMove, cursor, viewport->mapToGlobal(cursor), Qt::NoButton, Qt::NoButton,
                         Qt::NoModifier);
        QApplication::sendEvent(viewport, &move);
        drainEvents(120);
        viewport->grabFramebuffer().save(QDir(shotsDir).filePath(QStringLiteral("move-ghost.png")));
    }

    click(viewport, QVector3D(3.0f, 3.0f, 1.0f));
    check(near(position(window, fixture.subnodeA), QVector3D(2.0f, 3.0f, 1.0f))
              && near(position(window, fixture.subnodeB), QVector3D(3.0f, 3.0f, 1.0f)),
          "A and B move by second point - base point");
    check(near(position(window, fixture.subnodeC), QVector3D(5.0f, 5.0f, 0.0f)), "unselected C stays put");
    check(viewport->pickMode() == SceneViewportWidget::PickMode::None, "the command ends after the second point");
    check(status().isEmpty(), "status prompt is cleared");
    check((viewport->*member(ViewportHighlight{})).isEmpty(), "move highlight is cleared");
    check(undoDepth() == undoBefore + 1, "one undo snapshot per move");

    click(viewport, QVector3D(9.0f, 9.0f, 9.0f));
    check(near(position(window, fixture.subnodeA), QVector3D(2.0f, 3.0f, 1.0f)),
          "a later viewport click no longer moves anything");

    (window.*member(UndoModelling{}))();
    drainEvents(60);
    check(near(position(window, fixture.subnodeA), QVector3D(0.0f, 0.0f, 0.0f))
              && near(position(window, fixture.subnodeB), QVector3D(1.0f, 0.0f, 0.0f)),
          "undo restores the moved nodes");

    // 2. 第二点键入 @dx,dy,dz：相对基点。
    fixture = installModel(window);
    selectSubnodes(window, {fixture.subnodeC});
    startMove(window);
    click(viewport, QVector3D(5.0f, 5.0f, 0.0f));
    type(viewport, QStringLiteral("@1,-2,0.5"));
    check(near(position(window, fixture.subnodeC), QVector3D(6.0f, 3.0f, 0.5f)), "typed @dx,dy,dz moves relative to the base");
    check(viewport->pickMode() == SceneViewportWidget::PickMode::None, "typed second point ends the command");

    // 3. 基点与第二点都键入绝对坐标：按两点之差平移。
    selectSubnodes(window, {fixture.subnodeC});
    startMove(window);
    type(viewport, QStringLiteral("6,3,0.5"));
    type(viewport, QStringLiteral("7,1,0.5"));
    check(near(position(window, fixture.subnodeC), QVector3D(7.0f, 1.0f, 0.5f)),
          "typed absolute base and second point move by their difference");

    // 4. 指定基点后 Esc（结束拾取）取消，之后的单击不再移动。
    fixture = installModel(window);
    selectSubnodes(window, {fixture.subnodeA});
    const std::size_t undoBeforeCancel = undoDepth();
    startMove(window);
    click(viewport, QVector3D(0.0f, 0.0f, 0.0f));
    QKeyEvent escape(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(viewport, &escape);
    drainEvents(60);
    check(viewport->pickMode() == SceneViewportWidget::PickMode::None, "Esc ends the move command");
    check(status().isEmpty() && (viewport->*member(ViewportHighlight{})).isEmpty(), "Esc clears prompt and highlight");
    click(viewport, QVector3D(4.0f, 0.0f, 0.0f));
    check(near(position(window, fixture.subnodeA), QVector3D(0.0f, 0.0f, 0.0f)), "cancelled move leaves the model alone");
    check(undoDepth() == undoBeforeCancel, "cancelled move adds no undo snapshot");

    // 5. 重新执行移动会取消上一次：只有第二次的选择被移动。
    selectSubnodes(window, {fixture.subnodeA});
    startMove(window);
    click(viewport, QVector3D(0.0f, 0.0f, 0.0f));
    selectSubnodes(window, {fixture.subnodeC});
    startMove(window);
    check(status() == QStringLiteral("移动：指定基点"), "restarted move asks for a new base point");
    click(viewport, QVector3D(5.0f, 5.0f, 0.0f));
    click(viewport, QVector3D(5.0f, 7.0f, 0.0f));
    check(near(position(window, fixture.subnodeA), QVector3D(0.0f, 0.0f, 0.0f)), "the abandoned move does not apply");
    check(near(position(window, fixture.subnodeC), QVector3D(5.0f, 7.0f, 0.0f)), "the restarted move applies");

    // 6. 第二点与基点重合：不改模型、不留撤销快照。
    const std::size_t undoBeforeZero = undoDepth();
    selectSubnodes(window, {fixture.subnodeB});
    startMove(window);
    click(viewport, QVector3D(1.0f, 0.0f, 0.0f));
    click(viewport, QVector3D(1.0f, 0.0f, 0.0f));
    check(viewport->pickMode() == SceneViewportWidget::PickMode::None && undoDepth() == undoBeforeZero,
          "a zero move ends without an undo snapshot");

    // 7. 没有选择时不进入拾取（提示框在测试里自动关闭）。
    // 没有命令时 Esc 清空模型树与绘图区的选择（模型树选择优先于子节点选择）。
    QKeyEvent clearSelection(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(viewport, &clearSelection);
    drainEvents(30);
    check((window.*member(SelectedOwners{}))().isEmpty(), "Esc without a command clears the selection");
    QTimer::singleShot(50, []() {
        if (QWidget* modal = QApplication::activeModalWidget()) {
            modal->close();
        }
    });
    startMove(window);
    drainEvents(80);
    check(viewport->pickMode() == SceneViewportWidget::PickMode::None, "move without a selection does not start");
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
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-MoveCommand"));
    QCoreApplication::setApplicationName(QStringLiteral("MoveCommand"));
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
        std::cout << "MoveCommandMainWindowTests passed " << moveChecks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << moveChecks << " checks)\n";
        code = 1;
    }
    // Closing the window would ask to save the modified project.
    std::_Exit(code);
}
