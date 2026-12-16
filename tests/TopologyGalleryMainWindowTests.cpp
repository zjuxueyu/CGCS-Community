// 拓扑后处理在真实 MainWindow 上走一遍：运行拓扑寻找后，任务树只有四个阶段节点（基结构、稀疏 LP、
// 剪枝、MILP），选中后绘图区多格显示该阶段所有布置，采用的布置排在最前；滚轮翻页、双击放大、Esc 返回、
// 存盘重开后标记仍在。构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/TopologyGalleryMainWindowTests.cpp
//          --work-dir build/topology-gallery-tests --shots <dir>
#define main topology_finding_tests_main
#include "TopologyFindingTests.cpp"
#undef main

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
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QWheelEvent>

#include <cstdlib>
#include <iostream>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(WindowViewport, SceneViewportWidget* MainWindow::*, MainWindow::viewport_)
ACCESS(WindowTaskTree, QTreeWidget* MainWindow::*, MainWindow::taskTree_)
ACCESS(TopologyState, gt::design::ParameterDesignState MainWindow::*, MainWindow::topologyDesignState_)
ACCESS(TabChanged, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(ModeChanged, void (MainWindow::*)(int), MainWindow::handleDesignModeChanged)
ACCESS(RefreshScene, void (MainWindow::*)(bool), MainWindow::refreshSceneModelBindings)
ACCESS(RunTopology, bool (MainWindow::*)(gt::design::ParameterDesignTask&), MainWindow::executeTopologyFindingTask)
ACCESS(SaveProject, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
#undef ACCESS

int galleryChecks = 0;
QString shotDir;

void check(bool value, const std::string& message) {
    ++galleryChecks;
    std::cout << "  [" << galleryChecks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

void drainEvents(int ms = 60) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

void shot(SceneViewportWidget& view, const QString& name) {
    if (!shotDir.isEmpty()) {
        view.grabFramebuffer().save(QDir(shotDir).filePath(name + QStringLiteral(".png")));
    }
}

QTreeWidgetItem* stageItem(QTreeWidget& tree, const QString& prefix) {
    for (QTreeWidgetItemIterator it(&tree); *it != nullptr; ++it) {
        if ((*it)->text(0).startsWith(prefix)) {
            return *it;
        }
    }
    return nullptr;
}

void sendKey(QWidget& target, int key) {
    QKeyEvent press(QEvent::KeyPress, key, Qt::NoModifier);
    QApplication::sendEvent(&target, &press);
}

// TG_PROJECT=<file>: an existing project (e.g. saved by an older search) opens and every stage
// node can be shown.
void runProject(MainWindow& window, const QString& path) {
    QString error;
    check(window.loadProjectFromPath(path, &error), ("project opens " + error).toStdString());
    (window.*member(TabChanged{}))(1);
    (window.*member(ModeChanged{}))(0);
    drainEvents(300);
    QTreeWidget& tree = *(window.*member(WindowTaskTree{}));
    SceneViewportWidget& view = *(window.*member(WindowViewport{}));
    const QStringList prefixes = {QStringLiteral("① 基结构"), QStringLiteral("② 稀疏 LP"),
                                  QStringLiteral("③ 剪枝"), QStringLiteral("④ MILP")};
    for (int i = 0; i < prefixes.size(); ++i) {
        QTreeWidgetItem* item = stageItem(tree, prefixes[i]);
        check(item != nullptr, ("old project has stage " + prefixes[i] + " " + (item ? item->text(0) : QString())).toStdString());
        tree.setCurrentItem(item);
        drainEvents(250);
        std::cout << "    " << item->text(0).toStdString() << " -> " << (view.galleryActive() ? "grid" : "single view") << '\n';
        shot(view, QStringLiteral("project_stage_%1").arg(i + 1));
    }
}

void run(MainWindow& window) {
    const QString project = qEnvironmentVariable("TG_PROJECT");
    if (!project.isEmpty()) {
        runProject(window, project);
        return;
    }
    // TG_MODEL=prism6: six rigid struts, many LP layouts (the grid scrolls).
    window.*member(WindowModel{}) = qEnvironmentVariable("TG_MODEL") == QStringLiteral("prism6")
                                        ? strutModel(prismStruts(6), true)
                                        : pointStrutModel(prismStruts(4), true);
    (window.*member(RefreshScene{}))(true);
    (window.*member(TabChanged{}))(1);   // DesignTab
    (window.*member(ModeChanged{}))(0);  // TopologyMode
    drainEvents(200);

    auto& state = window.*member(TopologyState{});
    gt::design::ParameterDesignTask* topologyTask = nullptr;
    for (auto& task : state.tasks) {
        if (task.typeKey == QStringLiteral("topologyfinding")) {
            topologyTask = &task;
        }
    }
    check(topologyTask != nullptr, "topology workflow has a topology finding task");
    topologyTask->topologyFindingOptions.mipTimeLimitSeconds = 5.0;
    check((window.*member(RunTopology{}))(*topologyTask), "topology finding runs in the main window");
    drainEvents(300);

    QTreeWidget& tree = *(window.*member(WindowTaskTree{}));
    SceneViewportWidget& view = *(window.*member(WindowViewport{}));
    const QStringList prefixes = {QStringLiteral("① 基结构"), QStringLiteral("② 稀疏 LP"),
                                  QStringLiteral("③ 剪枝"), QStringLiteral("④ MILP")};
    for (const QString& prefix : prefixes) {
        check(stageItem(tree, prefix) != nullptr, ("task tree has stage " + prefix).toStdString());
    }
    check(stageItem(tree, QStringLiteral("搜索过程")) == nullptr, "the step-by-step list is gone");

    for (int i = 0; i < prefixes.size(); ++i) {
        tree.setCurrentItem(stageItem(tree, prefixes[i]));
        drainEvents(250);
        check(view.galleryActive() && view.galleryFocusIndex() < 0,
              ("stage " + prefixes[i] + " shows the grid").toStdString());
        shot(view, QStringLiteral("stage_%1").arg(i + 1));
    }

    // Sparse LP: scroll, enlarge the first (adopted) panel, back with Esc.
    tree.setCurrentItem(stageItem(tree, prefixes[1]));
    drainEvents(250);
    const QPointF firstCell(60.0, 80.0);
    QWheelEvent wheel(QPointF(200.0, 200.0), view.mapToGlobal(QPointF(200.0, 200.0)), QPoint(), QPoint(0, -240),
                      Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
    QApplication::sendEvent(&view, &wheel);
    drainEvents(150);
    shot(view, QStringLiteral("stage_2_scrolled"));
    sendKey(view, Qt::Key_Home);
    drainEvents(100);

    QMouseEvent doubleClick(QEvent::MouseButtonDblClick, firstCell, view.mapToGlobal(firstCell), Qt::LeftButton,
                            Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(&view, &doubleClick);
    drainEvents(200);
    check(view.galleryFocusIndex() == 0, "double click enlarges the first panel");
    shot(view, QStringLiteral("stage_2_focus"));
    sendKey(view, Qt::Key_Escape);
    drainEvents(150);
    check(view.galleryFocusIndex() < 0, "Esc returns to the grid");

    // Leaving the stages restores the single view.
    tree.setCurrentItem(tree.topLevelItem(0));
    drainEvents(200);
    check(!view.galleryActive(), "other task-tree items show the normal view");

    // The hand-over marks survive saving and reopening the project.
    QTemporaryDir projectDir;
    const QString path = QDir(projectDir.path()).filePath(QStringLiteral("gallery.cgcs"));
    check((window.*member(SaveProject{}))(path), "project saves");
    QString error;
    check(window.loadProjectFromPath(path, &error), ("project reopens " + error).toStdString());
    (window.*member(TabChanged{}))(1);
    (window.*member(ModeChanged{}))(0);
    drainEvents(300);
    const auto& reloaded = window.*member(TopologyState{});
    const gt::analysis::TopologyFindingResult* result = nullptr;
    for (const auto& task : reloaded.tasks) {
        if (task.typeKey == QStringLiteral("topologyfinding") && task.hasTopologyFindingResult) {
            result = &task.topologyFindingResult;
        }
    }
    check(result != nullptr, "reopened project keeps the topology result");
    using gt::mainwindow_tasks::TopologyGalleryStage;
    const auto sparse = gt::mainwindow_tasks::topologyGallerySection(*result, TopologyGalleryStage::SparseLp);
    const auto pruning = gt::mainwindow_tasks::topologyGallerySection(*result, TopologyGalleryStage::Prune);
    check(!sparse.panels.empty() && sparse.panels.front().badge == QStringLiteral("→ 剪枝 1"),
          "reopened: the first pruned LP layout leads the LP stage");
    check(!pruning.panels.empty() && pruning.panels.front().adopted, "reopened: the adopted pruned layout leads");
    tree.setCurrentItem(stageItem(tree, prefixes[2]));
    drainEvents(250);
    check(view.galleryActive(), "reopened: the pruning stage shows the grid");
    shot(view, QStringLiteral("reopened_stage_3"));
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
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-TopologyGallery"));
    QCoreApplication::setApplicationName(QStringLiteral("TopologyGallery"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    if (argc > 1) {
        shotDir = QString::fromLocal8Bit(argv[1]);
        QDir().mkpath(shotDir);
    }
    int code = 0;
    try {
        MainWindow window;
        window.resize(1600, 960);
        window.show();
        drainEvents(300);
        run(window);
        std::cout << "TopologyGalleryMainWindowTests passed " << galleryChecks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << galleryChecks << " checks)\n";
        code = 1;
    }
    // Closing the window would ask to save the modified project.
    std::_Exit(code);
}
