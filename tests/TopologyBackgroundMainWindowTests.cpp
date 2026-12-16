// 拓扑寻找在真实 MainWindow 上以后台线程运行：启动后立即返回，运行期间界面事件循环不被阻塞，
// 完成后结果写回任务与设计模型；停止请求能中断搜索；运行期间流程被重置时结果不写回。构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/TopologyBackgroundMainWindowTests.cpp
//          --work-dir build/topology-background-tests
#define main topology_finding_tests_main
#include "TopologyFindingTests.cpp"
#undef main

#include "MainWindow.h"
#include "dialogs/SolveMonitorDialog.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>
#include <QTreeWidgetItemIterator>

#include <algorithm>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(TopologyState, gt::design::ParameterDesignState MainWindow::*, MainWindow::topologyDesignState_)
ACCESS(SolveInProgress, bool MainWindow::*, MainWindow::solveInProgress_)
ACCESS(MonitorDialog, std::unique_ptr<SolveMonitorDialog> MainWindow::*, MainWindow::solveMonitorDialog_)
ACCESS(TabChanged, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(ModeChanged, void (MainWindow::*)(int), MainWindow::handleDesignModeChanged)
ACCESS(RefreshScene, void (MainWindow::*)(bool), MainWindow::refreshSceneModelBindings)
ACCESS(StartTopology, bool (MainWindow::*)(gt::design::ParameterDesignTask&),
       MainWindow::startBackgroundTopologyFindingTask)
ACCESS(StopSolves, void (MainWindow::*)(), MainWindow::requestBackgroundSolvesStop)
ACCESS(ResetTopology, void (MainWindow::*)(bool), MainWindow::resetTopologyDesignState)
ACCESS(HasDesignedModel, bool (MainWindow::*)(const QString&) const, MainWindow::hasDesignedModelForWorkflow)
ACCESS(TaskTree, QTreeWidget* MainWindow::*, MainWindow::taskTree_)
ACCESS(SelectedRunIds, QVector<int> (MainWindow::*)() const, MainWindow::selectedDesignTaskIdsForRun)
#undef ACCESS

int backgroundChecks = 0;

void check(bool value, const std::string& message) {
    ++backgroundChecks;
    std::cout << "  [" << backgroundChecks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

void drainEvents(int ms) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

gt::design::ParameterDesignTask& topologyTask(MainWindow& window) {
    for (auto& task : (window.*member(TopologyState{})).tasks) {
        if (task.typeKey == QStringLiteral("topologyfinding")) {
            return task;
        }
    }
    throw std::runtime_error("topology workflow has no topology finding task");
}

QString taskStatus(MainWindow& window) {
    return gt::design::normalizedTaskStatus(topologyTask(window).runtimeStatus);
}

void useModel(MainWindow& window, gt::model::GuiModel model) {
    window.*member(WindowModel{}) = std::move(model);
    (window.*member(RefreshScene{}))(true);
    (window.*member(TabChanged{}))(1);   // DesignTab
    (window.*member(ModeChanged{}))(0);  // TopologyMode
    drainEvents(200);
}

struct RunTrace {
    double seconds = 0.0;
    // Longest pause of the event loop while the task was still running.
    qint64 longestRunningGapMs = 0;
    int ticks = 0;
};

// Pumps the event loop until the background job is over (task no longer running and the
// status button cleared), timing the gaps between 10 ms timer ticks. onTick runs every tick.
RunTrace waitForJob(MainWindow& window, double timeoutSeconds, const std::function<void(qint64)>& onTick = {}) {
    RunTrace trace;
    QElapsedTimer clock;
    clock.start();
    qint64 lastTick = 0;
    QEventLoop loop;
    QTimer ticker;
    ticker.setInterval(10);
    QObject::connect(&ticker, &QTimer::timeout, &loop, [&]() {
        const qint64 now = clock.elapsed();
        const bool running = taskStatus(window) == QStringLiteral("running");
        if (running) {
            trace.longestRunningGapMs = std::max(trace.longestRunningGapMs, now - lastTick);
        }
        lastTick = now;
        ++trace.ticks;
        if (onTick) {
            onTick(now);
        }
        if ((!running && !(window.*member(SolveInProgress{}))) || now > static_cast<qint64>(1000.0 * timeoutSeconds)) {
            loop.quit();
        }
    });
    ticker.start();
    loop.exec();
    trace.seconds = clock.elapsed() / 1000.0;
    return trace;
}

void run(MainWindow& window) {
    // 1. A normal run: Run returns at once, the UI keeps ticking, the result is written back.
    useModel(window, pointStrutModel(prismStruts(4), true));
    {
        auto& task = topologyTask(window);
        task.topologyFindingOptions.mipTimeLimitSeconds = 5.0;
        QElapsedTimer startClock;
        startClock.start();
        check((window.*member(StartTopology{}))(task), "background topology finding starts");
        check(startClock.elapsed() < 2000, "starting returns without waiting for the search");
        check(taskStatus(window) == QStringLiteral("running"), "task shows running while the search runs");
        check(window.*member(SolveInProgress{}), "run button switches to stop while the job runs");
        const auto& monitor = window.*member(MonitorDialog{});
        check(monitor != nullptr && monitor->isVisible()
                  && monitor->windowTitle().contains(QStringLiteral("后台拓扑寻找")),
              "the solve monitor opens for the background job");
        check(!(window.*member(StartTopology{}))(topologyTask(window)), "a second start of the running task is refused");

        const RunTrace trace = waitForJob(window, 120.0);
        std::cout << "    run took " << trace.seconds << " s, " << trace.ticks << " ticks, longest UI pause "
                  << trace.longestRunningGapMs << " ms\n";
        const auto& done = topologyTask(window);
        check(gt::design::normalizedTaskStatus(done.runtimeStatus) == QStringLiteral("completed"),
              ("task completes: " + done.runtimeMessage).toStdString());
        check(done.hasTopologyFindingResult && done.topologyFindingResult.finalElementCount == 12,
              "4-prism result: 12 cables written to the task");
        check((window.*member(HasDesignedModel{}))(QStringLiteral("topology")), "topology design model is set");
        check(!(window.*member(SolveInProgress{})), "run button returns to run after the job");
        check(trace.longestRunningGapMs < 400, "event loop keeps running during the search");

        // The finished task gets stage rows of the same task kind and id; selecting it for a rerun
        // must still be one task, not a batch run (which refuses topology finding).
        using namespace gt::mainwindow_tasks;
        const int doneId = done.id;
        QTreeWidget* tree = window.*member(TaskTree{});
        int rowsWithTaskId = 0;
        QTreeWidgetItem* taskRow = nullptr;
        for (QTreeWidgetItemIterator it(tree); *it != nullptr; ++it) {
            if ((*it)->data(0, kTaskItemKindRole).toString() == QStringLiteral("task")
                && (*it)->data(0, kTaskIdRole).toInt() == doneId) {
                ++rowsWithTaskId;
                taskRow = taskRow != nullptr ? taskRow : *it;
            }
        }
        check(taskRow != nullptr && rowsWithTaskId > 1, "finished task shows its stage rows in the tree");
        tree->setCurrentItem(taskRow);
        check((window.*member(SelectedRunIds{}))() == QVector<int>{doneId},
              "rerunning the selected finished task runs that one task");
    }

    // 2. Stop: a long search ends soon after the stop request, the task returns to pending.
    useModel(window, strutModel(prismStruts(6), true));
    {
        auto& task = topologyTask(window);
        task.topologyFindingOptions.mipTimeLimitSeconds = 60.0;
        check((window.*member(StartTopology{}))(task), "long background search starts");
        qint64 stopAt = -1;
        const RunTrace trace = waitForJob(window, 120.0, [&](qint64 now) {
            if (stopAt < 0 && now > 1500) {
                stopAt = now;
                (window.*member(StopSolves{}))();
            }
        });
        const double afterStop = trace.seconds - stopAt / 1000.0;
        std::cout << "    stopped " << afterStop << " s after the request (run " << trace.seconds << " s, "
                  << trace.ticks << " ticks, longest UI pause " << trace.longestRunningGapMs << " ms)\n";
        const auto& stopped = topologyTask(window);
        check(stopAt >= 0 && afterStop < 5.0, "search ends within 5 s of the stop request");
        check(trace.longestRunningGapMs < 400, "event loop keeps running during the long search");
        check(gt::design::normalizedTaskStatus(stopped.runtimeStatus) == QStringLiteral("pending")
                  && stopped.runtimeMessage == QStringLiteral("Stopped by user")
                  && !stopped.hasTopologyFindingResult,
              ("stopped task is pending without a result: " + stopped.runtimeMessage).toStdString());
    }

    // 3. Superseded: the workflow is reset while the search runs; the stale layout is not written back.
    useModel(window, pointStrutModel(prismStruts(4), true));
    {
        auto& task = topologyTask(window);
        task.topologyFindingOptions.mipTimeLimitSeconds = 5.0;
        check((window.*member(StartTopology{}))(task), "background search starts before a reset");
        (window.*member(ResetTopology{}))(true);
        check(taskStatus(window) == QStringLiteral("pending"), "reset puts the task back to pending");
        waitForJob(window, 120.0);
        const auto& reset = topologyTask(window);
        check(!reset.hasTopologyFindingResult
                  && gt::design::normalizedTaskStatus(reset.runtimeStatus) == QStringLiteral("pending"),
              "reset task gets no result from the old search");
        check(!(window.*member(HasDesignedModel{}))(QStringLiteral("topology")),
              "the old search does not install a topology design model");
    }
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
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-TopologyBackground"));
    QCoreApplication::setApplicationName(QStringLiteral("TopologyBackground"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    int code = 0;
    try {
        MainWindow window;
        window.resize(1600, 960);
        window.show();
        drainEvents(300);
        run(window);
        std::cout << "TopologyBackgroundMainWindowTests passed " << backgroundChecks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << backgroundChecks << " checks)\n";
        code = 1;
    }
    // Closing the window would ask to save the modified project.
    std::_Exit(code);
}
