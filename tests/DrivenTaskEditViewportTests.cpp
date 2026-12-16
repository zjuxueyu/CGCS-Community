// 编辑已有结果的驱动任务时，主视口必须照常显示节点和单元。编辑期间任务结果被暂存移出，
// 视口若仍绑在 task->resultModel 上，只会剩下缓存里的子节点。以铰接四面体（5 个转动副）
// 的关节驱动任务走一遍：打开编辑框、选中关节行触发预览、取消后结果显示复原。构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/DrivenTaskEditViewportTests.cpp
//          --work-dir build/driven-task-edit-tests [--shots <dir>]
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDir>
#include <QEventLoop>
#include <QFileInfo>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(WindowViewport, SceneViewportWidget* MainWindow::*, MainWindow::viewport_)
ACCESS(WindowTaskTree, QTreeWidget* MainWindow::*, MainWindow::taskTree_)
ACCESS(WindowAnalysisState, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
ACCESS(TabChanged, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(RefreshTaskTree, void (MainWindow::*)(), MainWindow::refreshTaskTreeView)
ACCESS(RefreshScene, void (MainWindow::*)(bool), MainWindow::refreshSceneModelBindings)
ACCESS(EditTask, void (MainWindow::*)(), MainWindow::handleEditAnalysisTask)
ACCESS(ViewportModel, const gt::model::GuiModel* SceneViewportWidget::*, SceneViewportWidget::guiModel_)
ACCESS(DriveOverlays, QVector<SceneViewportWidget::DrivePreview> SceneViewportWidget::*, SceneViewportWidget::drivePreviews_)
ACCESS(DialogTable, QTableWidget* DrivenSimulationTaskDialog::*, DrivenSimulationTaskDialog::elementTable_)
#undef ACCESS

int checks = 0;
QString shotDir;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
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

QTreeWidgetItem* taskItem(QTreeWidget& tree, int taskId) {
    for (QTreeWidgetItemIterator it(&tree); *it != nullptr; ++it) {
        if ((*it)->data(0, gt::mainwindow_tasks::kTaskItemKindRole).toString() == QStringLiteral("analysis_task")
            && (*it)->data(0, gt::mainwindow_tasks::kTaskIdRole).toInt() == taskId) {
            return *it;
        }
    }
    return nullptr;
}

DrivenSimulationTaskDialog* openDrivenDialog() {
    for (QWidget* widget : QApplication::topLevelWidgets()) {
        auto* dialog = qobject_cast<DrivenSimulationTaskDialog*>(widget);
        if (dialog != nullptr && dialog->isVisible()) {
            return dialog;
        }
    }
    return nullptr;
}

struct ViewportCounts {
    bool bound = false;
    std::size_t nodes = 0;
    std::size_t elements = 0;
    std::size_t constraints = 0;
};

ViewportCounts viewportCounts(SceneViewportWidget& view) {
    ViewportCounts counts;
    const gt::model::GuiModel* model = view.*member(ViewportModel{});
    if (model != nullptr) {
        counts.bound = true;
        counts.nodes = model->generalizedNodes().size();
        counts.elements = model->elements().size();
        counts.constraints = model->constraints().size();
    }
    return counts;
}

void run(MainWindow& window, const QString& projectPath) {
    QString error;
    check(window.loadProjectFromPath(projectPath, &error), ("hinged tetrahedron opens " + error).toStdString());
    (window.*member(TabChanged{}))(2);  // AnalysisTab
    drainEvents(200);

    SceneViewportWidget& view = *(window.*member(WindowViewport{}));
    QTreeWidget& tree = *(window.*member(WindowTaskTree{}));
    auto& state = window.*member(WindowAnalysisState{});

    const ViewportCounts baseline = viewportCounts(view);
    check(baseline.nodes == 6 && baseline.elements == 4, "analysis tab shows the 6 bodies and 4 elements");

    // A joint-driven task that has already been run: its result model is what the viewport shows.
    gt::analysis::AnalysisTask driven =
        gt::analysis::makeDrivenSimulationTask(gt::analysis::nextTaskId(state), QStringLiteral("关节驱动"));
    driven.drivenOptions.driverMode = QStringLiteral("joint");
    driven.drivenOptions.stepCount = 10;
    gt::analysis::DrivenJointDriveRange range;
    range.constraintId = 4;
    range.jointType = QStringLiteral("revolute");
    range.coordinate = QStringLiteral("angle");
    range.startValue = 0.0;
    range.endValue = 0.3;
    range.startStep = 1;
    range.endStep = 10;
    driven.drivenOptions.drivenJointRanges = {range};
    // The baseline doubles as the run's result.
    const gt::model::GuiModel resultModel = *(view.*member(ViewportModel{}));
    driven.resultModel = resultModel;
    driven.drivenResult.baseModel = resultModel;
    driven.drivenResult.driverMode = QStringLiteral("joint");
    driven.hasResult = true;
    driven.runtimeStatus = QStringLiteral("completed");
    state.tasks.push_back(driven);
    const int taskId = driven.id;

    (window.*member(RefreshTaskTree{}))();
    QTreeWidgetItem* item = taskItem(tree, taskId);
    check(item != nullptr, "task tree lists the joint-driven task");
    tree.setCurrentItem(item);
    (window.*member(RefreshScene{}))(true);
    drainEvents(200);

    auto findTask = [&]() -> gt::analysis::AnalysisTask* {
        for (auto& task : state.tasks) {
            if (task.id == taskId) {
                return &task;
            }
        }
        return nullptr;
    };
    check(view.*member(ViewportModel{}) == &findTask()->resultModel,
          "with the task selected the viewport shows its result model");
    shot(view, QStringLiteral("before_edit"));

    // Inspect the viewport while the edit dialog is open, then cancel it.
    ViewportCounts whileOpen;
    ViewportCounts afterPreview;
    bool dialogSeen = false;
    QVector<SceneViewportWidget::DrivePreview> jointOverlays;
    QTimer poll;
    poll.setInterval(50);
    int stage = 0;
    QObject::connect(&poll, &QTimer::timeout, [&]() {
        DrivenSimulationTaskDialog* dialog = openDrivenDialog();
        if (dialog == nullptr) {
            return;
        }
        dialogSeen = true;
        ++stage;
        if (stage == 4) {
            whileOpen = viewportCounts(view);
            shot(view, QStringLiteral("edit_open"));
            QTableWidget* table = dialog->*member(DialogTable{});
            if (table != nullptr && table->rowCount() > 0) {
                table->selectRow(0);  // joint row → arc-arrow preview
            }
        } else if (stage == 8) {
            afterPreview = viewportCounts(view);
            jointOverlays = view.*member(DriveOverlays{});
            shot(view, QStringLiteral("edit_joint_preview"));
            dialog->reject();
        }
    });
    poll.start();
    (window.*member(EditTask{}))();
    poll.stop();
    drainEvents(200);

    check(dialogSeen, "editing opens the driven-simulation dialog");
    std::cout << "    while open: nodes " << whileOpen.nodes << ", elements " << whileOpen.elements
              << ", constraints " << whileOpen.constraints << '\n';
    check(whileOpen.bound && whileOpen.nodes == 6 && whileOpen.elements == 4,
          "while editing the viewport model still has its nodes and elements");
    check(afterPreview.bound && afterPreview.nodes == 6 && afterPreview.elements == 4
              && afterPreview.constraints == 8,
          "joint preview keeps nodes, elements and constraints in the viewport");

    check(jointOverlays.size() == 1 && jointOverlays.front().kind == SceneViewportWidget::DrivePreview::Kind::Rotation
              && jointOverlays.front().subnodeIds.size() == 4 && std::abs(jointOverlays.front().delta - 0.3) < 1.e-10,
          "the selected joint has one axis marker with the signed drive");
    check((view.*member(DriveOverlays{})).empty(), "closing the dialog clears drive markers");
    gt::analysis::AnalysisTask* restored = findTask();
    check(restored != nullptr && restored->hasResult && !restored->resultModel.generalizedNodes().empty(),
          "cancelling the edit puts the result back");
    check(view.*member(ViewportModel{}) == &restored->resultModel,
          "after cancelling the viewport shows the result model again");
    const ViewportCounts after = viewportCounts(view);
    check(after.nodes == 6 && after.elements == 4, "result view has its nodes and elements");
    shot(view, QStringLiteral("after_cancel"));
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
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-DrivenTaskEdit"));
    QCoreApplication::setApplicationName(QStringLiteral("DrivenTaskEdit"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    if (argc > 1) {
        shotDir = QString::fromLocal8Bit(argv[1]);
        QDir().mkpath(shotDir);
    }
    const QString projectPath =
        QFileInfo(QStringLiteral(__FILE__)).absoluteDir().filePath(QStringLiteral("data/hinged_tetrahedron.cgcs"));
    int code = 0;
    try {
        MainWindow window;
        window.resize(1600, 960);
        window.show();
        drainEvents(300);
        run(window, projectPath);
        std::cout << "DrivenTaskEditViewportTests passed " << checks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        code = 1;
    }
    // Closing the window would ask to save the modified project.
    std::_Exit(code);
}
