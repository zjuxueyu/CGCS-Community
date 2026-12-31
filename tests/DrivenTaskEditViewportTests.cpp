// 编辑已有结果的驱动任务时，主视口必须照常显示节点和单元。编辑期间任务结果被暂存移出，
// 视口若仍绑在 task->resultModel 上，只会剩下缓存里的子节点。以铰接四面体（5 个转动副）
// 的旧任务走统一编辑入口，在主视口选关节，验证取消和提交对已有结果的影响。构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/DrivenTaskEditViewportTests.cpp
//          --work-dir build/driven-task-edit-tests [--shots <dir>]
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDir>
#include <QEventLoop>
#include <QFileInfo>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QSlider>
#include <QSurfaceFormat>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>

#include <algorithm>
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
ACCESS(Markers, QVector<SceneViewportWidget::PreviewMarker> SceneViewportWidget::*, SceneViewportWidget::previewMarkers_)
ACCESS(Segments, QVector<SceneViewportWidget::PreviewSegment> SceneViewportWidget::*, SceneViewportWidget::previewSegments_)
#undef ACCESS

int checks = 0;
QString shotDir;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        // Do not unwind through Qt's nested event loops.
        std::_Exit(1);
    }
}

void drainEvents(int ms = 60) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

void shot(SceneViewportWidget& view, const QString& name) {
    if (!shotDir.isEmpty()) {
        check(view.grabFramebuffer().save(QDir(shotDir).filePath(name + ".png")), "save viewport screenshot");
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

int axisRow(const QTableWidget& list, int id) {
    for (int row = 0; row < list.rowCount(); ++row) {
        auto* item = list.item(row,0);
        if (item && !list.isRowHidden(row) && item->data(Qt::UserRole).toInt() == id
            && item->data(Qt::UserRole + 1).toString() == "rotation") return row;
    }
    return -1;
}

int visibleRows(const QTableWidget& list) {
    int count = 0;
    for (int i = 0; i < list.rowCount(); ++i)
        if (!list.isRowHidden(i)) ++count;
    return count;
}

template<class T> T* field(QWidget* widget, const char* id) {
    auto* control = widget->findChild<T*>(id);
    check(control && control->isVisible(), std::string("visible ") + id);
    return control;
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
    driven.drivenResult.responseCurveConfig.targetId = resultModel.elements().front().id;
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

    // The unified editor temporarily returns to the main viewport for picking.
    // Its top-level cancel must undo even a selection confirmed in that viewport.
    const auto& markers = view.*member(Markers{});
    const auto& segments = view.*member(Segments{});
    const auto verifyModel = [&] {
        const auto counts = viewportCounts(view);
        check(counts.bound && counts.nodes == 6 && counts.elements == 4 && counts.constraints == 8,
              "the full baseline model stays bound during editing");
    };
    QTimer poll;
    poll.setInterval(100);
    int stage = 0;
    QObject::connect(&poll, &QTimer::timeout, [&]() {
        auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (auto* warning = qobject_cast<QMessageBox*>(dialog))
            check(false, warning->text().toStdString());
        auto* bar = window.findChild<QWidget*>("driveViewportBar");
        if (bar && bar->isVisible()) {
            check(stage == 1 && !dialog && view.pickMode() == SceneViewportWidget::PickMode::Constraint,
                  "adding a joint enters the main viewport directly");
            verifyModel();
            auto* list = field<QTableWidget>(bar, "selectJoints");
            int oldRow = axisRow(*list, 4);
            int newRow = axisRow(*list, 5);
            check(visibleRows(*list) == 5 && oldRow >= 0 && newRow >= 0
                  && list->item(oldRow,0)->checkState() == Qt::Checked
                  && list->item(newRow,0)->checkState() == Qt::Unchecked,
                  "picker shows all five hinges and the original active axis");
            list->setCurrentCell(oldRow, 0);
            const auto* joint = resultModel.findConstraint(4);
            check(joint && joint->subnodeIds.size() == 4 && markers.size() == 1
                  && markers.front().subnodeId == joint->subnodeIds[0] && markers.front().emphasis
                  && segments.size() == 2 && segments[0].startSubnodeId == joint->subnodeIds[0]
                  && segments[0].endSubnodeId == joint->subnodeIds[1]
                  && segments[1].startSubnodeId == joint->subnodeIds[2]
                  && segments[1].endSubnodeId == joint->subnodeIds[3],
                  "selected hinge highlights both physical axes on the baseline model");
            shot(view, "edit_joint_preview");
            list->item(newRow,0)->setCheckState(Qt::Checked);
            check(markers.size() == 2 && segments.size() == 4, "new hinge joins the preview");
            stage = 2;
            field<QPushButton>(bar, "finishDrivePick")->click();
            return;
        }
        if (!dialog) return;
        check(dialog->objectName() == "jointDriveDialog", "task tree opens the unified drive editor");
        verifyModel();
        auto* axes = field<QTableWidget>(dialog, "jointAxes");
        auto* points = field<QTableWidget>(dialog, "jointPoints");
        auto* mode = field<QComboBox>(dialog, "jointControlMode");
        auto* motor = field<QCheckBox>(dialog, "jointMotorEnabled");
        const int row = axisRow(*axes, 4);
        check(row >= 0 && !field<QCheckBox>(dialog, "driveDynamics")->isChecked(),
              "original hinge remains active in step mode");
        axes->setCurrentCell(row, 0);
        const int end = points->rowCount() - 1;
        check(mode->currentData().toString() == "position" && !motor->isChecked()
              && end >= 1 && points->item(end,0)->text().toDouble() == 10.
              && std::abs(points->item(end,1)->text().toDouble() * std::acos(-1.) / 180. - .3) < 1.e-10,
              "old radians appear as an ideal angle trajectory ending at step 10");
        if (stage == 0) {
            check(visibleRows(*axes) == 1, "unused axes are absent from the active list");
            auto* time = field<QSlider>(dialog, "jointTime");
            check(time->maximum() == 10, "preview has ten steps");
            time->setValue(10);
            shot(view, "edit_open");
            stage = 1;
            field<QPushButton>(dialog, "addJointDrive")->click();
        } else if (stage == 2) {
            check(visibleRows(*axes) == 2 && axisRow(*axes, 5) >= 0
                  && markers.isEmpty() && segments.isEmpty() && view.pickMode() == SceneViewportWidget::PickMode::None,
                  "finishing the picker updates the draft and clears viewport previews");
            points->item(end, 1)->setText("45");
            stage = 3;
            dialog->reject();
        } else {
            check(stage == 3 && visibleRows(*axes) == 1, "reopening shows only the original curve");
            points->item(end, 1)->setText("24");
            stage = 4;
            field<QPushButton>(dialog, "driveAccept")->click();
        }
    });
    poll.start();
    (window.*member(EditTask{}))();
    poll.stop();
    drainEvents(200);

    check(stage == 3 && markers.isEmpty() && segments.isEmpty(), "edit cancelled without leaving drive markers");
    gt::analysis::AnalysisTask* restored = findTask();
    check(restored && restored->hasResult && restored->runtimeStatus == "completed"
          && restored->drivenOptions.drivenJointRanges.size() == 1
          && restored->drivenOptions.drivenJointRanges.front().endValue == .3
          && !restored->resultModel.generalizedNodes().empty(),
          "cancel restores the original curve and result");
    check(view.*member(ViewportModel{}) == &restored->resultModel,
          "after cancelling the viewport shows the result model again");
    const ViewportCounts after = viewportCounts(view);
    check(after.nodes == 6 && after.elements == 4, "result view has its nodes and elements");
    shot(view, QStringLiteral("after_cancel"));

    poll.start();
    (window.*member(EditTask{}))();
    poll.stop();
    drainEvents();
    const auto* updated = findTask();
    check(stage == 4 && updated && !updated->hasResult && updated->runtimeStatus == "pending"
          && updated->resultModel.generalizedNodes().empty(), "commit invalidates the old result");
    check(updated->typeKey == "drivensimulation" && updated->drivenOptions.drivenJointRanges.size() == 1
          && updated->drivenResult.responseCurveConfig.targetId == driven.drivenResult.responseCurveConfig.targetId,
          "representable edits keep the engineering solver and response target");
    const auto& revised = updated->drivenOptions.drivenJointRanges.front();
    check(revised.constraintId == 4 && revised.startStep == 1 && revised.endStep == 10
          && std::abs(revised.endValue - 24. * std::acos(-1.) / 180.) < 1.e-12,
          "the edited angle was committed in radians");
    verifyModel();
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
    QTimer::singleShot(45000, [] { check(false, "task edit timed out"); });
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
