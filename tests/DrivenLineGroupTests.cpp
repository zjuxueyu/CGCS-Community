//   python tests/run_solid_modeling_integration_tests.py --source tests/DrivenLineGroupTests.cpp
//          --work-dir build/driven-line-group-tests [--shots <dir>]
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "dialogs/ActuatorSchedules.h"
#include "dialogs/DriveSelectionDialog.h"
#include <QCheckBox>
#include "dialogs/CableFrictionHistoryDialog.h"
#include "io/ProjectFileService.h"
#include <QFile>
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QMessageBox>
#include <QJsonArray>
#include <QSet>
#include <numbers>
#include <QComboBox>
#include <QDir>
#include <QEventLoop>
#include <QFileInfo>
#include <QFont>
#include <QListWidget>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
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
ACCESS(Edges, QVector<SceneViewportWidget::PreviewSegment> SceneViewportWidget::*, SceneViewportWidget::previewSegments_)
ACCESS(WindowTaskTree, QTreeWidget* MainWindow::*, MainWindow::taskTree_)
ACCESS(WindowAnalysisState, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
ACCESS(TabChanged, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(RefreshTaskTree, void (MainWindow::*)(), MainWindow::refreshTaskTreeView)
ACCESS(EditTask, void (MainWindow::*)(), MainWindow::handleEditAnalysisTask)
#undef ACCESS

int checks = 0;
QString shotDir;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        std::_Exit(1);
    }
}

void drainEvents(int ms = 60) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

void shot(QWidget& widget, const QString& name) {
    if (!shotDir.isEmpty()) {
        widget.grab().save(QDir(shotDir).filePath(name + QStringLiteral(".png")));
    }
}

void runSlipHistory() {
    auto task = gt::analysis::makeDrivenSimulationTask(1, "A");
    task.hasResult = true;
    task.runtimeStatus = "completed";
    task.drivenOptions.frictionMode = "enabled";
    task.drivenOptions.dynamicDrive = {{"enabled", true},{"duration",0.2},{"timeStep",0.1}};
    task.drivenResult.completedStepCount = task.drivenResult.stepCount = 3;
    gt::analysis::AnalysisTask dynamic;
    dynamic.id = 2;
    dynamic.typeKey = "dynamic";
    dynamic.hasResult = true;
    dynamic.runtimeStatus = "completed";
    dynamic.dynamicOptions.considerCableFriction = true;
    dynamic.staticResult.stepCount = dynamic.staticResult.completedStepCount = 3;
    for (int i = 0; i < 3; ++i) {
        auto& s = task.drivenResult.steps.emplace_back();
        s.success = true;
        s.index = i+1;
        s.time = .1*i;
        auto& q = dynamic.staticResult.steps.emplace_back();
        q.index = i+1;
        q.success = true;
        q.loadFactor = s.time;
        dynamic.staticResult.responseXAxisValues.push_back(s.time);
        auto& stored = dynamic.staticResult.frictionSteps.emplace_back();
        stored.stepEndFactor = s.time;
        for (int j : {1,2}) {
            auto makeContact = [i,j](auto& c) {
                c.elementId = 1;
                c.contactIndex = j;
                c.subnodeId = j+1;
                c.state = i ? "slip_forward" : "stick";
                c.leftForce = 4. + j;
                c.rightForce = 5. + j;
                c.slip = .001*i*j;
                c.wrapAngle = std::numbers::pi/2.;
                c.dissipatedEnergy = c.slip;
            };
            makeContact(s.frictionContacts.emplace_back());
            makeContact(stored.contacts.emplace_back());
        }
    }
    QTemporaryDir dir;
    gt::io::ProjectWorkspace ws;
    ws.analysisTaskState.tasks = {task,dynamic};
    QString error;
    const auto file = dir.filePath("slip.cgcs");
    check(gt::io::ProjectFileService::saveProjectWorkspace(file,ws,&error), "save slip history");
    gt::io::ProjectWorkspace reopened;
    check(gt::io::ProjectFileService::loadProjectWorkspace(file,reopened,&error), "reload slip history");
    check(reopened.analysisTaskState.tasks.size() == 2, "both task types restored");
    for (const auto& result : reopened.analysisTaskState.tasks) {
        gt::ui::CableFrictionHistoryDialog history(result);
        check(history.available(), "friction data survives reload");
        auto* table = history.findChild<QTableWidget*>("cableSlipGuides");
        auto* frame = history.findChild<QSpinBox*>("cableSlipFrame");
        auto* y = history.findChild<QComboBox*>("cableSlipQuantity");
        check(table && frame && y && table->rowCount() == 2 && y->count() == 6,
              "two guides and all force, slip, wrap and work channels");
        check(history.curve().points.size() == 3 && history.curve().points.last() == QPointF(.2,5.),
              "force curve follows physical time");
        table->setCurrentCell(1,3);
        y->setCurrentIndex(2);
        check(history.curve().points.last().y() == 4., "selected guide slip in mm");
        frame->setValue(2);
        check(table->item(1,6)->text().toDouble() == 90. && table->item(1,5)->text().toDouble() == 2.,
              "scrubbed angle and slip update");
        y->setCurrentIndex(5);
        check(std::abs(history.curve().points.last().y()-.006) < 1.e-10, "cumulative work summed across guides");
        const auto path = dir.filePath("slip.csv");
        check(history.writeCsv(path,&error), "export slip CSV");
        QFile csv(path);
        check(csv.open(QIODevice::ReadOnly | QIODevice::Text) && csv.readAll().count('\n') == 7,
              "one CSV row per guide and frame");
        if (!shotDir.isEmpty()) {
            history.show();
            drainEvents();
            shot(history, "slip_" + result.typeKey);
        }
    }
}

void checkSpanSelection() {
    using Picker = gt::ui::DriveSelectionDialog;
    gt::model::GuiModel model;
    for (QVector3D point : {QVector3D(0,0,0), QVector3D(1,0,0), QVector3D(1,1,0)})
        model.addSingleNode("Guide",point,1.f);
    const int id = model.addElement("Cable", {1,2,3}, 1, "Cable", 500., 2.);
    gt::analysis::DynamicAnalysisOptions o;
    o.analysisType = "driven";
    o.considerCableFriction = true;
    QWidget host;
    host.resize(980,720);
    SceneViewportWidget view(&host);
    view.setGeometry(host.rect());
    view.setGuiModel(&model);
    host.show();
    drainEvents();
    for (int pass = 0; pass < 3; ++pass) {
        gt::ui::ActuatorSchedules lines(model,o,false), air(model,o,true);
        check(lines.curves.size()==3, "whole cable and two span targets");
        Picker picker(&host,model,{},0.,{},lines,air,Picker::Cable,pass==1 ? 1 : -1);
        check(picker.exec()==Picker::MainViewport,"pick spans in main viewport");
        QTimer::singleShot(60,&view,[&] {
            auto* bar=host.findChild<QWidget*>("driveViewportBar");
            check(bar && bar->isVisible(),"cable picker active");
            auto* whole=bar->findChild<QCheckBox*>("pickWholeCable");
            auto* remove=bar->findChild<QPushButton*>("removeCableGroup");
            auto* done=bar->findChild<QPushButton*>("finishDrivePick");
            check(whole && whole->isVisible() && remove && done,"span controls");
            const auto pick=[&](int slot) {
                emit view.elementSegmentPicked(id,slot);
                emit view.elementPicked(id);
            };
            if (pass==0) {
                whole->setChecked(false);
                pick(1);
                pick(2);
                check(picker.cableGroups()==std::vector<std::vector<int>>{{1,2}},"pick both spans");
                whole->setChecked(true);
                pick(1);
                check(picker.cableGroups()==std::vector<std::vector<int>>{{0}},"whole replaces both spans");
                whole->setChecked(false);
                pick(1);
                pick(2);
            } else if (pass==1) {
                check(!whole->isChecked() && picker.cableGroups()==std::vector<std::vector<int>>{{1,2}},
                      "reopen synchronized spans");
                remove->click();
            } else check(picker.cableGroups().empty(),"last group stays removed");
            done->click();
        });
        picker.pickInViewport();
        check(picker.exec()==QDialog::Accepted,"apply span selection");
        const auto groups=picker.cableGroups();
        lines.setGroups(groups);
        for (auto& c:lines.curves) c.enabled=false;
        for (const auto& group:groups)
            for (int index:group) lines.curves.at(index).enabled=true;
        lines.save(o);
        check(o.cableDrives.size()==(pass==0 ? 2u : 0u),"saved selection has no overlapping schedules");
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

void runMainWindow(MainWindow& window, const QString& projectPath) {
    std::cout << "main window\n";
    QString error;
    check(window.loadProjectFromPath(projectPath, &error), ("hinged tetrahedron opens " + error).toStdString());
    (window.*member(TabChanged{}))(2);  // AnalysisTab
    drainEvents(200);

    SceneViewportWidget& view = *(window.*member(WindowViewport{}));
    QTreeWidget& tree = *(window.*member(WindowTaskTree{}));
    auto& state = window.*member(WindowAnalysisState{});

    auto driven = gt::analysis::makeDynamicTask(gt::analysis::nextTaskId(state), "Grouped line drives");
    driven.dynamicOptions.analysisType = "driven";
    driven.dynamicOptions.startFromCurrentState = true;
    driven.dynamicOptions.useJointMotors = false;
    driven.dynamicOptions.totalTime = 1.;
    driven.dynamicOptions.timeStep = .01;
    driven.dynamicOptions.robotDynamics["jointDrives"] = QJsonArray{};
    state.tasks.push_back(driven);
    const int taskId = driven.id;
    (window.*member(RefreshTaskTree{}))();
    QTreeWidgetItem* item = taskItem(tree, taskId);
    check(item != nullptr, "task tree lists the new line-driven task");
    tree.setCurrentItem(item);
    drainEvents(100);

    int stage = 0;
    QTimer poll;
    const auto press = [](QWidget* parent, const char* name) {
        auto* b = parent->findChild<QPushButton*>(name);
        if (!b || !b->isEnabled()) {
            std::cerr << "Unavailable action " << name << std::endl;
            std::_Exit(1);
        }
        b->click();
    };
    const auto& edges = view.*member(Edges{});
    QObject::connect(&poll, &QTimer::timeout, [&] {
        auto* dialog = QApplication::activeModalWidget();
        if (auto* alert = qobject_cast<QMessageBox*>(dialog)) {
            std::cerr << alert->text().toStdString() << std::endl;
            std::_Exit(1);
        }
        if (dialog && dialog->objectName() == "jointDriveDialog") {
            if (stage == 0) {
                ++stage;
                press(dialog, "addCableDrive");
            } else if (stage == 2) {
                ++stage;
                auto* rows = dialog->findChild<QTableWidget*>("jointAxes");
                auto* points = dialog->findChild<QTableWidget*>("jointPoints");
                check(rows && points && edges.isEmpty(), "return to editor clears selection highlights");
                int n = 0;
                for (int i = 0; i < rows->rowCount(); ++i) {
                    if (rows->isRowHidden(i)) continue;
                    const auto* label = rows->item(i,0);
                    check(label->data(Qt::UserRole+1).toString() == "cable", "only cable rows are active");
                    const int id = label->data(Qt::UserRole).toInt();
                    rows->setCurrentCell(i,0);
                    check(points->rowCount() == 2, "new group starts with two knots");
                    points->item(1,1)->setText(id == 2 || id == 3 ? "-20" : "10");
                    ++n;
                }
                check(n == 2, "each group has one editable curve");
                shot(*dialog, "driven_groups");
                press(dialog, "driveAccept");
            }
            return;
        }
        auto* bar = window.findChild<QWidget*>("driveViewportBar");
        if (stage != 1 || !bar || !bar->isVisible()) return;
        ++stage;
        auto* groups = bar->findChild<QListWidget*>("cableGroups");
        auto* members = bar->findChild<QListWidget*>("cableMembers");
        check(groups && members && groups->count()==1 && !members->count(), "empty cable group");
        check(view.pickMode() == SceneViewportWidget::PickMode::Element, "element picking");
        emit view.boxSelectionRequested({}, {1,2,3}, {}, {}, {}, {}, Qt::NoModifier, false);
        // Each highlighted edge is a span. Cables 1–4 have 3, 3, 2, 2 spans respectively.
        check(members->count()==3 && edges.size()==8, "box highlights all spans of three members");
        press(bar,"newCableGroup");
        check(groups->count()==2 && !members->count() && edges.isEmpty(), "new group clears highlights");
        for (int id : {4,1}) emit view.elementPicked(id);
        check(members->count()==2 && edges.size()==5, "click adds a member and moves another to D2");
        groups->setCurrentRow(0);
        check(members->count()==2 && edges.size()==5, "D1 no longer includes E1");
        shot(window,"driven_groups_window");
        press(bar,"finishDrivePick");
    });
    poll.start(60);
    (window.*member(EditTask{}))();
    poll.stop();
    check(stage == 3 && edges.isEmpty(), "completed group editor and cleared highlights");
    const auto& o = state.tasks.back().dynamicOptions;
    check(state.tasks.back().id == taskId && o.cableDrives.size()==4, "four saved targets");
    check(o.robotDynamics.value("cableDriveGroups").toArray().size()==2, "two synchronous groups");
    QSet<int> assigned;
    for (const auto& c : o.cableDrives) {
        const double delta = c.elementId == 2 || c.elementId == 3 ? -.02 : .01;
        check(std::abs(gt::analysis::drivenCableDeltaAt(c,1.)-delta)<1.e-10, "correct group motion");
        assigned.insert(c.elementId);
    }
    check(assigned == QSet<int>{1,2,3,4}, "each element assigned exactly once");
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
    QApplication::setFont(QFont(QStringLiteral("Microsoft YaHei"), 9));
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-DrivenLineGroup"));
    QCoreApplication::setApplicationName(QStringLiteral("DrivenLineGroup"));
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
        QTimer::singleShot(45000, []{ std::cerr << "Group editor timed out" << std::endl; std::_Exit(1); });
        runSlipHistory();
        checkSpanSelection();
        MainWindow window;
        window.resize(1600, 960);
        window.show();
        drainEvents(300);
        runMainWindow(window, projectPath);
        std::cout << "DrivenLineGroupTests passed " << checks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        code = 1;
    }
    // Closing the window would ask to save the modified project.
    std::_Exit(code);
}
