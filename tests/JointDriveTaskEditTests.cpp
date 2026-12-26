// python tests/run_solid_modeling_integration_tests.py --source tests/JointDriveTaskEditTests.cpp
#include "MainWindow.h"
#include "dialogs/DynamicAnalysisTaskDialog.h"
#include "io/ProjectFileService.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "templates/MotorQuadruped.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDoubleSpinBox>
#include <QJsonArray>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace {
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(Tree, QTreeWidget* MainWindow::*, MainWindow::taskTree_)
ACCESS(State, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
ACCESS(Tab, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(Refresh, void (MainWindow::*)(), MainWindow::refreshTaskTreeView)
ACCESS(Edit, void (MainWindow::*)(), MainWindow::handleEditAnalysisTask)
#undef ACCESS

// A failed check inside a nested dialog loop must never leave the test waiting for input.
void check(bool ok, const char* message) {
    if (ok) return;
    std::cerr << "Joint drive edit failed: " << message << std::endl;
    std::_Exit(1);
}

enum class Action { Cancel, Save, Settings, ApplySettings, Ordinary };
void edit(MainWindow& window, int id, Action action) {
    using namespace gt::mainwindow_tasks;
    (window.*member(Refresh{}))();
    auto* tree = window.*member(Tree{});
    QTreeWidgetItem* item = nullptr;
    for (QTreeWidgetItemIterator it(tree); *it; ++it)
        if ((*it)->data(0, kTaskItemKindRole).toString() == "analysis_task" && (*it)->data(0, kTaskIdRole).toInt() == id)
            item = *it;
    check(item != nullptr, "missing analysis task");
    tree->setCurrentItem(item);
    QApplication::processEvents();
    int stage = 0;
    const bool settings = action == Action::Settings || action == Action::ApplySettings;
    QTimer poll, deadline;
    QObject::connect(&deadline, &QTimer::timeout, [] { check(false, "editor timeout"); });
    QObject::connect(&poll, &QTimer::timeout, [&] {
        QDialog* joint = nullptr;
        DynamicAnalysisTaskDialog* dynamics = nullptr;
        for (auto* w : QApplication::topLevelWidgets()) {
            if (!w->isVisible()) continue;
            if (auto* warning = qobject_cast<QMessageBox*>(w))
                check(false, qPrintable(warning->text()));
            if (auto* d = qobject_cast<DynamicAnalysisTaskDialog*>(w)) dynamics = d;
            if (w->objectName() == "jointDriveDialog") joint = qobject_cast<QDialog*>(w);
        }
        if (dynamics) {
            const bool ordinary = action == Action::Ordinary && stage == 0 && !joint;
            check(ordinary || (settings && stage == 1 && !joint), "unexpected dynamics editor");
            stage = ordinary ? 3 : 2;
            if (action == Action::ApplySettings) {
                auto* step = dynamics->findChild<QDoubleSpinBox*>("dynamicTimeStepSpin");
                check(step != nullptr, "missing time step");
                step->setValue(.00025);
                dynamics->accept();
            } else {
                dynamics->reject();
            }
            return;
        }
        if (!joint || stage == 1) return;
        check(action != Action::Ordinary && (stage == 0 || stage == 2), "unexpected joint editor");
        auto* axes = joint->findChild<QTableWidget*>("jointAxes");
        auto* points = joint->findChild<QTableWidget*>("jointPoints");
        check(axes && axes->rowCount() == 8 && points, "joint editor is not populated");
        axes->setCurrentCell(0, 0);
        check(points->rowCount() == 4 && points->item(1, 1), "wrong joint trajectory");
        if (stage == 0) points->item(1, 1)->setText("13");
        if (settings && stage == 0) {
            auto* more = joint->findChild<QPushButton*>("jointDynamics");
            check(more && more->isVisible() && more->isEnabled(), "missing dynamics settings action");
            stage = 1;
            // Allow this poll timer to fire in the nested dynamics dialog.
            QTimer::singleShot(0, more, &QPushButton::click);
            return;
        }
        check(std::abs(points->item(1, 1)->text().toDouble() - 13.) < 1.e-8, "lost edited joint target");
        if (action == Action::ApplySettings) {
            auto* step = joint->findChild<QDoubleSpinBox*>("driveStepMs");
            check(step && std::abs(step->value() - .25) < 1.e-8, "dynamics settings not applied to draft");
        }
        stage = 3;
        poll.stop();
        if (action == Action::Save) {
            auto* ok = joint->findChild<QPushButton*>("driveAccept");
            check(ok && ok->isEnabled(), "cannot save joint drive");
            ok->click();
        } else {
            joint->reject();
        }
    });
    deadline.start(10000);
    poll.start(25);
    (window.*member(Edit{}))();
    check(stage == 3, "editor closed before the expected route completed");
}

void run(MainWindow& window, const QString& path) {
    auto project = gt::templates::makeMotorQuadruped();
    auto& fixtures = project.analysisTaskState.tasks;
    auto& legacy = fixtures.front();
    const auto& joint = project.modellingModel.constraints().front();
    check(!joint.motors.empty(), "quadruped motor fixture");
    auto motor = gt::model::jointMotorsToJson({joint.motors.front()}).first().toObject();
    motor["jointId"] = joint.id;
    motor["kp"] = 33.;
    legacy.dynamicOptions.robotDynamics["motorOverrides"] = QJsonArray{motor};
    auto ideal = gt::templates::makeIdealQuadruped().analysisTaskState.tasks.front();
    ideal.id = 2;
    auto cable = ideal;
    cable.id = 3;
    cable.name = "Cable only";
    const int line = cable.dynamicOptions.robotDynamics["tensionOnly"].toArray().first().toInt();
    cable.dynamicOptions.useJointMotors = false;
    cable.dynamicOptions.cableDrives = {{line, 0., .1, -.001, {}}};
    auto rupture = ideal;
    rupture.id = 4;
    rupture.name = "Rupture";
    rupture.dynamicOptions.analysisType = "cable_rupture";
    rupture.dynamicOptions.cableRuptures = {{line, .1}};
    fixtures << ideal << cable << rupture;

    QString error;
    check(gt::io::ProjectFileService::saveProjectWorkspace(path, project, &error), "save quadruped fixture");
    check(window.loadProjectFromPath(path, &error), "load quadruped fixture");
    (window.*member(Tab{}))(2); // Analysis
    auto& state = window.*member(State{});
    auto task = [&](int id) -> gt::analysis::AnalysisTask& {
        for (auto& t : state.tasks) if (t.id == id) return t;
        throw std::runtime_error("missing task after edit");
    };
    auto& prior = task(2);
    prior.hasResult = true;
    prior.runtimeStatus = "completed";
    prior.resultModel = project.modellingModel;
    const auto original = prior.dynamicOptions.robotDynamics;
    const auto originalStep = prior.dynamicOptions.timeStep;
    for (const auto action : {Action::Cancel, Action::Settings, Action::ApplySettings}) {
        edit(window, 2, action);
        const auto& t = task(2);
        check(t.hasResult && t.runtimeStatus == "completed" && !t.resultModel.generalizedNodes().empty()
              && t.dynamicOptions.robotDynamics == original && t.dynamicOptions.timeStep == originalStep,
              "cancel did not restore settings and result");
    }
    edit(window, 2, Action::Save);
    const auto saved = task(2).dynamicOptions.robotDynamics;
    const auto axis = saved["jointDrives"].toArray().first().toObject();
    check(!task(2).hasResult && task(2).runtimeStatus == "pending" && axis["mode"] == "ideal"
          && std::abs(axis["points"].toArray().at(1).toArray().at(1).toDouble() - 13. * std::acos(-1.) / 180.) < 1.e-10
          && saved["bodies"] == original["bodies"] && saved["tensionOnly"] == original["tensionOnly"],
          "joint settings not committed in radians or stale result retained");
    const auto before = task(1).dynamicOptions.robotDynamics;
    edit(window, 1, Action::Cancel);
    check(task(1).dynamicOptions.robotDynamics == before, "cancel migrated the legacy motor");
    edit(window, 1, Action::Save);
    const auto converted = task(1).dynamicOptions.robotDynamics["jointDrives"].toArray().first().toObject();
    check(converted["mode"] == "position" && converted["kp"] == 33., "lost legacy servo mode or override");
    edit(window, 3, Action::Ordinary);
    edit(window, 4, Action::Ordinary);
}
} // namespace

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    QTemporaryDir dir;
    check(dir.isValid(), "temporary project folder");
    QCoreApplication::setOrganizationName("CGCS-JointEditTest");
    QCoreApplication::setApplicationName("JointEditTest");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, dir.path());
    gt::ui::UiScale::instance().initialize();
    try {
        MainWindow window;
        run(window, dir.filePath("joint-edit.cgcs"));
        std::cout << "Joint drive task editor tests passed" << std::endl;
        dir.remove();
        std::_Exit(0);
    } catch (const std::exception& error) {
        check(false, error.what());
    }
}
