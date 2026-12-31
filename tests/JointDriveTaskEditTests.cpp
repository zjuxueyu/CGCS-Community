// python tests/run_solid_modeling_integration_tests.py --source tests/JointDriveTaskEditTests.cpp
#include "MainWindow.h"
#include "dialogs/DynamicAnalysisTaskDialog.h"
#include "io/ProjectFileService.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "templates/MotorQuadruped.h"
#include "ui/UiScale.h"

#include <QAbstractButton>
#include <QApplication>
#include <QDoubleSpinBox>
#include <QJsonArray>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QTableWidget>
#include <QCheckBox>
#include <QComboBox>
#include <QTabWidget>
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

enum class Action { Cancel, Save, Settings, ApplySettings, Ordinary, ActiveCurves, MotorDefaults };

QList<int> visibleDrives(const QTableWidget& table) {
    QList<int> rows;
    for (int i = 0; i < table.rowCount(); ++i)
        if (!table.isRowHidden(i)) rows.append(i);
    return rows;
}

// Exercise the secondary picker through its actual modal event loop. Checking
// items in the picker must not modify the parent until the selection is applied.
void selectJoints(QDialog* editor, const QList<int>& desired, bool apply = true) {
    auto* open = editor->findChild<QAbstractButton*>("addJointDrive");
    auto* axes = editor->findChild<QTableWidget*>("jointAxes");
    check(axes && open && open->isVisible() && open->isEnabled() && !editor->findChild<QWidget*>("driveSelect"),
          "expected a direct joint picker action");
    const auto before = visibleDrives(*axes);
    bool visited = false;
    QTimer interaction;
    interaction.setSingleShot(true);
    QObject::connect(&interaction, &QTimer::timeout, [&] {
        auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        check(dialog && dialog->objectName() == "driveSelectionDialog", "missing modal drive selection");
        auto* accept = dialog->findChild<QPushButton*>("applyDriveSelection");
        check(accept && accept->isVisible() && !dialog->findChild<QWidget*>("addJointDrive")
              && !dialog->findChild<QWidget*>("driveSelectionPreview"), "expected only the joint list");
        auto* list = dialog->findChild<QTableWidget*>("selectJoints");
        check(list && list->isVisible() && list->rowCount() == 8, "missing joint candidates");
        for (int i = 0; i < list->rowCount(); ++i) {
            auto* item = list->item(i, 0);
            check(item && (item->checkState() == Qt::Checked) == before.contains(i),
                  "picker selections do not reflect active joint curves");
            check(axes->item(i, 0) && axes->item(i, 0)->data(Qt::UserRole) == item->data(Qt::UserRole)
                      && axes->item(i, 0)->data(Qt::UserRole + 1) == item->data(Qt::UserRole + 1),
                  "picker and drive list disagree about joint identity");
            if (before.contains(i) == desired.contains(i)) continue;
            list->setCurrentCell(i, 0);
            item->setCheckState(desired.contains(i) ? Qt::Checked : Qt::Unchecked);
        }
        check(visibleDrives(*axes) == before, "picker changed active curves before confirmation");
        visited = true;
        if (apply) {
            check(accept->isEnabled(), "cannot apply joint selection");
            accept->click();
        } else {
            dialog->reject();
        }
    });
    interaction.start(0);
    open->click();
    check(visited, "drive selection did not open");
}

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
        if (action == Action::MotorDefaults) {
            poll.stop();
            auto* limits=joint->findChild<QCheckBox*>("jointMotorEnabled");
            auto* settingsButton=joint->findChild<QPushButton*>("jointMotor");
            auto* mode=joint->findChild<QComboBox*>("jointControlMode");
            auto* points=joint->findChild<QTableWidget*>("jointPoints");
            check(limits && mode && settingsButton && points, "missing motor default controls");
            for (int i: {0,1}) {
                selectJoints(joint,{i});
                check(!limits->isChecked() && !settingsButton->isVisible() && !settingsButton->isEnabled()
                      && points->rowCount()==2 && points->columnCount()==3
                      && mode->currentData()==(i==0 ? "position" : "velocity"),
                      "unused servo enabled limits on first activation");
                limits->click();
                check(limits->isChecked() && settingsButton->isEnabled() && settingsButton->isVisible(),
                      "could not opt into motor limits");
                limits->click();
            }
            selectJoints(joint,{2});
            check(limits->isChecked() && settingsButton->isEnabled() && points->item(1,1)->text().toDouble()>0.,
                  "saved nonempty servo lost its settings");
            stage=3;
            joint->reject();
            return;
        }
        if (action == Action::ActiveCurves) {
            poll.stop();
            auto* axes = joint->findChild<QTableWidget*>("jointAxes");
            auto* points = joint->findChild<QTableWidget*>("jointPoints");
            auto* remove = joint->findChild<QPushButton*>("driveRemove");
            check(axes && axes->rowCount() >= 8 && points && remove && !joint->findChild<QTabWidget*>("driveChannels"),
                  "missing unified drive list or removal control");
            auto verify = [&](const QList<int>& expected) {
                QApplication::processEvents(); // Apply pending layout changes before measuring a single trace.
                auto visible = visibleDrives(*axes);
                check(visible == expected, "unexpected visible velocity channels");
                const auto rows = joint->findChildren<QWidget*>("jointPlotRow");
                check(rows.size() == visible.size(), "curve count does not match visible drives");
                for (auto* row : rows) {
                    bool ok = false;
                    const int index = row->property("axisIndex").toInt(&ok);
                    check(row->isVisible() && ok && visible.removeOne(index),
                          "hidden, duplicate or incorrectly renumbered curve");
                }
                if (rows.size() == 1)
                    check(rows.front()->height() > 0 && 2 * rows.front()->height() <= joint->height(),
                          "single curve exceeds half the dialog height");
            };

            verify({}); // Enabled zero-speed dampers have no selected curves by default.
            selectJoints(joint, {5}, false);
            verify({});
            selectJoints(joint, {5});
            verify({5});
            selectJoints(joint, {1, 4}, false);
            verify({5});
            selectJoints(joint, {});
            verify({});

            selectJoints(joint, {3});
            verify({3});
            axes->setCurrentCell(3, 0);
            const auto* limit = joint->findChild<QCheckBox*>("jointMotorEnabled");
            auto* mode = joint->findChild<QComboBox*>("jointControlMode");
            check(limit && !limit->isChecked() && mode && mode->currentData()=="velocity",
                  "passive damping should not enable motor limits on a new curve");
            check(points->rowCount() == 2 && points->item(0, 1) && points->item(0, 1)->text().toDouble() == 0.
                      && points->item(0, 0)->text().toDouble()==0. && points->item(1, 0)->text().toDouble()>0.,
                  "missing full-duration blank velocity schedule");
            const auto checkTarget=[&] {
                check(points->currentRow()==1 && points->currentColumn()==1, "expected editable endpoint");
            };
            checkTarget();
            mode->setCurrentIndex(mode->findData("position"));
            checkTarget();
            mode->setCurrentIndex(mode->findData("velocity"));
            checkTarget();
            points->item(1, 1)->setText("2");
            const double end=points->item(1,0)->text().toDouble();
            auto* insert=joint->findChild<QPushButton*>("jointAdd");
            auto* erase=joint->findChild<QPushButton*>("jointDelete");
            check(insert && erase, "missing point actions");
            insert->click();
            check(points->rowCount()==3 && std::abs(points->item(1,0)->text().toDouble()-.5*end)<1.e-10
                      && std::abs(points->item(1,1)->text().toDouble()-1.)<1.e-10,
                  "new point must remain inside the original interval");
            erase->click();
            check(points->rowCount()==2 && points->item(1,1)->text().toDouble()==2., "deleted wrong point");
            verify({3});
            check(remove->isEnabled(), "cannot remove active velocity curve");
            remove->click();
            verify({});

            selectJoints(joint, {0, 1, 2, 3, 4, 5, 6, 7});
            verify({0, 1, 2, 3, 4, 5, 6, 7});
            selectJoints(joint, {1, 4, 7});
            verify({1, 4, 7});
            axes->setCurrentCell(4, 0);
            remove->click();
            verify({1, 7});
            stage = 3;
            auto* save = joint->findChild<QPushButton*>("driveAccept");
            check(save && save->isEnabled(), "cannot save explicit zero-speed curves");
            save->click();
            return;
        }
        if (id == 3 && action == Action::Ordinary) {
            auto* axes = joint->findChild<QTableWidget*>("jointAxes");
            auto* points = joint->findChild<QTableWidget*>("jointPoints");
            auto* method = joint->findChild<QCheckBox*>("driveDynamics");
            check(axes && method && method->isChecked() && points, "missing unified cable editor");
            const auto visible = visibleDrives(*axes);
            check(visible.size() == 1 && axes->item(visible.front(), 0)
                      && axes->item(visible.front(), 0)->data(Qt::UserRole + 1).toString() == "cable",
                  "cable-only task must show one cable drive");
            axes->setCurrentCell(visible.front(), 0);
            check(points->columnCount() == 2 && points->rowCount() == 2, "missing cable ramp points");
            method->setChecked(false);
            stage = 3;
            auto* ok = joint->findChild<QPushButton*>("driveAccept");
            check(ok && ok->isEnabled(), "cannot accept cable-only task");
            ok->click();
            return;
        }
        check(action != Action::Ordinary && (stage == 0 || stage == 2), "unexpected joint editor");
        auto* axes = joint->findChild<QTableWidget*>("jointAxes");
        auto* points = joint->findChild<QTableWidget*>("jointPoints");
        check(axes && visibleDrives(*axes).size() == 8 && !axes->isRowHidden(0) && points, "joint editor is not populated");
        axes->setCurrentCell(0, 0);
        check(points->rowCount() == 4 && points->item(1, 1), "wrong joint trajectory");
        if (stage == 0) points->item(1, 1)->setText("13");
        if (id == 2)
            check(points->columnCount() == 3 && points->item(1, 2) &&
                      !(points->item(1, 2)->flags() & Qt::ItemIsEditable), "ideal position speed must be derived");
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
    deadline.start(20000);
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
    check(task(3).dynamicOptions.robotDynamics["quasiStatic"].toBool() && !task(3).dynamicOptions.useJointMotors
          && task(3).dynamicOptions.cableDrives.front().deltaLength==-.001, "method/curve save");
    edit(window, 4, Action::Ordinary);
    auto& curves = task(2).dynamicOptions.robotDynamics;
    const auto beforeDefaultTest=curves;
    auto defaults=curves["jointDrives"].toArray();
    for (int i=0;i<defaults.size();++i) {
        auto channel=defaults[i].toObject();
        channel["enabled"]=false;
        channel["mode"]=i==1 ? "velocity" : "position";
        channel["kp"]=40.;
        channel["kd"]=3.;
        channel["limit"]=12.;
        channel["points"]=i==2 ? QJsonArray{QJsonArray{0.,0.,0.,0.},QJsonArray{.1,.3,0.,0.}}
                              : QJsonArray{QJsonValue(QJsonArray{0.,0.,0.,0.})};
        defaults[i]=channel;
    }
    curves["jointDrives"]=defaults;
    edit(window,2,Action::MotorDefaults);
    check(curves["jointDrives"].toArray()==defaults,"opening the editor changed stored servos");
    curves=beforeDefaultTest;
    auto definitions = curves["jointDrives"].toArray();
    for (int i=0; i<definitions.size(); ++i) {
        auto channel = definitions.at(i).toObject();
        channel["enabled"] = true;
        channel["mode"] = "velocity";
        channel["kd"] = .005;
        channel["limit"] = 12.;
        channel["points"] = QJsonArray{QJsonValue(QJsonArray{0., 0., 0., 0.})};
        definitions[i] = channel;
    }
    curves["jointDrives"] = definitions;
    edit(window, 2, Action::ActiveCurves);
    const auto savedChannels = task(2).dynamicOptions.robotDynamics["jointDrives"].toArray();
    check(savedChannels.size() == 8, "lost passive channels after removing commands");
    for (int i = 0; i < savedChannels.size(); ++i) {
        const auto channel = savedChannels.at(i).toObject();
        check(channel["enabled"].toBool(), "lost passive damping or explicit drive");
        if (i == 1 || i == 7) {
            check(channel["mode"] == "ideal" && channel["idealVelocity"].toBool(),
                  "explicit zero-speed curve was not retained");
        } else {
            check(channel["mode"] == "velocity" && channel["kd"].toDouble() == .005
                      && channel["points"] == definitions.at(i).toObject()["points"],
                  "removing a curve did not restore the original passive damper");
        }
    }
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
