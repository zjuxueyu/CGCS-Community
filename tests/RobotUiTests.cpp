// Native joint drive editing, analysis, and saved project regression.
#include "io/ProjectFileService.h"
#include "templates/MotorQuadruped.h"
#include "ui/UiScale.h"
#include "MainWindow.h"
#include <QAction>
#include <QAbstractButton>
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFile>
#include <QFontDatabase>
#include <QJsonArray>
#include <QKeySequence>
#include <QMessageBox>
#include <QPushButton>
#include <QSet>
#include <QSlider>
#include <QStandardPaths>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QThread>
#include <QTimer>
#include <QToolButton>
#include <cmath>
#include <exception>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool ok, const char *msg) {
    if (!ok)
        throw std::runtime_error(msg);
}
template <class W> W *find(QWidget *w, const char *name) {
    auto *obj = w->findChild<W *>(name);
    check(obj, name);
    return obj;
}
void snap(QWidget *d, const QString &name) {
    auto dir = qEnvironmentVariable("CGCS_ROBOT_UI_SCREENSHOTS");
    if (!dir.isEmpty()) {
        QApplication::processEvents();
        d->grab().save(dir + "/" + name + ".png");
    }
}

// Read only the published state, as in DrivenTaskEditViewportTests. The
// analysis is created, started and saved through the regular UI handlers.
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
struct WindowTasks {
    using type = gt::analysis::AnalysisTaskState MainWindow::*;
    friend type member(WindowTasks);
};
template struct Access<WindowTasks, &MainWindow::analysisTaskState_>;

struct WindowPath {
    using type = QString MainWindow::*;
    friend type member(WindowPath);
};
template struct Access<WindowPath, &MainWindow::currentProjectPath_>;
struct WindowDirty {
    using type = bool MainWindow::*;
    friend type member(WindowDirty);
};
template struct Access<WindowDirty, &MainWindow::projectDirty_>;
struct SaveCopy {
    using type = bool (MainWindow::*)(const QString &);
    friend type member(SaveCopy);
};
template struct Access<SaveCopy, &MainWindow::saveProjectToPath>;

void checkDriveExamples(const QTemporaryDir &tmp) {
    MainWindow window;
    const auto &state = window.*member(WindowTasks{});
    const auto &path = window.*member(WindowPath{});
    const auto &dirty = window.*member(WindowDirty{});
    const auto asset = [](const QString &name) {
        QFile file(QApplication::applicationDirPath() + "/tools/robotics/" + name);
        check(file.open(QIODevice::ReadOnly), "missing bundled example");
        return file.readAll();
    };
    const auto flip = asset("Backflip.cgcs");
    const auto cable = asset("Motor-cable.cgcs");
    for (const QString key : {"quadruped", "backflip", "motor-cable"}) {
        QString error;
        if (!window.loadDriveExample(key, &error))
            throw std::runtime_error((key + ": " + error).toStdString());
        check(path.isEmpty() && dirty, "example must be an untitled, editable copy");
        if (key == "motor-cable") {
            check(state.tasks.size() == 2 && state.tasks[0].dynamicResult.motorHistory.size() == 1
                      && state.tasks[1].hasResult, "missing coupled results");
        } else {
            check(state.tasks.size() == 1, "quadruped task count");
            const auto &opt = state.tasks.front().dynamicOptions;
            const auto drives = opt.robotDynamics["jointDrives"].toArray();
            check(opt.analysisType == "driven" && opt.useJointMotors && drives.size() == 8
                      && opt.robotDynamics["bodies"].toArray().size() == 9
                      && opt.robotDynamics["tensionOnly"].toArray().size() == 4,
                  "expected native eight-axis quadruped");
            for (const auto &item : drives) {
                const auto axis = item.toObject();
                // Preserve the original 11 knots, with 63 intermediate
                // samples on each of the six moving spans of the backflip.
                const int pointCount = key == "backflip" ? 11 + 6 * 63 : 4;
                check(axis["mode"] == "ideal" && axis["enabled"].toBool()
                          && axis["points"].toArray().size() == pointCount,
                      "wrong quadruped example trajectory");
            }
        }
        const auto copy = tmp.filePath(key + "-copy.cgcs");
        check((window.*member(SaveCopy{}))(copy) && path == copy && !dirty, "save example as copy");
        gt::io::ProjectWorkspace reopened;
        check(gt::io::ProjectFileService::loadProjectWorkspace(copy, reopened, &error)
                  && reopened.analysisTaskState.tasks.size() == state.tasks.size()
                  && reopened.analysisTaskState.tasks.front().dynamicOptions.robotDynamics ==
                     state.tasks.front().dynamicOptions.robotDynamics,
              "saved example changed on reopen");
        check(asset("Backflip.cgcs") == flip && asset("Motor-cable.cgcs") == cable,
              "example save modified a bundled project");
        std::cout << "Native example passed: " << key.toStdString() << std::endl;
    }
}

// The main window is hidden in this test, so use the standalone selection lists.
void selectDrives(QDialog* page, const QSet<int>& cables, bool confirm) {
    check(!page->findChild<QWidget*>("driveSelect"), "obsolete choose-type action in drive editor");
    for (const char* name : {"addJointDrive","addCableDrive","addAirDrive","addSupportDrive"})
        check(find<QAbstractButton>(page,name)->isVisible(), "drive type action is not visible in the editor");
    check(!find<QAbstractButton>(page,"addAirDrive")->isEnabled(), "no chamber is available in this fixture");
    auto* action=find<QAbstractButton>(page,cables.isEmpty() ? "addJointDrive" : "addCableDrive");
    check(action->isEnabled(),"direct drive action is disabled");
    bool visited = false;
    std::exception_ptr failure;
    QTimer open;
    open.setSingleShot(true);
    QObject::connect(&open, &QTimer::timeout, [&] {
        auto* selector = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!selector || selector == page) return;
        visited = true;
        try {
            check(selector->objectName()=="driveSelectionDialog", "wrong selection dialog");
            check(!selector->findChild<QWidget*>("driveSelectionPreview")
                  && !selector->findChild<QWidget*>(action->objectName()),
                  "unexpected secondary preview or drive type selector");
            if (cables.isEmpty()) {
                auto* list = find<QTableWidget>(selector, "selectJoints");
                check(list->isVisible() && list->rowCount()==8, "joint picker has the wrong targets");
                for (int i : {0,1}) {
                    list->setCurrentCell(i,0);
                    auto* item = list->item(i,0);
                    check(item && item->checkState()==Qt::Unchecked, "inactive joint selected by default");
                    item->setCheckState(Qt::Checked);
                }
                snap(selector, "select-joints");
            } else {
                auto* list = find<QTableWidget>(selector, "selectCables");
                check(list->isVisible(), "cable action did not open the cable list");
                QSet<int> picked;
                for (int i=0;i<list->rowCount();++i) {
                    auto* item=list->item(i,0);
                    const int id=item->data(Qt::UserRole).toInt();
                    if (!cables.contains(id) || item->data(Qt::UserRole+1).toInt()!=0) continue;
                    item->setCheckState(Qt::Checked);
                    if (item->checkState()==Qt::Checked) picked.insert(id);
                }
                check(picked==cables, "missing whole cable in group picker");
                snap(selector, "select-cables");
            }
            if (!confirm) {
                selector->reject();
                return;
            }
            auto* apply = find<QPushButton>(selector, "applyDriveSelection");
            check(apply->isEnabled(), "cannot confirm selection");
            apply->click();
            check(selector->result()==QDialog::Accepted, "drive selection was not accepted");
        } catch (...) {
            failure = std::current_exception();
            selector->reject();
        }
    });
    open.start(0);
    action->click();
    if (failure) std::rethrow_exception(failure);
    check(visited, "drive selection dialog did not open");
}

void driveFromToolbar(MainWindow &window, bool powered) {
    QPushButton *analysis = nullptr;
    for (auto *button : window.findChildren<QPushButton *>("workspaceTabButton"))
        if (button->group() && button->group()->id(button) == 2)
            analysis = button;
    check(analysis && analysis->isEnabled(), "missing Analysis / Post-processing tab");
    analysis->click();
    QApplication::processEvents();
    check(analysis->isChecked(), "analysis tab did not activate");
    auto *drive = find<QToolButton>(&window, "analysisDrive");
    check(drive->isEnabled() && !drive->menu() && !window.findChild<QToolButton*>("analysisJointDrive"),
          "expected a single drive button without a submenu");

    bool visited = false;
    std::exception_ptr failure;
    QTimer poll;
    QObject::connect(&poll, &QTimer::timeout, [&] {
        auto* page = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!page || page->objectName() != "jointDriveDialog") return;
        poll.stop();
        visited = true;
        try {
            auto *ok = find<QPushButton>(page, "driveAccept");
            auto *axes = find<QTableWidget>(page, "jointAxes");
            auto *targets = find<QTableWidget>(page, "jointPoints");
            auto *time = find<QDoubleSpinBox>(page, "driveDuration");
            auto *timeline = find<QSlider>(page, "jointTime");
            auto *mode = find<QComboBox>(page, "jointControlMode");
            auto *limits = find<QCheckBox>(page, "jointMotorEnabled");
            auto *motor = find<QPushButton>(page, "jointMotor");
            auto *dynamics = find<QCheckBox>(page, "driveDynamics");
            check(!page->findChild<QWidget*>("driveChannels") && dynamics->isChecked(),
                  "expected one drive workspace with shared dynamics");
            auto visibleRows = [&] {
                int count = 0;
                for (int row = 0; row < axes->rowCount(); ++row)
                    if (!axes->isRowHidden(row)) ++count;
                return count;
            };
            check(visibleRows()==(powered ? 8 : 0), "the main list must show only active drives");
            dynamics->setChecked(false);
            if (powered) {
                int cableRow = -1;
                for (int i = 0; i < axes->rowCount(); ++i) {
                    auto* target = axes->item(i,0);
                    if (target && target->data(Qt::UserRole+1).toString()=="cable") {
                        cableRow = i;
                        break;
                    }
                }
                check(cableRow>=0 && axes->isRowHidden(cableRow), "missing inactive cable target");
                const int id = axes->item(cableRow,0)->data(Qt::UserRole).toInt();
                check(id>0, "cable ID missing from drive model");
                selectDrives(page, {id}, true);
                check(visibleRows()==9 && !axes->isRowHidden(cableRow),
                      "picking a cable should add one group without losing the joint drives");
                axes->setCurrentCell(cableRow,0);
                check(targets->rowCount()>=2 && targets->columnCount()==2 && !mode->isVisible(),
                      "missing cable curve in shared schedule editor");
                targets->item(targets->rowCount()-1,0)->setText("0.01");
                targets->item(targets->rowCount()-1,1)->setText("-0.01");
                snap(page, "drive-curves");
            } else {
                check(!ok->isEnabled(), "unconfigured model should retain passive axes");
                selectDrives(page, {}, false);
                check(!ok->isEnabled() && visibleRows()==0, "cancel committed draft selection");
                selectDrives(page, {}, true);
                check(ok->isEnabled() && visibleRows()==2 && !axes->isRowHidden(0) && !axes->isRowHidden(1),
                      "joint selection did not add the requested axes");
            }
            check(!dynamics->isChecked(), "selection changed global analysis mode");
            dynamics->setChecked(true);
            axes->setCurrentCell(0,0);
            const int position = mode->findData("position"), velocity = mode->findData("velocity");
            check(targets->rowCount()>=2 && targets->columnCount()==3
                      && targets->item(1,1) && targets->item(1,2), "wrong axis or target columns");
            check(mode->isVisible() && position >= 0 && velocity >= 0 && mode->currentIndex()==position
                      && !(targets->item(0,0)->flags() & Qt::ItemIsEditable)
                      && !(targets->item(0,1)->flags() & Qt::ItemIsEditable)
                      && !(targets->item(0,2)->flags() & Qt::ItemIsEditable)
                      && !(targets->item(1,2)->flags() & Qt::ItemIsEditable),
                  "ideal position should fix the origin and derive the speed from positions");
            check(!limits->isChecked() && !motor->isEnabled() && !page->findChild<QPushButton*>("jointIdeal"),
                  "new joint drives should default to unlimited motion");
            check(find<QWidget>(page,"jointPreview")->isVisible() && find<QWidget>(page,"jointPlot")->isVisible(),
                  "missing linked preview or plot");
            if (!powered) {
                targets->item(1,1)->setText("8");
                check(ok->isEnabled() && visibleRows()==2, "position edit changed active axes");
                const auto duration = targets->item(1,0)->text().toDouble();
                check(duration>0. && std::abs(targets->item(0,2)->text().toDouble()-8./duration)<1.e-8
                          && targets->item(1,2)->text().toDouble()==0.,
                      "position schedule did not update outgoing speed and terminal hold");
                snap(page,"joint-passive");

                axes->setCurrentCell(1,0);
                mode->setCurrentIndex(velocity);
                check(visibleRows()==2 && !limits->isChecked()
                          && targets->rowCount()>=2 && targets->columnCount()==3
                          && targets->horizontalHeaderItem(1) && targets->horizontalHeaderItem(1)->text().contains("°/s")
                          && targets->item(1,1) && targets->item(1,2)
                          && (targets->item(1,1)->flags() & Qt::ItemIsEditable)
                          && !(targets->item(1,2)->flags() & Qt::ItemIsEditable),
                      "velocity mode must expose editable speed and read-only angle");
                targets->item(1,1)->setText("16");
                const double t = targets->item(1,0)->text().toDouble();
                check(!axes->isRowHidden(1) && t > 0.
                          && std::abs(targets->item(1,2)->text().toDouble() - 8. * t)<1.e-8,
                      "integrated angle of the linear 0 to 16 deg/s speed ramp is incorrect");
                timeline->setValue(timeline->maximum()/2);
                snap(page, "joint-velocity");
                axes->setCurrentCell(0,0);
                check(mode->currentIndex()==position && targets->item(1,1)->text().toDouble()==8.,
                      "editing velocity changed another joint");
                mode->setCurrentIndex(velocity);
                mode->setCurrentIndex(position);
                check(targets->item(1,1)->text().toDouble()==8.
                          && std::abs(targets->item(0,2)->text().toDouble()-8./duration)<1.e-8,
                      "lost position or derived speed after switching control modes");
                axes->setCurrentCell(1,0);
                check(mode->currentIndex()==velocity && targets->item(1,1)->text().toDouble()==16.,
                      "lost the velocity schedule on axis selection");
                page->reject();
                return;
            }
            check(ok->isEnabled() && targets->rowCount()==4 && !axes->isRowHidden(0),
                  "model trajectory not transferred to ideal input");
            check(find<QCheckBox>(page, "driveGround")->isChecked()
                      && find<QCheckBox>(page, "driveWeight")->isChecked()
                      && !find<QCheckBox>(page, "driveAutoSteps")->isChecked()
                      && find<QDoubleSpinBox>(page, "driveStepMs")->value()==.5
                      && find<QDoubleSpinBox>(page, "driveFriction")->value()==.6,
                  "missing inherited conditions");
            axes->setCurrentCell(1,0);
            timeline->setValue(qRound(timeline->maximum() * .356));
            snap(page, "joint-drive");
            const QString original = targets->item(1,1)->text();
            limits->click();
            check(limits->isChecked() && motor->isEnabled() && mode->currentIndex()==position,
                  "enabling limits changed the control mode");
            const auto settings = [&](double replacement, bool confirm) {
                bool second = false;
                double before = 0.;
                QTimer open;
                open.setSingleShot(true);
                QObject::connect(&open, &QTimer::timeout, [&] {
                    auto* editor = qobject_cast<QDialog*>(QApplication::activeModalWidget());
                    if (!editor || editor==page) return;
                    auto* limit = editor->findChild<QDoubleSpinBox*>("motorLimit");
                    auto* buttons = editor->findChild<QDialogButtonBox*>();
                    second = editor->objectName()=="motorLimitsDialog" && limit && buttons
                             && buttons->button(QDialogButtonBox::Ok)
                             && !editor->findChild<QTableWidget*>() && !editor->findChild<QComboBox*>()
                             && !editor->findChild<QDoubleSpinBox*>("motorKp");
                    if (!second) {
                        editor->reject();
                        return;
                    }
                    before = limit->value();
                    limit->setValue(replacement);
                    if (confirm) {
                        snap(editor, "joint-drive-motor");
                        buttons->button(QDialogButtonBox::Ok)->click();
                    } else editor->reject();
                });
                open.start(0);
                motor->click();
                check(second && limits->isChecked() && mode->currentIndex()==position,
                      "motor dialog must only edit limits");
                return before;
            };
            const double initialLimit = settings(53., false);
            check(initialLimit > 0. && settings(72., true)==initialLimit, "cancel changed the output limit");
            axes->setCurrentCell(0,0);
            check(!limits->isChecked() && !motor->isEnabled(), "limit switch leaked to another joint");
            axes->setCurrentCell(1,0);
            check(limits->isChecked() && motor->isEnabled() && settings(53., false)==72.,
                  "confirmed output limit lost on axis change");
            limits->click();
            check(!limits->isChecked() && !motor->isEnabled() && targets->rowCount()==4
                      && targets->item(1,1)->text()==original,
                  "disabling limits changed the original ideal trajectory");
            time->setValue(.02);
            ok->click();
            check(page->result()==QDialog::Accepted, "joint settings rejected");
        } catch (...) {
            failure = std::current_exception();
            page->reject();
        }
    });
    poll.start(40);
    drive->click();
    poll.stop();
    if (failure) std::rethrow_exception(failure);
    check(visited, "drive dialog did not open");
}

void nativeDrive(const QTemporaryDir &tmp) {
    using gt::io::ProjectFileService;
    auto project = gt::templates::makeMotorQuadruped();
    auto passive = project;
    passive.analysisTaskState.tasks.clear();
    for (const auto &joint : project.modellingModel.constraints())
        check(passive.modellingModel.setConstraintMotors(joint.id, {}), "clear test motors");
    auto &source = project.analysisTaskState.tasks.front().dynamicOptions.robotDynamics;
    const QJsonObject properties = source;
    const auto &first = project.modellingModel.constraints().front();
    auto overrideAxis = gt::model::jointMotorsToJson(first.motors).first().toObject();
    overrideAxis["jointId"] = first.id;
    overrideAxis["enabled"] = false;
    source["motorOverrides"] = QJsonArray{overrideAxis}; // Must not leak to the new drive.
    // Legacy project attachments must survive edits without supplying any task settings.
    project.legacyRobotWorkspace = QJsonObject{{"scenarios", QJsonObject{{"archived", QJsonArray{1, 2, 3}}}}};
    const auto passivePath = tmp.filePath("passive.cgcs");
    const auto path = tmp.filePath("native-drive.cgcs");
    QString error;
    check(ProjectFileService::saveProjectWorkspace(passivePath, passive, &error)
              && ProjectFileService::saveProjectWorkspace(path, project, &error),
          "cannot save native test models");

    MainWindow window;
    check(find<QAction>(&window, "openNativeQuadruped")->shortcut() == QKeySequence("Ctrl+Alt+R"),
          "missing native quadruped shortcut");
    const auto &state = window.*member(WindowTasks{});
    QElapsedTimer elapsed;
    elapsed.start();
    QString unexpected;
    QTimer guard;
    QObject::connect(&guard, &QTimer::timeout, [&] {
        for (auto *w : QApplication::topLevelWidgets()) {
            auto *dialog = qobject_cast<QDialog *>(w);
            if (!dialog || !dialog->isVisible())
                continue;
            if (auto *message = qobject_cast<QMessageBox *>(dialog)) {
                unexpected = message->text();
                std::cerr << "Unexpected message: " << unexpected.toStdString() << std::endl;
                message->done(QMessageBox::Cancel);
            } else if (elapsed.elapsed() > 90000) {
                unexpected = "native drive dialog timeout";
                dialog->reject();
            }
        }
    });
    guard.start(100);
    check(window.loadProjectFromPath(passivePath, &error), "load unpowered model");
    driveFromToolbar(window, false);
    check(state.tasks.empty(), "created an empty motor task");
    check(window.loadProjectFromPath(path, &error), "load native quadruped");
    check(state.tasks.size() == 1, "missing original quadruped task");
    driveFromToolbar(window, true);
    check(state.tasks.size() == 2, "drive did not create exactly one new task");
    while (state.tasks.back().runtimeStatus == "running" && elapsed.elapsed() < 90000) {
        QApplication::processEvents();
        QThread::msleep(15);
    }
    const auto &task = state.tasks.back();
    const auto &o = task.dynamicOptions;
    check(o.cableDrives.size()==1 && std::abs(o.cableDrives.front().deltaLength+1.e-5)<1.e-10
          && !o.robotDynamics["quasiStatic"].toBool(), "missing cable curve or wrong global method");
    const auto &result = task.dynamicResult;
    std::cerr << "Native drive: " << task.runtimeStatus.toStdString() << " "
              << task.runtimeMessage.toStdString() << std::endl;
    check(task.typeKey == "dynamic" && o.analysisType == "driven" && o.useJointMotors
              && o.startFromCurrentState && o.considerGroundContact && task.options.considerSelfWeight
              && task.options.activeLoadGroupIds.empty() && o.totalTime == .02 && o.timeStep == .0005
              && o.robotDynamics["bodies"] == properties["bodies"] && o.robotDynamics["tensionOnly"] == properties["tensionOnly"]
              && o.robotDynamics["jointDrives"].toArray().size() == 8 && !o.robotDynamics.contains("motorOverrides"), "wrong options after creating a motor task");
    for (const auto &entry : o.robotDynamics["jointDrives"].toArray()) {
        const auto spec = entry.toObject();
        check(spec["mode"]=="ideal" && !spec["idealVelocity"].toBool() && spec["enabled"].toBool()
                  && !spec["limitsEnabled"].toBool(), "expected ideal position commands on every joint");
        const auto points = spec["points"].toArray();
        check(points.size()==4 && points.at(1).toArray().size()==4, "lost position schedule");
        for (const auto& point : points)
            check(point.toArray().at(2).toDouble()==0., "derived speed stored as a command");
    }
    check(task.runtimeStatus == "completed" && task.hasResult && result.completed
              && result.completedSteps == result.totalSteps && result.completedSteps == 40
              && task.staticResult.steps.size() >= 2 && result.motorHistory.size() == 8,
          "background motor solve incomplete");
    for (const auto &axis : result.motorHistory)
        check(axis.mode == "ideal" && axis.samples.size() >= 2 && std::abs(axis.samples.back()[0] - .02) < 1.e-10
                  && std::abs(axis.samples.back()[1]-axis.samples.back()[2]) < 1.e-8
                  && std::isfinite(axis.samples.back()[5]), "incomplete motor result");

    check(QMetaObject::invokeMethod(&window, "handleSaveProject", Qt::DirectConnection),
          "save action unavailable");
    gt::io::ProjectWorkspace reopened;
    check(ProjectFileService::loadProjectWorkspace(path, reopened, &error)
              && reopened.analysisTaskState.tasks.size() == 2, "reload native drive");
    check(reopened.legacyRobotWorkspace == project.legacyRobotWorkspace,
          "legacy attachment changed during native project edits");
    const auto &saved = reopened.analysisTaskState.tasks.back();
    check(saved.dynamicOptions.cableDrives.size()==1
          && saved.dynamicOptions.cableDrives[0].timeDeltaTable==o.cableDrives[0].timeDeltaTable,
          "lost cable profile on reload");
    check(saved.hasResult && saved.dynamicResult.completed && saved.dynamicResult.motorHistory.size() == 8
              && saved.dynamicResult.motorHistory.front().samples == result.motorHistory.front().samples
              && saved.staticResult.steps.size() == task.staticResult.steps.size()
              && saved.dynamicOptions.robotDynamics == o.robotDynamics
              && reopened.analysisTaskState.tasks.front().dynamicOptions.robotDynamics == source,
          "saved native results or original overrides changed");
    check(unexpected.isEmpty(), "unexpected warning or timeout during native drive");
    std::cout << "Native drive desktop workflow passed" << std::endl;
}

} // namespace

int main(int argc, char **argv) {
    QStandardPaths::setTestModeEnabled(true);
    QApplication app(argc, argv);
    try {
        app.setStyle("Fusion");
        auto palette = app.palette();
        palette.setColor(QPalette::Window, QColor("#1e242b"));
        palette.setColor(QPalette::WindowText, QColor("#d5dde5"));
        palette.setColor(QPalette::Text, QColor("#d5dde5"));
        palette.setColor(QPalette::Base, QColor("#1c2127"));
        palette.setColor(QPalette::AlternateBase, QColor("#20262d"));
        palette.setColor(QPalette::Button, QColor("#262d35"));
        palette.setColor(QPalette::ButtonText, QColor("#d5dde5"));
        app.setPalette(palette);
        gt::ui::UiScale::instance().initialize(app.primaryScreen());
        app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());
        const int font = QFontDatabase::addApplicationFont("C:/Windows/Fonts/msyh.ttc");
        auto names = QFontDatabase::applicationFontFamilies(font);
        if (!names.isEmpty())
            app.setFont(QFont(names.front(), 10));
        QTemporaryDir tmp;
        check(tmp.isValid(), "test folder");
        nativeDrive(tmp);
        if (app.arguments().contains("--native-drive-ui"))
            return 0;
        checkDriveExamples(tmp);
        std::cout << "Robot desktop workflow passed" << std::endl;
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
