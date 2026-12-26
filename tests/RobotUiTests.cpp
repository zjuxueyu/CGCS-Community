// Native joint drive editing, analysis, and saved project regression.
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "io/ProjectFileService.h"
#include "templates/MotorQuadruped.h"
#include "ui/UiScale.h"
#include "MainWindow.h"
#include <QAction>
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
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
                check(axis["mode"] == "ideal" && axis["enabled"].toBool()
                          && axis["points"].toArray().size() == (key == "backflip" ? 11 : 4),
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

void driveFromToolbar(MainWindow &window, bool powered) {
    QPushButton *analysis = nullptr;
    for (auto *button : window.findChildren<QPushButton *>("workspaceTabButton"))
        if (button->group() && button->group()->id(button) == 2)
            analysis = button;
    check(analysis && analysis->isEnabled(), "missing Analysis / Post-processing tab");
    analysis->click();
    QApplication::processEvents();
    check(analysis->isChecked(), "analysis tab did not activate");
    auto *drive = find<QToolButton>(&window, powered ? "analysisJointDrive" : "analysisDrive");
    check(drive->isEnabled(), "analysis drive command disabled");

    bool visited = false;
    std::exception_ptr failure;
    QTimer poll;
    QObject::connect(&poll, &QTimer::timeout, [&] {
        for (auto *w : QApplication::topLevelWidgets()) {
            if (!w->isVisible()) continue;
            if (auto *legacy = qobject_cast<DrivenSimulationTaskDialog *>(w)) {
                auto *launch = legacy->findChild<QPushButton*>("openJointDrives");
                if (launch) { launch->click(); return; }
            }
        }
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
            auto *motor = find<QPushButton>(page, "jointMotor");
            auto *ideal = find<QPushButton>(page, "jointIdeal");
            check(axes->rowCount()==8 && targets->columnCount()==2, "wrong axis or target columns");
            check(!page->findChild<QDoubleSpinBox*>("motorKp") && !ideal->isEnabled(), "motor enabled by default");
            check(find<QWidget>(page,"jointPreview")->isVisible() && find<QWidget>(page,"jointPlot")->isVisible(),
                  "missing linked preview or plot");
            if (!powered) {
                check(!ok->isEnabled() && axes->item(0,0)->checkState() == Qt::Unchecked,
                      "unconfigured model should retain passive axes");
                targets->item(1,1)->setText("8");
                check(ok->isEnabled() && axes->item(0,0)->checkState()==Qt::Checked,
                      "entering a position should enable ideal drive");
                snap(page,"joint-passive");
                page->reject();
                return;
            }
            check(ok->isEnabled() && targets->rowCount()==4 && axes->item(0,0)->checkState()==Qt::Checked,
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
            const auto settings = [&](bool confirm) {
                bool second = false;
                QTimer::singleShot(0, page, [&] {
                    auto* editor = qobject_cast<QDialog*>(QApplication::activeModalWidget());
                    if (!editor || editor==page) return;
                    auto* gain = editor->findChild<QDoubleSpinBox*>("motorKp");
                    auto* buttons = editor->findChild<QDialogButtonBox*>();
                    second = gain && buttons;
                    if (!second || !confirm) editor->reject();
                    else {
                        gain->setValue(72.);
                        snap(editor, "joint-drive-motor");
                        buttons->button(QDialogButtonBox::Ok)->click();
                    }
                });
                motor->click();
                check(second && ideal->isEnabled()==confirm, "motor change did not respect accept/cancel");
            };
            settings(false);
            settings(true);
            ideal->click();
            check(!ideal->isEnabled() && targets->rowCount()==4, "failed to restore ideal trajectory");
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
    const auto &result = task.dynamicResult;
    std::cerr << "Native drive: " << task.runtimeStatus.toStdString() << " "
              << task.runtimeMessage.toStdString() << std::endl;
    check(task.typeKey == "dynamic" && o.analysisType == "driven" && o.useJointMotors
              && o.startFromCurrentState && o.considerGroundContact && task.options.considerSelfWeight
              && task.options.activeLoadGroupIds.empty() && o.totalTime == .02 && o.timeStep == .0005
              && o.robotDynamics["bodies"] == properties["bodies"] && o.robotDynamics["tensionOnly"] == properties["tensionOnly"]
              && o.robotDynamics["jointDrives"].toArray().size() == 8 && !o.robotDynamics.contains("motorOverrides"), "wrong options after creating a motor task");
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
