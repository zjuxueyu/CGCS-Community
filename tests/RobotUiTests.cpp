// Full desktop workflow, including a re-open without the source URDF.
#include "dialogs/RobotWorkbench.h"
#include "analysis/ArticulatedDynamics.h"
#include "io/ProjectFileService.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"
#include "MainWindow.h"
#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QFontDatabase>
#include <QJsonArray>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSlider>
#include <QStandardPaths>
#include <QTableWidget>
#include <QTabWidget>
#include <QTemporaryDir>
#include <QThread>
#include <QTimer>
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
void click(QWidget *d, const char *name) {
    auto *b = find<QPushButton>(d, name);
    check(b->isEnabled(), name);
    b->click();
}
void snap(QWidget *d, const QString &name) {
    auto dir = qEnvironmentVariable("CGCS_ROBOT_UI_SCREENSHOTS");
    if (!dir.isEmpty()) {
        QApplication::processEvents();
        d->grab().save(dir + "/" + name + ".png");
    }
}
void run(QWidget *d) {
    click(d, "robotSolve");
    QElapsedTimer clock;
    clock.start();
    while (!find<QPushButton>(d, "robotSolve")->isEnabled() && clock.elapsed() < 90000) {
        QApplication::processEvents();
        QThread::msleep(15);
    }
    auto *log = find<QPlainTextEdit>(d, "robotLog");
    std::cerr << log->toPlainText().toStdString() << "\n"
              << find<QLabel>(d, "robotStatus")->text().toStdString() << "\n";
    check(find<QPushButton>(d, "robotSolve")->isEnabled(), "solve timeout");
    check(find<QPushButton>(d, "robotRestore")->isEnabled(), "missing result");
}
void edit(QWidget *d, bool body) {
    bool visited = false;
    QTimer::singleShot(0, d, [&] {
        auto *page = qobject_cast<QDialog *>(QApplication::activeModalWidget());
        if (!page || page == d)
            return;
        if (body) {
            auto *properties = page->findChild<QTableWidget *>("robotProperties");
            visited = properties && properties->rowCount() > 2;
            if (visited)
                snap(page, "links");
        } else {
            auto *axes = page->findChild<QTableWidget *>("robotAxes");
            auto *knots = page->findChild<QTableWidget *>("robotKnots");
            visited = axes && knots && axes->rowCount() == 6 && knots->rowCount() > 5;
            if (visited) {
                axes->setCurrentCell(2, 0);
                axes->setCurrentCell(1, 0);
                snap(page, "drives");
            }
        }
        auto *ok = page->findChild<QDialogButtonBox *>();
        if (visited && ok)
            ok->button(QDialogButtonBox::Ok)->click();
        else
            page->reject();
    });
    click(d, body ? "robotModelEdit" : "robotDrives");
    check(visited, "editor unavailable");
}
} // namespace

int main(int argc, char **argv) {
    QStandardPaths::setTestModeEnabled(true);
    QApplication app(argc, argv);
    if (app.arguments().value(1) == "--robot-dynamics")
        return gt::analysis::runRobotAnalysis(app.arguments());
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
        gt::io::ProjectWorkspace workspace;
        auto save = [&](const QJsonObject &s) { workspace.robotDynamicsState = s; };
        QWidget parent;
        gt::ui::showRobotWorkbench(&parent, {}, save);
        auto *d = find<QDialog>(&parent, "robotWorkbench");
        d->resize(1160, 790);
        auto *mode = find<QComboBox>(d, "robotMode");
        gt::io::ProjectWorkspace comparison;
        QString comparisonError;
        check(gt::io::ProjectFileService::loadProjectWorkspace(QApplication::applicationDirPath() +
                                                                   "/tools/robotics/Motor-cable.cgcs",
                                                               comparison, &comparisonError),
              "missing coupled example");
        check(comparison.analysisTaskState.tasks.size() == 2 &&
                  comparison.analysisTaskState.tasks[0].dynamicResult.motorHistory.size() == 1 &&
                  comparison.analysisTaskState.tasks[1].hasResult,
              "missing coupled results");
        check(mode->currentData() == "biped", "initial model");
        edit(d, true);
        edit(d, false);
        find<QCheckBox>(d, "robotFeedback")->setChecked(true);
        find<QCheckBox>(d, "robotSelfContact")->setChecked(true);
        run(d);
        auto *slider = find<QSlider>(d, "robotSeek");
        slider->setValue(74);
        auto *channels = find<QComboBox>(d, "robotCurve");
        check(slider->maximum() > 100 && channels->count() > 25, "replay/curves");
        snap(d, "biped");
        auto scenes = workspace.robotDynamicsState["scenarios"].toObject();
        auto record = scenes["biped"].toObject();
        auto m = record["result"].toObject()["summary"].toObject()["metrics"].toObject();
        check(m["flight"].toDouble() > .18 && m["stableLanding"].toBool(), "biped landing");
        check(!record["source"].toString().isEmpty(), "missing source");
        auto path = tmp.filePath("robot.cgcs");
        QString error;
        check(gt::io::ProjectFileService::saveProjectWorkspace(path, workspace, &error), "save workspace");
        auto dir = qEnvironmentVariable("CGCS_ROBOT_UI_SCREENSHOTS");
        if (!dir.isEmpty())
            QFile::copy(path, dir + "/Biped.cgcs");
        d->close();
        QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        gt::io::ProjectWorkspace loaded;
        check(gt::io::ProjectFileService::loadProjectWorkspace(path, loaded, &error), "load workspace");
        check(loaded.robotDynamicsState == workspace.robotDynamicsState, "workspace data changed");
        gt::ui::showRobotWorkbench(&parent, loaded.robotDynamicsState, save);
        d = find<QDialog>(&parent, "robotWorkbench");
        d->resize(1160, 790);
        check(find<QSlider>(d, "robotSeek")->maximum() > 100, "saved result missing");
        run(d);
        auto rerun = workspace.robotDynamicsState["scenarios"].toObject()["biped"].toObject();
        check(record["result"] == rerun["result"], "embedded rerun changed");
        mode = find<QComboBox>(d, "robotMode");
        for (const QString key : {"humanoid", "quad", "quadFlip", "passive", "hopper", "pendulum"}) {
            const int index = mode->findData(key);
            check(index >= 0, "missing preset");
            mode->setCurrentIndex(index);
            run(d);
            auto *play = find<QSlider>(d, "robotSeek");
            if (key == "humanoid" || key == "quad" || key == "quadFlip" || key == "hopper") {
                click(d, "robotTakeoff");
                const int first = play->value();
                click(d, "robotTouchdown");
                const int end = play->value();
                click(d, "robotApex");
                check(first < play->value() && play->value() < end, "event navigation mismatch");
            } else
                play->setValue(play->maximum() / 3);
            snap(d, key);
        }
        mode->setCurrentIndex(mode->findData("quadFlip"));
        bool metrics = false;
        QTimer::singleShot(0, d, [&] {
            auto *report = qobject_cast<QDialog *>(QApplication::activeModalWidget());
            if (!report || report == d)
                return;
            auto *table = report->findChild<QTableWidget *>("robotEfforts");
            auto *tabs = report->findChild<QTabWidget *>();
            metrics = table && table->rowCount() == 12 && tabs && tabs->count() >= 3;
            if (metrics) {
                tabs->setCurrentWidget(table);
                snap(report, "report");
            }
            report->reject();
        });
        click(d, "robotDetails");
        check(metrics, "incomplete joint metrics");
        click(d, "robotAttach");
        check(gt::io::ProjectFileService::saveProjectWorkspace(path, workspace, &error),
              "save scene collection");
        check(gt::io::ProjectFileService::loadProjectWorkspace(path, loaded, &error),
              "reload scene collection");
        check(loaded.robotDynamicsState == workspace.robotDynamicsState &&
                  loaded.robotDynamicsState["scenarios"].toObject().size() == 7,
              "scene data changed");
        if (!dir.isEmpty())
            QFile::copy(path, dir + "/Robots.cgcs");
        mode->setCurrentIndex(mode->findData("biped"));
        check(find<QComboBox>(d, "robotCurve")->count() > 25, "scene switch lost result");
        find<QDoubleSpinBox>(d, "robotStep")->setValue(.25);
        check(!d->findChild<QSlider *>("robotSeek"), "stale playback after input changed");
        d->close();
        QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        MainWindow window;
        check(find<QAction>(&window, "openRobotDynamics")->shortcut() == QKeySequence("Ctrl+Alt+R"),
              "missing action");
        window.openModelFileInBackground(path);
        QElapsedTimer wait;
        wait.start();
        while (window.modelFileOpenRunning() && wait.elapsed() < 20000) {
            QApplication::processEvents();
            QThread::msleep(15);
        }
        d = find<QDialog>(&window, "robotWorkbench");
        check(find<QComboBox>(d, "robotMode")->currentData() == "quadFlip", "wrong active scenario");
        d->resize(1160, 790);
        find<QSlider>(d, "robotSeek")->setValue(88);
        snap(d, "reopen");
        d->close();
        std::cout << "Robot desktop workflow passed" << std::endl;
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
