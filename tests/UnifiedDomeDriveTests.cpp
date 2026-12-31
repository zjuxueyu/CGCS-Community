// Set CGCS_DOME_PROJECT to 带地面索穹顶.cgcs. An optional first argument is the screenshot directory.
// python tests/run_solid_modeling_integration_tests.py --source tests/UnifiedDomeDriveTests.cpp
#include "MainWindow.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFontDatabase>
#include <QMessageBox>
#include <QPalette>
#include <QPixmap>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QStandardPaths>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

namespace {
using namespace gt::analysis;

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(Tree, QTreeWidget* MainWindow::*, MainWindow::taskTree_)
ACCESS(State, AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
ACCESS(Refresh, void (MainWindow::*)(), MainWindow::refreshTaskTreeView)
ACCESS(Edit, void (MainWindow::*)(), MainWindow::handleEditAnalysisTask)
ACCESS(Save, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
#undef ACCESS

void check(bool ok, const QString& message) {
    if (ok) return;
    std::cerr << "Dome drive test failed: " << qPrintable(message) << std::endl;
    std::_Exit(1);
}

const AnalysisTask& driving(const AnalysisTaskState& state) {
    const auto it = std::find_if(state.tasks.cbegin(), state.tasks.cend(),
                                 [](const auto& t) { return t.id == 3; });
    check(it != state.tasks.cend() && it->name == "Driving 3" && it->typeKey == "drivensimulation",
          "Driving 3 was removed or changed task type");
    return *it;
}

void checkResults(const AnalysisTask& t) {
    check(t.hasResult && t.drivenResult.completedStepCount == 60 && t.drivenResult.steps.size() == 60,
          "missing original 60-step result");
}

void checkOptions(const AnalysisTask& t, const DrivenSimulationOptions& original) {
    const auto& o = t.drivenOptions;
    check(o.stepCount == 60 && o.considerGroundContact && !o.considerSelfWeight
              && o.activeLoadGroupIds == std::vector<int>{1}
              && o.baseTaskSourceKey == original.baseTaskSourceKey && o.baseTaskId == original.baseTaskId
              && o.driverMode == original.driverMode && o.frictionMode == original.frictionMode
              && o.solverAlgorithm == original.solverAlgorithm && o.useCasadi == original.useCasadi,
          "step count, ground, weight, load group, baseline or solver changed");
    check(o.drivenElementRanges.size() == 36 && original.drivenElementRanges.size() == 36,
          "expected three groups of twelve cables");
    for (const auto& expected : original.drivenElementRanges) {
        const auto it = std::find_if(o.drivenElementRanges.begin(), o.drivenElementRanges.end(),
                                     [&](const auto& r) { return r.elementId == expected.elementId; });
        check(it != o.drivenElementRanges.end() && it->segmentIndex == expected.segmentIndex
                  && it->startStep == expected.startStep && it->endStep == expected.endStep
                  && std::abs(it->startDelta - expected.startDelta) < 1.e-10
                  && std::abs(it->endDelta - expected.endDelta) < 1.e-10,
              QString("lost or changed cable #%1").arg(expected.elementId));
    }
}

std::vector<int> visibleRows(const QTableWidget& axes) {
    std::vector<int> rows;
    for (int i = 0; i < axes.rowCount(); ++i)
        if (!axes.isRowHidden(i)) rows.push_back(i);
    return rows;
}

template<class Open, class Inspect>
void visitEditor(Open open, Inspect inspect) {
    QTimer poll;
    bool visited = false;
    QObject::connect(&poll, &QTimer::timeout, [&] {
        auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!dialog) return;
        if (auto* warning = qobject_cast<QMessageBox*>(dialog)) check(false, warning->text());
        check(!visited && dialog->objectName() == "jointDriveDialog",
              "unexpected modal window " + dialog->windowTitle());
        poll.stop();
        visited = true;
        check(!dialog->findChild<QWidget*>("driveStepped"), "obsolete stepped drive button");
        auto* dynamics = dialog->findChild<QCheckBox*>("driveDynamics");
        auto* steps = dialog->findChild<QSpinBox*>("driveStepCount");
        auto* ms = dialog->findChild<QDoubleSpinBox*>("driveStepMs");
        auto* axes = dialog->findChild<QTableWidget*>("jointAxes");
        check(dynamics && steps && ms && axes, "missing unified drive controls");
        inspect(*dialog, *dynamics, *steps, *ms, *axes);
    });
    poll.start(100);
    open();
    check(visited, "drive editor did not open");
}

void editDome(MainWindow& window, bool commit, const QString& shots = {}) {
    using namespace gt::mainwindow_tasks;
    (window.*member(Refresh{}))();
    auto* tree = window.*member(Tree{});
    QTreeWidgetItem* item = nullptr;
    for (QTreeWidgetItemIterator it(tree); *it; ++it)
        if ((*it)->data(0, kTaskItemKindRole).toString() == "analysis_task"
            && (*it)->data(0, kTaskIdRole).toInt() == 3) item = *it;
    check(item, "missing Driving 3 in analysis tree");
    tree->setCurrentItem(item);
    QApplication::processEvents();
    visitEditor([&] { (window.*member(Edit{}))(); },
                [&](QDialog& dialog, QCheckBox& dynamics, QSpinBox& steps, QDoubleSpinBox& ms, QTableWidget& axes) {
        auto* ground = dialog.findChild<QCheckBox*>("driveGround");
        check(!dynamics.isChecked() && steps.isVisible() && steps.value() == 60 && !ms.isVisible()
                  && ground && ground->isChecked(), "old project opened with wrong method, steps or ground");
        auto* points = dialog.findChild<QTableWidget*>("jointPoints");
        const auto rows = visibleRows(axes);
        check(points && rows.size() == 3, "expected exactly three active cable groups");
        for (int group = 0; group < 3; ++group) {
            const auto row = rows[group];
            const auto* axis = axes.item(row, 0);
            check(axis && axis->data(Qt::UserRole + 1).toString() == "cable", "expected a cable group");
            axes.setCurrentCell(row, 0);
            QApplication::processEvents();
            check(points->rowCount() == 2 && points->item(0, 0) && points->item(1, 0)
                      && points->item(0, 0)->text().toDouble() == 20 * group + 1
                      && points->item(1, 0)->text().toDouble() == 20 * group + 20,
                  QString("wrong start/end step for cable group %1").arg(group + 1));
            if (group == 0 && !shots.isEmpty()) {
                check(QDir().mkpath(shots)
                          && dialog.grab().save(QDir(shots).filePath("dome-edit.png")),
                      "cannot save dome editor screenshot");
            }
        }
        if (commit) {
            auto* save = dialog.findChild<QPushButton*>("driveAccept");
            check(save && save->isEnabled(), "cannot commit original cable schedules");
            save->click();
        } else {
            steps.setValue(75);
            ground->click();
            dialog.reject();
        }
    });
}

void newDrive(MainWindow& window) {
    auto* create = window.findChild<QToolButton*>("analysisDrive");
    check(create && create->isEnabled() && !create->menu() && !window.findChild<QToolButton*>("analysisJointDrive"),
          "missing single drive toolbar button");
    visitEditor([&] { create->click(); },
                [](QDialog& dialog, QCheckBox& dynamics, QSpinBox& steps, QDoubleSpinBox& ms, QTableWidget& axes) {
        check(visibleRows(axes).empty(), "new task inherited the dome curves");
        if (dynamics.isChecked()) dynamics.click();
        check(!dynamics.isChecked() && steps.isVisible() && !ms.isVisible(), "static method controls");
        steps.setValue(73);
        dynamics.click();
        check(dynamics.isChecked() && !steps.isVisible() && ms.isVisible(), "dynamic method controls");
        dynamics.click();
        check(!dynamics.isChecked() && steps.isVisible() && steps.value() == 73 && !ms.isVisible(),
              "step count was lost across method changes");
        dialog.reject();
    });
}

void run(MainWindow& window, const QTemporaryDir& dir, const QString& shots) {
    const auto copy = dir.filePath("dome-copy.cgcs");
    check(QFile::copy(qEnvironmentVariable("CGCS_DOME_PROJECT"), copy), "cannot copy CGCS_DOME_PROJECT");
    QString error;
    if (!window.loadProjectFromPath(copy, &error)) check(false, error);
    window.resize(1280, 800);
    window.show();
    QPushButton* analysis = nullptr;
    for (auto* button : window.findChildren<QPushButton*>("workspaceTabButton"))
        if (button->group() && button->group()->id(button) == 2) analysis = button;
    check(analysis && analysis->isEnabled(), "missing Analysis tab");
    analysis->click();
    QApplication::processEvents();
    check(analysis->isChecked(), "Analysis tab did not activate");
    const auto& state = window.*member(State{});
    const auto original = driving(state).drivenOptions;
    const auto count = state.tasks.size();
    checkResults(driving(state));
    checkOptions(driving(state), original);

    editDome(window, false, shots);
    checkResults(driving(state));
    checkOptions(driving(state), original);
    newDrive(window);
    check(state.tasks.size() == count, "cancel added a new task");
    checkResults(driving(state));
    checkOptions(driving(state), original);

    editDome(window, true);
    check(!driving(state).hasResult && driving(state).runtimeStatus == "pending", "edit retained a stale result");
    checkOptions(driving(state), original);
    const auto saved = dir.filePath("dome-roundtrip.cgcs");
    check((window.*member(Save{}))(saved), "cannot save edited project");
    if (!window.loadProjectFromPath(saved, &error)) check(false, error);
    check(state.tasks.size() == count && !driving(state).hasResult, "unexpected tasks or results after reload");
    checkOptions(driving(state), original);
}
} // namespace

int main(int argc, char** argv) {
    if (qEnvironmentVariableIsEmpty("CGCS_DOME_PROJECT")) {
        std::cout << "Skipped unified dome drive test (set CGCS_DOME_PROJECT)" << std::endl;
        return 0;
    }
    QStandardPaths::setTestModeEnabled(true);
    QApplication app(argc, argv);
    QTemporaryDir dir;
    check(dir.isValid(), "temporary project folder");
    QCoreApplication::setOrganizationName("CGCS-DriveUITest");
    QCoreApplication::setApplicationName("UnifiedDomeDriveTest");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, dir.path());
    gt::ui::UiScale::instance().initialize();
    app.setStyle("Fusion");
    auto p = app.palette();
    p.setColor(QPalette::Window, QColor("#1e242b"));
    p.setColor(QPalette::WindowText, QColor("#d5dde5"));
    p.setColor(QPalette::Text, QColor("#d5dde5"));
    p.setColor(QPalette::Base, QColor("#1c2127"));
    p.setColor(QPalette::AlternateBase, QColor("#20262d"));
    p.setColor(QPalette::Button, QColor("#262d35"));
    p.setColor(QPalette::ButtonText, QColor("#d5dde5"));
    app.setPalette(p);
    app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());
    const auto families = QFontDatabase::applicationFontFamilies(
        QFontDatabase::addApplicationFont("C:/Windows/Fonts/msyh.ttc"));
    if (!families.isEmpty()) app.setFont(QFont(families.front(), 10));
    QTimer::singleShot(75000, [] { check(false, "test timed out"); });
    MainWindow window;
    run(window, dir, app.arguments().value(1));
    std::cout << "Dome drive UI passed: 3 cable groups, 36 members, 60 steps, cancel and save/reload" << std::endl;
    dir.remove();
    std::_Exit(0);
}
