// 线驱动按“驱动组”编辑：先设一组起止 ΔL 与起止步，再拾取（点选或框选）多个单元进这一组。
// 第一部分只测对话框：旧任务按参数归组、往返不丢、单元在组间移动、移除单元、新建/删除驱动组。
// 第二部分在主窗口里走一遍：新建线驱动任务 → 拾取 → 视口框选三根索 → 新建第二组 → 点选两根
// （其中一根从第一组移过来）→ 确定，检查任务里的驱动。构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/DrivenLineGroupTests.cpp
//          --work-dir build/driven-line-group-tests [--shots <dir>]
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "dialogs/CableFrictionHistoryDialog.h"
#include "io/ProjectFileService.h"
#include <QFile>
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDir>
#include <QEventLoop>
#include <QFileInfo>
#include <QFont>
#include <QLineEdit>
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
ACCESS(DriveOverlays, QVector<SceneViewportWidget::DrivePreview> SceneViewportWidget::*, SceneViewportWidget::drivePreviews_)
ACCESS(WindowTaskTree, QTreeWidget* MainWindow::*, MainWindow::taskTree_)
ACCESS(WindowAnalysisState, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
ACCESS(TabChanged, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(RefreshTaskTree, void (MainWindow::*)(), MainWindow::refreshTaskTreeView)
ACCESS(EditTask, void (MainWindow::*)(), MainWindow::handleEditAnalysisTask)
ACCESS(DialogCurrentGroup, int DrivenSimulationTaskDialog::*, DrivenSimulationTaskDialog::currentLineGroup_)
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

void shot(QWidget& widget, const QString& name) {
    if (!shotDir.isEmpty()) {
        widget.grab().save(QDir(shotDir).filePath(name + QStringLiteral(".png")));
    }
}

QTableWidget* groupTable(DrivenSimulationTaskDialog& dialog) {
    return dialog.findChild<QTableWidget*>(QStringLiteral("drivenElementTable"));
}

QListWidget* memberList(DrivenSimulationTaskDialog& dialog) {
    return dialog.findChild<QListWidget*>(QStringLiteral("drivenMemberList"));
}

QString memberLabels(DrivenSimulationTaskDialog& dialog) {
    QStringList labels;
    QListWidget* list = memberList(dialog);
    for (int row = 0; list != nullptr && row < list->count(); ++row) {
        labels.push_back(list->item(row)->text());
    }
    return labels.join(QLatin1Char(' '));
}

QPushButton* button(DrivenSimulationTaskDialog& dialog, const char* name) {
    return dialog.findChild<QPushButton*>(QString::fromLatin1(name));
}

QString countText(DrivenSimulationTaskDialog& dialog, int row) {
    QTableWidget* table = groupTable(dialog);
    QTableWidgetItem* item = table != nullptr ? table->item(row, 1) : nullptr;
    return item != nullptr ? item->text() : QString();
}

QLineEdit* deltaEdit(DrivenSimulationTaskDialog& dialog, int row, int column) {
    return qobject_cast<QLineEdit*>(groupTable(dialog)->cellWidget(row, column));
}

QSpinBox* stepSpin(DrivenSimulationTaskDialog& dialog, int row, int column) {
    return qobject_cast<QSpinBox*>(groupTable(dialog)->cellWidget(row, column));
}

const gt::analysis::DrivenElementDriveRange* rangeFor(const gt::analysis::AnalysisTask& task, int elementId) {
    for (const auto& range : task.drivenOptions.drivenElementRanges) {
        if (range.elementId == elementId) {
            return &range;
        }
    }
    return nullptr;
}

bool rangeIs(const gt::analysis::AnalysisTask& task,
             int elementId,
             double startDelta,
             double endDelta,
             int startStep,
             int endStep) {
    const gt::analysis::DrivenElementDriveRange* range = rangeFor(task, elementId);
    return range != nullptr && std::abs(range->startDelta - startDelta) < 1.0e-12
           && std::abs(range->endDelta - endDelta) < 1.0e-12 && range->startStep == startStep
           && range->endStep == endStep;
}

DrivenSimulationTaskDialog::ElementOption elementOption(int id, double length) {
    DrivenSimulationTaskDialog::ElementOption option;
    option.id = id;
    option.label = QStringLiteral("Element %1").arg(id);
    option.shortLabel = QStringLiteral("E%1").arg(id);
    option.defaultLength = length;
    return option;
}

void selectMember(DrivenSimulationTaskDialog& dialog, int elementId) {
    QListWidget* list = memberList(dialog);
    list->clearSelection();
    for (int row = 0; row < list->count(); ++row) {
        if (list->item(row)->data(Qt::UserRole).toInt() == elementId) {
            list->item(row)->setSelected(true);
        }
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

void runDialogOnly() {
    std::cout << "dialog only\n";
    QVector<DrivenSimulationTaskDialog::ElementOption> options;
    for (int id = 1; id <= 5; ++id) {
        options.push_back(elementOption(id, 1.0 + id));
    }

    // 旧任务：E1、E2 同一组参数，E3 另一组。
    gt::analysis::AnalysisTask task = gt::analysis::makeDrivenSimulationTask(1, QStringLiteral("line-groups"));
    task.drivenOptions.driverMode = QStringLiteral("line");
    task.drivenOptions.stepCount = 10;
    gt::analysis::DrivenElementDriveRange shorten;
    shorten.startDelta = 0.0;
    shorten.endDelta = -0.1;
    shorten.startStep = 1;
    shorten.endStep = 10;
    gt::analysis::DrivenElementDriveRange lengthen;
    lengthen.startDelta = 0.0;
    lengthen.endDelta = 0.05;
    lengthen.startStep = 5;
    lengthen.endStep = 10;
    shorten.elementId = 1;
    task.drivenOptions.drivenElementRanges.push_back(shorten);
    shorten.elementId = 2;
    task.drivenOptions.drivenElementRanges.push_back(shorten);
    lengthen.elementId = 3;
    task.drivenOptions.drivenElementRanges.push_back(lengthen);

    QVector<DrivenSimulationTaskDialog::PreviewTarget> preview;
    DrivenSimulationTaskDialog dialog;
    dialog.setElementOptions(options);
    dialog.setTask(task);
    QTableWidget* groups = groupTable(dialog);
    QListWidget* members = memberList(dialog);
    check(groups != nullptr && members != nullptr, "dialog has the group and member tables");
    check(groups->rowCount() == 2, "ranges with equal ΔL/steps open as one group: 2 groups");
    check(countText(dialog, 0) == QStringLiteral("2") && countText(dialog, 1) == QStringLiteral("1"),
          "group D1 holds 2 elements, D2 holds 1");
    check(memberLabels(dialog) == QStringLiteral("E1 E2"), "D1's element numbers are listed: E1 E2");

    gt::analysis::AnalysisTask back = dialog.resultTask();
    check(back.drivenOptions.drivenElementRanges.size() == 3
              && rangeIs(back, 1, 0.0, -0.1, 1, 10) && rangeIs(back, 2, 0.0, -0.1, 1, 10)
              && rangeIs(back, 3, 0.0, 0.05, 5, 10),
          "round trip keeps every element's ΔL and step range");
    check(back.drivenOptions.stepCount == 10, "step count is the largest end step");

    QObject::connect(&dialog, &DrivenSimulationTaskDialog::drivenElementSelectionPreviewRequested,
                     &dialog, [&](const auto& targets) { preview = targets; });
    groups->selectRow(1);
    check(preview.size() == 1 && preview.front().label == QStringLiteral("D2 · E3")
          && std::abs(preview.front().driveDelta - 0.05) < 1.e-12,
          "the preview identifies the current group and its driven member");
    check(dialog.*member(DialogCurrentGroup{}) == 1 && memberLabels(dialog) == QStringLiteral("E3"),
          "selecting D2 makes it current and lists its element");

    QVector<DrivenSimulationTaskDialog::ElementOption> picked{options[3], options[0]};
    check(dialog.addElementsToCurrentGroup(picked) == 2, "picking E4 and E1 adds two members to D2");
    check(countText(dialog, 0) == QStringLiteral("1") && countText(dialog, 1) == QStringLiteral("3"),
          "E1 moved out of D1: counts 1 and 3");
    check(dialog.addElementsToCurrentGroup({options[0]}) == 0, "picking E1 again adds nothing");
    back = dialog.resultTask();
    check(back.drivenOptions.drivenElementRanges.size() == 4 && rangeIs(back, 1, 0.0, 0.05, 5, 10)
              && rangeIs(back, 4, 0.0, 0.05, 5, 10) && rangeIs(back, 2, 0.0, -0.1, 1, 10),
          "moved and new members take D2's drive, E2 keeps D1's");

    // 改 D2 的参数：表格里正在编辑的值就是组内所有单元的驱动。
    deltaEdit(dialog, 1, 3)->setText(QStringLiteral("0.08"));
    stepSpin(dialog, 1, 4)->setValue(3);
    back = dialog.resultTask();
    check(rangeIs(back, 1, 0.0, 0.08, 3, 10) && rangeIs(back, 3, 0.0, 0.08, 3, 10)
              && rangeIs(back, 4, 0.0, 0.08, 3, 10),
          "editing D2's end ΔL and start step changes all three members");

    check(preview.size() == 3 && std::all_of(preview.begin(), preview.end(), [](const auto& target) {
              return target.label.startsWith('E') && std::abs(target.driveDelta - 0.08) < 1.e-12;
          }), "group preview updates when the end value changes");
    selectMember(dialog, 4);
    deltaEdit(dialog, 1, 2)->setText(QStringLiteral("0.1"));
    check(preview.size() == 1 && preview.front().elementId == 4
          && std::abs(preview.front().driveDelta + 0.02) < 1.e-12,
          "individual arrow follows end minus start, including negative motion");
    deltaEdit(dialog, 1, 2)->setText(QStringLiteral("0.08"));
    check(preview.size() == 1 && preview.front().driveDelta == 0.0, "equal targets have no direction");
    deltaEdit(dialog, 1, 2)->setText(QStringLiteral("0"));
    button(dialog, "drivenMemberRemoveButton")->click();
    check(countText(dialog, 1) == QStringLiteral("2") && rangeFor(dialog.resultTask(), 4) == nullptr,
          "removing E4 from D2 drops its drive");

    button(dialog, "drivenAddGroupButton")->click();
    check(groups->rowCount() == 3 && dialog.*member(DialogCurrentGroup{}) == 2 && members->count() == 0,
          "新建 adds an empty D3 and makes it current");
    check(stepSpin(dialog, 2, 4)->value() == 3 && stepSpin(dialog, 2, 5)->value() == 10
              && deltaEdit(dialog, 2, 3)->text() == QStringLiteral("0"),
          "D3 copies D2's step range with zero ΔL");
    check(deltaEdit(dialog, 1, 3)->text() == QStringLiteral("0.08"), "D2's edited ΔL survives the rebuild");
    deltaEdit(dialog, 2, 3)->setText(QStringLiteral("-0.3"));
    dialog.addElementsToCurrentGroup({options[4]});
    check(rangeIs(dialog.resultTask(), 5, 0.0, -0.3, 3, 10), "E5 picked into D3 gets D3's drive");

    groups->clearSelection();
    groups->selectRow(0);
    button(dialog, "drivenRemoveButton")->click();
    back = dialog.resultTask();
    check(groups->rowCount() == 2 && rangeFor(back, 2) == nullptr && rangeIs(back, 1, 0.0, 0.08, 3, 10)
              && rangeIs(back, 5, 0.0, -0.3, 3, 10),
          "删除 D1 drops E2; the other groups keep their drives");

    // 驱动类型来回切换，驱动组不丢。
    QComboBox* modeCombo = nullptr;
    for (QComboBox* combo : dialog.findChildren<QComboBox*>()) {
        if (combo->findData(QStringLiteral("support")) >= 0) {
            modeCombo = combo;
        }
    }
    check(modeCombo != nullptr, "driver mode combo exists");
    modeCombo->setCurrentIndex(modeCombo->findData(QStringLiteral("support")));
    modeCombo->setCurrentIndex(modeCombo->findData(QStringLiteral("line")));
    back = dialog.resultTask();
    check(groups->rowCount() == 2 && rangeIs(back, 1, 0.0, 0.08, 3, 10) && rangeIs(back, 5, 0.0, -0.3, 3, 10),
          "switching to support and back keeps the groups and their edited values");

    groups->selectAll();
    button(dialog, "drivenRemoveButton")->click();
    check(groups->rowCount() == 1 && countText(dialog, 0) == QStringLiteral("0")
              && dialog.resultTask().drivenOptions.drivenElementRanges.empty(),
          "deleting every group leaves one empty group and no drives");

    // 编辑哪一组的输入框，哪一组就是当前组（输入框吃掉点击，表格选择不会自己变）。
    button(dialog, "drivenAddGroupButton")->click();
    groups->selectRow(0);
    dialog.show();
    dialog.activateWindow();
    drainEvents(150);
    if (dialog.isActiveWindow()) {
        deltaEdit(dialog, 1, 2)->setFocus(Qt::MouseFocusReason);
        drainEvents(60);
        check(dialog.*member(DialogCurrentGroup{}) == 1, "focusing D2's ΔL field makes D2 current");
    } else {
        std::cout << "    (dialog window not active; focus check skipped)\n";
    }
    dialog.hide();

    gt::analysis::AnalysisTask fresh = gt::analysis::makeDrivenSimulationTask(2, QStringLiteral("fresh"));
    DrivenSimulationTaskDialog freshDialog;
    freshDialog.setElementOptions(options);
    freshDialog.setTask(fresh);
    check(groupTable(freshDialog)->rowCount() == 1 && countText(freshDialog, 0) == QStringLiteral("0"),
          "a new line task starts with one empty group");
    check(stepSpin(freshDialog, 0, 4)->value() == 1 && stepSpin(freshDialog, 0, 5)->value() == 5,
          "the empty group spans steps 1..stepCount");

    // Whole-cable selection feeds the inlet span. An explicit span 1 would double-drive it.
    gt::analysis::AnalysisTask frictionTask = gt::analysis::makeDrivenSimulationTask(3, QStringLiteral("friction"));
    frictionTask.drivenOptions.driverMode = QStringLiteral("line");
    frictionTask.drivenOptions.frictionMode = QStringLiteral("enabled");
    frictionTask.drivenOptions.globalFrictionMu = 0.2;
    frictionTask.drivenOptions.stepCount = 5;
    gt::analysis::DrivenElementDriveRange whole;
    whole.elementId = 1;
    whole.endDelta = -0.1;
    whole.endStep = 5;
    frictionTask.drivenOptions.drivenElementRanges = {whole};
    whole.elementId = 2;
    frictionTask.drivenOptions.drivenElementRanges.push_back(whole);
    DrivenSimulationTaskDialog::ElementOption segmentOption = elementOption(1, 0.5);
    segmentOption.segmentIndex = 2;
    segmentOption.shortLabel = QStringLiteral("E1-S2");
    QVector<DrivenSimulationTaskDialog::ElementOption> frictionOptions = options;
    frictionOptions.push_back(segmentOption);
    DrivenSimulationTaskDialog frictionDialog;
    frictionDialog.setElementOptions(frictionOptions);
    frictionDialog.setFrictionSegmentCableIds({1});
    frictionDialog.setTask(frictionTask);
    check(frictionDialog.frictionEnabled(), "a friction task opens with friction on");
    check(frictionDialog.lineDriveSelectionError().isEmpty(), "whole continuous cable feeds span 1");
    auto* frictionCheck = frictionDialog.findChild<QCheckBox*>("drivenCableSlip");
    check(frictionCheck != nullptr, "friction check box exists");
    frictionCheck->setChecked(false);
    check(frictionDialog.lineDriveSelectionError().isEmpty(), "without friction the whole cable is accepted");
    frictionCheck->setChecked(true);
    selectMember(frictionDialog, 1);
    button(frictionDialog, "drivenMemberRemoveButton")->click();
    QObject::connect(&frictionDialog, &DrivenSimulationTaskDialog::drivenElementSelectionPreviewRequested,
                     &frictionDialog, [&](const auto& targets) { preview = targets; });
    frictionDialog.addElementsToCurrentGroup({segmentOption});
    selectMember(frictionDialog, 1);
    check(preview.size() == 1 && preview.front().segmentIndex == 2
          && preview.front().label.endsWith(QStringLiteral("E1-S2")), "segment preview keeps its segment number");
    check(frictionDialog.lineDriveSelectionError().isEmpty(), "re-picked as segment E1-S2 it is accepted");
    const auto selectedSegment = frictionDialog.resultTask();
    const gt::analysis::DrivenElementDriveRange* segmentRange = rangeFor(selectedSegment, 1);
    check(segmentRange != nullptr && segmentRange->segmentIndex == 2
              && frictionDialog.resultTask().drivenOptions.frictionMode == QStringLiteral("enabled"),
          "the saved drive targets E1 segment 2 with friction on");
    frictionTask.drivenOptions.dynamicDrive = {{"enabled",true},{"duration",1.0},{"timeStep",.001}};
    frictionTask.drivenOptions.globalFrictionMu = 0.;
    frictionDialog.setTask(frictionTask);
    const auto timed = frictionDialog.resultTask();
    check(timed.drivenOptions.dynamicDrive.value("enabled").toBool()
              && timed.drivenOptions.frictionMode == "enabled"
              && timed.drivenOptions.globalFrictionMu == 0.,
          "inertia and zero coefficient are preserved with the inlet drive");
    auto inlet = frictionTask.drivenOptions.drivenElementRanges.front();
    inlet.segmentIndex = 1;
    frictionTask.drivenOptions.drivenElementRanges.push_back(inlet);
    frictionDialog.setTask(frictionTask);
    check(frictionDialog.lineDriveSelectionError().contains("E1"),
          "simultaneous inlet and span 1 schedules are rejected");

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

void runMainWindow(MainWindow& window, const QString& projectPath) {
    std::cout << "main window\n";
    QString error;
    check(window.loadProjectFromPath(projectPath, &error), ("hinged tetrahedron opens " + error).toStdString());
    (window.*member(TabChanged{}))(2);  // AnalysisTab
    drainEvents(200);

    SceneViewportWidget& view = *(window.*member(WindowViewport{}));
    QTreeWidget& tree = *(window.*member(WindowTaskTree{}));
    auto& state = window.*member(WindowAnalysisState{});

    gt::analysis::AnalysisTask driven =
        gt::analysis::makeDrivenSimulationTask(gt::analysis::nextTaskId(state), QStringLiteral("线驱动"));
    state.tasks.push_back(driven);
    const int taskId = driven.id;
    (window.*member(RefreshTaskTree{}))();
    QTreeWidgetItem* item = taskItem(tree, taskId);
    check(item != nullptr, "task tree lists the new line-driven task");
    tree.setCurrentItem(item);
    drainEvents(100);

    bool dialogSeen = false;
    bool openedEmpty = false;
    bool pickStarted = false;
    bool boxAdded = false;
    bool boxPreview = false;
    bool clearedPreview = false;
    bool secondGroup = false;
    bool clickAdded = false;
    int stage = 0;
    QTimer poll;
    poll.setInterval(50);
    QObject::connect(&poll, &QTimer::timeout, [&]() {
        DrivenSimulationTaskDialog* dialog = openDrivenDialog();
        if (dialog == nullptr) {
            return;
        }
        dialogSeen = true;
        ++stage;
        if (stage == 3) {
            openedEmpty = groupTable(*dialog)->rowCount() == 1 && memberList(*dialog)->count() == 0;
            // 先设驱动：D1 缩短 0.2，第 1..8 步。
            deltaEdit(*dialog, 0, 3)->setText(QStringLiteral("-0.2"));
            stepSpin(*dialog, 0, 5)->setValue(8);
            button(*dialog, "drivenMemberPickButton")->click();
            pickStarted = view.pickMode() == SceneViewportWidget::PickMode::Element;
            emit view.boxSelectionRequested({}, {1, 2, 3}, {}, {}, {}, {}, Qt::NoModifier, false);
        } else if (stage == 5) {
            boxAdded = memberLabels(*dialog) == QStringLiteral("E1 E2 E3") && countText(*dialog, 0) == QStringLiteral("3");
            const auto& drives = view.*member(DriveOverlays{});
            boxPreview = drives.size() == 3 && std::all_of(drives.begin(), drives.end(), [](const auto& drive) {
                return drive.kind == SceneViewportWidget::DrivePreview::Kind::Length && drive.subnodeIds.size() >= 2
                       && std::abs(drive.delta + 0.2) < 1.e-10;
            });
            shot(*dialog, QStringLiteral("driven_groups_box"));
            button(*dialog, "drivenAddGroupButton")->click();
            clearedPreview = (view.*member(DriveOverlays{})).isEmpty();
            secondGroup = groupTable(*dialog)->rowCount() == 2 && memberList(*dialog)->count() == 0;
            deltaEdit(*dialog, 1, 3)->setText(QStringLiteral("0.1"));
            stepSpin(*dialog, 1, 4)->setValue(3);
            emit view.elementSegmentPicked(4, 0);
            emit view.elementSegmentPicked(1, 0);
        } else if (stage == 7) {
            clickAdded = memberLabels(*dialog) == QStringLiteral("E4 E1") && countText(*dialog, 0) == QStringLiteral("2")
                         && countText(*dialog, 1) == QStringLiteral("2");
            shot(*dialog, QStringLiteral("driven_groups_d2"));
            shot(window, QStringLiteral("driven_groups_window"));
            dialog->accept();
        }
    });
    poll.start();
    (window.*member(EditTask{}))();
    poll.stop();
    drainEvents(150);

    check(dialogSeen, "editing opens the driven-simulation dialog");
    check(openedEmpty, "the new task opens with one empty group (no element added by default)");
    check(pickStarted, "拾取 under the member table starts element picking");
    check(boxAdded, "a box over three cables adds all three to D1");
    check(boxPreview, "the viewport marks all three cables with the group's negative drive");
    check(clearedPreview, "the empty group clears the previous group's drive markers");
    check((view.*member(DriveOverlays{})).isEmpty(), "accepting the edit clears drive markers");
    check(secondGroup, "新建 makes an empty current D2");
    check(clickAdded, "clicks add E4 and move E1 into D2");

    const gt::analysis::AnalysisTask* saved = nullptr;
    for (const auto& task : state.tasks) {
        if (task.id == taskId) {
            saved = &task;
        }
    }
    check(saved != nullptr && saved->drivenOptions.driverMode == QStringLiteral("line"),
          "the accepted task stays a line drive");
    check(saved->drivenOptions.drivenElementRanges.size() == 4, "four elements are driven");
    check(rangeIs(*saved, 2, 0.0, -0.2, 1, 8) && rangeIs(*saved, 3, 0.0, -0.2, 1, 8),
          "E2 and E3 carry D1's drive (ΔL 0 → -0.2, steps 1..8)");
    check(rangeIs(*saved, 4, 0.0, 0.1, 3, 8) && rangeIs(*saved, 1, 0.0, 0.1, 3, 8),
          "E4 and the moved E1 carry D2's drive (ΔL 0 → 0.1, steps 3..8)");
    check(saved->drivenOptions.stepCount == 8, "task step count is 8");

    bool initialPreview = false;
    QTimer reopen;
    reopen.setInterval(50);
    QObject::connect(&reopen, &QTimer::timeout, [&]() {
        if (auto* dialog = openDrivenDialog()) {
            const auto& drives = view.*member(DriveOverlays{});
            initialPreview = drives.size() == 2 && drives.front().label.startsWith('E');
            dialog->reject();
        }
    });
    reopen.start();
    (window.*member(EditTask{}))();
    reopen.stop();
    check(initialPreview, "reopening shows the initial group without requiring another click");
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
        runDialogOnly();
        runSlipHistory();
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
