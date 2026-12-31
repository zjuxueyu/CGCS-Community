#include "dialogs/DynamicAnalysisTaskDialog.h"
#include "dialogs/DynamicResponseCurveDialog.h"
#include "dialogs/JointDriveDialog.h"
#include "io/ProjectFileService.h"
#include "ui/UiLanguage.h"
#include "templates/MotorQuadruped.h"
#include <QMessageBox>
#include <QSpinBox>
#include <QSlider>
#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QEventLoop>
#include <QFile>
#include <QFileDialog>
#include <QFontDatabase>
#include <QHash>
#include <QLabel>
#include <QListWidget>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QPointer>
#include <QPushButton>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QTranslator>
#include <cmath>
#include <iostream>
#include <stdexcept>

// Link as a standalone main with the CGCS application objects apart from main.cpp.
// Defaults to offscreen to isolate clipboard tests. An optional directory receives UI screenshots.
namespace {
using namespace gt::model;
using namespace gt::analysis;
void check(bool ok, const char* message) {
    if (!ok)
        throw std::runtime_error(message);
}

template <typename T> T* widget(QWidget& page, const char* name) {
    auto* w = page.findChild<T*>(name);
    check(w != nullptr, name);
    return w;
}

// Run interaction code inside the modal event loop. Propagate failures outside
// Qt callbacks. Cancel a modal validation warning instead of hanging a test.
template <typename Open, typename Fn>
void interactModal(Open open, Fn action) {
    std::exception_ptr error;
    bool visited = false;
    QTimer driver;
    driver.setSingleShot(true);
    QObject::connect(&driver, &QTimer::timeout, [&] {
        auto* page = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!page)
            return;
        visited = true;
        try {
            action(*page);
            auto* buttons = page->findChild<QDialogButtonBox*>();
            check(buttons && buttons->button(QDialogButtonBox::Ok), "no confirmation button");
            QTimer guard;
            guard.setSingleShot(true);
            QObject::connect(&guard, &QTimer::timeout, [page] {
                if (auto* warning = qobject_cast<QDialog*>(QApplication::activeModalWidget());
                    warning && warning != page)
                    warning->reject();
            });
            guard.start(250);
            buttons->button(QDialogButtonBox::Ok)->click();
            check(page->result() == QDialog::Accepted, "editor rejected valid settings");
        } catch (...) {
            error = std::current_exception();
            page->reject();
        }
    });
    driver.start(0);
    open();
    if (error)
        std::rethrow_exception(error);
    check(visited, "modal editor did not open");
}

template <typename Fn>
void interact(QPushButton* trigger, Fn action) {
    interactModal([&] { trigger->click(); }, action);
}

GuiModel modelWithHinge(int& id) {
    std::vector<GeneralizedNode> bodies(2);
    int index = 0;
    for (int i = 0; i != 2; ++i) {
        auto& body = bodies[i];
        body.id = i + 1;
        body.name = i ? "Arm" : "Base";
        body.kind = "Rigid body";
        body.mass = 2.f;
        for (auto p : std::vector<gt::math::Vector3>{{0.,0.,0.}, {0.,0.,.1}, {i ? .4 : -.2,0.,0.}}) {
            Subnode node;
            node.id = ++index;
            node.name = QString::number(index);
            node.preciseLocalCoord = p;
            node.localCoord = QVector3D(float(p.x()), float(p.y()), float(p.z()));
            body.subnodes.push_back(node);
        }
    }
    GuiModel model;
    model.replaceData(bodies, {}, {}, {}, {}, {}, {});
    id = model.addRevoluteConstraint("Pitch", {1,2,4,5});
    JointMotor m;
    m.points = {{0.,0.,0.,0.},{.25,.2,0.,0.},{.5,0.,0.,0.}};
    m.limitsEnabled = true;
    m.lowerLimit = -.65;
    m.upperLimit = .65;
    check(model.setConstraintMotors(id, {m}), "install motor");
    m.upperLimit = std::acos(-1.);
    check(!model.setConstraintMotors(id, {m}), "accepted angular limit on branch cut");
    m.axis = "translation";
    check(validateJointMotors("Prismatic", {m}), "linear limits treated as radians");
    return model;
}

// Exercise the real widgets inside the quadruped editor. Plot indices refer to
// the original joint rows, even when an earlier axis disappears from the plot.
void checkJointWorkspace(QDialog& page) {
    auto* axes = widget<QTableWidget>(page, "jointAxes");
    auto* points = widget<QTableWidget>(page, "jointPoints");
    auto* preview = widget<QWidget>(page, "jointPreview");
    auto* plot = widget<QWidget>(page, "jointPlot");
    auto* time = widget<QSlider>(page, "jointTime");
    auto* play = widget<QPushButton>(page, "jointPlay");
    auto bounds = [&](QWidget* w) { return QRect(w->mapTo(&page, QPoint()), w->size()); };
    const auto list = bounds(axes), table = bounds(points), view = bounds(preview);
    check(axes->rowCount() >= 8 && list.bottom() < table.top() && list.contains(table.center().x(), list.center().y()),
          "joint axes and schedule should stack in the left column");
    check(preview->isVisible() && view.left() > list.right() && view.left() > table.right()
          && bounds(plot).left() > view.right() && view.width() * 100 >= page.width() * 32
          && view.height() * 2 >= page.height(), "joint preview must occupy a large central pane");
    for (auto* control : {static_cast<QWidget*>(time), static_cast<QWidget*>(play)})
        check(control->isVisible() && control->isEnabled() && bounds(control).top() > view.bottom(),
              "the shared timeline must sit below the preview");
    check(bounds(time).width() > view.width(), "the shared timeline must span the workspace");
    for (auto* label : page.findChildren<QLabel*>()) {
        if (!label->isVisible()) continue;
        const QString text = label->text();
        check(!text.contains("未勾选的轴不施加驱动") && !text.contains("Unchecked axes are passive")
              && !text.contains("理想位置从零起步") && !text.contains("Ideal motion starts at zero"),
              "static helper text is taking up workspace");
    }

    auto curves = [&](int count) {
        QApplication::processEvents();
        QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
        QHash<int, QWidget*> byAxis;
        const auto rows = plot->findChildren<QWidget*>("jointPlotRow");
        check(rows.size() == count, "expected one plot per enabled axis");
        for (auto* row : rows) {
            const auto index = row->property("axisIndex");
            const int i = index.toInt();
            check(index.metaType().id() == QMetaType::Int && i >= 0 && i < axes->rowCount()
                  && !byAxis.contains(i) && row->isVisible() && row->width() > 0 && row->height() > 0,
                  "invalid or duplicate axis on plot row");
            byAxis.insert(i, row);
        }
        for (int i = 0; i < axes->rowCount(); ++i)
            check(byAxis.contains(i) == !axes->isRowHidden(i),
                  "plotted axes do not match the enabled rows");
        return byAxis;
    };
    auto seek = [&](QWidget* row, double x) {
        check(row != nullptr, "joint 1 lost its curve");
        QPointer<QWidget> target(row);
        const QPoint pixel(qRound(x * row->width()), row->height() / 2);
        const auto global = row->mapToGlobal(pixel);
        QMouseEvent press(QEvent::MouseButtonPress, pixel, global, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
        QMouseEvent release(QEvent::MouseButtonRelease, pixel, global, Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
        QApplication::sendEvent(row, &press);
        if (target) QApplication::sendEvent(target.data(), &release);
        QApplication::processEvents();
    };
    axes->setCurrentCell(0, 0);
    time->setValue(0);
    seek(curves(8).value(1), .45);
    const int first = time->value();
    check(axes->currentRow() == 1 && first > 0 && first < time->maximum(),
          "clicking a curve must select its joint and seek");
    axes->setCurrentCell(0, 0);
    widget<QPushButton>(page, "driveRemove")->click();
    check(axes->isRowHidden(0), "removed joint stayed in the active list");
    axes->setCurrentCell(2, 0);
    seek(curves(7).value(1), .75);
    check(axes->currentRow() == 1 && time->value() > first && time->value() < time->maximum(),
          "curve lost its original joint index or timeline after disabling a preceding axis");
    interact(widget<QPushButton>(page, "addJointDrive"), [&](QDialog& picker) {
        auto* list = widget<QTableWidget>(picker, "selectJoints");
        check(list->rowCount() == 8 && list->item(0,0)->checkState() == Qt::Unchecked,
              "removed joint still selected in picker");
        list->item(0,0)->setCheckState(Qt::Checked);
    });
    curves(8);

    check(play->isCheckable() && !play->isChecked(), "expected paused joint preview");
    time->setValue(0);
    QEventLoop advance;
    QObject::connect(time, &QSlider::valueChanged, &advance, &QEventLoop::quit);
    QTimer::singleShot(1500, &advance, &QEventLoop::quit);
    play->click();
    if (time->value() == 0) advance.exec();
    check(play->isChecked() && time->value() > 0, "play did not advance the joint preview");
    play->click();
    const int paused = time->value();
    QEventLoop wait;
    QTimer::singleShot(100, &wait, &QEventLoop::quit);
    wait.exec();
    check(!play->isChecked() && time->value() == paused, "pause did not stop the joint preview");
    axes->setCurrentCell(1, 0);
    points->setCurrentCell(2, 1);
    const double duration = widget<QDoubleSpinBox>(page, "driveDuration")->value();
    check(std::abs(time->value() * duration / time->maximum() - points->item(2,0)->text().toDouble()) < 1.e-8,
          "selecting a target row did not seek to its exact time");
}

void runUiChecks(const QString& images) {
    int id = 0;
    const auto model = modelWithHinge(id);
    auto screenshot = [&](QWidget& window, const QString& file) {
        const QString prefix = gt::ui::isEnglish() ? "en-" : "zh-";
        if (!images.isEmpty())
            check(window.grab().save(QDir(images).filePath(prefix + file)), "could not save screenshot");
    };
    {
        const auto workspace = gt::templates::makeIdealQuadruped();
        const auto& source = workspace.analysisTaskState.tasks.front();
        check(!workspace.modellingModel.hasActiveJointMotors(), "template carries model-level motors");
        auto edit = [&](AnalysisTask& task, auto action) {
            bool accepted = false;
            interactModal([&] {
                accepted = gt::ui::editDynamicTask(nullptr, workspace.modellingModel, task,
                                                    [](auto&) { return false; });
            }, action);
            check(accepted, "unified drive editor rejected valid curves");
        };
        auto edited = source;
        edit(edited, [&](QDialog& page) {
            page.resize(1190,690);
            auto* axes = widget<QTableWidget>(page, "jointAxes");
            axes->setCurrentCell(1,0);
            widget<QTableWidget>(page, "jointPoints")->setCurrentCell(2, 1);
            QApplication::processEvents();
            screenshot(page, "joint-drives.png");
            checkJointWorkspace(page);
            auto* pts = widget<QTableWidget>(page, "jointPoints");
            check(pts->rowCount() == 4 && !(pts->item(0,1)->flags() & Qt::ItemIsEditable),
                  "ideal origin should be fixed");
            QApplication::clipboard()->setText("0 0\n0.1 12\n0.2 -25\n0.3 0");
            widget<QPushButton>(page, "jointPaste")->click();
        });
        const auto& cfg = edited.dynamicOptions.robotDynamics;
        const auto cmds = cfg["jointDrives"].toArray();
        check(cmds.size()==8 && cmds.at(1).toObject()["mode"]=="ideal" &&
              cfg["bodies"]==source.dynamicOptions.robotDynamics["bodies"] &&
              cfg["tensionOnly"]==source.dynamicOptions.robotDynamics["tensionOnly"] &&
              cfg!=source.dynamicOptions.robotDynamics, "task-level drive edit did not persist");
        // The advanced window returns optimized joint commands in the same
        // array as ordinary edits. Reopening must retain the revised array.
        auto optimized = source;
        bool advanced = false;
        QTimer navigate;
        QObject::connect(&navigate, &QTimer::timeout, [&] {
            auto* page = qobject_cast<QDialog*>(QApplication::activeModalWidget());
            if (!page) return;
            auto* action = page->findChild<QPushButton*>(advanced ? "driveAccept" : "jointDynamics");
            if (!action || !action->isEnabled()) page->reject();
            else action->click();
        });
        navigate.start(20);
        const auto settings = [&](AnalysisTask& draft) {
            advanced = true;
            DynamicAnalysisTaskDialog dialog;
            dialog.setProperty("unifiedDriveHost", true);
            dialog.setJointMotorModel(workspace.modellingModel);
            dialog.setTask(draft);
            check(!dialog.findChild<QWidget*>("editJointDrives")
                  && widget<QPushButton>(dialog, "editMotorOverrides")->isHidden()
                  && widget<QPushButton>(dialog, "optimizeDrive")->isEnabled(),
                  "advanced settings exposed a duplicate editor or lost optimization");
            draft = dialog.resultTask();
            draft.dynamicOptions.robotDynamics["jointDrives"] = cmds;
            return true;
        };
        const bool confirmed = gt::ui::editDynamicTask(nullptr, workspace.modellingModel, optimized, settings);
        navigate.stop();
        check(confirmed && advanced && optimized.dynamicOptions.robotDynamics["jointDrives"].toArray() == cmds,
              "the advanced window's joint commands were overwritten");
        auto speedTask = edited;
        edit(speedTask, [&](QDialog& page) {
            widget<QTableWidget>(page, "jointAxes")->setCurrentCell(1,0);
            auto* pts = widget<QTableWidget>(page, "jointPoints");
            check(std::abs(pts->item(2,1)->text().toDouble()+25.) < 1.e-9, "paste/reopen changed units");
            auto* mode = widget<QComboBox>(page, "jointControlMode");
            mode->setCurrentIndex(mode->findData("velocity"));
            QApplication::clipboard()->setText("0 0\n0.1 30\n0.2 -10\n0.3 0");
            widget<QPushButton>(page, "jointPaste")->click();
            check(pts->rowCount()==4 && pts->columnCount()==3 && pts->item(2,2),
                  "expected a 4 by 3 ideal speed table");
            const auto angle = pts->item(2,2)->text();
            if (!(std::abs(angle.toDouble()-2.5)<1.e-9))
                throw std::runtime_error("angle at 0.2 s after speed reversal: expected 2.5 deg, got " + angle.toStdString());
        });
        const auto rate = speedTask.dynamicOptions.robotDynamics["jointDrives"].toArray().at(1).toObject();
        check(rate["mode"]=="ideal" && rate["idealVelocity"].toBool() && !rate["limitsEnabled"].toBool()
                  && rate["limit"].toDouble()==0. && std::abs(rate["points"].toArray().at(1).toArray().at(2).toDouble()
                      - std::acos(-1.)/6.)<1.e-10, "ideal speed lost in task editor");
        edit(speedTask, [&](QDialog& page) {
            widget<QTableWidget>(page, "jointAxes")->setCurrentCell(1,0);
            auto* pts = widget<QTableWidget>(page, "jointPoints");
            auto* limits = widget<QCheckBox>(page, "jointMotorEnabled");
            check(widget<QComboBox>(page, "jointControlMode")->currentData()=="velocity" && !limits->isChecked()
                      && pts->rowCount()==4 && pts->columnCount()==3 && pts->item(3,2),
                  "saved speed curve did not reopen in ideal velocity mode");
            const auto angle = pts->item(3,2)->text();
            if (!(std::abs(angle.toDouble()-2.)<1.e-9))
                throw std::runtime_error("reopened angle at 0.3 s: expected 2 deg, got " + angle.toStdString());
            limits->click();
            check(pts->columnCount()==4 && pts->item(1,1)->text().toDouble()==30.
                      && !(pts->item(1,2)->flags() & Qt::ItemIsEditable), "limited velocity changed targets");
            pts->item(1,3)->setText("0.15");
            limits->click();
            limits->click();
            check(pts->item(1,3)->text().toDouble()==.15, "feed-forward lost when toggling limits");
        });
    }
    if (!gt::ui::isEnglish()) {
        const auto workspace = gt::templates::makeMotorQuadruped();
        auto drive = workspace.analysisTaskState.tasks.front();
        drive.dynamicOptions.totalTime = .01;
        DynamicAnalysisTaskDialog optimization;
        optimization.setJointMotorModel(workspace.modellingModel);
        optimization.setTask(drive);
        bool shown = false, applied = false;
        QTimer driver;
        QObject::connect(&driver, &QTimer::timeout, [&] {
            auto* page = qobject_cast<QDialog*>(QApplication::activeModalWidget());
            if (!page) return;
            if (page->objectName() == "driveSearch" && !shown) {
                shown = true;
                auto* budget = page->findChild<QSpinBox*>("searchBudget");
                auto* group = page->findChild<QListWidget*>("searchLinkedAxes");
                auto* controls = page->findChild<QDialogButtonBox*>();
                if (!budget || !controls || !group || group->count() != 7) { page->reject(); return; }
                for (int i : {1, 3, 5}) group->item(i)->setCheckState(Qt::Checked);
                budget->setValue(3);
                if (!images.isEmpty()) page->grab().save(QDir(images).filePath("zh-drive-search.png"));
                controls->button(QDialogButtonBox::Ok)->click();
            } else if (auto* box = qobject_cast<QMessageBox*>(page)) {
                if (auto* button = box->button(QMessageBox::Apply)) {
                    applied = box->detailedText().contains("Selected scale=0.5");
                    button->click();
                } else {
                    std::cerr << box->text().toStdString() << std::endl;
                    box->reject();
                }
            }
        });
        driver.start(25);
        widget<QPushButton>(optimization, "optimizeDrive")->click();
        driver.stop();
        check(shown && applied, "motor optimization did not apply the closer target");
        const auto result = optimization.resultTask().dynamicOptions.robotDynamics;
        check(result["motorOverrides"].toArray().size() == 4
              && result["bodies"] == drive.dynamicOptions.robotDynamics["bodies"]
              && !drive.dynamicOptions.robotDynamics.contains("motorOverrides"),
              "motor search did not isolate the optimized axis");
    }
    auto task = makeDynamicTask(1, "Hinge cycle");
    auto& options = task.dynamicOptions;
    options.analysisType = "driven";
    options.startFromCurrentState = true;
    options.useJointMotors = true;
    options.totalTime = 1.;
    DrivenCableSchedule cycle;
    cycle.elementId = 5;
    cycle.timeDeltaTable = {{0.,0.},{.25,-.0312345678912},{.5,0.}};
    // The initial cable deliberately has a simple ramp; delete it before editing
    // the second row to exercise the widget-to-schedule mapping.
    options.cableDrives = {{4, 0., .2, -.01, {}}, cycle};
    options.robotDynamics["tensionOnly"] = QJsonArray{5};
    {
        auto legacy = task;
        QJsonArray motors;
        motors.append(QJsonObject{{"parent",1},{"child",2},{"axis",QJsonArray{0,0,1}},{"kp",40.},{"kd",3.},
                                  {"maxTorque",12.},{"points",QJsonArray{QJsonArray{0,0,0,0},QJsonArray{1,.2,0,0}}}});
        legacy.dynamicOptions.robotDynamics["motors"] = motors;
        // A legacy task goes straight to settings; close any unexpected
        // modal editor so a routing regression fails instead of hanging.
        QTimer guard;
        QObject::connect(&guard, &QTimer::timeout, [] {
            if (auto* d = qobject_cast<QDialog*>(QApplication::activeModalWidget())) d->reject();
        });
        guard.start(250);
        const auto compatibility = [&](AnalysisTask& draft) {
            DynamicAnalysisTaskDialog editor;
            editor.setProperty("unifiedDriveHost", true);
            editor.setJointMotorModel(model);
            editor.setAvailableCableElements({{4,"Cable 4"},{5,"Cable 5"}});
            editor.setTask(draft);
            check(!editor.findChild<QWidget*>("editJointDrives")
                  && widget<QTableWidget>(editor, "cableScheduleList")->rowCount()==2
                  && widget<QPushButton>(editor, "editLegacyDynamics")->isEnabled(),
                  "legacy motor compatibility page lost its cable or JSON editor");
            draft = editor.resultTask();
            return true;
        };
        check(gt::ui::editDynamicTask(nullptr, model, legacy, compatibility)
              && legacy.dynamicOptions.robotDynamics["motors"].toArray()==motors
              && legacy.dynamicOptions.cableDrives.size()==2
              && legacy.dynamicOptions.cableDrives.back().timeDeltaTable==cycle.timeDeltaTable,
              "legacy motors or cable cycles were lost in the settings editor");
    }
    DynamicAnalysisTaskDialog dialog;
    dialog.setJointMotorModel(model);
    dialog.setAvailableCableElements({{4,"Cable 4"},{5,"Cable 5"}});
    dialog.setLoadGroupOptions({{8, "Payload"}, {3, "Self-weight"}});
    {
        auto* groups = widget<QListWidget>(dialog, "dynamicLoadGroups");
        auto review = task;
        review.options.considerSelfWeight = false;
        dialog.setTask(review);
        check(groups->item(1)->checkState() == Qt::Unchecked
                  && !dialog.resultTask().options.considerSelfWeight,
              "review enabled gravity for an unloaded drive");
        groups->item(1)->setCheckState(Qt::Checked);
        review = dialog.resultTask();
        check(review.options.considerSelfWeight && review.options.activeLoadGroupIds.empty()
                  && !review.options.considerLoads, "gravity was stored twice");
        dialog.setTask(review);
        check(groups->item(1)->checkState() == Qt::Checked, "drive lost gravity on reopen");
        groups->item(1)->setCheckState(Qt::Unchecked);
        review = dialog.resultTask();
        dialog.setTask(review);
        check(!review.options.considerSelfWeight && review.options.activeLoadGroupIds.empty()
                  && groups->item(1)->checkState() == Qt::Unchecked,
              "clearing the last load silently restored gravity");
        review.options.considerLoads = true;
        review.options.activeLoadGroupIds = {3, 8};
        dialog.setTask(review);
        check(groups->item(1)->checkState() == Qt::Checked, "legacy self-weight group lost");
        review = dialog.resultTask();
        check(review.options.considerSelfWeight && review.options.activeLoadGroupIds == std::vector<int>{8},
              "legacy gravity and payload were mixed");
        dialog.setTask(review);
        check(groups->item(1)->checkState() == Qt::Checked, "payload masked the gravity flag");
        groups->item(1)->setCheckState(Qt::Unchecked);
        review = dialog.resultTask();
        check(!review.options.considerSelfWeight && review.options.considerLoads
                  && review.options.activeLoadGroupIds == std::vector<int>{8},
              "clearing gravity changed the payload");
    }
    dialog.setTask(task);
    auto* cables = widget<QTableWidget>(dialog, "cableScheduleList");
    check(cables->rowCount() == 2, "missing drive rows");
    cables->removeRow(0);
    auto edited = dialog.resultTask();
    check(edited.dynamicOptions.cableDrives.at(0).timeDeltaTable == cycle.timeDeltaTable,
          "round-trip lost a cable cycle");
    interact(qobject_cast<QPushButton*>(cables->cellWidget(0, 4)), [&](QDialog& page) {
        widget<QPlainTextEdit>(page, "cableSchedulePoints")->setPlainText("0,0\n0.22  -0.01\n0.48\t0");
    });
    const auto drives = dialog.resultTask().dynamicOptions.cableDrives;
    check(drives.size() == 1 && drives.front().elementId == 5 && drives.front().timeDeltaTable.size() == 3
          && std::abs(drivenCableDeltaAt(drives.front(), .22) + .01) < 1.e-12, "cable edit failed");
    interact(widget<QPushButton>(dialog, "editBodyInertia"), [&](QDialog& page) {
        widget<QComboBox>(page, "inertiaBody")->setCurrentIndex(1);
        widget<QPushButton>(page, "addInertia")->click();
        auto* table = widget<QTableWidget>(page, "inertiaTable");
        check(table->rowCount() == 1, "inertia row missing");
        table->item(0,1)->setText(".012");
        table->item(0,4)->setText(".04");
        table->item(0,5)->setText(".05");
        table->item(0,6)->setText(".06");
        screenshot(page, "inertia.png");
    });
    interact(widget<QPushButton>(dialog, "editMotorOverrides"), [&](QDialog& page) {
        check(widget<QListWidget>(page, "taskMotorList")->count() == 1, "missing motor axis");
        interact(widget<QPushButton>(page, "editTaskAxis"), [&](QDialog& axis) {
            auto* points = widget<QTableWidget>(axis, "motorPoints");
            check(points->horizontalHeaderItem(1)->text().contains("°")
                  && points->horizontalHeaderItem(2)->text().contains("°/s")
                  && points->horizontalHeaderItem(3)->text().contains("N·m"), "incorrect angular UI units");
            if (gt::ui::isEnglish())
                check(points->horizontalHeaderItem(1)->text().contains("Angle"), "motor editor localization");
            points->item(1,1)->setText("30");
            widget<QDoubleSpinBox>(axis, "stopUpper")->setValue(45.);
            widget<QDoubleSpinBox>(axis, "stopDamping")->setValue(1.25);
            screenshot(axis, "axis.png");
        });
        screenshot(page, "overrides.png");
    });
    edited = dialog.resultTask();
    const auto cfg = edited.dynamicOptions.robotDynamics;
    const auto bodies = cfg["bodies"].toArray();
    check(bodies.size() == 1 && bodies.first().toObject()["id"].toInt() == 2
          && bodies.first().toObject()["com"].toArray().first().toDouble() == .012, "inertia not persisted");
    auto overrides = cfg["motorOverrides"].toArray();
    check(overrides.size() == 1 && overrides.first().toObject()["jointId"].toInt() == id,
          "task axis not persisted");
    const auto motor = jointMotorsFromJson(overrides, "Revolute").at(0);
    check(motor.limitsEnabled && std::abs(motor.points[1][1] - std::acos(-1.)/6) < 1.e-10
          && std::abs(motor.upperLimit - std::acos(-1.)/4) < 1.e-10 && motor.limitDamping == 1.25,
          "motor units not converted");
    check(model.findConstraint(id)->motors.front().upperLimit == .65
          && !task.dynamicOptions.robotDynamics.contains("motorOverrides"), "settings leaked to model or original task");
    dialog.setTask(edited);
    interact(widget<QPushButton>(dialog, "editLegacyDynamics"), [&](QDialog& page) {
        const auto* editor = page.findChild<QPlainTextEdit*>();
        check(editor && editor->toPlainText().contains("tensionOnly")
              && !editor->toPlainText().contains("motorOverrides"), "legacy JSON exposes task overrides");
    });
    check(dialog.resultTask().dynamicOptions.robotDynamics == cfg, "legacy JSON dropped task overrides");
    screenshot(dialog, "task-settings.png");
    auto* enabled = widget<QCheckBox>(dialog, "useJointMotors");
    enabled->setChecked(false);
    check(!dialog.resultTask().dynamicOptions.useJointMotors
          && dialog.resultTask().dynamicOptions.robotDynamics == cfg, "disabling erased settings");
    enabled->setChecked(true);
    interact(widget<QPushButton>(dialog, "editMotorOverrides"), [&](QDialog& page) {
        widget<QPushButton>(page, "resetTaskAxis")->click();
    });
    const auto reset = dialog.resultTask().dynamicOptions.robotDynamics;
    check(!reset.contains("motorOverrides") && reset["bodies"] == cfg["bodies"]
          && reset["tensionOnly"] == cfg["tensionOnly"], "reset removed unrelated settings");

    interact(widget<QPushButton>(dialog, "editMotorOverrides"), [&](QDialog& page) {
        interact(widget<QPushButton>(page, "editTaskAxis"), [&](QDialog& axis) {
            auto* mode = widget<QComboBox>(axis, "motorMode");
            auto* points = widget<QTableWidget>(axis, "motorPoints");
            auto* cap = widget<QDoubleSpinBox>(axis, "motorPowerLimit");
            mode->setCurrentIndex(mode->findData("effort"));
            points->item(1, 3)->setText("4.5");
            mode->setCurrentIndex(mode->findData("power"));
            check(mode->currentIndex() >= 0 && points->isColumnHidden(1) && points->isColumnHidden(2)
                  && !points->isColumnHidden(3) && points->horizontalHeaderItem(3)->text().endsWith("(W)")
                  && points->item(1, 3)->text() == "0", "effort was reinterpreted as power");
            check(!widget<QDoubleSpinBox>(axis, "motorKp")->isEnabled()
                  && !widget<QDoubleSpinBox>(axis, "motorKd")->isEnabled() && cap->isEnabled(),
                  "incorrect power controls");
            cap->setValue(2.);
            QApplication::clipboard()->setText("0\t7.5\n0.25,-6\n0.5 -6\n0.8 0");
            widget<QPushButton>(axis, "motorPaste")->click();
            check(points->rowCount() == 4 && points->item(1,3)->text().toDouble() == -6.,
                  "power paste lost the reverse command");
            mode->setCurrentIndex(mode->findData("effort"));
            check(points->rowCount() == 3 && points->item(1,3)->text() == "4.5", "lost effort draft");
            mode->setCurrentIndex(mode->findData("power"));
            check(points->rowCount() == 4 && points->item(0,3)->text().toDouble() == 7.5,
                  "lost independent power draft");
            screenshot(axis, "power.png");
        });
        check(widget<QListWidget>(page, "taskMotorList")->item(0)->text().contains(
                  gt::ui::isEnglish() ? "Power" : "功率"), "power mode missing from task list");
    });
    auto powerTask = dialog.resultTask();
    powerTask.id = 2;
    powerTask.name = "Power cycle";
    const auto powerSettings = powerTask.dynamicOptions.robotDynamics;
    const auto drive = jointMotorsFromJson(powerSettings["motorOverrides"].toArray(), "Revolute").at(0);
    check(drive.mode == "power" && drive.power == 2. && drive.points.size() == 4
          && drive.points[0][3] == 7.5 && drive.points[1][3] == -6. && drive.points[3][3] == 0.,
          "power command, cap or direction lost");
    check(model.findConstraint(id)->motors.front().mode == "position", "power override changed model");
    // Negative command brakes while speed is positive, then drives in reverse.
    MotorHistory powerSeries{id, "Pitch", "rotation",
        {{0.,7.5,0.,0.,1.,2.,2.},{.25,-6.,.1,0.,1.,-2.,-2.},
         {.5,-6.,.05,0.,-1.,-2.,2.},{.8,0.,0.,0.,0.,0.,0.}},
        "power", drive.limit, drive.power, drive.speed};
    powerTask.hasResult = true;
    powerTask.dynamicResult.motorHistory.push_back(powerSeries);
    powerTask.resultModel = model;
    powerTask.staticResult.referenceModel = model;

    // Linear interpolated power +2 W to -2 W over one second gives +0.5 and -0.5 J.
    MotorHistory series{id, "Pitch", "rotation", {{0.,0.,0.,0.,1.,2.,2.},{1.,0.,0.,0.,1.,-2.,-2.}},
                        "effort", 2., 2., 1.};
    edited.hasResult = true;
    edited.dynamicResult.motorHistory.push_back(series);
    edited.resultModel = model;
    edited.staticResult.referenceModel = model;
    gt::io::ProjectWorkspace ws;
    ws.modellingModel = model;
    ws.hasDesignedModel = true;
    ws.designedModel = model;
    ws.analysisTaskState.tasks.push_back(edited);
    ws.analysisTaskState.tasks.push_back(powerTask);
    gt::io::ProjectWorkspace loaded;
    QString msg;
    QTemporaryDir dir;
    const auto path = dir.filePath("task.cgcs");
    check(dir.isValid() && gt::io::ProjectFileService::saveProjectWorkspace(path, ws, &msg), "save project");
    check(gt::io::ProjectFileService::loadProjectWorkspace(path, loaded, &msg), "load project");
    const auto& saved = loaded.analysisTaskState.tasks.at(0);
    check(saved.dynamicOptions.robotDynamics == cfg, "lost override at project load");
    check(saved.dynamicOptions.cableDrives.at(0).timeDeltaTable == drives[0].timeDeltaTable,
          "project lost cable schedule");
    check(loaded.modellingModel.findConstraint(id)->motors == model.findConstraint(id)->motors, "lost elastic stops");
    const auto& history = saved.dynamicResult.motorHistory.at(0);
    check(history.mode == series.mode && history.effortLimit == 2. && history.powerLimit == 2.
          && history.speedLimit == 1. && history.samples == series.samples, "history metadata lost");
    DynamicResponseCurveDialog response;
    response.setResult(&saved.dynamicResult);
    auto* quantity = widget<QComboBox>(response, "dynamicQuantity");
    quantity->setCurrentIndex(quantity->findData("motor_9"));
    const auto summary = widget<QLabel>(response, "dynamicSummary")->text();
    check(quantity->currentIndex() >= 0 && summary.contains("-0.5") && summary.count("0.5") == 2,
          "incorrect signed work at zero crossing");
    screenshot(response, "work.png");
    const auto& savedPower = loaded.analysisTaskState.tasks.at(1);
    const auto& savedSeries = savedPower.dynamicResult.motorHistory.at(0);
    check(savedPower.dynamicOptions.robotDynamics == powerSettings && savedSeries.mode == "power"
          && savedSeries.samples == powerSeries.samples, "power task did not round-trip");
    dialog.setTask(savedPower);
    interact(widget<QPushButton>(dialog, "editMotorOverrides"), [&](QDialog& page) {
        interact(widget<QPushButton>(page, "editTaskAxis"), [&](QDialog& axis) {
            check(widget<QComboBox>(axis, "motorMode")->currentData() == "power"
                  && widget<QTableWidget>(axis, "motorPoints")->item(1,3)->text().toDouble() == -6.,
                  "reopened editor lost signed power");
        });
    });
    response.setResult(&savedPower.dynamicResult);
    auto* legend = widget<QLabel>(response, "dynamicSummary");
    check(quantity->currentData() == "motor_6"
          && legend->text().contains(gt::ui::isEnglish() ? "drive direction" : "驱动方向"),
          "power command not identified on mechanical power plot");
    screenshot(response, "power-curve.png");
    const QString csvPath = dir.filePath("signed-power.csv");
    QTimer::singleShot(0, &response, [&] {
        auto* file = qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
        if (!file)
            return;
        file->setDirectory(dir.path());
        file->selectFile("signed-power.csv");
        if (file->selectedFiles() == QStringList{csvPath})
            static_cast<QDialog*>(file)->accept();
        else
            file->reject();
    });
    widget<QPushButton>(response, "exportMotorHistory")->click();
    QFile csv(csvPath);
    check(csv.open(QIODevice::ReadOnly | QIODevice::Text), "power CSV missing");
    const auto lines = csv.readAll().split('\n');
    check(lines.size() >= 5 && lines.at(0).endsWith("signed_power_command_W"), "power CSV header");
    const auto reverse = lines.at(3).split(',');
    check(reverse.size() == 20 && reverse.at(3).isEmpty() && reverse.at(5).isEmpty()
          && reverse.at(8).toDouble() == 2. && reverse.at(12) == "power" && reverse.last().toDouble() == -6.,
          "CSV confused signed power command with angle or braking");
    auto legacy = jointMotorsToJson({JointMotor{}}).first().toObject();
    for (const auto field : {"enabled","power","speed","limitsEnabled","lowerLimit","upperLimit",
                             "limitStiffness","limitDamping"})
        legacy.remove(field);
    const auto restored = jointMotorsFromJson(QJsonArray{legacy}, "Revolute").at(0);
    check(!restored.limitsEnabled && restored.enabled && restored.power == 0. && restored.speed == 0.,
          "old motor compatibility");
}
} // namespace

int main(int argc, char** argv) {
    if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM"))
        qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QApplication app(argc, argv);
    try {
        const auto images = argc > 1 ? QString::fromLocal8Bit(argv[1])
                                     : qEnvironmentVariable("CGCS_MOTOR_UI_SCREENSHOTS");
        if (!images.isEmpty()) {
            const auto families=QFontDatabase::applicationFontFamilies(
                QFontDatabase::addApplicationFont("C:/Windows/Fonts/msyh.ttc"));
            if (!families.isEmpty())
                app.setFont(QFont(families.first(),10));
            check(QDir().mkpath(images), "could not create screenshot directory");
        }
        QTranslator catalog;
        for (bool english : {false, true}) {
            if (english)
                check(catalog.load(":/i18n/cgcs_en.qm") && app.installTranslator(&catalog),
                      "missing English CGCS catalog");
            gt::ui::englishUi = english;
            runUiChecks(images);
        }
        std::cerr << "Joint motor UI tests passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Joint motor UI checks: " << e.what() << '\n';
        return 1;
    }
}
