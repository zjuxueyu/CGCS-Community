// python tests/run_solid_modeling_integration_tests.py --source tests/ActuatorCurveEditorTests.cpp
#include "analysis/JointDriveTasks.h"
#include "dialogs/JointDriveDialog.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"

#include <QAbstractButton>
#include <QApplication>
#include <QCheckBox>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFontDatabase>
#include <QImage>
#include <QJsonArray>
#include <QListWidget>
#include <QMessageBox>
#include <QPalette>
#include <QPixmap>
#include <QPushButton>
#include <QSlider>
#include <QStandardPaths>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <cmath>
#include <exception>
#include <iostream>
#include <stdexcept>

namespace {
void check(bool ok, const char* reason) {
    if (!ok) throw std::runtime_error(reason);
}
bool near(double a, double b) { return std::abs(a - b) < 1.e-11; }

template<class T> T* find(QWidget& editor, const char* name) {
    auto* child = editor.findChild<T*>(name);
    check(child != nullptr, name);
    return child;
}

void click(QWidget& dialog, const char* name) {
    auto* button = find<QAbstractButton>(dialog, name);
    check(button->isEnabled() && button->isVisible(), name);
    button->click();
}

// An exception cannot propagate through a Qt event handler. Close the
// affected dialog and rethrow once its nested event loop has returned.
template<class Open, class Exercise>
void visit(const char* name, Open open, Exercise exercise, bool accept = true) {
    std::exception_ptr failure;
    bool visited = false;
    QTimer enter;
    enter.setSingleShot(true);
    QObject::connect(&enter, &QTimer::timeout, [&] {
        auto* d = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!d) return;
        visited = true;
        try {
            check(d->objectName() == name, name);
            exercise(*d);
            if (!accept) d->reject();
            else click(*d, d->objectName() == "jointDriveDialog" ? "driveAccept" : "applyDriveSelection");
            check(!d->isVisible() && d->result() == (accept ? QDialog::Accepted : QDialog::Rejected),
                  "unexpected dialog result");
        } catch (...) {
            failure = std::current_exception();
            d->reject();
        }
    });
    enter.start(0);
    open();
    if (failure) std::rethrow_exception(failure);
    check(visited, name);
}

// Two spatially distinct chamber surfaces let the test check that highlighting
// follows the selected load, even when both drives are enabled.
struct Fixture {
    gt::model::GuiModel model;
    int tendon, second, pressure, sealed;
    Fixture() {
        namespace m = gt::model;
        for (const auto& p : {QVector3D(0,0,0), QVector3D(1,0,0), QVector3D(0,1,0),
                             QVector3D(0,0,1), QVector3D(0,-1,0), QVector3D(1,-1,0),
                             QVector3D(1.5,0,0), QVector3D(2.5,0,0), QVector3D(1.5,1,0), QVector3D(1.5,0,1)})
            model.addSingleNode("Anchor", p, 1.f);
        tendon = model.addElement("Tendon", {5,1,2}, 1, "Cable", 500., 2.);
        second = model.addElement("Cable", 6, 2, 1, "Cable", 400., 1.);
        const int group = model.addLoadGroup("Pneumatics");
        const auto load = [&](const QString& name, m::InflationPressureMode mode, int offset) {
            std::vector<int> faces;
            for (auto face : std::vector<std::vector<int>>{{1,3,2},{1,2,4},{1,4,3},{2,3,4}}) {
                for (auto& node : face) node += offset;
                faces.push_back(model.addMembraneElement("Face", face, 1, 1000., 0., .3, {}, 0., 1000., 1., 0.));
                check(faces.back() > 0, "Membrane creation failed");
            }
            return model.addInflationLoad(name, faces, group, mode, 2000., 101325., .02, 293.15, 1.e-9,
                                          m::InflationClosureMode::ClosedSurface, false);
        };
        pressure = load("Pressure", m::InflationPressureMode::ConstantPressure, 0);
        sealed = load("Sealed", m::InflationPressureMode::SealedGas, 6);
        check(tendon > 0 && second > 0 && pressure > 0 && sealed > 0, "Invalid fixture");
    }
};

int visibleRows(QTableWidget* list) {
    int result = 0;
    for (int i=0; i<list->rowCount(); ++i) result += !list->isRowHidden(i);
    return result;
}

int target(QTableWidget* table, int id, const QString& kind = {}) {
    for (int row=0; row<table->rowCount(); ++row) {
        if (table->isRowHidden(row)) continue;
        const auto* item = table->item(row, 0);
        if ((!kind.isEmpty() && item->data(Qt::UserRole+1).toString() != kind)
                || (id >= 0 && item->data(Qt::UserRole).toInt() != id)) continue;
        table->setCurrentCell(row, 0);
        QApplication::processEvents();
        return row;
    }
    throw std::runtime_error("Missing actuator target");
}

void run(const QString& shots) {
    const auto snapshot = [&](QWidget& dialog, const QString& name) {
        if (shots.isEmpty()) return;
        QApplication::processEvents();
        check(dialog.grab().save(QDir(shots).filePath(name+".png")), "screenshot failed");
    };
    Fixture f;
    auto task = gt::analysis::makeJointDriveTask(1, "同步张拉与充气", f.model, {});
    task.dynamicOptions.totalTime = 1.;
    task.dynamicOptions.timeStep = .01;
    task.dynamicOptions.robotDynamics["quasiStatic"] = true;
    auto edit = [&](const auto& model, auto& draft, auto exercise) {
        bool committed = false;
        visit("jointDriveDialog", [&] {
            committed = gt::ui::editDynamicTask(nullptr, model, draft, [](auto&){return false;});
        }, exercise);
        check(committed, "unified drive task rejected");
    };
    edit(f.model, task, [&](QDialog& dialog) {
        auto* list = find<QTableWidget>(dialog, "jointAxes");
        auto* points = find<QTableWidget>(dialog, "jointPoints");
        check(!dialog.findChild<QWidget*>("driveChannels") && visibleRows(list)==0
              && !find<QPushButton>(dialog, "driveAccept")->isEnabled(), "expected empty unified list");
        check(!find<QCheckBox>(dialog,"driveDynamics")->isChecked(), "lost quasi-static switch");
        check(!dialog.findChild<QWidget*>("driveSelect"), "unexpected drive type chooser");
        for (const char* name : {"addJointDrive","addSupportDrive"}) {
            auto* action = find<QAbstractButton>(dialog,name);
            check(action->isVisible() && !action->isEnabled(), "unavailable drive action must be disabled");
        }
        const auto singleList = [](QDialog& picker, const char* active) {
            check(!picker.findChild<QWidget*>("driveSelectionPreview"), "unexpected secondary preview");
            for (const char* name : {"addJointDrive","addCableDrive","addAirDrive","addSupportDrive"})
                check(!picker.findChild<QWidget*>(name), "type choices belong in the drive editor");
            for (const char* name : {"selectJoints","selectCables","selectChambers","selectSupports"}) {
                auto* list = picker.findChild<QTableWidget*>(name);
                check((list && list->isVisible()) == (QString::fromLatin1(name)==active), "unexpected object list");
            }
        };
        visit("driveSelectionDialog", [&]{ click(dialog, "addCableDrive"); }, [&](QDialog& picker) {
            singleList(picker, "selectCables");
            auto* cables = find<QTableWidget>(picker, "selectCables");
            auto* groups = find<QListWidget>(picker, "cableGroups");
            auto* members = find<QListWidget>(picker, "cableMembers");
            check(cables->isVisible() && groups->count()==1 && !members->count(), "missing empty cable group");
            check(!picker.findChild<QCheckBox*>("pickWholeCable") && visibleRows(cables)==3,
                  "pick one of two spans or the single cable");
            cables->item(target(cables,f.tendon,"2"),0)->setCheckState(Qt::Checked);
            cables->item(target(cables,f.second,"0"),0)->setCheckState(Qt::Checked);
            check(groups->count()==1 && members->count()==2, "expected two members and the tendon counted once");
            cables->item(target(cables,f.second,"0"),0)->setCheckState(Qt::Unchecked);
            check(members->count()==1, "removing a whole cable did not update the group");
            cables->item(target(cables,f.second,"0"),0)->setCheckState(Qt::Checked);
            snapshot(picker, "drive-select-cables");
        });
        check(visibleRows(list)==1, "expected a single shared cable schedule before adding chambers");
        visit("driveSelectionDialog", [&]{ click(dialog, "addAirDrive"); }, [&](QDialog& picker) {
            singleList(picker, "selectChambers");
            auto* air = find<QTableWidget>(picker, "selectChambers");
            check(air->rowCount()==2, "missing chamber loads");
            air->item(target(air, f.pressure),0)->setCheckState(Qt::Checked);
            air->item(target(air, f.sealed),0)->setCheckState(Qt::Checked);
            check(air->item(0,0)->checkState()==Qt::Checked && air->item(1,0)->checkState()==Qt::Checked,
                  "picking a second chamber discarded the first");
            snapshot(picker, "drive-select-chambers");
        });
        check(visibleRows(list)==3, "expected one shared cable curve and two chambers");
        target(list, -1, "cable");
        check(points->rowCount()>=2 && points->horizontalHeaderItem(1)->text().contains("mm"), "cable unit");
        points->item(points->rowCount()-1,1)->setText("-12.5");
        target(list, f.pressure, "inflation");
        check(points->horizontalHeaderItem(1)->text().contains("kPa"), "pressure unit");
        points->item(points->rowCount()-1,1)->setText("3.5");
        target(list, f.sealed, "inflation");
        check(points->horizontalHeaderItem(1)->text().contains("(L)"), "volume unit");
        points->item(points->rowCount()-1,1)->setText("1.25");
        auto* time = find<QSlider>(dialog, "jointTime");
        time->setValue(time->maximum()/2);
        snapshot(dialog, "drive-pneumatic");
        target(list, -1, "cable");
        snapshot(dialog, "drive-synchronous");
    });

    const auto& o = task.dynamicOptions;
    check(!o.useJointMotors && o.robotDynamics["quasiStatic"].toBool() && o.cableDrives.size()==2
          && o.robotDynamics["segmentDriveGroups"].toArray().size()==1
          && o.robotDynamics["cableDriveSegments"].toArray()==QJsonArray{2,0}
          && o.robotDynamics["inflationDrives"].toArray().size()==2, "missing method or channels");
    const auto& cables = o.cableDrives;
    check(cables[0].timeDeltaTable == cables[1].timeDeltaTable && !cables[0].timeDeltaTable.empty()
          && near(gt::analysis::drivenCableDeltaAt(cables[0], .5), -.00625),
          "solver schedules do not match the shared curve");
    gt::io::ProjectWorkspace project, restored;
    project.modellingModel = f.model;
    project.analysisTaskState.tasks.append(task);
    QTemporaryDir temp;
    QString why;
    const auto path = temp.filePath("mixed.cgcs");
    check(temp.isValid() && gt::io::ProjectFileService::saveProjectWorkspace(path, project, &why)
          && gt::io::ProjectFileService::loadProjectWorkspace(path, restored, &why)
          && restored.analysisTaskState.tasks.size()==1, "mixed project round trip");
    auto& reopened = restored.analysisTaskState.tasks.front();
    edit(restored.modellingModel, reopened, [&](QDialog& dialog) {
        auto* list = find<QTableWidget>(dialog, "jointAxes");
        auto* points = find<QTableWidget>(dialog, "jointPoints");
        check(visibleRows(list)==3, "shared cable group lost on reopen");
        const auto last = [&]{return points->item(points->rowCount()-1,1)->text().toDouble();};
        target(list, f.pressure, "inflation");
        check(near(last(),3.5), "pressure target lost on reopen");
        target(list, f.sealed, "inflation");
        check(near(last(),1.25), "volume target lost on reopen");
        target(list, -1, "cable");
        check(near(last(),-12.5), "group target lost on reopen");
        const auto split = [&](QDialog& picker) {
            auto* groups = find<QListWidget>(picker, "cableGroups");
            auto* members = find<QListWidget>(picker,"cableMembers");
            groups->setCurrentRow(0);
            check(members->count()==2, "wrong restored group size");
            click(picker,"separateCables");
            check(groups->count()>=2 && members->count()==1, "split action failed");
        };
        visit("driveSelectionDialog", [&]{ click(dialog, "addCableDrive"); }, split, false);
        check(visibleRows(list)==3, "cancelled split leaked to the task");
        visit("driveSelectionDialog", [&]{ click(dialog, "addCableDrive"); }, split);
        check(visibleRows(list)==4, "expected two independent cables after split");
        target(list, f.second,"cable");
        check(near(last(),-12.5), "split lost member target");
        points->item(points->rowCount()-1,1)->setText("-8");
        target(list, f.tendon,"cable");
        check(near(last(),-12.5), "split commands still linked");
    });
    const auto& changed = reopened.dynamicOptions;
    check(changed.cableDrives.size()==2 && changed.robotDynamics["segmentDriveGroups"].toArray().isEmpty()
          && changed.robotDynamics["inflationDrives"]==o.robotDynamics["inflationDrives"], "split damaged other drives");
    for (const auto& drive : changed.cableDrives)
        check(near(gt::analysis::drivenCableDeltaAt(drive,1.), drive.elementId==f.second ? -.008 : -.0125),
              "split cable targets saved incorrectly");

    auto segmented = gt::analysis::makeJointDriveTask(2, "Span drive", f.model, {});
    segmented.dynamicOptions.considerCableFriction = false;
    segmented.dynamicOptions.cableFrictionMu = .123456789123;
    edit(f.model, segmented, [&](QDialog& dialog) {
        auto* friction = find<QCheckBox>(dialog, "driveCableFriction");
        auto* mu = find<QDoubleSpinBox>(dialog, "driveCableFrictionMu");
        check(friction->isVisible() && mu->isVisible() && !mu->isEnabled(), "cable friction belongs on drive page");
        visit("driveSelectionDialog", [&]{ click(dialog, "addCableDrive"); }, [&](QDialog& picker) {
            auto* targets = find<QTableWidget>(picker, "selectCables");
            check(visibleRows(targets)==3, "span list must be independent of friction");
            targets->item(target(targets, f.tendon, "1"), 0)->setCheckState(Qt::Checked);
            targets->item(target(targets, f.tendon, "2"), 0)->setCheckState(Qt::Checked);
            check(find<QListWidget>(picker,"cableMembers")->count()==1, "same cable counted twice");
        });
        check(!friction->isChecked() && friction->isEnabled(), "selecting a span enabled friction");
        auto* points = find<QTableWidget>(dialog, "jointPoints");
        points->item(points->rowCount()-1,1)->setText("-12.5");
        snapshot(dialog, "drive-whole");
    });
    check(!segmented.dynamicOptions.considerCableFriction && segmented.dynamicOptions.cableDrives.size()==1
          && segmented.dynamicOptions.robotDynamics["cableDriveSegments"].toArray()==QJsonArray{2},
          "frictionless drive lost its picked span");
    const auto original = segmented.dynamicOptions.cableDrives.front().timeDeltaTable;
    edit(f.model, segmented, [&](QDialog& dialog) {
        auto* friction = find<QCheckBox>(dialog, "driveCableFriction");
        auto* mu = find<QDoubleSpinBox>(dialog, "driveCableFrictionMu");
        auto* preview = find<QWidget>(dialog, "jointPreview");
        QApplication::processEvents();
        const auto picked = preview->grab().toImage();
        friction->click();
        check(friction->isChecked() && friction->isEnabled() && mu->isEnabled(), "enable picked span");
        check(preview->grab().toImage() == picked, "friction must not change the highlighted span");
        mu->setValue(.348125);
        snapshot(dialog, "drive-span");
    });
    check(segmented.dynamicOptions.considerCableFriction && near(segmented.dynamicOptions.cableFrictionMu, .348125)
          && segmented.dynamicOptions.robotDynamics["cableDriveSegments"].toArray() == QJsonArray{2}
          && segmented.dynamicOptions.cableDrives.front().timeDeltaTable == original,
          "friction or span not saved");
    segmented.dynamicOptions.cableFrictionMu = 5.123456789123;
    edit(f.model, segmented, [&](QDialog& dialog) {
        auto* friction = find<QCheckBox>(dialog, "driveCableFriction");
        check(friction->isEnabled() && friction->isChecked(), "friction mode lost on reopen");
        auto* preview = find<QWidget>(dialog, "jointPreview");
        QApplication::processEvents();
        const auto second = preview->grab().toImage();
        friction->click();
        check(!friction->isChecked(), "a single span should allow turning off friction");
        check(preview->grab().toImage() == second, "disabling friction must keep the second span highlighted");
        visit("driveSelectionDialog", [&]{ click(dialog, "addCableDrive"); }, [&](QDialog& picker) {
            auto* targets = find<QTableWidget>(picker, "selectCables");
            find<QListWidget>(picker,"cableGroups")->setCurrentRow(0);
            check(targets->item(target(targets, f.tendon, "2"),0)->checkState()==Qt::Checked,
                  "picked span lost on toggle");
            targets->item(target(targets, f.tendon, "1"), 0)->setCheckState(Qt::Checked);
        });
        check(preview->grab().toImage() != second, "picking another span must move the preview highlight");
    });
    check(!segmented.dynamicOptions.considerCableFriction && segmented.dynamicOptions.cableFrictionMu == 5.123456789123 &&
          segmented.dynamicOptions.robotDynamics["cableDriveSegments"].toArray()==QJsonArray{1}
          && segmented.dynamicOptions.cableDrives.front().timeDeltaTable == original,
          "switching the inlet on a whole cable lost its schedule");
    edit(f.model, segmented, [&](QDialog& dialog) {
        auto* friction = find<QCheckBox>(dialog, "driveCableFriction");
        friction->click();
        visit("driveSelectionDialog", [&]{ click(dialog, "addCableDrive"); }, [&](QDialog& picker) {
            auto* targets = find<QTableWidget>(picker, "selectCables");
            targets->item(target(targets, f.tendon, "2"), 0)->setCheckState(Qt::Checked);
        });
        check(!friction->isEnabled() && friction->isChecked(), "independent spans cannot be collapsed silently");
        click(dialog,"driveRemove");
        check(friction->isEnabled(), "removing the extra span should unlock friction");
    });
}
} // namespace

int main(int argc, char** argv) {
    if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM")) qputenv("QT_QPA_PLATFORM", "offscreen");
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
        const auto fonts = QFontDatabase::applicationFontFamilies(QFontDatabase::addApplicationFont("C:/Windows/Fonts/msyh.ttc"));
        if (!fonts.isEmpty()) app.setFont(QFont(fonts.first(),10));
        QTimer guard;
        QObject::connect(&guard,&QTimer::timeout,[] {
            if (auto* alert = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
                std::cerr << alert->text().toStdString() << std::endl;
                alert->reject();
            }
        });
        guard.start(100);
        const auto shots = app.arguments().value(1);
        if (!shots.isEmpty()) check(QDir().mkpath(shots), "cannot create screenshots directory");
        run(shots);
        std::cout << "Unified cable group and chamber UI tests passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
