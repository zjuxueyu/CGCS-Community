// python tests/run_solid_modeling_integration_tests.py --source tests/DrivenTimelineDialogTests.cpp
// Optional CGCS_TEST_PROJECT inspects an existing support drive without saving it.
#include "MainWindow.h"
#include "SupportGuideExample.h"
#include "dialogs/JointDriveDialog.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QCheckBox>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QJsonArray>
#include <QLabel>
#include <QMessageBox>
#include <QPixmap>
#include <QPushButton>
#include <QSettings>
#include <QSlider>
#include <QSpinBox>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {
using Task = gt::analysis::AnalysisTask;
using Model = gt::model::GuiModel;

void expect(bool ok, const QString& name) {
    if (ok) return;
    std::cerr << "Drive timeline: " << qPrintable(name) << std::endl;
    std::_Exit(1);
}

template<class T> T* field(QWidget* dialog, const char* id) {
    auto* control = dialog->findChild<T*>(id);
    expect(control, id);
    return control;
}

void rejectInvalid(QDialog* dialog, QPushButton* ok, const QString& why) {
    bool warned = false;
    QTimer::singleShot(50, dialog, [&] {
        auto* message = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        expect(message && !message->text().isEmpty(), why);
        warned = true;
        message->accept();
    });
    ok->click();
    expect(warned && dialog->isVisible(), why);
}

enum class Phase { ToDynamic, ToStatic, RestoreDynamic, Inspect };

void edit(MainWindow& window, const Model& model, Task& task, Phase phase, const QString& capture = {}) {
    const auto original = task.drivenOptions;
    const auto& saved = original.dynamicDrive;
    const bool timed = saved.value("enabled").toBool();
    bool visited = false, settings = false;
    QTimer poll;
    QObject::connect(&poll, &QTimer::timeout, [&] {
        auto* d = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!d) return;
        if (auto* msg = qobject_cast<QMessageBox*>(d)) expect(false, msg->text());
        expect(d->objectName() == "jointDriveDialog", "Expected the unified drive editor");
        auto* dynamic = field<QCheckBox>(d, "driveDynamics");
        auto* duration = field<QDoubleSpinBox>(d, "driveDuration");
        auto* ms = field<QDoubleSpinBox>(d, "driveStepMs");
        auto* steps = field<QSpinBox>(d, "driveStepCount");
        auto* subdivision = field<QCheckBox>(d, "driveAutoSteps");
        auto* mu = field<QDoubleSpinBox>(d, "driveFriction");
        auto* velocity = field<QDoubleSpinBox>(d, "frictionRegularizationVelocity");
        auto* time = field<QSlider>(d, "jointTime");
        auto* method = field<QLabel>(d, "driveMethod");
        auto* axes = field<QTableWidget>(d, "jointAxes");
        auto* points = field<QTableWidget>(d, "jointPoints");
        auto* ok = field<QPushButton>(d, "driveAccept");
        const auto shot = [&] {
            if (!capture.isEmpty()) expect(d->grab().save(capture), "Cannot save timeline screenshot");
        };
        if (!visited) {
            visited = true;
            expect(dynamic->isChecked() == timed && duration->isVisible() == timed
                   && ms->isVisible() == timed && steps->isVisible() != timed
                   && subdivision->isVisible() == timed, "Wrong visible time controls");
            expect(steps->value() == original.stepCount
                   && std::abs(duration->value() - saved.value("duration").toDouble(1.)) < 1.e-9
                   && std::abs(ms->value() - 1000. * saved.value("timeStep").toDouble(.001)) < 1.e-8
                   && subdivision->isChecked() == saved.value("autoContactTimeStep").toBool(true)
                   && std::abs(mu->value() - saved.value("frictionMu").toDouble()) < 1.e-6,
                   "Saved timeline and contact parameters");
            int active = 0;
            for (int i = 0; i < axes->rowCount(); ++i) {
                if (axes->isRowHidden(i)) continue;
                ++active;
                expect(axes->item(i, 0)->data(Qt::UserRole + 1).toString() == "support", "Unexpected drive type");
            }
            expect(active > 0 && ok->isEnabled(), "Missing active support");
            if (phase == Phase::Inspect) {
                shot();
                dynamic->click();
                steps->setValue(47);
                d->reject();
                return;
            }
            expect(active == 1 && points->rowCount() == 2 && points->columnCount() == 2,
                   "Expected one support direction and two knots");
            const int count = original.stepCount;
            expect(points->item(0,0)->text().toDouble() == (timed ? 0. : 1.)
                   && points->item(1,0)->text().toDouble() == (timed ? .75 : double(count))
                   && points->item(1,1)->text().toDouble() == (phase == Phase::ToDynamic ? 140. : 120.),
                   "Support curve must display steps or seconds, and displacement in mm");
            if (!timed) expect(time->maximum() == count, "Static preview does not use the selected steps");
            dynamic->click();
            expect(ms->isVisible() != timed && duration->isVisible() != timed
                   && velocity->isEnabled() != timed
                   && subdivision->isVisible() != timed && steps->isVisible() == timed,
                   "Time controls did not switch with the integration method");
            if (phase == Phase::ToStatic) {
                steps->setValue(151);
                expect(time->maximum() == 151 && method->text().contains("151")
                       && points->item(1,0)->text().toDouble() == 151.,
                       "Resampling did not update the support timeline");
                ok->click();
                return;
            }
            // The first static state is step 1. Dynamic supports start from rest at t=0.
            points->item(0,0)->setText("0");
            if (phase == Phase::RestoreDynamic) {
                expect(!subdivision->isChecked() && ms->value() == .25 && mu->value() == .47 && velocity->value() == .0025,
                       "Switching through statics lost the saved time step or contact settings");
                subdivision->click();
                ok->click();
                return;
            }
            expect(subdivision->isChecked() && mu->isEnabled() && mu->minimum() == 0. && mu->maximum() == 10.,
                   "Contact controls unavailable for the support fixture");
            subdivision->click();
            mu->setValue(.47);
            velocity->setValue(.0025);
            duration->setValue(.75);
            points->item(1,0)->setText("0.75");
            points->item(1,1)->setText("120");
            ms->setValue(900.);
            rejectInvalid(d, ok, "Step larger than duration must be rejected");
            ms->setValue(.25);
            points->item(0,1)->setText("1");
            rejectInvalid(d, ok, "Nonzero initial support displacement must be rejected");
            points->item(0,1)->setText("0");
            expect(method->text().contains("3000"), "Expected 3000 integration steps");
            time->setValue(time->maximum());
            shot();
            field<QPushButton>(d, "jointDynamics")->click();
            return;
        }
        expect(settings && phase == Phase::ToDynamic && dynamic->isChecked()
               && points->item(1,1)->text().toDouble() == 120. && time->value() == time->maximum(),
               "Returning from advanced settings lost the curve or preview time");
        ok->click();
    });
    poll.start(100);
    const bool accepted = gt::ui::editDynamicTask(&window, model, task, [&](Task& draft) {
        // Exercise the settings handoff, including fields absent from the compact editor.
        auto& o = draft.dynamicOptions;
        const auto supports = o.robotDynamics.value("supportDrives").toArray();
        expect(!settings && phase == Phase::ToDynamic && !o.robotDynamics.value("quasiStatic").toBool()
               && o.totalTime == .75 && std::abs(o.timeStep - .00025) < 1.e-12 && !o.autoContactTimeStep
               && supports.size() == 1 && supports.first().toObject().value("axis") == "Z",
               "Advanced settings did not receive the edited Z support and SI timeline");
        settings = true;
        o.outputEveryNSteps = 5;
        o.rayleighAlphaM = 2.5;
        o.contactStiffness = 145000.;
        o.contactDampingRatio = .38;
        return true;
    });
    poll.stop();
    expect(visited && accepted == (phase != Phase::Inspect) && settings == (phase == Phase::ToDynamic),
           "Unexpected result of drive edit");
    const auto& o = task.drivenOptions;
    expect(task.typeKey == "drivensimulation" && o.driverMode == "support"
           && o.globalFrictionMu == original.globalFrictionMu
           && o.returnToStart == original.returnToStart && o.contactOptions == original.contactOptions
           && o.frictionMode == original.frictionMode && o.drivenSupportRanges.size() == original.drivenSupportRanges.size(),
           "Lost the engineering task, return path, contact pairs or pulley");
    if (!accepted) {
        expect(o.stepCount == original.stepCount && o.dynamicDrive == saved, "Cancel changed the saved timeline");
        return;
    }
    const auto& p = o.dynamicDrive;
    expect(p.value("enabled").toBool() == (phase != Phase::ToStatic)
           && p.value("autoContactTimeStep").toBool(true) == (phase == Phase::RestoreDynamic)
           && p.value("frictionMu") == .47 && p.value("frictionRegularizationVelocity") == .0025
           && p.value("contactStiffness") == 145000. && p.value("contactDampingRatio") == .38
           && p.value("duration") == .75
           && std::abs(p.value("timeStep").toDouble() - .00025) < 1.e-12
           && p.value("outputEveryNSteps") == 5 && p.value("massDamping") == 2.5 && p.value("smooth") == false,
           "Lost the SI time grid, solver or independent contact settings");
    const auto& r = o.drivenSupportRanges.front();
    expect(o.stepCount == (phase == Phase::ToDynamic ? 101 : 151)
           && r.constraintId == original.drivenSupportRanges.front().constraintId
           && r.startStep == 1 && r.endStep == o.stepCount && std::abs(r.displacement[2] - .12) < 1.e-12,
           "Incorrect support displacement or step range");
}

void run(const QTemporaryDir& tmp, const QString& capture) {
    gt::io::ProjectWorkspace ws;
    const auto file = qEnvironmentVariable("CGCS_TEST_PROJECT");
    QString error;
    MainWindow window;
    window.resize(1410, 890);
    window.show();
    if (!file.isEmpty()) {
        expect(gt::io::ProjectFileService::loadProjectWorkspace(file, ws, &error), error);
        auto& tasks = ws.analysisTaskState.tasks;
        const auto it = std::find_if(tasks.begin(), tasks.end(), [](const auto& t) {
            return t.typeKey == "drivensimulation" && t.drivenOptions.driverMode == "support";
        });
        expect(it != tasks.end(), "CGCS_TEST_PROJECT has no stepped support task");
        edit(window, ws.modellingModel, *it, Phase::Inspect, capture);
        return;
    }
    auto task = makeGuideTask(ws.modellingModel, 101);
    task.drivenOptions.globalFrictionMu = .123456789123;
    expect(task.drivenOptions.contactOptions.value("surfaceContacts").toArray().size() == 4,
           "Expected four surface pairs in the guide fixture");
    ws.analysisTaskState.tasks.append(task);
    for (const auto phase : {Phase::ToDynamic, Phase::ToStatic, Phase::RestoreDynamic}) {
        auto& current = ws.analysisTaskState.tasks.front();
        edit(window, ws.modellingModel, current, phase, phase == Phase::ToDynamic ? capture : QString{});
        const auto state = current.drivenOptions.dynamicDrive;
        const auto saved = tmp.filePath(QString("timeline-%1.cgcs").arg(int(phase)));
        expect(gt::io::ProjectFileService::saveProjectWorkspace(saved, ws, &error), error);
        ws = {};
        expect(gt::io::ProjectFileService::loadProjectWorkspace(saved, ws, &error), error);
        expect(!ws.analysisTaskState.tasks.isEmpty()
               && ws.analysisTaskState.tasks.front().drivenOptions.dynamicDrive == state
               && ws.analysisTaskState.tasks.front().drivenOptions.contactOptions == task.drivenOptions.contactOptions,
               "Project round trip changed the timeline, surface pairs or pulley");
    }
    edit(window, ws.modellingModel, ws.analysisTaskState.tasks.front(), Phase::Inspect);
}
} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTemporaryDir tmp;
    expect(tmp.isValid(), "Temporary directory");
    app.setOrganizationName("CgcsDriveChecks");
    app.setApplicationName("Timeline");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, tmp.path());
    app.setStyle("Fusion");
    auto& ui = gt::ui::UiScale::instance();
    ui.initialize();
    ui.applyApplicationFont();
    app.setStyleSheet(ui.globalStyleSheet());
    QString capture = qEnvironmentVariable("CGCS_TIME_CAPTURE");
    if (capture.isEmpty() && argc > 1) {
        const auto path = QString::fromLocal8Bit(argv[1]);
        expect(QDir().mkpath(path), "Screenshot directory");
        capture = QDir(path).filePath("drive-timeline.png");
    }
    QTimer::singleShot(45000, [] { expect(false, "Timed out testing drive timeline"); });
    run(tmp, capture);
    std::cout << "PASS unified drive timeline" << std::endl;
    return 0;
}
