// tests/run_solid_modeling_integration_tests.py --source tests/DrivenTimelineDialogTests.cpp
// Optional CGCS_TEST_PROJECT selects a Z support task. Timed inputs check the saved timeline.
#include "MainWindow.h"
#include "SupportGuideExample.h"
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QPalette>
#include <QSettings>
#include <QSpinBox>
#include <QTemporaryDir>
#include <QTimer>
#include <cstdlib>
#include <cmath>
#include <iostream>

namespace {
using Task=gt::analysis::AnalysisTask;
template<class Tag,typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
struct Edit { using type=bool (MainWindow::*)(Task&); friend type member(Edit); };
struct Workspace { using type=void (MainWindow::*)(int); friend type member(Workspace); };
template struct Access<Edit,&MainWindow::editDrivenSimulationTask>;
template struct Access<Workspace,&MainWindow::handleWorkspaceTabChanged>;

void expect(bool ok,const QString& name) {
    if(!ok) {std::cerr<<name.toStdString()<<std::endl;std::_Exit(1);}
}

template<class T> T* field(QWidget* dialog,const char* id) {
    auto* control=dialog->findChild<T*>(id);
    expect(control!=nullptr,id);
    return control;
}

void edit(MainWindow& window, Task& task, int phase) {
    const auto pairs=task.drivenOptions.contactOptions.value("surfaceContacts");
    bool visited=false;
    QTimer::singleShot(120,&window,[&] {
        auto* d=window.findChild<DrivenSimulationTaskDialog*>();
        expect(d && d->isVisible(),"Main-window drive editor");
        auto* enable=field<QCheckBox>(d,"drivenDynamic");
        auto* smooth=field<QCheckBox>(d,"drivenSmooth");
        auto* duration=field<QDoubleSpinBox>(d,"drivenDuration");
        auto* dt=field<QDoubleSpinBox>(d,"drivenTimeStepMs");
        auto* subdivide=field<QCheckBox>(d,"drivenAutoContactTimeStep");
        auto* every=field<QSpinBox>(d,"drivenOutputEvery");
        auto* alpha=field<QDoubleSpinBox>(d,"drivenMassDamping");
        auto* contactMu=field<QDoubleSpinBox>(d,"drivenContactFriction");
        auto* back=field<QCheckBox>(d,"drivenReturnToStart");
        auto* time=field<QLabel>(d,"drivenTimeSummary");
        auto* ok=d->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok);
        if (phase<0) {
            const auto& data=task.drivenOptions.dynamicDrive;
            expect(enable->isChecked() && duration->isVisible() &&
                   std::abs(duration->value()-data["duration"].toDouble(1.))<1.e-9 &&
                   std::abs(dt->value()-1000.*data["timeStep"].toDouble(.001))<1.e-8 &&
                   subdivide->isVisible() && subdivide->isChecked()==data["autoContactTimeStep"].toBool(true) &&
                   every->value()==data["outputEveryNSteps"].toInt(1) &&
                   std::abs(alpha->value()-data["massDamping"].toDouble())<1.e-9 &&
                   std::abs(contactMu->value()-data["frictionMu"].toDouble())<1.e-9 &&
                   smooth->isChecked()==data["smooth"].toBool(true),"Saved drive timeline");
            if(qEnvironmentVariableIsSet("CGCS_TIME_CAPTURE"))
                expect(d->grab().save(qEnvironmentVariable("CGCS_TIME_CAPTURE")),"Save project timeline");
            visited=true;
            d->reject();
            return;
        }
        if (phase==0) {
            expect(!enable->isChecked() && !smooth->isVisible() && !duration->isVisible() &&
                   !subdivide->isVisible() && !contactMu->isVisible(),"Default quasi-static");
            enable->click();
            QApplication::processEvents();
            expect(duration->isVisible() && smooth->isVisible() && smooth->isChecked() &&
                   duration->value()==1. && dt->value()==1. && every->value()==1 && alpha->value()==0.,
                   "Default timing and units");
            expect(subdivide->isVisible() && subdivide->isChecked() &&
                   subdivide->geometry().left()>dt->geometry().right() &&
                   subdivide->geometry().intersects(QRect(subdivide->x(),dt->y(),subdivide->width(),dt->height())),
                   "Automatic subdivision beside time step");
            const auto before=time->toolTip();
            subdivide->click();
            expect(time->toolTip()!=before && dt->value()==1. && every->value()==1,
                   "Step summary reflects subdivision without changing the input timeline");
            expect(contactMu->isVisible() && contactMu->value()==0. && contactMu->minimum()==0. &&
                   contactMu->maximum()==10.,"Independent dynamic contact friction");
            contactMu->setValue(.47);
            duration->setValue(.75);
            dt->setValue(.25);
            every->setValue(5);
            alpha->setValue(2.5);
            expect(time->text().contains("1.5 s"),"Full cycle duration");
            back->click();
            expect(time->text().contains("0.75 s"),"Outward-only duration");
            back->click();
            QApplication::processEvents();
            if (qEnvironmentVariableIsSet("CGCS_TIME_CAPTURE"))
                expect(d->grab().save(qEnvironmentVariable("CGCS_TIME_CAPTURE")),"Save timeline");
            smooth->click();
            dt->setValue(900.);
            bool warned=false;
            QTimer::singleShot(80,d,[&] {
                auto* message=qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
                expect(message!=nullptr,"Reject step larger than duration");
                warned=true;
                message->accept();
            });
            ok->click();
            expect(warned && d->isVisible(),"Keep invalid editor open");
            dt->setValue(.25);
        } else {
            expect(enable->isChecked()==(phase==1) && duration->isVisible()==(phase==1),"Reopen activation");
            expect(!subdivide->isChecked() && !smooth->isChecked() && duration->value()==.75 && dt->value()==.25 &&
                   every->value()==5 && alpha->value()==2.5 && contactMu->value()==.47 &&
                   back->isChecked(),"Recover timing");
            enable->click();
            expect(duration->isVisible()==(phase!=1) && subdivide->isVisible()==(phase!=1),"Toggle timeline");
            if (phase==2) subdivide->click();
        }
        visited=true;
        ok->click();
    });
    const bool accepted=(window.*member(Edit{}))(task);
    if(phase<0) {
        expect(!accepted && visited,"Inspect existing timeline and cancel");
        return;
    }
    expect(accepted && visited,"Commit edited settings");
    const auto& p=task.drivenOptions.dynamicDrive;
    expect(p["autoContactTimeStep"]==(phase==2),"Save automatic contact subdivision");
    expect(p["frictionMu"]==.47 && task.drivenOptions.frictionMode=="disabled",
           "Save dynamic friction independently of cable slip");
    expect(p["enabled"].toBool()==(phase!=1) && p["duration"]==.75 && p["timeStep"]==.00025 &&
           p["outputEveryNSteps"]==5 && p["massDamping"]==2.5 && p["smooth"]==false,"Store SI units");
    expect(task.drivenOptions.returnToStart && task.drivenOptions.drivenSupportRanges.size()==1 &&
           task.drivenOptions.contactOptions.value("surfaceContacts")==pairs,
           "Keep existing support and contact data");
}

void run(const QTemporaryDir& tmp) {
    gt::io::ProjectWorkspace ws;
    QString file=qEnvironmentVariable("CGCS_TEST_PROJECT"),error;
    if(file.isEmpty()) {
        ws.analysisTaskState.tasks.append(makeGuideTask(ws.modellingModel,101));
        expect(ws.analysisTaskState.tasks[0].drivenOptions.contactOptions.value("surfaceContacts").toArray().size()==4,
               "Four finite surface pairs in support fixture");
        file=tmp.filePath("input.cgcs");
        expect(gt::io::ProjectFileService::saveProjectWorkspace(file,ws,&error),error);
    } else {
        expect(gt::io::ProjectFileService::loadProjectWorkspace(file,ws,&error),error);
    }
    MainWindow window;
    expect(window.loadProjectFromPath(file,&error),error);
    (window.*member(Workspace{}))(2);
    window.resize(1410,890);
    window.show();
    QApplication::processEvents();
    if(ws.analysisTaskState.tasks[0].drivenOptions.dynamicDrive["enabled"].toBool()) {
        edit(window,ws.analysisTaskState.tasks[0],-1);
        return;
    }
    for(int phase=0;phase<3;++phase) {
        edit(window,ws.analysisTaskState.tasks[0],phase);
        const auto state=ws.analysisTaskState.tasks[0].drivenOptions.dynamicDrive;
        file=tmp.filePath(QString("drive-%1.cgcs").arg(phase));
        expect(gt::io::ProjectFileService::saveProjectWorkspace(file,ws,&error),error);
        ws={};
        expect(gt::io::ProjectFileService::loadProjectWorkspace(file,ws,&error),error);
        expect(ws.analysisTaskState.tasks[0].drivenOptions.dynamicDrive==state,"Persist complete timeline");
    }
}
}

int main(int argc,char**argv) {
    QApplication app(argc,argv);
    QTemporaryDir tmp;
    expect(tmp.isValid(),"Temporary directory");
    app.setOrganizationName("CgcsDriveChecks");
    app.setApplicationName("Timeline");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,tmp.path());
    QApplication::setStyle("Fusion");
    QPalette colors;
    colors.setColor(QPalette::Window,QColor("#1e242b"));
    colors.setColor(QPalette::WindowText,QColor("#d5dde5"));
    colors.setColor(QPalette::Base,QColor("#1c2127"));
    colors.setColor(QPalette::Text,QColor("#c9d3dc"));
    colors.setColor(QPalette::Button,QColor("#262d35"));
    colors.setColor(QPalette::ButtonText,QColor("#d5dde5"));
    colors.setColor(QPalette::Highlight,QColor("#2f6fed"));
    colors.setColor(QPalette::Disabled,QPalette::Text,QColor("#5c6873"));
    app.setPalette(colors);
    auto& ui=gt::ui::UiScale::instance();
    ui.initialize();
    ui.applyApplicationFont();
    app.setStyleSheet(ui.globalStyleSheet());
    QTimer::singleShot(45000,[]{expect(false,"Timed out testing drive timeline");});
    run(tmp);
    std::cout<<"PASS drive timeline editor"<<std::endl;
    return 0;
}
