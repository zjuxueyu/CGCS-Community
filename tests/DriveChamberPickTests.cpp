// python tests/run_solid_modeling_integration_tests.py --source tests/DriveChamberPickTests.cpp
#include "SceneViewportWidget.h"
#include "dialogs/ActuatorSchedules.h"
#include "dialogs/DriveSelectionDialog.h"
#include "model/GuiModel.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QMouseEvent>
#include <QPushButton>
#include <QStandardPaths>
#include <QSurfaceFormat>
#include <QTableWidget>
#include <QTimer>
#include <cstdlib>
#include <iostream>

namespace {
using Picker = gt::ui::DriveSelectionDialog;
using View = SceneViewportWidget;
namespace m = gt::model;

void check(bool ok, const char* why) {
    if (ok) return;
    std::cerr << "Chamber picker: " << why << std::endl;
    std::_Exit(1); // Errors inside a nested Qt event loop must not wait for input.
}

void makeChamber(m::GuiModel& model, int group, int first, float x) {
    for (auto point : {QVector3D(x,0,0), QVector3D(x+1,0,0), QVector3D(x,1,0), QVector3D(x,0,1)})
        model.addSingleNode("Corner", point, 1.);
    std::vector<int> faces;
    for (auto face : std::vector<std::vector<int>>{{0,2,1},{0,1,3},{0,3,2},{1,2,3}}) {
        for (int& index : face) index += first;
        faces.push_back(model.addMembraneElement("Face",face,1,1000.,0.,.3,{},0.,1000.,1.,0.));
        check(faces.back()>0,"failed to create membrane");
    }
    const int id = model.addInflationLoad(QString("Chamber %1").arg(first),faces,group,
        m::InflationPressureMode::ConstantPressure,2000.,101325.,.02,293.15,1.e-9,
        m::InflationClosureMode::ClosedSurface,false);
    check(id>0,"failed to create inflation load");
}

void pick(QWidget& view, QPointF from, QPointF to) {
    auto mouse = [&](QEvent::Type type,QPointF p,Qt::MouseButton button,Qt::MouseButtons held) {
        QMouseEvent event(type,p,view.mapToGlobal(p.toPoint()),button,held,Qt::NoModifier);
        QApplication::sendEvent(&view,&event);
    };
    mouse(QEvent::MouseButtonPress,from,Qt::LeftButton,Qt::LeftButton);
    if (from!=to) mouse(QEvent::MouseMove,to,Qt::NoButton,Qt::LeftButton);
    mouse(QEvent::MouseButtonRelease,to,Qt::LeftButton,Qt::NoButton);
}

void run() {
    m::GuiModel model;
    const int group=model.addLoadGroup("Pneumatics");
    makeChamber(model,group,1,0.);
    makeChamber(model,group,5,2.);
    gt::analysis::DynamicAnalysisOptions options;
    gt::ui::ActuatorSchedules cables(model,options,false), air(model,options,true);
    check(air.curves.size()==2,"expected two chambers");

    QWidget host;
    host.resize(1160,740);
    QWidget browser(&host);
    browser.setObjectName("leftInfoPanel");
    QWidget search(&browser);
    search.setObjectName("projectSearchEdit");
    browser.setGeometry(0,0,gt::ui::dp(224),host.height());
    browser.hide();
    View view(&host);
    view.setGeometry(host.rect());
    view.setGuiModel(&model);
    view.setViewPreset(View::ViewPreset::Top);
    view.fitView();
    auto settings=view.displayOptions();
    settings.showMembranes=false;
    view.setDisplayOptions(settings);
    host.show();
    QApplication::processEvents();
    for (bool commit : {false,true}) {
        // Verify both a standalone viewport and the normal project-browser layout.
        if (commit) {
            browser.show();
            view.setGeometry(host.rect().adjusted(browser.width(),0,0,0));
            QApplication::processEvents();
        }
        const QRect original=view.geometry();
        Picker picker(&host,model,{},0.,{},cables,air,Picker::Chamber,-1);
        check(!picker.findChild<QWidget*>("driveSelectionPreview"),"unexpected secondary preview");
        for (const char* name : {"addJointDrive","addCableDrive","addAirDrive","addSupportDrive"})
            check(!picker.findChild<QWidget*>(name),"unexpected intermediate drive type controls");
        check(picker.exec()==Picker::MainViewport && !picker.isVisible() && picker.page()==Picker::Chamber,
              "the chamber action must enter viewport picking directly");
        QTimer::singleShot(50,&view,[&] {
            auto* bar=host.findChild<QWidget*>("driveViewportBar");
            check(bar && bar->isVisible() && !picker.isVisible(),"missing viewport picker");
            if (commit) {
                check(bar->parentWidget()==&browser && bar->geometry()==browser.rect(),
                      "picker should overlay only the project browser");
                browser.resize(browser.width(),browser.height()-90);
                check(bar->geometry()==browser.rect() && view.geometry()==original,
                      "resizing the browser did not resize the picker in place");
            } else {
                check(bar->parentWidget()==&view && bar->x()<=gt::ui::dp(12) && bar->y()<=gt::ui::dp(12)
                      && bar->height()<view.height(),"standalone picker must stay compact at top left");
            }
            check(view.pickMode()==View::PickMode::Element && view.displayOptions().showMembranes,
                  "membranes must be visible while picking");
            auto* rows=bar->findChild<QTableWidget*>("selectChambers");
            check(rows && rows->rowCount()==2 && rows->isRowHidden(0) && rows->isRowHidden(1),
                  "unpicked chambers must stay hidden");
            const auto center=view.layerProjectToScreen(QVector3D(.25f,.25f,0.f));
            pick(view,center,center);
            check(picker.checked(Picker::Chamber,0) && !picker.checked(Picker::Chamber,1)
                  && !rows->isRowHidden(0) && rows->isRowHidden(1),"face click chose the wrong chamber");
            pick(view,{1.,1.},{double(view.width()-2),double(view.height()-2)});
            check(picker.checked(Picker::Chamber,0) && picker.checked(Picker::Chamber,1),
                  "box should add both chambers once");
            pick(view,center,center);
            check(!picker.checked(Picker::Chamber,0) && picker.checked(Picker::Chamber,1),
                  "repeated point pick failed to remove only the first chamber");
            auto* done=bar->findChild<QPushButton*>(commit ? "finishDrivePick" : "cancelDrivePick");
            check(done && done->isVisible(),"missing finish/cancel button");
            const auto buttonCenter=done->rect().center();
            check(bar->childAt(done->mapTo(bar,buttonCenter))==done,"picker controls are obscured");
            pick(*done,buttonCenter,buttonCenter);
        });
        picker.pickInViewport();
        check(picker.exec()==(commit ? QDialog::Accepted : QDialog::Rejected),"wrong picker result");
        check(view.pickMode()==View::PickMode::None && !view.displayOptions().showMembranes
              && !view.property("driveSelectionActive").toBool(),"viewport settings were not restored");
        check(!host.findChild<QWidget*>("driveViewportBar") && view.geometry()==original
              && search.isVisible()==commit,"picker changed the workspace layout");
        check(!air.curves[0].enabled && !air.curves[1].enabled,"picker changed the task directly");
        if (commit) check(!picker.checked(Picker::Chamber,0) && picker.checked(Picker::Chamber,1),
                          "returning to the editor lost the selection");
    }
}
}

int main(int argc,char** argv) {
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2,1);
    format.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(format);
    QStandardPaths::setTestModeEnabled(true);
    QApplication app(argc,argv);
    gt::ui::UiScale::instance().initialize(app.primaryScreen());
    QTimer::singleShot(15000,[]{ check(false,"picker timed out"); });
    run();
    std::cout << "Viewport chamber picking passed\n";
    return 0;
}
