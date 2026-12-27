// python tests/run_solid_modeling_integration_tests.py --source tests/PlaybackCurveTests.cpp
#include "analysis/AnalysisTaskTypes.h"
#include "dialogs/DynamicResponseCurveDialog.h"
#include "postprocessing/PlaybackCurve.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QComboBox>
#include <QHBoxLayout>
#include <QImage>
#include <QJsonArray>
#include <QMenu>
#include <QPushButton>
#include <QTimer>
#include <QToolButton>

#include <cstdlib>
#include <iostream>

namespace {
void require(bool ok, const char* message) {
    if (ok) return;
    std::cerr << "FAIL " << message << std::endl;
    std::_Exit(1);
}

void exercise(const QString& capture) {
    using namespace gt::ui;
    gt::analysis::AnalysisTask task;
    task.id=42;
    task.hasResult=true;
    task.typeKey="dynamic";
    for (int i=0; i<5; ++i) {
        auto& frame=task.staticResult.steps.emplace_back();
        frame.index=i+1;
        frame.loadFactor=.025*i*i;
        frame.success=true;
        auto& step=task.dynamicResult.steps.emplace_back();
        step.time=frame.loadFactor;
        step.kineticEnergy=2.*i;
    }
    auto curve=overviewCurve(task);
    require(curve.points.size()==5 && curve.sample(2,.5)==QPointF(.1625,5.),"Energy at interpolated time");
    require(!PlaybackCurve::valid(curve.sample(-1)) && !PlaybackCurve::valid(curve.sample(5)),"Invalid frame bounds");

    DynamicResponseCurveDialog dialog;
    dialog.setResult(&task.dynamicResult);
    auto* quantity=dialog.findChild<QComboBox*>("dynamicQuantity");
    require(quantity && quantity->findData("kinetic_energy")>=0,"Kinetic energy selector");
    quantity->setCurrentIndex(quantity->findData("kinetic_energy"));
    auto* pin=dialog.findChild<QPushButton*>("pinPlaybackCurve");
    require(pin && pin->isEnabled(),"Dynamic pin");
    QTimer::singleShot(0,pin,&QPushButton::click);
    require(dialog.exec()==QDialog::Accepted && dialog.playbackCurve().points==curve.points,"Pin dynamic dialog");

    QWidget host;
    host.resize(1220,780);
    QWidget panel(&host);
    panel.setGeometry(12,724,690,44);
    new QHBoxLayout(&panel);
    host.show();
    QApplication::processEvents();
    const auto refresh=[&](int frame,double fraction) {
        syncPlaybackCurve(&panel,&task,frame,fraction,[&](CurveSelection mode){
            require(mode==CurveSelection::Overview,"Unexpected default");
            pinPlaybackCurve(&panel,nullptr,task.id,overviewCurve(task));
        });
        QApplication::processEvents();
    };
    refresh(0,0.);
    auto* toggle=panel.findChild<QToolButton*>("viewportCurveButton");
    auto* overlay=host.findChild<QWidget*>("viewportPlaybackCurve");
    require(toggle && overlay && !toggle->isChecked() && overlay->isHidden(),"Off initially");
    toggle->click();
    refresh(2,.5);
    require(overlay->isVisible() && overlay->property("sample").toPointF()==curve.sample(2,.5),"Interpolated frame");
    QImage image(1280,720,QImage::Format_ARGB32_Premultiplied);
    image.fill(QColor("#172230"));
    const auto clean=image;
    paintPlaybackCurve(&panel,image);
    require(clean!=image,"Visible chart rendered in export");
    if (!capture.isEmpty()) require(image.save(capture),"Capture");
    refresh(4,0.);
    auto last=clean;
    paintPlaybackCurve(&panel,last);
    require(last!=image,"Export follows playback");

    const auto state=playbackCurveState(&panel);
    require(state.value("visible").toBool() && state.value("sampleValid").toBool() &&
            state.value("frame").toInt()==5 && state.value("y").toDouble()==8., "Frame status");
    hidePlaybackCurve(&panel);
    require(!playbackCurveState(&panel).value("visible").toBool(),"Programmatic disable");
    using A=QJsonArray;
    task.staticResult.steps[1].success=false;
    const QJsonObject packed{{"columns",A{"u (mm)","F (N)","t (s)","Frame"}},
                             {"rows", A{A{0.,0.,0.,1},A{2.,13.,.1,3},A{1.,3.,.225,4},A{0.,-1.,.4,5}}}};
    auto mapped=forcePlaybackCurve(task,packed);
    require(mapped.points.size()==5 && !PlaybackCurve::valid(mapped.sample(1)) &&
            mapped.sample(2)==QPointF(2.,13.) && mapped.sample(3)==QPointF(1.,3.),"Success-only row mapping");
    require(swapPlaybackAxis(mapped) && mapped.sample(3)==QPointF(.225,3.),"Programmatic axis swap");
    task.staticResult.steps[1].success=true;
    require(forcePlaybackCurve(task,packed).points.isEmpty(),"Mismatched saved rows rejected");
    PlaybackCurve loop{"Force vs travel","u (mm)","F (N)"};
    loop.points << QPointF(0,0) << QPointF(1,9) << QPointF(2,13) << QPointF(1,3) << QPointF(0,-1);
    loop.alternateLabel="Time (s)";
    loop.alternateX={0.,.025,.1,.225,.4};
    pinPlaybackCurve(&panel,nullptr,task.id,loop);
    for (int i:{0,1,2,3,4,3,2,1,0}) {
        refresh(i,0.);
        require(overlay->property("resultFrame").toInt()==i &&
                overlay->property("sample").toPointF()==loop.points.at(i),"Reversal retains branch");
    }
    refresh(3,0.);
    auto* menuButton=overlay->findChild<QToolButton*>("playbackCurveMenu");
    require(menuButton && menuButton->menu(),"Curve menu");
    auto* menu=menuButton->menu();
    menu->popup(host.mapToGlobal(QPoint(10,10)));
    QApplication::processEvents();
    auto* swap=menu->findChild<QAction*>("playbackSwapAxis");
    require(swap!=nullptr,"Alternate time axis");
    menu->close();
    swap->trigger();
    require(overlay->property("sample").toPointF()==QPointF(.225,3),"Force vs time, same result row");
    loop.points[2]=PlaybackCurve::missing();
    pinPlaybackCurve(&panel,nullptr,task.id,loop);
    refresh(2,0.);
    require(!overlay->property("sampleValid").toBool(),"Missing frame is not replaced by a neighbor");
    refresh(3,0.);
    require(overlay->property("sample").toPointF()==QPointF(1,3),"Missing frame does not shift later samples");
    host.resize(600,400);
    QApplication::processEvents();
    require(host.rect().contains(overlay->geometry()),"Responsive position");
    ++task.id;
    refresh(0,0.);
    require(overlay->isHidden() && !toggle->isChecked(),"Task replacement clears curve");
    toggle->click();
    syncPlaybackCurve(&panel,nullptr,-1,0.,{});
    require(overlay->isHidden() && !toggle->isChecked(),"Stopping result preview clears curve");
    auto empty=clean;
    paintPlaybackCurve(&panel,empty);
    require(empty==clean,"Disabled chart is absent in export");
}
} // namespace

int main(int argc,char** argv) {
    QApplication app(argc,argv);
    gt::ui::UiScale::instance().initialize();
    QTimer::singleShot(30000,[]{ require(false,"Timed out"); });
    exercise(qEnvironmentVariable("CGCS_CHART_CAPTURE"));
    std::cout << "PASS dynamic dialog, time interpolation, loop reversal, missing frame, resize, export and cleanup" << std::endl;
}
