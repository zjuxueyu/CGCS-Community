// python tests/run_solid_modeling_integration_tests.py --source tests/DriveJointPickTests.cpp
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
#include <algorithm>
#include <cstdlib>
#include <iostream>

namespace {
using Picker = gt::ui::DriveSelectionDialog;
using View = SceneViewportWidget;
using gt::rendering::RenderMode;
namespace m = gt::model;

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
struct Markers {
    using type = QVector<View::PreviewMarker> View::*;
    friend type member(Markers);
};
template struct Access<Markers, &View::previewMarkers_>;

void check(bool ok, const char* why) {
    if (ok) return;
    std::cerr << "Joint picker: " << why << std::endl;
    std::_Exit(1);
}

void click(QWidget& widget, const QPointF& p) {
    const auto global = widget.mapToGlobal(p);
    QMouseEvent press(QEvent::MouseButtonPress, p, global, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent release(QEvent::MouseButtonRelease, p, global, Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(&widget, &press);
    QApplication::sendEvent(&widget, &release);
}

void run() {
    // A single-axis hinge on the right, a two-axis cylindrical joint on the left.
    m::GuiModel model;
    std::vector<m::GeneralizedNode> bodies(4);
    int site = 0;
    for (int i = 0; i < 4; ++i) {
        auto& body = bodies[i];
        body.id = i + 1;
        body.name = QString::number(body.id);
        body.kind = "Rigid body";
        body.mass = 1.f;
        const float x = i < 2 ? 1.f : -1.f;
        for (const auto& p : {QVector3D(x,0,0), QVector3D(x,1,0), QVector3D(x + (i%2 ? .4f : -.4f),0,0)}) {
            auto& node = body.subnodes.emplace_back();
            node.id = ++site;
            node.name = QString::number(site);
            node.localCoord = p;
            node.preciseLocalCoord = gt::math::Vector3(p.x(), p.y(), p.z());
        }
    }
    model.replaceData(bodies, {}, {}, {}, {}, {}, {});
    const int hinge = model.addRevoluteConstraint("Pitch", {1,2,4,5});
    const int cylinder = model.addCylindricalConstraint("Slide", {7,8,10,11});
    check(hinge > 0 && cylinder > 0, "invalid joint fixture");
    // Share a node with the hinge, as the fixed guide does with the hand's lifting joint.
    const int guide=model.addSupportConstraint("Guide",1,{true,true,true},{1,0,0},{true,true,true});
    const int roller=model.addSupportConstraint("Roller",7,{false,false,true},{-1,0,0});
    const int pin=model.addSupportConstraint("Pinned",9,{true,true,true},{-1.4f,0,0});
    model.addSupportConstraint("Rotation only",6,{false,false,false},{1.4f,0,0},{true,true,true});
    const std::vector<gt::ui::JointChoice> choices{
        {hinge, "rotation", "Pitch rotation", false},
        {cylinder, "rotation", "Cylinder rotation", true},
        {cylinder, "translation", "Cylinder translation", false}};
    gt::analysis::DynamicAnalysisOptions options;
    gt::ui::ActuatorSchedules cables(model, options, false), air(model, options, true);

    QWidget host;
    host.resize(1160, 740);
    QWidget sidebar(&host);
    sidebar.setObjectName("leftInfoPanel");
    sidebar.setGeometry(0, 0, gt::ui::dp(230), host.height());
    QWidget search(&sidebar);
    search.setObjectName("projectSearchEdit");
    View view(&host);
    view.setGeometry(host.rect().adjusted(sidebar.width(), 0, 0, 0));
    view.setGuiModel(&model);
    view.setViewPreset(View::ViewPreset::Top);
    view.fitView();
    auto render = view.renderSettings();
    render.mode = RenderMode::Wireframe;
    view.setRenderSettings(render);
    auto display = view.displayOptions();
    display.showSolidEdges = display.showConstraints = false;
    view.setDisplayOptions(display);
    host.show();
    QApplication::processEvents();
    const auto camera=view.cameraState();
    const auto& markers = view.*member(Markers{});
    const auto highlighted = [&](int pin) {
        return std::any_of(markers.begin(), markers.end(), [pin](const auto& m) { return m.subnodeId == pin; });
    };
    int lastPicked = 0;
    QObject::connect(&view, &View::constraintPicked, &host, [&](int id) { lastPicked = id; });
    for (bool commit : {false, true}) {
        Picker picker(&host, model, {}, 0., choices, cables, air, Picker::Joint, -1);
        QTimer::singleShot(0, &picker, [&] {
            check(!picker.isVisible(), "joint picking unexpectedly opened a type chooser");
        });
        check(picker.exec() == Picker::MainViewport, "joint action did not enter the main view directly");
        QTimer::singleShot(60, &view, [&] {
            auto* bar = host.findChild<QWidget*>("driveViewportBar");
            check(bar && bar->isVisible() && !picker.isVisible(), "missing viewport picker");
            check(view.pickMode() == View::PickMode::Constraint && view.displayOptions().showConstraints
                      && !view.displayOptions().showNodes && view.displayOptions().showSolidEdges && view.renderSettings().mode == RenderMode::Engineering,
                  "joint picking must show constraints and engineering edges");
            auto* rows = bar->findChild<QTableWidget*>("selectJoints");
            check(rows && rows->isVisible() && rows->rowCount() == 3, "wrong joint axis list");
            const auto checkRows = [&](bool a, bool b, bool c) {
                const bool expected[] = {a,b,c};
                for (int i = 0; i < 3; ++i) {
                    const auto* item = rows->item(i, 0);
                    check(item && !rows->isRowHidden(i) && item->data(Qt::UserRole).toInt() == choices[i].id
                              && item->data(Qt::UserRole+1).toString() == choices[i].axis,
                          "joint axis missing or hidden");
                    check(picker.checked(Picker::Joint, i) == expected[i]
                              && (item->checkState() == Qt::Checked) == expected[i], "wrong checked joint axes");
                }
            };
            checkRows(false, true, false);
            const auto cell = rows->visualItemRect(rows->item(2, 0));
            check(rows->viewport()->rect().contains(cell.center()), "cannot reach joint text");
            click(*rows->viewport(), cell.center());
            checkRows(false, true, true);
            check(rows->currentRow() == 2 && highlighted(7), "row click did not highlight the cylindrical joint");
            click(*rows->viewport(), QPoint(cell.right()-8, cell.center().y()));
            checkRows(false, true, false);

            auto* clear = rows->parentWidget()->findChild<QPushButton*>("selectNone");
            check(clear && clear->isVisible(), "missing clear button");
            click(*clear, clear->rect().center());
            checkRows(false, false, false);
            check(markers.isEmpty(), "clear left stale joint highlights");
            // Focusing an unchecked row should preview it without activating a drive.
            rows->setCurrentCell(2, 0);
            checkRows(false, false, false);
            check(highlighted(7) && !highlighted(1), "current row did not preview the unselected joint");

            const auto point = view.layerProjectToScreen(QVector3D(1.f, .5f, 0.f));
            check(view.rect().contains(point.toPoint()), "hinge outside view");
            for (bool selected : {true, false, true}) {
                lastPicked = 0;
                click(view, point);
                check(lastPicked == hinge, "viewport click missed hinge");
                checkRows(selected, false, false);
                if (selected)
                    check(rows->currentRow() == 0 && highlighted(1) && !highlighted(7),
                          "viewport did not focus and highlight the hinge row");
                else check(markers.isEmpty(), "deselect left the hinge highlighted");
            }
            auto* done = bar->findChild<QPushButton*>(commit ? "finishDrivePick" : "cancelDrivePick");
            check(done && done->isVisible(), "missing finish/cancel action");
            click(*done, done->rect().center());
        });
        picker.pickInViewport();
        check(picker.exec() == (commit ? QDialog::Accepted : QDialog::Rejected), "wrong picker result");
        check(view.pickMode() == View::PickMode::None && view.renderSettings() == render
                  && !view.displayOptions().showSolidEdges && !view.displayOptions().showConstraints
                  && view.displayOptions().showNodes==display.showNodes && view.cameraState()==camera
                  && markers.isEmpty() && !view.property("driveSelectionActive").toBool(),
              "finish or cancel leaked temporary display state");
        check(!host.findChild<QWidget*>("driveViewportBar"), "stale joint picker");
        if (commit)
            check(picker.checked(Picker::Joint, 0) && !picker.checked(Picker::Joint, 1)
                      && !picker.checked(Picker::Joint, 2), "accepted selection was lost");
    }
    gt::ui::ActuatorSchedules supports(model,options,false,true);
    std::vector<gt::ui::JointChoice> directions;
    for (const auto& c:supports.curves) directions.push_back({c.id,c.axis,c.title,c.enabled});
    check(directions.size()==7 && directions[0].id==guide && directions[2].axis=="Z"
              && directions[3].id==roller && directions[3].axis=="Z" && directions[6].id==pin,
          "only restrained translations should be offered");
    Picker picker(&host,model,{},0.,choices,cables,air,Picker::Support,-1,directions);
    check(picker.exec()==Picker::MainViewport,"support picker did not enter main view");
    QTimer::singleShot(75,&picker,[&] {
        auto* bar=host.findChild<QWidget*>("driveViewportBar");
        auto* rows=bar ? bar->findChild<QTableWidget*>("selectSupports") : nullptr;
        check(rows && rows->isVisible() && rows->rowCount()==7,"missing support list");
        for (int i=0;i<rows->rowCount();++i)
            check(!rows->isRowHidden(i) && !picker.checked(Picker::Support,i),"support axis hidden or already active");
        const auto anchor=view.layerProjectToScreen(model.findSubnode(1)->localCoord);
        lastPicked=0;
        click(view,anchor+QPointF(0,13.));
        check(lastPicked==guide && highlighted(1) && rows->currentRow()==0,"click near support foot failed");
        for (int i=0;i<3;++i)
            check(!picker.checked(Picker::Support,i),"locating a support should not choose its axes");
        click(*rows->viewport(),rows->visualItemRect(rows->item(2,0)).center());
        check(picker.checked(Picker::Support,2) && highlighted(1),"support row click did not select Z");
        click(view,view.layerProjectToScreen(model.findSubnode(7)->localCoord));
        check(lastPicked==roller && picker.checked(Picker::Support,3) && highlighted(7),"single-axis support not activated");
        rows->parentWidget()->findChild<QPushButton*>("selectNone")->click();
        for (int i=0;i<rows->rowCount();++i)
            check(!rows->isRowHidden(i) && !picker.checked(Picker::Support,i),"clear hid available axes");
        click(*rows->viewport(),rows->visualItemRect(rows->item(1,0)).center());
        bar->findChild<QPushButton*>("finishDrivePick")->click();
    });
    picker.pickInViewport();
    check(picker.exec()==QDialog::Accepted && picker.checked(Picker::Support,1)
              && picker.selected()==1 && markers.isEmpty() && !view.displayOptions().showConstraints
              && view.cameraState()==camera && view.renderSettings()==render,"support result or view restoration failed");
}
} // namespace

int main(int argc, char** argv) {
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2,1);
    format.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(format);
    QStandardPaths::setTestModeEnabled(true);
    QApplication app(argc, argv);
    gt::ui::UiScale::instance().initialize(app.primaryScreen());
    QTimer::singleShot(15000, [] { check(false, "picker timed out"); });
    run();
    std::cout << "Viewport joint and support picking passed\n";
    return 0;
}
