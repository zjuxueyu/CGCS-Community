#include "MainWindow.h"
#include "construction/ConstructionSimulationDialog.h"
#include "construction/ConstructionSimulationStorage.h"
#include "construction/ConstructionSimulationService.h"
#include "construction/ConstructionMemberCurveDialog.h"
#include "SceneViewportWidget.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"
#include "ui/ChineseLocalization.h"
#include <QApplication>
#include <QAction>
#include <QElapsedTimer>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QDialogButtonBox>
#include <QEventLoop>
#include <QJsonArray>
#include <QListWidget>
#include <QLineEdit>
#include <QLabel>
#include <QMenu>
#include <QMouseEvent>
#include <QPushButton>
#include <QSettings>
#include <QScreen>
#include <QScrollBar>
#include <QStandardItemModel>
#include <QSlider>
#include <QSpinBox>
#include <QSurfaceFormat>
#include <QTableWidget>
#include <QTabBar>
#include <QTabWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QSet>
#include <QWindow>
#include <functional>
#include <cmath>
#include <iostream>
#include <stdexcept>

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#endif

namespace {
using namespace gt::construction;
using gt::io::ProjectFileService;
template<class Tag, typename Tag::type Member> struct Access { friend typename Tag::type member(Tag) { return Member; } };
#define ACCESS(Name, Type, Field) struct Name { using type=Type; friend type member(Name); }; template struct Access<Name, &MainWindow::Field>;
ACCESS(Model, gt::model::GuiModel MainWindow::*, guiModel_)
ACCESS(State, QJsonObject MainWindow::*, constructionSimulationState_)
ACCESS(Dirty, bool MainWindow::*, projectDirty_)
ACCESS(Save, bool(MainWindow::*)(const QString&), saveProjectToPath)
ACCESS(OpenApp, void(MainWindow::*)(), openConstructionSimulationTool)
ACCESS(AppDialog, QPointer<QDialog> MainWindow::*, constructionSimulationDialog_)
ACCESS(Tasks, gt::analysis::AnalysisTaskState MainWindow::*, analysisTaskState_)
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, aiToolRegistry_)
ACCESS(Viewport, SceneViewportWidget* MainWindow::*, viewport_)
ACCESS(AiStatus, gt::ai::StatusState MainWindow::*, aiStatus_)
ACCESS(PendingClear, bool MainWindow::*, pendingModellingMutationResultClear_)
#undef ACCESS
struct ViewModel { using type = const gt::model::GuiModel* SceneViewportWidget::*; friend type member(ViewModel); };
template struct Access<ViewModel, &SceneViewportWidget::guiModel_>;
struct ViewGroups { using type = SceneViewportWidget::GroupPreviewStyle SceneViewportWidget::*; friend type member(ViewGroups); };
template struct Access<ViewGroups, &SceneViewportWidget::groupPreviewStyle_>;
struct ViewSegments { using type = QVector<SceneViewportWidget::PreviewSegment> SceneViewportWidget::*; friend type member(ViewSegments); };
template struct Access<ViewSegments, &SceneViewportWidget::previewSegments_>;
struct ViewMarkers { using type = QVector<SceneViewportWidget::PreviewMarker> SceneViewportWidget::*; friend type member(ViewMarkers); };
template struct Access<ViewMarkers, &SceneViewportWidget::previewMarkers_>;
struct ViewSelectedNodes { using type = QVector<int> SceneViewportWidget::*; friend type member(ViewSelectedNodes); };
template struct Access<ViewSelectedNodes, &SceneViewportWidget::selectedDisplaySubnodeIds_>;
struct ViewDrawNodes { using type = bool(SceneViewportWidget::*)() const noexcept; friend type member(ViewDrawNodes); };
template struct Access<ViewDrawNodes, &SceneViewportWidget::shouldRenderSubnodes>;
struct ViewDrawOwner { using type = bool(SceneViewportWidget::*)(const gt::model::GeneralizedNode&) const; friend type member(ViewDrawOwner); };
template struct Access<ViewDrawOwner, &SceneViewportWidget::shouldRenderOwnerBySelection>;
struct ViewReference { using type = const gt::model::GuiModel* SceneViewportWidget::*; friend type member(ViewReference); };
template struct Access<ViewReference, &SceneViewportWidget::referenceModel_>;
struct ViewLegend { using type = QVector<SceneViewportWidget::AiLegendEntry> SceneViewportWidget::*; friend type member(ViewLegend); };
template struct Access<ViewLegend, &SceneViewportWidget::aiLegend_>;
QString legendText(SceneViewportWidget* viewport) {
    QStringList labels;
    for (const auto& entry : viewport->*member(ViewLegend{})) labels.push_back(entry.label);
    return labels.join('\n');
}
QPointF projectForTest(SceneViewportWidget* viewport, const QVector3D& point);
template<auto Compute, auto Project, auto SafeRect> struct ViewProjectionAccess {
    friend QPointF projectForTest(SceneViewportWidget* viewport, const QVector3D& point) {
        const auto rect = (viewport->*SafeRect)();
        const auto frame = (viewport->*Compute)(rect);
        return (viewport->*Project)(point, rect, frame.scale, frame.center);
    }
};
template struct ViewProjectionAccess<&SceneViewportWidget::computeProjectionFrame,
    &SceneViewportWidget::projectPoint, &SceneViewportWidget::currentSafeRect>;
void clickModelPoint(SceneViewportWidget* viewport, const QVector3D& point) {
    const auto pixel = projectForTest(viewport, point);
    const QPointF global = viewport->mapToGlobal(pixel.toPoint());
    QMouseEvent press(QEvent::MouseButtonPress, pixel, global, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent release(QEvent::MouseButtonRelease, pixel, global, Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QCoreApplication::sendEvent(viewport, &press);
    QCoreApplication::sendEvent(viewport, &release);
}
void boxModelArea(SceneViewportWidget* viewport, const QVector3D& first, const QVector3D& second,
                  bool crossing = false, Qt::KeyboardModifiers modifiers = Qt::NoModifier) {
    const QRectF box = QRectF(projectForTest(viewport, first), projectForTest(viewport, second)).normalized();
    const QPointF start = crossing ? box.bottomRight() : box.topLeft();
    const QPointF end = crossing ? box.topLeft() : box.bottomRight();
    QMouseEvent press(QEvent::MouseButtonPress, start, viewport->mapToGlobal(start.toPoint()),
                      Qt::LeftButton, Qt::LeftButton, modifiers);
    QMouseEvent move(QEvent::MouseMove, end, viewport->mapToGlobal(end.toPoint()),
                     Qt::NoButton, Qt::LeftButton, modifiers);
    QMouseEvent release(QEvent::MouseButtonRelease, end, viewport->mapToGlobal(end.toPoint()),
                        Qt::LeftButton, Qt::NoButton, modifiers);
    QCoreApplication::sendEvent(viewport, &press);
    QCoreApplication::sendEvent(viewport, &move);
    QCoreApplication::sendEvent(viewport, &release);
}
bool sameAppearance(const SceneViewportWidget& view, const SceneViewportWidget& source) {
    const auto a = view.displayStyle(), b = source.displayStyle();
    return a.backgroundMode == b.backgroundMode && a.backgroundColor == b.backgroundColor
        && a.useDefaultCableColor == b.useDefaultCableColor && a.cableColor == b.cableColor && a.cableWidth == b.cableWidth
        && a.useDefaultRodColor == b.useDefaultRodColor && a.rodColor == b.rodColor && a.rodWidth == b.rodWidth
        && a.useDefaultBeamColor == b.useDefaultBeamColor && a.beamColor == b.beamColor && a.beamWidth == b.beamWidth
        && a.useDefaultRigidColor == b.useDefaultRigidColor && a.rigidColor == b.rigidColor && a.rigidOpacity == b.rigidOpacity
        && view.displayOptions().showActualSections == source.displayOptions().showActualSections
        && view.displayOptions().showSolidEdges == source.displayOptions().showSolidEdges;
}
int checks=0;
void check(bool ok,const char* message) {
    ++checks;
    std::cerr << (ok ? "OK " : "FAIL ") << message << std::endl;
    if(!ok) throw std::runtime_error(message);
}
template<class Predicate> bool waitUntil(Predicate done, int timeout=45000) {
    if(done()) return true;
    QEventLoop loop;
    QTimer tick, deadline;
    deadline.setSingleShot(true);
    QObject::connect(&tick,&QTimer::timeout,&loop,[&]{ if(done()) loop.quit(); });
    QObject::connect(&deadline,&QTimer::timeout,&loop,&QEventLoop::quit);
    tick.start(10); deadline.start(timeout); loop.exec();
    return done();
}
template<class T> T* control(QObject* owner,const char* name) {
    auto* value=owner->findChild<T*>(QString::fromLatin1(name));
    check(value!=nullptr,name);
    return value;
}
void modal(QPushButton* button, const char* objectName,
           const std::function<void(QDialog*)>& action, bool accept = true) {
    bool visited = false;
    std::exception_ptr failure;
    QTimer drive;
    QObject::connect(&drive, &QTimer::timeout, [&] {
        auto* popup = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!popup || popup->objectName() != QString::fromLatin1(objectName)) return;
        drive.stop(); visited = true;
        try {
            action(popup);
            if (accept) {
                auto* buttons = popup->findChild<QDialogButtonBox*>(QString(), Qt::FindDirectChildrenOnly);
                if (buttons && buttons->button(QDialogButtonBox::Ok)) {
                    check(buttons->button(QDialogButtonBox::Ok)->isEnabled(), "requested modal submission has enabled OK button");
                    buttons->button(QDialogButtonBox::Ok)->click();
                }
                else popup->accept();
            } else popup->reject();
        } catch (...) { failure = std::current_exception(); popup->reject(); }
    });
    drive.start(10);
    button->click();
    drive.stop();
    if (failure) std::rethrow_exception(failure);
    check(visited, objectName);
}
void chooseFirst(QDialog* owner, const char* button) {
    modal(control<QPushButton>(owner, button), "constructionMemberChooser", [](QDialog* picker) {
        auto* choices = control<QListWidget>(picker, "constructionMemberChoices");
        check(choices->count() > 0, "member chooser exposes baseline members");
        choices->item(0)->setSelected(true);
    });
}
ConstructionSimulationState fixture() {
    ConstructionSimulationState state;
    state.hasBaseline=true;
    state.baselineName=QStringLiteral("施工回归算例 · 当前基准模型");
    auto& model=state.baseline;
    const int na=model.addSingleNodePrecise("A",gt::math::Vector3(0,0,0),1.0f);
    const int nb=model.addSingleNodePrecise("B",gt::math::Vector3(2,0,0));
    const int a=model.findGeneralizedNode(na)->subnodes.front().id;
    const int b=model.findGeneralizedNode(nb)->subnodes.front().id;
    const int e=model.addElement(QStringLiteral("张拉杆"),a,b,1,"strut",1000,2);
    model.addSupportConstraint("A",a,{true,true,true},QVector3D(0,0,0));
    const int support=model.addSupportConstraint("B",b,{true,true,true},QVector3D(2,0,0));
    const int group=model.addLoadGroup(QStringLiteral("施工荷载"));
    model.addPointLoad(QStringLiteral("施工节点荷载"),b,group,QVector3D(0,0,-5));
    state.settings={{"name",QStringLiteral("提升与张拉")},{"initialInactive",QJsonArray{}},{"considerSelfWeight",false},
        {"solver",QJsonObject{{"maxIterations",1000},{"autoResidualTolerance",false},{"residualTolerance",1e-8}}},
        {"stages",QJsonArray{QJsonObject{{"id","stage-1"},{"name",QStringLiteral("提升并张拉")},{"substeps",3},
            {"activation",QJsonArray{}},
            {"lineChanges",QJsonArray{QJsonObject{{"elementId",e},{"mode","length_delta"},{"value",-.1}}}},
            {"supportChanges",QJsonArray{QJsonObject{{"constraintId",support},{"dx",0},{"dy",0},{"dz",.2}}}}}}}};
    return state;
}
QJsonArray stageOperations(ConstructionSimulationDialog& dialog, int index = -1) {
    ConstructionSimulationState saved; QString error;
    check(ConstructionSimulationStorage::decode(dialog.state(),saved,&error),"decode graphical operation settings");
    if (index < 0) index=control<QListWidget>(&dialog,"constructionStageList")->currentRow() - 1;
    return saved.settings["stages"].toArray()[index].toObject()["activation"].toArray();
}
QSet<QString> chosenKeys(QDialog* picker) {
    QSet<QString> keys;
    for (auto* item:control<QListWidget>(picker,"constructionMemberChoices")->selectedItems())
        keys.insert(item->data(Qt::UserRole).toString());
    return keys;
}
#ifdef Q_OS_WIN
void nativeClick(QWidget* widget, const QPoint& point) {
    auto* top = widget->window();
    check(top->isVisible() && top->windowHandle() && top->windowHandle()->handle(),
          "native mouse target has a visible platform window");
    const auto local = widget->mapTo(top, point);
    const qreal ratio = top->devicePixelRatioF();
    const LPARAM position = MAKELPARAM(qRound(local.x() * ratio), qRound(local.y() * ratio));
    const HWND handle = reinterpret_cast<HWND>(top->winId());
    SetForegroundWindow(handle);
    SetActiveWindow(handle);
    check(PostMessageW(handle, WM_MOUSEMOVE, 0, position)
          && PostMessageW(handle, WM_LBUTTONDOWN, MK_LBUTTON, position)
          && PostMessageW(handle, WM_LBUTTONUP, 0, position), "post native mouse click to test window");
}
void nativeModal(QPushButton* button, const char* objectName,
                 const std::function<void(QDialog*)>& action, bool accept = true) {
    bool visited = false;
    QPointer<QDialog> opened;
    std::exception_ptr failure;
    QTimer drive;
    QObject::connect(&drive, &QTimer::timeout, [&] {
        auto* popup = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!popup || popup->objectName() != QString::fromLatin1(objectName)) return;
        drive.stop(); visited = true; opened = popup;
        try {
            action(popup);
            // Submit after this callback unwinds: an ancestor window recreated
            // during graph-picker construction used to end QDialog::exec early.
            QTimer::singleShot(20, &drive, [&, guarded = QPointer<QDialog>(popup)] {
                try {
                    check(guarded && guarded->isVisible() && guarded->windowHandle()
                          && guarded->windowHandle()->handle()
                          && guarded->windowHandle()->modality() == Qt::ApplicationModal,
                          "native editor remains in its modal exec until submission");
                    auto* buttons = guarded->findChild<QDialogButtonBox*>(QString(), Qt::FindDirectChildrenOnly);
                    auto* submit = buttons ? buttons->button(accept ? QDialogButtonBox::Ok : QDialogButtonBox::Cancel) : nullptr;
                    check(submit && submit->isEnabled(), "native modal submission button is enabled");
                    nativeClick(submit, submit->rect().center());
                } catch (...) { failure = std::current_exception(); if (guarded) guarded->reject(); }
            });
        } catch (...) { failure = std::current_exception(); popup->reject(); }
    });
    drive.start(20);
    nativeClick(button, button->rect().center());
    const bool completed = waitUntil([&] { return visited && (!opened || !opened->isVisible()); }, 15000);
    drive.stop();
    if (failure) std::rethrow_exception(failure);
    check(visited && completed, objectName);
}
void checkNativeModalLifetime() {
    QTemporaryDir temp;
    const auto initial = fixture();
    gt::io::ProjectWorkspace project;
    project.modellingModel = initial.baseline;
    project.constructionSimulationState = ConstructionSimulationStorage::encode(initial);
    const QString path = temp.filePath("native-modal-lifetime.cgcs"); QString error;
    check(ProjectFileService::saveProjectWorkspace(path, project, &error), "save native modal fixture");
    MainWindow window; window.resize(1280, 800); window.show();
    check(window.loadProjectFromPath(path, &error), "load native modal fixture");
    (window.*member(OpenApp{}))();
    auto* dialog = qobject_cast<ConstructionSimulationDialog*>((window.*member(AppDialog{})).data());
    check(dialog && dialog->isVisible(), "native modal test opens APP under visible main window");
    control<QListWidget>(dialog,"constructionStageList")->setCurrentRow(1);
    QCoreApplication::processEvents();
    for (int cycle = 0; cycle < 3; ++cycle) {
        if (cycle == 2) control<QPushButton>(dialog, "constructionAddStage")->click();
        const auto before = dialog->state();
        const QPointer<QWindow> appWindow = dialog->windowHandle();
        auto* const appPlatform = appWindow->handle();
        nativeModal(control<QPushButton>(dialog, cycle == 2 ? "constructionEditInstall" : "constructionEditRemove"),
                    "constructionMemberChooser", [&](QDialog* picker) {
            check(picker->parentWidget()==dialog && appWindow && dialog->windowHandle()==appWindow
                  && appWindow->handle()==appPlatform,"graph picker opens directly and preserves the APP native window");
            auto* viewport=control<SceneViewportWidget>(picker,"constructionMemberPickViewport");
            viewport->setViewPreset(SceneViewportWidget::ViewPreset::Top); QCoreApplication::processEvents();
            nativeClick(viewport,projectForTest(viewport,QVector3D(1,0,0)).toPoint());
            check(waitUntil([&]{return chosenKeys(picker).size()==(cycle==1?0:1);},3000),
                  "native member selection updates the direct graph editor");
        },cycle!=1);
        check(!QApplication::activeModalWidget() && dialog->isVisible() && dialog->windowModality()==Qt::NonModal,
              "closing direct graph editor returns to the non-modal APP");
        if(cycle==1) check(dialog->state()==before,"native cancel preserves selected removal operation");
        else {
            const auto operations=stageOperations(*dialog);
            check(operations.size()==1 && operations[0].toObject()["active"].toBool()==(cycle==2),
                  "native confirmation saves removal and subsequent reinstallation");
        }
    }
    dialog->close();
    check(waitUntil([&]{return (window.*member(AppDialog{})).isNull();}),"native modal APP closes safely");
    window.*member(Dirty{})=false; window.close();
}
#endif
void checkConfigurationGraphPicking(const QString& screenshot) {
    auto initial=fixture(); auto& model=initial.baseline;
    const int line=model.elements().front().id;
    auto node=[&](const char* name,double x,double y) {
        const int id=model.addSingleNodePrecise(name,gt::math::Vector3(x,y,0));
        return model.findGeneralizedNode(id)->subnodes.front().id;
    };
    const int c=node("C",0,1),d=node("D",2,1);
    const int beam=model.addBeamElement(QStringLiteral("同编号梁"),c,d,1000,1,.01,.01,.01,0,.3,false);
    const int e=node("E",0,2),f=node("F",2,2);
    const int density=model.addElement(QStringLiteral("力密度索"),e,f,0,"cable",1000,2);
    const QString lineKey=QStringLiteral("element:%1").arg(line),beamKey=QStringLiteral("beam:%1").arg(beam);
    check(line==beam,"direct picker fixture contains colliding beam and element IDs");
    initial.settings["initialInactive"]=QJsonArray{};
    auto stage=initial.settings["stages"].toArray()[0].toObject(); stage["lineChanges"]=QJsonArray{};
    initial.settings["stages"]=QJsonArray{stage};
    const auto baselineBefore=ProjectFileService::modelObject(model);
    SceneViewportWidget appearance; auto style=appearance.displayStyle();
    style.useDefaultCableColor=false; style.cableColor=QColor("#9ac43f"); style.cableWidth=1.7;
    style.useDefaultRodColor=false; style.rodColor=QColor("#df8b69"); style.rodWidth=2.3;
    style.useDefaultBeamColor=false; style.beamColor=QColor("#8498f3"); style.beamWidth=3.1;
    appearance.setDisplayStyle(style); auto geometry=appearance.displayOptions(); geometry.showSolidEdges=false;
    appearance.setDisplayOptions(geometry);
    ConstructionSimulationDialog dialog(model,"direct graph fixture",ConstructionSimulationStorage::encode(initial));
    dialog.setDisplayAppearance(appearance); dialog.show(); QCoreApplication::processEvents();
    control<QListWidget>(&dialog,"constructionStageList")->setCurrentRow(1);
    check(!dialog.findChild<QDialog*>("constructionMembersDialog") && !dialog.findChild<QPushButton*>("constructionEditMembers"),
          "combined installation/removal transition window and entry are removed");
    auto graph=[&](QDialog* picker) {
        if(picker->windowTitle()==QStringLiteral("安装构件") || picker->windowTitle()==QStringLiteral("拆除构件"))
            check(picker->parentWidget()==&dialog,"installation and removal open the graph directly under the APP");
        auto* viewport=control<SceneViewportWidget>(picker,"constructionMemberPickViewport");
        check(!viewport->displayOptions().showNodes && sameAppearance(*viewport,appearance),
              "direct graph retains member appearance and hides node glyphs");
        const auto* displayed=viewport->*member(ViewModel{});
        check(displayed && displayed->findElement(line) && displayed->findBeamElement(beam)->enabled,
              "direct graph contains inactive beam geometry for picking");
        viewport->setViewPreset(SceneViewportWidget::ViewPreset::Top); QCoreApplication::processEvents();
        return viewport;
    };
    const auto before=dialog.state();
    modal(control<QPushButton>(&dialog,"constructionEditRemove"),"constructionMemberChooser",[&](QDialog* picker) {
        auto* viewport=graph(picker);
        check(!picker->findChild<QTableWidget*>("constructionInstallationSettings"),"removal has no installation-length controls");
        boxModelArea(viewport,QVector3D(-.1f,-.1f,0),QVector3D(2.1f,1.1f,0));
        check(chosenKeys(picker)==QSet<QString>{lineKey,beamKey},"direct removal box selects both member namespaces");
        boxModelArea(viewport,QVector3D(-.1f,-.1f,0),QVector3D(2.1f,.1f,0));
        check(chosenKeys(picker)==QSet<QString>{lineKey},"ordinary direct box replaces pending selection");
        boxModelArea(viewport,QVector3D(.5f,.9f,0),QVector3D(1.5f,1.1f,0),false,Qt::ControlModifier);
        check(chosenKeys(picker).size()==1,"enclosing box excludes partly intersected beam");
        boxModelArea(viewport,QVector3D(.5f,.9f,0),QVector3D(1.5f,1.1f,0),true,Qt::ControlModifier);
        check(chosenKeys(picker).size()==2,"crossing Ctrl box appends the beam");
        boxModelArea(viewport,QVector3D(-.1f,1.9f,0),QVector3D(2.1f,2.1f,0),false,Qt::ShiftModifier);
        check(chosenKeys(picker).size()==3,"Shift box adds another eligible member");
        boxModelArea(viewport,QVector3D(.5f,.3f,0),QVector3D(1.5f,.5f,0),false,Qt::ControlModifier);
        check(chosenKeys(picker).size()==3,"Ctrl empty box retains selected members");
        boxModelArea(viewport,QVector3D(.5f,.3f,0),QVector3D(1.5f,.5f,0));
        check(chosenKeys(picker).isEmpty(),"empty direct box clears pending operations");
        control<QLineEdit>(picker,"constructionMemberSearch")->setText(QStringLiteral("力密度"));
        boxModelArea(viewport,QVector3D(-.1f,-.1f,0),QVector3D(2.1f,1.1f,0));
        check(control<QLineEdit>(picker,"constructionMemberSearch")->text().isEmpty() && chosenKeys(picker).size()==2,
              "graph box clears search and synchronizes the direct member list");
        control<QPushButton>(picker,"constructionGraphClear")->click();
        clickModelPoint(viewport,QVector3D(1,0,0)); clickModelPoint(viewport,QVector3D(1,0,0));
        check(chosenKeys(picker).isEmpty(),"repeated clicks cancel a directly picked member");
    },false);
    check(dialog.state()==before,"cancelled direct selection preserves complete APP state");
    modal(control<QPushButton>(&dialog,"constructionEditRemove"),"constructionMemberChooser",[&](QDialog* picker) {
        boxModelArea(graph(picker),QVector3D(-.1f,-.1f,0),QVector3D(2.1f,1.1f,0));
        if(!screenshot.isEmpty()) {
            QCoreApplication::processEvents();
            check(picker->screen()->grabWindow(picker->winId()).save(screenshot+".remove.png"),"save native direct removal screen");
        }
    });
    auto operations=stageOperations(dialog); check(operations.size()==2,"direct removal saves both chosen members with one confirmation");
    modal(control<QPushButton>(&dialog,"constructionEditRemove"),"constructionMemberChooser",[&](QDialog* picker) {
        check(chosenKeys(picker)==QSet<QString>{lineKey,beamKey},"reopening direct removal restores its selected members");
        control<QLineEdit>(picker,"constructionMemberSearch")->setText(QStringLiteral("梁"));
        check(chosenKeys(picker)==QSet<QString>{lineKey,beamKey},"search filtering retains previously selected operations");
        control<QLineEdit>(picker,"constructionMemberSearch")->clear();
        clickModelPoint(graph(picker),QVector3D(1,1,0));
    },false);
    check(stageOperations(dialog)==operations,"cancelled deselection retains both saved operations");
    control<QPushButton>(&dialog,"constructionAddStage")->click();
    modal(control<QPushButton>(&dialog,"constructionEditInstall"),"constructionMemberChooser",[&](QDialog* picker) {
        boxModelArea(graph(picker),QVector3D(-.1f,-.1f,0),QVector3D(2.1f,1.1f,0));
        auto* parameters=control<QTableWidget>(picker,"constructionInstallationSettings");
        check(parameters->rowCount()==2,"selected installation members expose parameters in the same graph window");
        for(int row=0;row<parameters->rowCount();++row) {
            auto* mode=qobject_cast<QComboBox*>(parameters->cellWidget(row,1));
            check((mode->findData("custom_length")>=0)==parameters->item(row,0)->data(Qt::UserRole).toString().startsWith("element:"),
                  "custom installation length is limited to elastic lines in direct picker");
        }
        clickModelPoint(graph(picker),QVector3D(1,1,0));
    });
    operations=stageOperations(dialog);
    check(operations.size()==1 && operations[0].toObject()["key"]==lineKey && operations[0].toObject()["active"].toBool(),
          "subsequent direct installation saves only the chosen reinstalled member");
    const auto beforeTension=dialog.state();
    modal(control<QPushButton>(&dialog,"constructionEditTension"),"constructionTensionDialog",[&](QDialog* popup) {
        modal(control<QPushButton>(popup,"constructionAddLineChange"),"constructionMemberChooser",[&](QDialog* picker) {
            auto* viewport=graph(picker); clickModelPoint(viewport,QVector3D(1,1,0)); clickModelPoint(viewport,QVector3D(1,2,0));
            check(chosenKeys(picker).isEmpty(),"tension selection ignores beam and force-density elements");
            boxModelArea(viewport,QVector3D(-.1f,-.1f,0),QVector3D(2.1f,2.1f,0));
            check(chosenKeys(picker).size()==1,"tension box still filters ineligible members");
        });
    },false);
    check(dialog.state()==beforeTension,"cancelled tension setup preserves direct operation settings");
    check(ProjectFileService::modelObject(model)==baselineBefore,"direct operation editing preserves the source model");
    check(density!=line,"eligibility fixture has a separate force-density member");
    if(!screenshot.isEmpty()) {
        QCoreApplication::processEvents();
        check(dialog.screen()->grabWindow(dialog.winId()).save(screenshot+".workflow.png"),"save native split-operation workflow");
    }
    dialog.close();
}
void checkSelectionAndGroups(const QString& screenshot) {
    auto initial = fixture();
    auto& model = initial.baseline;
    const auto line = model.elements().front();
    const int nc = model.addSingleNodePrecise("C",gt::math::Vector3(0,1,0));
    const int nd = model.addSingleNodePrecise("D",gt::math::Vector3(2,1,0));
    const int c = model.findGeneralizedNode(nc)->subnodes.front().id, d = model.findGeneralizedNode(nd)->subnodes.front().id;
    const int beam = model.addBeamElement(QStringLiteral("同编号梁"), c, d,
        1000, 1, .01, .01, .01, 0, .3, false);
    check(beam == line.id, "selection fixture has overlapping element and beam IDs");
    gt::model::ItemGroup elements; elements.id = 7; elements.name = QStringLiteral("索杆组"); elements.memberIds = {line.id, line.id};
    gt::model::ItemGroup beams; beams.id = 7; beams.name = QStringLiteral("梁组"); beams.memberIds = {beam};
    model.setElementGroups({elements}); model.setBeamElementGroups({beams});
    const QString lineKey = QStringLiteral("element:%1").arg(line.id), beamKey = QStringLiteral("beam:%1").arg(beam);
    initial.settings["initialInactive"] = QJsonArray{lineKey, beamKey};
    ConstructionSimulationDialog dialog(model, "selection fixture", ConstructionSimulationStorage::encode(initial));
    dialog.show(); QCoreApplication::processEvents();
    auto* viewport = control<SceneViewportWidget>(&dialog, "constructionViewport");
    const auto* displayed = viewport->*member(ViewModel{});
    check(displayed && displayed->findElement(line.id) && displayed->findBeamElement(beam) && displayed->findBeamElement(beam)->enabled,
          "editing viewport contains inactive elements and beams for picking");
    const auto& colors = viewport->*member(ViewGroups{});
    check(colors.elementColors.contains(line.id) && colors.beamColors.contains(beam), "inactive namespaces are independently gray in the editing viewport");
    viewport->setViewPreset(SceneViewportWidget::ViewPreset::Top);
    int elementHits = 0, beamHits = 0;
    QObject::connect(viewport, &SceneViewportWidget::elementPicked, &dialog, [&](int id) { if (id == line.id) ++elementHits; });
    QObject::connect(viewport, &SceneViewportWidget::beamElementPicked, &dialog, [&](int id) { if (id == beam) ++beamHits; });
    clickModelPoint(viewport, QVector3D(1,0,0));
    clickModelPoint(viewport, QVector3D(1,1,0));
    check(elementHits == 1 && beamHits == 1, "real viewport mouse events pick inactive element and beam geometry");
    const auto before = dialog.state();
    modal(control<QPushButton>(&dialog, "constructionSelectedActivate"), "constructionMemberChooser", [&](QDialog* popup) {
        auto* operations = control<QTableWidget>(popup, "constructionInstallationSettings");
        check(operations->rowCount() == 2, "viewport point selection keeps both member namespaces");
        check(chosenKeys(popup)==QSet<QString>{lineKey,beamKey},"selection shortcut preselects both members in the direct graph");
    }, false);
    check(dialog.state() == before, "cancelling selected-member activation has no persisted side effects");
    modal(control<QPushButton>(&dialog, "constructionEditInitial"), "constructionMemberChooser", [&](QDialog* popup) {
        auto* list=control<QListWidget>(popup,"constructionMemberChoices");
        for(int row=0;row<list->count();++row) list->item(row)->setSelected(true);
    });
    ConstructionSimulationState edited; QString error;
    check(ConstructionSimulationStorage::decode(dialog.state(), edited, &error)
          && edited.settings["initialInactive"].toArray().isEmpty(), "initial member dialog applies point-selected members only after accepting");
    auto selectGroups = [](QDialog* picker) {
        auto* groups = control<QListWidget>(picker, "constructionGroupChoices");
        check(groups->count() == 2, "member chooser exposes element and beam baseline groups");
        for (int row = 0; row < groups->count(); ++row) groups->item(row)->setSelected(true);
        auto* viewport = control<SceneViewportWidget>(picker,"constructionMemberPickViewport");
        viewport->setViewPreset(SceneViewportWidget::ViewPreset::Top);
        boxModelArea(viewport, QVector3D(-.1f,-.1f,0), QVector3D(2.1f,.1f,0), false, Qt::ControlModifier);
        check(groups->selectedItems().isEmpty() && control<QListWidget>(picker,"constructionMemberChoices")->selectedItems().size()==2,
              "Ctrl box keeps group-expanded element and beam selections synchronized as individual members");
    };
    modal(control<QPushButton>(&dialog, "constructionEditInitial"), "constructionMemberChooser", [&](QDialog* popup) {
        selectGroups(popup); control<QPushButton>(popup,"constructionGraphClear")->click();
    });
    check(ConstructionSimulationStorage::decode(dialog.state(), edited, &error)
          && edited.settings["initialInactive"].toArray().size() == 2, "initial grouped selection preserves distinct member namespaces");
    modal(control<QPushButton>(&dialog, "constructionEditInstall"), "constructionMemberChooser", selectGroups);
    ConstructionSimulationStorage::decode(dialog.state(), edited, &error);
    const auto operations = edited.settings["stages"].toArray()[0].toObject()["activation"].toArray();
    QSet<QString> keys;
    for (const auto& operation : operations) keys.insert(operation.toObject()["key"].toString());
    check(operations.size() == 2 && keys.contains(lineKey) && keys.contains(beamKey),
          "group expansion deduplicates while retaining element and beam ID collisions");
    control<QPushButton>(&dialog, "constructionClearSelection")->click();
    const auto cleared = dialog.state();
    control<QPushButton>(&dialog, "constructionSelectedActivate")->click();
    check(dialog.state() == cleared && (!QApplication::activeModalWidget() || QApplication::activeModalWidget() == &dialog), "clear selection removes all pending stage targets");
    dialog.close();
}
void checkNodeHistorySelection(const QString& screenshot) {
    auto plan=fixture();
    plan.result=ConstructionSimulationService::run(plan.baseline,plan.settings);
    check(plan.result.success,"node history fixture solves");
    const auto& line=plan.baseline.elements().front();
    const int node=line.subnodeIds.back();
    ConstructionSimulationDialog dialog(plan.baseline,"node history fixture",ConstructionSimulationStorage::encode(plan));
    dialog.show(); QCoreApplication::processEvents();
    auto* viewport=control<SceneViewportWidget>(&dialog,"constructionViewport");
    auto* slider=control<QSlider>(&dialog,"constructionFrameSlider");
    slider->setValue(slider->maximum());
    viewport->setViewPreset(SceneViewportWidget::ViewPreset::Front);
    check(!viewport->displayOptions().showNodes && !(viewport->*member(ViewDrawNodes{}))(),
          "construction result hides all unselected nodes");
    const auto* displayed=viewport->*member(ViewModel{});
    clickModelPoint(viewport,displayed->findSubnode(node)->localCoord);
    check(viewport->*member(ViewSelectedNodes{})==QVector<int>{node},
          "clicking a hidden endpoint selects its node rather than its member");
    check(!viewport->displayOptions().showNodes && (viewport->*member(ViewDrawNodes{}))(),
          "selected node marker renders while normal nodes stay hidden");
    if(!screenshot.isEmpty()) {
        QCoreApplication::processEvents();
        check(dialog.screen()->grabWindow(dialog.winId()).save(screenshot+".node-selection.png"),"save selected hidden node marker");
    }
    modal(control<QPushButton>(&dialog,"constructionResultCurves"),"constructionMemberCurvesDialog",[&](QDialog* popup) {
        check(control<QComboBox>(popup,"constructionCurveMember")->currentData().toString()==QStringLiteral("node:%1").arg(node),
              "curve opens the node picked in the viewport");
        auto* quantity=control<QComboBox>(popup,"constructionCurveQuantity");
        auto* component=control<QComboBox>(popup,"constructionCurveDisplacementMetric");
        auto* data=control<QTableWidget>(popup,"constructionCurveData");
        check(quantity->count()==1 && quantity->currentText()==QStringLiteral("位移"),"node curves offer displacement results only");
        check(data->columnCount()==4 && popup->findChild<QWidget*>("constructionResponseCurve")
              && !popup->findChild<QWidget*>("constructionForceCurve") && !popup->findChild<QWidget*>("constructionDisplacementCurve"),
              "response window contains exactly one curve and one result column");
        component->setCurrentIndex(3);
        for(int frame=0;frame<static_cast<int>(plan.result.frames.size());++frame) {
            const double expected=plan.result.frames[frame].result.solvedSubnodeCoords.at(node).z()-plan.baseline.findSubnode(node)->preciseLocalCoord.z();
            check(std::abs(data->item(frame,3)->text().toDouble()-expected)<1e-7,"selected node Uz history equals solved baseline displacement");
        }
        if(!screenshot.isEmpty()) {
            QCoreApplication::processEvents();
            check(popup->screen()->grabWindow(popup->winId()).save(screenshot+".node-curve.png"),"save single node displacement curve");
        }
        auto* plot=control<QWidget>(popup,"constructionResponseCurve");
        QMouseEvent press(QEvent::MouseButtonPress,QPointF(plot->width()/2.,plot->height()/2.),Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
        QCoreApplication::sendEvent(plot,&press);
        check(slider->value()<slider->maximum() && viewport->*member(ViewSelectedNodes{})==QVector<int>{node},
              "curve navigation preserves selected node in another construction frame");
    },false);
    for(int mode=1;mode<=2;++mode) {
        control<QComboBox>(&dialog,"constructionViewMode")->setCurrentIndex(mode);
        check(viewport->*member(ViewSelectedNodes{})==QVector<int>{node} && !viewport->displayOptions().showNodes,
              "displacement and force views keep only the queried node marker");
    }
    auto* workspace=control<QComboBox>(&dialog,"constructionWorkspaceMode");
    workspace->setCurrentIndex(0);
    displayed=viewport->*member(ViewModel{});
    clickModelPoint(viewport,displayed->findSubnode(line.subnodeIds.front())->localCoord);
    check(viewport->*member(ViewSelectedNodes{})==QVector<int>{line.subnodeIds.front()} && !viewport->displayOptions().showNodes,
          "stage diagram also allows node picking once construction results exist");
    boxModelArea(viewport,QVector3D(.7f,0,-.3f),QVector3D(1.f,0,-.2f));
    check((viewport->*member(ViewSelectedNodes{})).isEmpty() && !(viewport->*member(ViewDrawNodes{}))(),
          "empty diagram box clears the node query without enabling ordinary nodes");
    clickModelPoint(viewport,displayed->findSubnode(line.subnodeIds.front())->localCoord);
    modal(control<QPushButton>(&dialog,"constructionResultCurves"),"constructionMemberCurvesDialog",[&](QDialog* popup) {
        check(control<QComboBox>(popup,"constructionCurveMember")->currentData().toString()==QStringLiteral("node:%1").arg(line.subnodeIds.front()),
              "stage diagram curve uses its selected node");
    },false);
    workspace->setCurrentIndex(1);
    slider->setValue(0);
    displayed=viewport->*member(ViewModel{});
    const auto middle=(displayed->findSubnode(line.subnodeIds.front())->localCoord+displayed->findSubnode(node)->localCoord)/2;
    clickModelPoint(viewport,middle);
    check((viewport->*member(ViewSelectedNodes{})).isEmpty() && !(viewport->*member(ViewDrawNodes{}))(),
          "picking a member clears the previous node marker");
    modal(control<QPushButton>(&dialog,"constructionResultCurves"),"constructionMemberCurvesDialog",[&](QDialog* popup) {
        check(control<QComboBox>(popup,"constructionCurveMember")->currentData().toString()==QStringLiteral("element:%1").arg(line.id),
              "curve follows the most recently picked member");
        auto* targets=control<QComboBox>(popup,"constructionCurveMember");
        targets->setCurrentIndex(targets->findData(QStringLiteral("node:%1").arg(line.subnodeIds.front())));
        auto* data=control<QTableWidget>(popup,"constructionCurveData");
        check(control<QComboBox>(popup,"constructionCurveQuantity")->count()==1,"switching to a node offers displacement only");
        check(!control<QComboBox>(popup,"constructionCurveForceMetric")->isVisible(),"switching to a node hides member force selectors");
        const auto fixedDelta=plan.result.frames[3].result.solvedSubnodeCoords.at(line.subnodeIds.front())
            - plan.baseline.findSubnode(line.subnodeIds.front())->preciseLocalCoord;
        check(std::abs(data->item(3,3)->text().toDouble()-fixedDelta.norm())<1e-8,
              "switching the one curve to a fixed node replaces the previous member data with its solved displacement");
    },false);
    ConstructionSimulationState saved; QString error;
    auto* displacementTable=control<QTableWidget>(&dialog,"constructionDisplacements");
    int nodeRow=-1;
    for(int row=0;row<displacementTable->rowCount();++row)
        if(displacementTable->item(row,0)->text().toInt()==node) nodeRow=row;
    check(nodeRow>=0,"selected node is available in displacement details");
    displacementTable->selectRow(nodeRow);
    check(viewport->*member(ViewSelectedNodes{})==QVector<int>{node},"displacement detail selection highlights the queried node");
    modal(control<QPushButton>(&dialog,"constructionResultCurves"),"constructionMemberCurvesDialog",[&](QDialog* popup) {
        check(control<QComboBox>(popup,"constructionCurveMember")->currentData().toString()==QStringLiteral("node:%1").arg(node),
              "node selected in result details is the active curve object");
    },false);
    control<QTableWidget>(&dialog,"constructionForces")->selectRow(0);
    check(displacementTable->selectionModel()->selectedRows().isEmpty() && (viewport->*member(ViewSelectedNodes{})).isEmpty(),
          "force detail selection clears the previous node selection");
    check(ConstructionSimulationStorage::decode(dialog.state(),saved,&error) && saved.settings==plan.settings
          && saved.result.frames.size()==plan.result.frames.size(),"node and member querying keeps the construction solution intact");
    dialog.close();
}
void checkMemberHistoryCurves(const QString& screenshot) {
    auto plan=fixture();
    const int element=plan.baseline.elements().front().id;
    const QString key=QStringLiteral("element:%1").arg(element);
    auto stages=plan.settings["stages"].toArray();
    stages.append(QJsonObject{{"id","remove"},{"name",QStringLiteral("拆除")},{"activation",QJsonArray{QJsonObject{{"key",key},{"active",false},{"installation","preserve"}}}}});
    stages.append(QJsonObject{{"id","reinstall"},{"name",QStringLiteral("重新安装")},{"activation",QJsonArray{QJsonObject{{"key",key},{"active",true},{"installation","preserve"}}}}});
    plan.settings["stages"]=stages;
    plan.result=ConstructionSimulationService::run(plan.baseline,plan.settings);
    check(plan.result.success && plan.result.frames.size()==6,"curve fixture solves initial, tension, removal and reinstallation");
    ConstructionSimulationDialog dialog(plan.baseline,"member curves fixture",ConstructionSimulationStorage::encode(plan));
    dialog.show(); QCoreApplication::processEvents();
    auto* slider=control<QSlider>(&dialog,"constructionFrameSlider");
    const auto before=dialog.state();
    modal(control<QPushButton>(&dialog,"constructionResultCurves"),"constructionMemberCurvesDialog",[&](QDialog* popup) {
        auto* data=control<QTableWidget>(popup,"constructionCurveData");
        check(data->rowCount()==6 && data->columnCount()==4,"single member curve includes every successful construction frame");
        for(int frame=0;frame<4;++frame) {
            const double expected=plan.result.frames[frame].result.elementForces.front();
            check(std::abs(data->item(frame,3)->text().toDouble()-expected)<1e-5*std::max(1.,std::abs(expected)),"curve axial forces equal the stored solved values");
        }
        check(data->item(4,3)->text()==QStringLiteral("—") && data->item(4,2)->text()==QStringLiteral("未安装 / 已拆除"),
              "removed member creates a gap in its force history");
        check(data->item(5,3)->text()!=QStringLiteral("—"),"reinstalled member resumes stored force values after the gap");
        auto* quantity=control<QComboBox>(popup,"constructionCurveQuantity");
        quantity->setCurrentIndex(1);
        auto* location=control<QComboBox>(popup,"constructionCurveLocation");
        auto* component=control<QComboBox>(popup,"constructionCurveDisplacementMetric");
        check(location->count()==3 && location->isVisible() && !component->isEnabled()
              && !control<QComboBox>(popup,"constructionCurveForceMetric")->isVisible(),"displacement replaces force controls and defaults to maximum node magnitude");
        check(data->item(4,3)->text()==QStringLiteral("—") && data->item(5,3)->text()!=QStringLiteral("—"),
              "member displacement preserves removal and reinstallation gaps");
        location->setCurrentIndex(2); component->setCurrentIndex(3);
        check(component->isEnabled() && std::abs(data->item(3,3)->text().toDouble()-.2)<1e-7,"member node Uz curve uses displacement from the construction baseline");
        component->setCurrentIndex(0); location->setCurrentIndex(0);
        quantity->setCurrentIndex(0);
        check(!location->isVisible() && !component->isVisible() && control<QComboBox>(popup,"constructionCurveForceMetric")->isVisible(),
              "switching back to force hides displacement selectors and replaces the one curve");
        if(!screenshot.isEmpty()) {
            check(waitUntil([&]{return popup->isVisible();}),"curve popup is visible for native screenshot");
            QCoreApplication::processEvents();
            check(popup->screen()->grabWindow(popup->winId()).save(screenshot+".curves.png"),"save native single member force curve");
        }
        auto* plot=control<QWidget>(popup,"constructionResponseCurve");
        QMouseEvent press(QEvent::MouseButtonPress,QPointF(plot->width()/2.,plot->height()/2.),Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
        QCoreApplication::sendEvent(plot,&press);
        check(slider->value()>0 && slider->value()<slider->maximum(),"clicking a history curve locates its construction frame in the viewport");
    },false);
    ConstructionSimulationState after; QString error;
    check(ConstructionSimulationStorage::decode(dialog.state(),after,&error) && after.settings==plan.settings
          && after.result.frames.size()==plan.result.frames.size(),"curve navigation leaves construction plan and solved frames intact");
    const auto queried=dialog.state();
    modal(control<QPushButton>(&dialog,"constructionResultCurves"),"constructionMemberCurvesDialog",[](QDialog*){},false);
    check(dialog.state()==queried,"reopening and closing a curve is read-only");
    dialog.close();

    // Check beam component identity with distinct values, including signs and units.
    auto beamPlan=fixture();
    const auto& line=beamPlan.baseline.elements().front();
    const int beam=beamPlan.baseline.addBeamElement("curve beam",line.subnodeIds.front(),line.subnodeIds.back(),1000,1,.1,.1,.1,0,.3,true);
    beamPlan.result=ConstructionSimulationService::run(beamPlan.baseline,beamPlan.settings);
    check(beamPlan.result.success,"beam curve fixture solves");
    for(auto& frame:beamPlan.result.frames) frame.result.beamEndMoments={{beam,12.,-23.,34.,-45.}};
    ConstructionMemberCurveDialog beamCurves(beamPlan.baseline,beamPlan.result,QStringLiteral("beam:%1").arg(beam),0,{},nullptr);
    auto* metric=control<QComboBox>(&beamCurves,"constructionCurveForceMetric");
    auto* data=control<QTableWidget>(&beamCurves,"constructionCurveData");
    check(metric->count()==5,"beam curve offers axial force and both end My/Mz components");
    for(int component=1;component<=4;++component) {
        metric->setCurrentIndex(component);
        check(data->item(0,3)->text().toDouble()==std::vector<double>{12.,-23.,34.,-45.}[component-1]
              && data->horizontalHeaderItem(3)->text().contains(QStringLiteral("N·m")),"beam moment curves preserve end, axis, sign and moment units");
    }
    auto nodeResult=plan.result;
    const int node=plan.baseline.elements().front().subnodeIds.back();
    nodeResult.frames[2].result.solvedSubnodeCoords.erase(node);
    ConstructionMemberCurveDialog nodeCurves(plan.baseline,nodeResult,QStringLiteral("node:%1").arg(node),0,{},nullptr);
    auto* nodeData=control<QTableWidget>(&nodeCurves,"constructionCurveData");
    check(nodeData->item(2,3)->text()==QStringLiteral("—") && nodeData->item(2,2)->text()==QStringLiteral("无结果"),
          "missing node coordinates create a gap instead of a zero displacement");
    check(nodeData->item(4,3)->text()!=QStringLiteral("—") && std::abs(nodeData->item(4,3)->text().toDouble()-.2)<1e-7,
          "node history remains available when its connected member has been removed");
}

void checkAutomaticRigidDisplay(const QString& screenshot) {
    auto plan=fixture(); auto& model=plan.baseline;
    const int body=model.addTriangleNode(QStringLiteral("自动接入刚体"),QVector3D(0,1,0),QVector3D(1,1,0),QVector3D(0,2,0),1);
    const auto rigid=*model.findGeneralizedNode(body);
    const int anchor=rigid.subnodes.front().id;
    model.addSupportConstraint("Rigid A",anchor,{true,true,true},rigid.subnodes[0].localCoord);
    model.addSupportConstraint("Rigid B",rigid.subnodes[1].id,{false,true,true},rigid.subnodes[1].localCoord);
    model.addSupportConstraint("Rigid C",rigid.subnodes[2].id,{false,false,true},rigid.subnodes[2].localCoord);
    const int line=model.addElement(QStringLiteral("刚体连接杆"),model.elements().front().subnodeIds.front(),anchor,1,"strut",1000,1);
    const QString key=QStringLiteral("element:%1").arg(line);
    auto operation=[&](bool active) {
        return QJsonObject{{"id",active?"install":"remove"},{"name",active?QStringLiteral("接入刚体"):QStringLiteral("移除最后连接")},
            {"substeps",1},{"lineChanges",QJsonArray{}},{"supportChanges",QJsonArray{}},
            {"activation",QJsonArray{QJsonObject{{"key",key},{"active",active},{"installation","stress_free"}}}}};
    };
    plan.settings["initialInactive"]=QJsonArray{key};
    plan.settings["initialLoads"]=QJsonObject{{"groupFactors",QJsonArray{}},{"customLoads",QJsonArray{}},{"considerSelfWeight",true}};
    plan.settings["stages"]=QJsonArray{operation(true),operation(false)};
    auto selfWeight=[](const gt::model::GuiModel& displayed) {
        double weight=0;
        for(const auto& load:displayed.loads()) {
            const auto* group=displayed.findLoadGroup(load.groupId);
            if(group && group->autoGenerated) weight-=load.preciseForce.z();
        }
        return weight;
    };
    {
        ConstructionSimulationDialog dialog(model,"rigid schematic fixture",ConstructionSimulationStorage::encode(plan));
        dialog.show(); QCoreApplication::processEvents();
        auto* viewport=control<SceneViewportWidget>(&dialog,"constructionViewport");
        auto* stages=control<QListWidget>(&dialog,"constructionStageList");
        const auto original=dialog.state();
        for(int row=0;row<3;++row) {
            stages->setCurrentRow(row); QCoreApplication::processEvents();
            const bool present=row==1;
            const auto* displayed=viewport->*member(ViewModel{});
            check(displayed->findElement(line) && displayed->findSubnode(anchor),"schematic keeps future member geometry available for picking");
            check((viewport->*member(ViewDrawOwner{}))(*displayed->findGeneralizedNode(body))==present,
                  "unsolved schematic shows a rigid only while a connecting member is installed");
            check(std::abs(selfWeight(*displayed)-(present?19.62:9.81))<1e-5,
                  "schematic selfweight excludes the absent rigid while retaining foundation weight");
            check((displayed->findConstraint(model.constraints()[2].id)!=nullptr)==present,
                  "schematic rigid support symbols follow automatic presence");
            check(!viewport->displayOptions().showNodes,"automatic rigid presence does not turn on node glyphs");
        }
        // Navigation is saved in ui; it must not change the actual plan.
        const auto current=dialog.state();
        check(current.value("settings")==original.value("settings") && current.value("result")==original.value("result"),
              "schematic switching does not alter the construction plan");
    }
    plan.result=ConstructionSimulationService::run(model,plan.settings);
    check(plan.result.success && plan.result.frames.size()==3,"automatic rigid UI fixture solves");
    ConstructionSimulationDialog dialog(model,"rigid result fixture",ConstructionSimulationStorage::encode(plan));
    dialog.show(); QCoreApplication::processEvents();
    auto* viewport=control<SceneViewportWidget>(&dialog,"constructionViewport");
    auto* slider=control<QSlider>(&dialog,"constructionFrameSlider");
    for(int frame=0;frame<3;++frame) {
        slider->setValue(frame); QCoreApplication::processEvents();
        const bool present=frame==1;
        const auto* displayed=viewport->*member(ViewModel{});
        check((displayed->findGeneralizedNode(body)!=nullptr)==present,"computed frame removes absent rigid geometry and anchors");
        check(std::abs(selfWeight(*displayed)-(present?19.62:9.81))<1e-5,"computed frame displays only current rigid weight");
        if(!screenshot.isEmpty() && frame>0) {
            check(dialog.screen()->grabWindow(dialog.winId()).save(screenshot+(present?".rigid-installed.png":".rigid-removed.png")),
                  "save native automatic rigid presence display");
        }
    }
    const auto* reference=viewport->*member(ViewReference{});
    const auto segments=viewport->*member(ViewSegments{});
    check(reference && reference->findSubnode(anchor) && reference->elements().empty()
          && !segments.empty() && segments.front().style==Qt::DashLine,
          "last connection removal keeps a red contour without restoring the rigid into the solved model");
    check(waitUntil([&] {
        const auto capture=dialog.screen()->grabWindow(dialog.winId());
        const auto pixels=capture.toImage();
        const qreal ratio=capture.devicePixelRatio();
        const QPoint offset=viewport->mapTo(&dialog,QPoint());
        const auto* connecting=model.findElement(line);
        const QPointF start=projectForTest(viewport,model.findSubnode(connecting->subnodeIds.front())->localCoord)+QPointF(offset);
        const QPointF end=projectForTest(viewport,reference->findSubnode(anchor)->localCoord)+QPointF(offset);
        const QRectF area=QRectF(start,end).normalized().adjusted(-4,-4,4,4);
        const QRect region=QRectF(area.topLeft()*ratio,area.size()*ratio).toAlignedRect().intersected(pixels.rect());
        int red=0;
        for(int y=region.top();y<=region.bottom();++y)
            for(int x=region.left();x<=region.right();++x) {
                const auto color=pixels.pixelColor(x,y);
                if(color.red()>180 && color.green()<170 && color.blue()<180 && color.red()>1.3*color.green()) ++red;
            }
        return red>20;
    },3000),"removed connection draws visible red pixels even when its rigid endpoint is absent");
    control<QComboBox>(&dialog,"constructionViewMode")->setCurrentIndex(1);
    check(!(viewport->*member(ViewReference{})) && (viewport->*member(ViewSegments{})).empty(),
          "result cloud clears removal contours and reference anchors");
    ConstructionMemberCurveDialog curves(model,plan.result,QStringLiteral("node:%1").arg(anchor),0,{},nullptr);
    auto* data=control<QTableWidget>(&curves,"constructionCurveData");
    check(data->item(0,3)->text()==QStringLiteral("—") && data->item(1,3)->text()!=QStringLiteral("—")
          && data->item(2,3)->text()==QStringLiteral("—"),"rigid anchor displacement history has gaps while the rigid is absent");
}

void checkWorkflowLayout() {
    const auto initial = fixture();
    ConstructionSimulationDialog dialog(initial.baseline, "workflow layout fixture", {});
    dialog.show(); QCoreApplication::processEvents();
    auto* stageList=control<QListWidget>(&dialog,"constructionStageList");
    auto* run=control<QPushButton>(&dialog,"constructionRun");
    check(!dialog.findChild<QTabBar*>("constructionWorkflow") && !dialog.findChild<QPushButton*>("constructionStageMenu")
          && !dialog.findChild<QListWidget*>("constructionResultStages"),"unified workspace removes module tabs, More and duplicate result list");
    check(stageList->isVisible() && stageList->count()==1 && stageList->currentRow()==0
          && stageList->item(0)->text().contains(QStringLiteral("初始状态")),"new process contains the fixed initial first step only");
    ConstructionSimulationState before,after; QString error;
    check(ConstructionSimulationStorage::decode(dialog.state(),before,&error)
          && before.settings["stages"].toArray().isEmpty()
          && before.settings["initialInactive"].toArray().size()==initial.baseline.elements().size()+initial.baseline.beamElements().size(),
          "new process starts with every element uninstalled");
    check(run->isVisible() && control<QPushButton>(&dialog,"constructionEditInitial")->isVisible()
          && !control<QWidget>(&dialog,"constructionPlayback")->isVisible(),"initial step provides foundations, loads and simulation in one workspace");
    auto* toolbar=control<QWidget>(&dialog,"constructionStageToolbar");
    auto* up=control<QPushButton>(&dialog,"constructionMoveStageUp");
    auto* down=control<QPushButton>(&dialog,"constructionMoveStageDown");
    auto* add=control<QPushButton>(&dialog,"constructionAddStage");
    auto* remove=control<QPushButton>(&dialog,"constructionDeleteStage");
    check(!up->isEnabled() && !down->isEnabled() && !remove->isEnabled(),"initial step cannot be reordered or deleted");
    for(const char* name:{"constructionMoveStageUp","constructionMoveStageDown","constructionAddStage","constructionDeleteStage"}) {
        auto* button=control<QPushButton>(&dialog,name);
        check(toolbar->isAncestorOf(button) && button->isVisible() && !button->icon().isNull() && button->text().isEmpty()
              && !button->toolTip().isEmpty(),"stage title exposes four compact icon commands");
    }
    auto* viewport=control<SceneViewportWidget>(&dialog,"constructionViewport");
    auto* viewTools=control<QWidget>(&dialog,"constructionViewportToolbar");
    for(const char* name:{"constructionViewPresetButton","constructionFitView","constructionDisplaySettings"}) {
        auto* button=control<QPushButton>(&dialog,name);
        check(viewport->isAncestorOf(button) && viewTools->isAncestorOf(button) && button->isVisible()
              && !button->icon().isNull() && button->text().isEmpty() && !button->toolTip().isEmpty(),"view controls are labelled icons inside the drawing area");
    }
    modal(control<QPushButton>(&dialog,"constructionEditInitial"),"constructionMemberChooser",[](QDialog* picker) {
        auto* list=control<QListWidget>(picker,"constructionMemberChoices");
        check(list->selectedItems().isEmpty(),"new foundation picker has no preinstalled members");
        list->item(0)->setSelected(true);
        check(!picker->findChild<QTableWidget*>("constructionInstallationSettings"),"foundation picker has no installation length editor");
    });
    check(ConstructionSimulationStorage::decode(dialog.state(),after,&error) && after.settings["initialInactive"].toArray().isEmpty(),"accepted foundation selection updates initial membership");
    const auto foundationState=dialog.state();
    modal(control<QPushButton>(&dialog,"constructionEditInitial"),"constructionMemberChooser",[](QDialog* picker){control<QPushButton>(picker,"constructionGraphClear")->click();},false);
    check(dialog.state()==foundationState,"cancelled foundation editing is transactional");
    modal(control<QPushButton>(&dialog,"constructionEditInitial"),"constructionMemberChooser",[&](QDialog* picker){
        check(chosenKeys(picker)==QSet<QString>{QStringLiteral("element:%1").arg(initial.baseline.elements().front().id)},"foundation picker restores existing membership");
    });
    check(dialog.state()==foundationState,"unchanged foundation selection preserves archive");
    add->click(); check(stageList->count()==2 && stageList->currentRow()==1 && !up->isEnabled() && !down->isEnabled(),"first added stage stays after the fixed initial step");
    auto* operations=control<QWidget>(&dialog,"constructionStageOperations");
    check(operations->isAncestorOf(control<QPushButton>(&dialog,"constructionEditInstall"))
          && operations->isAncestorOf(control<QPushButton>(&dialog,"constructionEditRemove")),"stage workspace retains independent installation and removal");
    check(!operations->isAncestorOf(control<QPushButton>(&dialog,"constructionEditStageLoads")),"stage loads remain separate from member operations");
    add->click(); check(stageList->currentRow()==2 && up->isEnabled() && !down->isEnabled(),"last stage enables only upward arrow");
    up->click(); check(stageList->currentRow()==1 && !up->isEnabled() && down->isEnabled(),"upward arrow never crosses initial step");
    down->click(); check(stageList->currentRow()==2,"downward arrow moves selected stage");
    remove->click(); remove->click(); check(stageList->count()==1 && stageList->currentRow()==0 && !remove->isEnabled(),"deleting stages leaves fixed initial step and its foundations");
    run->click(); check(waitUntil([&]{return !dialog.isRunning();}),"initial-only simulation completes");
    check(ConstructionSimulationStorage::decode(dialog.state(),after,&error) && after.result.success && after.result.frames.size()==1,"initial-only simulation saves initial equilibrium frame");
    const auto solved=dialog.state();
    modal(control<QPushButton>(&dialog,"constructionEditInitial"),"constructionMemberChooser",[](QDialog*){});
    check(dialog.state()==solved,"unchanged foundation edit preserves computed results");
    modal(control<QPushButton>(&dialog,"constructionEditInitial"),"constructionMemberChooser",[](QDialog* picker){control<QPushButton>(picker,"constructionGraphClear")->click();});
    check(ConstructionSimulationStorage::decode(dialog.state(),after,&error) && after.result.frames.empty(),"changing foundations invalidates old results");
    run->click(); check(waitUntil([&]{return !dialog.isRunning();}),"all-uninstalled initial simulation completes");
    check(ConstructionSimulationStorage::decode(dialog.state(),after,&error) && after.result.success && after.result.frames.size()==1,"empty construction produces a successful initial state");
    add->click();
    const QSize compact(gt::ui::dp(900),gt::ui::dp(640)); dialog.resize(compact); QCoreApplication::processEvents();
    auto* loads=control<QPushButton>(&dialog,"constructionEditStageLoads");
    check(dialog.width()<=compact.width()+8 && dialog.height()<=compact.height()+8 && dialog.rect().contains(loads->mapTo(&dialog,loads->rect().center())),"compact window keeps stage setting cards reachable");
    dialog.close();
    auto plan=fixture(); auto stage=plan.settings["stages"].toArray()[0].toObject(); const int element=plan.baseline.elements().front().id;
    stage["activation"]=QJsonArray{QJsonObject{{"key",QStringLiteral("element:%1").arg(element)},{"active",false},{"installation","preserve"}}}; plan.settings["stages"]=QJsonArray{stage};
    ConstructionSimulationDialog planned(plan.baseline,"saved initial state",ConstructionSimulationStorage::encode(plan)); planned.show(); QCoreApplication::processEvents();
    auto* list=control<QListWidget>(&planned,"constructionStageList"); auto* view=control<SceneViewportWidget>(&planned,"constructionViewport");
    list->setCurrentRow(1); check((view->*member(ViewGroups{})).elementColors.contains(element),"stage preview shows planned removal");
    list->setCurrentRow(0); check(!(view->*member(ViewGroups{})).elementColors.contains(element),"saved initial membership is preserved and excludes future removal");
    planned.close();
}

void checkCustomInstallationLength(const QString& screenshot) {
    auto plan=fixture();
    const int element=plan.baseline.elements().front().id;
    const QString key=QStringLiteral("element:%1").arg(element);
    plan.settings["initialInactive"]=QJsonArray{key};
    auto stage=plan.settings["stages"].toArray()[0].toObject();
    stage["lineChanges"]=QJsonArray{}; stage["supportChanges"]=QJsonArray{};
    stage["activation"]=QJsonArray{QJsonObject{{"key",key},{"active",true},{"installation","preserve"}}};
    plan.settings["stages"]=QJsonArray{stage};
    ConstructionSimulationDialog dialog(plan.baseline,"custom installation fixture",ConstructionSimulationStorage::encode(plan));
    dialog.show(); QCoreApplication::processEvents();
    auto* workflow=control<QListWidget>(&dialog,"constructionStageList"); workflow->setCurrentRow(1);
    const auto before=dialog.state();
    auto customize=[&](QDialog* popup) {
        auto* table=control<QTableWidget>(popup,"constructionInstallationSettings");
        auto* mode=qobject_cast<QComboBox*>(table->cellWidget(0,1));
        auto* delta=qobject_cast<QDoubleSpinBox*>(table->cellWidget(0,2));
        check(mode->findData("custom_length")>=0 && table->isColumnHidden(2) && !delta->isEnabled(),
              "elastic installation offers custom length without exposing an unused delta column");
        mode->setCurrentIndex(mode->findData("custom_length")); delta->setValue(-.05);
        check(!table->isColumnHidden(2) && delta->isEnabled() && delta->value()==-.05,
              "custom installation exposes an editable signed length delta");
        mode->setCurrentIndex(mode->findData("preserve"));
        check(table->isColumnHidden(2) && !delta->isEnabled(),"ordinary installation keeps the custom input hidden");
        mode->setCurrentIndex(mode->findData("custom_length"));
        check(delta->value()==-.05,"changing installation mode retains the entered custom delta");
        auto* choices=control<QListWidget>(popup,"constructionMemberChoices"); choices->item(0)->setSelected(false);
        check(table->rowCount()==0 && !table->isVisible(),"unselecting installation hides its parameter row");
        choices->item(0)->setSelected(true);
        check(qobject_cast<QComboBox*>(table->cellWidget(0,1))->currentData()=="custom_length"
              && qobject_cast<QDoubleSpinBox*>(table->cellWidget(0,2))->value()==-.05,
              "reselecting installation retains its locally edited length parameters");
    };
    modal(control<QPushButton>(&dialog,"constructionEditInstall"),"constructionMemberChooser",customize,false);
    check(dialog.state()==before,"cancelled custom installation edits preserve the entire saved state");
    modal(control<QPushButton>(&dialog,"constructionEditInstall"),"constructionMemberChooser",[&](QDialog* popup) {
        customize(popup);
        if (!screenshot.isEmpty()) {
            QCoreApplication::processEvents();
            check(control<QTableWidget>(popup,"constructionInstallationSettings")->horizontalScrollBar()->maximum()==0,
                  "custom installation settings fit beside the graph without horizontal scrolling");
            check(popup->screen()->grabWindow(popup->winId()).save(screenshot+".custom-length.png"),
                  "save native custom installation editor screenshot");
        }
    });
    ConstructionSimulationState saved; QString error;
    check(ConstructionSimulationStorage::decode(dialog.state(),saved,&error),"decode accepted custom installation");
    const auto operation=saved.settings["stages"].toArray()[0].toObject()["activation"].toArray()[0].toObject();
    check(operation["installation"]=="custom_length" && operation["installationLengthDelta"].toDouble()==-.05,
          "custom installation mode and signed delta are saved together");
    auto* viewport=control<SceneViewportWidget>(&dialog,"constructionViewport");
    auto* loads=control<QAction>(&dialog,"constructionShowLoads");
    check(loads->isChecked() && viewport->displayOptions().showLoads,"loads remain visible by default");
    const auto beforeDisplay=dialog.state(); loads->setChecked(false);
    check(!viewport->displayOptions().showLoads && dialog.state()==beforeDisplay,
          "hiding loads changes display without invalidating the construction plan");
    control<QPushButton>(&dialog,"constructionRun")->click();
    check(waitUntil([&]{return !dialog.isRunning();}),"custom installation computation finishes");
    check(ConstructionSimulationStorage::decode(dialog.state(),saved,&error) && saved.result.success
          && saved.result.frames.size()==2 && std::abs(saved.result.frames.back().lineRestLengths.at(element)-1.95)<1e-8,
          "custom installation computes the entered original-length change in one equilibrium step");
    check(!viewport->displayOptions().showLoads && !loads->isChecked(),"hidden loads stay hidden in solved result playback");
    auto* timeline=control<QSlider>(&dialog,"constructionFrameSlider"); timeline->setValue(0); timeline->setValue(1);
    check(!viewport->displayOptions().showLoads,"timeline changes retain the load visibility preference");
    const auto resultBeforeDisplay=dialog.state(); loads->setChecked(true);
    check(viewport->displayOptions().showLoads && dialog.state()==resultBeforeDisplay,
          "showing loads again preserves the successful construction results");
    const auto archive=dialog.state(); dialog.close();
    ConstructionSimulationDialog reopened(plan.baseline,"restored custom installation",archive);
    reopened.show(); QCoreApplication::processEvents();
    control<QComboBox>(&reopened,"constructionWorkspaceMode")->setCurrentIndex(0);
    modal(control<QPushButton>(&reopened,"constructionEditInstall"),"constructionMemberChooser",[&](QDialog* popup) {
        auto* table=control<QTableWidget>(popup,"constructionInstallationSettings");
        check(qobject_cast<QComboBox*>(table->cellWidget(0,1))->currentData()=="custom_length"
              && qobject_cast<QDoubleSpinBox*>(table->cellWidget(0,2))->value()==-.05 && !table->isColumnHidden(2),
              "reopened results restore the custom installation controls and entered delta");
    },false);
    const auto beforeUnchanged=reopened.state();
    modal(control<QPushButton>(&reopened,"constructionEditInstall"),"constructionMemberChooser",[](QDialog*){});
    check(reopened.state()==beforeUnchanged,"accepting unchanged direct installation retains solved frames and archive");
    reopened.close();
}

void checkStageInstallationEligibility() {
    auto plan=fixture(); auto& model=plan.baseline;
    const int removed=model.elements().front().id;
    auto line=[&](const char* name,double y) {
        const int a=model.addSingleNodePrecise(QString(name)+" A",gt::math::Vector3(0,y,0));
        const int b=model.addSingleNodePrecise(QString(name)+" B",gt::math::Vector3(2,y,0));
        return model.addElement(name,model.findGeneralizedNode(a)->subnodes.front().id,
                               model.findGeneralizedNode(b)->subnodes.front().id,1,"cable",1000,2);
    };
    const int installed=line("Previously installed",1), existing=line("Initially installed",2);
    auto key=[](int id){return QStringLiteral("element:%1").arg(id);};
    gt::model::ItemGroup group; group.id=1; group.name=QStringLiteral("混合状态构件"); group.memberIds={removed,installed,existing};
    model.setElementGroups({group});
    auto first=plan.settings["stages"].toArray()[0].toObject();
    first["lineChanges"]=QJsonArray{}; first["supportChanges"]=QJsonArray{};
    first["activation"]=QJsonArray{QJsonObject{{"key",key(installed)},{"active",true},{"installation","preserve"}},
                                  QJsonObject{{"key",key(removed)},{"active",false},{"installation","preserve"}}};
    auto second=first; second["name"]=QStringLiteral("检查安装状态"); second["activation"]=QJsonArray{};
    plan.settings["initialInactive"]=QJsonArray{key(installed)}; plan.settings["stages"]=QJsonArray{first,second};
    ConstructionSimulationDialog dialog(model,"stage installation eligibility",ConstructionSimulationStorage::encode(plan));
    dialog.show(); QCoreApplication::processEvents(); control<QListWidget>(&dialog,"constructionStageList")->setCurrentRow(1);
    auto* stages=control<QListWidget>(&dialog,"constructionStageList"); stages->setCurrentRow(2);
    auto* viewport=control<SceneViewportWidget>(&dialog,"constructionViewport"); viewport->setViewPreset(SceneViewportWidget::ViewPreset::Top);
    clickModelPoint(viewport,QVector3D(1,0,0));
    check(control<QPushButton>(&dialog,"constructionSelectedActivate")->isEnabled()
          && !control<QPushButton>(&dialog,"constructionSelectedDeactivate")->isEnabled(),
          "previously removed members offer installation and disable redundant removal");
    control<QPushButton>(&dialog,"constructionClearSelection")->click(); clickModelPoint(viewport,QVector3D(1,1,0));
    check(!control<QPushButton>(&dialog,"constructionSelectedActivate")->isEnabled()
          && control<QPushButton>(&dialog,"constructionSelectedDeactivate")->isEnabled(),
          "previously installed members offer removal and disable redundant installation");
    auto inspect=[&](QDialog* picker,const QSet<QString>& expected) {
        auto* list=control<QListWidget>(picker,"constructionMemberChoices"); QSet<QString> offered;
        for(int row=0;row<list->count();++row) offered.insert(list->item(row)->data(Qt::UserRole).toString());
        check(offered==expected,"operation list contains only members eligible at stage start");
        auto* groups=control<QListWidget>(picker,"constructionGroupChoices"); groups->item(0)->setSelected(true);
        check(list->selectedItems().isEmpty() && groups->item(0)->data(Qt::UserRole).toStringList().size()==expected.size(),
              "mixed model group expands only to eligible construction members");
        auto* graph=control<SceneViewportWidget>(picker,"constructionMemberPickViewport"); graph->setViewPreset(SceneViewportWidget::ViewPreset::Top);
        QCoreApplication::processEvents(); boxModelArea(graph,QVector3D(-.1f,-.1f,0),QVector3D(2.1f,2.1f,0));
        QSet<QString> picked; for(auto* item:list->selectedItems()) picked.insert(item->data(Qt::UserRole).toString());
        check(picked==expected,"box selection rejects members with an incompatible installation state");
    };
    const auto before=dialog.state();
    modal(control<QPushButton>(&dialog,"constructionEditInstall"),"constructionMemberChooser",[&](QDialog* picker){inspect(picker,{key(removed)});},false);
    modal(control<QPushButton>(&dialog,"constructionEditRemove"),"constructionMemberChooser",[&](QDialog* picker){inspect(picker,{key(installed),key(existing)});},false);
    check(dialog.state()==before,"cancelled eligibility selection preserves preceding and current stages");
    stages->setCurrentRow(1);
    modal(control<QPushButton>(&dialog,"constructionEditInstall"),"constructionMemberChooser",[&](QDialog* picker) {
        check(chosenKeys(picker)==QSet<QString>{key(installed)},"earlier installation editor restores its configured members");
        control<QPushButton>(picker,"constructionGraphClear")->click();
    });
    check(stageOperations(dialog).size()==1 && !stageOperations(dialog)[0].toObject()["active"].toBool(),
          "clearing installation leaves the independent removal operation intact");
    stages->setCurrentRow(2);
    modal(control<QPushButton>(&dialog,"constructionEditInstall"),"constructionMemberChooser",[&](QDialog* picker){inspect(picker,{key(removed),key(installed)});},false);
    dialog.close();
}

void checkStageFocus() {
    auto plan = fixture();
    auto& model = plan.baseline;
    const auto existing = model.elements().front();
    const int a = existing.subnodeIds.front(), b = existing.subnodeIds.back();
    auto node = [&](const char* name, double x, double y) {
        const int id = model.addSingleNodePrecise(name, gt::math::Vector3(x, y, 0));
        return model.findGeneralizedNode(id)->subnodes.front().id;
    };
    const int c = node("C", 0, 1), d = node("D", 2, 1);
    const int e = node("E", 0, 2), f = node("F", 2, 2);
    const int added = model.addElement("install and tension", e, f, 1, "cable", 1000, 2);
    const int removed = model.addElement("remove", c, d, 1, "strut", 1000, 2);
    const int reference = model.addElement("reference", a, c, 1, "cable", 1000, 1);
    const int membrane = model.addMembraneElement("remove membrane", {a, b, c}, 1, 1000, 0);
    const int beam = model.addBeamElement("install beam", a, d, 1000, 1, .01, .01, .01, 0, .3, false);
    check(beam == existing.id, "focus fixture has colliding element and beam IDs");
    auto key = [](int id) { return QStringLiteral("element:%1").arg(id); };
    const QString beamKey = QStringLiteral("beam:%1").arg(beam);
    auto activation = [](const QString& key, bool active) {
        return QJsonObject{{"key", key}, {"active", active}, {"installation", "preserve"}};
    };
    auto tension = [](int id) { return QJsonObject{{"elementId", id}, {"mode", "length_delta"}, {"value", -.05}}; };
    auto first = plan.settings["stages"].toArray()[0].toObject();
    first["activation"] = QJsonArray{activation(key(added), true), activation(beamKey, true),
        activation(key(removed), false), activation(key(membrane), false)};
    first["lineChanges"] = QJsonArray{tension(existing.id), tension(added)};
    auto second = first;
    second["id"] = "stage-2"; second["name"] = "reinstall and remove";
    second["activation"] = QJsonArray{activation(key(removed), true), activation(beamKey, false)};
    second["lineChanges"] = QJsonArray{}; second["supportChanges"] = QJsonArray{};
    auto third = second;
    third["id"] = "stage-3"; third["name"] = "loads only";
    third["activation"] = QJsonArray{};
    third["loads"] = QJsonObject{{"groupFactors", QJsonArray{}}, {"customLoads", QJsonArray{}}, {"considerSelfWeight", false}};
    plan.settings["initialInactive"] = QJsonArray{key(added), beamKey};
    plan.settings["stages"] = QJsonArray{first, second, third};
    ConstructionSimulationDialog dialog(model, "stage focus fixture", ConstructionSimulationStorage::encode(plan));
    dialog.show(); QCoreApplication::processEvents();
    auto* workflow = control<QListWidget>(&dialog, "constructionStageList");
    auto* stages = control<QListWidget>(&dialog, "constructionStageList");
    auto* viewport = control<SceneViewportWidget>(&dialog, "constructionViewport");
    workflow->setCurrentRow(1); stages->setCurrentRow(1);
    check(!(viewport->*member(ViewLegend{})).isEmpty() && !dialog.findChild<QLabel*>("constructionStageLegend"),
          "operation legend lives inside the viewport with no external explanation label");
    check(!viewport->displayOptions().showNodes && !viewport->displayOptions().showConstraints,
          "focused stage removes dense node and constraint glyphs while preserving operation markers");
    const auto firstStyle = viewport->*member(ViewGroups{});
    const QColor green("#53d69b"), red("#ff737d"), amber("#ffbf58");
    check(firstStyle.beamColors.at(beam) == green && firstStyle.elementColors.at(existing.id).red() == amber.red()
          && firstStyle.elementColors.at(existing.id) != green,
          "stage focus independently styles a same-ID installed beam and tensioned line");
    check(firstStyle.elementColors.at(added) == green,
          "simultaneous installation and tension retains the green installed body");
    check(firstStyle.elementColors.at(reference).alpha() < green.alpha()
          && firstStyle.ownerColors.size() == model.generalizedNodes().size()
          && firstStyle.subnodeColors.at(c) != QColor(54, 211, 255),
          "unaffected structure and nodes become muted context");
    const auto firstSegments = viewport->*member(ViewSegments{});
    int dashed = 0, tensionSegments = 0, greenSegments = 0;
    for (const auto& segment : firstSegments) {
        dashed += segment.color == red && segment.style == Qt::DashLine;
        tensionSegments += segment.color == amber && segment.style == Qt::DashDotLine;
        greenSegments += segment.color == green && segment.style == Qt::SolidLine;
    }
    check(dashed == 4 && tensionSegments == 2 && greenSegments == 2,
          "line and membrane removals use dashed contours, tension uses dash-dot and installation uses solid lines");
    check(legendText(viewport).contains(QStringLiteral("安装 2")) && legendText(viewport).contains(QStringLiteral("拆除 · 虚线 2"))
          && legendText(viewport).contains(QStringLiteral("张拉 · 点划线 2")) && !(viewport->*member(ViewMarkers{})).isEmpty(),
          "stage legend counts all operations and driven supports are marked");
    ConstructionSimulationState before, after; QString error;
    check(ConstructionSimulationStorage::decode(dialog.state(), before, &error), "decode focused plan before navigation");
    viewport->setViewPreset(SceneViewportWidget::ViewPreset::Top);
    clickModelPoint(viewport, QVector3D(1, 2, 0));
    check(control<QWidget>(&dialog, "constructionSelectionBar")->isVisible(), "muted and focused geometry remains selectable");
    stages->setCurrentRow(2);
    const auto secondStyle = viewport->*member(ViewGroups{});
    check(secondStyle.elementColors.at(removed) == green && secondStyle.elementColors.at(added).alpha() < green.alpha()
          && secondStyle.beamColors.at(beam).red() == red.red(),
          "stage navigation replaces the previous highlights with current installation and removal");
    check(!control<QWidget>(&dialog, "constructionSelectionBar")->isVisible()
          && (viewport->*member(ViewMarkers{})).isEmpty(), "changing stage clears temporary picks and previous support markers");
    stages->setCurrentRow(3);
    check((viewport->*member(ViewSegments{})).isEmpty() && (viewport->*member(ViewLegend{})).size() == 1,
          "load-only stage clears operation contours and retains only the in-viewport reference swatch");
    workflow->setCurrentRow(0);
    check((viewport->*member(ViewSegments{})).isEmpty() && (viewport->*member(ViewGroups{})).ownerColors.empty()
          && !(viewport->*member(ViewGroups{})).elementColors.contains(reference),
          "initial preview restores normal structure colors without stage overlays");
    check(!viewport->displayOptions().showNodes && viewport->displayOptions().showConstraints,
          "initial preview keeps nodes hidden while restoring constraint inspection");
    workflow->setCurrentRow(1); stages->setCurrentRow(1);
    check(ConstructionSimulationStorage::decode(dialog.state(), after, &error) && after.settings == before.settings
          && ProjectFileService::modelObject(after.baseline) == ProjectFileService::modelObject(before.baseline),
          "highlight navigation never changes construction settings or baseline geometry");
    dialog.close();

    auto solved = fixture();
    const auto line = solved.baseline.elements().front();
    solved.baseline.addElement("remaining member", line.subnodeIds.front(), line.subnodeIds.back(), 1, "strut", 1000, 2);
    auto removal = solved.settings["stages"].toArray()[0].toObject();
    removal["substeps"] = 1;
    removal["activation"] = QJsonArray{activation(key(line.id), false)};
    removal["lineChanges"] = QJsonArray{}; removal["supportChanges"] = QJsonArray{};
    solved.settings["stages"] = QJsonArray{removal};
    solved.result = ConstructionSimulationService::run(solved.baseline, solved.settings);
    check(solved.result.success && solved.result.frames.size() == 2, "solve an actual member removal for result focus regression");
    solved.ui = {{"workspaceMode", 1}, {"frameIndex", 1}, {"visualMode", 0}};
    ConstructionSimulationDialog results(solved.baseline, "removal result focus", ConstructionSimulationStorage::encode(solved));
    results.show(); QCoreApplication::processEvents();
    auto* resultViewport = control<SceneViewportWidget>(&results, "constructionViewport");
    check(!(resultViewport->*member(ViewModel{}))->findElement(line.id) && (resultViewport->*member(ViewSegments{})).size() == 1,
          "removed result member stays absent from solved geometry while its dashed operation contour is visible");
    auto* forceTable = control<QTableWidget>(&results, "constructionForces");
    bool hasRemovedForce = false;
    for (int row = 0; row < forceTable->rowCount(); ++row) hasRemovedForce |= forceTable->item(row, 0)->text() == key(line.id);
    check(!hasRemovedForce, "removal contour never creates a force result for the absent member");
    auto* mode = control<QComboBox>(&results, "constructionViewMode");
    mode->setCurrentIndex(1);
    check((resultViewport->*member(ViewSegments{})).isEmpty() && !resultViewport->displayOptions().showNodes,
          "displacement view clears operation overlays and keeps nodes hidden");
    mode->setCurrentIndex(2);
    check((resultViewport->*member(ViewSegments{})).isEmpty()
          && !resultViewport->displayOptions().showNodes
          && legendText(resultViewport).contains(QStringLiteral("轴力")),
          "axial force view retains its own colors and legend");
    mode->setCurrentIndex(0);
    control<QSlider>(&results, "constructionFrameSlider")->setValue(0);
    check((resultViewport->*member(ViewSegments{})).isEmpty(), "initial equilibrium has no later removal overlay");
    check(!resultViewport->displayOptions().showNodes, "initial equilibrium also keeps nodes hidden");
    control<QSlider>(&results, "constructionFrameSlider")->setValue(1);
    check((resultViewport->*member(ViewSegments{})).size() == 1, "result timeline reapplies only the current stage operation");
    results.close();
}
}

int main(int argc,char** argv) {
    QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2,1);
    format.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
    format.setDepthBufferSize(24);
    format.setStencilBufferSize(8);
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc,argv);
    QTemporaryDir temp;
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,temp.path());
    app.setOrganizationName("CGCS-construction-ui-tests");
    app.setApplicationName("isolated-settings");
    app.setStyle("Fusion");
    gt::ui::UiScale::instance().initialize();
    app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());
    gt::ui::installChineseLocalization(app);
    try {
        checkAutomaticRigidDisplay(argc>1?QString::fromLocal8Bit(argv[1]):QString());
        checkNodeHistorySelection(argc>1?QString::fromLocal8Bit(argv[1]):QString());
        checkWorkflowLayout();
        checkMemberHistoryCurves(argc>1?QString::fromLocal8Bit(argv[1]):QString());
        checkCustomInstallationLength(argc > 1 ? QString::fromLocal8Bit(argv[1]) : QString());
        checkStageInstallationEligibility();
        checkStageFocus();
#ifdef Q_OS_WIN
        checkNativeModalLifetime();
#endif
        checkConfigurationGraphPicking(argc > 1 ? QString::fromLocal8Bit(argv[1]) : QString());
        checkSelectionAndGroups(argc > 1 ? QString::fromLocal8Bit(argv[1]) : QString());
        const auto initial=fixture();
        gt::io::ProjectWorkspace project;
        project.modellingModel=initial.baseline;
        project.constructionSimulationState=ConstructionSimulationStorage::encode(initial);
        gt::analysis::AnalysisTask task;
        task.id=71; task.name="retained-main-analysis"; task.typeKey="static";
        project.analysisTaskState.tasks.push_back(task);
        const QString path=temp.filePath("construction.cgcs");
        QString error;
        check(ProjectFileService::saveProjectWorkspace(path,project,&error),"write construction fixture CGCS");
        MainWindow window;
        window.resize(1280,800);
        check(window.loadProjectFromPath(path,&error),"load APP state with project");
        auto* mainViewport = window.*member(Viewport{});
        check(mainViewport != nullptr, "main scene exposes its display appearance");
        auto mainStyle = mainViewport->displayStyle();
        mainStyle.useDefaultCableColor = false; mainStyle.cableColor = QColor("#a8e463"); mainStyle.cableWidth = 1.6;
        mainStyle.useDefaultRodColor = false; mainStyle.rodColor = QColor("#e48563"); mainStyle.rodWidth = 2.4;
        mainStyle.useDefaultBeamColor = false; mainStyle.beamColor = QColor("#9375e8"); mainStyle.beamWidth = 4.3;
        mainStyle.useDefaultRigidColor = false; mainStyle.rigidColor = QColor("#57bbc3"); mainStyle.rigidOpacity = .6;
        mainStyle.backgroundMode = SceneViewportWidget::BackgroundMode::SolidColor;
        mainStyle.backgroundColor = QColor("#172532");
        mainViewport->setDisplayStyle(mainStyle);
        auto mainGeometry = mainViewport->displayOptions(); mainGeometry.showActualSections = true;
        mainGeometry.showSolidEdges = false; mainViewport->setDisplayOptions(mainGeometry);
        const auto original=ProjectFileService::modelObject(window.*member(Model{}));
        (window.*member(AiStatus{})).busy=true;
        (window.*member(OpenApp{}))();
        check(!(window.*member(AppDialog{})).isNull(),"non-modal APP opens alongside an in-flight AI task");
        (window.*member(AiStatus{})).busy=false;
        (window.*member(OpenApp{}))();
        auto* dialog=qobject_cast<ConstructionSimulationDialog*>((window.*member(AppDialog{})).data());
        check(dialog && dialog->isWindow() && dialog->parent()==&window,"construction APP opens in an independent window");
        auto* constructionViewport = control<SceneViewportWidget>(dialog,"constructionViewport");
        check(sameAppearance(*constructionViewport, *mainViewport) && !constructionViewport->displayOptions().showNodes,
              "construction APP inherits main colors widths background and section mode while retaining hidden nodes");
        const auto beforeAppearance = dialog->state();
        mainStyle.rodWidth = 3.7; mainStyle.rodColor = QColor("#6ccdb3"); mainViewport->setDisplayStyle(mainStyle);
        (window.*member(OpenApp{}))();
        check((window.*member(AppDialog{})).data()==dialog && sameAppearance(*constructionViewport, *mainViewport)
              && dialog->state()==beforeAppearance,
              "reopening an existing construction window refreshes appearance without changing the plan");
        check(!control<QTableWidget>(dialog,"constructionInitialMembers")->isVisible()
              && !control<QTableWidget>(dialog,"constructionActivation")->isVisible()
              && !control<QTableWidget>(dialog,"constructionDisplacements")->isVisible(),
              "main construction page keeps configuration and detailed result tables in secondary dialogs");
        control<QPushButton>(dialog,"constructionAddStage")->click();
        auto* stageList=control<QListWidget>(dialog,"constructionStageList");
        check(stageList->count()==3 && stageList->currentRow()==2,"new stage becomes editable without losing original stage");
        modal(control<QPushButton>(dialog,"constructionEditTension"), "constructionTensionDialog", [](QDialog* popup) {
            chooseFirst(popup, "constructionAddLineChange");
            auto* lines=control<QTableWidget>(popup,"constructionLineChanges");
            check(lines->rowCount()==1,"member chooser adds an editable tension control");
            qobject_cast<QComboBox*>(lines->cellWidget(0,1))->setCurrentIndex(1);
            qobject_cast<QDoubleSpinBox*>(lines->cellWidget(0,2))->setValue(-.03);
            popup->findChild<QTabWidget*>()->setCurrentIndex(1);
            chooseFirst(popup, "constructionAddSupportChange");
            auto* supports=control<QTableWidget>(popup,"constructionSupportChanges");
            qobject_cast<QDoubleSpinBox*>(supports->cellWidget(0,3))->setValue(.015);
        });
        ConstructionSimulationState edited;
        check(ConstructionSimulationStorage::decode(dialog->state(),edited,&error)
              && edited.settings["stages"].toArray()[1].toObject()["lineChanges"].toArray()[0].toObject()["value"].toDouble()==-.03,
              "numeric tension edits reach persisted stage settings");
        check(edited.settings["stages"].toArray()[1].toObject()["supportChanges"].toArray()[0].toObject()["dz"].toDouble()==.015,
              "support displacement edits commit together with stage tension settings");
        const auto editedStage=edited.settings["stages"].toArray()[1].toObject();
        const auto editedId=editedStage["id"];
        control<QPushButton>(dialog,"constructionMoveStageUp")->click();
        ConstructionSimulationStorage::decode(dialog->state(),edited,&error);
        check(stageList->currentRow()==1 && edited.settings["stages"].toArray()[0].toObject()["id"]==editedId
              && edited.settings["stages"].toArray()[0].toObject()["lineChanges"]==editedStage["lineChanges"],"moving a stage retains its identity and operation data");
        control<QPushButton>(dialog,"constructionMoveStageDown")->click();
        control<QPushButton>(dialog,"constructionDeleteStage")->click();
        check(stageList->count()==2,"stage deletion retains initial state and intended operation sequence");
        modal(control<QPushButton>(dialog,"constructionEditStageLoads"), "constructionLoadsDialog", [](QDialog* popup) {
            auto* groups=control<QTableWidget>(popup,"constructionLoadGroups");
            check(groups->rowCount() == 1, "stage load dialog lists baseline load groups");
            groups->item(0,0)->setCheckState(Qt::Checked);
            qobject_cast<QDoubleSpinBox*>(groups->cellWidget(0,2))->setValue(1.7);
        });
        ConstructionSimulationStorage::decode(dialog->state(),edited,&error);
        check(edited.settings["stages"].toArray()[0].toObject()["loads"].toObject()["groupFactors"].toArray()[0].toObject()["factor"].toDouble()==1.7,
              "accepted stage load selection reaches stage.loads");
        const auto loadsBeforeCancel=dialog->state();
        modal(control<QPushButton>(dialog,"constructionEditStageLoads"), "constructionLoadsDialog", [](QDialog* popup) {
            auto* groups=control<QTableWidget>(popup,"constructionLoadGroups");
            check(qobject_cast<QDoubleSpinBox*>(groups->cellWidget(0,2))->value()==1.7,"stage loads survive reopening their editor");
            groups->item(0,0)->setCheckState(Qt::Unchecked);
        },false);
        check(dialog->state()==loadsBeforeCancel,"cancelled stage load editing preserves complete APP state");
        auto* substeps=control<QSpinBox>(dialog,"constructionSubsteps");
        substeps->setValue(4);
        check(window.*member(Dirty{}),"APP settings mark project dirty");
        check((window.*member(Tasks{})).tasks.size()==1,"APP edit preserves main analysis tasks");
        auto* run=control<QPushButton>(dialog,"constructionRun");
        run->click();
        check(waitUntil([&]{return !dialog->isRunning();}),"background simulation completes without UI deadlock");
        ConstructionSimulationState computed;
        check(ConstructionSimulationStorage::decode(dialog->state(),computed,&error),"decode computed APP state");
        if(!computed.result.success) std::cerr << computed.result.message.toUtf8().constData() << std::endl;
        check(computed.result.success && computed.result.frames.size()==5,"UI runs baseline and all requested substeps");
        check(ProjectFileService::modelObject(window.*member(Model{}))==original,"construction does not modify main model");
        auto* slider=control<QSlider>(dialog,"constructionFrameSlider");
        check(control<QWidget>(dialog,"constructionPlayback")->isVisible() && run->isVisible() && stageList->isVisible(),"results, playback and editable stages share one workspace");
        const auto resultBeforeNavigation=dialog->state();
        control<QAction>(dialog,"constructionResultView0")->trigger();
        check(!control<QWidget>(dialog,"constructionPlayback")->isVisible(),"in-viewport display menu switches to stage diagram");
        control<QAction>(dialog,"constructionResultView1")->trigger();
        check(dialog->state()==resultBeforeNavigation,"display switching preserves computed results and frame");
        stageList->setCurrentRow(0); check(slider->value()==0,"unified list locates initial equilibrium");
        stageList->setCurrentRow(1); check(slider->value()==slider->maximum(),"unified list locates completed stage");
        check(slider->maximum()==4,"animation includes every successful substep");
        check(!control<QPushButton>(dialog,"constructionSelectedActivate")->isEnabled()
              && control<QPushButton>(dialog,"constructionEditRemove")->isEnabled(),
              "results keep stage editing available while result picking queries values");
        auto* resultViewport=control<SceneViewportWidget>(dialog,"constructionViewport");
        check(sameAppearance(*resultViewport, *mainViewport), "result playback keeps the inherited member appearance");
        const auto beforeResultPick=dialog->state();
        clickModelPoint(resultViewport, QVector3D(1,0,.1f));
        check(dialog->state()==beforeResultPick,"picking a result member cannot modify stage settings");
        const auto finalQuery=control<QLabel>(dialog,"constructionQuerySummary")->text();
        for (const auto& group : initial.baseline.loadGroups()) if (group.autoGenerated)
            check(!resultViewport->displayOptions().visibleLoadGroupIds.contains(group.id),
                  "disabled selfweight is hidden in result viewport load arrows");
        slider->setValue(1);
        check(control<QLabel>(dialog,"constructionQuerySummary")->text()!=finalQuery,
              "picked member query follows the current animation frame");
        control<QComboBox>(dialog,"constructionWorkspaceMode")->setCurrentIndex(0);
        const auto beforeCancelledEdit=dialog->state();
        modal(control<QPushButton>(dialog,"constructionEditTension"), "constructionTensionDialog", [](QDialog* popup) {
            auto* lines=control<QTableWidget>(popup,"constructionLineChanges");
            qobject_cast<QDoubleSpinBox*>(lines->cellWidget(0,2))->setValue(-.4);
        },false);
        check(dialog->state()==beforeCancelledEdit && slider->value()==1,
              "cancelled configuration edits preserve existing results, preview mode and current frame");
        modal(control<QPushButton>(dialog,"constructionResultDetails"), "constructionResultsDialog", [](QDialog* popup) {
            check(control<QTableWidget>(popup,"constructionDisplacements")->rowCount()==2,
                  "detailed displacement results are available in the result dialog");
        },false);
        slider->setValue(0);
        auto* play=control<QPushButton>(dialog,"constructionPlay");
        play->click();
        check(waitUntil([&]{return slider->value()==4;},5000),"animation plays through final construction frame");
        if(argc>1) {
            QCoreApplication::processEvents();
            check(dialog->grab().save(QString::fromLocal8Bit(argv[1])),"save construction APP screenshot");
            auto* viewport=control<SceneViewportWidget>(dialog,"constructionViewport");
            check(viewport->grabFramebuffer().save(QString::fromLocal8Bit(argv[1])+".viewport.png"),"save actual OpenGL viewport screenshot");
        }
        dialog->close();
        check(waitUntil([&]{return (window.*member(AppDialog{})).isNull();}),"closing APP disposes only its window");
        check((window.*member(Save{}))(path),"project save includes construction settings and results");
        check(window.loadProjectFromPath(path,&error),"reopen CGCS construction project");
        (window.*member(OpenApp{}))();
        dialog=qobject_cast<ConstructionSimulationDialog*>((window.*member(AppDialog{})).data());
        check(dialog && ConstructionSimulationStorage::decode(dialog->state(),computed,&error)
              && computed.result.frames.size()==5,"APP restores complete animation after reopen");
        check(sameAppearance(*control<SceneViewportWidget>(dialog,"constructionViewport"), *mainViewport),
              "restored construction results use the current main appearance");
        control<QComboBox>(dialog,"constructionWorkspaceMode")->setCurrentIndex(0);
        control<QSpinBox>(dialog,"constructionSubsteps")->setValue(6);
        check(ConstructionSimulationStorage::decode(dialog->state(),computed,&error)
              && computed.result.frames.empty(),"editing construction settings invalidates old results");
        control<QSpinBox>(dialog,"constructionSubsteps")->setValue(10000);
        control<QPushButton>(dialog,"constructionRun")->click();
        auto& registry=window.*member(Registry{});
        check(!registry.execute({"analysis.run_task",{{"taskId",71}}}).ok,
              "AI cannot start main solver during construction solve");
        check(!registry.execute({"project.import_model",{{"path",path}}}).ok,
              "AI cannot import another model during construction solve");
        check(!(window.*member(PendingClear{})) && (window.*member(Tasks{})).tasks.size()==1,
              "rejected import leaves no pending model mutation or cleared analysis");
        control<QPushButton>(dialog,"constructionStop")->click();
        check(waitUntil([&]{return !dialog->isRunning();}),"cancel stops worker without freezing UI");
        check(ConstructionSimulationStorage::decode(dialog->state(),computed,&error) && computed.result.cancelled,
              "cancelled run retains explicit incomplete status");
        control<QPushButton>(dialog,"constructionRun")->click();
        dialog->close();
        check(waitUntil([&]{return (window.*member(AppDialog{})).isNull();}),
              "closing a running APP cancels then safely deletes its worker window");
        check(ConstructionSimulationStorage::decode(window.*member(State{}),computed,&error)
              && computed.result.cancelled,"closing during computation publishes cancelled prefix before deletion");
        const QString emptyPath=temp.filePath("empty.cgcs");
        check(ProjectFileService::saveProjectWorkspace(emptyPath,{},&error),"create second project");
        check(window.loadProjectFromPath(emptyPath,&error),"project switch closes idle APP safely");
        check((window.*member(State{})).isEmpty() && (window.*member(AppDialog{})).isNull(),"APP data cannot leak into another project");
        auto corrupt=project.constructionSimulationState;
        corrupt["version"]=999;
        ConstructionSimulationDialog damaged(initial.baseline,"bad archive",corrupt);
        control<QSpinBox>(&damaged,"constructionSubsteps")->setValue(7);
        check(damaged.state()==corrupt,"editing fallback settings does not erase unreadable saved archive");
        damaged.close();
        check(damaged.state()==corrupt,"closing unreadable archive preserves original bytes in project state");
        std::cerr << "PASS " << checks << " construction UI checks" << std::endl;
        return 0;
    } catch(const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << std::endl;
        return 1;
    }
}
