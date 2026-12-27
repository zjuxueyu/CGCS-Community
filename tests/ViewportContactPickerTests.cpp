// Run with tests/run_solid_modeling_integration_tests.py --source tests/ViewportContactPickerTests.cpp.
// Optional CGCS_CONTACT_SAMPLE points to a saved guide project. argv[1] receives canvas screenshots.
#include "SceneViewportWidget.h"
#include "dialogs/ModelContactDialog.h"
#include <QDialog>
#include <QListWidget>
#include <QTableWidget>
#include <QDialogButtonBox>
#include "dialogs/ViewportContactPicker.h"
#include "io/ProjectFileService.h"
#include "model/ContactPairPick.h"
#include "model/FaceSelection.h"
#include "ui/UiScale.h"
#include <QApplication>
#include <QComboBox>
#include <QDir>
#include <QKeyEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {
using View=SceneViewportWidget;
using Model=gt::model::GuiModel;
using Obj=QJsonObject;
using Mode=gt::model::ContactPickMode;
QString shots;
int checks=0;
void check(bool ok,const char* step) {
    ++checks;
    if (!ok) { std::cerr<<"FAIL "<<step<<std::endl; std::_Exit(2); }
}
template<class T=QWidget> T* find(View& view,const char* name) {
    auto* w=view.findChild<T*>(name);
    check(w!=nullptr,name);
    return w;
}
QWidget* overlay(View& view) { return find(view,"viewportContactOverlay"); }
void shot(View& view,const char* filename) {
    if (shots.isEmpty()) return;
    QApplication::processEvents();
    check(view.grab().save(QDir(shots).filePath(filename)),filename);
}
void mouse(QWidget* target,QEvent::Type type,QPointF p,Qt::MouseButton button,Qt::MouseButtons buttons) {
    QMouseEvent e(type,p,target->mapToGlobal(p),button,buttons,Qt::NoModifier);
    QApplication::sendEvent(target,&e);
}
void hover(QWidget* v,QPointF p) { mouse(v,QEvent::MouseMove,p,Qt::NoButton,Qt::NoButton); }
void click(QWidget* v,QPointF p) {
    mouse(v,QEvent::MouseButtonPress,p,Qt::LeftButton,Qt::LeftButton);
    mouse(v,QEvent::MouseButtonRelease,p,Qt::LeftButton,Qt::NoButton);
}
void drag(QWidget* v,QPointF p,Qt::MouseButton button) {
    mouse(v,QEvent::MouseButtonPress,p,button,button);
    p+=QPointF(21,13);
    mouse(v,QEvent::MouseMove,p,Qt::NoButton,button);
    mouse(v,QEvent::MouseButtonRelease,p,button,Qt::NoButton);
}
void key(QWidget* v,int code) {
    QKeyEvent e(QEvent::KeyPress,code,Qt::NoModifier);
    QApplication::sendEvent(v,&e);
}
template<class Action>
Obj pick(View& view,const Model& model,Action action,const Obj& previous={}) {
    QObject lifetime;
    QTimer::singleShot(40,&lifetime,[&] {
        check(overlay(view)->isVisible(),"overlay visible");
        check(find(view,"viewportContactBar")->isVisible(),"step bar");
        action();
    });
    QTimer::singleShot(12000,&lifetime,[&] {
        std::cerr<<find<QLabel>(view,"viewportContactHint")->text().toStdString()<<std::endl;
        check(false,"picker timeout");
    });
    const auto result=gt::ui::pickViewportContact(&view,model,previous);
    check(!view.findChild<QWidget*>("viewportContactOverlay"),"overlay removed");
    check(!view.findChild<QWidget*>("viewportContactBar"),"bar removed");
    return result;
}

void surfaceGeometry() {
    Model model;
    const int base=model.addCuboidNode("base",{0,0,0},.6,.6,.02,1.);
    const int ball=model.addSphereNode("ball",{.02f,0,.07f},.06,12,24,1.);
    const int wheel=model.addCylinderNode("wheel",{-.14f,0,.01f},.04,.09,32,1.);
    const auto* sphere=model.findGeneralizedNode(ball);
    const auto* cylinder=model.findGeneralizedNode(wheel);
    QString error;
    const auto pair=gt::model::contactFromPick(model,ball,8,base,2,{{"dampingRatio",.19}},&error);
    const auto faces=pair["surfacePair"].toObject();
    const auto s=faces["slave"].toObject();
    check(error.isEmpty() && pair["masterBody"]==base && pair["slaveBody"]==ball,"ball automatically assigned as slave");
    check(faces["master"].toObject()["kind"]=="plane" && s["kind"]=="sphere","sphere on plane");
    check(std::abs(s["radius"].toDouble()-.06)<1.e-7 && s["triangles"].toArray().size()==3*sphere->meshFaces.size(),
          "whole sphere, physical radius");
    check(pair["dampingRatio"]==.19 && pair.contains("pick"),"pair geometry and damping");
    const auto rim=int(cylinder->meshFaces.size())-1;
    const auto band=gt::model::contactFromPick(model,base,2,wheel,rim,pair,&error);
    const auto cy=band["surfacePair"].toObject()["slave"].toObject();
    check(cy["kind"]=="cylinder" && std::abs(cy["radius"].toDouble()-.04)<1.e-7,"finite cylinder");
    check(cy["triangles"].toArray().size()==3*64 && cy["axis"].toArray()[2].toDouble()>.99999,"end caps excluded");
    check(std::abs(cy["range"].toArray()[0].toDouble()-.01)<1.e-7 &&
          std::abs(cy["range"].toArray()[1].toDouble()-.10)<1.e-7 && band["dampingRatio"]==.19,
          "cylinder range and reselected damping");
    const auto rev=gt::model::surfaceFromFaces(model,base,2,wheel,rim,1.e7,.1,true);
    const auto front=faces["master"].toObject()["triangles"].toArray();
    const auto back=rev["surfacePair"].toObject()["master"].toObject()["triangles"].toArray();
    check(front.size()==6 && front.at(1)==back.at(2) && front.at(2)==back.at(1),"surface normal reversal");
    check(gt::model::contactFromPick(model,base,2,wheel,0,{},&error).contains("facePair"),
          "cap click retains flat contact");
    // Removing a thin angular strip must leave a finite mesh. Do not
    // restore a complete primitive by fitting its remaining samples.
    auto* cut=model.findGeneralizedNodeMutable(wheel);
    cut->kind="MeshSolid";
    cut->meshFaces.resize(cut->meshFaces.size()-2);
    const auto sector=gt::model::surfaceFromFaces(model,base,2,wheel,rim-2,1.e7,0.);
    const auto partial=sector["surfacePair"].toObject()["slave"].toObject();
    check(partial["kind"]!="cylinder" && partial["kind"]!="sphere","cut band is not a complete roller");
    const int coarse=model.addCylinderNode("coarse",{0,0,.01f},.04,.08,8,1.);
    const auto coarseBand=gt::model::surfaceFromFaces(model,base,2,coarse,16,1.e7,0.);
    const auto fitted=coarseBand["surfacePair"].toObject()["slave"].toObject();
    check(fitted["kind"]=="cylinder" && fitted["triangles"].toArray().size()==48,"coarse native roller");
    const int low=model.addSphereNode("low",{0,0,.15f},.06,2,4,1.);
    const auto lowBall=gt::model::surfaceFromFaces(model,base,2,low,3,1.e7,0.);
    check(lowBall["surfacePair"].toObject()["slave"].toObject()["kind"]=="sphere","coarse native ball");
    // Concave, non-developable strip with a sharp lip. Welding a split
    // seam must not cross either this lip or an explicit CAD group.
    auto* mesh=model.findGeneralizedNodeMutable(base);
    mesh->kind="MeshSolid";
    mesh->meshVertices={{-1,0,.25f},{-1,1,.22f},{0,0,0},{0,1,.01f},
                        {0,0,0},{0,1,.01f},{1,0,.22f},{1,1,.25f},{1,0,1},{1,1,1}};
    mesh->meshFaces={{0,2,1},{1,2,3},{4,6,5},{5,6,7},{6,8,7},{7,8,9}};
    const auto strip=gt::model::contactHighlight(*mesh,0);
    check(strip==QJsonArray{0,1,2,3},"welded smooth strip stops at sharp edge");
    const auto curved=gt::model::surfaceFromFaces(model,base,1,ball,5,1.e6,0.);
    const auto master=curved["surfacePair"].toObject()["master"].toObject();
    check(master["kind"]=="mesh" && master["triangles"].toArray().size()==12,"preserve concavity");
    mesh->meshFaceGroups={1,1,2,2,3,3};
    check(gt::model::contactHighlight(*mesh,0)==QJsonArray{0,1},"CAD group splits smooth strip");
}

void boxes(View& view,Model& model,QPushButton& protectedAction) {
    const int a=model.addCuboidNode("A",{-.34f,0,0},.48,.48,.48,1.);
    const int b=model.addCuboidNode("B",{ .34f,0,0},.48,.48,.48,1.);
    view.setGuiModel(&model);
    view.setViewAngles(29.f,-17.f);
    QApplication::processEvents();
    const auto original=view.cameraState();
    bool triggered=false;
    const auto guard=QObject::connect(&protectedAction,&QPushButton::clicked,[&]{triggered=true;});
    auto cancelled=pick(view,model,[&] {
        auto* o=overlay(view);
        click(&protectedAction,protectedAction.rect().center());
        check(!triggered,"other main-window controls blocked");
        const auto pos=view.layerProjectToScreen({-.34f,0,0});
        hover(o,pos);
        check(o->property("hoverBody").toInt()==a,"near face hover");
        check(o->property("hitCount").toInt()>=2,"through pick stack");
        const int front=o->property("hoverTriangle").toInt();
        key(o,Qt::Key_Tab);
        check(o->property("hoverTriangle").toInt()!=front,"Tab reaches farther face");
        key(o,Qt::Key_Backtab);
        check(o->property("hoverTriangle").toInt()==front,"reverse through pick");
        shot(view,"01-hover.png");
        click(&view,pos);
        check(o->property("firstBody").toInt()==a,"first body selected");
        click(&view,pos);
        check(o->property("firstBody").toInt()==a,"same-body miss preserves first");
        find<QToolButton>(view,"viewportContactReset")->click();
        check(o->property("firstBody").toInt()==0,"restart");
        click(o,pos);
        drag(o,pos,Qt::RightButton);
        check(view.cameraState().yawDeg!=original.yawDeg,"orbit");
        const auto orbit=view.cameraState();
        drag(o,pos,Qt::MiddleButton);
        check(view.cameraState().panOffset!=orbit.panOffset,"pan");
        QWheelEvent wheel(pos,o->mapToGlobal(pos),QPoint(),QPoint(0,120),
                          Qt::NoButton,Qt::NoModifier,Qt::NoScrollPhase,false);
        QApplication::sendEvent(o,&wheel);
        check(view.cameraState().zoomScale!=orbit.zoomScale,"wheel zoom");
        check(o->property("firstBody").toInt()==a,"navigation retains first face");
        key(&view,Qt::Key_Escape);
    });
    check(cancelled.isEmpty(),"Escape cancels");
    click(&protectedAction,protectedAction.rect().center());
    check(triggered,"main-window controls restored");
    QObject::disconnect(guard);
    // Pick opposite X faces under the actual camera left by the preceding navigation.
    const auto face=[&](int id,float x) {
        const auto* body=model.findGeneralizedNode(id);
        const auto pos=view.layerProjectToScreen({x,.065f,.041f});
        QWidget* o=overlay(view);
        hover(o,pos);
        const int count=o->property("hitCount").toInt();
        for(int i=0;i<count;++i) {
            const int tri=o->property("hoverTriangle").toInt();
            if (o->property("hoverBody").toInt()==id && tri>=0) {
                const auto& f=body->meshFaces.at(tri);
                if (std::all_of(f.begin(),f.end(),[&](int v){
                    return std::abs(body->meshVertices.at(v).x()-x)<1.e-5f;
                })) return pos;
            }
            key(o,Qt::Key_Tab);
        }
        check(false,"matching plane under rotated projection");
        return pos;
    };
    const auto result=pick(view,model,[&] {
        click(&view,face(a,-.1f));
        const auto p=face(b,.1f);
        check(overlay(view)->property("firstBody").toInt()==a,"selected and hover coexist");
        shot(view,"02-contact-planes.png");
        click(&view,p);
    },{{"stiffness",2.5e6},{"mu",.17}});
    check(result.contains("facePair") && result["masterBody"]==a && result["slaveBody"]==b,"plane pair on second click");
    check(result["mu"]==.17 && result["stiffness"]==2.5e6,"retain parameter draft");
    check(gt::model::checkFaceReferences(model,{{"surfaceContacts",QJsonArray{result}}}).isEmpty(),"saved references");
    const auto surface=pick(view,model,[&] {
        auto* mode=find<QComboBox>(view,"viewportContactMode");
        check(mode->count()==3 && mode->currentData().toInt()==int(Mode::Auto),"automatic on creation");
        mode->setCurrentIndex(mode->findData(int(Mode::Surface)));
        click(&view,face(a,-.1f));
        click(&view,face(b,.1f));
    });
    check(surface.contains("surfacePair") && !surface.contains("facePair"),"explicit 3D override on two planes");
    check(pick(view,model,[&]{find<QToolButton>(view,"viewportContactCancel")->click();}).isEmpty(),"cancel button");
    check(pick(view,model,[&]{view.hide();}).isEmpty(),"hidden viewport cancels");
    view.show();
}

void draftFlow(View& view,Model& model) {
    auto modal=[] {
        auto* d=qobject_cast<QDialog*>(QApplication::activeModalWidget());
        check(d && d->objectName()=="modelContactDialog","back to the same editor");
        return d;
    };
    QObject lifetime;
    QTimer::singleShot(9000,&lifetime,[]{check(false,"modal to viewport timeout");});
    QTimer::singleShot(80,&lifetime,[&]{
        auto* d=modal();
        QTimer::singleShot(80,&lifetime,[&,d]{
            check(!d->isVisible() && !QApplication::activeModalWidget(),"editor yields main viewport");
            auto* o=overlay(view);
            click(o,view.layerProjectToScreen({-.34f,0,0}));
            click(o,view.layerProjectToScreen({.34f,0,0}));
            QTimer::singleShot(100,&lifetime,[&,d]{
                check(modal()==d,"retained draft");
                auto* list=d->findChild<QListWidget*>("contactPairList");
                check(list && list->count()==1 && list->currentRow()==0,"two clicks add one pair");
                QTimer::singleShot(80,&lifetime,[&,d]{
                    key(overlay(view),Qt::Key_Escape);
                    QTimer::singleShot(80,&lifetime,[&,d]{
                        check(d==modal() && d->findChild<QListWidget*>("contactPairList")->count()==1,
                              "cancel reselect preserves draft");
                        d->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->click();
                    });
                });
                d->findChild<QPushButton*>("editContactPair")->click();
            });
        });
        d->findChild<QPushButton*>("newContactPair")->click();
    });
    auto draft=model;
    check(gt::ui::editModelContacts(view.window(),draft,{},&view),"accept via actual structure dialog");
    auto pairs=draft.modelContactOptions()["surfaceContacts"].toArray();
    check(pairs.size()==1 && pairs.first().toObject().contains("facePair"),"stored face pair");
    check(model.modelContactOptions().isEmpty(),"original unaffected");
}

void guide(View& view,gt::io::ProjectWorkspace& workspace,const QString& path) {
    QString error;
    const bool loaded=gt::io::ProjectFileService::loadProjectWorkspace(path,workspace,&error);
    if (!loaded) std::cerr<<error.toStdString()<<std::endl;
    check(loaded,"open sample");
    auto& model=workspace.modellingModel;
    view.setGuiModel(&model);
    view.setViewAngles(72.f,-10.f);
    QApplication::processEvents();
    int tested=0;
    for (const auto value:model.modelContactOptions()["surfaceContacts"].toArray()) {
        auto expected=value.toObject();
        if (!expected.contains("pick") || expected.contains("facePair")) continue;
        const auto old=expected["pick"].toObject();
        Obj parameters;
        for (const auto k:{"mu","stiffness","dampingRatio"}) if (expected.contains(k)) parameters[k]=expected.value(k);
        const auto reference=expected["surfacePair"].toObject();
        const auto expectedMaster=reference["master"].toObject(), expectedSlave=reference["slave"].toObject();
        if (expectedMaster["kind"]!="extrusion" || expectedSlave["kind"]!="cylinder") continue;
        for (bool reversed:{false,true}) {
            const auto result=pick(view,model,[&] {
                auto* list=find<QComboBox>(view,"viewportContactFeature");
                const auto select=[&](bool roller) {
                    const int id=expected[roller?"slaveBody":"masterBody"].toInt();
                    const auto* body=model.findGeneralizedNode(id);
                    const auto ids=gt::model::contactHighlight(*body,old[roller?"slave":"master"].toInt());
                    for(int j=1;j<list->count();++j) {
                        const auto row=list->itemData(j).toJsonObject();
                        if (row["id"]==id && ids.contains(row["t"])) {
                            list->activated(j);
                            return;
                        }
                    }
                    check(false,"named compound face");
                };
                select(reversed);
                const int first=overlay(view)->property("firstBody").toInt();
                check(first==expected[reversed?"slaveBody":"masterBody"].toInt(),"first named surface");
                if (tested==0) {
                    select(reversed);
                    check(overlay(view)->property("firstBody").toInt()==first,"invalid second retains first");
                    shot(view,"03-guide-first.png");
                }
                if (tested==1) shot(view,"04-roller-first.png");
                select(!reversed);
            },parameters);
            check(result.contains("surfacePair"),"default 3D contact for named surfaces");
            for (const auto k:{"masterBody","slaveBody","mu","stiffness","dampingRatio"})
                check(result.value(k)==expected.value(k),k);
            const auto pair=result["surfacePair"].toObject();
            const auto rail=pair["master"].toObject(), wheel=pair["slave"].toObject();
            check(rail["kind"]=="extrusion" && wheel["kind"]=="cylinder","automatic guide ordering");
            for (auto k:{"points","plane","side"}) check(rail.value(k)==expectedMaster.value(k),k);
            check(wheel["radius"]==expectedSlave["radius"],"exact named radius");
            const auto* body=model.findGeneralizedNode(result["slaveBody"].toInt());
            const auto named=gt::model::namedContactFace(*body,old["slave"].toInt());
            check(wheel["center"]==named["center"],"exact CAD wheel centre");
            for (const auto& side:{rail,wheel}) {
                const auto range=side["range"].toArray();
                check(range.size()==2 && range[1].toDouble()>range[0].toDouble(),"physical width");
                const auto coords=side["triangles"].toArray();
                check(coords.size()>=3 && coords.size()%3==0 && coords.first().toArray().size()==3,"world-space triangles");
            }
            check(gt::model::checkFaceReferences(model,{{"surfaceContacts",QJsonArray{result}}}).isEmpty(),
                  "sample references");
            ++tested;
        }
    }
    check(tested==8,"four named rail/roller pairs, both orders");
    std::cout<<"Named guide selections: "<<tested<<std::endl;
}
} // namespace

int main(int argc,char** argv) {
    QApplication app(argc,argv);
    QTemporaryDir tmp;
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,tmp.path());
    app.setOrganizationName("CGCSChecks");
    app.setApplicationName("ViewportContactPickerTests");
    app.setStyle("Fusion");
    if (argc>1) { shots=QString::fromLocal8Bit(argv[1]); check(QDir().mkpath(shots),"screenshot folder"); }
    auto& style=gt::ui::UiScale::instance();
    style.initialize(); style.applyApplicationFont();
    app.setStyleSheet(style.globalStyleSheet());
    Model model;
    gt::io::ProjectWorkspace sample;
    QWidget host;
    host.setAttribute(Qt::WA_DontShowOnScreen);
    host.resize(1140,780);
    View view(&host);
    view.setGeometry(0,0,1140,725);
    auto display=view.displayOptions();
    display.showSolidEdges=true;
    display.showNodes=false;
    view.setDisplayOptions(display);
    QPushButton other("Main toolbar",&host);
    other.setGeometry(0,730,160,45);
    host.show();
    QApplication::processEvents();
    struct Hidden : QObject {
        bool eventFilter(QObject* o,QEvent* e) override {
            if (e->type()==QEvent::Polish && o->isWidgetType() && static_cast<QWidget*>(o)->isWindow())
                static_cast<QWidget*>(o)->setAttribute(Qt::WA_DontShowOnScreen);
            return false;
        }
    } hidden;
    app.installEventFilter(&hidden);
    surfaceGeometry();
    boxes(view,model,other);
    draftFlow(view,model);
    const auto path=qEnvironmentVariable("CGCS_CONTACT_SAMPLE");
    if(!path.isEmpty()) guide(view,sample,path);
    std::cout<<"PASS "<<checks<<" viewport checks"<<std::endl;
    return 0;
}
