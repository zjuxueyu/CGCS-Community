// tests/run_solid_modeling_integration_tests.py --source tests/ModelContactDialogTests.cpp
#include "analysis/AnalysisTaskTypes.h"
#include "analysis/CollisionProxyGeometry.h"
#include "analysis/RigidContactGeometry.h"
#include "analysis/ModelContactOptions.h"
#include "dialogs/ContactSettingsDialog.h"
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "dialogs/ModelContactDialog.h"
#include "dialogs/ContactFaceView.h"
#include "io/ProjectFileService.h"
#include "model/ContactPairPick.h"
#include "model/FaceSelection.h"
#include "ui/UiScale.h"
#include <QLabel>
#include <QListWidget>
#include <QLineEdit>
#include <QDir>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QMessageBox>
#include <QMouseEvent>
#include <QRegularExpression>
#include <QPushButton>
#include <QTableWidget>
#include <QTabWidget>
#include <QHeaderView>
#include <QTimer>
#include <cstdlib>
#include <iostream>

namespace {
void check(bool ok,const char* msg) {
    if(!ok) { std::cerr << "Failed: " << msg << std::endl; std::_Exit(2); }
}
template<class T> T* widget(const char* name) {
    auto* modal = QApplication::activeModalWidget();
    auto* item = modal ? modal->findChild<T*>(name) : nullptr;
    check(item,name);
    return item;
}
void inlineControls(bool picked) {
    auto* d=QApplication::activeModalWidget();
    check(d && !d->findChild<QPushButton*>("contactPairOptions") &&
          !d->findChild<QPushButton*>("advancedContactPair"),"no separate contact options buttons");
    auto* type=widget<QComboBox>("pairType");
    auto* reverse=widget<QCheckBox>("pairReverse");
    using Mode=gt::model::ContactPickMode;
    check(type->count()==3 && type->findData(int(Mode::Auto))>=0 &&
          type->findData(int(Mode::Surface))>=0 && type->findData(int(Mode::Planar))>=0,
          "main editor offers automatic, surface and planar picks");
    check(type->isEnabled()==picked && reverse->isEnabled()==picked,
          "only picked surfaces can be reclassified or reversed");
}
void editFriction(const QString& value) {
    auto* field=widget<QLineEdit>("pairFriction");
    field->setText(value);
    emit field->textEdited(field->text());
}
QTabWidget* openCollisionPage(bool shortcut=true) {
    auto* dialog=QApplication::activeModalWidget();
    auto* tabs=widget<QTabWidget>("contactTabs");
    auto* page=widget<QWidget>("collisionBodyPage");
    check(tabs->count()==4 && tabs->widget(1)==page &&
          tabs->widget(2)->isAncestorOf(widget<QTableWidget>("drivenSurfaceTable")) &&
          tabs->widget(3)->isAncestorOf(widget<QTableWidget>("drivenPulleyTable")),
          "model contact tabs contain pairs, bodies, parameters and pulleys");
    if (shortcut) widget<QPushButton>("contactBodyFilter")->click();
    else tabs->setCurrentWidget(page);
    QApplication::processEvents(); // Let the lazily created preview enter the visible layout.
    check(QApplication::activeModalWidget()==dialog && tabs->currentWidget()==page &&
          page->isAncestorOf(widget<QListWidget>("contactBodyList")) &&
          page->isAncestorOf(widget<QWidget>("collisionBodyPreview")) &&
          widget<QListWidget>("contactBodyList")->isVisible() &&
          widget<QWidget>("collisionBodyPreview")->isVisible(),
          "body list and scene share the main contact dialog");
    return tabs;
}
void checkCollisionCount(int expected) {
    auto* list=widget<QListWidget>("contactBodyList");
    int count=0;
    for(int i=0;i<list->count();++i)
        if (list->item(i)->checkState()==Qt::Checked) ++count;
    auto* label=widget<QLabel>("collisionBodyCount");
    const auto number=QRegularExpression("[0-9]+").match(label->text());
    if (count!=expected || !number.hasMatch() || number.captured().toInt()!=expected)
        std::cerr<<"expected "<<expected<<" bodies, list "<<count<<", label "<<number.captured().toStdString()<<std::endl;
    check(count==expected && number.hasMatch() && number.captured().toInt()==expected,
          "checked collision proxies agree with the live count");
}
void selectCollisionBodies(bool all) {
    for(auto* button:widget<QWidget>("collisionBodyPage")->findChildren<QPushButton*>()) {
        const auto text=button->text().remove('&').trimmed();
        if (text==(all?"全选":"全不选") || text==(all?"All":"None")) {
            button->click();
            return;
        }
    }
    check(false,"collision select all / none buttons");
}
void ok() {
    for(auto* box:QApplication::activeModalWidget()->findChildren<QDialogButtonBox*>()) {
        if(auto* button=box->button(QDialogButtonBox::Ok); button && button->isVisible()) {
            button->click();
            return;
        }
    }
    check(false,"dialog buttons");
}
}
int main(int argc,char** argv) {
    QApplication app(argc,argv);
    app.setStyle("Fusion");
    struct Hidden : QObject {
        bool eventFilter(QObject* o,QEvent* e) override {
            if (e->type()==QEvent::Polish && o->isWidgetType() && static_cast<QWidget*>(o)->isWindow())
                static_cast<QWidget*>(o)->setAttribute(Qt::WA_DontShowOnScreen);
            return false;
        }
    } hidden;
    app.installEventFilter(&hidden);
    auto& ui=gt::ui::UiScale::instance();
    ui.initialize();
    ui.applyApplicationFont();
    app.setStyleSheet(ui.globalStyleSheet());
    QTimer watchdog;
    watchdog.setSingleShot(true);
    QObject::connect(&watchdog,&QTimer::timeout,[] {
        if (auto* m=qobject_cast<QMessageBox*>(QApplication::activeModalWidget()))
            std::cerr << m->text().toStdString() << std::endl;
        check(false,"unexpected blocking modal");
    });
    watchdog.start(30000);
    gt::model::GuiModel model;
    const int rail=model.addCuboidNode("rail",{0,0,0},.2,.01,.02,1.);
    const int wheel=model.addCuboidNode("wheel",{0,.01f,0},.02,.02,.02,1.);
    {
        const auto& body=*model.findGeneralizedNode(wheel);
        using Proxy=gt::model::CollisionProxy;
        gt::analysis::RigidContactShape geometry;
        Proxy proxy;
        using gt::analysis::previewCollisionShape;
        check(previewCollisionShape(body,proxy,geometry) && geometry.edges.size()==12,
              "automatic preview uses merged solver hull edges");
        const auto center=geometry.boxCenter.eval();
        const auto half=geometry.boxHalfExtent.eval();
        proxy.shape=Proxy::Shape::Box;
        proxy.boxSize[0]=.037;
        check(previewCollisionShape(body,proxy,geometry) && (geometry.boxCenter-center).norm()<1.e-9 &&
              std::abs(geometry.boxHalfExtent[0]-.0185)<1.e-9 &&
              std::abs(geometry.boxHalfExtent[1]-half[1])<1.e-9,
              "box preview fits unset axes and uses full size for entered values");
        proxy.shape=Proxy::Shape::Sphere;
        check(previewCollisionShape(body,proxy,geometry) && (geometry.sphereCenter-center).norm()<1.e-9 &&
              std::abs(geometry.sphereRadius-half.norm())<1.e-9,"sphere auto fit on translated mesh");
        proxy.radius=.0295;
        check(previewCollisionShape(body,proxy,geometry) && geometry.sphereRadius==.0295,
              "manual sphere radius");
        proxy.shape=Proxy::Shape::Disabled;
        check(!previewCollisionShape(body,proxy,geometry) && geometry.sphereRadius==0.,
              "disabled proxy does not leave stale preview geometry");
    }
    using A=QJsonArray;
    auto contact=gt::model::surfaceFromFaces(model,rail,2,wheel,0,1.e7,0.);
    contact.remove("pick");
    contact.remove("stiffness");
    contact.remove("mu");
    contact["dampingRatio"]=.47;
    gt::analysis::AnalysisTaskState tasks;
    gt::analysis::AnalysisTask task;
    task.typeKey="dynamic"; task.name="Old impact"; task.id=1;
    task.dynamicOptions.rigidBodyContact=true;
    task.dynamicOptions.robotDynamics={{"surfaceContacts",A{contact}},{"motors",A{}}};
    tasks.tasks.push_back(task);
    auto support=gt::analysis::makeDrivenSimulationTask(2,"Support drive");
    support.drivenOptions.contactOptions={{"surfaceContacts",A{contact}}};
    tasks.tasks.push_back(support);
    const auto edit=[&] { return gt::ui::editModelContacts(nullptr,model,tasks); };
    QTimer::singleShot(0,[] {
        auto* unified=widget<QComboBox>("modelDynamicContactMethod");
        auto* e=widget<QLineEdit>("modelContactRestitution");
        check(unified->isVisible() && widget<QCheckBox>("modelRigidBodyContact")->isVisible() &&
              !widget<QComboBox>("pairContactMethod")->isVisible(),"global controls available without a pair");
        check(!unified->currentData().toBool() && !e->isVisible(),"legacy models keep unified contact off");
        unified->setCurrentIndex(1);
        check(e->isVisible() && e->text().isEmpty(),"show optional restitution on demand");
        e->setText("0.25");
        auto* source=widget<QComboBox>("contactTaskSource");
        check(source->count()==2,"dynamic and support task sources");
        source->setCurrentIndex(1);
        widget<QPushButton>("importTaskContacts")->click();
        check(!widget<QCheckBox>("preservePulleyStrain")->isChecked(),"migration retains unstressed length");
        auto* table=widget<QTableWidget>("drivenSurfaceTable");
        check(table->rowCount()==1 && table->columnCount()==7 && table->item(0,5)->text().toDouble()==.47,
              "imported surface parameters");
        check(!(table->item(0,0)->flags()&Qt::ItemIsEditable) &&
              !(table->item(0,2)->flags()&Qt::ItemIsEditable),"pair identity is read only");
        qobject_cast<QDialog*>(QApplication::activeModalWidget())->reject();
    });
    check(!edit() && model.modelContactOptions().isEmpty(),"cancel is side-effect free");
    QTimer::singleShot(0,[] {
        widget<QPushButton>("importTaskContacts")->click();
        QTimer::singleShot(0,[] {
            auto* d=qobject_cast<QDialog*>(QApplication::activeModalWidget());
            check(d && d->objectName()=="contactPickDialog","face picker");
            d->reject();
        });
        widget<QPushButton>("newContactPair")->click();
        ok();
    });
    check(edit(),"accept model contact import");
    auto options=model.modelContactOptions();
    check(options["surfaceContacts"].toArray().first().toObject()==contact,"saved surfaces without pick IDs and absent defaults");
    check(options["rigidBodyContact"].toBool() && !options.contains("motors") &&
          !options.contains("unifiedContact") && !options.contains("contactRestitution"),
          "only contact keys imported, old projects keep absent defaults");
    QTimer::singleShot(0,[] {
        widget<QComboBox>("modelDynamicContactMethod")->setCurrentIndex(1);
        auto* e=widget<QLineEdit>("modelContactRestitution");
        e->setText("1.05");
        widget<QTabWidget>("contactTabs")->setCurrentIndex(2);
        bool warned=false;
        QTimer::singleShot(0,[&] {
            auto* m=qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
            check(m,"invalid restitution warning");
            warned=true;
            m->accept();
        });
        ok();
        check(warned && e->isVisible(),"out of range restitution keeps editor open");
        e->setText("0.2");
        ok();
    });
    check(edit() && model.modelContactOptions()["unifiedContact"]==true &&
          model.modelContactOptions()["contactRestitution"]==.2 &&
          model.modelContactOptions()["surfaceContacts"]==options["surfaceContacts"],
          "switch global policy without changing surface geometry");
    QTimer::singleShot(0,[] {
        auto* table=widget<QTableWidget>("drivenSurfaceTable");
        check(table->rowCount()==1 && widget<QComboBox>("modelDynamicContactMethod")->currentData().toBool() &&
              widget<QLineEdit>("modelContactRestitution")->text().toDouble()==.2,"reopen model");
        auto* method=widget<QComboBox>("pairContactMethod");
        auto* column=qobject_cast<QComboBox*>(table->cellWidget(0,6));
        const auto* mode=widget<QComboBox>("modelDynamicContactMethod");
        const auto* list=widget<QListWidget>("contactPairList");
        const auto* k=widget<QLineEdit>("pairStiffness");
        const auto y=[](const QWidget* w){return w->mapTo(w->window(),QPoint()).y();};
        const auto x=[](const QWidget* w){return w->mapTo(w->window(),QPoint()).x();};
        const auto* friction=widget<QLineEdit>("pairFriction");
        const auto* restitution=widget<QLineEdit>("modelContactRestitution");
        check(y(list)+list->height()<=y(friction) && y(friction)<y(method) && y(k)<y(mode)
              && y(mode)<y(restitution) && y(restitution)<y(widget<QCheckBox>("modelRigidBodyContact")),
              "list above pair settings, dynamics and collision controls");
        check(x(method)==x(mode) && method->width()==mode->width() &&
              x(k)==x(restitution) && k->width()==restitution->width() && x(friction)==x(mode),
              "shared input column for contact settings");
        check(column && method->currentData().toString()=="penalty","legacy default contact method");
        method->setCurrentIndex(method->findData("augmented_lagrangian"));
        check(column->currentData().toString()=="augmented_lagrangian","preview and method column agree");
        auto* damping=widget<QLineEdit>("pairDamping");
        check(!damping->isEnabled() && !(table->item(0,5)->flags()&Qt::ItemIsEditable),
              "fixed restitution takes precedence in both editors");
        auto* e=widget<QLineEdit>("modelContactRestitution");
        e->clear();
        check(damping->isEnabled() && (table->item(0,5)->flags()&Qt::ItemIsEditable),
              "automatic restitution re-enables per-pair damping");
        table->item(0,5)->setText("0.53");
        e->setText("0.2");
        table->item(0,3)->setText("3000000");
        ok();
    });
    check(edit(),"mutate existing pair");
    options=model.modelContactOptions();
    const auto pair=options["surfaceContacts"].toArray().first().toObject();
    check(pair["contactMethod"]=="augmented_lagrangian" && options["unifiedContact"]==true &&
          options["contactRestitution"]==.2,"per-pair settings remain editable with unified dynamics");
    QTimer::singleShot(0,[] {
        widget<QComboBox>("modelDynamicContactMethod")->setCurrentIndex(0);
        check(widget<QLineEdit>("pairDamping")->isEnabled(),"damping restored in legacy mode");
        ok();
    });
    check(edit() && model.modelContactOptions()["unifiedContact"]==false &&
          model.modelContactOptions()["contactRestitution"]==.2,"retain override when temporarily disabled");
    QTimer::singleShot(0,[] {
        widget<QComboBox>("modelDynamicContactMethod")->setCurrentIndex(1);
        auto* e=widget<QLineEdit>("modelContactRestitution");
        check(e->text().toDouble()==.2,"recover disabled override");
        e->clear();
        ok();
    });
    check(edit() && model.modelContactOptions()["unifiedContact"]==true &&
          !model.modelContactOptions().contains("contactRestitution"),"blank input restores automatic restitution");
    check(pair["dampingRatio"].toDouble()==.53 && pair["stiffness"].toDouble()==3.e6,"edited values");
    QTimer::singleShot(0,[]{ok();});
    check(!edit(),"unchanged settings");
    QTimer::singleShot(0,[]{
        inlineControls(false);
        check(widget<QComboBox>("pairContactMethod")->currentData().toString()=="augmented_lagrangian",
              "unlinked faces keep their contact method");
        editFriction("0.12");
        ok();
    });
    check(edit(),"edit imported pair without triangle IDs");
    const auto imported=model.modelContactOptions()["surfaceContacts"].toArray().first().toObject();
    check(!imported.contains("pick") && imported["surfacePair"]==pair["surfacePair"] && imported["mu"]==.12,
          "parameter-only edit preserves stored surfaces");
    QTimer::singleShot(0,[&]{
        QTimer::singleShot(0,[&]{
            auto* view=static_cast<ContactFaceView*>(widget<QWidget>("contactFaceView"));
            view->onFacePicked(rail,2);
            view->onFacePicked(wheel,0);
            ok();
        });
        widget<QPushButton>("editContactPair")->click();
        ok();
    });
    check(edit(),"reselect imported pair on two real bodies");
    const auto relinked=model.modelContactOptions()["surfaceContacts"].toArray().first().toObject();
    check(relinked.contains("pick") && relinked["surfacePair"]==pair["surfacePair"] &&
          relinked["dampingRatio"]==.53 && relinked["mu"]==.12 &&
          relinked["contactMethod"]=="augmented_lagrangian","reselection retains parameters");
    QTimer::singleShot(0,[] {
        using Mode=gt::model::ContactPickMode;
        auto* type=widget<QComboBox>("pairType");
        auto* damping=widget<QLineEdit>("pairDamping");
        damping->clear();
        emit damping->textEdited(damping->text());
        editFriction("0.33");
        type->setCurrentIndex(type->findData(int(Mode::Planar)));
        check(!damping->isVisible() && type->currentData().toInt()==int(Mode::Planar),
              "switch two flat surfaces to planar contact in the main editor");
        type->setCurrentIndex(type->findData(int(Mode::Surface)));
        check(damping->isVisible() && damping->text().isEmpty() &&
              widget<QLineEdit>("pairFriction")->text().toDouble()==.33 &&
              widget<QComboBox>("pairContactMethod")->currentData().toString()=="augmented_lagrangian",
              "switch back to 3D without losing pending pair parameters");
        qobject_cast<QDialog*>(QApplication::activeModalWidget())->reject();
    });
    check(!edit() && model.modelContactOptions()["surfaceContacts"].toArray().first().toObject()==relinked,
          "cancel discards conversions and parameter edits");
    QTimer::singleShot(0,[] {
        auto* box=qobject_cast<QComboBox*>(widget<QTableWidget>("drivenSurfaceTable")->cellWidget(0,6));
        check(box && box->currentData().toString()=="augmented_lagrangian","method restored on reopen");
        box->setCurrentIndex(box->findData("penalty"));
        ok();
    });
    check(edit() && model.modelContactOptions()["surfaceContacts"].toArray().first().toObject()["contactMethod"]=="penalty",
          "restore penalty method from table");
    QWidget owner;
    QCheckBox ground,steps;
    QDoubleSpinBox friction;
    gt::ui::ContactSettingsButton settings(&ground,&friction,&steps,&owner);
    settings.setModel(model);
    gt::analysis::DynamicAnalysisOptions dyn;
    settings.load(dyn);
    QTimer::singleShot(0,[] {
        auto* rigid=widget<QCheckBox>("rigidBodyContact");
        check(rigid->isChecked() && !rigid->isEnabled(),"model switch visible in dynamics");
        ok();
    });
    settings.click();
    settings.save(dyn);
    check(!dyn.rigidBodyContact,"no task-local automatic detection side effect");
    QTimer::singleShot(0,[] {
        widget<QPushButton>("removeContactPair")->click();
        widget<QCheckBox>("modelRigidBodyContact")->setChecked(false);
        ok();
    });
    check(edit(),"remove pair");
    options=model.modelContactOptions();
    check(options.contains("surfaceContacts") && options["surfaceContacts"].toArray().isEmpty(),"explicit empty override");
    check(gt::analysis::resolvedModelContactOptions(model,task.dynamicOptions.robotDynamics)["surfaceContacts"]
              .toArray().isEmpty(),"legacy contacts do not reappear");
    check(tasks.tasks.front().dynamicOptions.robotDynamics["surfaceContacts"].toArray().first().toObject()==contact,
          "old task is unchanged");
    check(!options.contains("pulleys"),"untouched pulley key remains absent");
    auto node=[&](float x,float y) {
        int id=model.addSingleNode("anchor",{x,y,0});
        return model.findGeneralizedNode(id)->subnodes.front().id;
    };
    const std::vector<int> sites{node(-.1f,0),node(0,.1f),node(.1f,0)};
    const int cable=model.addElement("cable",sites,1,"Cable",1000.,.27);
    check(cable>0 && model.setLineElementSection(cable,"Cable","travel",
          {{"pulleyRadius",.012},{"pulleyPlane","XY"},{"pulleySide",1}}),"element pulley");
    QTimer::singleShot(0,[] {
        check(widget<QTableWidget>("drivenPulleyTable")->rowCount()==1,"element pulleys shown");
        ok();
    });
    check(!edit() && !model.modelContactOptions().contains("pulleys"),"viewing preserves inherited defaults");
    QTimer::singleShot(0,[] {
        widget<QPushButton>("clearContactPulleys")->click();
        ok();
    });
    check(edit(),"clear inherited pulley");
    check(model.modelContactOptions().contains("pulleys") &&
          gt::analysis::resolvedModelContactOptions(model)["pulleys"].toArray().isEmpty(),"explicit pulley clearing");
    using Shape=gt::model::CollisionProxy::Shape;
    QString error;
    const auto flat=gt::model::contactFromPick(model,rail,2,wheel,0,{},&error);
    check(flat.contains("facePair") && error.isEmpty(),"two planar clicks");
    check(gt::model::contactFromPick(model,rail,2,rail,0,{},&error).empty() &&
          !error.isEmpty(),"reject same body");
    model.findGeneralizedNodeMutable(rail)->collision.shape=Shape::Sphere;
    for (bool commit:{false,true}) {
        QTimer::singleShot(0,[commit] {
            auto* tabs=openCollisionPage();
            auto* list=widget<QListWidget>("contactBodyList");
            check(list->count()==2,"two collision candidates");
            checkCollisionCount(2);
            list->item(1)->setCheckState(Qt::Unchecked);
            tabs->setCurrentIndex(0);
            openCollisionPage(false);
            check(list->item(1)->checkState()==Qt::Unchecked,"checks survive tab changes");
            checkCollisionCount(1);
            if (commit) ok();
            else qobject_cast<QDialog*>(QApplication::activeModalWidget())->reject();
        });
        check(edit()==commit,"collision proxy draft transaction");
        check(model.findGeneralizedNode(rail)->collision.shape==Shape::Sphere &&
              model.findGeneralizedNode(wheel)->collision.shape==(commit?Shape::Disabled:Shape::Automatic),
              "preserve custom proxy and cancel");
    }

    const auto savedContactSettings=model.modelContactOptions();
    const auto savedRail=model.findGeneralizedNode(rail)->collision;
    const auto savedWheel=model.findGeneralizedNode(wheel)->collision;
    QTimer::singleShot(0,[rail,wheel] {
        auto* tabs=openCollisionPage(false);
        auto* list=widget<QListWidget>("contactBodyList");
        auto* view=static_cast<ContactFaceView*>(widget<QWidget>("collisionBodyPreview"));
        auto* shape=widget<QComboBox>("contactProxyShape");
        auto* radius=widget<QDoubleSpinBox>("contactProxyR");
        auto* isolate=widget<QCheckBox>("isolateCollisionBody");
        check(view->isVisible() && view->onFacePicked && view->onOverviewRequested,
              "collision preview supports picking and overview");
        auto* enabled=widget<QCheckBox>("collisionEnabled");
        auto* automatic=widget<QCheckBox>("modelRigidBodyContact");
        check(enabled->isVisible() && enabled->isChecked()==automatic->isChecked(),
              "both pages use the same collision switch");
        tabs->setCurrentIndex(0);
        automatic->setChecked(true);
        check(enabled->isChecked(),"pair page enables collision body picking");
        automatic->setChecked(false);
        check(!enabled->isChecked(),"pair page disables collision body picking");
        tabs->setCurrentIndex(1);
        checkCollisionCount(1);
        view->onFacePicked(wheel,0);
        check(list->currentRow()==1 && list->item(1)->checkState()==Qt::Unchecked &&
              shape->currentIndex()==0,"disabled collision preview only locates a body");
        checkCollisionCount(1);
        enabled->click();
        check(automatic->isChecked(),"collision page enables the model switch");
        enabled->click();
        tabs->setCurrentIndex(0);
        automatic->click();
        check(tabs->currentIndex()==1 && enabled->isChecked(),"enabling collision opens the body tab");
        QApplication::processEvents();
        const auto click=[](QWidget* target,QPointF p) {
            QMouseEvent press(QEvent::MouseButtonPress,p,target->mapToGlobal(p),Qt::LeftButton,
                              Qt::LeftButton,Qt::NoModifier);
            QApplication::sendEvent(target,&press);
            QMouseEvent release(QEvent::MouseButtonRelease,p,target->mapToGlobal(p),Qt::LeftButton,
                                Qt::NoButton,Qt::NoModifier);
            QApplication::sendEvent(target,&release);
        };
        const auto second=list->visualItemRect(list->item(1));
        const QPoint indicator(second.left()+gt::ui::dp(15),second.center().y());
        click(list->viewport(),second.center());
        checkCollisionCount(2);
        click(list->viewport(),indicator);
        checkCollisionCount(1);
        click(list->viewport(),indicator);
        checkCollisionCount(2);
        click(list->viewport(),second.center());
        checkCollisionCount(1);
        const QPointF projected=view->trianglePosition(rail,2);
        check(view->rect().contains(projected.toPoint()),"projected model body on screen");
        click(view,projected);
        check(list->currentRow()>=0,"picking updates current item");
        const auto toggled=list->currentRow();
        checkCollisionCount(toggled==0?0:2);
        click(view,projected);
        checkCollisionCount(1);
        list->setCurrentRow(0);
        checkCollisionCount(1);
        view->onFacePicked(wheel,0);
        check(list->currentRow()==1 && list->item(1)->checkState()==Qt::Checked,
              "a single preview click both focuses and checks the body");
        checkCollisionCount(2);
        view->onFacePicked(wheel,0);
        check(list->currentRow()==1 && list->item(1)->checkState()==Qt::Unchecked,
              "a second preview click unchecks the current body");
        checkCollisionCount(1);
        shape->setCurrentIndex(1);
        auto* x=widget<QDoubleSpinBox>("contactProxyX");
        check(x->isVisible() && !radius->isVisible(),"box shape shows size fields");
        x->setValue(37.);
        checkCollisionCount(2);
        list->setCurrentRow(0);
        check(shape->currentIndex()==2 && radius->isVisible() && !x->isVisible(),
              "list selection restores sphere controls");
        checkCollisionCount(2);
        view->onFacePicked(wheel,0);
        check(list->currentRow()==1 && shape->currentIndex()==1 && x->value()==37. &&
              list->item(1)->checkState()==Qt::Unchecked,"unchecking preserves edited box dimensions");
        shape->setCurrentIndex(2);
        radius->setValue(29.5);
        view->onFacePicked(rail,2);
        check(list->currentRow()==0 && radius->value()==0. && list->item(0)->checkState()==Qt::Unchecked,
              "selection keeps sphere radii independent");
        list->setCurrentRow(1);
        check(radius->value()==29.5 && list->item(1)->checkState()==Qt::Checked,
              "list selection restores radius without toggling the body");
        checkCollisionCount(1);
        widget<QPushButton>("focusCollisionBody")->click();
        isolate->setChecked(true);
        widget<QPushButton>("collisionOverview")->click();
        check(!isolate->isChecked() && list->currentRow()==1,"overview clears isolation, keeps selection");
        isolate->setChecked(true);
        const auto pos=view->rect().center();
        QMouseEvent dbl(QEvent::MouseButtonDblClick,QPointF(pos),QPointF(view->mapToGlobal(pos)),
                        Qt::LeftButton,Qt::LeftButton,Qt::NoModifier);
        QApplication::sendEvent(view,&dbl);
        check(!isolate->isChecked(),"double-click returns to all bodies");
        selectCollisionBodies(false);
        checkCollisionCount(0);
        view->onFacePicked(rail,2);
        check(list->currentRow()==0 && list->item(0)->checkState()==Qt::Checked,
              "body can be picked again after clearing all");
        checkCollisionCount(1);
        view->onFacePicked(rail,2);
        checkCollisionCount(0);
        selectCollisionBodies(true);
        checkCollisionCount(2);
        list->item(0)->setCheckState(Qt::Unchecked);
        checkCollisionCount(1);
        tabs->setCurrentIndex(2);
        tabs->setCurrentIndex(3);
        tabs->setCurrentIndex(0);
        openCollisionPage();
        list->setCurrentRow(1);
        check(shape->currentIndex()==2 && radius->value()==29.5 &&
              list->item(0)->checkState()==Qt::Unchecked,"proxy draft survives all tabs");
        enabled->click();
        check(!automatic->isChecked(),"collision page disables the model switch");
        qobject_cast<QDialog*>(QApplication::activeModalWidget())->reject();
    });
    check(!edit() && model.modelContactOptions()==savedContactSettings &&
          model.findGeneralizedNode(rail)->collision==savedRail &&
          model.findGeneralizedNode(wheel)->collision==savedWheel,
          "cancel main contact editor discards dimensions, radius and checked states");
    QTimer::singleShot(0,[] {
        auto* tabs=openCollisionPage();
        auto* list=widget<QListWidget>("contactBodyList");
        list->setCurrentRow(1);
        check(list->item(1)->checkState()==Qt::Unchecked,"reopen after cancel restores disabled body");
        widget<QComboBox>("contactProxyShape")->setCurrentIndex(2);
        widget<QDoubleSpinBox>("contactProxyR")->setValue(29.5);
        check(list->item(1)->checkState()==Qt::Checked,"setting an explicit shape enables its proxy");
        tabs->setCurrentIndex(0);
        ok();
    });
    check(edit(),"proxy radius edit");
    check(model.findGeneralizedNode(wheel)->collision.shape==Shape::Sphere &&
          std::abs(model.findGeneralizedNode(wheel)->collision.radius-.0295)<1.e-14,"mm proxy sphere");
    {
        using Mode=gt::model::ContactPickMode;
        auto demo=model;
        const int ball=demo.addSphereNode("ball",{0,0,.03f},.02,12,24,1.);
        const auto editDemo=[&] { return gt::ui::editModelContacts(nullptr,demo,{}); };
        const auto current=[&] { return demo.modelContactOptions()["surfaceContacts"].toArray().first().toObject(); };
        QTimer::singleShot(0,[&] {
            QTimer::singleShot(0,[&] {
                auto* mode=widget<QComboBox>("contactPairType");
                check(mode->currentData().toInt()==int(Mode::Auto),"automatic surface recognition");
                auto* view=static_cast<ContactFaceView*>(widget<QWidget>("contactFaceView"));
                view->onFacePicked(rail,2);
                view->onFacePicked(ball,8);
                ok();
            });
            widget<QPushButton>("newContactPair")->click();
            check(widget<QListWidget>("contactPairList")->count()==1,"one selected surface pair");
            auto* damping=widget<QLineEdit>("pairDamping");
            check(damping->isVisible() && damping->isEnabled(),"surface damping visible");
            damping->setText("0.32");
            emit damping->textEdited(damping->text());
            ok();
        });
        check(editDemo(),"create 3D contact via real picker");
        const auto original=current();
        check(original["surfacePair"].toObject()["slave"].toObject()["kind"]=="sphere" &&
              original["dampingRatio"]==.32 && !original.contains("points"),"no phantom analytic fields");
        QTimer::singleShot(0,[&] {
            auto* preview=static_cast<ContactFaceView*>(widget<QWidget>("contactFaceView"));
            check(preview->contactContains(original,ball,72),"whole selected sphere highlighted in preview");
            inlineControls(true);
            auto* mode=widget<QComboBox>("pairType");
            check(mode->currentData().toInt()==int(Mode::Surface),"reopen in explicit 3D mode");
            bool warned=false;
            QTimer::singleShot(0,[&] {
                auto* message=qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
                check(message,"invalid surface conversion warning");
                warned=true;
                message->accept();
            });
            mode->setCurrentIndex(mode->findData(int(Mode::Planar)));
            check(warned && mode->currentData().toInt()==int(Mode::Surface) &&
                  widget<QLineEdit>("pairDamping")->text().toDouble()==.32,
                  "invalid planar conversion restores original geometry and damping");
            mode->setCurrentIndex(mode->findData(int(Mode::Auto)));
            check(mode->currentData().toInt()==int(Mode::Surface),"automatic resolves to 3D for the sphere");
            widget<QCheckBox>("pairReverse")->setChecked(true);
            editFriction("0.26");
            ok();
        });
        check(editDemo(),"edit finite surface and reverse normal");
        const auto updated=current();
        check(updated["pick"].toObject()["reverse"].toBool() && updated["mu"]==.26 &&
              updated["dampingRatio"]==.32,"3D edit preserves damping");
        QTimer::singleShot(0,[]{
            inlineControls(true);
            auto* reverse=widget<QCheckBox>("pairReverse");
            check(reverse->isChecked(),"reopen reversed contact");
            auto* isolate=widget<QCheckBox>("previewIsolate");
            isolate->setChecked(true);
            widget<QPushButton>("contactOverview")->click();
            check(!isolate->isChecked(),"overview restores the full model");
            reverse->click();
            editFriction("0.49");
            widget<QComboBox>("pairContactMethod")->setCurrentIndex(1);
            qobject_cast<QDialog*>(QApplication::activeModalWidget())->reject();
        });
        check(!editDemo() && current()==updated,"cancel restores orientation, method and friction");
        QTimer::singleShot(0,[]{ok();});
        check(!editDemo() && current()==updated,"unchanged surface round trip");
    }
    const auto sample=qEnvironmentVariable("CGCS_CONTACT_SAMPLE");
    if (!sample.isEmpty()) {
        gt::io::ProjectWorkspace ws;
        // Large saved histories can take longer to load than the watchdog
        // budget for UI events. Time only the modal interactions.
        watchdog.stop();
        check(gt::io::ProjectFileService::loadProjectWorkspace(sample,ws,&error),"load drop");
        watchdog.start(30000);
        const auto source=ws.modellingModel.modelContactOptions();
        const auto rows=source["surfaceContacts"].toArray();
        check(rows.size()==5,"drop contact count");
        for(int i=0;i<4;++i) {
            const auto row=rows.at(i).toObject();
            const auto picks=row["pick"].toObject();
            const auto picked=gt::model::contactFromPick(ws.modellingModel,row["slaveBody"].toInt(),
                picks["slave"].toInt(),row["masterBody"].toInt(),picks["master"].toInt(),row,&error);
            const auto stored=row["surfacePair"].toObject(), again=picked["surfacePair"].toObject();
            check(picked["masterBody"]==row["masterBody"] && picked["slaveBody"]==row["slaveBody"] &&
                  again["master"].toObject()["points"]==stored["master"].toObject()["points"] &&
                  again["slave"].toObject()["radius"]==stored["slave"].toObject()["radius"] &&
                  picked["dampingRatio"]==row["dampingRatio"],"reverse pick order, exact CAD geometry");
        }
        auto save=[&](QString name){
            if (argc>1) {
                auto dir=QDir(QString::fromLocal8Bit(argv[1]));
                dir.mkpath(".");
                check(QApplication::activeModalWidget()->grab().save(dir.filePath(name)),"save screenshot");
            }
        };
        std::vector<gt::model::CollisionProxy> originalProxies;
        for (const auto& body:ws.modellingModel.generalizedNodes()) originalProxies.push_back(body.collision);
        QTimer::singleShot(80,[&] {
            openCollisionPage();
            QTimer::singleShot(550,[&] {
                auto* bodies=widget<QListWidget>("contactBodyList");
                auto* preview=static_cast<ContactFaceView*>(widget<QWidget>("collisionBodyPreview"));
                check(bodies->count()==6 && preview->isVisible() &&
                      !widget<QCheckBox>("isolateCollisionBody")->isChecked(),
                      "show the complete six-body structure on entry");
                widget<QCheckBox>("collisionEnabled")->setChecked(true);
                selectCollisionBodies(false);
                preview->onFacePicked(rows.at(0).toObject()["masterBody"].toInt(),0);
                preview->onFacePicked(rows.at(0).toObject()["slaveBody"].toInt(),0);
                checkCollisionCount(2);
                widget<QPushButton>("collisionOverview")->click();
                QTimer::singleShot(550,[&,bodies] {
                    save("Bodies.png");
                    bodies->setCurrentRow(5);
                    widget<QComboBox>("contactProxyShape")->setCurrentIndex(2);
                    widget<QDoubleSpinBox>("contactProxyR")->setValue(29.5);
                    widget<QPushButton>("focusCollisionBody")->click();
                    QTimer::singleShot(550,[&,bodies] {
                        save("BodySphere.png");
                        bodies->setCurrentRow(1);
                        bodies->item(1)->setCheckState(Qt::Checked);
                        widget<QComboBox>("contactProxyShape")->setCurrentIndex(1);
                        for (const auto* dimension:{"contactProxyX","contactProxyY","contactProxyZ"})
                            widget<QDoubleSpinBox>(dimension)->setValue(0.);
                        widget<QPushButton>("focusCollisionBody")->click();
                        QTimer::singleShot(550,[&,bodies] {
                            save("BodyBox.png");
                            bodies->setCurrentRow(0);
                            bodies->item(0)->setCheckState(Qt::Checked);
                            widget<QComboBox>("contactProxyShape")->setCurrentIndex(0);
                            widget<QCheckBox>("isolateCollisionBody")->setChecked(true);
                            widget<QPushButton>("focusCollisionBody")->click();
                            QTimer::singleShot(550,[&] {
                                save("BodyHull.png");
                                qobject_cast<QDialog*>(QApplication::activeModalWidget())->reject();
                            });
                        });
                    });
                });
            });
        });
        check(!gt::ui::editModelContacts(nullptr,ws.modellingModel,ws.analysisTaskState),
              "cancel the sample collision preview session");
        check(ws.modellingModel.modelContactOptions()==source,"preview leaves contact settings intact");
        size_t bodyIndex=0;
        for (const auto& body:ws.modellingModel.generalizedNodes())
            check(body.collision==originalProxies.at(bodyIndex++),"preview leaves collision proxies intact");
        QTimer::singleShot(80,[&]{
            auto* list=widget<QListWidget>("contactPairList");
            check(list->count()==5 && list->isVisible(), "contact list visible");
            check(!widget<QTableWidget>("drivenSurfaceTable")->isVisible(),"parameters in separate tab");
            save("Browser.png");
            auto* d=QApplication::activeModalWidget();
            auto* tabs=widget<QTabWidget>("contactTabs");
            auto* method=widget<QComboBox>("modelDynamicContactMethod");
            auto* e=widget<QLineEdit>("modelContactRestitution");
            const auto oldSize=d->size();
            check(widget<QLabel>("selectedContactPair")->text().endsWith("01"),"current pair in form heading");
            const auto originalMode=method->currentIndex();
            const auto previousE=e->text();
            method->setCurrentIndex(1);
            e->setText("0.3");
            const auto* damping=widget<QLineEdit>("pairDamping");
            check(!damping->isEnabled() && widget<QComboBox>("pairContactMethod")->isEnabled(),
                  "only damping is bypassed");
            save("Unified.png");
            tabs->setCurrentIndex(2);
            auto* table=widget<QTableWidget>("drivenSurfaceTable");
            check(table->horizontalHeader()->visualIndex(6)<table->horizontalHeader()->visualIndex(3),
                  "static method and stiffness grouped");
            save("Table.png");
            for (int col=0;col<3;++col) {
                tabs->setCurrentIndex(2);
                emit table->cellDoubleClicked(1+col,col);
                check(tabs->currentIndex()==0 && list->currentRow()==1+col,
                      "double-click pair identity returns to the corresponding pair");
            }
            list->setCurrentRow(0);
            method->setCurrentIndex(0);
            check(!e->isVisible() && damping->isEnabled(),"per-pair mode restores damping");
            d->resize(gt::ui::dp(840),gt::ui::dp(560));
            save("Compact.png");
            method->setCurrentIndex(1);
            check(e->isVisible() && !damping->isEnabled() && e->text()=="0.3","switch retains the override");
            save("CompactUnified.png");
            d->resize(oldSize);
            method->setCurrentIndex(originalMode);
            e->setText(previousE);
            tabs->setCurrentIndex(3);
            save("Pulleys.png");
            tabs->setCurrentIndex(0);
            auto* view=static_cast<ContactFaceView*>(widget<QWidget>("contactFaceView"));
            const auto row=rows[2].toObject();
            view->onFacePicked(row["slaveBody"].toInt(),row["pick"].toObject()["slave"].toInt());
            check(list->currentRow()==2 && widget<QLabel>("selectedContactPair")->text().endsWith("03"),
                  "preview click selects contact and updates the form heading");
            auto* isolate=widget<QCheckBox>("previewIsolate");
            isolate->setChecked(true);
            widget<QPushButton>("contactOverview")->click();
            check(!isolate->isChecked(),"overview clears isolation");
            QTimer::singleShot(550,[&,list]{
                save("Overview.png");
                list->setCurrentRow(4);
                QTimer::singleShot(550,[&,list] {
                    save("Impact.png");
                    editFriction("0.067");
                    list->setCurrentRow(1);
                    QTimer::singleShot(550,[&]{
                        save("Roller.png");
                        ok();
                    });
                });
            });
        });
        check(gt::ui::editModelContacts(nullptr,ws.modellingModel,ws.analysisTaskState),"edit preview parameter");
        auto actual=ws.modellingModel.modelContactOptions()["surfaceContacts"].toArray();
        auto modified=rows.at(4).toObject();
        modified["mu"]=.067;
        check(actual[4].toObject()==modified,"edit selected contact only");
        actual[4]=rows[4];
        check(actual==rows,"other contacts unchanged");
        QTimer::singleShot(80,[&] {
            widget<QListWidget>("contactPairList")->setCurrentRow(0);
            inlineControls(true);
            check(widget<QComboBox>("pairType")->currentData().toInt()==int(gt::model::ContactPickMode::Surface),
                  "finite CAD surface on reopen");
            editFriction("0.025");
            widget<QCheckBox>("previewIsolate")->setChecked(true);
            QTimer::singleShot(520,[&] {
                check(widget<QCheckBox>("previewIsolate")->isChecked(),"isolate selected surface");
                save("Isolated.png");
                widget<QPushButton>("contactOverview")->click();
                check(!widget<QCheckBox>("previewIsolate")->isChecked(),"clear isolated preview");
                QTimer::singleShot(520,[&] {
                    save("SurfacePair.png");
                    ok();
                });
            });
        });
        check(gt::ui::editModelContacts(nullptr,ws.modellingModel,ws.analysisTaskState),"edit CAD surface parameters");
        const auto first=ws.modellingModel.modelContactOptions()["surfaceContacts"].toArray().first().toObject();
        const auto old=rows[0].toObject();
        check(first["mu"]==.025 &&
              first["surfacePair"].toObject()["master"].toObject()["points"]==
                  old["surfacePair"].toObject()["master"].toObject()["points"] &&
              first["dampingRatio"]==old["dampingRatio"],"exact finite surface and damping preserved");
    }
    std::cout << "PASS model contact dialog" << std::endl;
    return 0;
}
