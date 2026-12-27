// tests/run_solid_modeling_integration_tests.py --source tests/ModelContactDialogTests.cpp
#include "analysis/AnalysisTaskTypes.h"
#include "analysis/ModelContactOptions.h"
#include "dialogs/ContactSettingsDialog.h"
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "dialogs/ModelContactDialog.h"
#include "dialogs/ContactFaceView.h"
#include "io/ProjectFileService.h"
#include "model/ContactPairPick.h"
#include "ui/UiScale.h"
#include <QListWidget>
#include <QLineEdit>
#include <QDir>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QMessageBox>
#include <QPushButton>
#include <QTableWidget>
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
void ok() {
    auto* box = QApplication::activeModalWidget()->findChild<QDialogButtonBox*>();
    check(box,"dialog buttons");
    box->button(QDialogButtonBox::Ok)->click();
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
    using A=QJsonArray;
    const QJsonObject contact{{"rail",rail},{"roller",wheel},{"center",A{0,.01,0}},{"radius",.01},
                              {"points",A{A{-.1,.01},A{0,0},A{.1,.01}}},{"dampingRatio",.47}};
    gt::analysis::AnalysisTaskState tasks;
    gt::analysis::AnalysisTask task;
    task.typeKey="dynamic"; task.name="Old impact"; task.id=1;
    task.dynamicOptions.rigidBodyContact=true;
    task.dynamicOptions.robotDynamics={{"profileContacts",A{contact}},{"motors",A{}}};
    tasks.tasks.push_back(task);
    const auto edit=[&] { return gt::ui::editModelContacts(nullptr,model,tasks); };
    QTimer::singleShot(0,[] {
        check(widget<QComboBox>("contactTaskSource")->count()==1,"legacy source");
        widget<QPushButton>("importTaskContacts")->click();
        check(!widget<QCheckBox>("preservePulleyStrain")->isChecked(),"migration retains unstressed length");
        auto* table=widget<QTableWidget>("drivenProfileTable");
        check(table->rowCount()==1 && table->item(0,9)->text().toDouble()==.47,"imported damping");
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
    check(options["profileContacts"].toArray().first().toObject()==contact,"legacy centre without site and absent defaults");
    check(options["rigidBodyContact"].toBool() && !options.contains("motors"),"only contact keys imported");
    QTimer::singleShot(0,[] {
        auto* table=widget<QTableWidget>("drivenProfileTable");
        check(table->rowCount()==1,"reopen model");
        table->item(0,9)->setText("0.53");
        table->item(0,6)->setText("3000000");
        ok();
    });
    check(edit(),"mutate existing pair");
    options=model.modelContactOptions();
    const auto pair=options["profileContacts"].toArray().first().toObject();
    check(pair["dampingRatio"].toDouble()==.53 && pair["stiffness"].toDouble()==3.e6,"edited values");
    QTimer::singleShot(0,[]{ok();});
    check(!edit(),"unchanged settings");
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
    check(options.contains("profileContacts") && options["profileContacts"].toArray().isEmpty(),"explicit empty override");
    check(gt::analysis::resolvedModelContactOptions(model,task.dynamicOptions.robotDynamics)["profileContacts"]
              .toArray().isEmpty(),"legacy contacts do not reappear");
    check(tasks.tasks.front().dynamicOptions.robotDynamics["profileContacts"].toArray().first().toObject()==contact,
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
            QTimer::singleShot(0,[] {
                auto* list=widget<QListWidget>("contactBodyList");
                check(list->count()==2,"two collision candidates");
                list->item(1)->setCheckState(Qt::Unchecked);
                ok();
            });
            widget<QPushButton>("contactBodyFilter")->click();
            if (commit) ok();
            else qobject_cast<QDialog*>(QApplication::activeModalWidget())->reject();
        });
        check(edit()==commit,"collision proxy draft transaction");
        check(model.findGeneralizedNode(rail)->collision.shape==Shape::Sphere &&
              model.findGeneralizedNode(wheel)->collision.shape==(commit?Shape::Disabled:Shape::Automatic),
              "preserve custom proxy and cancel");
    }

    QTimer::singleShot(0,[] {
        QTimer::singleShot(0,[] {
            auto* list=widget<QListWidget>("contactBodyList");
            list->setCurrentRow(1);
            widget<QComboBox>("contactProxyShape")->setCurrentIndex(2);
            widget<QDoubleSpinBox>("contactProxyR")->setValue(29.5);
            check(list->item(1)->checkState()==Qt::Checked,"setting an explicit shape enables its proxy");
            ok();
        });
        widget<QPushButton>("contactBodyFilter")->click();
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
        const auto current=[&] { return demo.modelContactOptions()["profileContacts"].toArray().first().toObject(); };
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
            QTimer::singleShot(0,[&] {
                auto* mode=widget<QComboBox>("contactPairType");
                check(mode->currentData().toInt()==int(Mode::Surface),"reopen in explicit 3D mode");
                widget<QCheckBox>("contactReverse")->setChecked(true);
                widget<QDoubleSpinBox>("faceMu")->setValue(.26);
                ok();
            });
            widget<QPushButton>("contactPairOptions")->click();
            ok();
        });
        check(editDemo(),"edit finite surface and reverse normal");
        const auto updated=current();
        check(updated["pick"].toObject()["reverse"].toBool() && updated["mu"]==.26 &&
              updated["dampingRatio"]==.32,"3D edit preserves damping");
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
        const auto rows=source["profileContacts"].toArray();
        check(rows.size()==5,"drop contact count");
        for(int i=0;i<4;++i) {
            const auto row=rows.at(i).toObject();
            const auto picks=row["pick"].toObject();
            const auto picked=gt::model::contactFromPick(ws.modellingModel,row["roller"].toInt(),
                picks["slave"].toInt(),row["rail"].toInt(),picks["master"].toInt(),row,&error);
            check(picked==row,"reverse pick order, exact CAD geometry");
        }
        auto save=[&](QString name){
            if (argc>1) {
                auto dir=QDir(QString::fromLocal8Bit(argv[1]));
                dir.mkpath(".");
                check(QApplication::activeModalWidget()->grab().save(dir.filePath(name)),"save screenshot");
            }
        };
        QTimer::singleShot(80,[&]{
            auto* list=widget<QListWidget>("contactPairList");
            check(list->count()==5 && list->isVisible(), "contact list visible");
            check(!widget<QTableWidget>("drivenProfileTable")->isVisible(),"parameters in separate tab");
            save("Browser.png");
            QTimer::singleShot(40,[&] {
                auto* bodies=widget<QListWidget>("contactBodyList");
                bodies->item(1)->setCheckState(Qt::Checked);
                bodies->setCurrentRow(5);
                widget<QComboBox>("contactProxyShape")->setCurrentIndex(2);
                widget<QDoubleSpinBox>("contactProxyR")->setValue(29.5);
                save("Bodies.png");
                qobject_cast<QDialog*>(QApplication::activeModalWidget())->reject();
            });
            widget<QPushButton>("contactBodyFilter")->click();
            auto* view=static_cast<ContactFaceView*>(widget<QWidget>("contactFaceView"));
            const auto row=rows[2].toObject();
            view->onFacePicked(row["roller"].toInt(),row["pick"].toObject()["slave"].toInt());
            check(list->currentRow()==2,"preview click selects contact");
            widget<QPushButton>("contactOverview")->click();
            QTimer::singleShot(550,[&,list]{
                save("Overview.png");
                list->setCurrentRow(4);
                QTimer::singleShot(550,[&,list] {
                    save("Impact.png");
                    auto* edit=widget<QLineEdit>("pairFriction");
                    edit->setText("0.067");
                    emit edit->textEdited(edit->text());
                    list->setCurrentRow(1);
                    QTimer::singleShot(550,[&]{
                        save("Roller.png");
                        ok();
                    });
                });
            });
        });
        check(gt::ui::editModelContacts(nullptr,ws.modellingModel,ws.analysisTaskState),"edit preview parameter");
        auto actual=ws.modellingModel.modelContactOptions()["profileContacts"].toArray();
        auto modified=rows.at(4).toObject();
        modified["mu"]=.067;
        check(actual[4].toObject()==modified,"edit selected contact only");
        actual[4]=rows[4];
        check(actual==rows,"other contacts unchanged");
        if (!rows.at(0).toObject().contains("surfacePair")) {
            QTimer::singleShot(80,[&] {
                widget<QListWidget>("contactPairList")->setCurrentRow(0);
                QTimer::singleShot(60,[&] {
                    using Mode=gt::model::ContactPickMode;
                    auto* mode=widget<QComboBox>("contactPairType");
                    check(mode->currentData().toInt()==int(Mode::Analytic),"old profile remains analytical on reopen");
                    mode->setCurrentIndex(mode->findData(int(Mode::Surface)));
                    save("SurfaceOptions.png");
                    ok();
                });
                widget<QPushButton>("contactPairOptions")->click();
                QTimer::singleShot(520,[&] {
                    save("SurfacePair.png");
                    ok();
                });
            });
            check(gt::ui::editModelContacts(nullptr,ws.modellingModel,ws.analysisTaskState),"convert analytical to 3D");
            const auto first=ws.modellingModel.modelContactOptions()["profileContacts"].toArray().first().toObject();
            const auto old=rows[0].toObject();
            check(!first.contains("points") &&
                  first["surfacePair"].toObject()["master"].toObject()["points"]==old["points"] &&
                  first["dampingRatio"]==old["dampingRatio"],"analytic points and damping preserved");
        }
    }
    std::cout << "PASS model contact dialog" << std::endl;
    return 0;
}
