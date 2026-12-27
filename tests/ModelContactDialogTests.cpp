// tests/run_solid_modeling_integration_tests.py --source tests/ModelContactDialogTests.cpp
#include "analysis/AnalysisTaskTypes.h"
#include "analysis/ModelContactOptions.h"
#include "dialogs/ContactSettingsDialog.h"
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "dialogs/ModelContactDialog.h"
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
    QTimer::singleShot(10000,[] {
        if (auto* m=qobject_cast<QMessageBox*>(QApplication::activeModalWidget()))
            std::cerr << m->text().toStdString() << std::endl;
        check(false,"unexpected blocking modal");
    });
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
    std::cout << "PASS model contact dialog" << std::endl;
    return 0;
}
