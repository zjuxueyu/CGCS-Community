// Included by AiGuideProjectsTests. Exercise the real modal dialogs,
// including a mouse hit on each of the two picked meshes.
#pragma once
#include "dialogs/RollerGuideDialog.h"
#include "dialogs/ContactFaceView.h"
#include "dialogs/ModelContactDialog.h"
#include "dialogs/SteppedDriveAdapter.h"
#include "analysis/ModelContactOptions.h"
#include "model/FaceSelection.h"
#include "model/ContactPairPick.h"
#include <iostream>
#include <QApplication>
#include <QTimer>
#include <QComboBox>
#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPushButton>
#include <QTableWidget>

namespace guide_ui {
inline void verify(bool condition,const char* step) {
    std::cout<<step<<" "<<(condition?"ok":"failed")<<std::endl;
    if(!condition) std::_Exit(2);
}
template<class T> T* get(QWidget* owner,const char* name) {
    auto* item=owner->findChild<T*>(name);
    if(!item) verify(false,name);
    return item;
}
inline void exercise(gt::io::ProjectWorkspace& ws,const QString& drawings,const QString& folder,int count) {
    QTimer::singleShot(70,[&]{
        auto* w=QApplication::activeModalWidget();
        get<QLineEdit>(w,"upperFile")->setText(drawings+"/1010加工_上部.igs");
        get<QLineEdit>(w,"lowerFile")->setText(drawings+"/1215下半部分结构.igs");
        get<QDoubleSpinBox>(w,"stepCount")->setValue(count);
        get<QPushButton>(w,"guidePreview")->click();
        QApplication::processEvents();
        std::cout<<get<QLabel>(w,"guideStatus")->text().toStdString()<<std::endl;
        verify(get<QComboBox>(w,"guidePairs")->count()==4,"native import and four faces");
        w->grab().save(folder+"/Assembly.png");
        get<QPushButton>(w,"guideCreate")->click();
    });
    verify(gt::ui::createRollerGuide(nullptr,ws),"create guide through GUI");
    auto& task=ws.analysisTaskState.tasks[0];
    const auto expected=ws.modellingModel.modelContactOptions()["surfaceContacts"].toArray();
    verify(expected.size()==4,"four contacts in structure");
    QString error;
    verify(gt::model::setModelContactOptions(ws.modellingModel,{},&error,false),"start without explicit contacts");
    QTimer::singleShot(50,[&] {
        auto* w=QApplication::activeModalWidget();
        auto* table=get<QTableWidget>(w,"drivenSurfaceTable");
        for(int i=0;i<4;++i) {
            QTimer::singleShot(50,[&,i]{
                auto* d=QApplication::activeModalWidget();
                auto* mode=get<QComboBox>(d,"contactPairType");
                verify(mode->currentData().toInt()==int(gt::model::ContactPickMode::Auto),"default automatic");
                verify(mode->count()==3 && mode->findData(int(gt::model::ContactPickMode::Surface))>=0 &&
                       mode->findData(int(gt::model::ContactPickMode::Planar))>=0,"three selection modes");
                auto* filter=get<QComboBox>(d,"contactPart");
                auto* features=get<QComboBox>(d,"contactFeature");
                auto* view=static_cast<ContactFaceView*>(get<QWidget>(d,"contactFaceView"));
                const auto row=expected.at(i).toObject();
                for(int k:{0,1}) {
                    int id=row[k?"slaveBody":"masterBody"].toInt();
                    int t=row["pick"].toObject()[k?"slave":"master"].toInt();
                    const auto* body=ws.modellingModel.findGeneralizedNode(id);
                    const auto f=gt::model::namedContactFace(*body,t);
                    verify(f["kind"]==(k?"cylinder":"extrusion"),"native CAD working surface");
                    auto ids=f["triangles"].toArray();
                    if(i==0) {
                        for(int j=0;j<filter->count();++j) {
                            const auto part=filter->itemData(j).toJsonObject();
                            const int x=body->meshFaces[t][0],first=part["first"].toInt(-1);
                            if(part["id"].toInt()==id && x>=first && x<first+part["count"].toInt()) {
                                filter->setCurrentIndex(j);break;
                            }
                        }
                        auto event=view->onFacePicked;
                        bool hit=false;
                        view->onFacePicked=[&](int who,int face) {
                            if(who==id && ids.contains(face)) {hit=true;event(who,face);}
                        };
                        QApplication::processEvents();
                        for(auto tri:ids) {
                            QPointF pt=view->trianglePosition(id,tri.toInt());
                            for(auto type:{QEvent::MouseButtonPress,QEvent::MouseButtonRelease}) {
                                QMouseEvent ev(type,pt,view->mapToGlobal(pt),Qt::LeftButton,
                                    type==QEvent::MouseButtonPress?Qt::LeftButton:Qt::NoButton,Qt::NoModifier);
                                QApplication::sendEvent(view,&ev);
                            }
                            if(hit) break;
                        }
                        view->onFacePicked=event;
                        verify(hit,k?"mouse hit on roller":"mouse hit on track");
                    } else {
                        bool used=false;
                        for(int j=1;j<features->count();++j) {
                            const auto entry=features->itemData(j).toJsonObject();
                            if(entry["id"]==id && ids.contains(entry["t"])) {
                                features->activated(j);used=true;break;
                            }
                        }
                        verify(used,"named face selected");
                    }
                }
                filter->setCurrentIndex(0);
                get<QDoubleSpinBox>(d,"faceMu")->setValue(row["mu"].toDouble());
                get<QDoubleSpinBox>(d,"faceStiffness")->setValue(row["stiffness"].toDouble());
                auto* ok=d->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok);
                std::cout<<get<QLabel>(d,"pickedContactSummary")->text().toStdString()<<std::endl;
                verify(ok->isEnabled(),"valid pair");
                if(i==0) {
                    d->grab().save(folder+"/Pick.png");
                    get<QCheckBox>(d,"contactIsolate")->click();
                    d->grab().save(folder+"/Selected.png");
                }
                ok->click();
            });
            get<QPushButton>(w,"newContactPair")->click();
        }
        verify(table->rowCount()==4,"all contacts inserted");
        auto* list=get<QComboBox>(w,"pulleyCablePicker");
        verify(list->count()==1,"choose a continuous cable");
        for(auto* b:list->parentWidget()->findChildren<QPushButton*>())
            if(b->text().contains("选用") || b->text()=="Use cable") {b->click();break;}
        verify(get<QTableWidget>(w,"drivenPulleyTable")->rowCount()==1,"pulley assigned");
        w->grab().save(folder+"/Pairs.png");
        w->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->click();
    });
    verify(gt::ui::editModelContacts(nullptr,ws.modellingModel,ws.analysisTaskState),"edit structure contacts");
    auto result=task;
    verify(gt::ui::importSteppedDrive(ws.modellingModel,result).isEmpty(),"load guide stroke");
    const auto resolved=gt::analysis::resolvedModelContactOptions(ws.modellingModel,result.dynamicOptions.robotDynamics);
    verify(resolved.value("surfaceContacts")==ws.modellingModel.modelContactOptions().value("surfaceContacts"),
           "structure controls contact geometry");
    verify(gt::ui::exportSteppedDrive(ws.modellingModel,result).isEmpty(),"save guide stroke");
    verify(result.drivenOptions.drivenSupportRanges.size()==1 &&
        std::abs(result.drivenOptions.drivenSupportRanges.front().displacement.z()+.14)<1.e-9,"preserve downward stroke");
    const auto c=gt::analysis::resolvedModelContactOptions(ws.modellingModel);
    auto rows=c["surfaceContacts"].toArray();
    verify(rows.size()==4 && c["pulleys"].toArray().size()==1,"structure round trip");
    for(int i=0;i<4;++i) {
        auto actual=rows[i].toObject(),ref=expected[i].toObject();
        actual.remove("pick");ref.remove("pick");
        verify(actual.contains("surfacePair") && actual==ref,"exact finite surfaces and parameters");
    }
    verify(gt::model::checkFaceReferences(ws.modellingModel,c).isEmpty(),"pair references");
    auto duplicate=c;rows.append(rows.first());duplicate["surfaceContacts"]=rows;
    verify(!gt::model::checkFaceReferences(ws.modellingModel,duplicate).isEmpty(),"reject duplicate");
    auto copy=ws.modellingModel;
    copy.findGeneralizedNodeMutable(1)->meshVertices.front()+=QVector3D(0,0,.001f);
    verify(!gt::model::checkFaceReferences(copy,c).isEmpty(),"detect stale face references");
}
}
