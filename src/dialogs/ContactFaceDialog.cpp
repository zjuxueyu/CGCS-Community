#include "dialogs/ContactFaceDialog.h"
#include "dialogs/ContactFaceView.h"
#include "model/ContactFaceGeometry.h"
#include "model/ContactPairPick.h"
#include <stdexcept>
#include "ui/UiLanguage.h"
#include "ui/ChineseLocalization.h"
#include "ui/UiScale.h"
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>

namespace gt::ui {
void configureContactModes(QComboBox* box, const QJsonObject& previous) {
    using Mode = model::ContactPickMode;
    const bool en=isEnglish();
    box->addItem(en?"Automatic":"自动",int(Mode::Auto));
    box->addItem(en?"3D surfaces":"通用曲面",int(Mode::Surface));
    box->addItem(en?"Plane pair":"平面对",int(Mode::Planar));
    const Mode mode=previous.contains("surfacePair")?Mode::Surface:
                    previous.contains("facePair")?Mode::Planar:Mode::Auto;
    box->setCurrentIndex(box->findData(int(mode)));
    box->setToolTip(en?"Automatic keeps plane pairs and uses finite 3D surfaces for all curved contacts.":
                       "自动模式保留平面对，含曲面的接触按三维有限面处理。");
}

QComboBox* contactMethodBox(QWidget* parent, const QJsonObject& row) {
    const bool en=isEnglish();
    auto* box=new QComboBox(parent);
    box->addItem(en?"Penalty":"罚函数法","penalty");
    box->addItem(en?"Augmented Lagrangian":"增广拉格朗日法","augmented_lagrangian");
    box->setCurrentIndex(box->findData(row.value("contactMethod").toString("penalty")));
    box->setToolTip(en ? "The augmented Lagrangian method updates the normal multiplier to reduce penetration."
                       : "增广拉格朗日法通过更新法向接触乘子减小穿透。");
    return box;
}

void storeContactMethod(QJsonObject& row, const QComboBox* box) {
    // Keep legacy default pairs unchanged on an open-and-accept round trip.
    if (row.contains("contactMethod") || box->currentData().toString()!="penalty")
        row["contactMethod"]=box->currentData().toString();
}

QString contactSurfaceLabel(const QJsonObject& row) {
    const bool en=isEnglish();
    if (row.contains("facePair")) return en?"Plane pair":"平面对";
    const auto pair=row["surfacePair"].toObject();
    const auto name=[&](const char* key) {
        const auto kind=pair[key].toObject()["kind"].toString();
        if (kind=="sphere") return en?"Sphere":"球面";
        if (kind=="cylinder") return en?"Cylinder":"圆柱面";
        if (kind=="plane") return en?"Plane":"平面";
        if (kind=="extrusion") return en?"Extrusion":"挤出曲面";
        return en?"Mesh":"网格曲面";
    };
    return (en?QString("3D   ·   %1 / %2"):QString("通用曲面   ·   %1 / %2")).arg(name("master"),name("slave"));
}

QJsonObject pickContactFaces(QWidget* owner,const model::GuiModel& model,const QJsonObject& previous) {
    const bool en=isEnglish();
    QDialog d(owner);
    d.setObjectName("contactPickDialog");
    d.setWindowTitle(en?"Select contact faces":"点选接触面");
    d.resize(dp(1020),dp(650));
    auto* layout=new QVBoxLayout(&d);
    auto* main=new QHBoxLayout;
    auto* left=new QVBoxLayout;
    auto* top=new QHBoxLayout;
    auto* filter=new QComboBox;
    filter->setObjectName("contactPart");
    filter->addItem(en?"All parts":"全部构件",QJsonObject{});
    auto* faces=new QComboBox;
    faces->setObjectName("contactFeature");
    faces->addItem(en?"Named surfaces":"已定义的工作面…");
    for(const auto& body:model.generalizedNodes()) {
        if(body.meshFaces.empty()) continue;
        const auto title=QString("#%1  %2").arg(body.id).arg(body.name);
        filter->addItem(title,QJsonObject{{"id",body.id}});
        for(const auto& item:body.meshParts) {
            auto p=item.toObject();
            if(p["count"].toInt()<=0) continue;
            const auto name=QString("    %1").arg(p["name"].toString());
            p["id"]=body.id;
            filter->addItem(name,p);
            for(auto f:p["contactFaces"].toArray()) {
                auto face=f.toObject();
                auto indices=face["triangles"].toArray();
                if(indices.isEmpty()) continue;
                faces->addItem(name.trimmed()+"  /  "+face["name"].toString(),
                    QJsonObject{{"id",body.id},{"t",indices.at(indices.size()/2)}});
            }
        }
    }
    top->addWidget(filter,1);
    if(faces->count()>1) top->addWidget(faces,1); else { faces->setParent(&d);faces->hide(); }
    auto* front=new QPushButton(en?"Front":"正视");
    auto* home=new QPushButton(en?"Reset":"复位");
    top->addWidget(front);top->addWidget(home);
    left->addLayout(top);
    auto* view=new ContactFaceView(model);
    left->addWidget(view,1);
    left->addWidget(new QLabel(en?"Click a face   ·   Drag to rotate   ·   Shift + drag to pan   ·   Wheel to zoom":
        "单击选面    拖动旋转    Shift + 拖动平移    滚轮缩放"));
    main->addLayout(left,1);

    auto* side=new QWidget;
    side->setFixedWidth(dp(278));
    auto* tools=new QVBoxLayout(side);
    tools->setContentsMargins(dp(6),0,0,0);
    auto* kind=new QComboBox;
    kind->setObjectName("contactPairType");
    configureContactModes(kind,previous);
    tools->addWidget(kind);
    const auto old=previous["pick"].toObject();
    const bool unlinked=old.isEmpty() && (previous.contains("surfacePair") || previous.contains("facePair"));
    int bodies[]={previous["masterBody"].toInt(),previous["slaveBody"].toInt()};
    int indices[]={old["master"].toInt(-1),old["slave"].toInt(-1)};
    auto* group=new QButtonGroup(&d);
    QPushButton* buttons[2];
    QLabel* details[2];
    for(int i:{0,1}) {
        auto* b=buttons[i]=new QPushButton;
        b->setObjectName(i?"pickSlave":"pickMaster");
        b->setAutoDefault(false);b->setCheckable(true);
        b->setStyleSheet(QString("QPushButton { border-left: 4px solid %1; padding: 8px; }"
            "QPushButton:checked { background-color: #285287; color: white; }").arg(i?"#ff902e":"#13ddca"));
        group->addButton(b,i);tools->addWidget(b);
        auto* label=details[i]=new QLabel;
        label->setWordWrap(true);label->setMinimumHeight(dp(45));tools->addWidget(label);
    }
    buttons[0]->setChecked(true);
    auto* reverse=new QCheckBox(en?"Reverse normal":"反向法线");
    reverse->setObjectName("contactReverse");
    reverse->setChecked(old["reverse"].toBool());
    tools->addWidget(reverse);
    auto* isolate=new QCheckBox(en?"Show selected faces only":"只显示选中的面");
    isolate->setObjectName("contactIsolate");
    tools->addWidget(isolate);
    auto* form=new QFormLayout;
    auto* method=contactMethodBox(side,previous);
    method->setObjectName("faceContactMethod");
    form->addRow(en?"Method":"接触方法",method);
    auto numeric=[&](QString label,double value,double lo,double hi,int digits) {
        auto* box=new QDoubleSpinBox;
        box->setDecimals(digits);box->setRange(lo,hi);box->setValue(value);
        box->setKeyboardTracking(false);form->addRow(label,box);
        return box;
    };
    auto* k=numeric(en?"K (N/m)":"刚度 (N/m)",previous["stiffness"].toDouble(1.e7),1.e-6,1.e15,6);
    auto* mu=numeric(en?"Friction":"摩擦系数 μ",previous["mu"].toDouble(),0.,10.,8);
    mu->setSingleStep(.01);
    tools->addLayout(form);tools->addStretch();
    k->setObjectName("faceStiffness");mu->setObjectName("faceMu");
    auto* summary=new QLabel;
    summary->setObjectName("pickedContactSummary");
    summary->setWordWrap(true);summary->setMinimumHeight(dp(65));
    tools->addWidget(summary);
    main->addWidget(side);layout->addLayout(main,1);
    auto* ok=new QDialogButtonBox(QDialogButtonBox::Ok|QDialogButtonBox::Cancel);
    layout->addWidget(ok);
    QJsonObject result;
    QObject::connect(isolate,&QCheckBox::toggled,&d,[&](bool on){
        if(on) view->isolateSelected();
        else {
            const auto p=filter->currentData().toJsonObject();
            view->setFilter(p["id"].toInt(),p["first"].toInt(-1),p["count"].toInt(-1));
        }
    });
    const double initialK=k->value(), initialMu=mu->value();
    auto refresh=[&] {
        using Mode=model::ContactPickMode;
        const auto mode=Mode(kind->currentData().toInt());
        const bool planar=mode==Mode::Planar;
        buttons[0]->setText(planar?(en?"1   Master plane":"1   主平面"):(en?"1   First face":"1   第一个面"));
        buttons[1]->setText(planar?(en?"2   Slave plane":"2   从平面"):(en?"2   Second face":"2   第二个面"));
        ok->button(QDialogButtonBox::Ok)->setEnabled(false);
        summary->clear();
        isolate->setEnabled(indices[0]>=0 || indices[1]>=0);
        for(int i:{0,1}) {
            view->setHighlight(i,0,{});
            details[i]->setText(en?"Select on the model":"在模型上点选");
        }
        const bool stored=unlinked && indices[0]<0 && indices[1]<0;
        reverse->setEnabled(!stored);
        if (stored) {
            // Migrated and programmatically supplied surfaces can exist
            // without triangle IDs. Keep the stored geometry until repicked.
            view->focusContact(previous,false);
            for (int i:{0,1}) {
                const auto* node=model.findGeneralizedNode(bodies[i]);
                if (node) details[i]->setText(QString("#%1  %2").arg(node->id).arg(node->name));
            }
            result=previous;
            if (k->value()!=initialK) result["stiffness"]=k->value();
            if (mu->value()!=initialMu) result["mu"]=mu->value();
            const bool sameType=kind->currentIndex()==kind->findData(int(previous.contains("facePair")?Mode::Planar:Mode::Surface));
            summary->setStyleSheet("");
            summary->setText(sameType?contactSurfaceLabel(previous):
                             (en?"Pick two faces to change the type":"更改类型请重新选取两个面"));
            ok->button(QDialogButtonBox::Ok)->setEnabled(sameType);
            return;
        }
        try {
            for(int i:{0,1}) {
                auto* node=model.findGeneralizedNode(bodies[i]);
                if(!node || indices[i]<0) continue;
                const auto ids=planar ? model::contactPlanarFace(*node,indices[i])["triangles"].toArray()
                                      : model::contactHighlight(*node,indices[i]);
                if (ids.isEmpty()) throw std::invalid_argument("请重新选择有效的刚体表面。");
                view->setHighlight(i,node->id,ids);
                details[i]->setText((en?QString("#%1  %2\n%3 triangles"):QString("#%1  %2\n%3 个三角面"))
                                     .arg(node->id).arg(node->name).arg(ids.size()));
            }
            if(isolate->isChecked()) view->isolateSelected();
            if(indices[0]<0 || indices[1]<0) return;
            auto options=previous;
            options["stiffness"]=k->value();
            options["mu"]=mu->value();
            options["pick"]=QJsonObject{{"reverse",reverse->isChecked()}};
            QString error;
            result=model::contactFromPick(model,bodies[0],indices[0],bodies[1],indices[1],options,&error,mode);
            if (result.isEmpty()) throw std::invalid_argument(error.toStdString());
            if (!previous.isEmpty()) {
                // Do not bake rounded spin-box values or inherited defaults into a repicked pair.
                if (k->value()==initialK) result["stiffness"]=previous.value("stiffness");
                if (mu->value()==initialMu) result["mu"]=previous.value("mu");
            }
            summary->setStyleSheet("color: #55cfa2");
            summary->setText(contactSurfaceLabel(result));
            ok->button(QDialogButtonBox::Ok)->setEnabled(true);
        } catch(const std::exception& e) {
            summary->setStyleSheet("color: #de8846");summary->setText(QString::fromUtf8(e.what()));
        }
    };
    view->onFacePicked=[&](int id,int tri) {
        int slot=group->checkedId();
        if(slot<0) return;
        isolate->setChecked(false);
        if (unlinked && indices[0]<0 && indices[1]<0) {
            view->resetOverview(false);
            const auto p=filter->currentData().toJsonObject();
            view->setFilter(p["id"].toInt(),p["first"].toInt(-1),p["count"].toInt(-1));
        }
        bodies[slot]=id;indices[slot]=tri;
        refresh();
        if(slot==0 && (summary->text().isEmpty() || ok->button(QDialogButtonBox::Ok)->isEnabled()))
            buttons[1]->setChecked(true);
    };
    QObject::connect(filter,&QComboBox::currentIndexChanged,&d,[&]{
        isolate->setChecked(false);
        const auto p=filter->currentData().toJsonObject();
        view->setFilter(p["id"].toInt(),p["first"].toInt(-1),p["count"].toInt(-1));
    });
    QObject::connect(faces,&QComboBox::activated,&d,[&](int n){
        const auto p=faces->itemData(n).toJsonObject();
        if(n) {filter->setCurrentIndex(0);view->onFacePicked(p["id"].toInt(),p["t"].toInt());}
        faces->setCurrentIndex(0);
    });
    QObject::connect(kind,&QComboBox::currentIndexChanged,&d,[&]{
        isolate->setChecked(false);refresh();
    });
    QObject::connect(front,&QPushButton::clicked,&d,[&]{view->setPlane("ZY");});
    QObject::connect(home,&QPushButton::clicked,&d,[&]{isolate->setChecked(false);filter->setCurrentIndex(0);view->setPlane({});});
    QObject::connect(reverse,&QCheckBox::toggled,&d,refresh);
    QObject::connect(ok,&QDialogButtonBox::accepted,&d,[&]{
        refresh();
        if(ok->button(QDialogButtonBox::Ok)->isEnabled()) d.accept();
    });
    QObject::connect(ok,&QDialogButtonBox::rejected,&d,&QDialog::reject);
    localizeWidgetTree(&d);refresh();
    if (d.exec()!=QDialog::Accepted) return {};
    storeContactMethod(result,method);
    return result;
}
}
