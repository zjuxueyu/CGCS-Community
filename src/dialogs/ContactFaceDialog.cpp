#include "dialogs/ContactFaceDialog.h"
#include "dialogs/ContactFaceView.h"
#include "model/FaceSelection.h"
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
    box->addItem(en?"Analytic profile":"解析轮廓",int(Mode::Analytic));
    box->addItem(en?"Plane pair":"平面对",int(Mode::Planar));
    const Mode mode=previous.contains("surfacePair")?Mode::Surface:
                    previous.contains("facePair")?Mode::Planar:
                    previous.contains("points")?Mode::Analytic:Mode::Auto;
    box->setCurrentIndex(box->findData(int(mode)));
    box->setToolTip(en?"Automatic keeps plane pairs and uses finite 3D surfaces for all curved contacts.":
                       "自动模式保留平面对，含曲面的接触按三维有限面处理。");
}

QString contactSurfaceLabel(const QJsonObject& row) {
    const bool en=isEnglish();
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
    auto* plane=new QComboBox;
    plane->setObjectName("contactPlane");
    plane->addItems({"ZY","XY","XZ","YX","YZ","ZX"});
    plane->setCurrentText(previous.value("plane").toString("ZY"));
    auto* a=new QFormLayout;
    a->addRow(en?"Section":"工作平面",plane);
    tools->addLayout(a);
    const auto old=previous["pick"].toObject();
    int bodies[]={previous["rail"].toInt(),previous["roller"].toInt()};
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
    auto numeric=[&](QString label,double value,double lo,double hi,int digits) {
        auto* box=new QDoubleSpinBox;
        box->setDecimals(digits);box->setRange(lo,hi);box->setValue(value);
        box->setKeyboardTracking(false);form->addRow(label,box);
        return box;
    };
    auto* k=numeric(en?"K (N/m)":"刚度 (N/m)",previous["stiffness"].toDouble(1.e7),1.e-6,1.e15,6);
    auto* mu=numeric(en?"Friction":"摩擦系数 μ",previous["mu"].toDouble(),0.,1.e4,8);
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
    auto refresh=[&] {
        using Mode=model::ContactPickMode;
        const auto mode=Mode(kind->currentData().toInt());
        const bool planar=mode==Mode::Planar, analytic=mode==Mode::Analytic;
        a->setRowVisible(plane,analytic);
        buttons[0]->setText(planar?(en?"1   Master plane":"1   主平面"):
                             analytic?(en?"1   Rail face":"1   导轨工作面"):(en?"1   First face":"1   第一个面"));
        buttons[1]->setText(planar?(en?"2   Slave plane":"2   从平面"):
                             analytic?(en?"2   Roller face":"2   滚轮外圆面"):(en?"2   Second face":"2   第二个面"));
        ok->button(QDialogButtonBox::Ok)->setEnabled(false);
        summary->clear();
        isolate->setEnabled(indices[0]>=0 || indices[1]>=0);
        for(int i:{0,1}) {
            view->setHighlight(i,0,{});
            details[i]->setText(en?"Select on the model":"在模型上点选");
        }
        try {
            for(int i:{0,1}) {
                auto* node=model.findGeneralizedNode(bodies[i]);
                if(!node || indices[i]<0) continue;
                const auto f=analytic||planar ? model::selectedContactFace(*node,indices[i],plane->currentText(),planar)
                                               : QJsonObject{};
                const auto ids=analytic||planar ? f["triangles"].toArray() : model::contactHighlight(*node,indices[i]);
                if (ids.isEmpty()) throw std::invalid_argument("请重新选择有效的刚体表面。");
                view->setHighlight(i,node->id,ids);
                auto info=QString("#%1  %2\n").arg(node->id).arg(node->name);
                if(!analytic) info+=(en?QString("%1 triangles"):QString("%1 个三角面")).arg(ids.size());
                else if(i) info+=QString("R  %1 mm").arg(1000*f["radius"].toDouble(),0,'g',7);
                else info+=(en?QString("%1 points"):QString("%1 个轮廓点")).arg(f["points"].toArray().size());
                details[i]->setText(info);
                if(analytic && !i && f["points"].toArray().size()<2)
                    throw std::invalid_argument("请选导轨的工作侧面，或切换工作平面。");
            }
            if(isolate->isChecked()) view->isolateSelected();
            if(indices[0]<0 || indices[1]<0) return;
            if (analytic || planar) {
                result=model::contactFromFaces(model,bodies[0],indices[0],bodies[1],indices[1],
                            plane->currentText(),planar,k->value(),mu->value(),reverse->isChecked());
                if (analytic && previous["dampingRatio"].isDouble()) result["dampingRatio"]=previous["dampingRatio"];
            } else {
                auto options=previous;
                options["stiffness"]=k->value();
                options["mu"]=mu->value();
                options["plane"]=plane->currentText();
                options["pick"]=QJsonObject{{"reverse",reverse->isChecked()}};
                QString error;
                result=model::contactFromPick(model,bodies[0],indices[0],bodies[1],indices[1],options,&error,mode);
                if (result.isEmpty()) throw std::invalid_argument(error.toStdString());
            }
            summary->setStyleSheet("color: #55cfa2");
            if (result.contains("surfacePair")) summary->setText(contactSurfaceLabel(result));
            else if (result.contains("facePair")) summary->setText(en?"Plane pair ready":"已选定两个平面");
            else if (result.contains("center")) summary->setText(en?"Fitted cylinder centre":"已使用圆柱面拟合轮心");
            else summary->setText((en?QString("Centre #%1   ·   Side %2"):QString("轮心 #%1   ·   方向 %2"))
                .arg(result["rollerSite"].toInt()).arg(result["side"].toInt()));
            ok->button(QDialogButtonBox::Ok)->setEnabled(true);
        } catch(const std::exception& e) {
            summary->setStyleSheet("color: #de8846");summary->setText(QString::fromUtf8(e.what()));
        }
    };
    view->onFacePicked=[&](int id,int tri) {
        int slot=group->checkedId();
        if(slot<0) return;
        isolate->setChecked(false);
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
    QObject::connect(front,&QPushButton::clicked,&d,[&]{view->setPlane(plane->currentText());});
    QObject::connect(home,&QPushButton::clicked,&d,[&]{isolate->setChecked(false);filter->setCurrentIndex(0);view->setPlane({});});
    QObject::connect(plane,&QComboBox::currentIndexChanged,&d,refresh);
    QObject::connect(reverse,&QCheckBox::toggled,&d,refresh);
    QObject::connect(ok,&QDialogButtonBox::accepted,&d,[&]{
        refresh();
        if(ok->button(QDialogButtonBox::Ok)->isEnabled()) d.accept();
    });
    QObject::connect(ok,&QDialogButtonBox::rejected,&d,&QDialog::reject);
    localizeWidgetTree(&d);refresh();
    return d.exec()==QDialog::Accepted ? result:QJsonObject{};
}
}
