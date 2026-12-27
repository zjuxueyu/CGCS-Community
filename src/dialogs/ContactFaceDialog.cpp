#include "dialogs/ContactFaceDialog.h"
#include "dialogs/ContactFaceView.h"
#include "model/ContactFaceGeometry.h"
#include "model/ContactPairPick.h"
#include <stdexcept>
#include "ui/UiLanguage.h"
#include "ui/ChineseLocalization.h"
#include "ui/UiScale.h"
#include "ui/UiHelpers.h"
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QGroupBox>
#include <QLocale>
#include <QScreen>
#include <QScrollArea>
#include <QScrollBar>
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
    const auto available=d.screen()->availableGeometry().size();
    d.resize(QSize(dp(1090),dp(640)).boundedTo(available-QSize(dp(32),dp(72))));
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
    for (auto* list:{filter,faces}) {
        list->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        list->setMinimumContentsLength(5);
    }
    top->addWidget(filter,1);
    if(faces->count()>1) top->addWidget(faces,1); else { faces->setParent(&d);faces->hide(); }
    auto* front=new QPushButton(en?"Front":"正视");
    auto* home=new QPushButton(en?"Reset":"复位");
    top->addWidget(front);top->addWidget(home);
    left->addLayout(top);
    auto* view=new ContactFaceView(model);
    left->addWidget(view,1);
    auto* hint=new QLabel(en?"Click a face   ·   Drag to rotate   ·   Shift + drag to pan   ·   Wheel to zoom":
        "单击选面    拖动旋转    Shift + 拖动平移    滚轮缩放");
    hint->setWordWrap(true);
    left->addWidget(hint);
    main->addLayout(left,1);

    auto* scroll=new QScrollArea(&d);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setWidgetResizable(true);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    auto* side=new QWidget;
    side->setObjectName("contactFaceOptions");
    scroll->setStyleSheet("QScrollArea {background:transparent; border:none;}"
                          "QWidget#contactFaceOptions {background:#1e242b;}"
                          "QGroupBox {background:#1a2129; border:1px solid #35424e; border-radius:5px; margin-top:8px;}"
                          "QGroupBox::title {color:#d5e8f9; subcontrol-origin:margin; left:10px; padding:0 4px;}");
    auto* tools=new QVBoxLayout(side);
    tools->setContentsMargins(0,0,dp(4),0);
    tools->setSpacing(dp(10));
    tools->setSizeConstraint(QLayout::SetMinimumSize);
    const int labelWidth=qMax(dp(en?125:94),
        d.fontMetrics().horizontalAdvance(en?"1   Master plane":"1   第一个面")+dp(24));
    auto section=[&](const QString& title) {
        auto* pane=new QGroupBox(title,side);
        auto* grid=new QGridLayout(pane);
        grid->setContentsMargins(dp(10),dp(17),dp(10),dp(10));
        grid->setHorizontalSpacing(dp(10));
        grid->setVerticalSpacing(dp(7));
        grid->setColumnMinimumWidth(0,labelWidth);
        grid->setColumnStretch(1,1);
        tools->addWidget(pane);
        return grid;
    };
    auto field=[](QGridLayout* grid,int row,const QString& text,QWidget* control) {
        auto* caption=new QLabel(text);
        caption->setBuddy(control);
        grid->addWidget(caption,row,0);
        grid->addWidget(control,row,1);
    };
    auto* general=section(en?"General":"通用参数");
    auto* kind=new SmartComboBox;
    kind->setObjectName("contactPairType");
    configureContactModes(kind,previous);
    field(general,2,en?"Type":"接触类型",kind);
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
        b->setStyleSheet(QString("QPushButton { border-left: 4px solid %1; padding: 4px; }"
            "QPushButton:checked { background-color: #285287; color: white; }").arg(i?"#ff902e":"#13ddca"));
        group->addButton(b,i);
        general->addWidget(b,i,0);
        auto* label=details[i]=new QLabel;
        label->setTextFormat(Qt::PlainText);
        label->setWordWrap(true);
        label->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        label->setMinimumHeight(2*d.fontMetrics().lineSpacing()+dp(2));
        general->addWidget(label,i,1);
    }
    buttons[0]->setChecked(true);
    auto* reverse=new QCheckBox(en?"Reverse normal":"反向法线");
    reverse->setObjectName("contactReverse");
    reverse->setChecked(old["reverse"].toBool());
    general->addWidget(reverse,3,0);
    auto* isolate=new QCheckBox(en?"Show selected faces only":"只显示选中的面");
    isolate->setObjectName("contactIsolate");
    general->addWidget(isolate,3,1);
    auto numeric=[&](const char* name,double value,double lo,double hi,int digits) {
        auto* box=new SmartDoubleSpinBox(side);
        box->setObjectName(name);
        auto locale=box->locale();
        locale.setNumberOptions(locale.numberOptions()|QLocale::OmitGroupSeparator);
        box->setLocale(locale);
        box->setStepType(QAbstractSpinBox::DefaultStepType);
        box->setDecimals(digits);box->setRange(lo,hi);box->setValue(value);
        box->setAlignment(Qt::AlignRight);
        return box;
    };
    auto* mu=numeric("faceMu",previous["mu"].toDouble(),0.,10.,8);
    mu->setSingleStep(.01);
    field(general,4,en?"Friction μ":"摩擦系数 μ",mu);

    auto* statics=section(en?"Static contact":"静力接触");
    auto* method=contactMethodBox(side,previous);
    method->setObjectName("faceContactMethod");
    auto* k=numeric("faceStiffness",previous["stiffness"].toDouble(1.e7),1.e-6,1.e15,6);
    const auto scope=en ? QStringLiteral("Used for static and quasi-static analysis and initial equilibrium. Dynamics uses this method only when set to inherit the pair settings.")
                        : QStringLiteral("用于静力、拟静力和初始平衡。动力分析仅在沿用接触对设置时使用此方法。");
    method->setToolTip(scope);
    k->setToolTip(scope);
    field(statics,0,en?"Method":"求解方法",method);
    field(statics,1,en?"Stiffness (N/m)":"刚度 (N/m)",k);
    // Reserve the same field width in both sections, including room for
    // editing fractional stiffness at the largest supported magnitude.
    const int valueWidth=qMax(method->sizeHint().width(),
        k->fontMetrics().horizontalAdvance(k->locale().toString(k->maximum(),'f',k->decimals()))+dp(46));
    for (auto* grid:{general,statics}) grid->setColumnMinimumWidth(1,valueWidth);
    auto* summary=new QLabel;
    summary->setObjectName("pickedContactSummary");
    summary->setWordWrap(true);
    summary->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    tools->addWidget(summary);
    tools->addStretch();
    scroll->setWidget(side);
    scroll->viewport()->setAutoFillBackground(false);
    side->setAutoFillBackground(false);
    scroll->setFixedWidth(tools->minimumSize().width()+scroll->verticalScrollBar()->sizeHint().width()+dp(4));
    main->addWidget(scroll);layout->addLayout(main,1);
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
