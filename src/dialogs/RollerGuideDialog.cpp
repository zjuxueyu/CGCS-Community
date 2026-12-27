#include "dialogs/RollerGuideDialog.h"
#include "model/ModelContact.h"
#include "model/ContactPairPick.h"
#include "dialogs/ContactFaceView.h"
#include "dialogs/ContactFaceDialog.h"
#include "geometry/RollerGuide.h"
#include "io/ProjectFileService.h"
#include "model/FaceSelection.h"
#include "ui/UiScale.h"
#include "ui/UiLanguage.h"
#include "ui/ChineseLocalization.h"
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QLabel>
#include <QGridLayout>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QTabWidget>
#include <QVBoxLayout>
#include <stdexcept>
#include <utility>

namespace gt::ui {
bool createRollerGuide(QWidget* owner,io::ProjectWorkspace& workspace) {
    using Obj=QJsonObject;
    using Arr=QJsonArray;
    const bool en=isEnglish();
    QDialog d(owner);
    d.setObjectName("guideAssemblyDialog");
    d.setWindowTitle(en?"Roller guide assembly":"滚轮导轨装配");
    d.resize(dp(1040),dp(650));
    auto* layout=new QVBoxLayout(&d);
    auto* main=new QHBoxLayout;
    auto* tabs=new QTabWidget;
    tabs->setFixedWidth(dp(384));
    main->addWidget(tabs);
    auto page=[&](const QString& label) {
        auto* w=new QWidget;
        tabs->addTab(w,label);
        return new QVBoxLayout(w);
    };
    auto* input=page(en?"Assembly":"装配");
    auto* profile=page(en?"Profile":"轮廓");
    auto* setup=page(en?"Constraints":"约束与接触");
    auto file=[&](QString title,QString name) {
        input->addWidget(new QLabel(title));
        auto* line=new QHBoxLayout;
        auto* edit=new QLineEdit;
        edit->setObjectName(name);
        edit->setPlaceholderText("IGES  ·  mm");
        line->addWidget(edit,1);
        auto* browse=new QPushButton(en?"Browse":"选择…");
        line->addWidget(browse);
        QObject::connect(browse,&QPushButton::clicked,&d,[&,edit,title]{
            auto path=QFileDialog::getOpenFileName(&d,title,edit->text(),"IGES (*.igs *.iges)");
            if(!path.isEmpty()) edit->setText(path);
        });
        input->addLayout(line);return edit;
    };
    auto* upper=file(en?"Carriage   300 × 75 × 28 mm":"移动端    300 × 75 × 28 mm","upperFile");
    auto* lower=file(en?"Base   300 × 75 × 30 mm":"固定端    300 × 75 × 30 mm","lowerFile");
    auto* direction=new QComboBox;
    direction->setObjectName("guideDirection");
    direction->addItems(en?QStringList{"Top to bottom  −Z","Bottom to top  +Z"}:
                          QStringList{"从上向下加载    −Z","从下向上加载    +Z"});
    input->addSpacing(dp(10));input->addWidget(direction);
    auto* form=new QFormLayout;
    input->addLayout(form);
    QMap<QString,QDoubleSpinBox*> edits;
    const auto defaults=geometry::guideDefaults();
    auto number=[&](QFormLayout* f,QString label,QString key,double lo,double hi,int digits) {
        auto* box=new QDoubleSpinBox;
        box->setDecimals(digits);box->setRange(lo,hi);box->setValue(defaults[key].toDouble());
        box->setObjectName(key);box->setKeyboardTracking(false);
        f->addRow(label,box);edits.insert(key,box);return box;
    };
    number(form,en?"Carriage (kg)":"移动端质量 (kg)","upperMass",.000001,100000.,6);
    number(form,en?"Base (kg)":"固定端质量 (kg)","lowerMass",.000001,100000.,6);
    number(form,en?"Roller radius (mm)":"滚轮半径 (mm)","rollerMm",3.31,10.,3);
    number(form,en?"Pulley radius (mm)":"滑轮索心半径 (mm)","pulleyMm",4.1,12.39,3);
    number(form,en?"Cable EA (N)":"钢索 EA (N)","cableEA",1.,1.e12,2);
    for(auto key:{"springKA","springKB"}) {
        const auto letter=QString(key).right(1);
        auto* field=number(form,(en?"Spring ":"压簧 ")+letter+" (N/m)",key,0.,1.e10,4);
        field->setSpecialValueText(en?"From series K":"按串联刚度反算");
    }
    number(form,en?"Per spring (kg)":"单簧质量 (kg)","springMass",0.,10000.,6);
    number(form,en?"Per end (kg)":"单端压盘与螺杆 (kg)","endMass",.000001,10000.,6);
    input->addStretch();
    auto* type=new QComboBox;
    type->setObjectName("guideProfile");
    type->addItems(en?QStringList{"Force (N)","Energy (J)","Roller path (mm)"}:
                    QStringList{"目标力 (N)","目标能量 (J)","轮心轨迹 (mm)"});
    auto* interp=new QComboBox;
    interp->addItems({"linear","spline","pchip"});
    auto* data=new QPlainTextEdit;
    data->setObjectName("guideProfilePoints");
    data->setLineWrapMode(QPlainTextEdit::NoWrap);
    profile->addWidget(type);
    profile->addWidget(new QLabel(en?"Travel (mm)    Value":"行程 (mm)      数值"));
    profile->addWidget(data,1);profile->addWidget(interp);
    auto* pform=new QFormLayout;
    profile->addLayout(pform);
    number(pform,en?"Profile samples":"轮廓采样点","samples",3,10001,0);
    number(pform,en?"Design tension (N)":"设计预拉力 (N)","designTension",.001,1.e6,3);
    number(pform,en?"Reference (mm)":"中点高度 (mm)","referenceMm",1.,240.,4);
    auto* set=new QFormLayout;
    setup->addWidget(new QLabel(en?"Constrained DOFs  ·  S2 drives Z":"勾选受约束的自由度    ·    S2 驱动 Z"));
    auto* grid=new QGridLayout;
    QCheckBox* locks[2][6];
    for(int i=0;i<6;++i) {
        grid->addWidget(new QLabel(QStringList{"X","Y","Z","Rx","Ry","Rz"}[i]),0,i+1);
        for(int j:{0,1}) {
            auto* b=locks[j][i]=new QCheckBox;
            b->setChecked(defaults[j?"driveDofs":"fixedDofs"].toArray().at(i).toBool());
            if(j==1 && i==2) b->setEnabled(false);
            grid->addWidget(b,j+1,i+1);
        }
    }
    grid->addWidget(new QLabel("S1"),1,0);grid->addWidget(new QLabel("S2"),2,0);
    setup->addLayout(grid);
    setup->addWidget(new QLabel(en?"Cable   D – A – C – B – E    /    ZY":"连续索   D – A – C – B – E    /    ZY"));
    setup->addSpacing(dp(8));setup->addLayout(set);
    number(set,en?"Tension (N)":"实际预拉力 (N)","tension",.001,1.e6,4);
    number(set,en?"Series K (N/m)":"索簧串联设计刚度 (N/m)","stiffness",1.,1.e10,3);
    number(set,en?"Contact K (N/m)":"法向刚度 (N/m)","contactK",1.,1.e12,3);
    number(set,en?"Friction":"摩擦系数 μ","mu",0.,10.,8)->setSingleStep(.01);
    number(set,en?"Steps per stroke":"单程步数","stepCount",2,10001,0);
    auto* back=new QCheckBox(en?"Return stroke":"往返加载");
    back->setChecked(true);setup->addWidget(back);
    auto* automatic=new QCheckBox(en?"Match four working surfaces":"匹配四组滚轮接触");
    automatic->setChecked(true);setup->addWidget(automatic);
    auto* method=new QComboBox;
    method->setObjectName("guideContactMode");
    method->addItem(en?"Surface contact":"通用曲面","surface");
    method->addItem(en?"Analytic profile":"解析轮廓","analytic");
    setup->addWidget(method);setup->addStretch();
    QObject::connect(automatic,&QCheckBox::toggled,method,&QComboBox::setEnabled);
    auto* reset=new QPushButton(en?"Load example values":"载入当前类型示例值");
    profile->addWidget(reset);
    auto preset=[&]{
        const auto def=geometry::guideDefaults(type->currentIndex()==1);
        QStringList rows;
        for(const auto& v:def["points"].toArray()) {
            auto a=v.toArray();
            rows<<QString::number(a[0].toDouble())+"\t"+QString::number(a[1].toDouble(),'g',17);
        }
        if(type->currentIndex()==2) rows={"0\t122","70\t133.5","140\t122"};
        data->setPlainText(rows.join('\n'));
        interp->setCurrentText(def["interpolation"].toString());
        edits["tension"]->setValue(def["tension"].toDouble());
    };
    QObject::connect(reset,&QPushButton::clicked,&d,preset);
    QObject::connect(type,&QComboBox::currentIndexChanged,&d,[&]{
        if(!data->document()->isModified()) preset();
    });
    preset();
    auto* right=new QVBoxLayout;
    main->addLayout(right,1);
    auto* placeholder=new QLabel(en?"Select both IGES parts":"选择移动端与固定端图纸");
    placeholder->setAlignment(Qt::AlignCenter);
    placeholder->setStyleSheet("background:#18222e;color:#afc2d6;border-radius:6px");
    right->addWidget(placeholder,1);
    ContactFaceView* view=nullptr;
    auto* pairs=new QComboBox;
    pairs->setObjectName("guidePairs");
    auto* edit=new QPushButton(en?"Review / reselect…":"查看 / 重选…");
    auto* preview=new QPushButton(en?"Update preview":"更新预览");
    preview->setObjectName("guidePreview");
    auto* row=new QHBoxLayout;
    row->addWidget(pairs,1);row->addWidget(edit);row->addWidget(preview);
    right->addLayout(row);
    layout->addLayout(main,1);
    auto* status=new QLabel;
    status->setObjectName("guideStatus");status->setWordWrap(true);
    layout->addWidget(status);
    auto* box=new QDialogButtonBox(QDialogButtonBox::Cancel);
    auto* build=box->addButton(en?"Create project…":"建立工程…",QDialogButtonBox::AcceptRole);
    build->setObjectName("guideCreate");layout->addWidget(box);
    auto valid=[&](bool value) {
        build->setEnabled(value);
        pairs->setEnabled(value && pairs->count());edit->setEnabled(pairs->isEnabled());
        if(!value) status->clear();
    };
    auto highlight=[&]{
        if(!view || pairs->currentIndex()<0) return;
        const auto r=pairs->currentData().toJsonObject();
        auto pick=r["pick"].toObject();
        for(int i:{0,1}) {
            int id=r[i?"roller":"rail"].toInt();
            const auto* node=workspace.modellingModel.findGeneralizedNode(id);
            const int index=pick[i?"slave":"master"].toInt();
            if(r.contains("surfacePair")) view->setHighlight(i,id,model::contactHighlight(*node,index));
            else view->setHighlight(i,id,model::selectedContactFace(*node,index,r["plane"].toString(),
                                                       r.contains("facePair"))["triangles"].toArray());
        }
    };
    QObject::connect(pairs,&QComboBox::currentIndexChanged,&d,highlight);
    QObject::connect(edit,&QPushButton::clicked,&d,[&]{
        const int i=pairs->currentIndex();
        if(i<0) return;
        auto p=pickContactFaces(&d,workspace.modellingModel,pairs->currentData().toJsonObject());
        if(p.isEmpty()) return;
        auto c=workspace.modellingModel.modelContactOptions();
        auto copy=c;auto all=c["profileContacts"].toArray();
        all[i]=p;copy["profileContacts"]=all;
        auto error=model::checkFaceReferences(workspace.modellingModel,copy);
        if(!error.isEmpty()){status->setText(error);return;}
        if(!model::setModelContactOptions(workspace.modellingModel,copy,&error)) {
            status->setText(error);return;
        }
        pairs->setItemData(i,p);highlight();status->clear();
    });
    auto dirty=[&]{valid(false);};
    for(auto& line:locks) for(auto* b:line) QObject::connect(b,&QCheckBox::toggled,&d,dirty);
    for(auto* w:edits) QObject::connect(w,&QDoubleSpinBox::valueChanged,&d,dirty);
    for(auto* w:{type,interp,direction}) QObject::connect(w,&QComboBox::currentIndexChanged,&d,dirty);
    for(auto* w:{upper,lower}) QObject::connect(w,&QLineEdit::textChanged,&d,dirty);
    QObject::connect(method,&QComboBox::currentIndexChanged,&d,dirty);
    for(auto* w:{back,automatic}) QObject::connect(w,&QCheckBox::toggled,&d,dirty);
    QObject::connect(data,&QPlainTextEdit::textChanged,&d,dirty);
    QObject::connect(preview,&QPushButton::clicked,&d,[&] {
        valid(false);
        try {
            Obj def=geometry::guideDefaults();
            for(auto it=edits.begin();it!=edits.end();++it) def[it.key()]=it.value()->value();
            def["upperFile"]=upper->text().trimmed();def["lowerFile"]=lower->text().trimmed();
            def["downward"]=direction->currentIndex()==0;
            for(int j:{0,1}) {
                Arr flags;
                for(auto* b:locks[j]) flags.append(b->isChecked());
                def[j?"driveDofs":"fixedDofs"]=flags;
            }
            def["input"]=QStringList{"force","energy","center"}[type->currentIndex()];
            def["interpolation"]=interp->currentText();
            Arr values;
            for(auto text:data->toPlainText().split('\n')) {
                if(text.trimmed().isEmpty()) continue;
                auto parts=text.split(QRegularExpression("[,，;\\s]+"),Qt::SkipEmptyParts);
                bool x=false,y=false;
                double u=parts.value(0).toDouble(&x),v=parts.value(1).toDouble(&y);
                if(!x || !y || parts.size()!=2) throw std::invalid_argument("请按两列填写行程与数值。");
                values.append(Arr{u,v});
            }
            def["points"]=values;
            def["autoContacts"]=automatic->isChecked();
            def["contactMode"]=method->currentData().toString();
            auto task=geometry::buildGuide(workspace.modellingModel,def);
            const auto& c=workspace.modellingModel.modelContactOptions();
            task.drivenOptions.returnToStart=back->isChecked();
            workspace.analysisTaskState.tasks={task};
            placeholder->hide();delete view;
            view=new ContactFaceView(workspace.modellingModel,nullptr,true);
            right->insertWidget(0,view,1);
            pairs->clear();
            for(auto r:c["profileContacts"].toArray()) {
                pairs->addItem((en?QString("Contact %1    ·    Site #%2"):QString("接触 %1    ·    轮心 #%2"))
                    .arg(pairs->count()+1).arg(r.toObject()["rollerSite"].toInt()),r.toObject());
            }
            highlight();valid(true);
            status->setStyleSheet("");
            status->setText((en?QString("4 bodies    ·    2 springs    ·    1 cable    ·    %1 contacts"):
                QString("4 个刚体    ·    2 只压簧    ·    1 根连续索    ·    %1 组接触")).arg(pairs->count()));
        } catch(const std::exception& e) {
            status->setStyleSheet("color:#de8846");status->setText(QString::fromUtf8(e.what()));
        }
    });
    QObject::connect(box,&QDialogButtonBox::accepted,&d,&QDialog::accept);
    QObject::connect(box,&QDialogButtonBox::rejected,&d,&QDialog::reject);
    valid(false);localizeWidgetTree(&d);
    return d.exec()==QDialog::Accepted;
}
}
