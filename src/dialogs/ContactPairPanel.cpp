#include "dialogs/ContactPairPanel.h"
#include "dialogs/ContactFaceView.h"
#include "dialogs/ContactFaceDialog.h"
#include "model/GuiModel.h"
#include "ui/ChineseLocalization.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"
#include "ui/UiHelpers.h"
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSplitter>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace gt::ui {

const QStringList& profileColumns() {
    static const QStringList keys{"rail","roller","rollerSite","plane","radius","side","stiffness","mu","points","dampingRatio"};
    return keys;
}

QJsonObject contactRow(const QTableWidget* table, int i, const QStringList& keys, int* invalidColumn) {
    if (invalidColumn) *invalidColumn=-1;
    QJsonObject row=table->item(i,0)->data(Qt::UserRole+1).toJsonObject();
    for (int j=0; j<keys.size(); ++j) {
        if((row.contains("pick") || row.contains("facePair") || row.contains("surfacePair")) && j!=6 && j!=7 &&
           (j!=9 || row.contains("facePair"))) continue;
        const auto& key = keys[j];
        if (key == "points") row[key] = table->cellWidget(i,j)->property("points").toJsonArray();
        else if (auto* combo=qobject_cast<QComboBox*>(table->cellWidget(i,j))) {
            if (!row.empty() && !row.contains(key) && combo->currentText()==combo->property("initialValue").toString())
                continue;
            if (key=="plane") row[key]=combo->currentText();
            else row[key]=combo->currentText().toInt();
        } else {
            bool ok=false;
            const auto* item=table->item(i,j);
            const auto original=item->data(Qt::UserRole);
            const QString cell = item->text().trimmed();
            if (key=="rollerSite" && cell.contains(',')) {
                QJsonArray xyz;
                for (const auto& part : cell.split(',')) {
                    const double v=part.toDouble(&ok);
                    if (!ok || !std::isfinite(v)) { xyz = {}; break; }
                    xyz.append(v);
                }
                if (xyz.size()==3) {
                    if (!row.contains("center") || row["center"].toArray()!=xyz)
                        row.remove("rollerSite");
                    row["center"]=xyz;
                    continue;
                }
            }
            if (cell.isEmpty() && (key=="dampingRatio" || key=="stiffness" || key=="mu")) {
                row.remove(key);
                continue;
            }
            const auto number=cell.toDouble(&ok);
            if (!ok || !std::isfinite(number)) {
                if (invalidColumn) *invalidColumn = j;
                return {};
            }
            if (key=="rollerSite") row.remove("center");
            row[key]=original.isValid() && item->text()==QString::number(original.toDouble(),'g',10)
                       ? original.toDouble() : number;
        }
    }
    return row;
}
namespace {
QString bodyLabel(const model::GuiModel& model, const QJsonObject& row, bool second) {
    const int id=row[second?"roller":"rail"].toInt();
    const auto* body=model.findGeneralizedNode(id);
    if (!body) return QStringLiteral("—");
    QString name=body->name;
    const int t=row["pick"].toObject()[second?"slave":"master"].toInt(-1);
    if (t>=0 && t<int(body->meshFaces.size())) {
        const auto v=body->meshFaces[t][0];
        for (const auto& value : body->meshParts) {
            const auto part=value.toObject();
            const int start=part["first"].toInt(-1);
            if (start>=0 && v>=start && v<start+part["count"].toInt()) {
                name=part["name"].toString(name);
                break;
            }
        }
    }
    if (second && !row.contains("facePair") && !row.contains("surfacePair") && !row.contains("center")) {
        const auto* site=model.findSubnode(row["rollerSite"].toInt());
        if (site && !site->name.isEmpty()) name=site->name;
    }
    return QString("#%1 %2").arg(id).arg(name).trimmed();
}
}

ContactPairPanel::ContactPairPanel(const model::GuiModel& model, QTableWidget* table, QPushButton* add,
                                   QPushButton* replace, QPushButton* remove, QPushButton* advanced, QWidget* parent)
    : QWidget(parent), model_(model), table_(table), replace_(replace), remove_(remove) {
    const bool en=isEnglish();
    setObjectName("contactBrowser");
    auto* layout=new QHBoxLayout(this);
    layout->setContentsMargins(dp(10),dp(10),dp(10),dp(10));
    auto* split=new QSplitter(Qt::Horizontal,this);
    layout->addWidget(split);
    split->setChildrenCollapsible(false);
    split->setHandleWidth(dp(12));
    split->setStyleSheet("QSplitter::handle {background:transparent;}");
    auto* left=new QWidget;
    auto* column=new QVBoxLayout(left);
    column->setContentsMargins(0,0,0,0);
    column->setSpacing(dp(9));
    auto* actions=new QHBoxLayout;
    actions->setSpacing(dp(6));
    for (auto* b : {add,replace,remove}) {
        b->setAutoDefault(false);
        actions->addWidget(b);
    }
    add->setStyleSheet("QPushButton {background:#2866ce;color:white;border:1px solid #3876e5;}"
                       "QPushButton:hover {background:#3579e7;} QPushButton:pressed {background:#2456ad;}");
    column->addLayout(actions);
    list_=new QListWidget;
    list_->setObjectName("contactPairList");
    list_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    list_->setTextElideMode(Qt::ElideRight);
    list_->setSpacing(0);
    list_->setStyleSheet("QListWidget::item {border-left:3px solid transparent;padding-left:6px;}"
                         "QListWidget::item:hover {background:#27333e;color:#eef6ff;}"
                         "QListWidget::item:selected {border-left:3px solid #5ca6ff;background:#233853;color:#f1f7ff;}");
    column->addWidget(list_,1);
    empty_=new QLabel(en?"Add a pair to select two faces":"点击「新增」，在绘图区依次选两个面");
    empty_->setAlignment(Qt::AlignCenter);
    empty_->setWordWrap(true);
    empty_->setStyleSheet("color:#91a4bd;");
    column->addWidget(empty_,1);
    form_=new QWidget;
    auto* props=new QFormLayout(form_);
    props->setContentsMargins(0,dp(3),0,0);
    props->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    const auto field=[this,en](const char* object,int col) {
        auto* box=new QLineEdit;
        box->setObjectName(object);
        box->setPlaceholderText(en?"Default":"默认");
        box->setAlignment(Qt::AlignRight|Qt::AlignVCenter);
        connect(box,&QLineEdit::textEdited,this,[this,col](const QString& text) {
            if (auto* item=table_->item(list_->currentRow(),col)) item->setText(text);
        });
        return box;
    };
    stiffness_=field("pairStiffness",6);
    friction_=field("pairFriction",7);
    damping_=field("pairDamping",9);
    props->addRow(en?"Stiffness (N/m)":"刚度 (N/m)",stiffness_);
    props->addRow(en?"Friction μ":"摩擦系数 μ",friction_);
    dampingLabel_=new QLabel(en?"Damping ratio":"法向阻尼比");
    props->addRow(dampingLabel_,damping_);
    column->addWidget(form_);
    split->addWidget(left);
    auto* right=new QWidget;
    auto* canvas=new QVBoxLayout(right);
    canvas->setContentsMargins(0,0,0,0);
    auto* bar=new QHBoxLayout;
    title_=new QLabel;
    title_->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    title_->setTextFormat(Qt::PlainText);
    auto font=title_->font();font.setBold(true);title_->setFont(font);
    bar->addWidget(title_,1);
    auto* options=new QPushButton(advanced->text());
    options->setObjectName("contactPairOptions");
    options->setToolTip(advanced->toolTip());
    connect(options,&QPushButton::clicked,advanced,&QPushButton::click);
    locate_=new QPushButton(en?"Focus":"定位");
    locate_->setObjectName("focusContactPair");
    auto* all=new QPushButton(en?"Fit all":"全景");
    all->setObjectName("contactOverview");
    for (auto* b : {options,locate_,all}) {
        b->setAutoDefault(false);
        bar->addWidget(b);
    }
    canvas->addLayout(bar);
    view_=new ContactFaceView(model,right,true);
    view_->setToolTip(en?"Click a face to focus · Drag to rotate · Wheel to zoom":
                           "点击面定位 · 拖动旋转 · 滚轮缩放");
    canvas->addWidget(view_,1);
    split->addWidget(right);
    split->setSizes({dp(320),dp(720)});
    split->setStretchFactor(0,0);
    split->setStretchFactor(1,1);
    connect(all,&QPushButton::clicked,this,[this]{view_->resetOverview();});
    connect(locate_,&QPushButton::clicked,this,[this]{focus(list_->currentRow());});
    connect(list_,&QListWidget::currentRowChanged,this,[this](int index){select(index,true);});
    // A click on an already active row also restores its framing after an orbit.
    connect(list_,&QListWidget::itemClicked,this,[this](QListWidgetItem* item) {
        focus(list_->row(item));
    });
    view_->onFacePicked=[this](int body, int tri) {
        if (body<=0) return;
        for (int i=0;i<rows_.size();++i) {
            if (!view_->contactContains(rows_[i],body,tri)) continue;
            if (list_->currentRow()==i) focus(i);
            else list_->setCurrentRow(i);
            return;
        }
        view_->focusFace(body,tri);
    };
    reload(false);
}

void ContactPairPanel::reload(bool animate) {
    const bool en=isEnglish();
    const QSignalBlocker block(list_);
    list_->clear();
    rows_.clear();
    for (int i=0;i<table_->rowCount();++i) {
        const auto row=contactRow(table_,i,profileColumns());
        rows_.push_back(row);
        const auto name=row.empty() ? (en ? QString("Incomplete · Edit in table") : QString("请在参数表补全"))
            : bodyLabel(model_,row,false)+"   ·   "+bodyLabel(model_,row,true);
        const auto label=QString("%1    %2").arg(i+1,2,10,QLatin1Char('0')).arg(name);
        auto* item=new QListWidgetItem(label,list_);
        item->setToolTip(label);
        item->setSizeHint(QSize(0,std::max(dp(40),list_->fontMetrics().height()+dp(16))));
    }
    const int index=rows_.empty() ? -1 : std::clamp(table_->currentRow(),0,int(rows_.size())-1);
    list_->setCurrentRow(index);
    list_->setVisible(!rows_.empty());
    empty_->setVisible(rows_.empty());
    select(index,animate);
}

void ContactPairPanel::select(int i, bool animate) {
    const bool en=isEnglish();
    const bool exists=i>=0 && i<rows_.size();
    const auto row=exists ? rows_[i] : QJsonObject{};
    const bool valid=!row.empty(), flat=row.contains("facePair");
    if (exists) table_->setCurrentCell(i,0);
    replace_->setEnabled(exists);
    remove_->setEnabled(exists);
    locate_->setEnabled(valid);
    form_->setVisible(valid);
    if (valid) {
        stiffness_->setText(table_->item(i,6)->text());
        friction_->setText(table_->item(i,7)->text());
        damping_->setText(flat ? QString() : table_->item(i,9)->text());
        damping_->setVisible(!flat);
        dampingLabel_->setVisible(!flat);
        const auto kind=row.contains("surfacePair") ? contactSurfaceLabel(row) : flat ? (en?QString("Plane pair"):QString("平面接触")) :
            (en?QString("Profile"):QString("轮廓接触")) + QString("   ·   %1   R %2 mm")
                    .arg(row["plane"].toString("XY")).arg(row["radius"].toDouble()*1000.,0,'g',6);
        title_->setText(QString("%1    %2").arg(i+1,2,10,QLatin1Char('0')).arg(kind));
    } else title_->setText(en?"Model":"模型全景");
    view_->focusContact(row,animate);
}

void ContactPairPanel::focus(int index) {
    if (index>=0 && index<rows_.size()) view_->focusContact(rows_[index]);
}

namespace {
using Proxy=model::CollisionProxy;
using Shape=Proxy::Shape;
struct ProxyDraft {
    int id;
    QString name;
    Proxy proxy;
    bool enabled;
};

class BodyPicker final : public QPushButton {
public:
    BodyPicker(const model::GuiModel& model,QCheckBox* automatic,QWidget* owner)
        : QPushButton(owner), automatic_(automatic) {
        setAutoDefault(false);
        setObjectName("contactBodyFilter");
        for (const auto& node : model.generalizedNodes()) {
            if (node.meshVertices.empty() || node.meshFaces.empty()) continue;
            const bool enabled=node.collision.shape!=Shape::Disabled;
            auto proxy=node.collision;
            if(!enabled) proxy.shape=Shape::Automatic;
            bodies_.push_back({node.id,node.name,proxy,enabled});
        }
        refresh();
        connect(automatic,&QCheckBox::toggled,this,[this]{refresh();});
        connect(this,&QPushButton::clicked,this,[this]{edit();});
    }

    bool apply(model::GuiModel& model) const {
        bool changed=false;
        for (const auto& row:bodies_) {
            auto* node=model.findGeneralizedNodeMutable(row.id);
            if(!node) continue;
            auto proxy=row.proxy;
            if (!row.enabled) proxy.shape=Shape::Disabled;
            if (node->collision==proxy || (!row.enabled && node->collision.shape==Shape::Disabled)) continue;
            node->collision=proxy;
            changed=true;
        }
        if(changed) model.clearSolutionGuess();
        return changed;
    }
private:
    QCheckBox* automatic_;
    QList<ProxyDraft> bodies_;

    void refresh() {
        const int n=int(std::count_if(bodies_.cbegin(),bodies_.cend(),[](const auto& r){return r.enabled;}));
        const bool warn=automatic_->isChecked() && n<2;
        const bool en=isEnglish();
        const QString title=warn ? (en?"Choose bodies":"选择碰撞体") : (en?"Bodies":"碰撞体");
        setText(QString("%1  %2 / %3…").arg(title).arg(n).arg(bodies_.size()));
        setToolTip(warn ? (en?"Select at least two bodies for body-to-body collisions":"刚体之间的自动碰撞至少需选两个刚体")
                        : (en?"Select bodies and collision shapes":"选择参与自动碰撞的刚体及外形"));
        setStyleSheet(warn?"QPushButton{color:#f6ba76;border-color:#bf884c;}":"");
        setEnabled(!bodies_.empty());
    }

    void edit() {
        const bool en=isEnglish();
        auto rows=bodies_;
        QDialog dialog(window());
        dialog.setObjectName("collisionBodyDialog");
        dialog.setWindowTitle(en?"Automatic collision bodies":"参与自动碰撞的刚体");
        auto* layout=new QVBoxLayout(&dialog);
        auto* list=new QListWidget;
        list->setObjectName("contactBodyList");
        const QStringList types=en ? QStringList{"Convex hull","Box","Sphere"} : QStringList{"凸包","包围盒","球体"};
        const auto label=[&](int i) {
            const auto& b=rows[i];
            auto shape=types[int(b.proxy.shape)];
            if (b.proxy.shape==Shape::Sphere && b.proxy.radius>0)
                shape+=QString("  R %1 mm").arg(b.proxy.radius*1000.,0,'g',7);
            return QString("#%1   %2    ·    %3").arg(b.id).arg(b.name,shape);
        };
        for(int i=0;i<rows.size();++i) {
            auto* item=new QListWidgetItem(label(i),list);
            item->setCheckState(rows[i].enabled?Qt::Checked:Qt::Unchecked);
            item->setSizeHint(QSize(0,dp(36)));
        }
        layout->addWidget(list,1);
        auto* params=new QHBoxLayout;
        auto* shape=new QComboBox;
        shape->setObjectName("contactProxyShape");
        shape->addItems(types);
        params->addWidget(new QLabel(en?"Shape":"碰撞外形"));
        params->addWidget(shape);
        std::array<QDoubleSpinBox*,4> dims;
        for(int j=0;j<4;++j) {
            auto* box=dims[j]=new SmartDoubleSpinBox;
            box->setObjectName(QString("contactProxy%1").arg(QChar("XYZR"[j])));
            box->setDecimals(7);
            box->setRange(0.,1.e9);
            box->setPrefix(QString(QChar("XYZR"[j]))+QStringLiteral("  "));
            box->setSpecialValueText(box->prefix()+(en?"Auto":"自动"));
            box->setToolTip(en?"Size in mm · 0 fits the rest mesh":"尺寸单位 mm，0 为自动适配");
            box->setSuffix(" mm");
            box->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
            box->setMinimumWidth(dp(85));
            params->addWidget(box,1);
            connect(box,&QDoubleSpinBox::valueChanged,&dialog,[&,j](double v){
                const int i=list->currentRow();
                if (i<0) return;
                auto& p=rows[i].proxy;
                (j==3?p.radius:p.boxSize[j])=v*.001;
                list->item(i)->setText(label(i));
            });
        }
        params->addStretch();
        layout->addLayout(params);
        auto showRow=[&](int i) {
            if (i<0) return;
            const auto& p=rows[i].proxy;
            const QSignalBlocker block(shape);
            shape->setCurrentIndex(int(p.shape));
            for(int j=0;j<4;++j) {
                const QSignalBlocker silent(dims[j]);
                dims[j]->setValue(1000.*(j==3?p.radius:p.boxSize[j]));
                dims[j]->setVisible(p.shape==(j==3?Shape::Sphere:Shape::Box));
            }
        };
        connect(list,&QListWidget::currentRowChanged,&dialog,showRow);
        connect(list,&QListWidget::itemChanged,&dialog,[&](QListWidgetItem* item){
            rows[list->row(item)].enabled=item->checkState()==Qt::Checked;
        });
        connect(shape,&QComboBox::currentIndexChanged,&dialog,[&](int value){
            const int i=list->currentRow();
            if (i<0 || value<0) return;
            rows[i].proxy.shape=Shape(value);
            list->item(i)->setText(label(i));
            list->item(i)->setCheckState(Qt::Checked);
            showRow(i);
        });
        list->setCurrentRow(0);
        auto* hint=new QLabel(en?"Hulls span holes and gaps. Explicit contacts take priority.":
                                   "凸包会跨过孔洞和间隙。同一对刚体优先使用已指定的接触面。");
        hint->setWordWrap(true);
        layout->addWidget(hint);
        auto* box=new QDialogButtonBox(QDialogButtonBox::Ok|QDialogButtonBox::Cancel);
        for (const bool on : {true,false}) {
            auto* action=box->addButton(on?(en?"All":"全选"):(en?"None":"全不选"),QDialogButtonBox::ActionRole);
            connect(action,&QPushButton::clicked,&dialog,[=] {
                for(int i=0;i<list->count();++i) list->item(i)->setCheckState(on?Qt::Checked:Qt::Unchecked);
            });
        }
        layout->addWidget(box);
        connect(box,&QDialogButtonBox::accepted,&dialog,&QDialog::accept);
        connect(box,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
        dialog.resize(dp(550),dp(432));
        localizeWidgetTree(&dialog);
        if(dialog.exec()!=QDialog::Accepted) return;
        bodies_=std::move(rows);
        refresh();
    }
};
}

QPushButton* collisionBodiesButton(const model::GuiModel& draft, QCheckBox* automatic, QWidget* owner) {
    return new BodyPicker(draft,automatic,owner);
}

bool applyCollisionBodies(model::GuiModel& model, QPushButton* button) {
    return static_cast<BodyPicker*>(button)->apply(model);
}
} // namespace gt::ui
