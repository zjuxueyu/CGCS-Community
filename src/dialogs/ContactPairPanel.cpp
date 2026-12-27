#include "dialogs/ContactPairPanel.h"
#include "dialogs/ContactFaceView.h"
#include "dialogs/ContactFaceDialog.h"
#include "model/GuiModel.h"
#include "analysis/CollisionProxyGeometry.h"
#include "analysis/RigidContactGeometry.h"
#include "model/ContactPairPick.h"
#include "ui/ChineseLocalization.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"
#include "ui/UiHelpers.h"
#include <QCheckBox>
#include <QComboBox>
#include <QTabWidget>
#include <QEvent>
#include <QGridLayout>
#include <QPainter>
#include <QStyledItemDelegate>
#include <QStyle>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSplitter>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace gt::ui {

const QStringList& surfaceColumns() {
    static const QStringList keys{"masterBody","slaveBody","type","stiffness","mu","dampingRatio","contactMethod"};
    return keys;
}

QJsonObject contactRow(const QTableWidget* table, int i, const QStringList& keys, int* invalidColumn) {
    if (invalidColumn) *invalidColumn=-1;
    QJsonObject row=table->item(i,0)->data(Qt::UserRole+1).toJsonObject();
    for (int j=0; j<keys.size(); ++j) {
        const auto& key = keys[j];
        // Pair identities and all face coordinates belong to the picker,
        // including for imported pairs without original triangle IDs.
        if (key=="masterBody" || key=="slaveBody" || key=="type" ||
            (key=="dampingRatio" && row.contains("facePair"))) continue;
        if (auto* combo=qobject_cast<QComboBox*>(table->cellWidget(i,j))) {
            if (key=="contactMethod") {
                storeContactMethod(row,combo);
                continue;
            }
            if (!row.empty() && !row.contains(key) && combo->currentText()==combo->property("initialValue").toString())
                continue;
            if (key=="plane") row[key]=combo->currentText();
            else row[key]=combo->currentText().toInt();
        } else {
            bool ok=false;
            const auto* item=table->item(i,j);
            const auto original=item->data(Qt::UserRole);
            const QString cell = item->text().trimmed();
            if (cell.isEmpty() && (key=="dampingRatio" || key=="stiffness" || key=="mu")) {
                row.remove(key);
                continue;
            }
            const auto number=cell.toDouble(&ok);
            if (!ok || !std::isfinite(number)) {
                if (invalidColumn) *invalidColumn = j;
                return {};
            }
            row[key]=original.isValid() && item->text()==QString::number(original.toDouble(),'g',10)
                       ? original.toDouble() : number;
        }
    }
    return row;
}
namespace {
QString bodyLabel(const model::GuiModel& model, const QJsonObject& row, bool second) {
    const int id=row[second?"slaveBody":"masterBody"].toInt();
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
                for (const auto& face:part["contactFaces"].toArray()) {
                    const auto f=face.toObject();
                    if (f["triangles"].toArray().contains(t)) {
                        name=name.section(QStringLiteral(" · "),0,0)+" / "+f["name"].toString();
                        break;
                    }
                }
                break;
            }
        }
    }
    return QString("#%1 %2").arg(id).arg(name).trimmed();
}
// Give each face its own line, even when part names contain separators.
// Retain the standard list selection, focus and keyboard behavior.
class PairDelegate final : public QStyledItemDelegate {
public:
    using QStyledItemDelegate::QStyledItemDelegate;
    void paint(QPainter* painter,const QStyleOptionViewItem& option,const QModelIndex& index) const override {
        const QString master=index.data(Qt::UserRole).toString();
        if(master.isEmpty()) return QStyledItemDelegate::paint(painter,option,index);
        QStyleOptionViewItem opt(option);
        initStyleOption(&opt,index);
        opt.text.clear();
        opt.widget->style()->drawControl(QStyle::CE_ItemViewItem,&opt,painter,opt.widget);
        painter->save();
        const QRect r=option.rect;
        const bool selected=opt.state & QStyle::State_Selected;
        painter->setPen(selected ? QColor("#8fc4ff") : QColor("#8c9fb4"));
        painter->drawText(QRect(r.left()+dp(5),r.top(),dp(30),r.height()),Qt::AlignCenter,
                          QString("%1").arg(index.row()+1,2,10,QLatin1Char('0')));
        painter->setRenderHint(QPainter::Antialiasing);
        const int line=opt.fontMetrics.height()+dp(2);
        const int start=r.left()+dp(51);
        for(int j=0;j<2;++j) {
            const auto text=j ? index.data(Qt::UserRole+1).toString() : master;
            const int y=r.top()+r.height()/2+(j?0:-line);
            painter->setPen(Qt::NoPen);
            painter->setBrush(QColor(j?"#ff9d4a":"#43cdbc"));
            painter->drawEllipse(QPoint(r.left()+dp(40),y+line/2),dp(3),dp(3));
            painter->setPen(selected ? QColor("#f0f6ff") : QColor("#c8d4e0"));
            const QRect textRect(start,y,std::max(0,r.right()-start-dp(7)),line);
            painter->drawText(textRect,Qt::AlignLeft|Qt::AlignVCenter,
                              opt.fontMetrics.elidedText(text,Qt::ElideMiddle,textRect.width()));
        }
        painter->restore();
    }
};

QLabel* sectionLabel(const QString& text) {
    auto* label=new QLabel(text);
    auto font=label->font();
    font.setBold(true);
    label->setFont(font);
    label->setStyleSheet("color:#e2ecf5;");
    return label;
}

}

ContactPairPanel::ContactPairPanel(const model::GuiModel& model, QTableWidget* table, QPushButton* add,
                                   QPushButton* replace, QPushButton* remove, const StorePair& storePair,
                                   ModelControls dynamics, QWidget* parent)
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
    currentPair_=sectionLabel({});
    currentPair_->setObjectName("selectedContactPair");
    currentPair_->setStyleSheet("color:#88c6ff;");
    actions->addWidget(currentPair_);
    actions->addStretch();
    for (auto* b : {add,replace,remove}) {
        b->setAutoDefault(false);
        b->setMinimumWidth(dp(58));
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
    list_->setMinimumHeight(dp(80));
    list_->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
    list_->setItemDelegate(new PairDelegate(list_));
    list_->setStyleSheet("QListWidget::item {border-left:3px solid transparent;padding-left:6px;}"
                         "QListWidget::item:hover {background:#27333e;color:#eef6ff;}"
                         "QListWidget::item:selected {border-left:3px solid #5ca6ff;background:#233853;color:#f1f7ff;}");

    empty_=new QLabel(en?"Add a pair to select two faces":"点击「新增」，在绘图区依次选两个面");
    empty_->setAlignment(Qt::AlignCenter);
    empty_->setWordWrap(true);
    empty_->setStyleSheet("color:#91a4bd;");

    column->addWidget(list_,1);
    column->addWidget(empty_,1);
    form_=new QWidget;
    auto* props=new QGridLayout(form_);
    form_->setObjectName("pairSettings");
    form_->setAttribute(Qt::WA_StyledBackground);
    form_->setStyleSheet("QWidget#pairSettings {background:#1a2129; border:1px solid #303b47; border-radius:5px;}"
                         "QLabel:disabled {color:#8092a8;}");
    props->setContentsMargins(dp(11),dp(10),dp(11),dp(10));
    props->setVerticalSpacing(dp(6));
    props->setHorizontalSpacing(dp(10));
    props->setColumnStretch(1,1);
    props->setColumnMinimumWidth(0,qMax(dp(88),fontMetrics().horizontalAdvance(en?"Stiffness (N/m)":"阻尼比（停用）")));
    const auto row=[props](int i,QLabel* label,QWidget* input) {
        label->setBuddy(input);
        props->addWidget(label,i,0);
        props->addWidget(input,i,1);
    };
    const auto field=[this,en](const char* object,int col) {
        auto* box=new QLineEdit;
        box->setObjectName(object);
        box->setPlaceholderText(en?"Default":"默认");
        box->setMinimumHeight(dp(30));
        box->setAlignment(Qt::AlignRight|Qt::AlignVCenter);
        connect(box,&QLineEdit::textEdited,this,[this,col](const QString& text) {
            if (auto* item=table_->item(list_->currentRow(),col)) item->setText(text);
        });
        return box;
    };
    method_=contactMethodBox(form_,{});
    method_->setObjectName("pairContactMethod");
    method_->setMinimumHeight(dp(30));

    connect(method_,&QComboBox::currentIndexChanged,this,[this](int index) {
        const int col=surfaceColumns().indexOf("contactMethod");
        if (auto* box=qobject_cast<QComboBox*>(table_->cellWidget(list_->currentRow(),col)))
            box->setCurrentIndex(index);
    });
    stiffness_=field("pairStiffness",3);
    friction_=field("pairFriction",4);
    damping_=field("pairDamping",5);
    auto* faceOptions=new QWidget(form_);
    auto* faceRow=new QHBoxLayout(faceOptions);
    faceRow->setContentsMargins(0,0,0,0);
    faceRow->setSpacing(dp(10));
    type_=new QComboBox(faceOptions);
    type_->setObjectName("pairType");
    configureContactModes(type_,{});
    reverse_=new QCheckBox(en?"Flip normal":"反向法线",faceOptions);
    reverse_->setObjectName("pairReverse");
    faceRow->addWidget(type_,1);
    faceRow->addWidget(reverse_);
    row(0,new QLabel(en?"Contact type":"接触类型"),faceOptions);
    row(1,new QLabel(en?"Friction μ":"摩擦系数 μ"),friction_);
    dampingLabel_=new QLabel(en?"Damping ratio":"法向阻尼比");
    row(2,dampingLabel_,damping_);
    const auto dividerAt=[props](int i) {
        auto* divider=new QFrame;
        divider->setFixedHeight(1);
        divider->setStyleSheet("background:#35424e;");
        props->addWidget(divider,i,0,1,2);
    };
    const auto section=[props](int i,const QString& name,const QString& scope) {
        props->addWidget(sectionLabel(name),i,0);
        auto* hint=new QLabel(scope);
        hint->setStyleSheet("color:#99abbe;");
        hint->setAlignment(Qt::AlignRight|Qt::AlignVCenter);
        props->addWidget(hint,i,1);
        return hint;
    };
    dividerAt(3);
    staticScope_=section(4,en?"Static contact":"静力接触",{});
    staticScope_->setObjectName("staticContactScope");
    staticScope_->setMinimumWidth(fontMetrics().horizontalAdvance(en?"Includes initial equilibrium":"含初始平衡"));
    row(5,new QLabel(en?"Method":"求解方法"),method_);
    row(6,new QLabel(en?"Stiffness (N/m)":"刚度 (N/m)"),stiffness_);
    stiffness_->setToolTip(en?"Penalty stiffness or initial augmentation parameter":"罚函数刚度或初始增广系数。");
    setDynamicPolicy(model.modelContactOptions().value("unifiedContact").toBool(),false);
    if (dynamics.method) {
        // The two methods and their numeric fields share one grid. The model
        // settings are still available when no explicit face pair exists.
        dividerAt(7);
        pairFields_=form_->findChildren<QWidget*>(QString(),Qt::FindDirectChildrenOnly);
        auto* scope=section(8,en?"Dynamic contact":"动力接触",en?"Whole model":"全模型");
        scope->setToolTip(dynamics.method->toolTip());
        row(9,new QLabel(en?"Method":"求解方法"),dynamics.method);
        row(10,dynamics.restitutionLabel,dynamics.restitution);
        auto* collision=new QHBoxLayout;
        collision->setContentsMargins(0,dp(2),0,0);
        collision->addWidget(dynamics.automatic);
        collision->addStretch();
        collision->addWidget(dynamics.bodies);
        props->addLayout(collision,11,0,1,2);
    }
    column->addWidget(form_);
    split->addWidget(left);
    auto* right=new QWidget;
    auto* canvas=new QVBoxLayout(right);
    canvas->setContentsMargins(0,0,0,0);
    canvas->setSpacing(column->spacing());
    auto* bar=new QHBoxLayout;
    bar->addStretch();
    isolate_=new QCheckBox(en?"Selected faces only":"仅看选面");
    isolate_->setObjectName("previewIsolate");
    bar->addWidget(isolate_);
    bar->addSpacing(dp(4));
    locate_=new QPushButton(en?"Focus":"定位");
    locate_->setObjectName("focusContactPair");
    auto* all=new QPushButton(en?"Fit all":"全景");
    all->setObjectName("contactOverview");
    for (auto* b : {locate_,all}) {
        b->setAutoDefault(false);
        bar->addWidget(b);
    }
    canvas->addLayout(bar);
    view_=new ContactFaceView(model,right,true);
    view_->setToolTip(en?"Click a face to focus · Drag to rotate · Wheel to zoom":
                           "点击面定位 · 拖动旋转 · 滚轮缩放");
    canvas->addWidget(view_,1);
    split->addWidget(right);
    split->setSizes({dp(348),dp(720)});
    split->setStretchFactor(0,0);
    split->setStretchFactor(1,1);
    connect(all,&QPushButton::clicked,this,[this]{
        const QSignalBlocker blocker(isolate_);
        isolate_->setChecked(false);
        view_->resetOverview();
    });
    view_->onOverviewRequested=[all]{all->click();};
    connect(isolate_,&QCheckBox::toggled,this,[this]{focus(list_->currentRow(),false);});
    // Rebuild only the selected geometry. Resolve against the saved mesh keys,
    // using the table draft so pending edits and exact values survive a change.
    const auto changeFaces=[this,storePair,en] {
        const int i=list_->currentRow();
        if (i<0 || i>=rows_.size() || !type_->isEnabled()) return;
        const auto mode=model::ContactPickMode(type_->currentData().toInt());
        auto request=contactRow(table_,i,surfaceColumns());
        auto pick=request.value("pick").toObject();
        QString error;
        if (pick.isEmpty()) {
            error=en?"Check the numeric values for this pair.":"请先检查当前接触对的参数值。";
        } else {
            pick["mode"]=mode==model::ContactPickMode::Planar?"planar":
                         mode==model::ContactPickMode::Surface?"surface":"auto";
            pick["reverse"]=reverse_->isChecked();
            request["pick"]=pick;
            QJsonObject updated;
            try {
                updated=model::resolveContactPick(model_,request);
            } catch (const std::exception& e) {
                error=QString::fromUtf8(e.what());
            }
            if (!updated.isEmpty()) {
                storePair(i,updated);
                reload(false);
                return;
            }
        }
        syncFaceOptions(rows_[i]);
        QMessageBox::warning(window(),en?"Contact pair":"接触对",error);
    };
    connect(type_,&QComboBox::currentIndexChanged,this,changeFaces);
    connect(reverse_,&QCheckBox::toggled,this,changeFaces);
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

void ContactPairPanel::setDynamicPolicy(bool unified,bool overridden) {
    const bool en=isEnglish();
    staticScope_->setText(unified ? (en?"Includes initial equilibrium":"含初始平衡")
                                  : (en?"Also used in dynamics":"动力沿用"));
    staticScope_->setToolTip(en?"Each pair keeps its own method for form finding, static and quasi-static analysis.":
                                   "找形、静力、拟静力和初始平衡使用各接触对的静力设置。");
    damping_->setEnabled(!overridden);
    dampingLabel_->setEnabled(!overridden);
    dampingLabel_->setText(overridden ? (en?"Damping (off)":"阻尼比（停用）") :
                                       (en?"Damping ratio":"法向阻尼比"));
    const QString hint=overridden ?
        (en?"Clear the model restitution to use this damping ratio.":"已指定全局恢复系数，清空后恢复按此阻尼比换算。") :
        (en?"Dynamic contact only. Leave blank for the task default.":"仅供动力接触使用，留空沿用任务的默认阻尼比。");
    damping_->setToolTip(hint);
    dampingLabel_->setToolTip(hint);
}

void ContactPairPanel::reload(bool animate) {
    const bool en=isEnglish();
    const QSignalBlocker block(list_);
    list_->clear();
    rows_.clear();
    for (int i=0;i<table_->rowCount();++i) {
        const auto row=contactRow(table_,i,surfaceColumns());
        rows_.push_back(row);
        const QString master=row.empty()?QString():bodyLabel(model_,row,false);
        const QString slave=row.empty()?QString():bodyLabel(model_,row,true);
        const auto name=row.empty() ? (en ? QString("Incomplete · Edit in table") : QString("请在参数表补全"))
            : master+"   ·   "+slave;
        const auto label=QString("%1    %2").arg(i+1,2,10,QLatin1Char('0')).arg(name);
        auto* item=new QListWidgetItem(label,list_);
        item->setToolTip(label);
        item->setData(Qt::UserRole,master);
        item->setData(Qt::UserRole+1,slave);
        item->setSizeHint(QSize(0,std::max(dp(48),2*list_->fontMetrics().height()+dp(12))));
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
    currentPair_->setText(exists ? QString(en?"Pair %1":"接触对 %1").arg(i+1,2,10,QLatin1Char('0'))
                                  : QString(en?"Contact pairs":"接触对"));
    if (exists) table_->setCurrentCell(i,0);
    replace_->setEnabled(exists);
    remove_->setEnabled(exists);
    locate_->setEnabled(valid);
    isolate_->setEnabled(valid);
    if (!valid) {
        const QSignalBlocker blocker(isolate_);
        isolate_->setChecked(false);
    }
    if (pairFields_.isEmpty()) form_->setVisible(valid);
    else {
        for (auto* field:pairFields_) field->setVisible(valid);
    }
    if (valid) {
        const QSignalBlocker block(method_);
        const int col=surfaceColumns().indexOf("contactMethod");
        if (auto* box=qobject_cast<QComboBox*>(table_->cellWidget(i,col)))
            method_->setCurrentIndex(box->currentIndex());
        stiffness_->setText(table_->item(i,3)->text());
        friction_->setText(table_->item(i,4)->text());
        damping_->setText(flat ? QString() : table_->item(i,5)->text());
        damping_->setVisible(!flat);
        dampingLabel_->setVisible(!flat);
        syncFaceOptions(row);
    }
    focus(i,animate);
}

void ContactPairPanel::syncFaceOptions(const QJsonObject& row) {
    const QSignalBlocker typeBlock(type_),reverseBlock(reverse_);
    const auto pick=row.value("pick").toObject();
    const bool linked=pick["master"].toInt(-1)>=0 && pick["slave"].toInt(-1)>=0;
    type_->setEnabled(linked);
    reverse_->setEnabled(linked);
    const auto mode=row.contains("facePair") ? model::ContactPickMode::Planar : model::ContactPickMode::Surface;
    type_->setCurrentIndex(type_->findData(int(mode)));
    reverse_->setChecked(pick["reverse"].toBool());
    const auto relink=isEnglish()?"Reselect the two faces to change type or normal.":"请先重新选面，再更改接触类型或法线。";
    type_->parentWidget()->setToolTip(linked?contactSurfaceLabel(row):QString::fromUtf8(relink));
    reverse_->setToolTip(linked?(isEnglish()?"Reverse the master face normal":"反转主面法线"):relink);
}

void ContactPairPanel::focus(int index,bool animate) {
    if (index<0 || index>=rows_.size() || rows_[index].isEmpty()) {
        view_->resetOverview(animate);
        return;
    }
    view_->focusContact(rows_[index],animate && !isolate_->isChecked());
    if (isolate_->isChecked()) view_->isolateSelected();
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

// Handle the whole row in one place. Qt normally consumes the press on the
// indicator, toggles it on release, then emits itemClicked for the same click.
class BodyListDelegate final : public QStyledItemDelegate {
public:
    using QStyledItemDelegate::QStyledItemDelegate;
    bool editorEvent(QEvent* event,QAbstractItemModel* model,const QStyleOptionViewItem& option,
                     const QModelIndex& index) override {
        if (event->type()==QEvent::MouseButtonPress || event->type()==QEvent::MouseButtonRelease ||
            event->type()==QEvent::MouseButtonDblClick) return false;
        return QStyledItemDelegate::editorEvent(event,model,option,index);
    }
};

class BodyPicker final : public QWidget {
public:
    BodyPicker(const model::GuiModel& model,QCheckBox* automatic,QPushButton* shortcut,QTabWidget* tabs)
        : QWidget(tabs),model_(model),automatic_(automatic),shortcut_(shortcut) {
        setObjectName("collisionBodyPage");
        for (const auto& node : model.generalizedNodes()) {
            if (node.meshVertices.empty() || node.meshFaces.empty()) continue;
            const bool enabled=node.collision.shape!=Shape::Disabled;
            auto proxy=node.collision;
            if(!enabled) proxy.shape=Shape::Automatic;
            bodies_.push_back({node.id,node.name,proxy,enabled});
        }
        build();
        refresh();
        connect(automatic,&QCheckBox::toggled,this,[this]{refresh();});
        connect(shortcut_,&QPushButton::clicked,this,[this,tabs]{tabs->setCurrentWidget(this);});
        // Only build the second display mesh when this page is actually used.
        connect(tabs,&QTabWidget::currentChanged,this,[this,tabs]{
            if (tabs->currentWidget()==this && !view_) createView();
        });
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
    const model::GuiModel& model_;
    QCheckBox* automatic_;
    QPushButton* shortcut_;
    QList<ProxyDraft> bodies_;
    QListWidget* list_=nullptr;
    QLabel *count_=nullptr,*warning_=nullptr;
    QComboBox* shape_=nullptr;
    std::array<QDoubleSpinBox*,4> dims_{};
    QVBoxLayout* canvas_=nullptr;
    QCheckBox* isolate_=nullptr;
    ContactFaceView* view_=nullptr;
    bool focused_=false;
    using Geometry=gt::analysis::RigidContactShape;
    // Hull construction can be costly on detailed CAD. Cache only visited hulls.
    QHash<int,std::shared_ptr<const Geometry>> hulls_;

    void refresh() {
        QSet<int> active;
        for(const auto& b:bodies_) if(b.enabled) active.insert(b.id);
        const int n=int(active.size());
        const bool warn=automatic_->isChecked() && n<2;
        const bool en=isEnglish();
        const auto total=QString("%1 / %2").arg(n).arg(bodies_.size());
        count_->setText((en?"Selected  ":"已勾选  ")+total);
        if(view_) view_->setCollisionBodies(active);
        shortcut_->setText((en?"Bodies  ":"碰撞体  ")+total);
        shortcut_->setToolTip(warn ? (en?"Select at least two bodies for body-to-body collisions":"刚体之间的自动碰撞至少需选两个刚体")
                        : (en?"Go to collision bodies":"转到碰撞体列表"));
        shortcut_->setStyleSheet(warn?"QPushButton{color:#f6ba76;border-color:#bf884c;}":"");
        shortcut_->setEnabled(!bodies_.empty());
    }

    QString bodyLabel(int i) const {
        const auto& b=bodies_[i];
        auto name=shape_->itemText(int(b.proxy.shape));
        if (b.proxy.shape==Shape::Sphere && b.proxy.radius>0.)
            name+=QString("  R %1 mm").arg(b.proxy.radius*1000.,0,'g',7);
        return QString("#%1   %2    ·    %3").arg(b.id).arg(b.name,name);
    }

    void updateShape() {
        const int i=list_->currentRow();
        if (!view_ || i<0) return;
        const auto& row=bodies_[i];
        const bool hull=row.proxy.shape==Shape::Automatic;
        auto geometry=hull ? hulls_.value(row.id) : nullptr;
        if (!geometry) {
            const auto* node=model_.findGeneralizedNode(row.id);
            auto resolved=std::make_shared<Geometry>();
            if(node && gt::analysis::previewCollisionShape(*node,row.proxy,*resolved)) {
                geometry=resolved;
                if (hull) hulls_.insert(row.id,geometry);
            }
        }
        view_->setCollisionShape(row.id,geometry);
        warning_->setVisible(!geometry);
    }

    void createView() {
        view_=new ContactFaceView(model_,this,true);
        view_->setObjectName("collisionBodyPreview");
        view_->setToolTip(isEnglish()?"Enable collisions and click a body to toggle it.":"启用碰撞后，单击刚体选中或取消。");
        canvas_->addWidget(view_,1);
        view_->onFacePicked=[this](int id,int) {
            for(int i=0;i<bodies_.size();++i) if(bodies_[i].id==id) {
                list_->setCurrentRow(i);
                if (automatic_->isChecked()) {
                    auto* item=list_->item(i);
                    item->setCheckState(item->checkState()==Qt::Checked?Qt::Unchecked:Qt::Checked);
                }
                break;
            }
        };
        view_->onOverviewRequested=[this]{overview();};
        refresh();
        updateShape();
    }

    void overview() {
        const QSignalBlocker block(isolate_);
        isolate_->setChecked(false);
        focused_=false;
        if(view_) view_->resetOverview();
    }

    void showRow(int i) {
        if (i<0) return;
        const auto& p=bodies_[i].proxy;
        const QSignalBlocker block(shape_);
        shape_->setCurrentIndex(int(p.shape));
        for(int j=0;j<4;++j) {
            const QSignalBlocker silent(dims_[j]);
            dims_[j]->setValue(1000.*(j==3?p.radius:p.boxSize[j]));
            dims_[j]->setVisible(p.shape==(j==3?Shape::Sphere:Shape::Box));
        }
        updateShape();
        if(view_ && (focused_ || isolate_->isChecked())) view_->frameCollisionBody(isolate_->isChecked());
    }

    void build();
};

void BodyPicker::build() {
    const bool en=isEnglish();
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
    auto* toolbar=new QHBoxLayout;
    auto* enabled=new QCheckBox(en?"Enable collisions":"启用碰撞");
    enabled->setObjectName("collisionEnabled");
    enabled->setChecked(automatic_->isChecked());
    enabled->setToolTip(automatic_->toolTip());
    connect(enabled,&QCheckBox::toggled,automatic_,&QCheckBox::setChecked);
    connect(automatic_,&QCheckBox::toggled,enabled,&QCheckBox::setChecked);
    toolbar->addWidget(enabled);
    toolbar->addStretch();
    for (const bool on : {true,false}) {
        auto* action=new QPushButton(on?(en?"All":"全选"):(en?"None":"全不选"));
        action->setAutoDefault(false);
        toolbar->addWidget(action);
        connect(action,&QPushButton::clicked,this,[this,on] {
            const QSignalBlocker block(list_);
            for(int i=0;i<list_->count();++i) {
                bodies_[i].enabled=on;
                list_->item(i)->setCheckState(on?Qt::Checked:Qt::Unchecked);
            }
            refresh();
        });
    }
    column->addLayout(toolbar);
    list_=new QListWidget;
    list_->setObjectName("contactBodyList");
    list_->setItemDelegate(new BodyListDelegate(list_));
    list_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    list_->setTextElideMode(Qt::ElideMiddle);
    list_->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
    list_->setStyleSheet("QListWidget::item {border-left:3px solid transparent;padding-left:5px;}"
                         "QListWidget::item:hover {background:#27333e;}"
                         "QListWidget::item:selected {border-left:3px solid #ffb64d;background:#283a50;color:#edf4fc;}");
    column->addWidget(list_,1);
    count_=sectionLabel({});
    count_->setObjectName("collisionBodyCount");
    count_->setStyleSheet("color:#81c7ee;");
    column->addWidget(count_);
    auto* form=new QFrame;
    form->setObjectName("collisionDimensions");
    form->setStyleSheet("QFrame#collisionDimensions {background:#1a2129;border:1px solid #303b47;border-radius:5px;}");
    auto* fields=new QGridLayout(form);
    fields->setContentsMargins(dp(11),dp(10),dp(11),dp(10));
    fields->setColumnStretch(1,1);
    fields->setColumnMinimumWidth(0,dp(88));
    fields->setVerticalSpacing(dp(6));
    shape_=new QComboBox;
    shape_->setObjectName("contactProxyShape");
    shape_->addItems(en?QStringList{"Convex hull","Box","Sphere"}:QStringList{"凸包","包围盒","球体"});
    shape_->setToolTip(en?"Hulls span holes and gaps. Explicit contacts take priority.":
                           "凸包会跨过孔洞和间隙。同一对刚体优先使用已指定的接触面。");
    fields->addWidget(new QLabel(en?"Shape":"碰撞外形"),0,0);
    fields->addWidget(shape_,0,1);
    for(int j=0;j<4;++j) {
        auto* box=dims_[j]=new SmartDoubleSpinBox;
        box->setObjectName(QString("contactProxy%1").arg(QChar("XYZR"[j])));
        box->setDecimals(7);
        box->setRange(0.,1.e9);
        box->setPrefix(QString(QChar("XYZR"[j]))+QStringLiteral("  "));
        box->setSpecialValueText(box->prefix()+(en?"Auto":"自动"));
        box->setToolTip(en?"Size in mm · 0 fits the rest mesh":"尺寸单位 mm，0 为自动适配");
        box->setSuffix(" mm");
        box->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
        box->setMinimumWidth(dp(114));
        fields->addWidget(box,j+1,1);
        connect(box,&QDoubleSpinBox::valueChanged,this,[this,j](double v){
            const int i=list_->currentRow();
            if (i<0) return;
            auto& p=bodies_[i].proxy;
            (j==3?p.radius:p.boxSize[j])=v*.001;
            list_->item(i)->setText(bodyLabel(i));
            list_->item(i)->setToolTip(bodyLabel(i));
            updateShape();
        });
    }
    warning_=new QLabel(en?"No solid collision geometry":"无法生成有体积的碰撞外形");
    warning_->setStyleSheet("color:#ffbd7a;");
    warning_->hide();
    fields->addWidget(warning_,5,0,1,2);
    column->addWidget(form);
    for(int i=0;i<bodies_.size();++i) {
        auto* item=new QListWidgetItem(bodyLabel(i),list_);
        item->setToolTip(item->text());
        item->setCheckState(bodies_[i].enabled?Qt::Checked:Qt::Unchecked);
        item->setSizeHint(QSize(0,dp(39)));
    }
    form->setVisible(!bodies_.empty());
    connect(list_,&QListWidget::currentRowChanged,this,[this](int i){showRow(i);});
    connect(list_,&QListWidget::itemChanged,this,[this](QListWidgetItem* item){
        auto& row=bodies_[list_->row(item)];
        const bool on=item->checkState()==Qt::Checked;
        if (row.enabled==on) return;
        row.enabled=on;
        refresh();
    });
    connect(list_,&QListWidget::itemClicked,this,[](QListWidgetItem* item) {
        item->setCheckState(item->checkState()==Qt::Checked?Qt::Unchecked:Qt::Checked);
    });
    connect(shape_,&QComboBox::currentIndexChanged,this,[this](int value){
        const int i=list_->currentRow();
        if (i<0 || value<0) return;
        bodies_[i].proxy.shape=Shape(value);
        list_->item(i)->setText(bodyLabel(i));
        list_->item(i)->setToolTip(bodyLabel(i));
        list_->item(i)->setCheckState(Qt::Checked);
        showRow(i);
    });
    list_->setCurrentRow(0);
    split->addWidget(left);
    auto* right=new QWidget;
    canvas_=new QVBoxLayout(right);
    canvas_->setContentsMargins(0,0,0,0);
    canvas_->setSpacing(column->spacing());
    auto* bar=new QHBoxLayout;
    const auto key=[bar](const QString& color,const QString& text) {
        auto* label=new QLabel(QString("<span style='color:%1'>●</span>  %2").arg(color,text));
        bar->addWidget(label);
        bar->addSpacing(dp(6));
    };
    key("#35cabb",en?"Checked":"已勾选");
    key("#8397af",en?"Unchecked":"未勾选");
    key("#ffb64d",en?"Shape":"碰撞外形");
    bar->addStretch();
    isolate_=new QCheckBox(en?"Current only":"仅看当前");
    isolate_->setObjectName("isolateCollisionBody");
    bar->addWidget(isolate_);
    auto* locate=new QPushButton(en?"Focus":"定位");
    locate->setObjectName("focusCollisionBody");
    auto* all=new QPushButton(en?"Fit all":"全景");
    all->setObjectName("collisionOverview");
    for (auto* b:{locate,all}) {
        b->setAutoDefault(false);
        bar->addWidget(b);
    }
    connect(locate,&QPushButton::clicked,this,[this] {
        focused_=true;
        if(view_) view_->frameCollisionBody(isolate_->isChecked());
    });
    connect(all,&QPushButton::clicked,this,[this]{overview();});
    connect(isolate_,&QCheckBox::toggled,this,[this](bool on) {
        if(view_) view_->frameCollisionBody(on);
        focused_=true;
    });
    canvas_->addLayout(bar);
    split->addWidget(right);
    split->setSizes({dp(348),dp(720)});
    split->setStretchFactor(0,0);
    split->setStretchFactor(1,1);
}
}

QWidget* addCollisionBodiesPage(const model::GuiModel& draft,QCheckBox* automatic,
                                QPushButton* shortcut,QTabWidget* tabs) {
    auto* page=new BodyPicker(draft,automatic,shortcut,tabs);
    tabs->insertTab(1,page,isEnglish()?"Collision bodies":"碰撞体");
    QObject::connect(automatic,&QCheckBox::clicked,page,[page,tabs](bool on){
        if (on) tabs->setCurrentWidget(page);
    });
    return page;
}

bool applyCollisionBodies(model::GuiModel& model,QWidget* page) {
    return static_cast<BodyPicker*>(page)->apply(model);
}
} // namespace gt::ui
