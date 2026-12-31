#include "dialogs/ContactFaceDialog.h"
#include "dialogs/ModelContactDialog.h"
#include "dialogs/ContactPairPanel.h"
#include "dialogs/ViewportContactPicker.h"
#include <functional>
#include "analysis/ModelContactOptions.h"
#include "model/FaceSelection.h"
#include "analysis/AnalysisTaskTypes.h"
#include <QDialog>
#include <QJsonArray>
#include <QJsonObject>
#include <QTabWidget>

#include <QAbstractItemView>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QScreen>
#include <QStringList>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

#include "ui/ChineseLocalization.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UiLanguage.h"

bool gt::ui::editModelContacts(QWidget* owner, gt::model::GuiModel& draft, const gt::analysis::AnalysisTaskState& tasks,
                               SceneViewportWidget* viewport) {
    const auto data = gt::model::modelContactOptions(draft);
    const auto* contactModel = &draft;
    bool changed = false;
    const bool en = gt::ui::isEnglish();
    QDialog dialog(owner);
    dialog.setObjectName("modelContactDialog");
    dialog.setWindowTitle(en ? "Contact faces and pulleys" : "接触面与滑轮");
    const auto dp=[](int px) {return gt::ui::dp(px);};
    const auto available=dialog.screen()->availableGeometry().size();
    const bool manyPairs=data.value("surfaceContacts").toArray().size()>=5;
    dialog.resize(QSize(dp(1100),dp(manyPairs?734:686)).boundedTo(available-QSize(dp(32),dp(72))));
    dialog.setSizeGripEnabled(true);
    // End the modal event loop before passing control to the main viewport.
    // The dialog and all its draft widgets stay alive until OK or Cancel.
    constexpr int pickInViewport = 21;
    std::function<void()> pendingPick;
    gt::ui::ContactPairPanel* overview = nullptr;
    QWidget *surfacePage = nullptr, *cablePage = nullptr;
    auto* layout = new QVBoxLayout(&dialog);
    layout->setContentsMargins(dp(12),dp(10),dp(12),dp(10));
    layout->setSpacing(dp(9));
    const auto visible = gt::model::withElementPulleys(draft,data);
    bool imported = false;
    bool changedSurfaces = false;
    bool changedPulleys = false;
    auto* automatic = new QCheckBox(en ? "Auto-detect rigid collisions" : "自动检测刚体碰撞", &dialog);
    automatic->setObjectName("modelRigidBodyContact");
    automatic->setChecked(data.value("rigidBodyContact").toBool());
    automatic->setToolTip(en ? "Use rigid collision shapes in addition to the pairs below."
                             : "除下方指定的接触对外，还按刚体碰撞外形自动检测。");
    auto* bodyFilter = new QPushButton(&dialog);
    bodyFilter->setObjectName("contactBodyFilter");
    bodyFilter->setAutoDefault(false);
    auto* sources = new QComboBox(&dialog);
    sources->setObjectName("contactTaskSource");
    QJsonArray defaults;
    for (const auto& element : draft.elements()) {
        const auto spec = gt::model::elementPulleyDefaults(element);
        if (!spec.isEmpty()) defaults.append(spec);
    }
    for (const auto& task : tasks.tasks) {
        const bool dynamic = task.typeKey == "dynamic";
        if (!dynamic && task.typeKey != "drivensimulation") continue;
        const auto& legacy = dynamic ? task.dynamicOptions.robotDynamics : task.drivenOptions.contactOptions;
        QJsonObject entry;
        for (const auto key : {"surfaceContacts", "pulleys"})
            if (!legacy[key].toArray().isEmpty()) entry[key] = legacy[key];
        if (dynamic && task.dynamicOptions.rigidBodyContact) entry["rigidBodyContact"] = true;
        if (entry.empty()) continue;
        // The currently saved model must not hide the selected task's old pulley geometry.
        if (!defaults.isEmpty()) entry["pulleys"]=gt::analysis::mergedPulleyRows(entry.value("pulleys").toArray(),defaults);
        sources->addItem(QString("#%1  %2").arg(task.id).arg(task.name), entry);
    }
    sources->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    sources->setMinimumContentsLength(12);
    sources->setMaximumWidth(dp(300));
    auto* extract = new QPushButton(en ? "Load from task" : "从任务提取", &dialog);
    extract->setObjectName("importTaskContacts");
    extract->setToolTip(en ? "Replace this draft with settings from the selected task"
                           : "用所选任务的接触与滑轮替换当前草稿，确定后保存");
    extract->setAutoDefault(false);
    sources->setVisible(sources->count()>0);
    extract->setVisible(sources->count()>0);

    auto* dynamicMethod = new QComboBox(&dialog);
    dynamicMethod->setObjectName("modelDynamicContactMethod");
    dynamicMethod->addItem(en ? "Use static settings" : "沿用静力设置",false);
    dynamicMethod->addItem(en ? "Unified (friction cone)" : "统一接触（摩擦锥）",true);
    dynamicMethod->setCurrentIndex(data.value("unifiedContact").toBool()?1:0);
    dynamicMethod->setMinimumHeight(dp(30));
    dynamicMethod->setToolTip(en
        ? "Applies to dynamics and drives with inertia across the model. Static equilibrium always uses each pair’s method."
        : "适用于全模型的动力分析和考虑动力效应的驱动。初始静平衡始终使用各接触对的静力设置。");
    auto* restitutionLabel = new QLabel(en ? "Restitution" : "恢复系数", &dialog);
    auto* restitution = new QLineEdit(&dialog);
    restitution->setObjectName("modelContactRestitution");
    restitution->setAlignment(Qt::AlignRight|Qt::AlignVCenter);
    restitution->setMinimumHeight(dp(30));
    restitution->setClearButtonEnabled(true);
    restitution->setPlaceholderText(en ? "Auto (damping)" : "自动（按阻尼比）");
    restitution->setToolTip(en ? "0 to 1. Clear to derive from the damping ratio."
                               : "取值 0 到 1。清空后按阻尼比换算。");
    if (data.contains("contactRestitution"))
        restitution->setText(QString::number(data.value("contactRestitution").toDouble(),'g',15));
    auto* strain = new QCheckBox(en ? "Preserve cable strain" : "保持索初应变", &dialog);
    QObject::connect(extract, &QPushButton::clicked, &dialog, [&] {
        imported = true;
        automatic->setChecked(sources->currentData().toJsonObject()["rigidBodyContact"].toBool());
        strain->setChecked(false);
    });
    auto* tabs = new QTabWidget(&dialog);
    tabs->setObjectName("contactTabs");
    layout->addWidget(tabs, 1);
    // Apply the same state to existing cells and newly picked/imported faces.
    const auto setDampingCell=[](QTableWidgetItem* item,const QTableWidgetItem* header) {
        const bool overridden=header->data(Qt::UserRole).toBool();
        item->setFlags(item->flags().setFlag(Qt::ItemIsEditable,!overridden)
                                    .setFlag(Qt::ItemIsEnabled,!overridden));
        item->setData(Qt::ForegroundRole,overridden ? QVariant(QColor("#8092a8")) : QVariant());
        item->setToolTip(header->toolTip());
    };
    const auto& surfaceKeys=gt::ui::surfaceColumns();
    const QStringList cableKeys{"elementId","plane","radius","side"};
    auto makePage = [&](bool isPair) {
        auto* page = new QWidget(tabs);
        (isPair ? surfacePage : cablePage) = page;
        const auto paramsTitle = en?"Parameter table":"参数表";
        tabs->addTab(page, isPair ? paramsTitle : (en ? "Pulleys" : "有限半径滑轮"));
        auto* panel = new QVBoxLayout(page);
        panel->setContentsMargins(dp(10),dp(10),dp(10),dp(10));
        auto* table = new QTableWidget(page);
        table->setObjectName(isPair ? "drivenSurfaceTable" : "drivenPulleyTable");
        table->verticalHeader()->setStyleSheet("QHeaderView {background-color:#1c2229;}");
        table->setSelectionMode(QAbstractItemView::SingleSelection);
        table->setSelectionBehavior(QAbstractItemView::SelectRows);
        table->setAlternatingRowColors(true);
        const auto fields = isPair ? surfaceKeys : cableKeys;
        table->setColumnCount(fields.size());
        const QStringList headers = isPair
            ? (en ? QStringList{"Master body","Slave body","Type","K (N/m)","Friction μ","Damping ratio","Method"}
                  : QStringList{"主刚体","从刚体","接触类型","刚度 (N/m)","摩擦系数 μ","法向阻尼比","接触方法"})
            : (en ? QStringList{"Cable ID","Plane","R (m)","Side"}
                  : QStringList{"连续索单元","平面","半径 (m)","方向"});
        table->setHorizontalHeaderLabels(headers);
        if (isPair) {
            table->horizontalHeaderItem(5)->setToolTip(en ? "Leave blank for the dynamics default."
                                                        : "留空沿用动力任务中的法向阻尼比。");
        }
        table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        table->horizontalHeader()->setMinimumSectionSize(gt::ui::dp(75));
        if (isPair) {
            // Keep the storage order stable for the shared draft and the picker.
            auto* header=table->horizontalHeader();
            header->moveSection(header->visualIndex(3),fields.size()-1);
            header->setSectionResizeMode(fields.indexOf("contactMethod"),QHeaderView::ResizeToContents);
            header->setSectionResizeMode(2,QHeaderView::ResizeToContents);
            header->setSectionResizeMode(0,QHeaderView::ResizeToContents);
            header->setSectionResizeMode(1,QHeaderView::ResizeToContents);
            header->setMinimumSectionSize(dp(70));
            table->horizontalHeaderItem(6)->setText(en?"Static method":"静力方法");
            table->horizontalHeaderItem(3)->setText(en?"Static K (N/m)":"静力刚度 (N/m)");
            table->horizontalHeaderItem(6)->setToolTip(en?"Also used for initial equilibrium":"找形、静力、拟静力和初始平衡均使用此方法。");
        }
        table->verticalHeader()->setDefaultSectionSize(gt::ui::dp(34));
        auto append = [table, fields, en, isPair, setDampingCell](const QJsonObject& row, int position=-1) {
            const int i = position<0 ? table->rowCount() : position;
            table->insertRow(i);
            for (int j=0; j<fields.size(); ++j) {
                const auto key = fields[j];
                const auto value = row.value(key);
                if (key=="contactMethod") {
                    table->setCellWidget(i,j,gt::ui::contactMethodBox(table,row));
                    continue;
                }
                if (!isPair && (key=="plane" || key=="side")) {
                    auto* box = new QComboBox(table);
                    if (key == "plane") {
                        box->addItems({"XY","XZ","YX","YZ","ZX","ZY"});
                        box->setCurrentText(value.toString("XY").toUpper());
                    } else {
                        box->addItems({"+1","-1"});
                        box->setCurrentIndex(value.toInt(1)<0 ? 1 : 0);
                    }
                    box->setProperty("initialValue",box->currentText());
                    table->setCellWidget(i,j,box);
                    continue;
                }
                auto* item = new QTableWidgetItem(value.isDouble() ? QString::number(value.toDouble(),'g',10) : QString());
                item->setTextAlignment(isPair && j<3 ? Qt::AlignCenter : Qt::AlignRight|Qt::AlignVCenter);
                if (value.isDouble()) item->setData(Qt::UserRole, value.toDouble());
                if (!j) item->setData(Qt::UserRole+1,row);
                if (isPair && j<3) {
                    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
                    if (key=="type") item->setText(gt::ui::contactSurfaceLabel(row));
                    item->setToolTip(en?"Double-click to edit this pair":"双击返回接触对编辑");
                }
                if (key=="dampingRatio" && row.contains("facePair")) {
                    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
                    item->setText("—");
                    item->setToolTip(en?"Use 3D surfaces for normal damping":"需要法向阻尼时请选用通用曲面");
                } else if (key=="dampingRatio") {
                    setDampingCell(item,table->horizontalHeaderItem(j));
                }
                table->setItem(i,j,item);
            }
        };
        auto populate = [table,append,isPair](const QJsonObject& settings) {
            table->setRowCount(0);
            for (const auto& row : settings[isPair ? "surfaceContacts" : "pulleys"].toArray())
                append(row.toObject());
            if (table->rowCount()) table->setCurrentCell(0,0);
        };
        populate(visible);
        QObject::connect(extract, &QPushButton::clicked, table, [populate,sources] {
            populate(sources->currentData().toJsonObject());
        });
        panel->addWidget(table,1);
        auto* actions = new QHBoxLayout;
        auto* add = new QPushButton(en ? "Add" : "添加", page);
        auto* remove = new QPushButton(en ? "Remove" : "删除", page);
        remove->setObjectName(isPair ? "removeContactPair" : "removeContactPulley");
        if(isPair) {
            auto* pick=new QPushButton(en?"+ Add":"＋ 新增",page);
            auto* edit=new QPushButton(en?"Reselect":"重新选面",page);
            pick->setObjectName("newContactPair"); edit->setObjectName("editContactPair");
            const auto storePair=[table,append](int index,const QJsonObject& row) {
                const int target=index<0 ? table->rowCount() : index;
                if(index>=0) table->removeRow(index);
                append(row,target);
                table->setCurrentCell(target,0);
            };
            overview=new gt::ui::ContactPairPanel(*contactModel,table,pick,edit,remove,storePair,
                {dynamicMethod,restitutionLabel,restitution,automatic,bodyFilter},tabs);
            tabs->insertTab(0,overview,en?"Contact pairs":"接触对");
            auto invoke=[contactModel,table,storePair,viewport,overview,&dialog,&pendingPick](int index) {
                QJsonObject current;
                if(index>=0) {
                    int invalid=-1;
                    current=gt::ui::contactRow(table,index,gt::ui::surfaceColumns(),&invalid);
                    if(invalid>=0) {
                        table->setCurrentCell(index,invalid);
                        table->editItem(table->currentItem());
                        return;
                    }
                } else if(table->rowCount()) {
                    const int ref=std::max(0,table->currentRow());
                    const auto existing=gt::ui::contactRow(table,ref,gt::ui::surfaceColumns());
                    for(const auto* key:{"stiffness","mu","contactMethod"})
                        if(existing.contains(key)) current[key]=existing.value(key);
                }
                auto insert=[=](QJsonObject row) {
                    if(row.isEmpty()) return;
                    if (!row.contains("facePair") && index>=0 && current.contains("dampingRatio"))
                        row["dampingRatio"]=current.value("dampingRatio");
                    storePair(index,row);
                    overview->reload();
                };
                if (viewport) {
                    pendingPick=[=] { insert(gt::ui::pickViewportContact(viewport,*contactModel,current)); };
                    dialog.done(pickInViewport);
                } else insert(gt::ui::pickContactFaces(table->window(),*contactModel,current));
            };
            QObject::connect(pick,&QPushButton::clicked,table,[invoke]{invoke(-1);});
            QObject::connect(add,&QPushButton::clicked,pick,&QPushButton::click);
            QObject::connect(edit,&QPushButton::clicked,table,[table,invoke]{
                if(table->currentRow()>=0) invoke(table->currentRow());
                else if(table->rowCount()) invoke(0);
            });
            QObject::connect(table,&QTableWidget::cellDoubleClicked,table,[table,tabs,overview](int i,int j){
                if (j>=3) return;
                table->setCurrentCell(i,0);
                tabs->setCurrentWidget(overview);
            });
        } else {
            auto* list=new QComboBox(page);
            list->setObjectName("pulleyCablePicker");
            list->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
            list->setMinimumContentsLength(15);
            list->setMaximumWidth(dp(350));
            for(const auto& e:contactModel->elements()) {
                if(!gt::model::isLineElement(e) || !gt::model::isCableRole(e.role) || (e.subnodeIds.size()!=3 && e.subnodeIds.size()!=5)) continue;
                auto section=e.sectionParameters;
                list->addItem(QString("#%1  %2").arg(e.id).arg(e.name),QJsonObject{{"elementId",e.id},
                    {"plane",section["pulleyPlane"].toString("ZY")},{"side",section["pulleySide"].toInt(1)},
                    {"radius",section["pulleyRadius"].toDouble(.012)}});
            }
            auto* fromCable=new QPushButton(en?"Use cable":"选用连续索",page);
            fromCable->setEnabled(list->count()>0);
            actions->addWidget(list,1);actions->addWidget(fromCable);
            QObject::connect(fromCable,&QPushButton::clicked,table,[table,list,append]{
                auto row=list->currentData().toJsonObject();
                for(int i=0;i<table->rowCount();++i) if(table->item(i,0)->text().toInt()==row["elementId"].toInt()) {
                    table->setCurrentCell(i,0);return;
                }
                append(row);table->setCurrentCell(table->rowCount()-1,0);
            });
        }
        actions->addWidget(add);
        if (isPair) {
            auto* drop = new QPushButton(en?"Remove":"删除",page);
            QObject::connect(drop,&QPushButton::clicked,remove,&QPushButton::click);
            actions->addWidget(drop);
        } else actions->addWidget(remove);
        auto* clear = new QPushButton(en ? "Clear" : "清空", page);
        clear->setObjectName(isPair ? "clearContactPairs" : "clearContactPulleys");
        actions->addWidget(clear);
        QObject::connect(clear, &QPushButton::clicked, table, [table,isPair,overview,&changedSurfaces,&changedPulleys] {
            (isPair ? changedSurfaces : changedPulleys) = true;
            table->setRowCount(0);
            if (isPair) overview->reload();
        });
        actions->addStretch();
        if (!isPair)
            table->horizontalHeaderItem(3)->setToolTip(en ? "Cable A–centre–B. +1 wraps to the left of A→B." :
                                                            "连续索按 A–轮心–B 排列，方向 +1 沿 A→B 左侧绕行。");
        panel->addLayout(actions);
        if (!isPair) QObject::connect(add, &QPushButton::clicked, table, [append, table] {
            append({});
            table->setCurrentCell(table->rowCount()-1,0);
            table->editItem(table->currentItem());
        });
        QObject::connect(remove, &QPushButton::clicked, table, [table,isPair,overview,&changedSurfaces,&changedPulleys] {
            if (table->currentRow()<0) return;
            (isPair ? changedSurfaces : changedPulleys) = true;
            table->removeRow(table->currentRow());
            if (isPair) overview->reload();
        });
        return table;
    };
    auto* surfaces = makePage(true);
    auto* cables = makePage(false);
    auto* bodiesPage = gt::ui::addCollisionBodiesPage(draft,automatic,bodyFilter,tabs);
    tabs->setCurrentWidget(overview);
    QObject::connect(tabs,&QTabWidget::currentChanged,overview,[=](int) {
        if (tabs->currentWidget()==overview) overview->reload();
    });
    QObject::connect(extract,&QPushButton::clicked,overview,[=] {
        tabs->setCurrentWidget(overview);
        overview->reload();
    });
    auto* footer=new QHBoxLayout;
    footer->setSpacing(dp(8));
    footer->addWidget(sources,1);
    footer->addWidget(extract);
    strain->setObjectName("preservePulleyStrain");
    strain->setChecked(true);
    strain->setToolTip(en ? "Clear to retain the original stress-free length." : "修改滑轮时保持索初应变。取消勾选后保留原无应力长度。");
    footer->addWidget(strain);
    strain->setVisible(false);
    QObject::connect(tabs, &QTabWidget::currentChanged, strain, [strain,tabs,cablePage](int){ strain->setVisible(tabs->currentWidget()==cablePage); });
    const auto syncPolicy=[=] {
        const bool unified=dynamicMethod->currentData().toBool();
        restitutionLabel->setVisible(unified);
        restitution->setVisible(unified);
        const bool overridden=unified && !restitution->text().trimmed().isEmpty();
        overview->setDynamicPolicy(unified,overridden);
        auto* header=surfaces->horizontalHeaderItem(5);
        if(header->data(Qt::UserRole).toBool()==overridden) return;
        header->setData(Qt::UserRole,overridden);
        header->setText(overridden ? (en?"Damping (off)":"阻尼比（停用）") : (en?"Damping ratio":"法向阻尼比"));
        header->setToolTip(overridden ?
            (en?"Overridden by the model restitution. Clear it to use damping again.":"已指定全局恢复系数，清空后恢复按阻尼比换算。") :
            (en?"Leave blank for the dynamics default.":"留空沿用动力任务中的法向阻尼比。"));
        for(int i=0;i<surfaces->rowCount();++i) {
            auto* item=surfaces->item(i,5);
            if(!item || surfaces->item(i,0)->data(Qt::UserRole+1).toJsonObject().contains("facePair")) continue;
            setDampingCell(item,header);
        }
    };
    syncPolicy();
    QObject::connect(dynamicMethod,&QComboBox::currentIndexChanged,tabs,syncPolicy);
    QObject::connect(restitution,&QLineEdit::textChanged,tabs,syncPolicy);
    footer->addStretch();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    footer->addWidget(buttons);
    layout->addLayout(footer);
    QObject::connect(buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
    QObject::connect(buttons,&QDialogButtonBox::accepted,&dialog,[&] {
        QJsonObject updated;
        for (auto* table : {surfaces,cables}) {
            const auto& fields = table==surfaces ? surfaceKeys : cableKeys;
            QJsonArray rows;
            for (int i=0; i<table->rowCount(); ++i) {
                int invalidColumn;
                const auto row=gt::ui::contactRow(table,i,fields,&invalidColumn);
                if (invalidColumn>=0) {
                    tabs->setCurrentWidget(table==surfaces ? surfacePage : cablePage);
                    table->setCurrentCell(i,invalidColumn);
                    if (!(table->currentItem()->flags() & Qt::ItemIsEnabled)) {
                        QMessageBox::warning(&dialog,dialog.windowTitle(),
                            en ? "Clear restitution to correct the invalid damping ratio for this pair."
                               : "该接触对的阻尼比无效，请清空恢复系数后修正。");
                        tabs->setCurrentWidget(overview);
                        restitution->setFocus();
                        restitution->selectAll();
                        return;
                    }
                    table->editItem(table->currentItem());
                    return;
                }
                rows.append(row);
            }
            if (!rows.empty()) updated[table==surfaces ? "surfaceContacts" : "pulleys"]=rows;
        }
        if ((changedSurfaces || imported || data.contains("surfaceContacts")) && !updated.contains("surfaceContacts"))
            updated["surfaceContacts"] = QJsonArray{};
        if (!changedPulleys && updated.value("pulleys").toArray()==visible.value("pulleys").toArray()) {
            // Opening the structure editor must not freeze inherited element radii.
            updated.insert("pulleys",data.value("pulleys"));
        } else if (!updated.contains("pulleys") && (changedPulleys || data.contains("pulleys"))) {
            updated["pulleys"] = QJsonArray{};
        }
        if (automatic->isChecked() || data.contains("rigidBodyContact") || imported)
            updated["rigidBodyContact"] = automatic->isChecked();
        if (dynamicMethod->currentData().toBool() || data.contains("unifiedContact"))
            updated["unifiedContact"] = dynamicMethod->currentData().toBool();
        // Hiding this setting or opening an existing model must not discard
        // its optional override or quantize the saved double.
        const auto original = data.value("contactRestitution");
        const auto input = restitution->text().trimmed();
        if (!dynamicMethod->currentData().toBool() || (original.isDouble() && input==QString::number(original.toDouble(),'g',15))) {
            if (original.isDouble()) updated["contactRestitution"]=original;
        } else if (!input.isEmpty()) {
            bool ok=false;
            const double value=input.toDouble(&ok);
            if (!ok || !std::isfinite(value) || value<0. || value>1.) {
                QMessageBox::warning(&dialog,dialog.windowTitle(),
                    en ? "Enter a restitution coefficient from 0 to 1, or leave it blank for automatic."
                       : "冲击恢复系数请填写 0 到 1 之间的数值，留空时按阻尼比换算。");
                tabs->setCurrentWidget(overview);
                restitution->setFocus();
                restitution->selectAll();
                return;
            }
            updated["contactRestitution"]=value;
        }
        auto error = gt::model::checkFaceReferences(draft,updated);
        if (!error.isEmpty() || (updated!=data && !gt::model::setModelContactOptions(draft,updated,&error,strain->isChecked()))) {
            QMessageBox::warning(&dialog,dialog.windowTitle(),error);
            return;
        }
        const bool bodiesChanged = bodiesPage && gt::ui::applyCollisionBodies(draft, bodiesPage);
        changed = bodiesChanged || updated != data;
        dialog.accept();
    });
    gt::ui::localizeWidgetTree(&dialog);
    for (;;) {
        const int action=dialog.exec();
        if (action!=pickInViewport || !pendingPick) return action == QDialog::Accepted && changed;
        auto perform=std::move(pendingPick);
        pendingPick={};
        perform();
    }
}
