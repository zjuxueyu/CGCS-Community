#include "dialogs/DriveSelectionDialog.h"
#include "dialogs/ActuatorSchedules.h"
#include "SceneViewportWidget.h"
#include "ui/UiScale.h"
#include "ui/UiLanguage.h"
#include "model/GuiModel.h"

#include <QApplication>
#include <QToolButton>
#include <QStyledItemDelegate>
#include <QMouseEvent>
#include <QDialogButtonBox>
#include <QEventLoop>
#include <QFrame>
#include <QHeaderView>
#include <QKeyEvent>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QScopeGuard>
#include <QScreen>
#include <QStackedWidget>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>

namespace gt::ui {
namespace {
QString trDrive(const char* zh, const char* en) { return QString::fromUtf8(isEnglish() ? en : zh); }
QPushButton* button(const char* name, QString text) {
    auto* b = new QPushButton(text);
    b->setAutoDefault(false);
    b->setObjectName(name);
    return b;
}
SceneViewportWidget* visibleViewport(QWidget* parent) {
    for (auto* window = parent; window; window = window->parentWidget()) {
        for (auto* view : window->findChildren<SceneViewportWidget*>())
            if (view->isVisible()) return view;
    }
    return nullptr;
}
// Use the whole constraint axis row as the check target, including the check indicator.
// The default delegate handles Space, but must not toggle a mouse click twice.
class AxisCheckDelegate final : public QStyledItemDelegate {
public:
    using QStyledItemDelegate::QStyledItemDelegate;
    bool editorEvent(QEvent* event, QAbstractItemModel* model, const QStyleOptionViewItem& option,
                     const QModelIndex& index) override {
        switch (event->type()) {
        case QEvent::MouseButtonPress:
        case QEvent::MouseButtonDblClick:
        case QEvent::MouseButtonRelease: {
            const auto* mouse=static_cast<QMouseEvent*>(event);
            if (mouse->button()!=Qt::LeftButton || !option.rect.contains(mouse->pos())) return false;
            if (event->type()==QEvent::MouseButtonRelease) {
                const bool checked=index.data(Qt::CheckStateRole).toInt()==Qt::Checked;
                return model->setData(index,checked ? Qt::Unchecked : Qt::Checked,Qt::CheckStateRole);
            }
            return true;
        }
        default:
            return QStyledItemDelegate::editorEvent(event,model,option,index);
        }
    }
};
}

QString DriveSelectionDialog::pageTitle(Page page) {
    switch (page) {
    case DriveSelectionDialog::Joint: return trDrive("添加关节驱动", "Add joint drive");
    case DriveSelectionDialog::Cable: return trDrive("添加索驱动", "Add cable drive");
    case DriveSelectionDialog::Chamber: return trDrive("添加充气驱动", "Add pneumatic drive");
    case DriveSelectionDialog::Support: return trDrive("添加支座驱动", "Add support drive");
    }
    return {};
}

DriveSelectionDialog::DriveSelectionDialog(QWidget* parent, const model::GuiModel& source,
        const QJsonArray&, double, const std::vector<JointChoice>& axes,
        const ActuatorSchedules& cables, const ActuatorSchedules& air, Page first, int index,
        const std::vector<JointChoice>& supportAxes)
    : QDialog(parent), model(source), lines(cables), chambers(air), viewport(visibleViewport(parent)) {
    setObjectName("driveSelectionDialog");
    setWindowTitle(pageTitle(first));
    auto* root = new QVBoxLayout(this);
    summary = new QLabel;
    root->addWidget(summary);
    pages = new QStackedWidget;
    pages->setObjectName("drivePickerPages");
    if (viewport) pages->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    else pages->setMinimumWidth(dp(250));
    root->addWidget(pages,1);
    hint = new QLabel;
    hint->setWordWrap(true);
    root->addWidget(hint);

    auto makeTable = [](int rows, const char* name) {
        auto* data = new QTableWidget(rows,1);
        data->setObjectName(name);
        data->setEditTriggers(QAbstractItemView::NoEditTriggers);
        data->setSelectionMode(QAbstractItemView::SingleSelection);
        data->setSelectionBehavior(QAbstractItemView::SelectRows);
        data->setShowGrid(false);
        data->setAlternatingRowColors(true);
        data->horizontalHeader()->hide();
        data->horizontalHeader()->setStretchLastSection(true);
        data->verticalHeader()->hide();
        data->verticalHeader()->setDefaultSectionSize(dp(29));
        data->setMinimumHeight(dp(40));
        return data;
    };
    auto list = [&](Page kind) {
        auto* page = new QWidget;
        auto* layout = new QVBoxLayout(page);
        layout->setContentsMargins(0,0,0,0);
        const auto& options = kind == Joint ? axes : supportAxes;
        const bool load = kind == Chamber;
        auto* data = makeTable(int(load ? chambers.curves.size() : options.size()),
                               load ? "selectChambers" : kind == Joint ? "selectJoints" : "selectSupports");
        for (int i = 0; i < data->rowCount(); ++i) {
            auto* item = new QTableWidgetItem(load ? chambers.curves[i].title + "   " + chambers.curves[i].quantity()
                                                  : options[i].title);
            item->setData(Qt::UserRole, load ? chambers.curves[i].id : options[i].id);
            if (!load) item->setData(Qt::UserRole+1,options[i].axis);
            item->setToolTip(item->text());
            const bool enabled = load ? chambers.curves[i].enabled : options[i].enabled;
            item->setCheckState(enabled ? Qt::Checked : Qt::Unchecked);
            data->setItem(i,0,item);
            data->setRowHidden(i, viewport && load && !enabled);
        }
        auto* tools = new QHBoxLayout;
        tools->addWidget(new QLabel(load ? trDrive("气室", "Chambers")
                    : kind == Joint ? trDrive("关节列表", "Joints") : trDrive("支座 · 平移方向", "Support translations")),1);
        for (bool all : {true,false}) {
            if (all && viewport) continue;
            auto* b = button(all ? "selectAll" : "selectNone",all ? trDrive("全选","All") : trDrive("清空","None"));
            tools->addWidget(b);
            connect(b,&QPushButton::clicked,this,[this,all,data,kind] {
                const QSignalBlocker block(data);
                for (int i=0; i<data->rowCount(); ++i) {
                    data->item(i,0)->setCheckState(all ? Qt::Checked : Qt::Unchecked);
                    data->setRowHidden(i, viewport && kind==Chamber);
                }
                data->setCurrentCell(-1,-1);
                showSelection();
            });
        }
        layout->addLayout(tools);
        layout->addWidget(data,1);
        if (data->rowCount() && (!viewport || (first == kind && index >= 0)))
            data->setCurrentCell(first == kind && index >= 0 ? index : 0,0);
        connect(data,&QTableWidget::currentCellChanged,this,[this] { if (picking) highlight(); });
        connect(data,&QTableWidget::cellChanged,this,[this,data](int row) {
            if (data!=loads && data->item(row,0)->checkState()!=Qt::Checked) {
                data->clearSelection();
                data->setCurrentCell(-1,-1);
            } else data->setCurrentCell(row,0);
            showSelection();
        });
        if (!load) data->setItemDelegate(new AxisCheckDelegate(data));
        else connect(data,&QTableWidget::cellDoubleClicked,this,[data](int row) {
            auto* item=data->item(row,0);
            item->setCheckState(item->checkState()==Qt::Checked ? Qt::Unchecked : Qt::Checked);
        });
        pages->addWidget(page);
        return data;
    };
    joints = list(Joint);
    auto* pane = new QWidget;
    pages->addWidget(pane);
    loads = list(Chamber);
    supports = list(Support);
    auto* layout = new QVBoxLayout(pane);
    layout->setContentsMargins(0,0,0,0);
    auto* groupBar = new QHBoxLayout;
    groupBar->addWidget(new QLabel(trDrive("索组", "Groups")),1);
    auto* create = button("newCableGroup",trDrive("新建","New"));
    remove = button("removeCableGroup",trDrive("删除组","Delete"));
    groupBar->addWidget(create);
    groupBar->addWidget(remove);
    layout->addLayout(groupBar);
    groups = new QListWidget;
    groups->setObjectName("cableGroups");
    groups->setAlternatingRowColors(true);
    groups->setMinimumHeight(dp(44));
    layout->addWidget(groups,1);
    auto* memberLabel = new QLabel(trDrive("组内成员 · 共用一条曲线","Members · shared curve"));
    memberLabel->setWordWrap(true);
    layout->addWidget(memberLabel);
    members = new QListWidget;
    members->setObjectName("cableMembers");
    members->setSelectionMode(QAbstractItemView::ExtendedSelection);
    members->setMinimumHeight(dp(44));
    layout->addWidget(members,1);
    auto* actions = new QHBoxLayout;
    split = button("separateCables",trDrive("拆分索组","Split group"));
    drop = button("dropCable",trDrive("移出所选","Remove"));
    actions->addWidget(split);
    actions->addWidget(drop);
    layout->addLayout(actions);
    candidateLines = nullptr;
    if (!viewport) {
        candidateLines = makeTable(int(lines.curves.size()), "selectCables");
        layout->addWidget(new QLabel(trDrive("选择加入当前组的索段", "Select cable spans for this group")));
        layout->addWidget(candidateLines,2);
        for (int i = 0; i < candidateLines->rowCount(); ++i) {
            const auto& c = lines.curves[i];
            auto* item = new QTableWidgetItem(c.title);
            item->setData(Qt::UserRole,c.id);
            item->setData(Qt::UserRole+1,c.segmentIndex);
            item->setCheckState(Qt::Unchecked);
            item->setToolTip(c.issue.isEmpty() ? c.description() : c.issue);
            if (!c.issue.isEmpty()) item->setFlags(item->flags() & ~Qt::ItemIsEnabled);
            candidateLines->setItem(i,0,item);
        }
        connect(candidateLines,&QTableWidget::cellChanged,this,[this](int row) {pickCables({row},true);});
    }
    int active = -1;
    for (int i=0; i<int(lines.curves.size()); ++i) {
        const auto& c = lines.curves[i];
        if (c.issue.isEmpty()) eligible.insert(c.id);
        if (!c.enabled) continue;
        auto m = lines.members(i);
        if (m.empty() || m.front()!=i) continue;
        if (first==Cable && std::find(m.begin(),m.end(),index)!=m.end()) active=int(sets.size());
        sets.push_back(std::move(m));
    }
    if (active < 0) {
        active = int(sets.size());
        sets.emplace_back();
    }
    create->setEnabled(!eligible.isEmpty());
    connect(groups,&QListWidget::currentRowChanged,this,[this] { showSelection(); });
    connect(create,&QPushButton::clicked,this,[this] {
        const auto empty=std::find_if(sets.begin(),sets.end(),[](const auto& s){return s.empty();});
        if (empty!=sets.end()) groups->setCurrentRow(int(empty-sets.begin()));
        else { sets.emplace_back(); redrawGroups(int(sets.size())-1); }
    });
    connect(remove,&QPushButton::clicked,this,[this] {
        const int row=groups->currentRow();
        if (row < 0) return;
        sets.erase(sets.begin()+row);
        if (sets.empty()) sets.emplace_back();
        redrawGroups(std::min(row,int(sets.size())-1));
    });
    connect(drop,&QPushButton::clicked,this,[this] {
        const int row=groups->currentRow();
        if (row < 0) return;
        for (auto* item:members->selectedItems()) std::erase(sets[row],item->data(Qt::UserRole).toInt());
        redrawGroups(row);
    });
    connect(members,&QListWidget::itemSelectionChanged,this,[this]{drop->setEnabled(!members->selectedItems().empty());});
    connect(split,&QPushButton::clicked,this,[this] {
        const int row=groups->currentRow();
        if (row < 0 || sets[row].size()<2) return;
        const auto previous=sets[row];
        sets[row].resize(1);
        for (size_t i=1;i<previous.size();++i) sets.push_back({previous[i]});
        redrawGroups(row);
    });
    pages->setCurrentIndex(first);
    redrawGroups(active);
    if (viewport) {
        viewportResult=MainViewport;
        return;
    }
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok|QDialogButtonBox::Cancel);
    buttons->button(QDialogButtonBox::Ok)->setText(trDrive("应用选择","Apply selection"));
    buttons->button(QDialogButtonBox::Ok)->setObjectName("applyDriveSelection");
    buttons->button(QDialogButtonBox::Cancel)->setText(trDrive("取消","Cancel"));
    connect(buttons,&QDialogButtonBox::accepted,this,[this]{ if (confirm()) accept(); });
    connect(buttons,&QDialogButtonBox::rejected,this,&QDialog::reject);
    root->addWidget(buttons);
    resize(dps(440,575).boundedTo(screen()->availableGeometry().size()-QSize(40,80)));
}

int DriveSelectionDialog::exec() {
    return viewportResult<0 ? QDialog::exec() : viewportResult;
}

QTableWidget* DriveSelectionDialog::table(Page kind) const {
    return kind == Joint ? joints : kind == Support ? supports : loads;
}

bool DriveSelectionDialog::checked(Page kind, int index) const {
    return table(kind)->item(index,0)->checkState()==Qt::Checked;
}
std::vector<std::vector<int>> DriveSelectionDialog::cableGroups() const {
    auto result=sets;
    std::erase_if(result,[](const auto& group){return group.empty();});
    return result;
}
DriveSelectionDialog::Page DriveSelectionDialog::page() const {
    return Page(pages->currentIndex());
}
int DriveSelectionDialog::selected() const {
    if (page()==Cable) {
        const int row=groups->currentRow();
        return row<0 || sets[row].empty() ? -1 : sets[row].front();
    }
    return table(page())->currentRow();
}
void DriveSelectionDialog::count() {
    const auto active=[this](Page kind) {
        int n=0;
        for (int i=0;i<table(kind)->rowCount();++i) n+=checked(kind,i);
        return n;
    };
    if (picking) {
        summary->setText(page()==Cable ? trDrive("D%1   已选 %2 项","D%1   %2 selected")
                          .arg(groups->currentRow()+1).arg(members->count())
                          : page()==Support ? trDrive("已选 %1 轴","%1 axes").arg(active(page()))
                          : trDrive("已选 %1 项","%1 selected").arg(active(page())));
        highlight();
    } else {
        summary->setText(trDrive("关节 %1    索组 %2    充气 %3    支座 %4","Joints %1   Groups %2   Chambers %3   Supports %4")
            .arg(active(Joint)).arg(cableGroups().size()).arg(active(Chamber)).arg(active(Support)));
    }
}
void DriveSelectionDialog::showSelection() {
    if (page()==Cable) {
        members->clear();
        const int row=groups->currentRow();
        const bool valid=row>=0 && row<int(sets.size());
        if (valid) {
            for (int i:sets[row]) {
                const auto& c=lines.curves[i];
                auto* item=new QListWidgetItem(c.title,members);
                item->setData(Qt::UserRole,i);
                item->setToolTip(c.issue.isEmpty() ? c.description() : c.issue);
            }
        }
        if (candidateLines) {
            const QSignalBlocker block(candidateLines);
            for (int i=0;i<candidateLines->rowCount();++i) {
                const bool on=valid && std::find(sets[row].begin(),sets[row].end(),i)!=sets[row].end();
                candidateLines->item(i,0)->setCheckState(on ? Qt::Checked : Qt::Unchecked);
            }
        }
        split->setEnabled(members->count()>1);
        remove->setEnabled(members->count() || groups->count()>1);
        drop->setEnabled(false);
        const auto action = viewport ? trDrive("点选增减，框选加入。", "Click to toggle or box-select to add. ")
                                     : trDrive("组内共用第一项的时程。", "The first member sets the schedule. ");
        hint->setText(action + (lines.cableFrictionEnabled()
            ? trDrive("索摩擦已开启，按所选段收放。", "Cable friction on. Feed each selected span.")
            : trDrive("仅高亮所选段。索摩擦关闭时按整根索计算，每根只计一次。",
                      "Only picked spans are highlighted. With friction off each cable is driven once as a whole.")));
    } else if (!viewport) {
        hint->setText(trDrive("勾选需要激活的驱动。", "Check the drives to activate."));
    } else if (page()==Chamber) {
        hint->setText(trDrive("点选或框选气室膜面。", "Pick or box-select membranes."));
    } else {
        hint->setText(page()==Joint
            ? trDrive("点列表或模型选择，再点取消。", "Click a row or joint to select it. Click again to deselect.")
            : trDrive("点支座定位，在列表选方向。", "Select axes here or click a support to locate it."));
    }
    count();
}
void DriveSelectionDialog::redrawGroups(int index) {
    const QSignalBlocker block(groups);
    groups->clear();
    for (int i=0;i<int(sets.size());++i) {
        const auto& g=sets[i];
        const auto title=g.empty() ? trDrive("点选索段加入","Pick cable spans")
            : g.size()==1 ? lines.curves[g.front()].title
            : trDrive("索组 #%1 · %2 项","Group #%1 · %2 members").arg(lines.curves[g.front()].id).arg(g.size());
        groups->addItem(QString("D%1    %2").arg(i+1).arg(title));
    }
    groups->setCurrentRow(index);
    showSelection();
}
void DriveSelectionDialog::pickCables(const QSet<int>& rows, bool toggle) {
    const int row=groups->currentRow();
    if (page()!=Cable || row<0 || rows.isEmpty()) return;
    auto& group=sets[row];
    const bool whole = !lines.cableFrictionEnabled();
    QSet<int> picked;
    for (int i=0; i<int(lines.curves.size()); ++i) {
        const auto& c=lines.curves[i];
        if (!rows.contains(i) || !c.issue.isEmpty()) continue;
        if (whole) {
            // A box crossing several spans must only add one length command.
            if (picked.contains(c.id)) continue;
            picked.insert(c.id);
            const auto same = std::find_if(group.begin(), group.end(),
                [&](int j) { return lines.curves[j].id == c.id; });
            if (same != group.end() && *same != i) {
                if (toggle) *same = i;
                continue;
            }
        }
        if (std::find(group.begin(),group.end(),i)!=group.end()) {
            if (toggle) std::erase(group,i);
            continue;
        }
        for (auto& other:sets)
            std::erase_if(other,[&](int j){
                return j == i || (whole && lines.curves[j].id == c.id);
            });
        group.push_back(i);
    }
    const int before=int(std::count_if(sets.begin(),sets.begin()+row,[](const auto& s){return s.empty();}));
    const bool blank=group.empty();
    std::erase_if(sets,[](const auto& g){return g.empty();});
    if (blank) sets.insert(sets.begin()+row-before,std::vector<int>{});
    redrawGroups(row-before);
}

void DriveSelectionDialog::pickObjects(const QSet<int>& ids, bool toggle) {
    if (ids.isEmpty()) return;
    if (page()==Cable) {
        QSet<int> rows;
        for (int i=0;i<int(lines.curves.size());++i) {
            const auto& c=lines.curves[i];
            if (ids.contains(c.id) && !c.segmentIndex && c.issue.isEmpty()) rows.insert(i);
        }
        pickCables(rows,toggle);
        return;
    }
    auto* data=table(page());
    const QSignalBlocker block(data);
    QSet<int> targets=ids;
    if (page()==Chamber) {
        targets.clear();
        for (const auto& load:chambers.curves)
            for (int face:load.membranes)
                if (ids.contains(face)) {targets.insert(load.id);break;}
    }
    QHash<int,int> multiplicity;
    for (int i=0;i<data->rowCount();++i) ++multiplicity[data->item(i,0)->data(Qt::UserRole).toInt()];
    int focus=-1;
    for (int i=0;i<data->rowCount();++i) {
        auto* item=data->item(i,0);
        const int id=item->data(Qt::UserRole).toInt();
        if (!targets.contains(id)) continue;
        if (focus<0) focus=i;
        // The user chooses the precise direction of multi-axis constraints.
        // A box should never activate three translations indiscriminately.
        if (multiplicity.value(id)==1)
            item->setCheckState(toggle && item->checkState()==Qt::Checked ? Qt::Unchecked : Qt::Checked);
        if (page()==Chamber) data->setRowHidden(i,item->checkState()!=Qt::Checked);
    }
    if (focus<0) return;
    const int id=data->item(focus,0)->data(Qt::UserRole).toInt();
    const bool multi=multiplicity.value(id)>1;
    if (!multi && !checked(page(),focus)) {
        data->clearSelection();
        data->setCurrentCell(-1,-1);
    } else {
        data->setCurrentCell(focus,0);
        data->scrollToItem(data->item(focus,0),multi ? QAbstractItemView::PositionAtCenter
                                                    : QAbstractItemView::EnsureVisible);
    }
    showSelection();
    if (multi) {
        hint->setText(page()==Support
            ? trDrive("支座 #%1，请在列表选方向。", "Support #%1 located. Select its axes below.").arg(id)
            : trDrive("请在列表中选择此关节的驱动轴。", "Choose the drive axis for this joint in the list."));
    }
}

void DriveSelectionDialog::highlight() {
    if (!picking) return;
    using View=SceneViewportWidget;
    QVector<View::PreviewMarker> markers;
    QVector<View::PreviewSegment> edges;
    QVector<View::InflationChamberPreview> air;
    const QColor color("#ffc65b");
    if (page()==Cable) {
        const int row=groups->currentRow();
        if (row>=0) for (int i:sets[row]) {
            const auto& c=lines.curves[i];
            const auto* line=model.findElement(c.id);
            if (!line) continue;
            const auto& path=line->subnodeIds;
            for (int j=1;j<int(path.size());++j)
                if (!c.segmentIndex || j==c.segmentIndex)
                    edges.push_back({path[j-1],path[j],color});
        }
    } else {
        auto* data=table(page());
        const auto* focus=data->currentItem();
        const int current=focus ? focus->data(Qt::UserRole).toInt() : -1;
        QSet<int> drawn;
        for (int i=0;i<data->rowCount();++i) {
            if (data->isRowHidden(i) || (!checked(page(),i) && data->currentRow()!=i)) continue;
            const int id=data->item(i,0)->data(Qt::UserRole).toInt();
            if (drawn.contains(id)) continue;
            drawn.insert(id);
            if (page()==Chamber) {
                const auto& curve=chambers.curves[i];
                auto mode=model::InflationClosureMode::ClosedSurface;
                for (const auto& load:model.inflationLoads())
                    if (load.id==id) {mode=load.closureMode;break;}
                air.push_back({id,curve.membranes,mode,curve.title});
            } else if (const auto* c=model.findConstraint(id)) {
                const auto& pins=c->subnodeIds;
                if (pins.empty()) continue;
                const bool focused=id==current;
                const auto tint=focused ? color : QColor("#58c3ff");
                if (focused) {
                    QString label=QString("#%1").arg(id);
                    if (page()==Support && focus->checkState()==Qt::Checked)
                        label+=" · "+focus->data(Qt::UserRole+1).toString();
                    markers.push_back({pins.front(),label,tint,false,true});
                }
                else markers.push_front({pins.front(),{},tint,false,false});
                if (page()==Joint) {
                    if (pins.size()>=2) edges.push_back({pins[0],pins[1],tint});
                    if (pins.size()>=4) edges.push_back({pins[2],pins[3],tint});
                }
            }
        }
    }
    viewport->setConstraintPreview(markers,edges);
    viewport->setInflationChamberPreview(air);
}
bool DriveSelectionDialog::confirm() {
    for (const auto& group:sets) {
        if (group.size()<2) continue;
        const auto& leader=lines.curves[group.front()];
        const bool different=std::any_of(group.begin()+1,group.end(),[&](int i){
            const auto& c=lines.curves[i];
            return !c.untouched && c.points!=leader.points;
        });
        if (!different) continue;
        if (QMessageBox::question(picking ? static_cast<QWidget*>(viewport) : static_cast<QWidget*>(this),windowTitle(),
            trDrive("所选索段原有的时程不同。确认各组都采用第一项的时程？",
                    "Some selected spans have different schedules. Use the first member’s schedule for each group?"),
            QMessageBox::Yes|QMessageBox::Cancel,QMessageBox::Cancel)!=QMessageBox::Yes) return false;
        break;
    }
    return true;
}

// The editor is suspended while the usual viewport camera and selection tools
// are in use. Keep all edits in this picker until the user presses Finish.
void DriveSelectionDialog::pickInViewport() {
    viewportResult = Rejected;
    if (!viewport || viewport->pickMode()!=SceneViewportWidget::PickMode::None) return;
    picking = true;
    QEventLoop loop;
    // Cover the project browser without changing the workspace layout, its
    // model, or its selection. Embedded viewports may not have a browser.
    QWidget* sidebar=nullptr;
    for (auto* pane:viewport->window()->findChildren<QWidget*>("leftInfoPanel")) {
        if (pane->isVisible() && pane->width()>=dp(180) && pane->findChild<QWidget*>("projectSearchEdit")) {
            sidebar=pane;
            break;
        }
    }
    QFrame bar(sidebar ? sidebar : viewport);
    bar.setObjectName("driveViewportBar");
    bar.setStyleSheet(QStringLiteral(
        "QFrame#driveViewportBar{background:#1a1f25;border:1px solid #303b45;border-radius:%1px;}"
        "QLabel,QCheckBox{color:#d5dde5;}"
        "QTableWidget::item:selected,QListWidget::item:selected{background:#244672;color:white;}"
        "QPushButton{background:#262d35;color:#d5dde5;border:1px solid #3a4550;"
        "border-radius:%2px;min-height:%3px;padding:0 %4px;}"
        "QPushButton:hover{background:#374453;}"
        "QPushButton:disabled{color:#778390;background:#1c2127;}"
        "QPushButton#finishDrivePick{background:#2f6fed;border-color:#2f6fed;color:white;}"
        "QPushButton#finishDrivePick:hover{background:#4b83f0;}")
        .arg(dp(8)).arg(dp(5)).arg(dp(24)).arg(dp(4)));
    auto* panel = new QVBoxLayout(&bar);
    panel->setContentsMargins(dp(8),dp(8),dp(8),dp(8));
    panel->setSpacing(dp(6));
    auto* title = new QLabel(pageTitle(page()));
    title->setStyleSheet("font-weight:700;");
    title->setWordWrap(true);
    summary->setWordWrap(true);
    auto* heading = new QHBoxLayout;
    heading->addWidget(title,1);
    heading->addWidget(summary);
    panel->addLayout(heading);
    hint->setStyleSheet("color:#aebed0;");
    panel->addWidget(hint);
    panel->addWidget(pages,1);
    auto* line = new QHBoxLayout;
    auto* finish = button("finishDrivePick",trDrive("完成","Finish"));
    auto* cancel = button("cancelDrivePick",trDrive("取消","Cancel"));
    finish->setToolTip(trDrive("回车完成拾取","Enter to finish"));
    cancel->setToolTip(trDrive("Esc 取消拾取","Esc to cancel"));
    line->addWidget(finish);
    line->addWidget(cancel);
    panel->addLayout(line);
    pages->show();
    summary->show();
    hint->show();
    const bool constraint = page()==Joint || page()==Support;
    QSet<int> candidates;
    if (constraint) {
        auto* data=table(page());
        for (int i=0;i<data->rowCount();++i) candidates.insert(data->item(i,0)->data(Qt::UserRole).toInt());
    } else if (page()==Chamber) {
        for (const auto& load:chambers.curves)
            for (int face:load.membranes) candidates.insert(face);
    } else candidates=eligible;
    int segment=0;
    connect(viewport,&SceneViewportWidget::constraintPicked,&loop,[&](int id){
        if (constraint && candidates.contains(id)) pickObjects({id},true);
    });
    connect(viewport,&SceneViewportWidget::elementSegmentPicked,&loop,[&](int,int s){segment=s;});
    connect(viewport,&SceneViewportWidget::elementPicked,&loop,[&](int id){
        const int slot=segment;
        segment=0;
        if (constraint || !candidates.contains(id)) return;
        if (page()==Cable && slot>0) {
            for (int i=0;i<int(lines.curves.size());++i) {
                const auto& c=lines.curves[i];
                if (c.id==id && c.segmentIndex==slot && c.issue.isEmpty()) {
                    pickCables({i},true);
                    return;
                }
            }
        }
        pickObjects({id},true);
    });
    connect(viewport,&SceneViewportWidget::elementSegmentsBoxPicked,&loop,
        [&](const QVector<QPair<int,int>>& spans) {
            if (page()!=Cable) return;
            const QSet<QPair<int,int>> hits(spans.begin(),spans.end());
            QSet<int> rows;
            for (int i=0;i<int(lines.curves.size());++i) {
                const auto& c=lines.curves[i];
                if (hits.contains({c.id,c.segmentIndex})) rows.insert(i);
            }
            pickCables(rows,false);
        });
    connect(viewport,&SceneViewportWidget::boxSelectionRequested,&loop,
        [&](const QVector<int>&,const QVector<int>& elements,const QVector<int>&,const QVector<int>& constraints,
            const QVector<int>&,const QVector<int>&,Qt::KeyboardModifiers,bool point) {
            if (point) return;
            const auto& ids=constraint ? constraints : elements;
            pickObjects(QSet<int>(ids.begin(),ids.end()),false);
        });
    connect(viewport,&SceneViewportWidget::pickModeEnded,&loop,&QEventLoop::quit);
    connect(finish,&QPushButton::clicked,&loop,[&]{
        if (!confirm()) return;
        viewportResult=Accepted;
        loop.quit();
    });
    connect(cancel,&QPushButton::clicked,&loop,&QEventLoop::quit);
    class Filter final : public QObject {
    public:
        QWidget* view;
        QWidget* panel;
        QPushButton* done;
        QEventLoop* loop;
        int compactHeight;
        void position() {
            if (panel->parentWidget()!=view) {
                panel->setGeometry(panel->parentWidget()->rect());
                return;
            }
            const int gap=dp(8);
            panel->setGeometry(gap,gap,std::min(dp(222),std::max(1,view->width()-2*gap)),
                               std::min(compactHeight,std::max(1,view->height()-2*gap)));
        }
        bool eventFilter(QObject* obj,QEvent* event) override {
            if (obj==panel->parentWidget() && event->type()==QEvent::Resize) position();
            if (QApplication::activeModalWidget()) return false;
            if (event->type()==QEvent::KeyPress) {
                int key=static_cast<QKeyEvent*>(event)->key();
                if (key==Qt::Key_Escape) {loop->quit();return true;}
                if (key==Qt::Key_Return || key==Qt::Key_Enter) {done->click();return true;}
                if (auto* w=qobject_cast<QWidget*>(obj); w && panel->isAncestorOf(w)) return false;
                return key!=Qt::Key_Shift && key!=Qt::Key_Control && key!=Qt::Key_Alt;
            }
            if (event->type()==QEvent::Shortcut || event->type()==QEvent::Close) return true;
            if (event->type()!=QEvent::MouseButtonPress && event->type()!=QEvent::MouseButtonDblClick) return false;
            auto* w=qobject_cast<QWidget*>(obj);
            return w && w!=view && !view->isAncestorOf(w) && w!=panel && !panel->isAncestorOf(w);
        }
    } filter;
    filter.view=viewport;
    filter.panel=&bar;
    filter.done=finish;
    filter.loop=&loop;
    filter.compactHeight=dp(page()==Cable ? 370 : constraint ? 510 : 240);
    const auto previous=viewport->displayOptions();
    const auto rendering=viewport->renderSettings();
    const auto camera=viewport->cameraState();
    // Reflect the temporary view in the main toolbar without writing display preferences.
    QToolButton *solid=nullptr, *visibility=nullptr, *isolate=nullptr;
    bool wasSolid=false, wasIsolated=false;
    QVariant rigid, constraints, nodes;
    if (constraint) {
        for (auto* b:viewport->window()->findChildren<QToolButton*>()) {
            const auto key=b->property("overlayKey").toString();
            if (key=="SEC") solid=b;
            if (key=="VIS") visibility=b;
            if (key=="SEL") isolate=b;
        }
        if (solid) {
            const QSignalBlocker block(solid);
            wasSolid=solid->isChecked();
            rigid=solid->property("showRigidBody3d");
            solid->setChecked(true);
            solid->setProperty("showRigidBody3d",true);
        }
        if (visibility) {
            constraints=visibility->property("showConstraints");
            visibility->setProperty("showConstraints",true);
            nodes=visibility->property("showNodes");
            visibility->setProperty("showNodes",false);
        }
        if (isolate) {
            const QSignalBlocker block(isolate);
            wasIsolated=isolate->isChecked();
            isolate->setChecked(false);
        }
        auto settings=rendering;
        settings.mode=gt::rendering::RenderMode::Engineering;
        settings.transparentBackground=false;
        viewport->setRenderSettings(settings);
    }
    const auto restore=qScopeGuard([&] {
        if (solid) {
            const QSignalBlocker block(solid);
            solid->setChecked(wasSolid);
            solid->setProperty("showRigidBody3d",rigid);
        }
        if (visibility) {
            visibility->setProperty("showConstraints",constraints);
            visibility->setProperty("showNodes",nodes);
        }
        if (isolate) {
            const QSignalBlocker block(isolate);
            isolate->setChecked(wasIsolated);
        }
        if (constraint) viewport->setRenderSettings(rendering);
        if (constraint || page()==Cable) viewport->setCameraState(camera);
        viewport->setDisplayOptions(previous);
    });
    auto options=previous;
    if (constraint) {
        options.showEntities=true;
        options.showSolidEdges=true;
        options.showNodes=false;
        options.showOnlySelection=false;
        options.showConstraints=true;
    }
    if (page()==Chamber) options.showMembranes=true;
    viewport->setProperty("driveSelectionActive",true);
    viewport->setDisplayOptions(options);
    if (constraint || page()==Cable) {
        // Include the rigid-body surfaces and outer cables, leaving room
        // for the side tools and the active joint label.
        viewport->fitView();
        auto fit=viewport->cameraState();
        fit.zoomScale*=.88f;
        fit.panOffset*=.88;
        viewport->setCameraState(fit);
    }
    viewport->setElementPickFilter(QVector<int>(candidates.begin(),candidates.end()));
    if (constraint) viewport->beginConstraintPick(title->text());
    else viewport->beginElementPick(title->text());
    showSelection();
    filter.position();
    bar.show();
    bar.raise();
    viewport->setFocus();
    qApp->installEventFilter(&filter);
    loop.exec();
    qApp->removeEventFilter(&filter);
    picking=false;
    bar.hide();
    pages->setParent(this);
    summary->setParent(this);
    hint->setParent(this);
    viewport->setConstraintPreview({},{});
    viewport->setInflationChamberPreview({});
    viewport->clearElementPickFilter();
    viewport->endPickMode();
    viewport->setProperty("driveSelectionActive",false);
    setResult(viewportResult);
}
} // namespace gt::ui
