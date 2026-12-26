// tests/run_solid_modeling_integration_tests.py --source tests/DrivenCurveEntryTests.cpp
// Optional CGCS_TEST_PROJECT points to a solved two-support Z guide project.
#include "MainWindow.h"
#include "SupportGuideExample.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QComboBox>
#include <QContextMenuEvent>
#include <QDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QMenu>
#include <QPalette>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPushButton>
#include <QSettings>
#include <QSlider>
#include <QTemporaryDir>
#include <QTimer>
#include <QTreeWidget>

#include <cstdlib>
#include <iostream>

namespace {
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field)                                      \
    struct Name {                                                      \
        using type = Type;                                             \
        friend type member(Name);                                      \
    };                                                                 \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(Workspace, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(Tree, QTreeWidget* MainWindow::*, MainWindow::taskTree_)
ACCESS(SelectTask, gt::analysis::AnalysisTask* (MainWindow::*)(), MainWindow::selectedAnalysisTask)
ACCESS(Stamp, QLabel* MainWindow::*, MainWindow::viewportAnimationLabel_)
ACCESS(SetFrame, void (MainWindow::*)(int), MainWindow::handleDrivenAnimationStepChanged)
#undef ACCESS

void expect(bool ok, const QString& message) {
    if (!ok) {
        std::cerr << message.toStdString() << std::endl;
        std::_Exit(1);
    }
}

int frames = 0;
int opened = 0;

void inspect() {
    auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
    expect(dialog && dialog->objectName()=="forceDisplacementDialog","Expected XY dialog");
    auto box = [dialog](const char* name) {
        auto* c=dialog->findChild<QComboBox*>(name);
        expect(c!=nullptr,name);
        return c;
    };
    auto* source=box("fdForce");
    auto* node=box("fdNode");
    auto* kind=box("fdForceKind");
    auto* count=dialog->findChild<QSlider*>("fdSlider");
    auto* csv=dialog->findChild<QPushButton*>("fdExport");
    expect(count && count->maximum()>1 && csv && csv->isEnabled(),"Missing paired curve");
    if (!frames) frames=count->maximum();
    expect(count->maximum()==frames && source->currentData()=="support:5" &&
           node->currentData().toInt()==5 && box("fdDisplacementComponent")->currentData()=="z" &&
           box("fdForceComponent")->currentData()=="z","Wrong support curve or baseline");
    expect(source->findData("support:1")>=0,"Missing fixed support");
    source->setCurrentIndex(source->findData("support:1"));
    node->setCurrentIndex(node->findData(9));
    expect(node->currentData().toInt()==9 && csv->isEnabled() && count->maximum()==frames,
           "Fixed support vs. an independent displacement");
    if (!qEnvironmentVariableIsSet("CGCS_TEST_PROJECT")) {
        expect(kind->findData("point")>=0,"Point load source");
        kind->setCurrentIndex(kind->findData("point"));
        expect(count->maximum()==frames && csv->isEnabled() &&
               dialog->findChild<QLabel*>("fdReadout")->text().contains("12 N"),"Point load curve");
    }
    ++opened;
    dialog->reject();
}

QPoint location(QTreeWidget* tree,QTreeWidgetItem* item) {
    tree->scrollToItem(item);
    QApplication::processEvents();
    auto p=tree->visualItemRect(item).center();
    expect(tree->itemAt(p)==item && tree->viewport()->rect().contains(p),"Entry not visible");
    return p;
}

void click(QTreeWidget* tree,QTreeWidgetItem* item) {
    auto* viewport=tree->viewport();
    const QPoint p=location(tree,item);
    for (const auto type:{QEvent::MouseButtonPress,QEvent::MouseButtonRelease}) {
        QMouseEvent mouse(type,p,viewport->mapToGlobal(p),Qt::LeftButton,
                          type==QEvent::MouseButtonPress?Qt::LeftButton:Qt::NoButton,Qt::NoModifier);
        QApplication::sendEvent(viewport,&mouse);
    }
}

void run(const QTemporaryDir& tmp) {
    MainWindow window;
    QString path=qEnvironmentVariable("CGCS_TEST_PROJECT"),error;
    if (path.isEmpty()) {
        gt::io::ProjectWorkspace ws;
        auto& m=ws.modellingModel;
        auto task=makeGuideTask(m,11);
        const int group=m.addLoadGroup("Load group");
        expect(m.addPointLoad("Force Z",5,group,{0,0,12})>0,"Add point load");
        task.drivenOptions.activeLoadGroupIds.push_back(group);
        ws.analysisTaskState.tasks.append(task);
        path=tmp.filePath("input.cgcs");
        expect(gt::io::ProjectFileService::saveProjectWorkspace(path,ws,&error),error);
        expect(window.loadProjectFromPath(path,&error),error);
        const auto r=(window.*member(Registry{})).execute({"analysis.run_task",{{"taskId",task.id}}});
        expect(r.ok,r.message);
    } else {
        expect(window.loadProjectFromPath(path,&error),error);
    }
    (window.*member(Workspace{}))(2);
    window.resize(1410,888);
    window.show();
    QApplication::processEvents();
    auto* tree=window.*member(Tree{});
    expect(tree && tree->isVisible() && !QApplication::activeModalWidget(),"Analysis tree on open");
    auto* root=tree->topLevelItem(0);
    auto* task=root->child(0);
    QTreeWidgetItem *entry=nullptr,*response=nullptr,*animation=nullptr;
    for (QTreeWidgetItemIterator it(tree);*it;++it) {
        const QString key=(*it)->data(0,Qt::UserRole+3).toString();
        if (key=="force_displacement") {
            expect(!entry,"Duplicate curve");
            entry=*it;
        }
        if (key=="driven_response_curve") response=*it;
        if (key=="driven_animation") animation=*it;
    }
    expect(entry && response && entry->parent()->isExpanded() && task->isExpanded(),"Visible drive results");
    expect(!entry->parent()->child(entry->parent()->childCount()-1)->isExpanded(),"Collapsed steps");
    expect(animation!=nullptr,"Missing animation");
    if (qEnvironmentVariableIsSet("CGCS_TREE_CAPTURE"))
        expect(tree->parentWidget()->grab().save(qEnvironmentVariable("CGCS_TREE_CAPTURE")),"Tree capture");
    click(tree,animation);
    const auto* selected=(window.*member(SelectTask{}))();
    expect(selected && !selected->drivenResult.steps.empty(),"Selected drive");
    const auto& steps=selected->drivenResult.steps;
    if (steps.front().time>=0.) {
        auto* stamp=window.*member(Stamp{});
        for (int i:{0,int(steps.size()/2),int(steps.size()-1)}) {
            (window.*member(SetFrame{}))(i+1);
            const auto label=QStringLiteral("t = %1 s / %2 s").arg(steps.at(i).time,0,'g',8)
                .arg(steps.back().time,0,'g',8);
            expect(stamp && stamp->isVisible() && stamp->text()==label,"Driven playback timestamp");
        }
        std::cout<<"PASS playback through "<<steps.back().time<<" s"<<std::endl;
    }
    QTimer::singleShot(120,&window,inspect);
    click(tree,entry);
    expect(opened==1,"Open from click");
    QTimer::singleShot(120,&window,inspect);
    QKeyEvent enter(QEvent::KeyPress,Qt::Key_Return,Qt::NoModifier);
    QApplication::sendEvent(tree,&enter);
    expect(opened==2,"Open from keyboard");
    for (auto* target:{task,entry->parent()}) {
        auto p=location(tree,target);
        QTimer::singleShot(120,&window,[&] {
            auto* menu=qobject_cast<QMenu*>(QApplication::activePopupWidget());
            expect(menu && menu->actions().size()==1,"Single context entry");
            auto* action=menu->actions().front();
            expect(action->objectName()=="taskForceDisplacement","Unexpected context action");
            menu->setActiveAction(action);
            QTimer::singleShot(120,&window,inspect);
            QKeyEvent choose(QEvent::KeyPress,Qt::Key_Return,Qt::NoModifier);
            QApplication::sendEvent(menu,&choose);
        });
        QContextMenuEvent event(QContextMenuEvent::Mouse,p,tree->viewport()->mapToGlobal(p));
        QApplication::sendEvent(tree->viewport(),&event);
    }
    expect(opened==4,"Open from both context menus");
    QTimer::singleShot(120,&window,[&] {
        auto* dialog=qobject_cast<QDialog*>(QApplication::activeModalWidget());
        auto* button=dialog?dialog->findChild<QPushButton*>("openForceDisplacement"):nullptr;
        expect(button && button->isVisible(),"Response dialog curve shortcut");
        QTimer::singleShot(120,&window,inspect);
        button->click();
        expect(QApplication::activeModalWidget()==dialog,"Return to response curve");
        dialog->reject();
    });
    click(tree,response);
    expect(opened==5,"Open from existing response dialog");
    std::cout<<"PASS "<<opened<<" curve entries, "<<frames<<" frames"<<std::endl;
}
}

int main(int argc,char** argv) {
    QApplication app(argc,argv);
    QTemporaryDir tmp;
    expect(tmp.isValid(),"Temporary directory");
    app.setOrganizationName("CgcsCurveTests");
    app.setApplicationName("DrivenCurves");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,tmp.path());
    QApplication::setStyle("Fusion");
    QPalette colors;
    colors.setColor(QPalette::Window,QColor("#1e242b"));
    colors.setColor(QPalette::WindowText,QColor("#d5dde5"));
    colors.setColor(QPalette::Base,QColor("#1c2127"));
    colors.setColor(QPalette::Text,QColor("#c9d3dc"));
    colors.setColor(QPalette::Button,QColor("#262d35"));
    colors.setColor(QPalette::ButtonText,QColor("#d5dde5"));
    colors.setColor(QPalette::Highlight,QColor("#2f6fed"));
    colors.setColor(QPalette::Disabled,QPalette::Text,QColor("#5c6873"));
    app.setPalette(colors);
    auto& ui=gt::ui::UiScale::instance();
    ui.initialize();
    ui.applyApplicationFont();
    app.setStyleSheet(ui.globalStyleSheet());
    QTimer guard;
    QObject::connect(&guard,&QTimer::timeout,[]{
        auto* box=qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        if (box) expect(false,box->text());
    });
    guard.start(100);
    QTimer::singleShot(120000,[]{expect(false,"Timed out opening drive charts");});
    run(tmp);
    return 0;
}
