// Run via tests/run_solid_modeling_integration_tests.py --source tests/AiSlidingInterfaceTests.cpp
#include "MainWindow.h"
#include <cmath>
#include <algorithm>
#include <QMessageBox>
#include <QFile>
#include <QTimer>
#include "ui/UiScale.h"

#include <QApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSettings>
#include <QTemporaryDir>

#include <array>
#include <cstdlib>
#include <iostream>
#include <vector>
#include <stdexcept>
#include <string>

namespace {

template <class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field)                                                                                 \
    struct Name {                                                                                                 \
        using type = Type;                                                                                        \
        friend type member(Name);                                                                                 \
    };                                                                                                            \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(Save, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
ACCESS(Route, QStringList (MainWindow::*)(const QString&, const QStringList&) const,
       MainWindow::aiGuidePacksForRequest)
#undef ACCESS
int checks = 0;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

gt::ai::ToolResult tool(MainWindow& window, const QString& name, const QJsonObject& parameters = {}) {
    return (window.*member(Registry{})).execute({name, parameters});
}

std::string text(const gt::ai::ToolResult& result) {
    return (result.message + QStringLiteral(" ") +
            QString::fromUtf8(QJsonDocument(result.data).toJson(QJsonDocument::Compact)).left(4000))
        .toStdString();
}

QJsonObject call(MainWindow& w, const QString& name, const QJsonObject& p = {}) {
    auto r = tool(w, name, p);
    if (!r.ok)
        std::cerr << text(r) << std::endl;
    check(r.ok, name.toStdString());
    return r.data;
}

const QString run = "analysis.run_task";
using Obj = QJsonObject;

void test() {
    const QString key="analysis.sliding_interface";
    MainWindow win;
    QString dir=qEnvironmentVariable("CGCS_LAB_DIR");
    QString preset=qEnvironmentVariable("NC_PRESET","trilinear");
    auto def=call(win,key,{{"action","defaults"},{"preset",preset}});
    auto preview=call(win,key,{{"action","preview"},{"preset",preset},{"limit",3}});
    check(preview["centerMm"].toArray().size()==3,"preview page");
    check(!tool(win,key,{{"action","create"},{"preset",preset},{"pulleyMm",-2}}).ok,"reject invalid radius");
    auto args=Obj{{"action","create"},{"preset",preset}};
    if(qEnvironmentVariableIsSet("NC_OVERRIDES")){
        auto ext=QJsonDocument::fromJson(qgetenv("NC_OVERRIDES")).object();
        for(auto k:ext.keys())args[k]=ext.value(k);
    }
    auto task=call(win,key,args);
    check(task["taskId"].toInt()==1,"task #1");
    check(!tool(win,key,args).ok,"preserve current project");
    if(!dir.isEmpty()) check((win.*member(Save{}))(dir+"/"+preset+"-input.cgcs"),"save template");
    call(win,run,{{"taskId",1}});
    auto result=call(win,key,{{"action","read"},{"taskId",1},{"limit",5}});
    check(result["completed"].toBool() && result["rows"].toArray().size()==5,"postprocessing");
    std::cout<<result["summary"].toString().toStdString()<<" frames "<<result["rowsCount"].toInt()<<std::endl;
    QTemporaryDir tmp;
    QString file=(dir.isEmpty()?tmp.path():dir)+"/"+preset+".cgcs";
    check((win.*member(Save{}))(file),"save result");
    MainWindow reopened;
    QString error;
    check(reopened.loadProjectFromPath(file,&error),"reopen solved project "+error.toStdString());
    auto after=call(reopened,key,{{"action","read"},{"limit",5}});
    check(after["rowsCount"]==result["rowsCount"] && after["summary"]==result["summary"],"reopened curves and summary");
    auto packs=(reopened.*member(Route{}))("滑动界面 落锤", {});
    check(packs.contains("joint_drives"),"guide routing");
    std::cout<<"AI sliding interface OK"<<std::endl;
}
}
int main(int argc,char**argv){
    QApplication app(argc,argv);
    QTemporaryDir temp;
    app.setOrganizationName("CgcsSlidingChecks");app.setApplicationName("SlidingInterfaceTest");
    QSettings::setDefaultFormat(QSettings::IniFormat);QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,temp.path());
    gt::ui::UiScale::instance().initialize();
    QTimer guard; QObject::connect(&guard,&QTimer::timeout,[](){for(auto *w:QApplication::topLevelWidgets())if(auto *b=qobject_cast<QMessageBox*>(w);b&&b->isVisible()){std::cerr<<b->text().toStdString()<<std::endl;std::_Exit(3);}});guard.start(100);
    try {test();}catch(std::exception&e){std::cerr<<e.what()<<std::endl;std::_Exit(1);}
    std::_Exit(0);
}
