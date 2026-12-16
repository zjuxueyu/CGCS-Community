// Native GUI regression. Link with the application's objects, excluding main.cpp.
// Network replies and source pickers are local test doubles; no API is contacted.
#include "MainWindow.h"
#include "ui/UiScale.h"
#include <QAction>
#include <QApplication>
#include <QDir>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLineEdit>
#include <QMessageBox>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>
#include <QUuid>
#include <iostream>
#include <stdexcept>

namespace {
using O=QJsonObject;using A=QJsonArray;
template<class Tag,typename Tag::type Member> struct Access {friend typename Tag::type member(Tag){return Member;}};
#define ACCESS(Name,Type,Field) struct Name{using type=Type;friend type member(Name);};template struct Access<Name,&MainWindow::Field>;
ACCESS(Registry,gt::ai::ToolRegistry MainWindow::*,aiToolRegistry_)
ACCESS(Task,gt::ai::ImportTask MainWindow::*,aiImportTask_)
ACCESS(Status,gt::ai::StatusState MainWindow::*,aiStatus_)
ACCESS(Manager,QNetworkAccessManager* MainWindow::*,aiNetworkManager_)
ACCESS(Key,QLineEdit* MainWindow::*,aiApiKeyEdit_)
ACCESS(Url,QLineEdit* MainWindow::*,aiUrlEdit_)
ACCESS(Input,QPlainTextEdit* MainWindow::*,aiInputEdit_)
ACCESS(Send,QPushButton* MainWindow::*,aiSendBtn_)
ACCESS(Model,gt::model::GuiModel MainWindow::*,guiModel_)
ACCESS(Dirty,bool MainWindow::*,projectDirty_)
ACCESS(Runtime,bool(MainWindow::*)(const QString&,int,const QStringList&),handleAiToolEnvelope)
ACCESS(Retries,int MainWindow::*,aiConsecutiveToolFailureRetries_)
#undef ACCESS
int checks=0,failures=0;
void check(bool condition,const char* message){++checks;if(!condition)throw std::runtime_error(message);}
class PendingReply:public QNetworkReply {
public:explicit PendingReply(QObject* parent):QNetworkReply(parent){open(QIODevice::ReadOnly);}void abort()override{setFinished(true);}qint64 readData(char*,qint64)override{return -1;}
};
class FakeNetwork:public QNetworkAccessManager {
public:int posts=0;QByteArray body;using QNetworkAccessManager::QNetworkAccessManager;
    QNetworkReply* createRequest(Operation,const QNetworkRequest&,QIODevice* outgoing)override{++posts;body=outgoing?outgoing->readAll():QByteArray();return new PendingReply(this);}
};
class DialogWatch:public QObject {
public:QString selected;int pickers=0,warnings=0;
    bool eventFilter(QObject* object,QEvent* event)override{
        if(event->type()!=QEvent::Show)return false;
        if(auto* picker=qobject_cast<QFileDialog*>(object)){
            ++pickers;const auto path=selected;
            QTimer::singleShot(0,picker,[picker,path](){picker->setDirectory(QFileInfo(path).absolutePath());picker->selectFile(path);QMetaObject::invokeMethod(picker,"accept",Qt::QueuedConnection);});
        }
        if(auto* box=qobject_cast<QMessageBox*>(object)){++warnings;QTimer::singleShot(0,box,&QDialog::reject);}
        return false;
    }
};
O call(MainWindow& window,const O& request){const auto result=(window.*member(Registry{})).execute({"project.import_workflow",request});check(result.ok,result.message.toUtf8().constData());return result.data;}
void write(const QString& path,const QByteArray& bytes){QFile file(path);check(file.open(QIODevice::WriteOnly)&&file.write(bytes)==bytes.size(),"fixture write");}
}

int main(int argc,char** argv){
    QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);QApplication app(argc,argv);QTemporaryDir settings,temp;
    QSettings::setDefaultFormat(QSettings::IniFormat);QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,settings.path());
    app.setOrganizationName("CGCS-import-handoff-tests");app.setApplicationName("Run-"+QUuid::createUuid().toString(QUuid::Id128));
    app.setStyle("Fusion");gt::ui::UiScale::instance().initialize();
    QTimer::singleShot(60000,&app,[](){std::cerr<<"FAIL test timeout"<<std::endl;std::exit(9);});
    const QByteArray midas="*VERSION\n9.5.5\n*UNIT\nN,M,KJ,C\n*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT\n1,BEAM,1,1,1,2,0,0\n*ENDDATA\n";
    const auto run=[&](const QString& name,const QString& path,bool folder,bool fast,bool missingKey=false,bool resume=false){
        try{
            MainWindow window;window.findChild<QToolButton*>("topAiActionButton")->click();
            auto* fake=new FakeNetwork(&window);window.*member(Manager{})=fake;
            (window.*member(Key{}))->setText(missingKey?QString():QStringLiteral("offline-test-key"));
            (window.*member(Url{}))->setText("https://example.invalid/v1/responses");
            if(resume){
                (window.*member(Task{})).requestNewProject(path);call(window,{{"action","start"},{"path",path}});
                call(window,{{"action","submit"},{"stage","sources"},{"records",A{O{{"id","1"},{"disposition","use"},{"reason","resume fixture"}}}}});
                call(window,{{"action","finish"},{"stage","sources"},{"expected_count",1},{"note","source inventory complete"}});
            }
            DialogWatch watch;watch.selected=path;app.installEventFilter(&watch);
            (window.*member(Input{}))->setPlainText(QStringLiteral("保留的草稿"));
            const auto action=window.findChild<QAction*>(folder?"aiImportFolder":"aiImportSingleFile");check(action!=nullptr,"source action exists");action->trigger();
            app.removeEventFilter(&watch);
            const auto state=window.*member(Status{});
            std::cout<<name.toStdString()<<" posts="<<fake->posts<<" busy="<<state.busy<<" requestActive="<<state.requestActive<<" title="<<state.title.toStdString()<<std::endl;
            check(watch.pickers==1,"one picker only");check((window.*member(Input{}))->toPlainText()==QStringLiteral("保留的草稿"),"draft preserved");
            if(fast){
                check(fake->posts==0&&!state.busy&&state.title==QStringLiteral("智能导入完成"),"known supported model still completes locally");
                check((window.*member(Model{})).beamElements().size()==1,"local model built");window.*member(Dirty{})=false;
            }else if(missingKey){
                check(fake->posts==0&&!state.busy&&watch.warnings==1,"missing key shows actionable error without stuck busy state");
                check((window.*member(Send{}))->isEnabled(),"send available after configuration error");
            }else{
                check(fake->posts==1,"fallback must issue exactly one AI request");
                check(state.requestActive&&state.busy&&state.title==QStringLiteral("等待模型回复"),"status describes real outstanding request");
                check(fake->body.contains("project.import_workflow")&&fake->body.contains("create_project"),"request carries import tools and new-project contract");
                check(!(window.*member(Send{}))->isEnabled(),"concurrent submission remains blocked during actual request");
                const auto snapshot=call(window,{{"action","status"}});
                check(snapshot.value("inputPath").toString()==QFileInfo(path).canonicalFilePath(),"selected input scope preserved");
                check(snapshot.value("stage")==QString(resume?"units":"sources"),"fallback preserves extraction state");
            }
            std::cout<<"PASS "<<name.toStdString()<<std::endl;
        }catch(const std::exception& error){++failures;std::cerr<<"FAIL "<<name.toStdString()<<": "<<error.what()<<std::endl;}
    };
    const auto ansys=temp.filePath("ansys.txt");
    if(argc>1)check(QFile::copy(QString::fromLocal8Bit(argv[1]),ansys),"actual ANSYS fixture copy");else write(ansys,"/prep7\nk,1,0,0,0\nk,2,1,0,0\nl,1,2\n");
    run("ANSYS single file",ansys,false,false);
    const auto folder=temp.filePath("folder");QDir().mkpath(folder);write(folder+"/nodes.txt","1,0,0,0\n");write(folder+"/elements.txt","1,1,2\n");run("folder fallback",folder,true,false);
    const auto unknown=temp.filePath("unsupported.mgt");auto extra=midas;extra.replace("*ENDDATA","*ELASTICLINK\n1,1,2,1000\n*ENDDATA");write(unknown,extra);run("unsupported MIDAS card",unknown,false,false);
    const auto invalid=temp.filePath("invalid.mgt");auto bad=midas;bad.replace("1,2,0,0","1,99,0,0");write(invalid,bad);run("local validation failure",invalid,false,false);
    const auto supported=temp.filePath("supported.mgt");write(supported,midas);run("supported local MIDAS",supported,false,true);
    const auto resumed=temp.filePath("resumed.txt");write(resumed,"/prep7\nk,1,0,0,0\n");run("resume after sources",resumed,false,false,false,true);
    const auto unconfigured=temp.filePath("missing-key.txt");write(unconfigured,"/prep7\nk,1,0,0,0\n");run("unconfigured fallback",unconfigured,false,false,true);
    for(const auto& queryAction:QStringList{"locate","command_index"})try {
        MainWindow window;window.findChild<QToolButton*>("topAiActionButton")->click();
        auto* fake=new FakeNetwork(&window);window.*member(Manager{})=fake;
        (window.*member(Key{}))->setText("offline-test-key");(window.*member(Url{}))->setText("https://example.invalid/v1/responses");
        (window.*member(Task{})).requestNewProject(ansys);call(window,{{"action","start"},{"path",ansys}});
        const auto envelope=[&](const O& request,int depth) {
            const O value{{"reply",""},{"final",false},{"toolCalls",A{O{{"tool","project.import_workflow"},{"parameters",request}}}}};
            return (window.*member(Runtime{}))(QString::fromUtf8(QJsonDocument(value).toJson(QJsonDocument::Compact)),depth,{"import_workflow","modelling"});
        };
        const bool commandIndex=queryAction=="command_index";
        window.*member(Retries{})=3;
        const O normalized=commandIndex?O{{"action",queryAction},{"file",1},{"offset","0"},{"limit",100},{"command","K"}}
            :O{{"action",queryAction},{"file",1},{"first",0},{"limit",100},{"text","k,"}};
        check(envelope(normalized,0),"normalized query dispatched through agent runtime");
        std::cout<<"QUERY_UI action="<<queryAction.toStdString()<<" posts="<<fake->posts<<" retriesAfterSuccess="<<(window.*member(Retries{}))<<std::endl;
        check(fake->posts==1&&(window.*member(Retries{}))==0,"successful import batch resets consecutive failure count before continuing");
        const O invalid=commandIndex?O{{"action",queryAction},{"file","1"},{"offset",-1},{"command","K"}}
            :O{{"action",queryAction},{"file","1"},{"first",999999},{"text","k,"}};
        for(int attempt=1;attempt<=3;++attempt){
            check(envelope(invalid,attempt),"invalid locator handled");
            check(fake->posts==1+attempt&&(window.*member(Retries{}))==attempt,"consecutive failures receive bounded correction requests");
        }
        check(fake->body.contains("invalid_arguments")&&fake->body.contains(commandIndex?"offset=-1":"first=999999")&&fake->body.contains("expected"),"AI receives rejected field value and allowed range");
        check(envelope(invalid,4),"retry limit handled");
        const auto state=window.*member(Status{});
        check(fake->posts==4&&!state.busy&&state.detail.contains(commandIndex?"offset=-1":"first=999999"),"repeated invalid calls stop with visible precise parameter error");
        std::cout<<"PASS "<<queryAction.toStdString()<<" runtime normalization, recovery counter and visible diagnostic"<<std::endl;
    }catch(const std::exception& error){++failures;std::cerr<<"FAIL "<<queryAction.toStdString()<<" runtime: "<<error.what()<<std::endl;}
    std::cout<<"CHECKS="<<checks<<" FAILURES="<<failures<<std::endl;return failures?1:0;
}
