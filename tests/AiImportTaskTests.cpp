#include "ai/AiImportTask.h"
#include "io/AiImportWorkflow.h"
#include <QCoreApplication>
#include <QJsonArray>
#include <QFile>
#include <QTemporaryDir>
#include <QJsonDocument>
#include <iostream>

int checks=0;
void check(bool ok,const char* msg){++checks;if(!ok){std::cerr<<"FAIL: "<<msg<<'\n';std::exit(1);}}
using Task=gt::ai::ImportTask;
using D=Task::Decision;
QJsonObject snapshot(const QString& stage,int revision=1) {
    return {{"root","D:/input"},{"stage",stage},{"revision",revision},
            {"workflow",QJsonArray{QJsonObject{{"stage",stage},{"records",2}}}},{"questions",QJsonArray{}}};
}
void start(Task& t,const QString& stage="nodes",int revision=1){t.observeWorkflow("start",true,{},snapshot(stage,revision));}

int main(int argc,char**argv) {
    QCoreApplication app(argc,argv);
    {
        QTemporaryDir input; QFile file(input.filePath("large.unknown"));
        check(file.open(QIODevice::WriteOnly), "large units fixture opened");
        file.write("model export\n*UNIT\nkN, mm\ncoordinates: global Cartesian\n");
        for (int i=5; i<=30851; ++i)
            file.write(i==29000 ? QByteArray("UNITS changed for second table: N, m\n") : QByteArray::number(i)+", 1234567.123456, 1234567.123456, 1234567.123456\n");
        file.close();
        gt::io::AiImportWorkflow workflow;
        check(workflow.execute({{"action","start"},{"path",file.fileName()}}).value("ok").toBool(), "start unknown-extension large text");
        workflow.execute({{"action","read"},{"file","1"},{"first",1},{"count",130}});
        workflow.execute({{"action","submit"},{"stage","sources"},{"records",QJsonArray{QJsonObject{{"id","1"},{"disposition","use"},{"reason","model text"}}}}});
        check(workflow.execute({{"action","finish"},{"stage","sources"},{"expected_count",1},{"note","one source"}}).value("ok").toBool(), "finish source classification");
        const auto focused=workflow.snapshot().value("stageContext").toObject();
        const auto text=QString::fromUtf8(QJsonDocument(focused).toJson());
        check(text.contains("kN, mm") && text.contains("N, m"), "units briefing automatically finds header and late unit change across 30851 lines");
        check(focused.value("scan").toObject().value("lines").toInt()==30852, "local search reports scan separately from extraction coverage");
        check(workflow.snapshot().value("progress").toObject().value("readLines").toInt()<150, "search does not pretend all node data was read");
        check(focused.value("recordCount").toInt()==0 && focused.value("required").toObject().contains("mass"), "unit candidates do not create inferred units");
        check(focused.contains("submitTemplate") && focused.contains("finishTemplate"), "units briefing supplies actionable contract");
        check(QJsonDocument(focused).toJson(QJsonDocument::Compact).size()<11000, "focused context fits direct tool response budget");
        Task t; t.observeWorkflow("start",true,{},workflow.snapshot());
        check(t.recoveryRequest().value("action")=="context", "units recovery revisits relevant evidence instead of next node rows");
        check(t.continuation().contains("kN, mm") && t.continuation().contains("density_unit"), "header and field contract survive every continuation");
        int recoveries=0;
        for (int i=0;i<10;++i) {
            if(t.next(i)==D::Recover) {
                ++recoveries;
                if(recoveries==2) break;
            }
        }
        const auto question=t.recoveryRequest();
        check(recoveries==2 && question.value("action")=="ask" && question.value("question").toString().contains(QStringLiteral("质量")), "second units stall produces concrete human confirmation");
        const auto asked=workflow.execute(question);
        check(asked.value("ok").toBool() && asked.value("data").toObject().value("requestUi").toBool(), "fallback question uses valid local evidence");
        workflow.recordUserAnswer(question.value("id").toString(),{},false);
        t.observeWorkflow("ask",false,{},workflow.snapshot());
        check(t.next(10)==D::AwaitingUser, "cancelled fallback pauses without another AI call");
        workflow.recordUserAnswer(question.value("id").toString(),QStringLiteral("第一段 mm、kN、kg，第二段 m、N、kg，均为全局笛卡尔坐标；密度 kg/m3。"),true);
        t.observeWorkflow("ask",true,{},workflow.snapshot()); t.onUserMessage(true);
        check(t.continuation().contains(QStringLiteral("第二段")), "actual human answer is retained in focused continuation");
        for(int i=0;i<6;++i)t.next(i);
        check(t.recoveryRequest().value("action")!="ask", "answered unit question is not replaced by another generic popup");
        check(workflow.snapshot().value("stage")=="units", "reading and confirmation alone do not falsely finish units");
    }
    {
        QTemporaryDir input;
        for(int i=0;i<12;++i) {
            QFile file(input.filePath(QString("%1.txt").arg(i,2,10,QLatin1Char('0'))));
            check(file.open(QIODevice::WriteOnly), "folder fixture open");
            file.write("UNITS: mm,kN,kg global Cartesian\nheader\nheader\nheader\nnot yet read data\n");
        }
        gt::io::AiImportWorkflow workflow;
        workflow.execute({{"action","start"},{"path",input.path()}});
        QJsonArray files;
        for(int i=1;i<=12;++i) files.append(QJsonObject{{"id",QString::number(i)},{"disposition",i==12?"ignore":"use"},{"reason","fixture scope"}});
        workflow.execute({{"action","submit"},{"stage","sources"},{"records",files}});
        workflow.execute({{"action","finish"},{"stage","sources"},{"expected_count",12},{"note","eleven related files"}});
        QSet<QString> seen;
        auto context=workflow.snapshot().value("stageContext").toObject();
        check(context.value("scan").toObject().value("files").toInt()==11, "unit locator respects ignored files");
        for(int page=0;page<10;++page) {
            for(const auto& value:context.value("excerpts").toArray())seen.insert(value.toObject().value("file").toString());
            check(QJsonDocument(context).toJson(QJsonDocument::Compact).size()<11000, "folder unit page bounded");
            const auto next=context.value("nextCall").toObject(); if(next.isEmpty())break;
            context=workflow.execute(next).value("data").toObject();
        }
        check(seen.size()==11 && !seen.contains("12"), "pagination reaches every related file without widening scope");
        const auto before=workflow.snapshot().value("progress").toObject();
        workflow.execute({{"action","context"},{"offset",context.value("offset")}});
        check(before==workflow.snapshot().value("progress").toObject(), "repeated context does not manufacture read progress");
        const QJsonObject units{{"id","u"},{"length","mm"},{"force","kN"},{"mass","kg"},{"coordinates","global_cartesian"},
            {"evidence",QJsonArray{QJsonObject{{"file","1"},{"first",1},{"last",1}}}}};
        check(workflow.execute({{"action","submit"},{"stage","units"},{"records",QJsonArray{units}}}).value("ok").toBool(), "valid evidence-backed units submitted");
        context=workflow.snapshot().value("stageContext").toObject();
        check(context.value("recordCount")==1 && context.value("finishTemplate").toObject().value("expected_count")==1, "briefing reflects submitted groups without stale count");
        Task t; t.observeWorkflow("start",true,{},workflow.snapshot());
        for(int i=0;i<7;++i)t.next(i);
        check(t.recoveryRequest().value("action")!="ask", "valid submitted units are not treated as missing information");
        check(!workflow.execute({{"action","context"},{"offset",-1}}).value("ok").toBool(), "invalid context cursor rejected");
    }
    {
        QTemporaryDir input; QFile file(input.filePath("long-line.data"));
        check(file.open(QIODevice::WriteOnly), "long unit line fixture open");
        file.write((QString(12000,QChar(0x4e2d))+" UNIT: kN, mm "+QString(12000,QChar(0x4e2d))).toUtf8()); file.close();
        gt::io::AiImportWorkflow workflow;
        workflow.execute({{"action","start"},{"path",file.fileName()}});
        workflow.execute({{"action","submit"},{"stage","sources"},{"records",QJsonArray{QJsonObject{{"id","1"},{"disposition","use"},{"reason","model text"}}}}});
        workflow.execute({{"action","finish"},{"stage","sources"},{"expected_count",1},{"note","one source"}});
        const auto context=workflow.snapshot().value("stageContext").toObject();
        check(QJsonDocument(context).toJson().contains("kN, mm"), "long line excerpt is centered on unit marker");
        check(context.value("sourceEvidence").toArray().isEmpty() && workflow.snapshot().value("progress").toObject().value("readLines")==0,
              "partial long-line retrieval cannot become complete provenance");
        check(workflow.snapshot().value("progress").toObject().value("readCharacters").toInt()>0, "partial unit excerpt tracks actual characters");
    }
    {
        Task t;
        t.requestNewProject("D:/input/model.mgt");
        check(t.acceptsInput("D:/input/model.mgt") && !t.acceptsInput("D:/input")
              && !t.acceptsInput("D:/input/other.mgt"), "selected single file cannot be widened to folder or sibling");
        auto state = snapshot("ready", 20);
        state.insert("inputPath", "D:/input/model.mgt");
        state.insert("inputKind", "file");
        t.observeWorkflow("start", true, {}, state);
        check(t.expectsNewProject() && !t.acceptsInput("D:/input"), "start preserves exact file and new-project intent");
        check(t.continuation().contains("create_project") && t.summary().contains(QStringLiteral("尚未新建工程")), "continuation asks to create project without output picker");
        check(t.next(0) == D::Continue, "ready still needs actual project creation");
        t.observeProjectCreation(false, 20, true);
        check(t.next(1) == D::AwaitingUser && !t.projectCreatedAt(20), "cancelled project switch pauses without false completion");
        t.onUserMessage(true);
        t.observeProjectCreation(true, 19);
        check(t.next(0) == D::Continue, "creation of stale revision is not completion");
        t.observeProjectCreation(true, 20);
        check(t.next(1) == D::Complete && t.completionMessage().contains(QStringLiteral("已新建工程（未保存）")), "successful current revision completes without exporting or choosing a path");
        check(t.projectCreatedAt(20), "creation fact retained to avoid duplicate replacement");
    }
    {
        Task t; t.requestNewProject("D:/input"); start(t, "ready", 20);
        t.observeProjectCreation(true, 20);
        t.observeWorkflow("rewind", true, {}, snapshot("nodes", 21));
        check(!t.projectCreatedAt(20) && t.next(0) == D::Continue, "rewind invalidates prior project creation");
    }
    {
        Task t;check(t.next(0)==D::Unrelated,"ordinary chat is unaffected");
        t.request("D:/input","D:/out.cgcs",true);
        check(t.next(0)==D::Continue,"button request continues even if AI never calls start");
        check(t.continuation().contains("D:/out.cgcs"),"explicit output survives empty reply");
        start(t);check(t.next(1)==D::Continue,"nodes stage is not task completion");
        check(t.summary().contains(QStringLiteral("节点")),"pause states name actual stage");
        check(t.next(2)==D::Continue,"one unproductive round can recover");
        check(t.next(3)==D::Recover,"first stall requests automatic read-only recovery");
        bool stopped=false;int recoveries=1;
        for(int i=4;i<15;++i){auto decision=t.next(i);if(decision==D::Recover)++recoveries;if(decision==D::Stalled){stopped=true;break;}}
        check(stopped && recoveries==2,"recovery is bounded to two attempts without real extraction progress");
        check(t.next(15)==D::Stalled,"stalled task does not restart itself");
        t.onUserMessage(true);check(t.next(0)==D::Continue,"explicit resume resets stall counter");
        t.onUserMessage(false);check(t.next(1)==D::Unrelated,"new unrelated chat does not revive old import");
    }
    {
        Task t;t.request("D:/input","D:/out.cgcs",true);start(t,"ready",10);
        check(t.next(0)==D::Continue,"review ready still requires export");
        t.observeWorkflow("export",false,{{"path","D:/out.cgcs"}},snapshot("ready",10));
        check(t.next(1)==D::Continue,"failed export is not completion");
        t.observeWorkflow("export",true,{{"path","D:/out.cgcs"},{"revision",10}},snapshot("ready",10));
        check(t.next(2)==D::Continue,"button import requires model load after export");
        t.observeLoad(false,"D:/out.cgcs");check(t.next(3)==D::Continue,"failed load is not completion");
        t.observeLoad(true,"D:/wrong.cgcs");check(t.next(4)==D::Recover,"loading unrelated file cannot complete task");
        t.onUserMessage(true);t.observeLoad(true,"d:/out.cgcs");
        check(t.next(0)==D::Complete,"successful export plus matching successful load completes");
        check(t.next(1)==D::Unrelated,"completion emits once");
    }
    {
        Task t;start(t,"ready",4);
        t.observeWorkflow("export",true,{{"path","D:/out.cgcs"},{"revision",4}},snapshot("ready",4));
        check(t.next(0)==D::Complete,"conversion-only workflow does not force model replacement");
    }
    {
        Task t;t.request("D:/input","D:/out.cgcs",true);start(t,"ready",10);
        t.observeWorkflow("export",true,{{"path","D:/out.cgcs"},{"revision",10}},snapshot("ready",10));
        t.observeLoad(true,"D:/out.cgcs");
        t.observeWorkflow("rewind",true,{},snapshot("materials",11));
        check(t.next(0)==D::Continue,"rewind invalidates stale export and load");
        check(t.summary().contains(QStringLiteral("尚未成功导出")),"stale output not shown as current");
    }
    {
        Task t;start(t);auto state=snapshot("units",2);
        state.insert("questions",QJsonArray{QJsonObject{{"id","unit"},{"status","cancelled"}}});
        t.observeWorkflow("ask",false,{},state);
        check(t.next(0)==D::AwaitingUser,"cancelled question stays paused, no auto retry");
        t.onUserMessage(true);
        check(t.next(0)==D::AwaitingUser,"resume prose alone does not invent a confirmed answer");
        state.insert("questions",QJsonArray{QJsonObject{{"id","unit"},{"status","confirmed"}}});
        t.observeWorkflow("ask",true,{},state);
        check(t.next(1)==D::Continue,"actual confirmation resumes task");
    }
    {
        Task t;start(t);
        for(int i=0;i<8;++i){
            t.observeWorkflow("submit",true,{},snapshot("nodes",i+2));
            check(t.next(i)==D::Continue,"real data progress permits many rounds despite final flags");
        }
        check(t.next(100)==D::Limit,"round limit is pause not completion");
    }
    {
        Task t;start(t);
        for(int i=0;i<5;++i){
            t.observeWorkflow("inspect",true,{{"records",QJsonArray{i}}},snapshot("nodes"));
            check(t.next(i)==D::Continue,"distinct inspected pages count as useful progress");
        }
        t.observeWorkflow("inspect",true,{{"records",QJsonArray{4}}},snapshot("nodes"));
        check(t.next(5)==D::Continue,"duplicate inspection gets one recovery round");
        t.observeWorkflow("status",true,{},snapshot("nodes"));
        check(t.next(6)==D::Recover,"status polling first triggers bounded recovery");
    }
    {
        Task t;t.request("D:/input","D:/out.cgcs",false);start(t,"ready",2);
        t.observeWorkflow("export",true,{{"path","D:/wrong.cgcs"},{"revision",2}},snapshot("ready",2));
        check(t.next(0)==D::Continue,"explicit output destination must be satisfied");
    }
    {
        Task t;start(t,"sources",8);
        for(int i=0;i<7;++i) {
            t.observeWorkflow("status",true,{{"files",QJsonArray{QJsonObject{{"id",QString::number(i)}}}},{"filesOffset",i}},snapshot("sources",8));
            check(t.next(i)==D::Continue,"distinct manifest pages are real inspection progress");
        }
    }
    {
        Task t;start(t,"sources",8);
        for(int i=0;i<7;++i) {
            t.observeCacheRead(true,{{"tool","project.import_workflow"},{"importRevision",8},
                {"cacheId","same-cache"},{"path","files"},{"offset",i*20},{"items",QJsonArray{i}}});
            check(t.next(i)==D::Continue,"distinct cache pages are real import inspection progress");
        }
        t.observeCacheRead(true,{{"tool","query.model_items"},{"importRevision",8},{"value",42}});
        check(t.next(8)==D::Continue,"unrelated cache read gets no extra progress");
        t.observeCacheRead(true,{{"tool","project.import_workflow"},{"importRevision",7},{"value",43}});
        check(t.next(9)==D::Recover,"stale import cache cannot suppress recovery indefinitely");
    }
    {
        Task t;start(t,"nodes",8);
        auto state=snapshot("nodes",8);
        state.insert("nextRead",QJsonObject{{"action","read"},{"file","1"},{"first",4},{"offset",7000},{"count",20}});
        state.insert("progress",QJsonObject{{"files",1},{"bytes",1000000},{"lines",10},{"readLines",3},{"readCharacters",12345}});
        for(int i=0;i<5;++i) {
            state.insert("files",QJsonArray{QJsonObject{{"id","1"},{"readLines",3},{"readCharacters",i*1000}}});
            t.observeWorkflow("read",true,{},state);
            check(t.next(i)==D::Continue,"new fragments of one long line count as progress");
        }
        check(t.recoveryRequest().value("offset")==7000,"recovery uses exact unread fragment cursor");
        check(t.summary().contains("3/10") && t.summary().contains("12345"),"status distinguishes read coverage from completed stages");
    }
    // Read the real workflow's status shape instead of assuming how stages or
    // pending confirmations are represented.
    {
        QTemporaryDir input;QFile file(input.filePath("nodes.txt"));
        check(file.open(QIODevice::WriteOnly),"fixture file opened");file.write("id x y z\n1 0 0 0\n");file.close();
        gt::io::AiImportWorkflow workflow;
        const auto response=workflow.execute({{"action","start"},{"path",input.path()}});
        const auto state=workflow.execute({{"action","status"}}).value("data").toObject();
        Task t;t.observeWorkflow("start",response.value("ok").toBool(),response.value("data").toObject(),state);
        check(t.next(0)==D::Continue && t.summary().contains(QStringLiteral("资料清单")),"real workflow incomplete is recognized");
        const auto asked=workflow.execute({{"action","ask"},{"id","units"},{"question","What unit?"},{"reason","No units in source"}});
        check(asked.value("ok").toBool(),"real pending question created");
        t.observeWorkflow("ask",true,asked.value("data").toObject(),workflow.execute({{"action","status"}}).value("data").toObject());
        check(t.next(1)==D::AwaitingUser,"real pending confirmation blocks completion");
    }
    std::cout<<"PASS "<<checks<<" import completion checks\n";
}
