#include "io/AiImportWorkflow.h"
#include "ai/AiImportTask.h"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QDir>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <iostream>
#include <functional>
#include <stdexcept>

using O=QJsonObject;
using A=QJsonArray;
using Workflow=gt::io::AiImportWorkflow;
int failures=0,checks=0;
void check(bool value,const char* name){++checks;if(!value)throw std::runtime_error(name);}
O call(Workflow& w,O request){auto r=w.execute(request);if(!r.value("ok").toBool())throw std::runtime_error(QJsonDocument(r).toJson().toStdString());return r.value("data").toObject();}
void write(const QString& path,const QByteArray& text){QFile f(path);check(f.open(QIODevice::WriteOnly)&&f.write(text)==text.size(),"fixture write");}
O column(int n,const char* type){return {{"column",n},{"type",type}};}
O mapping(){return {{"id",column(0,"string")},{"context",O{{"constant","u"}}},{"xyz",A{column(1,"number"),column(2,"number"),column(3,"number")}}};}
void finish(Workflow& w,const char* stage,int count){call(w,{{"action","finish"},{"stage",stage},{"expected_count",count},{"note","Fixture counts and semantics checked"}});}
void setup(Workflow& w,const QString& path){
    call(w,{{"action","start"},{"path",path}});
    call(w,{{"action","submit"},{"stage","sources"},{"records",A{O{{"id","1"},{"disposition","use"},{"reason","model source"}}}}});
    finish(w,"sources",1);
    call(w,{{"action","read"},{"file","1"},{"first",1},{"count",2}});
    const O unit{{"id","u"},{"length","m"},{"force","N"},{"mass","kg"},{"coordinates","global_cartesian"},
                 {"evidence",A{O{{"file","1"},{"first",1},{"last",1}}}}};
    call(w,{{"action","submit"},{"stage","units"},{"records",A{unit}}});
    finish(w,"units",1);
}
void run(const char* name,const std::function<void()>& test){try{test();std::cout<<"PASS "<<name<<std::endl;}catch(const std::exception& e){++failures;std::cout<<"FAIL "<<name<<": "<<e.what()<<std::endl;}}

int main(int argc,char**argv){
    QCoreApplication app(argc,argv);QTemporaryDir temp;
    constexpr int rows=30851;
    QByteArray text="units m N kg global Cartesian\n*NODE\n";
    for(int i=1;i<=rows;++i)text+=QByteArray::number(i)+", 1234567.123456, 2345678.234567, 3456789.345678\n";
    text+="*END\n";const auto path=temp.filePath("model.unknown");write(path,text);
    run("local outline and preview are bounded, cached, and do not certify source coverage",[&]{
        Workflow w;setup(w,path);auto before=w.snapshot().value("progress");
        const auto index=call(w,{{"action","outline"},{"file","1"}});
        bool found=false;for(const auto& b:index.value("blocks").toArray()){
            const auto block=b.toObject();if(block.value("first").toInt()==3){found=block.value("last").toInt()==rows+2;}
        }
        check(found,"outline locates the full node block without dumping rows");
        check(QJsonDocument(index).toJson(QJsonDocument::Compact).size()<8000,"bounded outline payload");
        auto cached=call(w,{{"action","outline"},{"file","1"}});check(cached.value("indexBuilds").toInt()==1,"reuse local index");
        const auto preview=call(w,{{"action","preview_table"},{"file","1"},{"first",3},{"last",rows+2},{"delimiter",","}});
        check(preview.value("rows").toInt()==rows&&preview.value("errors").toInt()==0,"complete local row count");
        check(preview.value("samples").toArray().size()==3,"first middle last samples only");
        check(QJsonDocument(preview).toJson(QJsonDocument::Compact).size()<8000,"bounded preview payload");
        check(w.snapshot().value("progress").toObject().value("readLines")==before.toObject().value("readLines"),"index and preview are not full semantic coverage");
        std::cout<<"SOURCE_BYTES="<<text.size()<<" OUTLINE_BYTES="<<QJsonDocument(index).toJson(QJsonDocument::Compact).size()<<" PREVIEW_BYTES="<<QJsonDocument(preview).toJson(QJsonDocument::Compact).size()<<std::endl;
    });
    run("large local mapping is atomic and returns counts only",[&]{
        Workflow w;setup(w,path);QElapsedTimer timer;timer.start();
        const auto mapped=call(w,{{"action","map_table"},{"stage","nodes"},{"file","1"},{"first",3},{"last",rows+2},{"delimiter",","},{"fields",mapping()}});
        check(mapped.value("added").toInt()==rows,"all rows extracted in one call");
        check(QJsonDocument(mapped).toJson(QJsonDocument::Compact).size()<2048,"no full records in response");
        auto last=call(w,{{"action","inspect"},{"stage","nodes"},{"offset",rows-1},{"limit",1}}).value("records").toArray().first().toObject();
        check(last.value("id").toString()==QString::number(rows)&&last.value("xyz").toArray()[0].toDouble()==1234567.123456,"last row and double precision preserved");
        auto audit=call(w,{{"action","audit"},{"file","1"}});
        check(audit.value("remainingLines").toInt()==1,"audit only reports unread footer, consumes blank lines locally");
        check(audit.value("ranges").toArray().first().toObject().value("first").toInt()==rows+3,"exact remaining range");
        std::cout<<"MAPPED_ROWS="<<rows<<" MAP_MS="<<timer.elapsed()<<" MAP_RESPONSE_BYTES="<<QJsonDocument(mapped).toJson(QJsonDocument::Compact).size()<<std::endl;
    });
    run("multi-file literal locator paginates and retains scope",[&]{
        QTemporaryDir folder;write(folder.filePath("a.any"),"*NODE\n1,2,3,4\n*END\n");write(folder.filePath("b.any"),"TABLE: JOINTS\n*NODE\n");
        Workflow w;call(w,{{"action","start"},{"path",folder.path()}});
        auto page=call(w,{{"action","locate"},{"texts",A{"*NODE","TABLE:"}},{"mode","prefix"},{"limit",1}});
        int count=page.value("matches").toArray().size();int pages=0;
        while(!page.value("nextCall").toObject().isEmpty()&&++pages<10){page=call(w,page.value("nextCall").toObject());count+=page.value("matches").toArray().size();}
        check(count==3&&pages<10,"all hits exactly once across files");check(w.snapshot().value("progress").toObject().value("readLines").toInt()==0,"locator does not fake coverage");
        Workflow single;call(single,{{"action","start"},{"path",folder.filePath("a.any")}});
        check(call(single,{{"action","locate"},{"texts",A{"TABLE:"}}}).value("matches").toArray().isEmpty(),"single file excludes sibling");
    });
    run("late malformed row does not partially commit",[&]{
        const auto bad=temp.filePath("bad.txt");QByteArray damaged=text;damaged.replace(QByteArray::number(rows)+", 1234567.123456",QByteArray::number(rows)+", INVALID");write(bad,damaged);
        Workflow w;setup(w,bad);const auto before=w.snapshot();
        auto r=w.execute({{"action","map_table"},{"stage","nodes"},{"file","1"},{"first",3},{"last",rows+2},{"delimiter",","},{"fields",mapping()}});
        check(!r.value("ok").toBool()&&r.value("message").toString().contains(QString::number(rows+2)),"exact late error line");
        check(w.snapshot()==before,"records, revision, and coverage rollback");
    });
    run("locator accepts unambiguous IDs and bounds oversized pages",[&]{
        const auto file=temp.filePath("locator.txt");QByteArray content;
        for(int i=1;i<=85;++i)content+="K,"+QByteArray::number(i)+",0,0,0\n";
        write(file,content);Workflow w;call(w,{{"action","start"},{"path",file}});const auto before=w.snapshot();
        auto page=call(w,{{"action","locate"},{"file",1},{"text","K,"},{"mode","prefix"},{"first",0},{"limit",100}});
        check(page.value("matches").toArray().size()==30,"oversized page is capped without aborting lookup");
        check(page.value("nextCall").toObject().value("file")=="1"&&page.value("nextCall").toObject().value("limit")==30,"continuation uses canonical bounded arguments");
        check(!page.value("adjustments").toArray().isEmpty(),"normalization is visible");
        QSet<int> seen;int calls=0;
        for(;;){for(const auto& hit:page.value("matches").toArray())check(!seen.contains(hit.toObject().value("line").toInt())&&(seen.insert(hit.toObject().value("line").toInt()),true),"no duplicate match on later pages");
            const auto next=page.value("nextCall").toObject();if(next.isEmpty())break;check(++calls<10,"pagination terminates");page=call(w,next);}
        check(seen.size()==85&&w.snapshot()==before,"complete lookup preserves records and read coverage");
        auto strings=call(w,{{"action","locate"},{"file","1"},{"text","K,"},{"first","81"},{"limit","2"}});
        check(strings.value("matches").toArray()[0].toObject().value("line")==81&&strings.value("matches").toArray().size()==2,"numeric strings do not silently use defaults");
        auto byPath=call(w,{{"action","locate"},{"file","locator.txt"},{"text","K,"},{"limit",1}});
        check(byPath.value("matches").toArray()[0].toObject().value("file")=="1","exact manifest path resolves locally");
    });
    run("locator rejects ambiguous or invalid cursors with actionable diagnostics",[&]{
        QTemporaryDir folder;QDir().mkpath(folder.filePath("sub"));
        write(folder.filePath("a.txt"),"NODE\n");write(folder.filePath("sub/a.txt"),"OTHER\n");
        Workflow w;call(w,{{"action","start"},{"path",folder.path()}});const auto before=w.snapshot();
        check(call(w,{{"action","locate"},{"fileOffset",0},{"text","NODE"}}).value("matches").toArray().size()==1,"zero start cursor refers to first file");
        for(const auto& item:QList<QPair<QString,QJsonValue>>{{"file",99},{"file","../outside.txt"},{"first",1.5},{"first",999},{"limit",false},{"limit",-1},{"fileOffset",9}}){
            auto request=O{{"action","locate"},{"text","NODE"}};request.insert(item.first,item.second);
            const auto reply=w.execute(request);const auto data=reply.value("data").toObject();
            check(!reply.value("ok").toBool()&&data.value("parameter")==item.first&&data.value("errorCode")=="invalid_arguments","specific field diagnostics");
            check(reply.value("message").toString().contains(item.first)&&data.contains("received")&&data.contains("expected"),"rejected value and valid range provided");
            check(w.snapshot()==before,"invalid lookup cannot mutate records or coverage");
        }
        Workflow single;call(single,{{"action","start"},{"path",folder.filePath("a.txt")}});
        check(!single.execute({{"action","locate"},{"file","sub/a.txt"},{"text","OTHER"}}).value("ok").toBool(),"path alias cannot broaden single-file scope");
    });
    run("named fields, dry run, and fixed-width extraction",[&]{
        const auto named=temp.filePath("named.s2k");
        write(named,"units m N kg global Cartesian\nTABLE: JOINTS\nJoint=1 X=1.25 Y=2 Z=3 Name=\"A B\"\nZ=6 Name=\"C\" Y=5 X=4.25 Joint=2\n");
        Workflow w;setup(w,named);
        auto fields=mapping();fields.insert("id",O{{"key","Joint"},{"type","string"}});
        fields.insert("xyz",A{O{{"key","X"},{"type","number"}},O{{"key","Y"},{"type","number"}},O{{"key","Z"},{"type","number"}}});
        fields.insert("name",O{{"key","Name"},{"type","string"}});
        auto preview=call(w,{{"action","preview_table"},{"file","1"},{"first",3},{"last",4},{"delimiter","key_value"}});
        check(preview.value("errors").toInt()==0&&preview.value("rows").toInt()==2,"named preview tolerates field reorder");
        O request{{"action","map_table"},{"stage","nodes"},{"file","1"},{"first",3},{"last",4},{"delimiter","key_value"},{"fields",fields},{"dry_run",true}};
        const auto before=w.snapshot();auto dry=call(w,request);
        check(dry.value("validatedRows").toInt()==2&&w.snapshot()==before,"dry run preserves revision, records, and coverage");
        request.insert("dry_run","true");
        check(!w.execute(request).value("ok").toBool()&&w.snapshot()==before,"malformed dry_run must never perform a write");
        request.remove("dry_run");call(w,request);
        auto records=call(w,{{"action","inspect"},{"stage","nodes"}}).value("records").toArray();
        check(records[0].toObject().value("name")=="A B"&&records[1].toObject().value("xyz").toArray()[0].toDouble()==4.25,"map by keys, never by their position");
        const auto fixed=temp.filePath("fixed.ansys");
        write(fixed,"units m N kg global Cartesian\nnode table\n  1   1.25    2.5 3.0D+0\n  2   4.25    5.5 6.0D+0\n");
        Workflow f;setup(f,fixed);
        const auto mapped=call(f,{{"action","map_table"},{"stage","nodes"},{"file","1"},{"first",3},{"last",4},
            {"delimiter","fixed_width"},{"widths",A{3,7,7,7}},{"fields",mapping()}});
        check(mapped.value("added").toInt()==2,"fixed widths and Fortran D exponent");
        auto data=call(f,{{"action","inspect"},{"stage","nodes"}}).value("records").toArray();
        check(data[1].toObject().value("xyz").toArray()[2].toDouble()==6,"fixed-width exact coordinate");
    });
    run("bad schemas and duplicate IDs never partially commit",[&]{
        const auto bad=temp.filePath("duplicate.txt");write(bad,"units m N kg global Cartesian\n*NODE\n1,1,2,3\n1,4,5,6\n");
        Workflow w;setup(w,bad);const auto before=w.snapshot();
        auto duplicate=w.execute({{"action","map_table"},{"stage","nodes"},{"file","1"},{"first",3},{"last",4},{"delimiter",","},{"fields",mapping()}});
        check(!duplicate.value("ok").toBool()&&duplicate.value("message").toString().contains(QStringLiteral("重复 ID")),"duplicate IDs rejected");
        check(w.snapshot()==before,"duplicate batch rolls back");
        const auto kv=temp.filePath("bad-kv.txt");write(kv,"units m N kg global Cartesian\n*NODE\nN=1 X=2 Y=3 Z=4\nN=2 X=3 X=4 Y=5 Z=6\nN=3 Q=4 Y=5 Z=6\n");
        Workflow named;setup(named,kv);
        auto profile=call(named,{{"action","preview_table"},{"file","1"},{"first",3},{"last",5},{"delimiter","key_value"}});
        check(profile.value("errors").toInt()==2,"duplicate keys and changed field names are reported");
    });
    run("index windows do not omit tail blocks",[&]{
        QByteArray content;for(int i=1;i<=5000;++i)content+="*BLOCK "+QByteArray::number(i)+"\n";
        const auto file=temp.filePath("many-blocks.txt");write(file,content);Workflow w;call(w,{{"action","start"},{"path",file}});
        auto end=call(w,{{"action","outline"},{"file","1"},{"offset",4095},{"limit",30}});
        check(end.value("indexTruncated").toBool()&&end.value("nextCall").toObject().value("first").toInt()==4097,"bounded index exposes continuation");
        auto next=call(w,end.value("nextCall").toObject());
        check(next.value("blocks").toArray().first().toObject().value("first").toInt()==4097,"next window starts at exact next header");
    });
    run("malformed long values do not enter the model response in full",[&]{
        const auto file=temp.filePath("long-value.txt");write(file,"units m N kg global Cartesian\n*NODE\n1,"+QByteArray(30000,'x')+",2,3\n");
        Workflow w;setup(w,file);const auto before=w.snapshot();
        auto error=w.execute({{"action","map_table"},{"stage","nodes"},{"file","1"},{"first",3},{"last",3},{"delimiter",","},{"fields",mapping()}});
        check(!error.value("ok").toBool()&&QJsonDocument(error).toJson(QJsonDocument::Compact).size()<2000,"bad values return bounded diagnostic excerpt");
        check(w.snapshot()==before,"long-value failure rolls back partial read ranges");
    });
    run("agent recovery prefers local navigation and genuine user confirmation",[&]{
        Workflow w;setup(w,path);gt::ai::ImportTask task;task.requestNewProject(path);
        auto state=w.snapshot();task.observeWorkflow("start",true,{},state);
        check(task.recoveryRequest().value("action")=="outline","node stage recovery does not read thousands of node lines");
        check(task.continuation().contains("preview_table")&&task.continuation().contains("250000"),"agent sees local tools and limit");
        gt::ai::ImportTask navigation;navigation.requestNewProject(path);navigation.observeWorkflow("start",true,{},state);
        gt::ai::ImportTask::Decision decision{};
        for(int i=1;i<=3;++i){
            navigation.observeWorkflow("outline",true,{{"blocks",A{O{{"first",3},{"last",rows+2}}}},{"indexBuilds",i}},state);
            decision=navigation.next(i);
        }
        check(decision==gt::ai::ImportTask::Decision::Recover,"rebuilding the same index must not manufacture progress");
        auto question=call(w,{{"action","ask"},{"id","mapping"},{"question","Which X column?"},{"reason","Two possible columns"}});
        const auto before=w.snapshot();
        const auto blocked=w.execute({{"action","map_table"},{"stage","nodes"},{"file","1"},{"first",3},{"last",4},{"delimiter",","},{"fields",mapping()}});
        check(!blocked.value("ok").toBool()&&w.snapshot()==before,"pending human question still blocks local mutations");
        state.insert("stage","review");state.insert("nextAction",O{{"action","audit"}});
        state.insert("requiredFields",A{"id","severity","message","evidence"});
        task.observeWorkflow("finish",true,{},state);check(task.recoveryRequest().value("action")=="audit","review recovery targets holes");
        check(task.continuation().contains("requiredRecordFields")&&task.continuation().contains("severity"),"review retains its exact record contract instead of forgetting required id");
    });
    std::cout<<"CHECKS="<<checks<<" FAILURES="<<failures<<std::endl;return failures?1:0;
}
