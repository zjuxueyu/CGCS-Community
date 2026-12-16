#include "io/AiImportCommandTools.h"
#include "io/AiImportWorkflow.h"
#include <QCoreApplication>
#include <QFile>
#include <QDir>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <QElapsedTimer>
#include <cmath>
#include <iostream>
#include <stdexcept>
using O=QJsonObject;using A=QJsonArray;using W=gt::io::AiImportWorkflow;
int checks=0;
void check(bool value,const char* text){++checks;if(!value)throw std::runtime_error(text);}
O call(W& w,const O& request){auto r=w.execute(request);if(!r.value("ok").toBool())throw std::runtime_error(QJsonDocument(r).toJson().toStdString());return r.value("data").toObject();}
void write(const QString& path,const QByteArray& bytes){QFile f(path);check(f.open(QIODevice::WriteOnly)&&f.write(bytes)==bytes.size(),"fixture write");}
O col(int index,const char* type="string"){return {{"column",index},{"type",type}};}
O constant(const QJsonValue& value){return {{"constant",value}};}
O expr(int index){return {{"expression",col(index)}};}
void start(W& w,const QString& path,bool properties=false){
    call(w,{{"action","start"},{"path",path},{"properties_only",properties}});
    call(w,{{"action","submit"},{"stage","sources"},{"records",A{O{{"id","1"},{"disposition","use"},{"reason","test source"}}}}});
    call(w,{{"action","finish"},{"stage","sources"},{"expected_count",1},{"note","one source"}});
    call(w,{{"action","ask"},{"id","test_units"},{"question","Use synthetic test units m N kg?"},{"reason","Unit conversion test fixture, not inferred source units"}});
    check(w.recordUserAnswer("test_units","m N kg",true).value("ok").toBool(),"test confirmation");
    O unit{{"id","u"},{"length","m"},{"force","N"},{"mass","kg"},{"coordinates","global_cartesian"},{"evidence",A{O{{"confirmation","test_units"}}}}};
    call(w,{{"action","submit"},{"stage","units"},{"records",A{unit}}});
    call(w,{{"action","finish"},{"stage","units"},{"expected_count",1},{"note","explicit test units"}});
}
void commandPagination(const QTemporaryDir& temp){
    const auto path=temp.filePath("command-pages.txt");QByteArray source;
    for(int i=0;i<120;i+=2)source+="POINT,"+QByteArray::number(i)+",0,0,0 $ BAR,1,2 $ POINT,"+QByteArray::number(i+1)+",0,0,0\n";
    write(path,source);W w;call(w,{{"action","start"},{"path",path}});const auto before=w.snapshot();
    auto page=call(w,{{"action","command_index"},{"file","1"},{"command","POINT"},{"offset",0},{"limit",100}});
    check(page.value("limit")==50&&!page.value("adjustments").toArray().isEmpty(),"oversized command page is bounded without failing");
    QSet<int> seen;int pages=0;
    for(;;){
        check(++pages<30&&QJsonDocument(page).toJson(QJsonDocument::Compact).size()<=7600,"command pages terminate and remain compact");
        for(const auto& item:page.value("entries").toArray()){
            const auto entry=item.toObject();const int index=entry.value("index").toInt();
            check(entry.value("command")=="POINT"&&!seen.contains(index),"filtered entries occur once, including same-line commands");seen.insert(index);
        }
        const auto next=page.value("nextCall").toObject();
        check(page.value("hasMore").toBool()==!next.isEmpty(),"explicit end-of-index indicator");
        if(next.isEmpty()){check(page.value("nextOffset")==-1,"legacy end sentinel retained");break;}
        check(next.value("action")=="command_index"&&next.value("file")=="1"&&next.value("command")=="POINT"
            &&next.value("limit")==50&&next.value("offset")==page.value("nextOffset"),"next call retains exact filter and canonical pagination");
        page=call(w,next);
    }
    check(seen.size()==120&&w.snapshot()==before,"all command matches found without changing records or read coverage");
    const auto numeric=call(w,{{"action","command_index"},{"file",1},{"command","POINT"},{"offset","51"},{"limit","2"}});
    check(numeric.value("entries").toArray().size()==2&&numeric.value("entries").toArray()[0].toObject().value("index")==51,"numeric IDs and string cursors keep exact position");
    const auto end=call(w,{{"action","command_index"},{"file","1"},{"command","POINT"},{"offset",120}});
    check(end.value("entries").toArray().isEmpty()&&!end.value("hasMore").toBool()&&end.value("nextCall").toObject().isEmpty(),"valid end offset does not restart lookup");
    const auto absent=call(w,{{"action","command_index"},{"file","1"},{"command","UNKNOWN"}});
    check(absent.value("matches")==0&&!absent.value("hasMore").toBool()&&absent.value("nextCall").toObject().isEmpty(),"empty command filter result is terminal");
    for(const auto& item:QList<QPair<QString,QJsonValue>>{{"offset",-1},{"offset",1.5},{"offset","bad"},{"offset",121},{"limit",0},{"limit",false},{"limit",1.5},{"limit",-5},{"file",0},{"file",2}}){
        O request{{"action","command_index"},{"file","1"},{"command","POINT"}};request.insert(item.first,item.second);
        const auto result=w.execute(request);const auto data=result.value("data").toObject();
        check(!result.value("ok").toBool()&&data.value("errorCode")=="invalid_arguments"&&data.value("parameter")==item.first
            &&data.value("received")==item.second&&!data.value("expected").toString().isEmpty(),"invalid command arguments identify exact field and correction contract");
        check(result.value("message").toString().contains("command_index 参数 "+item.first+"=")&&w.snapshot()==before,"visible field diagnostic and failed query does not alter state");
    }
}
int main(int argc,char** argv){QCoreApplication app(argc,argv);QTemporaryDir temp;
try {
    commandPagination(temp);
    QString error;auto commands=gt::io::parseImportCommands({"VREAD,a(1,2),'C:/x,y!z',txt ! real comment","P,1,2 $ Q,3","x=2**3"},3,&error);
    check(error.isEmpty()&&commands.size()==4,"lex quotes parentheses comments and statement separator");
    check(commands[0].cells[1]=="a(1,2)"&&commands[0].cells[2]=="'C:/x,y!z'","nested arguments preserved");
    gt::io::ImportScalars vars;gt::io::observeImportAssignment(commands.last(),&vars);
    check(gt::io::evaluateImportScalar("X*(2+1)",vars).value==24,"local expression and case independent variable");
    check(!gt::io::evaluateImportScalar("1/0",vars).error.isEmpty(),"zero division rejected");
    check(!gt::io::evaluateImportScalar("system('bad')",vars).error.isEmpty(),"code never executed");
    check(!gt::io::evaluateImportScalar(QString("2**").repeated(70)+"2",vars).error.isEmpty(),"expression recursion bounded");
    for(const auto& command:gt::io::parseImportCommands({"*set,x,4","x=unsupported(2)"},2,&error))gt::io::observeImportAssignment(command,&vars);
    check(!gt::io::evaluateImportScalar("x",vars).error.isEmpty(),"failed reassignment cannot reuse earlier scalar");
    const auto path=temp.filePath("generic.txt");
    write(path,"span=2\nheight=span*3\nPOINT,11,0,0,0\nPOINT,12,span,height,0\nBAR,11,12\nSOLVE\nUPCOORD,1,ON\n");
    W w;start(w,path);
    const auto coverageBefore=w.snapshot().value("progress");
    const auto indexed=call(w,{{"action","command_index"},{"file","1"},{"command","POINT"},{"limit",1}});
    check(indexed.value("matches")==2&&indexed.value("nextOffset")==1&&indexed.value("firstSolveLine")==6,"filtered command index and modelling boundary");
    check(w.snapshot().value("progress")==coverageBefore,"index adds no coverage");
    const auto values=call(w,{{"action","evaluate"},{"file","1"},{"before",3},{"expressions",A{"height"}}});
    check(values.value("values").toArray()[0].toObject().value("value")==6,"expression tool value");
    check(values.value("values").toArray()[0].toObject().value("evidence").toArray().size()==2,"transitive variable evidence");
    O nodeFields{{"id",col(1)},{"context",constant("u")},{"xyz",A{expr(2),expr(3),expr(4)}}};
    O mapping{{"action","map_commands"},{"file","1"},{"command","POINT"},{"stage","nodes"},{"first",1},{"last",5},{"fields",nodeFields},{"dry_run",true}};
    auto before=w.snapshot();call(w,mapping);check(w.snapshot()==before,"dry run has no writes or coverage");
    mapping.remove("dry_run");
    const O commandPlan{{"action","execute_plan"},{"id","generic-command-plan"},{"steps",A{mapping}}};
    call(w,commandPlan);const auto executed=w.snapshot();call(w,commandPlan);
    check(w.snapshot()==executed,"command extraction plan can retry without duplicate records or coverage");
    auto nodes=call(w,{{"action","inspect"},{"stage","nodes"}}).value("records").toArray();
    check(nodes.size()==2&&nodes[1].toObject().value("xyz").toArray()[1]==6,"generic POINT mapping not ANSYS hardcoded");
    check(nodes[1].toObject().value("evidence").toArray().size()==3,"record includes two assignment origins");
    call(w,{{"action","finish"},{"stage","nodes"},{"expected_count",2},{"note","two points"}});
    O elementFields{{"id",O{{"ordinal",true},{"type","string"}}},{"context",constant("u")},{"kind",constant("truss")},{"nodes",A{col(1),col(2)}}};
    const O distance{{"distance",O{{"nodes",A{col(1),col(2)}},{"context",constant("u")}}}};
    elementFields.insert("rest_length",O{{"calculate",O{{"operator","*"},{"operands",A{distance,constant(.5)}}}}});
    auto wrongUnits=elementFields;wrongUnits["context"]=constant("other");const auto unchanged=w.snapshot();
    check(!w.execute({{"action","map_commands"},{"file","1"},{"command","BAR"},{"stage","elements"},{"last",5},{"fields",wrongUnits}}).value("ok").toBool()&&w.snapshot()==unchanged,"distance cannot silently change target unit group and failure is atomic");
    call(w,{{"action","map_commands"},{"file","1"},{"command","BAR"},{"stage","elements"},{"last",5},{"fields",elementFields}});
    check(std::abs(call(w,{{"action","inspect"},{"stage","elements"}}).value("records").toArray()[0].toObject().value("rest_length").toDouble()-std::sqrt(10.))<1e-12,"local distance and arithmetic selectors");
    check(!w.execute({{"action","classify_block"},{"file","1"},{"first",5},{"last",8},{"rule","after_first_solve"},{"reason","bad boundary"}}).value("ok").toBool(),"model command cannot be excluded as solve");
    call(w,{{"action","classify_block"},{"file","1"},{"first",6},{"last",8},{"rule","after_first_solve"},{"reason","modelling-only import"}});
    const auto loop=temp.filePath("loop.txt");write(loop,"*do,i,1,2\nPOINT,i,0,0,0\n*enddo\n");W flow;start(flow,loop);
    check(!flow.execute({{"action","map_commands"},{"file","1"},{"command","POINT"},{"stage","nodes"},{"fields",nodeFields}}).value("ok").toBool(),"loop not silently treated as one node");
    const auto conditional=temp.filePath("conditional.txt");write(conditional,"*if,a,eq,1,then\n/clear\nx=2\n*endif\nPOINT,1,x,0,0\n");W conditionalFlow;start(conditionalFlow,conditional);
    check(!conditionalFlow.execute({{"action","evaluate"},{"file","1"},{"expressions",A{"x"}}}).value("ok").toBool(),"clear inside conditional does not erase control uncertainty");
    const auto refDir=temp.filePath("refs");QDir().mkpath(refDir);const auto refs=refDir+"/main.txt";
    write(refs,"*vread,a(1,1),'NodeInput9.4',txt\n");write(refDir+"/NodeInput9.4.txt","1 2 3\n");W single,folder;
    call(single,{{"action","start"},{"path",refs}});call(folder,{{"action","start"},{"path",refDir}});
    check(call(single,{{"action","command_index"},{"file","1"}}).value("dependencies").toArray()[0].toObject().value("candidates").toArray().isEmpty(),"single file cannot discover sibling dependency");
    const auto manifest=call(folder,{{"action","status"}}).value("files").toArray();QString mainId;
    for(const auto& item:manifest)if(item.toObject().value("path").toString().endsWith("main.txt"))mainId=item.toObject().value("id").toString();
    check(!mainId.isEmpty(),"folder source manifest contains main input");
    check(call(folder,{{"action","command_index"},{"file",mainId}}).value("dependencies").toArray()[0].toObject().value("candidates").toArray().size()==1,"dotted dependency filename matches within selected folder");
    const auto large=temp.filePath("large.txt");QByteArray largeText;
    for(int i=0;i<80;++i)largeText+="*"+QByteArray(1000,'X')+QByteArray::number(i)+","+QByteArray(1000,'Y')+"\n";
    write(large,largeText);W pagination;call(pagination,{{"action","start"},{"path",large}});int offset=0,seen=0;
    do{const auto page=call(pagination,{{"action","command_index"},{"file","1"},{"offset",offset},{"limit",50}});
       check(QJsonDocument(page).toJson(QJsonDocument::Compact).size()<=7600,"command output stays bounded with long command tokens");
       seen+=page.value("entries").toArray().size();const int next=page.value("nextOffset").toInt();check(next<0||next>offset,"pagination advances");offset=next;
    }while(offset>=0);
    check(seen==80,"bounded pagination never loses command entries");
    const auto materialPath=temp.filePath("properties.txt");write(materialPath,"PROP,E,1,200\nPROP,RHO,1,7\nPROP,E,2,100\n");W properties;start(properties,materialPath,true);
    O materialFields{{"id",col(2)},{"context",constant("u")},{"E",O{{"when",O{{"value",col(1)},{"equals","E"}}},{"value",expr(3)}}},
        {"density",O{{"when",O{{"value",col(1)},{"equals","RHO"}}},{"value",expr(3)}}}};
    call(properties,{{"action","map_commands"},{"file","1"},{"command","PROP"},{"stage","materials"},{"group_by_id",true},{"fields",materialFields}});
    const auto materialRows=call(properties,{{"action","inspect"},{"stage","materials"}}).value("records").toArray();
    check(materialRows.size()==2&&materialRows[0].toObject().value("density")==7,"properties merged by source ID");
    if(argc>1){
        W actual;QElapsedTimer timer;timer.start();start(actual,QString::fromLocal8Bit(argv[1]));
        const auto index=call(actual,{{"action","command_index"},{"file","1"}});const int last=index.value("firstSolveLine").toInt()-1;
        check(last>0,"real sample modelling boundary");
        QFile source(QString::fromLocal8Bit(argv[1]));check(source.open(QIODevice::ReadOnly),"read actual fixture for test boundaries");
        const auto sourceLines=QString::fromUtf8(source.readAll()).split('\n');int attributesFirst=0;
        for(int i=0;i<sourceLines.size();++i)if(sourceLines[i].trimmed()=="A=1")attributesFirst=i+1;
        check(attributesFirst>0,"source attribute block exists");
        call(actual,{{"action","read"},{"file","1"},{"first",attributesFirst},{"count",last-attributesFirst+1}});
        const A attributeEvidence{O{{"file","1"},{"first",attributesFirst},{"last",last}}};
        call(actual,{{"action","map_commands"},{"file","1"},{"command","K"},{"stage","nodes"},{"last",last},{"fields",nodeFields}});
        check(call(actual,{{"action","inspect"},{"stage","nodes"}}).value("total")==26,"actual keypoint count");
        call(actual,{{"action","finish"},{"stage","nodes"},{"expected_count",26},{"note","test geometry extraction only; declared synthetic unit group"}});
        const auto range=[](const QJsonValue& a,const QJsonValue& b,const QJsonValue& c,const QJsonValue& d){
            const A ranges{O{{"first",1},{"last",16},{"value",a}},O{{"first",17},{"last",24},{"value",b}},O{{"first",25},{"last",40},{"value",c}},O{{"first",41},{"last",49},{"value",d}}};
            return O{{"input",O{{"ordinal",true},{"type","number"}}},{"ranges",ranges}};
        };
        elementFields.insert("kind",range("cable","cable","cable","truss"));elementFields.insert("material",range("1","2","1","3"));elementFields.insert("section",range("1","1","1","2"));
        // This fixture supplies a reviewed semantic plan. It is not a built-in
        // ANSYS conversion: LINK10's source strain convention defines L0=L*(1-epsilon).
        // Units below are explicitly synthetic test input, never inferred from this file.
        const auto strain=call(actual,{{"action","evaluate"},{"file","1"},{"before",last},{"expressions",A{"istran"}}});
        const double epsilon=strain.value("values").toArray()[0].toObject().value("value").toDouble();
        check(epsilon==.001,"initial strain identified, not silently defaulted");
        elementFields["rest_length"]=O{{"calculate",O{{"operator","*"},{"operands",A{distance,range(1-epsilon,1-epsilon,1-epsilon,1.)}}}}};
        call(actual,{{"action","map_commands"},{"file","1"},{"command","L"},{"stage","elements"},{"last",last},{"fields",elementFields},{"extra_evidence",attributeEvidence}});
        const auto elements=call(actual,{{"action","inspect"},{"stage","elements"},{"limit",100}}).value("records").toArray();
        check(elements.size()==49&&elements[16].toObject().value("material")=="2"&&elements[40].toObject().value("section")=="2","49 lines with dynamically supplied ranges");
        call(actual,{{"action","finish"},{"stage","elements"},{"expected_count",49},{"note","line topology with one division, not solver node numbering"}});
        materialFields["E"]=O{{"when",O{{"value",col(1)},{"equals","ex"}}},{"value",expr(3)}};
        materialFields["density"]=O{{"when",O{{"value",col(1)},{"equals","dens"}}},{"value",expr(3)}};
        call(actual,{{"action","map_commands"},{"file","1"},{"command","MP"},{"stage","materials"},{"last",last},{"group_by_id",true},{"fields",materialFields}});
        check(call(actual,{{"action","inspect"},{"stage","materials"}}).value("total")==3,"three materials without data retranscription");
        call(actual,{{"action","finish"},{"stage","materials"},{"expected_count",3},{"note","three EX and density definitions"}});
        call(actual,{{"action","map_commands"},{"file","1"},{"command","R"},{"stage","sections"},{"last",last},{"fields",O{{"id",col(1)},{"context",constant("u")},{"area",expr(2)}}}});
        check(call(actual,{{"action","inspect"},{"stage","sections"}}).value("records").toArray()[0].toObject().value("area")==1,"A evaluated from source assignment");
        call(actual,{{"action","finish"},{"stage","sections"},{"expected_count",2},{"note","real constant area, initial strain handled in elements"}});
        const O supportFields{{"id",col(1)},{"context",constant("u")},{"node",col(1)},{"fixed",constant(A{true,true,true})},{"rotations",constant(A{false,false,false})},{"displacement",constant(A{0,0,0})},{"rotation",constant(A{0,0,0})}};
        call(actual,{{"action","map_commands"},{"file","1"},{"command","DK"},{"stage","supports"},{"last",last},{"fields",supportFields},{"extra_evidence",attributeEvidence}});
        call(actual,{{"action","finish"},{"stage","supports"},{"expected_count",8},{"note","DK ALL fixes translations for these axial elements"}});
        call(actual,{{"action","finish"},{"stage","load_cases"},{"expected_count",0},{"note","no pre-solve load case"}});
        call(actual,{{"action","finish"},{"stage","loads"},{"expected_count",0},{"note","T0/T1 unused; later F is outside modelling scope"}});
        call(actual,{{"action","classify_block"},{"file","1"},{"first",last+1},{"last",sourceLines.size()},{"rule","after_first_solve"},{"reason","user requests initial modelling only"}});
        call(actual,{{"action","read"},{"file","1"},{"first",1},{"count",4}});
        for(int i=0;i<last;++i)if(sourceLines[i].trimmed().isEmpty())
            call(actual,{{"action","classify_block"},{"file","1"},{"first",i+1},{"last",i+1},{"rule","comments"},{"prefix","//"},{"reason","verified blank source row"}});
        call(actual,{{"action","finish"},{"stage","review"},{"expected_count",0},{"note","reviewed test plan: one straight axial element per line; exclude all solve/update/postprocessing"}});
        O model;check(actual.prepareProject(&model).value("ok").toBool(),"complete command-source model preparation");
        check(model.value("generalizedNodes").toArray().size()==26&&model.value("elements").toArray().size()==49&&model.value("constraints").toArray().size()==8,"complete model topology and supports");
        check(model.value("loads").toArray().isEmpty()&&model.value("importAudit").toObject().value("defaultEntries").toArray().isEmpty(),"no later analysis load or default replacement of known initial properties");
        bool retainedBoundary=false;
        for(const auto& sourceAudit:model.value("importAudit").toObject().value("classifiedBlocks").toArray())
            for(const auto& block:sourceAudit.toObject().value("blocks").toArray())retainedBoundary|=block.toObject().value("rule")=="after_first_solve";
        check(retainedBoundary,"excluded solve boundary and reason retained in project provenance");
        if(argc>2){
            const auto output=QString::fromLocal8Bit(argv[2]);write(output,QJsonDocument(model).toJson());
            QString checkpointError;check(actual.saveCheckpoint(output+".checkpoint.json",&checkpointError),"save reviewed sample for native UI integration");
        }
        std::cout<<"REAL_SAMPLE points=26 elements=49 materials=3 sections=2 supports=8 loads=0 elapsed_ms="<<timer.elapsed()<<std::endl;
        std::cout<<"SOURCE_SEMANTICS explicit test-supplied semantic plan and synthetic units; no autonomous LLM or ANSYS solver execution"<<std::endl;
    }
    std::cout<<"PASS command tools CHECKS="<<checks<<std::endl;return 0;
}catch(const std::exception& error){std::cerr<<"FAIL "<<error.what()<<std::endl;return 1;}
}
