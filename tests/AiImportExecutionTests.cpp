#include "io/AiImportWorkflow.h"
#include "io/AiImportProperties.h"
#include "io/AiImportPropertyMerge.h"
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>
using O=QJsonObject;using A=QJsonArray;using W=gt::io::AiImportWorkflow;
int failures=0,checks=0;
void check(bool v,const char* m){++checks;if(!v)throw std::runtime_error(m);}
O call(W& w,const O& o){auto r=w.execute(o);if(!r.value("ok").toBool())throw std::runtime_error(QJsonDocument(r).toJson().toStdString());return r.value("data").toObject();}
void write(const QString& p,const QByteArray& t){QFile f(p);check(f.open(QIODevice::WriteOnly)&&f.write(t)==t.size(),"fixture write");}
void test(const char* n,const std::function<void()>& fn){try{fn();std::cout<<"PASS "<<n<<std::endl;}catch(const std::exception& e){++failures;std::cout<<"FAIL "<<n<<" "<<e.what()<<std::endl;}}
const QByteArray fixture="; metadata\n*VERSION\n9.5.5\n*UNIT\nN, M, KJ, C\n*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT\n1,BEAM,1,1,1,2,0,0\n*MATERIAL\n1,STEEL,Q235,0,0,,C,NO,0.02,1,GB50017-17(S),,Q235,NO,999\n*SECTION\n1,DBUSER,Pipe,CC,0,0,0,0,0,0,YES,NO,P,2,0.048,0.003\n*ENDDATA\n";
int main(int argc,char** argv){QCoreApplication app(argc,argv);QTemporaryDir temp;
test("exact section geometry and invalid dimensions",[]{QString e;auto s=gt::io::importSectionProperties({{"shape","pipe"},{"diameter",.048},{"thickness",.003}},&e);
check(e.isEmpty()&&std::abs(s.value("area").toDouble()-.000424115008234622)<1e-15,"pipe area");
check(s.value("J").toDouble()==2*s.value("Iy").toDouble(),"circle torsion");
e.clear();s=gt::io::importSectionProperties({{"shape","rectangle"},{"width",2},{"height",3}},&e);check(s.value("area")==6&&!s.contains("J"),"no false polar torsion");
e.clear();gt::io::importSectionProperties({{"shape","pipe"},{"diameter",1},{"thickness",1}},&e);check(!e.isEmpty(),"invalid pipe rejected");});
test("fast MIDAS preserves geometry and does not use disabled E",[&]{auto p=temp.filePath("a.mgt");write(p,fixture);W w;call(w,{{"action","start"},{"path",p}});call(w,{{"action","auto_extract"}});
check(w.snapshot().value("stage")=="ready","all ten stages local");O model;check(w.prepareProject(&model).value("ok").toBool(),"native model compile");
auto materials=call(w,{{"action","inspect"},{"stage","materials"}}).value("records").toArray();check(!materials[0].toObject().contains("E"),"inactive backup E omitted");
check(model.value("beamElements").toArray().size()==1&&model.value("generalizedNodes").toArray().size()==2,"geometry counts");
auto sections=call(w,{{"action","inspect"},{"stage","sections"}}).value("records").toArray();check(sections[0].toObject().value("area").toDouble()>0,"explicit section retained");});
test("unknown engineering card never silently omitted",[&]{auto p=temp.filePath("unknown.mgt");auto bytes=fixture;bytes.replace("*ENDDATA","*ELASTICLINK\n1,1,2,1000\n*ENDDATA");write(p,bytes);W w;call(w,{{"action","start"},{"path",p}});auto before=w.snapshot();auto r=w.execute({{"action","auto_extract"}});check(!r.value("ok").toBool()&&w.snapshot()==before,"fallback is nonmutating");});
test("plan failure resume and idempotency",[&]{auto p=temp.filePath("plan.txt");write(p,"; note\nunits m N kg\n");W w;call(w,{{"action","start"},{"path",p}});
O plan{{"action","execute_plan"},{"id","p1"},{"steps",A{O{{"action","submit"},{"stage","sources"},{"records",A{O{{"id","1"},{"disposition","use"},{"reason","source"}}}}},O{{"action","finish"},{"stage","sources"},{"expected_count",2},{"note","bad count"}}}}};
check(!w.execute(plan).value("ok").toBool(),"invalid count stops plan");check(w.snapshot().value("pendingPlan").toObject().value("cursor")==1,"cursor after committed step");
check(!w.execute(plan).value("ok").toBool(),"same failure not duplicate records");check(call(w,{{"action","inspect"},{"stage","sources"}}).value("total")==1,"one record exactly");
call(w,{{"action","abandon_plan"}});O good{{"action","execute_plan"},{"id","p2"},{"steps",A{O{{"action","finish"},{"stage","sources"},{"expected_count",1},{"note","one file"}}}}};
call(w,good);check(call(w,good).value("alreadyCompleted").toBool(),"completed plan replay is no-op");});
test("block resolution never turns data into comments",[&]{auto p=temp.filePath("blocks.txt");write(p,"; note\n1,2,3\n");W w;call(w,{{"action","start"},{"path",p}});check(!w.execute({{"action","classify_block"},{"file","1"},{"first",1},{"last",2},{"rule","comments"},{"prefix",";"},{"reason","comment"}}).value("ok").toBool(),"mixed block rejected");});
test("restart restores validated records and rejects changed files",[&]{auto p=temp.filePath("restore.mgt"),save=temp.filePath("state.json");write(p,fixture);W w;call(w,{{"action","start"},{"path",p}});call(w,{{"action","auto_extract"}});QString error;check(w.saveCheckpoint(save,&error),"save");W loaded;
check(loaded.restoreCheckpoint(save,p,&error),error.toStdString().c_str());check(loaded.snapshot().value("stage")=="ready","restored ready");O model;check(loaded.prepareProject(&model).value("ok").toBool(),"restored model validation");
write(p,fixture+"; changed\n");W changed;check(!changed.restoreCheckpoint(save,p,&error),"source fingerprint mismatch");});
if(argc>1)test("user MIDAS full local regression",[&]{W w;QElapsedTimer timer;timer.start();call(w,{{"action","start"},{"path",QString::fromLocal8Bit(argv[1])}});call(w,{{"action","auto_extract"}});O model;check(w.prepareProject(&model).value("ok").toBool(),"real compile");check(model.value("generalizedNodes").toArray().size()==182&&model.value("beamElements").toArray().size()==624,"real exact counts");std::cout<<"MIDAS elapsed_ms="<<timer.elapsed()<<std::endl;});
test("conditional multi-line properties never parse inactive backups",[&]{auto p=temp.filePath("properties.txt");write(p,"units m N kg\n1,NO,not-a-number,Steel\nextra,0\n2,YES,210000000000,Steel\nextra,0\n");W w;
call(w,{{"action","start"},{"path",p},{"properties_only",true}});
call(w,{{"action","submit"},{"stage","sources"},{"records",A{O{{"id","1"},{"disposition","use"},{"reason","properties"}}}}});call(w,{{"action","finish"},{"stage","sources"},{"expected_count",1},{"note","one"}});
call(w,{{"action","read"},{"file","1"},{"first",1},{"count",1}});A ev{O{{"file","1"},{"first",1},{"last",1}}};
call(w,{{"action","submit"},{"stage","units"},{"records",A{O{{"id","u"},{"length","m"},{"force","N"},{"mass","kg"},{"coordinates","global_cartesian"},{"evidence",ev}}}}});call(w,{{"action","finish"},{"stage","units"},{"expected_count",1},{"note","units"}});
check(w.snapshot().value("stage")=="materials","supplement skips geometry");
O fields{{"id",O{{"column",0},{"type","string"}}},{"context",O{{"constant","u"}}},{"E",O{{"when",O{{"value",O{{"column",1},{"type","string"}}},{"equals","YES"}}},{"value",O{{"column",2},{"type","number"}}}}},
{"name",O{{"lookup",O{{"Steel","steel"}}},{"input",O{{"column",3},{"type","string"}}}}}};
call(w,{{"action","map_table"},{"stage","materials"},{"file","1"},{"first",2},{"last",5},{"rows_per_record",2},{"delimiter",","},{"fields",fields}});
auto rows=call(w,{{"action","inspect"},{"stage","materials"}}).value("records").toArray();check(rows.size()==2&&!rows[0].toObject().contains("E")&&rows[1].toObject().value("E")==210000000000.,"enabled E only");
call(w,{{"action","finish"},{"stage","materials"},{"expected_count",2},{"note","checked"}});call(w,{{"action","use_defaults"},{"note","no sections"}});check(w.snapshot().value("stage")=="review","supplement skips loads");call(w,{{"action","audit"}});call(w,{{"action","finish"},{"stage","review"},{"expected_count",0},{"note","full evidence"}});
O properties;check(w.prepareProperties(&properties).value("ok").toBool()&&properties.value("materials").toObject().size()==2,"SI supplement");O model;check(!w.prepareProject(&model).value("ok").toBool(),"supplement cannot create empty project");
QString error;const auto state=temp.filePath("properties-state.json");check(w.saveCheckpoint(state,&error),"save property session");W restored;check(restored.restoreCheckpoint(state,p,&error),error.toStdString().c_str());check(restored.snapshot().value("propertiesOnly").toBool(),"restore supplement mode");});
test("supplement preserves user edits and connections",[&]{auto p=temp.filePath("merge.mgt");write(p,fixture);W w;call(w,{{"action","start"},{"path",p}});call(w,{{"action","auto_extract"}});O model;call(w,{{"action","status"}});check(w.prepareProject(&model).value("ok").toBool(),"model");
auto beams=model.value("beamElements").toArray();auto beam=beams[0].toObject();beam.insert("elasticModulus",123456789.);beams[0]=beam;model.insert("beamElements",beams);const auto geometry=model.value("generalizedNodes");
const O properties{{"materials",O{{"1",O{{"E",210000000000.},{"nu",.25},{"density",7800.}}}}}};
auto r=gt::io::mergeImportProperties(&model,properties);check(r.value("ok").toBool(),"supplement applied");const auto updated=model.value("beamElements").toArray()[0].toObject();check(updated.value("elasticModulus")==123456789.,"manual E preserved");check(updated.value("poissonRatio")==.25&&updated.value("density")==7800.,"defaults filled");check(model.value("generalizedNodes")==geometry&&updated.value("startSubnodeId")==beam.value("startSubnodeId"),"geometry preserved");
check(!gt::io::mergeImportProperties(&model,properties).value("ok").toBool(),"replay does not overwrite manual field");});
test("sequential axial supplements retain force and protect manual settings",[]{
    const O line{{"id",1},{"elasticModulus",1000.},{"area",2.},{"stiffness",2000.},{"restLength",10.},{"forceValue",100.},{"density",5.},{"rhoOverE",.005},{"subnodeIds",A{1,2}},{"analysisType",1},{"role","Cable"}};
    const O entry{{"nativeId",1},{"kind","cable"},{"material","1"},{"section","1"},{"values",O{{"E",1000.},{"area",2.},{"density",5.}}},{"baseline",line}};
    const O audit{{"defaultEntries",A{entry}}};
    O model{{"elements",A{line}},{"importAudit",audit}};
    const O material{{"materials",O{{"1",O{{"E",2000.}}}}}},section{{"sections",O{{"1",O{{"area",4.}}}}}};
    check(gt::io::mergeImportProperties(&model,material).value("ok").toBool(),"first material supplement");
    check(gt::io::mergeImportProperties(&model,section).value("ok").toBool(),"second section supplement");
    const auto after=model.value("elements").toArray()[0].toObject();
    check(std::abs(after.value("restLength").toDouble()-10.5/(1+100./8000))<1e-12,"successive updates preserve original axial force");
    check(model.value("importAudit").toObject().value("defaultedFieldCount")==1,"pending count shrinks");
    auto edited=line;edited.insert("forceValue",300.);O manual{{"elements",A{edited}},{"importAudit",audit}};
    const auto before=manual;check(!gt::io::mergeImportProperties(&manual,material).value("ok").toBool()&&manual==before,"manual force prevents coupled stiffness replacement");
});
test("cancelled plan leaves existing records untouched",[&]{auto p=temp.filePath("cancel.txt");write(p,"hello");W w;call(w,{{"action","start"},{"path",p}});w.setCancelled(true);auto r=w.execute({{"action","execute_plan"},{"id","cancel"},{"steps",A{O{{"action","read"},{"file","1"}}}}});check(!r.value("ok").toBool()&&w.snapshot().value("progress").toObject().value("readLines")==0,"no reads after cancel");w.setCancelled(false);call(w,{{"action","execute_plan"}});});
test("cached mappings relocate only with matching schema and units",[&]{
    const auto path=temp.filePath("template.txt");
    const auto prepare=[&](W& w,const QByteArray& bytes,const QString& length){
        write(path,bytes);call(w,{{"action","start"},{"path",path},{"properties_only",true}});
        call(w,{{"action","submit"},{"stage","sources"},{"records",A{O{{"id","1"},{"disposition","use"},{"reason","properties"}}}}});
        call(w,{{"action","finish"},{"stage","sources"},{"expected_count",1},{"note","one source"}});
        call(w,{{"action","read"},{"file","1"},{"first",1},{"count",1}});
        O unit{{"id","u"},{"length",length},{"force","N"},{"mass","kg"},{"coordinates","global_cartesian"},{"evidence",A{O{{"file","1"},{"first",1},{"last",1}}}}};
        call(w,{{"action","submit"},{"stage","units"},{"records",A{unit}}});
        call(w,{{"action","finish"},{"stage","units"},{"expected_count",1},{"note","explicit units"}});
    };
    W original;prepare(original,"units m N kg\n*MATERIAL\n1,210000000000\n2,200000000000\n*END\n","m");
    const O fields{{"id",O{{"column",0},{"type","string"}}},{"context",O{{"constant","u"}}},{"E",O{{"column",1},{"type","number"}}}};
    const O mapping{{"action","map_table"},{"stage","materials"},{"file","1"},{"first",3},{"last",4},{"delimiter",","},{"fields",fields}};
    const O plan{{"id","material-template"},{"steps",A{mapping}}};
    const auto value=call(original,{{"action","template_export"},{"plan",plan}});
    check(value.value("relocatable").toBool(),"whole table mapping relocatable");
    W shifted;prepare(shifted,"units m N kg\n; new metadata\n*MATERIAL\n10,190000000000\n11,180000000000\n12,170000000000\n*END\n","m");
    call(shifted,{{"action","template_apply"},{"template",value}});
    check(call(shifted,{{"action","inspect"},{"stage","materials"}}).value("total")==3,"relocated table includes added rows");
    W wrongSchema;prepare(wrongSchema,"units m N kg\n*MATERIAL\n1,210000000000,extra\n*END\n","m");
    check(!wrongSchema.execute({{"action","template_apply"},{"template",value}}).value("ok").toBool(),"column changes reject cache");
    check(call(wrongSchema,{{"action","inspect"},{"stage","materials"}}).value("total")==0,"rejected template writes no records");
    W wrongUnits;prepare(wrongUnits,"units mm N kg\n*MATERIAL\n1,210000\n*END\n","mm");
    check(!wrongUnits.execute({{"action","template_apply"},{"template",value}}).value("ok").toBool(),"unit changes reject cache");
});
if(argc>2)test("packaged document bridge preserves original location",[&]{W w;
    call(w,{{"action","start"},{"path",QString::fromLocal8Bit(argv[2])}});
    const auto data=call(w,{{"action","read"},{"file","1"}});
    const auto bytes=QJsonDocument(data).toJson();check(bytes.contains("sourceLocation")&&bytes.contains("Word"),"document evidence has original location");
});
std::cout<<"CHECKS="<<checks<<" FAILURES="<<failures<<std::endl;return failures?1:0;}
