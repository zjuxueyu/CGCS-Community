#include "io/AiImportWorkflow.h"
#include <QCoreApplication>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <cmath>
#include <iostream>
using O=QJsonObject; using A=QJsonArray;
int checks=0;
void check(bool ok,const char* label){++checks;if(!ok){std::cerr<<"FAIL "<<label<<std::endl;std::exit(1);}}
O call(gt::io::AiImportWorkflow& w,const O& r){auto out=w.execute(r);if(!out.value("ok").toBool()){std::cerr<<QJsonDocument(out).toJson().constData();std::exit(2);}return out.value("data").toObject();}
struct Fixture {
    QTemporaryDir dir;gt::io::AiImportWorkflow w;
    Fixture(){QFile f(dir.filePath("model.txt"));check(f.open(QIODevice::WriteOnly),"fixture opens");
        f.write("*UNIT\nTONF,M,KJ,C; no mass unit declared\n*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT\n1,BEAM,1,1,1,2,0\n2,BEAM,1,2,1,2,0\n3,TRUSS,1,2,1,2,0\n");f.close();
        call(w,{{"action","start"},{"path",f.fileName()}});call(w,{{"action","read"},{"file","1"},{"count",20}});
        call(w,{{"action","submit"},{"stage","sources"},{"records",A{O{{"id","1"},{"disposition","use"},{"reason","test source"}}}}});finish("sources",1);}
    O submit(const QString& stage,O row,bool good=true){row.insert("evidence",A{O{{"file","1"},{"first",1},{"last",2}}});
        const O r{{"action","submit"},{"stage",stage},{"records",A{row}}};if(good)return call(w,r);return w.execute(r);}
    void finish(const QString& stage,int count){call(w,{{"action","finish"},{"stage",stage},{"expected_count",count},{"note","scope and counts checked"}});}
    void units(const QString& force,const QString& mass,bool density=false){O u{{"id","u"},{"length","m"},{"force",force},{"mass",mass},{"coordinates","global_cartesian"}};if(density)u.insert("density_unit","kg/m3");submit("units",u);finish("units",1);}
    void geometry(){submit("nodes",{{"id","1"},{"context","u"},{"xyz",A{0,0,0}}});submit("nodes",{{"id","2"},{"context","u"},{"xyz",A{1,0,0}}});finish("nodes",2);
        submit("elements",{{"id","1"},{"context","u"},{"kind","cable"},{"nodes",A{"1","2"}},{"material","m"},{"section","s"},{"pretension",1}});finish("elements",1);}
    O model(){finish("materials",1);submit("sections",{{"id","s"},{"context","u"},{"area",.01}});finish("sections",1);finish("supports",0);finish("load_cases",0);finish("loads",0);finish("review",0);O m;check(w.prepareProject(&m).value("ok").toBool(),"project prepares");return m;}
};
int main(int argc,char**argv){QCoreApplication app(argc,argv);
    {Fixture f;check(!f.submit("units",{{"id","u"},{"length","m"},{"force","mN"},{"mass","kg"},{"coordinates","global_cartesian"}},false).value("ok").toBool(),"millinewton is never silently converted as meganewton");}
    for(const auto& unit:QStringList{"TONF","tonf","tf","TF"}){
        Fixture f;f.units(unit,"unspecified",true);
        check(!f.submit("nodes",{{"id","bad"},{"context","u"},{"xyz",A{0,0,0}},{"mass",4}},false).value("ok").toBool(),"unknown mass must not silently scale positive nodal mass");
        f.geometry();f.submit("materials",{{"id","m"},{"context","u"},{"E",2.10062e7},{"density",7850}});
        const auto m=f.model();const auto line=m.value("elements").toArray().first().toObject();
        check(std::abs(line.value("forceValue").toDouble()-9806.65)<1e-6,"one ton-force converts to 9806.65 N");
        check(std::abs(line.value("elasticModulus").toDouble()-2.10062e7*9806.65)<1,"stress uses force over area");
        check(std::abs(line.value("rhoOverE").toDouble()*line.value("elasticModulus").toDouble()-7850)<1e-6,"explicit density unit independent of unknown mass");
    }
    {Fixture f;f.units("N","unspecified");f.geometry();
        check(!f.submit("materials",{{"id","m"},{"context","u"},{"density",7850}},false).value("ok").toBool(),"unknown mass blocks positive density without density_unit");
        f.submit("materials",{{"id","m"},{"context","u"}});const auto m=f.model();
        check(m.value("importAudit").toObject().value("defaultedElementCount")==1,"missing density defaults and remains marked");}
    {Fixture f;const auto before=f.w.snapshot();
        const auto p=call(f.w,{{"action","preview_table"},{"file","1"},{"first",7},{"last",9},{"delimiter",","},{"profile_columns",A{1,3}}});
        const auto profiles=p.value("valueProfiles").toArray();check(profiles.size()==2,"selected columns have bounded frequency profiles");
        const auto kinds=profiles[0].toObject();check(kinds.value("complete").toBool(),"small category set is fully counted");
        check(kinds.value("values").toArray()==A{O{{"value","BEAM"},{"rows",2}},O{{"value","TRUSS"},{"rows",1}}},"rare type cannot be hidden by first/middle/last samples");
        check(f.w.snapshot()==before,"profiling never marks evidence as read or mutates extraction");
        check(!f.w.execute({{"action","preview_table"},{"file","1"},{"first",7},{"last",9},{"delimiter",","},{"profile_columns",A{1.5}}}).value("ok").toBool(),"fractional profile index is rejected");
        check(!f.w.execute({{"action","preview_table"},{"file","1"},{"first",7},{"last",9},{"delimiter",","},{"profile_columns",A{1,1}}}).value("ok").toBool(),"duplicate profile index is rejected");
        const auto absent=call(f.w,{{"action","preview_table"},{"file","1"},{"first",7},{"last",9},{"delimiter",","},{"profile_columns",A{8}}}).value("valueProfiles").toArray()[0].toObject();
        check(!absent.value("complete").toBool()&&absent.value("missingRows")==3,"absent column cannot claim a complete profile");
        QFile many(f.dir.filePath("many.csv"));check(many.open(QIODevice::WriteOnly),"profile fixture opens");
        for(int i=0;i<20;++i)many.write((QString::number(i)+",BEAM\n").toUtf8());many.close();
        call(f.w,{{"action","start"},{"path",many.fileName()}});const auto unread=f.w.snapshot();
        const auto varied=call(f.w,{{"action","preview_table"},{"file","1"},{"first",1},{"last",20},{"delimiter",","},{"profile_columns",A{0,1}}}).value("valueProfiles").toArray();
        check(!varied[0].toObject().value("complete").toBool()&&varied[0].toObject().value("values").toArray().size()==8,"high-cardinality column remains bounded and explicitly incomplete");
        check(varied[1].toObject().value("complete").toBool()&&varied[1].toObject().value("values").toArray()[0].toObject().value("rows")==20,"other column remains complete even with capped IDs");
        check(f.w.snapshot()==unread,"preview profiles do not claim unread source coverage");}
    {Fixture f;call(f.w,{{"action","outline"},{"file","1"},{"limit",1}});
        const auto sections=f.w.snapshot().value("sourceStructure").toObject().value("sections").toArray();
        check(sections.size()==3,"persistent structure includes all cached headers beyond displayed outline page");
        const auto nodeSection=sections[1].toObject();check(nodeSection.value("first")==3&&nodeSection.value("last")==5
            &&nodeSection.value("tables").toArray()[0].toObject().value("first")==4,"cached section boundary excludes following element header");
        f.units("N","kg");f.submit("nodes",{{"id","N:1"},{"context","u"},{"xyz",A{0,0,0}}});f.finish("nodes",1);
        const auto context=f.w.snapshot().value("stageContext").toObject();
        check(context.value("nodeReferenceExamples").toArray()==A{"N:1"}&&context.value("nodeCount")==1,"element context preserves actual string node IDs and prefixes");}
    std::cout<<"CHECKS="<<checks<<" FAILURES=0"<<std::endl;
}
