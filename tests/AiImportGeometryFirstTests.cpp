#include "ai/AiImportTask.h"
#include "io/AiImportWorkflow.h"
#include <QCoreApplication>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <cmath>
#include <iostream>
using O=QJsonObject; using A=QJsonArray; using Task=gt::ai::ImportTask; using D=Task::Decision;
int checks=0;
void check(bool ok,const char* message) { ++checks;if(!ok){std::cerr<<"FAIL: "<<message<<std::endl;std::exit(1);} }
O call(gt::io::AiImportWorkflow& w,const O& request) {
    auto r=w.execute(request);if(!r.value("ok").toBool()){std::cerr<<QJsonDocument(r).toJson().constData();std::exit(2);}return r.value("data").toObject();
}
struct Fixture {
    QTemporaryDir dir;gt::io::AiImportWorkflow w;
    Fixture() {
        QFile f(dir.filePath("geometry.unknown"));check(f.open(QIODevice::WriteOnly),"fixture open");
        f.write("units mm kN kg; stress MPa; density kg/m3; global Cartesian\nGeometry fixture; parameters may be missing.\n");f.close();
        call(w,{{"action","start"},{"path",f.fileName()}});
        call(w,{{"action","read"},{"file","1"},{"count",20}});
        submit("sources",{{"id","1"},{"disposition","use"},{"reason","geometry source"}});finish("sources",1);
        submit("units",{{"id","u"},{"length","mm"},{"force","kN"},{"mass","kg"},{"stress","MPa"},{"density_unit","kg/m3"},{"coordinates","global_cartesian"}});finish("units",1);
        submit("nodes",{{"id","n1"},{"context","u"},{"xyz",A{0,0,0}}});
        submit("nodes",{{"id","n2"},{"context","u"},{"xyz",A{0,0,1000}}});
        submit("nodes",{{"id","n3"},{"context","u"},{"xyz",A{0,1000,0}}});finish("nodes",3);
    }
    void submit(const QString& stage,O row) {
        if(stage!="sources")row.insert("evidence",A{O{{"file","1"},{"first",1},{"last",1}}});
        call(w,{{"action","submit"},{"stage",stage},{"records",A{row}}});
    }
    void finish(const QString& stage,int count) {call(w,{{"action","finish"},{"stage",stage},{"expected_count",count},{"note","Fixture scope and counts checked"}});}
    void geometry(bool complete=false) {
        for(const auto& kind:QStringList{"beam","cable","truss","membrane"}) {
            O row{{"id",kind},{"context","u"},{"kind",kind},{"nodes",kind=="membrane"?A{"n1","n2","n3"}:A{"n1","n2"}},
                {"material","m"},{"section","s"}};
            if(complete && kind=="beam")row.insert("local_y",A{0,1,0});
            if(complete && (kind=="cable"||kind=="truss"))row.insert("pretension",0);
            submit("elements",row);
        }
        finish("elements",4);
    }
    O create() {
        finish("supports",0);finish("load_cases",0);finish("loads",0);finish("review",0);
        O model;const auto result=w.prepareProject(&model);
        check(result.value("ok").toBool(),"defaulted model passes real preparation");return model;
    }
};
bool near(double a,double b) {return std::abs(a-b)<=std::max(1e-14,std::abs(b)*1e-10);}
int main(int argc,char**argv) {
    QCoreApplication app(argc,argv);
    {
        Fixture f;check(f.w.snapshot().value("stage")=="elements","geometry precedes material and section stages");
        check(!f.w.execute({{"action","use_defaults"},{"note","missing geometry"}}).value("ok").toBool(),"defaults cannot fabricate geometry");
        f.geometry();auto context=call(f.w,{{"action","context"}});
        check(context.value("stage")=="materials"&&context.value("requirementsByElementType").toArray().size()==4,"parameter requirements derive from four actual element types");
        f.submit("materials",{{"id","m"},{"context","u"},{"E",200000},{"nu",.27}});f.finish("materials",1);
        context=call(f.w,{{"action","context"}});
        check(QJsonDocument(context).toJson().contains("thickness")&&QJsonDocument(context).toJson().contains("Iy"),"membranes request thickness and beams request inertia");
        f.submit("sections",{{"id","s"},{"context","u"},{"area",100}});f.finish("sections",1);
        const auto model=f.create();const auto beam=model.value("beamElements").toArray().first().toObject();
        check(near(beam.value("elasticModulus").toDouble(),2e11)&&near(beam.value("area").toDouble(),1e-4),"known source parameters retain correct dimensional conversion");
        check(near(beam.value("poissonRatio").toDouble(),.27)&&near(beam.value("inertiaY").toDouble(),1e-8),"known poisson ratio preserved and missing inertia uses SI default exactly once");
        check(beam.value("localYHint").toArray()!=A{0,0,1},"default beam axis cannot be parallel to vertical beam");
        check(model.value("elements").toArray().size()==3&&model.value("generalizedNodes").toArray().size()==3,"all source geometry preserved");
        for(const auto& value:model.value("elements").toArray()) {
            const auto row=value.toObject();
            if(row.value("family")=="membrane")check(near(row.value("thickness").toDouble(),.001),"membrane default thickness is SI even for mm input");
            else check(near(row.value("restLength").toDouble(),1)&&row.value("forceValue").toDouble()==0,"line default means zero initial force and geometric rest length");
        }
        check(model.value("importAudit").toObject().value("defaultedElementCount")==4,"report counts unique affected elements");
        bool beamGroup=false,lineGroup=false;
        for(const auto& value:model.value("elementGroups").toArray()) {
            auto group=value.toObject();beamGroup|=group.value("objectType")=="beam";lineGroup|=group.value("objectType")=="element";
            check(group.value("name").toString().contains(QStringLiteral("待核对"))&&!group.value("memberIds").toArray().isEmpty(),"default groups expose affected members and values");
        }
        check(beamGroup&&lineGroup,"persistent groups distinguish native beam and line namespaces");
        call(f.w,{{"action","rewind"},{"stage","materials"}});
        check(call(f.w,{{"action","inspect"},{"stage","elements"}}).value("total")==4,"redoing material discovery preserves geometry");
    }
    {
        Fixture f;f.geometry();Task task;task.observeWorkflow("start",true,{},f.w.snapshot());
        int defaults=0;
        for(int i=0;i<30&&f.w.snapshot().value("stage")!="supports";++i) {
            const auto found=call(f.w,{{"action","locate"},{"texts",A{"NO_PROPERTY"}},{"first",1+i%3}});
            task.observeWorkflow("locate",true,found,f.w.snapshot());
            if(task.next(i)!=D::Recover)continue;
            const auto request=task.recoveryRequest();
            check(request.value("action")!="ask","missing parameter recovery does not demand user input");
            if(request.value("action")=="use_defaults")++defaults;
            const auto response=call(f.w,request);
            task.observeWorkflow(request.value("action").toString(),true,response,f.w.snapshot());
        }
        check(defaults==2&&f.w.snapshot().value("stage")=="supports","unsuccessful parameter searches automatically advance both stages with defaults");
        auto model=f.create();
        check(near(model.value("beamElements").toArray()[0].toObject().value("elasticModulus").toDouble(),2.06e11),"missing beam material uses CGCS placeholder");
        for(const auto& value:model.value("elements").toArray())if(value.toObject().value("family")=="membrane")
            check(near(value.toObject().value("elasticModulus").toDouble(),1e9),"membrane uses its own native default profile");
    }
    {
        Fixture f;f.geometry(true);
        const O bad{{"id","bad"},{"context","u"},{"E",-1},{"evidence",A{O{{"file","1"},{"first",1},{"last",1}}}}};
        check(!f.w.execute({{"action","submit"},{"stage","materials"},{"records",A{bad}}}).value("ok").toBool(),"invalid supplied values cannot be silently defaulted");
        f.submit("materials",{{"id","m"},{"context","u"},{"E",200000},{"nu",.3},{"density",7850}});f.finish("materials",1);
        f.submit("sections",{{"id","s"},{"context","u"},{"area",100},{"Iy",10000},{"Iz",20000},{"J",30000},{"thickness",2}});f.finish("sections",1);
        const auto model=f.create();
        check(model.value("elementGroups").toArray().isEmpty()&&model.value("importAudit").toObject().value("defaultedElementCount")==0,"fully sourced model is not marked as defaulted");
    }
    std::cout<<"PASS "<<checks<<" geometry-first/default-property checks"<<std::endl;
}
