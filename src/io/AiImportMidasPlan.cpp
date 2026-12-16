#include "io/AiImportWorkflow.h"
#include "io/AiImportProperties.h"
#include <QJsonDocument>
#include <QRegularExpression>
#include <cmath>

namespace gt::io {
namespace {
using O=QJsonObject; using A=QJsonArray;
O response(bool ok,const QString& message,const O& data={}) {return {{"ok",ok},{"message",message},{"data",data}};}
struct Block {QString name;int first=0,last=0;QList<int> rows;};
QString code(QString value) {return value.section(';',0,0).trimmed();}
QStringList cells(const QString& value) {auto out=code(value).split(',');for(auto& v:out)v=v.trimmed();return out;}
O column(int i,const char* type) {return {{"column",i},{"type",type}};}
O constant(const QJsonValue& v) {return {{"constant",v}};}
}

QJsonObject AiImportWorkflow::knownFormatPlan() const {
    const auto unsupported=[](const QString& reason) {return response(false,QStringLiteral("已知格式快速通道未采用：")+reason,
        {{"needsAi",true},{"reason",reason}});};
    // A native reader is not blindly called: its defaults/unsupported cards
    // must not bypass the common source evidence, unit and completeness checks.
    if (propertiesOnly_ || sources_.size()!=1 || !sources_[0].problem.isEmpty() || stage_!=0)
        return unsupported(QStringLiteral("当前仅对单一、尚未提取的完整 MIDAS 文本使用快速通道。"));
    const auto& source=sources_[0];
    QMap<QString,Block> blocks; Block current;
    for(int i=0;i<source.lines.size();++i) {
        const auto text=code(source.lines[i]);
        if(text.startsWith('*')) {
            if(!current.name.isEmpty()){current.last=i;blocks.insert(current.name,current);}
            const auto name=text.mid(1).trimmed().toUpper();
            if(blocks.contains(name)||current.name==name)return unsupported(QStringLiteral("存在重复卡片或多套模型声明，需要核对。"));
            current={name,i+1,static_cast<int>(source.lines.size()),{}};
        } else if(!text.isEmpty()) {
            if(current.name.isEmpty())return unsupported(QStringLiteral("发现未归属卡片的内容。"));
            current.rows.append(i+1);
        }
    }
    if(!current.name.isEmpty())blocks.insert(current.name,current);
    if(!blocks.contains("VERSION")||!blocks.contains("UNIT")||!blocks.contains("NODE")||!blocks.contains("ELEMENT")||!blocks.contains("ENDDATA"))
        return unsupported(QStringLiteral("缺少完整的 MIDAS 卡片标志。"));
    const QStringList allowed{"VERSION","UNIT","STRUCTYPE","REBAR-MATL-CODE","NODE","ELEMENT","GROUP","MATERIAL","MATL-COLOR","SECTION","SECT-COLOR","DGN-SECT","DGN-MATL","ENDDATA"};
    for(const auto& block:blocks)
        if(!allowed.contains(block.name))return unsupported(QStringLiteral("卡片 *%1 需要通用导入解释，不能忽略。").arg(block.name));
    if(blocks.value("UNIT").rows.size()!=1 || blocks.value("ENDDATA").rows.size()!=0)
        return unsupported(QStringLiteral("单位或文件结束声明异常。"));
    const int unitLine=blocks.value("UNIT").rows[0];const auto units=cells(source.lines[unitLine-1]);
    const QMap<QString,QString> lengths{{"M","m"},{"MM","mm"},{"CM","cm"},{"FT","ft"},{"IN","in"}};
    const QMap<QString,double> forces{{"N",1},{"KN",1000},{"MN",1e6},{"TONF",9806.65},{"TF",9806.65},{"KGF",9.80665}};
    if(units.size()!=4||!lengths.contains(units[1])||!forces.contains(units[0]))return unsupported(QStringLiteral("单位系统尚未由快速通道验证。"));
    if(blocks.contains("STRUCTYPE")) {
        if(blocks.value("STRUCTYPE").rows.size()!=1)return unsupported(QStringLiteral("结构类型声明不唯一。"));
        const auto row=cells(source.lines[blocks.value("STRUCTYPE").rows[0]-1]);
        if(row.size()!=10 || row[0]!="0" || row[3]!="NO" || row[4]!="NO" || row[7]!="NO" || row[8]!="NO" || row[9]!="NO")
            return unsupported(QStringLiteral("结构类型、偏置、自重或自动轴线设置需要单独核对。"));
    }
    const auto evidence=[](int first,int last){return A{O{{"file","1"},{"first",first},{"last",last}}};};
    const auto record=[&](const QString& id,int line){return O{{"id",id},{"context","mgt_units"},{"evidence",evidence(line,line)}};};
    A materialRecords,sectionRecords,derived;
    for(int line:blocks.value("MATERIAL").rows) {
        const auto row=cells(source.lines[line-1]);
        if(row.size()!=15 || !QStringList{"STEEL","CONC","ALUMINUM","USER"}.contains(row[1]) || row[9]!="1" || (row[13]!="NO" && row[13]!="YES"))
            return unsupported(QStringLiteral("材料不是已验证的数据库引用卡，需解释启用字段和密度单位。"));
        auto r=record(row[0],line);r.insert("name",row[2]);
        if(row[13]=="YES") {bool ok=false;double e=row[14].toDouble(&ok);if(!ok||!std::isfinite(e)||e<=0)return unsupported(QStringLiteral("显式弹性模量无效。"));r.insert("E",e);}
        // USEELAST=NO means the trailing backup number is inactive.
        materialRecords.append(r);
    }
    for(int line:blocks.value("SECTION").rows) {
        const auto row=cells(source.lines[line-1]);
        if(row.size()<16 || row[1]!="DBUSER" || row[3]!="CC" || row[12]!="P" || row[11]!="NO")
            return unsupported(QStringLiteral("非圆管、变截面或偏置截面需要单独核对。"));
        for(int j=4;j<=9;++j)if(row[j]!="0")return unsupported(QStringLiteral("截面含非零偏置或参考轴设置。"));
        auto r=record(row[0],line);r.insert("name",row[2]);
        if(row[13]=="2") {
            bool a=false,b=false;double d=row[14].toDouble(&a),t=row[15].toDouble(&b);QString error;
            const O geometry{{"shape","pipe"},{"diameter",d},{"thickness",t}};
            importSectionProperties(geometry,&error);
            if(!a||!b||!error.isEmpty())return unsupported(QStringLiteral("圆管显式尺寸无效。"));
            for(int j=16;j<row.size();++j)if(row[j]!="0"&&!row[j].isEmpty())return unsupported(QStringLiteral("圆管包含额外尺寸或连接设置。"));
            r.insert("geometry",geometry);derived.append(r);
        }else if(row[13]=="1" && row.size()==16) sectionRecords.append(r);
        else return unsupported(QStringLiteral("截面数据库/尺寸声明未覆盖。"));
    }
    for(int line:blocks.value("NODE").rows)if(cells(source.lines[line-1]).size()!=4)return unsupported(QStringLiteral("节点字段数量变化。"));
    for(int line:blocks.value("ELEMENT").rows) {
        const auto row=cells(source.lines[line-1]);
        if(row.size()!=8 || row[1]!="BEAM" || row[6]!="0" || row[7]!="0")
            return unsupported(QStringLiteral("单元类型、局部轴转角或子类型需要单独核对。"));
    }
    if(blocks.value("NODE").rows.isEmpty()||blocks.value("ELEMENT").rows.isEmpty())return unsupported(QStringLiteral("几何记录为空。"));
    // Build a declarative plan executed by the exact same generic validators.
    A steps;
    const auto submit=[&](const char* stage,const A& records){if(!records.isEmpty())steps.append(O{{"action","submit"},{"stage",stage},{"records",records}});};
    const auto finish=[&](const char* stage,int count,const QString& note){steps.append(O{{"action","finish"},{"stage",stage},{"expected_count",count},{"note",note}});};
    submit("sources",A{O{{"id","1"},{"disposition","use"},{"reason","已完整识别 MIDAS 卡片清单；未知卡片不进入快速通道。"}}});
    finish("sources",1,QStringLiteral("单一 MIDAS 文本快照，完整卡片清单已核对。"));
    // Read small metadata blocks locally; table bodies are covered by map_table.
    // This does not send their content to the language model.
    for(const auto& block:blocks) {
        if(block.name=="NODE"||block.name=="ELEMENT") {
            const int first=block.rows.first();
            for(int i=block.first;i<first;i+=5)steps.append(O{{"action","read"},{"file","1"},{"first",i},{"count",qMin(5,first-i)}});
        } else {
            for(int i=block.first;i<=block.last;i+=5)steps.append(O{{"action","read"},{"file","1"},{"first",i},{"count",qMin(5,block.last-i+1)}});
        }
    }
    if(blocks.value("VERSION").first>1)steps.append(O{{"action","classify_block"},{"file","1"},{"first",1},{"last",blocks.value("VERSION").first-1},
        {"rule","comments"},{"prefix",";"},{"reason","本地校验文件前导空白和分号注释。"}});
    submit("units",A{O{{"id","mgt_units"},{"length",lengths.value(units[1])},{"force",units[0]},{"mass","unspecified"},{"coordinates","global_cartesian"},{"evidence",evidence(unitLine,unitLine)}}});
    finish("units",1,QStringLiteral("按 *UNIT 解析；未使用的质量单位保持 unspecified。"));
    const auto map=[&](const QString& card,const char* stage,const O& fields) {
        const auto b=blocks.value(card);
        steps.append(O{{"action","map_table"},{"stage",stage},{"file","1"},{"first",b.rows.first()},{"last",b.last},{"delimiter",","},{"comment_prefix",";"},{"fields",fields}});
        finish(stage,b.rows.size(),QStringLiteral("已本地检查整个卡片，实际数据行数 %1。").arg(b.rows.size()));
    };
    map("NODE","nodes",{{"id",column(0,"string")},{"context",constant("mgt_units")},{"xyz",A{column(1,"number"),column(2,"number"),column(3,"number")}}});
    map("ELEMENT","elements",{{"id",column(0,"string")},{"context",constant("mgt_units")},{"kind",constant("beam")},{"nodes",A{column(4,"string"),column(5,"string")}},{"material",column(2,"string")},{"section",column(3,"string")}});
    submit("materials",materialRecords);finish("materials",materialRecords.size(),QStringLiteral("保留数据库名称；仅 USEELAST=YES 提取 E，其余缺项标记默认。"));
    submit("sections",sectionRecords);
    if(!derived.isEmpty())steps.append(O{{"action","derive_sections"},{"records",derived}});
    finish("sections",sectionRecords.size()+derived.size(),QStringLiteral("显式圆管尺寸本地计算，未展开的数据库截面保留名称并标记缺项。"));
    for(const auto* stage:{"supports","load_cases","loads"})finish(stage,0,QStringLiteral("已遍历完整卡片清单：不存在相应定义，未知卡片会阻止快速通道。"));
    steps.append(O{{"action","audit"}});
    submit("review",A{O{{"id","mgt_review"},{"severity","warning"},{"message","节点与梁连接已校验。材料/数据库截面缺项及梁局部轴保留待核对；GROUP、颜色及 DGN 设计校核设置未转换为分析参数。"},{"evidence",evidence(unitLine,unitLine)}}});
    finish("review",1,QStringLiteral("卡片完整性、几何、引用和单位采用共同校验器检查；默认属性保留待核对。"));
    const O plan{{"id","midas-v1-"+source.hash},{"steps",steps}};
    return response(true,QStringLiteral("已生成经过范围检查的 MIDAS 本地提取计划。"),{{"format","midas-mgt"},{"nodes",blocks.value("NODE").rows.size()},
        {"elements",blocks.value("ELEMENT").rows.size()},{"plan",plan}});
}
}
