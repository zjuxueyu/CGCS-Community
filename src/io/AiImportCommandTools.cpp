#include "io/AiImportCommandTools.h"
#include "io/AiImportWorkflow.h"
#include <QJsonArray>
#include <QJsonDocument>
#include <QFileInfo>
#include <QDir>
#include <QRegularExpression>
#include <cmath>
#include <algorithm>
#include <limits>

namespace gt::io {
namespace {
class Arithmetic {
    QString text;int pos=0,depth=0;const ImportScalars& values;ImportScalar result;
    void spaces(){while(pos<text.size()&&text[pos].isSpace())++pos;}
    bool take(QChar ch){spaces();if(pos<text.size()&&text[pos]==ch){++pos;return true;}return false;}
    void fail(const QString& error){if(result.error.isEmpty())result.error=error;}
    double primary(){
        spaces();if(++depth>32){fail(QStringLiteral("表达式嵌套超过上限。"));--depth;return 0;}
        double value=0;
        if(take('(')){value=sum();if(!take(')'))fail(QStringLiteral("表达式括号不匹配。"));}
        else if(pos<text.size()&&(text[pos].isDigit()||text[pos]=='.')){
            static const QRegularExpression number(QStringLiteral(R"((?:\d+(?:\.\d*)?|\.\d+)(?:[eEdD][+-]?\d+)?)"));
            const auto match=number.match(text,pos,QRegularExpression::NormalMatch,QRegularExpression::AnchorAtOffsetMatchOption);
            if(!match.hasMatch()){fail(QStringLiteral("数值无效。"));++pos;}
            else {auto word=match.captured();pos+=word.size();word.replace('D','E').replace('d','e');bool ok=false;value=word.toDouble(&ok);if(!ok)fail(QStringLiteral("数值无效。"));}
        }else if(pos<text.size()&&(text[pos].isLetter()||text[pos]=='_')){
            const int start=pos++;while(pos<text.size()&&(text[pos].isLetterOrNumber()||text[pos]=='_'))++pos;
            const auto name=text.mid(start,pos-start).toUpper();
            if(!values.contains(name))fail(QStringLiteral("变量未确定：")+name);
            else {const auto item=values.value(name);value=item.value;result.lines.unite(item.lines);if(!item.error.isEmpty())fail(item.error);}
        }else{fail(QStringLiteral("仅支持标量数值、变量、括号和算术运算，不能执行函数、数组或代码。"));if(pos<text.size())++pos;}
        --depth;return value;
    }
    double power(){double value=primary();spaces();if(text.mid(pos,2)=="**") {pos+=2;if(++depth>32){fail(QStringLiteral("表达式嵌套超过上限。"));--depth;return 0;}value=std::pow(value,unary());--depth;}return value;}
    double unary(){spaces();if(pos<text.size()&&(text[pos]=='+'||text[pos]=='-')){const bool minus=text[pos++]=='-';if(++depth>32){fail(QStringLiteral("表达式嵌套超过上限。"));--depth;return 0;}const double value=unary();--depth;return minus?-value:value;}return power();}
    double product(){double value=unary();while(result.error.isEmpty()){spaces();if(pos>=text.size())break;const auto op=text[pos];if(op!='*'&&op!='/')break;++pos;const double rhs=unary();if(op=='/'&&rhs==0){fail(QStringLiteral("表达式除以零。"));return 0;}value=op=='*'?value*rhs:value/rhs;if(!std::isfinite(value))fail(QStringLiteral("表达式数值溢出。"));}return value;}
    double sum(){double value=product();while(result.error.isEmpty()){spaces();if(pos>=text.size()||(text[pos]!='+'&&text[pos]!='-'))break;const auto op=text[pos++];const double rhs=product();value=op=='+'?value+rhs:value-rhs;}return value;}
public:
    Arithmetic(const QString& expression,const ImportScalars& variables):text(expression),values(variables){}
    ImportScalar run(){if(text.size()>4096){result.error=QStringLiteral("表达式超过 4096 字符。");return result;}result.value=sum();spaces();if(pos!=text.size())fail(QStringLiteral("表达式包含未解释内容：")+text.mid(pos,80));if(!std::isfinite(result.value))fail(QStringLiteral("表达式数值溢出。"));return result;}
};
QJsonObject reply(bool ok,const QString& message,const QJsonObject& data={}) {return {{"ok",ok},{"message",message},{"data",data}};}
}

ImportScalar evaluateImportScalar(const QString& expression,const ImportScalars& scalars){return Arithmetic(expression,scalars).run();}
bool importControlFlow(const QString& command){return (command.startsWith('*')&&command!="*SET") || QStringList{"/INPUT","CDREAD","RESUME"}.contains(command);}
void observeImportAssignment(const ImportCommand& command,ImportScalars* scalars){
    if(command.command=="/CLEAR"){scalars->clear();return;}
    if(command.command!="="&&command.command!="*SET")return;
    if(command.cells.size()<2)return;
    const auto name=command.cells[1].trimmed().toUpper();
    static const QRegularExpression identifier(QStringLiteral("^[A-Z_][A-Z0-9_]*$"));
    if(!identifier.match(name).hasMatch())return;
    if(scalars->size()>=4096&&!scalars->contains(name))return;
    auto value=command.cells.size()==3?evaluateImportScalar(command.cells[2],*scalars):ImportScalar{0,{},QStringLiteral("该赋值不是受支持的标量表达式。")};
    value.lines.insert(command.line);
    if(value.lines.size()>128){value.lines.clear();value.error=QStringLiteral("标量依赖超过128行，需拆分并核对表达式。");}
    scalars->insert(name,value); // Failed reassignment invalidates the old value.
}
QVector<ImportCommand> parseImportCommands(const QStringList& lines,int last,QString* error){
    QVector<ImportCommand> out;
    for(int line=0;line<last;++line){
        QStringList cells;QString cell;QChar quote;int parentheses=0,statement=0;
        const auto flush=[&](){
            cells.append(cell.trimmed());cell.clear();if(cells.size()==1&&cells[0].isEmpty()){cells.clear();return;}
            ImportCommand command{line+1,++statement,cells[0].toUpper(),cells};
            const int equal=cells[0].indexOf('=');
            if(cells.size()==1&&equal>0){command.command="=";command.cells={"=",cells[0].left(equal).trimmed(),cells[0].mid(equal+1).trimmed()};}
            out.append(command);cells.clear();
        };
        const auto& text=lines[line];
        if(text.size()>1024*1024){*error=QStringLiteral("命令行过长，需先定位数据块而非按命令解析。行 %1").arg(line+1);return {};}
        for(int i=0;i<text.size();++i){const auto ch=text[i];
            if(!quote.isNull()){
                cell+=ch;if(ch==quote){if(i+1<text.size()&&text[i+1]==quote)cell+=text[++i];else quote=QChar();}continue;
            }
            if(ch=='\''||ch=='"'){quote=ch;cell+=ch;continue;}
            if(ch=='!')break;
            if(ch=='(')++parentheses;else if(ch==')')--parentheses;
            if(parentheses<0){*error=QStringLiteral("命令括号不匹配，行 %1").arg(line+1);return {};}
            if(parentheses==0&&ch==','){cells.append(cell.trimmed());cell.clear();}
            else if(parentheses==0&&ch=='$')flush();else cell+=ch;
        }
        if(!quote.isNull()||parentheses){*error=QStringLiteral("命令引号或括号不完整，行 %1；需检查续行/数据块。").arg(line+1);return {};}
        flush();
        if(out.size()>250000){*error=QStringLiteral("命令数量超过 250000。");return {};}
    }
    return out;
}

QJsonObject AiImportWorkflow::commandIndex(const QJsonObject& request){
    const auto integer=[](const QJsonValue& value,int* output) {
        if(value.isDouble()) {
            const double number=value.toDouble();
            if(std::isfinite(number)&&number>=0&&number<=std::numeric_limits<int>::max()&&std::floor(number)==number) {
                *output=static_cast<int>(number);return true;
            }
        }else if(value.isString()) {
            bool ok=false;const int number=value.toString().trimmed().toInt(&ok);
            if(ok&&number>=0){*output=number;return true;}
        }
        return false;
    };
    const auto invalid=[&](const char* field,const QString& expected) {
        auto received=request.value(field);
        if(received.isString())received=received.toString().left(160);
        else if(received.isArray()||received.isObject())received=QStringLiteral("[非标量参数]");
        const auto display=QString::fromUtf8(QJsonDocument(QJsonArray{received}).toJson(QJsonDocument::Compact));
        return reply(false,QStringLiteral("command_index 参数 %1=%2 无效；%3").arg(QLatin1String(field),display.mid(1,display.size()-2),expected),
            {{"errorCode","invalid_arguments"},{"parameter",field},{"received",received},{"expected",expected},
             {"statusCall",QJsonObject{{"action","status"}}},
             {"schema",QJsonObject{{"file","清单文件ID，整数或整数字符串，从1起"},
                 {"command","可选的完整命令名字符串，最多200字符，按字面忽略大小写过滤"},
                 {"offset","过滤后命令的0起条目偏移，默认0；不是文件行号；nextOffset=-1表示结束，不能用作下一页"},
                 {"limit","正整数，默认20；超过50按50分页；翻页直接使用 nextCall，空对象表示结束"}}}});
    };
    QJsonArray adjustments;
    const auto adjusted=[&](const char* field,const QJsonValue& value) {
        if(request.contains(field)&&request.value(field)!=value)adjustments.append(QJsonObject{{"parameter",field},{"effective",value}});
    };
    int fileId=0,offset=0,limit=20;
    if(!integer(request.value("file"),&fileId)||fileId<1||fileId>sources_.size())
        return invalid("file",QStringLiteral("file 必须为所选资料清单中的文件ID（1 至 %1）；先查看 status 获取ID。").arg(sources_.size()));
    const int file=fileId-1;adjusted("file",QString::number(fileId));
    if(request.contains("offset")&&!integer(request.value("offset"),&offset))
        return invalid("offset",QStringLiteral("offset 必须是从0开始的非负整数条目偏移；nextOffset=-1 或 nextCall为空表示已查完，应停止翻页。"));
    adjusted("offset",offset);
    if(request.contains("limit")&&(!integer(request.value("limit"),&limit)||limit<1))
        return invalid("limit",QStringLiteral("limit 必须为正整数，默认20；超过50会自动按50分页。"));
    limit=std::min(limit,50);adjusted("limit",limit);
    if(request.contains("command")&&(!request.value("command").isString()||request.value("command").toString().size()>200))
        return invalid("command",QStringLiteral("command 必须是最多200字符的完整命令名字符串；省略或空字符串表示不过滤。"));
    const auto filter=request.value("command").toString().trimmed().toUpper();
    if(!sources_[file].problem.isEmpty())return reply(false,sources_[file].problem);
    const auto& source=sources_[file];QString error;const auto commands=parseImportCommands(source.lines,source.lines.size(),&error);
    if(!error.isEmpty())return reply(false,error);
    QMap<QString,QJsonObject> counts;QJsonArray entries,dependencies,barriers;int matches=0,next=-1,bytes=0,firstSolve=0,firstSolution=0,dependencyCount=0,barrierCount=0;
    for(const auto& command:commands){
        if(cancelled_->load())return reply(false,QStringLiteral("命令索引已取消。"),{{"stopReason","cancelled"}});
        if(command.command=="SOLVE"&&!firstSolve)firstSolve=command.line;
        if(command.command=="/SOLU"&&!firstSolution)firstSolution=command.line;
        auto count=counts.value(command.command,QJsonObject{{"command",command.command.left(80)},{"count",0},{"first",command.line}});
        count.insert("count",count.value("count").toInt()+1);count.insert("last",command.line);counts.insert(command.command,count);
        if(importControlFlow(command.command)||QStringList{"LMESH","AMESH","VMESH","SOLVE","UPCOORD","UPGEOM","NBLOCK","EBLOCK"}.contains(command.command)) {
            ++barrierCount;if(barriers.size()<12)barriers.append(QJsonObject{{"line",command.line},{"command",command.command.left(80)}});
        }
        if(QStringList{"/INPUT","*USE","*VREAD","*TREAD","CDREAD","RESUME"}.contains(command.command)) {
            ++dependencyCount;
            if(dependencies.size()<4){
            const int argument=command.command=="*VREAD"||command.command=="*TREAD"||command.command=="CDREAD"?2:1;
            auto path=command.cells.value(argument);if(path.size()>1&&((path.front()=='\''&&path.back()=='\'')||(path.front()=='"'&&path.back()=='"')))path=path.mid(1,path.size()-2);
            auto ext=command.command=="*USE"?QString():command.cells.value(argument+1);
            if(ext.size()>1&&((ext.front()=='\''&&ext.back()=='\'')||(ext.front()=='"'&&ext.back()=='"')))ext=ext.mid(1,ext.size()-2);
            if(!ext.isEmpty()&&QFileInfo(path).suffix().compare(ext,Qt::CaseInsensitive)!=0)path+='.'+ext;
            path.replace('\\','/');const auto base=QFileInfo(path).fileName();QJsonArray candidates;
            for(int i=0;i<sources_.size()&&candidates.size()<3;++i)if(!base.isEmpty()&&(QFileInfo(sources_[i].path).fileName().compare(base,Qt::CaseInsensitive)==0
                || (QFileInfo(base).suffix().isEmpty()&&QFileInfo(sources_[i].path).completeBaseName().compare(base,Qt::CaseInsensitive)==0)))
                candidates.append(QJsonObject{{"file",QString::number(i+1)},{"path",sources_[i].path.left(240)}});
            dependencies.append(QJsonObject{{"line",command.line},{"reference",path.left(240)},{"candidates",candidates},{"requiresBinding",true}});
            }
        }
        if(filter.isEmpty()||filter==command.command){
            const int index=matches++;
            if(index<offset)continue;
            QJsonArray arguments;bool truncated=command.command.size()>80||command.cells.size()>13;
            for(int i=1;i<command.cells.size()&&i<=12;++i){arguments.append(command.cells[i].left(100));truncated|=command.cells[i].size()>100;}
            QJsonObject entry{{"index",index},{"line",command.line},{"statement",command.statement},{"command",command.command.left(80)},{"arguments",arguments},{"truncated",truncated}};
            const int size=QJsonDocument(entry).toJson(QJsonDocument::Compact).size();
            if(next<0&&entries.size()<limit&&(entries.isEmpty()||bytes+size<=4000)){entries.append(entry);bytes+=size;}else if(next<0)next=index;
        }
    }
    if(offset>matches)return invalid("offset",QStringLiteral("当前过滤条件共 %1 条命令，offset 的有效范围是 0 至 %1；它不是文件行号。直接使用 nextCall 翻页，空对象表示结束。").arg(matches));
    QJsonArray histogram;for(const auto& count:counts){if(histogram.size()==40)break;histogram.append(count);}
    QJsonObject data{{"file",QString::number(file+1)},{"totalCommands",commands.size()},{"matches",matches},{"entries",entries},{"nextOffset",next},
         {"offset",offset},{"limit",limit},{"adjustments",adjustments},
         {"histogram",histogram},{"histogramTruncated",counts.size()>histogram.size()},{"dependencies",dependencies},{"dependenciesTruncated",dependencyCount>dependencies.size()},
         {"requiresInterpretation",barriers},{"interpretationTruncated",barrierCount>barriers.size()},{"readCoverageAdded",false},
         {"firstSolveLine",firstSolve},{"firstSolutionLine",firstSolution}};
    const auto continuation=[&]() {
        QJsonObject nextCall;
        if(next>=0) {
            nextCall={{"action","command_index"},{"file",QString::number(fileId)},{"offset",next},{"limit",limit}};
            if(!filter.isEmpty())nextCall.insert("command",filter);
        }
        data.insert("nextCall",nextCall);data.insert("hasMore",next>=0);data.insert("nextOffset",next);
    };
    continuation();
    while(QJsonDocument(data).toJson(QJsonDocument::Compact).size()>7600) {
        if(histogram.size()>1){histogram.removeLast();data.insert("histogram",histogram);data.insert("histogramTruncated",true);}
        else if(dependencies.size()>0){dependencies.removeLast();data.insert("dependencies",dependencies);data.insert("dependenciesTruncated",true);}
        else if(entries.size()>1){next=entries.last().toObject().value("index").toInt();entries.removeLast();data.insert("entries",entries);continuation();}
        else break;
    }
    return reply(true,QStringLiteral("已索引源命令，未执行命令、未生成模型；节点和单元含义仍由 AI 判断。"),data);
}

QJsonObject AiImportWorkflow::evaluateExpressions(const QJsonObject& request){
    const int file=request.value("file").toString().toInt()-1;
    if(file<0||file>=sources_.size()||!sources_[file].problem.isEmpty())return reply(false,QStringLiteral("file 无效或不可读取。"));
    const auto& source=sources_[file];const int before=request.value("before").toInt(source.lines.size()+1);
    const auto expressions=request.value("expressions").toArray();
    if(before<1||before>source.lines.size()+1||expressions.isEmpty()||expressions.size()>30)return reply(false,QStringLiteral("before 为使用表达式的行号，expressions 为 1..30 个字符串。"));
    QString error;const auto commands=parseImportCommands(source.lines,before-1,&error);if(!error.isEmpty())return reply(false,error);
    ImportScalars scalars;QString uncertainty;
    for(const auto& command:commands){
        if(importControlFlow(command.command))uncertainty=QStringLiteral("第 %1 行 %2 改变控制流或引入外部数据，不能把它当顺序标量赋值执行。").arg(command.line).arg(command.command);
        observeImportAssignment(command,&scalars);
    }
    if(!uncertainty.isEmpty())return reply(false,uncertainty,{{"needsInterpretation",true}});
    QJsonArray values;QSet<int> dependencyLines;
    for(const auto& expression:expressions){
        if(!expression.isString())return reply(false,QStringLiteral("expressions 必须为字符串数组。"));
        const auto value=evaluateImportScalar(expression.toString(),scalars);if(!value.error.isEmpty())return reply(false,value.error);
        dependencyLines.unite(value.lines);
        QJsonArray evidence;auto lines=value.lines.values();std::sort(lines.begin(),lines.end());
        for(int line:lines)evidence.append(QJsonObject{{"file",QString::number(file+1)},{"first",line},{"last",line}});
        values.append(QJsonObject{{"expression",expression},{"value",value.value},{"evidence",evidence}});
        if(QJsonDocument(values).toJson(QJsonDocument::Compact).size()>6500)return reply(false,QStringLiteral("表达式结果或依赖较多，请减少 expressions 数量，或直接用 map_commands 本地计算并保留证据。"));
    }
    for(int line:dependencyLines)markRead(sources_[file],line,0,source.lines[line-1].size());
    return reply(true,QStringLiteral("已按指定行之前的标量赋值计算并核对依赖原文；未执行源命令。"),{{"before",before},{"values",values},{"readCoverageAdded",!dependencyLines.isEmpty()}});
}
}
