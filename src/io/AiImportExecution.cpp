#include "io/AiImportWorkflow.h"
#include "io/AiImportProperties.h"
#include "io/AiImportCommandTools.h"
#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QSaveFile>
#include <cmath>
#include <algorithm>

namespace gt::io {
namespace {
using O = QJsonObject;
using A = QJsonArray;
O answer(bool ok, const QString& message, const O& data = {}) {
    return {{"ok",ok},{"message",message},{"data",data}};
}
QString digest(const O& object) {
    return QString::fromLatin1(QCryptographicHash::hash(QJsonDocument(object).toJson(QJsonDocument::Compact),QCryptographicHash::Sha256).toHex());
}
const QStringList stages{"sources","units","nodes","elements","materials","sections","supports","load_cases","loads","review"};
bool whole(const QJsonValue& v, int min, int max) {
    return v.isDouble() && std::isfinite(v.toDouble()) && v.toDouble() >= min && v.toDouble() <= max && std::floor(v.toDouble()) == v.toDouble();
}
}

bool AiImportWorkflow::lineResolved(const Source& source, int line) const {
    if (source.readLines.contains(line)) return true;
    for (const auto& value : source.resolvedBlocks) {
        const auto block = value.toObject();
        if (line >= block.value("first").toInt() && line <= block.value("last").toInt()) return true;
    }
    return false;
}

QJsonObject AiImportWorkflow::classifyBlock(const O& request) {
    bool ok = false;
    const int id = request.value("file").toString().toInt(&ok);
    if (!ok || id < 1 || id > sources_.size()) return answer(false,QStringLiteral("资料块 file 无效。"));
    auto& source = sources_[id-1];
    if (!whole(request.value("first"),1,source.lines.size()) || !whole(request.value("last"),1,source.lines.size()))
        return answer(false,QStringLiteral("资料块范围无效。"));
    const int first=request.value("first").toInt(), last=request.value("last").toInt();
    if (last < first || !source.problem.isEmpty()) return answer(false,QStringLiteral("资料块范围或解码状态无效。"));
    const auto rule=request.value("rule").toString();
    const auto reason=request.value("reason").toString().trimmed();
    if (reason.isEmpty()) return answer(false,QStringLiteral("必须说明资料块的处理依据。"));
    if (rule == "comments") {
        const auto prefix=request.value("prefix").toString();
        if (prefix != ";" && prefix != "#" && prefix != "//") return answer(false,QStringLiteral("注释前缀只能是 ;、#、//。"));
        for (int i=first-1;i<last;++i) {
            const auto text=source.lines[i].trimmed();
            if (!text.isEmpty() && !text.startsWith(prefix)) return answer(false,QStringLiteral("该块包含非注释数据，不能整块略过。"));
        }
    } else if(rule=="after_first_solve") {
        // The modelling import contract deliberately stops before solving.
        // Validate the boundary rather than trusting an arbitrary ignored range.
        QString error;const auto commands=parseImportCommands(source.lines,source.lines.size(),&error);
        if(!error.isEmpty())return answer(false,error);
        int boundary=0;
        for(const auto& command:commands) {
            if(importControlFlow(command.command))return answer(false,QStringLiteral("求解边界之前含宏或控制流，需要先核对实际建模结束位置。"));
            if(command.command=="SOLVE"){boundary=command.line;break;}
        }
        if(!boundary||first!=boundary||last!=source.lines.size())return answer(false,QStringLiteral("仅能排除首个 SOLVE 起至文件末尾的求解/后处理区间；建模部分不能用此规则忽略。"));
        for(const auto& command:commands)if(command.line==boundary&&(command.command!="SOLVE"||command.statement!=1))
            return answer(false,QStringLiteral("SOLVE 与其他命令位于同一行，需分段核对，不能整行排除。"));
    } else if (rule == "confirmed_exclusion") {
        const auto confirmation=request.value("confirmation").toString();
        const auto q=questions_.value(confirmation);
        bool exact = false;
        for (const auto& e : q.value("request").toObject().value("evidence").toArray()) {
            const auto range=e.toObject();
            exact |= range.value("file") == request.value("file") && range.value("first").toInt() <= first && range.value("last").toInt() >= last;
        }
        if (q.value("status") != "confirmed" || !exact
            || q.value("answer").toString().trimmed() != QStringLiteral("同意忽略上述资料范围"))
            return answer(false,QStringLiteral("排除数据块必须有覆盖该范围的真实用户确认。"));
    } else {
        return answer(false,QStringLiteral("未知资料块不能自动忽略；读取解释或对具体范围请求确认。"));
    }
    O block{{"first",first},{"last",last},{"rule",rule},{"reason",reason},{"sha256",source.hash}};
    if (request.contains("prefix")) block.insert("prefix",request.value("prefix"));
    if (request.contains("confirmation")) block.insert("confirmation",request.value("confirmation"));
    if (!source.resolvedBlocks.contains(block)) { source.resolvedBlocks.append(block); ++revision_; }
    return answer(true,QStringLiteral("资料块已核对，原文和处理理由已保留。"),{{"file",QString::number(id)},{"block",block}});
}

QJsonObject AiImportWorkflow::deriveSections(const O& request) {
    if (stage_ != stages.indexOf("sections") || !request.value("records").isArray())
        return answer(false,QStringLiteral("derive_sections 仅在截面阶段使用，records 必须为数组。"));
    A records;
    if (request.value("records").toArray().size()>5000) return answer(false,QStringLiteral("截面单批最多 5000 条。"));
    for (const auto& v : request.value("records").toArray()) {
        auto record=v.toObject(); QString error;
        const auto properties=importSectionProperties(record.value("geometry").toObject(),&error);
        if (!error.isEmpty()) return answer(false,error);
        record.remove("geometry");
        for (auto it=properties.begin();it!=properties.end();++it) {
            if (record.contains(it.key()) && record.value(it.key()) != it.value())
                return answer(false,QStringLiteral("显式截面属性与几何计算冲突，未覆盖已有数据。"));
            record.insert(it.key(),it.value());
        }
        records.append(record);
    }
    return submit({{"stage","sections"},{"records",records}});
}

QJsonObject AiImportWorkflow::executePlan(const O& request) {
    if (request.contains("steps")) {
        O proposed{{"id",request.value("id")},{"steps",request.value("steps")}};
        const auto id=proposed.value("id").toString();
        const auto steps=proposed.value("steps").toArray();
        if (id.isEmpty() || !proposed.value("steps").isArray() || steps.isEmpty() || steps.size()>512)
            return answer(false,QStringLiteral("计划需要稳定 id 和 1..512 个 steps。"));
        const auto hash=digest(proposed);
        if (completedPlans_.contains(id)) {
            if (completedPlans_.value(id)!=hash) return answer(false,QStringLiteral("相同计划 ID 不能用于不同内容。"));
            return answer(true,QStringLiteral("该计划已经执行完成，未重复写入。"),{{"alreadyCompleted",true},{"revision",revision_}});
        }
        const QStringList allowed{"read","classify_block","submit","map_table","map_commands","derive_sections","finish","use_defaults","audit"};
        for (const auto& value : steps)
            if (!value.isObject() || !allowed.contains(value.toObject().value("action").toString()))
                return answer(false,QStringLiteral("计划只允许本地提取、资料块核对和阶段校验，不允许文件写入、确认或嵌套计划。"));
        if (!activePlan_.isEmpty() && activePlan_ != proposed)
            return answer(false,QStringLiteral("存在尚未完成的计划，请继续该计划或显式 abandon_plan 后修正。"),{{"cursor",planCursor_}});
        if (activePlan_.isEmpty()) { activePlan_=proposed; planCursor_=0; }
    }
    if (activePlan_.isEmpty()) return answer(false,QStringLiteral("没有待执行计划。"));
    const auto steps=activePlan_.value("steps").toArray();
    const QStringList allowed{"read","classify_block","submit","map_table","map_commands","derive_sections","finish","use_defaults","audit"};
    if(activePlan_.value("id").toString().isEmpty()||steps.isEmpty()||steps.size()>512)
        return answer(false,QStringLiteral("待恢复的提取计划结构无效。"));
    for(const auto& step:steps)if(!step.isObject()||!allowed.contains(step.toObject().value("action").toString()))
        return answer(false,QStringLiteral("待恢复的提取计划包含非提取操作。"));
    A completed;
    while (planCursor_ < steps.size()) {
        if (cancelled_->load()) return answer(false,QStringLiteral("本地执行已取消，已完成的步骤已保留。"),{{"cursor",planCursor_},{"stopReason","cancelled"}});
        const auto step=steps[planCursor_].toObject();
        // Each operation is transactional. Earlier successful operations survive
        // failures and restart; repeating the same plan never duplicates them.
        auto before=*this;
        auto result=O{};
        if(step.value("action")=="use_defaults") {
            const auto stage=stage_<stages.size()?stages[stage_]:QString();
            if((stage!="materials"&&stage!="sections")||step.value("note").toString().trimmed().isEmpty())result=answer(false,QStringLiteral("默认占位需要当前材料/截面阶段和具体说明。"));
            else result=finish({{"stage",stage},{"expected_count",records_.value(stage).size()},{"note",step.value("note").toString()+QStringLiteral("；缺项使用默认占位并保留待核对记录。")}});
        }else result=execute(step);
        if (!result.value("ok").toBool()) {
            *this=std::move(before);
            O details{{"planId",activePlan_.value("id")},{"cursor",planCursor_},
                {"failedStep",step},{"error",result.value("data")},{"completed",completed},{"resumeAction","execute_plan"}};
            if(cancelled_->load())details.insert("stopReason","cancelled");
            return answer(false,result.value("message").toString(),details);
        }
        completed.append(O{{"step",planCursor_},{"action",step.value("action")},{"stage",step.value("stage")}});
        ++planCursor_;
    }
    const auto id=activePlan_.value("id").toString();
    completedPlans_.insert(id,digest(activePlan_));
    activePlan_={}; planCursor_=0;
    return answer(true,QStringLiteral("本地提取计划已执行并校验完成。"),{{"planId",id},{"completedSteps",completed.size()},{"revision",revision_},
        {"stage",stage_ < stages.size()?stages[stage_]:QStringLiteral("ready")}});
}

bool AiImportWorkflow::saveCheckpoint(const QString& path, QString* error) const {
    if (root_.isEmpty()) return false;
    O records,notes,questions,plans; A files;
    for (auto it=records_.begin();it!=records_.end();++it) records.insert(it.key(),it.value());
    for (auto it=completionNotes_.begin();it!=completionNotes_.end();++it) notes.insert(it.key(),it.value());
    for (auto it=questions_.begin();it!=questions_.end();++it) questions.insert(it.key(),it.value());
    for (auto it=completedPlans_.begin();it!=completedPlans_.end();++it) plans.insert(it.key(),it.value());
    for (const auto& source : sources_) {
        A lines,ranges;
        QList<int> sorted=source.readLines.values();std::sort(sorted.begin(),sorted.end());
        for (int line : sorted) lines.append(line);
        for (auto i=source.readRanges.begin();i!=source.readRanges.end();++i)
            for (auto j=i.value().begin();j!=i.value().end();++j) ranges.append(A{i.key(),j.key(),j.value()});
        files.append(O{{"path",source.path},{"hash",source.hash},{"readLines",lines},{"readRanges",ranges},{"resolvedBlocks",source.resolvedBlocks}});
    }
    O data{{"version",1},{"input",inputPath_},{"propertiesOnly",propertiesOnly_},{"stage",stage_},{"records",records},{"notes",notes},{"questions",questions},
        {"files",files},{"plan",activePlan_},{"cursor",planCursor_},{"completedPlans",plans},{"savedAt",QDateTime::currentDateTimeUtc().toString(Qt::ISODate)}};
    QSaveFile file(path); const auto bytes=QJsonDocument(data).toJson(QJsonDocument::Compact);
    if (!file.open(QIODevice::WriteOnly) || file.write(bytes)!=bytes.size() || !file.commit()) {
        if (error) *error=file.errorString(); return false;
    }
    return true;
}

bool AiImportWorkflow::restoreCheckpoint(const QString& path, const QString& expectedInput, QString* error) {
    const auto fail=[&](const QString& text){if(error)*error=text;return false;};
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly) || file.size()>256*1024*1024) return fail(QStringLiteral("无法读取导入检查点。"));
    QJsonParseError parse; const auto doc=QJsonDocument::fromJson(file.readAll(),&parse); const auto data=doc.object();
    if (parse.error!=QJsonParseError::NoError || data.value("version").toInt()!=1
        || QFileInfo(data.value("input").toString()).canonicalFilePath()!=QFileInfo(expectedInput).canonicalFilePath()
        || !whole(data.value("stage"),0,stages.size())) return fail(QStringLiteral("检查点版本、输入范围或内容不匹配。"));
    AiImportWorkflow restored;
    restored.cancelled_=cancelled_;
    const auto started=restored.start({{"path",expectedInput},{"properties_only",data.value("propertiesOnly")}});
    if (!started.value("ok").toBool()) return fail(started.value("message").toString());
    const auto files=data.value("files").toArray();
    if (files.size()!=restored.sources_.size()) return fail(QStringLiteral("资料清单已变化，不能恢复旧进度。"));
    for (int i=0;i<files.size();++i) {
        const auto f=files[i].toObject(); auto& source=restored.sources_[i];
        if (f.value("path")!=source.path || f.value("hash")!=source.hash || source.hash.isEmpty()) return fail(QStringLiteral("来源内容已变化或无法读取，不能恢复旧进度。"));
        for (const auto& line : f.value("readLines").toArray()) {
            if (!whole(line,1,source.lines.size())) return fail(QStringLiteral("检查点行号无效。"));
            restored.markRead(source,line.toInt(),0,source.lines[line.toInt()-1].size());
        }
        for (const auto& v : f.value("readRanges").toArray()) {
            const auto range=v.toArray();
            if (range.size()!=3 || !whole(range[0],1,source.lines.size()) || !whole(range[1],0,source.lines[range[0].toInt()-1].size())
                || !whole(range[2],range[1].toInt(),source.lines[range[0].toInt()-1].size())) return fail(QStringLiteral("检查点读取范围无效。"));
            restored.markRead(source,range[0].toInt(),range[1].toInt(),range[2].toInt());
        }
    }
    const auto questions=data.value("questions").toObject();
    for(auto it=questions.begin();it!=questions.end();++it) restored.questions_.insert(it.key(),it.value().toObject());
    for (int i=0;i<files.size();++i)
        for (const auto& value : files[i].toObject().value("resolvedBlocks").toArray()) {
            auto b=value.toObject(); b.insert("file",QString::number(i+1));
            // Block records include the exact local rule; revalidate on restore.
            if (!restored.classifyBlock(b).value("ok").toBool()) return fail(QStringLiteral("资料块依据不再有效。"));
        }
    const int targetStage=data.value("stage").toInt();
    const auto records=data.value("records").toObject();
    for (int i=0;i<stages.size() && i<=targetStage;++i) {
        if(restored.propertiesOnly_&&(i==2||i==3||i==6||i==7||i==8))continue;
        restored.stage_=i;
        const auto batch=records.value(stages[i]).toArray();
        if (!batch.isEmpty()) {
            const auto r=restored.submit({{"stage",stages[i]},{"records",batch}},true);
            if (!r.value("ok").toBool()) return fail(r.value("message").toString());
        }
        if (i<targetStage) {
            const auto r=restored.finish({{"stage",stages[i]},{"expected_count",batch.size()},{"note",data.value("notes").toObject().value(stages[i])}});
            if (!r.value("ok").toBool()) return fail(r.value("message").toString());
        }
    }
    restored.stage_=targetStage;
    restored.activePlan_=data.value("plan").toObject();
    if (!whole(data.value("cursor"),0,restored.activePlan_.value("steps").toArray().size())) return fail(QStringLiteral("检查点计划游标无效。"));
    restored.planCursor_=data.value("cursor").toInt();
    const auto plans=data.value("completedPlans").toObject();
    for(auto it=plans.begin();it!=plans.end();++it) restored.completedPlans_.insert(it.key(),it.value().toString());
    *this=std::move(restored);
    return true;
}

QJsonObject AiImportWorkflow::planTemplate(const O& request) {
    O fingerprint;
    for (const auto& source:sources_) fingerprint.insert(source.path,source.hash);
    O units;
    for(const auto& v:records_.value("units")){auto r=v.toObject();const auto id=r.value("id").toString();r.remove("evidence");units.insert(id,r);}
    const auto schema=[](const O& preview) {
        A columns;const int rows=preview.value("rows").toInt();
        for(const auto& value:preview.value("columnStats").toArray()) {
            const auto c=value.toObject();columns.append(O{{"key",c.value("key")},{"numeric",c.value("numericRows").toInt()==rows},{"empty",c.value("emptyRows").toInt()==rows}});
        }
        return O{{"min",preview.value("minColumns")},{"max",preview.value("maxColumns")},{"columns",columns}};
    };
    if (request.value("action") == "template_export") {
        const auto plan=request.value("plan").toObject();const auto steps=plan.value("steps").toArray();
        O data{{"version",2},{"fingerprint",fingerprint},{"plan",plan},{"units",units},{"relocatable",false}};
        if(steps.size()==1 && steps[0].toObject().value("action")=="map_table") {
            const auto step=steps[0].toObject();const int file=step.value("file").toString().toInt()-1;
            if(file>=0&&file<sources_.size()) {
                const auto& source=sources_[file];int anchor=step.value("first").toInt()-2;
                while(anchor>=0&&source.lines[anchor].trimmed().isEmpty())--anchor;
                const auto preview=previewTable(step);
                if(anchor>=0 && !source.lines[anchor].trimmed().isEmpty() && preview.value("ok").toBool()
                    && preview.value("data").toObject().value("errors").toInt()==0 && step.value("rows_per_record").toInt(1)==1) {
                    const auto title=source.lines[anchor].trimmed();
                    bool letters=false;for(const auto ch:title)letters|=ch.isLetter();
                    if(letters && !title[0].isDigit()) {
                        bool completeBlock=true;
                        for(int i=step.value("last").toInt();i<source.lines.size();++i) {
                            const auto text=source.lines[i].trimmed();
                            if(text.startsWith('*')||text.startsWith("TABLE:")||(text.startsWith('[')&&text.endsWith(']')))break;
                            if(!text.isEmpty() && !(step.contains("comment_prefix")&&text.startsWith(step.value("comment_prefix").toString())))completeBlock=false;
                        }
                        data.insert("binding",O{{"path",source.path},{"anchor",title},{"offset",step.value("first").toInt()-anchor-1},
                            {"schema",schema(preview.value("data").toObject())}});
                        data.insert("relocatable",completeBlock);
                    }
                }
            }
        }
        return answer(true,QStringLiteral("已保存映射、单位及表结构约束；复用前重新定位并预检。"),data);
    }
    const auto value=request.value("template").toObject();
    if(value.value("version").toInt()!=2 || value.value("units").toObject()!=units)
        return answer(false,QStringLiteral("模板版本或单位组变化，必须重新确认映射。"));
    auto plan=value.value("plan").toObject();
    if(value.value("fingerprint").toObject()!=fingerprint) {
        if(!value.value("relocatable").toBool())return answer(false,QStringLiteral("此计划含具体记录或复杂范围，不能在来源改变后复用。"));
        const auto binding=value.value("binding").toObject();int file=-1,anchor=-1,matches=0;
        for(int i=0;i<sources_.size();++i)if(sources_[i].path==binding.value("path").toString()) {
            file=i;for(int j=0;j<sources_[i].lines.size();++j)if(sources_[i].lines[j].trimmed()==binding.value("anchor").toString()){anchor=j;++matches;}
        }
        if(file<0||matches!=1)return answer(false,QStringLiteral("模板表头缺失或不唯一，需重新定位。"));
        const auto steps=plan.value("steps").toArray();
        if(steps.size()!=1)return answer(false,QStringLiteral("可定位模板必须只含一张表的映射。"));
        auto step=steps[0].toObject();const auto& source=sources_[file];
        const int first=anchor+1+binding.value("offset").toInt();int last=source.lines.size();
        for(int i=first-1;i<source.lines.size();++i) {
            const auto text=source.lines[i].trimmed();
            if(text.startsWith('*')||text.startsWith("TABLE:")||(text.startsWith('[')&&text.endsWith(']'))){last=i;break;}
        }
        step.insert("file",QString::number(file+1));step.insert("first",first);step.insert("last",last);
        const auto preview=previewTable(step);
        if(!preview.value("ok").toBool()||preview.value("data").toObject().value("errors").toInt()!=0
            || schema(preview.value("data").toObject())!=binding.value("schema").toObject())
            return answer(false,QStringLiteral("表字段或类型已变化，未采用缓存映射。"));
        plan.insert("steps",A{step});plan.insert("id",plan.value("id").toString()+"-"+digest(fingerprint));
    }
    plan.insert("action","execute_plan");
    return executePlan(plan);
}
}
