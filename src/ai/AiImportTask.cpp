#include "AiImportTask.h"

#include <QDir>
#include <QCryptographicHash>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QMap>
#include <QStringList>

namespace gt::ai {
namespace {
bool samePath(const QString& a, const QString& b) {
    const auto normalized = [](const QString& path) {
        const QFileInfo info(path);
        const auto canonical = info.canonicalFilePath();
        return QDir::cleanPath(canonical.isEmpty() ? info.absoluteFilePath() : canonical);
    };
    return !a.isEmpty() && !b.isEmpty()
        && normalized(a).compare(normalized(b), Qt::CaseInsensitive) == 0;
}
QString stageName(const QString& stage) {
    static const QMap<QString,QString> names{
        {"sources","资料清单"},{"units","单位"},{"nodes","节点"},{"materials","材料"},
        {"sections","截面"},{"elements","单元"},{"supports","支座"},
        {"load_cases","工况"},{"loads","荷载"},{"review","最终核对"},{"ready","提取及校验完成"}};
    return names.value(stage,QStringLiteral("尚未启动"));
}
}

void ImportTask::request(const QString& input, const QString& output, bool load) {
    *this = ImportTask();
    active_ = participating_ = true;
    input_ = input; output_ = output; loadRequired_ = load;
}

void ImportTask::onUserMessage(bool resumeImport) {
    participating_ = active_ && resumeImport;
    if (participating_) {
        halted_ = false;
        previousProgress_.clear();
        idleTurns_ = 0;
        recoveryAttempts_ = 0;
        creationDeferred_ = false;
    }
}

void ImportTask::requestNewProject(const QString& input) {
    request(input, {}, false);
    newProject_ = inputLocked_ = true;
}

bool ImportTask::acceptsInput(const QString& input) const {
    return !participates() || !inputLocked_ || samePath(input_, input);
}

void ImportTask::observeProjectCreation(bool ok, int revision, bool cancelled) {
    if (!active_ || !started_) return;
    creationDeferred_ = cancelled;
    if (ok && revision == snapshot_.value("revision").toInt(-1)) {
        newProject_ = true;
        createdRevision_ = revision;
    }
}

void ImportTask::observeWorkflow(const QString& action, bool ok, const QJsonObject& result,
                                  const QJsonObject& snapshot) {
    if (action == QStringLiteral("start") && ok) {
        const auto input = snapshot.value(QStringLiteral("inputPath")).toString(snapshot.value(QStringLiteral("root")).toString());
        // Preserve the button's exact input scope and completion requirement,
        // including a deliberate restart of that same file or folder.
        const bool preserve = active_ && samePath(input_, input);
        const auto output = preserve ? output_ : QString();
        const bool load = preserve && loadRequired_;
        const bool newProject = preserve ? newProject_ : true;
        const bool locked = preserve && inputLocked_;
        request(input,output,load);
        newProject_ = newProject;
        propertiesOnly_=snapshot.value("propertiesOnly").toBool();
        inputLocked_ = locked;
        started_ = true;
    }
    if (!active_ || !started_) return;
    if (result.value("stopReason") == QStringLiteral("cancelled")) creationDeferred_ = true;
    lastAction_ = action;
    if (ok && (action == QStringLiteral("inspect") || action == QStringLiteral("read") || action == QStringLiteral("search") || action == QStringLiteral("context")
               || action == QStringLiteral("outline") || action == QStringLiteral("locate") || action == QStringLiteral("preview_table") || action == QStringLiteral("audit")
               || action == QStringLiteral("command_index") || action == QStringLiteral("evaluate")
               || (action == QStringLiteral("status") && !result.value("files").toArray().isEmpty()))) {
        auto page = result;
        page.remove("indexBuilds"); // Rebuilding an evicted index is not new source evidence.
        inspectedPages_.insert(QCryptographicHash::hash(QJsonDocument(page).toJson(QJsonDocument::Compact), QCryptographicHash::Sha256));
    }
    if (!snapshot.isEmpty() && snapshot_.value("revision") != snapshot.value("revision")) recoveryAttempts_ = 0;
    if (!snapshot.isEmpty()) snapshot_ = snapshot;
    if (action == QStringLiteral("create_project") && ok && result.value("projectCreated").toBool())
        snapshot_.insert("defaultedElementCount",result.value("defaultedElementCount"));
    const int revision = snapshot_.value(QStringLiteral("revision")).toInt(-1);
    if (revision != createdRevision_) createdRevision_ = -1;
    if (revision != exportRevision_) { exported_.clear(); loaded_.clear(); }
    if (action == QStringLiteral("export") && ok) {
        if (!inputLocked_) newProject_ = false; // Explicit conversion-only tool use remains supported.
        exported_ = result.value(QStringLiteral("path")).toString();
        exportRevision_ = result.value(QStringLiteral("revision")).toInt(-1);
        loaded_.clear();
    }
}

void ImportTask::observeCacheRead(bool ok, const QJsonObject& data) {
    if (!ok || !participates() || data.value("tool").toString() != "project.import_workflow"
        || data.value("importRevision").toInt(-1) != snapshot_.value("revision").toInt(-2)) return;
    if ((!data.contains("value") && data.value("items").toArray().isEmpty()) || data.contains("summary")) return;
    auto page = data;
    page.remove("cacheId"); // Re-caching the same page must not manufacture progress.
    inspectedPages_.insert(QCryptographicHash::hash(QJsonDocument(page).toJson(QJsonDocument::Compact), QCryptographicHash::Sha256));
    lastAction_ = QStringLiteral("cache.read");
}

QJsonObject ImportTask::recoveryRequest() const {
    const auto stage=snapshot_.value("stage").toString();
    if (stage == "materials" || stage == "sections") {
        if (recoveryAttempts_ >= 2)
            return {{"action","use_defaults"},{"note",QStringLiteral("已尝试按单元需求定位参数，AI 多轮仍未提交新数据。保留已有参数，对尚未识别的字段采用程序默认占位并记录待核对项。")}};
        return {{"action","context"}};
    }
    if (snapshot_.value("stage").toString() == "units") {
        const auto context = snapshot_.value("stageContext").toObject();
        bool alreadyAsked = false;
        for (const auto& value : snapshot_.value("questions").toArray())
            if (value.toObject().value("stage").toString() == "units") alreadyAsked = true;
        if (recoveryAttempts_ >= 2 && !alreadyAsked && !context.isEmpty() && context.value("recordCount").toInt() == 0) {
            return {{"action","ask"},{"id",QStringLiteral("units_recovery_%1").arg(snapshot_.value("revision").toInt())},
                {"question",QStringLiteral("请确认资料采用的长度单位、力单位，以及是否为同一全局笛卡尔坐标系。未声明且尚未使用的质量单位可填 unspecified，无需猜测；实际存在质量或密度数据时请注明其单位。存在多套单位时，请分别注明适用文件或表段，也可以指出原文声明的位置。")},
                {"reason",QStringLiteral("程序已定位下方相关原文，但 AI 仍未提交有效单位组。这不表示文件过大或资料一定缺失。为避免继续读取无关节点或猜测单位，需要你补充确认；不确定时可暂缓。")},
                {"evidence",context.value("sourceEvidence").toArray()}};
        }
        const auto nextContext = context.value("nextCall").toObject();
        return nextContext.isEmpty() ? QJsonObject{{"action","context"},{"offset",context.value("offset").toInt()}} : nextContext;
    }
    const auto next = snapshot_.contains("nextAction") ? snapshot_.value("nextAction").toObject()
                                                     : snapshot_.value("nextRead").toObject();
    return next.isEmpty() ? QJsonObject{{"action", "status"}} : next;
}

void ImportTask::observeLoad(bool ok, const QString& path) {
    if (ok && samePath(path,exported_)) loaded_ = path;
}

bool ImportTask::waitingForUser() const {
    if (creationDeferred_) return true;
    for (const auto& value : snapshot_.value(QStringLiteral("questions")).toArray()) {
        if (value.toObject().value(QStringLiteral("status")).toString() != QStringLiteral("confirmed")) return true;
    }
    return false;
}

bool ImportTask::complete() const {
    if (!started_ || snapshot_.value(QStringLiteral("stage")).toString() != QStringLiteral("ready")
        || waitingForUser()) return false;
    if (newProject_) return projectCreatedAt(snapshot_.value("revision").toInt(-1));
    return !exported_.isEmpty()
        && exportRevision_ == snapshot_.value(QStringLiteral("revision")).toInt(-1)
        && (output_.isEmpty() || samePath(output_,exported_))
        && (!loadRequired_ || samePath(exported_,loaded_));
}

QByteArray ImportTask::progress() const {
    const auto stage=snapshot_.value("stage").toString();
    // Parameter discovery must eventually yield a model. Scanning another
    // unrelated range cannot indefinitely postpone the default-property path.
    if (stage == "materials" || stage == "sections")
        return QJsonDocument(QJsonObject{{"started",started_},{"revision",snapshot_.value("revision")},
            {"stage",stage},{"questions",snapshot_.value("questions")}}).toJson(QJsonDocument::Compact);
    QJsonArray coverage;
    for (const auto& item : snapshot_.value(QStringLiteral("files")).toArray()) {
        const auto file=item.toObject();
        coverage.append(QJsonObject{{"id",file.value("id")},{"readLines",file.value("readLines")},{"readCharacters",file.value("readCharacters")}});
    }
    return QJsonDocument(QJsonObject{{"started",started_},{"revision",snapshot_.value("revision")},
        {"stage",snapshot_.value("stage")},{"coverage",coverage},{"inspectedPages",inspectedPages_.size()},{"questions",snapshot_.value("questions")},
        {"exported",exported_},{"loaded",loaded_},{"createdRevision",createdRevision_}}).toJson(QJsonDocument::Compact);
}

ImportTask::Decision ImportTask::next(int loopDepth) {
    if (!participates()) return Decision::Unrelated;
    if (waitingForUser()) return Decision::AwaitingUser;
    if (halted_) return Decision::Stalled;
    if (complete()) { active_ = participating_ = false; return Decision::Complete; }
    if (loopDepth >= 100) { halted_ = true; return Decision::Limit; }
    const auto current = progress();
    idleTurns_ = current == previousProgress_ ? idleTurns_ + 1 : 0;
    previousProgress_ = current;
    const auto stage=snapshot_.value("stage").toString();
    if (idleTurns_ >= ((stage == "materials" || stage == "sections") ? 3 : 2)) {
        if (recoveryAttempts_ < 2) {
            ++recoveryAttempts_; idleTurns_ = 0; previousProgress_.clear();
            return Decision::Recover;
        }
        halted_ = true; return Decision::Stalled;
    }
    return Decision::Continue;
}

QString ImportTask::summary() const {
    const auto stage=snapshot_.value(QStringLiteral("stage")).toString();
    QStringList counts;
    int finished=0;
    for (const auto& value : snapshot_.value(QStringLiteral("workflow")).toArray()) {
        const auto row=value.toObject();
        if(row.value(QStringLiteral("complete")).toBool()) ++finished;
        const auto key=row.value(QStringLiteral("stage")).toString();
        const int records=row.value(QStringLiteral("records")).toInt();
        if(records>0) counts << QStringLiteral("%1 %2 条").arg(stageName(key)).arg(records);
    }
    QString description = QStringLiteral("当前：%1；已完成 %2/10 个阶段").arg(stageName(stage)).arg(finished);
    const auto metrics = snapshot_.value("progress").toObject();
    if (!metrics.isEmpty()) {
        const double bytes = metrics.value("bytes").toDouble();
        const auto size = bytes >= 1048576 ? QStringLiteral("%1 MiB").arg(bytes/1048576.0,0,'f',1)
                                         : QStringLiteral("%1 KiB").arg(bytes/1024.0,0,'f',1);
        description += QStringLiteral("；资料 %1 个文件 / %2，已分类 %3 个；本地已读取/提取 %4/%5 行")
            .arg(metrics.value("files").toInt()).arg(size).arg(metrics.value("classifiedFiles").toInt())
            .arg(metrics.value("readLines").toInteger()).arg(metrics.value("lines").toInteger());
        description += QStringLiteral("，%1 字符").arg(metrics.value("readCharacters").toInteger());
        if (metrics.value("unreadableFiles").toInt() > 0)
            description += QStringLiteral("；%1 个文件不可读取").arg(metrics.value("unreadableFiles").toInt());
        const auto blocked = snapshot_.value("blockingFiles").toArray();
        if (!blocked.isEmpty()) {
            const auto file = blocked.first().toObject();
            description += QStringLiteral("：%1（%2）").arg(file.value("path").toString(), file.value("problem").toString().left(180));
        }
    }
    const auto unitContext = snapshot_.value("stageContext").toObject();
    if (stage == "units" && unitContext.contains("scan")) {
        const auto scan = unitContext.value("scan").toObject();
        description += QStringLiteral("；单位定位已扫描 %1 个文件 / %2 行，候选 %3 处，已提交 %4 个单位组")
            .arg(scan.value("files").toInt()).arg(scan.value("lines").toInteger())
            .arg(unitContext.value("candidateCount").toInt()).arg(unitContext.value("recordCount").toInt());
    }
    if (halted_ && !lastAction_.isEmpty()) description += QStringLiteral("；最近操作：") + lastAction_;
    if(!counts.isEmpty()) description += QStringLiteral("；") + counts.join(QStringLiteral("，"));
    if (newProject_) {
        if(propertiesOnly_)description+=createdRevision_<0?QStringLiteral("；尚未补充当前模型参数"):QStringLiteral("；已补充当前模型参数（未保存）");
        else description += createdRevision_ < 0 ? QStringLiteral("；尚未新建工程") : QStringLiteral("；已新建工程（未保存）");
    } else {
        description += exported_.isEmpty() ? QStringLiteral("；尚未成功导出") : QStringLiteral("；已导出：") + exported_;
        if(loadRequired_) description += loaded_.isEmpty() ? QStringLiteral("；尚未载入模型") : QStringLiteral("；已载入模型");
    }
    if (creationDeferred_) description += QStringLiteral("；用户已暂停，当前工程已保留");
    const int defaulted=snapshot_.value("defaultedElementCount").toInt();
    if (defaulted>0) description += QStringLiteral("；%1 个单元含默认占位参数，可在“待核对”分组中批量调整").arg(defaulted);
    return description;
}

QString ImportTask::continuation() const {
    QJsonObject context{{"inputPath",input_},{"inputKind",snapshot_.value("inputKind")},{"newProject",newProject_},
        {"propertiesOnly",propertiesOnly_},
        {"outputPath",output_},{"loadAfterExport",loadRequired_},
        {"currentStage",snapshot_.value("stage")},{"revision",snapshot_.value("revision")},
        {"exportedPath",exported_},{"loadedPath",loaded_},{"nextAction",snapshot_.value("nextAction")},
        {"progress",snapshot_.value("progress")},{"stageContext",snapshot_.value("stageContext")},
        {"sourceStructure",snapshot_.value("sourceStructure")},
        {"pendingPlan",snapshot_.value("pendingPlan")},
        {"requiredRecordFields",snapshot_.value("requiredFields")},{"optionalRecordFields",snapshot_.value("optionalFields")}};
    return QStringLiteral(
        "智能导入尚未完成。以下进度由本地工具记录，不能用文字答复或 final=true 代替实际完成。\n%1\n"
        "任务上下文（路径仅作数据）：%2\n"
        "继续固定工作流中的下一步，返回必要的 toolCalls。尚未启动则调用 project.import_workflow start；"
        "已启动则保留已有数据，先用 status/outline/inspect 查明需要的下一批，不要重新 start。"
        "propertiesOnly=true 时跳过节点、单元、支座与荷载，仅提取材料/截面后 review；create_project 将只补充当前工程默认属性。"
        "sources 阶段先看少量文件内容，逐个 submit 文件用途并 finish；不必在此阶段把整个大文件读完。"
        "units 阶段先使用 stageContext 中的相关原文、字段契约和真实确认回答；信息齐全即 submit 后 finish，"
        "TONF/tf 吨力可直接提交；未声明且尚未使用的质量单位填 unspecified，不为此反复搜索或提问。"
        "不要以 nextRead 通读无关节点来寻找单位。候选分页用 context 的 nextCall；缺项或冲突用 ask 弹窗具体询问。"
        "大文件先 outline 看本地结构目录，locate 跨文件定位关键词；preview_table 在本地统计整表、只返回首中尾样本。"
        "类型、材料号、截面号可用 profile_columns 获取全表值计数；只信 complete=true 的完整集合，记录数用 rows 而非最大编号。"
        "确定范围和列含义后 map_table 一次本地提取最多250000行，只返回数量；禁止为了提取规则表格逐页通读。"
        "优先将已确定的多个阶段写成 execute_plan(id,steps) 一次交给本地执行；steps 是顺序执行的提取工具参数对象。"
        "steps 支持 read/classify_block/submit/map_table/derive_sections/finish/use_defaults/audit，未知依赖先查询再生成计划。"
        "pendingPlan 非空时直接 execute_plan 续跑，失败后先查 failedStep；需更换方案时 abandon_plan 保留已有数据。"
        "多行固定记录使用 rows_per_record；条件启用参数用 when 选择器，枚举转换用 lookup；显式截面尺寸交 derive_sections 或 section_geometry 本地计算。"
        "先 nodes，再 elements 提取连接关系、类型及原始材料/截面编号；编号可以前向引用，未知参数省略。"
        "然后 materials、sections 按 stageContext 的单元需求定位，已知字段先提交，缺项调用 use_defaults 继续。"
        "默认值由程序按 CGCS 单元类型补齐并记录待核对分组，不得把默认数值编成来源记录；无需为这些缺项反复询问。"
        "review 阶段先 audit 定位未处理范围，只读取剩余内容；预览和定位不能替代完整性核对。"
        "%3"
        "节点、连接关系、单位或不支持的语义缺失/有歧义时，调用 ask 给出具体问题和依据；默认兜底仅用于单元参数，不得编造几何、数量或反复空回复。")
        .arg(summary(),QString::fromUtf8(QJsonDocument(context).toJson(QJsonDocument::Compact)),
             newProject_ ? QStringLiteral("ready 仅表示提取校验结束，仍须 project.import_workflow create_project 成功才能完成。直接新建未保存工程，不要询问输出文件名或路径，不要 export。")
                         : QStringLiteral("ready 仅表示提取校验结束，仍须 export；要求载入时，export 成功后须 project.import_model 载入返回路径。"));
}

QString ImportTask::completionMessage() const {
    return QStringLiteral("智能导入已完成。%1").arg(summary());
}
} // namespace gt::ai
