#include "ai/AiAgentTask.h"

#include <QJsonArray>
#include <QJsonDocument>

#include <algorithm>

namespace gt::ai {
namespace {

constexpr int kMaxSteps = 40;
constexpr int kMaxNotes = 60;
constexpr qsizetype kMaxTitleChars = 200;
constexpr qsizetype kMaxNoteChars = 400;
constexpr qsizetype kMaxGoalChars = 4000;
constexpr int kMaxInstructions = 6;

const QStringList& validStatuses() {
    static const QStringList statuses = {
        QStringLiteral("pending"), QStringLiteral("in_progress"), QStringLiteral("done"),
        QStringLiteral("blocked"), QStringLiteral("skipped")};
    return statuses;
}

QString clipped(const QString& text, qsizetype maxChars) {
    const QString trimmed = text.trimmed();
    return trimmed.size() > maxChars ? trimmed.left(maxChars) + QStringLiteral("…") : trimmed;
}

QString statusMark(const QString& status) {
    if (status == QStringLiteral("done")) return QStringLiteral("[x]");
    if (status == QStringLiteral("in_progress")) return QStringLiteral("[>]");
    if (status == QStringLiteral("blocked")) return QStringLiteral("[!]");
    if (status == QStringLiteral("skipped")) return QStringLiteral("[-]");
    return QStringLiteral("[ ]");
}

bool finished(const QString& status) {
    return status == QStringLiteral("done") || status == QStringLiteral("skipped");
}

QString noteText(const QJsonValue& value) {
    if (value.isString()) return value.toString();
    if (value.isDouble()) return QString::number(value.toDouble(), 'g', 12);
    if (value.isBool()) return value.toBool() ? QStringLiteral("true") : QStringLiteral("false");
    if (value.isArray()) return QString::fromUtf8(QJsonDocument(value.toArray()).toJson(QJsonDocument::Compact));
    if (value.isObject()) return QString::fromUtf8(QJsonDocument(value.toObject()).toJson(QJsonDocument::Compact));
    return QString();
}

QStringList stepTitles(const QJsonValue& value) {
    QStringList titles;
    for (const QJsonValue& item : value.toArray()) {
        const QString title = item.isObject() ? item.toObject().value(QStringLiteral("title")).toString()
                                              : item.toString();
        if (!title.trimmed().isEmpty()) titles << clipped(title, kMaxTitleChars);
    }
    return titles;
}

} // namespace

void AgentTask::begin(const QString& goal, const QStringList& guidePacks) {
    clear();
    goal_ = clipped(goal, kMaxGoalChars);
    addGuidePacks(guidePacks);
}

void AgentTask::resume(const QString& instruction, const QStringList& guidePacks) {
    const QString trimmed = instruction.trimmed();
    if (!trimmed.isEmpty()) {
        const QString entry = awaitingUser_ && !pendingQuestion_.isEmpty()
            ? QStringLiteral("对问题“%1”的回答：%2").arg(clipped(pendingQuestion_, kMaxTitleChars), trimmed)
            : trimmed;
        instructions_ << clipped(entry, kMaxTitleChars * 3);
        while (instructions_.size() > kMaxInstructions) instructions_.removeFirst();
    }
    awaitingUser_ = false;
    pendingQuestion_.clear();
    pendingOptions_.clear();
    pendingMultiSelect_ = false;
    addGuidePacks(guidePacks);
    continueNudges = 0;
    envelopeRepairs = 0;
    failureReplans = 0;
}

bool AgentTask::continuesWith(const QString& message) const {
    return active() && (awaitingUser_ || isResumeMessage(message));
}

void AgentTask::setAwaitingUser(const QString& question) {
    awaitingUser_ = true;
    pendingQuestion_ = clipped(question, kMaxNoteChars);
    pendingOptions_.clear();
    pendingMultiSelect_ = false;
}

void AgentTask::clear() {
    goal_.clear();
    instructions_.clear();
    guidePacks_.clear();
    steps_.clear();
    notes_.clear();
    nextStepId_ = 1;
    continueNudges = 0;
    envelopeRepairs = 0;
    failureReplans = 0;
    checkpointTaken = false;
    awaitingUser_ = false;
    pendingQuestion_.clear();
    pendingOptions_.clear();
    pendingMultiSelect_ = false;
}

bool AgentTask::hasUnfinishedSteps() const {
    return std::any_of(steps_.begin(), steps_.end(), [](const Step& step) { return !finished(step.status); });
}

bool AgentTask::hasActionableSteps() const {
    return std::any_of(steps_.begin(), steps_.end(), [](const Step& step) {
        return step.status == QStringLiteral("pending") || step.status == QStringLiteral("in_progress");
    });
}

QStringList AgentTask::unfinishedStepTitles(int maxCount) const {
    QStringList titles;
    for (const Step& step : steps_) {
        if (finished(step.status)) continue;
        if (titles.size() >= maxCount) { titles << QStringLiteral("…"); break; }
        titles << QStringLiteral("%1. %2").arg(step.id).arg(step.title);
    }
    return titles;
}

void AgentTask::addGuidePacks(const QStringList& packs) {
    for (const QString& pack : packs) {
        const QString trimmed = pack.trimmed();
        if (!trimmed.isEmpty() && !guidePacks_.contains(trimmed)) guidePacks_ << trimmed;
    }
}

AgentTask::Step* AgentTask::findStep(int id) {
    const auto it = std::find_if(steps_.begin(), steps_.end(), [id](const Step& step) { return step.id == id; });
    return it == steps_.end() ? nullptr : &*it;
}

ToolResult AgentTask::applyPlanTool(const QJsonObject& parameters) {
    const QString action = parameters.value(QStringLiteral("action")).toString().trimmed().toLower();
    if (action == QStringLiteral("set") || action == QStringLiteral("add")) {
        const QStringList titles = stepTitles(parameters.value(QStringLiteral("steps")));
        if (titles.isEmpty()) {
            return {false, QStringLiteral("steps 必须是非空的步骤标题数组。"), {}};
        }
        const bool replace = action == QStringLiteral("set");
        // Validate before touching the plan: a rejected set must keep the old one.
        if (static_cast<int>((replace ? 0 : steps_.size()) + titles.size()) > kMaxSteps) {
            return {false, QStringLiteral("计划最多 %1 步；请合并细碎步骤。").arg(kMaxSteps), planJson()};
        }
        if (replace) {
            steps_.clear();
            nextStepId_ = 1;
            // The user's latest message was a new, unrelated task.
            const QString goal = parameters.value(QStringLiteral("goal")).toString().trimmed();
            if (!goal.isEmpty()) {
                goal_ = clipped(goal, kMaxGoalChars);
                instructions_.clear();
            }
        }
        std::vector<Step> added;
        for (const QString& title : titles) added.push_back({nextStepId_++, title, QStringLiteral("pending"), {}});
        const int afterId = parameters.value(QStringLiteral("afterId")).toInt(0);
        auto position = steps_.end();
        if (action == QStringLiteral("add") && afterId > 0) {
            position = std::find_if(steps_.begin(), steps_.end(), [afterId](const Step& step) { return step.id == afterId; });
            if (position == steps_.end()) {
                return {false, QStringLiteral("afterId=%1 不存在。").arg(afterId), planJson()};
            }
            ++position;
        }
        steps_.insert(position, added.begin(), added.end());
    } else if (action == QStringLiteral("update")) {
        const QJsonArray updates = parameters.value(QStringLiteral("updates")).toArray();
        if (updates.isEmpty()) {
            return {false, QStringLiteral("updates 必须是非空数组，元素形如 {id,status,note}。"), planJson()};
        }
        // Validate the whole batch before applying any change.
        for (const QJsonValue& value : updates) {
            const QJsonObject update = value.toObject();
            const int id = update.value(QStringLiteral("id")).toInt(0);
            if (findStep(id) == nullptr) {
                return {false, QStringLiteral("计划中不存在步骤 id=%1。").arg(id), planJson()};
            }
            const QString status = update.value(QStringLiteral("status")).toString();
            if (!status.isEmpty() && !validStatuses().contains(status)) {
                return {false, QStringLiteral("status 只能是 %1。").arg(validStatuses().join(QStringLiteral("/"))), planJson()};
            }
        }
        for (const QJsonValue& value : updates) {
            const QJsonObject update = value.toObject();
            Step* step = findStep(update.value(QStringLiteral("id")).toInt(0));
            const QString status = update.value(QStringLiteral("status")).toString();
            if (!status.isEmpty()) step->status = status;
            if (update.contains(QStringLiteral("note"))) step->note = clipped(update.value(QStringLiteral("note")).toString(), kMaxNoteChars);
            if (update.contains(QStringLiteral("title"))) {
                const QString title = clipped(update.value(QStringLiteral("title")).toString(), kMaxTitleChars);
                if (!title.isEmpty()) step->title = title;
            }
        }
    } else if (action == QStringLiteral("note")) {
        const QJsonObject notes = parameters.value(QStringLiteral("notes")).toObject();
        if (notes.isEmpty()) {
            return {false, QStringLiteral("notes 必须是非空对象，如 {\"topChordGroupId\":\"12\"}；值为空字符串表示删除。"), planJson()};
        }
        for (auto it = notes.constBegin(); it != notes.constEnd(); ++it) {
            const QString key = clipped(it.key(), 80);
            const QString text = noteText(it.value());
            if (key.isEmpty()) continue;
            if (text.trimmed().isEmpty()) notes_.erase(key);
            else notes_[key] = clipped(text, kMaxNoteChars);
        }
        if (static_cast<int>(notes_.size()) > kMaxNotes) {
            return {false, QStringLiteral("笔记最多 %1 条；请删除不再需要的条目（值设为空字符串）。").arg(kMaxNotes), planJson()};
        }
    } else if (action == QStringLiteral("finish")) {
        // Closes the plan together with the final report: whatever is still
        // open counts as done. Blocked steps stay blocked for the user to see.
        for (Step& step : steps_) {
            if (step.status == QStringLiteral("pending") || step.status == QStringLiteral("in_progress")) {
                step.status = QStringLiteral("done");
            }
        }
    } else if (action == QStringLiteral("get")) {
        // read-only
    } else {
        return {false, QStringLiteral("action 只能是 set/add/update/note/finish/get。"), planJson()};
    }
    // The whole plan travels in the task state of every request. Repeating it
    // in each status update would only pile copies up in the conversation.
    const bool wholePlan = action == QStringLiteral("set") || action == QStringLiteral("add") || action == QStringLiteral("get");
    return {true, QStringLiteral("任务计划已更新：完成 %1/%2 步。")
                      .arg(std::count_if(steps_.begin(), steps_.end(), [](const Step& step) { return finished(step.status); }))
                      .arg(steps_.size()),
            wholePlan ? planJson() : progressJson()};
}

QJsonObject AgentTask::progressJson() const {
    QJsonObject progress{
        {QStringLiteral("done"), static_cast<int>(std::count_if(steps_.begin(), steps_.end(),
                                                                [](const Step& step) { return finished(step.status); }))},
        {QStringLiteral("total"), static_cast<int>(steps_.size())}};
    const auto next = std::find_if(steps_.begin(), steps_.end(), [](const Step& step) {
        return step.status == QStringLiteral("pending") || step.status == QStringLiteral("in_progress");
    });
    if (next != steps_.end()) {
        progress.insert(QStringLiteral("nextStep"), QJsonObject{{QStringLiteral("id"), next->id}, {QStringLiteral("title"), next->title}});
    }
    return progress;
}

ToolResult AgentTask::applyAskUserTool(const QJsonObject& parameters) {
    const QString question = parameters.value(QStringLiteral("question")).toString().trimmed();
    if (question.isEmpty()) {
        return {false, QStringLiteral("question 必须是非空的中文问题。"), {}};
    }
    QStringList options;
    for (const QJsonValue& value : parameters.value(QStringLiteral("options")).toArray()) {
        const QString option = value.toString().trimmed();
        if (!option.isEmpty() && !options.contains(option)) options << clipped(option, kMaxTitleChars);
    }
    constexpr int kMaxOptions = 8;
    if (options.size() == 1 || options.size() > kMaxOptions) {
        return {false, QStringLiteral("options 要么不给，要么给 2~%1 个不同的简短选项。").arg(kMaxOptions), {}};
    }
    const bool multiSelect = !options.isEmpty() && parameters.value(QStringLiteral("multiSelect")).toBool(false);
    QString shown = question;
    if (!options.isEmpty()) {
        shown += multiSelect ? QStringLiteral("\n可多选：") : QStringLiteral("\n可选：");
        for (int i = 0; i < options.size(); ++i) shown += QStringLiteral("\n%1) %2").arg(i + 1).arg(options[i]);
    }
    setAwaitingUser(shown);
    pendingOptions_ = options;
    pendingMultiSelect_ = multiSelect;
    return {true, QStringLiteral("问题已显示给用户，自动执行暂停，等待用户回答。"),
            {{QStringLiteral("question"), question}, {QStringLiteral("options"), QJsonArray::fromStringList(options)},
             {QStringLiteral("multiSelect"), multiSelect}, {QStringLiteral("shownText"), shown}}};
}

QJsonObject AgentTask::planJson() const {
    QJsonArray steps;
    for (const Step& step : steps_) {
        QJsonObject item{{QStringLiteral("id"), step.id}, {QStringLiteral("title"), step.title},
                         {QStringLiteral("status"), step.status}};
        if (!step.note.isEmpty()) item.insert(QStringLiteral("note"), step.note);
        steps.append(item);
    }
    QJsonObject notes;
    for (const auto& [key, value] : notes_) notes.insert(key, value);
    return {{QStringLiteral("steps"), steps}, {QStringLiteral("notes"), notes}};
}

QString AgentTask::contextText() const {
    if (!active()) return QString();
    QStringList lines;
    lines << QStringLiteral("【当前任务状态（程序保存；较早对话可能已被截断，以此为准）】")
          << QStringLiteral("任务目标：%1").arg(goal_);
    if (!instructions_.isEmpty()) {
        lines << QStringLiteral("用户后续补充指令（按时间顺序，靠后的优先）：");
        for (const QString& instruction : instructions_) lines << QStringLiteral("- %1").arg(instruction);
    }
    if (steps_.empty()) {
        lines << QStringLiteral("尚未建立计划。若任务需要 3 步以上操作，先调用 agent.plan(action=\"set\") 建立计划。");
    } else {
        const auto done = std::count_if(steps_.begin(), steps_.end(), [](const Step& step) { return finished(step.status); });
        lines << QStringLiteral("计划（已完成 %1/%2；[x]完成 [>]进行中 [ ]待办 [!]阻塞 [-]跳过）：").arg(done).arg(steps_.size());
        const Step* next = nullptr;
        for (const Step& step : steps_) {
            QString line = QStringLiteral("%1 %2. %3").arg(statusMark(step.status)).arg(step.id).arg(step.title);
            if (!step.note.isEmpty()) line += QStringLiteral("（%1）").arg(step.note);
            lines << line;
            if (next == nullptr && !finished(step.status) && step.status != QStringLiteral("blocked")) next = &step;
        }
        if (next != nullptr) lines << QStringLiteral("下一步：第 %1 步 %2").arg(next->id).arg(next->title);
        else if (hasUnfinishedSteps()) lines << QStringLiteral("剩余步骤均被阻塞：请调整计划，或向用户说明阻塞原因。");
        else lines << QStringLiteral("计划已全部完成：没有新的要求时直接回复用户，不必再调用工具。");
    }
    if (!notes_.empty()) {
        lines << QStringLiteral("任务笔记（关键 id / 参数，跨轮保存）：");
        for (const auto& [key, value] : notes_) lines << QStringLiteral("- %1 = %2").arg(key, value);
    }
    return lines.join(QLatin1Char('\n'));
}

QString AgentTask::planText() const {
    if (steps_.empty()) return QStringLiteral("（尚无计划步骤）");
    QStringList lines;
    for (const Step& step : steps_) {
        QString line = QStringLiteral("%1 %2. %3").arg(statusMark(step.status)).arg(step.id).arg(step.title);
        if (!step.note.isEmpty()) line += QStringLiteral("（%1）").arg(step.note);
        lines << line;
    }
    if (!notes_.empty()) lines << QStringLiteral("笔记 %1 条").arg(notes_.size());
    return lines.join(QLatin1Char('\n'));
}

QString AgentTask::changedStepsText(const std::vector<Step>& before) const {
    QStringList lines;
    for (const Step& step : steps_) {
        const auto old = std::find_if(before.begin(), before.end(), [&step](const Step& item) { return item.id == step.id; });
        if (old != before.end() && old->status == step.status && old->title == step.title && old->note == step.note) continue;
        QString line = QStringLiteral("%1 %2. %3").arg(statusMark(step.status)).arg(step.id).arg(step.title);
        if (!step.note.isEmpty()) line += QStringLiteral("（%1）").arg(step.note);
        lines << line;
    }
    return lines.join(QLatin1Char('\n'));
}

ToolSpec AgentTask::planToolSpec() {
    const QJsonObject statusSchema{
        {QStringLiteral("type"), QStringLiteral("string")},
        {QStringLiteral("enum"), QJsonArray::fromStringList(validStatuses())}};
    return {
        QStringLiteral("agent.plan"),
        QStringLiteral("维护当前长任务的计划与笔记（只改程序内的任务状态，不改模型）。程序每轮把目标、计划和笔记放在最后的用户消息里，"
                       "对话历史被截断后仍以它为准。多步骤任务首轮 action=set 建立有序步骤；每完成/开始/阻塞一步用 update 标记，"
                       "并与下一步的业务工具放在同一批，不要为了改状态单独占一轮；发现遗漏用 add 插入；"
                       "创建出的关键 id、组号、任务号、控制参数用 note 记下。"
                       "任务做完时，把完成报告写在回复正文里，同一轮调用 action=finish 收尾（未完成的步骤记为完成，blocked 保持不变）："
                       "这一轮只有 agent.plan 和视图调用时程序就此结束，不会再请求下一轮。"),
        QJsonObject{
            {QStringLiteral("type"), QStringLiteral("object")},
            {QStringLiteral("required"), QJsonArray{QStringLiteral("action")}},
            {QStringLiteral("properties"), QJsonObject{
                {QStringLiteral("action"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("string")},
                    {QStringLiteral("enum"), QJsonArray{QStringLiteral("set"), QStringLiteral("add"), QStringLiteral("update"),
                                                        QStringLiteral("note"), QStringLiteral("finish"), QStringLiteral("get")}}}},
                {QStringLiteral("steps"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("array")},
                    {QStringLiteral("items"), QJsonObject{{QStringLiteral("type"), QStringLiteral("string")}}},
                    {QStringLiteral("description"), QStringLiteral("set/add：按执行顺序的步骤标题，最多 40 步。")}}},
                {QStringLiteral("goal"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("string")},
                    {QStringLiteral("description"), QStringLiteral("set：可选。用户的新消息是与当前目标无关的新任务时，填写新的任务目标以替换旧目标。")}}},
                {QStringLiteral("afterId"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("integer")},
                    {QStringLiteral("description"), QStringLiteral("add：插在该步骤之后；省略则追加到末尾。")}}},
                {QStringLiteral("updates"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("array")},
                    {QStringLiteral("items"), QJsonObject{
                        {QStringLiteral("type"), QStringLiteral("object")},
                        {QStringLiteral("required"), QJsonArray{QStringLiteral("id")}},
                        {QStringLiteral("properties"), QJsonObject{
                            {QStringLiteral("id"), QJsonObject{{QStringLiteral("type"), QStringLiteral("integer")}}},
                            {QStringLiteral("status"), statusSchema},
                            {QStringLiteral("note"), QJsonObject{{QStringLiteral("type"), QStringLiteral("string")}}},
                            {QStringLiteral("title"), QJsonObject{{QStringLiteral("type"), QStringLiteral("string")}}}}}}}}},
                {QStringLiteral("notes"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("object")},
                    {QStringLiteral("description"), QStringLiteral("note：键值对，值为空字符串表示删除该条。")}}}}}}};
}

ToolSpec AgentTask::askUserToolSpec() {
    return {
        QStringLiteral("agent.ask_user"),
        QStringLiteral("向用户提出一个必须由用户决定的问题，并暂停自动执行（只改程序内任务状态，不改模型）。"
                       "仅在必需参数无法推断、操作有破坏性/高风险或任务模块确实不确定时使用。"
                       "程序把问题显示给用户；用户的回答作为本任务的补充指令，已有计划和笔记保留。"
                       "同一批里不要再放其他工具调用，问题之后的调用不会执行。"),
        QJsonObject{
            {QStringLiteral("type"), QStringLiteral("object")},
            {QStringLiteral("required"), QJsonArray{QStringLiteral("question")}},
            {QStringLiteral("properties"), QJsonObject{
                {QStringLiteral("question"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("string")},
                    {QStringLiteral("description"), QStringLiteral("具体的中文问题，说明为什么需要用户决定。")}}},
                {QStringLiteral("options"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("array")},
                    {QStringLiteral("items"), QJsonObject{{QStringLiteral("type"), QStringLiteral("string")}}},
                    {QStringLiteral("description"),
                     QStringLiteral("2~8 个简短候选答案（每个是完整可用的回答，如“0.5 kN/m²”“按 GB 50009 取值”）。"
                                    "程序把它们显示成按钮让用户点选；用户也可以输入序号或自己写别的回答。")}}},
                {QStringLiteral("multiSelect"), QJsonObject{
                    {QStringLiteral("type"), QStringLiteral("boolean")},
                    {QStringLiteral("description"), QStringLiteral("为 true 时用户可选多个，回答为所选项以“、”连接。")}}}}}}};
}

bool AgentTask::isResumeMessage(const QString& message) {
    const QString normalized = message.trimmed().toLower();
    if (normalized.isEmpty() || normalized.size() > 80) return false;
    static const QStringList keys = {
        QStringLiteral("继续"), QStringLiteral("接着"), QStringLiteral("恢复执行"),
        QStringLiteral("continue"), QStringLiteral("go on"), QStringLiteral("resume")};
    return std::any_of(keys.begin(), keys.end(), [&normalized](const QString& key) { return normalized.contains(key); });
}

bool looksLikeContextOverflow(int httpStatus, const QString& body) {
    if (httpStatus != 400 && httpStatus != 413 && httpStatus != 422) return false;
    const QString lower = body.toLower();
    static const QStringList markers = {
        QStringLiteral("context length"), QStringLiteral("context_length"), QStringLiteral("context window"),
        QStringLiteral("maximum context"), QStringLiteral("too many tokens"), QStringLiteral("prompt is too long"),
        QStringLiteral("input is too long"), QStringLiteral("reduce the length"), QStringLiteral("request too large"),
        QStringLiteral("tokens exceed"), QStringLiteral("exceeds the model"), QStringLiteral("上下文长度"),
        QStringLiteral("超出上下文"), QStringLiteral("超过最大")};
    return std::any_of(markers.begin(), markers.end(), [&lower](const QString& marker) { return lower.contains(marker); });
}

bool looksLikeQuestionToUser(const QString& text) {
    const QString trimmed = text.trimmed();
    if (trimmed.isEmpty()) return false;
    if (trimmed.contains(QLatin1Char('?')) || trimmed.contains(QStringLiteral("？"))) return true;
    static const QStringList cues = {
        QStringLiteral("请确认"), QStringLiteral("请提供"), QStringLiteral("请告知"), QStringLiteral("请选择"),
        QStringLiteral("请补充"), QStringLiteral("请说明"), QStringLiteral("请问"), QStringLiteral("是否需要"),
        QStringLiteral("是否要"), QStringLiteral("需要您"), QStringLiteral("需要你"), QStringLiteral("您希望"),
        QStringLiteral("你希望")};
    return std::any_of(cues.begin(), cues.end(), [&trimmed](const QString& cue) { return trimmed.contains(cue); });
}

bool looksLikeBrokenToolEnvelope(const QString& responseText) {
    const QString trimmed = responseText.trimmed();
    return trimmed.startsWith(QLatin1Char('{')) || trimmed.startsWith(QStringLiteral("```"))
        || trimmed.contains(QStringLiteral("\"toolCalls\""));
}

} // namespace gt::ai
