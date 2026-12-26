// Drives the production MainWindow agent loop with native function-calling
// turns. The endpoint is a closed local port and the key is a dummy, so no
// request ever leaves the machine; only the payloads built for it are checked.
#include "MainWindow.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QComboBox>
#include <QDockWidget>
#include <QJsonArray>
#include <QLineEdit>
#include <QSettings>
#include <QTemporaryDir>
#include <QTextBlock>
#include <QTextDocument>
#include <QTextEdit>

#include <iostream>
#include <stdexcept>

template<class Tag, typename Tag::type Member>
struct Access { friend typename Tag::type member(Tag) { return Member; } };
#define ACCESS(Name, Type, Field) \
    struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &MainWindow::Field>;
ACCESS(BuildPayload, QJsonObject (MainWindow::*)(const QString&, const QStringList&, bool) const, buildAiRequestPayload)
ACCESS(HandleEnvelope, bool (MainWindow::*)(const QString&, int, const QStringList&), handleAiToolEnvelope)
ACCESS(PendingTurn, gt::ai::NativeTurn MainWindow::*, aiPendingNativeTurn_)
ACCESS(Transcript, gt::ai::NativeTranscript MainWindow::*, aiNativeTranscript_)
ACCESS(AgentTaskMember, gt::ai::AgentTask MainWindow::*, aiAgentTask_)
ACCESS(UrlEdit, QLineEdit* MainWindow::*, aiUrlEdit_)
ACCESS(KeyEdit, QLineEdit* MainWindow::*, aiApiKeyEdit_)
ACCESS(ModelCombo, QComboBox* MainWindow::*, aiModelCombo_)
ACCESS(NativeEnabled, bool MainWindow::*, aiNativeToolCallsEnabled_)
ACCESS(ReasoningStream, void (MainWindow::*)(const QString&, bool), appendAiReasoningStream)
ACCESS(ChatMessage, void (MainWindow::*)(const QString&, const QString&), appendAiChatMessage)
ACCESS(ConversationEdit, QTextEdit* MainWindow::*, aiConversationEdit_)
ACCESS(BuildDock, void (MainWindow::*)(), buildAiDockWindow)
ACCESS(Dock, QDockWidget* MainWindow::*, aiDock_)
ACCESS(LoadPacks, QStringList (MainWindow::*)(const QStringList&), loadAiGuidePacks)
ACCESS(NeedsContract, bool (MainWindow::*)(const QString&) const, aiToolNeedsGuideContract)
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, aiToolRegistry_)
ACCESS(Prepare, void (MainWindow::*)(const QStringList&), prepareAiRequestContext)
ACCESS(Budget, qsizetype MainWindow::*, aiHistoryBudgetChars_)
ACCESS(LoadedPacks, QStringList MainWindow::*, aiLoadedGuidePacks_)
ACCESS(Status, gt::ai::StatusState MainWindow::*, aiStatus_)
ACCESS(ShowReplyStream, void (MainWindow::*)(const QString&), showAiReplyStream)
ACCESS(RenderReplyStream, void (MainWindow::*)(), renderAiReplyStream)
#undef ACCESS

namespace {
int checks = 0;
void check(bool condition, const char* message) {
    ++checks;
    if (!condition) throw std::runtime_error(message);
}
gt::ai::NativeTurn turnWith(std::vector<gt::ai::NativeToolCall> calls, const QString& content = QStringLiteral("进行中")) {
    gt::ai::NativeTurn turn;
    turn.valid = true;
    turn.content = content;
    turn.reasoning = QStringLiteral("推理内容");
    turn.calls = std::move(calls);
    return turn;
}
QJsonArray messagesOf(const QJsonObject& payload) { return payload.value(QStringLiteral("messages")).toArray(); }
} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AiNativeRuntimeRegression"));
    QCoreApplication::setApplicationName(QStringLiteral("AiNativeRuntimeTests"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    try {
        MainWindow window;
        // The AI panel (and its connection widgets) is built lazily.
        if (window.*member(Dock()) == nullptr) (window.*member(BuildDock()))();
        check(window.*member(UrlEdit()) != nullptr && window.*member(KeyEdit()) != nullptr, "AI panel widgets exist");
        (window.*member(UrlEdit()))->setText(QStringLiteral("https://127.0.0.1:9/v1/chat/completions"));
        (window.*member(KeyEdit()))->setText(QStringLiteral("dummy-key-for-local-test"));
        (window.*member(ModelCombo()))->setEditText(QStringLiteral("deepseek-v4-pro"));
        window.*member(NativeEnabled()) = true;
        auto& transcript = window.*member(Transcript());
        auto& task = window.*member(AgentTaskMember());
        auto& pending = window.*member(PendingTurn());
        const auto build = [&](const QString& message) {
            return (window.*member(BuildPayload()))(message, {QStringLiteral("modelling")}, true);
        };

        const QString request = QStringLiteral("建立一个 30 m 跨度的平板网架并做静力分析");
        // Same order as the send path: the message's packs, then the message.
        (window.*member(LoadPacks()))({QStringLiteral("modelling")});
        task.begin(request, {QStringLiteral("modelling")});
        transcript.appendUser(request);
        QJsonObject payload = build(request);
        const QJsonArray tools = payload.value(QStringLiteral("tools")).toArray();
        bool hasPlanTool = false;
        QStringList driveTools{"analysis__read_drives", "analysis__create_dynamic_task",
                               "analysis__update_drives", "analysis__optimize_drives",
                               "post__read_drive_results", "analysis__create_driven_task",
                               "analysis__get_driven_task", "analysis__update_driven_task",
                               "analysis__optimize_cable_jump"};
        QStringList assetTools{"query__assets", "model__set_assets", "geometry__read_turned_part", "geometry__set_turned_part",
                               "ground__get", "ground__set", "analysis__read_contact_settings", "analysis__update_contact_settings",
                               "view__display_settings", "view__render_settings", "view__animation", "view__export"};
        for (const QJsonValue& tool : tools) {
            const QString name = tool.toObject().value(QStringLiteral("function")).toObject().value(QStringLiteral("name")).toString();
            check(!name.contains(QLatin1Char('.')) && name.size() <= 64, "wire names are valid function names");
            hasPlanTool = hasPlanTool || name == QStringLiteral("agent__plan");
            driveTools.removeAll(name);
            assetTools.removeAll(name);
        }
        check(assetTools.isEmpty(), "native chat receives appearance, collision and rendering tools");
        check(driveTools.isEmpty(), "native chat receives dynamic and quasi-static drive tools");
        check(tools.size() > 50 && tools.size() <= 128 && hasPlanTool, "all registered tools are sent in the tools field");
        QJsonArray messages = messagesOf(payload);
        const QString system = messages[0].toObject().value(QStringLiteral("content")).toString();
        check(system.contains(QStringLiteral("函数调用")) && !system.contains(QStringLiteral("可用工具")),
              "native system prompt describes function calling without a text tool list");
        check(system.contains(QStringLiteral("agent__plan(action=\"finish\")")), "the system prompt states how a task is closed");
        const QString firstUser = messages[1].toObject().value(QStringLiteral("content")).toString();
        check(firstUser.contains(QStringLiteral("00_core_rules.md")) && !firstUser.contains(QStringLiteral("\"toolCalls\""))
                  && !firstUser.contains(QStringLiteral("01_text_protocol.md")),
              "the JSON envelope of the text protocol is not described next to native function calling");
        check(messages.size() == 2 && firstUser.contains(request) && firstUser.contains(QStringLiteral("当前任务状态"))
                  && !firstUser.contains(QStringLiteral("程序提示")),
              "first request: guide, user request and dynamic context merge into one user message");
        check(payload.contains(QStringLiteral("max_tokens")) && payload.value(QStringLiteral("stream")).toBool(),
              "chat payload streams with an output limit");

        // Turn 1: plan + a read-only query, executed through the real loop.
        pending = turnWith({{QStringLiteral("call_plan"), QStringLiteral("agent__plan"),
                             QStringLiteral(R"({"action":"set","steps":["建网格","加支座荷载","静力分析"]})")},
                            {QStringLiteral("call_summary"), QStringLiteral("query__model_summary"), QStringLiteral("{}")}});
        check((window.*member(HandleEnvelope()))(QString(), 0, {QStringLiteral("modelling")}), "native turn is handled");
        check(!pending.valid, "the pending turn is consumed exactly once");
        check(task.steps().size() == 3, "agent__plan executed through the registry");
        const auto& stored = transcript.messages();
        check(stored.size() == 4 && stored[1].calls.size() == 2 && stored[2].toolCallId == QStringLiteral("call_plan")
                  && stored[3].toolCallId == QStringLiteral("call_summary") && stored[3].content.contains(QStringLiteral("\"ok\":true")),
              "assistant calls and both tool results are stored in order");

        payload = build(QStringLiteral("CGCS 工具结果:\n（各调用的完整结果见对应的工具结果消息）\n请按任务状态中的计划继续下一步"));
        messages = messagesOf(payload);
        const QJsonObject assistant = messages[2].toObject();
        check(assistant.value(QStringLiteral("reasoning_content")).toString() == QStringLiteral("推理内容")
                  && assistant.value(QStringLiteral("tool_calls")).toArray().size() == 2,
              "the next request passes back tool calls with reasoning_content");
        check(messages[3].toObject().value(QStringLiteral("role")).toString() == QStringLiteral("tool")
                  && messages[4].toObject().value(QStringLiteral("tool_call_id")).toString() == QStringLiteral("call_summary"),
              "tool results follow their calls");
        const QString tail = messages.last().toObject().value(QStringLiteral("content")).toString();
        check(messages.last().toObject().value(QStringLiteral("role")).toString() == QStringLiteral("user")
                  && tail.contains(QStringLiteral("程序提示")) && tail.contains(QStringLiteral("[ ] 1. 建网格")),
              "the continuation instruction and plan travel in the ephemeral tail");

        // Turn 2: invalid JSON arguments and a failure must still answer every call.
        pending = turnWith({{QStringLiteral("call_bad"), QStringLiteral("query__model_summary"), QStringLiteral("{bad")},
                            {QStringLiteral("call_after"), QStringLiteral("agent__plan"), QStringLiteral(R"({"action":"get"})")}});
        (window.*member(HandleEnvelope()))(QString(), 1, {QStringLiteral("modelling")});
        const auto& afterFailure = transcript.messages();
        check(afterFailure.size() == 7 && afterFailure[5].content.contains(QStringLiteral("不是合法的 JSON"))
                  && afterFailure[6].toolCallId == QStringLiteral("call_after")
                  && afterFailure[6].content.contains(QStringLiteral("前序调用失败")),
              "invalid arguments fail without executing and the skipped call is still answered");
        check(!transcript.hasOpenCalls(), "no call is left without a result");

        // Turn 3: a final text answer ends the loop and is kept for the next task.
        pending = turnWith({}, QStringLiteral("网架已建立并完成静力分析，最大位移 12 mm。"));
        (window.*member(HandleEnvelope()))(QString(), 2, {QStringLiteral("modelling")});
        check(transcript.last()->role == QStringLiteral("assistant") && transcript.last()->calls.empty(),
              "the final answer is stored as an assistant message");

        // Model wrote the old JSON envelope as prose: nothing is executed.
        const int stepsBefore = static_cast<int>(task.steps().size());
        pending = turnWith({}, QStringLiteral(R"({"reply":"x","toolCalls":[{"tool":"agent.plan","parameters":{"action":"set","steps":["a"]}}],"final":false})"));
        (window.*member(HandleEnvelope()))(QString(), 3, {QStringLiteral("modelling")});
        check(static_cast<int>(task.steps().size()) == stepsBefore, "JSON written in prose is never executed in native mode");

        // Every tool declares its parameters, except the two whose contract is
        // loaded from the guide first; invalid parameters never reach a handler.
        const gt::ai::ToolRegistry& registry = window.*member(Registry());
        QStringList withoutSchema;
        for (const gt::ai::ToolSpec& spec : registry.specs()) {
            if (!registry.hasParameterSchema(spec.name)) withoutSchema << spec.name;
        }
        withoutSchema.sort();
        check(withoutSchema == QStringList{QStringLiteral("project.import_workflow"), QStringLiteral("template.create_inflatable_capsule")},
              "all other tools declare a parameter schema");
        check(registry.find(QStringLiteral("design.query_tasks")) && registry.find(QStringLiteral("design.run_task"))
                  && registry.find(QStringLiteral("guide.load_packs")) && registry.find(QStringLiteral("agent.ask_user")),
              "design.query_tasks is registered again, next to the new tools");
        const gt::ai::ToolResult missingTask = registry.execute({QStringLiteral("design.run_task"),
            QJsonObject{{QStringLiteral("workflowKey"), QStringLiteral("parameter")}, {QStringLiteral("taskId"), 999}}});
        check(!missingTask.ok && missingTask.message.contains(QStringLiteral("design.query_tasks")),
              "design.run_task runs a task by id instead of listing tasks");
        const auto needsContract = [&window](const char* name) {
            return (window.*member(NeedsContract()))(QString::fromLatin1(name));
        };
        check(!needsContract("load.create_group") && !needsContract("query.model_items") && !needsContract("model.create_line_elements")
                  && needsContract("template.create_space_frame") && needsContract("geometry.build")
                  && needsContract("template.create_inflatable_capsule"),
              "only templates, the geometry kit and schema-less write tools wait for their guide contract");
        const gt::ai::ToolResult invalid = registry.execute({QStringLiteral("view.focus_items"),
                                                             QJsonObject{{QStringLiteral("direction"), QStringLiteral("diagonal")}}});
        check(!invalid.ok && invalid.data.value(QStringLiteral("errorCode")).toString() == QStringLiteral("invalid_parameters"),
              "a value outside the schema enum is rejected before the handler");

        // Display settings: the 显示设置 dialog and the rail switches through
        // one tool. (QSettings of this test live in a temporary directory.)
        const auto display = [&registry](const QJsonObject& parameters) {
            return registry.execute({QStringLiteral("view.display_settings"), parameters});
        };
        gt::ai::ToolResult shownSettings = display({});
        check(shownSettings.ok && shownSettings.data.value(QStringLiteral("background")).toString() == QStringLiteral("gradient")
                  && shownSettings.data.value(QStringLiteral("cableColor")).toString() == QStringLiteral("default")
                  && shownSettings.data.value(QStringLiteral("showLoads")).toBool()
                  && !shownSettings.data.value(QStringLiteral("showIds")).toBool()
                  && !shownSettings.data.contains(QStringLiteral("changed")),
              "without parameters the display settings are only read");
        shownSettings = display({{QStringLiteral("backgroundColor"), QStringLiteral("#ffffff")}, {QStringLiteral("cableWidth"), 4.5},
                                 {QStringLiteral("cableColor"), QStringLiteral("#cc0000")}, {QStringLiteral("rigidOpacityPercent"), 40},
                                 {QStringLiteral("showLoads"), false}, {QStringLiteral("showIds"), true}});
        check(shownSettings.ok && shownSettings.data.value(QStringLiteral("background")).toString() == QStringLiteral("solid")
                  && shownSettings.data.value(QStringLiteral("backgroundColor")).toString() == QStringLiteral("#FFFFFF")
                  && shownSettings.data.value(QStringLiteral("cableColor")).toString() == QStringLiteral("#CC0000")
                  && shownSettings.data.value(QStringLiteral("cableWidth")).toDouble() == 4.5
                  && shownSettings.data.value(QStringLiteral("rigidOpacityPercent")).toDouble() == 40.0
                  && !shownSettings.data.value(QStringLiteral("showLoads")).toBool()
                  && shownSettings.data.value(QStringLiteral("showIds")).toBool()
                  && shownSettings.data.value(QStringLiteral("showNodes")).toBool(),
              "given fields change style and switches, the rest stays");
        check(QSettings().value(QStringLiteral("viewport/displayStyle/cableWidth")).toDouble() == 4.5
                  && !QSettings().value(QStringLiteral("viewport/displayStyle/useDefaultCableColor")).toBool(),
              "the style is saved like the dialog's OK");
        shownSettings = display({{QStringLiteral("beamWidth"), 500}, {QStringLiteral("showNodes"), false},
                                 {QStringLiteral("rodColor"), QStringLiteral("不是颜色")}});
        check(!shownSettings.ok && shownSettings.message.contains(QStringLiteral("beamWidth"))
                  && shownSettings.message.contains(QStringLiteral("rodColor"))
                  && display({}).data.value(QStringLiteral("showNodes")).toBool(),
              "an invalid value rejects the whole call and changes nothing");
        check(!display({{QStringLiteral("visibleLoadGroupIds"), QJsonArray{987}}}).ok, "unknown load groups are refused");
        shownSettings = display({{QStringLiteral("rigidBody3d"), true}});
        check(shownSettings.ok && shownSettings.data.value(QStringLiteral("rigidBody3d")).toBool()
                  && !shownSettings.data.value(QStringLiteral("actualSections3d")).toBool(),
              "3D display switches on one kind without the other");
        shownSettings = display({{QStringLiteral("rigidBody3d"), false}});
        check(shownSettings.ok && !shownSettings.data.value(QStringLiteral("rigidBody3d")).toBool(), "and off again");
        shownSettings = display({{QStringLiteral("interfaceScale"), QStringLiteral("125%")}});
        check(shownSettings.ok && shownSettings.data.value(QStringLiteral("restartNeeded")).toBool()
                  && QSettings().value(QStringLiteral("ui/interfaceScale")).toString() == QStringLiteral("125%"),
              "the interface scale is saved and reported as needing a restart");
        shownSettings = display({{QStringLiteral("resetStyle"), true}, {QStringLiteral("showLoads"), true}, {QStringLiteral("showIds"), false},
                                 {QStringLiteral("interfaceScale"), QStringLiteral("auto")}});
        check(shownSettings.ok && shownSettings.data.value(QStringLiteral("background")).toString() == QStringLiteral("gradient")
                  && shownSettings.data.value(QStringLiteral("cableColor")).toString() == QStringLiteral("default")
                  && shownSettings.data.value(QStringLiteral("showLoads")).toBool(),
              "resetStyle restores the default style");

        // Program prompts (continue / retry / contract) never change the guide
        // that starts the conversation, so its cached prefix survives.
        const QString prefixA = messagesOf(build(QStringLiteral("CGCS 工具执行失败。工具结果: 请核对结果，先查询 selection 或 model_items，重新生成调用")))[1]
                                    .toObject().value(QStringLiteral("content")).toString();
        const QString prefixB = messagesOf(build(QStringLiteral("请按任务状态中的计划继续下一步")))[1]
                                    .toObject().value(QStringLiteral("content")).toString();
        check(prefixA == prefixB && prefixA.contains(QStringLiteral("workflows/modelling.md"))
                  && !prefixA.contains(QStringLiteral("workflows/result_reading.md")) && !prefixA.contains(QStringLiteral("model_query.md")),
              "keywords in program prompts do not load guide packs");

        // agent.ask_user stops the batch; the next message answers and continues.
        pending = turnWith({{QStringLiteral("call_ask"), QStringLiteral("agent__ask_user"), QStringLiteral(R"({"question":"恒载取多少？"})")},
                            {QStringLiteral("call_after_ask"), QStringLiteral("query__model_summary"), QStringLiteral("{}")}});
        (window.*member(HandleEnvelope()))(QString(), 4, {QStringLiteral("modelling")});
        check(task.awaitingUser() && transcript.messages().back().toolCallId == QStringLiteral("call_after_ask")
                  && transcript.messages().back().content.contains(QStringLiteral("已向用户提问")),
              "calls after the question are answered as not executed");
        check(task.continuesWith(QStringLiteral("0.5 kN/m2")) && !transcript.hasOpenCalls(), "the next message answers the question");
        task.resume(QStringLiteral("0.5 kN/m2"), {});
        transcript.appendUser(QStringLiteral("0.5 kN/m2"));

        // guide.load_packs: the pack is appended after the batch's results.
        pending = turnWith({{QStringLiteral("call_pack"), QStringLiteral("guide__load_packs"), QStringLiteral(R"({"packs":["loads_constraints"]})")}});
        (window.*member(HandleEnvelope()))(QString(), 5, {QStringLiteral("modelling")});
        check(transcript.messages().back().role == QStringLiteral("guide")
                  && transcript.messages().back().guidePacks.contains(QStringLiteral("loads_constraints"))
                  && transcript.messages()[transcript.messages().size() - 2].toolCallId == QStringLiteral("call_pack")
                  && (window.*member(LoadedPacks())).contains(QStringLiteral("loads_constraints")),
              "a pack requested by the model is appended after the tool results");
        const QJsonArray afterPack = messagesOf(build(QStringLiteral("请继续")));
        check(afterPack[1].toObject().value(QStringLiteral("content")).toString() == prefixA,
              "loading a pack mid-conversation keeps the conversation prefix unchanged");

        // Budget from the model's context window; trimming in one large step.
        (window.*member(Prepare()))({});
        const qsizetype budget = window.*member(Budget());
        check(budget > 20000 && budget < gt::ai::historyBudgetCharsForContext(128000, 100000, 0),
              "the history budget follows deepseek's 128k context minus tools and guide");
        for (int i = 0; i < 10; ++i) {
            transcript.appendAssistant(turnWith({{QStringLiteral("big_%1").arg(i), QStringLiteral("query__model_summary"), QStringLiteral("{}")}}));
            transcript.appendToolResult(QStringLiteral("big_%1").arg(i), QString(20000, QLatin1Char('x')));
        }
        (window.*member(Prepare()))({});
        check(transcript.totalChars() <= budget && transcript.messages().front().role == QStringLiteral("user")
                  && transcript.messages().front().content.contains(QStringLiteral("较早的对话已省略"))
                  && transcript.messages().front().content.contains(QStringLiteral("本会话工具/操作摘要"))
                  && !transcript.hasOpenCalls(),
              "an over-budget transcript is trimmed once, with a summary of what was dropped");

        // Closing a task. A native turn has no final flag, so the program has
        // to recognise the last turn itself instead of asking once more.
        const gt::ai::StatusState& status = window.*member(Status());
        QTextEdit* chatView = window.*member(ConversationEdit());
        const auto countIn = [](const QString& text, const QString& needle) { return text.count(needle); };
        const auto startTask = [&](const QString& goal) {
            transcript.answerOpenCalls(QStringLiteral("未执行。"));
            task.begin(goal, {QStringLiteral("modelling")});
            transcript.appendUser(goal);
        };
        const QString planSet = QStringLiteral(R"({"action":"set","steps":["建模","汇报"]})");
        const QString allDone = QStringLiteral(R"({"action":"update","updates":[{"id":1,"status":"done"},{"id":2,"status":"done"}]})");

        startTask(QStringLiteral("建立网架并汇报"));
        chatView->clear();
        pending = turnWith({{QStringLiteral("c1"), QStringLiteral("agent__plan"), planSet},
                            {QStringLiteral("c2"), QStringLiteral("query__model_summary"), QStringLiteral("{}")}});
        (window.*member(HandleEnvelope()))(QString(), 0, {QStringLiteral("modelling")});
        check(status.busy, "a turn with business calls is followed by the next request");
        QString shownChat = chatView->toPlainText();
        check(countIn(shownChat, QStringLiteral("任务计划")) == 1 && !shownChat.contains(QStringLiteral("agent.plan"))
                  && shownChat.contains(QStringLiteral("命令执行完成（query.model_summary）"))
                  && !shownChat.contains(QStringLiteral("正在运行命令")),
              "the plan is shown once, bookkeeping calls leave no command lines, and a finished command leaves one line");
        pending = turnWith({{QStringLiteral("c3"), QStringLiteral("agent__plan"),
                             QStringLiteral(R"({"action":"update","updates":[{"id":1,"status":"done"}]})")},
                            {QStringLiteral("c4"), QStringLiteral("query__model_summary"), QStringLiteral("{}")}});
        (window.*member(HandleEnvelope()))(QString(), 1, {QStringLiteral("modelling")});
        shownChat = chatView->toPlainText();
        check(countIn(shownChat, QStringLiteral("任务计划")) == 1 && shownChat.contains(QStringLiteral("[x] 1. 建模"))
                  && countIn(shownChat, QStringLiteral("2. 汇报")) == 1,
              "a status update shows only the step it changed");
        pending = turnWith({{QStringLiteral("c5"), QStringLiteral("agent__plan"), QStringLiteral(R"({"action":"finish"})")}},
                           QStringLiteral("网架已建立。"));
        (window.*member(HandleEnvelope()))(QString(), 2, {QStringLiteral("modelling")});
        check(!task.hasUnfinishedSteps() && !status.busy && status.title == QStringLiteral("本轮执行完成") && !task.awaitingUser(),
              "a report with agent.plan finish ends the run without another request");

        startTask(QStringLiteral("建立网架并汇报"));
        pending = turnWith({{QStringLiteral("d1"), QStringLiteral("agent__plan"), planSet}});
        (window.*member(HandleEnvelope()))(QString(), 0, {QStringLiteral("modelling")});
        pending = turnWith({{QStringLiteral("d2"), QStringLiteral("agent__plan"), allDone}}, QStringLiteral("全部完成，下面给出总结："));
        (window.*member(HandleEnvelope()))(QString(), 1, {QStringLiteral("modelling")});
        check(status.busy, "a lead-in is not a report: the model gets the turn it announced");
        startTask(QStringLiteral("建立网架并汇报"));
        pending = turnWith({{QStringLiteral("d3"), QStringLiteral("agent__plan"), planSet}});
        (window.*member(HandleEnvelope()))(QString(), 0, {QStringLiteral("modelling")});
        pending = turnWith({{QStringLiteral("d4"), QStringLiteral("agent__plan"), allDone}},
                           QStringLiteral("网架已建立：节点 128 个，梁 420 根，四角点支承，模型自检通过。"));
        (window.*member(HandleEnvelope()))(QString(), 1, {QStringLiteral("modelling")});
        check(!status.busy, "marking the last steps done next to a written report also ends the run");
        startTask(QStringLiteral("建立网架并汇报"));
        pending = turnWith({{QStringLiteral("d5"), QStringLiteral("agent__plan"), QStringLiteral(R"({"action":"finish"})")},
                            {QStringLiteral("d6"), QStringLiteral("query__model_summary"), QStringLiteral("{}")}},
                           QStringLiteral("网架已建立，再核对一次数量。"));
        (window.*member(HandleEnvelope()))(QString(), 0, {QStringLiteral("modelling")});
        check(status.busy, "a result the model has not seen yet keeps the run going");

        // The model reported in prose and forgot the plan: one nudge, then
        // closing the plan ends the run; the report is not asked for again.
        startTask(QStringLiteral("建立网架并汇报"));
        pending = turnWith({{QStringLiteral("e1"), QStringLiteral("agent__plan"), planSet}});
        (window.*member(HandleEnvelope()))(QString(), 0, {QStringLiteral("modelling")});
        pending = turnWith({}, QStringLiteral("网架已建立，节点 128 个。"));
        (window.*member(HandleEnvelope()))(QString(), 1, {QStringLiteral("modelling")});
        check(task.continueNudges == 1 && status.busy, "prose with workable steps left is nudged");
        pending = turnWith({{QStringLiteral("e2"), QStringLiteral("agent__plan"), QStringLiteral(R"({"action":"finish"})")}}, QString());
        (window.*member(HandleEnvelope()))(QString(), 2, {QStringLiteral("modelling")});
        check(!status.busy && !task.hasUnfinishedSteps(), "closing the plan after the nudge ends the run");

        // Only blocked steps remain: explaining them is the end of the run.
        startTask(QStringLiteral("建立网架并加支座"));
        pending = turnWith({{QStringLiteral("f1"), QStringLiteral("agent__plan"), planSet}});
        (window.*member(HandleEnvelope()))(QString(), 0, {QStringLiteral("modelling")});
        task.applyPlanTool(QJsonObject{{QStringLiteral("action"), QStringLiteral("update")},
            {QStringLiteral("updates"), QJsonArray{QJsonObject{{QStringLiteral("id"), 1}, {QStringLiteral("status"), QStringLiteral("done")}},
                                                   QJsonObject{{QStringLiteral("id"), 2}, {QStringLiteral("status"), QStringLiteral("blocked")}}}}});
        pending = turnWith({}, QStringLiteral("第 2 步无法继续：模型里没有边界节点，已完成建模。"));
        (window.*member(HandleEnvelope()))(QString(), 1, {QStringLiteral("modelling")});
        check(task.continueNudges == 0 && !status.busy && task.awaitingUser() && task.continuesWith(QStringLiteral("那就用角点")),
              "a plan that is only blocked is not nudged; the user's next message continues it");
        transcript.answerOpenCalls(QStringLiteral("未执行。"));

        // Responses endpoint: flat tools and function_call_output items.
        (window.*member(UrlEdit()))->setText(QStringLiteral("https://127.0.0.1:9/v1/responses"));
        payload = build(QStringLiteral("继续"));
        const QJsonArray input = payload.value(QStringLiteral("input")).toArray();
        bool hasFunctionOutput = false;
        for (const QJsonValue& item : input) {
            hasFunctionOutput = hasFunctionOutput
                || item.toObject().value(QStringLiteral("type")).toString() == QStringLiteral("function_call_output");
        }
        check(hasFunctionOutput && payload.contains(QStringLiteral("max_output_tokens"))
                  && payload.value(QStringLiteral("tools")).toArray()[0].toObject().contains(QStringLiteral("name")),
              "Responses payload uses flat tools and function_call_output items");

        // Text protocol stays available when native calling is off.
        window.*member(NativeEnabled()) = false;
        payload = (window.*member(BuildPayload()))(QStringLiteral("查询模型"), {}, false);
        check(!payload.contains(QStringLiteral("tools"))
                  && payload.value(QStringLiteral("input")).toArray()[0].toObject().value(QStringLiteral("content")).toString()
                         .contains(QStringLiteral("可用工具")),
              "the text protocol payload is unchanged");
        check(payload.value(QStringLiteral("input")).toArray()[1].toObject().value(QStringLiteral("content")).toString()
                  .contains(QStringLiteral("01_text_protocol.md")),
              "the text protocol still gets its JSON envelope description");

        // Streamed reasoning arrives a few characters per chunk and must read
        // as one paragraph, not one line per chunk.
        QTextEdit* chat = window.*member(ConversationEdit());
        check(chat != nullptr, "chat view exists");
        chat->clear();
        const QStringList chunks = {QStringLiteral("\n最小"), QStringLiteral("。"), QStringLiteral("让我"), QStringLiteral("先"),
                                    QStringLiteral("查询"), QStringLiteral("节点"), QStringLiteral("明细"), QStringLiteral("。\n然后建模")};
        for (int i = 0; i < chunks.size(); ++i) (window.*member(ReasoningStream()))(chunks[i], i == 0);
        const QString shown = chat->toPlainText();
        check(shown.contains(QStringLiteral("最小。让我先查询节点明细。")) && shown.contains(QStringLiteral("\n然后建模")),
              "reasoning chunks join into one paragraph and keep real line breaks");
        const int blocksBefore = chat->document()->blockCount();
        (window.*member(ChatMessage()))(QStringLiteral("AI"), QStringLiteral("模型已建立"));
        check(chat->document()->blockCount() > blocksBefore
                  && !chat->document()->findBlockByNumber(blocksBefore - 1).text().contains(QStringLiteral("模型已建立")),
              "the next message starts below the reasoning, not appended to it");
        (window.*member(ReasoningStream()))(QStringLiteral("下一轮思考"), true);
        check(chat->toPlainText().contains(QStringLiteral("模型已建立")) && chat->toPlainText().endsWith(QStringLiteral("下一轮思考")),
              "a new reply opens a new reasoning block");
        (window.*member(ChatMessage()))(QStringLiteral("计划"), QStringLiteral("[x] 1. 建网格\n[ ] 2. 静力分析"));
        check(chat->toPlainText().contains(QStringLiteral("任务计划")) && chat->toPlainText().contains(QStringLiteral("[ ] 2. 静力分析")),
              "plan progress is visible in the chat");

        // The reply is previewed while it streams (redrawn in place, tables
        // included) and the finished message takes the preview's place.
        const QString beforePreview = chat->toPlainText();
        // (The redraw is called directly: running the event loop here would
        // also deliver the failures of this test's requests to a closed port.)
        (window.*member(ShowReplyStream()))(QStringLiteral("最大索力如下（预览）"));
        check(chat->toPlainText().trimmed().endsWith(QStringLiteral("最大索力如下（预览）")),
              "the first chunk of a reply is drawn immediately");
        (window.*member(ShowReplyStream()))(QStringLiteral("最大索力如下（预览）\n\n| 构件 | 轴力 (kN) |\n|---|---:|\n| 索 #12 | 35.2 |"));
        check(!chat->toPlainText().contains(QStringLiteral("35.2")), "redraws are spaced out instead of following every chunk");
        (window.*member(RenderReplyStream()))();
        const QString previewed = chat->toPlainText();
        check(previewed.count(QStringLiteral("最大索力如下（预览）")) == 1 && previewed.contains(QStringLiteral("35.2"))
                  && !previewed.contains(QStringLiteral("|---|")),
              "a redraw replaces the preview in place and renders the table");
        (window.*member(ShowReplyStream()))(QStringLiteral("{\"reply\":\"x\",\"toolCalls\":[]}"));
        (window.*member(RenderReplyStream()))();
        check(!chat->toPlainText().contains(QStringLiteral("toolCalls")), "tool instructions written as prose are not previewed");
        (window.*member(ChatMessage()))(QStringLiteral("AI"), QStringLiteral("最大索力 35.2 kN，出现在索 #12。"));
        const QString finished = chat->toPlainText();
        check(!finished.contains(QStringLiteral("预览")) && finished.contains(QStringLiteral("最大索力 35.2 kN"))
                  && finished.startsWith(beforePreview.trimmed().left(20)),
              "the finished reply replaces its preview and leaves earlier messages alone");

        std::cout << "PASS " << checks << " native runtime checks\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
