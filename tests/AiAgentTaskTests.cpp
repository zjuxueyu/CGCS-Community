#include "ai/AiAgentTask.h"

#include <QCoreApplication>
#include <QJsonArray>

#include <iostream>

namespace {
int checks = 0;
void check(bool value, const char* message) {
    ++checks;
    if (!value) {
        std::cerr << "FAIL: " << message << '\n';
        std::exit(1);
    }
}
QJsonObject plan(const QString& action, const QJsonObject& extra = {}) {
    QJsonObject parameters = extra;
    parameters.insert(QStringLiteral("action"), action);
    return parameters;
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    using gt::ai::AgentTask;

    AgentTask task;
    check(!task.active() && task.contextText().isEmpty(), "inactive task injects nothing");
    task.begin(QStringLiteral("建立 60 m 跨度张弦梁并完成找形与静力分析"), {QStringLiteral("modelling")});
    check(task.active() && task.contextText().contains(QStringLiteral("尚未建立计划")), "a new task asks for a plan");

    auto result = task.applyPlanTool(plan(QStringLiteral("set"), {{QStringLiteral("steps"),
        QJsonArray{QStringLiteral("建几何"), QStringLiteral("加支座荷载"), QStringLiteral("找形"), QStringLiteral("静力分析")}}}));
    check(result.ok && task.steps().size() == 4 && task.hasUnfinishedSteps(), "set creates ordered pending steps");
    check(task.contextText().contains(QStringLiteral("下一步：第 1 步 建几何")), "context names the next step");

    result = task.applyPlanTool(plan(QStringLiteral("update"), {{QStringLiteral("updates"), QJsonArray{
        QJsonObject{{QStringLiteral("id"), 1}, {QStringLiteral("status"), QStringLiteral("done")}},
        QJsonObject{{QStringLiteral("id"), 9}, {QStringLiteral("status"), QStringLiteral("done")}}}}}));
    check(!result.ok && task.steps()[0].status == QStringLiteral("pending"), "an invalid id rejects the whole update batch");

    result = task.applyPlanTool(plan(QStringLiteral("update"), {{QStringLiteral("updates"), QJsonArray{
        QJsonObject{{QStringLiteral("id"), 1}, {QStringLiteral("status"), QStringLiteral("done")}},
        QJsonObject{{QStringLiteral("id"), 2}, {QStringLiteral("status"), QStringLiteral("blocked")},
                    {QStringLiteral("note"), QStringLiteral("支座节点未找到")}}}}}));
    check(result.ok && task.steps()[1].note == QStringLiteral("支座节点未找到"), "update applies status and note");
    check(task.contextText().contains(QStringLiteral("下一步：第 3 步 找形")), "blocked steps are skipped as next step");
    check(!task.applyPlanTool(plan(QStringLiteral("update"), {{QStringLiteral("updates"), QJsonArray{
        QJsonObject{{QStringLiteral("id"), 3}, {QStringLiteral("status"), QStringLiteral("finished")}}}}})).ok,
          "unknown statuses are rejected");

    result = task.applyPlanTool(plan(QStringLiteral("add"), {{QStringLiteral("afterId"), 2},
        {QStringLiteral("steps"), QJsonArray{QStringLiteral("改用边界节点加支座")}}}));
    check(result.ok && task.steps().size() == 5 && task.steps()[2].title == QStringLiteral("改用边界节点加支座")
              && task.steps()[2].id == 5, "add inserts after the given step with a fresh id");

    result = task.applyPlanTool(plan(QStringLiteral("note"), {{QStringLiteral("notes"), QJsonObject{
        {QStringLiteral("topChordGroupId"), 12}, {QStringLiteral("span"), QStringLiteral("60 m")}}}}));
    check(result.ok && task.notes().at(QStringLiteral("topChordGroupId")) == QStringLiteral("12"), "numeric notes are stored as text");
    check(task.contextText().contains(QStringLiteral("span = 60 m")), "notes are injected into the context");
    task.applyPlanTool(plan(QStringLiteral("note"), {{QStringLiteral("notes"), QJsonObject{{QStringLiteral("span"), QString()}}}}));
    check(!task.notes().count(QStringLiteral("span")), "an empty note value deletes the note");

    check(!task.applyPlanTool(plan(QStringLiteral("rewrite"))).ok, "unknown actions are rejected");
    check(!task.applyPlanTool(plan(QStringLiteral("set"), {{QStringLiteral("steps"), QJsonArray{}}})).ok, "empty set is rejected");
    QJsonArray tooMany;
    for (int i = 0; i < 41; ++i) tooMany.append(QStringLiteral("步骤 %1").arg(i));
    check(!task.applyPlanTool(plan(QStringLiteral("set"), {{QStringLiteral("steps"), tooMany}})).ok, "plans are bounded");

    task.resume(QStringLiteral("继续，但跨度改为 50 m"), {QStringLiteral("static_analysis")});
    check(task.contextText().contains(QStringLiteral("跨度改为 50 m")) && task.steps().size() == 5,
          "resume keeps the plan and records the extra instruction");
    check(task.guidePacks().contains(QStringLiteral("modelling")) && task.guidePacks().contains(QStringLiteral("static_analysis")),
          "resume accumulates guide packs");

    task.applyPlanTool(plan(QStringLiteral("update"), {{QStringLiteral("updates"), QJsonArray{
        QJsonObject{{QStringLiteral("id"), 2}, {QStringLiteral("status"), QStringLiteral("skipped")}},
        QJsonObject{{QStringLiteral("id"), 5}, {QStringLiteral("status"), QStringLiteral("done")}},
        QJsonObject{{QStringLiteral("id"), 3}, {QStringLiteral("status"), QStringLiteral("done")}},
        QJsonObject{{QStringLiteral("id"), 4}, {QStringLiteral("status"), QStringLiteral("done")}}}}}));
    check(!task.hasUnfinishedSteps(), "done and skipped steps finish the plan");
    check(task.contextText().contains(QStringLiteral("计划已全部完成")), "a finished plan says so instead of naming a next step");

    {
        // finish closes the plan with the final report in one call; a status
        // update returns progress, not another copy of the whole plan.
        AgentTask closing;
        closing.begin(QStringLiteral("建网架并做静力分析"), {});
        auto created = closing.applyPlanTool(plan(QStringLiteral("set"), {{QStringLiteral("steps"),
            QJsonArray{QStringLiteral("建模"), QStringLiteral("加支座"), QStringLiteral("静力分析"), QStringLiteral("汇报")}}}));
        check(created.data.value(QStringLiteral("steps")).toArray().size() == 4, "set returns the plan with its step ids");
        const auto before = closing.steps();
        const auto updated = closing.applyPlanTool(plan(QStringLiteral("update"), {{QStringLiteral("updates"), QJsonArray{
            QJsonObject{{QStringLiteral("id"), 1}, {QStringLiteral("status"), QStringLiteral("done")}},
            QJsonObject{{QStringLiteral("id"), 2}, {QStringLiteral("status"), QStringLiteral("blocked")},
                        {QStringLiteral("note"), QStringLiteral("没有边界节点")}}}}}));
        check(updated.ok && !updated.data.contains(QStringLiteral("steps")) && updated.data.value(QStringLiteral("done")).toInt() == 1
                  && updated.data.value(QStringLiteral("total")).toInt() == 4
                  && updated.data.value(QStringLiteral("nextStep")).toObject().value(QStringLiteral("id")).toInt() == 3,
              "update returns compact progress with the next workable step");
        const QString changed = closing.changedStepsText(before);
        check(changed.contains(QStringLiteral("[x] 1. 建模")) && changed.contains(QStringLiteral("[!] 2. 加支座（没有边界节点）"))
                  && !changed.contains(QStringLiteral("静力分析")),
              "only the changed steps are listed for the chat");
        check(closing.changedStepsText(closing.steps()).isEmpty(), "no change, nothing to show");
        check(closing.hasActionableSteps(), "pending steps can still be worked on");
        const auto finished = closing.applyPlanTool(plan(QStringLiteral("finish")));
        check(finished.ok && closing.steps()[2].status == QStringLiteral("done") && closing.steps()[3].status == QStringLiteral("done")
                  && closing.steps()[1].status == QStringLiteral("blocked"),
              "finish marks open steps done and leaves blocked ones");
        check(!closing.hasActionableSteps() && closing.hasUnfinishedSteps() && !finished.data.contains(QStringLiteral("nextStep")),
              "a blocked step keeps the plan open without anything left to work on");
        AgentTask unplanned;
        unplanned.begin(QStringLiteral("切到俯视图"), {});
        check(unplanned.applyPlanTool(plan(QStringLiteral("finish"))).ok && !unplanned.hasActionableSteps(),
              "finish also ends a task that never had a plan");
    }

    task.begin(QStringLiteral("另一个任务"), {});
    check(!task.hasPlan() && task.notes().empty() && !task.checkpointTaken, "a new task starts clean");

    check(AgentTask::isResumeMessage(QStringLiteral("继续")) && AgentTask::isResumeMessage(QStringLiteral("接着做完")),
          "short resume phrases are recognised");
    check(!AgentTask::isResumeMessage(QString(90, QLatin1Char('x')) + QStringLiteral("继续")),
          "long new instructions are not treated as resume");

    check(gt::ai::looksLikeContextOverflow(400, QStringLiteral("This model's maximum context length is 128000 tokens")),
          "OpenAI-style overflow detected");
    check(gt::ai::looksLikeContextOverflow(400, QStringLiteral("{\"error\":\"prompt is too long: 250000 tokens\"}")),
          "Anthropic-style overflow detected");
    check(!gt::ai::looksLikeContextOverflow(401, QStringLiteral("maximum context length")), "only request errors count");
    check(!gt::ai::looksLikeContextOverflow(400, QStringLiteral("invalid api key")), "unrelated errors do not count");

    check(gt::ai::looksLikeBrokenToolEnvelope(QStringLiteral("```json\n{\"reply\":")), "fenced partial JSON is broken envelope");
    check(gt::ai::looksLikeBrokenToolEnvelope(QStringLiteral("好的 {\"toolCalls\":[")), "prose with toolCalls is broken envelope");
    check(!gt::ai::looksLikeBrokenToolEnvelope(QStringLiteral("模型已经建立完成。")), "plain prose is not an envelope");

    const auto spec = AgentTask::planToolSpec();
    check(spec.name == QStringLiteral("agent.plan") && spec.parametersSchema.contains(QStringLiteral("properties")),
          "tool spec is registered under agent.plan");

    // A question to the user: the answer continues the task instead of replacing it.
    AgentTask asking;
    asking.begin(QStringLiteral("建立 30 m 网架并做静力分析"), {QStringLiteral("modelling")});
    asking.applyPlanTool(plan(QStringLiteral("set"), {{QStringLiteral("steps"),
        QJsonArray{QStringLiteral("建模"), QStringLiteral("荷载"), QStringLiteral("静力分析")}}}));
    asking.applyPlanTool(plan(QStringLiteral("note"), {{QStringLiteral("notes"), QJsonObject{{QStringLiteral("frameGroupId"), 3}}}}));
    check(!asking.continuesWith(QStringLiteral("恒载 0.5 kN/m2")), "without a pending question a new message is a new task");
    check(!asking.applyAskUserTool({}).ok, "ask_user needs a question");
    result = asking.applyAskUserTool({{QStringLiteral("question"), QStringLiteral("恒载取多少？")},
                                      {QStringLiteral("options"), QJsonArray{QStringLiteral("0.5 kN/m2"), QStringLiteral("1.0 kN/m2")}}});
    check(result.ok && asking.awaitingUser() && result.data.value(QStringLiteral("shownText")).toString().contains(QStringLiteral("1) 0.5 kN/m2")),
          "ask_user records the question with its options");
    check(asking.pendingOptions() == QStringList{QStringLiteral("0.5 kN/m2"), QStringLiteral("1.0 kN/m2")} && !asking.pendingMultiSelect(),
          "the pending options are kept for the clickable choices");
    {
        AgentTask other;
        other.begin(QStringLiteral("x"), {});
        check(!other.applyAskUserTool({{QStringLiteral("question"), QStringLiteral("q？")},
                                       {QStringLiteral("options"), QJsonArray{QStringLiteral("only")}}}).ok,
              "a single option is rejected");
        QJsonArray nine;
        for (int i = 1; i <= 9; ++i) nine.push_back(QStringLiteral("选项 %1").arg(i));
        check(!other.applyAskUserTool({{QStringLiteral("question"), QStringLiteral("q？")}, {QStringLiteral("options"), nine}}).ok,
              "more than 8 options are rejected");
        const auto multi = other.applyAskUserTool({{QStringLiteral("question"), QStringLiteral("考虑哪些荷载？")},
                                                          {QStringLiteral("options"), QJsonArray{QStringLiteral("恒载"), QStringLiteral("活载"), QStringLiteral("风载")}},
                                                          {QStringLiteral("multiSelect"), true}});
        check(multi.ok && other.pendingMultiSelect() && multi.data.value(QStringLiteral("shownText")).toString().contains(QStringLiteral("可多选")),
              "multiSelect questions are marked as such");
        other.setAwaitingUser(QStringLiteral("跨度多少？"));
        check(other.pendingOptions().isEmpty() && !other.pendingMultiSelect(), "a prose question has no options");
    }
    check(asking.continuesWith(QStringLiteral("恒载 0.5 kN/m2")), "any message answers a pending question");
    asking.resume(QStringLiteral("恒载 0.5 kN/m2"), {});
    check(!asking.awaitingUser() && asking.pendingOptions().isEmpty() && asking.steps().size() == 3
              && asking.notes().count(QStringLiteral("frameGroupId"))
              && asking.goal().contains(QStringLiteral("30 m 网架")),
          "answering keeps goal, plan and notes");
    check(asking.contextText().contains(QStringLiteral("对问题“恒载取多少？")) && asking.contextText().contains(QStringLiteral("恒载 0.5 kN/m2")),
          "the answer is stored together with the question");
    check(!asking.continuesWith(QStringLiteral("再建一个索穹顶")), "the question is answered only once");

    result = asking.applyPlanTool(plan(QStringLiteral("set"), {{QStringLiteral("goal"), QStringLiteral("建立索穹顶")},
                                                            {QStringLiteral("steps"), QJsonArray{QStringLiteral("建模")}}}));
    check(result.ok && asking.goal() == QStringLiteral("建立索穹顶") && !asking.contextText().contains(QStringLiteral("恒载 0.5")),
          "set with a goal starts an unrelated task and drops the old instructions");
    check(AgentTask::askUserToolSpec().name == QStringLiteral("agent.ask_user")
              && AgentTask::askUserToolSpec().parametersSchema.value(QStringLiteral("required")).toArray().contains(QStringLiteral("question")),
          "ask_user spec requires a question");

    check(gt::ai::looksLikeQuestionToUser(QStringLiteral("跨度多少？")) && gt::ai::looksLikeQuestionToUser(QStringLiteral("请确认荷载取值。"))
              && gt::ai::looksLikeQuestionToUser(QStringLiteral("是否需要考虑风荷载")),
          "questions without a question mark are recognised");
    check(!gt::ai::looksLikeQuestionToUser(QStringLiteral("网架已建立，最大位移 12 mm。")), "a report is not a question");

    std::cout << "PASS " << checks << " agent task checks\n";
    return 0;
}
