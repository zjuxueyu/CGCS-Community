#pragma once

#include "ai/AiToolRegistry.h"

#include <QJsonObject>
#include <QString>
#include <QStringList>

#include <map>
#include <vector>

namespace gt::ai {

// Program-owned state of one long agent task. Conversation history is lossy
// (turn caps, character budgets); the goal, plan and notes kept here are
// re-injected into every request so a long task never loses its target.
class AgentTask {
public:
    struct Step {
        int id = 0;
        QString title;
        QString status = QStringLiteral("pending"); // pending|in_progress|done|blocked|skipped
        QString note;
    };

    // A new user task replaces the previous goal, plan and notes.
    void begin(const QString& goal, const QStringList& guidePacks);
    // A resume keeps the goal and plan and records the extra instruction
    // (or, while a question is pending, the user's answer to it).
    void resume(const QString& instruction, const QStringList& guidePacks);
    void clear();
    // Whether a new user message continues this task: an answer to a pending
    // question or an explicit "继续". Anything else starts a new task.
    bool continuesWith(const QString& message) const;

    // The run stopped on a question to the user; the next message answers it.
    bool awaitingUser() const { return awaitingUser_; }
    const QString& pendingQuestion() const { return pendingQuestion_; }
    // Options of the pending agent.ask_user question (empty for a prose
    // question); the chat panel shows them as buttons to click.
    const QStringList& pendingOptions() const { return pendingOptions_; }
    bool pendingMultiSelect() const { return pendingMultiSelect_; }
    void setAwaitingUser(const QString& question);

    bool active() const { return !goal_.isEmpty(); }
    const QString& goal() const { return goal_; }
    bool hasPlan() const { return !steps_.empty(); }
    bool hasUnfinishedSteps() const;
    // Steps the agent can still work on (pending or in progress). A plan whose
    // only open steps are blocked has nothing left to do without the user.
    bool hasActionableSteps() const;
    QStringList unfinishedStepTitles(int maxCount = 5) const;
    const std::vector<Step>& steps() const { return steps_; }
    const std::map<QString, QString>& notes() const { return notes_; }

    QStringList guidePacks() const { return guidePacks_; }
    void addGuidePacks(const QStringList& packs);

    // Handler of the agent.plan tool.
    ToolResult applyPlanTool(const QJsonObject& parameters);
    // Handler of the agent.ask_user tool.
    ToolResult applyAskUserTool(const QJsonObject& parameters);
    QJsonObject planJson() const;

    // Compact text placed in the final user message of every request.
    QString contextText() const;
    // Step list for the chat panel.
    QString planText() const;
    // Only the steps that are new or differ from `before` (status, title or
    // note), for the chat panel; empty when nothing visible changed.
    QString changedStepsText(const std::vector<Step>& before) const;

    // Per-task counters bounding automatic nudges and recoveries.
    int continueNudges = 0;
    int envelopeRepairs = 0;
    int failureReplans = 0;
    bool checkpointTaken = false;

    static ToolSpec planToolSpec();
    static ToolSpec askUserToolSpec();
    static bool isResumeMessage(const QString& message);

private:
    Step* findStep(int id);
    QJsonObject progressJson() const;

    QString goal_;
    QStringList instructions_;
    QStringList guidePacks_;
    std::vector<Step> steps_;
    std::map<QString, QString> notes_;
    int nextStepId_ = 1;
    bool awaitingUser_ = false;
    QString pendingQuestion_;
    QStringList pendingOptions_;
    bool pendingMultiSelect_ = false;
};

// Prose that asks the user something (question mark or a request phrase).
bool looksLikeQuestionToUser(const QString& text);

// An HTTP error body that reports the request exceeded the model context.
bool looksLikeContextOverflow(int httpStatus, const QString& body);
// A response that was meant as a tool envelope but could not be parsed.
bool looksLikeBrokenToolEnvelope(const QString& responseText);

} // namespace gt::ai
