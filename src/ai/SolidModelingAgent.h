#pragma once

#include "ai/AiNativeTools.h"
#include "ai/AiToolRegistry.h"

#include <QElapsedTimer>
#include <QHash>
#include <QJsonObject>
#include <QObject>
#include <QPointer>
#include <QString>
#include <QStringList>

#include <functional>

class QNetworkAccessManager;
class QNetworkReply;
class QTimer;

namespace gt::ai {

// 语言模型连接。三维建模 AI 只借用主界面 AI 的接口地址、密钥与模型，其余（对话、工具、
// 服务端适配、状态）全部独立。
struct ConnectionConfig {
    QString endpoint;
    QString apiKey;
    QString model;
    bool nativeTools = true;

    bool usesChatCompletions() const;
    // https，或本机（localhost / 127.0.0.1 / [::1]）上的 http 服务。
    bool endpointAllowed() const;
};
// 主界面 AI 面板保存的连接设置（QSettings 组 aiConnection）。
ConnectionConfig savedConnectionConfig();

// 一行简述：空白合并为单个空格、去掉 Markdown 记号，超过 maxChars 截断加“…”；fromEnd 时保留末尾。
QString briefLine(const QString& text, int maxChars, bool fromEnd = false);
// 思考文本按句分行：模型自己的换行，以及句末的 。！？；!?;（小数点不断开）；去掉空行与 Markdown 记号。
QStringList thinkingLines(const QString& text);
// 模型正在写的工具调用（参数可能只写了一半）的简述，如“第 3 步 圆柱（hole）”。titles 为命令 key → 名称。
QString describeToolDraft(const QString& toolName, const QString& partialArguments, const QHash<QString, QString>& titles);
// 有的模型把思考写在正文开头的 <think>…</think> 里：拆出思考，返回其余正文。
QString splitThinkTags(const QString& content, QString* reasoning);

// 三维实体建模窗口的内置 AI。与主界面 AI 隔离：独立的对话记录、只含建模工具的工具表、
// 建模专用的系统提示，网络请求与状态互不影响。一条用户指令内自动多轮调用工具，直到模型
// 不再调用工具（给出总结）、达到轮数上限或被停止。
class SolidModelingAgent : public QObject {
    Q_OBJECT

public:
    enum class Role { User, Assistant, Progress, Error };
    Q_ENUM(Role)

    explicit SolidModelingAgent(QObject* parent = nullptr);
    ~SolidModelingAgent() override;

    void setConnectionProvider(std::function<ConnectionConfig()> provider);
    // 每轮请求末尾附带的工作区现状（不进入对话记录）。
    void setContextProvider(std::function<QString()> provider);
    // 系统提示中的命令参考。
    void setCommandReference(const QString& text);
    // 命令 key → 名称（进度里显示“圆柱”而不是 cylinder）。
    void setCommandTitles(const QHash<QString, QString>& titles);
    ToolRegistry& tools() { return tools_; }
    const NativeTranscript& transcript() const { return transcript_; }

    ConnectionConfig connection() const;
    bool busy() const noexcept { return busy_; }
    // 开始一条用户指令。忙或未配置连接时返回 false（后者会发出错误消息）。
    bool send(const QString& instruction);
    void stop();
    // 清除对话记忆（新对话）。
    void clearConversation();

    QString systemPrompt(bool nativeTools) const;
    QJsonObject buildPayload(const ConnectionConfig& config, bool nativeTools) const;

signals:
    void message(gt::ai::SolidModelingAgent::Role role, const QString& text);
    void busyChanged(bool busy);
    // 状态行（短）：等待模型 7s、思考中 23s、编写命令 31s、执行命令……；请求进行中每秒更新。
    void activity(const QString& text);
    // 命令历史里实时更新的一行（较详细）：思考的最新内容、正在写的第几步命令；空串 = 去掉这一行。
    void liveProgress(const QString& text);
    // 一轮回复的思考过程（完整文本与用时），在执行本轮命令之前发出。
    void thought(const QString& reasoning, double seconds);

private:
    void sendRequest(int retry);
    void processChunk(QNetworkReply* reply, const QByteArray& chunk);
    void finalizeStream(QNetworkReply* reply);
    void handleFinished(QNetworkReply* reply, int retry);
    void handleTurn(NativeTurn turn, bool native, QString reasoning, double seconds);
    void scheduleTurn(const NativeTurn& turn, bool native);
    void resetLiveState();
    void emitProgress();
    QString livePhase(QString* detail) const;
    void stopTicker();
    void retryLater(int retry, const QString& reason);
    void finish(const QString& activityText);
    void finishStopped();
    void setBusy(bool busy);
    bool nativeActive(const ConnectionConfig& config) const;
    QString toolNameForWire(const QString& wireName) const;
    qsizetype historyBudget(const ConnectionConfig& config, bool nativeTools) const;

    std::function<ConnectionConfig()> connectionProvider_;
    std::function<QString()> contextProvider_;
    QString commandReference_;
    QHash<QString, QString> commandTitles_;
    ToolRegistry tools_;
    NativeTranscript transcript_;
    QNetworkAccessManager* network_ = nullptr;
    QPointer<QNetworkReply> reply_;
    // 当前请求的回复（reply_ 在回复处理完后清空，这个保留到下一次请求）。
    QPointer<QNetworkReply> liveReply_;
    bool busy_ = false;
    bool stopRequested_ = false;
    // 每条指令（及每次结束）递增；延时重试只在仍是同一次执行时发出。
    int runId_ = 0;
    int round_ = 0;
    int failedCalls_ = 0;
    int envelopeRepairs_ = 0;
    int textCallSequence_ = 0;
    // 当前请求的实时状态（只来自 reply_）：用时、收到的字节、思考、正文、正在写的工具调用。
    QTimer* ticker_ = nullptr;
    QElapsedTimer requestClock_;
    qint64 receivedBytes_ = 0;
    qint64 lastProgressMs_ = -1;
    QString lastPhase_;
    QString liveReasoning_;
    QString liveContent_;
    QString liveToolName_;
    QString liveArguments_;
    // 程序给下一轮请求的提示（输出被截断后重试等），只放在末尾消息里。
    QString programNote_;
    // 服务端适配（只在本 AI 内生效）。
    bool nativeUnsupported_ = false;
    bool useMaxCompletionTokens_ = false;
    bool omitTemperature_ = false;
    int maxOutputTokens_ = 32000;
};

} // namespace gt::ai
