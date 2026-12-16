#include "MainWindow.h"
#include <QApplication>
#include <QDialog>
#include <QFontDatabase>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QPlainTextEdit>
#include <QScrollBar>
#include <QTest>
#include <QVBoxLayout>
#include <iostream>

static int checks = 0;
void check(bool value, const char* message) {
    ++checks;
    if (!value) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}
QJsonObject json(const QByteArray& s) { return QJsonDocument::fromJson(s).object(); }

class Reply : public QNetworkReply {
public:
    QByteArray buffer;
    bool aborted = false;
    explicit Reply(QObject* parent) : QNetworkReply(parent) {
        open(QIODevice::ReadOnly);
        setAttribute(QNetworkRequest::HttpStatusCodeAttribute, 200);
        setProperty("cgcsAiStreaming", true);
    }
    void abort() override { aborted = true; setFinished(true); }
    qint64 bytesAvailable() const override { return buffer.size() + QNetworkReply::bytesAvailable(); }
    qint64 readData(char* data, qint64 max) override {
        qint64 n = qMin(max, buffer.size());
        if (n == 0) return -1;
        memcpy(data, buffer.constData(), n); buffer.remove(0,n); return n;
    }
    void complete(NetworkError e = NoError, int http = 200) {
        setAttribute(QNetworkRequest::HttpStatusCodeAttribute, http);
        if(e != NoError) setError(e, QStringLiteral("fixture failure"));
        setFinished(true);
    }
};
Reply* begin(MainWindow& host) {
    host.aiStatus_.configure(host.aiEndpointUrl(), QStringLiteral("fixture-model"));
    host.aiStatus_.beginRequest(QStringLiteral("任务请求 · 第 1 轮 · 重试 0/2"), QStringLiteral("fixture-model"));
    host.setAiActivity(QStringLiteral("等待模型回复"), QStringLiteral("等待完整回复。"));
    return new Reply(&host);
}
void feed(MainWindow& host, Reply* reply, const QByteArray& data) {
    reply->buffer += data; host.handleAiStreamReadyRead(reply);
}
const QByteArray delta = "data: {\"choices\":[{\"delta\":{\"content\":\"hello\"}}]}\n\n";
const QByteArray done = "data: [DONE]\n\n";
const QByteArray usage = "data: {\"choices\":[],\"usage\":{\"prompt_tokens\":12,\"completion_tokens\":3,\"total_tokens\":15}}\n\n";

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    app.setStyle(QStringLiteral("Fusion"));
    int font = QFontDatabase::addApplicationFont(QStringLiteral("C:/Windows/Fonts/msyh.ttc"));
    if (font >= 0) app.setFont(QFont(QFontDatabase::applicationFontFamilies(font).first(), 10));
    using namespace gt::ai;
    check(!tokenUsage({}).hasUsage, "missing usage stays unavailable");
    auto t = tokenUsage(json(R"({"usage":{"input_tokens":0,"output_tokens":0,"total_tokens":0}})"));
    check(t.hasUsage && t.totalTokens == 0, "real zero is available");
    t = tokenUsage(json(R"({"usage":{"prompt_tokens":12,"completion_tokens":3,"prompt_tokens_details":{"cached_tokens":8}}})"));
    check(t.totalTokens == 15 && t.cachedInputTokens == 8, "alternate names and derived total, cache not added");
    t = tokenUsage(json(R"({"usage":{"input_tokens":5}})"));
    check(t.totalTokens == -1 && t.outputTokens == -1, "partial fields do not invent total");
    t = tokenUsage(json(R"({"usage":{"input_tokens":-1,"output_tokens":1.5,"total_tokens":"200"}})"));
    check(!t.hasUsage, "invalid counters rejected");
    check(tokenUsage(json(R"({"usage":{"total_tokens":3000000000}})" )).totalTokens == 3000000000LL, "64 bit counts");
    t = streamTokenUsage(usage + usage + done);
    check(t.totalTokens == 15, "stream snapshots are not summed");
    check(streamTokenUsage("data: {\"response\":{\"usage\":{\"total_tokens\":25}}}\n").totalTokens == 25, "nested Responses usage");
    {
        MainWindow host; Reply* r = begin(host);
        QByteArray stream;
        for (int i=0;i<1800;++i) {
            QJsonObject event{{"id",QString(180,'x')},{"object","chat.completion.chunk"},
                {"choices",QJsonArray{QJsonObject{{"delta",QJsonObject{{"content",QStringLiteral("好")}}}}}}};
            stream += "data: " + QJsonDocument(event).toJson(QJsonDocument::Compact) + "\n\n";
        }
        feed(host,r,stream);
        const auto textBytes=gt::ai::replyStreamBuffer(r)->text.toUtf8().size();
        check(host.aiStatus_.receivedBytes==stream.size() && textBytes==5400,"raw SSE response includes wrappers, distinct from reply text");
        std::cout << "RAW_RESPONSE_BYTES=" << stream.size() << " PARSED_TEXT_BYTES=" << textBytes << '\n';
        check(!host.aiStatus_.detail.contains(QStringLiteral("字节")) && !host.aiStatus_.details().contains(QStringLiteral("字节")),
              "status panel and details do not show byte counts");
        r->complete();
    }
    {
        // Text protocol: the thinking array is shown live while it streams,
        // found by scanning only new text, and no longer rescanned once the
        // envelope has moved on to toolCalls.
        MainWindow host; Reply* r = begin(host);
        const auto contentChunk = [](const QString& text) {
            const QJsonObject event{{"choices", QJsonArray{QJsonObject{{"delta", QJsonObject{{"content", text}}}}}}};
            return "data: " + QJsonDocument(event).toJson(QJsonDocument::Compact) + "\n\n";
        };
        feed(host, r, contentChunk(QString(3000, QLatin1Char(' ')) + QStringLiteral("{\"reply\":\"好\",\"thin")));
        check(host.aiDisplayedThinkingText_.isEmpty(), "no thinking before the key is complete");
        feed(host, r, contentChunk(QStringLiteral("king\":[\"先查")));
        feed(host, r, contentChunk(QStringLiteral("询节点\"]")));
        check(host.aiDisplayedThinkingText_ == QStringLiteral("先查询节点") && !gt::ai::replyStreamBuffer(r)->thinkingClosed,
              "thinking split across chunks is shown live");
        feed(host, r, contentChunk(QStringLiteral(",\"toolCalls\":[],\"final\":true}")));
        check(gt::ai::replyStreamBuffer(r)->thinkingClosed && gt::ai::replyStreamBuffer(r)->text.endsWith(QStringLiteral("\"final\":true}")),
              "scanning stops once the envelope reaches toolCalls");
        r->complete();
    }
    {
        StatusState state;
        check(state.usageSummary().contains(QStringLiteral("暂无请求")), "initial zero not claimed");
        state.configure(QStringLiteral("https://alice:secret@example.invalid/v1/responses?api_key=secret#secret"), QStringLiteral("model-a"));
        check(!state.details().contains(QStringLiteral("secret")) && !state.details().contains(QStringLiteral("alice")), "details redact URL credentials query fragment");
        state.beginRequest(QStringLiteral("连接测试"), QStringLiteral("model-a"));
        state.finishRequest(true,200,t);
        state.finishRequest(true,200,t);
        check(state.reported == 1 && state.knownTotal == 15, "duplicate completion counted once");
        check(state.lastSuccess.isValid(), "successful response has timestamp");
        state.beginRequest(QStringLiteral("任务请求"), QStringLiteral("model-a"));
        check(!state.latest.hasUsage, "new request clears stale last usage");
        state.finishRequest(false,500,{});
        check(state.latest.totalTokens == -1 && state.unreported == 1 && state.knownTotal == 15, "missing after success remains missing");
        check(state.usageSummary().contains(QStringLiteral("不完整")), "partial total labeled");
        state.configure(state.endpoint,QStringLiteral("model-b"));
        check(!state.lastSuccess.isValid(), "changed model invalidates success badge");
        check(state.attempts == 2 && state.details().contains(QStringLiteral("清空对话不会清零")), "statistics scope explicit");
    }
    {
        MainWindow host; Reply* r = begin(host);
        feed(host,r,delta);
        check(!host.finalizeAiStreamIfComplete(r,false,0), "text alone is not completed");
        QTest::qWait(2700);
        check(!r->aborted && host.aiStatus_.busy && host.aiStatus_.reported == 0, "pause longer than former idle threshold stays pending");
        feed(host,r,usage + done);
        check(host.finalizeAiStreamIfComplete(r,false,0), "explicit completion accepted");
        check(host.aiStatus_.knownTotal == 15 && host.aiStatus_.reported == 1, "late usage recorded");
        check(!host.aiSendBtn_->isEnabled(), "send remains locked until reply is processed");
        host.handleAiReplyFinished(r,false,0,0);
        QCoreApplication::processEvents();
        check(host.responses.size() == 1 && !host.aiStatus_.busy, "completed reply processed once");
        check(host.aiStatus_.reported == 1, "readyRead and finished do not double count");
    }
    {
        // A plain-prose question (no envelope) also keeps the task for the answer.
        MainWindow host; Reply* r = begin(host);
        host.aiAgentTask_.begin(QStringLiteral("建立网架"), {});
        const QJsonObject event{{"choices", QJsonArray{QJsonObject{{"delta", QJsonObject{{"content", QStringLiteral("请问跨度是多少？")}}},
                                                                   {"finish_reason", "stop"}}}}};
        feed(host, r, "data: " + QJsonDocument(event).toJson(QJsonDocument::Compact) + "\n\n" + done);
        check(host.finalizeAiStreamIfComplete(r, false, 0), "prose reply completes");
        QCoreApplication::processEvents();
        check(host.aiAgentTask_.awaitingUser() && host.aiAgentTask_.continuesWith(QStringLiteral("30 m")),
              "a prose question waits for the user's answer");
    }
    {
        MainWindow host; Reply* r = begin(host); feed(host,r,delta); r->complete(QNetworkReply::RemoteHostClosedError);
        host.handleAiReplyFinished(r,false,0,3); QCoreApplication::processEvents();
        check(host.responses.empty() && !host.aiStatus_.lastSuccess.isValid(), "interrupted partial response never becomes successful");
        check(!host.aiStatus_.busy && host.aiStatus_.unreported == 1, "interrupted usage unknown and task stops after the retry budget");
    }
    {
        MainWindow host; Reply* r = begin(host); feed(host,r,delta + usage); r->complete();
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.responses.empty() && host.aiStatus_.knownTotal == 15, "missing terminal marker blocks tools but records usage");
        check(host.aiStatus_.busy && host.aiStatus_.title.contains(QStringLiteral("等待重试"))
                  && host.aiStatus_.detail.contains(QStringLiteral("1/3")),
              "an incomplete reply executed nothing and is retried instead of ending the task");
    }
    {
        MainWindow host; Reply* r = begin(host);
        feed(host,r,R"({"error":{"message":"This model's maximum context length is 131072 tokens, however you requested 180000 tokens"}})");
        r->complete(QNetworkReply::ProtocolInvalidOperationError,400);
        host.handleAiReplyFinished(r,false,5,0); QCoreApplication::processEvents();
        check(host.aiHistoryBudgetChars_ == 150000 && host.aiHistoryBudgetReduced_ && host.aiStatus_.busy
                  && host.messages.join(QString()).contains(QStringLiteral("压缩")),
              "context overflow halves the history budget and retries instead of failing");
    }
    {
        MainWindow host; Reply* r = begin(host);
        feed(host,r,R"({"error":{"message":"Invalid max_tokens value, the valid range of max_tokens is [1, 8192]"}})");
        r->complete(QNetworkReply::ProtocolInvalidOperationError,400);
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.aiMaxOutputTokens_ == 8192 && host.aiStatus_.busy, "rejected max_tokens adopts the provider limit and retries");
    }
    {
        MainWindow host; Reply* r = begin(host); feed(host,r,R"({"error":{"message":"invalid request"}})");
        r->complete(QNetworkReply::ProtocolInvalidOperationError,400);
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.aiHistoryBudgetChars_ == 300000 && !host.aiHistoryBudgetReduced_ && host.aiMaxOutputTokens_ == 100000 && !host.aiStatus_.busy,
              "an unrelated 400 does not shrink budgets");
    }
    {
        // Native function calling: a turn with tool calls and no text is complete.
        MainWindow host; Reply* r = begin(host);
        gt::ai::attachNativeCollector(r); r->setProperty("cgcsAiNative", true);
        feed(host,r,"data: {\"choices\":[{\"delta\":{\"reasoning_content\":\"思考\"}}]}\n\n");
        check(host.aiStatus_.title == QStringLiteral("模型思考中") && host.aiStatus_.detail.contains(QStringLiteral("已思考约 2 字"))
                  && host.reasoningShown.isEmpty(),
              "by default reasoning only updates the status line, not the chat");
        feed(host,r,"data: {\"choices\":[{\"delta\":{\"tool_calls\":[{\"index\":0,\"id\":\"call_1\",\"function\":{\"name\":\"query__model_summary\",\"arguments\":\"{}\"}}]}}]}\n\n"
                    "data: {\"choices\":[{\"delta\":{},\"finish_reason\":\"tool_calls\"}]}\n\n" + done);
        check(host.finalizeAiStreamIfComplete(r,false,0), "a tool-call-only native turn completes");
        check(host.aiPendingNativeTurn_.valid && host.aiPendingNativeTurn_.calls.size() == 1
                  && host.aiPendingNativeTurn_.calls[0].id == QStringLiteral("call_1")
                  && host.aiPendingNativeTurn_.reasoning == QStringLiteral("思考"),
              "the structured turn is handed to the runtime with reasoning for pass-back");
        check(host.aiStatus_.lastSuccess.isValid(), "finish_reason tool_calls is a successful end");
        check(host.aiStatus_.title != QStringLiteral("模型思考中"), "status leaves the thinking phase once tool calls arrive");
    }
    {
        MainWindow host; host.aiShowReasoning_ = true; Reply* r = begin(host);
        gt::ai::attachNativeCollector(r); r->setProperty("cgcsAiNative", true);
        feed(host,r,"data: {\"choices\":[{\"delta\":{\"reasoning_content\":\"先\"}}]}\n\n"
                    "data: {\"choices\":[{\"delta\":{\"reasoning_content\":\"查询\"}}]}\n\n");
        check(host.reasoningShown == QStringLiteral("先查询"), "the full reasoning is streamed only when enabled");
    }
    {
        // Native reply text is prose for the user: shown while it arrives and
        // withdrawn once the finished reply is handled.
        MainWindow host; Reply* r = begin(host);
        gt::ai::attachNativeCollector(r); r->setProperty("cgcsAiNative", true);
        feed(host,r,delta);
        check(host.replyShown == QStringLiteral("hello"), "the first chunk of a native reply is shown at once");
        feed(host,r,delta);
        check(host.replyShown == QStringLiteral("hellohello"), "the preview grows with the reply");
        feed(host,r,"data: {\"choices\":[{\"delta\":{},\"finish_reason\":\"stop\"}]}\n\n" + done);
        check(host.finalizeAiStreamIfComplete(r,false,0), "the native prose reply completes");
        QCoreApplication::processEvents();
        check(host.replyShown.isEmpty() && host.replyDiscards == 1 && host.responses.size() == 1,
              "the preview is withdrawn when the reply is handled");
    }
    {
        MainWindow host; Reply* r = begin(host);
        feed(host,r,delta);
        check(host.replyShown.isEmpty(), "the text protocol's JSON envelope is never previewed as reply text");
        r->complete();
    }
    {
        MainWindow host; Reply* r = begin(host);
        gt::ai::attachNativeCollector(r); r->setProperty("cgcsAiNative", true);
        feed(host,r,delta); r->complete(QNetworkReply::RemoteHostClosedError);
        host.handleAiReplyFinished(r,false,0,3); QCoreApplication::processEvents();
        check(host.replyShown.isEmpty() && host.replyDiscards == 1, "the preview of an interrupted reply does not stay in the chat");
    }
    {
        // Responses API: tool arguments and reasoning summaries stream as
        // "delta" strings too, but only output text is the reply.
        MainWindow host; Reply* r = begin(host);
        gt::ai::attachNativeCollector(r); r->setProperty("cgcsAiNative", true);
        feed(host,r,QStringLiteral("data: {\"type\":\"response.output_text.delta\",\"delta\":\"先查询\"}\n\n"
                                   "data: {\"type\":\"response.function_call_arguments.delta\",\"delta\":\"{\\\"a\\\":1}\"}\n\n"
                                   "data: {\"type\":\"response.reasoning_summary_text.delta\",\"delta\":\"想一想\"}\n\n").toUtf8());
        check(gt::ai::replyStreamBuffer(r)->text == QStringLiteral("先查询") && host.replyShown == QStringLiteral("先查询"),
              "Responses tool arguments and reasoning deltas are not reply text");
        r->complete();
    }
    {
        MainWindow host; Reply* r = begin(host);
        gt::ai::attachNativeCollector(r); r->setProperty("cgcsAiNative", true);
        feed(host,r,R"({"error":{"message":"This model does not support tools"}})");
        r->complete(QNetworkReply::ProtocolInvalidOperationError,400);
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.aiNativeToolsUnsupported_ && host.aiStatus_.busy, "tools rejected by the server fall back to the text protocol and retry");
    }
    {
        // A model without image input: stop and say so, instead of retrying
        // without the picture and letting the model guess at it.
        MainWindow host; Reply* r = begin(host);
        gt::ai::attachNativeCollector(r); r->setProperty("cgcsAiNative", true); r->setProperty("cgcsAiHasImages", true);
        feed(host,r,R"({"error":{"message":"Invalid content type. image_url is only supported by certain models."}})");
        r->complete(QNetworkReply::ProtocolInvalidOperationError,400);
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.aiImageInputUnsupported_ && !host.aiStatus_.busy && host.aiStatus_.title == QStringLiteral("模型不支持图片输入")
                  && host.messages.size() == 1 && host.messages.first().contains(QStringLiteral("不支持图片输入")),
              "a rejected image ends the run with advice to switch models");
    }
    {
        // The same error text on a request without images is not this case.
        MainWindow host; Reply* r = begin(host);
        feed(host,r,R"({"error":{"message":"Invalid content type. image_url is only supported by certain models."}})");
        r->complete(QNetworkReply::ProtocolInvalidOperationError,400);
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(!host.aiImageInputUnsupported_, "requests without images never set the image flag");
    }
    {
        MainWindow host; Reply* r = begin(host);
        host.aiNativeTranscript_.appendUser(QStringLiteral("旧任务"));
        host.aiNativeTranscript_.appendAssistant(gt::ai::NativeTurn{true, QStringLiteral("旧回复"), {}, {}, {}});
        host.aiNativeTranscript_.appendUser(QStringLiteral("新任务"));
        gt::ai::attachNativeCollector(r); r->setProperty("cgcsAiNative", true);
        feed(host,r,R"({"error":{"message":"Missing `reasoning_content` field in the assistant message at message index 2"}})");
        r->complete(QNetworkReply::ProtocolInvalidOperationError,400);
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.aiNativeTranscript_.messages().size() == 1 && host.aiStatus_.busy,
              "history the server refuses is dropped up to the latest user message and the request retried");
    }
    {
        MainWindow host; Reply* r = begin(host);
        feed(host,r,R"({"error":{"message":"Unsupported parameter: 'max_tokens' is not supported with this model. Use 'max_completion_tokens' instead."}})");
        r->complete(QNetworkReply::ProtocolInvalidOperationError,400);
        host.handleAiReplyFinished(r,true,0,0); QCoreApplication::processEvents();
        check(host.aiUseMaxCompletionTokens_ && host.aiMaxOutputTokens_ == 100000,
              "max_completion_tokens switch applies (even to connection tests) without shrinking the limit");
    }
    {
        MainWindow host; Reply* r = begin(host);
        feed(host,r,R"({"error":{"message":"Unsupported value: 'temperature' does not support 0.2 with this model."}})");
        r->complete(QNetworkReply::ProtocolInvalidOperationError,400);
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.aiOmitTemperature_, "unsupported temperature is dropped");
    }
    {
        MainWindow host; Reply* r = begin(host); feed(host,r,delta + done);
        host.aiStopRequested_ = true; r->complete();
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.responses.empty() && host.stopReports == 1 && !host.aiStatus_.busy,
              "a user stop discards the reply in flight and reports once");
    }
    {
        MainWindow host; Reply* r = begin(host);
        feed(host,r,delta + "data: {\"choices\":[{\"finish_reason\":\"length\"}]}\n" + done);
        check(!host.finalizeAiStreamIfComplete(r,false,0), "length limit not successful even with DONE");
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.responses.empty(), "truncated model text never executes");
    }
    {
        MainWindow host; Reply* r = begin(host);
        feed(host,r,"data: {\"type\":\"response.incomplete\",\"response\":{\"usage\":{\"total_tokens\":7}}}\n");
        host.finalizeAiStreamIfComplete(r,false,0); host.handleAiReplyFinished(r,false,0,0);
        check(host.aiStatus_.knownTotal == 7 && !host.aiStatus_.lastSuccess.isValid(), "failed Responses event preserves usage without success");
    }
    {
        MainWindow host; Reply* r = begin(host);
        feed(host,r,delta + "data: {\"choices\":[{\"finish_reason\":\"stop\"}]}\n"); r->complete();
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.responses.size() == 1 && host.aiStatus_.unreported == 1, "normal HTTP end with explicit stop supported");
    }
    {
        MainWindow host; Reply* r = begin(host);
        feed(host,r,R"({"model":"actual-model","output_text":"ok","usage":{"input_tokens":0,"output_tokens":0,"total_tokens":0}})"); r->complete();
        host.handleAiReplyFinished(r,false,0,0); QCoreApplication::processEvents();
        check(host.responses.size() == 1 && host.aiStatus_.reported == 1 && host.aiStatus_.knownTotal == 0, "nonstream JSON zero usage accepted");
        check(host.aiStatus_.returnedModel == QStringLiteral("actual-model"), "actual response model shown separately");
    }
    {
        MainWindow host; Reply* r = begin(host); feed(host,r,R"({"error":{"message":"bad key"}})"); r->complete();
        host.handleAiReplyFinished(r,true,0,0); QCoreApplication::processEvents();
        check(!host.aiStatus_.lastSuccess.isValid() && host.aiStatus_.title != QStringLiteral("连接测试通过"), "HTTP 200 error cannot pass connection test");
    }
    {
        MainWindow host; Reply* r = begin(host); feed(host,r,"{}"); r->complete();
        host.handleAiReplyFinished(r,true,0,0);
        check(!host.aiStatus_.lastSuccess.isValid() && !host.aiStatus_.busy, "empty response cannot pass test");
    }
    {
        MainWindow host; Reply* r = begin(host); feed(host,r,delta + done); r->complete(QNetworkReply::ServiceUnavailableError,503);
        check(!host.finalizeAiStreamIfComplete(r,true,0), "HTTP failure cannot be overridden by a done marker");
        host.handleAiReplyFinished(r,true,0,2);
        check(!host.aiStatus_.lastSuccess.isValid(), "failed HTTP never verifies connection");
    }
    {
        MainWindow host; Reply* r = begin(host); r->complete(QNetworkReply::AuthenticationRequiredError,401);
        host.handleAiReplyFinished(r,true,0,2);
        check(host.aiStatus_.detail.contains(QStringLiteral("密钥无效")), "authentication failure explains remedy");
    }
    {
        MainWindow host; Reply* r = begin(host); r->setProperty("cgcsAiTimedOut",true); r->complete(QNetworkReply::OperationCanceledError,0);
        host.handleAiReplyFinished(r,false,0,3);
        check(host.aiStatus_.title == QStringLiteral("请求超时") && host.aiStatus_.unreported == 1, "timeout final state and unknown usage");
    }
    {
        MainWindow host; Reply* r = begin(host); r->complete(QNetworkReply::ServiceUnavailableError,503);
        host.handleAiReplyFinished(r,false,0,0);
        check(host.aiStatus_.busy && !host.aiSendBtn_->isEnabled() && host.aiStatus_.detail.contains(QStringLiteral("1/3")), "retry delay locks input and names attempt");
    }
    {
        MainWindow host; host.setAiActivity(QStringLiteral("执行工具"),QStringLiteral("当前命令：project.import_workflow"));
        Reply* r = new Reply(&host); r->buffer=R"({"data":[{"id":"other"}]})";
        r->setProperty("cgcsAiModelListEndpoint",host.aiEndpointUrl()); r->complete();
        host.handleAiModelListFinished(r,false,0);
        check(host.aiStatus_.title == QStringLiteral("执行工具") && !host.aiModelCombo_->isEnabled(), "background model list cannot overwrite busy status");
    }
    // Real widget geometry and live details. This is also the reproducible visual fixture.
    for(int retry:{0,3}) {
        MainWindow host;Reply* r=begin(host);r->setProperty("cgcsAiGuidePackHints",QStringList{"import_workflow"});
        feed(host,r,QByteArray("data: {\"choices\":[{\"delta\":{},\"finish_reason\":\"stop\"}]}\n\n")+usage+done);r->complete();
        host.handleAiReplyFinished(r,false,4,retry);
        check(host.responses.isEmpty(),"empty provider output never executes a tool or reports completion");
        check(host.aiStatus_.knownTotal==15,"empty completed reply retains provider usage");
        check(retry==0 ? host.aiStatus_.busy&&host.aiStatus_.title.contains(QStringLiteral("正在重试"))
                       : !host.aiStatus_.busy&&host.aiStatus_.title.contains(QStringLiteral("暂停")),"empty import replies retry within a strict limit then pause");
    }
    StatusState state;
    state.configure(QStringLiteral("https://example.invalid/v1/responses"),QStringLiteral("示例模型"));
    state.beginRequest(QStringLiteral("任务请求 · 第 3 轮 · 重试 0/2"),QStringLiteral("示例模型"));
    state.finishRequest(true,200,tokenUsage(json(R"({"usage":{"input_tokens":2400,"output_tokens":380,"total_tokens":2780}})")));
    state.setPhase(QStringLiteral("等待用户确认"), QStringLiteral("导入到“单位”步骤：资料未明确长度单位，请在确认弹窗中选择 m 或 mm。"), QColor(230,179,82),true);
    QPalette palette; palette.setColor(QPalette::Window,QColor("#1b222b")); palette.setColor(QPalette::WindowText,QColor("#d9e4ef"));
    palette.setColor(QPalette::Base,QColor("#18212b")); palette.setColor(QPalette::Text,QColor("#d9e4ef"));
    palette.setColor(QPalette::Button,QColor("#2b3b4f")); palette.setColor(QPalette::ButtonText,QColor("#d9e4ef")); app.setPalette(palette);
    StatusWidget widget(&state); widget.resize(530,146); widget.show(); QCoreApplication::processEvents();
    check(widget.height() >= 104 && widget.findChild<QPushButton*>()->height() >= 28, "enlarged status area and detail button");
    widget.findChild<QPushButton*>()->click(); QCoreApplication::processEvents();
    auto* dialog = widget.findChild<QDialog*>();
    check(dialog && dialog->isVisible() && !dialog->isModal(), "details opens without blocking task");
    state.setPhase(QStringLiteral("本轮执行完成"),QStringLiteral("导出和校验均已完成。"),QColor(89,194,138),false);
    widget.refresh();
    check(dialog->findChild<QPlainTextEdit*>()->toPlainText().contains(QStringLiteral("本轮执行完成")), "open details refreshes with real state");
    auto* detailText = dialog->findChild<QPlainTextEdit*>();
    dialog->resize(460,380); QCoreApplication::processEvents();
    detailText->verticalScrollBar()->setValue(detailText->verticalScrollBar()->maximum());
    const int oldScroll = detailText->verticalScrollBar()->value();
    state.httpStatus = 201; widget.refresh();
    check(detailText->verticalScrollBar()->value() == oldScroll, "live update preserves reading position");
    dialog->resize(640,560);
    if (argc > 1) {
        state.setPhase(QStringLiteral("等待用户确认"), QStringLiteral("导入到“单位”步骤：资料未明确长度单位，请在确认弹窗中选择 m 或 mm。"), QColor(230,179,82),true);
        widget.refresh(); QCoreApplication::processEvents();
        check(widget.grab().save(QString::fromLocal8Bit(argv[1])), "save status preview");
        if (argc > 2) check(dialog->grab().save(QString::fromLocal8Bit(argv[2])), "save details preview");
    }
    std::cout << "PASS " << checks << " checks\n";
}
