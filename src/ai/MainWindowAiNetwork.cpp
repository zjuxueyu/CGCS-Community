#include "MainWindow.h"
#include "ai/AiToolHelpers.h"

#include <QComboBox>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QDateTime>
#include <QJsonParseError>
#include <QMessageBox>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QPushButton>
#include <QRegularExpression>
#include <QSignalBlocker>
#include <QTimer>
#include <QUrl>

#include <algorithm>

namespace {

constexpr QLatin1StringView kAiNotConnectedMessage("未连接语言模型");
constexpr int kAiNetworkMaxRetries = 3;
// A streaming request is only abandoned when the server stops sending data
// for this long; long generations that keep streaming are never cut off.
constexpr qint64 kAiIdleTimeoutMs = 240000;
constexpr qint64 kAiTotalTimeoutMs = 30 * 60 * 1000;
constexpr qsizetype kAiMinHistoryBudgetChars = 20000;

// 状态行前缀：普通任务请求不加（轮次与“重试 0/3”只进状态详情），失败重试时才写“重试 n/3”。
QString aiRequestStatusPrefix(bool connectionTest, int networkRetry) {
    QString prefix = connectionTest ? QStringLiteral("连接测试 · ") : QString();
    if (networkRetry > 0) {
        prefix += QStringLiteral("重试 %1/%2 · ").arg(networkRetry).arg(kAiNetworkMaxRetries);
    }
    return prefix;
}

int aiNetworkRetryDelayMs(int nextRetry) {
    return nextRetry <= 1 ? 1000 : nextRetry == 2 ? 3000 : 8000;
}

// Per-reply native tool-call accumulator, owned by the reply.
gt::ai::NativeStreamCollector* nativeCollector(QNetworkReply* reply) {
    return gt::ai::findNativeCollector(reply);
}

bool nativeReplyHasToolCalls(QNetworkReply* reply) {
    const auto* collector = nativeCollector(reply);
    return collector != nullptr && collector->hasToolCalls();
}

void markAiReplyActivity(QNetworkReply* reply) {
    reply->setProperty("cgcsAiLastActivityMs", QDateTime::currentMSecsSinceEpoch());
}

// Abort only on silence (or a very long total), never on a long but live stream.
void armAiReplyWatchdog(QNetworkReply* reply) {
    markAiReplyActivity(reply);
    reply->setProperty("cgcsAiStartedMs", QDateTime::currentMSecsSinceEpoch());
    auto* watchdog = new QTimer(reply);
    watchdog->setInterval(5000);
    QObject::connect(watchdog, &QTimer::timeout, reply, [reply]() {
        if (reply->isFinished()) return;
        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        const qint64 idle = now - reply->property("cgcsAiLastActivityMs").toLongLong();
        const qint64 total = now - reply->property("cgcsAiStartedMs").toLongLong();
        if (idle > kAiIdleTimeoutMs || total > kAiTotalTimeoutMs) {
            reply->setProperty("cgcsAiTimedOut", true);
            reply->abort();
        }
    });
    watchdog->start();
}

// Providers reject oversized max_tokens with a 400 that often states the valid range.
int rejectedMaxTokensLimit(int httpStatus, const QString& body) {
    if (httpStatus != 400 && httpStatus != 422) return 0;
    const QString lower = body.toLower();
    if (!lower.contains(QStringLiteral("max_tokens")) && !lower.contains(QStringLiteral("max_output_tokens"))
        && !lower.contains(QStringLiteral("max_completion_tokens"))) {
        return 0;
    }
    static const QRegularExpression range(QStringLiteral(R"(\[\s*\d+\s*,\s*(\d+)\s*\])"));
    const auto match = range.match(lower);
    const int parsed = match.hasMatch() ? match.captured(1).toInt() : 0;
    return parsed > 0 ? parsed : 8192;
}

bool isRetryableAiHttpStatus(int statusCode) {
    return statusCode == 408
           || statusCode == 429
           || statusCode == 500
           || statusCode == 502
           || statusCode == 503
           || statusCode == 504;
}

bool isRetryableAiNetworkFailure(QNetworkReply::NetworkError error,
                                 int statusCode,
                                 bool timedOut) {
    if (timedOut) {
        return true;
    }
    if (statusCode > 0) {
        return isRetryableAiHttpStatus(statusCode);
    }
    switch (error) {
    case QNetworkReply::RemoteHostClosedError:
    case QNetworkReply::TimeoutError:
    case QNetworkReply::TemporaryNetworkFailureError:
    case QNetworkReply::NetworkSessionFailedError:
    case QNetworkReply::ProxyConnectionClosedError:
    case QNetworkReply::ProxyTimeoutError:
    case QNetworkReply::UnknownNetworkError:
    case QNetworkReply::UnknownProxyError:
    case QNetworkReply::UnknownServerError:
        return true;
    default:
        return false;
    }
}

QString aiRequestFailureDescription(int httpStatus, QNetworkReply::NetworkError error) {
    switch (httpStatus) {
    case 401: return QStringLiteral("HTTP 401：密钥无效或已过期，请检查 API Key。");
    case 403: return QStringLiteral("HTTP 403：服务端拒绝访问，请检查账户或模型权限。");
    case 404: return QStringLiteral("HTTP 404：接口或模型不存在，请检查配置地址及模型名。");
    case 429: return QStringLiteral("HTTP 429：服务端限流或额度受限，请稍后重试并检查服务账户。");
    default:
        if (httpStatus >= 500) return QStringLiteral("HTTP %1：服务端暂时无法处理请求，请稍后重试。").arg(httpStatus);
        if (httpStatus > 0) return QStringLiteral("HTTP %1：请求未成功，请检查接口与模型配置。").arg(httpStatus);
        return QStringLiteral("未收到 HTTP 响应（网络错误 %1），请检查网络、服务地址或代理设置。").arg(static_cast<int>(error));
    }
}

void appendUnique(QStringList* values, const QString& value) {
    if (values == nullptr) {
        return;
    }
    const QString trimmed = value.trimmed();
    if (!trimmed.isEmpty() && !values->contains(trimmed)) {
        values->push_back(trimmed);
    }
}

QStringList stringArrayFromJson(const QJsonValue& value) {
    QStringList result;
    const QJsonArray array = value.toArray();
    for (const QJsonValue& item : array) {
        appendUnique(&result, item.toString());
    }
    return result;
}

void collectAiStreamTextFragments(const QJsonValue& value, QStringList* fragments, int depth = 0) {
    if (fragments == nullptr || depth > 8 || value.isUndefined() || value.isNull()) {
        return;
    }
    if (value.isString()) {
        return;
    }
    if (value.isArray()) {
        const QJsonArray array = value.toArray();
        for (const QJsonValue& item : array) {
            collectAiStreamTextFragments(item, fragments, depth + 1);
        }
        return;
    }
    if (!value.isObject()) {
        return;
    }

    const QJsonObject object = value.toObject();
    static const QStringList textKeys = {
        QStringLiteral("output_text"),
        QStringLiteral("delta"),
        QStringLiteral("text"),
        QStringLiteral("content")
    };
    for (const QString& key : textKeys) {
        const QJsonValue textValue = object.value(key);
        if (textValue.isString()) {
            const QString text = textValue.toString();
            if (!text.isEmpty()) {
                fragments->push_back(text);
            }
        }
    }

    static const QStringList childKeys = {
        QStringLiteral("response"),
        QStringLiteral("output"),
        QStringLiteral("item"),
        QStringLiteral("message"),
        QStringLiteral("content"),
        QStringLiteral("choices"),
        QStringLiteral("delta")
    };
    for (const QString& key : childKeys) {
        collectAiStreamTextFragments(object.value(key), fragments, depth + 1);
    }
}

} // namespace

void MainWindow::finishAiRequestStatus(QNetworkReply* reply, bool success, const gt::ai::TokenUsage& usage) {
    if (!reply || reply->property("cgcsAiStatusRecorded").toBool()) return;
    reply->setProperty("cgcsAiStatusRecorded", true);
    const int httpStatus = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    const QString returnedModel = reply->property("cgcsAiReturnedModel").toString();
    aiStatus_.finishRequest(success, httpStatus, usage, returnedModel);
    updateAiTokenUsageLabel();
    if (!reply->property("cgcsAiConnectionTest").toBool()) {
        recordAiTraceEvent(QStringLiteral("llm_request_finished"), QJsonObject{
            {QStringLiteral("requestKind"), aiStatus_.requestKind},
            {QStringLiteral("agentLoopDepth"), reply->property("cgcsAiAgentLoopDepth").toInt()},
            {QStringLiteral("networkRetry"), reply->property("cgcsAiNetworkRetry").toInt()},
            {QStringLiteral("configuredModel"), aiStatus_.configuredModel},
            {QStringLiteral("returnedModel"), returnedModel},
            {QStringLiteral("nativeTools"), reply->property("cgcsAiNative").toBool()},
            {QStringLiteral("success"), success},
            {QStringLiteral("httpStatus"), httpStatus},
            {QStringLiteral("elapsedMs"), aiStatus_.requestElapsed},
            {QStringLiteral("receivedBytes"), aiStatus_.receivedBytes},
            {QStringLiteral("loadedGuidePacks"), QJsonArray::fromStringList(aiLoadedGuidePacks_)},
            {QStringLiteral("usage"), QJsonObject{
                {QStringLiteral("hasUsage"), usage.hasUsage},
                {QStringLiteral("inputTokens"), usage.inputTokens},
                {QStringLiteral("outputTokens"), usage.outputTokens},
                {QStringLiteral("totalTokens"), usage.totalTokens},
                {QStringLiteral("cachedInputTokens"), usage.cachedInputTokens}
            }}
        });
    }
}

void MainWindow::processAiStreamChunk(QNetworkReply* reply, const QByteArray& chunk) {
    if (reply == nullptr || chunk.isEmpty()) {
        return;
    }

    gt::ai::ReplyStreamBuffer& stream = *gt::ai::replyStreamBuffer(reply);
    stream.raw += chunk;
    stream.pending += chunk;
    const qsizetype textSizeBefore = stream.text.size();

    auto visibleThinkingFromPartialJson = [](const QString& text, qsizetype from) {
        QStringList items;
        static const QRegularExpression arrayPattern(
            QStringLiteral("\"thinking\"\\s*:\\s*\\[(.*?)(?:\\]\\s*,\\s*\"toolCalls\"|\\]\\s*,\\s*\"final\"|\\])"),
            QRegularExpression::DotMatchesEverythingOption);
        QRegularExpressionMatch arrayMatch = arrayPattern.match(text, from);
        if (arrayMatch.hasMatch()) {
            const QString body = arrayMatch.captured(1);
            static const QRegularExpression stringPattern(QStringLiteral("\"((?:\\\\.|[^\"\\\\])*)\""));
            QRegularExpressionMatchIterator it = stringPattern.globalMatch(body);
            while (it.hasNext()) {
                QString item = it.next().captured(1);
                item.replace(QStringLiteral("\\n"), QStringLiteral("\n"));
                item.replace(QStringLiteral("\\\""), QStringLiteral("\""));
                item.replace(QStringLiteral("\\/"), QStringLiteral("/"));
                item.replace(QStringLiteral("\\\\"), QStringLiteral("\\"));
                item = item.trimmed();
                if (!item.isEmpty()) {
                    items.push_back(item);
                }
            }
        } else {
            static const QRegularExpression scalarPattern(
                QStringLiteral("\"thinking\"\\s*:\\s*\"((?:\\\\.|[^\"\\\\])*)\""),
                QRegularExpression::DotMatchesEverythingOption);
            QRegularExpressionMatch scalarMatch = scalarPattern.match(text, from);
            if (scalarMatch.hasMatch()) {
                QString item = scalarMatch.captured(1);
                item.replace(QStringLiteral("\\n"), QStringLiteral("\n"));
                item.replace(QStringLiteral("\\\""), QStringLiteral("\""));
                item.replace(QStringLiteral("\\/"), QStringLiteral("/"));
                item.replace(QStringLiteral("\\\\"), QStringLiteral("\\"));
                if (!item.trimmed().isEmpty()) {
                    items.push_back(item.trimmed());
                }
            }
        }
        if (items.isEmpty()) {
            return QString();
        }
        return items.join(QLatin1Char('\n'));
    };
    // Text protocol: the "thinking" array is extracted live. Only newly
    // received text is searched for its key, and scanning stops once the
    // envelope has moved on to toolCalls/final.
    auto liveThinking = [&stream, &visibleThinkingFromPartialJson]() {
        if (stream.thinkingClosed) return QString();
        if (stream.thinkingKeyAt < 0) {
            const qsizetype from = std::max<qsizetype>(0, stream.thinkingSearchedTo - 16);
            stream.thinkingKeyAt = stream.text.indexOf(QStringLiteral("\"thinking\""), from);
            stream.thinkingSearchedTo = stream.text.size();
            if (stream.thinkingKeyAt < 0) return QString();
        }
        const QString thinking = visibleThinkingFromPartialJson(stream.text, stream.thinkingKeyAt);
        if (stream.text.indexOf(QStringLiteral("\"toolCalls\""), stream.thinkingKeyAt) >= 0
            || stream.text.indexOf(QStringLiteral("\"final\""), stream.thinkingKeyAt) >= 0) {
            stream.thinkingClosed = true;
        }
        return thinking;
    };

    while (true) {
        const int lineEnd = stream.pending.indexOf('\n');
        if (lineEnd < 0) {
            break;
        }
        QByteArray line = stream.pending.left(lineEnd);
        stream.pending.remove(0, lineEnd + 1);
        if (line.endsWith('\r')) {
            line.chop(1);
        }
        line = line.trimmed();
        if (line.isEmpty() || line.startsWith(':')) {
            continue;
        }
        if (line.startsWith("event:")) {
            reply->setProperty("cgcsAiStreamEvent", QString::fromUtf8(line.mid(6).trimmed()));
            continue;
        }
        if (!line.startsWith("data:")) {
            continue;
        }

        const QByteArray data = line.mid(5).trimmed();
        if (data.isEmpty()) {
            continue;
        }
        if (data == "[DONE]") {
            reply->setProperty("cgcsAiStreamDone", true);
            continue;
        }

        QJsonParseError parseError;
        const QJsonDocument doc = QJsonDocument::fromJson(data, &parseError);
        if (parseError.error != QJsonParseError::NoError || !doc.isObject()) {
            continue;
        }
        const QJsonObject object = doc.object();
        const QString type = object.value(QStringLiteral("type")).toString();
        const QString eventName = reply->property("cgcsAiStreamEvent").toString();
        const auto responseObject = object.value(QStringLiteral("response")).toObject();
        const QString returnedModel = responseObject.value(QStringLiteral("model")).toString(object.value(QStringLiteral("model")).toString());
        if (!returnedModel.isEmpty()) reply->setProperty("cgcsAiReturnedModel", returnedModel);
        const QString responseStatus = responseObject.value(QStringLiteral("status")).toString();
        if (type == QStringLiteral("error") || eventName == QStringLiteral("error")
            || type == QStringLiteral("response.failed") || eventName == QStringLiteral("response.failed")
            || type == QStringLiteral("response.incomplete") || eventName == QStringLiteral("response.incomplete")
            || responseStatus == QStringLiteral("failed") || responseStatus == QStringLiteral("incomplete")
            || object.value(QStringLiteral("error")).isObject()) {
            reply->setProperty("cgcsAiStreamFailure", QStringLiteral("服务端报告生成失败或回复不完整，请重试或调整请求。"));
        }
        for (const QJsonValue& choiceValue : object.value(QStringLiteral("choices")).toArray()) {
            const QString reason = choiceValue.toObject().value(QStringLiteral("finish_reason")).toString();
            // "tool_calls" is the normal end of a native function-calling turn.
            if (reason == QStringLiteral("stop") || reason == QStringLiteral("tool_calls")
                || reason == QStringLiteral("function_call")) {
                reply->setProperty("cgcsAiFinishReasonSeen", true);
            } else if (!reason.isEmpty()) {
                reply->setProperty("cgcsAiStreamFailure",
                    QStringLiteral("模型未正常完成文本回复，结束原因：%1。").arg(reason));
            }
        }
        if (auto* collector = nativeCollector(reply)) {
            if (object.contains(QStringLiteral("choices"))) {
                const QString reasoning = collector->consumeChatChunk(object);
                if (!reasoning.isEmpty()) {
                    // Only the amount is shown by default (status line); the
                    // full chain of thought is optional and off by default.
                    reply->setProperty("cgcsAiReasoningChars",
                                       reply->property("cgcsAiReasoningChars").toInt() + static_cast<int>(reasoning.size()));
                    if (aiShowReasoning_) {
                        // The first chunk of each reply opens a new block; the rest extend it.
                        const bool first = !reply->property("cgcsAiReasoningShown").toBool();
                        reply->setProperty("cgcsAiReasoningShown", true);
                        appendAiReasoningStream(reasoning, first);
                    }
                }
            } else {
                collector->consumeResponsesEvent(type.isEmpty() ? eventName : type, object);
            }
        }
        if (object.contains(QStringLiteral("choices"))) {
            AiTokenUsage usage = extractAiTokenUsage(object);
            if (usage.hasUsage) {
                reply->setProperty("cgcsAiUsageInputTokens", usage.inputTokens);
                reply->setProperty("cgcsAiUsageOutputTokens", usage.outputTokens);
                reply->setProperty("cgcsAiUsageTotalTokens", usage.totalTokens);
                reply->setProperty("cgcsAiUsageCachedInputTokens", usage.cachedInputTokens);
                reply->setProperty("cgcsAiUsageAvailable", true);
            }
        }

        QString delta = object.value(QStringLiteral("delta")).toString();
        if (delta.isEmpty()) {
            delta = object.value(QStringLiteral("text")).toString();
        }
        if (delta.isEmpty()) {
            delta = object.value(QStringLiteral("content")).toString();
        }
        if (delta.isEmpty()) {
            delta = object.value(QStringLiteral("message")).toObject().value(QStringLiteral("content")).toString();
        }
        if (delta.isEmpty()) {
            const QJsonArray choices = object.value(QStringLiteral("choices")).toArray();
            for (const QJsonValue& choiceValue : choices) {
                const QJsonObject choice = choiceValue.toObject();
                const QJsonObject choiceDelta = choice.value(QStringLiteral("delta")).toObject();
                delta += choiceDelta.value(QStringLiteral("content")).toString();
                delta += choice.value(QStringLiteral("message")).toObject().value(QStringLiteral("content")).toString();
                delta += choice.value(QStringLiteral("text")).toString();
            }
        }
        // Responses API: function-call arguments and reasoning summaries
        // stream as "delta" strings too. Only output text is reply text.
        const QString responsesEvent = type.isEmpty() ? eventName : type;
        if (responsesEvent.startsWith(QStringLiteral("response."))
            && !responsesEvent.contains(QStringLiteral("output_text")) && !responsesEvent.contains(QStringLiteral("refusal"))
            && !responsesEvent.startsWith(QStringLiteral("response.text."))
            && !responsesEvent.contains(QStringLiteral("message"))
            && responsesEvent != QStringLiteral("response.completed") && responsesEvent != QStringLiteral("response.done")) {
            delta.clear();
        }
        if (delta.isEmpty()
            && (type.contains(QStringLiteral("output_text"), Qt::CaseInsensitive)
                || type.contains(QStringLiteral("message"), Qt::CaseInsensitive)
                || eventName.contains(QStringLiteral("output_text"), Qt::CaseInsensitive)
                || eventName.contains(QStringLiteral("message"), Qt::CaseInsensitive))) {
            QStringList fragments;
            collectAiStreamTextFragments(object, &fragments);
            delta = fragments.join(QString());
        }
        if (!delta.isEmpty()
            && (type.contains(QStringLiteral("delta"), Qt::CaseInsensitive)
                || eventName.contains(QStringLiteral("delta"), Qt::CaseInsensitive)
                || object.contains(QStringLiteral("choices")))) {
            stream.text += delta;
            const QString thinking = liveThinking();
            if (!thinking.isEmpty() && thinking.size() > aiDisplayedThinkingText_.size()) {
                const QString deltaThinking = thinking.mid(aiDisplayedThinkingText_.size()).trimmed();
                if (!deltaThinking.isEmpty()) {
                    appendAiThinkingDelta(deltaThinking);
                }
                aiDisplayedThinkingText_ = thinking;
            }
        }
        if (!delta.isEmpty()
            && (type == QStringLiteral("response.output_text.done")
                || eventName == QStringLiteral("response.output_text.done")
                || type == QStringLiteral("response.text.done")
                || eventName == QStringLiteral("response.text.done"))) {
            stream.text = delta;
        }

        if (type == QStringLiteral("response.completed")
            || eventName == QStringLiteral("response.completed")
            || type == QStringLiteral("response.done")
            || eventName == QStringLiteral("response.done")) {
            const QJsonObject response = object.value(QStringLiteral("response")).toObject();
            AiTokenUsage usage = extractAiTokenUsage(response);
            if (!usage.hasUsage) {
                usage = extractAiTokenUsage(object);
            }
            if (usage.hasUsage) {
                reply->setProperty("cgcsAiUsageInputTokens", usage.inputTokens);
                reply->setProperty("cgcsAiUsageOutputTokens", usage.outputTokens);
                reply->setProperty("cgcsAiUsageTotalTokens", usage.totalTokens);
                reply->setProperty("cgcsAiUsageCachedInputTokens", usage.cachedInputTokens);
                reply->setProperty("cgcsAiUsageAvailable", true);
            }
            QString outputText = response.value(QStringLiteral("output_text")).toString();
            if (outputText.isEmpty()) {
                const QJsonArray output = response.value(QStringLiteral("output")).toArray();
                for (const QJsonValue& outputValue : output) {
                    const QJsonArray content = outputValue.toObject().value(QStringLiteral("content")).toArray();
                    for (const QJsonValue& contentValue : content) {
                        const QString text = contentValue.toObject().value(QStringLiteral("text")).toString();
                        if (!text.isEmpty()) {
                            outputText += text;
                        }
                    }
                }
            }
            if (!outputText.isEmpty()) {
                stream.text = outputText;
            }
            reply->setProperty("cgcsAiStreamDone", true);
        }
    }

    // Native tool calling: the reply text is prose for the user, so it is
    // shown while it arrives. (The text protocol streams a JSON envelope, of
    // which only the thinking array is shown, above.)
    if (stream.text.size() != textSizeBefore && nativeCollector(reply) != nullptr
        && !reply->property("cgcsAiConnectionTest").toBool()) {
        showAiReplyStream(stream.text);
    }
}

void MainWindow::handleAiStreamReadyRead(QNetworkReply* reply) {
    if (reply == nullptr) {
        return;
    }
    const QByteArray chunk = reply->readAll();
    if (!chunk.isEmpty()) markAiReplyActivity(reply);
    aiStatus_.receive(chunk.size());
    aiStatus_.httpStatus = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    processAiStreamChunk(reply, chunk);
    if (!chunk.isEmpty() && aiStatus_.requestActive && !reply->property("cgcsAiStatusRecorded").toBool()) {
        const int reasoningChars = reply->property("cgcsAiReasoningChars").toInt();
        const bool thinking = reasoningChars > 0 && gt::ai::replyStreamBuffer(reply)->text.isEmpty()
                              && !nativeReplyHasToolCalls(reply);
        const QString prefix = aiRequestStatusPrefix(reply->property("cgcsAiConnectionTest").toBool(),
                                                     reply->property("cgcsAiNetworkRetry").toInt());
        if (thinking) {
            setAiActivity(QStringLiteral("模型思考中"),
                          prefix + QStringLiteral("已思考约 %1 字，完成后执行工具或给出回复。").arg(reasoningChars));
        } else {
            setAiActivity(QStringLiteral("正在接收回复"), prefix + QStringLiteral("正在接收模型回复，完成后继续处理。"));
        }
    }
}

bool MainWindow::finalizeAiStreamIfComplete(QNetworkReply* reply, bool connectionTest, int agentLoopDepth) {
    if (reply == nullptr || !reply->property("cgcsAiStreaming").toBool()) {
        return false;
    }
    if (reply->property("cgcsAiStreamHandled").toBool()) {
        return true;
    }
    if (!reply->property("cgcsAiStreamFailure").toString().isEmpty()) {
        if (!reply->isFinished()) reply->abort();
        return false;
    }
    if (!reply->property("cgcsAiStreamDone").toBool()) {
        return false;
    }
    if (reply->error() != QNetworkReply::NoError
        || reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt() >= 400) return false;

    const gt::ai::ReplyStreamBuffer& stream = *gt::ai::replyStreamBuffer(reply);
    const QString streamedText = stream.text.trimmed();
    // A native turn may consist of tool calls only.
    if (streamedText.isEmpty() && !nativeReplyHasToolCalls(reply)) {
        return false;
    }
    const AiTokenUsage usage = extractAiTokenUsageFromStream(stream.raw);
    finishAiRequestStatus(reply, true, usage);
    reply->setProperty("cgcsAiStreamHandled", true);
    if (const auto* collector = nativeCollector(reply)) {
        aiPendingNativeTurn_ = collector->turn(streamedText);
    }

    updateAiConnectionStatus(QStringLiteral("已连接"), QColor(30, 150, 70));
    saveAiConnectionSettings();
    const QStringList guidePackHints = reply->property("cgcsAiGuidePackHints").toStringList();
    scheduleAiResponseTextHandling(streamedText, connectionTest, agentLoopDepth, guidePackHints);
    reply->abort();
    return true;
}

void MainWindow::scheduleAiResponseTextHandling(const QString& responseText,
                                                bool connectionTest,
                                                int agentLoopDepth,
                                                const QStringList& guidePackHints) {
    const QString stableResponseText = responseText;
    const QStringList stableGuidePackHints = guidePackHints;
    QTimer::singleShot(0, this, [this, stableResponseText, connectionTest, agentLoopDepth, stableGuidePackHints]() {
        handleAiResponseText(stableResponseText, connectionTest, agentLoopDepth, stableGuidePackHints);
    });
}

void MainWindow::handleAiResponseText(const QString& responseText,
                                      bool connectionTest,
                                      int agentLoopDepth,
                                      const QStringList& guidePackHints) {
    updateAiConnectionStatus(QStringLiteral("已连接"), QColor(30, 150, 70));
    // The live preview has done its job; what the reply amounts to is shown
    // by the handling below.
    discardAiReplyStream();
    if (connectionTest) {
        setAiActivity(QStringLiteral("连接测试通过"), QStringLiteral("当前模型已返回有效回复，可开始输入任务。"), false, QColor(89, 194, 138));
        appendAiChatMessage(QStringLiteral("系统"), QStringLiteral("AI 连接测试通过。"));
        saveAiConnectionSettings();
        requestAiModelList();
        return;
    }
    if (!handleAiToolEnvelope(responseText, agentLoopDepth, guidePackHints)) {
        if (continueAiImportIfNeeded(agentLoopDepth, guidePackHints)) return;
        // A malformed envelope executed nothing; ask for a corrected one
        // instead of silently ending a long task.
        constexpr int kMaxEnvelopeRepairs = 2;
        if (gt::ai::looksLikeBrokenToolEnvelope(responseText)
            && aiAgentTask_.envelopeRepairs < kMaxEnvelopeRepairs) {
            ++aiAgentTask_.envelopeRepairs;
            appendAiChatMessage(QStringLiteral("思考"),
                                QStringLiteral("回复不是完整的工具指令，未执行任何工具；正在请求 AI 重新输出（%1/%2）。")
                                    .arg(aiAgentTask_.envelopeRepairs).arg(kMaxEnvelopeRepairs));
            sendAiRequest(QStringLiteral(
                              "你上一轮的回复无法解析为 JSON 工具信封（可能被截断、JSON 语法错误，或在 JSON 外夹杂了文字/代码围栏），本轮没有执行任何工具。\n"
                              "请只输出一个合法 JSON 对象：{\"reply\":\"...\",\"thinking\":[...],\"toolCalls\":[...],\"final\":false}。"
                              "字符串内的换行和引号必须转义；如果单批调用很多或参数很长，请拆成更小的批次。"
                              "按任务状态中的计划继续下一步。"),
                          false, agentLoopDepth + 1, 0, guidePackHints);
            return;
        }
        if (responseText.trimmed().startsWith(QLatin1Char('{'))) {
            setAiActivity(QStringLiteral("回复解析失败"), QStringLiteral("收到的内容不是完整工具指令，尚未执行本轮工具。"), false, QColor(235, 112, 112));
            appendAiChatMessage(QStringLiteral("系统"),
                                QStringLiteral("AI 返回了 JSON，但内容未能解析为完整工具指令；已忽略原始 JSON 显示。请重试或让 AI 简化步骤。"));
            return;
        }
        appendAiConversationMemory(QStringLiteral("assistant"), responseText);
        appendAiChatMessage(QStringLiteral("AI"), responseText);
        // Same rule as an envelope without tool calls: a question, or an
        // unfinished plan, means the user's next message continues this task.
        const bool planOpen = aiAgentTask_.hasUnfinishedSteps();
        if (aiAgentTask_.active()
            && ((gt::ai::looksLikeQuestionToUser(responseText) && (!aiAgentTask_.hasPlan() || planOpen)) || planOpen)) {
            aiAgentTask_.setAwaitingUser(responseText.trimmed());
        }
        setAiActivity(QStringLiteral("回复完成"), QStringLiteral("本轮回复已处理，可继续输入指令。"), false, QColor(89, 194, 138));
    } else {
        appendAiChatMessage(QStringLiteral("系统"), QStringLiteral("AI 回复已接收，正在处理工具调用。"));
    }
}

void MainWindow::sendAiRequest(const QString& userMessage,
                               bool connectionTest,
                               int agentLoopDepth,
                               int networkRetry,
                               const QStringList& guidePackHints) {
    const QString endpoint = aiEndpointUrl();
    if (!endpoint.startsWith(QStringLiteral("https://"), Qt::CaseInsensitive)) {
        updateAiConnectionStatus(QStringLiteral("失败"), QColor(200, 50, 50));
        QMessageBox::warning(this, QStringLiteral("AI Assistant"), QString(kAiNotConnectedMessage));
        return;
    }
    const QString key = aiApiKey();
    if (key.isEmpty()) {
        updateAiConnectionStatus(QStringLiteral("缺少密钥"), QColor(200, 50, 50));
        QMessageBox::warning(this, QStringLiteral("AI Assistant"), QString(kAiNotConnectedMessage));
        return;
    }
    if (aiNetworkManager_ == nullptr) {
        aiNetworkManager_ = new QNetworkAccessManager(this);
    }
    // Scheduled continuations and retries arrive here after the user may have
    // pressed stop; never start another round in that case.
    if (!connectionTest && consumeAiStopRequest()) {
        return;
    }
    QNetworkRequest request{QUrl(endpoint)};
    request.setHeader(QNetworkRequest::ContentTypeHeader, QStringLiteral("application/json"));
    request.setRawHeader("Accept", "text/event-stream");
    request.setRawHeader("Authorization", QByteArray("Bearer ") + key.toUtf8());
    const QString prompt = connectionTest ? QStringLiteral("只回复：连接测试通过。") : userMessage;
    // Connection tests stay tool-free so an endpoint without function calling
    // can still connect; it then falls back to the text protocol on first use.
    const bool nativeTools = !connectionTest && aiNativeToolsActive();
    aiPendingNativeTurn_ = {};
    if (!connectionTest) {
        prepareAiRequestContext(guidePackHints);
    }
    const QByteArray body = QJsonDocument(buildAiRequestPayload(prompt, guidePackHints, nativeTools))
                                .toJson(QJsonDocument::Compact);
    QNetworkReply* reply = aiNetworkManager_->post(request, body);
    if (reply == nullptr) {
        updateAiConnectionStatus(QStringLiteral("失败"), QColor(200, 50, 50));
        return;
    }
    if (nativeTools) {
        gt::ai::attachNativeCollector(reply);
        reply->setProperty("cgcsAiNative", true);
    }
    if (connectionTest) {
        updateAiConnectionStatus(QStringLiteral("连接中"), QColor(210, 140, 0));
    } else {
        updateAiConnectionStatus(networkRetry > 0 ? QStringLiteral("重试中") : QStringLiteral("思考中"),
                                 QColor(210, 140, 0));
    }
    aiStatus_.configure(aiEndpointUrl(), aiModelName());
    aiStatus_.beginRequest(connectionTest ? QStringLiteral("连接测试 · 重试 %1/%2").arg(networkRetry).arg(kAiNetworkMaxRetries)
        : QStringLiteral("任务请求 · 第 %1 轮 · 重试 %2/%3").arg(agentLoopDepth + 1).arg(networkRetry).arg(kAiNetworkMaxRetries), aiModelName());
    if (!connectionTest) {
        setAiActivity(QStringLiteral("等待模型回复"),
                      aiRequestStatusPrefix(false, networkRetry) + QStringLiteral("等待服务端生成回复。"));
    }
    reply->setProperty("cgcsAiStreaming", true);
    // Lets a rejection be told apart from one of a text-only request.
    reply->setProperty("cgcsAiHasImages", body.contains("\"data:image/"));
    reply->setProperty("cgcsAiUsageAvailable", false);
    reply->setProperty("cgcsAiUserMessage", userMessage);
    reply->setProperty("cgcsAiConnectionTest", connectionTest);
    reply->setProperty("cgcsAiAgentLoopDepth", agentLoopDepth);
    reply->setProperty("cgcsAiNetworkRetry", networkRetry);
    reply->setProperty("cgcsAiGuidePackHints", guidePackHints);
    connect(reply, &QNetworkReply::readyRead, this, [this, reply]() {
        handleAiStreamReadyRead(reply);
    });
    connect(reply, &QNetworkReply::readyRead, this, [this, reply, connectionTest, agentLoopDepth]() {
        finalizeAiStreamIfComplete(reply, connectionTest, agentLoopDepth);
    });
    aiActiveReply_ = reply;
    armAiReplyWatchdog(reply);
    connect(reply, &QNetworkReply::finished, this, [this, reply, connectionTest, agentLoopDepth, networkRetry]() {
        handleAiReplyFinished(reply, connectionTest, agentLoopDepth, networkRetry);
    });
}

void MainWindow::requestAiModelList(bool connectAfterLoad, int networkRetry) {
    if (aiNetworkManager_ == nullptr) {
        aiNetworkManager_ = new QNetworkAccessManager(this);
    }
    const QString endpoint = aiModelsEndpointUrl();
    const QString key = aiApiKey();
    if (!endpoint.startsWith(QStringLiteral("https://"), Qt::CaseInsensitive) || key.isEmpty()) {
        if (connectAfterLoad) {
            updateAiConnectionStatus(QStringLiteral("失败"), QColor(200, 50, 50));
            appendAiChatMessage(QStringLiteral("系统"), QStringLiteral("请先配置 AI 接口地址和 API Key。"));
        }
        return;
    }
    QNetworkRequest request{QUrl(endpoint)};
    request.setRawHeader("Authorization", QByteArray("Bearer ") + key.toUtf8());
    QNetworkReply* reply = aiNetworkManager_->get(request);
    if (reply == nullptr) {
        if (connectAfterLoad) setAiActivity(QStringLiteral("模型列表请求失败"), QStringLiteral("无法发起请求，请检查连接配置。"), false, QColor(235, 112, 112));
        return;
    }
    reply->setProperty("cgcsAiModelListEndpoint", aiEndpointUrl());
    reply->setProperty("cgcsAiModelListRetry", networkRetry);
    constexpr int kAiModelListTimeoutMs = 30000;
    QTimer::singleShot(kAiModelListTimeoutMs, reply, [reply]() {
        if (reply == nullptr || reply->isFinished()) {
            return;
        }
        reply->setProperty("cgcsAiModelListTimedOut", true);
        reply->abort();
    });
    connect(reply, &QNetworkReply::finished, this, [this, reply, connectAfterLoad, networkRetry]() {
        handleAiModelListFinished(reply, connectAfterLoad, networkRetry);
    });
}

void MainWindow::handleAiReplyFinished(QNetworkReply* reply, bool connectionTest, int agentLoopDepth, int networkRetry) {
    if (reply == nullptr) {
        updateAiConnectionStatus(QStringLiteral("失败"), QColor(200, 50, 50));
        return;
    }
    if (reply->property("cgcsAiStreamHandled").toBool()) {
        reply->deleteLater();
        return;
    }
    // Stopped, failed, to be retried, or about to be handled as a whole: the
    // partial preview of this reply goes either way.
    discardAiReplyStream();
    gt::ai::ReplyStreamBuffer& stream = *gt::ai::replyStreamBuffer(reply);
    if (aiStopRequested_ && !connectionTest) {
        finishAiRequestStatus(reply, false, extractAiTokenUsageFromStream(stream.raw));
        reply->deleteLater();
        consumeAiStopRequest();
        return;
    }

    const QNetworkReply::NetworkError networkError = reply->error();
    const QString networkErrorString = reply->errorString();
    const int httpStatusCode =
        reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    const QString retryUserMessage = reply->property("cgcsAiUserMessage").toString();
    const QStringList retryGuidePackHints = reply->property("cgcsAiGuidePackHints").toStringList();
    handleAiStreamReadyRead(reply);
    if (!stream.pending.isEmpty()) processAiStreamChunk(reply, QByteArray("\n"));
    QByteArray raw = reply->readAll();
    const bool timedOut = reply->property("cgcsAiTimedOut").toBool();
    const bool streaming = reply->property("cgcsAiStreaming").toBool();
    QString streamedText = stream.text;
    if (streaming && streamedText.trimmed().isEmpty() && !stream.raw.isEmpty()) {
        raw = stream.raw;
    }
    reply->deleteLater();

    if (streaming && (!streamedText.trimmed().isEmpty() || nativeReplyHasToolCalls(reply)
                      || !reply->property("cgcsAiStreamFailure").toString().isEmpty())) {
        const bool complete = reply->property("cgcsAiStreamFailure").toString().isEmpty()
                              && networkError == QNetworkReply::NoError
                              && (reply->property("cgcsAiStreamDone").toBool()
                                  || reply->property("cgcsAiFinishReasonSeen").toBool());
        finishAiRequestStatus(reply, complete, extractAiTokenUsageFromStream(stream.raw));
        if (!complete) {
            const QString failure = reply->property("cgcsAiStreamFailure").toString();
            // Nothing from an incomplete reply was executed, so the same
            // request can be sent again without replaying any model change.
            if (!connectionTest && networkRetry < kAiNetworkMaxRetries) {
                const int nextRetry = networkRetry + 1;
                const int delayMs = aiNetworkRetryDelayMs(nextRetry);
                static const QString truncationHint = QStringLiteral(
                    "\n\n（程序提示：上一次回复在传输中断开或被截断，未执行任何工具。请重新生成；若批次很大，请减少单批工具调用数量。）");
                const QString retryMessage = retryUserMessage.endsWith(truncationHint)
                    ? retryUserMessage : retryUserMessage + truncationHint;
                setAiActivity(QStringLiteral("回复未完整结束，等待重试"),
                              QStringLiteral("%1 本轮未执行工具，将在 %2 秒后自动重试 %3/%4。")
                                  .arg(failure.isEmpty() ? QStringLiteral("连接中断或缺少结束标记。") : failure)
                                  .arg(delayMs / 1000).arg(nextRetry).arg(kAiNetworkMaxRetries),
                              true, QColor(230, 179, 82));
                QTimer::singleShot(delayMs, this, [this, retryMessage, agentLoopDepth, nextRetry, retryGuidePackHints]() {
                    sendAiRequest(retryMessage, false, agentLoopDepth, nextRetry, retryGuidePackHints);
                });
                return;
            }
            setAiActivity(QStringLiteral("回复未完整结束"), (failure.isEmpty()
                ? QStringLiteral("连接中断或缺少结束标记，本轮工具未执行，自动重试已用尽。") : failure)
                + QStringLiteral(" 任务计划已保留，输入“继续”可接着执行。"),
                false, QColor(235, 112, 112));
            return;
        }
        if (const auto* collector = nativeCollector(reply)) {
            aiPendingNativeTurn_ = collector->turn(streamedText.trimmed());
        }
        scheduleAiResponseTextHandling(streamedText, connectionTest, agentLoopDepth, retryGuidePackHints);
        return;
    }

    if (networkError != QNetworkReply::NoError) {
        finishAiRequestStatus(reply, false, extractAiTokenUsageFromStream(stream.raw));
        // A request rejected for its size is a budget problem, not a failed
        // task: shrink what we send and retry instead of ending the run.
        const QString errorBody = QString::fromUtf8(raw);
        if (!connectionTest && reply->property("cgcsAiHasImages").toBool()
            && gt::ai::looksLikeImageInputUnsupported(httpStatusCode, errorBody)) {
            // Sending the request again without the images would let the model
            // guess at a picture it never saw; stop and say what to do. The
            // images stay in the conversation for a model that can read them.
            aiImageInputUnsupported_ = true;
            const QString model = aiModelName();
            const QString advice = QStringLiteral("当前模型%1不支持图片输入，图片没有送达。"
                                                  "请换用支持图像的模型后输入“继续”，或改用文字描述。")
                                       .arg(model.isEmpty() ? QString() : QStringLiteral("（%1）").arg(model));
            setAiActivity(QStringLiteral("模型不支持图片输入"), advice, false, QColor(235, 112, 112));
            appendAiChatMessage(QStringLiteral("AI"), advice);
            return;
        }
        QString adjustment;
        if (networkRetry < kAiNetworkMaxRetries) {
            const int maxTokensLimit = rejectedMaxTokensLimit(httpStatusCode, errorBody);
            const bool taskRequest = !connectionTest;
            const bool nativeRequest = taskRequest && reply->property("cgcsAiNative").toBool();
            if (nativeRequest && gt::ai::looksLikeToolsUnsupported(httpStatusCode, errorBody)) {
                aiNativeToolsUnsupported_ = true;
                adjustment = QStringLiteral("当前服务不支持原生工具调用，已改用文本工具协议");
            } else if (nativeRequest && gt::ai::looksLikeReasoningHistoryRejected(httpStatusCode, errorBody)
                       && aiNativeTranscript_.dropBeforeLastUser()) {
                // e.g. earlier replies came from a model without thinking output.
                adjustment = QStringLiteral("从最近一条用户消息起重建对话历史（任务目标、计划与笔记不受影响）");
            } else if (!aiUseMaxCompletionTokens_ && gt::ai::looksLikeMaxCompletionTokensRequired(httpStatusCode, errorBody)) {
                aiUseMaxCompletionTokens_ = true;
                adjustment = QStringLiteral("改用 max_completion_tokens 参数");
            } else if (!aiOmitTemperature_ && gt::ai::looksLikeTemperatureUnsupported(httpStatusCode, errorBody)) {
                aiOmitTemperature_ = true;
                adjustment = QStringLiteral("去掉该模型不支持的 temperature 参数");
            } else if (maxTokensLimit > 0 && maxTokensLimit < aiMaxOutputTokens_) {
                aiMaxOutputTokens_ = maxTokensLimit;
                adjustment = QStringLiteral("单次输出上限调整为 %1 tokens").arg(maxTokensLimit);
            } else if (taskRequest && gt::ai::looksLikeContextOverflow(httpStatusCode, errorBody)
                       && aiHistoryBudgetChars_ > kAiMinHistoryBudgetChars) {
                aiHistoryBudgetChars_ = std::max(kAiMinHistoryBudgetChars, aiHistoryBudgetChars_ / 2);
                aiHistoryBudgetReduced_ = true;
                adjustment = QStringLiteral("对话历史预算压缩到 %1 字符（任务目标、计划与笔记不受影响）").arg(aiHistoryBudgetChars_);
            }
        }
        // The request was rejected before generation, so resending it with
        // adjusted parameters cannot replay any model change.
        if (!adjustment.isEmpty()) {
            appendAiChatMessage(QStringLiteral("系统"), QStringLiteral("服务端拒绝了当前请求参数，已自动%1后重试。").arg(adjustment));
            setAiActivity(QStringLiteral("已调整请求参数后重试"), adjustment, true, QColor(230, 179, 82));
            const int nextRetry = networkRetry + 1;
            QTimer::singleShot(aiNetworkRetryDelayMs(nextRetry), this, [this, retryUserMessage, connectionTest, agentLoopDepth,
                                                                        nextRetry, retryGuidePackHints]() {
                sendAiRequest(retryUserMessage, connectionTest, agentLoopDepth, nextRetry, retryGuidePackHints);
            });
            return;
        }
        if (isRetryableAiNetworkFailure(networkError, httpStatusCode, timedOut)
            && networkRetry < kAiNetworkMaxRetries) {
            const int nextRetry = networkRetry + 1;
            const int delayMs = aiNetworkRetryDelayMs(nextRetry);
            setAiActivity(QStringLiteral("请求失败，等待重试"), QStringLiteral("将在 %1 秒后重试 %2/%4（HTTP %3）。")
                          .arg(delayMs / 1000).arg(nextRetry).arg(httpStatusCode).arg(kAiNetworkMaxRetries), true, QColor(230, 179, 82));
            appendAiChatMessage(QStringLiteral("系统"),
                                QStringLiteral("AI 请求失败（%1），正在重试 %2/%3。")
                                    .arg(timedOut ? QStringLiteral("请求超时") : networkErrorString)
                                    .arg(nextRetry)
                                    .arg(kAiNetworkMaxRetries));
            QTimer::singleShot(delayMs, this, [this,
                                               retryUserMessage,
                                               connectionTest,
                                               agentLoopDepth,
                                               nextRetry,
                                               retryGuidePackHints]() {
                sendAiRequest(retryUserMessage, connectionTest, agentLoopDepth, nextRetry, retryGuidePackHints);
            });
            return;
        }
        updateAiConnectionStatus(QStringLiteral("失败"), QColor(200, 50, 50));
        setAiActivity(timedOut ? QStringLiteral("请求超时") : QStringLiteral("请求失败"),
                      timedOut ? QStringLiteral("服务端持续无数据或总时长超限，自动重试已用尽。任务计划已保留，输入“继续”可接着执行。")
                               : aiRequestFailureDescription(httpStatusCode, networkError),
                      false, QColor(235, 112, 112));
        QString errorDetail = timedOut
                                  ? QStringLiteral("AI 请求超过 %1 秒没有收到任何数据（或总时长超过 30 分钟）。可以输入“继续”重试，或更换响应更快的模型。").arg(kAiIdleTimeoutMs / 1000)
                                  : QString::fromUtf8(raw).trimmed();
        if (errorDetail.size() > 800) {
            errorDetail = errorDetail.left(800) + QStringLiteral("...");
        }
        appendAiChatMessage(QStringLiteral("系统"),
                            errorDetail.isEmpty()
                                ? QString(kAiNotConnectedMessage)
                                : QStringLiteral("%1\n%2").arg(QString(kAiNotConnectedMessage), errorDetail));
        return;
    }

    if (streaming && streamedText.trimmed().isEmpty() && httpStatusCode>=200 && httpStatusCode<300
        && (reply->property("cgcsAiStreamDone").toBool()||reply->property("cgcsAiFinishReasonSeen").toBool())
        && reply->property("cgcsAiStreamFailure").toString().isEmpty()
        && retryGuidePackHints.contains(QStringLiteral("import_workflow")) && !connectionTest) {
        // No response text has been executed. Retrying this same request cannot
        // replay a write; already completed import stages remain in local state.
        finishAiRequestStatus(reply,false,extractAiTokenUsageFromStream(stream.raw));
        if(networkRetry<kAiNetworkMaxRetries) {
            const int nextRetry=networkRetry+1;
            setAiActivity(QStringLiteral("AI 返回空回复，正在重试"),QStringLiteral("本轮没有可执行内容，已保留导入进度；自动重试 %1/%2。").arg(nextRetry).arg(kAiNetworkMaxRetries),true,QColor(230,179,82));
            QTimer::singleShot(aiNetworkRetryDelayMs(nextRetry),this,[this,retryUserMessage,agentLoopDepth,nextRetry,retryGuidePackHints](){
                sendAiRequest(retryUserMessage,false,agentLoopDepth,nextRetry,retryGuidePackHints);
            });
        } else setAiActivity(QStringLiteral("AI 连续返回空回复，导入已暂停"),QStringLiteral("两次自动重试仍未收到正文，已有提取进度保留。可稍后继续智能导入；这不是文件读取失败。"),false,QColor(230,179,82));
        return;
    }

    QJsonParseError parseError;
    const QJsonDocument doc = QJsonDocument::fromJson(raw, &parseError);
    if (parseError.error != QJsonParseError::NoError || !doc.isObject()) {
        finishAiRequestStatus(reply, false, {});
        setAiActivity(QStringLiteral("回复格式无法识别"), QStringLiteral("未收到有效 JSON 或完整流式回复，请检查接口地址和服务兼容性。"), false, QColor(235, 112, 112));
        appendAiChatMessage(QStringLiteral("系统"), QString(kAiNotConnectedMessage));
        return;
    }

    const QJsonObject root = doc.object();
    reply->setProperty("cgcsAiReturnedModel", root.value(QStringLiteral("model")).toString());
    bool abnormalFinish = false;
    for (const auto& value : root.value(QStringLiteral("choices")).toArray()) {
        const auto reason = value.toObject().value(QStringLiteral("finish_reason")).toString();
        abnormalFinish = abnormalFinish || (!reason.isEmpty() && reason != QStringLiteral("stop")
                                            && reason != QStringLiteral("tool_calls")
                                            && reason != QStringLiteral("function_call"));
    }
    if (root.value(QStringLiteral("error")).isObject()
        || abnormalFinish
        || root.value(QStringLiteral("status")).toString() == QStringLiteral("failed")
        || root.value(QStringLiteral("status")).toString() == QStringLiteral("incomplete")) {
        finishAiRequestStatus(reply, false, extractAiTokenUsage(root));
        setAiActivity(QStringLiteral("模型生成失败"), QStringLiteral("服务端返回错误或未完成状态，本轮工具未执行。"), false, QColor(235, 112, 112));
        return;
    }
    QString responseText = root.value(QStringLiteral("output_text")).toString();
    if (responseText.isEmpty()) {
        const QJsonArray choices = root.value(QStringLiteral("choices")).toArray();
        for (const QJsonValue& choiceValue : choices) {
            const QJsonObject choice = choiceValue.toObject();
            QString text = choice.value(QStringLiteral("message")).toObject().value(QStringLiteral("content")).toString();
            if (text.isEmpty()) {
                text = choice.value(QStringLiteral("text")).toString();
            }
            if (!text.isEmpty()) {
                if (!responseText.isEmpty()) {
                    responseText += QLatin1Char('\n');
                }
                responseText += text;
            }
        }
    }
    if (responseText.isEmpty()) {
        const QJsonArray output = root.value(QStringLiteral("output")).toArray();
        for (const QJsonValue& outputValue : output) {
            const QJsonArray content = outputValue.toObject().value(QStringLiteral("content")).toArray();
            for (const QJsonValue& contentValue : content) {
                const QString text = contentValue.toObject().value(QStringLiteral("text")).toString();
                if (!text.isEmpty()) {
                    if (!responseText.isEmpty()) {
                        responseText += QLatin1Char('\n');
                    }
                    responseText += text;
                }
            }
        }
    }
    auto* collector = nativeCollector(reply);
    if (collector != nullptr) {
        collector->consumeCompleteBody(root);
    }
    if (responseText.isEmpty() && !(collector != nullptr && collector->hasToolCalls())) {
        finishAiRequestStatus(reply, false, extractAiTokenUsage(root));
        setAiActivity(QStringLiteral("回复为空"), QStringLiteral("服务端未返回可处理的文本，本次连接未通过验证。"), false, QColor(235, 112, 112));
        return;
    }
    finishAiRequestStatus(reply, true, extractAiTokenUsage(root));
    if (collector != nullptr) {
        aiPendingNativeTurn_ = collector->turn(responseText.trimmed());
    }
    scheduleAiResponseTextHandling(responseText, connectionTest, agentLoopDepth, retryGuidePackHints);
}

void MainWindow::handleAiModelListFinished(QNetworkReply* reply, bool connectAfterLoad, int networkRetry) {
    if (reply == nullptr) {
        return;
    }
    const QNetworkReply::NetworkError networkError = reply->error();
    const int httpStatusCode =
        reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    const bool timedOut = reply->property("cgcsAiModelListTimedOut").toBool();
    const QByteArray raw = reply->readAll();
    reply->deleteLater();
    if (!connectAfterLoad && (aiStatus_.busy || reply->property("cgcsAiModelListEndpoint").toString() != aiEndpointUrl())) return;
    if (networkError != QNetworkReply::NoError || aiModelCombo_ == nullptr) {
        if (connectAfterLoad && aiModelCombo_ != nullptr
            && isRetryableAiNetworkFailure(networkError, httpStatusCode, timedOut)
            && networkRetry < kAiNetworkMaxRetries) {
            const int nextRetry = networkRetry + 1;
            const int delayMs = aiNetworkRetryDelayMs(nextRetry);
            setAiActivity(QStringLiteral("请求失败，等待重试"), QStringLiteral("将在 %1 秒后重试 %2/%4（HTTP %3）。")
                          .arg(delayMs / 1000).arg(nextRetry).arg(httpStatusCode).arg(kAiNetworkMaxRetries), true, QColor(230, 179, 82));
            appendAiChatMessage(QStringLiteral("系统"),
                                QStringLiteral("获取模型列表失败，正在重试 %1/%2。")
                                    .arg(nextRetry)
                                    .arg(kAiNetworkMaxRetries));
            QTimer::singleShot(delayMs, this, [this, connectAfterLoad, nextRetry]() {
                requestAiModelList(connectAfterLoad, nextRetry);
            });
            return;
        }
        if (connectAfterLoad) {
            updateAiConnectionStatus(QStringLiteral("失败"), QColor(200, 50, 50));
            if (aiModelCombo_ != nullptr) {
                aiModelCombo_->setEnabled(true);
            }
            appendAiChatMessage(QStringLiteral("系统"),
                                QStringLiteral("无法获取模型列表。请在模型下拉框中手动输入该服务支持的模型名后再连接。"));
        }
        return;
    }
    QJsonParseError parseError;
    const QJsonDocument doc = QJsonDocument::fromJson(raw, &parseError);
    if (parseError.error != QJsonParseError::NoError || !doc.isObject()) {
        if (connectAfterLoad) {
            updateAiConnectionStatus(QStringLiteral("失败"), QColor(200, 50, 50));
            if (aiModelCombo_ != nullptr) {
                aiModelCombo_->setEnabled(true);
            }
            appendAiChatMessage(QStringLiteral("系统"),
                                QStringLiteral("模型列表返回格式无法识别。请手动输入模型名后再连接。"));
        }
        return;
    }
    const QString currentModel = aiModelName();
    QStringList ids;
    for (const QJsonValue& value : doc.object().value(QStringLiteral("data")).toArray()) {
        const QString id = value.toObject().value(QStringLiteral("id")).toString().trimmed();
        if (!id.isEmpty() && !ids.contains(id)) {
            ids.push_back(id);
        }
    }
    if (ids.isEmpty()) {
        if (connectAfterLoad) {
            updateAiConnectionStatus(QStringLiteral("失败"), QColor(200, 50, 50));
            if (aiModelCombo_ != nullptr) {
                aiModelCombo_->setEnabled(true);
            }
            appendAiChatMessage(QStringLiteral("系统"),
                                QStringLiteral("模型列表为空。请手动输入模型名后再连接。"));
        }
        return;
    }
    std::sort(ids.begin(), ids.end(), [](const QString& lhs, const QString& rhs) {
        return lhs.compare(rhs, Qt::CaseInsensitive) < 0;
    });
    const QSignalBlocker modelSignals(aiModelCombo_);
    aiModelCombo_->clear();
    aiModelCombo_->addItems(ids);
    if (!currentModel.isEmpty() && ids.contains(currentModel)) {
        aiModelCombo_->setCurrentText(currentModel);
    } else if (!currentModel.isEmpty()) {
        aiModelCombo_->insertItem(0, currentModel);
        aiModelCombo_->setCurrentText(currentModel);
    } else {
        aiModelCombo_->setCurrentIndex(-1);
        aiModelCombo_->setEditText(QString());
    }
    aiModelCombo_->setEnabled(true);
    saveAiConnectionSettings();
    appendAiChatMessage(QStringLiteral("系统"), QStringLiteral("已加载可用模型：%1 个").arg(ids.size()));
    if (connectAfterLoad && aiConnectBtn_ != nullptr) {
        updateAiConnectionStatus(QStringLiteral("请选模型"), QColor(210, 140, 0));
    }
}
