#pragma once

#include "ai/AiToolRegistry.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QObject>
#include <QString>

#include <map>
#include <vector>

namespace gt::ai {

// Native function calling (OpenAI Chat Completions / Responses, DeepSeek).
// The server returns tool calls as structured fields instead of JSON text the
// program has to cut out of the model's prose.

// Function names may only contain [A-Za-z0-9_-]; "model.create_x" is sent as
// "model__create_x".
QString wireToolName(const QString& toolName);
QJsonArray nativeToolDefinitions(const std::vector<ToolSpec>& specs, bool responsesFormat);

struct NativeToolCall {
    QString id;
    QString wireName;
    QString arguments; // JSON text exactly as returned by the server
};

// One assistant turn as returned by the server.
struct NativeTurn {
    bool valid = false;
    QString content;
    // DeepSeek thinking mode: must be passed back verbatim with tool calls.
    QString reasoning;
    std::vector<NativeToolCall> calls;
    // Responses API: raw output items (reasoning/message/function_call),
    // passed back as-is so reasoning models keep their state.
    QJsonArray responsesOutput;
};

// Accumulates one streamed reply (chat chunks or Responses events).
class NativeStreamCollector {
public:
    // Returns reasoning text newly received in this chunk (for live display).
    QString consumeChatChunk(const QJsonObject& chunk);
    void consumeResponsesEvent(const QString& type, const QJsonObject& event);
    // Non-streamed JSON body (chat completion or Responses object).
    void consumeCompleteBody(const QJsonObject& body);
    bool hasToolCalls() const;
    NativeTurn turn(const QString& contentText) const;

private:
    struct PartialCall {
        QString id;
        QString name;
        QString arguments;
    };
    std::map<int, PartialCall> chatCalls_;
    QString reasoning_;
    QJsonArray responsesOutput_;
    std::vector<NativeToolCall> responsesCalls_;
};

// A collector attached to (and owned by) a network reply object.
NativeStreamCollector* attachNativeCollector(QObject* reply);
NativeStreamCollector* findNativeCollector(QObject* reply);

// Streamed bytes and text of one reply. Kept in a plain object owned by the
// reply instead of QObject properties: a property round trip copies the whole
// buffer, which made every chunk cost O(received bytes).
struct ReplyStreamBuffer {
    QByteArray raw;
    QByteArray pending;
    QString text;
    // Text protocol: live "thinking" extraction scans only new text.
    qsizetype thinkingKeyAt = -1;
    qsizetype thinkingSearchedTo = 0;
    bool thinkingClosed = false;
};
// Finds the buffer of a reply, creating it on first use.
ReplyStreamBuffer* replyStreamBuffer(QObject* reply);

// An image the user attached to a message, already scaled and encoded
// (see AiImageInput.h for the QImage side).
struct ImageAttachment {
    QString mediaType; // image/png | image/jpeg
    QByteArray base64;
    int width = 0;
    int height = 0;
    QString dataUrl() const;
};
// Images kept in a conversation; older ones are replaced by a note so that a
// long session does not resend every screenshot with every request.
constexpr int kMaxConversationImages = 4;
// What one image costs of the history budget, in characters like text.
qsizetype imageBudgetChars(const ImageAttachment& image);
// Text left where images were, once they are no longer sent.
QString imagesDroppedNote(int count);
// Text sent in place of images to a model that rejected image input.
QString imagesUnsupportedNote(int count);
// Content of a user message: a plain string without images, otherwise the
// part array of the Chat Completions / Responses API.
QJsonValue chatUserContent(const QString& text, const std::vector<ImageAttachment>& images);
QJsonValue responsesUserContent(const QString& text, const std::vector<ImageAttachment>& images);

// Structured conversation for native tool calling. Assistant tool calls and
// the matching tool results stay paired, which both APIs require.
class NativeTranscript {
public:
    struct Message {
        QString role; // user | assistant | tool | guide
        QString content;
        // role "user": images sent with the text.
        std::vector<ImageAttachment> images;
        QString reasoning;
        std::vector<NativeToolCall> calls;
        QString toolCallId;
        QJsonArray responsesOutput;
        // role "guide": guide packs loaded mid-conversation, sent as a user message.
        QStringList guidePacks;
    };

    void clear() { messages_.clear(); }
    bool isEmpty() const { return messages_.empty(); }
    const std::vector<Message>& messages() const { return messages_; }
    const Message* last() const { return messages_.empty() ? nullptr : &messages_.back(); }

    // Images of older messages beyond kMaxConversationImages are dropped.
    void appendUser(const QString& text, const std::vector<ImageAttachment>& images = {});
    int imageCount() const;
    void appendAssistant(const NativeTurn& turn);
    void appendToolResult(const QString& callId, const QString& content);
    // Guide text appended at the current end, so loading a pack never changes
    // the cached prefix of the conversation.
    void appendGuide(const QString& text, const QStringList& packs);
    // Packs carried by guide messages still in the transcript.
    QStringList guidePacks() const;
    qsizetype totalChars() const;
    // Once the transcript exceeds budgetChars, drops the oldest messages so
    // that about keepRatio of the budget remains, at a boundary that keeps
    // calls with their results, and starts with a placeholder user message.
    // Trimming in large steps keeps the prefix stable for many turns instead
    // of shifting it (and missing the prompt cache) on every request.
    bool trimToBudget(qsizetype budgetChars, double keepRatio, const QString& placeholder);
    // Answers every call of the last assistant message that has no result yet.
    void answerOpenCalls(const QString& content);
    // Drops everything before the most recent user message (history the
    // server refuses, e.g. replies of another model without reasoning).
    bool dropBeforeLastUser();
    bool hasOpenCalls() const;

    // Newest messages within the character budget, cut only at a boundary
    // that keeps each assistant tool call together with its results. When
    // the cut does not land on a user message a short placeholder user
    // message is prepended so the conversation never starts with a reply.
    std::vector<Message> window(qsizetype budgetChars) const;

    // includeImages=false (the model rejected image input): images are
    // replaced by a note and stay in the transcript for another model.
    static QJsonArray toChatMessages(const std::vector<Message>& messages, bool includeImages = true);
    static QJsonArray toResponsesInput(const std::vector<Message>& messages, bool includeImages = true);

private:
    std::vector<Message> messages_;
};

// Context window in tokens of well-known model families; 0 when unknown.
int knownContextWindowTokens(const QString& model);
// Conversation history budget in characters for a context window, leaving
// room for the reply and for fixedChars of prompt sent with every request
// (system prompt, base guide, tool definitions).
qsizetype historyBudgetCharsForContext(int contextTokens, int maxOutputTokens, qsizetype fixedChars);

// Provider error classification for automatic request adjustment.
bool looksLikeToolsUnsupported(int httpStatus, const QString& body);
bool looksLikeMaxCompletionTokensRequired(int httpStatus, const QString& body);
bool looksLikeTemperatureUnsupported(int httpStatus, const QString& body);
bool looksLikeReasoningHistoryRejected(int httpStatus, const QString& body);
// Only meaningful for a request that carried images.
bool looksLikeImageInputUnsupported(int httpStatus, const QString& body);

} // namespace gt::ai
