#include "ai/AiNativeTools.h"
#include "ai/AiNativeRouting.h"

#include <algorithm>

namespace gt::ai {
namespace {

constexpr qsizetype kMaxToolResultChars = 30000;

bool isUserLike(const QString& role) {
    return role == QStringLiteral("user") || role == QStringLiteral("guide");
}

QString omittedHistoryNote() {
    return QStringLiteral("（较早的对话已省略；任务目标、计划与笔记见最后的任务状态。）");
}

bool isArraySchema(const QJsonObject& schema) {
    const QJsonValue type = schema.value(QStringLiteral("type"));
    if (type.isString()) return type.toString() == QStringLiteral("array");
    if (type.isArray()) return type.toArray().contains(QStringLiteral("array"));
    return false;
}

// Hand-written schemas are fine for the text protocol, but OpenAI validates
// function schemas and rejects e.g. an array without "items".
QJsonValue sanitizedSchema(const QJsonValue& value) {
    if (value.isArray()) {
        QJsonArray array;
        for (const QJsonValue& item : value.toArray()) array.append(sanitizedSchema(item));
        return array;
    }
    if (!value.isObject()) return value;
    QJsonObject object = value.toObject();
    for (auto it = object.begin(); it != object.end(); ++it) it.value() = sanitizedSchema(it.value());
    if (isArraySchema(object) && !object.contains(QStringLiteral("items"))) {
        object.insert(QStringLiteral("items"), QJsonObject{});
    }
    return object;
}

QJsonObject functionParameters(const ToolSpec& spec) {
    QJsonObject schema = spec.parametersSchema.isEmpty()
        ? QJsonObject{{QStringLiteral("type"), QStringLiteral("object")}, {QStringLiteral("properties"), QJsonObject{}}}
        : sanitizedSchema(spec.parametersSchema).toObject();
    if (!schema.contains(QStringLiteral("type"))) schema.insert(QStringLiteral("type"), QStringLiteral("object"));
    if (!schema.contains(QStringLiteral("properties"))) schema.insert(QStringLiteral("properties"), QJsonObject{});
    return schema;
}

qsizetype messageChars(const NativeTranscript::Message& message) {
    qsizetype chars = message.content.size() + message.reasoning.size() + 40;
    for (const NativeToolCall& call : message.calls) chars += call.arguments.size() + call.wireName.size() + 40;
    for (const ImageAttachment& image : message.images) chars += imageBudgetChars(image);
    return chars;
}

QJsonObject chatTextPart(const QString& text) {
    return {{QStringLiteral("type"), QStringLiteral("text")}, {QStringLiteral("text"), text}};
}

// Text first, then the images it refers to.
QJsonArray chatUserParts(const QString& text, const std::vector<ImageAttachment>& images) {
    QJsonArray parts;
    if (!text.isEmpty()) parts.append(chatTextPart(text));
    for (const ImageAttachment& image : images) {
        parts.append(QJsonObject{{QStringLiteral("type"), QStringLiteral("image_url")},
                                 {QStringLiteral("image_url"), QJsonObject{{QStringLiteral("url"), image.dataUrl()}}}});
    }
    return parts;
}

// The text of a user message as sent, and the images sent with it.
QString sentUserText(const NativeTranscript::Message& message, bool includeImages) {
    if (includeImages || message.images.empty()) return message.content;
    const QString note = imagesUnsupportedNote(static_cast<int>(message.images.size()));
    return message.content.isEmpty() ? note : message.content + QStringLiteral("\n") + note;
}

const std::vector<ImageAttachment>& sentUserImages(const NativeTranscript::Message& message, bool includeImages) {
    static const std::vector<ImageAttachment> none;
    return includeImages ? message.images : none;
}

QString lowered(const QString& body) { return body.toLower(); }

bool containsAny(const QString& text, std::initializer_list<const char*> markers) {
    return std::any_of(markers.begin(), markers.end(), [&text](const char* marker) {
        return text.contains(QLatin1String(marker));
    });
}

} // namespace

QString wireToolName(const QString& toolName) {
    QString wire = toolName.trimmed();
    wire.replace(QLatin1Char('.'), QStringLiteral("__"));
    for (QChar& ch : wire) {
        const bool allowed = (ch >= QLatin1Char('a') && ch <= QLatin1Char('z')) || (ch >= QLatin1Char('A') && ch <= QLatin1Char('Z'))
                             || (ch >= QLatin1Char('0') && ch <= QLatin1Char('9')) || ch == QLatin1Char('_') || ch == QLatin1Char('-');
        if (!allowed) ch = QLatin1Char('_');
    }
    return wire.left(64);
}

QJsonArray nativeToolDefinitions(const std::vector<ToolSpec>& specs, bool responsesFormat) {
    // Preserve every tool and its parameter schema. Only the full modelling
    // registry needs bundling; smaller agents keep the original wire names.
    std::vector<ToolSpec> grouped;
    if (specs.size() > nativeFunctionLimit) {
        QJsonObject templates;
        for (const auto& spec : specs) {
            if (!spec.name.startsWith(templatePrefix)) {
                grouped.push_back(spec);
                continue;
            }
            auto params = functionParameters(spec);
            params["description"] = QStringLiteral("[%1] %2").arg(spec.name, spec.description);
            templates[spec.name.mid(templatePrefix.size())] = params;
        }
        if (!templates.isEmpty())
            grouped.push_back({nativeTemplateGroup,
                QStringLiteral("创建一个结构模板。只传一个字段，字段值为对应模板的参数对象，例如 {\"space_frame\":{...}}。"),
                {{"type", "object"}, {"properties", templates}, {"additionalProperties", false}}});
    }
    QJsonArray tools;
    for (const ToolSpec& spec : grouped.empty() ? specs : grouped) {
        const QString name = wireToolName(spec.name);
        const QString description = QStringLiteral("[%1] %2").arg(spec.name, spec.description);
        if (responsesFormat) {
            QJsonObject function{{QStringLiteral("type"), QStringLiteral("function")},
                                 {QStringLiteral("name"), name},
                                 {QStringLiteral("description"), description},
                                 {QStringLiteral("parameters"), functionParameters(spec)}};
            // Keep conditional material, boundary and drive options optional in Responses.
            // In particular, a drive patch must omit the fields the user wants preserved.
            if (spec.name == nativeTemplateGroup
                || spec.name == QStringLiteral("model.create_line_elements")
                || spec.name == QStringLiteral("model.update_line_elements")
                || spec.name == QStringLiteral("model.create_membrane_elements")
                || spec.name == QStringLiteral("membrane.create_patches")
                || spec.name == QStringLiteral("constraint.create_kinematic")
                || spec.name == QStringLiteral("constraint.update")
                || spec.name == QStringLiteral("query.assets")
                || spec.name == QStringLiteral("model.set_assets")
                || spec.name == QStringLiteral("model.set_spring")
                || spec.name == QStringLiteral("model.read_contacts")
                || spec.name == QStringLiteral("model.set_contacts")
                || spec.name == QStringLiteral("model.list_springs")
                || spec.name == QStringLiteral("geometry.read_turned_part")
                || spec.name == QStringLiteral("geometry.set_turned_part")
                || spec.name == QStringLiteral("view.display_settings")
                || spec.name == QStringLiteral("view.render_settings")
                || spec.name == QStringLiteral("view.export")
                || spec.name == QStringLiteral("view.animation")
                || spec.name == QStringLiteral("post.export_image")
                || spec.name == QStringLiteral("ground.set")
                || spec.name == QStringLiteral("ground.get")
                || spec.name == QStringLiteral("analysis.read_contact_settings")
                || spec.name == QStringLiteral("analysis.update_contact_settings")
                || spec.name == QStringLiteral("analysis.read_drives")
                || spec.name == QStringLiteral("analysis.optimize_cable_jump")
                || spec.name == QStringLiteral("analysis.create_dynamic_task")
                || spec.name == QStringLiteral("analysis.update_drives")
                || spec.name == QStringLiteral("analysis.optimize_drives")
                || spec.name == QStringLiteral("analysis.create_driven_task")
                || spec.name == QStringLiteral("analysis.get_driven_task")
                || spec.name == QStringLiteral("analysis.update_driven_task")
                || spec.name == QStringLiteral("post.read_result_steps")
                || spec.name == QStringLiteral("post.read_cable_friction")
                || spec.name == QStringLiteral("post.read_drive_results")) {
                function.insert(QStringLiteral("strict"), false);
            }
            tools.append(function);
        } else {
            tools.append(QJsonObject{{QStringLiteral("type"), QStringLiteral("function")},
                                     {QStringLiteral("function"), QJsonObject{
                                         {QStringLiteral("name"), name},
                                         {QStringLiteral("description"), description},
                                         {QStringLiteral("parameters"), functionParameters(spec)}}}});
        }
    }
    return tools;
}

QString NativeStreamCollector::consumeChatChunk(const QJsonObject& chunk) {
    QString newReasoning;
    const QJsonArray choices = chunk.value(QStringLiteral("choices")).toArray();
    for (const QJsonValue& choiceValue : choices) {
        const QJsonObject choice = choiceValue.toObject();
        // Some servers send a full message instead of deltas in the last chunk.
        const QJsonObject delta = choice.contains(QStringLiteral("delta"))
            ? choice.value(QStringLiteral("delta")).toObject() : choice.value(QStringLiteral("message")).toObject();
        const QString reasoning = delta.value(QStringLiteral("reasoning_content")).toString();
        if (!reasoning.isEmpty()) {
            reasoning_ += reasoning;
            newReasoning += reasoning;
        }
        const QJsonArray toolCalls = delta.value(QStringLiteral("tool_calls")).toArray();
        for (int position = 0; position < toolCalls.size(); ++position) {
            const QJsonObject call = toolCalls[position].toObject();
            const int index = call.value(QStringLiteral("index")).toInt(position);
            PartialCall& partial = chatCalls_[index];
            const QString id = call.value(QStringLiteral("id")).toString();
            if (!id.isEmpty()) partial.id = id;
            const QJsonObject function = call.value(QStringLiteral("function")).toObject();
            partial.name += function.value(QStringLiteral("name")).toString();
            partial.arguments += function.value(QStringLiteral("arguments")).toString();
        }
    }
    return newReasoning;
}

void NativeStreamCollector::consumeResponsesEvent(const QString& type, const QJsonObject& event) {
    if (type == QStringLiteral("response.output_item.done")) {
        const QJsonObject item = event.value(QStringLiteral("item")).toObject();
        if (item.value(QStringLiteral("type")).toString() == QStringLiteral("function_call")) {
            const QString callId = item.value(QStringLiteral("call_id")).toString();
            const bool known = std::any_of(responsesCalls_.begin(), responsesCalls_.end(),
                                           [&callId](const NativeToolCall& call) { return call.id == callId; });
            if (!known) {
                responsesCalls_.push_back({callId, item.value(QStringLiteral("name")).toString(),
                                           item.value(QStringLiteral("arguments")).toString()});
            }
        }
    } else if (type == QStringLiteral("response.completed") || type == QStringLiteral("response.done")) {
        consumeCompleteBody(event.value(QStringLiteral("response")).toObject());
    }
}

void NativeStreamCollector::consumeCompleteBody(const QJsonObject& body) {
    if (body.contains(QStringLiteral("choices"))) {
        consumeChatChunk(body);
        return;
    }
    const QJsonArray output = body.value(QStringLiteral("output")).toArray();
    if (output.isEmpty()) return;
    // The completed response is authoritative over the per-item events.
    responsesOutput_ = output;
    responsesCalls_.clear();
    for (const QJsonValue& value : output) {
        const QJsonObject item = value.toObject();
        if (item.value(QStringLiteral("type")).toString() == QStringLiteral("function_call")) {
            responsesCalls_.push_back({item.value(QStringLiteral("call_id")).toString(),
                                       item.value(QStringLiteral("name")).toString(),
                                       item.value(QStringLiteral("arguments")).toString()});
        }
    }
}

bool NativeStreamCollector::hasToolCalls() const {
    return !chatCalls_.empty() || !responsesCalls_.empty();
}

NativeTurn NativeStreamCollector::turn(const QString& contentText) const {
    NativeTurn result;
    result.valid = true;
    result.content = contentText;
    result.reasoning = reasoning_;
    result.responsesOutput = responsesOutput_;
    if (!chatCalls_.empty()) {
        int generated = 0;
        for (const auto& [index, partial] : chatCalls_) {
            // Every call must carry an id so its result can be matched.
            const QString id = partial.id.isEmpty() ? QStringLiteral("call_local_%1").arg(++generated) : partial.id;
            result.calls.push_back({id, partial.name.trimmed(), partial.arguments});
        }
    } else {
        result.calls = responsesCalls_;
    }
    return result;
}

namespace {
struct NativeCollectorHolder : QObject {
    using QObject::QObject;
    NativeStreamCollector collector;
};
constexpr QLatin1StringView kNativeCollectorName("cgcsAiNativeCollector");
} // namespace

NativeStreamCollector* attachNativeCollector(QObject* reply) {
    if (reply == nullptr) return nullptr;
    if (auto* existing = findNativeCollector(reply)) return existing;
    auto* holder = new NativeCollectorHolder(reply);
    holder->setObjectName(kNativeCollectorName);
    return &holder->collector;
}

NativeStreamCollector* findNativeCollector(QObject* reply) {
    // Holder has no Q_OBJECT; it is found by its unique object name.
    auto* holder = reply == nullptr ? nullptr
        : reply->findChild<QObject*>(kNativeCollectorName, Qt::FindDirectChildrenOnly);
    return holder == nullptr ? nullptr : &static_cast<NativeCollectorHolder*>(holder)->collector;
}

namespace {
struct StreamBufferHolder : QObject {
    using QObject::QObject;
    ReplyStreamBuffer buffer;
};
constexpr QLatin1StringView kStreamBufferName("cgcsAiStreamBuffer");
} // namespace

ReplyStreamBuffer* replyStreamBuffer(QObject* reply) {
    if (reply == nullptr) return nullptr;
    if (auto* holder = reply->findChild<QObject*>(kStreamBufferName, Qt::FindDirectChildrenOnly)) {
        return &static_cast<StreamBufferHolder*>(holder)->buffer;
    }
    auto* holder = new StreamBufferHolder(reply);
    holder->setObjectName(kStreamBufferName);
    return &holder->buffer;
}

QString ImageAttachment::dataUrl() const {
    return QStringLiteral("data:%1;base64,%2").arg(mediaType, QString::fromLatin1(base64));
}

qsizetype imageBudgetChars(const ImageAttachment& image) {
    // Providers bill an image by its area (about one token per 750 pixels at
    // the sizes sent here); the history budget counts 1.8 characters a token.
    const qint64 pixels = static_cast<qint64>(image.width) * image.height;
    const qint64 tokens = pixels > 0 ? std::clamp<qint64>(pixels / 750, 100, 4000) : 1500;
    return static_cast<qsizetype>(static_cast<double>(tokens) * 1.8);
}

QString imagesDroppedNote(int count) {
    return QStringLiteral("（这条消息原有 %1 张图片，已移出上下文；需要再看时请用户重新发送。）").arg(count);
}

QString imagesUnsupportedNote(int count) {
    return QStringLiteral("（用户随这条消息发了 %1 张图片，但当前模型不支持图片输入，图片没有送达。"
                          "不要猜测图片内容；请用户换用支持图像的模型，或用文字描述。）").arg(count);
}

QJsonValue chatUserContent(const QString& text, const std::vector<ImageAttachment>& images) {
    if (images.empty()) return text;
    return chatUserParts(text, images);
}

QJsonValue responsesUserContent(const QString& text, const std::vector<ImageAttachment>& images) {
    if (images.empty()) return text;
    QJsonArray parts;
    if (!text.isEmpty()) {
        parts.append(QJsonObject{{QStringLiteral("type"), QStringLiteral("input_text")}, {QStringLiteral("text"), text}});
    }
    for (const ImageAttachment& image : images) {
        parts.append(QJsonObject{{QStringLiteral("type"), QStringLiteral("input_image")},
                                 {QStringLiteral("image_url"), image.dataUrl()}});
    }
    return parts;
}

void NativeTranscript::appendUser(const QString& text, const std::vector<ImageAttachment>& images) {
    const QString trimmed = text.trimmed();
    if (trimmed.isEmpty() && images.empty()) return;
    Message message;
    message.role = QStringLiteral("user");
    message.content = trimmed;
    message.images = images;
    messages_.push_back(std::move(message));
    if (images.empty()) return;
    // The new message keeps its images; older ones only while the total fits.
    int kept = 0;
    for (auto it = messages_.rbegin(); it != messages_.rend(); ++it) {
        if (it->images.empty()) continue;
        const int count = static_cast<int>(it->images.size());
        if (it == messages_.rbegin() || kept + count <= kMaxConversationImages) {
            kept += count;
            continue;
        }
        it->images.clear();
        it->content = it->content.isEmpty() ? imagesDroppedNote(count)
                                            : it->content + QStringLiteral("\n") + imagesDroppedNote(count);
        kept = kMaxConversationImages; // nothing older stays either
    }
}

int NativeTranscript::imageCount() const {
    int count = 0;
    for (const Message& message : messages_) count += static_cast<int>(message.images.size());
    return count;
}

void NativeTranscript::appendAssistant(const NativeTurn& turn) {
    Message message;
    message.role = QStringLiteral("assistant");
    message.content = turn.content;
    message.reasoning = turn.reasoning;
    message.calls = turn.calls;
    message.responsesOutput = turn.responsesOutput;
    messages_.push_back(std::move(message));
}

void NativeTranscript::appendToolResult(const QString& callId, const QString& content) {
    Message message;
    message.role = QStringLiteral("tool");
    message.toolCallId = callId;
    // Large results that reach here were not cached (failures, cache.* pages,
    // the solid AI's tools), so the note must not send the AI to cache.read.
    message.content = content.size() > kMaxToolResultChars
        ? content.left(kMaxToolResultChars)
              + QStringLiteral("...[结果过长已截断（原长 %1 字）；请缩小范围（offset/limit、过滤条件或更细的 path）后重新调用]")
                    .arg(content.size())
        : content;
    messages_.push_back(std::move(message));
}

void NativeTranscript::appendGuide(const QString& text, const QStringList& packs) {
    const QString trimmed = text.trimmed();
    if (trimmed.isEmpty()) return;
    Message message;
    message.role = QStringLiteral("guide");
    message.content = trimmed;
    message.guidePacks = packs;
    messages_.push_back(std::move(message));
}

QStringList NativeTranscript::guidePacks() const {
    QStringList packs;
    for (const Message& message : messages_) {
        for (const QString& pack : message.guidePacks) {
            if (!packs.contains(pack)) packs << pack;
        }
    }
    return packs;
}

qsizetype NativeTranscript::totalChars() const {
    qsizetype total = 0;
    for (const Message& message : messages_) total += messageChars(message);
    return total;
}

bool NativeTranscript::trimToBudget(qsizetype budgetChars, double keepRatio, const QString& placeholder) {
    if (messages_.empty() || totalChars() <= budgetChars) return false;
    const auto target = static_cast<qsizetype>(static_cast<double>(budgetChars) * std::clamp(keepRatio, 0.1, 1.0));
    const int size = static_cast<int>(messages_.size());
    int start = size - 1;
    qsizetype kept = messageChars(messages_.back());
    while (start > 0 && kept + messageChars(messages_[start - 1]) <= target) {
        --start;
        kept += messageChars(messages_[start]);
    }
    // Same boundary rule as window(): never start with a tool result.
    while (start < size && messages_[start].role == QStringLiteral("tool")) ++start;
    if (start == size) {
        start = size - 1;
        while (start > 0 && messages_[start].role == QStringLiteral("tool")) --start;
    }
    if (start <= 0) return false;
    messages_.erase(messages_.begin(), messages_.begin() + start);
    Message note;
    note.role = QStringLiteral("user");
    note.content = placeholder.trimmed().isEmpty() ? omittedHistoryNote() : placeholder.trimmed();
    messages_.insert(messages_.begin(), std::move(note));
    return true;
}

bool NativeTranscript::hasOpenCalls() const {
    for (auto it = messages_.rbegin(); it != messages_.rend(); ++it) {
        if (it->role == QStringLiteral("tool")) continue;
        if (it->role != QStringLiteral("assistant") || it->calls.empty()) return false;
        for (const NativeToolCall& call : it->calls) {
            const bool answered = std::any_of(messages_.rbegin(), it, [&call](const Message& message) {
                return message.role == QStringLiteral("tool") && message.toolCallId == call.id;
            });
            if (!answered) return true;
        }
        return false;
    }
    return false;
}

void NativeTranscript::answerOpenCalls(const QString& content) {
    for (auto it = messages_.rbegin(); it != messages_.rend(); ++it) {
        if (it->role == QStringLiteral("tool")) continue;
        if (it->role != QStringLiteral("assistant") || it->calls.empty()) return;
        std::vector<QString> missing;
        for (const NativeToolCall& call : it->calls) {
            const bool answered = std::any_of(messages_.rbegin(), it, [&call](const Message& message) {
                return message.role == QStringLiteral("tool") && message.toolCallId == call.id;
            });
            if (!answered) missing.push_back(call.id);
        }
        for (const QString& id : missing) appendToolResult(id, content);
        return;
    }
}

bool NativeTranscript::dropBeforeLastUser() {
    for (auto it = messages_.rbegin(); it != messages_.rend(); ++it) {
        if (it->role != QStringLiteral("user")) continue;
        const auto first = std::prev(it.base());
        if (first == messages_.begin()) return false;
        messages_.erase(messages_.begin(), first);
        return true;
    }
    return false;
}

std::vector<NativeTranscript::Message> NativeTranscript::window(qsizetype budgetChars) const {
    std::vector<Message> result;
    if (messages_.empty()) return result;
    const int size = static_cast<int>(messages_.size());
    int start = size - 1;
    qsizetype total = messageChars(messages_.back());
    while (start > 0 && total + messageChars(messages_[start - 1]) <= budgetChars) {
        --start;
        total += messageChars(messages_[start]);
    }
    // Tool results must follow their assistant call: move forward past them,
    // or back to their assistant when nothing else would remain.
    int boundary = start;
    while (boundary < size && messages_[boundary].role == QStringLiteral("tool")) ++boundary;
    if (boundary == size) {
        boundary = start;
        while (boundary > 0 && messages_[boundary].role == QStringLiteral("tool")) --boundary;
    }
    if (!isUserLike(messages_[boundary].role)) {
        Message placeholder;
        placeholder.role = QStringLiteral("user");
        placeholder.content = omittedHistoryNote();
        result.push_back(std::move(placeholder));
    }
    result.insert(result.end(), messages_.begin() + boundary, messages_.end());
    return result;
}

QJsonArray NativeTranscript::toChatMessages(const std::vector<Message>& messages, bool includeImages) {
    QJsonArray array;
    for (const Message& message : messages) {
        if (isUserLike(message.role)) {
            const QString text = sentUserText(message, includeImages);
            const std::vector<ImageAttachment>& images = sentUserImages(message, includeImages);
            // Consecutive user messages are merged: some servers reject them.
            if (!array.isEmpty() && array.last().toObject().value(QStringLiteral("role")).toString() == QStringLiteral("user")) {
                QJsonObject previous = array.last().toObject();
                const QJsonValue previousContent = previous.value(QStringLiteral("content"));
                if (previousContent.isString() && images.empty()) {
                    previous.insert(QStringLiteral("content"), previousContent.toString() + QStringLiteral("\n\n") + text);
                } else {
                    // Either side carries images: the merged content is a part list.
                    QJsonArray parts = previousContent.isArray() ? previousContent.toArray()
                                                                 : QJsonArray{chatTextPart(previousContent.toString())};
                    for (const QJsonValue& part : chatUserParts(text, images)) parts.append(part);
                    previous.insert(QStringLiteral("content"), parts);
                }
                array.replace(array.size() - 1, previous);
            } else {
                array.append(QJsonObject{{QStringLiteral("role"), QStringLiteral("user")},
                                         {QStringLiteral("content"), chatUserContent(text, images)}});
            }
        } else if (message.role == QStringLiteral("assistant")) {
            // A program nudge between two replies is not persisted; keep the
            // roles interleaved, which some servers require.
            if (!array.isEmpty() && array.last().toObject().value(QStringLiteral("role")).toString() == QStringLiteral("assistant")) {
                array.append(QJsonObject{{QStringLiteral("role"), QStringLiteral("user")},
                                         {QStringLiteral("content"), QStringLiteral("（继续）")}});
            }
            QJsonObject object{{QStringLiteral("role"), QStringLiteral("assistant")},
                               {QStringLiteral("content"), message.content}};
            // DeepSeek thinking mode rejects tool-call history without it.
            if (!message.reasoning.isEmpty()) object.insert(QStringLiteral("reasoning_content"), message.reasoning);
            if (!message.calls.empty()) {
                QJsonArray calls;
                for (const NativeToolCall& call : message.calls) {
                    calls.append(QJsonObject{{QStringLiteral("id"), call.id},
                                             {QStringLiteral("type"), QStringLiteral("function")},
                                             {QStringLiteral("function"), QJsonObject{
                                                 {QStringLiteral("name"), call.wireName},
                                                 {QStringLiteral("arguments"), call.arguments}}}});
                }
                object.insert(QStringLiteral("tool_calls"), calls);
            }
            array.append(object);
        } else if (message.role == QStringLiteral("tool")) {
            array.append(QJsonObject{{QStringLiteral("role"), QStringLiteral("tool")},
                                     {QStringLiteral("tool_call_id"), message.toolCallId},
                                     {QStringLiteral("content"), message.content}});
        }
    }
    return array;
}

QJsonArray NativeTranscript::toResponsesInput(const std::vector<Message>& messages, bool includeImages) {
    QJsonArray input;
    for (const Message& message : messages) {
        if (isUserLike(message.role)) {
            input.append(QJsonObject{{QStringLiteral("role"), QStringLiteral("user")},
                                     {QStringLiteral("content"),
                                      responsesUserContent(sentUserText(message, includeImages),
                                                           sentUserImages(message, includeImages))}});
        } else if (message.role == QStringLiteral("assistant")) {
            if (!message.responsesOutput.isEmpty()) {
                for (const QJsonValue& item : message.responsesOutput) input.append(item);
                continue;
            }
            if (!message.content.isEmpty()) {
                input.append(QJsonObject{{QStringLiteral("role"), QStringLiteral("assistant")},
                                         {QStringLiteral("content"), message.content}});
            }
            for (const NativeToolCall& call : message.calls) {
                input.append(QJsonObject{{QStringLiteral("type"), QStringLiteral("function_call")},
                                         {QStringLiteral("call_id"), call.id},
                                         {QStringLiteral("name"), call.wireName},
                                         {QStringLiteral("arguments"), call.arguments}});
            }
        } else if (message.role == QStringLiteral("tool")) {
            input.append(QJsonObject{{QStringLiteral("type"), QStringLiteral("function_call_output")},
                                     {QStringLiteral("call_id"), message.toolCallId},
                                     {QStringLiteral("output"), message.content}});
        }
    }
    return input;
}

int knownContextWindowTokens(const QString& model) {
    const QString name = model.trimmed().toLower();
    if (name.isEmpty()) return 0;
    // OpenAI o-series names are short; match them only as a name prefix.
    const QString baseName = name.section(QLatin1Char('/'), -1);
    for (const char* prefix : {"o1", "o3", "o4"}) {
        if (baseName.startsWith(QLatin1String(prefix))) return 200000;
    }
    struct Family {
        const char* marker;
        int tokens;
    };
    // Most specific markers first.
    static const Family families[] = {
        {"gpt-4.1", 1047576}, {"gpt-5", 400000}, {"gpt-4o", 128000}, {"gpt-4-turbo", 128000},
        {"claude", 200000}, {"gemini", 1048576},
        {"deepseek", 128000}, {"qwen", 131072},
        {"kimi-k2", 262144}, {"kimi", 131072}, {"moonshot", 131072},
        {"glm-4.6", 200000}, {"glm", 128000}, {"doubao", 128000},
        {"minimax", 1000000}, {"grok-4", 256000}, {"grok", 131072}};
    for (const Family& family : families) {
        if (name.contains(QLatin1String(family.marker))) return family.tokens;
    }
    return 0;
}

qsizetype historyBudgetCharsForContext(int contextTokens, int maxOutputTokens, qsizetype fixedChars) {
    const qint64 context = contextTokens > 0 ? contextTokens : 128000;
    const qint64 reply = std::clamp<qint64>(maxOutputTokens, 4096, std::max<qint64>(4096, context / 4));
    // Mixed Chinese prose and JSON; deliberately on the safe side.
    constexpr double kCharsPerToken = 1.8;
    const auto promptChars = static_cast<qsizetype>(static_cast<double>(context - reply) * kCharsPerToken);
    return std::clamp<qsizetype>(promptChars - std::max<qsizetype>(0, fixedChars), 20000, 600000);
}

bool looksLikeToolsUnsupported(int httpStatus, const QString& body) {
    if (httpStatus != 400 && httpStatus != 404 && httpStatus != 422 && httpStatus != 501) return false;
    const QString lower = lowered(body);
    if (!lower.contains(QLatin1String("tool")) && !lower.contains(QLatin1String("function"))) return false;
    return containsAny(lower, {"not support", "unsupported", "does not support", "unrecognized request argument",
                               "unknown parameter", "extra inputs are not permitted", "not available"});
}

bool looksLikeMaxCompletionTokensRequired(int httpStatus, const QString& body) {
    const QString lower = lowered(body);
    return (httpStatus == 400 || httpStatus == 422) && lower.contains(QLatin1String("max_completion_tokens"))
           && lower.contains(QLatin1String("max_tokens"));
}

bool looksLikeReasoningHistoryRejected(int httpStatus, const QString& body) {
    return (httpStatus == 400 || httpStatus == 422) && lowered(body).contains(QLatin1String("reasoning_content"));
}

bool looksLikeImageInputUnsupported(int httpStatus, const QString& body) {
    if (httpStatus != 400 && httpStatus != 404 && httpStatus != 415 && httpStatus != 422 && httpStatus != 501) return false;
    const QString lower = lowered(body);
    const bool aboutImages = containsAny(lower, {"image", "vision", "multimodal", "multi-modal"})
                             || lower.contains(QStringLiteral("图片")) || lower.contains(QStringLiteral("图像"))
                             || lower.contains(QStringLiteral("多模态"));
    if (aboutImages
        && (containsAny(lower, {"not support", "unsupported", "does not support", "doesn't support", "do not support",
                                "only supported", "unknown variant", "invalid content type", "not available",
                                "no endpoints found", "not allowed"})
            || lower.contains(QStringLiteral("不支持")))) {
        return true;
    }
    // Servers whose message content can only be a text string.
    if (lower.contains(QLatin1String("invalid type: sequence"))) return true;
    return lower.contains(QLatin1String("content"))
           && containsAny(lower, {"valid string", "must be a string", "should be a string", "expected a string",
                                  "expected string", "str type expected"});
}

bool looksLikeTemperatureUnsupported(int httpStatus, const QString& body) {
    const QString lower = lowered(body);
    return (httpStatus == 400 || httpStatus == 422) && lower.contains(QLatin1String("temperature"))
           && containsAny(lower, {"unsupported", "not support", "does not support", "only the default"});
}

} // namespace gt::ai
