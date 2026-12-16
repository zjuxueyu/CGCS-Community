#include "ai/AiNativeTools.h"

#include <QCoreApplication>
#include <QJsonDocument>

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
QJsonObject json(const char* text) { return QJsonDocument::fromJson(QByteArray(text)).object(); }
using gt::ai::NativeTranscript;
using gt::ai::NativeTurn;
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);

    // Names and definitions.
    check(gt::ai::wireToolName(QStringLiteral("model.create_line_elements")) == QStringLiteral("model__create_line_elements"),
          "dots become double underscores");
    check(gt::ai::wireToolName(QStringLiteral("a b/c")) == QStringLiteral("a_b_c"), "invalid characters are replaced");
    const std::vector<gt::ai::ToolSpec> specs = {
        {QStringLiteral("query.find_items"), QStringLiteral("筛选"),
         json(R"({"type":"object","properties":{"ids":{"type":"array"},"nested":{"type":"object","properties":{"xs":{"type":["array","null"]}}}}})")},
        {QStringLiteral("cache.list"), QStringLiteral("列出"), QJsonObject{}}};
    const QJsonArray chatTools = gt::ai::nativeToolDefinitions(specs, false);
    const QJsonObject chatFunction = chatTools[0].toObject().value(QStringLiteral("function")).toObject();
    check(chatTools.size() == 2 && chatFunction.value(QStringLiteral("name")).toString() == QStringLiteral("query__find_items"),
          "chat tools nest the function object");
    const QJsonObject properties = chatFunction.value(QStringLiteral("parameters")).toObject().value(QStringLiteral("properties")).toObject();
    check(properties.value(QStringLiteral("ids")).toObject().contains(QStringLiteral("items")),
          "arrays without items are completed for strict validators");
    check(properties.value(QStringLiteral("nested")).toObject().value(QStringLiteral("properties")).toObject()
              .value(QStringLiteral("xs")).toObject().contains(QStringLiteral("items")),
          "nested nullable arrays are completed too");
    check(chatFunction.value(QStringLiteral("description")).toString().startsWith(QStringLiteral("[query.find_items]")),
          "description keeps the guide tool name");
    const QJsonObject emptyParameters = chatTools[1].toObject().value(QStringLiteral("function")).toObject()
                                            .value(QStringLiteral("parameters")).toObject();
    check(emptyParameters.value(QStringLiteral("type")).toString() == QStringLiteral("object")
              && emptyParameters.contains(QStringLiteral("properties")),
          "tools without a schema get an empty object schema");
    const QJsonObject responsesTool = gt::ai::nativeToolDefinitions(specs, true)[0].toObject();
    check(responsesTool.value(QStringLiteral("name")).toString() == QStringLiteral("query__find_items")
              && !responsesTool.contains(QStringLiteral("function")),
          "Responses tools are flat");

    // Chat streaming: fragmented arguments, DeepSeek reasoning, two calls.
    gt::ai::NativeStreamCollector chat;
    QString reasoning = chat.consumeChatChunk(json(R"({"choices":[{"delta":{"reasoning_content":"先查"}}]})"));
    reasoning += chat.consumeChatChunk(json(R"({"choices":[{"delta":{"reasoning_content":"节点"}}]})"));
    chat.consumeChatChunk(json(R"({"choices":[{"delta":{"tool_calls":[{"index":0,"id":"call_a","type":"function","function":{"name":"query__find_items","arguments":"{\"item"}}]}}]})"));
    chat.consumeChatChunk(json(R"({"choices":[{"delta":{"tool_calls":[{"index":0,"function":{"arguments":"Type\":\"subnodes\"}"}}]}}]})"));
    chat.consumeChatChunk(json(R"({"choices":[{"delta":{"tool_calls":[{"index":1,"id":"call_b","function":{"name":"agent__plan","arguments":"{}"}}]},"finish_reason":"tool_calls"}]})"));
    check(reasoning == QStringLiteral("先查节点") && chat.hasToolCalls(), "reasoning deltas are returned for live display");
    NativeTurn turn = chat.turn(QStringLiteral("正在查询"));
    check(turn.valid && turn.calls.size() == 2 && turn.calls[0].id == QStringLiteral("call_a")
              && turn.calls[0].arguments == QStringLiteral("{\"itemType\":\"subnodes\"}")
              && turn.calls[1].wireName == QStringLiteral("agent__plan") && turn.reasoning == QStringLiteral("先查节点"),
          "fragmented tool calls are reassembled by index");

    // Responses streaming: the completed response is authoritative.
    gt::ai::NativeStreamCollector responses;
    responses.consumeResponsesEvent(QStringLiteral("response.output_item.done"),
        json(R"({"item":{"type":"function_call","call_id":"c1","name":"cache__list","arguments":"{}"}})"));
    responses.consumeResponsesEvent(QStringLiteral("response.completed"), json(R"({"response":{"output":[
        {"type":"reasoning","id":"rs_1","summary":[]},
        {"type":"function_call","id":"fc_1","call_id":"c1","name":"cache__list","arguments":"{}"},
        {"type":"function_call","id":"fc_2","call_id":"c2","name":"agent__plan","arguments":"{\"action\":\"get\"}"}]}})"));
    turn = responses.turn(QString());
    check(turn.calls.size() == 2 && turn.calls[1].id == QStringLiteral("c2") && turn.responsesOutput.size() == 3,
          "Responses output items and calls are kept");

    // Transcript pairing and conversion.
    NativeTranscript transcript;
    transcript.appendUser(QStringLiteral("建一个网架"));
    NativeTurn first;
    first.valid = true;
    first.content = QStringLiteral("先建立计划");
    first.reasoning = QStringLiteral("思考过程");
    first.calls = {{QStringLiteral("call_1"), QStringLiteral("agent__plan"), QStringLiteral("{}")},
                   {QStringLiteral("call_2"), QStringLiteral("query__model_summary"), QStringLiteral("{}")}};
    transcript.appendAssistant(first);
    transcript.appendToolResult(QStringLiteral("call_1"), QStringLiteral("{\"ok\":true}"));
    check(transcript.hasOpenCalls(), "one unanswered call keeps the turn open");
    transcript.answerOpenCalls(QStringLiteral("未执行"));
    check(!transcript.hasOpenCalls() && transcript.messages().size() == 4
              && transcript.messages().back().toolCallId == QStringLiteral("call_2"),
          "answerOpenCalls answers only the missing call");
    NativeTurn text;
    text.valid = true;
    text.content = QStringLiteral("完成");
    transcript.appendAssistant(text);
    NativeTurn second = first;
    second.calls = {{QStringLiteral("call_3"), QStringLiteral("cache__list"), QStringLiteral("{}")}};
    transcript.appendAssistant(second);
    transcript.appendToolResult(QStringLiteral("call_3"), QString(40000, QLatin1Char('x')));
    check(transcript.messages().back().content.size() < 31000, "huge tool results are truncated");

    const QJsonArray chatMessages = NativeTranscript::toChatMessages(transcript.window(1000000));
    const QJsonObject assistant = chatMessages[1].toObject();
    check(assistant.value(QStringLiteral("reasoning_content")).toString() == QStringLiteral("思考过程")
              && assistant.value(QStringLiteral("tool_calls")).toArray().size() == 2
              && assistant.value(QStringLiteral("tool_calls")).toArray()[0].toObject().value(QStringLiteral("function")).toObject()
                     .value(QStringLiteral("name")).toString() == QStringLiteral("agent__plan"),
          "assistant tool calls carry DeepSeek reasoning_content");
    check(chatMessages[2].toObject().value(QStringLiteral("role")).toString() == QStringLiteral("tool")
              && chatMessages[2].toObject().value(QStringLiteral("tool_call_id")).toString() == QStringLiteral("call_1"),
          "tool results reference their call ids");
    // [user, assistant, tool, tool, assistant(text), user(继续), assistant(call_3), tool]
    check(chatMessages.size() == 8 && chatMessages[5].toObject().value(QStringLiteral("role")).toString() == QStringLiteral("user"),
          "two consecutive assistant messages are separated by a placeholder user message");

    const QJsonArray input = NativeTranscript::toResponsesInput(transcript.window(1000000));
    bool hasOutput = false;
    bool hasCall = false;
    for (const QJsonValue& item : input) {
        hasOutput = hasOutput || item.toObject().value(QStringLiteral("type")).toString() == QStringLiteral("function_call_output");
        hasCall = hasCall || item.toObject().value(QStringLiteral("type")).toString() == QStringLiteral("function_call");
    }
    check(hasOutput && hasCall, "Responses input carries function calls and outputs");
    NativeTranscript rawResponses;
    NativeTurn raw;
    raw.valid = true;
    raw.responsesOutput = turn.responsesOutput;
    raw.calls = turn.calls;
    rawResponses.appendUser(QStringLiteral("x"));
    rawResponses.appendAssistant(raw);
    check(NativeTranscript::toResponsesInput(rawResponses.messages()).size() == 4,
          "raw Responses output (with reasoning item) is passed back verbatim");

    // Windowing never separates a call from its results or starts with a tool.
    const auto small = transcript.window(200);
    check(!small.empty() && small.front().role == QStringLiteral("user"), "a cut window starts with a user message");
    for (std::size_t i = 0; i < small.size(); ++i) {
        if (small[i].role == QStringLiteral("tool")) {
            check(i > 0 && (small[i - 1].role == QStringLiteral("tool") || !small[i - 1].calls.empty()),
                  "every tool message in the window follows its assistant call");
        }
    }
    check(NativeTranscript::toChatMessages({{QStringLiteral("user"), QStringLiteral("a")}, {QStringLiteral("user"), QStringLiteral("b")}}).size() == 1,
          "consecutive user messages are merged");

    NativeTranscript restart = transcript;
    restart.appendUser(QStringLiteral("继续"));
    restart.appendAssistant(first);
    restart.answerOpenCalls(QStringLiteral("ok"));
    check(restart.dropBeforeLastUser() && restart.messages().front().content == QStringLiteral("继续")
              && restart.messages().size() == 4 && !restart.dropBeforeLastUser(),
          "history can restart at the latest user message, once");
    check(gt::ai::looksLikeReasoningHistoryRejected(400,
              QStringLiteral("Missing `reasoning_content` field in the assistant message at message index 3")),
          "DeepSeek reasoning pass-back errors are recognised");

    // Guide packs loaded mid-conversation travel as user messages at the end.
    NativeTranscript guided;
    guided.appendUser(QStringLiteral("建网架"));
    guided.appendGuide(QStringLiteral("补充 CGCS 操作指南（新加载：loads_constraints）"), {QStringLiteral("loads_constraints")});
    const QJsonArray guidedChat = NativeTranscript::toChatMessages(guided.messages());
    check(guidedChat.size() == 1 && guidedChat[0].toObject().value(QStringLiteral("content")).toString().contains(QStringLiteral("补充 CGCS"))
              && guided.guidePacks() == QStringList{QStringLiteral("loads_constraints")},
          "a guide message is sent as user text and remembers its packs");

    // Trimming drops history in one large step and keeps calls with results.
    NativeTranscript longRun;
    longRun.appendUser(QStringLiteral("长任务"));
    for (int i = 0; i < 40; ++i) {
        NativeTurn step;
        step.valid = true;
        step.content = QString(200, QLatin1Char('a'));
        step.calls = {{QStringLiteral("c%1").arg(i), QStringLiteral("query__model_summary"), QStringLiteral("{}")}};
        longRun.appendAssistant(step);
        longRun.appendToolResult(QStringLiteral("c%1").arg(i), QString(800, QLatin1Char('r')));
    }
    const qsizetype budget = 20000;
    check(longRun.totalChars() > budget, "fixture exceeds the budget");
    check(longRun.trimToBudget(budget, 0.6, QStringLiteral("省略摘要")), "an over-budget transcript is trimmed");
    check(longRun.totalChars() <= budget * 0.6 + 2000 && longRun.messages().front().role == QStringLiteral("user")
              && longRun.messages().front().content == QStringLiteral("省略摘要")
              && longRun.messages()[1].role == QStringLiteral("assistant"),
          "trimming keeps about 60 % and starts with the placeholder before a whole assistant turn");
    const QString firstKept = longRun.messages()[1].calls.front().id;
    NativeTurn more;
    more.valid = true;
    more.content = QStringLiteral("继续");
    longRun.appendAssistant(more);
    check(!longRun.trimToBudget(budget, 0.6, QStringLiteral("省略摘要")) && longRun.messages()[1].calls.front().id == firstKept,
          "the next turns do not move the start of the conversation");

    // Context window and history budget.
    check(gt::ai::knownContextWindowTokens(QStringLiteral("deepseek-v4-pro")) == 128000
              && gt::ai::knownContextWindowTokens(QStringLiteral("gpt-4.1-mini")) == 1047576
              && gt::ai::knownContextWindowTokens(QStringLiteral("o3-mini")) == 200000
              && gt::ai::knownContextWindowTokens(QStringLiteral("glm-4.1v")) == 128000
              && gt::ai::knownContextWindowTokens(QStringLiteral("my-local-model")) == 0,
          "context windows are inferred from model families");
    const qsizetype small128k = gt::ai::historyBudgetCharsForContext(128000, 100000, 100000);
    const qsizetype large1m = gt::ai::historyBudgetCharsForContext(1000000, 100000, 100000);
    check(small128k == 72800 && large1m == 600000
              && gt::ai::historyBudgetCharsForContext(0, 8192, 0) == gt::ai::historyBudgetCharsForContext(128000, 8192, 0)
              && gt::ai::historyBudgetCharsForContext(32000, 8192, 100000) == 20000,
          "the history budget is what the context window leaves after reply and fixed prompt");

    // Per-reply stream buffer.
    QObject reply;
    gt::ai::ReplyStreamBuffer* buffer = gt::ai::replyStreamBuffer(&reply);
    buffer->text += QStringLiteral("abc");
    check(gt::ai::replyStreamBuffer(&reply) == buffer && buffer->text == QStringLiteral("abc"),
          "the stream buffer is found again on the same reply");

    // Parameter validation against tool schemas.
    const QJsonObject schema = gt::ai::toolSchema(R"JSON({"type":"object","required":["loads"],"properties":{
        "loads":{"type":"array","items":{"type":"object","required":["targetKind","targetElementId"],"properties":{
            "targetKind":{"type":"string","enum":["line","beam"]},"targetElementId":{"type":"integer"},"pz":{"type":"number"}}}},
        "fitView":{"type":"boolean"}}})JSON");
    check(schema.contains(QStringLiteral("properties")) && gt::ai::toolSchema("{bad").isEmpty(), "schema literals are parsed");
    check(gt::ai::schemaViolations(schema, json(R"({"loads":[{"targetKind":"Beam","targetElementId":"12","pz":-1000}]})")).isEmpty(),
          "enum case and numeric strings are accepted");
    const QStringList violations = gt::ai::schemaViolations(schema,
        json(R"({"loads":[{"targetKind":"shell","targetElementId":1.5},{"pz":"x"}],"fitView":"yes","extra":1})"));
    check(violations.size() == 6 && violations.join(QString()).contains(QStringLiteral("loads[0].targetKind"))
              && violations.join(QString()).contains(QStringLiteral("缺少必填字段 loads[1].targetKind"))
              && violations.join(QString()).contains(QStringLiteral("fitView")),
          "enum, integer, required, type errors are reported with paths; extra fields are ignored");
    check(gt::ai::schemaViolations(schema, json("{}")).join(QString()).contains(QStringLiteral("缺少必填字段 loads")),
          "a missing top-level field is reported");

    gt::ai::ToolRegistry registry;
    int handlerCalls = 0;
    registry.registerTool({QStringLiteral("load.create_line_loads"), QStringLiteral("线荷载"), schema},
                          [&handlerCalls](const QJsonObject&) { ++handlerCalls; return gt::ai::ToolResult{true, QStringLiteral("ok"), {}}; });
    registry.registerTool({QStringLiteral("load.create_point_loads"), QStringLiteral("点荷载"), {}},
                          [&handlerCalls](const QJsonObject&) { ++handlerCalls; return gt::ai::ToolResult{true, QStringLiteral("ok"), {}}; });
    gt::ai::ToolResult rejected = registry.execute({QStringLiteral("load.create_line_loads"), json(R"({"loads":[{"targetKind":"x"}]})")});
    check(!rejected.ok && handlerCalls == 0 && rejected.data.value(QStringLiteral("errorCode")).toString() == QStringLiteral("invalid_parameters")
              && rejected.data.value(QStringLiteral("retryable")).toBool() && rejected.data.contains(QStringLiteral("schema")),
          "invalid parameters never reach the handler and return the schema");
    check(registry.execute({QStringLiteral("load.create_line_loads"), json(R"({"loads":[{"targetKind":"line","targetElementId":3}]})")}).ok
              && handlerCalls == 1,
          "valid parameters run the handler");
    check(registry.execute({QStringLiteral("load.create_point_loads"), json(R"({"anything":1})")}).ok && handlerCalls == 2,
          "tools without a schema are not validated");
    check(registry.hasParameterSchema(QStringLiteral("load.create_line_loads"))
              && !registry.hasParameterSchema(QStringLiteral("load.create_point_loads")),
          "schema presence is reported per tool");
    const gt::ai::ToolResult unknown = registry.execute({QStringLiteral("loads.create_line_loads"), {}});
    check(!unknown.ok && unknown.data.value(QStringLiteral("errorCode")).toString() == QStringLiteral("unknown_tool")
              && unknown.data.value(QStringLiteral("suggestions")).toArray().first().toString() == QStringLiteral("load.create_line_loads"),
          "an unknown tool suggests the closest registered name");
    const gt::ai::ToolResult cancelled = gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
    check(!cancelled.ok && !cancelled.data.value(QStringLiteral("retryable")).toBool(true), "toolError marks retryability");

    // Provider error classification.
    check(gt::ai::looksLikeToolsUnsupported(400, QStringLiteral("{\"error\":\"This model does not support tools\"}")),
          "tools unsupported detected");
    check(!gt::ai::looksLikeToolsUnsupported(400, QStringLiteral("invalid api key")), "unrelated errors are not tool errors");
    check(gt::ai::looksLikeMaxCompletionTokensRequired(400,
              QStringLiteral("Unsupported parameter: 'max_tokens' is not supported with this model. Use 'max_completion_tokens' instead.")),
          "OpenAI reasoning models need max_completion_tokens");
    check(gt::ai::looksLikeTemperatureUnsupported(400,
              QStringLiteral("Unsupported value: 'temperature' does not support 0.2 with this model. Only the default (1) value is supported.")),
          "temperature restriction detected");

    // Images attached to user messages.
    const auto picture = [](const char* payload, int width = 1500, int height = 750) {
        return gt::ai::ImageAttachment{QStringLiteral("image/png"), QByteArray(payload), width, height};
    };
    {
        NativeTranscript pictures;
        pictures.appendUser(QStringLiteral("按这张图建模"), {picture("AAAA")});
        check(pictures.imageCount() == 1 && pictures.messages().back().content == QStringLiteral("按这张图建模"),
              "a user message keeps its images next to its text");
        std::vector<NativeTranscript::Message> request = pictures.messages();
        NativeTranscript::Message tail;
        tail.role = QStringLiteral("user");
        tail.content = QStringLiteral("模型摘要");
        request.push_back(tail);
        const QJsonArray chatMessages = NativeTranscript::toChatMessages(request);
        const QJsonArray parts = chatMessages[0].toObject().value(QStringLiteral("content")).toArray();
        check(chatMessages.size() == 1 && parts.size() == 3
                  && parts[0].toObject().value(QStringLiteral("text")).toString() == QStringLiteral("按这张图建模")
                  && parts[1].toObject().value(QStringLiteral("type")).toString() == QStringLiteral("image_url")
                  && parts[1].toObject().value(QStringLiteral("image_url")).toObject().value(QStringLiteral("url")).toString()
                         == QStringLiteral("data:image/png;base64,AAAA")
                  && parts[2].toObject().value(QStringLiteral("text")).toString() == QStringLiteral("模型摘要"),
              "chat: text, image and the merged tail become one part list");
        const QJsonArray responsesInput = NativeTranscript::toResponsesInput(pictures.messages());
        const QJsonArray inputParts = responsesInput[0].toObject().value(QStringLiteral("content")).toArray();
        check(inputParts.size() == 2
                  && inputParts[0].toObject().value(QStringLiteral("type")).toString() == QStringLiteral("input_text")
                  && inputParts[1].toObject().value(QStringLiteral("type")).toString() == QStringLiteral("input_image")
                  && inputParts[1].toObject().value(QStringLiteral("image_url")).toString() == QStringLiteral("data:image/png;base64,AAAA"),
              "Responses: input_text and input_image parts");
        const QJsonArray withoutImages = NativeTranscript::toChatMessages(request, false);
        const QJsonValue plain = withoutImages[0].toObject().value(QStringLiteral("content"));
        check(plain.isString() && plain.toString().contains(QStringLiteral("不支持图片输入"))
                  && !QJsonDocument(withoutImages).toJson().contains("data:image") && pictures.imageCount() == 1,
              "a model without image input gets a note; the images stay in the transcript");
        check(NativeTranscript::toChatMessages({tail})[0].toObject().value(QStringLiteral("content")).isString(),
              "messages without images keep a plain string content");

        NativeTranscript imageOnly;
        imageOnly.appendUser(QString(), {picture("BBBB")});
        check(imageOnly.messages().size() == 1
                  && NativeTranscript::toChatMessages(imageOnly.messages())[0].toObject().value(QStringLiteral("content")).toArray().size() == 1,
              "an image without text is still a message");

        // Budget: an image counts by its area, not by its base64 length.
        NativeTranscript large;
        large.appendUser(QStringLiteral("图"), {gt::ai::ImageAttachment{QStringLiteral("image/png"), QByteArray(400000, 'A'), 1500, 750}});
        check(large.totalChars() < 10000 && large.totalChars() > 2000, "an image costs a few thousand budget characters");
        check(gt::ai::imageBudgetChars(picture("A", 3000, 3000)) == gt::ai::imageBudgetChars(picture("A", 4000, 4000)),
              "the cost of one image is capped");

        // Older images leave the conversation once the newest ones fill the limit.
        NativeTranscript rolling;
        rolling.appendUser(QStringLiteral("第一批"), {picture("1"), picture("2")});
        rolling.appendAssistant(NativeTurn{true, QStringLiteral("好的"), {}, {}, {}});
        rolling.appendUser(QStringLiteral("第二批"), {picture("3"), picture("4")});
        check(rolling.imageCount() == 4, "images stay while the total fits");
        rolling.appendUser(QStringLiteral("第三批"), {picture("5")});
        check(rolling.imageCount() == 3 && rolling.messages()[0].images.empty()
                  && rolling.messages()[0].content.contains(QStringLiteral("第一批"))
                  && rolling.messages()[0].content.contains(QStringLiteral("已移出上下文"))
                  && rolling.messages()[2].images.size() == 2 && rolling.messages().back().images.size() == 1,
              "the oldest images are replaced by a note");
        rolling.appendUser(QStringLiteral("第四批"), {picture("6"), picture("7"), picture("8"), picture("9")});
        check(rolling.imageCount() == 4 && rolling.messages().back().images.size() == 4,
              "the newest message always keeps its own images");
        rolling.appendUser(QStringLiteral("没有图片的追问"));
        check(rolling.imageCount() == 4, "a text message drops no images");
    }
    check(gt::ai::looksLikeImageInputUnsupported(400,
              QStringLiteral("Failed to deserialize the JSON body into the target type: messages[1]: unknown variant `image_url`, expected `text`")),
          "a text-only chat endpoint rejecting image_url is detected");
    check(gt::ai::looksLikeImageInputUnsupported(400,
              QStringLiteral("Invalid content type. image_url is only supported by certain models.")),
          "OpenAI's text-only model error is detected");
    check(gt::ai::looksLikeImageInputUnsupported(404, QStringLiteral("No endpoints found that support image input")),
          "a router without an image-capable endpoint is detected");
    check(gt::ai::looksLikeImageInputUnsupported(422,
              QStringLiteral("{\"detail\":[{\"loc\":[\"body\",\"messages\",1,\"content\"],\"msg\":\"Input should be a valid string\"}]}")),
          "a server that only takes string content is detected");
    check(gt::ai::looksLikeImageInputUnsupported(400, QStringLiteral("该模型不支持图片输入")), "Chinese provider messages are detected");
    check(!gt::ai::looksLikeImageInputUnsupported(400, QStringLiteral("This model does not support tools"))
              && !gt::ai::looksLikeImageInputUnsupported(401, QStringLiteral("image input is not supported"))
              && !gt::ai::looksLikeImageInputUnsupported(400, QStringLiteral("maximum context length exceeded")),
          "other rejections are not image errors");

    std::cout << "PASS " << checks << " native tool checks\n";
    return 0;
}
