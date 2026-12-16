#pragma once

#include <QJsonObject>
#include <QString>
#include <QStringList>

#include <functional>
#include <vector>

namespace gt::ai {

struct ToolCall {
    QString tool;
    QJsonObject parameters;
};

struct ToolResult {
    bool ok = false;
    QString message;
    QJsonObject data;
};

struct ToolSpec {
    QString name;
    QString description;
    QJsonObject parametersSchema;
};

// Parses a JSON-schema literal written next to a tool registration. A syntax
// error yields an empty schema (and is caught by the registration tests).
QJsonObject toolSchema(const char* json);

// A failed result with a machine-readable reason. The agent loop decides from
// errorCode/retryable (not from the message text) whether to retry a call.
ToolResult toolError(const QString& message, const QString& errorCode, bool retryable, QJsonObject data = {});

// Problems of parameters against a tool's JSON schema: required fields,
// types (numbers may be numeric strings), enum values, nested objects and
// array items. Unknown extra fields are not reported.
QStringList schemaViolations(const QJsonObject& schema, const QJsonObject& parameters);

class ToolRegistry {
public:
    using Handler = std::function<ToolResult(const QJsonObject&)>;

    void clear();
    void registerTool(const ToolSpec& spec, Handler handler);
    bool contains(const QString& name) const;
    const ToolSpec* find(const QString& name) const;
    // A declared parameter schema (with "properties") is validated before the
    // handler runs and carries the whole parameter contract.
    bool hasParameterSchema(const QString& name) const;
    ToolResult execute(const ToolCall& call) const;
    QString promptText() const;
    std::vector<ToolSpec> specs() const;

private:
    struct Entry {
        ToolSpec spec;
        Handler handler;
    };

    std::vector<Entry> entries_;
};

QString toolResultToText(const ToolResult& result);
QString extractJsonObjectText(const QString& text);
bool parseToolEnvelope(const QString& text,
                       QString* reply,
                       QString* process,
                       std::vector<ToolCall>* toolCalls,
                       bool* finalFlag,
                       QString* errorMessage);

} // namespace gt::ai
