#include "ai/AiToolRegistry.h"

#include <QJsonArray>
#include <QJsonDocument>
#include <QtDebug>

#include <algorithm>
#include <cmath>

namespace gt::ai {

namespace {

void appendVisibleJsonText(const QJsonValue& value, QStringList* lines) {
    if (lines == nullptr || value.isUndefined() || value.isNull()) {
        return;
    }
    if (value.isString()) {
        const QString text = value.toString().trimmed();
        if (!text.isEmpty()) {
            lines->push_back(text);
        }
        return;
    }
    if (value.isArray()) {
        const QJsonArray array = value.toArray();
        for (const QJsonValue& item : array) {
            appendVisibleJsonText(item, lines);
        }
        return;
    }
    if (value.isObject()) {
        const QJsonObject object = value.toObject();
        for (const QString& key : {QStringLiteral("text"),
                                   QStringLiteral("summary"),
                                   QStringLiteral("content"),
                                   QStringLiteral("message"),
                                   QStringLiteral("value")}) {
            appendVisibleJsonText(object.value(key), lines);
        }
        if (lines->isEmpty()) {
            const QString compact = QString::fromUtf8(QJsonDocument(object).toJson(QJsonDocument::Compact)).trimmed();
            if (!compact.isEmpty() && compact != QStringLiteral("{}")) {
                lines->push_back(compact);
            }
        }
        return;
    }

    const QString primitive = QString::fromUtf8(QJsonDocument(QJsonArray{value}).toJson(QJsonDocument::Compact));
    if (!primitive.trimmed().isEmpty()) {
        lines->push_back(primitive);
    }
}

QString visibleJsonText(const QJsonValue& value) {
    QStringList lines;
    appendVisibleJsonText(value, &lines);
    lines.removeDuplicates();
    return lines.join(QLatin1Char('\n')).trimmed();
}

QStringList extractJsonObjectCandidates(const QString& text) {
    QStringList candidates;
    int searchFrom = 0;
    while (searchFrom < text.size()) {
        const int start = text.indexOf(QLatin1Char('{'), searchFrom);
        if (start < 0) {
            break;
        }

        int depth = 0;
        bool inString = false;
        bool escaped = false;
        bool completed = false;
        for (int idx = start; idx < text.size(); ++idx) {
            const QChar ch = text.at(idx);
            if (inString) {
                if (escaped) {
                    escaped = false;
                } else if (ch == QLatin1Char('\\')) {
                    escaped = true;
                } else if (ch == QLatin1Char('"')) {
                    inString = false;
                }
                continue;
            }

            if (ch == QLatin1Char('"')) {
                inString = true;
            } else if (ch == QLatin1Char('{')) {
                ++depth;
            } else if (ch == QLatin1Char('}')) {
                --depth;
                if (depth == 0) {
                    candidates.push_back(text.mid(start, idx - start + 1));
                    searchFrom = idx + 1;
                    completed = true;
                    break;
                }
                if (depth < 0) {
                    break;
                }
            }
        }

        if (!completed) {
            searchFrom = start + 1;
        }
    }
    return candidates;
}

QString jsonTypeName(const QJsonValue& value) {
    switch (value.type()) {
    case QJsonValue::Null: return QStringLiteral("null");
    case QJsonValue::Bool: return QStringLiteral("boolean");
    case QJsonValue::Double: return QStringLiteral("number");
    case QJsonValue::String: return QStringLiteral("string");
    case QJsonValue::Array: return QStringLiteral("array");
    case QJsonValue::Object: return QStringLiteral("object");
    default: return QStringLiteral("undefined");
    }
}

bool numberLike(const QJsonValue& value, bool integer) {
    double number = 0.0;
    if (value.isDouble()) {
        number = value.toDouble();
    } else if (value.isString()) {
        bool ok = false;
        number = value.toString().trimmed().toDouble(&ok);
        if (!ok) return false;
    } else {
        return false;
    }
    return std::isfinite(number) && (!integer || std::floor(number) == number);
}

bool matchesType(const QJsonValue& value, const QString& type) {
    if (type == QStringLiteral("string")) return value.isString();
    if (type == QStringLiteral("number")) return numberLike(value, false);
    if (type == QStringLiteral("integer")) return numberLike(value, true);
    if (type == QStringLiteral("boolean")) return value.isBool();
    if (type == QStringLiteral("array")) return value.isArray();
    if (type == QStringLiteral("object")) return value.isObject();
    if (type == QStringLiteral("null")) return value.isNull();
    return true;
}

bool enumContains(const QJsonArray& values, const QJsonValue& value) {
    for (const QJsonValue& allowed : values) {
        if (allowed.isString() && value.isString()
            && allowed.toString().compare(value.toString().trimmed(), Qt::CaseInsensitive) == 0) {
            return true;
        }
        if (allowed.isDouble() && numberLike(value, false)
            && allowed.toDouble() == (value.isDouble() ? value.toDouble() : value.toString().toDouble())) {
            return true;
        }
        if (allowed == value) return true;
    }
    return false;
}

void collectViolations(const QJsonValue& value, const QJsonObject& schema, const QString& path,
                       QStringList* errors, int depth) {
    constexpr int kMaxErrors = 8;
    if (depth > 16 || errors->size() >= kMaxErrors || schema.isEmpty()) return;
    QStringList types;
    const QJsonValue typeValue = schema.value(QStringLiteral("type"));
    if (typeValue.isString()) types << typeValue.toString();
    for (const QJsonValue& item : typeValue.toArray()) types << item.toString();
    if (!types.isEmpty()
        && std::none_of(types.begin(), types.end(), [&value](const QString& type) { return matchesType(value, type); })) {
        *errors << QStringLiteral("%1 应为 %2，实际为 %3").arg(path, types.join(QLatin1Char('|')), jsonTypeName(value));
        return;
    }
    const QJsonArray enumValues = schema.value(QStringLiteral("enum")).toArray();
    if (!enumValues.isEmpty() && !value.isNull() && !enumContains(enumValues, value)) {
        QStringList allowed;
        for (const QJsonValue& item : enumValues) {
            allowed << (item.isString() ? item.toString() : QString::number(item.toDouble()));
        }
        *errors << QStringLiteral("%1 只能取 %2").arg(path, allowed.join(QLatin1Char('|')));
        return;
    }
    if (value.isObject()) {
        const QJsonObject object = value.toObject();
        for (const QJsonValue& required : schema.value(QStringLiteral("required")).toArray()) {
            const QString key = required.toString();
            if (!object.contains(key) || object.value(key).isNull()) {
                *errors << QStringLiteral("缺少必填字段 %1").arg(path.isEmpty() ? key : path + QLatin1Char('.') + key);
            }
        }
        const QJsonObject properties = schema.value(QStringLiteral("properties")).toObject();
        for (auto it = object.constBegin(); it != object.constEnd(); ++it) {
            if (!properties.contains(it.key())) continue;
            collectViolations(it.value(), properties.value(it.key()).toObject(),
                              path.isEmpty() ? it.key() : path + QLatin1Char('.') + it.key(), errors, depth + 1);
        }
    } else if (value.isArray()) {
        const QJsonObject items = schema.value(QStringLiteral("items")).toObject();
        const QJsonArray array = value.toArray();
        for (qsizetype i = 0; i < array.size() && errors->size() < kMaxErrors; ++i) {
            collectViolations(array.at(i), items, QStringLiteral("%1[%2]").arg(path).arg(i), errors, depth + 1);
        }
    }
}

int editDistance(const QString& a, const QString& b) {
    std::vector<int> row(static_cast<std::size_t>(b.size()) + 1);
    for (qsizetype j = 0; j <= b.size(); ++j) row[static_cast<std::size_t>(j)] = static_cast<int>(j);
    for (qsizetype i = 1; i <= a.size(); ++i) {
        int diagonal = row[0];
        row[0] = static_cast<int>(i);
        for (qsizetype j = 1; j <= b.size(); ++j) {
            const int above = row[static_cast<std::size_t>(j)];
            row[static_cast<std::size_t>(j)] = std::min({above + 1, row[static_cast<std::size_t>(j - 1)] + 1,
                                                          diagonal + (a.at(i - 1) == b.at(j - 1) ? 0 : 1)});
            diagonal = above;
        }
    }
    return row.back();
}

} // namespace

QJsonObject toolSchema(const char* json) {
    QJsonParseError error;
    const QJsonDocument document = QJsonDocument::fromJson(QByteArray(json), &error);
    if (error.error != QJsonParseError::NoError || !document.isObject()) {
        qWarning() << "invalid tool schema literal:" << error.errorString() << "at" << error.offset;
        return {};
    }
    return document.object();
}

ToolResult toolError(const QString& message, const QString& errorCode, bool retryable, QJsonObject data) {
    data.insert(QStringLiteral("errorCode"), errorCode);
    data.insert(QStringLiteral("retryable"), retryable);
    return {false, message, data};
}

QStringList schemaViolations(const QJsonObject& schema, const QJsonObject& parameters) {
    QStringList errors;
    collectViolations(parameters, schema, QString(), &errors, 0);
    return errors;
}

void ToolRegistry::clear() {
    entries_.clear();
}

void ToolRegistry::registerTool(const ToolSpec& spec, Handler handler) {
    const QString name = spec.name.trimmed();
    if (name.isEmpty() || !handler) {
        return;
    }
    auto it = std::find_if(entries_.begin(), entries_.end(), [&name](const Entry& entry) {
        return entry.spec.name == name;
    });
    Entry entry;
    entry.spec = spec;
    entry.spec.name = name;
    entry.handler = std::move(handler);
    if (it == entries_.end()) {
        entries_.push_back(std::move(entry));
    } else {
        *it = std::move(entry);
    }
}

bool ToolRegistry::contains(const QString& name) const {
    const QString normalized = name.trimmed();
    return std::any_of(entries_.begin(), entries_.end(), [&normalized](const Entry& entry) {
        return entry.spec.name == normalized;
    });
}

const ToolSpec* ToolRegistry::find(const QString& name) const {
    const QString normalized = name.trimmed();
    const auto it = std::find_if(entries_.begin(), entries_.end(), [&normalized](const Entry& entry) {
        return entry.spec.name == normalized;
    });
    return it == entries_.end() ? nullptr : &it->spec;
}

bool ToolRegistry::hasParameterSchema(const QString& name) const {
    const ToolSpec* spec = find(name);
    return spec != nullptr && spec->parametersSchema.contains(QStringLiteral("properties"));
}

ToolResult ToolRegistry::execute(const ToolCall& call) const {
    const QString name = call.tool.trimmed();
    auto it = std::find_if(entries_.begin(), entries_.end(), [&name](const Entry& entry) {
        return entry.spec.name == name;
    });
    if (it == entries_.end()) {
        // Closest names first: same action in another family, then spelling.
        std::vector<std::pair<int, QString>> ranked;
        const QString action = name.section(QLatin1Char('.'), -1);
        for (const Entry& entry : entries_) {
            const QString& candidate = entry.spec.name;
            int score = editDistance(name, candidate);
            if (!action.isEmpty() && candidate.section(QLatin1Char('.'), -1) == action) score = std::min(score, 2);
            if (candidate.contains(name) || name.contains(candidate)) score = std::min(score, 3);
            if (score <= std::max<int>(3, static_cast<int>(name.size()) / 3)) ranked.emplace_back(score, candidate);
        }
        std::sort(ranked.begin(), ranked.end());
        QStringList suggestions;
        for (std::size_t i = 0; i < ranked.size() && i < 3; ++i) suggestions << ranked[i].second;
        const QString hint = suggestions.isEmpty()
            ? QString()
            : QStringLiteral("可能是：%1。").arg(suggestions.join(QStringLiteral("、")));
        return toolError(QStringLiteral("未知工具：%1。%2").arg(name, hint), QStringLiteral("unknown_tool"), true,
                         {{QStringLiteral("suggestions"), QJsonArray::fromStringList(suggestions)}});
    }
    if (it->spec.parametersSchema.contains(QStringLiteral("properties"))) {
        const QStringList violations = schemaViolations(it->spec.parametersSchema, call.parameters);
        if (!violations.isEmpty()) {
            return toolError(QStringLiteral("参数不符合 %1 的 schema，未执行：%2").arg(name, violations.join(QStringLiteral("；"))),
                             QStringLiteral("invalid_parameters"), true,
                             {{QStringLiteral("violations"), QJsonArray::fromStringList(violations)},
                              {QStringLiteral("schema"), it->spec.parametersSchema}});
        }
    }
    return it->handler(call.parameters);
}

std::vector<ToolSpec> ToolRegistry::specs() const {
    std::vector<ToolSpec> result;
    result.reserve(entries_.size());
    for (const Entry& entry : entries_) result.push_back(entry.spec);
    return result;
}

QString ToolRegistry::promptText() const {
    QStringList lines;
    for (const Entry& entry : entries_) {
        QString line = QStringLiteral("- %1: %2")
                           .arg(entry.spec.name, entry.spec.description);
        if (!entry.spec.parametersSchema.isEmpty()) {
            line += QStringLiteral(" 参数: ");
            line += QString::fromUtf8(QJsonDocument(entry.spec.parametersSchema)
                                          .toJson(QJsonDocument::Compact));
        }
        lines.push_back(line);
    }
    return lines.join(QLatin1Char('\n'));
}

QString toolResultToText(const ToolResult& result) {
    QJsonObject root;
    root.insert(QStringLiteral("ok"), result.ok);
    root.insert(QStringLiteral("message"), result.message);
    if (!result.data.isEmpty()) {
        root.insert(QStringLiteral("data"), result.data);
    }
    return QString::fromUtf8(QJsonDocument(root).toJson(QJsonDocument::Compact));
}

QString extractJsonObjectText(const QString& text) {
    const QStringList candidates = extractJsonObjectCandidates(text);
    if (candidates.isEmpty()) {
        return QString();
    }
    return candidates.front();
}

bool parseToolEnvelope(const QString& text,
                       QString* reply,
                       QString* process,
                       std::vector<ToolCall>* toolCalls,
                       bool* finalFlag,
                       QString* errorMessage) {
    if (reply != nullptr) {
        reply->clear();
    }
    if (process != nullptr) {
        process->clear();
    }
    if (toolCalls != nullptr) {
        toolCalls->clear();
    }
    if (finalFlag != nullptr) {
        *finalFlag = true;
    }

    const QStringList candidates = extractJsonObjectCandidates(text);
    if (candidates.isEmpty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("No JSON object found.");
        }
        return false;
    }

    QJsonParseError parseError;
    QJsonObject root;
    QJsonObject firstValidObject;
    std::vector<ToolCall> collectedSingleToolCalls;
    bool foundValidObject = false;
    bool foundEnvelopeObject = false;
    QString lastParseError;
    for (const QString& candidate : candidates) {
        parseError = QJsonParseError();
        const QJsonDocument doc = QJsonDocument::fromJson(candidate.toUtf8(), &parseError);
        if (parseError.error != QJsonParseError::NoError || !doc.isObject()) {
            lastParseError = parseError.errorString();
            continue;
        }
        const QJsonObject object = doc.object();
        if (!foundValidObject) {
            firstValidObject = object;
            root = object;
            foundValidObject = true;
        }
        const QJsonArray calls = object.value(QStringLiteral("toolCalls")).toArray();
        if (!calls.isEmpty()
            || object.contains(QStringLiteral("reply"))
            || object.contains(QStringLiteral("thinking"))
            || object.contains(QStringLiteral("final"))) {
            root = object;
            foundEnvelopeObject = true;
            break;
        }
        if (object.contains(QStringLiteral("tool"))
            && object.value(QStringLiteral("tool")).isString()
            && object.value(QStringLiteral("parameters")).isObject()) {
            ToolCall call;
            call.tool = object.value(QStringLiteral("tool")).toString().trimmed();
            call.parameters = object.value(QStringLiteral("parameters")).toObject();
            if (!call.tool.isEmpty()) {
                collectedSingleToolCalls.push_back(std::move(call));
            }
        }
    }

    if (!foundValidObject) {
        if (errorMessage != nullptr) {
            *errorMessage = lastParseError.isEmpty() ? QStringLiteral("No valid JSON object found.") : lastParseError;
        }
        return false;
    }
    if (!foundEnvelopeObject && !collectedSingleToolCalls.empty()) {
        root = firstValidObject;
    }

    if (reply != nullptr) {
        *reply = visibleJsonText(root.value(QStringLiteral("reply")));
    }
    if (process != nullptr) {
        QJsonValue processValue = root.value(QStringLiteral("thinking"));
        if (processValue.isUndefined()) {
            processValue = root.value(QStringLiteral("reasoning_summary"));
        }
        if (processValue.isUndefined()) {
            processValue = root.value(QStringLiteral("reasoning"));
        }
        if (processValue.isUndefined()) {
            processValue = root.value(QStringLiteral("process"));
        }
        *process = visibleJsonText(processValue);
    }
    if (finalFlag != nullptr && root.contains(QStringLiteral("final"))) {
        *finalFlag = root.value(QStringLiteral("final")).toBool(true);
    }
    if (toolCalls != nullptr) {
        const QJsonArray calls = root.value(QStringLiteral("toolCalls")).toArray();
        if (!calls.isEmpty()) {
            toolCalls->reserve(static_cast<std::size_t>(calls.size()));
        }
        for (const QJsonValue& value : calls) {
            const QJsonObject object = value.toObject();
            ToolCall call;
            call.tool = object.value(QStringLiteral("tool")).toString().trimmed();
            call.parameters = object.value(QStringLiteral("parameters")).toObject();
            if (!call.tool.isEmpty()) {
                toolCalls->push_back(std::move(call));
            }
        }
        if (toolCalls->empty() && !collectedSingleToolCalls.empty()) {
            *toolCalls = std::move(collectedSingleToolCalls);
        }
        if (toolCalls->empty()
            && root.contains(QStringLiteral("tool"))
            && root.value(QStringLiteral("tool")).isString()) {
            ToolCall call;
            call.tool = root.value(QStringLiteral("tool")).toString().trimmed();
            call.parameters = root.value(QStringLiteral("parameters")).toObject();
            if (!call.tool.isEmpty()) {
                toolCalls->push_back(std::move(call));
            }
        }
    }
    return true;
}

} // namespace gt::ai
