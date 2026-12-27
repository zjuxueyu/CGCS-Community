#pragma once

#include "ai/AiToolRegistry.h"

namespace gt::ai {

// This is a transport-only alias. Do not register it as a tool or rewrite
// the provider transcript: each original call ID still needs exactly one reply.
inline const QString nativeTemplateGroup = QStringLiteral("template.create");
inline const QString templatePrefix = QStringLiteral("template.create_");
inline constexpr std::size_t nativeFunctionLimit = 128;

// Direct and historical tool names have already been resolved by the caller.
// Only a single template object may be unpacked. Nested fields are checked by
// the registry against the unmodified tool's own schema before any mutation.
inline ToolCall unpackNativeCall(const QString& name, const QJsonObject& args, QString& error) {
    if (name != QStringLiteral("template__create") && name != nativeTemplateGroup) return {name, args};
    if (args.size() == 1) {
        const auto it = args.constBegin();
        if (!it.key().isEmpty() && it.value().isObject())
            return {templatePrefix + it.key(), it.value().toObject()};
    }
    error = QStringLiteral("template__create 需要且仅接受一个模板参数对象，例如 {\"space_frame\":{...}}。");
    return {name, args};
}

} // namespace gt::ai
