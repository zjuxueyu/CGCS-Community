#pragma once

#include <QCoreApplication>
#include <QString>

namespace gt::ui {

// Chosen once before any window or worker is constructed. Model data, file keys,
// tool names and numerical conventions are independent of the display language.
inline bool englishUi = false;
inline bool isEnglish() noexcept { return englishUi; }

inline QString displayText(const QString& source) {
    if (!isEnglish() || source.isEmpty()) return source;
    if (source.contains(QChar::Null)) return source;
    const QByteArray key = source.toUtf8();
    return QCoreApplication::translate("CGCS", key.constData());
}

// The two agents share a language preference. Apply it to instructions owned by
// CGCS only, before interpolating user input, project content or tool results.
inline QString responseLanguage() {
    return QStringLiteral("Write all user-facing text in English, including questions, progress updates and "
                          "final answers. Keep identifiers, tool names, JSON keys, enum values, file paths, "
                          "user-provided names and units unchanged.");
}
inline QString agentInstructions(QString instructions) {
    if (!isEnglish()) return instructions;
    instructions.replace(QStringLiteral("禁止输出英文句子、英文标题或英文规划说明"), QStringLiteral("使用英文"))
                .replace(QStringLiteral("禁止英文句子、英文标题和英文规划说明"), QStringLiteral("使用英文"))
                .replace(QStringLiteral("输出前把英文说明改写成中文"), QStringLiteral("保持英文输出"))
                .replace(QStringLiteral("简体中文"), QStringLiteral("英语"))
                .replace(QStringLiteral("中文"), QStringLiteral("英文"));
    return instructions + QStringLiteral("\n\n") + responseLanguage();
}

} // namespace gt::ui
