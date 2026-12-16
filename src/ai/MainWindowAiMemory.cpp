#include "MainWindow.h"

#include <QJsonDocument>
#include <QJsonObject>

void MainWindow::appendAiConversationMemory(const QString& role, const QString& content,
                                            const std::vector<gt::ai::ImageAttachment>& images) {
    const QString normalizedRole = role.trimmed().isEmpty() ? QStringLiteral("note") : role.trimmed();
    QString normalizedContent = content.trimmed();
    if (normalizedContent.isEmpty() && images.empty()) {
        return;
    }
    constexpr qsizetype kMaxSingleTurnChars = 100000;
    if (normalizedContent.size() > kMaxSingleTurnChars) {
        normalizedContent = normalizedContent.left(kMaxSingleTurnChars) + QStringLiteral("\n[本轮内容已截断]");
    }
    aiConversationMemory_.push_back({normalizedRole, normalizedContent, {}, images});
    if (!images.empty()) {
        // Same rule as the native transcript: the new turn keeps its images,
        // older turns only while the total fits.
        int kept = 0;
        for (int i = aiConversationMemory_.size() - 1; i >= 0; --i) {
            AiConversationMemoryTurn& turn = aiConversationMemory_[i];
            if (turn.images.empty()) continue;
            const int count = static_cast<int>(turn.images.size());
            if (i == aiConversationMemory_.size() - 1 || kept + count <= gt::ai::kMaxConversationImages) {
                kept += count;
                continue;
            }
            turn.images.clear();
            turn.content = turn.content.isEmpty() ? gt::ai::imagesDroppedNote(count)
                                                  : turn.content + QStringLiteral("\n") + gt::ai::imagesDroppedNote(count);
            kept = gt::ai::kMaxConversationImages;
        }
    }
    // Drop old turns in one step rather than one per turn: the history then
    // starts at the same message for many requests and stays prompt-cacheable.
    constexpr int kMaxTurns = 40;
    constexpr int kTurnsAfterTrim = 24;
    if (aiConversationMemory_.size() > kMaxTurns) {
        aiConversationMemory_.remove(0, aiConversationMemory_.size() - kTurnsAfterTrim);
    }
}

void MainWindow::trimAiConversationMemory(qsizetype budgetChars) {
    const auto turnChars = [](const AiConversationMemoryTurn& turn) {
        qsizetype chars = turn.content.size();
        for (const gt::ai::ImageAttachment& image : turn.images) chars += gt::ai::imageBudgetChars(image);
        return chars;
    };
    qsizetype total = 0;
    for (const AiConversationMemoryTurn& turn : aiConversationMemory_) total += turnChars(turn);
    if (total <= budgetChars) return;
    // Same hysteresis as the native transcript: keep about 60 % of the budget.
    const auto target = static_cast<qsizetype>(static_cast<double>(budgetChars) * 0.6);
    int drop = 0;
    while (drop < aiConversationMemory_.size() - 1 && total > target) {
        total -= turnChars(aiConversationMemory_[drop]);
        ++drop;
    }
    aiConversationMemory_.remove(0, drop);
}

void MainWindow::appendAiToolMemory(const QString& toolName, const gt::ai::ToolResult& result,
                                    const QJsonObject& parameters) {
    // 工具历史只保留在 aiSessionSummary_ 这一处，不再同时塞进 aiConversationMemory_，
    // 避免每轮请求把同一份工具结果重复编码两遍，浪费输入 token。
    const QString status = result.ok ? QStringLiteral("OK") : QStringLiteral("FAILED");
    QString summaryLine = QStringLiteral("- %1 %2").arg(status, toolName.trimmed());
    // 对话历史里只有 AI 的文字回复，没有它发出的 toolCalls；记下简短参数，
    // 历史被截断后 AI 仍能知道自己已经用什么参数做过哪些操作，避免重复执行。
    if (!parameters.isEmpty()) {
        QString compactParameters = QString::fromUtf8(QJsonDocument(parameters).toJson(QJsonDocument::Compact));
        constexpr qsizetype kMaxSummaryParameterChars = 400;
        if (compactParameters.size() > kMaxSummaryParameterChars) {
            compactParameters = compactParameters.left(kMaxSummaryParameterChars) + QStringLiteral("...");
        }
        summaryLine += QStringLiteral(" 参数%1").arg(compactParameters);
    }
    summaryLine += QStringLiteral(": %1").arg(result.message.trimmed());
    if (!result.data.isEmpty()) {
        QString compactData = QString::fromUtf8(QJsonDocument(result.data).toJson(QJsonDocument::Compact));
        constexpr qsizetype kMaxSummaryDataChars = 2500;
        if (compactData.size() > kMaxSummaryDataChars) {
            compactData = compactData.left(kMaxSummaryDataChars) + QStringLiteral("...");
        }
        summaryLine += QStringLiteral(" %1").arg(compactData);
    }
    if (!summaryLine.trimmed().isEmpty()) {
        aiSessionSummary_ += summaryLine + QLatin1Char('\n');
    }
    constexpr qsizetype kMaxSessionSummaryChars = 40000;
    if (aiSessionSummary_.size() > kMaxSessionSummaryChars) {
        aiSessionSummary_ = QStringLiteral("[较早工具历史已截断]\n")
                            + aiSessionSummary_.right(kMaxSessionSummaryChars);
    }
}

MainWindow::AiTokenUsage MainWindow::extractAiTokenUsage(const QJsonObject& object) const {
    return gt::ai::tokenUsage(object);
}

MainWindow::AiTokenUsage MainWindow::extractAiTokenUsageFromStream(const QByteArray& rawStream) const {
    return gt::ai::streamTokenUsage(rawStream);
}
