#include "ui/UiLanguage.h"
#include "MainWindow.h"
#include "ai/AiToolHelpers.h"
#include "ai/tools/AiToolSharedHelpers.h"

#include <QAbstractButton>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QEvent>
#include <QEventLoop>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMessageBox>
#include <QNetworkReply>
#include <QPushButton>
#include <QRegularExpression>

#include <algorithm>
#include <cmath>
#include <optional>

namespace {

// Tools reuse the GUI task runners, which report through blocking message
// boxes (a failed solve, a missing prerequisite). Nobody need be at the screen
// during an AI run, and the reason belongs in the tool result. A notice with a
// single button is closed and its text kept; a box that asks something stays
// for the user, and so does one from another window.
class AiNoticeBoxCapture final : public QObject {
public:
    explicit AiNoticeBoxCapture(QWidget* owner) : owner_(owner) {
        QCoreApplication::instance()->installEventFilter(this);
    }
    ~AiNoticeBoxCapture() override { QCoreApplication::instance()->removeEventFilter(this); }

    const QStringList& notices() const { return notices_; }

protected:
    bool eventFilter(QObject* watched, QEvent* event) override {
        if (event->type() == QEvent::Show) {
            auto* box = qobject_cast<QMessageBox*>(watched);
            if (box != nullptr && box->parentWidget() == owner_ && box->buttons().size() == 1) {
                notices_ << QStringList{box->text().trimmed(), box->informativeText().trimmed()}
                                .filter(QRegularExpression(QStringLiteral("\\S")))
                                .join(QLatin1Char(' '));
                QMetaObject::invokeMethod(box->buttons().constFirst(), "click", Qt::QueuedConnection);
            }
        }
        return QObject::eventFilter(watched, event);
    }

private:
    QWidget* owner_ = nullptr;
    QStringList notices_;
};

void attachAiDialogNotices(gt::ai::ToolResult* result, const QStringList& notices) {
    if (notices.isEmpty()) {
        return;
    }
    result->data.insert(QStringLiteral("dialogNotices"), QJsonArray::fromStringList(notices));
    if (!result->ok) {
        result->message = QStringLiteral("%1 程序提示：%2").arg(result->message.trimmed(), notices.join(QStringLiteral("；")));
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

void appendUnique(QStringList* values, const QStringList& extraValues) {
    for (const QString& value : extraValues) {
        appendUnique(values, value);
    }
}

QString formatAiUtilization(double value) {
    if (!std::isfinite(value)) {
        return QStringLiteral("-");
    }
    return QString::number(value, 'f', 3);
}

QString normalizedAiVisibleLine(QString text) {
    text = text.trimmed();
    static const QRegularExpression bulletPattern(QStringLiteral(R"(^(\s*[-*•]|\s*\d+[.)、])\s*)"));
    text.remove(bulletPattern);
    text.replace(QRegularExpression(QStringLiteral(R"(\s+)")), QStringLiteral(""));
    return text.trimmed();
}

QStringList normalizedAiVisibleLines(const QString& text) {
    QString normalized = text;
    normalized.replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
    normalized.replace(QLatin1Char('\r'), QLatin1Char('\n'));
    QStringList lines;
    for (const QString& rawLine : normalized.split(QLatin1Char('\n'))) {
        const QString line = normalizedAiVisibleLine(rawLine);
        if (!line.isEmpty()) {
            lines.push_back(line);
        }
    }
    return lines;
}

QString filterAlreadyVisibleAiThinking(const QString& processText, const QString& alreadyVisibleText) {
    const QStringList alreadyVisibleLines = normalizedAiVisibleLines(alreadyVisibleText);
    if (alreadyVisibleLines.isEmpty()) {
        return processText.trimmed();
    }
    const QString alreadyVisibleJoined = alreadyVisibleLines.join(QLatin1Char('\n'));
    QString normalizedProcess = processText;
    normalizedProcess.replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
    normalizedProcess.replace(QLatin1Char('\r'), QLatin1Char('\n'));

    QStringList keptLines;
    for (const QString& rawLine : normalizedProcess.split(QLatin1Char('\n'))) {
        const QString visibleLine = rawLine.trimmed();
        if (visibleLine.isEmpty()) {
            continue;
        }
        const QString comparableLine = normalizedAiVisibleLine(visibleLine);
        if (comparableLine.isEmpty()) {
            continue;
        }
        if (alreadyVisibleLines.contains(comparableLine)
            || alreadyVisibleJoined.contains(comparableLine)) {
            continue;
        }
        keptLines.push_back(visibleLine);
    }
    return keptLines.join(QLatin1Char('\n')).trimmed();
}

QString formatSectionCountsForAiSummary(const QJsonObject& sectionCounts) {
    struct SectionCountItem {
        QString name;
        int count = 0;
    };
    std::vector<SectionCountItem> items;
    items.reserve(static_cast<std::size_t>(sectionCounts.size()));
    for (auto it = sectionCounts.constBegin(); it != sectionCounts.constEnd(); ++it) {
        const int count = it.value().toInt(0);
        if (count > 0) {
            items.push_back({it.key(), count});
        }
    }
    std::sort(items.begin(), items.end(), [](const SectionCountItem& lhs, const SectionCountItem& rhs) {
        if (lhs.count != rhs.count) {
            return lhs.count > rhs.count;
        }
        return lhs.name < rhs.name;
    });
    QStringList parts;
    constexpr int kMaxItems = 6;
    for (int idx = 0; idx < static_cast<int>(items.size()) && idx < kMaxItems; ++idx) {
        parts << QStringLiteral("%1 %2 个").arg(items[static_cast<std::size_t>(idx)].name)
                                      .arg(items[static_cast<std::size_t>(idx)].count);
    }
    if (static_cast<int>(items.size()) > kMaxItems) {
        parts << QStringLiteral("其余 %1 类").arg(static_cast<int>(items.size()) - kMaxItems);
    }
    return parts.isEmpty() ? QStringLiteral("无截面统计") : parts.join(QStringLiteral("，"));
}

// The final sections are written whether or not the members pass, so a
// finished run is not yet a satisfied design.
bool sectionDesignCheckFailed(const gt::ai::ToolResult& result) {
    const QJsonObject design = result.data.value(QStringLiteral("designCheck")).toObject();
    return !design.isEmpty() && !design.value(QStringLiteral("designSatisfied")).toBool(true);
}

QString sectionDesignCheckText(const gt::ai::ToolResult& result) {
    const QJsonObject design = result.data.value(QStringLiteral("designCheck")).toObject();
    if (design.isEmpty()) {
        return QString();
    }
    const int memberCount = design.value(QStringLiteral("memberCount")).toInt(0);
    const QString utilization = formatAiUtilization(design.value(QStringLiteral("maxUtilization")).toDouble());
    QString text;
    if (sectionDesignCheckFailed(result)) {
        text = QStringLiteral("\n构件验算未通过：%1 个构件中 %2 个不满足，最大利用率 %3")
                   .arg(memberCount)
                   .arg(design.value(QStringLiteral("failedMemberCount")).toInt(0))
                   .arg(utilization);
        const int capacityExceeded = design.value(QStringLiteral("capacityExceededCount")).toInt(0);
        if (capacityExceeded > 0) {
            text += QStringLiteral("；%1 个超出截面库最强截面").arg(capacityExceeded);
        }
        const int slackCables = design.value(QStringLiteral("slackCableCount")).toInt(0);
        if (slackCables > 0) {
            text += QStringLiteral("；%1 根索松弛").arg(slackCables);
        }
        text += QStringLiteral("。");
    } else {
        text = QStringLiteral("\n构件验算通过：%1 个构件全部满足，最大利用率 %2。").arg(memberCount).arg(utilization);
    }
    if (!design.value(QStringLiteral("finalVerificationAnalyzed")).toBool(true)) {
        text += QStringLiteral("验算基于最后一轮内力，未用最终截面重新分析。");
    }
    return text;
}

// Whether the text of a turn that closes the plan already is the answer. A
// lead-in such as "下面给出总结：" announces a report that ending the run here
// would never deliver; an explicit finish vouches for a short answer.
bool readsAsFinalReport(const QString& text, bool explicitFinish) {
    QString compact = text;
    compact.remove(QRegularExpression(QStringLiteral("\\s+")));
    if (compact.isEmpty() || compact.endsWith(QStringLiteral("：")) || compact.endsWith(QLatin1Char(':'))) {
        return false;
    }
    constexpr qsizetype kMinImplicitReportChars = 20;
    return explicitFinish || compact.size() >= kMinImplicitReportChars;
}

QString sectionOptimizationAiSummaryText(const gt::ai::ToolResult& result) {
    if (!result.ok) {
        return QString();
    }
    const QJsonObject summary = result.data.value(QStringLiteral("optimizationSummary")).toObject();
    if (summary.isEmpty()) {
        return QString();
    }
    const bool designFailed = sectionDesignCheckFailed(result);
    const bool applied = result.data.value(QStringLiteral("applied")).toBool(false);
    const int updatedBeams = result.data.value(QStringLiteral("updatedBeamElements")).toInt(0);
    const int updatedLines = result.data.value(QStringLiteral("updatedLineElements")).toInt(0);
    if (summary.value(QStringLiteral("method")).toString()
        == QStringLiteral("sensitivity_area_control_case")) {
        const bool converged = summary.value(QStringLiteral("converged")).toBool(false);
        QString text =
            QStringLiteral("%16：迭代 %1 轮，停止原因 `%2`，%3；累计调整 %4 次，其中增大 %5 次、减小 %6 次，涉及梁 %7 个、线单元 %8 个。最终目标区间为 [%9, %10]，最大利用率 %11，平均利用率 %12；超过上限 %13 个、位于区间内 %14 个、低于下限 %15 个。")
                .arg(summary.value(QStringLiteral("iterationCount")).toInt(0))
                .arg(summary.value(QStringLiteral("stopReason")).toString())
                .arg(converged ? QStringLiteral("已收敛") : QStringLiteral("未达到离散截面收敛"))
                .arg(summary.value(QStringLiteral("changedTargets")).toInt(0))
                .arg(summary.value(QStringLiteral("increasedSections")).toInt(0))
                .arg(summary.value(QStringLiteral("decreasedSections")).toInt(0))
                .arg(summary.value(QStringLiteral("everChangedBeams")).toInt(0))
                .arg(summary.value(QStringLiteral("everChangedLineElements")).toInt(0))
                .arg(formatAiUtilization(summary.value(QStringLiteral("decreaseTargetUtilization")).toDouble()))
                .arg(formatAiUtilization(summary.value(QStringLiteral("increaseTargetUtilization")).toDouble()))
                .arg(formatAiUtilization(summary.value(QStringLiteral("maxUtilization")).toDouble()))
                .arg(formatAiUtilization(summary.value(QStringLiteral("meanUtilization")).toDouble()))
                .arg(summary.value(QStringLiteral("aboveHighCount")).toInt(0))
                .arg(summary.value(QStringLiteral("withinBandCount")).toInt(0))
                .arg(summary.value(QStringLiteral("belowLowCount")).toInt(0))
                .arg(designFailed ? QStringLiteral("基于灵敏度的面积截面优化已结束，构件验算未通过")
                                  : QStringLiteral("基于灵敏度的面积截面优化已完成"));
        text += QStringLiteral("\n主要截面数量：%1。")
                    .arg(formatSectionCountsForAiSummary(summary.value(QStringLiteral("sectionCounts")).toObject()));
        text += sectionDesignCheckText(result);
        text += applied
                    ? QStringLiteral("\n最终截面已写入建模模型，实际更新梁 %1 个、线单元 %2 个。")
                          .arg(updatedBeams)
                          .arg(updatedLines)
                    : QStringLiteral("\n本次只计算选配结果，未写入建模模型。");
        text += QStringLiteral("\n当前版本梁利用率包含控制工况下的轴力和弯矩组合应力；灵敏度只包含轴力对截面面积的变化，弯矩重分布通过下一轮静力分析更新。");
        return text;
    }
    QString text =
        QStringLiteral("%13：迭代 %1 轮，目标 %2 个，累计更换 %3 次，累计涉及 %4 个目标，其中梁 %5 个、线单元 %6 个；累计增大 %7 次、减小 %8 次。最后一轮更换 %9 个、未变 %10 个。最大应力比 %11，平均应力比 %12。")
            .arg(summary.value(QStringLiteral("iterationCount")).toInt(0))
            .arg(summary.value(QStringLiteral("totalTargets")).toInt(0))
            .arg(summary.value(QStringLiteral("changedTargets")).toInt(0))
            .arg(summary.value(QStringLiteral("everChangedTargets")).toInt(0))
            .arg(summary.value(QStringLiteral("everChangedBeams")).toInt(0))
            .arg(summary.value(QStringLiteral("everChangedLineElements")).toInt(0))
            .arg(summary.value(QStringLiteral("increasedSections")).toInt(0))
            .arg(summary.value(QStringLiteral("decreasedSections")).toInt(0))
            .arg(summary.value(QStringLiteral("finalIterationChangedTargets")).toInt(0))
            .arg(summary.value(QStringLiteral("finalIterationUnchangedTargets")).toInt(0))
            .arg(formatAiUtilization(summary.value(QStringLiteral("maxUtilization")).toDouble()))
            .arg(formatAiUtilization(summary.value(QStringLiteral("meanUtilization")).toDouble()))
            .arg(designFailed ? QStringLiteral("截面选配已结束，构件验算未通过") : QStringLiteral("截面选配已完成"));
    text += QStringLiteral("\n主要截面数量：%1。")
                .arg(formatSectionCountsForAiSummary(summary.value(QStringLiteral("sectionCounts")).toObject()));
    text += sectionDesignCheckText(result);
    text += applied
                ? QStringLiteral("\n最终截面已写入建模模型，实际更新梁 %1 个、线单元 %2 个。")
                      .arg(updatedBeams)
                      .arg(updatedLines)
                : QStringLiteral("\n本次只计算选配结果，未写入建模模型。");
    return text;
}

} // namespace

bool MainWindow::isReadOnlyAiTool(const QString& toolName) const {
    const QString normalized = toolName.trimmed().toLower();
    if (normalized.startsWith(QStringLiteral("query."))
        || normalized.startsWith(QStringLiteral("selection."))
        || normalized.startsWith(QStringLiteral("view."))
        || normalized.startsWith(QStringLiteral("guide."))
        || normalized.startsWith(QStringLiteral("diagnose."))
        || normalized.startsWith(QStringLiteral("post."))
        || normalized == QStringLiteral("ground.get")
        || normalized == QStringLiteral("geometry.read_turned_part")
        || normalized == QStringLiteral("analysis.read_contact_settings")
        || normalized == QStringLiteral("analysis.read_drives")
        || normalized == QStringLiteral("analysis.get_driven_task")
        || normalized.startsWith(QStringLiteral("cache."))
        || normalized.startsWith(QStringLiteral("agent."))) {
        return true;
    }
    // group.query / load.query_groups / analysis.query_tasks / section.query_* 等
    const int dotIndex = normalized.indexOf(QLatin1Char('.'));
    return dotIndex > 0 && normalized.mid(dotIndex + 1).startsWith(QStringLiteral("query"));
}

bool MainWindow::aiToolNeedsGuideContract(const QString& toolName) const {
    if (isReadOnlyAiTool(toolName)) {
        return false;
    }
    // Templates and the geometry kit carry meshing and sizing rules that live
    // in their guide contracts; their schemas only cover parameter types.
    if (toolName.startsWith(QStringLiteral("template.")) || toolName == QStringLiteral("geometry.build")) {
        return true;
    }
    // Any other declared schema is validated before the tool runs and states
    // the whole parameter contract.
    return !aiToolRegistry_.hasParameterSchema(toolName);
}

bool MainWindow::aiNativeToolsActive() const {
    return aiNativeToolCallsEnabled_ && !aiNativeToolsUnsupported_ && !aiImportTask_.participates();
}

QString MainWindow::aiToolNameForWire(const QString& wireName) const {
    const QString trimmed = wireName.trimmed();
    for (const gt::ai::ToolSpec& spec : aiToolRegistry_.specs()) {
        if (gt::ai::wireToolName(spec.name) == trimmed || spec.name == trimmed) {
            return spec.name;
        }
    }
    return trimmed; // unknown: the registry reports it as an unknown tool
}

void MainWindow::resetAiProviderAdaptations() {
    aiNativeToolsUnsupported_ = false;
    aiUseMaxCompletionTokens_ = false;
    aiOmitTemperature_ = false;
    aiImageInputUnsupported_ = false;
    aiMaxOutputTokens_ = 100000;
    aiHistoryBudgetReduced_ = false;
}

void MainWindow::requestAiStop() {
    if (!aiStatus_.busy) {
        return;
    }
    aiStopRequested_ = true;
    setAiActivity(QStringLiteral("正在停止"), QStringLiteral("当前请求或工具结束后停止，不再发起新一轮。"),
                  true, QColor(230, 179, 82));
    if (auto* reply = qobject_cast<QNetworkReply*>(aiActiveReply_.data()); reply != nullptr && !reply->isFinished()) {
        reply->abort();
    }
}

bool MainWindow::consumeAiStopRequest() {
    if (!aiStopRequested_) {
        return false;
    }
    aiStopRequested_ = false;
    aiConsecutiveToolFailureRetries_ = 0;
    const QString resumeHint = aiAgentTask_.hasUnfinishedSteps()
        ? QStringLiteral("任务计划已保留，输入“继续”可接着执行。") : QString();
    appendAiChatMessage(QStringLiteral("系统"), QStringLiteral("已按要求停止 AI 自动执行。") + resumeHint);
    setAiActivity(QStringLiteral("已停止"), resumeHint.isEmpty() ? QStringLiteral("可继续输入指令。") : resumeHint,
                  false, QColor(230, 179, 82));
    return true;
}

bool MainWindow::continueAiImportIfNeeded(int agentLoopDepth, const QStringList& guidePackHints,
                                          const QString& toolResults) {
    using Decision = gt::ai::ImportTask::Decision;
    const auto decision = aiImportTask_.next(agentLoopDepth);
    if (decision == Decision::Unrelated) return false;
    if (decision == Decision::Complete) {
        const QString result = aiImportTask_.completionMessage();
        appendAiChatMessage(QStringLiteral("AI"), result);
        appendAiConversationMemory(QStringLiteral("assistant"), result);
        setAiActivity(QStringLiteral("智能导入完成"), aiImportTask_.summary(), false, QColor(89, 194, 138));
        return true;
    }
    if (decision == Decision::AwaitingUser) {
        setAiActivity(QStringLiteral("导入已暂停，等待确认"),
                      aiImportTask_.summary() + QStringLiteral("。已保留进度，请在需要时继续导入。"),
                      false, QColor(230, 179, 82));
        return true;
    }
    if (decision == Decision::Stalled || decision == Decision::Limit) {
        const auto reason = decision == Decision::Limit
            ? QStringLiteral("达到自动调用轮次上限，导入尚未完成。")
            : QStringLiteral("已尝试两次自动恢复，AI 仍未推进当前提取步骤。导入尚未完成，已保留进度并暂停自动调用；这不代表文件过大或资料一定缺失。");
        setAiActivity(QStringLiteral("导入未完成，已暂停"), reason + aiImportTask_.summary(),
                      false, QColor(230, 179, 82));
        appendAiChatMessage(QStringLiteral("AI"), reason + aiImportTask_.summary()
                            + QStringLiteral("。可查看最近的工具错误或确认信息，输入“继续智能导入”重试。"));
        return true;
    }
    QStringList packs = guidePackHints;
    if (!packs.contains(QStringLiteral("import_workflow"))) packs << QStringLiteral("import_workflow");
    QString recentResults = toolResults;
    if (decision == Decision::Recover) {
        setAiActivity(QStringLiteral("正在恢复导入"), QStringLiteral("正在按当前阶段补充资料；材料或截面缺项可用默认占位继续，单位不明确时会弹窗确认。"));
        const QJsonObject recoveryRequest = aiImportTask_.recoveryRequest();
        const auto recovered = aiToolRegistry_.execute({QStringLiteral("project.import_workflow"), recoveryRequest});
        const auto compact = cacheAiToolResultIfNeeded(QStringLiteral("project.import_workflow"), recovered, recoveryRequest);
        appendAiToolMemory(QStringLiteral("project.import_workflow"), compact);
        if (!recovered.ok && recovered.data.value(QStringLiteral("stopReason")).toString() == QStringLiteral("awaiting_user")) {
            setAiActivity(QStringLiteral("导入已暂停，等待确认"), aiImportTask_.summary(), false, QColor(230, 179, 82));
            return true;
        }
        recentResults += QStringLiteral("\n程序按当前阶段执行的恢复操作：\n") + gt::ai::toolResultToText(compact);
        appendAiChatMessage(QStringLiteral("进度"), recovered.ok
            ? QStringLiteral("恢复步骤已完成，请按最新阶段和工具结果继续。")
            : QStringLiteral("恢复操作未成功：") + recovered.message);
    }
    // buildAiRequestPayload injects the fresh local contract on every request,
    // including explicit user resumes. Do not duplicate it in conversation history.
    const auto prompt = QStringLiteral("继续智能导入，完成当前提取步骤。")
        + (recentResults.isEmpty() ? QString() : QStringLiteral("\n最近工具返回：\n") + recentResults);
    sendAiRequest(prompt, false, agentLoopDepth + 1, 0, packs);
    if (aiStatus_.busy) setAiActivity(QStringLiteral("继续智能导入"), aiImportTask_.summary());
    return true;
}

bool MainWindow::handleAiToolEnvelope(const QString& responseText,
                                      int agentLoopDepth,
                                      const QStringList& guidePackHints) {
    QString replyText;
    QString processText;
    std::vector<gt::ai::ToolCall> toolCalls;
    bool finalFlag = true;
    QString parseError;
    constexpr int kMaxAgentLoopDepth = 200;
    // Native function calling hands over a structured turn; the text protocol
    // has to parse the JSON envelope out of the reply.
    const bool native = aiPendingNativeTurn_.valid;
    gt::ai::NativeTurn nativeTurn;
    std::vector<QString> nativeCallIds;
    std::vector<QString> nativeArgumentErrors;
    if (native) {
        nativeTurn = std::move(aiPendingNativeTurn_);
        aiPendingNativeTurn_ = {};
        replyText = nativeTurn.content;
        for (const gt::ai::NativeToolCall& call : nativeTurn.calls) {
            QJsonParseError argumentError;
            const QByteArray arguments = call.arguments.trimmed().isEmpty() ? QByteArray("{}") : call.arguments.toUtf8();
            const QJsonDocument document = QJsonDocument::fromJson(arguments, &argumentError);
            toolCalls.push_back({aiToolNameForWire(call.wireName), document.object()});
            nativeCallIds.push_back(call.id);
            nativeArgumentErrors.push_back(argumentError.error == QJsonParseError::NoError && document.isObject()
                                               ? QString()
                                               : QStringLiteral("函数参数不是合法的 JSON 对象（%1），本调用未执行。")
                                                     .arg(argumentError.errorString()));
        }
        finalFlag = toolCalls.empty();
        aiNativeTranscript_.appendAssistant(nativeTurn);
        // The model wrote the old JSON envelope as prose instead of calling a
        // function; nothing in it is executed. Ask for real function calls.
        constexpr int kMaxEnvelopeRepairs = 2;
        if (toolCalls.empty() && gt::ai::looksLikeBrokenToolEnvelope(replyText)
            && aiAgentTask_.envelopeRepairs < kMaxEnvelopeRepairs && agentLoopDepth < kMaxAgentLoopDepth) {
            ++aiAgentTask_.envelopeRepairs;
            appendAiChatMessage(QStringLiteral("思考"),
                                QStringLiteral("AI 在正文里写了 JSON 工具指令，程序不会执行正文内容；正在请求它改用函数调用（%1/%2）。")
                                    .arg(aiAgentTask_.envelopeRepairs).arg(kMaxEnvelopeRepairs));
            sendAiRequest(gt::ui::agentInstructions(QStringLiteral("上一轮你在回复正文里输出了 JSON 工具指令，程序不会执行正文中的 JSON。"
                                         "请改用函数调用（tools）发起需要的操作，正文只写一句中文说明。")),
                          false, agentLoopDepth + 1, 0, guidePackHints);
            return true;
        }
    } else if (!gt::ai::parseToolEnvelope(responseText, &replyText, &processText, &toolCalls, &finalFlag, &parseError)) {
        return false;
    }
    aiAgentTask_.envelopeRepairs = 0;
    // Every native call must receive a tool result, including calls that are
    // skipped; both APIs reject an assistant call without its result.
    std::vector<QString> nativeResults(toolCalls.size());
    std::vector<bool> nativeExecuted(toolCalls.size(), false);
    const auto flushNativeResults = [&](const QString& skippedNote) {
        if (!native) return;
        for (std::size_t i = 0; i < nativeCallIds.size(); ++i) {
            aiNativeTranscript_.appendToolResult(nativeCallIds[i], nativeExecuted[i] ? nativeResults[i] : skippedNote);
        }
    };
    // Empty tool lists can occur with final=false, final=true, or an omitted
    // final flag. None of those is evidence that an active import is complete.
    if (toolCalls.empty() && continueAiImportIfNeeded(agentLoopDepth, guidePackHints)) return true;
    const bool importEnvelope = aiImportTask_.participates();
    if (importEnvelope) {
        // Keep the executable response shape in history. Replaying only the
        // rendered prose/thinking taught subsequent turns to omit toolCalls.
        QJsonArray calls;
        for (const auto& call:toolCalls) calls.append(QJsonObject{{"tool",call.tool},{"parameters",call.parameters}});
        appendAiConversationMemory(QStringLiteral("assistant"),QString::fromUtf8(QJsonDocument(
            QJsonObject{{"reply",replyText},{"thinking",QJsonArray{}},{"toolCalls",calls},{"final",finalFlag}}).toJson(QJsonDocument::Compact)));
    }
    const QString streamedThinkingText = aiDisplayedThinkingText_.trimmed();
    if (!replyText.trimmed().isEmpty()) {
        if (!importEnvelope) appendAiConversationMemory(QStringLiteral("assistant"), replyText.trimmed());
        const QString visibleReplyText = filterAlreadyVisibleAiThinking(replyText.trimmed(), streamedThinkingText);
        if (!visibleReplyText.isEmpty()) {
            appendAiChatMessage(QStringLiteral("AI"), visibleReplyText);
        }
    }
    if (!processText.trimmed().isEmpty()) {
        const QString trimmedProcessText = processText.trimmed();
        if (!importEnvelope) appendAiConversationMemory(QStringLiteral("thinking"), trimmedProcessText);
        QString visibleProcessText = filterAlreadyVisibleAiThinking(
            trimmedProcessText,
            QStringList{streamedThinkingText, replyText.trimmed()}.join(QLatin1Char('\n')));
        if (!streamedThinkingText.isEmpty() && visibleProcessText.startsWith(streamedThinkingText)) {
            visibleProcessText = visibleProcessText.mid(streamedThinkingText.size()).trimmed();
        }
        if (!visibleProcessText.isEmpty()) {
            appendAiChatMessage(QStringLiteral("思考"), visibleProcessText);
        }
    }
    if (toolCalls.empty()) {
        if (consumeAiStopRequest()) {
            return true;
        }
        const bool planOpen = !aiImportTask_.participates() && aiAgentTask_.hasUnfinishedSteps();
        // Blocked steps wait for the user: a reply that explains them is the
        // end of the run, not a stall, so only workable steps are nudged.
        const bool planActionable = planOpen && aiAgentTask_.hasActionableSteps();
        // Text protocol: final=false with no tool call means the model meant to
        // go on but produced only prose. Native calls have no final flag: prose
        // that is not a question to the user while steps remain is the same case.
        const bool asksUser = gt::ai::looksLikeQuestionToUser(replyText);
        const bool proseMidTask = native ? !asksUser : !finalFlag;
        constexpr int kMaxContinueNudges = 2;
        if (planActionable && proseMidTask && aiAgentTask_.continueNudges < kMaxContinueNudges
            && agentLoopDepth < kMaxAgentLoopDepth) {
            ++aiAgentTask_.continueNudges;
            sendAiRequest(native
                              ? QStringLiteral(
                                    "你本轮没有发起函数调用，但计划仍有未完成步骤：%1。\n"
                                    "如果要继续，请直接发起下一步的函数调用（可同时用 agent__plan 更新步骤状态）；"
                                    "如果任务其实已经完成，只调用 agent__plan(action=\"finish\") 收尾即可，上面的回复已经显示给用户，不要重复；"
                                    "如果需要用户确认，请调用 agent__ask_user 提出具体问题。")
                                    .arg(aiAgentTask_.unfinishedStepTitles().join(QStringLiteral("；")))
                              : QStringLiteral(
                                    "你本轮没有调用任何工具，但 final=false，且计划仍有未完成步骤：%1。\n"
                                    "如果要继续，请直接调用下一步需要的工具（可同时用 agent.plan 更新步骤状态）；"
                                    "如果必须等待用户确认，请在 toolCalls 中只放一个 agent.ask_user 调用写明具体问题。")
                                    .arg(aiAgentTask_.unfinishedStepTitles().join(QStringLiteral("；"))),
                          false, agentLoopDepth + 1, 0, guidePackHints);
            return true;
        }
        // The run stops here. A question before or during a plan (not a
        // closing remark after the plan is done), or an unfinished plan, means
        // the user's next message continues this task instead of replacing it.
        const bool awaitingAnswer = !aiImportTask_.participates() && aiAgentTask_.active()
                                    && ((asksUser && (!aiAgentTask_.hasPlan() || planOpen)) || planOpen);
        if (awaitingAnswer) {
            aiAgentTask_.setAwaitingUser(replyText.trimmed());
        }
        if (awaitingAnswer && asksUser) {
            setAiActivity(QStringLiteral("等待你的回答"),
                          QStringLiteral("回答 AI 的问题即可继续当前任务，计划和笔记已保留。"),
                          false, QColor(230, 179, 82));
        } else if (planOpen) {
            setAiActivity(QStringLiteral("等待进一步指令"),
                          QStringLiteral("计划中还有 %1 步未完成。回答 AI 的问题或输入“继续”即可接着执行。")
                              .arg(aiAgentTask_.unfinishedStepTitles(100).size()),
                          false, QColor(230, 179, 82));
        } else {
            setAiActivity(QStringLiteral("回复完成"), QStringLiteral("本轮回复已处理，可继续输入指令。"), false, QColor(89, 194, 138));
        }
        return !replyText.trimmed().isEmpty() || !processText.trimmed().isEmpty();
    }
    QStringList loadedGuidePacks = aiLoadedGuidePacks_;
    appendUnique(&loadedGuidePacks, guidePackHints);
    QStringList missingGuidePacks;
    // 只读工具（查询/选择/视图/指南/缓存/后处理读取/任务计划）不修改模型，没有契约也可以直接执行：
    // 参数错误会走失败重试兜底，且执行后所需 pack 已并入下一轮。声明了参数 schema 的写工具
    // 在执行前按 schema 校验，契约已完整，也直接执行。只有没有 schema 的写工具以及
    // 模板/几何构造器（网格与尺寸规则只在指南里）缺契约时，才值得丢弃本轮 toolCalls
    // 重新生成，否则就要白付一整次 LLM 往返。
    for (const gt::ai::ToolCall& call : toolCalls) {
        if (!aiToolNeedsGuideContract(call.tool)) {
            continue;
        }
        const QStringList requiredPacks = aiGuidePacksForTool(call.tool);
        for (const QString& pack : requiredPacks) {
            if (!loadedGuidePacks.contains(pack)) {
                appendUnique(&missingGuidePacks, pack);
            }
        }
    }
    if (!missingGuidePacks.isEmpty() && agentLoopDepth < kMaxAgentLoopDepth) {
        appendUnique(&loadedGuidePacks, missingGuidePacks);
        appendAiChatMessage(QStringLiteral("思考"),
                            QStringLiteral("已补充工具契约：%1。AI 将重新生成工具调用，不执行上一轮调用。")
                                .arg(missingGuidePacks.join(QStringLiteral(", "))));
        flushNativeResults(QStringLiteral("未执行：程序已补充工具契约（%1），请按补充后的契约重新发起调用。")
                               .arg(missingGuidePacks.join(QStringLiteral(", "))));
        sendAiRequest(gt::ui::agentInstructions(QStringLiteral(
                          "你刚才选择的工具需要额外的 CGCS 工具契约。程序已经补充这些 guidePacks：%1。\n"
                          "请基于补充后的工具 JSON 契约，重新生成工具调用。不要复用上一轮 JSON；不要解释这次补充过程；如果任务仍然缺少关键参数，请用中文请求确认。"))
                          .arg(missingGuidePacks.join(QStringLiteral(", "))),
                      false,
                      agentLoopDepth + 1,
                      0,
                      loadedGuidePacks);
        return true;
    }
    QStringList resultLines;
    // Per-result caching does not bound a batch of many small read results.
    // Yield between calls so every returned page stays intact and deferred
    // reads/writes cannot falsely advance coverage or extraction progress.
    constexpr qsizetype kImportBatchResultBytes = 16 * 1024;
    qsizetype resultBytes = 0;
    bool hasFailedToolResult = false;
    bool askedUser = false;
    QString failedToolName;
    QString failedToolMessage;
    gt::ai::ToolResult failedToolResult;
    // 从本轮已加载的指南包出发做并集：循环内 guidePacks 只增不换，
    // 指南消息内容跨轮保持稳定，服务端 prompt cache 的前缀才不会被打散。
    QStringList resultGuidePacks = loadedGuidePacks;
    bool sectionOptimizationAutoSummarized = false;
    bool sectionDesignFailed = false;
    // What the batch consisted of, to recognise a closing turn below.
    std::size_t executedCalls = 0;
    bool closingCallsOnly = true;
    bool planClosedInBatch = false;
    bool explicitFinish = false;
    const auto formatToolElapsed = [](qint64 elapsedMs) {
        const qint64 totalSeconds = std::max<qint64>(0, (elapsedMs + 500) / 1000);
        const qint64 minutes = totalSeconds / 60;
        const qint64 seconds = totalSeconds % 60;
        if (minutes > 0) {
            return QStringLiteral("%1m%2s").arg(minutes).arg(seconds);
        }
        if (totalSeconds > 0) {
            return QStringLiteral("%1s").arg(totalSeconds);
        }
        return QStringLiteral("<1s");
    };
    for (std::size_t callIndex = 0; callIndex < toolCalls.size(); ++callIndex) {
        if (aiImportTask_.participates() && callIndex > 0 && resultBytes >= kImportBatchResultBytes) {
            const QString note = QStringLiteral(
                "本轮已执行 %1 个调用，剩余 %2 个调用未执行，未计入读取或提取进度。"
                "请根据已返回的结果重新选择下一步，不要重复已成功的写入。"
                "大表优先使用 outline/locate 定位、preview_table 预检、map_table 本地提取；"
                "仅需补充原文时按已返回的 nextCall 小范围续读，不要一次生成大量 read 调用。")
                .arg(callIndex).arg(toolCalls.size() - callIndex);
            resultLines.push_back(note);
            appendAiChatMessage(QStringLiteral("进度"), note);
            finalFlag = false;
            break;
        }
        const gt::ai::ToolCall& call = toolCalls[callIndex];
        if (aiStopRequested_) {
            resultLines.push_back(QStringLiteral("用户已停止：本批剩余 %1 个调用未执行。").arg(toolCalls.size() - callIndex));
            break;
        }
        // One undo snapshot before the first model-changing call of a task lets
        // the user roll back a half-finished AI run in a single undo.
        if (!aiAgentTask_.checkpointTaken && !isReadOnlyAiTool(call.tool)) {
            aiAgentTask_.checkpointTaken = true;
            pushModellingUndoSnapshot();
            appendAiChatMessage(QStringLiteral("系统"),
                                QStringLiteral("已保存本次 AI 任务开始前的模型快照；如需整体回退，在结构页使用撤销。"));
        }
        appendUnique(&resultGuidePacks, aiGuidePacksForTool(call.tool));
        appendAiChatMessage(QStringLiteral("工具调用"),
                            QStringLiteral("%1\n参数: %2")
                                .arg(call.tool,
                                     QString::fromUtf8(QJsonDocument(call.parameters).toJson(QJsonDocument::Compact))));
        // The agent's own bookkeeping shows as the plan or the question
        // itself, not as a command the user would recognise.
        const bool bookkeeping = call.tool.startsWith(QStringLiteral("agent."));
        const std::vector<gt::ai::AgentTask::Step> stepsBefore = aiAgentTask_.steps();
        if (!bookkeeping) {
            appendAiToolStatusMessage(call.tool,
                                      QStringLiteral("正在运行命令（%1）").arg(call.tool),
                                      QColor(59, 130, 246), true);
        }
        setAiActivity(QStringLiteral("执行工具 %1/%2").arg(callIndex + 1).arg(toolCalls.size()),
                      QStringLiteral("当前命令：%1").arg(call.tool));
        QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
        QElapsedTimer toolTimer;
        toolTimer.start();
        const QString argumentError = native ? nativeArgumentErrors[callIndex] : QString();
        // 施工 APP 与主窗口同时存在；只有 APP 正在计算时才限制为只读工具，避免与施工计算抢同一套求解。
        const auto readOnlyWhileConstructionRuns = [](const QString& tool) {
            static const QStringList kPrefixes = {
                QStringLiteral("query."), QStringLiteral("guide."), QStringLiteral("cache."), QStringLiteral("view."),
                QStringLiteral("agent."), QStringLiteral("diagnose."), QStringLiteral("selection."),
                QStringLiteral("post.read"), QStringLiteral("post.query"), QStringLiteral("post.summarize"),
                QStringLiteral("post.annotate")};
            if (tool == QStringLiteral("ground.get") || tool == QStringLiteral("analysis.read_contact_settings")
                || tool == QStringLiteral("group.query") || tool == QStringLiteral("construction.query_plan")
                || tool == QStringLiteral("construction.open")) {
                return true;
            }
            return std::any_of(kPrefixes.begin(), kPrefixes.end(),
                               [&tool](const QString& prefix) { return tool.startsWith(prefix); });
        };
        std::optional<AiNoticeBoxCapture> noticeCapture;
        if (!aiImportTask_.participates()) {
            noticeCapture.emplace(this);
        }
        gt::ai::ToolResult rawResult = !argumentError.isEmpty()
            ? gt::ai::toolError(argumentError, QStringLiteral("invalid_arguments_json"), true)
            : constructionSimulationRunning() && !readOnlyWhileConstructionRuns(call.tool)
            ? gt::ai::toolError(QStringLiteral("施工过程正在计算，期间只能查询；请等待施工计算结束（或在施工窗口停止）后再执行。"),
                                QStringLiteral("blocked_by_construction_run"), false)
            : aiToolRegistry_.execute(call);
        if (noticeCapture.has_value()) {
            attachAiDialogNotices(&rawResult, noticeCapture->notices());
            noticeCapture.reset();
        }
        const qint64 elapsedMs = toolTimer.elapsed();
        ++executedCalls;
        if (call.tool == QStringLiteral("agent.plan")) {
            const QString action = call.parameters.value(QStringLiteral("action")).toString().trimmed().toLower();
            explicitFinish = explicitFinish || (rawResult.ok && action == QStringLiteral("finish"));
            planClosedInBatch = planClosedInBatch
                || (rawResult.ok && (action == QStringLiteral("finish") || action == QStringLiteral("update")));
        } else if (!call.tool.startsWith(QStringLiteral("view.")) || call.tool == QStringLiteral("view.describe")
                   || call.tool == QStringLiteral("view.export")
                   || ((call.tool == QStringLiteral("view.display_settings") || call.tool == QStringLiteral("view.render_settings")
                        || call.tool == QStringLiteral("view.animation")) && call.parameters.isEmpty())) {
            // Anything but arranging the view returns something to act on;
            // so does reading the view or the display settings.
            closingCallsOnly = false;
        }
        if (rawResult.ok) {
            recordAiViewToolCall(call);
            if (!aiLastTurnTools_.contains(call.tool)) {
                aiLastTurnTools_.push_back(call.tool);
            }
        }
        if (rawResult.data.value(QStringLiteral("nonConverged")).toBool()
            || rawResult.data.value(QStringLiteral("stopReason")).toString()
                   == QStringLiteral("calculation_failed_or_not_converged")) {
            aiLastTurnHadNonConverged_ = true;
        }
        if (call.tool == QStringLiteral("project.import_model") || call.tool == QStringLiteral("project.open"))
            aiImportTask_.observeLoad(rawResult.ok, rawResult.data.value(QStringLiteral("path")).toString());
        if (call.tool == QStringLiteral("cache.read")) aiImportTask_.observeCacheRead(rawResult.ok, rawResult.data);
        if (rawResult.ok && call.tool == QStringLiteral("guide.load_packs")) {
            for (const QJsonValue& pack : rawResult.data.value(QStringLiteral("packs")).toArray()) {
                appendUnique(&resultGuidePacks, pack.toString());
            }
        }
        if (!rawResult.ok && !hasFailedToolResult) {
            hasFailedToolResult = true;
            failedToolName = call.tool;
            failedToolMessage = rawResult.message;
            failedToolResult = rawResult;
        }
        const gt::ai::ToolResult result = cacheAiToolResultIfNeeded(call.tool, rawResult, call.parameters);
        recordAiTraceEvent(QStringLiteral("tool_call"), QJsonObject{
            {QStringLiteral("tool"), call.tool},
            {QStringLiteral("parameters"), call.parameters},
            {QStringLiteral("ok"), rawResult.ok},
            {QStringLiteral("errorCode"), rawResult.data.value(QStringLiteral("errorCode")).toString()},
            {QStringLiteral("message"), rawResult.message},
            {QStringLiteral("elapsedMs"), elapsedMs},
            {QStringLiteral("cached"), result.data.value(QStringLiteral("cached")).toBool()}
        });
        appendAiToolMemory(call.tool, result, call.parameters);
        const QString resultText = gt::ai::toolResultToText(result);
        if (native) {
            nativeResults[callIndex] = resultText;
            nativeExecuted[callIndex] = true;
        }
        if (call.tool == QStringLiteral("agent.plan") && result.ok) {
            refreshAiPlanPanel();
            // A new or extended plan is shown whole; a status update only as
            // the steps it changed, so a long run does not repeat the plan
            // once per step. Notes and reads change nothing the user follows.
            const QString action = call.parameters.value(QStringLiteral("action")).toString().trimmed().toLower();
            if (action == QStringLiteral("set") || action == QStringLiteral("add")) {
                appendAiChatMessage(QStringLiteral("计划"), aiAgentTask_.planText());
            } else {
                appendAiChatMessage(QStringLiteral("计划进度"), aiAgentTask_.changedStepsText(stepsBefore));
            }
        } else if (call.tool == QStringLiteral("agent.ask_user") && result.ok) {
            const QString question = result.data.value(QStringLiteral("shownText")).toString();
            appendAiChatMessage(QStringLiteral("AI"), question);
            appendAiConversationMemory(QStringLiteral("assistant"), question);
            showAiChoices();
        } else {
            appendAiChatMessage(QStringLiteral("工具结果"),
                                QStringLiteral("%1\n%2").arg(call.tool, resultText));
        }
        // A failed bookkeeping call is still reported: the model is about to
        // spend a round correcting it.
        if (!bookkeeping || !result.ok) {
            appendAiToolStatusMessage(call.tool,
                                      result.ok
                                          ? QStringLiteral("命令执行完成（%1）（%2）")
                                                .arg(call.tool, formatToolElapsed(elapsedMs))
                                          : QStringLiteral("命令执行失败（%1）（%2）：%3")
                                                .arg(call.tool,
                                                     formatToolElapsed(elapsedMs))
                                                .arg(result.message.trimmed().isEmpty()
                                                         ? QStringLiteral("未返回详细原因")
                                                         : result.message.trimmed()),
                                      result.ok ? QColor(22, 163, 74) : QColor(220, 38, 38));
        }
        if (rawResult.ok
            && call.tool == QStringLiteral("section.optimize_full_stress")) {
            const QString summaryText = sectionOptimizationAiSummaryText(rawResult);
            if (!summaryText.trimmed().isEmpty()) {
                appendAiConversationMemory(QStringLiteral("assistant"), summaryText);
                appendAiChatMessage(QStringLiteral("AI"), summaryText);
                // The program summary replaces the model's closing turn only
                // when nothing of the task plan remains to be done and there
                // are no failed members for the model to explain.
                sectionDesignFailed = sectionDesignCheckFailed(rawResult);
                sectionOptimizationAutoSummarized =
                    toolCalls.size() == 1 && !aiAgentTask_.hasUnfinishedSteps() && !sectionDesignFailed;
                if (sectionDesignFailed) {
                    finalFlag = false;
                }
            }
        }
        const QString resultLine = QStringLiteral("%1 -> %2").arg(call.tool, resultText);
        resultBytes += resultLine.toUtf8().size() + 1;
        resultLines.push_back(resultLine);
        // Creating the project completes this import. Do not execute a model's
        // precomputed save/open calls after the verified local creation.
        if (rawResult.ok && call.tool == QStringLiteral("project.import_workflow")
            && call.parameters.value(QStringLiteral("action")).toString() == QStringLiteral("create_project")) break;
        // A modal answer did not exist when the AI generated this batch. Do not
        // execute any precomputed dependent writes after a human confirmation;
        // start a fresh model turn with the actual answer first.
        if (rawResult.ok && call.tool == QStringLiteral("project.import_workflow")
            && call.parameters.value(QStringLiteral("action")).toString() == QStringLiteral("ask")) {
            finalFlag = false;
            if (callIndex + 1 < toolCalls.size()) {
                resultLines.push_back(QStringLiteral("用户确认已返回。本批剩余调用未执行，请依据真实回答重新生成后续步骤。"));
            }
            break;
        }
        // A question to the user ends the batch: later calls were generated
        // without the answer.
        if (rawResult.ok && call.tool == QStringLiteral("agent.ask_user")) {
            askedUser = true;
            if (callIndex + 1 < toolCalls.size()) {
                resultLines.push_back(QStringLiteral("已向用户提问，本批剩余 %1 个调用未执行；得到回答后再决定。")
                                          .arg(toolCalls.size() - callIndex - 1));
            }
            break;
        }
        // 批内后续调用可能依赖失败调用的结果，失败后剩余调用不再执行，
        // 在结果里列出来让模型修正后重新发起。
        if (!rawResult.ok) {
            QStringList skippedTools;
            for (std::size_t skipIndex = callIndex + 1; skipIndex < toolCalls.size(); ++skipIndex) {
                skippedTools << toolCalls[skipIndex].tool;
            }
            if (!skippedTools.isEmpty()) {
                const QString skippedNote =
                    QStringLiteral("本批剩余 %1 个调用未执行（前序调用失败）：%2。修正失败调用后请把它们一并重新发起。")
                        .arg(skippedTools.size())
                        .arg(skippedTools.join(QStringLiteral(", ")));
                resultLines.push_back(skippedNote);
                appendAiChatMessage(QStringLiteral("思考"), skippedNote);
            }
            break;
        }
    }
    // With native calls the results already sit in the tool messages, so
    // follow-up instructions refer to them instead of repeating them.
    const QString toolResultText = native ? QStringLiteral("（各调用的完整结果见对应的工具结果消息）")
                                          : resultLines.join(QLatin1Char('\n'));
    flushNativeResults(aiStopRequested_ ? QStringLiteral("未执行：用户已停止。")
                       : askedUser ? QStringLiteral("未执行：已向用户提问，得到回答后再决定。")
                       : hasFailedToolResult ? QStringLiteral("未执行：同批前序调用失败；修正失败调用后请重新发起。")
                                             : QStringLiteral("未执行。"));
    aiAgentTask_.addGuidePacks(resultGuidePacks);
    if (consumeAiStopRequest()) {
        return true;
    }
    if (askedUser) {
        aiConsecutiveToolFailureRetries_ = 0;
        setAiActivity(QStringLiteral("等待你的回答"),
                      QStringLiteral("回答 AI 的问题即可继续当前任务，计划和笔记已保留。"),
                      false, QColor(230, 179, 82));
        return true;
    }
    // Native turns carry no final flag, so a turn with calls normally gets
    // another request. A turn that only closed the plan (and perhaps arranged
    // the view) next to its written report is already the final answer; asking
    // again would cost a round and make the model repeat itself. After a
    // nudge the report is the reply that was nudged, so no text is needed.
    if (native && closingCallsOnly && planClosedInBatch && executedCalls == toolCalls.size() && !hasFailedToolResult
        && !aiImportTask_.participates() && !aiAgentTask_.hasActionableSteps()
        && (aiAgentTask_.continueNudges > 0 || readsAsFinalReport(replyText, explicitFinish))) {
        finalFlag = true;
        if (aiAgentTask_.hasUnfinishedSteps()) {
            // Blocked steps remain: the user's next message continues the task.
            aiAgentTask_.setAwaitingUser(replyText.trimmed());
        }
    }
    if (!hasFailedToolResult) {
        aiAgentTask_.continueNudges = 0;
    }
    // A successful batch is only a step of the import. Continue from local
    // workflow state even if the model incorrectly marked this batch final.
    if (!hasFailedToolResult) {
        // Import continuation returns early, so reset consecutive failures here
        // as well as in the ordinary chat path below.
        aiConsecutiveToolFailureRetries_ = 0;
        if (continueAiImportIfNeeded(agentLoopDepth, resultGuidePacks, toolResultText)) return true;
    }
    constexpr int kMaxToolFailureRetries = 3;
    if (hasFailedToolResult) {
        const QJsonObject failureData = failedToolResult.data;
        const QString stopReason = failureData.value(QStringLiteral("stopReason")).toString();
        const bool nonConverged = failureData.value(QStringLiteral("nonConverged")).toBool(false)
                                  || stopReason == QStringLiteral("calculation_failed_or_not_converged");
        // Tools state whether changing the call can fix a failure (user
        // cancelled, missing or unreadable file, blocking window: retryable
        // false). The decision never depends on the wording of the message.
        const bool hardStop = !failureData.value(QStringLiteral("retryable")).toBool(true)
                              || stopReason == QStringLiteral("user_cancelled");
        const bool nonRetryable = nonConverged || hardStop;
        const bool waiting = stopReason == QStringLiteral("awaiting_user");
        // After the parameter-fix budget (or a non-converged computation), a
        // long task should route around the failed step, not end outright.
        constexpr int kMaxFailureReplans = 2;
        // A short request has no plan, yet a non-converged run still deserves a
        // look at why before the model reports back.
        const bool planned = aiAgentTask_.hasPlan();
        const bool canReplan = !waiting && !hardStop && !aiImportTask_.participates()
                               && (planned || nonConverged)
                               && aiAgentTask_.failureReplans < kMaxFailureReplans
                               && agentLoopDepth < kMaxAgentLoopDepth;
        if (!nonRetryable
            && aiConsecutiveToolFailureRetries_ < kMaxToolFailureRetries
            && agentLoopDepth < kMaxAgentLoopDepth) {
            ++aiConsecutiveToolFailureRetries_;
            appendAiChatMessage(QStringLiteral("思考"),
                                QStringLiteral("工具 %1 执行失败，进入第 %2/%3 轮修正重试。")
                                    .arg(failedToolName)
                                    .arg(aiConsecutiveToolFailureRetries_)
                                    .arg(kMaxToolFailureRetries));
            appendAiChatMessage(QStringLiteral("思考"), QStringLiteral("AI 助手正在根据失败返回修正参数..."));
            QStringList retryGuidePacks = resultGuidePacks;
            appendUnique(&retryGuidePacks, aiGuidePacksForTool(failedToolName));
            sendAiRequest(gt::ui::agentInstructions(QStringLiteral(
                              "CGCS 工具执行失败。\n"
                              "失败工具: %1\n"
                              "失败原因: %2\n"
                              "工具结果:\n%3\n\n"
                              "请根据返回的 message/data/schema 修正下一次尝试，不要重复同一个无效调用。"
                              "如果工具结果中列出了本批未执行的调用，修正失败调用后把它们一并重新发起。"
                              "如果缺少 id，先查询 selection 或 model_items。"
                              "如果必需参数无法推断，请停止并用中文说明。"
                              "除工具名、JSON key、枚举值、文件路径、模型名和单位外，reply、thinking、final 必须全部使用简体中文。"))
                              .arg(failedToolName,
                                   failedToolMessage.trimmed().isEmpty()
                                       ? QStringLiteral("未返回详细原因")
                                       : failedToolMessage.trimmed(),
                                   toolResultText),
                          false,
                          agentLoopDepth + 1,
                          0,
                          retryGuidePacks);
        } else if (canReplan) {
            aiConsecutiveToolFailureRetries_ = 0;
            ++aiAgentTask_.failureReplans;
            appendAiChatMessage(QStringLiteral("思考"),
                                (planned ? QStringLiteral("工具 %1 %2，请 AI 调整计划后继续其余步骤（%3/%4）。")
                                         : QStringLiteral("工具 %1 %2，请 AI 查明原因（%3/%4）。"))
                                    .arg(failedToolName,
                                         nonConverged ? QStringLiteral("计算未收敛") : QStringLiteral("多次修正仍失败"))
                                    .arg(aiAgentTask_.failureReplans)
                                    .arg(kMaxFailureReplans));
            const QString diagnose = failedToolName == QStringLiteral("analysis.run_task")
                ? QStringLiteral("先用 diagnose.solve_failure（结果里的 taskId）和 diagnose.model_health 查原因，再")
                : QString();
            QString alternatives = failureData.value("typeKey") == "dynamic"
                ? QStringLiteral("先检查 resultSummary、warnings 和实际终止时刻，区分未收敛与无效激励。不要声称全程完成，不要自动切换为直接释放或修改模型。")
                : nonConverged
                ? diagnose + QStringLiteral("检查支座/初始几何/荷载是否合理，或按指南的不收敛处理表换求解器、分级加载后最多再算一次")
                : QStringLiteral("改用其他工具、其他参数组合，或先查询确认 id/分组/任务号");
            QStringList replanPacks = resultGuidePacks;
            appendUnique(&replanPacks, aiGuidePacksForTool(failedToolName));
            if (nonConverged && failedToolName == "design.run_workflow"
                && failureData.value("workflow") == "parameter" && failureData.value("failedStep") == "equilibrium") {
                const auto counts = gt::ai::tools::formFindingCounts(guiModel_);
                if (counts.type0Membranes > 0) {
                    appendUnique(&replanPacks, QStringLiteral("membranes"));
                    alternatives = QStringLiteral("先核实是否同时含 type0 索和 type0 膜，按 membranes 指南检查分阶段找形、支座、边界、同伦算法和残差。未收敛不得写入模型，不要直接切换算法或分级加载");
                } else if (counts.type1Membranes > 0) {
                    alternatives = QStringLiteral("核实 type1 膜的算法、自动容差和残差。最终复算未收敛时不能报告已达到平衡，不要放宽容差或写入模型");
                }
            }
            const QString failureHead =
                QStringLiteral("工具 %1 %2：%3\n工具结果:\n%4\n\n")
                    .arg(failedToolName,
                         nonConverged ? QStringLiteral("计算未收敛") : QStringLiteral("多次修正后仍失败"),
                         failedToolMessage.trimmed().isEmpty() ? QStringLiteral("未返回详细原因")
                                                               : failedToolMessage.trimmed(),
                         toolResultText);
            sendAiRequest(failureHead + (planned
                              ? gt::ui::agentInstructions(QStringLiteral(
                                    "不要原样重试。请：1）用 agent.plan 把受影响的步骤标记为 blocked，并在 note 写明原因；"
                                    "2）如有合理的替代做法（%1），把它作为新步骤加入计划并执行；"
                                    "3）继续执行不依赖该步骤的其余步骤；"
                                    "4）若剩余步骤都依赖它，停止并用中文向用户说明原因、已完成内容和建议，设置 final=true。"))
                                    .arg(alternatives)
                              : gt::ui::agentInstructions(QStringLiteral(
                                    "不要原样重试。请%1。改模型（支座、几何、荷载）前先征得用户同意；"
                                    "查不出原因或再算仍不收敛时，停止并用中文向用户说明原因、已完成内容和建议。"))
                                    .arg(alternatives)),
                          false, agentLoopDepth + 1, 0, replanPacks);
        } else {
            appendAiChatMessage(QStringLiteral("AI"),
                                QStringLiteral("工具 %1 执行失败，已停止自动重试：%2")
                                    .arg(failedToolName,
                                         failedToolMessage.trimmed().isEmpty()
                                             ? QStringLiteral("未返回详细原因")
                                             : failedToolMessage.trimmed()));
            aiConsecutiveToolFailureRetries_ = 0;
            const QString resumeHint = aiAgentTask_.hasUnfinishedSteps()
                ? QStringLiteral(" 任务计划已保留，处理后输入“继续”可接着执行。") : QString();
            setAiActivity(waiting ? QStringLiteral("已暂停，等待确认") : QStringLiteral("工具执行失败"),
                          failedToolName + QStringLiteral("：") + failedToolMessage + resumeHint,
                          false, waiting ? QColor(230, 179, 82) : QColor(235, 112, 112));
        }
    } else if (!finalFlag && !sectionOptimizationAutoSummarized && agentLoopDepth < kMaxAgentLoopDepth) {
        aiConsecutiveToolFailureRetries_ = 0;
        const QString steerText = consumeQueuedAiSteerText(&resultGuidePacks);
        const QString steerNote = steerText.isEmpty()
            ? QString()
            : QStringLiteral("【用户中途补充指令】请优先结合以下新要求调整后续步骤：\n%1\n\n").arg(steerText);
        const QString designNote = sectionDesignFailed
            ? QStringLiteral("截面选配的构件验算未通过：designCheck.checks 里不满足的构件排在最前（结果已缓存时用 cache.read 读 path=designCheck.checks）。"
                             "请向用户说明不满足的构件、控制项和原因，并给出处理建议，不要把结果说成满足要求。\n")
            : QString();
        // Native: the results are already in the tool messages and the language
        // rule closes every request, so the prompt only says how to go on.
        sendAiRequest(native
                          ? QStringLiteral("%1工具结果已返回。%2按任务状态继续：还有未完成的工作就直接发起下一步的函数调用，"
                                           "步骤状态用 agent__plan 随业务调用一起更新，不要从零重新规划；只有关键参数无法推断时才向用户确认。"
                                           "任务已经做完时，把完成报告写在正文里，并在同一轮调用 agent__plan(action=\"finish\") 收尾。")
                                .arg(steerNote, designNote)
                          : gt::ui::agentInstructions(QStringLiteral("%1CGCS 工具结果:\n%2\n%3请按任务状态中的计划继续下一步（完成的步骤用 agent.plan 标记）。不要从零重新规划，除非工具结果使原计划无法继续或存在风险。用户任务未完成时，调用下一个必要工具；只有关键参数无法推断时才请求确认。任务完成时，先核对结果，再给出最终答复。除工具名、JSON key、枚举值、文件路径、模型名和单位外，reply、thinking、final 必须全部使用简体中文。")).arg(steerNote, toolResultText, designNote),
                      false,
                      agentLoopDepth + 1,
                      0,
                      resultGuidePacks);
    } else {
        aiConsecutiveToolFailureRetries_ = 0;
        const bool limited = !finalFlag && !sectionOptimizationAutoSummarized && agentLoopDepth >= kMaxAgentLoopDepth;
        const bool planOpen = !aiImportTask_.participates() && aiAgentTask_.hasUnfinishedSteps();
        QString detail = limited
            ? QStringLiteral("已连续自动执行 %1 轮并暂停，任务计划已保留；核对已有结果后输入“继续”接着执行。").arg(kMaxAgentLoopDepth)
            : QStringLiteral("本轮工具已返回成功结果，可查看对话中的说明。");
        if (!limited && planOpen) {
            detail += QStringLiteral(" 计划中还有 %1 步未标记完成，如需接着执行请输入“继续”。")
                          .arg(aiAgentTask_.unfinishedStepTitles(100).size());
        }
        setAiActivity(limited ? QStringLiteral("已达到自动执行轮次上限") : QStringLiteral("本轮执行完成"),
                      detail, false, limited || planOpen ? QColor(230, 179, 82) : QColor(89, 194, 138));
    }
    return true;
}
