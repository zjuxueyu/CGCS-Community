#pragma once
// Minimal UI host: compile the production network implementation unchanged and
// drive it with fake QNetworkReply objects. No API keys or network calls in tests.
#include "ai/AiAgentTask.h"
#include "ai/AiNativeTools.h"
#include "ai/AiStatus.h"
#include <QMainWindow>
#include <QComboBox>
#include <QPointer>
#include <QPushButton>
#include <QNetworkReply>
class QNetworkAccessManager;
class MainWindow : public QMainWindow {
public:
    using AiTokenUsage = gt::ai::TokenUsage;
    gt::ai::StatusState aiStatus_;
    gt::ai::AgentTask aiAgentTask_;
    QPointer<QObject> aiActiveReply_;
    bool aiStopRequested_ = false;
    int stopReports = 0;
    qsizetype aiHistoryBudgetChars_ = 300000;
    bool aiHistoryBudgetReduced_ = false;
    void prepareAiRequestContext(const QStringList&) {}
    int aiMaxOutputTokens_ = 100000;
    gt::ai::NativeTurn aiPendingNativeTurn_;
    gt::ai::NativeTranscript aiNativeTranscript_;
    bool nativeToolsEnabledForTest = false;
    bool aiShowReasoning_ = false;
    bool aiNativeToolsUnsupported_ = false;
    bool aiUseMaxCompletionTokens_ = false;
    bool aiOmitTemperature_ = false;
    bool aiImageInputUnsupported_ = false;
    bool aiNativeToolsActive() const { return nativeToolsEnabledForTest && !aiNativeToolsUnsupported_; }
    bool consumeAiStopRequest() {
        if (!aiStopRequested_) return false;
        aiStopRequested_ = false; ++stopReports;
        setAiActivity(QStringLiteral("已停止"), {}, false);
        return true;
    }
    QComboBox* aiModelCombo_ = new QComboBox(this);
    QPushButton* aiConnectBtn_ = new QPushButton(this);
    QPushButton* aiSendBtn_ = new QPushButton(this);
    QNetworkAccessManager* aiNetworkManager_ = nullptr;
    QString aiDisplayedThinkingText_;
    QStringList messages, responses;
    QString aiEndpointUrl() const { return QStringLiteral("https://example.invalid/v1/responses"); }
    QString aiModelsEndpointUrl() const { return {}; } // Prevent an automatic GET after test success.
    QString aiApiKey() const { return {}; }
    QString aiModelName() const { return aiModelCombo_->currentText(); }
    QJsonObject buildAiRequestPayload(const QString&, const QStringList&, bool = false) const { return {}; }
    void saveAiConnectionSettings() const {}
    void updateAiTokenUsageLabel() {}
    void appendAiThinkingDelta(const QString&) {}
    QString reasoningShown;
    void appendAiReasoningStream(const QString& delta, bool) { reasoningShown += delta; }
    QString replyShown;
    int replyDiscards = 0;
    void showAiReplyStream(const QString& text) { replyShown = text; }
    void discardAiReplyStream() { replyShown.clear(); ++replyDiscards; }
    void appendAiChatMessage(const QString&, const QString& message) { messages << message; }
    void appendAiConversationMemory(const QString&, const QString& response) { responses << response; }
    bool handleAiToolEnvelope(const QString&, int, const QStringList&) { return false; }
    bool continueAiImportIfNeeded(int, const QStringList&) { return false; }
    void setAiActivity(const QString& title, const QString& detail, bool busy = true, const QColor& color = QColor(101,167,244)) {
        aiStatus_.setPhase(title, detail, color, busy);
        aiConnectBtn_->setEnabled(!busy); aiSendBtn_->setEnabled(!busy); aiModelCombo_->setEnabled(!busy);
    }
    void updateAiConnectionStatus(const QString& title, const QColor& color) { setAiActivity(title, {}, title == QStringLiteral("已连接"), color); }
    AiTokenUsage extractAiTokenUsage(const QJsonObject& o) const { return gt::ai::tokenUsage(o); }
    AiTokenUsage extractAiTokenUsageFromStream(const QByteArray& b) const { return gt::ai::streamTokenUsage(b); }
    void finishAiRequestStatus(QNetworkReply*, bool, const gt::ai::TokenUsage&);
    void processAiStreamChunk(QNetworkReply*, const QByteArray&);
    void handleAiStreamReadyRead(QNetworkReply*);
    bool finalizeAiStreamIfComplete(QNetworkReply*, bool, int);
    void scheduleAiResponseTextHandling(const QString&, bool, int, const QStringList&);
    void handleAiResponseText(const QString&, bool, int, const QStringList&);
    void sendAiRequest(const QString&, bool, int = 0, int = 0, const QStringList& = {});
    void requestAiModelList(bool = false, int = 0);
    void handleAiReplyFinished(QNetworkReply*, bool, int, int);
    void handleAiModelListFinished(QNetworkReply*, bool = false, int = 0);
};
