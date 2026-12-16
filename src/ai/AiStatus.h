#pragma once

#include <QColor>
#include <QDateTime>
#include <QElapsedTimer>
#include <QJsonObject>
#include <QPointer>
#include <QWidget>

class QLabel;
class QDialog;
class QPlainTextEdit;

namespace gt::ai {

// -1 means the provider did not report this field; zero is a valid measurement.
struct TokenUsage {
    bool hasUsage = false;
    qint64 inputTokens = -1;
    qint64 outputTokens = -1;
    qint64 totalTokens = -1;
    qint64 cachedInputTokens = -1;
};
TokenUsage tokenUsage(const QJsonObject& object);
TokenUsage streamTokenUsage(const QByteArray& stream);

struct StatusState {
    QString title = QStringLiteral("尚未验证连接");
    QString detail = QStringLiteral("配置接口和模型后，可点击“测试连接”。");
    QColor color{143, 163, 183};
    bool busy = false;
    QElapsedTimer phaseClock;
    qint64 phaseElapsed = 0;
    QString endpoint, configuredModel, requestModel, requestKind, returnedModel;
    QDateTime lastSuccess;
    QString lastSuccessModel;
    QElapsedTimer requestClock;
    bool requestActive = false;
    qint64 requestElapsed = 0;
    qint64 receivedBytes = 0;
    qint64 lastReceiveElapsed = -1;
    int httpStatus = 0;
    int attempts = 0;
    int reported = 0;
    int unreported = 0;
    qint64 knownTotal = 0;
    TokenUsage latest;

    void configure(const QString& url, const QString& model);
    void setPhase(const QString& text, const QString& explanation, const QColor& accent, bool active);
    void beginRequest(const QString& kind, const QString& model);
    void receive(qint64 bytes);
    void finishRequest(bool success, int http, const TokenUsage& usage, const QString& actualModel = {});
    void recordUsage(const TokenUsage& usage);
    QString usageSummary() const;
    QString details() const;
};

class StatusWidget : public QWidget {
public:
    explicit StatusWidget(StatusState* state, QWidget* parent = nullptr);
    void refresh();
    void showDetails();
private:
    StatusState* state_;
    QLabel *title_, *elapsed_, *detail_, *usage_;
    QPointer<QDialog> dialog_;
    QPointer<QPlainTextEdit> details_;
};

} // namespace gt::ai
