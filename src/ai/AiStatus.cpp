#include "AiStatus.h"

#include <QDialog>
#include <QDialogButtonBox>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QLabel>
#include <QLocale>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollBar>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>
#include <cmath>

namespace gt::ai {
namespace {
qint64 count(const QJsonValue& value) {
    if (!value.isDouble()) return -1;
    const double number = value.toDouble();
    // JSON's exact integer range. Reject malformed values instead of inventing usage.
    if (!std::isfinite(number) || number < 0 || number > 9007199254740991.0 || std::floor(number) != number) return -1;
    return static_cast<qint64>(number);
}
qint64 field(const QJsonObject& object, const QString& primary, const QString& alternate) {
    const qint64 value = count(object.value(primary));
    return value >= 0 ? value : count(object.value(alternate));
}
QString number(qint64 value) { return value < 0 ? QStringLiteral("未返回") : QLocale(QLocale::Chinese).toString(value); }
QString duration(qint64 ms) {
    const qint64 seconds = qMax<qint64>(0, ms) / 1000;
    return seconds >= 60 ? QStringLiteral("%1 分 %2 秒").arg(seconds / 60).arg(seconds % 60)
                         : QStringLiteral("%1 秒").arg(seconds);
}
QString present(const QString& value) { return value.isEmpty() ? QStringLiteral("未提供") : value; }
}

TokenUsage tokenUsage(const QJsonObject& object) {
    const QJsonObject source = object.value(QStringLiteral("usage")).toObject();
    TokenUsage result;
    result.inputTokens = field(source, QStringLiteral("input_tokens"), QStringLiteral("prompt_tokens"));
    result.outputTokens = field(source, QStringLiteral("output_tokens"), QStringLiteral("completion_tokens"));
    result.totalTokens = count(source.value(QStringLiteral("total_tokens")));
    if (result.totalTokens < 0 && result.inputTokens >= 0 && result.outputTokens >= 0)
        result.totalTokens = result.inputTokens + result.outputTokens;
    result.cachedInputTokens = count(source.value(QStringLiteral("input_tokens_details")).toObject().value(QStringLiteral("cached_tokens")));
    if (result.cachedInputTokens < 0)
        result.cachedInputTokens = count(source.value(QStringLiteral("prompt_tokens_details")).toObject().value(QStringLiteral("cached_tokens")));
    result.hasUsage = result.inputTokens >= 0 || result.outputTokens >= 0 || result.totalTokens >= 0;
    return result;
}

TokenUsage streamTokenUsage(const QByteArray& stream) {
    TokenUsage latest;
    for (QByteArray line : stream.split('\n')) {
        line = line.trimmed();
        if (!line.startsWith("data:")) continue;
        const auto object = QJsonDocument::fromJson(line.mid(5).trimmed()).object();
        auto candidate = tokenUsage(object);
        if (!candidate.hasUsage) candidate = tokenUsage(object.value(QStringLiteral("response")).toObject());
        if (candidate.hasUsage) latest = candidate;
    }
    return latest;
}

void StatusState::configure(const QString& url, const QString& model) {
    QUrl safe(url);
    safe.setUserInfo(QString());
    safe.setQuery(QString());
    safe.setFragment(QString());
    const QString newEndpoint = safe.toString();
    if (newEndpoint != endpoint || model != configuredModel) {
        lastSuccess = {};
        lastSuccessModel.clear();
    }
    endpoint = newEndpoint;
    configuredModel = model;
}

void StatusState::setPhase(const QString& text, const QString& explanation, const QColor& accent, bool active) {
    if (title != text || busy != active) {
        phaseClock.start();
        phaseElapsed = 0;
    }
    title = text;
    detail = explanation;
    color = accent;
    busy = active;
}

void StatusState::beginRequest(const QString& kind, const QString& model) {
    ++attempts;
    requestKind = kind;
    requestModel = model;
    returnedModel.clear();
    requestActive = true;
    requestClock.start();
    requestElapsed = 0;
    receivedBytes = 0;
    lastReceiveElapsed = -1;
    httpStatus = 0;
    latest = {};
}

void StatusState::receive(qint64 bytes) {
    if (!requestActive || bytes <= 0) return;
    receivedBytes += bytes;
    lastReceiveElapsed = requestClock.elapsed();
}

void StatusState::recordUsage(const TokenUsage& usage) {
    latest = usage; // An unreported latest request must never reuse the previous request's values.
    if (usage.totalTokens >= 0) {
        ++reported;
        knownTotal += usage.totalTokens;
    } else {
        ++unreported;
    }
}

void StatusState::finishRequest(bool success, int http, const TokenUsage& usage, const QString& actualModel) {
    if (!requestActive) return; // readyRead completion and finished may both fire.
    requestActive = false;
    requestElapsed = requestClock.elapsed();
    httpStatus = http;
    returnedModel = actualModel;
    recordUsage(usage);
    if (success) {
        lastSuccess = QDateTime::currentDateTime();
        lastSuccessModel = requestModel;
    }
}

QString StatusState::usageSummary() const {
    if (reported == 0) return QStringLiteral("Token 用量：%1").arg(attempts == 0 ? QStringLiteral("暂无请求") : QStringLiteral("尚无完整统计"));
    return QStringLiteral("已知累计 Token：%1%2").arg(number(knownTotal), unreported > 0 ? QStringLiteral("（统计不完整）") : QString());
}

QString StatusState::details() const {
    const qint64 elapsed = requestActive ? requestClock.elapsed() : requestElapsed;
    QStringList lines{
        QStringLiteral("当前状态：%1").arg(title), detail, QString(),
        QStringLiteral("接口：%1").arg(present(endpoint)),
        QStringLiteral("当前配置模型：%1").arg(present(configuredModel)),
        QStringLiteral("最近成功响应：%1").arg(lastSuccess.isValid() ? lastSuccess.toString(QStringLiteral("yyyy-MM-dd HH:mm:ss")) + QStringLiteral("  ·  ") + lastSuccessModel : QStringLiteral("当前配置尚无成功记录")),
        QStringLiteral("成功记录仅表示当时收到有效回复，不是持续在线检测。"), QString(),
        QStringLiteral("最近一次请求：%1").arg(attempts == 0 ? QStringLiteral("无") : requestKind),
        QStringLiteral("请求模型：%1").arg(present(requestModel)),
        QStringLiteral("服务端返回模型：%1").arg(present(returnedModel)),
        QStringLiteral("请求耗时：%1%2").arg(duration(elapsed), requestActive ? QStringLiteral("（进行中）") : QString()),
        QStringLiteral("HTTP 状态：%1").arg(httpStatus > 0 ? QString::number(httpStatus) : QStringLiteral("尚未收到"))
    };
    if (requestActive && lastReceiveElapsed >= 0)
        lines << QStringLiteral("距上次收到数据：%1").arg(duration(elapsed - lastReceiveElapsed));
    lines << QString() << QStringLiteral("本次启动已发送 %1 次生成请求；%2 次有完整总量，%3 次总量未返回。")
                 .arg(attempts).arg(reported).arg(unreported)
          << usageSummary()
          << QStringLiteral("最近请求 Token：%1").arg(requestActive ? QStringLiteral("等待请求结束") : number(latest.totalTokens))
          << QStringLiteral("输入：%1　输出：%2　缓存输入：%3").arg(number(latest.inputTokens), number(latest.outputTokens), number(latest.cachedInputTokens))
          << QStringLiteral("缓存输入属于输入 Token，不额外加进总量。")
          << QStringLiteral("统计包含连接测试、意图识别、工具后续请求和重试；清空对话不会清零本次启动统计。")
          << QStringLiteral("仅累计服务端已返回的用量；未返回不代表用量为 0。此处不是账户余额、费用或额度。") ;
    return lines.join(QLatin1Char('\n'));
}

StatusWidget::StatusWidget(StatusState* state, QWidget* parent) : QWidget(parent), state_(state) {
    setObjectName(QStringLiteral("aiStatusPanel"));
    setMinimumHeight(104);
    setStyleSheet(QStringLiteral("#aiStatusPanel { background: #202b37; border: 1px solid #36475a; border-radius: 7px; }"));
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(12, 9, 12, 9);
    root->setSpacing(6);
    auto* top = new QHBoxLayout;
    title_ = new QLabel(this);
    title_->setObjectName(QStringLiteral("aiActivityTitle"));
    title_->setTextFormat(Qt::PlainText);
    elapsed_ = new QLabel(this);
    top->addWidget(title_, 1);
    top->addWidget(elapsed_);
    root->addLayout(top);
    detail_ = new QLabel(this);
    detail_->setTextFormat(Qt::PlainText);
    detail_->setWordWrap(true);
    detail_->setStyleSheet(QStringLiteral("color: #bdcad9;"));
    root->addWidget(detail_);
    auto* bottom = new QHBoxLayout;
    usage_ = new QLabel(this);
    usage_->setWordWrap(true);
    usage_->setStyleSheet(QStringLiteral("color: #94a8bf;"));
    bottom->addWidget(usage_, 1);
    auto* button = new QPushButton(QStringLiteral("状态详情"), this);
    button->setObjectName(QStringLiteral("aiStatusDetailsButton"));
    button->setMinimumSize(82, 28);
    button->setToolTip(QStringLiteral("查看当前步骤、请求耗时、连接记录和 Token 统计依据"));
    connect(button, &QPushButton::clicked, this, &StatusWidget::showDetails);
    bottom->addWidget(button);
    root->addLayout(bottom);
    auto* timer = new QTimer(this);
    timer->setInterval(1000);
    connect(timer, &QTimer::timeout, this, &StatusWidget::refresh);
    timer->start();
    refresh();
}

void StatusWidget::refresh() {
    title_->setText(QStringLiteral("●  ") + state_->title);
    title_->setStyleSheet(QStringLiteral("font-weight: 600; color: %1;").arg(state_->color.name()));
    elapsed_->setText(state_->busy && state_->phaseClock.isValid() ? duration(state_->phaseClock.elapsed()) : QString());
    elapsed_->setStyleSheet(QStringLiteral("color: #94a8bf;"));
    detail_->setText(state_->detail);
    usage_->setText(state_->usageSummary());
    if (details_ && details_->toPlainText() != state_->details()) {
        const auto oldCursor = details_->textCursor();
        const int scroll = details_->verticalScrollBar()->value();
        details_->setPlainText(state_->details());
        auto cursor = details_->textCursor();
        const int last = details_->document()->characterCount() - 1;
        cursor.setPosition(qMin(oldCursor.anchor(), last));
        cursor.setPosition(qMin(oldCursor.position(), last), QTextCursor::KeepAnchor);
        details_->setTextCursor(cursor);
        details_->verticalScrollBar()->setValue(scroll);
    }
}

void StatusWidget::showDetails() {
    if (!dialog_) {
        dialog_ = new QDialog(this);
        dialog_->setAttribute(Qt::WA_DeleteOnClose);
        dialog_->setWindowTitle(QStringLiteral("AI 状态详情"));
        dialog_->resize(640, 560);
        dialog_->setMinimumSize(460, 380);
        auto* root = new QVBoxLayout(dialog_);
        details_ = new QPlainTextEdit(dialog_);
        details_->setReadOnly(true);
        root->addWidget(details_);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, dialog_);
        buttons->button(QDialogButtonBox::Close)->setText(QStringLiteral("关闭"));
        connect(buttons, &QDialogButtonBox::rejected, dialog_, &QDialog::close);
        root->addWidget(buttons);
    }
    refresh();
    dialog_->show();
    dialog_->raise();
    dialog_->activateWindow();
}
} // namespace gt::ai
