#include "ui/UiLanguage.h"
#include "ai/AiNativeRouting.h"
#include "ai/SolidModelingAgent.h"

#include "ai/AiAgentTask.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonParseError>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QRegularExpression>
#include <QSettings>
#include <QSet>
#include <QTimer>
#include <QUrl>

#include <algorithm>

namespace gt::ai {
namespace {

constexpr int kMaxRounds = 40;        // 一条指令内自动请求模型的轮数上限
constexpr int kMaxRetries = 3;        // 同一轮请求的自动重试次数
constexpr int kMaxFailedCalls = 8;    // 一条指令内累计失败的工具调用上限
constexpr int kMaxEnvelopeRepairs = 2;
constexpr qint64 kIdleTimeoutMs = 180000;

int retryDelayMs(int retry) {
    return retry <= 1 ? 1000 : retry == 2 ? 3000 : 8000;
}

bool retryableStatus(int status) {
    return status == 408 || status == 429 || status == 500 || status == 502 || status == 503 || status == 504;
}

bool retryableNetworkError(QNetworkReply::NetworkError error) {
    switch (error) {
    case QNetworkReply::RemoteHostClosedError:
    case QNetworkReply::TimeoutError:
    case QNetworkReply::TemporaryNetworkFailureError:
    case QNetworkReply::NetworkSessionFailedError:
    case QNetworkReply::ProxyConnectionClosedError:
    case QNetworkReply::ProxyTimeoutError:
    case QNetworkReply::UnknownNetworkError:
    case QNetworkReply::UnknownProxyError:
    case QNetworkReply::UnknownServerError:
        return true;
    default:
        return false;
    }
}

QString failureDescription(int httpStatus, QNetworkReply::NetworkError error) {
    switch (httpStatus) {
    case 401: return QStringLiteral("HTTP 401：密钥无效或已过期，请在主界面 AI 面板检查 API Key。");
    case 403: return QStringLiteral("HTTP 403：服务端拒绝访问，请检查账户或模型权限。");
    case 404: return QStringLiteral("HTTP 404：接口或模型不存在，请检查接口地址及模型名。");
    case 429: return QStringLiteral("HTTP 429：服务端限流或额度受限，请稍后重试。");
    default:
        if (httpStatus >= 500) return QStringLiteral("HTTP %1：服务端暂时无法处理请求，请稍后重试。").arg(httpStatus);
        if (httpStatus > 0) return QStringLiteral("HTTP %1：请求未成功，请检查接口与模型配置。").arg(httpStatus);
        return QStringLiteral("未收到 HTTP 响应（网络错误 %1），请检查网络、服务地址或代理设置。").arg(static_cast<int>(error));
    }
}

// 服务端拒绝过大的 max_tokens 时，错误信息里常带有效范围。
int rejectedMaxTokensLimit(int httpStatus, const QString& body) {
    if (httpStatus != 400 && httpStatus != 422) return 0;
    const QString lower = body.toLower();
    if (!lower.contains(QStringLiteral("max_tokens")) && !lower.contains(QStringLiteral("max_output_tokens"))
        && !lower.contains(QStringLiteral("max_completion_tokens"))) {
        return 0;
    }
    static const QRegularExpression range(QStringLiteral(R"(\[\s*\d+\s*,\s*(\d+)\s*\])"));
    const auto match = range.match(lower);
    const int parsed = match.hasMatch() ? match.captured(1).toInt() : 0;
    return parsed > 0 ? parsed : 8192;
}

using Message = NativeTranscript::Message;

// 原生工具调用：没有对应助手调用的工具结果（文本协议时期留下的）改成用户消息，否则服务端拒绝。
std::vector<Message> sanitizedForNative(const std::vector<Message>& messages) {
    std::vector<Message> result;
    QSet<QString> openCalls;
    for (const Message& message : messages) {
        if (message.role == QStringLiteral("assistant")) {
            openCalls.clear();
            for (const NativeToolCall& call : message.calls) openCalls.insert(call.id);
        } else if (message.role == QStringLiteral("tool")) {
            if (!openCalls.contains(message.toolCallId)) {
                Message user;
                user.role = QStringLiteral("user");
                user.content = QStringLiteral("工具结果：") + message.content;
                result.push_back(std::move(user));
                continue;
            }
        } else {
            openCalls.clear();
        }
        result.push_back(message);
    }
    return result;
}

// 文本协议：助手的函数调用写进正文，工具结果作为用户消息。
std::vector<Message> asTextProtocol(const std::vector<Message>& messages) {
    std::vector<Message> result;
    for (const Message& message : messages) {
        Message copy;
        copy.content = message.content;
        if (message.role == QStringLiteral("tool")) {
            copy.role = QStringLiteral("user");
            copy.content = QStringLiteral("工具结果：") + message.content;
        } else if (message.role == QStringLiteral("assistant")) {
            copy.role = QStringLiteral("assistant");
            for (const NativeToolCall& call : message.calls) {
                copy.content += QStringLiteral("\n[调用 %1] %2").arg(call.wireName, call.arguments);
            }
        } else {
            copy.role = QStringLiteral("user");
        }
        result.push_back(std::move(copy));
    }
    return result;
}

void markActivity(QNetworkReply* reply) {
    reply->setProperty("cgcsLastActivityMs", QDateTime::currentMSecsSinceEpoch());
}

QString outputTextOfResponse(const QJsonObject& response) {
    QString text = response.value(QStringLiteral("output_text")).toString();
    if (!text.isEmpty()) return text;
    for (const QJsonValue& item : response.value(QStringLiteral("output")).toArray()) {
        for (const QJsonValue& content : item.toObject().value(QStringLiteral("content")).toArray()) {
            text += content.toObject().value(QStringLiteral("text")).toString();
        }
    }
    return text;
}

QString charCountText(qsizetype chars) {
    return chars >= 1000 ? QStringLiteral("%1k").arg(QString::number(static_cast<double>(chars) / 1000.0, 'f', 1))
                         : QString::number(chars);
}

QString toolDisplayName(const QString& tool) {
    static const QHash<QString, QString> names = {{QStringLiteral("solid.run"), QStringLiteral("执行命令")},
                                                  {QStringLiteral("solid.list_objects"), QStringLiteral("查看工作区")},
                                                  {QStringLiteral("solid.read_structure"), QStringLiteral("读取结构模型")},
                                                  {QStringLiteral("solid.select"), QStringLiteral("选择对象")},
                                                  {QStringLiteral("solid.undo"), QStringLiteral("撤销")},
                                                  {QStringLiteral("solid.redo"), QStringLiteral("重做")},
                                                  {QStringLiteral("solid.view"), QStringLiteral("切换视图")}};
    return names.value(tool, tool);
}

} // namespace

QString briefLine(const QString& text, int maxChars, bool fromEnd) {
    static const QRegularExpression markup(QStringLiteral("[#*`>|]+"));
    static const QRegularExpression spaces(QStringLiteral("\\s+"));
    QString line = text;
    line.remove(markup);
    line = line.replace(spaces, QStringLiteral(" ")).trimmed();
    if (line.size() <= maxChars) return line;
    return fromEnd ? QStringLiteral("…") + line.right(maxChars) : line.left(maxChars) + QStringLiteral("…");
}

QStringList thinkingLines(const QString& text) {
    static const QRegularExpression markup(QStringLiteral("[#*`>|]+"));
    static const QRegularExpression spaces(QStringLiteral("[ \\t\\x{3000}]+"));
    static const QString sentenceEnds = QStringLiteral("。！？；!?;");
    QStringList lines;
    QString current;
    const auto flush = [&lines, &current]() {
        const QString line = current.replace(spaces, QStringLiteral(" ")).trimmed();
        if (!line.isEmpty()) lines.push_back(line);
        current.clear();
    };
    QString cleaned = text;
    cleaned.remove(markup);
    for (const QChar ch : cleaned) {
        if (ch == QLatin1Char('\n') || ch == QLatin1Char('\r')) {
            flush();
            continue;
        }
        current += ch;
        if (sentenceEnds.contains(ch)) flush();
    }
    flush();
    return lines;
}

QString describeToolDraft(const QString& toolName, const QString& partialArguments, const QHash<QString, QString>& titles) {
    if (!toolName.isEmpty() && toolName != QStringLiteral("solid.run")) {
        return QStringLiteral("调用 %1").arg(toolName);
    }
    // 参数还没写完：只数出现过的 "command"，取最后一个命令及其所在步骤的 label。
    static const QRegularExpression commandPattern(QStringLiteral(R"("command"\s*:\s*"([^"]*))"));
    static const QRegularExpression labelPattern(QStringLiteral(R"("label"\s*:\s*"([^"]*))"));
    int steps = 0;
    qsizetype previousCommandAt = -1;
    qsizetype lastCommandAt = -1;
    QString command;
    for (auto it = commandPattern.globalMatch(partialArguments); it.hasNext();) {
        const QRegularExpressionMatch match = it.next();
        ++steps;
        previousCommandAt = lastCommandAt;
        lastCommandAt = match.capturedStart();
        command = match.captured(1);
    }
    if (steps == 0) {
        return QStringLiteral("solid.run");
    }
    QString label;
    for (auto it = labelPattern.globalMatch(partialArguments); it.hasNext();) {
        const QRegularExpressionMatch match = it.next();
        if (match.capturedStart() > previousCommandAt) {
            label = match.captured(1);
        }
    }
    QString text = QStringLiteral("第 %1 步 %2").arg(steps).arg(titles.value(command, command));
    if (!label.isEmpty()) text += QStringLiteral("（%1）").arg(label);
    return text;
}

QString splitThinkTags(const QString& content, QString* reasoning) {
    static const QString open = QStringLiteral("<think>");
    static const QString close = QStringLiteral("</think>");
    const QString trimmed = content.trimmed();
    if (!trimmed.startsWith(open)) return content;
    const qsizetype end = trimmed.indexOf(close);
    const QString thinking = trimmed.mid(open.size(), end < 0 ? -1 : end - open.size());
    if (reasoning != nullptr) *reasoning += thinking;
    return end < 0 ? QString() : trimmed.mid(end + close.size()).trimmed();
}

bool ConnectionConfig::usesChatCompletions() const {
    return endpoint.trimmed().endsWith(QStringLiteral("/chat/completions"), Qt::CaseInsensitive);
}

bool ConnectionConfig::endpointAllowed() const {
    const QUrl url(endpoint.trimmed());
    if (!url.isValid()) return false;
    const QString scheme = url.scheme().toLower();
    if (scheme == QStringLiteral("https")) return true;
    const QString host = url.host().toLower();
    return scheme == QStringLiteral("http")
           && (host == QStringLiteral("localhost") || host == QStringLiteral("127.0.0.1") || host == QStringLiteral("::1"));
}

ConnectionConfig savedConnectionConfig() {
    QSettings settings;
    settings.beginGroup(QStringLiteral("aiConnection"));
    ConnectionConfig config;
    config.endpoint = settings.value(QStringLiteral("endpoint")).toString().trimmed();
    config.apiKey = settings.value(QStringLiteral("apiKey")).toString().trimmed();
    config.model = settings.value(QStringLiteral("model")).toString().trimmed();
    config.nativeTools = settings.value(QStringLiteral("nativeToolCalls"), true).toBool();
    settings.endGroup();
    return config;
}

SolidModelingAgent::SolidModelingAgent(QObject* parent)
    : QObject(parent) {}

SolidModelingAgent::~SolidModelingAgent() {
    if (reply_ != nullptr) {
        reply_->disconnect(this);
        reply_->abort();
    }
}

void SolidModelingAgent::setConnectionProvider(std::function<ConnectionConfig()> provider) {
    connectionProvider_ = std::move(provider);
}

void SolidModelingAgent::setContextProvider(std::function<QString()> provider) {
    contextProvider_ = std::move(provider);
}

void SolidModelingAgent::setCommandReference(const QString& text) {
    commandReference_ = text;
}

void SolidModelingAgent::setCommandTitles(const QHash<QString, QString>& titles) {
    commandTitles_ = titles;
}

ConnectionConfig SolidModelingAgent::connection() const {
    ConnectionConfig config = connectionProvider_ ? connectionProvider_() : ConnectionConfig{};
    // 主界面面板还没建好（或测试中）时取已保存的设置。
    if (config.endpoint.trimmed().isEmpty() && config.apiKey.trimmed().isEmpty()) {
        config = savedConnectionConfig();
    }
    config.endpoint = config.endpoint.trimmed();
    config.apiKey = config.apiKey.trimmed();
    config.model = config.model.trimmed();
    return config;
}

bool SolidModelingAgent::nativeActive(const ConnectionConfig& config) const {
    return config.nativeTools && !nativeUnsupported_;
}

void SolidModelingAgent::setBusy(bool busy) {
    if (busy_ == busy) return;
    busy_ = busy;
    emit busyChanged(busy_);
}

bool SolidModelingAgent::send(const QString& instruction) {
    const QString text = instruction.trimmed();
    if (busy_ || text.isEmpty()) return false;
    emit message(Role::User, text);
    const ConnectionConfig config = connection();
    QString problem;
    if (config.endpoint.isEmpty() || config.apiKey.isEmpty() || config.model.isEmpty()) {
        problem = QStringLiteral("尚未配置 AI 连接：请先在主界面的 AI 面板中设置接口地址、API Key 和模型。");
    } else if (!config.endpointAllowed()) {
        problem = QStringLiteral("AI 接口地址必须使用 https（本机服务可用 http://localhost）。");
    }
    if (!problem.isEmpty()) {
        emit message(Role::Error, problem);
        return false;
    }
    transcript_.appendUser(text);
    ++runId_;
    round_ = 0;
    failedCalls_ = 0;
    envelopeRepairs_ = 0;
    stopRequested_ = false;
    programNote_.clear();
    setBusy(true);
    sendRequest(0);
    return true;
}

void SolidModelingAgent::stop() {
    if (!busy_) return;
    stopRequested_ = true;
    emit activity(QStringLiteral("正在停止…"));
    if (reply_ != nullptr && !reply_->isFinished()) {
        reply_->abort();  // handleFinished 收尾
        return;
    }
    // 正在等待重试：直接结束（延时任务按 runId_ 作废）。
    finishStopped();
}

void SolidModelingAgent::clearConversation() {
    if (busy_) stop();
    transcript_.clear();
    textCallSequence_ = 0;
}

void SolidModelingAgent::finish(const QString& activityText) {
    ++runId_;
    stopRequested_ = false;
    reply_ = nullptr;
    stopTicker();
    emit liveProgress(QString());
    setBusy(false);
    emit activity(activityText);
}

void SolidModelingAgent::resetLiveState() {
    requestClock_.start();
    receivedBytes_ = 0;
    lastProgressMs_ = -1;
    lastPhase_.clear();
    liveReasoning_.clear();
    liveContent_.clear();
    liveToolName_.clear();
    liveArguments_.clear();
}

void SolidModelingAgent::stopTicker() {
    if (ticker_ != nullptr) ticker_->stop();
}

// 当前阶段（等待/思考/生成回复/编写命令）；detail 非空时给出最新内容的简述。
QString SolidModelingAgent::livePhase(QString* detail) const {
    QString reasoning = liveReasoning_;
    const QString content = splitThinkTags(liveContent_, &reasoning);
    if (!liveToolName_.isEmpty() || !liveArguments_.isEmpty()) {
        if (detail != nullptr) *detail = describeToolDraft(toolNameForWire(liveToolName_), liveArguments_, commandTitles_);
        return QStringLiteral("编写命令");
    }
    if (!content.trimmed().isEmpty()) {
        if (detail != nullptr) *detail = briefLine(content, 60, true);
        return QStringLiteral("生成回复");
    }
    if (!reasoning.trimmed().isEmpty()) {
        if (detail != nullptr) {
            // 只看最近一段（不必每次处理全部思考）：最后 3 句，每句一行。
            constexpr qsizetype kWindow = 600;
            QStringList lines = thinkingLines(reasoning.right(kWindow));
            if (reasoning.size() > kWindow && lines.size() > 1) lines.removeFirst();  // 截断处的半句
            lines = lines.mid(std::max<qsizetype>(0, lines.size() - 3));
            for (qsizetype index = 0; index < lines.size(); ++index) {
                lines[index] = briefLine(lines[index], 80, index == lines.size() - 1);
            }
            *detail = QStringLiteral("约 %1 字\n%2").arg(charCountText(reasoning.size()), lines.join(QLatin1Char('\n')));
        }
        return QStringLiteral("思考中");
    }
    return receivedBytes_ > 0 ? QStringLiteral("正在接收") : QStringLiteral("等待模型回复");
}

// 等待模型时的进度（每秒一次；收到数据时阶段一变就更新，否则最多每 200 ms 一次）：阶段 + 用时 + 最新内容。
void SolidModelingAgent::emitProgress() {
    if (!busy_ || reply_ == nullptr) return;
    lastProgressMs_ = requestClock_.elapsed();
    const QString elapsed = QStringLiteral("%1s").arg(lastProgressMs_ / 1000);
    QString detail;
    const QString phase = livePhase(&detail);
    lastPhase_ = phase;
    emit activity(QStringLiteral("%1 %2").arg(phase, elapsed));
    emit liveProgress(detail.isEmpty() ? QStringLiteral("%1 %2…").arg(phase, elapsed)
                                       : QStringLiteral("%1 %2 · %3").arg(phase, elapsed, detail));
}

// 一轮回复结束：拆出 <think> 思考，记下用时，下一轮事件循环再执行（不在网络回调里跑工具）。
void SolidModelingAgent::scheduleTurn(const NativeTurn& turn, bool native) {
    QString reasoning = liveReasoning_.isEmpty() ? turn.reasoning : liveReasoning_;
    NativeTurn stripped = turn;
    stripped.content = splitThinkTags(turn.content, &reasoning);
    const double seconds = static_cast<double>(requestClock_.elapsed()) / 1000.0;
    stopTicker();
    emit liveProgress(QString());
    const int run = runId_;
    QTimer::singleShot(0, this, [this, run, stripped, native, reasoning, seconds]() {
        if (run == runId_) handleTurn(stripped, native, reasoning, seconds);
    });
}

void SolidModelingAgent::finishStopped() {
    if (transcript_.hasOpenCalls()) transcript_.answerOpenCalls(QStringLiteral("用户已停止，本调用未执行。"));
    emit message(Role::Progress, QStringLiteral("已停止 AI 执行。"));
    finish(QStringLiteral("已停止"));
}

void SolidModelingAgent::retryLater(int retry, const QString& reason) {
    stopTicker();
    const QString text = QStringLiteral("%1，%2 秒后重试（%3/%4）").arg(reason).arg(retryDelayMs(retry) / 1000).arg(retry).arg(kMaxRetries);
    emit activity(text);
    emit liveProgress(text);
    const int run = runId_;
    QTimer::singleShot(retryDelayMs(retry), this, [this, run, retry]() {
        if (run == runId_) sendRequest(retry);
    });
}

QString SolidModelingAgent::toolNameForWire(const QString& wireName) const {
    const QString trimmed = wireName.trimmed();
    for (const ToolSpec& spec : tools_.specs()) {
        if (wireToolName(spec.name) == trimmed || spec.name == trimmed) return spec.name;
    }
    return trimmed;
}

QString SolidModelingAgent::systemPrompt(bool nativeTools) const {
    auto readExternalSolidPrompt = []() -> QString {
        const QDir guideDir(QDir(QCoreApplication::applicationDirPath()).filePath(QStringLiteral("docs/ai")));
        QString relativePath = QStringLiteral("system_prompts/solid_modeling.md");
        QFile manifestFile(guideDir.filePath(QStringLiteral("manifest.json")));
        if (manifestFile.exists() && manifestFile.open(QIODevice::ReadOnly | QIODevice::Text)) {
            QJsonParseError parseError;
            const QJsonDocument doc = QJsonDocument::fromJson(manifestFile.readAll(), &parseError);
            if (parseError.error == QJsonParseError::NoError && doc.isObject()) {
                const QString configured = doc.object()
                    .value(QStringLiteral("systemPrompts")).toObject()
                    .value(QStringLiteral("solid_modeling")).toString().trimmed();
                if (!configured.isEmpty()) {
                    relativePath = configured;
                }
            }
        }
        if (relativePath.contains(QStringLiteral(".."))) {
            return QString();
        }
        QFile promptFile(guideDir.filePath(relativePath));
        if (!promptFile.exists() || !promptFile.open(QIODevice::ReadOnly | QIODevice::Text)) {
            return QString();
        }
        return QString::fromUtf8(promptFile.readAll()).trimmed();
    };

    QString prompt = readExternalSolidPrompt();
    if (!prompt.isEmpty()) {
        const QString placeholder = QStringLiteral("{{COMMAND_REFERENCE}}");
        if (prompt.contains(placeholder)) {
            prompt.replace(placeholder, commandReference_.trimmed());
        } else {
            prompt += QStringLiteral("\n\n") + commandReference_.trimmed();
        }
    } else {
    prompt = QStringLiteral(
        "你是 CGCS“几何”工作区内置的建模 AI，负责在几何工作区里用实体建模命令创建和修改三维对象："
        "基本实体、二维轮廓、路径、面域，拉伸/旋转/扫掠/放样，并集/差集/交集，圆角/倒角/抽壳/剖切，移动/复制/旋转/镜像/缩放/阵列，删除。"
        "{{STRUCTURE_TOOLS}}\n"
        "所有面向用户的文字使用简体中文。单位为米（m），角度为度（°），右手坐标系，Z 轴向上。\n\n"
        "工作方式：\n"
        "1. 先规划几何：各部件的形状、尺寸、位置与组合方式。细节缺失时按常见工程尺寸做合理假设，在最后的总结里说明；除非关键信息完全无法推断，不要反问。\n"
        "2. 用 solid.run 批量执行命令：steps 按顺序执行，每步 {\"label\":\"自定名称\",\"command\":\"命令 key\",\"params\":{...}}。"
        "对象参数可写已有对象 id（整数）、本批前面某步的 label（字符串，代表该步的结果对象）或对象名称。"
        "一批尽量完成一个完整阶段以减少往返，一批不超过 40 步。"
        "思考保持简洁：定下尺寸与步骤后直接调用工具，不要在思考里预先写出完整的参数 JSON（会显著拖慢速度）。\n"
        "3. 每批执行后检查返回结果（对象 id、类型、体积、包围盒）是否符合预期；失败时按 message 修正参数后重试，不要重复同样的错误调用。"
        "失败步骤之前已执行的步骤会保留，需要整批撤回时用 solid.undo。\n"
        "4. 修改已有对象时以最后一条消息中的“工作区现状”为准，必要时用 solid.list_objects 查询；不要删除或改动与本次指令无关的对象。\n"
        "5. 完成后不再调用工具，用 1~4 句中文总结：建了什么、关键尺寸与假设、结果对象名称。"
        "建好的实体已直接在几何工作区中（自动成为刚体），没有“放置”“确认放置”之类的后续步骤，不要提示用户去放置。"
        "不要声称执行了没有执行的操作。\n\n"
        "建模要点：\n"
        "- 基本实体的 base：长方体/楔体/圆柱/圆锥/棱锥/圆管为底面中心，球/椭球/圆环为中心；axis 为高度方向（默认 [0,0,1]）；长方体 lx/ly 沿局部 X/Y。\n"
        "- 二维轮廓位于以 base 为中心、法向为 axis 的平面内；拉伸默认沿轮廓法向（h 可为负）。多段线轮廓 pline 的点须共面、按顺序给出（自动闭合）。\n"
        "- 开孔、开槽、切角用差集 subtract（base 为被减实体，tools 为减去的实体列表）；切削体比被切实体略长、两端各伸出一点，避免共面。\n"
        "- 面域 region：把首尾相连围成闭合区域的路径（直线、圆弧、多段线、样条、圆）变成平面轮廓，每个闭合环一个；"
        "并集/差集/交集也可用于共面的面域（不能与实体混用），如外轮廓面域减去孔的面域得到带孔截面，再拉伸。\n"
        "- 布尔、拉伸、旋转、扫掠、放样、面域生成新对象并默认删除源对象（id 改变），后续步骤用 label 引用结果。\n"
        "- 圆角 fillet / 倒角 chamfer 作用于实体全部尖锐棱边，放在布尔之后；半径小于最薄处的一半，失败时减小半径。\n"
        "- 旋转 revolve：轮廓不能跨越旋转轴；常用做法是在 XZ 平面内画轮廓（法向 [0,1,0]），再绕 Z 轴旋转。\n"
        "- 扫掠 sweep：默认把轮廓移到路径起点并垂直于路径（align=true），轮廓尺寸应小于路径最小转弯半径；螺旋线扫掠用 frenet=true。\n"
        "- 阵列 array：mode=0 矩形（delta 为相邻两个的间距），mode=1 环形（center、axis，angle 为总角度，360 时均布）；count 含原对象。\n"
        "- copy 生成新对象、原对象不动；move/rotate/mirror/scale 原地修改（rotate 的 copy=true、mirror 的 keep=true 时保留原对象）。\n"
        "- 依附结构构件（套筒、护套、节点板、锚头等）：先用 solid.read_structure 取构件的 start/end、direction、length 与截面，"
        "不要凭空假设构件的位置和尺寸。“这根梁”“所选的索”指结构页签中已选的对象（selected=true，末尾消息列出了它们），"
        "也可按名称（names）或位置（near、box）查。套筒用 tube：base 为套筒起点（构件轴线上的点，如 start + direction×偏移），"
        "axis 取 direction，ri 取构件外半径再加一点间隙，h 为套筒长度；矩形截面梁的宽沿 localY、高沿 localZ。\n\n"
        "命令参考（command 用英文 key；类型：len 长度、num 数值、ang 角度°、int 整数、bool 布尔、choice 选项序号（从 0 起）、"
        "pt 点 [x,y,z]、vec 方向 [x,y,z]、obj 单个对象、objs 对象列表、pts 点列 [[x,y,z],...]；= 后为默认值，省略即取默认值）：\n");
    prompt += commandReference_.trimmed();
    }
    // A standalone geometry workbench has only solid.*. The main window
    // registers the shared editors after constructing the workbench.
    const auto structureTools = tools_.contains(QStringLiteral("model.set_assets"))
        ? QStringLiteral("可用 solid.read_structure 只读查询节点和单元以定位。新建实体自动成为结构刚体。"
                         "先用 query.assets 或 solid.list_objects 区分结构 bodyId 和几何 objectId。"
                         "用 geometry.read_turned_part 和 geometry.set_turned_part 读取、新建或改轴与套筒。"
                         "profileMm 各行是轴向位置和直径，单位为毫米。用 model.set_assets 改外观、刚体密度和碰撞代理。"
                         "材质不自动改密度，渲染地板不启用接地。显示用 view.display_settings、view.render_settings，"
                         "导出当前视图用 view.export。接触用 ground.get、ground.set 和 analysis.query_tasks、"
                         "analysis.read_contact_settings、analysis.update_contact_settings。只改用户指定的字段，修改物理参数可能使结果失效。"
                         "求解、荷载、约束及新建结构单元交给主界面助手。")
        : QStringLiteral("用 solid.read_structure 只读查询节点和单元以定位。当前工作区不能修改结构模型。"
                         "如需修改结构或进行分析，请使用主界面助手。");
    prompt.replace(QStringLiteral("{{STRUCTURE_TOOLS}}"), structureTools);
    if (nativeTools) {
        prompt += QStringLiteral(
            "\n\n工具通过函数调用（tools）发起，函数名把点号写成双下划线（solid.run → solid__run）；不要在正文里输出 JSON 工具指令。"
            "发起函数调用时正文可用一句中文说明当前步骤。");
    } else {
        prompt += QStringLiteral(
            "\n\n工具调用方式：只返回一个 JSON 对象，不要在 JSON 外添加文字或代码围栏："
            "{\"reply\":\"一句中文说明\",\"toolCalls\":[{\"tool\":\"solid.run\",\"parameters\":{...}}],\"final\":false}。"
            "需要用到前一批结果的调用留到下一轮；全部完成后返回 {\"reply\":\"中文总结\",\"toolCalls\":[],\"final\":true}。"
            "字符串中的换行和引号必须转义。\n可用工具：\n");
        prompt += tools_.promptText();
    }
    return gt::ui::agentInstructions(prompt);
}

qsizetype SolidModelingAgent::historyBudget(const ConnectionConfig& config, bool nativeTools) const {
    const qsizetype fixedChars = systemPrompt(nativeTools).size()
        + QJsonDocument(nativeToolDefinitions(tools_.specs(), false)).toJson(QJsonDocument::Compact).size() + 4000;
    return historyBudgetCharsForContext(knownContextWindowTokens(config.model), maxOutputTokens_, fixedChars);
}

QJsonObject SolidModelingAgent::buildPayload(const ConnectionConfig& config, bool nativeTools) const {
    const bool chat = config.usesChatCompletions();
    std::vector<Message> messages = transcript_.window(historyBudget(config, nativeTools));
    messages = nativeTools ? sanitizedForNative(messages) : asTextProtocol(messages);
    // 每轮变化的工作区现状与程序提示只放在末尾，不进入对话记录。
    QStringList tail;
    if (contextProvider_) {
        const QString context = contextProvider_().trimmed();
        if (!context.isEmpty()) tail << context;
    }
    if (!programNote_.isEmpty()) tail << QStringLiteral("程序提示：") + programNote_;
    tail << (gt::ui::isEnglish() ? gt::ui::responseLanguage() : QStringLiteral("所有面向用户的文字使用简体中文。"));
    Message dynamicMessage;
    dynamicMessage.role = QStringLiteral("user");
    dynamicMessage.content = tail.join(QStringLiteral("\n\n"));
    messages.push_back(std::move(dynamicMessage));

    QJsonArray conversation = chat ? NativeTranscript::toChatMessages(messages) : NativeTranscript::toResponsesInput(messages);
    conversation.prepend(QJsonObject{{QStringLiteral("role"), QStringLiteral("system")},
                                     {QStringLiteral("content"), systemPrompt(nativeTools)}});
    QJsonObject payload;
    if (!config.model.isEmpty()) payload.insert(QStringLiteral("model"), config.model);
    payload.insert(chat ? QStringLiteral("messages") : QStringLiteral("input"), conversation);
    if (nativeTools) payload.insert(QStringLiteral("tools"), nativeToolDefinitions(tools_.specs(), !chat));
    if (!omitTemperature_) payload.insert(QStringLiteral("temperature"), 0.2);
    if (chat) {
        payload.insert(useMaxCompletionTokens_ ? QStringLiteral("max_completion_tokens") : QStringLiteral("max_tokens"), maxOutputTokens_);
    } else {
        payload.insert(QStringLiteral("max_output_tokens"), maxOutputTokens_);
    }
    payload.insert(QStringLiteral("stream"), true);
    return payload;
}

void SolidModelingAgent::sendRequest(int retry) {
    if (stopRequested_) {
        finishStopped();
        return;
    }
    const ConnectionConfig config = connection();
    if (config.endpoint.isEmpty() || config.apiKey.isEmpty() || !config.endpointAllowed()) {
        emit message(Role::Error, QStringLiteral("AI 连接配置不可用，请在主界面 AI 面板中检查接口地址与 API Key。"));
        finish(QStringLiteral("未连接"));
        return;
    }
    if (network_ == nullptr) network_ = new QNetworkAccessManager(this);
    const bool native = nativeActive(config);
    const qsizetype budget = historyBudget(config, native);
    transcript_.trimToBudget(budget, 0.6, QString());

    QNetworkRequest request{QUrl(config.endpoint)};
    request.setHeader(QNetworkRequest::ContentTypeHeader, QStringLiteral("application/json"));
    request.setRawHeader("Accept", "text/event-stream");
    request.setRawHeader("Authorization", QByteArray("Bearer ") + config.apiKey.toUtf8());
    const QByteArray body = QJsonDocument(buildPayload(config, native)).toJson(QJsonDocument::Compact);
    QNetworkReply* reply = network_->post(request, body);
    if (reply == nullptr) {
        emit message(Role::Error, QStringLiteral("无法发起 AI 请求。"));
        finish(QStringLiteral("请求失败"));
        return;
    }
    attachNativeCollector(reply);
    reply->setProperty("cgcsNative", native);
    reply_ = reply;
    liveReply_ = reply;
    resetLiveState();
    if (ticker_ == nullptr) {
        ticker_ = new QTimer(this);
        ticker_->setInterval(1000);
        connect(ticker_, &QTimer::timeout, this, &SolidModelingAgent::emitProgress);
    }
    ticker_->start();

    markActivity(reply);
    auto* watchdog = new QTimer(reply);
    watchdog->setInterval(5000);
    connect(watchdog, &QTimer::timeout, reply, [reply]() {
        if (reply->isFinished()) return;
        if (QDateTime::currentMSecsSinceEpoch() - reply->property("cgcsLastActivityMs").toLongLong() > kIdleTimeoutMs) {
            reply->setProperty("cgcsTimedOut", true);
            reply->abort();
        }
    });
    watchdog->start();
    connect(reply, &QNetworkReply::readyRead, this, [this, reply]() {
        if (reply->property("cgcsHandled").toBool()) return;
        const QByteArray chunk = reply->readAll();
        if (chunk.isEmpty()) return;
        markActivity(reply);
        processChunk(reply, chunk);
        const ReplyStreamBuffer& stream = *replyStreamBuffer(reply);
        const NativeStreamCollector* collector = findNativeCollector(reply);
        const bool hasCalls = collector != nullptr && collector->hasToolCalls();
        if (reply->property("cgcsDone").toBool() && reply->property("cgcsFailure").toString().isEmpty()
            && reply->error() == QNetworkReply::NoError
            && reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt() < 400
            && (!stream.text.trimmed().isEmpty() || hasCalls)) {
            finalizeStream(reply);
            return;
        }
        // 第一批有内容的数据到达时立即显示；之后最多每 200 ms 更新一次（不必每块都重新判断）。
        const bool beforeContent = lastPhase_.isEmpty() || lastPhase_ == QStringLiteral("等待模型回复")
                                   || lastPhase_ == QStringLiteral("正在接收");
        if (requestClock_.elapsed() - lastProgressMs_ >= 200 || (beforeContent && livePhase(nullptr) != lastPhase_)) {
            emitProgress();
        }
    });
    connect(reply, &QNetworkReply::finished, this, [this, reply, retry]() { handleFinished(reply, retry); });
    emitProgress();
}

void SolidModelingAgent::processChunk(QNetworkReply* reply, const QByteArray& chunk) {
    ReplyStreamBuffer& stream = *replyStreamBuffer(reply);
    NativeStreamCollector* collector = findNativeCollector(reply);
    // 只为当前请求累积进度显示用的思考、正文与正在写的工具调用。
    const bool live = reply == liveReply_;
    if (live) receivedBytes_ += chunk.size();
    stream.raw += chunk;
    stream.pending += chunk;
    while (true) {
        const qsizetype lineEnd = stream.pending.indexOf('\n');
        if (lineEnd < 0) break;
        QByteArray line = stream.pending.left(lineEnd).trimmed();
        stream.pending.remove(0, lineEnd + 1);
        if (line.isEmpty() || line.startsWith(':')) continue;
        if (line.startsWith("event:")) {
            reply->setProperty("cgcsEvent", QString::fromUtf8(line.mid(6).trimmed()));
            continue;
        }
        if (!line.startsWith("data:")) continue;
        reply->setProperty("cgcsSse", true);
        const QByteArray data = line.mid(5).trimmed();
        if (data == "[DONE]") {
            reply->setProperty("cgcsDone", true);
            continue;
        }
        QJsonParseError parseError;
        const QJsonDocument document = QJsonDocument::fromJson(data, &parseError);
        if (parseError.error != QJsonParseError::NoError || !document.isObject()) continue;
        const QJsonObject object = document.object();
        const QString eventName = reply->property("cgcsEvent").toString();
        const QString type = object.value(QStringLiteral("type")).toString(eventName);
        const QString status = object.value(QStringLiteral("response")).toObject().value(QStringLiteral("status")).toString();
        if (type == QStringLiteral("error") || type == QStringLiteral("response.failed") || type == QStringLiteral("response.incomplete")
            || status == QStringLiteral("failed") || status == QStringLiteral("incomplete") || object.value(QStringLiteral("error")).isObject()) {
            reply->setProperty("cgcsFailure", QStringLiteral("服务端报告生成失败或回复不完整"));
        }
        if (object.contains(QStringLiteral("choices"))) {
            const QString reasoning = collector != nullptr ? collector->consumeChatChunk(object) : QString();
            if (live) liveReasoning_ += reasoning;
            for (const QJsonValue& value : object.value(QStringLiteral("choices")).toArray()) {
                const QJsonObject choice = value.toObject();
                const QJsonObject part = choice.contains(QStringLiteral("delta")) ? choice.value(QStringLiteral("delta")).toObject()
                                                                                   : choice.value(QStringLiteral("message")).toObject();
                const QString text = part.value(QStringLiteral("content")).toString() + choice.value(QStringLiteral("text")).toString();
                stream.text += text;
                if (live) {
                    liveContent_ += text;
                    for (const QJsonValue& call : part.value(QStringLiteral("tool_calls")).toArray()) {
                        const QJsonObject function = call.toObject().value(QStringLiteral("function")).toObject();
                        const QString name = function.value(QStringLiteral("name")).toString();
                        if (!name.isEmpty()) liveToolName_ = name;
                        liveArguments_ += function.value(QStringLiteral("arguments")).toString();
                    }
                }
                const QString reason = choice.value(QStringLiteral("finish_reason")).toString();
                if (reason == QStringLiteral("stop") || reason == QStringLiteral("tool_calls") || reason == QStringLiteral("function_call")) {
                    reply->setProperty("cgcsFinishSeen", true);
                } else if (reason == QStringLiteral("length")) {
                    reply->setProperty("cgcsFailure", QStringLiteral("回复达到输出长度上限被截断"));
                } else if (!reason.isEmpty()) {
                    reply->setProperty("cgcsFailure", QStringLiteral("模型未正常结束（%1）").arg(reason));
                }
            }
            continue;
        }
        if (collector != nullptr) collector->consumeResponsesEvent(type, object);
        if (type == QStringLiteral("response.output_text.delta")) {
            stream.text += object.value(QStringLiteral("delta")).toString();
            if (live) liveContent_ += object.value(QStringLiteral("delta")).toString();
        } else if (type == QStringLiteral("response.reasoning_summary_text.delta") || type == QStringLiteral("response.reasoning_text.delta")) {
            if (live) liveReasoning_ += object.value(QStringLiteral("delta")).toString();
        } else if (type == QStringLiteral("response.output_item.added")) {
            const QJsonObject item = object.value(QStringLiteral("item")).toObject();
            if (live && item.value(QStringLiteral("type")).toString() == QStringLiteral("function_call")) {
                liveToolName_ = item.value(QStringLiteral("name")).toString();
            }
        } else if (type == QStringLiteral("response.function_call_arguments.delta")) {
            if (live) liveArguments_ += object.value(QStringLiteral("delta")).toString();
        } else if (type == QStringLiteral("response.completed") || type == QStringLiteral("response.done")) {
            const QString full = outputTextOfResponse(object.value(QStringLiteral("response")).toObject());
            if (!full.isEmpty()) stream.text = full;
            reply->setProperty("cgcsDone", true);
        }
    }
}

void SolidModelingAgent::finalizeStream(QNetworkReply* reply) {
    if (reply->property("cgcsHandled").toBool()) return;
    reply->setProperty("cgcsHandled", true);
    const NativeStreamCollector* collector = findNativeCollector(reply);
    const QString text = replyStreamBuffer(reply)->text.trimmed();
    const NativeTurn turn = collector != nullptr ? collector->turn(text) : NativeTurn{true, text, {}, {}, {}};
    const bool native = reply->property("cgcsNative").toBool();
    if (reply_ == reply) reply_ = nullptr;
    scheduleTurn(turn, native);
    // 有的服务在结束标记后不立即断开连接。
    if (!reply->isFinished()) reply->abort();
}

void SolidModelingAgent::handleFinished(QNetworkReply* reply, int retry) {
    reply->deleteLater();
    if (reply->property("cgcsHandled").toBool()) return;
    if (reply_ == reply) {
        reply_ = nullptr;
        stopTicker();
    }
    if (stopRequested_) {
        finishStopped();
        return;
    }
    const QByteArray rest = reply->readAll();
    if (!rest.isEmpty()) processChunk(reply, rest);
    ReplyStreamBuffer& stream = *replyStreamBuffer(reply);
    if (!stream.pending.isEmpty()) processChunk(reply, QByteArray("\n"));
    NativeStreamCollector* collector = findNativeCollector(reply);
    const bool native = reply->property("cgcsNative").toBool();
    const int status = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    const QNetworkReply::NetworkError error = reply->error();
    const bool timedOut = reply->property("cgcsTimedOut").toBool();
    const QString body = QString::fromUtf8(stream.raw);

    if (error != QNetworkReply::NoError || status >= 400) {
        if (retry < kMaxRetries) {
            // 请求在生成之前被拒绝：调整参数重发不会重复执行任何操作。
            QString adjustment;
            const int limit = rejectedMaxTokensLimit(status, body);
            if (native && looksLikeToolsUnsupported(status, body)) {
                nativeUnsupported_ = true;
                adjustment = QStringLiteral("改用文本工具协议（当前服务不支持原生工具调用）");
            } else if (native && looksLikeReasoningHistoryRejected(status, body) && transcript_.dropBeforeLastUser()) {
                adjustment = QStringLiteral("从最近一条指令起重建对话历史");
            } else if (!useMaxCompletionTokens_ && looksLikeMaxCompletionTokensRequired(status, body)) {
                useMaxCompletionTokens_ = true;
                adjustment = QStringLiteral("改用 max_completion_tokens 参数");
            } else if (!omitTemperature_ && looksLikeTemperatureUnsupported(status, body)) {
                omitTemperature_ = true;
                adjustment = QStringLiteral("去掉该模型不支持的 temperature 参数");
            } else if (limit > 0 && limit < maxOutputTokens_) {
                maxOutputTokens_ = limit;
                adjustment = QStringLiteral("单次输出上限调整为 %1 tokens").arg(limit);
            }
            if (!adjustment.isEmpty()) {
                emit message(Role::Progress, QStringLiteral("服务端拒绝了请求参数，已自动%1后重试。").arg(adjustment));
                retryLater(retry + 1, QStringLiteral("已调整请求参数"));
                return;
            }
            if (timedOut || retryableStatus(status) || (status == 0 && retryableNetworkError(error))) {
                retryLater(retry + 1, timedOut ? QStringLiteral("长时间没有收到数据") : QStringLiteral("请求失败"));
                return;
            }
        }
        QString detail = timedOut ? QStringLiteral("服务端长时间没有返回数据。") : body.trimmed();
        if (detail.size() > 600) detail = detail.left(600) + QStringLiteral("…");
        emit message(Role::Error, failureDescription(status, error) + (detail.isEmpty() ? QString() : QStringLiteral("\n") + detail));
        finish(QStringLiteral("请求失败"));
        return;
    }

    const QString failure = reply->property("cgcsFailure").toString();
    if (!failure.isEmpty()) {
        // 回复没有完整结束，本轮没有执行任何工具，重发同一请求不会重复修改。
        if (retry < kMaxRetries) {
            programNote_ = QStringLiteral("上一次回复在生成中断开或被截断，未执行任何工具。请重新生成；批次很大时拆成更小的 solid.run 批次。");
            retryLater(retry + 1, failure);
            return;
        }
        emit message(Role::Error, failure + QStringLiteral("，自动重试已用尽。可输入“继续”接着执行。"));
        finish(QStringLiteral("回复不完整"));
        return;
    }

    if (!reply->property("cgcsSse").toBool()) {
        // 服务端没有按流式返回：整段 JSON。
        QJsonParseError parseError;
        const QJsonDocument document = QJsonDocument::fromJson(stream.raw, &parseError);
        if (parseError.error == QJsonParseError::NoError && document.isObject()) {
            const QJsonObject root = document.object();
            if (collector != nullptr) collector->consumeCompleteBody(root);
            QString text = outputTextOfResponse(root);
            for (const QJsonValue& value : root.value(QStringLiteral("choices")).toArray()) {
                text += value.toObject().value(QStringLiteral("message")).toObject().value(QStringLiteral("content")).toString();
            }
            stream.text = text;
        }
    }
    const QString text = stream.text.trimmed();
    if (text.isEmpty() && !(collector != nullptr && collector->hasToolCalls())) {
        if (retry < kMaxRetries) {
            retryLater(retry + 1, QStringLiteral("模型返回空回复"));
            return;
        }
        emit message(Role::Error, QStringLiteral("模型连续返回空回复，请稍后重试或更换模型。"));
        finish(QStringLiteral("回复为空"));
        return;
    }
    reply->setProperty("cgcsHandled", true);
    scheduleTurn(collector != nullptr ? collector->turn(text) : NativeTurn{true, text, {}, {}, {}}, native);
}

void SolidModelingAgent::handleTurn(NativeTurn turn, bool native, QString reasoning, double seconds) {
    if (stopRequested_) {
        // 回复到达前已按停止：不执行，也不写入对话。
        finishStopped();
        return;
    }
    ++round_;
    if (!reasoning.trimmed().isEmpty()) emit thought(reasoning.trimmed(), seconds);
    QString replyText;
    std::vector<ToolCall> calls;
    std::vector<QString> callIds;
    std::vector<QString> argumentErrors;
    if (native) {
        transcript_.appendAssistant(turn);
        replyText = turn.content;
        for (const NativeToolCall& call : turn.calls) {
            QJsonParseError parseError;
            const QByteArray arguments = call.arguments.trimmed().isEmpty() ? QByteArray("{}") : call.arguments.toUtf8();
            const QJsonDocument document = QJsonDocument::fromJson(arguments, &parseError);
            QString error;
            calls.push_back(gt::ai::unpackNativeCall(toolNameForWire(call.wireName), document.object(), error));
            callIds.push_back(call.id);
            if (parseError.error != QJsonParseError::NoError || !document.isObject())
                error = QStringLiteral("函数参数不是合法的 JSON 对象（%1），未执行。").arg(parseError.errorString());
            argumentErrors.push_back(error);
        }
        if (calls.empty() && looksLikeBrokenToolEnvelope(replyText) && envelopeRepairs_ < kMaxEnvelopeRepairs) {
            ++envelopeRepairs_;
            programNote_ = QStringLiteral("上一轮你在正文里写了 JSON 工具指令，程序不会执行正文内容。请改用函数调用发起操作。");
            sendRequest(0);
            return;
        }
    } else {
        QString process;
        bool finalFlag = true;
        QString parseError;
        std::vector<ToolCall> parsed;
        if (parseToolEnvelope(turn.content, &replyText, &process, &parsed, &finalFlag, &parseError)) {
            calls = std::move(parsed);
        } else if (looksLikeBrokenToolEnvelope(turn.content) && envelopeRepairs_ < kMaxEnvelopeRepairs) {
            ++envelopeRepairs_;
            programNote_ = QStringLiteral("上一轮回复无法解析为 JSON 工具信封，未执行任何工具。请只输出一个合法的 JSON 对象，批次过大时拆小。");
            sendRequest(0);
            return;
        } else {
            replyText = turn.content;
        }
        NativeTurn stored;
        stored.valid = true;
        stored.content = turn.content;
        transcript_.appendAssistant(stored);
        for (std::size_t index = 0; index < calls.size(); ++index) {
            callIds.push_back(QStringLiteral("text_call_%1").arg(++textCallSequence_));
            argumentErrors.push_back(QString());
        }
    }
    programNote_.clear();
    envelopeRepairs_ = 0;
    if (!replyText.trimmed().isEmpty()) emit message(Role::Assistant, replyText.trimmed());
    if (calls.empty()) {
        if (replyText.trimmed().isEmpty()) emit message(Role::Error, QStringLiteral("模型没有给出回复。"));
        finish(QStringLiteral("完成"));
        return;
    }

    // 按顺序执行；某个调用失败后，同批其后的调用不执行（结果注明），由模型修正后重新发起。
    bool blocked = false;
    for (std::size_t index = 0; index < calls.size(); ++index) {
        QString resultText;
        if (blocked || stopRequested_) {
            resultText = toolResultToText(toolError(stopRequested_ ? QStringLiteral("用户已停止，本调用未执行。")
                                                                    : QStringLiteral("未执行：同批前面的调用失败，请修正后重新发起。"),
                                                    QStringLiteral("skipped"), true));
        } else if (!argumentErrors[index].isEmpty()) {
            resultText = toolResultToText(toolError(argumentErrors[index], QStringLiteral("invalid_arguments"), true));
            blocked = true;
            ++failedCalls_;
        } else {
            // solid.run 的每一步由建模窗口逐条记入命令历史；其他工具在这里记一行结果。
            const QString& tool = calls[index].tool;
            const bool run = tool == QStringLiteral("solid.run");
            emit activity(run ? QStringLiteral("执行命令（%1 步）").arg(calls[index].parameters.value(QStringLiteral("steps")).toArray().size())
                              : toolDisplayName(tool));
            const ToolResult result = tools_.execute(calls[index]);
            resultText = toolResultToText(result);
            if (!result.ok) {
                blocked = true;
                ++failedCalls_;
                const int failedStep = result.data.value(QStringLiteral("failedStep")).toInt();
                emit message(Role::Progress, run && failedStep > 0
                                                 ? QStringLiteral("第 %1 步未成功，AI 将据此修正。").arg(failedStep)
                                                 : QStringLiteral("▸ %1 未成功：%2").arg(toolDisplayName(tool), briefLine(result.message, 120)));
            } else if (!run) {
                emit message(Role::Progress, QStringLiteral("▸ %1：%2").arg(toolDisplayName(tool), briefLine(result.message, 80)));
            }
        }
        transcript_.appendToolResult(callIds[index], resultText);
    }
    if (stopRequested_) {
        finishStopped();
        return;
    }
    if (failedCalls_ >= kMaxFailedCalls) {
        emit message(Role::Error, QStringLiteral("工具调用多次失败，已停止自动执行。可调整描述后重试，或输入“继续”。"));
        finish(QStringLiteral("已暂停"));
        return;
    }
    if (round_ >= kMaxRounds) {
        emit message(Role::Error, QStringLiteral("已达到单条指令的自动执行轮数上限（%1 轮），输入“继续”可接着执行。").arg(kMaxRounds));
        finish(QStringLiteral("已暂停"));
        return;
    }
    sendRequest(0);
}

} // namespace gt::ai
