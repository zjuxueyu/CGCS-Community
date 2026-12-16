// 几何工作区内置建模 AI 的测试（链接 Release 目标文件）：建模工具、命令行分流、
// 以及用本机模拟的语言模型服务跑通的完整 AI 回合（原生工具调用、文本协议、Responses 接口、停止）。
// 构建运行：python tests/run_solid_modeling_integration_tests.py --source tests/SolidModelingAiTests.cpp
//           --work-dir build/solid-modeling-ai-tests [--shots 输出目录]
#include "ai/SolidModelingAgent.h"
#include "ai/SolidModelingAiTools.h"
#include "ai/StructureReadTool.h"
#include "SceneViewportWidget.h"
#include "geometry/GeometryViewLayer.h"
#include "geometry/GeometryWorkbench.h"
#include "model/GuiModel.h"
#include "modelling/SolidModelingKernel.h"

#include <QApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QHostAddress>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QMenu>
#include <QPlainTextEdit>
#include <QRegularExpression>
#include <QSet>
#include <QSurfaceFormat>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using Role = gt::ai::SolidModelingAgent::Role;

int checks = 0;
std::string context;
QString shotDir;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << context << ": " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(context + ": " + message);
    }
}

void drainEvents(int ms = 30) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

bool waitUntil(const std::function<bool()>& condition, int timeoutMs = 20000) {
    QElapsedTimer clock;
    clock.start();
    while (!condition()) {
        if (clock.elapsed() > timeoutMs) {
            return false;
        }
        drainEvents(20);
    }
    return true;
}

void shoot(QWidget& widget, const QString& name) {
    if (shotDir.isEmpty()) {
        return;
    }
    drainEvents(120);
    widget.grab().save(QDir(shotDir).filePath(name));
}

QJsonObject parse(const QString& json) {
    return QJsonDocument::fromJson(json.toUtf8()).object();
}

// 几何工作区（主绘图区 + 几何层 + 工作台，命令栏放在同一窗口里），代替原来的建模弹窗。
class SolidModelingDialog : public QWidget {
public:
    SolidModelingDialog() {
        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(0, 0, 0, 0);
        view_ = new SceneViewportWidget(this);
        view_->setGuiModel(&model_);
        view_->setGeometryLayer(&layer_);
        layout->addWidget(view_, 1);
        layout->addWidget(workbench_.commandBar(), 0);
        workbench_.commandBar()->setFixedHeight(140);
        resize(1100, 760);
        workbench_.setActive(true);
    }
    gt::geometry::GeometryWorkbench& bench() { return workbench_; }
    const gt::geometry::GeometryWorkbench& bench() const { return workbench_; }
    gt::model::GuiModel& model() { return model_; }

private:
    gt::model::GuiModel model_;
    SceneViewportWidget* view_ = nullptr;
    gt::geometry::GeometryViewLayer layer_;
    gt::geometry::GeometryWorkbench workbench_{&layer_};
};

QString logText(SolidModelingDialog& dialog) {
    auto* log = dialog.findChild<QPlainTextEdit*>();
    return log != nullptr ? log->toPlainText() : QString();
}

double totalSolidVolume(const SolidModelingDialog& dialog) {
    double volume = 0.0;
    for (const auto& object : dialog.bench().objects()) {
        if (object.shape.kind() == gt::modelling::solid::ShapeKind::Solid) {
            volume += gt::modelling::solid::properties(object.shape).volume;
        }
    }
    return volume;
}

// 本机模拟的语言模型服务：记录每个请求体，按序号返回预先写好的 SSE 流。
class MockLlmServer : public QObject {
public:
    using Responder = std::function<QByteArray(int index, const QJsonObject& request)>;

    explicit MockLlmServer(Responder responder)
        : responder_(std::move(responder)) {
        server_.listen(QHostAddress::LocalHost, 0);
        connect(&server_, &QTcpServer::newConnection, this, [this]() {
            while (QTcpSocket* socket = server_.nextPendingConnection()) {
                auto buffer = std::make_shared<QByteArray>();
                connect(socket, &QTcpSocket::disconnected, socket, &QObject::deleteLater);
                connect(socket, &QTcpSocket::readyRead, socket, [this, socket, buffer]() {
                    *buffer += socket->readAll();
                    const qsizetype headerEnd = buffer->indexOf("\r\n\r\n");
                    if (headerEnd < 0) {
                        return;
                    }
                    qsizetype length = 0;
                    for (const QByteArray& line : buffer->left(headerEnd).split('\n')) {
                        if (line.trimmed().toLower().startsWith("content-length:")) {
                            length = line.mid(line.indexOf(':') + 1).trimmed().toLongLong();
                        }
                    }
                    if (buffer->size() < headerEnd + 4 + length) {
                        return;
                    }
                    const QJsonObject request = QJsonDocument::fromJson(buffer->mid(headerEnd + 4, length)).object();
                    const QByteArray requestLine = buffer->left(buffer->indexOf("\r\n"));
                    buffer->clear();
                    requests.push_back(request);
                    paths.push_back(QString::fromUtf8(requestLine));
                    if (hang) {
                        return;  // 一直不回复（测试停止）
                    }
                    const QByteArray body = responder_(static_cast<int>(requests.size()) - 1, request);
                    const qsizetype pause = body.indexOf(kPause);
                    if (pause < 0) {
                        socket->write("HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nConnection: close\r\nContent-Length: "
                                      + QByteArray::number(body.size()) + "\r\n\r\n" + body);
                        socket->disconnectFromHost();
                        return;
                    }
                    socket->write("HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nConnection: close\r\n\r\n" + body.left(pause));
                    socket->flush();
                    const QByteArray rest = body.mid(pause + kPause.size());
                    QTimer::singleShot(2500, socket, [socket, rest]() {
                        socket->write(rest);
                        socket->disconnectFromHost();
                    });
                });
            }
        });
    }

    static inline const QByteArray kPause = QByteArrayLiteral("#PAUSE#");

    QString endpoint(const QString& path) const {
        return QStringLiteral("http://127.0.0.1:%1%2").arg(server_.serverPort()).arg(path);
    }

    std::vector<QJsonObject> requests;
    std::vector<QString> paths;
    bool hang = false;

private:
    QTcpServer server_;
    Responder responder_;
};

QByteArray sse(const std::vector<QJsonObject>& events, bool doneMarker = true) {
    QByteArray body;
    for (const QJsonObject& event : events) {
        const QString type = event.value(QStringLiteral("type")).toString();
        if (!type.isEmpty()) {
            body += "event: " + type.toUtf8() + "\n";
        }
        body += "data: " + QJsonDocument(event).toJson(QJsonDocument::Compact) + "\n\n";
    }
    if (doneMarker) {
        body += "data: [DONE]\n\n";
    }
    return body;
}

QJsonObject chatDelta(const QJsonObject& delta, const QString& finishReason = QString()) {
    QJsonObject choice{{QStringLiteral("index"), 0}, {QStringLiteral("delta"), delta}};
    if (!finishReason.isEmpty()) {
        choice.insert(QStringLiteral("finish_reason"), finishReason);
    }
    return QJsonObject{{QStringLiteral("choices"), QJsonArray{choice}}};
}

QByteArray chatReasoning(const QStringList& parts) {
    std::vector<QJsonObject> events;
    for (const QString& part : parts) {
        events.push_back(chatDelta({{QStringLiteral("reasoning_content"), part}}));
    }
    return sse(events, false);
}

// 一段文字回复（分两块流出）。
QByteArray chatText(const QString& text) {
    const qsizetype half = text.size() / 2;
    return sse({chatDelta({{QStringLiteral("role"), QStringLiteral("assistant")}, {QStringLiteral("content"), text.left(half)}}),
                chatDelta({{QStringLiteral("content"), text.mid(half)}}),
                chatDelta({}, QStringLiteral("stop"))});
}

// 一个原生工具调用（参数分三块流出）。
QByteArray chatToolCall(const QString& id, const QString& wireName, const QJsonObject& arguments, const QString& content) {
    const QString json = QString::fromUtf8(QJsonDocument(arguments).toJson(QJsonDocument::Compact));
    const qsizetype third = json.size() / 3;
    const auto callPart = [&](bool first, const QString& part) {
        QJsonObject function{{QStringLiteral("arguments"), part}};
        QJsonObject call{{QStringLiteral("index"), 0}, {QStringLiteral("function"), function}};
        if (first) {
            function.insert(QStringLiteral("name"), wireName);
            call.insert(QStringLiteral("function"), function);
            call.insert(QStringLiteral("id"), id);
            call.insert(QStringLiteral("type"), QStringLiteral("function"));
        }
        return QJsonObject{{QStringLiteral("tool_calls"), QJsonArray{call}}};
    };
    QJsonObject first = callPart(true, json.left(third));
    first.insert(QStringLiteral("role"), QStringLiteral("assistant"));
    first.insert(QStringLiteral("content"), content);
    return sse({chatDelta(first), chatDelta(callPart(false, json.mid(third, third))), chatDelta(callPart(false, json.mid(2 * third))),
                chatDelta({}, QStringLiteral("tool_calls"))});
}

QJsonObject plateBatch() {
    return parse(QStringLiteral(R"({"steps":[
        {"label":"plate","command":"box","params":{"base":[0,0,0],"lx":2,"ly":1,"h":0.3}},
        {"label":"hole","command":"cylinder","params":{"base":[0.6,0.2,-0.1],"r":0.1,"h":0.5}},
        {"label":"holes","command":"array","params":{"objects":"hole","mode":0,"count":2,"delta":[-1.2,0,0]}},
        {"label":"result","command":"subtract","params":{"base":"plate","tools":["hole","holes"]}}]})"));
}

const double kPlateVolume = 2.0 * 1.0 * 0.3 - 2.0 * std::numbers::pi * 0.01 * 0.3;

// 结构模型：4 个单节点，圆管梁 B1（N1→N2）、矩形梁 B2（N3→N1）、索 C1（N3→N4）、杆 S1（N1→N4）、
// 三角膜 M1（N1-N2-N4），以及一个长方体刚体。线单元与梁的 id 各自从 1 编号。
gt::model::GeneralizedNode singleNode(int id, const QString& name, int subnodeId, double x, double y, double z) {
    gt::model::GeneralizedNode node;
    node.id = id;
    node.name = name;
    node.kind = QStringLiteral("Single node");
    gt::model::Subnode subnode;
    subnode.id = subnodeId;
    subnode.name = name;
    subnode.localCoord = QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
    subnode.preciseLocalCoord = gt::math::Vector3(x, y, z);
    node.subnodes.push_back(subnode);
    return node;
}

void buildStructure(gt::model::GuiModel& model) {
    std::vector<gt::model::GeneralizedNode> nodes = {singleNode(1, QStringLiteral("N1"), 101, 0, 0, 0),
                                                     singleNode(2, QStringLiteral("N2"), 102, 4, 0, 0),
                                                     singleNode(3, QStringLiteral("N3"), 103, 0, 0, 3),
                                                     singleNode(4, QStringLiteral("N4"), 104, 4, 0, 3)};
    gt::model::Element cable;
    cable.id = 1;
    cable.name = QStringLiteral("C1");
    cable.role = QStringLiteral("Cable");
    cable.subnodeIds = {103, 104};
    cable.area = 2.0e-4;
    cable.sectionLibraryKind = QStringLiteral("cable");
    cable.sectionParameters = QJsonObject{{QStringLiteral("nominalDiameter_m"), 0.02}};
    gt::model::Element strut;
    strut.id = 2;
    strut.name = QStringLiteral("S1");
    strut.role = QStringLiteral("Strut");
    strut.subnodeIds = {101, 104};
    strut.area = 1.0e-3;
    gt::model::Element membrane;
    membrane.id = 3;
    membrane.name = QStringLiteral("M1");
    membrane.family = QStringLiteral("membrane");
    membrane.subnodeIds = {101, 102, 104};
    membrane.thickness = 0.001;
    gt::model::BeamElement tube;
    tube.id = 1;
    tube.name = QStringLiteral("B1");
    tube.startSubnodeId = 101;
    tube.endSubnodeId = 102;
    tube.referenceStart = gt::math::Vector3(0.0, 0.0, 0.0);
    tube.referenceEnd = gt::math::Vector3(4.0, 0.0, 0.0);
    tube.sectionLibraryKind = QStringLiteral("circular");
    tube.sectionName = QStringLiteral("P100x10");
    tube.sectionParameters = QJsonObject{{QStringLiteral("shape"), QStringLiteral("circular")},
                                         {QStringLiteral("outerDiameter"), 0.1},
                                         {QStringLiteral("innerDiameter"), 0.08}};
    gt::model::BeamElement rect;
    rect.id = 2;
    rect.name = QStringLiteral("B2");
    rect.startSubnodeId = 103;
    rect.endSubnodeId = 101;
    rect.referenceStart = gt::math::Vector3(0.0, 0.0, 3.0);
    rect.referenceEnd = gt::math::Vector3(0.0, 0.0, 0.0);
    rect.localYHint = gt::math::Vector3(1.0, 0.0, 0.0);
    rect.sectionLibraryKind = QStringLiteral("rectangular");
    rect.sectionParameters = QJsonObject{{QStringLiteral("shape"), QStringLiteral("rectangular")},
                                         {QStringLiteral("width"), 0.2},
                                         {QStringLiteral("height"), 0.3}};
    model.replaceData(nodes, {cable, strut, membrane}, {}, {}, {}, {}, {}, {}, {}, {}, {tube, rect});
    check(model.beamElements().size() == 2 && model.elements().size() == 3, "fixture: 2 beams, 3 elements");
    model.addCuboidNode(QStringLiteral("Block"), QVector3D(10.0f, 0.0f, 0.5f), 1.0, 1.0, 1.0);
}

QJsonObject itemNamed(const QJsonArray& items, const QString& name) {
    for (const QJsonValue& value : items) {
        if (value.toObject().value(QStringLiteral("name")).toString() == name) return value.toObject();
    }
    return {};
}

bool vectorIs(const QJsonValue& value, double x, double y, double z, double tolerance = 1e-9) {
    const QJsonArray array = value.toArray();
    return array.size() == 3 && std::abs(array.at(0).toDouble() - x) <= tolerance && std::abs(array.at(1).toDouble() - y) <= tolerance
           && std::abs(array.at(2).toDouble() - z) <= tolerance;
}

void testProgressHelpers() {
    context = "progress helpers";
    check(gt::ai::briefLine(QStringLiteral("  **先**建底板\n\n再  开孔 "), 20) == QStringLiteral("先建底板 再 开孔"), "briefLine collapses");
    check(gt::ai::briefLine(QStringLiteral("abcdefghij"), 4) == QStringLiteral("abcd…"), "briefLine cuts the head");
    check(gt::ai::briefLine(QStringLiteral("abcdefghij"), 4, true) == QStringLiteral("…ghij"), "briefLine keeps the tail");
    const QHash<QString, QString> titles{{QStringLiteral("box"), QStringLiteral("长方体")}, {QStringLiteral("cylinder"), QStringLiteral("圆柱")}};
    const QString draft = QStringLiteral(R"({"steps":[{"label":"plate","command":"box","params":{"lx":2}},{"label":"hole","command":"cyl)");
    check(gt::ai::describeToolDraft(QStringLiteral("solid.run"), draft, titles) == QStringLiteral("第 2 步 cyl（hole）"),
          "draft: step count, partial command, its label: " + gt::ai::describeToolDraft(QStringLiteral("solid.run"), draft, titles).toStdString());
    const QString done = QStringLiteral(R"({"steps":[{"command":"box"},{"label":"h","command":"cylinder","params":{}}]})");
    check(gt::ai::describeToolDraft(QStringLiteral("solid.run"), done, titles) == QStringLiteral("第 2 步 圆柱（h）"), "draft: command title");
    check(gt::ai::describeToolDraft(QStringLiteral("solid.run"), QStringLiteral(R"({"steps":[{"command":"box"},{"command":"box"}]})"), titles)
              == QStringLiteral("第 2 步 长方体"),
          "draft: an earlier step's label is not reused");
    check(gt::ai::describeToolDraft(QStringLiteral("solid.list_objects"), QString(), titles) == QStringLiteral("调用 solid.list_objects"),
          "draft: other tools");
    const QStringList lines = gt::ai::thinkingLines(QStringLiteral("## 规划\n底板 2×1×0.3 m。孔径 0.1 m；两孔对称！\n\n  再开孔  "));
    check(lines == QStringList({QStringLiteral("规划"), QStringLiteral("底板 2×1×0.3 m。"), QStringLiteral("孔径 0.1 m；"),
                                QStringLiteral("两孔对称！"), QStringLiteral("再开孔")}),
          "thinkingLines: one sentence per line, decimals kept: " + lines.join(QStringLiteral(" | ")).toStdString());
    QString reasoning;
    check(gt::ai::splitThinkTags(QStringLiteral("<think>想一想</think>\n正文"), &reasoning) == QStringLiteral("正文")
              && reasoning == QStringLiteral("想一想"),
          "think tags split off");
    reasoning.clear();
    check(gt::ai::splitThinkTags(QStringLiteral("<think>还在想"), &reasoning).isEmpty() && reasoning == QStringLiteral("还在想"),
          "unclosed think tag is all reasoning");
    check(gt::ai::splitThinkTags(QStringLiteral("普通正文"), &reasoning) == QStringLiteral("普通正文"), "no think tag");
}

void testLiveProgress() {
    context = "live progress";
    MockLlmServer server([](int index, const QJsonObject&) -> QByteArray {
        if (index == 0) {
            return chatReasoning({QStringLiteral("用户要一块 2×1×0.3 m 的底板。"), QStringLiteral("两个孔对称布置，先建底板再开孔。")})
                   + MockLlmServer::kPause
                   + chatToolCall(QStringLiteral("call_1"), QStringLiteral("solid__run"), plateBatch(), QString());
        }
        if (index == 1) {
            return chatReasoning({QStringLiteral("甲1。甲2。甲3。甲4。"), QStringLiteral("甲5。甲6。甲7。甲8。")})
                   + chatText(QStringLiteral("底板已建好。"));
        }
        return chatReasoning({QStringLiteral("乙1。乙2。乙3。乙4。"), QStringLiteral("乙5。乙6。乙7。乙8。")}) + chatText(QStringLiteral("好的。"));
    });
    SolidModelingDialog dialog;
    dialog.show();
    dialog.bench().setAiConnectionProvider([&server]() {
        return gt::ai::ConnectionConfig{server.endpoint(QStringLiteral("/v1/chat/completions")), QStringLiteral("test-key"),
                                        QStringLiteral("test-model"), true};
    });
    std::vector<QString> liveLines;
    QObject::connect(dialog.bench().aiAgent(), &gt::ai::SolidModelingAgent::liveProgress,
                     [&liveLines](const QString& text) { liveLines.push_back(text); });
    dialog.bench().submitCommandLine(QStringLiteral("建一块带两个孔的底板"));
    // 模型还在思考（服务端暂停发送）时，命令历史和提示栏就显示思考进度。
    check(waitUntil([&dialog]() { return logText(dialog).contains(QStringLiteral("AI · 思考中")); }, 5000),
          "live line shows the thinking while the model is still working");
    check(logText(dialog).contains(QStringLiteral("先建底板再开孔")), "live line carries the latest reasoning");
    check(logText(dialog).contains(QStringLiteral("约 36 字\n    用户要一块 2×1×0.3 m 的底板。\n    两个孔对称布置")),
          "live thinking: one sentence per line");
    auto* prompt = dialog.findChild<QLabel*>(QStringLiteral("promptLabel"));
    check(prompt != nullptr && prompt->text().contains(QStringLiteral("思考中")), "prompt shows the phase: " + prompt->text().toStdString());
    shoot(dialog, QStringLiteral("ai_live_thinking.png"));
    check(waitUntil([&dialog]() { return !dialog.bench().aiAgent()->busy(); }), "agent finishes");
    // 服务端停顿 2.5 s 期间每秒更新一次用时。
    check(std::any_of(liveLines.begin(), liveLines.end(),
                      [](const QString& line) { return QRegularExpression(QStringLiteral("^思考中 [1-9]s")).match(line).hasMatch(); }),
          "elapsed time keeps ticking while waiting");

    const QString log = logText(dialog);
    check(!log.contains(QStringLiteral("AI · 思考中")) && !log.contains(QStringLiteral("AI · 编写命令")), "live line removed when done");
    check(log.contains(QStringLiteral("s：\n    用户要一块 2×1×0.3 m 的底板。\n    两个孔对称布置")),
          "thinking summary kept, one sentence per line");
    check(log.contains(QStringLiteral("甲1。\n    甲2。\n    ……（略去 3 句")) && log.contains(QStringLiteral("甲8。"))
              && !log.contains(QStringLiteral("甲4。")),
          "long thinking: first 2 and last 3 sentences, the rest counted");
    const qsizetype thoughtAt = log.indexOf(QStringLiteral("AI 思考 "));
    const qsizetype firstStepAt = log.indexOf(QStringLiteral("AI ▸ 1/4 长方体：已创建"));
    check(firstStepAt > thoughtAt, "steps are listed after the thinking, numbered: AI ▸ 1/4");
    check(log.contains(QStringLiteral("AI ▸ 4/4 差集：结果")), "last step numbered 4/4");
    check(log.indexOf(QStringLiteral("AI：底板已建好。")) > firstStepAt, "final reply after the steps");
    check(std::any_of(liveLines.begin(), liveLines.end(), [](const QString& line) { return line.isEmpty(); }), "live line cleared");
    check(dialog.bench().objects().size() == 1 && std::abs(totalSolidVolume(dialog) - kPlateVolume) < 1e-6, "plate built");
    check(prompt->text().contains(QStringLiteral("命令")), "prompt back to the command prompt");
    shoot(dialog, QStringLiteral("ai_live_done.png"));

    context = "full reasoning option";
    QAction* fullReasoning = dialog.findChild<QAction*>(QStringLiteral("aiFullReasoning"));
    check(fullReasoning != nullptr && !fullReasoning->isChecked(), "summary by default");
    fullReasoning->setChecked(true);
    dialog.bench().submitCommandLine(QStringLiteral("再说一下"));
    check(waitUntil([&dialog]() { return !dialog.bench().aiAgent()->busy(); }), "second instruction finishes");
    check(logText(dialog).contains(QStringLiteral("乙3。\n    乙4。\n    乙5。")) && !logText(dialog).contains(QStringLiteral("略去 3 句，AI 按钮菜单可显示完整思考过程）\n    乙")),
          "full reasoning shows every sentence");
    fullReasoning->setChecked(false);
}

void testCatalogAndReference() {
    context = "command catalog";
    const QJsonArray catalog = gt::geometry::GeometryWorkbench::commandCatalog();
    check(catalog.size() == 43,"catalog lists every command (" + std::to_string(catalog.size()) + ")");
    QJsonObject box;
    QJsonObject trim;
    for (const QJsonValue& value : catalog) {
        const QJsonObject command = value.toObject();
        if (command.value(QStringLiteral("key")).toString() == QStringLiteral("box")) box = command;
        if (command.value(QStringLiteral("key")).toString() == QStringLiteral("trim")) trim = command;
    }
    check(box.value(QStringLiteral("params")).toArray().size() == 5, "box has base/axis/lx/ly/h");
    check(box.value(QStringLiteral("params")).toArray().at(0).toObject().value(QStringLiteral("type")).toString() == QStringLiteral("point"),
          "box base is a point");
    check(!trim.value(QStringLiteral("ai")).toBool(true), "trim is not offered to the AI");

    const QString reference = gt::ai::solidCommandReference();
    check(reference.contains(QStringLiteral("- box 长方体")) && reference.contains(QStringLiteral("lx:len=2")), "reference: box line");
    check(reference.contains(QStringLiteral("- subtract")) && reference.contains(QStringLiteral("tools:objs<实体/轮廓>")), "reference: subtract");
    check(reference.contains(QStringLiteral("- region 面域")) && reference.contains(QStringLiteral("paths:objs<路径>")), "reference: region");
    check(reference.contains(QStringLiteral("mode:choice=0")) && reference.contains(QStringLiteral("1 环形阵列")), "reference: choices listed");
    check(!reference.contains(QStringLiteral("- trim")), "reference skips trim");
    check(reference.contains(QStringLiteral("sidePoint")), "slice explains sidePoint");
}

void testTools() {
    context = "solid tools";
    SolidModelingDialog dialog;
    dialog.show();
    gt::ai::ToolRegistry& tools = dialog.bench().aiAgent()->tools();
    for (const gt::ai::ToolSpec& spec : tools.specs()) {
        check(spec.name.startsWith(QStringLiteral("solid.")), "only modeller tools: " + spec.name.toStdString());
    }
    check(tools.specs().size() == 7, "seven modeller tools");

    const auto run = [&tools](const QJsonObject& parameters) {
        return tools.execute({QStringLiteral("solid.run"), parameters});
    };
    gt::ai::ToolResult result = run(plateBatch());
    check(result.ok, "plate batch: " + result.message.toStdString());
    const QJsonArray steps = result.data.value(QStringLiteral("steps")).toArray();
    check(steps.size() == 4, "four step results");
    const QJsonArray finalObjects = steps.at(3).toObject().value(QStringLiteral("results")).toArray();
    check(finalObjects.size() == 1 && finalObjects.at(0).toObject().value(QStringLiteral("kind")).toString() == QStringLiteral("solid"),
          "subtract result reported");
    check(dialog.bench().objects().size() == 1, "holes consumed by subtract");
    check(std::abs(totalSolidVolume(dialog) - kPlateVolume) < 1e-6, "plate volume with two holes");
    const int plateId = dialog.bench().objects().front().id;

    context = "undo grouping";
    check(dialog.bench().undo(), "undo the batch");
    check(dialog.bench().objects().empty(), "one undo removes the whole batch");
    check(dialog.bench().redo(), "redo the batch");
    check(dialog.bench().objects().size() == 1 && dialog.bench().objects().front().id == plateId, "redo restores the plate");

    context = "tool errors";
    result = run(parse(QStringLiteral(R"({"steps":[{"command":"box","params":{"radius":1}}]})")));
    check(!result.ok && result.message.contains(QStringLiteral("radius")) && result.message.contains(QStringLiteral("lx")),
          "unknown parameter names the valid ones: " + result.message.toStdString());
    result = run(parse(QStringLiteral(R"({"steps":[{"command":"extrude","params":{"h":1}}]})")));
    check(!result.ok && result.message.contains(QStringLiteral("profiles")), "missing object parameter");
    result = run(parse(QStringLiteral(R"({"steps":[{"command":"fillet","params":{"solids":"nowhere","r":0.1}}]})")));
    check(!result.ok && result.message.contains(QStringLiteral("nowhere")), "unknown reference");
    result = run(parse(QStringLiteral(R"({"steps":[{"command":"extrude","params":{"profiles":[%1],"h":1}}]})").arg(plateId)));
    check(!result.ok && result.message.contains(QStringLiteral("不符合")), "kind mismatch: " + result.message.toStdString());
    result = run(parse(QStringLiteral(R"({"steps":[{"command":"warp","params":{}}]})")));
    check(!result.ok && result.message.contains(QStringLiteral("warp")), "unknown command");
    result = run(parse(QStringLiteral(R"({"steps":[{"command":"trim","params":{}}]})")));
    check(!result.ok, "trim refused");
    result = tools.execute({QStringLiteral("solid.run"), parse(QStringLiteral(R"({"steps":"box"})"))});
    check(!result.ok && result.data.value(QStringLiteral("schema")).isObject(), "schema violation reported");
    check(dialog.bench().objects().size() == 1, "failed batches change nothing");

    context = "partial failure";
    result = run(parse(QStringLiteral(R"({"steps":[
        {"label":"ball","command":"sphere","params":{"base":[5,0,1],"r":0.5}},
        {"command":"sphere","params":{"r":-1}},
        {"command":"sphere","params":{"r":1}}]})")));
    check(!result.ok && result.data.value(QStringLiteral("failedStep")).toInt() == 2, "step 2 fails");
    check(result.message.contains(QStringLiteral("此前 1 步已执行")) && result.message.contains(QStringLiteral("其后 1 步未执行")),
          "message explains kept and skipped steps");
    check(dialog.bench().objects().size() == 2, "step 1 kept");
    result = tools.execute({QStringLiteral("solid.undo"), {}});
    check(result.ok && dialog.bench().objects().size() == 1, "solid.undo reverts the partial batch");

    context = "choices, names and transforms";
    result = run(parse(QStringLiteral(R"({"steps":[
        {"label":"post","command":"cylinder","params":{"base":[3,0,0],"r":0.1,"h":1}},
        {"label":"ring","command":"array","params":{"objects":"post","mode":"环形阵列","count":4,"center":[0,0,0],"axis":[0,0,1],"angle":360}},
        {"command":"move","params":{"objects":["post","ring"],"delta":[0,0,0.5]}}]})")));
    check(result.ok, "polar array by choice text: " + result.message.toStdString());
    check(dialog.bench().objects().size() == 5, "plate + 4 posts");
    const QString firstPostName = dialog.bench().objects().at(1).name;
    result = tools.execute({QStringLiteral("solid.select"), QJsonObject{{QStringLiteral("ids"), QJsonArray{firstPostName}}}});
    check(result.ok && dialog.bench().selectedObjectIds().size() == 1 && dialog.bench().selectedObjectIds().front() == dialog.bench().objects().at(1).id,
          "select by name");
    result = tools.execute({QStringLiteral("solid.list_objects"), {}});
    const QJsonArray listed = result.data.value(QStringLiteral("objects")).toArray();
    check(result.ok && listed.size() == 5, "list_objects lists all");
    check(std::abs(listed.at(1).toObject().value(QStringLiteral("bboxMin")).toArray().at(2).toDouble() - 0.5) < 1e-6,
          "moved posts start at z = 0.5");
    check(listed.at(1).toObject().value(QStringLiteral("selected")).toBool(), "selection flagged");
    check(tools.execute({QStringLiteral("solid.view"), QJsonObject{{QStringLiteral("preset"), QStringLiteral("top")}}}).ok, "view top");
    check(!tools.execute({QStringLiteral("solid.view"), QJsonObject{{QStringLiteral("preset"), QStringLiteral("bogus")}}}).ok,
          "unknown view rejected");

    context = "workspace context";
    const QString workspace = gt::ai::solidWorkspaceContext(dialog.bench());
    check(workspace.contains(QStringLiteral("共 5 个对象")) && workspace.contains(QStringLiteral("体积"))
              && workspace.contains(QStringLiteral("〔已选〕")),
          "context lists objects, volumes and selection");
    shoot(dialog, QStringLiteral("ai_tools_dialog.png"));
}

void testCommandLineRouting() {
    context = "command line routing";
    SolidModelingDialog dialog;
    dialog.show();
    // 连接不可用：交给 AI 的输入只记录指令与错误，不发请求。
    dialog.bench().setAiConnectionProvider([]() {
        return gt::ai::ConnectionConfig{QStringLiteral("ftp://example.invalid"), QStringLiteral("k"), QStringLiteral("m"), true};
    });
    dialog.bench().submitCommandLine(QStringLiteral("建一个带孔的底板"));
    QString log = logText(dialog);
    check(log.contains(QStringLiteral("AI 指令 › 建一个带孔的底板")), "Chinese text goes to the AI");
    check(log.contains(QStringLiteral("https")) && !log.contains(QStringLiteral("未知命令")), "connection problem reported, not unknown command");
    check(!dialog.bench().aiAgent()->busy(), "nothing pending");

    dialog.bench().submitCommandLine(QStringLiteral("长方体"));
    check(dialog.bench().sessionActive() && dialog.bench().currentCommand() == QStringLiteral("box"), "command title still starts the command");
    dialog.bench().submitCommandLine(QStringLiteral("1,2,0"));
    check(dialog.bench().sessionActive(), "coordinates are session input");
    dialog.bench().submitCommandLine(QStringLiteral("改成圆柱体"));
    check(!dialog.bench().sessionActive(), "natural language ends the running command");
    check(logText(dialog).contains(QStringLiteral("AI 指令 › 改成圆柱体")), "and goes to the AI");

    dialog.bench().submitCommandLine(QStringLiteral("make a small box please"));
    check(logText(dialog).contains(QStringLiteral("AI 指令 › make a small box please")), "English sentence goes to the AI");
    dialog.bench().submitCommandLine(QStringLiteral("foo"));
    check(logText(dialog).contains(QStringLiteral("未知命令“foo”")), "single unknown word stays an unknown command");
    dialog.bench().submitCommandLine(QStringLiteral("? BOX"));
    check(logText(dialog).contains(QStringLiteral("AI 指令 › BOX")) && !dialog.bench().sessionActive(), "? prefix forces the AI");

    dialog.bench().submitCommandLine(QStringLiteral("AI"));
    check(dialog.bench().aiMode(), "AI toggles AI mode");
    dialog.bench().submitCommandLine(QStringLiteral("CYL"));
    check(!dialog.bench().sessionActive() && logText(dialog).contains(QStringLiteral("AI 指令 › CYL")), "AI mode sends commands to the AI");
    dialog.bench().setAiMode(false);
    dialog.bench().submitCommandLine(QStringLiteral("CYL"));
    check(dialog.bench().sessionActive(), "AI mode off: commands start again");
    dialog.bench().cancelSession();
    auto* aiButton = dialog.findChild<QToolButton*>(QStringLiteral("aiButton"));
    check(aiButton != nullptr && aiButton->menu() != nullptr, "AI button with menu");
    shoot(dialog, QStringLiteral("ai_routing_dialog.png"));
}

void testNativeChatLoop() {
    context = "agent loop (chat completions, native tools)";
    MockLlmServer server([](int index, const QJsonObject&) {
        if (index == 0) {
            return chatToolCall(QStringLiteral("call_1"), QStringLiteral("solid__run"), plateBatch(),
                                QStringLiteral("先建底板，再用两个圆柱开孔。"));
        }
        return chatText(QStringLiteral("已建好 2×1×0.3 m 的底板并开了两个直径 0.2 m 的孔。"));
    });
    SolidModelingDialog dialog;
    dialog.show();
    dialog.bench().setAiConnectionProvider([&server]() {
        return gt::ai::ConnectionConfig{server.endpoint(QStringLiteral("/v1/chat/completions")), QStringLiteral("test-key"),
                                        QStringLiteral("test-model"), true};
    });
    dialog.bench().submitCommandLine(QStringLiteral("建一块 2×1×0.3 m 的底板，开两个孔"));
    check(dialog.bench().aiAgent()->busy(), "agent busy after the instruction");
    check(waitUntil([&dialog]() { return !dialog.bench().aiAgent()->busy(); }), "agent finishes");
    check(server.requests.size() == 2, "two model rounds");
    check(dialog.bench().objects().size() == 1 && std::abs(totalSolidVolume(dialog) - kPlateVolume) < 1e-6, "plate built by the AI");
    const QString log = logText(dialog);
    check(log.contains(QStringLiteral("AI：先建底板")) && log.contains(QStringLiteral("AI：已建好 2×1×0.3 m")), "replies shown in history");
    check(log.contains(QStringLiteral("差集：结果")), "commands logged like interactive ones");

    const QJsonObject first = server.requests.front();
    check(server.paths.front().contains(QStringLiteral("/v1/chat/completions")), "posted to the chat endpoint");
    check(first.value(QStringLiteral("model")).toString() == QStringLiteral("test-model") && first.value(QStringLiteral("stream")).toBool(),
          "model and streaming");
    QStringList toolNames;
    for (const QJsonValue& tool : first.value(QStringLiteral("tools")).toArray()) {
        toolNames << tool.toObject().value(QStringLiteral("function")).toObject().value(QStringLiteral("name")).toString();
    }
    check(toolNames.size() == 7 && toolNames.contains(QStringLiteral("solid__run"))
              && toolNames.contains(QStringLiteral("solid__read_structure")),
          "native tool definitions");
    for (const QString& name : toolNames) {
        check(name.startsWith(QStringLiteral("solid__")), "isolated tool list: " + name.toStdString());
    }
    const QJsonArray messages = first.value(QStringLiteral("messages")).toArray();
    const QString system = messages.first().toObject().value(QStringLiteral("content")).toString();
    check(system.contains(QStringLiteral("“几何”工作区内置的建模 AI")) && system.contains(QStringLiteral("- box 长方体")), "modelling system prompt");
    check(system.contains(QStringLiteral("主界面")), "prompt sends other tasks to the main AI");
    const QString lastUser = messages.last().toObject().value(QStringLiteral("content")).toString();
    check(lastUser.contains(QStringLiteral("建一块 2×1×0.3 m 的底板")) && lastUser.contains(QStringLiteral("工作区现状：空")),
          "instruction + workspace context");

    const QJsonArray second = server.requests.at(1).value(QStringLiteral("messages")).toArray();
    bool toolResult = false;
    bool assistantCall = false;
    for (const QJsonValue& value : second) {
        const QJsonObject message = value.toObject();
        if (message.value(QStringLiteral("role")).toString() == QStringLiteral("assistant")
            && message.value(QStringLiteral("tool_calls")).toArray().size() == 1) {
            assistantCall = true;
        }
        if (message.value(QStringLiteral("role")).toString() == QStringLiteral("tool")
            && message.value(QStringLiteral("tool_call_id")).toString() == QStringLiteral("call_1")
            && message.value(QStringLiteral("content")).toString().contains(QStringLiteral("\"ok\":true"))) {
            toolResult = true;
        }
    }
    check(assistantCall && toolResult, "second round carries the call and its result");
    check(second.last().toObject().value(QStringLiteral("content")).toString().contains(QStringLiteral("共 1 个对象")),
          "second round sees the new workspace");

    context = "conversation memory";
    const std::size_t before = server.requests.size();
    dialog.bench().submitCommandLine(QStringLiteral("把底板加厚一点"));
    check(waitUntil([&dialog]() { return !dialog.bench().aiAgent()->busy(); }), "second instruction finishes");
    check(server.requests.size() == before + 1, "answered with text only");
    bool remembers = false;
    for (const QJsonValue& value : server.requests.at(before).value(QStringLiteral("messages")).toArray()) {
        remembers = remembers || value.toObject().value(QStringLiteral("content")).toString().contains(QStringLiteral("建一块 2×1×0.3 m"));
    }
    check(remembers, "follow-up request keeps the earlier conversation");
    dialog.bench().aiAgent()->clearConversation();
    check(dialog.bench().aiAgent()->transcript().isEmpty(), "new conversation clears memory");
    check(dialog.bench().undo() && dialog.bench().objects().empty(), "the AI batch is one undo step");
    shoot(dialog, QStringLiteral("ai_native_loop_dialog.png"));
}

void testTextProtocolLoop() {
    context = "agent loop (text protocol)";
    MockLlmServer server([](int index, const QJsonObject&) {
        if (index == 0) {
            return chatText(QStringLiteral(
                R"(<think>半径 0.5 m，球心放在 z=1。</think>{"reply":"建一个球。","toolCalls":[{"tool":"solid.run","parameters":{"steps":[{"command":"sphere","params":{"base":[0,0,1],"r":0.5}}]}}],"final":false})"));
        }
        return chatText(QStringLiteral(R"({"reply":"完成：半径 0.5 m 的球。","toolCalls":[],"final":true})"));
    });
    SolidModelingDialog dialog;
    dialog.bench().setAiConnectionProvider([&server]() {
        return gt::ai::ConnectionConfig{server.endpoint(QStringLiteral("/v1/chat/completions")), QStringLiteral("test-key"),
                                        QStringLiteral("test-model"), false};
    });
    dialog.bench().submitCommandLine(QStringLiteral("建一个半径 0.5 m 的球"));
    check(waitUntil([&dialog]() { return !dialog.bench().aiAgent()->busy(); }), "agent finishes");
    check(server.requests.size() == 2, "two rounds");
    check(!server.requests.front().contains(QStringLiteral("tools")), "no native tool definitions");
    const QString system = server.requests.front().value(QStringLiteral("messages")).toArray().first().toObject()
                               .value(QStringLiteral("content")).toString();
    check(system.contains(QStringLiteral("- solid.run:")) && system.contains(QStringLiteral("toolCalls")), "envelope format and tools in prompt");
    check(dialog.bench().objects().size() == 1 && std::abs(totalSolidVolume(dialog) - 4.0 / 3.0 * std::numbers::pi * 0.125) < 1e-3,
          "sphere created");
    bool resultFed = false;
    for (const QJsonValue& value : server.requests.at(1).value(QStringLiteral("messages")).toArray()) {
        resultFed = resultFed || value.toObject().value(QStringLiteral("content")).toString().contains(QStringLiteral("工具结果："));
    }
    check(resultFed, "tool result fed back as text");
    check(logText(dialog).contains(QStringLiteral("AI：完成：半径 0.5 m 的球。")), "final reply shown");
    check(logText(dialog).contains(QStringLiteral("AI 思考 ")) && logText(dialog).contains(QStringLiteral("球心放在 z=1")),
          "<think> text shown as thinking");
    for (const QJsonValue& value : server.requests.at(1).value(QStringLiteral("messages")).toArray()) {
        check(!value.toObject().value(QStringLiteral("content")).toString().contains(QStringLiteral("<think>")),
              "think text not sent back in the history");
    }
}

void testResponsesLoop() {
    context = "agent loop (responses API)";
    const QJsonObject arguments = parse(QStringLiteral(R"({"steps":[{"command":"rect","params":{"w":1,"h":0.5}},
                                                                       {"command":"cone","params":{"r1":0.5,"r2":0,"h":1}}]})"));
    const QString argumentText = QString::fromUtf8(QJsonDocument(arguments).toJson(QJsonDocument::Compact));
    MockLlmServer server([&argumentText](int index, const QJsonObject&) {
        if (index == 0) {
            const QJsonObject call{{QStringLiteral("type"), QStringLiteral("function_call")}, {QStringLiteral("call_id"), QStringLiteral("fc_1")},
                                   {QStringLiteral("name"), QStringLiteral("solid__run")}, {QStringLiteral("arguments"), argumentText}};
            const QJsonObject itemDone{{QStringLiteral("type"), QStringLiteral("response.output_item.done")}, {QStringLiteral("item"), call}};
            const QJsonObject completed{{QStringLiteral("type"), QStringLiteral("response.completed")},
                                        {QStringLiteral("response"), QJsonObject{{QStringLiteral("status"), QStringLiteral("completed")},
                                                                                 {QStringLiteral("output"), QJsonArray{call}}}}};
            return sse(std::vector<QJsonObject>{itemDone, completed}, false);
        }
        const QJsonObject message{{QStringLiteral("type"), QStringLiteral("message")},
                                  {QStringLiteral("content"), QJsonArray{QJsonObject{{QStringLiteral("type"), QStringLiteral("output_text")},
                                                                                     {QStringLiteral("text"), QStringLiteral("完成。")}}}}};
        const QJsonObject delta{{QStringLiteral("type"), QStringLiteral("response.output_text.delta")}, {QStringLiteral("delta"), QStringLiteral("完成。")}};
        const QJsonObject completed{{QStringLiteral("type"), QStringLiteral("response.completed")},
                                    {QStringLiteral("response"), QJsonObject{{QStringLiteral("status"), QStringLiteral("completed")},
                                                                             {QStringLiteral("output"), QJsonArray{message}}}}};
        return sse(std::vector<QJsonObject>{delta, completed}, false);
    });
    SolidModelingDialog dialog;
    dialog.bench().setAiConnectionProvider([&server]() {
        return gt::ai::ConnectionConfig{server.endpoint(QStringLiteral("/v1/responses")), QStringLiteral("test-key"),
                                        QStringLiteral("test-model"), true};
    });
    dialog.bench().submitCommandLine(QStringLiteral("画一个矩形和一个圆锥"));
    check(waitUntil([&dialog]() { return !dialog.bench().aiAgent()->busy(); }), "agent finishes");
    check(server.requests.size() == 2 && server.requests.front().contains(QStringLiteral("input")), "responses payload");
    check(server.requests.front().value(QStringLiteral("tools")).toArray().at(0).toObject().value(QStringLiteral("name")).toString()
              .startsWith(QStringLiteral("solid__")),
          "responses tool format");
    bool output = false;
    for (const QJsonValue& value : server.requests.at(1).value(QStringLiteral("input")).toArray()) {
        const QJsonObject item = value.toObject();
        output = output || (item.value(QStringLiteral("type")).toString() == QStringLiteral("function_call_output")
                            && item.value(QStringLiteral("call_id")).toString() == QStringLiteral("fc_1"));
    }
    check(output, "function_call_output returned");
    check(dialog.bench().objects().size() == 2, "rect and cone created");
    check(logText(dialog).contains(QStringLiteral("AI：完成。")), "final reply shown");
}

void testStop() {
    context = "stop";
    MockLlmServer server([](int, const QJsonObject&) { return QByteArray(); });
    server.hang = true;
    SolidModelingDialog dialog;
    dialog.show();
    dialog.bench().setAiConnectionProvider([&server]() {
        return gt::ai::ConnectionConfig{server.endpoint(QStringLiteral("/v1/chat/completions")), QStringLiteral("test-key"),
                                        QStringLiteral("test-model"), true};
    });
    dialog.bench().submitCommandLine(QStringLiteral("建一个很复杂的模型"));
    check(waitUntil([&server]() { return !server.requests.empty(); }), "request reached the server");
    auto* stopButton = dialog.findChild<QToolButton*>(QStringLiteral("aiStopButton"));
    check(dialog.bench().aiAgent()->busy() && stopButton != nullptr && stopButton->isVisible(), "stop button shown while busy");
    shoot(dialog, QStringLiteral("ai_busy_dialog.png"));
    dialog.bench().submitCommandLine(QStringLiteral("再建一个"));
    check(logText(dialog).contains(QStringLiteral("正在执行上一条指令")), "second instruction refused while busy");
    stopButton->click();
    check(waitUntil([&dialog]() { return !dialog.bench().aiAgent()->busy(); }, 3000), "stop ends the run");
    check(logText(dialog).contains(QStringLiteral("已停止 AI 执行")) && !stopButton->isVisible(), "stop reported");
    check(dialog.bench().objects().empty(), "nothing executed");
}

gt::ai::StructureView structureView(SolidModelingDialog& dialog, const QSet<int>& selectedBeams) {
    gt::ai::StructureView view;
    view.model = &dialog.model();
    view.selectedBeamElementIds = selectedBeams;
    return view;
}

void testStructureRead() {
    context = "structure read";
    SolidModelingDialog dialog;
    dialog.show();
    gt::ai::ToolRegistry& tools = dialog.bench().aiAgent()->tools();
    const auto read = [&tools](const QString& json) { return tools.execute({QStringLiteral("solid.read_structure"), parse(json)}); };
    gt::ai::ToolResult result = read(QStringLiteral("{}"));
    check(!result.ok && result.message.contains(QStringLiteral("不可用")), "no provider: structure unavailable");

    buildStructure(dialog.model());
    QSet<int> selectedBeams{1};
    dialog.bench().setStructureProvider([&dialog, &selectedBeams]() { return structureView(dialog, selectedBeams); });

    result = read(QStringLiteral("{}"));
    QJsonArray elements = result.data.value(QStringLiteral("elements")).toArray();
    check(result.ok && elements.size() == 4 && itemNamed(elements, QStringLiteral("M1")).isEmpty(),
          "default lists cables, struts and beams, not membranes: " + result.message.toStdString());
    const QJsonObject b1 = itemNamed(elements, QStringLiteral("B1"));
    check(b1.value(QStringLiteral("type")).toString() == QStringLiteral("beam") && b1.value(QStringLiteral("id")).toInt() == 1,
          "B1 is beam #1");
    check(vectorIs(b1.value(QStringLiteral("start")), 0, 0, 0) && vectorIs(b1.value(QStringLiteral("end")), 4, 0, 0)
              && std::abs(b1.value(QStringLiteral("length")).toDouble() - 4.0) < 1e-9
              && vectorIs(b1.value(QStringLiteral("direction")), 1, 0, 0) && vectorIs(b1.value(QStringLiteral("midpoint")), 2, 0, 0),
          "B1 end points, length, direction, midpoint");
    check(b1.value(QStringLiteral("nodes")).toArray() == QJsonArray({QStringLiteral("N1"), QStringLiteral("N2")}), "B1 end node names");
    const QJsonObject b1Section = b1.value(QStringLiteral("section")).toObject();
    check(b1Section.value(QStringLiteral("shape")).toString() == QStringLiteral("circular")
              && std::abs(b1Section.value(QStringLiteral("outerDiameter")).toDouble() - 0.1) < 1e-9
              && std::abs(b1Section.value(QStringLiteral("innerDiameter")).toDouble() - 0.08) < 1e-9
              && b1Section.value(QStringLiteral("name")).toString() == QStringLiteral("P100x10"),
          "B1 tube section");
    check(b1.value(QStringLiteral("selected")).toBool(), "B1 flagged as selected in the structure tab");
    const QJsonObject b2 = itemNamed(elements, QStringLiteral("B2"));
    const QJsonObject b2Section = b2.value(QStringLiteral("section")).toObject();
    check(b2Section.value(QStringLiteral("shape")).toString() == QStringLiteral("rectangular")
              && std::abs(b2Section.value(QStringLiteral("width")).toDouble() - 0.2) < 1e-9
              && std::abs(b2Section.value(QStringLiteral("height")).toDouble() - 0.3) < 1e-9,
          "B2 rectangular section");
    check(vectorIs(b2.value(QStringLiteral("direction")), 0, 0, -1) && vectorIs(b2.value(QStringLiteral("localY")), 1, 0, 0)
              && vectorIs(b2.value(QStringLiteral("localZ")), 0, -1, 0),
          "B2 local axes follow the solver convention");
    check(!b2.contains(QStringLiteral("selected")), "B2 not selected");
    const QJsonObject c1 = itemNamed(elements, QStringLiteral("C1"));
    check(c1.value(QStringLiteral("type")).toString() == QStringLiteral("cable")
              && std::abs(c1.value(QStringLiteral("section")).toObject().value(QStringLiteral("outerDiameter")).toDouble() - 0.02) < 1e-9,
          "cable nominal diameter");
    const QJsonObject s1 = itemNamed(elements, QStringLiteral("S1"));
    const QJsonObject s1Section = s1.value(QStringLiteral("section")).toObject();
    check(s1.value(QStringLiteral("type")).toString() == QStringLiteral("strut") && s1Section.value(QStringLiteral("fromArea")).toBool()
              && std::abs(s1Section.value(QStringLiteral("outerDiameter")).toDouble() - std::sqrt(4.0e-3 / std::numbers::pi)) < 1e-6
              && std::abs(s1.value(QStringLiteral("length")).toDouble() - 5.0) < 1e-9,
          "strut without a section: equivalent diameter from the area");

    result = read(QStringLiteral(R"({"selected":true})"));
    elements = result.data.value(QStringLiteral("elements")).toArray();
    check(result.ok && elements.size() == 1 && elements.at(0).toObject().value(QStringLiteral("name")).toString() == QStringLiteral("B1"),
          "selected=true returns the structure-tab selection");
    result = read(QStringLiteral(R"({"names":["c1"]})"));
    elements = result.data.value(QStringLiteral("elements")).toArray();
    check(elements.size() == 1 && elements.at(0).toObject().value(QStringLiteral("name")).toString() == QStringLiteral("C1"),
          "names match case-insensitively");
    result = read(QStringLiteral(R"({"ids":[1],"types":["beam"]})"));
    check(result.data.value(QStringLiteral("elements")).toArray().size() == 1, "ids with types pick one beam");
    result = read(QStringLiteral(R"({"ids":[1]})"));
    elements = result.data.value(QStringLiteral("elements")).toArray();
    check(elements.size() == 2 && !itemNamed(elements, QStringLiteral("C1")).isEmpty() && !itemNamed(elements, QStringLiteral("B1")).isEmpty(),
          "ids without types: line element #1 and beam #1");
    result = read(QStringLiteral(R"({"types":["membrane"]})"));
    const QJsonObject m1 = result.data.value(QStringLiteral("elements")).toArray().at(0).toObject();
    check(m1.value(QStringLiteral("name")).toString() == QStringLiteral("M1") && std::abs(m1.value(QStringLiteral("area")).toDouble() - 6.0) < 1e-9
              && vectorIs(m1.value(QStringLiteral("normal")), 0, -1, 0) && m1.value(QStringLiteral("points")).toArray().size() == 3
              && std::abs(m1.value(QStringLiteral("thickness")).toDouble() - 0.001) < 1e-12,
          "membrane corners, area, normal, thickness");
    result = read(QStringLiteral(R"({"near":{"point":[2,0.05,3],"radius":0.1}})"));
    elements = result.data.value(QStringLiteral("elements")).toArray();
    check(elements.size() == 1 && elements.at(0).toObject().value(QStringLiteral("name")).toString() == QStringLiteral("C1")
              && std::abs(elements.at(0).toObject().value(QStringLiteral("distance")).toDouble() - 0.05) < 1e-9,
          "near: closest members with their distance");
    result = read(QStringLiteral(R"({"box":{"min":[3.9,-1,-1],"max":[4.1,1,1]}})"));
    elements = result.data.value(QStringLiteral("elements")).toArray();
    check(elements.size() == 1 && elements.at(0).toObject().value(QStringLiteral("name")).toString() == QStringLiteral("B1"),
          "box: members crossing the box");

    result = read(QStringLiteral(R"({"items":"nodes","names":["N2"]})"));
    const QJsonArray nodes = result.data.value(QStringLiteral("nodes")).toArray();
    check(nodes.size() == 1 && vectorIs(nodes.at(0).toObject().value(QStringLiteral("point")), 4, 0, 0)
              && nodes.at(0).toObject().value(QStringLiteral("elements")).toInt() == 2 && !result.data.contains(QStringLiteral("elements")),
          "node by name: point and connected element count");
    result = read(QStringLiteral(R"({"items":"nodes","near":{"point":[0,0,0],"radius":0.5}})"));
    check(result.data.value(QStringLiteral("nodes")).toArray().size() == 1, "nodes near a point");
    result = read(QStringLiteral(R"({"items":"bodies"})"));
    const QJsonObject block = result.data.value(QStringLiteral("bodies")).toArray().at(0).toObject();
    check(block.value(QStringLiteral("name")).toString() == QStringLiteral("Block")
              && std::abs(block.value(QStringLiteral("bboxMin")).toArray().at(0).toDouble() - 9.5) < 1e-5
              && std::abs(block.value(QStringLiteral("bboxMax")).toArray().at(0).toDouble() - 10.5) < 1e-5
              && !block.contains(QStringLiteral("geometryObjects")),
          "rigid body bounding box");
    result = read(QStringLiteral(R"({"limit":1})"));
    check(result.ok && result.data.value(QStringLiteral("elements")).toArray().size() == 1
              && result.data.value(QStringLiteral("matchedElements")).toInt() == 4 && result.data.value(QStringLiteral("truncated")).toBool()
              && result.message.contains(QStringLiteral("limit")),
          "limit truncates and says so");
    result = read(QStringLiteral(R"({"near":{"point":[0,0],"radius":1}})"));
    check(!result.ok, "bad near point rejected");
    result = read(QStringLiteral(R"({"items":"loads"})"));
    check(!result.ok, "unknown item kind rejected");
    selectedBeams.clear();
    result = read(QStringLiteral(R"({"selected":true})"));
    check(result.ok && result.data.value(QStringLiteral("elements")).toArray().isEmpty() && result.message.contains(QStringLiteral("没有选中")),
          "nothing selected: says so");
    check(dialog.model().elements().size() == 3 && dialog.model().beamElements().size() == 2
              && dialog.model().findSubnode(102)->preciseLocalCoord.x() == 4.0,
          "reading leaves the structural model untouched");

    selectedBeams = {1};
    const QString workspace = gt::ai::solidWorkspaceContext(dialog.bench());
    check(workspace.contains(QStringLiteral("结构模型（只读")) && workspace.contains(QStringLiteral("节点 4"))
              && workspace.contains(QStringLiteral("索 1")) && workspace.contains(QStringLiteral("杆 1"))
              && workspace.contains(QStringLiteral("梁 2")) && workspace.contains(QStringLiteral("膜 1"))
              && workspace.contains(QStringLiteral("刚体 1")),
          "context summarises the structural model: " + workspace.toStdString());
    check(workspace.contains(QStringLiteral("结构页签中已选 1 个：梁 B1")), "context names the structure-tab selection");
}

void testStructureSleeveLoop() {
    context = "agent loop (read structure, then build)";
    MockLlmServer server([](int index, const QJsonObject&) {
        if (index == 0) {
            return chatToolCall(QStringLiteral("call_1"), QStringLiteral("solid__read_structure"), parse(QStringLiteral(R"({"selected":true})")),
                                QStringLiteral("先读取所选梁的位置和截面。"));
        }
        if (index == 1) {
            return chatToolCall(QStringLiteral("call_2"), QStringLiteral("solid__run"),
                                parse(QStringLiteral(R"({"steps":[{"label":"sleeve","command":"tube",
                                    "params":{"base":[1.5,0,0],"axis":[1,0,0],"ro":0.07,"ri":0.052,"h":1}}]})")),
                                QStringLiteral("沿梁中部做套筒。"));
        }
        return chatText(QStringLiteral("已沿梁 B1 中部做了长 1 m 的套筒。"));
    });
    SolidModelingDialog dialog;
    dialog.show();
    buildStructure(dialog.model());
    dialog.bench().setStructureProvider([&dialog]() { return structureView(dialog, {1}); });
    dialog.bench().setAiConnectionProvider([&server]() {
        return gt::ai::ConnectionConfig{server.endpoint(QStringLiteral("/v1/chat/completions")), QStringLiteral("test-key"),
                                        QStringLiteral("test-model"), true};
    });
    dialog.bench().submitCommandLine(QStringLiteral("沿这根梁做个套筒"));
    check(waitUntil([&dialog]() { return !dialog.bench().aiAgent()->busy(); }), "agent finishes");
    check(server.requests.size() == 3, "three model rounds");

    const QJsonArray firstMessages = server.requests.front().value(QStringLiteral("messages")).toArray();
    const QString system = firstMessages.first().toObject().value(QStringLiteral("content")).toString();
    check(system.contains(QStringLiteral("solid.read_structure")) && system.contains(QStringLiteral("只读"))
              && system.contains(QStringLiteral("不能修改结构模型")),
          "system prompt: structure is read-only");
    const QString tail = firstMessages.last().toObject().value(QStringLiteral("content")).toString();
    check(tail.contains(QStringLiteral("结构页签中已选 1 个：梁 B1")), "selection reaches the model in the context");

    QString toolResult;
    for (const QJsonValue& value : server.requests.at(1).value(QStringLiteral("messages")).toArray()) {
        if (value.toObject().value(QStringLiteral("role")).toString() == QStringLiteral("tool")) {
            toolResult = value.toObject().value(QStringLiteral("content")).toString();
        }
    }
    check(toolResult.contains(QStringLiteral("\"name\":\"B1\"")) && toolResult.contains(QStringLiteral("\"start\":[0,0,0]"))
              && toolResult.contains(QStringLiteral("\"outerDiameter\":0.1")),
          "beam coordinates and section sent back to the model: " + toolResult.left(300).toStdString());
    check(dialog.bench().objects().size() == 1
              && std::abs(totalSolidVolume(dialog) - std::numbers::pi * (0.07 * 0.07 - 0.052 * 0.052)) < 1e-6,
          "sleeve built");
    check(logText(dialog).contains(QStringLiteral("▸ 读取结构模型：")), "read logged in the command history");
    check(dialog.model().beamElements().size() == 2 && dialog.model().elements().size() == 3, "structural model untouched");
}

} // namespace

int main(int argc, char** argv) {
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(format);
    std::cout << std::unitbuf;
    QApplication app(argc, argv);
    QApplication::setFont(QFont(QStringLiteral("Microsoft YaHei"), 9));
    if (argc > 1) {
        shotDir = QString::fromLocal8Bit(argv[1]);
        QDir().mkpath(shotDir);
    }
    try {
        testProgressHelpers();
        testCatalogAndReference();
        testTools();
        testStructureRead();
        testCommandLineRouting();
        testNativeChatLoop();
        testStructureSleeveLoop();
        testLiveProgress();
        testTextProtocolLoop();
        testResponsesLoop();
        testStop();
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        return 1;
    }
    std::cout << "SolidModelingAiTests passed " << checks << " checks\n";
    return 0;
}
