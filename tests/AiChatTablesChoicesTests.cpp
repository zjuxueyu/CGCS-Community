// AI 对话框：Markdown 管道表格画成真正的表格（对齐、数值列右对齐、粗体、对象链接），
// 非表格的竖线保持原文；agent.ask_user 带选项时输入框上方出现可点选项，单选点击即回答，
// 多选点选后“确定”，也可以只输入序号；回答后选项消失，任务以该回答继续。构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/AiChatTablesChoicesTests.cpp
//          --work-dir build/ai-chat-tables-choices-tests
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDir>
#include <QDockWidget>
#include <QEventLoop>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QTextEdit>
#include <QTimer>

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(ChatMessage, void (MainWindow::*)(const QString&, const QString&), MainWindow::appendAiChatMessage)
ACCESS(Conversation, QTextEdit* MainWindow::*, MainWindow::aiConversationEdit_)
ACCESS(InputEdit, QPlainTextEdit* MainWindow::*, MainWindow::aiInputEdit_)
ACCESS(ChoicePanel, QWidget* MainWindow::*, MainWindow::aiChoicePanel_)
ACCESS(BuildDock, void (MainWindow::*)(), MainWindow::buildAiDockWindow)
ACCESS(Dock, QDockWidget* MainWindow::*, MainWindow::aiDock_)
ACCESS(UrlEdit, QLineEdit* MainWindow::*, MainWindow::aiUrlEdit_)
ACCESS(KeyEdit, QLineEdit* MainWindow::*, MainWindow::aiApiKeyEdit_)
ACCESS(AgentTaskMember, gt::ai::AgentTask MainWindow::*, MainWindow::aiAgentTask_)
ACCESS(PendingTurn, gt::ai::NativeTurn MainWindow::*, MainWindow::aiPendingNativeTurn_)
ACCESS(HandleEnvelope, bool (MainWindow::*)(const QString&, int, const QStringList&), MainWindow::handleAiToolEnvelope)
ACCESS(BodyHtml, QString (*)(const QString&), MainWindow::aiChatMessageBodyHtml)
#undef ACCESS

int checks = 0;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

void drainEvents(int ms) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

void click(QWidget* widget) {
    const QPointF center(widget->width() * 0.5, widget->height() * 0.5);
    QMouseEvent press(QEvent::MouseButtonPress, center, widget->mapToGlobal(center), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent release(QEvent::MouseButtonRelease, center, widget->mapToGlobal(center), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(widget, &press);
    QApplication::sendEvent(widget, &release);
}

QString gShotsDir;

void shoot(MainWindow& window, const QString& name) {
    if (gShotsDir.isEmpty()) {
        return;
    }
    drainEvents(120);
    if (QDockWidget* dock = window.*member(Dock{})) {
        dock->grab().save(QDir(gShotsDir).filePath(name));
    }
}

void checkTables(MainWindow& window) {
    const auto body = member(BodyHtml{});
    const QString table = body(QStringLiteral(
        "最大的几根索：\n"
        "| 构件 | 轴力 (kN) | 状态 |\n"
        "|---|---|:---:|\n"
        "| 索 #12 | 85.3 | **最大** |\n"
        "| 索 #7 | 61.0 | 正常 |\n"
        "| 索 #3 | -4.2 | 受压 |\n"
        "以上为第 2 步结果。"));
    check(table.count(QStringLiteral("<table")) == 1 && table.count(QStringLiteral("<tr")) == 4 && table.count(QStringLiteral("<th")) == 3,
          "a pipe table becomes one table with a header and three rows");
    check(table.contains(QStringLiteral("cgcs:item/lineElement/12")) && table.contains(QStringLiteral("<b>最大</b>")),
          "cells keep object links and bold text");
    check(table.contains(QStringLiteral("<td align=\"right\">85.3</td>")) && table.contains(QStringLiteral("<td align=\"center\">受压</td>")),
          "the numeric column is right-aligned and :---: centres its column");
    check(!table.contains(QStringLiteral("|---")) && table.startsWith(QStringLiteral("最大的几根索："))
              && table.endsWith(QStringLiteral("以上为第 2 步结果。")),
          "the delimiter row disappears and the text around the table stays");

    const QString notTable = body(QStringLiteral("A | B 两种方案\n第二行"));
    check(!notTable.contains(QStringLiteral("<table")) && notTable.contains(QStringLiteral("A | B 两种方案<br>第二行")),
          "a line with a bar but no delimiter row stays text");
    const QString ragged = body(QStringLiteral("a | b\n--- | ---\n1 | 2 | 3\n4"));
    check(ragged.contains(QStringLiteral("<table")) && ragged.count(QStringLiteral("<td")) == 2 && ragged.endsWith(QStringLiteral("4")),
          "a table without outer bars is recognised, extra cells are dropped and the table ends at a line without bars");

    (window.*member(ChatMessage{}))(QStringLiteral("AI"),
                                    QStringLiteral("| 节点 | 位移 (mm) |\n|---|---:|\n| 节点 #5 | 12.0 |"));
    QTextEdit* conversation = window.*member(Conversation{});
    check(conversation->toHtml().contains(QStringLiteral("<table")) && !conversation->toPlainText().contains(QStringLiteral("|---")),
          "the chat shows the AI's table as a table");
    (window.*member(ChatMessage{}))(QStringLiteral("AI"),
                                    QStringLiteral("最大拉力的 4 根索（第 2 步）：\n"
                                                   "| 构件 | 轴力 (kN) | 应力比 | 备注 |\n"
                                                   "|---|---|---|---|\n"
                                                   "| 索 #12 | 85.3 | 0.62 | **最大** |\n"
                                                   "| 索 #7 | 61.0 | 0.44 | 正常 |\n"
                                                   "| 索 #19 | 58.4 | 0.42 | 正常 |\n"
                                                   "| 索 #3 | -4.2 | - | 受压，建议检查预应力 |\n"
                                                   "其余索力均小于 50 kN。"));
    shoot(window, QStringLiteral("chat-table.png"));
}

void ask(MainWindow& window, const QJsonObject& arguments) {
    gt::ai::NativeTurn turn;
    turn.valid = true;
    turn.calls.push_back({QStringLiteral("call_ask"), QStringLiteral("agent__ask_user"),
                          QString::fromUtf8(QJsonDocument(arguments).toJson(QJsonDocument::Compact))});
    window.*member(PendingTurn{}) = turn;
    (window.*member(HandleEnvelope{}))(QString(), 1, {QStringLiteral("modelling")});
    drainEvents(50);
}

void checkChoices(MainWindow& window) {
    gt::ai::AgentTask& task = window.*member(AgentTaskMember{});
    QWidget* panel = window.*member(ChoicePanel{});
    QPlainTextEdit* input = window.*member(InputEdit{});
    QTextEdit* conversation = window.*member(Conversation{});
    check(panel != nullptr && !panel->isVisible(), "no options are shown before a question");

    task.begin(QStringLiteral("建立 30 m 网架"), {QStringLiteral("modelling")});
    ask(window, {{QStringLiteral("question"), QStringLiteral("恒载取多少？")},
                 {QStringLiteral("options"), QJsonArray{QStringLiteral("0.5 kN/m²"), QStringLiteral("1.0 kN/m²"), QStringLiteral("按规范自重")}}});
    check(task.awaitingUser() && panel->isVisible(), "an ask_user question with options shows the option panel");
    shoot(window, QStringLiteral("chat-table-and-choices.png"));
    QLabel* second = panel->findChild<QLabel*>(QStringLiteral("aiChoice2"));
    check(second != nullptr && second->text() == QStringLiteral("2. 1.0 kN/m²") && panel->findChild<QLabel*>(QStringLiteral("aiChoice3")) != nullptr
              && panel->findChild<QPushButton*>(QStringLiteral("aiChoiceConfirm")) == nullptr,
          "single choice: one numbered item per option, no confirm button");
    click(second);
    drainEvents(80);
    check(!panel->isVisible(), "clicking an option hides the options");
    check(!task.awaitingUser() && task.contextText().contains(QStringLiteral("的回答：1.0 kN/m²")),
          "the clicked option answers the question and the task continues");
    check(conversation->toPlainText().count(QStringLiteral("1.0 kN/m²")) >= 2,
          "the answer appears as the user's message (besides the option list in the question)");

    // 输入序号作答。
    task.begin(QStringLiteral("建立索网"), {QStringLiteral("modelling")});
    ask(window, {{QStringLiteral("question"), QStringLiteral("边界怎么处理？")},
                 {QStringLiteral("options"), QJsonArray{QStringLiteral("四边固定"), QStringLiteral("两边固定")}}});
    check(panel->isVisible(), "the second question shows its options");
    input->setPlainText(QStringLiteral("2"));
    QKeyEvent enter(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier);
    QApplication::sendEvent(input, &enter);
    drainEvents(80);
    check(!panel->isVisible() && task.contextText().contains(QStringLiteral("的回答：两边固定")),
          "typing the option number answers with that option");

    // 多选。
    task.begin(QStringLiteral("静力分析"), {QStringLiteral("static_analysis")});
    ask(window, {{QStringLiteral("question"), QStringLiteral("考虑哪些荷载？")},
                 {QStringLiteral("options"), QJsonArray{QStringLiteral("恒载"), QStringLiteral("活载"), QStringLiteral("风载")}},
                 {QStringLiteral("multiSelect"), true}});
    QPushButton* confirm = panel->findChild<QPushButton*>(QStringLiteral("aiChoiceConfirm"));
    check(panel->isVisible() && confirm != nullptr && !confirm->isEnabled(), "multi-select shows a disabled 确定 button");
    QLabel* first = panel->findChild<QLabel*>(QStringLiteral("aiChoice1"));
    QLabel* third = panel->findChild<QLabel*>(QStringLiteral("aiChoice3"));
    click(first);
    click(third);
    click(third);
    click(third);
    drainEvents(30);
    check(task.awaitingUser() && panel->isVisible() && confirm->isEnabled()
              && first->property("selected").toBool() && third->property("selected").toBool()
              && !panel->findChild<QLabel*>(QStringLiteral("aiChoice2"))->property("selected").toBool(),
          "clicks toggle items without answering yet");
    shoot(window, QStringLiteral("chat-multiselect.png"));
    confirm->click();
    drainEvents(80);
    check(!panel->isVisible() && task.contextText().contains(QStringLiteral("的回答：恒载、风载")),
          "确定 answers with the selected options joined by 、");

    // 不带选项的问题不显示选项。
    task.begin(QStringLiteral("建模"), {QStringLiteral("modelling")});
    ask(window, {{QStringLiteral("question"), QStringLiteral("跨度多少米？")}});
    check(task.awaitingUser() && !panel->isVisible(), "a question without options shows no option panel");
}

} // namespace

int main(int argc, char** argv) {
    std::cout << std::unitbuf;
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AiChatTablesChoices"));
    QCoreApplication::setApplicationName(QStringLiteral("AiChatTablesChoices"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    // 回答后发送会弹“未连接”提示框：自动关掉，测试不被阻塞。
    QTimer modalCloser;
    QObject::connect(&modalCloser, &QTimer::timeout, []() {
        if (auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
            box->done(0);
        }
    });
    modalCloser.start(50);
    int code = 0;
    try {
        MainWindow window;
        window.resize(1400, 900);
        window.show();
        if (window.*member(Dock{}) == nullptr) {
            (window.*member(BuildDock{}))();
        }
        // 不配置连接：回答被记录后发送会因“未连接”停下（提示框自动关闭），测试不访问网络。
        (window.*member(UrlEdit{}))->clear();
        (window.*member(KeyEdit{}))->clear();
        (window.*member(Dock{}))->show();
        drainEvents(200);
        gShotsDir = argc > 1 ? QString::fromLocal8Bit(argv[1]) : QString();
        if (!gShotsDir.isEmpty()) {
            QDir().mkpath(gShotsDir);
        }
        checkTables(window);
        checkChoices(window);
        std::cout << "AiChatTablesChoicesTests passed " << checks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        code = 1;
    }
    std::_Exit(code);
}
