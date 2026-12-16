// AI 结构分析工作流：analysis.run_task 的紧凑控制值、post.read_result_steps 各开关互不牵连、
// 自重组带系数进静力工况和截面选配、参数枚举拒绝写错的值、工具运行时单按钮提示框不再卡住 AI
// 且原因进入工具结果、没有计划时未收敛仍交回 AI、选配不合格不算完成。构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/AiStructuralWorkflowTests.cpp
//          --work-dir build/ai-structural-workflow-tests
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDir>
#include <QDockWidget>
#include <QEventLoop>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLineEdit>
#include <QMessageBox>
#include <QPointer>
#include <QSettings>
#include <QTemporaryDir>
#include <QTextEdit>
#include <QTimer>

#include <cmath>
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
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(PendingTurn, gt::ai::NativeTurn MainWindow::*, MainWindow::aiPendingNativeTurn_)
ACCESS(HandleEnvelope, bool (MainWindow::*)(const QString&, int, const QStringList&), MainWindow::handleAiToolEnvelope)
ACCESS(AgentTaskMember, gt::ai::AgentTask MainWindow::*, MainWindow::aiAgentTask_)
ACCESS(Transcript, gt::ai::NativeTranscript MainWindow::*, MainWindow::aiNativeTranscript_)
ACCESS(Conversation, QTextEdit* MainWindow::*, MainWindow::aiConversationEdit_)
ACCESS(BuildDock, void (MainWindow::*)(), MainWindow::buildAiDockWindow)
ACCESS(Dock, QDockWidget* MainWindow::*, MainWindow::aiDock_)
ACCESS(UrlEdit, QLineEdit* MainWindow::*, MainWindow::aiUrlEdit_)
ACCESS(KeyEdit, QLineEdit* MainWindow::*, MainWindow::aiApiKeyEdit_)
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

// 模态框超过两个计时周期还开着才算“留给用户”：记下标题并关掉，测试不被阻塞。
QStringList gBoxesLeftToUser;

gt::ai::ToolResult tool(MainWindow& window, const QString& name, const QJsonObject& parameters = {}) {
    return (window.*member(Registry{})).execute({name, parameters});
}

QString compactJson(const QJsonObject& object) {
    return QString::fromUtf8(QJsonDocument(object).toJson(QJsonDocument::Compact));
}

QJsonObject factorCase(const QString& name, int groupId, double factor) {
    return {{QStringLiteral("name"), name},
            {QStringLiteral("loadFactors"),
             QJsonArray{QJsonObject{{QStringLiteral("loadGroupId"), groupId}, {QStringLiteral("factor"), factor}}}}};
}

int createStaticTask(MainWindow& window, const QJsonObject& parameters) {
    const gt::ai::ToolResult created = tool(window, QStringLiteral("analysis.create_static_task"), parameters);
    if (!created.ok) {
        throw std::runtime_error("static task was not created: " + created.message.toStdString());
    }
    return created.data.value(QStringLiteral("taskId")).toInt();
}

QJsonObject runForSummary(MainWindow& window, int taskId) {
    const gt::ai::ToolResult run = tool(window, QStringLiteral("analysis.run_task"), {{QStringLiteral("taskId"), taskId}});
    if (!run.ok) {
        throw std::runtime_error("static run failed: " + compactJson(run.data).toStdString());
    }
    return run.data.value(QStringLiteral("resultSummary")).toObject();
}

double maxDisplacement(const QJsonObject& summary) {
    return summary.value(QStringLiteral("maxDisplacement")).toObject().value(QStringLiteral("value")).toDouble();
}

int installFrame(MainWindow& window) {
    const gt::ai::ToolResult frame = tool(window, QStringLiteral("template.create_space_frame"),
                                          {{QStringLiteral("kind"), QStringLiteral("flat")},
                                           {QStringLiteral("name"), QStringLiteral("网架")},
                                           {QStringLiteral("spanX"), 12},
                                           {QStringLiteral("spanY"), 12},
                                           {QStringLiteral("divisionsX"), 4},
                                           {QStringLiteral("divisionsY"), 4},
                                           {QStringLiteral("depth"), 1.2},
                                           {QStringLiteral("doubleLayer"), true},
                                           {QStringLiteral("includeDiagonals"), true},
                                           {QStringLiteral("includeSupports"), true},
                                           {QStringLiteral("supportMode"), QStringLiteral("edges")},
                                           {QStringLiteral("E"), 2.06e11},
                                           {QStringLiteral("A"), 1.0e-3},
                                           {QStringLiteral("Iy"), 1.0e-6},
                                           {QStringLiteral("Iz"), 1.0e-6},
                                           {QStringLiteral("J"), 2.0e-6},
                                           {QStringLiteral("density"), 7850.0},
                                           {QStringLiteral("poissonRatio"), 0.3}});
    check(frame.ok, "the space frame template accepts supportMode edges");
    const gt::ai::ToolResult groups = tool(window, QStringLiteral("load.query_groups"));
    int selfWeightId = 0;
    for (const QJsonValue& value : groups.data.value(QStringLiteral("groups")).toArray()) {
        if (value.toObject().value(QStringLiteral("autoGenerated")).toBool()) {
            selfWeightId = value.toObject().value(QStringLiteral("id")).toInt();
        }
    }
    check(selfWeightId > 0, "load.query_groups shows the automatic self-weight group");
    return selfWeightId;
}

void checkRunSummary(MainWindow& window, int selfWeightId) {
    const int unitTask = createStaticTask(window, {{QStringLiteral("name"), QStringLiteral("1.0G")},
                                                   {QStringLiteral("loadFactors"),
                                                    factorCase(QString(), selfWeightId, 1.0).value(QStringLiteral("loadFactors"))}});
    const int factoredTask = createStaticTask(window, {{QStringLiteral("name"), QStringLiteral("1.3G")},
                                                       {QStringLiteral("loadFactors"),
                                                        factorCase(QString(), selfWeightId, 1.3).value(QStringLiteral("loadFactors"))}});
    const int flagTask = createStaticTask(window, {{QStringLiteral("name"), QStringLiteral("flag")},
                                                   {QStringLiteral("considerSelfWeight"), true}});
    const QJsonObject unit = runForSummary(window, unitTask);
    const QJsonObject factored = runForSummary(window, factoredTask);
    const QJsonObject flag = runForSummary(window, flagTask);

    std::cout << "    resultSummary: " << compactJson(unit).toStdString() << '\n';
    check(maxDisplacement(unit) > 1.0e-5, "analysis.run_task returns the displacement of the self-weight case");
    check(unit.contains(QStringLiteral("maxTension")) && unit.contains(QStringLiteral("maxCompression"))
              && unit.contains(QStringLiteral("maxMoment")) && unit.contains(QStringLiteral("maxStressMpa")),
          "the summary names the extreme forces, moment and stress");
    check(unit.value(QStringLiteral("maxCompression")).toObject().value(QStringLiteral("value")).toDouble() < 0.0
              && unit.value(QStringLiteral("maxTension")).toObject().value(QStringLiteral("value")).toDouble() > 0.0,
          "tension is positive and compression negative");
    check(compactJson(unit).size() < 450, "the summary stays small");
    check(std::abs(maxDisplacement(factored) / maxDisplacement(unit) - 1.3) < 0.02,
          "a factor on the self-weight group scales the response");
    check(std::abs(maxDisplacement(flag) / maxDisplacement(unit) - 1.0) < 1.0e-3,
          "considerSelfWeight gives the same response as factor 1 on the group");

    const gt::ai::ToolResult compact = tool(window, QStringLiteral("post.summarize_result"),
                                            {{QStringLiteral("taskId"), unitTask}, {QStringLiteral("compact"), true}});
    check(compact.ok && compact.data == unit, "post.summarize_result compact=true gives the same values");
    const gt::ai::ToolResult full = tool(window, QStringLiteral("post.summarize_result"), {{QStringLiteral("taskId"), unitTask}});
    check(full.ok && full.data.contains(QStringLiteral("topDisplacementNodes"))
              && full.data.value(QStringLiteral("maxStressMpa")) == unit.value(QStringLiteral("maxStressMpa")),
          "the full summary keeps its lists and gains the maximum stress");

    const gt::ai::ToolResult modalTask = tool(window, QStringLiteral("analysis.create_modal_task"), {{QStringLiteral("modeCount"), 8}});
    const QJsonObject modal = runForSummary(window, modalTask.data.value(QStringLiteral("taskId")).toInt());
    const QJsonArray frequencies = modal.value(QStringLiteral("firstFrequenciesHz")).toArray();
    check(frequencies.size() == 5 && frequencies.at(0).toDouble() > 0.0 && modal.value(QStringLiteral("modeCount")).toInt() == 8,
          "a modal run lists the first five frequencies of eight modes");

    // 自重之外再放一根杆，读内力时才有线单元结果。
    gt::model::GuiModel& model = window.*member(WindowModel{});
    int first = 0;
    int second = 0;
    for (const auto& node : model.generalizedNodes()) {
        if (node.subnodes.empty()) {
            continue;
        }
        (first == 0 ? first : second) = node.subnodes.front().id;
        if (second > 0) {
            break;
        }
    }
    const gt::ai::ToolResult strut = tool(window, QStringLiteral("model.create_line_elements"),
                                          {{QStringLiteral("elements"),
                                            QJsonArray{QJsonObject{{QStringLiteral("role"), QStringLiteral("Strut")},
                                                                   {QStringLiteral("analysisType"), 1},
                                                                   {QStringLiteral("subnodeIds"), QJsonArray{first, second}},
                                                                   {QStringLiteral("E"), 2.06e11},
                                                                   {QStringLiteral("A"), 1.0e-4},
                                                                   {QStringLiteral("initialStrain"), 0.0},
                                                                   {QStringLiteral("density"), 7850.0}}}}});
    check(strut.ok, "a strut joins the frame");
    const int lineTask = createStaticTask(window, {{QStringLiteral("considerSelfWeight"), true}});
    runForSummary(window, lineTask);

    const auto firstStep = [&window, lineTask](QJsonObject parameters) {
        parameters.insert(QStringLiteral("taskId"), lineTask);
        parameters.insert(QStringLiteral("maxItems"), 3);
        const gt::ai::ToolResult read = tool(window, QStringLiteral("post.read_result_steps"), parameters);
        if (!read.ok) {
            throw std::runtime_error("post.read_result_steps failed: " + read.message.toStdString());
        }
        return read.data.value(QStringLiteral("steps")).toArray().first().toObject();
    };
    const QJsonObject beams = firstStep({{QStringLiteral("includeNodes"), false},
                                         {QStringLiteral("includeLineForces"), false},
                                         {QStringLiteral("includeBeamForces"), true},
                                         {QStringLiteral("includeBeamMoments"), true}});
    const QJsonObject beam = beams.value(QStringLiteral("beamResults")).toArray().first().toObject();
    check(beam.contains(QStringLiteral("axialForce")) && beam.contains(QStringLiteral("startMy")),
          "includeBeamMoments alone returns moments, without includeElementStress");
    check(!beams.contains(QStringLiteral("nodes")) && !beams.contains(QStringLiteral("lineElementResults")),
          "includeNodes=false and includeLineForces=false hold even with includeBeamForces=true");
    const QJsonObject noBeams = firstStep({{QStringLiteral("includeNodes"), true},
                                           {QStringLiteral("includeLineForces"), true},
                                           {QStringLiteral("includeBeamForces"), false}});
    check(!noBeams.value(QStringLiteral("nodes")).toArray().isEmpty()
              && !noBeams.value(QStringLiteral("lineElementResults")).toArray().isEmpty()
              && !noBeams.contains(QStringLiteral("beamResults")),
          "includeBeamForces=false leaves nodes and line forces in place");
    const QJsonObject defaults = firstStep({});
    check(defaults.contains(QStringLiteral("nodes")) && defaults.contains(QStringLiteral("lineElementResults"))
              && !defaults.value(QStringLiteral("beamResults")).toArray().first().toObject().contains(QStringLiteral("startMy")),
          "the defaults stay: nodes, line and beam forces on, moments off");
    const QJsonObject stresses = firstStep({{QStringLiteral("includeElementStress"), true}});
    check(stresses.value(QStringLiteral("lineElementResults")).toArray().first().toObject().contains(QStringLiteral("stressMpa"))
              && stresses.value(QStringLiteral("beamResults")).toArray().first().toObject().contains(QStringLiteral("stressMpa")),
          "a single-step static task reports line and beam stresses");
}

void checkEnums(MainWindow& window, int selfWeightId) {
    const auto rejected = [](const gt::ai::ToolResult& result) {
        return !result.ok && result.data.value(QStringLiteral("errorCode")).toString() == QStringLiteral("invalid_parameters");
    };
    check(rejected(tool(window, QStringLiteral("analysis.create_static_task"), {{QStringLiteral("solverAlgorithm"), QStringLiteral("newton")}})),
          "a misspelt static solver is refused instead of becoming improved_lm");
    for (const char* name : {"improved_lm", "damped_newton", "lm_unit_damping", "lm_membrane", "lm", "lm_x", "lm_qr", "broyden"}) {
        const QString solver = QString::fromLatin1(name);
        const gt::ai::ToolResult created = tool(window, QStringLiteral("analysis.create_static_task"),
                                                {{QStringLiteral("solverAlgorithm"), solver}, {QStringLiteral("considerSelfWeight"), true}});
        check(created.ok && created.data.value(QStringLiteral("solverOptions")).toObject().value(QStringLiteral("solverAlgorithm")).toString() == solver,
              "solver " + solver.toStdString() + " is accepted and kept");
    }
    check(rejected(tool(window, QStringLiteral("analysis.create_driven_task"), {{QStringLiteral("solverAlgorithm"), QStringLiteral("newton")}})),
          "a misspelt driven solver is refused");
    check(rejected(tool(window, QStringLiteral("design.update_task_options"),
                        {{QStringLiteral("workflow"), QStringLiteral("shape")}, {QStringLiteral("solverAlgorithm"), QStringLiteral("newton")}})),
          "a misspelt design solver is refused");
    check(rejected(tool(window, QStringLiteral("section.optimize_full_stress"),
                        {{QStringLiteral("loadCases"), QJsonArray{factorCase(QStringLiteral("G"), selfWeightId, 1.0)}},
                         {QStringLiteral("solverAlgorithm"), QStringLiteral("newton")}})),
          "a misspelt sizing solver is refused");
    check(rejected(tool(window, QStringLiteral("template.create_space_frame"), {{QStringLiteral("supportMode"), QStringLiteral("perimeter")}})),
          "a misspelt supportMode is refused instead of becoming corners");
}

void checkSizingSelfWeight(MainWindow& window, int selfWeightId) {
    const auto sized = [&window](int groupId) {
        const gt::ai::ToolResult result = tool(window, QStringLiteral("section.optimize_full_stress"),
                                               {{QStringLiteral("targetScope"), QStringLiteral("beam")},
                                                {QStringLiteral("loadCases"), QJsonArray{factorCase(QStringLiteral("LC"), groupId, 1.3)}},
                                                {QStringLiteral("maxIterations"), 2},
                                                {QStringLiteral("applyFinalSections"), false}});
        if (!result.ok) {
            throw std::runtime_error("sizing failed: " + result.message.toStdString());
        }
        return result.data.value(QStringLiteral("designCheck")).toObject().value(QStringLiteral("maxUtilization")).toDouble();
    };
    const gt::ai::ToolResult emptyGroup = tool(window, QStringLiteral("load.create_group"), {{QStringLiteral("name"), QStringLiteral("恒荷载")}});
    const int emptyGroupId = emptyGroup.data.value(QStringLiteral("groupId")).toInt(emptyGroup.data.value(QStringLiteral("id")).toInt());
    check(emptyGroup.ok && emptyGroupId > 0, "an empty 恒荷载 group is created");
    const double withSelfWeight = sized(selfWeightId);
    const double withEmptyGroup = sized(emptyGroupId);
    std::cout << "    utilization self-weight " << withSelfWeight << ", empty group " << withEmptyGroup << '\n';
    check(withSelfWeight > 1.0e-4, "the self-weight group in loadCases loads the members");
    check(withEmptyGroup < withSelfWeight * 1.0e-3, "an empty group carries no dead load");
}

// 走真实的工具派发路径：结果写进原生对话记录，失败时决定是否再发一轮。
void runTurn(MainWindow& window, const QString& wireName, const QJsonObject& arguments) {
    gt::ai::NativeTurn turn;
    turn.valid = true;
    turn.calls.push_back({QStringLiteral("call_%1").arg(checks), wireName, compactJson(arguments)});
    window.*member(PendingTurn{}) = turn;
    (window.*member(HandleEnvelope{}))(QString(), 1,
                                       {QStringLiteral("static_analysis"), QStringLiteral("result_reading"),
                                        QStringLiteral("full_stress_optimization")});
    drainEvents(30);
}

QString lastToolResult(MainWindow& window) {
    const auto& messages = (window.*member(Transcript{})).messages();
    for (auto it = messages.rbegin(); it != messages.rend(); ++it) {
        if (it->role == QStringLiteral("tool")) {
            return it->content;
        }
    }
    return QString();
}

void beginTask(MainWindow& window, const QString& goal) {
    (window.*member(AgentTaskMember{})).begin(goal, {QStringLiteral("static_analysis")});
    gBoxesLeftToUser.clear();
}

void checkNoticeBoxes(MainWindow& window) {
    gt::ai::ToolRegistry& registry = window.*member(Registry{});
    registry.registerTool({QStringLiteral("test.notice_ok"), QStringLiteral("x"), {}}, [&window](const QJsonObject&) {
        QMessageBox::information(&window, QStringLiteral("Notice"), QStringLiteral("模型已调整。"));
        return gt::ai::ToolResult{true, QStringLiteral("完成"), {}};
    });
    registry.registerTool({QStringLiteral("test.question"), QStringLiteral("x"), {}}, [&window](const QJsonObject&) {
        QMessageBox::question(&window, QStringLiteral("Question"), QStringLiteral("继续吗？"));
        return gt::ai::ToolResult{true, QStringLiteral("完成"), {}};
    });
    QWidget otherWindow;
    registry.registerTool({QStringLiteral("test.other_window"), QStringLiteral("x"), {}}, [&otherWindow](const QJsonObject&) {
        QMessageBox::information(&otherWindow, QStringLiteral("Other"), QStringLiteral("别的窗口"));
        return gt::ai::ToolResult{true, QStringLiteral("完成"), {}};
    });

    beginTask(window, QStringLiteral("提示框"));
    runTurn(window, QStringLiteral("test__notice_ok"), {});
    check(!gBoxesLeftToUser.contains(QStringLiteral("Notice")), "a single-button notice closes by itself during a tool");
    check(lastToolResult(window).contains(QStringLiteral("dialogNotices")) && lastToolResult(window).contains(QStringLiteral("模型已调整")),
          "its text reaches the tool result");

    beginTask(window, QStringLiteral("提问"));
    runTurn(window, QStringLiteral("test__question"), {});
    check(gBoxesLeftToUser.contains(QStringLiteral("Question")) && !lastToolResult(window).contains(QStringLiteral("dialogNotices")),
          "a box that asks something stays for the user");

    beginTask(window, QStringLiteral("别的窗口"));
    runTurn(window, QStringLiteral("test__other_window"), {});
    check(gBoxesLeftToUser.contains(QStringLiteral("Other")), "a notice of another window stays for the user");

    gBoxesLeftToUser.clear();
    QMessageBox::information(&window, QStringLiteral("Outside"), QStringLiteral("工具之外"));
    check(gBoxesLeftToUser.contains(QStringLiteral("Outside")), "a notice outside a tool call is not touched");
}

void checkNonConvergence(MainWindow& window) {
    const int taskId = createStaticTask(window, {{QStringLiteral("considerSelfWeight"), true},
                                                 {QStringLiteral("solverAlgorithm"), QStringLiteral("improved_lm")},
                                                 {QStringLiteral("autoResidualTolerance"), false},
                                                 {QStringLiteral("residualTolerance"), 1.0e-30},
                                                 {QStringLiteral("stepTolerance"), 1.0e-30},
                                                 {QStringLiteral("maxIterations"), 1}});
    beginTask(window, QStringLiteral("跑一下静力分析"));
    check(!(window.*member(AgentTaskMember{})).hasPlan(), "a short request has no plan");
    QTextEdit* conversation = window.*member(Conversation{});
    const qsizetype before = conversation->toPlainText().size();
    runTurn(window, QStringLiteral("analysis__run_task"), {{QStringLiteral("taskId"), taskId}});
    const QString result = lastToolResult(window);
    std::cout << "    tool result: " << result.left(240).toStdString() << '\n';
    check(result.contains(QStringLiteral("nonConverged")), "the solve fails to converge");
    check(!gBoxesLeftToUser.contains(QStringLiteral("Static Analysis")), "the failed solve no longer blocks on a message box");
    check(result.contains(QStringLiteral("did not converge")), "the box text reaches the AI");
    check(gBoxesLeftToUser.contains(QStringLiteral("AI Assistant")), "the model gets another turn without a plan");
    check(!conversation->toPlainText().mid(before).contains(QStringLiteral("已停止自动重试")), "the run does not stop right there");
}

QJsonObject sizingResult(bool satisfied) {
    return {{QStringLiteral("optimizationSummary"),
             QJsonObject{{QStringLiteral("iterationCount"), 3},
                         {QStringLiteral("totalTargets"), 40},
                         {QStringLiteral("maxUtilization"), satisfied ? 0.8 : 1.25},
                         {QStringLiteral("meanUtilization"), 0.6}}},
            {QStringLiteral("designCheck"),
             QJsonObject{{QStringLiteral("designSatisfied"), satisfied},
                         {QStringLiteral("finalVerificationAnalyzed"), true},
                         {QStringLiteral("memberCount"), 40},
                         {QStringLiteral("failedMemberCount"), satisfied ? 0 : 2},
                         {QStringLiteral("capacityExceededCount"), satisfied ? 0 : 1},
                         {QStringLiteral("slackCableCount"), 0},
                         {QStringLiteral("maxUtilization"), satisfied ? 0.8 : 1.25}}},
            {QStringLiteral("applied"), true}};
}

void checkSizingVerdict(MainWindow& window, int selfWeightId) {
    gt::ai::ToolRegistry& registry = window.*member(Registry{});
    const gt::ai::ToolSpec spec = *registry.find(QStringLiteral("section.optimize_full_stress"));
    bool satisfied = true;
    registry.registerTool(spec, [&satisfied](const QJsonObject&) {
        return gt::ai::ToolResult{true, QStringLiteral("done"), sizingResult(satisfied)};
    });
    const QJsonObject arguments{{QStringLiteral("loadCases"), QJsonArray{factorCase(QStringLiteral("LC"), selfWeightId, 1.0)}}};
    QTextEdit* conversation = window.*member(Conversation{});

    beginTask(window, QStringLiteral("截面选配"));
    qsizetype before = conversation->toPlainText().size();
    runTurn(window, QStringLiteral("section__optimize_full_stress"), arguments);
    QString chat = conversation->toPlainText().mid(before);
    check(chat.contains(QStringLiteral("截面选配已完成")) && chat.contains(QStringLiteral("构件验算通过：40 个构件全部满足")),
          "a passing design reports completion and the verdict");
    check(!gBoxesLeftToUser.contains(QStringLiteral("AI Assistant")), "a passing design ends with the program summary");

    satisfied = false;
    beginTask(window, QStringLiteral("截面选配"));
    before = conversation->toPlainText().size();
    runTurn(window, QStringLiteral("section__optimize_full_stress"), arguments);
    chat = conversation->toPlainText().mid(before);
    check(!chat.contains(QStringLiteral("截面选配已完成")) && chat.contains(QStringLiteral("截面选配已结束，构件验算未通过")),
          "a failing design does not read as completed");
    check(chat.contains(QStringLiteral("40 个构件中 2 个不满足，最大利用率 1.250；1 个超出截面库最强截面")),
          "the summary counts the failed members");
    check(gBoxesLeftToUser.contains(QStringLiteral("AI Assistant")), "a failing design goes back to the model");
}

} // namespace

int main(int argc, char** argv) {
    std::cout << std::unitbuf;
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AiStructuralWorkflow"));
    QCoreApplication::setApplicationName(QStringLiteral("AiStructuralWorkflow"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();

    // 截面库从程序目录读取。
    const QDir exeDir(QCoreApplication::applicationDirPath());
    const QDir librarySource(exeDir.filePath(QStringLiteral("../Release/sections")));
    exeDir.mkpath(QStringLiteral("sections"));
    for (const QString& file : librarySource.entryList(QDir::Files)) {
        QFile::copy(librarySource.filePath(file), exeDir.filePath(QStringLiteral("sections/") + file));
    }

    QTimer modalCloser;
    QPointer<QWidget> seenBox;
    QObject::connect(&modalCloser, &QTimer::timeout, [&seenBox]() {
        auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        if (box == nullptr) {
            seenBox.clear();
        } else if (seenBox != box) {
            seenBox = box;
        } else {
            gBoxesLeftToUser << box->windowTitle();
            seenBox.clear();
            box->done(QMessageBox::Yes);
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
        // 不配置连接：再发一轮时弹“未连接”提示框（标题 AI Assistant），由此判断 AI 是否拿到下一轮，不访问网络。
        (window.*member(UrlEdit{}))->clear();
        (window.*member(KeyEdit{}))->clear();
        drainEvents(200);

        const int selfWeightId = installFrame(window);
        checkRunSummary(window, selfWeightId);
        checkEnums(window, selfWeightId);
        checkSizingSelfWeight(window, selfWeightId);
        checkNoticeBoxes(window);
        checkNonConvergence(window);
        checkSizingVerdict(window, selfWeightId);
        std::cout << "AiStructuralWorkflowTests passed " << checks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        code = 1;
    }
    std::_Exit(code);
}
