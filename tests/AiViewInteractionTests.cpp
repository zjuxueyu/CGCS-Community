// AI 与绘图区互动：视线方向换算、view.focus_items 的新视角（back/normal/along/viewDir/整体）、
// view.describe（屏幕方向与区域内对象）、右键命中与“问 AI”菜单、紧凑数值标签的避让排版、
// post.annotate_result（程序直接取结果值）、每轮上下文里的视图与选择、聊天对象链接与
// “还原此时视图”快照。构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/AiViewInteractionTests.cpp
//          --work-dir build/ai-view-interaction-tests [--shots DIR]
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "ui/UiScale.h"

#include <QAction>
#include <QApplication>
#include <QDir>
#include <QEventLoop>
#include <QJsonArray>
#include <QLineF>
#include <QMenu>
#include <QPlainTextEdit>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTextEdit>
#include <QTimer>
#include <QUrl>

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
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(WindowViewport, SceneViewportWidget* MainWindow::*, MainWindow::viewport_)
ACCESS(TabChanged, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(RefreshScene, void (MainWindow::*)(bool), MainWindow::refreshSceneModelBindings)
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(ContextText, QString (MainWindow::*)() const, MainWindow::currentWorkspaceContextText)
ACCESS(Linkify, QString (*)(const QString&), MainWindow::linkifyAiReferences)
ACCESS(RecordView, void (MainWindow::*)(const gt::ai::ToolCall&), MainWindow::recordAiViewToolCall)
ACCESS(RestoreView, void (MainWindow::*)(int), MainWindow::restoreAiViewSnapshot)
ACCESS(ChatMessage, void (MainWindow::*)(const QString&, const QString&), MainWindow::appendAiChatMessage)
ACCESS(Conversation, QTextEdit* MainWindow::*, MainWindow::aiConversationEdit_)
ACCESS(InputEdit, QPlainTextEdit* MainWindow::*, MainWindow::aiInputEdit_)
ACCESS(BuildDock, void (MainWindow::*)(), MainWindow::buildAiDockWindow)
ACCESS(TaskState, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
ACCESS(LinkClicked, void (MainWindow::*)(const QUrl&), MainWindow::handleAiConversationLink)
#undef ACCESS

int checks = 0;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

bool near(double a, double b, double tolerance) {
    return std::abs(a - b) <= tolerance;
}

void drainEvents(int ms) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

struct Fixture {
    // 6×4 节点网格（间距 2 m，z=0），沿 x 的索 20 根，(0,0)-(0,1) 一根沿 y 的梁。
    QVector<int> ownerIds;
    QVector<int> subnodeIds;
    QVector<int> cableIds;     // 按 (j, i) 顺序：cableIds[j*5+i] 连 (i,j)-(i+1,j)
    int beamId = 0;
};

Fixture installModel(MainWindow& window) {
    gt::model::GuiModel model;
    Fixture fixture;
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 6; ++i) {
            const int ownerId = model.addSingleNode(QStringLiteral("N%1_%2").arg(i).arg(j),
                                                    QVector3D(2.0f * i, 2.0f * j, 0.0f));
            fixture.ownerIds.push_back(ownerId);
            fixture.subnodeIds.push_back(model.findGeneralizedNode(ownerId)->subnodes.front().id);
        }
    }
    const auto subnode = [&fixture](int i, int j) { return fixture.subnodeIds[j * 6 + i]; };
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 5; ++i) {
            const int id = model.addElement(QStringLiteral("C%1_%2").arg(i).arg(j), subnode(i, j), subnode(i + 1, j), 1,
                                            QStringLiteral("Cable"), 1.0e6, 2.0, 1000.0);
            if (id <= 0) {
                throw std::runtime_error("fixture cable creation failed");
            }
            fixture.cableIds.push_back(id);
        }
    }
    fixture.beamId = model.addBeamElement(QStringLiteral("B0"), subnode(0, 0), subnode(0, 1), 2.06e11, 1.0e-3, 1.0e-6,
                                          1.0e-6, 2.0e-6, 7850.0, 0.3);
    if (fixture.beamId <= 0) {
        throw std::runtime_error("fixture beam creation failed");
    }
    window.*member(WindowModel{}) = std::move(model);
    (window.*member(RefreshScene{}))(true);
    (window.*member(TabChanged{}))(0);  // ModellingTab
    drainEvents(150);
    return fixture;
}

gt::ai::ToolResult call(MainWindow& window, const QString& tool, const QJsonObject& parameters) {
    return (window.*member(Registry{})).execute({tool, parameters});
}

QPointF screenOf(SceneViewportWidget* viewport, const QVector3D& point) {
    return static_cast<gt::geometry::GeometryViewLayer::Host*>(viewport)->layerProjectToScreen(point);
}

void checkDirectionMath() {
    const QVector3D front = SceneViewportWidget::viewDirectionForAngles(0.0f, 0.0f);
    check(near(front.x(), 0.0, 1e-6) && near(front.y(), 1.0, 1e-6) && near(front.z(), 0.0, 1e-6),
          "front view looks along +Y");
    const QVector3D top = SceneViewportWidget::viewDirectionForAngles(0.0f, 89.0f);
    check(top.z() < -0.99f, "top view looks down (-Z)");
    const QVector3D right = SceneViewportWidget::viewDirectionForAngles(90.0f, 0.0f);
    check(near(right.x(), 1.0, 1e-6), "the view cube's right view (yaw 90) looks along +X");
    for (const QVector3D& direction : {QVector3D(1.0f, 1.0f, -1.0f), QVector3D(-0.3f, 0.8f, 0.2f), QVector3D(0.0f, -1.0f, 0.0f)}) {
        float yaw = 0.0f;
        float pitch = 0.0f;
        SceneViewportWidget::viewAnglesForDirection(direction, &yaw, &pitch);
        const QVector3D back = SceneViewportWidget::viewDirectionForAngles(yaw, pitch);
        const QVector3D unit = direction / direction.length();
        check((back - unit).length() < 1.0e-4f, "direction -> angles -> direction round-trips");
    }
}

void checkFocusDirections(MainWindow& window, const Fixture& fixture) {
    SceneViewportWidget* viewport = window.*member(WindowViewport{});
    gt::ai::ToolResult result = call(window, QStringLiteral("view.focus_items"),
                                     {{QStringLiteral("direction"), QStringLiteral("back")}, {QStringLiteral("animate"), false}});
    check(result.ok && result.data.value(QStringLiteral("wholeModel")).toBool(), "direction without targets changes the whole view");
    check(near(viewport->cameraState().yawDeg, 180.0, 0.01) && near(viewport->cameraState().pitchDeg, 0.0, 0.01),
          "back view is yaw 180, pitch 0");

    result = call(window, QStringLiteral("view.focus_items"), {});
    check(!result.ok, "no target and no direction is rejected");

    QJsonArray owners;
    for (int id : fixture.ownerIds) owners.push_back(id);
    result = call(window, QStringLiteral("view.focus_items"),
                  {{QStringLiteral("ownerNodeIds"), owners}, {QStringLiteral("direction"), QStringLiteral("normal")},
                   {QStringLiteral("animate"), false}});
    check(result.ok && viewport->cameraState().pitchDeg > 88.0f, "normal of the horizontal grid looks straight down");

    result = call(window, QStringLiteral("view.focus_items"),
                  {{QStringLiteral("beamElementIds"), QJsonArray{fixture.beamId}}, {QStringLiteral("direction"), QStringLiteral("along")},
                   {QStringLiteral("animate"), false}});
    const QVector3D along = SceneViewportWidget::viewDirectionForAngles(viewport->cameraState().yawDeg, viewport->cameraState().pitchDeg);
    check(result.ok && std::abs(along.y()) > 0.999f, "along looks down the beam axis (Y)");

    result = call(window, QStringLiteral("view.focus_items"),
                  {{QStringLiteral("lineElementIds"), QJsonArray{fixture.cableIds[0]}}, {QStringLiteral("direction"), QStringLiteral("normal")}});
    check(!result.ok, "normal of a single straight member is rejected");

    result = call(window, QStringLiteral("view.focus_items"),
                  {{QStringLiteral("viewDir"), QJsonArray{1.0, 1.0, -1.0}}, {QStringLiteral("animate"), false}});
    check(result.ok && near(viewport->cameraState().yawDeg, 45.0, 0.01) && near(viewport->cameraState().pitchDeg, 35.264, 0.01),
          "viewDir [1,1,-1] gives yaw 45, pitch 35.26");
}

void checkDescribe(MainWindow& window, const Fixture& fixture) {
    SceneViewportWidget* viewport = window.*member(WindowViewport{});
    call(window, QStringLiteral("view.focus_items"),
         {{QStringLiteral("direction"), QStringLiteral("top")}, {QStringLiteral("animate"), false}});
    drainEvents(80);
    gt::ai::ToolResult result = call(window, QStringLiteral("view.describe"), {});
    check(result.ok, "view.describe runs");
    const QJsonObject camera = result.data.value(QStringLiteral("camera")).toObject();
    check(camera.value(QStringLiteral("view")).toString().contains(QStringLiteral("俯视")), "describe names the top view");
    const QJsonArray right = camera.value(QStringLiteral("screenRight")).toArray();
    const QJsonArray up = camera.value(QStringLiteral("screenUp")).toArray();
    check(near(right.at(0).toDouble(), 1.0, 1e-3) && near(up.at(1).toDouble(), 1.0, 0.02),
          "top view: screen right is +X, screen up is +Y");
    const QJsonObject visible = result.data.value(QStringLiteral("visible")).toObject();
    check(visible.value(QStringLiteral("lineElements")).toInt() == 20 && visible.value(QStringLiteral("beamElements")).toInt() == 1,
          "every member is visible after fitting");

    result = call(window, QStringLiteral("view.describe"),
                  {{QStringLiteral("region"), QStringLiteral("left")}, {QStringLiteral("kinds"), QJsonArray{QStringLiteral("lineElement")}}});
    const QJsonArray items = result.data.value(QStringLiteral("items")).toArray();
    bool allLeft = !items.isEmpty();
    bool sorted = true;
    bool hasFirstColumn = false;
    bool hasLastColumn = false;
    double previousX = -1.0;
    for (const QJsonValue& value : items) {
        const QJsonObject item = value.toObject();
        const double x = item.value(QStringLiteral("x")).toDouble();
        allLeft = allLeft && x <= 0.4 && item.value(QStringLiteral("kind")).toString() == QStringLiteral("lineElement");
        sorted = sorted && x >= previousX - 1e-9;
        previousX = x;
        const int id = item.value(QStringLiteral("id")).toInt();
        for (int j = 0; j < 4; ++j) {
            hasFirstColumn = hasFirstColumn || id == fixture.cableIds[j * 5 + 0];
            hasLastColumn = hasLastColumn || id == fixture.cableIds[j * 5 + 4];
        }
    }
    check(allLeft && sorted, "region=left returns only cables in the left part, sorted left to right");
    check(hasFirstColumn && !hasLastColumn, "the leftmost cables are in region=left, the rightmost are not");

    // 右键命中：索中点、节点。
    const QVector3D cableMid(1.0f, 2.0f, 0.0f);  // (0,1)-(1,1) 索的中点
    const SceneViewportWidget::ViewportHit cableHit = viewport->hitTestAt(screenOf(viewport, cableMid));
    check(cableHit.kind == QStringLiteral("lineElement") && cableHit.id == fixture.cableIds[1 * 5 + 0],
          "right-click hit test finds the cable under the cursor");
    const SceneViewportWidget::ViewportHit nodeHit = viewport->hitTestAt(screenOf(viewport, QVector3D(10.0f, 6.0f, 0.0f)));
    check(nodeHit.kind == QStringLiteral("ownerNode") && nodeHit.id == fixture.ownerIds[3 * 6 + 5],
          "right-click hit test finds the node under the cursor");
}

void checkContextMenu(MainWindow& window, const Fixture& fixture) {
    SceneViewportWidget* viewport = window.*member(WindowViewport{});
    (window.*member(BuildDock{}))();
    QPlainTextEdit* input = window.*member(InputEdit{});
    check(input != nullptr, "the AI input exists");
    input->clear();
    const QPointF local = screenOf(viewport, QVector3D(1.0f, 2.0f, 0.0f));
    bool triggered = false;
    QTimer::singleShot(250, [&triggered]() {
        auto* menu = qobject_cast<QMenu*>(QApplication::activePopupWidget());
        if (menu == nullptr) {
            return;
        }
        if (QAction* action = menu->findChild<QAction*>(QStringLiteral("askAiAboutItem"))) {
            action->trigger();
            triggered = true;
        }
        menu->close();
    });
    emit viewport->contextClickRequested(viewport->mapToGlobal(local.toPoint()), local);
    drainEvents(100);
    check(triggered, "right-click opens the 问 AI menu with the item entry");
    check(input->toPlainText().contains(QStringLiteral("「索 #%1」").arg(fixture.cableIds[5])),
          "问 AI inserts the cable reference into the input");
}

void checkCompactLayout(MainWindow& window, const Fixture& fixture, const QString& shotsDir) {
    SceneViewportWidget* viewport = window.*member(WindowViewport{});
    QJsonArray targets;
    for (int k = 0; k < fixture.cableIds.size(); ++k) {
        targets.push_back(QJsonObject{{QStringLiteral("kind"), QStringLiteral("lineElement")},
                                      {QStringLiteral("id"), fixture.cableIds[k]},
                                      {QStringLiteral("value"), 100.0 + 7.5 * k}});
    }
    const gt::ai::ToolResult result = call(window, QStringLiteral("view.annotate_values"),
                                           {{QStringLiteral("targets"), targets}, {QStringLiteral("unit"), QStringLiteral("kN")},
                                            {QStringLiteral("colorByValue"), true}, {QStringLiteral("clearExisting"), true}});
    check(result.ok, "annotate_values accepts 20 values");
    const QJsonObject layout = result.data.value(QStringLiteral("layout")).toObject();
    const int total = layout.value(QStringLiteral("total")).toInt();
    const int shown = layout.value(QStringLiteral("shown")).toInt();
    const int hidden = layout.value(QStringLiteral("hiddenCrowded")).toInt();
    const int offscreen = layout.value(QStringLiteral("offscreen")).toInt();
    check(total == 20 && shown + hidden + offscreen == 20, "every label is either shown, hidden as crowded or off screen");
    const QVector<QRectF> boxes = viewport->aiAnnotationLabelRects();
    check(boxes.size() == shown, "label rects match the shown count");
    bool overlap = false;
    for (int a = 0; a < boxes.size(); ++a) {
        for (int b = a + 1; b < boxes.size(); ++b) {
            overlap = overlap || boxes[a].intersected(boxes[b]).width() * boxes[a].intersected(boxes[b]).height() > 0.5;
        }
    }
    check(!overlap, "shown value labels never overlap each other");
    const auto segmentHitsRect = [](const QLineF& segment, const QRectF& rect) {
        if (rect.contains(segment.p1()) || rect.contains(segment.p2())) {
            return true;
        }
        for (const QLineF& edge : {QLineF(rect.topLeft(), rect.topRight()), QLineF(rect.topRight(), rect.bottomRight()),
                                   QLineF(rect.bottomRight(), rect.bottomLeft()), QLineF(rect.bottomLeft(), rect.topLeft())}) {
            if (segment.intersects(edge, nullptr) == QLineF::BoundedIntersection) {
                return true;
            }
        }
        return false;
    };
    bool onCable = false;
    for (int j = 0; j < 4; ++j) {
        for (int i = 0; i < 5; ++i) {
            const QLineF cable(screenOf(viewport, QVector3D(2.0f * i, 2.0f * j, 0.0f)),
                               screenOf(viewport, QVector3D(2.0f * i + 2.0f, 2.0f * j, 0.0f)));
            for (const QRectF& box : boxes) {
                onCable = onCable || segmentHitsRect(cable, box);
            }
        }
    }
    check(shown == 20 && !onCable, "with room to spare every label is shown and none sits on a labelled cable");
    drainEvents(80);
    if (!shotsDir.isEmpty()) {
        viewport->grabFramebuffer().save(QDir(shotsDir).filePath(QStringLiteral("compact-labels.png")));
    }

    // 很小的视野里同样 20 个标签：放不下的被隐藏，仍互不重叠。
    window.resize(700, 520);
    drainEvents(200);
    call(window, QStringLiteral("view.fit"), {});
    const SceneViewportWidget::AiAnnotationLayoutStats small = viewport->describeView().annotations;
    const QVector<QRectF> smallBoxes = viewport->aiAnnotationLabelRects();
    bool smallOverlap = false;
    for (int a = 0; a < smallBoxes.size(); ++a) {
        for (int b = a + 1; b < smallBoxes.size(); ++b) {
            const QRectF i = smallBoxes[a].intersected(smallBoxes[b]);
            smallOverlap = smallOverlap || i.width() * i.height() > 0.5;
        }
    }
    check(small.placed + small.hiddenCrowded + small.offscreen == 20 && !smallOverlap,
          "in a small viewport labels still never overlap (crowded ones become dots)");
    if (!shotsDir.isEmpty()) {
        drainEvents(80);
        viewport->grabFramebuffer().save(QDir(shotsDir).filePath(QStringLiteral("compact-labels-small.png")));
    }
    window.resize(1600, 960);
    drainEvents(200);
    call(window, QStringLiteral("view.fit"), {});
}

void checkAnnotateResult(MainWindow& window, const Fixture& fixture) {
    const gt::model::GuiModel& model = window.*member(WindowModel{});
    gt::analysis::AnalysisTask task;
    task.id = 901;
    task.typeKey = QStringLiteral("static");
    task.name = QStringLiteral("AI 标注测试");
    task.hasResult = true;
    task.resultModel = model;
    // 第 k 个子节点向下位移 k mm；第 k 根索轴力 (k-10) kN。
    for (int k = 0; k < fixture.subnodeIds.size(); ++k) {
        const gt::model::Subnode* subnode = model.findSubnode(fixture.subnodeIds[k]);
        task.result.solvedSubnodeCoords[fixture.subnodeIds[k]] = subnode->preciseLocalCoord + gt::math::Vector3(0.0, 0.0, -0.001 * k);
    }
    for (int k = 0; k < fixture.cableIds.size(); ++k) {
        task.result.tables.modelElementIds.push_back(fixture.cableIds[k]);
        task.result.elementForces.push_back(1000.0 * (k - 10));
    }
    (window.*member(TaskState{})).tasks.push_back(task);

    gt::ai::ToolResult result = call(window, QStringLiteral("post.annotate_result"),
                                     {{QStringLiteral("taskId"), 901}, {QStringLiteral("quantity"), QStringLiteral("lineForce")},
                                      {QStringLiteral("sign"), QStringLiteral("max")}, {QStringLiteral("topN"), 3}});
    check(result.ok, "post.annotate_result labels the largest tensions");
    const QJsonArray items = result.data.value(QStringLiteral("items")).toArray();
    check(items.size() == 3 && items.at(0).toObject().value(QStringLiteral("id")).toInt() == fixture.cableIds[19]
              && near(items.at(0).toObject().value(QStringLiteral("value")).toDouble(), 9.0, 1e-9)
              && near(items.at(2).toObject().value(QStringLiteral("value")).toDouble(), 7.0, 1e-9),
          "top 3 tensions come straight from the result in kN, largest first");
    check(result.data.value(QStringLiteral("unit")).toString() == QStringLiteral("kN"), "line forces default to kN");

    result = call(window, QStringLiteral("post.annotate_result"),
                  {{QStringLiteral("taskId"), 901}, {QStringLiteral("quantity"), QStringLiteral("lineForce")},
                   {QStringLiteral("sign"), QStringLiteral("min")}, {QStringLiteral("topN"), 2}});
    check(result.ok && near(result.data.value(QStringLiteral("items")).toArray().at(0).toObject().value(QStringLiteral("value")).toDouble(), -10.0, 1e-9),
          "sign=min picks the largest compression");

    result = call(window, QStringLiteral("post.annotate_result"),
                  {{QStringLiteral("taskId"), 901}, {QStringLiteral("quantity"), QStringLiteral("displacement")},
                   {QStringLiteral("mode"), QStringLiteral("threshold")}, {QStringLiteral("threshold"), 14.5}});
    check(result.ok && result.data.value(QStringLiteral("count")).toInt() == 9, "displacement threshold 14.5 mm keeps the 9 nodes moving 15~23 mm");

    result = call(window, QStringLiteral("post.annotate_result"),
                  {{QStringLiteral("taskId"), 901}, {QStringLiteral("quantity"), QStringLiteral("lineForce")},
                   {QStringLiteral("mode"), QStringLiteral("ids")}, {QStringLiteral("ids"), QJsonArray{fixture.cableIds[3], 99999}}});
    check(result.ok && result.data.value(QStringLiteral("count")).toInt() == 1
              && result.data.value(QStringLiteral("missingIds")).toArray().size() == 1,
          "mode=ids labels the given cable and reports the unknown id");

    result = call(window, QStringLiteral("post.annotate_result"),
                  {{QStringLiteral("taskId"), 901}, {QStringLiteral("quantity"), QStringLiteral("lineForce")},
                   {QStringLiteral("unit"), QStringLiteral("mm")}});
    check(!result.ok, "a length unit for a force is rejected");
    result = call(window, QStringLiteral("post.annotate_result"),
                  {{QStringLiteral("taskId"), 901}, {QStringLiteral("quantity"), QStringLiteral("beamMoment")}});
    check(!result.ok, "a result without beam moments reports nothing to label");
    call(window, QStringLiteral("view.clear_highlights"), {});
}

void checkContextAndLinks(MainWindow& window, const Fixture& fixture) {
    SceneViewportWidget* viewport = window.*member(WindowViewport{});
    call(window, QStringLiteral("view.focus_items"),
         {{QStringLiteral("direction"), QStringLiteral("top")}, {QStringLiteral("animate"), false}});
    call(window, QStringLiteral("selection.set"), {{QStringLiteral("lineElementIds"), QJsonArray{fixture.cableIds[2], fixture.cableIds[3]}}});
    drainEvents(80);
    const QString context = (window.*member(ContextText{}))();
    check(context.contains(QStringLiteral("绘图区视图: 俯视")) && context.contains(QStringLiteral("屏幕右≈+X")),
          "the per-turn context states the view and screen directions");
    check(context.contains(QStringLiteral("%1,%2").arg(fixture.cableIds[2]).arg(fixture.cableIds[3])),
          "the per-turn context lists the selected cables");
    check(context.contains(QStringLiteral("view.describe")), "the per-turn context explains how to resolve 这里/左边");
    call(window, QStringLiteral("selection.clear"), {});

    const auto linkify = member(Linkify{});
    const QString linked = linkify(QStringLiteral("最大的是索 #12、#13，节点 #5 和子节点 #8；共 12 个单元"));
    check(linked.contains(QStringLiteral("cgcs:item/lineElement/12")) && linked.contains(QStringLiteral("cgcs:item/lineElement/13")),
          "索 #12、#13 both become links");
    check(linked.contains(QStringLiteral("cgcs:item/ownerNode/5")) && linked.contains(QStringLiteral("cgcs:item/subnode/8")),
          "节点 and 子节点 links use their own id spaces");
    check(!linked.contains(QStringLiteral("lineElement/12\">12")) && linked.count(QStringLiteral("<a ")) == 4,
          "a count like 共 12 个单元 is not a link");

    (window.*member(ChatMessage{}))(QStringLiteral("AI"), QStringLiteral("最大拉力在索 #%1").arg(fixture.cableIds[19]));
    QTextEdit* conversation = window.*member(Conversation{});
    check(conversation->toHtml().contains(QStringLiteral("cgcs:item/lineElement/%1").arg(fixture.cableIds[19])),
          "AI replies in the chat carry clickable object links");

    // 视图快照：标注 + 相机，清掉后从链接还原。
    QJsonArray targets;
    for (int k = 0; k < 4; ++k) {
        targets.push_back(QJsonObject{{QStringLiteral("kind"), QStringLiteral("lineElement")},
                                      {QStringLiteral("id"), fixture.cableIds[k]},
                                      {QStringLiteral("value"), 10.0 * k}});
    }
    const gt::ai::ToolCall annotate{QStringLiteral("view.annotate_values"),
                                    {{QStringLiteral("targets"), targets}, {QStringLiteral("clearExisting"), true}}};
    call(window, annotate.tool, annotate.parameters);
    (window.*member(RecordView{}))(annotate);
    call(window, QStringLiteral("view.focus_items"),
         {{QStringLiteral("direction"), QStringLiteral("front")}, {QStringLiteral("animate"), false}});
    (window.*member(RecordView{}))({QStringLiteral("view.focus_items"), {}});
    const SceneViewportWidget::CameraState snapshotCamera = viewport->cameraState();
    (window.*member(ChatMessage{}))(QStringLiteral("AI"), QStringLiteral("如图，前 4 根索已标注。"));
    const QString html = conversation->toHtml();
    check(html.contains(QStringLiteral("cgcs:view/")), "a reply after view changes carries a 还原此时视图 link");
    const qsizetype at = html.lastIndexOf(QStringLiteral("cgcs:view/"));
    const int snapshotId = html.mid(at + 10, 6).section(QLatin1Char('"'), 0, 0).toInt();
    (window.*member(ChatMessage{}))(QStringLiteral("AI"), QStringLiteral("没有新的视图变化。"));
    check(conversation->toHtml().count(QStringLiteral("cgcs:view/")) == 1, "a reply without new view changes gets no extra link");

    call(window, QStringLiteral("view.clear_highlights"), {});
    call(window, QStringLiteral("view.focus_items"),
         {{QStringLiteral("direction"), QStringLiteral("iso")}, {QStringLiteral("animate"), false}});
    check(viewport->aiAnnotationCount() == 0, "annotations are cleared before restoring");
    (window.*member(LinkClicked{}))(QUrl(QStringLiteral("cgcs:view/%1").arg(snapshotId)));
    drainEvents(60);
    check(viewport->aiAnnotationCount() == 4, "clicking 还原此时视图 brings the annotations back");
    check(viewport->cameraState() == snapshotCamera, "and the camera of that reply");

    // 点对象链接：在视野外时相机移过去。
    call(window, QStringLiteral("view.focus_items"),
         {{QStringLiteral("ownerNodeIds"), QJsonArray{fixture.ownerIds[0]}}, {QStringLiteral("fillRatio"), 0.9},
          {QStringLiteral("animate"), false}});
    const QVector3D farEnd(10.0f, 6.0f, 0.0f);
    check(!viewport->modelPointsOnScreen({farEnd}), "the far cable is off screen after zooming into node 0");
    (window.*member(LinkClicked{}))(QUrl(QStringLiteral("cgcs:item/lineElement/%1").arg(fixture.cableIds[19])));
    drainEvents(600);
    check(viewport->modelPointsOnScreen({farEnd, QVector3D(8.0f, 6.0f, 0.0f)}), "clicking its link brings the cable on screen");
}

void run(MainWindow& window, const QString& shotsDir) {
    const Fixture fixture = installModel(window);
    checkDirectionMath();
    checkFocusDirections(window, fixture);
    checkDescribe(window, fixture);
    checkContextMenu(window, fixture);
    checkCompactLayout(window, fixture, shotsDir);
    checkAnnotateResult(window, fixture);
    checkContextAndLinks(window, fixture);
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
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AiViewInteraction"));
    QCoreApplication::setApplicationName(QStringLiteral("AiViewInteraction"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    const QString shotsDir = argc > 1 ? QString::fromLocal8Bit(argv[1]) : QString();
    if (!shotsDir.isEmpty()) {
        QDir().mkpath(shotsDir);
    }
    int code = 0;
    try {
        MainWindow window;
        window.resize(1600, 960);
        window.show();
        drainEvents(300);
        run(window, shotsDir);
        std::cout << "AiViewInteractionTests passed " << checks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        code = 1;
    }
    std::_Exit(code);
}
