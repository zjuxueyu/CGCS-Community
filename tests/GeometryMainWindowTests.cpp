// 在真实 MainWindow 上走一遍几何工作区：标签栏与布局（命令栏在右侧，两个工作区绘图区一样大）、建模 AI 的连接隔离、
// 实体即刚体（自动生成、几何修改后立即更新、布尔并后保住连接）、几何的线（建模中的参考虚线、端点单节点）、
// 刚体在建模中被复制/旋转/镜像/改名/删除后几何随之改变、共用撤销、刚体设置、工程保存/读取、“在几何工作区中编辑”。
// 构建运行：
//   python tests/run_solid_modeling_integration_tests.py --source tests/GeometryMainWindowTests.cpp
//          --work-dir build/geometry-mainwindow-tests --shots <dir>
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "dialogs/NodeCreationDialog.h"
#include "geometry/GeometryBodyLink.h"
#include "geometry/GeometryViewLayer.h"
#include "geometry/GeometryWorkbench.h"
#include "io/ProjectFileService.h"
#include "managers/NodePlacementManager.h"
#include "managers/SubnodeEditManager.h"
#include "ui/UiScale.h"

#include <QAbstractButton>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QTableWidget>
#include "modelling/TurnedSection.h"
#include <QDir>
#include <QEventLoop>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QStackedWidget>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>
#include <QTreeView>
#include <QPlainTextEdit>

#include <algorithm>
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
ACCESS(Model, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(Viewport, SceneViewportWidget* MainWindow::*, MainWindow::viewport_)
ACCESS(Workbench, gt::geometry::GeometryWorkbench* MainWindow::*, MainWindow::geometryWorkbench_)
ACCESS(Layer, gt::geometry::GeometryViewLayer* MainWindow::*, MainWindow::geometryLayer_)
ACCESS(HiddenOwners, QSet<int> MainWindow::*, MainWindow::geometryHiddenOwnerIds_)
ACCESS(CurrentTab, int MainWindow::*, MainWindow::currentWorkspaceTab_)
ACCESS(ToolbarStack, QStackedWidget* MainWindow::*, MainWindow::topToolbarStack_)
ACCESS(ModelTree, QTreeView* MainWindow::*, MainWindow::modelTree_)
ACCESS(LeftPanel, QWidget* MainWindow::*, MainWindow::leftInfoPanel_)
ACCESS(InspectorPanel, QWidget* MainWindow::*, MainWindow::contextInspectorPanel_)
ACCESS(CommandPanel, QWidget* MainWindow::*, MainWindow::geometryCommandPanel_)
ACCESS(NodeManager, NodePlacementManager* MainWindow::*, MainWindow::nodePlacementManager_)
ACCESS(NodeDialog, QPointer<NodeCreationDialog> NodePlacementManager::*, NodePlacementManager::dialog_)
ACCESS(AiUrlEdit, QLineEdit* MainWindow::*, MainWindow::aiUrlEdit_)
ACCESS(MainAiTools, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(LargeElementSelection, QVector<int> MainWindow::*, MainWindow::largeSelectedElementIds_)
ACCESS(BuildAiDock, void (MainWindow::*)(), MainWindow::buildAiDockWindow)
ACCESS(SaveProject, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
ACCESS(ProjectDirty, bool MainWindow::*, MainWindow::projectDirty_)
ACCESS(PushUndo, void (MainWindow::*)(), MainWindow::pushModellingUndoSnapshot)
ACCESS(EditInGeometry, void (MainWindow::*)(int), MainWindow::editBodyInGeometry)
ACCESS(Reconcile, void (MainWindow::*)(), MainWindow::reconcileGeometry)
ACCESS(UndoStep, bool (MainWindow::*)(), MainWindow::undoModellingStep)
ACCESS(RedoStep, bool (MainWindow::*)(), MainWindow::redoModellingStep)
ACCESS(RefreshTree, void (MainWindow::*)(), MainWindow::refreshModelTreeView)
ACCESS(RefreshScene, void (MainWindow::*)(bool), MainWindow::refreshSceneModelBindings)
#undef ACCESS

int checks = 0;
QString shotDir;
QStringList messageBoxTexts;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

void drainEvents(int ms = 40) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

void click(SceneViewportWidget& view, QPointF point) {
    QMouseEvent move(QEvent::MouseMove, point, view.mapToGlobal(point.toPoint()), Qt::NoButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(&view, &move);
    QMouseEvent press(QEvent::MouseButtonPress, point, view.mapToGlobal(point.toPoint()), Qt::LeftButton, Qt::LeftButton,
                      Qt::NoModifier);
    QApplication::sendEvent(&view, &press);
    QMouseEvent release(QEvent::MouseButtonRelease, point, view.mapToGlobal(point.toPoint()), Qt::LeftButton, Qt::NoButton,
                        Qt::NoModifier);
    QApplication::sendEvent(&view, &release);
}

bool hasToolTip(QWidget& root, const QString& needle) {
    for (QToolButton* button : root.findChildren<QToolButton*>()) {
        if (button->toolTip().contains(needle)) {
            return true;
        }
    }
    return false;
}

// 弹出的说明（模态）：记下文字并关闭，测试不被挡住。
void autoAcceptMessageBoxes(QObject* owner) {
    auto* timer = new QTimer(owner);
    QObject::connect(timer, &QTimer::timeout, owner, []() {
        if (auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget()); box != nullptr && !box->property("handled").toBool()) {
            box->setProperty("handled", true);
            messageBoxTexts.push_back(box->text());
            QMetaObject::invokeMethod(box, "accept", Qt::QueuedConnection);
        }
    });
    timer->start(50);
}

QAbstractButton* workspaceTabButton(MainWindow& window, const QString& text) {
    for (QPushButton* button : window.findChildren<QPushButton*>(QStringLiteral("workspaceTabButton"))) {
        if (button->text() == text) {
            return button;
        }
    }
    return nullptr;
}

const gt::model::GeneralizedNode* nodeNamed(const gt::model::GuiModel& model, const QString& name) {
    for (const auto& node : model.generalizedNodes()) {
        if (node.name == name) {
            return &node;
        }
    }
    return nullptr;
}

const gt::model::Subnode* subnodeById(const gt::model::GeneralizedNode& node, int id) {
    for (const auto& subnode : node.subnodes) {
        if (subnode.id == id) {
            return &subnode;
        }
    }
    return nullptr;
}

int ownerOf(const gt::model::GuiModel& model, int subnodeId) {
    for (const auto& node : model.generalizedNodes()) {
        if (subnodeById(node, subnodeId) != nullptr) {
            return node.id;
        }
    }
    return 0;
}

QVector3D vec3(const gt::math::Vector3& v) {
    return QVector3D(static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z()));
}

// 路径端点单节点（geometryLink 里带 pathEnds）。
std::vector<const gt::model::GeneralizedNode*> pathEndNodes(const gt::model::GuiModel& model) {
    std::vector<const gt::model::GeneralizedNode*> nodes;
    for (const auto& node : model.generalizedNodes()) {
        if (node.geometryLink.contains(QStringLiteral("pathEnds"))) {
            nodes.push_back(&node);
        }
    }
    return nodes;
}

const gt::model::GeneralizedNode* nodeAt(const gt::model::GuiModel& model, const QVector3D& point) {
    for (const auto& node : model.generalizedNodes()) {
        if (node.subnodes.size() == 1 && (node.subnodes.front().localCoord - point).length() < 1e-4f) {
            return &node;
        }
    }
    return nullptr;
}

int linkedBodyOf(const gt::model::GuiModel& model, int objectId) {
    for (const auto& node : model.generalizedNodes()) {
        gt::geometry::BodyLink link;
        if (gt::geometry::BodyLink::fromJson(node.geometryLink, &link) && link.objectIds == QList<int>{objectId}) {
            return node.id;
        }
    }
    return 0;
}

void shootWindow(MainWindow& window, const QString& name) {
    if (shotDir.isEmpty()) {
        return;
    }
    drainEvents(250);
    window.grab().save(QDir(shotDir).filePath(name));
}

void run(MainWindow& window) {
    gt::model::GuiModel& model = window.*member(Model());
    SceneViewportWidget* view = window.*member(Viewport());
    gt::geometry::GeometryWorkbench* bench = window.*member(Workbench());
    gt::geometry::GeometryViewLayer* layer = window.*member(Layer());
    const auto tab = [&window]() { return window.*member(CurrentTab()); };
    const auto reconcile = [&window]() { (window.*member(Reconcile()))(); };
    check(view != nullptr && bench != nullptr && layer != nullptr && view->geometryLayer() == layer, "geometry workbench and layer set up");

    // —— 标签栏：几何 · 结构 · 形态 · 分析，几何在最前 ——
    QAbstractButton* geometryTab = workspaceTabButton(window, QStringLiteral("几何"));
    QAbstractButton* modellingTab = workspaceTabButton(window, QStringLiteral("结构"));
    check(geometryTab != nullptr && modellingTab != nullptr && geometryTab->x() < modellingTab->x()
              && workspaceTabButton(window, QStringLiteral("形态")) != nullptr && workspaceTabButton(window, QStringLiteral("建模")) == nullptr
              && workspaceTabButton(window, QStringLiteral("设计")) == nullptr,
          "tabs read 几何 · 结构 · 形态 · 分析");
    check(!hasToolTip(window, QStringLiteral("确认后在绘图区放置为刚体")) && hasToolTip(window, QStringLiteral("编辑刚体子节点")),
          "modelling ribbon no longer opens the old modeller popup");
    check(!layer->isActive() && !bench->commandBar()->isVisible(), "geometry layer and command bar idle in the modelling tab");
    const QSize modellingViewSize = view->size();

    // —— 建模工作区：绘图区单击创建一个节点（几何工作区里作为参考与捕捉对象）——
    QMetaObject::invokeMethod(&window, "handleAddNode");
    drainEvents();
    NodeCreationDialog* nodeDialog = (window.*member(NodeManager()))->*member(NodeDialog());
    check(nodeDialog != nullptr && nodeDialog->isVisible(), "node creation dialog opens");
    click(*view, QPointF(view->width() * 0.3, view->height() * 0.55));
    drainEvents();
    check(model.generalizedNodes().size() == 1, "viewport click creates a node");
    nodeDialog->reject();
    drainEvents();
    const QVector3D clickedNode = model.generalizedNodes().front().subnodes.front().localCoord;

    // —— 进入几何工作区：左侧是命令栏（不要项目浏览器，宽 1.5 倍），右侧不要属性栏 ——
    geometryTab->click();
    drainEvents(120);
    check(tab() == 3 && layer->isActive() && (window.*member(ToolbarStack()))->currentIndex() == 3, "几何 tab activates the workbench");
    QWidget* commandPanel = window.*member(CommandPanel());
    check(bench->commandBar()->isVisible() && commandPanel->isVisible() && !(window.*member(LeftPanel()))->isVisible()
              && !(window.*member(InspectorPanel()))->isVisible(),
          "command panel replaces the project browser; no properties panel");
    check(commandPanel->mapTo(&window, QPoint(0, 0)).x() + commandPanel->width() <= view->mapTo(&window, QPoint(0, 0)).x()
              && commandPanel->width() == static_cast<int>(gt::ui::dp(1.5 * 224.0)),
          "command panel on the left, 1.5 times the browser width");
    check(view->width() > modellingViewSize.width() && view->height() == modellingViewSize.height(), "drawing area gets the freed width");
    check(bench->workPlaneBar()->isVisible() && !hasToolTip(window, QStringLiteral("俯视（工作平面切到 XY）"))
              && !hasToolTip(window, QStringLiteral("轴测视图")),
          "work plane controls in the ribbon, no view-direction buttons");
    {
        // 命令输入框：多行、自动换行，输入长句时变高；回车提交。
        QPlainTextEdit* input = bench->commandInput();
        const int emptyHeight = input->height();
        input->setPlainText(QStringLiteral("建一块长 3 米、宽 2 米、厚 0.4 米的底板，中间开一个直径 0.6 米的圆孔，四角各留一个直径 0.1 米的安装孔，"
                                           "再在顶面中心立一根高 2 米的圆管"));
        drainEvents(60);
        check(input->lineWrapMode() == QPlainTextEdit::WidgetWidth && input->height() > emptyHeight,
              "natural-language input wraps and the box grows");
        input->clear();
        drainEvents(30);
        check(input->height() == emptyHeight && emptyHeight >= 2 * input->fontMetrics().lineSpacing(), "two lines high when empty");
        input->setFocus();
        input->setPlainText(QStringLiteral("box"));
        QKeyEvent enter(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier, QStringLiteral("\r"));
        QApplication::sendEvent(input, &enter);
        check(bench->currentCommand() == QStringLiteral("box") && bench->sessionActive() && input->toPlainText().isEmpty(),
              "Enter submits the command");
        bench->cancelSession();
    }
    {
        // 视图立方体：顶/前/右面切视角，工作平面随之换成正对屏幕的那个。
        auto* cube = window.findChild<QWidget*>(QStringLiteral("viewportViewCube"));
        auto* plane = bench->workPlaneBar()->findChild<QComboBox*>(QStringLiteral("geometryPlaneCombo"));
        check(cube != nullptr && plane != nullptr, "view cube and work plane found");
        const auto clickCube = [cube](double fx, double fy) {
            const QPointF at(cube->width() * fx, cube->height() * fy);
            QMouseEvent move(QEvent::MouseMove, at, cube->mapToGlobal(at.toPoint()), Qt::NoButton, Qt::NoButton, Qt::NoModifier);
            QApplication::sendEvent(cube, &move);
            QMouseEvent press(QEvent::MouseButtonPress, at, cube->mapToGlobal(at.toPoint()), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
            QApplication::sendEvent(cube, &press);
            QMouseEvent release(QEvent::MouseButtonRelease, at, cube->mapToGlobal(at.toPoint()), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
            QApplication::sendEvent(cube, &release);
            drainEvents(80);
        };
        clickCube(0.27, 0.62);
        check(plane->currentIndex() == 1, "front view switches the work plane to XZ");
        clickCube(0.73, 0.62);
        check(plane->currentIndex() == 2, "right view switches the work plane to YZ");
        clickCube(0.5, 0.25);
        check(plane->currentIndex() == 0 && std::abs(layer->viewDirection().z()) > 0.9999f, "top view: XY work plane, looking straight down");
        bench->applyViewPreset(QStringLiteral("iso"));
        drainEvents(60);
    }
    check(!hasToolTip(window, QStringLiteral("生成刚体")) && !hasToolTip(window, QStringLiteral("同步刚体"))
              && !hasToolTip(window, QStringLiteral("插入刚体")) && hasToolTip(window, QStringLiteral("实体对应刚体的网格精度")),
          "no generate/insert/sync body commands; rigid body settings stay");
    int geometryButtons = 0;
    for (QToolButton* button : window.findChildren<QToolButton*>(QStringLiteral("toolbarModeButton"))) {
        if (button->isVisible() && !button->icon().isNull()) {
            ++geometryButtons;
        }
    }
    std::cout << "  visible ribbon buttons in the geometry tab: " << geometryButtons << "\n";
    check(geometryButtons >= 45, "every modelling command is one click away in the ribbon");

    // 建模 AI 只借用主界面 AI 的连接；两边的工具表互不包含对方的工具。
    {
        QSettings settings;
        settings.beginGroup(QStringLiteral("aiConnection"));
        settings.setValue(QStringLiteral("endpoint"), QStringLiteral("https://saved.example.test/v1/chat/completions"));
        settings.setValue(QStringLiteral("apiKey"), QStringLiteral("saved-test-key"));
        settings.endGroup();
    }
    if (window.*member(AiUrlEdit()) == nullptr) {
        check(bench->aiAgent()->connection().endpoint == QStringLiteral("https://saved.example.test/v1/chat/completions"),
              "before the AI panel exists the modeller AI uses the saved connection");
        (window.*member(BuildAiDock()))();
    }
    QLineEdit* aiUrl = window.*member(AiUrlEdit());
    aiUrl->setText(QStringLiteral("https://llm.example.test/v1/chat/completions"));
    check(bench->aiAgent()->connection().endpoint == QStringLiteral("https://llm.example.test/v1/chat/completions"),
          "modeller AI follows the main AI panel");
    bool mainHasSolidTools = false;
    for (const gt::ai::ToolSpec& spec : (window.*member(MainAiTools())).specs()) {
        mainHasSolidTools = mainHasSolidTools || spec.name.startsWith(QStringLiteral("solid."));
    }
    check(!mainHasSolidTools, "main AI has no geometry tools");

    // —— 带孔板：实体建好就是刚体 ——
    const auto vec = [](float x, float y, float z) { return QVariant::fromValue(QVector3D(x, y, z)); };
    const auto ids = [](std::initializer_list<int> list) { return QVariant::fromValue(QList<int>(list)); };
    bench->executeCommand(QStringLiteral("box"), {{QStringLiteral("base"), vec(0, 0, 0)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                  {QStringLiteral("lx"), 3.0}, {QStringLiteral("ly"), 2.0}, {QStringLiteral("h"), 0.4}});
    const int plateObject = bench->objects().back().id;
    bench->executeCommand(QStringLiteral("cylinder"), {{QStringLiteral("base"), vec(0, 0, -1)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                       {QStringLiteral("r"), 0.3}, {QStringLiteral("h"), 3.0}});
    bench->executeCommand(QStringLiteral("subtract"),
                          {{QStringLiteral("base"), ids({plateObject})}, {QStringLiteral("tools"), ids({bench->objects().back().id})}});
    check(bench->objects().size() == 1, "plate with hole modelled in the geometry tab");
    drainEvents();
    const QString plateName = bench->objects().front().name;
    const gt::model::GeneralizedNode* plate = nodeNamed(model, plateName);
    check(plate != nullptr && plate->kind == QStringLiteral("Solid body") && !plate->geometryLink.isEmpty() && model.generalizedNodes().size() == 2,
          "the solid is a rigid body in the structural model right away (one body, no intermediate ones)");
    const int plateId = plate->id;
    check(bench->findObject(plateObject)->bodyNodeId == plateId, "the solid remembers its body");
    check((window.*member(HiddenOwners())).contains(plateId), "the body is drawn by its solid in the geometry tab");

    // —— 结构：两根索连到刚体（一个角点子节点、一个用户加在顶面上的子节点）——
    const gt::model::Subnode* corner = nullptr;
    for (const auto& subnode : plate->subnodes) {
        if ((vec3(subnode.preciseLocalCoord) - QVector3D(1.5f, 1.0f, 0.4f)).length() < 1e-4f) {
            corner = &subnode;
        }
    }
    check(corner != nullptr, "plate has a corner subnode at (1.5, 1, 0.4)");
    const int cornerId = corner->id;
    const QString cornerName = corner->name;
    const int userSubnode = model.addSubnodeToGeneralizedNode(plateId, QStringLiteral("挂点"), gt::math::Vector3(0.75, 0.5, 0.4));
    check(userSubnode > 0, "user subnode added on the top face");
    const int anchorA = model.addSingleNode(QStringLiteral("A"), QVector3D(1.5f, 1.0f, 5.0f));
    const int anchorB = model.addSingleNode(QStringLiteral("B"), QVector3D(0.75f, 0.5f, 5.0f));
    const int subA = model.findGeneralizedNode(anchorA)->subnodes.front().id;
    const int subB = model.findGeneralizedNode(anchorB)->subnodes.front().id;
    const int cableA = model.addElement(QStringLiteral("索A"), cornerId, subA, 1, QStringLiteral("Cable"), 1.0e6, 4.0);
    const int cableB = model.addElement(QStringLiteral("索B"), userSubnode, subB, 1, QStringLiteral("Cable"), 1.0e6, 4.0);
    check(cableA > 0 && cableB > 0, "cables connected to the body");
    reconcile();

    // 建模 AI 只读结构模型：读到刚连上的两根索（端点在刚体上），结构页签的选择随之带上。
    const auto readStructure = [bench](const QJsonObject& parameters) {
        return bench->aiAgent()->tools().execute({QStringLiteral("solid.read_structure"), parameters});
    };
    gt::ai::ToolResult structure = readStructure(QJsonObject{{QStringLiteral("types"), QJsonArray{QStringLiteral("cable")}}});
    const QJsonArray cables = structure.data.value(QStringLiteral("elements")).toArray();
    check(structure.ok && cables.size() == 2 && bench->structureView().model == &model, "modeller AI reads the main model's cables");
    check(std::any_of(cables.begin(), cables.end(), [](const QJsonValue& value) {
              const QJsonArray end = value.toObject().value(QStringLiteral("end")).toArray();
              return value.toObject().value(QStringLiteral("name")).toString() == QStringLiteral("索A") && end.size() == 3
                     && std::abs(end.at(2).toDouble() - 5.0) < 1e-6;
          }),
          "cable end coordinates");
    (window.*member(LargeElementSelection())) = {cableA};
    structure = readStructure(QJsonObject{{QStringLiteral("selected"), true}});
    check(structure.data.value(QStringLiteral("elements")).toArray().size() == 1
              && structure.data.value(QStringLiteral("elements")).toArray().at(0).toObject().value(QStringLiteral("name")).toString() == QStringLiteral("索A"),
          "structure-tab selection reaches the modeller AI");
    (window.*member(LargeElementSelection())).clear();

    // —— 修改实体：放大一倍，刚体立即跟着变（不用离开几何工作区）——
    QString message;
    check(bench->executeCommand(QStringLiteral("scale"), {{QStringLiteral("objects"), ids({plateObject})}, {QStringLiteral("point"), vec(0, 0, 0)},
                                                          {QStringLiteral("factor"), 2.0}},
                                &message),
          "plate scaled by 2 in the geometry tab");
    drainEvents();
    check(tab() == 3, "still in the geometry tab");
    plate = model.findGeneralizedNode(plateId);
    corner = subnodeById(*plate, cornerId);
    check(corner != nullptr && corner->name == cornerName && (vec3(corner->preciseLocalCoord) - QVector3D(3.0f, 2.0f, 0.8f)).length() < 1e-4f,
          "corner subnode (same id) followed the scaled corner");
    const gt::model::Subnode* user = subnodeById(*plate, userSubnode);
    check(user != nullptr && (vec3(user->preciseLocalCoord) - QVector3D(1.5f, 1.0f, 0.8f)).length() < 1e-4f,
          "user subnode kept its place on the top face (face parameters)");
    check(model.findElement(cableA) != nullptr && model.findElement(cableA)->subnodeIds.front() == cornerId && model.findElement(cableB) != nullptr,
          "cables still attached to the same subnodes");
    check(messageBoxTexts.isEmpty(), "updating the body needs no dialog");
    bench->setSelectedObjectIds({plateObject});
    drainEvents(100);
    shootWindow(window, QStringLiteral("mainwindow_geometry_tab.png"));

    // —— 拓扑修改：倒圆角 → 有连接的角点移到新外形上，命令历史里说明 ——
    check(bench->executeCommand(QStringLiteral("fillet"), {{QStringLiteral("solids"), ids({plateObject})}, {QStringLiteral("r"), 0.1}}, &message),
          "fillet: " + message.toStdString());
    const std::size_t subnodesBeforeFillet = model.findGeneralizedNode(plateId)->subnodes.size();
    drainEvents();
    plate = model.findGeneralizedNode(plateId);
    corner = subnodeById(*plate, cornerId);
    check(corner != nullptr && model.isInteractiveSubnode(cornerId) && (vec3(corner->preciseLocalCoord) - QVector3D(3.0f, 2.0f, 0.8f)).length() < 0.1f,
          "connected corner moved onto the filleted surface and stays active");
    check(plate->subnodes.size() > subnodesBeforeFillet, "new anchors of the filleted shape were added");
    const QVector3D cornerPoint = vec3(corner->preciseLocalCoord);
    {
        auto* log = bench->commandBar()->findChild<QPlainTextEdit*>(QStringLiteral("geometryCommandLog"));
        check(log != nullptr && log->toPlainText().contains(cornerName) && messageBoxTexts.isEmpty(),
              "the moved connected subnode is reported in the command history, not in a dialog");
        // 清空按钮：只清对话记录，不动几何对象。
        auto* clearButton = window.findChild<QToolButton*>(QStringLiteral("geometryClearLogButton"));
        check(clearButton != nullptr && clearButton->isVisible(), "clear button in the command panel header");
        const std::size_t objectsNow = bench->objects().size();
        clearButton->click();
        check(log->toPlainText().isEmpty() && bench->objects().size() == objectsNow, "clear empties the dialog only");
    }
    // 截图：命令进行中（长方体第二角点的橡皮筋、光标旁的输入框、命令行提示）。
    bench->activateCommand(QStringLiteral("box"));
    bench->submitCommandLine(QStringLiteral("5,5"));
    {
        const QPointF at = layer->worldToScreen(QVector3D(6.5f, 7.0f, 0.0f));
        QMouseEvent move(QEvent::MouseMove, at, view->mapToGlobal(at.toPoint()), Qt::NoButton, Qt::NoButton, Qt::NoModifier);
        QApplication::sendEvent(view, &move);
    }
    shootWindow(window, QStringLiteral("mainwindow_geometry_command.png"));
    bench->cancelSession();

    // —— 几何的线：端点自动带单节点（已有节点或子节点处不加），建模中显示为参考虚线 ——
    std::size_t nodesBefore = model.generalizedNodes().size();
    check(bench->executeCommand(QStringLiteral("line"), {{QStringLiteral("p1"), vec(6, 0, 0)}, {QStringLiteral("p2"), vec(6, 0, 3)}}), "line 1");
    const int line1 = bench->objects().back().id;
    check(bench->executeCommand(QStringLiteral("line"), {{QStringLiteral("p1"), QVariant::fromValue(clickedNode)}, {QStringLiteral("p2"), vec(8, 0, 3)}}),
          "line 2 from the existing node");
    const int line2 = bench->objects().back().id;
    check(bench->executeCommand(QStringLiteral("line"), {{QStringLiteral("p1"), QVariant::fromValue(cornerPoint)}, {QStringLiteral("p2"), vec(3, 2, 6)}}),
          "line 3 from the plate's corner subnode");
    const int line3 = bench->objects().back().id;
    drainEvents();
    check(model.generalizedNodes().size() == nodesBefore + 4 && pathEndNodes(model).size() == 4, "4 end nodes for 6 line ends");
    check(nodeAt(model, QVector3D(6, 0, 0)) != nullptr && nodeAt(model, QVector3D(6, 0, 3)) != nullptr && nodeAt(model, QVector3D(8, 0, 3)) != nullptr
              && nodeAt(model, QVector3D(3, 2, 6)) != nullptr,
          "end nodes at the free line ends");
    check(view->referenceLines().empty(), "no reference lines are drawn in the geometry tab");
    modellingTab->click();
    drainEvents(120);
    check(tab() == 0 && !layer->isActive() && view->size() == modellingViewSize, "back in the modelling tab, same drawing area");
    check(view->referenceLines().size() == 3, "the three lines are dashed references in the modelling tab");
    // 沿线 1 建一根杆：线 1 不再画。
    const int end0 = nodeAt(model, QVector3D(6, 0, 0))->subnodes.front().id;
    const int end1 = nodeAt(model, QVector3D(6, 0, 3))->subnodes.front().id;
    const int strut = model.addElement(QStringLiteral("杆1"), end0, end1, 1, QStringLiteral("Bar"), 1.0e6, 3.0);
    check(strut > 0, "bar along line 1");
    reconcile();
    (window.*member(RefreshTree()))();
    (window.*member(RefreshScene()))(true);
    check(view->referenceLines().size() == 2, "a line with an element along it is no longer drawn");
    shootWindow(window, QStringLiteral("mainwindow_modelling_tab.png"));

    // 移动线 1：端点单节点（与杆）跟着走；删除线 2：未连接的端点单节点删掉；删除线 1：连了杆的端点单节点留下。
    geometryTab->click();
    drainEvents(100);
    check(bench->executeCommand(QStringLiteral("move"), {{QStringLiteral("objects"), ids({line1})}, {QStringLiteral("delta"), vec(0, 2, 0)}}),
          "move line 1");
    drainEvents();
    check(ownerOf(model, end0) != 0 && (model.findGeneralizedNode(ownerOf(model, end0))->subnodes.front().localCoord - QVector3D(6, 2, 0)).length() < 1e-4f
              && (model.findGeneralizedNode(ownerOf(model, end1))->subnodes.front().localCoord - QVector3D(6, 2, 3)).length() < 1e-4f
              && model.findElement(strut) != nullptr,
          "end nodes (and the bar) follow the moved line");
    nodesBefore = model.generalizedNodes().size();
    bench->executeCommand(QStringLiteral("erase"), {{QStringLiteral("objects"), ids({line2, line1})}});
    drainEvents();
    check(nodeAt(model, QVector3D(8, 0, 3)) == nullptr && model.generalizedNodes().size() == nodesBefore - 1,
          "the unconnected end node of the erased line is removed");
    check(ownerOf(model, end0) != 0 && model.findGeneralizedNode(ownerOf(model, end0))->geometryLink.isEmpty() && model.findElement(strut) != nullptr,
          "end nodes with a bar stay as ordinary nodes");

    // —— 建模中复制/旋转/镜像/改名/删除刚体：几何随之改变 ——
    const int copyId = model.duplicateGeneralizedNodeTranslated(plateId, QVector3D(10.0f, 0.0f, 0.0f));
    check(copyId > 0, "body copied in the structural model");
    reconcile();
    const int copyObject = [&]() {
        for (const auto& object : bench->objects()) {
            if (object.bodyNodeId == copyId) {
                return object.id;
            }
        }
        return 0;
    }();
    check(copyObject > 0 && copyObject != plateObject && linkedBodyOf(model, copyObject) == copyId, "the copy became a new solid linked to it");
    {
        const auto props = gt::modelling::solid::properties(bench->findObject(copyObject)->shape);
        check(std::abs(props.boundsMin.x() - 7.0f) < 1e-3f && std::abs(props.boundsMax.x() - 13.0f) < 1e-3f, "the new solid sits where the copy is");
        check(model.findGeneralizedNode(copyId)->name == bench->findObject(copyObject)->name, "solid and body share the name");
    }
    model.rotateGeneralizedNode(copyId, QVector3D(10.0f, 0.0f, 0.0f), QVector3D(0.0f, 0.0f, 1.0f), 3.14159265358979 / 2.0);
    reconcile();
    {
        const auto props = gt::modelling::solid::properties(bench->findObject(copyObject)->shape);
        check(std::abs((props.boundsMax.x() - props.boundsMin.x()) - 4.0f) < 1e-3f && std::abs((props.boundsMax.y() - props.boundsMin.y()) - 6.0f) < 1e-3f,
              "rotating the body in modelling rotates the solid");
        check((window.*member(HiddenOwners())).contains(copyId), "the rotated body is back in place on its solid");
    }
    {
        // 镜像（建模中把网格与子节点按 x = 10 镜像，绕向反了）：实体随之镜像，刚体仍对得上。
        gt::model::GeneralizedNode* mirrored = model.findGeneralizedNodeMutable(copyId);
        for (QVector3D& vertex : mirrored->meshVertices) {
            vertex.setX(20.0f - vertex.x());
        }
        for (auto& face : mirrored->meshFaces) {
            std::swap(face[1], face[2]);
        }
        for (auto& subnode : mirrored->subnodes) {
            subnode.preciseLocalCoord.x() = 20.0 - subnode.preciseLocalCoord.x();
            subnode.localCoord.setX(20.0f - subnode.localCoord.x());
        }
        const qint64 revisionBefore = bench->findObject(copyObject)->revision;
        reconcile();
        check(bench->findObject(copyObject) != nullptr && bench->findObject(copyObject)->revision != revisionBefore
                  && (window.*member(HiddenOwners())).contains(copyId),
              "mirroring the body in modelling mirrors the solid");
    }
    model.findGeneralizedNodeMutable(copyId)->name = QStringLiteral("副板");
    reconcile();
    check(bench->findObject(copyObject)->name == QStringLiteral("副板"), "renaming the body renames the solid");
    model.removeGeneralizedNode(copyId);
    reconcile();
    check(bench->findObject(copyObject) == nullptr, "deleting the body deletes the solid");

    // —— 共用撤销：在几何中删除实体 → 刚体与连着的索一起删；撤销后都回来 ——
    bench->executeCommand(QStringLiteral("erase"), {{QStringLiteral("objects"), ids({plateObject})}});
    drainEvents();
    check(model.findGeneralizedNode(plateId) == nullptr && model.findElement(cableA) == nullptr, "erasing the solid removes its body and cables");
    check(bench->undo() && bench->findObject(plateObject) != nullptr && model.findGeneralizedNode(plateId) != nullptr
              && model.findElement(cableA) != nullptr && model.findElement(cableB) != nullptr,
          "one undo brings back the solid, the body and the cables");
    drainEvents();
    check(model.findGeneralizedNode(plateId) != nullptr && bench->findObject(plateObject)->bodyNodeId == plateId, "nothing to fix after the undo");
    check(bench->redo() && model.findGeneralizedNode(plateId) == nullptr, "redo erases again");
    check(bench->undo() && model.findGeneralizedNode(plateId) != nullptr, "and undo restores again");
    drainEvents();

    // —— 布尔并：并进来的实体上连着的索保留（子节点移到结果刚体上）——
    check(bench->executeCommand(QStringLiteral("box"), {{QStringLiteral("base"), vec(3.5f, 0, 0)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                        {QStringLiteral("lx"), 2.0}, {QStringLiteral("ly"), 2.0}, {QStringLiteral("h"), 0.8}}),
          "second box overlapping the plate");
    const int boxObject = bench->objects().back().id;
    drainEvents();
    const int boxBody = linkedBodyOf(model, boxObject);
    check(boxBody > 0, "the box is a body too");
    int boxCorner = 0;
    for (const auto& subnode : model.findGeneralizedNode(boxBody)->subnodes) {
        if ((subnode.localCoord - QVector3D(4.5f, 1.0f, 0.8f)).length() < 1e-4f) {
            boxCorner = subnode.id;
        }
    }
    const int anchorC = model.addSingleNode(QStringLiteral("C"), QVector3D(4.5f, 1.0f, 5.0f));
    const int cableC = model.addElement(QStringLiteral("索C"), boxCorner, model.findGeneralizedNode(anchorC)->subnodes.front().id, 1,
                                        QStringLiteral("Cable"), 1.0e6, 4.0);
    check(boxCorner > 0 && cableC > 0, "cable C on the box corner");
    reconcile();
    // 交集选取顺序与创建顺序相反，仍应沿用第一件及其刚体。撤销后恢复两件和连接关系。
    check(bench->executeCommand(QStringLiteral("intersect"), {{QStringLiteral("solids"), ids({boxObject, plateObject})}}, &message),
          "intersection: " + message.toStdString());
    drainEvents();
    check(bench->findObject(boxObject) && linkedBodyOf(model, boxObject) == boxBody && !bench->findObject(plateObject)
              && !model.findGeneralizedNode(plateId), "intersection retains the first selected solid and body");
    check(bench->undo(), "undo intersection");
    drainEvents();
    check(linkedBodyOf(model, plateObject) == plateId && linkedBodyOf(model, boxObject) == boxBody
              && model.findElement(cableA) && model.findElement(cableB) && model.findElement(cableC)
              && ownerOf(model, cornerId) == plateId && ownerOf(model, boxCorner) == boxBody,
          "undo restores both bodies and cable ends");
    check(bench->executeCommand(QStringLiteral("union"), {{QStringLiteral("solids"), ids({plateObject, boxObject})}}, &message),
          "union: " + message.toStdString());
    const int unionObject = plateObject;
    drainEvents();
    const int unionBody = linkedBodyOf(model, unionObject);
    check(bench->findObject(unionObject) && unionBody == plateId && !bench->findObject(boxObject) && !model.findGeneralizedNode(boxBody),
          "union retains the first selected solid and body and consumes the other");
    check(model.findElement(cableA) != nullptr && model.findElement(cableB) != nullptr && model.findElement(cableC) != nullptr
              && ownerOf(model, cornerId) == unionBody && ownerOf(model, boxCorner) == unionBody,
          "cables keep their subnodes, which moved onto the union body");
    {
        int named = 0;
        const QString boxCornerName = subnodeById(*model.findGeneralizedNode(unionBody), boxCorner)->name;
        for (const auto& subnode : model.findGeneralizedNode(unionBody)->subnodes) {
            named += subnode.active && subnode.name == boxCornerName ? 1 : 0;
        }
        check(named == 1, "a transferred subnode does not clash with the union's own subnode names");
    }

    // —— 刚体设置：勾上“平面面心” → 各刚体按新设置重建 ——
    bench->openRigidBodySettings();
    drainEvents();
    auto* settingsDialog = window.findChild<QDialog*>(QStringLiteral("rigidBodySettings"));
    check(settingsDialog != nullptr && settingsDialog->isVisible(), "rigid body settings open");
    QCheckBox* faceCenters = nullptr;
    for (QCheckBox* box : settingsDialog->findChildren<QCheckBox*>()) {
        if (box->text() == QStringLiteral("平面面心")) {
            faceCenters = box;
        }
    }
    check(faceCenters != nullptr && !faceCenters->isChecked(), "face-centre option found");
    faceCenters->setChecked(true);
    settingsDialog->accept();
    drainEvents();
    {
        bool hasFaceCenter = false;
        for (const auto& subnode : model.findGeneralizedNode(unionBody)->subnodes) {
            hasFaceCenter = hasFaceCenter || (subnode.active && subnode.name.startsWith(QStringLiteral("F")));
        }
        check(hasFaceCenter && model.findElement(cableA) != nullptr, "bodies rebuilt with face-centre subnodes, cables kept");
    }

    // —— 几何里改名：刚体跟着改 ——
    bench->renameObject(unionObject, QStringLiteral("底座"));
    bench->finishExternalChanges();
    drainEvents();
    check(model.findGeneralizedNode(unionBody)->name == QStringLiteral("底座"), "renaming the solid renames the body");

    // —— 保存 / 读取 ——
    QTemporaryDir projectDir;
    const QString projectPath = QDir(projectDir.path()).filePath(QStringLiteral("geometry.cgcs"));
    check((window.*member(SaveProject()))(projectPath), "project saved");
    const int objectsBefore = static_cast<int>(bench->objects().size());
    const QString linkBefore = QString::fromUtf8(QJsonDocument(model.findGeneralizedNode(unionBody)->geometryLink).toJson(QJsonDocument::Compact));
    QString loadError;
    check(window.loadProjectFromPath(projectPath, &loadError), "project reloaded: " + loadError.toStdString());
    gt::model::GuiModel& reloaded = window.*member(Model());
    check(static_cast<int>(bench->objects().size()) == objectsBefore && bench->findObject(unionObject) != nullptr
              && bench->findObject(unionObject)->bodyNodeId == unionBody,
          "geometry objects come back with the project, still tied to their bodies");
    check(reloaded.findGeneralizedNode(unionBody) != nullptr
              && QString::fromUtf8(QJsonDocument(reloaded.findGeneralizedNode(unionBody)->geometryLink).toJson(QJsonDocument::Compact)) == linkBefore,
          "body keeps its geometry link");
    check(pathEndNodes(reloaded).size() == 1 && nodeAt(reloaded, QVector3D(3, 2, 6)) != nullptr, "the line end node comes back too");

    // —— 在几何工作区中编辑 ——
    (window.*member(EditInGeometry()))(unionBody);
    drainEvents(120);
    check(tab() == 3 && bench->selectedObjectIds() == QList<int>{unionObject}, "“在几何工作区中编辑” selects the solid");
    check((window.*member(HiddenOwners())).contains(unionBody), "after reload the body is again drawn by its solid");
    bench->executeCommand(QStringLiteral("erase"), {{QStringLiteral("objects"), ids({line3})}});
    drainEvents();
    check(pathEndNodes(reloaded).empty(), "erasing the last line removes its end nodes");

    const auto tool = [&](const char* key) -> QToolButton* {
        for (auto* button : window.findChildren<QToolButton*>())
            if (button->property("geometryTool").toString() == QLatin1String(key)) return button;
        return nullptr;
    };
    check(tool("material") && tool("turnedPart") && !tool("linkBodies"), "geometry tools need no manual linking button");
    const auto objectForBody = [&](int bodyId) {
        const auto* node = model.findGeneralizedNode(bodyId);
        gt::geometry::BodyLink link;
        if (!node || !gt::geometry::BodyLink::fromJson(node->geometryLink, &link) || link.objectIds.size() != 1) return 0;
        const auto* object = bench->findObject(link.objectIds.front());
        return object && object->bodyNodeId == bodyId ? object->id : 0;
    };
    modellingTab->click();
    drainEvents();
    const auto existingSolids = bench->objects().size();
    (window.*member(PushUndo()))();
    const int blockId = model.addCuboidNode("structural block", {10,0,0}, 1., 1., 1., 3.f, 2.);
    const auto original = *model.findGeneralizedNode(blockId);
    const auto oldCount = model.generalizedNodes().size();
    (window.*member(RefreshScene()))(true);
    geometryTab->click();
    drainEvents();
    const int firstBlockObject = objectForBody(blockId);
    const auto* block = model.findGeneralizedNode(blockId);
    check(block && block->meshVertices == original.meshVertices && block->meshFaces == original.meshFaces
          && block->mass == 3.f && block->density == 2. && block->kind == original.kind
          && firstBlockObject > 0 && (window.*member(HiddenOwners())).contains(blockId),
          "switching to geometry exposes the new structural solid without changing its mesh or properties");
    modellingTab->click();
    geometryTab->click();
    drainEvents();
    check(model.generalizedNodes().size() == oldCount && objectForBody(blockId) == firstBlockObject
          && bench->objects().size() == existingSolids + 1, "repeated tab switches do not duplicate the body or its solid");
    check((window.*member(UndoStep()))() && !bench->findObject(firstBlockObject) && !model.findGeneralizedNode(blockId),
          "one undo reverses the actual structural creation, not a tab switch");
    check((window.*member(RedoStep()))(), "redo the structural creation");
    drainEvents();
    const int blockObjectId = objectForBody(blockId);
    check(blockObjectId > 0 && bench->objects().size() == existingSolids + 1, "redo restores a single editable solid");
    bench->setSelectedObjectIds({blockObjectId});
    QTimer::singleShot(40, &window, [&]() {
        auto* dialog = QApplication::activeModalWidget();
        if (!dialog) return;
        auto* materials = dialog->findChild<QComboBox*>("assetMaterial");
        auto* density = dialog->findChild<QDoubleSpinBox*>("assetDensity");
        if (materials && density) {
            materials->setCurrentIndex(materials->findData("rubber"));
            density->setValue(1234.);
        }
        if (auto* box = dialog->findChild<QDialogButtonBox*>()) box->button(QDialogButtonBox::Ok)->click();
    });
    tool("material")->click();
    drainEvents();
    const auto* styled = model.findGeneralizedNode(blockId);
    check(styled && styled->appearance.material == "rubber" && styled->density == 1234.
          && styled->mass == 3.f && bench->findObject(blockObjectId)->appearance == styled->appearance,
          "material and density apply to the selected owner, preserving extra mass");
    check(bench->executeCommand("copy", {{"objects", ids({blockObjectId})}, {"delta", QVector3D(0,0,2)}}),
          "copy a colored component");
    reconcile();
    const auto* copied = model.findGeneralizedNode(bench->objects().back().bodyNodeId);
    check(copied && copied->appearance.material == "rubber" && copied->density == 1234., "copy inherits the material and density");
    const auto editSection = [&](bool update) {
        bool opened = false;
        QTimer::singleShot(50, &window, [&]() {
            auto* dialog = QApplication::activeModalWidget();
            if (!dialog) return;
            if (auto* table = dialog->findChild<QTableWidget*>("turnedProfile")) {
                opened = table->rowCount() == 18;
                if (update && opened) table->item(2,1)->setText("41");
            }
            if (auto* box = dialog->findChild<QDialogButtonBox*>()) box->button(QDialogButtonBox::Ok)->click();
        });
        tool("turnedPart")->click();
        drainEvents();
        check(opened, "sleeve section editor opened");
    };
    bench->setSelectedObjectIds({});
    editSection(false);
    const int turnedId = bench->selectedObjectIds().value(0);
    const int turnedOwner = bench->findObject(turnedId)->bodyNodeId;
    check(model.findGeneralizedNode(turnedOwner) != nullptr, "sleeve is a structural rigid body");
    check((window.*member(SaveProject()))(projectPath) && window.loadProjectFromPath(projectPath, &loadError),
          "save and reload section parameters");
    (window.*member(EditInGeometry()))(turnedOwner);
    editSection(true);
    const auto* changed = bench->findObject(turnedId);
    check(changed && changed->bodyNodeId == turnedOwner
          && gt::modelling::solid::turnedSection(changed->shape).points.at(2).y() == 41.,
          "re-editing the stored section updates the original rigid body");
    check(model.findGeneralizedNode(blockId)->appearance.material == "rubber"
          && bench->findObject(blockObjectId)->appearance.material == "rubber", "surface reloaded in both workspaces");

    // 旧工程只存结构网格。在几何页打开时直接可编辑，不能弹窗或记为用户改动。
    gt::io::ProjectWorkspace legacy;
    const int oldBlock = legacy.modellingModel.addCuboidNode("legacy block", {0,0,0}, 1., 1., 1.);
    // Reverse winding relative to the top view. Open plates must be selectable from both sides.
    const int openPlate = legacy.modellingModel.addTriangleNode("open plate", {2,0,0}, {2,1,0}, {3,0,0});
    const int twoAnchor = legacy.modellingModel.addMeshSolidNode("two-anchor plate", "Solid body",
        {{4,0,0}, {4,1,0}, {5,0,0}}, {{0,1,2}}, {{0,"A",{4,0,0}}, {0,"B",{5,0,0}}});
    const QString legacyPath = QDir(projectDir.path()).filePath(QStringLiteral("legacy.cgcs"));
    check(gt::io::ProjectFileService::saveProjectWorkspace(legacyPath, legacy, &loadError), "save structure-only fixture");
    const auto messagesBefore = messageBoxTexts.size();
    check(window.loadProjectFromPath(legacyPath, &loadError), "open structure-only fixture");
    drainEvents();
    const int oldObject = objectForBody(oldBlock);
    check(oldObject > 0 && bench->objects().size() == 1 && (window.*member(HiddenOwners())).contains(oldBlock),
          "a legacy closed body is immediately editable when loading in the geometry tab");
    const auto* plateNode = model.findGeneralizedNode(openPlate);
    check(plateNode && plateNode->geometryLink.isEmpty() && !(window.*member(HiddenOwners())).contains(openPlate),
          "an open plate remains visible as a structural mesh");
    {
        const auto originalPlate = *plateNode;
        layer->setViewPreset(gt::geometry::GeometryViewLayer::ViewPreset::Top);
        layer->fitAll();
        drainEvents();
        const auto originalOptions = view->displayOptions();
        const auto originalRender = view->renderSettings();
        auto options = originalOptions;
        auto render = originalRender;
        options.showSolidEdges = false;
        render.mode = gt::rendering::RenderMode::Wireframe;
        view->setRenderSettings(render);
        view->setDisplayOptions(options);
        const auto meshHit = [&]() { return layer->pickAt(layer->worldToScreen({4.25f,0.35f,0.f})); };
        const int lineId = layer->pickAt(layer->worldToScreen({4.5f,0.f,0.f}));
        const auto* line = bench->findObject(lineId);
        check(twoAnchor > 0 && line && line->bodyNodeId == twoAnchor && meshHit() == 0,
              "wireframe picks the displayed link and ignores its hidden surface");
        options.showSolidEdges = true;
        view->setDisplayOptions(options);
        check(meshHit() == lineId, "enabling rigid body 3D picks the original mesh surface");
        options.showEntities = false;
        view->setDisplayOptions(options);
        check(meshHit() == 0, "hidden original meshes do not intercept hits");
        QKeyEvent selectAll(QEvent::KeyPress, Qt::Key_A, Qt::ControlModifier);
        check(bench->handleKeyPress(&selectAll) && !bench->selectedObjectIds().contains(lineId),
              "select all excludes hidden meshes");
        options.showEntities = true;
        options.showSolidEdges = false;
        view->setDisplayOptions(options);
        render.mode = gt::rendering::RenderMode::Presentation;
        view->setRenderSettings(render);
        check(meshHit() == lineId, "presentation picks the full mesh after a schematic view");
        check(bench->handleKeyPress(&selectAll) && bench->selectedObjectIds().size() == 3
                  && bench->selectedObjectIds().contains(lineId), "select all includes visible meshes and solids");
        bench->setSelectedObjectIds({});
        view->setRenderSettings(originalRender);
        view->setDisplayOptions(originalOptions);
        // Pick inside the open triangle, away from corners, edges, and the closed block.
        const QPointF inside = layer->worldToScreen({2.25f, 0.25f, 0.f});
        const QPointF gap = layer->worldToScreen({1.25f, 0.25f, 0.f});
        const int plateId = layer->pickAt(inside);
        const auto* picked = bench->findObject(plateId);
        check(plateId != 0 && picked && picked->bodyNodeId == openPlate,
              "a retained mesh hit resolves to the structural owner");
        click(*view, inside);
        check(bench->selectedObjectIds() == QList<int>{plateId}, "click selects a retained mesh");
        click(*view, gap);
        check(bench->selectedObjectIds().isEmpty(), "clicking empty space clears the retained mesh selection");
        layer->handleBoxSelection(QRectF(inside - QPointF(3,3), inside + QPointF(3,3)), true, Qt::NoModifier);
        check(bench->selectedObjectIds() == QList<int>{plateId}, "crossing box selects a retained mesh by its face");
        layer->handleClick(layer->worldToScreen({0,0,0.5f}), Qt::ControlModifier);
        check(bench->selectedObjectIds().size() == 2 && layer->selectedIds().contains(plateId)
                  && layer->selectedIds().contains(oldObject), "mixed mesh and solid selection");
        check(!bench->executeCommand("erase", {{"objects", QVariant::fromValue(bench->selectedObjectIds())}})
                  && bench->findObject(oldObject), "a CAD command cannot partially erase a mixed selection");
        layer->handleClick(inside, Qt::ControlModifier);
        check(bench->selectedObjectIds() == QList<int>{oldObject}, "Ctrl toggles the mesh without losing the solid");
        click(*view, gap);
        const auto* after = model.findGeneralizedNode(openPlate);
        check(after && after->geometryLink.isEmpty() && after->meshVertices == originalPlate.meshVertices
                  && after->meshFaces == originalPlate.meshFaces && bench->objects().size() == 1
                  && bench->selectedObjectIds().isEmpty() && !(window.*member(ProjectDirty())),
              "mesh selection leaves the structural mesh and persistent geometry unchanged");
    }
    modellingTab->click();
    geometryTab->click();
    drainEvents();
    check(messageBoxTexts.size() == messagesBefore && !(window.*member(ProjectDirty())) && !(window.*member(UndoStep()))()
          && objectForBody(oldBlock) == oldObject, "opening and revisiting geometry is silent, clean and adds no undo record");

    // 只残留结构端关联的旧文件应恢复实体；正常删除几何实体仍需删除对应的结构刚体。
    legacy.modellingModel = model;
    check(gt::io::ProjectFileService::saveProjectWorkspace(legacyPath, legacy, &loadError)
          && window.loadProjectFromPath(legacyPath, &loadError), "open a model with missing geometry state");
    drainEvents();
    const int recovered = objectForBody(oldBlock);
    check(recovered > 0 && model.findGeneralizedNode(oldBlock) && !(window.*member(ProjectDirty())),
          "a missing saved solid is rebuilt without deleting its structural owner");
    check(bench->executeCommand("erase", {{"objects", ids({recovered})}}), "erase a derived solid");
    drainEvents();
    check(!model.findGeneralizedNode(oldBlock) && bench->objects().empty() && model.findGeneralizedNode(openPlate),
          "explicit deletion stays deleted and preserves unrelated open meshes");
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
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-GeometryMainWindow"));
    QCoreApplication::setApplicationName(QStringLiteral("GeometryMainWindow"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    if (argc > 1) {
        shotDir = QString::fromLocal8Bit(argv[1]);
        QDir().mkpath(shotDir);
    }
    try {
        MainWindow window;
        window.resize(1600, 960);
        window.show();
        drainEvents(300);
        autoAcceptMessageBoxes(&window);
        run(window);
        std::cout << "GeometryMainWindowTests passed " << checks << " checks\n";
        std::_Exit(0);  // 关闭窗口会弹出保存提示
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        std::_Exit(1);
    }
}
