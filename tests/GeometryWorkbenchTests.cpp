// 形状库 / 刚体子节点编辑 / 几何工作区（几何工作台 + 主绘图区里的几何显示层）的集成测试（链接 Release 目标文件）。
// 构建运行：python tests/run_solid_modeling_integration_tests.py [--shots 输出目录]
#include "SceneViewportWidget.h"
#include "dialogs/SubnodeEditorDialog.h"
#include "geometry/GeometryBodyLink.h"
#include "geometry/GeometryViewLayer.h"
#include "geometry/GeometryWorkbench.h"
#include "io/ProjectFileService.h"
#include "managers/SubnodeEditManager.h"
#include "model/GuiModel.h"
#include "modelling/ShapeLibraryService.h"
#include "modelling/SolidFromMesh.h"
#include "rendering/MeshShading.h"
#include "ui/CgcsIcon.h"

#include <QApplication>
#include <QCheckBox>
#include <QKeyEvent>
#include <QLineEdit>
#include <QListWidget>
#include <QPlainTextEdit>
#include <QDir>
#include <QEventLoop>
#include <QJsonObject>
#include <QMouseEvent>
#include <QPushButton>
#include <QSurfaceFormat>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>

namespace {

QPointF screenOf(SceneViewportWidget& view, const QVector3D& point);
template<auto Rect, auto Frame, auto Project> struct ProjectAccess {
    friend QPointF screenOf(SceneViewportWidget& view, const QVector3D& point) {
        const auto rect = (view.*Rect)();
        const auto frame = (view.*Frame)(rect);
        return (view.*Project)(point, rect, frame.scale, frame.center);
    }
};
template struct ProjectAccess<&SceneViewportWidget::currentSafeRect,
                              &SceneViewportWidget::computeProjectionFrame,
                              &SceneViewportWidget::projectPoint>;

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

void mouse(SceneViewportWidget& view, QEvent::Type type, QPointF point, Qt::MouseButton changed, Qt::MouseButtons held,
           Qt::KeyboardModifiers modifiers = Qt::NoModifier) {
    QMouseEvent event(type, point, view.mapToGlobal(point.toPoint()), changed, held, modifiers);
    QApplication::sendEvent(&view, &event);
}

void click(SceneViewportWidget& view, QPointF point) {
    mouse(view, QEvent::MouseMove, point, Qt::NoButton, Qt::NoButton);
    mouse(view, QEvent::MouseButtonPress, point, Qt::LeftButton, Qt::LeftButton);
    mouse(view, QEvent::MouseButtonRelease, point, Qt::LeftButton, Qt::NoButton);
}

void drainEvents(int ms = 30) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

void shoot(QWidget& widget, const QString& name) {
    if (shotDir.isEmpty()) {
        return;
    }
    drainEvents(80);
    widget.grab().save(QDir(shotDir).filePath(name));
}

void shootViewport(SceneViewportWidget& view, const QString& name) {
    if (shotDir.isEmpty()) {
        return;
    }
    drainEvents(80);
    view.grabFramebuffer().save(QDir(shotDir).filePath(name));
}

int interactiveCount(const gt::model::GuiModel& model, int nodeId) {
    return static_cast<int>(model.interactiveSubnodeIdsForOwner(nodeId).size());
}

// 几何工作台 + 主绘图区（显示层挂在绘图区上），与主窗口里一样：绘图区在上、命令栏在下。
struct Bench {
    gt::model::GuiModel model;
    QWidget window;
    SceneViewportWidget* view = nullptr;
    gt::geometry::GeometryViewLayer layer;
    gt::geometry::GeometryWorkbench workbench{&layer};

    Bench() {
        auto* layout = new QVBoxLayout(&window);
        layout->setContentsMargins(0, 0, 0, 0);
        layout->setSpacing(0);
        view = new SceneViewportWidget(&window);
        view->setGuiModel(&model);
        view->setGeometryLayer(&layer);
        layout->addWidget(view, 1);
        layout->addWidget(workbench.commandBar(), 0);
        workbench.commandBar()->setFixedHeight(120);
        window.resize(1240, 820);
        window.show();
        drainEvents(120);
        workbench.setActive(true);
        drainEvents(60);
    }
};

// 测试里沿用旧预览视图的操作方式：坐标换算走几何层，鼠标事件发给主绘图区。
struct Preview {
    Bench* bench = nullptr;
    QPointF worldToScreen(const QVector3D& point) const { return bench->layer.worldToScreen(point); }
    void fitAll() { bench->layer.fitAll(); }
    double pixelsPerUnit() const { return bench->layer.pixelsPerUnit(); }
    void setViewPreset(gt::geometry::GeometryViewLayer::ViewPreset preset) { bench->layer.setViewPreset(preset); }
    QList<int> itemsInRect(const QRectF& rect, bool crossing) const { return bench->layer.itemsInRect(rect, crossing); }
    QPoint mapToGlobal(const QPoint& point) const { return bench->view->mapToGlobal(point); }
    QPointF mapToGlobal(const QPointF& point) const { return bench->view->mapToGlobal(point); }
    int width() const { return bench->view->width(); }
    int height() const { return bench->view->height(); }
    QWidget* widget() const { return bench->view; }
};

// —— 模型层：网格实体、子节点停用级联、基本形体转换 ——
void testModelLayer() {
    context = "mesh solid node";
    gt::model::GuiModel model;
    gt::modelling::MeshSolid torus;
    check(gt::modelling::buildLibraryShape(QStringLiteral("torus"), {0, 0, 0, 3.0, 0.5, 24, 8}, QVector3D(0, 0, 1), &torus),
          "torus builds");
    const int torusId = model.addMeshSolidNode(QStringLiteral("T"), torus.kind, torus.vertices, torus.faces,
                                               gt::modelling::anchorsAsSubnodes(torus), 0.0f, 7850.0);
    const gt::model::GeneralizedNode* node = model.findGeneralizedNode(torusId);
    check(node != nullptr && node->kind == QStringLiteral("Torus"), "torus node kind");
    check(node->subnodes.size() == 1 + 24 * 8, "torus subnodes = centre + grid");
    check(interactiveCount(model, torusId) == static_cast<int>(node->subnodes.size()), "all torus subnodes interactive");
    const double expectedVolume = gt::model::generalizedNodeMeshVolume(*node);
    check(std::abs(gt::model::generalizedNodeEffectiveMass(*node) - 7850.0 * expectedVolume) < 1e-6 * 7850.0,
          "mass from mesh volume and density");
    check(gt::model::isMeshSolidKind(node->kind) && !gt::model::isPrimitiveRigidBodyKind(node->kind), "kind helpers");

    context = "deactivate cascades";
    const int anchor = node->subnodes[5].id;
    // 之后再加节点会让节点数组重新分配，node 指针失效。
    node = nullptr;
    const int single = model.addSingleNode(QStringLiteral("S"), QVector3D(10, 0, 0));
    const int singleSubnode = model.findGeneralizedNode(single)->subnodes.front().id;
    const int elementId = model.addElement(QStringLiteral("cable"), std::vector<int>{anchor, singleSubnode}, 1,
                                           QStringLiteral("Cable"), 1000.0, 5.0);
    check(elementId > 0, "element to torus subnode");
    const int loadGroup = model.addLoadGroup(QStringLiteral("G"));
    check(model.addPointLoad(QStringLiteral("load"), anchor, loadGroup, QVector3D(0, 0, -1)) > 0,
          "point load on torus subnode");
    const gt::model::SubnodeDependencySummary dependencies = model.subnodeDependencies({anchor});
    check(dependencies.lineElements == 1 && dependencies.loads >= 1,
          "dependency summary: lines=" + std::to_string(dependencies.lineElements) + " loads=" + std::to_string(dependencies.loads)
              + " total=" + std::to_string(dependencies.total()));
    check(model.setSubnodesActive({anchor}, false) == 1, "one subnode deactivated");
    check(!model.isInteractiveSubnode(anchor), "deactivated subnode not interactive");
    check(model.findElement(elementId) == nullptr, "element removed with deactivated subnode");
    check(model.subnodeDependencies({anchor}).total() == 0, "no references remain");
    const QVector<int> ids = model.interactiveSubnodeIdsForOwner(torusId);
    check(!ids.contains(anchor), "topology anchors exclude the deactivated subnode");
    check(model.findSubnode(anchor) != nullptr, "deactivated subnode keeps its coordinate");
    check(model.setSubnodesActive({anchor}, false) == 0, "deactivating twice changes nothing");
    check(model.setSubnodesActive({anchor}, true) == 1 && model.isInteractiveSubnode(anchor), "re-activate");

    context = "STL-style anchors";
    const int stl = model.addStlNode(QStringLiteral("stl"), QString(), {QVector3D(0, 0, 0)}, torus.vertices, torus.faces,
                                     {QVector3D(0, 0, 0), QVector3D(1, 0, 0)}, {true, false});
    const auto& stlNode = *model.findGeneralizedNode(stl);
    check(model.isInteractiveSubnode(stlNode.subnodes[0].id) && !model.isInteractiveSubnode(stlNode.subnodes[1].id),
          "STL mask drives interactivity");
    check(model.setSubnodesActive({stlNode.subnodes[0].id}, false) == 1
              && !model.isInteractiveSubnode(model.findGeneralizedNode(stl)->subnodes[0].id),
          "deactivating clears the STL anchor mask too");
    check(model.setSubnodesActive({model.findGeneralizedNode(stl)->subnodes[1].id}, true) == 1
              && model.isInteractiveSubnode(model.findGeneralizedNode(stl)->subnodes[1].id),
          "activating an unselected STL anchor");

    context = "add subnode to primitive";
    const int cylinder = model.addCylinderNode(QStringLiteral("C"), QVector3D(0, 0, 0), 1.0, 2.0, 12);
    const std::size_t meshVertices = model.findGeneralizedNode(cylinder)->meshVertices.size();
    const std::size_t subnodes = model.findGeneralizedNode(cylinder)->subnodes.size();
    const double cylinderVolume = gt::model::generalizedNodeMeshVolume(*model.findGeneralizedNode(cylinder));
    QString error;
    const int added = model.addSubnodeToGeneralizedNode(cylinder, QStringLiteral("Lug"), gt::math::Vector3(1.0, 0.0, 1.0), &error);
    check(added > 0, "subnode added: " + error.toStdString());
    const gt::model::GeneralizedNode* converted = model.findGeneralizedNode(cylinder);
    check(converted->kind == QStringLiteral("Solid body"), "primitive converted to Solid body");
    check(converted->meshVertices.size() == meshVertices && converted->subnodes.size() == subnodes + 1, "mesh kept, one more subnode");
    check(std::abs(gt::model::generalizedNodeMeshVolume(*converted) - cylinderVolume) < 1e-9, "volume unchanged");
    check(model.isInteractiveSubnode(added) && converted->subnodes.back().name == QStringLiteral("Lug"), "new subnode active");
    check(model.translateGeneralizedNode(cylinder, QVector3D(0, 0, 5)), "translate converted body");
    check(std::abs(model.findSubnode(added)->localCoord.z() - 6.0f) < 1e-5f
              && std::abs(model.findGeneralizedNode(cylinder)->meshVertices.front().z() - 5.0f) < 1e-5f,
          "new subnode and mesh move together");
    check(model.addSubnodeToGeneralizedNode(cylinder, QString(), gt::math::Vector3(0.0, 1.0, 5.5), &error) > 0,
          "second subnode on converted body");
    check(!model.canEditSubnodesOf(single) && model.addSubnodeToGeneralizedNode(single, QString(), gt::math::Vector3::Zero(), &error) == 0,
          "single nodes cannot get subnodes");
    check(model.removeSubnode(added) && model.findSubnode(added) == nullptr, "remove a subnode from a mesh solid");

    context = "sphere orientation fix";
    const int sphere = model.addSphereNode(QStringLiteral("Sp"), QVector3D(0, 0, 0), 2.0, 6, 12);
    const double sphereVolume = gt::model::generalizedNodeMeshVolume(*model.findGeneralizedNode(sphere));
    std::cout << "  sphere mesh volume " << sphereVolume << " (inscribed polyhedron of 33.51)\n";
    check(sphereVolume > 29.0 && sphereVolume < 33.6, "sphere faces consistently outward");
}

// —— 三维实体建模对话框 ——
void testWorkbenchCommands() {
    context = "geometry workbench";
    Bench bench;
    auto& dialog = bench.workbench;
    QString message;
    const auto vec = [](float x, float y, float z) { return QVariant::fromValue(QVector3D(x, y, z)); };
    const auto ids = [](std::initializer_list<int> list) { return QVariant::fromValue(QList<int>(list)); };
    check(dialog.executeCommand(QStringLiteral("box"), {{QStringLiteral("base"), vec(0, 0, 0)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                        {QStringLiteral("lx"), 4.0}, {QStringLiteral("ly"), 4.0}, {QStringLiteral("h"), 0.5}},
                                &message),
          "box: " + message.toStdString());
    const int plate = dialog.objects().back().id;
    check(dialog.executeCommand(QStringLiteral("CYL"), {{QStringLiteral("base"), vec(0, 0, -1)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                        {QStringLiteral("r"), 0.6}, {QStringLiteral("h"), 3.0}},
                                &message),
          "cylinder via alias");
    const int hole = dialog.objects().back().id;
    check(dialog.executeCommand(QStringLiteral("subtract"), {{QStringLiteral("base"), ids({plate})}, {QStringLiteral("tools"), ids({hole})}},
                                &message),
          "subtract: " + message.toStdString());
    check(dialog.objects().size() == 1 && dialog.objects().front().id == plate, "subtract keeps base, consumes tool");
    const double plateVolume = gt::modelling::solid::properties(dialog.objects().front().shape).volume;
    check(std::abs(plateVolume - (8.0 - std::numbers::pi * 0.36 * 0.5)) < 1e-6, "plate with hole volume");

    // 扫掠：矩形管截面沿螺旋线（弹簧）。
    check(dialog.executeCommand(QStringLiteral("circle"), {{QStringLiteral("base"), vec(0, 0, 0)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                           {QStringLiteral("r"), 0.08}},
                                &message),
          "circle profile");
    const int circle = dialog.objects().back().id;
    check(dialog.executeCommand(QStringLiteral("helix"), {{QStringLiteral("base"), vec(0, 0, 0.5)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                          {QStringLiteral("r"), 1.2}, {QStringLiteral("pitch"), 0.4}, {QStringLiteral("turns"), 3.0}},
                                &message),
          "helix path");
    const int helix = dialog.objects().back().id;
    check(dialog.executeCommand(QStringLiteral("sweep"), {{QStringLiteral("profile"), ids({circle})}, {QStringLiteral("path"), ids({helix})},
                                                          {QStringLiteral("align"), true}, {QStringLiteral("frenet"), true}, {QStringLiteral("delete"), true}},
                                &message),
          "sweep: " + message.toStdString());
    check(dialog.objects().size() == 2, "sweep consumed profile and path");
    const int spring = dialog.objects().back().id;

    // 拉伸带倾斜角 + 圆角。
    check(dialog.executeCommand(QStringLiteral("polygon"), {{QStringLiteral("base"), vec(6, 0, 0)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                            {QStringLiteral("n"), 6}, {QStringLiteral("r"), 1.0}},
                                &message),
          "hexagon");
    const int hexagon = dialog.objects().back().id;
    check(dialog.executeCommand(QStringLiteral("EXT"), {{QStringLiteral("profiles"), ids({hexagon})}, {QStringLiteral("h"), 1.5},
                                                        {QStringLiteral("taper"), 10.0}, {QStringLiteral("dirMode"), 0},
                                                        {QStringLiteral("delete"), true}},
                                &message),
          "tapered extrude: " + message.toStdString());
    const int frustum = dialog.objects().back().id;
    check(dialog.executeCommand(QStringLiteral("fillet"), {{QStringLiteral("solids"), ids({frustum})}, {QStringLiteral("r"), 0.05}}, &message),
          "fillet: " + message.toStdString());
    check(dialog.executeCommand(QStringLiteral("array"), {{QStringLiteral("objects"), ids({frustum})}, {QStringLiteral("mode"), 1},
                                                          {QStringLiteral("count"), 3}, {QStringLiteral("center"), vec(0, 0, 0)},
                                                          {QStringLiteral("axis"), vec(0, 0, 1)}, {QStringLiteral("angle"), 360.0},
                                                          {QStringLiteral("fuse"), false}},
                                &message),
          "polar array: " + message.toStdString());
    check(dialog.objects().size() == 5, "array added two copies");

    context = "undo/redo";
    const std::size_t before = dialog.objects().size();
    check(dialog.undo() && dialog.objects().size() == before - 2, "undo array");
    check(dialog.redo() && dialog.objects().size() == before, "redo array");

    context = "command line";
    dialog.submitCommandLine(QStringLiteral("rev"));
    check(dialog.currentCommand() == QStringLiteral("revolve"), "REV activates revolve");
    dialog.submitCommandLine(QStringLiteral("box"));
    check(dialog.currentCommand() == QStringLiteral("box"), "BOX activates box");

    context = "rigid bodies";
    // 实体即刚体：主窗口按刚体设置由实体生成刚体（这里直接调用同一个 buildBody）。
    gt::model::GuiModel structure;
    const auto makeBody = [&](int objectId) {
        const auto* object = dialog.findObject(objectId);
        const gt::geometry::BuiltBody body =
            gt::geometry::buildBody(object->shape, dialog.rigidBodySettings(), gt::geometry::RigidTransform(), {objectId}, {object->revision});
        check(body.ok(), "body built: " + body.error.toStdString());
        std::vector<gt::model::Subnode> anchors;
        for (std::size_t index = 0; index < body.anchorPoints.size(); ++index) {
            gt::model::Subnode anchor;
            anchor.name = body.anchorNames[index];
            anchor.preciseLocalCoord = body.anchorPoints[index];
            anchors.push_back(anchor);
        }
        const int node = structure.addMeshSolidNode(QStringLiteral("Body"), QStringLiteral("Solid body"), body.vertices, body.faces, anchors,
                                                    0.0f, 0.0, body.faceGroups);
        structure.setGeometryLink(node, body.link.toJson());
        return node;
    };
    const int plateNode = makeBody(plate);
    const gt::model::GeneralizedNode& plateBody = *structure.findGeneralizedNode(plateNode);
    check(plateBody.subnodes.size() >= 8 + 24 + 2, "plate anchors: 8 corners + 2 hole rings + 2 centres");
    double meshVolume = 0.0;
    for (const auto& face : plateBody.meshFaces) {
        const auto& v = plateBody.meshVertices;
        meshVolume += QVector3D::dotProduct(v[face[0]], QVector3D::crossProduct(v[face[1]], v[face[2]])) / 6.0;
    }
    check(std::abs(meshVolume - plateVolume) < 0.01 * plateVolume, "body mesh outward and closed");
    check(plateBody.meshFaceGroups.size() == plateBody.meshFaces.size(), "body carries B-rep face groups");
    gt::geometry::BodyLink link;
    gt::geometry::RigidTransform pose;
    double residual = 1.0;
    check(gt::geometry::BodyLink::fromJson(plateBody.geometryLink, &link) && link.objectIds == QList<int>{plate}
              && gt::geometry::recoverTransform(plateBody, link, &pose, &residual) && pose.isIdentity(1e-6),
          "link recovers the identity pose from the mesh");
    {
        // 刚体在建模中被镜像（x → 4 - x）：恢复出含镜像的变换，几何实体按它变换后与刚体网格重合。
        gt::model::GeneralizedNode mirrored = plateBody;
        for (QVector3D& vertex : mirrored.meshVertices) {
            vertex.setX(4.0f - vertex.x());
        }
        gt::geometry::RigidTransform mirrorPose;
        double mirrorResidual = 1.0;
        check(gt::geometry::recoverTransform(mirrored, link, &mirrorPose, &mirrorResidual)
                  && gt::geometry::transformTrusted(mirrored, mirrorResidual) && !mirrorPose.isProper(),
              "a mirrored body gives a trusted improper transform");
        const auto moved = gt::modelling::solid::transformedRigid(dialog.findObject(plate)->shape, mirrorPose.rotation, mirrorPose.translation);
        const auto props = gt::modelling::solid::properties(moved.shape);
        const auto original = gt::modelling::solid::properties(dialog.findObject(plate)->shape);
        check(moved.ok() && std::abs(props.volume - original.volume) < 1e-6 * original.volume
                  && std::abs(props.boundsMin.x() - (4.0f - original.boundsMax.x())) < 1e-4f,
              "the solid mirrored the same way keeps its volume and lands on the body");
        const gt::geometry::BuiltBody rebuilt =
            gt::geometry::buildBody(dialog.findObject(plate)->shape, dialog.rigidBodySettings(), mirrorPose, {plate}, {1});
        double rebuiltVolume = 0.0;
        for (const auto& face : rebuilt.faces) {
            const auto& v = rebuilt.vertices;
            rebuiltVolume += QVector3D::dotProduct(v[face[0]], QVector3D::crossProduct(v[face[1]], v[face[2]])) / 6.0;
        }
        check(rebuiltVolume > 0.0 && std::abs(rebuiltVolume - plateVolume) < 0.01 * plateVolume, "a body rebuilt under a mirror stays outward");
    }
    {
        // 弹簧曲面：带 B-rep 面分组，显示时只画真实棱边（两端圆），曲面上不再出现网格线。
        const gt::model::GeneralizedNode& springBody = *structure.findGeneralizedNode(makeBody(spring));
        const auto shading = gt::rendering::computeMeshShading(springBody.meshVertices, springBody.meshFaces, springBody.meshFaceGroups);
        std::cout << "  spring: " << springBody.meshFaces.size() << " triangles, " << shading.edges.size() << " display edges\n";
        check(springBody.meshFaces.size() <= 20000, "spring mesh within triangle budget");
        check(!shading.edges.empty() && shading.edges.size() * 40 < springBody.meshFaces.size(), "spring shows only its B-rep edges");
    }
    check(!dialog.executeCommand(QStringLiteral("rigid"), {{QStringLiteral("objects"), ids({plate})}}, &message)
              && !dialog.activateCommand(QStringLiteral("insert")) && !dialog.activateCommand(QStringLiteral("sync")),
          "no generate/insert/sync body commands");
    {
        // 共用撤销：设置了撤销接口后，命令的撤销记录交给主窗口。
        int pushes = 0;
        int undos = 0;
        gt::geometry::GeometryWorkbench::Snapshot saved;
        dialog.setUndoHandlers([&]() { ++pushes; saved = dialog.snapshot(); },
                               [&]() { ++undos; dialog.restoreSnapshot(saved); return true; }, [&]() { return false; });
        const std::size_t count = dialog.objects().size();
        dialog.executeCommand(QStringLiteral("sphere"), {{QStringLiteral("base"), vec(20, 0, 0)}, {QStringLiteral("r"), 1.0}});
        check(pushes == 1 && dialog.objects().size() == count + 1, "a command records one undo step with the host");
        check(dialog.undo() && undos == 1 && dialog.objects().size() == count, "undo goes through the host");
        dialog.setUndoHandlers({}, {}, {});
    }

    context = "ribbon commands";
    const auto commands = gt::geometry::GeometryWorkbench::ribbonCommands();
    bool allIcons = true;
    for (const auto& command : commands) {
        allIcons = allIcons && !gt::ui::cgcsIcon(command.iconKey).isNull() && !command.toolTip.isEmpty();
    }
    std::cout << "  ribbon commands: " << commands.size() << "\n";
    check(commands.size() == 43 && allIcons, "43 modelling commands, all with icons and tooltips");
    dialog.openRigidBodySettings();
    drainEvents();
    QWidget* settingsWindow = nullptr;
    for (QWidget* widget : QApplication::topLevelWidgets()) {
        if (widget->objectName() == QStringLiteral("rigidBodySettings") && widget->isVisible()) {
            settingsWindow = widget;
        }
    }
    check(settingsWindow != nullptr, "rigid body settings window opens");
    shoot(*settingsWindow, QStringLiteral("rigid_body_settings.png"));
    settingsWindow->hide();
    dialog.setSelectedObjectIds({frustum});
    shoot(bench.window, QStringLiteral("geometry_workbench.png"));

    context = "save and load";
    const QJsonObject state = dialog.saveState();
    gt::geometry::GeometryViewLayer otherLayer;
    gt::geometry::GeometryWorkbench other(&otherLayer);
    check(other.loadState(state), "workspace state loads");
    check(other.objects().size() == dialog.objects().size(), "all objects restored");
    for (std::size_t index = 0; index < other.objects().size(); ++index) {
        const auto& a = dialog.objects()[index];
        const auto& b = other.objects()[index];
        check(a.id == b.id && a.name == b.name && a.revision == b.revision && a.shape.kind() == b.shape.kind()
                  && std::abs(gt::modelling::solid::properties(a.shape).volume - gt::modelling::solid::properties(b.shape).volume) < 1e-9,
              ("object " + a.name.toStdString() + " restored").c_str());
    }
    check(other.executeCommand(QStringLiteral("box"), {{QStringLiteral("base"), vec(20, 0, 0)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                       {QStringLiteral("lx"), 1.0}, {QStringLiteral("ly"), 1.0}, {QStringLiteral("h"), 1.0}})
              && other.objects().back().id > dialog.objects().back().id
              && other.objects().back().revision > dialog.objects().back().revision,
          "ids and revisions continue after loading");
}

// —— 交互式命令（AutoCAD 式提示、键入与鼠标拾取）——
void previewClick(Preview& preview, const QPointF& position) {
    QMouseEvent move(QEvent::MouseMove, position, preview.mapToGlobal(position.toPoint()), Qt::NoButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(preview.widget(), &move);
    QMouseEvent press(QEvent::MouseButtonPress, position, preview.mapToGlobal(position.toPoint()), Qt::LeftButton, Qt::LeftButton,
                      Qt::NoModifier);
    QApplication::sendEvent(preview.widget(), &press);
    QMouseEvent release(QEvent::MouseButtonRelease, position, preview.mapToGlobal(position.toPoint()), Qt::LeftButton, Qt::NoButton,
                        Qt::NoModifier);
    QApplication::sendEvent(preview.widget(), &release);
}

void previewHover(Preview& preview, const QPointF& position) {
    QMouseEvent move(QEvent::MouseMove, position, preview.mapToGlobal(position.toPoint()), Qt::NoButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(preview.widget(), &move);
}

bool nearVector(const QVector3D& a, const QVector3D& b, float tolerance) {
    return (a - b).length() <= tolerance;
}

void testInteractiveModeling() {
    context = "interactive commands";
    Bench bench;
    auto& dialog = bench.workbench;
    namespace solid = gt::modelling::solid;
    const auto lastProps = [&dialog]() { return solid::properties(dialog.objects().back().shape); };
    const auto prompt = [&dialog]() { return dialog.currentPrompt().toStdString(); };

    // 圆柱：全键入。
    check(dialog.activateCommand(QStringLiteral("CYL")) && dialog.sessionActive(), "CYL starts an interactive command");
    check(dialog.currentPrompt().contains(QStringLiteral("指定底面中心点")), "asks for the base centre: " + prompt());
    dialog.submitCommandLine(QStringLiteral("1,2,0"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定底面半径")) && dialog.currentPrompt().contains(QStringLiteral("<")),
          "then the radius with a default: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0.5"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定高度")), "then the height: " + prompt());
    dialog.submitCommandLine(QStringLiteral("3"));
    check(!dialog.sessionActive() && dialog.objects().size() == 1, "cylinder created, command ends");
    check(std::abs(lastProps().volume - std::numbers::pi * 0.25 * 3.0) < 1e-6
              && nearVector(lastProps().centroid, QVector3D(1, 2, 1.5f), 1e-4f),
          "cylinder geometry from typed values");
    const int cylinder = dialog.objects().back().id;

    // 长方体：平面坐标 + 相对坐标 + 回车取默认高度（参数面板默认 1）。
    dialog.activateCommand(QStringLiteral("box"));
    dialog.submitCommandLine(QStringLiteral("0,0"));
    dialog.submitCommandLine(QStringLiteral("@4,2"));
    check(dialog.currentPrompt().contains(QStringLiteral("<1>")), "height default shown: " + prompt());
    dialog.submitCommandLine(QString());
    check(dialog.objects().size() == 2 && std::abs(lastProps().volume - 8.0) < 1e-9
              && nearVector(lastProps().boundsMin, QVector3D(0, 0, 0), 1e-5f) && nearVector(lastProps().boundsMax, QVector3D(4, 2, 1), 1e-5f),
          "box from corner, relative corner and default height");
    const int box = dialog.objects().back().id;
    // 负高度向下。
    dialog.activateCommand(QStringLiteral("box"));
    dialog.submitCommandLine(QStringLiteral("0,-5"));
    dialog.submitCommandLine(QStringLiteral("@1,1"));
    dialog.submitCommandLine(QStringLiteral("-2"));
    check(std::abs(lastProps().boundsMin.z() + 2.0f) < 1e-5f && std::abs(lastProps().boundsMax.z()) < 1e-5f, "negative height goes down");
    // 刚建的对象处于选中状态：E（删除）先选后命令，直接完成。
    dialog.submitCommandLine(QStringLiteral("E"));
    check(!dialog.sessionActive() && dialog.currentCommand() == QStringLiteral("erase") && dialog.objects().size() == 2,
          "E erases the pre-selected box immediately");

    // 矩形 → 拉伸（先选后命令；T 选项进入倾斜角子步骤后回到高度）。
    dialog.activateCommand(QStringLiteral("rect"));
    dialog.submitCommandLine(QStringLiteral("10,0"));
    dialog.submitCommandLine(QStringLiteral("@2,1"));
    check(dialog.objects().back().shape.kind() == solid::ShapeKind::Profile, "rectangle profile");
    dialog.activateCommand(QStringLiteral("EXT"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定拉伸高度")) && dialog.currentPrompt().contains(QStringLiteral("倾斜角(T)")),
          "selected profile skips selection; height prompt lists options: " + prompt());
    dialog.submitCommandLine(QStringLiteral("t"));
    check(dialog.currentPrompt().contains(QStringLiteral("倾斜角度")), "T opens the taper sub-step: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定拉伸高度")), "back to height after the option");
    dialog.submitCommandLine(QStringLiteral("2"));
    check(dialog.objects().back().shape.kind() == solid::ShapeKind::Solid && std::abs(lastProps().volume - 4.0) < 1e-9,
          "extruded 2x1 rectangle by 2");

    // 移动：选择已选对象，键入基点与相对第二点。
    dialog.setSelectedObjectIds({cylinder});
    dialog.activateCommand(QStringLiteral("M"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定基点")), "move with pre-selection asks for base point: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    dialog.submitCommandLine(QStringLiteral("@5,0,0"));
    for (const auto& object : dialog.objects()) {
        if (object.id == cylinder) {
            check(nearVector(solid::properties(object.shape).centroid, QVector3D(6, 2, 1.5f), 1e-4f), "cylinder moved by @5,0,0");
        }
    }

    // 复制：第二点可连续指定，回车结束。
    const std::size_t beforeCopy = dialog.objects().size();
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("CO"));
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    dialog.submitCommandLine(QStringLiteral("@0,10,0"));
    check(dialog.sessionActive() && dialog.currentPrompt().contains(QStringLiteral("指定第二个点")), "copy keeps asking for second points");
    dialog.submitCommandLine(QStringLiteral("@0,20,0"));
    dialog.submitCommandLine(QString());
    check(!dialog.sessionActive() && dialog.objects().size() == beforeCopy + 2, "two copies, Enter ends copy");

    // Esc 取消。
    const std::size_t beforeCancel = dialog.objects().size();
    dialog.activateCommand(QStringLiteral("sphere"));
    dialog.submitCommandLine(QStringLiteral("0,0,5"));
    QKeyEvent escape(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(dialog.commandInput(), &escape);
    check(!dialog.sessionActive() && dialog.objects().size() == beforeCancel, "Esc in the command line cancels the command");

    // 回车重复上一命令。
    dialog.submitCommandLine(QString());
    check(dialog.sessionActive() && dialog.currentCommand() == QStringLiteral("sphere"), "Enter repeats the last command");
    dialog.cancelSession();

    // —— 鼠标：视图中单击取点、拖动取半径/高度 ——
    Preview previewObject{&bench};
    Preview* preview = &previewObject;
    dialog.setSnapModes(false, true); // 栅格取整会改变精确断言
    preview->fitAll();
    drainEvents(50);
    dialog.activateCommand(QStringLiteral("sphere"));
    previewClick(*preview, preview->worldToScreen(QVector3D(0, -6, 0)));
    check(dialog.currentPrompt().contains(QStringLiteral("指定半径")), "click picked the centre: " + prompt());
    previewHover(*preview, preview->worldToScreen(QVector3D(1.5f, -6, 0)));
    drainEvents(20);
    shoot(bench.window, QStringLiteral("interactive_sphere_radius.png"));
    previewClick(*preview, preview->worldToScreen(QVector3D(1.5f, -6, 0)));
    check(!dialog.sessionActive(), "click on radius finishes");
    std::cout << "  sphere centre " << lastProps().centroid.x() << "," << lastProps().centroid.y() << "," << lastProps().centroid.z()
              << " volume " << lastProps().volume << "\n";
    check(nearVector(lastProps().centroid, QVector3D(0, -6, 0), 0.02f)
              && std::abs(lastProps().volume - 4.0 / 3.0 * std::numbers::pi * 3.375) < 0.05 * 14.137,
          "sphere centre and radius from clicks on the work plane");

    dialog.activateCommand(QStringLiteral("cylinder"));
    previewClick(*preview, preview->worldToScreen(QVector3D(-6, -6, 0)));
    std::cout << "  after centre click: " << prompt() << "\n";
    previewClick(*preview, preview->worldToScreen(QVector3D(-5.5f, -6, 0)));
    std::cout << "  after radius click: " << prompt() << "\n";
    // 高度：鼠标在轴线上方的屏幕位置 → 视线与轴线的公垂点。
    previewHover(*preview, preview->worldToScreen(QVector3D(-6, -6, 2.5f)));
    drainEvents(20);
    shoot(bench.window, QStringLiteral("interactive_cylinder_height.png"));
    previewClick(*preview, preview->worldToScreen(QVector3D(-6, -6, 2.5f)));
    std::cout << "  cylinder bounds z " << lastProps().boundsMin.z() << " .. " << lastProps().boundsMax.z() << "\n";
    check(std::abs(lastProps().boundsMax.z() - 2.5f) < 0.03f && std::abs(lastProps().boundsMin.z()) < 1e-4f,
          "height dragged along the axis");

    // 对象捕捉：直线起点点在长方体顶角附近 → 精确吸附到角点 (4,2,1)。
    dialog.setSelectedObjectIds({});
    dialog.activateCommand(QStringLiteral("line"));
    const QPointF corner = preview->worldToScreen(QVector3D(4, 2, 1));
    previewClick(*preview, corner + QPointF(3.0, -2.0));
    check(dialog.currentPrompt().contains(QStringLiteral("指定终点")), "line start picked");
    dialog.submitCommandLine(QStringLiteral("@1,0,0"));
    check(!dialog.sessionActive() && nearVector(lastProps().boundsMin, QVector3D(4, 2, 1), 1e-5f)
              && nearVector(lastProps().boundsMax, QVector3D(5, 2, 1), 1e-5f),
          "line starts exactly on the snapped box corner");
    // 面心：光标在长方体顶面中心附近 → 吸附到 (2,1,1)，标注“面心”。
    dialog.activateCommand(QStringLiteral("line"));
    const QPointF topFaceCentre = preview->worldToScreen(QVector3D(2, 1, 1));
    previewHover(*preview, topFaceCentre + QPointF(3.0, -2.0));
    drainEvents(20);
    check(bench.layer.overlay().snapped && bench.layer.overlay().snapLabel == QStringLiteral("面心"),
          "cursor near the top face centre snaps as 面心: " + bench.layer.overlay().snapLabel.toStdString());
    previewClick(*preview, topFaceCentre + QPointF(3.0, -2.0));
    dialog.submitCommandLine(QStringLiteral("@1,0,0"));
    check(!dialog.sessionActive() && nearVector(lastProps().boundsMin, QVector3D(2, 1, 1), 1e-5f)
              && nearVector(lastProps().boundsMax, QVector3D(3, 1, 1), 1e-5f),
          "line starts exactly on the snapped top face centre");

    // 多段线轮廓：键入 + 回车结束；样条/点序列的“放弃”。
    dialog.activateCommand(QStringLiteral("pline"));
    dialog.submitCommandLine(QStringLiteral("20,0"));
    dialog.submitCommandLine(QStringLiteral("@2,0"));
    dialog.submitCommandLine(QStringLiteral("@5,5"));
    dialog.submitCommandLine(QStringLiteral("u"));
    dialog.submitCommandLine(QStringLiteral("@0,2"));
    dialog.submitCommandLine(QString());
    check(dialog.objects().back().shape.kind() == solid::ShapeKind::Profile && std::abs(lastProps().area - 2.0) < 1e-6,
          "polyline profile with undo of the last point");

    // 并集：在选择步骤中逐个点选对象，回车结束。
    dialog.setSelectedObjectIds({});
    const std::size_t beforeUnion = dialog.objects().size();
    dialog.activateCommand(QStringLiteral("UNI"));
    check(dialog.currentPrompt().contains(QStringLiteral("选择实体")), "union asks to select solids: " + prompt());
    QList<int> solids;
    for (const auto& object : dialog.objects()) {
        if (object.shape.kind() == solid::ShapeKind::Solid && solids.size() < 2) {
            solids.push_back(object.id);
        }
    }
    dialog.sessionClickObject(solids[0]);
    dialog.sessionClickObject(solids[1]);
    check(dialog.currentPrompt().contains(QStringLiteral("已选 2 个")), "selection count in prompt: " + prompt());
    dialog.submitCommandLine(QString());
    check(!dialog.sessionActive() && dialog.objects().size() == beforeUnion - 1, "union of two clicked solids");

    // 截图：长方体第二角点的橡皮筋。
    dialog.activateCommand(QStringLiteral("box"));
    previewClick(*preview, preview->worldToScreen(QVector3D(-8, 4, 0)));
    previewHover(*preview, preview->worldToScreen(QVector3D(-5, 6, 0)));
    drainEvents(20);
    shoot(bench.window, QStringLiteral("interactive_box_corner.png"));
    dialog.cancelSession();
}

void previewDrag(Preview& preview, Qt::MouseButton button, const QPointF& from, const QPointF& to) {
    const auto send = [&preview](QEvent::Type type, const QPointF& at, Qt::MouseButton changed, Qt::MouseButtons held) {
        QMouseEvent event(type, at, preview.mapToGlobal(at.toPoint()), changed, held, Qt::NoModifier);
        QApplication::sendEvent(preview.widget(), &event);
    };
    send(QEvent::MouseButtonPress, from, button, button);
    if (from != to) {
        for (int step = 1; step <= 8; ++step) {
            send(QEvent::MouseMove, from + (to - from) * (step / 8.0), Qt::NoButton, button);
        }
    }
    send(QEvent::MouseButtonRelease, to, button, Qt::NoButton);
}

double screenDistance(const QPointF& a, const QPointF& b) {
    return std::hypot(a.x() - b.x(), a.y() - b.y());
}

// —— 旋转对象选轴（X/Y/Z、轴上第二点、两点、单击轴向指示线）、旋转成形选轴、框选、与主绘图区一致的视图导航 ——
void testRotateAxisAndNavigation() {
    namespace solid = gt::modelling::solid;
    Bench bench;
    auto& dialog = bench.workbench;
    dialog.setSnapModes(false, false);
    Preview previewObject{&bench};
    Preview* preview = &previewObject;
    const auto prompt = [&dialog]() { return dialog.currentPrompt().toStdString(); };
    const auto propsOf = [&dialog](int id) {
        for (const auto& object : dialog.objects()) {
            if (object.id == id) {
                return solid::properties(object.shape);
            }
        }
        return solid::Properties{};
    };
    // 4×2×1 长方体，角点在原点。
    dialog.activateCommand(QStringLiteral("box"));
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    dialog.submitCommandLine(QStringLiteral("@4,2"));
    dialog.submitCommandLine(QStringLiteral("1"));
    const int box = dialog.objects().back().id;
    preview->setViewPreset(gt::geometry::GeometryViewLayer::ViewPreset::Isometric);
    drainEvents(50);

    context = "view navigation";
    // 右键拖动 = 绕光标下的点旋转（顶面中心停在原处），不当作回车。
    const QVector3D topCentre(2.0f, 1.0f, 1.0f);
    const QVector3D farCorner(4.0f, 2.0f, 0.0f);
    const QPointF anchor = preview->worldToScreen(topCentre);
    const QPointF cornerBefore = preview->worldToScreen(farCorner);
    previewDrag(*preview, Qt::RightButton, anchor, anchor + QPointF(90.0, 30.0));
    check(!dialog.sessionActive(), "right-drag does not repeat the last command");
    std::cout << "  orbit anchor drift " << screenDistance(preview->worldToScreen(topCentre), anchor) << " px\n";
    check(screenDistance(preview->worldToScreen(topCentre), anchor) < 1.5, "orbit keeps the point under the cursor fixed");
    check(screenDistance(preview->worldToScreen(farCorner), cornerBefore) > 5.0, "right-drag rotated the view");
    // 中键拖动 = 平移。
    const QPointF beforePan = preview->worldToScreen(topCentre);
    previewDrag(*preview, Qt::MiddleButton, QPointF(300.0, 300.0), QPointF(340.0, 320.0));
    check(screenDistance(preview->worldToScreen(topCentre), beforePan + QPointF(40.0, 20.0)) < 1e-6, "middle-drag pans");
    // 滚轮：每格 1.12 倍，以光标为中心。
    const double ppu = preview->pixelsPerUnit();
    const QPointF wheelAt = preview->worldToScreen(topCentre);
    QWheelEvent wheel(wheelAt, preview->mapToGlobal(wheelAt), QPoint(), QPoint(0, 120), Qt::NoButton, Qt::NoModifier,
                      Qt::NoScrollPhase, false);
    QApplication::sendEvent(preview->widget(), &wheel);
    check(std::abs(preview->pixelsPerUnit() / ppu - 1.12) < 1e-6, "one wheel notch zooms by 1.12 (main viewport navigation)");
    check(screenDistance(preview->worldToScreen(topCentre), wheelAt) < 1e-3, "zoom keeps the point under the cursor");
    // 中键双击 = 全部显示。
    QMouseEvent middleDouble(QEvent::MouseButtonDblClick, QPointF(200.0, 200.0), preview->mapToGlobal(QPoint(200, 200)), Qt::MiddleButton,
                             Qt::MiddleButton, Qt::NoModifier);
    QApplication::sendEvent(preview->widget(), &middleDouble);
    QMouseEvent middleRelease(QEvent::MouseButtonRelease, QPointF(200.0, 200.0), preview->mapToGlobal(QPoint(200, 200)), Qt::MiddleButton,
                              Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(preview->widget(), &middleRelease);
    check(std::abs(preview->pixelsPerUnit() - ppu * 1.12) > 1e-6, "middle double-click fits the view");
    // 右键单击（不拖动）仍是回车：重复上一命令。
    previewDrag(*preview, Qt::RightButton, QPointF(200.0, 200.0), QPointF(200.0, 200.0));
    check(dialog.sessionActive() && dialog.currentCommand() == QStringLiteral("box"), "right click still means Enter");
    dialog.cancelSession();
    preview->setViewPreset(gt::geometry::GeometryViewLayer::ViewPreset::Isometric);
    drainEvents(50);

    context = "rotate axis selection";
    // X：绕过基点的 X 轴转 90°：(x,y,z) → (x,-z,y)。
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("RO"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定基点")), "rotate (box pre-selected) asks for the base point: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定旋转轴")) && dialog.currentPrompt().contains(QStringLiteral("X轴(X)"))
              && dialog.currentPrompt().contains(QStringLiteral("两点(2)")) && dialog.currentPrompt().contains(QStringLiteral("<Z 轴>")),
          "then the axis: X/Y/Z/two points, default Z: " + prompt());
    dialog.submitCommandLine(QStringLiteral("x"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定旋转角度")) && dialog.currentPrompt().contains(QStringLiteral("复制:关(C)")),
          "then the angle with the copy toggle: " + prompt());
    dialog.submitCommandLine(QStringLiteral("90"));
    solid::Properties props = propsOf(box);
    check(!dialog.sessionActive() && nearVector(props.boundsMin, QVector3D(0, -1, 0), 1e-4f)
              && nearVector(props.boundsMax, QVector3D(4, 0, 2), 1e-4f),
          "rotated 90 deg about X through the base point");
    dialog.undo();

    // 两点：轴线 (0,0,0)-(1,1,0)，转 180°：(x,y,z) → (y,x,-z)；基点不在轴上也绕该直线转。
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("RO"));
    dialog.submitCommandLine(QStringLiteral("2,0,0"));
    dialog.submitCommandLine(QStringLiteral("2"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定轴上第一点")) && dialog.currentPrompt().contains(QStringLiteral("<(2, 0, 0)>")),
          "two-point axis: first point defaults to the base point: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定轴上第二点")), "then the second axis point: " + prompt());
    dialog.submitCommandLine(QStringLiteral("1,1,0"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定旋转角度")), "two points complete the axis: " + prompt());
    dialog.submitCommandLine(QStringLiteral("180"));
    props = propsOf(box);
    check(nearVector(props.boundsMin, QVector3D(0, 0, -1), 1e-4f) && nearVector(props.boundsMax, QVector3D(2, 4, 0), 1e-4f),
          "rotated 180 deg about the line through two points");
    dialog.undo();

    // 轴上第二点：轴过基点与该点（此处 +Y），C 切换复制。绕 +Y 转 -90°：(x,y,z) → (-z,y,x)。
    const std::size_t beforeCopy = dialog.objects().size();
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("RO"));
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    dialog.submitCommandLine(QStringLiteral("@0,3,0"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定旋转角度")), "a second point defines the axis through the base point");
    dialog.submitCommandLine(QStringLiteral("c"));
    check(dialog.currentPrompt().contains(QStringLiteral("复制:开(C)")), "C toggles copy mode: " + prompt());
    dialog.submitCommandLine(QStringLiteral("-90"));
    check(dialog.objects().size() == beforeCopy + 1, "copy kept the original");
    props = solid::properties(dialog.objects().back().shape);
    check(nearVector(props.boundsMin, QVector3D(-1, 0, 0), 1e-4f) && nearVector(props.boundsMax, QVector3D(0, 2, 4), 1e-4f),
          "copy rotated -90 deg about Y");
    dialog.undo();

    // 鼠标：轴向步骤单击 X 指示线（离交点 40 像素），再拖动角度。
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("RO"));
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    const QPointF origin = preview->worldToScreen(QVector3D(0, 0, 0));
    QPointF xDirection = preview->worldToScreen(QVector3D(1, 0, 0)) - origin;
    xDirection /= std::hypot(xDirection.x(), xDirection.y());
    previewHover(*preview, origin + xDirection * 40.0);
    drainEvents(20);
    shoot(bench.window, QStringLiteral("interactive_rotate_axis.png"));
    previewClick(*preview, origin + xDirection * 40.0);
    check(dialog.currentPrompt().contains(QStringLiteral("指定旋转角度")) && dialog.currentPrompt().contains(QStringLiteral("复制")),
          "clicking the X gizmo line picks the X axis: " + prompt());
    previewHover(*preview, preview->worldToScreen(QVector3D(2, 0, 2)));
    drainEvents(20);
    shoot(bench.window, QStringLiteral("interactive_rotate_angle.png"));
    dialog.submitCommandLine(QStringLiteral("90"));
    props = propsOf(box);
    check(nearVector(props.boundsMin, QVector3D(0, -1, 0), 1e-4f) && nearVector(props.boundsMax, QVector3D(4, 0, 2), 1e-4f),
          "gizmo-picked X axis rotates like typed X");
    dialog.undo();

    context = "revolve axis";
    dialog.activateCommand(QStringLiteral("rect"));
    dialog.submitCommandLine(QStringLiteral("1,0"));
    dialog.submitCommandLine(QStringLiteral("@1,1"));
    dialog.activateCommand(QStringLiteral("REV"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定旋转轴起点")), "revolve asks for the axis start: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    check(dialog.currentPrompt().contains(QStringLiteral("轴向")) && dialog.currentPrompt().contains(QStringLiteral("Y轴(Y)")),
          "then the axis end point or X/Y/Z: " + prompt());
    dialog.submitCommandLine(QStringLiteral("y"));
    check(dialog.currentPrompt().contains(QStringLiteral("<360°>")), "then the angle, default 360: " + prompt());
    dialog.submitCommandLine(QString());
    std::cout << "  revolved volume " << solid::properties(dialog.objects().back().shape).volume << " (3π = 9.42478)\n";
    check(!dialog.sessionActive() && std::abs(solid::properties(dialog.objects().back().shape).volume - 3.0 * std::numbers::pi) < 1e-3,
          "rectangle x∈[1,2] revolved about Y: annulus volume 3π");
    dialog.undo();
    dialog.undo();

    context = "extrude direction option";
    dialog.activateCommand(QStringLiteral("rect"));
    dialog.submitCommandLine(QStringLiteral("10,0"));
    dialog.submitCommandLine(QStringLiteral("@2,1"));
    dialog.activateCommand(QStringLiteral("EXT"));
    check(dialog.currentPrompt().contains(QStringLiteral("方向(D)")), "extrude offers the direction option: " + prompt());
    dialog.submitCommandLine(QStringLiteral("d"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定方向的起点")), "D asks for the direction start: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    check(dialog.currentPrompt().contains(QStringLiteral("指定方向的端点")), "then the direction end: " + prompt());
    dialog.submitCommandLine(QStringLiteral("1,0,1"));
    props = solid::properties(dialog.objects().back().shape);
    check(!dialog.sessionActive() && std::abs(props.volume - 2.0) < 1e-6 && nearVector(props.boundsMax, QVector3D(13, 1, 1), 1e-4f),
          "oblique extrusion along the two points (length = distance)");
    dialog.undo();
    dialog.undo();

    context = "box selection";
    preview->fitAll();
    drainEvents(50);
    dialog.activateCommand(QStringLiteral("sphere"));
    dialog.submitCommandLine(QStringLiteral("-6,-6,0"));
    dialog.submitCommandLine(QStringLiteral("0.5"));
    preview->fitAll();
    drainEvents(50);
    dialog.setSelectedObjectIds({});
    previewDrag(*preview, Qt::LeftButton, QPointF(3.0, 3.0), QPointF(preview->width() - 4.0, preview->height() - 4.0));
    check(dialog.selectedObjectIds().size() == static_cast<qsizetype>(dialog.objects().size()), "window around everything selects all");
    dialog.setSelectedObjectIds({});
    const QPointF onBox = preview->worldToScreen(QVector3D(3.6f, 1.0f, 1.0f));
    previewDrag(*preview, Qt::LeftButton, onBox + QPointF(6.0, -6.0), onBox + QPointF(-6.0, 6.0));
    check(dialog.selectedObjectIds() == QList<int>{box}, "right-to-left crossing box touching the box selects it");
    dialog.setSelectedObjectIds({});
    previewDrag(*preview, Qt::LeftButton, onBox + QPointF(-6.0, -6.0), onBox + QPointF(6.0, 6.0));
    check(dialog.selectedObjectIds().isEmpty(), "left-to-right window not enclosing the box selects nothing");

    context = "fast clicks";
    // 快速连击的第二下是双击事件：取点不能丢（以前会被当成“全部显示”）。
    const std::size_t beforeLine = dialog.objects().size();
    dialog.activateCommand(QStringLiteral("line"));
    const QPointF p1 = preview->worldToScreen(QVector3D(0, -3, 0));
    const QPointF p2 = preview->worldToScreen(QVector3D(1, -3, 0));
    previewClick(*preview, p1);
    QMouseEvent doublePress(QEvent::MouseButtonDblClick, p2, preview->mapToGlobal(p2.toPoint()), Qt::LeftButton, Qt::LeftButton,
                            Qt::NoModifier);
    QApplication::sendEvent(preview->widget(), &doublePress);
    QMouseEvent doubleRelease(QEvent::MouseButtonRelease, p2, preview->mapToGlobal(p2.toPoint()), Qt::LeftButton, Qt::NoButton,
                              Qt::NoModifier);
    QApplication::sendEvent(preview->widget(), &doubleRelease);
    check(!dialog.sessionActive() && dialog.objects().size() == beforeLine + 1, "line from a quick double click");
}

// 停用子节点不改变刚体显示外形（简化刚体视图按全部子节点取外形）。
void testDeactivationKeepsShape() {
    context = "deactivation keeps displayed shape";
    gt::model::GuiModel model;
    const int cuboid = model.addCuboidNode(QStringLiteral("box"), QVector3D(0, 0, 1), 3, 2, 2);
    SceneViewportWidget view;
    view.resize(800, 600);
    SceneViewportWidget::DisplayOptions options = view.displayOptions();
    options.showSolidEdges = false; // 应用默认的简化刚体视图（未开“刚体 3D”）
    options.showNodes = false;      // 只比外形，不比子节点圆点
    view.setDisplayOptions(options);
    view.setGuiModel(&model);
    view.show();
    drainEvents(120);
    const QImage before = view.grabFramebuffer();
    std::vector<int> topCorners;
    for (const auto& subnode : model.findGeneralizedNode(cuboid)->subnodes) {
        if (subnode.localCoord.z() > 1.5f) {
            topCorners.push_back(subnode.id);
        }
    }
    check(topCorners.size() == 4 && model.setSubnodesActive(topCorners, false) == 4, "four top corners deactivated");
    view.setGuiModel(&model);
    drainEvents(120);
    const QImage after = view.grabFramebuffer();
    int changed = 0;
    for (int y = 0; y < std::min(before.height(), after.height()); ++y) {
        for (int x = 0; x < std::min(before.width(), after.width()); ++x) {
            const QRgb a = before.pixel(x, y);
            const QRgb b = after.pixel(x, y);
            if (std::abs(qRed(a) - qRed(b)) + std::abs(qGreen(a) - qGreen(b)) + std::abs(qBlue(a) - qBlue(b)) > 30) {
                ++changed;
            }
        }
    }
    std::cout << "  pixels changed after deactivation: " << changed << "\n";
    check(changed < 50, "rigid body outline unchanged by deactivation");
    if (!shotDir.isEmpty()) {
        after.save(QDir(shotDir).filePath(QStringLiteral("deactivated_box_simplified.png")));
    }
}

// —— 子节点编辑 + 实体放置（绘图区）——
void testViewportTools() {
    context = "subnode editor";
    gt::model::GuiModel model;
    gt::modelling::MeshSolid torus;
    gt::modelling::buildLibraryShape(QStringLiteral("torus"), {0, 0, 0, 3.0, 0.6, 24, 8}, QVector3D(0, 0, 0.6f), &torus);
    const int torusId = model.addMeshSolidNode(QStringLiteral("Torus"), torus.kind, torus.vertices, torus.faces,
                                               gt::modelling::anchorsAsSubnodes(torus));
    const int cylinderId = model.addCylinderNode(QStringLiteral("Cyl"), QVector3D(7, 0, 0), 1.0, 3.0, 16);
    SceneViewportWidget view;
    view.resize(1000, 700);
    view.setGuiModel(&model);
    view.show();
    QApplication::processEvents();
    drainEvents();

    int mutations = 0;
    SubnodeEditManager editor(model, &view, nullptr,
                              SubnodeEditManager::Callbacks{[]() { return true; }, []() {},
                                                            [&]() {
                                                                ++mutations;
                                                                view.setGuiModel(&model);
                                                            },
                                                            [](const QString&) {}, []() {}});
    editor.open(torusId);
    drainEvents();
    check(editor.isOpen() && view.pickMode() == SceneViewportWidget::PickMode::Placement, "editor enters placement picking");
    // 选择模式：单击某个子节点。
    const auto& subnodes = model.findGeneralizedNode(torusId)->subnodes;
    const int target = subnodes[3].id;
    click(view, screenOf(view, subnodes[3].localCoord));
    drainEvents();
    check(editor.dialog()->selectedSubnodeIds() == QList<int>{target}, "click selects the subnode");
    check(editor.setSelectedActive(false, false) && !model.isInteractiveSubnode(target), "deactivate via editor");
    check(mutations == 1, "mutation callback ran");
    // 添加模式：单击圆环表面（外赤道上两个网格点之间）。
    editor.dialog()->setMode(SubnodeEditorDialog::Mode::Add);
    drainEvents();
    const std::size_t before = model.findGeneralizedNode(torusId)->subnodes.size();
    const QVector3D surfacePoint(3.55f, 0.3f, 0.9f);
    click(view, screenOf(view, surfacePoint));
    drainEvents();
    check(model.findGeneralizedNode(torusId)->subnodes.size() == before + 1, "click on the body adds a subnode");
    const gt::model::Subnode& addedSubnode = model.findGeneralizedNode(torusId)->subnodes.back();
    // 新点应落在圆环表面上：到管中心圆的距离 ≈ 管半径。
    const QVector3D p = addedSubnode.localCoord - QVector3D(0, 0, 0.6f);
    const float ring = std::hypot(p.x(), p.y());
    const float tubeDistance = std::hypot(ring - 3.0f, p.z());
    std::cout << "  added subnode distance to tube centre " << tubeDistance << "\n";
    // 网格是 24×8 的多面体，表面点到管中心的距离介于 r·cos(π/8) 与 r 之间。
    check(tubeDistance > 0.6f * 0.92f - 0.01f && tubeDistance < 0.61f, "added subnode lies on the torus surface");
    shootViewport(view, QStringLiteral("subnode_editor_viewport.png"));
    if (editor.dialog() != nullptr) {
        shoot(*editor.dialog(), QStringLiteral("subnode_editor_dialog.png"));
    }
    // 基本形体：添加子节点后转为实体刚体。
    editor.open(cylinderId);
    drainEvents();
    check(editor.addSubnodeAt(QVector3D(8.0f, 0.0f, 1.5f)), "add subnode on cylinder");
    check(model.findGeneralizedNode(cylinderId)->kind == QStringLiteral("Solid body"), "cylinder converted");
    editor.close();
    drainEvents();
    check(view.pickMode() == SceneViewportWidget::PickMode::None, "closing the editor ends picking");

    context = "body sync service";
    // 生成刚体 → 连一根索 → 几何放大 → 同步：按名称对应的角点跟着移动、索仍连在同一子节点上。
    namespace solid = gt::modelling::solid;
    const solid::Result plate = solid::makeBox({QVector3D(0, 0, 0), QVector3D(0, 0, 1)}, 2.0, 1.0, 0.2);
    gt::geometry::RigidBodySettings settings;
    // 位姿：绕 Z 转 90° 后平移 (10, 0, 0)（如刚体在建模中被移动、旋转过）。
    gt::geometry::RigidTransform pose;
    pose.rotation = {0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
    pose.translation = {10.0, 0.0, 0.0};
    const gt::geometry::BuiltBody built = gt::geometry::buildBody(plate.shape, settings, pose, {1}, {1});
    check(built.ok(), "body built: " + built.error.toStdString());
    std::vector<gt::model::Subnode> anchors;
    for (std::size_t index = 0; index < built.anchorPoints.size(); ++index) {
        gt::model::Subnode anchor;
        anchor.name = built.anchorNames[index];
        anchor.preciseLocalCoord = built.anchorPoints[index];
        anchors.push_back(anchor);
    }
    const int bodyId = model.addMeshSolidNode(QStringLiteral("Plate"), QStringLiteral("Solid body"), built.vertices, built.faces, anchors);
    model.setGeometryLink(bodyId, built.link.toJson());
    // (1, 0.5, 0.2) 角点经插入变换到 (9.5, 1, 0.2)。
    int cornerId = 0;
    QString cornerName;
    for (const auto& subnode : model.findGeneralizedNode(bodyId)->subnodes) {
        if ((subnode.localCoord - QVector3D(9.5f, 1.0f, 0.2f)).length() < 1e-4f) {
            cornerId = subnode.id;
            cornerName = subnode.name;
        }
    }
    check(cornerId > 0, "corner subnode placed by the pose");
    const int ground = model.addSingleNode(QStringLiteral("G"), QVector3D(9.5f, 1.0f, 3.0f));
    const int cable = model.addElement(QStringLiteral("cable"), cornerId, model.findGeneralizedNode(ground)->subnodes.front().id, 1,
                                       QStringLiteral("Cable"), 1.0e6, 2.0);
    // 刚体被整体平移后（建模里的移动命令），同步仍按刚体当前位姿进行。
    check(model.translateGeneralizedNode(bodyId, QVector3D(0.0f, 0.0f, 1.0f)), "body moved up by 1 in the structure model");
    gt::geometry::BodyLink link;
    check(gt::geometry::BodyLink::fromJson(model.findGeneralizedNode(bodyId)->geometryLink, &link), "link parsed");
    const solid::Result bigger = solid::makeBox({QVector3D(0, 0, 0), QVector3D(0, 0, 1)}, 4.0, 1.0, 0.2);
    gt::geometry::BodySync sync = gt::geometry::syncBody(model, *model.findGeneralizedNode(bodyId), link, plate.shape, bigger.shape, {2}, link.settings);
    check(sync.ok() && sync.byName > 0 && sync.projected.empty() && sync.additions.empty() && sync.deactivateIds.empty(),
          "same topology: subnodes follow by name, nothing to report");
    check(model.replaceMeshSolidGeometry(bodyId, sync.body.vertices, sync.body.faces, sync.body.faceGroups, sync.subnodeCoords,
                                         sync.additions, sync.deactivateIds, sync.body.link.toJson()),
          "body geometry replaced");
    const gt::model::Subnode* moved = nullptr;
    for (const auto& subnode : model.findGeneralizedNode(bodyId)->subnodes) {
        if (subnode.id == cornerId) {
            moved = &subnode;
        }
    }
    std::cout << "  corner after sync " << moved->localCoord.x() << ", " << moved->localCoord.y() << ", " << moved->localCoord.z() << "\n";
    check(moved != nullptr && moved->name == cornerName && (moved->localCoord - QVector3D(9.5f, 2.0f, 1.2f)).length() < 1e-4f,
          "corner follows the longer plate in the moved, rotated body");
    check(model.findElement(cable) != nullptr && model.findElement(cable)->subnodeIds.front() == cornerId, "cable still on the corner");
    // 刚体网格被拉伸变形（不是刚体运动，也不是镜像）：同步报告对不上。
    gt::model::GuiModel stretched = model;
    std::vector<QVector3D> deformed = stretched.findGeneralizedNode(bodyId)->meshVertices;
    for (QVector3D& vertex : deformed) {
        vertex.setX(1.5f * vertex.x());
    }
    stretched.findGeneralizedNodeMutable(bodyId)->meshVertices = deformed;
    gt::geometry::BodyLink newLink;
    gt::geometry::BodyLink::fromJson(stretched.findGeneralizedNode(bodyId)->geometryLink, &newLink);
    const gt::geometry::BodySync lost =
        gt::geometry::syncBody(stretched, *stretched.findGeneralizedNode(bodyId), newLink, bigger.shape, plate.shape, {3}, newLink.settings);
    check(!lost.ok() && lost.transformLost, "a stretched body mesh can no longer be matched");
}

// —— 结构刚体接入几何后，连接点、棱柱副及驱动仍归原刚体所有 ——
void testStructureBodyLink() {
    context = "structure body link";
    namespace solid = gt::modelling::solid;
    using gt::geometry::BodyLink;
    using gt::math::Vector3;
    using gt::model::Subnode;
    gt::model::GuiModel model;
    const auto mesh = solid::tessellate(solid::makeBox({}, 2, 2, 2).shape);
    const auto original = solid::solidFromMesh(mesh.vertices, mesh.faces);
    check(original.ok(), "closed structural body imports");
    const std::vector<Subnode> anchors{
        {0, "tip", {}, Vector3(0, 0, 0)}, {0, "axis", {}, Vector3(0, 0, 1.123456789)},
        {0, "guide", {}, Vector3(3.123456789, 0, 1)}, {0, "spare", {}, Vector3(2, 3, 1), false}};
    const int id = model.addMeshSolidNode("sleeve", "Rigid body", mesh.vertices, mesh.faces, anchors, 1.25f, 0, mesh.faceGroups);
    const int other = model.addMeshSolidNode("piston", "Rigid body", mesh.vertices, mesh.faces,
                                           {{0, "a", {0, 0, 1}}, {0, "b", {0, 0, 2}}, {0, "c", {3, 0, 1}}, {0, "d", {3, 0, 2}}});
    const auto before = *model.findGeneralizedNode(id);
    const auto& a = before.subnodes;
    const auto& b = model.findGeneralizedNode(other)->subnodes;
    const std::vector<int> pins{a[0].id, a[1].id, b[0].id, b[1].id, a[2].id, b[2].id, b[3].id};
    const int joint = model.addPrismaticConstraint("drive", pins);
    gt::model::JointMotor motor;
    motor.axis = "translation";
    motor.mode = "ideal";
    motor.points.push_back({0.5, 0.12, 0, 0});
    check(model.setConstraintMotors(joint, {motor}), "linear motor configured");
    BodyLink link;
    link.name = before.name;
    link.rebase(before, 1, 10);
    BodyLink parsed;
    check(BodyLink::fromJson(link.toJson(), &parsed) && !parsed.preserveAnchors, "legacy link defaults to CAD anchors");
    link.preserveAnchors = true;
    check(BodyLink::fromJson(link.toJson(), &parsed) && parsed.preserveAnchors, "preserved anchor link round trips");

    // 合并多步变换，包含对称实体绕轴旋转、镜像、缩放。体内轴线点、体外导向点和停用点都必须随动。
    const auto rotated = solid::rotated(original.shape, {}, {0, 0, 1}, 90);
    const auto mirrored = solid::mirrored(rotated.shape, {}, {1, 0, 0});
    const auto scaled = solid::scaled(mirrored.shape, {}, 2);
    const auto moved = solid::translated(scaled.shape, {1, -3, 1});
    const auto apply = [&](const solid::Shape& from, const solid::Shape& to, qint64 revision) {
        auto sync = gt::geometry::syncBody(model, *model.findGeneralizedNode(id), parsed, from, to, {revision}, parsed.settings);
        check(sync.ok() && sync.deactivateIds.empty() && sync.additions.empty() && sync.projected.empty() && sync.renames.empty(),
              "mesh updates without generated points or projection");
        check(model.replaceMeshSolidGeometry(id, sync.body.vertices, sync.body.faces, sync.body.faceGroups, sync.subnodeCoords,
                                             sync.additions, sync.deactivateIds, sync.body.link.toJson()), "update body in place");
        const auto* node = model.findGeneralizedNode(id);
        check(BodyLink::fromJson(node->geometryLink, &parsed) && parsed.preserveAnchors && parsed.revisions.front() == revision,
              "updated body stays linked");
        check(node->mass == before.mass && node->subnodes.size() == anchors.size(), "mass and pin count retained");
        check(model.findConstraint(joint) && model.findConstraint(joint)->subnodeIds == pins
                  && model.findConstraint(joint)->motors == gt::model::JointMotors{motor}, "joint and drive retained");
        for (std::size_t i = 0; i < anchors.size(); ++i) {
            const auto& pin = node->subnodes[i];
            const auto& p = a[i].preciseLocalCoord;
            check(pin.id == a[i].id && pin.name == a[i].name && pin.active == a[i].active
                      && (pin.preciseLocalCoord - Vector3(2 * p.y() + 1, 2 * p.x() - 3, 2 * p.z() + 1)).norm() < 1e-11,
                  "structural pin ID, state and double precision coordinates follow placement only");
        }
    };
    apply(original.shape, moved.shape, 11);
    auto reflectedFaces = before.meshFaces;
    for (auto& face : reflectedFaces) {
        std::swap(face[1], face[2]);
    }
    check(model.findGeneralizedNode(id)->meshFaces == reflectedFaces && model.findGeneralizedNode(id)->meshFaceGroups == mesh.faceGroups,
          "mirror maintains outward winding without changing face groups");
    const auto tool = solid::makeBox({{3, -1, 2}}, 1, 1, 2);
    const auto cut = solid::booleanSubtract(moved.shape, {tool.shape});
    check(cut.ok() && solid::properties(cut.shape).volume < solid::properties(moved.shape).volume, "body cut changed solid");
    apply(moved.shape, cut.shape, 12);
}

// —— 剖切（AutoCAD SLICE）：切面的各种定义方式、单击要保留的部分、回车两侧都保留、预览与取消 ——
void testSliceCommand() {
    namespace solid = gt::modelling::solid;
    context = "slice";
    Bench bench;
    auto& dialog = bench.workbench;
    dialog.setSnapModes(false, false);
    Preview previewObject{&bench};
    Preview* preview = &previewObject;
    const auto prompt = [&dialog]() { return dialog.currentPrompt().toStdString(); };
    const auto has = [&dialog](const char* text) { return dialog.currentPrompt().contains(QString::fromUtf8(text)); };
    const auto solidVolumes = [&dialog]() {
        std::vector<double> volumes;
        for (const auto& object : dialog.objects()) {
            if (object.shape.kind() == solid::ShapeKind::Solid) {
                volumes.push_back(solid::properties(object.shape).volume);
            }
        }
        std::sort(volumes.begin(), volumes.end());
        return volumes;
    };
    const auto volumesAre = [&solidVolumes](std::vector<double> expected) {
        const std::vector<double> volumes = solidVolumes();
        std::sort(expected.begin(), expected.end());
        std::cout << "  volumes:";
        for (double volume : volumes) {
            std::cout << ' ' << volume;
        }
        std::cout << '\n';
        if (volumes.size() != expected.size()) {
            return false;
        }
        for (std::size_t index = 0; index < volumes.size(); ++index) {
            if (std::abs(volumes[index] - expected[index]) > 1e-6) {
                return false;
            }
        }
        return true;
    };
    const auto propsOf = [&dialog](int id) {
        for (const auto& object : dialog.objects()) {
            if (object.id == id) {
                return solid::properties(object.shape);
            }
        }
        return solid::Properties{};
    };
    // 预览里的图元 id：保留的一侧仍用实体 id，要去掉的一侧是虚影（id 0）。
    const auto shownIds = [preview]() { return preview->itemsInRect(QRectF(-1.0e6, -1.0e6, 2.0e6, 2.0e6), false); };

    // 4×2×1 长方体，角点在原点。
    dialog.activateCommand(QStringLiteral("box"));
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    dialog.submitCommandLine(QStringLiteral("@4,2"));
    dialog.submitCommandLine(QStringLiteral("1"));
    const int box = dialog.objects().back().id;
    preview->setViewPreset(gt::geometry::GeometryViewLayer::ViewPreset::Isometric);
    drainEvents(50);

    // XY：水平切面 z = 0.25，键入侧面上的点保留上侧。“裁剪”也能启动剖切。
    dialog.setSelectedObjectIds({box});
    check(dialog.activateCommand(QStringLiteral("裁剪")) && dialog.currentCommand() == QStringLiteral("slice"), "“裁剪” starts SLICE");
    check(has("指定切面的起点") && has("平面对象(O)") && has("曲面(S)") && has("Z 轴(Z)") && has("视图(V)") && has("XY(XY)")
              && has("YZ(YZ)") && has("ZX(ZX)") && has("三点(3)") && has("<三点>"),
          "AutoCAD prompt with plane options, default three points: " + prompt());
    dialog.submitCommandLine(QStringLiteral("xy"));
    check(has("指定 XY 平面上的点"), "XY asks for a point on the plane: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0,0,0.25"));
    check(has("在所需的侧面上指定点") && has("保留两个侧面(B)") && has("<保留两个侧面>"), "then the side to keep: " + prompt());
    const QList<int> bothShown = shownIds();
    check(bothShown.count(box) == 2 && !bothShown.contains(0), "preview shows both halves before a side is chosen");
    dialog.submitCommandLine(QStringLiteral("1,1,0.9"));
    check(!dialog.sessionActive() && volumesAre({6.0}) && std::abs(propsOf(box).boundsMin.z() - 0.25f) < 1e-5f,
          "kept the upper side of z = 0.25");
    check(shownIds() == QList<int>{box}, "preview restored to the real objects");
    dialog.undo();
    check(volumesAre({8.0}), "undo restores the box");

    // 起点 + 第二点：过两点、垂直于工作平面的切面 x = 2；回车 = 两侧都保留（切成两个实体）。
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("SL"));
    dialog.submitCommandLine(QStringLiteral("2,0,0"));
    check(has("指定平面上的第二个点"), "start point asks for the second point: " + prompt());
    previewHover(*preview, preview->worldToScreen(QVector3D(3.0f, 2.5f, 0.0f)));
    drainEvents(30);
    shoot(bench.window, QStringLiteral("slice_two_point_plane.png"));
    dialog.submitCommandLine(QStringLiteral("2,2,0"));
    dialog.submitCommandLine(QString());
    check(!dialog.sessionActive() && volumesAre({4.0, 4.0}) && dialog.objects().size() == 2, "Enter keeps both sides as two solids");
    dialog.undo();

    // Z 轴：切面过 z1、法向指向 z2；鼠标移动预览保留哪侧，单击要保留的部分。
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("SL"));
    dialog.submitCommandLine(QStringLiteral("z"));
    check(has("指定剖面上的点"), "Z asks for a point on the section plane: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0,0,0.25"));
    check(has("指定平面 Z 轴（法向）上的点"), "then a point on the plane's Z axis: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0,0,1.25"));
    drainEvents(50);
    const QPointF topFace = preview->worldToScreen(QVector3D(2.0f, 1.0f, 1.0f));
    const QPointF lowerFront = preview->worldToScreen(QVector3D(2.0f, 0.0f, 0.1f));
    // 预览随悬停同步更新；先断言再处理事件（真实窗口里的进入/离开事件可能改动光标状态）。
    previewHover(*preview, topFace);
    check(shownIds() == (QList<int>{box, 0}), "hovering the top keeps the upper half and ghosts the lower half");
    shoot(bench.window, QStringLiteral("slice_keep_upper_preview.png"));
    previewHover(*preview, lowerFront);
    check(shownIds() == (QList<int>{0, box}), "hovering the lower front face flips the preview");
    shoot(bench.window, QStringLiteral("slice_keep_lower_preview.png"));
    previewClick(*preview, lowerFront);
    check(!dialog.sessionActive() && volumesAre({2.0}) && std::abs(propsOf(box).boundsMax.z() - 0.25f) < 1e-5f,
          "clicking the lower part keeps the lower side");
    dialog.undo();

    // Esc：取消命令并恢复显示。
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("SL"));
    dialog.submitCommandLine(QStringLiteral("yz"));
    dialog.submitCommandLine(QStringLiteral("1,0,0"));
    previewHover(*preview, topFace);
    check(shownIds().contains(0), "a side preview is showing");
    QKeyEvent escape(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    check(dialog.handleKeyPress(&escape), "Esc handled by the workbench");
    check(!dialog.sessionActive() && shownIds() == QList<int>{box} && volumesAre({8.0}), "Esc cancels and restores the display");

    // 失败的选项链不留残值：Z 轴两点重合 → 回到起点提示；再用三点（回车默认）定义 z = 0.5。
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("SL"));
    dialog.submitCommandLine(QStringLiteral("z"));
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    dialog.submitCommandLine(QStringLiteral("0,0,0"));
    check(has("指定切面的起点"), "degenerate Z axis returns to the start prompt: " + prompt());
    dialog.submitCommandLine(QString());
    check(has("指定平面上的第一个点"), "Enter = three points: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0,0,0.5"));
    dialog.submitCommandLine(QStringLiteral("1,0,0.5"));
    dialog.submitCommandLine(QStringLiteral("0,1,0.5"));
    dialog.submitCommandLine(QStringLiteral("b"));
    check(!dialog.sessionActive() && volumesAre({4.0, 4.0}), "three-point plane z = 0.5, B keeps both");
    dialog.undo();

    // 平面对象：标高 0.3 处的矩形轮廓定义切面，保留上侧。
    dialog.setWorkPlane(0, 0.3);
    dialog.activateCommand(QStringLiteral("rect"));
    dialog.submitCommandLine(QStringLiteral("5,0"));
    dialog.submitCommandLine(QStringLiteral("@1,1"));
    const int rectangle = dialog.objects().back().id;
    dialog.setWorkPlane(0, 0.0);
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("SL"));
    dialog.submitCommandLine(QStringLiteral("o"));
    check(has("选择用于定义剖切平面"), "O asks for a planar object: " + prompt());
    dialog.sessionClickObject(rectangle);
    check(has("在所需的侧面上指定点"), "profile picked, now the side: " + prompt());
    dialog.submitCommandLine(QStringLiteral("2,1,0.9"));
    check(!dialog.sessionActive() && std::abs(propsOf(box).volume - 5.6) < 1e-6,
          "plane of the rectangle (z = 0.3) slices the box");
    dialog.undo();

    // 曲面：XY 上的 V 形多段线沿工作平面法向扫成剖切面，单击 V 口里那块。
    dialog.activateCommand(QStringLiteral("3P"));
    dialog.submitCommandLine(QStringLiteral("1,-1"));
    dialog.submitCommandLine(QStringLiteral("2,1"));
    dialog.submitCommandLine(QStringLiteral("3,-1"));
    dialog.submitCommandLine(QString());
    const int vee = dialog.objects().back().id;
    check(dialog.objects().back().shape.kind() == solid::ShapeKind::Path, "V-shaped cutting curve");
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("SL"));
    dialog.submitCommandLine(QStringLiteral("s"));
    check(has("选择剖切曲线"), "S asks for a cutting curve: " + prompt());
    dialog.sessionClickObject(vee);
    drainEvents(50);
    shoot(bench.window, QStringLiteral("slice_surface_preview.png"));
    dialog.submitCommandLine(QStringLiteral("2,0.3,0.5"));
    check(!dialog.sessionActive() && std::abs(propsOf(box).volume - 0.5) < 1e-6, "kept the notch inside the V");
    dialog.undo();

    // 视图：俯视时切面平行于屏幕（水平），保留下侧。
    preview->setViewPreset(gt::geometry::GeometryViewLayer::ViewPreset::Top);
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("SL"));
    dialog.submitCommandLine(QStringLiteral("v"));
    check(has("指定当前视图平面上的点"), "V asks for a point on the view plane: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0,0,0.75"));
    preview->setViewPreset(gt::geometry::GeometryViewLayer::ViewPreset::Isometric);  // 取点后改视图不影响已定的切面
    dialog.submitCommandLine(QStringLiteral("2,1,0.1"));
    check(!dialog.sessionActive() && std::abs(propsOf(box).volume - 6.0) < 1e-6 && std::abs(propsOf(box).boundsMax.z() - 0.75f) < 1e-5f,
          "view plane captured when the point was picked");
    dialog.undo();

    // 出错：侧面上的点恰在切面上；切面不与实体相交。原实体都不变。
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("SL"));
    dialog.submitCommandLine(QStringLiteral("xy"));
    dialog.submitCommandLine(QStringLiteral("0,0,0.25"));
    dialog.submitCommandLine(QStringLiteral("2,1,0.25"));
    check(!dialog.sessionActive() && std::abs(propsOf(box).volume - 8.0) < 1e-6, "a side point on the plane is rejected");
    dialog.setSelectedObjectIds({box});
    dialog.activateCommand(QStringLiteral("SL"));
    dialog.submitCommandLine(QStringLiteral("xy"));
    dialog.submitCommandLine(QStringLiteral("0,0,5"));
    dialog.submitCommandLine(QStringLiteral("b"));
    const QString log = dialog.commandBar()->findChild<QPlainTextEdit*>()->toPlainText();
    check(!dialog.sessionActive() && std::abs(propsOf(box).volume - 8.0) < 1e-6 && log.contains(QStringLiteral("剖切面没有穿过所选实体")),
          "a plane that misses the solid reports an error");
}

// —— 修剪（AutoCAD TRIM）：快速/标准模式、单击剪段、连续修剪与放弃、栏选、窗交、删除、投影、边延伸、圆 ——
void testTrimCommand() {
    namespace solid = gt::modelling::solid;
    context = "trim";
    Bench bench;
    auto& dialog = bench.workbench;
    dialog.setSnapModes(false, false);
    Preview previewObject{&bench};
    Preview* preview = &previewObject;
    const auto prompt = [&dialog]() { return dialog.currentPrompt().toStdString(); };
    const auto has = [&dialog](const char* text) { return dialog.currentPrompt().contains(QString::fromUtf8(text)); };
    const auto exists = [&dialog](int id) {
        return std::any_of(dialog.objects().begin(), dialog.objects().end(), [id](const auto& object) { return object.id == id; });
    };
    const auto propsOf = [&dialog](int id) {
        for (const auto& object : dialog.objects()) {
            if (object.id == id) {
                return solid::properties(object.shape);
            }
        }
        return solid::Properties{};
    };
    const auto spans = [&propsOf](int id, QVector3D minPoint, QVector3D maxPoint) {
        const solid::Properties props = propsOf(id);
        const bool ok = nearVector(props.boundsMin, minPoint, 2e-3f) && nearVector(props.boundsMax, maxPoint, 2e-3f);
        if (!ok) {
            std::cout << "  bounds of " << id << ": (" << props.boundsMin.x() << "," << props.boundsMin.y() << "," << props.boundsMin.z()
                      << ") .. (" << props.boundsMax.x() << "," << props.boundsMax.y() << "," << props.boundsMax.z() << ")\n";
        }
        return ok;
    };
    const auto line = [&dialog](const char* from, const char* to) {
        dialog.activateCommand(QStringLiteral("L"));
        dialog.submitCommandLine(QString::fromLatin1(from));
        dialog.submitCommandLine(QString::fromLatin1(to));
        return dialog.objects().back().id;
    };
    const auto pick = [&preview](float x, float y, float z = 0.0f) { previewClick(*preview, preview->worldToScreen(QVector3D(x, y, z))); };
    const auto startTrim = [&dialog]() {
        dialog.setSelectedObjectIds({});
        dialog.activateCommand(QStringLiteral("TR"));
    };

    // 各组线互不相干：A 组 y≈0，B 组 y≈10，C 组 y≈20（剪切线抬高到 z=3），D 组 y≈30，E 组 y≈40（圆）。
    const int a1 = line("0,0,0", "10,0,0");
    const int a2 = line("3,-2,0", "3,2,0");
    const int a3 = line("7,-2,0", "7,2,0");
    const int a4 = line("0,5,0", "2,5,0");
    const int h = line("20,10,0", "30,10,0");
    const int v1 = line("22,8,0", "22,12,0");
    const int v2 = line("25,8,0", "25,12,0");
    const int v3 = line("28,8,0", "28,12,0");
    const int p = line("40,20,0", "50,20,0");
    line("45,19,3", "45,21,3");
    const int r = line("60,30,0", "70,30,0");
    line("65,31,0", "65,32,0");
    dialog.activateCommand(QStringLiteral("CP"));
    dialog.submitCommandLine(QStringLiteral("80,40,0"));
    dialog.submitCommandLine(QStringLiteral("2"));
    const int circle = dialog.objects().back().id;
    line("80,37,0", "80,43,0");
    preview->setViewPreset(gt::geometry::GeometryViewLayer::ViewPreset::Top);
    drainEvents(50);

    // 快速模式：单击要剪掉的一段；命令连续进行；U 放弃上一次；回车结束。
    startTrim();
    const QString log = dialog.commandBar()->findChild<QPlainTextEdit*>()->toPlainText();
    check(log.contains(QStringLiteral("当前设置：投影=UCS，边=不延伸，模式=快速")), "TRIM shows the current settings");
    check(has("选择要修剪的对象") && has("剪切边(T)") && has("栏选(F)") && has("窗交(C)") && has("模式(O)") && has("投影(P)")
              && has("边延伸:关(E)") && has("删除(R)") && has("放弃(U)"),
          "quick mode goes straight to picking with AutoCAD options: " + prompt());
    previewHover(*preview, preview->worldToScreen(QVector3D(5, 0, 0)));
    drainEvents(30);
    shoot(bench.window, QStringLiteral("trim_hover_preview.png"));
    const std::size_t before = dialog.objects().size();
    pick(5, 0);
    check(dialog.sessionActive() && dialog.objects().size() == before + 1 && spans(a1, QVector3D(0, 0, 0), QVector3D(3, 0, 0))
              && spans(dialog.objects().back().id, QVector3D(7, 0, 0), QVector3D(10, 0, 0)),
          "clicking between the two cutters removes the middle; the command keeps going");
    dialog.submitCommandLine(QStringLiteral("u"));
    check(dialog.sessionActive() && dialog.objects().size() == before && spans(a1, QVector3D(0, 0, 0), QVector3D(10, 0, 0)),
          "U undoes the last trim inside the command");
    pick(1, 0);
    check(spans(a1, QVector3D(3, 0, 0), QVector3D(10, 0, 0)), "clicking the end piece trims back to the cutter");
    pick(3, 1.5f);
    check(spans(a2, QVector3D(3, -2, 0), QVector3D(3, 0, 0)), "the cutter itself can be trimmed by the line it crosses");
    pick(1, 5);
    check(!exists(a4), "quick mode deletes a line that crosses nothing");
    dialog.submitCommandLine(QString());
    check(!dialog.sessionActive(), "Enter ends TRIM");

    // 标准模式：O → S，先选剪切边；只有所选剪切边起作用；模式会被记住。
    startTrim();
    dialog.submitCommandLine(QStringLiteral("o"));
    check(has("输入修剪模式选项") && has("快速(Q)") && has("标准(S)") && has("<快速>"), "O asks for the mode: " + prompt());
    dialog.submitCommandLine(QStringLiteral("s"));
    check(has("选择剪切边") && has("<全部选择>"), "standard mode asks for cutting edges: " + prompt());
    dialog.sessionClickObject(a3);
    dialog.submitCommandLine(QString());
    check(has("选择要修剪的对象"), "then the objects to trim: " + prompt());
    pick(9, 0);
    check(spans(a1, QVector3D(3, 0, 0), QVector3D(7, 0, 0)), "trimmed only at the chosen cutting edge");
    pick(3, -1);
    check(dialog.sessionActive() && spans(a2, QVector3D(3, -2, 0), QVector3D(3, 0, 0)),
          "a line that misses the chosen cutting edges is left alone in standard mode");
    dialog.submitCommandLine(QString());
    startTrim();
    check(has("选择剪切边"), "standard mode is remembered: " + prompt());
    dialog.submitCommandLine(QString());
    dialog.submitCommandLine(QStringLiteral("o"));
    dialog.submitCommandLine(QStringLiteral("q"));
    check(has("选择要修剪的对象"), "back to quick mode: " + prompt());
    dialog.submitCommandLine(QString());

    // 栏选：与栏选线相交的各段一次剪掉；拖框（从右向左 = 窗交）；C 选项；R 删除对象。
    startTrim();
    dialog.submitCommandLine(QStringLiteral("f"));
    check(has("指定栏选点"), "F asks for fence points: " + prompt());
    dialog.submitCommandLine(QStringLiteral("21,11"));
    dialog.submitCommandLine(QStringLiteral("29,11"));
    dialog.submitCommandLine(QString());
    check(dialog.sessionActive() && spans(v1, QVector3D(22, 8, 0), QVector3D(22, 10, 0)) && spans(v2, QVector3D(25, 8, 0), QVector3D(25, 10, 0))
              && spans(v3, QVector3D(28, 8, 0), QVector3D(28, 10, 0)),
          "fence trims the upper halves of the three verticals");
    // 以水平为主的拖动（向左 = 窗交）；正 45° 的拖动由取整决定算水平还是竖直，结果不确定。
    previewDrag(*preview, Qt::LeftButton, preview->worldToScreen(QVector3D(24.0f, 10.4f, 0)), preview->worldToScreen(QVector3D(23.0f, 9.6f, 0)));
    const int hRight = dialog.objects().back().id;
    check(spans(h, QVector3D(20, 10, 0), QVector3D(22, 10, 0)) && spans(hRight, QVector3D(25, 10, 0), QVector3D(30, 10, 0)),
          "a right-to-left crossing box trims the segment it touches");
    dialog.submitCommandLine(QStringLiteral("c"));
    dialog.submitCommandLine(QStringLiteral("26,9.5"));
    dialog.submitCommandLine(QStringLiteral("27,10.5"));
    check(spans(hRight, QVector3D(28, 10, 0), QVector3D(30, 10, 0)), "C (crossing by two corners) trims the next segment");
    dialog.submitCommandLine(QStringLiteral("r"));
    check(has("选择要删除的对象"), "R asks for objects to erase: " + prompt());
    dialog.sessionClickObject(v3);
    dialog.submitCommandLine(QString());
    check(dialog.sessionActive() && !exists(v3) && has("选择要修剪的对象"), "R erases inside TRIM and returns to picking");
    dialog.submitCommandLine(QString());

    // 投影：UCS 下高处的剪切线也算相交；投影=无时三维不相交，快速模式整条删掉（U 放弃）。
    startTrim();
    pick(42, 20);
    check(spans(p, QVector3D(45, 20, 0), QVector3D(50, 20, 0)), "UCS projection: a cutter 3 m higher still trims");
    dialog.submitCommandLine(QStringLiteral("u"));
    dialog.submitCommandLine(QStringLiteral("p"));
    check(has("输入投影选项") && has("无(N)") && has("UCS(U)") && has("视图(V)") && has("<UCS>"), "P asks for the projection: " + prompt());
    dialog.submitCommandLine(QStringLiteral("n"));
    pick(42, 20);
    check(!exists(p), "no projection: nothing crosses in 3D, so quick mode deletes the line");
    dialog.submitCommandLine(QStringLiteral("u"));
    dialog.submitCommandLine(QStringLiteral("p"));
    dialog.submitCommandLine(QStringLiteral("u"));
    check(exists(p) && spans(p, QVector3D(40, 20, 0), QVector3D(50, 20, 0)), "undo restores the line; projection back to UCS");

    // 边延伸：够不着的短剪切线按无限长求交。
    dialog.submitCommandLine(QStringLiteral("e"));
    check(has("边延伸:开(E)"), "E toggles edge extension: " + prompt());
    pick(62, 30);
    check(spans(r, QVector3D(65, 30, 0), QVector3D(70, 30, 0)), "the short cutter is extended to trim the line");
    dialog.submitCommandLine(QStringLiteral("e"));

    // 圆：被直线切两次，单击左半边只留右边的圆弧。
    pick(78, 40);
    check(spans(circle, QVector3D(80, 38, 0), QVector3D(82, 42, 0)), "clicking the left of the circle keeps the right arc");
    dialog.submitCommandLine(QString());
    check(!dialog.sessionActive(), "TRIM finished");
    shoot(bench.window, QStringLiteral("trim_result.png"));
}

// —— 面域（AutoCAD REGION）：直线/圆围成的环 → 面域；面域差集挖孔后拉伸 ——
void testRegionCommand() {
    namespace solid = gt::modelling::solid;
    context = "region";
    Bench bench;
    auto& dialog = bench.workbench;
    dialog.setSnapModes(false, false);
    Preview previewObject{&bench};
    Preview* preview = &previewObject;
    QString message;
    const auto prompt = [&dialog]() { return dialog.currentPrompt().toStdString(); };
    const auto has = [&dialog](const char* text) { return dialog.currentPrompt().contains(QString::fromUtf8(text)); };
    const auto ids = [](std::initializer_list<int> list) { return QVariant::fromValue(QList<int>(list)); };
    const auto exists = [&dialog](int id) {
        return std::any_of(dialog.objects().begin(), dialog.objects().end(), [id](const auto& object) { return object.id == id; });
    };
    const auto line = [&dialog](const char* from, const char* to) {
        dialog.activateCommand(QStringLiteral("L"));
        dialog.submitCommandLine(QString::fromLatin1(from));
        dialog.submitCommandLine(QString::fromLatin1(to));
        return dialog.objects().back().id;
    };
    const auto profiles = [&dialog]() {
        std::vector<std::pair<int, double>> result;
        for (const auto& object : dialog.objects()) {
            if (object.shape.kind() == solid::ShapeKind::Profile) {
                result.emplace_back(object.id, solid::properties(object.shape).area);
            }
        }
        std::sort(result.begin(), result.end(), [](const auto& a, const auto& b) { return a.second < b.second; });
        return result;
    };

    // 四条直线围成 6×4 的矩形，内有一个圆；一条线从角上伸出去（不在环上）。
    const int l1 = line("0,0,0", "6,0,0");
    const int l2 = line("6,0,0", "6,4,0");
    const int l3 = line("6,4,0", "0,4,0");
    const int l4 = line("0,4,0", "0,0,0");
    const int tail = line("6,4,0", "8,6,0");
    dialog.activateCommand(QStringLiteral("CP"));
    dialog.submitCommandLine(QStringLiteral("3,2,0"));
    dialog.submitCommandLine(QStringLiteral("1"));
    const int circle = dialog.objects().back().id;
    preview->setViewPreset(gt::geometry::GeometryViewLayer::ViewPreset::Top);
    drainEvents(50);

    // REG：框选（从左向右 = 窗口）矩形与圆，再点选伸出的线，回车。
    dialog.setSelectedObjectIds({});
    dialog.activateCommand(QStringLiteral("REG"));
    check(has("选择对象"), "REGION asks for objects: " + prompt());
    previewDrag(*preview, Qt::LeftButton, preview->worldToScreen(QVector3D(-1.0f, -1.0f, 0)), preview->worldToScreen(QVector3D(7.0f, 5.0f, 0)));
    check(has("已选 5 个"), "the window selects the four lines and the circle: " + prompt());
    dialog.sessionClickObject(tail);
    dialog.submitCommandLine(QString());
    const auto made = profiles();
    check(!dialog.sessionActive() && made.size() == 2 && std::abs(made[0].second - std::numbers::pi) < 1e-6
              && std::abs(made[1].second - 24.0) < 1e-9,
          "two regions: the circle and the rectangle");
    check(!exists(l1) && !exists(l2) && !exists(l3) && !exists(l4) && !exists(circle) && exists(tail),
          "paths used by a region are deleted; the dangling line stays");
    const QString log = dialog.commandBar()->findChild<QPlainTextEdit*>()->toPlainText();
    check(log.contains(QStringLiteral("已提取 2 个环，已创建 2 个面域")), "the log reports loops and regions (AutoCAD style)");
    shoot(bench.window, QStringLiteral("region_created.png"));

    // 差集：矩形面域减去圆面域 → 带孔面域；拉伸成带孔板。
    const int disc = made[0].first;
    const int plate = made[1].first;
    dialog.setSelectedObjectIds({});
    dialog.activateCommand(QStringLiteral("SU"));
    check(has("选择要从中减去的实体或面域"), "SUBTRACT accepts regions: " + prompt());
    dialog.sessionClickObject(plate);
    check(has("选择要减去的实体或面域"), "then the regions to subtract: " + prompt());
    dialog.sessionClickObject(disc);
    dialog.submitCommandLine(QString());
    const auto holed = profiles();
    check(!dialog.sessionActive() && holed.size() == 1 && holed[0].first == plate && std::abs(holed[0].second - (24.0 - std::numbers::pi)) < 1e-6,
          "the plate region now has a round hole");
    dialog.setSelectedObjectIds({plate});
    dialog.activateCommand(QStringLiteral("EXT"));
    dialog.submitCommandLine(QStringLiteral("0.5"));
    const solid::Properties slab = solid::properties(dialog.objects().back().shape);
    check(dialog.objects().back().shape.kind() == solid::ShapeKind::Solid && std::abs(slab.volume - 0.5 * (24.0 - std::numbers::pi)) < 1e-6
              && slab.boundsMax.z() > 0.49f,
          "extruding the holed region gives a plate with a hole, upwards");
    shoot(bench.window, QStringLiteral("region_extruded.png"));

    // 没有围成环：报错，对象不动；三角形补齐后用 JSON（AI）执行，关掉“删除源对象”时路径保留。
    const int o1 = line("20,0,0", "22,0,0");
    const int o2 = line("22,0,0", "22,2,0");
    const std::size_t before = dialog.objects().size();
    const bool openOk = dialog.executeCommand(QStringLiteral("region"), {{QStringLiteral("paths"), ids({o1, o2})}}, &message);
    check(!openOk && message.contains(QStringLiteral("没有首尾相连")) && dialog.objects().size() == before,
          "an open chain is reported and nothing changes: " + message.toStdString());
    const int o3 = line("22,2,0", "20,0,0");
    QList<int> resultIds;
    const bool jsonOk = dialog.executeJsonCommand(
        QStringLiteral("region"), QJsonObject{{QStringLiteral("paths"), QJsonArray{o1, o2, o3}}, {QStringLiteral("delete"), false}}, &message,
        &resultIds);
    check(jsonOk && resultIds.size() == 1 && exists(o1) && exists(o2) && exists(o3),
          "JSON region keeps its sources when delete=false: " + message.toStdString());

    // 撤销一步回到面域之前。
    check(dialog.undo() && !exists(resultIds.value(0)), "undo removes the new region");
}

// —— 动态工作平面：在实体平面上画图 ——
void testDynamicPlane() {
    namespace solid = gt::modelling::solid;
    context = "dynamic plane";
    Bench bench;
    auto& dialog = bench.workbench;
    dialog.setSnapModes(false, true);
    Preview previewObject{&bench};
    Preview* preview = &previewObject;
    const auto vec = [](float x, float y, float z) { return QVariant::fromValue(QVector3D(x, y, z)); };
    const auto prompt = [&dialog]() { return dialog.currentPrompt().toStdString(); };
    const auto lastShape = [&dialog]() { return dialog.objects().back().shape; };
    const auto facePlane = [&dialog](QVector3D* normal, QVector3D* u = nullptr) {
        QVector3D origin;
        return dialog.sessionFacePlane(&origin, normal, u);
    };
    const auto profileNormal = [](const solid::Shape& shape) {
        QVector3D centroid;
        QVector3D normal;
        solid::profilePlane(shape, &centroid, &normal);
        return normal;
    };
    // 点的屏幕位置往 toward 方向挪几个像素：光标落在那个面上，同时仍在捕捉范围内。
    const auto nudged = [&preview](const QVector3D& point, const QVector3D& toward, double pixels) {
        const QPointF a = preview->worldToScreen(point);
        const QPointF d = preview->worldToScreen(toward) - a;
        const double length = std::hypot(d.x(), d.y());
        return length > 1e-9 ? a + d * (pixels / length) : a;
    };

    auto* toggle = dialog.workPlaneBar()->findChild<QToolButton*>(QStringLiteral("dynamicPlane"));
    check(toggle != nullptr && toggle->isChecked() && dialog.dynamicPlaneEnabled(), "dynamic plane toggle is on by default");

    // 2×2×1.5 的长方体（不用立方体：正等轴测下立方体的近顶角与远底角在屏幕上重合，角点捕捉会二选一）。
    const float H = 1.5f;
    check(dialog.executeCommand(QStringLiteral("box"), {{QStringLiteral("base"), vec(0, 0, 0)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                        {QStringLiteral("lx"), 2.0}, {QStringLiteral("ly"), 2.0}, {QStringLiteral("h"), H}}),
          "box created");
    dialog.setSelectedObjectIds({});
    preview->setViewPreset(gt::geometry::GeometryViewLayer::ViewPreset::Isometric);
    preview->fitAll();
    drainEvents(50);
    const QVector3D view = bench.layer.viewDirection();
    const float sx = view.x() < 0.0f ? 1.0f : -1.0f;  // 看得见的 ±X 侧面
    const float sy = view.y() < 0.0f ? 1.0f : -1.0f;
    check(view.z() < 0.0f, "isometric view looks down on the top face");
    const QPointF offSolid(preview->width() * 0.5, 24.0);  // 视图上方的空白处
    QVector3D normal;

    // 面心只取光标下最前面的面：光标正对看不见的那个 X 侧面的中心时，不会吸到它。
    {
        const QVector3D hiddenSideCentre(sx > 0.0f ? 0.0f : 2.0f, 1.0f, H / 2.0f);
        dialog.activateCommand(QStringLiteral("L"));
        previewHover(*preview, preview->worldToScreen(hiddenSideCentre));
        check(bench.layer.overlay().snapLabel != QStringLiteral("面心"),
              "a hidden face centre is not snapped: " + bench.layer.overlay().snapLabel.toStdString());
        dialog.cancelSession();
    }

    // AutoCAD 方式：光标停在顶面上 → 顶面高亮并作为工作平面，圆画在顶面上。
    dialog.activateCommand(QStringLiteral("C"));
    previewHover(*preview, preview->worldToScreen(QVector3D(0.3f, 0.2f, H)));
    check(facePlane(&normal) && nearVector(normal, QVector3D(0, 0, 1), 1e-5f), "hovering the top face makes it the work plane");
    check(bench.layer.overlay().faceTriangles.size() == 2 && bench.layer.overlay().faceBoundary.size() == 4,
          "the top face is highlighted (2 triangles, 4 boundary edges)");
    shootViewport(*bench.view, QStringLiteral("dynamic_plane_hover_top.png"));
    previewHover(*preview, offSolid);
    check(!facePlane(&normal) && bench.layer.overlay().faceTriangles.empty(), "off the solid before the first point: back to the work plane");
    previewClick(*preview, preview->worldToScreen(QVector3D(0.3f, 0.2f, H)));
    check(dialog.currentPrompt().contains(QStringLiteral("指定半径")), "centre picked on the top face: " + prompt());
    previewHover(*preview, offSolid);
    check(facePlane(&normal) && nearVector(normal, QVector3D(0, 0, 1), 1e-5f), "after the first point the face plane stays when leaving the solid");
    previewClick(*preview, preview->worldToScreen(QVector3D(0.8f, 0.2f, H)));
    {
        const solid::Properties props = solid::properties(lastShape());
        check(!dialog.sessionActive() && nearVector(props.centroid, QVector3D(0.3f, 0.2f, H), 2e-3f)
                  && std::abs(props.area - std::numbers::pi * 0.25) < 0.01 && std::abs(std::abs(profileNormal(lastShape()).z()) - 1.0f) < 1e-5f,
              "circle drawn on the top face");
    }

    // 角点为圆心：圆心捕捉到顶角，第二点点在侧面上 → 圆画在侧面上。
    const QVector3D corner(sx, sy, H);
    dialog.activateCommand(QStringLiteral("C"));
    previewClick(*preview, nudged(corner, QVector3D(0, 0, H), 4.0));
    check(dialog.currentPrompt().contains(QStringLiteral("指定半径")), "corner picked as the centre: " + prompt());
    const QVector3D onSide(sx, 0.5f * sy, 1.0f);
    previewHover(*preview, preview->worldToScreen(onSide));
    drainEvents(20);
    check(facePlane(&normal) && nearVector(normal, QVector3D(sx, 0, 0), 1e-5f), "second point over the side face switches to that face");
    check(bench.layer.overlay().faceTriangles.size() == 2, "the side face is highlighted");
    shootViewport(*bench.view, QStringLiteral("dynamic_plane_corner_side.png"));
    previewHover(*preview, preview->worldToScreen(QVector3D(0.5f * sx, 0.4f * sy, H)));
    check(facePlane(&normal) && nearVector(normal, QVector3D(0, 0, 1), 1e-5f), "moving back over the top face switches back");
    previewClick(*preview, preview->worldToScreen(onSide));
    {
        const solid::Properties props = solid::properties(lastShape());
        const double radius = (onSide - corner).length();
        std::cout << "  side circle centre " << props.centroid.x() << "," << props.centroid.y() << "," << props.centroid.z() << " area "
                  << props.area << " expected " << std::numbers::pi * radius * radius << "\n";
        check(!dialog.sessionActive() && nearVector(props.centroid, corner, 1e-4f)
                  && std::abs(props.area - std::numbers::pi * radius * radius) < 1e-3
                  && std::abs(props.boundsMin.x() - sx) < 1e-4f && std::abs(props.boundsMax.x() - sx) < 1e-4f
                  && std::abs(std::abs(profileNormal(lastShape()).x()) - 1.0f) < 1e-5f,
              "circle centred on the corner lies in the side face plane x = " + std::to_string(sx));
    }

    // 侧面上建圆柱：高度沿侧面外法向。
    const std::size_t beforeCylinder = dialog.objects().size();
    dialog.activateCommand(QStringLiteral("CYL"));
    previewClick(*preview, preview->worldToScreen(QVector3D(sx, 0.0f, 0.75f)));
    previewClick(*preview, preview->worldToScreen(QVector3D(sx, 0.4f * sy, 0.75f)));
    check(dialog.currentPrompt().contains(QStringLiteral("指定高度")), "cylinder asks for the height: " + prompt());
    dialog.submitCommandLine(QStringLiteral("0.5"));
    {
        const solid::Properties props = solid::properties(lastShape());
        const float inner = sx;
        const float outer = 1.5f * sx;
        check(dialog.objects().size() == beforeCylinder + 1 && std::abs(props.volume - std::numbers::pi * 0.16 * 0.5) < 1e-3
                  && std::abs(props.boundsMin.x() - std::min(inner, outer)) < 1e-3f
                  && std::abs(props.boundsMax.x() - std::max(inner, outer)) < 1e-3f && std::abs(props.centroid.z() - 0.75f) < 1e-3f,
              "cylinder grows outward from the side face");
    }

    // 面上键入 x,y：按面内坐标（原点为世界原点在面上的投影）。
    dialog.activateCommand(QStringLiteral("C"));
    previewHover(*preview, preview->worldToScreen(QVector3D(-0.3f, -0.2f, H)));
    check(facePlane(&normal), "hovering the top face again");
    dialog.submitCommandLine(QStringLiteral("0.5,0.5"));
    dialog.submitCommandLine(QStringLiteral("0.25"));
    check(nearVector(solid::properties(lastShape()).centroid, QVector3D(0.5f, 0.5f, H), 1e-5f), "typed x,y lie in the face plane");

    // 键入不在面上的三维坐标：退回工作平面。
    dialog.activateCommand(QStringLiteral("C"));
    previewHover(*preview, preview->worldToScreen(QVector3D(-0.3f, -0.2f, H)));
    check(facePlane(&normal), "hover activates the face plane");
    dialog.submitCommandLine(QStringLiteral("5,5,0"));
    check(!facePlane(&normal), "a typed point off the face drops the face plane");
    dialog.cancelSession();

    // 关闭开关：只在工作平面上取点。
    dialog.setDynamicPlaneEnabled(false);
    dialog.activateCommand(QStringLiteral("C"));
    const QPointF topPoint = preview->worldToScreen(QVector3D(-0.5f, -0.5f, H));
    previewHover(*preview, topPoint);
    check(!facePlane(&normal) && bench.layer.overlay().faceTriangles.empty(), "toggle off: no face plane, no highlight");
    previewClick(*preview, topPoint);
    dialog.submitCommandLine(QStringLiteral("0.1"));
    check(std::abs(solid::properties(lastShape()).centroid.z()) < 1e-4f, "toggle off: the centre is on the XY work plane");
    dialog.setDynamicPlaneEnabled(true);

    // 转过 30° 的长方体：面内 X 与面的边对齐，对角两点画出的矩形正好是顶面。
    check(dialog.executeCommand(QStringLiteral("box"), {{QStringLiteral("base"), vec(10, 0, 0)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                        {QStringLiteral("lx"), 2.0}, {QStringLiteral("ly"), 2.0}, {QStringLiteral("h"), H}}),
          "second box created");
    const int rotated = dialog.objects().back().id;
    check(dialog.executeCommand(QStringLiteral("rotate"), {{QStringLiteral("objects"), QVariant::fromValue(QList<int>{rotated})},
                                                           {QStringLiteral("point"), vec(10, 0, 0)}, {QStringLiteral("axis"), vec(0, 0, 1)},
                                                           {QStringLiteral("angle"), 30.0}, {QStringLiteral("copy"), false}}),
          "box rotated by 30 degrees");
    dialog.setSelectedObjectIds({});
    preview->fitAll();
    drainEvents(50);
    const float c = std::cos(static_cast<float>(std::numbers::pi / 6.0));
    const float s = std::sin(static_cast<float>(std::numbers::pi / 6.0));
    const auto topCorner = [&](float a, float b) { return QVector3D(10.0f + c * a - s * b, s * a + c * b, H); };
    const QVector3D topCentre(10.0f, 0.0f, H);
    dialog.activateCommand(QStringLiteral("REC"));
    previewClick(*preview, nudged(topCorner(-1, -1), topCentre, 4.0));
    QVector3D u;
    check(facePlane(&normal, &u) && nearVector(normal, QVector3D(0, 0, 1), 1e-5f) && nearVector(u, QVector3D(c, s, 0), 1e-4f),
          "the face plane's X follows the rotated edge");
    previewHover(*preview, preview->worldToScreen(topCorner(0.6f, 0.3f)));
    drainEvents(20);
    shootViewport(*bench.view, QStringLiteral("dynamic_plane_rotated.png"));
    previewClick(*preview, nudged(topCorner(1, 1), topCentre, 4.0));
    {
        const solid::Properties props = solid::properties(lastShape());
        std::cout << "  rotated rectangle area " << props.area << " bounds x " << props.boundsMin.x() << " .. " << props.boundsMax.x() << "\n";
        check(!dialog.sessionActive() && std::abs(props.area - 4.0) < 1e-4 && std::abs(props.boundsMax.x() - (10.0f + c + s)) < 1e-4f
                  && std::abs(props.boundsMin.y() + (c + s)) < 1e-4f && std::abs(props.centroid.z() - H) < 1e-5f,
              "rectangle between opposite corners covers the rotated top face");
    }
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
        testModelLayer();
        testStructureBodyLink();
        testWorkbenchCommands();
        testInteractiveModeling();
        testRotateAxisAndNavigation();
        testSliceCommand();
        testTrimCommand();
        testRegionCommand();
        testDynamicPlane();
        testDeactivationKeepsShape();
        testViewportTools();
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        return 1;
    }
    std::cout << "GeometryWorkbenchTests passed " << checks << " checks\n";
    return 0;
}
