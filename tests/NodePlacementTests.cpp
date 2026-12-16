#include "SceneViewportWidget.h"
#include "dialogs/CopyDialog.h"
#include "dialogs/NodeCreationDialog.h"
#include "dialogs/NodeImportDialog.h"
#include "io/NodeCoordinateImport.h"
#include "managers/NodePlacementManager.h"
#include "modelling/PlacementSnapService.h"
#include "modelling/TypedPointInput.h"

#include <QApplication>
#include <QComboBox>
#include <QEventLoop>
#include <QFile>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPushButton>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Owner, Type, Field) struct Name { using type = Type Owner::*; friend type member(Name); }; \
    template struct Access<Name, &Owner::Field>;
ACCESS(ManagerDialog, NodePlacementManager, QPointer<NodeCreationDialog>, dialog_)
#undef ACCESS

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

using gt::modelling::SnapKind;
int checks = 0;
std::string context;
void check(bool value, const std::string& message) {
    ++checks;
    if (!value) {
        throw std::runtime_error(context + ": " + message);
    }
}
bool near(const QVector3D& a, const QVector3D& b, float tol = 1.0e-4f) {
    return (a - b).length() <= tol;
}
bool containsPoint(const std::vector<QVector3D>& points, const QVector3D& target, float tol = 1.0e-4f) {
    for (const QVector3D& point : points) {
        if (near(point, target, tol)) {
            return true;
        }
    }
    return false;
}
void mouse(SceneViewportWidget& view, QEvent::Type type, QPointF point, Qt::MouseButton changed,
           Qt::MouseButtons held, Qt::KeyboardModifiers modifiers = Qt::NoModifier) {
    QMouseEvent event(type, point, view.mapToGlobal(point.toPoint()), changed, held, modifiers);
    QApplication::sendEvent(&view, &event);
}
void hover(SceneViewportWidget& view, QPointF point, Qt::KeyboardModifiers modifiers = Qt::NoModifier) {
    mouse(view, QEvent::MouseMove, point, Qt::NoButton, Qt::NoButton, modifiers);
}
void click(SceneViewportWidget& view, QPointF point) {
    hover(view, point);
    mouse(view, QEvent::MouseButtonPress, point, Qt::LeftButton, Qt::LeftButton);
    mouse(view, QEvent::MouseButtonRelease, point, Qt::LeftButton, Qt::NoButton);
}
void leave(SceneViewportWidget& view) {
    QEvent event(QEvent::Leave);
    QApplication::sendEvent(&view, &event);
}
// 逐字符发送按键（打印字符的 Qt 键码即其大写 ASCII 码）。
void typeText(QWidget& target, const QString& text) {
    for (const QChar character : text) {
        const int key = character.toUpper().unicode();
        QKeyEvent press(QEvent::KeyPress, key, Qt::NoModifier, QString(character));
        QApplication::sendEvent(&target, &press);
    }
}
void pressKey(QWidget& target, int key) {
    QKeyEvent press(QEvent::KeyPress, key, Qt::NoModifier);
    QApplication::sendEvent(&target, &press);
}
void drainEvents() {
    QEventLoop loop;
    QTimer::singleShot(30, &loop, &QEventLoop::quit);
    loop.exec();
}

struct HoverRecord {
    QVector3D point;
    int snapKind = -1;
    int axis = -1;
    int count = 0;
};

void testSolidFeatures() {
    context = "cube features";
    gt::model::GuiModel model;
    const auto* cube = model.findGeneralizedNode(model.addCuboidNode("c", QVector3D(0, 0, 0), 2, 2, 2));
    auto features = gt::modelling::analyzeSolidFeatures(cube->meshVertices, cube->meshFaces);
    check(features.corners.size() == 8, "8 corners, got " + std::to_string(features.corners.size()));
    check(features.edgeMidpoints.size() == 12, "12 edge midpoints, got " + std::to_string(features.edgeMidpoints.size()));
    check(features.faceCenters.size() == 6, "6 face centers");
    check(features.circleCenters.empty(), "no circle on a cube");
    check(features.featureEdges.size() == 12 && features.displayEdges.size() == 12, "triangulation diagonals are not edges");
    check(containsPoint(features.edgeMidpoints, QVector3D(1, 1, 0)), "vertical edge midpoint");
    check(containsPoint(features.faceCenters, QVector3D(0, 0, 1)), "top face center");

    context = "unwelded STL-style cube";
    std::vector<QVector3D> soupVertices;
    std::vector<std::array<int, 3>> soupFaces;
    for (const auto& face : cube->meshFaces) {
        const int base = static_cast<int>(soupVertices.size());
        for (int corner : face) {
            soupVertices.push_back(cube->meshVertices[static_cast<std::size_t>(corner)]);
        }
        soupFaces.push_back({base, base + 1, base + 2});
    }
    features = gt::modelling::analyzeSolidFeatures(soupVertices, soupFaces);
    check(features.corners.size() == 8 && features.edgeMidpoints.size() == 12, "welding recovers cube topology");

    context = "smooth cylinder";
    const auto* cylinder = model.findGeneralizedNode(model.addCylinderNode("cy", QVector3D(1, 2, 0), 1.0, 3.0, 24));
    features = gt::modelling::analyzeSolidFeatures(cylinder->meshVertices, cylinder->meshFaces);
    check(features.circleCenters.size() == 2, "two cap circles, got " + std::to_string(features.circleCenters.size()));
    check(containsPoint(features.circleCenters, QVector3D(1, 2, 0), 1.0e-3f)
              && containsPoint(features.circleCenters, QVector3D(1, 2, 3), 1.0e-3f),
          "circle centers at base and top");
    check(features.corners.empty() && features.edgeMidpoints.empty(), "smooth circle has no corners or edge midpoints");

    context = "coarse cylinder";
    const auto* coarse = model.findGeneralizedNode(model.addCylinderNode("cy12", QVector3D(0, 0, 0), 1.0, 2.0, 12));
    features = gt::modelling::analyzeSolidFeatures(coarse->meshVertices, coarse->meshFaces);
    check(features.circleCenters.size() == 2, "12-gon caps still detected as circles");

    context = "subdivided straight edge";
    // 底边 (0,0)-(0.5,0)-(2,0) 共线细分：应只算一条边，中点在 (1,0)。
    const std::vector<QVector3D> plate = {QVector3D(0, 0, 0), QVector3D(0.5f, 0, 0), QVector3D(2, 0, 0),
                                          QVector3D(2, 1, 0), QVector3D(0, 1, 0)};
    const std::vector<std::array<int, 3>> plateFaces = {{0, 1, 4}, {1, 2, 3}, {1, 3, 4}};
    features = gt::modelling::analyzeSolidFeatures(plate, plateFaces);
    check(containsPoint(features.edgeMidpoints, QVector3D(1, 0, 0)), "collinear chain midpoint");
    check(!containsPoint(features.edgeMidpoints, QVector3D(0.25f, 0, 0)), "no per-segment midpoint on a straight edge");
    check(features.corners.size() == 4, "collinear split vertex is not a corner");
    check(features.faceCenters.size() == 1, "coplanar triangles merge into one face");
}

void testModelCandidates() {
    context = "model snap candidates";
    gt::model::GuiModel model;
    const auto subnodeOf = [&model](int nodeId) { return model.findGeneralizedNode(nodeId)->subnodes.front().id; };
    const int a = subnodeOf(model.addSingleNode("a", QVector3D(0, 0, 0)));
    const int b = subnodeOf(model.addSingleNode("b", QVector3D(4, 0, 0)));
    const int c = subnodeOf(model.addSingleNode("c", QVector3D(4, 2, 0)));
    check(model.addElement("line", std::vector<int>{a, b}, 1, "cable", 100, 4) > 0, "line element");
    check(model.addBeamElement("beam", b, c, 2.06e11, 1e-3, 1e-6, 1e-6, 1e-6, 7850, 0.3) > 0, "beam element");
    const auto candidates = gt::modelling::collectModelSnapCandidates(model);
    std::vector<QVector3D> nodes;
    std::vector<QVector3D> members;
    for (const auto& candidate : candidates) {
        (candidate.kind == SnapKind::Node ? nodes : members).push_back(candidate.point);
    }
    check(nodes.size() == 3, "three node candidates");
    check(containsPoint(members, QVector3D(2, 0, 0)) && containsPoint(members, QVector3D(4, 1, 0)),
          "line and beam midpoints");
}

void testViewportPlacement() {
    gt::model::GuiModel model;
    const int cubeId = model.addCuboidNode("cube", QVector3D(0, 0, 1), 2, 2, 2);
    const int cylinderId = model.addCylinderNode("cyl", QVector3D(5, 0, 0), 1.0, 2.0, 24);
    SceneViewportWidget view;
    view.resize(900, 640);
    view.setGuiModel(&model);
    view.show();
    QApplication::processEvents();
    view.setViewPreset(SceneViewportWidget::ViewPreset::Isometric);
    view.fitView();
    QApplication::processEvents();

    HoverRecord hovered;
    HoverRecord clicked;
    int ended = 0;
    QObject::connect(&view, &SceneViewportWidget::placementHovered, [&](const QVector3D& p, int kind, int axis) {
        hovered = {p, kind, axis, hovered.count + 1};
    });
    QObject::connect(&view, &SceneViewportWidget::placementClicked, [&](const QVector3D& p, int kind, int axis) {
        clicked = {p, kind, axis, clicked.count + 1};
    });
    QObject::connect(&view, &SceneViewportWidget::pickModeEnded, [&] { ++ended; });

    SceneViewportWidget::PlacementSettings settings;
    view.beginPlacement(settings, QStringLiteral("test"));
    check(view.pickMode() == SceneViewportWidget::PickMode::Placement, "placement mode active");

    context = "snap priority";
    const QVector3D corner(1, 1, 2);
    hover(view, screenOf(view, corner) + QPointF(3, -2));
    check(hovered.snapKind == static_cast<int>(SnapKind::Corner) && near(hovered.point, corner),
          "cube corner beats coincident subnode");
    hover(view, screenOf(view, QVector3D(1, 0, 2)));
    check(hovered.snapKind == static_cast<int>(SnapKind::EdgeMidpoint) && near(hovered.point, QVector3D(1, 0, 2)),
          "edge midpoint snap");
    hover(view, screenOf(view, QVector3D(5, 0, 2)));
    check(hovered.snapKind == static_cast<int>(SnapKind::CircleCenter) && near(hovered.point, QVector3D(5, 0, 2), 1.0e-3f),
          "circle center beats coincident node");
    hover(view, screenOf(view, corner), Qt::ControlModifier);
    check(hovered.snapKind == static_cast<int>(SnapKind::None), "Ctrl suspends snapping");

    context = "face centres";
    settings.snapFilter.faceCenter = true;
    view.setPlacementSettings(settings);
    hover(view, screenOf(view, QVector3D(0, 0, 2)) + QPointF(2, -1));
    check(hovered.snapKind == static_cast<int>(SnapKind::FaceCenter) && near(hovered.point, QVector3D(0, 0, 2)),
          "visible top face centre snaps");
    hover(view, screenOf(view, QVector3D(0, 0, 0)));
    check(!(hovered.snapKind == static_cast<int>(SnapKind::FaceCenter) && near(hovered.point, QVector3D(0, 0, 0))),
          "bottom face centre hidden behind the cube is not snapped");
    settings.snapFilter.faceCenter = false;
    view.setPlacementSettings(settings);

    context = "work plane";
    const QVector3D onGround(2.5f, -2.0f, 0.0f);
    hover(view, screenOf(view, onGround));
    check(hovered.snapKind == static_cast<int>(SnapKind::None) && hovered.axis == 2, "iso view uses XY plane");
    check(near(hovered.point, onGround, 0.03f) && hovered.point.z() == 0.0f, "ray hits XY plane under cursor");
    settings.planeOffsets = {0.0, 0.0, 1.5};
    view.setPlacementSettings(settings);
    const QVector3D raised(2.5f, -2.0f, 1.5f);
    hover(view, screenOf(view, raised), Qt::ControlModifier);
    check(near(hovered.point, raised, 0.03f),
          "plane offset moves the work plane; got (" + std::to_string(hovered.point.x()) + ", "
              + std::to_string(hovered.point.y()) + ", " + std::to_string(hovered.point.z()) + ") kind "
              + std::to_string(hovered.snapKind));
    settings.planeOffsets = {0.0, 0.0, 0.0};
    view.setPlacementSettings(settings);

    context = "frozen frame";
    const QPointF before = screenOf(view, corner);
    model.addSingleNode("far", QVector3D(60, -40, 25));
    view.setGuiModel(&model);
    check(QLineF(before, screenOf(view, corner)).length() < 1.0e-3, "new far node does not move the view");
    clicked = {};
    click(view, screenOf(view, onGround));
    check(clicked.count == 1 && near(clicked.point, onGround, 0.03f), "click emits placement point");
    view.endPickMode();
    check(ended == 1, "placement end notifies listeners");
    check(QLineF(before, screenOf(view, corner)).length() < 1.0e-2, "ending placement keeps the view in place");

    context = "front view plane";
    view.beginPlacement(settings);
    view.setViewPreset(SceneViewportWidget::ViewPreset::Front);
    const QVector3D onFront(2.5f, 0.0f, 3.5f);
    hover(view, screenOf(view, onFront));
    check(hovered.axis == 1 && hovered.point.y() == 0.0f && near(hovered.point, onFront, 0.05f),
          "level view switches to XZ plane");
    view.endPickMode();
    Q_UNUSED(cubeId);
    Q_UNUSED(cylinderId);
}

void testEmptyModel() {
    context = "empty model";
    gt::model::GuiModel model;
    SceneViewportWidget view;
    view.resize(800, 600);
    view.setGuiModel(&model);
    view.show();
    QApplication::processEvents();
    HoverRecord clicked;
    QObject::connect(&view, &SceneViewportWidget::placementClicked, [&](const QVector3D& p, int kind, int axis) {
        clicked = {p, kind, axis, clicked.count + 1};
    });
    view.beginPlacement({});
    click(view, QPointF(400, 300));
    check(clicked.count == 1 && clicked.point.z() == 0.0f, "first node can be placed in an empty scene");
    model.addSingleNode("first", clicked.point);
    view.setGuiModel(&model);
    const QPointF placed = screenOf(view, clicked.point);
    check(QLineF(placed, QPointF(400, 300)).length() < 2.0, "placed node stays under the cursor");
    view.endPickMode();
    check(QLineF(placed, screenOf(view, clicked.point)).length() < 2.0, "view stays after leaving placement");
}

void testManagerFlow() {
    context = "manager single node";
    gt::model::GuiModel model;
    model.addCuboidNode("cube", QVector3D(0, 0, 1), 2, 2, 2);
    SceneViewportWidget view;
    view.resize(900, 640);
    view.setGuiModel(&model);
    view.show();
    QApplication::processEvents();
    std::vector<NodeCreationDialog::Result> applied;
    int importCalls = 0;
    NodePlacementManager manager(&view, &view, NodePlacementManager::Callbacks{
        [&](NodeCreationDialog& dialog) {
            applied.push_back(dialog.result());
            const auto& c = applied.back().coord;
            model.addSingleNode("n", QVector3D(float(c[0]), float(c[1]), float(c[2])));
            view.setGuiModel(&model);
        },
        [] {},
        [&](NodeCreationDialog&) {
            ++importCalls;
            return 0;
        }});
    manager.open();
    NodeCreationDialog* dialog = (manager.*member(ManagerDialog{})).data();
    check(dialog != nullptr && manager.isOpen(), "dialog opened non-modally");
    check(!dialog->isModal(), "dialog is not modal");
    check(view.pickMode() == SceneViewportWidget::PickMode::Placement, "viewport in placement mode");
    bool hasTypeSelector = false;
    for (const QComboBox* combo : dialog->findChildren<QComboBox*>()) {
        hasTypeSelector = hasTypeSelector || combo->findText(QStringLiteral("三角板")) >= 0;
    }
    check(!hasTypeSelector, "no node type selector (3D nodes live in the solid modeller)");

    // 离屏平台的 QCursor::pos() 落在视口内，开始放置即已悬停；先离开以得到用户值。
    leave(view);
    const QVector3D typed = dialog->placementPoint();
    const QVector3D corner(1, -1, 2);
    hover(view, screenOf(view, corner));
    check(near(dialog->placementPoint(), corner), "dialog coordinates follow the snapped hover point");
    leave(view);
    check(near(dialog->placementPoint(), typed), "leaving the viewport restores the dialog coordinates");
    click(view, screenOf(view, corner));
    check(applied.size() == 1, "click creates one node");
    auto lastCoord = [&applied]() {
        const auto& c = applied.back().coord;
        return QVector3D(float(c[0]), float(c[1]), float(c[2]));
    };
    check(near(lastCoord(), corner), "created at the snapped corner");

    context = "typed coordinates";
    leave(view);
    typeText(view, QStringLiteral("1.5,-2,0.25"));
    check(view.placementInputText() == QStringLiteral("1.5,-2,0.25"), "typed text collects in the viewport");
    check(applied.size() == 1, "nothing is created before Enter");
    pressKey(view, Qt::Key_Return);
    check(applied.size() == 2 && near(lastCoord(), QVector3D(1.5f, -2.0f, 0.25f)), "x,y,z creates an absolute node");
    check(view.placementInputText().isEmpty(), "Enter clears the input");
    typeText(view, QStringLiteral("@1,0,0"));
    pressKey(view, Qt::Key_Enter);
    check(applied.size() == 3 && near(lastCoord(), QVector3D(2.5f, -2.0f, 0.25f)),
          "@dx,dy,dz is relative to the last node");
    typeText(view, QStringLiteral("@0 1"));
    pressKey(view, Qt::Key_Return);
    check(applied.size() == 4 && near(lastCoord(), QVector3D(2.5f, -1.0f, 0.25f)),
          "@dx,dy is relative in the XY work plane");
    typeText(view, QStringLiteral("3,4"));
    pressKey(view, Qt::Key_Return);
    check(applied.size() == 5 && near(lastCoord(), QVector3D(3.0f, 4.0f, 0.0f)), "x,y lies on the work plane");
    typeText(view, QStringLiteral("@2<90"));
    pressKey(view, Qt::Key_Return);
    check(applied.size() == 6 && near(lastCoord(), QVector3D(3.0f, 6.0f, 0.0f)), "@d<angle is planar polar");
    typeText(view, QStringLiteral("1,2,3,4"));
    pressKey(view, Qt::Key_Return);
    check(applied.size() == 6 && view.placementInputText() == QStringLiteral("1,2,3,4"),
          "invalid input keeps the text and creates nothing");
    pressKey(view, Qt::Key_Backspace);
    check(view.placementInputText() == QStringLiteral("1,2,3,"), "Backspace removes one character");
    pressKey(view, Qt::Key_Escape);
    check(view.placementInputText().isEmpty() && manager.isOpen(), "Esc first clears the input, dialog stays");
    typeText(view, QStringLiteral(",x"));
    check(view.placementInputText().isEmpty(), "separators/letters do not start an input");
    hover(view, screenOf(view, QVector3D(6.0f, 6.0f, 0.0f)), Qt::ControlModifier);
    typeText(view, QStringLiteral("2"));
    pressKey(view, Qt::Key_Return);
    check(applied.size() == 7 && near(lastCoord(), QVector3D(5.0f, 6.0f, 0.0f), 0.05f),
          "single number is a direct distance toward the cursor");

    context = "batch import hook";
    QPushButton* importButton = nullptr;
    for (QPushButton* button : dialog->findChildren<QPushButton*>()) {
        if (button->text().contains(QStringLiteral("批量导入"))) {
            importButton = button;
        }
    }
    check(importButton != nullptr, "dialog offers batch import");
    importButton->click();
    check(importCalls == 1 && manager.isOpen(), "batch import goes through the callback");

    context = "manager lifecycle";
    view.endPickMode();
    drainEvents();
    check(manager.isOpen() && view.pickMode() == SceneViewportWidget::PickMode::Placement,
          "generic pick end resumes placement");
    view.beginSubnodePick();
    drainEvents();
    check(!manager.isOpen() && view.pickMode() == SceneViewportWidget::PickMode::Subnode,
          "another picking tool closes the node dialog");
    view.endPickMode();
    manager.open();
    check(manager.handleEscape() && !manager.isOpen(), "Esc closes the dialog");
    drainEvents();
    check(view.pickMode() == SceneViewportWidget::PickMode::None, "closing ends placement");
    typeText(view, QStringLiteral("1"));
    check(view.placementInputText().isEmpty(), "typing is ignored outside placement");
}

void testTypedPointParser() {
    context = "typed point parser";
    using gt::modelling::TypedPointContext;
    QVector3D point;
    QString error;
    TypedPointContext xz;
    xz.planeAxis = 1;
    xz.planeOffset = 5.0;
    check(gt::modelling::parseTypedPoint(QStringLiteral(" 1，2 "), xz, &point, &error) && near(point, QVector3D(1, 5, 2)),
          "x,z on the XZ plane takes Y from the plane offset");
    check(gt::modelling::parseTypedPoint(QStringLiteral("@1,1"), xz, &point, &error) && near(point, QVector3D(1, 0, 1)),
          "relative input without base point starts at the origin");
    xz.hasBasePoint = true;
    xz.basePoint = QVector3D(1, 2, 3);
    check(gt::modelling::parseTypedPoint(QStringLiteral("@1;1"), xz, &point, &error) && near(point, QVector3D(2, 2, 4)),
          "relative in-plane input keeps the base normal coordinate");
    check(gt::modelling::parseTypedPoint(QStringLiteral("#-1e1 0 2.5"), xz, &point, &error)
              && near(point, QVector3D(-10, 0, 2.5f)),
          "# prefix, exponent and spaces");
    check(gt::modelling::parseTypedPoint(QStringLiteral("2<90"), xz, &point, &error) && near(point, QVector3D(0, 5, 2)),
          "absolute polar from the plane origin");
    check(!gt::modelling::parseTypedPoint(QStringLiteral("3"), xz, &point, &error) && !error.isEmpty(),
          "direct distance needs a cursor direction");
    check(!gt::modelling::parseTypedPoint(QStringLiteral("1,a,2"), xz, &point, &error), "non-numbers rejected");
    check(!gt::modelling::parseTypedPoint(QStringLiteral("@"), xz, &point, &error), "empty relative rejected");
    check(gt::modelling::isTypedPointCharacter(QLatin1Char('@')) && !gt::modelling::isTypedPointCharacter(QLatin1Char('x')),
          "typed character set");
}

void testCoordinateImport() {
    context = "coordinate text parser";
    using gt::io::NodeCoordinateLayout;
    auto parsed = gt::io::parseNodeCoordinateText(
        QStringLiteral("# survey points\r\nX Y Z\n0 0 0\n1,2,3\n\n4\t5\t6\n// note\nbad line\n7 8\n"));
    check(parsed.layout == NodeCoordinateLayout::Xyz && parsed.rows.size() == 4, "XYZ rows parsed");
    check(parsed.skipped.size() == 2 && parsed.skipped.front().lineNumber == 2, "header and bad line skipped");
    check(parsed.rows[1].lineNumber == 4 && parsed.rows[1].coord == std::array<double, 3>{1, 2, 3}, "comma separated");
    check(parsed.rows[3].coord == std::array<double, 3>{7, 8, 0}, "two columns put Z at 0");

    parsed = gt::io::parseNodeCoordinateText(QStringLiteral("ID X Y Z\n1 0 0 0\n2 1000 0 500\n"), 1.0e-3);
    check(parsed.layout == NodeCoordinateLayout::LabelXyz && parsed.rows.size() == 2, "integer first column is an id");
    check(parsed.rows[1].label == QStringLiteral("2") && parsed.rows[1].coord == std::array<double, 3>{1.0, 0.0, 0.5},
          "label kept and mm scaled to m");
    parsed = gt::io::parseNodeCoordinateText(QStringLiteral("N1, 0, 0, 0\nN2, 1, 1, 1\n"));
    check(parsed.layout == NodeCoordinateLayout::LabelXyz && parsed.rows.size() == 2
              && parsed.rows[1].label == QStringLiteral("N2"),
          "named rows");
    parsed = gt::io::parseNodeCoordinateText(QStringLiteral("1 0 0 0\n"), 1.0, NodeCoordinateLayout::Xyz);
    check(parsed.rows.size() == 1 && parsed.rows[0].coord == std::array<double, 3>{1, 0, 0}, "forced XYZ layout");

    std::vector<gt::io::NodeCoordinateRow> rows(3);
    rows[0].coord = {0, 0, 0};
    rows[1].coord = {1, 0, 0};
    rows[2].coord = {1 + 1.0e-8, 0, 0};
    const auto coincident = gt::io::markCoincidentRows(rows, {{0.0, 0.0, 0.0}});
    check(coincident == std::vector<bool>{true, false, true}, "coincident with model and earlier rows");

    context = "import dialog";
    QTemporaryDir dir;
    const QString path = dir.filePath(QStringLiteral("nodes.txt"));
    QFile file(path);
    check(file.open(QIODevice::WriteOnly), "temp file");
    file.write(QStringLiteral("编号 X Y Z\n1 0 0 0\n2 2 0 0\n3 2 2 0\n").toLocal8Bit());
    file.close();
    NodeImportDialog importDialog({{0.0, 0.0, 0.0}}, 1.5);
    check(importDialog.loadFile(path), "file loads (local 8-bit encoding)");
    const NodeImportDialog::Result result = importDialog.result();
    check(result.rows.size() == 2 && result.useLabels && result.rows[0].label == QStringLiteral("2"),
          "import skips the point already in the model");
    check(std::abs(result.mass - 1.5) < 1.0e-9, "mass defaults to the creation dialog's mass");
}

void testCopyDialogPick() {
    context = "copy dialog pick";
    CopyDialog dialog(QStringLiteral("Copy"), QStringLiteral("Copy node"),
                      {QStringLiteral("translate"), QStringLiteral("rectangular"), QStringLiteral("circular")});
    for (QComboBox* combo : dialog.findChildren<QComboBox*>()) {
        const int circular = combo->findData(QStringLiteral("circular"));
        if (circular >= 0) {
            combo->setCurrentIndex(circular);
        }
    }
    QPushButton* pickButton = nullptr;
    for (QPushButton* button : dialog.findChildren<QPushButton*>()) {
        if (button->text().contains(QStringLiteral("点选中心"))) {
            pickButton = button;
        }
    }
    check(pickButton != nullptr, "circular page offers a viewport pick");
    check(std::abs(dialog.result().totalAngleDeg - 360.0) < 1.0e-9, "default total angle is a full circle");
    QTimer::singleShot(0, pickButton, &QPushButton::click);
    check(dialog.exec() == CopyDialog::PickCenterResult, "pick button ends exec with PickCenterResult");
    dialog.setCenter(QVector3D(3, 4, 0));
    dialog.setRadius(2.5);
    const CopyDialog::Result result = dialog.result();
    check(result.mode == CopyDialog::Mode::Circular && near(result.center, QVector3D(3, 4, 0))
              && std::abs(result.radius - 2.5) < 1.0e-9,
          "picked center and radius written back");
}

} // namespace

int main(int argc, char** argv) {
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc, argv);
    try {
        testSolidFeatures();
        testModelCandidates();
        testViewportPlacement();
        testEmptyModel();
        testManagerFlow();
        testTypedPointParser();
        testCoordinateImport();
        testCopyDialogPick();
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        return 1;
    }
    std::cout << "NodePlacementTests passed " << checks << " checks\n";
    return 0;
}
