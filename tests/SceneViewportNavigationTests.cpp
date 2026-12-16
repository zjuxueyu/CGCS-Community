#include "SceneViewportWidget.h"

#include <QApplication>
#include <QEventLoop>
#include <QFocusEvent>
#include <QHideEvent>
#include <QMouseEvent>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>
#include <QVariantAnimation>
#include <QWheelEvent>
#include <QWindow>

#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &SceneViewportWidget::Field>;
ACCESS(Pan, QPointF SceneViewportWidget::*, panOffset_)
ACCESS(Yaw, float SceneViewportWidget::*, yawDeg_)
ACCESS(Pitch, float SceneViewportWidget::*, pitchDeg_)
ACCESS(Zoom, float SceneViewportWidget::*, zoomScale_)
ACCESS(LeftPressed, bool SceneViewportWidget::*, mousePressed_)
ACCESS(RightPressed, bool SceneViewportWidget::*, rightMousePressed_)
ACCESS(DragSelecting, bool SceneViewportWidget::*, dragSelecting_)
ACCESS(OrbitAnchor, bool SceneViewportWidget::*, orbitAnchorActive_)
ACCESS(FirstPoint, int SceneViewportWidget::*, measurementStartSubnodeId_)
ACCESS(Annotations, QVector<SceneViewportWidget::AiAnnotation> SceneViewportWidget::*, measurementAnnotations_)
ACCESS(Segments, QVector<SceneViewportWidget::PreviewSegment> SceneViewportWidget::*, measurementSegments_)
ACCESS(CameraAnimation, QVariantAnimation* SceneViewportWidget::*, cameraAnimation_)
#undef ACCESS

QPointF projectedNode(SceneViewportWidget& viewport, int id);
template<auto Rect, auto Frame, auto Points> struct ProjectionAccess {
    friend QPointF projectedNode(SceneViewportWidget& viewport, int id) {
        const auto rect = (viewport.*Rect)();
        const auto frame = (viewport.*Frame)(rect);
        for (const auto& point : (viewport.*Points)(rect, frame))
            if (point.id == id) return point.screenPoint;
        throw std::runtime_error("fixture node not projected");
    }
};
template struct ProjectionAccess<&SceneViewportWidget::currentSafeRect,
    &SceneViewportWidget::computeProjectionFrame, &SceneViewportWidget::projectedSubnodes>;

using Interaction = SceneViewportWidget::InteractionMode;
using Pick = SceneViewportWidget::PickMode;
int checks = 0;
std::string context;
void check(bool value, const char* message) {
    ++checks;
    if (!value) throw std::runtime_error(context + ": " + message);
}
bool close(float a, float b) { return std::abs(a - b) < 1e-4f; }
void mouse(SceneViewportWidget& view, QEvent::Type type, QPointF point,
           Qt::MouseButton changed, Qt::MouseButtons held) {
    const QPointF global = view.mapToGlobal(point.toPoint());
    QMouseEvent event(type, point, global, changed, held, Qt::NoModifier);
    QApplication::sendEvent(&view, &event);
}
void press(SceneViewportWidget& view, QPointF p, Qt::MouseButton b, Qt::MouseButtons held) {
    mouse(view, QEvent::MouseButtonPress, p, b, held);
}
void move(SceneViewportWidget& view, QPointF p, Qt::MouseButtons held) {
    mouse(view, QEvent::MouseMove, p, Qt::NoButton, held);
}
void release(SceneViewportWidget& view, QPointF p, Qt::MouseButton b, Qt::MouseButtons held) {
    mouse(view, QEvent::MouseButtonRelease, p, b, held);
}
void click(SceneViewportWidget& view, QPointF p) {
    press(view, p, Qt::LeftButton, Qt::LeftButton);
    release(view, p, Qt::LeftButton, Qt::NoButton);
}
void beginPick(SceneViewportWidget& view, Pick mode) {
    switch (mode) {
    case Pick::None: break;
    case Pick::Owner: view.beginOwnerPick(); break;
    case Pick::Subnode: view.beginSubnodePick(); break;
    case Pick::Element: view.beginElementPick(); break;
    case Pick::Constraint: view.beginConstraintPick(); break;
    case Pick::Boundary: view.beginBoundaryPick(); break;
    case Pick::Measurement: check(view.beginMeasurement(), "measurement starts"); break;
    case Pick::Placement: view.beginPlacement({}); break;
    }
}
void cancelEvent(SceneViewportWidget& view, QEvent::Type type) {
    if (type == QEvent::FocusOut) {
        QFocusEvent event(type, Qt::ActiveWindowFocusReason);
        QApplication::sendEvent(&view, &event);
    } else if (type == QEvent::Hide) {
        QHideEvent event;
        QApplication::sendEvent(&view, &event);
    } else {
        QEvent event(type);
        QApplication::sendEvent(&view, &event);
    }
}
int addNode(gt::model::GuiModel& model, double x, double y) {
    const int id = model.addSingleNodePrecise("test node", gt::math::Vector3(x, y, 0));
    return model.findGeneralizedNode(id)->subnodes.front().id;
}
void drainEvents() {
    QEventLoop loop;
    QTimer::singleShot(25, &loop, &QEventLoop::quit);
    loop.exec();
}
#ifdef Q_OS_WIN
void nativeMouse(SceneViewportWidget& view, UINT message, WPARAM buttons, QPoint point) {
    check(view.isVisible() && view.windowHandle(), "native test has a visible platform window");
    const qreal ratio = view.devicePixelRatioF();
    const LPARAM position = MAKELPARAM(qRound(point.x() * ratio), qRound(point.y() * ratio));
    check(PostMessageW(reinterpret_cast<HWND>(view.winId()), message, buttons, position), "native message posted only to own test viewport");
    drainEvents();
}
void nativeClick(SceneViewportWidget& view, QPoint point) {
    nativeMouse(view, WM_MOUSEMOVE, 0, point);
    nativeMouse(view, WM_LBUTTONDOWN, MK_LBUTTON, point);
    check(view.*member(LeftPressed{}), "native left press reaches viewport");
    nativeMouse(view, WM_LBUTTONUP, 0, point);
    check(!(view.*member(LeftPressed{})), "native left release clears gesture");
}
#endif
}

int main(int argc, char** argv) {
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    format.setStencilBufferSize(8);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc, argv);
    QTemporaryDir settings;
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settings.path());
    app.setOrganizationName("CGCS-navigation-tests");
    app.setApplicationName("isolated-settings");
    app.setStyle("Fusion");
    try {
        gt::model::GuiModel model;
        const int a = addNode(model, -2, -1), b = addNode(model, 3, 2);
        const int element = model.addElement("line", std::vector<int>{a, b}, 1, "cable", 100, 5);
        check(element > 0, "fixture element created");
        SceneViewportWidget view;
        view.resize(800, 560);
        view.setGuiModel(&model);
        view.show();
        QApplication::processEvents();
        view.setViewPreset(SceneViewportWidget::ViewPreset::Top);
        view.fitView();
        QApplication::processEvents();
        check(view.isVisible(), "real viewport window shown");

        int selectionEvents = 0, pickEvents = 0, modeEvents = 0;
        QObject::connect(&view, &SceneViewportWidget::selectedSubnodeIdsChanged, [&] { ++selectionEvents; });
        QObject::connect(&view, &SceneViewportWidget::boxSelectionRequested, [&] { ++selectionEvents; });
        QObject::connect(&view, &SceneViewportWidget::ownerPicked, [&] { ++pickEvents; });
        QObject::connect(&view, &SceneViewportWidget::subnodePicked, [&] { ++pickEvents; });
        QObject::connect(&view, &SceneViewportWidget::elementPicked, [&] { ++pickEvents; });
        QObject::connect(&view, &SceneViewportWidget::elementSegmentPicked, [&] { ++pickEvents; });
        QObject::connect(&view, &SceneViewportWidget::constraintPicked, [&] { ++pickEvents; });
        QObject::connect(&view, &SceneViewportWidget::beamElementPicked, [&] { ++pickEvents; });
        QObject::connect(&view, &SceneViewportWidget::pickModeEnded, [&] { ++modeEvents; });
        QObject::connect(&view, &SceneViewportWidget::measurementActiveChanged, [&] { ++modeEvents; });
        const auto prepare = [&](Interaction interaction, Pick pick) {
            cancelEvent(view, QEvent::UngrabMouse);
            view.endPickMode();
            view.setInteractionMode(interaction);
            view.setViewPreset(SceneViewportWidget::ViewPreset::Top);
            view.fitView();
            view.setSelectedSubnodeIds({b});
            beginPick(view, pick);
            selectionEvents = pickEvents = modeEvents = 0;
        };

        for (const Interaction interaction : {Interaction::Selection, Interaction::Pan, Interaction::Rotate, Interaction::ZoomBox}) {
            for (const Pick pick : {Pick::None, Pick::Owner, Pick::Subnode, Pick::Element, Pick::Constraint, Pick::Boundary, Pick::Measurement, Pick::Placement}) {
                context = "mode " + std::to_string(static_cast<int>(interaction)) + "/" + std::to_string(static_cast<int>(pick));
                prepare(interaction, pick);
                const auto cursor = view.cursor().shape();
                if (pick == Pick::Measurement) click(view, projectedNode(view, a));
                const int firstPoint = view.*member(FirstPoint{});
                const QPointF pan = view.*member(Pan{});
                const float yaw = view.*member(Yaw{}), pitch = view.*member(Pitch{}), zoom = view.*member(Zoom{});
                press(view, {120, 120}, Qt::MiddleButton, Qt::MiddleButton);
                check(view.cursor().shape() == Qt::ClosedHandCursor, "middle press shows grab cursor");
                move(view, {143, 137}, Qt::MiddleButton);
                move(view, {111, 164}, Qt::MiddleButton);
                check(view.*member(Pan{}) == pan + QPointF(-9, 44), "middle movement follows incremental screen delta");
                release(view, {111, 164}, Qt::MiddleButton, Qt::NoButton);
                check(view.cursor().shape() == cursor, "release restores previous tool cursor");
                check(view.interactionMode() == interaction && view.pickMode() == pick, "temporary pan preserves both modes");
                check(view.*member(FirstPoint{}) == firstPoint, "temporary pan preserves pending measurement");
                check(view.selectedSubnodeIds() == QVector<int>{b}, "existing node selection preserved");
                check(selectionEvents == 0 && pickEvents == 0 && modeEvents == 0, "pan emits no picking/selection/mode events");
                check(close(view.*member(Yaw{}), yaw) && close(view.*member(Pitch{}), pitch) && close(view.*member(Zoom{}), zoom), "pan changes neither orientation nor zoom");
                move(view, {320, 320}, Qt::NoButton);
                check(view.*member(Pan{}) == pan + QPointF(-9, 44), "released middle does not keep dragging");
                if (pick == Pick::Measurement) {
                    click(view, projectedNode(view, b));
                    check(!(view.*member(Annotations{})).isEmpty() && view.*member(FirstPoint{}) == 0, "second point completes measurement after pan");
                }
            }
        }

        context = "completed measurement";
        prepare(Interaction::Selection, Pick::Measurement);
        click(view, projectedNode(view, a));
        click(view, projectedNode(view, b));
        const auto annotation = (view.*member(Annotations{})).front().text;
        const auto segmentCount = (view.*member(Segments{})).size();
        press(view, {80, 80}, Qt::MiddleButton, Qt::MiddleButton);
        move(view, {140, 95}, Qt::MiddleButton);
        release(view, {140, 95}, Qt::MiddleButton, Qt::NoButton);
        check((view.*member(Annotations{})).front().text == annotation && (view.*member(Segments{})).size() == segmentCount, "completed measurement label and path survive pan");

        context = "overlapping buttons";
        prepare(Interaction::Selection, Pick::Subnode);
        const QPointF nodePoint = projectedNode(view, a);
        press(view, nodePoint, Qt::LeftButton, Qt::LeftButton);
        move(view, nodePoint + QPointF(40, 40), Qt::LeftButton);
        check(view.*member(DragSelecting{}), "left selection drag started");
        press(view, nodePoint, Qt::MiddleButton, Qt::LeftButton | Qt::MiddleButton);
        check(!(view.*member(LeftPressed{})) && !(view.*member(DragSelecting{})), "middle cancels pending left selection drag");
        press(view, nodePoint, Qt::RightButton, Qt::LeftButton | Qt::RightButton | Qt::MiddleButton);
        press(view, nodePoint, Qt::LeftButton, Qt::LeftButton | Qt::RightButton | Qt::MiddleButton);
        check(!(view.*member(LeftPressed{})) && !(view.*member(RightPressed{})), "other presses cannot steal active middle pan");
        const auto mixedPan = view.*member(Pan{});
        move(view, nodePoint + QPointF(17, 21), Qt::LeftButton | Qt::RightButton | Qt::MiddleButton);
        check(view.*member(Pan{}) == mixedPan + QPointF(17, 21), "middle remains the active gesture with multiple held buttons");
        release(view, nodePoint + QPointF(17, 21), Qt::MiddleButton, Qt::LeftButton | Qt::RightButton);
        const auto afterMiddle = view.*member(Pan{});
        const float afterYaw = view.*member(Yaw{});
        move(view, nodePoint + QPointF(60, 60), Qt::LeftButton | Qt::RightButton);
        release(view, projectedNode(view, a), Qt::LeftButton, Qt::RightButton);
        release(view, projectedNode(view, a), Qt::RightButton, Qt::NoButton);
        check(view.*member(Pan{}) == afterMiddle && close(view.*member(Yaw{}), afterYaw), "old held buttons do not restart a cancelled gesture");
        check(selectionEvents == 0 && pickEvents == 0, "mixed-button releases cannot select or pick");
        click(view, projectedNode(view, a));
        check(pickEvents == 1, "a fresh left click resumes original picker");

        context = "middle replaces rotation";
        prepare(Interaction::Selection, Pick::None);
        press(view, {250, 200}, Qt::RightButton, Qt::RightButton);
        move(view, {270, 210}, Qt::RightButton);
        check(view.*member(RightPressed{}), "right drag starts normally");
        press(view, {270, 210}, Qt::MiddleButton, Qt::RightButton | Qt::MiddleButton);
        const float rotatedYaw = view.*member(Yaw{}), rotatedPitch = view.*member(Pitch{});
        const auto rotatedPan = view.*member(Pan{});
        move(view, {300, 240}, Qt::RightButton | Qt::MiddleButton);
        check(!(view.*member(RightPressed{})) && !(view.*member(OrbitAnchor{})), "middle cancels rotation and orbit anchor");
        check(close(view.*member(Yaw{}), rotatedYaw) && close(view.*member(Pitch{}), rotatedPitch) && view.*member(Pan{}) == rotatedPan + QPointF(30, 30), "rotation takeover pans without changing angles");
        release(view, {300, 240}, Qt::RightButton, Qt::MiddleButton);
        move(view, {310, 250}, Qt::MiddleButton);
        check(view.*member(Pan{}) == rotatedPan + QPointF(40, 40), "right release does not interrupt middle pan");
        release(view, {310, 250}, Qt::MiddleButton, Qt::NoButton);

        for (const auto cancellation : {QEvent::UngrabMouse, QEvent::FocusOut, QEvent::WindowDeactivate, QEvent::Hide}) {
            for (const auto button : {Qt::LeftButton, Qt::RightButton, Qt::MiddleButton}) {
                context = "cancel " + std::to_string(cancellation) + "/" + std::to_string(button);
                prepare(Interaction::Selection, Pick::Subnode);
                const auto cursor = view.cursor().shape();
                press(view, {100, 100}, button, button);
                move(view, {125, 140}, button);
                cancelEvent(view, cancellation);
                const auto pan = view.*member(Pan{});
                const auto yaw = view.*member(Yaw{}), pitch = view.*member(Pitch{});
                check(!(view.*member(LeftPressed{})) && !(view.*member(RightPressed{})) && !(view.*member(DragSelecting{})) && !(view.*member(OrbitAnchor{})), "cancellation clears all prior drag state");
                check(view.cursor().shape() == cursor, "cancellation restores picker cursor");
                move(view, {190, 220}, button);
                release(view, projectedNode(view, a), button, Qt::NoButton);
                check(view.*member(Pan{}) == pan && close(view.*member(Yaw{}), yaw) && close(view.*member(Pitch{}), pitch), "cancelled gesture stays inactive on stale move/release");
                check(pickEvents == 0 && selectionEvents == 0 && modeEvents == 0 && view.pickMode() == Pick::Subnode, "cancellation preserves picker and emits no accidental selection");
            }
        }

        context = "missing middle release";
        prepare(Interaction::Pan, Pick::None);
        press(view, {200, 200}, Qt::MiddleButton, Qt::MiddleButton);
        move(view, {220, 210}, Qt::MiddleButton);
        const auto beforeMissingRelease = view.*member(Pan{});
        move(view, {300, 300}, Qt::NoButton);
        check(view.*member(Pan{}) == beforeMissingRelease && view.cursor().shape() == Qt::OpenHandCursor, "button-state mismatch cancels pan without applying stale movement");
        move(view, {330, 330}, Qt::MiddleButton);
        check(view.*member(Pan{}) == beforeMissingRelease, "held-button move alone cannot restart pan");

        context = "toolbar pan and right rotation compatibility";
        prepare(Interaction::Pan, Pick::None);
        auto pan = view.*member(Pan{});
        press(view, {100, 100}, Qt::LeftButton, Qt::LeftButton);
        move(view, {119, 87}, Qt::LeftButton);
        release(view, {119, 87}, Qt::LeftButton, Qt::NoButton);
        check(view.*member(Pan{}) == pan + QPointF(19, -13), "original toolbar left-button pan remains functional");
        prepare(Interaction::Selection, Pick::None);
        view.setViewAngles(34, 24);
        press(view, {200, 200}, Qt::RightButton, Qt::RightButton);
        move(view, {220, 210}, Qt::RightButton);
        release(view, {220, 210}, Qt::RightButton, Qt::NoButton);
        check(close(view.*member(Yaw{}), 45) && close(view.*member(Pitch{}), 28), "right-button rotation retains existing sensitivity");
        const auto zoom = view.*member(Zoom{});
        QWheelEvent wheel({300, 250}, view.mapToGlobal(QPoint(300, 250)), QPoint(), QPoint(0, 120), Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase, false);
        QApplication::sendEvent(&view, &wheel);
        check(view.*member(Zoom{}) > zoom, "wheel still zooms in");

        context = "camera animation takeover";
        prepare(Interaction::Selection, Pick::None);
        view.focusOnModelPoints({QVector3D(-2, -1, 0), QVector3D(3, 2, 0)}, 0.6, 500, true, 10, 20);
        auto* animation = view.*member(CameraAnimation{});
        check(animation != nullptr && animation->state() == QAbstractAnimation::Running, "focus animation fixture is active");
        press(view, {200, 200}, Qt::MiddleButton, Qt::MiddleButton);
        check(animation->state() == QAbstractAnimation::Stopped, "middle drag stops pending camera animation");
        pan = view.*member(Pan{});
        move(view, {235, 245}, Qt::MiddleButton);
        release(view, {235, 245}, Qt::MiddleButton, Qt::NoButton);
        QEventLoop loop;
        QTimer::singleShot(40, &loop, &QEventLoop::quit);
        loop.exec();
        check(view.*member(Pan{}) == pan + QPointF(35, 45), "stopped animation cannot overwrite manual pan");
        check(model.generalizedNodes().size() == 2 && model.elements().size() == 1 && model.findElement(element)->restLength == 5, "navigation preserves model data");

#ifdef Q_OS_WIN
        context = "native Windows automatic mouse capture";
        prepare(Interaction::Selection, Pick::Measurement);
        const HWND handle = reinterpret_cast<HWND>(view.winId());
        SetForegroundWindow(handle);
        SetActiveWindow(handle);
        drainEvents();
        nativeClick(view, projectedNode(view, a).toPoint());
        check(view.*member(FirstPoint{}) == a, "native left release records first measurement point");
        pan = view.*member(Pan{});
        nativeMouse(view, WM_MBUTTONDOWN, MK_MBUTTON, {200, 200});
        check(view.cursor().shape() == Qt::ClosedHandCursor && GetCapture() == handle, "native middle press receives Windows automatic capture");
        nativeMouse(view, WM_MOUSEMOVE, MK_MBUTTON, {224, 216});
        check(QLineF(view.*member(Pan{}), pan + QPointF(24, 16)).length() < 1.0, "native middle movement pans through platform event delivery");
        const auto nativePan = view.*member(Pan{});
        nativeMouse(view, WM_MBUTTONUP, 0, {224, 216});
        check(GetCapture() != handle && view.cursor().shape() == Qt::CrossCursor, "native middle release restores picker and releases capture");
        check(view.pickMode() == Pick::Measurement && view.*member(FirstPoint{}) == a, "native pan preserves unfinished measurement");
        nativeMouse(view, WM_MOUSEMOVE, 0, {240, 240});
        check(view.*member(Pan{}) == nativePan, "native released middle does not keep panning");
        nativeClick(view, projectedNode(view, b).toPoint());
        check(!(view.*member(Annotations{})).isEmpty() && view.*member(FirstPoint{}) == 0, "native second point completes measurement despite automatic capture release");
        prepare(Interaction::Selection, Pick::Subnode);
        nativeClick(view, projectedNode(view, a).toPoint());
        check(pickEvents == 1, "native normal node picking still completes on release");
#endif

        if (argc > 1) check(view.grabFramebuffer().save(QString::fromLocal8Bit(argv[1]) + "/viewport.png"), "native viewport screenshot saved");
        view.close();
        std::cout << "PASS viewport navigation CHECKS=" << checks << std::endl;
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL viewport navigation after " << checks << " checks: " << error.what() << std::endl;
        return 1;
    }
}
