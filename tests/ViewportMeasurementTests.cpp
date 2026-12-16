#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QFileInfo>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QToolButton>
#include <iostream>
#include <stdexcept>

namespace {
template<class Tag, typename Tag::type Member> struct Access { friend typename Tag::type member(Tag) { return Member; } };
#define ACCESS(Name, Type, Class, Field) struct Name { using type=Type; friend type member(Name); }; template struct Access<Name, &Class::Field>;
ACCESS(Annotations, QVector<SceneViewportWidget::AiAnnotation> SceneViewportWidget::*, SceneViewportWidget, measurementAnnotations_)
ACCESS(AiAnnotations, QVector<SceneViewportWidget::AiAnnotation> SceneViewportWidget::*, SceneViewportWidget, aiAnnotations_)
ACCESS(StartNode, int SceneViewportWidget::*, SceneViewportWidget, measurementStartSubnodeId_)
ACCESS(Segments, QVector<SceneViewportWidget::PreviewSegment> SceneViewportWidget::*, SceneViewportWidget, measurementSegments_)
ACCESS(MeasureNode, void(SceneViewportWidget::*)(int), SceneViewportWidget, measureSubnode)
ACCESS(MeasureElement, void(SceneViewportWidget::*)(int,bool), SceneViewportWidget, measureElement)
ACCESS(Model, gt::model::GuiModel MainWindow::*, MainWindow, guiModel_)
ACCESS(Viewport, SceneViewportWidget* MainWindow::*, MainWindow, viewport_)
ACCESS(Bindings, void(MainWindow::*)(bool), MainWindow, refreshSceneModelBindings)
#undef ACCESS

int checks = 0;
void check(bool condition, const char* message) {
    ++checks;
    if (!condition) throw std::runtime_error(message);
}
int node(gt::model::GuiModel& model, double x, double y, double z) {
    const int owner = model.addSingleNodePrecise(QStringLiteral("点"), gt::math::Vector3(x, y, z));
    return model.findGeneralizedNode(owner)->subnodes.front().id;
}
QPointF screenPoint(SceneViewportWidget& viewport, int id);
void overlayImage(SceneViewportWidget& viewport, const QString& path);
template<auto Rect, auto Frame, auto Points, auto Overlay> struct ProjectionAccess {
    friend QPointF screenPoint(SceneViewportWidget& viewport, int id) {
        const auto rect = (viewport.*Rect)();
        const auto frame = (viewport.*Frame)(rect);
        for (const auto& point : (viewport.*Points)(rect, frame))
            if (point.id == id) return point.screenPoint;
        throw std::runtime_error("node not projected");
    }
    friend void overlayImage(SceneViewportWidget& viewport, const QString& path) {
        QImage image(viewport.size(), QImage::Format_ARGB32_Premultiplied);
        image.fill(QColor(23, 28, 34));
        QPainter painter(&image);
        const auto rect = (viewport.*Rect)();
        const auto frame = (viewport.*Frame)(rect);
        const auto points = (viewport.*Points)(rect, frame);
        (viewport.*Overlay)(painter, rect, frame, points, 1.0);
        painter.end();
        check(image.save(path), "measurement overlay saved");
    }
};
template struct ProjectionAccess<&SceneViewportWidget::currentSafeRect, &SceneViewportWidget::computeProjectionFrame,
    &SceneViewportWidget::projectedSubnodes, &SceneViewportWidget::renderForegroundOverlay>;
void click(SceneViewportWidget& viewport, const QPointF& point) {
    QMouseEvent press(QEvent::MouseButtonPress, point, point, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent release(QEvent::MouseButtonRelease, point, point, Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(&viewport, &press);
    QApplication::sendEvent(&viewport, &release);
}
QString text(SceneViewportWidget& viewport) {
    const auto& entries = viewport.*member(Annotations{});
    return entries.isEmpty() ? QString() : entries.front().text;
}
}

int main(int argc, char** argv) {
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    format.setStencilBufferSize(8);
    format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc, argv);
    QTemporaryDir settings;
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settings.path());
    app.setOrganizationName("CGCS-measurement-tests");
    app.setApplicationName("isolated-settings");
    app.setStyle("Fusion");
    gt::ui::UiScale::instance().initialize();
    try {
        gt::model::GuiModel model;
        const int a = node(model, 0, 0, 0), b = node(model, 3, 0, 0), c = node(model, 3, 4, 0);
        const int d = node(model, -2, -2, 0), e = node(model, -2, 3, 0);
        const int line = model.addElement("polyline", std::vector<int>{a,b,c}, 1, "cable", 100, 6.5);
        const int beam = model.addBeamElement("beam", d, e, 2.06e11, 1e-4, 1e-8, 1e-8, 1e-8, 0, .3);
        check(line > 0 && beam > 0, "measurement fixtures built");
        SceneViewportWidget viewport;
        viewport.resize(900, 640);
        viewport.setGuiModel(&model);
        viewport.setViewPreset(SceneViewportWidget::ViewPreset::Top);
        viewport.fitView();
        viewport.setSelectedSubnodeIds({b});
        SceneViewportWidget::AiAnnotation existing;
        existing.text = "existing AI note";
        viewport.setAiAnnotations({existing});
        int selectionEvents = 0, creationPickEvents = 0;
        QObject::connect(&viewport, &SceneViewportWidget::selectedSubnodeIdsChanged, [&] { ++selectionEvents; });
        QObject::connect(&viewport, &SceneViewportWidget::subnodePicked, [&] { ++creationPickEvents; });
        QObject::connect(&viewport, &SceneViewportWidget::elementPicked, [&] { ++creationPickEvents; });
        QObject::connect(&viewport, &SceneViewportWidget::beamElementPicked, [&] { ++creationPickEvents; });
        check(viewport.beginMeasurement(), "measurement mode starts");
        click(viewport, screenPoint(viewport, a));
        check(viewport.*member(StartNode{}) == a && text(viewport).isEmpty(), "first point is retained");
        click(viewport, screenPoint(viewport, a));
        check(viewport.*member(StartNode{}) == a && text(viewport).isEmpty(), "same point does not finish a pair");
        click(viewport, screenPoint(viewport, c));
        check(text(viewport).endsWith("\n5 m") && viewport.*member(StartNode{}) == 0, "two-point distance uses 3D Euclidean coordinates");
        check((viewport.*member(Annotations{})).front().isDimension, "two-point annotation includes dimension arrows");
        if (argc > 1) overlayImage(viewport, QString::fromLocal8Bit(argv[1]) + "/two-points.png");
        click(viewport, (screenPoint(viewport, a) + screenPoint(viewport, b)) * .5);
        check(text(viewport).contains(QStringLiteral("各段总长")) && text(viewport).endsWith("\n7 m"), "polyline length is the sum, not chord or rest length");
        check((viewport.*member(Segments{})).size() == 2 && !(viewport.*member(Annotations{})).front().isDimension, "polyline highlights its actual segments instead of a chord dimension");
        if (argc > 1) overlayImage(viewport, QString::fromLocal8Bit(argv[1]) + "/polyline.png");
        click(viewport, (screenPoint(viewport, d) + screenPoint(viewport, e)) * .5);
        check(text(viewport).contains(QStringLiteral("梁单元")) && text(viewport).endsWith("\n5 m"), "beam has its own ID namespace and is clickable");
        check(selectionEvents == 0 && creationPickEvents == 0 && viewport.selectedSubnodeIds() == QVector<int>{b}, "measurement does not change selection or emit modelling pick signals");
        check(model.findElement(line)->restLength == 6.5 && model.elements().size() == 1, "measurement leaves model unchanged");
        check((viewport.*member(AiAnnotations{})).size() == 1, "existing AI annotations preserved");
        viewport.endPickMode();
        check(text(viewport).isEmpty() && (viewport.*member(Segments{})).isEmpty(), "exit removes temporary measurement");
        viewport.beginSubnodePick("creation picker");
        check(!viewport.beginMeasurement() && viewport.pickMode() == SceneViewportWidget::PickMode::Subnode, "measurement cannot steal an active creation picker");
        viewport.endPickMode();
        viewport.beginMeasurement();
        viewport.setInteractionMode(SceneViewportWidget::InteractionMode::Selection);
        check(viewport.pickMode() == SceneViewportWidget::PickMode::None, "selection/pan/rotate toolbar can exit measurement");
        viewport.beginMeasurement();
        click(viewport, screenPoint(viewport, a));
        viewport.beginElementPick("creation picker");
        check(viewport.*member(StartNode{}) == 0 && viewport.pickMode() == SceneViewportWidget::PickMode::Element, "another picker cleanly ends measurement");
        viewport.endPickMode();
        viewport.beginMeasurement();
        click(viewport, screenPoint(viewport, a));
        viewport.setGuiModel(&model);
        check(viewport.pickMode() == SceneViewportWidget::PickMode::None && viewport.*member(StartNode{}) == 0, "same-pointer model refresh clears stale measurements");

        gt::model::GuiModel precision;
        const int p = node(precision, 1e8, 0, 0), q = node(precision, 1e8 + .125, 0, 0), r = node(precision, 1e8, 0, 12);
        viewport.setGuiModel(&precision);
        viewport.beginMeasurement();
        (viewport.*member(MeasureNode{}))(p);
        (viewport.*member(MeasureNode{}))(q);
        check(text(viewport).endsWith("\n0.125 m"), "measurement preserves small distance at large coordinates");
        (viewport.*member(MeasureNode{}))(p);
        (viewport.*member(MeasureNode{}))(r);
        check(text(viewport).endsWith("\n12 m"), "out-of-plane distance is measured in 3D");
        viewport.endPickMode();

        MainWindow window;
        QToolButton* button = nullptr;
        for (auto* candidate : window.findChildren<QToolButton*>())
            if (candidate->property("utilityAction").toString() == "measure") button = candidate;
        check(button != nullptr && button->isCheckable() && !button->icon().isNull(), "left rail has an accessible ruler toggle");
        window.*member(Model{}) = model;
        (window.*member(Bindings{}))(true);
        auto* scene = window.*member(Viewport{});
        check(scene != nullptr, "real window viewport available");
        button->click();
        check(button->isChecked() && scene->pickMode() == SceneViewportWidget::PickMode::Measurement, "rail button activates measurement");
        (scene->*member(MeasureElement{}))(line, false);
        if (argc > 1 && !qEnvironmentVariableIsSet("QT_QPA_PLATFORM")) {
            window.setAttribute(Qt::WA_DontShowOnScreen);
            window.resize(1360, 900);
            window.show();
            QApplication::processEvents();
            scene->setViewPreset(SceneViewportWidget::ViewPreset::Top);
            scene->fitView();
            QApplication::processEvents();
            check(text(*scene).endsWith("\n7 m"), "measurement survives view initialization and camera changes");
            check(scene->grabFramebuffer().save(QString::fromLocal8Bit(argv[1]) + "/viewport.png"), "native viewport framebuffer saved");
            check(window.grab().save(QString::fromLocal8Bit(argv[1]) + "/window.png"), "native window screenshot saved");
            check(scene->renderToImage(scene->size()).save(QString::fromLocal8Bit(argv[1]) + "/export.png"), "measurement appears in native image export");
        }
        scene->setAiAnnotations({existing});
        QKeyEvent escape(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
        QApplication::sendEvent(scene, &escape);
        check(!button->isChecked() && scene->pickMode() == SceneViewportWidget::PickMode::None && text(*scene).isEmpty(), "Escape exits and synchronizes rail button");
        check(scene->aiAnnotationCount() == 1, "exiting measurement takes priority over clearing AI notes");
        QKeyEvent clearNotes(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
        QApplication::sendEvent(scene, &clearNotes);
        check(scene->aiAnnotationCount() == 0, "Escape clears AI notes in the idle viewport");
        button->click();
        button->click();
        check(!button->isChecked() && scene->pickMode() == SceneViewportWidget::PickMode::None, "second rail click exits measurement");
        std::cout << "PASS measurement CHECKS=" << checks << std::endl;
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL measurement after " << checks << " checks: " << error.what() << std::endl;
        return 1;
    }
}
