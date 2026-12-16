// Native-object integration test (link against the native target, excluding main.cpp).
#include "SceneViewportWidget.h"
#include <QApplication>
#include <QDialog>
#include <QDialogButtonBox>
#include <QLineEdit>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QOpenGLShaderProgram>
#include <QPushButton>
#include <QSettings>
#include <QSlider>
#include <QTemporaryDir>
#include <QTimer>
#include <cmath>
#include <functional>
#include <iostream>

namespace {
using Range = std::array<double, 2>;
template<class Tag, typename Tag::type Member>
struct Access { friend typename Tag::type member(Tag) { return Member; } };
#define ACCESS(Name, Type, Field) \
    struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &SceneViewportWidget::Field>;
ACCESS(ElementColor, QColor(SceneViewportWidget::*)(double) const, elementScalarColor)
ACCESS(NodalColor, QColor(SceneViewportWidget::*)(double) const, nodalScalarColor)
ACCESS(LegendRange, Range(SceneViewportWidget::*)() const, scalarLegendRange)
ACCESS(LegendRect, QRectF(SceneViewportWidget::*)(const QRectF&, double) const, scalarLegendRect)
ACCESS(Revision, int SceneViewportWidget::*, sectionGpuRevision_)
ACCESS(Shader, QOpenGLShaderProgram* SceneViewportWidget::*, sectionGpuShaderProgram_)
#undef ACCESS
int checks = 0, failures = 0;
void check(bool condition, const char* message) {
    ++checks;
    if (!condition) { ++failures; std::cerr << "FAIL: " << message << '\n'; }
}
bool blue(const QColor& c) { return c.blue() > c.red() + 60; }
bool red(const QColor& c) { return c.red() > c.blue() + 60; }
bool green(const QColor& c) { return c.green() > c.red() + 60 && c.green() > c.blue() + 60; }

void edit(SceneViewportWidget& view, const std::function<void(QDialog*)>& action) {
    bool opened = false;
    QTimer timer;
    timer.setSingleShot(true);
    QObject::connect(&timer, &QTimer::timeout, [&] {
        auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        opened = dialog && dialog->objectName() == QStringLiteral("scalarColorRangeDialog");
        if (opened) action(dialog);
        if (dialog && dialog->isVisible()) dialog->reject();
    });
    timer.start(0);
    const QRectF rect = (view.*member(LegendRect{}))(QRectF(view.rect()).adjusted(24, 24, -24, -24), 1.0);
    const QPointF point = rect.center();
    QMouseEvent press(QEvent::MouseButtonPress, point, point, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QMouseEvent release(QEvent::MouseButtonRelease, point, point, Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QMouseEvent dbl(QEvent::MouseButtonDblClick, point, point, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(&view, &press);
    QApplication::sendEvent(&view, &release);
    QApplication::sendEvent(&view, &dbl);
    check(opened, "double click opens range editor");
}
void enter(QDialog* dialog, const QString& minimum, const QString& maximum) {
    dialog->findChild<QLineEdit*>(QStringLiteral("scalarMinimum"))->setText(minimum);
    dialog->findChild<QLineEdit*>(QStringLiteral("scalarMaximum"))->setText(maximum);
    dialog->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->click();
}
}

int main(int argc, char** argv) {
    const bool native = argc > 1 && QString::fromLocal8Bit(argv[1]) == QStringLiteral("--native");
    if (!native) qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    QTemporaryDir settings;
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settings.path());
    QApplication::setOrganizationName(QStringLiteral("CGCS-Test"));
    QApplication::setApplicationName(QStringLiteral("ScalarColorRange"));
    SceneViewportWidget view;
    view.resize(1000, 700);
    int picks = 0;
    QObject::connect(&view, &SceneViewportWidget::elementPicked, [&] { ++picks; });
    QObject::connect(&view, &SceneViewportWidget::boxSelectionRequested, [&] { ++picks; });
    SceneViewportWidget::ElementScalarStyle stress;
    stress.enabled = true; stress.maxAbsValue = 6; stress.displayMinValue = 5; stress.displayMaxValue = 6;
    stress.label = QStringLiteral("应力 MPa"); stress.valuesByElementId = {{1,5},{2,5.5},{3,6}};
    view.setElementScalarStyle(stress);
    auto elementColor = [&](double v) { return (view.*member(ElementColor{}))(v); };
    auto nodalColor = [&](double v) { return (view.*member(NodalColor{}))(v); };
    const QColor original = elementColor(5);
    const int beforeRevision = view.*member(Revision{});
    check((view.*member(LegendRange{}))() == Range{-6,6}, "automatic stress range is symmetric for positive-only data");
    edit(view, [&](QDialog* dialog) {
        check(dialog->findChild<QLineEdit*>(QStringLiteral("scalarMinimum"))->text().toDouble() == -6
                  && dialog->findChild<QLineEdit*>(QStringLiteral("scalarMaximum"))->text().toDouble() == 6,
              "initial editor bounds match symmetric palette");
        auto* minSlider = dialog->findChild<QSlider*>(QStringLiteral("scalarMinimumSlider"));
        auto* maxSlider = dialog->findChild<QSlider*>(QStringLiteral("scalarMaximumSlider"));
        check(minSlider && maxSlider && minSlider->value() == minSlider->minimum()
                  && maxSlider->value() == maxSlider->maximum(),
              "sliders span data range and pin values outside it to the ends");
        enter(dialog, "5", "6");
    });
    check(blue(elementColor(5)) && green(elementColor(5.5)) && red(elementColor(6)), "5..6 uses full palette");
    check(elementColor(4) == elementColor(5) && elementColor(7) == elementColor(6), "outliers clamp to endpoints");
    check((view.*member(LegendRange{}))() == std::array<double,2>{5,6}, "legend matches custom mapping");
    check((view.*member(Revision{})) > beforeRevision, "render caches invalidated");
    check(picks == 0, "colorbar interaction does not select underlying model");
    edit(view, [&](QDialog* dialog) {
        enter(dialog, "6", "5"); check(dialog->isVisible(), "reversed range rejected");
        enter(dialog, "5", "5"); check(dialog->isVisible(), "zero span rejected");
        enter(dialog, "nan", "6"); check(dialog->isVisible(), "nonfinite input rejected");
        enter(dialog, "", "6"); check(dialog->isVisible(), "empty input rejected");
        dialog->reject();
    });
    check(blue(elementColor(5)), "cancel leaves current range intact");
    edit(view, [&](QDialog* dialog) {
        auto* minSlider = dialog->findChild<QSlider*>(QStringLiteral("scalarMinimumSlider"));
        auto* maxSlider = dialog->findChild<QSlider*>(QStringLiteral("scalarMaximumSlider"));
        auto* minEdit = dialog->findChild<QLineEdit*>(QStringLiteral("scalarMinimum"));
        auto* maxEdit = dialog->findChild<QLineEdit*>(QStringLiteral("scalarMaximum"));
        maxSlider->setValue(maxSlider->maximum() / 2);
        check(maxEdit->text() == QStringLiteral("5.5"), "max slider writes rounded value");
        check(red(elementColor(5.5)) && blue(elementColor(5)), "max slider previews live");
        minSlider->setValue(minSlider->maximum());
        check(minSlider->value() < maxSlider->value() && minEdit->text().toDouble() < 5.5,
              "min slider stops before max");
        dialog->reject();
    });
    check(blue(elementColor(5)) && green(elementColor(5.5)) && red(elementColor(6)), "cancel reverts slider preview");
    edit(view, [&](QDialog* dialog) {
        auto* minSlider = dialog->findChild<QSlider*>(QStringLiteral("scalarMinimumSlider"));
        auto* minEdit = dialog->findChild<QLineEdit*>(QStringLiteral("scalarMinimum"));
        minEdit->setText(QStringLiteral("5.5"));
        emit minEdit->textEdited(minEdit->text());
        check(minSlider->value() == minSlider->maximum() / 2, "typed value moves slider");
        check(blue(elementColor(5.5)) && red(elementColor(6)), "typed value previews live");
        dialog->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->click();
    });
    check(blue(elementColor(5.5)) && red(elementColor(6)), "confirm keeps previewed range");
    edit(view, [&](QDialog* dialog) { enter(dialog, "5", "6"); });
    view.setElementScalarStyle({}); view.setElementScalarStyle(stress);
    check(blue(elementColor(5)), "range survives frame style reset");
    auto force = stress; force.label = QStringLiteral("内力"); view.setElementScalarStyle(force);
    check(elementColor(5) == original, "another quantity uses its own automatic range");
    view.setElementScalarStyle(stress);
    check(blue(elementColor(5)), "returning to stress restores custom range");
    edit(view, [&](QDialog* dialog) { enter(dialog, "-6", "-5"); });
    check(blue(elementColor(-6)) && green(elementColor(-5.5)) && red(elementColor(-5)), "negative-only range");
    edit(view, [&](QDialog* dialog) { enter(dialog, "-2e-6", "3e-6"); });
    check(blue(elementColor(-2e-6)) && red(elementColor(3e-6)), "scientific notation and asymmetric range");
    edit(view, [&](QDialog* dialog) { dialog->findChild<QPushButton*>(QStringLiteral("scalarAutomatic"))->click(); });
    check(elementColor(5) == original, "automatic restores original mapping");
    check((view.*member(LegendRange{}))() == Range{-6,6}, "reset restores symmetric legend");
    SceneViewportWidget::NodalScalarStyle nodal;
    nodal.enabled = true; nodal.maxValue = 6; nodal.displayMinValue = 5; nodal.displayMaxValue = 6;
    nodal.valuesBySubnodeId = {{1,5},{2,6}}; nodal.label = QStringLiteral("位移 (m)");
    view.setNodalScalarStyle(nodal);
    check((view.*member(LegendRange{}))() == Range{0,6}, "unsigned displacement retains zero-based automatic range");
    nodal.signedValues = true;
    view.setNodalScalarStyle(nodal);
    check((view.*member(LegendRange{}))() == Range{-6,6}, "signed nodal automatic range is symmetric");
    nodal.signedValues = false;
    view.setNodalScalarStyle(nodal);
    edit(view, [&](QDialog* dialog) { enter(dialog, "5", "6"); });
    check(blue(nodalColor(5)) && red(nodalColor(6)), "nodal displacement full palette");
    view.setNodalScalarStyle({});
    check(elementColor(5) == original, "displacement override does not leak into stress");
    edit(view, [&](QDialog* dialog) { enter(dialog, "5", "6"); });

    if (native) {
        gt::model::GuiModel model;
        for (int i=0; i<3; ++i) {
            const int a = model.addSingleNodePrecise(QStringLiteral("a"), gt::math::Vector3(2*i,0,0));
            const int b = model.addSingleNodePrecise(QStringLiteral("b"), gt::math::Vector3(2*i,4,0));
            model.addElement(QStringLiteral("cable"), model.findGeneralizedNode(a)->subnodes[0].id,
                             model.findGeneralizedNode(b)->subnodes[0].id, 1, QStringLiteral("Cable"), 1e7, 4, 1000);
        }
        view.setGuiModel(&model);
        view.setViewPreset(SceneViewportWidget::ViewPreset::Top);
        auto options = view.displayOptions(); options.showActualSections = true; view.setDisplayOptions(options);
        view.setAttribute(Qt::WA_DontShowOnScreen);
        view.show();
        QTimer::singleShot(500, [&] {
            check(view.isValid(), "native OpenGL context available");
            if (view.isValid()) {
                const QImage image = view.renderToImage(QSize(1000,700));
                check(!image.isNull(), "image export uses native rendering");
                image.save(QCoreApplication::applicationDirPath() + QStringLiteral("/custom-range.png"));
                auto* shader = view.*member(Shader{});
                check(shader && shader->isLinked(), "custom-range GPU shader linked");
                if (shader) {
                    view.makeCurrent();
                    GLfloat enabled = 0, range[2] = {};
                    auto* gl = view.context()->functions();
                    gl->glGetUniformfv(shader->programId(), shader->uniformLocation("uCustomStressRange"), &enabled);
                    gl->glGetUniformfv(shader->programId(), shader->uniformLocation("uStressRange"), range);
                    check(enabled == 1 && range[0] == 5 && range[1] == 6, "GPU receives same custom range");
                    view.doneCurrent();
                }
                const QRectF bar = (view.*member(LegendRect{}))(QRectF(image.rect()).adjusted(24,24,-24,-24),1);
                check(red(image.pixelColor(bar.center().x(),bar.top()+3)), "export legend high end red");
                check(blue(image.pixelColor(bar.center().x(),bar.bottom()-3)), "export legend low end blue");
            }
            app.quit();
        });
        app.exec();
        view.hide();
        view.setGuiModel(nullptr);
    }
    std::cout << "checks=" << checks << " failures=" << failures << '\n';
    return failures ? 1 : 0;
}
