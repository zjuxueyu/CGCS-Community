// python tests/run_solid_modeling_integration_tests.py --source tests/AxialSpringDialogTests.cpp
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "io/ProjectFileService.h"
#include "model/AxialSpring.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QJsonArray>
#include <QLineEdit>
#include <QPalette>
#include <QPlainTextEdit>
#include <QTabWidget>
#include <QFileInfo>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
struct Model { using type = gt::model::GuiModel MainWindow::*; friend type member(Model); };
struct View { using type = SceneViewportWidget* MainWindow::*; friend type member(View); };
struct Select { using type = void (MainWindow::*)(const QVector<ModelTreeModel::ItemRef>&, bool, bool); friend type member(Select); };
struct Edit { using type = void (MainWindow::*)(); friend type member(Edit); };
struct Undo { using type = bool (MainWindow::*)(); friend type member(Undo); };
template struct Access<Model, &MainWindow::guiModel_>;
template struct Access<View, &MainWindow::viewport_>;
template struct Access<Select, &MainWindow::selectModelTreeItems>;
template struct Access<Edit, &MainWindow::handleEditSelection>;
template struct Access<Undo, &MainWindow::undoModellingStep>;

void expect(bool ok, const QString& name) {
    if (!ok) {
        std::cerr << "FAIL " << name.toStdString() << std::endl;
        std::_Exit(1);
    }
}
template<class T> T* field(QWidget* parent, const char* key) {
    auto* result = parent->findChild<T*>(key);
    expect(result != nullptr, key);
    return result;
}
QDoubleSpinBox* quantity(QWidget* parent, const char* key) {
    return field<gt::ui::UnitValueWidget>(parent, key)->spinBox();
}
void flush() {
    QApplication::processEvents();
    QApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
}
void capture(QDialog* dialog, int tabIndex, const QString& suffix = {}) {
    if (!qEnvironmentVariableIsSet("CGCS_SPRING_CAPTURE")) return;
    const QFileInfo file(qEnvironmentVariable("CGCS_SPRING_CAPTURE"));
    const QString path = file.absolutePath() + "/" + file.completeBaseName() + suffix + ".png";
    auto* tabs = dialog->findChild<QTabWidget*>();
    expect(tabs != nullptr && tabs->count() == 3, "Spring editor tabs");
    tabs->setCurrentIndex(tabIndex);
    flush();
    expect(dialog->grab().save(path), "Dialog screenshot");
}

void run(const QTemporaryDir& tmp) {
    gt::io::ProjectWorkspace ws;
    ws.modellingModel.addSingleNode("A", {0, 0, 0});
    ws.modellingModel.addSingleNode("B", {0, 0, .125f});
    QString error;
    auto path = tmp.filePath("base.cgcs");
    expect(gt::io::ProjectFileService::saveProjectWorkspace(path, ws, &error), error);
    MainWindow window;
    expect(window.loadProjectFromPath(path, &error), error);
    window.resize(1440, 900);
    window.show();
    flush();
    auto& model = window.*member(Model{});
    auto* view = window.*member(View{});
    auto [a, b] = model.firstTwoSubnodeIds();
    QToolButton* tool = nullptr;
    for (auto* button : window.findChildren<QToolButton*>())
        if (button->property("axialSpringTool").toBool()) tool = button;
    expect(tool && !tool->icon().isNull(), "Spring tool and icon");
    tool->click();
    flush();
    auto* d = field<QDialog>(&window, "axialSpringDialog");
    auto* ok = field<QPushButton>(d, "springApply");
    expect(d->isVisible() && !ok->isEnabled() && view->pickMode() == SceneViewportWidget::PickMode::Subnode,
           "Wait for two points");
    view->subnodePicked(a);
    view->subnodePicked(a);
    expect(!ok->isEnabled(), "Reject duplicate node");
    view->subnodePicked(b);
    expect(ok->isEnabled() && quantity(d, "freeLength")->value() == 125., "Default to installed length in mm");
    field<QPushButton>(d, "springRepick")->click();
    expect(!ok->isEnabled(), "Repick clears endpoints");
    view->subnodePicked(a);
    view->subnodePicked(b);
    field<QLineEdit>(d, "springName")->setText("S1");
    auto* mode = field<QComboBox>(d, "springMode");
    mode->setCurrentIndex(mode->findData("compression"));
    quantity(d, "springExtension")->setValue(-8.);
    expect(quantity(d, "freeLength")->value() == 133., "Precompression sets free length");
    field<QPushButton>(d, "springZero")->click();
    expect(quantity(d, "springExtension")->value() == 0., "Reset preload");
    quantity(d, "freeLength")->setValue(135.);
    expect(quantity(d, "springExtension")->value() == -10., "Free length sets signed extension");
    quantity(d, "stiffness")->setValue(2000.);
    quantity(d, "mass")->setValue(.03);
    field<QDoubleSpinBox>(d, "damping")->setValue(2.);
    field<QCheckBox>(d, "springStop")->click();
    expect(!ok->isEnabled(), "Reject incomplete stop");
    quantity(d, "solidLength")->setValue(60.);
    quantity(d, "stopStiffness")->setValue(2.e5);
    quantity(d, "wireWidth")->setValue(3.);
    expect(ok->isEnabled(), "Allow compression spring with valid stop");
    capture(d, 0);
    capture(d, 2, "-shape");
    ok->click();
    flush();
    expect(model.elements().size() == 1 && view->pickMode() == SceneViewportWidget::PickMode::None, "Create and end picking");
    const int id = model.elements().front().id;
    auto data = [&] { return gt::model::springSettings(*model.findElement(id)); };
    auto linear = data();
    expect(linear["mode"] == "compression" && linear["wireWidth"] == .003 && linear["mass"] == .03 &&
           linear["solidLength"] == .06 && std::abs(gt::model::springForce(linear, .125) + 20.) < 1.e-8,
           "Spring and stop settings in SI");
    auto edit = [&] {
        (window.*member(Select{}))({{ModelTreeModel::ItemKind::Element, id}}, true, true);
        (window.*member(Edit{}))();
        flush();
        d = field<QDialog>(&window, "axialSpringDialog");
        ok = field<QPushButton>(d, "springApply");
        mode = field<QComboBox>(d, "springMode");
    };
    edit();
    expect(mode->currentData() == "compression" && quantity(d, "wireWidth")->value() == 3., "Reopen selected spring");
    field<QCheckBox>(d, "springNonlinear")->click();
    auto* curve = field<QPlainTextEdit>(d, "springCurve");
    curve->setPlainText("-20 -70\n-10 -25");
    expect(!ok->isEnabled(), "Require zero point");
    curve->setPlainText("-20\t-70\n-10\t-25\n0\t0");
    expect(ok->isEnabled() && !quantity(d, "stiffness")->isEnabled(), "Use curve in place of linear stiffness");
    capture(d, 1, "-curve");
    ok->click();
    flush();
    expect(model.elements().size() == 1 && data()["curve"].toArray().size() == 3 &&
           std::abs(gt::model::springForce(data(), .125) + 25.) < 1.e-8, "Edited curve");
    ws.modellingModel = model;
    expect(gt::io::ProjectFileService::saveProjectWorkspace(path, ws, &error), error);
    ws = {};
    expect(gt::io::ProjectFileService::loadProjectWorkspace(path, ws, &error), error);
    expect(gt::model::springSettings(*ws.modellingModel.findElement(id)) == data(), "Roundtrip spring and curve");
    auto nonlinear = data();
    edit();
    mode->setCurrentIndex(mode->findData("damper"));
    field<QDoubleSpinBox>(d, "damping")->setValue(0.);
    expect(!ok->isEnabled(), "Reject zero damping");
    field<QDoubleSpinBox>(d, "damping")->setValue(4.);
    expect(ok->isEnabled(), "Valid damper");
    capture(d, 0, "-damper");
    ok->click();
    flush();
    expect(data()["mode"] == "damper" && data()["curve"].toArray().isEmpty() &&
           data()["solidLength"] == 0. && data()["damping"] == 4., "Clear elastic features");
    expect((window.*member(Undo{}))() && data() == nonlinear, "Undo edit");
    edit();
    d->reject();
    flush();
    expect(data() == nonlinear && view->pickMode() == SceneViewportWidget::PickMode::None, "Cancel without mutation");
}
}

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTemporaryDir temp;
    expect(temp.isValid(), "Temp directory");
    app.setOrganizationName("CgcsTest");
    app.setApplicationName("AxialSpringDialog");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, temp.path());
    QApplication::setStyle("Fusion");
    QPalette colors;
    colors.setColor(QPalette::Window, QColor("#1e242b"));
    colors.setColor(QPalette::WindowText, QColor("#d5dde5"));
    colors.setColor(QPalette::Base, QColor("#1c2127"));
    colors.setColor(QPalette::Text, QColor("#c9d3dc"));
    colors.setColor(QPalette::Button, QColor("#262d35"));
    colors.setColor(QPalette::ButtonText, QColor("#d5dde5"));
    colors.setColor(QPalette::Highlight, QColor("#2f6fed"));
    colors.setColor(QPalette::Disabled, QPalette::Text, QColor("#5c6873"));
    colors.setColor(QPalette::Disabled, QPalette::ButtonText, QColor("#5c6873"));
    app.setPalette(colors);
    auto& ui = gt::ui::UiScale::instance();
    ui.initialize();
    ui.applyApplicationFont();
    app.setStyleSheet(ui.globalStyleSheet());
    QTimer::singleShot(45000, [] { expect(false, "Spring dialog test timed out"); });
    run(temp);
    std::cout << "PASS spring editor" << std::endl;
}
