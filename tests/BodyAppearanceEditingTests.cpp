// python tests/run_solid_modeling_integration_tests.py --source tests/BodyAppearanceEditingTests.cpp
#include "MainWindow.h"
#include "dialogs/GeneralizedNodeEditDialog.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"

#include <QAction>
#include <QApplication>
#include <QColorDialog>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QMenu>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QStandardPaths>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>

#include <iostream>
#include <stdexcept>

namespace {
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &MainWindow::Field>;
ACCESS(Model, gt::model::GuiModel MainWindow::*, guiModel_)
ACCESS(Tasks, gt::analysis::AnalysisTaskState MainWindow::*, analysisTaskState_)
ACCESS(Select, void (MainWindow::*)(const QVector<ModelTreeModel::ItemRef>&,bool,bool), selectModelTreeItems)
ACCESS(SwitchTab, void (MainWindow::*)(int), handleWorkspaceTabChanged)
ACCESS(Undo, bool (MainWindow::*)(), undoModellingStep)
ACCESS(Redo, bool (MainWindow::*)(), redoModellingStep)
ACCESS(Save, bool (MainWindow::*)(const QString&), saveProjectToPath)
ACCESS(Dirty, bool MainWindow::*, projectDirty_)
#undef ACCESS

void check(bool ok, const char* what) {
    if (!ok) throw std::runtime_error(what);
}

template<class T> T* child(QWidget& root, const char* name) {
    auto* control = root.findChild<T*>(QString::fromLatin1(name));
    check(control != nullptr, name);
    return control;
}

void choose(QComboBox* combo, const QString& value) {
    const int index = combo->findData(value);
    check(index >= 0, "missing material preset");
    combo->setCurrentIndex(index);
}

// Exercise the modal event loop. Never throw through a Qt signal callback.
template<class Dialog, class Visit> void openDialog(QAbstractButton* button, Visit visit) {
    bool seen = false;
    QString failure;
    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, [&] {
        auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!dialog) return;
        timer.stop();
        try {
            auto* expected = qobject_cast<Dialog*>(dialog);
            check(expected != nullptr, "unexpected editor");
            seen = true;
            visit(*expected);
        } catch (const std::exception& e) {
            failure = QString::fromUtf8(e.what());
            dialog->reject();
        }
    });
    timer.start(25);
    button->click();
    if (!failure.isEmpty()) throw std::runtime_error(failure.toStdString());
    check(seen, "button did not open editor");
}

void run(MainWindow& window, const QTemporaryDir& dir) {
    using Files = gt::io::ProjectFileService;
    gt::io::ProjectWorkspace source;
    auto& input = source.modellingModel;
    const int a = input.addCuboidNode("A", {0,0,0}, 1., 1., 1., 2.f, 3.);
    const int b = input.addCuboidNode("B", {2,0,0}, 1., 1., 1., 4.f, 5.);
    const int point = input.addSingleNode("P", {4,0,0});
    check(a > 0 && b > 0 && point > 0, "create fixture");
    auto& custom = input.findGeneralizedNodeMutable(b)->appearance;
    custom.material = "paint";
    custom.color = QColor("#1256ab");
    custom.metalness = .38;
    custom.roughness = .35;
    const auto path = dir.filePath("input.cgcs");
    QString error;
    check(Files::saveProjectWorkspace(path, source, &error), "write fixture");
    check(window.loadProjectFromPath(path, &error), "open fixture");
    (window.*member(SwitchTab{}))(0); // ModellingTab
    QApplication::processEvents();

    auto& model = window.*member(Model{});
    auto& tasks = (window.*member(Tasks{})).tasks;
    // A completed task and a stored frame make unintended structural invalidation observable.
    auto task = gt::analysis::makeDrivenSimulationTask(1);
    task.hasResult = true;
    task.runtimeStatus = "completed";
    task.resultModel = model;
    task.drivenResult.baseModel = model;
    task.drivenResult.steps.emplace_back().previewModel = model;
    tasks.push_back(std::move(task));
    auto resultMatches = [&] {
        check(tasks.size() == 1 && tasks.front().hasResult && tasks.front().runtimeStatus == "completed"
              && tasks.front().drivenResult.steps.size() == 1, "appearance edit invalidated analysis");
        const auto& saved = tasks.front();
        for (const auto* snapshot : {&saved.resultModel, &saved.drivenResult.baseModel,
                                     &saved.drivenResult.steps.front().previewModel})
            for (int id : {a,b}) {
                const auto* body = snapshot->findGeneralizedNode(id);
                check(body && body->appearance == model.findGeneralizedNode(id)->appearance,
                      "result snapshot did not follow appearance edit");
            }
    };
    auto select = [&](std::initializer_list<int> ids) {
        QVector<ModelTreeModel::ItemRef> refs;
        for (int id : ids) refs.push_back({ModelTreeModel::ItemKind::GeneralizedNode,id});
        (window.*member(Select{}))(refs,true,false);
        QApplication::processEvents();
    };
    auto style = [&](int id) { return model.findGeneralizedNode(id)->appearance; };
    auto* menu = child<QMenu>(window, "viewportRenderModeMenu");
    check(menu->findChild<QAction*>("renderSettingsAction")
          && !menu->findChild<QAction*>("assetAppearanceAction"), "unexpected 3D menu commands");
    auto* panel = child<QWidget>(window, "contextInspectorPanel");
    auto* edit = child<QPushButton>(*panel, "propertyEditButton");
    select({a});
    auto* combo = child<QComboBox>(*panel, "bodyMaterialCombo");
    auto* color = child<QPushButton>(*panel, "bodyColorButton");
    auto* reset = child<QToolButton>(*panel, "bodyColorReset");
    check(combo->isVisible() && combo->currentIndex() >= 0 && combo->currentData().toString().isEmpty()
          && color->isVisible() && !reset->isEnabled(), "automatic appearance on new body");
    check(!style(a).color.isValid() && !(window.*member(Dirty{})), "selection modified project");
    const QColor orange("#ef7624");
    openDialog<QColorDialog>(color, [&](QColorDialog& picker) {
        picker.setCurrentColor(orange);
        picker.accept();
    });
    check(style(a).color == orange && style(b) == custom, "single color edit leaked to other body");
    check(window.*member(Dirty{}), "appearance change not marked for saving");
    resultMatches();
    check((window.*member(Undo{}))() && !style(a).color.isValid(), "undo color");
    resultMatches();
    check((window.*member(Redo{}))() && style(a).color == orange, "redo color");
    resultMatches();

    select({a,b});
    check(combo->currentIndex() == -1, "mixed presets display the first body's material");
    choose(combo, "steel");
    check(style(a).material == "steel" && style(b).material == "steel"
          && style(a).color == orange && style(b).color == custom.color, "batch material overwrote colors");
    check(style(b).metalness == -1. && style(b).roughness == -1., "custom surface masks preset");
    resultMatches();

    auto nodeEditor = [&](bool accept) {
        openDialog<GeneralizedNodeEditDialog>(edit, [&](GeneralizedNodeEditDialog& dialog) {
            using Mode = GeneralizedNodeEditDialog::EditMode;
            auto* mode = child<QComboBox>(dialog, "nodeEditMode");
            auto* material = child<QComboBox>(dialog, "bodyMaterialCombo");
            check(dialog.result().mode == Mode::Appearance && material->isVisible()
                  && mode->findData(int(Mode::Density)) >= 0, "appearance not the default edit mode");
            choose(material, "rubber");
            check(style(a).material == "steel", "dialog committed before OK");
            auto* buttons = dialog.findChild<QDialogButtonBox*>();
            check(buttons != nullptr, "missing edit buttons");
            buttons->button(accept ? QDialogButtonBox::Ok : QDialogButtonBox::Cancel)->click();
        });
    };
    check(edit->isEnabled() && color->isVisible(), "material edit lost body selection");
    nodeEditor(true);
    check(style(a).material == "rubber" && style(b).material == "rubber"
          && style(a).color == orange && style(b).color == custom.color, "batch editor overwrote colors");
    check((window.*member(Undo{}))() && style(a).material == "steel" && style(b).material == "steel",
          "batch edit must undo in one step");
    resultMatches();
    select({a});
    nodeEditor(false);
    check(style(a).material == "steel", "cancel committed material");
    nodeEditor(true);
    check(style(a).material == "rubber" && style(b).material == "steel"
          && combo->currentData().toString() == "rubber", "editor and inspector out of sync");
    reset->click();
    check(!style(a).color.isValid() && style(b).color == custom.color
          && style(a).material == "rubber", "restore automatic color changed another field");
    check((window.*member(Undo{}))() && style(a).color == orange, "undo automatic color");
    resultMatches();
    select({point});
    check(!combo->isVisible() && !color->isVisible(), "ordinary point exposes body appearance");

    // The synthetic frame is an in-memory sentinel, not a solver result to export.
    tasks.clear();
    const auto output = dir.filePath("appearance.cgcs");
    check((window.*member(Save{}))(output), "save edited project");
    gt::io::ProjectWorkspace loaded;
    check(Files::loadProjectWorkspace(output, loaded, &error), "read edited project");
    for (int id : {a,b}) {
        const auto* after = loaded.modellingModel.findGeneralizedNode(id);
        const auto* original = input.findGeneralizedNode(id);
        check(after && after->appearance == style(id), "appearance lost on reload");
        check(after->mass == original->mass && after->density == original->density
              && after->collision == original->collision, "appearance edit changed physical properties");
    }
}
} // namespace

int main(int argc, char** argv) try {
    QStandardPaths::setTestModeEnabled(true);
    QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc,argv);
    QTemporaryDir dir;
    check(dir.isValid(), "temporary directory");
    app.setOrganizationName("CGCS-tests");
    app.setApplicationName("BodyAppearanceEditing");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, dir.path());
    gt::ui::UiScale::instance().initialize(app.primaryScreen());
    MainWindow window;
    window.setAttribute(Qt::WA_ShowWithoutActivating);
    window.resize(1480,900);
    window.move(-12000,-12000);
    window.show();
    QApplication::processEvents();
    QString unexpected;
    QTimer guard;
    QObject::connect(&guard, &QTimer::timeout, [&] {
        if (auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
            unexpected = box->text();
            box->reject();
        }
    });
    guard.start(50);
    run(window,dir);
    if (!unexpected.isEmpty()) throw std::runtime_error(unexpected.toStdString());
    std::cout << "PASS body appearance editing and undo\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << "FAIL " << e.what() << '\n';
    return 1;
}
