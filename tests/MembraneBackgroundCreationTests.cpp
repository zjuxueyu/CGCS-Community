// Batch membrane creation runs in the background (MembraneCreationManager + MainWindow): the
// model stays untouched while the status bar shows progress, the finished patches are written
// back as one undoable step and match the synchronous path, Create stays disabled until then,
// closing the window keeps the run, Cancel leaves the model as it was, and a model edit made
// during the run drops its result.
// Build and run (rebuild general_tensegrity_native first):
//   python tests/run_solid_modeling_integration_tests.py --source tests/MembraneBackgroundCreationTests.cpp
//          --work-dir <dir>
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "io/ProjectFileService.h"
#include "managers/MembraneCreationManager.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QListWidget>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>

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
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(WindowManager, MembraneCreationManager* MainWindow::*, MainWindow::membraneCreationManager_)
ACCESS(WindowProgress, QProgressBar* MainWindow::*, MainWindow::membraneProgressBar_)
ACCESS(WindowCancel, QToolButton* MainWindow::*, MainWindow::membraneCancelBtn_)
ACCESS(WindowDirty, bool MainWindow::*, MainWindow::projectDirty_)
ACCESS(WindowStatus, QString MainWindow::*, MainWindow::statusOverrideText_)
ACCESS(WindowMarkDirty, void (MainWindow::*)(), MainWindow::markProjectDirty)
ACCESS(WindowUndo, bool (MainWindow::*)(), MainWindow::undoModellingStep)
ACCESS(ManagerApply, void (MembraneCreationManager::*)(), MembraneCreationManager::applyMembrane)
ACCESS(ManagerLoops, std::vector<std::vector<MembraneCreationManager::BoundaryTarget>> MembraneCreationManager::*,
       MembraneCreationManager::selectedBoundaryLoops_)
#undef ACCESS

int checks = 0;
void check(bool ok, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (ok ? "" : "  <-- FAILED") << '\n';
    if (!ok) {
        throw std::runtime_error(message);
    }
}

void pause(int ms) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

int membraneCount(const gt::model::GuiModel& model) {
    int count = 0;
    for (const auto& element : model.elements()) count += gt::model::isMembraneElement(element) ? 1 : 0;
    return count;
}

// n x n square cable loops sharing their edges.
gt::model::GuiModel gridModel(int n) {
    gt::model::GuiModel model;
    std::vector<int> subnode((n + 1) * (n + 1));
    for (int i = 0; i <= n; ++i) {
        for (int j = 0; j <= n; ++j) {
            const int owner = model.addSingleNodePrecise(QStringLiteral("node"), gt::math::Vector3(i, j, 0.0));
            subnode[i * (n + 1) + j] = model.findGeneralizedNode(owner)->subnodes.front().id;
        }
    }
    for (int i = 0; i <= n; ++i) {
        for (int j = 0; j <= n; ++j) {
            const int a = subnode[i * (n + 1) + j];
            if (i < n) model.addElement(QStringLiteral("cable"), {a, subnode[(i + 1) * (n + 1) + j]}, 1, QStringLiteral("Cable"), 1000, 1, 0, 0);
            if (j < n) model.addElement(QStringLiteral("cable"), {a, subnode[i * (n + 1) + j + 1]}, 1, QStringLiteral("Cable"), 1000, 1, 0, 0);
        }
    }
    return model;
}

QString ids(const std::vector<int>& values) {
    QStringList parts;
    for (int value : values) parts.push_back(QString::number(value));
    return parts.join(QLatin1Char(','));
}

// Nodes, elements, beams and groups with their ids: equal dumps mean the same creation result.
QString dump(const gt::model::GuiModel& model) {
    QStringList lines;
    const auto num = [](double value) { return QString::number(value, 'g', 15); };
    for (const auto& node : model.generalizedNodes()) {
        for (const auto& s : node.subnodes) {
            lines << QStringLiteral("N %1 %2 %3 %4 %5 %6").arg(node.id).arg(node.name).arg(s.id)
                         .arg(num(s.preciseLocalCoord.x()), num(s.preciseLocalCoord.y()), num(s.preciseLocalCoord.z()));
        }
    }
    for (const auto& e : model.elements()) {
        lines << QStringLiteral("E %1 %2 %3 %4 %5 %6 %7").arg(e.id).arg(e.name, e.role, ids(e.subnodeIds))
                     .arg(num(e.restLength)).arg(e.membraneBoundarySegment).arg(e.membraneBoundarySourceElementId);
    }
    for (const auto& b : model.beamElements()) {
        lines << QStringLiteral("B %1 %2 %3 %4").arg(b.id).arg(b.name).arg(b.startSubnodeId).arg(b.endSubnodeId);
    }
    for (const auto& g : model.nodeGroups()) lines << QStringLiteral("NG %1 %2 %3").arg(g.id).arg(g.name, ids(g.memberIds));
    for (const auto& g : model.elementGroups()) {
        lines << QStringLiteral("EG %1 %2 %3 %4").arg(g.id).arg(g.name, g.objectType, ids(g.memberIds));
    }
    return lines.join(QLatin1Char('\n'));
}

// Selects every closed loop (chooser: select all, OK) and presses Create.
void startCreate(MembraneCreationManager* manager, const gt::model::GuiModel& model) {
    manager->open();
    pause(30);
    QVector<int> elementIds;
    for (const auto& element : model.elements()) {
        if (!gt::model::isMembraneElement(element)) elementIds.push_back(element.id);
    }
    QTimer drive;
    QObject::connect(&drive, &QTimer::timeout, manager, [&] {
        auto* chooser = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (chooser == nullptr || chooser->windowTitle() != QStringLiteral("选择膜闭合框")) return;
        drive.stop();
        chooser->findChild<QListWidget*>()->selectAll();
        QTimer::singleShot(0, chooser, &QDialog::accept);
    });
    drive.start(5);
    QString error;
    check(manager->trySetBoundaryFromElements(elementIds, &error), "all closed loops are selected");
    drive.stop();
    (manager->*member(ManagerApply()))();
}

void startCreate(MainWindow& window) {
    startCreate(window.*member(WindowManager()), window.*member(WindowModel()));
}

QPushButton* createButton(MainWindow& window) {
    for (QPushButton* button : window.findChildren<QPushButton*>()) {
        if (button->isVisible() && button->text() == QStringLiteral("创建膜片")) return button;
    }
    return nullptr;
}

// Waits for the run to end and closes the warning it may raise (a nested event loop, so a timer
// does it); returns the largest progress value shown meanwhile.
int waitForRun(MainWindow& window, bool* warned = nullptr) {
    MembraneCreationManager* manager = window.*member(WindowManager());
    QProgressBar* progress = window.*member(WindowProgress());
    QTimer dismiss;
    QObject::connect(&dismiss, &QTimer::timeout, &window, [warned] {
        if (auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
            if (warned != nullptr) *warned = true;
            box->accept();
        }
    });
    dismiss.start(20);
    int largest = -1;
    QElapsedTimer timer;
    timer.start();
    while (manager->isBackgroundRunning() && timer.elapsed() < 120000) {
        if (progress->isVisible()) largest = std::max(largest, progress->value());
        pause(10);
    }
    check(!manager->isBackgroundRunning(), "background run ends");
    pause(300);  // the finish handler is queued
    return largest;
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
    app.setQuitOnLastWindowClosed(false);
    QTemporaryDir temp;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-MembraneBackground"));
    QCoreApplication::setApplicationName(QStringLiteral("MembraneBackground"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, temp.path());
    gt::ui::UiScale::instance().initialize();
    int code = 0;
    try {
        const gt::model::GuiModel fixture = gridModel(12);
        const QString path = temp.filePath(QStringLiteral("grid.cgcs"));
        QString error;
        gt::io::ProjectWorkspace project;
        project.modellingModel = fixture;
        check(gt::io::ProjectFileService::saveProjectWorkspace(path, project, &error), "fixture saved");
        MainWindow window;
        window.resize(1400, 900);
        window.show();
        check(window.loadProjectFromPath(path, &error), "fixture loaded");
        pause(300);
        const gt::model::GuiModel& model = window.*member(WindowModel());
        MembraneCreationManager* manager = window.*member(WindowManager());
        const std::size_t elementsBefore = model.elements().size();
        const gt::model::GuiModel loaded = model;

        std::cout << "completed run\n";
        QElapsedTimer runTime;
        runTime.start();
        startCreate(window);
        check(manager->isBackgroundRunning(), "Create returns while the patches are built in the background");
        check(membraneCount(model) == 0, "the bound model is untouched during the run");
        check((window.*member(WindowProgress()))->isVisible() && (window.*member(WindowCancel()))->isVisible(),
              "status bar shows the progress bar and Cancel");
        check((window.*member(WindowProgress()))->maximum() == 144, "progress counts the 144 loops");
        check(createButton(window) != nullptr && !createButton(window)->isEnabled(), "Create is disabled while the run lasts");
        startCreate(window);  // selects all loops again and presses Create past the disabled button
        check(manager->isBackgroundRunning() && (manager->*member(ManagerLoops())).size() == 144,
              "a second Create during the run is refused (its selection is kept, no second run)");
        const int largest = waitForRun(window);
        std::cout << "  run took " << runTime.elapsed() << " ms\n";
        check(largest > 0, "progress advanced while running (largest " + std::to_string(largest) + ")");
        check(membraneCount(model) > 144 * 10, "finished patches are written back (" + std::to_string(membraneCount(model)) + " triangles)");
        check(!(window.*member(WindowProgress()))->isVisible(), "progress bar hides after the run");
        check(createButton(window) != nullptr && createButton(window)->isEnabled(), "Create is enabled again after the run");
        const QString backgroundDump = dump(model);
        check((window.*member(WindowUndo()))(), "the batch is one undo step");
        check(membraneCount(model) == 0 && model.elements().size() == elementsBefore, "undo restores the cable grid");

        std::cout << "synchronous Create (no commitModel)\n";
        {
            gt::model::GuiModel syncModel = loaded;
            QWidget owner;
            owner.resize(900, 700);
            MembraneCreationManager syncManager(syncModel, nullptr, &owner, {});
            startCreate(&syncManager, syncModel);
            check(!syncManager.isBackgroundRunning() && membraneCount(syncModel) > 0, "Create runs in place without commitModel");
            const QString syncDump = dump(syncModel);
            const QStringList a = syncDump.split(QLatin1Char('\n')), b = backgroundDump.split(QLatin1Char('\n'));
            for (qsizetype i = 0; i < std::min(a.size(), b.size()); ++i) {
                if (a[i] != b[i]) {
                    std::cout << "  first difference at line " << i << ":\n    sync:       " << a[i].toStdString()
                              << "\n    background: " << b[i].toStdString() << '\n';
                    break;
                }
            }
            check(syncDump == backgroundDump, "the background result equals the synchronous one ("
                                                  + std::to_string(a.size()) + " dump lines)");
            syncManager.close();
            pause(30);
        }

        std::cout << "creation window closed during the run\n";
        startCreate(window);
        manager->close();
        check(manager->isBackgroundRunning(), "closing the creation window keeps the run going");
        waitForRun(window);
        check(membraneCount(model) > 144 * 10, "the run is still written back");
        check((window.*member(WindowStatus())).startsWith(QStringLiteral("膜片已创建：144 个闭合框")),
              "the summary goes to the status bar (" + (window.*member(WindowStatus())).toStdString() + ")");
        check((window.*member(WindowUndo()))() && membraneCount(model) == 0, "undo restores the cable grid");

        std::cout << "cancelled run\n";
        startCreate(window);
        (window.*member(WindowCancel()))->click();
        waitForRun(window);
        check(membraneCount(model) == 0 && model.elements().size() == elementsBefore, "Cancel leaves the model as it was");

        std::cout << "model edited during the run\n";
        startCreate(window);
        gt::model::GuiModel& editable = window.*member(WindowModel());
        editable.addSingleNodePrecise(QStringLiteral("edit during run"), gt::math::Vector3(50.0, 50.0, 0.0));
        (window.*member(WindowMarkDirty()))();
        bool warned = false;
        waitForRun(window, &warned);
        check(warned, "the stale result is reported");
        check(membraneCount(model) == 0, "a result built from the old model is not written back");
        check(model.generalizedNodes().back().name == QStringLiteral("edit during run"), "the edit made during the run is kept");

        window.*member(WindowDirty()) = false;
        std::cout << "PASS membrane background creation (" << checks << " checks)\n";
    } catch (const std::exception& exception) {
        std::cerr << "FAILED: " << exception.what() << '\n';
        code = 1;
    }
    std::_Exit(code);
}
