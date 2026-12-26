// Run via tests/run_solid_modeling_integration_tests.py --source tests/AiCableJumpTests.cpp
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QMessageBox>
#include <QSettings>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QTimer>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace {
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(Tasks, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
ACCESS(Stop, bool MainWindow::*, MainWindow::aiStopRequested_)
#undef ACCESS

void check(bool ok, const char* reason) {
    if (!ok)
        throw std::runtime_error(reason);
}

void verify(MainWindow& window, const QString& source) {
    using Obj = QJsonObject;
    const QString name = "analysis.optimize_cable_jump";
    auto& registry = window.*member(Registry{});
    check(registry.contains(name), "Cable jump tool missing");
    const auto schema = gt::ai::nativeToolDefinitions({*registry.find(name)}, true).first().toObject();
    const auto fields = schema["parameters"].toObject()["properties"].toObject();
    check(!schema["strict"].toBool(true) && fields.size() == 4 && fields.contains("taskId") &&
          fields.contains("example") && fields.contains("targetTime") && fields.contains("iterations"),
          "Native tool must expose the optional source selectors");
    const auto run = [&](const Obj& parameters) { return registry.execute({name, parameters}); };
    check(!run({}).ok && !run({{"example", false}}).ok &&
          !run({{"example", true}, {"taskId", 1}}).ok && !run({{"taskId", 1}}).ok &&
          !run({{"example", true}, {"targetTime", 0}}).ok &&
          !run({{"example", true}, {"iterations", 13}}).ok &&
          !run({{"example", true}, {"iterations", 1.5}}).ok &&
          !run({{"example", true}, {"input", source}}).ok, "Invalid request accepted");
    auto& stop = window.*member(Stop{});
    QTimer::singleShot(0, &window, [&stop] { stop = true; });
    const auto cancelled = run({{"example", true}});
    check(!cancelled.ok && stop && !cancelled.data.contains("resultProject"), "Cancellation did not stop example");
    stop = false;

    QString error;
    check(window.loadProjectFromPath(source, &error), "Cannot open Jump.cgcs");
    auto& tasks = (window.*member(Tasks{})).tasks;
    check(tasks.size() == 1 && !tasks.front().dynamicOptions.cableDrives.empty(), "Expected a cable-driven example");
    // The selected task is an unsaved edit and deliberately not first.
    auto task = tasks.front();
    task.id = 77;
    task.name = "Short cable jump";
    task.dynamicOptions.totalTime = .002;
    task.dynamicOptions.outputEveryNSteps = 1;
    tasks.push_back(task);
    const auto intact = [&] {
        return tasks.size() == 2 && tasks.front().id != 77 && tasks.front().dynamicOptions.totalTime > .002 &&
               tasks.back().id == 77 && tasks.back().dynamicOptions.totalTime == .002 && !tasks.back().hasResult;
    };
    check(!run({{"taskId", 77}, {"targetTime", .003}}).ok && intact(), "Target must be inside selected task");
    const auto solved = run({{"taskId", 77}, {"targetTime", .002}, {"iterations", 1}});
    if (!solved.ok)
        std::cerr << solved.message.toStdString() << std::endl;
    check(solved.ok && solved.data["completed"].toBool() && solved.data["taskId"].toInt() == 77 &&
          solved.data["log"].toString().contains("Iteration 1") && intact(), "Snapshot optimization failed");
    const auto result = solved.data["resultProject"].toString();
    check(result != source && QFileInfo(result).isFile() && QFileInfo(result).fileName() == "CableJump.cgcs",
          "Expected an independent cable result file");
    gt::io::ProjectWorkspace saved;
    const bool loaded = gt::io::ProjectFileService::loadProjectWorkspace(result, saved, &error);
    check(QFile::remove(result), "Remove test output");
    QDir().rmdir(QFileInfo(result).absolutePath());
    const auto& out = saved.analysisTaskState.tasks;
    check(loaded && out.size() == 1 && out.front().id == 77 && out.front().name == task.name &&
          out.front().hasResult && out.front().dynamicResult.completed &&
          out.front().dynamicOptions.totalTime == .002 &&
          out.front().dynamicOptions.cableDrives.size() == task.dynamicOptions.cableDrives.size(),
          "Wrong task or stale results in independent project");
}
} // namespace

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    QTemporaryDir temp;
    QStandardPaths::setTestModeEnabled(true);
    QCoreApplication::setOrganizationName("CGCS-AiCableJump");
    QCoreApplication::setApplicationName("AiCableJump");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, temp.path());
    gt::ui::UiScale::instance().initialize();
    try {
        const auto example = QDir(QCoreApplication::applicationDirPath()).filePath("tools/robotics/Jump.cgcs");
        const auto input = temp.filePath("jump.cgcs");
        check(temp.isValid() && QFile::copy(example, input), "Copy test input");
        QTimer guard;
        QObject::connect(&guard, &QTimer::timeout, [] {
            for (auto* widget : QApplication::topLevelWidgets())
                if (auto* msg = qobject_cast<QMessageBox*>(widget); msg && msg->isVisible()) {
                    std::cerr << "Unexpected dialog: " << msg->text().toStdString() << std::endl;
                    std::_Exit(2);
                }
        });
        guard.start(100);
        MainWindow window;
        verify(window, input);
        std::cout << "AI native cable jump tests passed" << std::endl;
        std::_Exit(0);
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        std::_Exit(1);
    }
}
