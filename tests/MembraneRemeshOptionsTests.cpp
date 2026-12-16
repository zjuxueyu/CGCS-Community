#include "dialogs/ParameterDesignTaskDialog.h"
#include "io/ProjectFileService.h"
#include "MainWindow.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QCheckBox>
#include <QDialogButtonBox>
#include <QJsonArray>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>

#include <array>
#include <iostream>
#include <stdexcept>

template<class Tag, typename Tag::type Member>
struct Access { friend typename Tag::type member(Tag) { return Member; } };
#define ACCESS(Name, Type, Field) \
    struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &MainWindow::Field>;
ACCESS(AdvancedDialog, void (MainWindow::*)(), handleTopSolverAdvancedSettings)
ACCESS(ResetTemporary, void (MainWindow::*)(), resetTopSolverAdvancedOverrides)
ACCESS(ApplyTemporary, void (MainWindow::*)(gt::analysis::FormFindingOptions*) const, applyTopSolverAdvancedOverrides)
ACCESS(RefreshTree, void (MainWindow::*)(), refreshTaskTreeView)
ACCESS(SaveProject, bool (MainWindow::*)(const QString&), saveProjectToPath)
ACCESS(WorkspaceTab, int MainWindow::*, currentWorkspaceTab_)
ACCESS(DesignMode, int MainWindow::*, currentDesignMode_)
ACCESS(ParameterState, gt::design::ParameterDesignState MainWindow::*, parameterDesignState_)
ACCESS(ShapeState, gt::design::ParameterDesignState MainWindow::*, shapeDesignState_)
ACCESS(TopologyState, gt::design::ParameterDesignState MainWindow::*, topologyDesignState_)
ACCESS(AnalysisState, gt::analysis::AnalysisTaskState MainWindow::*, analysisTaskState_)
ACCESS(Dirty, bool MainWindow::*, projectDirty_)
ACCESS(Tree, QTreeWidget* MainWindow::*, taskTree_)
#undef ACCESS

namespace {
int checks = 0;

void check(bool condition, const char* message) {
    ++checks;
    if (!condition) throw std::runtime_error(message);
}

using Workspace = gt::io::ProjectWorkspace;
using DesignState = gt::design::ParameterDesignState;
const std::array<DesignState Workspace::*, 3> states = {
    &Workspace::parameterDesignState, &Workspace::shapeDesignState, &Workspace::topologyDesignState};

gt::design::ParameterDesignTask task(int id, bool remesh) {
    auto result = gt::design::ParameterDesignTask{};
    result.id = id;
    result.name = QStringLiteral("Equilibrium %1").arg(id);
    result.formFindingOptions = gt::design::defaultFormFindingOptions();
    result.formFindingOptions.solverAlgorithm = QStringLiteral("lm_membrane");
    result.formFindingOptions.remeshMembranesBetweenHomotopyStages = remesh;
    return result;
}

void projectRoundTrip() {
    QTemporaryDir directory;
    check(directory.isValid(), "temporary project directory");
    Workspace workspace;
    for (const auto member : states) {
        (workspace.*member).tasks.push_back(task(1, true));
        (workspace.*member).tasks.push_back(task(2, false));
    }
    // An unrelated analysis task must not inherit a design task's opt-in.
    gt::analysis::AnalysisTask staticTask;
    staticTask.id = 1;
    staticTask.typeKey = QStringLiteral("static");
    workspace.analysisTaskState.tasks.push_back(staticTask);
    const QString path = directory.filePath(QStringLiteral("remesh-options.cgcs"));
    QString error;
    check(gt::io::ProjectFileService::saveProjectWorkspace(path, workspace, &error), "save CGCS options");
    Workspace restored;
    check(gt::io::ProjectFileService::loadProjectWorkspace(path, restored, &error), "load CGCS options");
    for (const auto member : states) {
        const auto& tasks = (restored.*member).tasks;
        check(tasks.size() == 2, "all design workflow tasks restored");
        check(tasks[0].formFindingOptions.remeshMembranesBetweenHomotopyStages,
              "explicit design remesh opt-in survives compressed project round trip");
        check(!tasks[1].formFindingOptions.remeshMembranesBetweenHomotopyStages,
              "explicit design remesh opt-out survives project round trip");
    }
    check(restored.analysisTaskState.tasks.size() == 1, "analysis task restored");
    check(!restored.analysisTaskState.tasks[0].options.remeshMembranesBetweenHomotopyStages,
          "design opt-in does not leak into analysis options");
}

void legacyDefaults() {
    QJsonObject legacy{{"format", "general-tensegrity-native"}, {"version", 6},
                       {"modellingModel", gt::io::ProjectFileService::modelObject({})}};
    QJsonObject options{{"solverAlgorithm", "lm_membrane"}};
    const std::array<QString, 3> keys = {QStringLiteral("parameterDesign"),
                                       QStringLiteral("shapeDesign"), QStringLiteral("topologyDesign")};
    const std::array<QJsonValue, 4> storedValues = {
        QJsonValue(QJsonValue::Undefined), QJsonValue("true"), QJsonValue(1), QJsonValue()};
    for (const auto& value : storedValues) {
        options.insert(QStringLiteral("remeshMembranesBetweenHomotopyStages"), value);
        for (const auto& key : keys) {
            legacy.insert(key, QJsonObject{{"tasks", QJsonArray{QJsonObject{
                {"id", 1}, {"typeKey", "formfinding"}, {"stepKey", "equilibrium"},
                {"formFindingOptions", options}}}}});
        }
        Workspace restored;
        // Reusing an output workspace must not preserve an earlier opt-in.
        for (const auto member : states) (restored.*member).tasks.push_back(task(9, true));
        QString error;
        check(gt::io::ProjectFileService::loadProjectWorkspaceObject(legacy, restored, &error),
              "load legacy project without explicit boolean opt-in");
        for (const auto member : states) {
            const auto& tasks = (restored.*member).tasks;
            check(tasks.size() == 1, "legacy load replaces previous workflow state");
            check(!tasks[0].formFindingOptions.remeshMembranesBetweenHomotopyStages,
                  "missing or non-boolean remesh setting remains disabled");
        }
    }
}

void taskDialogPreservesChoice() {
    ParameterDesignTaskDialog dialog;
    dialog.setLoadGroupOptions({{7, QStringLiteral("User load"), false}});
    for (const bool enabled : {false, true, false}) {
        auto original = task(17, enabled);
        original.formFindingOptions.activeLoadGroupIds = {7};
        original.formFindingOptions.initialGuess = gt::math::Vector::Ones(3);
        original.formFindingOptions.iterationCallback = [](const auto&) { return false; };
        dialog.setTask(original);
        const auto edited = dialog.resultTask();
        check(edited.formFindingOptions.remeshMembranesBetweenHomotopyStages == enabled,
              "editing ordinary task settings preserves advanced remesh choice");
        check(edited.id == original.id && edited.formFindingOptions.solverAlgorithm == QStringLiteral("lm_membrane"),
              "task identity and selected solver remain intact");
        check(edited.formFindingOptions.activeLoadGroupIds == std::vector<int>{7},
              "selected task load group remains intact");
        check(edited.formFindingOptions.initialGuess.size() == 0 && !edited.formFindingOptions.iterationCallback,
              "preserving saved remesh choice does not retain transient solve state");
    }
}

void editAdvanced(MainWindow& window,
                  const std::function<void(QDialog&, QCheckBox&, QDialogButtonBox&)>& edit) {
    bool visited = false;
    bool timedOut = false;
    std::exception_ptr failure;
    QTimer action;
    action.setSingleShot(true);
    QObject::connect(&action, &QTimer::timeout, &window, [&] {
        auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        try {
            check(dialog != nullptr, "real advanced dialog is modal");
            auto* checkbox = dialog->findChild<QCheckBox*>(QStringLiteral("remeshMembranesBetweenHomotopyStages"));
            auto* buttons = dialog->findChild<QDialogButtonBox*>();
            check(checkbox && buttons, "advanced dialog exposes remesh and standard actions");
            visited = true;
            edit(*dialog, *checkbox, *buttons);
        } catch (...) {
            failure = std::current_exception();
            if (dialog) dialog->reject();
        }
    });
    QTimer watchdog;
    watchdog.setSingleShot(true);
    QObject::connect(&watchdog, &QTimer::timeout, &window, [&] {
        timedOut = true;
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) dialog->reject();
    });
    action.start(0);
    watchdog.start(5000);
    (window.*member(AdvancedDialog{}))();
    action.stop();
    watchdog.stop();
    if (failure) std::rethrow_exception(failure);
    check(visited && !timedOut, "advanced controls processed without watchdog fallback");
}

void selectTask(MainWindow& window, int workspace, int mode, int taskId) {
    window.*member(WorkspaceTab{}) = workspace;
    window.*member(DesignMode{}) = mode;
    (window.*member(RefreshTree{}))();
    auto* tree = window.*member(Tree{});
    const QString kind = workspace == 1 ? QStringLiteral("task") : QStringLiteral("analysis_task");
    for (QTreeWidgetItemIterator iterator(tree); *iterator; ++iterator) {
        auto* item = *iterator;
        if (item->data(0, Qt::UserRole + 1).toString() == kind
            && item->data(0, Qt::UserRole + 2).toInt() == taskId) {
            tree->setCurrentItem(item);
            return;
        }
    }
    check(false, "task exists in real MainWindow tree");
}

const gt::analysis::FormFindingOptions& equilibriumOptions(const DesignState& state) {
    const int index = gt::design::findTaskIndex(state, 17);
    check(index >= 0, "equilibrium task survives MainWindow workflow normalization");
    return state.tasks[index].formFindingOptions;
}

void mainWindowAdvancedSettings(const QString& directory) {
    Workspace fixture;
    for (const auto state : states) (fixture.*state).tasks.push_back(task(17, false));
    for (const auto& type : {QStringLiteral("static"), QStringLiteral("modal"), QStringLiteral("drivensimulation")}) {
        gt::analysis::AnalysisTask analysis;
        analysis.id = fixture.analysisTaskState.tasks.size() + 1;
        analysis.name = type;
        analysis.typeKey = type;
        analysis.options.solverAlgorithm = QStringLiteral("lm_membrane");
        analysis.drivenOptions.solverAlgorithm = QStringLiteral("lm_membrane");
        fixture.analysisTaskState.tasks.push_back(analysis);
    }
    QString error;
    const auto path = directory + QStringLiteral("/advanced-remesh.cgcs");
    check(gt::io::ProjectFileService::saveProjectWorkspace(path, fixture, &error), "save UI fixture");
    MainWindow window;
    check(window.loadProjectFromPath(path, &error), "MainWindow loads isolated fixture");
    const std::array<DesignState MainWindow::*, 3> windowStates = {
        member(ParameterState{}), member(ShapeState{}), member(TopologyState{})};
    const std::array<int, 3> modes = {1, 2, 0};
    for (std::size_t i = 0; i < windowStates.size(); ++i) {
        selectTask(window, 1, modes[i], 17);
        auto& state = window.*windowStates[i];
        window.*member(Dirty{}) = false;
        editAdvanced(window, [&](auto&, auto& checkbox, auto& buttons) {
            check(checkbox.isVisible() && !checkbox.isChecked(), "design homotopy exposes unchecked remesh opt-in");
            checkbox.setChecked(true);
            buttons.button(QDialogButtonBox::Ok)->click();
        });
        check(equilibriumOptions(state).remeshMembranesBetweenHomotopyStages,
              "accepted checkbox updates selected workflow task");
        check(window.*member(Dirty{}), "changing persistent remesh choice marks project dirty");
        (window.*member(ResetTemporary{}))();
        check(equilibriumOptions(state).remeshMembranesBetweenHomotopyStages,
              "post-run temporary override reset retains persistent remesh choice");
        window.*member(Dirty{}) = false;
        editAdvanced(window, [&](auto&, auto& checkbox, auto& buttons) {
            check(checkbox.isChecked(), "opening advanced settings restores saved choice");
            checkbox.setChecked(false);
            buttons.button(QDialogButtonBox::Cancel)->click();
        });
        check(equilibriumOptions(state).remeshMembranesBetweenHomotopyStages
                  && !(window.*member(Dirty{})), "Cancel leaves remesh choice and dirty state unchanged");
        editAdvanced(window, [&](auto&, auto& checkbox, auto& buttons) {
            buttons.button(QDialogButtonBox::RestoreDefaults)->click();
            check(!checkbox.isChecked(), "RestoreDefaults unchecks remesh");
            buttons.button(QDialogButtonBox::Ok)->click();
        });
        check(!equilibriumOptions(state).remeshMembranesBetweenHomotopyStages,
              "accepted defaults disable remeshing for current task");
    }
    // Save one task enabled and another disabled through the real MainWindow.
    selectTask(window, 1, 1, 17);
    editAdvanced(window, [&](auto&, auto& checkbox, auto& buttons) {
        checkbox.setChecked(true);
        buttons.button(QDialogButtonBox::Ok)->click();
    });
    check(!equilibriumOptions(window.*member(ShapeState{})).remeshMembranesBetweenHomotopyStages,
          "enabling parameter remesh does not enable shape remesh");
    check((window.*member(SaveProject{}))(path), "MainWindow saves advanced remesh choice");
    check(window.loadProjectFromPath(path, &error), "MainWindow reloads saved advanced choice");
    check(equilibriumOptions(window.*member(ParameterState{})).remeshMembranesBetweenHomotopyStages,
          "MainWindow save and reload retain opt-in");
    for (int id = 1; id <= 3; ++id) {
        selectTask(window, 2, 1, id);
        editAdvanced(window, [&](auto&, auto& checkbox, auto& buttons) {
            check(!checkbox.isVisible(), "static, modal and driven advanced settings hide remesh choice");
            buttons.button(QDialogButtonBox::Ok)->click();
        });
        auto options = (window.*member(AnalysisState{})).tasks[id - 1].options;
        (window.*member(ApplyTemporary{}))(&options);
        check(!options.remeshMembranesBetweenHomotopyStages,
              "shared temporary advanced overrides never inject design remesh into analysis");
    }
    window.*member(Dirty{}) = false;
}
} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-RemeshOptionsRegression"));
    QCoreApplication::setApplicationName(QStringLiteral("MembraneRemeshOptionsTests"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    try {
        check(!gt::analysis::FormFindingOptions{}.remeshMembranesBetweenHomotopyStages,
              "core solver remesh defaults off");
        check(!gt::design::defaultFormFindingOptions().remeshMembranesBetweenHomotopyStages,
              "new design task remesh defaults off");
        projectRoundTrip();
        legacyDefaults();
        taskDialogPreservesChoice();
        mainWindowAdvancedSettings(settingsDirectory.path());
        std::cout << "PASS " << checks << " membrane remesh option checks\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
