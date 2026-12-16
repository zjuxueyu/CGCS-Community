// Standalone native-object integration test; not part of tests/CMakeLists.txt.
#include "MainWindow.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"
#include "dialogs/MembraneElementDialog.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

#include <QApplication>
#include <QCheckBox>
#include <QDialogButtonBox>
#include <QJsonArray>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>

#include <algorithm>
#include <cmath>
#include <functional>
#include <iostream>
#include <stdexcept>

namespace {
template<class Tag, typename Tag::type Member>
struct Access { friend typename Tag::type member(Tag) { return Member; } };
#define ACCESS(Name, Type, Owner, Field) \
    struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Owner::Field>;
ACCESS(Model, gt::model::GuiModel MainWindow::*, MainWindow, guiModel_)
ACCESS(Designed, gt::model::GuiModel MainWindow::*, MainWindow, designedModel_)
ACCESS(Dirty, bool MainWindow::*, MainWindow, projectDirty_)
ACCESS(Edit, void(MainWindow::*)(), MainWindow, handleEditSelection)
ACCESS(Select, void(MainWindow::*)(const QVector<ModelTreeModel::ItemRef>&, bool, bool), MainWindow, selectModelTreeItems)
ACCESS(SetDesigned, void(MainWindow::*)(const gt::model::GuiModel&, const QString&, const QString&), MainWindow, setDesignedModel)
ACCESS(ParameterState, gt::design::ParameterDesignState MainWindow::*, MainWindow, parameterDesignState_)
ACCESS(ShapeState, gt::design::ParameterDesignState MainWindow::*, MainWindow, shapeDesignState_)
ACCESS(TopologyState, gt::design::ParameterDesignState MainWindow::*, MainWindow, topologyDesignState_)
ACCESS(AnalysisState, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow, analysisTaskState_)
ACCESS(Density, gt::ui::UnitValueWidget* MembraneElementDialog::*, MembraneElementDialog, densitySpin_)
ACCESS(DensityCheck, QCheckBox* MembraneElementDialog::*, MembraneElementDialog, densityCheck_)
#undef ACCESS

using gt::model::GuiModel;
using gt::io::ProjectFileService;
using gt::math::Vector3;
int checks = 0;
void check(bool condition, const char* message) {
    ++checks;
    if (!condition) throw std::runtime_error(message);
}
bool near(double a, double b, double tolerance = 1.0e-9) {
    return std::abs(a - b) <= tolerance * std::max({1.0, std::abs(a), std::abs(b)});
}
bool sameGuess(const gt::model::SolutionGuess& a, const gt::model::SolutionGuess& b) {
    return a.values == b.values && a.dofNumber == b.dofNumber && a.constraintNumber == b.constraintNumber
        && a.unknownNumber == b.unknownNumber && a.source == b.source;
}
const auto designStates = std::array{member(ParameterState{}), member(ShapeState{}), member(TopologyState{})};

GuiModel fixture(bool orthotropic) {
    GuiModel model;
    for (int triangle = 0; triangle < 2; ++triangle) {
        std::vector<int> ids;
        for (const Vector3& offset : {Vector3(0, 0, 0), Vector3(2, 0, 0), Vector3(.3, 1.4, .1)}) {
            const int owner = model.addSingleNodePrecise(QStringLiteral("node"), offset + Vector3(4 * triangle, 0, 0));
            const int id = model.findGeneralizedNode(owner)->subnodes.front().id;
            ids.push_back(id);
            check(model.addSupportConstraint(QStringLiteral("fixed"), id, {true, true, true}, {}) > 0,
                  "fixture support");
        }
        // Stay within the existing editor's display precision: this regression
        // covers density/warm-state integration, not property editing precision.
        const double elastic = 1.0e9 + triangle * .2e9;
        const double thickness = .001 + triangle * .001;
        const double density = 1000.0 + triangle * 200.0;
        const int element = model.addMembraneElement(QStringLiteral("membrane %1").arg(triangle), ids, 1,
            elastic * thickness, 100.0 + triangle * 100.0, .25, {}, density / elastic,
            elastic, thickness, density);
        check(element > 0, "fixture membrane");
        if (orthotropic) {
            check(model.updateMembraneMaterialModel(element, QStringLiteral("orthotropic"),
                1.8e9 + triangle * .2e9, 1.2e9 + triangle * .2e9,
                .4e9 + triangle * .1e9, .25, 0.0), "fixture orthotropic material");
        }
    }
    // All translations are fixed. Their linear support reactions provide an
    // exact stored equilibrium, with no nonlinear solve needed in this UI test.
    gt::analysis::FormFindingOptions options;
    options.considerSelfWeight = true;
    const auto tables = gt::analysis::FormFindingModelBuilder::build(model, options);
    const auto system = gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
    check(system.constraintNumber == system.dofNumber, "fixture constrains each translation");
    auto solved = system.initialGuess;
    solved.tail(system.constraintNumber) = -system.residualFunction(solved).head(system.dofNumber);
    check(system.residualFunction(solved).norm() < 1.0e-7, "fixture has an equilibrated reaction state");
    model.setSolutionGuess(std::vector<double>(solved.data(), solved.data() + solved.size()),
        system.dofNumber, system.constraintNumber, system.unknownNumber, QStringLiteral("ui-equilibrium-fixture"));
    check(!model.solutionGuess().values.empty(), "fixture warm state stored");
    return model;
}

void seedResults(MainWindow& window) {
    for (const auto memberPointer : designStates) {
        auto& state = window.*memberPointer;
        for (auto& task : state.tasks) {
            task.runtimeStatus = QStringLiteral("completed");
            task.hasFormFindingResult = true;
            task.hasStabilityResult = true;
        }
    }
    auto& analysis = window.*member(AnalysisState{});
    analysis.tasks = {gt::analysis::makeStaticTask(1)};
    analysis.tasks[0].runtimeStatus = QStringLiteral("completed");
    analysis.tasks[0].hasResult = true;
    analysis.tasks[0].resultModel = window.*member(Model{});
    (window.*member(SetDesigned{}))(window.*member(Model{}), QStringLiteral("parameter"), QStringLiteral("equilibrium"));
    window.*member(Dirty{}) = false;
}

void checkResultsCleared(MainWindow& window) {
    for (const auto memberPointer : designStates) {
        for (const auto& task : (window.*memberPointer).tasks) {
            check(task.runtimeStatus == QStringLiteral("pending") && !task.hasFormFindingResult
                      && !task.hasStabilityResult, "density/mechanics edit invalidates every design result");
        }
    }
    for (const auto& task : (window.*member(AnalysisState{})).tasks) {
        check(task.runtimeStatus == QStringLiteral("pending") && !task.hasResult
                  && task.resultModel.elements().empty(), "density/mechanics edit invalidates analysis results");
    }
}

void runEdit(MainWindow& window, const QVector<int>& ids,
             const std::function<void(MembraneElementDialog&)>& edit, bool accept) {
    QVector<ModelTreeModel::ItemRef> selection;
    for (int id : ids) selection.push_back({ModelTreeModel::ItemKind::Element, id});
    (window.*member(Select{}))(selection, true, true);
    bool visited = false, timedOut = false;
    std::exception_ptr failure;
    QTimer driver;
    QObject::connect(&driver, &QTimer::timeout, &window, [&] {
        if (auto* question = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
            if (question->standardButtons().testFlag(QMessageBox::Yes)) question->button(QMessageBox::Yes)->click();
            else { failure = std::make_exception_ptr(std::runtime_error(question->text().toStdString())); question->reject(); }
            return;
        }
        auto* dialog = qobject_cast<MembraneElementDialog*>(QApplication::activeModalWidget());
        if (!dialog || visited) return;
        visited = true;
        try {
            edit(*dialog);
            auto* buttons = dialog->findChild<QDialogButtonBox*>();
            check(buttons != nullptr, "real membrane editor has action buttons");
            buttons->button(accept ? QDialogButtonBox::Ok : QDialogButtonBox::Cancel)->click();
        } catch (...) { failure = std::current_exception(); dialog->reject(); }
    });
    QTimer watchdog;
    watchdog.setSingleShot(true);
    QObject::connect(&watchdog, &QTimer::timeout, &window, [&] {
        timedOut = true;
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) dialog->reject();
    });
    driver.start(5); watchdog.start(5000);
    (window.*member(Edit{}))();
    driver.stop(); watchdog.stop();
    if (failure) std::rethrow_exception(failure);
    check(visited && !timedOut, "real membrane edit completes without watchdog fallback");
}

QJsonObject elementObject(const GuiModel& model, int id) {
    for (const auto& value : ProjectFileService::modelObject(model).value(QStringLiteral("elements")).toArray()) {
        auto object = value.toObject();
        if (object.value(QStringLiteral("id")).toInt() == id) return object;
    }
    check(false, "expected membrane remains present");
    return {};
}
void checkOnlyFieldsChanged(const GuiModel& before, const GuiModel& after, int id,
                           const QStringList& changedFields) {
    auto a = elementObject(before, id), b = elementObject(after, id);
    for (const auto& key : changedFields) { a.remove(key); b.remove(key); }
    check(a == b, "unmodified membrane fields retain their full precision");
}
double weightZ(const GuiModel& model) {
    double total = 0;
    for (const auto& load : model.loads()) {
        const auto* group = model.findLoadGroup(load.groupId);
        if (group && group->autoGenerated) total += load.preciseForce.z();
    }
    return total;
}

void scenario(const QString& directory, bool orthotropic, bool batch, const QString& change) {
    const auto model = fixture(orthotropic);
    gt::io::ProjectWorkspace workspace;
    workspace.modellingModel = model;
    const QString path = directory + QStringLiteral("/density-ui.cgcs");
    QString error;
    check(ProjectFileService::saveProjectWorkspace(path, workspace, &error), "save isolated density UI fixture");
    MainWindow window;
    check(window.loadProjectFromPath(path, &error), "load isolated density UI fixture");
    seedResults(window);
    const auto before = window.*member(Model{});
    QVector<int> ids = {before.elements()[0].id};
    if (batch) ids.push_back(before.elements()[1].id);
    constexpr double newDensity = 1800.0;
    runEdit(window, ids, [&](MembraneElementDialog& dialog) {
        if (batch) for (auto* checkbox : dialog.findChildren<QCheckBox*>()) checkbox->setChecked(false);
        if (change == QStringLiteral("density") || change == QStringLiteral("cancel")) {
            if (batch) (dialog.*member(DensityCheck{}))->setChecked(true);
            (dialog.*member(Density{}))->setSiValue(newDensity, QStringLiteral("kg/m3"));
        }
    }, change != QStringLiteral("cancel"));
    const auto& after = window.*member(Model{});
    if (change == QStringLiteral("cancel") || change == QStringLiteral("noop")) {
        check(ProjectFileService::modelObject(before) == ProjectFileService::modelObject(after),
              "cancel/no-op does not round or change stored model parameters");
        check(sameGuess(before.solutionGuess(), after.solutionGuess()), "cancel/no-op retains exact warm state");
        if (change == QStringLiteral("cancel")) {
            check((window.*member(AnalysisState{})).tasks[0].hasResult && !(window.*member(Dirty{})),
                  "cancel retains analysis results and clean project state");
        }
    } else {
        for (int id : ids) {
            const auto* edited = after.findElement(id);
            check(near(edited->density, newDensity), "UI density accepted");
            checkOnlyFieldsChanged(before, after, id, {QStringLiteral("density"), QStringLiteral("rhoOverE")});
            check(near(edited->stiffness, edited->elasticModulus * edited->thickness)
                      && near(edited->rhoOverE, edited->density / edited->elasticModulus),
                  "material dependent quantities remain consistent");
        }
        if (!batch) checkOnlyFieldsChanged(before, after, before.elements()[1].id, {});
        check(sameGuess(before.solutionGuess(), after.solutionGuess()), "density-only UI path retains warm state");
        check(sameGuess(after.solutionGuess(), (window.*member(Designed{})).solutionGuess()),
              "reset to modelling baseline retains the same warm state");
        check(weightZ(after) < weightZ(before), "density edit rebuilds self-weight cache");
        gt::analysis::FormFindingOptions options;
        options.considerSelfWeight = true;
        const auto tables = gt::analysis::FormFindingModelBuilder::build(after, options);
        check(near(tables.loadTable.col(3).sum(), weightZ(after)), "next solve uses newly rebuilt self weight");
        checkResultsCleared(window);
        check(window.*member(Dirty{}), "accepted physical edit marks project dirty");
    }
    window.*member(Dirty{}) = false;
}
} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTemporaryDir directory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-DensityUiRegression"));
    QCoreApplication::setApplicationName(QStringLiteral("MembraneDensityUiTests"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, directory.path());
    gt::ui::UiScale::instance().initialize();
    try {
        for (bool orthotropic : {false, true}) {
            scenario(directory.path(), orthotropic, false, QStringLiteral("density"));
            scenario(directory.path(), orthotropic, true, QStringLiteral("density"));
            scenario(directory.path(), orthotropic, false, QStringLiteral("noop"));
            scenario(directory.path(), orthotropic, false, QStringLiteral("cancel"));
        }
        std::cout << "PASS " << checks << " membrane density UI checks\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
