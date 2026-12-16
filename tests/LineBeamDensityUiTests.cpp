// Standalone native-object integration test; not part of tests/CMakeLists.txt.
#include "MainWindow.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"
#include "dialogs/ElementCreationDialog.h"
#include "dialogs/BeamElementBatchEditDialog.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

#include <QApplication>
#include <QCheckBox>
#include <QDialogButtonBox>
#include <QEventLoop>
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
ACCESS(LineDensity, gt::ui::UnitValueWidget* ElementCreationDialog::*, ElementCreationDialog, densitySpin_)
ACCESS(LineDensityCheck, QCheckBox* ElementCreationDialog::*, ElementCreationDialog, densityCheck_)
ACCESS(LineElastic, gt::ui::UnitValueWidget* ElementCreationDialog::*, ElementCreationDialog, elasticModulusSpin_)
ACCESS(LineElasticCheck, QCheckBox* ElementCreationDialog::*, ElementCreationDialog, elasticModulusCheck_)
ACCESS(BeamDensity, gt::ui::UnitValueWidget* BeamElementBatchEditDialog::*, BeamElementBatchEditDialog, densitySpin_)
ACCESS(BeamDensityCheck, QCheckBox* BeamElementBatchEditDialog::*, BeamElementBatchEditDialog, densityCheck_)
ACCESS(BeamElastic, gt::ui::UnitValueWidget* BeamElementBatchEditDialog::*, BeamElementBatchEditDialog, elasticModulusSpin_)
ACCESS(BeamElasticCheck, QCheckBox* BeamElementBatchEditDialog::*, BeamElementBatchEditDialog, elasticModulusCheck_)
ACCESS(SingleBeamDialog, QPointer<QDialog> MainWindow::*, MainWindow, beamElementDialog_)
ACCESS(SingleBeamDensity, QPointer<gt::ui::UnitValueWidget> MainWindow::*, MainWindow, beamElementDensityEdit_)
ACCESS(SingleBeamElastic, QPointer<gt::ui::UnitValueWidget> MainWindow::*, MainWindow, beamElementElasticModulusEdit_)
#undef ACCESS

using gt::model::GuiModel;
using gt::io::ProjectFileService;
using gt::math::Vector3;
int checks = 0;
void check(bool condition, const char* message) {
    ++checks;
    if (!condition) throw std::runtime_error(message);
}
bool near(double a, double b) {
    return std::abs(a - b) <= 1.0e-9 * std::max({1.0, std::abs(a), std::abs(b)});
}
bool sameGuess(const gt::model::SolutionGuess& a, const gt::model::SolutionGuess& b) {
    return a.values == b.values && a.dofNumber == b.dofNumber && a.constraintNumber == b.constraintNumber
        && a.unknownNumber == b.unknownNumber && a.source == b.source;
}
const auto designStates = std::array{member(ParameterState{}), member(ShapeState{}), member(TopologyState{})};

GuiModel fixture(const QString& kind) {
    GuiModel model;
    const bool beam = kind == QStringLiteral("Beam");
    for (int index = 0; index < 2; ++index) {
        std::vector<int> nodes;
        for (int endpoint = 0; endpoint < 2; ++endpoint) {
            const int owner = model.addSingleNodePrecise(QStringLiteral("node"), Vector3(2 * endpoint, 4 * index, 0));
            nodes.push_back(model.findGeneralizedNode(owner)->subnodes.front().id);
        }
        // Exact editor-display values deliberately isolate initial-state behavior.
        const double elastic = 2.0e9 + index * 1.0e9;
        const double area = .001 + index * .001;
        const double density = 1000 + index * 200;
        if (beam) {
            check(model.addBeamElement(QStringLiteral("beam %1").arg(index), nodes[0], nodes[1],
                elastic, area, 1.0e-6, 2.0e-6, 3.0e-6, density, .25) > 0, "fixture beam");
            // A collinear deformed beam has unchanged local axes but distinct
            // reference/current lengths. A density edit must not reset strain.
            check(model.updateSubnode(nodes[1], QStringLiteral("node"), Vector3(3, 4 * index, 0), true),
                  "fixture deformed beam endpoint");
        } else {
            const int element = model.addElement(QStringLiteral("line %1").arg(index), nodes, 1, kind,
                elastic * area, 2.0, 0.0, density / elastic);
            check(element > 0 && model.updateElementMaterial(element, elastic, area, density), "fixture line material");
        }
        for (int id : nodes) {
            const Vector3 position = model.findSubnode(id)->preciseLocalCoord;
            check(model.addSupportConstraint(QStringLiteral("fixed"), id, {true, true, true},
                QVector3D(static_cast<float>(position.x()), static_cast<float>(position.y()), static_cast<float>(position.z())),
                {beam, beam, beam}, {}) > 0, "fixture support");
        }
    }
    gt::analysis::FormFindingOptions options;
    options.considerSelfWeight = true;
    const auto tables = gt::analysis::FormFindingModelBuilder::build(model, options);
    const auto system = gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
    check(system.constraintNumber == system.dofNumber, "fixture fixes every active DOF");
    auto solved = system.initialGuess;
    solved.tail(system.constraintNumber) = -system.residualFunction(solved).head(system.dofNumber);
    check(system.residualFunction(solved).norm() < 1.0e-6, "fixture exact support-reaction equilibrium");
    model.setSolutionGuess(std::vector<double>(solved.data(), solved.data() + solved.size()),
        system.dofNumber, system.constraintNumber, system.unknownNumber, QStringLiteral("line-beam-ui-equilibrium"));
    return model;
}

void seedResults(MainWindow& window) {
    for (const auto pointer : designStates) for (auto& task : (window.*pointer).tasks) {
        task.runtimeStatus = QStringLiteral("completed");
        task.hasFormFindingResult = true;
        task.hasStabilityResult = true;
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
    for (const auto pointer : designStates) for (const auto& task : (window.*pointer).tasks) {
        check(task.runtimeStatus == QStringLiteral("pending") && !task.hasFormFindingResult
                  && !task.hasStabilityResult, "accepted edit invalidates every design result");
    }
    for (const auto& task : (window.*member(AnalysisState{})).tasks) {
        check(task.runtimeStatus == QStringLiteral("pending") && !task.hasResult
                  && task.resultModel.elements().empty() && task.resultModel.beamElements().empty(),
              "accepted edit invalidates analysis results");
    }
}

void runEdit(MainWindow& window, bool beam, bool batch, const QString& change) {
    QVector<ModelTreeModel::ItemRef> selection;
    selection.push_back({beam ? ModelTreeModel::ItemKind::BeamElement : ModelTreeModel::ItemKind::Element, 1});
    if (batch) selection.push_back({beam ? ModelTreeModel::ItemKind::BeamElement : ModelTreeModel::ItemKind::Element, 2});
    (window.*member(Select{}))(selection, true, true);
    bool visited = false, timedOut = false;
    std::exception_ptr failure;
    QEventLoop modelessLoop;
    QTimer driver;
    QObject::connect(&driver, &QTimer::timeout, &window, [&] {
        if (auto* question = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
            if (question->standardButtons().testFlag(QMessageBox::Yes)) question->button(QMessageBox::Yes)->click();
            else { failure = std::make_exception_ptr(std::runtime_error(question->text().toStdString())); question->reject(); }
            return;
        }
        if (visited) return;
        QDialog* dialog = nullptr;
        gt::ui::UnitValueWidget* field = nullptr;
        QCheckBox* enable = nullptr;
        const bool material = change == QStringLiteral("elastic");
        if (beam && !batch) {
            dialog = window.*member(SingleBeamDialog{});
            field = material ? (window.*member(SingleBeamElastic{})).data() : (window.*member(SingleBeamDensity{})).data();
        } else if (beam) {
            auto* editor = qobject_cast<BeamElementBatchEditDialog*>(QApplication::activeModalWidget());
            if (!editor) return;
            dialog = editor;
            field = material ? editor->*member(BeamElastic{}) : editor->*member(BeamDensity{});
            enable = material ? editor->*member(BeamElasticCheck{}) : editor->*member(BeamDensityCheck{});
        } else {
            auto* editor = qobject_cast<ElementCreationDialog*>(QApplication::activeModalWidget());
            if (!editor) return;
            dialog = editor;
            field = material ? editor->*member(LineElastic{}) : editor->*member(LineDensity{});
            if (batch) enable = material ? editor->*member(LineElasticCheck{}) : editor->*member(LineDensityCheck{});
        }
        if (!dialog || !field) return;
        visited = true;
        try {
            if (batch) for (auto* checkbox : dialog->findChildren<QCheckBox*>()) checkbox->setChecked(false);
            if (enable) enable->setChecked(true);
            field->setSiValue(material ? 4.0e9 : change == QStringLiteral("zero") ? 0.0 : 1800.0);
            auto* buttons = dialog->findChild<QDialogButtonBox*>();
            check(buttons != nullptr, "real editor action buttons");
            auto* button = buttons->button(change == QStringLiteral("cancel") ? QDialogButtonBox::Cancel : QDialogButtonBox::Ok);
            if (beam && !batch) {
                // Its modeless OK handler opens the model-change confirmation
                // synchronously. Leave this timer slot first so it can answer
                // that nested modal confirmation on the next timer tick.
                QTimer::singleShot(0, &window, [button, &modelessLoop] {
                    button->click();
                    modelessLoop.quit();
                });
                return;
            }
            button->click();
        } catch (...) { failure = std::current_exception(); dialog->reject(); }
        modelessLoop.quit();
    });
    QTimer watchdog;
    watchdog.setSingleShot(true);
    QObject::connect(&watchdog, &QTimer::timeout, &window, [&] {
        timedOut = true;
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) dialog->reject();
        if (window.*member(SingleBeamDialog{})) (window.*member(SingleBeamDialog{}))->reject();
        modelessLoop.quit();
    });
    driver.start(5); watchdog.start(5000);
    (window.*member(Edit{}))();
    if (beam && !batch && !visited && !timedOut) modelessLoop.exec();
    driver.stop(); watchdog.stop();
    if (failure) std::rethrow_exception(failure);
    check(visited && !timedOut, "actual single/batch editor completed");
}

QJsonObject elementObject(const GuiModel& model, bool beam, int id) {
    for (const auto& value : ProjectFileService::modelObject(model).value(beam ? QStringLiteral("beamElements") : QStringLiteral("elements")).toArray()) {
        const auto object = value.toObject();
        if (object.value(QStringLiteral("id")).toInt() == id) return object;
    }
    throw std::runtime_error("expected edited element present");
}
double weightZ(const GuiModel& model) {
    double total = 0;
    for (const auto& load : model.loads()) {
        const auto* group = model.findLoadGroup(load.groupId);
        if (group && group->autoGenerated) total += load.preciseForce.z();
    }
    return total;
}

void scenario(const QString& directory, const QString& kind, bool batch, const QString& change) {
    const bool beam = kind == QStringLiteral("Beam");
    std::cout << "scenario " << kind.toStdString() << " batch=" << batch << " " << change.toStdString() << std::endl;
    gt::io::ProjectWorkspace workspace;
    workspace.modellingModel = fixture(kind);
    const QString path = directory + QStringLiteral("/line-beam-density-ui.cgcs");
    QString error;
    check(ProjectFileService::saveProjectWorkspace(path, workspace, &error), "save isolated UI fixture");
    MainWindow window;
    check(window.loadProjectFromPath(path, &error), "load isolated UI fixture");
    seedResults(window);
    const auto before = window.*member(Model{});
    runEdit(window, beam, batch, change);
    const auto& after = window.*member(Model{});
    if (change == QStringLiteral("cancel")) {
        check(ProjectFileService::modelObject(before) == ProjectFileService::modelObject(after), "cancel preserves model exactly");
        check(sameGuess(before.solutionGuess(), after.solutionGuess()), "cancel preserves initial guess");
        check((window.*member(AnalysisState{})).tasks[0].hasResult && !(window.*member(Dirty{})), "cancel retains result and clean state");
    } else {
        checkResultsCleared(window);
        check(window.*member(Dirty{}), "accepted edit marks project dirty");
        if (change == QStringLiteral("elastic")) {
            check(after.solutionGuess().values.empty(), "mechanical edit clears incompatible initial guess");
        } else {
            for (int id : {1, 2}) {
                auto a = elementObject(before, beam, id), b = elementObject(after, beam, id);
                if (id == 1 || batch) {
                    check(near(b.value(QStringLiteral("density")).toDouble(), change == QStringLiteral("zero") ? 0.0 : 1800.0),
                          "requested density including zero applied");
                    a.remove(QStringLiteral("density")); b.remove(QStringLiteral("density"));
                    if (!beam) { a.remove(QStringLiteral("rhoOverE")); b.remove(QStringLiteral("rhoOverE")); }
                }
                check(a == b, "density edit preserves all other parameters including beam reference geometry");
            }
            check(sameGuess(before.solutionGuess(), after.solutionGuess()), "density edit retains full initial guess");
            check(sameGuess(after.solutionGuess(), (window.*member(Designed{})).solutionGuess()), "designed baseline also retains initial guess");
            check(change == QStringLiteral("zero") ? weightZ(after) > weightZ(before) : weightZ(after) < weightZ(before),
                  "self weight regenerated after density change");
            gt::analysis::FormFindingOptions options;
            options.considerSelfWeight = true;
            const auto tables = gt::analysis::FormFindingModelBuilder::build(after, options);
            check(near(tables.loadTable.col(3).sum(), weightZ(after)), "next solve reads regenerated self weight");
        }
    }
    window.*member(Dirty{}) = false;
}
} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTemporaryDir directory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-DensityUiRegression"));
    QCoreApplication::setApplicationName(QStringLiteral("LineBeamDensityUiTests"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, directory.path());
    gt::ui::UiScale::instance().initialize();
    try {
        for (const auto& kind : {QStringLiteral("Cable"), QStringLiteral("Strut"), QStringLiteral("Beam")}) {
            for (bool batch : {false, true}) for (const auto& change : {QStringLiteral("density"), QStringLiteral("zero"), QStringLiteral("elastic")})
                scenario(directory.path(), kind, batch, change);
            scenario(directory.path(), kind, false, QStringLiteral("cancel"));
        }
        std::cout << "PASS " << checks << " line/beam density UI checks\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL after " << checks << " checks: " << error.what() << '\n';
        return 1;
    }
}
