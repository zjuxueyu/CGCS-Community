// 工程结构优化 module end to end on a real MainWindow: pick a tripod's apex and a
// cable cross in the window's own view, run in the background, read the result
// in the window, apply it to the project, save it with the project, reopen the
// window from the archive, and run the structure.optimize AI tool. Build and run:
//   python tests/run_solid_modeling_integration_tests.py --source tests/StructuralOptimizationWindowTests.cpp
//          --work-dir <scratch>/structural-optimization-ui-tests [--shots DIR]
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "ai/AiToolRegistry.h"
#include "io/ProjectFileService.h"
#include "optimization/StructuralOptimizationSettingsPanel.h"
#include "optimization/StructuralOptimizationStorage.h"
#include "optimization/StructuralOptimizationWindow.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "ui/UiScale.h"

#include <QAction>
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QGroupBox>
#include <QHeaderView>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMouseEvent>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QStackedWidget>
#include <QSurfaceFormat>
#include <QTabWidget>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolButton>
#include <QTreeWidget>

#include <cmath>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type stolen(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type stolen(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(AnalysisState, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
ACCESS(Viewport, SceneViewportWidget* MainWindow::*, MainWindow::viewport_)
ACCESS(OptimizationWindow, QPointer<QDialog> MainWindow::*, MainWindow::structuralOptimizationWindow_)
ACCESS(OptimizationState, QJsonObject MainWindow::*, MainWindow::structuralOptimizationState_)
ACCESS(OptimizationRunning, bool (MainWindow::*)() const, MainWindow::structuralOptimizationRunning)
ACCESS(OpenTool, void (MainWindow::*)(), MainWindow::openStructuralOptimizationTool)
ACCESS(RefreshScene, void (MainWindow::*)(bool), MainWindow::refreshSceneModelBindings)
ACCESS(SaveProject, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
ACCESS(AiRegistry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
#undef ACCESS

using gt::math::Vector3;
using gt::model::GuiModel;
using Storage = gt::optimization::StructuralOptimizationStorage;

int checks = 0;
QString shotsDirectory;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

void drainEvents(int ms) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

bool waitFor(const std::function<bool()>& done, int timeoutMs) {
    QElapsedTimer timer;
    timer.start();
    while (timer.elapsed() < timeoutMs) {
        if (done()) {
            return true;
        }
        drainEvents(50);
    }
    return done();
}

void saveShot(QWidget& widget, const QString& name) {
    if (!shotsDirectory.isEmpty()) {
        drainEvents(300);
        widget.grab().save(shotsDirectory + QLatin1Char('/') + name);
    }
}

QPushButton* button(QWidget& parent, const QString& text) {
    for (QPushButton* candidate : parent.findChildren<QPushButton*>()) {
        if (candidate->text() == text) {
            return candidate;
        }
    }
    throw std::runtime_error("button not found: " + text.toStdString());
}

QToolButton* toolButton(QWidget& parent, const QString& text) {
    for (QToolButton* candidate : parent.findChildren<QToolButton*>()) {
        if (candidate->text() == text) {
            return candidate;
        }
    }
    throw std::runtime_error("tool button not found: " + text.toStdString());
}

// A folding settings section, found by the title on its header button.
QWidget* section(QWidget& parent, const QString& title) {
    for (QToolButton* header : parent.findChildren<QToolButton*>(QStringLiteral("sectionHeader"))) {
        if (header->text() == title) {
            return header->parentWidget();
        }
    }
    throw std::runtime_error("section not found: " + title.toStdString());
}

QToolButton* sectionHeader(QWidget& section) {
    return section.findChild<QToolButton*>(QStringLiteral("sectionHeader"));
}

// Runs `drive` on the load-case dialog that the next click opens (it must close it).
// Without the dialog nothing runs, and the caller's checks on what `drive` saw fail.
void onLoadCaseDialog(std::function<void(QDialog&)> drive) {
    QTimer::singleShot(0, [drive]() {
        auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (dialog == nullptr || dialog->objectName() != QStringLiteral("optimizationLoadCaseDialog")) {
            std::cout << "  (the load-case dialog did not open)\n";
            if (dialog != nullptr) {
                dialog->reject();
            }
            return;
        }
        drive(*dialog);
    });
}

QPushButton* dialogButton(QDialog& dialog, QDialogButtonBox::StandardButton which) {
    return dialog.findChild<QDialogButtonBox*>()->button(which);
}

// A left click on `widget`, as the mouse delivers it.
void pressOn(QWidget* widget) {
    const QPointF local(4.0, 4.0);
    const QPointF global = widget->mapToGlobal(local);
    QMouseEvent press(QEvent::MouseButtonPress, local, global, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(widget, &press);
    QMouseEvent release(QEvent::MouseButtonRelease, local, global, Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(widget, &release);
}

QDialog* monitorDialog(QWidget& window) {
    for (QDialog* dialog : window.findChildren<QDialog*>()) {
        if (dialog->windowTitle() == QStringLiteral("迭代过程")) {
            return dialog;
        }
    }
    throw std::runtime_error("monitor dialog not found");
}

// The editing view sits directly in the view stack; the comparison halves on its second page.
SceneViewportWidget* structureView(QWidget& window) {
    for (SceneViewportWidget* view : window.findChildren<SceneViewportWidget*>()) {
        if (qobject_cast<QStackedWidget*>(view->parentWidget()) != nullptr) {
            return view;
        }
    }
    throw std::runtime_error("structure view not found");
}

QVector<SceneViewportWidget*> compareViews(QWidget& window) {
    QVector<SceneViewportWidget*> views;
    for (SceneViewportWidget* view : window.findChildren<SceneViewportWidget*>()) {
        if (qobject_cast<QStackedWidget*>(view->parentWidget()) == nullptr) {
            views.push_back(view);
        }
    }
    return views;
}

QVector<QLabel*> compareTitles(QWidget& window) {
    const QVector<SceneViewportWidget*> views = compareViews(window);
    if (views.isEmpty()) {
        throw std::runtime_error("comparison views not found");
    }
    return views.front()->parentWidget()->findChildren<QLabel*>(Qt::FindDirectChildrenOnly).toVector();
}

QComboBox* comboWith(QWidget& window, const QString& item) {
    for (QComboBox* combo : window.findChildren<QComboBox*>()) {
        if (combo->findText(item) >= 0) {
            return combo;
        }
    }
    throw std::runtime_error("combo box not found: " + item.toStdString());
}

QTableWidget* resultTable(QWidget& window) {
    for (QTableWidget* table : window.findChildren<QTableWidget*>()) {
        if (table->columnCount() == 7 && table->horizontalHeaderItem(6) != nullptr
            && table->horizontalHeaderItem(6)->text() == QStringLiteral("状态")) {
            return table;
        }
    }
    throw std::runtime_error("result table not found");
}

QSpinBox* iterationSpin(QWidget& panel) {
    for (QSpinBox* spin : panel.findChildren<QSpinBox*>()) {
        if (spin->maximum() == 100) {
            return spin;
        }
    }
    throw std::runtime_error("iteration spin not found");
}

int addNode(GuiModel& model, const Vector3& coordinate, bool support) {
    const int owner = model.addSingleNodePrecise("node", coordinate);
    const gt::model::Subnode subnode = model.findGeneralizedNode(owner)->subnodes.front();
    if (support) {
        model.addSupportConstraint("support", subnode.id, {true, true, true}, subnode.localCoord);
    }
    return subnode.id;
}

int addLine(GuiModel& model, int a, int b, const QString& role, double initialStrain) {
    const double length = model.sequenceLengthPrecise({a, b});
    const int id =
        model.addElement(role, a, b, 1, role, 2.0e7, gt::model::restLengthFromInitialStrain(length, initialStrain));
    model.updateElementMaterial(id, 2.0e11, 1.0e-4, 0.0);
    return id;
}

double prestress(const GuiModel& model, int id) {
    const gt::model::Element* element = model.findElement(id);
    return element->stiffness
           * gt::model::initialStrainFromRestLength(model.sequenceLengthPrecise(element->subnodeIds), element->restLength);
}

// A tripod whose apex deflection is minimal at height sqrt 2, next to an
// unconnected cable cross (4 kN) that only gets stiffer with more prestress.
struct Fixture {
    GuiModel model;
    int apex = 0;
    std::vector<int> supports;
    std::vector<int> struts;
    QVector<int> cables;
};

Fixture fixture() {
    Fixture f;
    f.apex = addNode(f.model, Vector3(0, 0, 0.5), false);
    for (int idx = 0; idx < 3; ++idx) {
        const double angle = 2.0 * std::numbers::pi * idx / 3.0;
        const int support = addNode(f.model, Vector3(std::cos(angle), std::sin(angle), 0), true);
        f.supports.push_back(support);
        f.struts.push_back(addLine(f.model, f.apex, support, "Strut", 0.0));
    }
    const int center = addNode(f.model, Vector3(10, 0, 0), false);
    for (const Vector3& end : {Vector3(12, 0, 0), Vector3(8, 0, 0), Vector3(10, 2, 0), Vector3(10, -2, 0)}) {
        f.cables.push_back(addLine(f.model, center, addNode(f.model, end, true), "Cable", 2.0e-4));
    }
    const int load = f.model.addLoadGroup("apex");
    f.model.addPointLoad("apex", f.apex, load, QVector3D(0, 0, -1.0e4));
    f.model.addPointLoad("cross", center, load, QVector3D(0, 0, -8.0));
    return f;
}

const gt::analysis::AnalysisTask* taskNamed(MainWindow& window, const QString& name) {
    for (const auto& task : (window.*stolen(AnalysisState{})).tasks) {
        if (task.name == name) {
            return &task;
        }
    }
    return nullptr;
}

StructuralOptimizationWindow* openWindow(MainWindow& window) {
    (window.*stolen(OpenTool{}))();
    drainEvents(300);
    return qobject_cast<StructuralOptimizationWindow*>((window.*stolen(OptimizationWindow{})).data());
}

void closeWindow(MainWindow& window, StructuralOptimizationWindow* app) {
    button(*app, QStringLiteral("关闭"))->click();
    check(waitFor([&]() { return (window.*stolen(OptimizationWindow{})).isNull(); }, 5000), "closing frees the window");
}

void windowChecks(MainWindow& window, const Fixture& f, const QString& projectPath) {
    StructuralOptimizationWindow* app = openWindow(window);
    check(app != nullptr && app->isVisible() && app->windowModality() == Qt::NonModal,
          "the toolbox tool opens the non-modal optimization window");
    auto* panel = app->findChild<StructuralOptimizationSettingsPanel*>();
    SceneViewportWidget* view = structureView(*app);
    SceneViewportWidget* mainView = window.*stolen(Viewport{});
    check(panel != nullptr && view != nullptr && view != mainView, "the window has its own structure view");
    QWidget* loadSection = section(*panel, QStringLiteral("荷载工况"));
    QWidget* variablePage = section(*panel, QStringLiteral("形状变量"));
    QWidget* groupPage = section(*panel, QStringLiteral("预应力分组"));
    QWidget* objectiveSection = section(*panel, QStringLiteral("优化目标"));
    check(panel->findChild<QTabWidget*>() == nullptr && loadSection->isVisible() && variablePage->isVisible()
              && groupPage->isVisible() && objectiveSection->isVisible(),
          "load cases, shape variables, prestress groups and objectives are all on one page");
    std::cout << "  settings column " << panel->width() << " px (needs " << panel->minimumSizeHint().width()
              << "), view " << view->width() << " px\n";
    check(panel->width() < view->width() / 2, "the structure view takes most of the window");
    check(panel->width() >= panel->minimumSizeHint().width(), "the settings column fits without clipping");
    auto* loadTable = loadSection->findChild<QTableWidget*>();
    check(loadTable->rowCount() == 1 && loadTable->item(0, 1)->text() == QStringLiteral("工况1")
              && panel->options().loadCases.size() == 1
              && panel->options().loadCases[0].loadFactors.size() == f.model.loadGroups().size(),
          "one default load case with every load group at factor 1");

    // Cases are edited in a secondary dialog; a new case starts from the loads of the case before it.
    int apexGroup = 0;
    for (const gt::model::LoadGroup& group : f.model.loadGroups()) {
        if (group.name == QStringLiteral("apex")) {
            apexGroup = group.id;
        }
    }
    bool prefilled = false;
    onLoadCaseDialog([&](QDialog& dialog) {
        auto* table = dialog.findChild<QTableWidget*>();
        prefilled = dialog.findChild<QLineEdit*>()->text() == QStringLiteral("工况2")
                    && table->rowCount() == static_cast<int>(f.model.loadGroups().size());
        for (int row = 0; row < table->rowCount(); ++row) {
            prefilled = prefilled && table->item(row, 0)->checkState() == Qt::Checked;
            if (table->item(row, 1)->text() == QStringLiteral("apex")) {
                qobject_cast<QDoubleSpinBox*>(table->cellWidget(row, 2))->setValue(2.0);
            }
        }
        saveShot(dialog, QStringLiteral("structural-window-loadcase-dialog.png"));
        dialogButton(dialog, QDialogButtonBox::Ok)->click();
    });
    button(*loadSection, QStringLiteral("添加"))->click();
    {
        const auto cases = panel->options().loadCases;
        double apexFactor = 0.0;
        if (cases.size() == 2) {
            for (const auto& factor : cases[1].loadFactors) {
                if (factor.loadGroupId == apexGroup) {
                    apexFactor = factor.factor;
                }
            }
        }
        check(prefilled && loadTable->rowCount() == 2 && cases.size() == 2 && cases[1].name == QStringLiteral("工况2")
                  && cases[1].loadFactors.size() == f.model.loadGroups().size() && apexFactor == 2.0,
              "a new case opens on the first case's loads, here with the apex load raised to 2");
    }
    bool emptyRefused = false;
    onLoadCaseDialog([&](QDialog& dialog) {
        auto* table = dialog.findChild<QTableWidget*>();
        for (int row = 0; row < table->rowCount(); ++row) {
            table->item(row, 0)->setCheckState(Qt::Unchecked);
        }
        emptyRefused = !dialogButton(dialog, QDialogButtonBox::Ok)->isEnabled();
        dialog.reject();
    });
    button(*loadSection, QStringLiteral("添加"))->click();
    check(emptyRefused && loadTable->rowCount() == 2, "a case needs a load group, and cancelling adds nothing");
    loadTable->selectRow(1);
    button(*loadSection, QStringLiteral("删除"))->click();
    check(loadTable->rowCount() == 1 && panel->options().loadCases.size() == 1, "a case can be deleted");

    // Every section folds away under its title.
    for (QWidget* folding : {loadSection, variablePage, groupPage, objectiveSection}) {
        sectionHeader(*folding)->click();
    }
    drainEvents(50);
    const int foldedHeight = panel->sizeHint().height();
    bool folded = !loadTable->isVisible() && !variablePage->findChild<QTableWidget*>()->isVisible();
    saveShot(*app, QStringLiteral("structural-window-folded.png"));
    for (QWidget* folding : {loadSection, variablePage, groupPage, objectiveSection}) {
        sectionHeader(*folding)->click();
    }
    drainEvents(50);
    std::cout << "  settings height folded " << foldedHeight << " px, open " << panel->sizeHint().height() << " px\n";
    check(folded && loadTable->isVisible() && foldedHeight < panel->sizeHint().height() / 2,
          "the sections fold and unfold");
    check(!resultTable(*app)->isVisible(), "no result strip before a run");

    // The selected row, the target of picking and deleting, changes on a click only.
    auto* variableTable = variablePage->findChild<QTableWidget*>();
    button(*variablePage, QStringLiteral("新建"))->click();
    const int firstVariable = variableTable->item(0, 0)->data(Qt::UserRole + 3).toInt();
    const int secondVariable = variableTable->item(1, 0)->data(Qt::UserRole + 3).toInt();
    check(variableTable->rowCount() == 2 && panel->activeVariableId() == secondVariable, "a new variable is selected");
    pressOn(qobject_cast<QDoubleSpinBox*>(variableTable->cellWidget(0, 3))->findChild<QLineEdit*>());
    check(panel->activeVariableId() == firstVariable, "clicking into a row's bound selects that row");
    const QPoint secondRow = variableTable->visualItemRect(variableTable->item(1, 1)).center();
    QMouseEvent drag(QEvent::MouseMove, QPointF(secondRow), QPointF(variableTable->viewport()->mapToGlobal(secondRow)),
                     Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(variableTable->viewport(), &drag);
    check(panel->activeVariableId() == firstVariable, "moving over another row with the button held keeps the selection");
    pressOn(qobject_cast<QDoubleSpinBox*>(variableTable->cellWidget(1, 3))->findChild<QLineEdit*>());
    button(*variablePage, QStringLiteral("删除"))->click();
    check(variableTable->rowCount() == 1 && panel->activeVariableId() == firstVariable, "delete removes the clicked row");

    QPushButton* variablePick = button(*variablePage, QStringLiteral("拾取"));
    variablePick->click();
    check(view->pickMode() == SceneViewportWidget::PickMode::Subnode
              && mainView->pickMode() == SceneViewportWidget::PickMode::None && variablePick->isChecked(),
          "node picking happens in the window's view, not the main one");
    emit view->subnodePicked(f.supports.front());
    check(panel->previewSubnodeIds() == QVector<int>({f.supports.front()}), "a support node can be a shape variable");
    button(*variablePage, QStringLiteral("清空"))->click();
    emit view->subnodePicked(f.apex);
    emit view->boxSelectionRequested({f.apex}, {}, {}, {}, {}, {}, Qt::NoModifier, false);
    check(panel->previewSubnodeIds() == QVector<int>({f.apex}), "the apex joins the variable once");
    check(!view->aiSpotlightActive(), "while picking nothing is dimmed");
    variablePick->click();
    check(view->pickMode() == SceneViewportWidget::PickMode::None && !variablePick->isChecked(),
          "clicking the pick button again ends the pick");
    qobject_cast<QDoubleSpinBox*>(variableTable->cellWidget(0, 3))->setValue(-0.4);
    qobject_cast<QDoubleSpinBox*>(variableTable->cellWidget(0, 4))->setValue(2.0);

    QPushButton* groupPick = button(*groupPage, QStringLiteral("拾取"));
    groupPick->click();
    check(view->pickMode() == SceneViewportWidget::PickMode::Element && groupPick->isChecked() && !variablePick->isChecked(),
          "group picking picks elements");
    emit view->boxSelectionRequested({}, f.cables, {}, {}, {}, {}, Qt::NoModifier, false);
    check(panel->previewLineElementIds().size() == 4, "the four cables join the group");
    emit view->pickModeEnded();
    check(!groupPick->isChecked(), "ending the pick in the view releases the pick button");
    check(view->aiSpotlightActive(), "outside picking the optimization's members stand out and the rest is dimmed");
    {
        const QColor accent = view->spotlightAccent();
        const QColor nodeAccent = view->spotlightNodeAccent();
        const QImage image = view->renderToImage(view->size());
        const auto near = [](const QColor& a, const QColor& b) {
            return std::abs(a.red() - b.red()) + std::abs(a.green() - b.green()) + std::abs(a.blue() - b.blue()) < 40;
        };
        int accentPixels = 0;
        int nodePixels = 0;
        int yellowPixels = 0;
        for (int y = 0; y < image.height(); ++y) {
            for (int x = 0; x < image.width(); ++x) {
                const QColor c = image.pixelColor(x, y);
                accentPixels += near(c, accent) ? 1 : 0;
                nodePixels += near(c, nodeAccent) ? 1 : 0;
                if (c.red() > 230 && c.green() > 210 && c.blue() < 140) {
                    ++yellowPixels;
                }
            }
        }
        if (!shotsDirectory.isEmpty()) {
            image.save(shotsDirectory + QStringLiteral("/structural-window-focus.png"));
        }
        check(accent.isValid() && accentPixels > 50 && yellowPixels == 0,
              "the optimization's members are drawn in their own colour, not the selection's yellow");
        check(nodeAccent.isValid() && !near(nodeAccent, accent) && nodePixels > 10,
              "the optimization's nodes have a colour of their own");
    }
    bool loadsHidden = !view->displayOptions().showLoads;
    for (SceneViewportWidget* half : compareViews(*app)) {
        loadsHidden = loadsHidden && !half->displayOptions().showLoads;
    }
    check(loadsHidden, "the window's views draw no load arrows");
    auto* groupTable = groupPage->findChild<QTableWidget*>();
    auto* startSpin = qobject_cast<QDoubleSpinBox*>(groupTable->cellWidget(0, 2));
    check(startSpin != nullptr && std::abs(startSpin->value() - 4.0) < 1e-9, "the group starts at its current 4 kN");
    qobject_cast<QDoubleSpinBox*>(groupTable->cellWidget(0, 3))->setValue(0.0);
    qobject_cast<QDoubleSpinBox*>(groupTable->cellWidget(0, 4))->setValue(12.0);
    iterationSpin(*panel)->setValue(20);
    const auto options = panel->options();
    check(options.shapeVariables.size() == 1 && options.prestressGroups.size() == 1
              && options.prestressGroups[0].lineElementIds.size() == 4
              && std::abs(options.prestressGroups[0].upperBound - 12000.0) < 1e-9
              && options.displacementNorm.weight == 1.0 && options.maxIterations == 20
              && options.loadCases.size() == 1 && options.loadCases[0].name == QStringLiteral("工况1"),
          "settings give one shape variable, one 0-12 kN group, the default case and the deformation objective");
    saveShot(*app, QStringLiteral("structural-window-settings.png"));
    if (!shotsDirectory.isEmpty()) {
        view->renderToImage(view->size()).save(shotsDirectory + QStringLiteral("/structural-window-structure.png"));
    }

    button(*app, QStringLiteral("运行"))->click();
    check(app->isRunning() && (window.*stolen(OptimizationRunning{}))(), "the optimization runs in the background");
    QDialog* monitor = monitorDialog(*app);
    check(monitor->isVisible() && monitor->parentWidget() == app, "the run opens the iteration monitor as a second window");
    drainEvents(1500);
    saveShot(*monitor, QStringLiteral("structural-window-monitor.png"));
    check(waitFor([&]() { return !app->isRunning(); }, 240000), "the optimization finished");
    drainEvents(200);
    monitor->hide();

    saveShot(*app, QStringLiteral("structural-window-finished.png"));
    QTableWidget* table = resultTable(*app);
    check(table->isVisible() && table->rowCount() == 2, "the result strip under the view lists both variables");
    const double height = table->item(0, 3)->text().toDouble();
    const double force = table->item(1, 3)->text().toDouble();
    std::cout << "  height offset " << height << " (optimum " << std::sqrt(2.0) - 0.5 << "), prestress " << force
              << " kN, status '" << table->item(1, 6)->text().toStdString() << "'\n";
    check(std::abs(height - (std::sqrt(2.0) - 0.5)) < 0.05, "the height reaches the optimum");
    check(std::abs(force - 12.0) < 1e-6 && table->item(1, 6)->text() == QStringLiteral("停在上限")
              && table->item(0, 6)->text().isEmpty(),
          "the prestress group stops on its upper bound and says so");
    check(toolButton(*app, QStringLiteral("优化前后对比"))->isChecked(), "a finished run switches the view to the comparison");
    const QVector<SceneViewportWidget*> halves = compareViews(*app);
    const QVector<QLabel*> titles = compareTitles(*app);
    check(halves.size() == 2 && halves[0]->isVisible() && halves[1]->isVisible() && !view->isVisible(),
          "before and after are drawn side by side in the window's drawing area");
    std::cout << "  titles '" << titles[0]->text().toStdString() << "' | '" << titles[1]->text().toStdString() << "'\n";
    check(titles[0]->text().startsWith(QStringLiteral("优化前")) && titles[1]->text().startsWith(QStringLiteral("优化后"))
              && titles[0]->text().contains(QStringLiteral("最大位移"))
              && titles[1]->text().contains(QStringLiteral("最大位移")),
          "the halves show the displacement contours of the load case");
    if (!shotsDirectory.isEmpty()) {
        // grab() leaves out the painter overlays (legend, axes); the export render keeps them.
        for (int side = 0; side < 2; ++side) {
            halves[side]->renderToImage(halves[side]->size()).save(
                shotsDirectory + QStringLiteral("/structural-window-half-%1.png").arg(side));
        }
    }
    auto* caseCombo = comboWith(*app, QStringLiteral("无荷载平衡"));
    check(caseCombo->count() == 2 && caseCombo->itemText(1) == QStringLiteral("工况1") && caseCombo->currentIndex() == 1,
          "the comparison offers the no-load equilibrium and every load case");
    SceneViewportWidget::CameraState turned = halves[0]->cameraState();
    turned.yawDeg += 30.0f;
    halves[0]->setCameraState(turned);
    check(waitFor([&]() { return halves[1]->cameraState() == turned; }, 3000), "turning one half turns the other");
    auto* kindCombo = comboWith(*app, QStringLiteral("轴力"));
    kindCombo->setCurrentIndex(kindCombo->findText(QStringLiteral("Z 向位移")));
    std::cout << "  Z titles '" << titles[0]->text().toStdString() << "' | '" << titles[1]->text().toStdString() << "'\n";
    check(titles[0]->text().contains(QStringLiteral("Z 向位移")) && titles[1]->text().contains(QStringLiteral("Z 向位移"))
              && titles[0]->text().contains(QStringLiteral("-")),
          "the X, Y and Z displacements can be compared, signed (the loaded apex goes down)");
    if (!shotsDirectory.isEmpty()) {
        halves[1]->renderToImage(halves[1]->size()).save(shotsDirectory + QStringLiteral("/structural-window-half-z.png"));
    }
    kindCombo->setCurrentIndex(kindCombo->findText(QStringLiteral("轴力")));
    check(titles[0]->text().contains(QStringLiteral("轴力")) && titles[1]->text().contains(QStringLiteral("轴力")),
          "the axial-force contours can be compared too");
    saveShot(*app, QStringLiteral("structural-window-compare-force.png"));
    kindCombo->setCurrentIndex(0);
    toolButton(*app, QStringLiteral("全部显示"))->click();
    const GuiModel& model = window.*stolen(WindowModel{});
    check(std::abs(model.findSubnode(f.apex)->preciseLocalCoord(2) - 0.5) < 1e-12
              && std::abs(prestress(model, f.cables.front()) - 4000.0) < 1e-6,
          "running leaves the project model untouched");
    gt::optimization::StructuralOptimizationState published;
    check(Storage::decode(window.*stolen(OptimizationState{}), published) && published.hasResult && !published.applied,
          "the result is published to the project");
    saveShot(*app, QStringLiteral("structural-window-result.png"));

    QPushButton* apply = button(*app, QStringLiteral("应用到模型"));
    check(apply->isEnabled(), "the result can be applied");
    apply->click();
    drainEvents(200);
    check(std::abs(model.findSubnode(f.apex)->preciseLocalCoord(2) - (0.5 + height)) < 1e-3,
          "applying moves the apex in the project model");
    for (int id : f.cables) {
        check(std::abs(prestress(model, id) - 12000.0) < 1e-3, "applying writes the group prestress");
    }
    for (int strut : f.struts) {
        check(std::abs(prestress(model, strut)) < 1e-6, "struts keep their zero initial strain");
    }
    check(apply->text() == QStringLiteral("已应用") && !apply->isEnabled(), "the apply button reports the applied result");
    drainEvents(500);
    check((window.*stolen(AnalysisState{})).tasks.empty() && taskNamed(window, QStringLiteral("工程结构优化：工况1")) == nullptr,
          "applying makes no analysis task in the main window");

    check((window.*stolen(SaveProject{}))(projectPath), "the project saves");
    gt::io::ProjectWorkspace workspace;
    QString error;
    check(gt::io::ProjectFileService::loadProjectWorkspace(projectPath, workspace, &error), "the project loads back");
    gt::optimization::StructuralOptimizationState saved;
    check(Storage::decode(workspace.structuralOptimizationState, saved, &error) && saved.hasBaseline && saved.hasResult
              && saved.applied && saved.result.variables.size() == 2
              && std::abs(saved.result.variables[1].value - 12000.0) < 1e-6
              && saved.result.variables[1].activeBound == QStringLiteral("upper"),
          "the module's baseline, result and applied state are saved with the project");
    check(std::abs(saved.baseline.findSubnode(f.apex)->preciseLocalCoord(2) - 0.5) < 1e-12,
          "the saved baseline is the structure the optimization started from");

    closeWindow(window, app);
    window.*stolen(OptimizationState{}) = workspace.structuralOptimizationState;
    app = openWindow(window);
    check(app != nullptr, "the window reopens from the saved archive");
    table = resultTable(*app);
    check(table->rowCount() == 2 && table->item(1, 6)->text() == QStringLiteral("停在上限"),
          "the reopened window shows the saved result");
    check(button(*app, QStringLiteral("已应用"))->isEnabled() == false, "the reopened result is marked applied");
    panel = app->findChild<StructuralOptimizationSettingsPanel*>();
    const auto restored = panel->options();
    check(restored.shapeVariables.size() == 1 && std::abs(restored.shapeVariables[0].upperBound - 2.0) < 1e-12
              && restored.prestressGroups.size() == 1
              && std::abs(restored.prestressGroups[0].upperBound - 12000.0) < 1e-9,
          "the reopened window keeps the settings");
    check(toolButton(*app, QStringLiteral("优化前后对比"))->isChecked(), "the reopened window shows the comparison");
    const QVector<QLabel*> restoredTitles = compareTitles(*app);
    check(waitFor([&]() { return restoredTitles[1]->text().contains(QStringLiteral("最大位移")); }, 60000),
          "the reopened window solves the before/after states again in the background");
    saveShot(*app, QStringLiteral("structural-window-restored.png"));
    toolButton(*app, QStringLiteral("结构"))->click();
    check(structureView(*app)->isVisible() && !compareViews(*app)[0]->isVisible(), "the structure view comes back for editing");

    const gt::ai::ToolRegistry& registry = window.*stolen(AiRegistry{});
    check(registry.contains(QStringLiteral("structure.optimize")) && !registry.contains(QStringLiteral("prestress.optimize"))
              && !registry.contains(QStringLiteral("shape.optimize")),
          "one structure.optimize AI tool replaces the prestress and shape tools");
    const gt::ai::ToolResult refused = registry.execute({QStringLiteral("structure.optimize"), {}});
    check(!refused.ok && !app->isRunning() && resultTable(*app)->rowCount() == 2,
          "an AI call without variables is refused and leaves the window's result alone");
    closeWindow(window, app);
}

// A square mesh plate (0.6 wide, 0.1 thick, bottom at z = 0.5) hung by two
// struts at each bottom corner from supports on the unit circle, loaded at its
// top centre; one top corner is an inactive subnode. Translating the plate up
// minimises its deflection at a bottom height of sqrt(2) d (see the services test).
struct Platform {
    GuiModel model;
    int body = 0;
    std::vector<int> subnodes;
    std::vector<int> supports;
    std::vector<int> struts;
    double optimumOffset = 0.0;
};

Platform platform() {
    Platform p;
    std::vector<QVector3D> vertices;
    for (float z : {0.5f, 0.6f}) {
        for (const auto& [x, y] : {std::pair(-0.3f, -0.3f), std::pair(0.3f, -0.3f), std::pair(0.3f, 0.3f),
                                   std::pair(-0.3f, 0.3f)}) {
            vertices.emplace_back(x, y, z);
        }
    }
    const std::vector<std::array<int, 3>> faces = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4},
                                                   {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    std::vector<gt::model::Subnode> anchors;
    for (const Vector3& coord : {Vector3(-0.3, -0.3, 0.5), Vector3(0.3, -0.3, 0.5), Vector3(0.3, 0.3, 0.5),
                                 Vector3(-0.3, 0.3, 0.5), Vector3(0, 0, 0.6), Vector3(0.3, 0.3, 0.6)}) {
        gt::model::Subnode anchor;
        anchor.preciseLocalCoord = coord;
        anchor.active = anchors.size() < 5;
        anchors.push_back(anchor);
    }
    p.body = p.model.addMeshSolidNode("plate", "Solid body", vertices, faces, anchors);
    for (const gt::model::Subnode& subnode : p.model.findGeneralizedNode(p.body)->subnodes) {
        p.subnodes.push_back(subnode.id);
    }
    const double spread = std::numbers::pi / 6.0;
    for (int corner = 0; corner < 4; ++corner) {
        const double angle = std::numbers::pi * (1.25 + 0.5 * corner);
        for (double side : {-1.0, 1.0}) {
            const int support =
                addNode(p.model, Vector3(std::cos(angle + side * spread), std::sin(angle + side * spread), 0), true);
            p.supports.push_back(support);
            p.struts.push_back(addLine(p.model, p.subnodes[static_cast<std::size_t>(corner)], support, "Strut", 0.0));
        }
    }
    const int load = p.model.addLoadGroup("top");
    p.model.addPointLoad("top", p.subnodes[4], load, QVector3D(0, 0, -1.0e4));
    const double radius = 0.3 * std::sqrt(2.0);
    p.optimumOffset = std::sqrt(2.0 * (1.0 + radius * radius - 2.0 * radius * std::cos(spread))) - 0.5;
    return p;
}

void clickAt(QWidget* widget, const QPointF& position) {
    for (QEvent::Type type : {QEvent::MouseButtonPress, QEvent::MouseButtonRelease}) {
        QMouseEvent event(type, position, widget->mapToGlobal(position), Qt::LeftButton,
                          type == QEvent::MouseButtonPress ? Qt::LeftButton : Qt::NoButton, Qt::NoModifier);
        QApplication::sendEvent(widget, &event);
    }
    drainEvents(50);
}

// A rigid body is a shape variable as a whole: picking any of its subnodes, or
// clicking its surface, adds the body; the run translates it with its mesh.
void rigidBodyChecks(MainWindow& window) {
    const Platform p = platform();
    window.*stolen(WindowModel{}) = p.model;
    window.*stolen(OptimizationState{}) = QJsonObject();
    (window.*stolen(RefreshScene{}))(true);
    drainEvents(200);
    StructuralOptimizationWindow* app = openWindow(window);
    check(app != nullptr, "the window opens on the platform model");
    auto* panel = app->findChild<StructuralOptimizationSettingsPanel*>();
    SceneViewportWidget* view = structureView(*app);
    QWidget* variablePage = section(*panel, QStringLiteral("形状变量"));
    auto* variableTable = variablePage->findChild<QTableWidget*>();

    button(*variablePage, QStringLiteral("拾取"))->click();
    emit view->subnodePicked(p.subnodes[0]);
    check(panel->previewBodyIds() == QVector<int>({p.body}) && panel->previewSubnodeIds().isEmpty(),
          "a subnode of a rigid body picks the whole body");
    emit view->boxSelectionRequested({p.subnodes[1], p.subnodes[4], p.supports.front()}, {}, {}, {}, {}, {},
                                     Qt::NoModifier, false);
    std::cout << "  variable nodes '" << variableTable->item(0, 1)->text().toStdString() << "'\n";
    check(panel->previewBodyIds() == QVector<int>({p.body}) && panel->previewSubnodeIds() == QVector<int>({p.supports.front()})
              && variableTable->item(0, 1)->text() == QStringLiteral("1 个 + 1 刚体"),
          "a box over the body and a support node adds the body once and the node");
    button(*variablePage, QStringLiteral("清空"))->click();
    check(panel->previewBodyIds().isEmpty() && panel->previewSubnodeIds().isEmpty(), "clearing empties both lists");

    // A click on the top face, away from every subnode, picks the body under it.
    const QPointF face = view->layerProjectToScreen(QVector3D(-0.15f, 0.15f, 0.6f));
    double nearest = 1.0e9;
    for (int subnodeId : p.subnodes) {
        if (p.model.isInteractiveSubnode(subnodeId)) {
            const gt::math::Vector3& coord = p.model.findSubnode(subnodeId)->preciseLocalCoord;
            const QPointF point = view->layerProjectToScreen(QVector3D(coord(0), coord(1), coord(2)));
            nearest = std::min(nearest, std::hypot(point.x() - face.x(), point.y() - face.y()));
        }
    }
    std::cout << "  face click " << nearest << " px from the nearest subnode\n";
    check(nearest > 15.0, "the face click lands away from the subnodes");
    clickAt(view, face);
    check(panel->previewBodyIds() == QVector<int>({p.body}) && panel->previewSubnodeIds().isEmpty(),
          "clicking the body's surface picks the body");
    button(*variablePage, QStringLiteral("拾取"))->click();
    check(view->pickMode() == SceneViewportWidget::PickMode::None, "the pick ends");
    check(view->aiSpotlightActive(), "the picked body stands out");
    if (!shotsDirectory.isEmpty()) {
        view->renderToImage(view->size()).save(shotsDirectory + QStringLiteral("/structural-window-rigid-focus.png"));
    }
    qobject_cast<QDoubleSpinBox*>(variableTable->cellWidget(0, 3))->setValue(-0.4);
    qobject_cast<QDoubleSpinBox*>(variableTable->cellWidget(0, 4))->setValue(1.0);
    const auto options = panel->options();
    check(options.shapeVariables.size() == 1 && options.shapeVariables[0].terms.size() == 1
              && options.shapeVariables[0].terms[0].nodeId == p.body && options.shapeVariables[0].terms[0].subnodeId == 0,
          "the variable moves the body through a nodeId term");
    const auto restored = Storage::optionsFromJson(Storage::optionsToJson(options));
    check(restored.shapeVariables.size() == 1 && restored.shapeVariables[0].terms.size() == 1
              && restored.shapeVariables[0].terms[0].nodeId == p.body,
          "the body term is saved and read back");

    button(*app, QStringLiteral("运行"))->click();
    check(waitFor([&]() { return !app->isRunning(); }, 240000), "the platform optimization finished");
    drainEvents(200);
    monitorDialog(*app)->hide();
    QTableWidget* table = resultTable(*app);
    const double offset = table->rowCount() == 1 ? table->item(0, 3)->text().toDouble() : 0.0;
    std::cout << "  platform offset " << offset << " (optimum " << p.optimumOffset << ")\n";
    check(std::abs(offset - p.optimumOffset) < 0.05, "the platform reaches its optimum height");
    saveShot(*app, QStringLiteral("structural-window-rigid-result.png"));

    button(*app, QStringLiteral("应用到模型"))->click();
    drainEvents(200);
    const GuiModel& model = window.*stolen(WindowModel{});
    const gt::model::GeneralizedNode* before = p.model.findGeneralizedNode(p.body);
    const gt::model::GeneralizedNode* after = model.findGeneralizedNode(p.body);
    const double moved = after->subnodes[0].preciseLocalCoord(2) - before->subnodes[0].preciseLocalCoord(2);
    bool rigid = std::abs(moved - offset) < 1.0e-3;
    for (std::size_t idx = 0; idx < before->subnodes.size(); ++idx) {
        rigid = rigid
                && (after->subnodes[idx].preciseLocalCoord - before->subnodes[idx].preciseLocalCoord - Vector3(0, 0, moved))
                           .norm()
                       < 1.0e-12;
    }
    for (std::size_t idx = 0; idx < before->meshVertices.size(); ++idx) {
        rigid = rigid && (after->meshVertices[idx] - before->meshVertices[idx] - QVector3D(0, 0, moved)).length() < 1.0e-5;
    }
    check(rigid, "applying translates the body's subnodes and mesh in the project model");
    for (int strut : p.struts) {
        check(std::abs(prestress(model, strut)) < 1.0e-6, "the struts keep their zero initial strain");
    }
    closeWindow(window, app);
}

QJsonObject json(const char* text) {
    return QJsonDocument::fromJson(text).object();
}

void aiChecks(MainWindow& window, const Fixture& f) {
    const gt::ai::ToolRegistry& registry = window.*stolen(AiRegistry{});
    const gt::ai::ToolResult stress = registry.execute(
        {QStringLiteral("structure.optimize"),
         json(R"({"lineElementIds":[1],"objectives":{"maxStressRatio":{"weight":1}}})")});
    check(!stress.ok, "a stress-ratio objective is refused");

    QJsonObject parameters;
    parameters.insert(QStringLiteral("shapeVariables"),
                      QJsonArray{QJsonObject{{QStringLiteral("name"), QStringLiteral("apex")},
                                             {QStringLiteral("lowerBound"), -0.2},
                                             {QStringLiteral("upperBound"), 0.2},
                                             {QStringLiteral("terms"),
                                              QJsonArray{QJsonObject{{QStringLiteral("subnodeId"), f.apex},
                                                                     {QStringLiteral("direction"), QJsonArray{0, 0, 1}}}}}}});
    QJsonArray cables;
    for (int id : f.cables) {
        cables.push_back(id);
    }
    parameters.insert(QStringLiteral("lineElementIds"), cables);
    parameters.insert(QStringLiteral("objectives"),
                      QJsonObject{{QStringLiteral("forceUniformity"), QJsonObject{{QStringLiteral("weight"), 1.0}}}});
    parameters.insert(QStringLiteral("maxIterations"), 2);
    const GuiModel before = window.*stolen(WindowModel{});
    check((window.*stolen(OptimizationWindow{})).isNull(), "the window is closed before the AI run");
    const gt::ai::ToolResult run = registry.execute({QStringLiteral("structure.optimize"), parameters});
    std::cout << "  AI run: " << run.message.toStdString() << '\n';
    check(run.ok && run.data.value(QStringLiteral("variables")).toArray().size() == 1 + f.cables.size()
              && !run.data.value(QStringLiteral("applied")).toBool(),
          "lineElementIds without groups gives one variable per cable; nothing is applied");
    // The run went through the window as a 运行 click does; its monitor stays open afterwards.
    auto* app = qobject_cast<StructuralOptimizationWindow*>((window.*stolen(OptimizationWindow{})).data());
    check(app != nullptr && app->isVisible() && monitorDialog(*app)->isVisible(),
          "the AI run opens the window and runs there with the iteration monitor");
    check(!app->isRunning() && resultTable(*app)->rowCount() == 1 + static_cast<int>(f.cables.size())
              && toolButton(*app, QStringLiteral("优化前后对比"))->isChecked()
              && compareTitles(*app)[1]->text().contains(QStringLiteral("轴力")),
          "the window shows the AI run's result and the before/after comparison (uniformity opens on axial force)");
    saveShot(*app, QStringLiteral("structural-window-ai-run.png"));
    const GuiModel& after = window.*stolen(WindowModel{});
    check(gt::io::ProjectFileService::modelObject(before) == gt::io::ProjectFileService::modelObject(after),
          "an AI run without applyBest leaves the model unchanged");
    gt::optimization::StructuralOptimizationState state;
    check(Storage::decode(window.*stolen(OptimizationState{}), state) && state.hasResult && !state.applied
              && state.result.variables.size() == 1 + static_cast<std::size_t>(f.cables.size()),
          "the AI run is stored in the module");

    // With the window open the next run replaces its result; applyBest is 应用到模型.
    parameters.insert(QStringLiteral("applyBest"), true);
    const gt::ai::ToolResult applied = registry.execute({QStringLiteral("structure.optimize"), parameters});
    std::cout << "  AI run with applyBest: " << applied.message.toStdString() << '\n';
    check(applied.ok && applied.data.value(QStringLiteral("applied")).toBool()
              && (window.*stolen(OptimizationWindow{})).data() == app,
          "a run with the window open reuses it and applies the result");
    check(button(*app, QStringLiteral("已应用"))->isEnabled() == false, "the window marks the AI's result applied");
    check(Storage::decode(window.*stolen(OptimizationState{}), state) && state.hasResult && state.applied,
          "the applied AI run is stored in the module");
    monitorDialog(*app)->hide();
    closeWindow(window, app);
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
    QApplication::setFont(QFont(QStringLiteral("Microsoft YaHei"), 9));
    if (argc > 1) {
        shotsDirectory = QString::fromLocal8Bit(argv[1]);
    }
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-StructuralOptimizationUi"));
    QCoreApplication::setApplicationName(QStringLiteral("StructuralOptimizationUi"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    int code = 0;
    try {
        MainWindow window;
        window.resize(1600, 960);
        window.show();
        drainEvents(300);
        const Fixture f = fixture();
        window.*stolen(WindowModel{}) = f.model;
        (window.*stolen(RefreshScene{}))(true);
        drainEvents(200);
        windowChecks(window, f, settingsDirectory.filePath(QStringLiteral("optimization.cgcs")));
        aiChecks(window, f);
        rigidBodyChecks(window);
        std::cout << "StructuralOptimizationWindowTests passed " << checks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        code = 1;
    }
    // Closing the window would ask to save the modified project.
    std::_Exit(code);
}
