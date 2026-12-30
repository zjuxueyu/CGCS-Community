// Run with tests/run_solid_modeling_integration_tests.py --source tests/MembraneCuttingWorkflowTests.cpp
#include "MainWindow.h"
#include "dialogs/MembraneCuttingPatternDialog.h"
#include "io/ProjectFileService.h"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QKeyEvent>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QStandardPaths>
#include <QTableWidget>
#include <QTabWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <iostream>
#include <cstdlib>

namespace {
using namespace gt::model;
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
struct Model { using type = GuiModel MainWindow::*; friend type member(Model); };
template struct Access<Model, &MainWindow::guiModel_>;
using Cutting = MembraneCuttingPatternDialog;
struct Preview { using type = MembraneCuttingInteractivePreview Cutting::*; friend type member(Preview); };
template struct Access<Preview, &Cutting::lastInteractivePreview_>;
struct Pattern { using type = MembraneCuttingPatternResult Cutting::*; friend type member(Pattern); };
template struct Access<Pattern, &Cutting::result_>;

void require(bool ok, const char* message) {
    if (!ok) { std::cerr << "FAIL " << message << std::endl; std::_Exit(2); }
}
void escape(QWidget* target) {
    QKeyEvent key(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(target, &key);
}

void testStructuralEditing(GuiModel model, const int* rim, int center) {
    // The four-triangle fixture intentionally triggers the small-panel warning.
    QTimer dismissWarning;
    QObject::connect(&dismissWarning, &QTimer::timeout, [] {
        if (auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
            std::cout << box->text().toStdString() << std::endl;
            box->accept();
        }
    });
    dismissWarning.start(20);
    QString error;
    std::vector<int> ids;
    for (const auto& elem : model.elements()) if (isMembraneElement(elem)) ids.push_back(elem.id);
    require(model.addElement("C", {rim[0], center, rim[2]}, 1, "Cable", 100000., 0., 0., 0., &error) > 0,
            "test cable");
    for (int i : {1, 3})
        require(model.addBeamElement("B", rim[i], center, 2.e11, .01, 1.e-5, 1.e-5, 2.e-5, 7850., .3, true) > 0,
                "test beam");
    Cutting dlg(model, ids);
    auto* check = dlg.findChild<QCheckBox*>("partitionByStructure");
    auto* table = dlg.findChild<QTableWidget*>("cuttingLineTable");
    auto* remove = dlg.findChild<QPushButton*>("deleteCuttingLine");
    auto* update = dlg.findChild<QPushButton*>("regenerateCutLines");
    require(check && table && remove && update, "editable list controls");
    check->setChecked(true);
    require(table->rowCount() == 2 && !table->isHidden(), "initial cable and beam");
    table->selectRow(1);
    require(remove->isEnabled(), "structural line selectable");
    remove->click();
    update->click();
    require(table->rowCount() == 1, "update preserves a deletion");
    const auto& preview = dlg.*member(Preview{});
    const auto& host = preview.manualLines.at(0);
    require(host.structural && host.controlPoints.size() == 3, "cable control points");
    int from = 0, to = host.controlPoints[1].id;
    for (const auto& p : preview.boundaryPoints)
        if (p.xyz.isApprox(model.findSubnode(rim[1])->preciseLocalCoord)) from = p.id;
    require(from > 0 && to > 0, "boundary and cable pick");
    for (int point : {from, to})
        require(QMetaObject::invokeMethod(&dlg, "handleInteractivePointPicked", Qt::DirectConnection,
                                          Q_ARG(int, point)), "hand-drawn branch");
    dlg.findChild<QSpinBox*>("linePointCount")->setValue(13);
    update->click();
    require(table->rowCount() == 2 && !preview.manualLines.back().structural, "manual branch retained");
    Cutting restored(model, ids, dlg.savedCuttingSettings());
    require(restored.findChild<QTableWidget*>("cuttingLineTable")->rowCount() == 2, "restore both lines");
    restored.findChild<QPushButton*>("generatePattern")->click();
    require((restored.*member(Pattern{})).panels.size() == 3, "cut along cable and new branch only");
    restored.findChild<QPushButton*>("clearCuttingLines")->click();
    Cutting empty(model, ids, restored.savedCuttingSettings());
    require(empty.findChild<QTableWidget*>("cuttingLineTable")->rowCount() == 0, "retain a cleared list");
    empty.findChild<QPushButton*>("generatePattern")->click();
    require((empty.*member(Pattern{})).panels.size() == 1, "no automatic regeneration at flattening");
}

void runWorkflow(MainWindow& window, bool apply) {
    bool loads = false, reviewed = false, confirming = false;
    QTimer watch;
    QObject::connect(&watch, &QTimer::timeout, [&] {
        auto* dlg = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!dlg) return;
        if (auto* box = qobject_cast<QMessageBox*>(dlg)) {
            if (box->standardButtons().testFlag(QMessageBox::Yes)) {
                require(apply && reviewed, "no implicit confirmation before review");
                confirming = true;
                box->button(QMessageBox::Yes)->click();
            } else {
                std::cerr << box->text().toStdString() << std::endl;
                box->accept();
            }
        } else if (dlg->objectName() == "cutBackLoads" && !loads) {
            auto* list = dlg->findChild<QListWidget*>();
            require(list && list->count(), "load groups");
            for (int i = 0; i < list->count(); ++i)
                if (list->item(i)->text().contains("down")) list->item(i)->setCheckState(Qt::Checked);
            loads = true;
            dlg->accept();
        } else if (dlg->objectName() == "cutBackReview" && !reviewed) {
            auto* tabs = dlg->findChild<QTabWidget*>();
            require(tabs && tabs->count() >= 6, "comparison fields");
            reviewed = true;
            if (!apply) escape(dlg);
            else {
                auto* button = dlg->findChild<QPushButton*>("applyCutBack");
                require(button && button->isEnabled(), "explicit apply");
                // Do not nest a confirmation event loop inside this timer's timeout.
                QTimer::singleShot(0, button, &QPushButton::click);
            }
        }
    });
    watch.start(30);
    QTimer::singleShot(10, &window, [&] {
        auto* dlg = window.findChild<MembraneCuttingPatternDialog*>();
        require(dlg, "open cutting dialog");
        auto* cut = dlg->findChild<QPushButton*>("cutBackReviewButton");
        if (!apply) {
            auto* partition = dlg->findChild<QCheckBox*>("partitionByStructure");
            auto* lineMode = dlg->findChild<QComboBox*>("cuttingLineMode");
            auto* width = dlg->findChild<QDoubleSpinBox*>("cuttingStripWidth");
            auto* direction = dlg->findChild<QDoubleSpinBox*>("cuttingDirection");
            require(cut && partition && lineMode && width && direction, "structural partition controls");
            partition->setChecked(true);
            require(lineMode->isEnabled() && !width->isEnabled() && !direction->isEnabled(),
                    "structural cuts allow manual line types without automatic strips");
            QMetaObject::invokeMethod(dlg, "generatePattern", Qt::DirectConnection);
            require(cut->isEnabled(), "valid structural partition");
            partition->setChecked(false);
            require(!cut->isEnabled() && lineMode->isEnabled() && width->isEnabled() && direction->isEnabled(),
                    "leaving structural mode invalidates the previous result and restores controls");
        }
        QMetaObject::invokeMethod(dlg, "generatePattern", Qt::DirectConnection);
        require(cut && cut->isEnabled(), "enable cut-back on valid panel");
        require(dlg->findChild<QLabel*>("cuttingStatus")->isVisible(), "visible status");
        cut->click();
        require(loads && reviewed, "both stages visited");
        require(dlg->hasCutBackDraftModel() == apply, "reject discards draft");
        if (!apply) escape(dlg);
    });
    require(QMetaObject::invokeMethod(&window, "handleMembraneCuttingPattern", Qt::DirectConnection), "open workflow");
    require(confirming == apply, "only explicit apply confirms");
}
} // namespace

int main(int argc,char** argv) {
    qputenv("QT_QPA_PLATFORM","offscreen");
    QApplication app(argc,argv);
    app.setQuitOnLastWindowClosed(false);
    QCoreApplication::setOrganizationName("CGCSTest");
    QCoreApplication::setApplicationName("CutBackUiTests");
    QStandardPaths::setTestModeEnabled(true);
    QTemporaryDir dir;
    require(dir.isValid(), "test folder");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
    QTimer::singleShot(60000, [] {require(false,"workflow timeout");});
    GuiModel model;
    auto node = [&](int x, int y, bool fixed) {
        const auto id = model.addSingleNodePrecise("N", gt::math::Vector3(x,y,0));
        const auto sub = model.findGeneralizedNode(id)->subnodes.front().id;
        model.addSupportConstraint("S", sub, {true, true, fixed}, QVector3D(float(x),float(y),0));
        return sub;
    };
    const int boundary[] = {node(-1,-1,true),node(1,-1,true),node(1,1,true),node(-1,1,true)};
    const int center = node(0,0,false);
    for (int i = 0; i < 4; ++i)
        model.addMembraneElement("M", {boundary[i],boundary[(i+1)%4],center}, 0,120000.,3000.,.3,{},0.,1.2e8,.001,0.);
    model.addPointLoad("P",center,model.addLoadGroup("down"),{0,0,-120});
    testStructuralEditing(model, boundary, center);
    QString error;
    const auto path = dir.filePath("square.cgcs");
    require(gt::io::ProjectFileService::saveGuiModel(path, model, &error), "save temporary fixture");
    MainWindow window;
    require(window.loadProjectFromPath(path,&error), "load temporary fixture");
    const auto& current = window.*member(Model{});
    const auto original = gt::io::ProjectFileService::modelObject(current);
    runWorkflow(window, false);
    require(gt::io::ProjectFileService::modelObject(current) == original, "Esc leaves original model untouched");
    runWorkflow(window, true);
    require(current.findSubnode(center)->preciseLocalCoord.z() < -1.e-5, "apply solved displacement");
    require(current.elements().front().analysisType == 1, "apply elastic metric");
    require(!current.membraneCuttingSettings().isEmpty(), "persist applied settings");
    const auto applied = gt::io::ProjectFileService::modelObject(current);
    bool undone = false;
    require(QMetaObject::invokeMethod(&window, "undoModellingStep", Qt::DirectConnection,
                                      Q_RETURN_ARG(bool, undone)) && undone, "undo modelling transaction");
    require(gt::io::ProjectFileService::modelObject(current) == original, "undo restores the original model");
    bool redone = false;
    require(QMetaObject::invokeMethod(&window, "redoModellingStep", Qt::DirectConnection,
                                      Q_RETURN_ARG(bool, redone)) && redone, "redo modelling transaction");
    require(gt::io::ProjectFileService::modelObject(current) == applied, "redo restores the applied model");
    std::cout<<"PASS structural line edits, reload, clear, partition invalidation, cancel, load choice, equilibrium review, explicit apply, retained settings, undo and redo\n";
}
