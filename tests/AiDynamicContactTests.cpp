// tests/run_solid_modeling_integration_tests.py --source tests/AiDynamicContactTests.cpp
#include "MainWindow.h"
#include "SupportGuideExample.h"
#include "ai/tools/AiDynamicAnalysis.h"
#include "ai/tools/AiCableFrictionResults.h"
#include "analysis/JointDriveTasks.h"
#include "dialogs/DynamicAnalysisTaskDialog.h"
#include "dialogs/JointDriveDialog.h"
#include "io/ProjectFileService.h"
#include "templates/MotorQuadruped.h"
#include "ui/UiScale.h"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileInfo>
#include <QFontDatabase>
#include <QJsonArray>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QJsonDocument>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {
using Obj = QJsonObject;
using Arr = QJsonArray;
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
struct Registry { using type = gt::ai::ToolRegistry MainWindow::*; friend type member(Registry); };
template struct Access<Registry, &MainWindow::aiToolRegistry_>;
struct Save { using type = bool (MainWindow::*)(const QString&); friend type member(Save); };
template struct Access<Save, &MainWindow::saveProjectToPath>;
struct Route {
    using type = QStringList (MainWindow::*)(const QString&, const QStringList&) const;
    friend type member(Route);
};
template struct Access<Route, &MainWindow::aiGuidePacksForRequest>;

int passed = 0;
void check(bool ok, const char* message) {
    if (!ok) {
        std::cerr << "Failure after " << passed << " checks: " << message << std::endl;
        std::_Exit(1);
    }
    ++passed;
}

template<class Widget> Widget* find(QWidget* parent, const char* name) {
    Widget* w = parent ? parent->findChild<Widget*>(name) : nullptr;
    check(w != nullptr, name);
    return w;
}

void checkContact(const gt::analysis::AnalysisTask& task) {
    const auto& o = task.dynamicOptions;
    check(!o.considerGroundContact && task.options.includeRigidContact && o.rigidBodyContact &&
          o.rigidNodeContact && !o.excludeJointContacts, "rigid surface options");
    check(o.frictionMu == .42 && o.contactStickSlip && o.staticFrictionMu == .65 &&
          o.contactStiffness == 123456. && o.contactDampingRatio == .55, "contact law values");
    check(o.autoContactTimeStep && o.contactStepsPerPeriod == 50 && o.maxAutomaticContactSubsteps == 88,
          "contact time controls");
}

void verifyEditors(gt::io::ProjectWorkspace& project, const QString& shots) {
    auto& model = project.modellingModel;
    auto& task = project.analysisTaskState.tasks.front();
    task.dynamicOptions.contactStepsPerPeriod = 50;
    task.dynamicOptions.maxAutomaticContactSubsteps = 88;
    DynamicAnalysisTaskDialog editor;
    editor.setJointMotorModel(model);
    editor.setTask(task);
    auto* mu = find<QDoubleSpinBox>(&editor, "dynamicFriction");
    auto* steps = find<QCheckBox>(&editor, "dynamicAutoSteps");
    check(!mu->isEnabled() && !steps->isEnabled(), "contact controls without any contact");
    QTimer::singleShot(0, [&] {
        auto* dlg = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        auto* rigid = find<QCheckBox>(dlg, "rigidBodyContact");
        auto* nodes = find<QCheckBox>(dlg, "rigidNodeContact");
        check(!rigid->isChecked() && !nodes->isEnabled(), "old projects opt out");
        rigid->click();
        nodes->click();
        find<QCheckBox>(dlg, "excludeJointContacts")->setChecked(false);
        find<QDoubleSpinBox>(dlg, "contactStiffness")->setValue(123456.);
        find<QDoubleSpinBox>(dlg, "contactDampingRatio")->setValue(.55);
        find<QCheckBox>(dlg, "contactStickSlip")->click();
        check(find<QDoubleSpinBox>(dlg, "frictionRegularizationVelocity")->isEnabled(),
              "stick-slip uses velocity scale too");
        find<QDoubleSpinBox>(dlg, "contactKineticMu")->setValue(.42);
        auto* st = find<QDoubleSpinBox>(dlg, "staticFrictionMu");
        auto* ok = dlg->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok);
        st->setValue(.3);
        check(!ok->isEnabled(), "invalid static friction");
        st->setValue(0.);
        check(ok->isEnabled(), "inherit kinetic coefficient");
        st->setValue(.65);
        if (!shots.isEmpty()) dlg->grab().save(QDir(shots).filePath("contact.png"));
        ok->click();
    });
    find<QPushButton>(&editor, "contactSettings")->click();
    check(mu->isEnabled() && mu->value() == .42 && steps->isEnabled(), "enable without ground");
    steps->setChecked(true);
    task = editor.resultTask();
    checkContact(task);
    if (!shots.isEmpty()) {
        editor.show();
        QApplication::processEvents();
        editor.grab().save(QDir(shots).filePath("dynamic.png"));
        editor.hide();
    }

    QTimer::singleShot(0, [&] {
        auto* page = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        auto* rigid = find<QCheckBox>(page, "rigidBodyContact");
        auto* ground = find<QCheckBox>(page, "driveGround");
        auto* kinetic = find<QDoubleSpinBox>(page, "driveFriction");
        auto* st = find<QDoubleSpinBox>(page, "staticFrictionMu");
        auto* stick = find<QCheckBox>(page, "contactStickSlip");
        auto* velocity = find<QDoubleSpinBox>(page, "frictionRegularizationVelocity");
        auto* ok = find<QPushButton>(page, "driveAccept");
        auto* advanced = find<QPushButton>(page, "jointDynamics");
        check(rigid->isChecked() && !ground->isChecked() && kinetic->isEnabled() && stick->isChecked()
              && st->isVisible() && st->value() == .65 && kinetic->value() == .42 && velocity->isVisible()
              && find<QCheckBox>(page, "driveAutoSteps")->isEnabled(), "inline drive friction with rigid collisions");
        rigid->click();
        check(!kinetic->isEnabled() && !velocity->isEnabled(), "friction requires an active contact");
        ground->click();
        check(kinetic->isEnabled() && velocity->isEnabled(), "ground uses shared friction");
        st->setValue(.2);
        check(!ok->isEnabled() && !advanced->isEnabled(), "invalid static friction cannot leave drive page");
        st->setValue(0.);
        check(ok->isEnabled() && advanced->isEnabled(), "static coefficient may follow kinetic");
        stick->click();
        check(!st->isEnabled() && velocity->isEnabled(), "regularized Coulomb controls");
        stick->click();
        st->setValue(.65);
        rigid->click();
        ground->click();
        auto* time = find<QWidget>(page, "jointTime");
        auto* plots = find<QWidget>(page, "jointPlot")->parentWidget();
        check(!plots->findChild<QCheckBox*>() && !plots->findChild<QDoubleSpinBox*>(),
              "right column reserved for drive curves");
        auto* cableMu = find<QDoubleSpinBox>(page, "driveCableFrictionMu");
        QWidget* controls[] = {ground, rigid, kinetic, stick, st, velocity,
                               find<QCheckBox>(page, "driveCableFriction"), cableMu,
                               find<QCheckBox>(page, "driveWeight"), find<QCheckBox>(page, "driveAutoSteps"),
                               advanced, ok};
        auto bounds = [page](QWidget* w) { return QRect(w->mapTo(page, QPoint()), w->size()); };
        for (int width : {880, 1190}) {
            page->resize(width, 690);
            QApplication::processEvents(QEventLoop::AllEvents, 50);
            if (!shots.isEmpty())
                page->grab().save(QDir(shots).filePath(width == 880 ? "joint-narrow.png" : "joint.png"));
            check(page->width() == width && cableMu->width() > 60, "drive footer fits the requested width");
            QList<QRect> occupied;
            for (auto* control : controls) {
                const auto rect = bounds(control);
                check(control->isVisible() && rect.top() > bounds(time).bottom() && page->rect().contains(rect)
                      && control->parentWidget()->rect().contains(control->geometry()),
                      "drive controls fit below the timeline");
                for (const auto& other : occupied)
                    check(!rect.intersects(other), "drive controls must not overlap when wrapping");
                occupied.append(rect);
            }
            st->setValue(.2);
            QApplication::processEvents(QEventLoop::AllEvents, 50);
            if (width == 880 && !shots.isEmpty())
                page->grab().save(QDir(shots).filePath("joint-warning.png"));
            check(!ok->isEnabled() && bounds(st).top() > bounds(time).bottom() && page->rect().contains(bounds(st)),
                  "friction errors leave the coefficient editable");
            st->setValue(.65);
        }
        auto* dynamics = find<QCheckBox>(page, "driveDynamics");
        dynamics->click();
        QApplication::processEvents(QEventLoop::AllEvents, 50);
        check(!find<QCheckBox>(page, "driveAutoSteps")->isVisible() && !velocity->isEnabled()
              && bounds(ground).top() > bounds(time).bottom() && page->rect().contains(bounds(velocity)),
              "static drives retain the contact footer");
        if (!shots.isEmpty()) page->grab().save(QDir(shots).filePath("joint-static.png"));
        dynamics->click();
        ok->click();
    });
    check(gt::ui::editDynamicTask(nullptr, model, task, [](auto&) { return false; }), "accept drive editor");
    checkContact(task);
    checkContact(gt::analysis::makeJointDriveTask(5, "inherit", model, project.analysisTaskState));

    DynamicAnalysisTaskDialog advanced;
    advanced.setProperty("unifiedDriveHost", true);
    advanced.setJointMotorModel(model);
    advanced.setTask(task, true);
    advanced.show();
    QApplication::processEvents();
    check(!find<QPushButton>(&advanced, "contactSettings")->isVisible() &&
          !find<QDoubleSpinBox>(&advanced, "dynamicFriction")->isVisible() &&
          !advanced.findChild<QWidget*>("dynamicCableFrictionMu"), "no duplicate drive friction editors");
    auto* integrator = find<QComboBox>(&advanced, "dynamicIntegrator");
    auto* gamma = find<QDoubleSpinBox>(&advanced, "dynamicNewmarkGamma");
    auto* beta = find<QDoubleSpinBox>(&advanced, "dynamicNewmarkBeta");
    auto* alpha = find<QDoubleSpinBox>(&advanced, "dynamicHhtAlpha");
    auto* step = find<QDoubleSpinBox>(&advanced, "dynamicTimeStepSpin");
    auto* stride = find<QSpinBox>(&advanced, "dynamicOutputStride");
    check(gamma->isVisible() && beta->isVisible() && alpha->isVisible() && stride->isVisible() &&
          find<QDoubleSpinBox>(&advanced, "contactStiffness")->isVisible(), "solver and normal law inline");
    integrator->setCurrentIndex(integrator->findData("hht"));
    check(alpha->isEnabled() && !gamma->isEnabled() && !beta->isEnabled(), "HHT inputs");
    alpha->setValue(-.1);
    integrator->setCurrentIndex(integrator->findData("newmark"));
    check(!alpha->isEnabled() && gamma->isEnabled() && beta->isEnabled(), "Newmark inputs");
    gamma->setValue(.6);
    beta->setValue(.3025);
    step->setValue(.0005);
    check(stride->value() == 20, "inline stride follows time step");
    stride->setValue(3);
    step->setValue(.00025);
    find<QDoubleSpinBox>(&advanced, "dynamicDampingRatio")->setValue(.012);
    find<QSpinBox>(&advanced, "dynamicMaxNewton")->setValue(77);
    find<QDoubleSpinBox>(&advanced, "contactStiffness")->setValue(98765.);
    const auto updated = advanced.resultTask().dynamicOptions;
    check(updated.newmarkGamma == .6 && updated.newmarkBeta == .3025 && updated.hhtAlpha == -.1 &&
          updated.dampingRatio == .012 && updated.outputEveryNSteps == 3 && updated.maxNewtonIterations == 77 &&
          updated.contactStiffness == 98765. && updated.frictionMu == .42 && updated.staticFrictionMu == .65,
          "merged solver edits and preservation of drive friction");
    if (!shots.isEmpty()) {
        advanced.resize(980, 660);
        QApplication::processEvents();
        advanced.grab().save(QDir(shots).filePath("drive-advanced.png"));
    }
    auto statics = task;
    statics.dynamicOptions.robotDynamics["quasiStatic"] = true;
    advanced.setTask(statics);
    check(!advanced.findChild<QWidget*>("dynamicNewmarkGamma") &&
          !advanced.findChild<QWidget*>("dynamicOutputStride") &&
          advanced.findChild<QSpinBox*>("dynamicMaxNewton"), "static drive shows only applicable solver controls");
    checkContact(advanced.resultTask());
    advanced.setTask(task);
    checkContact(advanced.resultTask());
    advanced.hide();
}

void verifyMechanism() {
    gt::model::GuiModel model;
    const int base = model.addCuboidNode("base", {0,0,0}, .2, .01, .02, 1.);
    const int slider = model.addCuboidNode("slider", {0,.015f,0}, .02, .02, .02, 1.);
    const auto faceAt=[&](int id) {
        const auto* b=model.findGeneralizedNode(id);
        for(int i=0;i<int(b->meshFaces.size());++i) {
            const auto& face=b->meshFaces[i];
            if(std::abs(b->meshVertices[face[0]].y()-.005)<1.e-6 &&
               std::abs(b->meshVertices[face[1]].y()-.005)<1.e-6 &&
               std::abs(b->meshVertices[face[2]].y()-.005)<1.e-6) return i;
        }
        return -1;
    };
    auto anchor = [&](float x, float y) {
        const int id = model.addSingleNode("anchor", {x,y,0});
        return model.findGeneralizedNode(id)->subnodes.front().id;
    };
    const std::vector<int> nodes{anchor(-.1f,0),anchor(0,.1f),anchor(.1f,0)};
    int cable = model.addElement("pulley", nodes, 1, "Cable", 1000., .27);
    check(cable > 0, "three-site cable");
    const Obj pair{{"masterBody",base},{"slaveBody",slider},{"stiffness",1.e7},{"mu",.1},{"dampingRatio",.2},
                   {"contactMethod","augmented_lagrangian"},
                   {"pick",Obj{{"master",faceAt(base)},{"slave",faceAt(slider)},{"mode","surface"}}}};
    const Obj pulley{{"elementId",cable},{"radius",.012},{"side",1}};
    Obj input{{"analysisType","impact"},{"startFromCurrentState",true},{"timeStep",.001},{"totalTime",.01},
              {"velocityImpacts",Arr{Obj{{"nodeId",slider},{"speed",.1},{"direction",Arr{1,0,0}}}}},
              {"surfaceContacts",Arr{pair}},{"pulleys",Arr{pulley}}};
    // Use the model tools on selected geometry, then edit the same pair by reference.
    {
        QTemporaryDir dir;
        const auto file=dir.filePath("methods.cgcs");
        gt::io::ProjectWorkspace ws;
        ws.modellingModel=model;
        QString error;
        check(gt::io::ProjectFileService::saveProjectWorkspace(file,ws,&error),"save model for AI contact edits");
        MainWindow window;
        check(window.loadProjectFromPath(file,&error),"open model for AI contact edits");
        auto& tools=window.*member(Registry{});
        auto apply=[&](const Obj& row){
            return tools.execute({"model.set_contacts",{{"surfaceContacts",Arr{row}}}});
        };
        const auto get=[&]{
            return tools.execute({"model.read_contacts",{}}).data["surfaceContacts"].toArray().first().toObject();
        };
        const auto policy=[&](const Obj& update) {
            return tools.execute({"model.set_contacts",update});
        };
        const auto readModel=[&]{return tools.execute({"model.read_contacts",{}}).data;};
        const auto initial=readModel();
        check(initial["unifiedContact"]==false && !initial.contains("contactRestitution"),
              "AI reports disabled mode and automatic restitution by default");
        check(policy({{"unifiedContact",true},{"contactRestitution",0.}}).ok &&
              readModel()["contactRestitution"]==0.,"AI accepts fully inelastic contact");
        check(apply(pair).ok,"AI creates an augmented model pair");
        const auto before=get();
        check(before["contactMethod"]=="augmented_lagrangian" && before.contains("pick"),
              "AI reads selected geometry with method");
        check(!apply({{"existingPair",1},{"contactMethod","invalid"}}).ok && get()==before,
              "AI rejects invalid model contact method atomically");
        auto expected=before;
        expected["contactMethod"]="penalty";
        check(apply({{"existingPair",1},{"contactMethod","penalty"}}).ok && get()==expected,
              "AI restores penalty without changing selected faces");
        const auto current=readModel();
        check(current["unifiedContact"]==true && current["contactRestitution"]==0.,
              "pair edits preserve model-only dynamics policy");
        for (const auto& bad:std::vector<Obj>{
                {{"unifiedContact",1}},{{"unifiedContact","true"}},{{"contactRestitution",-.01}},
                {{"contactRestitution",1.01}},{{"contactRestitution","0.3"}},{{"contactRestitution",false}},
                {{"clearContactRestitution",1}},{{"clearContactRestitution",true},{"contactRestitution",.4}}}) {
            check(!policy(bad).ok && readModel()==current,"invalid model policy does not mutate contacts");
        }
        check(policy({{"contactRestitution",1.}}).ok && policy({{"unifiedContact",false}}).ok &&
              readModel()["contactRestitution"]==1. && get()==expected,"AI retains e=1 with the mode off");
        check(policy({{"clearContactRestitution",true}}).ok && !readModel().contains("contactRestitution") &&
              get()==expected,"AI restores damping-derived restitution without deleting pairs");
        check(policy({{"unifiedContact",true},{"contactRestitution",.35}}).ok &&
              apply(before).ok && (window.*member(Save{}))(file),"save model with restored augmented pair");
        gt::io::ProjectWorkspace reloaded;
        check(gt::io::ProjectFileService::loadProjectWorkspace(file,reloaded,&error) &&
              reloaded.modellingModel.modelContactOptions()["surfaceContacts"].toArray().first().toObject()["contactMethod"]=="augmented_lagrangian",
              "model contact method survives project reload");
        const auto& settings=reloaded.modellingModel.modelContactOptions();
        check(settings.value("unifiedContact")==true && settings.value("contactRestitution")==.35,
              "model-level contact policy survives project reload");

        check(policy({{"pulleys",Arr{pulley}}}).ok,"finite sheave in the model");
        const Obj inlet{{"elementId",cable},{"endDelta",-.002}};
        const Obj timing{{"enabled",true},{"duration",.1},{"timeStep",.001},{"frictionMu",.24}};
        const auto line = tools.execute({"analysis.create_driven_task",{
            {"drivenElementRanges",Arr{inlet}},{"dynamicDrive",timing},
            {"frictionMode","enabled"},{"globalFrictionMu",.15}}});
        check(line.ok && line.data["frictionMode"]=="enabled" && line.data["globalFrictionMu"]==.15 &&
              line.data["drivenElementRanges"].toArray().first().toObject()["segmentIndex"]==1 &&
              line.data["dynamicDrive"].toObject()["frictionMu"]==.24,
              "inlet alias and independent cable/surface coefficients with timed drive and sheave");
        const Obj which{{"taskId",line.data["taskId"]}};
        auto change = [&](const Arr& ranges){
            return tools.execute({"analysis.update_driven_task",{
                {"taskId",line.data["taskId"]},{"drivenElementRanges",ranges}}});
        };
        auto command = inlet;
        command["segmentIndex"]=1;
        check(!change({inlet,command}).ok,"duplicate inlet after normalising zero and one");
        command["segmentIndex"]=3;
        check(!change({command}).ok,"reject invalid segment index");
        command["segmentIndex"]=2;
        check(change({command}).ok,"change to second span");
        auto readLine=tools.execute({"analysis.get_driven_task",which});
        check(readLine.data["globalFrictionMu"]==.15 &&
              readLine.data["drivenElementRanges"].toArray().first().toObject()["segmentIndex"]==2,
              "inlet changes preserve friction");
        auto impact=input;
        impact.remove("pulleys");impact.remove("surfaceContacts");
        impact["considerCableFriction"]=true;
        impact["cableFrictionMu"]=.12;
        const auto made=tools.execute({"analysis.create_dynamic_task",impact});
        check(made.ok && made.data["considerCableFriction"]==true && made.data["cableFrictionMu"]==.12,
              "impact supports sliding friction and inherited surface/pulley settings");
        check(tools.execute({"analysis.update_contact_settings",{
             {"taskId",made.data["taskId"]},{"cableFrictionMu",.23}}}).ok,"edit impact sliding friction");
        auto savedFriction=tools.execute({"analysis.read_contact_settings",{{"taskId",made.data["taskId"]}}});
        check(savedFriction.data["cableFrictionMu"]==.23 && savedFriction.data["effectivePulleyCount"]==1 &&
              savedFriction.data["effectiveSurfaceContactCount"]==1,
              "read impact sliding friction independent of selected contact pair");
    }
    auto task = gt::analysis::makeDynamicTask(7,"custom");
    check(gt::ai::dynamic::configure(input,model,nullptr,task).isEmpty() && !task.dynamicOptions.rigidBodyContact,
          "picked faces do not enable unrelated automatic collisions");
    task.dynamicOptions.robotDynamics["privateFixtureData"] = Obj{{"mode","private"}};
    const Obj args{{"taskId",7}};
    const auto read = gt::ai::drives::read(args,model,&task);
    const auto rows=read.data["surfaceContacts"].toArray();
    check(read.ok && read.data["pulleys"].toArray()==Arr{pulley} && rows.size()==1,
          "read complete face pairs of a non-driven task");
    const auto row=rows.first().toObject();
    const auto saved = task.dynamicOptions.robotDynamics;
    check(row["masterBody"]==base && row["slaveBody"]==slider && !row.contains("surfacePair") &&
          row["pick"].toObject()["mode"]=="surface" && row["dampingRatio"]==.2 &&
          row["contactMethod"]=="augmented_lagrangian" &&
          saved["surfaceContacts"].toArray().first().toObject().contains("surfacePair"),
          "return editable picks without tessellation data");
    check(gt::ai::drives::configure({{"taskId",7},{"surfaceContacts",rows}},model,{},task,true).isEmpty() &&
          task.dynamicOptions.robotDynamics==saved,"picked surfaces round-trip without changing geometry");
    for(const auto& invalid:std::vector<Obj>{
        Obj{{"masterBody",base},{"slaveBody",slider}},
        Obj{{"existingPair",0}},Obj{{"existingPair",2}},
        Obj{{"existingPair",1},{"contactMethod",true}},Obj{{"existingPair",1},{"contactMethod","other"}},
        Obj{{"existingPair",1},{"masterBody",slider}},
        Obj{{"existingPair",1},{"pick",pair["pick"]}},
        Obj{{"existingPair",1},{"surfacePair",Obj{}}},
        Obj{{"masterBody",base},{"slaveBody",slider},{"pick",Obj{{"master",0},{"slave",0},{"mode","invalid"}}}}}) {
        check(!gt::ai::drives::configure({{"taskId",7},{"surfaceContacts",Arr{invalid}}},model,{},task,true).isEmpty() &&
              task.dynamicOptions.robotDynamics==saved,"invalid or ambiguous face reference rejected atomically");
    }
    auto bad = pulley;
    bad["radius"] = .5;
    check(!gt::ai::drives::configure({{"taskId",7},{"pulleys",Arr{bad}}},model,{},task,true).isEmpty() &&
          task.dynamicOptions.robotDynamics == saved,"invalid pulley rejected atomically");
    check(!gt::ai::drives::configure({{"taskId",7},{"privateFixtureData",Obj{}}},model,{},task,true).isEmpty(),
          "private metadata is not writable");
    check(gt::ai::drives::configure({{"taskId",7},{"surfaceContacts",Arr{}}},model,{},task,true).isEmpty() &&
          !task.dynamicOptions.robotDynamics.contains("surfaceContacts") &&
          task.dynamicOptions.robotDynamics.value("pulleys")==saved.value("pulleys"),"selective mechanism edit");

    check(gt::ai::drives::configure({{"taskId",7},{"surfaceContacts",rows}},model,{},task,true).isEmpty(),
          "restore selected faces before opening the task editor");
    DynamicAnalysisTaskDialog editor;
    editor.setJointMotorModel(model);
    editor.setTask(task);
    QTimer::singleShot(0,[&] {
        auto* dlg = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        auto* text = find<QPlainTextEdit>(dlg,"advancedDynamicsJson");
        auto publicData = QJsonDocument::fromJson(text->toPlainText().toUtf8()).object();
        check(!publicData.contains("privateFixtureData") && !publicData.contains("surfaceContacts") &&
              publicData["pulleys"]==saved["pulleys"],"advanced JSON omits contact geometry and private metadata");
        dlg->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->click();
    });
    find<QPushButton>(&editor,"editLegacyDynamics")->click();
    check(editor.resultTask().dynamicOptions.robotDynamics == saved,"private metadata and public data round trip");
}

void verifySupportSurfaces(const QString& path) {
    gt::io::ProjectWorkspace project;
    const auto task=makeGuideTask(project.modellingModel,101);
    project.analysisTaskState.tasks.append(task);
    QString error;
    check(gt::io::ProjectFileService::saveProjectWorkspace(path,project,&error),"save support drive");
    MainWindow window;
    check(window.loadProjectFromPath(path,&error),"load support drive");
    auto& tools=window.*member(Registry{});
    const Obj request{{"taskId",task.id}};
    auto get=[&] {return tools.execute({"analysis.get_driven_task",request});};
    auto first=get();
    check(first.ok && first.data["driverMode"]=="support" && first.data["returnToStart"]==true,
          "read support schedule through generic drive API");
    const auto contact=first.data["contactOptions"].toObject();
    const auto pairs=contact["surfaceContacts"].toArray();
    check(pairs.size()==4 && pairs.first().toObject()["existingPair"]==1 &&
          pairs.last().toObject()["existingPair"]==4 &&
          !pairs.first().toObject().contains("surfacePair"),"geometry without picks gets stable one-based references");
    check(contact["pulleys"]==task.drivenOptions.contactOptions["pulleys"],"oriented pulley survives reopen");
    const auto update=[&](const Obj& options) {
        return tools.execute({"analysis.update_driven_task",{{"taskId",task.id},{"contactOptions",options}}});
    };
    check(update(contact).ok && get().data["contactOptions"]==contact,"all face references round trip");
    auto wrong=contact;
    wrong["surfaceContacts"]=Arr{Obj{{"existingPair",5}}};
    check(!update(wrong).ok && get().data["contactOptions"]==contact,"out-of-range reference preserves task");
    auto patch=contact;
    auto edited=pairs;
    auto firstRow=pairs.first().toObject();
    check(firstRow["contactMethod"]=="penalty","legacy pair reports default method");
    firstRow["contactMethod"]="augmented_lagrangian";
    firstRow["mu"]=.043;
    edited[0]=firstRow;
    patch["surfaceContacts"]=edited;
    check(update(patch).ok && get().data["contactOptions"]==patch,"update one face coefficient");
    check(update(contact).ok && get().data["contactOptions"]==contact,"restore coefficient and keep full mesh");
    check(tools.execute({"analysis.update_driven_task",{{"taskId",task.id},{"returnToStart",false}}}).ok,
          "change direction schedule");
    auto updated=get();
    check(updated.ok && updated.data["returnToStart"]==false && updated.data["contactOptions"]==contact,
          "unrelated options preserve complete contact settings");
    const Obj defaults{{"enabled",false},{"duration",1.},{"timeStep",.001},{"autoContactTimeStep",true},
                       {"outputEveryNSteps",1},{"massDamping",0.},{"frictionMu",0.},{"smooth",true}};
    check(first.data["dynamicDrive"]==defaults,"legacy driven project defaults to quasi-static");
    const auto change=[&](const Obj& patch) {
        return tools.execute({"analysis.update_driven_task",{{"taskId",task.id},{"dynamicDrive",patch}}});
    };
    check(change({{"enabled",true},{"duration",.5},{"massDamping",.15},{"frictionMu",.48}}).ok,
          "enable inertia with four face pairs and a pulley");
    check(change({{"autoContactTimeStep",false}}).ok,"disable automatic contact substeps");
    check(change({{"timeStep",.002},{"smooth",false},{"outputEveryNSteps",3}}).ok,
          "patch time step without replacing other dynamics settings");
    Obj expected{{"enabled",true},{"duration",.5},{"timeStep",.002},{"autoContactTimeStep",false},
                 {"outputEveryNSteps",3},{"massDamping",.15},{"frictionMu",.48},{"smooth",false}};
    check(get().data["dynamicDrive"]==expected && get().data["contactOptions"]==contact,
          "partial edits preserve face pairs and other time fields");
    for (const Obj& bad : std::vector<Obj>{
            {{"enabled",1}}, {{"smooth","bad"}}, {{"duration",0}}, {{"timeStep",-.1}},
            {{"autoContactTimeStep",0}}, {{"autoContactTimeStep","false"}},
            {{"frictionMu",-.001}}, {{"frictionMu",10.1}}, {{"frictionMu","invalid"}}, {{"frictionMu",true}},
            {{"timeStep",1.}}, {{"outputEveryNSteps",0}}, {{"outputEveryNSteps",1.4}},
            {{"massDamping",-.01}}, {{"massDamping","invalid"}}, {{"unknown",1.}},
            {{"timeStep",.0000001}}, {{"timeStep",.000001},{"outputEveryNSteps",1}}}) {
        check(!change(bad).ok && get().data["dynamicDrive"]==expected,
              "invalid time parameters rejected atomically");
    }
    // Driven tools normalize numeric strings in number-valued schema fields.
    expected["frictionMu"]=.5;
    check(change({{"frictionMu","0.5"}}).ok && get().data["dynamicDrive"]==expected,
          "normalize numeric contact friction strings without changing the remaining timeline");
    check(change({{"enabled",false}}).ok,"disable inertia");
    expected["enabled"]=false;
    check(get().data["dynamicDrive"]==expected,"turning off dynamics keeps duration and damping");
    expected["autoContactTimeStep"]=true;
    check(change({{"autoContactTimeStep",true}}).ok && get().data["dynamicDrive"]==expected,
          "restore automatic contact substeps independently of inertia");
    check(update(patch).ok && (window.*member(Save{}))(path),"save mixed contact methods on a drive");
    gt::io::ProjectWorkspace reopened;
    check(gt::io::ProjectFileService::loadProjectWorkspace(path,reopened,&error),"reload mixed contact methods");
    const auto saved=reopened.analysisTaskState.tasks.first().drivenOptions.contactOptions["surfaceContacts"].toArray();
    check(saved.size()==4 && saved.first().toObject()["contactMethod"]=="augmented_lagrangian" &&
          saved.last().toObject()["contactMethod"]=="penalty" &&
          saved.first().toObject()["surfacePair"]==task.drivenOptions.contactOptions["surfaceContacts"].toArray().first().toObject()["surfacePair"],
          "save and reopen keep contact geometry and per-pair methods");
}

void verifySlidingHistory() {
    auto task = gt::analysis::makeDrivenSimulationTask(5, "timed");
    task.hasResult = true;
    for (int j=0;j<2;++j) {
        auto& frame=task.drivenResult.steps.emplace_back();
        frame.time=j*.2;
        for(int k=1;k<=2;++k) {
            auto& c=frame.frictionContacts.emplace_back();
            c.elementId=11; c.contactIndex=k; c.subnodeId=10+k;
            c.leftForce=5.+k; c.rightForce=6.+k; c.wrapAngle=.25;
            c.state=j?"slip_forward":"stick"; c.slip=j*.01;
            c.dissipatedEnergy=(j+1)*k*.125;
        }
    }
    const auto read=[&](Obj p) {
        p["taskId"]=5;
        return gt::ai::sliding::read(p,&task);
    };
    auto end=read({{"limit",1}});
    check(end.ok && end.data["sumDissipatedEnergy"]==.75 && end.data["nextOffset"]==1 &&
          end.data["frame"]==2 && end.data["total"]==2,"single-frame energy independent of page size");
    auto hist=read({{"elementId",11},{"contactIndex",2}});
    check(hist.ok && hist.data["records"].toArray().size()==2 && hist.data["finalDissipatedEnergy"]==.5,
          "history does not sum cumulative samples");
    auto last=hist.data["records"].toArray().last().toObject();
    check(last["time"]==.2 && last["leftForce"]==7. && last["rightForce"]==8. &&
          last["state"]=="slip_forward" && last["wrapAngle"]==.25 && last["slip"]==.01,
          "saved loading direction and segment tensions");
    check(!read({{"contactIndex",1}}).ok && !read({{"offset",2}}).ok && !read({{"frame",0}}).ok,
          "invalid filters and page rejected");
    task.typeKey="dynamic";
    task.staticResult.responseXAxisValues={.125};
    auto& old=task.staticResult.frictionSteps.emplace_back().contacts.emplace_back();
    old.elementId=3;old.contactIndex=1;
    auto loaded=read({});
    check(loaded.ok && loaded.data["sumDissipatedEnergy"].isNull() &&
          loaded.data["records"].toArray().first().toObject()["time"]==.125,
          "persisted dynamic friction history without energy remains readable");
    task.typeKey="static";old.dissipatedEnergy=.8;
    check(read({}).data["sumDissipatedEnergy"]==.8,"static contact energy");
}

void verifyTimedDrive(const QString& path) {
    gt::io::ProjectWorkspace project;
    auto& model=project.modellingModel;
    model.addSingleNode("anchor",{},1.);
    model.addSingleNode("tip",{1,0,0},1.);
    const int drive=model.addSupportConstraint("X support",1,{true,true,true},{});
    model.addSupportConstraint("slider",2,{false,true,true},{1,0,0});
    check(model.addElement("Cable",1,2,1,"Cable",1000.,1.)>0,"dynamic cable");
    QString error;
    check(gt::io::ProjectFileService::saveProjectWorkspace(path,project,&error),"save dynamic drive model");
    MainWindow window;
    check(window.loadProjectFromPath(path,&error),"load dynamic drive model");
    auto& tools=window.*member(Registry{});
    const Obj timing{{"enabled",true},{"duration",.01},{"timeStep",.002},{"autoContactTimeStep",false},
                     {"outputEveryNSteps",2},{"massDamping",.1},{"frictionMu",.23},{"smooth",true}};
    const Obj range{{"constraintId",drive},{"displacement",Arr{-.01,0.,0.}}};
    const Obj args{{"driverMode","support"},{"returnToStart",true},{"drivenSupportRanges",Arr{range}},
                   {"dynamicDrive",timing},{"stepCount",5}};
    auto invalid=args;
    invalid["frictionMode"]="enabled";
    check(!tools.execute({"analysis.create_driven_task",invalid}).ok,"slip requires a continuous cable");
    const auto created=tools.execute({"analysis.create_driven_task",args});
    if(!created.ok || created.data["dynamicDrive"]!=timing) std::cerr
        << created.message.toStdString()<<" "<<QJsonDocument(created.data).toJson(QJsonDocument::Compact).left(1500).toStdString()<<std::endl;
    check(created.ok && created.data["dynamicDrive"]==timing,"create timed support task");
    const Obj query{{"taskId",created.data["taskId"]}};
    const auto solved=tools.execute({"analysis.run_task",query});
    if(!solved.ok) std::cerr<<solved.message.toStdString()<<std::endl;
    check(solved.ok,"run timed support task");
    const auto steps=tools.execute({"post.read_result_steps",query});
    const auto history=steps.data["steps"].toArray();
    check(steps.ok && !history.empty() && history.first().toObject()["time"]==0. &&
          history.last().toObject()["kineticEnergy"].isDouble(),"AI reports seconds and joules");
    auto bad=query;
    bad["dynamicDrive"]=Obj{{"duration",-1.}};
    check(!tools.execute({"analysis.update_driven_task",bad}).ok &&
          tools.execute({"analysis.get_driven_task",query}).data["hasResult"]==true,
          "invalid edit preserves solved frames");
    check((window.*member(Save{}))(path),"save dynamic drive results");
    gt::io::ProjectWorkspace loaded;
    check(gt::io::ProjectFileService::loadProjectWorkspace(path,loaded,&error) &&
          loaded.analysisTaskState.tasks.size()==1,"reload dynamic drive results");
    const auto& saved=loaded.analysisTaskState.tasks.front();
    check(saved.drivenOptions.dynamicDrive==timing && saved.drivenOptions.returnToStart,
          "preserve time settings and return path");
    const auto& frames=saved.drivenResult.steps;
    check(frames.size()==size_t(history.size()) && frames.front().time==0. && std::abs(frames.back().time-.02)<1.e-12,
          "time stamps include both endpoints");
    bool hasTurnaround=false, hasEnergy=false;
    double last=-1.;
    for(const auto& frame:frames) {
        const auto stored=history.at(frame.index-1).toObject();
        check(std::abs(stored["time"].toDouble()-frame.time)<1.e-12 &&
              std::abs(stored["kineticEnergy"].toDouble()-frame.kineticEnergy)<1.e-12,
              "saved and reported time step agree");
        check(frame.time>last && std::isfinite(frame.kineticEnergy) && frame.kineticEnergy>=0.,
              "valid time and kinetic energy");
        last=frame.time;
        hasTurnaround|=std::abs(frame.time-.01)<1.e-12;
        hasEnergy|=frame.kineticEnergy>0.;
    }
    check(hasTurnaround && hasEnergy,"saved turning instant and nonzero energy");
}

void verifyTools(MainWindow& window, const QString& path) {
    QString error;
    check(window.loadProjectFromPath(path, &error), "load contact project");
    const auto packs = (window.*member(Route{}))("打开刚体碰撞和静动摩擦", {});
    check(packs.contains("joint_drives") && packs.contains("static_analysis"), "contact help routing");
    const auto cableHelp=(window.*member(Route{}))("读取连续索的滑移和摩擦耗能", {});
    check(cableHelp.contains("driven_simulation") && cableHelp.contains("result_reading"), "sliding cable help routing");
    check((window.*member(Route{}))("把第二对切换成增广拉格朗日法",{}).contains("joint_drives"),
          "route method-only requests to contact guidance");
    check((window.*member(Route{}))("把恢复系数设为 0.25",{}).contains("joint_drives"),
          "route restitution requests to contact guidance");
    auto& registry = window.*member(Registry{});
    auto call = [&](const QString& name, const Obj& args, bool success = true) {
        const auto reply = registry.execute({name, args});
        if (reply.ok != success) std::cerr << reply.message.toStdString() << std::endl;
        check(reply.ok == success, name.toStdString().c_str());
        return reply.data;
    };
    const QString edit = "analysis.update_drives", read = "analysis.read_drives",
                  create = "analysis.create_dynamic_task";
    auto existing = call(read, {{"taskId", 1}});
    check(existing["contactStickSlip"].toBool() && existing["staticFrictionMu"] == .65 &&
          existing["rigidNodeContact"].toBool() && !existing["considerGroundContact"].toBool(),
          "AI receives saved contacts");
    call(edit, {{"taskId", 1}, {"staticFrictionMu", .1}}, false);
    call(edit, {{"taskId", 1}, {"contactStiffness", 0}}, false);
    call(edit, {{"taskId", 1}, {"contactDampingRatio", 5.1}}, false);
    call(edit, {{"taskId", 1}, {"rigidBodyContact", false}, {"rigidNodeContact", true}}, false);
    check(call(read, {{"taskId", 1}})["contactStiffness"] == 123456., "invalid edit is atomic");
    call(edit, {{"taskId", 1}, {"contactStiffness", 87654.}, {"staticFrictionMu", 0.}});
    auto changed = call(read, {{"taskId", 1}});
    check(changed["contactStiffness"] == 87654. && changed["staticFrictionMu"] == 0. &&
          changed["frictionMu"] == .42 && changed["rigidBodyContact"].toBool(), "partial contact edit");
    Obj impact{{"analysisType", "impact"}, {"startFromCurrentState", true}, {"timeStep", .001}, {"totalTime", .01},
               {"velocityImpacts", Arr{Obj{{"nodeId", 1}, {"direction", Arr{0, 0, -1}}, {"speed", .1}}}},
               {"rigidBodyContact", true}, {"frictionMu", .3}, {"contactStickSlip", true},
               {"staticFrictionMu", .4}, {"autoContactTimeStep", true}, {"contactStepsPerPeriod", 60}};
    auto created = call(create, impact);
    check(created["rigidBodyContact"].toBool() && created["staticFrictionMu"] == .4 &&
          created["contactStepsPerPeriod"] == 60, "impact task supports the same contact options");
    call(edit, {{"taskId", 1}, {"rigidBodyContact", false}});
    auto off = call(read, {{"taskId", 1}});
    check(!off["rigidNodeContact"].toBool() && off["frictionMu"] == 0., "disable last contact source");
    call(edit, {{"taskId", 1}, {"frictionMu", .2}}, false);

    const QString readContact = "analysis.read_contact_settings", setContact = "analysis.update_contact_settings";
    const int impactId = created["taskId"].toInt();
    check(impactId > 1 && call(readContact, {{"taskId", impactId}})["frictionMu"] == .3, "impact contact query");
    call(setContact, {{"taskId", impactId}, {"considerGroundContact", true}}, false);
    call(setContact, {{"taskId", impactId}, {"frictionMu", .5}}, false);
    call(setContact, {{"taskId", impactId}, {"contactStepsPerPeriod", 10.5}}, false);
    call(setContact, {{"taskId", impactId}, {"totalTime", .4}}, false);
    call(setContact, {{"taskId", impactId}, {"contactStiffness", 1.e16}}, false);
    const auto ground = call("ground.get", {});
    call("ground.set", {{"enabled", true}, {"smoothWidth", 0.}}, false);
    check(call("ground.get", {}) == ground, "invalid ground mutation is atomic");
    const Obj plane{{"enabled", true}, {"stiffness", 200000.}, {"groundZ", -.5}, {"activationDistance", .001},
                    {"smoothWidth", .002}, {"dampingRatio", .55}, {"planeSize", 20.}};
    call("ground.set", plane);
    check(call("ground.get", {}) == plane, "ground settings round trip");
    const Obj patch{{"taskId", impactId}, {"considerGroundContact", true}, {"rigidNodeContact", true},
                    {"excludeJointContacts", false}, {"frictionRegularizationVelocity", .002},
                    {"maxAutomaticContactSubsteps", 400}};
    check(call(setContact, patch)["changed"].toBool(), "edit impact contact options");
    check(!call(setContact, patch)["changed"].toBool(), "no-op edits do not invalidate results");
    const auto impactContact = call(readContact, {{"taskId", impactId}});
    check(impactContact["frictionMu"] == .3 && impactContact["rigidNodeContact"].toBool() &&
          impactContact["considerGroundContact"].toBool() && !impactContact["excludeJointContacts"].toBool() &&
          impactContact["maxAutomaticContactSubsteps"] == 400 && impactContact["contactStepsPerPeriod"] == 60 &&
          impactContact["frictionRegularizationVelocity"] == .002, "partial patch preserves all other settings");
    call(setContact, {{"taskId", 1}, {"rigidBodyContact", true}, {"frictionMu", .25}});
    check(call(read, {{"taskId", 1}})["frictionMu"] == .25, "drive and contact tools share settings");

    const auto nodes = call("query.model_items", {{"itemTypes", Arr{"subnodes"}}})["subnodes"].toArray();
    check(nodes.size() >= 2, "available endpoints");
    const Arr pair{nodes[0].toObject()["id"], nodes[1].toObject()["id"]};
    const Obj law{{"mode", "repulsion"}, {"distance", .1}, {"stiffness", 30000.}, {"smoothWidth", .002},
                  {"activationDistance", -.003}, {"dampingRatio", .1}};
    const Obj contact{{"subnodeIds", pair}, {"contact", law}};
    const auto elementCount = [&] {
        return call("query.model_items", {{"itemTypes", Arr{"elements"}}})["elements"].toArray().size();
    };
    const auto before = elementCount();
    call("model.create_line_elements", {{"elements", Arr{contact, Obj{{"subnodeIds", pair}, {"contact", Obj{{"mode", "bad"}}}}}}}, false);
    check(before == elementCount(), "invalid point contact batch is atomic");
    const auto made = call("model.create_line_elements", {{"elements", Arr{contact}}})["created"].toArray();
    check(made.size() == 1, "created point contact");
    const Arr lineIds{made[0].toObject()["id"]};
    const auto contactLaw = [&] {
        const auto items = call("query.model_items", {{"itemTypes", Arr{"elements"}}, {"lineElementIds", lineIds}});
        return items["elements"].toArray().first().toObject()["contact"].toObject();
    };
    check(contactLaw() == law, "point contact round trip");
    call("model.update_line_elements", {{"lineElementIds", lineIds}, {"contact", Obj{{"dampingRatio", -1.}}}}, false);
    check(contactLaw() == law, "invalid update preserves point contact");
    call("model.update_line_elements", {{"lineElementIds", lineIds}, {"contact", Obj{{"mode", "adhesion"}}}});
    auto adhesive = law;
    adhesive["mode"] = "adhesion";
    check(contactLaw() == adhesive, "partial point contact edit");
}
} // namespace

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    QTemporaryDir temp;
    QCoreApplication::setOrganizationName("CGCS-Contact");
    QCoreApplication::setApplicationName("AiDynamicContactTests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, temp.path());
    app.setStyle("Fusion");
    auto palette = app.palette();
    palette.setColor(QPalette::Window, QColor("#1e242b"));
    palette.setColor(QPalette::WindowText, QColor("#d5dde5"));
    palette.setColor(QPalette::Text, QColor("#c9d3dc"));
    palette.setColor(QPalette::Base, QColor("#1c2127"));
    palette.setColor(QPalette::AlternateBase, QColor("#20262d"));
    palette.setColor(QPalette::Button, QColor("#262d35"));
    palette.setColor(QPalette::ButtonText, QColor("#d5dde5"));
    palette.setColor(QPalette::Highlight, QColor("#2f6fed"));
    app.setPalette(palette);
    gt::ui::UiScale::instance().initialize(app.primaryScreen());
    app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());
    const auto font = QFontDatabase::addApplicationFont("C:/Windows/Fonts/msyh.ttc");
    const auto families = QFontDatabase::applicationFontFamilies(font);
    if (!families.isEmpty()) app.setFont(QFont(families.front(), 10));
    QTimer guard;
    QObject::connect(&guard, &QTimer::timeout, [] {
        if (auto* msg = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
            std::cerr << msg->text().toStdString() << std::endl;
            std::_Exit(2);
        }
    });
    guard.start(100);
    const auto shots = argc > 1 ? QString::fromLocal8Bit(argv[1]) : QString{};
    if (!shots.isEmpty()) QDir().mkpath(shots);
    auto project = gt::templates::makeIdealQuadruped();
    {
        gt::io::ProjectWorkspace legacy;
        const auto file = QFileInfo(QString::fromUtf8(__FILE__)).dir().filePath("../tools/robotics/Jump.cgcs");
        check(gt::io::ProjectFileService::loadProjectWorkspace(file, legacy) &&
              !legacy.analysisTaskState.tasks.empty(), "load pre-contact project");
        const auto& o = legacy.analysisTaskState.tasks.front().dynamicOptions;
        check(!o.rigidBodyContact && !o.rigidNodeContact && o.excludeJointContacts &&
              !o.contactStickSlip && o.staticFrictionMu == 0. && o.contactDampingRatio == .45 &&
              o.contactStiffness == 1.e5, "legacy defaults");
    }
    auto& model = project.modellingModel;
    auto ground = model.groundContactOptions();
    ground.enabled = false;
    model.setGroundContactOptions(ground, false);
    auto& first = project.analysisTaskState.tasks.front();
    first.options.considerGroundContact = first.dynamicOptions.considerGroundContact = false;
    first.dynamicOptions.frictionMu = 0.;
    verifyEditors(project, shots);
    verifySlidingHistory();
    verifyMechanism();
    verifySupportSurfaces(temp.filePath("support.cgcs"));
    verifyTimedDrive(temp.filePath("timed.cgcs"));
    const auto path = temp.filePath("contacts.cgcs");
    QString error;
    check(gt::io::ProjectFileService::saveProjectWorkspace(path, project, &error), "save contact project");
    gt::io::ProjectWorkspace loaded;
    check(gt::io::ProjectFileService::loadProjectWorkspace(path, loaded, &error), "reload contact project");
    checkContact(loaded.analysisTaskState.tasks.front());
    MainWindow window;
    verifyTools(window, path);

    const auto& bodies = model.generalizedNodes();
    check(model.addContactElement("pair", bodies.front().subnodes.front().id, bodies.back().subnodes.front().id,
                                  1.e5, .005, .01, .001, .2) > 0, "repulsive pair");
    DynamicAnalysisTaskDialog pair;
    pair.setJointMotorModel(model);
    auto onlyPair = gt::analysis::makeDynamicTask(7, "pair");
    onlyPair.dynamicOptions.considerGroundContact = false;
    pair.setTask(onlyPair);
    check(find<QDoubleSpinBox>(&pair, "dynamicFriction")->isEnabled() &&
          find<QCheckBox>(&pair, "dynamicAutoSteps")->isEnabled(), "explicit pair without ground");
    check(gt::ai::dynamic::configureContact({{"frictionMu", .35}, {"contactStickSlip", true}},
                                           model, onlyPair).isEmpty() && onlyPair.dynamicOptions.frictionMu == .35,
          "AI accepts friction on explicit pairs without ground");
    std::cout << "PASS " << passed << " dynamic contact checks" << std::endl;
    return 0;
}
