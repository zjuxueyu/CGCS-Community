#include "construction/ConstructionLoadsDialog.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QJsonArray>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <array>
#include <cstdlib>
#include <iostream>
#include <stdexcept>

namespace {
int checks = 0;
void check(bool ok, const char* message) {
    ++checks;
    std::cerr << (ok ? "OK " : "FAIL ") << message << std::endl;
    if (!ok) throw std::runtime_error(message);
}
template<class T> T* control(QObject* owner, const char* name) {
    auto* value = owner->findChild<T*>(QString::fromLatin1(name));
    if (!value) throw std::runtime_error(name);
    return value;
}
QJsonObject emptyLoads() {
    return {{"groupFactors", QJsonArray{}}, {"considerSelfWeight", false}, {"customLoads", QJsonArray{}}};
}
void acceptLoads(ConstructionLoadsDialog& dialog) {
    control<QDialogButtonBox>(&dialog, "constructionLoadsButtons")->button(QDialogButtonBox::Ok)->click();
    check(dialog.result() == QDialog::Accepted, "load dialog accepts valid parameters");
}
struct Fixture {
    gt::model::GuiModel model;
    int group = 0, line = 0, beam = 0;
    Fixture() {
        std::vector<int> nodes;
        for (const auto& position : {gt::math::Vector3(0, 0, 0), gt::math::Vector3(1, 0, 0), gt::math::Vector3(0, 1, 0), gt::math::Vector3(0, 0, 1)}) {
            const int owner = model.addSingleNodePrecise("Node", position);
            nodes.push_back(model.findGeneralizedNode(owner)->subnodes.front().id);
        }
        line = model.addElement("Rod", nodes[0], nodes[1], 1, "strut", 1000, 1);
        beam = model.addBeamElement("Beam", nodes[0], nodes[1], 1e6, 1, .1, .1, .1, 0, .3);
        for (const auto& face : {std::array<int,3>{0,2,1}, {0,1,3}, {1,2,3}, {2,0,3}})
            model.addMembraneElement("Membrane", {nodes[face[0]], nodes[face[1]], nodes[face[2]]}, 1, 1000, 0, .3, {0,0,0}, 0, 1000, 1, 0);
        group = model.addLoadGroup("Construction load");
        model.addPointLoad("Original force", nodes[0], group, QVector3D(0,0,-1));
    }
};
void editCustom(ConstructionLoadsDialog& dialog, const char* button, const QString& type, double value, bool cancel = false) {
    bool visited = false;
    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, [&] {
        auto* editor = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!editor || editor->objectName() != "constructionLoadEditor") return;
        timer.stop(); visited = true;
        auto* combo = control<QComboBox>(editor, "constructionLoadType");
        combo->setCurrentIndex(combo->findData(type));
        control<QLineEdit>(editor, "constructionLoadName")->setText(type + " fixture");
        auto* targets = control<QListWidget>(editor, "constructionLoadTargets");
        targets->clearSelection();
        const int count = type == "surface" ? 3 : type == "pressure" ? targets->count() : 1;
        for (int row = 0; row < count; ++row) targets->item(row)->setSelected(true);
        if (type == "temperature") control<QDoubleSpinBox>(editor, "constructionLoadTemperature")->setValue(value);
        else if (type == "pressure") control<QDoubleSpinBox>(editor, "constructionLoadPressure")->setValue(value);
        else control<QDoubleSpinBox>(editor, "constructionLoadValue2")->setValue(value);
        control<QDialogButtonBox>(editor, "constructionLoadEditorButtons")
            ->button(cancel ? QDialogButtonBox::Cancel : QDialogButtonBox::Ok)->click();
    });
    timer.start(10);
    control<QPushButton>(&dialog, button)->click();
    timer.stop();
    check(visited, "custom load editor opens from stage load dialog");
}
}

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTemporaryDir temp;
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,temp.path());
    app.setOrganizationName("CGCS-construction-loads-tests");
    app.setApplicationName("isolated-settings");
    app.setStyle("Fusion");
    gt::ui::UiScale::instance().initialize();
    app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());
    QTimer watchdog;
    watchdog.setSingleShot(true);
    QObject::connect(&watchdog, &QTimer::timeout, [&] {
        std::cerr << "FAIL modal load editor did not complete" << std::endl;
        std::exit(2);
    });
    watchdog.start(15000);
    try {
        Fixture f;
        const auto original = gt::io::ProjectFileService::modelObject(f.model);
        const auto initial = emptyLoads();
        {
            ConstructionLoadsDialog dialog(f.model, initial);
            auto* groups = control<QTableWidget>(&dialog, "constructionLoadGroups");
            for (int row = 0; row < groups->rowCount(); ++row) if (groups->item(row,0)->data(Qt::UserRole).toInt() == f.group) {
                groups->item(row,0)->setCheckState(Qt::Checked);
                qobject_cast<QDoubleSpinBox*>(groups->cellWidget(row,2))->setValue(.35);
            }
            control<QCheckBox>(&dialog,"constructionStageSelfWeight")->setChecked(true);
            dialog.reject();
            check(dialog.loadState() == initial, "cancelling group selection leaves caller state unchanged");
        }
        QJsonObject selectedGroups;
        {
            ConstructionLoadsDialog dialog(f.model, initial);
            auto* groups = control<QTableWidget>(&dialog, "constructionLoadGroups");
            for (int row = 0; row < groups->rowCount(); ++row) if (groups->item(row,0)->data(Qt::UserRole).toInt() == f.group) {
                groups->item(row,0)->setCheckState(Qt::Checked);
                qobject_cast<QDoubleSpinBox*>(groups->cellWidget(row,2))->setValue(.35);
            }
            control<QCheckBox>(&dialog,"constructionStageSelfWeight")->setChecked(true);
            acceptLoads(dialog);
            selectedGroups = dialog.loadState();
            check(selectedGroups["groupFactors"].toArray().size() == 1
                  && selectedGroups["groupFactors"].toArray()[0].toObject()["factor"].toDouble() == .35
                  && selectedGroups["considerSelfWeight"].toBool(), "selected group factor and selfweight are preserved");
        }
        QJsonObject accumulated = initial;
        for (const QString& type : {QString("point"), QString("line"), QString("surface"), QString("temperature"), QString("pressure")}) {
            ConstructionLoadsDialog dialog(f.model, accumulated);
            const int before = control<QTableWidget>(&dialog,"constructionCustomLoads")->rowCount();
            editCustom(dialog,"constructionAddCustomLoad",type,10);
            check(control<QTableWidget>(&dialog,"constructionCustomLoads")->rowCount() == before+1, "each supported load type can be added through UI");
            acceptLoads(dialog); accumulated = dialog.loadState();
            QJsonObject added;
            for (const auto& item : accumulated["customLoads"].toArray())
                if (item.toObject()["type"].toString() == type) added = item.toObject();
            check(!added.isEmpty() && !added["id"].toString().isEmpty(), "typed load retains stable identity and type");
        }
        {
            ConstructionLoadsDialog dialog(f.model, accumulated);
            auto* loads = control<QTableWidget>(&dialog,"constructionCustomLoads");
            loads->selectRow(0);
            const QString id = accumulated["customLoads"].toArray()[0].toObject()["id"].toString();
            qobject_cast<QDoubleSpinBox*>(loads->cellWidget(0,3))->setValue(.5);
            acceptLoads(dialog);
            check(dialog.loadState()["customLoads"].toArray()[0].toObject()["id"].toString() == id,
                  "factor-only adjustment retains load identity for interpolation");
        }
        {
            auto mixed = emptyLoads();
            mixed["customLoads"] = QJsonArray{QJsonObject{{"id","stable-mixed-targets"}, {"name","Mixed targets"},
                {"type","line"}, {"factor",1}, {"memberKeys",QJsonArray{QStringLiteral("beam:%1").arg(f.beam), QStringLiteral("element:%1").arg(f.line)}},
                {"value",QJsonArray{0,0,10}}}};
            ConstructionLoadsDialog dialog(f.model, mixed);
            control<QTableWidget>(&dialog,"constructionCustomLoads")->selectRow(0);
            bool visited = false;
            QTimer timer;
            QObject::connect(&timer, &QTimer::timeout, [&] {
                auto* editor = qobject_cast<QDialog*>(QApplication::activeModalWidget());
                if (!editor || editor->objectName() != "constructionLoadEditor") return;
                timer.stop(); visited = true;
                check(control<QListWidget>(editor,"constructionLoadTargets")->selectedItems().size()==2,
                      "same numbered beam and line targets reopen as two selections");
                control<QLineEdit>(editor,"constructionLoadName")->setText("Renamed targets");
                control<QDialogButtonBox>(editor,"constructionLoadEditorButtons")->button(QDialogButtonBox::Ok)->click();
            });
            timer.start(10);
            control<QPushButton>(&dialog,"constructionEditCustomLoad")->click();
            timer.stop();
            check(visited, "open mixed target editor");
            acceptLoads(dialog);
            const auto edited = dialog.loadState()["customLoads"].toArray()[0].toObject();
            check(edited["id"].toString()=="stable-mixed-targets" && edited["name"].toString()=="Renamed targets",
                  "target presentation order and renaming do not replace a physical load");
        }
        {
            ConstructionLoadsDialog dialog(f.model, accumulated);
            const auto custom = accumulated["customLoads"].toArray();
            int row = 0;
            while (row < custom.size() && custom[row].toObject()["type"].toString() != "point") ++row;
            control<QTableWidget>(&dialog,"constructionCustomLoads")->selectRow(row);
            const auto previousId = custom[row].toObject()["id"];
            editCustom(dialog,"constructionEditCustomLoad","point",20);
            acceptLoads(dialog);
            bool previousRetained = false, replacementFound = false;
            for (const auto& item : dialog.loadState()["customLoads"].toArray()) {
                const auto load = item.toObject();
                previousRetained |= load["id"] == previousId;
                replacementFound |= load["type"].toString() == "point" && load["value"].toArray()[2].toDouble() == 20;
            }
            check(!previousRetained && replacementFound,
                  "changed physical definition gets a new identity to unload old and ramp new load");
        }
        {
            ConstructionLoadsDialog dialog(f.model, accumulated);
            editCustom(dialog,"constructionAddCustomLoad","point",50,true);
            check(control<QTableWidget>(&dialog,"constructionCustomLoads")->rowCount() == 5, "cancelling nested editor creates no load");
            control<QTableWidget>(&dialog,"constructionCustomLoads")->selectRow(0);
            control<QPushButton>(&dialog,"constructionRemoveCustomLoad")->click();
            acceptLoads(dialog);
            check(dialog.loadState()["customLoads"].toArray().size()==4, "stage removal omits only selected custom load");
        }
        check(gt::io::ProjectFileService::modelObject(f.model) == original, "all load dialogs preserve the baseline model and its loads");
        if (argc>1) {
            ConstructionLoadsDialog dialog(f.model, accumulated);
            dialog.show(); app.processEvents();
            check(dialog.grab().save(QString::fromLocal8Bit(argv[1])), "save stage loads dialog screenshot");
        }
        std::cerr << "PASS " << checks << " stage load dialog checks" << std::endl;
        return 0;
    } catch(const std::exception& error) {
        std::cerr << "FAIL: " << error.what() << std::endl;
        return 1;
    }
}
