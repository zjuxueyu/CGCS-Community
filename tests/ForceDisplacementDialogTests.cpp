// Run via tests/run_solid_modeling_integration_tests.py --source tests/ForceDisplacementDialogTests.cpp.
// Set CGCS_TEST_PROJECT to inspect an existing solved project instead of a generated cycle.
// Set CGCS_XY_CAPTURE to the optional full path of a PNG screenshot.
#include "MainWindow.h"
#include "SupportGuideExample.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFile>
#include <QFileDialog>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPalette>
#include <QPushButton>
#include <QSettings>
#include <QSlider>
#include <QSpinBox>
#include <QTemporaryDir>
#include <QTimer>
#include <QTreeWidget>

#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field)                                               \
    struct Name {                                                               \
        using type = Type;                                                      \
        friend type member(Name);                                               \
    };                                                                          \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(Save, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
ACCESS(Workspace, void (MainWindow::*)(int), MainWindow::handleWorkspaceTabChanged)
ACCESS(Tree, QTreeWidget* MainWindow::*, MainWindow::taskTree_)
#undef ACCESS

void expect(bool ok, const QString& test) {
    if (ok) return;
    std::cerr<<test.toStdString()<<std::endl;
    std::_Exit(1);
}

QString fixture(const QTemporaryDir& directory) {
    if(qEnvironmentVariableIsSet("CGCS_TEST_PROJECT")) return qEnvironmentVariable("CGCS_TEST_PROJECT");
    MainWindow window;
    gt::io::ProjectWorkspace input;
    const auto task=makeGuideTask(input.modellingModel,101);
    input.analysisTaskState.tasks.append(task);
    const auto base=directory.filePath("support-input.cgcs");
    QString error;
    expect(gt::io::ProjectFileService::saveProjectWorkspace(base,input,&error),error);
    expect(window.loadProjectFromPath(base,&error),error);
    auto& tools=window.*member(Registry{});
    const auto r=tools.execute({"analysis.run_task",{{"taskId",task.id}}});
    expect(r.ok,r.message);
    QString path=directory.filePath("cycle.cgcs");
    expect((window.*member(Save{}))(path),"Save generated frame history");
    return path;
}

template<typename T> T* widget(QDialog* dialog, const char* name) {
    auto* child=dialog->findChild<T*>(name);
    expect(child!=nullptr,name);
    return child;
}

void inspectSupportSum(QDialog* dialog) {
    auto* sum=widget<QPushButton>(dialog,"fdSum");
    auto* source=widget<QComboBox>(dialog,"fdForce");
    auto* value=widget<QLabel>(dialog,"fdReadout");
    auto* sample=widget<QSpinBox>(dialog,"fdSample");
    auto* exportButton=widget<QPushButton>(dialog,"fdExport");
    const int selected=sample->value();
    auto newtons=[&] {
        bool ok=false;
        const auto text=value->text().simplified();
        const auto force=text.section(' ',-2,-2).toDouble(&ok);
        expect(ok && text.endsWith(" N"),"Expected a force readout in newtons");
        return force;
    };
    const double before=newtons();
    expect(sum->isVisible() && sum->isEnabled() && std::abs(before)>1.,"Support sum should be available");
    bool selectedBoth=false;
    QTimer::singleShot(80,dialog,[&] {
        auto* picker=qobject_cast<QDialog*>(QApplication::activeModalWidget());
        expect(picker && picker->objectName()=="fdSumDialog","Open support sum dialog");
        auto* list=widget<QListWidget>(picker,"fdSumList");
        expect(list->count()==2,"The aggregate 'all supports' must be excluded");
        for(int i=0;i<list->count();++i) {
            auto* item=list->item(i);
            const auto key=item->data(Qt::UserRole).toString();
            expect(key=="support:1" || key=="support:5","Unexpected summation source");
            expect(item->checkState()==(key=="support:5"?Qt::Checked:Qt::Unchecked),
                   "The current support is preselected");
            item->setCheckState(Qt::Checked);
        }
        auto* buttons=picker->findChild<QDialogButtonBox*>();
        expect(buttons && buttons->button(QDialogButtonBox::Ok) &&
               buttons->button(QDialogButtonBox::Ok)->isEnabled(),"Confirm selected supports");
        selectedBoth=true;
        buttons->button(QDialogButtonBox::Ok)->click();
    });
    sum->click();
    expect(selectedBoth && source->currentData()=="@sum" && sample->value()==selected &&
           exportButton->isEnabled(),"Selecting a sum retains the frame and export");
    // This unloaded assembly has equal and opposite reactions, including
    // the two different sliding directions at the turning point.
    for(int frame:{1,selected,selected+1,sample->maximum()}) {
        sample->setValue(frame);
        expect(std::abs(newtons())<1.e-5,"Both Z support reactions should cancel");
    }
    sample->setValue(selected);
    source->setCurrentIndex(source->findData("support:1"));
    expect(std::abs(newtons()+before)<1.e-4,"Switch back to the single fixed-end reaction");
    source->setCurrentIndex(source->findData("support:5"));
    expect(std::abs(newtons()-before)<1.e-6 && exportButton->isEnabled(),
           "Restore the original driven reaction");
}

void inspectDialog(QDialog* dialog, const QTemporaryDir& directory) {
    auto* node=widget<QComboBox>(dialog,"fdNode");
    auto* reference=widget<QComboBox>(dialog,"fdReference");
    auto* force=widget<QComboBox>(dialog,"fdForce");
    auto* slider=widget<QSlider>(dialog,"fdSlider");
    auto* spin=widget<QSpinBox>(dialog,"fdSample");
    auto* readout=widget<QLabel>(dialog,"fdReadout");
    auto* csv=widget<QPushButton>(dialog,"fdExport");
    expect(node->count()>0 && node->count()+1==reference->count(),"Independent displacement and reference sites");
    expect(force->count()>0 && slider->maximum()>1 && csv->isEnabled(),widget<QLabel>(dialog,"fdMessage")->text());
    const int samples=slider->maximum();
    std::cout<<"Loaded "<<samples<<" samples for "<<force->currentText().toStdString()<<std::endl;
    expect(spin->maximum()==samples,"Matching slider and sample counts");
    if(!qEnvironmentVariableIsSet("CGCS_TEST_PROJECT")) {
        expect(samples==202 && node->currentData().toInt()==5 && force->currentData()=="support:5",
               "Default to the driven support site and reaction");
        expect(widget<QComboBox>(dialog,"fdDisplacementComponent")->currentData()=="z" &&
               widget<QComboBox>(dialog,"fdForceComponent")->currentData()=="z","Z displacement and Z reaction");
    }
    spin->setValue(samples/2);
    expect(slider->value()==spin->value() && readout->text().contains(" mm"),"Slider and displayed values");
    if(qEnvironmentVariableIsSet("CGCS_XY_CAPTURE"))
        expect(dialog->grab().save(qEnvironmentVariable("CGCS_XY_CAPTURE")),"Capture");
    if(!qEnvironmentVariableIsSet("CGCS_TEST_PROJECT"))
        inspectSupportSum(dialog);
    widget<QCheckBox>(dialog,"fdFlipX")->click();
    widget<QCheckBox>(dialog,"fdFlipY")->click();
    widget<QComboBox>(dialog,"fdXUnit")->setCurrentIndex(1);
    widget<QComboBox>(dialog,"fdYUnit")->setCurrentIndex(1);
    expect(readout->text().contains(" m") && readout->text().contains(" kN"),"Metres and kilonewtons");
    QString path;
    QTimer::singleShot(120,dialog,[&] {
        auto* save=qobject_cast<QFileDialog*>(QApplication::activeModalWidget());
        expect(save!=nullptr,"CSV picker");
        save->setDirectory(directory.path());
        save->selectFile("paired.csv");
        path=save->selectedFiles().first();
        expect(path.startsWith(directory.path()+"/"),"Keep export inside the temporary directory");
        QMetaObject::invokeMethod(save,"accept");
    });
    csv->click();
    QFile file(path);
    expect(file.open(QIODevice::ReadOnly),"Read exported CSV");
    const auto data=file.readAll();
    expect(data.startsWith(QByteArray::fromHex("efbbbf")) && data.count('\n')==samples+1,
           "UTF-8 and one CSV row per frame");
    const auto first=data.left(data.indexOf('\n'));
    expect(first.contains("(m)") && first.contains("(kN") && first.contains("−"),"Signed units in CSV header");
    const auto lines=data.split('\n');
    const auto cells=lines.at(spin->value()).split(',');
    expect(cells.size()==4 && readout->text().contains(QString::number(cells[0].toDouble(),'g',7)+" m")
           && readout->text().contains(QString::number(cells[1].toDouble(),'g',7)+" kN"),
           "The selected graph point matches the corresponding row in the displayed units");
    if (!qEnvironmentVariableIsSet("CGCS_TEST_PROJECT")) {
        auto x=[&](int i) { return lines.at(i).split(',')[0].toDouble(); };
        expect(x(1)>x(samples/2) && x(samples)>x(samples/2),"Negated loading and unloading in frame order");
        expect(lines.at(samples/2).split(',')[1]!=lines.at(samples/2+1).split(',')[1],
               "Both forces at the displacement reversal are retained");
        auto* kind=widget<QComboBox>(dialog,"fdForceKind");
        auto* y=widget<QComboBox>(dialog,"fdForceComponent");
        auto* u=widget<QComboBox>(dialog,"fdDisplacementComponent");
        const int contacts=kind->findData("contact");
        expect(contacts>=0,"Contact histories survive save and reopen");
        kind->setCurrentIndex(contacts);
        expect(force->count()>=4 && y->count()==4,"All four profiles offer force components and norm");
        force->setCurrentIndex(2);
        y->setCurrentIndex(y->findData("norm"));
        reference->setCurrentIndex(node->currentIndex()==0 ? 2 : 1);
        u->setCurrentIndex(u->findData("y"));
        expect(y->currentData()=="norm" && u->currentData()=="y" &&
               reference->currentData()!=node->currentData() && reference->currentIndex()>0 &&
               csv->isEnabled() && slider->maximum()==samples && !readout->text().isEmpty(),
               "Contact force magnitude vs. independent relative y displacement");
    }
    dialog->reject();
}

void run(const QTemporaryDir& directory) {
    auto file=fixture(directory);
    MainWindow window;
    QString error;
    expect(window.loadProjectFromPath(file,&error),error);
    (window.*member(Workspace{}))(2); // AnalysisTab
    auto* tree=window.*member(Tree{});
    QTreeWidgetItem* entry=nullptr;
    for (QTreeWidgetItemIterator it(tree); *it; ++it) {
        if ((*it)->text(0).contains("荷载–位移") || (*it)->text(0).contains("Force–displacement")) {
            entry=*it;
            break;
        }
    }
    expect(entry!=nullptr,"Force-displacement entry in reopened project");
    tree->setCurrentItem(entry);
    bool opened=false;
    QTimer::singleShot(180,&window,[&] {
        auto* dialog=qobject_cast<QDialog*>(QApplication::activeModalWidget());
        expect(dialog && dialog->objectName()=="forceDisplacementDialog","Open from task tree");
        opened=true;
        inspectDialog(dialog,directory);
    });
    tree->itemClicked(entry,0);
    expect(opened,"Dialog activation");
}
} // namespace

int main(int argc,char** argv) {
    QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QApplication app(argc,argv);
    QTemporaryDir directory;
    expect(directory.isValid(),"Temporary directory");
    app.setOrganizationName("CgcsCurveTests");
    app.setApplicationName("ForceDisplacement");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,directory.path());
    // The test binary bypasses main.cpp. Match CGCS' native controls and dark plotting surface.
    QApplication::setStyle("Fusion");
    QPalette colors;
    colors.setColor(QPalette::Window,QColor("#1e242b"));
    colors.setColor(QPalette::WindowText,QColor("#d5dde5"));
    colors.setColor(QPalette::Base,QColor("#1c2127"));
    colors.setColor(QPalette::Text,QColor("#c9d3dc"));
    colors.setColor(QPalette::Button,QColor("#262d35"));
    colors.setColor(QPalette::ButtonText,QColor("#d5dde5"));
    colors.setColor(QPalette::Highlight,QColor("#2f6fed"));
    colors.setColor(QPalette::Disabled,QPalette::Text,QColor("#5c6873"));
    app.setPalette(colors);
    auto& ui=gt::ui::UiScale::instance();
    ui.initialize();
    ui.applyApplicationFont();
    app.setStyleSheet(ui.globalStyleSheet());
    QTimer errors;
    QObject::connect(&errors,&QTimer::timeout,[] {
        auto* box=qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        if (box) expect(false,box->text());
    });
    errors.start(100);
    QTimer::singleShot(120000,[]{expect(false,"Timed out opening or exporting the curve");});
    run(directory);
    std::cout<<"Force-displacement UI passed"<<std::endl;
    return 0;
}
