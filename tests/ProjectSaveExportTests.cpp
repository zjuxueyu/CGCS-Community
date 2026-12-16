#include "MainWindow.h"
#include "io/ProjectFileService.h"
#include "io/TxtModelFileService.h"
#include "ui/UiScale.h"
#include <QApplication>
#include <QCloseEvent>
#include <QFile>
#include <QFileDialog>
#include <QJsonArray>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>
#include <iostream>
#include <stdexcept>

namespace {
template<class Tag, typename Tag::type Member> struct Access { friend typename Tag::type member(Tag) { return Member; } };
#define ACCESS(Name, Type, Field) struct Name { using type=Type; friend type member(Name); }; template struct Access<Name, &MainWindow::Field>;
ACCESS(Model, gt::model::GuiModel MainWindow::*, guiModel_)
ACCESS(Path, QString MainWindow::*, currentProjectPath_)
ACCESS(Dirty, bool MainWindow::*, projectDirty_)
ACCESS(Save, bool(MainWindow::*)(const QString&), saveProjectToPath)
ACCESS(Load, bool(MainWindow::*)(const QString&,QString*), loadProjectFromPath)
ACCESS(SaveAction, void(MainWindow::*)(), handleSaveProject)
ACCESS(SaveAsAction, void(MainWindow::*)(), handleSaveProjectAs)
ACCESS(Close, void(MainWindow::*)(QCloseEvent*), closeEvent)
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, aiToolRegistry_)
ACCESS(Tasks, gt::analysis::AnalysisTaskState MainWindow::*, analysisTaskState_)
#undef ACCESS
int checks=0;
void check(bool ok,const char* message) { ++checks; std::cerr << (ok ? "OK " : "FAIL ") << message << std::endl; if(!ok) throw std::runtime_error(message); }
QByteArray read(const QString& path) { QFile f(path); if(!f.open(QIODevice::ReadOnly)) return {}; return f.readAll(); }
void write(const QString& path,const QByteArray& bytes) { QFile f(path); check(f.open(QIODevice::WriteOnly)&&f.write(bytes)==bytes.size(),"write fixture"); }
}

int main(int argc,char** argv) {
    QApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2,1);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc,argv);
    QTemporaryDir temp;
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,temp.path());
    app.setOrganizationName("CGCS-project-file-tests");
    app.setApplicationName("isolated-settings");
    gt::ui::UiScale::instance().initialize();
    try {
        std::cerr << "Creating test window" << std::endl;
        MainWindow window;
        std::cerr << "Test window ready" << std::endl;
        auto& model=window.*member(Model{});
        model.addSingleNodePrecise("test",gt::math::Vector3(1,2,3));
        const QString txt=temp.filePath("legacy.txt");
        QString error;
        check(gt::io::TxtModelFileService::saveGuiModel(txt,model,&error),"create readable TXT fixture");
        const auto original=read(txt);
        window.*member(Path{})=temp.filePath("current.cgcs");
        window.*member(Dirty{})=true;
        check(!(window.*member(Save{}))(txt),"project writer must reject TXT");
        check(read(txt)==original && window.*member(Dirty{}),"rejected save preserves source and dirty state");
        auto& registry=window.*member(Registry{});
        auto result=registry.execute({"project.save",{{"path",txt}}});
        check(!result.ok && result.message.contains("project.export_model"),"AI save directs TXT to model export");
        check(read(txt)==original,"AI rejection leaves TXT intact");

        // Open reads foreign formats directly: an APDL command stream becomes a new model-only project.
        const QString apdl=temp.filePath("stream.txt");
        write(apdl,"/PREP7\nET,1,LINK180\nMP,EX,1,2E11\nSECTYPE,1,LINK\nSECDATA,1E-4\nN,1,0,0,0\nN,2,1,0,0\nN,3,1,1,0\nE,1,2\nE,2,3\n");
        check((window.*member(Load{}))(apdl,&error),("open APDL command stream: "+error).toStdString().c_str());
        check(model.generalizedNodes().size()==3 && model.elements().size()==2,"APDL nodes and elements loaded");
        check(window.*member(Path{})==apdl && !(window.*member(Dirty{})),"opened APDL file is the current source, nothing unsaved");
        result=registry.execute({"project.open",{{"path",apdl}}});
        check(result.ok && result.data.contains("importLog"),"AI project.open reads APDL and returns the import log");

        check((window.*member(Load{}))(txt,&error),"open old TXT remains supported");
        check(model.generalizedNodes().size()==1,"TXT geometry restored");
        window.*member(Dirty{})=true;
        gt::analysis::AnalysisTask task;
        task.id=71; task.name="retained-analysis-task"; task.typeKey="static";
        (window.*member(Tasks{})).tasks.push_back(task);
        bool sawSave=false,onlyCgcs=false,suggestedCgcs=false;
        QTimer cancelTimer;
        QObject::connect(&cancelTimer,&QTimer::timeout,[&]{
            if(auto* dialog=qobject_cast<QFileDialog*>(QApplication::activeModalWidget())) {
                sawSave=true;
                onlyCgcs=dialog->nameFilters()==QStringList{"CGCS Files (*.cgcs)"};
                suggestedCgcs=dialog->selectedFiles().value(0)==temp.filePath("legacy.cgcs");
                dialog->reject();
            }
        });
        cancelTimer.start(10);
        (window.*member(SaveAction{}))();
        cancelTimer.stop();
        check(sawSave && onlyCgcs && suggestedCgcs,"legacy Ctrl+S offers same-name CGCS only");
        check(window.*member(Dirty{}) && window.*member(Path{})==txt && read(txt)==original,"cancelled conversion preserves unsaved state and TXT");

        const QString cgcs=temp.filePath("converted.cgcs");
        QTimer saveTimer;
        QObject::connect(&saveTimer,&QTimer::timeout,[&]{
            if(auto* dialog=qobject_cast<QFileDialog*>(QApplication::activeModalWidget())) {
                dialog->selectFile(cgcs);
                QMetaObject::invokeMethod(dialog,"accept",Qt::DirectConnection);
            }
        });
        saveTimer.start(10);
        (window.*member(SaveAction{}))();
        saveTimer.stop();
        check(window.*member(Path{})==cgcs && !(window.*member(Dirty{})),"successful conversion binds CGCS project");
        gt::io::ProjectWorkspace restored;
        check(gt::io::ProjectFileService::loadProjectWorkspace(cgcs,restored,&error),"converted CGCS can be reopened");
        check(restored.modellingModel.generalizedNodes().size()==1 && restored.analysisTaskState.tasks.size()==1 && restored.analysisTaskState.tasks.front().name==task.name,"project save preserves geometry and analysis task");
        check(read(txt)==original,"successful conversion keeps source TXT unchanged");

        window.*member(Dirty{})=true;
        const QString exported=temp.filePath("exported.txt");
        bool sawTxtExport=false;
        QStringList saveAsFilters;
        QTimer exportTimer;
        QObject::connect(&exportTimer,&QTimer::timeout,[&]{
            if(auto* dialog=qobject_cast<QFileDialog*>(QApplication::activeModalWidget())) {
                saveAsFilters=dialog->nameFilters();
                for(const auto& filter:saveAsFilters) if(filter.startsWith("TXT")) { sawTxtExport=true; dialog->selectNameFilter(filter); }
                dialog->selectFile(exported);
                QMetaObject::invokeMethod(dialog,"accept",Qt::DirectConnection);
            }
        });
        exportTimer.start(10);
        (window.*member(SaveAsAction{}))();
        exportTimer.stop();
        check(saveAsFilters.size()==3 && saveAsFilters.value(0).contains("*.cgcs") && saveAsFilters.value(2).startsWith("ANSYS"),"Save As offers CGCS, TXT and ANSYS APDL");
        check(sawTxtExport && read(exported).startsWith("GTM_MODEL"),"Save As still offers working TXT output");
        check(window.*member(Path{})==cgcs && window.*member(Dirty{}),"TXT Save As writes a copy without saving or renaming the project");

        // Save As keeping the default CGCS type saves the whole project under the new name.
        const QString renamed=temp.filePath("renamed.cgcs");
        QTimer renameTimer;
        QObject::connect(&renameTimer,&QTimer::timeout,[&]{
            if(auto* dialog=qobject_cast<QFileDialog*>(QApplication::activeModalWidget())) {
                dialog->selectFile(temp.filePath("renamed"));
                QMetaObject::invokeMethod(dialog,"accept",Qt::DirectConnection);
            }
        });
        renameTimer.start(10);
        (window.*member(SaveAsAction{}))();
        renameTimer.stop();
        check(window.*member(Path{})==renamed && !(window.*member(Dirty{})) && QFile::exists(renamed),"CGCS Save As binds the renamed project");
        check(gt::io::ProjectFileService::loadProjectWorkspace(renamed,restored,&error) && restored.analysisTaskState.tasks.size()==1,"renamed project keeps the analysis task");
        window.*member(Path{})=cgcs;
        window.*member(Dirty{})=true;
        result=registry.execute({"project.export_model",{{"path",temp.filePath("ai-export.txt")}}});
        check(result.ok && window.*member(Dirty{}) && window.*member(Path{})==cgcs,"AI model export preserves project state");

        QTimer closeTimer;
        QObject::connect(&closeTimer,&QTimer::timeout,[&]{
            if(auto* box=qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
                for(auto* button:box->buttons()) if(box->buttonRole(button)==QMessageBox::AcceptRole) { button->click(); break; }
            } else if(auto* dialog=qobject_cast<QFileDialog*>(QApplication::activeModalWidget())) dialog->reject();
        });
        window.*member(Path{})=txt;
        closeTimer.start(10);
        QCloseEvent close;
        (window.*member(Close{}))(&close);
        closeTimer.stop();
        check(!close.isAccepted() && window.*member(Dirty{}),"close-save stays open when CGCS conversion is cancelled");

        // An explicit non-CGCS suffix must never bypass confirmation for the final target.
        const QString collision=temp.filePath("collision.txt.cgcs");
        write(collision,"KEEP EXISTING CGCS");
        int saveDialogs=0;
        bool sawOverwrite=false;
        QTimer collisionTimer;
        QObject::connect(&collisionTimer,&QTimer::timeout,[&]{
            if(auto* box=qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
                sawOverwrite=true;
                box->button(QMessageBox::No)->click();
            } else if(auto* dialog=qobject_cast<QFileDialog*>(QApplication::activeModalWidget())) {
                if(++saveDialogs==1) {
                    dialog->selectFile(temp.filePath("collision.txt"));
                    QMetaObject::invokeMethod(dialog,"accept",Qt::DirectConnection);
                } else dialog->reject();
            }
        });
        collisionTimer.start(10);
        (window.*member(SaveAction{}))();
        collisionTimer.stop();
        check(sawOverwrite && read(collision)=="KEEP EXISTING CGCS","adjusted CGCS target requires overwrite confirmation");
        check(window.*member(Path{})==txt && window.*member(Dirty{}),"declined overwrite preserves current project state");

        gt::model::GuiModel membrane;
        check(gt::io::ProjectFileService::loadModelObject({{"elements",QJsonArray{QJsonObject{{"id",1},{"family","membrane"},{"subnodeIds",QJsonArray{1,2,3}}}}}},membrane,&error),"create membrane fixture");
        const QString existing=temp.filePath("keep.txt");
        write(existing,"ORIGINAL");
        check(!gt::io::TxtModelFileService::saveGuiModel(existing,membrane,&error),"unsupported TXT export fails");
        check(read(existing)=="ORIGINAL","failed TXT export preserves existing file");
        check(!gt::io::TxtModelFileService::saveGuiModel(temp.filePath("absent.txt"),membrane,&error) && !QFile::exists(temp.filePath("absent.txt")),"failed TXT export leaves no partial file");
        std::cout << "PASS " << checks << " checks\n";
        return 0;
    } catch(const std::exception& ex) {
        std::cerr << "FAIL after " << checks << " checks: " << ex.what() << '\n';
        return 1;
    }
}
