#include "MainWindow.h"
#include "managers/MembraneCreationManager.h"
#include "SceneViewportWidget.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"
#include "ui/ChineseLocalization.h"
#include <QApplication>
#include <QDialogButtonBox>
#include <QEventLoop>
#include <QListWidget>
#include <QPointer>
#include <QPushButton>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>
#include <QWindow>
#include <iostream>
#include <stdexcept>
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

template<class Tag, typename Tag::type Member> struct Access { friend typename Tag::type member(Tag) { return Member; } };
#define ACCESS(Name, Type, Field) struct Name { using type=Type; friend type member(Name); }; template struct Access<Name, &MainWindow::Field>;
ACCESS(Manager, MembraneCreationManager* MainWindow::*, membraneCreationManager_)
ACCESS(Model, gt::model::GuiModel MainWindow::*, guiModel_)
ACCESS(Dirty, bool MainWindow::*, projectDirty_)
ACCESS(View, SceneViewportWidget* MainWindow::*, viewport_)
#undef ACCESS

void check(bool value,const char* message) { if(!value) throw std::runtime_error(message); }
template<class Predicate> bool waitUntil(Predicate done,int timeout=5000) {
    if(done()) return true;
    QEventLoop loop; QTimer tick,deadline;
    deadline.setSingleShot(true);
    QObject::connect(&tick,&QTimer::timeout,&loop,[&]{if(done()) loop.quit();});
    QObject::connect(&deadline,&QTimer::timeout,&loop,&QEventLoop::quit);
    tick.start(10); deadline.start(timeout); loop.exec(); return done();
}
void pause(int milliseconds) {QEventLoop loop;QTimer::singleShot(milliseconds,&loop,&QEventLoop::quit);loop.exec();}
void nativeClick(QWidget* widget) {
    auto* top=widget->window();
    check(top->isVisible()&&top->windowHandle()&&top->windowHandle()->handle(),"native target has window handle");
    const auto point=widget->mapTo(top,widget->rect().center());
    const qreal ratio=top->devicePixelRatioF();
    const LPARAM position=MAKELPARAM(qRound(point.x()*ratio),qRound(point.y()*ratio));
    const HWND handle=reinterpret_cast<HWND>(top->winId());
    SetForegroundWindow(handle);SetActiveWindow(handle);
    check(PostMessageW(handle,WM_MOUSEMOVE,0,position)&&PostMessageW(handle,WM_LBUTTONDOWN,MK_LBUTTON,position)
        &&PostMessageW(handle,WM_LBUTTONUP,0,position),"native mouse events posted");
}
QDialog* creationDialog(MainWindow& owner) {
    for(auto* dialog:owner.findChildren<QDialog*>())
        if(dialog->isWindow()&&dialog->isVisible()&&dialog->windowTitle()==QStringLiteral("创建膜片")) return dialog;
    return nullptr;
}
int main(int argc,char** argv) {
    SetErrorMode(SEM_FAILCRITICALERRORS|SEM_NOGPFAULTERRORBOX);
    QSurfaceFormat format;format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);format.setVersion(2,1);
    format.setDepthBufferSize(24);format.setStencilBufferSize(8);format.setSamples(4);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc,argv);app.setQuitOnLastWindowClosed(false);
    QTemporaryDir temp;
    QCoreApplication::setOrganizationName("CGCS-LifecycleRegression");
    QCoreApplication::setApplicationName("NativeMembraneLifecycleProbe");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,temp.path());
    gt::ui::UiScale::instance().initialize();
    app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());
    gt::ui::installChineseLocalization(app);
    const bool chooserEscape=app.arguments().contains("--chooser-escape");
    try {
        gt::model::GuiModel fixture;
        QVector<int> elementIds;
        for(int square=0;square<2;++square) {
            std::vector<int> ids;
            for(const auto& p:std::vector<gt::math::Vector3>{{0,0,0},{1,0,0},{1,1,0},{0,1,0}}) {
                const int owner=fixture.addSingleNodePrecise("node",p+gt::math::Vector3(2.0*square,0,0));
                ids.push_back(fixture.findGeneralizedNode(owner)->subnodes.front().id);
            }
            for(int i=0;i<4;++i) elementIds.push_back(fixture.addElement("cable",{ids[i],ids[(i+1)%4]},1,"Cable",1000,1,0,0));
        }
        const QString path=temp.filePath("native-membrane-lifecycle.cgcs");
        QString error;
        gt::io::ProjectWorkspace project;project.modellingModel=fixture;
        check(gt::io::ProjectFileService::saveProjectWorkspace(path,project,&error),"save temporary fixture");
        MainWindow window;window.resize(1280,800);window.show();
        check(window.loadProjectFromPath(path,&error),"load temporary fixture");
        pause(400);
        auto* manager=window.*member(Manager{});
        auto* viewport=window.*member(View{});
        std::cerr<<"production initialized validViewport="<<viewport->isValid()<<std::endl;
        check(viewport->isValid(),"native OpenGL viewport initialized");
        for(int cycle=0;cycle<20;++cycle) {
            std::cerr<<"CYCLE "<<cycle<<" open"<<std::endl;
            manager->open();
            bool visited=false;
            QPointer<QDialog> observedChooser;
            std::exception_ptr failure;
            QTimer drive;
            QObject::connect(&drive,&QTimer::timeout,&window,[&]{
                auto* chooser=qobject_cast<QDialog*>(QApplication::activeModalWidget());
                if(!chooser||chooser->windowTitle()!=QStringLiteral("选择膜闭合框")) return;
                drive.stop();visited=true;
                observedChooser=chooser;
                std::cerr<<"chooser native visible"<<std::endl;
                if(auto* list=chooser->findChild<QListWidget*>()) list->selectAll();
                QTimer::singleShot(30,&drive,[&,guard=QPointer<QDialog>(chooser)]{
                    try {
                        check(guard&&guard->isVisible(),"chooser alive before native acceptance");
                        if(chooserEscape) {
                            std::cerr<<"native WM Escape inside chooser"<<std::endl;
                            const HWND handle=reinterpret_cast<HWND>(guard->winId());
                            SetForegroundWindow(handle);SetActiveWindow(handle);
                            check(PostMessageW(handle,WM_KEYDOWN,VK_ESCAPE,0)&&PostMessageW(handle,WM_KEYUP,VK_ESCAPE,0),
                                "native chooser Escape posted");
                        } else {
                            auto* box=guard->findChild<QDialogButtonBox*>();
                            check(box&&box->button(QDialogButtonBox::Ok),"chooser has OK button");
                            std::cerr<<"native WM click chooser OK"<<std::endl;
                            nativeClick(box->button(QDialogButtonBox::Ok));
                        }
                    }catch(...){failure=std::current_exception();if(guard)guard->reject();}
                });
            });
            drive.start(10);
            QTimer watchdog;watchdog.setSingleShot(true);
            bool timedOut=false;
            QObject::connect(&watchdog,&QTimer::timeout,&window,[&]{
                timedOut=true;
                std::cerr<<"watchdog rejects chooser"<<std::endl;
                if(auto* chooser=qobject_cast<QDialog*>(QApplication::activeModalWidget())) chooser->reject();
            });
            watchdog.start(5000);
            const bool selected=manager->trySetBoundaryFromElements(elementIds,&error);
            drive.stop();watchdog.stop();
            check(!timedOut,"native chooser input completed before watchdog");
            if(failure)std::rethrow_exception(failure);
            check(visited&&(chooserEscape?!selected:selected),"native chooser returns expected accepted or cancelled result");
            check(manager->isOpen(),"closing chooser preserves its creation window");
            std::cerr<<"chooser returned; waiting for preview then Exit"<<std::endl;
            pause(cycle%2?300:10);
            QPointer<QDialog> dialog=creationDialog(window);
            check(dialog,"creation window alive after choosing boundaries");
            QPushButton* close=nullptr;
            for(auto* box:dialog->findChildren<QDialogButtonBox*>()) if(box->button(QDialogButtonBox::Close))close=box->button(QDialogButtonBox::Close);
            check(close,"creation window has Exit button");
            std::cerr<<"native WM click creation Exit"<<std::endl;
            nativeClick(close);
            check(waitUntil([&]{return !manager->isOpen();}),"native Exit closes manager");
            QCoreApplication::sendPostedEvents(nullptr,QEvent::DeferredDelete);
            pause(10);
            check(dialog.isNull(),"creation window deferred delete completed");
            check(observedChooser.isNull(),"completed native chooser has no deferred dialog leak");
            check((window.*member(Model{})).elements().size()==fixture.elements().size(),"uncreated membrane preserves original model");
            for(const auto& element:(window.*member(Model{})).elements())
                check(!gt::model::isMembraneElement(element),"native close never creates a membrane element");
            std::cerr<<"cycle cleanup completed"<<std::endl;
        }
        window.*member(Dirty{})=false;
        window.close();pause(350);
        std::cout<<"PASS native MainWindow 20 "<<(chooserEscape?"chooser-Escape":"accepted-chooser")<<"/Exit cycles"<<std::endl;
        return 0;
    }catch(const std::exception& error){std::cerr<<"FAIL "<<error.what()<<std::endl;return 1;}
}
