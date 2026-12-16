#include "managers/MembraneCreationManager.h"
#include "SceneViewportWidget.h"
#include "model/GuiModel.h"

#include <QApplication>
#include <QDialogButtonBox>
#include <QEventLoop>
#include <QKeyEvent>
#include <QListWidget>
#include <QPointer>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>
#include <QWidget>
#include <iostream>
#include <memory>
#include <stdexcept>

#ifdef Q_OS_WIN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#include <DbgHelp.h>
static std::wstring dumpPath;
LONG WINAPI saveFailure(EXCEPTION_POINTERS* pointers) {
    std::cerr << "UNHANDLED code=0x" << std::hex << pointers->ExceptionRecord->ExceptionCode
              << " address=" << pointers->ExceptionRecord->ExceptionAddress << std::dec << std::endl;
    if (!dumpPath.empty()) {
        const HANDLE output = CreateFileW(dumpPath.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (output != INVALID_HANDLE_VALUE) {
            MINIDUMP_EXCEPTION_INFORMATION info{GetCurrentThreadId(), pointers, FALSE};
            MiniDumpWriteDump(GetCurrentProcess(), GetCurrentProcessId(), output,
                             static_cast<MINIDUMP_TYPE>(MiniDumpWithThreadInfo | MiniDumpWithDataSegs), &info, nullptr, nullptr);
            CloseHandle(output);
        }
    }
    return EXCEPTION_EXECUTE_HANDLER;
}
#endif

namespace {
int checks = 0;
void require(bool value, const char* message) {
    ++checks;
    if (!value) throw std::runtime_error(message);
}
void trace(const char* message) { std::cerr << message << std::endl; }
void drain() {
    QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
}

QDialog* creationDialog(QWidget* owner, QDialog* excluded = nullptr) {
    for (QDialog* dialog : owner->findChildren<QDialog*>())
        if (dialog != excluded && dialog->isWindow() && dialog->windowTitle() == QStringLiteral("创建膜片") && dialog->isVisible()) return dialog;
    return nullptr;
}

QVector<int> fixture(gt::model::GuiModel* model, int count) {
    QVector<int> elements;
    for (int square = 0; square < count; ++square) {
        std::vector<int> ids;
        for (const auto& p : std::vector<gt::math::Vector3>{{0,0,0},{1,0,0},{1,1,0},{0,1,0}}) {
            const int owner = model->addSingleNodePrecise("lifecycle node", p + gt::math::Vector3(2.0*square,0,0));
            ids.push_back(model->findGeneralizedNode(owner)->subnodes.front().id);
        }
        for (int i=0;i<4;++i) elements.push_back(model->addElement("lifecycle cable",{ids[i],ids[(i+1)%4]},1,"Cable",1000,1,0,0));
    }
    return elements;
}

void closeWindow(QDialog* dialog, const QString& mode) {
    require(dialog != nullptr, "creation dialog exists before close");
    if (mode == "window") dialog->close();
    else if (mode == "escape") {
        QKeyEvent press(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
        QApplication::sendEvent(dialog, &press);
    } else {
        for (QDialogButtonBox* box : dialog->findChildren<QDialogButtonBox*>()) {
            if (auto* close = box->button(QDialogButtonBox::Close)) {
                trace("click Close/Exit button");
                close->click();
                return;
            }
        }
        throw std::runtime_error("Close/Exit button missing");
    }
}
} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    app.setQuitOnLastWindowClosed(false);
    QTemporaryDir settings;
    QCoreApplication::setOrganizationName("CGCS-LifecycleRegression");
    QCoreApplication::setApplicationName("MembraneCreationLifecycleTests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settings.path());
    const auto args = app.arguments();
#ifdef Q_OS_WIN
    SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX);
    if (const int arg = args.indexOf("--dump"); arg >= 0 && arg+1 < args.size()) dumpPath = args[arg+1].toStdWString();
    SetUnhandledExceptionFilter(saveFailure);
#endif
    const bool closeOnStatus = args.contains("--close-on-status");
    const bool multiple = args.contains("--multiple") || args.contains("--external-close") || closeOnStatus;
    const bool externalClose = args.contains("--external-close");
    const bool withViewport = args.contains("--viewport");
    const bool reopenImmediately = args.contains("--reopen-immediately");
    const bool reopenOnPickEnd = args.contains("--reopen-on-pick-end");
    const QString mode = args.contains("--escape") ? "escape" : args.contains("--window") ? "window" : "button";
    const int iterations = args.contains("--repeat") ? 40 : 1;
    try {
        gt::model::GuiModel model;
        const auto elements = fixture(&model, multiple ? 2 : 1);
        const std::size_t originalElements = model.elements().size();
        QWidget owner;
        owner.resize(900, 700);
        std::unique_ptr<SceneViewportWidget> viewport;
        if (withViewport) {
            viewport = std::make_unique<SceneViewportWidget>(&owner);
            viewport->setGuiModel(&model);
        }
        MembraneCreationManager* callbackManager = nullptr;
        bool statusCloseArmed = false;
        QPointer<QDialog> statusReopened;
        QPointer<QDialog> statusChooser;
        MembraneCreationManager::Callbacks callbacks;
        callbacks.setStatusText = [&](const QString&) {
            if (!statusCloseArmed || callbackManager == nullptr) return;
            statusCloseArmed = false;
            statusChooser = qobject_cast<QDialog*>(QApplication::activeModalWidget());
            trace("closing session synchronously from preview status callback");
            callbackManager->close();
            if (reopenImmediately) {
                callbackManager->open();
                statusReopened = creationDialog(&owner);
            }
        };
        MembraneCreationManager manager(model, viewport.get(), &owner, std::move(callbacks));
        callbackManager = &manager;
        bool reopenArmed = false;
        QPointer<QDialog> reentrantDialog;
        QPointer<QDialog> reentrantOldDialog;
        if (viewport && reopenOnPickEnd) {
            QObject::connect(viewport.get(), &SceneViewportWidget::pickModeEnded, &owner, [&] {
                if (!reopenArmed) return;
                reopenArmed = false;
                trace("synchronously reopening on pickModeEnded");
                manager.open();
                // The old dialog is still visible while its close callback runs.
                reentrantDialog = creationDialog(&owner, reentrantOldDialog);
            });
        }
        for (int iteration = 0; iteration < iterations; ++iteration) {
            std::cerr << "ITERATION " << iteration << " viewport=" << withViewport << " multiple=" << multiple
                      << " external=" << externalClose << std::endl;
            manager.open();
            require(manager.isOpen(), "manager opens its creation dialog");
            trace("creation dialog opened");
            QTimer drive;
            bool visitedChooser = false;
            QPointer<QDialog> observedChooser;
            QPointer<QDialog> nestedReopened;
            statusReopened = nullptr;
            statusChooser = nullptr;
            QObject::connect(&drive, &QTimer::timeout, &owner, [&] {
                auto* chooser = qobject_cast<QDialog*>(QApplication::activeModalWidget());
                if (!chooser || chooser->windowTitle() != QStringLiteral("选择膜闭合框")) return;
                drive.stop();
                visitedChooser = true;
                observedChooser = chooser;
                trace("chooser entered nested exec");
                if (closeOnStatus) return; // Its initial preview triggers the status callback.
                if (externalClose) {
                    trace("calling manager.close inside chooser exec");
                    manager.close();
                    if (reopenImmediately) {
                        trace("opening new session before old chooser exec unwinds");
                        manager.open();
                        nestedReopened = creationDialog(&owner);
                    }
                    trace("forcing deferred parent-dialog deletion inside chooser exec");
                    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
                    trace("deferred parent-dialog deletion returned");
                    return;
                }
                if (auto* list = chooser->findChild<QListWidget*>()) list->selectAll();
                trace("accepting selected boundary loops");
                chooser->accept();
            });
            if (multiple) drive.start(1);
            QString error;
            statusCloseArmed = closeOnStatus;
            trace("calling trySetBoundaryFromElements");
            const bool selected = manager.trySetBoundaryFromElements(elements, &error);
            drive.stop();
            std::cerr << "selection returned=" << selected << " error=" << error.toStdString() << std::endl;
            if (multiple && !closeOnStatus) require(visitedChooser, "multi-boundary modal chooser was exercised");
            if (closeOnStatus) require(!statusCloseArmed, "preview status callback actually closed its session");
            if (!externalClose && !closeOnStatus) {
                require(selected, "valid boundary selection succeeds");
                QPointer<QDialog> oldDialog = creationDialog(&owner);
                reentrantOldDialog = oldDialog;
                reopenArmed = reopenOnPickEnd;
                reentrantDialog = nullptr;
                closeWindow(oldDialog, mode);
                trace("window close returned");
                if (reopenOnPickEnd) {
                    require(reentrantDialog && manager.isOpen() && creationDialog(&owner) == reentrantDialog,
                            "synchronous pick callback preserves its newly opened session");
                    drain();
                    require(reentrantDialog && manager.isOpen(), "old deferred cleanup does not erase reentrant session");
                    manager.close();
                } else require(!manager.isOpen(), "manager reports closed without creating a membrane");
                if (reopenImmediately) {
                    manager.open();
                    QPointer<QDialog> reopened = creationDialog(&owner);
                    require(reopened && reopened != oldDialog, "immediate reopen creates an independent dialog");
                    drain();
                    require(reopened && manager.isOpen(), "old deferred destruction preserves reopened dialog");
                    manager.close();
                }
                drain();
                require(oldDialog.isNull(), "closed creation dialog is eventually deleted");
            } else {
                drain();
                require(!selected, "closing original session cancels its pending boundary selection");
                if (reopenImmediately) {
                    const QPointer<QDialog> expected = closeOnStatus ? statusReopened : nestedReopened;
                    require(expected && manager.isOpen() && creationDialog(&owner) == expected,
                            "returning old chooser leaves newly opened session intact");
                    manager.close();
                    drain();
                } else require(!manager.isOpen(), "external close leaves manager closed");
            }
            require(observedChooser.isNull(), "completed modal chooser leaves no surviving dialog");
            require(statusChooser.isNull(), "status-cancelled modal chooser is deleted after its callback unwinds");
            require(model.elements().size() == originalElements, "closing without Create does not mutate model");
            for (const auto& element : model.elements())
                require(!gt::model::isMembraneElement(element), "closing selection dialogs never creates membrane elements");
            trace("iteration drained");
        }
        QEventLoop delayed;
        QTimer::singleShot(350, &delayed, &QEventLoop::quit);
        delayed.exec();
        drain();
        trace("delayed preview events drained");
        std::cout << "PASS " << checks << " lifecycle checks" << std::endl;
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL " << error.what() << std::endl;
        return 1;
    }
}
