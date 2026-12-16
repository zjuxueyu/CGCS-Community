// ANSYS APDL import through the real MainWindow "Open" command: the Qt file dialog picks the
// command stream with the ANSYS filter, the import log is shown, and the viewport is captured.
// Build and run (rebuild general_tensegrity_native first):
//   python tests/run_solid_modeling_integration_tests.py --source tests/AnsysApdlImportMainWindowTests.cpp
//          --work-dir build/ansys-apdl-mainwindow-tests --shots <dir>
// APDL_FILE=<path> selects the command stream (defaults to the double-layer cable-membrane sample).
#include "MainWindow.h"
#include "SceneViewportWidget.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDir>
#include <QEventLoop>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QLineEdit>
#include <QMessageBox>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>

#include <cstdlib>
#include <iostream>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(WindowViewport, SceneViewportWidget* MainWindow::*, MainWindow::viewport_)
ACCESS(OpenFile, void (MainWindow::*)(), MainWindow::handleOpenProject)
#undef ACCESS

int checks = 0;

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

} // namespace

int main(int argc, char** argv) {
    QSurfaceFormat format;
    format.setRenderableType(QSurfaceFormat::OpenGL);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    QSurfaceFormat::setDefaultFormat(format);
    std::cout << std::unitbuf;
    QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AnsysImport"));
    QCoreApplication::setApplicationName(QStringLiteral("AnsysImport"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    const QString shotDir = argc > 1 ? QString::fromLocal8Bit(argv[1]) : QString();
    if (!shotDir.isEmpty()) QDir().mkpath(shotDir);
    QString apdl = qEnvironmentVariable("APDL_FILE");
    if (apdl.isEmpty()) {
        qWarning("Set APDL_FILE to an external APDL test fixture.");
        return 2;
    }
    int code = 0;
    try {
        MainWindow window;
        window.resize(1600, 960);
        window.show();
        drainEvents(300);
        bool dialogSeen = false;
        QString reportTitle;
        QString reportText;
        QTimer driver;
        QObject::connect(&driver, &QTimer::timeout, [&]() {
            QWidget* modal = QApplication::activeModalWidget();
            if (modal == nullptr || modal->property("apdlTestHandled").toBool()) {
                return;
            }
            modal->setProperty("apdlTestHandled", true);
            if (auto* dialog = qobject_cast<QFileDialog*>(modal)) {
                dialogSeen = true;
                for (const QString& filter : dialog->nameFilters()) {
                    if (filter.startsWith(QStringLiteral("ANSYS"))) dialog->selectNameFilter(filter);
                }
                dialog->setDirectory(QFileInfo(apdl).absolutePath());
                if (auto* name = dialog->findChild<QLineEdit*>()) {
                    name->setText(QFileInfo(apdl).fileName());
                }
                std::cout << "  file dialog: " << dialog->selectedFiles().join(QStringLiteral(";")).toLocal8Bit().constData() << '\n';
                QMetaObject::invokeMethod(dialog, "accept", Qt::QueuedConnection);
            } else if (auto* box = qobject_cast<QMessageBox*>(modal)) {
                std::cout << "  message box: " << box->windowTitle().toLocal8Bit().constData() << '\n';
                reportTitle = box->windowTitle();
                reportText = box->text();
                QMetaObject::invokeMethod(box, "accept", Qt::QueuedConnection);
            } else {
                std::cout << "  other modal: " << modal->metaObject()->className() << " " << modal->windowTitle().toLocal8Bit().constData() << '\n';
            }
        });
        driver.start(50);
        (window.*member(OpenFile{}))();
        // Open reads in the background; the import log pops up once the project is swapped in.
        for (int waited = 0; (window.modelFileOpenRunning() || reportTitle.isEmpty()) && waited < 180000; waited += 100) {
            drainEvents(100);
        }
        driver.stop();
        check(dialogSeen, "file dialog offers the ANSYS APDL filter");
        check(reportTitle == QStringLiteral("ANSYS APDL Import"), ("import log shown: " + reportTitle).toStdString());
        if (!shotDir.isEmpty()) {
            QFile log(QDir(shotDir).filePath(QStringLiteral("import_report.txt")));
            if (log.open(QIODevice::WriteOnly)) log.write(reportText.toUtf8());
        }
        const gt::model::GuiModel& model = window.*member(WindowModel{});
        std::cout << "  nodes " << model.generalizedNodes().size() << " elements " << model.elements().size()
                  << " beams " << model.beamElements().size() << " constraints " << model.constraints().size() << '\n';
        check(!model.generalizedNodes().empty() && !model.elements().empty(), "model replaced by the ANSYS import");
        drainEvents(800);
        SceneViewportWidget& view = *(window.*member(WindowViewport{}));
        if (!shotDir.isEmpty()) {
            view.grabFramebuffer().save(QDir(shotDir).filePath(QStringLiteral("ansys_import_viewport.png")));
            window.grab().save(QDir(shotDir).filePath(QStringLiteral("ansys_import_window.png")));
        }
        std::cout << "AnsysApdlImportMainWindowTests passed " << checks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        code = 1;
    }
    std::_Exit(code);
}
