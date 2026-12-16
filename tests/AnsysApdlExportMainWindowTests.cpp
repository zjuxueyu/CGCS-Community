// ANSYS APDL export through the real MainWindow "Save As" command: the Qt file dialog selects
// the ANSYS filter; a bare file name and a typed model.cgcs both end up as .txt, the export log
// is shown, the written command stream is recognised as APDL and imports again, and the current
// project path is left alone.
// Build and run (rebuild general_tensegrity_native first):
//   python tests/run_solid_modeling_integration_tests.py --source tests/AnsysApdlExportMainWindowTests.cpp
//          --work-dir build/ansys-apdl-export-mainwindow-tests
// APDL_FILE=<path> selects the model that is loaded first (defaults to the small ANSYS sample).
#include "MainWindow.h"
#include "io/AnsysApdlFileService.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDir>
#include <QEventLoop>
#include <QFileDialog>
#include <QFileInfo>
#include <QLineEdit>
#include <QMessageBox>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>

#include <iostream>
#include <string>
#include <utility>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(WindowProjectPath, QString MainWindow::*, MainWindow::currentProjectPath_)
ACCESS(SaveAs, void (MainWindow::*)(), MainWindow::handleSaveProjectAs)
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
    QTemporaryDir outputDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AnsysExport"));
    QCoreApplication::setApplicationName(QStringLiteral("AnsysExport"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    QString apdl = qEnvironmentVariable("APDL_FILE");
    if (apdl.isEmpty()) {
        qWarning("Set APDL_FILE to an external APDL test fixture.");
        return 2;
    }
    int code = 0;
    try {
        gt::model::GuiModel source;
        QString log;
        check(gt::io::AnsysApdlFileService::loadGuiModel(apdl, source, &log), "source model loads");
        MainWindow window;
        window.resize(1400, 900);
        window.show();
        drainEvents(300);
        window.*member(WindowModel{}) = source;
        bool dialogSeen = false;
        QString reportTitle;
        QString reportText;
        QString typedName;
        QTimer driver;
        QObject::connect(&driver, &QTimer::timeout, [&]() {
            QWidget* modal = QApplication::activeModalWidget();
            if (modal == nullptr || modal->property("apdlTestHandled").toBool()) {
                return;
            }
            modal->setProperty("apdlTestHandled", true);
            if (auto* dialog = qobject_cast<QFileDialog*>(modal)) {
                for (const QString& filter : dialog->nameFilters()) {
                    if (filter.startsWith(QStringLiteral("ANSYS"))) {
                        dialog->selectNameFilter(filter);
                        dialogSeen = true;
                    }
                }
                dialog->setDirectory(outputDirectory.path());
                if (auto* name = dialog->findChild<QLineEdit*>()) {
                    name->setText(typedName);
                }
                QMetaObject::invokeMethod(dialog, "accept", Qt::QueuedConnection);
            } else if (auto* box = qobject_cast<QMessageBox*>(modal)) {
                std::cout << "  message box: " << box->windowTitle().toLocal8Bit().constData() << '\n';
                reportTitle = box->windowTitle();
                reportText = box->text();
                QMetaObject::invokeMethod(box, "accept", Qt::QueuedConnection);
            }
        });
        driver.start(50);
        QDir output(outputDirectory.path());
        // A bare name and the proposed model.cgcs both become .txt with the ANSYS filter.
        for (const auto& [typed, expected] : {std::pair{QStringLiteral("ui_export"), QStringLiteral("ui_export.txt")},
                                              std::pair{QStringLiteral("model.cgcs"), QStringLiteral("model.txt")}}) {
            typedName = typed;
            dialogSeen = false;
            reportTitle.clear();
            (window.*member(SaveAs{}))();
            drainEvents(300);
            check(dialogSeen, "file dialog offers the ANSYS APDL filter");
            check(reportTitle == QStringLiteral("ANSYS APDL Export"), ("export log shown: " + reportTitle).toStdString());
            check(reportText.contains(QStringLiteral("LINK180")), "export log lists the elements");
            const QString path = output.filePath(expected);
            check(QFileInfo::exists(path), (typed + QStringLiteral(" is written as ") + expected).toStdString());
            check(gt::io::AnsysApdlFileService::isApdlFile(path), "exported .txt is recognised as APDL");
            gt::model::GuiModel again;
            check(gt::io::AnsysApdlFileService::loadGuiModel(path, again, &log), "exported file imports");
            check(again.elements().size() == source.elements().size(), "element count survives the round trip");
            check((window.*member(WindowProjectPath{})).isEmpty(), "APDL Save As does not rebind the project");
        }
        driver.stop();
        std::cout << "  written: " << output.entryList(QDir::Files).join(QStringLiteral(", ")).toLocal8Bit().constData() << '\n';
        check(!output.exists(QStringLiteral("model.cgcs")), "no APDL text written into a .cgcs file");
        std::cout << "AnsysApdlExportMainWindowTests passed " << checks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        code = 1;
    }
    std::_Exit(code);
}
