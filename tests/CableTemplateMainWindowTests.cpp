// The 索网 / 索穹顶 / 轮辐式索桁架 commands on a real MainWindow: the chosen 平衡方式 runs on
// 创建, a solved template lands as type1 members with the result in the status bar, and a failed
// solve builds the template as before (type0 cables) with a single prompt that 找形/找力 is still
// needed; one undo removes the whole template either way.
// Build and run (rebuild general_tensegrity_native first):
//   python tests/run_solid_modeling_integration_tests.py --source tests/CableTemplateMainWindowTests.cpp
//          --work-dir <dir>
#include "MainWindow.h"
#include "dialogs/CableDomeTemplateDialog.h"
#include "dialogs/CableNetTemplateDialog.h"
#include "dialogs/CableTrussTemplateDialog.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QEventLoop>
#include <QMessageBox>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTimer>

#include <algorithm>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(WindowStatus, QString MainWindow::*, MainWindow::statusOverrideText_)
ACCESS(WindowUndo, bool (MainWindow::*)(), MainWindow::undoModellingStep)
ACCESS(WindowNet, void (MainWindow::*)(), MainWindow::openCableNetTemplateTool)
ACCESS(WindowDome, void (MainWindow::*)(), MainWindow::openCableDomeTemplateTool)
ACCESS(WindowTruss, void (MainWindow::*)(), MainWindow::openCableTrussTemplateTool)
#undef ACCESS

using gt::templates::CableEquilibriumMode;

int checks = 0;
void check(bool ok, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (ok ? "" : "  <-- FAILED") << '\n';
    if (!ok) {
        throw std::runtime_error(message);
    }
}

struct Run {
    int addedElements = 0;
    int addedType0 = 0;
    QStringList boxTexts;
    QString status;
};

// Accepts the template dialog after `configure` and every message box that follows, recording
// the boxes' text.
Run runCommand(MainWindow& window,
               void (MainWindow::*command)(),
               const std::function<void(QDialog*)>& configure) {
    const gt::model::GuiModel& model = window.*member(WindowModel());
    int maxId = 0;
    for (const auto& element : model.elements()) {
        maxId = std::max(maxId, element.id);
    }
    const int before = static_cast<int>(model.elements().size());

    Run run;
    QTimer drive;
    QObject::connect(&drive, &QTimer::timeout, &window, [&] {
        QWidget* modal = QApplication::activeModalWidget();
        if (modal == nullptr || modal->property("cableTemplateTestHandled").toBool()) {
            return;
        }
        modal->setProperty("cableTemplateTestHandled", true);
        if (auto* box = qobject_cast<QMessageBox*>(modal)) {
            run.boxTexts << box->text();
            QTimer::singleShot(0, box, &QMessageBox::accept);
        } else if (auto* dialog = qobject_cast<QDialog*>(modal)) {
            configure(dialog);
            QTimer::singleShot(0, dialog, &QDialog::accept);
        }
    });
    drive.start(20);
    (window.*command)();
    drive.stop();

    run.addedElements = static_cast<int>(model.elements().size()) - before;
    for (const auto& element : model.elements()) {
        run.addedType0 += element.id > maxId && element.analysisType == 0 ? 1 : 0;
    }
    run.status = window.*member(WindowStatus());
    std::cout << "  status: " << run.status.toStdString() << '\n';
    for (const QString& text : run.boxTexts) {
        std::cout << "  box: " << text.toStdString() << '\n';
    }
    return run;
}

template<class Dialog>
std::function<void(QDialog*)> withMode(CableEquilibriumMode mode) {
    return [mode](QDialog* modal) {
        auto* dialog = qobject_cast<Dialog*>(modal);
        check(dialog != nullptr, "the template dialog opens");
        auto options = dialog->options();
        options.equilibriumMode = mode;
        dialog->setOptions(options);
    };
}

void solvedTemplates(MainWindow& window) {
    std::cout << "net, default form finding\n";
    const Run net = runCommand(window, member(WindowNet()), [](QDialog* modal) {
        check(qobject_cast<CableNetTemplateDialog*>(modal) != nullptr, "the cable net dialog opens");
    });
    check(net.addedElements > 0 && net.addedType0 == 0, "every cable net member is type1");
    check(net.boxTexts.isEmpty(), "no prompt after a solved form finding");
    check(net.status.contains(QStringLiteral("已找形平衡")), "status bar reports the form finding");

    std::cout << "dome, default force finding\n";
    const Run dome = runCommand(window, member(WindowDome()), [](QDialog* modal) {
        check(qobject_cast<CableDomeTemplateDialog*>(modal) != nullptr, "the cable dome dialog opens");
    });
    check(dome.addedElements > 0 && dome.addedType0 == 0, "every cable dome member is type1");
    check(dome.boxTexts.isEmpty(), "no prompt after a solved force finding");
    check(dome.status.contains(QStringLiteral("已找力平衡")), "status bar reports the force finding");

    std::cout << "truss, default force finding\n";
    const Run truss = runCommand(window, member(WindowTruss()), [](QDialog* modal) {
        check(qobject_cast<CableTrussTemplateDialog*>(modal) != nullptr, "the spoke truss dialog opens");
    });
    check(truss.addedElements > 0 && truss.addedType0 == 0, "every spoke truss member is type1");
    check(truss.status.contains(QStringLiteral("已找力平衡")), "status bar reports the truss force finding");
}

void failedSolveFallsBack(MainWindow& window) {
    const gt::model::GuiModel& model = window.*member(WindowModel());
    const auto elementCount = model.elements().size();

    // Equal radial and ring forces: form finding cannot hold the inner ring.
    std::cout << "truss, form finding with equal forces\n";
    const Run truss =
        runCommand(window, member(WindowTruss()), withMode<CableTrussTemplateDialog>(CableEquilibriumMode::FormFinding));
    check(truss.addedElements > 0 && truss.addedType0 > 0, "the truss is still created, cables stay type0");
    check(truss.boxTexts.size() == 1 && truss.boxTexts.front().contains(QStringLiteral("还需要找形")),
          "one prompt says form finding is still needed");
    check(truss.status.contains(QStringLiteral("未平衡，需找形")), "status bar marks the truss as not in equilibrium");
    check((window.*member(WindowUndo()))() && model.elements().size() == elementCount,
          "one undo removes the unsolved truss");

    // An elliptic plan-grid net has no self-stress.
    std::cout << "net, force finding without self-stress\n";
    const Run net =
        runCommand(window, member(WindowNet()), withMode<CableNetTemplateDialog>(CableEquilibriumMode::ForceFinding));
    check(net.addedElements > 0 && net.addedType0 == net.addedElements, "the net is still created with type0 cables");
    check(net.boxTexts.size() == 1 && net.boxTexts.front().contains(QStringLiteral("还需要找力")),
          "one prompt says force finding is still needed");

    std::cout << "dome, no equilibrium\n";
    const Run dome =
        runCommand(window, member(WindowDome()), withMode<CableDomeTemplateDialog>(CableEquilibriumMode::None));
    check(dome.addedType0 > 0 && dome.boxTexts.isEmpty(), "不求平衡 builds type0 cables without a prompt");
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
    app.setQuitOnLastWindowClosed(false);
    QTemporaryDir temp;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-CableTemplateMainWindow"));
    QCoreApplication::setApplicationName(QStringLiteral("CableTemplateMainWindow"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, temp.path());
    gt::ui::UiScale::instance().initialize();
    int code = 0;
    try {
        MainWindow window;
        window.resize(1400, 900);
        window.show();
        solvedTemplates(window);
        failedSolveFallsBack(window);
        std::cout << "cable template MainWindow tests passed (" << checks << " checks)\n";
    } catch (const std::exception& exception) {
        std::cerr << "FAILED: " << exception.what() << '\n';
        code = 1;
    }
    // Closing the window would ask to save the unsaved project.
    std::_Exit(code);
}
