// Link with tests/run_solid_modeling_integration_tests.py --source tests/UiLanguageTests.cpp.
// Run again with CGCS_TEST_ZH=1 for the Chinese UI. CGCS_TEST_EXAMPLES optionally
// names the directory containing the three Community starter projects.
#include "MainWindow.h"
#include "ui/ChineseLocalization.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDir>
#include <QLayout>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QSettings>
#include <QTemporaryDir>
#include <QTextStream>
#include <QTimer>
#include <QToolButton>
#include <QTranslator>
#include <cstdlib>

static void require(bool passed, const char* message) {
    if (passed) return;
    QTextStream(stderr) << "FAIL: " << message << Qt::endl;
    std::exit(1);
}

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTimer::singleShot(60000, [] { require(false, "timeout waiting for the UI"); });
    QTemporaryDir settings;
    require(settings.isValid(), "temporary settings directory");
    app.setOrganizationName("CgcsUiTests");
    app.setApplicationName("CgcsUiTests");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settings.path());
    QApplication::setStyle("Fusion");
    gt::ui::UiScale::instance().initialize(app.primaryScreen());
    gt::ui::UiScale::instance().applyApplicationFont();
    app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());

    const bool english = !qEnvironmentVariableIsSet("CGCS_TEST_ZH");
    QTranslator translator;
    if (english) {
        require(translator.load(":/i18n/cgcs_en.qm"), "embedded English catalog");
        require(app.installTranslator(&translator), "install translator");
        gt::ui::englishUi = true;
    }
    gt::ui::installChineseLocalization(app);
    require(gt::ui::zhText(QStringLiteral("New project")) ==
                (english ? QStringLiteral("New project") : QStringLiteral("新建项目")), "legacy English source");
    const auto mass = gt::ui::displayText(QStringLiteral("一致质量"));
    require(mass == (english ? QStringLiteral("Consistent mass") : QStringLiteral("一致质量")), "mass model");
    const auto instruction = QStringLiteral("必须使用简体中文。");
    const auto prompt = gt::ui::agentInstructions(instruction);
    require(english ? (prompt.contains("English") && !prompt.contains(instruction)) : prompt == instruction,
            "assistant language preference");

    MainWindow window;
    window.setAttribute(Qt::WA_DontShowOnScreen);
    window.resize(1540, 924);
    window.show();
    app.processEvents();
    const auto switches = window.findChildren<QToolButton*>("languageButton");
    require(switches.size() == 1, "one language switch in the main window");
    auto* language = switches.first();
    require(language->isVisible() && language->text() == QStringLiteral("中/EN"), "language switch");
    auto* rail = window.findChild<QWidget*>("utilityRail");
    require(rail && rail->layout() && language->parentWidget() == rail, "language switch in left rail");
    const int index = rail->layout()->indexOf(language);
    require(index > 0 && index == rail->layout()->count() - 1, "language switch at bottom of rail");
    auto* gear = rail->layout()->itemAt(index - 1)->widget();
    require(gear && gear->property("utilityAction").toString() == "viewsettings" &&
                gear->geometry().bottom() < language->geometry().top(),
            "language switch directly below display settings");
    require(language->fontMetrics().horizontalAdvance(language->text()) <= language->contentsRect().width(),
            "language switch label fits");
    auto* run = window.findChild<QToolButton*>("topRunButton");
    require(run && run->text() == (english ? QStringLiteral("Run") : QStringLiteral("运行")), "run button");
    QTimer::singleShot(0, [] {
        auto* dialog = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
        require(dialog && dialog->button(QMessageBox::Yes), "confirm language switch");
        dialog->button(QMessageBox::Yes)->click();
    });
    language->click();
    require(QSettings().value("ui/language").toString() == (english ? "zh" : "en"), "save preference");
    require(gt::ui::isEnglish() == english, "switch only on restart");

    QLineEdit userName;
    userName.setText(QStringLiteral("节点"));
    userName.setAttribute(Qt::WA_DontShowOnScreen);
    userName.show();
    app.processEvents();
    require(userName.text() == QStringLiteral("节点"), "preserve user text");

    auto tabs = window.findChildren<QPushButton*>("workspaceTabButton");
    require(tabs.size() == 4, "all four workspace tabs");
    for (auto* tab : tabs) {
        tab->click();
        app.processEvents();
        QTextStream(stdout) << tab->text() << Qt::endl;
    }
    tabs[1]->click();
    auto* tools = window.findChild<QToolButton*>("topToolboxActionButton");
    require(tools, "toolbox");
    tools->click();
    app.processEvents();
    bool hasReport = false;
    for (auto* w : window.findChildren<QWidget*>()) {
        if (w->property("toolboxSearchText").toString().contains("calculation report")) hasReport = true;
    }
    require(hasReport == !english, "report visibility");
    tools->click();
    auto* assistant = window.findChild<QToolButton*>("topAiActionButton");
    require(assistant, "AI panel");
    assistant->click();
    app.processEvents();
    assistant->click();

    if (qEnvironmentVariableIsSet("CGCS_TEST_EXAMPLES")) {
        QDir examples(qEnvironmentVariable("CGCS_TEST_EXAMPLES"));
        for (auto name : {"01-Robot.cgcs", "02-Frame.cgcs", "03-Membrane.cgcs"}) {
            QString error;
            require(window.loadProjectFromPath(examples.filePath(name), &error), name);
            tabs[3]->click();
            app.processEvents();
            tabs[1]->click();
            QTextStream(stdout) << name << " OK" << Qt::endl;
        }
    }
    QTextStream(stdout) << "OK " << (english ? "en" : "zh") << Qt::endl;
    return 0;
}
