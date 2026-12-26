// Run via tests/run_solid_modeling_integration_tests.py --source
// tests/AiLoadDisplacementTests.cpp
#include "MainWindow.h"
#include "ui/UiScale.h"
#include <QDir>
#include <QMessageBox>
#include <QTimer>
#include <cmath>

#include <QApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSettings>
#include <QTemporaryDir>

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

template <class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field)                                                                                 \
    struct Name {                                                                                                 \
        using type = Type;                                                                                        \
        friend type member(Name);                                                                                 \
    };                                                                                                            \
    template struct Access<Name, &Field>;
ACCESS(Model, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(Save, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
#undef ACCESS
int checks = 0;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

gt::ai::ToolResult tool(MainWindow& window, const QString& name, const QJsonObject& parameters = {}) {
    return (window.*member(Registry{})).execute({name, parameters});
}

std::string text(const gt::ai::ToolResult& result) {
    return (result.message + QStringLiteral(" ") +
            QString::fromUtf8(QJsonDocument(result.data).toJson(QJsonDocument::Compact)).left(4000))
        .toStdString();
}

QJsonObject call(MainWindow& w, const QString& name, const QJsonObject& p = {}) {
    auto r = tool(w, name, p);
    if (!r.ok)
        std::cerr << text(r) << std::endl;
    check(r.ok, name.toStdString());
    return r.data;
}

using Obj = QJsonObject;
using Arr = QJsonArray;

void test() {
    MainWindow win;
    auto& model = win.*member(Model{});
    model.clear();
    model.addSingleNode("固定端", {}, 1.);
    model.addSingleNode("加载端", {1, 0, 0}, 1.);
    const int a = model.generalizedNodes().at(0).subnodes.at(0).id;
    const int b = model.generalizedNodes().at(1).subnodes.at(0).id;
    check(model.addElement("轴向拉杆", a, b, 1, "Bar", 10000., 1.) > 0, "rod EA=10000 N, L=1 m");
    check(model.addSupportConstraint("固定", a, {true, true, true}, {}) > 0, "fixed end");
    check(model.addSupportConstraint("轴向导向", b, {false, true, true}, {}) > 0, "axial guide");
    const int group = model.addLoadGroup("轴向拉伸");
    const int load = model.addPointLoad("端部拉力 100 N", b, group, {100, 0, 0});
    check(group > 0 && load > 0, "point load");
    const auto created = call(win, "analysis.create_static_task",
                              {{"name", "拉杆荷载–位移 · 100 N"},
                               {"considerLoads", true},
                               {"considerSelfWeight", false},
                               {"activeLoadGroupIds", Arr{group}},
                               {"loadSteppingEnabled", true},
                               {"stepCount", 10},
                               {"steppedLoadGroupIds", Arr{group}}});
    const int task = created["taskId"].toInt();
    check(task > 0, "static task created");
    call(win, "analysis.run_task", {{"taskId", task}});
    const QString fd = "post.read_result_steps";
    const Obj catalog = call(win, fd, {{"taskId", task}, {"forceDisplacement", "catalog"}});
    const int frames = catalog["frameCount"].toInt();
    check(frames >= 10 && catalog["nodes"].toArray().size() == 2, "stepped history and two subnodes");
    const auto external = QString("external:%1").arg(b);
    const auto point = QString("point:%1").arg(load);
    const auto resultant = QString("group:%1").arg(group);
    QStringList keys;
    for (const auto& src : catalog["forces"].toArray())
        keys.append(src.toObject()["key"].toString());
    check(keys.contains(external) && keys.contains(point) && keys.contains(resultant),
          "node, point and load-group sources available");
    auto read = [&](MainWindow& w, const QString& source, const QString& x, const QString& y, int xs = 1,
                    int ys = 1) {
        Obj selection{{"nodeId", b},         {"referenceId", a}, {"component", x}, {"forceKey", source},
                      {"forceComponent", y}, {"xSign", xs},      {"ySign", ys}};
        const Obj data = call(w, fd, {{"taskId", task}, {"forceDisplacement", "curve"}, {"selection", selection}});
        check(data["xUnit"] == "m" && data["yUnit"] == "N" && data["rowsCount"].toInt() == frames, "SI curve");
        return data["rows"].toArray();
    };
    auto near = [](const QJsonValue& value, double expected, double tol = 1.e-7) {
        return value.isDouble() && std::abs(value.toDouble() - expected) < tol;
    };
    const Arr rows = read(win, external, "x", "x");
    double prev = -1.;
    for (const auto& entry : rows) {
        const auto row = entry.toArray();
        const double lambda = row.at(2).toDouble();
        check(lambda > prev && near(row.at(1), 100. * lambda) && near(row.at(0), .01 * lambda, 1.e-6),
              "each frame satisfies F = 100 lambda and u = FL/EA");
        prev = lambda;
    }
    check(near(rows.last().toArray().at(1), 100.) && near(rows.last().toArray().at(0), .01, 1.e-6),
          "terminal force 100 N and displacement 10 mm");
    auto reversed = read(win, point, "x", "x", -1, 1).last().toArray();
    check(near(reversed[0], -.01, 1.e-6) && near(reversed[1], 100.), "reverse displacement only");
    auto inverted = read(win, resultant, "x", "x", 1, -1).last().toArray();
    check(near(inverted[0], .01, 1.e-6) && near(inverted[1], -100.), "reverse force only");
    auto transverse = read(win, external, "y", "x").last().toArray();
    check(near(transverse[0], 0., 1.e-6) && near(transverse[1], 100.), "independent displacement component");
    auto orthogonal = read(win, external, "x", "z").last().toArray();
    check(near(orthogonal[0], .01, 1.e-6) && near(orthogonal[1], 0.), "independent force component");

    const auto dir = qEnvironmentVariable("CGCS_LAB_DIR");
    if (!dir.isEmpty()) {
        check(QDir().mkpath(dir), "output directory");
        const auto file = QDir(dir).filePath("External.cgcs");
        check((win.*member(Save{}))(file), "save solved rod");
        MainWindow reopened;
        QString error;
        check(reopened.loadProjectFromPath(file, &error), "reopen solved rod");
        const auto last = read(reopened, external, "x", "x").last().toArray();
        check(near(last[0], .01, 1.e-6) && near(last[1], 100.), "reopened curve matches endpoint");
    }
    std::cout << "External load-displacement checks passed. F=100 N, u=0.01 m." << std::endl;
}
} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTemporaryDir temp;
    app.setOrganizationName("CgcsChecks");
    app.setApplicationName("LoadDisplacementTest");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, temp.path());
    gt::ui::UiScale::instance().initialize();
    QTimer guard;
    QObject::connect(&guard, &QTimer::timeout, []() {
        for (auto* w : QApplication::topLevelWidgets()) {
            if (auto* box = qobject_cast<QMessageBox*>(w); box && box->isVisible()) {
                std::cerr << box->text().toStdString() << std::endl;
                std::_Exit(3);
            }
        }
    });
    guard.start(100);
    try {
        test();
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        std::_Exit(1);
    }
    std::_Exit(0);
}
