// Run via tests/run_solid_modeling_integration_tests.py --source tests/AiLineElementInputsTests.cpp
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QSettings>
#include <QTemporaryDir>

#include <array>
#include <cstdlib>
#include <iostream>
#include <vector>
#include <stdexcept>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(WindowModel, gt::model::GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(Route, QStringList (MainWindow::*)(const QString&, const QStringList&) const, MainWindow::aiGuidePacksForRequest)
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
    return (result.message + QStringLiteral(" ")
            + QString::fromUtf8(QJsonDocument(result.data).toJson(QJsonDocument::Compact)).left(4000))
        .toStdString();
}

// Creates corner nodes and returns their subnode ids.
std::vector<int> corners(MainWindow& window, const std::vector<std::array<double, 3>>& points) {
    QJsonArray nodes;
    for (const auto& p : points) {
        nodes.push_back(QJsonObject{{QStringLiteral("x"), p[0]}, {QStringLiteral("y"), p[1]}, {QStringLiteral("z"), p[2]}});
    }
    const auto result = tool(window, QStringLiteral("model.create_single_nodes"), {{QStringLiteral("nodes"), nodes}});
    check(result.ok, "corner nodes created: " + text(result));
    std::vector<int> subnodeIds;
    for (const QJsonValue& value : result.data.value(QStringLiteral("created")).toArray()) {
        subnodeIds.push_back(value.toObject().value(QStringLiteral("subnodeId")).toInt());
    }
    return subnodeIds;
}

void testLineRouting(MainWindow& window) {
    auto linePacks = [&](const QString& request) {
        return (window.*member(Route{}))(request, {}).count(QStringLiteral("line_elements"));
    };
    for (const auto* request : {"创建拉索", "建一根杆", "修改撑杆", "压杆", "拉杆", "连杆", "杆单元",
                                "创建线单元", "Strut", "line element", "model.update_line_elements", "索和撑杆"}) {
        check(linePacks(QString::fromUtf8(request)) == 1, std::string("load one line guide: ") + request);
    }
    check(linePacks(QStringLiteral("建立梁单元")) == 0 && linePacks(QStringLiteral("修改膜单元")) == 0,
          "beam and membrane alone do not trigger the line guide");
}

void checkControlFields(const QJsonObject& properties) {
    auto description = [&](const QString& field) {
        return properties.value(field).toObject().value("description").toString();
    };
    check(description("analysisType").contains("initialStrain") && description("analysisType").contains("forceValue"),
          "analysisType documents both choices");
    check(description("initialStrain").contains("forceValue") && description("forceValue").contains("initialStrain"),
          "each control field identifies its incompatible peer");
}

void testLineInputs(MainWindow& window) {
    const QString name = QStringLiteral("model.create_line_elements");
    const auto& registry = window.*member(Registry{});
    const auto* spec = registry.find(name);
    check(spec != nullptr, "line creation tool registered");
    const auto definition = gt::ai::nativeToolDefinitions({*spec}, true).first().toObject();
    const auto ids = corners(window, {{0,0,0}, {1,0,0}, {2,0,0}});
    const auto& model = window.*member(WindowModel{});
    const QJsonObject strain{{"subnodeIds", QJsonArray{ids.at(0),ids.at(1)}}, {"initialStrain", 0.001}};
    const QJsonObject force{{"subnodeIds", QJsonArray{ids.at(1),ids.at(2)}}, {"analysisType",0}, {"forceValue", 1000}};
    auto create = [&](const QJsonArray& items) {
        return tool(window, name, {{"elements", items}});
    };
    auto padded = force;
    padded.insert("initialStrain", 0);
    const auto conflict = create({strain, padded});
    check(!conflict.ok && model.elements().empty(), "no partial write on mixed input: " + text(conflict));
    auto other = strain;
    other.insert("forceValue", 1000);
    const auto ambiguous = create({other});
    check(!ambiguous.ok && model.elements().empty(), "nonzero conflict is not silently discarded");
    const auto good = create({strain, force});
    check(good.ok && model.elements().size() == 2, "different types allowed in one batch: " + text(good));
    check(model.elements()[0].analysisType == 1 && model.elements()[1].analysisType == 0
          && model.elements()[1].forceValue == 1000, "default type and specified force preserved");
    check(definition.value("strict") == QJsonValue(false), "Responses keeps optional fields optional");
    const auto* update = registry.find(QStringLiteral("model.update_line_elements"));
    check(update && gt::ai::nativeToolDefinitions({*update}, true).first().toObject().value("strict") == QJsonValue(false),
          "Responses update permits optional inputs");
    const auto createFields = definition.value("parameters").toObject().value("properties").toObject()
                                  .value("elements").toObject().value("items").toObject().value("properties").toObject();
    checkControlFields(createFields);
    checkControlFields(update->parametersSchema.value("properties").toObject());
    check(update->description.contains(QStringLiteral("分批")) && update->description.contains(QStringLiteral("材料")),
          "update describes mixed types and material-only edits");
    const auto chat = gt::ai::nativeToolDefinitions({*spec}, false).first().toObject().value("function").toObject();
    check(!chat.contains("strict") && chat.value("parameters") == definition.value("parameters"),
          "chat keeps original protocol and same parameter schema");
    check(conflict.data.value("retryable").toBool() && conflict.message.contains("elements[1]")
          && conflict.message.contains("initialStrain"), "second item identified for correction");
    check(ambiguous.message.contains("elements[0]") && ambiguous.message.contains("forceValue"),
          "default type conflict identified");
}
} // namespace

int main(int argc, char** argv) {
    std::cout << std::unitbuf;
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AiLineElementInputs"));
    QCoreApplication::setApplicationName(QStringLiteral("AiLineElementInputs"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();

    try {
        MainWindow window;
        testLineRouting(window);
        testLineInputs(window);
        std::cout << "Passed " << checks << " checks." << std::endl;
    } catch (const std::exception& ex) {
        std::cout << "FAILED: " << ex.what() << std::endl;
        std::_Exit(1);
    }
    std::_Exit(0);
}
