#include "MainWindow.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QJsonArray>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace {
template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) \
    struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &MainWindow::Field>;
ACCESS(Model, gt::model::GuiModel MainWindow::*, guiModel_)
ACCESS(Dirty, bool MainWindow::*, projectDirty_)
ACCESS(Active, bool MainWindow::*, formatBrushActive_)
ACCESS(Activate, void(MainWindow::*)(), handleFormatBrush)
ACCESS(Apply, void(MainWindow::*)(const QVector<int>&, const QVector<int>&), applyFormatBrushToPicked)
ACCESS(Select, void(MainWindow::*)(const QVector<ModelTreeModel::ItemRef>&, bool, bool), selectModelTreeItems)
ACCESS(Undo, void(MainWindow::*)(), handleUndoModelling)
#undef ACCESS

using namespace gt::model;
using gt::math::Vector3;
using gt::io::ProjectFileService;
int checks = 0;
void check(bool ok, const char* message) {
    ++checks;
    if (!ok) throw std::runtime_error(message);
}
bool near(double a, double b, double tolerance = 1e-10) {
    return std::abs(a - b) <= tolerance * std::max({1.0, std::abs(a), std::abs(b)});
}
GeneralizedNode node(int id, double x, double y) {
    GeneralizedNode result;
    result.id = id; result.name = QString::number(id); result.kind = "Single node";
    result.subnodes.push_back({id, "P1", QVector3D(x, y, 0), Vector3(x, y, 0), true});
    return result;
}
Element line(int id, int first, int type, double e, double area, double density, double length) {
    Element result;
    result.id = id; result.name = QString::number(id); result.role = "Cable";
    result.subnodeIds = {first, first + 1}; result.analysisType = type;
    result.elasticModulus = e; result.area = area; result.density = density;
    result.restLength = length; result.forceValue = 42 + id;
    result.sectionLibraryKind = "custom"; result.sectionName = "Section " + result.name;
    result.sectionParameters = QJsonObject{{"fixture", id}};
    return result;
}
GuiModel fixture(bool zeroDensity = false) {
    std::vector<GeneralizedNode> nodes = {node(1, 0, 0), node(2, 2, 0),
        node(3, 0, 1), node(4, 5, 1), node(5, 0, 2), node(6, 2, 2),
        node(7, 0, 3), node(8, 5, 3), node(9, 0, 4), node(10, 3, 4),
        node(11, 0, 5), node(12, 7, 5)};
    std::vector<Element> elements = {line(11, 1, 1, 1000, .02, 2, 1.8),
        line(21, 3, 0, 3000, .04, 7, 5),
        line(12, 5, 0, 2000, .03, zeroDensity ? 0 : 3, 2),
        line(22, 7, 1, 4000, .05, 9, 4.5)};
    BeamElement source;
    source.id = 31; source.name = "Source beam";
    source.startSubnodeId = 9; source.endSubnodeId = 10;
    source.referenceStart = Vector3(0, 4, 0); source.referenceEnd = Vector3(3, 4, 0);
    source.elasticModulus = 5000; source.area = .06; source.density = 4;
    source.inertiaY = .002; source.inertiaZ = .003; source.torsionConstant = .004;
    source.sectionLibraryKind = "custom"; source.sectionName = "Beam source";
    source.sectionParameters = QJsonObject{{"fixture", 31}};
    auto target = source;
    target.id = 32; target.name = "Target beam";
    target.startSubnodeId = 11; target.endSubnodeId = 12;
    target.referenceStart = Vector3(0, 5, 0); target.referenceEnd = Vector3(7, 5, 0);
    target.elasticModulus = 9000; target.area = .09; target.density = 11;
    target.inertiaY = .02; target.inertiaZ = .03; target.torsionConstant = .04;
    target.sectionName = "Beam target"; target.sectionParameters = QJsonObject{{"fixture", 32}};
    GuiModel model;
    model.replaceData(nodes, elements, {}, {}, {}, {}, {}, {}, {}, {}, {source, target});
    return model;
}
QJsonObject item(const QJsonObject& model, const char* array, int id) {
    for (const auto& value : model.value(QLatin1String(array)).toArray()) {
        const auto object = value.toObject();
        if (object.value("id").toInt() == id) return object;
    }
    throw std::runtime_error("fixture item not serialized");
}
double endpointWeight(const GuiModel& model, int nodeId) {
    double z = 0;
    for (const auto& load : model.loads()) if (load.targetSubnodeId == nodeId) z += load.force.z();
    return z;
}
void uiCase(QApplication& app, const QString& path, int sourceId, int targetId, bool beam) {
    MainWindow window;
    struct CleanClose {
        MainWindow& window;
        ~CleanClose() { window.*member(Dirty{}) = false; window.close(); }
    } cleanup{window};
    QString error;
    check(window.loadProjectFromPath(path, &error), "load isolated fixture");
    window.show(); app.processEvents();
    auto& model = window.*member(Model{});
    const auto before = ProjectFileService::modelObject(model);
    const auto kind = beam ? ModelTreeModel::ItemKind::BeamElement : ModelTreeModel::ItemKind::Element;
    (window.*member(Select{}))({{kind, sourceId}}, true, false);
    (window.*member(Activate{}))();
    check(window.*member(Active{}), "original format brush activates from selection");
    // Include the source in a pick to exercise the original self-copy exclusion.
    (window.*member(Apply{}))(beam ? QVector<int>{} : QVector<int>{sourceId, targetId},
                             beam ? QVector<int>{sourceId, targetId} : QVector<int>{});
    const auto after = ProjectFileService::modelObject(model);
    check(after != before, "brush changes target");
    const char* family = beam ? "beamElements" : "elements";
    check(item(after, family, sourceId) == item(before, family, sourceId), "brush leaves source unchanged");
    check(after.value("generalizedNodes") == before.value("generalizedNodes"), "brush preserves node geometry");
    if (beam) {
        const auto& source = *model.findBeamElement(sourceId);
        const auto& target = *model.findBeamElement(targetId);
        check(near(target.elasticModulus, source.elasticModulus), "beam copies elastic modulus");
        check(near(target.density, source.density), "beam copies density");
        check(near(target.area, source.area), "beam preserves area copy");
        check(near(target.inertiaY, source.inertiaY) && near(target.inertiaZ, source.inertiaZ)
              && near(target.torsionConstant, source.torsionConstant), "beam preserves section property copy");
        check(target.sectionName == source.sectionName && target.sectionParameters == source.sectionParameters,
              "beam preserves section metadata copy");
        check(target.startSubnodeId == 11 && target.endSubnodeId == 12
              && target.referenceStart == Vector3(0, 5, 0) && target.referenceEnd == Vector3(7, 5, 0),
              "beam preserves connection and reference geometry");
        check(near(endpointWeight(model, 11), -.5 * 4 * .06 * 7 * 9.81, 1e-6), "beam self weight updates");
    } else {
        const auto& source = *model.findElement(sourceId);
        const auto& target = *model.findElement(targetId);
        check(near(target.elasticModulus, source.elasticModulus), "line copies elastic modulus");
        check(near(target.density, source.density), "line copies density including zero");
        check(near(target.area, source.area) && target.analysisType == source.analysisType, "line preserves area and type copy");
        check(near(target.stiffness, source.elasticModulus * source.area), "line recomputes EA");
        check(near(target.rhoOverE, source.density / source.elasticModulus), "line recomputes rho over E");
        check(target.sectionName == source.sectionName && target.sectionParameters == source.sectionParameters,
              "line preserves section metadata copy");
        check(target.subnodeIds == (targetId == 21 ? std::vector<int>{3, 4} : std::vector<int>{7, 8}),
              "line preserves connectivity");
        if (source.analysisType == 1) {
            check(near(initialStrainFromRestLength(model.sequenceLengthPrecise(target.subnodeIds), target.restLength),
                       initialStrainFromRestLength(model.sequenceLengthPrecise(source.subnodeIds), source.restLength)),
                  "line copies strain using target length");
        } else check(near(target.forceValue, source.forceValue), "type zero preserves initial force copy");
        const double length = target.restLength > 0 ? target.restLength : model.sequenceLengthPrecise(target.subnodeIds);
        check(near(endpointWeight(model, target.subnodeIds.front()), -.5 * source.density * source.area * length * 9.81, 1e-6),
              "line self weight updates including zero removal");
    }
    if (auto* focus = QApplication::focusWidget()) focus->clearFocus();
    window.setFocus(); (window.*member(Undo{}))();
    check(ProjectFileService::modelObject(model) == before, "undo restores complete model including self weight");
}
} // namespace

int main(int argc, char** argv) {
    QSurfaceFormat format; format.setVersion(2, 1); format.setProfile(QSurfaceFormat::CompatibilityProfile);
    QSurfaceFormat::setDefaultFormat(format);
    QApplication app(argc, argv);
    app.setOrganizationName("CGCS-tests"); app.setApplicationName("format-brush-material");
    QTemporaryDir temporary;
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, temporary.path());
    app.setStyle("Fusion"); gt::ui::UiScale::instance().initialize();
    app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());
    QTextStream out(stdout); int failures = 0;
    auto run = [&](const char* name, const std::function<void()>& test) {
        try { test(); out << "PASS " << name << Qt::endl; }
        catch (const std::exception& error) { ++failures; out << "FAIL " << name << ": " << error.what() << Qt::endl; }
    };
    run("explicit zero density", [] {
        auto model = fixture(); LineElementBatchUpdate update;
        update.overwriteDensity = true; update.density = 0;
        check(model.updateLineElementsBatch({21}, update) == 1, "zero density update succeeds");
        check(model.findElement(21)->density == 0 && model.findElement(21)->rhoOverE == 0,
              "zero density must not restore stale rhoOverE");
        check(endpointWeight(model, 3) == 0, "zero density removes previous self weight");
    });
    run("E only retains physical density", [] {
        auto model = fixture(); LineElementBatchUpdate update;
        update.overwriteElasticModulus = true; update.elasticModulus = 6000;
        check(model.updateLineElementsBatch({21}, update) == 1, "E only update succeeds");
        const auto& element = *model.findElement(21);
        check(near(element.density, 7), "E only update preserves density");
        check(near(element.rhoOverE, 7. / 6000), "E only update recalculates rhoOverE");
        check(near(element.stiffness, 6000 * .04), "E only update recalculates EA");
    });
    const QString path = temporary.filePath("fixture.cgcs"); QString error;
    if (!ProjectFileService::saveGuiModel(path, fixture(true), &error)) {
        out << "FAIL fixture save: " << error << Qt::endl; return 1;
    }
    run("UI line strain", [&] { uiCase(app, path, 11, 21, false); });
    run("UI line force and zero density", [&] { uiCase(app, path, 12, 22, false); });
    run("UI beam", [&] { uiCase(app, path, 31, 32, true); });
    out << "checks=" << checks << " failed_cases=" << failures << Qt::endl;
    return failures == 0 ? 0 : 1;
}
