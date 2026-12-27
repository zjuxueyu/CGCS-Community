// tests/run_solid_modeling_integration_tests.py --source tests/PulleyInitialStrainTests.cpp
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/ModelContactOptions.h"
#include "analysis/SensitivityAnalysisService.h"
#include "io/ProjectFileService.h"
#include "model/LineElementLength.h"
#include "model/ModelContact.h"
#include "rendering/CompoundMesh.h"

#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::model;
using A = QJsonArray;
using O = QJsonObject;
constexpr double EA = 1.e8;
constexpr double strain = 2.e-6;

void require(bool ok, const char* why) {
    if (!ok) throw std::runtime_error(why);
}

void near(double a, double b, double tolerance = 1.e-12) {
    if (!(std::abs(a - b) < tolerance))
        throw std::runtime_error("Got " + std::to_string(a) + ", expected " + std::to_string(b));
}

// A and B are at (-1,0), (1,0) in ZY and C is at (0,1).
// The optional tails leave the plane and have lengths 0.5 and 0.75.
double expected(double radius, bool tails) {
    return 2. * std::sqrt(2. - radius * radius)
        + radius * (std::numbers::pi / 2. + 2. * std::asin(radius / std::sqrt(2.)))
        + (tails ? 1.25 : 0.);
}

O route(int id, double radius) {
    return {{"elementId", id}, {"radius", radius}, {"plane", "ZY"}, {"side", 1}};
}

void test(bool tails) {
    GuiModel m;
    std::vector<int> ids;
    auto site = [&](QVector3D p) {
        m.addSingleNode("site", p, 1.);
        ids.push_back(m.generalizedNodes().back().subnodes.front().id);
    };
    if (tails) site({.5f, 0, -1});
    site({0, 0, -1});
    site({0, 1, 0});
    site({0, 0, 1});
    if (tails) site({-.75f, 0, 1});
    const double polyline = expected(0., tails);
    const int id = m.addElement("cable", ids, 1, "Cable", EA, polyline / (1. + strain));
    const int other = m.addElement("same sites", ids, 1, "Cable", EA, polyline / (1. + strain));
    require(id > 0 && other > 0, "Cannot add test cables");
    auto current = [&]() { return m.lineElementLengthPrecise(*m.findElement(id)); };
    auto epsilon = [&]() { return initialStrainFromRestLength(current(), m.findElement(id)->restLength); };
    auto path = [&]() {
        return gt::rendering::compound::route(m, *m.findElement(id), [&](int siteId, QVector3D* xyz) {
            *xyz = m.findSubnode(siteId)->localCoord;
            return true;
        });
    };
    auto change = [&](const A& rows) {
        QString error;
        if (!setModelContactOptions(m, {{"pulleys", rows}}, &error))
            throw std::runtime_error(error.toStdString());
    };
    change({route(id, .25)});
    near(current(), expected(.25, tails));
    require(path().size() == (tails ? 37 : 35), "Explicit pulley not drawn");
    near(epsilon(), strain);
    near(m.lineElementLengthPrecise(*m.findElement(other)), polyline);
    near(m.sequenceLengthPrecise(ids), polyline);
    change({route(id, .125)});
    near(current(), expected(.125, tails));
    near(epsilon(), strain);

    const double saved = m.findElement(id)->restLength;
    QString error;
    require(!retensionForPulleyEdit(m, {{"pulleys", A{route(id, .25), route(other, 2.)}}}, &error),
            "Invalid anchor accepted");
    near(m.findElement(id)->restLength, saved);
    change({});
    near(current(), polyline);
    near(epsilon(), strain);
    require(setModelContactOptions(m, {}, &error), "Cannot restore inherited settings");

    const O section{{"pulleyRadius", .25}, {"pulleyPlane", "ZY"}, {"pulleySide", 1}};
    require(m.setLineElementSection(id, "cable", "fixture", section), "Missing pulley section");
    LineElementBatchUpdate update;
    update.overwriteInitialStrain = true;
    update.initialStrain = strain;
    require(m.updateLineElementsBatch({id, other}, update) == 2, "Batch strain failed");
    near(m.findElement(id)->restLength, expected(.25, tails) / (1. + strain));
    near(m.findElement(other)->restLength, polyline / (1. + strain));
    update.overwriteSection = true;
    update.sectionParameters = {{"shape", "circular"}, {"outerDiameter", .002}};
    require(m.updateLineElementsBatch({id}, update) == 1, "Section edit failed");
    near(current(), expected(.25, tails));
    near(epsilon(), strain);

    for (const int siteId : ids)
        require(m.addSupportConstraint("fixed", siteId, {true, true, true}, {}) > 0, "Fixed point rejected");
    const auto t = FormFindingModelBuilder::build(m);
    require(t.pulleys.size() == 1, "Form finding missed the element pulley");
    const auto sys = CasadiEquilibriumSystemBuilder::build(t);
    const auto frame = buildResultFrame(t, sys.coordinateFunction, sys.initialGuess, sys.dofNumber);
    near(pulleyCableLengthAt(frame, id), current());
    near(frame.elementForces.at(0), strain * EA, 1.e-6);
    near(frame.elementForces.at(1), strain * EA, 1.e-6);
    const auto gradient = SensitivityAnalysisService::analyze(
        frame, {{"lineInitialStrain", id}}, {{"lineInternalForce", id}});
    require(gradient.success, "Pulley strain gradient failed");
    near(gradient.parameterValues(0), strain);
    near(gradient.baseResponses(0), strain * EA, 1.e-6);
    near(gradient.responseExplicitSensitivity(0, 0), EA, 1.e-4);

    const O task{{"pulleys", A{route(other, .5)}}};
    const auto inherited = resolvedModelContactOptions(m, task).value("pulleys").toArray();
    require(inherited.size() == 2, "Task did not inherit missing pulley IDs");
    near(inherited.at(0).toObject().value("radius").toDouble(), .5);
    near(inherited.at(1).toObject().value("radius").toDouble(), .25);
    change({route(other, .125)});
    near(current(), polyline);
    require(path().empty(), "Deleted pulley still drawn from section");
    near(epsilon(), strain);
    change({});
    require(resolvedModelContactOptions(m, task).value("pulleys").toArray().isEmpty(), "Cleared pulley reappeared");
    near(current(), polyline);
    change({route(id, .125)});
    const auto rows = resolvedModelContactOptions(m, task).value("pulleys").toArray();
    require(rows.size() == 1, "Model replacement left stale task pulley");
    near(rows.at(0).toObject().value("radius").toDouble(), .125);
    near(current(), expected(.125, tails));
    const auto points = path();
    require(!points.empty(), "Edited pulley not drawn");
    near((points.at(tails ? 2 : 1) - QVector3D(0, 1, 0)).length(), .125, 1.e-6);
    near(epsilon(), strain);
    const auto oldRest = m.findElement(id)->restLength;
    GuiModel restored;
    if (!gt::io::ProjectFileService::loadModelObject(gt::io::ProjectFileService::modelObject(m), restored, &error))
        throw std::runtime_error(error.toStdString());
    near(restored.findElement(id)->restLength, oldRest);
    near(restored.lineElementLengthPrecise(*restored.findElement(id)), expected(.125, tails));
    require(setModelContactOptions(m, {{"pulleys", A{route(id, .25)}}}, &error, false),
            "Restoring legacy settings failed");
    near(m.findElement(id)->restLength, oldRest);
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        test(false);
        test(true);
        std::cout << "Pulley initial strain tests passed.\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << ex.what() << '\n';
        return 1;
    }
}
