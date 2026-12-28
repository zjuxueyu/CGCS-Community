// tests/run_solid_modeling_integration_tests.py --source tests/PassiveGuideContactTests.cpp
// Two guided cubes produce several parallel contact rows after support
// elimination. Exercise the real automatic collision and Newmark paths.
#include "analysis/DynamicAnalysisService.h"
#include "analysis/JointDriveTasks.h"

#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;

void require(bool ok, const char* why) {
    if (!ok) throw std::runtime_error(why);
}

int base(const SolverTables& tables, int id) {
    for (const auto& body : tables.bodyRecords)
        if (body.nodeId == id && body.baseIndex >= 0) return body.baseIndex;
    throw std::runtime_error("missing body translation");
}

void collide(double dt, bool redundant = false) {
    gt::model::GuiModel model;
    FormFindingOptions form;
    form.considerLoads = form.considerSelfWeight = form.considerGroundContact = false;
    DynamicAnalysisOptions opt;
    opt.analysisType = "impact";
    opt.startFromCurrentState = true;
    opt.considerStaticLoads = false;
    opt.useJointMotors = false;
    opt.rigidBodyContact = true;
    opt.autoContactTimeStep = false;
    opt.timeStep = dt;
    opt.totalTime = .055;
    opt.outputEveryNSteps = 1;

    constexpr double side = .125;
    const auto guided = [&](const char* name, float height, float mass) {
        const int id = model.addCuboidNode(name, {0, 0, height}, side, side, side, mass);
        require(id > 0, "cuboid creation failed");
        const auto& pin = model.findGeneralizedNode(id)->subnodes.front();
        require(model.addSupportConstraint("Z guide", pin.id, {true, true, false},
                                           pin.localCoord, {true, true, true}) > 0,
                "passive guide creation failed");
        if (redundant) {
            // These are geometrically distinct attachment points on a
            // rotation-locked body. All four equations are already implied.
            for (const int i : {1, 2}) {
                const auto site = model.findGeneralizedNode(id)->subnodes.at(i);
                require(model.addSupportConstraint("extra", site.id, {true, true, false},
                                                   site.localCoord, {false, false, false}) > 0,
                        "additional guide failed");
            }
        }
        return id;
    };
    const int anvil = guided("slider", .0625f, 2.f);
    const int hammer = guided("hammer", .21875f, 1.f);
    // Seed the few micrometres/second of transverse drift observed in the
    // guided drop. The guide must cancel it without changing axial momentum.
    const int pin = model.findGeneralizedNode(hammer)->subnodes.front().id;
    opt.resolvedVelocityImpulses.push_back({pin, {6.e-6, -2.e-6, -1.}, 0.});

    auto tables = buildDynamicTables(model, form, opt);
    tables.modelContactOptions["unifiedContact"] = true;
    tables.modelContactOptions["contactRestitution"] = .5;
    require(tables.contactMeshes.size() == 2 && tables.surfaceContacts.isEmpty(),
            "expected two automatic collision bodies");
    const int a = base(tables, anvil), b = base(tables, hammer);
    if (redundant) opt.linearSolver = "lu"; // no diagonal regularization
    const auto result = DynamicAnalysisService::analyze(tables, {}, opt);
    if (redundant) require(result.constraintNumber == 18, "missing redundant guide rows");
    if (!result.completed)
        for (const auto& note : result.warnings) std::cerr << note.toStdString() << '\n';
    require(result.completed && result.completedSteps == result.totalSteps &&
            result.steps.size() > 2, "incomplete guided impact");
    for (const auto& step : result.steps) {
        for (int i : {a, b})
            require(step.velocity.segment<2>(i).norm() < 1.e-9,
                    "unprojected velocity along a restrained direction");
        require(std::abs(2.*step.velocity[a+2] + step.velocity[b+2] + 1.) < 1.e-6,
                "axial momentum changed");
        require(step.displacement[b+2] - step.displacement[a+2] >= side - 1.e-6,
                "guided cubes overlap");
    }
    // An e=0.5 collision of masses 1 and 2 swaps the incident momentum
    // entirely onto the slider, with half the incoming kinetic energy.
    const auto& last = result.steps.back();
    require(std::abs(last.velocity[b+2]) < 1.e-5 &&
            std::abs(last.velocity[a+2] + .5) < 1.e-5 &&
            std::abs(last.kineticEnergy - .25) < 1.e-5, "incorrect guided rebound");
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        collide(.001);
        collide(.0005);
        collide(.001, true);
        collide(.0005, true);
        std::cout << "PASS passive guided contact\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAIL " << e.what() << '\n';
        return 1;
    }
}
