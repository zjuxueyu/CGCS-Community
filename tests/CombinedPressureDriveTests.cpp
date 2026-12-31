// Run via tests/run_solid_modeling_integration_tests.py --source tests/CombinedPressureDriveTests.cpp
#include "analysis/DynamicAnalysisService.h"
#include "analysis/DynamicInflationDrives.h"
#include "analysis/JointDriveTasks.h"

#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using gt::math::Vector3;

void check(bool ok, const char* reason) {
    if (!ok) throw std::runtime_error(reason);
}

void invalid(const SolverTables& tables, const QJsonArray& specs) {
    try {
        DynamicInflationDrives test(tables, specs);
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Invalid pneumatic command accepted");
}

// Small nodal chamber with neither joint motors nor cables. The first knot is
// after t=0, so the initial acceleration must already include its held value.
void tinyChamber() {
    namespace m = gt::model;
    m::GuiModel model;
    constexpr double side = 1./64.;
    int site = 0;
    for (const auto p : {QVector3D(), QVector3D(side,0,0), QVector3D(0,side,0), QVector3D(0,0,side)}) {
        model.addSingleNode("Node", p, 1.f);
        ++site;
        model.addSupportConstraint("Anchor", site, {true,true,site<4}, p);
    }
    std::vector<int> faces;
    for (const auto& face : std::vector<std::vector<int>>{{1,3,2},{1,2,4},{1,4,3},{2,3,4}})
        faces.push_back(model.addMembraneElement("Face", face, 1, 1000., 0., .3, {}, 0., 1000., 1., 0.));
    const int group = model.addLoadGroup("Air");
    const int load = model.addInflationLoad("Chamber", faces, group, m::InflationPressureMode::ConstantPressure,
        0., 101325., 0., 293.15, 0., m::InflationClosureMode::ClosedSurface, false);
    check(load > 0, "Tiny chamber creation failed");
    auto task = makeJointDriveTask(1, "Air only", model, {});
    task.options.considerSelfWeight = false;
    auto& o = task.dynamicOptions;
    o.useJointMotors = false;
    o.totalTime = o.timeStep = .001;
    o.autoResidualTolerance = false;
    o.robotDynamics["inflationDrives"] = QJsonArray{QJsonObject{{"loadId",load}, {"mode","pressure"},
        {"points",QJsonArray{QJsonValue(QJsonArray{.001,6.})}}}};
    const auto result = DynamicAnalysisService::analyze(buildDynamicTables(model,task.options,o), {}, o);
    check(result.completed && result.steps.size() == 2, "Pressure-only integration failed");
    const int z = result.subnodeToDofBase.at(4)+2;
    check(std::abs(result.steps.front().acceleration[z]-side*side) < 1.e-10,
          "Pressure-only initial acceleration omitted a sub-mN force");
}

// An ideal slider moves the apex of a tetrahedral chamber along +z. A continuous
// cable pulls back through a fixed guide. With kinematics prescribed, changing
// the pressure must change the motor effort by exactly -delta(gauge)/6.
void run(bool sealed) {
    namespace m = gt::model;
    std::vector<m::GeneralizedNode> bodies(2);
    int id = 0;
    for (int i = 0; i < 2; ++i) {
        auto& b = bodies.at(i);
        b.id = i+1;
        b.name = i ? "Slider" : "Base";
        b.kind = "Rigid body";
        b.mass = 2.f;
        for (Vector3 p : std::vector<Vector3>{{0.,0.,0.}, {0.,0.,.125}, {.5,0.,.0625}, {.5,0.,.125}}) {
            if (i) p.z() += .25;
            m::Subnode site;
            site.id = ++id;
            site.name = QString::number(id);
            site.preciseLocalCoord = p;
            site.localCoord = QVector3D(p.x(), p.y(), p.z());
            b.subnodes.push_back(site);
            if (id == 3) break;
        }
    }
    m::GuiModel model;
    model.replaceData(bodies, {}, {}, {}, {}, {}, {});
    model.addSupportConstraint("Base", 1, {true,true,true}, {}, {true,true,true});
    const int joint = model.addPrismaticConstraint("Slide", {1,2,4,5,3,6,7});
    for (const auto p : {QVector3D(.5,0,-.6875), QVector3D(1.5,0,-.6875), QVector3D(.5,1,-.6875)}) {
        model.addSingleNode("Anchor", p, 1.f);
        model.addSupportConstraint("Fixed", ++id, {true,true,true}, p);
    }
    std::vector<int> faces;
    for (const auto& face : std::vector<std::vector<int>>{{8,10,9},{8,9,6},{8,6,10},{9,10,6}}) {
        faces.push_back(model.addMembraneElement("Face", face, 1, 1000., 0., .3, {}, 0., 1000., 1., 0.));
        check(faces.back() > 0, "Membrane creation failed");
    }
    const int cable = model.addElement("Tendon", {9,3,6}, 1, "Cable", 500., 1.5);
    const int group = model.addLoadGroup("Chamber");
    const auto mode = sealed ? m::InflationPressureMode::SealedGas : m::InflationPressureMode::ConstantPressure;
    const int load = model.addInflationLoad("Air", faces, group, mode, 6., 101325., 1./6., 293.15, 1.e-9,
                                            m::InflationClosureMode::ClosedSurface, false);
    check(load > 0 && cable > 0 && joint > 0, "Failed to create slider, tendon or chamber");
    auto task = makeJointDriveTask(1, "Combined drives", model, {});
    task.options.considerSelfWeight = false;
    auto& o = task.dynamicOptions;
    o.timeStep = .001;
    o.totalTime = .012;
    o.outputEveryNSteps = 1;
    o.linearSolver = "lu";
    o.considerCableFriction = true;
    o.cableFrictionMu = .12;
    o.cableDrives.push_back({cable, 0., .008, -.002, {}});
    m::JointMotor motor;
    motor.axis = "translation";
    motor.mode = "ideal";
    motor.enabled = true;
    motor.points = {{0.,0.,0.,0.}, {.008,.001,0.,0.}};
    auto axis = m::jointMotorsToJson({motor}).first().toObject();
    axis["jointId"] = joint;
    o.robotDynamics["jointDrives"] = QJsonArray{axis};
    const double scale = sealed ? 1.e-6 : 1.;
    const QJsonObject air{{"loadId", load}, {"mode", sealed ? "volume_delta" : "pressure"},
        {"points", QJsonArray{QJsonArray{0.,3.*scale}, QJsonArray{.004,12.*scale}, QJsonArray{.008,0.}}}};
    o.robotDynamics["inflationDrives"] = QJsonArray{air};
    // Dynamic tasks do not need to activate the entire static load group.
    const auto tables = buildDynamicTables(model, task.options, o);
    check(tables.inflationLoadRecords.size() == 1, "Chamber was not activated");
    auto bad = air;
    invalid(tables, {air,air});
    bad["loadId"] = load + 123;
    invalid(tables, {bad});
    bad = air;
    bad["mode"] = sealed ? "pressure" : "volume_delta";
    invalid(tables, {bad});
    bad = air;
    bad["points"] = QJsonArray{QJsonArray{.01,0.},QJsonArray{.01,1.}};
    invalid(tables, {bad});
    bad["points"] = QJsonArray{QJsonValue(QJsonArray{0.,-101331.})};
    invalid(tables, {bad});

    const auto solve = [&](const DynamicAnalysisOptions& opts) {
        auto result = DynamicAnalysisService::analyze(tables, {}, opts);
        check(result.completed && result.steps.size() == 13 && result.motorHistory.size() == 1,
              "Combined integration failed");
        check(!result.steps.back().frictionContacts.empty(), "Lost continuous cable friction");
        return result;
    };
    const auto driven = solve(o);
    auto fixedPressure = o;
    fixedPressure.robotDynamics.remove("inflationDrives");
    const auto fixed = solve(fixedPressure);
    auto fixedLength = o;
    fixedLength.cableDrives.clear();
    const auto unreeled = solve(fixedLength);
    const auto& samples = driven.motorHistory.front().samples;
    check(std::abs(samples.back()[2]-.001) < 1.e-8, "Motor lost position");
    check(std::abs(samples.back()[5]-unreeled.motorHistory.front().samples.back()[5]) > .01,
          "Cable command had no effect");
    double error = 0.;
    for (int i = 0; i <= 12; ++i) {
        const auto& frame = driven.steps.at(i);
        const auto& sample = samples.at(i);
        const double offset = scale*(i <= 4 ? 3.+2.25*i : std::max(0.,24.-3.*i));
        const double volume = (1.+sample[2])/6.;
        const auto gauge = [&](double delta) {
            return sealed ? 101331.*(1./6.+delta)/std::hypot(volume,1.e-9)-101325. : 6.+delta;
        };
        int apex = 0;
        for (const auto& f : frame.frameForces)
            if (f.kind == FrameForce::Kind::Pressure && f.a == 6 && f.b == load) {
                ++apex;
                check(std::abs(f.value.z()-gauge(offset)/6.) < 1.e-5, "Wrong pressure force or knot timing");
            }
        check(apex == 1, "Expected one pressure channel at the slider");
        const double difference = sample[5]-fixed.motorHistory.front().samples.at(i)[5];
        error = std::max(error, std::abs(difference+(gauge(offset)-gauge(0.))/6.));
    }
    std::cout << (sealed ? "Volume" : "Pressure") << ", cable and joint: max effort error " << error << " N\n";
    check(error < 1.e-5, "Pressure command and motor reaction disagree");
}
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        run(false);
        run(true);
        tinyChamber();
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
