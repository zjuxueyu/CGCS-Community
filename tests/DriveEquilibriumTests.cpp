// Run with tests/run_solid_modeling_integration_tests.py --source tests/DriveEquilibriumTests.cpp
#include "analysis/DynamicAnalysisService.h"
#include "analysis/JointDriveTasks.h"
#include "analysis/IdealJointDrive.h"
#include "model/GuiModel.h"
#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using gt::model::GuiModel;

void check(bool ok, const char *message) {
    if (!ok) throw std::runtime_error(message);
}
void near(double actual, double reference, double tolerance, const char *message) {
    if (std::abs(actual - reference) <= tolerance) return;
    std::cerr << message << " got " << actual << ", expected " << reference << '\n';
    throw std::runtime_error(message);
}
DynamicAnalysisOptions options() {
    DynamicAnalysisOptions o;
    o.analysisType = "driven";
    o.robotDynamics["quasiStatic"] = true;
    o.startFromCurrentState = o.considerStaticLoads = o.storeDeformedNodeTables = true;
    o.totalTime = .1;
    o.timeStep = .01;
    o.outputEveryNSteps = 3;
    o.maxNewtonIterations = 100;
    o.autoResidualTolerance = false;
    o.residualTolerance = 1.e-8;
    return o;
}

void intervalCount(const SolverTables& tables, DynamicAnalysisOptions o, int node) {
    // The legacy time step is intentionally incompatible with the requested
    // duration. N=11 also gives N*(T/N) != T for T=0.1 in double precision.
    o.timeStep = .2;
    o.robotDynamics["driveStepCount"] = 11;
    int reports = 0;
    o.progressCallback = [&](const DynamicAnalysisProgress& p) {
        check(p.stageKey == "quasi_static" && p.step == ++reports && p.totalSteps == 11, "progress count");
        near(p.progress, double(reports) / 11., 1.e-15, "progress fraction");
        near(p.time, .1 * reports / 11., 1.e-15, "progress time");
        if (p.step == 11) check(p.time == o.totalTime, "progress missed final knot");
        return true;
    };
    const auto r = DynamicAnalysisService::analyze(tables, {}, o);
    check(r.completed && r.totalSteps == 11 && r.completedSteps == 11 && reports == 11, "interval count");
    check(r.timeStepUsed == .1/11. && r.requestedTimeStep == r.timeStepUsed, "wrong derived spacing");
    check(r.steps.size() == 5 && r.steps.front().index == 0 && r.steps.front().time == 0.
          && r.steps.back().index == 11 && r.steps.back().time == o.totalTime, "missing static endpoints");
    for (const auto& frame : r.steps) {
        near(frame.time, .1 * frame.index / 11., 1.e-15, "static sample time");
        near(frame.nodeTable(node-1, 1), 1.-frame.time, 1.e-7, "counted cable increment");
    }
    o.progressCallback = {};
    o.robotDynamics["driveStepCount"] = 1;
    const auto one = DynamicAnalysisService::analyze(tables, {}, o);
    check(one.completed && one.steps.size() == 2 && one.completedSteps == 1 &&
          one.steps.back().time == o.totalTime, "one interval must include both endpoints");
    o.timeStep = .03;
    for (const auto& invalid : QJsonArray{0, -2, 2.5, "5", std::numeric_limits<int>::max()}) {
        o.robotDynamics["driveStepCount"] = invalid;
        bool rejected = false;
        try {
            DynamicAnalysisService::analyze(tables, {}, o);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        check(rejected, "invalid count silently accepted");
    }
    o.robotDynamics.remove("driveStepCount");
    const auto legacy = DynamicAnalysisService::analyze(tables, {}, o);
    check(legacy.completed && legacy.completedSteps == 3 && legacy.timeStepUsed == .03, "legacy step size");
    near(legacy.steps.back().time, .09, 1.e-15, "legacy nearest whole step");
}

void cableAndCancel() {
    GuiModel model;
    model.addSingleNode("base", {}, 1.f);
    model.addSingleNode("free", {1, 0, 0}, 200.f);
    model.addSupportConstraint("base", 1, {true, true, true}, {});
    model.addSupportConstraint("guide", 2, {false, true, true}, {1, 0, 0});
    int id = model.addElement("cable", 1, 2, 1, "Cable", 1000., 1.);
    auto o = options();
    o.cableDrives.push_back({id, 0., .1, -.1, {}});
    const auto tables = buildDynamicTables(model, {}, o);
    intervalCount(tables, o, tables.subnodeIdToSolverId.at(2));
    auto r = DynamicAnalysisService::analyze(tables, {}, o);
    check(r.completed && r.steps.size() == 5 && r.completedSteps == 10 &&
          r.integratorUsed == "quasi_static", "equilibrium output stride");
    for (const auto &frame : r.steps) {
        const auto row = tables.subnodeIdToSolverId.at(2) - 1;
        near(frame.nodeTable(row, 1), 1. - frame.time, 1.e-7, "no inertial lag");
        check(frame.velocity.isZero() && frame.acceleration.isZero() && frame.kineticEnergy == 0.,
              "static frame contains motion");
    }
    o.progressCallback = [](const auto &p) { return p.step < 4; };
    const auto stopped = DynamicAnalysisService::analyze(tables, {}, o);
    check(!stopped.completed && stopped.completedSteps == 4 && stopped.steps.size() == 2,
          "cancellation must stop between committed steps");

    // Guided horizontal motion with 10 N prescribed compression. With
    // sliding established the cable must balance 3 N of Coulomb friction.
    auto floor = tables;
    const int node = tables.subnodeIdToSolverId.at(2);
    floor.groundContactTable.resize(1, 7);
    floor.groundContactTable << node, 2, .01, 1000., 0., 1.e-8, .95;
    o.progressCallback = {};
    o.considerGroundContact = true;
    o.frictionMu = .3;
    const auto rubbing = DynamicAnalysisService::analyze(floor, {}, o);
    check(rubbing.completed, "static ground contact");
    near(rubbing.steps.back().nodeTable(node - 1, 1), .9 * 1.003, 1.e-7, "sliding Coulomb force");
}

QJsonObject support(int id, int site, const QString& axis, const QJsonArray& points) {
    return {{"constraintId", id}, {"subnodeId", site}, {"axis", axis}, {"points", points}};
}

void movingSupports() {
    using A = QJsonArray;
    GuiModel model;
    model.addSingleNode("base", {2, 0, 1}, 1.f);
    model.addSingleNode("slider", {3, 0, 1}, 1.f);
    // The order makes support IDs different from their target node IDs.
    const int slider = model.addSupportConstraint("guide", 2, {false, true, true}, {3, 0, 1});
    const int base = model.addSupportConstraint("anchor", 1, {true, true, true}, {2, 0, 1});
    const int cable = model.addElement("cable", 1, 2, 1, "Cable", 1000., 1.);
    auto o = options();
    o.outputEveryNSteps = 1;
    o.robotDynamics["driveStepCount"] = 10;
    const A lift{A{0., 0.}, A{.08, .006}};
    const auto x = support(base, 1, "X", A{A{0., 0.}, A{.04, .012}, A{.08, 0.}});
    const auto z = support(slider, 2, "Z", lift);
    const A supports{x, z, support(base, 1, "Z", lift), QJsonObject{{"enabled", false}}};
    o.robotDynamics["supportDrives"] = supports;
    const auto tables = buildDynamicTables(model, {}, o);
    const int first = tables.subnodeIdToSolverId.at(1) - 1;
    const int second = tables.subnodeIdToSolverId.at(2) - 1;
    check(tables.constraintTable.rows() == 5, "moving a slider added an unintended support");
    const auto solve = [&]() {
        FrameCoordinates coordinates;
        auto r = DynamicAnalysisService::analyze(tables, {}, o, nullptr, &coordinates);
        check(bool(coordinates), "missing playback coordinate map");
        for (const auto& state : r.steps)
            check(coordinates(state.displacement).isApprox(state.nodeTable.middleCols(1, 3), 1.e-12),
                  "playback differs from stored solver coordinates");
        return r;
    };
    const auto validate = [&](const DynamicAnalysisResult& r, bool dynamic, bool reel) {
        check(r.completed && r.steps.size() == 11, "support history failed");
        for (const auto& state : r.steps) {
            const double t = state.time;
            const double dx = std::max(0., .012 - .3 * std::abs(t - .04));
            const double dz = .075 * std::min(t, .08);
            near(state.nodeTable(first, 1), 2. + dx, 1.e-7, "support X relative to prescribed position");
            for (int row : {first, second}) {
                near(state.nodeTable(row, 2), 0., 1.e-7, "fixed direction moved");
                near(state.nodeTable(row, 3), 1. + dz, 1.e-7, "synchronous support lift");
            }
            if (!dynamic) {
                near(state.nodeTable(second, 1), 3. + dx - (reel ? .1 * t : 0.), 1.e-7,
                     "support and cable increments must combine on free axis");
            } else {
                const int i = r.subnodeToDofBase.at(1);
                if (state.index != 4 && state.index != 8)
                    near(state.velocity[i], t < .04 ? .3 : t < .08 ? -.3 : 0., 1.e-7, "support velocity");
                near(state.acceleration[i], 0., 1.e-6, "linear support acceleration");
            }
        }
    };
    validate(solve(), false, false);
    o.cableDrives.push_back({cable, 0., .1, -.01, {}});
    validate(solve(), false, true);
    o.robotDynamics.remove("quasiStatic");
    const auto mixed = solve();
    validate(mixed, true, true);
    o.cableDrives.clear();
    const auto only = solve();
    validate(only, true, false);
    check(mixed.steps.back().nodeTable(second, 1) < only.steps.back().nodeTable(second, 1) - 1.e-4,
          "moving supports suppressed cable actuation");
    for (const auto& bad : {A{x, x}, A{support(slider, 2, "X", lift)}, A{support(base, 2, "Z", lift)},
                            A{support(base, 1, "Z", A{A{0., 0.}, A{0., 1.}})},
                            A{support(base, 1, "Z", A{A{0., 1.}})}}) {
        o.robotDynamics["supportDrives"] = bad;
        bool rejected = false;
        try {
            DynamicAnalysisService::analyze(buildDynamicTables(model, {}, o), {}, o);
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        check(rejected, "invalid moving support silently accepted");
    }
}

void slidingGuide() {
    GuiModel model;
    int site = 0;
    for (QVector3D p : {QVector3D(), QVector3D(1, 0, 0), QVector3D(1, 1, 0)}) {
        model.addSingleNode(QString::number(++site), p, 1.f);
        model.addSupportConstraint("anchor", site, {true, true, true}, p);
    }
    const int id = model.addElement("guide", std::vector<int>{1, 2, 3}, 1, "Cable", 1000., 2.);
    check(id > 0, "continuous cable fixture");
    auto o = options();
    o.considerCableFriction = true;
    o.cableFrictionMu = .12;
    o.slidingModel = std::make_shared<GuiModel>(model);
    o.cableDrives.push_back({id, 0., .1, -.02, {}});
    const auto tables = buildDynamicTables(model, {}, o);
    auto r = DynamicAnalysisService::analyze(tables, {}, o);
    check(r.completed && r.steps.back().frictionContacts.size() == 1, "missing sliding guide");
    const auto &guide = r.steps.back().frictionContacts.front();
    check(guide.leftForce > guide.rightForce && guide.rightForce > 0. &&
          guide.dissipatedEnergy > 0., "guide slip history");
    near(guide.leftRestLength + guide.rightRestLength, 1.98, 1.e-8, "total material length");
    near(guide.leftForce / guide.rightForce, std::exp(.12 * std::acos(-1.) / 2.), 1.e-6, "capstan limit");
    o.outputEveryNSteps = 1;
    const auto all = DynamicAnalysisService::analyze(tables, {}, o);
    check(all.completed, "full sliding output");
    near(all.steps.back().frictionContacts.front().dissipatedEnergy, guide.dissipatedEnergy, 1.e-10,
         "decimation changed friction history");

    // A command at the far end must reverse the high-tension side. Two
    // independent inlets on one physical line must both contribute material.
    o.robotDynamics["cableDriveSegments"]=QJsonArray{2};
    const auto far=DynamicAnalysisService::analyze(tables, {}, o);
    check(far.completed && far.steps.back().frictionContacts.front().rightForce >
          far.steps.back().frictionContacts.front().leftForce, "wrong driven span");
    o.cableDrives.push_back({id,0.,.1,-.01,{}});
    o.robotDynamics["cableDriveSegments"]=QJsonArray{2,1};
    for (const bool dynamic:{false,true}) {
        if (dynamic) o.robotDynamics.remove("quasiStatic");
        const auto paired=DynamicAnalysisService::analyze(tables, {}, o);
        check(paired.completed && !paired.steps.back().frictionContacts.empty(), "two driven spans");
        const auto& contact=paired.steps.back().frictionContacts.front();
        near(contact.leftRestLength+contact.rightRestLength,1.97,1.e-8,"two inlet material balance");
    }

    o.cableDrives.resize(1);
    for (int inlet : {1,2}) {
        o.robotDynamics["cableDriveSegments"] = QJsonArray{inlet};
        const auto driven = DynamicAnalysisService::analyze(tables, {}, o);
        check(driven.completed && !driven.steps.back().frictionContacts.empty(), "dynamic inlet drive");
        const auto& contact = driven.steps.back().frictionContacts.front();
        check(inlet == 1 ? contact.leftForce > contact.rightForce : contact.rightForce > contact.leftForce,
              "dynamic drive ignored the selected inlet");
    }
}

void frictionlessInlet() {
    GuiModel model;
    model.addSingleNode("base", {}, 1.f);
    model.addSingleNode("guide", {1, 0, 0}, 1.f);
    model.addSingleNode("slider", {1, 1, 0}, 1.f);
    model.addSupportConstraint("base", 1, {true, true, true}, {});
    model.addSupportConstraint("guide", 2, {true, true, true}, {1, 0, 0});
    model.addSupportConstraint("slider", 3, {true, false, true}, {1, 1, 0});
    const int id = model.addElement("cable", std::vector<int>{1, 2, 3}, 1, "Cable", 1000., 2.);
    auto o = options();
    o.cableDrives.push_back({id, 0., .1, -.02, {}});
    const auto tables = buildDynamicTables(model, {}, o);
    const auto slider = tables.subnodeIdToSolverId.at(3) - 1;
    for (bool dynamic : {false, true}) {
        o.robotDynamics["quasiStatic"] = !dynamic;
        const auto whole = DynamicAnalysisService::analyze(tables, {}, o);
        check(whole.completed && whole.steps.back().nodeTable(slider, 2) < .999,
              "frictionless whole-line drive did not move the slider");
        for (int inlet : {1,2}) {
            auto selected = o;
            selected.robotDynamics["cableDriveSegments"] = QJsonArray{inlet};
            const auto driven = DynamicAnalysisService::analyze(tables, {}, selected);
            check(driven.completed && driven.steps.size() == whole.steps.size()
                  && selected.robotDynamics["cableDriveSegments"].toArray() == QJsonArray{inlet},
                  "frictionless drive lost its selected inlet");
            for (size_t i = 0; i < whole.steps.size(); ++i) {
                check(driven.steps[i].frictionContacts.empty()
                      && driven.steps[i].displacement.isApprox(whole.steps[i].displacement, 1.e-10),
                      "frictionless inlet did not drive the whole cable");
            }
        }
        for (const auto& bad : {QJsonArray{3}, QJsonArray{1,2}, QJsonArray{0,2}}) {
            auto invalid = o;
            if (bad.size() == 2) invalid.cableDrives.push_back(o.cableDrives.front());
            invalid.robotDynamics["cableDriveSegments"] = bad;
            bool rejected = false;
            try {
                DynamicAnalysisService::analyze(tables, {}, invalid);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            check(rejected, "invalid or duplicate frictionless drive silently accepted");
        }
    }
}

void slider(bool mixed, bool sealed = false, bool floor = false) {
    GuiModel model;
    std::vector<gt::model::GeneralizedNode> bodies(2);
    int site = 0;
    for (int i = 0; i < 2; ++i) {
        auto &body = bodies[i];
        body.id = i + 1;
        body.kind = "Rigid body";
        body.name = i ? "slider" : "frame";
        body.mass = 2.f;
        for (int j = 0; j < 4; ++j) {
            auto &p = body.subnodes.emplace_back();
            p.id = ++site;
            p.name = QString::number(p.id);
            p.preciseLocalCoord = !i && j == 3 ? gt::math::Vector3(0,1,0)
                                               : gt::math::Vector3(j / 2, 0, i * .25 + j % 2);
            p.localCoord = QVector3D(float(p.preciseLocalCoord.x()), float(p.preciseLocalCoord.y()),
                                    float(p.preciseLocalCoord.z()));
        }
    }
    model.replaceData(bodies, {}, {}, {}, {}, {}, {});
    const int anchor = model.addSupportConstraint("anchor", 1, {true,true,true}, {}, {true,true,true});
    int joint = model.addPrismaticConstraint("slider", {1,2,5,6,3,7,8}, {200.,0.});
    gt::model::JointMotor motor;
    motor.axis = "translation";
    motor.mode = mixed ? "ideal" : "position";
    motor.kp = 200.;
    motor.kd = 5.;
    motor.points = {{0.,0.,0.,0.},{.1,.02,0.,0.}};
    if (sealed) {
        motor.idealVelocity = true;
        motor.points = {{0.,0.,0.,0.},{.1,0.,.4,0.}};
    }
    auto axis = gt::model::jointMotorsToJson({motor}).first().toObject();
    axis["jointId"] = joint;
    auto o = options();
    o.robotDynamics["jointDrives"] = QJsonArray{axis};
    if (mixed) {
        o.robotDynamics["driveStepCount"] = 11;
        if (!floor)
            o.robotDynamics["supportDrives"] = QJsonArray{support(anchor, 1, "X",
                QJsonArray{QJsonArray{0., 0.}, QJsonArray{.1, .005}})};
        const int cable = model.addElement("tendon", 1, 5, 1, "Cable", 100., .25);
        check(cable > 0, "joint-cable fixture");
        o.cableDrives.push_back({cable, 0., .1, -.01, {}});
    }
    FormFindingOptions form;
    form.additionalReferencedSubnodeIds = {4};
    auto tables = buildDynamicTables(model, form, o);
    if (floor) {
        // A 0.28 m proxy sphere is centered at z=.55+u. The embedded
        // anchor at z=.25+u must not contribute a second ground reaction.
        const auto &body = tables.bodyRecords.at(1);
        check(body.nodeId == 2 && body.solverType == 3, "rigid slider required");
        auto &mesh = tables.contactMeshes.emplace_back();
        mesh.nodeId = body.nodeId;
        mesh.sphereRadius = .28;
        mesh.sphereCenter = gt::math::Vector3(0., 0., .55);
        for (const auto &point : body.initialActiveCoords)
            mesh.sphereCenter -= point / double(body.initialActiveCoords.size());
        tables.modelContactOptions["unifiedContact"] = true;
        tables.modelContactOptions["rigidBodyContact"] = true;
        tables.groundContactTable.resize(1, 7);
        tables.groundContactTable << tables.subnodeIdToSolverId.at(5), 5, .3, 1000., 0., 1.e-8, .95;
        o.considerGroundContact = true;
    }
    if (mixed) {
        // Tetrahedron with base area 1/2 and height h=.25+u. Its volume
        // derivative on the moving site is 1/6, so pressure contributes p/6.
        const auto node = [&](int id) { return tables.subnodeIdToSolverId.at(id); };
        auto &gas = tables.inflationLoadRecords.emplace_back();
        gas.id = 12;
        gas.initialGaugePressure = 6.;
        gas.referenceVolume = .25 / 6.;
        gas.externalPressure = 60.;
        if (sealed) gas.pressureMode = InflationPressureMode::SealedGas;
        const int a = node(1), b = node(3), c = node(4), d = node(5);
        gas.membraneTriangles = {{b,c,d},{a,c,b},{a,b,d},{a,d,c}};
        QJsonObject spec{{"loadId",12},{"mode",sealed ? "volume_delta" : "pressure"},
                         {"points",QJsonArray{QJsonArray{0.,0.}, QJsonArray{.1,sealed ? .005 : 6.}}}};
        o.robotDynamics["inflationDrives"] = QJsonArray{spec};
    }
    auto r = DynamicAnalysisService::analyze(tables, {}, o);
    if (!r.completed)
        for (const auto &s : r.warnings) std::cerr << s.toStdString() << '\n';
    check(r.completed && r.motorHistory.size() == 1, "joint solve");
    const auto &samples = r.motorHistory.front().samples;
    check(samples.size() == r.steps.size(), "missing motor samples");
    if (mixed) check(r.completedSteps == 11 && samples.front()[0] == 0. &&
                     samples.back()[0] == o.totalTime, "mixed drive sample times");
    for (const auto &p : samples) {
        if (!mixed) {
            near(p[2], .1*p[0], 2.e-6, "static servo position");
            near(p[5], 200.*p[2], 1.e-5, "spring and servo force");
            continue;
        }
        const auto u = idealPositionAt(motor, p[0]);
        near(p[3], idealJointStateAt(motor, p[0]).velocity, 1.e-12, "prescribed target speed");
        near(p[4], 0., 1.e-12, "static response must exclude actual motion");
        const double rest = .25 - .1*p[0];
        const double pressure = sealed ? 66.*(.25 + .3*p[0])/(.25+u) - 60. : 6. + 60.*p[0];
        near(p[2], u, 1.e-7, "ideal slider coordinate");
        const double normal = floor ? 1000. * (.03 - u - .5e-8) : 0.;
        near(p[5], 200.*u + 100.*((.25+u)/rest-1.) - pressure/6. - normal, 2.e-5, "mixed drive reaction");
    }
    if (mixed) {
        if (!floor)
            near(r.steps.back().nodeTable(tables.subnodeIdToSolverId.at(1) - 1, 1), .005, 1.e-7,
                 "support motion mixed with ideal joint, pressure and cable drives");
        const auto &forces = r.steps.back().frameForces;
        check(std::any_of(forces.begin(), forces.end(), [](const auto &f) {
            return f.kind == FrameForce::Kind::Pressure && f.b == 12;
        }), "pressure forces missing from playback");
        if (floor) {
            const auto it = std::find_if(forces.begin(), forces.end(), [](const auto &f) {
                return f.kind == FrameForce::Kind::Surface && f.a == 2 && f.b == 0;
            });
            check(it != forces.end(), "missing rigid contact force");
            near(it->normal, 10. - .5e-5, 2.e-5, "sphere reaction without impact or damping");

            // An explicit spatial sphere-plane pair takes precedence over
            // automatic hull contact between the same two objects.
            tables.groundContactTable.resize(0, 7);
            const auto &base = tables.bodyRecords.at(0);
            auto &fixed = tables.contactMeshes.emplace_back();
            fixed.nodeId = base.nodeId;
            fixed.sphereRadius = .28;
            fixed.sphereCenter = gt::math::Vector3(0., 0., .02);
            for (const auto &point : base.initialActiveCoords)
                fixed.sphereCenter -= point / double(base.initialActiveCoords.size());
            using A = QJsonArray;
            using O = QJsonObject;
            const O plane{{"kind","plane"},{"triangles",A{A{-1.,-1.,.3},A{1.,-1.,.3},A{0.,1.,.3}}}};
            const O ball{{"kind","sphere"},{"center",A{0.,0.,.55}},{"radius",.28}};
            tables.surfaceContacts = A{O{{"slaveBody",2},{"masterBody",1},{"stiffness",1000.},
                                         {"surfacePair",O{{"master",plane},{"slave",ball}}}}};
            o.excludeJointContacts = false;
            const auto pair = DynamicAnalysisService::analyze(tables, {}, o);
            check(pair.completed, "explicit spatial surface contact");
            int count = 0;
            for (const auto &f : pair.steps.back().frameForces) if (f.kind == FrameForce::Kind::Surface) {
                check(f.a == 2 && f.b == 1 && f.pairIndex == 0, "unexpected duplicate hull contact");
                near(f.normal, 10. - 1000.*1.e-5*.28, 2.e-5, "sphere-plane contact");
                ++count;
            }
            check(count == 1, "missing sphere-plane contact");
        }
    }
}
} // namespace

int main(int argc, char **argv) {
    QCoreApplication app(argc,argv);
    try {
        cableAndCancel();
        movingSupports();
        slidingGuide();
        frictionlessInlet();
        slider(false);
        slider(true);
        slider(true, true);
        slider(true, false, true);
        std::cout << "PASS static and dynamic support motion, cable, friction, servo and mixed pressure/volume drives\n";
    } catch (const std::exception &e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
