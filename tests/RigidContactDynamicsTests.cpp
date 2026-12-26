// Exercise contact through the regular GuiModel -> dynamic tables -> Newmark -> .cgcs path.
// Run tests/run_native_dynamic_ground_contact_tests.py --rigid-contact against a current Ninja build.
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/JointDriveTasks.h"
#include "io/ProjectFileService.h"

#include <Eigen/Geometry>
#include <QCoreApplication>
#include <QDir>
#include <QJsonArray>
#include <QTemporaryDir>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using gt::io::ProjectFileService;
using gt::io::ProjectWorkspace;
using gt::math::Vector;
using gt::math::Vector3;
using gt::model::GuiModel;

void check(bool ok, const char *message) {
    if (!ok) throw std::runtime_error(message);
}

AnalysisTask &job(ProjectWorkspace &project) {
    return project.analysisTaskState.tasks.front();
}

ProjectWorkspace scene(const QString &title, double duration, bool gravity) {
    ProjectWorkspace project;
    auto task = makeDynamicTask(1, title);
    task.options.considerLoads = gravity;
    task.options.considerSelfWeight = gravity;
    task.options.considerGroundContact = false;
    task.dynamicOptions = DynamicAnalysisOptions();
    auto &o = task.dynamicOptions;
    o.analysisType = "impact";
    o.startFromCurrentState = true;
    o.considerStaticLoads = gravity;
    o.useJointMotors = false;
    o.linearSolver = "lu";
    o.timeStep = .00025;
    o.totalTime = duration;
    o.outputEveryNSteps = 4;
    o.rigidBodyContact = true;
    o.contactStiffness = 64000.;
    o.contactDampingRatio = .38;
    o.autoContactTimeStep = true;
    project.analysisTaskState.tasks.push_back(std::move(task));
    return project;
}

int box(ProjectWorkspace &project, const QString &name, Vector3 center, Vector3 size, double mass,
        bool insetPins = false) {
    GuiModel &m = project.modellingModel;
    int id;
    if (!insetPins) {
        id = m.addCuboidNode(name, QVector3D(center.x(), center.y(), center.z()),
                             size.x(), size.y(), size.z(), float(mass));
    } else {
        // None of these connection points lie on the skin. Point contact would land too low.
        std::vector<QVector3D> vertices;
        std::vector<gt::model::Subnode> pins;
        for (double z : {-.5, .5})
            for (double y : {-.5, .5})
                for (double x : {-.5, .5}) {
                    const Vector3 delta = size.cwiseProduct(Vector3(x, y, z));
                    const Vector3 p = center + delta;
                    vertices.emplace_back(p.x(), p.y(), p.z());
                    gt::model::Subnode pin;
                    pin.preciseLocalCoord = center + .5 * delta;
                    pin.localCoord = QVector3D(pin.preciseLocalCoord.x(), pin.preciseLocalCoord.y(),
                                               pin.preciseLocalCoord.z());
                    pins.push_back(pin);
                }
        id = m.addMeshSolidNode(name, "Solid body", vertices,
                                 {{0, 2, 3}, {0, 3, 1}, {4, 5, 7}, {4, 7, 6}, {0, 1, 5}, {0, 5, 4},
                                  {2, 6, 7}, {2, 7, 3}, {0, 4, 6}, {0, 6, 2}, {1, 3, 7}, {1, 7, 5}},
                                 pins, float(mass));
    }
    check(id > 0, "cuboid creation failed");
    const Vector3 inertia = mass / 12. * (Vector3::Constant(size.squaredNorm()) - size.cwiseProduct(size));
    auto &props = job(project).dynamicOptions.robotDynamics;
    auto bodies = props["bodies"].toArray();
    bodies.append(QJsonObject{{"id", id}, {"com", QJsonArray{0., 0., 0.}},
                              {"inertia", QJsonArray{inertia.x(), inertia.y(), inertia.z(), 0., 0., 0.}}});
    props["bodies"] = bodies;
    return id;
}

int pin(const GuiModel &model, int id) {
    auto *node = model.findGeneralizedNode(id);
    check(node && !node->subnodes.empty(), "missing node or anchor");
    return node->subnodes.front().id;
}

void launch(ProjectWorkspace &project, int id, std::array<double, 3> direction, double speed) {
    auto &o = job(project).dynamicOptions;
    o.velocityImpacts.push_back({DynamicVelocityTargetKind::Node, id, direction, speed, 0.});
}

DynamicAnalysisResult integrate(const GuiModel &model, const SolverTables &tables, DynamicAnalysisOptions o) {
    // The GUI stores impact definitions by body id. The solver accepts one translation per owner.
    for (const auto &event : o.velocityImpacts) {
        check(event.targetKind == DynamicVelocityTargetKind::Node, "unexpected target");
        auto delta = event.direction;
        for (double &v : delta) v *= event.speed;
        o.resolvedVelocityImpulses.push_back({pin(model, event.targetId), delta, event.applicationTime});
    }
    auto r = DynamicAnalysisService::analyze(tables, Vector(), o);
    if (!r.completed)
        for (const auto &w : r.warnings) std::cerr << w.toStdString() << '\n';
    check(r.completed && r.steps.size() > 2 && std::abs(r.steps.back().time - o.totalTime) < 1.e-8,
          "contact sequence did not complete");
    for (const auto &step : r.steps)
        check(step.displacement.allFinite() && step.velocity.allFinite() && std::isfinite(step.kineticEnergy),
              "nonfinite dynamics");
    return r;
}

void playback(ProjectWorkspace &project, const SolverTables &tables, DynamicAnalysisResult &&r,
              const QString &destination, int selectedPin) {
    const auto &model = project.modellingModel;
    auto &task = job(project);
    auto &series = task.staticResult;
    series.referenceModel = model;
    series.responseXAxisLabel = "Time (s)";
    series.responseCurveConfig.targetId = selectedPin;
    series.responseCurveConfig.responseType = "node_displacement";
    series.responseCurveConfig.component = "umag";
    auto system = CasadiEquilibriumSystemBuilder::build(tables);
    for (const auto &step : r.steps) {
        const auto pose = buildResultFrame(tables, system.coordinateFunction, step.displacement, r.dofNumber);
        AnalysisTask::StaticStepResult record;
        record.index = int(series.steps.size()) + 1;
        record.success = true;
        record.loadFactor = step.time;
        record.residualNorm = step.residualNorm;
        record.exitFlag = 1;
        record.formFindingResult = makeRuntimeResultFrame(pose);
        series.steps.push_back(std::move(record));
        series.responseXAxisValues.push_back(step.time);
    }
    series.stepCount = series.completedStepCount = int(series.steps.size());
    task.result = series.steps.back().formFindingResult;
    QString error;
    if (!buildPreviewModelFromResultFrame(model, task.result, &task.resultModel, &error))
        throw std::runtime_error(error.toStdString());
    task.dynamicResult = std::move(r);
    task.hasResult = true;
    task.runtimeStatus = "completed";
    task.runtimeMessage = QString("Converged · %1 frames").arg(series.stepCount);
    if (!ProjectFileService::saveProjectWorkspace(destination, project, &error))
        throw std::runtime_error(error.toStdString());
    ProjectWorkspace copy;
    if (!ProjectFileService::loadProjectWorkspace(destination, copy, &error))
        throw std::runtime_error(error.toStdString());
    const auto &loaded = job(copy);
    check(loaded.hasResult && loaded.dynamicResult.completed &&
              loaded.staticResult.steps.size() == series.steps.size(), "saved playback lost");
    const auto &opts = loaded.dynamicOptions;
    const auto &orig = task.dynamicOptions;
    check(opts.rigidBodyContact && opts.rigidNodeContact == orig.rigidNodeContact &&
              opts.contactStickSlip == orig.contactStickSlip && opts.staticFrictionMu == orig.staticFrictionMu &&
              opts.excludeJointContacts == orig.excludeJointContacts &&
              opts.contactStiffness == orig.contactStiffness && opts.contactDampingRatio == orig.contactDampingRatio &&
              opts.velocityImpacts.size() == orig.velocityImpacts.size(), "saved contact options lost");
}

int indexOf(const SolverTables &tables, int id) {
    for (const auto &rec : tables.bodyRecords)
        if (rec.nodeId == id && rec.baseIndex >= 0) return rec.baseIndex;
    throw std::runtime_error("missing dynamic DOF");
}

template<class Verify>
void solve(ProjectWorkspace &project, const QDir &out, const QString &name, int movingId, Verify verify) {
    std::cout << name.toStdString() << std::endl;
    auto &task = job(project);
    const auto &model = project.modellingModel;
    const auto &o = task.dynamicOptions;
    const auto tables = buildDynamicTables(model, task.options, o);
    check(tables.bodyRecords.size() == model.generalizedNodes().size(), "missing model body");
    check(tables.contactMeshes.size() == size_t(o.robotDynamics["bodies"].toArray().size()),
          "active meshes missing from solver tables");
    for (const auto &rec : tables.bodyRecords) {
        const auto *n = model.findGeneralizedNode(rec.nodeId);
        check(n && rec.mass > 0., "missing body mass");
        if (!n->meshFaces.empty())
            check(!n->meshVertices.empty() && rec.solverType == 3 && rec.activeSubnodeIds.size() >= 3,
                  "solid mesh did not get six dynamic DOFs");
    }
    auto result = integrate(model, tables, o);
    verify(tables, result);
    playback(project, tables, std::move(result), out.filePath(name + ".cgcs"), pin(model, movingId));
}

void collide(const QDir &out) {
    auto p = scene("两个自由刚体 · 对撞", .36, false);
    const Vector3 dims = Vector3::Constant(.1875);
    const int left = box(p, "入射块 · 1 kg", {-.1875, 0., .25}, dims, 1.);
    const int right = box(p, "对向块 · 2 kg", {.1875, 0., .25}, dims, 2.);
    launch(p, left, {1., 0., 0.}, 1.25);
    launch(p, right, {-1., 0., 0.}, .25);
    auto &o = job(p).dynamicOptions;
    o.outputEveryNSteps = 1;
    o.excludeJointContacts = false;
    solve(p, out, "01-Collision", left, [&](const auto &tables, const DynamicAnalysisResult &r) {
        const int a = indexOf(tables, left), b = indexOf(tables, right);
        double minGap = 1., maxError = 0., first = -1.;
        const double original = .5 * (1.25 * 1.25 + 2. * .25 * .25);
        const auto &last = r.steps.back();
        for (const auto &f : r.steps) {
            const Vector3 momentum = f.velocity.segment<3>(a) + 2. * f.velocity.segment<3>(b);
            maxError = std::max(maxError, (momentum - Vector3(.75, 0., 0.)).norm());
            // The solver's translation entries are world positions of the two body references.
            minGap = std::min(minGap, f.displacement[b] - f.displacement[a] - .1875);
            if (first < 0. && std::abs(f.velocity[b] + .25) > .01) first = f.time;
        }
        std::cout << "  first response (s) " << first << ", momentum error " << maxError
                  << ", min gap (m) " << minGap << ", kinetic (J) " << r.steps.front().kineticEnergy
                  << " -> " << last.kineticEnergy << ", final vx " << last.velocity[a] << " / "
                  << last.velocity[b] << std::endl;
        check(std::abs(r.steps.front().kineticEnergy - original) < 1.e-6, "initial energy mismatch");
        check(std::abs(first - .125) < .002 && minGap > -.015 && minGap < 0., "wrong collision time or depth");
        check(maxError < 2.e-6, "net impulse on isolated pair");
        check(last.velocity[b] > last.velocity[a] + .02, "blocks did not rebound");
        check(last.kineticEnergy < .95 * original && last.kineticEnergy > .09374,
              "damped pair violates energy bounds");
        auto disabled = o;
        disabled.rigidBodyContact = false;
        auto free = integrate(p.modellingModel, tables, disabled);
        check(std::abs(free.steps.back().velocity[b] + .25) < 1.e-7, "disabled contacts gave impulse");
        auto half = o;
        half.timeStep *= .5;
        auto finer = integrate(p.modellingModel, tables, half);
        check(std::abs(last.velocity[b] - finer.steps.back().velocity[b]) < .04, "step-sensitive impact");
    });
}

void stack(const QDir &out) {
    auto p = scene("刚体叠落 · 固定承台", 1.05, true);
    const int base = box(p, "固定承台", {0., 0., .125}, {.9375, .625, .125}, 12.);
    const int lower = box(p, "下落块 A", {0., 0., .625}, {.3125, .3125, .1875}, 2.);
    const int upper = box(p, "下落块 B", {0., 0., 1.125}, {.1875, .1875, .1875}, 1.);
    auto &model = p.modellingModel;
    check(model.addSupportConstraint("固定承台", pin(model, base), {true, true, true}, {},
                                     {true, true, true}) > 0, "platform support");
    launch(p, lower, {0., 0., -1.}, .5);
    auto &o = job(p).dynamicOptions;
    o.timeStep = .0005;
    o.autoContactTimeStep = false;
    o.contactStiffness = 32000.;
    o.frictionMu = .24;
    o.staticFrictionMu = .36;
    o.contactStickSlip = true;
    o.contactDampingRatio = .56;
    solve(p, out, "02-Stack", lower, [&](const auto &tables, const DynamicAnalysisResult &r) {
        const int anchor = indexOf(tables, base), a = indexOf(tables, lower), b = indexOf(tables, upper);
        double floor = 1., pair = 1., drift = 0., endSpeed = 0.;
        for (const auto &f : r.steps) {
            const double zA = f.displacement[a + 2], zB = f.displacement[b + 2];
            const double d1 = zA - .28125, d2 = zB - zA - .1875;
            floor = std::min(floor, d1);
            pair = std::min(pair, d2);
            check((f.displacement - r.steps.front().displacement).segment<6>(anchor).norm() < 1.e-7,
                  "platform moved");
            if (f.time >= o.totalTime - .1) {
                drift = std::max({drift, std::abs(d1), std::abs(d2)});
                endSpeed = std::max(endSpeed, f.velocity.norm());
            }
        }
        std::cout << "  min gaps (m) " << floor << " / " << pair << ", end gap (m) " << drift
                  << ", end speed " << endSpeed << std::endl;
        check(floor < 0. && pair < 0. && floor > -.04 && pair > -.04, "wrong platform or stack depth");
        check(drift < .002 && endSpeed < .015, "unsupported or unstable stack");
    });
}

void elasticNode(const QDir &out) {
    auto p = scene("刚体与弹性杆端节点 · 冲击", .18, false);
    const int block = box(p, "冲击块", {-.21875, 0., .25}, Vector3::Constant(.1875), 1.);
    auto &model = p.modellingModel;
    const int target = model.addSingleNodePrecise("弹性杆端 · 0.5 kg", {0., 0., .25}, .5f);
    const int anchor = model.addSingleNodePrecise("支座", {.375, 0., .25}, 1.f);
    const int nodePin = pin(model, target), fixed = pin(model, anchor);
    check(model.addSupportConstraint("轴向导轨", nodePin, {false, true, true}, {}) > 0, "slider");
    check(model.addSupportConstraint("杆端支座", fixed, {true, true, true}, {}) > 0, "support");
    check(model.addElement("弹性杆", nodePin, fixed, 1, "Strut", 375., .375) > 0, "bar");
    launch(p, block, {1., 0., 0.}, 1.25);
    auto &o = job(p).dynamicOptions;
    o.rigidNodeContact = true;
    solve(p, out, "03-ElasticNode", block, [&](const auto &tables, const DynamicAnalysisResult &r) {
        const int node = indexOf(tables, target), body = indexOf(tables, block);
        double compression = 0., minGap = 1.;
        for (const auto &f : r.steps) {
            compression = std::max(compression, f.displacement[node]);
            minGap = std::min(minGap, f.displacement[node] - f.displacement[body] - .09375);
            if (f.time < .095) check(std::abs(f.displacement[node]) < 1.e-8, "premature contact");
        }
        std::cout << "  peak elastic shortening (m) " << compression << ", min gap (m) " << minGap << std::endl;
        check(compression > .005 && compression < .045 && minGap > -.015, "no elastic response or excessive overlap");
        auto off = o;
        off.rigidNodeContact = false;
        auto free = integrate(model, tables, off);
        check(std::abs(free.steps.back().displacement[node]) < 1.e-8 &&
                  std::abs(free.steps.back().velocity[body] - 1.25) < 1.e-7, "disabled point contact");
    });
}

void meshFloor(const QDir &out) {
    auto p = scene("实体表面接地 · 内部连接点", .7, true);
    const int block = box(p, "带内部连接点的刚体", {.3125, -.1875, .375}, Vector3::Constant(.25), 1., true);
    gt::model::GroundContactOptions ground;
    ground.enabled = true;
    ground.stiffness = 72000.;
    ground.dampingRatio = .55;
    ground.smoothWidth = .0001;
    ground.planeSize = 1.5;
    p.modellingModel.setGroundContactOptions(ground);
    job(p).options.considerGroundContact = true;
    job(p).dynamicOptions.considerGroundContact = true;
    job(p).dynamicOptions.frictionMu = .35;
    launch(p, block, {0., 0., -1.}, .25);
    solve(p, out, "04-MeshFloor", block, [&](const auto &tables, const DynamicAnalysisResult &r) {
        const int z = indexOf(tables, block) + 2;
        double maxGap = 0.;
        for (const auto &f : r.steps) {
            check(std::abs(f.displacement[z - 2] - .3125) < 1.e-6 &&
                      std::abs(f.displacement[z - 1] + .1875) < 1.e-6,
                  "off-origin vertical landing acquired lateral drift");
            if (f.time > .62) maxGap = std::max(maxGap, std::abs(f.displacement[z] - .125));
        }
        std::cout << "  last 80 ms max mesh/ground gap (m) " << maxGap << std::endl;
        check(maxGap < .002, "ground contact followed interior pins instead of skin");
    });
}

void stickingAndSliding() {
    // Apply the same slow load ramp at a 1 kg block's centre. A 2 N load is below
    // the static limit, while an 8 N load must break stiction and maintain sliding.
    auto p = scene("静摩擦与滑移", .4, true);
    // A stationary plane must have zero relative velocity even far from the global origin.
    const int block = box(p, "试块", {.75, -.5, .0625}, {.5, .3125, .125}, 1.);
    gt::model::GroundContactOptions ground;
    ground.enabled = true;
    ground.stiffness = 32000.;
    ground.dampingRatio = .45;
    ground.smoothWidth = .00005;
    p.modellingModel.setGroundContactOptions(ground);
    auto &task = job(p);
    task.options.considerGroundContact = true;
    auto &o = task.dynamicOptions;
    o.timeStep = .0005;
    o.autoContactTimeStep = false;
    o.considerGroundContact = true;
    o.contactStickSlip = true;
    o.frictionMu = .35;
    o.staticFrictionMu = .56;
    o.frictionRegularizationVelocity = .01;
    DynamicLoadCase push;
    push.timeFunction = DynamicLoadTimeFunction::Ramp;
    push.startTime = .05;
    push.duration = .1;
    push.amplitude = 2.;
    push.nodalForces.push_back({double(pin(p.modellingModel, block)), 1., 0., 0.});
    o.loadCases.push_back(push);
    const auto tables = buildDynamicTables(p.modellingModel, task.options, o);
    const int x = indexOf(tables, block);
    const auto hold = integrate(p.modellingModel, tables, o);
    const double finalX = hold.steps.back().displacement[x];
    double drift = 0.;
    for (const auto &s : hold.steps) {
        check(std::abs(s.displacement[x + 1] + .5) < 1.e-6, "spurious transverse friction");
        if (s.time >= .3) drift = std::max(drift, std::abs(s.displacement[x] - finalX));
    }
    o.loadCases.front().amplitude = 8.;
    const auto slide = integrate(p.modellingModel, tables, o);
    const auto &last = slide.steps.back();
    std::cout << "  static shift (m) " << finalX - .75 << ", last 100 ms drift (m) " << drift
              << ", sliding vx (m/s) " << last.velocity[x] << " ax (m/s2) " << last.acceleration[x] << std::endl;
    check(std::abs(finalX - .75) < .001 && drift < 2.e-5, "static friction did not hold");
    check(last.velocity[x] > .5 && std::abs(last.acceleration[x] - (8. - .35 * 9.81)) < .4,
          "sliding friction differs from kinetic Coulomb response");
}

void offsetImpact(const QDir &out) {
    auto p = scene("偏心对撞 · 自转与角动量", .45, false);
    constexpr double side = .1875;
    const Vector3 dims = Vector3::Constant(side);
    const int left = box(p, "入射块 · 1 kg", {-.1875, -.0625, .25}, dims, 1.);
    const int right = box(p, "偏心块 · 2 kg", {.1875, .0625, .25}, dims, 2.);
    launch(p, left, {1., 0., 0.}, 1.25);
    launch(p, right, {-1., 0., 0.}, .25);
    auto &o = job(p).dynamicOptions;
    o.timeStep = .000125;
    o.autoContactTimeStep = false;
    o.outputEveryNSteps = 4;
    solve(p, out, "05-Offset", left, [&](const auto &tables, const DynamicAnalysisResult &r) {
        const int a = indexOf(tables, left), b = indexOf(tables, right);
        const auto measure = [&](const DynamicAnalysisResult &run) {
            double linearError = 0., angularError = 0.;
            for (const auto &step : run.steps) {
                Vector3 linear = Vector3::Zero(), angular = Vector3::Zero();
                const auto accumulate = [&](int base, double mass) {
                    const Vector3 center = step.displacement.segment<3>(base);
                    const Vector3 momentum = mass * step.velocity.segment<3>(base);
                    // Rx Ry Rz coordinate rates map to successive spatial rotation axes.
                    const auto rx = Eigen::AngleAxisd(step.displacement[base + 3], Vector3::UnitX());
                    const auto ry = Eigen::AngleAxisd(step.displacement[base + 4], Vector3::UnitY());
                    const Vector3 omega = step.velocity[base + 3] * Vector3::UnitX()
                                        + step.velocity[base + 4] * (rx * Vector3::UnitY())
                                        + step.velocity[base + 5] * (rx * (ry * Vector3::UnitZ()));
                    // A uniform cube has an isotropic central inertia tensor.
                    linear += momentum;
                    angular += center.cross(momentum) + (mass * side * side / 6.) * omega;
                };
                accumulate(a, 1.);
                accumulate(b, 2.);
                linearError = std::max(linearError, (linear - Vector3(.75, 0., 0.)).norm());
                angularError = std::max(angularError, (angular - Vector3(0., .1875, .109375)).norm());
            }
            const auto &last = run.steps.back();
            std::cout << "  step (s) " << run.timeStepUsed << ", max |dP| " << linearError
                      << ", max |dL| " << angularError << ", spins (rad/s) " << last.velocity[a + 5]
                      << " / " << last.velocity[b + 5] << ", final kinetic (J) " << last.kineticEnergy << std::endl;
            check(linearError < 2.e-6 && angularError < 1.e-4, "offset impact changed total momentum");
            check(last.velocity[a + 5] > .5 && last.velocity[b + 5] > .5 &&
                      last.kineticEnergy < run.steps.front().kineticEnergy, "missing spin or energy loss");
        };
        measure(r);
        auto half = o;
        half.timeStep *= .5;
        const auto finer = integrate(p.modellingModel, tables, half);
        measure(finer);
        check(finer.timeStepUsed < r.timeStepUsed, "offset impact did not refine");
        const auto &v = r.steps.back().velocity;
        const auto &w = finer.steps.back().velocity;
        check((v - w).norm() < .05 * w.norm(), "step-sensitive post-impact spin");
    });
}
} // namespace

int main(int argc, char **argv) {
    QCoreApplication app(argc, argv);
    try {
        QTemporaryDir tmp;
        const auto args = app.arguments();
        const QDir out(args.size() == 3 && args.at(1) == "--export" ? args.at(2) : tmp.path());
        check(tmp.isValid() && out.exists(), "missing output directory");
        collide(out);
        stack(out);
        elasticNode(out);
        meshFloor(out);
        stickingAndSliding();
        offsetImpact(out);
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "Rigid contact test failed: " << e.what() << std::endl;
        return 1;
    }
}
