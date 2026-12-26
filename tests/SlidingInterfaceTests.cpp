#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/JointDriveTasks.h"
#include "analysis/PulleyCableTables.h"
#include "analysis/SlidingInterface.h"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QSaveFile>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void checkProfile(const QString& preset) {
    const auto cfg = sliding::defaults(preset);
    const auto data = sliding::profile(cfg);
    const auto centers = data["centerMm"].toArray();
    const auto surface = data["surfaceMm"].toArray();
    const auto targets = data["target"].toArray();
    const int n = cfg["samples"].toInt();
    check(centers.size() == n && surface.size() == n && targets.size() == n, "Profile grid");
    double previous = -1.e9;
    for (int i = 0; i < n; ++i) {
        const auto p = centers[i].toArray(), s = surface[i].toArray();
        const double x = p[0].toDouble(), y = p[1].toDouble();
        const double sx = s[0].toDouble(), sy = s[1].toDouble();
        check(std::abs(x - 140.*i/(n-1)) < 1.e-8 && y > 113.5, "Center clearance");
        check(sx > previous && sy < y && std::abs(std::hypot(x-sx, y-sy)-6.5) < 1.e-8,
              "Roller envelope");
        previous = sx;
    }
    check(std::abs(centers[n/2].toArray()[1].toDouble() - 133.5) < 1.e-6, "Reference height");
    const auto wells = data["wells"].toArray(), barriers = data["barriers"].toArray();
    if (preset == "trilinear") {
        check(std::abs(data["restLengthM"].toDouble() - .379127209014276) < 1.e-8,
              "Finite-radius reference length");
        check(std::abs(targets[n/2].toArray()[1].toDouble() - 66.67) < 1.e-8, "Plateau target");
    } else if (preset == "multistable") {
        check(wells.size() == 14 && barriers.size() == 14, "Multistable wells and barriers");
    } else {
        check(wells.size() == 2 && barriers.size() == 1, "Bistable wells and barrier");
        check(wells[0].toArray()[0].toDouble() < barriers[0].toArray()[0].toDouble()
              && barriers[0].toArray()[0].toDouble() < wells[1].toArray()[0].toDouble(),
              "Ordering of bistable extrema");
    }
}

QJsonObject solve(const QJsonObject& input, bool regression) {
    auto config = sliding::defaults(input.value("preset").toString("trilinear"));
    for (auto it = input.begin(); it != input.end(); ++it) config.insert(it.key(), it.value());
    gt::model::GuiModel model;
    auto task = sliding::build(config, model);
    auto& opts = task.dynamicOptions;
    const auto cfg = opts.robotDynamics.value("slidingInterface").toObject();
    const auto mode = cfg.value("mode").toString();
    if (mode == "drop") {
        const int site = cfg.value("hammerSite").toInt();
        const double speed = cfg.value("incidentSpeed").toDouble();
        check(site > 0 && speed > 0., "Missing initial impact velocity");
        // The GUI resolves velocityImpacts into solver inputs. The standalone
        // runner supplies the same site velocity once when that step is absent.
        if (opts.initialCondition.nodalVelocities.empty() && opts.resolvedVelocityImpulses.empty())
            opts.initialCondition.nodalVelocities.push_back({double(site), speed, 0., 0.});
    }
    if (regression && mode != "cycle") {
        opts.totalTime = 60 * opts.timeStep;
        opts.outputEveryNSteps = 5;
    }
    const auto tables = buildDynamicTables(model, task.options, opts);
    if (cfg["assembly"]=="paper") {
        check(cfg["rollerSites"].toArray().size()==4, "Missing roller centers");
        const auto contacts=opts.robotDynamics["profileContacts"].toArray();
        check(contacts.size()==(mode=="drop"?7:4),"Wrong number of working faces");
        double sum=0.;
        for(int i=0;i<4;++i) {
            const auto c=contacts[i].toObject();
            sum+=c["stiffness"].toDouble();
            check(c["points"].toArray().size()==cfg["samples"].toInt(),"Loss of profile resolution");
        }
        check(std::abs(sum-opts.contactStiffness)<1.e-6,"Incorrect parallel contact stiffness");
    }
    check(tables.pulleys.size() == 1, "Lost finite-radius pulley configuration");
    const auto sys = CasadiEquilibriumSystemBuilder::build(tables);
    task.dynamicResult = DynamicAnalysisService::analyze(tables, {}, opts);
    const auto& result = task.dynamicResult;
    if (!result.completed) {
        QStringList warnings;
        for (const auto& warning : result.warnings) warnings.append(warning);
        throw std::runtime_error(QString("Only %1/%2 steps completed. %3")
            .arg(result.completedSteps).arg(result.totalSteps).arg(warnings.join(" ")).toStdString());
    }
    check(result.steps.size() >= 2, "Missing solver frames");
    task.hasResult = true;
    auto& frames = task.staticResult;
    frames.referenceModel = model;
    frames.steps.reserve(result.steps.size());
    for (const auto& step : result.steps) {
        check(step.converged && step.displacement.allFinite(), "Invalid solver state");
        auto& frame = frames.steps.emplace_back();
        frame.index = static_cast<int>(frames.steps.size());
        frame.loadFactor = step.time;
        frame.success = true;
        frame.exitFlag = 1;
        frame.residualNorm = step.residualNorm;
        frame.formFindingResult = makeRuntimeResultFrame(
            buildResultFrame(tables, sys.coordinateFunction, step.displacement, result.dofNumber));
        frame.formFindingResult.frameForces = step.frameForces;
        frames.responseXAxisValues.push_back(step.time);
        if (regression) {
            const auto& fr = frame.formFindingResult;
            check(pulleyCableLengthAt(fr, cfg["cableId"].toInt()) > .27, "Invalid pulley length");
            check(!fr.elementForces.empty() && std::isfinite(fr.elementForces.front()) &&
                  fr.elementForces.front() >= 0., "Invalid cable tension");
        }
    }
    frames.stepCount = frames.completedStepCount = static_cast<int>(frames.steps.size());
    task.result = frames.steps.back().formFindingResult;
    if (regression && mode == "cycle") {
        check(result.integratorUsed == "quasistatic" && result.motorHistory.size() == 1,
              "Cycle must return actuator history");
        const auto& samples = result.motorHistory.front().samples;
        const int n = config["samples"].toInt();
        check(samples.size() == 2*n, "Both loading branches must be complete");
        const double load = samples[n/2][5], unload = samples[2*n-1-n/2][5];
        check(load > unload, "Expected positive frictional hysteresis");
        if (config["preset"] == "trilinear")
            check(std::abs((load + unload) * .5 - 66.67) < 1., "Trilinear plateau mismatch");
    } else if (regression) {
        check(result.integratorUsed != "quasistatic", "Expected native time integration");
        const int site = cfg[mode == "drop" ? "hammerSite" : "rollerSite"].toInt();
        const double x0 = frames.steps.front().formFindingResult.solvedSubnodeCoords.at(site).x();
        check(task.result.solvedSubnodeCoords.at(site).x() > x0, "Moving body did not advance");
    }
    auto output = sliding::results(task);
    check(!output.isEmpty(), "Empty sliding interface results");
    return output;
}

int batch(const QString& path) {
    const auto directory = qEnvironmentVariable("CGCS_LAB_DIR");
    check(!directory.isEmpty() && QDir().mkpath(directory), "Set a writable CGCS_LAB_DIR");
    QFile file(path);
    check(file.open(QIODevice::ReadOnly), "Cannot read CGCS_LAB_CASE");
    const auto document = QJsonDocument::fromJson(file.readAll());
    check(document.isArray() && !document.array().isEmpty(), "Expected a JSON array of test settings");
    int failures = 0, index = 0;
    for (const auto& entry : document.array()) {
        QJsonObject result;
        try {
            check(entry.isObject(), "Case must be a JSON object");
            result = solve(entry.toObject(), false);
        } catch (const std::exception& ex) {
            ++failures;
            result["error"] = QString::fromUtf8(ex.what());
            std::cerr << "Case " << index << " failed: " << ex.what() << '\n';
        }
        const auto name = QString::number(index) + ".json";
        QSaveFile output(QDir(directory).filePath(name));
        const auto bytes = QJsonDocument(result).toJson(QJsonDocument::Compact);
        check(output.open(QIODevice::WriteOnly) && output.write(bytes) == bytes.size() && output.commit(),
              "Cannot save case output");
        std::cout << "Case " << index++ << " -> " << name.toStdString() << std::endl;
    }
    return failures ? 1 : 0;
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        const auto path = qEnvironmentVariable("CGCS_LAB_CASE");
        if (!path.isEmpty()) return batch(path);
        for (const auto preset : {"trilinear", "bistable", "drop_bistable", "multistable"})
            checkProfile(preset);
        solve({{"preset", "trilinear"}}, true);
        solve({{"preset", "trilinear"},{"assembly","simple"}}, true);
        solve({{"preset", "bistable"}}, true);
        solve({{"preset", "trilinear"}, {"mode", "drive"}, {"duration", .2}}, true);
        solve({{"preset", "drop_bistable"}}, true);
        solve({{"preset", "multistable"}}, true);
        std::cout << "Sliding interface tests passed.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
