#include "analysis/CableJumpProject.h"
#include "analysis/CableTrajectoryDerivative.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "io/ProjectFileService.h"

#include <QFileInfo>
#include <QJsonArray>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gt::analysis {
namespace {
using gt::math::Matrix;
using gt::math::Vector;
void check(bool ok, const char *reason) {
    if (!ok)
        throw std::runtime_error(reason);
}

// The objective is the mass-weighted height of the rigid reference points at
// a specified instant, not the maximum over a changing set of contact times.
void run(const QString &file, const QString &dest, double target, int iterations) {
    check(!dest.isEmpty() && !QFileInfo::exists(dest), "Select a new .cgcs output path.");
    check(dest.endsWith(".cgcs", Qt::CaseInsensitive), "Expected .cgcs output.");
    check(iterations >= 0 && iterations <= 12, "Expected 0 to 12 iterations.");
    gt::io::ProjectWorkspace ws;
    QString msg;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(file, ws, &msg))
        throw std::runtime_error(msg.toStdString());
    auto &tasks = ws.analysisTaskState.tasks;
    auto it = std::find_if(tasks.begin(), tasks.end(), [](const AnalysisTask &t) {
        return t.typeKey == "dynamic" && t.dynamicOptions.analysisType == "driven";
    });
    check(it != tasks.end(), "No driven dynamic task.");
    auto &task = *it;
    DynamicAnalysisOptions opt = task.dynamicOptions;
    check(opt.startFromCurrentState && !opt.cableDrives.empty() && !opt.considerCableFriction &&
              opt.velocityImpacts.empty() && opt.cableRuptures.empty() && !opt.autoRuptureByStress &&
              opt.groundMotions.empty() && opt.loadCases.empty(),
          "Use a current-geometry cable drive project without imported impacts, slip or rupture.");
    check(std::isfinite(target) && target >= opt.timeStep && target <= opt.totalTime && opt.timeStep > 0.,
          "The target time must lie inside the dynamic task.");
    auto form = task.options;
    form.includeJointMotors = opt.useJointMotors;
    form.considerLoads = opt.considerStaticLoads;
    form.considerGroundContact = opt.considerGroundContact;
    const auto &model = ws.hasDesignedModel ? ws.designedModel : ws.modellingModel;
    const auto tables = FormFindingModelBuilder::build(model, form);
    const auto system = CasadiEquilibriumSystemBuilder::build(tables);
    Vector weights = Vector::Zero(system.dofNumber);
    for (const auto &b : tables.bodyRecords)
        if (b.solverType == 3 && b.mass > 0. && b.baseIndex >= 0)
            weights[b.baseIndex + 2] = b.mass;
    check(weights.sum() > 0., "No massive rigid bodies.");
    weights /= weights.sum();
    const auto original = opt.cableDrives;
    const auto unilateral = opt.robotDynamics.value("tensionOnly").toArray();
    CableTrajectoryDerivative request;
    std::unordered_set<int> used;
    for (const auto &d : original) {
        check(used.insert(d.elementId).second && unilateral.contains(d.elementId),
              "Use a single drive schedule per tensionOnly cable.");
        request.directions.push_back({d});
    }
    const int count = static_cast<int>(original.size());
    auto schedule = [&](const Vector &factors) {
        auto updated = original;
        for (int i = 0; i < count; ++i) {
            updated[i].deltaLength *= factors[i];
            for (auto &knot : updated[i].timeDeltaTable)
                knot[1] *= factors[i];
        }
        return updated;
    };
    Vector scale = Vector::Ones(count);
    Vector gradient;
    request.sample = [&](double, const Vector &, const Matrix &dq) { gradient = dq.transpose() * weights; };
    QTextStream out(stdout);
    out.setRealNumberPrecision(10);
    for (int pass = 0; pass < iterations; ++pass) {
        auto shortRun = opt;
        shortRun.totalTime = target;
        shortRun.outputEveryNSteps = std::max(1, int(std::round(target / shortRun.timeStep)));
        shortRun.storeDeformedNodeTables = false;
        shortRun.cableDrives = schedule(scale);
        const auto nominal = differentiateCableTrajectory(tables, Vector(), shortRun, request);
        check(nominal.completed && gradient.size() == count, "Nominal sensitivity solve failed.");
        const double z = weights.dot(nominal.steps.back().displacement);
        out << "Iteration " << pass + 1 << "   t=" << nominal.steps.back().time << "   height=" << z
            << Qt::endl;
        const double norm = gradient.lpNorm<Eigen::Infinity>();
        if (norm < 1.e-10)
            break;
        bool accepted = false;
        for (double h : {.06, .03, .015, .0075}) {
            const Vector trial = (scale + h * gradient / norm).cwiseMax(.8).cwiseMin(1.2);
            if ((trial - scale).norm() < 1.e-9)
                break;
            shortRun.cableDrives = schedule(trial);
            const auto test = DynamicAnalysisService::analyze(tables, Vector(), shortRun);
            if (!test.completed)
                continue;
            const double updated = weights.dot(test.steps.back().displacement);
            if (updated > z + 1.e-10) {
                scale = trial;
                accepted = true;
                out << "Accepted height=" << updated << Qt::endl;
                break;
            }
        }
        if (!accepted)
            break;
    }
    opt.cableDrives = schedule(scale);
    task.dynamicOptions = opt;
    auto result = DynamicAnalysisService::analyze(tables, Vector(), opt);
    check(result.completed && !result.steps.empty(), "Full time history failed.");
    out << "Converged steps " << result.completedSteps << "   frames " << result.steps.size() << Qt::endl;
    auto &series = task.staticResult;
    series = AnalysisTask::StaticResult();
    series.referenceModel = model;
    series.responseXAxisLabel = "Time (s)";
    if (!tables.solverNodeToSubnodeId.empty())
        series.responseCurveConfig.targetId = tables.solverNodeToSubnodeId.front();
    series.responseCurveConfig.responseType = "node_displacement";
    series.responseCurveConfig.component = "umag";
    const auto tension = opt.robotDynamics.value("tensionOnly").toArray();
    for (const auto &step : result.steps) {
        SolverTables frame = tables;
        for (auto &d : opt.cableDrives) {
            auto pos = std::find(tables.lineElementIds.begin(), tables.lineElementIds.end(), d.elementId);
            check(pos != tables.lineElementIds.end(), "missing line");
            int row = static_cast<int>(tables.elementTable.rows() - (tables.lineElementIds.end() - pos));
            const double rest = tables.elementTable(row, 4);
            frame.elementTable(row, 4) = std::max(rest * 1.e-6, rest + drivenCableDeltaAt(d, step.time));
        }
        auto full = buildResultFrame(frame, system.coordinateFunction, step.displacement, result.dofNumber);
        for (size_t i = 0; i < std::min(full.tables.modelElementIds.size(), full.elementForces.size()); ++i)
            if (tension.contains(full.tables.modelElementIds[i]) && full.elementForces[i] < 0.)
                full.elementForces[i] = 0.;
        AnalysisTask::StaticStepResult record;
        record.index = int(series.steps.size()) + 1;
        record.success = true;
        record.loadFactor = step.time;
        record.residualNorm = step.residualNorm;
        record.exitFlag = 1;
        record.formFindingResult = makeRuntimeResultFrame(full);
        series.steps.push_back(std::move(record));
        series.responseXAxisValues.push_back(step.time);
    }
    series.stepCount = series.completedStepCount = int(series.steps.size());
    task.result = series.steps.back().formFindingResult;
    check(buildPreviewModelFromResultFrame(model, task.result, &task.resultModel, &msg),
          "failed rebuilding playback model");
    task.dynamicResult = std::move(result);
    task.hasResult = true;
    task.runtimeStatus = "completed";
    task.runtimeMessage = QString("Converged · %1 frames").arg(series.stepCount);
    if (!gt::io::ProjectFileService::saveProjectWorkspace(dest, ws, &msg))
        throw std::runtime_error(msg.toStdString());
    gt::io::ProjectWorkspace loaded;
    check(gt::io::ProjectFileService::loadProjectWorkspace(dest, loaded, &msg), "reload");
    check(loaded.analysisTaskState.tasks.size() == tasks.size(), "reloaded task count");
    const auto &copy = loaded.analysisTaskState.tasks[int(it - tasks.begin())];
    check(copy.hasResult && copy.staticResult.steps.size() == series.steps.size(), "playback frames");
    check(copy.dynamicOptions.robotDynamics == opt.robotDynamics, "inertia settings");
    check(copy.dynamicOptions.cableDrives.size() == opt.cableDrives.size(), "drives");
}
} // namespace
int runCableJumpProject(const QStringList &args) {
    try {
        check(args.size() == 6, "Usage: --cable-jump input.cgcs output.cgcs target_seconds iterations");
        bool ok = false;
        const int steps = args[5].toInt(&ok);
        check(ok, "Invalid iteration count.");
        run(args[2], args[3], args[4].toDouble(), steps);
        return 0;
    } catch (const std::exception &error) {
        QTextStream(stderr) << QString::fromUtf8(error.what()) << Qt::endl;
        return 2;
    }
}
} // namespace gt::analysis
