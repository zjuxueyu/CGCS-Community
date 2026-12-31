#include "analysis/CableJumpProject.h"
#include "analysis/JointDriveTasks.h"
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
#include <iterator>
#include <limits>
#include <numeric>
#include <optional>
#include <set>
#include <stdexcept>

namespace gt::analysis {
namespace {
using gt::math::Matrix;
using gt::math::Vector;
void check(bool ok, const char *reason) {
    if (!ok)
        throw std::runtime_error(reason);
}

// Mass-weighted height of the rigid reference points.
Vector heightWeights(const SolverTables &tables, int dofs) {
    Vector weights = Vector::Zero(dofs);
    for (const auto &b : tables.bodyRecords)
        if (b.solverType == 3 && b.mass > 0. && b.baseIndex >= 0)
            weights[b.baseIndex + 2] = b.mass;
    check(weights.sum() > 0., "No massive rigid bodies.");
    return weights / weights.sum();
}

void optimizeCables(const SolverTables &tables, int dofs, DynamicAnalysisOptions &opt,
                    double target, int iterations, QTextStream &out) {
    const Vector weights = heightWeights(tables, dofs);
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
}

struct DriveRequest {
    int taskId = 0, jointId = 0;
    std::vector<int> linkedJoints;
    QString axis, objective;
    int id = 0, component = 0;
    std::optional<double> goal;
    double lower = 1., upper = 1.;
    bool matches(const QJsonObject &spec) const {
        const int id = spec["jointId"].toInt();
        return spec["axis"].toString() == axis && (id == jointId ||
            std::find(linkedJoints.begin(), linkedJoints.end(), id) != linkedJoints.end());
    }
};

double objectiveValue(const DriveRequest &request, const SolverTables &tables,
                      const CasadiEquilibriumSystem &system, const DynamicAnalysisResult &result,
                      size_t frame) {
    const auto &q = result.steps.at(frame).displacement;
    if (request.objective == "height")
        return heightWeights(tables, system.dofNumber).dot(q);
    if (request.objective == "joint") {
        for (const auto &h : result.motorHistory)
            if (h.jointId == request.jointId && h.axis == request.axis)
                return h.samples.at(frame)[2];
        throw std::runtime_error("No result for the selected joint motor.");
    }
    if (request.objective == "body") {
        for (const auto &b : tables.bodyRecords)
            if (b.nodeId == request.id && b.solverType == 3 && b.baseIndex >= 0)
                return q[b.baseIndex + request.component];
        throw std::runtime_error("No rigid body with the selected generalized node id.");
    }
    // Playback also reconstructs points on a body that are not solver DOFs.
    const auto state = buildResultFrame(tables, system.coordinateFunction, q, result.dofNumber);
    const auto it = state.solvedSubnodeCoords.find(request.id);
    check(it != state.solvedSubnodeCoords.end(), "No solved subnode with the selected id.");
    return it->second[request.component];
}

void checkCancelled(std::atomic_bool *cancel) {
    check(!cancel || !cancel->load(), "Motor optimization cancelled.");
}

double optimizeMotor(const DriveRequest &request, const SolverTables &tables,
                     const CasadiEquilibriumSystem &system, DynamicAnalysisOptions &opt,
                     int targetStep, int budget, QTextStream &out, std::atomic_bool *cancel = nullptr) {
    checkCancelled(cancel);
    const QString key = opt.robotDynamics.contains("jointDrives") ? "jointDrives" : "motorOverrides";
    const auto settings = opt.robotDynamics.value(key);
    check(settings.isUndefined() || settings.isArray(), "Expected an array of motorOverrides.");
    const auto overrides = settings.toArray();
    struct AxisCommand { int slot; QJsonObject base; };
    std::vector<AxisCommand> commands;
    std::set<int> unique;
    auto ids = request.linkedJoints;
    ids.insert(ids.begin(), request.jointId);
    QStringList jointLabels;
    for (int id : ids) {
        check(id > 0 && unique.insert(id).second, "Invalid or repeated joint id.");
        const auto installed = std::find_if(tables.jointMotors.begin(), tables.jointMotors.end(),
            [&](const auto &m) { return m.jointId == id && m.motor.axis == request.axis; });
        check(installed != tables.jointMotors.end(), "Missing or disabled motor on the requested joint axis.");
        auto base = gt::model::jointMotorsToJson({installed->motor}).first().toObject();
        base["jointId"] = id;
        int slot = -1;
        for (int i = 0; i < overrides.size(); ++i) {
            const auto current = overrides[i].toObject();
            if (current["jointId"].toInt() != id || current["axis"].toString() != request.axis) continue;
            check(slot < 0, "Duplicate motor override for the selected joint axis.");
            slot = i;
            base = current;
        }
        check(base["enabled"].toBool(true), "Motor disabled in this task.");
        commands.push_back({slot, base});
        jointLabels.append(QString::number(id));
    }
    out << "Motor joint=" << jointLabels.join(',') << " axis=" << request.axis
        << " objective=" << request.objective;
    if (request.id)
        out << ':' << request.id << ':' << QStringLiteral("xyz").at(request.component);
    out << " t=" << targetStep * opt.timeStep;
    if (request.goal)
        out << " target=" << *request.goal;
    out << Qt::endl;
    if (budget == 0) {
        out << "Selected scale=1 (no trials)" << Qt::endl;
        return 1.;
    }

    // Every trial starts from the original effective task command. Position
    // and velocity servos keep the independent feed-forward effort unchanged.
    const auto schedule = [&](double scale) {
        auto options = opt;
        if (scale == 1.)
            return options;
        auto revised = overrides;
        for (const auto &[slot, base] : commands) {
            auto spec = base;
            const auto mode = base["mode"].toString();
            QJsonArray points;
            for (const auto &entry : base["points"].toArray()) {
                auto row = entry.toArray();
                check(row.size() == 4, "Invalid motor point.");
                if (mode == "ideal" && base.value("idealVelocity").toBool())
                    row[2] = row.at(2).toDouble() * scale;
                else if (mode == "position" || mode == "ideal")
                    row[1] = row.at(1).toDouble() * scale;
                const int col = (mode == "position" || mode == "velocity") ? 2 : 3;
                if (mode != "ideal") row[col] = row.at(col).toDouble() * scale;
                points.append(row);
            }
            spec["points"] = points;
            if (slot < 0) revised.append(spec);
            else revised[slot] = spec;
        }
        options.robotDynamics[key] = revised;
        return options;
    };

    // The baseline and bounds are sampled first. Bisect the wider interval
    // next to the best feasible sample. Periodically probe the widest gap
    // globally to avoid confining the search to one contact regime.
    std::set<double> samples;
    double best = 1., bestScore = -std::numeric_limits<double>::infinity();
    for (int trial = 0; trial < budget; ++trial) {
        checkCancelled(cancel);
        double scale = 1.;
        if (trial && !samples.contains(request.upper))
            scale = request.upper;
        else if (trial && !samples.contains(request.lower))
            scale = request.lower;
        else if (trial) {
            double width = 0.;
            for (auto left = samples.begin(), right = std::next(left); right != samples.end(); ++left, ++right) {
                if (trial % 4 != 0 && *left != best && *right != best)
                    continue;
                const double span = *right - *left;
                if (span > width) {
                    scale = std::midpoint(*left, *right);
                    width = span;
                }
            }
        }
        if (samples.contains(scale))
            break;
        samples.insert(scale);
        auto candidate = schedule(scale);
        // An airborne target can look good even when the subsequent landing
        // fails. Qualify every candidate over the complete task horizon.
        candidate.outputEveryNSteps = targetStep;
        candidate.storeDeformedNodeTables = false;
        if (cancel)
            candidate.progressCallback = [cancel](const DynamicAnalysisProgress &) { return !cancel->load(); };
        const auto solve = DynamicAnalysisService::analyze(tables, Vector(), candidate);
        checkCancelled(cancel);
        out << "Trial " << trial + 1 << " scale=" << scale;
        if (!solve.completed || solve.steps.empty()) {
            out << " incomplete at step " << solve.completedSteps << '/' << solve.totalSteps << Qt::endl;
            continue;
        }
        const auto frame = std::find_if(solve.steps.begin(), solve.steps.end(), [&](const auto &step) {
            return step.index == targetStep * solve.contactSubsteps;
        });
        check(frame != solve.steps.end(), "Missing target step in trial.");
        const double value = objectiveValue(request, tables, system, solve, frame - solve.steps.begin());
        const double score = request.goal ? -std::abs(value - *request.goal) : value;
        out << " value=" << value << " score=" << score << Qt::endl;
        if (std::isfinite(score) && score > bestScore) {
            bestScore = score;
            best = scale;
        }
        if (request.goal && bestScore >= -1.e-12)
            break;
    }
    check(std::isfinite(bestScore), "No feasible motor command within the trial budget.");
    opt = schedule(best);
    out << "Selected scale=" << best << " score=" << bestScore << Qt::endl;
    return best;
}

SolverTables driveTables(const gt::model::GuiModel &model, const AnalysisTask &task, bool cableOnly) {
    const auto &opt = task.dynamicOptions;
    check(task.typeKey == "dynamic" && opt.analysisType == "driven", "Expected a driven dynamic task.");
    check(opt.startFromCurrentState && (!cableOnly || !opt.cableDrives.empty()) && !opt.considerCableFriction &&
              opt.velocityImpacts.empty() && opt.cableRuptures.empty() && !opt.autoRuptureByStress &&
              opt.groundMotions.empty() && opt.loadCases.empty(),
          "Use a current-geometry driven task without imported impacts, slip or rupture.");
    auto form = task.options;
    form.includeJointMotors = opt.useJointMotors;
    form.considerLoads = cableOnly ? opt.considerStaticLoads : !form.activeLoadGroupIds.empty();
    form.considerGroundContact = opt.considerGroundContact;
    return buildDynamicTables(model, form, opt);
}

int targetIndex(const DynamicAnalysisOptions &opt, double target) {
    check(std::isfinite(target) && target >= opt.timeStep && target <= opt.totalTime && opt.timeStep > 0.,
          "The target time must lie inside the dynamic task.");
    check(opt.outputEveryNSteps > 0, "Expected a positive output interval.");
    check(opt.totalTime / opt.timeStep < std::numeric_limits<int>::max(), "Too many time steps.");
    return int(std::llround(target / opt.timeStep));
}

void run(const QString &file, const QString &dest, double target, int iterations,
         const DriveRequest *request = nullptr) {
    check(!dest.isEmpty() && !QFileInfo::exists(dest), "Select a new .cgcs output path.");
    check(dest.endsWith(".cgcs", Qt::CaseInsensitive), "Expected .cgcs output.");
    if (!request)
        check(iterations >= 0 && iterations <= 12, "Expected 0 to 12 iterations.");
    gt::io::ProjectWorkspace ws;
    QString msg;
    if (!gt::io::ProjectFileService::loadProjectWorkspace(file, ws, &msg))
        throw std::runtime_error(msg.toStdString());
    auto &tasks = ws.analysisTaskState.tasks;
    auto it = std::find_if(tasks.begin(), tasks.end(), [&](const AnalysisTask &t) {
        if (t.typeKey != "dynamic" || t.dynamicOptions.analysisType != "driven")
            return false;
        if (!request)
            return true;
        if (request->taskId && request->taskId != t.id)
            return false;
        if (!request->jointId)
            return true;
        if (!t.dynamicOptions.useJointMotors)
            return false;
        for (const auto &value : t.dynamicOptions.robotDynamics["motorOverrides"].toArray())
            if (request->matches(value.toObject()) && !value.toObject()["enabled"].toBool(true))
                return false;
        return true;
    });
    check(it != tasks.end(), "No matching driven dynamic task.");
    const auto taskIndex = it - tasks.begin();
    auto &task = *it;
    DynamicAnalysisOptions opt = task.dynamicOptions;
    const auto &model = ws.hasDesignedModel ? ws.designedModel : ws.modellingModel;
    const auto tables = driveTables(model, task, !request);
    const auto system = CasadiEquilibriumSystemBuilder::build(tables);
    QTextStream out(stdout);
    out.setRealNumberPrecision(10);
    int targetStep = 0;
    if (!request) {
        targetIndex(opt, target);
        optimizeCables(tables, system.dofNumber, opt, target, iterations, out);
    } else {
        out << "Driven task " << task.id << " " << task.name << Qt::endl;
        if (request->jointId) {
            targetStep = targetIndex(opt, target);
            optimizeMotor(*request, tables, system, opt, targetStep, iterations, out);
        }
    }
    task.dynamicOptions = opt;
    // Include an off-output-grid target in the full solve without changing
    // the saved task's output interval or retaining unwanted extra frames.
    auto fullOptions = opt;
    if (targetStep && targetStep != std::llround(opt.totalTime / opt.timeStep))
        fullOptions.outputEveryNSteps = std::gcd(targetStep, opt.outputEveryNSteps);
    auto result = DynamicAnalysisService::analyze(tables, Vector(), fullOptions);
    check(result.completed && !result.steps.empty(), "Full time history failed.");
    if (targetStep) {
        const auto frame = std::find_if(result.steps.begin(), result.steps.end(), [&](const auto &step) {
            return step.index == targetStep * result.contactSubsteps;
        });
        check(frame != result.steps.end(), "Missing target frame.");
        const double value = objectiveValue(*request, tables, system, result, frame - result.steps.begin());
        check(std::isfinite(value), "Non-finite objective.");
        out << "Full solve t=" << frame->time << " value=" << value << Qt::endl;
        if (fullOptions.outputEveryNSteps != opt.outputEveryNSteps) {
            const auto extra = [&](double time) {
                const auto step = std::llround(time / opt.timeStep);
                return step != std::llround(opt.totalTime / opt.timeStep) && step % opt.outputEveryNSteps != 0;
            };
            std::erase_if(result.steps, [&](const auto &step) { return extra(step.time); });
            for (auto &history : result.motorHistory)
                std::erase_if(history.samples, [&](const auto &row) { return extra(row[0]); });
        }
    }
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
        full.frameForces = step.frameForces;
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
    const auto &copy = loaded.analysisTaskState.tasks.at(taskIndex);
    check(copy.hasResult && copy.staticResult.steps.size() == series.steps.size(), "playback frames");
    check(copy.dynamicOptions.robotDynamics == opt.robotDynamics, "inertia settings");
    check(copy.dynamicOptions.cableDrives.size() == opt.cableDrives.size(), "drives");
    if (request) {
        const auto &saved = copy.dynamicResult.motorHistory;
        check(saved.size() == task.dynamicResult.motorHistory.size(), "Missing saved motor history.");
        for (size_t i = 0; i < saved.size(); ++i)
            check(saved[i].mode == task.dynamicResult.motorHistory[i].mode &&
                      saved[i].samples == task.dynamicResult.motorHistory[i].samples,
                  "Saved motor history does not match the completed solve.");
    }
}
} // namespace

QString optimizeMotorDrive(const gt::model::GuiModel &model, AnalysisTask &task,
                           const QJsonObject &spec, double &scale, std::atomic_bool *cancel) {
    checkCancelled(cancel);
    const auto number = [&](const QString &key) {
        const auto value = spec.value(key);
        check(value.isDouble() && std::isfinite(value.toDouble()), "Expected a finite motor optimization parameter.");
        return value.toDouble();
    };
    DriveRequest request;
    request.jointId = spec["jointId"].toInt();
    for (const auto &id : spec["linkedJoints"].toArray())
        request.linkedJoints.push_back(id.toInt());
    request.axis = spec["axis"].toString();
    request.objective = spec["objective"].toString();
    check(request.jointId > 0 && !request.axis.isEmpty(), "Select a motor axis.");
    check(request.objective == "height" || request.objective == "joint", "Select height or joint as objective.");
    if (spec.contains("goal"))
        request.goal = number("goal");
    request.lower = number("lower");
    request.upper = number("upper");
    check(request.lower <= 1. && request.upper >= 1., "Scale bounds must include the original command (1).");
    const int budget = spec["budget"].toInt(-1);
    check(budget >= 0, "Expected a nonnegative trial budget.");
    auto opt = task.dynamicOptions;
    check(opt.useJointMotors, "Enable joint motors for this task.");
    const int step = targetIndex(opt, number("target"));
    const auto tables = driveTables(model, task, false);
    checkCancelled(cancel);
    const auto system = CasadiEquilibriumSystemBuilder::build(tables);
    QString report;
    QTextStream out(&report);
    out.setRealNumberPrecision(10);
    const double selected = optimizeMotor(request, tables, system, opt, step, budget, out, cancel);
    checkCancelled(cancel);
    task.dynamicOptions = std::move(opt);
    scale = selected;
    out.flush();
    return report;
}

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

int runMotorProject(const QStringList &args) {
    try {
        const auto positiveId = [](const QString &text) {
            bool ok = false;
            const int id = text.toInt(&ok);
            check(ok && id > 0, "Expected a positive id.");
            return id;
        };
        const auto number = [](const QString &text) {
            bool ok = false;
            const double value = text.toDouble(&ok);
            check(ok && std::isfinite(value), "Expected a finite numeric argument.");
            return value;
        };
        DriveRequest request;
        if (args.value(1) == "--solve-drive") {
            check(args.size() == 4 || args.size() == 5, "Usage: --solve-drive input.cgcs output.cgcs [task_id]");
            if (args.size() == 5)
                request.taskId = positiveId(args[4]);
            run(args[2], args[3], 0., 0, &request);
            return 0;
        }
        check(args.value(1) == "--motor-optimize" && (args.size() == 11 || args.size() == 12),
              "Usage: --motor-optimize input.cgcs output.cgcs target_seconds budget joint_id[,id...] axis "
              "min_scale max_scale objective [task_id]");
        const double target = number(args[4]);
        bool ok = false;
        const int budget = args[5].toInt(&ok);
        check(ok && budget >= 0, "Expected a nonnegative trial budget.");
        auto joints = args[6].split(',');
        request.jointId = positiveId(joints.takeFirst());
        for (const auto &joint : joints) request.linkedJoints.push_back(positiveId(joint));
        request.axis = args[7].toLower();
        request.lower = number(args[8]);
        request.upper = number(args[9]);
        check(request.lower <= 1. && request.upper >= 1., "Scale bounds must include the original command (1).");
        auto fields = args[10].toLower().split(':');
        request.objective = fields.takeFirst();
        if (request.objective == "body" || request.objective == "node") {
            check(fields.size() >= 2, "Specify body:id:axis or node:id:axis.");
            request.id = positiveId(fields.takeFirst());
            const auto component = fields.takeFirst();
            request.component = int(QStringLiteral("xyz").indexOf(component));
            check(component.size() == 1 && request.component >= 0, "Expected coordinate x, y or z.");
        } else {
            check(request.objective == "height" || request.objective == "joint",
                  "Use height, joint, node:id:axis or body:id:axis, optionally followed by :target_value.");
        }
        check(fields.size() <= 1, "Too many objective arguments.");
        if (!fields.isEmpty())
            request.goal = number(fields[0]);
        if (args.size() == 12)
            request.taskId = positiveId(args[11]);
        run(args[2], args[3], target, budget, &request);
        return 0;
    } catch (const std::exception &error) {
        QTextStream(stderr) << QString::fromUtf8(error.what()) << Qt::endl;
        return 2;
    }
}
} // namespace gt::analysis
