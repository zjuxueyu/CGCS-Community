#include "analysis/DriveEquilibrium.h"
#include "analysis/CableDriveSegments.h"
#include "analysis/AugmentedContact.h"
#include "analysis/CableTrajectoryDerivative.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DrivenContact.h"
#include "analysis/DynamicInflationDrives.h"
#include "analysis/DynamicSurfaceContact.h"
#include "analysis/FrameReactions.h"
#include "analysis/IdealJointDrive.h"
#include "analysis/IdealJointSystem.h"
#include "analysis/ModalMassMatrixBuilder.h"
#include "analysis/PressureFrameForces.h"
#include "analysis/SealedGas.h"
#include "analysis/PulleyCableTables.h"
#include "analysis/SlidingCableLaw.h"
#include "analysis/SupportDrivePath.h"
#include "model/AxialSpring.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_set>

namespace gt::analysis {
namespace {
using math::Matrix;
using math::SparseMatrix;
using math::Vector;

void validateOptions(const DynamicAnalysisOptions &o) {
    if (!(o.totalTime > 0.) || !std::isfinite(o.totalTime) || o.outputEveryNSteps < 1 || o.maxNewtonIterations < 1)
        throw std::invalid_argument("拟静力驱动需要正的总时长、迭代次数和输出间隔。");
    const auto &ic = o.initialCondition;
    if (!o.loadCases.empty() || !o.groundMotions.empty() || !o.velocityImpacts.empty()
        || !o.resolvedVelocityImpulses.empty() || !o.cableRuptures.empty() || o.autoRuptureByStress
        || !ic.nodalVelocities.empty() || !ic.nodalDisplacements.empty()
        || ic.rawVelocity.size() || ic.rawDisplacement.size())
        throw std::invalid_argument("拟静力驱动不支持地震、冲击、动荷载、断索或初始扰动，请启用动力效应。");
    if (!o.robotDynamics["motors"].toArray().isEmpty())
        throw std::invalid_argument("请将旧版电机转换为关节驱动后再进行拟静力分析。");
}

double positionError(const model::JointMotor &motor, double actual, double target) {
    const double delta = actual - target;
    return motor.axis == "translation" ? delta : std::remainder(delta, 2. * std::acos(-1.));
}

// A single Coulomb disk responds to the displacement increment. There is
// no velocity scale or rate-dependent transition between two coefficients.
struct StaticContacts {
    DynamicAnalysisOptions settings;
    std::unique_ptr<DynamicSurfaceContact> spatial;
    CasadiGroundFrictionForce nodal;
    std::array<double, 7> params{};

    StaticContacts(SolverTables &tables, const DynamicAnalysisOptions &o, std::vector<QString> &warnings) {
        const bool unified = tables.modelContactOptions.value("unifiedContact").toBool();
        settings.rigidBodyContact = o.rigidBodyContact || tables.modelContactOptions.value("rigidBodyContact").toBool();
        settings.rigidNodeContact = o.rigidNodeContact;
        settings.excludeJointContacts = o.excludeJointContacts;
        settings.contactStiffness = o.contactStiffness;
        settings.contactDampingRatio = 0.;
        settings.contactStickSlip = true;
        const double mu = o.contactStickSlip && o.staticFrictionMu > 0. ? o.staticFrictionMu : o.frictionMu;
        if (!(mu >= 0. && mu <= 10.) || !(o.contactStiffness > 0.) || !std::isfinite(o.contactStiffness))
            throw std::invalid_argument("拟静力接触刚度必须为正，摩擦系数应在 0 至 10 之间。");
        settings.staticFrictionMu = settings.frictionMu = mu;
        if (settings.rigidNodeContact && !settings.rigidBodyContact)
            warnings.push_back(QStringLiteral("未启用自动刚体接触，未计算刚体与结构节点的自动碰撞。"));

        // The dynamic unified solver uses impulse projection. Resolve its
        // physical faces as spatial penalty pairs here instead. Non-unified
        // projects retain the static clipped-area / augmented contact law.
        for (int i = 0; i < tables.surfaceContacts.size(); ++i) {
            auto row = tables.surfaceContacts.at(i).toObject();
            if (!row.contains("mu")) row["mu"] = mu;
            if (!row.contains("stiffness")) row["stiffness"] = o.contactStiffness;
            if (unified) {
                row = asSpatialContact(row, true);
                row["contactMethod"] = "penalty";
                row.remove("_al");
            }
            tables.surfaceContacts[i] = row;
        }
        if (unified && !tables.surfaceContacts.isEmpty()) {
            settings.robotDynamics["surfaceContacts"] = tables.surfaceContacts;
            tables.surfaceContacts = {};
        }
        if (settings.rigidBodyContact || settings.robotDynamics.contains("surfaceContacts")) {
            tables.modelContactOptions["unifiedContact"] = false;
            spatial = std::make_unique<DynamicSurfaceContact>(tables, settings, warnings);
        }
        // Spatial setup removes the solid sites that already use shape-ground
        // contact. Only remaining nodal normal terms enter the static graph.
        if (mu > 0. && (tables.groundContactTable.rows() || tables.contactPairTable.rows())) {
            nodal = CasadiEquilibriumSystemBuilder::buildGroundFriction(tables, {}, true, mu);
            // v_next = q-q_n, h = 1, so the local trial slip is J(q)*(q-q_n).
            params = {1., 0., 0., 0., 1., mu, 1.e-9};
        }
        if (spatial || nodal.evaluate || !tables.surfaceContacts.isEmpty())
            warnings.push_back(QStringLiteral("拟静力接触采用位移增量摩擦。自动外形及统一面接触使用三维罚函数和粘滑历史，全局 μ=%1，逐对 μ 优先。无冲击、恢复或速度阻尼。").arg(mu));
    }
};

// The existing actuator kernels at v=a=0 give the exact static servo load,
// stop force and gravity moment about an offset COM, with their AD tangent.
// There is no time derivative or mass regularization in the equilibrium solve.
void bindStep(CasadiEquilibriumSystem &system, const ModalMassSystem &actuators,
              const std::vector<model::JointMotor> &ideal, double time,
              const StaticContacts &contacts, const Vector &previous, Vector supportOffset) {
    const bool extraLoads = actuators.velocityBias || contacts.spatial || contacts.nodal.evaluate;
    if (!extraLoads && ideal.empty() && !supportOffset.size()) return;
    const int n = system.dofNumber;
    const Vector zero = Vector::Zero(n);
    const int offset = system.unknownNumber - static_cast<int>(ideal.size());
    system.residualFunction = [&, base = system.residualFunction, time, offset, n, zero,
                               shift = std::move(supportOffset)](const Vector &x) {
        Vector residual = base(x);
        if (shift.size()) residual.segment(n, shift.size()) -= shift;
        if (actuators.velocityBias)
            residual.head(n) += actuators.velocityBias(x.head(n), zero, zero, time, 0., nullptr);
        if (contacts.spatial)
            residual.head(n) -= contacts.spatial->staticForce(x, previous);
        if (contacts.nodal.evaluate) {
            Vector friction;
            contacts.nodal.evaluate(x, previous.head(n), zero, zero, contacts.params, &friction, nullptr);
            residual.head(n) -= friction;
        }
        for (int i = 0; i < int(ideal.size()); ++i)
            residual[offset + i] = positionError(ideal[i], residual[offset + i], idealPositionAt(ideal[i], time));
        return residual;
    };
    if (!extraLoads) return;
    system.sparseJacobianFunction = [&, sparse = system.sparseJacobianFunction,
                                     dense = system.jacobianFunction, time, n, zero](const Vector &x) {
        SparseMatrix tangent = sparse ? sparse(x) : SparseMatrix(dense(x).sparseView());
        SparseMatrix extra(n, n);
        if (actuators.velocityBias)
            actuators.velocityBias(x.head(n), zero, zero, time, 0., &extra);
        if (contacts.spatial) {
            SparseMatrix jac;
            contacts.spatial->staticForce(x, previous, &jac);
            extra -= jac;
        }
        if (contacts.nodal.evaluate) {
            SparseMatrix jac;
            contacts.nodal.evaluate(x, previous.head(n), zero, zero, contacts.params, nullptr, &jac);
            extra -= jac;
        }
        extra.conservativeResize(tangent.rows(), tangent.cols());
        tangent += extra;
        tangent.makeCompressed();
        return tangent;
    };
    system.jacobianFunction = [sparse = system.sparseJacobianFunction](const Vector &x) {
        return Matrix(sparse(x));
    };
}

// At exactly zero gap a unilateral contact may have zero tangent. A free
// body resting on it under gravity then looks unsupported to the first
// Newton iteration. Probe just inside the loaded side, accepting a new
// starting estimate only when its residual opposes the downward load.
// The geometry, applied loads and all friction history stay unchanged.
Vector initialContactGuess(const CasadiEquilibriumSystem& system, const SolverTables& tables,
                           const Vector& start, const StaticContacts& contacts) {
    if (!(tables.selfWeightAcceleration > 0.) ||
        (!contacts.spatial && !contacts.nodal.evaluate && tables.surfaceContacts.isEmpty())) return start;
    auto trialSystem = system;
    if (!tables.surfaceContacts.isEmpty()) addDrivenContact(trialSystem, tables);
    const auto J = system.sparseJacobianFunction ? system.sparseJacobianFunction(start)
        : SparseMatrix(system.jacobianFunction(start).sparseView());
    const Vector initial = trialSystem.residualFunction(start);
    Vector guess = start;
    std::vector<int> candidates;
    for (const auto& body : tables.bodyRecords) {
        const int z = body.baseIndex + 2;
        if (body.solverType != 3 || body.baseIndex < 0 || z >= system.dofNumber || initial[z] <= 1.e-9) continue;
        // Do not disturb bilateral constraints or articulated chains.
        if (J.block(system.dofNumber, body.baseIndex, system.constraintNumber, 3).squaredNorm() > 1.e-20) continue;
        double extent = 0.;
        for (const auto& p : body.initialActiveCoords)
            extent = std::max(extent, (p - body.initialActiveCoords.front()).norm());
        guess[z] -= std::clamp(1.e-5 * extent, 1.e-9, 1.e-6);
        candidates.push_back(z);
    }
    if (!candidates.empty()) {
        const Vector trial = trialSystem.residualFunction(guess);
        for (const int z : candidates) {
            const double change = initial[z] - trial[z];
            if (!(change > initial[z] * 1.e-9)) guess[z] = start[z];
            else if (change > initial[z]) guess[z] = std::lerp(start[z], guess[z], initial[z] / change);
        }
    }
    return guess;
}

void recordActuators(DynamicAnalysisResult &result, const DynamicStepState &state,
                     const ModalMassSystem &actuators, const std::vector<model::JointMotor> &ideal,
                     const Vector &solution) {
    if (!actuators.motorResponse) return;
    const auto values = actuators.motorResponse(state.displacement, state.velocity, state.time);
    if (!values.allFinite()) throw std::runtime_error("拟静力驱动的关节响应无效。");
    int prescribed = 0;
    for (int i = 0; i < values.cols(); ++i) {
        auto &history = result.motorHistory.at(i);
        auto &sample = history.samples.emplace_back();
        for (int j = 0; j < 7; ++j) sample[j] = values(j, i);
        if (history.mode != "ideal") continue;
        const auto &motor = ideal.at(prescribed);
        const auto target = idealJointStateAt(motor, state.time);
        sample[1] = target.position;
        sample[3] = target.velocity;
        sample[2] = sample[1] + positionError(motor, sample[2], sample[1]);
        sample[5] = -solution[result.unknownNumber - int(ideal.size()) + prescribed++];
    }
}

void recordLoads(DynamicStepState &state, const SolverTables &tables, const ModalMassSystem &actuators,
                 const CasadiEquilibriumSystem &system, const Vector &x, bool storeNodes) {
    state.frameForces = frameReactions(tables, x, system.dofNumber);
    if (!tables.surfaceContacts.empty()) {
        const auto forces = surfaceReactions(tables, x);
        state.frameForces.insert(state.frameForces.end(), forces.begin(), forces.end());
    }
    if (actuators.springResponse) {
        auto rows = tables.axialSprings.keys();
        std::sort(rows.begin(), rows.end());
        const auto lengths = actuators.springResponse(state.displacement, state.velocity);
        for (int j = 0; j < lengths.cols(); ++j) {
            const int row = rows.at(j);
            auto spring = tables.axialSprings.value(row);
            spring["freeLength"] = tables.elementTable(tables.elementTable.rows() - int(tables.lineElementIds.size()) + row, 4);
            state.frameForces.push_back({FrameForce::Kind::Spring, tables.lineElementIds.at(row),
                                         0, -1, math::Vector3::Zero(), model::springForce(spring, lengths(0, j))});
        }
    }
    if (!storeNodes && tables.inflationLoadRecords.empty()) return;
    const Matrix xyz = system.coordinateFunction(state.displacement);
    if (storeNodes) {
        state.nodeTable = tables.nodeTable;
        state.nodeTable.block(0, 1, xyz.rows(), 3) = xyz;
    }
    if (!tables.inflationLoadRecords.empty()) {
        FormFindingResult frame;
        frame.tables.solverNodeToSubnodeId = tables.solverNodeToSubnodeId;
        frame.tables.inflationLoadRecords = tables.inflationLoadRecords;
        for (int i = 0; i < xyz.rows(); ++i)
            frame.solvedSubnodeCoords.emplace(tables.solverNodeToSubnodeId.at(i), xyz.row(i).transpose());
        appendPressureFrameForces(frame, state.frameForces);
    }
}

} // namespace

DynamicAnalysisResult analyzeDriveEquilibrium(const SolverTables &input, const Vector &equilibriumState,
                                             const DynamicAnalysisOptions &o, FrameCoordinates* frameCoordinates) {
    validateOptions(o);
    DynamicAnalysisResult result;
    result.massModelUsed = "none";
    result.integratorUsed = "quasi_static";
    const auto count = o.robotDynamics.value("driveStepCount");
    const bool byCount = !count.isUndefined();
    if (byCount) {
        // The count denotes intervals. Step zero is solved separately to
        // initialize reactions and friction before the first increment.
        result.totalSteps = count.toInt();
        if (result.totalSteps <= 0 || result.totalSteps == std::numeric_limits<int>::max())
            throw std::invalid_argument("拟静力驱动步数必须为有效的正整数。");
        result.timeStepUsed = o.totalTime / result.totalSteps;
        if (!(result.timeStepUsed > 0.))
            throw std::invalid_argument("拟静力驱动的时间间隔过小，请减少步数。");
    } else {
        // Legacy projects specify a step size and stop on the nearest full step.
        if (!(o.timeStep > 0.) || o.timeStep > o.totalTime
            || o.totalTime / o.timeStep > std::numeric_limits<int>::max() - 1.)
            throw std::invalid_argument("拟静力驱动需要正步长和至少一个完整时间步。");
        result.timeStepUsed = o.timeStep;
        result.totalSteps = int(std::llround(o.totalTime / o.timeStep));
        if (std::abs(o.totalTime - result.totalSteps * o.timeStep) > 1.e-10 * o.totalTime)
            result.warnings.push_back(QStringLiteral("总时长不是步长的整数倍，按最近整步计算至 %1 s。")
                                          .arg(result.totalSteps * o.timeStep, 0, 'g', 12));
    }
    result.requestedTimeStep = result.timeStepUsed;
    result.warnings.push_back(QStringLiteral("拟静力驱动逐步求解静力平衡，不含惯性、速度阻尼或冲击，速度和加速度输出置零。"));

    SolverTables tables = input;
    if (!o.useJointMotors) tables.jointMotors.clear();
    const StaticContacts contacts(tables, o, result.warnings);

    const auto &config = o.robotDynamics;
    const DynamicInflationDrives air(input, config.value("inflationDrives"));
    const SupportDrivePath supports(input, config.value("supportDrives"), false);
    const auto pulleys = pulleyCableRows(tables);
    std::vector<model::JointMotor> ideal;
    for (const auto &channel : tables.jointMotors) {
        const auto &motor = channel.motor;
        if (motor.mode == "power" || (motor.mode == "velocity" &&
            std::any_of(motor.points.begin(), motor.points.end(), [](const auto &p) { return p[2] != 0.; })))
            throw std::invalid_argument("非零速度驱动和功率驱动需要启用动力效应。拟静力支持理想位移、位置伺服、力或力矩和零速阻尼。");
        const bool prescribed = motor.mode == "ideal";
        if (prescribed) ideal.push_back(motor);
        result.motorHistory.push_back({channel.jointId, channel.name, motor.axis, {}, motor.mode,
                                       prescribed ? 0. : motor.limit, prescribed ? 0. : motor.power,
                                       prescribed ? 0. : motor.speed});
    }
    if (tables.jointMotors.empty() && o.cableDrives.empty() && air.empty() && supports.empty())
        throw std::invalid_argument("拟静力驱动缺少有效的索、关节、充气或支座位移时程。");
    ModalMassOptions actuatorOptions;
    actuatorOptions.enableJointMotors = o.useJointMotors;
    actuatorOptions.buildDynamics = true;
    if (config.contains("bodies")) actuatorOptions.robotDynamics["bodies"] = config.value("bodies");
    ModalMassSystem actuators;
    if (!tables.jointMotors.empty() || !tables.axialSprings.empty() ||
        (tables.selfWeightAcceleration != 0. && !config.value("bodies").toArray().empty()))
        actuators = ModalMassMatrixBuilder::build(tables, actuatorOptions);

    auto sliding = o.slidingLaw;
    if (!sliding && o.considerCableFriction) {
        sliding = std::make_shared<SlidingCableLaw>(tables, o.slidingModel.get(),
                                                    o.cableFrictionMu, o.frictionalCables);
        if (sliding->empty()) throw std::invalid_argument("当前模型没有可滑移的连续索。");
        sliding->restore(config.value("_slidingBase").toArray());
    }
    if (sliding)
        for (const auto &cable : o.frictionalCables)
            for (int id : cable.segmentElementIds) result.frictionSegmentElementIds.push_back(id);

    std::unordered_set<int> unilateral, driven;
    for (const auto &id : config.value("tensionOnly").toArray()) unilateral.insert(id.toInt());
    std::vector<int> rows;
    const auto segments=cableDriveSegments(o,sliding.get(),tables);
    for (const auto &drive : o.cableDrives) {
        if (segments[rows.size()]) {
            rows.push_back(-1);
            continue;
        }
        const auto it = std::find(input.lineElementIds.begin(), input.lineElementIds.end(), drive.elementId);
        if (it == input.lineElementIds.end() || !driven.insert(drive.elementId).second)
            throw std::invalid_argument("拟静力索驱动引用了无效或重复的线单元。");
        const int index = int(it - input.lineElementIds.begin());
        const int row = int(input.elementTable.rows()) - int(input.lineElementIds.size()) + index;
        if (tables.axialSprings.contains(index) || row < 0 || input.elementTable.cols() < 5 ||
            input.elementTable(row, 1) != 1. || input.elementTable(row, 2) <= 0. || input.elementTable(row, 4) <= 0.)
            throw std::invalid_argument("索驱动仅适用于原长和轴向刚度均为正的弹性索。");
        rows.push_back(row);
    }
    // Sliding spans are already unilateral in the condensed material law.
    if (sliding)
        std::erase_if(unilateral, [&](int id) {
            return sliding->contains(id) || std::find(result.frictionSegmentElementIds.begin(),
                result.frictionSegmentElementIds.end(), id) != result.frictionSegmentElementIds.end();
        });

    FormFindingOptions settings;
    settings.slidingLaw = sliding;
    settings.autoResidualTolerance = o.autoResidualTolerance;
    settings.residualTolerance = o.residualTolerance;
    settings.stepTolerance = o.stepTolerance;
    settings.maxIterations = o.maxNewtonIterations;

    CasadiEquilibriumSystem base;
    std::shared_ptr<SealedGas> gas;
    Vector accepted;
    for (int step = 0; step <= result.totalSteps; ++step) {
        // Evaluate the exact final knot even when N * (T/N) rounds away
        // from T. This also selects the correct outgoing endpoint velocity.
        const double time = byCount && step == result.totalSteps ? o.totalTime : step * result.timeStepUsed;
        const bool airChanged = air.apply(tables, time);
        bool rebuild = step == 0 || (airChanged && !(gas && gas->update(tables)));
        for (int i = 0; i < int(rows.size()); ++i) {
            const int row = rows[i];
            const double delta = drivenCableDeltaAt(o.cableDrives[i], time);
            if (segments[i]) {
                sliding->prescribe(o.cableDrives[i].elementId,segments[i],delta);
                continue;
            }
            const double target = input.elementTable(row, 4) + delta;
            if (!std::isfinite(target) || target <= 0.)
                throw std::invalid_argument("拟静力驱动后的索原长必须为正。");
            if (target == tables.elementTable(row, 4)) continue;
            tables.elementTable(row, 4) = target;
            if (!base.setLineRestLength || !base.setLineRestLength(row, target)) rebuild = true;
        }
        if (rebuild) {
            gas = SealedGas::prepare(tables);
            if (sliding || gas) {
                auto elastic = tables;
                if (sliding) sliding->strip(elastic);
                if (gas) SealedGas::strip(elastic);
                base = detail::buildParametric(elastic, unilateral, nullptr);
                if (sliding) {
                    sliding->attach(base, tables);
                    for (int row : rows) if (row>=0) base.setLineRestLength(row, tables.elementTable(row, 4));
                }
            } else {
                base = detail::buildParametric(tables, unilateral, nullptr);
            }
            if (!ideal.empty()) detail::addIdealJointConstraints(base, tables, 0);
            if (step == 0 && frameCoordinates) *frameCoordinates = base.coordinateFunction;
        }
        if (step == 0) {
            result.dofNumber = base.dofNumber;
            result.constraintNumber = base.constraintNumber;
            result.unknownNumber = base.unknownNumber;
            if (base.dofNumber <= 0) throw std::invalid_argument("拟静力驱动模型缺少有效自由度。");
            if (contacts.spatial) contacts.spatial->initializeStatic(base.dofNumber);
            accepted = base.initialGuess;
            if (equilibriumState.size()) {
                if (equilibriumState.size() != base.unknownNumber &&
                    equilibriumState.size() != base.unknownNumber - int(ideal.size()) &&
                    equilibriumState.size() != base.dofNumber)
                    throw std::invalid_argument("初始静力平衡态与当前驱动模型的自由度不匹配。");
                accepted.head(equilibriumState.size()) = equilibriumState;
            }
            for (const auto &body : tables.bodyRecords)
                if (body.baseIndex >= 0 && body.baseIndex + 2 < base.dofNumber)
                    for (int site : body.ownedSubnodeIds)
                        result.subnodeToDofBase[site] = body.baseIndex;
        }
        if (!tables.surfaceContacts.empty()) {
            QJsonObject contacts{{"surfaceContacts", tables.surfaceContacts}};
            setDrivenContactReference(contacts, tables, accepted);
            tables.surfaceContacts = contacts.value("surfaceContacts").toArray();
        }
        auto system = base;
        bindStep(system, actuators, ideal, time, contacts, accepted,
                 supports.offset(time, 0, system.constraintNumber, int(ideal.size())));
        if (gas) gas->attach(system);
        const Vector guess = step == 0 ? initialContactGuess(system, tables, accepted, contacts) : accepted;
        auto solution = detail::solveDriveStep(system, tables, settings, guess, gas.get());
        const double rms = residualRmsNorm(solution.residual);
        if (solution.exitFlag <= 0 || !solution.x.allFinite() || !std::isfinite(rms)) {
            result.warnings.push_back(QStringLiteral("拟静力驱动第 %1 步 t=%2 s 未收敛，残差 %3。请检查约束与静力平衡条件，或减小步长。")
                                          .arg(step).arg(time, 0, 'g', 10).arg(rms, 0, 'g', 6));
            return result;
        }
        if (contacts.spatial) contacts.spatial->staticForce(solution.x, accepted, nullptr, true);
        if (contacts.nodal.commit) {
            const Vector zero = Vector::Zero(base.dofNumber);
            contacts.nodal.commit(solution.x, accepted.head(base.dofNumber), zero, zero, contacts.params);
        }
        accepted = std::move(solution.x);
        if (!pulleys.empty()) {
            const Matrix xyz = base.coordinateFunction(accepted.head(base.dofNumber));
            for (const auto &[row, pulley] : pulleys) pulley.lengthAt(xyz);
        }
        if (sliding) sliding->commit(accepted);
        if (!step) result.equilibriumState = accepted;
        result.completedSteps = step;
        if (step % o.outputEveryNSteps == 0 || step == result.totalSteps) {
            auto &state = result.steps.emplace_back();
            state.index = step;
            state.time = time;
            state.converged = true;
            state.newtonIterations = solution.output.iterations;
            state.residualNorm = rms;
            state.displacement = accepted.head(base.dofNumber);
            state.velocity = state.acceleration = Vector::Zero(base.dofNumber);
            recordLoads(state, tables, actuators, system, accepted, o.storeDeformedNodeTables);
            if (contacts.spatial) {
                const auto &forces = contacts.spatial->lastReactions();
                state.frameForces.insert(state.frameForces.end(), forces.begin(), forces.end());
            }
            recordActuators(result, state, actuators, ideal, accepted);
            if (sliding) {
                state.frictionContacts = sliding->records();
                if (!result.frictionSegmentElementIds.empty())
                    state.frictionSegmentRestLengths = sliding->segmentRestLengths();
            }
        }
        if (step && o.progressCallback) {
            DynamicAnalysisProgress progress;
            progress.stageKey = "quasi_static";
            progress.step = step;
            progress.totalSteps = result.totalSteps;
            progress.time = time;
            progress.progress = double(step) / result.totalSteps;
            if (!o.progressCallback(progress)) {
                result.warnings.push_back(QStringLiteral("拟静力驱动已由用户停止。"));
                return result;
            }
        }
    }
    if (contacts.spatial) contacts.spatial->summarize(result.warnings);
    result.completed = true;
    return result;
}

} // namespace gt::analysis
