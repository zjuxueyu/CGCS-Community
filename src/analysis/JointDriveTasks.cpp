#include "analysis/JointDriveTasks.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/ModelContactOptions.h"

#include <QJsonArray>
#include <QMap>
#include <algorithm>
#include <stdexcept>

namespace gt::analysis {
namespace {
QJsonObject asDrive(int id, const model::JointMotor& motor) {
    auto item = model::jointMotorsToJson({motor}).first().toObject();
    item.insert("jointId", id);
    return item;
}

QJsonArray legacyDrives(const model::GuiModel& model) {
    QJsonArray axes;
    for (const auto& joint : model.constraints())
        for (const auto& motor : joint.motors)
            axes.append(asDrive(joint.id, motor));
    return axes;
}

void mergeOverrides(QJsonArray& axes, const QJsonArray& overrides) {
    for (const auto& v : overrides) {
        const auto item = v.toObject();
        for (int i = 0; i < axes.size(); ++i) {
            const auto a = axes.at(i).toObject();
            if (item["jointId"] == a["jointId"] && item["axis"] == a["axis"]) {
                axes[i] = item;
                break;
            }
        }
    }
}
}

bool hasDriveAxes(const model::GuiModel& model) {
    return std::any_of(model.constraints().begin(), model.constraints().end(), [](const auto& joint) {
        return !model::jointMotorAxes(joint.type).isEmpty();
    });
}

bool hasActiveDrives(const model::GuiModel& model, const DynamicAnalysisOptions& options) {
    if (!options.useJointMotors || options.analysisType != "driven") return false;
    const auto drives = options.robotDynamics.value("jointDrives");
    if (drives.isUndefined()) return model.hasActiveJointMotors();
    for (const auto& entry : drives.toArray())
        if (entry.toObject().value("enabled").toBool(true)) return true;
    return false;
}

void importLegacyJointDrives(const model::GuiModel& model, DynamicAnalysisOptions& o) {
    // The solver applies task overrides after resolving the model or task axes.
    // Preserve that ordering when editing a project containing both formats.
    const auto saved = o.robotDynamics.value("jointDrives");
    if (!saved.isUndefined() && (!saved.isArray() || !o.robotDynamics.contains("motorOverrides"))) return;
    auto axes = saved.isUndefined() ? legacyDrives(model) : saved.toArray();
    mergeOverrides(axes, o.robotDynamics.take("motorOverrides").toArray());
    o.robotDynamics["jointDrives"] = axes;
}

AnalysisTask makeJointDriveTask(int id, const QString& name, const model::GuiModel& model,
                                const AnalysisTaskState& state) {
    auto task = makeDynamicTask(id, name);
    task.options.considerLoads = false;
    task.options.activeLoadGroupIds.clear();
    task.options.considerSelfWeight = true;
    task.options.considerGroundContact = model.groundContactOptions().enabled;
    task.options.includeJointMotors = true;
    auto& o = task.dynamicOptions;
    o = DynamicAnalysisOptions{};
    o.analysisType = "driven";
    o.startFromCurrentState = true;
    o.useJointMotors = true;
    o.considerStaticLoads = true;
    o.considerGroundContact = task.options.considerGroundContact;
    o.outputEveryNSteps = defaultDynamicOutputEveryNSteps(o.timeStep);
    QJsonArray source = legacyDrives(model);
    // Preserve the reference mass / section settings in the current project.
    // Never inherit overrides, unrelated loads, velocity impulses or cut events.
    for (const auto& candidate : state.tasks) {
        const auto& ref = candidate.dynamicOptions;
        if (candidate.typeKey != "dynamic" || ref.analysisType != "driven") continue;
        for (const auto key : {"bodies", "tensionOnly", "pulleys"})
            if (!ref.robotDynamics.value(key).toArray().isEmpty())
                o.robotDynamics.insert(key, ref.robotDynamics.value(key));
        o.considerGroundContact = ref.considerGroundContact && model.groundContactOptions().enabled;
        o.rigidBodyContact = ref.rigidBodyContact;
        o.rigidNodeContact = ref.rigidNodeContact;
        o.excludeJointContacts = ref.excludeJointContacts;
        o.contactStiffness = ref.contactStiffness;
        o.contactDampingRatio = ref.contactDampingRatio;
        o.contactStickSlip = ref.contactStickSlip;
        o.staticFrictionMu = ref.staticFrictionMu;
        o.frictionMu = ref.frictionMu;
        o.frictionRegularizationVelocity = ref.frictionRegularizationVelocity;
        o.timeStep = ref.timeStep;
        o.totalTime = ref.totalTime;
        o.outputEveryNSteps = std::max(1, ref.outputEveryNSteps);
        o.autoContactTimeStep = ref.autoContactTimeStep;
        o.contactStepsPerPeriod = ref.contactStepsPerPeriod;
        o.maxAutomaticContactSubsteps = ref.maxAutomaticContactSubsteps;
        if (source.isEmpty()) source = ref.robotDynamics.value("jointDrives").toArray();
        break;
    }
    task.options.considerGroundContact = o.considerGroundContact;
    task.options.includeRigidContact = o.rigidBodyContact;
    QJsonArray axes;
    double end = 0.;
    for (const auto& v : source) {
        const auto item = v.toObject();
        const int jointId = item["jointId"].toInt();
        const auto* joint = model.findConstraint(jointId);
        model::JointMotor ideal;
        ideal.mode = "ideal";
        ideal.axis = item["axis"].toString();
        if (!joint || !model::jointMotorAxes(joint->type).contains(ideal.axis)) continue;
        const auto mode = item["mode"].toString();
        ideal.enabled = (mode == "position" || mode == "ideal") && item.value("enabled").toBool(true);
        if (ideal.enabled) {
            ideal.points.clear();
            for (const auto& row : item.value("points").toArray()) {
                const auto p = row.toArray();
                if (p.size() != 4) continue;
                ideal.points.push_back({p[0].toDouble(), p[1].toDouble(), 0., 0.});
            }
            if (ideal.points.empty() || ideal.points.front()[0] > 0.)
                ideal.points.insert(ideal.points.begin(), {0., 0., 0., 0.});
            // A position servo can demand an instantaneous jump. A displacement
            // constraint cannot. Let the user enter a compatible trajectory.
            if (ideal.points.front()[1] != 0.) {
                ideal.enabled = false;
                ideal.points = {{0., 0., 0., 0.}};
            }
            end = std::max(end, ideal.points.back()[0]);
        }
        axes.append(asDrive(jointId, ideal));
    }
    if (end > 0.) o.totalTime = std::max(end, o.totalTime);
    o.robotDynamics.insert("jointDrives", axes);
    return task;
}

model::GuiModel jointDriveModel(const model::GuiModel& model, const DynamicAnalysisOptions& options) {
    auto copy = model;
    const auto drives = options.robotDynamics.value("jointDrives");
    if (drives.isUndefined()) return copy;
    if (!drives.isArray())
        throw std::invalid_argument("Expected a jointDrives array.");
    if (!options.robotDynamics.value("motors").toArray().isEmpty())
        throw std::invalid_argument("Remove legacy motors from Advanced settings before enabling joint drives.");
    QMap<int, QJsonArray> axes;
    for (const auto& entry : drives.toArray()) {
        const auto spec = entry.toObject();
        const int id = spec.value("jointId").toInt();
        const auto* joint = model.findConstraint(id);
        if (!joint || !model::jointMotorAxes(joint->type).contains(spec.value("axis").toString())) {
            if (!spec.value("enabled").toBool(true)) continue;
            throw std::invalid_argument(QString("Drive axis on joint #%1 is no longer available. "
                                                "Review joint drives in Analysis.").arg(id).toStdString());
        }
        axes[id].append(spec);
    }
    for (const auto& joint : model.constraints()) {
        if (joint.motors.empty() && !axes.contains(joint.id)) continue;
        const auto motors = model::jointMotorsFromJson(axes.value(joint.id), joint.type);
        QString error;
        if (!copy.setConstraintMotors(joint.id, motors, &error))
            throw std::invalid_argument(error.toStdString());
    }
    return copy;
}

SolverTables buildDynamicTables(const model::GuiModel& model, FormFindingOptions form,
                                const DynamicAnalysisOptions& options) {
    form.includeJointMotors = options.useJointMotors && options.analysisType == "driven";
    form.includeRigidContact = options.rigidBodyContact || model::modelContactOptions(model).value("rigidBodyContact").toBool();
    if (form.includeRigidContact && options.robotDynamics.contains("profileContacts"))
        form.contactOptions.insert("profileContacts", options.robotDynamics.value("profileContacts"));
    if (options.robotDynamics.contains("pulleys"))
        form.contactOptions.insert("pulleys", options.robotDynamics.value("pulleys"));
    auto tables = form.includeJointMotors && options.robotDynamics.contains("jointDrives")
        ? FormFindingModelBuilder::build(jointDriveModel(model, options), form)
        : FormFindingModelBuilder::build(model, form);
    for (const auto& spec : tables.pulleys) {
        const auto* cable = model.findElement(spec.toObject().value("elementId").toInt());
        if (!cable || !model::isCableRole(cable->role) || (cable->subnodeIds.size() != 3 && cable->subnodeIds.size() != 5))
            throw std::invalid_argument("A pulley must reference one continuous A-C-B or D-A-C-B-E cable element.");
    }
    return tables;
}
} // namespace gt::analysis
