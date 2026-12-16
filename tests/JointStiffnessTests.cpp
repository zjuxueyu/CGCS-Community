#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingService.h"
#include "analysis/StabilityAnalysisService.h"
#include "dialogs/ConstraintCreationDialog.h"
#include "io/ProjectFileService.h"
#include "io/TxtModelFileService.h"
#include "model/ConstraintValidationService.h"
#include "ui/JointStiffnessWidget.h"

#include <QApplication>
#include <QTemporaryDir>
#include <QTextStream>
#include <cmath>
#include <stdexcept>

using namespace gt::model;
using namespace gt::analysis;

namespace {
void check(bool success, const char* label) {
    if (!success) throw std::runtime_error(label);
}

void checkNear(double actual, double expected, const char* label, double tolerance = 1.e-8) {
    if (!(std::abs(actual - expected) < tolerance)) {
        throw std::runtime_error(std::string(label) + " got " + std::to_string(actual)
                                 + ", expected " + std::to_string(expected));
    }
}

const std::vector<int> axis{1, 2, 4, 5};
const std::vector<int> guides{1, 2, 4, 5, 3, 6, 7};

GuiModel twoBodies(double offset = 0.0) {
    std::vector<GeneralizedNode> bodies(2);
    int id = 0;
    for (int i = 0; i < 2; ++i) {
        auto& body = bodies[i];
        body.kind = "Rigid body";
        body.id = i + 1;
        body.name = i ? "B" : "A";
        for (int j = 0; j < 3 + i; ++j) {
            Subnode node;
            node.id = ++id;
            node.name = QString::number(id);
            node.preciseLocalCoord = gt::math::Vector3(j / 2, 0, i * offset + j % 2);
            node.localCoord = QVector3D(j / 2, 0, i * offset + j % 2);
            body.subnodes.push_back(node);
        }
    }
    GuiModel model;
    model.replaceData(bodies, {}, {}, {}, {}, {}, {});
    return model;
}

CasadiEquilibriumSystem build(const GuiModel& model, int multipliers,
                              const FormFindingOptions& options = {}) {
    auto system = CasadiEquilibriumSystemBuilder::build(FormFindingModelBuilder::build(model, options));
    check(system.constraintNumber == multipliers, "spring changed constraint count");
    check(system.dofNumber == 12, "orientation missing");
    checkNear(system.residualFunction(system.initialGuess).norm(), 0, "initial residual");
    check(system.jacobianFunction(system.initialGuess).allFinite(), "initial tangent");
    return system;
}

void axial() {
    auto model = twoBodies(0.25);
    const int id = model.addPrismaticConstraint("slider", guides, {200, 30});
    checkNear(model.findConstraint(id)->stiffness.rotational, 0, "slider cannot have torsion");
    auto system = build(model, 7);
    auto x = system.initialGuess;
    x(8) += 0.05;
    auto r = system.residualFunction(x);
    checkNear(r(8), 10, "axial force");
    checkNear(r(2), -10, "axial reaction");
    checkNear(system.jacobianFunction(x)(8, 8), 200, "axial stiffness");
    checkNear(system.sparseJacobianFunction(x).coeff(2, 8), -200, "cross stiffness");
    x(2) += 0.05;
    checkNear(system.residualFunction(x).norm(), 0, "common translation");

    FormFindingOptions driven;
    driven.transientJointDriveConstraints.push_back({id, "prismatic", "translation", 0.05});
    system = CasadiEquilibriumSystemBuilder::build(FormFindingModelBuilder::build(model, driven));
    x = system.initialGuess;
    x(8) += 0.05;
    x(x.size() - 1) = -10;
    checkNear(system.residualFunction(x).norm(), 0, "slide drive reaction");

    model.addSupportConstraint("base", 1, {true, true, true}, QVector3D(), {true, true, true});
    const int group = model.addLoadGroup("axial");
    model.addPointLoad("load", 4, group, QVector3D(0, 0, 10));
    FormFindingOptions load;
    load.considerLoads = true;
    load.activeLoadGroupIds = {group};
    load.autoResidualTolerance = false;
    load.residualTolerance = 1.e-9;
    load.maxIterations = 300;
    const auto solved = FormFindingService::run(model, load);
    check(solved.exitFlag > 0, "loaded slider convergence");
    checkNear(solved.solvedSubnodeCoords.at(4).z(), 0.30, "10 N on 200 N/m", 1.e-6);
}

void revolute() {
    auto model = twoBodies();
    const int id = model.addRevoluteConstraint("hinge", axis);
    const auto legacy = FormFindingModelBuilder::build(model);
    check(legacy.constraintTable.cols() == 10, "legacy constraint table");
    check(legacy.bodyRecords[0].solverType == 2, "zero stiffness changed line reduction");
    FormFindingOptions full;
    full.additionalReferencedSubnodeIds = {3, 6, 7};
    auto freeHinge = build(model, 6, full);
    auto freeState = freeHinge.initialGuess;
    freeState(11) = 0.25;
    checkNear(freeHinge.residualFunction(freeState)(11), 0, "zero stiffness torque");
    checkNear(freeHinge.jacobianFunction(freeState)(11, 11), 0, "zero stiffness tangent");
    check(model.updateRevoluteConstraint(id, axis, JointStiffness{999, 40}), "hinge update");
    checkNear(model.findConstraint(id)->stiffness.sliding, 0, "hinge cannot slide");
    auto system = build(model, 6);
    auto x = system.initialGuess;
    x(11) = 0.25;
    auto r = system.residualFunction(x);
    checkNear(r(11), 10, "torque");
    checkNear(r(5), -10, "opposing torque");
    checkNear(system.jacobianFunction(x)(11, 11), 40, "torsional stiffness");
    x(5) = x(11);
    checkNear(system.residualFunction(x).norm(), 0, "common rotation");
    FormFindingOptions driven;
    driven.transientJointDriveConstraints.push_back({id, "revolute", "angle", 0.25});
    system = CasadiEquilibriumSystemBuilder::build(FormFindingModelBuilder::build(model, driven));
    x = system.initialGuess;
    x(11) = 0.25;
    x(x.size() - 1) = -10;
    checkNear(system.residualFunction(x).norm(), 0, "angle drive reaction");
}

void cylindrical() {
    auto model = twoBodies(0.25);
    model.addCylindricalConstraint("both", axis, {200, 40});
    auto system = build(model, 5);
    auto x = system.initialGuess;
    x(8) -= 0.05;
    x(11) = 0.25;
    const auto r = system.residualFunction(x);
    checkNear(r(8), -10, "cylindrical force");
    checkNear(r(11), 10, "cylindrical moment");
    checkNear(system.jacobianFunction(x)(8, 11), 0, "slide/twist coupling");
    // Rotate both bodies and the line between their centers about X.
    x = system.initialGuess;
    x(3) = x(9) = 0.7;
    x(7) = -0.25 * std::sin(0.7);
    x(8) = x(2) + 0.25 * std::cos(0.7);
    checkNear(system.residualFunction(x).norm(), 0, "common rigid motion");
}

void spherical() {
    auto model = twoBodies();
    model.addSphericalConstraint("ball", 1, 4, {0, 40});
    auto system = build(model, 3);
    for (int i = 9; i < 12; ++i) {
        auto x = system.initialGuess;
        checkNear(system.jacobianFunction(x)(i, i), 40, "ball stiffness at rest");
        for (double angle : {-0.25, 1.e-6, 2.4}) {
            x(i) = angle;
            const auto r = system.residualFunction(x);
            checkNear(r(i), 40 * angle, "ball moment");
            checkNear(r(i - 6), -40 * angle, "ball reaction");
            checkNear(system.jacobianFunction(x)(i, i), 40, "ball tangent");
        }
    }
    GuiModel points;
    points.addSingleNode("A", {});
    points.addSingleNode("B", {});
    check(!ConstraintValidationService::validate(points, "spherical", {1, 2}, {}, {}, {0, 40}).success,
          "point without rotational DOFs accepted");
}

void storageAndEditor() {
    auto model = twoBodies();
    const int id = model.addCylindricalConstraint("both", axis, {200, 40});
    QTemporaryDir dir;
    check(dir.isValid(), "test folder");
    QString error;
    for (bool text : {false, true}) {
        const auto path = dir.filePath(text ? "elastic.txt" : "elastic.cgcs");
        GuiModel restored;
        if (text) {
            check(gt::io::TxtModelFileService::saveGuiModel(path, model, &error), "txt save");
            check(gt::io::TxtModelFileService::loadGuiModel(path, restored, &error), "txt load");
        } else {
            check(gt::io::ProjectFileService::saveGuiModel(path, model, &error), "project save");
            check(gt::io::ProjectFileService::loadGuiModel(path, restored, &error), "project load");
        }
        const auto* joint = restored.findConstraint(id);
        check(joint != nullptr, "restored joint");
        checkNear(joint->stiffness.sliding, 200, "saved slide");
        checkNear(joint->stiffness.rotational, 40, "saved twist");
        build(restored, 5);
    }
    ConstraintCreationDialog::Result edit;
    edit.typeKey = "cylindrical";
    edit.subnodeIds = axis;
    edit.stiffness = {200, 40};
    ConstraintCreationDialog dialog(model, edit);
    check(dialog.result().subnodeIds == axis, "joint anchors changed");
    checkNear(dialog.result().stiffness.sliding, 200, "edit slide");
    checkNear(dialog.result().stiffness.rotational, 40, "edit twist");
    gt::ui::JointStiffnessWidget controls(nullptr);
    const auto inputs = controls.findChildren<gt::ui::UnitValueWidget*>();
    check(inputs.size() == 2, "stiffness editor inputs");
    controls.setJointType("support");
    check(controls.isHidden(), "support should hide stiffness");
    controls.setJointType("cylindrical");
    controls.setValue({200, 40});
    check(!inputs[0]->isHidden() && !inputs[1]->isHidden(), "cylindrical inputs");
    inputs[0]->setUnitId("kN/m");
    inputs[1]->setUnitId("kNm/rad");
    checkNear(inputs[0]->displayValue(), 0.2, "sliding unit switch");
    checkNear(inputs[1]->displayValue(), 0.04, "rotational unit switch");
    controls.setJointType("prismatic");
    check(!inputs[0]->isHidden() && inputs[1]->isHidden(), "prismatic inputs");
    checkNear(controls.value().rotational, 0, "hidden rotation");
    controls.setJointType("revolute");
    check(inputs[0]->isHidden() && !inputs[1]->isHidden(), "revolute inputs");
    checkNear(controls.value().sliding, 0, "hidden sliding");
    checkNear(gt::units::toSi(gt::units::Quantity::RotationalStiffness, 0.04, "kNm/rad"),
              40, "moment unit");
    check(model.updateCylindricalConstraint(id, axis), "edit anchors");
    checkNear(model.findConstraint(id)->stiffness.rotational, 40, "anchor edit lost stiffness");
    check(model.updateCylindricalConstraint(id, axis, JointStiffness{}), "clear springs");
    GuiModel legacy;
    check(gt::io::ProjectFileService::loadModelObject(gt::io::ProjectFileService::modelObject(model),
                                                      legacy, &error), "old format load");
    check(FormFindingModelBuilder::build(legacy).constraintTable.cols() == 10, "missing spring fields");
}

void stability() {
    auto model = twoBodies(0.25);
    model.addPrismaticConstraint("slider", guides, {200, 0});
    StabilityAnalysisOptions options;
    options.eigenSolver = "dense";
    options.storeDenseDiagnosticMatrices = true;
    const auto result = StabilityAnalysisService::analyze(FormFindingModelBuilder::build(model), {}, options);
    check(result.referenceConstraintInfo.applied, "automatic reference rows");
    checkNear(result.constraintTable(0, kConstraintSlidingStiffnessColumn), 200, "spring survives augmentation");
    checkNear(result.lagrangianHessian(8, 8), 200, "stability stiffness");
}
} // namespace

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    QTextStream out(stdout);
    try {
        axial();
        out << "PASS prismatic force, tangent, drive and loaded equilibrium" << Qt::endl;
        revolute();
        out << "PASS revolute moment, drive and legacy reduction" << Qt::endl;
        cylindrical();
        out << "PASS independent cylindrical springs and rigid motion" << Qt::endl;
        spherical();
        out << "PASS spherical tangent and finite rotations" << Qt::endl;
        storageAndEditor();
        out << "PASS editor, units, cgcs/txt round trips and legacy defaults" << Qt::endl;
        stability();
        out << "PASS spring in stability analysis" << Qt::endl;
    } catch (const std::exception& e) {
        out << "FAIL " << e.what() << Qt::endl;
        return 1;
    }
    return 0;
}
